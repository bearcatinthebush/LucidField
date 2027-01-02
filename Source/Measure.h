// Personal in-ear measurement: the measurement sequence (sweeps, beeps, spoken prompts), WAV files,
// the analysis of a recording (sweeps -> windowed speaker-to-ear impulse responses) and the "my ears"
// XTCH file. Shared by the plugin panel and tools/xtc_measure. Plain C++ (no JUCE, no windows.h).
#pragma once

#include "XtcDesign.h"
#include "MicCalibration.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iterator>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

namespace xtc::meas
{
// file names are UTF-8 everywhere (any path works, also Korean)
inline std::filesystem::path pathOf (const std::string& utf8) { return std::filesystem::u8path (utf8); }


// ---------------------------------------------------------------------------------------------
// The sequence (all times in seconds, so it is the same at any sample rate). The analysis only uses
// the times RELATIVE to the first sweep, so the wait before the start does not have to be known.
enum class Protocol : int
{
    legacy5        = 0,   // Legacy 5-position cadence (3.0 s sweep / 1.5 s L-R gap / 7.0 s pause = 14.50 s period)
    tracking7      = 1,   // Head-tracking poses, 11.35 s each (2.4 s sweep / 1.15 s gap / 5.4 s pause): seven until 2026-12-24, eight since
    quickFront2    = 2,   // Fast 2-front stationary cadence (2.6 s sweep / 1.25 s gap / 4.2 s pause = 10.65 s period)
    liveVerify     = 3,   // Read-only live active-XTC & head-tracking real-ear verification (2.2 s sweep / 8.0 s period)
    continuousScan = 4    // v1.8.0 45-second continuous free-move 3D acoustic scan (2 stationary front anchors + 24 micro-sweeps)
};

struct Sequence
{
    Protocol protocol = Protocol::legacy5;
    int positions = 5;
    double levelDb = -15.0;   // sweep peak level, dBFS
    double wait = 0.0;        // silence before the start (time to sit down), countdown ticks at its end
    static constexpr double lead = 2.0, sweep = 3.0, gapLR = 1.5, pause = 7.0, tail = 1.5;
    static constexpr double f1 = 20.0, f2 = 20000.0;

    double leadSec  = lead;
    double sweepSec = sweep;
    double gapLRSec = gapLR;
    double pauseSec = pause;
    double tailSec  = tail;
    // Optional exact variable sweep start times (seconds from playback start) from webcam-guided pose-lock playback
    std::vector<double> customStartL;
    std::vector<double> customStartR;
    double heardAfterSec = -1.0;          // a recorder on USB: its recording has them about this much later. < 0: not known

    // The eighth pose: as the listener sits at the desk, 15 to 35 cm in front of the seat. A filter measured 8 cm in front
    // of the seat leaves 7 dB of separation 17-26 cm in front of it, 5 dB farther on; one measured there 10 to 11 dB (model
    // rooms, 250-1000 Hz; the ears of the user, another day: 9.5 against 7.5 dB). Going there takes longer than the small moves before.
    static constexpr int kDeskPose = 7;      // 0-based
    // The ninth pose (since 2026-12-26): leaning back comfortably into the chair backrest (y < 0, z < 0).
    static constexpr int kReclinePose = 8;   // 0-based
    double deskPauseSec = 0.0;               // on top of the pause before Desk
    double reclinePauseSec = 0.0;            // on top of the pause before Recline

    // poses = 8 (Zone 0..7: reclined/natural Front, Yaw L/R, Upright/LeanFwd, Front2, Shift L/R, Desk);
    // poses = 9 remains supported in analyzeAutoOpenLoop() for legacy 2026-12-26..28 WAV archives.
    static Sequence makeTracking7 (double waitSec = 15.0, int poses = 8)
    {
        Sequence s;
        s.protocol = Protocol::tracking7;
        s.positions = poses;
        s.deskPauseSec = 3.0;
        s.reclinePauseSec = 2.5;
        s.wait      = waitSec;
        s.leadSec   = 1.8;
        s.sweepSec  = 2.4;
        s.gapLRSec  = 1.15;
        s.pauseSec  = 5.4;
        s.tailSec   = 1.5;
        return s;
    }

    static Sequence makeQuickFront2 (double waitSec = 15.0)
    {
        Sequence s;
        s.protocol = Protocol::quickFront2;
        s.positions = 2;
        s.wait      = waitSec;
        s.leadSec   = 1.8;
        s.sweepSec  = 2.6;
        s.gapLRSec  = 1.25;
        s.pauseSec  = 4.2;
        s.tailSec   = 1.5;
        return s;
    }

    // The two fronts with a recorder connected by USB: nobody has to switch it on, and every take is heard at once (GuidedTake.h).
    // Shorter sweeps leave more of the room's noise in the responses. The user's recordings with that much more of their own
    // noise, the filter scored on another recording of the same evening (250-1000 Hz, 80-160 Hz, dB):
    //     2.4 to 3 s: 18.3, 12.4     1.5 s: 18.2, 12.1     1.2 s: 18.1, 11.9     0.6 s: 17.8, 10.9     0.3 s: 17.2, 9.3
    // One front instead of two costs another 0.5 dB, and there is nothing to compare it with.
    static Sequence makeQuickFrontUsb (double waitSec = 3.0)
    {
        Sequence s = makeQuickFront2 (waitSec);
        s.brisk     = true;
        s.leadSec   = 2.1;       // these three only for how long it takes: it goes on when the head is still
        s.pauseSec  = 2.3;
        s.tailSec   = 0.6;
        s.sweepSec  = 1.2;
        s.gapLRSec  = 0.6;
        return s;
    }
    bool brisk = false;                   // nothing is said between the poses

    // What is recorded after a sweep and belongs to it: a second, less where the next one follows sooner
    double afterSec() const { return std::min (1.0, gapLRSec - 0.05); }

    bool hasCustomSchedule() const
    {
        return positions > 0 && customStartL.size() == (size_t) positions && customStartR.size() == (size_t) positions;
    }
    double period() const { return 2 * sweepSec + gapLRSec + pauseSec; }
    double startL (int k) const
    {
        if (hasCustomSchedule() && k >= 0 && k < positions) return customStartL[(size_t) k];
        return wait + leadSec + k * period()
             + (k >= kDeskPose ? deskPauseSec : 0.0)
             + (k >= kReclinePose ? reclinePauseSec : 0.0);
    }
    double startR (int k) const
    {
        if (hasCustomSchedule() && k >= 0 && k < positions) return customStartR[(size_t) k];
        return startL (k) + sweepSec + gapLRSec;
    }
    double length() const
    {
        if (hasCustomSchedule()) return customStartR.back() + sweepSec + tailSec;
        return wait + leadSec + positions * period()
             + (positions > kDeskPose ? deskPauseSec : 0.0)
             + (positions > kReclinePose ? reclinePauseSec : 0.0)
             + tailSec;
    }
    // beeps / spoken prompt after position k: outside every analysis window (which ends 1 s after a
    // sweep and starts 0.3 s before one)
    double cueAt (int k) const { return startR (k) + sweepSec + 1.0; }
    // the pose to take at time t: the next one from the moment the voice asks for it
    int poseAt (double t) const
    {
        int k = 0;
        while (k + 1 < positions && t >= cueAt (k)) ++k;
        return k;
    }
};

// Spoken prompts (mono WAV, any rate): start (during the wait), move[k] = before position k
// (k = 1 .. positions-1; [0] unused), phase2 (USB one-stop closed-loop transition), end. Missing prompts fall back to beeps.
struct Prompt { std::vector<double> x; double fs = 0; };
struct Prompts { Prompt start, end, again, stop, phase2; std::vector<Prompt> move; };     // again: the same pose once more

inline std::vector<double> makeSweep (double fs, double amp, double durSec = Sequence::sweep)
{
    const int n = (int) std::lround (durSec * fs);
    const double L = durSec / std::log (Sequence::f2 / Sequence::f1);
    std::vector<double> x ((size_t) std::max (0, n), 0.0);
    const int fin = std::max (1, (int) (0.05 * fs)), fout = std::max (1, (int) (0.01 * fs));
    const double fNyq0 = 0.46 * fs, fNyq1 = 0.49 * fs;
    for (int i = 0; i < n; ++i)
    {
        const double t = i / fs;
        const double fInst = Sequence::f1 * std::exp (t / L);
        if (fInst >= fNyq1) break;
        double w = 1.0;
        if (i < fin) w = 0.5 - 0.5 * std::cos (kPi * i / fin);
        if (n - 1 - i < fout) w *= 0.5 - 0.5 * std::cos (kPi * (n - 1 - i) / fout);
        if (fInst > fNyq0)
            w *= 0.5 + 0.5 * std::cos (kPi * (fInst - fNyq0) / std::max (1.0, fNyq1 - fNyq0));
        x[(size_t) i] = amp * w * std::sin (2 * kPi * Sequence::f1 * L * (std::exp (t / L) - 1.0));
    }
    return x;
}

inline std::vector<double> makeBandSweep (double fs, double amp, double durSec, double f1Hz = 90.0, double f2Hz = 16000.0)
{
    const int n = std::max (64, (int) std::lround (durSec * fs));
    const double lo = std::clamp (f1Hz, 15.0, std::max (15.0, 0.40 * fs));
    const double hi = std::max (f2Hz, lo * 2.0);
    const double L = durSec / std::log (hi / lo);
    std::vector<double> x ((size_t) n, 0.0);
    const int fin  = std::min (n / 6, std::max (16, (int) std::lround (0.020 * fs)));
    const int fout = std::min (n / 8, std::max (8,  (int) std::lround (0.008 * fs)));
    const double fNyq0 = 0.46 * fs, fNyq1 = 0.49 * fs;
    for (int i = 0; i < n; ++i)
    {
        const double t = i / fs;
        const double fInst = lo * std::exp (t / L);
        if (fInst >= fNyq1) break;
        double w = 1.0;
        if (i < fin) w = 0.5 - 0.5 * std::cos (kPi * i / fin);
        if (n - 1 - i < fout) w *= 0.5 - 0.5 * std::cos (kPi * (n - 1 - i) / fout);
        if (fInst > fNyq0)
            w *= 0.5 + 0.5 * std::cos (kPi * (fInst - fNyq0) / std::max (1.0, fNyq1 - fNyq0));
        x[(size_t) i] = amp * w * std::sin (2.0 * kPi * lo * L * (std::exp (t / L) - 1.0));
    }
    return x;
}

// stereo sequence: channel 0 = left speaker, 1 = right speaker. Beeps and spoken prompts (both
// speakers) mark the start, the "move your head now" pauses and the end; they lie outside every
// analysis window. sweeps = false leaves the sweeps out (the self-test uses that for the cues alone).
inline void makeSequence (const Sequence& s, double fs, std::vector<float>& L, std::vector<float>& R,
                   const Prompts* pr = nullptr, bool sweeps = true)
{
    const size_t n = (size_t) std::lround (s.length() * fs);
    L.assign (n, 0.0f); R.assign (n, 0.0f);
    const double amp = std::pow (10.0, s.levelDb / 20.0);
    const auto sw = makeSweep (fs, amp, s.sweepSec);
    auto put = [&] (std::vector<float>& ch, double t0, const std::vector<double>& x)
    {
        const size_t o = (size_t) std::lround (t0 * fs);
        for (size_t i = 0; i < x.size() && o + i < n; ++i) ch[o + i] += (float) x[i];
    };
    auto beep = [&] (double t0, double f)
    {
        std::vector<double> b ((size_t) (0.12 * fs));
        for (size_t i = 0; i < b.size(); ++i)
            b[i] = 0.03 * std::sin (kPi * i / (double) b.size()) * std::sin (2 * kPi * f * i / fs);
        put (L, t0, b); put (R, t0, b);
    };
    // a prompt, resampled to fs, peak at the sweep level, cut (with a fade) to the time available
    auto say = [&] (const Prompt* p, double t0, double maxLen)
    {
        if (p == nullptr || p->x.empty() || p->fs <= 0 || maxLen < 0.5) return false;
        double pk = 0; for (double v : p->x) pk = std::max (pk, std::abs (v));
        if (pk <= 0) return false;
        // without the synthesiser's leading / trailing silence
        size_t b = 0, e = p->x.size();
        while (b < e && std::abs (p->x[b]) < 0.01 * pk) ++b;
        while (e > b && std::abs (p->x[e - 1]) < 0.01 * pk) --e;
        const size_t m = std::min ((size_t) ((double) (e - b) * fs / p->fs), (size_t) (maxLen * fs));
        const size_t fade = (size_t) (0.05 * fs);
        std::vector<double> y (m);
        for (size_t i = 0; i < m; ++i)
        {
            const double t = (double) b + (double) i * p->fs / fs;
            const size_t i0 = (size_t) t; const double fr = t - (double) i0;
            const double v = i0 + 1 < e ? p->x[i0] * (1 - fr) + p->x[i0 + 1] * fr : p->x[std::min (i0, e - 1)];
            y[i] = v * amp / pk * (m - i < fade ? (double) (m - i) / (double) fade : 1.0);
        }
        put (L, t0, y); put (R, t0, y);
        return true;
    };
    auto move = [&] (int k) -> const Prompt* { return pr && k < (int) pr->move.size() ? &pr->move[(size_t) k] : nullptr; };

    if (s.wait >= 4.0)
    {
        say (pr ? &pr->start : nullptr, 0.3, s.wait - 3.6);
        for (int i = 3; i >= 1; --i) beep (s.wait - i, 1000.0);   // countdown 3, 2, 1
    }
    beep (s.wait + 0.6, 880.0);
    for (int k = 0; k < s.positions; ++k)
    {
        if (sweeps) { put (L, s.startL (k), sw); put (R, s.startR (k), sw); }
        const double tb = s.cueAt (k);
        if (k < s.positions - 1)
        {
            beep (tb, 660.0);
            if (! say (move (k + 1), tb + 0.3, s.startL (k + 1) - 0.6 - (tb + 0.3))) beep (tb + 0.25, 660.0);
        }
        else
        {
            beep (tb, 990.0); beep (tb + 0.2, 990.0); beep (tb + 0.4, 990.0);
            say (pr ? &pr->end : nullptr, tb + 0.8, s.length() - 0.2 - (tb + 0.8));
        }
    }
}

// ---------------------------------------------------------------------------------------------
// WAV I/O (PCM 16/24/32 and 32-bit float, incl. WAVE_FORMAT_EXTENSIBLE)
// What to say about a recording made at less than 16 kHz; "" otherwise. It lacks the treble, and below 12 kHz working out the filters
// from it would take hours: they are solved at about 8 kHz, and a rate so near to it cannot be halved any more
inline std::string recordingTooCoarse (double fs)
{
    if (std::isfinite (fs) && fs >= 16000.0 && fs <= 384000.0) return {};
    if (! std::isfinite (fs) || fs <= 0.0 || fs > 384000.0)
        return "녹음의 샘플레이트가 지원 범위(16–384 kHz)를 벗어나 쓸 수 없어요. 48 kHz로 맞추고 다시 녹음해 주세요.";
    char kHz[32];
    std::snprintf (kHz, sizeof (kHz), "%d.%d", (int) (fs / 1000.0), (int) (fs / 100.0) % 10);
    return std::string ("녹음의 샘플레이트가 너무 낮아서 쓸 수 없어요(") + kHz + " kHz). 48 kHz로 맞추고 다시 녹음해 주세요.";
}

inline bool readWav (const std::string& path, double& fs, std::vector<std::vector<float>>& ch)
{
    std::ifstream f (pathOf (path), std::ios::binary);
    std::vector<unsigned char> b ((std::istreambuf_iterator<char> (f)), std::istreambuf_iterator<char>());
    if (b.size() < 44 || std::memcmp (b.data(), "RIFF", 4) != 0 || std::memcmp (b.data() + 8, "WAVE", 4) != 0) return false;
    auto u16 = [&] (size_t p) { return (unsigned) (b[p] | (b[p + 1] << 8)); };
    auto u32 = [&] (size_t p) { return (unsigned) (b[p] | (b[p + 1] << 8) | (b[p + 2] << 16) | ((unsigned) b[p + 3] << 24)); };
    unsigned fmt = 0, nch = 0, bits = 0, rate = 0;
    size_t p = 12, dataPos = 0, dataLen = 0;
    while (p + 8 <= b.size())
    {
        const size_t len = (size_t) u32 (p + 4);
        const size_t avail = b.size() - (p + 8);
        if (std::memcmp (&b[p], "fmt ", 4) == 0)
        {
            if (len < 16 || avail < 16) return false;
            fmt = u16 (p + 8); nch = u16 (p + 10); rate = u32 (p + 12); bits = u16 (p + 22);
            if (fmt == 0xFFFE)
            {
                if (len < 40 || avail < 26) return false;
                fmt = u16 (p + 8 + 24);   // sub-format GUID starts with the tag
            }
        }
        else if (std::memcmp (&b[p], "data", 4) == 0)
        {
            dataPos = p + 8;
            dataLen = std::min (len, avail);
        }
        const size_t pad = len & (size_t) 1;
        if (len >= avail || pad > avail - len) break;
        p += 8 + len + pad;
    }
    if (dataPos == 0 || nch == 0 || rate == 0 || ! ((fmt == 1 && (bits == 16 || bits == 24 || bits == 32)) || (fmt == 3 && bits == 32))) return false;
    fs = rate;
    const size_t bps = bits / 8, frames = dataLen / (bps * nch);
    ch.assign (nch, std::vector<float> (frames));
    for (size_t i = 0; i < frames; ++i)
        for (unsigned c = 0; c < nch; ++c)
        {
            const unsigned char* s = &b[dataPos + (i * nch + c) * bps];
            float v = 0;
            if (fmt == 3)
            {
                std::memcpy (&v, s, 4);
                if (! std::isfinite (v)) v = 0.0f;      // one such value would spread over everything that is worked out from it
            }
            else if (bits == 16) v = (float) (int16_t) (s[0] | (s[1] << 8)) / 32768.0f;
            else if (bits == 24) v = (float) ((int32_t) ((s[0] << 8) | (s[1] << 16) | ((unsigned) s[2] << 24)) >> 8) / 8388608.0f;
            else { int32_t x; std::memcpy (&x, s, 4); v = (float) (x / 2147483648.0); }
            ch[c][i] = v;
        }
    return true;
}

inline bool writeWav (const std::string& path, double fs, const std::vector<std::vector<float>>& ch)
{
    if (ch.empty() || ch[0].empty() || ! std::isfinite (fs) || fs <= 0.0) return false;
    const uint64_t nch64 = (uint64_t) ch.size();
    uint64_t frames64 = (uint64_t) ch[0].size();
    for (size_t c = 1; c < ch.size(); ++c) frames64 = std::min<uint64_t> (frames64, (uint64_t) ch[c].size());
    const uint64_t dataLen64 = frames64 * nch64 * 4ull;
    if (frames64 == 0 || nch64 > 65535ull || dataLen64 > 0xFFFFFFFFull - 36ull) return false;
    std::ofstream f (pathOf (path), std::ios::binary);
    if (! f) return false;
    const unsigned nch = (unsigned) nch64, frames = (unsigned) frames64, dataLen = (unsigned) dataLen64;
    auto w32 = [&] (unsigned v) { f.write ((const char*) &v, 4); };
    auto w16 = [&] (unsigned v) { const uint16_t x = (uint16_t) v; f.write ((const char*) &x, 2); };
    f.write ("RIFF", 4); w32 (36 + dataLen); f.write ("WAVE", 4);
    f.write ("fmt ", 4); w32 (16); w16 (3); w16 (nch); w32 ((unsigned) fs); w32 ((unsigned) fs * nch * 4); w16 (nch * 4); w16 (32);
    f.write ("data", 4); w32 (dataLen);
    for (unsigned i = 0; i < frames; ++i)
        for (unsigned c = 0; c < nch; ++c) f.write ((const char*) &ch[c][i], 4);
    f.close();
    return (bool) f;
}

// prompts folder: start.wav, pos2.wav .. pos<K>.wav (before position 2..K), end.wav
inline int loadPrompts (const std::string& dir, int positions, Prompts& p)
{
    int count = 0;
    auto one = [&] (const std::string& name, Prompt& out)
    {
        std::vector<std::vector<float>> ch; double fs = 0;
        if (! readWav (dir + "\\" + name, fs, ch) || ch.empty() || ch[0].empty()) return;
        out.fs = fs; out.x.assign (ch[0].begin(), ch[0].end());
        ++count;
    };
    one ("start.wav", p.start);
    one ("end.wav", p.end);
    one ("again.wav", p.again);
    one ("stop.wav", p.stop);
    one ("phase2.wav", p.phase2);
    p.move.assign ((size_t) positions, {});
    for (int k = 1; k < positions; ++k) one ("pos" + std::to_string (k + 1) + ".wav", p.move[(size_t) k]);
    return count;
}

// ---------------------------------------------------------------------------------------------
// Analysis
inline std::vector<cd> spectrum (const std::vector<double>& x, size_t N)
{
    std::vector<cd> X (N, 0.0);
    for (size_t i = 0; i < x.size() && i < N; ++i) X[i] = x[i];
    fft (X, false);
    return X;
}

// regularised deconvolution of a recording segment with the known sweep spectrum
inline std::vector<double> deconvolve (const std::vector<float>& rec, size_t from, size_t len, const std::vector<cd>& S, double fs,
                                       const std::vector<cd>* micInv = nullptr)
{
    const size_t N = S.size();
    std::vector<cd> Y (N, 0.0);
    for (size_t i = 0; i < len && from + i < rec.size(); ++i) Y[i] = rec[from + i];
    fft (Y, false);
    double mx = 0; for (const auto& v : S) mx = std::max (mx, std::norm (v));
    const bool useCal = (micInv != nullptr && micInv->size() == N);
    for (size_t k = 0; k < N; ++k)
    {
        const double f = (double) std::min (k, N - k) * fs / (double) N;
        const double eps = (f < 15.0 || f > 21000.0 ? 1e-1 : 1e-5) * mx;
        Y[k] = Y[k] * std::conj (S[k]) / (std::norm (S[k]) + eps);
        if (useCal) Y[k] *= (*micInv)[k];
    }
    fft (Y, true);
    std::vector<double> h (N);
    for (size_t i = 0; i < N; ++i) h[i] = Y[i].real();
    return h;
}

inline std::vector<double> deconvolveBand (const std::vector<float>& rec, size_t from, size_t len,
                                           const std::vector<cd>& S, double fs, double f1Hz, double f2Hz,
                                           const std::vector<cd>* micInv = nullptr)
{
    const size_t N = S.size();
    std::vector<cd> Y (N, 0.0);
    for (size_t i = 0; i < len && from + i < rec.size(); ++i) Y[i] = rec[from + i];
    fft (Y, false);
    double mx = 0; for (const auto& v : S) mx = std::max (mx, std::norm (v));
    const double lo = f1Hz * 0.85, hi = f2Hz * 1.05;
    const bool useCal = (micInv != nullptr && micInv->size() == N);
    for (size_t k = 0; k < N; ++k)
    {
        const double f = (double) std::min (k, N - k) * fs / (double) N;
        const double eps = (f < lo || f > hi ? 1e-1 : 1e-5) * mx;
        Y[k] = Y[k] * std::conj (S[k]) / (std::norm (S[k]) + eps);
        if (useCal) Y[k] *= (*micInv)[k];
    }
    fft (Y, true);
    std::vector<double> h (N);
    for (size_t i = 0; i < N; ++i) h[i] = Y[i].real();
    return h;
}

// Window around the direct sound: starts kPreMs before the ipsilateral peak (rising half-Hann over
// the first kPreFadeMs: some contralateral energy arrives before the ipsilateral PEAK), keeps
// windowMs after it, falls over the last 1.5 ms. The same window (same start) is used for both ears.
inline constexpr double kPreMs = 2.5, kPreFadeMs = 1.5, kFadeOutMs = 1.5;

inline std::vector<float> windowIR (const std::vector<double>& h, long start, double scale, double fs, double windowMs, int taps)
{
    const int pre = (int) std::lround (kPreMs * 1e-3 * fs), preFade = (int) std::lround (kPreFadeMs * 1e-3 * fs);
    const int len = pre + (int) std::lround (windowMs * 1e-3 * fs), fadeOut = (int) std::lround (kFadeOutMs * 1e-3 * fs);
    std::vector<float> o ((size_t) taps, 0.0f);
    for (int i = 0; i < len && i < taps; ++i)
    {
        const long j = start + i;
        if (j < 0 || j >= (long) h.size()) continue;
        double w = 1.0;
        if (i < preFade) w = 0.5 - 0.5 * std::cos (kPi * i / preFade);
        if (i >= len - fadeOut) w = 0.5 + 0.5 * std::cos (kPi * (i - (len - fadeOut)) / fadeOut);
        o[(size_t) i] = (float) (h[(size_t) j] * w * scale);
    }
    return o;
}

// Interaural delay of the direct sound (microseconds): cross-correlation of the two ears below 1.5 kHz
// (raised-cosine to 3 kHz), the ipsilateral part taken 1 ms either side of its direct-sound peak,
// lags -0.2 .. +1 ms, 8x upsampled. Reflections arriving later do not enter.
// History (2026-12-17): the phase slope of contra/ipsi over 300 Hz - 1 kHz of the whole 6 ms window
// was bent by room reflections (a listener in the middle was told the sides differed by 152 us, and a
// 2 pi step gave "1722 us"). A 20 % onset threshold then jumped with the waveform shape (lab ears
// moved 1 degree read 79-321 us). This estimator rises smoothly with angle on SADIE heads (about
// 10 us per degree, 214-253 us at 26 degrees) and reads the user's front positions within 63 us L/R.
inline double itdUs (const std::vector<float>& ipsi, const std::vector<float>& contra, double fs)
{
    constexpr int U = 8;
    size_t n = 1; while (n < 2 * ipsi.size()) n <<= 1;
    const size_t nu = n * U;
    const double fsu = fs * U;
    auto prep = [&] (const std::vector<float>& h, bool lowpass)
    {
        std::vector<cd> X (n, 0.0);
        for (size_t i = 0; i < h.size() && i < n; ++i) X[i] = h[i];
        fft (X, false);
        std::vector<cd> Y (nu, 0.0);
        for (size_t k = 0; k <= n / 2; ++k)
        {
            const double f = double (k) * fs / double (n);
            double g = 1.0;
            if (lowpass) g = f < 1500.0 ? 1.0 : f < 3000.0 ? 0.5 + 0.5 * std::cos (kPi * (f - 1500.0) / 1500.0) : 0.0;
            Y[k] = X[k] * g * double (U) * (k == n / 2 ? 0.5 : 1.0);
        }
        for (size_t k = 1; k < n / 2; ++k) Y[nu - k] = std::conj (Y[k]);
        Y[nu - n / 2] = std::conj (Y[n / 2]);
        fft (Y, true);
        std::vector<double> y (nu);
        for (size_t i = 0; i < nu; ++i) y[i] = Y[i].real();
        return y;
    };
    const auto full = prep (ipsi, false), ip = prep (ipsi, true), co = prep (contra, true);
    size_t pk = 0;
    for (size_t i = 0; i < nu / 2; ++i) if (std::abs (full[i]) > std::abs (full[pk])) pk = i;
    const long half = (long) std::lround (1.0e-3 * fsu);
    const long a = std::max (0L, (long) pk - half), b = std::min ((long) nu, (long) pk + half);
    double best = -1e300; long lag = 0;
    for (long L = -(long) std::lround (0.2e-3 * fsu); L <= (long) std::lround (1.0e-3 * fsu); ++L)
    {
        if (a + L < 0 || b + L > (long) nu) continue;
        double v = 0.0;
        for (long i = a; i < b; ++i) v += ip[(size_t) i] * co[(size_t) (i + L)];
        if (v > best) { best = v; lag = L; }
    }
    return double (lag) / fsu * 1e6;
}

// How much later the direct sound reaches the far ear than the near one, in three bands (us), the mean of both loudspeakers. Only
// its first 2 ms count, so that no reflection has a say, and each band goes by itself: the lag grows the faster with nearness the
// lower the frequency (lagGrowth). In the 0.8-2.5 kHz band two fronts of one take agree within 0.5 % and fronts of different days
// within 1.1 % (recordings of 2026-12-19 to 26; itdUs, which hears the whole window: 1.9 %). All 0: no sound in the responses
struct LagBand { double lo, hi; };
inline constexpr LagBand kLagBands[3] = { { 500.0, 1500.0 }, { 800.0, 2500.0 }, { 1500.0, 4000.0 } };
using DirectLags = std::array<double, 3>;

inline DirectLags directLagsUs (const std::vector<float>& lFromL, const std::vector<float>& rFromL,
                                const std::vector<float>& lFromR, const std::vector<float>& rFromR, double fs)
{
    if (! (fs >= 12000.0)) return {};
    const double df = fs / 8192.0;
    const int k0 = std::max (1, (int) std::floor (0.7 * kLagBands[0].lo / df));
    const int k1 = std::min (4095, (int) std::ceil (1.4 * kLagBands[2].hi / df));
    if (k1 < k0) return {};
    const auto spectrum = [&] (const std::vector<float>& h, std::vector<cd>& H)
    {
        const size_t n = std::min (h.size(), (size_t) (14.6e-3 * fs));
        float most = 0.0f;
        for (size_t i = 0; i < n; ++i)
        {
            if (! std::isfinite (h[i])) return false;
            most = std::max (most, std::abs (h[i]));
        }
        if (! (most > 0.0f) || ! std::isfinite (most)) return false;
        size_t on = 0;
        while (std::abs (h[on]) <= 0.15f * most) ++on;
        const long from = std::max (0L, (long) ((double) on - 0.4e-3 * fs)), to = std::min ((long) h.size(), (long) ((double) on + 2.0e-3 * fs));
        const long in = (long) (0.3e-3 * fs), out = (long) (0.8e-3 * fs);
        H.assign ((size_t) (k1 - k0 + 1), 0.0);
        for (long i = from; i < to; ++i)
        {
            double x = h[(size_t) i];
            if (! std::isfinite (x)) return false;
            if (i - from < in)    x *= 0.5 * (1.0 - std::cos (kPi * ((double) (i - from) + 0.5) / (double) in));
            if (i >= to - out)    x *= 0.5 * (1.0 + std::cos (kPi * ((double) (i - (to - out)) + 0.5) / (double) out));
            const cd turn = std::polar (1.0, -2.0 * kPi * (double) i / 8192.0);
            cd z = x * std::polar (1.0, -2.0 * kPi * (double) i * (double) k0 / 8192.0);
            for (auto& bin : H) { bin += z; z *= turn; }
        }
        return true;
    };
    const auto lagOf = [&] (const std::vector<cd>& nearEar, const std::vector<cd>& farEar, const LagBand& b)
    {
        const int from = std::max (k0, (int) std::ceil (0.7 * b.lo / df)), to = std::min (k1, (int) std::floor (1.4 * b.hi / df));
        const double mid = std::sqrt (b.lo * b.hi), wide = 0.5 * std::log2 (b.hi / b.lo);
        std::vector<cd> X;
        X.reserve ((size_t) std::max (0, to - from + 1));
        for (int k = from; k <= to; ++k)
        {
            const cd x = farEar[(size_t) (k - k0)] * std::conj (nearEar[(size_t) (k - k0)]);
            const double off = std::log2 ((double) k * df / mid) / wide;
            X.push_back (x / std::sqrt (std::max (std::abs (x), 1.0e-30)) * std::exp (-off * off));
        }
        const auto agree = [&] (double us)                      // how well the bins agree that the far ear is this much later
        {
            const cd turn = std::polar (1.0, 2.0 * kPi * df * us * 1.0e-6);
            cd z = std::polar (1.0, 2.0 * kPi * df * (double) from * us * 1.0e-6);
            double sum = 0.0;
            for (const auto& x : X) { sum += x.real() * z.real() - x.imag() * z.imag(); z *= turn; }
            return sum;
        };
        double best = 0.0, most = -1.0e300;
        for (double us = -900.0; us <= 900.0; us += 20.0) if (const double v = agree (us); v > most) { most = v; best = us; }
        const double around = best;
        for (double us = around - 16.0; us <= around + 16.0; us += 4.0) if (const double v = agree (us); v > most) { most = v; best = us; }
        const double y0 = agree (best - 4.0), y2 = agree (best + 4.0), den = y0 - 2.0 * most + y2;
        return best + (den < 0.0 ? std::clamp (2.0 * (y0 - y2) / den, -4.0, 4.0) : 0.0);
    };
    std::vector<cd> LL, RL, LR, RR;
    if (! spectrum (lFromL, LL) || ! spectrum (rFromL, RL) || ! spectrum (lFromR, LR) || ! spectrum (rFromR, RR))
        return {};
    DirectLags us {};
    for (size_t b = 0; b < us.size(); ++b)
        us[b] = 0.5 * (lagOf (LL, RL, kLagBands[b]) + lagOf (RR, LR, kLagBands[b]));
    return us;
}

struct PositionResult
{
    bool ok = true;                                      // false: the sound broke off or was drowned, it is left out of everything
    bool drowned = false;                                // another sound was too loud
    std::vector<float> lFromL, rFromL, lFromR, rFromR;   // windowed IRs: <ear> from <speaker>
    std::array<std::vector<float>, 4> longIR;            // 150 ms windowed IRs: lFromL, rFromL, lFromR, rFromR
    std::array<std::vector<float>, 4> roomIR;            // temporary 450 ms IRs for Psychoacoustic FDW XTCE extraction (RAM only)
    double itdL = 0, itdR = 0, ildL = 0, ildR = 0, snr = 0, peakDb = 0;
    DirectLags lagsUs {};       // of the direct sound alone (directLagsUs); what the loudspeakers' distance is told by
    double overOthers = 99.0;   // how far the sweeps stand above every other sound at the far ear, dB (overOtherSoundsDb)
    double spkLagUs = 0;   // right speaker at the right ear minus left speaker at the left ear (common time base)
    // Acoustically self-calibrated listener head pose relative to the Front center poses (1 & 5):
    float  estXCm    = 0.0f;   // + = shifted right, - = shifted left
    float  estZCm    = 0.0f;   // + = leaned forward toward speakers
    float  estYawDeg = 0.0f;   // + = turned head right, - = turned head left
    double acDiffCm  = 0.0;    // angle-independent acoustic path difference c*(dMeanL - dMeanR), cm
    double acSumCm   = 0.0;    // angle-independent acoustic path sum -c*(dMeanL + dMeanR), cm
    // Calibrated optical webcam pose captured simultaneously during this zone's sweeps (when webcam active):
    bool   hasCamPose   = false;
    float  camXCm       = 0.0f;
    float  camYCm       = 0.0f;   // + = higher, - = lower (reclined/slouched)
    float  camZCm       = 0.0f;
    float  camYawDeg    = 0.0f;   // in the room, like estYawDeg (the camera itself reads 0 when somebody beside the seat looks at it)
    float  camStdXCm    = 0.0f;
    float  camStdYawDeg = 0.0f;
};

struct EarlyReflectionPeak
{
    double delayMs   = 0.0;    // arrival time after direct sound (ms)
    double extraCm   = 0.0;    // extra acoustic path length c * delay (cm)
    double relDb     = -99.0;  // peak magnitude relative to direct sound (dB)
    bool   isContra  = false;  // true = opposite-ear crosstalk reflection, false = same-ear reflection
};

struct Analysis
{
    Protocol protocol = Protocol::legacy5;
    double fs = 48000;
    int taps = 512;
    int longTaps = 0;
    std::vector<PositionResult> pos;
    std::vector<EarlyReflectionPeak> reflections;
    bool swapped = false;
    // Both speakers on one time base and one level (the right-speaker IRs moved by the measured
    // arrival difference, the recorder / PC clock difference removed): the per-ear 2x2 design needs it.
    // Written as XTCH version 2. False: each speaker on its own (version 1, symmetric design only).
    bool commonTime = false;
    bool matchedHintSchedule = false;
    double clockPpm = 0;   // recorder clock relative to the player, estimated from the repeated front position
    bool dropout = false;  // the error is a loudspeaker that fell silent within a sweep
    bool missing = false;  // the error is that not all of the sweeps were found
    double firstSec = 0;   // where the first left sweep begins in the recording
    double frontMeanItdUs = 0.0;   // mean direct-sound ITD across front poses (us)
    double frontItdDiffUs = 0.0;   // front (itdL - itdR) baseline (us)
    size_t frontIdx0 = 0, frontIdx1 = 0;
    std::vector<std::array<double, 9>> bandDb[2];   // per loudspeaker and pose: how strong its sweep arrived, in nine bands
    std::vector<double> apartMs;                    // per pose: how much later than planned the right one arrived after the left one
    uint32_t micCalMask  = 0;                       // bit0 = Left mic cal applied, bit1 = Right mic cal applied
    uint64_t micCalHashL = 0;
    uint64_t micCalHashR = 0;
    int numOk() const { return (int) std::count_if (pos.begin(), pos.end(), [] (const PositionResult& p) { return p.ok; }); }
    std::string error;
    std::string note;      // for the report: what could not be used of a recording that is good otherwise
};

// Delay of b relative to a, in samples (fractional): cross-correlation, 8x upsampled, |lag| <= maxLag
inline double lagSamples (const std::vector<float>& a, const std::vector<float>& b, double maxLag)
{
    constexpr int U = 8;
    size_t n = 1; while (n < 2 * std::max (a.size(), b.size())) n <<= 1;
    std::vector<cd> A (n, 0.0), B (n, 0.0);
    for (size_t i = 0; i < a.size(); ++i) A[i] = a[i];
    for (size_t i = 0; i < b.size(); ++i) B[i] = b[i];
    fft (A, false); fft (B, false);
    const size_t nu = n * U;
    std::vector<cd> X (nu, 0.0);
    for (size_t k = 0; k <= n / 2; ++k) X[k] = B[k] * std::conj (A[k]) * (k == n / 2 ? 0.5 : 1.0);
    for (size_t k = 1; k < n / 2; ++k) X[nu - k] = std::conj (X[k]);
    X[nu - n / 2] = std::conj (X[n / 2]);
    fft (X, true);
    auto at = [&] (long L) { return X[(size_t) ((L % (long) nu + (long) nu) % (long) nu)].real(); };
    const long M = (long) std::ceil (maxLag * U);
    long best = 0;
    for (long L = -M; L <= M; ++L) if (at (L) > at (best)) best = L;
    const double y0 = at (best - 1), y1 = at (best), y2 = at (best + 1), den = y0 - 2 * y1 + y2;
    const double frac = std::abs (den) > 1e-30 ? std::clamp (0.5 * (y0 - y2) / den, -0.5, 0.5) : 0.0;
    return ((double) best + frac) / U;
}

// h delayed by d samples (fractional, may be negative); what moves past either end is dropped
inline void delayIR (std::vector<float>& h, double d)
{
    size_t n = 1; while (n < 2 * h.size()) n <<= 1;
    std::vector<cd> X (n, 0.0);
    for (size_t i = 0; i < h.size(); ++i) X[i] = h[i];
    fft (X, false);
    for (size_t k = 0; k <= n / 2; ++k) X[k] *= std::polar (1.0, -2.0 * kPi * double (k) * d / double (n));
    X[n / 2] = X[n / 2].real();
    for (size_t k = 1; k < n / 2; ++k) X[n - k] = std::conj (X[k]);
    fft (X, true);
    for (size_t i = 0; i < h.size(); ++i) h[i] = (float) X[i].real();
}

// h with its lows delayed the way the engine delays the near loudspeaker's (lowAlignShare)
inline void delayLowIR (std::vector<float>& h, double seconds, double fs)
{
    if (h.empty() || std::abs (seconds) < 1.0e-9) return;
    size_t n = 1; while (n < 2 * h.size()) n <<= 1;
    std::vector<cd> X (n, 0.0);
    for (size_t i = 0; i < h.size(); ++i) X[i] = h[i];
    fft (X, false);
    for (size_t k = 0; k <= n / 2; ++k)
    {
        const double f = double (k) * fs / double (n);
        X[k] *= std::polar (1.0, -2.0 * kPi * f * seconds * lowAlignShare (f));
    }
    X[n / 2] = X[n / 2].real();
    for (size_t k = 1; k < n / 2; ++k) X[n - k] = std::conj (X[k]);
    fft (X, true);
    for (size_t i = 0; i < h.size(); ++i) h[i] = (float) X[i].real();
}

inline const char* const kOneEarSilent = "한쪽 귀 마이크의 소리가 거의 녹음되지 않았어요. 마이크 플러그가 끝까지 꽂혔는지, "
                                         "녹음기의 플러그인 파워가 켜졌는지 확인하고 다시 재 주세요.";
inline const char* const kBothTheSame  = "왼쪽과 오른쪽 녹음이 똑같아요. 녹음기가 스테레오로 녹음하는지, 마이크 플러그가 "
                                         "스테레오(링이 두 개)인지 확인하고 다시 재 주세요.";

// cancel (optional): checked between the expensive steps; a cancelled analysis returns an error.
// What a response holds before the direct sound is no part of it: a machine, a voice, the room itself. How far the sound of
// both loudspeakers at the far ear stands above that, in the worst of the three octaves from 250 Hz in which the separation
// is made (dB). On 2026-12-25 something in the room began to hum after the fourth of eight poses and left 2 to 5 dB at 500-1000
// Hz. Over all frequencies the sweeps still stood 33 dB above it, so the recording was called good, and the filter made from
// it separated 2 to 5 dB less. In the good poses of every recording read until then it was 11 to 60 dB.
constexpr double kDrownedDb = 8.5;
inline double overOtherSoundsDb (const std::vector<double>& fromLeft, size_t atLeft, const std::vector<double>& fromRight, size_t atRight, double fs, double sweepSec = 2.4)
{
    const size_t len = (size_t) std::lround (0.150 * fs), early = (size_t) std::lround (0.205 * fs), pre = (size_t) std::lround (0.002 * fs);
    if (atLeft < early || atRight < early) return 99.0;
    size_t n = 1;
    while (n < len) n <<= 1;
    // On short exponential sweeps (e.g. 1.2 s quick-front: 2nd harmonic at -120.4 ms, 3rd at -190.8 ms), loudspeaker
    // harmonic impulses fall inside [-205 ms, -55 ms]. Mask +-10 ms around m=2..4 harmonic arrival times in the noise
    // window and rescale by kept fraction so broadband room hum is unchanged while speaker THD cannot false-trigger.
    std::vector<double> noiseMask (len, 1.0);
    double kept = (double) len;
    if (sweepSec > 0.1)
    {
        const double L = sweepSec / std::log (Sequence::f2 / Sequence::f1);
        const double halfW = 0.010 * fs;
        for (int m = 2; m <= 4; ++m)
        {
            const double hIdx = (double) early - L * std::log ((double) m) * fs;
            const long i0 = std::max<long> (0, (long) std::floor (hIdx - halfW));
            const long i1 = std::min<long> ((long) len - 1, (long) std::ceil (hIdx + halfW));
            for (long i = i0; i <= i1; ++i)
            {
                if (noiseMask[(size_t) i] > 0.0) { noiseMask[(size_t) i] = 0.0; kept -= 1.0; }
            }
        }
    }
    const double noiseScale = (double) len / std::max (0.5 * (double) len, kept);
    std::array<double, 3> sound {}, others {};
    auto add = [&] (const std::vector<double>& h, size_t from, std::array<double, 3>& to, bool maskHarmonics)
    {
        std::vector<cd> b (n, 0.0);
        for (size_t i = 0; i < len && from + i < h.size(); ++i)
            b[i] = maskHarmonics ? h[from + i] * noiseMask[i] : h[from + i];
        fft (b, false);
        const double mul = maskHarmonics ? noiseScale : 1.0;
        for (size_t k = 1; k < n / 2; ++k)
            if (const double f = (double) k * fs / (double) n; f >= 250.0 && f < 2000.0)
                to[f < 500.0 ? 0 : f < 1000.0 ? 1 : 2] += std::norm (b[k]) * mul;
    };
    add (fromLeft,  atLeft  - pre,   sound,  false);
    add (fromRight, atRight - pre,   sound,  false);
    add (fromLeft,  atLeft  - early, others, true);
    add (fromRight, atRight - early, others, true);
    double worst = 99.0;
    for (size_t b = 0; b < 3; ++b)
        worst = std::min (worst, 10.0 * std::log10 (std::max (sound[b] / (others[b] + 1.0e-30) - 1.0, 1.0e-3)));
    return worst;
}

// partly: a pose in which the sound broke off is left out (PositionResult::ok) instead of refusing the whole recording
inline Analysis analyze (std::vector<std::vector<float>> rec, double fs, const Sequence& s, double windowMs = 6.0,
                         const std::atomic<bool>* cancel = nullptr, bool partly = false,
                         double halfAngleDeg = 25.9, double speakerDistCm = 200.0,
                         const xtc::miccal::DualMicCal* micCal = nullptr)
{
    Analysis a;
    a.protocol = s.protocol;
    a.fs = fs;
    if (const auto coarse = recordingTooCoarse (fs); ! coarse.empty()) { a.error = coarse; return a; }
    if (rec.size() < 2) { a.error = "스테레오 녹음이 아니에요. 녹음기가 스테레오로 녹음하는지 확인해 주세요."; return a; }
    {
        float loudest = 0.0f, apart = 0.0f, loud[2] = {};
        for (size_t c = 0; c < 2; ++c)
        {
            std::vector<float> some;
            for (size_t i = 0; i < rec[c].size(); ++i)
            {
                loudest = std::max (loudest, std::abs (rec[c][i]));
                if (i % 7 == 0) some.push_back (std::abs (rec[c][i]));
            }
            if (some.empty()) continue;
            const auto tenth = some.begin() + (ptrdiff_t) (some.size() * 9 / 10);      // what the loudest tenth exceeds: no bump counts
            std::nth_element (some.begin(), tenth, some.end());
            loud[c] = *tenth;
        }
        for (size_t i = 0; i < rec[0].size() && i < rec[1].size(); ++i)
            apart = std::max (apart, std::abs (rec[0][i] - rec[1][i]));
        if (! (loudest > 1.0e-7f))
            a.error = "녹음에 소리가 거의 없어요. 마이크 플러그가 꽂혔는지, 녹음기의 플러그인 파워가 켜졌는지 확인해 주세요.";
        else if (std::min (loud[0], loud[1]) < 0.01f * std::max (loud[0], loud[1]))    // each ear has a loudspeaker of its own: they are never so different
            a.error = kOneEarSilent;
        else if (apart < 0.01f * loudest)
            a.error = kBothTheSame;
        if (! a.error.empty())
            return a;
    }
    if (rec[0].size() < (size_t) ((s.startR (s.positions - 1) + s.sweepSec + 1.0 - s.startL (0)) * fs))
    { a.error = "녹음이 너무 짧아요. 시작하기 전에 녹음을 켜고, 끝났다는 안내가 나온 뒤에 멈춰 주세요."; return a; }
    auto cancelled = [&] { if (cancel != nullptr && cancel->load()) { a.error = "분석을 멈췄어요."; return true; } return false; };
    const auto sweep = makeSweep (fs, 1.0, s.sweepSec);
    const size_t sweepN = sweep.size();

    // 1) find every sweep: matched deconvolution over the whole recording, in overlapping chunks
    size_t N = 1; while (N < std::min ((size_t) (16.0 * fs), rec[0].size()) + sweepN) N <<= 1;
    const auto S = spectrum (sweep, N);
    std::vector<double> env (rec[0].size(), 0.0);
    const size_t hop = N - sweepN;
    for (size_t from = 0; from < rec[0].size(); from += hop)
    {
        if (cancelled()) return a;
        const auto h0 = deconvolve (rec[0], from, N, S, fs), h1 = deconvolve (rec[1], from, N, S, fs);
        for (size_t i = 0; i < hop && from + i < env.size(); ++i) env[from + i] = std::abs (h0[i]) + std::abs (h1[i]);
    }
    const double mx = *std::max_element (env.begin(), env.end());
    if (! (mx > 1e-9))
    { a.error = "녹음에 소리가 거의 없어요. 마이크 플러그가 꽂혔는지, 녹음기의 플러그인 파워가 켜졌는지 확인해 주세요."; return a; }
    // Noise alone has peaks as well, of four times its middle. A sweep stands out by hundreds
    double floorOf = 0.0;
    {
        std::vector<double> some;
        for (size_t i = 0; i < env.size(); i += 61) some.push_back (env[i]);
        std::nth_element (some.begin(), some.begin() + (ptrdiff_t) (some.size() / 2), some.end());
        floorOf = some[some.size() / 2];
    }
    std::vector<size_t> peaks;
    for (size_t i = 0; i < env.size() && mx > 15.0 * floorOf; ++i)
    {
        if (env[i] < 0.3 * mx) continue;
        if (! peaks.empty() && i - peaks.back() < (size_t) (1.0 * fs)) { if (env[i] > env[peaks.back()]) peaks.back() = i; continue; }
        peaks.push_back (i);
    }
    // the sweeps arrive in a known pattern: find the first index whose followers match the schedule
    std::vector<double> sched;
    for (int k = 0; k < s.positions; ++k) { sched.push_back (s.startL (k)); sched.push_back (s.startR (k)); }
    size_t first = SIZE_MAX;
    for (size_t i = 0; i < peaks.size() && first == SIZE_MAX; ++i)
    {
        int hits = 0;
        for (double t : sched)
        {
            const double want = (double) peaks[i] + (t - sched[0]) * fs;
            for (size_t p : peaks) if (std::abs ((double) p - want) < 0.12 * fs) { ++hits; break; }
        }
        if (hits == (int) sched.size()) first = peaks[i];
    }
    std::vector<char> found (sched.size(), 1);
    if (first == SIZE_MAX && partly)
    {
        // Some are missing, perhaps the first ones: the place of the pattern that explains the most of the others. The true one
        // explains them all; with poses at equal distances one pose off leaves one out, unless a whole pose is missing at the
        // beginning or the end. Then the place has to be known (heardAfterSec)
        const double lo = s.heardAfterSec < 0.0 ? 0.0 : std::max (0.0, (sched[0] + s.heardAfterSec - 0.6) * fs);
        const double hi = s.heardAfterSec < 0.0 ? 1.0e18 : std::max (lo, (sched[0] + s.heardAfterSec + 1.0) * fs);
        auto fits = [&] (double zero, std::vector<char>* which)
        {
            int n = 0;
            for (size_t j = 0; j < sched.size(); ++j)
            {
                bool any = false;
                for (size_t p : peaks) any = any || std::abs ((double) p - zero - (sched[j] - sched[0]) * fs) < 0.12 * fs;
                if (which != nullptr) (*which)[j] = any ? 1 : 0;
                n += any ? 1 : 0;
            }
            return n;
        };
        std::vector<std::pair<int, double>> places;
        for (size_t p : peaks)
            for (double t : sched)
                if (const double zero = (double) p - (t - sched[0]) * fs; zero >= lo && zero <= hi)
                    places.push_back ({ fits (zero, nullptr), zero });
        const auto best = std::max_element (places.begin(), places.end(), [] (const auto& u, const auto& v) { return u.first < v.first; });
        int second = 0;
        if (best != places.end())
            for (const auto& [n, zero] : places) if (std::abs (zero - best->second) > 0.5 * fs) second = std::max (second, n);
        if (best != places.end() && best->first > second && (s.heardAfterSec >= 0.0 || best->first + 6 >= (int) sched.size()))
        {
            first = (size_t) std::lround (best->second);
            fits (best->second, &found);
        }
    }
    if (first == SIZE_MAX)
    {
        a.error = "녹음에서 측정음 " + std::to_string (sched.size()) + "개를 다 찾지 못했어요(찾은 소리 " + std::to_string (peaks.size())
                + "개). 시작하기 전에 녹음을 켜고, 끝났다는 안내가 나온 뒤에 멈췄는지 확인해 주세요.";
        a.missing = true;
        return a;
    }

    a.firstSec = (double) first / fs;

    // 2) per sweep: precise IR of both ears
    const double needMs = std::max (10.7, kPreMs + windowMs + 0.1);
    a.taps = 1; while (a.taps < (int) std::lround (needMs * 1e-3 * fs)) a.taps <<= 1;
    a.longTaps = 1; while (a.longTaps < (int) std::lround ((kPreMs + kLongWindowMs + 2.5) * 1e-3 * fs)) a.longTaps <<= 1;
    const int pre = (int) std::lround (kPreMs * 1e-3 * fs), win = (int) std::lround (windowMs * 1e-3 * fs);
    size_t Ns = 1; while (Ns < sweepN + (size_t) (1.5 * fs)) Ns <<= 1;
    const auto Ss = spectrum (sweep, Ns);
    std::vector<cd> micInv[2];
    if (micCal != nullptr && micCal->anyValid())
    {
        if (micCal->left.valid)  micCal->left.buildInverseSpectrum  (Ns, fs, micInv[0]);
        if (micCal->right.valid) micCal->right.buildInverseSpectrum (Ns, fs, micInv[1]);
        a.micCalMask  = micCal->mask();
        a.micCalHashL = micCal->hashL();
        a.micCalHashR = micCal->hashR();
    }
    const size_t lead = (size_t) (0.3 * fs), after = (size_t) (s.afterSec() * fs);
    if (first < lead + (size_t) (0.02 * fs))
    { a.error = "녹음이 첫 측정음과 거의 동시에 시작됐어요. 조금 더 일찍 녹음을 켜고 다시 재 주세요."; return a; }

    struct Raw { std::vector<double> ear[2]; size_t peak[2]; double level = 0; size_t seg = 0; };   // seg: IR index 0 in the recording
    auto measure = [&] (double schedT, bool applyCal = true) -> Raw
    {
        const double want = (double) first + (schedT - sched[0]) * fs;
        size_t at = (size_t) std::max (0.0, want);
        for (size_t p : peaks) if (std::abs ((double) p - want) < 0.12 * fs) { at = p; break; }
        Raw r;
        r.seg = at > lead ? at - lead : 0;
        const size_t effLead = at - r.seg;
        const size_t srchHalf = (size_t) (0.01 * fs);
        for (int c = 0; c < 2; ++c)
        {
            // recording level while this sweep plays (bumps before the start do not count)
            for (size_t i = r.seg; i < at + sweepN + after && i < rec[(size_t) c].size(); ++i)
                r.level = std::max (r.level, (double) std::abs (rec[(size_t) c][i]));
            const std::vector<cd>* invPtr = (applyCal && ! micInv[c].empty()) ? &micInv[c] : nullptr;
            r.ear[c] = deconvolve (rec[(size_t) c], r.seg, sweepN + after, Ss, fs, invPtr);
            size_t pk = std::min (effLead, r.ear[c].size() > 0 ? r.ear[c].size() - 1 : 0);
            double m = 0;
            const size_t sLo = effLead > srchHalf ? effLead - srchHalf : 0;
            const size_t sHi = std::min (r.ear[c].size(), effLead + srchHalf);
            for (size_t i = sLo; i < sHi; ++i)
                if (std::abs (r.ear[c][i]) > m) { m = std::abs (r.ear[c][i]); pk = i; }
            r.peak[c] = pk;
        }
        return r;
    };
    auto cut = [&] (const std::vector<double>& h, size_t start, double scale)
    {
        return windowIR (h, (long) start, scale, fs, windowMs, a.taps);
    };
    auto cutLong = [&] (const std::vector<double>& h, size_t start, double scale)
    {
        return windowIR (h, (long) start, scale, fs, kLongWindowMs, a.longTaps);
    };
    const int roomTaps = (s.positions >= 2) ? (int) std::lround (0.460 * fs) : 0;
    auto cutRoom = [&] (const std::vector<double>& h, size_t start, double scale)
    {
        return (roomTaps > 0) ? windowIR (h, (long) start, scale, fs, 450.0, roomTaps) : std::vector<float> {};
    };
    auto energyDb = [&] (const std::vector<double>& h, size_t from, size_t to)
    {
        double e = 0; for (size_t i = from; i < to && i < h.size(); ++i) e += h[i] * h[i];
        return 10.0 * std::log10 (e / std::max<size_t> (1, to - from) + 1e-30);
    };

    // channel check on the first left-speaker sweep: the left ear must hear it first and loudest
    // (run BEFORE mic calibration so L/R swap is resolved first and calL always calibrates Left ear!)
    {
        size_t j = 0;
        while (j + 2 < sched.size() && ! found[j]) j += 2;
        const auto r = measure (sched[j], false);
        const double eL = energyDb (r.ear[0], r.peak[0] - pre, r.peak[0] + win), eR = energyDb (r.ear[1], r.peak[1] - pre, r.peak[1] + win);
        if (r.peak[1] < r.peak[0] && eR > eL) { std::swap (rec[0], rec[1]); a.swapped = true; }
    }

    // 2b) Per-sweep mid-sweep dropout check (9 overlapping 1-octave bands across 80 Hz .. 15 kHz):
    //     catches speaker/HDMI/eARC dropouts that kill low/mid frequencies while leaving high-frequency
    //     tails strong enough to pass broadband deconvolution peak detection (e.g. 40-1060 Hz mute).
    struct SweepBandSpec { double fLo, fHi; };
    static constexpr SweepBandSpec kDropoutBands[] = {
        {   80.0,   160.0 },
        {  140.0,   280.0 },
        {  250.0,   500.0 },
        {  450.0,   900.0 },
        {  800.0,  1600.0 },
        { 1400.0,  2800.0 },
        { 2500.0,  5000.0 },
        { 4500.0,  9000.0 },
        { 7500.0, 15000.0 }
    };
    static constexpr size_t kNumDropoutBands = sizeof (kDropoutBands) / sizeof (kDropoutBands[0]);
    size_t nDropoutBands = 0;
    while (nDropoutBands < kNumDropoutBands && kDropoutBands[nDropoutBands].fHi <= 0.45 * fs)
        ++nDropoutBands;

    auto medianOf = [] (std::vector<double> v) -> double
    {
        if (v.empty()) return -120.0;
        std::sort (v.begin(), v.end());
        const size_t m = v.size() / 2;
        return (v.size() & 1u) ? v[m] : 0.5 * (v[m - 1] + v[m]);
    };

    auto makeDropoutMsg = [] (int zoneIdx, int spkIdx, double fLo, double fHi) -> std::string
    {
        return "재는 도중 스피커 소리가 잠깐 끊겼어요(" + std::to_string (zoneIdx + 1) + "번째 자세, "
             + (spkIdx == 0 ? "왼쪽" : "오른쪽") + " 스피커, "
             + std::to_string ((int) std::lround (fLo)) + "~" + std::to_string ((int) std::lround (fHi))
             + " Hz). 출력 장치의 연결을 확인하고 다시 재 주세요.";
    };

    auto checkSweepContinuity = [&] (int zoneIdx, int spkIdx, const Raw& r,
                                     std::array<double, kNumDropoutBands>& outPsd,
                                     std::string& outErr) -> bool
    {
        outPsd.fill (0.0);
        if (nDropoutBands < 4) return true;

        const int ipsiCh = spkIdx;
        const auto& h = r.ear[ipsiCh];
        const size_t pk = r.peak[ipsiCh];
        if (h.empty() || pk >= h.size()) return true;

        // A) Deconvolved per-band SNR & PSD on direct+early window vs pre-impulse noise windows
        const size_t sigStart = pk > (size_t) pre ? pk - (size_t) pre : 0;
        const size_t sigLen   = std::min (h.size() - sigStart, (size_t) pre + (size_t) std::lround (0.025 * fs));
        if (sigLen < 64) return true;
        size_t nFft = 1;
        while (nFft < std::max<size_t> (sigLen, 4096)) nFft <<= 1;

        std::vector<double> winTaper (sigLen, 1.0);
        const size_t taper = std::max<size_t> (4, sigLen / 20);
        for (size_t i = 0; i < taper && i < sigLen; ++i)
        {
            const double w = 0.5 - 0.5 * std::cos (kPi * (double) i / (double) taper);
            winTaper[i] = w;
            winTaper[sigLen - 1 - i] = w;
        }

        auto bandPowers = [&] (size_t startIdx, std::array<double, kNumDropoutBands>& pwr,
                               std::array<int, kNumDropoutBands>& bins)
        {
            std::vector<cd> buf (nFft, 0.0);
            for (size_t i = 0; i < sigLen && startIdx + i < h.size(); ++i)
                buf[i] = h[startIdx + i] * winTaper[i];
            fft (buf, false);
            pwr.fill (0.0);
            bins.fill (0);
            const double df = fs / (double) nFft;
            for (size_t k = 1; k <= nFft / 2; ++k)
            {
                const double f = (double) k * df;
                const double m2 = std::norm (buf[k]);
                for (size_t b = 0; b < nDropoutBands; ++b)
                {
                    if (f >= kDropoutBands[b].fLo && f <= kDropoutBands[b].fHi)
                    {
                        pwr[b] += m2;
                        ++bins[b];
                    }
                }
            }
        };

        std::array<double, kNumDropoutBands> pSig {}, pNoise {};
        std::array<int, kNumDropoutBands> binCnt {}, dummyCnt {};
        bandPowers (sigStart, pSig, binCnt);

        const size_t nBegin = pk > (size_t) (0.24 * fs) ? pk - (size_t) (0.24 * fs) : 0;
        const size_t nEnd   = pk > (size_t) (0.04 * fs) ? pk - (size_t) (0.04 * fs) : 0;
        int noiseWins = 0;
        for (size_t pos = nBegin; pos + sigLen <= nEnd && noiseWins < 6; pos += sigLen)
        {
            std::array<double, kNumDropoutBands> pn {};
            bandPowers (pos, pn, dummyCnt);
            for (size_t b = 0; b < nDropoutBands; ++b) pNoise[b] += pn[b];
            ++noiseWins;
        }
        if (noiseWins > 0)
            for (size_t b = 0; b < nDropoutBands; ++b) pNoise[b] /= (double) noiseWins;

        std::array<double, kNumDropoutBands> snrDb {}, psdDb {};
        std::vector<double> psdVec;
        psdVec.reserve (nDropoutBands);
        for (size_t b = 0; b < nDropoutBands; ++b)
        {
            snrDb[b] = 10.0 * std::log10 ((pSig[b] + 1e-30) / (pNoise[b] + 1e-30));
            psdDb[b] = 10.0 * std::log10 ((pSig[b] / (double) std::max (1, binCnt[b])) + 1e-30);
            outPsd[b] = psdDb[b];
            psdVec.push_back (psdDb[b]);
        }
        const double medPsdDb = medianOf (psdVec);

        // B) Raw time-sliced sweep continuity (60 Hz 1-pole HPF rejects HVAC/sub rumble)
        bool hasRaw = false;
        double rawNoiseDb = -120.0, rawMedDb = -120.0;
        std::array<double, kNumDropoutBands> rawBandDb {};
        const size_t sw0 = r.seg + pk;
        const size_t preRaw = (size_t) std::lround (0.25 * fs);
        if (sw0 >= preRaw && sw0 + sweepN <= rec[(size_t) ipsiCh].size())
        {
            hasRaw = true;
            const size_t totalRaw = preRaw + sweepN;
            std::vector<double> hp (totalRaw, 0.0);
            const double aHp = std::exp (-2.0 * kPi * 60.0 / fs);
            double prevX = (double) rec[(size_t) ipsiCh][sw0 - preRaw];
            double prevY = 0.0;
            for (size_t i = 0; i < totalRaw; ++i)
            {
                const double x = (double) rec[(size_t) ipsiCh][sw0 - preRaw + i];
                const double y = aHp * (prevY + x - prevX);
                hp[i] = y;
                prevX = x;
                prevY = y;
            }
            auto rmsDbSlice = [&] (size_t fromIdx, size_t toIdx) -> double
            {
                if (toIdx <= fromIdx || fromIdx >= hp.size()) return -120.0;
                toIdx = std::min (toIdx, hp.size());
                double e = 0.0;
                for (size_t i = fromIdx; i < toIdx; ++i) e += hp[i] * hp[i];
                return 10.0 * std::log10 (e / (double) std::max<size_t> (1, toIdx - fromIdx) + 1e-24);
            };
            const double n1 = rmsDbSlice ((size_t) (0.01 * fs), (size_t) (0.09 * fs));
            const double n2 = rmsDbSlice ((size_t) (0.11 * fs), (size_t) (0.19 * fs));
            rawNoiseDb = std::min (n1, n2);

            const double logSpan = std::log (Sequence::f2 / Sequence::f1);
            std::vector<double> rawVec;
            rawVec.reserve (nDropoutBands);
            for (size_t b = 0; b < nDropoutBands; ++b)
            {
                const double tLo = s.sweepSec * std::log (kDropoutBands[b].fLo / Sequence::f1) / logSpan;
                const double tHi = s.sweepSec * std::log (kDropoutBands[b].fHi / Sequence::f1) / logSpan;
                const size_t i0 = preRaw + (size_t) std::lround (std::max (0.0, tLo) * fs);
                const size_t i1 = preRaw + (size_t) std::lround (std::min (s.sweepSec, tHi) * fs);
                rawBandDb[b] = rmsDbSlice (i0, i1);
                rawVec.push_back (rawBandDb[b]);
            }
            rawMedDb = medianOf (rawVec);
        }

        double failLo = 1e9, failHi = 0.0;
        bool anyFail = false;
        for (size_t b = 0; b < nDropoutBands; ++b)
        {
            const double snrLim = (b == 0) ? 8.0 : 10.0;
            const double dipLim = (b == 0) ? 20.0 : 16.0;
            const double absLim = (b == 0) ? 36.0 : 32.0;
            const bool failNoise = (noiseWins > 0 && snrDb[b] < snrLim && psdDb[b] < medPsdDb - dipLim);
            const bool failHole  = (psdDb[b] < medPsdDb - absLim);
            const bool failRaw   = (hasRaw && b >= 1 && rawMedDb > rawNoiseDb + 16.0
                                    && rawBandDb[b] < rawNoiseDb + 6.0 && rawBandDb[b] < rawMedDb - 15.0);
            if (failNoise || failHole || failRaw)
            {
                anyFail = true;
                failLo = std::min (failLo, kDropoutBands[b].fLo);
                failHi = std::max (failHi, kDropoutBands[b].fHi);
            }
        }
        if (anyFail)
        {
            outErr = makeDropoutMsg (zoneIdx, spkIdx, failLo, failHi);
            return false;
        }
        return true;
    };

    std::vector<std::array<double, kNumDropoutBands>> spkBandPsd[2];
    spkBandPsd[0].resize ((size_t) s.positions);
    spkBandPsd[1].resize ((size_t) s.positions);

    std::vector<double> winL, winR;   // window starts in the recording (samples), per position
    for (int k = 0; k < s.positions; ++k)
    {
        if (cancelled()) return a;
        PositionResult pr;
        auto leaveOut = [&]
        {
            pr.ok = false;
            for (auto* h : { &pr.lFromL, &pr.rFromL, &pr.lFromR, &pr.rFromR }) h->assign ((size_t) a.taps, 0.0f);
            for (auto& h : pr.longIR) h.assign ((size_t) a.longTaps, 0.0f);
            winL.push_back (0.0);
            winR.push_back (0.0);
            a.pos.push_back (std::move (pr));
        };
        if (! found[(size_t) (2 * k)] || ! found[(size_t) (2 * k + 1)]) { leaveOut(); continue; }
        const auto rl = measure (s.startL (k)), rr = measure (s.startR (k));
        if (std::string why; ! checkSweepContinuity (k, 0, rl, spkBandPsd[0][(size_t) k], why) || ! checkSweepContinuity (k, 1, rr, spkBandPsd[1][(size_t) k], why))
        {
            if (partly) { leaveOut(); continue; }
            a.error = why;
            a.dropout = true;
            return a;
        }
        // window both ears from the ipsilateral direct sound (keeps the interaural delay)
        const size_t sl = rl.peak[0] >= (size_t) pre ? rl.peak[0] - (size_t) pre : 0;
        const size_t sr = rr.peak[1] >= (size_t) pre ? rr.peak[1] - (size_t) pre : 0;
        // one level for both speakers (the left sweep's): the speaker level difference stays in the
        // file. Each ear's own ratio (right speaker / left speaker at that ear) is then free of the
        // microphone, which the per-ear design relies on. (Until 2026-12-17 each speaker was scaled
        // by its own ipsilateral peak, which mixed the two microphones' sensitivities into it.)
        const double gl = 1.0 / std::max (1e-12, std::abs (rl.ear[0][rl.peak[0]]));
        pr.lFromL = cut (rl.ear[0], sl, gl); pr.rFromL = cut (rl.ear[1], sl, gl);
        pr.lFromR = cut (rr.ear[0], sr, gl); pr.rFromR = cut (rr.ear[1], sr, gl);
        pr.longIR = { cutLong (rl.ear[0], sl, gl), cutLong (rl.ear[1], sl, gl),
                      cutLong (rr.ear[0], sr, gl), cutLong (rr.ear[1], sr, gl) };
        if (roomTaps > 0)
            pr.roomIR = { cutRoom (rl.ear[0], sl, gl), cutRoom (rl.ear[1], sl, gl),
                          cutRoom (rr.ear[0], sr, gl), cutRoom (rr.ear[1], sr, gl) };
        winL.push_back ((double) (rl.seg + sl));
        winR.push_back ((double) (rr.seg + sr));
        pr.itdL = itdUs (pr.lFromL, pr.rFromL, fs);
        pr.itdR = itdUs (pr.rFromR, pr.lFromR, fs);
        pr.lagsUs = directLagsUs (pr.lFromL, pr.rFromL, pr.lFromR, pr.rFromR, fs);
        pr.ildL = energyDb (rl.ear[1], sl, sl + (size_t) (pre + win)) - energyDb (rl.ear[0], sl, sl + (size_t) (pre + win));
        pr.ildR = energyDb (rr.ear[0], sr, sr + (size_t) (pre + win)) - energyDb (rr.ear[1], sr, sr + (size_t) (pre + win));
        // Symmetric L/R SNR using a sliding-min noise floor inside [-145 ms, -55 ms] before direct peak:
        // stays strictly clear of the 2nd harmonic distortion impulse (-240.8 ms for a 2.4 s 20 Hz-20 kHz log sweep).
        auto earSnrDb = [&] (const std::vector<double>& ear, size_t pk, size_t start) -> double
        {
            const size_t nWin   = (size_t) std::max (1, pre + win);
            const size_t nOffHi = (size_t) std::lround (0.145 * fs);
            const size_t nOffLo = (size_t) std::lround (0.055 * fs);
            const size_t nStep  = std::max<size_t> (1, nWin / 4);
            double sigE = 0.0;
            for (size_t i = start; i < start + nWin && i < ear.size(); ++i)
                sigE += ear[i] * ear[i];
            double noiE = 1.0e30;
            if (pk > nOffHi && pk > nOffLo + nWin)
            {
                const size_t nStart = pk - nOffHi;
                const size_t nEnd   = pk - nOffLo;
                for (size_t st = nStart; st + nWin <= nEnd; st += nStep)
                {
                    double e = 0.0;
                    for (size_t i = 0; i < nWin; ++i)
                        e += ear[st + i] * ear[st + i];
                    if (e < noiE) noiE = e;
                }
            }
            if (noiE >= 1.0e29)
            {
                noiE = 0.0;
                const size_t fb = pk > (size_t) (0.10 * fs) ? pk - (size_t) (0.10 * fs) : 0;
                for (size_t i = 0; i < nWin && fb + i < ear.size(); ++i)
                    noiE += ear[fb + i] * ear[fb + i];
            }
            return 10.0 * std::log10 ((sigE + 1e-30) / (noiE + 1e-30));
        };
        pr.snr = std::min (earSnrDb (rl.ear[0], rl.peak[0], sl), earSnrDb (rr.ear[1], rr.peak[1], sr));
        pr.peakDb = 20.0 * std::log10 (std::max (rl.level, rr.level) + 1e-12);
        pr.overOthers = overOtherSoundsDb (rl.ear[1], rl.peak[0], rr.ear[0], rr.peak[1], fs, s.sweepSec);
        a.pos.push_back (std::move (pr));
    }

    static_assert (kNumDropoutBands == 9, "Analysis::bandDb");
    for (int spk = 0; spk < 2; ++spk) a.bandDb[spk] = spkBandPsd[spk];

    // 2c) Cross-sweep consistency per speaker & octave band (catches shorter partial dropouts on any single sweep)
    if (s.positions >= 2 && nDropoutBands >= 4)
    {
        for (int spk = 0; spk < 2; ++spk)
        {
            std::array<double, kNumDropoutBands> spkMed {};
            for (size_t b = 0; b < nDropoutBands; ++b)
            {
                std::vector<double> vals;
                vals.reserve ((size_t) s.positions);
                for (int k = 0; k < s.positions; ++k) if (a.pos[(size_t) k].ok) vals.push_back (spkBandPsd[spk][(size_t) k][b]);
                spkMed[b] = medianOf (std::move (vals));
            }
            for (int k = 0; k < s.positions; ++k)
            {
                if (! a.pos[(size_t) k].ok) continue;
                double failLo = 1e9, failHi = 0.0;
                bool anyDrop = false;
                for (size_t b = 0; b < nDropoutBands; ++b)
                {
                    const double relLim = (b == 0) ? 18.0 : 15.0;
                    if (spkBandPsd[spk][(size_t) k][b] < spkMed[b] - relLim)
                    {
                        anyDrop = true;
                        failLo = std::min (failLo, kDropoutBands[b].fLo);
                        failHi = std::max (failHi, kDropoutBands[b].fHi);
                    }
                }
                if (anyDrop && partly)
                    a.pos[(size_t) k].ok = false;
                else if (anyDrop)
                {
                    a.error = makeDropoutMsg (k, spk, failLo, failHi);
                    a.dropout = true;
                    return a;
                }
            }
        }
    }

    // 2d) The right sweep follows the left one at a known distance, and the head changes that by less than a millisecond. More is
    //     a piece that got lost on the way in between
    a.apartMs.assign (a.pos.size(), 0.0);
    {
        std::vector<double> all;
        for (size_t k = 0; k < a.pos.size(); ++k)
            if (a.pos[k].ok)
                all.push_back (a.apartMs[k] = ((winR[k] - winL[k]) / fs - (s.startR ((int) k) - s.startL ((int) k))) * 1000.0);
        const double usual = all.size() >= 3 ? medianOf (all) : 0.0, most = all.size() >= 3 ? 1.2 : 4.0;
        for (size_t k = 0; k < a.pos.size(); ++k)
            if (a.pos[k].ok && std::abs (a.apartMs[k] - usual) > most)
            {
                if (partly) { a.pos[k].ok = false; continue; }
                a.error = "재는 도중 소리가 잠깐 밀렸어요(" + std::to_string (k + 1) + "번째 자세). 다시 재 주세요.";
                a.dropout = true;
                return a;
            }
    }
    // 2e) A pose that another sound has drowned is worse than none, as long as a front and two more are clean
    if (s.positions >= 5)
    {
        auto clean = [&] (size_t k) { return a.pos[k].ok && a.pos[k].overOthers >= kDrownedDb; };
        int n = 0;
        for (size_t k = 0; k < a.pos.size(); ++k) n += clean (k) ? 1 : 0;
        if (n >= 3 && (clean (0) || clean (4)))
            for (size_t k = 0; k < a.pos.size(); ++k)
                if (a.pos[k].ok && ! clean (k)) { a.pos[k].ok = false; a.pos[k].drowned = true; }
    }
    size_t front0 = 0, front1 = s.positions >= 5 ? 4 : (size_t) s.positions - 1;      // the front, twice
    if (! a.pos[front0].ok) front0 = front1;
    if (! a.pos[front1].ok) front1 = front0;
    if (! a.pos[front0].ok || (a.numOk() < s.positions && a.numOk() < 3))
    {
        a.error = "재는 도중 소리가 여러 번 끊겨서 쓸 수 없어요. 출력 장치의 연결을 확인하고 다시 재 주세요.";
        a.dropout = true;
        return a;
    }

    // 3) both speakers on one time base. The recorder runs on its own clock (tens of ppm off the PC's:
    //    40 ppm moves the right-speaker sweep, 4.5 s after the left one, by 180 us). The clock ratio
    //    comes from the left and right sweeps at positions 1 and 5 (the same front posture, 54 s
    //    apart; the mean of both speakers hardly moves with a sideways shift of the head). The
    //    right-speaker IRs are then moved onto the left sweep's time base.
    if (s.positions >= 2)
    {
        const size_t k0 = front0, k1 = front1;
        const double maxLag = 0.002 * fs;
        auto planned = [&] (size_t p, size_t q) { return (s.startL ((int) q) - s.startL ((int) p)) * fs; };
        auto between = [&] (size_t p, size_t q)
        {
            const double dL = winL[q] - winL[p] + lagSamples (a.pos[p].lFromL, a.pos[q].lFromL, maxLag);
            const double dR = winR[q] - winR[p] + lagSamples (a.pos[p].rFromR, a.pos[q].rFromR, maxLag);
            return 0.5 * (dL + dR);
        };
        // The other poses that stay as far from the loudspeakers: turned or beside the seat, not leaning forward or reclining
        std::vector<size_t> others;
        for (size_t k = 0; k < a.pos.size(); ++k)
            if (a.pos[k].ok && k != k0 && k != k1 && k != 3
                && k != (size_t) Sequence::kDeskPose && k != (size_t) Sequence::kReclinePose)
                others.push_back (k);
        double ratio = 0.0;
        if (k0 != k1)
            ratio = between (k0, k1) / planned (k0, k1);
        else
        {
            double up = 0.0, down = 0.0;          // one of the two is missing: the line through the others
            for (const size_t k : others) { up += planned (k0, k) * between (k0, k); down += planned (k0, k) * planned (k0, k); }
            ratio = others.size() >= 2 ? up / down : 0.0;
        }
        // Clocks are off by up to 100 ppm, this recorder by 11 to 21. What looks like much may be a piece that was lost on the way:
        // then the poses in between do not lie on the line (10 ms lost between the fronts would move the loudspeakers against
        // each other by 0.7 ms)
        if (std::abs (ratio - 1.0) > 4e-5 && std::abs (ratio - 1.0) < 1e-3)
            for (const size_t k : others)
                if (std::abs (between (k0, k) - ratio * planned (k0, k)) > 0.8e-3 * fs)
                {
                    a.error = "재는 도중 녹음이 잠깐 밀렸어요. 녹음기의 연결을 확인하고 다시 재 주세요.";
                    a.dropout = true;
                    return a;
                }
        if (s.positions == 2 && std::abs (ratio - 1.0) > 2e-4)      // two fronts have no poses in between
        {
            a.error = "재는 도중 녹음이 잠깐 밀렸어요. 녹음기의 연결을 확인하고 다시 재 주세요.";
            a.dropout = true;
            return a;
        }
        if (std::abs (ratio - 1.0) < 1e-3)   // anything larger is not a clock (a broken recording)
        {
            a.clockPpm = (ratio - 1.0) * 1e6;
            for (size_t k = 0; k < a.pos.size(); ++k)
            {
                if (! a.pos[k].ok) continue;
                const double d = winR[k] - winL[k] - (s.startR ((int) k) - s.startL ((int) k)) * fs * ratio;
                delayIR (a.pos[k].lFromR, d);
                delayIR (a.pos[k].rFromR, d);
                delayIR (a.pos[k].longIR[2], d);
                delayIR (a.pos[k].longIR[3], d);
                if (! a.pos[k].roomIR[2].empty() && ! a.pos[k].roomIR[3].empty())
                {
                    delayIR (a.pos[k].roomIR[2], d);
                    delayIR (a.pos[k].roomIR[3], d);
                }
                // arrival difference of the two direct sounds, from the whole ipsilateral responses (the
                // peaks alone can pick different lobes of a double peak: 0.3 ms off for one SADIE head)
                a.pos[k].spkLagUs = lagSamples (a.pos[k].lFromL, a.pos[k].rFromR, maxLag) / fs * 1e6;
            }
            a.commonTime = true;

            // 3b) Acoustically self-calibrate every position's physical (xCm, zCm, yawDeg) from 4-path arrival times
            const double safeAngle   = std::clamp (std::abs (halfAngleDeg), 8.0, 55.0);
            const double safeDistCm  = std::clamp (speakerDistCm, 45.0, 500.0);
            const double frontLagUs  = 0.5 * (a.pos[k0].spkLagUs + a.pos[k1].spkLagUs);
            const double frontItdL   = 0.5 * (a.pos[k0].itdL     + a.pos[k1].itdL);
            const double frontItdR   = 0.5 * (a.pos[k0].itdR     + a.pos[k1].itdR);
            const double frontMeanItd= std::clamp (0.5 * (frontItdL + frontItdR), 100.0, 460.0);
            const double usPerDegOne = frontMeanItd / safeAngle;   // listener's personal head-radius ITD slope (~8.5..11.5 us/deg)
            const double sinHalf     = std::sin (safeAngle * kPi / 180.0);
            const double cosHalf     = std::cos (safeAngle * kPi / 180.0);
            const double spanSec     = std::max (1e-3, s.startL ((int) k1) - s.startL ((int) k0));
            a.frontMeanItdUs         = frontMeanItd;
            a.frontItdDiffUs         = frontItdL - frontItdR;
            a.frontIdx0              = k0;
            a.frontIdx1              = k1;

            for (size_t k = 0; k < a.pos.size(); ++k)
            {
                if (k == k0 || k == k1 || ! a.pos[k].ok)
                {
                    a.pos[k].estXCm = a.pos[k].estZCm = a.pos[k].estYawDeg = 0.0f;
                    a.pos[k].acDiffCm = a.pos[k].acSumCm = 0.0;
                    continue;
                }
                const double expectedWinL = winL[k0] + (s.startL ((int) k) - s.startL ((int) k0)) * fs * ratio;
                const double dLLSec = (winL[k] - expectedWinL + lagSamples (a.pos[k0].lFromL, a.pos[k].lFromL, maxLag)) / fs;
                const double dRRSec = dLLSec + (a.pos[k].spkLagUs - frontLagUs) * 1.0e-6;
                // Mean ear arrival shifts for Left and Right speakers (invariant to head yaw rotation!)
                const double dMeanLSec = dLLSec + 0.5 * (a.pos[k].itdL - frontItdL) * 1.0e-6;
                const double dMeanRSec = dRRSec + 0.5 * (a.pos[k].itdR - frontItdR) * 1.0e-6;

                a.pos[k].acDiffCm = 34300.0 * (dMeanLSec - dMeanRSec);
                a.pos[k].acSumCm  = -34300.0 * (dMeanLSec + dMeanRSec);
                // 39-1: Personal Woodworth spherical-head radius removes creeping-wave yaw bias from acDiffCm/acSumCm
                // and solves exact 2-circle trilateration around L=(-Sx, Sz) and R=(+Sx, Sz) via 3 fixed-point passes.
                const double halfRad  = safeAngle * kPi / 180.0;
                const double aEffCm   = std::clamp ((0.0343 * frontMeanItd) / std::max (0.25, halfRad + std::sin (halfRad)), 7.0, 12.0);
                const double sx0      = safeDistCm * sinHalf;
                const double sz0      = safeDistCm * cosHalf;
                const double dItdDiff = (a.pos[k].itdL - a.pos[k].itdR) - a.frontItdDiffUs;
                double xCm = 0.0, zCm = 0.0, yawDeg = 0.0;
                for (int pass = 0; pass < 3; ++pass)
                {
                    const double psi       = std::clamp (yawDeg, -35.0, 35.0) * (kPi / 180.0);
                    const double diffClean = a.pos[k].acDiffCm - aEffCm * (psi - cosHalf * std::sin (psi));
                    const double sumClean  = a.pos[k].acSumCm  + aEffCm * sinHalf * (1.0 - std::cos (psi));
                    const double rL        = safeDistCm + 0.5 * (diffClean - sumClean);
                    const double rR        = safeDistCm + 0.5 * (-diffClean - sumClean);
                    xCm = diffClean / (2.0 * sinHalf);
                    zCm = sumClean  / (2.0 * cosHalf);
                    if (rL > 10.0 && rR > 10.0)
                    {
                        const double xExact = (rL * rL - rR * rR) / (4.0 * sx0);
                        const double disc   = 0.5 * (rL * rL + rR * rR) - xExact * xExact - sx0 * sx0;
                        if (disc >= 100.0)
                        {
                            xCm = xExact;
                            zCm = sz0 - std::sqrt (disc);
                        }
                    }
                    const double zRel      = std::max (20.0, sz0 - zCm);
                    const double geomAzDeg = 0.5 * (std::atan2 (sx0 + xCm, zRel) - std::atan2 (sx0 - xCm, zRel)) * (180.0 / kPi);
                    yawDeg = (dItdDiff / std::max (10.0, 2.0 * usPerDegOne)) - geomAzDeg;
                }

                a.pos[k].estXCm    = (float) std::clamp (xCm, -45.0, 45.0);
                a.pos[k].estZCm    = (float) std::clamp (zCm, -60.0, 90.0);
                a.pos[k].estYawDeg = (float) std::clamp (yawDeg, -35.0, 35.0);
                (void) spanSec;
            }
        }
    }

    // 3c) Extract top 3 room early reflections (0.8 .. 18.0 ms after direct sound) from Front 150 ms IRs
    if (const auto& front = a.pos[front0]; ! front.longIR[0].empty())
    {
        const int preSmp = (int) std::lround (kPreMs * 1.0e-3 * fs);
        const int minOff = std::max (4, (int) std::lround (0.80e-3 * fs));
        const int maxOff = std::min ((int) front.longIR[0].size() - preSmp - 2, (int) std::lround (18.0e-3 * fs));
        const int guard  = std::max (3, (int) std::lround (0.45e-3 * fs));
        double dirPeak = 1.0e-9;
        for (int q : { 0, 3 })
            for (int d = -6; d <= 6; ++d)
                if (preSmp + d >= 0 && preSmp + d < (int) front.longIR[(size_t) q].size())
                    dirPeak = std::max (dirPeak, (double) std::abs (front.longIR[(size_t) q][(size_t) (preSmp + d)]));

        std::vector<EarlyReflectionPeak> cands;
        for (int q = 0; q < 4; ++q)
        {
            const auto& ir = front.longIR[(size_t) q];
            const bool contra = (q == 1 || q == 2);
            // For contralateral paths, skip the direct crosstalk arrival itself (~0.2..0.7 ms after ipsi) -> start >= 1.15 ms
            const int qMin = contra ? std::max (minOff, (int) std::lround (1.15e-3 * fs)) : minOff;
            for (int o = qMin; o <= maxOff; ++o)
            {
                const double mag = std::abs ((double) ir[(size_t) (preSmp + o)]);
                bool localMax = true;
                for (int g = -guard; g <= guard && localMax; ++g)
                    if (g != 0 && o + g >= qMin && o + g <= maxOff && std::abs ((double) ir[(size_t) (preSmp + o + g)]) > mag)
                        localMax = false;
                if (! localMax) continue;
                const double relDb = 20.0 * std::log10 (mag / dirPeak + 1.0e-12);
                if (relDb > -24.0)
                {
                    const double ms = (double) o / fs * 1000.0;
                    cands.push_back ({ ms, ms * 1.0e-3 * kSpeedOfSound * 100.0, relDb, contra });
                }
            }
        }
        std::sort (cands.begin(), cands.end(), [] (const auto& u, const auto& v) { return u.relDb > v.relDb; });
        for (const auto& c : cands)
        {
            bool dup = false;
            for (const auto& kept : a.reflections)
                if (std::abs (kept.delayMs - c.delayMs) < 0.55 && kept.isContra == c.isContra)
                    dup = true;
            if (! dup)
            {
                a.reflections.push_back (c);
                if (a.reflections.size() >= 3) break;
            }
        }
    }

    // recordings that cannot be ears: one microphone (almost) silent, or the same signal on both
    for (const auto& p : a.pos)
    {
        if (! p.ok) continue;
        if (std::abs (p.ildL) > 30.0 || std::abs (p.ildR) > 30.0)
        {
            a.error = kOneEarSilent;
            break;
        }
        if (std::abs (p.ildL) < 0.5 && std::abs (p.ildR) < 0.5 && std::abs (p.itdL) < 30.0 && std::abs (p.itdR) < 30.0)
        {
            a.error = kBothTheSame;
            break;
        }
    }
    return a;
}

//------------------------------------------------------------------------------
// One pose, judged as soon as its two sweeps are over: the listener still sits like that and only has to hold it once more. On
// 2026-12-23 the sound was gone for seconds in four of seven poses, and that came out only after the whole measurement.
enum class Take { good, again, hopeless };

struct TakeJudge
{
    std::string why;                                    // of the last one that was not good, for the listener
    bool        tooLoud = false;                        // that was the reason
    bool        drowned = false;                        // or that: another sound was too loud

    // cut: both channels, from half a second or more before the left sweep to the end of the silence after the right one
    Take judge (std::vector<std::vector<float>> cut, double fs, const Sequence& s, const std::atomic<bool>* cancel = nullptr)
    {
        Sequence one = s;
        one.positions = 1;
        one.wait = 0.0;
        one.heardAfterSec = -1.0;
        one.customStartL = { 1.0 };
        one.customStartR = { 1.0 + s.sweepSec + s.gapLRSec };
        const auto a = analyze (std::move (cut), fs, one, 6.0, cancel);
        const bool plug = a.error == kOneEarSilent || a.error == kBothTheSame;
        why = plug || a.dropout || a.error.empty() ? a.error : std::string ("측정음이 녹음되지 않아요. 스피커가 켜져 있는지, 마이크가 꽂혔는지 확인해 주세요.");
        tooLoud = a.error.empty() && a.pos[0].peakDb > -1.0 && apart.empty();     // later on somebody has only come nearer
        drowned = a.error.empty() && ! tooLoud && a.pos[0].overOthers < kDrownedDb;
        if (! a.error.empty())
            return plug ? Take::hopeless : Take::again;
        if (tooLoud)                                    // once it may have been a bump against the microphone
        {
            why = "녹음이 너무 커요. 스피커 소리를 조금 줄이고 다시 시작해 주세요.";
            return ++loud >= 2 ? Take::hopeless : Take::again;
        }
        if (drowned)                                    // a car goes by, a machine stays: then nothing that follows would be any good either
        {
            why = "다른 소리에 측정음이 묻혀요. 소리 나는 것을 끄거나 스피커 소리를 조금 키우고 다시 시작해 주세요.";
            return ++inVain >= 3 ? Take::hopeless : Take::again;
        }
        inVain = 0;
        // Against the good ones before: a band that is far weaker is a hole too short to be seen in one sweep alone, and the
        // right sweep comes at the same distance after the left one every time
        bool same = true;
        if (apart.size() >= 2)
        {
            for (int spk = 0; spk < 2; ++spk)
                for (size_t b = 0; b < 9; ++b)
                {
                    std::vector<double> v { a.bandDb[spk][0][b] };
                    for (const auto& k : band[spk]) v.push_back (k[b]);
                    same = same && a.bandDb[spk][0][b] >= middle (std::move (v)) - (b == 0 ? 18.0 : 15.0);
                }
            auto v = apart;
            v.push_back (a.apartMs[0]);
            same = same && std::abs (a.apartMs[0] - middle (std::move (v))) <= 1.2;
        }
        if (! same)
        {
            why = "재는 도중 스피커 소리가 잠깐 끊겼어요.";
            return Take::again;
        }
        for (int spk = 0; spk < 2; ++spk) band[spk].push_back (a.bandDb[spk][0]);
        apart.push_back (a.apartMs[0]);
        return Take::good;
    }

private:
    static double middle (std::vector<double> v)
    {
        std::sort (v.begin(), v.end());
        return v.size() % 2 == 1 ? v[v.size() / 2] : 0.5 * (v[v.size() / 2 - 1] + v[v.size() / 2]);
    }
    std::vector<std::array<double, 9>> band[2];         // of the good ones
    std::vector<double> apart;
    int loud = 0, inVain = 0;
};

// Automatic protocol-detecting open-loop analyzer: seamlessly recognizes webcam-guided variable timing (via optional
// hintSeq), the fixed cadence of the tracking poses (eight, or seven in older recordings), legacy 5-position, and 2-front quick measurements.
inline Analysis analyzeAutoOpenLoop (const std::vector<std::vector<float>>& rec, double fs,
                                     double windowMs = 6.0, const std::atomic<bool>* cancel = nullptr,
                                     const Sequence* hintSeq = nullptr,
                                     double halfAngleDeg = 25.9, double speakerDistCm = 200.0,
                                     const xtc::miccal::DualMicCal* micCal = nullptr)
{
    if (hintSeq != nullptr && hintSeq->positions > 0 && hintSeq->hasCustomSchedule())
    {
        auto res = analyze (rec, fs, *hintSeq, windowMs, cancel, false, halfAngleDeg, speakerDistCm, micCal);
        if (res.error.empty())
        {
            res.matchedHintSchedule = true;
            return res;
        }
        if (cancel != nullptr && cancel->load())
            return res;
        if (res.dropout)
            return res;
    }

    const Sequence candidates[] = {
        Sequence::makeTracking7 (0.0, 9),   // 9-pose (+Recline, since 2026-12-26)
        Sequence::makeTracking7 (0.0, 8),   // 8-pose (+Desk, 2026-12-24..25): prefix of 9
        Sequence::makeTracking7 (0.0, 7),   // 7-pose (before 2026-12-24): prefix of 8
        Sequence {},
        Sequence::makeQuickFront2 (0.0)
    };
    Analysis lastErr;
    std::string tailPoseError;
    int tailPoseDropped = 0;
    for (const auto& seqCand : candidates)
    {
        auto res = analyze (rec, fs, seqCand, windowMs, cancel, false, halfAngleDeg, speakerDistCm, micCal);
        if (res.error.empty())
        {
            if (seqCand.protocol == Protocol::tracking7 && ! tailPoseError.empty())
                res.note = (tailPoseDropped >= 9 ? "주의: 기대기 자세는 쓰지 못했어요. " : "주의: 책상 자세는 쓰지 못했어요. ") + tailPoseError;
            return res;
        }
        if (cancel != nullptr && cancel->load())
            return res;
        if (res.dropout && seqCand.positions <= Sequence::kDeskPose)
        {
            lastErr = std::move (res);
            break;
        }
        if (res.dropout)
        {
            tailPoseError   = res.error;    // if only the trailing Desk/Recline pose broke, the poses before it are still good
            tailPoseDropped = seqCand.positions;
        }
        // Prefer specific diagnostic errors (silent, mono, missing sweeps) over "recording too short for this many poses"
        if (lastErr.error.empty() || lastErr.error.find ("너무 짧아요") != std::string::npos)
            lastErr = std::move (res);
    }
    // None of them is there whole: the poses that are may still be enough
    for (const int poses : { Sequence::kReclinePose + 1, Sequence::kDeskPose + 1, (int) Sequence::kDeskPose })
    {
        if (cancel != nullptr && cancel->load())
            break;
        auto res = analyze (rec, fs, Sequence::makeTracking7 (0.0, poses), windowMs, cancel, true, halfAngleDeg, speakerDistCm, micCal);
        if (res.error.empty() && res.pos.back().ok)         // without the last pose: read as the shorter protocol
            return res;
        if (res.error.empty() && poses == Sequence::kDeskPose)
            return res;
    }
    return lastErr;
}

//------------------------------------------------------------------------------
// Unified Optical-Acoustic Calibration & Interactive Pose-Locked Auto-Trigger State Machine
struct OpticalZoneSample
{
    bool  camValid   = false;
    float meanXCm    = 0.0f;
    float meanZCm    = 0.0f;
    float meanYawDeg = 0.0f;
    float stdXCm     = 0.0f;
    float stdYawDeg  = 0.0f;
    float rawCx      = 0.5f;
    float rawCy      = 0.5f;
    float rawFaceW   = 0.18f;
    float rawYawDeg  = 0.0f;
};

struct UnifiedOpticalCalibration
{
    bool  applied         = false;
    bool  mirrorFlipped   = false;
    bool  mirrorX         = false;
    bool  scaleCalibrated = false;
    bool  scaleRefused    = false;
    bool  scaleReset      = false;     // back to 1: the one in use was out of all reason, and the measurement did not tell another
    float oldScale        = 1.0f;
    float newScale        = 1.0f;
    bool  faceDepthCalibrated = false;
    float faceDepthScale  = 1.0f;
    bool  lensCalibrated  = false;
    float lensTanHalfHfov2 = 1.498f;
    float lensRadialK1     = 0.0f;
    float acousticSpanCm  = 0.0f;
    float opticalSpanCm   = 0.0f;
    bool  hasZero         = false;
    float zeroCx          = 0.5f;
    float zeroCy          = 0.5f;
    float zeroFaceW       = 0.18f;
    float zeroYawDeg      = 0.0f;
    int   validZones      = 0;
    int   shakyZones      = 0;
    std::string summaryLog;
};

// The webcam's settings while it watched a measurement
struct WebcamSettings
{
    bool  mirrorX = false;
    float scale = 1.0f, camDistCm = 90.0f, faceDepthScale = 1.0f;
    float lensTanHalfHfov2 = 1.498f, lensRadialK1 = 0.0f, frameAspect = 9.0f / 16.0f;
};

// What is in use when a measurement comes in: where the loudspeakers stand and how the webcam's picture counts
struct PlacementInUse
{
    double halfAngleDeg = 25.9, distCm = 200.0;
    double distWeight   = 0.0;                      // how much the takes behind that distance have told (cm^2, DistanceSeen); 0 = never measured
    double distLagUs    = 0.0;                      // the front's lag at that distance (directLagsUs, 0.8-2.5 kHz); 0 = not known
    double frontItdUs   = 0.0;                      // of the ear file in use (frontMeanItdUs); 0 = there is none yet
    float  scale = 1.0f, lensTanHalfHfov2 = 1.498f, lensRadialK1 = 0.0f;
};

// Recomputes estXCm / estZCm / estYawDeg from stored angle-independent acoustic path shifts via exact 2-circle trilateration.
inline void recomputeAcousticPoses (Analysis& a, double halfAngleDeg, double speakerDistCm)
{
    if (! a.commonTime || a.pos.empty() || a.frontMeanItdUs <= 0.0) return;
    const double safeAngle   = std::clamp (std::abs (halfAngleDeg), 8.0, 55.0);
    const double safeDistCm  = std::clamp (speakerDistCm, 45.0, 500.0);
    const double usPerDegOne = a.frontMeanItdUs / safeAngle;
    const double sinHalf     = std::sin (safeAngle * kPi / 180.0);
    const double cosHalf     = std::cos (safeAngle * kPi / 180.0);
    const double halfRad     = safeAngle * kPi / 180.0;
    const double aEffCm      = std::clamp ((0.0343 * a.frontMeanItdUs) / std::max (0.25, halfRad + std::sin (halfRad)), 7.0, 12.0);
    const double sx0         = safeDistCm * sinHalf;
    const double sz0         = safeDistCm * cosHalf;
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        if (k == a.frontIdx0 || k == a.frontIdx1 || ! a.pos[k].ok)
        {
            a.pos[k].estXCm = a.pos[k].estZCm = a.pos[k].estYawDeg = 0.0f;
            continue;
        }
        const double dItdDiff = (a.pos[k].itdL - a.pos[k].itdR) - a.frontItdDiffUs;
        double xCm = 0.0, zCm = 0.0, yawDeg = 0.0;
        for (int pass = 0; pass < 3; ++pass)
        {
            const double psi       = std::clamp (yawDeg, -35.0, 35.0) * (kPi / 180.0);
            const double diffClean = a.pos[k].acDiffCm - aEffCm * (psi - cosHalf * std::sin (psi));
            const double sumClean  = a.pos[k].acSumCm  + aEffCm * sinHalf * (1.0 - std::cos (psi));
            const double rL        = safeDistCm + 0.5 * (diffClean - sumClean);
            const double rR        = safeDistCm + 0.5 * (-diffClean - sumClean);
            xCm = diffClean / (2.0 * sinHalf);
            zCm = sumClean  / (2.0 * cosHalf);
            if (rL > 10.0 && rR > 10.0)
            {
                const double xExact = (rL * rL - rR * rR) / (4.0 * sx0);
                const double disc   = 0.5 * (rL * rL + rR * rR) - xExact * xExact - sx0 * sx0;
                if (disc >= 100.0)
                {
                    xCm = xExact;
                    zCm = sz0 - std::sqrt (disc);
                }
            }
            const double zRel      = std::max (20.0, sz0 - zCm);
            const double geomAzDeg = 0.5 * (std::atan2 (sx0 + xCm, zRel) - std::atan2 (sx0 - xCm, zRel)) * (180.0 / kPi);
            yawDeg = (dItdDiff / std::max (10.0, 2.0 * usPerDegOne)) - geomAzDeg;
        }
        a.pos[k].estXCm        = (float) std::clamp (xCm, -45.0, 45.0);
        a.pos[k].estZCm        = (float) std::clamp (zCm, -60.0, 90.0);
        a.pos[k].estYawDeg     = (float) std::clamp (yawDeg, -35.0, 35.0);
    }
}

// Woodworth spherical-head ITD inverse (delegates to xtc::woodworthAngleDegFromItdUs).
inline double woodworthAngleDegFromItdUs (double itdUsVal) noexcept
{
    return xtc::woodworthAngleDegFromItdUs (itdUsVal);
}

// The loudspeakers' half-angle when a measurement's steps to the side do not tell it (no webcam, the face lost, or an answer too
// far off to be believed). The arrival times alone go by the head of an average listener: this user's loudspeakers stand at 26 to
// 29 degrees and read as 37.5 to 40. What they do tell is whether the loudspeakers have been moved since the measurement in use.
// From day to day they differ by up to 6 % with nothing moved; so within 8 % the angle in use stays, and beyond it goes with them.
inline double halfAngleSince (const PlacementInUse& inUse, double itdNowUs) noexcept
{
    if (inUse.frontItdUs < 90.0 || ! (inUse.halfAngleDeg >= 8.0 && inUse.halfAngleDeg <= 55.0))
        return 0.0;
    const double times = itdNowUs / inUse.frontItdUs;
    return std::abs (times - 1.0) <= 0.08 ? inUse.halfAngleDeg
                                          : std::clamp (woodworthAngleDegFromItdUs (woodworthItdUs (inUse.halfAngleDeg) * times), 10.0, 50.0);
}

// Where the loudspeakers stand is told by how the lag between the ears grows when the head comes nearer to them by a known way
// (acSumCm, measured by the speed of sound). d ln (lag) / d ln (1 / distance), of a rigid sphere (Duda and Martens 1998) with a
// radius of 7.8 to 10.6 cm at 0.6 to 3.5 m and 12 to 42 degrees: within 0.01 for the mean of the three bands, 0.025 for one
struct LagGrowth { double c0, bySin2, byHead; };
inline constexpr LagGrowth kGrowthOfMean { 0.985, 0.409, 0.119 }, kGrowthOfMiddle { 0.978, 0.421, 0.106 };
inline double lagGrowth (const LagGrowth& g, double halfAngleDeg, double fromCm, double toCm) noexcept
{
    const double s = std::sin (std::clamp (halfAngleDeg, 8.0, 55.0) * kPi / 180.0), mid = 0.5 * (s + std::min (0.95, s * fromCm / toCm));
    return g.c0 + g.bySin2 * mid * mid + g.byHead * 8.75 / (0.5 * (fromCm + toCm));
}

// What one take tells about the distance from the middle of the head at the front pose to a loudspeaker
struct DistanceSeen
{
    double perCm = 0.0;        // 1 / distance: that is what the lags tell, and what takes are averaged in
    double weight = 0.0;       // sum of the squared ways towards the loudspeakers (cm^2): what a take tells grows with them. 0 = nothing
    double frontLagUs = 0.0;
    bool ok() const noexcept { return weight > 0.0 && perCm > 1.0 / 400.0 && perCm < 1.0 / 45.0; }
};
inline constexpr double kLeastWayCm = 10.0;     // a way of less than that tells more about the noise than about the distance

inline DistanceSeen seeDistance (const Analysis& a, double halfAngleDeg)
{
    DistanceSeen d;
    const auto told = [&a] (size_t k) { return k < a.pos.size() && a.pos[k].ok && *std::min_element (a.pos[k].lagsUs.begin(), a.pos[k].lagsUs.end()) > 1.0; };
    DirectLags front {};
    int n = 0;
    for (size_t k : { a.frontIdx0, a.frontIdx1 })
        if (told (k) && (n == 0 || a.frontIdx1 != a.frontIdx0))
        {
            for (size_t b = 0; b < front.size(); ++b) front[b] += a.pos[k].lagsUs[b];
            ++n;
        }
    if (! a.commonTime || n == 0)
        return d;
    for (auto& us : front) us /= (double) n;
    d.frontLagUs = front[1];
    if (a.protocol != Protocol::tracking7)
        return d;
    for (size_t k : { size_t (3), (size_t) Sequence::kDeskPose, (size_t) Sequence::kReclinePose })
    {
        if (! told (k)) continue;
        const double way = 0.5 * a.pos[k].acSumCm;
        if (std::abs (way) < kLeastWayCm) continue;
        double grown = 0.0;
        for (size_t b = 0; b < front.size(); ++b) grown += std::log (a.pos[k].lagsUs[b] / front[b]) / (double) front.size();
        double cm = 200.0, rawCm = -1.0;
        for (int i = 0; i < 6; ++i)
        {
            const double share = 1.0 - std::exp (-grown / lagGrowth (kGrowthOfMean, halfAngleDeg, cm, std::max (20.0, cm - way)));    // way / distance
            rawCm = share * way > 0.0 ? (way / share) : -1.0;
            cm = rawCm > 0.0 ? std::clamp (rawCm, 45.0, 500.0) : 500.0;
        }
        // Reject corrupted poses whose lag shifted opposite to movement direction or pegged past physical bounds
        if (! std::isfinite (rawCm) || rawCm < 45.0 || rawCm > 500.0)
            continue;
        d.perCm  += way * way / cm;
        d.weight += way * way;
    }
    if (d.weight > 0.0) d.perCm /= d.weight;
    return d;
}

// The distance in use together with what a take has seen. One take alone tells it within 24 cm (nine takes of one seat), so the
// takes before go on counting, each with the way it had, moved on to where the listener sits now by the front's lag: that one
// tells a change of the seat by 2 cm. Loudspeakers that were moved are another matter: the lag then differs by more than 8 %, or
// the take contradicts the others by more than three times what it can be off, and it starts anew
struct Distance { double cm = 200.0, weight = 0.0, frontLagUs = 0.0; bool measured = false; };
inline Distance distanceSince (const PlacementInUse& inUse, const DistanceSeen& now, double halfAngleDeg)
{
    constexpr double kLagNoise = 0.012, kMostWeight = 6500.0;
    Distance d { inUse.distCm, std::max (0.0, inUse.distWeight), inUse.distLagUs, now.ok() };
    if (! (now.frontLagUs > 0.0))
        return d;
    const double times  = d.frontLagUs > 0.0 ? now.frontLagUs / d.frontLagUs : 1.0;
    const bool   moved  = std::abs (times - 1.0) > 0.08;
    const double before = inUse.distCm * std::pow (1.0 / times, 1.0 / lagGrowth (kGrowthOfMiddle, halfAngleDeg, inUse.distCm, inUse.distCm));
    if (now.ok())
    {
        const double cm = 1.0 / now.perCm;
        const double canBeOff = 3.0 * kLagNoise * std::sqrt (cm * cm / now.weight + before * before / std::max (1.0, d.weight));
        const bool anew = moved || d.weight <= 0.0 || std::abs (std::log (cm / before)) > canBeOff;
        d.cm     = anew ? cm : (d.weight + now.weight) / (d.weight / before + now.weight * now.perCm);
        d.weight = std::min (kMostWeight, anew ? now.weight : d.weight + now.weight);
        d.frontLagUs = now.frontLagUs;
    }
    else if (! moved && d.weight > 0.0)
    {
        d.cm = before;
        d.frontLagUs = now.frontLagUs;
    }
    d.cm = std::clamp (d.cm, 45.0, 500.0);
    return d;
}

// Auto-estimates speaker half-angle and distance from a 9-pose ear measurement without requiring manual tape-measure input:
//   1) Half-angle: stabilizes Shift-L/R depth with speed-of-sound acSumCm (immune to yaw rawFaceW bloat!) and subtracts
//      off-axis (zeroCx - 0.5) * z0New pinhole origin under real lens HFOV/k1 optics, then blends (0.75 shift + 0.25 Woodworth ITD prior).
//   2) Distance: what this take alone tells (seeDistance), from the poses nearer to the loudspeakers or farther from them
inline bool estimateSpeakerGeometry (const Analysis& a, const std::vector<OpticalZoneSample>& zones,
                                     double curAngle, double curDistCm,
                                     double& outAngleDeg, double& outDistCm,
                                     double opticalScale = 1.0, bool* outGotDist = nullptr,
                                     float lensTanHalfHfov2 = 1.498f, float lensRadialK1 = 0.0f,
                                     float frameAspect = 9.0f / 16.0f, bool lensCalibrated = false,
                                     double withoutStepsDeg = 0.0, bool* outFromSteps = nullptr)     // halfAngleSince; 0 = by the ITD
{
    if (outFromSteps != nullptr) *outFromSteps = false;
    outAngleDeg = std::clamp (std::abs (curAngle), 8.0, 55.0);
    outDistCm   = std::clamp (curDistCm, 45.0, 500.0);
    if (outGotDist != nullptr) *outGotDist = false;
    if (a.protocol != Protocol::tracking7 || ! a.commonTime || a.pos.size() < 7 || a.frontMeanItdUs < 90.0)
        return false;

    const double thetaItd = woodworthAngleDegFromItdUs (a.frontMeanItdUs);
    const double rawScale = std::clamp (opticalScale > 0.1 ? opticalScale : 1.0, 0.55, 1.80);
    const double rawLensT = std::clamp (std::isfinite (lensTanHalfHfov2) && lensTanHalfHfov2 > 0.5f ? (double) lensTanHalfHfov2 : 1.498, 0.90, 2.60);
    const float  rawLensK = std::clamp (std::isfinite (lensRadialK1) ? lensRadialK1 : 0.0f, -0.25f, 0.10f);
    // 40-1: Guard against spiral-corrupted (scale < 0.74 && lensT < 1.26) capture state BEFORE radial undistortion
    const bool   spiralBad   = (rawScale < 0.74 && rawLensT < 1.26);
    const double effScale    = spiralBad ? 0.85  : rawScale;
    const double lensT       = spiralBad ? 1.498 : rawLensT;
    const float  lensK1      = spiralBad ? 0.0f  : rawLensK;
    const bool   lensCalSafe = spiralBad ? false : lensCalibrated;
    const float  fAsp     = std::clamp (std::isfinite (frameAspect) ? frameAspect : (9.0f / 16.0f), 0.35f, 1.5f);
    auto undistortOpt = [lensT, lensK1, fAsp] (float rx, float ry, float rw, float& ox, float& oy, float& ow) noexcept
    {
        if (std::abs (lensK1) < 1.0e-5f) { ox = rx; oy = ry; ow = rw; return; }
        const float T = (float) lensT;
        const float xd = (rx - 0.5f) * T, yd = (ry - 0.5f) * T * fAsp;
        const float rd = std::hypot (xd, yd);
        const float ruMax = (lensK1 < -1.0e-5f) ? (0.92f / std::sqrt (-3.0f * lensK1)) : 4.0f;
        const float rdMax = ruMax * (1.0f + lensK1 * ruMax * ruMax);
        const float rdEff = std::min (rd, rdMax);
        float ru = std::min (rdEff, ruMax);
        for (int it = 0; it < 4; ++it)
        {
            const float fv = ru * (1.0f + lensK1 * ru * ru) - rdEff;
            const float df = std::max (0.15f, 1.0f + 3.0f * lensK1 * ru * ru);
            ru = std::clamp (ru - fv / df, 0.0f, ruMax);
        }
        const float sc   = rd > 1.0e-6f ? (ru / rd) : 1.0f;
        const float xu   = xd * sc, yu = yd * sc;
        const float jacX = std::max (0.55f, 1.0f + lensK1 * (3.0f * xu * xu + yu * yu));
        ox = std::clamp (0.5f + xu / T, 0.02f, 0.98f);
        oy = std::clamp (0.5f + yu / (T * fAsp), 0.02f, 0.98f);
        ow = std::clamp (rw / jacX, 0.02f, 0.90f);
    };
    bool gotAngle = false;

    // 1) Half-angle from calibrated acoustic-depth-stabilized optical Shift-L/R + Woodworth ITD prior
    //    Note: acDiffCm = c*(dMeanL - dMeanR) uses two-ear means (head center), so no ipsilateral ear-parallax offset is added.
    if (zones.size() == a.pos.size() && zones[5].camValid && zones[6].camValid
        && a.pos[5].ok && a.pos[6].ok && zones[5].rawFaceW > 0.02f && zones[6].rawFaceW > 0.02f)
    {
        double sumFw = 0.0, sumCx = 0.0; int nF = 0;
        for (size_t idx : { a.frontIdx0, a.frontIdx1 })
            if (idx < zones.size() && zones[idx].camValid && a.pos[idx].ok && zones[idx].rawFaceW > 0.02f)
            {
                float ux, uy, uw;
                undistortOpt (zones[idx].rawCx, zones[idx].rawCy, zones[idx].rawFaceW, ux, uy, uw);
                sumFw += uw; sumCx += ux; ++nF;
            }
        if (nF > 0)
        {
            float u5x, u5y, u5w, u6x, u6y, u6w;
            undistortOpt (zones[5].rawCx, zones[5].rawCy, zones[5].rawFaceW, u5x, u5y, u5w);
            undistortOpt (zones[6].rawCx, zones[6].rawCy, zones[6].rawFaceW, u6x, u6y, u6w);
            const double zeroFw = sumFw / (double) nF;
            const double zeroCx = sumCx / (double) nF;
            const double acDiffSpanCm = std::abs (a.pos[6].acDiffCm - a.pos[5].acDiffCm);
            double cosIter = std::cos (std::clamp (thetaItd, 18.0, 42.0) * kPi / 180.0);
            // 43-1: Detect recliner-to-upright baseline rawFaceW step bloat on lateral Shift-L/R (where true dZ is tiny):
            // lifting off a headrest widens face-box size by +8..+20% without moving 25 cm closer to the lens.
            double shiftBloatSum = 0.0;
            int    nShiftBloat   = 0;
            {
                const double z0Nom = std::clamp (16.4 / (lensT * std::max (0.02, zeroFw)), 45.0, 360.0) * effScale;
                for (size_t kLat : { size_t (5), size_t (6) })
                {
                    const double dzLat = a.pos[kLat].acSumCm / (2.0 * std::max (0.5, cosIter));
                    if (std::abs (dzLat) <= 12.0 && zones[kLat].rawFaceW > 0.02f)
                    {
                        float ulx, uly, ulw;
                        undistortOpt (zones[kLat].rawCx, zones[kLat].rawCy, zones[kLat].rawFaceW, ulx, uly, ulw);
                        const double wExpLat = zeroFw * (z0Nom / std::max (35.0, z0Nom - dzLat));
                        shiftBloatSum += (double) ulw / std::max (0.02, wExpLat) - 1.0;
                        ++nShiftBloat;
                    }
                }
            }
            const bool postureStepBloated = (nShiftBloat == 2 && (shiftBloatSum / 2.0) > 0.045);
            double thetaShift = thetaItd;
            bool shiftValid = false;
            for (int iter = 0; iter < 3; ++iter)
            {
                // Scale-free true physical camera distance Z0 = dZ / (1 - w0/wk) from Desk/LeanFwd pinhole magnification!
                // When lensT is not yet acoustically calibrated, infer tUse = (16.4*effScale)/(z0Phys*zeroFw) so
                // unknown camera HFOV (60..95 deg) cancels out identically on first measurement while keeping scale-free depth ratios!
                double z0Num = 0.0, z0Den = 0.0;
                if (! postureStepBloated)
                {
                    for (size_t kFwd : { (size_t) Sequence::kDeskPose, size_t (3) })
                    {
                        if (kFwd >= zones.size() || ! zones[kFwd].camValid || ! a.pos[kFwd].ok || zones[kFwd].rawFaceW <= 0.02f)
                            continue;
                        float ufx, ufy, ufw;
                        undistortOpt (zones[kFwd].rawCx, zones[kFwd].rawCy, zones[kFwd].rawFaceW, ufx, ufy, ufw);
                        const double mag  = 1.0 - zeroFw / std::max (0.02, (double) ufw);
                        const double dzAc = a.pos[kFwd].acSumCm / (2.0 * std::max (0.5, cosIter));
                        if (mag >= 0.07 && dzAc >= (kFwd == (size_t) Sequence::kDeskPose ? 14.0 : 10.0))
                        {
                            const double z0Cand = dzAc / mag;
                            if (z0Cand >= 45.0 && z0Cand <= 360.0)
                            {
                                const double w = (dzAc * mag) * (dzAc * mag);
                                z0Num += w * z0Cand;
                                z0Den += w;
                            }
                        }
                    }
                }
                const double z0Phys = (z0Den > 0.0) ? (z0Num / z0Den)
                                                    : (std::clamp (16.4 / (lensT * zeroFw), 30.0, 450.0) * effScale);
                const double tUse   = (z0Den > 0.0 && ! lensCalSafe)
                                    ? std::clamp (16.4 / std::max (1.0, z0Phys * zeroFw), 0.90, 2.60)
                                    : lensT;
                const double zAc5   = std::clamp (a.pos[5].acSumCm / (2.0 * std::max (0.5, cosIter)), -45.0, 60.0);
                const double zAc6   = std::clamp (a.pos[6].acSumCm / (2.0 * std::max (0.5, cosIter)), -45.0, 60.0);
                const double z5     = std::clamp (z0Phys - zAc5, 30.0, 450.0);
                const double z6     = std::clamp (z0Phys - zAc6, 30.0, 450.0);
                const double x5Opt  = tUse * (((double) u5x - 0.5) * z5 - (zeroCx - 0.5) * z0Phys);
                const double x6Opt  = tUse * (((double) u6x - 0.5) * z6 - (zeroCx - 0.5) * z0Phys);
                const double optSpanCm = std::abs (x6Opt - x5Opt);
                shiftValid = false;
                if (optSpanCm >= 8.0 && acDiffSpanCm >= 3.5)
                {
                    const double sinEst = acDiffSpanCm / (2.0 * optSpanCm);
                    if (sinEst >= std::sin (10.0 * kPi / 180.0) && sinEst <= std::sin (50.0 * kPi / 180.0))
                    {
                        thetaShift = std::asin (sinEst) * (180.0 / kPi);
                        cosIter    = std::cos (thetaShift * kPi / 180.0);
                        shiftValid = true;
                    }
                }
            }
            if (shiftValid && std::abs (thetaShift - thetaItd) <= kStepsVsItdMaxDeg)
            {
                // Real human acoustic head radii span ~7.8..10.6 cm (+ low-freq diffraction), so fixed-8.9cm
                // thetaItd carries +-6..12 deg head-size bias whereas lateral Shift-L/R is head-size-invariant.
                outAngleDeg = std::clamp (kStepsAngleShare * thetaShift + (1.0 - kStepsAngleShare) * thetaItd, 10.0, 50.0);
                gotAngle    = true;
                if (outFromSteps != nullptr) *outFromSteps = true;
            }
        }
    }
    if (! gotAngle && thetaItd >= 10.0 && thetaItd <= 50.0)
    {
        outAngleDeg = std::clamp (withoutStepsDeg > 0.0 ? withoutStepsDeg : thetaItd, 10.0, 50.0);
        gotAngle    = true;
    }

    // 2) Distance
    const auto seen = seeDistance (a, outAngleDeg);
    const bool gotDist = seen.ok();
    if (gotDist)
        outDistCm = 1.0 / seen.perCm;
    if (outGotDist != nullptr) *outGotDist = gotDist;

    return gotAngle || gotDist;
}

// Cross-calibrates simultaneous webcam pose logs against acoustic speed-of-sound arrival times:
//   1) Detects & fixes inverted webcam horizontal polarity (mirrorX)
//   2) Calibrates optical lateral scale to speed-of-sound (for BOTH standalone WAV and USB live!)
//   3) Refines exact sweet-spot optical zero-point by averaging Front zones (Zone 1 & Zone 5)
//   4) Stamps calibrated webcam coordinates into Analysis::pos[k] so XTPM pose filters match tracker space 1:1
inline UnifiedOpticalCalibration applyOpticalPoseCalibration (Analysis& a,
                                                              const std::vector<OpticalZoneSample>& zones,
                                                              bool mirrorXAtCapture, float scaleAtCapture,
                                                              float camDistAtCapture = 90.0f,
                                                              float faceDepthAtCapture = 1.0f,
                                                              float lensTanHalfHfov2AtCapture = 1.498f,
                                                              float lensRadialK1AtCapture = 0.0f,
                                                              float frameAspect = 9.0f / 16.0f,
                                                              const PlacementInUse* keep = nullptr)   // its scale and lens stay
{
    UnifiedOpticalCalibration cal;
    cal.mirrorX          = mirrorXAtCapture;
    cal.oldScale         = std::clamp (scaleAtCapture > 0.1f ? scaleAtCapture : 1.0f, 0.35f, 2.8f);
    cal.newScale         = cal.oldScale;
    cal.faceDepthScale   = std::clamp (std::isfinite (faceDepthAtCapture) && faceDepthAtCapture > 0.1f ? faceDepthAtCapture : 1.0f, 0.72f, 1.32f);
    cal.lensTanHalfHfov2 = std::clamp (std::isfinite (lensTanHalfHfov2AtCapture) && lensTanHalfHfov2AtCapture > 0.5f ? lensTanHalfHfov2AtCapture : 1.498f, 0.90f, 2.60f);
    cal.lensRadialK1     = std::clamp (std::isfinite (lensRadialK1AtCapture) ? lensRadialK1AtCapture : 0.0f, -0.25f, 0.10f);
    const float safeCamDistAtCapture = std::clamp (std::isfinite (camDistAtCapture) && camDistAtCapture > 1.0f ? camDistAtCapture : 90.0f, 30.0f, 450.0f);
    const float oldLensT = cal.lensTanHalfHfov2;
    if (keep != nullptr)
    {
        cal.newScale         = std::clamp (keep->scale > 0.1f ? keep->scale : 1.0f, 0.35f, 2.8f);
        cal.lensTanHalfHfov2 = std::clamp (keep->lensTanHalfHfov2, 0.90f, 2.60f);
        cal.lensRadialK1     = std::clamp (keep->lensRadialK1, -0.25f, 0.10f);
    }

    if (zones.size() != a.pos.size() || zones.empty())
        return cal;

    for (const auto& z : zones)
        if (z.camValid) ++cal.validZones;
    if (cal.validZones == 0)
        return cal;

    float signMul  = 1.0f;
    float scaleMul = cal.newScale / cal.oldScale;

    // 1) Refine exact optical zero-point first by averaging all valid Front poses (Zone 0 + Zone 4 for 7-zone, or Zone 0+1 for quickFront2)
    std::vector<size_t> frontIdx = { 0 };
    if (a.protocol == Protocol::tracking7 && zones.size() >= 5) frontIdx.push_back (4);
    else if (a.protocol == Protocol::quickFront2 && zones.size() >= 2) frontIdx.push_back (1);

    float sumCx = 0.0f, sumCy = 0.0f, sumFw = 0.0f, sumYaw = 0.0f;
    float sumX0 = 0.0f, sumZ0 = 0.0f, sumY0 = 0.0f;
    int nFront = 0;
    for (size_t idx : frontIdx)
    {
        if (idx < zones.size() && zones[idx].camValid && a.pos[idx].ok)
        {
            sumCx  += zones[idx].rawCx;
            sumCy  += zones[idx].rawCy;
            sumFw  += zones[idx].rawFaceW;
            sumYaw += zones[idx].rawYawDeg;
            sumX0  += zones[idx].meanXCm;
            sumZ0  += zones[idx].meanZCm;
            sumY0  += zones[idx].meanYawDeg;
            ++nFront;
        }
    }
    float x0 = 0.0f, z0 = 0.0f, yaw0 = 0.0f;
    if (nFront > 0)
    {
        cal.hasZero    = true;
        cal.zeroCx     = sumCx  / (float) nFront;
        cal.zeroCy     = sumCy  / (float) nFront;
        cal.zeroFaceW  = sumFw  / (float) nFront;
        cal.zeroYawDeg = sumYaw / (float) nFront;
        x0   = sumX0 / (float) nFront;
        z0   = sumZ0 / (float) nFront;
        yaw0 = sumY0 / (float) nFront;
    }

    // Undo perspective shrinkage when capture ran on an outdated camera distance or fake +z jumps during off-center poses
    // (only when real rawCx moved across Shift-L/Shift-R; synthetic tests that keep rawCx constant use zCorr = 1.0).
    const bool useZCorr = cal.hasZero && cal.zeroFaceW > 0.02f && a.commonTime && zones.size() >= 7
                       && std::abs (zones[6].rawCx - zones[5].rawCx) > 1.0e-3f;
    const float kFrameAsp = std::clamp (std::isfinite (frameAspect) ? frameAspect : (9.0f / 16.0f), 0.35f, 1.5f);
    auto undistortLocal = [kFrameAsp] (float rx, float ry, float rw, float T, float k1,
                                       float& ox, float& oy, float& ow) noexcept
    {
        if (std::abs (k1) < 1.0e-5f) { ox = rx; oy = ry; ow = rw; return; }
        const float xd    = (rx - 0.5f) * T, yd = (ry - 0.5f) * T * kFrameAsp;
        const float rd    = std::hypot (xd, yd);
        const float ruMax = (k1 < -1.0e-5f) ? (0.92f / std::sqrt (-3.0f * k1)) : 4.0f;
        const float rdMax = ruMax * (1.0f + k1 * ruMax * ruMax);
        const float rdEff = std::min (rd, rdMax);
        float ru = std::min (rdEff, ruMax);
        for (int it = 0; it < 4; ++it)
        {
            const float fv = ru * (1.0f + k1 * ru * ru) - rdEff;
            const float df = std::max (0.15f, 1.0f + 3.0f * k1 * ru * ru);
            ru = std::clamp (ru - fv / df, 0.0f, ruMax);
        }
        const float sc   = rd > 1.0e-6f ? (ru / rd) : 1.0f;
        const float xu   = xd * sc, yu = yd * sc;
        const float jacX = std::max (0.55f, 1.0f + k1 * (3.0f * xu * xu + yu * yu));
        ox = std::clamp (0.5f + xu / T, 0.02f, 0.98f);
        oy = std::clamp (0.5f + yu / (T * kFrameAsp), 0.02f, 0.98f);
        ow = std::clamp (rw / jacX, 0.02f, 0.90f);
    };

    // 1b) Automatic camera true HFOV (2*tan(HFOV/2)) & 1st-order radial barrel distortion (k1) self-calibration FIRST (37-2):
    //     Finalizing lens optics BEFORE Step 2 (newScale), Step 3 (XTPM stamping), and Step 4 (faceDepthScale) guarantees
    //     1:1 parity between .xtch XTPM pose anchors and live runtime tracker coordinates from the very first measurement!
    //     - HFOV from LeanFwd (k=3) & Desk (k=7) acoustic estZCm vs (1/zw - 1/uw), guarded by SCAD firm threshold
    //       (<=11% default zero-variance preserved; >=19% unbiased exact recovery for 60 deg narrow / 85-95 deg wide).
    //     - Radial k1 from Shift-L/R using undistorted (xu, yu) and off-center rad0 baseline + Ridge (lambda = 0.004).
    //     Solved from the usual lens and a scale of 1, whatever is in use, so that a take says the same whichever one came before
    //     it. A take that does not tell the lens (no pose leaned forward, no face near the edge) leaves the one in use.
    if (keep == nullptr && a.protocol == Protocol::tracking7 && a.commonTime && cal.hasZero && useZCorr && cal.zeroFaceW > 0.02f)
    {
        constexpr float kDefT = 1.498f;
        float estT = kDefT, estK1 = 0.0f;
        float scaleForLens = 1.0f;
        bool  told = false;
        for (int iter = 0; iter < 3; ++iter)
        {
            float zcx, zcy, zw;
            undistortLocal (cal.zeroCx, cal.zeroCy, cal.zeroFaceW, estT, estK1, zcx, zcy, zw);
            if (zones.size() >= 7 && zones[5].camValid && zones[6].camValid && a.pos[5].ok && a.pos[6].ok)
            {
                float u5x, u5y, u5w, u6x, u6y, u6w;
                undistortLocal (zones[5].rawCx, zones[5].rawCy, zones[5].rawFaceW, estT, estK1, u5x, u5y, u5w);
                undistortLocal (zones[6].rawCx, zones[6].rawCy, zones[6].rawFaceW, estT, estK1, u6x, u6y, u6w);
                const float z0Cur   = std::clamp (16.4f / (estT * std::max (0.02f, zw)), 30.0f, 450.0f);
                const float zScaleL = std::clamp (scaleForLens, 0.75f, 1.10f);
                const float z5Cur   = std::max (35.0f, z0Cur - a.pos[5].estZCm / zScaleL);
                const float z6Cur   = std::max (35.0f, z0Cur - a.pos[6].estZCm / zScaleL);
                const float optSpan = std::abs (estT * ((u6x - 0.5f) * z6Cur - (u5x - 0.5f) * z5Cur));
                const float acSpan  = std::abs (a.pos[6].estXCm - a.pos[5].estXCm);
                if (optSpan > 3.0f && acSpan > 4.0f)
                    scaleForLens = std::clamp (acSpan / optSpan, 0.65f, 1.50f);
            }
            // 43-1: Measure recliner->upright face-width step bloat on Shift-L/R before trusting 1/zw - 1/uw magnification
            const float x0uPre    = (zcx - 0.5f) * estT, y0uPre = (zcy - 0.5f) * estT * kFrameAsp;
            const float rad0Pre   = 3.0f * x0uPre * x0uPre + y0uPre * y0uPre;
            const float z0PhysPre = std::clamp ((16.4f * scaleForLens) / (estT * std::max (0.02f, zw)), 30.0f, 450.0f);
            const float w0TruePre = cal.zeroFaceW / std::max (0.55f, 1.0f + estK1 * rad0Pre);
            float shiftBloatSum = 0.0f;
            int   nShiftBloat   = 0;
            for (size_t kLat : { size_t (5), size_t (6) })
            {
                if (kLat >= zones.size() || ! zones[kLat].camValid || ! a.pos[kLat].ok) continue;
                if (zones[kLat].rawFaceW <= 0.02f || std::abs (a.pos[kLat].estZCm) > 12.0f) continue;
                float ulx, uly, ulw;
                undistortLocal (zones[kLat].rawCx, zones[kLat].rawCy, zones[kLat].rawFaceW, estT, estK1, ulx, uly, ulw);
                const float zLatK = std::max (35.0f, z0PhysPre - a.pos[kLat].estZCm);
                const float wExpL = w0TruePre * (z0PhysPre / zLatK);
                shiftBloatSum += ulw / std::max (0.02f, wExpL) - 1.0f;
                ++nShiftBloat;
            }
            const bool postureStepBloated = (nShiftBloat == 2 && (shiftBloatSum * 0.5f) > 0.045f);

            double tNum = 36.0 * (double) kDefT, tDen = 36.0;
            double tEst3 = -1.0, tEstDesk = -1.0;
            if (! postureStepBloated)
            {
                for (size_t k : { size_t (3), (size_t) Sequence::kDeskPose })
                {
                    if (k >= zones.size() || ! zones[k].camValid || ! a.pos[k].ok) continue;
                    if (zones[k].rawFaceW <= 0.02f || a.pos[k].estZCm < 10.0f) continue;
                    if (zones[k].stdXCm > 1.5f || zones[k].stdYawDeg > 3.0f || std::abs (a.pos[k].estYawDeg) > 8.0f) continue;
                    float ucx, ucy, uw;
                    undistortLocal (zones[k].rawCx, zones[k].rawCy, zones[k].rawFaceW, estT, estK1, ucx, ucy, uw);
                    const double invDiff = 1.0 / (double) zw - 1.0 / (double) uw;
                    if (invDiff > 0.05)
                    {
                        // 40-1: Match HeadTrackBridge.h::computeMetricPose zScale clamp [0.75, 1.10] 1:1
                        const double zScaleForT = std::clamp ((double) scaleForLens, 0.75, 1.10);
                        const double tEst = (16.4 * zScaleForT) * invDiff / (double) a.pos[k].estZCm;
                        if (tEst >= 0.90 && tEst <= 2.60)
                        {
                            if (k == 3) tEst3 = tEst; else tEstDesk = tEst;
                            const double wt = (double) a.pos[k].estZCm * (double) a.pos[k].estZCm;
                            tNum += wt * tEst;
                            tDen += wt;
                        }
                    }
                }
            }
            // True pinhole optics give identical tEst at LeanFwd (15 cm) and Desk (30 cm); >20% divergence means additive posture bloat
            const bool depthPairConsistent = (tEst3 < 0.0 || tEstDesk < 0.0)
                                          || (std::max (tEst3, tEstDesk) <= 1.20 * std::min (tEst3, tEstDesk));
            if (tDen > 160.0 && depthPairConsistent)
            {
                const float rawT = std::clamp ((float) (tNum / tDen), 0.95f, 2.50f);
                const float diff = rawT - kDefT;
                const float d1   = 0.11f * kDefT, d2 = 0.19f * kDefT;
                const float u    = std::clamp ((std::abs (diff) - d1) / (d2 - d1), 0.0f, 1.0f);
                const float s    = u * u * (3.0f - 2.0f * u);
                estT = std::clamp (kDefT + s * diff, 0.95f, 2.50f);
            }
            else
            {
                tDen = 36.0;
                estT = cal.lensTanHalfHfov2;                     // not told: the one in use
            }

            // Barrel-only radial distortion (k1 <= 0): require bilateral off-axis excursion (dRad = rad - rad0 > 0.045 on BOTH Shift-L & Shift-R)
            double kNum = 0.0, kDen = 0.0;
            int    nBarrel = 0;
            const float x0u    = (zcx - 0.5f) * estT, y0u = (zcy - 0.5f) * estT * kFrameAsp;
            const float rad0   = 3.0f * x0u * x0u + y0u * y0u;
            const float z0Phys = std::clamp ((16.4f * scaleForLens) / (estT * std::max (0.02f, zw)), 30.0f, 450.0f);
            const float w0True = cal.zeroFaceW / std::max (0.55f, 1.0f + estK1 * rad0);
            for (size_t k : { size_t (5), size_t (6) })
            {
                if (k >= zones.size() || ! zones[k].camValid || ! a.pos[k].ok) continue;
                if (zones[k].rawFaceW <= 0.02f || zones[k].stdXCm > 1.5f || zones[k].stdYawDeg > 3.0f) continue;
                float ukx, uky, ukw;
                undistortLocal (zones[k].rawCx, zones[k].rawCy, zones[k].rawFaceW, estT, estK1, ukx, uky, ukw);
                const float xu   = (ukx - 0.5f) * estT;
                const float yu   = (uky - 0.5f) * estT * kFrameAsp;
                const float dRad = (3.0f * xu * xu + yu * yu) - rad0;
                if (dRad > 0.045f)
                {
                    const float zTrueK = std::max (35.0f, z0Phys - a.pos[k].estZCm);
                    const float wExp   = w0True * (z0Phys / zTrueK);
                    const float ratio  = zones[k].rawFaceW / std::max (0.02f, wExp) - 1.0f;
                    if (ratio > -0.28f && ratio < -0.003f)
                    {
                        kNum += (double) dRad * (double) ratio;
                        kDen += (double) dRad * (double) dRad;
                        ++nBarrel;
                    }
                }
            }
            estK1 = (nBarrel == 2 && kDen >= 0.006)
                  ? std::clamp ((float) (kNum / (kDen + 0.004)), -0.22f, 0.0f)
                  : 0.0f;
            told  = (tDen > 160.0 && depthPairConsistent) || (nBarrel == 2 && kDen >= 0.006);
        }
        if (std::abs (estT - kDefT) < 0.04f && std::abs (estK1) < 0.02f)
        {
            estT  = kDefT;             // as good as the usual lens
            estK1 = 0.0f;
        }
        if (told && (std::abs (estT - cal.lensTanHalfHfov2) >= 0.002f || std::abs (estK1 - cal.lensRadialK1) >= 0.001f))
        {
            cal.lensTanHalfHfov2 = estT;
            cal.lensRadialK1     = estK1;
            cal.lensCalibrated   = true;
        }
    }

    float zcxFinal = cal.zeroCx, zcyFinal = cal.zeroCy, zwFinal = cal.zeroFaceW;
    if (cal.hasZero && std::abs (cal.lensRadialK1) >= 1.0e-5f)
        undistortLocal (cal.zeroCx, cal.zeroCy, cal.zeroFaceW, cal.lensTanHalfHfov2, cal.lensRadialK1, zcxFinal, zcyFinal, zwFinal);
    const float z0New     = useZCorr ? std::clamp (16.4f / (cal.lensTanHalfHfov2 * std::max (0.02f, zwFinal)), 30.0f, 450.0f) : safeCamDistAtCapture;
    const float oldZScale = std::clamp (cal.oldScale, 0.75f, 1.10f);   // matches HeadTrackBridge.h::computeMetricPose zScale cap
    const float lensRatio = cal.lensTanHalfHfov2 / std::max (0.5f, oldLensT);
    auto zCorrFor = [&] (size_t k) -> float
    {
        if (! useZCorr) return 1.0f;
        const float zCur  = std::clamp (safeCamDistAtCapture - zones[k].meanZCm / oldZScale, 35.0f, 400.0f);
        const float zTrue = std::max (35.0f, z0New - a.pos[k].estZCm / oldZScale);
        return std::clamp (lensRatio * (zTrue / zCur), 0.70f, 1.45f);
    };

    // 2) Mirror polarity + speed-of-sound lateral scale check from tracking7 Shift-L (idx 5) & Shift-R (idx 6)
    if (a.protocol == Protocol::tracking7 && a.commonTime && zones.size() >= 7
        && zones[5].camValid && zones[6].camValid && a.pos[5].ok && a.pos[6].ok)
    {
        const float x5 = (zones[5].meanXCm - x0) * zCorrFor (5);
        const float x6 = (zones[6].meanXCm - x0) * zCorrFor (6);
        const float camSpan = x6 - x5;
        const float acSpan  = a.pos[6].estXCm - a.pos[5].estXCm;
        cal.opticalSpanCm   = std::abs (camSpan);
        cal.acousticSpanCm  = std::abs (acSpan);
        if (std::abs (camSpan) > 3.0f && std::abs (acSpan) > 4.0f)
        {
            if (camSpan * acSpan < 0.0f)
            {
                cal.mirrorFlipped = true;
                cal.mirrorX       = ! mirrorXAtCapture;
                signMul           = -1.0f;
            }
            const float signFit = cal.mirrorX ? 1.0f : -1.0f;
            float ratio = std::abs (acSpan / camSpan);
            {
                double num = 0.0, den = 0.0;
                for (size_t k : { size_t (1), size_t (2), size_t (5), size_t (6) })
                {
                    if (k >= zones.size() || ! zones[k].camValid || ! a.pos[k].ok) continue;
                    float xCam = (zones[k].meanXCm - x0) * zCorrFor (k) * signMul;
                    if (useZCorr && zones[k].rawFaceW > 0.02f)
                    {
                        // Re-evaluate lateral pose under finalized optics so first-time wide/narrow/barrel takes get exact scale
                        float ukx, uky, ukw;
                        undistortLocal (zones[k].rawCx, zones[k].rawCy, zones[k].rawFaceW,
                                        cal.lensTanHalfHfov2, cal.lensRadialK1, ukx, uky, ukw);
                        const float zTrueK = std::max (35.0f, z0New - a.pos[k].estZCm / oldZScale);
                        xCam = signFit * cal.lensTanHalfHfov2 * ((ukx - 0.5f) * zTrueK - (zcxFinal - 0.5f) * z0New) * cal.oldScale;
                    }
                    const float ry     = (zones[k].meanYawDeg - yaw0) * signMul;
                    const float roomRy = ry + (float) lookingAtCameraDeg (a.pos[k].estXCm, a.pos[k].estZCm, z0New);
                    const float yerr   = std::abs (roomRy - a.pos[k].estYawDeg);
                    const double wPose = (k == 5 || k == 6) ? 2.5 : 0.6;
                    const double w     = wPose / (1.0 + (double) yerr * (double) yerr / 64.0);
                    num += w * (double) xCam * (double) a.pos[k].estXCm;
                    den += w * (double) xCam * (double) xCam;
                }
                if (den > 9.0 && num > 0.0)
                    ratio = (float) (num / den);
            }
            const float candidateScale = cal.oldScale * ratio;
            cal.scaleRefused = keep != nullptr || candidateScale < 0.65f || candidateScale > 1.50f;
            if (! cal.scaleRefused)
            {
                cal.newScale        = std::clamp (candidateScale, 0.65f, 1.50f);
                scaleMul            = cal.newScale / cal.oldScale;
                cal.scaleCalibrated = true;
            }
            else if (cal.newScale < 0.65f || cal.newScale > 1.25f)
            {
                // Never leave an out-of-range stale scale (e.g. 1.29) stuck when a take's span is refused. A measurement can come
                // to 0.65 itself (until 2026-12-31 everything below 0.75 went back to 1 here, away from the angle solved with it)
                cal.scaleRefused    = false;
                cal.scaleReset      = true;
                cal.newScale        = 1.0f;
                scaleMul            = cal.newScale / cal.oldScale;
                cal.scaleCalibrated = true;
            }
        }
    }
    // Fallback mirror polarity check from Yaw-L (idx 1) & Yaw-R (idx 2) if lateral shift wasn't wide enough
    if (! cal.mirrorFlipped && ! cal.scaleCalibrated && a.protocol == Protocol::tracking7 && a.commonTime
        && zones.size() >= 3 && zones[1].camValid && zones[2].camValid && a.pos[1].ok && a.pos[2].ok)
    {
        const float camYawSpan = zones[2].meanYawDeg - zones[1].meanYawDeg;
        const float acYawSpan  = a.pos[2].estYawDeg  - a.pos[1].estYawDeg;
        if (std::abs (camYawSpan) > 6.0f && std::abs (acYawSpan) > 6.0f && camYawSpan * acYawSpan < 0.0f)
        {
            cal.mirrorFlipped = true;
            cal.mirrorX       = ! mirrorXAtCapture;
            signMul           = -1.0f;
        }
    }

    // 3) Stamp calibrated metric coordinates & stillness QC onto each Analysis::pos[k]
    // Evaluates the exact runtime computeMetricPose() equation directly under finalized (lensTanHalfHfov2, lensRadialK1, newScale)
    // so XTPM anchors are a 1:1 identity with runtime tracker output across all camera FOVs and barrel lenses!
    float minRawW = 1.0f, maxRawW = 0.0f, minRawY = 180.0f, maxRawY = -180.0f;
    for (size_t k = 0; k < zones.size(); ++k)
    {
        if (! zones[k].camValid || ! a.pos[k].ok) continue;
        minRawW = std::min (minRawW, zones[k].rawFaceW);
        maxRawW = std::max (maxRawW, zones[k].rawFaceW);
        minRawY = std::min (minRawY, zones[k].rawYawDeg);
        maxRawY = std::max (maxRawY, zones[k].rawYawDeg);
    }
    const bool useRawMetric = useZCorr && (maxRawW - minRawW > 1.0e-4f);
    const float newZScale   = std::clamp (cal.newScale, 0.75f, 1.10f);
    const float zScaleMul   = newZScale / oldZScale;
    const float signOut     = cal.mirrorX ? 1.0f : -1.0f;
    const float yawSignOut  = cal.mirrorX ? -1.0f : 1.0f;
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        if (! zones[k].camValid || ! a.pos[k].ok) continue;
        a.pos[k].hasCamPose   = true;
        const float deskBlend = std::clamp ((a.pos[k].estZCm - 8.0f) / 14.0f, 0.0f, 1.0f);
        const float zTol      = 1.8f + 3.7f * deskBlend;
        float ukx = zones[k].rawCx, uky = zones[k].rawCy, ukw = zones[k].rawFaceW;
        if (std::abs (cal.lensRadialK1) >= 1.0e-5f && zones[k].rawFaceW > 0.02f)
            undistortLocal (zones[k].rawCx, zones[k].rawCy, zones[k].rawFaceW,
                            cal.lensTanHalfHfov2, cal.lensRadialK1, ukx, uky, ukw);
        float xc = 0.0f, zc = 0.0f, yawRel = 0.0f;
        if (useRawMetric && zones[k].rawFaceW > 0.02f)
        {
            const float zCurRaw = std::clamp (z0New * (std::max (0.02f, zwFinal) / std::max (0.02f, ukw)),
                                              25.0f, std::max (320.0f, z0New + 140.0f));
            zc = std::clamp ((z0New - zCurRaw) * newZScale, -90.0f, 90.0f);
            if (a.commonTime)
                zc = std::clamp (zc, a.pos[k].estZCm - zTol, a.pos[k].estZCm + zTol);
            const float zCurClamped = std::clamp (z0New - zc / newZScale, 25.0f, std::max (320.0f, z0New + 140.0f));
            xc     = std::clamp (signOut * cal.lensTanHalfHfov2 * ((ukx - 0.5f) * zCurClamped - (zcxFinal - 0.5f) * z0New) * cal.newScale,
                                 -65.0f, 65.0f);
            yawRel = (maxRawY - minRawY > 1.0f) ? std::clamp (yawSignOut * (zones[k].rawYawDeg - cal.zeroYawDeg), -45.0f, 45.0f)
                                                : (zones[k].meanYawDeg - yaw0) * signMul;
        }
        else
        {
            xc     = (zones[k].meanXCm - x0) * zCorrFor (k) * signMul * scaleMul;
            zc     = (zones[k].meanZCm - z0) * zScaleMul;
            if (a.commonTime)
                zc = std::clamp (zc, a.pos[k].estZCm - zTol, a.pos[k].estZCm + zTol);
            yawRel = (zones[k].meanYawDeg - yaw0) * signMul;
        }
        float yc = 0.0f;
        if (cal.hasZero && zones[k].rawFaceW > 0.02f)
        {
            const float zCurY = std::clamp (z0New - zc / newZScale, 25.0f, std::max (320.0f, z0New + 140.0f));
            yc = std::clamp (((0.5f - uky) * zCurY - (0.5f - zcyFinal) * z0New)
                             * cal.lensTanHalfHfov2 * kFrameAsp * std::clamp (cal.newScale, 0.35f, 2.8f),
                             -40.0f, 40.0f);
        }
        a.pos[k].camXCm       = std::clamp (xc, -45.0f, 45.0f);
        a.pos[k].camYCm       = yc;
        a.pos[k].camZCm       = std::clamp (zc, -60.0f, 90.0f);
        a.pos[k].camYawDeg    = std::clamp (yawRel, -35.0f, 35.0f)
                                + (float) lookingAtCameraDeg (a.pos[k].camXCm, a.pos[k].camZCm, z0New);
        a.pos[k].camStdXCm    = zones[k].stdXCm * zCorrFor (k) * scaleMul;
        a.pos[k].camStdYawDeg = zones[k].stdYawDeg;
        if (a.pos[k].camStdXCm > 1.5f || a.pos[k].camStdYawDeg > 3.0f)
            ++cal.shakyZones;
    }

    // 4) Personal 3D face-depth / ear-pivot scale calibration from acoustic vs optical lateral residuals at Yaw-L / Yaw-R:
    //    Runs AFTER finalized lens optics & XTPM stamping so a.pos[1..2].camXCm is undistorted and FOV-consistent.
    if (a.protocol == Protocol::tracking7 && a.commonTime && zones.size() >= 3
        && zones[1].camValid && zones[2].camValid && a.pos[1].ok && a.pos[2].ok
        && a.pos[1].camStdXCm <= 1.5f && a.pos[2].camStdXCm <= 1.5f
        && a.pos[1].camStdYawDeg <= 3.0f && a.pos[2].camStdYawDeg <= 3.0f
        && std::abs (a.pos[1].estZCm) <= 10.0f && std::abs (a.pos[2].estZCm) <= 10.0f)
    {
        const double yaw1Deg = (double) a.pos[1].camYawDeg - lookingAtCameraDeg (a.pos[1].camXCm, a.pos[1].camZCm, z0New);
        const double yaw2Deg = (double) a.pos[2].camYawDeg - lookingAtCameraDeg (a.pos[2].camXCm, a.pos[2].camZCm, z0New);
        const bool yawMatchesAcoustic = std::abs ((double) a.pos[1].camYawDeg - (double) a.pos[1].estYawDeg) <= 7.5
                                     && std::abs ((double) a.pos[2].camYawDeg - (double) a.pos[2].estYawDeg) <= 7.5;
        if (yaw1Deg < -10.0 && yaw2Deg > 10.0 && yawMatchesAcoustic)
        {
            const double baseScale = (cal.faceDepthScale <= 0.805f || cal.faceDepthScale >= 1.215f) ? 1.0 : (double) cal.faceDepthScale;
            const double faceW = 16.4 * (double) cal.newScale;
            const double l1    = 0.54 * std::sin (yaw1Deg * kPi / 180.0) * faceW;
            const double l2    = 0.54 * std::sin (yaw2Deg * kPi / 180.0) * faceW;
            const double e1    = (double) a.pos[1].camXCm - (double) a.pos[1].estXCm;
            const double e2    = (double) a.pos[2].camXCm - (double) a.pos[2].estXCm;
            if (std::abs (e2 - e1) < 5.5)
            {
                const double mL  = 0.5 * (l1 + l2), mE = 0.5 * (e1 + e2);
                const double num = (l1 - mL) * (e1 - mE) + (l2 - mL) * (e2 - mE);
                const double den = (l1 - mL) * (l1 - mL) + (l2 - mL) * (l2 - mL);
                if (den > 1.5)
                {
                    // 43-1: Stronger ridge regularization (+12.0 cm^2) + 35% anatomical prior shrinkage + yaw agreement gate prevents noise rail slams
                    const double delta = std::clamp (num / (den + 12.0), -0.18, 0.18);
                    const float  cand  = std::clamp ((float) (0.65 * (baseScale + delta) + 0.35 * 1.0), 0.84f, 1.18f);
                    if (std::abs (cand - cal.faceDepthScale) >= 0.025f)
                    {
                        cal.faceDepthScale      = cand;
                        cal.faceDepthCalibrated = true;
                    }
                }
            }
        }
    }

    cal.applied = true;
    char buf[512];
    std::string& log = cal.summaryLog;
    std::snprintf (buf, sizeof (buf), "웹캠이 자세를 본 측정: %d / %zu", cal.validZones, zones.size());
    log += buf;
    if (cal.hasZero)
        log += ", 정면을 영점으로";
    if (cal.mirrorFlipped)
        log += ", 좌우 반전 바로잡음";
    if (cal.scaleCalibrated)
    {
        std::snprintf (buf, sizeof (buf), ", 거리 배율 %.2f -> %.2f (움직인 폭: 소리로 %.1f cm, 웹캠으로 %.1f cm)",
                       cal.oldScale, cal.newScale, cal.acousticSpanCm, cal.opticalSpanCm);
        log += buf;
    }
    if (cal.faceDepthCalibrated)
    {
        std::snprintf (buf, sizeof (buf), ", 얼굴 깊이 배율 %.2f", cal.faceDepthScale);
        log += buf;
    }
    if (cal.lensCalibrated)
    {
        const double hfovDeg = 2.0 * std::atan (0.5 * (double) cal.lensTanHalfHfov2) * (180.0 / kPi);
        std::snprintf (buf, sizeof (buf), ", 카메라 시야각 %.1f° (왜곡 %+.2f)", hfovDeg, cal.lensRadialK1);
        log += buf;
    }
    if (cal.scaleRefused)
    {
        std::snprintf (buf, sizeof (buf), ", 거리 배율은 그대로(움직인 폭이 소리로 %.1f cm, 웹캠으로 %.1f cm라서 믿기 어려움)", cal.acousticSpanCm, cal.opticalSpanCm);
        log += buf;
    }
    if (cal.shakyZones > 0)
    {
        std::snprintf (buf, sizeof (buf), "\n주의: 측정음이 나는 동안 움직인 자세가 %d개 있어요(1.5 cm나 3°보다 많이).", cal.shakyZones);
        log += buf;
    }
    log += "\n";
    return cal;
}

// Where the loudspeakers stand and how the webcam's picture counts, after a measurement
struct Placement
{
    bool   valid   = false;            // there is a half-angle to put in place of the one in use
    bool   byFront = false;            // only the front was measured, which tells the half-angle by its arrival times alone
    bool   bySteps = false;            // the half-angle was told by the steps to the side
    bool   kept    = false;            // the steps to the side told nothing: half-angle and scale are the ones in use
    bool   gotDist = false;            // the loudspeakers' distance was measured as well
    double halfAngleDeg = 25.9, distCm = 200.0;
    double distWeight = 0.0, distLagUs = 0.0;      // see PlacementInUse
    DistanceSeen seen;                 // of this take alone: for a listener or a room that the distance in use has nothing to do with
    UnifiedOpticalCalibration webcam;
};

// Solves both, and leaves the poses in `a` reckoned with them. Half-angle and scale are one pair (kStepsVsItdMaxDeg in XtcDesign.h):
// either both come from this measurement, or both stay as they are in use. Until 2026-12-31 a take whose scale was refused still
// changed the angle (12-29: 40 degrees beside a scale solved for 33), and each take was solved with the lens that the one before
// had left, so that the same recording came to 27.8 degrees the first time and to 32.2 the next.
inline Placement solvePlacement (Analysis& a, const std::vector<OpticalZoneSample>& zones, const WebcamSettings& at,
                                 const PlacementInUse& inUse)
{
    const bool   nine  = a.protocol == Protocol::tracking7;
    const double since = halfAngleSince (inUse, a.frontMeanItdUs);

    const auto solve = [&] (bool keep)
    {
        Placement p;
        p.kept         = keep;
        p.halfAngleDeg = inUse.halfAngleDeg;
        const auto distance = [&] (double angleDeg)
        {
            const auto seen = seeDistance (a, angleDeg);
            return std::make_pair (seen, distanceSince (inUse, seen, angleDeg));
        };
        {
            const auto [s0, d0] = distance (inUse.halfAngleDeg);
            p.seen       = s0;
            p.distCm     = d0.cm;
            p.distWeight = d0.weight;
            p.distLagUs  = d0.frontLagUs;
        }
        const auto speakers = [&] (float scale, float lensT, float lensK1, bool lensKnown)
        {
            double angle = 0.0, dist = 0.0;
            bool   gotDist = false, bySteps = false;
            if (! estimateSpeakerGeometry (a, keep ? std::vector<OpticalZoneSample>() : zones, p.halfAngleDeg, p.distCm, angle, dist, scale,
                                           &gotDist, lensT, lensK1, at.frameAspect, lensKnown, since, &bySteps))
                return false;
            const auto [sn, dn] = distance (angle);
            dist = dn.cm;
            if (p.valid && std::abs (angle - p.halfAngleDeg) <= 0.25 && ! (gotDist && std::abs (dist - p.distCm) > 2.5))
                return false;                                                                          // the same again
            p.valid = true;  p.bySteps = bySteps;  p.gotDist = gotDist;  p.halfAngleDeg = angle;  p.distCm = dist;
            p.seen = sn;  p.distWeight = dn.weight;  p.distLagUs = dn.frontLagUs;
            recomputeAcousticPoses (a, angle, dist);
            return true;
        };
        const auto webcam = [&]
        {
            p.webcam = applyOpticalPoseCalibration (a, zones, at.mirrorX, at.scale, at.camDistCm, at.faceDepthScale,
                                                    at.lensTanHalfHfov2, at.lensRadialK1, at.frameAspect, keep ? &inUse : nullptr);
        };

        if (! speakers (at.scale, 1.498f, 0.0f, false) && a.commonTime && a.frontMeanItdUs >= 90.0)
            if (const double angle = since > 0.0 ? since : woodworthAngleDegFromItdUs (a.frontMeanItdUs); angle >= 10.0 && angle <= 50.0)
            {
                const auto [sf, df] = distance (angle);
                p.byFront      = true;
                p.halfAngleDeg = angle;
                p.seen         = sf;
                p.distCm       = df.cm;
                p.distWeight   = df.weight;
                p.distLagUs    = df.frontLagUs;
                recomputeAcousticPoses (a, angle, p.distCm);
            }
        if (zones.empty())
            return p;
        webcam();
        // So far with the usual lens. The poses have told the webcam's own by now: once more with it. Not where the angle is the
        // one in use, though: the lens has been reckoned from that angle, and would only pull it along a little with every take
        const float lensT = p.webcam.lensTanHalfHfov2, lensK1 = p.webcam.lensRadialK1;
        if (nine && ! keep && p.valid && (p.bySteps || since <= 0.0)
            && speakers (p.webcam.newScale, lensT, lensK1, std::abs (lensT - 1.498f) > 0.01f || std::abs (lensK1) > 0.002f))
            webcam();
        return p;
    };

    auto p = solve (false);
    if (nine && since > 0.0 && ! zones.empty() && (! p.webcam.scaleCalibrated || p.webcam.scaleReset))
        p = solve (true);
    p.kept = p.kept || (since > 0.0 && zones.empty() && p.valid);
    return p;
}

enum class PoseAxis : int
{
    front      = 0,
    yawLeft    = 1,
    yawRight   = 2,
    leanFwd    = 3,
    shiftLeft  = 4,
    shiftRight = 5,
    recline    = 6
};

struct PoseTargetSpec
{
    PoseAxis axis      = PoseAxis::front;
    float    targetVal = 0.0f;    // target value along primary axis (deg for yaw, cm for shift/lean/recline)
    float    minVal    = -3.5f;   // lower bound of green target zone
    float    maxVal    = +3.5f;   // upper bound of green target zone
    float    maxCrossX = 5.5f;    // allowed lateral drift during non-shift poses (cm)
    float    maxCrossY = 7.5f;    // allowed yaw drift during non-yaw poses (deg)
};

inline PoseTargetSpec targetSpecForZone (Protocol proto, int zoneIndex) noexcept
{
    if (proto == Protocol::tracking7)
    {
        switch (zoneIndex)
        {
            case 0:  return { PoseAxis::front,       0.0f,  -4.0f,  +4.0f, 6.0f, 8.0f };
            case 1:  return { PoseAxis::yawLeft,   -12.0f, -22.0f,  -6.5f, 6.0f, 99.0f };
            case 2:  return { PoseAxis::yawRight,  +12.0f,  +6.5f, +22.0f, 6.0f, 99.0f };
            case 3:  return { PoseAxis::leanFwd,   +10.0f,  +4.5f, +24.0f, 6.0f, 8.0f };
            case 4:  return { PoseAxis::front,       0.0f,  -3.0f,  +3.0f, 3.0f, 5.0f };
            // Asked for 10 cm the user moved 8 to 19 (13 on average); 8 leave the smallest gaps to the seat (see PoseBlend)
            case 5:  return { PoseAxis::shiftLeft,  -8.0f, -13.0f,  -5.0f, 99.0f, 8.5f };
            case 6:  return { PoseAxis::shiftRight, +8.0f,  +5.0f, +13.0f, 99.0f, 8.5f };
            // Sequence::kDeskPose. Wide: it is wherever the listener really sits there, and the webcam reads that depth 5 to 12 cm off
            // The listener at whose desk this was tried worked 57 cm in front of the seat (2026-12-25)
            case 7:  return { PoseAxis::leanFwd,   +25.0f, +13.0f, +75.0f, 12.0f, 12.0f };
            // Sequence::kReclinePose: leaning back into the backrest (vertical height drops -2.5..-22 cm and/or depth drops <= -5 cm)
            case 8:  return { PoseAxis::recline,    -7.0f, -22.0f,  -2.5f, 10.0f, 10.0f };
            default: break;
        }
    }
    return { PoseAxis::front, 0.0f, -3.5f, +3.5f, 4.0f, 6.0f };
}

// Pure-C++ deterministic state machine for webcam-guided "hold pose still -> auto-fire sweep" progression.
// Supports mirror-inverted cameras seamlessly on first asymmetric pose and always provides a clean timeout fallback.
struct PoseAutoTriggerState
{
    double holdRequiredSec     = 0.80;   // steady hold inside target zone required to fire
    double oppositeSignHoldSec = 1.15;   // slightly longer steady hold before inferring mirrored camera polarity
    double maxWaitSec          = 10.0;   // safety timeout after prompt finishes (never deadlocks!)
    double noCamFallbackSec    = 3.5;    // natural pause wait when webcam is enabled but temporarily unlocked/absent
    float  maxFrontZ           = 7.5f;   // allowed depth deviation during PoseAxis::front return locks (cm)
    float  maxVelXCmPerSec     = 2.6f;
    float  maxVelYCmPerSec     = 2.6f;
    float  maxVelZCmPerSec     = 3.0f;
    float  maxVelYawDegPerSec  = 5.5f;
    // The speed is read over this long, not from one poll to the next (10 ms): with the webcam 2 m away its own noise of a few
    // tenths of a millimetre per picture is already 3 cm/s. Half of the poses of a sitting user then waited for maxWaitSec
    // (real readings of 2026-12-24); this way 1 in 100, and the median wait fell from 10 to 1.6 s.
    static constexpr double kStillWindowSec = 0.35;

    int    activeZone    = -1;
    double zoneEnterSec  = 0.0;
    double holdStartSec  = -1.0;
    double oppStartSec   = -1.0;

    struct Reading { double t = 0.0; float v[4] = {}; };          // x, y, z, yaw
    std::array<Reading, 64> recent {};
    int    numRecent = 0, nextRecent = 0;
    double newestSec = 0.0;

    // Did the head stay where it is now for the last kStillWindowSec (or since this pose began)?
    bool heldStill (double nowSec, float xCm, float yCm, float zCm, float yawDeg) noexcept
    {
        const float now[4] = { xCm, yCm, zCm, yawDeg };
        const float limit[4] = { maxVelXCmPerSec, maxVelYCmPerSec, maxVelZCmPerSec, maxVelYawDegPerSec };
        bool any = false, still = true;
        for (int c = 0; c < 4; ++c)
        {
            float lo = now[c], hi = now[c];
            for (int i = 0; i < numRecent; ++i)
                if (const auto& q = recent[(size_t) i]; q.t < nowSec && nowSec - q.t <= kStillWindowSec)
                {
                    any = true;
                    lo = std::min (lo, q.v[c]);
                    hi = std::max (hi, q.v[c]);
                }
            still = still && hi - lo <= limit[c] * (float) kStillWindowSec;
        }
        if (numRecent == 0 || nowSec - newestSec >= 0.007)       // 64 of them are always more than kStillWindowSec
        {
            recent[(size_t) nextRecent] = { nowSec, { xCm, yCm, zCm, yawDeg } };
            nextRecent = (nextRecent + 1) % (int) recent.size();
            numRecent  = std::min (numRecent + 1, (int) recent.size());
            newestSec  = nowSec;
        }
        return any && still;
    }

    bool   hasBaseZero   = false;
    bool   nearSeat      = true;     // the first front only counts where the zero says that the seat is (false: still at the desk)
    float  baseX = 0.0f, baseY = 0.0f, baseZ = 0.0f, baseYaw = 0.0f;
    bool   signLocked    = false;
    float  inferredSign  = 1.0f;   // +1 normal, -1 if webcam pre-mirrored before acoustic calibration

    void resetSession() noexcept
    {
        activeZone    = -1;
        zoneEnterSec  = 0.0;
        holdStartSec  = -1.0;
        oppStartSec   = -1.0;
        numRecent     = nextRecent = 0;
        hasBaseZero   = false;
        baseX = baseY = baseZ = baseYaw = 0.0f;
        signLocked    = false;
        inferredSign  = 1.0f;
    }

    void beginZone (int zoneIndex, double nowSec) noexcept
    {
        activeZone    = zoneIndex;
        zoneEnterSec  = nowSec;
        holdStartSec  = -1.0;
        oppStartSec   = -1.0;
        numRecent     = nextRecent = 0;
    }

    void setFrontBaseline (float xCm, float zCm, float yawDeg, float yCm = 0.0f) noexcept
    {
        hasBaseZero = true;
        baseX       = xCm;
        baseY       = yCm;
        baseZ       = zCm;
        baseYaw     = yawDeg;
    }

    struct EvalResult
    {
        bool  inTarget     = false;
        bool  isStill      = false;
        bool  readyToFire  = false;
        bool  timedOut     = false;
        float holdProgress = 0.0f;   // 0..1 visual lock ring progress
        float relXCm       = 0.0f;
        float relYCm       = 0.0f;
        float relZCm       = 0.0f;
        float relYawDeg    = 0.0f;
    };

    EvalResult update (Protocol proto, int zoneIndex, double nowSec,
                       bool camLocked, float xCm, float zCm, float yawDeg, float yCm = 0.0f) noexcept
    {
        if (activeZone != zoneIndex)
            beginZone (zoneIndex, nowSec);

        EvalResult r;
        const double waited = std::max (0.0, nowSec - zoneEnterSec);
        if (! camLocked)
        {
            holdStartSec  = -1.0;
            oppStartSec   = -1.0;
            numRecent     = nextRecent = 0;
            if (waited >= noCamFallbackSec)   // camera dropped/absent: fall back smoothly at protocol pause cadence
            {
                r.readyToFire = true;
                r.timedOut    = true;
            }
            return r;
        }

        // If Zone 0 locked via no-webcam fallback, fall back on subsequent zones to calibrated (x,y,z,yaw) relative to 0
        // rather than pinning rel* = 0 and stalling every remaining zone for the full 10 s maxWaitSec!
        const bool  useRel = hasBaseZero || zoneIndex > 0;
        const float rx  = useRel ? ((hasBaseZero ? (xCm - baseX) : xCm) * inferredSign) : 0.0f;
        const float rUp = useRel ? (hasBaseZero ? (yCm - baseY) : yCm) : 0.0f;
        const float rz  = useRel ? (hasBaseZero ? (zCm - baseZ) : zCm) : 0.0f;
        const float ry  = useRel ? ((hasBaseZero ? (yawDeg - baseYaw) : yawDeg) * inferredSign) : 0.0f;
        r.relXCm    = rx;
        r.relYCm    = rUp;
        r.relZCm    = rz;
        r.relYawDeg = ry;

        const bool still = heldStill (nowSec, xCm, yCm, zCm, yawDeg);
        r.isStill = still;

        const PoseTargetSpec spec = targetSpecForZone (proto, zoneIndex);
        auto checkAxis = [&] (float val, float crossX, float crossY) -> bool
        {
            return val >= spec.minVal && val <= spec.maxVal
                && std::abs (crossX) <= spec.maxCrossX
                && std::abs (crossY) <= spec.maxCrossY;
        };

        bool inZone = false;
        bool inOppositeZone = false;
        if (zoneIndex == 0 && ! hasBaseZero)
        {
            // Initial Zone 0 defines the listener's natural front zero-point -> any comfortable steady posture qualifies!
            inZone = nearSeat;
            if (! nearSeat)          // the way there
            {
                r.relXCm = xCm;
                r.relZCm = zCm;
            }
        }
        else
        {
            switch (spec.axis)
            {
                case PoseAxis::front:
                    inZone = (std::abs (rx) <= spec.maxCrossX && std::abs (ry) <= spec.maxCrossY && std::abs (rz) <= maxFrontZ);
                    break;
                case PoseAxis::yawLeft:
                case PoseAxis::yawRight:
                    inZone = checkAxis (ry, rx, 0.0f);
                    if (! signLocked && spec.axis == PoseAxis::yawLeft)
                        inOppositeZone = checkAxis (-ry, rx, 0.0f);
                    break;
                case PoseAxis::leanFwd:
                    inZone = checkAxis (rz, rx, ry);
                    break;
                case PoseAxis::shiftLeft:
                case PoseAxis::shiftRight:
                    inZone = checkAxis (rx, 0.0f, ry);
                    if (! signLocked && spec.axis == PoseAxis::shiftLeft)
                        inOppositeZone = checkAxis (-rx, 0.0f, ry);
                    break;
                case PoseAxis::recline:
                    inZone = ((rUp >= spec.minVal && rUp <= spec.maxVal)
                              || (rz <= -5.0f && rz >= -45.0f && rUp <= -0.5f))
                          && std::abs (rx) <= spec.maxCrossX && std::abs (ry) <= spec.maxCrossY;
                    break;
            }
        }

        r.inTarget = inZone;
        if (inZone && still)
        {
            oppStartSec = -1.0;
            if (holdStartSec < 0.0) holdStartSec = nowSec;
            const double held = nowSec - holdStartSec;
            r.holdProgress = (float) std::clamp (held / std::max (0.1, holdRequiredSec), 0.0, 1.0);
            if (held >= holdRequiredSec)
            {
                if (spec.axis == PoseAxis::yawLeft || spec.axis == PoseAxis::shiftLeft)
                    signLocked = true;
                r.readyToFire = true;
            }
        }
        else if (inOppositeZone && still)
        {
            // Uncalibrated pre-mirrored webcam: user turned/shifted steadily the expected direction -> flip inferred sign cleanly!
            holdStartSec = -1.0;
            if (oppStartSec < 0.0) oppStartSec = nowSec;
            const double held = nowSec - oppStartSec;
            r.holdProgress = (float) std::clamp (held / std::max (0.1, oppositeSignHoldSec), 0.0, 1.0);
            r.inTarget = true;
            if (held >= oppositeSignHoldSec)
            {
                inferredSign = -inferredSign;
                signLocked   = true;
                r.relXCm     = -rx;
                r.relYawDeg  = -ry;
                r.readyToFire = true;
            }
        }
        else
        {
            holdStartSec = -1.0;
            oppStartSec  = -1.0;
            r.holdProgress = 0.0f;
        }

        if (! r.readyToFire && waited >= maxWaitSec)
        {
            r.readyToFire = true;
            r.timedOut    = true;
        }
        return r;
    }
};

inline void appendPosesTrailer (std::ostream& o, const std::vector<CachedPoseSpectrum>& poses)
{
    if (poses.empty()) return;
    auto u32 = [&] (uint32_t v) { o.write ((const char*) &v, 4); };
    auto f32 = [&] (float v)    { o.write ((const char*) &v, 4); };
    uint32_t validCount = 0;
    bool truePoses  = true;
    bool hasHeight  = false;
    bool anyLegacy  = false;
    bool anyPreLF05 = false;
    for (const auto& cp : poses)
        if (! cp.hL.empty() && cp.hL.size() == cp.hR.size() && cp.binHz > 0.0 && validCount < 32)
        {
            ++validCount;
            truePoses  = truePoses && cp.truePose;
            anyLegacy  = anyLegacy || cp.legacyTag;
            anyPreLF05 = anyPreLF05 || cp.preLF05;
            if (std::abs (cp.yCm) > 0.01f || cp.kind == 8u || cp.kind >= 16u)
                hasHeight = true;
        }
    if (validCount == 0) return;

    const uint32_t pver = truePoses ? (hasHeight ? 3u : 2u) : 1u;
    const uint32_t ptag = anyLegacy ? kFineCacheTagLegacy : (anyPreLF05 ? kFineCacheTagLF04 : kFineCacheTag);
    o.write ("XTPM", 4);
    u32 (pver);
    u32 (ptag);
    u32 (validCount);
    uint32_t written = 0;
    for (const auto& cp : poses)
    {
        if (cp.hL.empty() || cp.hL.size() != cp.hR.size() || cp.binHz <= 0.0 || written >= validCount)
            continue;
        u32 (cp.kind);
        f32 (cp.xCm);
        f32 (cp.zCm);
        f32 (cp.yawDeg);
        if (pver >= 3u)
            f32 (cp.yCm);
        const double binHz = cp.binHz;
        o.write ((const char*) &binHz, 8);
        u32 ((uint32_t) cp.hL.size());
        for (const auto* src : { &cp.hL, &cp.hR })
            for (const auto& c : *src)
            {
                f32 ((float) c.real());
                f32 ((float) c.imag());
            }
        ++written;
    }
}

inline void appendLongAndCache (std::ostream& o, uint32_t longTaps,
                                const std::vector<FrontResponses>& front6,
                                const std::vector<FrontResponses>& longFront, double fs,
                                const std::vector<CachedPoseSpectrum>* offPoses = nullptr)
{
    if (longTaps == 0 || front6.empty() || longFront.size() != front6.size()) return;
    for (const auto& fr : longFront)
        for (const auto& h : fr.h)
            if (h.size() != longTaps) return;
    auto u32 = [&] (uint32_t v) { o.write ((const char*) &v, 4); };
    auto f32 = [&] (float v) { o.write ((const char*) &v, 4); };
    o.write ("XTCL", 4);
    u32 (1);
    u32 (longTaps);
    u32 ((uint32_t) longFront.size());
    for (const auto& fr : longFront)
        for (size_t q = 0; q < 4; ++q)
            o.write ((const char*) fr.h[q].data(), (std::streamsize) longTaps * 4);

    const auto fit = precomputeDefaultFine (front6, longFront, fs);
    if (! fit.hL.empty() && fit.hL.size() == fit.hR.size() && fit.binHz > 0.0)
    {
        o.write ("XTCF", 4);
        u32 (1);
        u32 (kFineCacheTag);
        const double binHz = fit.binHz;
        o.write ((const char*) &binHz, 8);
        u32 ((uint32_t) fit.hL.size());
        for (const auto* src : { &fit.hL, &fit.hR })
            for (const auto& c : *src)
            {
                f32 ((float) c.real());
                f32 ((float) c.imag());
            }
    }
    if (offPoses != nullptr && ! offPoses->empty())
        appendPosesTrailer (o, *offPoses);
}

// Precomputes full 150 ms delay-normalized off-center pose spectra (XTPM) from a tracking7 measurement.
// Every zone keeps the pose the head really had there (moving to the left also turns and leans a little), and its filter
// is fitted to what the engine makes of the loudspeakers in that pose: the near one delayed below 1.1 kHz (HeadAlign.h).
inline std::vector<CachedPoseSpectrum> buildOffCenterPoseSpectra (const Analysis& a, double angle, double speakerDistCm = 200.0)
{
    std::vector<CachedPoseSpectrum> out;
    if (a.protocol != Protocol::tracking7 || ! a.commonTime || a.longTaps <= 0 || a.pos.size() < 7 || angle == 0.0)
        return out;

    // Zone indices in tracking7: 1=YawLeft(k=1), 2=YawRight(k=2), 3=LeanFwd(k=3), 4=ShiftLeft(k=5), 5=ShiftRight(k=6), 7=Desk(k=7), 8=Recline(k=8)
    struct ZoneMap { size_t posIdx; uint32_t kind; };
    const ZoneMap zones[] = { { 1, 1u }, { 2, 2u }, { 3, 3u }, { 5, 4u }, { 6, 5u },
                              { (size_t) Sequence::kDeskPose, 7u }, { (size_t) Sequence::kReclinePose, 8u } };

    for (const auto& zm : zones)
    {
        if (zm.posIdx >= a.pos.size() || ! a.pos[zm.posIdx].ok) continue;   // 7/8-pose older recordings skip trailing zones cleanly
        PositionResult pr = a.pos[zm.posIdx];
        const float xCm    = std::clamp (pr.hasCamPose ? pr.camXCm    : pr.estXCm,    -60.0f, 60.0f);
        const float yCm    = pr.hasCamPose ? std::clamp (pr.camYCm, -35.0f, 35.0f) : 0.0f;
        const float zCm    = std::clamp (pr.hasCamPose ? pr.camZCm    : pr.estZCm,    -60.0f, 90.0f);
        const float yawDeg = std::clamp (pr.hasCamPose ? pr.camYawDeg : pr.estYawDeg, -45.0f, 45.0f);

        // Skip timed-out webcam poses that stayed on top of Front or a previously saved anchor (prevents 4D Kriging ill-conditioning)
        if (pr.hasCamPose)
        {
            auto poseLike = [] (double ax, double ay, double az, double ayaw, double bx, double by, double bz, double byaw) noexcept
            {
                const double d2 = ((ax - bx) / 9.0) * ((ax - bx) / 9.0) + ((ay - by) / 11.0) * ((ay - by) / 11.0)
                                + ((az - bz) / 18.0) * ((az - bz) / 18.0) + ((ayaw - byaw) / 20.0) * ((ayaw - byaw) / 20.0);
                const double r  = std::sqrt (3.0 * d2);
                return (1.0 + r) * std::exp (-r);
            };
            double maxLike = poseLike (xCm, yCm, zCm, yawDeg, 0.0, 0.0, 0.0, 0.0);
            for (const auto& prev : out)
                if (prev.truePose)
                    maxLike = std::max (maxLike, poseLike (xCm, yCm, zCm, yawDeg, prev.xCm, prev.yCm, prev.zCm, prev.yawDeg));
            if (maxLike >= 0.948)
                continue;
        }

        const double lag = std::clamp (headDelaySeconds (xCm, zCm, std::clamp (speakerDistCm, 45.0, 500.0), std::abs (angle)),
                                       -kLowAlignMaxUs * 1.0e-6, kLowAlignMaxUs * 1.0e-6);
        const bool rightIsNear = lag > 0.0;
        for (auto* h : { rightIsNear ? &pr.lFromR    : &pr.lFromL,    rightIsNear ? &pr.rFromR    : &pr.rFromL,
                         rightIsNear ? &pr.longIR[2] : &pr.longIR[0], rightIsNear ? &pr.longIR[3] : &pr.longIR[1] })
            delayLowIR (*h, std::abs (lag), a.fs);

        std::vector<FrontResponses> f6, lf;
        if (angle > 0.0)
        {
            f6.push_back ({ { pr.lFromL, pr.rFromL, pr.lFromR, pr.rFromR } });
            lf.push_back ({ pr.longIR });
        }
        else
        {
            f6.push_back ({ { pr.lFromR, pr.rFromR, pr.lFromL, pr.rFromL } });
            lf.push_back ({ { pr.longIR[2], pr.longIR[3], pr.longIR[0], pr.longIR[1] } });
        }
        auto fit = precomputeDefaultFine (f6, lf, a.fs, true);
        if (! fit.hL.empty() && fit.hL.size() == fit.hR.size() && fit.binHz > 0.0)
        {
            CachedPoseSpectrum cp;
            cp.kind   = zm.kind;
            cp.xCm    = xCm;
            cp.yCm    = yCm;
            cp.zCm    = zCm;
            cp.yawDeg = yawDeg;
            cp.truePose = true;
            cp.binHz  = fit.binHz;
            cp.hL     = std::move (fit.hL);
            cp.hR     = std::move (fit.hR);
            out.push_back (std::move (cp));
        }
    }
    return out;
}

inline void appendRoomEqTrailer (std::ostream& o, const std::vector<RoomEqPoseMap>& maps)
{
    if (maps.empty()) return;
    auto u32 = [&] (uint32_t v) { o.write ((const char*) &v, 4); };
    auto f32 = [&] (float v)    { o.write ((const char*) &v, 4); };
    const uint32_t count = (uint32_t) std::min<size_t> (maps.size(), 32u);
    o.write ("XTCE", 4);
    u32 (2u);   // Room EQ v2 (Psychoacoustic FDW + 4-path incoh ref + Empirical-Bayes shrinkage)
    u32 ((uint32_t) kRoomEqBins);
    u32 (count);
    for (uint32_t i = 0; i < count; ++i)
    {
        const auto& m = maps[i];
        u32 (m.kind);
        f32 (m.xCm);
        f32 (m.yCm);
        f32 (m.zCm);
        f32 (m.validLoHz);
        o.write ((const char*) m.midErrDb.data(),    (std::streamsize) ((size_t) kRoomEqBins * 4u));
        o.write ((const char*) m.stereoErrDb.data(), (std::streamsize) ((size_t) kRoomEqBins * 4u));
    }
}

inline void appendMicCalTrailer (std::ostream& o, uint32_t micCalMask, uint64_t hashL, uint64_t hashR)
{
    if ((micCalMask & 3u) == 0u) return;
    auto u32 = [&] (uint32_t v) { o.write ((const char*) &v, 4); };
    o.write ("XTCM", 4);
    u32 (1u);
    u32 (micCalMask & 3u);
    o.write ((const char*) &hashL, 8);
    o.write ((const char*) &hashR, 8);
}

// Extracts Front + all measured off-center 3D spatial room-acoustics maps (25-534 Hz, 1/12-oct) from an Analysis.
// Prefers full 450 ms roomIR (Psychoacoustic FDW) when present, falling back seamlessly to 170 ms longIR.
inline std::vector<RoomEqPoseMap> buildRoomEqPoseMaps (const Analysis& a, double angle, double speakerDistCm = 200.0)
{
    std::vector<RoomEqPoseMap> out;
    if (! a.commonTime || a.longTaps <= 0 || angle == 0.0)
        return out;

    auto orientIR = [angle] (const std::array<std::vector<float>, 4>& src) -> FrontResponses
    {
        if (angle > 0.0) return { src };
        return { { src[2], src[3], src[0], src[1] } };
    };
    auto pickRoomIr = [] (const PositionResult& pr) -> const std::array<std::vector<float>, 4>&
    {
        return ! pr.roomIR[0].empty() ? pr.roomIR : pr.longIR;
    };

    std::vector<FrontResponses> frontLong;
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        const int subjNum = (a.protocol == Protocol::quickFront2 && k == 1) ? 5 : ((int) k + 1);
        const auto& src = pickRoomIr (a.pos[k]);
        if (a.pos[k].ok && ownEarPerEarWeight (subjNum) > 0.0 && ! src[0].empty())
            frontLong.push_back (orientIR (src));
    }
    if (frontLong.empty())
        return out;

    std::vector<double> frontMidRef, frontStRef;
    RoomEqPoseMap frontMap;
    if (! extractRoomEqPoseMap (frontLong, a.fs, 0u, 0.0f, 0.0f, 0.0f, 28.0f,
                                frontMap, nullptr, nullptr, &frontMidRef, &frontStRef))
        return out;
    out.push_back (std::move (frontMap));

    if (a.protocol == Protocol::tracking7 && a.pos.size() >= 7)
    {
        const double useDist  = std::clamp (speakerDistCm, 45.0, 500.0);
        const double useAngle = std::abs (angle);
        struct ZoneMap { size_t posIdx; uint32_t kind; };
        const ZoneMap zones[] = { { 1, 1u }, { 2, 2u }, { 3, 3u }, { 5, 4u }, { 6, 5u },
                                  { (size_t) Sequence::kDeskPose, 7u }, { (size_t) Sequence::kReclinePose, 8u } };
        for (const auto& zm : zones)
        {
            if (zm.posIdx >= a.pos.size() || ! a.pos[zm.posIdx].ok) continue;
            const auto& pr = a.pos[zm.posIdx];
            const auto& src = pickRoomIr (pr);
            if (src[0].empty()) continue;
            const float xCm = std::clamp (pr.hasCamPose ? pr.camXCm : pr.estXCm, -60.0f, 60.0f);
            const float yCm = pr.hasCamPose ? std::clamp (pr.camYCm, -35.0f, 35.0f) : 0.0f;
            const float zCm = std::clamp (pr.hasCamPose ? pr.camZCm : pr.estZCm, -60.0f, 90.0f);
            // Skip pure in-place head turns (< 4 cm 3D translation) so Front isn't polluted with near-duplicate nodes
            const float dist3d = std::sqrt (xCm * xCm + yCm * yCm + zCm * zCm);
            if (dist3d < 4.0f)
                continue;
            FrontResponses aligned = orientIR (src);
            // Match live SpeakerWavefrontTracker (<1.1 kHz near-speaker delay) so coherent pMid (S0+S2, S1+S3)
            // reflects the actual wavefront-aligned bass/low-mid summed at the listener's ears!
            const double lag = std::clamp (headDelaySeconds (xCm, zCm, useDist, useAngle),
                                           -kLowAlignMaxUs * 1.0e-6, kLowAlignMaxUs * 1.0e-6);
            const bool rightIsNear = lag > 0.0;
            delayLowIR (aligned.h[rightIsNear ? 2 : 0], std::abs (lag), a.fs);
            delayLowIR (aligned.h[rightIsNear ? 3 : 1], std::abs (lag), a.fs);

            std::vector<FrontResponses> one { std::move (aligned) };
            RoomEqPoseMap rm;
            if (extractRoomEqPoseMap (one, a.fs, zm.kind, xCm, yCm, zCm, 28.0f, rm, &frontMidRef, &frontStRef))
                out.push_back (std::move (rm));
        }
    }
    return out;
}

inline bool writeXtch (const std::string& path, const Analysis& a, double angle, double speakerDistCm = 200.0,
                       bool hasAutoGeom = false, double autoAngle = 25.9, double autoDistCm = 200.0)
{
    std::ofstream o (pathOf (path), std::ios::binary);
    if (! o) return false;
    auto u32 = [&] (uint32_t v) { o.write ((const char*) &v, 4); };
    auto f32 = [&] (float v) { o.write ((const char*) &v, 4); };
    o.write ("XTCH", 4); u32 (a.commonTime ? 2 : 1); u32 ((uint32_t) a.fs); u32 ((uint32_t) a.taps); u32 ((uint32_t) a.numOk());
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        if (! a.pos[k].ok) continue;
        // In quickFront2 mode (2 front sweeps), name the second front sweep "MyEars-5" so ownEarPerEarWeight (1 || 5),
        // XTCL and XTCF are the same in 2-front, 5-position and tracking7 files.
        const size_t subjNum = (a.protocol == Protocol::quickFront2 && k == 1) ? 5 : (k + 1);
        const std::string name = "MyEars-" + std::to_string (subjNum);
        u32 ((uint32_t) name.size()); o.write (name.data(), (std::streamsize) name.size());
        f32 (1.0f); u32 (2);
        const auto& p = a.pos[k];
        f32 ((float) angle);  o.write ((const char*) p.lFromL.data(), a.taps * 4); o.write ((const char*) p.rFromL.data(), a.taps * 4);
        f32 ((float) -angle); o.write ((const char*) p.lFromR.data(), a.taps * 4); o.write ((const char*) p.rFromR.data(), a.taps * 4);
    }
    if (a.commonTime && a.longTaps > 0 && angle != 0.0)
    {
        std::vector<FrontResponses> front6, longFront;
        for (size_t k = 0; k < a.pos.size(); ++k)
        {
            const int subjNum = (a.protocol == Protocol::quickFront2 && k == 1) ? 5 : ((int) k + 1);
            if (! (ownEarPerEarWeight (subjNum) > 0.0) || ! a.pos[k].ok) continue;
            const auto& p = a.pos[k];
            if (angle > 0.0)
            {
                front6.push_back ({ { p.lFromL, p.rFromL, p.lFromR, p.rFromR } });
                longFront.push_back ({ p.longIR });
            }
            else
            {
                front6.push_back ({ { p.lFromR, p.rFromR, p.lFromL, p.rFromL } });
                longFront.push_back ({ { p.longIR[2], p.longIR[3], p.longIR[0], p.longIR[1] } });
            }
        }
        const auto offPoses = buildOffCenterPoseSpectra (a, angle, speakerDistCm);
        appendLongAndCache (o, (uint32_t) a.longTaps, front6, longFront, a.fs, &offPoses);
        // Backward-compatible 28-byte "XTPG" v2 trailer recording BOTH baked XTPM geometry and pure auto-estimated geometry
        const uint32_t pgVer = 2u;
        const float pgAng   = (float) std::clamp (std::abs (angle), 8.0, 55.0);
        const float pgDist  = (float) std::clamp (speakerDistCm, 45.0, 500.0);
        const float aAng    = (float) std::clamp (std::abs (autoAngle), 8.0, 55.0);
        const float aDist   = (float) std::clamp (autoDistCm, 45.0, 500.0);
        const uint32_t aFlg = hasAutoGeom ? 1u : 0u;
        o.write ("XTPG", 4);
        u32 (pgVer);
        f32 (pgAng);
        f32 (pgDist);
        f32 (aAng);
        f32 (aDist);
        u32 (aFlg);
        const auto roomEqMaps = buildRoomEqPoseMaps (a, angle, speakerDistCm);
        appendRoomEqTrailer (o, roomEqMaps);
        appendMicCalTrailer (o, a.micCalMask, a.micCalHashL, a.micCalHashR);
    }
    o.close();                   // a full disk may show itself only now
    return (bool) o;
}

// ---------------------------------------------------------------------------------------------
// An ear file as it is on disk. Those written until 2026-12-24 can carry more than one sitting: behind the newest one's
// positions ("MyEars-<n>") the front positions of earlier ones ("Earlier<k>-<n>"). They are still read and used as they are.
struct RawSubject { std::string name; float priority = 1.0f; std::vector<float> az; std::vector<std::vector<float>> l, r; };
struct RawFile
{
    uint32_t version = 0, fs = 0, taps = 0, longTaps = 0;
    double poseHalfAngleDeg = 25.9, poseDistCm = 200.0;
    bool   hasPoseGeometry  = false;
    double autoHalfAngleDeg = 25.9, autoDistCm = 200.0;
    bool   hasAutoGeometry  = false;
    std::vector<RawSubject> subjects;
    std::vector<FrontResponses> longFront;
    double cachedBinHz = 0.0;
    bool   cachedTagLegacy = false;   // true when XTCF != current kFineCacheTag (triggers LF06 Front rebuild)
    bool   cachedPreLF04   = false;   // 41-4: true ONLY for pre-LF04 ("LF03") files lacking bassLeadPhasor
    std::vector<cd> cachedHL, cachedHR;
    std::vector<CachedPoseSpectrum> cachedPoses;
    ClosedLoopResidual closedLoop;
    std::vector<RoomEqPoseMap> roomEqPoses;
    uint32_t roomEqVersion = 0;
    uint32_t micCalMask  = 0;
    uint64_t micCalHashL = 0;
    uint64_t micCalHashR = 0;
};

inline bool isFrontSubject (const RawSubject& q, uint32_t version)
{
    if (version != 2 || q.az.size() != 2 || ! (q.az[0] * q.az[1] < 0.0f)) return false;
    const bool earlier = q.name.rfind (kEarlierPrefix, 0) == 0;
    const size_t dash = q.name.rfind ('-');
    if (dash == std::string::npos || (! earlier && q.name.rfind ("MyEars-", 0) != 0)) return false;
    return ownEarPerEarWeight (std::atoi (q.name.c_str() + dash + 1)) > 0.0;
}

inline FrontResponses frontFromRaw (const RawSubject& q)
{
    const size_t li = q.az[0] > 0.0f ? 0 : 1, ri = 1 - li;
    return { { q.l[li], q.r[li], q.l[ri], q.r[ri] } };
}

inline bool readXtch (const std::string& path, RawFile& out)
{
    out = RawFile();
    std::ifstream in (pathOf (path), std::ios::binary);
    auto rd = [&] (void* p, size_t n) { return (bool) in.read ((char*) p, (std::streamsize) n); };
    auto real = [] (const std::vector<float>& v) { for (float f : v) if (! believable (f)) return false; return true; };
    char magic[4]; uint32_t n = 0;
    if (! in || ! rd (magic, 4) || std::memcmp (magic, "XTCH", 4) != 0) return false;
    if (! rd (&out.version, 4) || (out.version != 1 && out.version != 2) || ! rd (&out.fs, 4) || ! rd (&out.taps, 4) || ! rd (&n, 4)) return false;
    if (out.fs < 12000 || out.fs > 1000000 || out.taps == 0 || out.taps > 65536 || n > 1000) return false;      // below 12 kHz: see fitLong's DEC
    uint32_t nFrontExpected = 0;
    bool gotFallbackAngle = false;
    for (uint32_t s = 0; s < n; ++s)
    {
        RawSubject q; uint32_t len = 0, nAz = 0;
        if (! rd (&len, 4) || len > 256) return false;
        q.name.assign (len, ' ');
        if (! rd (q.name.data(), len) || ! rd (&q.priority, 4) || ! rd (&nAz, 4) || nAz > 1000 || ! std::isfinite (q.priority)) return false;
        for (uint32_t i = 0; i < nAz; ++i)
        {
            float az = 0; std::vector<float> l (out.taps), r (out.taps);
            if (! rd (&az, 4) || ! rd (l.data(), l.size() * 4) || ! rd (r.data(), r.size() * 4)) return false;
            if (! std::isfinite (az) || ! real (l) || ! real (r)) return false;
            q.az.push_back (az); q.l.push_back (std::move (l)); q.r.push_back (std::move (r));
        }
        if (! gotFallbackAngle && ! q.az.empty() && std::abs (q.az[0]) >= 5.0f)
        {
            out.poseHalfAngleDeg = std::clamp ((double) std::abs (q.az[0]), 8.0, 55.0);
            gotFallbackAngle = true;
        }
        if (isFrontSubject (q, out.version)) ++nFrontExpected;
        out.subjects.push_back (std::move (q));
    }
    if (out.version == 2 && nFrontExpected > 0 && rd (magic, 4) && std::memcmp (magic, "XTCL", 4) == 0)
    {
        uint32_t lver = 0, ltaps = 0, nFront = 0;
        if (rd (&lver, 4) && rd (&ltaps, 4) && rd (&nFront, 4)
            && lver == 1 && ltaps > 0 && ltaps <= 65536 && nFront == nFrontExpected)
        {
            std::vector<FrontResponses> lf (nFront);
            bool ok = true;
            for (uint32_t i = 0; i < nFront && ok; ++i)
                for (size_t q = 0; q < 4 && ok; ++q)
                {
                    lf[i].h[q].resize (ltaps);
                    ok = rd (lf[i].h[q].data(), (size_t) ltaps * 4) && real (lf[i].h[q]);
                }
            if (ok)
            {
                out.longTaps = ltaps;
                out.longFront = std::move (lf);
                bool hasNextMagic = rd (magic, 4);

                if (hasNextMagic && std::memcmp (magic, "XTCF", 4) == 0)
                {
                    uint32_t fver = 0, ftag = 0, nBins = 0;
                    double binHz = 0.0;
                    bool cfOk = rd (&fver, 4) && rd (&ftag, 4) && rd (&binHz, 8) && rd (&nBins, 4)
                             && fver == 1 && (ftag == kFineCacheTag || ftag == kFineCacheTagLF05 || ftag == kFineCacheTagLF04 || ftag == kFineCacheTagLegacy)
                             && std::isfinite (binHz) && binHz > 0.0 && isValidHalfSpectrumBins (nBins);
                    if (cfOk)
                    {
                        std::vector<float> buf ((size_t) nBins * 4);
                        cfOk = rd (buf.data(), buf.size() * 4);
                        if (cfOk)
                        {
                            bool finOk = true;
                            for (float v : buf) if (! believable (v)) { finOk = false; break; }
                            if (finOk)
                            {
                                out.cachedBinHz     = binHz;
                                out.cachedTagLegacy = (ftag != kFineCacheTag);   // stale LF03/LF04/LF05 must rebuild LF06 Front
                                out.cachedPreLF04   = (ftag == kFineCacheTagLegacy);   // 41-4: only LF03 lacks bassLeadPhasor
                                out.cachedHL.resize (nBins);
                                out.cachedHR.resize (nBins);
                                for (uint32_t k = 0; k < nBins; ++k)
                                {
                                    out.cachedHL[k] = { buf[2 * k], buf[2 * k + 1] };
                                    out.cachedHR[k] = { buf[2 * (nBins + k)], buf[2 * (nBins + k) + 1] };
                                }
                            }
                            else
                            {
                                cfOk = false;
                            }
                        }
                    }
                    hasNextMagic = cfOk && rd (magic, 4);
                }
                if (hasNextMagic && std::memcmp (magic, "XTPM", 4) == 0)
                {
                    uint32_t pver = 0, ptag = 0, nPoses = 0;
                    bool posesOk = rd (&pver, 4) && rd (&ptag, 4) && rd (&nPoses, 4)
                                && (pver == 1 || pver == 2 || pver == 3)
                                && (ptag == kFineCacheTag || ptag == kFineCacheTagLF05 || ptag == kFineCacheTagLF04 || ptag == kFineCacheTagLegacy)
                                && nPoses > 0 && nPoses <= 32;
                    for (uint32_t m = 0; posesOk && m < nPoses; ++m)
                    {
                        CachedPoseSpectrum cp;
                        cp.truePose  = pver >= 2;
                        cp.legacyTag = (ptag == kFineCacheTagLegacy);
                        cp.preLF05   = (ptag == kFineCacheTagLegacy || ptag == kFineCacheTagLF04);
                        uint32_t pBins = 0;
                        if (! rd (&cp.kind, 4) || ! rd (&cp.xCm, 4) || ! rd (&cp.zCm, 4) || ! rd (&cp.yawDeg, 4)
                            || (pver >= 3 && ! rd (&cp.yCm, 4))
                            || ! rd (&cp.binHz, 8) || ! rd (&pBins, 4)
                            || ! std::isfinite (cp.xCm) || ! std::isfinite (cp.yCm)
                            || ! std::isfinite (cp.zCm) || ! std::isfinite (cp.yawDeg)
                            || ! std::isfinite (cp.binHz) || ! (cp.binHz > 0.0)
                            || ! isValidHalfSpectrumBins (pBins))
                        { posesOk = false; break; }
                        std::vector<float> pbuf ((size_t) pBins * 4);
                        if (! rd (pbuf.data(), pbuf.size() * 4))
                        { posesOk = false; break; }
                        bool pFinOk = true;
                        for (float v : pbuf) if (! believable (v)) { pFinOk = false; break; }
                        if (! pFinOk)
                        { posesOk = false; break; }
                        cp.hL.resize (pBins);
                        cp.hR.resize (pBins);
                        for (uint32_t k = 0; k < pBins; ++k)
                        {
                            cp.hL[k] = { pbuf[2 * k], pbuf[2 * k + 1] };
                            cp.hR[k] = { pbuf[2 * (pBins + k)], pbuf[2 * (pBins + k) + 1] };
                        }
                        out.cachedPoses.push_back (std::move (cp));
                    }
                    hasNextMagic = posesOk && rd (magic, 4);
                }
                if (hasNextMagic && std::memcmp (magic, "XTPG", 4) == 0)
                {
                    uint32_t gver = 0; float gAng = 0.0f, gDist = 0.0f;
                    bool pgOk = rd (&gver, 4) && rd (&gAng, 4) && rd (&gDist, 4)
                             && (gver == 1 || gver == 2) && std::isfinite (gAng) && std::isfinite (gDist)
                             && gAng >= 8.0f && gAng <= 55.0f && gDist >= 45.0f && gDist <= 500.0f;
                    if (pgOk)
                    {
                        out.poseHalfAngleDeg = (double) gAng;
                        out.poseDistCm       = (double) gDist;
                        out.hasPoseGeometry  = true;
                        if (gver >= 2)
                        {
                            float aAng = 0.0f, aDist = 0.0f; uint32_t hasAuto = 0;
                            pgOk = rd (&aAng, 4) && rd (&aDist, 4) && rd (&hasAuto, 4);
                            if (pgOk && hasAuto != 0 && std::isfinite (aAng) && std::isfinite (aDist)
                                && aAng >= 8.0f && aAng <= 55.0f && aDist >= 45.0f && aDist <= 500.0f)
                            {
                                out.autoHalfAngleDeg = (double) aAng;
                                out.autoDistCm       = (double) aDist;
                                out.hasAutoGeometry  = true;
                            }
                        }
                    }
                    hasNextMagic = pgOk && rd (magic, 4);
                }
                if (hasNextMagic && std::memcmp (magic, "XTCR", 4) == 0)
                {
                    uint32_t rver = 0, rBins = 0; double rBinHz = 0.0;
                    float mLo = 0.0f, mMi = 0.0f, mHi = 0.0f, pLo = 0.0f, pMi = 0.0f, pHi = 0.0f;
                    bool crOk = false;
                    if (rd (&rver, 4) && rd (&rBinHz, 8) && rd (&rBins, 4)
                        && rd (&mLo, 4) && rd (&mMi, 4) && rd (&mHi, 4)
                        && rd (&pLo, 4) && rd (&pMi, 4) && rd (&pHi, 4)
                        && rver == 1u && std::isfinite (rBinHz) && rBinHz > 0.0 && rBins > 0u && rBins <= 131073u)
                    {
                        for (float* db : { &mLo, &mMi, &mHi, &pLo, &pMi, &pHi })       // only shown, never used for the filters
                            if (! std::isfinite (*db)) *db = 0.0f;
                        std::vector<float> rbuf ((size_t) rBins * 4);
                        if (rd (rbuf.data(), rbuf.size() * 4))
                        {
                            crOk = true;
                            ClosedLoopResidual cr;
                            cr.binHz      = rBinHz;
                            cr.measLowDb  = mLo; cr.measMidDb = mMi; cr.measHighDb = mHi;
                            cr.postLowDb  = pLo; cr.postMidDb = pMi; cr.postHighDb = pHi;
                            cr.deltaL.resize (rBins);
                            cr.deltaR.resize (rBins);
                            bool finOk = true;
                            for (uint32_t k = 0; k < rBins; ++k)
                            {
                                const float rl = rbuf[2 * k], il = rbuf[2 * k + 1];
                                const float rr = rbuf[2 * (rBins + k)], ir = rbuf[2 * (rBins + k) + 1];
                                if (! believable (rl) || ! believable (il) || ! believable (rr) || ! believable (ir))
                                    finOk = false;
                                cr.deltaL[k] = { rl, il };
                                cr.deltaR[k] = { rr, ir };
                            }
                            if (finOk)
                            {
                                cr.valid = true;
                                out.closedLoop = std::move (cr);
                            }
                        }
                    }
                    hasNextMagic = crOk && rd (magic, 4);
                }
                if (hasNextMagic && std::memcmp (magic, "XTCE", 4) == 0)
                {
                    uint32_t ever = 0, eBins = 0, nMaps = 0;
                    bool ceOk = false;
                    if (rd (&ever, 4) && rd (&eBins, 4) && rd (&nMaps, 4)
                        && (ever == 1u || ever == 2u) && eBins == (uint32_t) kRoomEqBins && nMaps > 0u && nMaps <= 32u)
                    {
                        ceOk = true;
                        out.roomEqVersion = ever;
                        for (uint32_t m = 0; m < nMaps; ++m)
                        {
                            RoomEqPoseMap rm;
                            if (! rd (&rm.kind, 4) || ! rd (&rm.xCm, 4) || ! rd (&rm.yCm, 4) || ! rd (&rm.zCm, 4)
                                || ! rd (&rm.validLoHz, 4)
                                || ! rd (rm.midErrDb.data(),    (size_t) kRoomEqBins * 4u)
                                || ! rd (rm.stereoErrDb.data(), (size_t) kRoomEqBins * 4u))
                            { ceOk = false; break; }
                            bool finOk = std::isfinite (rm.xCm) && std::isfinite (rm.yCm)
                                      && std::isfinite (rm.zCm) && std::isfinite (rm.validLoHz);
                            for (int b = 0; b < kRoomEqBins && finOk; ++b)
                                if (! std::isfinite (rm.midErrDb[(size_t) b]) || ! std::isfinite (rm.stereoErrDb[(size_t) b]))
                                    finOk = false;
                            if (finOk)
                                out.roomEqPoses.push_back (std::move (rm));
                        }
                    }
                    hasNextMagic = ceOk && rd (magic, 4);
                }
                if (hasNextMagic && std::memcmp (magic, "XTCM", 4) == 0)
                {
                    uint32_t mver = 0, mflags = 0;
                    uint64_t hL = 0, hR = 0;
                    if (rd (&mver, 4) && rd (&mflags, 4) && rd (&hL, 8) && rd (&hR, 8) && mver == 1u)
                    {
                        out.micCalMask  = mflags & 3u;
                        out.micCalHashL = hL;
                        out.micCalHashR = hR;
                    }
                }
                // 40-3: Auto-upgrade legacy XTCE v1 biased maps before any RawFile round-trip writes XTCE v2!
                if (out.roomEqVersion == 1u && ! out.longFront.empty())
                    upgradeLegacyRoomEqPosesV1ToV2 (out.longFront, (double) out.fs, out.roomEqPoses, out.roomEqVersion);
            }
        }
    }
    return true;
}

inline bool writeXtch (const std::string& path, const RawFile& f)
{
    std::ofstream o (pathOf (path), std::ios::binary);
    if (! o) return false;
    auto u32 = [&] (uint32_t v) { o.write ((const char*) &v, 4); };
    auto f32 = [&] (float v) { o.write ((const char*) &v, 4); };
    o.write ("XTCH", 4); u32 (f.version); u32 (f.fs); u32 (f.taps); u32 ((uint32_t) f.subjects.size());
    std::vector<FrontResponses> front6;
    for (const auto& q : f.subjects)
    {
        u32 ((uint32_t) q.name.size()); o.write (q.name.data(), (std::streamsize) q.name.size());
        f32 (q.priority); u32 ((uint32_t) q.az.size());
        for (size_t i = 0; i < q.az.size(); ++i)
        {
            f32 (q.az[i]);
            o.write ((const char*) q.l[i].data(), (std::streamsize) f.taps * 4); o.write ((const char*) q.r[i].data(), (std::streamsize) f.taps * 4);
        }
        if (f.longTaps > 0 && isFrontSubject (q, f.version)) front6.push_back (frontFromRaw (q));
    }
    if (f.version == 2 && f.longTaps > 0 && ! front6.empty() && f.longFront.size() == front6.size())
    {
        appendLongAndCache (o, f.longTaps, front6, f.longFront, (double) f.fs, &f.cachedPoses);
        if (f.hasPoseGeometry || f.hasAutoGeometry || ! f.cachedPoses.empty())
        {
            const uint32_t pgVer = 2u;
            const float pgAng   = (float) std::clamp (std::abs (f.poseHalfAngleDeg), 8.0, 55.0);
            const float pgDist  = (float) std::clamp (f.poseDistCm, 45.0, 500.0);
            const float aAng    = (float) std::clamp (std::abs (f.autoHalfAngleDeg), 8.0, 55.0);
            const float aDist   = (float) std::clamp (f.autoDistCm, 45.0, 500.0);
            const uint32_t aFlg = f.hasAutoGeometry ? 1u : 0u;
            o.write ("XTPG", 4);
            u32 (pgVer);
            f32 (pgAng);
            f32 (pgDist);
            f32 (aAng);
            f32 (aDist);
            u32 (aFlg);
        }
        if (f.closedLoop.valid && ! f.closedLoop.deltaL.empty()
            && f.closedLoop.deltaL.size() == f.closedLoop.deltaR.size()
            && f.closedLoop.deltaL.size() <= 131073u && f.closedLoop.binHz > 0.0)
        {
            const uint32_t rBins = (uint32_t) f.closedLoop.deltaL.size();
            const double   rHz   = f.closedLoop.binHz;
            o.write ("XTCR", 4);
            u32 (1u);
            o.write ((const char*) &rHz, 8);
            u32 (rBins);
            f32 (f.closedLoop.measLowDb);
            f32 (f.closedLoop.measMidDb);
            f32 (f.closedLoop.measHighDb);
            f32 (f.closedLoop.postLowDb);
            f32 (f.closedLoop.postMidDb);
            f32 (f.closedLoop.postHighDb);
            for (const auto* src : { &f.closedLoop.deltaL, &f.closedLoop.deltaR })
                for (const auto& c : *src)
                {
                    f32 ((float) c.real());
                    f32 ((float) c.imag());
                }
        }
        if (! f.roomEqPoses.empty())
            appendRoomEqTrailer (o, f.roomEqPoses);
        appendMicCalTrailer (o, f.micCalMask, f.micCalHashL, f.micCalHashR);
    }
    o.close();
    return (bool) o;
}

inline bool stripClosedLoopTrailer (const std::string& path,
                                    bool (*moveFn) (const std::string&, const std::string&) = nullptr)
{
    RawFile rf;
    if (! readXtch (path, rf) || ! rf.closedLoop.valid)
        return false;
    rf.closedLoop = {};
    const std::string tmp = path + ".strip.new";
    if (! writeXtch (tmp, rf))
    {
        std::error_code ec;
        std::filesystem::remove (pathOf (tmp), ec);
        return false;
    }
    bool ok = false;
    if (moveFn != nullptr)
        ok = moveFn (tmp, path);
    else
    {
        std::error_code ec;
        const auto pTmp = pathOf (tmp), pDst = pathOf (path);
        std::filesystem::rename (pTmp, pDst, ec);
        if (ec)
        {
            std::error_code ecRm;
            std::filesystem::remove (pDst, ecRm);
            ec.clear();
            std::filesystem::rename (pTmp, pDst, ec);
        }
        ok = ! ec;
    }
    if (! ok)
    {
        std::error_code ec;
        std::filesystem::remove (pathOf (tmp), ec);
    }
    return ok;
}

// ---------------------------------------------------------------------------------------------
// Taking a new measurement into use

// The front's arrival-time difference between the ears (us) of the file's own measurement, by the ruler that
// Analysis::frontMeanItdUs comes from. 0 = none in it
inline double frontMeanItdUs (const RawFile& f)
{
    double sum = 0.0;
    int n = 0;
    for (const auto& q : f.subjects)
        if (isFrontSubject (q, f.version) && q.name.rfind (kEarlierPrefix, 0) != 0)
        {
            const auto h = frontFromRaw (q).h;
            sum += itdUs (h[0], h[1], (double) f.fs) + itdUs (h[3], h[2], (double) f.fs);
            n += 2;
        }
    return n > 0 ? std::clamp (sum / (double) n, 100.0, 460.0) : 0.0;
}

// The lag of the direct sound at the front (directLagsUs, 0.8-2.5 kHz) of the file's own measurement. 0 = none in it
inline double frontLagUs (const RawFile& f)
{
    double sum = 0.0;
    int n = 0;
    for (const auto& q : f.subjects)
        if (isFrontSubject (q, f.version) && q.name.rfind (kEarlierPrefix, 0) != 0)
        {
            const auto h = frontFromRaw (q).h;
            if (const double us = directLagsUs (h[0], h[1], h[2], h[3], (double) f.fs)[1]; us > 1.0)
                { sum += us; ++n; }
        }
    return n > 0 ? sum / (double) n : 0.0;
}

// The front responses (150 ms) of the file's own measurement, without those of earlier sittings in it
inline std::vector<FrontResponses> ownLongFronts (const RawFile& f)
{
    std::vector<FrontResponses> v;
    size_t i = 0;
    for (const auto& q : f.subjects)
        if (isFrontSubject (q, f.version))
        {
            if (i < f.longFront.size() && q.name.rfind (kEarlierPrefix, 0) != 0) v.push_back (f.longFront[i]);
            ++i;
        }
    return v;
}

// Are the loudspeakers (and the room) still arranged the same? Compared are the front responses up to 40 ms at 250-800 Hz,
// each loudspeaker on a lag of its own that both ears share, mean over all pairs of front positions. The user's ten
// recordings of 2026-12-19 to 24 reach 0.85 or more with each other and at most 0.79 with the four made before the
// loudspeakers were moved. (The rule until then took 6 ms, 300 Hz-3 kHz and one lag of +-65 us for all four paths. Time zero
// is the highest peak of the direct sound, which can be the neighbouring one, 0.25 ms away, the next time: two sittings of the
// same evening then came out at 0.55, less than some pairs from before and after the move.)
constexpr double kSameSetupSimilarity = 0.82;
// 32-180 Hz bass-state change threshold (dB RMS, 1/6-oct smoothed, 200-600 Hz DC-aligned):
// Same Dirac ART / Dirac OFF state across 4 real days measures 0.66-1.23 dB; toggling Dirac ON<->OFF or changing
// subwoofer/room-EQ curves measures 2.89-6.14 dB even when 250-800 Hz speaker similarity stays >= 0.85!
constexpr double kBassStateChangeDb = 2.2;

struct SetupMatch
{
    double similarity       = 0.0;     // 0..1 (250-800 Hz speaker-room placement match)
    double speakerLagUs     = 0.0;     // how much later in a than in b the right loudspeaker arrives, against the left one
    double bassDiffDb       = 0.0;     // 32-180 Hz 1/6-oct RMS bass-state difference (dB; 0 when IRs < 50 ms)
    double tempAlpha        = 1.0;     // v1.14.0 speed-of-sound time-scale factor aligning b -> a (1.0 = none; >1 = b stretched to match a)
    bool   bassStateChanged = false;   // true when bassDiffDb >= kBassStateChangeDb (Dirac/subwoofer toggle detected)
};

// v1.14.0 Speed-of-Sound Thermal Drift Helpers:
//   When room temperature shifts by dT (c ~ sqrt(T_K), ~+0.173%/degC), reflection & interaural arrival times scale around
//   the speaker's ipsilateral direct-sound peak by alpha = c_old / c_new: dst[i] = src[pk + (i - pk) / alpha], and in the
//   frequency domain room-inverse spectra scale as H_new(f) = H_old(alpha * f).
inline void warpIrTimeScale (std::vector<float>& h, double alpha, double fs, double anchorPk = -1.0)
{
    if (h.size() < 16 || ! std::isfinite (alpha) || std::abs (alpha - 1.0) < 1.0e-5)
        return;
    const double invAlpha = 1.0 / std::clamp (alpha, 0.980, 1.020);
    double pk = anchorPk;
    if (pk < 0.0 || pk >= (double) h.size())
    {
        const size_t pkSearch = std::min (h.size(), (size_t) std::max<long> (64L, std::lround (0.015 * fs)));
        size_t bestPk = 0;
        float mx = 0.0f;
        for (size_t i = 0; i < pkSearch; ++i)
            if (std::abs (h[i]) > mx) { mx = std::abs (h[i]); bestPk = i; }
        pk = (double) bestPk;
    }
    std::vector<float> dst (h.size(), 0.0f);
    const int n = (int) h.size();
    for (int i = 0; i < n; ++i)
    {
        const double t = pk + ((double) i - pk) * invAlpha;
        const int i0 = (int) std::floor (t);
        const double f = t - (double) i0;
        if (i0 >= 1 && i0 + 2 < n)
        {
            const double y0 = (double) h[(size_t) (i0 - 1)], y1 = (double) h[(size_t) i0];
            const double y2 = (double) h[(size_t) (i0 + 1)], y3 = (double) h[(size_t) (i0 + 2)];
            const double c0 = y1;
            const double c1 = 0.5 * (y2 - y0);
            const double c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
            const double c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
            dst[(size_t) i] = (float) (((c3 * f + c2) * f + c1) * f + c0);
        }
        else if (i0 >= 0 && i0 + 1 < n)
        {
            dst[(size_t) i] = (float) ((1.0 - f) * (double) h[(size_t) i0] + f * (double) h[(size_t) (i0 + 1)]);
        }
    }
    h.swap (dst);
}

// Anchors L-speaker pair (q=0,1) to L-ipsi peak pk0 and R-speaker pair (q=2,3) to R-ipsi peak pk3 so physical ITD scales by alpha
inline void warpFrontResponsesTimeScale (FrontResponses& fr, double alpha, double fs)
{
    if (! std::isfinite (alpha) || std::abs (alpha - 1.0) < 1.0e-5)
        return;
    const size_t pkSearch = (size_t) std::max<long> (64L, std::lround (0.015 * fs));
    auto findPk = [pkSearch] (const std::vector<float>& h) -> double
    {
        size_t pk = 0; float mx = 0.0f;
        const size_t lim = std::min (h.size(), pkSearch);
        for (size_t i = 0; i < lim; ++i)
            if (std::abs (h[i]) > mx) { mx = std::abs (h[i]); pk = i; }
        return (double) pk;
    };
    const double pk0 = findPk (fr.h[0]);
    const double pk3 = findPk (fr.h[3]);
    warpIrTimeScale (fr.h[0], alpha, fs, pk0);
    warpIrTimeScale (fr.h[1], alpha, fs, pk0);
    warpIrTimeScale (fr.h[2], alpha, fs, pk3);
    warpIrTimeScale (fr.h[3], alpha, fs, pk3);
}

inline void warpSpectrumFreqScale (CachedPoseSpectrum& cp, double alpha)
{
    if (cp.hL.size() != cp.hR.size() || cp.hL.size() < 4 || cp.binHz <= 0.0
        || ! std::isfinite (alpha) || std::abs (alpha - 1.0) < 1.0e-5)
        return;
    const double a = std::clamp (alpha, 0.980, 1.020);
    const size_t n = cp.hL.size();
    const size_t N = (n - 1) * 2;
    const bool useZeroPad4x = (N >= 64) && ((N & (N - 1)) == 0) && (N <= 65536);
    if (useZeroPad4x)
    {
        // 4x zero-padded two-sided FFT bandlimited interpolation (eliminates 1.5..15 dB Cartesian linear scalloping!)
        const size_t M = N * 4;
        auto warpChan = [&] (std::vector<cd>& h)
        {
            std::vector<cd> X (N, 0.0);
            X[0]     = cd (h[0].real(), 0.0);
            X[N / 2] = cd (h[N / 2].real(), 0.0);
            for (size_t k = 1; k < N / 2; ++k)
            {
                X[k]     = h[k];
                X[N - k] = std::conj (h[k]);
            }
            fft (X, true);
            std::vector<cd> P (M, 0.0);
            for (size_t t = 0; t < N / 2; ++t)
                P[t] = cd (X[t].real(), 0.0);
            P[N / 2]     = cd (0.5 * X[N / 2].real(), 0.0);
            P[M - N / 2] = cd (0.5 * X[N / 2].real(), 0.0);
            for (size_t t = 1; t < N / 2; ++t)
                P[M - t] = cd (X[N - t].real(), 0.0);
            fft (P, false);
            std::vector<cd> out (n);
            out[0] = h[0];
            for (size_t k = 1; k < n; ++k)
            {
                const double mPos = (double) k * a * 4.0;
                if (mPos >= (double) (M / 2))
                    out[k] = P[M / 2];
                else
                {
                    const size_t i0 = (size_t) mPos;
                    const double fr = mPos - (double) i0;
                    if (i0 >= 1 && i0 + 2 <= M / 2)
                    {
                        const cd y0 = P[i0 - 1], y1 = P[i0], y2 = P[i0 + 1], y3 = P[i0 + 2];
                        const cd c0 = y1;
                        const cd c1 = 0.5 * (y2 - y0);
                        const cd c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
                        const cd c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
                        out[k] = ((c3 * fr + c2) * fr + c1) * fr + c0;
                    }
                    else
                    {
                        out[k] = (1.0 - fr) * P[i0] + fr * P[i0 + 1];
                    }
                }
            }
            h.swap (out);
        };
        warpChan (cp.hL);
        warpChan (cp.hR);
        return;
    }
    std::vector<cd> nL (n), nR (n);
    nL[0] = cp.hL[0];
    nR[0] = cp.hR[0];
    for (size_t k = 1; k < n; ++k)
    {
        const double pos = (double) k * a;
        if (pos >= (double) (n - 1))
        {
            nL[k] = cp.hL[n - 1];
            nR[k] = cp.hR[n - 1];
        }
        else
        {
            const size_t i0 = (size_t) pos;
            const double fr = pos - (double) i0;
            nL[k] = (1.0 - fr) * cp.hL[i0] + fr * cp.hL[i0 + 1];
            nR[k] = (1.0 - fr) * cp.hR[i0] + fr * cp.hR[i0 + 1];
        }
    }
    cp.hL.swap (nL);
    cp.hR.swap (nR);
}

inline SetupMatch matchSetups (const std::vector<FrontResponses>& a, const std::vector<FrontResponses>& b, double fs)
{
    const size_t end = (size_t) std::lround ((kPreMs + 40.0) * 1.0e-3 * fs), fade = (size_t) std::lround (4.0e-3 * fs);
    size_t N = 1; while (N < 2 * end) N <<= 1;
    std::vector<double> weight (N / 2, 0.0);
    for (size_t k = 1; k < N / 2; ++k)
    {
        const double f = double (k) * fs / double (N);
        weight[k] = std::clamp (std::min (std::log (f / 212.5) / std::log (250.0 / 212.5), std::log (920.0 / f) / std::log (920.0 / 800.0)), 0.0, 1.0);
    }
    auto spectra = [&] (const std::vector<FrontResponses>& v)
    {
        std::vector<std::array<std::vector<cd>, 4>> o (v.size());
        for (size_t j = 0; j < v.size(); ++j)
            for (size_t q = 0; q < 4; ++q)
            {
                const auto& h = v[j].h[q];
                std::vector<double> x (end, 0.0);
                for (size_t i = 0; i < end && i < h.size(); ++i) x[i] = h[i] * std::min (1.0, double (end - i) / double (fade));
                o[j][q] = spectrum (x, N);
            }
        return o;
    };
    const auto A = spectra (a), B = spectra (b);
    SetupMatch m;
    if (A.empty() || B.empty()) return m;
    const long reach = std::lround (0.8e-3 * fs);
    auto evalPairSet = [&] (const std::vector<std::array<std::vector<cd>, 4>>& Bx, double& outSim, double& outLagUs)
    {
        outSim = 0.0;
        outLagUs = 0.0;
        for (const auto& x : A)
            for (const auto& y : Bx)
            {
                double ex = 0.0, ey = 0.0, sum = 0.0, lag[2] {};
                for (size_t speaker = 0; speaker < 2; ++speaker)
                {
                    std::vector<cd> cross (N, 0.0);
                    for (size_t q = 2 * speaker; q < 2 * speaker + 2; ++q)
                        for (size_t k = 1; k < N / 2; ++k)
                        {
                            cross[k] += weight[k] * x[q][k] * std::conj (y[q][k]);
                            ex += weight[k] * std::norm (x[q][k]);
                            ey += weight[k] * std::norm (y[q][k]);
                        }
                    fft (cross, true);
                    auto at = [&] (long l) { return cross[(size_t) ((l + (long) N) % (long) N)].real(); };
                    long best = 0;
                    for (long l = -reach; l <= reach; ++l) if (at (l) > at (best)) best = l;
                    const double y0 = at (best - 1), y1 = at (best), y2 = at (best + 1), den = y0 - 2.0 * y1 + y2;
                    lag[speaker] = double (best) + (std::abs (den) > 1e-30 ? std::clamp (0.5 * (y0 - y2) / den, -0.5, 0.5) : 0.0);
                    sum += y1 * double (N);
                }
                outSim   += std::max (0.0, sum) / std::sqrt (std::max (ex * ey, 1e-60));
                outLagUs += (lag[1] - lag[0]) / fs * 1.0e6;
            }
        outSim   /= double (A.size() * Bx.size());
        outLagUs /= double (A.size() * Bx.size());
    };
    evalPairSet (B, m.similarity, m.speakerLagUs);

    // v1.14.0 Speed-of-sound (alpha) thermal drift search (+-8.5 degC -> alpha in [0.985, 1.015]):
    // Anchors each speaker pair (q=0,1 -> pk0; q=2,3 -> pk3) so physical ITD scales with alpha, uses finer 0.0004
    // refinement with zero dead-zone around 1.0, and strictly gates acceptance on canonical 250-800 Hz similarity gain!
    const size_t minLongSmpCheck = (size_t) std::lround (0.040 * fs);
    if (m.similarity >= 0.68 && m.similarity < 0.992
        && ! a.empty() && ! b.empty() && a[0].h[0].size() >= minLongSmpCheck && b[0].h[0].size() >= minLongSmpCheck)
    {
        // Pre-rotate B spectra around each speaker's ipsilateral direct peak (pk0 for q=0,1; pk3 for q=2,3)
        std::vector<std::array<double, 4>> bPk (b.size());
        std::vector<std::array<std::vector<cd>, 4>> B0 (b.size());
        const size_t pkSearch = (size_t) std::max<long> (64L, std::lround (0.015 * fs));
        for (size_t j = 0; j < b.size(); ++j)
        {
            auto findPk = [pkSearch] (const std::vector<float>& h) -> double
            {
                size_t pk = 0; float mx = 0.0f;
                for (size_t i = 0; i < std::min (h.size(), pkSearch); ++i)
                    if (std::abs (h[i]) > mx) { mx = std::abs (h[i]); pk = i; }
                return (double) pk;
            };
            const double pkL = findPk (b[j].h[0]);
            const double pkR = findPk (b[j].h[3]);
            for (size_t q = 0; q < 4; ++q)
            {
                bPk[j][q] = (q < 2) ? pkL : pkR;
                B0[j][q].resize (N / 2 + 1);
                for (size_t k = 0; k <= N / 2; ++k)
                    B0[j][q][k] = B[j][q][k] * std::polar (1.0, +2.0 * kPi * (double) k * bPk[j][q] / (double) N);
            }
        }
        auto evalAlpha = [&] (double alpha, double& outSim, double& outLagUs)
        {
            std::vector<std::array<std::vector<cd>, 4>> Bw (b.size());
            for (size_t j = 0; j < b.size(); ++j)
                for (size_t q = 0; q < 4; ++q)
                {
                    Bw[j][q].assign (N / 2 + 1, cd (0.0));
                    for (size_t k = 1; k < N / 2; ++k)
                    {
                        if (weight[k] <= 0.0) continue;
                        const double pos = (double) k * alpha;
                        const size_t k0 = std::min<size_t> ((size_t) pos, N / 2 - 1);
                        const double fr = std::clamp (pos - (double) k0, 0.0, 1.0);
                        const cd v0 = (1.0 - fr) * B0[j][q][k0] + fr * B0[j][q][k0 + 1];
                        Bw[j][q][k] = v0 * std::polar (1.0, -2.0 * kPi * (double) k * bPk[j][q] / (double) N);
                    }
                }
            evalPairSet (Bw, outSim, outLagUs);
        };
        double bestA = 1.0, bestSim = m.similarity, bestLag = m.speakerLagUs;
        // Coarse scan in 0.0018 steps (~1.0 degC), then fine 0.0004 steps (~0.23 degC) around winner (no dead-zone around 1.0)
        for (int step = -8; step <= 8; ++step)
        {
            if (step == 0) continue;
            const double candA = std::clamp (1.0 + 0.0018 * (double) step, 0.985, 1.015);
            double s = 0.0, l = 0.0;
            evalAlpha (candA, s, l);
            if (s > bestSim) { bestSim = s; bestA = candA; bestLag = l; }
        }
        {
            const double centerA = bestA;
            for (int fstep = -4; fstep <= 4; ++fstep)
            {
                if (fstep == 0) continue;
                const double candA = std::clamp (centerA + 0.0004 * (double) fstep, 0.985, 1.015);
                double s = 0.0, l = 0.0;
                evalAlpha (candA, s, l);
                if (s > bestSim) { bestSim = s; bestA = candA; bestLag = l; }
            }
        }
        // Strict gate: accept thermal warp ONLY when |alpha - 1| >= 0.0015 (~0.8 degC) AND similarity improves by >= +0.0020
        if (std::abs (bestA - 1.0) >= 0.0015 && bestSim >= m.similarity + 0.0020)
        {
            m.tempAlpha    = bestA;
            m.similarity   = bestSim;
            m.speakerLagUs = bestLag;
        }
    }

    // Low-frequency bass/Dirac state continuity check (32-180 Hz, requires >= 50 ms long IRs; applies tempAlpha so room-mode
    // thermal frequency shifts never falsely trip bassStateChanged!)
    const size_t minLongSmp = (size_t) std::lround (0.050 * fs);
    if (a[0].h[0].size() >= minLongSmp && b[0].h[0].size() >= minLongSmp)
    {
        int scale = 1;
        while (fs > 48000.0 * scale * 1.5) scale *= 2;
        const int Nb = 16384 * scale;
        const int Hb = Nb / 2 + 1;
        const double binHz = fs / (double) Nb;
        const int endB = (int) std::lround (142.0e-3 * fs);
        const int tapB = (int) std::lround (12.0e-3 * fs);

        auto avgBassMidDb = [&] (const std::vector<FrontResponses>& v)
        {
            std::vector<double> pwr ((size_t) Hb, 0.0);
            for (const auto& fr : v)
            {
                std::array<std::vector<cd>, 4> S;
                for (int q = 0; q < 4; ++q)
                {
                    const auto& h = fr.h[(size_t) q];
                    const int len = std::min ((int) h.size(), endB);
                    const int tap = std::min (tapB, std::max (4, len / 4));
                    std::vector<cd> X ((size_t) Nb, 0.0);
                    for (int i = 0; i < len && i < Nb; ++i)
                    {
                        const double w = (i >= len - tap) ? (0.5 + 0.5 * std::cos (kPi * (double) (i - (len - tap)) / (double) tap)) : 1.0;
                        X[(size_t) i] = (double) h[(size_t) i] * w;
                    }
                    fft (X, false);
                    X.resize ((size_t) Hb);
                    S[(size_t) q] = std::move (X);
                }
                for (int k = 0; k < Hb; ++k)
                    pwr[(size_t) k] += 0.5 * (std::norm (S[0][(size_t) k] + S[2][(size_t) k])
                                            + std::norm (S[1][(size_t) k] + S[3][(size_t) k]));
            }
            const double invV = 1.0 / (double) std::max<size_t> (1, v.size());
            std::vector<double> db ((size_t) Hb, 0.0);
            for (int k = 0; k < Hb; ++k)
                db[(size_t) k] = 10.0 * std::log10 (pwr[(size_t) k] * invV + 1e-30);
            octaveMean (db, 1.0 / 6.0);
            return db;
        };

        const auto dA = avgBassMidDb (a);
        std::vector<FrontResponses> bBass;
        const std::vector<FrontResponses>* bBassPtr = &b;
        if (std::abs (m.tempAlpha - 1.0) >= 0.0015)
        {
            bBass = b;
            for (auto& fr : bBass)
                warpFrontResponsesTimeScale (fr, m.tempAlpha, fs);
            bBassPtr = &bBass;
        }
        const auto dB = avgBassMidDb (*bBassPtr);
        double off = 0.0, wOff = 0.0;
        for (int k = 1; k < Hb; ++k)
        {
            const double f = (double) k * binHz;
            if (f >= 200.0 && f <= 600.0) { off += (dA[(size_t) k] - dB[(size_t) k]) / (double) k; wOff += 1.0 / (double) k; }
        }
        if (wOff > 0.0) off /= wOff;
        double acc = 0.0, wSum = 0.0;
        for (int k = 1; k < Hb; ++k)
        {
            const double f = (double) k * binHz;
            if (f < 32.0 || f > 180.0) continue;
            const double diff = (dA[(size_t) k] - dB[(size_t) k]) - off;
            acc  += (diff * diff) / (double) k;
            wSum += 1.0 / (double) k;
        }
        if (wSum > 0.0)
        {
            m.bassDiffDb       = std::sqrt (acc / wSum);
            m.bassStateChanged = (m.bassDiffDb >= kBassStateChangeDb);
        }
    }
    return m;
}

// Takes a filter pair to where the right loudspeaker arrives later by `us`, against the left one, than where it was fitted
// (a head a little further left). The centre passes as before. A sound from the left alone comes from the right loudspeaker with
// (1 - hR) / (1 + hL) of the left one's, one from the right alone from the left with (1 - hL) / (1 + hR) of the right one's:
// those two turn by the delay, and hL and hR follow. The side envelope holds as before.
inline void shiftSpeakerLag (CachedPoseSpectrum& cp, double us)
{
    if (cp.hL.size() != cp.hR.size()) return;
    for (size_t k = 0; k < cp.hL.size(); ++k)
    {
        const double f = double (k) * cp.binHz;
        const double most  = std::pow (10.0, defaultFineEnvelopeDb (f) / 20.0);
        const double least = std::pow (10.0, -defaultFineFloorDb (f) / 20.0);
        const cd turn = std::polar (1.0, 2.0 * kPi * f * us * 1.0e-6), l = cp.hL[k], r = cp.hR[k];
        const cd over = std::conj (l + r) / (std::norm (l + r) + 1.0e-3);      // 1 / (l + r), harmless where the two cancel
        auto inside = [&] (cd h, double was)
        {
            const double m = std::max (std::abs (h), 1.0e-9);
            return h * (std::clamp (m, std::min (least, was), std::max (most, was)) / m);
        };
        cp.hL[k] = inside (l + (1.0 - std::conj (turn)) * (1.0 - l * l) * over, std::abs (l));
        cp.hR[k] = inside (r + (1.0 - turn) * (1.0 - r * r) * over, std::abs (r));
    }
}

// Lets the filter for a moved head, from an earlier measurement, give way to the new front filter where that knows better.
// What has changed at the front since then, |new - old|^2, is about what the earlier filter is wrong by now; what the move of
// the head changes, |pose - old|^2, is about what the front filter is wrong by there. Two guesses with errors of their own are
// averaged best with each one's share given by the other one's error (over an octave): minutes later the earlier filter stays
// nearly as it is, days later it gets about half, in the bass after a change of the subwoofers next to nothing.
inline void mixWithNewFront (CachedPoseSpectrum& pose, const CachedPoseSpectrum& oldFront, const CachedPoseSpectrum& newFront)
{
    const size_t n = pose.hL.size();
    for (const auto* f : { &oldFront, &newFront })
        if (f->hL.size() != n || f->hR.size() != n || f->binHz != pose.binHz) return;
    std::vector<double> since (n), move (n);
    for (size_t k = 0; k < n; ++k)
    {
        since[k] = std::norm (newFront.hL[k] - oldFront.hL[k]) + std::norm (newFront.hR[k] - oldFront.hR[k]);
        move[k]  = std::norm (pose.hL[k] - oldFront.hL[k]) + std::norm (pose.hR[k] - oldFront.hR[k]);
    }
    octaveMean (since, 1.0);
    octaveMean (move, 1.0);
    for (size_t k = 0; k < n; ++k)
    {
        const double share = since[k] / (since[k] + move[k] + 1.0e-9);
        pose.hL[k] += share * (newFront.hL[k] - pose.hL[k]);
        pose.hR[k] += share * (newFront.hR[k] - pose.hR[k]);
    }
}

struct Adopted
{
    bool ok          = false;
    bool keptPoses   = false;    // the filters for a moved head go on from the measurement before
    bool otherSetup  = false;    // they were left out: the loudspeakers are arranged differently now
    bool otherMic    = false;    // they were left out: the microphones are corrected differently now
    bool otherFormat = false;    // they were left out: recorded at another sampling rate, or by another version of the program
    bool bassChanged = false;    // bass/Dirac state changed (>= kBassStateChangeDb) -> stale off-center XTCE dropped
    SetupMatch match;            // against the measurement before; only looked at for the two above
    bool leftOut() const noexcept { return otherSetup || otherMic || otherFormat; }
};

// Writes to `out` what is to be used once `newest` was measured, `current` being the file in use until then (may be missing).
// That is the newest measurement and nothing else, with one exception: the quick front measurement brings no filters for a moved
// head. While the loudspeakers stay where they were, those of `current` go on, taken to the head's new place and to the new front.
// The plugin's own filters scored with the user's recordings, the head at the five other poses, 250-1000 Hz, mean of both ears:
//                                                    the same evening   another day (16 pairs)
//     the new front filter alone                          9.1 dB             9.4 dB      (nearly always so until 2026-12-24)
//     the earlier filters as they were                   14.6                8.5
//     the earlier filters going on as here               15.5               10.6
//     every pose measured again                          16.8               16.7
// Until then the front responses of up to five sittings were also pooled into one filter: 0.8 dB deeper on a day not yet
// measured, but 3.8 dB shallower on the evening of the measurement itself.
inline Adopted adoptMeasurement (const std::string& newest, const std::string& current, const std::string& out)
{
    Adopted res;
    RawFile a, b;
    if (! readXtch (newest, a)) return res;
    const bool frontOnly = a.longTaps > 0 && a.cachedPoses.empty()
                        && std::all_of (a.subjects.begin(), a.subjects.end(), [&] (const auto& q) { return isFrontSubject (q, a.version); });
    const bool movedBefore = frontOnly && ! current.empty() && readXtch (current, b) && ! b.cachedPoses.empty();
    res.otherFormat = movedBefore;                           // until they are found to fit together, below
    if (movedBefore && a.version == 2 && b.version == 2 && a.fs == b.fs && a.longTaps == b.longTaps)
    {
        // Lossless zero-pad promotion for legacy 512-tap continuous-scan files adopted alongside 1024-tap quick-front files
        const uint32_t maxTaps = std::max (a.taps, b.taps);
        if (a.taps != b.taps && maxTaps <= 4096)
        {
            auto padTo = [maxTaps] (RawFile& rf)
            {
                if (rf.taps >= maxTaps) return;
                for (auto& q : rf.subjects)
                {
                    for (auto& v : q.l) v.resize (maxTaps, 0.0f);
                    for (auto& v : q.r) v.resize (maxTaps, 0.0f);
                }
                rf.taps = maxTaps;
            };
            padTo (a);
            padTo (b);
        }
        if (a.taps == b.taps)
        {
            res.otherFormat = false;
            res.match = matchSetups (ownLongFronts (a), ownLongFronts (b), (double) a.fs);
            // 40-2: Only adopt off-center poses when microphone calibration provenance matches exactly!
            const bool sameMicCal = (a.micCalMask == b.micCalMask
                                  && a.micCalHashL == b.micCalHashL
                                  && a.micCalHashR == b.micCalHashR);
            res.keptPoses   = sameMicCal && (res.match.similarity >= kSameSetupSimilarity);
            res.otherSetup  = ! (res.match.similarity >= kSameSetupSimilarity);
            res.otherMic    = ! sameMicCal;
            res.bassChanged = res.match.bassStateChanged;
        }
    }
    if (res.keptPoses)
    {
        const double us    = res.match.speakerLagUs;
        const double alpha = res.match.tempAlpha;
        auto liftBass = [] (CachedPoseSpectrum& s)
        {
            for (size_t k = 0; k < s.hL.size() && k < s.hR.size(); ++k)
            {
                const cd ph = bassLeadPhasor ((double) k * s.binHz);
                s.hL[k] *= ph;
                s.hR[k] *= ph;
            }
            s.legacyTag = false;
        };
        // 41-4: Lift bass phase ONLY for genuine pre-LF04 ("LF03") Front caches (LF04/LF05 already carry 1x bassLeadPhasor!)
        auto front = [] (const RawFile& f) { CachedPoseSpectrum s; s.binHz = f.cachedBinHz; s.hL = f.cachedHL; s.hR = f.cachedHR; s.legacyTag = f.cachedPreLF04; return s; };
        auto oldFront = front (b);
        auto newFront = front (a);
        if (oldFront.legacyTag) liftBass (oldFront);
        if (newFront.legacyTag) liftBass (newFront);
        if (std::abs (alpha - 1.0) >= 0.0015)
            warpSpectrumFreqScale (oldFront, alpha);
        shiftSpeakerLag (oldFront, us);
        for (auto& cp : b.cachedPoses)
        {
            if (cp.legacyTag) liftBass (cp);
            if (std::abs (alpha - 1.0) >= 0.0015)
                warpSpectrumFreqScale (cp, alpha);
            shiftSpeakerLag (cp, us);
            if (cp.truePose) mixWithNewFront (cp, oldFront, newFront);      // older files' filters carry the delay of their place, a front filter does not
        }
        a.cachedPoses      = std::move (b.cachedPoses);
        a.poseHalfAngleDeg = b.poseHalfAngleDeg;
        a.poseDistCm       = b.poseDistCm;
        a.hasPoseGeometry  = b.hasPoseGeometry || ! a.cachedPoses.empty();
        a.autoHalfAngleDeg = b.autoHalfAngleDeg;
        a.autoDistCm       = b.autoDistCm;
        a.hasAutoGeometry  = b.hasAutoGeometry;
        // Carry over off-center 3D room-acoustics curves (XTCE) ONLY if bass/Dirac state did NOT change;
        // if Dirac/subwoofer changed, keep only the fresh Front XTCE from `a` so stale off-center bass EQ never leaks!
        if (! res.bassChanged && ! b.roomEqPoses.empty())
        {
            // Keep fresh Front (kind == 0) from `a` if present, then append off-center poses from `b`
            std::vector<RoomEqPoseMap> merged;
            for (const auto& rm : a.roomEqPoses)
                if (rm.kind == 0u) { merged.push_back (rm); break; }
            if (merged.empty())
            {
                const auto ownLf = ownLongFronts (a);
                RoomEqPoseMap frMap;
                if (! ownLf.empty() && extractRoomEqPoseMap (ownLf, (double) a.fs, 0u, 0.0f, 0.0f, 0.0f, 28.0f, frMap))
                    merged.push_back (std::move (frMap));
            }
            for (const auto& rm : b.roomEqPoses)
                if (rm.kind != 0u && merged.size() < 32u)
                    merged.push_back (rm);
            if (! merged.empty())
                a.roomEqPoses = std::move (merged);
        }
        for (auto& q : b.subjects)                       // the side tone of those filters is set by the responses there
            if (q.name.rfind ("MyEars-", 0) == 0 && ! isFrontSubject (q, b.version))
            {
                for (size_t i = 0; i < q.az.size(); ++i)
                {
                    if (std::abs (alpha - 1.0) >= 0.0015)
                    {
                        const auto& ipsi = (q.az[i] >= 0.0f) ? q.l[i] : q.r[i];
                        size_t pk = 0; float mx = 0.0f;
                        const size_t lim = std::min (ipsi.size(), (size_t) std::max<long> (64L, std::lround (0.015 * a.fs)));
                        for (size_t n = 0; n < lim; ++n)
                            if (std::abs (ipsi[n]) > mx) { mx = std::abs (ipsi[n]); pk = n; }
                        warpIrTimeScale (q.l[i], alpha, (double) a.fs, (double) pk);
                        warpIrTimeScale (q.r[i], alpha, (double) a.fs, (double) pk);
                    }
                    if (q.az[i] < 0.0f) { delayIR (q.l[i], us * 1.0e-6 * a.fs); delayIR (q.r[i], us * 1.0e-6 * a.fs); }
                }
                a.subjects.push_back (std::move (q));
            }
    }
    if (a.cachedTagLegacy && a.longTaps > 0)
    {
        a.cachedHL.clear();
        a.cachedHR.clear();
        for (auto& cp : a.cachedPoses)
            if (cp.legacyTag)
            {
                for (size_t k = 0; k < cp.hL.size() && k < cp.hR.size(); ++k)
                {
                    const cd ph = bassLeadPhasor ((double) k * cp.binHz);
                    cp.hL[k] *= ph;
                    cp.hR[k] *= ph;
                }
                cp.legacyTag = false;
            }
    }
    if (res.keptPoses || (a.longTaps > 0 && a.cachedHL.empty()))      // the second: its filter is from an older version
    {
        res.ok = writeXtch (out, a);
        return res;
    }
    std::error_code failed;
    std::filesystem::copy_file (pathOf (newest), pathOf (out), std::filesystem::copy_options::overwrite_existing, failed);
    res.ok = ! failed;
    return res;
}

// What one loudspeaker still leaves at the far ear with a front filter, against the near ear: energy of the whole measured
// response over 250-1000 Hz, every octave alike, mean of the two sides, dB
inline double leftAtFarEar (const CachedPoseSpectrum& filter, const std::vector<FrontResponses>& fronts, double fs)
{
    if (filter.binHz <= 0.0 || filter.hL.size() != filter.hR.size() || fronts.empty()) return 0.0;
    const size_t from = (size_t) std::ceil (250.0 / filter.binHz), to = std::min (filter.hL.size(), (size_t) std::ceil (1000.0 / filter.binHz));
    double sum = 0.0;
    for (const auto& front : fronts)
    {
        double e[2][2] {};                                    // [which loudspeaker the sound belongs to][ear]
        for (size_t k = from; k < to; ++k)
        {
            const double f = (double) k * filter.binHz;
            cd H[4] {};                                       // left loudspeaker to both ears, right one to both ears
            const cd step = std::polar (1.0, -2.0 * kPi * f / fs);
            for (size_t q = 0; q < 4; ++q)
                for (size_t i = front.h[q].size(); i-- > 0;) H[q] = H[q] * step + (double) front.h[q][i];
            for (int side = 0; side < 2; ++side)
            {
                const double s = side == 0 ? 0.5 : -0.5;
                const cd left = 0.5 + s * filter.hL[k], right = 0.5 - s * filter.hR[k];
                for (int ear = 0; ear < 2; ++ear) e[side][ear] += std::norm (left * H[ear] + right * H[2 + ear]) / f;
            }
        }
        for (int side = 0; side < 2; ++side) sum += 10.0 * std::log10 ((e[side][1 - side] + 1.0e-30) / (e[side][side] + 1.0e-30));
    }
    return sum / (2.0 * (double) fronts.size());
}

// The front filter in use until now and a new one, at the ears as they were just measured (calculated). Neither is scored on what
// it was made from: the new one comes from one of the two fronts and is scored on the other, both ways round (from both of them
// it gets a few tenths of a dB deeper than said here). The earlier one has the delay between the loudspeakers that the head
// tracking would give it in this place: its best.
inline void applyClosedLoopToCachedSpectrum (CachedPoseSpectrum& sp, const ClosedLoopResidual& cl)
{
    if (! cl.valid || sp.binHz <= 0.0 || cl.binHz <= 0.0 || sp.hL.size() != sp.hR.size()
        || cl.deltaL.empty() || cl.deltaL.size() != cl.deltaR.size())
        return;
    for (size_t k = 0; k < sp.hL.size(); ++k)
    {
        const double f   = (double) k * sp.binHz;
        const double pos = f / cl.binHz;
        const size_t i0  = std::min ((size_t) pos, cl.deltaL.size() - 1);
        const size_t i1  = std::min (i0 + 1, cl.deltaL.size() - 1);
        const double fr  = std::clamp (pos - (double) i0, 0.0, 1.0);
        const cd dL = cl.deltaL[i0] * (1.0 - fr) + cl.deltaL[i1] * fr;
        const cd dR = cl.deltaR[i0] * (1.0 - fr) + cl.deltaR[i1] * fr;
        const cd dm = 0.5 * (dL - dR), ds = 0.5 * (dL + dR);
        sp.hL[k] =  dm + ds * sp.hL[k];
        sp.hR[k] = -dm + ds * sp.hR[k];
    }
}

struct BeforeAfter { bool ok = false; double before = 0.0, now = 0.0; };
inline BeforeAfter compareFrontFilters (const std::string& newest, const std::string& current)
{
    BeforeAfter r;
    RawFile a, b;
    if (current.empty() || ! readXtch (newest, a) || ! readXtch (current, b) || a.fs != b.fs || b.cachedHL.empty()) return r;
    const double fs = (double) a.fs;
    const auto here = ownLongFronts (a), there = ownLongFronts (b);
    std::vector<FrontResponses> close;                        // the same fronts, 6 ms of them
    for (const auto& q : a.subjects)
        if (isFrontSubject (q, a.version) && q.name.rfind (kEarlierPrefix, 0) != 0) close.push_back (frontFromRaw (q));
    if (here.size() != 2 || close.size() != 2 || there.empty()) return r;
    auto fromOneToOther = [&] (size_t one)
    {
        const auto fit = precomputeDefaultFine ({ close[one] }, { here[one] }, fs);
        CachedPoseSpectrum is;
        is.binHz = fit.binHz; is.hL = fit.hL; is.hR = fit.hR;
        applyClosedLoopToCachedSpectrum (is, a.closedLoop);
        return fit.hL.empty() ? 1.0 : leftAtFarEar (is, { here[1 - one] }, fs);
    };
    auto back = std::async (std::launch::async, [&] { return fromOneToOther (1); });
    const double there1 = fromOneToOther (0), there0 = back.get();
    CachedPoseSpectrum was;
    was.binHz = b.cachedBinHz; was.hL = b.cachedHL; was.hR = b.cachedHR;
    applyClosedLoopToCachedSpectrum (was, b.closedLoop);
    const auto mm = matchSetups (here, there, fs);
    // Keep only head-tracking lateral lag alignment on `was` (the live old filter does NOT warp itself when room temp drifts!)
    shiftSpeakerLag (was, mm.speakerLagUs);
    r.now    = 0.5 * (there1 + there0);
    r.before = leftAtFarEar (was, here, fs);
    r.ok     = there1 < 0.0 && there0 < 0.0;
    return r;
}

inline std::string format (const char* f, ...)
{
    char buf[1024];
    va_list ap;
    va_start (ap, f);
    std::vsnprintf (buf, sizeof (buf), f, ap);
    va_end (ap);
    return buf;
}

// Compares a newly analyzed sitting against an existing XTCH file on disk (returns concise Korean seating comparison line).
inline std::string compareSeatingToExisting (const Analysis& a, const std::string& existingXtchPath, double halfAngleDeg = 25.9)
{
    RawFile prev;
    if (! a.commonTime || existingXtchPath.empty() || ! readXtch (existingXtchPath, prev) || (double) prev.fs != a.fs)
        return {};
    std::vector<FrontResponses> now;
    for (size_t k = 0; k < a.pos.size(); ++k)
        if (a.pos[k].ok && ownEarPerEarWeight (a.protocol == Protocol::quickFront2 && k == 1 ? 5 : (int) k + 1) > 0.0)
            now.push_back ({ a.pos[k].longIR });
    const auto before = ownLongFronts (prev);
    if (now.empty() || before.empty())
        return {};

    // moving to the right (+x) brings the right loudspeaker nearer: it arrives earlier
    const auto m = matchSetups (now, before, a.fs);
    const double safeAngle = std::clamp (std::abs (halfAngleDeg), 8.0, 55.0);
    const double cm = -(m.speakerLagUs * 1.0e-6 * kSpeedOfSound * 100.0) / (2.0 * std::sin (safeAngle * kPi / 180.0));
    return format ("지금 쓰는 측정과 견준 자리: 좌우 도달차 %+.0f us (가로 약 %+.1f cm, %s), 배치가 닮은 정도 %.0f%%\n",
                   m.speakerLagUs, cm, std::abs (cm) < 0.25 ? "같은 자리" : (cm > 0 ? "오른쪽" : "왼쪽"), m.similarity * 100.0);
}

// the per-position values, warnings and a verdict (Korean text, one item per line).
// good: false when re-measuring is advised.
inline std::string report (const Analysis& a, bool* good = nullptr, const std::string& existingXtchPath = {}, double halfAngleDeg = 25.9)
{
    const std::string modeName = a.protocol == Protocol::tracking7   ? std::to_string (a.pos.size()) + "자세 측정"
                               : a.protocol == Protocol::quickFront2 ? std::string ("빠른 정면 측정")
                                                                     : std::string ("기본 5자세 측정");
    std::string t = format ("%s: 자세 %zu개, 녹음 %.0f Hz\n", modeName.c_str(), a.pos.size(), a.fs);
    if (a.swapped) t += "왼쪽과 오른쪽 녹음이 바뀌어 있어서 바로잡았어요.\n";
    if (! a.note.empty()) t += a.note + "\n";
    static const char* kTrack7Names[] = {
        "정면", "왼쪽 보기", "오른쪽 보기", "앞으로", "정면", "왼쪽으로", "오른쪽으로", "책상", "기대기"
    };
    std::string without, drowned, still;                 // the names of the poses: the sound broke off, another one drowned it, it did and they are in
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        const auto& p = a.pos[k];
        const bool named = a.protocol == Protocol::tracking7 && k < std::size (kTrack7Names);
        if (! p.ok)
        {
            auto& list = p.drowned ? drowned : without;
            list += (list.empty() ? "" : ", ") + (named ? std::string (kTrack7Names[k]) : std::to_string (k + 1) + "번째");
            t += format ("  %zu. ", k + 1) + (named ? std::string (kTrack7Names[k]) + ": " : std::string()) + (p.drowned ? "다른 소리가 섞여서 뺐어요\n" : "소리가 끊겨서 뺐어요\n");
            continue;
        }
        if (p.overOthers < kDrownedDb)
            still += (still.empty() ? "" : ", ") + (named ? std::string (kTrack7Names[k]) : std::to_string (k + 1) + "번째");
        if (named)
        {
            t += format ("  %zu. %s: 가로 %+.1f cm, 앞뒤 %+.1f cm, 회전 %+.1f°, 귀 사이 시간차 %.0f / %.0f us, 신호 대 잡음 %.0f dB\n",
                         k + 1, kTrack7Names[k], p.estXCm, p.estZCm, p.estYawDeg, p.itdL, p.itdR, p.snr);
        }
        else
        {
            t += format ("  %zu. 귀 사이 시간차 %.0f / %.0f us, 음량차 %+.1f / %+.1f dB, 신호 대 잡음 %.0f dB\n",
                         k + 1, p.itdL, p.itdR, p.ildL, p.ildR, p.snr);
        }
    }
    int warnings = 0;
    if (! without.empty() || ! drowned.empty())
    {
        const int missing = (int) a.pos.size() - a.numOk();
        if (a.pos.empty() || missing > 2 || ! a.pos[0].ok || ! a.pos[std::min<size_t> (4, a.pos.size() - 1)].ok) ++warnings;
        if (! without.empty()) t += "주의: 소리가 끊긴 자세는 빼고 만들었어요(" + without + ").\n";
        if (! drowned.empty()) t += "주의: 다른 소리가 섞인 자세는 빼고 만들었어요(" + drowned + "). 다시 재려면 소리 나는 것을 먼저 꺼 주세요.\n";
    }
    if (! still.empty()) { ++warnings; t += "주의: 측정음에 다른 소리가 크게 섞였어요(" + still + "). 소리 나는 것을 끄고 다시 재 주세요.\n"; }
    auto isFrontPoseIndex = [&] (size_t k)
    {
        if (a.protocol == Protocol::quickFront2) return true;
        if (a.protocol == Protocol::tracking7)   return (k == 0 || k == 4);
        return (k == 0 || k == 3 || k == 4);
    };
    double peak = -200, snr = 200, itdMin = 1e9, itdMax = -1e9, frontSum = 0, turnMax = 0;
    int front = 0; size_t turnAt = 0;
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        const auto& p = a.pos[k];
        if (! p.ok) continue;
        peak = std::max (peak, p.peakDb); snr = std::min (snr, p.snr);
        const double mean = 0.5 * (p.itdL + p.itdR);
        itdMin = std::min (itdMin, mean); itdMax = std::max (itdMax, mean);
        if (isFrontPoseIndex (k)) { frontSum += p.itdL - p.itdR; ++front; }
        else if (a.protocol == Protocol::legacy5 && std::abs (p.itdL - p.itdR) > turnMax)
        { turnMax = std::abs (p.itdL - p.itdR); turnAt = k; }
    }
    const double asym = front > 0 ? std::abs (frontSum / front) : 0.0;
    if (a.commonTime && front > 0)
    {
        double lag = 0;
        for (size_t k = 0; k < a.pos.size(); ++k) if (isFrontPoseIndex (k) && a.pos[k].ok) lag += a.pos[k].spkLagUs;
        lag /= front;
        t += format ("정면에서 오른쪽 스피커의 소리가 %.0f us %s 닿음(거리로 약 %.1f cm), 녹음기 시계의 차이 %+.0f ppm\n",
                     std::abs (lag), lag >= 0 ? "늦게" : "먼저", std::abs (lag) * 1e-6 * kSpeedOfSound * 100.0, a.clockPpm);
    }
    const auto seatCmp = compareSeatingToExisting (a, existingXtchPath, halfAngleDeg);
    if (! seatCmp.empty())
        t += seatCmp;
    if (! a.reflections.empty())
    {
        t += "일찍 오는 반사음 (직접음에 견준 크기):\n";
        for (size_t r = 0; r < a.reflections.size(); ++r)
        {
            const auto& rf = a.reflections[r];
            const char* zone = rf.extraCm < 58.0 ? "책상이나 모니터"
                             : rf.extraCm < 120.0 ? "앞쪽 면·천장·바닥"
                                                  : "옆벽, 천장이나 바닥";
            t += format ("  %zu. %s 귀, +%.1f ms (+%.0f cm, %s), %.1f dB\n",
                         r + 1, rf.isContra ? "반대쪽" : "같은 쪽", rf.delayMs, rf.extraCm, zone, rf.relDb);
        }
    }
    t += format ("녹음 크기: 최대 %.1f dBFS\n", peak);
    if (peak > -0.1) { ++warnings;      // at the end of the scale. On 2026-12-25 -0.5 dBFS at the desk was called too loud here: nothing was distorted, and it was all measured again for nothing
                       t += format ("주의: 녹음이 너무 커요(최대 %.1f dBFS). 스피커 소리를 줄이고 다시 재 주세요.\n", peak); }
    if (snr < 30.0) { ++warnings; t += format ("주의: 주변 소리에 견줘 측정음이 작아요(%.0f dB). 스피커 소리를 키우거나 조용할 때 다시 재 주세요.\n", snr); }
    // 100 us: the head turned about 6 degrees (or sitting well off the middle)
    if (asym > 100.0)
    { ++warnings; t += format ("주의: 정면 자세가 한쪽으로 치우쳤어요(귀 사이 시간차 %.0f us). "
                               "두 스피커 가운데에 앉아 정면을 봤는지, 마이크를 양쪽에 같은 깊이로 끼웠는지 확인해 주세요.\n", asym); }
    // The prompts ask for 1 cm at the nose tip: about 5 degrees, a left/right difference near 100 us
    // (about 10 us per degree per side). Above 180 us it is a note, never a reason to measure again: the
    // turned positions 2 and 3 have a small weight in the symmetric fit and none in the per-ear one
    // (ownEarPositionWeight, ownEarPerEarWeight). On the 23:24 measurement of 2026-12-17 (position 2
    // turned 326 us, then a "re-measure" warning) leaving position 2 out moved the front-position
    // crosstalk by at most 0.5 dB (+-0.2 dB at 0.4-2.5 kHz).
    if (turnMax > 300.0)
        t += format ("참고: %zu번째 자세에서 고개를 안내보다 많이 돌렸어요(왼쪽과 오른쪽의 차이 %.0f us). 필터에 조금만 쓰여서 "
                     "다시 잴 필요는 없어요. 다음에는 코끝을 1 cm만 움직여 주세요.\n", turnAt + 1, turnMax);
    else if (turnMax > 180.0)
        t += format ("참고: %zu번째 자세에서 고개를 안내보다 조금 더 돌렸어요(왼쪽과 오른쪽의 차이 %.0f us). 그대로 써도 돼요.\n", turnAt + 1, turnMax);
    // 25 degrees: about 200 us (small head) to 350 us (very large head)
    if (itdMin < 100.0 || itdMax > 600.0)
    { ++warnings; t += format ("주의: 귀 사이 시간차가 보통 범위를 벗어났어요(%.0f~%.0f us). 마이크가 귀에 제대로 끼워졌는지 확인해 주세요.\n", itdMin, itdMax); }
    if (warnings == 0) t += "판정: 좋음. 이대로 쓰면 돼요.\n";
    else t += format ("판정: 주의 %d개. 측정값은 저장했지만, 위 내용을 고치고 다시 재는 게 좋아요.\n", warnings);
    if (good != nullptr) *good = warnings == 0;
    return t;
}

//------------------------------------------------------------------------------
// LF05/LF06 Rolling Multi-Day Room History Archive ("XTRH" v1/v2):
// Stores up to 4 recent same-setup front responses (6 ms + 150 ms) and (v2) off-center XTPM pose spectra
// in a profile-local sidecar file (`room-history.bin`) without touching the .xtch ABI. Used by the
// Frequency-Selective Hybrid Multi-Day Room-Invariant solver (> 350 Hz invariant core, < 220 Hz latest sitting).
struct RoomHistorySitting
{
    int64_t  epochMs          = 0;
    uint64_t fingerprint      = 0;
    double   poseHalfAngleDeg = 25.9;
    double   poseDistCm       = 200.0;
    uint32_t micCalMask       = 0;   // XTRH v3 (40-2): isolates calibrated vs uncalibrated sittings cleanly!
    uint64_t micCalHashL      = 0;
    uint64_t micCalHashR      = 0;
    bool     hasVisFp         = false;   // XTRH v4 (v1.17.0): 32-byte illumination-invariant visual room-state fingerprint
    std::array<uint8_t, 32> visFp {};
    std::vector<FrontResponses>     front;
    std::vector<FrontResponses>     longFront;
    std::vector<CachedPoseSpectrum> poses;   // XTRH v2+: same-setup off-center XTPM pose spectra
};

constexpr size_t kMaxRoomHistorySittings = 4;

inline uint64_t fingerprintFront (const std::vector<FrontResponses>& lf) noexcept
{
    uint64_t h = 1469598103934665603ull;
    for (const auto& fr : lf)
        for (size_t q = 0; q < 4; ++q)
            for (size_t i = 0; i < fr.h[q].size(); i += (i < 256 ? 1 : 7))
            {
                uint32_t bits = 0;
                std::memcpy (&bits, &fr.h[q][i], 4);
                h = (h ^ (uint64_t) bits) * 1099511628211ull;
            }
    return h;
}

inline bool loadRoomHistory (const std::string& path, double wantFs,
                             std::vector<RoomHistorySitting>& out)
{
    out.clear();
    std::ifstream in (pathOf (path), std::ios::binary);
    if (! in) return false;
    std::vector<char> b ((std::istreambuf_iterator<char> (in)), std::istreambuf_iterator<char>());
    if (b.size() < 24 || std::memcmp (b.data(), "XTRH", 4) != 0) return false;
    size_t p = 4;
    auto rd = [&] (void* d, size_t n) { if (p + n > b.size()) return false; std::memcpy (d, &b[p], n); p += n; return true; };
    uint32_t ver = 0, fs = 0, sTaps = 0, lTaps = 0, nSit = 0;
    if (! rd (&ver, 4) || ! rd (&fs, 4) || ! rd (&sTaps, 4) || ! rd (&lTaps, 4) || ! rd (&nSit, 4)) return false;
    if ((ver != 1 && ver != 2 && ver != 3 && ver != 4) || (wantFs > 0.0 && std::abs ((double) fs - wantFs) > 1.0)
        || sTaps == 0 || sTaps > 8192 || lTaps == 0 || lTaps > 65536 || nSit > 16)
        return false;
    for (uint32_t s = 0; s < nSit; ++s)
    {
        RoomHistorySitting sit;
        uint32_t nFront = 0;
        if (! rd (&sit.epochMs, 8) || ! rd (&sit.fingerprint, 8) || ! rd (&nFront, 4) || nFront == 0 || nFront > 4)
            return ! out.empty();
        sit.front.resize (nFront);
        sit.longFront.resize (nFront);
        for (uint32_t i = 0; i < nFront; ++i)
            for (size_t q = 0; q < 4; ++q)
            {
                sit.front[i].h[q].resize (sTaps);
                sit.longFront[i].h[q].resize (lTaps);
                if (! rd (sit.front[i].h[q].data(), (size_t) sTaps * 4)
                    || ! rd (sit.longFront[i].h[q].data(), (size_t) lTaps * 4))
                    return ! out.empty();
                for (float v : sit.front[i].h[q])
                    if (! believable (v)) return ! out.empty();
                for (float v : sit.longFront[i].h[q])
                    if (! believable (v)) return ! out.empty();
            }
        if (ver >= 2)
        {
            float pAng = 25.9f, pDist = 200.0f;
            uint32_t nPoses = 0;
            if (! rd (&pAng, 4) || ! rd (&pDist, 4) || ! rd (&nPoses, 4) || nPoses > 32)
                return ! out.empty();
            sit.poseHalfAngleDeg = std::isfinite (pAng) ? std::clamp ((double) pAng, 8.0, 55.0) : 25.9;
            sit.poseDistCm       = std::isfinite (pDist) ? std::clamp ((double) pDist, 45.0, 500.0) : 200.0;
            for (uint32_t m = 0; m < nPoses; ++m)
            {
                CachedPoseSpectrum cp;
                uint32_t flags = 0, pBins = 0;
                if (! rd (&cp.kind, 4) || ! rd (&cp.xCm, 4) || ! rd (&cp.yCm, 4) || ! rd (&cp.zCm, 4) || ! rd (&cp.yawDeg, 4)
                    || ! rd (&flags, 4) || ! rd (&cp.binHz, 8) || ! rd (&pBins, 4)
                    || ! std::isfinite (cp.xCm) || ! std::isfinite (cp.yCm)
                    || ! std::isfinite (cp.zCm) || ! std::isfinite (cp.yawDeg)
                    || ! std::isfinite (cp.binHz) || ! (cp.binHz > 0.0)
                    || ! isValidHalfSpectrumBins (pBins))
                    return ! out.empty();
                cp.truePose  = (flags & 1u) != 0u;
                cp.legacyTag = (flags & 2u) != 0u;
                cp.preLF05   = (flags & 4u) != 0u;
                std::vector<float> pbuf ((size_t) pBins * 4);
                if (! rd (pbuf.data(), pbuf.size() * 4))
                    return ! out.empty();
                for (float v : pbuf)
                    if (! believable (v))
                        return ! out.empty();
                cp.hL.resize (pBins);
                cp.hR.resize (pBins);
                for (uint32_t k = 0; k < pBins; ++k)
                {
                    cp.hL[k] = { pbuf[2 * k], pbuf[2 * k + 1] };
                    cp.hR[k] = { pbuf[2 * (pBins + k)], pbuf[2 * (pBins + k) + 1] };
                }
                sit.poses.push_back (std::move (cp));
            }
        }
        if (ver >= 3)
        {
            if (! rd (&sit.micCalMask, 4) || ! rd (&sit.micCalHashL, 8) || ! rd (&sit.micCalHashR, 8))
                return ! out.empty();
            sit.micCalMask &= 3u;
        }
        if (ver >= 4)
        {
            uint32_t visFlags = 0;
            if (! rd (&visFlags, 4) || ! rd (sit.visFp.data(), 32))
                return ! out.empty();
            sit.hasVisFp = (visFlags & 1u) != 0u;
        }
        out.push_back (std::move (sit));
    }
    return ! out.empty();
}

inline bool saveRoomHistory (const std::string& path, double fs,
                             const std::vector<RoomHistorySitting>& sittings)
{
    if (sittings.empty() || sittings[0].front.empty() || sittings[0].longFront.empty())
        return false;
    const uint32_t sTaps = (uint32_t) sittings[0].front[0].h[0].size();
    const uint32_t lTaps = (uint32_t) sittings[0].longFront[0].h[0].size();
    if (sTaps == 0 || lTaps == 0) return false;
    std::ofstream o (pathOf (path), std::ios::binary);
    if (! o) return false;
    auto u32 = [&] (uint32_t v) { o.write ((const char*) &v, 4); };
    auto f32 = [&] (float v)    { o.write ((const char*) &v, 4); };
    o.write ("XTRH", 4);
    u32 (4u);
    u32 ((uint32_t) std::lround (fs));
    u32 (sTaps);
    u32 (lTaps);
    u32 ((uint32_t) sittings.size());
    for (const auto& sit : sittings)
    {
        o.write ((const char*) &sit.epochMs, 8);
        o.write ((const char*) &sit.fingerprint, 8);
        const uint32_t nFront = (uint32_t) std::min (sit.front.size(), sit.longFront.size());
        u32 (nFront);
        for (uint32_t i = 0; i < nFront; ++i)
            for (size_t q = 0; q < 4; ++q)
            {
                o.write ((const char*) sit.front[i].h[q].data(), (std::streamsize) ((size_t) sTaps * 4));
                o.write ((const char*) sit.longFront[i].h[q].data(), (std::streamsize) ((size_t) lTaps * 4));
            }
        f32 ((float) std::clamp (sit.poseHalfAngleDeg, 8.0, 55.0));
        f32 ((float) std::clamp (sit.poseDistCm, 45.0, 500.0));
        std::vector<const CachedPoseSpectrum*> validPoses;
        for (const auto& cp : sit.poses)
            if (! cp.hL.empty() && cp.hL.size() == cp.hR.size() && cp.hL.size() <= 131073 && cp.binHz > 0.0 && validPoses.size() < 32)
                validPoses.push_back (&cp);
        u32 ((uint32_t) validPoses.size());
        for (const auto* cp : validPoses)
        {
            const uint32_t pBins = (uint32_t) cp->hL.size();
            const uint32_t flags = (cp->truePose ? 1u : 0u) | (cp->legacyTag ? 2u : 0u) | (cp->preLF05 ? 4u : 0u);
            u32 (cp->kind);
            f32 (cp->xCm); f32 (cp->yCm); f32 (cp->zCm); f32 (cp->yawDeg);
            u32 (flags);
            o.write ((const char*) &cp->binHz, 8);
            u32 (pBins);
            std::vector<float> pbuf ((size_t) pBins * 4);
            for (uint32_t k = 0; k < pBins; ++k)
            {
                pbuf[2 * k]             = (float) cp->hL[k].real();
                pbuf[2 * k + 1]         = (float) cp->hL[k].imag();
                pbuf[2 * (pBins + k)]   = (float) cp->hR[k].real();
                pbuf[2 * (pBins + k) + 1] = (float) cp->hR[k].imag();
            }
            o.write ((const char*) pbuf.data(), (std::streamsize) (pbuf.size() * 4));
        }
        u32 (sit.micCalMask & 3u);
        o.write ((const char*) &sit.micCalHashL, 8);
        o.write ((const char*) &sit.micCalHashR, 8);
        u32 (sit.hasVisFp ? 1u : 0u);
        o.write ((const char*) sit.visFp.data(), 32);
    }
    o.close();
    return (bool) o;
}

inline bool appendRoomHistoryFromXtch (const std::string& historyPath, const std::string& xtchPath,
                                       int64_t epochMs, bool clearFirst = false,
                                       const uint8_t* visFp32 = nullptr)
{
    if (clearFirst)
    {
        std::error_code ec;
        std::filesystem::remove (pathOf (historyPath), ec);
    }
    RawFile rf;
    if (! readXtch (xtchPath, rf) || rf.longFront.empty() || rf.taps <= 0 || rf.longTaps <= 0)
        return false;
    std::vector<FrontResponses> f6;
    for (const auto& s : rf.subjects)
    {
        if (s.az.size() != 2 || s.az[0] * s.az[1] >= 0.0) continue;
        const size_t dash = s.name.rfind ('-');
        const int pos = (dash == std::string::npos || s.name.rfind ("MyEars-", 0) != 0) ? 0 : std::atoi (s.name.c_str() + dash + 1);
        if (ownEarPerEarWeight (pos) <= 0.0) continue;
        const size_t li = s.az[0] > 0.0 ? 0 : 1, ri = 1 - li;
        f6.push_back ({ { s.l[li], s.r[li], s.l[ri], s.r[ri] } });
    }
    if (f6.size() != rf.longFront.size() || f6.empty()) return false;
    const uint64_t fp = fingerprintFront (rf.longFront);

    std::vector<RoomHistorySitting> list;
    if (! clearFirst) loadRoomHistory (historyPath, rf.fs, list);
    // Keep only compatible long-tap dimensions, deduplicate identical sittings, and losslessly zero-pad 512<->1024 front taps
    size_t targetSTaps = (size_t) rf.taps;
    for (const auto& s : list)
        if (! s.front.empty() && ! s.longFront.empty() && (uint32_t) s.longFront[0].h[0].size() == rf.longTaps
            && s.front[0].h[0].size() <= 4096u)
            targetSTaps = std::max (targetSTaps, s.front[0].h[0].size());
    if (targetSTaps > (size_t) rf.taps && targetSTaps <= 4096u)
        for (auto& fr : f6)
            for (auto& h : fr.h) h.resize (targetSTaps, 0.0f);
    list.erase (std::remove_if (list.begin(), list.end(), [&] (RoomHistorySitting& s) {
        if (s.fingerprint == fp || s.front.empty() || s.longFront.empty()
            || (uint32_t) s.longFront[0].h[0].size() != rf.longTaps || s.front[0].h[0].size() > targetSTaps)
            return true;
        if (s.front[0].h[0].size() < targetSTaps)
            for (auto& fr : s.front)
                for (auto& h : fr.h) h.resize (targetSTaps, 0.0f);
        return false;
    }), list.end());
    RoomHistorySitting entry;
    entry.epochMs          = epochMs;
    entry.fingerprint      = fp;
    entry.poseHalfAngleDeg = rf.poseHalfAngleDeg;
    entry.poseDistCm       = rf.poseDistCm;
    entry.micCalMask       = rf.micCalMask & 3u;
    entry.micCalHashL      = rf.micCalHashL;
    entry.micCalHashR      = rf.micCalHashR;
    if (visFp32 != nullptr)
    {
        entry.hasVisFp = true;
        std::memcpy (entry.visFp.data(), visFp32, 32);
    }
    entry.front            = std::move (f6);
    entry.longFront        = std::move (rf.longFront);
    entry.poses            = std::move (rf.cachedPoses);
    list.push_back (std::move (entry));
    while (list.size() > kMaxRoomHistorySittings)
        list.erase (list.begin());
    const std::string tmp = historyPath + ".new";
    if (! saveRoomHistory (tmp, rf.fs, list)) return false;
    std::error_code ec;
    const auto pTmp = pathOf (tmp), pDst = pathOf (historyPath);
    std::filesystem::rename (pTmp, pDst, ec);
    if (ec)
    {
        std::error_code ecRm;
        std::filesystem::remove (pDst, ecRm);
        ec.clear();
        std::filesystem::rename (pTmp, pDst, ec);
    }
    if (ec)
    {
        std::error_code ecCleanup;
        std::filesystem::remove (pTmp, ecCleanup);
        return false;
    }
    return true;
}

inline float visFpCosine (const uint8_t a[32], const uint8_t b[32]) noexcept
{
    double dot = 0.0, na = 0.0, nb = 0.0;
    for (int i = 0; i < 32; ++i)
    {
        const double va = (double) a[i], vb = (double) b[i];
        dot += va * vb; na += va * va; nb += vb * vb;
    }
    if (na < 1.0 || nb < 1.0) return 0.0f;
    return (float) std::clamp (dot / std::sqrt (na * nb), 0.0, 1.0);
}

// How much of the earlier days' measurements goes into the filters: none while the ears are fresh, all of it from 18 h on, and no
// more than a third as long as the webcam sees the room as it was then. A room that looks different adds nothing by itself: until
// 2026-12-31 it brought in 75 % at once, also into ears measured minutes ago, whose own filter is the deepest there is.
inline float roomInvariantMixFor (double ageHours, float visSim) noexcept
{
    const float byAge = (float) std::clamp ((ageHours - 6.0) / 12.0, 0.0, 1.0);
    return visSim >= 0.90f ? std::min (byAge, 0.35f) : byAge;
}

inline int attachRoomHistoryToMeasuredSet (const std::string& historyPath, MeasuredSet& ms, int64_t* outCurrentEpochMs = nullptr,
                                           const uint8_t* liveVisFp32 = nullptr,
                                           float* outCurVisSim = nullptr, float* outBestHistVisSim = nullptr)
{
    ms.historyFront.clear();
    ms.historyLongFront.clear();
    ms.historyPoses.clear();
    if (outCurrentEpochMs != nullptr) *outCurrentEpochMs = 0;
    if (outCurVisSim != nullptr)      *outCurVisSim      = -1.0f;
    if (outBestHistVisSim != nullptr) *outBestHistVisSim = -1.0f;
    if (ms.front.empty() || ms.longFront.empty()) return 0;
    std::vector<RoomHistorySitting> list;
    if (! loadRoomHistory (historyPath, ms.gridFs, list)) return 0;
    const uint64_t curFp = fingerprintFront (ms.longFront);
    const size_t wantSTaps = ms.front[0].h[0].size();
    const size_t wantLTaps = ms.longFront[0].h[0].size();

    for (const auto& sit : list)
        if (sit.fingerprint == curFp)
        {
            if (sit.epochMs > 0 && outCurrentEpochMs != nullptr)
                *outCurrentEpochMs = sit.epochMs;
            if (liveVisFp32 != nullptr && sit.hasVisFp && outCurVisSim != nullptr)
                *outCurVisSim = visFpCosine (liveVisFp32, sit.visFp.data());
        }

    // Visual-acoustic room-state matching (v1.17.0): when live webcam room fingerprint is available and at least one
    // compatible archived sitting strongly matches the live room state (sim >= 0.85), filter out clearly mismatched
    // room states (e.g., curtains closed vs open) instead of diluting the pool equally.
    float bestHistSim = -1.0f;
    if (liveVisFp32 != nullptr)
    {
        for (const auto& sit : list)
        {
            if (sit.fingerprint == curFp || ! sit.hasVisFp) continue;
            if (sit.micCalMask != ms.micCalMask || sit.micCalHashL != ms.micCalHashL || sit.micCalHashR != ms.micCalHashR)
                continue;
            if (sit.longFront.empty() || sit.longFront[0].h[0].size() != wantLTaps) continue;
            bestHistSim = std::max (bestHistSim, visFpCosine (liveVisFp32, sit.visFp.data()));
        }
        if (outBestHistVisSim != nullptr) *outBestHistVisSim = bestHistSim;
    }

    int addedSittings = 0;
    for (const auto& sit : list)
    {
        if (sit.fingerprint == curFp) continue;
        // 40-2: Strictly isolate sittings with different mic calibration provenance (prevents 6-hour mixed-cal degradation!)
        if (sit.micCalMask != ms.micCalMask || sit.micCalHashL != ms.micCalHashL || sit.micCalHashR != ms.micCalHashR)
            continue;
        if (liveVisFp32 != nullptr && sit.hasVisFp && bestHistSim >= 0.85f)
        {
            const float sim = visFpCosine (liveVisFp32, sit.visFp.data());
            if (sim < bestHistSim - 0.14f && sim < 0.78f)
                continue;   // visually mismatched room state (e.g. door/curtain toggled)
        }
        if (sit.front.empty() || sit.longFront.empty()) continue;
        const size_t sitSTaps = sit.front[0].h[0].size();
        if (sit.longFront[0].h[0].size() != wantLTaps) continue;
        if (sitSTaps != wantSTaps && (sitSTaps < 256u || sitSTaps > 4096u || wantSTaps < 256u || wantSTaps > 4096u)) continue;

        // Reject any sitting from a relocated speaker setup OR a changed bass/Dirac state (prevents Dirac OFF <-> ART ON contamination!)
        const auto m = matchSetups (ms.longFront, sit.longFront, ms.gridFs);
        if (! (m.similarity >= kSameSetupSimilarity) || m.bassStateChanged)
            continue;

        // Align past sitting's speed-of-sound thermal drift (v1.14.0) + right speaker arrival lag (+m.speakerLagUs)
        const double shiftUs      = (std::abs (m.speakerLagUs) <= 450.0) ? m.speakerLagUs : 0.0;
        const double shiftSamples = shiftUs * 1.0e-6 * ms.gridFs;
        const bool   doThermal    = (std::abs (m.tempAlpha - 1.0) >= 0.0015);
        for (auto f : sit.front)
        {
            if (f.h[0].size() != wantSTaps)
                for (auto& h : f.h) h.resize (wantSTaps, 0.0f);
            if (doThermal)
                warpFrontResponsesTimeScale (f, m.tempAlpha, ms.gridFs);
            if (std::abs (shiftSamples) > 0.02)
            {
                delayIR (f.h[2], shiftSamples);
                delayIR (f.h[3], shiftSamples);
            }
            ms.historyFront.push_back (std::move (f));
        }
        for (auto l : sit.longFront)
        {
            if (doThermal)
                warpFrontResponsesTimeScale (l, m.tempAlpha, ms.gridFs);
            if (std::abs (shiftSamples) > 0.02)
            {
                delayIR (l.h[2], shiftSamples);
                delayIR (l.h[3], shiftSamples);
            }
            ms.historyLongFront.push_back (std::move (l));
        }
        // LF06 (XTRH v2): also align and attach same-setup off-center XTPM pose spectra for multi-day pose pooling
        if (! sit.poses.empty()
            && std::abs (sit.poseHalfAngleDeg - ms.poseHalfAngleDeg) <= 4.0
            && std::abs (sit.poseDistCm - ms.poseDistCm) <= 25.0)
        {
            for (auto cp : sit.poses)
            {
                if (cp.hL.empty() || cp.hL.size() != cp.hR.size() || cp.binHz <= 0.0) continue;
                if (cp.legacyTag)
                {
                    for (size_t k = 0; k < cp.hL.size(); ++k)
                    {
                        const cd ph = bassLeadPhasor ((double) k * cp.binHz);
                        cp.hL[k] *= ph;
                        cp.hR[k] *= ph;
                    }
                    cp.legacyTag = false;
                }
                if (doThermal)
                    warpSpectrumFreqScale (cp, m.tempAlpha);
                if (std::abs (shiftUs) > 0.2)
                    shiftSpeakerLag (cp, shiftUs);
                ms.historyPoses.push_back (std::move (cp));
            }
        }
        ++addedSittings;
    }
    return addedSittings;
}

//------------------------------------------------------------------------------
// v1.8.0 Feature 4: 45-Second Continuous Free-Move 3D Acoustic Scan ("Protocol::continuousScan").
//
// Captures 1 stationary opening Front anchor (20 Hz-20 kHz, 150 ms room tail) + 24 rapid interleaved
// 90 Hz-16 kHz micro-sweeps (~32 s while the listener smoothly explores left/right/forward/back/height)
// + 1 stationary closing Front anchor (exact clock-drift ppm baseline + 2-sitting Front coherence).
// Synchronizes against 30 Hz webcam trajectory with Doppler velocity/displacement gating and distills
// up to 24 well-spaced 4D anchors (kind = 16 + idx, XTPM v3) for 32-pose adaptive sparse 4D Kriging.
struct ContinuousScanSpec
{
    int    frames            = 24;
    double levelDb           = -15.0;
    double wait              = 6.0;
    double leadSec           = 1.40;
    double anchorSweepSec    = 1.90;   // 20 Hz-20 kHz full-band stationary Front anchor
    double anchorGapLRSec    = 0.70;   // L->R = +2.60 s (disjoint from all other protocols)
    double openCuePauseSec   = 1.50;
    double scanSweepSec      = 0.52;   // 90 Hz-16 kHz micro-sweep (+44 dB gain, 2nd harmonic at -70 ms)
    double scanGapLRSec      = 0.14;
    double scanPauseSec      = 0.14;   // framePeriod = 1.32 s -> 24 * 1.32 = 31.68 s scan
    double returnCuePauseSec = 2.00;
    double tailSec           = 1.00;
    double scanF1Hz          = 90.0;
    double scanF2Hz          = 16000.0;

    static ContinuousScanSpec make (double waitSec = 6.0, bool usb = false)
    {
        ContinuousScanSpec s;
        s.wait = usb ? std::min (waitSec, 3.0) : waitSec;
        return s;
    }

    double openStartL()  const { return wait + leadSec; }
    double openStartR()  const { return openStartL() + anchorSweepSec + anchorGapLRSec; }
    double moveCueAt()   const { return openStartR() + anchorSweepSec + 0.35; }
    double scanBegin()   const { return openStartR() + anchorSweepSec + openCuePauseSec; }
    double framePeriod() const { return 2.0 * scanSweepSec + scanGapLRSec + scanPauseSec; }
    double scanStartL (int m) const { return scanBegin() + m * framePeriod(); }
    double scanStartR (int m) const { return scanStartL (m) + scanSweepSec + scanGapLRSec; }
    double returnCueAt() const { return scanBegin() + frames * framePeriod() + 0.25; }
    double closeStartL() const { return scanBegin() + frames * framePeriod() + returnCuePauseSec; }
    double closeStartR() const { return closeStartL() + anchorSweepSec + anchorGapLRSec; }
    double endCueAt()    const { return closeStartR() + anchorSweepSec + 0.45; }
    double length()      const { return closeStartR() + anchorSweepSec + tailSec; }
};

struct ScanPoseSample
{
    double tSec   = 0.0;
    float  xCm    = 0.0f;
    float  yCm    = 0.0f;
    float  zCm    = 0.0f;
    float  yawDeg = 0.0f;
    bool   seen   = false;
};

struct ScanFrameStat
{
    int    frameIdx       = 0;
    bool   accepted       = false;
    bool   motionRejected = false;
    bool   snrRejected    = false;
    bool   dupMerged      = false;
    float  xCm            = 0.0f;
    float  yCm            = 0.0f;
    float  zCm            = 0.0f;
    float  yawDeg         = 0.0f;
    double snrDb          = 0.0;
};

struct ContinuousScanReport
{
    bool   ok                   = false;
    bool   swapped              = false;
    bool   commonTime           = false;
    bool   mirrorFlipped        = false;
    double fs                   = 48000.0;
    double clockPpm             = 0.0;
    double frontSnrDb           = 0.0;
    double peakDb               = -120.0;
    int    framesTotal          = 0;
    int    framesAccepted       = 0;
    int    framesMotionRejected = 0;
    int    framesSnrRejected    = 0;
    int    anchorsSaved         = 0;
    bool   hasAutoGeometry      = false;
    bool   hasAutoDist          = false;
    double autoHalfAngleDeg     = 25.9;
    double autoDistCm           = 200.0;
    std::vector<ScanFrameStat> frames;
    std::string error;
    std::string summaryText;
};

inline bool saveScanTrajectory (const std::string& path, const std::vector<ScanPoseSample>& traj)
{
    std::ofstream o (pathOf (path), std::ios::binary);
    if (! o) return false;
    o.imbue (std::locale::classic());
    o << "# LucidFieldScanTraj v1\n";
    for (const auto& s : traj)
        o << std::fixed << std::setprecision (4) << s.tSec << std::setprecision (3)
          << ' ' << s.xCm << ' ' << s.yCm << ' ' << s.zCm << ' ' << s.yawDeg << ' ' << (s.seen ? 1 : 0) << '\n';
    o.close();
    return (bool) o;
}

inline bool loadScanTrajectory (const std::string& path, std::vector<ScanPoseSample>& out)
{
    out.clear();
    std::ifstream in (pathOf (path));
    if (! in) return false;
    auto parseDouble = [] (std::string tok, double& dst) noexcept -> bool
    {
        const auto comma = tok.find (',');
        if (comma != std::string::npos && tok.find ('.') == std::string::npos) tok[comma] = '.';
        const char* a = tok.data();
        const char* b = a + tok.size();
        while (a != b && (*a == ' ' || *a == '\t')) ++a;
        while (b != a && (b[-1] == ' ' || b[-1] == '\t' || b[-1] == '\r' || b[-1] == '\n')) --b;
        if (a != b && *a == '+')
        {
            ++a;
            if (a == b || *a == '-' || *a == '+') return false;
        }
        double v = 0.0;
        const auto res = std::from_chars (a, b, v);
        if (res.ec != std::errc() || res.ptr != b || ! std::isfinite (v)) return false;
        dst = v;
        return true;
    };
    auto parseFloat = [&] (const std::string& tok, float& dst) noexcept -> bool
    {
        double v = 0.0;
        if (! parseDouble (tok, v) || std::abs (v) > 3.4e38) return false;
        dst = (float) v;
        return std::isfinite (dst);
    };
    std::string line;
    while (std::getline (in, line))
    {
        if (line.empty() || line[0] == '#') continue;
        ScanPoseSample s;
        std::string t0, t1, t2, t3, t4;
        int seenInt = 0;
        std::istringstream iss (line);
        iss.imbue (std::locale::classic());
        if ((iss >> t0 >> t1 >> t2 >> t3 >> t4 >> seenInt)
            && parseDouble (t0, s.tSec)
            && parseFloat  (t1, s.xCm)
            && parseFloat  (t2, s.yCm)
            && parseFloat  (t3, s.zCm)
            && parseFloat  (t4, s.yawDeg))
        {
            s.seen = seenInt != 0;
            out.push_back (s);
        }
    }
    return ! out.empty();
}

inline void makeContinuousScanSequence (const ContinuousScanSpec& s, double fs,
                                        std::vector<float>& L, std::vector<float>& R,
                                        const Prompts* pr = nullptr)
{
    const size_t n = (size_t) std::lround (s.length() * fs);
    L.assign (n, 0.0f); R.assign (n, 0.0f);
    const double amp = std::pow (10.0, s.levelDb / 20.0);
    const auto anchorSw = makeSweep (fs, amp, s.anchorSweepSec);
    const auto scanSw   = makeBandSweep (fs, amp, s.scanSweepSec, s.scanF1Hz, s.scanF2Hz);

    auto put = [&] (std::vector<float>& ch, double t0, const std::vector<double>& x)
    {
        const size_t o = (size_t) std::lround (t0 * fs);
        for (size_t i = 0; i < x.size() && o + i < n; ++i) ch[o + i] += (float) x[i];
    };
    auto beep = [&] (double t0, double f, double dur = 0.11)
    {
        std::vector<double> b ((size_t) std::lround (dur * fs));
        for (size_t i = 0; i < b.size(); ++i)
            b[i] = 0.03 * std::sin (kPi * i / (double) b.size()) * std::sin (2.0 * kPi * f * i / fs);
        put (L, t0, b); put (R, t0, b);
    };
    auto say = [&] (const Prompt* p, double t0, double maxLen)
    {
        if (p == nullptr || p->x.empty() || p->fs <= 0.0 || maxLen < 0.5) return false;
        double pk = 0.0; for (double v : p->x) pk = std::max (pk, std::abs (v));
        if (pk <= 0.0) return false;
        size_t b = 0, e = p->x.size();
        while (b < e && std::abs (p->x[b]) < 0.01 * pk) ++b;
        while (e > b && std::abs (p->x[e - 1]) < 0.01 * pk) --e;
        const size_t m = std::min ((size_t) ((double) (e - b) * fs / p->fs), (size_t) (maxLen * fs));
        const size_t fade = (size_t) (0.04 * fs);
        std::vector<double> y (m);
        for (size_t i = 0; i < m; ++i)
        {
            const double t = (double) b + (double) i * p->fs / fs;
            const size_t i0 = (size_t) t; const double fr = t - (double) i0;
            const double v = i0 + 1 < e ? p->x[i0] * (1.0 - fr) + p->x[i0 + 1] * fr : p->x[std::min (i0, e - 1)];
            y[i] = v * amp / pk * (m - i < fade ? (double) (m - i) / (double) fade : 1.0);
        }
        put (L, t0, y); put (R, t0, y);
        return true;
    };

    if (s.wait >= 4.0)
    {
        say (pr ? &pr->start : nullptr, 0.25, s.wait - 3.4);
        for (int i = 3; i >= 1; --i) beep (s.wait - i, 1000.0);
    }
    beep (s.wait + 0.5, 880.0);
    // 1) Opening stationary Front anchor (20 Hz-20 kHz)
    put (L, s.openStartL(), anchorSw);
    put (R, s.openStartR(), anchorSw);
    // Double rising chime -> start smooth free-move 3D exploration
    beep (s.moveCueAt(), 660.0);
    beep (s.moveCueAt() + 0.18, 880.0);
    // 2) 24 continuous interleaved 90 Hz-16 kHz micro-sweeps
    for (int m = 0; m < s.frames; ++m)
    {
        put (L, s.scanStartL (m), scanSw);
        put (R, s.scanStartR (m), scanSw);
    }
    // Descending double chime -> return to Front seat for closing anchor
    beep (s.returnCueAt(), 880.0);
    beep (s.returnCueAt() + 0.18, 660.0);
    // 3) Closing stationary Front anchor (20 Hz-20 kHz)
    put (L, s.closeStartL(), anchorSw);
    put (R, s.closeStartR(), anchorSw);
    beep (s.endCueAt(), 990.0);
    beep (s.endCueAt() + 0.18, 990.0);
}

inline bool isContinuousScanRecording (const std::vector<std::vector<float>>& rec, double fs,
                                       const ContinuousScanSpec& s = {}, const std::atomic<bool>* cancel = nullptr)
{
    if ((cancel != nullptr && cancel->load()) || rec.size() < 2 || rec[0].empty() || rec[1].empty()
        || ! recordingTooCoarse (fs).empty())
        return false;
    const double minSpan = (s.closeStartR() + s.anchorSweepSec - s.openStartL()) * fs;
    if ((double) rec[0].size() < minSpan * 0.92) return false;

    const auto anchorSw = makeSweep (fs, 1.0, s.anchorSweepSec);
    size_t N = 1; while (N < (size_t) (16.0 * fs) + anchorSw.size()) N <<= 1;
    const auto S = spectrum (anchorSw, N);
    std::vector<double> env (rec[0].size(), 0.0);
    const size_t hop = N - anchorSw.size();
    for (size_t from = 0; from < rec[0].size(); from += hop)
    {
        if (cancel != nullptr && cancel->load()) return false;
        const auto h0 = deconvolve (rec[0], from, N, S, fs);
        const auto h1 = deconvolve (rec[1], from, N, S, fs);
        for (size_t i = 0; i < hop && from + i < env.size(); ++i)
            env[from + i] = std::abs (h0[i]) + std::abs (h1[i]);
    }
    const double mx = *std::max_element (env.begin(), env.end());
    if (! (mx > 1e-9)) return false;

    std::vector<size_t> peaks;
    for (size_t i = 0; i < env.size(); ++i)
    {
        if (env[i] < 0.28 * mx) continue;
        if (! peaks.empty() && i - peaks.back() < (size_t) (0.8 * fs))
        {
            if (env[i] > env[peaks.back()]) peaks.back() = i;
            continue;
        }
        peaks.push_back (i);
    }
    const double t0 = s.openStartL();
    const double sched[4] = { 0.0, s.openStartR() - t0, s.closeStartL() - t0, s.closeStartR() - t0 };
    for (size_t i = 0; i < peaks.size(); ++i)
    {
        int hits = 0;
        for (double dt : sched)
        {
            const double want = (double) peaks[i] + dt * fs;
            for (size_t p : peaks)
                if (std::abs ((double) p - want) < 0.08 * fs) { ++hits; break; }
        }
        if (hits == 4) return true;
    }
    return false;
}

inline ContinuousScanReport analyzeContinuousScan (std::vector<std::vector<float>> rec, double fs,
                                                   const ContinuousScanSpec& s,
                                                   const std::vector<ScanPoseSample>& traj,
                                                   double spkHalfAngleDeg, double spkDistCm,
                                                   RawFile& outRaw,
                                                   const std::atomic<bool>* cancel = nullptr,
                                                   const xtc::miccal::DualMicCal* micCal = nullptr)
{
    ContinuousScanReport rep;
    rep.fs = fs;
    rep.framesTotal = s.frames;
    outRaw = RawFile();
    if (const auto coarse = recordingTooCoarse (fs); ! coarse.empty())
    {
        rep.error = coarse;
        return rep;
    }
    if (rec.size() < 2 || rec[0].empty() || rec[1].empty())
    {
        rep.error = "녹음이 스테레오(2채널)가 아니에요.";
        return rep;
    }
    {
        float loudest = 0.0f, apart = 0.0f, loud[2] = {};
        for (size_t c = 0; c < 2; ++c)
        {
            std::vector<float> some;
            for (size_t i = 0; i < rec[c].size(); ++i)
            {
                loudest = std::max (loudest, std::abs (rec[c][i]));
                if (i % 7 == 0) some.push_back (std::abs (rec[c][i]));
            }
            if (some.empty()) continue;
            const auto tenth = some.begin() + (ptrdiff_t) (some.size() * 9 / 10);
            std::nth_element (some.begin(), tenth, some.end());
            loud[c] = *tenth;
        }
        for (size_t i = 0; i < rec[0].size() && i < rec[1].size(); ++i)
            apart = std::max (apart, std::abs (rec[0][i] - rec[1][i]));
        if (! (loudest > 1.0e-7f))
            rep.error = "녹음에 소리가 거의 없어요.";
        else if (std::min (loud[0], loud[1]) < 0.01f * std::max (loud[0], loud[1]))
            rep.error = kOneEarSilent;
        else if (apart < 0.01f * loudest)
            rep.error = kBothTheSame;
        if (! rep.error.empty())
            return rep;
    }
    auto cancelled = [&] { if (cancel != nullptr && cancel->load()) { rep.error = "분석을 멈췄어요."; return true; } return false; };

    // 1) Locate the 4 stationary full-band Front anchor sweeps (opening L/R + closing L/R)
    const auto anchorSw = makeSweep (fs, 1.0, s.anchorSweepSec);
    const size_t ancN = anchorSw.size();
    size_t N = 1; while (N < (size_t) (16.0 * fs) + ancN) N <<= 1;
    const auto Sanc = spectrum (anchorSw, N);
    std::vector<double> env (rec[0].size(), 0.0);
    const size_t hop = N - ancN;
    for (size_t from = 0; from < rec[0].size(); from += hop)
    {
        if (cancelled()) return rep;
        const auto h0 = deconvolve (rec[0], from, N, Sanc, fs);
        const auto h1 = deconvolve (rec[1], from, N, Sanc, fs);
        for (size_t i = 0; i < hop && from + i < env.size(); ++i)
            env[from + i] = std::abs (h0[i]) + std::abs (h1[i]);
    }
    const double mx = *std::max_element (env.begin(), env.end());
    if (! (mx > 1e-9))
    {
        rep.error = "녹음에 소리가 거의 없어요.";
        return rep;
    }
    std::vector<size_t> peaks;
    for (size_t i = 0; i < env.size(); ++i)
    {
        if (env[i] < 0.28 * mx) continue;
        if (! peaks.empty() && i - peaks.back() < (size_t) (0.8 * fs))
        {
            if (env[i] > env[peaks.back()]) peaks.back() = i;
            continue;
        }
        peaks.push_back (i);
    }
    const double t0 = s.openStartL();
    const double ancSched[4] = { 0.0, s.openStartR() - t0, s.closeStartL() - t0, s.closeStartR() - t0 };
    size_t first = SIZE_MAX;
    for (size_t i = 0; i < peaks.size() && first == SIZE_MAX; ++i)
    {
        int hits = 0;
        for (double dt : ancSched)
        {
            const double want = (double) peaks[i] + dt * fs;
            for (size_t p : peaks)
                if (std::abs ((double) p - want) < 0.08 * fs) { ++hits; break; }
        }
        if (hits == 4) first = peaks[i];
    }
    if (first == SIZE_MAX)
    {
        rep.error = "연속 스캔의 시작·마무리 정면 기준음을 찾지 못했어요. 처음부터 끝까지 녹음했는지 확인해 주세요.";
        return rep;
    }

    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const double needMs = std::max (10.7, kPreMs + 6.0 + 0.1);
    int taps = 1;
    while (taps < (int) std::lround (needMs * 1.0e-3 * fs)) taps <<= 1;
    int longTaps = 1;
    while (longTaps < (int) std::lround ((kPreMs + kLongWindowMs + 2.5) * 1.0e-3 * fs)) longTaps <<= 1;
    const int pre = (int) std::lround (kPreMs * 1e-3 * fs);
    const int win6 = (int) std::lround (6.0e-3 * fs);
    const size_t leadAnc = (size_t) (0.28 * fs);
    if (first < leadAnc + (size_t) pre + 16)
    {
        rep.error = "녹음이 시작 신호와 너무 가깝게 시작했어요.";
        return rep;
    }

    size_t NancSeg = 1; while (NancSeg < ancN + (size_t) (0.9 * fs)) NancSeg <<= 1;
    const auto SancSeg = spectrum (anchorSw, NancSeg);
    std::vector<cd> ancMicInv[2];
    if (micCal != nullptr && micCal->anyValid())
    {
        if (micCal->left.valid)  micCal->left.buildInverseSpectrum  (NancSeg, fs, ancMicInv[0]);
        if (micCal->right.valid) micCal->right.buildInverseSpectrum (NancSeg, fs, ancMicInv[1]);
    }
    struct SweepCap { std::vector<double> ear[2]; size_t peak[2]; double level = 0.0; size_t seg = 0; };
    auto capAnchor = [&] (double dtSec, bool applyCal = true) -> SweepCap
    {
        const double want = (double) first + dtSec * fs;
        size_t at = (size_t) std::max (0.0, want);
        for (size_t p : peaks) if (std::abs ((double) p - want) < 0.08 * fs) { at = p; break; }
        SweepCap r;
        r.seg = at > leadAnc ? at - leadAnc : 0;
        for (int c = 0; c < 2; ++c)
        {
            for (size_t i = r.seg; i < at + ancN + (size_t) (0.5 * fs) && i < rec[(size_t) c].size(); ++i)
                r.level = std::max (r.level, (double) std::abs (rec[(size_t) c][i]));
            const std::vector<cd>* invPtr = (applyCal && ! ancMicInv[c].empty()) ? &ancMicInv[c] : nullptr;
            r.ear[c] = deconvolve (rec[(size_t) c], r.seg, ancN + (size_t) (0.6 * fs), SancSeg, fs, invPtr);
            size_t pk = leadAnc; double m = 0.0;
            const size_t sLo = leadAnc > (size_t) (0.015 * fs) ? leadAnc - (size_t) (0.015 * fs) : 0;
            const size_t sHi = std::min (r.ear[c].size(), leadAnc + (size_t) (0.015 * fs));
            for (size_t i = sLo; i < sHi; ++i)
                if (std::abs (r.ear[c][i]) > m) { m = std::abs (r.ear[c][i]); pk = i; }
            r.peak[c] = pk;
        }
        return r;
    };

    // Check mic L/R swap on opening front L sweep (direct sound arrives earlier & louder at ipsilateral ear)
    {
        const auto oL = capAnchor (ancSched[0], false);
        const size_t s0 = oL.peak[0] > (size_t) pre ? oL.peak[0] - (size_t) pre : 0;
        const size_t s1 = oL.peak[1] > (size_t) pre ? oL.peak[1] - (size_t) pre : 0;
        const auto h0 = windowIR (oL.ear[0], (long) s0, 1.0, fs, 6.0, taps);
        const auto h1 = windowIR (oL.ear[1], (long) s0, 1.0, fs, 6.0, taps);
        const double itd0 = itdUs (h0, h1, fs);
        const auto h0b = windowIR (oL.ear[1], (long) s1, 1.0, fs, 6.0, taps);
        const auto h1b = windowIR (oL.ear[0], (long) s1, 1.0, fs, 6.0, taps);
        const double itd1 = itdUs (h0b, h1b, fs);
        if (itd0 < -40.0 && itd1 > 40.0)
        {
            std::swap (rec[0], rec[1]);
            rep.swapped = true;
        }
    }

    auto engDb = [] (const std::vector<double>& h, size_t a, size_t b)
    {
        double e = 0.0;
        for (size_t i = a; i < b && i < h.size(); ++i) e += h[i] * h[i];
        return 10.0 * std::log10 (e / (double) std::max<size_t> (1, b - a) + 1e-30);
    };

    struct FrontCap
    {
        FrontResponses f6, lf;
        double winL = 0.0, winR = 0.0;
        double itdL = 0.0, itdR = 0.0, snr = 0.0, spkLagUs = 0.0;
    };
    FrontCap frontCaps[2];
    const double fDtL[2] = { ancSched[0], ancSched[2] };
    const double fDtR[2] = { ancSched[1], ancSched[3] };
    for (int f = 0; f < 2; ++f)
    {
        if (cancelled()) return rep;
        const auto rl = capAnchor (fDtL[f]);
        const auto rr = capAnchor (fDtR[f]);
        const size_t sl = rl.peak[0] >= (size_t) pre ? rl.peak[0] - (size_t) pre : 0;
        const size_t sr = rr.peak[1] >= (size_t) pre ? rr.peak[1] - (size_t) pre : 0;
        const double gl = 1.0 / std::max (1e-12, std::abs (rl.ear[0][rl.peak[0]]));
        frontCaps[f].f6.h = { windowIR (rl.ear[0], (long) sl, gl, fs, 6.0, taps),
                              windowIR (rl.ear[1], (long) sl, gl, fs, 6.0, taps),
                              windowIR (rr.ear[0], (long) sr, gl, fs, 6.0, taps),
                              windowIR (rr.ear[1], (long) sr, gl, fs, 6.0, taps) };
        frontCaps[f].lf.h = { windowIR (rl.ear[0], (long) sl, gl, fs, kLongWindowMs, longTaps),
                              windowIR (rl.ear[1], (long) sl, gl, fs, kLongWindowMs, longTaps),
                              windowIR (rr.ear[0], (long) sr, gl, fs, kLongWindowMs, longTaps),
                              windowIR (rr.ear[1], (long) sr, gl, fs, kLongWindowMs, longTaps) };
        frontCaps[f].winL = (double) (rl.seg + sl);
        frontCaps[f].winR = (double) (rr.seg + sr);
        frontCaps[f].itdL = itdUs (frontCaps[f].f6.h[0], frontCaps[f].f6.h[1], fs);
        frontCaps[f].itdR = itdUs (frontCaps[f].f6.h[3], frontCaps[f].f6.h[2], fs);
        const double sig = engDb (rl.ear[0], sl, sl + (size_t) (pre + win6));
        const size_t nLo = rl.peak[0] > (size_t) (0.20 * fs) ? rl.peak[0] - (size_t) (0.20 * fs) : 0;
        const size_t nHi = rl.peak[0] > (size_t) (0.04 * fs) ? rl.peak[0] - (size_t) (0.04 * fs) : 1;
        frontCaps[f].snr = sig - engDb (rl.ear[0], nLo, nHi);
        rep.peakDb = std::max (rep.peakDb, 20.0 * std::log10 (std::max (rl.level, rr.level) + 1e-12));
    }
    rep.frontSnrDb = std::min (frontCaps[0].snr, frontCaps[1].snr);

    // 2) Exact clock-drift ratio from Opening Front -> Closing Front (~39.68 s baseline)
    const double maxLag = 0.002 * fs;
    const double dFL = frontCaps[1].winL - frontCaps[0].winL + lagSamples (frontCaps[0].f6.h[0], frontCaps[1].f6.h[0], maxLag);
    const double dFR = frontCaps[1].winR - frontCaps[0].winR + lagSamples (frontCaps[0].f6.h[3], frontCaps[1].f6.h[3], maxLag);
    const double clkRatio = 0.5 * (dFL + dFR) / ((s.closeStartL() - s.openStartL()) * fs);
    if (std::abs (clkRatio - 1.0) >= 1.0e-3)
    {
        rep.error = "녹음기 시계 동기를 맞추지 못했어요. 시작과 마무리 정면에서 잠깐 멈춘 뒤 다시 시도해 주세요.";
        return rep;
    }
    rep.clockPpm   = (clkRatio - 1.0) * 1.0e6;
    rep.commonTime = true;

    for (int f = 0; f < 2; ++f)
    {
        const double d = frontCaps[f].winR - frontCaps[f].winL - (s.anchorSweepSec + s.anchorGapLRSec) * fs * clkRatio;
        delayIR (frontCaps[f].f6.h[2], d); delayIR (frontCaps[f].f6.h[3], d);
        delayIR (frontCaps[f].lf.h[2], d); delayIR (frontCaps[f].lf.h[3], d);
        frontCaps[f].spkLagUs = lagSamples (frontCaps[f].f6.h[0], frontCaps[f].f6.h[3], maxLag) / fs * 1.0e6;
    }
    const double frontLagUs   = 0.5 * (frontCaps[0].spkLagUs + frontCaps[1].spkLagUs);
    const double frontItdL    = 0.5 * (frontCaps[0].itdL + frontCaps[1].itdL);
    const double frontItdR    = 0.5 * (frontCaps[0].itdR + frontCaps[1].itdR);
    const double frontMeanItd = std::clamp (0.5 * (frontItdL + frontItdR), 100.0, 460.0);
    const double frontItdDiff = frontItdL - frontItdR;

    // 3) Process the 24 continuous 90 Hz-16 kHz micro-sweeps with Doppler motion & SNR gating
    const auto scanSw = makeBandSweep (fs, 1.0, s.scanSweepSec, s.scanF1Hz, s.scanF2Hz);
    const size_t scanN = scanSw.size();
    const size_t leadScan = (size_t) std::lround (0.12 * fs);
    size_t Nscan = 1; while (Nscan < scanN + (size_t) (0.36 * fs)) Nscan <<= 1;
    const auto Sscan = spectrum (scanSw, Nscan);
    std::vector<cd> scanMicInv[2];
    if (micCal != nullptr && micCal->anyValid())
    {
        if (micCal->left.valid)  micCal->left.buildInverseSpectrum  (Nscan, fs, scanMicInv[0]);
        if (micCal->right.valid) micCal->right.buildInverseSpectrum (Nscan, fs, scanMicInv[1]);
    }

    struct ScanCand
    {
        int   frameIdx = 0;
        float xCm = 0.0f, yCm = 0.0f, zCm = 0.0f, yawDeg = 0.0f;
        double snrDb = 0.0, spkLagUs = 0.0;
        double itdL = 0.0, itdR = 0.0, acDiffCm = 0.0, acSumCm = 0.0;
        FrontResponses f6, lf;
    };
    std::vector<ScanCand> cands;
    rep.frames.reserve ((size_t) s.frames);

    const double safeAngle  = std::clamp (std::abs (spkHalfAngleDeg), 8.0, 55.0);
    const double safeDistCm = std::clamp (spkDistCm, 45.0, 500.0);
    const double sinHalf    = std::sin (safeAngle * kPi / 180.0);
    const double usPerDeg   = frontMeanItd / safeAngle;

    auto capMicro = [&] (double dtFromOpenSec, int ipsiCh, size_t& outSeg, size_t& outPk, std::vector<double> outEar[2]) -> bool
    {
        const double pred = (double) frontCaps[0].winL + (double) pre + dtFromOpenSec * fs * clkRatio;
        if (pred < (double) leadScan + 16.0 || pred + (double) scanN + 0.16 * fs >= (double) rec[0].size())
            return false;
        const size_t at = (size_t) std::llround (pred);
        outSeg = at - leadScan;
        const size_t segLen = scanN + (size_t) (0.28 * fs);
        for (int c = 0; c < 2; ++c)
            outEar[c] = deconvolveBand (rec[(size_t) c], outSeg, segLen, Sscan, fs, s.scanF1Hz, s.scanF2Hz,
                                        ! scanMicInv[c].empty() ? &scanMicInv[c] : nullptr);
        // Search +/- 8 ms around predicted arrival for ipsilateral direct peak
        const size_t sLo = leadScan > (size_t) (0.008 * fs) ? leadScan - (size_t) (0.008 * fs) : 0;
        const size_t sHi = std::min (outEar[ipsiCh].size(), leadScan + (size_t) (0.008 * fs));
        size_t pk = leadScan; double best = 0.0;
        for (size_t i = sLo; i < sHi; ++i)
            if (std::abs (outEar[ipsiCh][i]) > best) { best = std::abs (outEar[ipsiCh][i]); pk = i; }
        outPk = pk;
        return best > 1.0e-9;
    };

    // Stationary Opening + Closing Front webcam baseline so scan anchors sit strictly relative to Front (0, 0, 0, 0)
    float frontX0 = 0.0f, frontY0 = 0.0f, frontZ0 = 0.0f, frontYaw0 = 0.0f;
    if (! traj.empty())
    {
        double sx = 0.0, sy = 0.0, sz = 0.0, syw = 0.0;
        int nFrontPts = 0;
        const double o0 = s.openStartL(),  o1 = s.openStartR()  + s.anchorSweepSec;
        const double c0 = s.closeStartL(), c1 = s.closeStartR() + s.anchorSweepSec;
        for (const auto& pt : traj)
        {
            if (! pt.seen) continue;
            if ((pt.tSec >= o0 && pt.tSec <= o1) || (pt.tSec >= c0 && pt.tSec <= c1))
            {
                sx += pt.xCm; sy += pt.yCm; sz += pt.zCm; syw += pt.yawDeg;
                ++nFrontPts;
            }
        }
        if (nFrontPts >= 2)
        {
            const double inv = 1.0 / (double) nFrontPts;
            frontX0   = (float) (sx  * inv);
            frontY0   = (float) (sy  * inv);
            frontZ0   = (float) (sz  * inv);
            frontYaw0 = (float) (syw * inv);
        }
    }

    for (int m = 0; m < s.frames; ++m)
    {
        if (cancelled()) return rep;
        ScanFrameStat st;
        st.frameIdx = m;

        const double tL = s.scanStartL (m);
        const double tR = s.scanStartR (m);
        bool haveTraj = false;
        float mxX = 0.0f, mxY = 0.0f, mxZ = 0.0f, mxYaw = 0.0f;
        if (! traj.empty())
        {
            double sumX = 0, sumY = 0, sumZ = 0, sumYaw = 0;
            float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f;
            float minZ = 1e9f, maxZ = -1e9f, minYaw = 1e9f, maxYaw = -1e9f;
            int totalN = 0, seenN = 0;
            const double w0 = tL - 0.04, w1 = tR + s.scanSweepSec + 0.04;
            for (const auto& pt : traj)
            {
                if (pt.tSec < w0 || pt.tSec > w1) continue;
                ++totalN;
                if (! pt.seen) continue;
                ++seenN;
                sumX += pt.xCm; sumY += pt.yCm; sumZ += pt.zCm; sumYaw += pt.yawDeg;
                minX = std::min (minX, pt.xCm); maxX = std::max (maxX, pt.xCm);
                minY = std::min (minY, pt.yCm); maxY = std::max (maxY, pt.yCm);
                minZ = std::min (minZ, pt.zCm); maxZ = std::max (maxZ, pt.zCm);
                minYaw = std::min (minYaw, pt.yawDeg); maxYaw = std::max (maxYaw, pt.yawDeg);
            }
            if (totalN == 0 || seenN < 2 || (double) seenN / (double) totalN < 0.75)
            {
                st.motionRejected = true;
                ++rep.framesMotionRejected;
                rep.frames.push_back (st);
                continue;
            }
            const float spanX = maxX - minX, spanY = maxY - minY, spanZ = maxZ - minZ, spanYaw = maxYaw - minYaw;
            mxX   = std::clamp ((float) (sumX   / seenN) - frontX0,   -60.0f, 60.0f);
            mxY   = std::clamp ((float) (sumY   / seenN) - frontY0,   -35.0f, 35.0f);
            mxZ   = std::clamp ((float) (sumZ   / seenN) - frontZ0,   -60.0f, 90.0f);
            mxYaw = std::clamp ((float) (sumYaw / seenN) - frontYaw0, -45.0f, 45.0f);
            st.xCm = mxX; st.yCm = mxY; st.zCm = mxZ; st.yawDeg = mxYaw;
            // Doppler / L-R displacement gate (v1.9.0 field-tuned on live 45s human scans: 13->17 & 7->10 valid frames)
            if (spanX > 4.5f || spanY > 3.8f || spanZ > 5.5f || spanYaw > 9.0f)
            {
                st.motionRejected = true;
                ++rep.framesMotionRejected;
                rep.frames.push_back (st);
                continue;
            }
            haveTraj = true;
        }

        size_t segL = 0, pkL = 0, segR = 0, pkR = 0;
        std::vector<double> earL[2], earR[2];
        if (! capMicro (tL - t0, 0, segL, pkL, earL) || ! capMicro (tR - t0, 1, segR, pkR, earR))
        {
            st.snrRejected = true;
            ++rep.framesSnrRejected;
            rep.frames.push_back (st);
            continue;
        }
        const size_t sl = pkL >= (size_t) pre ? pkL - (size_t) pre : 0;
        const size_t sr = pkR >= (size_t) pre ? pkR - (size_t) pre : 0;
        // Harmonic-free pre-arrival noise window [-52 ms, -32 ms] (2nd harmonic is at -70 ms, 3rd at -110 ms)
        const double sigL = engDb (earL[0], sl, sl + (size_t) (pre + win6));
        const double sigR = engDb (earR[1], sr, sr + (size_t) (pre + win6));
        const size_t nLoL = pkL > (size_t) (0.052 * fs) ? pkL - (size_t) (0.052 * fs) : 0;
        const size_t nHiL = pkL > (size_t) (0.032 * fs) ? pkL - (size_t) (0.032 * fs) : 1;
        const size_t nLoR = pkR > (size_t) (0.052 * fs) ? pkR - (size_t) (0.052 * fs) : 0;
        const size_t nHiR = pkR > (size_t) (0.032 * fs) ? pkR - (size_t) (0.032 * fs) : 1;
        const double snrM = std::min (sigL - engDb (earL[0], nLoL, nHiL), sigR - engDb (earR[1], nLoR, nHiR));
        st.snrDb = snrM;
        if (snrM < 22.0)
        {
            st.snrRejected = true;
            ++rep.framesSnrRejected;
            rep.frames.push_back (st);
            continue;
        }

        const double gl = 1.0 / std::max (1e-12, std::abs (earL[0][pkL]));
        ScanCand cand;
        cand.frameIdx = m;
        cand.snrDb    = snrM;
        cand.f6.h = { windowIR (earL[0], (long) sl, gl, fs, 6.0, taps),
                      windowIR (earL[1], (long) sl, gl, fs, 6.0, taps),
                      windowIR (earR[0], (long) sr, gl, fs, 6.0, taps),
                      windowIR (earR[1], (long) sr, gl, fs, 6.0, taps) };
        cand.lf.h = { windowIR (earL[0], (long) sl, gl, fs, kLongWindowMs, longTaps),
                      windowIR (earL[1], (long) sl, gl, fs, kLongWindowMs, longTaps),
                      windowIR (earR[0], (long) sr, gl, fs, kLongWindowMs, longTaps),
                      windowIR (earR[1], (long) sr, gl, fs, kLongWindowMs, longTaps) };
        const double winLm = (double) (segL + sl), winRm = (double) (segR + sr);
        const double d = winRm - winLm - (tR - tL) * fs * clkRatio;
        if (std::abs (d) > 0.004 * fs)
        {
            st.snrRejected = true;
            ++rep.framesSnrRejected;
            rep.frames.push_back (st);
            continue;
        }
        delayIR (cand.f6.h[2], d); delayIR (cand.f6.h[3], d);
        delayIR (cand.lf.h[2], d); delayIR (cand.lf.h[3], d);
        cand.spkLagUs = lagSamples (cand.f6.h[0], cand.f6.h[3], maxLag) / fs * 1.0e6;
        cand.itdL     = itdUs (cand.f6.h[0], cand.f6.h[1], fs);
        cand.itdR     = itdUs (cand.f6.h[3], cand.f6.h[2], fs);
        const double expectedWinLm = frontCaps[0].winL + (tL - t0) * fs * clkRatio;
        const double dLLSec = (winLm - expectedWinLm + lagSamples (frontCaps[0].f6.h[0], cand.f6.h[0], maxLag)) / fs;
        const double dRRSec = dLLSec + (cand.spkLagUs - frontLagUs) * 1.0e-6;
        const double dMeanLSec = dLLSec + 0.5 * (cand.itdL - frontItdL) * 1.0e-6;
        const double dMeanRSec = dRRSec + 0.5 * (cand.itdR - frontItdR) * 1.0e-6;
        cand.acDiffCm = 34300.0 * (dMeanLSec - dMeanRSec);
        cand.acSumCm  = -34300.0 * (dMeanLSec + dMeanRSec);

        if (! haveTraj)
        {
            // Acoustic fallback when external WAV has no webcam trajectory file
            const double dLagUs = cand.spkLagUs - frontLagUs;
            mxX   = (float) std::clamp (-dLagUs * 1.0e-6 * kSpeedOfSound * 100.0 / std::max (0.15, 2.0 * sinHalf), -40.0, 40.0);
            mxYaw = (float) std::clamp (((cand.itdL - cand.itdR) - frontItdDiff) / std::max (4.0, 2.0 * usPerDeg), -35.0, 35.0);
            mxZ   = (float) std::clamp (cand.acSumCm / std::max (0.5, 2.0 * std::cos (safeAngle * kPi / 180.0)), -40.0, 65.0);
            mxY   = 0.0f;
            st.xCm = mxX; st.yCm = mxY; st.zCm = mxZ; st.yawDeg = mxYaw;
        }
        cand.xCm = mxX; cand.yCm = mxY; cand.zCm = mxZ; cand.yawDeg = mxYaw;
        st.accepted = true;
        ++rep.framesAccepted;
        rep.frames.push_back (st);
        cands.push_back (std::move (cand));
    }

    // 4) Automatic speaker half-angle refinement from mean-centered lateral covariance + mirror polarity recovery + Woodworth ITD prior
    //    followed by pure-acoustic forward-pose ITD expansion triangulation for speaker distance:
    double useAngle = safeAngle;
    double useDist  = safeDistCm;
    const double angItd = woodworthAngleDegFromItdUs (frontMeanItd);
    const bool haveItdPrior = (frontMeanItd >= 100.0 && frontMeanItd <= 460.0);
    if (haveItdPrior)
    {
        useAngle             = std::clamp (angItd, 10.0, 52.0);
        rep.hasAutoGeometry  = true;
        rep.autoHalfAngleDeg = useAngle;
        rep.autoDistCm       = useDist;
    }
    if (! traj.empty() && cands.size() >= 10)
    {
        double meanX = 0.0, meanY = 0.0, minX = 1e9, maxX = -1e9;
        std::vector<double> yVals (cands.size(), 0.0);
        for (size_t i = 0; i < cands.size(); ++i)
        {
            minX = std::min (minX, (double) cands[i].xCm);
            maxX = std::max (maxX, (double) cands[i].xCm);
            yVals[i] = -(cands[i].spkLagUs - frontLagUs) * 1.0e-6 * kSpeedOfSound * 100.0;
            meanX += (double) cands[i].xCm;
            meanY += yVals[i];
        }
        meanX /= (double) cands.size();
        meanY /= (double) cands.size();
        double varX = 0.0, rawCov = 0.0;
        for (size_t i = 0; i < cands.size(); ++i)
        {
            const double dx = (double) cands[i].xCm - meanX;
            const double dy = yVals[i] - meanY;
            varX   += dx * dx;
            rawCov += dx * dy;
        }
        if ((maxX - minX) >= 14.0 && varX >= 120.0)
        {
            // Recover left-right inverted anchors on pre-mirrored webcams BEFORE applying 3D yaw ear-pivot correction
            if (rawCov < -0.20 * varX)
            {
                rep.mirrorFlipped = true;
                for (auto& c : cands) { c.xCm = -c.xCm; c.yawDeg = -c.yawDeg; }
                for (auto& f : rep.frames) if (f.accepted) { f.xCm = -f.xCm; f.yawDeg = -f.yawDeg; }
                meanX = -meanX;
            }
            // Exact 3D ear-pivot yaw correction: turning head RIGHT (+yaw) moves L ear forward and R ear back by
            // a*sin(yaw)*cos(theta), shifting ipsilateral yLag = dLL - dRR by -2*a*sin(yaw)*cos(theta).
            const double cosInit = std::cos (std::clamp (haveItdPrior ? angItd : useAngle, 15.0, 42.0) * kPi / 180.0);
            meanY = 0.0;
            for (size_t i = 0; i < cands.size(); ++i)
            {
                yVals[i] += 2.0 * 8.9 * std::sin ((double) cands[i].yawDeg * kPi / 180.0) * cosInit;
                meanY += yVals[i];
            }
            meanY /= (double) cands.size();
            double varY = 0.0, covXY = 0.0;
            for (size_t i = 0; i < cands.size(); ++i)
            {
                const double dx = (double) cands[i].xCm - meanX;
                const double dy = yVals[i] - meanY;
                varY  += dy * dy;
                covXY += dx * dy;
            }
            const double corrR  = covXY / std::sqrt (std::max (1.0e-12, varX * varY));
            // Ipsilateral ears sit +-8.9 cm from head center, reducing d(L->L)-d(R->R) slope by ~8.9/dist vs head-center angle
            const double sinEst = std::clamp (covXY / (2.0 * varX) + 8.9 / std::max (45.0, useDist),
                                              std::sin (10.0 * kPi / 180.0), std::sin (52.0 * kPi / 180.0));
            const double angLat = std::asin (sinEst) * (180.0 / kPi);
            const bool rockSolid = ((maxX - minX) >= 18.0 && corrR >= 0.94);
            const double maxItdDiff = rockSolid ? 16.0 : 10.0;
            if ((maxX - minX) >= 18.0 && corrR >= 0.85 && (! haveItdPrior || std::abs (angLat - angItd) <= maxItdDiff))
            {
                useAngle             = std::clamp ((rockSolid || ! haveItdPrior) ? angLat : (0.70 * angLat + 0.30 * angItd), 10.0, 52.0);
                rep.hasAutoGeometry  = true;
                rep.autoHalfAngleDeg = useAngle;
                rep.autoDistCm       = useDist;
            }
        }
    }
    // Purely acoustic exact closed-form forward-pose ITD expansion distance triangulation across centered, symmetric forward frames
    // d0 = (0.5*acSumCm) / (1 - sinA/sinFwd) — zero small-angle bias + 40-1 both-ear +8 us expansion guard + Fisher leverage weight
    if (haveItdPrior && frontMeanItd >= 100.0)
    {
        const double angRad = useAngle * kPi / 180.0;
        const double sinA = std::sin (angRad), cosA = std::cos (angRad), f0 = angRad + sinA;
        const double scanFrontItdL = frontMeanItd + 0.5 * frontItdDiff;
        const double scanFrontItdR = frontMeanItd - 0.5 * frontItdDiff;
        double wDistSum = 0.0, wSum = 0.0;
        for (const auto& c : cands)
        {
            const double dzCm = c.acSumCm  / (2.0 * std::max (0.5, cosA));
            const double dxCm = c.acDiffCm / (2.0 * std::max (0.15, sinA));
            const double meanI = 0.5 * (c.itdL + c.itdR);
            const double dItdDiff = std::abs ((c.itdL - c.itdR) - frontItdDiff);
            const double yawItdAllow = (std::abs (c.yawDeg) + std::abs (dxCm) * 0.4) * (frontMeanItd / std::max (12.0, useAngle));
            if (dzCm < 12.0 || dzCm > 65.0 || std::abs (dxCm) > 5.5 || std::abs (c.yawDeg) > 12.0 || dItdDiff > 145.0
                || c.itdL <= scanFrontItdL + 8.0 - yawItdAllow || c.itdR <= scanFrontItdR + 8.0 - yawItdAllow)
                continue;
            const double dMeanItd = meanI - frontMeanItd;
            if (c.itdL < 60.0 || c.itdR < 60.0 || dMeanItd <= std::max (8.0, 0.03 * frontMeanItd) || meanI > frontMeanItd * 1.85)
                continue;
            const double targetF = f0 * (meanI / frontMeanItd);
            double lo = useAngle, hi = 75.0;
            for (int it = 0; it < 24; ++it)
            {
                const double m = 0.5 * (lo + hi), mr = m * kPi / 180.0;
                (mr + std::sin (mr) < targetF ? lo : hi) = m;
            }
            const double sinFwd = std::sin (0.5 * (lo + hi) * kPi / 180.0);
            const double denom  = 1.0 - sinA / std::max (1.0e-4, sinFwd);
            if (denom > 1.0e-3)
            {
                const double dEst = (0.5 * c.acSumCm) / denom;
                if (dEst >= 55.0 && dEst <= 360.0)
                {
                    const double w = dMeanItd * dMeanItd;
                    wDistSum += w * dEst;
                    wSum     += w;
                }
            }
        }
        if (wSum > 0.0)
        {
            useDist             = std::clamp (wDistSum / wSum, 55.0, 360.0);
            rep.autoDistCm      = useDist;
            rep.hasAutoDist     = true;
            rep.hasAutoGeometry = true;
        }
    }

    // 5) 4D greedy farthest-point distillation (up to 24 well-spaced anchors) + near-duplicate SNR averaging
    auto poseLike4D = [] (double ax, double ay, double az, double ayaw, double bx, double by, double bz, double byaw) noexcept
    {
        const double d2 = ((ax - bx) / 9.0) * ((ax - bx) / 9.0) + ((ay - by) / 11.0) * ((ay - by) / 11.0)
                        + ((az - bz) / 18.0) * ((az - bz) / 18.0) + ((ayaw - byaw) / 20.0) * ((ayaw - byaw) / 20.0);
        const double r = std::sqrt (3.0 * d2);
        return (1.0 + r) * std::exp (-r);
    };

    struct DistilledAnchor
    {
        float xCm = 0.0f, yCm = 0.0f, zCm = 0.0f, yawDeg = 0.0f;
        int   count = 1;
        FrontResponses f6, lf;
    };
    std::vector<DistilledAnchor> anchors;
    std::vector<bool> used (cands.size(), false);
    // Mark frames sitting inside the Front sweet-spot bubble as used (already covered by stationary Front)
    for (size_t i = 0; i < cands.size(); ++i)
        if (poseLike4D (cands[i].xCm, cands[i].yCm, cands[i].zCm, cands[i].yawDeg, 0.0, 0.0, 0.0, 0.0) >= 0.968)
            used[i] = true;

    constexpr size_t kMaxScanAnchors = 24;
    while (anchors.size() < kMaxScanAnchors)
    {
        size_t bestIdx = SIZE_MAX;
        double minMaxLike = 2.0;   // lowest max-similarity to existing anchors == farthest point in 4D!
        for (size_t i = 0; i < cands.size(); ++i)
        {
            if (used[i]) continue;
            double ml = poseLike4D (cands[i].xCm, cands[i].yCm, cands[i].zCm, cands[i].yawDeg, 0.0, 0.0, 0.0, 0.0);
            for (const auto& a : anchors)
                ml = std::max (ml, poseLike4D (cands[i].xCm, cands[i].yCm, cands[i].zCm, cands[i].yawDeg, a.xCm, a.yCm, a.zCm, a.yawDeg));
            if (ml < 0.968 && ml < minMaxLike)
            {
                minMaxLike = ml;
                bestIdx = i;
            }
        }
        if (bestIdx == SIZE_MAX) break;
        used[bestIdx] = true;
        DistilledAnchor da;
        da.xCm = cands[bestIdx].xCm; da.yCm = cands[bestIdx].yCm;
        da.zCm = cands[bestIdx].zCm; da.yawDeg = cands[bestIdx].yawDeg;
        da.f6  = cands[bestIdx].f6;  da.lf     = cands[bestIdx].lf;
        anchors.push_back (std::move (da));
    }
    // Coherently merge any remaining near-duplicate frames into their closest anchor for extra SNR
    for (size_t i = 0; i < cands.size(); ++i)
    {
        if (used[i] || anchors.empty()) continue;
        size_t bestA = 0; double bestL = -1.0;
        for (size_t j = 0; j < anchors.size(); ++j)
        {
            const double L = poseLike4D (cands[i].xCm, cands[i].yCm, cands[i].zCm, cands[i].yawDeg,
                                         anchors[j].xCm, anchors[j].yCm, anchors[j].zCm, anchors[j].yawDeg);
            if (L > bestL) { bestL = L; bestA = j; }
        }
        if (bestL >= 0.968)
        {
            auto& dst = anchors[bestA];
            const double wNew = 1.0 / double (dst.count + 1);
            const double wOld = 1.0 - wNew;
            dst.xCm    = (float) (wOld * dst.xCm    + wNew * cands[i].xCm);
            dst.yCm    = (float) (wOld * dst.yCm    + wNew * cands[i].yCm);
            dst.zCm    = (float) (wOld * dst.zCm    + wNew * cands[i].zCm);
            dst.yawDeg = (float) (wOld * dst.yawDeg + wNew * cands[i].yawDeg);
            for (size_t q = 0; q < 4; ++q)
            {
                for (size_t n = 0; n < dst.f6.h[q].size(); ++n)
                    dst.f6.h[q][n] = (float) (wOld * dst.f6.h[q][n] + wNew * cands[i].f6.h[q][n]);
                for (size_t n = 0; n < dst.lf.h[q].size(); ++n)
                    dst.lf.h[q][n] = (float) (wOld * dst.lf.h[q][n] + wNew * cands[i].lf.h[q][n]);
            }
            ++dst.count;
            if ((size_t) cands[i].frameIdx < rep.frames.size())
                rep.frames[(size_t) cands[i].frameIdx].dupMerged = true;
        }
    }

    // Full-band (20 Hz-20 kHz) delay-centered Front average for <185 Hz bass completion of 90 Hz-16 kHz micro-sweeps
    FrontResponses frontMeanF6, frontMeanLf;
    for (size_t q = 0; q < 4; ++q)
    {
        frontMeanF6.h[q].resize ((size_t) taps, 0.0f);
        frontMeanLf.h[q].resize ((size_t) longTaps, 0.0f);
        for (int i = 0; i < taps; ++i)
            frontMeanF6.h[q][(size_t) i] = 0.5f * (frontCaps[0].f6.h[q][(size_t) i] + frontCaps[1].f6.h[q][(size_t) i]);
        for (int i = 0; i < longTaps; ++i)
            frontMeanLf.h[q][(size_t) i] = 0.5f * (frontCaps[0].lf.h[q][(size_t) i] + frontCaps[1].lf.h[q][(size_t) i]);
    }
    auto spliceBassFromFront = [fs] (FrontResponses& micro, const FrontResponses& fullFront)
    {
        const size_t len = micro.h[0].size();
        if (len == 0 || fullFront.h[0].size() != len) return;
        size_t Nfft = 1;
        while (Nfft < len * 2) Nfft <<= 1;
        const double binHz = fs / (double) Nfft;
        for (size_t q = 0; q < 4; ++q)
        {
            std::vector<cd> A (Nfft, 0.0), B (Nfft, 0.0);
            for (size_t i = 0; i < len; ++i) { A[i] = micro.h[q][i]; B[i] = fullFront.h[q][i]; }
            fft (A, false);
            fft (B, false);
            double eA = 0.0, eB = 0.0;
            for (size_t k = 1; k <= Nfft / 2; ++k)
            {
                const double fk = (double) k * binHz;
                if (fk >= 220.0 && fk <= 600.0) { eA += std::norm (A[k]); eB += std::norm (B[k]); }
            }
            const double gScale = (eB > 1e-20 && eA > 1e-20) ? std::clamp (std::sqrt (eA / eB), 0.5, 2.0) : 1.0;
            A[0] = B[0] * gScale;
            for (size_t k = 1; k < Nfft / 2; ++k)
            {
                const double wHi = octaveRamp ((double) k * binHz, 110.0, 185.0);
                A[k] = (1.0 - wHi) * (B[k] * gScale) + wHi * A[k];
                A[Nfft - k] = std::conj (A[k]);
            }
            fft (A, true);
            for (size_t i = 0; i < len; ++i)
                micro.h[q][i] = (float) A[i].real();
        }
    };

    // 6) Fit delay-normalized 150 ms XTPM pose spectra AND extract 3D spatial room maps (XTCE, BEFORE bass splice!)
    std::vector<double> scanFrontMidRef, scanFrontStRef;
    RoomEqPoseMap scanFrontRoomMap;
    const std::vector<FrontResponses> scanFrontLong { frontCaps[0].lf, frontCaps[1].lf };
    const bool hasScanFrontRoom = extractRoomEqPoseMap (scanFrontLong, fs, 0u, 0.0f, 0.0f, 0.0f, 28.0f,
                                                        scanFrontRoomMap, nullptr, nullptr, &scanFrontMidRef, &scanFrontStRef);

    std::vector<CachedPoseSpectrum> poseSpectra (anchors.size());
    std::vector<bool> poseOk (anchors.size(), false);
    std::vector<RoomEqPoseMap> scanRoomMaps (anchors.size());
    std::vector<bool> roomMapOk (anchors.size(), false);
    auto fitOneAnchor = [&] (size_t idx)
    {
        if (cancel != nullptr && cancel->load()) return;
        DistilledAnchor da = anchors[idx];
        // 1) Apply SpeakerWavefrontTracker near-speaker low-band alignment FIRST so coherent pMid matches live playback!
        const double lag = std::clamp (headDelaySeconds (da.xCm, da.zCm, useDist, useAngle),
                                       -kLowAlignMaxUs * 1.0e-6, kLowAlignMaxUs * 1.0e-6);
        const bool rightIsNear = lag > 0.0;
        for (auto* h : { rightIsNear ? &da.f6.h[2] : &da.f6.h[0], rightIsNear ? &da.f6.h[3] : &da.f6.h[1],
                         rightIsNear ? &da.lf.h[2] : &da.lf.h[0], rightIsNear ? &da.lf.h[3] : &da.lf.h[1] })
            delayLowIR (*h, std::abs (lag), fs);
        // 2) Capture wavefront-aligned 130-534 Hz 3D room response BEFORE spliceBassFromFront overwrites 110-185 Hz!
        if (hasScanFrontRoom)
        {
            const float d3 = std::sqrt (da.xCm * da.xCm + da.yCm * da.yCm + da.zCm * da.zCm);
            if (d3 >= 4.0f)
            {
                std::vector<FrontResponses> alignedLf { da.lf };
                RoomEqPoseMap rm;
                if (extractRoomEqPoseMap (alignedLf, fs, 16u + (uint32_t) idx, da.xCm, da.yCm, da.zCm, 130.0f,
                                          rm, &scanFrontMidRef, &scanFrontStRef))
                {
                    scanRoomMaps[idx] = std::move (rm);
                    roomMapOk[idx]    = true;
                }
            }
        }
        // 3) Splice full-band Front bass (<110-185 Hz) for 8192-tap XTC solver
        spliceBassFromFront (da.f6, frontMeanF6);
        spliceBassFromFront (da.lf, frontMeanLf);
        std::vector<FrontResponses> f6v { da.f6 }, lfv { da.lf };
        auto fit = precomputeDefaultFine (f6v, lfv, fs, true);
        if (! fit.hL.empty() && fit.hL.size() == fit.hR.size() && fit.binHz > 0.0)
        {
            CachedPoseSpectrum cp;
            cp.kind     = 16u + (uint32_t) idx;   // xtc::dyn::kPoseScanBase + idx
            cp.xCm      = da.xCm;
            cp.yCm      = da.yCm;
            cp.zCm      = da.zCm;
            cp.yawDeg   = da.yawDeg;
            cp.truePose = true;
            cp.binHz    = fit.binHz;
            cp.hL       = std::move (fit.hL);
            cp.hR       = std::move (fit.hR);
            poseSpectra[idx] = std::move (cp);
            poseOk[idx] = true;
        }
    };
    const size_t nThreads = std::min<size_t> (4, std::max<size_t> (1, anchors.size()));
    std::atomic<size_t> nextIdx { 0 };
    std::vector<std::future<void>> workers;
    for (size_t t = 0; t < nThreads; ++t)
        workers.push_back (std::async (std::launch::async, [&] ()
        {
            for (;;)
            {
                const size_t i = nextIdx.fetch_add (1);
                if (i >= anchors.size()) break;
                fitOneAnchor (i);
            }
        }));
    for (auto& w : workers) w.get();
    if (cancelled()) return rep;

    // 7) Assemble ready-to-save RawFile (2 full-band Front sittings + up to 24 dense 4D scan anchors in XTPM v3)
    outRaw.version          = 2u;
    outRaw.fs               = (uint32_t) std::lround (fs);
    outRaw.taps             = (uint32_t) taps;
    outRaw.longTaps         = (uint32_t) longTaps;
    outRaw.poseHalfAngleDeg = useAngle;
    outRaw.poseDistCm       = useDist;
    outRaw.hasPoseGeometry  = true;
    outRaw.hasAutoGeometry  = rep.hasAutoGeometry;
    outRaw.autoHalfAngleDeg = rep.autoHalfAngleDeg;
    outRaw.autoDistCm       = rep.autoDistCm;
    if (micCal != nullptr && micCal->anyValid())
    {
        outRaw.micCalMask  = micCal->mask();
        outRaw.micCalHashL = micCal->hashL();
        outRaw.micCalHashR = micCal->hashR();
    }

    const char* frontNames[2] = { "MyEars-1", "MyEars-5" };
    for (int f = 0; f < 2; ++f)
    {
        RawSubject q;
        q.name     = frontNames[f];
        q.priority = 1.0f;
        q.az       = { (float) useAngle, (float) -useAngle };
        q.l        = { frontCaps[f].f6.h[0], frontCaps[f].f6.h[2] };
        q.r        = { frontCaps[f].f6.h[1], frontCaps[f].f6.h[3] };
        outRaw.subjects.push_back (std::move (q));
        outRaw.longFront.push_back (frontCaps[f].lf);
    }
    for (size_t i = 0; i < poseSpectra.size(); ++i)
        if (poseOk[i])
            outRaw.cachedPoses.push_back (std::move (poseSpectra[i]));
    if (hasScanFrontRoom)
    {
        outRaw.roomEqPoses.push_back (std::move (scanFrontRoomMap));
        for (size_t i = 0; i < scanRoomMaps.size() && outRaw.roomEqPoses.size() < 32u; ++i)
            if (roomMapOk[i])
                outRaw.roomEqPoses.push_back (std::move (scanRoomMaps[i]));
    }

    rep.anchorsSaved = (int) outRaw.cachedPoses.size();
    rep.ok = true;
    std::string txt = format ("45초 3D 연속 공간 스캔 완료 (%.0f Hz, 시계 %+.0f ppm, 정면 신호 대 잡음 %.0f dB)\n",
                              fs, rep.clockPpm, rep.frontSnrDb);
    if (rep.swapped)
        txt += "왼쪽과 오른쪽 마이크 채널이 바뀌어 있어서 바로잡았어요.\n";
    txt += format ("  수집 프레임     유효 %d / %d개 (움직임 빠름 제외 %d개 · 잡음 제외 %d개)\n",
                   rep.framesAccepted, rep.framesTotal, rep.framesMotionRejected, rep.framesSnrRejected);
    txt += format ("  3D 필터 맵      정면 2회 + 고밀도 4D 앵커 %d개 (총 %d개 공간 자세)\n",
                   rep.anchorsSaved, 1 + rep.anchorsSaved);
    if (rep.hasAutoGeometry)
        txt += format ("  스피커 자동 추정 반각 %.1f°\n", rep.autoHalfAngleDeg);
    if (rep.anchorsSaved >= 8)
        txt += "판정: 좋음 · 고밀도 3D 공간 맵이 완성되었어요. 아래에서 미리 들어보거나 바로 적용해 보세요.\n";
    else if (rep.anchorsSaved >= 3)
        txt += "판정: 보통 · 3D 앵커가 일부만 수집되었어요. 다음에는 조금 더 천천히 넓은 범위를 움직여 주세요.\n";
    else
        txt += "판정: 정면 기준만 수집 · 스캔 중 움직임이 너무 빨랐거나 웹캠 추적이 끊겼어요. 정면 필터는 정상이에요.\n";
    rep.summaryText = std::move (txt);
    return rep;
}
} // namespace xtc::meas
