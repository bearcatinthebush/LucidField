// Personal in-ear measurement: the measurement sequence (sweeps, beeps, spoken prompts), WAV files,
// the analysis of a recording (sweeps -> windowed speaker-to-ear impulse responses) and the "my ears"
// XTCH file. Shared by the plugin panel and tools/xtc_measure. Plain C++ (no JUCE, no windows.h).
#pragma once

#include "XtcDesign.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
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
    legacy5     = 0,   // Legacy 5-position cadence (3.0 s sweep / 1.5 s L-R gap / 7.0 s pause = 14.50 s period)
    tracking7   = 1,   // Head-tracking poses, 11.35 s each (2.4 s sweep / 1.15 s gap / 5.4 s pause): seven until 2026-12-24, eight since
    quickFront2 = 2,   // Fast 2-front stationary cadence (2.6 s sweep / 1.25 s gap / 4.2 s pause = 10.65 s period)
    liveVerify  = 3    // Read-only live active-XTC & head-tracking real-ear verification (2.2 s sweep / 8.0 s period)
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

    // The eighth pose: as the listener sits at the desk, 15 to 35 cm in front of the seat. A filter measured 8 cm in front
    // of the seat leaves 7 dB of separation 17-26 cm in front of it, 5 dB farther on; one measured there 10 to 11 dB (model
    // rooms, 250-1000 Hz; the ears of the user, another day: 9.5 against 7.5 dB). Going there takes longer than the small moves before.
    static constexpr int kDeskPose = 7;   // 0-based
    double deskPauseSec = 0.0;            // on top of the pause before it

    // poses = 7: recordings made before 2026-12-24
    static Sequence makeTracking7 (double waitSec = 15.0, int poses = 8)
    {
        Sequence s;
        s.protocol = Protocol::tracking7;
        s.positions = poses;
        s.deskPauseSec = 3.0;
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

    bool hasCustomSchedule() const
    {
        return positions > 0 && customStartL.size() == (size_t) positions && customStartR.size() == (size_t) positions;
    }
    double period() const { return 2 * sweepSec + gapLRSec + pauseSec; }
    double startL (int k) const
    {
        if (hasCustomSchedule() && k >= 0 && k < positions) return customStartL[(size_t) k];
        return wait + leadSec + k * period() + (k >= kDeskPose ? deskPauseSec : 0.0);
    }
    double startR (int k) const
    {
        if (hasCustomSchedule() && k >= 0 && k < positions) return customStartR[(size_t) k];
        return startL (k) + sweepSec + gapLRSec;
    }
    double length() const
    {
        if (hasCustomSchedule()) return customStartR.back() + sweepSec + tailSec;
        return wait + leadSec + positions * period() + (positions > kDeskPose ? deskPauseSec : 0.0) + tailSec;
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
// (k = 1 .. positions-1; [0] unused), end. Missing prompts fall back to beeps.
struct Prompt { std::vector<double> x; double fs = 0; };
struct Prompts { Prompt start, end; std::vector<Prompt> move; };

inline std::vector<double> makeSweep (double fs, double amp, double durSec = Sequence::sweep)
{
    const int n = (int) std::lround (durSec * fs);
    const double L = durSec / std::log (Sequence::f2 / Sequence::f1);
    std::vector<double> x ((size_t) n);
    const int fin = (int) (0.05 * fs), fout = (int) (0.01 * fs);
    for (int i = 0; i < n; ++i)
    {
        const double t = i / fs;
        double w = 1.0;
        if (i < fin) w = 0.5 - 0.5 * std::cos (kPi * i / fin);
        if (n - 1 - i < fout) w = 0.5 - 0.5 * std::cos (kPi * (n - 1 - i) / fout);
        x[(size_t) i] = amp * w * std::sin (2 * kPi * Sequence::f1 * L * (std::exp (t / L) - 1.0));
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
        const unsigned id = u32 (p), len = u32 (p + 4);
        if (std::memcmp (&b[p], "fmt ", 4) == 0)
        {
            fmt = u16 (p + 8); nch = u16 (p + 10); rate = u32 (p + 12); bits = u16 (p + 22);
            if (fmt == 0xFFFE && len >= 40) fmt = u16 (p + 8 + 24);   // sub-format GUID starts with the tag
        }
        else if (std::memcmp (&b[p], "data", 4) == 0) { dataPos = p + 8; dataLen = std::min<size_t> (len, b.size() - dataPos); }
        (void) id;
        p += 8 + len + (len & 1);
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
            if (fmt == 3) std::memcpy (&v, s, 4);
            else if (bits == 16) v = (float) (int16_t) (s[0] | (s[1] << 8)) / 32768.0f;
            else if (bits == 24) v = (float) ((int32_t) ((s[0] << 8) | (s[1] << 16) | ((unsigned) s[2] << 24)) >> 8) / 8388608.0f;
            else { int32_t x; std::memcpy (&x, s, 4); v = (float) (x / 2147483648.0); }
            ch[c][i] = v;
        }
    return true;
}

inline bool writeWav (const std::string& path, double fs, const std::vector<std::vector<float>>& ch)
{
    std::ofstream f (pathOf (path), std::ios::binary);
    if (! f) return false;
    const unsigned nch = (unsigned) ch.size(), frames = (unsigned) ch[0].size(), dataLen = frames * nch * 4;
    auto w32 = [&] (unsigned v) { f.write ((const char*) &v, 4); };
    auto w16 = [&] (unsigned v) { const uint16_t x = (uint16_t) v; f.write ((const char*) &x, 2); };
    f.write ("RIFF", 4); w32 (36 + dataLen); f.write ("WAVE", 4);
    f.write ("fmt ", 4); w32 (16); w16 (3); w16 (nch); w32 ((unsigned) fs); w32 ((unsigned) fs * nch * 4); w16 (nch * 4); w16 (32);
    f.write ("data", 4); w32 (dataLen);
    for (unsigned i = 0; i < frames; ++i)
        for (unsigned c = 0; c < nch; ++c) f.write ((const char*) &ch[c][i], 4);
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
inline std::vector<double> deconvolve (const std::vector<float>& rec, size_t from, size_t len, const std::vector<cd>& S, double fs)
{
    const size_t N = S.size();
    std::vector<cd> Y (N, 0.0);
    for (size_t i = 0; i < len && from + i < rec.size(); ++i) Y[i] = rec[from + i];
    fft (Y, false);
    double mx = 0; for (const auto& v : S) mx = std::max (mx, std::norm (v));
    for (size_t k = 0; k < N; ++k)
    {
        const double f = (double) std::min (k, N - k) * fs / (double) N;
        const double eps = (f < 15.0 || f > 21000.0 ? 1e-1 : 1e-5) * mx;
        Y[k] = Y[k] * std::conj (S[k]) / (std::norm (S[k]) + eps);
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

struct PositionResult
{
    std::vector<float> lFromL, rFromL, lFromR, rFromR;   // windowed IRs: <ear> from <speaker>
    std::array<std::vector<float>, 4> longIR;            // 150 ms windowed IRs: lFromL, rFromL, lFromR, rFromR
    double itdL = 0, itdR = 0, ildL = 0, ildR = 0, snr = 0, peakDb = 0;
    double spkLagUs = 0;   // right speaker at the right ear minus left speaker at the left ear (common time base)
    // Acoustically self-calibrated listener head pose relative to the Front center poses (1 & 5):
    float  estXCm    = 0.0f;   // + = shifted right, - = shifted left
    float  estZCm    = 0.0f;   // + = leaned forward toward speakers
    float  estYawDeg = 0.0f;   // + = turned head right, - = turned head left
    // Calibrated optical webcam pose captured simultaneously during this zone's sweeps (when webcam active):
    bool   hasCamPose   = false;
    float  camXCm       = 0.0f;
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

// cancel (optional): checked between the expensive steps; a cancelled analysis returns an error
inline Analysis analyze (std::vector<std::vector<float>> rec, double fs, const Sequence& s, double windowMs = 6.0,
                         const std::atomic<bool>* cancel = nullptr)
{
    Analysis a;
    a.protocol = s.protocol;
    a.fs = fs;
    if (rec.size() < 2) { a.error = "녹음이 스테레오(2채널)가 아닙니다. 녹음기가 스테레오로 녹음하는지 확인하세요."; return a; }
    {
        float maxRecPeak = 0.0f;
        for (size_t c = 0; c < 2; ++c)
            for (float v : rec[c])
                maxRecPeak = std::max (maxRecPeak, std::abs (v));
        if (! (maxRecPeak > 1.0e-7f))
        {
            a.error = "녹음에 소리가 거의 없습니다. 마이크 플러그가 녹음기에 꽂혔는지, 녹음기의 플러그인 파워가 켜졌는지 확인하세요.";
            return a;
        }
    }
    if (rec[0].size() < (size_t) ((s.startR (s.positions - 1) + s.sweepSec + 1.0 - s.startL (0)) * fs))
    { a.error = "녹음이 너무 짧습니다. 녹음을 측정음보다 먼저 켜고, \"끝났습니다\" 안내가 나온 뒤에 멈췄는지 확인하세요."; return a; }
    auto cancelled = [&] { if (cancel != nullptr && cancel->load()) { a.error = "분석을 멈췄습니다."; return true; } return false; };
    const auto sweep = makeSweep (fs, 1.0, s.sweepSec);
    const size_t sweepN = sweep.size();

    // 1) find every sweep: matched deconvolution over the whole recording, in overlapping chunks
    size_t N = 1; while (N < (size_t) (16.0 * fs) + sweepN) N <<= 1;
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
    { a.error = "녹음에 소리가 거의 없습니다. 마이크 플러그가 녹음기에 꽂혔는지, 녹음기의 플러그인 파워가 켜졌는지 확인하세요."; return a; }
    std::vector<size_t> peaks;
    for (size_t i = 0; i < env.size(); ++i)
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
    if (first == SIZE_MAX)
    {
        a.error = "녹음에서 측정음 " + std::to_string (sched.size()) + "개를 모두 찾지 못했습니다(찾은 소리 " + std::to_string (peaks.size())
                + "개). 녹음이 측정 전에 시작해서 측정이 끝난 뒤에 멈췄는지, 측정 위치 수가 같은지 확인하세요.";
        return a;
    }

    // 2) per sweep: precise IR of both ears
    const double needMs = std::max (10.7, kPreMs + windowMs + 0.1);
    a.taps = 1; while (a.taps < (int) std::lround (needMs * 1e-3 * fs)) a.taps <<= 1;
    a.longTaps = 1; while (a.longTaps < (int) std::lround ((kPreMs + kLongWindowMs + 2.5) * 1e-3 * fs)) a.longTaps <<= 1;
    const int pre = (int) std::lround (kPreMs * 1e-3 * fs), win = (int) std::lround (windowMs * 1e-3 * fs);
    size_t Ns = 1; while (Ns < sweepN + (size_t) (1.5 * fs)) Ns <<= 1;
    const auto Ss = spectrum (sweep, Ns);
    const size_t lead = (size_t) (0.3 * fs);
    if (first < lead + (size_t) (0.02 * fs))
    { a.error = "녹음이 첫 측정음과 거의 동시에 시작했습니다. 녹음을 측정음보다 먼저 켜고 다시 측정하세요."; return a; }

    struct Raw { std::vector<double> ear[2]; size_t peak[2]; double level = 0; size_t seg = 0; };   // seg: IR index 0 in the recording
    auto measure = [&] (double schedT) -> Raw
    {
        const double want = (double) first + (schedT - sched[0]) * fs;
        size_t at = (size_t) std::max (0.0, want);
        for (size_t p : peaks) if (std::abs ((double) p - want) < 0.12 * fs) { at = p; break; }
        Raw r;
        r.seg = at - lead;
        for (int c = 0; c < 2; ++c)
        {
            // recording level while this sweep plays (bumps before the start do not count)
            for (size_t i = at > lead ? at - lead : 0; i < at + sweepN + (size_t) (1.0 * fs) && i < rec[(size_t) c].size(); ++i)
                r.level = std::max (r.level, (double) std::abs (rec[(size_t) c][i]));
            r.ear[c] = deconvolve (rec[(size_t) c], at - lead, sweepN + (size_t) (1.0 * fs), Ss, fs);
            size_t pk = lead; double m = 0;
            for (size_t i = lead - (size_t) (0.01 * fs); i < lead + (size_t) (0.01 * fs); ++i)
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
    auto energyDb = [&] (const std::vector<double>& h, size_t from, size_t to)
    {
        double e = 0; for (size_t i = from; i < to && i < h.size(); ++i) e += h[i] * h[i];
        return 10.0 * std::log10 (e / std::max<size_t> (1, to - from) + 1e-30);
    };

    // channel check on the first left-speaker sweep: the left ear must hear it first and loudest
    {
        const auto r = measure (sched[0]);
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
        return "스피커 출력이 측정 도중 잠깐 끊겼습니다(" + std::to_string (zoneIdx + 1) + "구역 "
             + (spkIdx == 0 ? "좌" : "우") + ", 약 "
             + std::to_string ((int) std::lround (fLo)) + "~" + std::to_string ((int) std::lround (fHi))
             + " Hz 구간 무음). 출력 장치(HDMI/eARC/DAC) 연결을 확인한 뒤 다시 측정하세요.";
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
        const auto rl = measure (s.startL (k)), rr = measure (s.startR (k));
        if (! checkSweepContinuity (k, 0, rl, spkBandPsd[0][(size_t) k], a.error)) return a;
        if (! checkSweepContinuity (k, 1, rr, spkBandPsd[1][(size_t) k], a.error)) return a;
        // window both ears from the ipsilateral direct sound (keeps the interaural delay)
        const size_t sl = rl.peak[0] - (size_t) pre, sr = rr.peak[1] - (size_t) pre;
        // one level for both speakers (the left sweep's): the speaker level difference stays in the
        // file. Each ear's own ratio (right speaker / left speaker at that ear) is then free of the
        // microphone, which the per-ear design relies on. (Until 2026-12-17 each speaker was scaled
        // by its own ipsilateral peak, which mixed the two microphones' sensitivities into it.)
        const double gl = 1.0 / std::max (1e-12, std::abs (rl.ear[0][rl.peak[0]]));
        pr.lFromL = cut (rl.ear[0], sl, gl); pr.rFromL = cut (rl.ear[1], sl, gl);
        pr.lFromR = cut (rr.ear[0], sr, gl); pr.rFromR = cut (rr.ear[1], sr, gl);
        pr.longIR = { cutLong (rl.ear[0], sl, gl), cutLong (rl.ear[1], sl, gl),
                      cutLong (rr.ear[0], sr, gl), cutLong (rr.ear[1], sr, gl) };
        winL.push_back ((double) (rl.seg + sl));
        winR.push_back ((double) (rr.seg + sr));
        pr.itdL = itdUs (pr.lFromL, pr.rFromL, fs);
        pr.itdR = itdUs (pr.rFromR, pr.lFromR, fs);
        pr.ildL = energyDb (rl.ear[1], sl, sl + (size_t) (pre + win)) - energyDb (rl.ear[0], sl, sl + (size_t) (pre + win));
        pr.ildR = energyDb (rr.ear[0], sr, sr + (size_t) (pre + win)) - energyDb (rr.ear[1], sr, sr + (size_t) (pre + win));
        const double sig = energyDb (rl.ear[0], sl, sl + (size_t) (pre + win));
        const double noise = energyDb (rl.ear[0], rl.peak[0] - (size_t) (0.25 * fs), rl.peak[0] - (size_t) (0.05 * fs));
        pr.snr = sig - noise;
        pr.peakDb = 20.0 * std::log10 (std::max (rl.level, rr.level) + 1e-12);
        a.pos.push_back (std::move (pr));
    }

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
                for (int k = 0; k < s.positions; ++k) vals.push_back (spkBandPsd[spk][(size_t) k][b]);
                spkMed[b] = medianOf (std::move (vals));
            }
            for (int k = 0; k < s.positions; ++k)
            {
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
                if (anyDrop)
                {
                    a.error = makeDropoutMsg (k, spk, failLo, failHi);
                    return a;
                }
            }
        }
    }

    // 3) both speakers on one time base. The recorder runs on its own clock (tens of ppm off the PC's:
    //    40 ppm moves the right-speaker sweep, 4.5 s after the left one, by 180 us). The clock ratio
    //    comes from the left and right sweeps at positions 1 and 5 (the same front posture, 54 s
    //    apart; the mean of both speakers hardly moves with a sideways shift of the head). The
    //    right-speaker IRs are then moved onto the left sweep's time base.
    if (s.positions >= 2)
    {
        const size_t k0 = 0, k1 = s.positions >= 5 ? 4 : (size_t) s.positions - 1;
        const double maxLag = 0.002 * fs;
        const double dL = winL[k1] - winL[k0] + lagSamples (a.pos[k0].lFromL, a.pos[k1].lFromL, maxLag);
        const double dR = winR[k1] - winR[k0] + lagSamples (a.pos[k0].rFromR, a.pos[k1].rFromR, maxLag);
        const double ratio = 0.5 * (dL + dR) / ((s.startL ((int) k1) - s.startL ((int) k0)) * fs);
        if (std::abs (ratio - 1.0) < 1e-3)   // anything larger is not a clock (a broken recording)
        {
            a.clockPpm = (ratio - 1.0) * 1e6;
            for (size_t k = 0; k < a.pos.size(); ++k)
            {
                const double d = winR[k] - winL[k] - (s.startR ((int) k) - s.startL ((int) k)) * fs * ratio;
                delayIR (a.pos[k].lFromR, d);
                delayIR (a.pos[k].rFromR, d);
                delayIR (a.pos[k].longIR[2], d);
                delayIR (a.pos[k].longIR[3], d);
                // arrival difference of the two direct sounds, from the whole ipsilateral responses (the
                // peaks alone can pick different lobes of a double peak: 0.3 ms off for one SADIE head)
                a.pos[k].spkLagUs = lagSamples (a.pos[k].lFromL, a.pos[k].rFromR, maxLag) / fs * 1e6;
            }
            a.commonTime = true;

            // 3b) Acoustically self-calibrate every position's physical (xCm, zCm, yawDeg) from 4-path arrival times
            const double frontLagUs  = 0.5 * (a.pos[k0].spkLagUs + a.pos[k1].spkLagUs);
            const double frontItdL   = 0.5 * (a.pos[k0].itdL     + a.pos[k1].itdL);
            const double frontItdR   = 0.5 * (a.pos[k0].itdR     + a.pos[k1].itdR);
            const double frontMeanItd= std::clamp (0.5 * (frontItdL + frontItdR), 150.0, 420.0);
            const double usPerDegOne = frontMeanItd / 25.9;   // listener's personal head-radius ITD slope (~8.5..11.5 us/deg)
            const double sinHalf     = std::sin (25.9 * kPi / 180.0);
            const double cosHalf     = std::cos (25.9 * kPi / 180.0);
            const double spanSec     = std::max (1e-3, s.startL ((int) k1) - s.startL ((int) k0));

            for (size_t k = 0; k < a.pos.size(); ++k)
            {
                if (k == k0 || k == k1)
                {
                    a.pos[k].estXCm = a.pos[k].estZCm = a.pos[k].estYawDeg = 0.0f;
                    continue;
                }
                const double expectedWinL = winL[k0] + (s.startL ((int) k) - s.startL ((int) k0)) * fs * ratio;
                const double dLLSec = (winL[k] - expectedWinL + lagSamples (a.pos[k0].lFromL, a.pos[k].lFromL, maxLag)) / fs;
                const double dRRSec = dLLSec + (a.pos[k].spkLagUs - frontLagUs) * 1.0e-6;
                // Mean ear arrival shifts for Left and Right speakers (invariant to head yaw rotation!)
                const double dMeanLSec = dLLSec + 0.5 * (a.pos[k].itdL - frontItdL) * 1.0e-6;
                const double dMeanRSec = dRRSec + 0.5 * (a.pos[k].itdR - frontItdR) * 1.0e-6;

                const double xCm = (34300.0 * (dMeanLSec - dMeanRSec)) / (2.0 * sinHalf);
                const double zCm = -(34300.0 * (dMeanLSec + dMeanRSec)) / (2.0 * cosHalf);
                const double geomAzDeg = (xCm * cosHalf / 200.0) * (180.0 / kPi);
                const double dItdDiff  = (a.pos[k].itdL - a.pos[k].itdR) - (frontItdL - frontItdR);
                const double yawDeg    = (dItdDiff / std::max (10.0, 2.0 * usPerDegOne)) - geomAzDeg;

                a.pos[k].estXCm    = (float) std::clamp (xCm, -45.0, 45.0);
                a.pos[k].estZCm    = (float) std::clamp (zCm, -60.0, 60.0);
                a.pos[k].estYawDeg = (float) std::clamp (yawDeg, -35.0, 35.0);
                (void) spanSec;
            }
        }
    }

    // 3c) Extract top 3 room early reflections (0.8 .. 18.0 ms after direct sound) from Front 150 ms IRs
    if (! a.pos.empty() && ! a.pos[0].longIR[0].empty())
    {
        const int preSmp = (int) std::lround (kPreMs * 1.0e-3 * fs);
        const int minOff = std::max (4, (int) std::lround (0.80e-3 * fs));
        const int maxOff = std::min ((int) a.pos[0].longIR[0].size() - preSmp - 2, (int) std::lround (18.0e-3 * fs));
        const int guard  = std::max (3, (int) std::lround (0.45e-3 * fs));
        double dirPeak = 1.0e-9;
        for (int q : { 0, 3 })
            for (int d = -6; d <= 6; ++d)
                if (preSmp + d >= 0 && preSmp + d < (int) a.pos[0].longIR[(size_t) q].size())
                    dirPeak = std::max (dirPeak, (double) std::abs (a.pos[0].longIR[(size_t) q][(size_t) (preSmp + d)]));

        std::vector<EarlyReflectionPeak> cands;
        for (int q = 0; q < 4; ++q)
        {
            const auto& ir = a.pos[0].longIR[(size_t) q];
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
        if (std::abs (p.ildL) > 30.0 || std::abs (p.ildR) > 30.0)
        {
            a.error = "한쪽 귀 마이크 소리가 거의 녹음되지 않았습니다. 마이크 플러그가 녹음기에 끝까지 꽂혔는지, "
                      "녹음기의 플러그인 파워가 켜졌는지, 녹음이 스테레오인지 확인하고 다시 측정하세요.";
            break;
        }
        if (std::abs (p.ildL) < 0.5 && std::abs (p.ildR) < 0.5 && std::abs (p.itdL) < 30.0 && std::abs (p.itdR) < 30.0)
        {
            a.error = "왼쪽과 오른쪽 녹음이 똑같습니다(모노). 녹음기가 스테레오로 녹음하는지, 마이크 플러그가 "
                      "스테레오(링이 두 개인 플러그)인지 확인하고 다시 측정하세요.";
            break;
        }
    }
    return a;
}

// Automatic protocol-detecting open-loop analyzer: seamlessly recognizes webcam-guided variable timing (via optional
// hintSeq), the fixed cadence of the tracking poses (eight, or seven in older recordings), legacy 5-position, and 2-front quick measurements.
inline Analysis analyzeAutoOpenLoop (const std::vector<std::vector<float>>& rec, double fs,
                                     double windowMs = 6.0, const std::atomic<bool>* cancel = nullptr,
                                     const Sequence* hintSeq = nullptr)
{
    if (hintSeq != nullptr && hintSeq->positions > 0 && hintSeq->hasCustomSchedule())
    {
        auto res = analyze (rec, fs, *hintSeq, windowMs, cancel);
        if (res.error.empty())
        {
            res.matchedHintSchedule = true;
            return res;
        }
        if (cancel != nullptr && cancel->load())
            return res;
        if (res.error.find ("끊겼습니다") != std::string::npos)
            return res;
    }

    const Sequence candidates[] = {
        Sequence::makeTracking7 (0.0, 8),   // before the seven: their sweeps are the first seven of the eight
        Sequence::makeTracking7 (0.0, 7),
        Sequence {},
        Sequence::makeQuickFront2 (0.0)
    };
    Analysis lastErr;
    std::string deskError;
    for (const auto& seqCand : candidates)
    {
        auto res = analyze (rec, fs, seqCand, windowMs, cancel);
        if (res.error.empty())
        {
            if (seqCand.protocol == Protocol::tracking7 && ! deskError.empty())
                res.note = "주의: 책상 자세(8구역)는 쓰지 못했습니다. " + deskError;
            return res;
        }
        if (cancel != nullptr && cancel->load())
            return res;
        if (res.error.find ("끊겼습니다") != std::string::npos && seqCand.positions <= Sequence::kDeskPose)
            return res;
        if (res.error.find ("끊겼습니다") != std::string::npos)
            deskError = res.error;          // of eight: if only the eighth is broken, the seven before it are still good
        // Prefer specific diagnostic errors (silent, mono, missing sweeps) over "recording too short for this many poses"
        if (lastErr.error.empty() || lastErr.error.find ("너무 짧습니다") != std::string::npos)
            lastErr = std::move (res);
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
    float oldScale        = 1.0f;
    float newScale        = 1.0f;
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

// Cross-calibrates simultaneous webcam pose logs against acoustic speed-of-sound arrival times:
//   1) Detects & fixes inverted webcam horizontal polarity (mirrorX)
//   2) Calibrates optical lateral scale to speed-of-sound (for BOTH standalone WAV and USB live!)
//   3) Refines exact sweet-spot optical zero-point by averaging Front zones (Zone 1 & Zone 5)
//   4) Stamps calibrated webcam coordinates into Analysis::pos[k] so XTPM pose filters match tracker space 1:1
inline UnifiedOpticalCalibration applyOpticalPoseCalibration (Analysis& a,
                                                              const std::vector<OpticalZoneSample>& zones,
                                                              bool mirrorXAtCapture, float scaleAtCapture,
                                                              float camDistAtCapture = 90.0f)
{
    UnifiedOpticalCalibration cal;
    cal.mirrorX  = mirrorXAtCapture;
    cal.oldScale = std::clamp (scaleAtCapture > 0.1f ? scaleAtCapture : 1.0f, 0.35f, 2.8f);
    cal.newScale = cal.oldScale;

    if (zones.size() != a.pos.size() || zones.empty())
        return cal;

    for (const auto& z : zones)
        if (z.camValid) ++cal.validZones;
    if (cal.validZones == 0)
        return cal;

    float signMul  = 1.0f;
    float scaleMul = 1.0f;

    // 1) Mirror polarity + speed-of-sound lateral scale check from tracking7 Shift-L (idx 5) & Shift-R (idx 6)
    if (a.protocol == Protocol::tracking7 && a.commonTime && zones.size() >= 7
        && zones[5].camValid && zones[6].camValid)
    {
        const float camSpan = zones[6].meanXCm - zones[5].meanXCm;
        const float acSpan  = a.pos[6].estXCm  - a.pos[5].estXCm;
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
            const float ratio   = std::abs (acSpan / camSpan);
            cal.newScale        = std::clamp (cal.oldScale * ratio, 0.45f, 2.40f);
            scaleMul            = cal.newScale / cal.oldScale;
            cal.scaleCalibrated = true;
        }
    }
    // Fallback mirror polarity check from Yaw-L (idx 1) & Yaw-R (idx 2) if lateral shift wasn't wide enough
    if (! cal.mirrorFlipped && ! cal.scaleCalibrated && a.protocol == Protocol::tracking7 && a.commonTime
        && zones.size() >= 3 && zones[1].camValid && zones[2].camValid)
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

    // 2) Refine exact optical zero-point by averaging all valid Front poses (Zone 0 + Zone 4 for 7-zone, or Zone 0+1 for quickFront2)
    std::vector<size_t> frontIdx = { 0 };
    if (a.protocol == Protocol::tracking7 && zones.size() >= 5) frontIdx.push_back (4);
    else if (a.protocol == Protocol::quickFront2 && zones.size() >= 2) frontIdx.push_back (1);

    float sumCx = 0.0f, sumCy = 0.0f, sumFw = 0.0f, sumYaw = 0.0f;
    float sumX0 = 0.0f, sumZ0 = 0.0f, sumY0 = 0.0f;
    int nFront = 0;
    for (size_t idx : frontIdx)
    {
        if (idx < zones.size() && zones[idx].camValid)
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

    // 3) Stamp calibrated metric coordinates & stillness QC onto each Analysis::pos[k]
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        if (! zones[k].camValid) continue;
        a.pos[k].hasCamPose   = true;
        a.pos[k].camXCm       = std::clamp ((zones[k].meanXCm - x0) * signMul * scaleMul, -45.0f, 45.0f);
        a.pos[k].camZCm       = std::clamp (zones[k].meanZCm - z0, -60.0f, 60.0f);
        a.pos[k].camYawDeg    = std::clamp ((zones[k].meanYawDeg - yaw0) * signMul, -35.0f, 35.0f)
                                + (float) lookingAtCameraDeg (a.pos[k].camXCm, a.pos[k].camZCm, camDistAtCapture);
        a.pos[k].camStdXCm    = zones[k].stdXCm * scaleMul;
        a.pos[k].camStdYawDeg = zones[k].stdYawDeg;
        if (a.pos[k].camStdXCm > 1.5f || a.pos[k].camStdYawDeg > 3.0f)
            ++cal.shakyZones;
    }

    cal.applied = true;
    char buf[512];
    std::string& log = cal.summaryLog;
    std::snprintf (buf, sizeof (buf), "[웹캠·음향 통합 교정] 유효 추적 구역 %d/%zu", cal.validZones, zones.size());
    log += buf;
    if (cal.hasZero)
        log += " · 정면 영점 평균 정밀 동기화";
    if (cal.mirrorFlipped)
        log += " · 좌우 반전 방향 자동 수정";
    if (cal.scaleCalibrated)
    {
        std::snprintf (buf, sizeof (buf), " · 음속 거리 배율 %.2f -> %.2f (음향 폭 %.1f cm / 광학 %.1f cm)",
                       cal.oldScale, cal.newScale, cal.acousticSpanCm, cal.opticalSpanCm);
        log += buf;
    }
    if (cal.shakyZones > 0)
    {
        std::snprintf (buf, sizeof (buf), "\n  주의: 측정음 재생 중 고개가 다소 움직인 구역 %d곳 (흔들림 > 1.5 cm 또는 3°)", cal.shakyZones);
        log += buf;
    }
    log += "\n";
    return cal;
}

enum class PoseAxis : int
{
    front      = 0,
    yawLeft    = 1,
    yawRight   = 2,
    leanFwd    = 3,
    shiftLeft  = 4,
    shiftRight = 5
};

struct PoseTargetSpec
{
    PoseAxis axis      = PoseAxis::front;
    float    targetVal = 0.0f;    // target value along primary axis (deg for yaw, cm for shift/lean)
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
            case 3:  return { PoseAxis::leanFwd,    +8.0f,  +4.5f, +16.0f, 6.0f, 8.0f };
            case 4:  return { PoseAxis::front,       0.0f,  -3.0f,  +3.0f, 3.0f, 5.0f };
            // Asked for 10 cm the user moved 8 to 19 (13 on average); 8 leave the smallest gaps to the seat (see PoseBlend)
            case 5:  return { PoseAxis::shiftLeft,  -8.0f, -13.0f,  -5.0f, 99.0f, 8.5f };
            case 6:  return { PoseAxis::shiftRight, +8.0f,  +5.0f, +13.0f, 99.0f, 8.5f };
            // Sequence::kDeskPose. Wide: it is wherever the listener really sits there, and the webcam reads that depth 5 to 12 cm off
            case 7:  return { PoseAxis::leanFwd,   +25.0f, +13.0f, +42.0f, 12.0f, 12.0f };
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
    float  maxVelXCmPerSec     = 2.6f;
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

    struct Reading { double t = 0.0; float v[3] = {}; };          // x, z, yaw
    std::array<Reading, 64> recent {};
    int    numRecent = 0, nextRecent = 0;
    double newestSec = 0.0;

    // Did the head stay where it is now for the last kStillWindowSec (or since this pose began)?
    bool heldStill (double nowSec, float xCm, float zCm, float yawDeg) noexcept
    {
        const float now[3] = { xCm, zCm, yawDeg }, limit[3] = { maxVelXCmPerSec, maxVelZCmPerSec, maxVelYawDegPerSec };
        bool any = false, still = true;
        for (int c = 0; c < 3; ++c)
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
            recent[(size_t) nextRecent] = { nowSec, { xCm, zCm, yawDeg } };
            nextRecent = (nextRecent + 1) % (int) recent.size();
            numRecent  = std::min (numRecent + 1, (int) recent.size());
            newestSec  = nowSec;
        }
        return any && still;
    }

    bool   hasBaseZero   = false;
    float  baseX = 0.0f, baseZ = 0.0f, baseYaw = 0.0f;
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
        baseX = baseZ = baseYaw = 0.0f;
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

    void setFrontBaseline (float xCm, float zCm, float yawDeg) noexcept
    {
        hasBaseZero = true;
        baseX       = xCm;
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
        float relZCm       = 0.0f;
        float relYawDeg    = 0.0f;
    };

    EvalResult update (Protocol proto, int zoneIndex, double nowSec,
                       bool camLocked, float xCm, float zCm, float yawDeg) noexcept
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

        const float rx = hasBaseZero ? (xCm - baseX) * inferredSign : 0.0f;
        const float rz = hasBaseZero ? (zCm - baseZ) : 0.0f;
        const float ry = hasBaseZero ? (yawDeg - baseYaw) * inferredSign : 0.0f;
        r.relXCm    = rx;
        r.relZCm    = rz;
        r.relYawDeg = ry;

        const bool still = heldStill (nowSec, xCm, zCm, yawDeg);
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
            inZone = true;
        }
        else
        {
            switch (spec.axis)
            {
                case PoseAxis::front:
                    inZone = (std::abs (rx) <= spec.maxCrossX && std::abs (ry) <= spec.maxCrossY && std::abs (rz) <= 4.5f);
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
    bool truePoses = true;
    for (const auto& cp : poses)
        if (! cp.hL.empty() && cp.hL.size() == cp.hR.size() && cp.binHz > 0.0 && validCount < 8)
        {
            ++validCount;
            truePoses = truePoses && cp.truePose;
        }
    if (validCount == 0) return;

    o.write ("XTPM", 4);
    u32 (truePoses ? 2 : 1);
    u32 (kFineCacheTag);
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
inline std::vector<CachedPoseSpectrum> buildOffCenterPoseSpectra (const Analysis& a, double angle)
{
    std::vector<CachedPoseSpectrum> out;
    if (a.protocol != Protocol::tracking7 || ! a.commonTime || a.longTaps <= 0 || a.pos.size() < 7 || angle == 0.0)
        return out;

    // Zone indices in tracking7: 1=YawLeft(k=1), 2=YawRight(k=2), 3=LeanFwd(k=3), 4=ShiftLeft(k=5), 5=ShiftRight(k=6), 7=Desk(k=7)
    struct ZoneMap { size_t posIdx; uint32_t kind; };
    const ZoneMap zones[] = { { 1, 1u }, { 2, 2u }, { 3, 3u }, { 5, 4u }, { 6, 5u }, { (size_t) Sequence::kDeskPose, 7u } };

    for (const auto& zm : zones)
    {
        if (zm.posIdx >= a.pos.size()) continue;   // seven poses: recorded before 2026-12-24
        PositionResult pr = a.pos[zm.posIdx];
        const float xCm    = std::clamp (pr.hasCamPose ? pr.camXCm    : pr.estXCm,    -60.0f, 60.0f);
        const float zCm    = std::clamp (pr.hasCamPose ? pr.camZCm    : pr.estZCm,    -60.0f, 60.0f);
        const float yawDeg = std::clamp (pr.hasCamPose ? pr.camYawDeg : pr.estYawDeg, -45.0f, 45.0f);

        const double lag = std::clamp (headDelaySeconds (xCm, zCm, 200.0, std::abs (angle)),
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
        auto fit = precomputeDefaultFine (f6, lf, a.fs);
        if (! fit.hL.empty() && fit.hL.size() == fit.hR.size() && fit.binHz > 0.0)
        {
            CachedPoseSpectrum cp;
            cp.kind   = zm.kind;
            cp.xCm    = xCm;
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

inline bool writeXtch (const std::string& path, const Analysis& a, double angle)
{
    std::ofstream o (pathOf (path), std::ios::binary);
    if (! o) return false;
    auto u32 = [&] (uint32_t v) { o.write ((const char*) &v, 4); };
    auto f32 = [&] (float v) { o.write ((const char*) &v, 4); };
    o.write ("XTCH", 4); u32 (a.commonTime ? 2 : 1); u32 ((uint32_t) a.fs); u32 ((uint32_t) a.taps); u32 ((uint32_t) a.pos.size());
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        // In quickFront2 mode (2 front sweeps), name the second front sweep "MyEars-5" so ownEarPerEarWeight (1 || 5),
        // XTCL, XTCF, and mergeSittings work 100% identically across 2-front, 5-position, and tracking7 files!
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
            if (! (ownEarPerEarWeight (subjNum) > 0.0)) continue;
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
        const auto offPoses = buildOffCenterPoseSpectra (a, angle);
        appendLongAndCache (o, (uint32_t) a.longTaps, front6, longFront, a.fs, &offPoses);
    }
    return (bool) o;
}

// ---------------------------------------------------------------------------------------------
// Several sittings in one "my ears" file, for the pooled fit (xtc::kFineLambda). The newest measurement is
// the file's own ("MyEars-<n>", every filter choice); the front positions of earlier ones with the same
// speaker set-up follow as "Earlier<k>-<n>".
struct RawSubject { std::string name; float priority = 1.0f; std::vector<float> az; std::vector<std::vector<float>> l, r; };
struct RawFile
{
    uint32_t version = 0, fs = 0, taps = 0, longTaps = 0;
    std::vector<RawSubject> subjects;
    std::vector<FrontResponses> longFront;
    double cachedBinHz = 0.0;
    std::vector<cd> cachedHL, cachedHR;
    std::vector<CachedPoseSpectrum> cachedPoses;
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
    char magic[4]; uint32_t n = 0;
    if (! in || ! rd (magic, 4) || std::memcmp (magic, "XTCH", 4) != 0) return false;
    if (! rd (&out.version, 4) || (out.version != 1 && out.version != 2) || ! rd (&out.fs, 4) || ! rd (&out.taps, 4) || ! rd (&n, 4)) return false;
    if (out.fs < 8000 || out.fs > 1000000 || out.taps == 0 || out.taps > 65536 || n > 1000) return false;
    uint32_t nFrontExpected = 0;
    for (uint32_t s = 0; s < n; ++s)
    {
        RawSubject q; uint32_t len = 0, nAz = 0;
        if (! rd (&len, 4) || len > 256) return false;
        q.name.assign (len, ' ');
        if (! rd (q.name.data(), len) || ! rd (&q.priority, 4) || ! rd (&nAz, 4) || nAz > 1000) return false;
        for (uint32_t i = 0; i < nAz; ++i)
        {
            float az = 0; std::vector<float> l (out.taps), r (out.taps);
            if (! rd (&az, 4) || ! rd (l.data(), l.size() * 4) || ! rd (r.data(), r.size() * 4)) return false;
            q.az.push_back (az); q.l.push_back (std::move (l)); q.r.push_back (std::move (r));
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
                    ok = rd (lf[i].h[q].data(), (size_t) ltaps * 4);
                }
            if (ok)
            {
                out.longTaps = ltaps;
                out.longFront = std::move (lf);
                uint32_t fver = 0, ftag = 0, nBins = 0;
                double binHz = 0.0;
                if (rd (magic, 4) && std::memcmp (magic, "XTCF", 4) == 0
                    && rd (&fver, 4) && rd (&ftag, 4) && rd (&binHz, 8) && rd (&nBins, 4)
                    && fver == 1 && ftag == kFineCacheTag && binHz > 0.0 && nBins > 0 && nBins <= 65536)
                {
                    std::vector<float> buf ((size_t) nBins * 4);
                    if (rd (buf.data(), buf.size() * 4))
                    {
                        out.cachedBinHz = binHz;
                        out.cachedHL.resize (nBins);
                        out.cachedHR.resize (nBins);
                        for (uint32_t k = 0; k < nBins; ++k)
                        {
                            out.cachedHL[k] = { buf[2 * k], buf[2 * k + 1] };
                            out.cachedHR[k] = { buf[2 * (nBins + k)], buf[2 * (nBins + k) + 1] };
                        }
                        uint32_t pver = 0, ptag = 0, nPoses = 0;
                        if (rd (magic, 4) && std::memcmp (magic, "XTPM", 4) == 0
                            && rd (&pver, 4) && rd (&ptag, 4) && rd (&nPoses, 4)
                            && (pver == 1 || pver == 2) && ptag == kFineCacheTag && nPoses > 0 && nPoses <= 8)
                        {
                            for (uint32_t m = 0; m < nPoses; ++m)
                            {
                                CachedPoseSpectrum cp;
                                cp.truePose = pver == 2;
                                uint32_t pBins = 0;
                                if (! rd (&cp.kind, 4) || ! rd (&cp.xCm, 4) || ! rd (&cp.zCm, 4) || ! rd (&cp.yawDeg, 4)
                                    || ! rd (&cp.binHz, 8) || ! rd (&pBins, 4)
                                    || cp.binHz <= 0.0 || pBins == 0 || pBins > 65536)
                                    break;
                                std::vector<float> pbuf ((size_t) pBins * 4);
                                if (! rd (pbuf.data(), pbuf.size() * 4))
                                    break;
                                cp.hL.resize (pBins);
                                cp.hR.resize (pBins);
                                for (uint32_t k = 0; k < pBins; ++k)
                                {
                                    cp.hL[k] = { pbuf[2 * k], pbuf[2 * k + 1] };
                                    cp.hR[k] = { pbuf[2 * (pBins + k)], pbuf[2 * (pBins + k) + 1] };
                                }
                                out.cachedPoses.push_back (std::move (cp));
                            }
                        }
                    }
                }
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
        appendLongAndCache (o, f.longTaps, front6, f.longFront, (double) f.fs, &f.cachedPoses);
    o.close();
    return (bool) o;
}

// How alike two sittings are (0..1): peak of the normalised cross-correlation at 300 Hz-3 kHz, mean over
// the four speaker-to-ear paths and all pairs of front positions. The user's measurements: same set-up
// 0.95-0.99 minutes apart and 0.85-0.96 hours apart (one of those four 0.65-0.70: something had moved),
// other speaker and absorber positions 0.59-0.72.
constexpr double kSameSetupSimilarity = 0.8;
constexpr int kMaxSittings = 5;   // in one file, the newest included

inline double sittingSimilarity (const std::vector<RawSubject>& a, const std::vector<RawSubject>& b, double fs)
{
    const size_t N = 8192;
    const size_t k0 = (size_t) std::ceil (300.0 * (double) N / fs), k1 = std::min (N / 2, (size_t) (3000.0 * (double) N / fs));
    // Phase-coherent common-lag gate (+-65 us): fitPooled/fitLong sum complex responses at lag 0, so a sitting whose
    // relative L/R speaker delay shifted (e.g. after Dirac ART / speaker / off-centre setup change) must not merge.
    const size_t maxLag = std::min (N / 4, std::max<size_t> (2, (size_t) std::lround (65.0e-6 * fs)));
    auto spectra = [&] (const std::vector<RawSubject>& v)   // per position: left speaker at both ears, right speaker at both ears
    {
        std::vector<std::vector<cd>> o;
        for (const auto& q : v)
            for (bool left : { true, false })
                for (size_t i = 0; i < q.az.size(); ++i)
                    if ((q.az[i] > 0.0f) == left)
                        for (const auto* h : { &q.l[i], &q.r[i] }) o.push_back (spectrum (std::vector<double> (h->begin(), h->end()), N));
        return o;
    };
    const auto A = spectra (a), B = spectra (b);
    if (A.size() != 4 * a.size() || B.size() != 4 * b.size() || A.empty() || B.empty()) return 0.0;
    double sum = 0.0; int n = 0;
    std::vector<double> commonCorr (2 * maxLag + 1);
    for (size_t ta = 0; ta < a.size(); ++ta)
        for (size_t tb = 0; tb < b.size(); ++tb, ++n)
        {
            std::fill (commonCorr.begin(), commonCorr.end(), 0.0);
            for (size_t q = 0; q < 4; ++q)
            {
                const auto& sa = A[4 * ta + q];
                const auto& sb = B[4 * tb + q];
                std::vector<cd> c (N, 0.0); double ea = 0, eb = 0;
                for (size_t k = k0; k < k1; ++k) { c[k] = sa[k] * std::conj (sb[k]); ea += std::norm (sa[k]); eb += std::norm (sb[k]); }
                fft (c, true);
                const double norm = 0.25 * (double) N / std::sqrt (std::max (ea * eb, 1e-60));
                for (size_t l = 0; l <= maxLag; ++l) commonCorr[maxLag + l] += c[l].real() * norm;
                for (size_t l = 1; l <= maxLag; ++l) commonCorr[maxLag - l] += c[N - l].real() * norm;
            }
            sum += std::max (0.0, *std::max_element (commonCorr.begin(), commonCorr.end()));
        }
    return n > 0 ? sum / n : 0.0;
}

struct MergeResult { bool ok = false; int sittings = 0, dropped = 0; };   // dropped: earlier sittings of another set-up

// Writes `newest` to `out`, behind it the earlier sittings of `current` (the file in use; may be missing)
// that have the same set-up, newest first. The same measurement applied again counts once.
inline MergeResult mergeSittings (const std::string& newest, const std::string& current, const std::string& out)
{
    MergeResult res;
    RawFile a, b;
    if (! readXtch (newest, a)) return res;
    struct SittingData
    {
        std::vector<RawSubject> subj;
        std::vector<FrontResponses> longFront;
    };
    auto isEarlier = [] (const RawSubject& q) { return q.name.rfind (kEarlierPrefix, 0) == 0; };
    // the sittings of a file, newest first (its own positions, then Earlier1, Earlier2, ..): front positions only
    auto sittingsOf = [&] (const RawFile& f)
    {
        std::vector<SittingData> v; std::string last = "-";
        size_t lfIdx = 0;
        for (const auto& q : f.subjects)
        {
            if (! isFrontSubject (q, f.version)) continue;
            const size_t dash = q.name.rfind ('-');
            const std::string tag = q.name.substr (0, dash);
            if (tag != last) { v.emplace_back(); last = tag; }
            v.back().subj.push_back (q);
            if (f.longTaps > 0 && lfIdx < f.longFront.size())
                v.back().longFront.push_back (f.longFront[lfIdx++]);
        }
        return v;
    };
    auto same = [] (const std::vector<RawSubject>& s, const std::vector<RawSubject>& t)
    {
        if (s.size() != t.size()) return false;
        for (size_t i = 0; i < s.size(); ++i) if (s[i].az != t[i].az || s[i].l != t[i].l || s[i].r != t[i].r) return false;
        return true;
    };

    auto kept = sittingsOf (a);   // [0]: the newest measurement itself; a file merged before may bring its own earlier ones
    a.subjects.erase (std::remove_if (a.subjects.begin(), a.subjects.end(), isEarlier), a.subjects.end());
    if (a.version != 2) kept.clear();
    if (kept.empty()) { a.longTaps = 0; a.longFront.clear(); }
    if (! kept.empty())
    {
        std::vector<SittingData> candidates (kept.begin() + 1, kept.end());
        if (readXtch (current, b) && b.version == 2 && b.fs == a.fs && b.taps == a.taps && b.longTaps == a.longTaps)
            for (auto& s : sittingsOf (b)) candidates.push_back (std::move (s));
        kept.resize (1);
        for (auto& s : candidates)
        {
            if ((int) kept.size() >= kMaxSittings) break;
            if (std::any_of (kept.begin(), kept.end(), [&] (const auto& k) { return same (k.subj, s.subj); })) continue;
            if (sittingSimilarity (kept[0].subj, s.subj, a.fs) < kSameSetupSimilarity) { ++res.dropped; continue; }
            if (a.longTaps > 0 && s.longFront.size() != s.subj.size()) continue;
            kept.push_back (std::move (s));
            for (auto q : kept.back().subj)
            {
                q.name = kEarlierPrefix + std::to_string (kept.size() - 1) + q.name.substr (q.name.rfind ('-'));
                a.subjects.push_back (std::move (q));
            }
        }
        a.longFront.clear();
        if (a.longTaps > 0)
            for (const auto& k : kept)
                for (const auto& lf : k.longFront)
                    a.longFront.push_back (lf);

        // If `newest` was a Quick-Front update (no off-center poses of its own) on the SAME speaker setup,
        // preserve `current`'s XTPM multi-pose tracking bank so head tracking keeps full 3D pose coverage!
        if (a.cachedPoses.empty() && ! b.cachedPoses.empty() && kept.size() > 1 && res.dropped == 0)
            a.cachedPoses = b.cachedPoses;
    }
    res.sittings = (int) kept.size();
    res.ok = writeXtch (out, a);
    return res;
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
inline std::string compareSeatingToExisting (const Analysis& a, const std::string& existingXtchPath)
{
    if (! a.commonTime || a.pos.empty() || existingXtchPath.empty())
        return {};
    RawFile prev;
    if (! readXtch (existingXtchPath, prev) || prev.version != 2 || (double) prev.fs != a.fs)
        return {};

    std::vector<RawSubject> prevFront, curFront;
    for (const auto& q : prev.subjects)
        if (q.name.rfind ("MyEars-", 0) == 0 && isFrontSubject (q, prev.version))
            prevFront.push_back (q);
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        const int subjNum = (a.protocol == Protocol::quickFront2 && k == 1) ? 5 : ((int) k + 1);
        if (ownEarPerEarWeight (subjNum) > 0.0)
        {
            RawSubject rq;
            rq.name = "MyEars-" + std::to_string (subjNum);
            rq.az   = { 25.9f, -25.9f };
            rq.l    = { a.pos[k].lFromL, a.pos[k].lFromR };
            rq.r    = { a.pos[k].rFromL, a.pos[k].rFromR };
            curFront.push_back (std::move (rq));
        }
    }
    if (prevFront.empty() || curFront.empty())
        return {};

    const double maxLag = 0.002 * a.fs;
    const auto frPrev = frontFromRaw (prevFront[0]);
    const double prevSpkLagUs = lagSamples (frPrev.h[0], frPrev.h[3], maxLag) / a.fs * 1.0e6;
    double curSpkLagUs = 0.0;
    int cnt = 0;
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        const int subjNum = (a.protocol == Protocol::quickFront2 && k == 1) ? 5 : ((int) k + 1);
        if (ownEarPerEarWeight (subjNum) > 0.0) { curSpkLagUs += a.pos[k].spkLagUs; ++cnt; }
    }
    if (cnt > 0) curSpkLagUs /= cnt;

    // spkLagUs = t(R->R) - t(L->L): moving RIGHT (+x) brings listener closer to Right speaker (smaller t_RR, negative deltaUs)
    const double deltaUs = curSpkLagUs - prevSpkLagUs;
    const double deltaCm = -(deltaUs * 1.0e-6 * kSpeedOfSound * 100.0) / (2.0 * std::sin (25.9 * kPi / 180.0));
    const double simPct  = sittingSimilarity (curFront, prevFront, a.fs) * 100.0;
    return format ("기존 측정 대비 자리 비교: 좌우 도달차 %+.0f us (가로 약 %+.1f cm %s) · 배치 위상 유사도 %.0f%%\n",
                   deltaUs, deltaCm, std::abs (deltaCm) < 0.25 ? "정확히 일치" : (deltaCm > 0 ? "오른쪽" : "왼쪽"), simPct);
}

// the per-position values, warnings and a verdict (Korean text, one item per line).
// good: false when re-measuring is advised.
inline std::string report (const Analysis& a, bool* good = nullptr, const std::string& existingXtchPath = {})
{
    const std::string modeName = a.protocol == Protocol::tracking7   ? std::to_string (a.pos.size()) + "구역 다점 트래킹 측정"
                               : a.protocol == Protocol::quickFront2 ? std::string ("빠른 정면 2회 측정")
                                                                     : std::string ("기본 5위치 측정");
    std::string t = format ("[%s] 측정 위치 %zu곳 (녹음 %.0f Hz)\n", modeName.c_str(), a.pos.size(), a.fs);
    if (a.swapped) t += "왼쪽·오른쪽 녹음 채널이 바뀌어 있어서 바로잡았습니다.\n";
    if (! a.note.empty()) t += a.note + "\n";
    static const char* kTrack7Names[] = {
        "정면 기준 1", "고개 좌회전", "고개 우회전", "상체 앞숙임", "정면 기준 2", "상체 좌이동", "상체 우이동", "책상 자세"
    };
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        const auto& p = a.pos[k];
        if (a.protocol == Protocol::tracking7 && k < std::size (kTrack7Names))
        {
            t += format ("  구역 %zu (%s): 실측 위치 %+.1f cm · 앞뒤 %+.1f cm · 회전 %+.1f° | 시간차 %.0f/%.0f us, 신호대잡음 %.0f dB\n",
                         k + 1, kTrack7Names[k], p.estXCm, p.estZCm, p.estYawDeg, p.itdL, p.itdR, p.snr);
        }
        else
        {
            t += format ("  위치 %zu: 귀 사이 시간차 %.0f / %.0f us, 음량차 %+.1f / %+.1f dB, 신호 대 잡음 %.0f dB\n",
                         k + 1, p.itdL, p.itdR, p.ildL, p.ildR, p.snr);
        }
    }
    int warnings = 0;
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
        for (size_t k = 0; k < a.pos.size(); ++k) if (isFrontPoseIndex (k)) lag += a.pos[k].spkLagUs;
        lag /= front;
        t += format ("두 스피커 소리가 귀에 닿는 시간 차(정면 평균): 오른쪽이 %.0f us %s (거리 약 %.1f cm) · 시계 보정 %+.0f ppm\n",
                     std::abs (lag), lag >= 0 ? "늦음" : "빠름", std::abs (lag) * 1e-6 * kSpeedOfSound * 100.0, a.clockPpm);
    }
    const auto seatCmp = compareSeatingToExisting (a, existingXtchPath);
    if (! seatCmp.empty())
        t += seatCmp;
    if (! a.reflections.empty())
    {
        t += "방 초기 반사 거리권 진단 (직접음 대비 상위 반사파 — 흡음 위치 거울 확인용):\n";
        for (size_t r = 0; r < a.reflections.size(); ++r)
        {
            const auto& rf = a.reflections[r];
            const char* zone = rf.extraCm < 58.0 ? "근접 책상·모니터 반사권"
                             : rf.extraCm < 120.0 ? "책상·바닥·천장 근거리 반사권"
                                                  : "옆벽·천장·바닥 1차 반사권";
            t += format ("  반사 %zu (%s): +%.1f ms (+%.0f cm, %s) · 직접음 대비 %.1f dB\n",
                         r + 1, rf.isContra ? "반대쪽 귀 누화 경로" : "같은쪽 귀 경로", rf.delayMs, rf.extraCm, zone, rf.relDb);
        }
    }
    t += format ("측정음이 나올 때 녹음 크기: 최대 %.1f dBFS\n", peak);
    if (peak > -1.0) { ++warnings; t += format ("주의: 측정음 녹음이 거의 꽉 찼습니다(최대 %.1f dBFS). 스피커 소리를 줄이고 다시 측정하세요.\n", peak); }
    if (snr < 30.0) { ++warnings; t += format ("주의: 신호 대 잡음비가 낮습니다(%.0f dB). 스피커 소리를 키우거나 주변을 조용히 하고 다시 측정하세요.\n", snr); }
    // 100 us: the head turned about 6 degrees (or sitting well off the middle)
    if (asym > 100.0)
    { ++warnings; t += format ("주의: 정면을 보는 위치(1, 4, 5)에서 왼쪽·오른쪽 스피커의 귀 사이 시간차가 평균 %.0f us 다릅니다. "
                               "두 스피커 가운데에 앉았는지, 두 스피커 한가운데를 봤는지, 마이크를 양쪽 귀에 같은 깊이로 끼웠는지 확인하세요.\n", asym); }
    // The prompts ask for 1 cm at the nose tip: about 5 degrees, a left/right difference near 100 us
    // (about 10 us per degree per side). Above 180 us it is a note, never a reason to measure again: the
    // turned positions 2 and 3 have a small weight in the symmetric fit and none in the per-ear one
    // (ownEarPositionWeight, ownEarPerEarWeight). On the 23:24 measurement of 2026-12-17 (position 2
    // turned 326 us, then a "re-measure" warning) leaving position 2 out moved the front-position
    // crosstalk by at most 0.5 dB (+-0.2 dB at 0.4-2.5 kHz).
    if (turnMax > 300.0)
        t += format ("참고: 위치 %zu에서 고개를 안내보다 많이 돌렸습니다(왼쪽·오른쪽 차이 %.0f us). 고개 돌린 위치는 필터에 조금만 쓰여서 "
                     "다시 측정할 필요는 없습니다. 다음에는 코끝 1 cm만 움직이세요.\n", turnAt + 1, turnMax);
    else if (turnMax > 180.0)
        t += format ("참고: 위치 %zu에서 고개를 안내(코끝 1 cm)보다 조금 더 돌렸습니다(왼쪽·오른쪽 차이 %.0f us). 측정값은 그대로 써도 됩니다.\n", turnAt + 1, turnMax);
    // 25 degrees: about 200 us (small head) to 350 us (very large head)
    if (itdMin < 100.0 || itdMax > 600.0)
    { ++warnings; t += format ("주의: 귀 사이 시간차(위치별 두 스피커 평균 %.0f~%.0f us)가 보통 범위(100~600 us) 밖입니다. 마이크가 귀에 제대로 끼워졌는지 확인하세요.\n", itdMin, itdMax); }
    if (warnings == 0) t += "판정: 좋음. 이 측정값을 그대로 쓰면 됩니다.\n";
    else t += format ("판정: 주의 %d개. 측정값은 저장했지만, 위 내용을 고치고 다시 측정하는 게 좋습니다.\n", warnings);
    if (good != nullptr) *good = warnings == 0;
    return t;
}
} // namespace xtc::meas
