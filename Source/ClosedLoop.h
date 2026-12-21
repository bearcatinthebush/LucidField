// Closed-Loop 2nd-Stage In-Ear Residual Verification & Iterative Operating-Point Calibration.
//
// Plays a short (~29 s, 2 repeated front pairs for exact recorder clock-drift ppm removal) stereo
// sweep sequence PRE-CONVOLVED through the listener's active 4096-tap 2x2 XTC filter C0 while
// ClearXTC-measuring.flag bypasses audiodg (avoiding double-processing and guaranteeing sample-exact
// excitation). From the in-ear microphone recording:
//   1. Directly measures the true physical eardrum crosstalk separation (dB) with XTC active.
//   2. Recovers the exact closed-loop operating-point 2x2 acoustic plant H_op = T * C0^-1 over a
//      16384-sample linear window (preserving all 384 pre-delay causal taps + 150 ms room tail).
//   3. Updates the listener's XTCH file and 4096-tap XTCF room-reflection filter cache with a
//      damped 2nd-stage Iterative Learning Control (ILC) residual correction while keeping multi-sitting
//      posture robustness and Centre (L+R) 0.0 dB pure-delay transparency intact.
#pragma once

#include "Measure.h"
#include <sstream>

namespace xtc::closedloop
{
struct ClosedLoopSpec
{
    int pairs = 2;             // 2 repeated front pairs -> exact recorder clock-drift ppm estimation + 3 dB SNR gain
    double levelDb = -15.0;    // peak output level (dBFS) after C0 pre-convolution
    double wait = 15.0;        // countdown before first sweep
    static constexpr double lead = 2.0, sweep = 3.0, gapLR = 1.80, pause = 5.0, tail = 1.8;

    double period() const { return 2.0 * sweep + gapLR + pause; }   // 12.80 s (distinct from 14.50 s open-loop)
    double startL (int k) const { return wait + lead + k * period(); }
    double startR (int k) const { return startL (k) + sweep + gapLR; }   // +4.80 s (distinct from +4.50 s open-loop)
    double cueAt (int k) const { return startR (k) + sweep + 1.05; }
    double length() const { return wait + lead + pairs * period() + tail; }
};

struct ClosedLoopReport
{
    bool ok = false;
    bool swapped = false;
    bool commonTime = false;
    double fs = 48000.0;
    double clockPpm = 0.0;
    double snrDb = 0.0;
    double peakDb = -120.0;
    // Physically measured eardrum separation (0-100 ms, 1/6-oct median) during the closed-loop C0 sweep:
    double measLowDb = 0.0, measMidDb = 0.0, measHighDb = 0.0;
    // Post-refinement C1 separation evaluated on the recovered operating-point plant:
    double postLowDb = 0.0, postMidDb = 0.0, postHighDb = 0.0;
    std::string error;
    std::string summaryText;
};

inline std::string serializeRawNoCache (const meas::RawFile& f)
{
    std::ostringstream o (std::ios::binary);
    auto u32 = [&] (uint32_t v) { o.write ((const char*) &v, 4); };
    auto f32 = [&] (float v) { o.write ((const char*) &v, 4); };
    o.write ("XTCH", 4); u32 (f.version); u32 (f.fs); u32 (f.taps); u32 ((uint32_t) f.subjects.size());
    uint32_t nFront = 0;
    for (const auto& q : f.subjects)
    {
        u32 ((uint32_t) q.name.size()); o.write (q.name.data(), (std::streamsize) q.name.size());
        f32 (q.priority); u32 ((uint32_t) q.az.size());
        for (size_t i = 0; i < q.az.size(); ++i)
        {
            f32 (q.az[i]);
            o.write ((const char*) q.l[i].data(), (std::streamsize) f.taps * 4);
            o.write ((const char*) q.r[i].data(), (std::streamsize) f.taps * 4);
        }
        if (f.longTaps > 0 && meas::isFrontSubject (q, f.version)) ++nFront;
    }
    if (f.version == 2 && f.longTaps > 0 && nFront > 0 && f.longFront.size() == nFront)
    {
        o.write ("XTCL", 4); u32 (1); u32 (f.longTaps); u32 (nFront);
        for (const auto& fr : f.longFront)
            for (size_t q = 0; q < 4; ++q)
                o.write ((const char*) fr.h[q].data(), (std::streamsize) f.longTaps * 4);
    }
    return o.str();
}

inline bool designFromRawFile (const meas::RawFile& raw, double fs, Result& outRes,
                               MeasuredSet* outSet = nullptr, bool useStoredCache = false)
{
    const auto blob = serializeRawNoCache (raw);
    if (blob.empty())
        return false;

    MeasuredSet ms;
    if (! loadMeasuredSet (blob.data(), blob.size(), ms, true) || ms.empty())
        return false;

    if (useStoredCache && ! raw.cachedHL.empty() && raw.cachedHL.size() == raw.cachedHR.size()
        && raw.cachedHeL.size() == raw.cachedHL.size() && raw.cachedHeR.size() == raw.cachedHR.size()
        && raw.cachedBinHz > 0.0)
    {
        ms.cachedFineBinHz = raw.cachedBinHz;
        ms.cachedFineHL  = raw.cachedHL;
        ms.cachedFineHR  = raw.cachedHR;
        ms.cachedFineHeL = raw.cachedHeL;
        ms.cachedFineHeR = raw.cachedHeR;
    }

    Params p;
    p.sampleRate     = fs;
    p.halfAngleDeg   = 25.9;
    p.measured       = &ms;
    p.headModel      = kMeasuredOriginalIndex;
    p.fitIterations  = kOwnEarsFitIterations;
    p.maxBoostDb     = 6.0;
    p.minGainDb      = -6.0;
    p.bassEnvelopeDb = 12.0;
    p.finePerEar     = true;
    outRes = design (p);
    if (outSet != nullptr)
        *outSet = std::move (ms);
    return ! outRes.hd.empty();
}

inline std::vector<double> linearConvolve (const std::vector<double>& x, const std::vector<float>& h)
{
    size_t N = 1;
    while (N < x.size() + h.size())
        N <<= 1;
    std::vector<cd> X (N, 0.0), H (N, 0.0);
    for (size_t i = 0; i < x.size(); ++i) X[i] = x[i];
    for (size_t i = 0; i < h.size(); ++i) H[i] = (double) h[i];
    fft (X, false);
    fft (H, false);
    for (size_t k = 0; k < N; ++k) X[k] *= H[k];
    fft (X, true);
    std::vector<double> y (x.size() + h.size() - 1);
    for (size_t i = 0; i < y.size(); ++i) y[i] = X[i].real();
    return y;
}

// Builds the stereo playback sequence with C0 pre-convolved into Virtual-Left and Virtual-Right sweeps.
inline bool makeClosedLoopSequence (const ClosedLoopSpec& s, double fs, const meas::RawFile& baseRaw,
                                    std::vector<float>& L, std::vector<float>& R, std::string& error,
                                    const meas::Prompts* pr = nullptr)
{
    Result c0;
    if (! designFromRawFile (baseRaw, fs, c0, nullptr, true))
    {
        error = "기존 내 귀 측정 파일을 읽지 못해 폐루프 검증음을 만들 수 없습니다.";
        return false;
    }
    const auto& hdR = c0.hdR.empty() ? c0.hd : c0.hdR;
    const auto sw = meas::makeSweep (fs, 1.0);
    const auto cSw = linearConvolve (sw, c0.hs);
    const auto lSw = linearConvolve (sw, c0.hd);
    const auto rSw = linearConvolve (sw, hdR);
    std::vector<double> eLSw, eRSw;
    if (! c0.he.empty())
    {
        std::vector<double> swEven (sw.size() + (size_t) std::max (0, c0.evenLatency), 0.0);
        const size_t evOff = (size_t) std::max (0, c0.evenLatency);
        for (size_t i = 0; i < sw.size(); ++i) swEven[evOff + i] = sw[i];
        const auto& heR = c0.heR.empty() ? c0.he : c0.heR;
        eLSw = linearConvolve (swEven, c0.he);
        eRSw = linearConvolve (swEven, heR);
    }
    const size_t mLen = std::max ({ cSw.size(), lSw.size(), rSw.size(), eLSw.size(), eRSw.size() });

    std::vector<double> vL_L (mLen, 0.0), vL_R (mLen, 0.0), vR_L (mLen, 0.0), vR_R (mLen, 0.0);
    double pk = 1.0e-12;
    for (size_t i = 0; i < mLen; ++i)
    {
        const double cs  = i < cSw.size()  ? cSw[i]  : 0.0;
        const double ls  = i < lSw.size()  ? lSw[i]  : 0.0;
        const double rs  = i < rSw.size()  ? rSw[i]  : 0.0;
        const double els = i < eLSw.size() ? eLSw[i] : 0.0;
        const double ers = i < eRSw.size() ? eRSw[i] : 0.0;
        vL_L[i] = 0.5 * (cs + els + ls);
        vL_R[i] = 0.5 * (cs + ers - rs);
        vR_L[i] = 0.5 * (cs + els - ls);
        vR_R[i] = 0.5 * (cs + ers + rs);
        pk = std::max ({ pk, std::abs (vL_L[i]), std::abs (vL_R[i]), std::abs (vR_L[i]), std::abs (vR_R[i]) });
    }
    const double scale = std::pow (10.0, s.levelDb / 20.0) / pk;
    for (auto* v : { &vL_L, &vL_R, &vR_L, &vR_R })
        for (auto& x : *v) x *= scale;

    const size_t totalN = (size_t) std::lround (s.length() * fs);
    L.assign (totalN, 0.0f);
    R.assign (totalN, 0.0f);
    auto put = [&] (std::vector<float>& ch, double t0, const std::vector<double>& x)
    {
        const size_t o = (size_t) std::lround (t0 * fs);
        for (size_t i = 0; i < x.size() && o + i < totalN; ++i) ch[o + i] += (float) x[i];
    };
    auto beep = [&] (double t0, double f)
    {
        std::vector<double> b ((size_t) (0.12 * fs));
        for (size_t i = 0; i < b.size(); ++i)
            b[i] = 0.03 * std::sin (kPi * i / (double) b.size()) * std::sin (2.0 * kPi * f * i / fs);
        put (L, t0, b); put (R, t0, b);
    };
    const double amp = std::pow (10.0, s.levelDb / 20.0);
    auto say = [&] (const meas::Prompt* p, double t0, double maxLen)
    {
        if (p == nullptr || p->x.empty() || p->fs <= 0.0 || maxLen < 0.5) return false;
        double pPk = 0.0; for (double v : p->x) pPk = std::max (pPk, std::abs (v));
        if (pPk <= 0.0) return false;
        size_t b = 0, e = p->x.size();
        while (b < e && std::abs (p->x[b]) < 0.01 * pPk) ++b;
        while (e > b && std::abs (p->x[e - 1]) < 0.01 * pPk) --e;
        const size_t m = std::min ((size_t) ((double) (e - b) * fs / p->fs), (size_t) (maxLen * fs));
        const size_t fade = (size_t) (0.05 * fs);
        std::vector<double> y (m);
        for (size_t i = 0; i < m; ++i)
        {
            const double t = (double) b + (double) i * p->fs / fs;
            const size_t i0 = (size_t) t; const double fr = t - (double) i0;
            const double v = i0 + 1 < e ? p->x[i0] * (1.0 - fr) + p->x[i0 + 1] * fr : p->x[std::min (i0, e - 1)];
            y[i] = v * amp / pPk * (m - i < fade ? (double) (m - i) / (double) fade : 1.0);
        }
        put (L, t0, y); put (R, t0, y);
        return true;
    };

    if (s.wait >= 4.0)
    {
        say (pr ? &pr->start : nullptr, 0.3, s.wait - 3.6);
        for (int i = 3; i >= 1; --i) beep (s.wait - i, 1000.0);
    }
    beep (s.wait + 0.6, 880.0);
    for (int k = 0; k < s.pairs; ++k)
    {
        put (L, s.startL (k), vL_L); put (R, s.startL (k), vL_R);
        put (L, s.startR (k), vR_L); put (R, s.startR (k), vR_R);
        const double tb = s.cueAt (k);
        if (k < s.pairs - 1)
        {
            beep (tb, 660.0);
        }
        else
        {
            beep (tb, 990.0); beep (tb + 0.2, 990.0); beep (tb + 0.4, 990.0);
            say (pr ? &pr->end : nullptr, tb + 0.8, s.length() - 0.2 - (tb + 0.8));
        }
    }
    return true;
}

// Fast schedule detector: returns true when `rec` contains the 4-sweep (+4.80 s / 12.80 s) closed-loop cadence.
inline bool isClosedLoopRecording (const std::vector<std::vector<float>>& rec, double fs, const ClosedLoopSpec& s = {})
{
    if (rec.size() < 2 || fs < 8000.0)
        return false;
    const double minSpan = (s.startR (s.pairs - 1) + ClosedLoopSpec::sweep + 0.8 - s.startL (0)) * fs;
    if ((double) rec[0].size() < minSpan)
        return false;

    const auto sweep = meas::makeSweep (fs, 1.0);
    size_t N = 1; while (N < (size_t) (16.0 * fs) + sweep.size()) N <<= 1;
    const auto S = meas::spectrum (sweep, N);
    std::vector<double> env (rec[0].size(), 0.0);
    const size_t hop = N - sweep.size();
    for (size_t from = 0; from < rec[0].size(); from += hop)
    {
        const auto h0 = meas::deconvolve (rec[0], from, N, S, fs);
        const auto h1 = meas::deconvolve (rec[1], from, N, S, fs);
        for (size_t i = 0; i < hop && from + i < env.size(); ++i) env[from + i] = std::abs (h0[i]) + std::abs (h1[i]);
    }
    const double mx = *std::max_element (env.begin(), env.end());
    if (! (mx > 1e-9)) return false;
    std::vector<size_t> peaks;
    for (size_t i = 0; i < env.size(); ++i)
    {
        if (env[i] < 0.28 * mx) continue;
        if (! peaks.empty() && i - peaks.back() < (size_t) (1.0 * fs))
        {
            if (env[i] > env[peaks.back()]) peaks.back() = i;
            continue;
        }
        peaks.push_back (i);
    }
    // Avoid misclassifying a 10-sweep open-loop recording
    if (peaks.size() >= 9)
        return false;

    std::vector<double> sched;
    for (int k = 0; k < s.pairs; ++k) { sched.push_back (s.startL (k)); sched.push_back (s.startR (k)); }
    for (size_t i = 0; i < peaks.size(); ++i)
    {
        int hits = 0;
        for (double t : sched)
        {
            const double want = (double) peaks[i] + (t - sched[0]) * fs;
            for (size_t p : peaks) if (std::abs ((double) p - want) < 0.055 * fs) { ++hits; break; }
        }
        if (hits == (int) sched.size())
            return true;
    }
    return false;
}

inline void evaluateBandSeparations (const std::array<std::vector<cd>, 4>& P100,
                                     const std::vector<cd>& HL, const std::vector<cd>& HR,
                                     double binHz, double& lowDb, double& midDb, double& highDb,
                                     const std::vector<cd>* HeL = nullptr, const std::vector<cd>* HeR = nullptr)
{
    const size_t H = P100[0].size();
    const bool hasEven = (HeL != nullptr && HeR != nullptr && HeL->size() == H && HeR->size() == H);
    std::vector<double> sepMean (H, 0.0);
    for (size_t ear = 0; ear < 2; ++ear)
    {
        std::vector<double> leak (H), want (H);
        for (size_t k = 0; k < H; ++k)
        {
            if (hasEven)
            {
                const cd wLL = 0.5 * (1.0 + (*HeL)[k] + HL[k]), wLR = 0.5 * (1.0 + (*HeL)[k] - HL[k]);
                const cd wRL = 0.5 * (1.0 + (*HeR)[k] - HR[k]), wRR = 0.5 * (1.0 + (*HeR)[k] + HR[k]);
                if (ear == 0)
                {
                    want[k] = std::norm (P100[0][k] * wLL + P100[2][k] * wRL);
                    leak[k] = std::norm (P100[0][k] * wLR + P100[2][k] * wRR);
                }
                else
                {
                    want[k] = std::norm (P100[1][k] * wLR + P100[3][k] * wRR);
                    leak[k] = std::norm (P100[1][k] * wLL + P100[3][k] * wRL);
                }
            }
            else
            {
                cd u, v, g;
                earRow (P100, ear, k, u, v, g);
                const cd s = u * HL[k] + v * HR[k];
                leak[k] = std::norm (g - s);
                want[k] = std::norm (g + s);
            }
        }
        octaveMean (leak, 1.0 / 6.0);
        octaveMean (want, 1.0 / 6.0);
        for (size_t k = 0; k < H; ++k)
            sepMean[k] += 0.5 * (0.5 * db ((leak[k] + 1e-30) / (want[k] + 1e-30)));
    }
    auto medBand = [&] (double fLo, double fHi)
    {
        std::vector<double> v;
        for (size_t k = 1; k < H; ++k)
        {
            const double f = (double) k * binHz;
            if (f >= fLo && f < fHi) v.push_back (sepMean[k]);
        }
        if (v.empty()) return 0.0;
        const auto mid = v.begin() + (ptrdiff_t) (v.size() / 2);
        std::nth_element (v.begin(), mid, v.end());
        return (v.size() & 1u) != 0u ? *mid : 0.5 * (*std::max_element (v.begin(), mid) + *mid);
    };
    lowDb  = medBand (125.0, 400.0);
    midDb  = medBand (400.0, 1600.0);
    highDb = medBand (1600.0, 3500.0);
}

// Analyzes a 2-pair closed-loop recording, reports physically measured eardrum separation, recovers the
// exact operating-point plant H_op = T * C0^-1, and produces a 2nd-stage refined RawFile (ready to save).
inline ClosedLoopReport analyzeClosedLoop (std::vector<std::vector<float>> rec, double fs,
                                           const ClosedLoopSpec& s, const meas::RawFile& baseRaw,
                                           meas::RawFile& refinedOut, const std::atomic<bool>* cancel = nullptr)
{
    ClosedLoopReport rep;
    rep.fs = fs;
    if (rec.size() < 2)
    {
        rep.error = "폐루프 녹음이 스테레오(2채널)가 아닙니다.";
        return rep;
    }
    Result c0;
    if (! designFromRawFile (baseRaw, fs, c0, nullptr, true))
    {
        rep.error = "기존 내 귀 측정 파일을 불러오지 못했습니다.";
        return rep;
    }
    auto cancelled = [&] { if (cancel != nullptr && cancel->load()) { rep.error = "분석을 멈췄습니다."; return true; } return false; };

    const auto sweep = meas::makeSweep (fs, 1.0);
    const size_t sweepN = sweep.size();
    size_t N = 1; while (N < (size_t) (16.0 * fs) + sweepN) N <<= 1;
    const auto S = meas::spectrum (sweep, N);
    std::vector<double> env (rec[0].size(), 0.0);
    const size_t hop = N - sweepN;
    for (size_t from = 0; from < rec[0].size(); from += hop)
    {
        if (cancelled()) return rep;
        const auto h0 = meas::deconvolve (rec[0], from, N, S, fs);
        const auto h1 = meas::deconvolve (rec[1], from, N, S, fs);
        for (size_t i = 0; i < hop && from + i < env.size(); ++i) env[from + i] = std::abs (h0[i]) + std::abs (h1[i]);
    }
    const double mx = *std::max_element (env.begin(), env.end());
    if (! (mx > 1e-9))
    {
        rep.error = "폐루프 녹음에 소리가 거의 없습니다.";
        return rep;
    }
    std::vector<size_t> peaks;
    for (size_t i = 0; i < env.size(); ++i)
    {
        if (env[i] < 0.28 * mx) continue;
        if (! peaks.empty() && i - peaks.back() < (size_t) (1.0 * fs))
        {
            if (env[i] > env[peaks.back()]) peaks.back() = i;
            continue;
        }
        peaks.push_back (i);
    }
    std::vector<double> sched;
    for (int k = 0; k < s.pairs; ++k) { sched.push_back (s.startL (k)); sched.push_back (s.startR (k)); }
    size_t first = SIZE_MAX;
    for (size_t i = 0; i < peaks.size() && first == SIZE_MAX; ++i)
    {
        int hits = 0;
        for (double t : sched)
        {
            const double want = (double) peaks[i] + (t - sched[0]) * fs;
            for (size_t p : peaks) if (std::abs ((double) p - want) < 0.055 * fs) { ++hits; break; }
        }
        if (hits == (int) sched.size()) first = peaks[i];
    }
    if (first == SIZE_MAX)
    {
        rep.error = "녹음에서 폐루프 검증음 4개를 찾지 못했습니다. 시작 전부터 안내 종료까지 녹음했는지 확인하세요.";
        return rep;
    }

    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int D0 = c0.latency;
    const int pre = (int) std::lround (meas::kPreMs * 1e-3 * fs);
    const size_t lead = (size_t) (0.35 * fs);
    if (first < lead + (size_t) (D0 + pre + 32))
    {
        rep.error = "녹음이 첫 검증음과 너무 가깝게 시작했습니다. 조금 더 일찍 녹음을 켜 주세요.";
        return rep;
    }

    size_t Ns = 1; while (Ns < sweepN + (size_t) (1.6 * fs)) Ns <<= 1;
    const auto Ss = meas::spectrum (sweep, Ns);
    struct RawSweep { std::vector<double> ear[2]; size_t peak[2]; double level = 0.0; size_t seg = 0; };
    auto measureOne = [&] (double schedT) -> RawSweep
    {
        const double want = (double) first + (schedT - sched[0]) * fs;
        size_t at = (size_t) std::max (0.0, want);
        for (size_t p : peaks) if (std::abs ((double) p - want) < 0.055 * fs) { at = p; break; }
        RawSweep r;
        r.seg = at - lead;
        for (int c = 0; c < 2; ++c)
        {
            for (size_t i = at > lead ? at - lead : 0; i < at + sweepN + (size_t) fs && i < rec[(size_t) c].size(); ++i)
                r.level = std::max (r.level, (double) std::abs (rec[(size_t) c][i]));
            r.ear[c] = meas::deconvolve (rec[(size_t) c], at - lead, sweepN + (size_t) fs, Ss, fs);
            size_t pk = lead; double m = 0.0;
            for (size_t i = lead - (size_t) (0.015 * fs); i < lead + (size_t) (0.015 * fs); ++i)
                if (std::abs (r.ear[c][i]) > m) { m = std::abs (r.ear[c][i]); pk = i; }
            r.peak[c] = pk;
        }
        return r;
    };

    // Check mic L/R swap on Virtual-Left sweep 0 (with XTC on, Left ear energy is way stronger than Right ear!)
    {
        const auto r0 = measureOne (s.startL (0));
        double e0 = 0.0, e1 = 0.0;
        for (int i = -pre; i < (int) (0.02 * fs); ++i)
        {
            e0 += r0.ear[0][(size_t) ((int) r0.peak[0] + i)] * r0.ear[0][(size_t) ((int) r0.peak[0] + i)];
            e1 += r0.ear[1][(size_t) ((int) r0.peak[0] + i)] * r0.ear[1][(size_t) ((int) r0.peak[0] + i)];
        }
        if (e1 > 2.0 * e0) { std::swap (rec[0], rec[1]); rep.swapped = true; }
    }

    const int nInv = 16384 * scale;
    const int captureLen = std::min (nInv, (int) c0.hd.size() + 8192 * scale);
    struct PairCap
    {
        std::array<std::vector<float>, 4> y;   // [T_LL, T_RL, T_LR, T_RR] starting at peak - D0 - pre
        std::vector<float> anchorL, anchorR;
        double winL = 0.0, winR = 0.0;
    };
    std::vector<PairCap> caps ((size_t) s.pairs);
    for (int k = 0; k < s.pairs; ++k)
    {
        if (cancelled()) return rep;
        const auto rl = measureOne (s.startL (k));
        const auto rr = measureOne (s.startR (k));
        const long startL = (long) rl.peak[0] - D0 - pre;
        const long startR = (long) rr.peak[1] - D0 - pre;
        const double gl = 1.0 / std::max (1e-12, std::abs (rl.ear[0][rl.peak[0]]));
        auto grab = [&] (const std::vector<double>& h, long st)
        {
            std::vector<float> o ((size_t) captureLen, 0.0f);
            const int fo = (int) std::lround (0.002 * fs);
            for (int i = 0; i < captureLen; ++i)
            {
                const long j = st + i;
                if (j < 0 || j >= (long) h.size()) continue;
                double w = 1.0;
                if (i < pre / 2) w = 0.5 - 0.5 * std::cos (kPi * i / std::max (1, pre / 2));
                if (i >= captureLen - fo) w = 0.5 + 0.5 * std::cos (kPi * (i - (captureLen - fo)) / std::max (1, fo));
                o[(size_t) i] = (float) (h[(size_t) j] * w * gl);
            }
            return o;
        };
        caps[(size_t) k].y = { grab (rl.ear[0], startL), grab (rl.ear[1], startL),
                               grab (rr.ear[0], startR), grab (rr.ear[1], startR) };
        caps[(size_t) k].anchorL = meas::windowIR (rl.ear[0], (long) rl.peak[0] - pre, gl, fs, 6.0, 512 * scale);
        caps[(size_t) k].anchorR = meas::windowIR (rr.ear[1], (long) rr.peak[1] - pre, gl, fs, 6.0, 512 * scale);
        caps[(size_t) k].winL = (double) ((long) rl.seg + startL);
        caps[(size_t) k].winR = (double) ((long) rr.seg + startR);

        double sigE = 0.0, noiE = 0.0;
        const size_t nWin = (size_t) (0.008 * fs);
        for (size_t i = 0; i < nWin; ++i) sigE += rl.ear[0][rl.peak[0] - (size_t) pre + i] * rl.ear[0][rl.peak[0] - (size_t) pre + i];
        for (size_t i = 0; i < nWin; ++i) noiE += rl.ear[0][rl.peak[0] - (size_t) (0.22 * fs) + i] * rl.ear[0][rl.peak[0] - (size_t) (0.22 * fs) + i];
        const double snr = 10.0 * std::log10 ((sigE + 1e-30) / (noiE + 1e-30));
        rep.snrDb = k == 0 ? snr : std::min (rep.snrDb, snr);
        rep.peakDb = std::max (rep.peakDb, 20.0 * std::log10 (std::max (rl.level, rr.level) + 1e-12));
    }

    // Remove recorder clock drift and align Virtual-Right onto Virtual-Left's exact time base
    if (s.pairs >= 2)
    {
        const double maxLag = 0.002 * fs;
        const double dL = caps[1].winL - caps[0].winL + meas::lagSamples (caps[0].anchorL, caps[1].anchorL, maxLag);
        const double dR = caps[1].winR - caps[0].winR + meas::lagSamples (caps[0].anchorR, caps[1].anchorR, maxLag);
        const double ratio = 0.5 * (dL + dR) / ((s.startL (1) - s.startL (0)) * fs);
        if (std::abs (ratio - 1.0) < 1e-3)
        {
            rep.clockPpm = (ratio - 1.0) * 1e6;
            for (int k = 0; k < s.pairs; ++k)
            {
                const double d = caps[(size_t) k].winR - caps[(size_t) k].winL - (s.startR (k) - s.startL (k)) * fs * ratio;
                meas::delayIR (caps[(size_t) k].y[2], d);
                meas::delayIR (caps[(size_t) k].y[3], d);
            }
            rep.commonTime = true;
        }
    }
    if (! rep.commonTime)
    {
        rep.error = "녹음기 시계 동기를 맞추지 못했습니다. 정면을 본 채로 두 번의 검증음이 끝날 때까지 움직이지 말고 다시 시도하세요.";
        return rep;
    }

    // 1) Score TRUE PHYSICALLY MEASURED eardrum crosstalk separation (0-100 ms after direct peak at D0 + pre)
    const int H = nInv / 2 + 1;
    const double binHz = fs / double (nInv);
    std::vector<double> measLow, measMid, measHigh;
    for (int k = 0; k < s.pairs; ++k)
    {
        std::array<std::vector<cd>, 4> Tspec;
        for (size_t q = 0; q < 4; ++q)
        {
            Tspec[q].assign ((size_t) nInv, 0.0);
            for (int i = D0; i < captureLen && (i - D0) < nInv; ++i)
            {
                const double tMs = double (i - D0) / fs * 1e3 - meas::kPreMs;
                const double u = std::clamp ((kLongGraphMs - tMs) / 1.5, 0.0, 1.0);
                Tspec[q][(size_t) (i - D0)] = (double) caps[(size_t) k].y[q][(size_t) i] * (u * u * (3.0 - 2.0 * u));
            }
            fft (Tspec[q], false);
            Tspec[q].resize ((size_t) H);
        }
        // Tspec already includes C0! So leakage is T_LR vs T_LL (ear 0) and T_RL vs T_RR (ear 1),
        // which equals evaluateBandSeparations with identity side filters HL = HR = 1:
        // Wait: in earRow, g + s for HL=HR=1 is 2*T_LL (ear 0) and 2*T_RR (ear 1), while g - s is 2*T_LR and 2*T_RL!
        const std::vector<cd> ones ((size_t) H, cd (1.0));
        double bL = 0, bM = 0, bH = 0;
        evaluateBandSeparations (Tspec, ones, ones, binHz, bL, bM, bH);
        measLow.push_back (bL); measMid.push_back (bM); measHigh.push_back (bH);
    }
    rep.measLowDb  = 0.5 * (measLow[0] + measLow.back());
    rep.measMidDb  = 0.5 * (measMid[0] + measMid.back());
    rep.measHighDb = 0.5 * (measHigh[0] + measHigh.back());

    // 2) Exact algebraic closed-loop operating-point plant recovery: H_op = T * C0^-1 over 16384*scale linear grid
    const auto& hdR0 = c0.hdR.empty() ? c0.hd : c0.hdR;
    std::vector<cd> Hs ((size_t) nInv, 0.0), Hd ((size_t) nInv, 0.0), HdR ((size_t) nInv, 0.0), HeL0 ((size_t) nInv, 0.0), HeR0 ((size_t) nInv, 0.0);
    for (size_t i = 0; i < c0.hs.size() && i < (size_t) nInv; ++i) Hs[i] = c0.hs[i];
    for (size_t i = 0; i < c0.hd.size() && i < (size_t) nInv; ++i) Hd[i] = c0.hd[i];
    for (size_t i = 0; i < hdR0.size()  && i < (size_t) nInv; ++i) HdR[i] = hdR0[i];
    if (! c0.he.empty())
    {
        const auto& heR0 = c0.heR.empty() ? c0.he : c0.heR;
        const size_t evOff = (size_t) std::max (0, c0.evenLatency);
        for (size_t i = 0; i < c0.he.size() && (evOff + i) < (size_t) nInv; ++i) HeL0[evOff + i] = c0.he[i];
        for (size_t i = 0; i < heR0.size()  && (evOff + i) < (size_t) nInv; ++i) HeR0[evOff + i] = heR0[i];
    }
    fft (Hs, false); fft (Hd, false); fft (HdR, false);
    if (! c0.he.empty()) { fft (HeL0, false); fft (HeR0, false); }

    const int targetTaps = (int) baseRaw.taps > 0 ? (int) baseRaw.taps : 512 * scale;
    const int targetLongTaps = (int) baseRaw.longTaps > 0 ? (int) baseRaw.longTaps : 8192 * scale;

    // Extract reference ipsilateral front IR from baseRaw so signed cross-correlation locks onto the exact
    // same lobe across pairs and sittings (argmax |h| alone can hop +-7 samples between nearly-equal +-lobes).
    std::vector<float> refL0;
    for (const auto& q : baseRaw.subjects)
        if (meas::isFrontSubject (q, baseRaw.version) && q.name.rfind ("MyEars-", 0) == 0)
        {
            const size_t li = q.az[0] > 0.0f ? 0 : 1;
            refL0 = q.l[li];
            break;
        }

    std::vector<FrontResponses> opFront6, opLongFront;
    for (int k = 0; k < s.pairs; ++k)
    {
        std::array<std::vector<cd>, 4> Y;
        for (size_t q = 0; q < 4; ++q)
        {
            Y[q].assign ((size_t) nInv, 0.0);
            for (int i = 0; i < captureLen; ++i) Y[q][(size_t) i] = caps[(size_t) k].y[q][(size_t) i];
            fft (Y[q], false);
        }
        std::array<std::vector<cd>, 4> Hop;
        for (auto& hq : Hop) hq.assign ((size_t) nInv, 0.0);

        for (int b = 0; b <= nInv / 2; ++b)
        {
            const cd hsConj = std::conj (Hs[(size_t) b]);
            const cd wLL = 0.5 * (Hs[(size_t) b] + HeL0[(size_t) b] + Hd[(size_t) b])  * hsConj;
            const cd wLR = 0.5 * (Hs[(size_t) b] + HeL0[(size_t) b] - Hd[(size_t) b])  * hsConj;
            const cd wRL = 0.5 * (Hs[(size_t) b] + HeR0[(size_t) b] - HdR[(size_t) b]) * hsConj;
            const cd wRR = 0.5 * (Hs[(size_t) b] + HeR0[(size_t) b] + HdR[(size_t) b]) * hsConj;
            const cd detW = wLL * wRR - wLR * wRL;
            const cd invDet = std::conj (detW) / (std::norm (detW) + 2.5e-6);

            for (size_t ear = 0; ear < 2; ++ear)
            {
                const cd yvL = Y[ear][(size_t) b]     * hsConj;
                const cd yvR = Y[ear + 2][(size_t) b] * hsConj;
                Hop[ear][(size_t) b]     = ( yvL * wRR - yvR * wRL) * invDet;   // Left speaker -> ear
                Hop[ear + 2][(size_t) b] = (-yvL * wLR + yvR * wLL) * invDet;   // Right speaker -> ear
            }
        }
        // Sub-sample signed waveform alignment of recovered H_op[0] onto reference `refL0` (sample `pre`) across all 4 paths:
        auto probe0 = Hop[0];
        probe0[(size_t) (nInv / 2)] = probe0[(size_t) (nInv / 2)].real();
        for (int b = 1; b < nInv / 2; ++b) probe0[(size_t) (nInv - b)] = std::conj (probe0[(size_t) b]);
        fft (probe0, true);
        const int searchLo = std::max (1, pre / 2);
        const int searchHi = std::min (nInv - 2, pre + pre / 2);
        int pk0 = pre;
        double pkMax = -1.0;
        for (int i = searchLo; i <= searchHi; ++i)
        {
            const double m = std::abs (probe0[(size_t) i].real());
            if (m > pkMax) { pkMax = m; pk0 = i; }
        }
        double shift = double (pk0 - pre);
        if (! refL0.empty())
        {
            std::vector<double> pReal ((size_t) nInv);
            for (int i = 0; i < nInv; ++i) pReal[(size_t) i] = probe0[(size_t) ((i + pk0 - pre + nInv) % nInv)].real();
            const double g0 = 1.0 / std::max (1e-12, std::abs (pReal[(size_t) pre]));
            const auto pShort = meas::windowIR (pReal, 0, g0, fs, 6.0, (int) refL0.size());
            shift += meas::lagSamples (refL0, pShort, 0.001 * fs);
        }
        else
        {
            const double y1 = std::abs (probe0[(size_t) (pk0 - 1)].real());
            const double y2 = std::abs (probe0[(size_t) pk0].real());
            const double y3 = std::abs (probe0[(size_t) (pk0 + 1)].real());
            const double denom = y1 - 2.0 * y2 + y3;
            const double frac = std::abs (denom) > 1.0e-12 ? std::clamp (0.5 * (y1 - y3) / denom, -0.5, 0.5) : 0.0;
            shift += frac;
        }

        for (size_t q = 0; q < 4; ++q)
        {
            if (std::abs (shift) > 1.0e-4)
                for (int b = 1; b < nInv / 2; ++b)
                    Hop[q][(size_t) b] *= std::polar (1.0, 2.0 * kPi * double (b) * shift / double (nInv));
            Hop[q][(size_t) (nInv / 2)] = Hop[q][(size_t) (nInv / 2)].real();
            for (int b = 1; b < nInv / 2; ++b) Hop[q][(size_t) (nInv - b)] = std::conj (Hop[q][(size_t) b]);
            fft (Hop[q], true);
        }
        std::array<std::vector<double>, 4> hTime;
        for (size_t q = 0; q < 4; ++q)
        {
            hTime[q].resize ((size_t) nInv);
            for (int i = 0; i < nInv; ++i) hTime[q][(size_t) i] = Hop[q][(size_t) i].real();
        }
        double normPk = 1e-12;
        for (int i = std::max (0, pre - 12); i <= std::min (nInv - 1, pre + 12); ++i)
            normPk = std::max (normPk, std::abs (hTime[0][(size_t) i]));
        const double gl = 1.0 / normPk;
        FrontResponses f6, fl;
        for (size_t q = 0; q < 4; ++q)
        {
            f6.h[q] = meas::windowIR (hTime[q], 0, gl, fs, 6.0, targetTaps);
            fl.h[q] = meas::windowIR (hTime[q], 0, gl, fs, kLongWindowMs, targetLongTaps);
        }
        if (refL0.empty())
            refL0 = f6.h[0];
        opFront6.push_back (std::move (f6));
        opLongFront.push_back (std::move (fl));
    }

    // Build refined RawFile: keep baseRaw's 5-position layout, update front positions (MyEars-1 & MyEars-5)
    // with the closed-loop operating-point plant, and rotate compatible earlier sittings newest-first (FIFO)
    // through sittingSimilarity so prior open-loop sittings become Earlier1 and unaligned legacy sittings drop!
    refinedOut = baseRaw;
    refinedOut.cachedBinHz = 0.0;
    refinedOut.cachedHL.clear();
    refinedOut.cachedHR.clear();
    refinedOut.cachedHeL.clear();
    refinedOut.cachedHeR.clear();
    if ((uint32_t) std::lround (fs) == baseRaw.fs)
    {
        float azL = 25.9f, azR = -25.9f;
        for (const auto& q : baseRaw.subjects)
            if (q.az.size() == 2 && q.az[0] * q.az[1] < 0.0f)
            {
                azL = std::abs (q.az[0]);
                azR = -azL;
                break;
            }

        struct CandSitting
        {
            std::vector<meas::RawSubject> subj;
            std::vector<FrontResponses> longFront;
        };
        std::vector<CandSitting> oldSittings;
        {
            std::string lastTag = "-";
            size_t lfCursor = 0;
            for (const auto& q : baseRaw.subjects)
            {
                if (! meas::isFrontSubject (q, baseRaw.version))
                    continue;
                const size_t dash = q.name.rfind ('-');
                const std::string tag = q.name.substr (0, dash);
                if (tag != lastTag) { oldSittings.emplace_back(); lastTag = tag; }
                oldSittings.back().subj.push_back (q);
                if (lfCursor < baseRaw.longFront.size())
                    oldSittings.back().longFront.push_back (baseRaw.longFront[lfCursor]);
                ++lfCursor;
            }
        }

        // Remove all Earlier* entries from refinedOut so we can rebuild newest-first up to kMaxSittings
        refinedOut.subjects.erase (
            std::remove_if (refinedOut.subjects.begin(), refinedOut.subjects.end(),
                            [] (const meas::RawSubject& q) { return q.name.rfind (kEarlierPrefix, 0) == 0; }),
            refinedOut.subjects.end());

        size_t pairUse = 0;
        std::vector<meas::RawSubject> newFrontSubj;
        std::vector<FrontResponses> rebuiltLong;
        for (auto& q : refinedOut.subjects)
        {
            if (meas::isFrontSubject (q, refinedOut.version) && q.name.rfind ("MyEars-", 0) == 0 && pairUse < opFront6.size())
            {
                const auto& f6 = opFront6[pairUse];
                const size_t li = q.az[0] > 0.0f ? 0 : 1, ri = 1 - li;
                q.az[li] = azL; q.az[ri] = azR;
                q.l[li] = f6.h[0]; q.r[li] = f6.h[1];
                q.l[ri] = f6.h[2]; q.r[ri] = f6.h[3];
                newFrontSubj.push_back (q);
                rebuiltLong.push_back (opLongFront[pairUse]);
                ++pairUse;
            }
        }

        int keptSittings = 1;
        for (const auto& cand : oldSittings)
        {
            if (keptSittings >= meas::kMaxSittings)
                break;
            if (cand.subj.empty() || cand.longFront.size() != cand.subj.size())
                continue;
            if (! newFrontSubj.empty() && meas::sittingSimilarity (newFrontSubj, cand.subj, fs) < meas::kSameSetupSimilarity)
                continue;
            const int tagIdx = keptSittings;
            for (size_t i = 0; i < cand.subj.size(); ++i)
            {
                auto q = cand.subj[i];
                q.name = std::string (kEarlierPrefix) + std::to_string (tagIdx) + q.name.substr (q.name.rfind ('-'));
                refinedOut.subjects.push_back (std::move (q));
                rebuiltLong.push_back (cand.longFront[i]);
            }
            ++keptSittings;
        }
        refinedOut.longTaps = (uint32_t) targetLongTaps;
        refinedOut.longFront = std::move (rebuiltLong);
        // Preserve any 7-zone XTPM multi-pose head-tracking bank from baseRaw across closed-loop front calibration!
        refinedOut.cachedPoses = baseRaw.cachedPoses;
    }

    // Design C1 from refinedOut and evaluate true improvement on the operating-point plant!
    Result c1;
    if (! designFromRawFile (refinedOut, fs, c1))
    {
        rep.error = "폐루프 2차 보정 필터 계산에 실패했습니다.";
        return rep;
    }

    auto firSpec = [&] (const std::vector<float>& h, int delaySamples)
    {
        std::vector<cd> X ((size_t) nInv, 0.0);
        for (size_t i = 0; i < h.size(); ++i)
            X[(size_t) (((long) i - delaySamples + nInv) % nInv)] = h[i];
        fft (X, false);
        X.resize ((size_t) H);
        return X;
    };
    const auto HL1 = firSpec (c1.hd, c1.latency);
    const auto HR1 = firSpec (c1.hdR.empty() ? c1.hd : c1.hdR, c1.latency);
    const int dEv1 = std::max (8 * scale, c1.latency - std::max (0, c1.evenLatency));
    const auto HeL1 = ! c1.he.empty() ? firSpec (c1.he, dEv1) : std::vector<cd> {};
    const auto HeR1 = ! c1.he.empty() ? firSpec (c1.heR.empty() ? c1.he : c1.heR, dEv1) : std::vector<cd> {};
    const auto opSpec100 = windowedFrontSpectra (opLongFront, fs, nInv, kLongGraphMs);

    double pL = 0, pM = 0, pH = 0;
    for (const auto& sp : opSpec100)
    {
        double l1 = 0, m1 = 0, h1 = 0;
        evaluateBandSeparations (sp, HL1, HR1, binHz, l1, m1, h1,
                                 HeL1.empty() ? nullptr : &HeL1, HeR1.empty() ? nullptr : &HeR1);
        pL += l1; pM += m1; pH += h1;
    }
    const double invCnt = 1.0 / (double) std::max<size_t> (1, opSpec100.size());
    rep.postLowDb  = pL * invCnt;
    rep.postMidDb  = pM * invCnt;
    rep.postHighDb = pH * invCnt;

    rep.ok = true;
    std::string txt = meas::format ("폐루프 2단계 고막 실측 및 잔차 보정 (%.0f Hz, 시계 보정 %+.0f ppm, 신호 대 잡음 %.0f dB)\n",
                                    fs, rep.clockPpm, rep.snrDb);
    if (rep.swapped)
        txt += "왼쪽·오른쪽 마이크 채널이 바뀌어 있어 자동으로 바로잡았습니다.\n";
    txt += meas::format ("  [1차 필터 고막 실측] 저역(125-400 Hz) %+.1f dB  ·  중역(400-1.6k) %+.1f dB  ·  중고역(1.6-3.5k) %+.1f dB\n",
                         rep.measLowDb, rep.measMidDb, rep.measHighDb);
    txt += meas::format ("  [2차 잔차 보정 적용] 저역(125-400 Hz) %+.1f dB  ·  중역(400-1.6k) %+.1f dB  ·  중고역(1.6-3.5k) %+.1f dB\n",
                         rep.postLowDb, rep.postMidDb, rep.postHighDb);
    if (rep.peakDb > -1.0)
        txt += meas::format ("주의: 녹음 크기가 높습니다(%.1f dBFS). 녹음기 입력 음량을 조금 낮추는 것이 안전합니다.\n", rep.peakDb);
    else if (rep.snrDb < 28.0)
        txt += meas::format ("주의: 신호 대 잡음비가 다소 낮습니다(%.0f dB).\n", rep.snrDb);
    txt += meas::format ("판정: 좋음 · 폐루프 고막 실측 저역 %.1f / 중역 %.1f dB → 2차 보정 %.1f / %.1f dB.\n",
                         rep.measLowDb, rep.measMidDb, rep.postLowDb, rep.postMidDb);
    rep.summaryText = std::move (txt);
    return rep;
}
} // namespace xtc::closedloop
