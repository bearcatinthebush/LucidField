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
    int    pairs    = 2;       // 2 repeated front pairs -> exact clock-drift ppm + cross-pair coherence & holdout validation
    double levelDb  = -15.0;   // peak output level (dBFS) after C0 pre-convolution
    double wait     = 15.0;    // countdown before first sweep
    double leadSec  = 2.0;
    double sweepSec = 3.0;
    double gapLRSec = 1.80;
    double pauseSec = 5.0;
    double tailSec  = 1.8;

    static ClosedLoopSpec makeInlineUsb() noexcept
    {
        ClosedLoopSpec s;
        s.wait     = 0.0;      // frontal pose lock already gated before firing!
        s.leadSec  = 0.65;     // > 0.35 s lead + 0.22 s pre-sweep noise window
        s.sweepSec = 2.20;     // full 20 Hz-20 kHz high-SNR sweep
        s.gapLRSec = 1.25;     // > 1.05 s linear deconvolution decay window
        s.pauseSec = 1.80;     // > 1.05 s R-decay + 0.22 s next-pair noise window
        s.tailSec  = 1.15;     // total = 0.65 + 7.45 + (4.40 + 1.25) + 1.15 = 14.90 s!
        return s;
    }

    double period() const noexcept { return 2.0 * sweepSec + gapLRSec + pauseSec; }
    double startL (int k) const noexcept { return wait + leadSec + k * period(); }
    double startR (int k) const noexcept { return startL (k) + sweepSec + gapLRSec; }
    double cueAt  (int k) const noexcept { return startR (k) + sweepSec + 1.05; }
    double length() const noexcept { return wait + leadSec + (pairs > 0 ? (pairs - 1) * period() + 2.0 * sweepSec + gapLRSec : 0.0) + tailSec; }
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
    // v1.8.0 Coherent ILC cross-pair validation metrics:
    bool   applied       = false;
    double unseenGainDb  = 0.0;
    double meanCoherence = 0.0;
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

struct RuntimeDesignOpts
{
    bool        highBandAllPass      = true;
    bool        highBandDirectMag    = true;   // 41-5: explicit 1:1 parity with Params::highBandDirectMag
    bool        extendedBassTail     = true;
    int         delay48k             = 384;
    double      roomInvariantMix     = 0.0;
    double      halfAngleDegOverride = 0.0;   // > 0 overrides raw.poseHalfAngleDeg
    double      distCmOverride       = 0.0;   // > 0 overrides raw.poseDistCm
    std::string roomHistoryPathUtf8;          // optional room-history.bin path for multi-day mix parity
};

inline bool designFromRawFile (const meas::RawFile& raw, double fs, Result& outRes,
                               MeasuredSet* outSet = nullptr, bool useStoredCache = false,
                               bool applyClosedLoop = true, const RuntimeDesignOpts& opts = {})
{
    const auto blob = serializeRawNoCache (raw);
    if (blob.empty())
        return false;

    MeasuredSet ms;
    if (! loadMeasuredSet (blob.data(), blob.size(), ms, true) || ms.empty())
        return false;

    const bool defaultFineRuntime = opts.extendedBassTail && opts.delay48k == 384;
    if (useStoredCache && defaultFineRuntime && ! raw.cachedTagLegacy && ! raw.cachedHL.empty()
        && raw.cachedHL.size() == raw.cachedHR.size() && raw.cachedBinHz > 0.0)
    {
        ms.cachedFineBinHz = raw.cachedBinHz;
        ms.cachedFineHL = raw.cachedHL;
        ms.cachedFineHR = raw.cachedHR;
    }
    if (raw.hasPoseGeometry)
    {
        ms.hasPoseGeometry  = true;
        ms.poseHalfAngleDeg = raw.poseHalfAngleDeg;
        ms.poseDistCm       = raw.poseDistCm;
    }
    // Preserve XTCM mic-cal identity so attachRoomHistoryToMeasuredSet enforces strict 40-2 parity
    ms.micCalMask  = raw.micCalMask;
    ms.micCalHashL = raw.micCalHashL;
    ms.micCalHashR = raw.micCalHashR;
    if (opts.roomInvariantMix > 0.01 && ! opts.roomHistoryPathUtf8.empty())
        meas::attachRoomHistoryToMeasuredSet (opts.roomHistoryPathUtf8, ms);
    if (applyClosedLoop && raw.closedLoop.valid)
        ms.closedLoopResidual = raw.closedLoop;

    Params p;
    p.sampleRate       = fs;
    p.halfAngleDeg     = opts.halfAngleDegOverride > 1.0 ? opts.halfAngleDegOverride
                       : (raw.hasPoseGeometry ? raw.poseHalfAngleDeg : 25.9);
    p.distanceM        = opts.distCmOverride > 10.0 ? (0.01 * opts.distCmOverride)
                       : (raw.hasPoseGeometry ? (0.01 * raw.poseDistCm) : 2.0);
    p.measured         = &ms;
    p.headModel        = kMeasuredOriginalIndex;
    p.fitIterations    = kOwnEarsFitIterations;
    p.maxBoostDb       = 6.0;
    p.minGainDb        = xtc::kFineFloorDb;
    p.bassEnvelopeDb   = 12.0;
    p.delay48k         = opts.delay48k > 0 ? opts.delay48k : 384;
    p.finePerEar       = true;
    p.sideToneMatch    = kSideToneMatch;   // as in the plugin: this must be the filter that was playing
    p.sideNaturalHz    = kSideNaturalHz;
    p.highBandAllPass   = opts.highBandAllPass;
    p.highBandDirectMag = opts.highBandDirectMag;
    p.extendedBassTail  = opts.extendedBassTail;
    p.roomInvariantMix = std::clamp (opts.roomInvariantMix, 0.0, 1.0);
    p.applyClosedLoopResidual = applyClosedLoop;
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
                                    const meas::Prompts* pr = nullptr, const RuntimeDesignOpts& opts = {})
{
    Result c0;
    if (! designFromRawFile (baseRaw, fs, c0, nullptr, true, true, opts))
    {
        error = "기존 내 귀 측정 파일을 읽지 못해 폐루프 검증음을 만들 수 없습니다.";
        return false;
    }
    const auto& hdR = c0.hdR.empty() ? c0.hd : c0.hdR;
    const auto sw = meas::makeSweep (fs, 1.0, s.sweepSec);
    const auto cSw = linearConvolve (sw, c0.hs);
    const auto lSw = linearConvolve (sw, c0.hd);
    const auto rSw = linearConvolve (sw, hdR);
    const size_t mLen = std::max ({ cSw.size(), lSw.size(), rSw.size() });

    std::vector<double> vL_L (mLen, 0.0), vL_R (mLen, 0.0), vR_L (mLen, 0.0), vR_R (mLen, 0.0);
    double pk = 1.0e-12;
    for (size_t i = 0; i < mLen; ++i)
    {
        const double cs = i < cSw.size() ? cSw[i] : 0.0;
        const double ls = i < lSw.size() ? lSw[i] : 0.0;
        const double rs = i < rSw.size() ? rSw[i] : 0.0;
        vL_L[i] = 0.5 * (cs + ls);
        vL_R[i] = 0.5 * (cs - rs);
        vR_L[i] = 0.5 * (cs - ls);
        vR_R[i] = 0.5 * (cs + rs);
        pk = std::max ({ pk, std::abs (vL_L[i]), std::abs (vL_R[i]), std::abs (vR_L[i]), std::abs (vR_R[i]) });
    }
    const double scale = std::pow (10.0, s.levelDb / 20.0) / pk;
    for (auto* v : { &vL_L, &vL_R, &vR_L, &vR_R })
        for (auto& x : *v) x *= scale;

    double totalSec = s.length();
    if (pr != nullptr && ! pr->end.x.empty() && pr->end.fs > 0.0 && s.pairs > 0)
    {
        double pPk = 0.0; for (double v : pr->end.x) pPk = std::max (pPk, std::abs (v));
        if (pPk > 0.0)
        {
            size_t b = 0, e = pr->end.x.size();
            while (b < e && std::abs (pr->end.x[b]) < 0.01 * pPk) ++b;
            while (e > b && std::abs (pr->end.x[e - 1]) < 0.01 * pPk) --e;
            const double endDur = std::min (4.0, (double) (e - b) / pr->end.fs);
            totalSec = std::max (totalSec, s.cueAt (s.pairs - 1) + 0.8 + endDur + 0.25);
        }
    }
    const size_t totalN = (size_t) std::lround (totalSec * fs);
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
    if (s.leadSec >= 1.2)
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
            say (pr ? &pr->end : nullptr, tb + 0.8, totalSec - 0.15 - (tb + 0.8));
        }
    }
    // Gentle -78 dBFS HDMI/eARC keep-alive strictly outside sweeps and their +-0.30 s pre/post guard bands
    // so digital receivers never silence-gate between sweeps while leaving sweep SNR and noise floor bit-identical.
    {
        std::vector<uint8_t> keepMask (totalN, 1u);
        auto clearWindow = [&] (double tStart, double tEnd)
        {
            const size_t i0 = (size_t) std::max<long long> (0, (long long) std::floor (tStart * fs));
            const size_t i1 = std::min (totalN, (size_t) std::max<long long> (0, (long long) std::ceil (tEnd * fs)));
            for (size_t i = i0; i < i1; ++i) keepMask[i] = 0u;
        };
        const double swDur = (double) mLen / fs;
        for (int k = 0; k < s.pairs; ++k)
        {
            clearWindow (s.startL (k) - 0.30, s.startL (k) + swDur + 0.30);
            clearWindow (s.startR (k) - 0.30, s.startR (k) + swDur + 0.30);
        }
        uint32_t rng = 0x51A7C0DEu;
        constexpr float kKeepAmp = 1.2e-4f;
        for (size_t i = 0; i < totalN; ++i)
        {
            if (keepMask[i] == 0u) continue;
            rng = rng * 1664525u + 1013904223u;
            const float n = kKeepAmp * ((float) ((int32_t) (rng >> 8) - 0x800000) / (float) 0x800000);
            L[i] += n;
            R[i] += n;
        }
    }
    return true;
}

// Fast schedule detector: returns true when `rec` contains the 4-sweep closed-loop cadence for `s`.
inline bool isClosedLoopRecording (const std::vector<std::vector<float>>& rec, double fs, const ClosedLoopSpec& s = {})
{
    if (rec.size() < 2 || fs < 8000.0)
        return false;
    const double minSpan = (s.startR (s.pairs - 1) + s.sweepSec + 0.8 - s.startL (0)) * fs;
    if ((double) rec[0].size() < minSpan)
        return false;

    const auto sweep = meas::makeSweep (fs, 1.0, s.sweepSec);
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
                                     double binHz, double& lowDb, double& midDb, double& highDb)
{
    const size_t H = P100[0].size();
    std::vector<double> sepMean (H, 0.0);
    for (size_t ear = 0; ear < 2; ++ear)
    {
        std::vector<double> leak (H), want (H);
        for (size_t k = 0; k < H; ++k)
        {
            cd u, v, g;
            earRow (P100, ear, k, u, v, g);
            const cd s = u * HL[k] + v * HR[k];
            leak[k] = std::norm (g - s);
            want[k] = std::norm (g + s);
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
    if (rec.size() < 2 || rec[0].empty() || rec[1].empty() || fs < 8000.0)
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

    const auto sweep = meas::makeSweep (fs, 1.0, s.sweepSec);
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
    std::vector<cd> Hs ((size_t) nInv, 0.0), Hd ((size_t) nInv, 0.0), HdR ((size_t) nInv, 0.0);
    for (size_t i = 0; i < c0.hs.size() && i < (size_t) nInv; ++i) Hs[i] = c0.hs[i];
    for (size_t i = 0; i < c0.hd.size() && i < (size_t) nInv; ++i) Hd[i] = c0.hd[i];
    for (size_t i = 0; i < hdR0.size()  && i < (size_t) nInv; ++i) HdR[i] = hdR0[i];
    fft (Hs, false); fft (Hd, false); fft (HdR, false);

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
            const cd hLt = Hd[(size_t) b] * hsConj;
            const cd hRt = HdR[(size_t) b] * hsConj;
            const cd den = hLt + hRt;
            const cd invDen = std::conj (den) / (std::norm (den) + 1.0e-5);

            for (size_t ear = 0; ear < 2; ++ear)
            {
                const cd yvL = Y[ear][(size_t) b] * hsConj;
                const cd yvR = Y[ear + 2][(size_t) b] * hsConj;
                const cd g = yvL + yvR;
                const cd sd = yvL - yvR;
                Hop[ear][(size_t) b]     = (hRt * g + sd) * invDen;   // Left speaker -> ear
                Hop[ear + 2][(size_t) b] = (hLt * g - sd) * invDen;   // Right speaker -> ear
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
    // with the closed-loop operating-point plant. Front positions of earlier sittings (files until 2026-12-24) are left out.
    refinedOut = baseRaw;
    refinedOut.cachedBinHz = 0.0;
    refinedOut.cachedHL.clear();
    refinedOut.cachedHR.clear();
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

        refinedOut.subjects.erase (
            std::remove_if (refinedOut.subjects.begin(), refinedOut.subjects.end(),
                            [] (const meas::RawSubject& q) { return q.name.rfind (kEarlierPrefix, 0) == 0; }),
            refinedOut.subjects.end());

        size_t pairUse = 0;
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
                rebuiltLong.push_back (opLongFront[pairUse]);
                ++pairUse;
            }
        }

        refinedOut.longTaps = (uint32_t) targetLongTaps;
        refinedOut.longFront = std::move (rebuiltLong);
        // Preserve any XTPM multi-pose head-tracking bank from baseRaw across closed-loop front calibration!
        refinedOut.cachedPoses = baseRaw.cachedPoses;
    }

    // Design C1 from refinedOut and evaluate true improvement on the operating-point plant!
    Result c1;
    if (! designFromRawFile (refinedOut, fs, c1))
    {
        rep.error = "폐루프 2차 보정 필터 계산에 실패했습니다.";
        return rep;
    }

    auto firSpec = [&] (const std::vector<float>& h)
    {
        std::vector<cd> X ((size_t) nInv, 0.0);
        for (size_t i = 0; i < h.size(); ++i)
            X[(size_t) (((long) i - c1.latency + nInv) % nInv)] = h[i];
        fft (X, false);
        X.resize ((size_t) H);
        return X;
    };
    const auto HL1 = firSpec (c1.hd);
    const auto HR1 = firSpec (c1.hdR.empty() ? c1.hd : c1.hdR);
    const auto opSpec100 = windowedFrontSpectra (opLongFront, fs, nInv, kLongGraphMs);

    double pL = 0, pM = 0, pH = 0;
    for (const auto& sp : opSpec100)
    {
        double l1 = 0, m1 = 0, h1 = 0;
        evaluateBandSeparations (sp, HL1, HR1, binHz, l1, m1, h1);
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

//------------------------------------------------------------------------------
// Live Active-XTC & Head-Tracking Real-Ear Verification (read-only: never overwrites my-ears.xtch!).
// Plays raw L/R sweeps through the LIVE active LucidField engine (NO measuring-bypass flag!) so the
// listener can measure true physical in-ear crosstalk separation (dB) at ANY posture (front, +-4 cm,
// yaw) with 120 Hz Head Tracking ON vs OFF!
struct LiveVerifySpec
{
    int    pairs   = 2;
    double levelDb = -15.0;
    double wait    = 15.0;
    static constexpr double lead = 1.8, sweep = 2.2, gapLR = 1.40, pause = 2.20, tail = 1.5;

    // Distinct cadence: L->R = +3.60 s, period = 8.00 s (disjoint from tracking7 +3.55/11.35, quickFront2 +3.85/10.65, closedLoop +4.80/12.80)
    meas::Sequence toSequence() const
    {
        meas::Sequence s;
        s.protocol  = meas::Protocol::liveVerify;
        s.positions = pairs;
        s.levelDb   = levelDb;
        s.wait      = wait;
        s.leadSec   = lead;
        s.sweepSec  = sweep;
        s.gapLRSec  = gapLR;
        s.pauseSec  = pause;
        s.tailSec   = tail;
        return s;
    }
    double period() const { return 2.0 * sweep + gapLR + pause; }
    double startL (int k) const { return wait + lead + k * period(); }
    double startR (int k) const { return startL (k) + sweep + gapLR; }
    double length() const { return wait + lead + pairs * period() + tail; }
};

struct LiveVerifyPosture
{
    bool  valid      = false;
    bool  htOn       = false;
    bool  htLocked   = false;
    bool  xtcActive  = true;
    int   activeTaps = 0;
    float xCm        = 0.0f;
    float zCm        = 0.0f;
    float yawDeg     = 0.0f;
    float fps        = 0.0f;
};

struct LiveVerifyReport
{
    bool   ok      = false;
    bool   swapped = false;
    double fs      = 48000.0;
    double snrDb   = 0.0;
    double peakDb  = -120.0;
    // 6-band 1/6-oct median real-ear crosstalk (dB): 125-400, 400-1k, 1-1.6k, 1.6-2.5k, 2.5-3.5k, 3.5-8k Hz
    std::array<double, 6> sep100Db {};
    std::array<double, 6> sep6Db   {};
    // Core operating band (250-1000 Hz): 1:1 comparable to ear-measurement summary ("250-1000 Hz")
    double sepCore100Db = 0.0;
    double sepCore6Db   = 0.0;
    // Canonical 3-band mid (400-1600 Hz) & high (1600-3500 Hz) real-ear crosstalk (negative leakage dB; low = sep100Db[0])
    double sepMid100Db  = 0.0;
    double sepMid6Db    = 0.0;
    double sepHi100Db   = 0.0;
    double sepHi6Db     = 0.0;
    LiveVerifyPosture    posture {};
    uint32_t             micCalMask = 0;
    bool weak = false;               // XTC was on, and yet much more is left than there should be
    std::string error;
    std::string summaryText;
};

inline bool isLiveVerifyRecording (const std::vector<std::vector<float>>& rec, double fs,
                                   const LiveVerifySpec& spec = {})
{
    if (rec.size() < 2 || rec[0].empty() || fs < 8000.0) return false;
    const auto sweep = meas::makeSweep (fs, 1.0, LiveVerifySpec::sweep);
    const size_t sweepN = sweep.size();
    const double minSpan = (spec.pairs - 1) * spec.period() + LiveVerifySpec::sweep + LiveVerifySpec::gapLR + LiveVerifySpec::sweep;
    if ((double) rec[0].size() < minSpan * fs * 0.9) return false;

    size_t N = 1; while (N < (size_t) (16.0 * fs) + sweepN) N <<= 1;
    const auto S = meas::spectrum (sweep, N);
    std::vector<double> env (rec[0].size(), 0.0);
    const size_t hop = N - sweepN;
    for (size_t from = 0; from < rec[0].size(); from += hop)
    {
        const auto h0 = meas::deconvolve (rec[0], from, N, S, fs);
        const auto h1 = meas::deconvolve (rec[1], from, N, S, fs);
        for (size_t i = 0; i < hop && from + i < env.size(); ++i)
            env[from + i] = std::abs (h0[i]) + std::abs (h1[i]);
    }
    const double mx = *std::max_element (env.begin(), env.end());
    if (! (mx > 1e-9)) return false;

    std::vector<size_t> peaks;
    for (size_t i = 0; i < env.size(); ++i)
    {
        if (env[i] < 0.25 * mx) continue;
        if (! peaks.empty() && i - peaks.back() < (size_t) (1.0 * fs))
        {
            if (env[i] > env[peaks.back()]) peaks.back() = i;
            continue;
        }
        peaks.push_back (i);
    }
    if (peaks.size() < (size_t) (spec.pairs * 2)) return false;

    std::vector<double> sched;
    for (int k = 0; k < spec.pairs; ++k) { sched.push_back (spec.startL (k)); sched.push_back (spec.startR (k)); }
    for (size_t i = 0; i < peaks.size(); ++i)
    {
        int hits = 0;
        for (double t : sched)
        {
            const double want = (double) peaks[i] + (t - sched[0]) * fs;
            for (size_t p : peaks)
                if (std::abs ((double) p - want) < 0.08 * fs) { ++hits; break; }
        }
        if (hits == (int) sched.size()) return true;
    }
    return false;
}

inline LiveVerifyReport analyzeLiveVerify (std::vector<std::vector<float>> rec, double fs,
                                           const LiveVerifySpec& spec,
                                           const LiveVerifyPosture& posture = {},
                                           const std::atomic<bool>* cancel = nullptr,
                                           const xtc::miccal::DualMicCal* micCal = nullptr)
{
    LiveVerifyReport rep;
    rep.fs = fs;
    rep.posture = posture;
    if (rec.size() < 2 || rec[0].empty()) { rep.error = "스테레오 녹음이 아니에요. 녹음기가 스테레오로 녹음하는지 확인해 주세요."; return rep; }
    auto cancelled = [&] { if (cancel != nullptr && cancel->load()) { rep.error = "분석을 멈췄어요."; return true; } return false; };

    const auto sweep = meas::makeSweep (fs, 1.0, LiveVerifySpec::sweep);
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
        for (size_t i = 0; i < hop && from + i < env.size(); ++i)
            env[from + i] = std::abs (h0[i]) + std::abs (h1[i]);
    }
    const double mx = *std::max_element (env.begin(), env.end());
    if (! (mx > 1e-9)) { rep.error = "녹음에 소리가 거의 없어요. 마이크 플러그가 꽂혔는지, 녹음기의 플러그인 파워가 켜졌는지 확인해 주세요."; return rep; }

    std::vector<size_t> peaks;
    for (size_t i = 0; i < env.size(); ++i)
    {
        if (env[i] < 0.25 * mx) continue;
        if (! peaks.empty() && i - peaks.back() < (size_t) (1.0 * fs))
        {
            if (env[i] > env[peaks.back()]) peaks.back() = i;
            continue;
        }
        peaks.push_back (i);
    }

    std::vector<double> sched;
    for (int k = 0; k < spec.pairs; ++k) { sched.push_back (spec.startL (k)); sched.push_back (spec.startR (k)); }
    size_t first = SIZE_MAX;
    for (size_t i = 0; i < peaks.size() && first == SIZE_MAX; ++i)
    {
        int hits = 0;
        for (double t : sched)
        {
            const double want = (double) peaks[i] + (t - sched[0]) * fs;
            for (size_t p : peaks)
                if (std::abs ((double) p - want) < 0.06 * fs) { ++hits; break; }
        }
        if (hits == (int) sched.size()) first = peaks[i];
    }
    if (first == SIZE_MAX)
    {
        rep.error = "녹음에서 측정음 " + std::to_string (sched.size()) + "개를 다 찾지 못했어요. 시작하기 전에 녹음을 켜고, 끝났다는 안내가 나온 뒤에 멈췄는지 확인해 주세요.";
        return rep;
    }

    size_t Ns = 1; while (Ns < sweepN + (size_t) (1.5 * fs)) Ns <<= 1;
    const auto Ss = meas::spectrum (sweep, Ns);
    std::vector<cd> micInv[2];
    if (micCal != nullptr && micCal->anyValid())
    {
        if (micCal->left.valid)  micCal->left.buildInverseSpectrum  (Ns, fs, micInv[0]);
        if (micCal->right.valid) micCal->right.buildInverseSpectrum (Ns, fs, micInv[1]);
        rep.micCalMask = micCal->mask();
    }
    const size_t lead = (size_t) (0.3 * fs);
    if (first < lead + (size_t) (0.02 * fs)) { rep.error = "녹음이 첫 측정음과 거의 동시에 시작됐어요. 조금 더 일찍 녹음을 켜고 다시 재 주세요."; return rep; }

    const int preSmp   = (int) std::lround (meas::kPreMs * 1e-3 * fs);
    const int pre12Smp = (int) std::lround ((0.012 + meas::kPreMs * 1e-3) * fs);   // full 8-12 ms C0 causal pre-delay + 2.5 ms margin
    const int win6Smp  = (int) std::lround (6.0e-3 * fs);
    int nFft = 8192; while (nFft < (int) std::lround (0.16 * fs)) nFft <<= 1;
    const int H = nFft / 2 + 1;
    const double binHz = fs / (double) nFft;

    auto extractRaw = [&] (double schedT, std::vector<double>& e0, std::vector<double>& e1, size_t& pk0, size_t& pk1, double& lvl, bool applyCal = true)
    {
        const double want = (double) first + (schedT - sched[0]) * fs;
        size_t at = (size_t) std::max (0.0, want);
        for (size_t p : peaks) if (std::abs ((double) p - want) < 0.06 * fs) { at = p; break; }
        lvl = 0.0;
        for (int c = 0; c < 2; ++c)
            for (size_t i = at > lead ? at - lead : 0; i < at + sweepN + (size_t) fs && i < rec[(size_t) c].size(); ++i)
                lvl = std::max (lvl, (double) std::abs (rec[(size_t) c][i]));
        const std::vector<cd>* inv0 = (applyCal && ! micInv[0].empty()) ? &micInv[0] : nullptr;
        const std::vector<cd>* inv1 = (applyCal && ! micInv[1].empty()) ? &micInv[1] : nullptr;
        e0 = meas::deconvolve (rec[0], at - lead, sweepN + (size_t) fs, Ss, fs, inv0);
        e1 = meas::deconvolve (rec[1], at - lead, sweepN + (size_t) fs, Ss, fs, inv1);
        auto findPk = [&] (const std::vector<double>& h)
        {
            size_t pk = lead; double m = 0.0;
            const size_t lo = lead > (size_t) (0.025 * fs) ? lead - (size_t) (0.025 * fs) : 0;
            const size_t hi = std::min (h.size(), lead + (size_t) (0.025 * fs));
            for (size_t i = lo; i < hi; ++i)
                if (std::abs (h[i]) > m) { m = std::abs (h[i]); pk = i; }
            return pk;
        };
        pk0 = findPk (e0); pk1 = findPk (e1);
    };
    auto engDb = [] (const std::vector<double>& h, size_t a, size_t b)
    {
        double e = 0.0;
        for (size_t i = a; i < b && i < h.size(); ++i) e += h[i] * h[i];
        return 10.0 * std::log10 (e / (double) std::max<size_t> (1, b - a) + 1e-30);
    };

    // Check left/right ear mic polarity on first Left sweep using the stronger channel's direct peak as common window
    // (run BEFORE mic calibration so L/R swap is resolved first and calL always calibrates Left ear!)
    {
        std::vector<double> e0, e1; size_t p0 = 0, p1 = 0; double lv = 0.0;
        extractRaw (sched[0], e0, e1, p0, p1, lv, false);
        const size_t pRef = (std::abs (e0[p0]) >= std::abs (e1[p1])) ? p0 : p1;
        const size_t wLo0 = pRef > (size_t) preSmp ? pRef - (size_t) preSmp : 0;
        const size_t wHi0 = pRef + (size_t) win6Smp;
        const double d0 = engDb (e0, wLo0, wHi0);
        const double d1 = engDb (e1, wLo0, wHi0);
        if (d1 > d0 + 1.5) { std::swap (rec[0], rec[1]); rep.swapped = true; }
    }

    auto specPow = [&] (const std::vector<double>& h, size_t start, double winMs)
    {
        const auto w = meas::windowIR (h, (long) start, 1.0, fs, winMs, nFft);
        std::vector<cd> X ((size_t) nFft, 0.0);
        for (int i = 0; i < nFft && i < (int) w.size(); ++i) X[(size_t) i] = w[(size_t) i];
        fft (X, false);
        std::vector<double> pwr ((size_t) H, 0.0);
        for (int k = 0; k < H; ++k) pwr[(size_t) k] = std::norm (X[(size_t) k]);
        return pwr;
    };

    const double kBands[9][2] = {
        { 125, 400 }, { 400, 1000 }, { 1000, 1600 }, { 1600, 2500 }, { 2500, 3500 }, { 3500, 8000 },
        { 250, 1000 }, { 400, 1600 }, { 1600, 3500 }
    };
    auto scoreBands = [&] (const std::vector<double>& pLL, const std::vector<double>& pRL,
                           const std::vector<double>& pLR, const std::vector<double>& pRR)
    {
        // 1/6-oct geometric-mean smoothed power ratio per ear, median across bins in each band
        std::array<double, 9> out {};
        const double halfOct = std::pow (2.0, 1.0 / 12.0);
        for (int b = 0; b < 9; ++b)
        {
            std::vector<double> vals;
            const int k0 = std::max (1, (int) std::ceil (kBands[b][0] / binHz));
            const int k1 = std::min (H - 1, (int) std::floor (kBands[b][1] / binHz));
            for (int k = k0; k <= k1; ++k)
            {
                const double f = (double) k * binHz;
                const int lo = std::max (1, (int) std::floor ((f / halfOct) / binHz));
                const int hi = std::min (H - 1, (int) std::ceil ((f * halfOct) / binHz));
                double wL = 0, cL = 0, wR = 0, cR = 0;
                for (int j = lo; j <= hi; ++j)
                {
                    wL += pLL[(size_t) j]; cL += pLR[(size_t) j];
                    wR += pRR[(size_t) j]; cR += pRL[(size_t) j];
                }
                const double xL = 10.0 * std::log10 ((cL + 1e-30) / (wL + 1e-30));
                const double xR = 10.0 * std::log10 ((cR + 1e-30) / (wR + 1e-30));
                vals.push_back (0.5 * (xL + xR));
            }
            if (! vals.empty())
            {
                std::sort (vals.begin(), vals.end());
                out[(size_t) b] = (vals.size() & 1u) != 0u
                                ? vals[vals.size() / 2]
                                : 0.5 * (vals[vals.size() / 2 - 1] + vals[vals.size() / 2]);
            }
        }
        return out;
    };

    // Symmetric L/R SNR using a sliding-min noise floor strictly inside [-145 ms, -55 ms] before direct peak:
    // stays clear of the 2nd harmonic distortion impulse (-220.8 ms for a 2.2 s 20 Hz-20 kHz log sweep) and C0 pre-ringing.
    auto earSnrDb = [&] (const std::vector<double>& ear, size_t pk, size_t start) -> double
    {
        const size_t nWin   = (size_t) std::max (1, preSmp + win6Smp);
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

    double minSnr = 1.0e9, maxLvl = 0.0, ipsiLDb = 0.0, ipsiRDb = 0.0;
    std::array<double, 9> acc100 {}, acc6 {};
    for (int k = 0; k < spec.pairs; ++k)
    {
        if (cancelled()) return rep;
        std::vector<double> l0, l1, r0, r1; size_t pl0 = 0, pl1 = 0, pr0 = 0, pr1 = 0; double lvL = 0, lvR = 0;
        extractRaw (spec.startL (k), l0, l1, pl0, pl1, lvL);
        extractRaw (spec.startR (k), r0, r1, pr0, pr1, lvR);
        maxLvl = std::max ({ maxLvl, lvL, lvR });
        const size_t sl    = pl0 > (size_t) preSmp   ? pl0 - (size_t) preSmp   : 0;
        const size_t sr    = pr1 > (size_t) preSmp   ? pr1 - (size_t) preSmp   : 0;
        const size_t sl100 = pl0 > (size_t) pre12Smp ? pl0 - (size_t) pre12Smp : 0;
        const size_t sr100 = pr1 > (size_t) pre12Smp ? pr1 - (size_t) pre12Smp : 0;

        const double eL = engDb (l0, sl, sl + (size_t) (preSmp + win6Smp));
        const double eR = engDb (r1, sr, sr + (size_t) (preSmp + win6Smp));
        ipsiLDb += eL; ipsiRDb += eR;
        minSnr = std::min ({ minSnr, earSnrDb (l0, pl0, sl), earSnrDb (r1, pr1, sr) });

        // Include full 8-12 ms causal pre-delay in the 100 ms in-room spectrum (112 ms total post-sl100) so bass XTC is never hard-chopped
        const auto b100 = scoreBands (specPow (l0, sl100, 112.0), specPow (l1, sl100, 112.0),
                                      specPow (r0, sr100, 112.0), specPow (r1, sr100, 112.0));
        const auto b6   = scoreBands (specPow (l0, sl, 6.0),      specPow (l1, sl, 6.0),
                                      specPow (r0, sr, 6.0),      specPow (r1, sr, 6.0));
        for (int b = 0; b < 9; ++b) { acc100[(size_t) b] += b100[(size_t) b]; acc6[(size_t) b] += b6[(size_t) b]; }
    }
    const double invP = 1.0 / (double) spec.pairs;
    ipsiLDb *= invP; ipsiRDb *= invP;
    if (std::abs (ipsiLDb - ipsiRDb) > 22.0)
    {
        rep.error = "한쪽 귀 마이크의 소리가 거의 녹음되지 않았어요. 마이크 플러그와 녹음기의 플러그인 파워를 확인하고 다시 재 주세요.";
        return rep;
    }

    rep.snrDb  = (minSnr < 1.0e8) ? minSnr : 0.0;
    rep.peakDb = 20.0 * std::log10 (maxLvl + 1e-12);
    if (rep.snrDb < 15.0)
    {
        rep.error = "주변 소음이 너무 크거나 마이크 신호가 약해요. 조용한 상태에서 스피커 볼륨을 조금 높여 다시 확인해 주세요.";
        return rep;
    }
    for (int b = 0; b < 6; ++b)
    {
        rep.sep100Db[(size_t) b] = acc100[(size_t) b] * invP;
        rep.sep6Db[(size_t) b]   = acc6[(size_t) b] * invP;
    }
    rep.sepCore100Db = acc100[6] * invP;
    rep.sepCore6Db   = acc6[6] * invP;
    rep.sepMid100Db  = acc100[7] * invP;
    rep.sepMid6Db    = acc6[7] * invP;
    rep.sepHi100Db   = acc100[8] * invP;
    rep.sepHi6Db     = acc6[8] * invP;
    rep.ok = true;

    const bool knownBypass = posture.valid && ! posture.xtcActive;
    std::string txt = meas::format (knownBypass
                                    ? "효과 확인, XTC를 끄고 잰 값: 녹음 %.0f Hz, 신호 대 잡음 %.0f dB, 최대 %.1f dBFS\n"
                                    : "효과 확인, XTC를 켜고 잰 값: 녹음 %.0f Hz, 신호 대 잡음 %.0f dB, 최대 %.1f dBFS\n",
                                    fs, rep.snrDb, rep.peakDb);
    if (posture.valid)
    {
        txt += meas::format ("잴 때의 상태: XTC %s%s, 헤드트래킹 %s%s, 가로 %+.1f cm, 앞뒤 %+.1f cm, 회전 %+.1f°\n",
                             posture.xtcActive ? "켜짐" : "꺼짐",
                             (posture.xtcActive && posture.activeTaps > 0) ? (" (" + std::to_string (posture.activeTaps) + "탭)").c_str() : "",
                             posture.htOn ? "켜짐" : "꺼짐",
                             posture.htOn ? (posture.htLocked ? " (추적 중)" : " (얼굴 못 찾음)") : "",
                             posture.xCm, posture.zCm, posture.yawDeg);
        if (posture.xtcActive && posture.htOn && posture.htLocked)
        {
            if (std::abs (posture.zCm) >= 18.0f)
                txt += meas::format ("주의: 웹캠이 앞뒤 %+.1f cm로 읽어 정면이 아닌 책상·움직임 필터로 쟀어요. 영점을 확인해 주세요.\n", posture.zCm);
            else if (std::abs (posture.xCm) >= 5.0f)
                txt += meas::format ("주의: 웹캠이 가로 %+.1f cm로 읽어 정면이 아닌 위치로 쟀어요. 영점을 확인해 주세요.\n", posture.xCm);
        }
    }
    if (rep.swapped)
        txt += "왼쪽과 오른쪽 녹음이 바뀌어 있어서 바로잡았어요.\n";
    if (rep.micCalMask != 0u)
    {
        const char* sideTxt = (rep.micCalMask == 3u) ? "왼쪽·오른쪽" : (rep.micCalMask == 1u ? "왼쪽" : "오른쪽");
        txt += std::string ("마이크 칼리브레이션 적용: ") + sideTxt + "\n";
    }
    txt += "실측 크로스토크 캔슬 (반대쪽 귀 잔류음, 낮을수록 좋음):\n";
    txt += "    대역              0–100 ms(방 포함)    0–6 ms(직접음)\n";
    txt += meas::format ("    125–400 Hz(저음)   %+6.1f dB           %+6.1f dB\n", rep.sep100Db[0], rep.sep6Db[0]);
    txt += meas::format ("    400–1.6k Hz(중음)  %+6.1f dB           %+6.1f dB\n", rep.sepMid100Db, rep.sepMid6Db);
    txt += meas::format ("    1.6–3.5k(중고음)   %+6.1f dB           %+6.1f dB\n", rep.sepHi100Db,  rep.sepHi6Db);
    txt += meas::format ("    250–1k Hz(핵심)    %+6.1f dB           %+6.1f dB\n", rep.sepCore100Db, rep.sepCore6Db);
    const char* bNames[5] = { "400–1k Hz       ", "1.0–1.6k Hz     ", "1.6–2.5k Hz     ", "2.5–3.5k Hz     ", "3.5–8.0k Hz     " };
    for (int b = 0; b < 5; ++b)
        txt += meas::format ("    %s   %+6.1f dB           %+6.1f dB\n", bNames[b], rep.sep100Db[(size_t) (b + 1)], rep.sep6Db[(size_t) (b + 1)]);
    // Grade active XTC over its 250-1000 Hz core band (1:1 comparable to ear-measurement's 250-1000 Hz readout):
    // above kSideNaturalHz (1.25 kHz) the engine intentionally passes natural room sound to preserve timbre.
    const double core100 = rep.sepCore100Db;
    const double core6   = rep.sepCore6Db;
    if (knownBypass)
        txt += meas::format ("판정: 기준값. XTC를 껐을 때 250–1000 Hz에서 %.1f dB, 직접음은 %.1f dB. 필터는 그대로예요.\n", core100, core6);
    else if (core100 <= -11.0)
        txt += meas::format ("판정: 좋음. 250–1000 Hz에서 %.1f dB, 직접음은 %.1f dB. 필터는 그대로예요.\n", core100, core6);
    else if (core100 <= -8.0)
        txt += meas::format ("판정: 보통. 250–1000 Hz에서 %.1f dB, 직접음은 %.1f dB. 필터는 그대로예요.\n", core100, core6);
    else
    {
        rep.weak = true;
        txt += meas::format ("판정: 확인 필요. 250–1000 Hz에서 %.1f dB, 직접음은 %.1f dB로 많이 새요. 자리와 영점을 확인해 주세요.\n", core100, core6);
    }
    rep.summaryText = std::move (txt);
    return rep;
}

//------------------------------------------------------------------------------
// v1.8.0 Zero-C0^-1 Coherent 2nd-Stage Closed-Loop Multiplicative ILC ("XTCR" Trailer).
//
// Unlike the legacy 2026-12-24 T*C0^-1 overwrite (which inverted notches and overwrote longFront from one sitting),
// this solver works DIRECTLY on the closed-loop 2x2 eardrum transfer T0 = H_plant * C0:
//   - Solves a well-conditioned 2x2 residual update DeltaC(f) without dividing by C0.
//   - Gates every frequency bin by cross-pair coherence coh^2 between pair 0 and pair 1 (rejecting head sway / noise).
//   - Smooths over 1/3 octave, bounds magnitude to +-2.5 dB below 1.25 kHz and strictly |Delta| = 1.000 (pure all-pass
//     phase) in 1.45-4.5 kHz, fading cleanly to 1.000 above 4.8 kHz and below 70 Hz.
//   - Verifies genuine unseen gain via cross-pair LODO (train pair 0 -> test pair 1, train pair 1 -> test pair 0).
//   - Attaches a reversible "XTCR" trailer to `refinedOut` WITHOUT touching front / longFront / XTPM / room-history.
inline ClosedLoopReport analyzeClosedLoopIlc (std::vector<std::vector<float>> rec, double fs,
                                              const ClosedLoopSpec& s, const meas::RawFile& baseRaw,
                                              meas::RawFile& refinedOut, const std::atomic<bool>* cancel = nullptr,
                                              const RuntimeDesignOpts& opts = {},
                                              const xtc::miccal::DualMicCal* micCal = nullptr)
{
    ClosedLoopReport rep;
    rep.fs = fs;
    refinedOut = baseRaw;
    if (rec.size() < 2 || rec[0].empty() || rec[1].empty() || fs < 8000.0)
    {
        rep.error = "폐루프 녹음이 스테레오(2채널)가 아니에요.";
        return rep;
    }
    Result c0;
    if (! designFromRawFile (baseRaw, fs, c0, nullptr, true, true, opts))
    {
        rep.error = "기존 내 귀 측정 파일을 불러오지 못했어요.";
        return rep;
    }
    auto cancelled = [&] { if (cancel != nullptr && cancel->load()) { rep.error = "분석을 멈췄어요."; return true; } return false; };

    const auto sweep = meas::makeSweep (fs, 1.0, s.sweepSec);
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
        rep.error = "녹음에 소리가 거의 없어요.";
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
        rep.error = "녹음에서 2차 보정 신호 4개를 찾지 못했어요. 처음부터 끝까지 녹음했는지 확인해 주세요.";
        return rep;
    }

    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int D0 = c0.latency;
    const int pre = (int) std::lround (meas::kPreMs * 1e-3 * fs);
    const size_t lead = (size_t) (0.35 * fs);
    if (first < lead + (size_t) (D0 + pre + 32))
    {
        rep.error = "녹음이 첫 신호와 너무 가깝게 시작했어요. 조금 더 일찍 녹음을 켜 주세요.";
        return rep;
    }

    size_t Ns = 1; while (Ns < sweepN + (size_t) (1.6 * fs)) Ns <<= 1;
    const auto Ss = meas::spectrum (sweep, Ns);
    std::vector<cd> clMicInv[2];
    if (micCal != nullptr && micCal->anyValid())
    {
        if (micCal->left.valid)  micCal->left.buildInverseSpectrum  (Ns, fs, clMicInv[0]);
        if (micCal->right.valid) micCal->right.buildInverseSpectrum (Ns, fs, clMicInv[1]);
    }
    struct RawSweep { std::vector<double> ear[2]; size_t peak[2]; double level = 0.0; size_t seg = 0; };
    auto measureOne = [&] (double schedT, bool applyCal = true) -> RawSweep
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
            const std::vector<cd>* invPtr = (applyCal && ! clMicInv[c].empty()) ? &clMicInv[c] : nullptr;
            r.ear[c] = meas::deconvolve (rec[(size_t) c], at - lead, sweepN + (size_t) fs, Ss, fs, invPtr);
            size_t pk = lead; double m = 0.0;
            for (size_t i = lead - (size_t) (0.015 * fs); i < lead + (size_t) (0.015 * fs); ++i)
                if (std::abs (r.ear[c][i]) > m) { m = std::abs (r.ear[c][i]); pk = i; }
            r.peak[c] = pk;
        }
        return r;
    };

    // Mic L/R swap detection (use each channel's own arrival peak with bounds guards)
    {
        const auto r0 = measureOne (s.startL (0), false);
        double e0 = 0.0, e1 = 0.0;
        for (int i = -pre; i < (int) (0.02 * fs); ++i)
        {
            const int j0 = (int) r0.peak[0] + i, j1 = (int) r0.peak[1] + i;
            if (j0 >= 0 && (size_t) j0 < r0.ear[0].size()) e0 += r0.ear[0][(size_t) j0] * r0.ear[0][(size_t) j0];
            if (j1 >= 0 && (size_t) j1 < r0.ear[1].size()) e1 += r0.ear[1][(size_t) j1] * r0.ear[1][(size_t) j1];
        }
        if (e1 > 2.0 * e0) { std::swap (rec[0], rec[1]); rep.swapped = true; }
    }

    const int nInv = 16384 * scale;
    const int captureLen = std::min (nInv, (int) c0.hd.size() + 8192 * scale);
    struct PairCap
    {
        std::array<std::vector<float>, 4> y;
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

        // 39-6: Symmetric L/R SNR verification so right-channel mic/speaker noise cannot bypass the SNR gate
        auto earSnrDb = [&] (const std::vector<double>& ear, size_t pk) -> double
        {
            double sigE = 0.0, noiE = 1.0e30;
            const size_t nWin  = (size_t) (0.008 * fs);
            const size_t sigSt = pk > (size_t) pre ? pk - (size_t) pre : 0;
            for (size_t i = 0; i < nWin && sigSt + i < ear.size(); ++i)
                sigE += ear[sigSt + i] * ear[sigSt + i];
            // Sample clean pre-direct noise strictly AFTER the 2nd harmonic (-220..-261 ms) and BEFORE C0 pre-ringing (-15 ms)
            const size_t nOffHi = (size_t) (0.145 * fs);
            const size_t nOffLo = (size_t) (0.055 * fs);
            const size_t nStep  = std::max<size_t> (1, nWin / 2);
            if (pk > nOffHi)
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
        const double snr = std::min (earSnrDb (rl.ear[0], rl.peak[0]), earSnrDb (rr.ear[1], rr.peak[1]));
        rep.snrDb = k == 0 ? snr : std::min (rep.snrDb, snr);
        rep.peakDb = std::max (rep.peakDb, 20.0 * std::log10 (std::max (rl.level, rr.level) + 1e-12));
    }

    if (s.pairs >= 2)
    {
        const double maxLag  = 0.002 * fs;
        const double dL      = caps[1].winL - caps[0].winL + meas::lagSamples (caps[0].anchorL, caps[1].anchorL, maxLag);
        const double dR      = caps[1].winR - caps[0].winR + meas::lagSamples (caps[0].anchorR, caps[1].anchorR, maxLag);
        const double apartMs = std::abs (dL - dR) / fs * 1.0e3;
        const double ratio   = 0.5 * (dL + dR) / ((s.startL (1) - s.startL (0)) * fs);
        if (std::abs (ratio - 1.0) < 3.5e-4 && apartMs <= 1.2)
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
        rep.error = "녹음기 시계 동기를 맞추지 못했어요. 정면을 본 채 움직이지 말고 다시 시도해 주세요.";
        return rep;
    }
    if (rep.snrDb < 18.0)
    {
        rep.error = "2차 보정 녹음에 주변 소음이 너무 커요. 조용한 상태에서 스피커 볼륨을 조금 높여 다시 시도해 주세요.";
        return rep;
    }

    // 1) Build closed-loop eardrum transfer spectra:
    //    - Tspec[k]: full 145 ms (or 100 ms) room window for bass/mid room-mode ILC (< 1.25 kHz) and band reporting
    //    - TspecHi[k]: 10 ms direct+early-reflection window for high-band (1.25-4.8 kHz) ILC so diffuse 15-145 ms
    //      reverberation never corrupts high-frequency coherence or residual estimation (v1.16.0 Upgrade #3).
    const int H = nInv / 2 + 1;
    const double binHz = fs / double (nInv);
    const double clGraphMs = ((int) c0.hd.size() > kFineTaps48k * scale) ? (kLongBassTailMs + 3.0) : kLongGraphMs;
    constexpr double kClHiWinMs = 10.0;
    std::vector<std::array<std::vector<cd>, 4>> Tspec ((size_t) s.pairs), TspecHi ((size_t) s.pairs);
    std::vector<double> measLow, measMid, measHigh, measHighDir;
    const std::vector<cd> ones ((size_t) H, cd (1.0));
    for (int k = 0; k < s.pairs; ++k)
    {
        for (size_t q = 0; q < 4; ++q)
        {
            Tspec[(size_t) k][q].assign ((size_t) nInv, 0.0);
            TspecHi[(size_t) k][q].assign ((size_t) nInv, 0.0);
            // Retain full C0 causal pre-delay [0..D0-1] (already cosine-faded in at i=0 by grab()) so low-frequency
            // bass pre-delay energy is never hard-chopped; the common D0+pre shift cancels identically in rhoL/rhoR.
            for (int i = 0; i < captureLen && i < nInv; ++i)
            {
                const double tMs = double (i - D0) / fs * 1e3 - meas::kPreMs;
                const double u   = std::clamp ((clGraphMs  - tMs) / 1.5, 0.0, 1.0);
                const double uHi = std::clamp ((kClHiWinMs - tMs) / 1.5, 0.0, 1.0);
                const double yv  = (double) caps[(size_t) k].y[q][(size_t) i];
                Tspec[(size_t) k][q][(size_t) i]   = yv * (u * u * (3.0 - 2.0 * u));
                TspecHi[(size_t) k][q][(size_t) i] = yv * (uHi * uHi * (3.0 - 2.0 * uHi));
            }
            fft (Tspec[(size_t) k][q], false);
            Tspec[(size_t) k][q].resize ((size_t) H);
            fft (TspecHi[(size_t) k][q], false);
            TspecHi[(size_t) k][q].resize ((size_t) H);
        }
        double bL = 0, bM = 0, bH = 0, dL0 = 0, dM0 = 0, dH0 = 0;
        evaluateBandSeparations (Tspec[(size_t) k],   ones, ones, binHz, bL,  bM,  bH);
        evaluateBandSeparations (TspecHi[(size_t) k], ones, ones, binHz, dL0, dM0, dH0);
        measLow.push_back (bL); measMid.push_back (bM); measHigh.push_back (bH); measHighDir.push_back (dH0);
    }
    rep.measLowDb  = 0.5 * (measLow[0]  + measLow.back());
    rep.measMidDb  = 0.5 * (measMid[0]  + measMid.back());
    rep.measHighDb = 0.5 * (measHigh[0] + measHigh.back());

    // 2) Per-pair regularized residual crosstalk ratios: full room window below 1.0 kHz -> 10 ms direct+early window above 1.56 kHz
    std::vector<std::vector<cd>> rhoL ((size_t) s.pairs, std::vector<cd> ((size_t) H, 0.0));
    std::vector<std::vector<cd>> rhoR ((size_t) s.pairs, std::vector<cd> ((size_t) H, 0.0));
    for (int k = 0; k < s.pairs; ++k)
    {
        double eL0 = 0.0, eR0 = 0.0, eL0h = 0.0, eR0h = 0.0; int cntE = 0;
        for (int b = 1; b < H; ++b)
        {
            const double f = double (b) * binHz;
            if (f >= 125.0 && f <= 4000.0)
            {
                eL0  += std::norm (Tspec[(size_t) k][0][(size_t) b]);
                eR0  += std::norm (Tspec[(size_t) k][3][(size_t) b]);
                eL0h += std::norm (TspecHi[(size_t) k][0][(size_t) b]);
                eR0h += std::norm (TspecHi[(size_t) k][3][(size_t) b]);
                ++cntE;
            }
        }
        const double epsL  = 1.0e-3 * (eL0  / std::max (1, cntE)) + 1.0e-18;
        const double epsR  = 1.0e-3 * (eR0  / std::max (1, cntE)) + 1.0e-18;
        const double epsLh = 1.0e-3 * (eL0h / std::max (1, cntE)) + 1.0e-18;
        const double epsRh = 1.0e-3 * (eR0h / std::max (1, cntE)) + 1.0e-18;
        auto clampMag = [] (cd z, double lim) { const double m = std::abs (z); return m > lim ? z * (lim / m) : z; };
        for (int b = 0; b < H; ++b)
        {
            const double f = double (b) * binHz;
            const double wHiWin = octaveRamp (f, 1000.0, 1562.5);
            const cd tLL = Tspec[(size_t) k][0][(size_t) b], tRL = Tspec[(size_t) k][1][(size_t) b];
            const cd tLR = Tspec[(size_t) k][2][(size_t) b], tRR = Tspec[(size_t) k][3][(size_t) b];
            const cd rLoL = clampMag (tLR * std::conj (tLL) / (std::norm (tLL) + epsL), 0.90);
            const cd rLoR = clampMag (tRL * std::conj (tRR) / (std::norm (tRR) + epsR), 0.90);
            if (wHiWin <= 0.0)
            {
                rhoL[(size_t) k][(size_t) b] = rLoL;
                rhoR[(size_t) k][(size_t) b] = rLoR;
            }
            else
            {
                const cd hLL = TspecHi[(size_t) k][0][(size_t) b], hRL = TspecHi[(size_t) k][1][(size_t) b];
                const cd hLR = TspecHi[(size_t) k][2][(size_t) b], hRR = TspecHi[(size_t) k][3][(size_t) b];
                const cd rHiL = clampMag (hLR * std::conj (hLL) / (std::norm (hLL) + epsLh), 0.90);
                const cd rHiR = clampMag (hRL * std::conj (hRR) / (std::norm (hRR) + epsRh), 0.90);
                rhoL[(size_t) k][(size_t) b] = (1.0 - wHiWin) * rLoL + wHiWin * rHiL;
                rhoR[(size_t) k][(size_t) b] = (1.0 - wHiWin) * rLoR + wHiWin * rHiR;
            }
        }
    }

    // 3) Cross-pair 1/3-octave coherence gate coh^2 between pair 0 and pair 1
    std::vector<double> coh2L ((size_t) H, 0.0), coh2R ((size_t) H, 0.0);
    {
        const double r6 = std::pow (2.0, 1.0 / 6.0);
        std::vector<double> cCrossL ((size_t) H + 1, 0.0), cA0L ((size_t) H + 1, 0.0), cA1L ((size_t) H + 1, 0.0);
        std::vector<double> cCrossR ((size_t) H + 1, 0.0), cA0R ((size_t) H + 1, 0.0), cA1R ((size_t) H + 1, 0.0);
        const size_t p1 = (size_t) std::max (0, s.pairs - 1);
        for (int b = 0; b < H; ++b)
        {
            cCrossL[(size_t) b + 1] = cCrossL[(size_t) b] + std::real (rhoL[0][(size_t) b] * std::conj (rhoL[p1][(size_t) b]));
            cA0L[(size_t) b + 1]    = cA0L[(size_t) b]    + std::norm (rhoL[0][(size_t) b]);
            cA1L[(size_t) b + 1]    = cA1L[(size_t) b]    + std::norm (rhoL[p1][(size_t) b]);
            cCrossR[(size_t) b + 1] = cCrossR[(size_t) b] + std::real (rhoR[0][(size_t) b] * std::conj (rhoR[p1][(size_t) b]));
            cA0R[(size_t) b + 1]    = cA0R[(size_t) b]    + std::norm (rhoR[0][(size_t) b]);
            cA1R[(size_t) b + 1]    = cA1R[(size_t) b]    + std::norm (rhoR[p1][(size_t) b]);
        }
        double cohSum = 0.0; int cohCnt = 0;
        for (int b = 1; b < H; ++b)
        {
            const int lo = std::max (1, (int) std::floor (double (b) / r6));
            const int hi = std::min (H - 1, (int) std::ceil (double (b) * r6));
            const double numL = cCrossL[(size_t) hi + 1] - cCrossL[(size_t) lo];
            const double denL = std::sqrt ((cA0L[(size_t) hi + 1] - cA0L[(size_t) lo]) * (cA1L[(size_t) hi + 1] - cA1L[(size_t) lo])) + 1.0e-24;
            const double numR = cCrossR[(size_t) hi + 1] - cCrossR[(size_t) lo];
            const double denR = std::sqrt ((cA0R[(size_t) hi + 1] - cA0R[(size_t) lo]) * (cA1R[(size_t) hi + 1] - cA1R[(size_t) lo])) + 1.0e-24;
            const double cl = std::clamp (numL / denL, 0.0, 1.0);
            const double cr = std::clamp (numR / denR, 0.0, 1.0);
            coh2L[(size_t) b] = cl * cl;
            coh2R[(size_t) b] = cr * cr;
            const double f = double (b) * binHz;
            if (f >= 125.0 && f <= 1600.0) { cohSum += 0.5 * (coh2L[(size_t) b] + coh2R[(size_t) b]); ++cohCnt; }
        }
        rep.meanCoherence = cohCnt > 0 ? (cohSum / double (cohCnt)) : 0.0;
    }

    // 4) Zero-C0^-1 1/3-octave smoothed, coherence-gated, damped multiplicative ILC solver
    //    When allowHiMag is true (v1.16.0 Upgrade #3, paired with direct-mag cone), extends bounded (+-2.0 dB)
    //    magnitude correction up to 2.6-3.8 kHz on strictly coherent (coh^2) direct+early bins.
    auto solveDelta = [&] (const std::vector<size_t>& usePairs, bool allowHiMag, std::vector<cd>& outL, std::vector<cd>& outR)
    {
        outL.assign ((size_t) H, cd (1.0, 0.0));
        outR.assign ((size_t) H, cd (1.0, 0.0));
        std::vector<cd> sumL ((size_t) H + 1, 0.0), sumR ((size_t) H + 1, 0.0);
        const double invP = 1.0 / double (std::max<size_t> (1, usePairs.size()));
        for (int b = 0; b < H; ++b)
        {
            cd ml (0.0), mr (0.0);
            for (size_t idx : usePairs) { ml += rhoL[idx][(size_t) b]; mr += rhoR[idx][(size_t) b]; }
            sumL[(size_t) b + 1] = sumL[(size_t) b] + ml * invP;
            sumR[(size_t) b + 1] = sumR[(size_t) b] + mr * invP;
        }
        const double r6 = std::pow (2.0, 1.0 / 6.0);
        constexpr double kLambdaIlc = 0.08;
        constexpr double kBetaIlc   = 0.65;
        constexpr double kMaxMagDb  = 2.5;
        constexpr double kMaxHiMagDb = 2.0;
        constexpr double kMaxAngRad = 0.60;   // ~34 deg
        for (int b = 1; b < H; ++b)
        {
            const double f = double (b) * binHz;
            if (f <= 70.0 || f >= 4800.0) continue;
            const int lo = std::max (1, (int) std::floor (double (b) / r6));
            const int hi = std::min (H - 1, (int) std::ceil (double (b) * r6));
            const double n = double (hi - lo + 1);
            const cd rL = (sumL[(size_t) hi + 1] - sumL[(size_t) lo]) / n;
            const cd rR = (sumR[(size_t) hi + 1] - sumR[(size_t) lo]) / n;
            const double a = 1.0 + kLambdaIlc;
            const cd det = a * a - rL * rR;
            if (std::abs (det) < 1.0e-9) continue;
            const cd dLraw = (a * (2.0 * rL) + rL * (2.0 * rR)) / det;
            const cd dRraw = (rR * (2.0 * rL) + a * (2.0 * rR)) / det;
            const double wHiZone = octaveRamp (f, 1100.0, 1550.0);
            const double cEffL = (1.0 - wHiZone) * coh2L[(size_t) b] + wHiZone * (coh2L[(size_t) b] * coh2L[(size_t) b]);
            const double cEffR = (1.0 - wHiZone) * coh2R[(size_t) b] + wHiZone * (coh2R[(size_t) b] * coh2R[(size_t) b]);
            const cd candL = cd (1.0, 0.0) + (kBetaIlc * cEffL) * dLraw;
            const cd candR = cd (1.0, 0.0) + (kBetaIlc * cEffR) * dRraw;
            const double wSub = octaveRamp (f, 70.0, 115.0);
            const double wMag = allowHiMag
                              ? (wSub * (1.0 - octaveRamp (f, 2600.0, 3800.0)))
                              : (wSub * (1.0 - octaveRamp (f, 1000.0, 1450.0)));
            const double magCap = (1.0 - wHiZone) * kMaxMagDb + wHiZone * kMaxHiMagDb;
            const double wPh  = wSub * (1.0 - octaveRamp (f, 3400.0, 4800.0));
            auto boundDelta = [&] (cd z)
            {
                const double mDb = std::clamp (20.0 * std::log10 (std::max (std::abs (z), 1.0e-6)), -magCap, magCap) * wMag;
                const double ang = std::clamp (std::arg (z), -kMaxAngRad, kMaxAngRad) * wPh;
                return std::polar (std::pow (10.0, mDb / 20.0), ang);
            };
            outL[(size_t) b] = boundDelta (candL);
            outR[(size_t) b] = boundDelta (candR);
        }
    };

    // 5) Cross-pair LODO unseen verification: train on pair 0 -> test on pair 1, train on pair 1 -> test on pair 0.
    //    Enable high-band magnitude extension (1.25-3.8 kHz) ONLY when cross-pair LODO confirms real unseen gain in 1.6-3.5 kHz!
    std::vector<cd> dL0, dR0, dL1, dR1, dLPool, dRPool;
    bool useHiMag = opts.highBandAllPass && opts.highBandDirectMag;
    double u0Lo = 0, u0Mi = 0, u0Hi = 0, u1Lo = 0, u1Mi = 0, u1Hi = 0;
    double u0HiD = 0, u1HiD = 0, dummyA = 0, dummyB = 0;
    auto evalCrossPair = [&] (bool tryHiMag)
    {
        solveDelta ({ 0 }, tryHiMag, dL0, dR0);
        solveDelta ({ (size_t) std::max (0, s.pairs - 1) }, tryHiMag, dL1, dR1);
        evaluateBandSeparations (Tspec[(size_t) std::max (0, s.pairs - 1)],   dL0, dR0, binHz, u0Lo, u0Mi, u0Hi);
        evaluateBandSeparations (Tspec[0],                                    dL1, dR1, binHz, u1Lo, u1Mi, u1Hi);
        evaluateBandSeparations (TspecHi[(size_t) std::max (0, s.pairs - 1)], dL0, dR0, binHz, dummyA, dummyB, u0HiD);
        evaluateBandSeparations (TspecHi[0],                                  dL1, dR1, binHz, dummyA, dummyB, u1HiD);
    };
    evalCrossPair (useHiMag);
    double dHiUnseenRoom = 0.5 * ((measHigh.back()    - u0Hi)  + (measHigh[0]    - u1Hi));
    double dHiUnseenDir  = 0.5 * ((measHighDir.back() - u0HiD) + (measHighDir[0] - u1HiD));
    if (useHiMag && (dHiUnseenDir < 0.05 || dHiUnseenRoom < -0.10))
    {
        useHiMag = false;
        evalCrossPair (false);
    }
    const double dLowUnseen = 0.5 * ((measLow.back() - u0Lo) + (measLow[0] - u1Lo));
    const double dMidUnseen = 0.5 * ((measMid.back() - u0Mi) + (measMid[0] - u1Mi));
    const double dHiValidated = useHiMag ? std::max (0.0, std::min (dHiUnseenRoom, dHiUnseenDir)) : 0.0;
    rep.unseenGainDb = (dHiValidated >= 0.15)
                     ? (0.40 * dLowUnseen + 0.45 * dMidUnseen + 0.15 * dHiValidated)
                     : (0.45 * dLowUnseen + 0.55 * dMidUnseen);

    std::vector<size_t> allIdx;
    for (int k = 0; k < s.pairs; ++k) allIdx.push_back ((size_t) k);
    solveDelta (allIdx, useHiMag, dLPool, dRPool);

    double pLo = 0.0, pMi = 0.0, pHi = 0.0;
    for (int k = 0; k < s.pairs; ++k)
    {
        double l1 = 0, m1 = 0, h1 = 0;
        evaluateBandSeparations (Tspec[(size_t) k], dLPool, dRPool, binHz, l1, m1, h1);
        pLo += l1; pMi += m1; pHi += h1;
    }
    const double invCnt = 1.0 / double (std::max (1, s.pairs));
    rep.postLowDb  = pLo * invCnt;
    rep.postMidDb  = pMi * invCnt;
    rep.postHighDb = pHi * invCnt;
    const double dHiPooled = useHiMag ? std::max (0.0, rep.measHighDb - rep.postHighDb) : 0.0;
    const double pooledGainDb = (dHiValidated >= 0.15)
                              ? (0.40 * (rep.measLowDb - rep.postLowDb) + 0.45 * (rep.measMidDb - rep.postMidDb) + 0.15 * dHiPooled)
                              : (0.45 * (rep.measLowDb - rep.postLowDb) + 0.55 * (rep.measMidDb - rep.postMidDb));

    // 6) Accept and attach reversible "XTCR" trailer ONLY when cross-pair unseen verification proves real gain
    const bool acceptIlc = (rep.unseenGainDb >= 0.20 && dLowUnseen >= -0.35 && dMidUnseen >= -0.35 && pooledGainDb >= 0.20);
    if (acceptIlc)
    {
        // Compact 4096*scale grid (2049*scale bins = ~32 KB in .xtch), composed onto any prior XTCR cleanly
        const int compactN = 4096 * scale;
        const int compactH = compactN / 2 + 1;
        const double compactBinHz = fs / double (compactN);
        ClosedLoopResidual cr;
        cr.valid      = true;
        cr.binHz      = compactBinHz;
        cr.measLowDb  = (float) rep.measLowDb;
        cr.measMidDb  = (float) rep.measMidDb;
        cr.measHighDb = (float) rep.measHighDb;
        cr.postLowDb  = (float) rep.postLowDb;
        cr.postMidDb  = (float) rep.postMidDb;
        cr.postHighDb = (float) rep.postHighDb;
        cr.deltaL.resize ((size_t) compactH, cd (1.0, 0.0));
        cr.deltaR.resize ((size_t) compactH, cd (1.0, 0.0));

        const bool hasOld = baseRaw.closedLoop.valid && ! baseRaw.closedLoop.deltaL.empty()
                         && baseRaw.closedLoop.deltaL.size() == baseRaw.closedLoop.deltaR.size()
                         && baseRaw.closedLoop.binHz > 0.0;
        for (int b = 0; b < compactH; ++b)
        {
            const double f = double (b) * compactBinHz;
            const double idxF = std::clamp (f / binHz, 0.0, double (H - 1));
            const size_t i0 = (size_t) idxF;
            const double fr = idxF - double (i0);
            auto interpNew = [&] (const std::vector<cd>& v)
            {
                return i0 + 1 < v.size() ? (1.0 - fr) * v[i0] + fr * v[i0 + 1] : v.back();
            };
            cd nL = interpNew (dLPool);
            cd nR = interpNew (dRPool);
            if (hasOld)
            {
                const double obF = std::clamp (f / baseRaw.closedLoop.binHz, 0.0, double (baseRaw.closedLoop.deltaL.size() - 1));
                const size_t o0 = (size_t) obF;
                const double ofr = obF - double (o0);
                auto interpOld = [&] (const std::vector<cd>& v)
                {
                    return o0 + 1 < v.size() ? (1.0 - ofr) * v[o0] + ofr * v[o0 + 1] : v.back();
                };
                const cd oL = interpOld (baseRaw.closedLoop.deltaL);
                const cd oR = interpOld (baseRaw.closedLoop.deltaR);
                const cd dm = 0.5 * (nL - nR);
                const cd ds = 0.5 * (nL + nR);
                nL =  dm + ds * oL;
                nR = -dm + ds * oR;
                const double wSub = octaveRamp (f, 70.0, 115.0);
                const double wHiZ = octaveRamp (f, 1100.0, 1550.0);
                const double wMag = useHiMag
                                  ? (wSub * (1.0 - octaveRamp (f, 2600.0, 3800.0)))
                                  : (wSub * (1.0 - octaveRamp (f, 1000.0, 1450.0)));
                const double mCap = (1.0 - wHiZ) * 2.5 + wHiZ * 2.0;
                const double wPh  = wSub * (1.0 - octaveRamp (f, 3400.0, 4800.0));
                auto reClamp = [&] (cd z)
                {
                    const double mDb = std::clamp (20.0 * std::log10 (std::max (std::abs (z), 1.0e-6)), -mCap, mCap) * wMag;
                    const double ang = std::clamp (std::arg (z), -0.60, 0.60) * wPh;
                    return std::polar (std::pow (10.0, mDb / 20.0), ang);
                };
                nL = reClamp (nL);
                nR = reClamp (nR);
            }
            cr.deltaL[(size_t) b] = nL;
            cr.deltaR[(size_t) b] = nR;
        }
        refinedOut = baseRaw;
        refinedOut.closedLoop = std::move (cr);

        Result c1Check;
        if (! designFromRawFile (refinedOut, fs, c1Check, nullptr, true, true, opts))
        {
            refinedOut = baseRaw;
            rep.error = "2차 보정 필터 검증에 실패했어요.";
            return rep;
        }
        rep.applied = true;
    }
    else
    {
        refinedOut = baseRaw;
        rep.postLowDb  = rep.measLowDb;
        rep.postMidDb  = rep.measMidDb;
        rep.postHighDb = rep.measHighDb;
        rep.applied = false;
    }

    rep.ok = true;
    std::string txt = meas::format ("2차 폐루프 정밀 보정 (%.0f Hz, 시계 %+.0f ppm, 신호 대 잡음 %.0f dB, 일관도 %.0f%%)\n",
                                    fs, rep.clockPpm, rep.snrDb, rep.meanCoherence * 100.0);
    if (rep.swapped)
        txt += "왼쪽과 오른쪽 마이크 채널이 바뀌어 있어서 바로잡았어요.\n";
    txt += meas::format ("  보정 전 (실측)   저음(125–400) %+.1f dB · 중음(400–1.6k) %+.1f dB · 중고음(1.6–3.5k) %+.1f dB (낮을수록 좋음)\n",
                         rep.measLowDb, rep.measMidDb, rep.measHighDb);
    if (rep.applied)
    {
        txt += meas::format ("  보정 후 (예상)   저음(125–400) %+.1f dB · 중음(400–1.6k) %+.1f dB · 중고음(1.6–3.5k) %+.1f dB\n",
                             rep.postLowDb, rep.postMidDb, rep.postHighDb);
        txt += meas::format ("  교차 검증 이득   %+.2f dB (원본 측정과 다중 자세는 그대로 유지되며 언제든 원복 가능해요)\n",
                             rep.unseenGainDb);
        txt += "판정: 보정 적용 권장 · 아래에서 미리 들어보거나 바로 적용할 수 있어요.\n";
    }
    else
    {
        txt += meas::format ("  교차 검증 이득   %+.2f dB (추가 보정 기준 +0.20 dB 미만)\n", rep.unseenGainDb);
        txt += "판정: 이미 1차 필터가 최적화되어 있어요. 억지로 보정하지 않고 지금 필터를 그대로 두는 게 좋아요.\n";
    }
    if (rep.peakDb > -1.0)
        txt += meas::format ("참고: 녹음 크기가 높아요(%.1f dBFS). 다음에는 음량을 살짝 낮춰 주세요.\n", rep.peakDb);
    rep.summaryText = std::move (txt);
    return rep;
}
} // namespace xtc::closedloop
