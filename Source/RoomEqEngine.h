#pragma once

// LucidField — 3D Head-Tracked Room Curve Visualization Engine (header-only, JUCE-free).
//
// Read-only diagnostic model for the Room Diagnosis ("방 진단 → 룸 커브") view:
//   - Evaluates the listener's measured 25-534 Hz room response (450 ms FDW, 4-path, EB-shrunk)
//     around their preserved smooth house curve (e.g. Dirac ART / Harman bass shelf).
//   - 3D Position-Only Kriging (x, y, z; yaw-invariant because room standing waves do not rotate with
//     head yaw) with continuous Top-8 water-filling and 3.5..6.5 cm sweet-spot deadband so the user
//     can inspect live low-frequency room variation as they move in 3D (<2 us/query, zero heap allocs).

#include "XtcDesign.h"
#include "DynamicConvolver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace xtc::roomeq
{
inline double sampleRoomErrDb (const RoomEqPoseMap& pose, double fHz) noexcept
{
    const double pos = 12.0 * std::log2 (std::max (fHz, 1.0) / kRoomEqF0Hz);
    const int i0 = std::clamp ((int) std::floor (pos), 0, kRoomEqBins - 2);
    const double t = std::clamp (pos - (double) i0, 0.0, 1.0);
    const double em = (double) pose.midErrDb[(size_t) i0]    * (1.0 - t) + (double) pose.midErrDb[(size_t) (i0 + 1)]    * t;
    const double es = (double) pose.stereoErrDb[(size_t) i0] * (1.0 - t) + (double) pose.stereoErrDb[(size_t) (i0 + 1)] * t;
    return 0.72 * em + 0.28 * es;
}

inline double effectiveRoomErrDb (const RoomEqPoseMap& pose, const RoomEqPoseMap* frontFallback, double fHz) noexcept
{
    double errDb = sampleRoomErrDb (pose, fHz);
    if (frontFallback != nullptr && pose.kind != 0u && pose.validLoHz > 35.0f)
    {
        // Smoothly fall back to Front's full-band bass below a 45s continuous-scan anchor's validLoHz (~130 Hz)
        const double wPose = octaveRamp (fHz, 0.85 * (double) pose.validLoHz, (double) pose.validLoHz);
        const double frErr = sampleRoomErrDb (*frontFallback, fHz);
        errDb = (1.0 - wPose) * frErr + wPose * errDb;
    }
    return errDb;
}

//------------------------------------------------------------------------------
// 3D Position-Only Room-Acoustics Kriging (x, y, z; yaw-invariant).
// Uses Matérn-3/2 length scales {22, 16, 20} cm + continuous Top-8 water-filling cap
// + 3.5..6.5 cm sweet-spot deadband so normal seat fidgeting stays locked on the 2-sweep Front reference.
struct RoomKriging3D
{
    static constexpr int    kMaxPoints     = dyn::kMaxPoseBins;     // 32
    static constexpr int    kMaxActive     = dyn::kMaxActiveBlend;  // 8
    static constexpr double kReach[3]      = { 22.0, 16.0, 20.0 };  // x, y, z (cm)
    static constexpr double kDoubt         = 0.02;
    static constexpr double kDupMaxLike    = 0.985;                 // ~2.5 cm duplicate guard

    int    points = 0;
    int    index[kMaxPoints] = {};
    double at[kMaxPoints][3] = {}, lo[3] = {}, hi[3] = {};
    double solved[kMaxPoints + 1][kMaxPoints + 1] = {};

    static double likeness (const double* a, const double* b) noexcept
    {
        double d2 = 0.0;
        for (int c = 0; c < 3; ++c)
        {
            const double dc = (a[c] - b[c]) / kReach[c];
            d2 += dc * dc;
        }
        const double r = std::sqrt (3.0 * d2);
        return (1.0 + r) * std::exp (-r);
    }

    void prepare (const RoomEqPoseMap* poses, int numPoses) noexcept
    {
        points = 0;
        if (poses == nullptr || numPoses <= 0) return;

        int n = 0;
        for (int m = 0; m < std::min (numPoses, kMaxPoints); ++m)
        {
            const double cand[3] = {
                m == 0 ? 0.0 : (double) poses[m].xCm,
                m == 0 ? 0.0 : (double) poses[m].yCm,
                m == 0 ? 0.0 : (double) poses[m].zCm
            };
            if (m > 0)
            {
                double maxL = 0.0;
                for (int j = 0; j < n; ++j)
                    maxL = std::max (maxL, likeness (cand, at[j]));
                if (maxL >= kDupMaxLike)
                    continue;
            }
            index[n] = m;
            for (int c = 0; c < 3; ++c)
            {
                at[n][c] = cand[c];
                lo[c]    = (n == 0) ? cand[c] : std::min (lo[c], cand[c]);
                hi[c]    = (n == 0) ? cand[c] : std::max (hi[c], cand[c]);
            }
            ++n;
        }
        if (n < 1) return;
        if (n == 1) { points = 1; return; }

        const int N = n + 1;
        double a[kMaxPoints + 1][2 * (kMaxPoints + 1)] = {};
        for (int i = 0; i < N; ++i)
        {
            for (int j = 0; j < N; ++j)
                a[i][j] = (i < n && j < n)
                        ? (likeness (at[i], at[j]) + (i == j && i > 0 ? kDoubt : 0.0))
                        : (i == j ? 0.0 : 1.0);
            a[i][N + i] = 1.0;
        }
        for (int c = 0; c < N; ++c)
        {
            int p = c;
            for (int i = c + 1; i < N; ++i)
                if (std::abs (a[i][c]) > std::abs (a[p][c])) p = i;
            if (std::abs (a[p][c]) < 1.0e-12) return;
            for (int j = 0; j < 2 * N; ++j) std::swap (a[c][j], a[p][j]);
            const double sc = 1.0 / a[c][c];
            for (int j = 0; j < 2 * N; ++j) a[c][j] *= sc;
            for (int i = 0; i < N; ++i)
                if (i != c && a[i][c] != 0.0)
                {
                    const double f = a[i][c];
                    for (int j = 0; j < 2 * N; ++j) a[i][j] -= f * a[c][j];
                }
        }
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j)
                solved[i][j] = a[i][N + j];
        points = n;
    }

    void weights (float xCm, float yCm, float zCm, float* outW) const noexcept
    {
        for (int m = 0; m < kMaxPoints; ++m) outW[m] = 0.0f;
        if (points <= 1 || ! std::isfinite (xCm) || ! std::isfinite (yCm) || ! std::isfinite (zCm))
        {
            outW[0] = 1.0f;
            return;
        }
        // Sweet-spot deadband (3.5..6.5 cm): normal head micro-sway stays 100% on 2-sweep Front reference
        const double dist3d = std::sqrt ((double) xCm * xCm + (double) yCm * yCm + (double) zCm * zCm);
        if (dist3d <= 3.5)
        {
            outW[0] = 1.0f;
            return;
        }
        const double moveShare = std::clamp ((dist3d - 3.5) / 3.0, 0.0, 1.0);

        double q[3] = { std::clamp ((double) xCm, lo[0], hi[0]),
                        std::clamp ((double) yCm, lo[1], hi[1]),
                        std::clamp ((double) zCm, lo[2], hi[2]) };
        double like[kMaxPoints + 1] {};
        for (int i = 0; i < points; ++i) like[i] = likeness (q, at[i]);
        like[points] = 1.0;

        double w[kMaxPoints] {};
        double sum = 0.0;
        int active = 0;
        for (int i = 0; i < points; ++i)
        {
            double s = 0.0;
            for (int j = 0; j <= points; ++j) s += solved[i][j] * like[j];
            if (std::isfinite (s) && s > 1.0e-6) { w[i] = s; sum += s; ++active; }
        }
        if (! std::isfinite (sum) || sum <= 1.0e-9)
        {
            outW[0] = 1.0f;
            return;
        }
        // Continuous C0 water-filling Top-8 cap
        if (active > kMaxActive)
        {
            double sorted[kMaxPoints];
            for (int i = 0; i < points; ++i) sorted[i] = w[i];
            std::sort (sorted, sorted + points, std::greater<double>());
            const double tau = sorted[kMaxActive];
            sum = 0.0;
            for (int i = 0; i < points; ++i)
            {
                w[i] = std::max (0.0, w[i] - tau);
                sum += w[i];
            }
            if (sum <= 1.0e-9) { outW[0] = 1.0f; return; }
        }
        for (int i = 0; i < points; ++i)
            outW[index[i]] = (float) ((w[i] / sum) * moveShare);
        outW[0] += (float) (1.0 - moveShare);
    }
};

//------------------------------------------------------------------------------
// Lock-free UI Room Curve snapshot & lightweight 3D preview evaluator (<2 us per query, zero heap allocs).
// Displays the listener's measured room curve (25-534 Hz) against their smooth preserved house curve
// at their live 3D head pose, plus the Front reference curve for live movement comparison.
struct CurveSnapshot
{
    bool  valid        = false;
    bool  hasTargetRef = false;  // true when the listener's preserved smooth house curve (e.g. Dirac ART / Harman) is attached
    int   numPoses     = 0;      // 1=Front only, >=2=3D spatial map
    bool  tracking3D   = false;
    float poseXCm      = 0.0f, poseYCm = 0.0f, poseZCm = 0.0f;
    float frontWeight  = 1.0f;
    float rawStdLoDb   = 0.0f;   // 35-150 Hz std around preserved reference curve
    float rawStdHiDb   = 0.0f;   // 150-400 Hz std around preserved reference curve
    float rawPeakDb    = 0.0f, rawPeakHz = 0.0f;  // worst positive modal peak (32-420 Hz)
    float rawDipDb     = 0.0f, rawDipHz  = 0.0f;  // deepest dip / SBIR notch (32-420 Hz)
    std::array<float, kRoomEqBins> freqHz     {};
    std::array<float, kRoomEqBins> targetDb   {}; // preserved smooth house curve anchored to 0 dB @ 350-550 Hz
    std::array<float, kRoomEqBins> errDb      {}; // pure deviation from targetDb at current 3D pose
    std::array<float, kRoomEqBins> rawDb      {}; // actual measured room curve at current 3D pose (= targetDb + errDb)
    std::array<float, kRoomEqBins> frontRawDb {}; // measured Front room curve (= targetDb + frontErrDb)
};

struct PreviewModel
{
    std::vector<RoomEqPoseMap> ordered;
    RoomKriging3D kriging;
    std::array<float, kRoomEqBins> targetRefDb {};
    bool hasTargetRef = false;

    void load (const std::vector<RoomEqPoseMap>& maps,
               const std::array<float, kRoomEqBins>* targetCurveDb = nullptr)
    {
        ordered.clear();
        kriging = {};
        targetRefDb.fill (0.0f);
        hasTargetRef = false;
        if (maps.empty()) return;
        if (targetCurveDb != nullptr)
        {
            targetRefDb  = *targetCurveDb;
            hasTargetRef = true;
        }
        ordered.reserve (std::min<size_t> (maps.size(), (size_t) RoomKriging3D::kMaxPoints));
        size_t frontIdx = 0;
        for (size_t i = 0; i < maps.size(); ++i)
            if (maps[i].kind == 0u) { frontIdx = i; break; }
        ordered.push_back (maps[frontIdx]);
        for (size_t i = 0; i < maps.size() && ordered.size() < (size_t) RoomKriging3D::kMaxPoints; ++i)
        {
            if (i == frontIdx || maps[i].kind == 0u) continue;
            ordered.push_back (maps[i]);
        }
        kriging.prepare (ordered.data(), (int) ordered.size());
    }

    bool empty() const noexcept { return ordered.empty(); }
    int  numPoses() const noexcept { return (int) ordered.size(); }

    CurveSnapshot evaluate (float xCm, float yCm, float zCm, bool trackingLocked) const noexcept
    {
        CurveSnapshot snap {};
        if (ordered.empty()) return snap;
        const int M = (int) ordered.size();
        const RoomEqPoseMap* frontPtr = &ordered[0];

        float w[RoomKriging3D::kMaxPoints] {};
        const bool track3d = (trackingLocked && M > 1);
        if (! track3d) w[0] = 1.0f;
        else           kriging.weights (xCm, yCm, zCm, w);

        snap.valid        = true;
        snap.hasTargetRef = hasTargetRef;
        snap.numPoses     = M;
        snap.tracking3D   = track3d;
        snap.poseXCm      = track3d ? xCm : 0.0f;
        snap.poseYCm      = track3d ? yCm : 0.0f;
        snap.poseZCm      = track3d ? zCm : 0.0f;
        snap.frontWeight  = w[0];

        double sumRawLo = 0.0, sumRawLo2 = 0.0;
        double sumRawHi = 0.0, sumRawHi2 = 0.0;
        int nLo = 0, nHi = 0;

        for (int b = 0; b < kRoomEqBins; ++b)
        {
            const double f = roomEqBinFreqHz (b);
            double rawAcc = 0.0;
            for (int m = 0; m < M; ++m)
            {
                const double wm = (double) w[m];
                if (wm <= 1.0e-6) continue;
                rawAcc += wm * effectiveRoomErrDb (ordered[(size_t) m], frontPtr, f);
            }
            const double frErr = sampleRoomErrDb (*frontPtr, f);
            const double tgt   = hasTargetRef ? (double) targetRefDb[(size_t) b] : 0.0;
            snap.freqHz[(size_t) b]     = (float) f;
            snap.targetDb[(size_t) b]   = (float) tgt;
            snap.errDb[(size_t) b]      = (float) rawAcc;
            snap.rawDb[(size_t) b]      = (float) (tgt + rawAcc);
            snap.frontRawDb[(size_t) b] = (float) (tgt + frErr);

            if (f >= 32.0 && f <= 420.0)
            {
                if (rawAcc > (double) snap.rawPeakDb) { snap.rawPeakDb = (float) rawAcc; snap.rawPeakHz = (float) f; }
                if (rawAcc < (double) snap.rawDipDb)  { snap.rawDipDb  = (float) rawAcc; snap.rawDipHz  = (float) f; }
            }

            if (f >= 35.0 && f < 150.0)
            {
                sumRawLo += rawAcc; sumRawLo2 += rawAcc * rawAcc;
                ++nLo;
            }
            else if (f >= 150.0 && f <= 400.0)
            {
                sumRawHi += rawAcc; sumRawHi2 += rawAcc * rawAcc;
                ++nHi;
            }
        }
        auto stdOf = [] (double s, double s2, int n) -> float
        {
            if (n <= 1) return 0.0f;
            const double mu = s / (double) n;
            return (float) std::sqrt (std::max (0.0, s2 / (double) n - mu * mu));
        };
        snap.rawStdLoDb = stdOf (sumRawLo, sumRawLo2, nLo);
        snap.rawStdHiDb = stdOf (sumRawHi, sumRawHi2, nHi);
        return snap;
    }
};

//------------------------------------------------------------------------------
// The same room over the whole range and for each loudspeaker by itself: 20 Hz .. 20 kHz in 1/24 octaves, at the measured seat.
// Each loudspeaker is what both ears get of it together, so an ear bud that sits a little differently or a head that is turned a
// little hardly shows. One loudspeaker alone is about 2 dB lower in the bass than the curve above, where both play together.
static constexpr int    kFullCurveBins = 240;     // 20.00 .. 19897 Hz
static constexpr double kFullCurveF0Hz = 20.0;

inline double fullCurveBinFreqHz (int idx) noexcept
{
    return kFullCurveF0Hz * std::pow (2.0, (double) idx / 24.0);
}

struct FullRangeRoomCurve
{
    bool     valid       = false;
    double   sampleRate  = 48000.0;
    uint32_t micCalMask  = 0;                       // microphone calibration that is in the curves: bit 0 = left, bit 1 = right
    std::array<float, kFullCurveBins> freqHz  {};
    std::array<float, kFullCurveBins> leftDb  {};   // left loudspeaker, 0 dB = both loudspeakers' mean over 350-550 Hz
    std::array<float, kFullCurveBins> rightDb {};   // right loudspeaker, against the same 0 dB: a louder side stays louder
    std::array<float, kFullCurveBins> avgDb   {};   // power mean of the two
    float lrDiffRmsLoDb  = 0.0f;                    // left against right, 25-600 Hz (dB rms)
    float lrDiffRmsHiDb  = 0.0f;                    // left against right, 600-4000 Hz (dB rms)
    float lrMaxDiffDb    = 0.0f;                    // largest left - right over 25-4000 Hz, with its sign
    float lrMaxDiffHz    = 0.0f;
};

struct LeftRightDiff { float rmsLoDb = 0.0f, rmsHiDb = 0.0f, maxDb = 0.0f, maxHz = 0.0f; };

inline LeftRightDiff leftRightDiff (const std::array<float, kFullCurveBins>& leftDb, const std::array<float, kFullCurveBins>& rightDb) noexcept
{
    LeftRightDiff d;
    double lo = 0.0, hi = 0.0;
    int nLo = 0, nHi = 0;
    for (int b = 0; b < kFullCurveBins; ++b)
    {
        const double f = fullCurveBinFreqHz (b);
        if (f < 25.0 || f > 4000.0) continue;
        const float diff = leftDb[(size_t) b] - rightDb[(size_t) b];
        if (f < 600.0) { lo += (double) diff * diff; ++nLo; }
        else           { hi += (double) diff * diff; ++nHi; }
        if (std::abs (diff) > std::abs (d.maxDb)) { d.maxDb = diff; d.maxHz = (float) f; }
    }
    d.rmsLoDb = nLo > 0 ? (float) std::sqrt (lo / nLo) : 0.0f;
    d.rmsHiDb = nHi > 0 ? (float) std::sqrt (hi / nHi) : 0.0f;
    return d;
}

// Full width at half maximum of the smoothing, in octaves: 1/12 up to 110 Hz, 1/6 from 220 Hz to 1 kHz, 1/3 from 2.5 kHz
inline double fullCurveSmoothingOct (double fHz) noexcept
{
    if (fHz <= 1000.0)
    {
        const double t = std::clamp (std::log2 (std::max (fHz, 1.0) / 110.0), 0.0, 1.0);
        return (1.0 - t) / 12.0 + t / 6.0;
    }
    const double t = std::clamp (std::log2 (fHz / 1000.0) / std::log2 (2.5), 0.0, 1.0);
    return (1.0 - t) / 6.0 + t / 3.0;
}

// irSet: the 150 ms responses of the measured seat, with the calibration of the microphones already in them (once). Low
// frequencies are taken over the whole length, 1 kHz over 40 ms, 4 kHz and above over 15 ms.
inline bool extractFullRangeRoomCurve (const std::vector<FrontResponses>& irSet, double fs, FullRangeRoomCurve& out)
{
    out = {};
    if (irSet.empty() || ! (fs >= 8000.0) || ! std::isfinite (fs)) return false;
    for (const auto& fr : irSet)
        for (const auto& h : fr.h)
            if (h.size() < 256) return false;

    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int N = 32768 * scale, H = N / 2 + 1;
    const double binHz = fs / (double) N;
    const int preDir  = (int) std::lround (2.0e-3 * fs);
    const int preFade = std::max (4, (int) std::lround (1.5e-3 * fs));

    // What both ears get of one loudspeaker: the two responses go into one transform as real and imaginary part, and
    // |X(k)|^2 + |X(-k)|^2 is twice the sum of their powers.
    std::vector<cd> X ((size_t) N);
    auto addPower = [&] (const std::vector<float>& a, const std::vector<float>& b, int st, int pkMax, double winMs, double taperMs,
                         const std::vector<double>& share, std::vector<double>& acc)
    {
        std::fill (X.begin(), X.end(), cd (0.0, 0.0));
        const int endRef = pkMax + (int) std::lround (winMs * 1.0e-3 * fs);
        const int tapS   = (int) std::lround (taperMs * 1.0e-3 * fs);
        for (int q = 0; q < 2; ++q)
        {
            const auto& ir = q == 0 ? a : b;
            const int len = std::min (N, std::max (0, std::min ((int) ir.size(), endRef) - st));
            const int tap = std::min (tapS, std::max (4, len / 4));
            const int pf  = std::min (preFade, std::max (0, len / 8));
            for (int i = 0; i < len; ++i)
            {
                double w = 1.0;
                if (i < pf && st > 0)
                    w *= 0.5 - 0.5 * std::cos (kPi * (double) i / (double) pf);
                if (i >= len - tap)
                    w *= 0.5 + 0.5 * std::cos (kPi * (double) (i - (len - tap)) / (double) tap);
                const double v = (double) ir[(size_t) (st + i)] * w;
                X[(size_t) i] += q == 0 ? cd (v, 0.0) : cd (0.0, v);
            }
        }
        fft (X, false);
        for (int k = 0; k < H; ++k)
            if (share[(size_t) k] > 0.0)
                acc[(size_t) k] += share[(size_t) k] * 0.25 * (std::norm (X[(size_t) k]) + std::norm (X[(size_t) ((N - k) % N)]));
    };

    std::vector<double> wLong ((size_t) H), wMid ((size_t) H), wShort ((size_t) H);
    for (int k = 0; k < H; ++k)
    {
        const double f = (double) k * binHz;
        wLong[(size_t) k]  = k == 0 ? 1.0 : 1.0 - octaveRamp (f, 300.0, 1000.0);
        wShort[(size_t) k] = k == 0 ? 0.0 : octaveRamp (f, 1000.0, 4000.0);
        wMid[(size_t) k]   = std::max (0.0, 1.0 - wLong[(size_t) k] - wShort[(size_t) k]);
    }

    auto peakAt = [] (const std::vector<float>& h)
    {
        int pk = 0; float mx = 0.0f;
        for (size_t i = 0; i < h.size(); ++i)
            if (std::abs (h[i]) > mx) { mx = std::abs (h[i]); pk = (int) i; }
        return pk;
    };

    std::vector<double> accL ((size_t) H, 0.0), accR ((size_t) H, 0.0);
    for (const auto& fr : irSet)
    {
        const int pk0 = peakAt (fr.h[0]), pk3 = peakAt (fr.h[3]);
        const int st = std::max (0, std::min (pk0, pk3) - preDir), pkMax = std::max (pk0, pk3);
        size_t shortest = fr.h[0].size();
        for (const auto& h : fr.h) shortest = std::min (shortest, h.size());
        const double useMs = std::clamp ((double) std::max (0, (int) shortest - pkMax) / fs * 1000.0 - 1.0, 20.0, 166.0);

        std::vector<double> pL ((size_t) H, 0.0), pR ((size_t) H, 0.0);
        const struct { double ms, taper; const std::vector<double>& share; } windows[3] = {
            { useMs,                  std::min (18.0, 0.2 * useMs), wLong },
            { std::min (useMs, 40.0), 8.0,                          wMid },
            { std::min (useMs, 15.0), 4.0,                          wShort }
        };
        for (const auto& w : windows)
        {
            addPower (fr.h[0], fr.h[1], st, pkMax, w.ms, w.taper, w.share, pL);
            addPower (fr.h[2], fr.h[3], st, pkMax, w.ms, w.taper, w.share, pR);
        }

        // Every sweep counts the same, however loud it was
        double refSum = 0.0, refW = 0.0;
        for (int k = 1; k < H; ++k)
        {
            const double f = (double) k * binHz;
            if (f < 500.0 || f > 1800.0) continue;
            refSum += 10.0 * std::log10 (0.5 * (pL[(size_t) k] + pR[(size_t) k]) + 1.0e-30) / (double) k;
            refW   += 1.0 / (double) k;
        }
        const double gain = std::pow (10.0, -(refW > 0.0 ? refSum / refW : 0.0) / 10.0) / (double) irSet.size();
        for (int k = 0; k < H; ++k)
        {
            accL[(size_t) k] += gain * pL[(size_t) k];
            accR[(size_t) k] += gain * pR[(size_t) k];
        }
    }

    std::vector<double> dbL ((size_t) H), dbR ((size_t) H), dbA ((size_t) H), oct ((size_t) H, 0.0);
    for (int k = 0; k < H; ++k)
    {
        dbL[(size_t) k] = 10.0 * std::log10 (accL[(size_t) k] + 1.0e-30);
        dbR[(size_t) k] = 10.0 * std::log10 (accR[(size_t) k] + 1.0e-30);
        dbA[(size_t) k] = 10.0 * std::log10 (0.5 * (accL[(size_t) k] + accR[(size_t) k]) + 1.0e-30);
        if (k > 0) oct[(size_t) k] = std::log2 ((double) k * binHz);
    }

    // The measuring sweep runs from 20 Hz to 20 kHz. Above it there is nothing (-50 dB and less), which must not pull down the
    // smoothed curve from 15 kHz on.
    const int kMin = std::clamp ((int) std::ceil (kFullCurveF0Hz / binHz), 1, H - 1);
    const int kMax = std::clamp ((int) std::floor (20000.0 / binHz), kMin, H - 1);
    std::array<double, kFullCurveBins> sL {}, sR {}, sA {};
    double anchor = 0.0;
    int nAnchor = 0;
    for (int b = 0; b < kFullCurveBins; ++b)
    {
        const double f = fullCurveBinFreqHz (b), u = std::log2 (f), kc = f / binHz;
        const double sigma = fullCurveSmoothingOct (f) / 2.354820045, r = std::pow (2.0, 2.6 * sigma);
        const int lo = std::clamp ((int) std::floor (kc / r), kMin, kMax);
        const int hi = std::clamp ((int) std::ceil (kc * r), lo, kMax);
        double nL = 0.0, nR = 0.0, nA = 0.0, den = 0.0;
        for (int k = lo; k <= hi; ++k)
        {
            const double z = (oct[(size_t) k] - u) / sigma, w = std::exp (-0.5 * z * z) / (double) k;
            nL += w * dbL[(size_t) k];
            nR += w * dbR[(size_t) k];
            nA += w * dbA[(size_t) k];
            den += w;
        }
        const bool any = den > 1.0e-18;
        sL[(size_t) b] = any ? nL / den : dbL[(size_t) hi];
        sR[(size_t) b] = any ? nR / den : dbR[(size_t) hi];
        sA[(size_t) b] = any ? nA / den : dbA[(size_t) hi];
        if (f >= 350.0 && f <= 550.0) { anchor += sA[(size_t) b]; ++nAnchor; }
    }
    anchor /= (double) std::max (1, nAnchor);

    out.sampleRate = fs;
    out.valid = true;
    for (int b = 0; b < kFullCurveBins; ++b)
    {
        out.freqHz[(size_t) b]  = (float) fullCurveBinFreqHz (b);
        out.leftDb[(size_t) b]  = (float) std::clamp (sL[(size_t) b] - anchor, -36.0, 36.0);
        out.rightDb[(size_t) b] = (float) std::clamp (sR[(size_t) b] - anchor, -36.0, 36.0);
        out.avgDb[(size_t) b]   = (float) std::clamp (sA[(size_t) b] - anchor, -36.0, 36.0);
        if (! std::isfinite (sL[(size_t) b]) || ! std::isfinite (sR[(size_t) b]) || ! std::isfinite (sA[(size_t) b])) out.valid = false;
    }
    if (! out.valid) { out = {}; return false; }
    const auto d = leftRightDiff (out.leftDb, out.rightDb);
    out.lrDiffRmsLoDb = d.rmsLoDb;
    out.lrDiffRmsHiDb = d.rmsHiDb;
    out.lrMaxDiffDb   = d.maxDb;
    out.lrMaxDiffHz   = d.maxHz;
    return true;
}

// One curve as text for REW ("Import frequency response"), Equalizer APO or VituixCAD; MicCalibration.h reads it too
enum class CurveChannel { left, right, average };

inline std::string formatRewTxt (const FullRangeRoomCurve& c, CurveChannel ch)
{
    if (! c.valid) return {};
    const char* what = ch == CurveChannel::left ? "Left Speaker, 2-ear power" : ch == CurveChannel::right ? "Right Speaker, 2-ear power"
                                                                              : "Average of both speakers, 2-ear power";
    static const char* const cal[4] = { "None", "L applied", "R applied", "L+R applied" };
    const auto& db = ch == CurveChannel::left ? c.leftDb : ch == CurveChannel::right ? c.rightDb : c.avgDb;
    char line[160];
    std::string s;
    s.reserve (4096);
    std::snprintf (line, sizeof (line), "* LucidField Room Response Export (%s)\n", what);                                    s += line;
    std::snprintf (line, sizeof (line), "* Sample Rate: %.0f Hz | Window: 150 ms FDW | Smoothing: Var (1/12-1/6-1/3 oct)\n", c.sampleRate); s += line;
    std::snprintf (line, sizeof (line), "* Mic Calibration: %s\n", cal[c.micCalMask & 3u]);                                    s += line;
    s += "* Anchor: 0.0 dB @ 350-550 Hz (shared L/R balance preserved)\n";
    s += "* Note: Above 1.5 kHz includes in-ear pinna/concha resonance\n";
    s += "* Frequency(Hz)\tMagnitude(dB)\n";
    for (int b = 0; b < kFullCurveBins; ++b)
    {
        const double v = std::round ((double) db[(size_t) b] * 100.0) / 100.0;
        std::snprintf (line, sizeof (line), "%.2f\t%.2f\n", fullCurveBinFreqHz (b), v + 0.0);      // + 0.0: no "-0.00"
        for (char* p = line; *p != 0; ++p)
            if (*p == ',') *p = '.';            // the program we run in may write numbers its own way
        s += line;
    }
    return s;
}
} // namespace xtc::roomeq
