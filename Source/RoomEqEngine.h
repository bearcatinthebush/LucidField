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
} // namespace xtc::roomeq
