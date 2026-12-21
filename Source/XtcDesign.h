// ClearXTC — crosstalk-cancellation filter design (header-only, JUCE-free, unit-testable).
//
// Design principle ("no timbre change", centre-preserving):
//   * The symmetric 2x2 loudspeaker->ear plant diagonalises into a SUM (centre) and
//     DIFFERENCE (side) channel:  X_s = 1 + G,  X_d = 1 - G,  G = contra/ipsi transfer ratio.
//   * The SUM channel is not processed at all (H_s = 1, pure delay): mono / centre content
//     leaves the speakers identical to bypass, whatever the listener's head is like.
//   * Crosstalk vanishes when side content reaches the ears with the same response as centre
//     content:  (1-G) H_d = (1+G).  H_d is fitted to MANY heads at once (sphere models from
//     anthropometry + measured HRTFs) with a weighted minimax (Lawson) solve per frequency,
//     so the worst-fitting head is as good as possible. Where heads disagree, H_d backs off
//     toward 1 instead of producing errors that would be heard as colouration.
//   * |H_d| is capped at maxBoost (only bites in the deep bass).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>
#include "VectorFieldDecomposer.h"

namespace xtc
{
using cd = std::complex<double>;
constexpr double kPi = 3.14159265358979323846;
constexpr double kSpeedOfSound = 343.0;
// Duda-Martens' series uses the opposite time convention; +1 keeps it, -1 conjugates so that
// the contralateral path lags (negative phase slope). Verified by design_test.
constexpr int kRigidSpherePhaseSign = -1;

inline double db (double v) { return 20.0 * std::log10 (std::max (v, 1e-9)); }

inline const std::vector<cd>& fftTwiddlesFwd64k()
{
    static const std::vector<cd> table = []
    {
        constexpr size_t kMaxN = 65536;
        std::vector<cd> t (kMaxN);
        for (size_t len = 2; len <= kMaxN; len <<= 1)
        {
            const double ang = -2.0 * kPi / double (len);
            const size_t half = len / 2;
            for (size_t j = 0; j < half; ++j)
                t[half + j] = std::polar (1.0, ang * double (j));
        }
        return t;
    }();
    return table;
}

inline void fft (std::vector<cd>& a, bool inverse)
{
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i)
    {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap (a[i], a[j]);
    }
    const auto& pre = fftTwiddlesFwd64k();
    std::vector<cd> tw;
    if (n > 65536)
        tw.resize (n / 2);
    for (size_t len = 2; len <= n; len <<= 1)
    {
        const size_t half = len / 2;
        if (len <= 65536)
        {
            const cd* __restrict tp = pre.data() + half;
            if (! inverse)
            {
                for (size_t i = 0; i < n; i += len)
                    for (size_t j = 0; j < half; ++j)
                    {
                        const cd u = a[i + j], v = a[i + j + half] * tp[j];
                        a[i + j] = u + v;
                        a[i + j + half] = u - v;
                    }
            }
            else
            {
                for (size_t i = 0; i < n; i += len)
                    for (size_t j = 0; j < half; ++j)
                    {
                        const cd u = a[i + j], v = a[i + j + half] * std::conj (tp[j]);
                        a[i + j] = u + v;
                        a[i + j + half] = u - v;
                    }
            }
        }
        else
        {
            const double ang = 2.0 * kPi / double (len) * (inverse ? 1.0 : -1.0);
            for (size_t j = 0; j < half; ++j)
                tw[j] = std::polar (1.0, ang * double (j));
            for (size_t i = 0; i < n; i += len)
                for (size_t j = 0; j < half; ++j)
                {
                    const cd u = a[i + j], v = a[i + j + half] * tw[j];
                    a[i + j] = u + v;
                    a[i + j + half] = u - v;
                }
        }
    }
    if (inverse)
    {
        const double invN = 1.0 / double (n);
        for (auto& x : a) x *= invN;
    }
}

// ---------------------------------------------------------------------------
// Sphere head models. Radius = ITD-optimal radius of Algazi, Avendano & Duda (2001):
//   a = 0.51*W/2 + 0.019*H/2 + 0.18*D/2 + 32 mm   (W width, H height, D depth, mm)
// ---------------------------------------------------------------------------
struct HeadModel
{
    const char* name;
    double widthMm, heightMm, depthMm;
    double priority;   // weight in the blend (East-Asian heads highest)
};

inline const std::vector<HeadModel>& headModels()
{
    static const std::vector<HeadModel> m {
        { "Large East-Asian (KR male ~95th pct)", 170.0, 240.0, 200.0, 1.00 },
        { "Korean adult mean (1997 survey)",      161.0, 227.6, 192.0, 0.90 },
        { "Japanese adult male (AIST, approx.)",  159.0, 230.0, 192.0, 0.85 },
        { "Chinese adult male P50 (GB/T 10000)",  154.0, 225.0, 184.0, 0.85 },
        { "Chinese adult female P50 (GB/T 10000)",149.0, 215.0, 176.0, 0.75 },
        { "CAESAR Caucasian male mean",           151.5, 230.0, 195.4, 0.60 },
        { "CIPIC database mean",                  144.9, 214.6, 199.6, 0.60 },
        { "KEMAR manikin",                        152.0, 218.0, 191.0, 0.60 },
    };
    return m;
}

inline double algaziRadiusM (const HeadModel& h)
{
    return (0.51 * h.widthMm / 2.0 + 0.019 * h.heightMm / 2.0 + 0.18 * h.depthMm / 2.0 + 32.0) * 1e-3;
}

// Head circumference (tape around brow and back of the head) -> ITD radius: the Korean mean head
// (circumference ~57 cm) scaled uniformly, then Algazi. 57 cm -> 9.25 cm, 65 cm -> 10.1 cm.
inline double radiusFromCircumferenceM (double circumferenceCm)
{
    const auto& kr = headModels()[1];
    const double s = circumferenceCm / 57.0;
    return algaziRadiusM ({ "", kr.widthMm * s, kr.heightMm * s, kr.depthMm * s, 1.0 });
}

// Brown & Duda single-pole/zero head shadow; theta = incidence angle from the ear axis.
inline cd headShadow (double w, double theta, double a)
{
    const double w0 = kSpeedOfSound / a;
    const double aMin = 0.1, thetaMin = 150.0 * kPi / 180.0;
    const double alpha = (1.0 + aMin / 2.0) + (1.0 - aMin / 2.0) * std::cos (theta / thetaMin * kPi);
    return cd (1.0, alpha * w / (2.0 * w0)) / cd (1.0, w / (2.0 * w0));
}

inline double woodworth (double theta, double a)
{
    if (theta < kPi / 2.0) return -a / kSpeedOfSound * std::cos (theta);
    return a / kSpeedOfSound * (theta - kPi / 2.0);
}

// Brown & Duda approximation. Kept ONLY as the reference for estimating the ITD radius of
// measured heads (so size scaling stays consistent with the Algazi radii); not used as a plant.
inline cd sphereGBrownDuda (double w, double halfAngleDeg, double distanceM, double a, double earOffsetDeg)
{
    const double ts = halfAngleDeg * kPi / 180.0;
    const double r = std::max (distanceM, 2.0 * a);
    const double off = earOffsetDeg * kPi / 180.0;
    const double thI = kPi / 2.0 + off - ts, thC = kPi / 2.0 + off + ts;
    const double rI = std::sqrt (r * r + a * a - 2.0 * r * a * std::sin (ts));
    const double rC = std::sqrt (r * r + a * a + 2.0 * r * a * std::sin (ts));
    const double dt = woodworth (thC, a) - woodworth (thI, a);
    return (rI / rC) * headShadow (w, thC, a) / headShadow (w, thI, a) * std::polar (1.0, -w * dt);
}

// Exact rigid-sphere transfer function (Rayleigh series, Duda & Martens 1998 recurrence):
// pressure at a point on a rigid sphere of radius a, point source at distance r, incidence
// angle theta (between source direction and the ear's position vector), relative to the
// free-field pressure at the sphere centre. Includes near-field effects.
inline cd rigidSphereH (double w, double a, double r, double theta)
{
    const double mu = std::max (w * a / kSpeedOfSound, 1e-6), rho = r / a, x = std::cos (theta);
    const cd j (0.0, 1.0);
    const cd zr = 1.0 / (j * mu * rho), za = 1.0 / (j * mu);
    cd qr2 = zr, qr1 = zr * (1.0 - zr), qa2 = za, qa1 = za * (1.0 - za);
    double P2 = 1.0, P1 = x;
    cd sum = zr / (za * (za - 1.0));
    cd term = (3.0 * x * zr * (zr - 1.0)) / (za * (2.0 * za * za - 2.0 * za + 1.0));
    sum += term;
    double oldRatio = 1.0, newRatio = std::abs (term) / std::abs (sum);
    for (int m = 2; m < 400 && (oldRatio > 1e-9 || newRatio > 1e-9); ++m)
    {
        const cd Qr = -(2.0 * m - 1.0) * zr * qr1 + qr2;
        const cd Qa = -(2.0 * m - 1.0) * za * qa1 + qa2;
        const double P = ((2.0 * m - 1.0) * x * P1 - (m - 1.0) * P2) / m;
        term = ((2.0 * m + 1.0) * P * Qr) / ((m + 1.0) * za * Qa - qa1);
        sum += term;
        qr2 = qr1; qr1 = Qr; qa2 = qa1; qa1 = Qa; P2 = P1; P1 = P;
        oldRatio = newRatio; newRatio = std::abs (term) / std::abs (sum);
    }
    return (rho * std::exp (-j * mu) * sum) / (j * mu);
}

// Contra/ipsi ratio for the exact rigid sphere (ears earOffsetDeg behind the interaural axis).
inline cd sphereG (double w, double halfAngleDeg, double distanceM, double a, double earOffsetDeg)
{
    const double ts = halfAngleDeg * kPi / 180.0;
    const double r = std::max (distanceM, 2.0 * a);
    const double off = earOffsetDeg * kPi / 180.0;
    const double thI = kPi / 2.0 + off - ts, thC = kPi / 2.0 + off + ts;
    const cd g = rigidSphereH (w, a, r, thC) / rigidSphereH (w, a, r, thI);
    return kRigidSpherePhaseSign > 0 ? g : std::conj (g);
}

// ---------------------------------------------------------------------------
// Measured HRTFs (horizontal plane). Binary blob "XTCH" v1/v2, little endian:
//   char[4] "XTCH", u32 version(1 or 2), u32 fs, u32 taps, u32 nSubjects, then per subject:
//   u32 nameLen, char name[nameLen], f32 priority, u32 nAz,
//   nAz * { f32 azDeg (+ = source on the LEFT), f32 left[taps], f32 right[taps] }
// G(f, az) is precomputed per subject on a fixed grid as log-magnitude and unwrapped
// phase so it can be interpolated in frequency and azimuth without comb artefacts.
// Version 2 (own-ear files from 2026-12-17 on, Measure.h): the right-speaker IRs share the left
// speaker's time base and level, so per-ear ratios across the two speakers mean something.
// Version 1: each speaker normalised on its own (only within-speaker ratios are valid).
// ---------------------------------------------------------------------------
struct MeasuredSubject
{
    std::string name;
    double priority = 0.5;
    double radiusM = 0.09;                           // ITD-equivalent sphere radius (estimated on load)
    bool dummyHead = false;
    std::vector<double> azDeg;                       // 0..90, ascending (speaker half-angles)
    std::vector<std::vector<float>> logMag, phase;   // [az][bin]
    int position = 0;                                // own-ear files: n of "MyEars-<n>" (0 otherwise)
    // Own-ear files with both speakers on one time base (XTCH v2), one speaker angle: each ear's own
    // ratio, right speaker / left speaker (x at the left ear, y at the right ear). Same microphone on
    // both sides of each ratio, so a microphone mismatch cancels; the two speakers' (and the room's)
    // differences stay in. Smoothed like logMag/phase. Empty otherwise. See kPerEarLambda.
    std::vector<float> xLogMag, xPhase, yLogMag, yPhase;   // [bin]
};

// The raw responses at one front position of an own-ear measurement (XTCH v2: one time base and level):
// left speaker at the left ear, left at the right, right at the left, right at the right.
struct FrontResponses { std::array<std::vector<float>, 4> h; };

// Precomputed delay-normalized off-center pose inverse spectrum stored in the optional "XTPM" v1 trailer
// (built from 7-zone tracking ear measurements: Yaw-L, Yaw-R, Lean-Fwd, Shift-L, Shift-R).
struct CachedPoseSpectrum
{
    uint32_t kind   = 0;      // 1 = YawLeft, 2 = YawRight, 3 = LeanFwd, 4 = ShiftLeft, 5 = ShiftRight
    float    xCm    = 0.0f;   // acoustically measured lateral offset (+right, -left)
    float    zCm    = 0.0f;   // acoustically measured forward offset (+forward)
    float    yawDeg = 0.0f;   // acoustically measured head rotation (+right, -left)
    double   binHz  = 0.0;
    std::vector<cd> hL, hR, heL, heR;
};

// Own-ear files can carry the front positions of earlier sittings with the same speaker set-up, as
// subjects "Earlier<k>-<n>" (k = 1 the newest of them, n the position; written by meas::mergeSittings).
// Only the pooled fit (Params::finePerEar) uses them; they are never heads of their own.
constexpr const char* kEarlierPrefix = "Earlier";

struct MeasuredSet
{
    std::vector<FrontResponses> front;       // own-ear v2 files: 6 ms front positions of every sitting in the file
    std::vector<FrontResponses> longFront;   // XTCL trailer: 150 ms front positions, same sitting order as front
    double cachedFineBinHz = 0.0;            // XTCF v2 trailer: precomputed 4-filter CVF-XTC spectra at gridFs
    std::vector<cd> cachedFineHL, cachedFineHR, cachedFineHeL, cachedFineHeR;
    std::vector<CachedPoseSpectrum> cachedPoses; // XTPM v2 trailer: precomputed off-center 4-filter pose spectra
    int sittings = 0;                        // how many sittings they come from (0: none usable)
    double gridFs = 48000.0;
    int gridN = 4096;
    bool ownEars = false;   // an in-ear measurement (loaded with geometricSides): see kOwnEarsPhaseTaperHz
    bool perEar = false;    // every subject has xLogMag.. (an own-ear XTCH v2 file)
    std::vector<MeasuredSubject> subjects;

    bool empty() const { return subjects.empty(); }

    // one of the per-ear ratios of a subject at fHz (log-magnitude and unwrapped phase interpolated)
    cd ratio (const std::vector<float>& lm, const std::vector<float>& ph, double fHz) const
    {
        const double binF = std::clamp (fHz / gridFs * gridN, 0.0, gridN / 2.0 - 1.001);
        const int b0 = (int) binF; const double fb = binF - b0;
        return std::polar (std::exp ((1.0 - fb) * lm[(size_t) b0] + fb * lm[(size_t) b0 + 1]),
                           (1.0 - fb) * ph[(size_t) b0] + fb * ph[(size_t) b0 + 1]);
    }

    // freqScale > 1 emulates a larger head (Middlebrooks 1999): G_big(f) = G_subject(f * scale)
    cd G (const MeasuredSubject& s, double fHz, double halfAngleDeg, double freqScale = 1.0) const
    {
        fHz *= freqScale;
        const double binF = std::clamp (fHz / gridFs * gridN, 0.0, gridN / 2.0 - 1.001);
        const int b0 = (int) binF; const double fb = binF - b0;
        const auto& az = s.azDeg;
        const double a = std::clamp (halfAngleDeg, az.front(), az.back());
        size_t i1 = 1;
        while (i1 < az.size() - 1 && az[i1] < a) ++i1;
        const size_t i0 = az.size() > 1 ? i1 - 1 : 0;
        if (az.size() == 1) i1 = 0;
        const double fa = (i1 == i0) ? 0.0 : (a - az[i0]) / (az[i1] - az[i0]);
        auto at = [&] (const std::vector<std::vector<float>>& t, size_t ai)
        { return (1.0 - fb) * t[ai][(size_t) b0] + fb * t[ai][(size_t) b0 + 1]; };
        const double lm = (1.0 - fa) * at (s.logMag, i0) + fa * at (s.logMag, i1);
        const double ph = (1.0 - fa) * at (s.phase, i0) + fa * at (s.phase, i1);
        return std::polar (std::exp (lm), ph);
    }
};

inline float ownEarPositionWeight (int n);
inline double ownEarPerEarWeight (int position);
constexpr uint32_t kFineCacheTag = 0x43564631u;   // "CVF1" (4-Filter Covariance Vector-Field Bayesian XTC)

// geometricSides: combine the left-source and right-source interaural ratios by their geometric
// mean instead of the arithmetic mean. For in-ear measurements this cancels a sensitivity / phase
// mismatch between the two microphones exactly (it multiplies one side's ratio and divides the other's).
// It also marks an own-ear file: positions named "MyEars-<n>" get ownEarPositionWeight (n).
// smoothOctaves: width of the smoothing of the measured responses and ratios (1/6 octave; the "BACCH
// style" own-ear choice reads the same file a second time with kExactSpotOctaves).
inline bool loadMeasuredSet (const void* data, size_t size, MeasuredSet& out, bool geometricSides = false,
                             double smoothOctaves = 1.0 / 6.0)
{
    const auto* p = static_cast<const uint8_t*> (data);
    const uint8_t* end = p + size;
    auto rd = [&] (void* dst, size_t n) { if (p + n > end) return false; std::memcpy (dst, p, n); p += n; return true; };
    char magic[4]; uint32_t version, fs, taps, nSub;
    if (! rd (magic, 4) || std::memcmp (magic, "XTCH", 4) != 0) return false;
    if (! rd (&version, 4) || (version != 1 && version != 2) || ! rd (&fs, 4) || ! rd (&taps, 4) || ! rd (&nSub, 4)) return false;

    out = MeasuredSet();
    out.ownEars = geometricSides;
    out.gridFs = fs;
    out.gridN = 1;
    while (out.gridN < (int) std::max<uint32_t> (taps * 4, 2048)) out.gridN *= 2;
    const int N = out.gridN, H = N / 2 + 1;

    int lastSitting = -1;
    for (uint32_t s = 0; s < nSub; ++s)
    {
        uint32_t nameLen, nAz; float prio;
        if (! rd (&nameLen, 4) || nameLen > 256) return false;
        std::string name (nameLen, ' ');
        if (! rd (name.data(), nameLen) || ! rd (&prio, 4) || ! rd (&nAz, 4)) return false;
        // own-ear files name their positions "MyEars-<n>" and store priority 1: weight them by posture
        if (geometricSides && prio == 1.0f && name.rfind ("MyEars-", 0) == 0)
            prio = ownEarPositionWeight (std::atoi (name.c_str() + 7));

        struct Raw { double az; std::vector<float> l, r; };
        std::vector<Raw> raw (nAz);
        for (auto& r : raw)
        {
            float az; r.l.resize (taps); r.r.resize (taps);
            if (! rd (&az, 4) || ! rd (r.l.data(), taps * 4) || ! rd (r.r.data(), taps * 4)) return false;
            r.az = az;
        }
        if (geometricSides)
        {
            // raw front responses of this sitting and of the earlier ones (see kEarlierPrefix)
            const bool earlier = name.rfind (kEarlierPrefix, 0) == 0;
            const size_t dash = name.rfind ('-');
            const int position = dash == std::string::npos || (! earlier && name.rfind ("MyEars-", 0) != 0) ? 0 : std::atoi (name.c_str() + dash + 1);
            if (version == 2 && nAz == 2 && raw[0].az * raw[1].az < 0.0 && ownEarPerEarWeight (position) > 0.0)
            {
                const Raw& l = raw[raw[0].az > 0.0 ? 0 : 1];
                const Raw& r = raw[raw[0].az > 0.0 ? 1 : 0];
                out.front.push_back ({ { l.l, l.r, r.l, r.r } });
                const int sitting = earlier ? std::atoi (name.c_str() + std::strlen (kEarlierPrefix)) : 0;
                if (sitting != lastSitting) ++out.sittings;
                lastSitting = sitting;
            }
            if (earlier) continue;
        }
        auto spectrum = [&] (const std::vector<float>& h)
        {
            std::vector<cd> x ((size_t) N, 0.0);
            for (size_t i = 0; i < h.size(); ++i) x[i] = h[i];
            fft (x, false);
            return x;
        };
        auto findAz = [&] (double az) -> const Raw*
        {
            for (auto& r : raw) if (std::abs (r.az - az) < 0.25) return &r;
            return nullptr;
        };

        MeasuredSubject subj; subj.name = name; subj.priority = prio;
        if (geometricSides && name.rfind ("MyEars-", 0) == 0) subj.position = std::atoi (name.c_str() + 7);
        std::vector<double> halves;
        for (auto& r : raw) if (r.az >= -0.01 && r.az <= 90.01) halves.push_back (std::round (r.az * 4.0) / 4.0);
        std::sort (halves.begin(), halves.end());
        halves.erase (std::unique (halves.begin(), halves.end()), halves.end());

        for (double a : halves)
        {
            std::vector<cd> gAcc ((size_t) H, 0.0), gSide[2]; int nAcc = 0;
            // source on the left (+a): ipsi = left ear, contra = right ear; mirror for the right side (-a)
            for (int side = 0; side < 2; ++side)
            {
                const Raw* r = findAz (side == 0 ? a : -a);
                if (r == nullptr) continue;
                const auto L = spectrum (r->l), R = spectrum (r->r);
                const auto& ip = side == 0 ? L : R;
                const auto& co = side == 0 ? R : L;
                double meanPow = 0; for (int k = 0; k < H; ++k) meanPow += std::norm (ip[(size_t) k]); meanPow /= H;
                gSide[side].resize ((size_t) H);
                for (int k = 0; k < H; ++k)
                {
                    gSide[side][(size_t) k] = co[(size_t) k] * std::conj (ip[(size_t) k]) / (std::norm (ip[(size_t) k]) + 1e-3 * meanPow);
                    gAcc[(size_t) k] += gSide[side][(size_t) k];
                }
                ++nAcc;
            }
            if (nAcc == 0) continue;
            if (geometricSides && nAcc == 2)
                for (int k = 0; k < H; ++k)
                {
                    // sqrt (g1 g2), the root on the same side as g1 + g2
                    const cd g1 = gSide[0][(size_t) k], g2 = gSide[1][(size_t) k];
                    cd r = std::sqrt (g1 * g2);
                    if (std::abs (r - 0.5 * (g1 + g2)) > std::abs (-r - 0.5 * (g1 + g2))) r = -r;
                    gAcc[(size_t) k] = 2.0 * r;   // divided by nAcc below
                }
            std::vector<float> lm ((size_t) H), ph ((size_t) H);
            double prev = 0.0, unwrap = 0.0;
            for (int k = 0; k < H; ++k)
            {
                const cd g = gAcc[(size_t) k] / double (nAcc);
                lm[(size_t) k] = (float) std::log (std::max (std::abs (g), 1e-6));
                const double argG = std::arg (g);
                if (k > 0)
                {
                    double d = argG - prev;
                    while (d > kPi) d -= 2 * kPi;
                    while (d < -kPi) d += 2 * kPi;
                    unwrap += d;
                }
                else unwrap = argG;
                prev = argG;
                ph[(size_t) k] = (float) unwrap;
            }
            // 1/6-octave smoothing (smoothOctaves; log-magnitude and unwrapped phase): removes individual
            // pinna/torso fine structure that no single filter could match anyway.
            auto smooth = [&] (const std::vector<float>& v)
            {
                std::vector<double> cum ((size_t) H + 1, 0.0);
                for (int k = 0; k < H; ++k) cum[(size_t) k + 1] = cum[(size_t) k] + v[(size_t) k];
                std::vector<float> o ((size_t) H);
                const double r = std::pow (2.0, 0.5 * smoothOctaves);
                for (int k = 0; k < H; ++k)
                {
                    const int lo = std::max (0, (int) std::floor (k / r)), hi = std::min (H - 1, (int) std::ceil (k * r));
                    o[(size_t) k] = (float) ((cum[(size_t) hi + 1] - cum[(size_t) lo]) / double (hi - lo + 1));
                }
                return o;
            };
            lm = smooth (lm);
            if (! geometricSides) ph = smooth (ph);
            else
            {
                // Own-ear measurements are taken in a room: reflections put notches in the ipsilateral
                // response, the per-bin phase of contra/ipsi jumps there and unwrapping picks +-2 pi
                // at random. The mean of that unwrapped phase bent the smoothed ratio (2026-12-17: the
                // own-ear filter lost to the generic model at 1-1.6 kHz on the very ears it was made
                // from). Here the phase is the circular mean (direction of the summed unit phasors),
                // unwrapped afterwards, when it is smooth. Lab HRTF sets keep the old path unchanged.
                std::vector<cd> cu ((size_t) H + 1, 0.0);
                for (int k = 0; k < H; ++k)
                    cu[(size_t) k + 1] = cu[(size_t) k] + std::polar (1.0, (double) ph[(size_t) k]);
                const double r = std::pow (2.0, 0.5 * smoothOctaves);
                double prevA = 0.0, acc = 0.0;
                for (int k = 0; k < H; ++k)
                {
                    const int lo = std::max (0, (int) std::floor (k / r)), hi = std::min (H - 1, (int) std::ceil (k * r));
                    const double ang = std::arg (cu[(size_t) hi + 1] - cu[(size_t) lo]);
                    if (k == 0) acc = ang;
                    else { double d = ang - prevA; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi; acc += d; }
                    prevA = ang; ph[(size_t) k] = (float) acc;
                }
            }
            subj.azDeg.push_back (a); subj.logMag.push_back (std::move (lm)); subj.phase.push_back (std::move (ph));

            // per-ear ratios (own-ear v2 files, one speaker angle): smoothed like the geometric G above
            if (version == 2 && geometricSides && nAcc == 2 && halves.size() == 1)
            {
                const auto Ll = spectrum (findAz (a)->l), Lr = spectrum (findAz (a)->r);     // left speaker
                const auto Rl = spectrum (findAz (-a)->l), Rr = spectrum (findAz (-a)->r);   // right speaker
                auto ratioOf = [&] (const std::vector<cd>& num, const std::vector<cd>& den, std::vector<float>& lmO, std::vector<float>& phO)
                {
                    double meanPow = 0; for (int k = 0; k < H; ++k) meanPow += std::norm (den[(size_t) k]); meanPow /= H;
                    std::vector<float> l ((size_t) H);
                    std::vector<cd> cu ((size_t) H + 1, 0.0);
                    for (int k = 0; k < H; ++k)
                    {
                        const cd g = num[(size_t) k] * std::conj (den[(size_t) k]) / (std::norm (den[(size_t) k]) + 1e-3 * meanPow);
                        l[(size_t) k] = (float) std::log (std::max (std::abs (g), 1e-6));
                        cu[(size_t) k + 1] = cu[(size_t) k] + (std::abs (g) > 1e-12 ? g / std::abs (g) : cd (1.0));
                    }
                    lmO = smooth (l);
                    phO.assign ((size_t) H, 0.0f);
                    const double r = std::pow (2.0, 0.5 * smoothOctaves);
                    double prevA = 0.0, acc = 0.0;
                    for (int k = 0; k < H; ++k)
                    {
                        const int lo = std::max (0, (int) std::floor (k / r)), hi = std::min (H - 1, (int) std::ceil (k * r));
                        const double ang = std::arg (cu[(size_t) hi + 1] - cu[(size_t) lo]);
                        if (k == 0) acc = ang;
                        else { double d = ang - prevA; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi; acc += d; }
                        prevA = ang; phO[(size_t) k] = (float) acc;
                    }
                };
                ratioOf (Rl, Ll, subj.xLogMag, subj.xPhase);
                ratioOf (Lr, Rr, subj.yLogMag, subj.yPhase);
            }
        }
        if (subj.azDeg.empty()) continue;

        // Head size from the low-frequency interaural delay at 30°, relative to the sphere
        // model measured the same way (phase slope 200-800 Hz).
        auto sphereDelay = [] (double a)
        {
            double ph = 0, prev = std::arg (sphereGBrownDuda (2 * kPi * 200.0, 30.0, 1.5, a, 10.0)), start = prev;
            for (double f = 210.0; f <= 800.0; f += 10.0)
            {
                const double cur = std::arg (sphereGBrownDuda (2 * kPi * f, 30.0, 1.5, a, 10.0));
                double d = cur - prev; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi;
                ph += d; prev = cur;
            }
            (void) start;
            return -ph / (2 * kPi * 600.0);
        };
        const MeasuredSet& self = out;
        const double phLo = std::arg (self.G (subj, 200.0, 30.0)), phHi = phLo + [&]
        {
            double acc = 0, prev = phLo;
            for (double f = 210.0; f <= 800.0; f += 10.0)
            {
                const double cur = std::arg (self.G (subj, f, 30.0));
                double d = cur - prev; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi;
                acc += d; prev = cur;
            }
            return acc;
        }();
        const double measDelay = -(phHi - phLo) / (2 * kPi * 600.0);
        const double ref = sphereDelay (0.09);
        subj.radiusM = std::clamp (0.09 * measDelay / ref, 0.07, 0.12);
        subj.dummyHead = name.find (" D") != std::string::npos && name.size() >= 2 && name[name.size() - 2] == 'D';
        out.subjects.push_back (std::move (subj));
    }
    out.perEar = ! out.subjects.empty();
    for (const auto& s : out.subjects) out.perEar = out.perEar && ! s.xLogMag.empty();

    // Optional trailers behind XTCH (choices 0-2 read only XTCH above and stay bit-identical):
    //   "XTCL" v1: u32 longTaps, u32 nFront, nFront * 4 * f32[longTaps] (150 ms front responses)
    //   "XTCF" v1: u32 algoTag, f64 binHz, u32 nBins, 2 * nBins * { f32 re, f32 im } (precomputed choice-3 fit)
    if (geometricSides && version == 2 && ! out.front.empty() && end - p >= 16 && std::memcmp (p, "XTCL", 4) == 0)
    {
        p += 4;
        uint32_t lver = 0, ltaps = 0, nFront = 0;
        if (rd (&lver, 4) && rd (&ltaps, 4) && rd (&nFront, 4)
            && lver == 1 && ltaps > 0 && ltaps <= 65536 && nFront == (uint32_t) out.front.size()
            && (size_t) (end - p) >= (size_t) nFront * 4 * (size_t) ltaps * 4)
        {
            out.longFront.resize (nFront);
            for (uint32_t i = 0; i < nFront; ++i)
                for (size_t q = 0; q < 4; ++q)
                {
                    out.longFront[i].h[q].resize (ltaps);
                    rd (out.longFront[i].h[q].data(), (size_t) ltaps * 4);
                }
        }
        else p = end;
    }
    if (geometricSides && version == 2 && end - p >= 24 && std::memcmp (p, "XTCF", 4) == 0)
    {
        p += 4;
        uint32_t fver = 0, tag = 0, nBins = 0; double binHz = 0.0;
        if (rd (&fver, 4) && rd (&tag, 4) && rd (&binHz, 8) && rd (&nBins, 4)
            && binHz > 0.0 && nBins > 0 && nBins <= 65536)
        {
            if (fver == 2 && tag == kFineCacheTag && (size_t) (end - p) >= (size_t) nBins * 32)
            {
                out.cachedFineBinHz = binHz;
                out.cachedFineHL.resize (nBins);
                out.cachedFineHR.resize (nBins);
                out.cachedFineHeL.resize (nBins);
                out.cachedFineHeR.resize (nBins);
                for (auto* dst : { &out.cachedFineHL, &out.cachedFineHR, &out.cachedFineHeL, &out.cachedFineHeR })
                    for (uint32_t k = 0; k < nBins; ++k)
                    {
                        float re = 0.0f, im = 0.0f;
                        rd (&re, 4); rd (&im, 4);
                        (*dst)[k] = cd (re, im);
                    }
            }
            else if (fver == 1 && (size_t) (end - p) >= (size_t) nBins * 16)
            {
                p += (size_t) nBins * 16;   // skip legacy 2-filter LF03 cache so CVF1 computes fresh 4-filter fit
            }
            else if (fver == 2 && (size_t) (end - p) >= (size_t) nBins * 32)
            {
                p += (size_t) nBins * 32;
            }
        }
    }
    if (geometricSides && version == 2 && end - p >= 16 && std::memcmp (p, "XTPM", 4) == 0)
    {
        p += 4;
        uint32_t pver = 0, ptag = 0, nPoses = 0;
        if (rd (&pver, 4) && rd (&ptag, 4) && rd (&nPoses, 4)
            && pver == 2 && ptag == kFineCacheTag && nPoses > 0 && nPoses <= 8)
        {
            for (uint32_t m = 0; m < nPoses; ++m)
            {
                CachedPoseSpectrum cp;
                uint32_t pBins = 0;
                if (! rd (&cp.kind, 4) || ! rd (&cp.xCm, 4) || ! rd (&cp.zCm, 4) || ! rd (&cp.yawDeg, 4)
                    || ! rd (&cp.binHz, 8) || ! rd (&pBins, 4)
                    || cp.binHz <= 0.0 || pBins == 0 || pBins > 65536
                    || (size_t) (end - p) < (size_t) pBins * 32)
                    break;
                cp.hL.resize (pBins);
                cp.hR.resize (pBins);
                cp.heL.resize (pBins);
                cp.heR.resize (pBins);
                for (auto* dst : { &cp.hL, &cp.hR, &cp.heL, &cp.heR })
                    for (uint32_t k = 0; k < pBins; ++k)
                    {
                        float re = 0.0f, im = 0.0f;
                        rd (&re, 4); rd (&im, 4);
                        (*dst)[k] = cd (re, im);
                    }
                out.cachedPoses.push_back (std::move (cp));
            }
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
struct Params
{
    double sampleRate   = 48000.0;
    double halfAngleDeg = 30.0;
    double distanceM    = 1.5;
    // 0 = robust blend (measured heads at their own size + scaled to East-Asian head sizes;
    //     sphere models only if no measured data), 1..8 = one sphere model,
    //     9 = measured heads at their original size only
    int    headModel    = 0;
    // Flat loudspeaker envelope ceiling (cf. Choueiri 2008/2018 J. Audio Eng. Soc.): the loudspeaker
    // "envelope" max(|H_s|,|H_d|) = max(1,|H_d|) is kept nearly flat. Peaks in it are what colour XTC
    // (room sound, off-sweet-spot, dynamic range). The ceiling only bites below ~400 Hz in the side
    // channel. 3 dB (user choice: no bass boost on wide content; 6 dB was tried and reverted).
    double maxBoostDb   = 3.0;
    // Floor for the difference-channel gain -> two-sided ±3 dB loudspeaker envelope. Without it the
    // minimax dug a -12 dB side-channel dip near 1.6-1.9 kHz (audible on wide stereo content);
    // with it the dip is -3 dB at a cost of only ~0.5 dB median cancellation (57-head analysis).
    double minGainDb    = -3.0;
    // Wider side envelope in the bass only (0 = off): +-bassEnvelopeDb from kBassEnvelopeHz[1] to
    // kBassEnvelopeHz[2], log-linear back to the envelope above at kBassEnvelopeHz[0] and [3]. It scales
    // the envelope (maxBoostDb and minGainDb together), so it needs maxBoostDb > 0.
    double bassEnvelopeDb = 0.0;
    double amount       = 1.0;    // always 1 in the plugin (0 used by tests)
    // Modelling delay at 48 kHz (scaled with the sample rate). 8 ms since 2026-12-17 (4 ms before): the
    // side filter's bass is a clamped integrator (phase near -80 degrees at 80-250 Hz), which needs time
    // BEFORE the main peak; with 4 ms the FIR reached only about 2 dB below the envelope there. Scored on
    // the user's three measurements (implemented per-ear FIRs, 9 honest cases, front positions, +-6 dB):
    // 125-400 Hz -8.8 -> -10.0 dB, 1-1.6 kHz -12.6 -> -13.4, no band worse; +-3 dB: -6.4 -> -7.1 and
    // -10.7 -> -11.2. 6 ms gave about half of it; 1536 instead of 1024 taps nothing. Costs 4 ms latency.
    int    delay48k     = 384;
    // Above this band XTC fades out to exact bypass: individual HRTFs differ too much for any
    // single filter to cancel there, and processing it would only colour side content.
    // Chosen from the 19-head SADIE II analysis: above ~5 kHz natural head shadow already gives
    // ~-13..-15 dB and XTC made the worst heads WORSE than plain stereo.
    double fadeStartHz  = 3500.0, fadeEndHz = 6000.0;
    // Optional multi-angle robustness control points: blend plants also fitted at the speaker
    // angle ±spread/2, ±spread. OFF by default: in the 57-head simulation (set 27.4°, true angle off by
    // 0/±3/±6/±9°) spread 4/6/10° was never better than 0 at any error and cost 1.5-4 dB when aligned,
    // because the multi-head minimax is already the limiting robustness constraint.
    double angleSpreadDeg = 0.0;
    // headModel 10 (custom size): measured heads frequency-scaled to this ITD radius (±3 %)
    double userRadiusM = 0.101;
    double userSizeSpread = 0.03;   // extra plants at userRadiusM * (1 ± spread); 0 = none
    // Lawson iterations of the multi-head fit: 30 = minimax (best worst case, default); 0 = weighted
    // least squares (best average, weights = subject priorities). The "my ears" mode uses 0: see
    // kOwnEarsFitIterations.
    int fitIterations = 30;
    // Own-ear sets with per-ear data (MeasuredSet::perEar): one side filter per speaker (see kPerEarLambda).
    // false: the symmetric filter of earlier versions (tests compare the two).
    bool perEar = true;
    // Coupled 2x2 direct/early-reflection multi-sitting solver (2048*scale taps) without the 85 ms room tail;
    // used by modes 0..2 when front responses are available.
    bool direct2x2 = false;
    // "Fine" (CVF-XTC 4-filter 2x2 Phase-Free Bayesian + 85 ms 3-band Precedence room-reflection solver, 4096*scale taps).
    bool finePerEar = false;
    // Synthesize kPoseCenterTracked (kind = 6, 6.0-9.0 kHz extended pinna band unlocked only when 120 Hz head tracking is locked).
    bool enableTrackedHiBand = false;
    // "BACCH style" (head choice 5, 2026-12-18): see kExactSpotLambda. Only for own-ear per-ear sets read
    // with kExactSpotOctaves; ignored otherwise.
    bool exactSpot = false;
    const MeasuredSet* measured = nullptr;
};

constexpr int kMeasuredOriginalIndex = 9;

// "My ears" (an in-ear measurement at several head positions): weighted least squares over the
// positions, not minimax. Minimax let the deliberately moved positions (head turned 5 degrees) set
// the filter. Scored on the user's two real measurements (2026-12-17; each position with a filter made
// without it, microphone difference removed), at the two front positions, 125 Hz-3.5 kHz bands:
//   minimax              -6.2 -17.5  -9.9 -7.0 -7.5 / -8.1 -14.4 -11.5  -9.4 -6.7 dB
//   weighted LS (now)    -6.4 -18.0 -10.9 -8.3 -7.1 / -9.5 -15.7 -11.9 -10.7 -8.0
//   large head model     -6.5 -11.5 -11.2 -8.0 -5.8 / -9.3 -11.6 -12.3  -8.8 -5.6
// Position weights: see ownEarPositionWeight.
constexpr int kOwnEarsFitIterations = 0;

// Weight of position n (1-based, the order the measurement panel asks for them): 1 front, 2 head
// turned left, 3 turned right, 4 leaning forward, 5 front again, 6+ small posture changes. Normal
// listening is near the front posture; the turns only keep the filter from depending on the exact spot.
inline float ownEarPositionWeight (int n)
{
    return n == 1 || n == 5 ? 2.0f : n == 2 || n == 3 ? 0.5f : 1.0f;
}

// "My ears", deep bass: below this the target phase is tapered linearly to 0 at 0 Hz (magnitude kept).
// The measurement window (2.5 ms before + 6 ms after the direct sound) resolves nothing down there,
// and a measured contra/ipsi ratio slightly above 1 (+0.4 dB at 20-40 Hz in the user's second
// measurement, 2026-12-17) turns the target phase toward -120 degrees at 20 Hz. No real filter can end
// there (it must be real at 0 Hz): the FIR collapsed onto the envelope floor, cutting side bass by
// 3 dB below 60 Hz (6.5 dB with the +-6 dB choice) where the head models give the +3 dB ceiling.
// With the taper: +2.5..+3.0 dB (+5.4..+6.0). Crosstalk at the front positions (each scored with a
// filter made without it, 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k Hz):
//   +-3 dB  -6.4 -18.0 -10.9  -8.3 -7.1 -> -6.0 -17.9 -10.7  -8.4 -7.1
//   +-6 dB  -9.0 -20.5 -16.4 -11.4 -8.0 -> -8.8 -21.0 -15.7 -11.6 -8.0
// (60 Hz was the cheapest start; 100 Hz cost 1.5 dB at 150-200 Hz). The first measurement, which never
// had the problem, moved by 0.1 dB at most. Head models are not tapered (their target ends near 0 deg).
constexpr double kOwnEarsPhaseTaperHz = 60.0;
constexpr int kLargeHeadIndex = 10;

// "My ears", per ear (BACCH-style: the real 2x2 room + head, not a symmetric head). The speakers play
//   left = centre + hL * side,  right = centre - hR * side
// (the centre is untouched as before, so mono content is never processed). hL and hR are fitted per
// frequency so that at each ear, with its own microphone on both sides of the ratio, the opposite
// channel cancels: left ear  hL - x hR = 1 + x,  right ear  y hL - hR = -(1 + y)
// (x, y: MeasuredSubject::xLogMag.., right speaker / left speaker at that ear). Least squares on the
// real crosstalk ratio (4 reweighting passes, started from the symmetric fit), with
// kPerEarLambda * |hL - hR|^2 keeping the two filters together where the data says little.
// Fitted at the listening pose only (ownEarPerEarWeight: positions 1 and 5; the turned-head positions
// 2 and 3 pulled the fit toward their own, much larger asymmetry and lost 3-4 dB at 0.4-1 kHz, the
// lean (4) cost up to 1 dB there too). Per ear only inside kPerEarBand: outside it both filters ARE the
// symmetric design (the 6 ms measurement window resolves nothing below; above, what one sitting
// measures differs from the next, and the fade to bypass starts at 3.5 kHz).
// Scored on the user's three measurements (2026-12-17, the third one 23:24), implemented FIRs, honest
// per-ear crosstalk median, mean over 9 cases (each session: filter made without the scored position,
// and filters made from the two OTHER sessions), 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k Hz:
//   front (1, 5)  +-3 dB  symmetric -6.6 -14.7 -10.3  -8.7 -6.2   per ear -6.4 -14.8 -10.7  -9.0 -6.2
//                 +-6 dB  symmetric -9.0 -16.3 -11.9  -9.9 -6.7   per ear -8.8 -17.3 -12.6 -10.0 -6.6
//   all five      +-6 dB  symmetric -7.5 -11.3  -6.6  -6.0 -4.9   per ear -7.4 -12.3  -7.0  -6.1 -4.9
// worst single case +1.0 dB. The first version (lambda 0.1, band to 2.5-3.5 kHz, positions 1/4/5, the
// MEAN of the per-ear pair used outside the band too) looked better on the first two sessions but on
// all three it lost 0.7 dB at 0.4-1 kHz (+-3, front) with single cases 2.7-3.8 dB worse.
constexpr double kPerEarLambda = 1.0;
constexpr double kPerEarBand[4] = { 100.0, 200.0, 2000.0, 3000.0 };   // 0 -> full -> full -> 0 (linear)

// Params::finePerEar, the pooled fit (2026-12-20). The robust fit above works on
// ratios smoothed over 1/6 octave, so it cannot follow the reflections in the room (the first ones arrive
// about 1.4 m after the crosstalk and are nearly as loud). Here hL and hR are the least-squares solution on
// the raw complex responses, over the front positions of EVERY sitting in the file, locally averaged over
// kFineOctaves; kFineTaps48k taps carry that detail (the latency is unchanged). At each ear
//   left:  L1 hL - R1 hR = L1 + R1      right:  -L2 hL + R2 hR = L2 + R2      (speaker L/R at ear 1/2)
// weighted by 1 / the wanted signal's energy there (over kFineNormOctaves, 4 passes), plus kFineLambda
// |hL - hR|^2; below 200 Hz the window resolves no left/right difference and the pair is held together.
// Detail taken from ONE sitting holds for minutes, not for hours; what several sittings share holds better.
// Filter from other sittings scored at a new one, the built plugin with +-6 dB and bass +-12 dB, per-ear
// crosstalk median at the front positions, 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k / 3.5-5k Hz:
//   new room (2026-12-19, three sittings 10-30 min apart)
//     XTC off            -4.0  -4.6  -4.1  -8.2 -6.4 -7.1
//     robust (choice 2) -17.8 -16.0  -7.0  -8.6 -6.3 -4.7
//     this, 1 sitting   -21.8 -23.8 -14.8 -12.9 -8.9 -8.7
//     this, 2 sittings  -22.7 -24.5 -15.5 -13.7 -9.3 -8.8
//   old room, hours apart, the sittings that look alike (meas::mergeSittings)
//     robust            -14.5 -14.8 -13.1  -9.7 -7.4 -5.9
//     this, 1-2 pooled  -15.4 -16.4 -13.6 -11.0 -6.2 -6.2
//   old room, hours apart, every pair, also after something had moved
//     robust            -14.2 -15.4 -11.7  -9.4 -6.7 -7.0
//     this, 1 sitting   -14.9 -15.9 -10.1  -8.5 -4.4 -7.1
// (The first version of choice 3, 1/6 octave and one sitting: -21.0 -18.8 -9.8 -10.3 -7.9 -7.4 in the new
// room.) A sitting from another set-up spoils it (-15.8 -10.9 -7.9 at 0.4-2.5 kHz with the old room mixed
// in), so meas::mergeSittings only keeps sittings whose responses look alike.
constexpr double kFineLambda = 0.02;
constexpr double kFineOctaves = 1.0 / 24.0;
constexpr double kFineNormOctaves = 1.0;
constexpr int    kFineTaps48k = 4096;
constexpr int    kFineBaseTaps48k = 2048;
// Above this band the short-window base fit is pulled (kFinePull) towards a coarse one over kFineCoarseOctaves.
constexpr double kFinePullHz[2] = { 2200.0, 3000.0 };
constexpr double kFinePull = 0.5;
constexpr double kFineCoarseOctaves = 1.0 / 3.0;
// 2D time-frequency Precedence + ADMM envelope-constrained fit below kLongCrossoverHz (2026-12-20): splits the
// room response into three power-complementary bands matched to measured inter-sitting coherence (long modal
// decay <380 Hz, Precedence ITD decay 380-1500 Hz, direct + early-reflection decay 1.5-2.75 kHz), enforces the
// loudspeaker magnitude envelope inside the time-domain solve via ADMM, and suppresses acausal pre-ringing.
constexpr double   kLongWindowMs = 150.0;
constexpr double   kLongDesignMs = 80.0;
constexpr double   kLongGraphMs = 100.0;
constexpr double   kLongCrossoverHz[2] = { 1950.0, 2750.0 };
constexpr double   kLongLowHz = 60.0;
constexpr double   kLongSubSplit1Hz[2] = { 280.0, 480.0 };
constexpr double   kLongSubSplit2Hz[2] = { 1250.0, 1750.0 };
constexpr double   kLongTailRidge = 0.85;
constexpr double   kLongPrePenalty = 2.5;
constexpr int      kLongAdmmIters = 10;
constexpr double   kLongAdmmRho = 0.15;
inline double ownEarPerEarWeight (int position)
{
    return position == 1 || position == 5 ? (double) ownEarPositionWeight (position) : 0.0;
}

// "My ears, BACCH style" (Params::exactSpot, head choice 5; 2026-12-18, single-sitting exact-spot
// variant). BACCH fits the filter to
// the spot where the ears were measured and bets that the listener sits there (moves are corrected by
// head tracking, which ClearXTC does not have). Here:
//   - only the front posture (positions 1 and 5): the turned / leaning positions get no weight
//   - per ear at every frequency (no kPerEarBand), kExactSpotLambda instead of kPerEarLambda
//   - fine detail kept: the measurement is smoothed over kExactSpotOctaves (magnitude and phase,
//     loadMeasuredSet) instead of 1/6 octave, and so is the design
//   - kExactSpotTaps48k taps (the fine detail needs them; the modelling delay and latency are unchanged)
//   - side envelope as Params says; one wider than +-kExactSpotHiDb is kept up to kExactSpotTaperHz[0]
//     and narrowed to +-kExactSpotHiDb from kExactSpotTaperHz[1]: with +-6 dB there the side reached
//     +6 dB at 2.5-6 kHz (music with the side 6 dB below the centre up to +2.0 dB louder there, the
//     robust design +0.3 dB) for 0.4-1.5 dB. The plugin uses +-3 dB (the user's choice after the
//     numbers below), so the taper does nothing there.
// Scored on the user's three measurements (implemented FIRs, per-ear crosstalk median at the front
// positions, 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k / 3.5-5k Hz). At +-3 dB (as in the plugin),
// robust choice 3 -> this:
//   same sitting (filter from the other front position)   -7.4 -15.4 -11.6  -9.7 -6.0  -7.8
//                                                     ->  -7.2 -17.6 -14.2 -12.3 -10.6 -11.5
//   another sitting (filters from the other sessions)     -6.9 -14.8 -11.0  -8.7 -6.4  -8.2
//                                                     ->  -6.9 -15.0 -10.6  -8.1 -3.7  -8.9
//   same sitting, head turned / leaning (2, 3, 4)          -4.8  -9.4  -3.0  -5.1 -4.7  -7.8
//                                                     ->  -4.9  -9.9  -3.2  -5.0 -3.1  -7.7
// Music (side 6 dB below the centre) changes by at most +0.8 dB (choice 3: +0.9 dB in the bass,
// at most +0.3 dB above). At +-6 dB (offered first), robust choice 4 -> this:
//   same sitting (filter from the other front position)  -10.7 -18.9 -13.9 -10.9 -6.8  -7.6
//                                                     -> -10.2 -23.2 -18.3 -14.2 -10.8 -11.5
//   another sitting (filters from the other sessions)    -9.6 -16.8 -13.2  -9.8 -6.6  -8.2
//                                                     ->  -9.3 -18.0 -12.1  -8.8 -3.7  -8.9
//   same sitting, head turned / leaning (2, 3, 4)          -6.8  -9.6  -2.7  -4.4 -4.1  -7.9
//                                                     ->  -6.7 -10.0  -2.9  -4.6 -3.1  -7.7
//   XTC off (front)                                        -2.1  -4.2  -3.8  -6.7 -3.9  -8.2
// So at either envelope: 2-4.5 dB deeper at 0.4-5 kHz while seated as measured, up to 3 dB shallower
// at 1-3.5 kHz after sitting down again (2.5-3.5 kHz then about plain stereo). Music with +-6 dB
// changed by -0.7..+2.1 dB below 1 kHz (as choice 4), up to +1.1 dB at 1-2.5 kHz and +0.8 dB above
// (choice 4: -0.1 and +0.3), hence the user's +-3 dB. Tried and left out: XTC up to 8-12 kHz (same sitting +0.9 dB at 5-10 kHz, another
// sitting or a turned head 1-2 dB WORSE than plain stereo there); a 12 ms modelling delay (+1.4 dB at
// 125-400 Hz, +4 ms latency); 4096 taps (nothing over 2048).
constexpr double kExactSpotLambda = 0.1;
constexpr double kExactSpotOctaves = 1.0 / 24.0;
constexpr int    kExactSpotTaps48k = 2048;
constexpr double kExactSpotHiDb = 3.0;
constexpr double kExactSpotTaperHz[2] = { 1600.0, 2500.0 };

// Params::bassEnvelopeDb, the plugin's own-ear choices 7 and 8 (2026-12-18).
// Widening the whole envelope only deepens the bass (another sitting, front,
// 125-400 Hz: +-3 -6.9, +-6 -9.7, +-9 -12.0, +-12 -13.5, +-15/20/30 the same) while 1-3.5 kHz gets
// shallower (+-12: 1-1.6 kHz -12.6 -> -11.7, worst case -5.2 -> -4.0 dB) and the side reaches +12 dB at
// 20-50 Hz (woofer travel, no audible crosstalk there). So: +-6 dB, +-12 dB at 100-300 Hz only.
// Scored on the user's four measurements (implemented FIRs, one sitting per filter, per-ear crosstalk
// median at the front positions, 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k / 3.5-5k Hz):
//   robust +-6 dB, another sitting   -9.7 -15.9 -12.6  -9.5  -6.7  -7.1
//                  + bass +-12 dB   -13.1 -15.9 -12.7  -9.5  -6.7  -7.1
//   robust +-6 dB, same sitting     -10.7 -18.2 -14.0 -10.8  -7.1  -7.2
//                  + bass +-12 dB   -16.8 -18.5 -14.0 -10.8  -7.0  -7.2
//   BACCH +-6 dB, another sitting    -9.4 -16.6 -11.9  -8.9  -4.4  -7.7
//                  + bass +-12 dB   -13.8 -17.1 -11.9  -9.1  -4.4  -7.7
//   BACCH +-6 dB, same sitting      -10.4 -23.5 -20.2 -14.4 -11.6 -11.9
//                  + bass +-12 dB   -19.9 -26.7 -20.4 -15.7 -13.3 -12.9
// The price: side content up to +12 dB at 100-300 Hz (music with the side 6 dB below the centre up to
// +5.6 dB louder below 500 Hz, +2.1 dB with +-6), one channel alone up to +7.3 dB (+3.3) for the
// limiter, more side ringing (energy outside +-2 ms -15.3 vs -17.6 dB). The centre is untouched.
constexpr double kBassEnvelopeHz[4] = { 50.0, 100.0, 300.0, 600.0 };

struct Result
{
    struct OffCenterPoseFir
    {
        uint32_t kind   = 0;      // 1 = YawLeft, 2 = YawRight, 3 = LeanFwd, 4 = ShiftLeft, 5 = ShiftRight, 6 = CenterTracked
        float    xCm    = 0.0f;
        float    zCm    = 0.0f;
        float    yawDeg = 0.0f;
        std::vector<float> hd, hdR, he, heR;
    };

    // hd, hdR: odd-mode side filters @ D_odd = latency; he, heR: even-mode lateral-mid filters @ D_even = latency - evenLatency
    std::vector<float> hs, hd, hdR, he, heR;
    std::vector<OffCenterPoseFir> poseBank;   // delay-normalized off-center & tracked pose FIRs for real-time head tracking
    std::vector<float> spkDR;   // |hR| in dB for the display, empty when symmetric
    int latency = 0;
    int evenLatency = 0;        // absorbed linear-phase VectorFieldDecomposer delay (32*scale; 0 when 2-filter mode)
    int numPlants = 0;
    std::vector<float> freqs, spkD, sideMatch, separation, sepWorst, stereoRef;
};

struct Plant
{
    bool measured = false;
    double radius = 0.09, earOffset = 10.0;   // sphere
    const MeasuredSubject* subj = nullptr;    // measured
    double freqScale = 1.0;                   // measured, size-scaled (Middlebrooks)
    double angleOffset = 0.0;                 // deg, robustness control point
    double priority = 1.0;
    std::string label;
};

// Replicates every plant at speaker-angle offsets (nominal plant first, so plants[0] stays the reference).
inline void addAngleControlPoints (std::vector<Plant>& plants, double spread)
{
    if (spread <= 0.0) return;
    const size_t n = plants.size();
    const double offs[] = { -spread, -0.5 * spread, 0.5 * spread, spread };
    const double prio[] = { 0.7, 0.9, 0.9, 0.7 };
    for (int i = 0; i < 4; ++i)
        for (size_t k = 0; k < n; ++k)
        {
            Plant q = plants[k];
            q.angleOffset = offs[i];
            q.priority *= prio[i];
            q.label += " @" + std::to_string ((int) std::lround (offs[i])) + "deg";
            plants.push_back (q);
        }
}

inline std::vector<Plant> buildPlants (const Params& p)
{
    std::vector<Plant> plants;
    const auto& heads = headModels();
    const bool useMeasured = p.measured != nullptr && ! p.measured->empty();
    auto addSphere = [&] (const HeadModel& h, double off, double prio)
    {
        Plant pl; pl.radius = algaziRadiusM (h); pl.earOffset = off; pl.priority = prio;
        pl.label = std::string (h.name) + " sphere";
        plants.push_back (pl);
    };
    auto addMeasured = [&] (const MeasuredSubject& s, double targetRadius, double prio, const char* tag)
    {
        // dummy heads (KEMAR/KU100) are less representative of real listeners than human subjects
        Plant pl; pl.measured = true; pl.subj = &s; pl.priority = prio * s.priority * (s.dummyHead ? 0.6 : 1.0);
        // BACCH style: fitted to the front posture alone (kExactSpotLambda)
        if (p.exactSpot && p.measured != nullptr && p.measured->ownEars && s.position != 1 && s.position != 5)
            pl.priority = 0.0;
        pl.freqScale = targetRadius > 0 ? std::clamp (targetRadius / s.radiusM, 0.8, 1.3) : 1.0;
        pl.label = s.name + tag;
        plants.push_back (pl);
    };

    if (p.headModel >= 1 && p.headModel <= (int) heads.size())
    {
        addSphere (heads[(size_t) p.headModel - 1], 10.0, 1.0);
        return plants;
    }
    if (! useMeasured)
    {
        for (const auto& h : heads)
            for (double off : { 6.0, 10.0, 14.0 })
                addSphere (h, off, h.priority);
        addAngleControlPoints (plants, p.angleSpreadDeg);
        return plants;
    }
    const double rLarge = algaziRadiusM (heads[0]), rKorean = algaziRadiusM (heads[1]);
    if (p.headModel == kLargeHeadIndex)
    {
        // one listener of known head size: every measured ear shape at that size, ±3 % for the
        // uncertainty of circumference -> ITD radius (first plant = display reference).
        // Study (tools/head_size_study, 27.4 deg, listener 10.1 cm): worst head -8.7 dB with the
        // default blend vs -10.8 dB with this, median about the same.
        for (int pass = 0; pass < 2; ++pass)
            for (const auto& s : p.measured->subjects)
                if (s.dummyHead == (pass == 1)) addMeasured (s, p.userRadiusM, 1.0, " -> your head size");
        if (p.userSizeSpread > 0.0)
        {
            for (const auto& s : p.measured->subjects) addMeasured (s, p.userRadiusM * (1.0 - p.userSizeSpread), 0.9, " -> your head size -");
            for (const auto& s : p.measured->subjects) addMeasured (s, p.userRadiusM * (1.0 + p.userSizeSpread), 0.9, " -> your head size +");
        }
        addAngleControlPoints (plants, p.angleSpreadDeg);
        return plants;
    }
    if (p.headModel == 0)
    {
        // humans scaled to the large East-Asian head first (first plant = display reference)
        for (int pass = 0; pass < 2; ++pass)
            for (const auto& s : p.measured->subjects)
                if (s.dummyHead == (pass == 1)) addMeasured (s, rLarge, 1.0, " -> large East-Asian size");
        for (const auto& s : p.measured->subjects) addMeasured (s, rKorean, 0.9, " -> Korean mean size");
    }
    for (const auto& s : p.measured->subjects) addMeasured (s, 0.0, p.headModel == 0 ? 0.7 : 1.0, " (original)");
    addAngleControlPoints (plants, p.angleSpreadDeg);
    return plants;
}

inline cd plantG (const Plant& pl, const Params& p, double w)
{
    const double ang = std::clamp (p.halfAngleDeg + pl.angleOffset, 1.0, 89.0);
    if (pl.measured)
        return p.measured->G (*pl.subj, w / (2.0 * kPi), ang, pl.freqScale);
    return sphereG (w, ang, p.distanceM, pl.radius, pl.earOffset);   // distance only matters for sphere models
}
// Smooth (soft-knee) magnitude ceiling: ~transparent well below the ceiling, never above it.
// A smooth limit keeps H_d smooth in frequency -> compact impulse response -> low latency.
// Compressor-style knee (infinite ratio, 3 dB wide) in the dB domain: exactly unchanged up to
// 1.5 dB below the ceiling, C1-smooth transition, never above the ceiling. Phase untouched.
inline cd softCap (cd h, double ceiling, double floor = 0.0)
{
    const double m = std::abs (h);
    if (m < 1e-12) return floor > 0.0 ? cd (floor) : h;
    constexpr double W = 3.0;
    const double in = 20.0 * std::log10 (m), T = 20.0 * std::log10 (ceiling);
    double out = in;
    if (in >= T + W / 2)      out = T;
    else if (in > T - W / 2)  out = in - (in - T + W / 2) * (in - T + W / 2) / (2.0 * W);
    if (floor > 0.0)          // mirrored knee: never below the floor (limits side-channel dips)
    {
        const double F = 20.0 * std::log10 (floor);
        if (out <= F - W / 2)      out = F;
        else if (out < F + W / 2)  out = out + (F + W / 2 - out) * (F + W / 2 - out) / (2.0 * W);
    }
    return out == in ? h : h * std::pow (10.0, (out - in) / 20.0);
}

// Weighted minimax fit of H_d over all plants at one frequency (Lawson's algorithm):
//   minimise  max_k  prio_k * |(1-G_k) H - (1+G_k)| / |1+G_k|
inline cd fitDifference (const std::vector<cd>& G, const std::vector<Plant>& plants, double ceiling, double floor = 0.0, int iterations = 30)
{
    const size_t K = G.size();
    if (K == 1)
    {
        const cd xs = 1.0 + G[0], xd = 1.0 - G[0];
        const double m = std::abs (xd);
        return softCap (m < 1e-12 ? cd (1e6) : xs / xd, ceiling, floor);
    }
    std::vector<double> w (K), err (K);
    for (size_t k = 0; k < K; ++k) w[k] = plants[k].priority;
    cd h = 1.0;
    for (int it = 0; it < std::max (1, iterations); ++it)
    {
        cd num = 0.0; double den = 0.0;
        for (size_t k = 0; k < K; ++k)
        {
            const cd xs = 1.0 + G[k], xd = 1.0 - G[k];
            const double s2 = std::max (std::norm (xs), 1e-6);   // relative error -> normalise by |X_s|^2
            num += w[k] * std::conj (xd) * xs / s2;
            den += w[k] * std::norm (xd) / s2;
        }
        h = softCap (den > 1e-18 ? num / den : cd (1e6), ceiling, floor);
        double sum = 0.0;
        for (size_t k = 0; k < K; ++k)
        {
            const cd xs = 1.0 + G[k], xd = 1.0 - G[k];
            err[k] = plants[k].priority * std::abs (xd * h - xs) / std::max (std::abs (xs), 1e-3);
            w[k] *= err[k] + 1e-9;
            sum += w[k];
        }
        if (sum <= 0) break;
        for (auto& x : w) x /= sum;
    }
    return h;
}

// The two side filters of the pooled fit (see kFineLambda) at k * binHz, without envelope and fade.
struct PooledFit
{
    double binHz = 0.0;
    std::vector<cd> hL, hR, heL, heR;
    std::vector<std::array<std::vector<cd>, 4>> spectra;   // of the front responses, at the same bins
};

// mean over +-octaves/2 around each bin, in place
template <typename T>
inline void octaveMean (std::vector<T>& v, double octaves)
{
    const int H = (int) v.size();
    std::vector<T> cum ((size_t) H + 1, T (0.0));
    for (int k = 0; k < H; ++k) cum[(size_t) k + 1] = cum[(size_t) k] + v[(size_t) k];
    const double r = std::pow (2.0, 0.5 * octaves);
    for (int k = 0; k < H; ++k)
    {
        const int lo = std::max (0, (int) std::floor (k / r)), hi = std::min (H - 1, (int) std::ceil (k * r));
        v[(size_t) k] = (cum[(size_t) hi + 1] - cum[(size_t) lo]) / double (hi - lo + 1);
    }
}

// One ear (0 left, 1 right) of a front position at bin k: u hL + v hR is the side signal there (wanted: the
// same as g), g the centre; g + (u hL + v hR) the wanted channel, g - (u hL + v hR) the opposite one.
inline void earRow (const std::array<std::vector<cd>, 4>& h, size_t ear, size_t k, cd& u, cd& v, cd& g)
{
    const cd l = h[ear][k], r = h[ear + 2][k];
    u = ear == 0 ? l : -l;
    v = ear == 0 ? -r : r;
    g = l + r;
}

inline PooledFit fitPooled (const std::vector<FrontResponses>& front, double fs, int fftN = 0,
                            const std::vector<double>* ceilBin = nullptr, const std::vector<double>* floorBin = nullptr)
{
    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int N = fftN > 0 ? fftN : 8192 * scale, H = N / 2 + 1;
    PooledFit out;
    out.binHz = fs / double (N);
    out.hL.assign ((size_t) H, 1.0);
    out.hR.assign ((size_t) H, 1.0);

    auto& P = out.spectra;
    P.resize (front.size());
    for (size_t i = 0; i < front.size(); ++i)
        for (size_t q = 0; q < 4; ++q)
        {
            auto& x = P[i][q];
            x.assign ((size_t) N, 0.0);
            const auto& h = front[i].h[q];
            for (size_t n = 0; n < h.size() && n < x.size(); ++n) x[n] = h[n];
            fft (x, false);
            x.resize ((size_t) H);
        }

    std::vector<double> A11 ((size_t) H), A22 ((size_t) H), e ((size_t) H);
    std::vector<cd> A12 ((size_t) H), b1 ((size_t) H), b2 ((size_t) H), cL, cR;
    constexpr int kCoarsePasses = 3;
    for (int pass = 0; pass < kCoarsePasses + 4; ++pass)
    {
        const bool coarse = pass < kCoarsePasses;
        if (pass == kCoarsePasses) { cL = out.hL; cR = out.hR; }
        std::fill (A11.begin(), A11.end(), 0.0);
        std::fill (A22.begin(), A22.end(), 0.0);
        for (auto* v : { &A12, &b1, &b2 }) std::fill (v->begin(), v->end(), cd (0.0));
        for (const auto& h : P)
            for (size_t ear = 0; ear < 2; ++ear)
            {
                cd u, v, g;
                for (size_t k = 0; k < (size_t) H; ++k)
                {
                    earRow (h, ear, k, u, v, g);
                    e[k] = std::norm (g + u * out.hL[k] + v * out.hR[k]);
                }
                octaveMean (e, kFineNormOctaves);
                for (size_t k = 0; k < (size_t) H; ++k)
                {
                    earRow (h, ear, k, u, v, g);
                    const double w = 1.0 / (e[k] + 1e-30);
                    A11[k] += w * std::norm (u);
                    A22[k] += w * std::norm (v);
                    A12[k] += w * std::conj (u) * v;
                    b1[k] += w * std::conj (u) * g;
                    b2[k] += w * std::conj (v) * g;
                }
            }
        const double width = coarse ? kFineCoarseOctaves : kFineOctaves;
        octaveMean (A11, width);
        octaveMean (A22, width);
        for (auto* v : { &A12, &b1, &b2 }) octaveMean (*v, width);
        for (size_t k = 0; k < (size_t) H; ++k)
        {
            const double f = double (k) * out.binHz, mean = 0.5 * (A11[k] + A22[k]);
            const double low = 1.0 - std::clamp ((f - 100.0) / 100.0, 0.0, 1.0);
            const double top = std::clamp (std::log (std::max (f, 1.0) / kFinePullHz[0]) / std::log (kFinePullHz[1] / kFinePullHz[0]), 0.0, 1.0);
            const double lam = (kFineLambda + 30.0 * low * low + (coarse ? top : 0.0)) * mean;   // * |hL - hR|^2
            const double pull = coarse ? 0.0 : kFinePull * top * mean;                           // * |h - coarse|^2
            const double a = A11[k] + lam + pull, d = A22[k] + lam + pull;
            const cd o = A12[k] - lam;
            const cd q1 = coarse ? b1[k] : b1[k] + pull * cL[k], q2 = coarse ? b2[k] : b2[k] + pull * cR[k];
            const double det = a * d - std::norm (o);
            if (! (det > 1e-30)) continue;   // no signal here (keeps the last value)
            cd rL = (d * q1 - o * q2) / det;
            cd rR = (a * q2 - std::conj (o) * q1) / det;
            if (std::abs (rL - rR) < 1e-9 * (1.0 + std::abs (rL) + std::abs (rR)))
                rL = rR = 0.5 * (rL + rR);
            if (ceilBin != nullptr && floorBin != nullptr)
            {
                // Coupled 2x2 annulus projection: when one speaker hits the ceiling or floor, re-solve its partner
                // against the clamped value via damped projected Jacobi steps. The 1e-9 symmetry snap keeps symmetric
                // pairs identical bit-for-bit even when the unconstrained solution passes through z = 0.
                const double hi = (*ceilBin)[k], lo = (*floorBin)[k];
                auto clampAnnulus = [hi, lo] (cd z)
                {
                    const double m = std::abs (z);
                    if (m > hi) return z * (hi / m);
                    if (m < lo) return m > 1e-12 ? z * (lo / m) : cd (lo, 0.0);
                    return z;
                };
                if (std::abs (rL) > hi || std::abs (rL) < lo || std::abs (rR) > hi || std::abs (rR) < lo)
                {
                    rL = clampAnnulus (rL);
                    rR = clampAnnulus (rR);
                    for (int step = 0; step < 5; ++step)
                    {
                        cd nextL = a > 1e-30 ? (q1 - o * rR) / a : rL;
                        cd nextR = d > 1e-30 ? (q2 - std::conj (o) * rL) / d : rR;
                        if (std::abs (nextL - nextR) < 1e-9 * (1.0 + std::abs (nextL) + std::abs (nextR)))
                            nextL = nextR = 0.5 * (nextL + nextR);
                        nextL = clampAnnulus (nextL);
                        nextR = clampAnnulus (nextR);
                        cd midL = 0.5 * (rL + nextL), midR = 0.5 * (rR + nextR);
                        if (std::abs (midL - midR) < 1e-9 * (1.0 + std::abs (midL) + std::abs (midR)))
                            midL = midR = 0.5 * (midL + midR);
                        rL = clampAnnulus (midL);
                        rR = clampAnnulus (midR);
                    }
                }
            }
            out.hL[k] = rL;
            out.hR[k] = rR;
        }
    }
    return out;
}

// Arbitrary even-length real/complex DFT via Bluestein's chirp-z convolution (for the 8 kHz downsampled grid N2 = 2730).
struct ChirpDft
{
    size_t M = 0, P = 0;
    std::vector<cd> chirp, B, twFwd, twInv;

    explicit ChirpDft (size_t m) : M (m)
    {
        P = 1;
        while (P < 2 * M - 1) P <<= 1;
        chirp.resize (M);
        B.assign (P, 0.0);
        twFwd.resize (P);
        twInv.resize (P);
        for (size_t len = 2; len <= P; len <<= 1)
        {
            const size_t half = len / 2;
            const double ang = 2.0 * kPi / double (len);
            for (size_t j = 0; j < half; ++j)
            {
                const cd w = std::polar (1.0, -ang * double (j));
                twFwd[half + j] = w;
                twInv[half + j] = std::conj (w);
            }
        }
        for (size_t n = 0; n < M; ++n)
        {
            const uint64_t rem = ((uint64_t) n * (uint64_t) n) % (uint64_t) (2 * M);
            chirp[n] = std::polar (1.0, -kPi * double (rem) / double (M));
        }
        B[0] = std::conj (chirp[0]);
        for (size_t n = 1; n < M; ++n) B[n] = B[P - n] = std::conj (chirp[n]);
        fftPow2 (B, false);
    }

    void fftPow2 (std::vector<cd>& a, bool inverse) const
    {
        for (size_t i = 1, j = 0; i < P; ++i)
        {
            size_t bit = P >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap (a[i], a[j]);
        }
        const auto& twAll = inverse ? twInv : twFwd;
        for (size_t len = 2; len <= P; len <<= 1)
        {
            const size_t half = len / 2;
            const cd* __restrict tw = twAll.data() + half;
            for (size_t i = 0; i < P; i += len)
                for (size_t j = 0; j < half; ++j)
                {
                    const cd u = a[i + j], v = a[i + j + half] * tw[j];
                    a[i + j] = u + v;
                    a[i + j + half] = u - v;
                }
        }
        if (inverse)
        {
            const double invP = 1.0 / double (P);
            for (auto& x : a) x *= invP;
        }
    }

    std::vector<cd> forward (const std::vector<cd>& x) const
    {
        std::vector<cd> A (P, 0.0);
        for (size_t n = 0; n < M && n < x.size(); ++n) A[n] = x[n] * chirp[n];
        fftPow2 (A, false);
        for (size_t i = 0; i < P; ++i) A[i] *= B[i];
        fftPow2 (A, true);
        std::vector<cd> out (M);
        for (size_t k = 0; k < M; ++k) out[k] = A[k] * chirp[k];
        return out;
    }

    std::vector<cd> rfft (const double* a, size_t len) const
    {
        std::vector<cd> x (M, 0.0);
        for (size_t n = 0; n < M && n < len; ++n) x[n] = a[n];
        auto Y = forward (x);
        Y.resize (M / 2 + 1);
        return Y;
    }

    std::vector<double> irfft (const std::vector<cd>& S) const
    {
        std::vector<cd> Xc (M, 0.0);
        const size_t half = M / 2;
        if (! S.empty()) Xc[0] = S[0].real();
        if (half < S.size()) Xc[half] = S[half].real();
        for (size_t k = 1; k < half && k < S.size(); ++k)
        {
            Xc[k] = std::conj (S[k]);
            Xc[M - k] = S[k];
        }
        const auto y = forward (Xc);   // IDFT(X) = conj(DFT(conj(X))) / M
        std::vector<double> out (M);
        const double invM = 1.0 / double (M);
        for (size_t n = 0; n < M; ++n) out[n] = y[n].real() * invM;
        return out;
    }
};

// In-place Cholesky factorisation A -> L (lower triangle of row-major n x n SPD A) and triangular back-solve.
inline bool factorCholesky (std::vector<double>& A, int n)
{
    double* __restrict a = A.data();
    for (int i = 0; i < n; ++i)
    {
        double* __restrict li = a + (size_t) i * (size_t) n;
        for (int j = 0; j < i; ++j)
        {
            const double* __restrict lj = a + (size_t) j * (size_t) n;
            double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0, s5 = 0.0, s6 = 0.0, s7 = 0.0;
            int k = 0;
            for (; k + 7 < j; k += 8)
            {
                s0 += li[k]     * lj[k];     s1 += li[k + 1] * lj[k + 1];
                s2 += li[k + 2] * lj[k + 2]; s3 += li[k + 3] * lj[k + 3];
                s4 += li[k + 4] * lj[k + 4]; s5 += li[k + 5] * lj[k + 5];
                s6 += li[k + 6] * lj[k + 6]; s7 += li[k + 7] * lj[k + 7];
            }
            double sub = ((s0 + s1) + (s2 + s3)) + ((s4 + s5) + (s6 + s7));
            for (; k < j; ++k) sub += li[k] * lj[k];
            li[j] = (li[j] - sub) / lj[j];
        }
        double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0;
        int k = 0;
        for (; k + 3 < i; k += 4)
        {
            s0 += li[k]     * li[k];
            s1 += li[k + 1] * li[k + 1];
            s2 += li[k + 2] * li[k + 2];
            s3 += li[k + 3] * li[k + 3];
        }
        double sub = (s0 + s1) + (s2 + s3);
        for (; k < i; ++k) sub += li[k] * li[k];
        const double diag = li[i] - sub;
        if (! (diag > 1e-30)) return false;
        li[i] = std::sqrt (diag);
    }
    return true;
}

inline void solveCholeskyFactor (const std::vector<double>& L, std::vector<double>& b, int n)
{
    const double* __restrict a = L.data();
    double* __restrict x = b.data();
    for (int i = 0; i < n; ++i)
    {
        const double* __restrict li = a + (size_t) i * (size_t) n;
        double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0;
        int k = 0;
        for (; k + 3 < i; k += 4)
        {
            s0 += li[k]     * x[k];
            s1 += li[k + 1] * x[k + 1];
            s2 += li[k + 2] * x[k + 2];
            s3 += li[k + 3] * x[k + 3];
        }
        double sub = (s0 + s1) + (s2 + s3);
        for (; k < i; ++k) sub += li[k] * x[k];
        x[i] = (x[i] - sub) / li[i];
    }
    for (int i = n - 1; i >= 0; --i)
    {
        double s = x[i];
        for (int k = i + 1; k < n; ++k) s -= a[(size_t) k * (size_t) n + (size_t) i] * x[k];
        x[i] = s / a[(size_t) i * (size_t) n + (size_t) i];
    }
}

inline bool solveCholesky (std::vector<double>& A, std::vector<double>& b, int n)
{
    if (! factorCholesky (A, n)) return false;
    solveCholeskyFactor (A, b, n);
    return true;
}

// Smoothstep tail gate win(windowMs, 1.5 ms) around the direct sound at 2.5 ms, then N-point rfft (H = N/2+1 bins).
inline std::vector<std::array<std::vector<cd>, 4>> windowedFrontSpectra (const std::vector<FrontResponses>& src,
                                                                         double fs, int N, double windowMs)
{
    const int H = N / 2 + 1;
    std::vector<std::array<std::vector<cd>, 4>> P (src.size());
    for (size_t i = 0; i < src.size(); ++i)
        for (size_t q = 0; q < 4; ++q)
        {
            auto& x = P[i][q];
            x.assign ((size_t) N, 0.0);
            const auto& h = src[i].h[q];
            for (size_t n = 0; n < h.size() && n < (size_t) N; ++n)
            {
                const double tMs = double (n) / fs * 1e3 - 2.5;
                const double u = std::clamp ((windowMs - tMs) / 1.5, 0.0, 1.0);
                x[n] = double (h[n]) * (u * u * (3.0 - 2.0 * u));
            }
            fft (x, false);
            x.resize ((size_t) H);
        }
    return P;
}

inline std::vector<std::array<std::vector<cd>, 4>> frontSpectraForDisplay (const std::vector<FrontResponses>& front6,
                                                                           const std::vector<FrontResponses>& longFront,
                                                                           double fs)
{
    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int N = 16384 * scale;
    if (! longFront.empty())
        return windowedFrontSpectra (longFront, fs, N, kLongGraphMs);
    return windowedFrontSpectra (front6, fs, N, 1e6);
}

inline bool isDefaultFineParams (const Params& p)
{
    return std::abs (p.maxBoostDb - 6.0) < 1e-9 && std::abs (p.minGainDb + 6.0) < 1e-9
        && std::abs (p.bassEnvelopeDb - 12.0) < 1e-9 && p.delay48k == 384
        && std::abs (p.fadeStartHz - 3500.0) < 1e-9 && std::abs (p.fadeEndHz - 6000.0) < 1e-9;
}

// Long Precedence-weighted time-domain least-squares fit below kLongCrossoverHz, smoothly joined to the
// short-window pooled fit above it (and below kLongLowHz).
inline PooledFit fitLong (const std::vector<FrontResponses>& front6, const std::vector<FrontResponses>& longFront,
                          double fs, double maxBoostDb, double minGainDb, double bassEnvelopeDb,
                          int delay48k, double fadeStartHz, double fadeEndHz, bool withSpectra = true, bool roomTail = true)
{
    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int N = 16384 * scale, H = N / 2 + 1;
    const int D0 = std::max (16, delay48k) * scale;
    const double binHz = fs / double (N);
    const double ceiling = std::pow (10.0, maxBoostDb / 20.0);
    const double floorLin = minGainDb <= -100.0 ? 0.0 : std::pow (10.0, minGainDb / 20.0);
    auto envScale = [&] (double f)
    {
        if (maxBoostDb <= 0.0) return 1.0;
        auto ramp = [f] (double a, double b)
        {
            return std::clamp ((std::log (std::max (f, 1.0)) - std::log (a)) / (std::log (b) - std::log (a)), 0.0, 1.0);
        };
        double e = maxBoostDb;
        if (bassEnvelopeDb > maxBoostDb)
        {
            const double x = std::min (ramp (kBassEnvelopeHz[0], kBassEnvelopeHz[1]), 1.0 - ramp (kBassEnvelopeHz[2], kBassEnvelopeHz[3]));
            e = std::max (e, maxBoostDb + x * (bassEnvelopeDb - maxBoostDb));
        }
        return e / maxBoostDb;
    };
    auto ceilAt  = [&] (double f) { return std::pow (ceiling, envScale (f)); };
    auto floorAt = [&] (double f) { return floorLin > 0.0 ? std::pow (floorLin, envScale (f)) : 0.0; };
    auto fadeAlpha = [&] (double f)
    {
        if (f <= fadeStartHz) return 1.0;
        if (f >= fadeEndHz)   return 0.0;
        const double x = std::clamp ((std::log (std::max (f, 1.0)) - std::log (fadeStartHz))
                                     / (std::log (fadeEndHz) - std::log (fadeStartHz)), 0.0, 1.0);
        return 0.5 * (1.0 + std::cos (kPi * x));
    };
    auto ceilFade  = [&] (double f) { return std::pow (ceilAt (f), fadeAlpha (f)); };
    auto floorFade = [&] (double f) { return floorLin > 0.0 ? std::pow (floorAt (f), fadeAlpha (f)) : 0.0; };

    // 1) Short-window coupled-envelope base design (6 ms responses, 2048*scale taps) on N = 16384*scale.
    std::vector<double> ceilGrid ((size_t) H), floorGrid ((size_t) H);
    for (int k = 0; k < H; ++k)
    {
        const double f = double (k) * binHz;
        ceilGrid[(size_t) k]  = ceilAt (f);
        floorGrid[(size_t) k] = floorAt (f);
    }
    auto baseFit = fitPooled (front6, fs, N, &ceilGrid, &floorGrid);
    for (int k = 0; k < H; ++k)
        if (std::abs (baseFit.hL[(size_t) k] - baseFit.hR[(size_t) k]) < 1e-9 * (1.0 + std::abs (baseFit.hL[(size_t) k]) + std::abs (baseFit.hR[(size_t) k])))
            baseFit.hL[(size_t) k] = baseFit.hR[(size_t) k] = 0.5 * (baseFit.hL[(size_t) k] + baseFit.hR[(size_t) k]);
    const int Lb = std::max (kFineBaseTaps48k * scale, 2 * D0 + 256 * scale);
    auto realiseBase = [&] (std::vector<cd> h)
    {
        for (int k = 0; k < H; ++k)
        {
            const double f = double (k) * binHz, m = std::max (std::abs (h[(size_t) k]), 1e-9);
            h[(size_t) k] *= std::clamp (m, floorAt (f), ceilAt (f)) / m;
        }
        const int kT = std::max (1, (int) std::lround (kOwnEarsPhaseTaperHz * double (N) / fs));
        const double ref = std::arg (h[(size_t) kT]);
        for (int k = 0; k < kT; ++k)
            h[(size_t) k] = std::polar (std::abs (h[(size_t) k]), ref * double (k) / double (kT));
        for (int k = 0; k < H; ++k)
        {
            const double f = double (k) * binHz;
            const double a = fadeAlpha (f);
            const cd v = h[(size_t) k];
            if (a <= 0.0 || std::abs (v) < 1e-12) h[(size_t) k] = cd (1.0);
            else if (a < 1.0) h[(size_t) k] = std::polar (std::pow (std::abs (v), a), a * std::arg (v));
        }
        const int fi = D0 / 2, fo = Lb / 4;
        auto winB = [&] (int i)
        {
            if (i < fi)        return std::pow (std::sin (0.5 * kPi * i / fi), 2.0);
            if (i >= Lb - fo)  return std::pow (std::cos (0.5 * kPi * (i - (Lb - fo)) / fo), 2.0);
            return 1.0;
        };
        std::vector<cd> X ((size_t) N, 0.0);
        for (int k = 0; k < H; ++k) X[(size_t) k] = h[(size_t) k] * std::polar (1.0, -2.0 * kPi * double (k) * double (D0) / double (N));
        X[(size_t) N / 2] = X[(size_t) N / 2].real();
        for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
        fft (X, true);
        std::vector<double> t ((size_t) Lb);
        for (int i = 0; i < Lb; ++i) t[(size_t) i] = X[(size_t) i].real() * winB (i);
        for (int pass = 0; pass < 24; ++pass)
        {
            X.assign ((size_t) N, 0.0);
            for (int i = 0; i < Lb; ++i) X[(size_t) i] = t[(size_t) i];
            fft (X, false);
            bool outside = false;
            for (int k = 1; k < H && ! outside; ++k)
            {
                const double fk = double (k) * binHz;
                const double top = db (ceilFade (fk)) + 0.25, bottom = floorLin > 0.0 ? db (floorFade (fk)) - 0.25 : -1e9;
                const double m = db (std::abs (X[(size_t) k]));
                outside = m > top || m < bottom;
            }
            if (! outside) break;
            for (int k = 0; k < H; ++k)
            {
                const double fk = double (k) * binHz;
                const double m = std::abs (X[(size_t) k]), c = std::clamp (m, floorFade (fk), ceilFade (fk));
                if (m > 1e-12 && c != m) X[(size_t) k] *= (c / m) * std::sqrt (c / m);
            }
            X[(size_t) N / 2] = X[(size_t) N / 2].real();
            for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
            fft (X, true);
            for (int i = 0; i < Lb; ++i) t[(size_t) i] = X[(size_t) i].real() * winB (i);
        }
        X.assign ((size_t) N, 0.0);
        for (int i = 0; i < Lb; ++i) X[(size_t) i] = t[(size_t) i];
        fft (X, false);
        std::vector<cd> out ((size_t) H);
        for (int k = 0; k < H; ++k) out[(size_t) k] = X[(size_t) k] * std::polar (1.0, 2.0 * kPi * double (k) * double (D0) / double (N));
        return out;
    };
    const auto baseL = realiseBase (std::move (baseFit.hL));
    const auto baseR = realiseBase (std::move (baseFit.hR));
    if (! roomTail)
    {
        PooledFit out;
        out.binHz = binHz;
        out.hL = baseL;
        out.hR = baseR;
        if (withSpectra)
            out.spectra = frontSpectraForDisplay (front6, longFront, fs);
        return out;
    }

    // 2) 3-band 2D Time-Frequency Precedence + ADMM envelope-constrained time-domain solve at ~8 kHz.
    const int DEC = std::max (1, (int) std::lround (fs / 8000.0));
    const double f2 = fs / double (DEC);
    const int N2 = (N / DEC) & ~1, K2 = N2 / 2 + 1;
    const int Llong = std::max (kFineTaps48k * scale, 2 * D0 + 256 * scale);
    const int T = Llong / DEC, D = D0 / DEC;
    const ChirpDft dft2 ((size_t) N2);

    const auto& src = ! longFront.empty() ? longFront : front6;
    const auto Ptd = windowedFrontSpectra (src, fs, N, kLongDesignMs);

    const int off = (int) std::lround (3.75e-3 * f2);   // 3.75 ms lead for zero-phase whitening
    const int LnMax = std::min (N2, (int) ((kLongDesignMs + 12.0) * f2 / 1e3) + T);
    struct SubBand
    {
        std::vector<double> mask, w2;
        int len = 0;
    };
    const double bParams[3][4] = {
        { 4.2, 20.0, 0.27, 78.0 },   // < ~380 Hz: coherent room modes
        { 3.5, 10.5, 0.20, 58.0 },   // 380-1500 Hz: Precedence ITD core
        { 2.5,  4.5, 0.08, 36.0 },   // 1.5-2.75 kHz: direct wavefront + first-order reflections
    };
    std::array<SubBand, 3> sub;
    for (int b = 0; b < 3; ++b)
    {
        sub[(size_t) b].mask.resize ((size_t) K2);
        sub[(size_t) b].w2.assign ((size_t) LnMax, 0.0);
        for (int n = 0; n < LnMax; ++n)
        {
            const double tMs = (double (n) - off - D) / f2 * 1e3 - 2.5;
            const double ug = std::clamp ((bParams[b][3] - tMs) / 4.0, 0.0, 1.0);
            const double gate = ug * ug * (3.0 - 2.0 * ug);
            const double w = (bParams[b][2] + (1.0 - bParams[b][2]) * std::exp (-std::max (tMs - bParams[b][0], 0.0) / bParams[b][1])) * gate;
            sub[(size_t) b].w2[(size_t) n] = w * w;
            if (w > 1e-12) sub[(size_t) b].len = n + 1;
        }
        sub[(size_t) b].len = std::clamp (std::max (sub[(size_t) b].len, T), T, LnMax);
    }
    const int pre1ms = (int) std::lround (1.0e-3 * f2);
    std::vector<double> ridge ((size_t) T);
    for (int i = 0; i < T; ++i)
    {
        const double ttPost = std::max (i - D, 0) / f2 * 1e3;
        const double ttPre  = std::max ((D - pre1ms) - i, 0) / f2 * 1e3;
        ridge[(size_t) i] = kFineLambda * (1.0 + kLongTailRidge * ttPost / 10.0 + kLongPrePenalty * ttPre);
    }
    const double lpCut = std::min (0.46 * f2, std::max (2800.0, kLongCrossoverHz[1] * 1.12));
    std::vector<double> LP2 ((size_t) K2), XF ((size_t) H);
    for (int k = 0; k < K2; ++k)
    {
        const double fr2 = double (k) * f2 / double (N2);
        LP2[(size_t) k] = 1.0 - std::clamp ((fr2 - lpCut) / 400.0, 0.0, 1.0);
        const double fk = std::max (fr2, 1.0);
        const double c1  = 1.0 - std::clamp ((std::log (fk) - std::log (kLongSubSplit1Hz[0])) / std::log (kLongSubSplit1Hz[1] / kLongSubSplit1Hz[0]), 0.0, 1.0);
        const double c12 = 1.0 - std::clamp ((std::log (fk) - std::log (kLongSubSplit2Hz[0])) / std::log (kLongSubSplit2Hz[1] / kLongSubSplit2Hz[0]), 0.0, 1.0);
        sub[0].mask[(size_t) k] = c1;
        sub[1].mask[(size_t) k] = std::sqrt (std::max (c12 * c12 - c1 * c1, 0.0));
        sub[2].mask[(size_t) k] = std::sqrt (std::max (1.0 - c12 * c12, 0.0));
    }
    for (int k = 0; k < H; ++k)
    {
        const double f = std::max (double (k) * binHz, 1.0);
        XF[(size_t) k] = 1.0 - std::clamp ((std::log (f) - std::log (kLongCrossoverHz[0])) / std::log (kLongCrossoverHz[1] / kLongCrossoverHz[0]), 0.0, 1.0);
    }

    auto hL = baseL, hR = baseR;
    const int nVar = 2 * T;
    const size_t E = Ptd.size() * 2;
    std::vector<double> A ((size_t) nVar * (size_t) nVar), rhs ((size_t) nVar), eSpec ((size_t) H), qDiag ((size_t) LnMax);
    std::vector<std::vector<cd>> wUList (E, std::vector<cd> ((size_t) K2)), wVList = wUList, wGList = wUList;
    std::vector<cd> shU ((size_t) K2), shV ((size_t) K2), shG ((size_t) K2);
    std::vector<std::vector<double>> urList (E), vrList (E);

    for (int it = 0; it < 2; ++it)
    {
        std::fill (A.begin(), A.end(), 0.0);
        std::fill (rhs.begin(), rhs.end(), 0.0);

        size_t eCursor = 0;
        for (const auto& h : Ptd)
            for (size_t ear = 0; ear < 2; ++ear, ++eCursor)
            {
                cd u, v, g;
                for (int k = 0; k < H; ++k)
                {
                    earRow (h, ear, (size_t) k, u, v, g);
                    eSpec[(size_t) k] = std::norm (g + u * hL[(size_t) k] + v * hR[(size_t) k]);
                }
                octaveMean (eSpec, kFineNormOctaves);
                for (int k = 0; k < K2; ++k)
                {
                    earRow (h, ear, (size_t) k, u, v, g);
                    const double wShape = (k < H ? 1.0 / std::sqrt (eSpec[(size_t) k] + 1e-30) : 0.0) * LP2[(size_t) k];
                    wUList[eCursor][(size_t) k] = u * wShape;
                    wVList[eCursor][(size_t) k] = v * wShape;
                    wGList[eCursor][(size_t) k] = g * wShape;
                }
            }

        for (int b = 0; b < 3; ++b)
        {
            const int Ln = sub[(size_t) b].len;
            const auto& w2 = sub[(size_t) b].w2;
            const auto& mask = sub[(size_t) b].mask;
            for (size_t eIdx = 0; eIdx < E; ++eIdx)
            {
                for (int k = 0; k < K2; ++k)
                {
                    const double mk = mask[(size_t) k];
                    shU[(size_t) k] = wUList[eIdx][(size_t) k] * mk;
                    shV[(size_t) k] = wVList[eIdx][(size_t) k] * mk;
                    shG[(size_t) k] = wGList[eIdx][(size_t) k] * mk;
                }
                const auto uu = dft2.irfft (shU), vv = dft2.irfft (shV), gg = dft2.irfft (shG);
                auto& ur = urList[eIdx]; auto& vr = vrList[eIdx];
                ur.resize ((size_t) Ln); vr.resize ((size_t) Ln);
                std::vector<double> yw2 ((size_t) Ln);
                for (int n = 0; n < Ln; ++n)
                {
                    ur[(size_t) n] = uu[(size_t) ((n - off + N2) % N2)];
                    vr[(size_t) n] = vv[(size_t) ((n - off + N2) % N2)];
                    yw2[(size_t) n] = gg[(size_t) ((n - (off + D) + 2 * N2) % N2)] * w2[(size_t) n];
                }
                for (int j = 0; j < T; ++j)
                {
                    double su = 0.0, sv = 0.0;
                    for (int n = j; n < Ln; ++n)
                    {
                        su += ur[(size_t) (n - j)] * yw2[(size_t) n];
                        sv += vr[(size_t) (n - j)] * yw2[(size_t) n];
                    }
                    rhs[(size_t) j] += su;
                    rhs[(size_t) (T + j)] += sv;
                }
            }

            auto dotWeighted = [&] (int i, int d)
            {
                const double* __restrict wp = w2.data() + i;
                const double* __restrict qp = qDiag.data();
                const int lim = Ln - i;
                double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0, s5 = 0.0, s6 = 0.0, s7 = 0.0;
                int k = d;
                for (; k + 7 < lim; k += 8)
                {
                    s0 += wp[k]     * qp[k];     s1 += wp[k + 1] * qp[k + 1];
                    s2 += wp[k + 2] * qp[k + 2]; s3 += wp[k + 3] * qp[k + 3];
                    s4 += wp[k + 4] * qp[k + 4]; s5 += wp[k + 5] * qp[k + 5];
                    s6 += wp[k + 6] * qp[k + 6]; s7 += wp[k + 7] * qp[k + 7];
                }
                double s = ((s0 + s1) + (s2 + s3)) + ((s4 + s5) + (s6 + s7));
                for (; k < lim; ++k) s += wp[k] * qp[k];
                return s;
            };
            auto addSymBlock = [&] (const std::vector<std::vector<double>>& X, int offR)
            {
                for (int d = 0; d < T; ++d)
                {
                    std::fill (qDiag.begin() + d, qDiag.begin() + Ln, 0.0);
                    for (size_t eIdx = 0; eIdx < E; ++eIdx)
                    {
                        const double* __restrict xp = X[eIdx].data();
                        double* __restrict qp = qDiag.data();
                        for (int k = d; k < Ln; ++k) qp[k] += xp[k] * xp[k - d];
                    }
                    const int maxI = T - d;
                    for (int i = 0; i < maxI; ++i)
                    {
                        const double s = dotWeighted (i, d);
                        A[(size_t) (offR + i) * (size_t) nVar + (size_t) (offR + i + d)] += s;
                        if (d > 0) A[(size_t) (offR + i + d) * (size_t) nVar + (size_t) (offR + i)] += s;
                    }
                }
            };
            addSymBlock (urList, 0);
            addSymBlock (vrList, T);

            for (int d = 0; d < T; ++d)
            {
                std::fill (qDiag.begin() + d, qDiag.begin() + Ln, 0.0);
                for (size_t eIdx = 0; eIdx < E; ++eIdx)
                {
                    const double* __restrict up = urList[eIdx].data(), * __restrict vp = vrList[eIdx].data();
                    double* __restrict qp = qDiag.data();
                    for (int k = d; k < Ln; ++k) qp[k] += up[k] * vp[k - d];
                }
                const int maxI = T - d;
                for (int i = 0; i < maxI; ++i)
                {
                    const double s = dotWeighted (i, d);
                    A[(size_t) i * (size_t) nVar + (size_t) (T + i + d)] += s;
                    A[(size_t) (T + i + d) * (size_t) nVar + (size_t) i] += s;
                }
            }
            for (int d = 1; d < T; ++d)
            {
                std::fill (qDiag.begin() + d, qDiag.begin() + Ln, 0.0);
                for (size_t eIdx = 0; eIdx < E; ++eIdx)
                {
                    const double* __restrict up = urList[eIdx].data(), * __restrict vp = vrList[eIdx].data();
                    double* __restrict qp = qDiag.data();
                    for (int k = d; k < Ln; ++k) qp[k] += vp[k] * up[k - d];
                }
                const int maxJ = T - d;
                for (int j = 0; j < maxJ; ++j)
                {
                    const double s = dotWeighted (j, d);
                    A[(size_t) (j + d) * (size_t) nVar + (size_t) (T + j)] += s;
                    A[(size_t) (T + j) * (size_t) nVar + (size_t) (j + d)] += s;
                }
            }
        }

        double tr = 0.0;
        for (int i = 0; i < nVar; ++i) tr += A[(size_t) i * (size_t) nVar + (size_t) i];
        const double eMean = tr / double (nVar);
        const double rho = kLongAdmmRho * eMean;
        for (int i = 0; i < T; ++i)
        {
            const double ri = ridge[(size_t) i] * eMean, si = kFineLambda * eMean;
            A[(size_t) i * (size_t) nVar + (size_t) i] += ri + si + rho;
            A[(size_t) (T + i) * (size_t) nVar + (size_t) (T + i)] += ri + si + rho;
            A[(size_t) i * (size_t) nVar + (size_t) (T + i)] -= si;
            A[(size_t) (T + i) * (size_t) nVar + (size_t) i] -= si;
        }
        if (D >= 0 && D < T)
        {
            rhs[(size_t) D] += ridge[(size_t) D] * eMean;
            rhs[(size_t) (T + D)] += ridge[(size_t) D] * eMean;
        }
        if (! factorCholesky (A, nVar)) break;

        std::vector<double> sol = rhs, z ((size_t) nVar, 0.0), uDual ((size_t) nVar, 0.0), vc ((size_t) nVar);
        if (D >= 0 && D < T) { sol[(size_t) D] += rho; sol[(size_t) (T + D)] += rho; }
        solveCholeskyFactor (A, sol, nVar);
        z = sol;
        for (int ad = 0; ad < kLongAdmmIters; ++ad)
        {
            for (int i = 0; i < nVar; ++i) sol[(size_t) i] = rhs[(size_t) i] + rho * (z[(size_t) i] - uDual[(size_t) i]);
            solveCholeskyFactor (A, sol, nVar);
            for (int i = 0; i < nVar; ++i) vc[(size_t) i] = sol[(size_t) i] + uDual[(size_t) i];
            auto XL = dft2.rfft (vc.data(), (size_t) T);
            auto XR = dft2.rfft (vc.data() + T, (size_t) T);
            for (int k = 0; k < K2; ++k)
            {
                const double fr2 = double (k) * f2 / double (N2);
                const cd ph = std::polar (1.0, 2.0 * kPi * double (k * D) / double (N2));
                const double lf = kLongLowHz > 0.0 ? 1.0 - std::clamp ((fr2 - kLongLowHz) / (0.6 * kLongLowHz), 0.0, 1.0) : 0.0;
                const cd bLk = k < H ? baseL[(size_t) k] : cd (1.0);
                const cd bRk = k < H ? baseR[(size_t) k] : cd (1.0);
                const double xfk = k < H ? XF[(size_t) k] : 0.0;
                cd fL = (1.0 - lf) * (xfk * (XL[(size_t) k] * ph) + (1.0 - xfk) * bLk) + lf * bLk;
                cd fR = (1.0 - lf) * (xfk * (XR[(size_t) k] * ph) + (1.0 - xfk) * bRk) + lf * bRk;
                if (std::abs (fL - fR) < 1e-9 * (1.0 + std::abs (fL) + std::abs (fR))) fL = fR = 0.5 * (fL + fR);
                if (fr2 >= fadeEndHz) { fL = fR = cd (1.0); }
                else
                {
                    const double hi = ceilAt (fr2), lo = floorAt (fr2);
                    const double ml = std::abs (fL), mr = std::abs (fR);
                    fL = ml > 1e-9 ? fL * (std::clamp (ml, lo, hi) / ml) : cd (lo, 0.0);
                    fR = mr > 1e-9 ? fR * (std::clamp (mr, lo, hi) / mr) : cd (lo, 0.0);
                }
                XL[(size_t) k] = fL * std::conj (ph);
                XR[(size_t) k] = fR * std::conj (ph);
            }
            const auto zL = dft2.irfft (XL), zR = dft2.irfft (XR);
            for (int i = 0; i < T; ++i)
            {
                z[(size_t) i] = zL[(size_t) i];
                z[(size_t) (T + i)] = zR[(size_t) i];
            }
            for (int i = 0; i < nVar; ++i) uDual[(size_t) i] += sol[(size_t) i] - z[(size_t) i];
        }
        for (int i = 0; i < nVar; ++i) sol[(size_t) i] = rhs[(size_t) i] + rho * (z[(size_t) i] - uDual[(size_t) i]);
        solveCholeskyFactor (A, sol, nVar);

        const auto XL = dft2.rfft (sol.data(), (size_t) T);
        const auto XR = dft2.rfft (sol.data() + T, (size_t) T);
        for (int k = 0; k < H; ++k)
        {
            const cd ph = k < K2 ? std::polar (1.0, 2.0 * kPi * double (k * D) / double (N2)) : cd (0.0);
            const cd oL = k < K2 ? XL[(size_t) k] * ph : cd (0.0);
            const cd oR = k < K2 ? XR[(size_t) k] * ph : cd (0.0);
            hL[(size_t) k] = XF[(size_t) k] * oL + (1.0 - XF[(size_t) k]) * baseL[(size_t) k];
            hR[(size_t) k] = XF[(size_t) k] * oR + (1.0 - XF[(size_t) k]) * baseR[(size_t) k];
        }
    }

    PooledFit out;
    out.binHz = binHz;
    out.hL.resize ((size_t) H);
    out.hR.resize ((size_t) H);
    for (int k = 0; k < H; ++k)
    {
        const double f = double (k) * binHz;
        const double lf = 1.0 - std::clamp ((f - kLongLowHz) / (0.6 * kLongLowHz), 0.0, 1.0);
        cd vl = lf * baseL[(size_t) k] + (1.0 - lf) * hL[(size_t) k];
        cd vr = lf * baseR[(size_t) k] + (1.0 - lf) * hR[(size_t) k];
        if (std::abs (vl - vr) < 1e-9 * (1.0 + std::abs (vl) + std::abs (vr)))
            vl = vr = 0.5 * (vl + vr);
        if (f < fadeEndHz)
        {
            const double ml = std::max (std::abs (vl), 1e-9), mr = std::max (std::abs (vr), 1e-9);
            vl *= std::clamp (ml, floorFade (f), ceilFade (f)) / ml;
            vr *= std::clamp (mr, floorFade (f), ceilFade (f)) / mr;
        }
        else vl = vr = cd (1.0);
        out.hL[(size_t) k] = vl;
        out.hR[(size_t) k] = vr;
    }
    if (withSpectra)
        out.spectra = frontSpectraForDisplay (front6, longFront, fs);
    return out;
}

//------------------------------------------------------------------------------
// Covariance Vector-Field 4-Filter (2x2) Phase-Free Bayesian Eardrum-Contrast + 85 ms Precedence Solver ("CVF1").
// Breaks the 60-year Mid/Side Shuffler dipole lock & 2-speaker bass/presence coloration while keeping
// Phantom Centre (L == R) 0.00e+00 bit-exact pure integer delay and total latency unchanged (384*scale + 72*scale).
inline double onsetLagSamples (const std::vector<float>& a, const std::vector<float>& b, int scale)
{
    const size_t n0 = std::min ({ a.size(), b.size(), (size_t) (256 * scale) });
    if (n0 < 8) return 0.0;
    size_t Nfft = 512 * (size_t) scale;
    while (Nfft < 2 * n0) Nfft <<= 1;
    std::vector<cd> A (Nfft, 0.0), B (Nfft, 0.0);
    for (size_t i = 0; i < n0; ++i) { A[i] = a[i]; B[i] = b[i]; }
    fft (A, false);
    fft (B, false);
    constexpr size_t U = 8;
    const size_t Nu = Nfft * U;
    std::vector<cd> X (Nu, 0.0);
    X[0] = (B[0] * std::conj (A[0])).real();
    for (size_t k = 1; k < Nfft / 2; ++k)
    {
        const cd c = B[k] * std::conj (A[k]);
        X[k]      = c;
        X[Nu - k] = std::conj (c);
    }
    X[Nfft / 2] = 0.0;
    fft (X, true);
    const int M = 96 * scale * (int) U;
    int bestI = 0;
    double bestV = -1.0e30;
    for (int L = -M; L <= M; ++L)
    {
        const size_t idx = (size_t) ((L + (int) Nu) % (int) Nu);
        const double v = X[idx].real();
        if (v > bestV) { bestV = v; bestI = L; }
    }
    return (double) bestI / (double) U;
}

inline std::vector<float> shiftIrFractional (const std::vector<float>& x, double dSamples)
{
    if (x.empty() || std::abs (dSamples) < 1.0e-5)
        return x;
    size_t Nf = 1;
    while (Nf < 2 * x.size()) Nf <<= 1;
    std::vector<cd> X (Nf, 0.0);
    for (size_t i = 0; i < x.size(); ++i) X[i] = x[i];
    fft (X, false);
    for (size_t k = 1; k < Nf / 2; ++k)
    {
        X[k] *= std::polar (1.0, -2.0 * kPi * (double) k * dSamples / (double) Nf);
        X[Nf - k] = std::conj (X[k]);
    }
    X[Nf / 2] = 0.0;
    fft (X, true);
    std::vector<float> out (x.size());
    for (size_t i = 0; i < x.size(); ++i) out[i] = (float) X[i].real();
    return out;
}

inline std::vector<cd> minimumPhaseFromPower (const std::vector<double>& powSpec, int N)
{
    const int H = N / 2 + 1;
    std::vector<cd> cep ((size_t) N, 0.0);
    for (int k = 0; k < H; ++k)
    {
        const double lm = 0.5 * std::log (std::max (k < (int) powSpec.size() ? powSpec[(size_t) k] : 1.0, 1.0e-18));
        cep[(size_t) k] = lm;
        if (k > 0 && k < N / 2)
            cep[(size_t) (N - k)] = lm;
    }
    fft (cep, true);
    for (int n = 1; n < N / 2; ++n) cep[(size_t) n] *= 2.0;
    for (int n = N / 2 + 1; n < N; ++n) cep[(size_t) n] = 0.0;
    fft (cep, false);
    std::vector<cd> out ((size_t) H);
    for (int k = 0; k < H; ++k) out[(size_t) k] = std::exp (cep[(size_t) k]);
    return out;
}

inline PooledFit fitCvf (const std::vector<FrontResponses>& front6, const std::vector<FrontResponses>& longFront,
                         double fs, double maxBoostDb, double minGainDb, double bassEnvelopeDb,
                         int delay48k, double fadeStartHz, double fadeEndHz,
                         bool withSpectra = true, double sigmaTauUs = 28.0, bool stepAOnly = false)
{
    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int N = 16384 * scale, H = N / 2 + 1;
    const int D0 = std::max (16, delay48k) * scale;
    const int vecHalf = std::min (VectorFieldDecomposer::kBaseHalf48k * scale, D0 / 2);
    const int Deven = std::max (8 * scale, D0 - vecHalf);
    const int Llong = std::max (kFineTaps48k * scale, 2 * D0 + 256 * scale);
    const int Lb    = std::max (kFineBaseTaps48k * scale, 2 * D0 + 256 * scale);
    const double binHz = fs / double (N);

    const double ceiling  = std::pow (10.0, maxBoostDb / 20.0);
    const double floorLin = minGainDb <= -100.0 ? 0.0 : std::pow (10.0, minGainDb / 20.0);
    auto envScale = [&] (double f)
    {
        if (maxBoostDb <= 0.0) return 1.0;
        auto ramp = [f] (double a, double b)
        {
            return std::clamp ((std::log (std::max (f, 1.0)) - std::log (a)) / (std::log (b) - std::log (a)), 0.0, 1.0);
        };
        double e = maxBoostDb;
        if (bassEnvelopeDb > maxBoostDb)
        {
            const double x = std::min (ramp (kBassEnvelopeHz[0], kBassEnvelopeHz[1]), 1.0 - ramp (kBassEnvelopeHz[2], kBassEnvelopeHz[3]));
            e = std::max (e, maxBoostDb + x * (bassEnvelopeDb - maxBoostDb));
        }
        return e / maxBoostDb;
    };
    auto ceilAt  = [&] (double f) { return std::pow (ceiling, envScale (f)); };
    auto floorAt = [&] (double f) { return floorLin > 0.0 ? std::pow (floorLin, envScale (f)) : 0.0; };
    auto fadeAlpha = [&] (double f)
    {
        if (f <= fadeStartHz) return 1.0;
        if (f >= fadeEndHz)   return 0.0;
        const double x = std::clamp ((std::log (std::max (f, 1.0)) - std::log (fadeStartHz))
                                     / (std::log (fadeEndHz) - std::log (fadeStartHz)), 0.0, 1.0);
        return 0.5 * (1.0 + std::cos (kPi * x));
    };

    // 0) Align multi-sitting training responses to their mean inter-speaker geometric TOA so pooling never self-cancels >1.5 kHz
    std::vector<FrontResponses> alignedF6 = front6;
    std::vector<FrontResponses> alignedLg = longFront;
    if (front6.size() > 1)
    {
        std::vector<double> lags (front6.size(), 0.0);
        double meanLag = 0.0;
        for (size_t i = 0; i < front6.size(); ++i)
        {
            lags[i] = onsetLagSamples (front6[i].h[0], front6[i].h[3], scale);
            meanLag += lags[i];
        }
        meanLag /= double (front6.size());
        for (size_t i = 0; i < front6.size(); ++i)
        {
            const double dl = std::clamp (lags[i] - meanLag, -16.0 * (double) scale, 16.0 * (double) scale);
            if (std::abs (dl) > 1.0e-5)
            {
                alignedF6[i].h[2] = shiftIrFractional (front6[i].h[2], -dl);
                alignedF6[i].h[3] = shiftIrFractional (front6[i].h[3], -dl);
                if (i < alignedLg.size())
                {
                    alignedLg[i].h[2] = shiftIrFractional (longFront[i].h[2], -dl);
                    alignedLg[i].h[3] = shiftIrFractional (longFront[i].h[3], -dl);
                }
            }
        }
    }

    // Precompute 6 ms spectra P6, optional 80 ms / 100 ms long spectra, and frequency grids
    std::vector<std::array<std::vector<cd>, 4>> P6 (alignedF6.size());
    for (size_t i = 0; i < alignedF6.size(); ++i)
        for (size_t q = 0; q < 4; ++q)
        {
            auto& x = P6[i][q];
            x.assign ((size_t) N, 0.0);
            const auto& h = alignedF6[i].h[q];
            for (size_t n = 0; n < h.size() && n < (size_t) N; ++n) x[n] = h[n];
            fft (x, false);
            x.resize ((size_t) H);
        }

    const bool hasLong = (! stepAOnly) && (! alignedLg.empty());
    const auto Ptd  = hasLong ? windowedFrontSpectra (alignedLg, fs, N, kLongDesignMs) : std::vector<std::array<std::vector<cd>, 4>> {};
    const auto P100 = hasLong ? windowedFrontSpectra (alignedLg, fs, N, kLongGraphMs)  : P6;

    std::vector<double> rhoTau ((size_t) H), alGrid ((size_t) H), ceilGrid ((size_t) H), floorGrid ((size_t) H), spkCap ((size_t) H), XF ((size_t) H);
    std::vector<cd> phD0 ((size_t) H), phDe ((size_t) H);
    for (int k = 0; k < H; ++k)
    {
        const double fk = double (k) * binHz;
        const double w  = 2.0 * kPi * fk;
        rhoTau[(size_t) k]    = std::exp (-0.5 * std::pow (w * (sigmaTauUs * 1.0e-6), 2.0));
        alGrid[(size_t) k]    = fadeAlpha (fk);
        ceilGrid[(size_t) k]  = ceilAt (fk);
        floorGrid[(size_t) k] = floorAt (fk);
        spkCap[(size_t) k]    = std::sqrt (0.5 * (1.0 + ceilGrid[(size_t) k] * ceilGrid[(size_t) k]));
        const double fCl = std::max (fk, 1.0);
        XF[(size_t) k]   = 1.0 - std::clamp ((std::log (fCl) - std::log (kLongCrossoverHz[0])) / std::log (kLongCrossoverHz[1] / kLongCrossoverHz[0]), 0.0, 1.0);
        phD0[(size_t) k] = std::polar (1.0, -2.0 * kPi * double (k) * double (D0) / double (N));
        phDe[(size_t) k] = std::polar (1.0, -2.0 * kPi * double (k) * double (Deven) / double (N));
    }

    auto projectPair = [&] (std::vector<cd>& s1, std::vector<cd>& s2, bool isLeft)
    {
        const int kT = std::max (1, (int) std::lround (55.0 * double (N) / fs));
        for (auto* sp : { &s1, &s2 })
            if ((int) sp->size() > kT && std::abs ((*sp)[(size_t) kT]) > 1.0e-9)
            {
                const double ra = std::arg ((*sp)[(size_t) kT]);
                for (int k = 0; k < kT; ++k)
                    (*sp)[(size_t) k] = std::polar (std::abs ((*sp)[(size_t) k]), ra * double (k) / double (kT));
            }
        for (int k = 0; k < H; ++k)
        {
            const double al = alGrid[(size_t) k];
            const double capNow = 1.0 + al * (spkCap[(size_t) k] - 1.0);
            const double nrm = std::sqrt (std::norm (s1[(size_t) k]) + std::norm (s2[(size_t) k]) + 1.0e-30);
            if (nrm > capNow)
            {
                const double sc = capNow / nrm;
                s1[(size_t) k] *= sc;
                s2[(size_t) k] *= sc;
            }
            if (isLeft)
            {
                s1[(size_t) k] = al <= 0.0 ? cd (1.0) : std::polar (std::pow (std::max (std::abs (s1[(size_t) k]), 1.0e-6), al), al * std::arg (s1[(size_t) k]));
                s2[(size_t) k] *= al;
            }
            else
            {
                s1[(size_t) k] *= al;
                s2[(size_t) k] = al <= 0.0 ? cd (1.0) : std::polar (std::pow (std::max (std::abs (s2[(size_t) k]), 1.0e-6), al), al * std::arg (s2[(size_t) k]));
            }
        }
    };

    // Setup 8 kHz downsampled grid once for both columns when Step B room-tail nulling is active
    const int DEC = std::max (1, (int) std::lround (fs / 8000.0));
    const double f2 = fs / double (DEC);
    const int N2 = (N / DEC) & ~1, K2 = N2 / 2 + 1;
    const int T = Llong / DEC, D = D0 / DEC;
    const int off = (int) std::lround (3.75e-3 * f2);
    const int LnMax = std::min (N2, (int) ((kLongDesignMs + 12.0) * f2 / 1e3) + T);
    std::unique_ptr<ChirpDft> dft2Ptr;
    if (hasLong) dft2Ptr = std::make_unique<ChirpDft> ((size_t) N2);

    struct SubBand { std::vector<double> mask, w2; int len = 0; };
    std::array<SubBand, 3> sub;
    std::vector<double> w2WantDir, ridge, LP2, rem2;
    int LnDirMax = 0;
    if (hasLong)
    {
        const double bParams[3][4] = {
            { 4.2, 20.0, 0.27, 78.0 },
            { 3.5, 10.5, 0.20, 58.0 },
            { 2.5,  4.5, 0.08, 36.0 },
        };
        w2WantDir.assign ((size_t) LnMax, 0.0);
        for (int n = 0; n < LnMax; ++n)
        {
            const double tMs = (double (n) - off - D) / f2 * 1e3 - 2.5;
            const double ud = std::clamp ((5.2 - tMs) / 1.5, 0.0, 1.0);
            const double gd = ud * ud * (3.0 - 2.0 * ud);
            w2WantDir[(size_t) n] = gd * gd;
            if (gd > 1.0e-12) LnDirMax = n + 1;
        }
        LnDirMax = std::clamp (std::max (LnDirMax, D + 8), 1, LnMax);

        for (int b = 0; b < 3; ++b)
        {
            sub[(size_t) b].mask.resize ((size_t) K2);
            sub[(size_t) b].w2.assign ((size_t) LnMax, 0.0);
            for (int n = 0; n < LnMax; ++n)
            {
                const double tMs = (double (n) - off - D) / f2 * 1e3 - 2.5;
                const double ug = std::clamp ((bParams[b][3] - tMs) / 4.0, 0.0, 1.0);
                const double gate = ug * ug * (3.0 - 2.0 * ug);
                const double w = (bParams[b][2] + (1.0 - bParams[b][2]) * std::exp (-std::max (tMs - bParams[b][0], 0.0) / bParams[b][1])) * gate;
                sub[(size_t) b].w2[(size_t) n] = w * w;
                if (w > 1.0e-12) sub[(size_t) b].len = n + 1;
            }
            sub[(size_t) b].len = std::clamp (std::max (sub[(size_t) b].len, T), T, LnMax);
        }

        const int pre1ms = (int) std::lround (1.0e-3 * f2);
        ridge.resize ((size_t) T);
        for (int i = 0; i < T; ++i)
        {
            const double ttPost = std::max (i - D, 0) / f2 * 1e3;
            const double ttPre  = std::max ((D - pre1ms) - i, 0) / f2 * 1e3;
            ridge[(size_t) i] = kFineLambda * (1.0 + kLongTailRidge * ttPost / 10.0 + kLongPrePenalty * ttPre);
        }

        const double lpCut = std::min (0.46 * f2, std::max (2800.0, kLongCrossoverHz[1] * 1.12));
        LP2.resize ((size_t) K2);
        rem2.resize ((size_t) K2);
        for (int k = 0; k < K2; ++k)
        {
            const double fr2 = double (k) * f2 / double (N2);
            LP2[(size_t) k] = 1.0 - std::clamp ((fr2 - lpCut) / 400.0, 0.0, 1.0);
            const double fk = std::max (fr2, 1.0);
            const double c1  = 1.0 - std::clamp ((std::log (fk) - std::log (kLongSubSplit1Hz[0])) / std::log (kLongSubSplit1Hz[1] / kLongSubSplit1Hz[0]), 0.0, 1.0);
            const double c12 = 1.0 - std::clamp ((std::log (fk) - std::log (kLongSubSplit2Hz[0])) / std::log (kLongSubSplit2Hz[1] / kLongSubSplit2Hz[0]), 0.0, 1.0);
            sub[0].mask[(size_t) k] = c1;
            sub[1].mask[(size_t) k] = std::sqrt (std::max (c12 * c12 - c1 * c1, 0.0));
            sub[2].mask[(size_t) k] = std::sqrt (std::max (1.0 - c12 * c12, 0.0));
            const double rk = k < H ? rhoTau[(size_t) k] : 0.0;
            rem2[(size_t) k] = std::sqrt (std::max (0.0, 1.0 - rk * rk));
        }
    }

    auto solveCol = [&] (bool isLeft) -> std::pair<std::vector<cd>, std::vector<cd>>
    {
        // ---- Step A: Closed-Form Phase-Free Bayesian Eardrum-Contrast 6 ms Base ----
        std::vector<double> Rl11 ((size_t) H, 0.0), Rl22 ((size_t) H, 0.0), ipsiPow ((size_t) H, 0.0);
        std::vector<cd> Rl12 ((size_t) H, 0.0);
        std::vector<std::vector<double>> wtPerSit (P6.size(), std::vector<double> ((size_t) H, 0.0));

        for (size_t m = 0; m < P6.size(); ++m)
        {
            const auto& P = P6[m];
            const auto& hl1  = isLeft ? P[1] : P[0];
            const auto& hl2  = isLeft ? P[3] : P[2];
            const auto& href = isLeft ? P[0] : P[3];
            std::vector<double> refP ((size_t) H);
            for (int k = 0; k < H; ++k) refP[(size_t) k] = std::norm (href[(size_t) k]);
            auto refSmooth = refP;
            octaveMean (refSmooth, 1.0 / 3.0);
            for (int k = 0; k < H; ++k)
            {
                const double wt = 1.0 / (refSmooth[(size_t) k] + 1.0e-30);
                wtPerSit[m][(size_t) k] = wt;
                Rl11[(size_t) k] += wt * std::norm (hl1[(size_t) k]);
                Rl22[(size_t) k] += wt * std::norm (hl2[(size_t) k]);
                Rl12[(size_t) k] += wt * std::conj (hl1[(size_t) k]) * hl2[(size_t) k];
                ipsiPow[(size_t) k] += wt * refP[(size_t) k];
            }
        }

        // 1/24-oct fine covariance when short-only (resolves up to 5.8 ms reflections), 1/16-oct when paired with 85 ms Step B
        const double bwCov = hasLong ? (1.0 / 16.0) : (1.0 / 24.0);
        octaveMean (Rl11, bwCov);
        octaveMean (Rl22, bwCov);
        octaveMean (Rl12, bwCov);
        octaveMean (ipsiPow, 1.0 / 3.0);

        std::vector<cd> gamma ((size_t) H);
        for (int k = 0; k < H; ++k)
        {
            const double fk  = double (k) * binHz;
            const double low = 1.0 - std::clamp ((fk - 90.0) / 90.0, 0.0, 1.0);
            const double reg = (0.012 + 4.0 * low * low) * (Rl11[(size_t) k] + Rl22[(size_t) k]) + 1.0e-30;
            if (isLeft)
                gamma[(size_t) k] = -rhoTau[(size_t) k] * std::conj (Rl12[(size_t) k]) / (Rl22[(size_t) k] + reg);
            else
                gamma[(size_t) k] = -rhoTau[(size_t) k] * Rl12[(size_t) k] / (Rl11[(size_t) k] + reg);
        }

        std::vector<double> achPow ((size_t) H, 0.0);
        for (size_t m = 0; m < P6.size(); ++m)
        {
            const auto& P = P6[m];
            const auto& hw1 = isLeft ? P[0] : P[1];
            const auto& hw2 = isLeft ? P[2] : P[3];
            for (int k = 0; k < H; ++k)
            {
                const cd ew = isLeft ? (hw1[(size_t) k] + gamma[(size_t) k] * hw2[(size_t) k])
                                     : (gamma[(size_t) k] * hw1[(size_t) k] + hw2[(size_t) k]);
                achPow[(size_t) k] += wtPerSit[m][(size_t) k] * std::norm (ew);
            }
        }
        octaveMean (achPow, 1.0 / 3.0);
        std::vector<double> magCorr ((size_t) H);
        for (int k = 0; k < H; ++k)
        {
            const double ap = std::max (achPow[(size_t) k], 0.10 * ipsiPow[(size_t) k]);
            magCorr[(size_t) k] = std::clamp (ipsiPow[(size_t) k] / (ap + 1.0e-30), 0.25, 3.2);
        }
        const auto gMp = minimumPhaseFromPower (magCorr, N);
        std::vector<cd> base1 ((size_t) H), base2 ((size_t) H);
        for (int k = 0; k < H; ++k)
        {
            if (isLeft) { base1[(size_t) k] = gMp[(size_t) k]; base2[(size_t) k] = gMp[(size_t) k] * gamma[(size_t) k]; }
            else        { base1[(size_t) k] = gMp[(size_t) k] * gamma[(size_t) k]; base2[(size_t) k] = gMp[(size_t) k]; }
        }
        projectPair (base1, base2, isLeft);

        // Window base1, base2 to causal Lb = 2048*scale taps @ D0
        const int fiB = D0 / 2, foB = Lb / 4;
        for (auto* bSpec : { &base1, &base2 })
        {
            std::vector<cd> X ((size_t) N, 0.0);
            for (int k = 0; k < H; ++k) X[(size_t) k] = (*bSpec)[(size_t) k] * phD0[(size_t) k];
            X[(size_t) (N / 2)] = X[(size_t) (N / 2)].real();
            for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
            fft (X, true);
            std::vector<cd> Y ((size_t) N, 0.0);
            for (int i = 0; i < Lb; ++i)
            {
                const double w = i < fiB ? std::pow (std::sin (0.5 * kPi * i / fiB), 2.0)
                               : i >= Lb - foB ? std::pow (std::cos (0.5 * kPi * (i - (Lb - foB)) / foB), 2.0) : 1.0;
                Y[(size_t) i] = X[(size_t) i].real() * w;
            }
            fft (Y, false);
            for (int k = 0; k < H; ++k) (*bSpec)[(size_t) k] = Y[(size_t) k] * std::conj (phD0[(size_t) k]);
        }

        auto cur1 = base1, cur2 = base2;

        // ---- Step B: 85 ms 3-Band Time-Frequency Precedence + Bayesian Decoherence Cholesky + ADMM ----
        if (hasLong && dft2Ptr != nullptr)
        {
            const auto& dft2 = *dft2Ptr;
            const size_t Msit = Ptd.size();
            std::vector<std::vector<cd>> Tcompat (Msit, std::vector<cd> ((size_t) H));
            std::vector<std::vector<double>> wsPerSit (Msit, std::vector<double> ((size_t) K2));
            for (size_t m = 0; m < Msit; ++m)
            {
                const auto& Ps = P6[m];
                const auto& hw1s = isLeft ? Ps[0] : Ps[1];
                const auto& hw2s = isLeft ? Ps[2] : Ps[3];
                std::vector<double> eSpec ((size_t) H);
                for (int k = 0; k < H; ++k)
                {
                    Tcompat[m][(size_t) k] = hw1s[(size_t) k] * base1[(size_t) k] + hw2s[(size_t) k] * base2[(size_t) k];
                    eSpec[(size_t) k] = std::norm (Tcompat[m][(size_t) k]);
                }
                octaveMean (eSpec, 1.0 / 3.0);
                for (int k = 0; k < K2; ++k)
                    wsPerSit[m][(size_t) k] = (k < H ? 1.0 / std::sqrt (eSpec[(size_t) k] + 1.0e-30) : 0.0) * LP2[(size_t) k];
            }

            // Precompute base1, base2 IRs on the 8 kHz N2 grid (note: f2 = fs/DEC => k * f2 / N2 == k * fs / (DEC*N2) ~ k * binHz)
            auto interpToK2 = [&] (const std::vector<cd>& srcH, std::vector<cd>& dstK2WithDelay)
            {
                dstK2WithDelay.resize ((size_t) K2);
                for (int k = 0; k < K2; ++k)
                {
                    const double b = (double (k) * f2 / double (N2)) / binHz;
                    const int b0 = std::clamp ((int) b, 0, H - 2);
                    const double fb = std::clamp (b - double (b0), 0.0, 1.0);
                    const cd val = (1.0 - fb) * srcH[(size_t) b0] + fb * srcH[(size_t) (b0 + 1)];
                    dstK2WithDelay[(size_t) k] = val * std::polar (1.0, -2.0 * kPi * double (k * D) / double (N2));
                }
            };
            std::vector<cd> b1Spec2, b2Spec2;
            interpToK2 (base1, b1Spec2);
            interpToK2 (base2, b2Spec2);
            auto b1Ir = dft2.irfft (b1Spec2), b2Ir = dft2.irfft (b2Spec2);
            b1Ir.resize ((size_t) T); b2Ir.resize ((size_t) T);

            const int nVar = 2 * T;
            std::vector<double> A ((size_t) nVar * (size_t) nVar, 0.0), rhs ((size_t) nVar, 0.0), qDiag ((size_t) LnMax, 0.0);

            // Single exact quadratic build (weights use Tcompat which is fixed across Step B!)
            const size_t nLeak = 2 * Msit;
            std::vector<std::vector<cd>> leakU (nLeak, std::vector<cd> ((size_t) K2, 0.0)), leakV (nLeak, std::vector<cd> ((size_t) K2, 0.0));
            std::vector<std::vector<cd>> wantU (Msit,  std::vector<cd> ((size_t) K2, 0.0)), wantV (Msit,  std::vector<cd> ((size_t) K2, 0.0)), wantY (Msit, std::vector<cd> ((size_t) K2, 0.0));
            const double wfScale = std::sqrt (0.75);

            for (size_t m = 0; m < Msit; ++m)
            {
                const auto& Pl  = Ptd[m];
                const auto& hw1 = isLeft ? Pl[0] : Pl[1];
                const auto& hw2 = isLeft ? Pl[2] : Pl[3];
                const auto& hl1 = isLeft ? Pl[1] : Pl[0];
                const auto& hl2 = isLeft ? Pl[3] : Pl[2];
                for (int k = 0; k < K2; ++k)
                {
                    const double b = (double (k) * f2 / double (N2)) / binHz;
                    const int b0 = std::clamp ((int) b, 0, H - 2);
                    const double fb = std::clamp (b - double (b0), 0.0, 1.0);
                    auto at = [b0, fb] (const std::vector<cd>& v) { return (1.0 - fb) * v[(size_t) b0] + fb * v[(size_t) (b0 + 1)]; };

                    const double ws = wsPerSit[m][(size_t) k];
                    const double rk = (1.0 - fb) * rhoTau[(size_t) b0] + fb * rhoTau[(size_t) (b0 + 1)];
                    const double rm = rem2[(size_t) k];
                    const cd l1 = at (hl1) * ws, l2 = at (hl2) * ws;
                    if (isLeft)
                    {
                        leakU[2 * m][(size_t) k]     = l1 * rk; leakV[2 * m][(size_t) k]     = l2;
                        leakU[2 * m + 1][(size_t) k] = l1 * rm; leakV[2 * m + 1][(size_t) k] = 0.0;
                    }
                    else
                    {
                        leakU[2 * m][(size_t) k]     = l1;      leakV[2 * m][(size_t) k]     = l2 * rk;
                        leakU[2 * m + 1][(size_t) k] = 0.0;     leakV[2 * m + 1][(size_t) k] = l2 * rm;
                    }
                    const double wf = wfScale * ws;
                    wantU[m][(size_t) k] = at (hw1) * wf;
                    wantV[m][(size_t) k] = at (hw2) * wf;
                    wantY[m][(size_t) k] = at (Tcompat[m]) * wf;
                }
            }

            auto accumulateToeplitz = [&] (const std::vector<std::vector<double>>& urList,
                                           const std::vector<std::vector<double>>& vrList,
                                           const std::vector<double>& w2Vec, int Ln)
            {
                const size_t E = urList.size();
                const int maxLag = std::min (T, Ln);
                auto dotW = [&] (int i, int d)
                {
                    const int lim = Ln - i;
                    if (d >= lim) return 0.0;
                    const double* __restrict wp = w2Vec.data() + i;
                    const double* __restrict qp = qDiag.data();
                    double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0, s5 = 0.0, s6 = 0.0, s7 = 0.0;
                    int k = d;
                    for (; k + 7 < lim; k += 8)
                    {
                        s0 += wp[k]     * qp[k];     s1 += wp[k + 1] * qp[k + 1];
                        s2 += wp[k + 2] * qp[k + 2]; s3 += wp[k + 3] * qp[k + 3];
                        s4 += wp[k + 4] * qp[k + 4]; s5 += wp[k + 5] * qp[k + 5];
                        s6 += wp[k + 6] * qp[k + 6]; s7 += wp[k + 7] * qp[k + 7];
                    }
                    double s = ((s0 + s1) + (s2 + s3)) + ((s4 + s5) + (s6 + s7));
                    for (; k < lim; ++k) s += wp[k] * qp[k];
                    return s;
                };
                auto addSym = [&] (const std::vector<std::vector<double>>& X, int offR)
                {
                    for (int d = 0; d < maxLag; ++d)
                    {
                        std::fill (qDiag.begin() + d, qDiag.begin() + Ln, 0.0);
                        for (size_t e = 0; e < E; ++e)
                        {
                            if (X[e].empty()) continue;
                            const double* __restrict xp = X[e].data();
                            double* __restrict qp = qDiag.data();
                            for (int k = d; k < Ln; ++k) qp[k] += xp[k] * xp[k - d];
                        }
                        const int maxI = std::min (T - d, Ln - d);
                        for (int i = 0; i < maxI; ++i)
                        {
                            const double s = dotW (i, d);
                            A[(size_t) (offR + i) * (size_t) nVar + (size_t) (offR + i + d)] += s;
                            if (d > 0) A[(size_t) (offR + i + d) * (size_t) nVar + (size_t) (offR + i)] += s;
                        }
                    }
                };
                addSym (urList, 0);
                addSym (vrList, T);

                for (int d = 0; d < maxLag; ++d)
                {
                    std::fill (qDiag.begin() + d, qDiag.begin() + Ln, 0.0);
                    for (size_t e = 0; e < E; ++e)
                    {
                        if (urList[e].empty() || vrList[e].empty()) continue;
                        const double* __restrict up = urList[e].data(), * __restrict vp = vrList[e].data();
                        double* __restrict qp = qDiag.data();
                        for (int k = d; k < Ln; ++k) qp[k] += up[k] * vp[k - d];
                    }
                    const int maxI = std::min (T - d, Ln - d);
                    for (int i = 0; i < maxI; ++i)
                    {
                        const double s = dotW (i, d);
                        A[(size_t) i * (size_t) nVar + (size_t) (T + i + d)] += s;
                        A[(size_t) (T + i + d) * (size_t) nVar + (size_t) i] += s;
                    }
                }
                for (int d = 1; d < maxLag; ++d)
                {
                    std::fill (qDiag.begin() + d, qDiag.begin() + Ln, 0.0);
                    for (size_t e = 0; e < E; ++e)
                    {
                        if (urList[e].empty() || vrList[e].empty()) continue;
                        const double* __restrict up = urList[e].data(), * __restrict vp = vrList[e].data();
                        double* __restrict qp = qDiag.data();
                        for (int k = d; k < Ln; ++k) qp[k] += vp[k] * up[k - d];
                    }
                    const int maxJ = std::min (T - d, Ln - d);
                    for (int j = 0; j < maxJ; ++j)
                    {
                        const double s = dotW (j, d);
                        A[(size_t) (j + d) * (size_t) nVar + (size_t) (T + j)] += s;
                        A[(size_t) (T + j) * (size_t) nVar + (size_t) (j + d)] += s;
                    }
                }
            };

            std::vector<cd> shU ((size_t) K2), shV ((size_t) K2), shY ((size_t) K2);
            for (int b = 0; b < 3; ++b)
            {
                const int Ln = sub[(size_t) b].len;
                const auto& mk = sub[(size_t) b].mask;

                // 1. Leak rows over full room window Ln (target == 0)
                std::vector<std::vector<double>> urLeak (nLeak), vrLeak (nLeak);
                for (size_t r = 0; r < nLeak; ++r)
                {
                    bool hasU = false, hasV = false;
                    for (int k = 0; k < K2; ++k)
                    {
                        shU[(size_t) k] = leakU[r][(size_t) k] * mk[(size_t) k];
                        shV[(size_t) k] = leakV[r][(size_t) k] * mk[(size_t) k];
                        if (std::norm (shU[(size_t) k]) > 1.0e-30) hasU = true;
                        if (std::norm (shV[(size_t) k]) > 1.0e-30) hasV = true;
                    }
                    if (hasU)
                    {
                        const auto uu = dft2.irfft (shU);
                        urLeak[r].resize ((size_t) Ln);
                        for (int n = 0; n < Ln; ++n) urLeak[r][(size_t) n] = uu[(size_t) ((n - off + N2) % N2)];
                    }
                    if (hasV)
                    {
                        const auto vv = dft2.irfft (shV);
                        vrLeak[r].resize ((size_t) Ln);
                        for (int n = 0; n < Ln; ++n) vrLeak[r][(size_t) n] = vv[(size_t) ((n - off + N2) % N2)];
                    }
                }
                accumulateToeplitz (urLeak, vrLeak, sub[(size_t) b].w2, Ln);

                // 2. Direct-gated (0..5.2 ms) wanted-ear fidelity rows over short window LnDir (4.5x faster!)
                const int LnDir = std::min (Ln, LnDirMax);
                std::vector<std::vector<double>> urWant (Msit), vrWant (Msit);
                for (size_t m = 0; m < Msit; ++m)
                {
                    for (int k = 0; k < K2; ++k)
                    {
                        shU[(size_t) k] = wantU[m][(size_t) k] * mk[(size_t) k];
                        shV[(size_t) k] = wantV[m][(size_t) k] * mk[(size_t) k];
                        shY[(size_t) k] = wantY[m][(size_t) k] * mk[(size_t) k];
                    }
                    const auto uu = dft2.irfft (shU), vv = dft2.irfft (shV), yy = dft2.irfft (shY);
                    urWant[m].resize ((size_t) LnDir);
                    vrWant[m].resize ((size_t) LnDir);
                    std::vector<double> yw ((size_t) LnDir);
                    for (int n = 0; n < LnDir; ++n)
                    {
                        urWant[m][(size_t) n] = uu[(size_t) ((n - off + N2) % N2)];
                        vrWant[m][(size_t) n] = vv[(size_t) ((n - off + N2) % N2)];
                        yw[(size_t) n]        = yy[(size_t) ((n - (off + D) + 2 * N2) % N2)] * w2WantDir[(size_t) n];
                    }
                    const int maxJ = std::min (T, LnDir);
                    for (int j = 0; j < maxJ; ++j)
                    {
                        double su = 0.0, sv = 0.0;
                        for (int n = j; n < LnDir; ++n)
                        {
                            su += urWant[m][(size_t) (n - j)] * yw[(size_t) n];
                            sv += vrWant[m][(size_t) (n - j)] * yw[(size_t) n];
                        }
                        rhs[(size_t) j]       += su;
                        rhs[(size_t) (T + j)] += sv;
                    }
                }
                accumulateToeplitz (urWant, vrWant, w2WantDir, LnDir);
            }

            double tr = 0.0;
            for (int i = 0; i < nVar; ++i) tr += A[(size_t) i * (size_t) nVar + (size_t) i];
            const double eMean = std::max (tr / double (nVar), 1.0e-30);
            const double rhoAdmm = kLongAdmmRho * eMean;
            for (int j = 0; j < T; ++j)
            {
                const double rg = ridge[(size_t) j] * eMean;
                A[(size_t) j * (size_t) nVar + (size_t) j]             += rg + rhoAdmm;
                A[(size_t) (T + j) * (size_t) nVar + (size_t) (T + j)] += rg + rhoAdmm;
                rhs[(size_t) j]       += rg * b1Ir[(size_t) j];
                rhs[(size_t) (T + j)] += rg * b2Ir[(size_t) j];
            }

            if (factorCholesky (A, nVar))
            {
                std::vector<double> sol ((size_t) nVar, 0.0), z1 ((size_t) T, 0.0), z2 ((size_t) T, 0.0), u1 ((size_t) T, 0.0), u2 ((size_t) T, 0.0), vc ((size_t) nVar, 0.0);
                auto upsampleBlend = [&] (const std::vector<cd>& S1, const std::vector<cd>& S2, std::vector<cd>& out1, std::vector<cd>& out2)
                {
                    out1.resize ((size_t) H);
                    out2.resize ((size_t) H);
                    auto stripPh = [&] (const std::vector<cd>& S)
                    {
                        std::vector<cd> sp ((size_t) K2);
                        for (int k = 0; k < K2; ++k)
                            sp[(size_t) k] = S[(size_t) k] * std::polar (1.0, 2.0 * kPi * double (k * D) / double (N2));
                        return sp;
                    };
                    const auto U1 = stripPh (S1), U2 = stripPh (S2);
                    const double df2 = f2 / double (N2);
                    for (int k = 0; k < H; ++k)
                    {
                        const double xfk = XF[(size_t) k];
                        if (xfk <= 0.0)
                        {
                            out1[(size_t) k] = base1[(size_t) k];
                            out2[(size_t) k] = base2[(size_t) k];
                            continue;
                        }
                        const double b = (double (k) * binHz) / df2;
                        const int b0 = std::clamp ((int) b, 0, K2 - 2);
                        const double fb = std::clamp (b - double (b0), 0.0, 1.0);
                        const cd v1 = (1.0 - fb) * U1[(size_t) b0] + fb * U1[(size_t) (b0 + 1)];
                        const cd v2 = (1.0 - fb) * U2[(size_t) b0] + fb * U2[(size_t) (b0 + 1)];
                        out1[(size_t) k] = xfk * v1 + (1.0 - xfk) * base1[(size_t) k];
                        out2[(size_t) k] = xfk * v2 + (1.0 - xfk) * base2[(size_t) k];
                    }
                };

                for (int ait = 0; ait < 8; ++ait)
                {
                    for (int j = 0; j < T; ++j)
                    {
                        sol[(size_t) j]       = rhs[(size_t) j]       + rhoAdmm * (ait == 0 ? b1Ir[(size_t) j] : (z1[(size_t) j] - u1[(size_t) j]));
                        sol[(size_t) (T + j)] = rhs[(size_t) (T + j)] + rhoAdmm * (ait == 0 ? b2Ir[(size_t) j] : (z2[(size_t) j] - u2[(size_t) j]));
                    }
                    solveCholeskyFactor (A, sol, nVar);
                    for (int j = 0; j < T; ++j)
                    {
                        vc[(size_t) j]       = sol[(size_t) j]       + u1[(size_t) j];
                        vc[(size_t) (T + j)] = sol[(size_t) (T + j)] + u2[(size_t) j];
                    }
                    const auto S1 = dft2.rfft (vc.data(), (size_t) T);
                    const auto S2 = dft2.rfft (vc.data() + T, (size_t) T);
                    std::vector<cd> f1, f2s;
                    upsampleBlend (S1, S2, f1, f2s);
                    projectPair (f1, f2s, isLeft);
                    std::vector<cd> F1k2, F2k2;
                    interpToK2 (f1, F1k2);
                    interpToK2 (f2s, F2k2);
                    const auto ir1 = dft2.irfft (F1k2), ir2 = dft2.irfft (F2k2);
                    for (int j = 0; j < T; ++j)
                    {
                        z1[(size_t) j] = ir1[(size_t) j];
                        z2[(size_t) j] = ir2[(size_t) j];
                        u1[(size_t) j] += sol[(size_t) j]       - z1[(size_t) j];
                        u2[(size_t) j] += sol[(size_t) (T + j)] - z2[(size_t) j];
                    }
                }
                const auto S1 = dft2.rfft (sol.data(), (size_t) T);
                const auto S2 = dft2.rfft (sol.data() + T, (size_t) T);
                upsampleBlend (S1, S2, cur1, cur2);
                projectPair (cur1, cur2, isLeft);
            }
        }

        // ---- Step C: Exact Crosstalk-Invariant Post-Timbre Minimum-Phase Normalization ----
        // Scales BOTH speakers of this virtual source by the SAME smooth 1/3-octave minimum-phase scalar g_eq(f):
        // cancels out of El/Ew identically (0.00 dB crosstalk loss!) while bringing stereo wanted-ear timbre to ~0.0 dB!
        {
            std::vector<double> wantP ((size_t) H, 0.0), refP ((size_t) H, 0.0);
            for (const auto& Pe : P100)
            {
                const auto& hw1  = isLeft ? Pe[0] : Pe[1];
                const auto& hw2  = isLeft ? Pe[2] : Pe[3];
                const auto& href = isLeft ? Pe[0] : Pe[3];
                std::vector<double> rp ((size_t) H);
                for (int k = 0; k < H; ++k) rp[(size_t) k] = std::norm (href[(size_t) k]);
                auto rpSm = rp;
                octaveMean (rpSm, 1.0 / 3.0);
                for (int k = 0; k < H; ++k)
                {
                    const double wt = 1.0 / (rpSm[(size_t) k] + 1.0e-30);
                    wantP[(size_t) k] += wt * std::norm (hw1[(size_t) k] * cur1[(size_t) k] + hw2[(size_t) k] * cur2[(size_t) k]);
                    refP[(size_t) k]  += wt * rp[(size_t) k];
                }
            }
            octaveMean (wantP, 1.0 / 3.0);
            octaveMean (refP,  1.0 / 3.0);
            std::vector<double> ratioP ((size_t) H);
            for (int k = 0; k < H; ++k)
            {
                const double fk  = double (k) * binHz;
                const double loM = std::clamp ((fk - 45.0) / 45.0, 0.0, 1.0);
                const double act = loM * alGrid[(size_t) k];
                const double rawR = std::clamp (refP[(size_t) k] / (wantP[(size_t) k] + 1.0e-30), 0.35, 2.5);
                ratioP[(size_t) k] = 1.0 + act * (rawR - 1.0);
            }
            const auto gEq = minimumPhaseFromPower (ratioP, N);
            for (int k = 0; k < H; ++k)
            {
                cur1[(size_t) k] *= gEq[(size_t) k];
                cur2[(size_t) k] *= gEq[(size_t) k];
            }
            projectPair (cur1, cur2, isLeft);
        }

        return { std::move (cur1), std::move (cur2) };
    };

    auto [W_LL, W_RL] = solveCol (true);
    auto [W_LR, W_RR] = solveCol (false);

    // Exact bit-identical mirror-symmetry snap when left/right plant is symmetric
    for (int k = 0; k < H; ++k)
    {
        if (std::abs (W_LL[(size_t) k] - W_RR[(size_t) k]) < 1.0e-8 * (1.0 + std::abs (W_LL[(size_t) k]))
            && std::abs (W_RL[(size_t) k] - W_LR[(size_t) k]) < 1.0e-8 * (1.0 + std::abs (W_RL[(size_t) k])))
        {
            W_LL[(size_t) k] = W_RR[(size_t) k] = 0.5 * (W_LL[(size_t) k] + W_RR[(size_t) k]);
            W_RL[(size_t) k] = W_LR[(size_t) k] = 0.5 * (W_RL[(size_t) k] + W_LR[(size_t) k]);
        }
    }

    // ---- Step D: Odd (Hd @ D0=384, strictly inside [-env, +env]) + Coupled Even (He @ Deven=352) Parameterization ----
    std::vector<double> ceilF ((size_t) H), floorF ((size_t) H);
    for (int k = 0; k < H; ++k)
    {
        const double al = alGrid[(size_t) k];
        ceilF[(size_t) k]  = std::pow (ceilGrid[(size_t) k], al);
        floorF[(size_t) k] = (al <= 0.0 || floorLin <= 0.0) ? (al <= 0.0 ? 1.0 : 0.0) : std::pow (floorGrid[(size_t) k], al);
    }

    auto realiseOdd = [&] (const std::vector<cd>& hdIn)
    {
        std::vector<cd> s = hdIn;
        for (int k = 0; k < H; ++k)
        {
            if (alGrid[(size_t) k] <= 0.0) { s[(size_t) k] = cd (1.0); continue; }
            const double m = std::max (std::abs (s[(size_t) k]), 1.0e-9);
            s[(size_t) k] *= std::clamp (m, floorF[(size_t) k], ceilF[(size_t) k]) / m;
        }
        const int fi = D0 / 2, fo = Llong / 8;
        auto winO = [fi, fo, Llong] (int i)
        {
            if (i < fi)           return std::pow (std::sin (0.5 * kPi * i / fi), 2.0);
            if (i >= Llong - fo)  return std::pow (std::cos (0.5 * kPi * (i - (Llong - fo)) / fo), 2.0);
            return 1.0;
        };
        std::vector<cd> X ((size_t) N, 0.0);
        for (int k = 0; k < H; ++k) X[(size_t) k] = s[(size_t) k] * phD0[(size_t) k];
        X[(size_t) (N / 2)] = X[(size_t) (N / 2)].real();
        for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
        fft (X, true);
        std::vector<double> ir ((size_t) Llong);
        for (int i = 0; i < Llong; ++i) ir[(size_t) i] = X[(size_t) i].real() * winO (i);

        for (int pass = 0; pass < 14; ++pass)
        {
            X.assign ((size_t) N, 0.0);
            for (int i = 0; i < Llong; ++i) X[(size_t) i] = ir[(size_t) i];
            fft (X, false);
            bool outside = false;
            for (int k = 1; k < H && ! outside; ++k)
            {
                const cd Fk = X[(size_t) k] * std::conj (phD0[(size_t) k]);
                const double mf = std::abs (Fk);
                const double cf = std::clamp (mf, floorF[(size_t) k], ceilF[(size_t) k]);
                if (std::abs (db (mf) - db (cf)) > 0.11) outside = true;
            }
            if (! outside)
            {
                std::vector<cd> out ((size_t) H);
                for (int k = 0; k < H; ++k)
                    out[(size_t) k] = alGrid[(size_t) k] <= 0.0 ? cd (1.0) : X[(size_t) k] * std::conj (phD0[(size_t) k]);
                return out;
            }
            for (int k = 0; k < H; ++k)
            {
                cd Fk = X[(size_t) k] * std::conj (phD0[(size_t) k]);
                if (alGrid[(size_t) k] <= 0.0) Fk = cd (1.0);
                else
                {
                    const double mf = std::abs (Fk);
                    const double cf = std::clamp (mf, floorF[(size_t) k], ceilF[(size_t) k]);
                    if (mf > 1.0e-12 && cf != mf) Fk *= (cf / mf) * std::sqrt (cf / mf);
                    else if (mf <= 1.0e-12)       Fk = cd (cf, 0.0);
                }
                X[(size_t) k] = Fk * phD0[(size_t) k];
            }
            X[(size_t) (N / 2)] = X[(size_t) (N / 2)].real();
            for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
            fft (X, true);
            for (int i = 0; i < Llong; ++i) ir[(size_t) i] = X[(size_t) i].real() * winO (i);
        }
        X.assign ((size_t) N, 0.0);
        for (int i = 0; i < Llong; ++i) X[(size_t) i] = ir[(size_t) i];
        fft (X, false);
        std::vector<cd> out ((size_t) H);
        for (int k = 0; k < H; ++k)
            out[(size_t) k] = alGrid[(size_t) k] <= 0.0 ? cd (1.0) : X[(size_t) k] * std::conj (phD0[(size_t) k]);
        return out;
    };

    std::vector<cd> hdRawL ((size_t) H), hdRawR ((size_t) H);
    for (int k = 0; k < H; ++k)
    {
        hdRawL[(size_t) k] = W_LL[(size_t) k] - W_LR[(size_t) k];
        hdRawR[(size_t) k] = W_RR[(size_t) k] - W_RL[(size_t) k];
        if (std::abs (hdRawL[(size_t) k] - hdRawR[(size_t) k]) < 1.0e-9 * (1.0 + std::abs (hdRawL[(size_t) k])))
            hdRawL[(size_t) k] = hdRawR[(size_t) k] = 0.5 * (hdRawL[(size_t) k] + hdRawR[(size_t) k]);
    }
    auto HdLf = realiseOdd (hdRawL);
    auto HdRf = realiseOdd (hdRawR);

    // Re-couple Even filters (He_L, He_R) against clamped (Hd_L_f, Hd_R_f) to preserve exact cancellation ratios gamma_L, gamma_R!
    std::vector<cd> heRawL ((size_t) H, 0.0), heRawR ((size_t) H, 0.0);
    for (int k = 0; k < H; ++k)
    {
        const double al = alGrid[(size_t) k];
        if (al <= 0.0)
        {
            HdLf[(size_t) k]   = HdRf[(size_t) k]   = cd (1.0);
            heRawL[(size_t) k] = heRawR[(size_t) k] = cd (0.0);
            continue;
        }
        const cd gamL = std::abs (W_LL[(size_t) k]) > 1.0e-4 ? (W_RL[(size_t) k] / W_LL[(size_t) k]) : cd (0.0);
        const cd gamR = std::abs (W_RR[(size_t) k]) > 1.0e-4 ? (W_LR[(size_t) k] / W_RR[(size_t) k]) : cd (0.0);
        const cd detG = 1.0 - gamL * gamR;
        cd wLLc, wRRc;
        if (std::abs (detG) > 0.18)
        {
            wLLc = (HdLf[(size_t) k] + gamR * HdRf[(size_t) k]) / detG;
            wRRc = (HdRf[(size_t) k] + gamL * HdLf[(size_t) k]) / detG;
        }
        else
        {
            wLLc = 0.5 * (W_LL[(size_t) k] + W_LR[(size_t) k] + HdLf[(size_t) k]);
            wRRc = 0.5 * (W_RL[(size_t) k] + W_RR[(size_t) k] + HdRf[(size_t) k]);
        }
        cd wRLc = wRRc - HdRf[(size_t) k];
        cd wLRc = wLLc - HdLf[(size_t) k];

        const double capNow = 1.0 + al * (spkCap[(size_t) k] - 1.0);
        const double nL = std::sqrt (std::norm (wLLc) + std::norm (wRLc) + 1.0e-30);
        if (nL > capNow) { wLLc *= capNow / nL; wRLc *= capNow / nL; }
        const double nR = std::sqrt (std::norm (wLRc) + std::norm (wRRc) + 1.0e-30);
        if (nR > capNow) { wLRc *= capNow / nR; wRRc *= capNow / nR; }

        heRawL[(size_t) k] = (wLLc + wLRc - 1.0) * al;
        heRawR[(size_t) k] = (wRLc + wRRc - 1.0) * al;
        if (std::abs (heRawL[(size_t) k] - heRawR[(size_t) k]) < 1.0e-9 * (1.0 + std::abs (heRawL[(size_t) k])))
            heRawL[(size_t) k] = heRawR[(size_t) k] = 0.5 * (heRawL[(size_t) k] + heRawR[(size_t) k]);
    }

    auto realiseEven = [&] (const std::vector<cd>& heIn)
    {
        std::vector<cd> X ((size_t) N, 0.0);
        for (int k = 0; k < H; ++k) X[(size_t) k] = heIn[(size_t) k] * phDe[(size_t) k];
        X[(size_t) (N / 2)] = X[(size_t) (N / 2)].real();
        for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
        fft (X, true);
        const int fi = Deven / 2, fo = Llong / 8;
        std::vector<cd> Y ((size_t) N, 0.0);
        for (int i = 0; i < Llong; ++i)
        {
            const double w = i < fi ? std::pow (std::sin (0.5 * kPi * i / fi), 2.0)
                           : i >= Llong - fo ? std::pow (std::cos (0.5 * kPi * (i - (Llong - fo)) / fo), 2.0) : 1.0;
            Y[(size_t) i] = X[(size_t) i].real() * w;
        }
        fft (Y, false);
        std::vector<cd> out ((size_t) H);
        for (int k = 0; k < H; ++k)
            out[(size_t) k] = alGrid[(size_t) k] <= 0.0 ? cd (0.0) : Y[(size_t) k] * std::conj (phDe[(size_t) k]);
        return out;
    };

    PooledFit out;
    out.binHz = binHz;
    out.hL    = std::move (HdLf);
    out.hR    = std::move (HdRf);
    out.heL   = realiseEven (heRawL);
    out.heR   = realiseEven (heRawR);
    if (withSpectra)
        out.spectra = frontSpectraForDisplay (front6, longFront, fs);
    return out;
}

inline PooledFit precomputeDefaultFine (const std::vector<FrontResponses>& front6,
                                        const std::vector<FrontResponses>& longFront, double fs)
{
    return fitCvf (front6, longFront, fs, 6.0, -6.0, 12.0, 384, 3500.0, 6000.0, false, 28.0);
}

inline PooledFit precomputeOffCenterFine (const std::vector<FrontResponses>& front6,
                                          const std::vector<FrontResponses>& longFront, double fs)
{
    return fitCvf (front6, longFront, fs, 6.0, -6.0, 12.0, 384, 5500.0, 8500.0, false, 12.0);
}

inline Result design (const Params& p)
{
    Result res;
    int scale = 1;
    while (p.sampleRate > 48000.0 * scale * 1.5) scale *= 2;

    const bool can2x2 = p.perEar && p.headModel == kMeasuredOriginalIndex && p.angleSpreadDeg <= 0.0
                      && p.measured != nullptr && p.measured->ownEars && p.measured->perEar && p.measured->subjects.size() > 1
                      && ! p.measured->front.empty() && p.amount >= 1.0;
    const bool fine = p.finePerEar && can2x2;
    const bool direct2x2 = p.direct2x2 && ! fine && can2x2;
    const bool pooledMode = fine || direct2x2;
    const int N = (pooledMode ? 16384 : 8192) * scale;
    const int D = std::max (16, p.delay48k) * scale;
    // FIR length: 4096*scale for room-tail mode 3, 2048*scale for direct 2x2 modes 0-2, 1024*scale for legacy 1D fallback.
    const bool exact = p.exactSpot && ! pooledMode && p.measured != nullptr && p.measured->ownEars;
    const int L = std::max ((fine ? kFineTaps48k : (direct2x2 ? kFineBaseTaps48k : (exact ? kExactSpotTaps48k : 1024))) * scale, 2 * D + 256 * scale);
    const double fs = p.sampleRate;
    const double ceiling = std::pow (10.0, p.maxBoostDb / 20.0);
    const double floorLin = p.minGainDb <= -100.0 ? 0.0 : std::pow (10.0, p.minGainDb / 20.0);
    // the envelope at f (as a multiple of the set one, in dB): as set, except BACCH style narrows it
    // above kExactSpotTaperHz and Params::bassEnvelopeDb widens it in the bass (log-linear in dB)
    auto envScale = [&] (double f)
    {
        auto ramp = [f] (double a, double b)   // 0 below a, 1 above b
        {
            return std::clamp ((std::log (std::max (f, 1.0)) - std::log (a)) / (std::log (b) - std::log (a)), 0.0, 1.0);
        };
        if (p.maxBoostDb <= 0.0) return 1.0;   // no ceiling above 0 dB to scale (and no division by zero)
        double e = p.maxBoostDb;
        if (exact && p.maxBoostDb > kExactSpotHiDb)
            e += ramp (kExactSpotTaperHz[0], kExactSpotTaperHz[1]) * (kExactSpotHiDb - p.maxBoostDb);
        if (p.bassEnvelopeDb > p.maxBoostDb)
        {
            const double x = std::min (ramp (kBassEnvelopeHz[0], kBassEnvelopeHz[1]), 1.0 - ramp (kBassEnvelopeHz[2], kBassEnvelopeHz[3]));
            e = std::max (e, p.maxBoostDb + x * (p.bassEnvelopeDb - p.maxBoostDb));
        }
        return e / p.maxBoostDb;
    };
    auto ceilAt  = [&] (double f) { return std::pow (ceiling, envScale (f)); };
    auto floorAt = [&] (double f) { return floorLin > 0.0 ? std::pow (floorLin, envScale (f)) : 0.0; };
    const double amount = std::clamp (p.amount, 0.0, 1.0);

    const auto plants = buildPlants (p);
    res.numPlants = (int) plants.size();
    std::vector<cd> G (plants.size());
    // The HF fade only applies to multi-head fits on measured data (single sphere models keep full band).
    const bool useFade = plants.size() > 1 && plants[0].measured;

    // Fade to exact bypass across the fade band. Magnitude (in dB) and phase separately: a linear
    // complex mix of h and 1 could partially cancel when arg(h) is large and dig dips below the floor.
    auto fadeAt = [&] (cd h, double f) -> cd
    {
        if (! useFade) return h;
        const double x = std::clamp ((std::log (f + 1e-9) - std::log (p.fadeStartHz)) / (std::log (p.fadeEndHz) - std::log (p.fadeStartHz)), 0.0, 1.0);
        const double a = 0.5 * (1.0 + std::cos (kPi * x));   // 1 -> 0 across the fade band
        if (a >= 1.0) return h;
        if (a <= 0.0 || std::abs (h) < 1e-12) return 1.0;
        return std::polar (std::pow (std::abs (h), a), a * std::arg (h));
    };
    auto hdAt = [&] (double w, bool trueAmount) -> cd
    {
        for (size_t k = 0; k < plants.size(); ++k) G[k] = plantG (plants[k], p, w) * (trueAmount ? 1.0 : amount);
        return fadeAt (fitDifference (G, plants, ceilAt (w / (2.0 * kPi)), floorAt (w / (2.0 * kPi)), p.fitIterations), w / (2.0 * kPi));
    };

    // 1) raw per-bin fit
    const int Hn = N / 2 + 1;
    std::vector<cd> Hraw ((size_t) Hn), HrawR;
    if (! pooledMode)
        for (int k = 0; k < Hn; ++k)
            Hraw[(size_t) k] = hdAt (2.0 * kPi * double (k) * fs / double (N), false);

    // 1b) per ear (see kPerEarLambda): own-ear sets with per-ear data, every plant one measured position
    bool perEar = p.perEar && plants.size() > 1 && p.measured != nullptr && p.measured->ownEars
               && p.measured->perEar && amount == 1.0;
    double perEarWeight = 0.0;
    for (const auto& pl : plants)
    {
        perEar = perEar && pl.measured && pl.freqScale == 1.0 && pl.angleOffset == 0.0;
        if (pl.measured) perEarWeight += ownEarPerEarWeight (pl.subj->position);
    }
    perEar = perEar && perEarWeight > 0.0;
    const size_t K = plants.size();
    std::vector<cd> ratioX (K), ratioY (K);
    auto ratiosAt = [&] (double f)
    {
        for (size_t j = 0; j < K; ++j)
        {
            const auto& s = *plants[j].subj;
            ratioX[j] = p.measured->ratio (s.xLogMag, s.xPhase, f);
            ratioY[j] = p.measured->ratio (s.yLogMag, s.yPhase, f);
        }
    };
    PooledFit fit;
    double measuredBinHz = 0.0;   // of fit.spectra (fit.binHz can become finer below)
    std::vector<cd> HeRaw, HeRawR;
    const int vecHalf = std::min (VectorFieldDecomposer::kBaseHalf48k * scale, D / 2);
    const int Deven   = std::max (8 * scale, D - vecHalf);
    auto densify8x = [] (std::vector<cd>& h, double asymVal)
    {
        if (h.size() < 4) return;
        const size_t n = 2 * (h.size() - 1), big = 8 * n;
        std::vector<cd> t (n, 0.0), wide (big, 0.0);
        for (size_t k = 1; k < n / 2; ++k) { t[k] = h[k] - asymVal; t[n - k] = std::conj (t[k]); }
        t[0] = h[0].real() - asymVal;
        fft (t, true);
        for (size_t i = 0; i < n; ++i) wide[i < n / 2 ? i : big - n + i] = t[i].real();
        fft (wide, false);
        h.resize (big / 2 + 1);
        for (size_t k = 0; k < h.size(); ++k) h[k] = wide[k] + asymVal;
    };

    if (pooledMode)
    {
        perEar = true;
        if (fine && isDefaultFineParams (p) && ! p.measured->cachedFineHL.empty()
            && p.measured->cachedFineHR.size() == p.measured->cachedFineHL.size()
            && p.measured->cachedFineHeL.size() == p.measured->cachedFineHL.size()
            && p.measured->cachedFineHeR.size() == p.measured->cachedFineHL.size()
            && p.measured->cachedFineBinHz > 0.0)
        {
            fit.binHz = p.measured->cachedFineBinHz;
            fit.hL    = p.measured->cachedFineHL;
            fit.hR    = p.measured->cachedFineHR;
            fit.heL   = p.measured->cachedFineHeL;
            fit.heR   = p.measured->cachedFineHeR;
            fit.spectra = frontSpectraForDisplay (p.measured->front, p.measured->longFront, p.measured->gridFs);
        }
        else if (fine)
        {
            fit = fitCvf (p.measured->front, p.measured->longFront, p.measured->gridFs,
                          p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb, p.delay48k, p.fadeStartHz, p.fadeEndHz, true, 28.0);
        }
        else
        {
            fit = fitLong (p.measured->front, p.measured->longFront, p.measured->gridFs,
                           p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb, p.delay48k, p.fadeStartHz, p.fadeEndHz, true, false);
        }
        measuredBinHz = fit.binHz;
        const bool hasEvenFit = ! fit.heL.empty() && fit.heL.size() == fit.hL.size() && fit.heR.size() == fit.hR.size();
        if (std::abs (fit.binHz * double (N) / fs - 1.0) > 1e-9)
        {
            densify8x (fit.hL, 1.0);
            densify8x (fit.hR, 1.0);
            if (hasEvenFit)
            {
                densify8x (fit.heL, 0.0);
                densify8x (fit.heR, 0.0);
            }
            fit.binHz /= 8.0;
        }
        HrawR.resize ((size_t) Hn);
        if (hasEvenFit)
        {
            HeRaw.resize ((size_t) Hn);
            HeRawR.resize ((size_t) Hn);
        }
        for (int k = 0; k < Hn; ++k)
        {
            const double b = double (k) * fs / double (N) / fit.binHz;
            const size_t b0 = (size_t) (b + 1e-6);
            const double fb = std::max (0.0, b - double (b0));
            auto value = [&] (const std::vector<cd>& h, double tailVal)
            {
                return b0 + 1 < h.size() ? (1.0 - fb) * h[b0] + fb * h[b0 + 1] : cd (tailVal);
            };
            Hraw[(size_t) k]  = value (fit.hL, 1.0);
            HrawR[(size_t) k] = value (fit.hR, 1.0);
            if (hasEvenFit)
            {
                HeRaw[(size_t) k]  = value (fit.heL, 0.0);
                HeRawR[(size_t) k] = value (fit.heR, 0.0);
            }
        }
    }
    else if (perEar)
    {
        const double lambda = exact ? kExactSpotLambda : kPerEarLambda;
        HrawR.resize ((size_t) Hn);
        for (int k = 0; k < Hn; ++k)
        {
            const double f = double (k) * fs / double (N);
            // per ear only inside kPerEarBand: outside it both filters are the symmetric design itself
            // (softCap (h0) = Hraw), not the mean of the per-ear fit
            const double t = exact ? 1.0
                           : std::clamp ((f - kPerEarBand[0]) / (kPerEarBand[1] - kPerEarBand[0]), 0.0, 1.0)
                             * std::clamp ((kPerEarBand[3] - f) / (kPerEarBand[3] - kPerEarBand[2]), 0.0, 1.0);
            if (t <= 0.0) { HrawR[(size_t) k] = Hraw[(size_t) k]; continue; }
            ratiosAt (f);
            // start: the symmetric weighted least squares (fitDifference with 0 iterations, no envelope)
            cd num = 0.0; double den = 0.0;
            for (size_t j = 0; j < K; ++j)
            {
                const cd g = plantG (plants[j], p, 2.0 * kPi * f), xs = 1.0 + g, xd = 1.0 - g;
                const double s2 = std::max (std::norm (xs), 1e-6);
                num += plants[j].priority * std::conj (xd) * xs / s2;
                den += plants[j].priority * std::norm (xd) / s2;
            }
            const cd h0 = den > 1e-18 ? num / den : cd (1.0);
            cd hL = h0, hR = h0;
            for (int it = 0; it < 4; ++it)
            {
                // rows: left ear hL - x hR = 1 + x, right ear y hL - hR = -(1 + y); each weighted by
                // 1 / |wanted signal at that ear|^2 (so the residual is the crosstalk ratio)
                cd A11 = 0.0, A12 = 0.0, A22 = 0.0, r1 = 0.0, r2 = 0.0;
                for (size_t j = 0; j < K; ++j)
                {
                    const double wq = ownEarPerEarWeight (plants[j].subj->position);
                    if (wq <= 0.0) continue;
                    const cd X = ratioX[j], Y = ratioY[j];
                    const double wl = wq / (std::norm ((1.0 + X) + (hL - X * hR)) + 1e-6);
                    const double wr = wq / (std::norm ((1.0 + Y) - (Y * hL - hR)) + 1e-6);
                    A11 += wl + wr * std::norm (Y);
                    A12 += -wl * X - wr * std::conj (Y);
                    A22 += wl * std::norm (X) + wr;
                    r1 += wl * (1.0 + X) - wr * std::conj (Y) * (1.0 + Y);
                    r2 += -wl * std::conj (X) * (1.0 + X) + wr * (1.0 + Y);
                }
                const cd lam = lambda * 0.5 * (A11 + A22);   // * |hL - hR|^2
                const cd a11 = A11 + lam, a22 = A22 + lam, a12 = A12 - lam;
                const cd det = a11 * a22 - a12 * std::conj (a12);
                if (std::abs (det) < 1e-18) break;
                hL = (a22 * r1 - a12 * r2) / det;
                hR = (a11 * r2 - std::conj (a12) * r1) / det;
            }
            // fades from the symmetric design (h0) to the per-ear pair across the band edges
            const cd m = h0 + t * (0.5 * (hL + hR) - h0), q = 0.5 * (hL - hR) * t;
            Hraw[(size_t) k]  = fadeAt (softCap (m + q, ceilAt (f), floorAt (f)), f);
            HrawR[(size_t) k] = fadeAt (softCap (m - q, ceilAt (f), floorAt (f)), f);
        }
    }
    if (plants.size() > 1 && plants[0].measured && p.measured->ownEars && ! pooledMode)
    {
        // own-ear deep bass: phase tapered to 0 at 0 Hz (see kOwnEarsPhaseTaperHz)
        const int kT = std::max (1, (int) std::lround (kOwnEarsPhaseTaperHz * double (N) / fs));
        for (auto* H : { &Hraw, &HrawR })
        {
            if (H->empty()) continue;
            const double ref = std::arg ((*H)[(size_t) kT]);
            for (int k = 0; k < kT; ++k)
                (*H)[(size_t) k] = std::polar (std::abs ((*H)[(size_t) k]), ref * double (k) / double (kT));
        }
    }

    const int fadeIn = D / 2, fadeOut = L / (fine ? 8 : 4);
    auto window = [&] (int i)
    {
        if (i < fadeIn)       return std::pow (std::sin (0.5 * kPi * i / fadeIn), 2.0);
        if (i >= L - fadeOut) return std::pow (std::cos (0.5 * kPi * (i - (L - fadeOut)) / fadeOut), 2.0);
        return 1.0;
    };
    auto firFromBand = [&] (const std::vector<cd>& Hr, double fStartHz, double fEndHz)
    {
        // 2) 1/6-octave smoothing of log-magnitude and phase, then re-apply the envelope.
        std::vector<double> cl ((size_t) Hn + 1, 0.0);
        std::vector<cd> cp ((size_t) Hn + 1, 0.0);
        for (int k = 0; k < Hn; ++k)
        {
            const cd h = Hr[(size_t) k];
            cl[(size_t) k + 1] = cl[(size_t) k] + std::log (std::max (std::abs (h), 1e-9));
            cp[(size_t) k + 1] = cp[(size_t) k] + (std::abs (h) > 1e-12 ? h / std::abs (h) : cd (1.0));
        }
        const double r12 = std::pow (2.0, 0.5 * (exact ? kExactSpotOctaves : 1.0 / 6.0));   // 1/6 octave wide
        std::vector<cd> Df ((size_t) N);
        for (int k = 0; k < Hn; ++k)
        {
            const bool smooth = plants.size() > 1 && ! pooledMode;
            const int lo = smooth ? std::max (0, (int) std::floor (k / r12)) : k;
            const int hi = smooth ? std::min (Hn - 1, (int) std::ceil (k * r12)) : k;
            const double n = double (hi - lo + 1);
            cd h = std::polar (std::exp ((cl[(size_t) hi + 1] - cl[(size_t) lo]) / n), std::arg (cp[(size_t) hi + 1] - cp[(size_t) lo]));
            const double f = double (k) * fs / double (N);
            if (! pooledMode && (! useFade || f < fEndHz)) h = softCap (h, ceilAt (f), floorAt (f));
            if (useFade && f >= fEndHz) h = 1.0;
            Df[(size_t) k] = h * std::polar (1.0, -2.0 * kPi * double (k) * double (D) / double (N));
        }
        Df[(size_t) N / 2] = Df[(size_t) N / 2].real();
        for (int k = 1; k < N / 2; ++k) Df[(size_t) (N - k)] = std::conj (Df[(size_t) k]);
        fft (Df, true);
        std::vector<float> h ((size_t) L);
        for (int i = 0; i < L; ++i) h[(size_t) i] = float (Df[(size_t) i].real() * window (i));

        // 3) Envelope projection.
        const int maxPasses = pooledMode ? 36 : 24;
        const double envTol = pooledMode ? 0.12 : 0.25;
        auto fadeAlphaD = [&] (double fk)
        {
            if (! (pooledMode && useFade) || fk <= fStartHz) return 1.0;
            if (fk >= fEndHz) return 0.0;
            const double x = std::clamp ((std::log (std::max (fk, 1.0)) - std::log (fStartHz))
                                         / (std::log (fEndHz) - std::log (fStartHz)), 0.0, 1.0);
            return 0.5 * (1.0 + std::cos (kPi * x));
        };
        auto ceilProj  = [&] (double fk) { return std::pow (ceilAt (fk), fadeAlphaD (fk)); };
        auto floorProj = [&] (double fk) { return floorLin > 0.0 ? std::pow (floorAt (fk), fadeAlphaD (fk)) : 0.0; };
        for (int pass = 0; pass < maxPasses; ++pass)
        {
            std::vector<cd> X ((size_t) N, 0.0);
            for (int i = 0; i < L; ++i) X[(size_t) i] = h[(size_t) i];
            fft (X, false);
            bool outside = false;
            for (int k = 1; k < Hn && ! outside; ++k)
            {
                const double fk = double (k) * fs / double (N);
                if (! pooledMode && useFade && fk >= fEndHz) break;
                const double top = db (ceilProj (fk)) + envTol, bottom = floorLin > 0.0 ? db (floorProj (fk)) - envTol : -1e9;
                const double m = db (std::abs (X[(size_t) k]));
                outside = m > top || m < bottom;
            }
            if (! outside) break;
            for (int k = 0; k < Hn; ++k)
            {
                const double fk = double (k) * fs / double (N);
                if (! pooledMode && useFade && fk >= fEndHz) break;
                const double m = std::abs (X[(size_t) k]);
                const double c = std::clamp (m, floorProj (fk), ceilProj (fk));
                if (m > 1e-12 && c != m) X[(size_t) k] *= fine ? (c / m) * std::sqrt (c / m) : c / m;
            }
            X[(size_t) N / 2] = X[(size_t) N / 2].real();
            for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
            fft (X, true);
            for (int i = 0; i < L; ++i) h[(size_t) i] = float (X[(size_t) i].real() * window (i));
        }
        return h;
    };
    auto firFrom = [&] (const std::vector<cd>& Hr) { return firFromBand (Hr, p.fadeStartHz, p.fadeEndHz); };

    const int fadeInEven = Deven / 2;
    auto windowEven = [&] (int i)
    {
        if (i < fadeInEven)   return std::pow (std::sin (0.5 * kPi * i / fadeInEven), 2.0);
        if (i >= L - fadeOut) return std::pow (std::cos (0.5 * kPi * (i - (L - fadeOut)) / fadeOut), 2.0);
        return 1.0;
    };
    auto firEvenFrom = [&] (const std::vector<cd>& Her, double fEndHz)
    {
        std::vector<cd> Df ((size_t) N, 0.0);
        for (int k = 0; k < Hn; ++k)
        {
            const double f = double (k) * fs / double (N);
            const cd val = (useFade && f >= fEndHz) ? cd (0.0) : Her[(size_t) k];
            Df[(size_t) k] = val * std::polar (1.0, -2.0 * kPi * double (k) * double (Deven) / double (N));
        }
        Df[(size_t) (N / 2)] = Df[(size_t) (N / 2)].real();
        for (int k = 1; k < N / 2; ++k) Df[(size_t) (N - k)] = std::conj (Df[(size_t) k]);
        fft (Df, true);
        std::vector<float> h ((size_t) L);
        for (int i = 0; i < L; ++i) h[(size_t) i] = float (Df[(size_t) i].real() * windowEven (i));
        return h;
    };

    res.hs.assign ((size_t) L, 0.0f);
    res.hs[(size_t) D] = 1.0f;                      // centre: exact pure delay
    res.hd = firFrom (Hraw);
    if (perEar) res.hdR = firFrom (HrawR);
    if (! HeRaw.empty() && HeRaw.size() == (size_t) Hn && HeRawR.size() == (size_t) Hn)
    {
        res.he  = firEvenFrom (HeRaw,  p.fadeEndHz);
        res.heR = firEvenFrom (HeRawR, p.fadeEndHz);
        res.evenLatency = vecHalf;
    }
    res.latency = D;

    // Multi-pose head-tracking filter bank (delay-normalized to peak at D / Deven so convex interpolation is 100% comb-free):
    //   1. Prefer full 150 ms precomputed XTPM 4-filter pose spectra from 7-zone tracking measurements.
    //   2. Fall back seamlessly on legacy 5-position files by extracting turned-head (MyEars-2, MyEars-3) ear-shadow deltas.
    //   3. Synthesize kPoseCenterTracked (kind = 6, 6.0-9.0 kHz extended pinna band unlocked when 120 Hz head tracking locks!).
    if (pooledMode && p.measured != nullptr)
    {
        auto resamplePoseSpec = [&] (double srcBinHz, std::vector<cd> sL, std::vector<cd> sR,
                                     double tailVal, const std::vector<cd>& baseFrontL, const std::vector<cd>& baseFrontR,
                                     std::vector<cd>& dstL, std::vector<cd>& dstR)
        {
            if (std::abs (srcBinHz * double (N) / fs - 1.0) > 1e-9)
            {
                densify8x (sL, tailVal);
                densify8x (sR, tailVal);
                srcBinHz /= 8.0;
            }
            dstL.resize ((size_t) Hn);
            dstR.resize ((size_t) Hn);
            for (int k = 0; k < Hn; ++k)
            {
                const double fk = double (k) * fs / double (N);
                const double b = fk / srcBinHz;
                const size_t b0 = (size_t) (b + 1e-6);
                const double fb = std::max (0.0, b - double (b0));
                auto val = [&] (const std::vector<cd>& h) { return b0 + 1 < h.size() ? (1.0 - fb) * h[b0] + fb * h[b0 + 1] : cd (tailVal); };
                // Anchor deep modal sub-bass (<120 Hz) smoothly to the multi-sitting pooled front response
                const double wPose = fk <= 75.0 ? 0.0 : fk >= 145.0 ? 1.0 : 0.5 - 0.5 * std::cos (kPi * (fk - 75.0) / 70.0);
                dstL[(size_t) k] = (1.0 - wPose) * baseFrontL[(size_t) k] + wPose * val (sL);
                dstR[(size_t) k] = (1.0 - wPose) * baseFrontR[(size_t) k] + wPose * val (sR);
            }
        };

        if (! p.measured->cachedPoses.empty())
        {
            for (const auto& cp : p.measured->cachedPoses)
            {
                if (cp.hL.empty() || cp.hL.size() != cp.hR.size() || cp.binHz <= 0.0 || res.poseBank.size() >= 5)
                    continue;
                std::vector<cd> pHL, pHR;
                resamplePoseSpec (cp.binHz, cp.hL, cp.hR, 1.0, Hraw, HrawR, pHL, pHR);
                Result::OffCenterPoseFir pf;
                pf.kind   = cp.kind;
                pf.xCm    = cp.xCm;
                pf.zCm    = cp.zCm;
                pf.yawDeg = cp.yawDeg;
                pf.hd     = firFromBand (pHL, 5500.0, 8500.0);
                pf.hdR    = firFromBand (pHR, 5500.0, 8500.0);
                if (! res.he.empty() && cp.heL.size() == cp.hL.size() && cp.heR.size() == cp.hR.size())
                {
                    std::vector<cd> pHeL, pHeR;
                    resamplePoseSpec (cp.binHz, cp.heL, cp.heR, 0.0, HeRaw, HeRawR, pHeL, pHeR);
                    pf.he  = firEvenFrom (pHeL, 8500.0);
                    pf.heR = firEvenFrom (pHeR, 8500.0);
                }
                else if (! res.he.empty())
                {
                    pf.he  = res.he;
                    pf.heR = res.heR;
                }
                res.poseBank.push_back (std::move (pf));
            }
        }
        else if (p.measured->perEar)
        {
            // Legacy 5-position own-ear file fallback: extract head-rotation ear-shadow deltas from MyEars-2 & MyEars-3
            const MeasuredSubject* sFront = nullptr;
            for (const auto& s : p.measured->subjects)
                if (s.position == 1 || s.position == 5) { sFront = &s; break; }

            if (sFront != nullptr && ! sFront->xPhase.empty() && ! sFront->yPhase.empty())
            {
                auto phaseDiffAt = [&] (const MeasuredSubject& s, double fHz)
                {
                    const double bf = std::clamp (fHz / p.measured->gridFs * p.measured->gridN, 0.0, p.measured->gridN / 2.0 - 1.001);
                    const size_t b0 = (size_t) bf;
                    const double fb = bf - (double) b0;
                    const double px = (1.0 - fb) * s.xPhase[b0] + fb * s.xPhase[b0 + 1];
                    const double py = (1.0 - fb) * s.yPhase[b0] + fb * s.yPhase[b0 + 1];
                    return px - py;
                };
                const double baseSlope = (phaseDiffAt (*sFront, 900.0) - phaseDiffAt (*sFront, 250.0)) / (2.0 * kPi * 650.0);

                auto solve2x2 = [] (cd X, cd Y, double lam, cd& outL, cd& outR)
                {
                    cd hL = 1.0, hR = 1.0;
                    for (int it = 0; it < 3; ++it)
                    {
                        const double wl = 1.0 / (std::norm ((1.0 + X) + (hL - X * hR)) + 1e-4);
                        const double wr = 1.0 / (std::norm ((1.0 + Y) - (Y * hL - hR)) + 1e-4);
                        const cd A11 = wl + wr * std::norm (Y), A22 = wl * std::norm (X) + wr;
                        const cd A12 = -wl * X - wr * std::conj (Y);
                        const cd r1  = wl * (1.0 + X) - wr * std::conj (Y) * (1.0 + Y);
                        const cd r2  = -wl * std::conj (X) * (1.0 + X) + wr * (1.0 + Y);
                        const cd rg  = lam * 0.5 * (A11 + A22);
                        const cd a11 = A11 + rg, a22 = A22 + rg, a12 = A12 - rg;
                        const cd det = a11 * a22 - a12 * std::conj (a12);
                        if (std::abs (det) < 1e-18) break;
                        hL = (a22 * r1 - a12 * r2) / det;
                        hR = (a11 * r2 - std::conj (a12) * r1) / det;
                    }
                    outL = hL; outR = hR;
                };

                bool hasLeftYaw = false, hasRightYaw = false;
                for (const auto& s : p.measured->subjects)
                {
                    if ((s.position != 2 && s.position != 3) || s.xLogMag.empty() || s.yLogMag.empty())
                        continue;
                    const double turnSlope = (phaseDiffAt (s, 900.0) - phaseDiffAt (s, 250.0)) / (2.0 * kPi * 650.0);
                    const double diffUs = (turnSlope - baseSlope) * 1.0e6;
                    const float yawDeg = (float) std::clamp (diffUs / 19.5, -25.0, 25.0);
                    if (std::abs (yawDeg) < 2.0f)
                        continue;
                    const uint32_t kind = yawDeg < 0.0f ? 1u : 2u;
                    if ((kind == 1u && hasLeftYaw) || (kind == 2u && hasRightYaw))
                        continue;

                    std::vector<cd> pHL = Hraw, pHR = HrawR;
                    for (int k = 1; k < Hn; ++k)
                    {
                        const double fk = double (k) * fs / double (N);
                        if (fk <= 220.0 || fk >= 3500.0) continue;
                        const double wBand = (fk < 420.0 ? 0.5 - 0.5 * std::cos (kPi * (fk - 220.0) / 200.0) : 1.0)
                                           * (fk > 2500.0 ? 0.5 + 0.5 * std::cos (kPi * (fk - 2500.0) / 1000.0) : 1.0);
                        cd fL, fR, tL, tR;
                        solve2x2 (p.measured->ratio (sFront->xLogMag, sFront->xPhase, fk),
                                  p.measured->ratio (sFront->yLogMag, sFront->yPhase, fk), 0.15, fL, fR);
                        solve2x2 (p.measured->ratio (s.xLogMag, s.xPhase, fk),
                                  p.measured->ratio (s.yLogMag, s.yPhase, fk), 0.15, tL, tR);
                        auto applyDelta = [wBand] (cd base, cd turn, cd frontRef)
                        {
                            if (std::abs (frontRef) < 1e-6 || std::abs (turn) < 1e-6) return base;
                            const cd ratio = turn / frontRef;
                            const double magDb = std::clamp (20.0 * std::log10 (std::abs (ratio)), -4.2, 4.2) * wBand;
                            const double ang   = std::clamp (std::arg (ratio), -0.90, 0.90) * wBand;
                            return base * std::polar (std::pow (10.0, magDb / 20.0), ang);
                        };
                        pHL[(size_t) k] = applyDelta (Hraw[(size_t) k],  tL, fL);
                        pHR[(size_t) k] = applyDelta (HrawR[(size_t) k], tR, fR);
                    }
                    Result::OffCenterPoseFir pf;
                    pf.kind   = kind;
                    pf.yawDeg = yawDeg;
                    pf.hd     = firFrom (pHL);
                    pf.hdR    = firFrom (pHR);
                    pf.he     = res.he;
                    pf.heR    = res.heR;
                    res.poseBank.push_back (std::move (pf));
                    if (kind == 1u) hasLeftYaw = true; else hasRightYaw = true;
                }
            }
        }

        // Synthesize kPoseCenterTracked (kind = 6u): keeps exact 85 ms room-mode core <2.5 kHz while unlocking
        // 3.5-9.0 kHz personal upper-pinna cancellation (sigma_tau = 10 us) whenever 120 Hz head tracking is locked!
        if (fine && p.enableTrackedHiBand && ! res.he.empty() && fs >= 24000.0)
        {
            const double hiStart = std::min (6000.0, 0.38 * fs);
            const double hiEnd   = std::min (9000.0, 0.46 * fs);
            if (hiEnd > p.fadeStartHz + 500.0)
            {
                auto hiFit = fitCvf (p.measured->front, {}, p.measured->gridFs,
                                     p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb,
                                     p.delay48k, hiStart, hiEnd, false, 10.0, /*stepAOnly=*/true);
                std::vector<cd> tHL, tHR, tHeL, tHeR;
                resamplePoseSpec (hiFit.binHz, hiFit.hL,  hiFit.hR,  1.0, Hraw,  HrawR,  tHL,  tHR);
                resamplePoseSpec (hiFit.binHz, hiFit.heL, hiFit.heR, 0.0, HeRaw, HeRawR, tHeL, tHeR);
                for (int k = 0; k < Hn; ++k)
                {
                    const double fk = double (k) * fs / double (N);
                    const double u = std::clamp ((fk - 2500.0) / 900.0, 0.0, 1.0);
                    const double wHi = u * u * (3.0 - 2.0 * u);
                    tHL[(size_t) k]  = (1.0 - wHi) * Hraw[(size_t) k]   + wHi * tHL[(size_t) k];
                    tHR[(size_t) k]  = (1.0 - wHi) * HrawR[(size_t) k]  + wHi * tHR[(size_t) k];
                    tHeL[(size_t) k] = (1.0 - wHi) * HeRaw[(size_t) k]  + wHi * tHeL[(size_t) k];
                    tHeR[(size_t) k] = (1.0 - wHi) * HeRawR[(size_t) k] + wHi * tHeR[(size_t) k];
                }
                Result::OffCenterPoseFir trCenter;
                trCenter.kind = 6u;   // kPoseCenterTracked
                trCenter.hd   = firFromBand (tHL,  hiStart, hiEnd);
                trCenter.hdR  = firFromBand (tHR,  hiStart, hiEnd);
                trCenter.he   = firEvenFrom (tHeL, hiEnd);
                trCenter.heR  = firEvenFrom (tHeR, hiEnd);
                res.poseBank.push_back (std::move (trCenter));
            }
        }
    }

    // Pooled fit: evaluate true 2x2 eardrum separation & wanted-ear timbre curves from the ACTUAL realized 4-filter FIRs
    struct EarCurves { std::vector<double> sep, match, ref; };   // dB per measured bin
    std::vector<EarCurves> earCurves;
    const int dense = 4 * N;   // the implemented FIRs, read between these bins
    std::vector<cd> fineHL, fineHR, fineHeL, fineHeR;
    if (pooledMode)
    {
        auto response = [&] (const std::vector<float>& h, int shift)
        {
            std::vector<cd> X ((size_t) dense, 0.0);
            for (int n = 0; n < (int) h.size(); ++n) X[(size_t) ((n - shift + dense) % dense)] = h[(size_t) n];
            fft (X, false);
            return X;
        };
        fineHL = response (res.hd, D);
        fineHR = response (res.hdR, D);
        const bool hasEven = ! res.he.empty();
        if (hasEven)
        {
            fineHeL = response (res.he, Deven);
            fineHeR = response (res.heR.empty() ? res.he : res.heR, Deven);
        }
        const auto& HL = fineHL, & HR = fineHR;
        const size_t bins = fit.spectra[0][0].size();
        for (const auto& h : fit.spectra)
            for (size_t ear = 0; ear < 2; ++ear)
            {
                std::vector<double> leak (bins), want (bins), side (bins), centre (bins), leakOff (bins), wantOff (bins);
                for (size_t k = 0; k < bins; ++k)
                {
                    const double b = std::min (double (k) * measuredBinHz / fs * dense, dense / 2.0 - 1.0);
                    const size_t b0 = (size_t) b;
                    const double fb = b - double (b0);
                    const cd HLk = (1.0 - fb) * HL[b0] + fb * HL[b0 + 1];
                    const cd HRk = (1.0 - fb) * HR[b0] + fb * HR[b0 + 1];
                    if (hasEven)
                    {
                        const cd HeLk = (1.0 - fb) * fineHeL[b0] + fb * fineHeL[b0 + 1];
                        const cd HeRk = (1.0 - fb) * fineHeR[b0] + fb * fineHeR[b0 + 1];
                        const cd wLL = 0.5 * (1.0 + HeLk + HLk), wLR = 0.5 * (1.0 + HeLk - HLk);
                        const cd wRL = 0.5 * (1.0 + HeRk - HRk), wRR = 0.5 * (1.0 + HeRk + HRk);
                        if (ear == 0)
                        {
                            // Left ear (both h[0], h[2] recorded by Left mic -> mic gain cancels 100%):
                            //   ew = Virtual-Left wanted at Left ear, el = Virtual-Right leak into Left ear
                            const cd ew = h[0][k] * wLL + h[2][k] * wRL;
                            const cd el = h[0][k] * wLR + h[2][k] * wRR;
                            want[k]    = std::norm (ew);      leak[k]    = std::norm (el);
                            side[k]    = std::norm (ew);      centre[k]  = std::norm (h[0][k]);
                            wantOff[k] = std::norm (h[0][k]); leakOff[k] = std::norm (h[2][k]);
                        }
                        else
                        {
                            // Right ear (both h[1], h[3] recorded by Right mic -> mic gain cancels 100%):
                            //   ew = Virtual-Right wanted at Right ear, el = Virtual-Left leak into Right ear
                            const cd ew = h[1][k] * wLR + h[3][k] * wRR;
                            const cd el = h[1][k] * wLL + h[3][k] * wRL;
                            want[k]    = std::norm (ew);      leak[k]    = std::norm (el);
                            side[k]    = std::norm (ew);      centre[k]  = std::norm (h[3][k]);
                            wantOff[k] = std::norm (h[3][k]); leakOff[k] = std::norm (h[1][k]);
                        }
                    }
                    else
                    {
                        cd u, v, g;
                        earRow (h, ear, k, u, v, g);
                        const cd s = u * HLk + v * HRk;
                        leak[k] = std::norm (g - s); want[k] = std::norm (g + s);
                        side[k] = std::norm (s);     centre[k] = std::norm (g);
                        leakOff[k] = std::norm (g - (u + v)); wantOff[k] = std::norm (g + (u + v));
                    }
                }
                for (auto* e : { &leak, &want, &side, &centre, &leakOff, &wantOff }) octaveMean (*e, 1.0 / 6.0);
                EarCurves c;
                for (size_t k = 0; k < bins; ++k)
                {
                    auto ratio = [] (double a, double b) { return 0.5 * db ((a + 1e-30) / (b + 1e-30)); };   // of energies
                    c.sep.push_back (ratio (leak[k], want[k]));
                    c.match.push_back (ratio (side[k], centre[k]));
                    c.ref.push_back (ratio (leakOff[k], wantOff[k]));
                }
                earCurves.push_back (std::move (c));
            }
    }

    // Display curves: reference = first plant (large East-Asian sphere, or the chosen head);
    // worst = worst crosstalk over every head in the set.
    const int P = 240;
    for (int i = 0; i < P; ++i)
    {
        const double f = 20.0 * std::pow (1000.0, double (i) / (P - 1));
        if (f >= fs * 0.5) break;
        const double w = 2.0 * kPi * f;
        // the IMPLEMENTED filter (smoothed, enveloped, windowed FIR), not the raw per-bin fit,
        // so the panel shows what is actually applied
        cd hd = 0.0, hdR = 0.0;
        if (pooledMode)
        {
            const double bd = std::min (f / fs * dense, dense / 2.0 - 1.0);
            const size_t bd0 = (size_t) bd;
            const double fbd = bd - double (bd0);
            hd  = (1.0 - fbd) * fineHL[bd0] + fbd * fineHL[bd0 + 1];
            hdR = (1.0 - fbd) * fineHR[bd0] + fbd * fineHR[bd0 + 1];
        }
        else
        {
            for (int n = 0; n < L; ++n) hd += double (res.hd[(size_t) n]) * std::polar (1.0, -w * double (n - D) / fs);
            if (perEar) for (int n = 0; n < L; ++n) hdR += double (res.hdR[(size_t) n]) * std::polar (1.0, -w * double (n - D) / fs);
            else hdR = hd;
        }
        const cd hm = 0.5 * (hd + hdR);
        // Reference curves = per-frequency MEDIAN over all heads in the design (it used to be the
        // first head only, which could look far better than a typical listener, e.g. -45 dB dips).
        // Per ear: the crosstalk at each ear of every measured position (both filters, the real 2x2).
        double worst = -200.0;
        std::vector<double> seps, matches, gs;
        if (perEar && ! pooledMode) ratiosAt (f);
        for (const auto& c : earCurves)
        {
            const double b = std::min (f / measuredBinHz, (double) c.sep.size() - 1.001);
            const size_t b0 = (size_t) b;
            auto at = [&] (const std::vector<double>& v) { return v[b0] + (b - double (b0)) * (v[b0 + 1] - v[b0]); };
            seps.push_back (at (c.sep)); matches.push_back (at (c.match)); gs.push_back (at (c.ref));
            worst = std::max (worst, seps.back());
        }
        for (size_t k = 0; k < plants.size() && ! pooledMode; ++k)
        {
            const cd g = plantG (plants[k], p, w);
            const cd rs = 1.0 + g, rd = (1.0 - g) * hm;
            if (perEar)
            {
                const cd X = ratioX[k], Y = ratioY[k], u = hd - X * hdR, v = Y * hd - hdR;
                for (const double sep : { db (std::abs ((1.0 + X) - u) / std::max (std::abs ((1.0 + X) + u), 1e-12)),
                                          db (std::abs ((1.0 + Y) + v) / std::max (std::abs ((1.0 + Y) - v), 1e-12)) })
                {
                    worst = std::max (worst, sep);
                    seps.push_back (sep);
                }
            }
            else
            {
                const double sep = db (std::abs (rs - rd) / std::max (std::abs (rs + rd), 1e-12));
                worst = std::max (worst, sep);
                seps.push_back (sep);
            }
            matches.push_back (db (std::abs (rd) / std::max (std::abs (rs), 1e-12)));
            gs.push_back (db (std::abs (g)));
        }
        auto median = [] (std::vector<double>& v)
        {
            if (v.empty()) return 0.0;
            const auto mid = v.begin() + (ptrdiff_t) (v.size() / 2);
            std::nth_element (v.begin(), mid, v.end());
            if ((v.size() & 1u) != 0u)
                return *mid;
            return 0.5 * (*std::max_element (v.begin(), mid) + *mid);
        };
        const double refSep = median (seps), refMatch = median (matches), refG = median (gs);
        res.freqs.push_back ((float) f);
        res.spkD.push_back ((float) db (std::abs (hd)));
        if (perEar) res.spkDR.push_back ((float) db (std::abs (hdR)));
        res.sideMatch.push_back ((float) refMatch);
        res.separation.push_back ((float) refSep);
        res.sepWorst.push_back ((float) worst);
        res.stereoRef.push_back ((float) refG);
    }
    return res;
}
} // namespace xtc
