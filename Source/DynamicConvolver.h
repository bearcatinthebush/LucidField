#pragma once

// Zero-Latency Real-Time Dynamic XTC DSP Engine:
//   1. DynamicSideConvolver: Two-stage Gardner zero-latency partitioned mono-to-stereo convolver
//      (64 direct taps + 7x64 FFT-128 + Qx512 FFT-1024) supporting convex multi-pose 2x2 filter-bank
//      interpolation (Center, Yaw-L, Yaw-R, Lean-Fwd, Shift-L, Shift-R) with dual-IFFT block crossfading,
//      zero audio-thread heap allocations, and < 1e-6 static equivalence to linear convolution.
//   2. SpeakerWavefrontTracker: Zero-base-latency causal sub-sample 3rd-order Lagrange fractional delay +
//      energy-normalized 1/r level pre-compensator that locks direct-sound arrival times of both speakers
//      to the listener's tracked head center (xCm, zCm) across +-60 cm movement.

#include "HeadAlign.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#if defined (_M_X64) || defined (__SSE2__)
 #include <emmintrin.h>
#endif

namespace xtc::dyn
{
constexpr int kMaxPoseBins    = 32;  // front + up to 31 measured off-seat / continuous-scan 4D anchors
constexpr int kMaxActiveBlend = 8;   // sparse top-K active Kriging cap (32 anchors at 8-pose CPU cost)

enum PoseKind : uint32_t
{
    kPoseCenter        = 0,
    kPoseYawLeft       = 1,
    kPoseYawRight      = 2,
    kPoseLeanFwd       = 3,
    kPoseShiftLeft     = 4,
    kPoseShiftRight    = 5,
    kPoseCenterTracked = 6,  // 120 Hz head-tracking locked center (6.0-9.0 kHz pinna band, 0.000 dB centre pure delay)
    kPoseDesk          = 7,  // sitting at the desk, 15 to 35 cm in front of the seat (measured since 2026-12-24)
    kPoseRecline       = 8,  // leaning back comfortably into the chair backrest (y < 0, z < 0; measured since 2026-12-26)
    kPoseScanBase      = 16  // 16..46: dense 4D anchors captured by Continuous Free-Move 3D Scan (v1.8.0)
};

inline bool isOffSeatPose (uint32_t kind) noexcept
{
    return (kind >= kPoseYawLeft && kind <= kPoseShiftRight)
        || kind == kPoseDesk || kind == kPoseRecline || kind >= kPoseScanBase;
}

struct PoseFilterTapSet
{
    uint32_t           kind   = kPoseCenter;
    float              xCm    = 0.0f;
    float              yCm    = 0.0f;
    float              zCm    = 0.0f;
    float              yawDeg = 0.0f;
    std::vector<float> hd;
    std::vector<float> hdR;
    bool               truePose = false;   // xCm, yCm, zCm and yawDeg are where this filter was measured, see PoseBlend
};

//------------------------------------------------------------------------------
// Ultra-fast template-sized Real FFT (N = 128 or N = 1024) via N/2-point complex radix-2 FFT + static twiddles
template <int N>
class FastRealFft
{
    static_assert ((N & (N - 1)) == 0 && N >= 16, "N must be a power of 2 >= 16");
    static constexpr int H  = N / 2;
    static constexpr int K  = H + 1;
    using cf = std::complex<float>;

    struct Tables
    {
        std::array<int, H> bitRev {};
        std::array<cf, H>  cTwFwd {};   // exp(-2*pi*i * m / H)
        std::array<cf, K>  rTw {};      // exp(-2*pi*i * k / N)

        Tables() noexcept
        {
            constexpr double pi = 3.14159265358979323846;
            int bits = 0;
            while ((1 << bits) < H) ++bits;
            for (int i = 0; i < H; ++i)
            {
                int r = 0, x = i;
                for (int b = 0; b < bits; ++b) { r = (r << 1) | (x & 1); x >>= 1; }
                bitRev[(size_t) i] = r;
            }
            for (int m = 0; m < H; ++m)
            {
                const double a = -2.0 * pi * (double) m / (double) H;
                cTwFwd[(size_t) m] = cf ((float) std::cos (a), (float) std::sin (a));
            }
            for (int k = 0; k < K; ++k)
            {
                const double a = -2.0 * pi * (double) k / (double) N;
                rTw[(size_t) k] = cf ((float) std::cos (a), (float) std::sin (a));
            }
        }
    };

    static const Tables& tab() noexcept
    {
        static const Tables t;
        return t;
    }

    static void cfftHalf (cf* a, bool inverse) noexcept
    {
        const auto& tb = tab();
        for (int i = 0; i < H; ++i)
        {
            const int j = tb.bitRev[(size_t) i];
            if (i < j) std::swap (a[i], a[j]);
        }
        for (int len = 2; len <= H; len <<= 1)
        {
            const int half = len >> 1;
            const int step = H / len;
            for (int i = 0; i < H; i += len)
            {
                for (int j = 0, m = 0; j < half; ++j, m += step)
                {
                    const cf w = inverse ? std::conj (tb.cTwFwd[(size_t) m]) : tb.cTwFwd[(size_t) m];
                    const cf u = a[i + j];
                    const cf v = a[i + j + half] * w;
                    a[i + j]        = u + v;
                    a[i + j + half] = u - v;
                }
            }
        }
        if (inverse)
        {
            constexpr float invH = 1.0f / (float) H;
            for (int i = 0; i < H; ++i) a[i] *= invH;
        }
    }

public:
    static void rfft (const float* inReal, cf* outSpec) noexcept
    {
        const auto& tb = tab();
        cf z[H];
        for (int i = 0; i < H; ++i)
            z[i] = cf (inReal[2 * i], inReal[2 * i + 1]);
        cfftHalf (z, false);

        outSpec[0] = cf (z[0].real() + z[0].imag(), 0.0f);
        outSpec[H] = cf (z[0].real() - z[0].imag(), 0.0f);
        for (int k = 1; k < H; ++k)
        {
            const cf zk  = z[k];
            const cf zkc = std::conj (z[H - k]);
            const cf even = 0.5f * (zk + zkc);
            const cf odd  = cf (0.0f, -0.5f) * (zk - zkc) * tb.rTw[(size_t) k];
            outSpec[k] = even + odd;
        }
    }

    static void irfft (const cf* inSpec, float* outReal) noexcept
    {
        const auto& tb = tab();
        cf z[H];
        z[0] = cf (0.5f * (inSpec[0].real() + inSpec[H].real()),
                   0.5f * (inSpec[0].real() - inSpec[H].real()));
        for (int k = 1; k < H; ++k)
        {
            const cf xk  = inSpec[k];
            const cf xkc = std::conj (inSpec[H - k]);
            const cf even = 0.5f * (xk + xkc);
            const cf odd  = cf (0.0f, 0.5f) * (xk - xkc) * std::conj (tb.rTw[(size_t) k]);
            z[k] = even + odd;
        }
        cfftHalf (z, true);
        for (int i = 0; i < H; ++i)
        {
            outReal[2 * i]     = z[i].real();
            outReal[2 * i + 1] = z[i].imag();
        }
    }
};

//------------------------------------------------------------------------------
// How much of the tracked head rotation the filters follow (deg): nothing up to 2, then at most 3.
// Computed on the user's own ear recordings (280-1000 Hz, sound on one side only, 60 ms): following a real 10-13 deg turn
// all the way is worth +2.0 dB on the same night and +0.4 dB on another day, but taking a head that faces front for one
// turned by 9-16 deg costs 6-8 dB and 2-3.4 dB. With 3 deg more than half of the gain stays (the part of a turned filter
// that belongs to the angle comes in with the first third of the mix, the rest is the room at that one spot), and a
// wrong reading costs a quarter. The camera did read 6 deg or more for 75 % of 20 minutes of sitting at the screen.
inline constexpr float kYawDeadDeg = 2.0f;
inline constexpr float kYawUsedDeg = 3.0f;
inline float usableYawDeg (float yawDeg) noexcept
{
    const float a = std::clamp (std::abs (yawDeg) - kYawDeadDeg, 0.0f, kYawUsedDeg);
    return yawDeg < 0.0f ? -a : a;
}

//------------------------------------------------------------------------------
// Computes smooth affine weights w[0..numPoses-1] (sum w_m == 1) from (xCm, zCm, yawDeg).
// For single-axis or light multi-axis poses (offSum <= 1): exact convex interpolation (w_m >= 0).
// For compound multi-axis poses (offSum > 1, e.g. lateral shift + head yaw + lean): first-order affine
// delta synthesis H = H_c + gamma * sum a_m (H_m - H_c), where gamma in [1/offSum, 1] is bounded by
// precomputed offline frequency-envelope safety margins `cornerGamma[mask]` (zero audio-thread FFTs).
inline void computePoseWeights (const PoseFilterTapSet* poses, int numPoses,
                                float xCm, float zCm, float yawDeg,
                                float* outWeights,
                                bool trackedHiBand = false,
                                const float* cornerGamma = nullptr) noexcept
{
    for (int m = 0; m < kMaxPoseBins; ++m) outWeights[m] = 0.0f;
    if (numPoses <= 1 || poses == nullptr)
    {
        outWeights[0] = 1.0f;
        return;
    }

    int centerIdx = 0;
    if (trackedHiBand)
    {
        for (int m = 1; m < numPoses; ++m)
            if (poses[m].kind == kPoseCenterTracked)
                { centerIdx = m; break; }
    }

    float offSum = 0.0f;
    uint32_t activeMask = 0u;
    for (int m = 1; m < numPoses; ++m)
    {
        const auto& p = poses[m];
        if (p.kind == kPoseCenterTracked) continue;
        float a = 0.0f;
        switch (p.kind)
        {
            case kPoseYawLeft:
                if (yawDeg < -0.15f && p.yawDeg < -1.0f)
                    a = std::clamp (yawDeg / p.yawDeg, 0.0f, 1.0f);
                break;
            case kPoseYawRight:
                if (yawDeg > +0.15f && p.yawDeg > +1.0f)
                    a = std::clamp (yawDeg / p.yawDeg, 0.0f, 1.0f);
                break;
            case kPoseLeanFwd:
                if (zCm > +0.5f && p.zCm > +1.5f)
                    a = std::clamp (zCm / p.zCm, 0.0f, 1.0f);
                break;
            case kPoseShiftLeft:
                if (xCm < -0.4f && p.xCm < -1.5f)
                    a = std::clamp (xCm / p.xCm, 0.0f, 1.0f);
                break;
            case kPoseShiftRight:
                if (xCm > +0.4f && p.xCm > +1.5f)
                    a = std::clamp (xCm / p.xCm, 0.0f, 1.0f);
                break;
            default:
                break;
        }
        outWeights[m] = a;
        offSum += a;
        if (a > 1.0e-4f && p.kind >= 1u && p.kind <= 5u)
            activeMask |= (1u << (p.kind - 1u));
    }
    if (offSum > 1.0f)
    {
        const float gCorner = (cornerGamma != nullptr && activeMask < 32u) ? cornerGamma[activeMask] : 1.0f;
        const float gamma   = std::clamp (gCorner, 1.0f / offSum, 1.0f);
        for (int m = 1; m < numPoses; ++m)
            if (poses[m].kind != kPoseCenterTracked)
                outWeights[m] *= gamma;
        outWeights[centerIdx] = 1.0f - gamma * offSum;
    }
    else
    {
        outWeights[centerIdx] = 1.0f - offSum;
    }
}

//------------------------------------------------------------------------------
// The head's rotation in the room from what the webcam reads of it. The first 2 deg are left to the camera's errors.
inline float roomYawDeg (float cameraYawDeg, float xCm, float zCm, float cameraDistCm) noexcept
{
    const float turn = std::max (0.0f, std::abs (cameraYawDeg) - kYawDeadDeg);
    return (cameraYawDeg < 0.0f ? -turn : turn) + (float) lookingAtCameraDeg (xCm, zCm, cameraDistCm);
}

//------------------------------------------------------------------------------
// Which of the measured filters to use, and how much of each, for a head at (xCm, zCm, yawDeg): the weights of ordinary
// kriging between the poses the filters were really measured at (2026-12-24). The rule above knows one coordinate of
// each filter only: somebody who moves to the left also turns and leans a little, and back in that very pose the filter
// made there got a third to two thirds of the mix, a turned one a quarter. Here it gets all of it.
// Both engines scored on the user's own recordings (sound on one side only, 250-1000 Hz, 150 ms, a webcam 80 cm away
// with errors of 0.7 cm, 2 cm and 3 deg), old rule -> this one: back in a measured pose, turned 11.4 -> 14.5 dB, leaning
// forward 15.6 -> 17.9, to the side 13.0 -> 17.6; another recording of the same night 10.5 -> 13.2, 15.8 -> 15.5 and
// 12.2 -> 15.2; other days +0.4 to +1.0 dB; the front 15.5 -> 16.0, 14.8 -> 15.2 and 10.4 -> 10.5.
// In the gaps between the poses, some 7 cm from the next one, it gains 0 to 1 dB only: there no choice of weights gets
// beyond 14-16 dB (17 at the seat). Weights are never negative and sum to 1: no mix is louder than what it is made of.
struct PoseBlend
{
    static constexpr double kReach[4] = { 9.0, 11.0, 18.0, 20.0 };   // x cm, y cm, z cm, yaw deg: how far a filter stays like itself
    static constexpr double kDoubt    = 0.01;                        // of the likeness; keeps two almost equal poses apart. Not for the front: there only its own filter plays
    static constexpr double kMaxAnchorLikeness     = 0.948;          // rejects timed-out duplicate anchors sitting inside the Front sweet-spot bubble
    static constexpr double kScanMaxAnchorLikeness = 0.968;          // finer ~2.2 cm / 3 deg acceptance for Continuous Free-Move 3D Scan anchors

    int    points = 0;                                               // 0: not all poses are known, use computePoseWeights
    double reachScale = 1.0;                                         // 1.0 for <=8 sparse poses (bit-identical); adapts to 0.55..1.0 for dense 9..32 scans
    int    index[kMaxPoseBins] = {};
    double at[kMaxPoseBins][4] = {}, lowest[4] = {}, highest[4] = {};
    double solved[kMaxPoseBins + 1][kMaxPoseBins + 1] = {};

    static double normDist (const double* a, const double* b) noexcept
    {
        double d2 = 0.0;
        for (int c = 0; c < 4; ++c)
            d2 += (a[c] - b[c]) * (a[c] - b[c]) / (kReach[c] * kReach[c]);
        return std::sqrt (d2);
    }

    static double likeness (const double* a, const double* b, double rScale = 1.0) noexcept
    {
        const double inv = 1.0 / std::max (0.25, rScale);
        const double d = normDist (a, b) * inv;
        const double r = std::sqrt (3.0) * d;
        return (1.0 + r) * std::exp (-r);
    }

    void prepare (const PoseFilterTapSet* poses, int numPoses) noexcept
    {
        points = 0;
        reachScale = 1.0;
        int n = 0;
        bool rejectedDup = false;
        for (int m = 0; m < std::min (numPoses, kMaxPoseBins); ++m)
        {
            if (m > 0 && poses[m].kind == kPoseCenterTracked) continue;
            if (m > 0 && ! poses[m].truePose) return;
            const double cand[4] = {
                m == 0 ? 0.0 : (double) poses[m].xCm,
                m == 0 ? 0.0 : (double) poses[m].yCm,
                m == 0 ? 0.0 : (double) poses[m].zCm,
                m == 0 ? 0.0 : (double) poses[m].yawDeg
            };
            if (m > 0)
            {
                const double dupLim = poses[m].kind >= kPoseScanBase ? kScanMaxAnchorLikeness : kMaxAnchorLikeness;
                double maxLike = 0.0;
                for (int j = 0; j < n; ++j)
                    maxLike = std::max (maxLike, likeness (cand, at[j], 1.0));
                if (maxLike >= dupLim)
                {
                    rejectedDup = true;
                    continue;
                }
            }
            index[n] = m;
            for (int c = 0; c < 4; ++c)
            {
                at[n][c]   = cand[c];
                lowest[c]  = n == 0 ? cand[c] : std::min (lowest[c],  cand[c]);
                highest[c] = n == 0 ? cand[c] : std::max (highest[c], cand[c]);
            }
            ++n;
        }
        if (n < 1 || (n < 2 && ! rejectedDup)) return;

        // Adaptive local-density length scale for dense Continuous 3D Scan (> 8 anchors);
        // <= 8 sparse poses stay at exact 1.000 (100% bit-identical to legacy 9-pose Kriging).
        if (n > 8)
        {
            double nn[kMaxPoseBins];
            for (int i = 0; i < n; ++i)
            {
                double best = 1e9;
                for (int j = 0; j < n; ++j)
                    if (i != j) best = std::min (best, normDist (at[i], at[j]));
                nn[i] = best;
            }
            std::sort (nn, nn + n);
            const double medNN = nn[n / 2];
            reachScale = std::clamp (medNN / 0.85, 0.55, 1.00);
        }

        const int N = n + 1;                                   // the last row makes the weights sum to 1
        double a[kMaxPoseBins + 1][2 * (kMaxPoseBins + 1)] = {};
        for (int i = 0; i < N; ++i)
        {
            for (int j = 0; j < N; ++j)
                a[i][j] = i < n && j < n ? likeness (at[i], at[j], reachScale) + (i == j && i > 0 ? kDoubt : 0.0) : (i == j ? 0.0 : 1.0);
            a[i][N + i] = 1.0;
        }
        for (int c = 0; c < N; ++c)
        {
            int p = c;
            for (int i = c + 1; i < N; ++i)
                if (std::abs (a[i][c]) > std::abs (a[p][c])) p = i;
            if (std::abs (a[p][c]) < 1.0e-12) return;
            for (int j = 0; j < 2 * N; ++j) std::swap (a[c][j], a[p][j]);
            const double scale = 1.0 / a[c][c];
            for (int j = 0; j < 2 * N; ++j) a[c][j] *= scale;
            for (int i = 0; i < N; ++i)
                if (const double f = a[i][c]; i != c && f != 0.0)
                    for (int j = 0; j < 2 * N; ++j) a[i][j] -= f * a[c][j];
        }
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j)
                solved[i][j] = a[i][N + j];
        points = n;
    }

    // 4D ordinary kriging weights for (xCm, yCm, zCm, yawInRoomDeg) with sparse Top-8 active cap:
    // for legacy files with <=8 poses & yCm == 0, gives bit-identical 3D weights; for 9..32 dense scan
    // anchors, keeps at most kMaxActiveBlend (8) largest weights for zero extra convolution CPU.
    void weights (float xCm, float yCm, float zCm, float yawInRoomDeg, float* outWeights, int centreIdx) const noexcept
    {
        for (int m = 0; m < kMaxPoseBins; ++m) outWeights[m] = 0.0f;
        const int safeCentre = std::clamp (centreIdx, 0, kMaxPoseBins - 1);
        if (points <= 0 || ! std::isfinite (xCm) || ! std::isfinite (yCm) || ! std::isfinite (zCm) || ! std::isfinite (yawInRoomDeg))
        {
            outWeights[safeCentre] = 1.0f;
            return;
        }
        double head[4] = { xCm, yCm, zCm, yawInRoomDeg };
        for (int c = 0; c < 4; ++c) head[c] = std::clamp (head[c], lowest[c], highest[c]);   // outside: as at the edge
        double like[kMaxPoseBins + 1], w[kMaxPoseBins], sum = 0.0;
        for (int i = 0; i < points; ++i) like[i] = likeness (head, at[i], reachScale);
        like[points] = 1.0;
        int activeCount = 0;
        for (int i = 0; i < points; ++i)
        {
            double s = 0.0;
            for (int j = 0; j <= points; ++j) s += solved[i][j] * like[j];
            if (std::isfinite (s) && s > 1.0e-6)
            {
                w[i] = s;
                sum += s;
                ++activeCount;
            }
            else
            {
                w[i] = 0.0;
            }
        }
        if (! std::isfinite (sum) || sum <= 1.0e-9)
        {
            outWeights[safeCentre] = 1.0f;
            return;
        }
        // Continuous water-filling soft-threshold Top-8 projection (C0-continuous, zero 8th/9th rank step jumps!)
        if (activeCount > kMaxActiveBlend)
        {
            int ord[kMaxPoseBins];
            for (int i = 0; i < points; ++i) ord[i] = i;
            std::partial_sort (ord, ord + kMaxActiveBlend + 1, ord + points,
                               [&] (int a, int b) { return w[a] > w[b]; });
            const double tau = w[ord[kMaxActiveBlend]];
            double topSum = 0.0;
            for (int k = 0; k < kMaxActiveBlend; ++k)
                topSum += std::max (0.0, w[ord[k]] - tau);
            if (topSum > 1.0e-9)
            {
                for (int k = 0; k < kMaxActiveBlend; ++k)
                {
                    const int i = ord[k];
                    const double wt = std::max (0.0, w[i] - tau);
                    outWeights[index[i] == 0 ? safeCentre : index[i]] = (float) (wt / topSum);
                }
                return;
            }
        }
        for (int i = 0; i < points; ++i)
            outWeights[index[i] == 0 ? safeCentre : index[i]] = (float) (w[i] / sum);
    }

    // 3D compatibility overload (yCm = 0)
    void weights (float xCm, float zCm, float yawInRoomDeg, float* outWeights, int centreIdx) const noexcept
    {
        weights (xCm, 0.0f, zCm, yawInRoomDeg, outWeights, centreIdx);
    }
};

//------------------------------------------------------------------------------
// Zero-Latency Two-Stage Partitioned Mono-to-Stereo Dynamic Convolver
class DynamicSideConvolver
{
public:
    static constexpr int kB0   = 64;
    static constexpr int kB1   = 64;
    static constexpr int kN1   = 128;
    static constexpr int kK1   = kN1 / 2 + 1;   // 65
    static constexpr int kP1   = 7;             // taps 64..511
    static constexpr int kRing1= 8;             // power of 2 >= kP1
    static constexpr int kB2   = 512;
    static constexpr int kN2   = 1024;
    static constexpr int kK2   = kN2 / 2 + 1;   // 513
    static constexpr int kMaxP2    = 128;       // up to 512 + 128*512 = 66048 taps (8192*8 @ 352.8/384 kHz!)
    static constexpr int kRing2    = 128;       // power of 2 >= kMaxP2
    static constexpr int kNumBanks = 4;         // 4-slot pool: 1 active + 1 audioReading + 1 poseReading + 1 guaranteed-idle writer slot

    using cf = std::complex<float>;

    struct FilterBank
    {
        uint64_t generation = 0;
        int numPoses = 0;
        int numP2    = 0;
        int tapCount = 0;
        std::array<PoseFilterTapSet, kMaxPoseBins> meta;
        // Reversed 64-tap head for contiguous dot-product: headRev[m][k] = h[63 - k]
        int      latencySamples = 0;
        bool     splitBass      = false;
        float headRevL[kMaxPoseBins][kB0] = {};
        float headRevR[kMaxPoseBins][kB0] = {};
        // Stage 1 spectra: [pose][part 0..6][bin 0..64]
        std::vector<cf> h1L, h1R;   // size kMaxPoseBins * kP1 * kK1
        // Stage 2 spectra tightly packed by numP2: [pose m][part 0..numP2-1][bin 0..512]
        std::vector<cf> h2L, h2R;   // capacity kMaxPoseBins * kMaxP2 * kK2
        // Offline-computed safe affine delta scale cap gamma_max in [1/|S|, 1.0] per 5-bit orthogonal axis corner mask
        float cornerGamma[32] = {};
        PoseBlend blend;
        std::array<std::atomic<float>, kMaxPoseBins> targetWeights {};

        void allocateOnce()
        {
            // Initial compact sizing for 8 poses @ 48 kHz; loadPoseBank grows lazily on the idle bank (designer thread)
            h1L.assign (8 * kP1 * kK1, cf (0.0f, 0.0f));
            h1R.assign (8 * kP1 * kK1, cf (0.0f, 0.0f));
            h2L.assign (8 * 8 * kK2, cf (0.0f, 0.0f));
            h2R.assign (8 * 8 * kK2, cf (0.0f, 0.0f));
            for (float& g : cornerGamma) g = 1.0f;
            for (int m = 0; m < kMaxPoseBins; ++m)
                targetWeights[(size_t) m].store (m == 0 ? 1.0f : 0.0f, std::memory_order_relaxed);
        }
    };

    struct Stage2Scratch
    {
        float prevBlk2[kB2] = {}, curBlk2[kB2] = {};
        float outStage2L[kB2] = {}, outStage2R[kB2] = {};
        float in1024[kN2] = {}, td2[kN2] = {};
        float oldL[kB2] = {}, oldR[kB2] = {}, newL[kB2] = {}, newR[kB2] = {};
        cf    accL[kK2] = {}, accR[kK2] = {};
        // Ping-pong pre-blended Stage-1 & Stage-2 spectra (heap-resident to keep DynamicSideConvolver/ClearXtcProcessor stack-friendly)
        std::array<cf, kP1 * kK1> blendedH1L[2] {}, blendedH1R[2] {};
        cf    blendedH2L[2][kMaxP2 * kK2] = {};
        cf    blendedH2R[2][kMaxP2 * kK2] = {};
        int      curH2Slot   = 0;
        int      cachedNumP2 = 0;
        uint64_t cachedH2Gen = 0;
    };

    DynamicSideConvolver()
        : banks (kNumBanks),
          x1Ring (kRing1),
          x2Ring (kRing2),
          s2 (std::make_unique<Stage2Scratch>())
    {
        for (int i = 0; i < kNumBanks; ++i)
        {
            banks[(size_t) i] = std::make_unique<FilterBank>();
            banks[(size_t) i]->allocateOnce();
        }
    }

    void prepare (double sampleRate) noexcept
    {
        sr = std::max (8000.0, sampleRate);
        // 5.0 ms weight smoothing time constant across 64-sample sub-blocks (bridges 10 ms host steps click-free with minimal lag)
        weightStepAlpha = 1.0f - std::exp (-64.0f / (0.005f * (float) sr));
        reset();
    }

    void reset() noexcept
    {
        std::memset (xHist0, 0, sizeof (xHist0));
        pos0 = 0;
        std::memset (prevBlk1, 0, sizeof (prevBlk1));
        std::memset (curBlk1, 0, sizeof (curBlk1));
        std::memset (outStage1L, 0, sizeof (outStage1L));
        std::memset (outStage1R, 0, sizeof (outStage1R));
        for (auto& r : x1Ring) r.fill (cf (0.0f, 0.0f));
        pos1 = 0; w1 = 0;
        curH1Slot = 0;
        cachedH1Gen = 0;

        std::memset (s2->prevBlk2, 0, sizeof (s2->prevBlk2));
        std::memset (s2->curBlk2, 0, sizeof (s2->curBlk2));
        std::memset (s2->outStage2L, 0, sizeof (s2->outStage2L));
        std::memset (s2->outStage2R, 0, sizeof (s2->outStage2R));
        for (auto& r : x2Ring) r.fill (cf (0.0f, 0.0f));
        pos2 = 0; w2 = 0;
        s2->curH2Slot = 0;
        s2->cachedNumP2 = 0;
        s2->cachedH2Gen = 0;

        fetchActiveAndPin();
        auto& b = *banks[(size_t) curAudioBank];
        curWeights.fill (0.0f);     curWeights[0] = 1.0f;
        for (int m = 0; m < kMaxPoseBins; ++m)
            b.targetWeights[(size_t) m].store (curWeights[(size_t) m], std::memory_order_relaxed);
        cachedH1Weights = curWeights;
        cachedH2Weights = curWeights;
        headCrossfading = false;
        refreshDirectHead (b, curWeights, curHeadRevL, curHeadRevR);
        prevHeadRevL = curHeadRevL;
        prevHeadRevR = curHeadRevR;
    }

    // Clears signal history rings after sustained digital/side silence without resetting tracked pose targetWeights!
    void clearSignalHistory() noexcept
    {
        std::memset (xHist0, 0, sizeof (xHist0));
        pos0 = 0;
        std::memset (prevBlk1, 0, sizeof (prevBlk1));
        std::memset (curBlk1, 0, sizeof (curBlk1));
        std::memset (outStage1L, 0, sizeof (outStage1L));
        std::memset (outStage1R, 0, sizeof (outStage1R));
        for (auto& r : x1Ring) r.fill (cf (0.0f, 0.0f));
        pos1 = 0; w1 = 0;

        std::memset (s2->prevBlk2, 0, sizeof (s2->prevBlk2));
        std::memset (s2->curBlk2, 0, sizeof (s2->curBlk2));
        std::memset (s2->outStage2L, 0, sizeof (s2->outStage2L));
        std::memset (s2->outStage2R, 0, sizeof (s2->outStage2R));
        for (auto& r : x2Ring) r.fill (cf (0.0f, 0.0f));
        pos2 = 0; w2 = 0;

        fetchActiveAndPin();
        const auto& b = *banks[(size_t) curAudioBank];
        readTargetWeights (b, curWeights);
        headCrossfading = false;
        cachedH1Gen = 0;
        s2->cachedH2Gen = 0;
        s2->cachedNumP2 = 0;
        refreshDirectHead (b, curWeights, curHeadRevL, curHeadRevR);
        prevHeadRevL = curHeadRevL;
        prevHeadRevR = curHeadRevR;
    }

    // Safe only when audio rings are empty (waking from silence): snaps pose weights directly to latest head pose.
    void snapWeightsToTarget() noexcept
    {
        fetchActiveAndPin();
        const auto& b = *banks[(size_t) curAudioBank];
        if (b.numPoses <= 0)
            return;
        readTargetWeights (b, curWeights);
        headCrossfading = false;
        cachedH1Gen = 0;
        s2->cachedH2Gen = 0;
        s2->cachedNumP2 = 0;
        refreshDirectHead (b, curWeights, curHeadRevL, curHeadRevR);
        prevHeadRevL = curHeadRevL;
        prevHeadRevR = curHeadRevR;
    }

    // Called from designer thread (or prepareToPlay): builds FFT partitions into a guaranteed-idle bank slot (out of 4)
    // WITHOUT publishing it yet, so multi-convolver chains can stage all banks and commit atomically.
    int stagePoseBank (const std::vector<PoseFilterTapSet>& poses, const DynamicSideConvolver* mixLike = nullptr,
                       int latencySamples = 0, int mixLikeBankIdx = -1, bool splitBass = false)
    {
        std::lock_guard<std::mutex> writeLk (writerMutex);
        const int curIdx     = activeBank.load (std::memory_order_seq_cst);
        const int readingIdx = audioReadingBank.load (std::memory_order_seq_cst);
        const int poseIdx    = poseReadingBank.load (std::memory_order_seq_cst);
        int nextIdx = -1;
        for (int c = 0; c < kNumBanks; ++c)
            if (c != curIdx && c != readingIdx && c != poseIdx) { nextIdx = c; break; }
        if (nextIdx < 0)
        {
            // Defensive fallback (pigeonhole with 4 slots & 3 readers guarantees loop above always succeeds)
            for (int c = 0; c < kNumBanks; ++c)
                if (c != curIdx && c != readingIdx) { nextIdx = c; break; }
            if (nextIdx < 0) nextIdx = (curIdx + 1) % kNumBanks;
        }
        auto& b = *banks[(size_t) nextIdx];

        const int M = std::clamp ((int) poses.size(), 0, kMaxPoseBins);
        b.numPoses = M;
        b.latencySamples = latencySamples;
        b.splitBass = splitBass;
        int maxLen = 0;
        for (int m = 0; m < M; ++m)
            maxLen = std::max ({ maxLen, (int) poses[(size_t) m].hd.size(), (int) poses[(size_t) m].hdR.size() });
        b.tapCount = maxLen;
        const int remAfter512 = std::max (0, maxLen - 512);
        b.numP2 = std::min (kMaxP2, (remAfter512 + kB2 - 1) / kB2);

        const size_t need1 = (size_t) std::max (1, M) * (size_t) (kP1 * kK1);
        const size_t need2 = (size_t) std::max (1, M) * (size_t) (std::max (1, b.numP2) * kK2);
        if (b.h1L.size() < need1) { b.h1L.resize (need1); b.h1R.resize (need1); }
        if (b.h2L.size() < need2) { b.h2L.resize (need2); b.h2R.resize (need2); }
        std::fill (b.h1L.begin(), b.h1L.begin() + (ptrdiff_t) need1, cf (0.0f, 0.0f));
        std::fill (b.h1R.begin(), b.h1R.begin() + (ptrdiff_t) need1, cf (0.0f, 0.0f));
        std::fill (b.h2L.begin(), b.h2L.begin() + (ptrdiff_t) need2, cf (0.0f, 0.0f));
        std::fill (b.h2R.begin(), b.h2R.begin() + (ptrdiff_t) need2, cf (0.0f, 0.0f));
        std::memset (b.headRevL, 0, sizeof (b.headRevL));
        std::memset (b.headRevR, 0, sizeof (b.headRevR));

        float pad1[kN1] = {};
        float pad2[kN2] = {};
        for (int m = 0; m < M; ++m)
        {
            b.meta[(size_t) m].kind   = poses[(size_t) m].kind;
            b.meta[(size_t) m].xCm    = poses[(size_t) m].xCm;
            b.meta[(size_t) m].yCm    = poses[(size_t) m].yCm;
            b.meta[(size_t) m].zCm    = poses[(size_t) m].zCm;
            b.meta[(size_t) m].yawDeg = poses[(size_t) m].yawDeg;
            b.meta[(size_t) m].truePose = poses[(size_t) m].truePose;

            const auto& srcL = poses[(size_t) m].hd;
            const auto& srcR = poses[(size_t) m].hdR.empty() ? srcL : poses[(size_t) m].hdR;
            auto atL = [&] (int idx) { return idx < (int) srcL.size() ? srcL[(size_t) idx] : 0.0f; };
            auto atR = [&] (int idx) { return idx < (int) srcR.size() ? srcR[(size_t) idx] : 0.0f; };

            for (int k = 0; k < kB0; ++k)
            {
                b.headRevL[m][k] = atL (kB0 - 1 - k);
                b.headRevR[m][k] = atR (kB0 - 1 - k);
            }

            for (int p = 0; p < kP1; ++p)
            {
                const int base = kB0 + p * kB1;
                std::memset (pad1, 0, sizeof (pad1));
                for (int k = 0; k < kB1; ++k) pad1[k] = atL (base + k);
                FastRealFft<kN1>::rfft (pad1, &b.h1L[(size_t) ((m * kP1 + p) * kK1)]);

                std::memset (pad1, 0, sizeof (pad1));
                for (int k = 0; k < kB1; ++k) pad1[k] = atR (base + k);
                FastRealFft<kN1>::rfft (pad1, &b.h1R[(size_t) ((m * kP1 + p) * kK1)]);
            }

            for (int q = 0; q < b.numP2; ++q)
            {
                const int base = 512 + q * kB2;
                std::memset (pad2, 0, sizeof (pad2));
                for (int k = 0; k < kB2; ++k) pad2[k] = atL (base + k);
                FastRealFft<kN2>::rfft (pad2, &b.h2L[(size_t) ((m * b.numP2 + q) * kK2)]);

                std::memset (pad2, 0, sizeof (pad2));
                for (int k = 0; k < kB2; ++k) pad2[k] = atR (base + k);
                FastRealFft<kN2>::rfft (pad2, &b.h2R[(size_t) ((m * b.numP2 + q) * kK2)]);
            }
        }

        b.blend.prepare (poses.data(), M);

        // Precompute exact offline frequency-envelope safety cap gamma_max in [1/|S|, 1.0] for every compound multi-axis corner
        for (float& g : b.cornerGamma) g = 1.0f;
        if (mixLike != nullptr)
        {
            const int likeIdx = (mixLikeBankIdx >= 0 && mixLikeBankIdx < kNumBanks)
                              ? mixLikeBankIdx
                              : mixLike->activeBank.load (std::memory_order_acquire);
            const auto& like = *mixLike->banks[(size_t) likeIdx];
            std::copy (std::begin (like.cornerGamma), std::end (like.cornerGamma), std::begin (b.cornerGamma));
        }
        else if (b.blend.points <= 0 && M > 2 && maxLen > 0)
        {
            int envN = 4096;
            while (envN < maxLen && envN < 65536) envN <<= 1;
            const int envK = envN / 2 + 1;
            std::vector<std::vector<cf>> spL ((size_t) M, std::vector<cf> ((size_t) envK)), spR ((size_t) M, std::vector<cf> ((size_t) envK));
            std::vector<cf> fftBuf ((size_t) envN);
            auto rfftEnv = [&] (const std::vector<float>& src, std::vector<cf>& out)
            {
                constexpr double kEnvPi = 3.14159265358979323846;
                for (int i = 0; i < envN; ++i)
                    fftBuf[(size_t) i] = cf (i < (int) src.size() ? src[(size_t) i] : 0.0f, 0.0f);
                for (int i = 1, j = 0; i < envN; ++i)
                {
                    int bit = envN >> 1;
                    for (; j & bit; bit >>= 1) j ^= bit;
                    j ^= bit;
                    if (i < j) std::swap (fftBuf[(size_t) i], fftBuf[(size_t) j]);
                }
                for (int len = 2; len <= envN; len <<= 1)
                {
                    const int half = len >> 1;
                    const double ang = -2.0 * kEnvPi / (double) len;
                    const double wLenRe = std::cos (ang), wLenIm = std::sin (ang);
                    for (int i = 0; i < envN; i += len)
                    {
                        double wRe = 1.0, wIm = 0.0;
                        for (int j = 0; j < half; ++j)
                        {
                            const cf w ((float) wRe, (float) wIm);
                            const cf u = fftBuf[(size_t) (i + j)];
                            const cf v = fftBuf[(size_t) (i + j + half)] * w;
                            fftBuf[(size_t) (i + j)]        = u + v;
                            fftBuf[(size_t) (i + j + half)] = u - v;
                            const double nextRe = wRe * wLenRe - wIm * wLenIm;
                            wIm = wRe * wLenIm + wIm * wLenRe;
                            wRe = nextRe;
                        }
                    }
                }
                for (int k = 0; k < envK; ++k)
                    out[(size_t) k] = fftBuf[(size_t) k];
            };
            std::vector<float> envLimL ((size_t) envK, 1.0e-6f), envLimR ((size_t) envK, 1.0e-6f);
            for (int m = 0; m < M; ++m)
            {
                const auto& srcL = poses[(size_t) m].hd;
                const auto& srcR = poses[(size_t) m].hdR.empty() ? srcL : poses[(size_t) m].hdR;
                rfftEnv (srcL, spL[(size_t) m]);
                rfftEnv (srcR, spR[(size_t) m]);

                for (int k = 0; k < envK; ++k)
                {
                    envLimL[(size_t) k] = std::max (envLimL[(size_t) k], std::abs (spL[(size_t) m][(size_t) k]));
                    envLimR[(size_t) k] = std::max (envLimR[(size_t) k], std::abs (spR[(size_t) m][(size_t) k]));
                }
            }
            // Allow at most +0.5 dB (1.059x) envelope headroom over the individual poses' spectral envelope
            for (int k = 0; k < envK; ++k)
            {
                envLimL[(size_t) k] *= 1.05925f;
                envLimR[(size_t) k] *= 1.05925f;
            }

            std::vector<int> centerIndices = { 0 };
            for (int m = 1; m < M; ++m)
                if (poses[(size_t) m].kind == kPoseCenterTracked)
                    centerIndices.push_back (m);

            for (uint32_t mask = 1u; mask < 32u; ++mask)
            {
                if (((mask & 0x03u) == 0x03u) || ((mask & 0x18u) == 0x18u)) continue;   // mutually exclusive yawL+yawR or shiftL+shiftR
                std::vector<int> actIdx;
                for (int m = 1; m < M; ++m)
                {
                    const uint32_t kd = poses[(size_t) m].kind;
                    if (kd >= 1u && kd <= 5u && ((mask & (1u << (kd - 1u))) != 0u))
                        actIdx.push_back (m);
                }
                if (actIdx.size() <= 1) continue;

                float gSafe = 1.0f;
                const float gFloor = 1.0f / (float) actIdx.size();
                for (int cIdx : centerIndices)
                {
                    for (int k = 0; k < envK; ++k)
                    {
                        auto boundChannel = [&] (const std::vector<std::vector<cf>>& sp, float R)
                        {
                            const cf c = sp[(size_t) cIdx][(size_t) k];
                            cf d (0.0f, 0.0f);
                            for (int m : actIdx) d += (sp[(size_t) m][(size_t) k] - c);
                            const float d2 = std::norm (d);
                            if (d2 <= 1.0e-12f) return;
                            const float c2 = std::norm (c);
                            const float r2 = R * R;
                            if (c2 >= r2) return;
                            const float re = c.real() * d.real() + c.imag() * d.imag();
                            const float disc = re * re + d2 * (r2 - c2);
                            const float gMax = (-re + std::sqrt (std::max (0.0f, disc))) / d2;
                            if (gMax < gSafe) gSafe = gMax;
                        };
                        boundChannel (spL, envLimL[(size_t) k]);
                        boundChannel (spR, envLimR[(size_t) k]);
                    }
                }
                // Monotonicity across all lower-dimensional face subsets guarantees every vertex of [0,1]^|S| stays inside +0.5 dB
                for (uint32_t sub = (mask - 1u) & mask; sub > 0u; sub = (sub - 1u) & mask)
                    gSafe = std::min (gSafe, b.cornerGamma[sub]);
                b.cornerGamma[mask] = std::clamp (gSafe, gFloor, 1.0f);
            }
        }

        // Seed per-bank targetWeights from the latest tracked head pose so bank swaps while stationary never go stale
        seedBankTargetWeights (b,
                               lastPoseXCm.load (std::memory_order_relaxed),
                               lastPoseZCm.load (std::memory_order_relaxed),
                               lastPoseYawDeg.load (std::memory_order_relaxed),
                               lastPoseTrackedHi.load (std::memory_order_relaxed),
                               lastPoseCamDistCm.load (std::memory_order_relaxed),
                               lastPoseYCm.load (std::memory_order_relaxed));

        b.generation = nextBankGen.fetch_add (1u, std::memory_order_relaxed) + 1u;
        return nextIdx;
    }

    void commitStagedBank (int stagedIdx) noexcept
    {
        if (stagedIdx >= 0 && stagedIdx < kNumBanks)
            activeBank.store (stagedIdx, std::memory_order_seq_cst);
    }

    // Convenience single-convolver load + publish (wraps stagePoseBank + commitStagedBank).
    void loadPoseBank (const std::vector<PoseFilterTapSet>& poses, const DynamicSideConvolver* mixLike = nullptr,
                       int latencySamples = 0, bool splitBass = false)
    {
        commitStagedBank (stagePoseBank (poses, mixLike, latencySamples, -1, splitBass));
    }

    int getNumPoses() const noexcept
    {
        return banks[(size_t) activeBank.load (std::memory_order_acquire)]->numPoses;
    }

    int  getPos2() const noexcept                { return pos2; }
    bool isCold() const noexcept                 { return cachedH1Gen == 0; }
    int  getCurrentBankLatency() const noexcept  { return banks[(size_t) curAudioBank]->latencySamples; }
    int  getPendingBankLatency() const noexcept  { return banks[(size_t) activeBank.load (std::memory_order_acquire)]->latencySamples; }
    bool isCurrentBankSplitBass() const noexcept { return banks[(size_t) curAudioBank]->splitBass; }
    bool hasPendingBankSwap() const noexcept     { return activeBank.load (std::memory_order_acquire) != curAudioBank; }

    // cameraDistCm > 0: yawDeg is what a webcam that far from the zero reads; 0: it is the rotation in the room
    void setTargetPose (float xCm, float zCm, float yawDeg, bool trackedHiBand = false, float cameraDistCm = 0.0f, float yCm = 0.0f) noexcept
    {
        lastPoseXCm.store (xCm, std::memory_order_relaxed);
        lastPoseYCm.store (yCm, std::memory_order_relaxed);
        lastPoseZCm.store (zCm, std::memory_order_relaxed);
        lastPoseYawDeg.store (yawDeg, std::memory_order_relaxed);
        lastPoseTrackedHi.store (trackedHiBand, std::memory_order_relaxed);
        lastPoseCamDistCm.store (cameraDistCm, std::memory_order_relaxed);

        // Publish-confirm hazard handshake guarantees writer never recycles bIdx while seeding weights
        int bIdx = activeBank.load (std::memory_order_seq_cst);
        for (;;)
        {
            poseReadingBank.store (bIdx, std::memory_order_seq_cst);
            const int confirm = activeBank.load (std::memory_order_seq_cst);
            if (confirm == bIdx) break;
            bIdx = confirm;
        }
        seedBankTargetWeights (*banks[(size_t) bIdx], xCm, zCm, yawDeg, trackedHiBand, cameraDistCm, yCm);
        const int audIdx = audioReadingBank.load (std::memory_order_seq_cst);
        if (audIdx >= 0 && audIdx < kNumBanks && audIdx != bIdx)
        {
            poseReadingBank.store (audIdx, std::memory_order_seq_cst);
            if (audioReadingBank.load (std::memory_order_seq_cst) == audIdx)
                seedBankTargetWeights (*banks[(size_t) audIdx], xCm, zCm, yawDeg, trackedHiBand, cameraDistCm, yCm);
        }
        poseReadingBank.store (-1, std::memory_order_seq_cst);
    }

    // Processes `n` mono side input samples `inSide[0..n-1]` -> stereo side outputs `outL[0..n-1], outR[0..n-1]`
    void process (const float* inSide, float* outL, float* outR, int n) noexcept
    {
        if (n <= 0) return;
        if (cachedH1Gen == 0)
        {
            fetchActiveAndPin();
            const auto& cb0 = *banks[(size_t) curAudioBank];
            if (cb0.numPoses > 0)
                coldStartBank (cb0);
        }
        else
        {
            audioReadingBank.store (curAudioBank, std::memory_order_seq_cst);
        }

        if (banks[(size_t) curAudioBank]->numPoses <= 0
            && banks[(size_t) activeBank.load (std::memory_order_acquire)]->numPoses <= 0)
        {
            std::memset (outL, 0, (size_t) n * sizeof (float));
            std::memset (outR, 0, (size_t) n * sizeof (float));
            return;
        }

        for (int i = 0; i < n; ++i)
        {
            // Because kB2 (512) == 8 * kB1 (64), pos2 == kB2 ALWAYS coincides with pos1 == kB1:
            // re-read & pin activeBank via seq_cst handshake right at the swap boundary (never uses a stale reqIdx!).
            if (pos2 == kB2 && activeBank.load (std::memory_order_acquire) != curAudioBank)
                fetchActiveAndPin();
            const auto& b = *banks[(size_t) curAudioBank];

            // Trigger Stage 1 (every 64 samples, right before sample pos1==0 of the new 64-sample sub-block)
            if (pos1 == kB1)
            {
                stepStage1 (b);
                pos1 = 0;
            }
            // Trigger Stage 2 (every 512 samples, right before sample pos2==0 of the new 512-sample block)
            if (pos2 == kB2)
            {
                stepStage2 (b);
                pos2 = 0;
            }

            const float x = inSide[i];

            // Double-mirrored 64-sample ring for branch-free contiguous SIMD dot product
            xHist0[pos0]        = x;
            xHist0[pos0 + kB0]  = x;
            const float* xp = &xHist0[pos0 + 1];   // xp[0] = x[n-63] .. xp[63] = x[n]
            pos0 = (pos0 + 1) & (kB0 - 1);

            if (b.numPoses > 0)
            {
                float dirL = 0.0f, dirR = 0.0f;
                evalDirectHead (xp, pos1, dirL, dirR);
                outL[i] = dirL + outStage1L[pos1] + s2->outStage2L[pos2];
                outR[i] = dirR + outStage1R[pos1] + s2->outStage2R[pos2];
            }
            else
            {
                outL[i] = 0.0f;
                outR[i] = 0.0f;
            }

            curBlk1[pos1] = x;
            s2->curBlk2[pos2] = x;

            ++pos1;
            ++pos2;
        }
    }

    // Lockstep dual-convolver processing on identical mono side input `inSide`:
    // computes forward rfft<128> and rfft<1024> ONCE per block and shares x1Ring/x2Ring/xHist0 directly with `companion`
    // (and optional lockstep HighPhaseT*, eliminating its forward FFT-128 & synchronizing bank swaps at pos2 == kB2).
    template <typename HighPhaseT = std::nullptr_t>
    void processPair (const float* inSide, float* outL, float* outR,
                      DynamicSideConvolver& companion, float* compL, float* compR, int n,
                      HighPhaseT* highPhase = nullptr,
                      const std::atomic<uint64_t>* commitSeq = nullptr) noexcept
    {
        if (n <= 0) return;
        const bool coldCanSwap = (commitSeq == nullptr) || ((commitSeq->load (std::memory_order_seq_cst) & 1ull) == 0ull);
        if (cachedH1Gen == 0)
        {
            if (coldCanSwap) fetchActiveAndPin();
            else             audioReadingBank.store (curAudioBank, std::memory_order_seq_cst);
            const auto& b0 = *banks[(size_t) curAudioBank];
            if (b0.numPoses > 0) coldStartBank (b0);
        }
        else
        {
            audioReadingBank.store (curAudioBank, std::memory_order_seq_cst);
        }
        if (companion.cachedH1Gen == 0)
        {
            if (coldCanSwap) companion.fetchActiveAndPin();
            else             companion.audioReadingBank.store (companion.curAudioBank, std::memory_order_seq_cst);
            const auto& cb0 = *companion.banks[(size_t) companion.curAudioBank];
            if (cb0.numPoses > 0) companion.coldStartBank (cb0);
        }
        else
        {
            companion.audioReadingBank.store (companion.curAudioBank, std::memory_order_seq_cst);
        }

        if (banks[(size_t) curAudioBank]->numPoses <= 0
            && banks[(size_t) activeBank.load (std::memory_order_acquire)]->numPoses <= 0)
        {
            std::memset (outL,  0, (size_t) n * sizeof (float));
            std::memset (outR,  0, (size_t) n * sizeof (float));
            std::memset (compL, 0, (size_t) n * sizeof (float));
            std::memset (compR, 0, (size_t) n * sizeof (float));
            return;
        }

        for (int i = 0; i < n; ++i)
        {
            const bool atStage2Boundary = (pos2 == kB2);
            bool swapAllowed = false;
            if (atStage2Boundary)
            {
                swapAllowed = (commitSeq == nullptr) || ((commitSeq->load (std::memory_order_seq_cst) & 1ull) == 0ull);
                if (swapAllowed)
                {
                    if (activeBank.load (std::memory_order_acquire) != curAudioBank)
                        fetchActiveAndPin();
                    if (companion.activeBank.load (std::memory_order_acquire) != companion.curAudioBank)
                        companion.fetchActiveAndPin();
                }
            }
            const auto& b  = *banks[(size_t) curAudioBank];
            const auto& cb = *companion.banks[(size_t) companion.curAudioBank];
            const bool hasComp = (cb.numPoses > 0);

            if (pos1 == kB1)
            {
                stepStage1 (b);
                if (hasComp)
                    companion.stepStage1WithSharedRing (cb, x1Ring, w1);
                if constexpr (! std::is_same_v<HighPhaseT, std::nullptr_t>)
                {
                    if (highPhase != nullptr)
                        highPhase->stepSharedBlock64 (x1Ring[(size_t) w1].data(), atStage2Boundary && swapAllowed);
                }
                pos1 = 0;
                companion.pos1 = 0;
            }
            if (atStage2Boundary)
            {
                stepStage2 (b);
                if (hasComp)
                    companion.stepStage2WithSharedRing (cb, x2Ring, w2);
                pos2 = 0;
                companion.pos2 = 0;
            }

            const float x = inSide[i];
            xHist0[pos0]        = x;
            xHist0[pos0 + kB0]  = x;
            const float* xp = &xHist0[pos0 + 1];
            pos0 = (pos0 + 1) & (kB0 - 1);

            curBlk1[pos1] = x;
            s2->curBlk2[pos2] = x;
            if (b.numPoses > 0)
            {
                float dirL = 0.0f, dirR = 0.0f;
                evalDirectHead (xp, pos1, dirL, dirR);
                outL[i] = dirL + outStage1L[pos1] + s2->outStage2L[pos2];
                outR[i] = dirR + outStage1R[pos1] + s2->outStage2R[pos2];
                if constexpr (! std::is_same_v<HighPhaseT, std::nullptr_t>)
                {
                    if (highPhase != nullptr)
                        highPhase->addSample (xp, pos1, outL[i], outR[i]);
                }
            }
            else
            {
                outL[i] = 0.0f;
                outR[i] = 0.0f;
            }

            if (hasComp)
            {
                float cDirL = 0.0f, cDirR = 0.0f;
                companion.evalDirectHead (xp, pos1, cDirL, cDirR);
                compL[i] = cDirL + companion.outStage1L[pos1] + companion.s2->outStage2L[pos2];
                compR[i] = cDirR + companion.outStage1R[pos1] + companion.s2->outStage2R[pos2];
            }
            else
            {
                compL[i] = 0.0f;
                compR[i] = 0.0f;
            }

            ++pos1;
            ++pos2;
            companion.pos1 = pos1;
            companion.pos2 = pos2;
        }
    }

    // v1.14.0 Lockstep triple-convolver processing on identical mono side input `inSide`:
    // computes forward rfft<128> and rfft<1024> ONCE per block and shares x1Ring/x2Ring/xHist0 directly across
    // primary (high XTC), companion1 (90-350 Hz upper bass), companion2 (<90 Hz sub-bass), and optional HighPhaseT*.
    template <typename HighPhaseT = std::nullptr_t>
    void processTriple (const float* inSide, float* outL, float* outR,
                        DynamicSideConvolver& comp1, float* c1L, float* c1R,
                        DynamicSideConvolver& comp2, float* c2L, float* c2R, int n,
                        HighPhaseT* highPhase = nullptr,
                        const std::atomic<uint64_t>* commitSeq = nullptr) noexcept
    {
        if (n <= 0) return;
        const bool coldCanSwap = (commitSeq == nullptr) || ((commitSeq->load (std::memory_order_seq_cst) & 1ull) == 0ull);
        auto prime = [coldCanSwap] (DynamicSideConvolver& c) noexcept
        {
            if (c.cachedH1Gen == 0)
            {
                if (coldCanSwap) c.fetchActiveAndPin();
                else             c.audioReadingBank.store (c.curAudioBank, std::memory_order_seq_cst);
                const auto& b0 = *c.banks[(size_t) c.curAudioBank];
                if (b0.numPoses > 0) c.coldStartBank (b0);
            }
            else
            {
                c.audioReadingBank.store (c.curAudioBank, std::memory_order_seq_cst);
            }
        };
        prime (*this);
        prime (comp1);
        prime (comp2);

        if (banks[(size_t) curAudioBank]->numPoses <= 0
            && banks[(size_t) activeBank.load (std::memory_order_acquire)]->numPoses <= 0)
        {
            std::memset (outL, 0, (size_t) n * sizeof (float));
            std::memset (outR, 0, (size_t) n * sizeof (float));
            std::memset (c1L,  0, (size_t) n * sizeof (float));
            std::memset (c1R,  0, (size_t) n * sizeof (float));
            std::memset (c2L,  0, (size_t) n * sizeof (float));
            std::memset (c2R,  0, (size_t) n * sizeof (float));
            return;
        }

        for (int i = 0; i < n; ++i)
        {
            const bool atStage2Boundary = (pos2 == kB2);
            bool swapAllowed = false;
            if (atStage2Boundary)
            {
                swapAllowed = (commitSeq == nullptr) || ((commitSeq->load (std::memory_order_seq_cst) & 1ull) == 0ull);
                if (swapAllowed)
                {
                    if (activeBank.load (std::memory_order_acquire) != curAudioBank)
                        fetchActiveAndPin();
                    if (comp1.activeBank.load (std::memory_order_acquire) != comp1.curAudioBank)
                        comp1.fetchActiveAndPin();
                    if (comp2.activeBank.load (std::memory_order_acquire) != comp2.curAudioBank)
                        comp2.fetchActiveAndPin();
                }
            }
            const auto& b   = *banks[(size_t) curAudioBank];
            const auto& cb1 = *comp1.banks[(size_t) comp1.curAudioBank];
            const auto& cb2 = *comp2.banks[(size_t) comp2.curAudioBank];
            const bool has1 = (cb1.numPoses > 0);
            const bool has2 = (cb2.numPoses > 0);

            if (pos1 == kB1)
            {
                stepStage1 (b);
                if (has1) comp1.stepStage1WithSharedRing (cb1, x1Ring, w1);
                if (has2) comp2.stepStage1WithSharedRing (cb2, x1Ring, w1);
                if constexpr (! std::is_same_v<HighPhaseT, std::nullptr_t>)
                {
                    if (highPhase != nullptr)
                        highPhase->stepSharedBlock64 (x1Ring[(size_t) w1].data(), atStage2Boundary && swapAllowed);
                }
                pos1 = 0;
                comp1.pos1 = 0;
                comp2.pos1 = 0;
            }
            if (atStage2Boundary)
            {
                stepStage2 (b);
                if (has1) comp1.stepStage2WithSharedRing (cb1, x2Ring, w2);
                if (has2) comp2.stepStage2WithSharedRing (cb2, x2Ring, w2);
                pos2 = 0;
                comp1.pos2 = 0;
                comp2.pos2 = 0;
            }

            const float x = inSide[i];
            xHist0[pos0]        = x;
            xHist0[pos0 + kB0]  = x;
            const float* xp = &xHist0[pos0 + 1];
            pos0 = (pos0 + 1) & (kB0 - 1);

            curBlk1[pos1] = x;
            s2->curBlk2[pos2] = x;
            if (b.numPoses > 0)
            {
                float dirL = 0.0f, dirR = 0.0f;
                evalDirectHead (xp, pos1, dirL, dirR);
                outL[i] = dirL + outStage1L[pos1] + s2->outStage2L[pos2];
                outR[i] = dirR + outStage1R[pos1] + s2->outStage2R[pos2];
                if constexpr (! std::is_same_v<HighPhaseT, std::nullptr_t>)
                {
                    if (highPhase != nullptr)
                        highPhase->addSample (xp, pos1, outL[i], outR[i]);
                }
            }
            else
            {
                outL[i] = 0.0f;
                outR[i] = 0.0f;
            }

            if (has1)
            {
                float dL = 0.0f, dR = 0.0f;
                comp1.evalDirectHead (xp, pos1, dL, dR);
                c1L[i] = dL + comp1.outStage1L[pos1] + comp1.s2->outStage2L[pos2];
                c1R[i] = dR + comp1.outStage1R[pos1] + comp1.s2->outStage2R[pos2];
            }
            else
            {
                c1L[i] = 0.0f;
                c1R[i] = 0.0f;
            }

            if (has2)
            {
                float dL = 0.0f, dR = 0.0f;
                comp2.evalDirectHead (xp, pos1, dL, dR);
                c2L[i] = dL + comp2.outStage1L[pos1] + comp2.s2->outStage2L[pos2];
                c2R[i] = dR + comp2.outStage1R[pos1] + comp2.s2->outStage2R[pos2];
            }
            else
            {
                c2L[i] = 0.0f;
                c2R[i] = 0.0f;
            }

            ++pos1;
            ++pos2;
            comp1.pos1 = pos1; comp1.pos2 = pos2;
            comp2.pos1 = pos1; comp2.pos2 = pos2;
        }
    }

private:
    using WeightArr = std::array<float, kMaxPoseBins>;

    struct ScopedSlotGuard
    {
        std::atomic<int>& slot;
        ScopedSlotGuard (std::atomic<int>& s, int idx) noexcept : slot (s) { slot.store (idx, std::memory_order_release); }
        ~ScopedSlotGuard() noexcept { slot.store (-1, std::memory_order_release); }
    };

    static void seedBankTargetWeights (FilterBank& b, float xCm, float zCm, float yawDeg,
                                       bool trackedHiBand, float cameraDistCm, float yCm) noexcept
    {
        float w[kMaxPoseBins] = {};
        if (b.numPoses <= 0)
        {
            w[0] = 1.0f;
        }
        else if (b.blend.points >= 1)
        {
            int centre = 0;
            for (int m = 1; trackedHiBand && m < b.numPoses; ++m)
                if (b.meta[(size_t) m].kind == kPoseCenterTracked) { centre = m; break; }
            b.blend.weights (xCm, yCm, zCm, cameraDistCm > 0.0f ? roomYawDeg (yawDeg, xCm, zCm, cameraDistCm) : yawDeg, w, centre);
        }
        else
        {
            computePoseWeights (b.meta.data(), b.numPoses, xCm, zCm, usableYawDeg (yawDeg), w, trackedHiBand, b.cornerGamma);
        }
        for (int m = 0; m < kMaxPoseBins; ++m)
            b.targetWeights[(size_t) m].store (w[m], std::memory_order_relaxed);
    }

    static void readTargetWeights (const FilterBank& b, WeightArr& dst) noexcept
    {
        const int M = b.numPoses;
        float sum = 0.0f;
        for (int m = 0; m < kMaxPoseBins; ++m)
        {
            const float v = (m < M) ? b.targetWeights[(size_t) m].load (std::memory_order_relaxed) : 0.0f;
            dst[(size_t) m] = v;
            sum += v;
        }
        if (M > 0 && std::abs (1.0f - sum) > 1.0e-5f)
            dst[0] += (1.0f - sum);
    }

    void coldStartBank (const FilterBank& b) noexcept
    {
        readTargetWeights (b, curWeights);
        cachedH1Weights = curWeights;
        cachedH2Weights = curWeights;
        refreshDirectHead (b, curWeights, curHeadRevL, curHeadRevR);
        prevHeadRevL = curHeadRevL;
        prevHeadRevR = curHeadRevR;
        headCrossfading = false;
        blendStage1Spectra (b, curWeights, s2->blendedH1L[curH1Slot].data(), s2->blendedH1R[curH1Slot].data());
        cachedH1Gen = b.generation;
        blendStage2Spectra (b, curWeights, s2->blendedH2L[s2->curH2Slot], s2->blendedH2R[s2->curH2Slot]);
        s2->cachedNumP2 = b.numP2;
        s2->cachedH2Gen = b.generation;
    }

    inline void evalDirectHead (const float* xp, int subPos, float& dirL, float& dirR) const noexcept
    {
        static_assert (kB0 % 8 == 0, "kB0 must be a multiple of 8 for SSE2 direct head");
       #if defined (_M_X64) || defined (__SSE2__)
        if (! headCrossfading)
        {
            const float* hL = curHeadRevL.data();
            const float* hR = curHeadRevR.data();
            __m128 aL0 = _mm_setzero_ps(), aL1 = _mm_setzero_ps();
            __m128 aR0 = _mm_setzero_ps(), aR1 = _mm_setzero_ps();
            for (int k = 0; k < kB0; k += 8)
            {
                const __m128 x0 = _mm_loadu_ps (xp + k);
                const __m128 x1 = _mm_loadu_ps (xp + k + 4);
                aL0 = _mm_add_ps (aL0, _mm_mul_ps (x0, _mm_loadu_ps (hL + k)));
                aL1 = _mm_add_ps (aL1, _mm_mul_ps (x1, _mm_loadu_ps (hL + k + 4)));
                aR0 = _mm_add_ps (aR0, _mm_mul_ps (x0, _mm_loadu_ps (hR + k)));
                aR1 = _mm_add_ps (aR1, _mm_mul_ps (x1, _mm_loadu_ps (hR + k + 4)));
            }
            alignas (16) float vL[4], vR[4];
            _mm_store_ps (vL, _mm_add_ps (aL0, aL1));
            _mm_store_ps (vR, _mm_add_ps (aR0, aR1));
            dirL = (vL[0] + vL[1]) + (vL[2] + vL[3]);
            dirR = (vR[0] + vR[1]) + (vR[2] + vR[3]);
        }
        else
        {
            const float mix = ((float) subPos + 0.5f) * (1.0f / (float) kB1);
            const float om  = 1.0f - mix;
            const float* pHL = prevHeadRevL.data(), * pHR = prevHeadRevR.data();
            const float* nHL = curHeadRevL.data(),  * nHR = curHeadRevR.data();
            __m128 pL0 = _mm_setzero_ps(), pR0 = _mm_setzero_ps(), nL0 = _mm_setzero_ps(), nR0 = _mm_setzero_ps();
            for (int k = 0; k < kB0; k += 4)
            {
                const __m128 x0 = _mm_loadu_ps (xp + k);
                pL0 = _mm_add_ps (pL0, _mm_mul_ps (x0, _mm_loadu_ps (pHL + k)));
                pR0 = _mm_add_ps (pR0, _mm_mul_ps (x0, _mm_loadu_ps (pHR + k)));
                nL0 = _mm_add_ps (nL0, _mm_mul_ps (x0, _mm_loadu_ps (nHL + k)));
                nR0 = _mm_add_ps (nR0, _mm_mul_ps (x0, _mm_loadu_ps (nHR + k)));
            }
            alignas (16) float vpL[4], vpR[4], vnL[4], vnR[4];
            _mm_store_ps (vpL, pL0); _mm_store_ps (vpR, pR0);
            _mm_store_ps (vnL, nL0); _mm_store_ps (vnR, nR0);
            const float pLs = (vpL[0] + vpL[1]) + (vpL[2] + vpL[3]);
            const float pRs = (vpR[0] + vpR[1]) + (vpR[2] + vpR[3]);
            const float nLs = (vnL[0] + vnL[1]) + (vnL[2] + vnL[3]);
            const float nRs = (vnR[0] + vnR[1]) + (vnR[2] + vnR[3]);
            dirL = om * pLs + mix * nLs;
            dirR = om * pRs + mix * nRs;
        }
       #else
        if (! headCrossfading)
        {
            float dL = 0.0f, dR = 0.0f;
            for (int k = 0; k < kB0; ++k)
            {
                dL += xp[k] * curHeadRevL[(size_t) k];
                dR += xp[k] * curHeadRevR[(size_t) k];
            }
            dirL = dL; dirR = dR;
        }
        else
        {
            const float mix = ((float) subPos + 0.5f) * (1.0f / (float) kB1);
            const float om  = 1.0f - mix;
            float nL = 0.0f, nR = 0.0f, pL = 0.0f, pR = 0.0f;
            for (int k = 0; k < kB0; ++k)
            {
                const float xk = xp[k];
                pL += xk * prevHeadRevL[(size_t) k];
                pR += xk * prevHeadRevR[(size_t) k];
                nL += xk * curHeadRevL[(size_t) k];
                nR += xk * curHeadRevR[(size_t) k];
            }
            dirL = om * pL + mix * nL;
            dirR = om * pR + mix * nR;
        }
       #endif
    }

    static float weightL1Diff (const WeightArr& a, const WeightArr& b, int M) noexcept
    {
        float d = 0.0f;
        for (int m = 0; m < M; ++m) d += std::abs (a[(size_t) m] - b[(size_t) m]);
        return d;
    }

    static void refreshDirectHead (const FilterBank& b, const WeightArr& w,
                                   std::array<float, kB0>& dstL, std::array<float, kB0>& dstR) noexcept
    {
        dstL.fill (0.0f);
        dstR.fill (0.0f);
        for (int m = 0; m < b.numPoses; ++m)
        {
            const float wm = w[(size_t) m];
            if (std::abs (wm) <= 1.0e-7f) continue;
            for (int k = 0; k < kB0; ++k)
            {
                dstL[(size_t) k] += wm * b.headRevL[m][k];
                dstR[(size_t) k] += wm * b.headRevR[m][k];
            }
        }
    }

    static void blendStage1Spectra (const FilterBank& b, const WeightArr& w, cf* dstL, cf* dstR) noexcept
    {
        constexpr int total = kP1 * kK1;
        std::fill (dstL, dstL + total, cf (0.0f, 0.0f));
        std::fill (dstR, dstR + total, cf (0.0f, 0.0f));
        for (int m = 0; m < b.numPoses; ++m)
        {
            const float wm = w[(size_t) m];
            if (std::abs (wm) <= 1.0e-6f) continue;
            const cf* srcL = &b.h1L[(size_t) (m * total)];
            const cf* srcR = &b.h1R[(size_t) (m * total)];
            int idx = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            const __m128 vW = _mm_set1_ps (wm);
            float* dL = reinterpret_cast<float*> (dstL);
            float* dR = reinterpret_cast<float*> (dstR);
            const float* sL = reinterpret_cast<const float*> (srcL);
            const float* sR = reinterpret_cast<const float*> (srcR);
            for (; idx + 2 <= total; idx += 2)
            {
                _mm_storeu_ps (dL + 2 * idx, _mm_add_ps (_mm_loadu_ps (dL + 2 * idx), _mm_mul_ps (vW, _mm_loadu_ps (sL + 2 * idx))));
                _mm_storeu_ps (dR + 2 * idx, _mm_add_ps (_mm_loadu_ps (dR + 2 * idx), _mm_mul_ps (vW, _mm_loadu_ps (sR + 2 * idx))));
            }
           #endif
            for (; idx < total; ++idx)
            {
                dstL[idx] += wm * srcL[idx];
                dstR[idx] += wm * srcR[idx];
            }
        }
    }

    static void evalStage1Cached (const std::vector<std::array<cf, kK1>>& ring1, int ringW1,
                                  const cf* h1L, const cf* h1R, float* dst64L, float* dst64R) noexcept
    {
        cf accL[kK1] = {}, accR[kK1] = {};
        for (int p = 0; p < kP1; ++p)
        {
            const auto& X = ring1[(size_t) ((ringW1 - p) & (kRing1 - 1))];
            const cf* hL = &h1L[(size_t) (p * kK1)];
            const cf* hR = &h1R[(size_t) (p * kK1)];
            int k = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            const __m128 negRe = _mm_setr_ps (-0.0f, 0.0f, -0.0f, 0.0f);
            float* aLf = reinterpret_cast<float*> (accL);
            float* aRf = reinterpret_cast<float*> (accR);
            const float* xf  = reinterpret_cast<const float*> (X.data());
            const float* hLf = reinterpret_cast<const float*> (hL);
            const float* hRf = reinterpret_cast<const float*> (hR);
            for (; k + 2 <= kK1; k += 2)
            {
                const __m128 xv  = _mm_loadu_ps (xf + 2 * k);
                const __m128 xr  = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (2, 2, 0, 0));
                const __m128 xi  = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (3, 3, 1, 1));
                const __m128 hl  = _mm_loadu_ps (hLf + 2 * k);
                const __m128 hr  = _mm_loadu_ps (hRf + 2 * k);
                const __m128 hlF = _mm_shuffle_ps (hl, hl, _MM_SHUFFLE (2, 3, 0, 1));
                const __m128 hrF = _mm_shuffle_ps (hr, hr, _MM_SHUFFLE (2, 3, 0, 1));
                const __m128 mL  = _mm_add_ps (_mm_mul_ps (xr, hl), _mm_xor_ps (_mm_mul_ps (xi, hlF), negRe));
                const __m128 mR  = _mm_add_ps (_mm_mul_ps (xr, hr), _mm_xor_ps (_mm_mul_ps (xi, hrF), negRe));
                _mm_storeu_ps (aLf + 2 * k, _mm_add_ps (_mm_loadu_ps (aLf + 2 * k), mL));
                _mm_storeu_ps (aRf + 2 * k, _mm_add_ps (_mm_loadu_ps (aRf + 2 * k), mR));
            }
           #endif
            for (; k < kK1; ++k)
            {
                accL[k] += X[(size_t) k] * hL[k];
                accR[k] += X[(size_t) k] * hR[k];
            }
        }
        float td[kN1];
        FastRealFft<kN1>::irfft (accL, td);
        std::memcpy (dst64L, td + kB1, kB1 * sizeof (float));
        FastRealFft<kN1>::irfft (accR, td);
        std::memcpy (dst64R, td + kB1, kB1 * sizeof (float));
    }

    void stepStage1WithSharedRing (const FilterBank& b, const std::vector<std::array<cf, kK1>>& ring1, int ringW1) noexcept
    {
        if (b.numPoses <= 0)
        {
            std::memset (outStage1L, 0, sizeof (outStage1L));
            std::memset (outStage1R, 0, sizeof (outStage1R));
            return;
        }
        WeightArr tgt {};
        readTargetWeights (b, tgt);
        const bool bankFresh = (cachedH1Gen != b.generation);
        if (bankFresh)
        {
            const bool canCrossfade = (cachedH1Gen != 0);
            curWeights = tgt;
            if (canCrossfade)
            {
                prevHeadRevL = curHeadRevL;
                prevHeadRevR = curHeadRevR;
                refreshDirectHead (b, curWeights, curHeadRevL, curHeadRevR);
                curH1Slot ^= 1;   // previous slot still holds old bank's Stage-1 spectra!
                blendStage1Spectra (b, curWeights, s2->blendedH1L[curH1Slot].data(), s2->blendedH1R[curH1Slot].data());
                cachedH1Weights = curWeights;
                cachedH1Gen = b.generation;
                headCrossfading = true;
            }
            else
            {
                refreshDirectHead (b, curWeights, curHeadRevL, curHeadRevR);
                prevHeadRevL = curHeadRevL;
                prevHeadRevR = curHeadRevR;
                blendStage1Spectra (b, curWeights, s2->blendedH1L[curH1Slot].data(), s2->blendedH1R[curH1Slot].data());
                cachedH1Weights = curWeights;
                cachedH1Gen = b.generation;
                headCrossfading = false;
            }
        }
        else
        {
            if (weightL1Diff (curWeights, tgt, b.numPoses) <= 2.0e-4f)
            {
                curWeights = tgt;
            }
            else
            {
                float sumW = 0.0f;
                for (int m = 0; m < b.numPoses; ++m)
                {
                    curWeights[(size_t) m] += weightStepAlpha * (tgt[(size_t) m] - curWeights[(size_t) m]);
                    if (std::abs (curWeights[(size_t) m]) < 1.0e-6f) curWeights[(size_t) m] = 0.0f;
                    sumW += curWeights[(size_t) m];
                }
                const float corr = 1.0f - sumW;
                if (std::abs (corr) > 1.0e-6f)
                    curWeights[0] += corr;
            }

            headCrossfading = (b.numPoses > 1 && weightL1Diff (curWeights, cachedH1Weights, b.numPoses) > 1.0e-5f);
            if (headCrossfading)
            {
                prevHeadRevL = curHeadRevL;
                prevHeadRevR = curHeadRevR;
                refreshDirectHead (b, curWeights, curHeadRevL, curHeadRevR);
                curH1Slot ^= 1;
                blendStage1Spectra (b, curWeights, s2->blendedH1L[curH1Slot].data(), s2->blendedH1R[curH1Slot].data());
                cachedH1Weights = curWeights;
            }
        }

        if (! headCrossfading)
        {
            evalStage1Cached (ring1, ringW1, s2->blendedH1L[curH1Slot].data(), s2->blendedH1R[curH1Slot].data(), outStage1L, outStage1R);
        }
        else
        {
            const int prevSlot = curH1Slot ^ 1;
            float oldL[kB1], oldR[kB1], newL[kB1], newR[kB1];
            evalStage1Cached (ring1, ringW1, s2->blendedH1L[prevSlot].data(),  s2->blendedH1R[prevSlot].data(),  oldL, oldR);
            evalStage1Cached (ring1, ringW1, s2->blendedH1L[curH1Slot].data(), s2->blendedH1R[curH1Slot].data(), newL, newR);
            for (int r = 0; r < kB1; ++r)
            {
                const float mix = ((float) r + 0.5f) * (1.0f / (float) kB1);
                outStage1L[r] = (1.0f - mix) * oldL[r] + mix * newL[r];
                outStage1R[r] = (1.0f - mix) * oldR[r] + mix * newR[r];
            }
        }
    }

    void stepStage1 (const FilterBank& b) noexcept
    {
        float in128[kN1];
        std::memcpy (in128,       prevBlk1, kB1 * sizeof (float));
        std::memcpy (in128 + kB1, curBlk1,  kB1 * sizeof (float));
        std::memcpy (prevBlk1,    curBlk1,  kB1 * sizeof (float));

        w1 = (w1 + 1) & (kRing1 - 1);
        FastRealFft<kN1>::rfft (in128, x1Ring[(size_t) w1].data());
        stepStage1WithSharedRing (b, x1Ring, w1);
    }

    static void blendStage2Spectra (const FilterBank& b, const WeightArr& w, cf* dstL, cf* dstR) noexcept
    {
        const int total = b.numP2 * kK2;
        if (total <= 0) return;
        std::fill (dstL, dstL + total, cf (0.0f, 0.0f));
        std::fill (dstR, dstR + total, cf (0.0f, 0.0f));
        for (int m = 0; m < b.numPoses; ++m)
        {
            const float wm = w[(size_t) m];
            if (std::abs (wm) <= 1.0e-6f) continue;
            const cf* srcL = &b.h2L[(size_t) (m * total)];
            const cf* srcR = &b.h2R[(size_t) (m * total)];
            int idx = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            const __m128 vW = _mm_set1_ps (wm);
            float* dL = reinterpret_cast<float*> (dstL);
            float* dR = reinterpret_cast<float*> (dstR);
            const float* sL = reinterpret_cast<const float*> (srcL);
            const float* sR = reinterpret_cast<const float*> (srcR);
            for (; idx + 2 <= total; idx += 2)
            {
                _mm_storeu_ps (dL + 2 * idx, _mm_add_ps (_mm_loadu_ps (dL + 2 * idx), _mm_mul_ps (vW, _mm_loadu_ps (sL + 2 * idx))));
                _mm_storeu_ps (dR + 2 * idx, _mm_add_ps (_mm_loadu_ps (dR + 2 * idx), _mm_mul_ps (vW, _mm_loadu_ps (sR + 2 * idx))));
            }
           #endif
            for (; idx < total; ++idx)
            {
                dstL[idx] += wm * srcL[idx];
                dstR[idx] += wm * srcR[idx];
            }
        }
    }

    void evalStage2Cached (int numP2, const std::vector<std::array<cf, kK2>>& ring2, int ringW2,
                           const cf* h2L, const cf* h2R, float* dst512L, float* dst512R) noexcept
    {
        if (numP2 <= 0)
        {
            std::memset (dst512L, 0, kB2 * sizeof (float));
            std::memset (dst512R, 0, kB2 * sizeof (float));
            return;
        }
        auto* accL = s2->accL;
        auto* accR = s2->accR;
        for (int k = 0; k < kK2; ++k) { accL[k] = cf (0.0f, 0.0f); accR[k] = cf (0.0f, 0.0f); }
        for (int q = 0; q < numP2; ++q)
        {
            const auto& X = ring2[(size_t) ((ringW2 - q) & (kRing2 - 1))];
            const cf* hL = &h2L[(size_t) (q * kK2)];
            const cf* hR = &h2R[(size_t) (q * kK2)];
            int k = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            const __m128 negRe = _mm_setr_ps (-0.0f, 0.0f, -0.0f, 0.0f);
            float* aLf = reinterpret_cast<float*> (accL);
            float* aRf = reinterpret_cast<float*> (accR);
            const float* xf  = reinterpret_cast<const float*> (X.data());
            const float* hLf = reinterpret_cast<const float*> (hL);
            const float* hRf = reinterpret_cast<const float*> (hR);
            for (; k + 2 <= kK2; k += 2)
            {
                const __m128 xv  = _mm_loadu_ps (xf + 2 * k);
                const __m128 xr  = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (2, 2, 0, 0));
                const __m128 xi  = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (3, 3, 1, 1));
                const __m128 hl  = _mm_loadu_ps (hLf + 2 * k);
                const __m128 hr  = _mm_loadu_ps (hRf + 2 * k);
                const __m128 hlF = _mm_shuffle_ps (hl, hl, _MM_SHUFFLE (2, 3, 0, 1));
                const __m128 hrF = _mm_shuffle_ps (hr, hr, _MM_SHUFFLE (2, 3, 0, 1));
                const __m128 mL  = _mm_add_ps (_mm_mul_ps (xr, hl), _mm_xor_ps (_mm_mul_ps (xi, hlF), negRe));
                const __m128 mR  = _mm_add_ps (_mm_mul_ps (xr, hr), _mm_xor_ps (_mm_mul_ps (xi, hrF), negRe));
                _mm_storeu_ps (aLf + 2 * k, _mm_add_ps (_mm_loadu_ps (aLf + 2 * k), mL));
                _mm_storeu_ps (aRf + 2 * k, _mm_add_ps (_mm_loadu_ps (aRf + 2 * k), mR));
            }
           #endif
            for (; k < kK2; ++k)
            {
                accL[k] += X[(size_t) k] * hL[k];
                accR[k] += X[(size_t) k] * hR[k];
            }
        }
        FastRealFft<kN2>::irfft (accL, s2->td2);
        std::memcpy (dst512L, s2->td2 + kB2, kB2 * sizeof (float));
        FastRealFft<kN2>::irfft (accR, s2->td2);
        std::memcpy (dst512R, s2->td2 + kB2, kB2 * sizeof (float));
    }

    void stepStage2WithSharedRing (const FilterBank& b, const std::vector<std::array<cf, kK2>>& ring2, int ringW2) noexcept
    {
        if (b.numPoses <= 0)
        {
            std::memset (s2->outStage2L, 0, sizeof (s2->outStage2L));
            std::memset (s2->outStage2R, 0, sizeof (s2->outStage2R));
            return;
        }
        const bool bankFresh = (s2->cachedH2Gen != b.generation);
        const bool xfadeBank = (bankFresh && s2->cachedH2Gen != 0);
        const bool xfadePose = (! bankFresh && b.numPoses > 1 && weightL1Diff (curWeights, cachedH2Weights, b.numPoses) > 1.0e-5f);
        if (bankFresh && ! xfadeBank)
        {
            blendStage2Spectra (b, curWeights, s2->blendedH2L[s2->curH2Slot], s2->blendedH2R[s2->curH2Slot]);
            cachedH2Weights = curWeights;
            s2->cachedNumP2 = b.numP2;
            s2->cachedH2Gen = b.generation;
            evalStage2Cached (b.numP2, ring2, ringW2, s2->blendedH2L[s2->curH2Slot], s2->blendedH2R[s2->curH2Slot],
                              s2->outStage2L, s2->outStage2R);
        }
        else if (! xfadeBank && ! xfadePose)
        {
            // Stationary pose: 0 pose-blending FLOPs; cachedH2Weights stays anchored to the blended slot!
            evalStage2Cached (b.numP2, ring2, ringW2, s2->blendedH2L[s2->curH2Slot], s2->blendedH2R[s2->curH2Slot],
                              s2->outStage2L, s2->outStage2R);
        }
        else
        {
            const int prevSlot  = s2->curH2Slot;
            const int prevNumP2 = s2->cachedNumP2;
            s2->curH2Slot ^= 1;
            blendStage2Spectra (b, curWeights, s2->blendedH2L[s2->curH2Slot], s2->blendedH2R[s2->curH2Slot]);
            cachedH2Weights = curWeights;
            s2->cachedNumP2 = b.numP2;
            s2->cachedH2Gen = b.generation;
            evalStage2Cached (prevNumP2, ring2, ringW2, s2->blendedH2L[prevSlot],      s2->blendedH2R[prevSlot],      s2->oldL, s2->oldR);
            evalStage2Cached (b.numP2,   ring2, ringW2, s2->blendedH2L[s2->curH2Slot], s2->blendedH2R[s2->curH2Slot], s2->newL, s2->newR);
            for (int r = 0; r < kB2; ++r)
            {
                const float mix = ((float) r + 0.5f) * (1.0f / (float) kB2);
                s2->outStage2L[r] = (1.0f - mix) * s2->oldL[r] + mix * s2->newL[r];
                s2->outStage2R[r] = (1.0f - mix) * s2->oldR[r] + mix * s2->newR[r];
            }
        }
    }

    void stepStage2 (const FilterBank& b) noexcept
    {
        std::memcpy (s2->in1024,       s2->prevBlk2, kB2 * sizeof (float));
        std::memcpy (s2->in1024 + kB2, s2->curBlk2,  kB2 * sizeof (float));
        std::memcpy (s2->prevBlk2,     s2->curBlk2,  kB2 * sizeof (float));

        w2 = (w2 + 1) & (kRing2 - 1);
        FastRealFft<kN2>::rfft (s2->in1024, x2Ring[(size_t) w2].data());
        stepStage2WithSharedRing (b, x2Ring, w2);
    }

    // Wait-free seq_cst hazard-pointer publish-confirm handshake for audio-thread bank switching
    int fetchActiveAndPin() noexcept
    {
        int idx = activeBank.load (std::memory_order_seq_cst);
        for (;;)
        {
            audioReadingBank.store (idx, std::memory_order_seq_cst);
            const int confirm = activeBank.load (std::memory_order_seq_cst);
            if (confirm == idx)
            {
                curAudioBank = idx;
                return idx;
            }
            idx = confirm;
        }
    }

    std::vector<std::unique_ptr<FilterBank>> banks;
    std::mutex            writerMutex;
    std::atomic<uint64_t> nextBankGen { 0 };
    std::atomic<int>  activeBank { 0 };
    std::atomic<int>  audioReadingBank { 0 };
    std::atomic<int>  poseReadingBank { -1 };
    int               curAudioBank = 0;

    std::atomic<float> lastPoseXCm { 0.0f }, lastPoseYCm { 0.0f }, lastPoseZCm { 0.0f };
    std::atomic<float> lastPoseYawDeg { 0.0f }, lastPoseCamDistCm { 0.0f };
    std::atomic<bool>  lastPoseTrackedHi { false };

    double sr = 48000.0;
    float  weightStepAlpha = 0.05f;
    bool   headCrossfading = false;

    WeightArr curWeights {}, cachedH1Weights {}, cachedH2Weights {};
    std::array<float, kB0> curHeadRevL {}, curHeadRevR {}, prevHeadRevL {}, prevHeadRevR {};
    int      curH1Slot   = 0;
    uint64_t cachedH1Gen = 0;

    float xHist0[2 * kB0] = {};
    int   pos0 = 0;

    float prevBlk1[kB1] = {}, curBlk1[kB1] = {};
    float outStage1L[kB1] = {}, outStage1R[kB1] = {};
    std::vector<std::array<cf, kK1>> x1Ring;
    int   pos1 = 0, w1 = 0;

    std::vector<std::array<cf, kK2>> x2Ring;
    std::unique_ptr<Stage2Scratch>   s2;
    int   pos2 = 0, w2 = 0;
};

//------------------------------------------------------------------------------
// Zero-Base-Latency Causal Sub-Sample Speaker Wavefront Pre-Compensator
//==============================================================================
// Zero-Added-Latency Fractional Speaker Wavefront Tracker (Time-of-Flight + 1/r Level Alignment)
// Uses a 32-tap Kaiser-windowed sinc polyphase fractional delay (512 phases + linear sub-phase interpolation,
// +-0.006 dB flatness across 20 Hz - 16 kHz and +-0.008 dB to 20 kHz @ 48 kHz) whose 16-sample centering
// lookahead is absorbed inside the existing 1.5 ms limiter lookahead budget (total latency unchanged = 9.50 ms!).
class SpeakerWavefrontTracker
{
public:
    static constexpr int kRingSize     = 4096;  // supports up to 352.8/384 kHz (lowAlignLookahead=1024 + >3000 samples headroom)
    static constexpr int kRingMask     = kRingSize - 1;
    static constexpr int kSincTaps     = 32;
    static constexpr int kSincHalfTaps = 16;    // m in [-15 .. +16], causal whenever baseDelaySamples >= 15
    static constexpr int kPolyPhases   = 512;

    struct SincPolyphaseTable
    {
        float h[kPolyPhases + 1][kSincTaps];

        static double besselI0 (double x) noexcept
        {
            double s = 1.0, t = 1.0;
            for (int k = 1; t > 1.0e-13 * s && k < 64; ++k)
            {
                t *= (x * x) / (4.0 * (double) k * (double) k);
                s += t;
            }
            return s;
        }

        SincPolyphaseTable() noexcept
        {
            constexpr double kSincPi = 3.14159265358979323846;
            constexpr double kBeta   = 6.2;   // +-0.0058 dB 20 Hz-16 kHz (@44.1/48k), +-0.0077 dB to 20 kHz (@48k)
            const double invI0 = 1.0 / besselI0 (kBeta);
            for (int p = 0; p <= kPolyPhases; ++p)
            {
                const double mu = (double) p / (double) kPolyPhases;
                double row[kSincTaps];
                double sum = 0.0;
                for (int k = 0; k < kSincTaps; ++k)
                {
                    const int m = k - (kSincHalfTaps - 1);   // m = -15 .. +16
                    const double t = (double) m - mu;
                    const double u = t / (double) kSincHalfTaps;
                    const double win = std::abs (u) <= 1.0
                        ? besselI0 (kBeta * std::sqrt (std::max (0.0, 1.0 - u * u))) * invI0
                        : 0.0;
                    const double s = std::abs (t) < 1.0e-12 ? 1.0 : std::sin (kSincPi * t) / (kSincPi * t);
                    row[k] = s * win;
                    sum += row[k];
                }
                const double invSum = 1.0 / sum;
                for (int k = 0; k < kSincTaps; ++k)
                    h[p][k] = (float) (row[k] * invSum);
            }
        }
    };

    static const SincPolyphaseTable& sincTable() noexcept
    {
        static const SincPolyphaseTable kTable;
        return kTable;
    }

    SpeakerWavefrontTracker()
        : ringL (kRingSize, 0.0f),
          ringR (kRingSize, 0.0f)
    {
        (void) sincTable();
    }

    // Natural top (2026-12-23): align the loudspeakers only below about 1.1 kHz.
    // Delaying the whole near loudspeaker also delays the centre sound. Sitting beside the zero, the two arrivals then
    // cancel at the same 1.3-2 kHz in both ears, while with XTC off the dips fall on different frequencies in each ear:
    // voices and guitars in the middle lost 1.3-3.2 dB at 0.9-2.2 kHz the moment XTC was switched on (up to 5 dB in one
    // third of an octave; the user's own ears, 5-15 cm to the side). Hearing places a sound by its time difference below
    // about 1.5 kHz and the filters cancel only below 1.25 kHz, so above that nothing is delayed: every loudspeaker
    // plays exactly what it plays with XTC off, wherever the head is and whatever the camera thinks. The delay is taken
    // back by phase alone (mixing a delayed and an undelayed copy would cut a hole at the crossover), which needs
    // lowAlignLookahead() samples of look-ahead on top of the sinc's.
    // The slope (lowAlignShare in HeadAlign.h) leaves everything from 1.7 kHz up clean by 55-70 dB.
    static constexpr int    kLowAlignSteps   = 30;

    static int lowAlignLookahead (double sampleRate) noexcept
    {
        int scale = 1;
        while (sampleRate > 48000.0 * scale * 1.5) scale *= 2;
        return 128 * scale;
    }

    void prepare (double sampleRate, int baseLookaheadSamples = kSincHalfTaps, bool alignLowOnly = false, bool delayOnlyLowCap = false)
    {
        sr = std::max (8000.0, sampleRate);
        lowOnly = alignLowOnly;
        delayOnlyCap = delayOnlyLowCap && ! alignLowOnly;
        baseDelaySamples = std::clamp (baseLookaheadSamples, 0, lowOnly ? 4096 : 64);
        if (lowOnly)
        {
            sharedLowTable = getOrBuildLowAlignTable (sr, baseDelaySamples);
            lowTaps        = sharedLowTable->lowTaps;
            lowStepSmp     = sharedLowTable->lowStepSmp;
            lowL.assign ((size_t) (2 * lowTaps), 0.0f);
            lowR.assign ((size_t) (2 * lowTaps), 0.0f);
            gBlend.assign ((size_t) lowTaps, 0.0f);
            cachedAbsDiff  = -1.0f;
            lowPos         = 0;
        }
        // 4.5 ms smooth per-sample delay glide + Doppler-free slew cap (d(tau)/dt = v/c <= 48 cm/s, sample-rate invariant)
        alpha = 1.0f - std::exp (-1.0f / (0.0045f * (float) sr));
        maxDeltaPerSample = 0.0014f;
        maxDelaySamples   = std::max (0.0f, (float) (kRingSize - baseDelaySamples - kSincTaps - 8));
        reset();
    }

    int getBaseLatency() const noexcept { return baseDelaySamples; }

    void reset() noexcept
    {
        std::fill (ringL.begin(), ringL.end(), 0.0f);
        std::fill (ringR.begin(), ringR.end(), 0.0f);
        std::fill (lowL.begin(), lowL.end(), 0.0f);
        std::fill (lowR.begin(), lowR.end(), 0.0f);
        lowPos     = 0;
        writePos   = 0;
        curDiffSmp = 0.0f;
        tgtDiffSmp = 0.0f;
        cachedAbsDiff = -1.0f;
        curGainL = 1.0f; curGainR = 1.0f;
        tgtGainL = 1.0f; tgtGainR = 1.0f;
    }

    // Clears audio delay rings after sustained digital silence while keeping tracked target delay/gain ready!
    void clearSignalHistory() noexcept
    {
        std::fill (ringL.begin(), ringL.end(), 0.0f);
        std::fill (ringR.begin(), ringR.end(), 0.0f);
        std::fill (lowL.begin(), lowL.end(), 0.0f);
        std::fill (lowR.begin(), lowR.end(), 0.0f);
        lowPos     = 0;
        writePos   = 0;
        curDiffSmp = tgtDiffSmp;
        curGainL   = tgtGainL;
        curGainR   = tgtGainR;
    }

    // Safe only when audio rings are empty (waking from deep silence): snaps delay/gain to latest tracked pose.
    void snapToTarget() noexcept
    {
        curDiffSmp = tgtDiffSmp;
        curGainL   = tgtGainL;
        curGainR   = tgtGainR;
    }

    // Updates target wavefront delay & 1/r level balance from tracked head center (xCm: +right, zCm: +forward)
    void setHeadOffset (bool active, float xCm, float zCm, double speakerDistCm = 200.0, double halfAngleDeg = 25.9) noexcept
    {
        if (! active || ! std::isfinite (xCm) || ! std::isfinite (zCm)
            || ! std::isfinite (speakerDistCm) || ! std::isfinite (halfAngleDeg))
        {
            tgtDiffSmp = 0.0f;
            tgtGainL   = 1.0f;
            tgtGainR   = 1.0f;
            return;
        }
        constexpr double deg2rad = 3.14159265358979323846 / 180.0;
        const double spkX = speakerDistCm * std::sin (halfAngleDeg * deg2rad);
        const double spkZ = speakerDistCm * std::cos (halfAngleDeg * deg2rad);
        const double x = std::clamp ((double) xCm, -65.0, 65.0);
        const double z = std::clamp ((double) zCm, -45.0, 75.0);       // the desk may stand 60 cm in front of the seat

        const double dL = std::hypot (spkX + x, std::max (35.0, spkZ - z));
        const double dR = std::hypot (spkX - x, std::max (35.0, spkZ - z));
        // Positive diffSec => Left speaker is farther (listener moved RIGHT) => delay closer Right speaker!
        const double diffSec = headDelaySeconds (x, z, speakerDistCm, halfAngleDeg);
        tgtDiffSmp = std::clamp ((float) (diffSec * sr), -maxDelaySamples, maxDelaySamples);
        if (lowOnly || delayOnlyCap)
        {
            const float most = (float) (kLowAlignMaxUs * 1.0e-6 * sr);
            tgtDiffSmp = std::clamp (tgtDiffSmp, -most, most);
            tgtGainL = tgtGainR = 1.0f;   // 0.4 dB at 10 cm: not worth a tilt between lows and highs
            return;
        }

        const double dMean = 0.5 * (dL + dR);
        float gL = std::clamp ((float) (dL / std::max (20.0, dMean)), 0.84f, 1.19f);
        float gR = std::clamp ((float) (dR / std::max (20.0, dMean)), 0.84f, 1.19f);
        const float pwrNorm = 1.0f / std::sqrt (0.5f * (gL * gL + gR * gR));
        tgtGainL = gL * pwrNorm;
        tgtGainR = gR * pwrNorm;
    }

    float getAppliedDelayDiffUs() const noexcept
    {
        return (float) ((double) curDiffSmp / sr * 1.0e6);
    }

    // 32-tap Kaiser-windowed sinc fractional delay around `baseDelay + extraDelaySamples` (extraDelaySamples >= 0).
    // Falls back to centered 4-point cubic Lagrange only if caller ever configured baseDelay < 15 (e.g. <16 kHz toy rate).
    static float readSinc32 (const float* ring, int wPos, int baseDelay, float extraDelaySamples) noexcept
    {
        if (! std::isfinite (extraDelaySamples) || extraDelaySamples <= 1.0e-7f)
            return ring[(wPos - baseDelay) & kRingMask];

        const float totalDelay = (float) baseDelay + extraDelaySamples;
        const int dInt = (int) std::floor (totalDelay);
        const float mu = std::clamp (totalDelay - (float) dInt, 0.0f, 1.0f);
        const int startLag = dInt - (kSincHalfTaps - 1);   // dInt - 15 >= 0 whenever baseDelay >= 15

        if (startLag < 0)
        {
            // Fallback only for extreme sub-20 kHz sample rates where baseDelay < 15
            const int i0 = std::max (0, dInt - 1);
            const float u = totalDelay - (float) i0;
            const float y0 = ring[(wPos - i0)     & kRingMask];
            const float y1 = ring[(wPos - i0 - 1) & kRingMask];
            const float y2 = ring[(wPos - i0 - 2) & kRingMask];
            const float y3 = ring[(wPos - i0 - 3) & kRingMask];
            const float um1 = u - 1.0f, um2 = u - 2.0f, um3 = u - 3.0f;
            return (-um1 * um2 * um3 * (1.0f / 6.0f)) * y0
                 + ( u   * um2 * um3 * 0.5f)          * y1
                 + (-u   * um1 * um3 * 0.5f)          * y2
                 + ( u   * um1 * um2 * (1.0f / 6.0f)) * y3;
        }

        const auto& tbl = sincTable();
        const float fp  = mu * (float) kPolyPhases;
        const int   p0  = std::clamp ((int) fp, 0, kPolyPhases - 1);
        const float frc = std::clamp (fp - (float) p0, 0.0f, 1.0f);
        const float* h0 = tbl.h[p0];
        const float* h1 = tbl.h[p0 + 1];

        const int firstIdx = (wPos - startLag) & kRingMask;
        float acc = 0.0f;
        if (firstIdx >= kSincTaps - 1)
        {
            const float* rp = ring + firstIdx;
            for (int k = 0; k < kSincTaps; ++k)
                acc += (h0[k] + frc * (h1[k] - h0[k])) * rp[-k];
        }
        else
        {
            for (int k = 0; k < kSincTaps; ++k)
                acc += (h0[k] + frc * (h1[k] - h0[k])) * ring[(firstIdx - k) & kRingMask];
        }
        return acc;
    }

    void processInPlace (float* L, float* R, int n) noexcept
    {
        if (lowOnly)
        {
            processLowOnly (L, R, n);
            return;
        }
        float* rL = ringL.data();
        float* rR = ringR.data();
        const int bDel = baseDelaySamples;
        // Fast bit-exact integer-delay path when tracking is off and settled at 0
        if (std::abs (tgtDiffSmp) <= 1.0e-6f && std::abs (curDiffSmp) <= 1.0e-6f
            && std::abs (tgtGainL - 1.0f) <= 1.0e-6f && std::abs (curGainL - 1.0f) <= 1.0e-6f)
        {
            curDiffSmp = 0.0f;
            curGainL = curGainR = 1.0f;
            for (int i = 0; i < n; ++i)
            {
                writePos = (writePos + 1) & kRingMask;
                rL[writePos] = L[i];
                rR[writePos] = R[i];
                L[i] = rL[(writePos - bDel) & kRingMask];
                R[i] = rR[(writePos - bDel) & kRingMask];
            }
            return;
        }

        for (int i = 0; i < n; ++i)
        {
            writePos = (writePos + 1) & kRingMask;
            rL[writePos] = L[i];
            rR[writePos] = R[i];

            const float step = std::clamp (alpha * (tgtDiffSmp - curDiffSmp), -maxDeltaPerSample, maxDeltaPerSample);
            curDiffSmp += step;
            curGainL   += alpha * (tgtGainL - curGainL);
            curGainR   += alpha * (tgtGainR - curGainR);

            const float dL = curDiffSmp < 0.0f ? -curDiffSmp : 0.0f;
            const float dR = curDiffSmp > 0.0f ?  curDiffSmp : 0.0f;

            L[i] = readSinc32 (rL, writePos, bDel, dL) * curGainL;
            R[i] = readSinc32 (rR, writePos, bDel, dR) * curGainR;
        }
    }

private:
    struct CachedLowAlignTable
    {
        double sr = 0.0;
        int    baseDelay = 0;
        int    lowTaps = 0;
        double lowStepSmp = 1.0;
        std::vector<float> table;
    };

    // Process-wide immutable low-align FIR table cache: avoids rebuilding 22 ms DFT tables on every prepareToPlay / Editor.exe Init
    static std::shared_ptr<const CachedLowAlignTable> getOrBuildLowAlignTable (double sr, int baseDelaySamples)
    {
        static std::mutex sMtx;
        static std::vector<std::shared_ptr<const CachedLowAlignTable>> sCache;
        {
            std::lock_guard<std::mutex> lk (sMtx);
            for (const auto& c : sCache)
                if (std::abs (c->sr - sr) < 0.5 && c->baseDelay == baseDelaySamples)
                    return c;
        }
        auto built = std::make_shared<CachedLowAlignTable>();
        built->sr = sr;
        built->baseDelay = baseDelaySamples;
        constexpr double pi = 3.14159265358979323846;
        const int scale = lowAlignLookahead (sr) / 128, nfft = 8192 * scale, base = baseDelaySamples;
        built->lowTaps = 2 * base;
        built->lowStepSmp = kLowAlignMaxUs * 1.0e-6 * sr / (double) kLowAlignSteps;
        std::vector<double> g ((size_t) (kLowAlignSteps + 1) * (size_t) built->lowTaps, 0.0);
        const int top = (int) ((kLowAlignHz + 6.0 * kLowAlignSigmaHz) / sr * nfft);
        for (int k = 1; k <= top; ++k)
        {
            const double f = (double) k * sr / (double) nfft, w = 2.0 * pi * (double) k / (double) nfft;
            const double share = lowAlignShare (f);
            const double turnRe = std::cos (w), turnIm = std::sin (w);
            const double sRe = std::cos (-w * base), sIm = std::sin (-w * base);
            for (int i = 1; i <= kLowAlignSteps; ++i)
            {
                const double ph = -w * built->lowStepSmp * (double) i * share;
                double re = (std::cos (ph) - 1.0) * 2.0 / nfft, im = std::sin (ph) * 2.0 / nfft;
                const double r0 = re * sRe - im * sIm;
                im = re * sIm + im * sRe;
                re = r0;
                double* row = g.data() + (size_t) i * (size_t) built->lowTaps;
                for (int m = 0; m < built->lowTaps; ++m)
                {
                    row[built->lowTaps - 1 - m] += re;
                    const double r1 = re * turnRe - im * turnIm;
                    im = re * turnIm + im * turnRe;
                    re = r1;
                }
            }
        }
        const int fade = 32 * scale;
        built->table.assign (g.size(), 0.0f);
        for (int i = 1; i <= kLowAlignSteps; ++i)
            for (int m = 0; m < built->lowTaps; ++m)
            {
                const int edge = std::min (m, built->lowTaps - 1 - m);
                const double win = edge < fade ? 0.5 - 0.5 * std::cos (pi * ((double) edge + 0.5) / (double) fade) : 1.0;
                const size_t at = (size_t) i * (size_t) built->lowTaps + (size_t) m;
                built->table[at] = (float) (g[at] * win);
            }
        std::lock_guard<std::mutex> lk (sMtx);
        for (const auto& c : sCache)
            if (std::abs (c->sr - sr) < 0.5 && c->baseDelay == baseDelaySamples)
                return c;
        if (sCache.size() < 8)
            sCache.push_back (built);
        return built;
    }

    void processLowOnly (float* L, float* R, int n) noexcept
    {
        if (! sharedLowTable || lowTaps <= 0)
            return;
        const int taps    = lowTaps;
        const int readOff = taps - 1 - baseDelaySamples;

        // Fast integer-delay path when head is centered (0 FIR FLOPs)
        if (tgtDiffSmp == 0.0f && std::abs (curDiffSmp) <= 1.0e-6f)
        {
            curDiffSmp = 0.0f;
            for (int i = 0; i < n; ++i)
            {
                lowPos = lowPos + 1 >= taps ? 0 : lowPos + 1;
                lowL[(size_t) lowPos] = lowL[(size_t) (lowPos + taps)] = L[i];
                lowR[(size_t) lowPos] = lowR[(size_t) (lowPos + taps)] = R[i];
                L[i] = lowL[(size_t) (lowPos + 1 + readOff)];
                R[i] = lowR[(size_t) (lowPos + 1 + readOff)];
            }
            return;
        }

        const float toSteps = (float) (1.0 / lowStepSmp);
        const float* tbl    = sharedLowTable->table.data();
        float* gB           = gBlend.data();

        for (int i = 0; i < n; ++i)
        {
            lowPos = lowPos + 1 >= taps ? 0 : lowPos + 1;   // every sample is kept twice, so the last lowTaps are always in one piece
            lowL[(size_t) lowPos] = lowL[(size_t) (lowPos + taps)] = L[i];
            lowR[(size_t) lowPos] = lowR[(size_t) (lowPos + taps)] = R[i];

            if (std::abs (tgtDiffSmp - curDiffSmp) <= 1.0e-6f)
                curDiffSmp = tgtDiffSmp;
            else
                curDiffSmp += std::clamp (alpha * (tgtDiffSmp - curDiffSmp), -maxDeltaPerSample, maxDeltaPerSample);

            const float* oldL = lowL.data() + lowPos + 1;      // oldest of the last lowTaps samples
            const float* oldR = lowR.data() + lowPos + 1;
            L[i] = oldL[readOff];
            R[i] = oldR[readOff];
            if (curDiffSmp == 0.0f)
                continue;

            const float absDiff = std::abs (curDiffSmp);
            if (! std::isfinite (absDiff))
            {
                curDiffSmp = 0.0f;
                continue;
            }
            if (cachedAbsDiff < 0.0f || std::abs (absDiff - cachedAbsDiff) >= (float) (0.002 * lowStepSmp))
            {
                cachedAbsDiff  = absDiff;
                const float at = std::clamp (absDiff * toSteps, 0.0f, (float) kLowAlignSteps);
                const int   lo = std::clamp ((int) at, 0, kLowAlignSteps - 1);
                const float fr = std::clamp (at - (float) lo, 0.0f, 1.0f);
                const float* g0 = tbl + (size_t) lo * (size_t) taps;
                const float* g1 = g0 + taps;
                int m = 0;
               #if defined (_M_X64) || defined (__SSE2__)
                const __m128 vFr = _mm_set1_ps (fr);
                for (; m + 4 <= taps; m += 4)
                {
                    const __m128 a = _mm_loadu_ps (g0 + m);
                    const __m128 b = _mm_loadu_ps (g1 + m);
                    _mm_storeu_ps (gB + m, _mm_add_ps (a, _mm_mul_ps (vFr, _mm_sub_ps (b, a))));
                }
               #endif
                for (; m < taps; ++m)
                    gB[m] = g0[m] + fr * (g1[m] - g0[m]);
            }

            const bool right = curDiffSmp > 0.0f;              // the right loudspeaker is the near one
            const float* x   = right ? oldR : oldL;
            float s = 0.0f;
            int m = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            __m128 acc0 = _mm_setzero_ps(), acc1 = _mm_setzero_ps();
            for (; m + 8 <= taps; m += 8)
            {
                acc0 = _mm_add_ps (acc0, _mm_mul_ps (_mm_loadu_ps (gB + m),     _mm_loadu_ps (x + m)));
                acc1 = _mm_add_ps (acc1, _mm_mul_ps (_mm_loadu_ps (gB + m + 4), _mm_loadu_ps (x + m + 4)));
            }
            alignas (16) float lane[4];
            _mm_store_ps (lane, _mm_add_ps (acc0, acc1));
            s = (lane[0] + lane[1]) + (lane[2] + lane[3]);
           #endif
            for (; m < taps; ++m)
                s += gB[m] * x[m];
            (right ? R[i] : L[i]) += s;
        }
    }

    double sr = 48000.0;
    bool   lowOnly = false;
    bool   delayOnlyCap = false;
    int    lowTaps = 0, lowPos = 0;
    double lowStepSmp = 1.0;
    std::shared_ptr<const CachedLowAlignTable> sharedLowTable;
    std::vector<float> lowL, lowR, gBlend;
    float  cachedAbsDiff = -1.0f;
    int    baseDelaySamples  = kSincHalfTaps;
    float  alpha = 0.001f;
    float  maxDeltaPerSample = 0.0014f;
    float  maxDelaySamples   = 900.0f;

    std::vector<float> ringL;
    std::vector<float> ringR;
    int   writePos = 0;

    float curDiffSmp = 0.0f, tgtDiffSmp = 0.0f;
    float curGainL = 1.0f, curGainR = 1.0f;
    float tgtGainL = 1.0f, tgtGainR = 1.0f;
};

//------------------------------------------------------------------------------
// v1.14.0 Upgrade #1: Zero-Latency Parallel Dynamic High-Band (1.4-5.2 kHz) Phase Lock Convolver.
//
// Runs in lockstep with DynamicSideConvolver on the identical mono side feed `dIn` (sharing its forward
// FFT-128 & xHist0 with 0 duplicate forward FFTs and lockstep bank swap at pos2 == 512), adding the
// smooth-POCS relative all-pass delta H_delta(dTau) = H_base * (H_rel(dTau) - 1) to (sbL, sbR):
//   - Exact 0 samples added latency (64 direct taps + sparse SSE2 overlap-save FFT-128 tail partitions)
//   - Continuous adjacent-slot linear interpolation across +-600 us (eliminates +-9.5 us quantization & fade lockout)
//   - Smooth cosine taper past +-600 us -> 0 at +-740 us (prevents out-of-span phase inversion)
//   - Center (dTau == 0 or head tracking OFF) is exact 0.000000 dB bypass (0 MACs, 0 IFFTs)
//   - Lock-free 3-bank atomic swap with 64-sample block crossfade (zero bank-swap pop, zero stale xRing burst)
class DynamicHighPhaseConvolver
{
public:
    static constexpr int kB        = 64;
    static constexpr int kN        = 128;
    static constexpr int kK        = kN / 2 + 1;   // 65 complex bins
    static constexpr int kMaxParts = 160;          // up to 10240 taps (covers up to 384 kHz Deep Bass)
    static constexpr int kMaxSlots = 105;          // up to 101 slots (+-600 us @ 12 us step)
    static constexpr int kNumBanks = 4;            // 4-slot pool eliminates writer/audio UAF races
    using cf = std::complex<float>;

    struct SlotFilter
    {
        bool active    = false;
        int  tailParts = 0;   // total tail partitions allocated
        int  firstPart = 0;   // first non-negligible tail partition (sparse SSE2 loop bound)
        int  lastPart  = 0;   // exclusive last non-negligible tail partition
        std::array<float, kB> h0RevL {};
        std::array<float, kB> h0RevR {};
        std::vector<std::array<cf, kK>> hSpecL;   // [tailParts]
        std::vector<std::array<cf, kK>> hSpecR;   // [tailParts]
    };

    struct PhaseBank
    {
        int stepUs     = 12;
        int halfSpan   = 0;
        int numSlots   = 0;
        int maxTail    = 0;
        std::vector<SlotFilter> slots;
    };

    DynamicHighPhaseConvolver()
    {
        for (auto& b : banks) b = std::make_unique<PhaseBank>();
        xRing.resize (kMaxParts);
        reset();
    }

    void prepare (double sampleRate)
    {
        sr = std::max (8000.0, sampleRate);
        // 14 ms smooth block-rate glide for continuous delay & wet-gain transitions (clickless enable/disable & taper)
        glideAlpha = 1.0f - std::exp (-(float) kB / (0.014f * (float) sr));
        reset();
    }

    void reset() noexcept
    {
        xHist0.fill (0.0f);
        prevBlk.fill (0.0f);
        curBlk.fill (0.0f);
        for (auto& x : xRing) x.fill (cf (0.0f, 0.0f));
        xRingZeroed = true;
        curH0RevL.fill (0.0f); curH0RevR.fill (0.0f);
        prevH0RevL.fill (0.0f); prevH0RevR.fill (0.0f);
        outCurL.fill (0.0f); outCurR.fill (0.0f);
        outPrevL.fill (0.0f); outPrevR.fill (0.0f);
        pos0 = 0; pos = 0; ringW = 0;
        curDelayUs = 0.0f; curWetGain = 0.0f;
        curMixActive = false; bankXfading = false; prevMixActive = false;
        curS0 = curS1 = -1; curW0 = curW1 = 0.0f;
        targetActive.store (false, std::memory_order_relaxed);
        targetDelayUs.store (0.0f, std::memory_order_relaxed);
    }

    void clearSignalHistory() noexcept
    {
        xHist0.fill (0.0f);
        prevBlk.fill (0.0f);
        curBlk.fill (0.0f);
        for (auto& x : xRing) x.fill (cf (0.0f, 0.0f));
        xRingZeroed = true;
        outCurL.fill (0.0f); outCurR.fill (0.0f);
        outPrevL.fill (0.0f); outPrevR.fill (0.0f);
        pos0 = 0; pos = 0; ringW = 0;
        snapToTarget();
    }

    void snapToTarget() noexcept
    {
        fetchActiveAndPin();
        const auto& b = *banks[(size_t) curAudioBank];
        bankXfading = false;
        prevMixActive = false;
        if (b.numSlots <= 0)
        {
            curDelayUs = 0.0f; curWetGain = 0.0f;
            curMixActive = false;
            curS0 = curS1 = -1; curW0 = curW1 = 0.0f;
            return;
        }
        float tgtUs = 0.0f, wantWet = 0.0f;
        computeTargetState (b, tgtUs, wantWet);
        curDelayUs = tgtUs;
        curWetGain = wantWet;
        refreshCurrentWeights (b);
    }

    // Background designer thread: pre-partitions all deltaL/deltaR slots into an idle slot (out of 4) without publishing yet.
    int stageTable (int stepUs, int halfSpan,
                    const std::vector<std::vector<float>>& deltaL,
                    const std::vector<std::vector<float>>& deltaR,
                    int shiftSamples = 0)
    {
        const std::lock_guard<std::mutex> lock (loadMutex);
        const int cur     = activeBank.load (std::memory_order_seq_cst);
        const int reading = audioReadingBank.load (std::memory_order_seq_cst);
        int nextIdx = (cur + 1) % kNumBanks;
        for (int c = 0; c < kNumBanks; ++c)
            if (c != cur && c != reading) { nextIdx = c; break; }

        auto& b = *banks[(size_t) nextIdx];
        const int nSlots = (stepUs > 0 && halfSpan >= 0 && (int) deltaL.size() == 2 * halfSpan + 1
                            && deltaR.size() == deltaL.size() && (int) deltaL.size() <= kMaxSlots)
                         ? (int) deltaL.size() : 0;
        b.stepUs   = std::max (1, stepUs);
        b.halfSpan = nSlots > 0 ? halfSpan : 0;
        b.numSlots = nSlots;
        b.maxTail  = 0;
        b.slots.assign ((size_t) nSlots, SlotFilter{});

        std::array<float, kN> pad {};
        auto shiftVec = [shiftSamples] (const std::vector<float>& src)
        {
            if (shiftSamples == 0 || src.empty()) return src;
            std::vector<float> out (src.size(), 0.0f);
            for (size_t i = 0; i < src.size(); ++i)
            {
                const int j = (int) i - shiftSamples;
                if (j >= 0 && j < (int) src.size()) out[i] = src[(size_t) j];
            }
            return out;
        };

        for (int s = 0; s < nSlots; ++s)
        {
            if (s == halfSpan || deltaL[(size_t) s].empty() || deltaR[(size_t) s].empty())
                continue;
            const auto dL = shiftVec (deltaL[(size_t) s]);
            const auto dR = shiftVec (deltaR[(size_t) s]);
            const int len = std::min ((int) std::max (dL.size(), dR.size()), kMaxParts * kB);
            if (len <= 0) continue;
            auto& sl = b.slots[(size_t) s];
            sl.active = true;
            sl.h0RevL.fill (0.0f);
            sl.h0RevR.fill (0.0f);
            for (int k = 0; k < kB; ++k)
            {
                if (k < (int) dL.size()) sl.h0RevL[(size_t) (kB - 1 - k)] = dL[(size_t) k];
                if (k < (int) dR.size()) sl.h0RevR[(size_t) (kB - 1 - k)] = dR[(size_t) k];
            }
            const int totalParts = (len + kB - 1) / kB;
            sl.tailParts = std::clamp (totalParts - 1, 0, kMaxParts - 1);
            sl.hSpecL.resize ((size_t) sl.tailParts);
            sl.hSpecR.resize ((size_t) sl.tailParts);
            int firstNz = sl.tailParts, lastNz = 0;
            for (int p = 0; p < sl.tailParts; ++p)
            {
                const int base = (p + 1) * kB;
                float partPeak = 0.0f;
                pad.fill (0.0f);
                for (int k = 0; k < kB && base + k < (int) dL.size(); ++k)
                {
                    pad[(size_t) k] = dL[(size_t) (base + k)];
                    partPeak = std::max (partPeak, std::abs (pad[(size_t) k]));
                }
                FastRealFft<kN>::rfft (pad.data(), sl.hSpecL[(size_t) p].data());
                pad.fill (0.0f);
                for (int k = 0; k < kB && base + k < (int) dR.size(); ++k)
                {
                    pad[(size_t) k] = dR[(size_t) (base + k)];
                    partPeak = std::max (partPeak, std::abs (pad[(size_t) k]));
                }
                FastRealFft<kN>::rfft (pad.data(), sl.hSpecR[(size_t) p].data());
                if (partPeak > 1.0e-6f)
                {
                    firstNz = std::min (firstNz, p);
                    lastNz  = p + 1;
                }
            }
            sl.firstPart = firstNz;
            sl.lastPart  = lastNz;
            b.maxTail = std::max (b.maxTail, sl.lastPart);
        }
        return nextIdx;
    }

    int stageClearTable()
    {
        return stageTable (12, 0, {}, {});
    }

    void commitStagedBank (int stagedIdx) noexcept
    {
        if (stagedIdx >= 0 && stagedIdx < kNumBanks)
            activeBank.store (stagedIdx, std::memory_order_seq_cst);
    }

    void loadTable (int stepUs, int halfSpan,
                    const std::vector<std::vector<float>>& deltaL,
                    const std::vector<std::vector<float>>& deltaR,
                    int shiftSamples = 0)
    {
        commitStagedBank (stageTable (stepUs, halfSpan, deltaL, deltaR, shiftSamples));
    }

    void clearTable()
    {
        commitStagedBank (stageClearTable());
    }

    // Audio-thread lock-free pose update (dTauUs > 0 when head shifted right, matching headDelaySeconds * 1e6)
    void setTargetDelayUs (bool active, float dTauUs) noexcept
    {
        targetActive.store (active && std::isfinite (dTauUs), std::memory_order_relaxed);
        targetDelayUs.store (std::isfinite (dTauUs) ? dTauUs : 0.0f, std::memory_order_relaxed);
    }

    // Lockstep 64-sample block step sharing DynamicSideConvolver's already-computed rfft<128> spectrum `newX1Spec65`
    // (0 forward FFTs, exact lockstep bank swap at pos2 == 512 with clickless 64-sample crossfade).
    void stepSharedBlock64 (const cf* newX1Spec65, bool allowBankSwap) noexcept
    {
        const int reqPeek = activeBank.load (std::memory_order_acquire);
        const bool curHas = (banks[(size_t) curAudioBank]->numSlots > 0);
        const bool reqHas = (banks[(size_t) reqPeek]->numSlots > 0);
        if (! curHas && ! reqHas)
        {
            if (! xRingZeroed)
            {
                for (auto& x : xRing) x.fill (cf (0.0f, 0.0f));
                ringW = 0;
                xRingZeroed = true;
            }
            curMixActive = prevMixActive = bankXfading = false;
            return;
        }
        // On transition from empty/disabled bank to populated bank, ensure ring has no stale audio before pushing current block
        if (! curHas && ! xRingZeroed)
        {
            for (auto& x : xRing) x.fill (cf (0.0f, 0.0f));
            ringW = 0;
            xRingZeroed = true;
        }
        // Always push into xRing (~40 ns memcpy) while active so re-enabling after center/off never replays stale ring history!
        std::memcpy (xRing[(size_t) ringW].data(), newX1Spec65, (size_t) kK * sizeof (cf));
        ringW = (ringW + 1) % kMaxParts;
        xRingZeroed = false;

        bankXfading = false;
        prevMixActive = false;

        if (curAudioBank != reqPeek && (allowBankSwap || ! curHas))
        {
            // Seamless 64-sample crossfade across live bank swap (e.g. Deep Bass or All-Pass toggle)
            if (curHas && curMixActive)
            {
                const auto& bOld = *banks[(size_t) curAudioBank];
                prevH0RevL = curH0RevL;
                prevH0RevR = curH0RevR;
                evalTailMix (bOld, curS0, curW0, curS1, curW1, outPrevL, outPrevR);
                prevMixActive = true;
                bankXfading   = true;
            }
            fetchActiveAndPin();
            const bool newHas = (banks[(size_t) curAudioBank]->numSlots > 0);
            if (! newHas)
            {
                for (auto& x : xRing) x.fill (cf (0.0f, 0.0f));
                ringW = 0;
                xRingZeroed = true;
                curMixActive = false;
                curS0 = curS1 = -1; curW0 = curW1 = 0.0f;
                outCurL.fill (0.0f); outCurR.fill (0.0f);
                return;
            }
            if (! curHas)
            {
                // Coming from empty bank: snap delay immediately to target and glide wet 0 -> wantWet
                float tgtUs = 0.0f, wantWet = 0.0f;
                computeTargetState (*banks[(size_t) curAudioBank], tgtUs, wantWet);
                curDelayUs = tgtUs;
                curWetGain = 0.0f;
            }
        }
        else
        {
            audioReadingBank.store (curAudioBank, std::memory_order_seq_cst);
        }

        const auto& b = *banks[(size_t) curAudioBank];
        if (b.numSlots <= 0)
        {
            curMixActive = false;
            return;
        }

        // Snapshot previous active weights so moving head / wet fade crossfades linearly across 64 samples (zero block-edge click!)
        const bool  oldMixActive = curMixActive;
        const int   oldS0 = curS0, oldS1 = curS1;
        const float oldW0 = curW0, oldW1 = curW1;
        std::array<float, kB> oldH0RevL {}, oldH0RevR {};
        if (! bankXfading && oldMixActive)
        {
            oldH0RevL = curH0RevL;
            oldH0RevR = curH0RevR;
        }

        float tgtUs = 0.0f, wantWet = 0.0f;
        computeTargetState (b, tgtUs, wantWet);
        // If re-entering from zero wet gain, snap delay directly to target so enabling off-center never chirps;
        // 39-5: while fading out (wantWet -> 0), hold curDelayUs steady so disabling off-center never produces an exit Doppler chirp!
        if (curWetGain <= 1.0e-5f && wantWet > 1.0e-5f)
            curDelayUs = tgtUs;
        else if (wantWet > 1.0e-5f)
            curDelayUs += glideAlpha * (tgtUs - curDelayUs);
        curWetGain += glideAlpha * (wantWet - curWetGain);
        if (std::abs (curWetGain - wantWet) < 1.0e-4f) curWetGain = wantWet;
        if (wantWet > 1.0e-5f && std::abs (curDelayUs - tgtUs) < 0.05f) curDelayUs = tgtUs;

        refreshCurrentWeights (b);
        if (! bankXfading)
        {
            const bool weightsChanged = (curMixActive != oldMixActive)
                                     || (curMixActive && (curS0 != oldS0 || curS1 != oldS1
                                                          || std::abs (curW0 - oldW0) > 1.0e-5f
                                                          || std::abs (curW1 - oldW1) > 1.0e-5f));
            if (weightsChanged)
            {
                if (oldMixActive)
                {
                    prevH0RevL = oldH0RevL;
                    prevH0RevR = oldH0RevR;
                    evalTailMix (b, oldS0, oldW0, oldS1, oldW1, outPrevL, outPrevR);
                    prevMixActive = true;
                }
                else
                {
                    prevMixActive = false;
                }
                bankXfading = true;
            }
        }
        if (curMixActive)
            evalTailMix (b, curS0, curW0, curS1, curW1, outCurL, outCurR);
        else if (bankXfading)
        {
            outCurL.fill (0.0f);
            outCurR.fill (0.0f);
        }
    }

    // Per-sample direct head + precomputed tail addition (shares DynamicSideConvolver's xHist0 pointer `xp64`)
    inline void addSample (const float* xp64, int posIn64, float& outL, float& outR) noexcept
    {
        if (! curMixActive && ! bankXfading)
            return;
        float yCL = 0.0f, yCR = 0.0f;
        if (curMixActive)
        {
            evalDirectArr (curH0RevL.data(), curH0RevR.data(), xp64, yCL, yCR);
            yCL += outCurL[(size_t) posIn64];
            yCR += outCurR[(size_t) posIn64];
        }
        if (bankXfading)
        {
            float yPL = 0.0f, yPR = 0.0f;
            if (prevMixActive)
            {
                evalDirectArr (prevH0RevL.data(), prevH0RevR.data(), xp64, yPL, yPR);
                yPL += outPrevL[(size_t) posIn64];
                yPR += outPrevR[(size_t) posIn64];
            }
            const float a = ((float) posIn64 + 0.5f) * (1.0f / (float) kB);
            outL += yPL + a * (yCL - yPL);
            outR += yPR + a * (yCR - yPR);
        }
        else
        {
            outL += yCL;
            outR += yCR;
        }
    }

    // Standalone processing path (for unit tests without a parent DynamicSideConvolver)
    void processAdd (const float* inSide, float* outL, float* outR, int n) noexcept
    {
        if (n <= 0) return;
        const int reqIdx = activeBank.load (std::memory_order_acquire);
        if (banks[(size_t) curAudioBank]->numSlots <= 0 && banks[(size_t) reqIdx]->numSlots <= 0)
            return;

        for (int i = 0; i < n; ++i)
        {
            if (pos == kB)
            {
                std::array<float, kN> in128 {};
                std::memcpy (in128.data(),      prevBlk.data(), (size_t) kB * sizeof (float));
                std::memcpy (in128.data() + kB, curBlk.data(),  (size_t) kB * sizeof (float));
                prevBlk = curBlk;
                std::array<cf, kK> spec65 {};
                FastRealFft<kN>::rfft (in128.data(), spec65.data());
                stepSharedBlock64 (spec65.data(), true);
                pos = 0;
            }
            const float x = inSide[i];
            xHist0[(size_t) pos0]        = x;
            xHist0[(size_t) (pos0 + kB)] = x;
            const float* xp = &xHist0[(size_t) (pos0 + 1)];
            pos0 = (pos0 + 1) & (kB - 1);
            curBlk[(size_t) pos] = x;

            addSample (xp, pos, outL[i], outR[i]);
            ++pos;
        }
    }

private:
    void computeTargetState (const PhaseBank& b, float& outTgtUs, float& outWantWet) const noexcept
    {
        const float maxUs = (float) (b.halfSpan * b.stepUs);
        const bool  act   = targetActive.load (std::memory_order_relaxed);
        const float rawUs = targetDelayUs.load (std::memory_order_relaxed);
        if (! act || maxUs <= 0.0f)
        {
            outTgtUs   = 0.0f;
            outWantWet = 0.0f;
            return;
        }
        const float absUs = std::abs (rawUs);
        // Smooth cosine taper beyond +-maxUs (600..740 us) prevents holding a stale wrong phase when far off-axis
        if (absUs <= maxUs)
            outWantWet = 1.0f;
        else if (absUs < maxUs + 140.0f)
            outWantWet = 0.5f + 0.5f * std::cos (3.14159265f * ((absUs - maxUs) / 140.0f));
        else
            outWantWet = 0.0f;
        outTgtUs = std::clamp (rawUs, -maxUs, maxUs);
    }

    void refreshCurrentWeights (const PhaseBank& b) noexcept
    {
        if (b.numSlots <= 0 || curWetGain <= 1.0e-5f)
        {
            curMixActive = false;
            curS0 = curS1 = -1; curW0 = curW1 = 0.0f;
            return;
        }
        const float fPos = std::clamp (curDelayUs / (float) b.stepUs + (float) b.halfSpan, 0.0f, (float) (b.numSlots - 1));
        const int   s0   = std::clamp ((int) std::floor (fPos), 0, b.numSlots - 1);
        const int   s1   = std::min (b.numSlots - 1, s0 + 1);
        const float fr   = (s1 != s0) ? std::clamp (fPos - (float) s0, 0.0f, 1.0f) : 0.0f;
        const float w0   = b.slots[(size_t) s0].active ? (curWetGain * (1.0f - fr)) : 0.0f;
        const float w1   = (s1 != s0 && b.slots[(size_t) s1].active) ? (curWetGain * fr) : 0.0f;
        curS0 = s0; curS1 = s1;
        curW0 = w0; curW1 = w1;
        curMixActive = (w0 > 1.0e-6f || w1 > 1.0e-6f);
        if (! curMixActive) return;

        if (w0 > 1.0e-6f && w1 > 1.0e-6f)
        {
            const auto& sl0 = b.slots[(size_t) s0];
            const auto& sl1 = b.slots[(size_t) s1];
            for (int k = 0; k < kB; ++k)
            {
                curH0RevL[(size_t) k] = w0 * sl0.h0RevL[(size_t) k] + w1 * sl1.h0RevL[(size_t) k];
                curH0RevR[(size_t) k] = w0 * sl0.h0RevR[(size_t) k] + w1 * sl1.h0RevR[(size_t) k];
            }
        }
        else
        {
            const auto& sl = (w0 > 1.0e-6f) ? b.slots[(size_t) s0] : b.slots[(size_t) s1];
            const float w  = (w0 > 1.0e-6f) ? w0 : w1;
            for (int k = 0; k < kB; ++k)
            {
                curH0RevL[(size_t) k] = w * sl.h0RevL[(size_t) k];
                curH0RevR[(size_t) k] = w * sl.h0RevR[(size_t) k];
            }
        }
    }

    static void evalDirectArr (const float* hL, const float* hR, const float* xp, float& outL, float& outR) noexcept
    {
        float sL = 0.0f, sR = 0.0f;
        int k = 0;
       #if defined (_M_X64) || defined (__SSE2__)
        __m128 aL = _mm_setzero_ps(), aR = _mm_setzero_ps();
        for (; k + 4 <= kB; k += 4)
        {
            const __m128 xv = _mm_loadu_ps (xp + k);
            aL = _mm_add_ps (aL, _mm_mul_ps (_mm_loadu_ps (hL + k), xv));
            aR = _mm_add_ps (aR, _mm_mul_ps (_mm_loadu_ps (hR + k), xv));
        }
        alignas (16) float tL[4], tR[4];
        _mm_store_ps (tL, aL); _mm_store_ps (tR, aR);
        sL = (tL[0] + tL[1]) + (tL[2] + tL[3]);
        sR = (tR[0] + tR[1]) + (tR[2] + tR[3]);
       #endif
        for (; k < kB; ++k) { sL += hL[k] * xp[k]; sR += hR[k] * xp[k]; }
        outL = sL; outR = sR;
    }

    void evalTailMix (const PhaseBank& b, int s0, float w0, int s1, float w1,
                      std::array<float, kB>& dstL, std::array<float, kB>& dstR) const noexcept
    {
        const bool a0 = (w0 > 1.0e-6f && s0 >= 0 && s0 < b.numSlots && b.slots[(size_t) s0].active);
        const bool a1 = (w1 > 1.0e-6f && s1 >= 0 && s1 < b.numSlots && b.slots[(size_t) s1].active);
        if (! a0 && ! a1)
        {
            dstL.fill (0.0f);
            dstR.fill (0.0f);
            return;
        }
        int pFirst = kMaxParts, pLast = 0;
        if (a0) { pFirst = std::min (pFirst, b.slots[(size_t) s0].firstPart); pLast = std::max (pLast, b.slots[(size_t) s0].lastPart); }
        if (a1) { pFirst = std::min (pFirst, b.slots[(size_t) s1].firstPart); pLast = std::max (pLast, b.slots[(size_t) s1].lastPart); }
        if (pFirst >= pLast)
        {
            dstL.fill (0.0f);
            dstR.fill (0.0f);
            return;
        }

        std::array<cf, kK> accL {}, accR {};
        const SlotFilter* sl0 = a0 ? &b.slots[(size_t) s0] : nullptr;
        const SlotFilter* sl1 = a1 ? &b.slots[(size_t) s1] : nullptr;

        for (int p = pFirst; p < pLast; ++p)
        {
            const bool p0 = (sl0 != nullptr && p >= sl0->firstPart && p < sl0->lastPart);
            const bool p1 = (sl1 != nullptr && p >= sl1->firstPart && p < sl1->lastPart);
            if (! p0 && ! p1) continue;
            const int rIdx = (ringW - 1 - p + kMaxParts) % kMaxParts;
            const cf* X    = xRing[(size_t) rIdx].data();
            int k = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            const __m128 negRe = _mm_setr_ps (-0.0f, 0.0f, -0.0f, 0.0f);
            float* alF = reinterpret_cast<float*> (accL.data());
            float* arF = reinterpret_cast<float*> (accR.data());
            const float* xf = reinterpret_cast<const float*> (X);
            if (p0 && p1)
            {
                const __m128 vw0 = _mm_set1_ps (w0);
                const __m128 vw1 = _mm_set1_ps (w1);
                const float* hl0 = reinterpret_cast<const float*> (sl0->hSpecL[(size_t) p].data());
                const float* hr0 = reinterpret_cast<const float*> (sl0->hSpecR[(size_t) p].data());
                const float* hl1 = reinterpret_cast<const float*> (sl1->hSpecL[(size_t) p].data());
                const float* hr1 = reinterpret_cast<const float*> (sl1->hSpecR[(size_t) p].data());
                for (; k + 2 <= kK; k += 2)
                {
                    const __m128 xv  = _mm_loadu_ps (xf + 2 * k);
                    const __m128 xr  = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (2, 2, 0, 0));
                    const __m128 xi  = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (3, 3, 1, 1));
                    const __m128 hL  = _mm_add_ps (_mm_mul_ps (vw0, _mm_loadu_ps (hl0 + 2 * k)), _mm_mul_ps (vw1, _mm_loadu_ps (hl1 + 2 * k)));
                    const __m128 hR  = _mm_add_ps (_mm_mul_ps (vw0, _mm_loadu_ps (hr0 + 2 * k)), _mm_mul_ps (vw1, _mm_loadu_ps (hr1 + 2 * k)));
                    const __m128 hL2 = _mm_shuffle_ps (hL, hL, _MM_SHUFFLE (2, 3, 0, 1));
                    const __m128 hR2 = _mm_shuffle_ps (hR, hR, _MM_SHUFFLE (2, 3, 0, 1));
                    _mm_storeu_ps (alF + 2 * k, _mm_add_ps (_mm_loadu_ps (alF + 2 * k), _mm_add_ps (_mm_mul_ps (xr, hL), _mm_xor_ps (_mm_mul_ps (xi, hL2), negRe))));
                    _mm_storeu_ps (arF + 2 * k, _mm_add_ps (_mm_loadu_ps (arF + 2 * k), _mm_add_ps (_mm_mul_ps (xr, hR), _mm_xor_ps (_mm_mul_ps (xi, hR2), negRe))));
                }
            }
            else
            {
                const SlotFilter* sl = p0 ? sl0 : sl1;
                const __m128 vw      = _mm_set1_ps (p0 ? w0 : w1);
                const float* hlf     = reinterpret_cast<const float*> (sl->hSpecL[(size_t) p].data());
                const float* hrf     = reinterpret_cast<const float*> (sl->hSpecR[(size_t) p].data());
                for (; k + 2 <= kK; k += 2)
                {
                    const __m128 xv  = _mm_loadu_ps (xf + 2 * k);
                    const __m128 xr  = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (2, 2, 0, 0));
                    const __m128 xi  = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (3, 3, 1, 1));
                    const __m128 hL  = _mm_mul_ps (vw, _mm_loadu_ps (hlf + 2 * k));
                    const __m128 hR  = _mm_mul_ps (vw, _mm_loadu_ps (hrf + 2 * k));
                    const __m128 hL2 = _mm_shuffle_ps (hL, hL, _MM_SHUFFLE (2, 3, 0, 1));
                    const __m128 hR2 = _mm_shuffle_ps (hR, hR, _MM_SHUFFLE (2, 3, 0, 1));
                    _mm_storeu_ps (alF + 2 * k, _mm_add_ps (_mm_loadu_ps (alF + 2 * k), _mm_add_ps (_mm_mul_ps (xr, hL), _mm_xor_ps (_mm_mul_ps (xi, hL2), negRe))));
                    _mm_storeu_ps (arF + 2 * k, _mm_add_ps (_mm_loadu_ps (arF + 2 * k), _mm_add_ps (_mm_mul_ps (xr, hR), _mm_xor_ps (_mm_mul_ps (xi, hR2), negRe))));
                }
            }
           #endif
            for (; k < kK; ++k)
            {
                const cf xk = X[k];
                cf hL (0.0f, 0.0f), hR (0.0f, 0.0f);
                if (p0) { hL += w0 * sl0->hSpecL[(size_t) p][(size_t) k]; hR += w0 * sl0->hSpecR[(size_t) p][(size_t) k]; }
                if (p1) { hL += w1 * sl1->hSpecL[(size_t) p][(size_t) k]; hR += w1 * sl1->hSpecR[(size_t) p][(size_t) k]; }
                accL[(size_t) k] += xk * hL;
                accR[(size_t) k] += xk * hR;
            }
        }
        std::array<float, kN> tdL {}, tdR {};
        FastRealFft<kN>::irfft (accL.data(), tdL.data());
        FastRealFft<kN>::irfft (accR.data(), tdR.data());
        std::memcpy (dstL.data(), tdL.data() + kB, (size_t) kB * sizeof (float));
        std::memcpy (dstR.data(), tdR.data() + kB, (size_t) kB * sizeof (float));
    }

    int fetchActiveAndPin() noexcept
    {
        int idx = activeBank.load (std::memory_order_seq_cst);
        for (;;)
        {
            audioReadingBank.store (idx, std::memory_order_seq_cst);
            const int confirm = activeBank.load (std::memory_order_seq_cst);
            if (confirm == idx)
            {
                curAudioBank = idx;
                return idx;
            }
            idx = confirm;
        }
    }

    double sr = 48000.0;
    float  glideAlpha = 0.09f;
    std::mutex loadMutex;
    std::array<std::unique_ptr<PhaseBank>, kNumBanks> banks;
    std::atomic<int> activeBank { 0 };
    std::atomic<int> audioReadingBank { 0 };
    int curAudioBank = 0;
    bool xRingZeroed = true;

    std::atomic<bool>  targetActive { false };
    std::atomic<float> targetDelayUs { 0.0f };
    float curDelayUs = 0.0f, curWetGain = 0.0f;
    bool  curMixActive = false, bankXfading = false, prevMixActive = false;
    int   curS0 = -1, curS1 = -1;
    float curW0 = 0.0f, curW1 = 0.0f;

    std::array<float, 2 * kB> xHist0 {};
    std::array<float, kB>     prevBlk {}, curBlk {};
    std::vector<std::array<cf, kK>> xRing;
    alignas (16) std::array<float, kB> curH0RevL {}, curH0RevR {}, prevH0RevL {}, prevH0RevR {};
    std::array<float, kB>     outCurL {}, outCurR {}, outPrevL {}, outPrevR {};
    int pos0 = 0, pos = 0, ringW = 0;
};

} // namespace xtc::dyn
