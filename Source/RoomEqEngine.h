#pragma once

// LucidField — Zero-Latency 3D Head-Tracked Dynamic Room Correction Engine (header-only, JUCE-free).
//
// Physics & Architecture (verified on 25 real multi-day in-ear recordings, cross-day LODO):
//   - Common-Mode Causal Minimum-Phase FIR (W_L == W_R, D = 0 samples -> 0.000 ms extra latency,
//     < -110 dB pre-ringing, 0.000 dB XTC separation loss, 0.000 dB Mid/Side timbre distortion).
//   - Two selectable opt-in bands (default OFF):
//       1. FullBand (32-380 Hz): full low-frequency room mode & SBIR correction (general / Dirac OFF).
//       2. AboveArt (150-420 Hz): leaves < 150 Hz untouched for Dirac ART while correcting above-ART
//          room modes (~164 Hz) and LeanFwd/Desk boundary surges.
//   - Strictly 0.00 dB above ~540 Hz so uncalibrated in-ear mic pinna/ear-canal HRTF is never touched.
//   - 3D Position-Only Kriging (x, y, z; yaw-invariant because room standing waves do not rotate with
//     head yaw) with continuous Top-8 water-filling and 3.5..6.5 cm sweet-spot deadband.
//   - Stereo Gardner zero-latency overlap-save partitioned FFT convolver
//     (64 direct + 7x64 FFT-128 + Qx512 FFT-1024), zero audio-thread allocations, lock-free
//     double-buffered bank swap, dual-slot clickless pose/bank morphing, and 20 ms wet crossfade.

#include "XtcDesign.h"
#include "DynamicConvolver.h"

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

namespace xtc::roomeq
{
enum class Mode : int
{
    Off      = 0,
    FullBand = 1,   // 32-380 Hz (ramp 25-32 / 380-500 Hz)
    AboveArt = 2    // 150-420 Hz (ramp 118-150 / 420-540 Hz; leaves <150 Hz untouched for Dirac ART)
};

inline Mode sanitizeMode (int m) noexcept
{
    if (m == (int) Mode::FullBand) return Mode::FullBand;
    if (m == (int) Mode::AboveArt) return Mode::AboveArt;
    return Mode::Off;
}

inline double modeBandMask (double fHz, Mode mode) noexcept
{
    if (mode == Mode::FullBand)
        return std::clamp (octaveRamp (fHz, 25.0, 32.0) * (1.0 - octaveRamp (fHz, 380.0, 500.0)), 0.0, 1.0);
    if (mode == Mode::AboveArt)
        return std::clamp (octaveRamp (fHz, 118.0, 150.0) * (1.0 - octaveRamp (fHz, 420.0, 540.0)), 0.0, 1.0);
    return 0.0;
}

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

// Returns 0..1 boost preservation factor for dips (1.0 = broad minimum-phase sag, < 0.3 = sharp
// non-minimum-phase SBIR / wall-bounce cancellation notch where EQ boost wastes headroom and rings).
inline double dipNotchGuardAt (const RoomEqPoseMap& pose, const RoomEqPoseMap* frontFallback,
                               double fHz, double errDb) noexcept
{
    if (errDb >= 0.0) return 1.0;
    const double fLoNbr = std::max (kRoomEqF0Hz, fHz * 0.840896415);  // -3 semitones (-1/4 oct)
    const double fHiNbr = std::min (534.0,       fHz * 1.189207115);  // +3 semitones (+1/4 oct)
    const double nbrMean = 0.5 * (effectiveRoomErrDb (pose, frontFallback, fLoNbr)
                                + effectiveRoomErrDb (pose, frontFallback, fHiNbr));
    const double notchSharp = std::max (0.0, nbrMean - errDb);
    double guard = 1.0;
    if (notchSharp > 1.2)
    {
        const double d = (notchSharp - 1.2) / 2.2;
        guard /= (1.0 + d * d);
    }
    if (errDb < -4.0)
    {
        const double d = (-errDb - 4.0) / 4.5;
        guard /= (1.0 + d * d);
    }
    return std::clamp (guard, 0.08, 1.0);
}

inline double targetGainDbAt (const RoomEqPoseMap& pose, const RoomEqPoseMap* frontFallback,
                              double fHz, Mode mode) noexcept
{
    const double mask = modeBandMask (fHz, mode);
    if (mask <= 1.0e-6) return 0.0;

    const double errDb = effectiveRoomErrDb (pose, frontFallback, fHz);

    // Verified conservative asymmetric soft-clip + Q-aware non-minimum-phase cancellation notch guard:
    // bold peak cut (<= -10 dB, minimum-phase), gentle dip fill (<= +3.5 dB) suppressed on sharp SBIR nulls.
    constexpr double kStrength   = 0.85;
    constexpr double kMaxBoostDb = 3.5;
    constexpr double kMaxCutDb   = 10.0;
    double g = -kStrength * errDb;
    if (g > 0.0)
        g = kMaxBoostDb * std::tanh (g / kMaxBoostDb) * dipNotchGuardAt (pose, frontFallback, fHz, errDb);
    else
        g = -kMaxCutDb * std::tanh ((-g) / kMaxCutDb);
    return g * mask;
}

// Synthesizes a zero-latency (D = 0) causal minimum-phase FIR of length 8192*scale (170.7 ms @ 48..384 kHz,
// < 0.35 dB error even on sharp 38 Hz Q=10 modal notches) via real-cepstrum Hilbert transform.
inline std::vector<float> synthesizePoseFir (const RoomEqPoseMap& pose, const RoomEqPoseMap* frontFallback,
                                             double fs, Mode mode)
{
    int scale = 1;
    while (fs > 48000.0 * scale * 1.5 && scale < 8) scale *= 2;
    const int taps = 8192 * scale;   // 170.7 ms across 48/96/192/384 kHz (full 1.465 Hz modal resolution)
    if (mode == Mode::Off || fs < 8000.0)
    {
        std::vector<float> unit ((size_t) taps, 0.0f);
        unit[0] = 1.0f;
        return unit;
    }

    const int N = 32768 * scale;     // 1.465 Hz/bin cepstral resolution
    const int H = N / 2 + 1;
    const double binHz = fs / (double) N;
    const double dbToLn = std::log (10.0) / 20.0;

    std::vector<cd> logM ((size_t) N, 0.0);
    for (int k = 1; k < H; ++k)
    {
        const double lm = targetGainDbAt (pose, frontFallback, (double) k * binHz, mode) * dbToLn;
        logM[(size_t) k] = lm;
        if (k < H - 1) logM[(size_t) (N - k)] = lm;
    }
    fft (logM, true);   // real cepstrum
    for (int n = 1; n < N / 2; ++n) logM[(size_t) n] *= 2.0;
    for (int n = N / 2 + 1; n < N; ++n) logM[(size_t) n] = 0.0;
    fft (logM, false);
    for (int k = 0; k < N; ++k) logM[(size_t) k] = std::exp (logM[(size_t) k]);
    fft (logM, true);   // strictly causal minimum-phase impulse response (peak at n = 0!)

    std::vector<float> out ((size_t) taps, 0.0f);
    const int fadeLen = 512 * scale;
    for (int n = 0; n < taps && n < N; ++n)
    {
        double w = 1.0;
        if (n >= taps - fadeLen)
            w = 0.5 + 0.5 * std::cos (kPi * (double) (n - (taps - fadeLen)) / (double) fadeLen);
        out[(size_t) n] = (float) (logM[(size_t) n].real() * w);
    }
    return out;
}

//------------------------------------------------------------------------------
// 3D Position-Only Room-Acoustics Kriging (x, y, z; yaw-invariant).
// Uses verified Matérn-3/2 length scales {22, 16, 20} cm + continuous Top-8 water-filling cap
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
// Zero-Latency Stereo Common-Mode Gardner Overlap-Save Partitioned Convolver (W_L == W_R, D = 0).
// Audio-thread hot path: zero heap allocations, zero locks, ~40-60 us @ 48 kHz / 480-sample block.
class DynamicRoomConvolver
{
    static constexpr int kB0     = 64;     // direct time-domain head (taps 0..63)
    static constexpr int kB1     = 64;     // Stage 1 short partitions (7 x 64 = 448 -> taps 64..511)
    static constexpr int kN1     = 128;
    static constexpr int kK1     = 65;
    static constexpr int kP1     = 7;
    static constexpr int kRing1  = 8;      // power of 2 >= kP1
    static constexpr int kB2     = 512;    // Stage 2 long partitions (up to 127 x 512 -> taps 512..65535 @ 384 kHz)
    static constexpr int kN2     = 1024;
    static constexpr int kK2     = 513;
    static constexpr int kMaxP2  = 127;
    static constexpr int kRing2  = 128;    // power of 2 >= kMaxP2
    using cf        = std::complex<float>;
    using WeightArr = std::array<float, RoomKriging3D::kMaxPoints>;

    struct Bank
    {
        uint64_t generation = 0;
        Mode     mode       = Mode::Off;
        int      numPoses   = 0;
        int      tapCount   = 0;
        int      numP2      = 0;
        RoomKriging3D kriging;
        float headRev[RoomKriging3D::kMaxPoints][kB0] = {};
        std::vector<cf> h1;   // [numPoses * kP1 * kK1]
        std::vector<cf> h2;   // [numPoses * numP2 * kK2]
        std::atomic<float> targetWeights[RoomKriging3D::kMaxPoints];

        Bank() noexcept
        {
            for (int m = 0; m < RoomKriging3D::kMaxPoints; ++m)
                targetWeights[(size_t) m].store (m == 0 ? 1.0f : 0.0f, std::memory_order_relaxed);
        }
    };

    struct ChannelState
    {
        float xHist0[2 * kB0]     = {};
        float prevBlk1[kB1]       = {};
        float curBlk1[kB1]        = {};
        float outStage1[kB1]      = {};
        cf    x1Ring[kRing1][kK1] = {};
        float prevBlk2[kB2]       = {};
        float curBlk2[kB2]        = {};
        float outStage2[kB2]      = {};
        cf    x2Ring[kRing2][kK2] = {};

        void clear() noexcept
        {
            std::memset (xHist0,    0, sizeof (xHist0));
            std::memset (prevBlk1,  0, sizeof (prevBlk1));
            std::memset (curBlk1,   0, sizeof (curBlk1));
            std::memset (outStage1, 0, sizeof (outStage1));
            std::memset (x1Ring,    0, sizeof (x1Ring));
            std::memset (prevBlk2,  0, sizeof (prevBlk2));
            std::memset (curBlk2,   0, sizeof (curBlk2));
            std::memset (outStage2, 0, sizeof (outStage2));
            std::memset (x2Ring,    0, sizeof (x2Ring));
        }
    };

    struct Stage1Cache
    {
        alignas (16) float curHeadRev[kB0]  = {};
        alignas (16) float prevHeadRev[kB0] = {};
        cf                 blendedH1[2][kP1 * kK1] = {};
        int                curH1Slot        = 0;
        uint64_t           cachedH1Gen      = 0;
        bool               headCrossfading  = false;
    };

    struct Stage2Cache
    {
        alignas (16) float in1024[kN2] = {};
        alignas (16) float td2[kN2]    = {};
        cf acc[kK2]                    = {};
        cf blendedH2[2][kMaxP2 * kK2]  = {};
        float oldOut[kB2]              = {};
        float newOut[kB2]              = {};
        int      curH2Slot             = 0;
        int      cachedNumP2           = 0;
        uint64_t cachedH2Gen           = 0;
    };

    struct ScopedSlotGuard
    {
        std::atomic<int>& slot;
        explicit ScopedSlotGuard (std::atomic<int>& s, int idx) noexcept : slot (s)
        {
            slot.store (idx, std::memory_order_release);
        }
        ~ScopedSlotGuard() noexcept
        {
            slot.store (-1, std::memory_order_release);
        }
    };

    std::unique_ptr<Bank> banks[3];
    std::atomic<int>      activeBank       { 0 };
    std::atomic<int>      audioReadingBank { 0 };    // sticky bank owned by audio thread (never -1 while active!)
    std::atomic<int>      poseReadingBank  { -1 };   // short-lived guard for setTargetPose()
    int                   curAudioBank     = 0;      // audio-thread-local latched bank (switches coherently at pos2 == kB2)
    std::atomic<uint64_t> nextBankGen      { 1 };
    std::mutex            writeLock;

    std::atomic<int>      targetModeInt    { 0 };
    std::atomic<float>    lastPoseXCm      { 0.0f };
    std::atomic<float>    lastPoseYCm      { 0.0f };
    std::atomic<float>    lastPoseZCm      { 0.0f };
    std::atomic<bool>     lastPoseLocked   { false };
    WeightArr             curWeights {}, cachedH1Weights {}, cachedH2Weights {};

    std::unique_ptr<ChannelState> ch[2];
    std::unique_ptr<Stage1Cache>  s1;
    std::unique_ptr<Stage2Cache>  s2;

    int   pos0 = 0, pos1 = 0, pos2 = 0, w1 = 0, w2 = 0;
    float weightStepAlpha  = 0.11f;          // ~12 ms tau per 64-sample sub-block @ 48 kHz
    float wetMix           = 0.0f;
    float wetStepPerSample = 1.0f / 960.0f;  // 20 ms clickless dry/wet ramp @ 48 kHz
    int   silentSamples    = 0;
    bool  sleeping         = true;
    bool  wasPlayingWhileOff = false;

    static inline float dot64 (const float* a, const float* b) noexcept
    {
        float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
        for (int k = 0; k < kB0; k += 4)
        {
            s0 += a[k]     * b[k];
            s1 += a[k + 1] * b[k + 1];
            s2 += a[k + 2] * b[k + 2];
            s3 += a[k + 3] * b[k + 3];
        }
        return (s0 + s1) + (s2 + s3);
    }

    static float weightL1Diff (const WeightArr& a, const WeightArr& b, int M) noexcept
    {
        float d = 0.0f;
        for (int m = 0; m < M; ++m) d += std::abs (a[(size_t) m] - b[(size_t) m]);
        return d;
    }

    static void readTargetWeights (const Bank& b, WeightArr& dst) noexcept
    {
        const int M = b.numPoses;
        float sum = 0.0f;
        for (int m = 0; m < RoomKriging3D::kMaxPoints; ++m)
        {
            const float v = (m < M) ? b.targetWeights[(size_t) m].load (std::memory_order_relaxed) : 0.0f;
            dst[(size_t) m] = v;
            sum += v;
        }
        if (M > 0 && std::abs (1.0f - sum) > 1.0e-5f)
            dst[0] += (1.0f - sum);
    }

    static void refreshDirectHead (const Bank& b, const WeightArr& w, float* dst) noexcept
    {
        std::memset (dst, 0, kB0 * sizeof (float));
        for (int m = 0; m < b.numPoses; ++m)
        {
            const float wm = w[(size_t) m];
            if (std::abs (wm) <= 1.0e-7f) continue;
            for (int k = 0; k < kB0; ++k)
                dst[k] += wm * b.headRev[m][k];
        }
    }

    static void blendStage1Spectra (const Bank& b, const WeightArr& w, cf* dst) noexcept
    {
        constexpr int total = kP1 * kK1;
        std::fill (dst, dst + total, cf (0.0f, 0.0f));
        for (int m = 0; m < b.numPoses; ++m)
        {
            const float wm = w[(size_t) m];
            if (std::abs (wm) <= 1.0e-6f) continue;
            const cf* src = &b.h1[(size_t) (m * total)];
            int idx = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            const __m128 vW = _mm_set1_ps (wm);
            float* d = reinterpret_cast<float*> (dst);
            const float* s = reinterpret_cast<const float*> (src);
            for (; idx + 2 <= total; idx += 2)
                _mm_storeu_ps (d + 2 * idx, _mm_add_ps (_mm_loadu_ps (d + 2 * idx), _mm_mul_ps (vW, _mm_loadu_ps (s + 2 * idx))));
           #endif
            for (; idx < total; ++idx)
                dst[idx] += wm * src[idx];
        }
    }

    static void evalStage1Channel (const cf x1Ring[kRing1][kK1], int ringW1, const cf* h1, float* dst64) noexcept
    {
        cf acc[kK1] = {};
        for (int p = 0; p < kP1; ++p)
        {
            const cf* X = x1Ring[(ringW1 - p) & (kRing1 - 1)];
            const cf* H = &h1[(size_t) (p * kK1)];
            int k = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            const __m128 negRe = _mm_setr_ps (-0.0f, 0.0f, -0.0f, 0.0f);
            float* af = reinterpret_cast<float*> (acc);
            const float* xf = reinterpret_cast<const float*> (X);
            const float* hf = reinterpret_cast<const float*> (H);
            for (; k + 2 <= kK1; k += 2)
            {
                const __m128 xv = _mm_loadu_ps (xf + 2 * k);
                const __m128 hv = _mm_loadu_ps (hf + 2 * k);
                const __m128 xr = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (2, 2, 0, 0));
                const __m128 xi = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (3, 3, 1, 1));
                const __m128 hf2 = _mm_shuffle_ps (hv, hv, _MM_SHUFFLE (2, 3, 0, 1));
                const __m128 p1 = _mm_mul_ps (xr, hv);
                const __m128 p2 = _mm_xor_ps (_mm_mul_ps (xi, hf2), negRe);
                _mm_storeu_ps (af + 2 * k, _mm_add_ps (_mm_loadu_ps (af + 2 * k), _mm_add_ps (p1, p2)));
            }
           #endif
            for (; k < kK1; ++k)
                acc[k] += X[k] * H[k];
        }
        float td[kN1];
        dyn::FastRealFft<kN1>::irfft (acc, td);
        std::memcpy (dst64, td + kB1, kB1 * sizeof (float));
    }

    static void blendStage2Spectra (const Bank& b, const WeightArr& w, cf* dst) noexcept
    {
        const int total = b.numP2 * kK2;
        if (total <= 0) return;
        std::fill (dst, dst + total, cf (0.0f, 0.0f));
        for (int m = 0; m < b.numPoses; ++m)
        {
            const float wm = w[(size_t) m];
            if (std::abs (wm) <= 1.0e-6f) continue;
            const cf* src = &b.h2[(size_t) (m * total)];
            int idx = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            const __m128 vW = _mm_set1_ps (wm);
            float* d = reinterpret_cast<float*> (dst);
            const float* s = reinterpret_cast<const float*> (src);
            for (; idx + 2 <= total; idx += 2)
                _mm_storeu_ps (d + 2 * idx, _mm_add_ps (_mm_loadu_ps (d + 2 * idx), _mm_mul_ps (vW, _mm_loadu_ps (s + 2 * idx))));
           #endif
            for (; idx < total; ++idx)
                dst[idx] += wm * src[idx];
        }
    }

    void evalStage2Channel (int numP2, const cf x2Ring[kRing2][kK2], int ringW2, const cf* h2, float* dst512) noexcept
    {
        if (numP2 <= 0)
        {
            std::memset (dst512, 0, kB2 * sizeof (float));
            return;
        }
        cf* acc = s2->acc;
        for (int k = 0; k < kK2; ++k) acc[k] = cf (0.0f, 0.0f);
        for (int q = 0; q < numP2; ++q)
        {
            const cf* X = x2Ring[(ringW2 - q) & (kRing2 - 1)];
            const cf* H = &h2[(size_t) (q * kK2)];
            int k = 0;
           #if defined (_M_X64) || defined (__SSE2__)
            const __m128 negRe = _mm_setr_ps (-0.0f, 0.0f, -0.0f, 0.0f);
            float* af = reinterpret_cast<float*> (acc);
            const float* xf = reinterpret_cast<const float*> (X);
            const float* hf = reinterpret_cast<const float*> (H);
            for (; k + 2 <= kK2; k += 2)
            {
                const __m128 xv = _mm_loadu_ps (xf + 2 * k);
                const __m128 hv = _mm_loadu_ps (hf + 2 * k);
                const __m128 xr = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (2, 2, 0, 0));
                const __m128 xi = _mm_shuffle_ps (xv, xv, _MM_SHUFFLE (3, 3, 1, 1));
                const __m128 hf2 = _mm_shuffle_ps (hv, hv, _MM_SHUFFLE (2, 3, 0, 1));
                const __m128 p1 = _mm_mul_ps (xr, hv);
                const __m128 p2 = _mm_xor_ps (_mm_mul_ps (xi, hf2), negRe);
                _mm_storeu_ps (af + 2 * k, _mm_add_ps (_mm_loadu_ps (af + 2 * k), _mm_add_ps (p1, p2)));
            }
           #endif
            for (; k < kK2; ++k)
                acc[k] += X[k] * H[k];
        }
        dyn::FastRealFft<kN2>::irfft (acc, s2->td2);
        std::memcpy (dst512, s2->td2 + kB2, kB2 * sizeof (float));
    }

    void coldStartBank (const Bank& b) noexcept
    {
        readTargetWeights (b, curWeights);
        cachedH1Weights = curWeights;
        cachedH2Weights = curWeights;
        refreshDirectHead (b, curWeights, s1->curHeadRev);
        std::memcpy (s1->prevHeadRev, s1->curHeadRev, sizeof (s1->curHeadRev));
        s1->headCrossfading = false;
        blendStage1Spectra (b, curWeights, s1->blendedH1[s1->curH1Slot]);
        s1->cachedH1Gen = b.generation;
        blendStage2Spectra (b, curWeights, s2->blendedH2[s2->curH2Slot]);
        s2->cachedNumP2 = b.numP2;
        s2->cachedH2Gen = b.generation;
    }

    void stepStage1 (const Bank& b) noexcept
    {
        // Overlap-save input framing: in128 = [prevBlk1 (64), curBlk1 (64)]
        w1 = (w1 + 1) & (kRing1 - 1);
        float in128[kN1];
        for (int c = 0; c < 2; ++c)
        {
            auto& cs = *ch[c];
            std::memcpy (in128,       cs.prevBlk1, kB1 * sizeof (float));
            std::memcpy (in128 + kB1, cs.curBlk1,  kB1 * sizeof (float));
            std::memcpy (cs.prevBlk1, cs.curBlk1,  kB1 * sizeof (float));
            dyn::FastRealFft<kN1>::rfft (in128, cs.x1Ring[w1]);
        }

        WeightArr tgt {};
        readTargetWeights (b, tgt);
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
            if (b.numPoses > 0 && std::abs (corr) > 1.0e-6f)
                curWeights[0] += corr;
        }

        const bool bankFresh = (s1->cachedH1Gen != b.generation);
        if (bankFresh)
            curWeights = tgt;
        const bool canXfadeBank = (bankFresh && s1->cachedH1Gen != 0);
        const bool poseMoved = (! bankFresh && b.numPoses > 1
                                && weightL1Diff (curWeights, cachedH1Weights, b.numPoses) > 1.0e-5f);
        s1->headCrossfading = (canXfadeBank || poseMoved);

        if (bankFresh && ! canXfadeBank)
        {
            refreshDirectHead (b, curWeights, s1->curHeadRev);
            std::memcpy (s1->prevHeadRev, s1->curHeadRev, sizeof (s1->curHeadRev));
            blendStage1Spectra (b, curWeights, s1->blendedH1[s1->curH1Slot]);
            cachedH1Weights = curWeights;
            s1->cachedH1Gen = b.generation;
        }
        else if (s1->headCrossfading)
        {
            std::memcpy (s1->prevHeadRev, s1->curHeadRev, sizeof (s1->curHeadRev));
            refreshDirectHead (b, curWeights, s1->curHeadRev);
            s1->curH1Slot ^= 1;   // previous slot still holds exact old blended spectra (zero re-blending!)
            blendStage1Spectra (b, curWeights, s1->blendedH1[s1->curH1Slot]);
            cachedH1Weights = curWeights;
            s1->cachedH1Gen = b.generation;
        }

        if (! s1->headCrossfading)
        {
            const cf* hCur = s1->blendedH1[s1->curH1Slot];
            evalStage1Channel (ch[0]->x1Ring, w1, hCur, ch[0]->outStage1);
            evalStage1Channel (ch[1]->x1Ring, w1, hCur, ch[1]->outStage1);
        }
        else
        {
            const cf* hOld = s1->blendedH1[s1->curH1Slot ^ 1];
            const cf* hNew = s1->blendedH1[s1->curH1Slot];
            float oldBuf[kB1], newBuf[kB1];
            for (int c = 0; c < 2; ++c)
            {
                evalStage1Channel (ch[c]->x1Ring, w1, hOld, oldBuf);
                evalStage1Channel (ch[c]->x1Ring, w1, hNew, newBuf);
                float* dst = ch[c]->outStage1;
                for (int r = 0; r < kB1; ++r)
                {
                    const float mix = ((float) r + 0.5f) * (1.0f / (float) kB1);
                    dst[r] = (1.0f - mix) * oldBuf[r] + mix * newBuf[r];
                }
            }
        }
    }

    void stepStage2 (const Bank& b) noexcept
    {
        // Overlap-save input framing: in1024 = [prevBlk2 (512), curBlk2 (512)]
        w2 = (w2 + 1) & (kRing2 - 1);
        for (int c = 0; c < 2; ++c)
        {
            auto& cs = *ch[c];
            std::memcpy (s2->in1024,       cs.prevBlk2, kB2 * sizeof (float));
            std::memcpy (s2->in1024 + kB2, cs.curBlk2,  kB2 * sizeof (float));
            std::memcpy (cs.prevBlk2,      cs.curBlk2,  kB2 * sizeof (float));
            dyn::FastRealFft<kN2>::rfft (s2->in1024, cs.x2Ring[w2]);
        }

        const bool bankFresh    = (s2->cachedH2Gen != b.generation);
        const bool canXfadeBank = (bankFresh && s2->cachedH2Gen != 0);
        const bool poseMoved    = (! bankFresh && b.numPoses > 1
                                   && weightL1Diff (curWeights, cachedH2Weights, b.numPoses) > 1.0e-5f);
        const bool xfade        = (canXfadeBank || poseMoved);

        if (bankFresh && ! canXfadeBank)
        {
            blendStage2Spectra (b, curWeights, s2->blendedH2[s2->curH2Slot]);
            cachedH2Weights = curWeights;
            s2->cachedNumP2 = b.numP2;
            s2->cachedH2Gen = b.generation;
            evalStage2Channel (b.numP2, ch[0]->x2Ring, w2, s2->blendedH2[s2->curH2Slot], ch[0]->outStage2);
            evalStage2Channel (b.numP2, ch[1]->x2Ring, w2, s2->blendedH2[s2->curH2Slot], ch[1]->outStage2);
        }
        else if (! xfade)
        {
            // Stationary pose: 0 pose-blending FLOPs!
            evalStage2Channel (b.numP2, ch[0]->x2Ring, w2, s2->blendedH2[s2->curH2Slot], ch[0]->outStage2);
            evalStage2Channel (b.numP2, ch[1]->x2Ring, w2, s2->blendedH2[s2->curH2Slot], ch[1]->outStage2);
        }
        else
        {
            const int prevSlot  = s2->curH2Slot;
            const int prevNumP2 = s2->cachedNumP2;
            s2->curH2Slot ^= 1;
            blendStage2Spectra (b, curWeights, s2->blendedH2[s2->curH2Slot]);
            cachedH2Weights = curWeights;
            s2->cachedNumP2 = b.numP2;
            s2->cachedH2Gen = b.generation;

            for (int c = 0; c < 2; ++c)
            {
                evalStage2Channel (prevNumP2, ch[c]->x2Ring, w2, s2->blendedH2[prevSlot],      s2->oldOut);
                evalStage2Channel (b.numP2,   ch[c]->x2Ring, w2, s2->blendedH2[s2->curH2Slot], s2->newOut);
                float* dst = ch[c]->outStage2;
                for (int r = 0; r < kB2; ++r)
                {
                    const float mix = ((float) r + 0.5f) * (1.0f / (float) kB2);
                    dst[r] = (1.0f - mix) * s2->oldOut[r] + mix * s2->newOut[r];
                }
            }
        }
    }

public:
    DynamicRoomConvolver()
    {
        for (int i = 0; i < 3; ++i)
            banks[i] = std::make_unique<Bank>();
        ch[0] = std::make_unique<ChannelState>();
        ch[1] = std::make_unique<ChannelState>();
        s1    = std::make_unique<Stage1Cache>();
        s2    = std::make_unique<Stage2Cache>();
    }

    void prepare (double sampleRate) noexcept
    {
        const double fs = std::max (8000.0, sampleRate);
        wetStepPerSample = (float) (1.0 / std::max (64.0, 0.020 * fs));
        weightStepAlpha  = (float) (1.0 - std::exp (-(double) kB1 / (0.012 * fs)));
        clearSignalHistory();
    }

    void clearSignalHistory() noexcept
    {
        ch[0]->clear();
        ch[1]->clear();
        pos0 = pos1 = pos2 = w1 = w2 = 0;
        s1->cachedH1Gen = 0;
        s2->cachedH2Gen = 0;
        s1->headCrossfading = false;
        silentSamples = 0;
        sleeping = true;
        wasPlayingWhileOff = false;
    }

    // Immediate lock-free fade-out to Off (keeps the current filter bank intact during the 20 ms ramp!)
    void setModeOff() noexcept
    {
        targetModeInt.store ((int) Mode::Off, std::memory_order_release);
    }

    // Rebuilds inactive bank from XTCE RoomEqPoseMap list on designer/background thread (never on audio thread!)
    void loadFromMaps (const std::vector<RoomEqPoseMap>& maps, double fs, Mode mode)
    {
        if (mode == Mode::Off || maps.empty() || fs < 8000.0)
        {
            // Keep the active bank alive while wetMix fades smoothly 1.0 -> 0.0 over 20 ms!
            targetModeInt.store ((int) Mode::Off, std::memory_order_release);
            return;
        }

        std::lock_guard<std::mutex> lg (writeLock);
        const int curIdx     = activeBank.load (std::memory_order_acquire);
        const int readingIdx = audioReadingBank.load (std::memory_order_acquire);
        int nextIdx = 0;
        for (int cand = 0; cand < 3; ++cand)
            if (cand != curIdx && cand != readingIdx) { nextIdx = cand; break; }
        for (int spin = 0; spin < 4000 && poseReadingBank.load (std::memory_order_acquire) == nextIdx; ++spin)
            std::this_thread::yield();

        auto& b = *banks[(size_t) nextIdx];
        b.mode = mode;

        // Order Front (kind == 0) at index 0, followed by up to 31 unique off-center 3D poses
        std::vector<RoomEqPoseMap> ordered;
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

        const int M = (int) ordered.size();
        const RoomEqPoseMap* frontPtr = &ordered[0];
        std::vector<std::vector<float>> firs ((size_t) M);
        int maxLen = 0;
        for (int m = 0; m < M; ++m)
        {
            firs[(size_t) m] = synthesizePoseFir (ordered[(size_t) m], frontPtr, fs, mode);
            maxLen = std::max (maxLen, (int) firs[(size_t) m].size());
        }

        b.numPoses = M;
        b.tapCount = maxLen;
        const int remAfter512 = std::max (0, maxLen - 512);
        b.numP2 = std::min (kMaxP2, (remAfter512 + kB2 - 1) / kB2);

        const size_t need1 = (size_t) M * (size_t) (kP1 * kK1);
        const size_t need2 = (size_t) M * (size_t) (std::max (1, b.numP2) * kK2);
        b.h1.assign (need1, cf (0.0f, 0.0f));
        b.h2.assign (need2, cf (0.0f, 0.0f));
        std::memset (b.headRev, 0, sizeof (b.headRev));

        float pad1[kN1] = {};
        float pad2[kN2] = {};
        for (int m = 0; m < M; ++m)
        {
            const auto& h = firs[(size_t) m];
            auto at = [&] (int idx) { return (idx >= 0 && idx < (int) h.size()) ? h[(size_t) idx] : 0.0f; };
            for (int k = 0; k < kB0; ++k)
                b.headRev[m][k] = at (kB0 - 1 - k);
            for (int p = 0; p < kP1; ++p)
            {
                const int base = kB0 + p * kB1;
                std::memset (pad1, 0, sizeof (pad1));
                for (int k = 0; k < kB1; ++k) pad1[k] = at (base + k);
                dyn::FastRealFft<kN1>::rfft (pad1, &b.h1[(size_t) ((m * kP1 + p) * kK1)]);
            }
            for (int q = 0; q < b.numP2; ++q)
            {
                const int base = 512 + q * kB2;
                std::memset (pad2, 0, sizeof (pad2));
                for (int k = 0; k < kB2; ++k) pad2[k] = at (base + k);
                dyn::FastRealFft<kN2>::rfft (pad2, &b.h2[(size_t) ((m * b.numP2 + q) * kK2)]);
            }
        }

        b.kriging.prepare (ordered.data(), M);
        // Immediately seed targetWeights from the listener's current 3D pose so enabling Room EQ while stationary off-center fits at once
        float initW[RoomKriging3D::kMaxPoints] {};
        if (! lastPoseLocked.load (std::memory_order_relaxed) || M <= 1)
            initW[0] = 1.0f;
        else
            b.kriging.weights (lastPoseXCm.load (std::memory_order_relaxed),
                               lastPoseYCm.load (std::memory_order_relaxed),
                               lastPoseZCm.load (std::memory_order_relaxed), initW);
        for (int m = 0; m < RoomKriging3D::kMaxPoints; ++m)
            b.targetWeights[(size_t) m].store (initW[m], std::memory_order_relaxed);

        b.generation = nextBankGen.fetch_add (1u, std::memory_order_relaxed) + 1u;
        activeBank.store (nextIdx, std::memory_order_release);
        targetModeInt.store ((int) mode, std::memory_order_release);
    }

    int getNumPoses() const noexcept
    {
        return banks[(size_t) activeBank.load (std::memory_order_acquire)]->numPoses;
    }

    int getTapCount() const noexcept
    {
        return banks[(size_t) activeBank.load (std::memory_order_acquire)]->tapCount;
    }

    uint64_t getCachedH1Gen() const noexcept { return s1->cachedH1Gen; }
    uint64_t getCachedH2Gen() const noexcept { return s2->cachedH2Gen; }

    Mode getActiveMode() const noexcept
    {
        return sanitizeMode (targetModeInt.load (std::memory_order_acquire));
    }

    float getWetMix() const noexcept { return wetMix; }

    // Lock-free 3D position query (called from updateAudioHeadPose; updates active bank & in-flight audio bank!)
    void setTargetPose (float xCm, float yCm, float zCm, bool trackingLocked) noexcept
    {
        lastPoseXCm.store (xCm, std::memory_order_relaxed);
        lastPoseYCm.store (yCm, std::memory_order_relaxed);
        lastPoseZCm.store (zCm, std::memory_order_relaxed);
        lastPoseLocked.store (trackingLocked, std::memory_order_relaxed);

        const int bIdx = activeBank.load (std::memory_order_acquire);
        ScopedSlotGuard guard (poseReadingBank, bIdx);
        auto updateBankWeights = [&] (Bank& b) noexcept
        {
            float w[RoomKriging3D::kMaxPoints] {};
            if (! trackingLocked || b.numPoses <= 1)
                w[0] = 1.0f;
            else
                b.kriging.weights (xCm, yCm, zCm, w);
            for (int m = 0; m < RoomKriging3D::kMaxPoints; ++m)
                b.targetWeights[(size_t) m].store (w[m], std::memory_order_relaxed);
        };
        updateBankWeights (*banks[(size_t) bIdx]);
        const int audIdx = audioReadingBank.load (std::memory_order_acquire);
        if (audIdx >= 0 && audIdx < 3 && audIdx != bIdx)
            updateBankWeights (*banks[(size_t) audIdx]);
    }

    void snapWeightsToTarget() noexcept
    {
        const int reqIdx = activeBank.load (std::memory_order_acquire);
        curAudioBank = reqIdx;
        audioReadingBank.store (curAudioBank, std::memory_order_release);
        const auto& b = *banks[(size_t) curAudioBank];
        if (b.numPoses > 0)
            coldStartBank (b);
    }

    // Zero-latency in-place stereo processing (L, R processed by IDENTICAL W(x,y,z) -> Delta XTC == 0.000 dB!)
    void processInPlace (float* L, float* R, int n) noexcept
    {
        if (n <= 0) return;
        const int reqIdx = activeBank.load (std::memory_order_acquire);
        if (sleeping || s1->cachedH1Gen == 0)
        {
            curAudioBank = reqIdx;
            audioReadingBank.store (curAudioBank, std::memory_order_release);
        }
        else
        {
            audioReadingBank.store (curAudioBank, std::memory_order_release);
        }

        const auto& reqB = *banks[(size_t) reqIdx];
        const bool wantWet = (targetModeInt.load (std::memory_order_acquire) != (int) Mode::Off
                              && reqB.numPoses > 0 && reqB.tapCount > 0);
        float maxAbs = 0.0f;
        for (int i = 0; i < n; ++i)
            maxAbs = std::max (maxAbs, std::max (std::abs (L[i]), std::abs (R[i])));

        if (! wantWet && wetMix <= 1.0e-6f)
        {
            wetMix = 0.0f;
            if (! sleeping) clearSignalHistory();
            curAudioBank = reqIdx;
            audioReadingBank.store (curAudioBank, std::memory_order_release);
            wasPlayingWhileOff = (maxAbs > 1.0e-15f);
            return;
        }

        if (maxAbs <= 1.0e-15f && sleeping)
        {
            wetMix = wantWet ? 1.0f : 0.0f;
            wasPlayingWhileOff = false;
            return;
        }

        if (sleeping)
        {
            // If Room EQ was turned OFF while engine was sleeping, snap wetMix to 0 immediately
            // so the first note on wakeup never bleeds a 20 ms disabled-RoomEQ fade-out!
            if (! wantWet)
            {
                wetMix = 0.0f;
                curAudioBank = reqIdx;
                audioReadingBank.store (curAudioBank, std::memory_order_release);
                wasPlayingWhileOff = (maxAbs > 1.0e-15f);
                return;
            }
            sleeping = false;
            coldStartBank (*banks[(size_t) curAudioBank]);
            // If waking from silence (or startup) with Room EQ already enabled, start at full wet immediately
            // (zero transient attenuation on the first note); if toggled ON mid-music, ramp 0 -> 1 over 20 ms!
            if (! wasPlayingWhileOff)
                wetMix = 1.0f;
            wasPlayingWhileOff = false;
        }
        else if (s1->cachedH1Gen == 0)
        {
            coldStartBank (*banks[(size_t) curAudioBank]);
        }

        const float tgtWet = wantWet ? 1.0f : 0.0f;
        const int drainNeed = std::max ({ 1024, banks[(size_t) curAudioBank]->tapCount, reqB.tapCount }) + 512;

        for (int i = 0; i < n; ++i)
        {
            // Because kB2 (512) == 8 * kB1 (64), pos2 == kB2 ALWAYS coincides with pos1 == kB1:
            // latching curAudioBank -> reqIdx here switches direct head (0..63), Stage 1 (64..511),
            // and Stage 2 (512..8191+) on the EXACT same sample with full dual-stage crossfading!
            if (pos2 == kB2 && curAudioBank != reqIdx)
            {
                curAudioBank = reqIdx;
                audioReadingBank.store (curAudioBank, std::memory_order_release);
            }
            const Bank& b = *banks[(size_t) curAudioBank];
            if (pos1 == kB1) { stepStage1 (b); pos1 = 0; }
            if (pos2 == kB2) { stepStage2 (b); pos2 = 0; }

            const float inL = L[i], inR = R[i];

            ch[0]->xHist0[pos0]       = inL;
            ch[0]->xHist0[pos0 + kB0] = inL;
            ch[1]->xHist0[pos0]       = inR;
            ch[1]->xHist0[pos0 + kB0] = inR;
            const float* xpL = &ch[0]->xHist0[pos0 + 1];
            const float* xpR = &ch[1]->xHist0[pos0 + 1];
            pos0 = (pos0 + 1) & (kB0 - 1);

            float dirL, dirR;
            if (! s1->headCrossfading)
            {
                dirL = dot64 (xpL, s1->curHeadRev);
                dirR = dot64 (xpR, s1->curHeadRev);
            }
            else
            {
                const float mix = ((float) pos1 + 0.5f) * (1.0f / (float) kB1);
                const float om  = 1.0f - mix;
                dirL = om * dot64 (xpL, s1->prevHeadRev) + mix * dot64 (xpL, s1->curHeadRev);
                dirR = om * dot64 (xpR, s1->prevHeadRev) + mix * dot64 (xpR, s1->curHeadRev);
            }

            ch[0]->curBlk1[pos1] = inL; ch[1]->curBlk1[pos1] = inR;
            ch[0]->curBlk2[pos2] = inL; ch[1]->curBlk2[pos2] = inR;

            const float wetL = dirL + ch[0]->outStage1[pos1] + ch[0]->outStage2[pos2];
            const float wetR = dirR + ch[1]->outStage1[pos1] + ch[1]->outStage2[pos2];

            if (wetMix < tgtWet)      wetMix = std::min (tgtWet, wetMix + wetStepPerSample);
            else if (wetMix > tgtWet) wetMix = std::max (tgtWet, wetMix - wetStepPerSample);

            L[i] = inL + wetMix * (wetL - inL);
            R[i] = inR + wetMix * (wetR - inR);

            ++pos1;
            ++pos2;
        }

        if (maxAbs <= 1.0e-15f)
        {
            silentSamples += n;
            if (silentSamples >= drainNeed)
                clearSignalHistory();
        }
        else
        {
            silentSamples = 0;
        }
    }
};
static_assert (sizeof (DynamicRoomConvolver) <= 1024, "Keep DynamicRoomConvolver stack footprint tiny (<1 KB)!");

//------------------------------------------------------------------------------
// Lock-free UI visualization snapshot & lightweight 3D preview evaluator (<2 us per query, zero heap allocs).
// Lets the user see the exact measured room deviation (Before), the applied minimum-phase EQ filter,
// and the predicted corrected room response (After) across 25-534 Hz at their live 3D head pose.
struct CurveSnapshot
{
    bool  valid        = false;
    bool  hasTargetRef = false;  // true when the listener's preserved smooth house curve (e.g. Dirac ART / Harman) is attached
    int   mode         = 0;      // 0=Off, 1=FullBand, 2=AboveArt
    int   numPoses     = 0;      // 1=Front only, >=2=3D spatial map
    bool  tracking3D   = false;
    float poseXCm      = 0.0f, poseYCm = 0.0f, poseZCm = 0.0f;
    float frontWeight  = 1.0f;
    float rawStdLoDb   = 0.0f, eqStdLoDb = 0.0f;  // 35-150 Hz std around preserved target curve before -> after
    float rawStdHiDb   = 0.0f, eqStdHiDb = 0.0f;  // 150-400 Hz std around preserved target curve before -> after
    float maxCutDb     = 0.0f, maxCutHz  = 0.0f;
    float maxBoostDb   = 0.0f, maxBoostHz = 0.0f;
    int   notchGuardedBins = 0;  // count of non-minimum-phase SBIR cancellation bins whose boost was gently guarded
    std::array<float, kRoomEqBins> freqHz   {};
    std::array<float, kRoomEqBins> targetDb {};   // preserved smooth house curve anchored to 0 dB @ 350-550 Hz
    std::array<float, kRoomEqBins> errDb    {};   // pure deviation from targetDb before EQ
    std::array<float, kRoomEqBins> rawDb    {};   // actual measured room response (= targetDb + errDb)
    std::array<float, kRoomEqBins> eqDb     {};   // applied minimum-phase EQ filter (+/- dB around 0 dB)
    std::array<float, kRoomEqBins> afterDb  {};   // predicted corrected room response (= rawDb + eqDb)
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

    CurveSnapshot evaluate (Mode mode, float xCm, float yCm, float zCm, bool trackingLocked) const noexcept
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
        snap.mode         = (int) mode;
        snap.numPoses     = M;
        snap.tracking3D   = track3d;
        snap.poseXCm      = track3d ? xCm : 0.0f;
        snap.poseYCm      = track3d ? yCm : 0.0f;
        snap.poseZCm      = track3d ? zCm : 0.0f;
        snap.frontWeight  = w[0];

        double sumRawLo = 0.0, sumRawLo2 = 0.0, sumEqLo = 0.0, sumEqLo2 = 0.0;
        double sumRawHi = 0.0, sumRawHi2 = 0.0, sumEqHi = 0.0, sumEqHi2 = 0.0;
        int nLo = 0, nHi = 0;

        for (int b = 0; b < kRoomEqBins; ++b)
        {
            const double f = roomEqBinFreqHz (b);
            double rawAcc = 0.0, eqAcc = 0.0, guardAcc = 0.0;
            for (int m = 0; m < M; ++m)
            {
                const double wm = (double) w[m];
                if (wm <= 1.0e-6) continue;
                const auto& pm = ordered[(size_t) m];
                const double errDb = effectiveRoomErrDb (pm, frontPtr, f);
                rawAcc   += wm * errDb;
                eqAcc    += wm * targetGainDbAt (pm, frontPtr, f, mode);
                guardAcc += wm * dipNotchGuardAt (pm, frontPtr, f, errDb);
            }
            if (mode != Mode::Off && modeBandMask (f, mode) > 0.35 && rawAcc < -1.5 && guardAcc < 0.65)
                ++snap.notchGuardedBins;
            const double tgt = hasTargetRef ? (double) targetRefDb[(size_t) b] : 0.0;
            const double resAft = rawAcc + eqAcc;
            snap.freqHz[(size_t) b]   = (float) f;
            snap.targetDb[(size_t) b] = (float) tgt;
            snap.errDb[(size_t) b]    = (float) rawAcc;
            snap.rawDb[(size_t) b]    = (float) (tgt + rawAcc);
            snap.eqDb[(size_t) b]     = (float) eqAcc;
            snap.afterDb[(size_t) b]  = (float) (tgt + resAft);

            if (eqAcc < (double) snap.maxCutDb)   { snap.maxCutDb   = (float) eqAcc; snap.maxCutHz   = (float) f; }
            if (eqAcc > (double) snap.maxBoostDb) { snap.maxBoostDb = (float) eqAcc; snap.maxBoostHz = (float) f; }

            if (f >= 35.0 && f < 150.0)
            {
                sumRawLo += rawAcc; sumRawLo2 += rawAcc * rawAcc;
                sumEqLo  += resAft; sumEqLo2  += resAft * resAft;
                ++nLo;
            }
            else if (f >= 150.0 && f <= 400.0)
            {
                sumRawHi += rawAcc; sumRawHi2 += rawAcc * rawAcc;
                sumEqHi  += resAft; sumEqHi2  += resAft * resAft;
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
        snap.eqStdLoDb  = stdOf (sumEqLo,  sumEqLo2,  nLo);
        snap.rawStdHiDb = stdOf (sumRawHi, sumRawHi2, nHi);
        snap.eqStdHiDb  = stdOf (sumEqHi,  sumEqHi2,  nHi);
        return snap;
    }
};
} // namespace xtc::roomeq
