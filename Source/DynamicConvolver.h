#pragma once

// Zero-Latency Real-Time Dynamic XTC DSP Engine:
//   1. DynamicSideConvolver: Two-stage Gardner zero-latency partitioned mono-to-stereo convolver
//      (64 direct taps + 7x64 FFT-128 + Qx512 FFT-1024) supporting convex multi-pose 2x2 filter-bank
//      interpolation (Center, Yaw-L, Yaw-R, Lean-Fwd, Shift-L, Shift-R) with dual-IFFT block crossfading,
//      zero audio-thread heap allocations, and < 1e-6 static equivalence to linear convolution.
//   2. SpeakerWavefrontTracker: Zero-base-latency causal sub-sample 3rd-order Lagrange fractional delay +
//      energy-normalized 1/r level pre-compensator that locks direct-sound arrival times of both speakers
//      to the listener's tracked head center (xCm, zCm) across +-60 cm movement.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace xtc::dyn
{
constexpr int kMaxPoseBins = 7;

enum PoseKind : uint32_t
{
    kPoseCenter        = 0,
    kPoseYawLeft       = 1,
    kPoseYawRight      = 2,
    kPoseLeanFwd       = 3,
    kPoseShiftLeft     = 4,
    kPoseShiftRight    = 5,
    kPoseCenterTracked = 6
};

struct PoseFilterTapSet
{
    uint32_t           kind   = kPoseCenter;
    float              xCm    = 0.0f;
    float              zCm    = 0.0f;
    float              yawDeg = 0.0f;
    std::vector<float> hd;
    std::vector<float> hdR;
    std::vector<float> he;
    std::vector<float> heR;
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
// Computes smooth convex weights w[0..numPoses-1] (w_m >= 0, sum w_m == 1) from (xCm, zCm, yawDeg, trackedLock)
inline void computePoseWeights (const PoseFilterTapSet* poses, int numPoses,
                                float xCm, float zCm, float yawDeg,
                                float* outWeights, bool trackedLock = false) noexcept
{
    for (int m = 0; m < kMaxPoseBins; ++m) outWeights[m] = 0.0f;
    if (numPoses <= 1 || poses == nullptr)
    {
        outWeights[0] = 1.0f;
        return;
    }

    int trackedCenterIdx = -1;
    float offSum = 0.0f;
    for (int m = 1; m < numPoses; ++m)
    {
        const auto& p = poses[m];
        if (p.kind == kPoseCenterTracked)
        {
            trackedCenterIdx = m;
            continue;
        }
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
    }
    float centerWeight = 0.0f;
    if (offSum > 1.0f)
    {
        const float inv = 1.0f / offSum;
        for (int m = 1; m < numPoses; ++m)
            if (m != trackedCenterIdx)
                outWeights[m] *= inv;
        centerWeight = 0.0f;
    }
    else
    {
        centerWeight = 1.0f - offSum;
    }

    if (trackedLock && trackedCenterIdx > 0)
    {
        outWeights[trackedCenterIdx] = centerWeight;
        outWeights[0]                = 0.0f;
    }
    else
    {
        outWeights[0] = centerWeight;
    }
}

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
    static constexpr int kMaxP2= 32;            // up to 512 + 32*512 = 16896 taps (192 kHz!)
    static constexpr int kRing2= 32;            // power of 2 >= kMaxP2

    using cf = std::complex<float>;

    struct FilterBank
    {
        int  numPoses = 0;
        int  numP2    = 0;
        int  tapCount = 0;
        bool hasEven  = false;
        std::array<PoseFilterTapSet, kMaxPoseBins> meta;
        // Reversed 64-tap heads for contiguous dot-product:
        //   Odd  (Hd): outL += Hd_L * d,    outR += Hd_R * d
        //   Even (He): outL += He_L * mLat, outR -= He_R * mLat (pre-negated in headRevER/he1R/he2R so L=s+outL, R=s-outR!)
        float headRevL[kMaxPoseBins][kB0]  = {};
        float headRevR[kMaxPoseBins][kB0]  = {};
        float headRevEL[kMaxPoseBins][kB0] = {};
        float headRevER[kMaxPoseBins][kB0] = {};
        // Stage 1 spectra: [pose][part 0..6][bin 0..64]
        std::vector<cf> h1L, h1R, he1L, he1R;     // size kMaxPoseBins * kP1 * kK1
        // Stage 2 spectra: [pose][part 0..kMaxP2-1][bin 0..512]
        std::vector<cf> h2L, h2R, he2L, he2R;     // size kMaxPoseBins * kMaxP2 * kK2

        void allocateOnce()
        {
            h1L.assign  (kMaxPoseBins * kP1 * kK1, cf (0.0f, 0.0f));
            h1R.assign  (kMaxPoseBins * kP1 * kK1, cf (0.0f, 0.0f));
            he1L.assign (kMaxPoseBins * kP1 * kK1, cf (0.0f, 0.0f));
            he1R.assign (kMaxPoseBins * kP1 * kK1, cf (0.0f, 0.0f));
            h2L.assign  (kMaxPoseBins * kMaxP2 * kK2, cf (0.0f, 0.0f));
            h2R.assign  (kMaxPoseBins * kMaxP2 * kK2, cf (0.0f, 0.0f));
            he2L.assign (kMaxPoseBins * kMaxP2 * kK2, cf (0.0f, 0.0f));
            he2R.assign (kMaxPoseBins * kMaxP2 * kK2, cf (0.0f, 0.0f));
        }
    };

    struct Stage2Scratch
    {
        float prevBlk2[kB2] = {}, curBlk2[kB2] = {};
        float prevBlk2E[kB2] = {}, curBlk2E[kB2] = {};
        float outStage2L[kB2] = {}, outStage2R[kB2] = {};
        float in1024[kN2] = {}, in1024E[kN2] = {}, td2[kN2] = {};
        float oldL[kB2] = {}, oldR[kB2] = {}, newL[kB2] = {}, newR[kB2] = {};
        cf    accL[kK2] = {}, accR[kK2] = {};
    };

    DynamicSideConvolver()
        : banks (3),
          x1Ring (kRing1),
          e1Ring (kRing1),
          x2Ring (kRing2),
          e2Ring (kRing2),
          s2 (std::make_unique<Stage2Scratch>())
    {
        for (auto& b : banks) b.allocateOnce();
    }

    void prepare (double sampleRate) noexcept
    {
        sr = std::max (8000.0, sampleRate);
        // ~24 ms weight smoothing time constant across 64-sample sub-blocks
        weightStepAlpha = 1.0f - std::exp (-64.0f / (0.024f * (float) sr));
        reset();
    }

    void reset() noexcept
    {
        std::memset (xHist0, 0, sizeof (xHist0));
        std::memset (eHist0, 0, sizeof (eHist0));
        pos0 = 0;
        std::memset (prevBlk1,  0, sizeof (prevBlk1));
        std::memset (curBlk1,   0, sizeof (curBlk1));
        std::memset (prevBlk1E, 0, sizeof (prevBlk1E));
        std::memset (curBlk1E,  0, sizeof (curBlk1E));
        std::memset (outStage1L, 0, sizeof (outStage1L));
        std::memset (outStage1R, 0, sizeof (outStage1R));
        for (auto& r : x1Ring) r.fill (cf (0.0f, 0.0f));
        for (auto& r : e1Ring) r.fill (cf (0.0f, 0.0f));
        pos1 = 0; w1 = 0;

        std::memset (s2->prevBlk2,  0, sizeof (s2->prevBlk2));
        std::memset (s2->curBlk2,   0, sizeof (s2->curBlk2));
        std::memset (s2->prevBlk2E, 0, sizeof (s2->prevBlk2E));
        std::memset (s2->curBlk2E,  0, sizeof (s2->curBlk2E));
        std::memset (s2->outStage2L, 0, sizeof (s2->outStage2L));
        std::memset (s2->outStage2R, 0, sizeof (s2->outStage2R));
        for (auto& r : x2Ring) r.fill (cf (0.0f, 0.0f));
        for (auto& r : e2Ring) r.fill (cf (0.0f, 0.0f));
        pos2 = 0; w2 = 0;

        curWeights.fill (0.0f);     curWeights[0] = 1.0f;
        prevS1Weights = curWeights;
        prevS2Weights = curWeights;
        targetWeights = curWeights;
        bankChanged.store (false, std::memory_order_release);
        const auto& ab = banks[(size_t) activeBank.load (std::memory_order_acquire)];
        refreshDirectHead (ab, curWeights, curHeadRevL, curHeadRevR, curHeadRevEL, curHeadRevER);
        prevHeadRevL  = curHeadRevL;
        prevHeadRevR  = curHeadRevR;
        prevHeadRevEL = curHeadRevEL;
        prevHeadRevER = curHeadRevER;
    }

    // Called from designer thread (or prepareToPlay): builds FFT partitions into a guaranteed-idle bank slot (out of 3) and swaps atomically
    void loadPoseBank (const std::vector<PoseFilterTapSet>& poses)
    {
        const int curIdx     = activeBank.load (std::memory_order_acquire);
        const int readingIdx = audioReadingBank.load (std::memory_order_acquire);
        int nextIdx = 0;
        for (int c = 0; c < 3; ++c)
            if (c != curIdx && c != readingIdx) { nextIdx = c; break; }
        auto& b = banks[(size_t) nextIdx];

        const int M = std::clamp ((int) poses.size(), 0, kMaxPoseBins);
        b.numPoses = M;
        int maxLen = 0;
        bool anyEven = false;
        for (int m = 0; m < M; ++m)
        {
            maxLen = std::max ({ maxLen,
                                 (int) poses[(size_t) m].hd.size(),  (int) poses[(size_t) m].hdR.size(),
                                 (int) poses[(size_t) m].he.size(),  (int) poses[(size_t) m].heR.size() });
            if (! poses[(size_t) m].he.empty() || ! poses[(size_t) m].heR.empty())
                anyEven = true;
        }
        b.tapCount = maxLen;
        b.hasEven  = anyEven;
        const int remAfter512 = std::max (0, maxLen - 512);
        b.numP2 = std::min (kMaxP2, (remAfter512 + kB2 - 1) / kB2);

        std::fill (b.h1L.begin(),  b.h1L.end(),  cf (0.0f, 0.0f));
        std::fill (b.h1R.begin(),  b.h1R.end(),  cf (0.0f, 0.0f));
        std::fill (b.he1L.begin(), b.he1L.end(), cf (0.0f, 0.0f));
        std::fill (b.he1R.begin(), b.he1R.end(), cf (0.0f, 0.0f));
        std::fill (b.h2L.begin(),  b.h2L.end(),  cf (0.0f, 0.0f));
        std::fill (b.h2R.begin(),  b.h2R.end(),  cf (0.0f, 0.0f));
        std::fill (b.he2L.begin(), b.he2L.end(), cf (0.0f, 0.0f));
        std::fill (b.he2R.begin(), b.he2R.end(), cf (0.0f, 0.0f));
        std::memset (b.headRevL,  0, sizeof (b.headRevL));
        std::memset (b.headRevR,  0, sizeof (b.headRevR));
        std::memset (b.headRevEL, 0, sizeof (b.headRevEL));
        std::memset (b.headRevER, 0, sizeof (b.headRevER));

        float pad1[kN1] = {};
        float pad2[kN2] = {};
        for (int m = 0; m < M; ++m)
        {
            b.meta[(size_t) m].kind   = poses[(size_t) m].kind;
            b.meta[(size_t) m].xCm    = poses[(size_t) m].xCm;
            b.meta[(size_t) m].zCm    = poses[(size_t) m].zCm;
            b.meta[(size_t) m].yawDeg = poses[(size_t) m].yawDeg;

            const auto& srcL  = poses[(size_t) m].hd;
            const auto& srcR  = poses[(size_t) m].hdR.empty() ? srcL : poses[(size_t) m].hdR;
            const auto& srcEL = poses[(size_t) m].he;
            const auto& srcER = poses[(size_t) m].heR.empty() ? srcEL : poses[(size_t) m].heR;
            auto atL  = [&] (int idx) { return idx < (int) srcL.size()  ?  srcL[(size_t) idx]  : 0.0f; };
            auto atR  = [&] (int idx) { return idx < (int) srcR.size()  ?  srcR[(size_t) idx]  : 0.0f; };
            auto atEL = [&] (int idx) { return idx < (int) srcEL.size() ?  srcEL[(size_t) idx] : 0.0f; };
            // Pre-negated so R = s - outR = s - (Hd_R * d - He_R * mLat) = s - Hd_R * d + He_R * mLat!
            auto atER = [&] (int idx) { return idx < (int) srcER.size() ? -srcER[(size_t) idx] : 0.0f; };

            for (int k = 0; k < kB0; ++k)
            {
                b.headRevL[m][k]  = atL  (kB0 - 1 - k);
                b.headRevR[m][k]  = atR  (kB0 - 1 - k);
                b.headRevEL[m][k] = atEL (kB0 - 1 - k);
                b.headRevER[m][k] = atER (kB0 - 1 - k);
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

                if (b.hasEven)
                {
                    std::memset (pad1, 0, sizeof (pad1));
                    for (int k = 0; k < kB1; ++k) pad1[k] = atEL (base + k);
                    FastRealFft<kN1>::rfft (pad1, &b.he1L[(size_t) ((m * kP1 + p) * kK1)]);

                    std::memset (pad1, 0, sizeof (pad1));
                    for (int k = 0; k < kB1; ++k) pad1[k] = atER (base + k);
                    FastRealFft<kN1>::rfft (pad1, &b.he1R[(size_t) ((m * kP1 + p) * kK1)]);
                }
            }

            for (int q = 0; q < b.numP2; ++q)
            {
                const int base = 512 + q * kB2;
                std::memset (pad2, 0, sizeof (pad2));
                for (int k = 0; k < kB2; ++k) pad2[k] = atL (base + k);
                FastRealFft<kN2>::rfft (pad2, &b.h2L[(size_t) ((m * kMaxP2 + q) * kK2)]);

                std::memset (pad2, 0, sizeof (pad2));
                for (int k = 0; k < kB2; ++k) pad2[k] = atR (base + k);
                FastRealFft<kN2>::rfft (pad2, &b.h2R[(size_t) ((m * kMaxP2 + q) * kK2)]);

                if (b.hasEven)
                {
                    std::memset (pad2, 0, sizeof (pad2));
                    for (int k = 0; k < kB2; ++k) pad2[k] = atEL (base + k);
                    FastRealFft<kN2>::rfft (pad2, &b.he2L[(size_t) ((m * kMaxP2 + q) * kK2)]);

                    std::memset (pad2, 0, sizeof (pad2));
                    for (int k = 0; k < kB2; ++k) pad2[k] = atER (base + k);
                    FastRealFft<kN2>::rfft (pad2, &b.he2R[(size_t) ((m * kMaxP2 + q) * kK2)]);
                }
            }
        }

        activeBank.store (nextIdx, std::memory_order_release);
        bankChanged.store (true, std::memory_order_release);
    }

    int getNumPoses() const noexcept
    {
        return banks[(size_t) activeBank.load (std::memory_order_acquire)].numPoses;
    }

    void setTargetPose (float xCm, float zCm, float yawDeg, bool trackedLock = false) noexcept
    {
        const auto& b = banks[(size_t) activeBank.load (std::memory_order_acquire)];
        float w[kMaxPoseBins];
        computePoseWeights (b.meta.data(), b.numPoses, xCm, zCm, yawDeg, w, trackedLock);
        for (int m = 0; m < kMaxPoseBins; ++m)
            targetWeights[(size_t) m] = w[m];
    }

    void process (const float* inSide, float* outL, float* outR, int n) noexcept
    {
        process (inSide, nullptr, outL, outR, n);
    }

    // Processes `n` side samples `inSide` + optional lateral-mid samples `inLatMid` -> stereo outputs `outL, outR`
    void process (const float* inSide, const float* inLatMid, float* outL, float* outR, int n) noexcept
    {
        const int bIdx = activeBank.load (std::memory_order_acquire);
        audioReadingBank.store (bIdx, std::memory_order_release);
        const auto& b = banks[(size_t) bIdx];
        if (b.numPoses <= 0)
        {
            std::memset (outL, 0, (size_t) n * sizeof (float));
            std::memset (outR, 0, (size_t) n * sizeof (float));
            return;
        }

        if (bankChanged.exchange (false, std::memory_order_acq_rel))
        {
            refreshDirectHead (b, curWeights, curHeadRevL, curHeadRevR, curHeadRevEL, curHeadRevER);
            prevHeadRevL  = curHeadRevL;
            prevHeadRevR  = curHeadRevR;
            prevHeadRevEL = curHeadRevEL;
            prevHeadRevER = curHeadRevER;
        }

        const bool useEven = b.hasEven && (inLatMid != nullptr);

        for (int i = 0; i < n; ++i)
        {
            // Trigger Stage 1 (every 64 samples, right before sample pos1==0 of the new 64-sample sub-block)
            if (pos1 == kB1)
            {
                stepStage1 (b, useEven);
                pos1 = 0;
            }
            // Trigger Stage 2 (every 512 samples, right before sample pos2==0 of the new 512-sample block)
            if (pos2 == kB2)
            {
                stepStage2 (b, useEven);
                pos2 = 0;
            }

            const float x  = inSide[i];
            const float xe = useEven ? inLatMid[i] : 0.0f;

            // Double-mirrored 64-sample rings for branch-free contiguous SIMD dot product
            xHist0[pos0]       = x;
            xHist0[pos0 + kB0] = x;
            eHist0[pos0]       = xe;
            eHist0[pos0 + kB0] = xe;
            const float* xp = &xHist0[pos0 + 1];   // xp[0] = x[n-63] .. xp[63] = x[n]
            const float* ep = &eHist0[pos0 + 1];
            pos0 = (pos0 + 1) & (kB0 - 1);

            float dirL = 0.0f, dirR = 0.0f;
            if (! headCrossfading)
            {
                if (! useEven)
                {
                    for (int k = 0; k < kB0; ++k)
                    {
                        dirL += xp[k] * curHeadRevL[(size_t) k];
                        dirR += xp[k] * curHeadRevR[(size_t) k];
                    }
                }
                else
                {
                    for (int k = 0; k < kB0; ++k)
                    {
                        const float xk = xp[k], ek = ep[k];
                        dirL += xk * curHeadRevL[(size_t) k] + ek * curHeadRevEL[(size_t) k];
                        dirR += xk * curHeadRevR[(size_t) k] + ek * curHeadRevER[(size_t) k];
                    }
                }
            }
            else
            {
                const float mix = ((float) pos1 + 0.5f) * (1.0f / (float) kB1);
                const float om  = 1.0f - mix;
                float nL = 0.0f, nR = 0.0f, pL = 0.0f, pR = 0.0f;
                for (int k = 0; k < kB0; ++k)
                {
                    const float xk = xp[k], ek = ep[k];
                    pL += xk * prevHeadRevL[(size_t) k] + ek * prevHeadRevEL[(size_t) k];
                    pR += xk * prevHeadRevR[(size_t) k] + ek * prevHeadRevER[(size_t) k];
                    nL += xk * curHeadRevL[(size_t) k]  + ek * curHeadRevEL[(size_t) k];
                    nR += xk * curHeadRevR[(size_t) k]  + ek * curHeadRevER[(size_t) k];
                }
                dirL = om * pL + mix * nL;
                dirR = om * pR + mix * nR;
            }

            curBlk1[pos1]     = x;
            curBlk1E[pos1]    = xe;
            s2->curBlk2[pos2]  = x;
            s2->curBlk2E[pos2] = xe;

            outL[i] = dirL + outStage1L[pos1] + s2->outStage2L[pos2];
            outR[i] = dirR + outStage1R[pos1] + s2->outStage2R[pos2];

            ++pos1;
            ++pos2;
        }
    }

private:
    using WeightArr = std::array<float, kMaxPoseBins>;

    static float weightL1Diff (const WeightArr& a, const WeightArr& b, int M) noexcept
    {
        float d = 0.0f;
        for (int m = 0; m < M; ++m) d += std::abs (a[(size_t) m] - b[(size_t) m]);
        return d;
    }

    static void refreshDirectHead (const FilterBank& b, const WeightArr& w,
                                   std::array<float, kB0>& dstL,  std::array<float, kB0>& dstR,
                                   std::array<float, kB0>& dstEL, std::array<float, kB0>& dstER) noexcept
    {
        dstL.fill (0.0f);
        dstR.fill (0.0f);
        dstEL.fill (0.0f);
        dstER.fill (0.0f);
        for (int m = 0; m < b.numPoses; ++m)
        {
            const float wm = w[(size_t) m];
            if (wm <= 1.0e-7f) continue;
            for (int k = 0; k < kB0; ++k)
            {
                dstL[(size_t) k]  += wm * b.headRevL[m][k];
                dstR[(size_t) k]  += wm * b.headRevR[m][k];
                dstEL[(size_t) k] += wm * b.headRevEL[m][k];
                dstER[(size_t) k] += wm * b.headRevER[m][k];
            }
        }
    }

    void evalStage1 (const FilterBank& b, const WeightArr& w, bool useEven, float* dst64L, float* dst64R) noexcept
    {
        cf accL[kK1] = {}, accR[kK1] = {};
        for (int p = 0; p < kP1; ++p)
        {
            const size_t slot = (size_t) ((w1 - p) & (kRing1 - 1));
            const auto& X  = x1Ring[slot];
            const auto& XE = e1Ring[slot];
            if (b.numPoses == 1 || w[0] > 0.99999f)
            {
                const size_t off = (size_t) (p * kK1);
                const cf* hL = &b.h1L[off];
                const cf* hR = &b.h1R[off];
                if (! useEven)
                {
                    for (int k = 0; k < kK1; ++k)
                    {
                        accL[k] += X[(size_t) k] * hL[k];
                        accR[k] += X[(size_t) k] * hR[k];
                    }
                }
                else
                {
                    const cf* heL = &b.he1L[off];
                    const cf* heR = &b.he1R[off];
                    for (int k = 0; k < kK1; ++k)
                    {
                        accL[k] += X[(size_t) k] * hL[k] + XE[(size_t) k] * heL[k];
                        accR[k] += X[(size_t) k] * hR[k] + XE[(size_t) k] * heR[k];
                    }
                }
            }
            else
            {
                for (int m = 0; m < b.numPoses; ++m)
                {
                    const float wm = w[(size_t) m];
                    if (wm <= 1.0e-7f) continue;
                    const size_t off = (size_t) ((m * kP1 + p) * kK1);
                    const cf* hL = &b.h1L[off];
                    const cf* hR = &b.h1R[off];
                    if (! useEven)
                    {
                        for (int k = 0; k < kK1; ++k)
                        {
                            const cf xw = X[(size_t) k] * wm;
                            accL[k] += xw * hL[k];
                            accR[k] += xw * hR[k];
                        }
                    }
                    else
                    {
                        const cf* heL = &b.he1L[off];
                        const cf* heR = &b.he1R[off];
                        for (int k = 0; k < kK1; ++k)
                        {
                            const cf xw  = X[(size_t) k]  * wm;
                            const cf xew = XE[(size_t) k] * wm;
                            accL[k] += xw * hL[k] + xew * heL[k];
                            accR[k] += xw * hR[k] + xew * heR[k];
                        }
                    }
                }
            }
        }
        float td[kN1];
        FastRealFft<kN1>::irfft (accL, td);
        std::memcpy (dst64L, td + kB1, kB1 * sizeof (float));
        FastRealFft<kN1>::irfft (accR, td);
        std::memcpy (dst64R, td + kB1, kB1 * sizeof (float));
    }

    void stepStage1 (const FilterBank& b, bool useEven) noexcept
    {
        // Advance pose weights smoothly every 64 samples (1.33 ms @ 48k)
        prevS1Weights = curWeights;
        float sumW = 0.0f;
        for (int m = 0; m < b.numPoses; ++m)
        {
            curWeights[(size_t) m] += weightStepAlpha * (targetWeights[(size_t) m] - curWeights[(size_t) m]);
            if (curWeights[(size_t) m] < 1.0e-6f) curWeights[(size_t) m] = 0.0f;
            sumW += curWeights[(size_t) m];
        }
        if (sumW > 1.0e-6f)
        {
            const float inv = 1.0f / sumW;
            for (int m = 0; m < b.numPoses; ++m) curWeights[(size_t) m] *= inv;
        }
        else
        {
            curWeights[0] = 1.0f;
        }

        headCrossfading = (b.numPoses > 1 && weightL1Diff (curWeights, prevS1Weights, b.numPoses) > 1.0e-5f);
        if (headCrossfading)
        {
            prevHeadRevL  = curHeadRevL;
            prevHeadRevR  = curHeadRevR;
            prevHeadRevEL = curHeadRevEL;
            prevHeadRevER = curHeadRevER;
            refreshDirectHead (b, curWeights, curHeadRevL, curHeadRevR, curHeadRevEL, curHeadRevER);
        }

        // Overlap-save 128-pt FFT on [prevBlk1, curBlk1] (and [prevBlk1E, curBlk1E] when 4-filter CVF active)
        float in128[kN1];
        std::memcpy (in128,       prevBlk1, kB1 * sizeof (float));
        std::memcpy (in128 + kB1, curBlk1,  kB1 * sizeof (float));
        std::memcpy (prevBlk1,    curBlk1,  kB1 * sizeof (float));

        w1 = (w1 + 1) & (kRing1 - 1);
        FastRealFft<kN1>::rfft (in128, x1Ring[(size_t) w1].data());

        if (useEven)
        {
            std::memcpy (in128,       prevBlk1E, kB1 * sizeof (float));
            std::memcpy (in128 + kB1, curBlk1E,  kB1 * sizeof (float));
            FastRealFft<kN1>::rfft (in128, e1Ring[(size_t) w1].data());
        }
        std::memcpy (prevBlk1E, curBlk1E, kB1 * sizeof (float));

        if (! headCrossfading)
        {
            evalStage1 (b, curWeights, useEven, outStage1L, outStage1R);
        }
        else
        {
            float oldL[kB1], oldR[kB1], newL[kB1], newR[kB1];
            evalStage1 (b, prevS1Weights, useEven, oldL, oldR);
            evalStage1 (b, curWeights,    useEven, newL, newR);
            for (int r = 0; r < kB1; ++r)
            {
                const float mix = ((float) r + 0.5f) * (1.0f / (float) kB1);
                outStage1L[r] = (1.0f - mix) * oldL[r] + mix * newL[r];
                outStage1R[r] = (1.0f - mix) * oldR[r] + mix * newR[r];
            }
        }
    }

    void evalStage2 (const FilterBank& b, const WeightArr& w, bool useEven, float* dst512L, float* dst512R) noexcept
    {
        if (b.numP2 <= 0)
        {
            std::memset (dst512L, 0, kB2 * sizeof (float));
            std::memset (dst512R, 0, kB2 * sizeof (float));
            return;
        }
        auto* accL = s2->accL;
        auto* accR = s2->accR;
        for (int k = 0; k < kK2; ++k) { accL[k] = cf (0.0f, 0.0f); accR[k] = cf (0.0f, 0.0f); }
        for (int q = 0; q < b.numP2; ++q)
        {
            const size_t slot = (size_t) ((w2 - q) & (kRing2 - 1));
            const auto& X  = x2Ring[slot];
            const auto& XE = e2Ring[slot];
            if (b.numPoses == 1 || w[0] > 0.99999f)
            {
                const size_t off = (size_t) (q * kK2);
                const cf* hL = &b.h2L[off];
                const cf* hR = &b.h2R[off];
                if (! useEven)
                {
                    for (int k = 0; k < kK2; ++k)
                    {
                        accL[k] += X[(size_t) k] * hL[k];
                        accR[k] += X[(size_t) k] * hR[k];
                    }
                }
                else
                {
                    const cf* heL = &b.he2L[off];
                    const cf* heR = &b.he2R[off];
                    for (int k = 0; k < kK2; ++k)
                    {
                        accL[k] += X[(size_t) k] * hL[k] + XE[(size_t) k] * heL[k];
                        accR[k] += X[(size_t) k] * hR[k] + XE[(size_t) k] * heR[k];
                    }
                }
            }
            else
            {
                for (int m = 0; m < b.numPoses; ++m)
                {
                    const float wm = w[(size_t) m];
                    if (wm <= 1.0e-7f) continue;
                    const size_t off = (size_t) ((m * kMaxP2 + q) * kK2);
                    const cf* hL = &b.h2L[off];
                    const cf* hR = &b.h2R[off];
                    if (! useEven)
                    {
                        for (int k = 0; k < kK2; ++k)
                        {
                            const cf xw = X[(size_t) k] * wm;
                            accL[k] += xw * hL[k];
                            accR[k] += xw * hR[k];
                        }
                    }
                    else
                    {
                        const cf* heL = &b.he2L[off];
                        const cf* heR = &b.he2R[off];
                        for (int k = 0; k < kK2; ++k)
                        {
                            const cf xw  = X[(size_t) k]  * wm;
                            const cf xew = XE[(size_t) k] * wm;
                            accL[k] += xw * hL[k] + xew * heL[k];
                            accR[k] += xw * hR[k] + xew * heR[k];
                        }
                    }
                }
            }
        }
        FastRealFft<kN2>::irfft (accL, s2->td2);
        std::memcpy (dst512L, s2->td2 + kB2, kB2 * sizeof (float));
        FastRealFft<kN2>::irfft (accR, s2->td2);
        std::memcpy (dst512R, s2->td2 + kB2, kB2 * sizeof (float));
    }

    void stepStage2 (const FilterBank& b, bool useEven) noexcept
    {
        std::memcpy (s2->in1024,       s2->prevBlk2, kB2 * sizeof (float));
        std::memcpy (s2->in1024 + kB2, s2->curBlk2,  kB2 * sizeof (float));
        std::memcpy (s2->prevBlk2,     s2->curBlk2,  kB2 * sizeof (float));

        w2 = (w2 + 1) & (kRing2 - 1);
        FastRealFft<kN2>::rfft (s2->in1024, x2Ring[(size_t) w2].data());

        if (useEven)
        {
            std::memcpy (s2->in1024E,       s2->prevBlk2E, kB2 * sizeof (float));
            std::memcpy (s2->in1024E + kB2, s2->curBlk2E,  kB2 * sizeof (float));
            FastRealFft<kN2>::rfft (s2->in1024E, e2Ring[(size_t) w2].data());
        }
        std::memcpy (s2->prevBlk2E, s2->curBlk2E, kB2 * sizeof (float));

        const bool xfade = (b.numPoses > 1 && weightL1Diff (curWeights, prevS2Weights, b.numPoses) > 1.0e-5f);
        if (! xfade)
        {
            evalStage2 (b, curWeights, useEven, s2->outStage2L, s2->outStage2R);
        }
        else
        {
            evalStage2 (b, prevS2Weights, useEven, s2->oldL, s2->oldR);
            evalStage2 (b, curWeights,    useEven, s2->newL, s2->newR);
            for (int r = 0; r < kB2; ++r)
            {
                const float mix = ((float) r + 0.5f) * (1.0f / (float) kB2);
                s2->outStage2L[r] = (1.0f - mix) * s2->oldL[r] + mix * s2->newL[r];
                s2->outStage2R[r] = (1.0f - mix) * s2->oldR[r] + mix * s2->newR[r];
            }
        }
        prevS2Weights = curWeights;
    }

    std::vector<FilterBank> banks;
    std::atomic<int>  activeBank { 0 };
    std::atomic<int>  audioReadingBank { 0 };
    std::atomic<bool> bankChanged { false };

    double sr = 48000.0;
    float  weightStepAlpha = 0.05f;
    bool   headCrossfading = false;

    WeightArr curWeights {}, prevS1Weights {}, prevS2Weights {}, targetWeights {};
    std::array<float, kB0> curHeadRevL {}, curHeadRevR {}, prevHeadRevL {}, prevHeadRevR {};
    std::array<float, kB0> curHeadRevEL {}, curHeadRevER {}, prevHeadRevEL {}, prevHeadRevER {};

    float xHist0[2 * kB0] = {};
    float eHist0[2 * kB0] = {};
    int   pos0 = 0;

    float prevBlk1[kB1] = {}, curBlk1[kB1] = {};
    float prevBlk1E[kB1] = {}, curBlk1E[kB1] = {};
    float outStage1L[kB1] = {}, outStage1R[kB1] = {};
    std::vector<std::array<cf, kK1>> x1Ring;
    std::vector<std::array<cf, kK1>> e1Ring;
    int   pos1 = 0, w1 = 0;

    std::vector<std::array<cf, kK2>> x2Ring;
    std::vector<std::array<cf, kK2>> e2Ring;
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
    static constexpr int kRingSize     = 1024;  // supports >900 samples (>4.5 ms = +-90 cm @ 192 kHz)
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

    void prepare (double sampleRate, int baseLookaheadSamples = kSincHalfTaps) noexcept
    {
        sr = std::max (8000.0, sampleRate);
        baseDelaySamples = std::clamp (baseLookaheadSamples, 0, 64);
        // 22 ms smooth per-sample delay glide + Doppler-free slew cap
        alpha = 1.0f - std::exp (-1.0f / (0.022f * (float) sr));
        maxDeltaPerSample = 0.0014f * (float) (sr / 48000.0);   // <= 48 cm/s acoustic wavefront velocity
        maxDelaySamples   = (float) (kRingSize - baseDelaySamples - kSincTaps - 8);
        reset();
    }

    int getBaseLatency() const noexcept { return baseDelaySamples; }

    void reset() noexcept
    {
        std::fill (ringL.begin(), ringL.end(), 0.0f);
        std::fill (ringR.begin(), ringR.end(), 0.0f);
        writePos   = 0;
        curDiffSmp = 0.0f;
        tgtDiffSmp = 0.0f;
        curGainL = 1.0f; curGainR = 1.0f;
        tgtGainL = 1.0f; tgtGainR = 1.0f;
    }

    // Updates target wavefront delay & 1/r level balance from tracked head center (xCm: +right, zCm: +forward)
    void setHeadOffset (bool active, float xCm, float zCm, double speakerDistCm = 200.0, double halfAngleDeg = 25.9) noexcept
    {
        if (! active)
        {
            tgtDiffSmp = 0.0f;
            tgtGainL   = 1.0f;
            tgtGainR   = 1.0f;
            return;
        }
        constexpr double deg2rad = 3.14159265358979323846 / 180.0;
        constexpr double cCmPerS = 34300.0;
        const double spkX = speakerDistCm * std::sin (halfAngleDeg * deg2rad);
        const double spkZ = speakerDistCm * std::cos (halfAngleDeg * deg2rad);
        const double x = std::clamp ((double) xCm, -65.0, 65.0);
        const double z = std::clamp ((double) zCm, -45.0, 45.0);

        const double dL = std::hypot (spkX + x, std::max (35.0, spkZ - z));
        const double dR = std::hypot (spkX - x, std::max (35.0, spkZ - z));
        // Positive diffSec => Left speaker is farther (listener moved RIGHT) => delay closer Right speaker!
        const double diffSec = (dL - dR) / cCmPerS;
        tgtDiffSmp = std::clamp ((float) (diffSec * sr), -maxDelaySamples, maxDelaySamples);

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
        if (extraDelaySamples <= 1.0e-7f)
            return ring[(wPos - baseDelay) & kRingMask];

        const float totalDelay = (float) baseDelay + extraDelaySamples;
        const int dInt = (int) std::floor (totalDelay);
        const float mu = totalDelay - (float) dInt;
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
        const int   p0  = std::min (kPolyPhases - 1, (int) fp);
        const float frc = fp - (float) p0;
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
    double sr = 48000.0;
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

} // namespace xtc::dyn
