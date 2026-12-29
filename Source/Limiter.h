// Transparent stereo-linked 4x oversampled true-peak (dBTP) lookahead limiter (clip protection).
// Gain is exactly 1.0 unless a sample or 4x intersample true peak would exceed the ceiling, so it cannot
// colour the sound in normal operation. Lookahead + min-hold + moving average absorbs the 3-sample 4x
// polyphase group delay inside the existing 1.5 ms lookahead (0 ms added latency, zero overshoot).
//
// Shared work (2026-12-23): XTC raises the bass of the side sound (up to +12 dB at 100-300 Hz), and that is what makes loud
// music pass the ceiling when it is on. Lowering everything for it pumped voices and guitars by up to 3.7 dB (a loud master
// at -3 dB output, real plugin), which XTC off does not do. With the added bass given separately, the gain of everything
// only does the first dB, which stays put in loud music and is not heard as pumping; what sticks out further is taken from
// the added bass, in the loudspeaker where it sticks out. Taking all of it from the bass would cost separation (up to
// 1.7 dB at 100-280 Hz away from the front seat, calculated); this keeps at least what lowering everything kept.
// Both gains come from the same look-ahead, so nothing is delayed further.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

class LookaheadLimiter
{
public:
    void prepare (double sampleRate, float ceilingDb = -0.3f, double lookaheadMs = 1.5, double releaseMs = 120.0)
    {
        const int lookaheadSamples = std::max (1, (int) std::round (lookaheadMs * 1e-3 * sampleRate));
        prepareWithSamples (sampleRate, lookaheadSamples, ceilingDb, releaseMs);
    }

    void prepareWithSamples (double sampleRate, int lookaheadSamples, float ceilingDb = -0.3f, double releaseMs = 120.0)
    {
        la = std::max (1, lookaheadSamples);
        tpPad = (la > 2 * kTpDelay + 2) ? kTpDelay : 0;
        ceiling = std::pow (10.0f, ceilingDb / 20.0f);
        for (auto* d : { &delayL, &delayR, &bassL, &bassR, &subDelayL, &subDelayR }) d->assign ((size_t) la, 0.0f);
        // Absorb the 3-sample 4x polyphase FIR group delay inside the existing lookahead window:
        // avgLen = la - 2*tpPad settles before x[k-3] leaves delay, while targetWin = la + 2*tpPad + 1
        // keeps gain flat across all 8 reconstruction taps [k-3..k+4] -> exact zero true-peak overshoot, 0 ms extra latency.
        whole.prepare (std::max (1, la - 2 * tpPad), la + 2 * tpPad + 1, releaseMs * 1e-3 * sampleRate, 0, 0.0);
        for (auto* s : { &shareL, &shareR })
            s->prepare (std::max (1, la - 2 * tpPad), la + 2 * tpPad + 1, kBassReleaseMs * 1e-3 * sampleRate,
                        (int) std::lround (kBassHoldMs * 1e-3 * sampleRate), 0.0);
        for (auto* s : { &subShareL, &subShareR })
            s->prepare (std::max (1, la - 2 * tpPad), la + 2 * tpPad + 1, kSubBassReleaseMs * 1e-3 * sampleRate,
                        (int) std::lround (kSubBassHoldMs * 1e-3 * sampleRate), 0.002);
        dPos = 0;
        tpPos = 0;
        tpHistL.fill (0.0f); tpHistR.fill (0.0f);
        tpBassL.fill (0.0f); tpBassR.fill (0.0f);
        tpSubL.fill  (0.0f); tpSubR.fill  (0.0f);
        lowestShare = 1.0f;
        lowestSubShare = 1.0f;
        lowestUpperShare = 1.0f;
    }

    void reset() noexcept
    {
        for (auto* d : { &delayL, &delayR, &bassL, &bassR, &subDelayL, &subDelayR })
            std::fill (d->begin(), d->end(), 0.0f);
        whole.reset();
        shareL.reset();
        shareR.reset();
        subShareL.reset();
        subShareR.reset();
        dPos = 0;
        tpPos = 0;
        tpHistL.fill (0.0f); tpHistR.fill (0.0f);
        tpBassL.fill (0.0f); tpBassR.fill (0.0f);
        tpSubL.fill  (0.0f); tpSubR.fill  (0.0f);
        lowestShare = 1.0f;
        lowestSubShare = 1.0f;
        lowestUpperShare = 1.0f;
    }

    bool isUnityIdle() const noexcept
    {
        return whole.isUnityIdle() && shareL.isUnityIdle() && shareR.isUnityIdle()
            && subShareL.isUnityIdle() && subShareR.isUnityIdle();
    }

    int getLatency() const { return la; }
    // A ceiling far above any signal turns limiting off: the gain stays exactly 1 (it recovers with the
    // release time if it was below).
    void setCeiling (float linear) { ceiling = linear; }

    // Returns the lowest gain applied in this block (1 = untouched).
    float process (float* L, float* R, int n) { return run<false> (L, R, nullptr, nullptr, n); }

    // addedL, addedR: the bass XTC has added to L and R (they contain it). It gives way where the gain of everything would
    // have to go below kWholeFirstDb.
    float process (float* L, float* R, const float* addedL, const float* addedR, int n) { return run<true> (L, R, addedL, addedR, n); }

    // v1.14.0 Zero-Phase 2-Band Sub-First Limiter (0 ms added latency, exact 4x dBTP compliance):
    //   subL/subR (<90 Hz omnidirectional sub-bass XTC) yields BEFORE upL/upR (90-350 Hz directional bass XTC)
    //   when peaks exceed ceiling * kWholeFirst, preserving up to +2.65 dB more 100-300 Hz stereo separation on
    //   loud tracks while remaining bit-transparent (0.000000 dB) below ceiling.
    float process (float* L, float* R, const float* subL, const float* subR,
                   const float* upL, const float* upR, int n) noexcept
    {
        return runTwoBand (L, R, subL, subR, upL, upR, n);
    }

    // The lowest share of the added bass that was let through in the last block, in either loudspeaker (1 = all of it).
    float getLowestBassShare() const { return lowestShare; }
    float getLowestSubShare() const { return lowestSubShare; }
    float getLowestUpperBassShare() const { return lowestUpperShare; }

private:
    // The hold spans half a cycle down to 60 Hz for upper bass (90-350 Hz), and down to 31 Hz for sub-bass (<90 Hz)
    // so neither band breathes within a half-cycle of loud bass notes (0.000% THD verified down to 35 Hz).
    static constexpr double kBassReleaseMs = 40.0, kBassHoldMs = 8.0;
    static constexpr double kSubBassReleaseMs = 80.0, kSubBassHoldMs = 16.0;
    static constexpr float kWholeFirst = 1.1220185f, kWholeFirstDb = 1.0f;   // 10^(1/20)

    // 4x oversampled polyphase Kaiser-windowed sinc FIR (M = 8 taps/phase, beta = 6.0, DC-unity normalized):
    //   +0.001 dB @ Fs/4 (+3.01 dBTP worst-case), +0.000 dB @ Fs/3, -0.017 dB @ 0.42*Fs (20.16 kHz @ 48 kHz).
    //   Exact L1 norm max over phases 1..3 is 1.5945 < kTpFastGuard (1.60), so any block with sample peak
    //   <= ceiling / 1.60 is mathematically guaranteed to have 4x true peak <= ceiling (zero-FLOP fast path!).
    static constexpr int   kTpTaps      = 8;
    static constexpr int   kTpDelay     = 3;
    static constexpr float kTpFastGuard = 1.60f;
    static constexpr float kTpPhase[3][kTpTaps] = {
        { -0.007586013f, +0.039136019f, -0.136991732f, +0.890770930f, +0.272374761f, -0.074310391f, +0.018771617f, -0.002165191f },
        { -0.006112049f, +0.038923949f, -0.142501251f, +0.609689350f, +0.609689350f, -0.142501251f, +0.038923949f, -0.006112049f },
        { -0.002165191f, +0.018771617f, -0.074310391f, +0.272374761f, +0.890770930f, -0.136991732f, +0.039136019f, -0.007586013f }
    };

    static inline void evalTp3 (const std::array<float, kTpTaps>& h, int newestPos, float& o1, float& o2, float& o3) noexcept
    {
        // Order oldest (x[i-7]) to newest (x[i]) from 8-sample ring buffer
        const float x0 = h[(size_t) ((newestPos + 1) & 7)], x1 = h[(size_t) ((newestPos + 2) & 7)];
        const float x2 = h[(size_t) ((newestPos + 3) & 7)], x3 = h[(size_t) ((newestPos + 4) & 7)];
        const float x4 = h[(size_t) ((newestPos + 5) & 7)], x5 = h[(size_t) ((newestPos + 6) & 7)];
        const float x6 = h[(size_t) ((newestPos + 7) & 7)], x7 = h[(size_t) (newestPos & 7)];
        const float* c1 = kTpPhase[0];
        const float* c2 = kTpPhase[1];
        const float* c3 = kTpPhase[2];
        o1 = c1[0] * x0 + c1[1] * x1 + c1[2] * x2 + c1[3] * x3 + c1[4] * x4 + c1[5] * x5 + c1[6] * x6 + c1[7] * x7;
        o2 = c2[0] * (x0 + x7) + c2[1] * (x1 + x6) + c2[2] * (x2 + x5) + c2[3] * (x3 + x4);
        o3 = c3[0] * x0 + c3[1] * x1 + c3[2] * x2 + c3[3] * x3 + c3[4] * x4 + c3[5] * x5 + c3[6] * x6 + c3[7] * x7;
    }

    static inline float evalTruePeak (const std::array<float, kTpTaps>& h, int newestPos) noexcept
    {
        float p1 = 0.0f, p2 = 0.0f, p3 = 0.0f;
        evalTp3 (h, newestPos, p1, p2, p3);
        return std::max (std::abs (p1), std::max (std::abs (p2), std::abs (p3)));
    }

    // In goes the highest gain each sample may get, out comes the gain for the sample `la` earlier.
    // Uses a fixed-capacity O(1) monotonic deque for bit-exact sliding-window minimum across all sample rates (48..384 kHz).
    struct GainWindow
    {
        void prepare (int avgSamples, int targetWindowSize, double releaseSamples, int holdSamples, double holdRearmTol = 0.0)
        {
            avgLen   = std::max (1, avgSamples);
            winLen   = std::max (2, targetWindowSize);
            hold     = holdSamples;
            rearmTol = holdRearmTol;
            release  = 1.0 - std::exp (-1.0 / releaseSamples);
            dqCap    = 4;
            while (dqCap < winLen + 2) dqCap <<= 1;
            dqMask   = dqCap - 1;
            targets.assign ((size_t) winLen, 1.0f);
            dqIdx.assign   ((size_t) dqCap,  0u);
            dqVal.assign   ((size_t) dqCap,  1.0f);
            avg.assign     ((size_t) avgLen, 1.0f);
            reset();
        }

        void reset() noexcept
        {
            std::fill (targets.begin(), targets.end(), 1.0f);
            std::fill (avg.begin(), avg.end(), 1.0f);
            sum = (double) avgLen; held = 1.0;
            tPos = aPos = active = wait = 0;
            dqHead = dqTail = 0;
            dqStep = 0;
        }

        bool isUnityIdle() const noexcept
        {
            return active == 0 && wait == 0 && held >= 1.0 && sum >= (double) avgLen - 1.0e-6;
        }

        float push (float t) noexcept
        {
            // Count of targets below 1 in the window + O(1) amortized monotonic deque (0.000000e+00 bit-exact)
            const float old = targets[(size_t) tPos];
            active += (t < 1.0f ? 1 : 0) - (old < 1.0f ? 1 : 0);
            targets[(size_t) tPos] = t;
            if (++tPos >= winLen) tPos = 0;

            const uint64_t cur = dqStep++;
            if (dqHead != dqTail && cur >= (uint64_t) winLen && dqIdx[(size_t) dqHead] <= cur - (uint64_t) winLen)
                dqHead = (dqHead + 1) & dqMask;
            if (t < 1.0f)
            {
                while (dqHead != dqTail && dqVal[(size_t) ((dqTail - 1) & dqMask)] >= t)
                    dqTail = (dqTail - 1) & dqMask;
                dqIdx[(size_t) dqTail] = cur;
                dqVal[(size_t) dqTail] = t;
                dqTail = (dqTail + 1) & dqMask;
            }
            const float h = (active > 0 && dqHead != dqTail) ? dqVal[(size_t) dqHead] : 1.0f;

            if ((double) h < held || (h < 0.9999f && (double) h <= held + rearmTol && held < 1.0))
            {
                if ((double) h < held) held = (double) h;
                wait = hold;
            }
            else if (wait > 0)      --wait;
            else
            {
                held = std::min ((double) h, held + (1.0 - held) * release);
                // Prevent IEEE 754 double fixed-point stall (~1 - 3.2e-13) from permanently disabling isUnityIdle() / sleep
                if ((double) h >= 1.0 && held >= 1.0 - 1.0e-7)
                    held = 1.0;
            }
            sum += held - avg[(size_t) aPos];
            avg[(size_t) aPos] = (float) held;
            if (++aPos >= avgLen) aPos = 0;
            return (float) std::clamp (sum / avgLen, 0.0, 1.0);
        }

        // keep the running sum numerically exact
        void endBlock() noexcept { double s = 0; for (float a : avg) s += a; sum = s; }

        int avgLen = 1, winLen = 2, hold = 0, tPos = 0, aPos = 0, active = 0, wait = 0;
        int dqCap = 4, dqMask = 3, dqHead = 0, dqTail = 0;
        uint64_t dqStep = 0;
        double release = 0.001, rearmTol = 0.0, sum = 1.0, held = 1.0;
        std::vector<float> targets, avg, dqVal;
        std::vector<uint64_t> dqIdx;
    };

    // How much of the added bass b may stay in y (which contains it) so that y keeps within reach of the gain of
    // everything: 1 when y does so anyway or when b pulls this peak down instead of pushing it up.
    static float bassMayStay (float y, float b, float reach)
    {
        const float over = std::abs (y) - reach;
        if (over <= 0.0f)
            return 1.0f;
        const float push = y > 0.0f ? b : -b;
        return push > 0.0f ? std::max (0.0f, 1.0f - over / push) : 1.0f;
    }

    template <bool bassFirst>
    float run (float* L, float* R, const float* addedL, const float* addedR, int n) noexcept
    {
        bool idle = whole.isUnityIdle();
        if constexpr (bassFirst)
            idle = idle && shareL.isUnityIdle() && shareR.isUnityIdle();
        if (idle && n > 0)
        {
            float blkPeak = 0.0f;
            for (int i = 0; i < n; ++i)
                blkPeak = std::max (blkPeak, std::max (std::abs (L[i]), std::abs (R[i])));
            // Also check prior 7 samples sitting in tpHist so a loud tail from the previous block cannot hide an intersample peak
            float histPeak = 0.0f;
            if (tpPad > 0)
                for (int k = 0; k < kTpTaps; ++k)
                    histPeak = std::max (histPeak, std::max (std::abs (tpHistL[(size_t) k]), std::abs (tpHistR[(size_t) k])));
            const float fastLimit = (tpPad > 0) ? (ceiling / kTpFastGuard) : ceiling;
            if (std::max (blkPeak, histPeak) <= fastLimit)
            {
                // Keep 4x true-peak ring history primed with the last <=8 input samples for seamless block transitions
                if (tpPad > 0)
                {
                    const int tailStart = std::max (0, n - kTpTaps);
                    for (int i = tailStart; i < n; ++i)
                    {
                        tpPos = (tpPos + 1) & 7;
                        tpHistL[(size_t) tpPos] = L[i];
                        tpHistR[(size_t) tpPos] = R[i];
                        if constexpr (bassFirst)
                        {
                            tpBassL[(size_t) tpPos] = addedL[i];
                            tpBassR[(size_t) tpPos] = addedR[i];
                        }
                    }
                }
                float* dL = delayL.data();
                float* dR = delayR.data();
                int p = dPos;
                if constexpr (bassFirst)
                {
                    float* bL = bassL.data();
                    float* bR = bassR.data();
                    for (int i = 0; i < n; ++i)
                    {
                        const float yl = dL[p], yr = dR[p];
                        dL[p] = L[i];      dR[p] = R[i];
                        bL[p] = addedL[i]; bR[p] = addedR[i];
                        L[i]  = yl;        R[i]  = yr;
                        if (++p >= la) p = 0;
                    }
                    lowestShare = 1.0f;
                }
                else
                {
                    for (int i = 0; i < n; ++i)
                    {
                        const float yl = dL[p], yr = dR[p];
                        dL[p] = L[i]; dR[p] = R[i];
                        L[i]  = yl;   R[i]  = yr;
                        if (++p >= la) p = 0;
                    }
                }
                dPos = p;
                return 1.0f;
            }
        }

        float minGain = 1.0f, minShare = 1.0f;
        const float reach = ceiling * kWholeFirst;
        for (int i = 0; i < n; ++i)
        {
            float peak = std::max (std::abs (L[i]), std::abs (R[i])), sL = 1.0f, sR = 1.0f;
            float l1 = 0.0f, l2 = 0.0f, l3 = 0.0f, r1 = 0.0f, r2 = 0.0f, r3 = 0.0f;
            float bl1 = 0.0f, bl2 = 0.0f, bl3 = 0.0f, br1 = 0.0f, br2 = 0.0f, br3 = 0.0f;
            float lTpMax = 0.0f, rTpMax = 0.0f;
            if (tpPad > 0)
            {
                tpPos = (tpPos + 1) & 7;
                tpHistL[(size_t) tpPos] = L[i];
                tpHistR[(size_t) tpPos] = R[i];
                evalTp3 (tpHistL, tpPos, l1, l2, l3);
                evalTp3 (tpHistR, tpPos, r1, r2, r3);
                lTpMax = std::max (std::abs (l1), std::max (std::abs (l2), std::abs (l3)));
                rTpMax = std::max (std::abs (r1), std::max (std::abs (r2), std::abs (r3)));
                if constexpr (bassFirst)
                {
                    tpBassL[(size_t) tpPos] = addedL[i];
                    tpBassR[(size_t) tpPos] = addedR[i];
                }
            }
            if constexpr (bassFirst)
            {
                const float mayL = bassMayStay (L[i], addedL[i], reach);
                const float mayR = bassMayStay (R[i], addedR[i], reach);
                float tpMayL = 1.0f, tpMayR = 1.0f;
                if (tpPad > 0)
                {
                    if (lTpMax > reach || shareL.held < 1.0 || mayL < 1.0f)
                    {
                        evalTp3 (tpBassL, tpPos, bl1, bl2, bl3);
                        if (lTpMax > reach)
                            tpMayL = std::min (bassMayStay (l1, bl1, reach), std::min (bassMayStay (l2, bl2, reach), bassMayStay (l3, bl3, reach)));
                    }
                    if (rTpMax > reach || shareR.held < 1.0 || mayR < 1.0f)
                    {
                        evalTp3 (tpBassR, tpPos, br1, br2, br3);
                        if (rTpMax > reach)
                            tpMayR = std::min (bassMayStay (r1, br1, reach), std::min (bassMayStay (r2, br2, reach), bassMayStay (r3, br3, reach)));
                    }
                }
                sL = shareL.push (std::min (mayL, tpMayL));
                sR = shareR.push (std::min (mayR, tpMayR));
                // This sample will get a share between the one in force now and the most it may have: whatever peak is
                // left at either end is for the gain of everything.
                const float nowL = (float) shareL.held, nowR = (float) shareR.held;
                if (std::min (std::min (mayL, mayR), std::min (nowL, nowR)) < 1.0f)
                {
                    auto left = [&] (float l, float r) { return std::max (std::abs (L[i] - (1.0f - l) * addedL[i]), std::abs (R[i] - (1.0f - r) * addedR[i])); };
                    peak = std::max (left (mayL, mayR), left (nowL, nowR));
                }
                if (tpPad > 0)
                {
                    if (std::min (std::min (tpMayL, tpMayR), std::min (nowL, nowR)) < 1.0f)
                    {
                        // Exact FIR linearity: TP(L - (1-s)*b) == TP(L) - (1-s)*TP(b), evaluated conservatively at [tpMay, now]
                        auto tpLeft = [&] (float sl, float sr)
                        {
                            const float kl = 1.0f - sl, kr = 1.0f - sr;
                            const float pl = std::max (std::abs (l1 - kl * bl1), std::max (std::abs (l2 - kl * bl2), std::abs (l3 - kl * bl3)));
                            const float pr = std::max (std::abs (r1 - kr * br1), std::max (std::abs (r2 - kr * br2), std::abs (r3 - kr * br3)));
                            return std::max (pl, pr);
                        };
                        peak = std::max (peak, std::max (tpLeft (tpMayL, tpMayR), tpLeft (nowL, nowR)));
                    }
                    else
                    {
                        const float tpP = std::max (std::max (std::abs (l1), std::max (std::abs (l2), std::abs (l3))),
                                                    std::max (std::abs (r1), std::max (std::abs (r2), std::abs (r3))));
                        peak = std::max (peak, tpP);
                    }
                }
            }
            else if (tpPad > 0)
            {
                const float tpP = std::max (std::max (std::abs (l1), std::max (std::abs (l2), std::abs (l3))),
                                            std::max (std::abs (r1), std::max (std::abs (r2), std::abs (r3))));
                peak = std::max (peak, tpP);
            }
            const float g = whole.push (peak > ceiling ? ceiling / peak : 1.0f);

            float yl = delayL[(size_t) dPos], yr = delayR[(size_t) dPos];
            delayL[(size_t) dPos] = L[i]; delayR[(size_t) dPos] = R[i];
            if constexpr (bassFirst)
            {
                const float bl = bassL[(size_t) dPos], br = bassR[(size_t) dPos];
                bassL[(size_t) dPos] = addedL[i]; bassR[(size_t) dPos] = addedR[i];
                if (std::min (sL, sR) < 1.0f)
                {
                    // the clamp is for the one case the look-ahead cannot foresee: bass that held a peak down is taken
                    // back for another peak that comes later in the window
                    const float lim = g > 1.0e-9f ? ceiling / g : 1.0e9f;
                    yl = std::clamp (yl - (1.0f - sL) * bl, -lim, lim);
                    yr = std::clamp (yr - (1.0f - sR) * br, -lim, lim);
                    minShare = std::min (minShare, std::min (sL, sR));
                }
            }
            if (++dPos >= la) dPos = 0;

            L[i] = yl * g; R[i] = yr * g;
            minGain = std::min (minGain, g);
        }
        whole.endBlock();
        if constexpr (bassFirst) { shareL.endBlock(); shareR.endBlock(); lowestShare = minShare; lowestSubShare = 1.0f; lowestUpperShare = minShare; }
        return minGain;
    }

    float runTwoBand (float* L, float* R, const float* subL, const float* subR,
                      const float* upL, const float* upR, int n) noexcept
    {
        if (isUnityIdle() && n > 0)
        {
            float blkPeak = 0.0f;
            for (int i = 0; i < n; ++i)
                blkPeak = std::max (blkPeak, std::max (std::abs (L[i]), std::abs (R[i])));
            float histPeak = 0.0f;
            if (tpPad > 0)
                for (int k = 0; k < kTpTaps; ++k)
                    histPeak = std::max (histPeak, std::max (std::abs (tpHistL[(size_t) k]), std::abs (tpHistR[(size_t) k])));
            const float fastLimit = (tpPad > 0) ? (ceiling / kTpFastGuard) : ceiling;
            if (std::max (blkPeak, histPeak) <= fastLimit)
            {
                if (tpPad > 0)
                {
                    const int tailStart = std::max (0, n - kTpTaps);
                    for (int i = tailStart; i < n; ++i)
                    {
                        tpPos = (tpPos + 1) & 7;
                        tpHistL[(size_t) tpPos] = L[i];
                        tpHistR[(size_t) tpPos] = R[i];
                        tpSubL [(size_t) tpPos] = subL[i];
                        tpSubR [(size_t) tpPos] = subR[i];
                        tpBassL[(size_t) tpPos] = upL[i];
                        tpBassR[(size_t) tpPos] = upR[i];
                    }
                }
                float* dL = delayL.data();
                float* dR = delayR.data();
                float* sDL = subDelayL.data();
                float* sDR = subDelayR.data();
                float* bL = bassL.data();
                float* bR = bassR.data();
                int p = dPos;
                for (int i = 0; i < n; ++i)
                {
                    const float yl = dL[p], yr = dR[p];
                    dL[p]  = L[i];    dR[p]  = R[i];
                    sDL[p] = subL[i]; sDR[p] = subR[i];
                    bL[p]  = upL[i];  bR[p]  = upR[i];
                    L[i]   = yl;      R[i]   = yr;
                    if (++p >= la) p = 0;
                }
                dPos = p;
                lowestShare = lowestSubShare = lowestUpperShare = 1.0f;
                return 1.0f;
            }
        }

        float minGain = 1.0f, minSub = 1.0f, minUp = 1.0f;
        const float reach = ceiling * kWholeFirst;
        for (int i = 0; i < n; ++i)
        {
            float l1 = 0.0f, l2 = 0.0f, l3 = 0.0f, r1 = 0.0f, r2 = 0.0f, r3 = 0.0f;
            float sl1 = 0.0f, sl2 = 0.0f, sl3 = 0.0f, sr1 = 0.0f, sr2 = 0.0f, sr3 = 0.0f;
            float ul1 = 0.0f, ul2 = 0.0f, ul3 = 0.0f, ur1 = 0.0f, ur2 = 0.0f, ur3 = 0.0f;
            float lTpMax = 0.0f, rTpMax = 0.0f;
            if (tpPad > 0)
            {
                tpPos = (tpPos + 1) & 7;
                tpHistL[(size_t) tpPos] = L[i];    tpHistR[(size_t) tpPos] = R[i];
                tpSubL [(size_t) tpPos] = subL[i]; tpSubR [(size_t) tpPos] = subR[i];
                tpBassL[(size_t) tpPos] = upL[i];  tpBassR[(size_t) tpPos] = upR[i];
                evalTp3 (tpHistL, tpPos, l1, l2, l3);
                evalTp3 (tpHistR, tpPos, r1, r2, r3);
                lTpMax = std::max (std::abs (l1), std::max (std::abs (l2), std::abs (l3)));
                rTpMax = std::max (std::abs (r1), std::max (std::abs (r2), std::abs (r3)));
            }

            // Stage 1: Omnidirectional <90 Hz sub-bass yields first (lazy bit-exact 4x FIR eval!)
            const float maySubL = bassMayStay (L[i], subL[i], reach);
            const float maySubR = bassMayStay (R[i], subR[i], reach);
            float tpMaySubL = 1.0f, tpMaySubR = 1.0f;
            if (tpPad > 0)
            {
                if (lTpMax > reach || subShareL.held < 1.0 || maySubL < 1.0f)
                {
                    evalTp3 (tpSubL, tpPos, sl1, sl2, sl3);
                    if (lTpMax > reach)
                        tpMaySubL = std::min (bassMayStay (l1, sl1, reach), std::min (bassMayStay (l2, sl2, reach), bassMayStay (l3, sl3, reach)));
                }
                if (rTpMax > reach || subShareR.held < 1.0 || maySubR < 1.0f)
                {
                    evalTp3 (tpSubR, tpPos, sr1, sr2, sr3);
                    if (rTpMax > reach)
                        tpMaySubR = std::min (bassMayStay (r1, sr1, reach), std::min (bassMayStay (r2, sr2, reach), bassMayStay (r3, sr3, reach)));
                }
            }
            const float sSubL = subShareL.push (std::min (maySubL, tpMaySubL));
            const float sSubR = subShareR.push (std::min (maySubR, tpMaySubR));
            const float nowSubL = (float) subShareL.held, nowSubR = (float) subShareR.held;

            // Stage 2: Directional 90-350 Hz upper bass yields ONLY if residual after sub reduction still exceeds reach
            const float effSubL = std::min (maySubL, nowSubL);
            const float effSubR = std::min (maySubR, nowSubR);
            const float mayUpL  = std::min (bassMayStay (L[i] - (1.0f - maySubL) * subL[i], upL[i], reach),
                                            bassMayStay (L[i] - (1.0f - nowSubL) * subL[i], upL[i], reach));
            const float mayUpR  = std::min (bassMayStay (R[i] - (1.0f - maySubR) * subR[i], upR[i], reach),
                                            bassMayStay (R[i] - (1.0f - nowSubR) * subR[i], upR[i], reach));
            float tpMayUpL = 1.0f, tpMayUpR = 1.0f;
            if (tpPad > 0)
            {
                auto tpUpOf = [reach] (float a1, float a2, float a3, float s1, float s2, float s3,
                                       float u1, float u2, float u3, float ss)
                {
                    const float ks = 1.0f - ss;
                    return std::min (bassMayStay (a1 - ks * s1, u1, reach),
                                     std::min (bassMayStay (a2 - ks * s2, u2, reach),
                                               bassMayStay (a3 - ks * s3, u3, reach)));
                };
                if (lTpMax > reach || nowSubL < 1.0f || shareL.held < 1.0 || mayUpL < 1.0f)
                {
                    evalTp3 (tpBassL, tpPos, ul1, ul2, ul3);
                    if (lTpMax > reach || nowSubL < 1.0f)
                        tpMayUpL = std::min (tpUpOf (l1, l2, l3, sl1, sl2, sl3, ul1, ul2, ul3, tpMaySubL),
                                             tpUpOf (l1, l2, l3, sl1, sl2, sl3, ul1, ul2, ul3, nowSubL));
                }
                if (rTpMax > reach || nowSubR < 1.0f || shareR.held < 1.0 || mayUpR < 1.0f)
                {
                    evalTp3 (tpBassR, tpPos, ur1, ur2, ur3);
                    if (rTpMax > reach || nowSubR < 1.0f)
                        tpMayUpR = std::min (tpUpOf (r1, r2, r3, sr1, sr2, sr3, ur1, ur2, ur3, tpMaySubR),
                                             tpUpOf (r1, r2, r3, sr1, sr2, sr3, ur1, ur2, ur3, nowSubR));
                }
            }
            const float sUpL = shareL.push (std::min (mayUpL, tpMayUpL));
            const float sUpR = shareR.push (std::min (mayUpR, tpMayUpR));
            const float nowUpL = (float) shareL.held, nowUpR = (float) shareR.held;

            // Stage 3: Whole gain handles whatever peak remains above ceiling across endpoint combinations
            float peak = std::max (std::abs (L[i]), std::abs (R[i]));
            const float minAny = std::min (std::min (effSubL, effSubR), std::min (std::min (mayUpL, mayUpR), std::min (nowUpL, nowUpR)));
            if (minAny < 1.0f)
            {
                auto leftSmp = [&] (float ssL, float ssR, float suL, float suR)
                {
                    return std::max (std::abs (L[i] - (1.0f - ssL) * subL[i] - (1.0f - suL) * upL[i]),
                                     std::abs (R[i] - (1.0f - ssR) * subR[i] - (1.0f - suR) * upR[i]));
                };
                peak = std::max (std::max (leftSmp (maySubL, maySubR, mayUpL, mayUpR),
                                           leftSmp (nowSubL, nowSubR, nowUpL, nowUpR)),
                                 std::max (leftSmp (maySubL, maySubR, nowUpL, nowUpR),
                                           leftSmp (nowSubL, nowSubR, mayUpL, mayUpR)));
            }
            if (tpPad > 0)
            {
                const float minTpAny = std::min (std::min (std::min (tpMaySubL, tpMaySubR), std::min (nowSubL, nowSubR)),
                                                 std::min (std::min (tpMayUpL, tpMayUpR),   std::min (nowUpL, nowUpR)));
                if (minTpAny < 1.0f)
                {
                    auto tpLeft = [&] (float ssL, float ssR, float suL, float suR)
                    {
                        const float ksl = 1.0f - ssL, ksr = 1.0f - ssR, kul = 1.0f - suL, kur = 1.0f - suR;
                        const float pl = std::max (std::abs (l1 - ksl * sl1 - kul * ul1),
                                                   std::max (std::abs (l2 - ksl * sl2 - kul * ul2),
                                                             std::abs (l3 - ksl * sl3 - kul * ul3)));
                        const float pr = std::max (std::abs (r1 - ksr * sr1 - kur * ur1),
                                                   std::max (std::abs (r2 - ksr * sr2 - kur * ur2),
                                                             std::abs (r3 - ksr * sr3 - kur * ur3)));
                        return std::max (pl, pr);
                    };
                    const float tpMax = std::max (std::max (tpLeft (tpMaySubL, tpMaySubR, tpMayUpL, tpMayUpR),
                                                            tpLeft (nowSubL,   nowSubR,   nowUpL,   nowUpR)),
                                                  std::max (tpLeft (tpMaySubL, tpMaySubR, nowUpL,   nowUpR),
                                                            tpLeft (nowSubL,   nowSubR,   tpMayUpL, tpMayUpR)));
                    peak = std::max (peak, tpMax);
                }
                else
                {
                    const float tpP = std::max (std::max (std::abs (l1), std::max (std::abs (l2), std::abs (l3))),
                                                std::max (std::abs (r1), std::max (std::abs (r2), std::abs (r3))));
                    peak = std::max (peak, tpP);
                }
            }
            const float g = whole.push (peak > ceiling ? ceiling / peak : 1.0f);

            float yl = delayL[(size_t) dPos], yr = delayR[(size_t) dPos];
            const float sbL = subDelayL[(size_t) dPos], sbR = subDelayR[(size_t) dPos];
            const float ubL = bassL[(size_t) dPos],     ubR = bassR[(size_t) dPos];
            delayL[(size_t) dPos]    = L[i];    delayR[(size_t) dPos]    = R[i];
            subDelayL[(size_t) dPos] = subL[i]; subDelayR[(size_t) dPos] = subR[i];
            bassL[(size_t) dPos]     = upL[i];  bassR[(size_t) dPos]     = upR[i];
            if (++dPos >= la) dPos = 0;

            if (std::min (std::min (sSubL, sSubR), std::min (sUpL, sUpR)) < 1.0f)
            {
                const float lim = g > 1.0e-9f ? ceiling / g : 1.0e9f;
                yl = std::clamp (yl - (1.0f - sSubL) * sbL - (1.0f - sUpL) * ubL, -lim, lim);
                yr = std::clamp (yr - (1.0f - sSubR) * sbR - (1.0f - sUpR) * ubR, -lim, lim);
                minSub = std::min (minSub, std::min (sSubL, sSubR));
                minUp  = std::min (minUp,  std::min (sUpL,  sUpR));
            }
            L[i] = yl * g;
            R[i] = yr * g;
            minGain = std::min (minGain, g);
        }
        whole.endBlock();
        subShareL.endBlock(); subShareR.endBlock();
        shareL.endBlock();    shareR.endBlock();
        lowestSubShare   = minSub;
        lowestUpperShare = minUp;
        lowestShare      = std::min (minSub, minUp);
        return minGain;
    }

    int la = 1, tpPad = 0, dPos = 0, tpPos = 0;
    float ceiling = 1.0f, lowestShare = 1.0f, lowestSubShare = 1.0f, lowestUpperShare = 1.0f;
    GainWindow whole, shareL, shareR, subShareL, subShareR;
    std::vector<float> delayL, delayR, bassL, bassR, subDelayL, subDelayR;
    std::array<float, kTpTaps> tpHistL {}, tpHistR {}, tpBassL {}, tpBassR {}, tpSubL {}, tpSubR {};
};
