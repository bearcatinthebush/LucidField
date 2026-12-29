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
        for (auto* d : { &delayL, &delayR, &bassL, &bassR }) d->assign ((size_t) la, 0.0f);
        // Absorb the 3-sample 4x polyphase FIR group delay inside the existing lookahead window:
        // avgLen = la - 2*tpPad settles before x[k-3] leaves delay, while targetWin = la + 2*tpPad + 1
        // keeps gain flat across all 8 reconstruction taps [k-3..k+4] -> exact zero true-peak overshoot, 0 ms extra latency.
        whole.prepare (std::max (1, la - 2 * tpPad), la + 2 * tpPad + 1, releaseMs * 1e-3 * sampleRate, 0);
        for (auto* s : { &shareL, &shareR })
            s->prepare (std::max (1, la - 2 * tpPad), la + 2 * tpPad + 1, kBassReleaseMs * 1e-3 * sampleRate,
                        (int) std::lround (kBassHoldMs * 1e-3 * sampleRate));
        dPos = 0;
        tpPos = 0;
        tpHistL.fill (0.0f); tpHistR.fill (0.0f);
        tpBassL.fill (0.0f); tpBassR.fill (0.0f);
        lowestShare = 1.0f;
    }

    void reset() noexcept
    {
        for (auto* d : { &delayL, &delayR, &bassL, &bassR })
            std::fill (d->begin(), d->end(), 0.0f);
        whole.reset();
        shareL.reset();
        shareR.reset();
        dPos = 0;
        tpPos = 0;
        tpHistL.fill (0.0f); tpHistR.fill (0.0f);
        tpBassL.fill (0.0f); tpBassR.fill (0.0f);
        lowestShare = 1.0f;
    }

    bool isUnityIdle() const noexcept
    {
        return whole.isUnityIdle() && shareL.isUnityIdle() && shareR.isUnityIdle();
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

    // The lowest share of the added bass that was let through in the last block, in either loudspeaker (1 = all of it).
    float getLowestBassShare() const { return lowestShare; }

private:
    // The hold spans half a cycle down to 60 Hz: without it the share would breathe within each cycle of a loud bass
    // note (0.7-1.4 % distortion with a plain release of 120 or 60 ms, 0.00 % with this).
    static constexpr double kBassReleaseMs = 40.0, kBassHoldMs = 8.0;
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
    struct GainWindow
    {
        void prepare (int avgSamples, int targetWindowSize, double releaseSamples, int holdSamples)
        {
            avgLen = std::max (1, avgSamples);
            winLen = std::max (2, targetWindowSize);
            hold   = holdSamples;
            release = 1.0 - std::exp (-1.0 / releaseSamples);
            targets.assign ((size_t) winLen, 1.0f);
            avg.assign ((size_t) avgLen, 1.0f);
            reset();
        }

        void reset() noexcept
        {
            std::fill (targets.begin(), targets.end(), 1.0f);
            std::fill (avg.begin(), avg.end(), 1.0f);
            sum = (double) avgLen; held = 1.0;
            tPos = aPos = active = wait = 0;
        }

        bool isUnityIdle() const noexcept
        {
            return active == 0 && wait == 0 && held >= 1.0 && sum >= (double) avgLen - 1.0e-6;
        }

        float push (float t) noexcept
        {
            // count of targets below 1 in the window: when zero (normal playback) the window
            // minimum is exactly 1 and the O(winLen) scan is skipped
            active += (t < 1.0f ? 1 : 0) - (targets[(size_t) tPos] < 1.0f ? 1 : 0);
            targets[(size_t) tPos] = t;
            if (++tPos >= winLen) tPos = 0;

            float h = 1.0f;
            if (active > 0)
                for (float x : targets) h = std::min (h, x);

            if ((double) h <= held) { held = h; wait = hold; }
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
        double release = 0.001, sum = 1.0, held = 1.0;
        std::vector<float> targets, avg;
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
            if (tpPad > 0)
            {
                tpPos = (tpPos + 1) & 7;
                tpHistL[(size_t) tpPos] = L[i];
                tpHistR[(size_t) tpPos] = R[i];
                evalTp3 (tpHistL, tpPos, l1, l2, l3);
                evalTp3 (tpHistR, tpPos, r1, r2, r3);
                if constexpr (bassFirst)
                {
                    tpBassL[(size_t) tpPos] = addedL[i];
                    tpBassR[(size_t) tpPos] = addedR[i];
                    evalTp3 (tpBassL, tpPos, bl1, bl2, bl3);
                    evalTp3 (tpBassR, tpPos, br1, br2, br3);
                }
            }
            if constexpr (bassFirst)
            {
                const float mayL = bassMayStay (L[i], addedL[i], reach);
                const float mayR = bassMayStay (R[i], addedR[i], reach);
                float tpMayL = 1.0f, tpMayR = 1.0f;
                if (tpPad > 0)
                {
                    tpMayL = std::min (bassMayStay (l1, bl1, reach), std::min (bassMayStay (l2, bl2, reach), bassMayStay (l3, bl3, reach)));
                    tpMayR = std::min (bassMayStay (r1, br1, reach), std::min (bassMayStay (r2, br2, reach), bassMayStay (r3, br3, reach)));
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
        if constexpr (bassFirst) { shareL.endBlock(); shareR.endBlock(); lowestShare = minShare; }
        return minGain;
    }

    int la = 1, tpPad = 0, dPos = 0, tpPos = 0;
    float ceiling = 1.0f, lowestShare = 1.0f;
    GainWindow whole, shareL, shareR;
    std::vector<float> delayL, delayR, bassL, bassR;
    std::array<float, kTpTaps> tpHistL {}, tpHistR {}, tpBassL {}, tpBassR {};
};
