// Transparent stereo-linked lookahead peak limiter (clip protection).
// Gain is exactly 1.0 unless a peak would exceed the ceiling, so it cannot colour the
// sound in normal operation. Lookahead + min-hold + moving average guarantees the gain
// has reached its target by the time the peak leaves the delay line (no overshoot).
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
        ceiling = std::pow (10.0f, ceilingDb / 20.0f);
        for (auto* d : { &delayL, &delayR, &bassL, &bassR }) d->assign ((size_t) la, 0.0f);
        whole.prepare (la, releaseMs * 1e-3 * sampleRate, 0);
        for (auto* s : { &shareL, &shareR })
            s->prepare (la, kBassReleaseMs * 1e-3 * sampleRate, (int) std::lround (kBassHoldMs * 1e-3 * sampleRate));
        dPos = 0;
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

    // In goes the highest gain each sample may get, out comes the gain for the sample `la` earlier.
    struct GainWindow
    {
        void prepare (int lookahead, double releaseSamples, int holdSamples)
        {
            la = lookahead; hold = holdSamples;
            release = 1.0 - std::exp (-1.0 / releaseSamples);
            reset();
        }

        void reset() noexcept
        {
            targets.assign ((size_t) la + 1, 1.0f);
            avg.assign ((size_t) la, 1.0f);
            sum = (double) la; held = 1.0;
            tPos = aPos = active = wait = 0;
        }

        bool isUnityIdle() const noexcept { return active == 0 && wait == 0 && held >= 1.0; }

        float push (float t) noexcept
        {
            // count of targets below 1 in the window: when zero (normal playback) the window
            // minimum is exactly 1 and the O(lookahead) scan is skipped
            active += (t < 1.0f ? 1 : 0) - (targets[(size_t) tPos] < 1.0f ? 1 : 0);
            targets[(size_t) tPos] = t;
            if (++tPos > la) tPos = 0;

            float h = 1.0f;
            if (active > 0)
                for (float x : targets) h = std::min (h, x);

            if ((double) h <= held) { held = h; wait = hold; }
            else if (wait > 0)      --wait;
            else                    held = std::min ((double) h, held + (1.0 - held) * release);
            sum += held - avg[(size_t) aPos];
            avg[(size_t) aPos] = (float) held;
            if (++aPos >= la) aPos = 0;
            return (float) std::clamp (sum / la, 0.0, 1.0);
        }

        // keep the running sum numerically exact
        void endBlock() noexcept { double s = 0; for (float a : avg) s += a; sum = s; }

        int la = 1, hold = 0, tPos = 0, aPos = 0, active = 0, wait = 0;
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
            if (blkPeak <= ceiling)
            {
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
            if constexpr (bassFirst)
            {
                const float mayL = bassMayStay (L[i], addedL[i], reach), mayR = bassMayStay (R[i], addedR[i], reach);
                sL = shareL.push (mayL); sR = shareR.push (mayR);
                // This sample will get a share between the one in force now and the most it may have: whatever peak is
                // left at either end is for the gain of everything.
                const float nowL = (float) shareL.held, nowR = (float) shareR.held;
                if (std::min (std::min (mayL, mayR), std::min (nowL, nowR)) < 1.0f)
                {
                    auto left = [&] (float l, float r) { return std::max (std::abs (L[i] - (1.0f - l) * addedL[i]), std::abs (R[i] - (1.0f - r) * addedR[i])); };
                    peak = std::max (left (mayL, mayR), left (nowL, nowR));
                }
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
                    yl = std::clamp (yl - (1.0f - sL) * bl, -ceiling / g, ceiling / g);
                    yr = std::clamp (yr - (1.0f - sR) * br, -ceiling / g, ceiling / g);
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

    int la = 1, dPos = 0;
    float ceiling = 1.0f, lowestShare = 1.0f;
    GainWindow whole, shareL, shareR;
    std::vector<float> delayL, delayR, bassL, bassR;
};
