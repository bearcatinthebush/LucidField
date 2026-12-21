// Transparent stereo-linked lookahead peak limiter (clip protection).
// Gain is exactly 1.0 unless a peak would exceed the ceiling, so it cannot colour the
// sound in normal operation. Lookahead + min-hold + moving average guarantees the gain
// has reached its target by the time the peak leaves the delay line (no overshoot).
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
        release = 1.0 - std::exp (-1.0 / (releaseMs * 1e-3 * sampleRate));
        delayL.assign ((size_t) la, 0.0f); delayR.assign ((size_t) la, 0.0f);
        targets.assign ((size_t) la + 1, 1.0f);
        avg.assign ((size_t) la, 1.0f);
        sum = (double) la; held = 1.0;
        dPos = tPos = aPos = 0;
        active = 0;
    }

    int getLatency() const { return la; }
    // A ceiling far above any signal turns limiting off: the gain stays exactly 1 (it recovers with the
    // release time if it was below).
    void setCeiling (float linear) { ceiling = linear; }

    // Returns the lowest gain applied in this block (1 = untouched).
    float process (float* L, float* R, int n)
    {
        float minGain = 1.0f;
        for (int i = 0; i < n; ++i)
        {
            const float peak = std::max (std::abs (L[i]), std::abs (R[i]));
            const float t = peak > ceiling ? ceiling / peak : 1.0f;
            // count of targets below 1 in the window: when zero (normal playback) the window
            // minimum is exactly 1 and the O(lookahead) scan is skipped
            active += (t < 1.0f ? 1 : 0) - (targets[(size_t) tPos] < 1.0f ? 1 : 0);
            targets[(size_t) tPos] = t;
            tPos = (tPos + 1) % (la + 1);

            float h = 1.0f;
            if (active > 0)
                for (float x : targets) h = std::min (h, x);

            held = std::min ((double) h, held + (1.0 - held) * release);
            sum += held - avg[(size_t) aPos];
            avg[(size_t) aPos] = (float) held;
            aPos = (aPos + 1) % la;
            const float g = (float) std::min (1.0, sum / la);

            const float yl = delayL[(size_t) dPos], yr = delayR[(size_t) dPos];
            delayL[(size_t) dPos] = L[i]; delayR[(size_t) dPos] = R[i];
            dPos = (dPos + 1) % la;

            L[i] = yl * g; R[i] = yr * g;
            minGain = std::min (minGain, g);
        }
        // keep the running sum numerically exact
        double s = 0; for (float a : avg) s += a; sum = s;
        return minGain;
    }

private:
    int la = 1, dPos = 0, tPos = 0, aPos = 0, active = 0;
    float ceiling = 1.0f;
    double release = 0.001, sum = 1.0, held = 1.0;
    std::vector<float> delayL, delayR, targets, avg;
};
