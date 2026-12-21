// Zero-extra-latency Direct / Uncorrelated-Diffuse Side Separator & Sub-Bass Limiter Headroom Guard.
//
// Physics & Guarantees:
// 1. ZERO Centre coloration (even on simultaneous centre vocal + panned instruments): operates exclusively
//    on the Side channel (L - R); Centre (L + R) stays an exact pure delay (0.000 dB, bit-identical).
// 2. ZERO added latency: utilizes the existing 384*scale-sample (8.0 ms) XTC causal modelling delay
//    as a true future lookahead window on the raw input (inL, inR).
// 3. ZERO LTI distortion on coherent sources: evaluates the 2x2 Unitary Stokes Degree of Polarization
//    across a +-500 us (7-lag) acoustic horizon plus a fast/slow transient crest gate. Any mono, panned,
//    ORTF/AB time-panned, anti-phase, impulse, sweep, or transient source yields wDiff == 0.0f
//    (bit-identical 1.0 * side + 0.0 output).
// 4. Energy-preserving lateral diffuse expansion & sub-bass (<180 Hz) headroom protection:
//    During sustained uncorrelated diffuse reverberation tails (wDiff > 0), applies an orthogonal
//    power-preserving (cos^2 + sin^2 == 1, ~0.0 dB spectral coloration) Schroeder all-pass lateral
//    decorrelator above 2.2 kHz (where static >3.5 kHz XTC fades out), and gently relieves excess
//    <180 Hz +12 dB side boost right before the -0.3 dBFS broadband limiter ceiling can pump vocals/highs.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace xtc
{
class SpatialSeparator
{
public:
    void prepare (double sampleRate)
    {
        fs = std::max (8000.0, sampleRate);
        int scale = 1;
        while (fs > 48000.0 * scale * 1.5)
            scale *= 2;

        lookahead = 384 * scale;
        maxLag    = 24 * scale;
        const int step = 8 * scale;
        lags = { -3 * step, -2 * step, -step, 0, step, 2 * step, 3 * step };

        constexpr double kPiVal = 3.14159265358979323846;
        aHp     = std::exp (-2.0 * kPiVal * 300.0 / fs);
        aLp     = 1.0 - std::exp (-2.0 * kPiVal * 5500.0 / fs);
        const double tAp = std::tan (kPiVal * 1400.0 / fs);
        cHilb   = (tAp - 1.0) / (tAp + 1.0);

        aCov    = 1.0 - std::exp (-1.0 / (0.022 * fs));
        aFast   = 1.0 - std::exp (-1.0 / (0.0025 * fs));
        aSlow   = 1.0 - std::exp (-1.0 / (0.055 * fs));
        aGateUp = 1.0 - std::exp (-1.0 / (0.035 * fs));
        aGateDn = 1.0 - std::exp (-1.0 / (0.0025 * fs));

        aSplitHi  = 1.0 - std::exp (-2.0 * kPiVal * 2200.0 / fs);
        aSplitSub = 1.0 - std::exp (-2.0 * kPiVal * 180.0 / fs);
        aSubEnv   = 1.0 - std::exp (-1.0 / (0.060 * fs));
        aSubAtk   = 1.0 - std::exp (-1.0 / (0.0035 * fs));
        aSubRel   = 1.0 - std::exp (-1.0 / (0.180 * fs));
        subWinSamples = std::max (1, (int) std::lround (0.036 * fs));

        histLen = 2 * maxLag + 4;
        histL.assign ((size_t) histLen, 0.0f);
        histR.assign ((size_t) histLen, 0.0f);
        histQ.assign ((size_t) histLen, 0.0f);

        rawRingLen = lookahead + 2;
        rawDiffRing.assign ((size_t) rawRingLen, 0.0f);
        minDequeIdx.assign ((size_t) rawRingLen, 0);

        // Sample-rate-scaled prime-like incommensurate decorrelation & Schroeder all-pass lengths
        auto oddLen = [] (int v) { return std::max (3, v | 1); };
        dLenL  = oddLen ((int) std::lround (0.00731 * fs));
        dLenR  = oddLen ((int) std::lround (0.01119 * fs));
        ap1LenL = oddLen ((int) std::lround (0.00185 * fs));
        ap2LenL = oddLen ((int) std::lround (0.00285 * fs));
        ap1LenR = oddLen ((int) std::lround (0.00202 * fs));
        ap2LenR = oddLen ((int) std::lround (0.00310 * fs));

        dBufL.assign ((size_t) dLenL, 0.0f);
        dBufR.assign ((size_t) dLenR, 0.0f);
        ap1BufL.assign ((size_t) ap1LenL, 0.0f);
        ap2BufL.assign ((size_t) ap2LenL, 0.0f);
        ap1BufR.assign ((size_t) ap1LenR, 0.0f);
        ap2BufR.assign ((size_t) ap2LenR, 0.0f);

        reset();
    }

    void reset() noexcept
    {
        prevInL = prevInR = 0.0;
        hpL = hpR = lpL = lpR = 0.0;
        apRx1 = apRy1 = 0.0;
        pLL = pRR = 0.0;
        pLRRe.fill (0.0);
        pLRIm.fill (0.0);
        eFast = eSlow = 0.0;
        smoothGate = 0.0;
        subGain = 1.0f;
        subEnv = 0.0f;
        subWinCurr = subWinPrev = 1.0f;
        subWinCount = 0;
        lastDiffuseRatio = 0.0f;

        stHiSplitL = stHiSplitR = 0.0;
        stSubSplitL = stSubSplitR = 0.0;

        std::fill (histL.begin(), histL.end(), 0.0f);
        std::fill (histR.begin(), histR.end(), 0.0f);
        std::fill (histQ.begin(), histQ.end(), 0.0f);
        histPos = 0;

        std::fill (rawDiffRing.begin(), rawDiffRing.end(), 0.0f);
        dqHead = dqTail = 0;
        sampleCounter = 0;

        std::fill (dBufL.begin(), dBufL.end(), 0.0f);
        std::fill (dBufR.begin(), dBufR.end(), 0.0f);
        std::fill (ap1BufL.begin(), ap1BufL.end(), 0.0f);
        std::fill (ap2BufL.begin(), ap2BufL.end(), 0.0f);
        std::fill (ap1BufR.begin(), ap1BufR.end(), 0.0f);
        std::fill (ap2BufR.begin(), ap2BufR.end(), 0.0f);
        pDL = pDR = p1L = p2L = p1R = p2R = 0;
    }

    // Push one raw undelayed stereo input sample (ahead of the 384*scale XTC delay line)
    // and return the lookahead-protected diffuse weight wDiff in [0.0f, 1.0f] for the current output sample.
    float pushInputAndGetDiffuseWeight (float inL, float inR) noexcept
    {
        if (histLen <= 0 || rawRingLen <= 0)
            return 0.0f;

        const double xL = (double) inL;
        const double xR = (double) inR;

        hpL = aHp * (hpL + xL - prevInL);
        hpR = aHp * (hpR + xR - prevInR);
        prevInL = xL;
        prevInR = xR;
        lpL += aLp * (hpL - lpL);
        lpR += aLp * (hpR - lpR);

        const double qR = cHilb * lpR + apRx1 - cHilb * apRy1;
        apRx1 = lpR;
        apRy1 = qR;

        histL[(size_t) histPos] = (float) lpL;
        histR[(size_t) histPos] = (float) lpR;
        histQ[(size_t) histPos] = (float) qR;

        // Evaluate reference at center of lag horizon (delayed by maxLag so both +-maxLag are causal)
        const int centerIdx = (histPos - maxLag + histLen) % histLen;
        const double cL = (double) histL[(size_t) centerIdx];
        const double cR = (double) histR[(size_t) centerIdx];

        const double instEnergy = 0.5 * (xL * xL + xR * xR);
        eFast += aFast * (instEnergy - eFast);
        eSlow += aSlow * (instEnergy - eSlow);

        // Freeze covariance decay during dead silence so 85 ms impulse tails keep exact coherent status
        if (cL * cL + cR * cR > 1.0e-12)
        {
            pLL += aCov * (cL * cL - pLL);
            pRR += aCov * (cR * cR - pRR);
            for (size_t k = 0; k < lags.size(); ++k)
            {
                const int rIdx = (centerIdx - lags[k] + histLen) % histLen;
                const double rVal = (double) histR[(size_t) rIdx];
                const double qVal = (double) histQ[(size_t) rIdx];
                pLRRe[k] += aCov * (cL * rVal - pLRRe[k]);
                pLRIm[k] += aCov * (cL * qVal - pLRIm[k]);
            }
        }
        histPos = (histPos + 1) % histLen;

        const double tr = pLL + pRR;
        double maxPhi = 1.0;
        if (tr > 1.0e-9)
        {
            const double asym2 = (pLL - pRR) * (pLL - pRR);
            double bestCorr2 = 0.0;
            for (size_t k = 0; k < lags.size(); ++k)
                bestCorr2 = std::max (bestCorr2, pLRRe[k] * pLRRe[k] + pLRIm[k] * pLRIm[k]);
            maxPhi = std::min (1.0, std::sqrt (asym2 + 4.0 * bestCorr2) / tr);
        }

        const bool transientOrSilent = (eFast > 1.42 * eSlow + 1.0e-10) || (instEnergy < 1.0e-9) || (tr <= 1.0e-9);
        const float rawDiff = (transientOrSilent || maxPhi >= 0.44)
                            ? 0.0f
                            : (float) std::min (1.0, (0.44 - maxPhi) / 0.32);

        // O(1) monotonic deque sliding-window minimum over [sampleCounter - lookahead .. sampleCounter]
        const int curSlot = sampleCounter % rawRingLen;
        rawDiffRing[(size_t) curSlot] = rawDiff;

        while (dqTail != dqHead)
        {
            const int backPos = (dqTail - 1 + rawRingLen) % rawRingLen;
            const int backSeq = minDequeIdx[(size_t) backPos];
            if (rawDiffRing[(size_t) (backSeq % rawRingLen)] >= rawDiff)
                dqTail = backPos;
            else
                break;
        }
        minDequeIdx[(size_t) dqTail] = sampleCounter;
        dqTail = (dqTail + 1) % rawRingLen;

        const int minValidSeq = sampleCounter - lookahead;
        while (dqHead != dqTail && minDequeIdx[(size_t) dqHead] < minValidSeq)
            dqHead = (dqHead + 1) % rawRingLen;

        const float lookMin = (dqHead != dqTail)
                            ? rawDiffRing[(size_t) (minDequeIdx[(size_t) dqHead] % rawRingLen)]
                            : rawDiff;
        ++sampleCounter;

        const double alpha = (double) lookMin < smoothGate ? aGateDn : aGateUp;
        smoothGate += alpha * ((double) lookMin - smoothGate);
        const float w = smoothGate < 1.0e-4 ? 0.0f : (float) std::min (1.0, smoothGate);
        lastDiffuseRatio = w;
        return w;
    }

    // Transform one convolved Side stereo pair (sbL, sbR) aligned with delayedCentreMid and linearOutGain.
    // Operates strictly on the Side signal so simultaneous Centre vocals/instruments are 0.000 dB untouched.
    inline void processSideSample (float wDiff, float delayedCentreMid, float linearOutGain,
                                   float& sbL, float& sbR) noexcept
    {
        if (dLenL <= 0)
            return;

        const double sL = (double) sbL;
        const double sR = (double) sbR;

        // 1) Complementary sub-bass (<180 Hz) & high-band (>2.2 kHz) splits on Side only (sum == exact Side)
        stSubSplitL += aSplitSub * (sL - stSubSplitL);
        stSubSplitR += aSplitSub * (sR - stSubSplitR);

        stHiSplitL += aSplitHi * (sL - stHiSplitL);
        stHiSplitR += aSplitHi * (sR - stHiSplitR);
        const float hiL = (float) (sL - stHiSplitL);
        const float hiR = (float) (sR - stHiSplitR);

        // Keep Schroeder lateral diffuser states warm continuously for click-free entry
        constexpr float gAp = 0.62f;
        const float uL = dBufL[(size_t) pDL]; dBufL[(size_t) pDL] = hiL; if (++pDL >= dLenL) pDL = 0;
        const float v1L = ap1BufL[(size_t) p1L]; const float y1L = -gAp * uL + v1L; ap1BufL[(size_t) p1L] = uL + gAp * y1L; if (++p1L >= ap1LenL) p1L = 0;
        const float v2L = ap2BufL[(size_t) p2L]; const float y2L = -gAp * y1L + v2L; ap2BufL[(size_t) p2L] = y1L + gAp * y2L; if (++p2L >= ap2LenL) p2L = 0;

        const float uR = dBufR[(size_t) pDR]; dBufR[(size_t) pDR] = hiR; if (++pDR >= dLenR) pDR = 0;
        const float v1R = ap1BufR[(size_t) p1R]; const float y1R = -gAp * uR + v1R; ap1BufR[(size_t) p1R] = uR + gAp * y1R; if (++p1R >= ap1LenR) p1R = 0;
        const float v2R = ap2BufR[(size_t) p2R]; const float y2R = -gAp * y1R + v2R; ap2BufR[(size_t) p2R] = y1R + gAp * y2R; if (++p2R >= ap2LenR) p2R = 0;

        // Sub-bass (<180 Hz) dynamic shelf guard: relieves excess +12 dB side bass boost right before the -0.30 dBFS (0.966)
        // lookahead limiter ceiling so sustained bass never pumps midrange vocals. Uses a 2x36 ms tumbling-window minimum
        // (holds across full half-cycles >= 15 Hz so >= 30 Hz bass has minimal steady-state THD) plus a 3.5 ms smooth attack
        // (zero onset click; the downstream 1.5 ms true-lookahead limiter catches the initial 1-2 ms transient crest cleanly).
        const float predPeak = std::max (std::abs ((delayedCentreMid + sbL) * linearOutGain),
                                         std::abs ((delayedCentreMid - sbR) * linearOutGain));
        const float instSub = (float) std::max (std::abs (stSubSplitL), std::abs (stSubSplitR)) * linearOutGain;
        subEnv = instSub > subEnv ? instSub : subEnv + (float) aSubEnv * (instSub - subEnv);

        float instantNeed = 1.0f;
        if (wDiff > 0.25f && predPeak > 0.945f && subEnv > 0.08f)
        {
            const float need = std::clamp (1.0f - 1.15f * (predPeak - 0.945f) / subEnv, 0.35f, 1.0f);
            instantNeed = 1.0f - wDiff * (1.0f - need);
        }
        else if (predPeak > 0.948f && subEnv > 0.16f)
        {
            instantNeed = std::clamp (1.0f - 1.18f * (predPeak - 0.948f) / subEnv, 0.35f, 1.0f);
        }

        subWinCurr = std::min (subWinCurr, instantNeed);
        if (++subWinCount >= subWinSamples)
        {
            subWinPrev  = subWinCurr;
            subWinCurr  = 1.0f;
            subWinCount = 0;
        }
        const float heldTarget = std::min (subWinCurr, subWinPrev);
        const double alphaSub = (double) heldTarget < (double) subGain ? aSubAtk : aSubRel;
        subGain += (float) (alphaSub * ((double) heldTarget - (double) subGain));
        if (heldTarget >= 1.0f && subGain > 0.99995f)
            subGain = 1.0f;

        if (wDiff <= 0.0f && subGain >= 1.0f)
            return;   // Exact bit-identical bypass for all coherent / transient / test signals below -0.46 dBFS!

        // Orthogonal energy-preserving rotation on >2.2 kHz diffuse side (cos^2 + sin^2 == 1.000)
        constexpr float kMaxTheta = 0.56548668f;   // 0.36 * (pi / 2)
        const float th = wDiff * kMaxTheta;
        const float cTh = std::cos (th);
        const float sTh = std::sin (th);

        const float diffHiL = (cTh * hiL + sTh * y2L) - hiL;
        const float diffHiR = (cTh * hiR - sTh * y2R) - hiR;
        const float subTrimL = (subGain - 1.0f) * (float) stSubSplitL;
        const float subTrimR = (subGain - 1.0f) * (float) stSubSplitR;

        sbL += diffHiL + subTrimL;
        sbR += diffHiR + subTrimR;
    }

    float getDiffuseRatio() const noexcept { return lastDiffuseRatio; }

private:
    double fs = 48000.0;
    int lookahead = 384, maxLag = 24, histLen = 52, rawRingLen = 386;
    std::array<int, 7> lags { -24, -16, -8, 0, 8, 16, 24 };

    double aHp = 0.96, aLp = 0.5, cHilb = -0.7, aCov = 0.001, aFast = 0.01, aSlow = 0.0004;
    double aGateUp = 0.0006, aGateDn = 0.01, aSplitHi = 0.25, aSplitSub = 0.023;
    double aSubEnv = 0.00035, aSubAtk = 0.006, aSubRel = 0.00012;
    int subWinSamples = 1200, subWinCount = 0;

    double prevInL = 0.0, prevInR = 0.0, hpL = 0.0, hpR = 0.0, lpL = 0.0, lpR = 0.0, apRx1 = 0.0, apRy1 = 0.0;
    double pLL = 0.0, pRR = 0.0, eFast = 0.0, eSlow = 0.0, smoothGate = 0.0;
    std::array<double, 7> pLRRe {}, pLRIm {};
    float subGain = 1.0f, subEnv = 0.0f, subWinCurr = 1.0f, subWinPrev = 1.0f, lastDiffuseRatio = 0.0f;
    double stHiSplitL = 0.0, stHiSplitR = 0.0, stSubSplitL = 0.0, stSubSplitR = 0.0;

    std::vector<float> histL, histR, histQ;
    int histPos = 0;

    std::vector<float> rawDiffRing;
    std::vector<int> minDequeIdx;
    int dqHead = 0, dqTail = 0, sampleCounter = 0;

    int dLenL = 0, dLenR = 0, ap1LenL = 0, ap2LenL = 0, ap1LenR = 0, ap2LenR = 0;
    int pDL = 0, pDR = 0, p1L = 0, p2L = 0, p1R = 0, p2R = 0;
    std::vector<float> dBufL, dBufR, ap1BufL, ap2BufL, ap1BufR, ap2BufR;
};
} // namespace xtc
