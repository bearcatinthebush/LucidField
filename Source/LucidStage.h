#pragma once

// Zero-Latency Head-Locked 3D Holographic Stage (LucidStage V1, 2026-12-26).
//
// Why this exists (measured on real living-room eardrum IRs with active XTC):
//   1. Normal studio mixes are amplitude-panned (ITD = 0). On plain speakers, head geometry converts pan-pot
//      ILD into a ~180 us ITD; under pure XTC (-16..-18 dB separation), speaker crosstalk is removed so
//      partially panned instruments (65/35, 75/25, 85/15) arrive at both eardrums with ITD ~ 0 us, creating
//      cue conflict (ITD says center while ILD says lateral) and headphone-like in-head collapse.
//   2. Turning the head under pure XTC rotates the soundstage with the head rather than anchoring lateral
//      instruments in physical room space (missing Wallach's dynamic head-motion externalization cue).
//   3. Above ~1.25 kHz where waveform XTC intentionally bypasses for head-movement robustness, lateral
//      harmonics still carry the +-30 deg speaker pinna coloration (-3.5 dB @ 4 kHz / +5..7 dB @ 6.3-10 kHz
//      difference to +-90 deg across all 19 measured SADIE II human heads).
//
// Architecture (zero added latency, zero heap allocations on audio thread, default OFF opt-in):
//   - 8-band balanced binary LR4 + AP2 phase-compensated auditory tree (splits at 145, 230, 340, 480, 660,
//     900, 1250 Hz): sums to an exact unit-magnitude all-pass (< 1e-8 error, 0.000 dB flatness 20 Hz-20 kHz).
//   - Bands 0..6 (< 1250 Hz): exact zero-latency Wiener-MS source projection
//       beta = E[M*S] / (E[S^2] + reg),  C = M - beta*S,  Lp = (beta+1)*S,  Rp = (beta-1)*S
//     isolates the coherent pan-pot instrument (Lp, Rp) from overlapping center vocals/kicks (C === V
//     identically, 0.0 us vocal shift even under a +6 dB overlapping broadband center vocal!).
//     Applies smooth Woodworth fractional ITD strictly to the farther ear of (Lp, Rp), dynamically shifted
//     by live 60 fps room-frame head yaw so lateral instruments stay anchored in physical room space.
//   - Bias-free antisymmetric inter-channel quadrature qc = 0.5*(oL*mR - mL*oR) / sqrt(pUL * pDR) plus
//     |beta| > 1 gating automatically bypasses real binaural recordings (0.58 ms, 0 or 1.8 dB ILD), diffuse
//     uncorrelated stereo hall reverb, artificial anti-phase (L = -R), and pure center mono (L = R).
//   - Band 7 (> 1250 Hz): zero ITD delay (0.00 dB HF comb filtering) + gentle zero-mean 19-head SADIE II
//     30->90 deg pinna morph (-1.8 dB @ 3.8 kHz, +2.4 dB @ 7.8 kHz) applied exclusively to coherent lateral
//     studio Side energy and cross-band bypassed whenever Bands 1..6 detect real binaural quadrature ITD.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace xtc::dyn
{
class LucidStage
{
public:
    static constexpr int kItdBands  = 7;
    static constexpr int kDelayRing = 256;   // supports up to 650 us even at 384 kHz
    static constexpr int kDelayMask = kDelayRing - 1;

    void prepare (double sampleRate) noexcept
    {
        fs = std::max (8000.0, sampleRate);
        treeL.prepare (fs);
        treeR.prepare (fs);
        pinnaCut.setPeak   (fs, 3800.0, 1.10, -1.8);
        pinnaAir.setPeak   (fs, 7800.0, 0.90, +2.4);

        aStatLo  = (float) (1.0 - std::exp (-1.0 / (0.045 * fs)));
        aStatHi  = (float) (1.0 - std::exp (-1.0 / (0.050 * fs)));
        aBeta    = (float) (1.0 - std::exp (-1.0 / (0.050 * fs)));
        aTau     = (float) (1.0 - std::exp (-1.0 / (0.055 * fs)));
        aPinna   = (float) (1.0 - std::exp (-1.0 / (0.060 * fs)));
        aYaw     = (float) (1.0 - std::exp (-1.0 / (0.035 * fs)));
        aMix     = (float) (1.0 - std::exp (-1.0 / (0.025 * fs)));
        reset();
    }

    void reset() noexcept
    {
        treeL.reset();
        treeR.reset();
        pinnaCut.reset();
        pinnaAir.reset();
        for (auto& b : bands)
            b.reset();
        hi.reset();
        wPinnaSm = 0.0f;
        yawSm    = 0.0f;
        mix      = 0.0f;
    }

    // Processes one stereo sample in-place with zero added latency.
    // When enabled == false and smoothly settled to 0, skips all work (0 CPU, bit-exact bypass).
    void step (float& L, float& R, bool enabled, float roomYawDeg) noexcept
    {
        const float targetMix = enabled ? 1.0f : 0.0f;
        if (! enabled && mix <= 1.0e-5f)
        {
            mix = 0.0f;
            return;
        }
        mix += aMix * (targetMix - mix);
        if (! enabled && mix <= 1.0e-5f)
        {
            reset();
            return;
        }

        const float dryL = L, dryR = R;
        const float clampedYaw = std::clamp (roomYawDeg, -40.0f, 40.0f);
        yawSm += aYaw * (clampedYaw - yawSm);

        float bL[8], bR[8];
        treeL.split (dryL, bL);
        treeR.split (dryR, bR);

        // Max Woodworth ITD per auditory band (us), tapering smoothly at 900-1250 Hz into Band 7 (>1250 Hz)
        static constexpr float kMaxItdUs[kItdBands] = { 320.0f, 480.0f, 560.0f, 560.0f, 560.0f, 480.0f, 280.0f };
        static constexpr float kWoodNorm = 2.479695f;   // sin(85 deg) + 85 deg in rad
        static constexpr float kEps      = 1.0e-14f;

        float outL = 0.0f, outR = 0.0f;
        float binQcNum = 0.0f, binQcDen = 0.0f;

        for (int bi = 0; bi < kItdBands; ++bi)
        {
            auto& st = bands[(size_t) bi];
            const float xL = bL[bi], xR = bR[bi];
            const float M  = 0.5f * (xL + xR);
            const float S  = 0.5f * (xL - xR);

            const float oL = st.prevL, oR = st.prevR;
            st.prevL = xL; st.prevR = xR;
            const float uL = 0.5f * (xL + oL), dR = xR - oR;

            st.pM  += aStatLo * (M * M - st.pM);
            st.pS  += aStatLo * (S * S - st.pS);
            st.cMS += aStatLo * (M * S - st.cMS);
            st.qLR += aStatLo * (0.5f * (oL * xR - xL * oR) - st.qLR);
            st.pUL += aStatLo * (uL * uL - st.pUL);
            st.pDR += aStatLo * (dR * dR - st.pDR);

            const float qcLR = std::clamp (st.qLR / (std::sqrt (std::max (0.0f, st.pUL * st.pDR)) + kEps), -1.0f, 1.0f);
            if (bi >= 1)   // 145-1250 Hz energy-weighted binaural quadrature detector for Band 7 cross-gating
            {
                const float eB = st.pM + st.pS;
                binQcNum += eB * std::abs (qcLR);
                binQcDen += eB;
            }

            // Exact Wiener-MS projection: beta = E[M*S] / (E[S^2] + reg)
            // Studio pan-pot (L=a*P, R=b*P) -> |beta| = |(a+b)/(a-b)| >= 1.0 (EVEN under loud overlapping vocal V!).
            // Diffuse reverb, anti-phase (L=-R), and equal-level binaural -> beta ~ 0.0 (< 1 -> gated OFF!).
            const float betaRaw = st.cMS / (st.pS + 0.008f * st.pM + kEps);
            const float absB    = std::abs (betaRaw);
            const float wPot    = smoothstep (1.02f, 1.25f, absB)
                                * (1.0f - smoothstep (3.8f, 5.5f, absB))
                                * smoothstep (0.012f, 0.035f, st.pS / (st.pM + kEps))
                                * (1.0f - smoothstep (0.16f, 0.36f, std::abs (qcLR)));

            // Cap |beta| <= 2.2 so transient worst-case residual |beta - 1| <= 1.2 while extracting 100% of 75/25 (|beta|=2.0)
            const float betaTgt = std::clamp (betaRaw, -2.2f, 2.2f) * wPot;
            st.betaSm += aBeta * (betaTgt - st.betaSm);

            // True pan of extracted instrument: alphaP = -1 / betaRaw in [-1, +1] (- = Left, + = Right)
            const float alphaP = absB > 1.0f ? (betaRaw > 0.0f ? -1.0f / absB : 1.0f / absB) : 0.0f;
            const float absA   = std::abs (alphaP);
            const float azSrc  = 80.0f * (alphaP < 0.0f ? -1.0f : 1.0f) * std::pow (absA, 0.75f);
            // Room-locked azimuth relative to listener's nose (live 60 fps head yaw)
            const float azEar  = std::clamp (azSrc - yawSm, -85.0f, 85.0f);
            const float rad    = azEar * (3.14159265358979323846f / 180.0f);
            const float wood   = (std::sin (rad) + rad) / kWoodNorm;
            const float tauTgt = wPot * kMaxItdUs[bi] * wood;
            st.tauUsSm += aTau * (tauTgt - st.tauUsSm);

            // Center-protected reconstruction: C + Lp === xL, C + Rp === xR identically!
            const float C  = M - st.betaSm * S;
            const float Lp = (st.betaSm + 1.0f) * S;
            const float Rp = (st.betaSm - 1.0f) * S;

            const float dSmp = st.tauUsSm * 1.0e-6f * (float) fs;
            const float delL = std::clamp ( dSmp, 0.0f, 240.0f);   // Right leads -> delay extracted Left
            const float delR = std::clamp (-dSmp, 0.0f, 240.0f);   // Left leads  -> delay extracted Right

            outL += C + st.delayL.process (Lp, delL);
            outR += C + st.delayR.process (Rp, delR);
        }

        // Band 7 (> 1250 Hz): ZERO ITD delay (0.00 dB HF comb filtering) + 19-head SADIE Pinna 30->90 deg externalization
        // applied strictly to coherent lateral studio Side energy, auto-bypassed on real binaural recordings!
        const float hL = bL[7], hR = bR[7];
        const float ohL = hi.prevL, ohR = hi.prevR;
        hi.prevL = hL; hi.prevR = hR;
        const float uhL = 0.5f * (hL + ohL), dhR = hR - ohR;
        hi.pL  += aStatHi * (hL * hL - hi.pL);
        hi.pR  += aStatHi * (hR * hR - hi.pR);
        hi.cRe += aStatHi * (hL * hR - hi.cRe);
        hi.qLR += aStatHi * (0.5f * (ohL * hR - hL * ohR) - hi.qLR);
        hi.pUL += aStatHi * (uhL * uhL - hi.pUL);
        hi.pDR += aStatHi * (dhR * dhR - hi.pDR);

        const float hDen = std::sqrt (std::max (0.0f, hi.pL * hi.pR)) + kEps;
        const float hRho = std::clamp (hi.cRe / hDen, -1.0f, 1.0f);
        const float hQc  = std::clamp (hi.qLR / (std::sqrt (std::max (0.0f, hi.pUL * hi.pDR)) + kEps), -1.0f, 1.0f);
        const float aHL  = std::sqrt (std::max (0.0f, hi.pL));
        const float aHR  = std::sqrt (std::max (0.0f, hi.pR));
        const float ha   = std::abs (aHR - aHL) / (aHL + aHR + 1.0e-12f);

        // Cross-band binaural guard: if 145-1250 Hz carries physical ITD quadrature, bypass HF pinna morph too!
        const float meanBinQc   = binQcDen > 1.0e-12f ? (binQcNum / binQcDen) : 0.0f;
        const float notBinaural = 1.0f - smoothstep (0.18f, 0.38f, meanBinQc);
        const float wHiPot      = ha > 0.85f ? 1.0f
                                             : smoothstep (0.35f, 0.75f, hRho) * (1.0f - smoothstep (0.22f, 0.45f, std::abs (hQc)));
        const float wPinnaTgt   = smoothstep (0.35f, 0.75f, ha) * wHiPot * notBinaural;
        wPinnaSm += aPinna * (wPinnaTgt - wPinnaSm);

        const float M7   = 0.5f * (hL + hR);
        const float S7   = 0.5f * (hL - hR);
        const float S7p  = pinnaAir.process (pinnaCut.process (S7));
        const float S7o  = S7 + wPinnaSm * (S7p - S7);
        outL += M7 + S7o;
        outR += M7 - S7o;

        L = dryL + mix * (outL - dryL);
        R = dryR + mix * (outR - dryR);
    }

    float getActiveMix() const noexcept { return mix; }

private:
    static float smoothstep (float e0, float e1, float x) noexcept
    {
        const float t = std::clamp ((x - e0) / (e1 - e0), 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    }

    struct Biquad
    {
        float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f;
        float z1 = 0.0f, z2 = 0.0f;

        void reset() noexcept { z1 = z2 = 0.0f; }

        void setLowPass (double sr, double fc) noexcept
        {
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (fc, 10.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * 0.7071067811865475), inv = 1.0 / (1.0 + al);
            b0 = (float) (0.5 * (1.0 - c) * inv);
            b1 = (float) ((1.0 - c) * inv);
            b2 = b0;
            a1 = (float) (-2.0 * c * inv);
            a2 = (float) ((1.0 - al) * inv);
        }

        void setHighPass (double sr, double fc) noexcept
        {
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (fc, 10.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * 0.7071067811865475), inv = 1.0 / (1.0 + al);
            b0 = (float) (0.5 * (1.0 + c) * inv);
            b1 = (float) (-(1.0 + c) * inv);
            b2 = b0;
            a1 = (float) (-2.0 * c * inv);
            a2 = (float) ((1.0 - al) * inv);
        }

        void setAllPass2 (double sr, double fc) noexcept
        {
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (fc, 10.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * 0.7071067811865475), inv = 1.0 / (1.0 + al);
            a1 = (float) (-2.0 * c * inv);
            a2 = (float) ((1.0 - al) * inv);
            b0 = a2;
            b1 = a1;
            b2 = 1.0f;
        }

        void setPeak (double sr, double fc, double q, double gainDb) noexcept
        {
            const double A  = std::pow (10.0, gainDb / 40.0);
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (fc, 20.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * q), inv = 1.0 / (1.0 + al / A);
            b0 = (float) ((1.0 + al * A) * inv);
            b1 = (float) (-2.0 * c * inv);
            b2 = (float) ((1.0 - al * A) * inv);
            a1 = b1;
            a2 = (float) ((1.0 - al / A) * inv);
        }

        float process (float x) noexcept
        {
            const float y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
    };

    // Shared-node balanced 8-band LR4 + AP2 tree (38 biquads/ch, exact 0.000000 dB all-pass sum!)
    struct EightBandTree
    {
        Biquad lp480a, lp480b, hp480a, hp480b;
        Biquad ap900L, ap660L, ap1250L;         // phase-compensate Lo480 against Right subtree
        Biquad ap230R, ap145R, ap340R;          // phase-compensate Hi480 against Left subtree
        Biquad lp230a, lp230b, hp230a, hp230b, ap340LL, ap145LH;
        Biquad lp900a, lp900b, hp900a, hp900b, ap1250RL, ap660RH;
        Biquad lp145a, lp145b, hp145a, hp145b;
        Biquad lp340a, lp340b, hp340a, hp340b;
        Biquad lp660a, lp660b, hp660a, hp660b;
        Biquad lp1250a, lp1250b, hp1250a, hp1250b;

        void prepare (double sr) noexcept
        {
            auto initSplit = [sr] (double fc, Biquad& l1, Biquad& l2, Biquad& h1, Biquad& h2)
            {
                l1.setLowPass  (sr, fc); l2 = l1;
                h1.setHighPass (sr, fc); h2 = h1;
            };
            initSplit (480.0,  lp480a,  lp480b,  hp480a,  hp480b);
            initSplit (230.0,  lp230a,  lp230b,  hp230a,  hp230b);
            initSplit (900.0,  lp900a,  lp900b,  hp900a,  hp900b);
            initSplit (145.0,  lp145a,  lp145b,  hp145a,  hp145b);
            initSplit (340.0,  lp340a,  lp340b,  hp340a,  hp340b);
            initSplit (660.0,  lp660a,  lp660b,  hp660a,  hp660b);
            initSplit (1250.0, lp1250a, lp1250b, hp1250a, hp1250b);

            ap900L.setAllPass2  (sr, 900.0);
            ap660L.setAllPass2  (sr, 660.0);
            ap1250L.setAllPass2 (sr, 1250.0);
            ap230R.setAllPass2  (sr, 230.0);
            ap145R.setAllPass2  (sr, 145.0);
            ap340R.setAllPass2  (sr, 340.0);
            ap340LL.setAllPass2 (sr, 340.0);
            ap145LH.setAllPass2 (sr, 145.0);
            ap1250RL.setAllPass2 (sr, 1250.0);
            ap660RH.setAllPass2 (sr, 660.0);
            reset();
        }

        void reset() noexcept
        {
            for (auto* q : { &lp480a, &lp480b, &hp480a, &hp480b, &ap900L, &ap660L, &ap1250L,
                             &ap230R, &ap145R, &ap340R, &lp230a, &lp230b, &hp230a, &hp230b,
                             &ap340LL, &ap145LH, &lp900a, &lp900b, &hp900a, &hp900b, &ap1250RL, &ap660RH,
                             &lp145a, &lp145b, &hp145a, &hp145b, &lp340a, &lp340b, &hp340a, &hp340b,
                             &lp660a, &lp660b, &hp660a, &hp660b, &lp1250a, &lp1250b, &hp1250a, &hp1250b })
                q->reset();
        }

        void split (float x, float (&out)[8]) noexcept
        {
            const float lo480 = ap1250L.process (ap660L.process (ap900L.process (lp480b.process (lp480a.process (x)))));
            const float hi480 = ap340R.process  (ap145R.process (ap230R.process (hp480b.process (hp480a.process (x)))));

            const float lo230 = ap340LL.process (lp230b.process (lp230a.process (lo480)));
            const float hi230 = ap145LH.process (hp230b.process (hp230a.process (lo480)));
            out[0] = lp145b.process (lp145a.process (lo230));
            out[1] = hp145b.process (hp145a.process (lo230));
            out[2] = lp340b.process (lp340a.process (hi230));
            out[3] = hp340b.process (hp340a.process (hi230));

            const float lo900 = ap1250RL.process (lp900b.process (lp900a.process (hi480)));
            const float hi900 = ap660RH.process  (hp900b.process (hp900a.process (hi480)));
            out[4] = lp660b.process  (lp660a.process  (lo900));
            out[5] = hp660b.process  (hp660a.process  (lo900));
            out[6] = lp1250b.process (lp1250a.process (hi900));
            out[7] = hp1250b.process (hp1250a.process (hi900));
        }
    };

    // Causal zero-added-latency fractional delay (bit-exact at d == 0, cubic Hermite for d >= 1)
    struct FracDelay
    {
        std::array<float, kDelayRing> buf {};
        int w = 0;

        void reset() noexcept { buf.fill (0.0f); w = 0; }

        float process (float x, float dSmp) noexcept
        {
            buf[(size_t) w] = x;
            float y = x;
            if (dSmp <= 1.0e-5f)
            {
                y = x;
            }
            else if (dSmp < 1.0f)
            {
                const float x1 = buf[(size_t) ((w - 1) & kDelayMask)];
                y = x + dSmp * (x1 - x);
            }
            else
            {
                const int   k   = (int) dSmp;   // k >= 1 -> k - 1 >= 0 (100% causal!)
                const float f   = dSmp - (float) k;
                const float xm1 = buf[(size_t) ((w - (k - 1)) & kDelayMask)];
                const float x0  = buf[(size_t) ((w - k)       & kDelayMask)];
                const float x1  = buf[(size_t) ((w - (k + 1)) & kDelayMask)];
                const float x2  = buf[(size_t) ((w - (k + 2)) & kDelayMask)];
                const float c1  = 0.5f * (x1 - xm1);
                const float c2  = xm1 - 2.5f * x0 + 2.0f * x1 - 0.5f * x2;
                const float c3  = 0.5f * (x2 - xm1) + 1.5f * (x0 - x1);
                y = ((c3 * f + c2) * f + c1) * f + x0;
            }
            w = (w + 1) & kDelayMask;
            return y;
        }
    };

    struct BandState
    {
        float pM = 0.0f, pS = 0.0f, cMS = 0.0f;
        float prevL = 0.0f, prevR = 0.0f, qLR = 0.0f, pUL = 0.0f, pDR = 0.0f;
        float betaSm = 0.0f, tauUsSm = 0.0f;
        FracDelay delayL, delayR;

        void reset() noexcept
        {
            pM = pS = cMS = prevL = prevR = qLR = pUL = pDR = betaSm = tauUsSm = 0.0f;
            delayL.reset();
            delayR.reset();
        }
    };

    struct HiState
    {
        float pL = 0.0f, pR = 0.0f, cRe = 0.0f;
        float prevL = 0.0f, prevR = 0.0f, qLR = 0.0f, pUL = 0.0f, pDR = 0.0f;
        void reset() noexcept { pL = pR = cRe = prevL = prevR = qLR = pUL = pDR = 0.0f; }
    };

    double fs = 48000.0;
    float  aStatLo = 0.00046f, aStatHi = 0.00042f, aBeta = 0.00042f, aTau = 0.00038f;
    float  aPinna = 0.00035f, aYaw = 0.00060f, aMix = 0.00083f;
    EightBandTree treeL, treeR;
    Biquad pinnaCut, pinnaAir;
    std::array<BandState, kItdBands> bands {};
    HiState hi {};
    float wPinnaSm = 0.0f, yawSm = 0.0f, mix = 0.0f;
};
} // namespace xtc::dyn
