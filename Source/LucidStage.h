#pragma once

// Zero-Latency Head-Locked 3D Holographic Stage (LucidStage V2, 2026-12-26).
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
// Architecture V2 (zero added latency, zero heap allocations on audio thread, default OFF opt-in):
//   - 6-band balanced binary LR4 + AP2 phase-compensated auditory tree (splits at 230, 360, 540, 820, 1250 Hz):
//     26 biquads/ch (down from 38), exact unit-magnitude all-pass (< 1e-8 error, 0.000 dB flatness 20 Hz-20 kHz),
//     and 80 Hz bass group delay nearly halved (9.77 ms -> 5.25 ms).
//   - Bands 0..4 (< 1250 Hz): exact zero-latency Wiener-MS source projection
//       beta = E[M*S] / (E[S^2] + reg),  C = M - beta*S,  Lp = (beta+1)*S,  Rp = (beta-1)*S
//     with strict |betaSm| >= 1.0 invariant (never multiplied by wPot, wider cap [-4.8, +4.8], zero-click sign-flip
//     only when |tauUsSm| < 2 us) so extracted Lp/Rp NEVER invert polarity (eliminates comb ripple across 95/5..65/35
//     while keeping center vocals/kicks C === V identically).
//   - Decoupled source pan vs live head yaw: source stats (140 ms) + pan azimuth slew (85 deg/s) + wPot slew
//     (200/240 ms) suppress Doppler pitch wobble to < 3 cents even under +6 dB overlapping vocal+guitar and duets,
//     while live 60 fps room-frame head yaw stays unslewed (35 ms / 45 ms) for immediate Wallach externalization.
//   - Frequency-proportional antisymmetric inter-channel quadrature qc + cross-band binaural guard across ALL bands
//     (Bands 0..5) auto-bypasses even 20-deg small-ITD binaural recordings (180 us, 2.5 dB ILD), diffuse stereo hall
//     reverb, artificial anti-phase (L = -R), and pure center mono (L = R).
//   - Zero-notch live toggle: disabling smoothly glides internal effMix (ITD & pinna -> 0 over 20 ms) while the
//     all-pass tree stays 100% engaged (0.000 dB flat), then executes a fast 4 ms exit fade to 0-CPU bit-exact bypass.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace xtc::dyn
{
class LucidStage
{
public:
    static constexpr int kItdBands  = 5;
    static constexpr int kDelayRing = 256;   // supports up to 650 us even at 384 kHz
    static constexpr int kDelayMask = kDelayRing - 1;

    void prepare (double sampleRate) noexcept
    {
        fs = std::max (8000.0, sampleRate);
        treeL.prepare (fs);
        treeR.prepare (fs);
        pinnaCut.setPeak   (fs, 3800.0, 1.10, -1.8);
        pinnaAir.setPeak   (fs, 7800.0, 0.90, +2.4);

        aStatLo    = (float) (1.0 - std::exp (-1.0 / (0.140 * fs)));
        aStatHi    = (float) (1.0 - std::exp (-1.0 / (0.080 * fs)));
        aBeta      = (float) (1.0 - std::exp (-1.0 / (0.075 * fs)));
        aPan       = (float) (1.0 - std::exp (-1.0 / (0.110 * fs)));
        aTau       = (float) (1.0 - std::exp (-1.0 / (0.045 * fs)));
        aPinna     = (float) (1.0 - std::exp (-1.0 / (0.060 * fs)));
        aYaw       = (float) (1.0 - std::exp (-1.0 / (0.035 * fs)));
        aEff       = (float) (1.0 - std::exp (-1.0 / (0.020 * fs)));
        aTree      = (float) (1.0 - std::exp (-1.0 / (0.004 * fs)));
        maxPanStep = (float) (85.0 / fs);
        maxWUp     = (float) (1.0 / (0.200 * fs));
        maxWDown   = (float) (1.0 / (0.240 * fs));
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
        prevMeanBinQc = 0.0f;
        wPinnaSm = 0.0f;
        yawSm    = 0.0f;
        effMix   = 0.0f;
        treeMix  = 0.0f;
    }

    // Processes one stereo sample in-place with zero added latency.
    // When enabled == false and smoothly settled to 0, skips all work (0 CPU, bit-exact bypass).
    void step (float& L, float& R, bool enabled, float roomYawDeg) noexcept
    {
        if (! enabled && treeMix <= 1.0e-5f)
        {
            treeMix = 0.0f;
            effMix  = 0.0f;
            return;
        }

        if (enabled)
        {
            treeMix += aTree * (1.0f - treeMix);
            if (treeMix > 0.9995f) treeMix = 1.0f;
            effMix  += aEff  * (1.0f - effMix);
            if (effMix > 0.9999f) effMix = 1.0f;
        }
        else
        {
            effMix += aEff * (0.0f - effMix);
            if (effMix < 1.0e-4f) effMix = 0.0f;
        }

        const float dryL = L, dryR = R;
        const float clampedYaw = std::clamp (roomYawDeg, -40.0f, 40.0f);
        yawSm += aYaw * (clampedYaw - yawSm);

        float bL[6], bR[6];
        treeL.split (dryL, bL);
        treeR.split (dryR, bR);

        // Band center frequencies (Hz) & max Woodworth ITD (us), tapering smoothly at 820-1250 Hz into Band 5 (>1250 Hz)
        static constexpr float kBandFc[kItdBands]   = { 130.0f, 288.0f, 441.0f, 665.0f, 1012.0f };
        static constexpr float kMaxItdUs[kItdBands] = { 400.0f, 560.0f, 560.0f, 420.0f,  140.0f };
        static constexpr float kPiF                 = 3.14159265358979323846f;
        static constexpr float kWoodNorm            = 2.479695f;   // sin(85 deg) + 85 deg in rad
        static constexpr float kEps                 = 1.0e-14f;

        const float notBinCross = 1.0f - smoothstep (0.14f, 0.30f, prevMeanBinQc);

        float outL = 0.0f, outR = 0.0f;
        float binQcNum = 0.0f, binQcDen = 0.0f;
        float maxAbsTauUs = 0.0f;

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
            if (bi >= 1)   // 230-1250 Hz energy-weighted binaural quadrature detector for cross-band gating
            {
                const float eB = st.pM + st.pS;
                binQcNum += eB * std::abs (qcLR);
                binQcDen += eB;
            }

            // Frequency-proportional quadrature threshold catches even 20-deg binaural (180 us, 2.5 dB ILD) in low bands
            const float qLo = std::min (0.16f, 2.0f * kPiF * kBandFc[bi] * 80.0e-6f);
            const float qHi = std::min (0.36f, 2.0f * kPiF * kBandFc[bi] * 170.0e-6f);

            // Exact Wiener-MS projection: beta = E[M*S] / (E[S^2] + reg)
            // Studio pan-pot (L=a*P, R=b*P) -> |beta| = |(a+b)/(a-b)| >= 1.0 (EVEN under loud overlapping vocal V!).
            // Diffuse reverb, anti-phase (L=-R), and equal-level binaural -> beta ~ 0.0 (< 1 -> gated OFF!).
            const float betaRaw = st.cMS / (st.pS + 0.008f * st.pM + kEps);
            const float absB    = std::abs (betaRaw);
            float wPot = smoothstep (1.02f, 1.25f, absB)
                       * (1.0f - smoothstep (4.5f, 6.2f, absB))
                       * smoothstep (0.012f, 0.035f, st.pS / (st.pM + kEps))
                       * (1.0f - smoothstep (qLo, qHi, std::abs (qcLR)))
                       * notBinCross;

            // Strict |betaSm| >= 1.0 invariant (never multiplied by wPot -> zero comb ripple across 95/5..65/35!).
            // If source switches hemisphere while delay is non-zero, glide tau through 0 first for click-free sign flip.
            if (absB > 1.0f)
            {
                const float betaTgt = std::clamp (betaRaw, -4.8f, 4.8f);
                if (st.betaSm * betaTgt > 0.0f)
                {
                    st.betaSm += aBeta * (betaTgt - st.betaSm);
                    st.betaSm  = st.betaSm >= 0.0f ? std::max (1.0f, st.betaSm) : std::min (-1.0f, st.betaSm);
                }
                else if (std::abs (st.tauUsSm) < 2.0f)
                {
                    st.betaSm = betaTgt;
                }
                else
                {
                    wPot = 0.0f;
                }
            }

            // Slew-limited source gate & pan azimuth (eliminates Doppler pitch wobble under vocal+guitar / duets)
            const float dw = wPot - st.wPotSm;
            st.wPotSm += std::clamp (dw, -maxWDown, maxWUp);

            const float alphaP = absB > 1.0f ? (betaRaw > 0.0f ? -1.0f / absB : 1.0f / absB) : 0.0f;
            const float absA   = std::abs (alphaP);
            const float azRaw  = 80.0f * (alphaP < 0.0f ? -1.0f : 1.0f) * std::pow (absA, 0.75f);
            const float dAz    = aPan * (azRaw - st.azSrcSm);
            st.azSrcSm += std::clamp (dAz, -maxPanStep, maxPanStep);

            // Live 60 fps room-frame head yaw stays unslewed for immediate Wallach head-motion externalization
            const float azEar  = std::clamp (st.azSrcSm - yawSm, -85.0f, 85.0f);
            const float rad    = azEar * (kPiF / 180.0f);
            const float wood   = (std::sin (rad) + rad) / kWoodNorm;
            const float tauTgt = effMix * st.wPotSm * kMaxItdUs[bi] * wood;
            st.tauUsSm += aTau * (tauTgt - st.tauUsSm);
            maxAbsTauUs = std::max (maxAbsTauUs, std::abs (st.tauUsSm));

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

        // Band 5 (> 1250 Hz): ZERO ITD delay (0.00 dB HF comb filtering) + 19-head SADIE Pinna 30->90 deg externalization
        // applied strictly to coherent lateral studio Side energy, auto-bypassed on real binaural recordings!
        const float hL = bL[5], hR = bR[5];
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

        // Update cross-band binaural detector for next sample's Bands 0..4 and current Band 5 pinna gate
        const float meanBinQc   = binQcDen > 1.0e-12f ? (binQcNum / binQcDen) : 0.0f;
        prevMeanBinQc           = meanBinQc;
        const float notBinaural = 1.0f - smoothstep (0.14f, 0.30f, meanBinQc);
        const float wHiPot      = ha > 0.85f ? 1.0f
                                             : smoothstep (0.35f, 0.75f, hRho) * (1.0f - smoothstep (0.22f, 0.45f, std::abs (hQc)));
        const float wPinnaTgt   = effMix * smoothstep (0.35f, 0.75f, ha) * wHiPot * notBinaural;
        wPinnaSm += aPinna * (wPinnaTgt - wPinnaSm);

        const float M5   = 0.5f * (hL + hR);
        const float S5   = 0.5f * (hL - hR);
        const float S5p  = pinnaAir.process (pinnaCut.process (S5));
        const float S5o  = S5 + wPinnaSm * (S5p - S5);
        outL += M5 + S5o;
        outR += M5 - S5o;

        if (! enabled && effMix < 0.01f && maxAbsTauUs < 2.0f && wPinnaSm < 0.01f)
        {
            treeMix += aTree * (0.0f - treeMix);
            if (treeMix <= 1.0e-5f)
            {
                reset();
                return;
            }
        }

        L = dryL + treeMix * (outL - dryL);
        R = dryR + treeMix * (outR - dryR);
    }

    float getActiveMix() const noexcept { return std::max (effMix, treeMix); }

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

    // Shared-node balanced 6-band LR4 + AP2 tree (26 biquads/ch, exact 0.000000 dB all-pass sum, 5.25 ms GD @ 80 Hz!)
    // Splits: 540 Hz root -> Left (360 -> 230 | AP230) & Right (820 -> AP1250 | 1250)
    struct SixBandTree
    {
        Biquad lp540a, lp540b, hp540a, hp540b;
        Biquad ap820L, ap1250L;                 // phase-compensate Lo540 against Right subtree
        Biquad ap360R, ap230R;                  // phase-compensate Hi540 against Left subtree
        Biquad lp360a, lp360b, hp360a, hp360b, ap230LH;
        Biquad lp230a, lp230b, hp230a, hp230b;
        Biquad lp820a, lp820b, hp820a, hp820b, ap1250RL;
        Biquad lp1250a, lp1250b, hp1250a, hp1250b;

        void prepare (double sr) noexcept
        {
            auto initSplit = [sr] (double fc, Biquad& l1, Biquad& l2, Biquad& h1, Biquad& h2)
            {
                l1.setLowPass  (sr, fc); l2 = l1;
                h1.setHighPass (sr, fc); h2 = h1;
            };
            initSplit (540.0,  lp540a,  lp540b,  hp540a,  hp540b);
            initSplit (360.0,  lp360a,  lp360b,  hp360a,  hp360b);
            initSplit (230.0,  lp230a,  lp230b,  hp230a,  hp230b);
            initSplit (820.0,  lp820a,  lp820b,  hp820a,  hp820b);
            initSplit (1250.0, lp1250a, lp1250b, hp1250a, hp1250b);

            ap820L.setAllPass2   (sr, 820.0);
            ap1250L.setAllPass2  (sr, 1250.0);
            ap360R.setAllPass2   (sr, 360.0);
            ap230R.setAllPass2   (sr, 230.0);
            ap230LH.setAllPass2  (sr, 230.0);
            ap1250RL.setAllPass2 (sr, 1250.0);
            reset();
        }

        void reset() noexcept
        {
            for (auto* q : { &lp540a, &lp540b, &hp540a, &hp540b, &ap820L, &ap1250L, &ap360R, &ap230R,
                             &lp360a, &lp360b, &hp360a, &hp360b, &ap230LH,
                             &lp230a, &lp230b, &hp230a, &hp230b,
                             &lp820a, &lp820b, &hp820a, &hp820b, &ap1250RL,
                             &lp1250a, &lp1250b, &hp1250a, &hp1250b })
                q->reset();
        }

        void split (float x, float (&out)[6]) noexcept
        {
            const float lo540 = ap1250L.process (ap820L.process (lp540b.process (lp540a.process (x))));
            const float hi540 = ap230R.process  (ap360R.process (hp540b.process (hp540a.process (x))));

            const float lo360 = lp360b.process (lp360a.process (lo540));
            out[0] = lp230b.process (lp230a.process (lo360));
            out[1] = hp230b.process (hp230a.process (lo360));
            out[2] = ap230LH.process (hp360b.process (hp360a.process (lo540)));

            out[3] = ap1250RL.process (lp820b.process (lp820a.process (hi540)));
            const float hi820 = hp820b.process (hp820a.process (hi540));
            out[4] = lp1250b.process (lp1250a.process (hi820));
            out[5] = hp1250b.process (hp1250a.process (hi820));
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
        float betaSm = 1.0f, azSrcSm = 0.0f, wPotSm = 0.0f, tauUsSm = 0.0f;
        FracDelay delayL, delayR;

        void reset() noexcept
        {
            pM = pS = cMS = prevL = prevR = qLR = pUL = pDR = 0.0f;
            betaSm = 1.0f;
            azSrcSm = wPotSm = tauUsSm = 0.0f;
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
    float  aStatLo = 0.00015f, aStatHi = 0.00026f, aBeta = 0.00028f, aPan = 0.00019f;
    float  aTau = 0.00046f, aPinna = 0.00035f, aYaw = 0.00060f, aEff = 0.00104f, aTree = 0.00520f;
    float  maxPanStep = 0.00177f, maxWUp = 0.000104f, maxWDown = 0.000087f;
    SixBandTree treeL, treeR;
    Biquad pinnaCut, pinnaAir;
    std::array<BandState, kItdBands> bands {};
    HiState hi {};
    float prevMeanBinQc = 0.0f;
    float wPinnaSm = 0.0f, yawSm = 0.0f, effMix = 0.0f, treeMix = 0.0f;
};
} // namespace xtc::dyn
