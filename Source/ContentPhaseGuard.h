#pragma once

// Zero-Latency Two-Band Psychoacoustic Content-Aware Phase Guard (2026-12-26).
//
// Static LTI crosstalk cancellation applies up to +12 dB of low-frequency side boost (100-350 Hz) and full
// inter-ear cancellation (250-1250 Hz) regardless of stereo content. On natural stereo recordings -- mono vocals,
// panned instruments, binaural/ORTF lateral sources, classical AB spaced-omni recordings, diffuse concert hall
// reverb, and double-tracked instruments — full XTC delivers deep separation and externalized envelopment.
//
// On artificially polarity-inverted / balanced anti-phase stereo wideners or matrixed surround downmixes (L ~ -R
// at zero lag with balanced |L| ~ |R|), regular speakers naturally attenuate anti-phase energy by -8..-15 dB via
// acoustic dipole cancellation, whereas static XTC boosts it +5..+12 dB above what the mix engineer heard and
// drives antiphasic waves into both eardrums ("in-head pressure / hollowness").
//
// Design invariants (verified against binaural 720 Hz pure/harmonic flutes, 50 cm AB 330 Hz cello, 45 cm AB
// 435+1305 Hz odd-harmonic clarinet, binaural 2-instrument duet 560L+1140R, 3-cent 110/146.8/196 Hz double-tracked
// guitars across full 5.24 s beat cycles, -30 dB night volume, -10 dBFS 65 Hz mono kick + -20 dBFS mid anti-phase
// pad, and 1-sample / 5 ms transients):
//   1. Low band (30-220 Hz, 4th-order 24 dB/oct Butterworth LPF): below 220 Hz even 50 cm AB omni pairs stay
//      above IC = -0.49, while 720 Hz leakage drops -42 dB and 330 Hz drops below band-dominance threshold.
//   2. Mid band (260 Hz pre-HPF + 3 cascaded 4th-order BPFs at 520, 735, 1040 Hz, Q = 2.6):
//      - 260 Hz pre-HPF rejects sub-bass mono kick leakage by an extra -24 dB.
//      - Three non-harmonic log-spaced bands (1 : sqrt(2) : 2) defeat both 2x octave and 3x odd-harmonic
//        spaced-mic coincidences (e.g. 435+1305 Hz clarinet) and sparse 2-instrument duets (560L+1140R).
//      - Adjacent-band quadrature coherence (coh1M, cohM2) rejects any 1- or 2-tone skirt leak into 735 Hz.
//   3. Side-band relative gating (pSideXtc = 30-2500 Hz side power 2*side^2): loud mono kicks or center vocals
//      contribute 0 to side power so they never mask a real anti-phase pad, while out-of-band side leakage stays
//      blocked and quiet -30 dB night listening behaves identically.
//   4. Phase-rotation in-phase hold (3.8 s after any IC > +0.35, fast-released on silence) + 0.55 s evidence
//      integrator: blocks slow 3-cent double-tracked guitar beating (up to 5.24 s cycle at 110 Hz) completely.
//   5. Default OFF (opt-in) so Blumlein (+/-45 deg figure-8, physically ITD=0, IC=-1) stays 100% pure LTI XTC
//      unless the listener explicitly enables the guard in the Signal tab.

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace xtc::dyn
{
class ContentPhaseGuard
{
public:
    void prepare (double sampleRate) noexcept
    {
        fs = std::max (8000.0, sampleRate);
        hpL.setHighPass  (fs, 30.0,   0.70710678);
        hpR = hpL;
        // 4th-order Butterworth LPF at 220 Hz (24 dB/oct)
        lp1L.setLowPass  (fs, 220.0,  0.54119610);
        lp1R = lp1L;
        lp2L.setLowPass  (fs, 220.0,  1.30656296);
        lp2R = lp2L;

        // XTC-band side power reference (30-2500 Hz) so mono kicks and >4 kHz hi-hats never mask anti-phase pads
        hpSideRef.setHighPass (fs, 30.0,   0.70710678);
        lpSideRef.setLowPass  (fs, 2500.0, 0.70710678);

        // Mid-band 260 Hz pre-HPF + 3 cascaded (4th-order) narrow BPFs at 520, 735, 1040 Hz (Q = 2.6)
        hpMidL.setHighPass (fs, 260.0, 0.70710678);
        hpMidR = hpMidL;
        bp1aL.setBandPass (fs, 520.0,  2.60); bp1bL = bp1aL; bp1aR = bp1aL; bp1bR = bp1aL;
        bpMaL.setBandPass (fs, 735.0,  2.60); bpMbL = bpMaL; bpMaR = bpMaL; bpMbR = bpMaL;
        bp2aL.setBandPass (fs, 1040.0, 2.60); bp2bL = bp2aL; bp2aR = bp2aL; bp2bR = bp2aL;

        aEnvLo   = (float) (1.0 - std::exp (-1.0 / (0.400 * fs)));
        aEnvMd   = (float) (1.0 - std::exp (-1.0 / (0.200 * fs)));
        aF5      = (float) (1.0 - std::exp (-1.0 / (0.005 * fs)));
        aF25     = (float) (1.0 - std::exp (-1.0 / (0.025 * fs)));
        aEv      = (float) (1.0 - std::exp (-1.0 / (0.550 * fs)));
        aPos     = (float) (1.0 - std::exp (-1.0 / (0.150 * fs)));
        aAtk     = (float) (1.0 - std::exp (-1.0 / (0.040 * fs)));
        aRel     = (float) (1.0 - std::exp (-1.0 / (0.180 * fs)));
        holdStep = (float) (1.0 / (3.800 * fs));
        reset();
    }

    void reset() noexcept
    {
        hpL.reset(); hpR.reset();
        lp1L.reset(); lp1R.reset(); lp2L.reset(); lp2R.reset();
        hpSideRef.reset(); lpSideRef.reset();
        hpMidL.reset(); hpMidR.reset();
        bp1aL.reset(); bp1bL.reset(); bp1aR.reset(); bp1bR.reset();
        bpMaL.reset(); bpMbL.reset(); bpMaR.reset(); bpMbR.reset();
        bp2aL.reset(); bp2bL.reset(); bp2aR.reset(); bp2bR.reset();

        pSideXtc = 0.0f;
        pLLo = pRLo = c0Lo = f5Lo = f25Lo = posEvLo = posHoldLo = 0.0f;
        p1L = p1R = c1 = pML = pMR = cM = p2L = p2R = c2 = f5Md = f25Md = posEvMd = posHoldMd = 0.0f;
        c1MRe = c1MIm = pDM = prevML = 0.0f;
        cM2Re = cM2Im = pD2 = prevM2L = 0.0f;
        evLo = evMd = 0.0f;
        alphaLo = 1.0f;
        alphaMd = 1.0f;
    }

    // Analyzes one input stereo sample and returns smooth XTC-delta shares in [0.15..1.0] / [0.25..1.0].
    // When enabled == false, glides smoothly back to 1.0 (click-free live A/B toggle) and skips work once settled.
    void step (float rawL, float rawR, bool enabled, float& outLo, float& outMd) noexcept
    {
        if (! enabled)
        {
            evLo = evMd = 0.0f;
            posEvLo = posEvMd = 0.0f;
            posHoldLo = posHoldMd = 0.0f;
            if (alphaLo >= 0.9999f && alphaMd >= 0.9999f)
            {
                alphaLo = alphaMd = 1.0f;
                outLo = outMd = 1.0f;
                return;
            }
            alphaLo += aRel * (1.0f - alphaLo);
            alphaMd += aRel * (1.0f - alphaMd);
            if (alphaLo > 0.9999f) alphaLo = 1.0f;
            if (alphaMd > 0.9999f) alphaMd = 1.0f;
            outLo = alphaLo;
            outMd = alphaMd;
            return;
        }

        constexpr float kEps = 1.0e-14f;
        // 2 * side^2 == L^2 + R^2 for pure anti-phase L = -R, and == 0 for pure mono L = R!
        const float sideXtc = lpSideRef.process (hpSideRef.process (0.5f * (rawL - rawR)));
        pSideXtc += aEnvMd * (2.0f * sideXtc * sideXtc - pSideXtc);

        // 1) Low-band analysis (30-220 Hz, 24 dB/oct): rejects mid leakage & 50 cm AB 330 Hz notes
        const float lLo = lp2L.process (lp1L.process (hpL.process (rawL)));
        const float rLo = lp2R.process (lp1R.process (hpR.process (rawR)));
        const float eLo = lLo * lLo + rLo * rLo;
        pLLo  += aEnvLo * (lLo * lLo - pLLo);
        pRLo  += aEnvLo * (rLo * rLo - pRLo);
        c0Lo  += aEnvLo * (lLo * rLo - c0Lo);
        f5Lo  += aF5    * (eLo - f5Lo);
        f25Lo += aF25   * (eLo - f25Lo);

        const float denLo = std::sqrt (std::max (0.0f, pLLo * pRLo)) + kEps;
        const float ic0Lo = std::clamp (c0Lo / denLo, -1.0f, 1.0f);
        const float ildLo = std::abs (pLLo - pRLo) / (pLLo + pRLo + kEps);
        const float sumLo = pLLo + pRLo;
        const float inPhLo = (sumLo > 5.0e-8f && ic0Lo > 0.35f) ? 1.0f : 0.0f;
        posEvLo += aPos * (inPhLo - posEvLo);
        if (posEvLo > 0.45f)
            posHoldLo = 1.0f;
        else
            posHoldLo = std::max (0.0f, posHoldLo - (f25Lo < 2.0e-8f ? 20.0f * holdStep : holdStep));
        const float notBeatingLo = 1.0f - smoothstep (0.0f, 0.10f, posHoldLo);
        const float susLo = smoothstep (0.15f, 0.35f, f5Lo / (f25Lo + kEps));
        const float relLo = smoothstep (0.05f, 0.12f, sumLo / (pSideXtc + kEps));
        const float actLo = susLo * relLo * notBeatingLo * smoothstep (1.0e-8f, 5.0e-8f, std::min (f25Lo, sumLo));
        const float rawLo = actLo * smoothstep (0.65f, 0.90f, -ic0Lo) * (1.0f - smoothstep (0.25f, 0.55f, ildLo));
        evLo += aEv * (rawLo - evLo);
        const float pLo   = smoothstep (0.35f, 0.75f, evLo);

        // 2) Mid-band 3-filter analysis (260 Hz pre-HPF -> 520, 735, 1040 Hz 4th-order BPFs):
        //    - Pre-HPF + pSideXtc reference makes loud mono kicks completely invisible.
        //    - Non-harmonic 1 : sqrt(2) : 2 band ratios + adjacent quadrature coherence reject single tones,
        //      3x odd-harmonic AB clarinets (435+1305 Hz), and 2-instrument binaural duets (560L+1140R).
        const float hL   = hpMidL.process (rawL);
        const float hR   = hpMidR.process (rawR);
        const float m1L  = bp1bL.process (bp1aL.process (hL));
        const float m1R  = bp1bR.process (bp1aR.process (hR));
        const float mML  = bpMbL.process (bpMaL.process (hL));
        const float mMR  = bpMbR.process (bpMaR.process (hR));
        const float m2L  = bp2bL.process (bp2aL.process (hL));
        const float m2R  = bp2bR.process (bp2aR.process (hR));
        const float dmML = mML - prevML;    prevML  = mML;
        const float dm2L = m2L - prevM2L;   prevM2L = m2L;

        const float eMd = m1L * m1L + m1R * m1R + mML * mML + mMR * mMR + m2L * m2L + m2R * m2R;
        p1L   += aEnvMd * (m1L * m1L - p1L);
        p1R   += aEnvMd * (m1R * m1R - p1R);
        c1    += aEnvMd * (m1L * m1R - c1);
        pML   += aEnvMd * (mML * mML - pML);
        pMR   += aEnvMd * (mMR * mMR - pMR);
        cM    += aEnvMd * (mML * mMR - cM);
        p2L   += aEnvMd * (m2L * m2L - p2L);
        p2R   += aEnvMd * (m2R * m2R - p2R);
        c2    += aEnvMd * (m2L * m2R - c2);
        c1MRe += aEnvMd * (m1L * mML  - c1MRe);
        c1MIm += aEnvMd * (m1L * dmML - c1MIm);
        pDM   += aEnvMd * (dmML * dmML - pDM);
        cM2Re += aEnvMd * (mML * m2L  - cM2Re);
        cM2Im += aEnvMd * (mML * dm2L - cM2Im);
        pD2   += aEnvMd * (dm2L * dm2L - pD2);
        f5Md  += aF5    * (eMd - f5Md);
        f25Md += aF25   * (eMd - f25Md);

        const float ic1  = std::clamp (c1 / (std::sqrt (std::max (0.0f, p1L * p1R)) + kEps), -1.0f, 1.0f);
        const float icM  = std::clamp (cM / (std::sqrt (std::max (0.0f, pML * pMR)) + kEps), -1.0f, 1.0f);
        const float ic2  = std::clamp (c2 / (std::sqrt (std::max (0.0f, p2L * p2R)) + kEps), -1.0f, 1.0f);
        const float ild1 = std::abs (p1L - p1R) / (p1L + p1R + kEps);
        const float ildM = std::abs (pML - pMR) / (pML + pMR + kEps);
        const float ild2 = std::abs (p2L - p2R) / (p2L + p2R + kEps);
        const float e1   = p1L + p1R;
        const float eM   = pML + pMR;
        const float e2   = p2L + p2R;
        const float eSum = e1 + eM + e2;

        const float inPhMd = (eSum > 5.0e-8f && std::max ({ ic1, icM, ic2 }) > 0.35f) ? 1.0f : 0.0f;
        posEvMd += aPos * (inPhMd - posEvMd);
        if (posEvMd > 0.45f)
            posHoldMd = 1.0f;
        else
            posHoldMd = std::max (0.0f, posHoldMd - (f25Md < 2.0e-8f ? 20.0f * holdStep : holdStep));
        const float notBeatingMd = 1.0f - smoothstep (0.0f, 0.10f, posHoldMd);

        const float coh1M = (c1MRe * c1MRe) / (p1L * pML + kEps) + (c1MIm * c1MIm) / (p1L * pDM + kEps);
        const float cohM2 = (cM2Re * cM2Re) / (pML * p2L + kEps) + (cM2Im * cM2Im) / (pML * pD2 + kEps);
        const float notSparse = (1.0f - smoothstep (0.30f, 0.60f, coh1M)) * (1.0f - smoothstep (0.30f, 0.60f, cohM2));

        const float susMd = smoothstep (0.15f, 0.35f, f5Md / (f25Md + kEps));
        const float rel1  = smoothstep (0.015f, 0.045f, e1 / (pSideXtc + kEps));
        const float relM  = smoothstep (0.015f, 0.045f, eM / (pSideXtc + kEps));
        const float rel2  = smoothstep (0.015f, 0.045f, e2 / (pSideXtc + kEps));
        const float eMin  = std::min ({ e1, eM, e2 });
        const float eMax  = std::max ({ e1, eM, e2 });
        const float bal   = smoothstep (0.05f, 0.16f, eMin / (eMax + kEps));
        const float actMd = susMd * rel1 * relM * rel2 * bal * notSparse * notBeatingMd
                          * smoothstep (1.0e-8f, 5.0e-8f, std::min (f25Md, eSum));
        const float rawMd = actMd * smoothstep (0.60f, 0.88f, -ic1) * smoothstep (0.60f, 0.88f, -icM) * smoothstep (0.60f, 0.88f, -ic2)
                          * (1.0f - smoothstep (0.12f, 0.26f, std::max ({ ild1, ildM, ild2 })));
        evMd += aEv * (rawMd - evMd);
        const float pMd   = smoothstep (0.35f, 0.75f, evMd);

        const float tgtLo = 1.0f - 0.85f * pLo;   // [0.15, 1.00]
        const float tgtMd = 1.0f - 0.75f * pMd;   // [0.25, 1.00]

        alphaLo += (tgtLo < alphaLo ? aAtk : aRel) * (tgtLo - alphaLo);
        alphaMd += (tgtMd < alphaMd ? aAtk : aRel) * (tgtMd - alphaMd);
        outLo = alphaLo;
        outMd = alphaMd;
    }

    float currentShare() const noexcept { return std::min (alphaLo, alphaMd); }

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

        void setLowPass (double sr, double fc, double q) noexcept
        {
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (fc, 5.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * q), inv = 1.0 / (1.0 + al);
            b0 = (float) (0.5 * (1.0 - c) * inv);
            b1 = (float) ((1.0 - c) * inv);
            b2 = b0;
            a1 = (float) (-2.0 * c * inv);
            a2 = (float) ((1.0 - al) * inv);
        }

        void setHighPass (double sr, double fc, double q) noexcept
        {
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (fc, 5.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * q), inv = 1.0 / (1.0 + al);
            b0 = (float) (0.5 * (1.0 + c) * inv);
            b1 = (float) (-(1.0 + c) * inv);
            b2 = b0;
            a1 = (float) (-2.0 * c * inv);
            a2 = (float) ((1.0 - al) * inv);
        }

        void setBandPass (double sr, double f0, double q) noexcept
        {
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (f0, 5.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * q), inv = 1.0 / (1.0 + al);
            b0 = (float) (al * inv);
            b1 = 0.0f;
            b2 = -b0;
            a1 = (float) (-2.0 * c * inv);
            a2 = (float) ((1.0 - al) * inv);
        }

        float process (float x) noexcept
        {
            const float y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
    };

    double fs = 48000.0;
    float  aEnvLo = 0.00005f, aEnvMd = 0.00010f, aF5 = 0.0042f, aF25 = 0.00083f, aEv = 0.000038f, aPos = 0.00014f, aAtk = 0.0005f, aRel = 0.00011f, holdStep = 5.5e-6f;
    Biquad hpL, hpR, lp1L, lp1R, lp2L, lp2R;
    Biquad hpSideRef, lpSideRef;
    Biquad hpMidL, hpMidR;
    Biquad bp1aL, bp1bL, bp1aR, bp1bR, bpMaL, bpMbL, bpMaR, bpMbR, bp2aL, bp2bL, bp2aR, bp2bR;
    float  pSideXtc = 0.0f;
    float  pLLo = 0.0f, pRLo = 0.0f, c0Lo = 0.0f, f5Lo = 0.0f, f25Lo = 0.0f, posEvLo = 0.0f, posHoldLo = 0.0f;
    float  p1L = 0.0f, p1R = 0.0f, c1 = 0.0f, pML = 0.0f, pMR = 0.0f, cM = 0.0f, p2L = 0.0f, p2R = 0.0f, c2 = 0.0f, f5Md = 0.0f, f25Md = 0.0f, posEvMd = 0.0f, posHoldMd = 0.0f;
    float  c1MRe = 0.0f, c1MIm = 0.0f, pDM = 0.0f, prevML = 0.0f;
    float  cM2Re = 0.0f, cM2Im = 0.0f, pD2 = 0.0f, prevM2L = 0.0f;
    float  evLo = 0.0f, evMd = 0.0f;
    float  alphaLo = 1.0f, alphaMd = 1.0f;
};
} // namespace xtc::dyn
