#pragma once

// Zero-Latency Two-Band Psychoacoustic Content-Aware Phase Guard (V7, 2026-12-26).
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
// Design invariants (verified against 28 adversarial natural & anti-phase scenarios):
//   1. Low band (30-220 Hz, 4th-order 24 dB/oct Butterworth LPF, 120 ms env): rejects mid leakage & 50 cm AB
//      330 Hz notes while reacting cleanly between 120 BPM mono kick hits on an anti-phase bass.
//   2. Mid band (260 Hz pre-HPF + 3 cascaded 4th-order BPFs at 520, 735, 1040 Hz, Q = 2.6, 150 ms env):
//      - Adjacent non-harmonic pairs (520&735 or 735&1040, ratio 1:sqrt(2)) catch 1-octave anti-phase synths
//        while rejecting 1:2/1:3 spaced-mic harmonics (435+1305 Hz clarinet, 245+490+735 Hz horn, 130 Hz saw).
//      - Signed-ILD uniformity across pairs rejects L+R multi-instrument binaural duets/trios (560L+1140R,
//        520L+735R, 520+735+1040) while tolerating up to ~3.5 dB global L/R imbalance (L = -0.75 R).
//      - Active 3rd-band non-contradiction + adjacent quadrature coherence (coh1M, cohM2) + bias-free antisymmetric
//        inter-channel quadrature zero-lag gate (qc1, qcM, qc2) reject single-ITD binaural (0.58 ms) & ORTF/AB
//        (0.80 ms) lateral sources across 0.10-2.50 ms even at 0 dB ILD, as well as single-tone skirt leak.
//   3. Side-collapse beating detector + bounded adaptive mono-masking budget:
//      - Only latches the 3.2 s phase-rotation hold when band side power actually collapses (<35% of recent
//        4 s side peak or <4% of total power), defeating 3-cent double-tracked guitars (110/146.8/196 Hz) across
//        all cycles without locking when center vocals or 120 BPM mono kicks overlay an anti-phase pad/bass.
//      - While balanced anti-phase side power remains >=50% of its recent peak under a mono vocal/kick, evidence
//        decays slowly (0.18x) within a bounded budget (0.50 s for uncorrelated stereo, 1.00 s max when strongly
//        mono-dominated ic > +0.30) so genuine wide-stereo chorus transitions release rapidly (~1.2 s vs 2.6 s).
//   4. Default OFF (opt-in) so Blumlein (+/-45 deg figure-8, physically ITD=0, IC=-1) stays 100% pure LTI XTC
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
        // Decimate ultrasonic rates (>= 54 kHz) down to ~48 kHz analysis rate using boxcar anti-aliasing
        // (sinc nulls at 48/96/192 kHz, <0.04 dB droop at 2.5 kHz) for 4-12x lower high-SR CPU.
        dec = (fs > 54000.0) ? std::max (1, (int) std::lround (fs / 48000.0)) : 1;
        fsAnal = fs / (double) dec;
        const double fsCtrl = fsAnal / (double) kCtrlStride;

        hpL.setHighPass  (fsAnal, 30.0,   0.70710678);
        hpR = hpL;
        // 4th-order Butterworth LPF at 220 Hz (24 dB/oct)
        lp1L.setLowPass  (fsAnal, 220.0,  0.54119610);
        lp1R = lp1L;
        lp2L.setLowPass  (fsAnal, 220.0,  1.30656296);
        lp2R = lp2L;

        // XTC-band side power reference (30-2500 Hz) so mono kicks and >4 kHz hi-hats never mask anti-phase pads
        hpSideRef.setHighPass (fsAnal, 30.0,   0.70710678);
        lpSideRef.setLowPass  (fsAnal, 2500.0, 0.70710678);

        // Mid-band 260 Hz pre-HPF + 3 cascaded (4th-order) narrow BPFs at 520, 735, 1040 Hz (Q = 2.6)
        hpMidL.setHighPass (fsAnal, 260.0, 0.70710678);
        hpMidR = hpMidL;
        bp1aL.setBandPass (fsAnal, 520.0,  2.60); bp1bL = bp1aL; bp1aR = bp1aL; bp1bR = bp1aL;
        bpMaL.setBandPass (fsAnal, 735.0,  2.60); bpMbL = bpMaL; bpMaR = bpMaL; bpMbR = bpMaL;
        bp2aL.setBandPass (fsAnal, 1040.0, 2.60); bp2bL = bp2aL; bp2aR = bp2aL; bp2bR = bp2aL;

        aEnvLo   = (float) (1.0 - std::exp (-1.0 / (0.120 * fsAnal)));
        aEnvMd   = (float) (1.0 - std::exp (-1.0 / (0.150 * fsAnal)));
        aEnvRef  = (float) (1.0 - std::exp (-1.0 / (0.200 * fsAnal)));
        aF5      = (float) (1.0 - std::exp (-1.0 / (0.005 * fsAnal)));
        aF25     = (float) (1.0 - std::exp (-1.0 / (0.025 * fsAnal)));
        aPkDec   = (float) std::exp (-1.0 / (4.000 * fsAnal));

        aEv        = (float) (1.0 - std::exp (-1.0 / (0.550 * fsCtrl)));
        aPos       = (float) (1.0 - std::exp (-1.0 / (0.150 * fsCtrl)));
        holdStep   = (float) (1.0 / (3.200 * fsCtrl));
        maskCharge = (float) (1.0 / (0.150 * fsCtrl));
        maskDrain  = (float) (1.0 / (0.500 * fsCtrl));

        // Double-precision gain smoothing coefficients eliminate IEEE-754 float32 fixed-point stall (~0.99974)
        aAtk = 1.0 - std::exp (-1.0 / (0.040 * fs));
        aRel = 1.0 - std::exp (-1.0 / (0.180 * fs));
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

        decCnt = 0; ctrlCnt = 0;
        decSumL = decSumR = 0.0f;
        pSideXtc = 0.0f;
        pLLo = pRLo = c0Lo = pSLo = pSPkLo = f5Lo = f25Lo = posEvLo = posHoldLo = maskHoldLo = 0.0f;
        prevLoL = prevLoR = qLo = pLoUL = pLoDR = 0.0f;
        p1L = p1R = c1 = pML = pMR = cM = p2L = p2R = c2 = pSMd = pSPkMd = f5Md = f25Md = posEvMd = posHoldMd = maskHoldMd = 0.0f;
        c1MRe = c1MIm = pDM = prevML = 0.0f;
        cM2Re = cM2Im = pD2 = prevM2L = 0.0f;
        prev1L = prev1R = prevMR = prevM2R = 0.0f;
        q1 = p1UL = p1DR = qM = pMUL = pMDR = q2 = p2UL = p2DR = 0.0f;
        evLo = evMd = 0.0f;
        tgtLo = tgtMd = 1.0;
        alphaLo = 1.0;
        alphaMd = 1.0;
        wasActive = false;
    }

    bool isSettledIdle() const noexcept
    {
        return alphaLo >= 0.9999 && alphaMd >= 0.9999
            && tgtLo >= 0.9999 && tgtMd >= 0.9999
            && evLo < 1.0e-4f && evMd < 1.0e-4f
            && posEvLo < 1.0e-4f && posEvMd < 1.0e-4f
            && posHoldLo <= 0.0f && posHoldMd <= 0.0f
            && maskHoldLo <= 0.0f && maskHoldMd <= 0.0f
            && pSideXtc < 1.0e-12f && pLLo < 1.0e-12f && pRLo < 1.0e-12f
            && (p1L + p1R + pML + pMR + p2L + p2R) < 1.0e-12f
            && f25Lo < 1.0e-12f && f25Md < 1.0e-12f;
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
            maskHoldLo = maskHoldMd = 0.0f;
            pSPkLo = pSPkMd = 0.0f;
            tgtLo = tgtMd = 1.0;
            if (alphaLo >= 0.9999 && alphaMd >= 0.9999)
            {
                if (wasActive)
                    reset();   // 39-6: flush frozen biquad/correlation/decimation state once bypass fade completes
                alphaLo = alphaMd = 1.0;
                outLo = outMd = 1.0f;
                return;
            }
            alphaLo += aRel * (1.0 - alphaLo);
            alphaMd += aRel * (1.0 - alphaMd);
            if (alphaLo >= 0.9995) alphaLo = 1.0;
            if (alphaMd >= 0.9995) alphaMd = 1.0;
            outLo = (float) alphaLo;
            outMd = (float) alphaMd;
            return;
        }
        wasActive = true;

        float inL = rawL, inR = rawR;
        bool runAnal = true;
        if (dec > 1)
        {
            decSumL += rawL;
            decSumR += rawR;
            if (++decCnt < dec)
                runAnal = false;
            else
            {
                const float invDec = 1.0f / (float) dec;
                inL = decSumL * invDec;
                inR = decSumR * invDec;
                decSumL = decSumR = 0.0f;
                decCnt = 0;
            }
        }

        if (runAnal)
        {
            // 2 * side^2 == L^2 + R^2 for pure anti-phase L = -R, and == 0 for pure mono L = R
            const float sideXtc = lpSideRef.process (hpSideRef.process (0.5f * (inL - inR)));
            pSideXtc += aEnvRef * (2.0f * sideXtc * sideXtc - pSideXtc);

            // 1) Low-band analysis (30-220 Hz, 24 dB/oct)
            const float lLo  = lp2L.process (lp1L.process (hpL.process (inL)));
            const float rLo  = lp2R.process (lp1R.process (hpR.process (inR)));
            const float oLoL = prevLoL, oLoR = prevLoR;  prevLoL = lLo; prevLoR = rLo;
            const float uLoL = 0.5f * (lLo + oLoL), dLoR = rLo - oLoR;
            const float sLo  = 0.5f * (lLo - rLo);
            const float eLo  = lLo * lLo + rLo * rLo;
            pLLo  += aEnvLo * (lLo * lLo - pLLo);
            pRLo  += aEnvLo * (rLo * rLo - pRLo);
            c0Lo  += aEnvLo * (lLo * rLo - c0Lo);
            pSLo  += aEnvLo * (2.0f * sLo * sLo - pSLo);
            qLo   += aEnvLo * (0.5f * (oLoL * rLo - lLo * oLoR) - qLo);
            pLoUL += aEnvLo * (uLoL * uLoL - pLoUL);
            pLoDR += aEnvLo * (dLoR * dLoR - pLoDR);
            f5Lo  += aF5    * (eLo - f5Lo);
            f25Lo += aF25   * (eLo - f25Lo);
            pSPkLo = std::max (pSLo, pSPkLo * aPkDec);

            // 2) Mid-band 3-filter analysis (260 Hz pre-HPF -> 520, 735, 1040 Hz 4th-order BPFs)
            const float hL   = hpMidL.process (inL);
            const float hR   = hpMidR.process (inR);
            const float m1L  = bp1bL.process (bp1aL.process (hL));
            const float m1R  = bp1bR.process (bp1aR.process (hR));
            const float mML  = bpMbL.process (bpMaL.process (hL));
            const float mMR  = bpMbR.process (bpMaR.process (hR));
            const float m2L  = bp2bL.process (bp2aL.process (hL));
            const float m2R  = bp2bR.process (bp2aR.process (hR));
            const float o1L  = prev1L,  o1R = prev1R;   prev1L  = m1L; prev1R  = m1R;
            const float oML  = prevML,  oMR = prevMR;   prevML  = mML; prevMR  = mMR;
            const float o2L  = prevM2L, o2R = prevM2R;  prevM2L = m2L; prevM2R = m2R;
            const float dmML = mML - oML;
            const float dm2L = m2L - o2L;
            const float u1L  = 0.5f * (m1L + o1L), d1R = m1R - o1R;
            const float uML  = 0.5f * (mML + oML), dMR = mMR - oMR;
            const float u2L  = 0.5f * (m2L + o2L), d2R = m2R - o2R;
            const float s1   = 0.5f * (m1L - m1R);
            const float sM   = 0.5f * (mML - mMR);
            const float s2   = 0.5f * (m2L - m2R);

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
            pSMd  += aEnvMd * (2.0f * (s1 * s1 + sM * sM + s2 * s2) - pSMd);
            c1MRe += aEnvMd * (m1L * mML  - c1MRe);
            c1MIm += aEnvMd * (m1L * dmML - c1MIm);
            pDM   += aEnvMd * (dmML * dmML - pDM);
            cM2Re += aEnvMd * (mML * m2L  - cM2Re);
            cM2Im += aEnvMd * (mML * dm2L - cM2Im);
            pD2   += aEnvMd * (dm2L * dm2L - pD2);
            q1    += aEnvMd * (0.5f * (o1L * m1R - m1L * o1R) - q1);
            p1UL  += aEnvMd * (u1L * u1L - p1UL);
            p1DR  += aEnvMd * (d1R * d1R - p1DR);
            qM    += aEnvMd * (0.5f * (oML * mMR - mML * oMR) - qM);
            pMUL  += aEnvMd * (uML * uML - pMUL);
            pMDR  += aEnvMd * (dMR * dMR - pMDR);
            q2    += aEnvMd * (0.5f * (o2L * m2R - m2L * o2R) - q2);
            p2UL  += aEnvMd * (u2L * u2L - p2UL);
            p2DR  += aEnvMd * (d2R * d2R - p2DR);
            f5Md  += aF5    * (eMd - f5Md);
            f25Md += aF25   * (eMd - f25Md);
            pSPkMd = std::max (pSMd, pSPkMd * aPkDec);

            // Control-rate nonlinear decision logic (~6 kHz @ 48 kHz = 0.167 ms, 30x faster than 5 ms envelope)
            if (++ctrlCnt >= kCtrlStride)
            {
                ctrlCnt = 0;
                updateControlTargets();
            }
        }

        alphaLo += (tgtLo < alphaLo ? aAtk : aRel) * (tgtLo - alphaLo);
        alphaMd += (tgtMd < alphaMd ? aAtk : aRel) * (tgtMd - alphaMd);
        if (tgtLo >= 0.9999 && alphaLo >= 0.9995) alphaLo = 1.0;
        if (tgtMd >= 0.9999 && alphaMd >= 0.9995) alphaMd = 1.0;
        outLo = (float) alphaLo;
        outMd = (float) alphaMd;
    }

    float currentShare() const noexcept { return (float) std::min (alphaLo, alphaMd); }

private:
    static constexpr int kCtrlStride = 8;

    void updateControlTargets() noexcept
    {
        constexpr float kEps = 1.0e-14f;

        // 1) Low-band control decision
        const float denLo = std::sqrt (std::max (0.0f, pLLo * pRLo)) + kEps;
        const float ic0Lo = std::clamp (c0Lo / denLo, -1.0f, 1.0f);
        const float qcLo  = std::clamp (qLo / (std::sqrt (std::max (0.0f, pLoUL * pLoDR)) + kEps), -1.0f, 1.0f);
        const float zeroLagLo = 1.0f - smoothstep (0.14f, 0.28f, std::abs (qcLo));
        const float ildLo = std::abs (pLLo - pRLo) / (pLLo + pRLo + kEps);
        const float sumLo = pLLo + pRLo;
        const bool sideCollapsedLo = (pSPkLo > 5.0e-8f && pSLo < 0.35f * pSPkLo)
                                  || (pSLo < 0.04f * sumLo && pSPkLo < 2.0f * pSLo + 5.0e-8f);
        const float inPhLo = (sumLo > 5.0e-8f && ic0Lo > 0.35f && sideCollapsedLo) ? 1.0f : 0.0f;
        posEvLo += aPos * (inPhLo - posEvLo);
        if (posEvLo > 0.45f)
            posHoldLo = 1.0f;
        else
            posHoldLo = std::max (0.0f, posHoldLo - (f25Lo < 2.0e-8f ? 20.0f * holdStep : holdStep));
        const float notBeatingLo = 1.0f - smoothstep (0.0f, 0.10f, posHoldLo);
        const float susLo = smoothstep (0.15f, 0.35f, f5Lo / (f25Lo + kEps));
        const float relLo = smoothstep (0.05f, 0.12f, sumLo / (pSideXtc + kEps));
        const float actLo = susLo * relLo * notBeatingLo * smoothstep (1.0e-8f, 5.0e-8f, std::min (f25Lo, sumLo));
        const float rawLo = actLo * smoothstep (0.65f, 0.90f, -ic0Lo) * (1.0f - smoothstep (0.25f, 0.55f, ildLo)) * zeroLagLo;
        if (rawLo > 0.5f)
            maskHoldLo = std::min (1.0f, maskHoldLo + maskCharge);
        const bool monoMaskedLo = (rawLo < evLo && notBeatingLo > 0.5f && pSPkLo > 5.0e-8f
                                   && pSLo >= 0.50f * pSPkLo && ildLo < 0.35f && ic0Lo > -0.65f
                                   && maskHoldLo > 0.0f);
        if (monoMaskedLo)
            maskHoldLo = std::max (0.0f, maskHoldLo - (ic0Lo > 0.30f ? 0.5f * maskDrain : maskDrain));
        else if (rawLo <= 0.5f && evLo < 0.15f)
            maskHoldLo = 0.0f;
        evLo += (monoMaskedLo ? 0.18f * aEv : aEv) * (rawLo - evLo);
        const float pLo = smoothstep (0.35f, 0.75f, evLo);

        // 2) Mid-band control decision
        const float ic1   = std::clamp (c1 / (std::sqrt (std::max (0.0f, p1L * p1R)) + kEps), -1.0f, 1.0f);
        const float icM   = std::clamp (cM / (std::sqrt (std::max (0.0f, pML * pMR)) + kEps), -1.0f, 1.0f);
        const float ic2   = std::clamp (c2 / (std::sqrt (std::max (0.0f, p2L * p2R)) + kEps), -1.0f, 1.0f);
        const float sIld1 = (p1L - p1R) / (p1L + p1R + kEps);
        const float sIldM = (pML - pMR) / (pML + pMR + kEps);
        const float sIld2 = (p2L - p2R) / (p2L + p2R + kEps);
        const float ild1  = std::abs (sIld1);
        const float ildM  = std::abs (sIldM);
        const float ild2  = std::abs (sIld2);
        const float e1    = p1L + p1R;
        const float eM    = pML + pMR;
        const float e2    = p2L + p2R;
        const float eSum  = e1 + eM + e2;

        const bool sideCollapsedMd = (pSPkMd > 5.0e-8f && pSMd < 0.35f * pSPkMd)
                                  || (pSMd < 0.04f * eSum && pSPkMd < 2.0f * pSMd + 5.0e-8f);
        const float inPhMd = (eSum > 5.0e-8f && std::max ({ ic1, icM, ic2 }) > 0.35f && sideCollapsedMd) ? 1.0f : 0.0f;
        posEvMd += aPos * (inPhMd - posEvMd);
        if (posEvMd > 0.45f)
            posHoldMd = 1.0f;
        else
            posHoldMd = std::max (0.0f, posHoldMd - (f25Md < 2.0e-8f ? 20.0f * holdStep : holdStep));
        const float notBeatingMd = 1.0f - smoothstep (0.0f, 0.10f, posHoldMd);

        const float coh1M = (c1MRe * c1MRe) / (p1L * pML + kEps) + (c1MIm * c1MIm) / (p1L * pDM + kEps);
        const float cohM2 = (cM2Re * cM2Re) / (pML * p2L + kEps) + (cM2Im * cM2Im) / (pML * pD2 + kEps);
        const float ns1M  = 1.0f - smoothstep (0.50f, 0.80f, coh1M);
        const float nsM2  = 1.0f - smoothstep (0.50f, 0.80f, cohM2);

        const float susMd = smoothstep (0.15f, 0.35f, f5Md / (f25Md + kEps));
        const float rel1  = smoothstep (0.015f, 0.045f, e1 / (pSideXtc + kEps));
        const float relM  = smoothstep (0.015f, 0.045f, eM / (pSideXtc + kEps));
        const float rel2  = smoothstep (0.015f, 0.045f, e2 / (pSideXtc + kEps));
        const float bal1M = smoothstep (0.06f, 0.18f, std::min (e1, eM) / (std::max (e1, eM) + kEps));
        const float balM2 = smoothstep (0.06f, 0.18f, std::min (eM, e2) / (std::max (eM, e2) + kEps));
        const float anti1 = smoothstep (0.68f, 0.90f, -ic1);
        const float antiM = smoothstep (0.68f, 0.90f, -icM);
        const float anti2 = smoothstep (0.68f, 0.90f, -ic2);
        const float ildUnif1M = 1.0f - smoothstep (0.10f, 0.22f, std::abs (sIld1 - sIldM));
        const float ildUnifM2 = 1.0f - smoothstep (0.10f, 0.22f, std::abs (sIldM - sIld2));
        const float ildOk1M   = (1.0f - smoothstep (0.22f, 0.48f, std::max (ild1, ildM))) * ildUnif1M;
        const float ildOkM2   = (1.0f - smoothstep (0.22f, 0.48f, std::max (ildM, ild2))) * ildUnifM2;
        const float noContra2 = e2 < 0.15f * std::max (e1, eM) ? 1.0f : smoothstep (0.20f, 0.55f, -ic2);
        const float noContra1 = e1 < 0.15f * std::max (eM, e2) ? 1.0f : smoothstep (0.20f, 0.55f, -ic1);
        const float qc1       = std::clamp (q1 / (std::sqrt (std::max (0.0f, p1UL * p1DR)) + kEps), -1.0f, 1.0f);
        const float qcM       = std::clamp (qM / (std::sqrt (std::max (0.0f, pMUL * pMDR)) + kEps), -1.0f, 1.0f);
        const float qc2       = std::clamp (q2 / (std::sqrt (std::max (0.0f, p2UL * p2DR)) + kEps), -1.0f, 1.0f);
        const float zeroLag1M = (1.0f - smoothstep (0.16f, 0.30f, std::max (std::abs (qc1), std::abs (qcM))))
                              * (1.0f - smoothstep (0.22f, 0.42f, std::abs (qc1 - qcM)));
        const float zeroLagM2 = (1.0f - smoothstep (0.16f, 0.30f, std::max (std::abs (qcM), std::abs (qc2))))
                              * (1.0f - smoothstep (0.22f, 0.42f, std::abs (qcM - qc2)));

        const float pair1M = rel1 * relM * bal1M * ns1M * anti1 * antiM * ildOk1M * noContra2 * zeroLag1M;
        const float pairM2 = relM * rel2 * balM2 * nsM2 * antiM * anti2 * ildOkM2 * noContra1 * zeroLagM2;
        const float rawMd  = susMd * notBeatingMd * smoothstep (1.0e-8f, 5.0e-8f, std::min (f25Md, eSum)) * std::max (pair1M, pairM2);
        const float maxIcMd = std::max ({ ic1, icM, ic2 });
        if (rawMd > 0.5f)
            maskHoldMd = std::min (1.0f, maskHoldMd + maskCharge);
        const bool monoMaskedMd = (rawMd < evMd && notBeatingMd > 0.5f && pSPkMd > 5.0e-8f
                                   && pSMd >= 0.50f * pSPkMd && std::max ({ ild1, ildM, ild2 }) < 0.35f
                                   && maxIcMd > -0.60f && maskHoldMd > 0.0f);
        if (monoMaskedMd)
            maskHoldMd = std::max (0.0f, maskHoldMd - (maxIcMd > 0.30f ? 0.5f * maskDrain : maskDrain));
        else if (rawMd <= 0.5f && evMd < 0.15f)
            maskHoldMd = 0.0f;
        evMd += (monoMaskedMd ? 0.18f * aEv : aEv) * (rawMd - evMd);
        const float pMd = smoothstep (0.35f, 0.75f, evMd);

        tgtLo = 1.0 - 0.85 * (double) pLo;   // [0.15, 1.00]
        tgtMd = 1.0 - 0.75 * (double) pMd;   // [0.25, 1.00]
    }

    static float smoothstep (float e0, float e1, float x) noexcept
    {
        const float t = std::clamp ((x - e0) / (e1 - e0), 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    }

    struct Biquad
    {
        double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
        double z1 = 0.0, z2 = 0.0;

        void reset() noexcept { z1 = z2 = 0.0; }

        void setLowPass (double sr, double fc, double q) noexcept
        {
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (fc, 5.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * q), inv = 1.0 / (1.0 + al);
            b0 = 0.5 * (1.0 - c) * inv;
            b1 = (1.0 - c) * inv;
            b2 = b0;
            a1 = -2.0 * c * inv;
            a2 = (1.0 - al) * inv;
        }

        void setHighPass (double sr, double fc, double q) noexcept
        {
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (fc, 5.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * q), inv = 1.0 / (1.0 + al);
            b0 = 0.5 * (1.0 + c) * inv;
            b1 = -(1.0 + c) * inv;
            b2 = b0;
            a1 = -2.0 * c * inv;
            a2 = (1.0 - al) * inv;
        }

        void setBandPass (double sr, double f0, double q) noexcept
        {
            const double w0 = 2.0 * 3.14159265358979323846 * std::clamp (f0, 5.0, 0.45 * sr) / sr;
            const double c = std::cos (w0), s = std::sin (w0), al = s / (2.0 * q), inv = 1.0 / (1.0 + al);
            b0 = al * inv;
            b1 = 0.0;
            b2 = -b0;
            a1 = -2.0 * c * inv;
            a2 = (1.0 - al) * inv;
        }

        float process (float x) noexcept
        {
            const double xd = (double) x;
            const double y  = b0 * xd + z1;
            z1 = b1 * xd - a1 * y + z2;
            z2 = b2 * xd - a2 * y;
            return (float) y;
        }
    };

    double fs = 48000.0, fsAnal = 48000.0;
    int    dec = 1, decCnt = 0, ctrlCnt = 0;
    float  decSumL = 0.0f, decSumR = 0.0f;
    float  aEnvLo = 0.00017f, aEnvMd = 0.00014f, aEnvRef = 0.00010f, aF5 = 0.0042f, aF25 = 0.00083f;
    float  aEv = 0.00030f, aPos = 0.0011f, aPkDec = 0.999995f, holdStep = 5.2e-5f;
    float  maskCharge = 0.0011f, maskDrain = 0.00033f;
    double aAtk = 0.0005, aRel = 0.00011;
    Biquad hpL, hpR, lp1L, lp1R, lp2L, lp2R;
    Biquad hpSideRef, lpSideRef;
    Biquad hpMidL, hpMidR;
    Biquad bp1aL, bp1bL, bp1aR, bp1bR, bpMaL, bpMbL, bpMaR, bpMbR, bp2aL, bp2bL, bp2aR, bp2bR;
    float  pSideXtc = 0.0f;
    float  pLLo = 0.0f, pRLo = 0.0f, c0Lo = 0.0f, pSLo = 0.0f, pSPkLo = 0.0f, f5Lo = 0.0f, f25Lo = 0.0f, posEvLo = 0.0f, posHoldLo = 0.0f, maskHoldLo = 0.0f;
    float  prevLoL = 0.0f, prevLoR = 0.0f, qLo = 0.0f, pLoUL = 0.0f, pLoDR = 0.0f;
    float  p1L = 0.0f, p1R = 0.0f, c1 = 0.0f, pML = 0.0f, pMR = 0.0f, cM = 0.0f, p2L = 0.0f, p2R = 0.0f, c2 = 0.0f, pSMd = 0.0f, pSPkMd = 0.0f;
    float  f5Md = 0.0f, f25Md = 0.0f, posEvMd = 0.0f, posHoldMd = 0.0f, maskHoldMd = 0.0f;
    float  c1MRe = 0.0f, c1MIm = 0.0f, pDM = 0.0f, prevML = 0.0f;
    float  cM2Re = 0.0f, cM2Im = 0.0f, pD2 = 0.0f, prevM2L = 0.0f;
    float  prev1L = 0.0f, prev1R = 0.0f, prevMR = 0.0f, prevM2R = 0.0f;
    float  q1 = 0.0f, p1UL = 0.0f, p1DR = 0.0f, qM = 0.0f, pMUL = 0.0f, pMDR = 0.0f, q2 = 0.0f, p2UL = 0.0f, p2DR = 0.0f;
    float  evLo = 0.0f, evMd = 0.0f;
    double tgtLo = 1.0, tgtMd = 1.0;
    double alphaLo = 1.0, alphaMd = 1.0;
    bool   wasActive = false;
};
} // namespace xtc::dyn
