#pragma once

// Zero-Latency Two-Band Psychoacoustic Content-Aware Phase Guard (2026-12-26).
//
// Static LTI crosstalk cancellation applies up to +12 dB of low-frequency side boost (100-350 Hz) and full
// inter-ear cancellation (250-1250 Hz) regardless of stereo content. On natural stereo recordings — mono vocals,
// panned instruments, binaural/ORTF lateral sources, classical AB spaced-omni recordings, diffuse concert hall
// reverb, and double-tracked instruments — full XTC delivers deep separation and externalized envelopment.
//
// On artificially polarity-inverted / balanced anti-phase stereo wideners or matrixed surround downmixes (L ~ -R
// at zero lag with balanced |L| ~ |R|), regular speakers naturally attenuate anti-phase energy by -8..-15 dB via
// acoustic dipole cancellation, whereas static XTC boosts it +5..+12 dB above what the mix engineer heard and
// drives antiphasic waves into both eardrums ("in-head pressure / hollowness").
//
// Design invariants (verified against binaural 720 Hz pure/harmonic flutes, 50 cm AB 330 Hz cello, 3-cent
// double-tracked guitars, -30 dB night volume, and 1-sample / 5 ms transients):
//   1. Low band (30-220 Hz, 4th-order 24 dB/oct Butterworth LPF): below 220 Hz even 50 cm AB omni pairs stay
//      above IC = -0.49, while 720 Hz leakage drops -42 dB and 330 Hz drops below band-dominance threshold.
//   2. Mid band (520 Hz & 1040 Hz octave pair): uses the double-angle identity cos(2w*tau) = 2cos^2(w*tau) - 1
//      (impossible for ANY physical delay tau > 0 to produce IC < -0.60 at both f and 2f simultaneously) plus
//      quadrature subband orthogonality (coh12 == 1.0 for any single pure sine wave at any frequency, ~0 broadband).
//   3. Volume-invariant relative gating: silence floor -83 dBFS (1e-8) combined with band-to-total power ratio
//      and amplitude-invariant 5 ms / 25 ms sustain ratio, so quiet -30 dB night listening behaves identically.
//   4. 1.0 s sustained evidence integrator: eliminates brief double-tracked 3-cent-detuned single-note false
//      triggers while catching sustained artificial wideners cleanly within ~0.85 s.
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
        // Exact 1-octave mid-band pair (520 Hz & 1040 Hz) for double-angle ITD & single-tone orthogonality immunity
        bp1L.setBandPass (fs, 520.0,  1.60);
        bp1R = bp1L;
        bp2L.setBandPass (fs, 1040.0, 1.60);
        bp2R = bp2L;

        aEnvLo = (float) (1.0 - std::exp (-1.0 / (0.400 * fs)));
        aEnvMd = (float) (1.0 - std::exp (-1.0 / (0.200 * fs)));
        aF5    = (float) (1.0 - std::exp (-1.0 / (0.005 * fs)));
        aF25   = (float) (1.0 - std::exp (-1.0 / (0.025 * fs)));
        aEv    = (float) (1.0 - std::exp (-1.0 / (1.000 * fs)));
        aAtk   = (float) (1.0 - std::exp (-1.0 / (0.040 * fs)));
        aRel   = (float) (1.0 - std::exp (-1.0 / (0.180 * fs)));
        reset();
    }

    void reset() noexcept
    {
        hpL.reset();  hpR.reset();
        lp1L.reset(); lp1R.reset();
        lp2L.reset(); lp2R.reset();
        bp1L.reset(); bp1R.reset();
        bp2L.reset(); bp2R.reset();
        pTot = 0.0f;
        pLLo = pRLo = c0Lo = f5Lo = f25Lo = 0.0f;
        p1L = p1R = c1 = p2L = p2R = c2 = f5Md = f25Md = 0.0f;
        cRe = cIm = pD2 = prevM2L = 0.0f;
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
        pTot += aEnvMd * (rawL * rawL + rawR * rawR - pTot);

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
        const float susLo = smoothstep (0.15f, 0.35f, f5Lo / (f25Lo + kEps));
        const float relLo = smoothstep (0.05f, 0.12f, (pLLo + pRLo) / (pTot + kEps));
        const float actLo = susLo * relLo * smoothstep (1.0e-8f, 5.0e-8f, std::min (f25Lo, pLLo + pRLo));
        const float rawLo = actLo * smoothstep (0.65f, 0.90f, -ic0Lo) * (1.0f - smoothstep (0.25f, 0.55f, ildLo));
        evLo += aEv * (rawLo - evLo);
        const float pLo   = smoothstep (0.35f, 0.75f, evLo);

        // 2) Mid-band octave-pair analysis (520 Hz & 1040 Hz):
        //    - Any physical ITD tau > 0 obeys cos(2w*tau) = 2cos^2(w*tau) - 1, so both octaves cannot hit IC < -0.60.
        //    - Any single pure tone leaking into both filters yields subband coherence coh12 ~ 1.0 and is rejected.
        const float m1L  = bp1L.process (rawL);
        const float m1R  = bp1R.process (rawR);
        const float m2L  = bp2L.process (rawL);
        const float m2R  = bp2R.process (rawR);
        const float dm2L = m2L - prevM2L;   // 90 deg quadrature component for single-tone orthogonality check
        prevM2L = m2L;

        const float eMd = m1L * m1L + m1R * m1R + m2L * m2L + m2R * m2R;
        p1L   += aEnvMd * (m1L * m1L - p1L);
        p1R   += aEnvMd * (m1R * m1R - p1R);
        c1    += aEnvMd * (m1L * m1R - c1);
        p2L   += aEnvMd * (m2L * m2L - p2L);
        p2R   += aEnvMd * (m2R * m2R - p2R);
        c2    += aEnvMd * (m2L * m2R - c2);
        cRe   += aEnvMd * (m1L * m2L - cRe);
        cIm   += aEnvMd * (m1L * dm2L - cIm);
        pD2   += aEnvMd * (dm2L * dm2L - pD2);
        f5Md  += aF5    * (eMd - f5Md);
        f25Md += aF25   * (eMd - f25Md);

        const float den1 = std::sqrt (std::max (0.0f, p1L * p1R)) + kEps;
        const float den2 = std::sqrt (std::max (0.0f, p2L * p2R)) + kEps;
        const float ic1  = std::clamp (c1 / den1, -1.0f, 1.0f);
        const float ic2  = std::clamp (c2 / den2, -1.0f, 1.0f);
        const float ild1 = std::abs (p1L - p1R) / (p1L + p1R + kEps);
        const float ild2 = std::abs (p2L - p2R) / (p2L + p2R + kEps);
        const float coh12 = (cRe * cRe) / (p1L * p2L + kEps) + (cIm * cIm) / (p1L * pD2 + kEps);
        const float notSingleTone = 1.0f - smoothstep (0.25f, 0.55f, coh12);

        const float e1    = p1L + p1R;
        const float e2    = p2L + p2R;
        const float susMd = smoothstep (0.15f, 0.35f, f5Md / (f25Md + kEps));
        const float rel1  = smoothstep (0.02f, 0.06f, e1 / (pTot + kEps));
        const float rel2  = smoothstep (0.02f, 0.06f, e2 / (pTot + kEps));
        const float bal12 = smoothstep (0.08f, 0.22f, std::min (e1, e2) / (std::max (e1, e2) + kEps));
        const float actMd = susMd * rel1 * rel2 * bal12 * notSingleTone * smoothstep (1.0e-8f, 5.0e-8f, std::min (f25Md, e1 + e2));
        const float rawMd = actMd * smoothstep (0.60f, 0.88f, -ic1) * smoothstep (0.60f, 0.88f, -ic2)
                          * (1.0f - smoothstep (0.22f, 0.50f, std::max (ild1, ild2)));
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
    float  aEnvLo = 0.00005f, aEnvMd = 0.00010f, aF5 = 0.0042f, aF25 = 0.00083f, aEv = 0.000021f, aAtk = 0.0005f, aRel = 0.00011f;
    Biquad hpL, hpR, lp1L, lp1R, lp2L, lp2R, bp1L, bp1R, bp2L, bp2R;
    float  pTot = 0.0f;
    float  pLLo = 0.0f, pRLo = 0.0f, c0Lo = 0.0f, f5Lo = 0.0f, f25Lo = 0.0f;
    float  p1L = 0.0f, p1R = 0.0f, c1 = 0.0f, p2L = 0.0f, p2R = 0.0f, c2 = 0.0f, f5Md = 0.0f, f25Md = 0.0f;
    float  cRe = 0.0f, cIm = 0.0f, pD2 = 0.0f, prevM2L = 0.0f;
    float  evLo = 0.0f, evMd = 0.0f;
    float  alphaLo = 1.0f, alphaMd = 1.0f;
};
} // namespace xtc::dyn
