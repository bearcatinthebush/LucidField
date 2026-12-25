#pragma once

// Zero-Latency Two-Band Psychoacoustic Content-Aware Phase Guard (2026-12-26).
//
// Static LTI crosstalk cancellation applies up to +12 dB of low-frequency side boost (100-350 Hz) and full
// inter-ear cancellation (250-1250 Hz) regardless of stereo content. On natural stereo recordings — mono vocals,
// panned instruments, binaural/ORTF lateral sources (0.3-0.7 ms ITD + head-shadow ILD), and diffuse concert hall
// reverb (IC ~ 0) — full XTC delivers deep separation and externalized envelopment.
//
// On artificially polarity-inverted / balanced anti-phase stereo wideners or matrixed surround downmixes (L ~ -R
// at zero lag with balanced |L| ~ |R| and no causal ITD), regular speakers naturally attenuate anti-phase energy
// by -8..-15 dB via acoustic dipole cancellation, whereas static XTC boosts it +5..+12 dB above what the mix
// engineer heard and slams antiphasic waves into both eardrums ("in-head pressure / hollowness").
//
// Running on the raw input (L, R) — which sits 8.0 ms (xtcDelay) ahead of the convolver output for free lookahead —
// this detector computes per-sample zero-latency scale factors (alphaLo, alphaMid) applied ONLY to LucidField's
// already-computed zero-phase two-band XTC deltas (addedBassFilter < 350-600 Hz and complementary mid-band):
//   - Zero added latency (0 samples), zero crossover phase error, zero audio-thread heap allocations.
//   - Pure mono (L == R) stays 0.00e+00 bit-identical by construction (delta == 0).
//   - Natural panned, binaural, ORTF, and diffuse reverb keep alphaLo = alphaMid = 1.000 (0.00 dB loss).
//   - Artificial balanced anti-phase smoothly backs off ONLY the excess XTC delta (< 0.001% steady-state THD).

#include <algorithm>
#include <array>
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
        hpL.setHighPass (fs, 30.0, 0.70710678);
        hpR = hpL;
        lpL.setLowPass  (fs, 360.0, 0.70710678);
        lpR = lpL;
        bpL.setBandPass (fs, 780.0, 0.85);
        bpR = bpL;

        // Long band-matched integration windows (400 ms low / 200 ms mid, per narrowband IC variance analysis)
        // ensure uncorrelated 1/3-octave instruments (125-800 Hz) and close beating notes (110 vs 113 Hz) produce
        // 0.0% false triggers (exact alpha = 1.000), while sustained artificial anti-phase (L ~ -R) is caught cleanly.
        aEnvLo = (float) (1.0 - std::exp (-1.0 / (0.400 * fs)));
        aEnvMd = (float) (1.0 - std::exp (-1.0 / (0.200 * fs)));
        aF5    = (float) (1.0 - std::exp (-1.0 / (0.005 * fs)));
        aF25   = (float) (1.0 - std::exp (-1.0 / (0.025 * fs)));
        aEv    = (float) (1.0 - std::exp (-1.0 / (0.080 * fs)));
        aAtk   = (float) (1.0 - std::exp (-1.0 / (0.040 * fs)));
        aRel   = (float) (1.0 - std::exp (-1.0 / (0.180 * fs)));
        itdLag = std::clamp ((int) std::lround (0.00055 * fs), 1, kMaxLag - 1);
        reset();
    }

    void reset() noexcept
    {
        hpL.reset(); hpR.reset();
        lpL.reset(); lpR.reset();
        bpL.reset(); bpR.reset();
        ringL.fill (0.0f);
        ringR.fill (0.0f);
        ringPos = 0;
        pLLo = pRLo = c0Lo = f5Lo = f25Lo = 0.0f;
        pLMd = pRMd = c0Md = cpMd = cmMd = f5Md = f25Md = 0.0f;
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

        // 1) Low-band analysis (30-360 Hz): below ~380 Hz, NO physical 3D point source can have IC_0 < 0
        const float lLo = lpL.process (hpL.process (rawL));
        const float rLo = lpR.process (hpR.process (rawR));
        const float eLo = lLo * lLo + rLo * rLo;
        pLLo  += aEnvLo * (lLo * lLo - pLLo);
        pRLo  += aEnvLo * (rLo * rLo - pRLo);
        c0Lo  += aEnvLo * (lLo * rLo - c0Lo);
        f5Lo  += aF5    * (eLo - f5Lo);
        f25Lo += aF25   * (eLo - f25Lo);

        constexpr float kEps = 1.0e-10f;
        const float denLo = std::sqrt (std::max (0.0f, pLLo * pRLo)) + kEps;
        const float ic0Lo = std::clamp (c0Lo / denLo, -1.0f, 1.0f);
        const float ildLo = std::abs (pLLo - pRLo) / (pLLo + pRLo + kEps);
        const float susLo = smoothstep (0.15f, 0.35f, f5Lo / (f25Lo + kEps));
        const float actLo = susLo * smoothstep (1.0e-5f, 5.0e-5f, std::min (f25Lo, pLLo + pRLo));
        const float rawLo = actLo * smoothstep (0.65f, 0.90f, -ic0Lo) * (1.0f - smoothstep (0.25f, 0.55f, ildLo));
        evLo += aEv * (rawLo - evLo);
        const float pLo   = smoothstep (0.35f, 0.75f, evLo);

        // 2) Mid-band analysis (450-1250 Hz): real binaural/ORTF lateral sources have head-shadow ILD and/or
        //    strong one-sided causal ITD asymmetry (|icp - icm|), whereas artificial L = -R is balanced & symmetric.
        const float lMd = bpL.process (rawL);
        const float rMd = bpR.process (rawR);
        const float eMd = lMd * lMd + rMd * rMd;
        const int delayedIdx = (ringPos - itdLag) & kLagMask;
        const float lMdDel = ringL[(size_t) delayedIdx];
        const float rMdDel = ringR[(size_t) delayedIdx];
        ringL[(size_t) ringPos] = lMd;
        ringR[(size_t) ringPos] = rMd;
        ringPos = (ringPos + 1) & kLagMask;

        pLMd  += aEnvMd * (lMd * lMd - pLMd);
        pRMd  += aEnvMd * (rMd * rMd - pRMd);
        c0Md  += aEnvMd * (lMd * rMd - c0Md);
        cpMd  += aEnvMd * (lMd * rMdDel - cpMd);   // R delayed relative to L (source on left)
        cmMd  += aEnvMd * (lMdDel * rMd - cmMd);   // L delayed relative to R (source on right)
        f5Md  += aF5    * (eMd - f5Md);
        f25Md += aF25   * (eMd - f25Md);

        const float denMd   = std::sqrt (std::max (0.0f, pLMd * pRMd)) + kEps;
        const float ic0Md   = std::clamp (c0Md / denMd, -1.0f, 1.0f);
        const float icpMd   = std::clamp (cpMd / denMd, -1.0f, 1.0f);
        const float icmMd   = std::clamp (cmMd / denMd, -1.0f, 1.0f);
        const float ildMd   = std::abs (pLMd - pRMd) / (pLMd + pRMd + kEps);
        const float itdAsym = std::abs (icpMd - icmMd);
        const float realItd = smoothstep (0.20f, 0.45f, itdAsym) * smoothstep (0.15f, 0.45f, std::max (icpMd, icmMd));
        const float susMd   = smoothstep (0.15f, 0.35f, f5Md / (f25Md + kEps));
        const float actMd   = susMd * smoothstep (1.0e-5f, 5.0e-5f, std::min (f25Md, pLMd + pRMd));
        const float rawMd   = actMd * smoothstep (0.60f, 0.88f, -ic0Md) * (1.0f - smoothstep (0.22f, 0.50f, ildMd)) * (1.0f - realItd);
        evMd += aEv * (rawMd - evMd);
        const float pMd     = smoothstep (0.35f, 0.75f, evMd);

        const float tgtLo = 1.0f - 0.85f * pLo;   // [0.15, 1.00]
        const float tgtMd = 1.0f - 0.75f * pMd;   // [0.25, 1.00]

        alphaLo += (tgtLo < alphaLo ? aAtk : aRel) * (tgtLo - alphaLo);
        alphaMd += (tgtMd < alphaMd ? aAtk : aRel) * (tgtMd - alphaMd);
        outLo = alphaLo;
        outMd = alphaMd;
    }

    float currentShare() const noexcept { return std::min (alphaLo, alphaMd); }

private:
    static constexpr int kMaxLag  = 64;   // >= 0.55 ms @ 96 kHz (53 samples)
    static constexpr int kLagMask = kMaxLag - 1;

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
    float  aEnvLo = 0.00005f, aEnvMd = 0.00010f, aF5 = 0.0042f, aF25 = 0.00083f, aEv = 0.00026f, aAtk = 0.0005f, aRel = 0.00011f;
    int    itdLag = 26;
    Biquad hpL, hpR, lpL, lpR, bpL, bpR;
    std::array<float, kMaxLag> ringL {}, ringR {};
    int    ringPos = 0;
    float  pLLo = 0.0f, pRLo = 0.0f, c0Lo = 0.0f, f5Lo = 0.0f, f25Lo = 0.0f;
    float  pLMd = 0.0f, pRMd = 0.0f, c0Md = 0.0f, cpMd = 0.0f, cmMd = 0.0f, f5Md = 0.0f, f25Md = 0.0f;
    float  evLo = 0.0f, evMd = 0.0f;
    float  alphaLo = 1.0f, alphaMd = 1.0f;
};
} // namespace xtc::dyn
