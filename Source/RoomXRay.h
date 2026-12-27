// LucidField — Room Acoustic X-Ray & Counterfactual Improvement Simulator (header-only, JUCE-free).
//
// Extracts real room acoustics directly from the user's already-measured 150 ms in-ear impulse responses
// (MeasuredSet::longFront + optional room-history.bin) with zero extra measurements or room dimensions:
//   - Direct arrival timing & seat lateral offset (LL vs RR)
//   - Left / Right Direct-to-Reverberant Ratio (DRR) & acoustic open-side asymmetry
//   - Hilbert analytic Energy Time Curve (ETC, 0..25 ms, 500 Hz - 10 kHz) & discrete early reflector map
//   - Low-frequency standing-wave room modes (30 - 320 Hz prominence over 1-octave trend)
//   - Multi-day room drift vs rolling room-history.bin (250 - 800 Hz complex correlation & reflection delta)
//   - 8-state physical what-if improvement simulator (side reflection absorption -10 dB,
//     ceiling/desk reflection suppression -10 dB, and 0 cm seat centering) scored via cross-sweep 2x2 XTC.
#pragma once

#include "XtcDesign.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace xtc::xray
{
struct Reflection
{
    float delayMs  = 0.0f;    // ms after direct sound (0.6..35.0 ms)
    float pathCm   = 0.0f;    // extra path length = delayMs * 34.3
    float relDb    = -60.0f;  // strongest side relative to direct peak (<= 0 dB)
    float leftDb   = -60.0f;  // LL reflection level (dB rel direct)
    float rightDb  = -60.0f;  // RR reflection level (dB rel direct)
    int   side     = 0;       // -1 = Left stronger (>3 dB), 0 = Symmetric, +1 = Right stronger (>3 dB)
    int   category = 0;       // 0=desk/monitor, 1=near-side, 2=floor/ceiling, 3=side-wall, 4=rear-wall
};

struct RoomMode
{
    float freqHz   = 0.0f;    // 30..320 Hz
    float excessDb = 0.0f;    // prominence over 1-octave local smooth (dB)
};

struct Report
{
    bool   valid               = false;
    double sampleRate          = 48000.0;
    float  speakerHalfAngleDeg = 25.9f;
    float  speakerDistCm       = 200.0f;

    float  lrArrivalLagUs      = 0.0f;   // positive = R speaker arrives later (seat slightly left)
    float  lrSeatOffsetCm      = 0.0f;   // estimated lateral seat offset (+right, -left)
    float  lrLevelDiffDb       = 0.0f;   // RR direct level - LL direct level (dB)

    float  drrLeftDb           = 0.0f;
    float  drrRightDb          = 0.0f;
    float  drrAsymDb           = 0.0f;   // drrRightDb - drrLeftDb (+ = right more open, left more reflective)

    static constexpr int   kEtcBins   = 125;
    static constexpr float kEtcStepMs = 0.2f;   // 0..25.0 ms
    std::array<float, kEtcBins> etcLeftDb  {};
    std::array<float, kEtcBins> etcRightDb {};

    std::vector<Reflection> reflections;
    int    strongestAsymIdx    = -1;
    int    strongestSymIdx     = -1;

    std::vector<RoomMode> modes;

    int    historySittings     = 0;
    float  historySimPct       = 100.0f; // 250-800 Hz room similarity vs archive (0..100%)
    float  historyDriftDb      = 0.0f;   // early-reflection energy change vs archive (dB)

    // 8-state what-if counterfactual simulator (bit 0 = side absorb, bit 1 = ceiling/desk, bit 2 = seat center)
    float  baseSepCoreDb       = 0.0f;   // 250-1000 Hz cross-sweep XTC separation (positive dB)
    float  baseSepHiDb         = 0.0f;   // 1.0-4.5 kHz cross-sweep XTC separation (positive dB)
    std::array<float, 8> simCoreGainDb {};
    std::array<float, 8> simHiGainDb   {};
    bool   hasSideReflector    = false;
    bool   hasSymReflector     = false;
    bool   hasSeatOffset       = false;

    int    roomScore           = 0;      // 0..100 overall acoustic readiness score for XTC
};

namespace detail
{
inline int findDirectPeak (const std::vector<float>& h) noexcept
{
    if (h.empty()) return 0;
    float mx = 0.0f;
    int idx = 0;
    for (size_t i = 0; i < h.size(); ++i)
    {
        const float a = std::abs (h[i]);
        if (a > mx) { mx = a; idx = (int) i; }
    }
    return idx;
}

inline double findSubsamplePeak (const std::vector<float>& h, int pk) noexcept
{
    if (pk <= 0 || pk + 1 >= (int) h.size()) return (double) pk;
    const double y0 = std::abs ((double) h[(size_t) (pk - 1)]);
    const double y1 = std::abs ((double) h[(size_t) pk]);
    const double y2 = std::abs ((double) h[(size_t) (pk + 1)]);
    const double den = y0 - 2.0 * y1 + y2;
    if (std::abs (den) < 1e-12) return (double) pk;
    const double frac = std::clamp (0.5 * (y0 - y2) / den, -0.5, 0.5);
    return (double) pk + frac;
}

inline std::vector<float> hilbertBandEnvelope (const std::vector<float>& h, double fs, double loHz, double hiHz)
{
    size_t N = 2048;
    while (N < h.size() * 2 && N < 32768) N <<= 1;
    std::vector<cd> X (N, 0.0);
    for (size_t i = 0; i < h.size() && i < N; ++i) X[i] = (double) h[i];
    fft (X, false);
    const double binHz = fs / (double) N;
    for (size_t k = 0; k < N; ++k)
    {
        if (k == 0 || k >= N / 2)
        {
            X[k] = 0.0;
            continue;
        }
        const double f = (double) k * binHz;
        double w = 1.0;
        if (f < loHz)
            w = octaveRamp (f, loHz * 0.65, loHz);
        else if (f > hiHz)
            w = 1.0 - octaveRamp (f, hiHz, std::min (0.48 * fs, hiHz * 1.45));
        X[k] *= (2.0 * w);   // analytic signal (double positive frequencies, zero negative frequencies)
    }
    fft (X, true);
    std::vector<float> env (h.size(), 0.0f);
    for (size_t i = 0; i < h.size() && i < N; ++i)
        env[i] = (float) std::abs (X[i]);
    return env;
}

inline void fractionalShiftInPlace (std::vector<float>& h, double shiftSmp)
{
    if (h.empty() || std::abs (shiftSmp) < 1e-4) return;
    size_t N = 1024;
    while (N < h.size() * 2 && N < 32768) N <<= 1;
    std::vector<cd> X (N, 0.0);
    for (size_t i = 0; i < h.size(); ++i) X[i] = (double) h[i];
    fft (X, false);
    const double c = -2.0 * kPi * shiftSmp / (double) N;
    for (size_t k = 1; k < N / 2; ++k)
    {
        const cd ph = std::polar (1.0, c * (double) k);
        X[k] *= ph;
        X[N - k] = std::conj (X[k]);
    }
    fft (X, true);
    for (size_t i = 0; i < h.size(); ++i) h[i] = (float) X[i].real();
}

inline void attenuateReflectionWindow (std::vector<float>& h, int directPk, double fs, double delayMs, double gainLin)
{
    if (h.empty() || delayMs < 0.4) return;
    const double t0 = (double) directPk + (delayMs - 0.40) * 1e-3 * fs;
    const double t1 = (double) directPk + (delayMs + 1.15) * 1e-3 * fs;
    const double fade = 0.28 * 1e-3 * fs;
    const int iStart = std::max (directPk + (int) std::lround (0.35e-3 * fs), (int) std::floor (t0 - fade));
    const int iEnd   = std::min ((int) h.size() - 1, (int) std::ceil (t1 + fade));
    for (int i = iStart; i <= iEnd; ++i)
    {
        double w = 1.0;
        if ((double) i < t0)
            w = 0.5 - 0.5 * std::cos (kPi * std::clamp (((double) i - (t0 - fade)) / std::max (fade, 1.0), 0.0, 1.0));
        else if ((double) i > t1)
            w = 0.5 + 0.5 * std::cos (kPi * std::clamp (((double) i - t1) / std::max (fade, 1.0), 0.0, 1.0));
        h[(size_t) i] *= (float) (1.0 - w * (1.0 - gainLin));
    }
}

// Fast 60 ms cross-sweep 2x2 regularized XTC evaluator (takes ~0.25 ms per room state):
// fits regularized (+6/-9 dB capped) per-ear side inverse on sweep A and scores actual crosstalk
// cancellation on sweep B (both directions averaged) so early-reflection stability gains are physical.
inline void evalCrossSweepXtc (const std::vector<FrontResponses>& lf, double fs,
                               float& outCoreDb, float& outHiDb)
{
    outCoreDb = 0.0f;
    outHiDb   = 0.0f;
    if (lf.empty() || lf[0].h[0].empty()) return;

    // If only one front sweep exists, synthesize a tiny +-1.5 cm micro-movement twin so reflection sensitivity is captured
    std::vector<FrontResponses> pair;
    if (lf.size() >= 2)
    {
        pair.push_back (lf[0]);
        pair.push_back (lf[1]);
    }
    else
    {
        pair.push_back (lf[0]);
        FrontResponses twin = lf[0];
        const double jitterSmp = 32.0e-6 * fs;
        fractionalShiftInPlace (twin.h[2], jitterSmp);
        fractionalShiftInPlace (twin.h[3], jitterSmp);
        pair.push_back (std::move (twin));
    }

    constexpr int N = 8192;
    const int H = N / 2 + 1;
    const double binHz = fs / (double) N;
    const auto sp = windowedFrontSpectra (pair, fs, N, 60.0);
    if (sp.size() < 2) return;

    const double ceilLin  = std::pow (10.0, 6.0 / 20.0);
    const double floorLin = std::pow (10.0, -9.0 / 20.0);
    const double lam      = 0.025;

    double coreSum = 0.0, hiSum = 0.0;
    for (size_t tr = 0; tr < 2; ++tr)
    {
        const size_t te = 1 - tr;
        const auto& A = sp[tr];
        const auto& B = sp[te];
        double numCoreL = 0.0, denCoreL = 0.0, numCoreR = 0.0, denCoreR = 0.0;
        double numHiL   = 0.0, denHiL   = 0.0, numHiR   = 0.0, denHiR   = 0.0;
        for (int k = 1; k < H; ++k)
        {
            const double fk = (double) k * binHz;
            if (fk < 250.0 || fk > 4500.0) continue;
            // Regularized 2x2 plant inverse on training sweep A:
            // Left ear wanted: hLL*sLL + hLR*sRL = 0.5*(hLL+hLR) + 0.5*(hLL*hL - hLR*hR)
            // Crosstalk zero condition: hLL*hL - hLR*hR = -(hLL + hLR) at L? Wait:
            // Exact earRow convention in XtcDesign.h:
            //   ear 0 (L): u = hLL, v = -hLR, g = hLL + hLR -> wanted = g + (u*hL + v*hR), contra = g - (u*hL + v*hR)
            //   Actually contra(R->L) vanishes when u*hL + v*hR = g => hLL*hL - hLR*hR = hLL + hLR (Wait: for R source at L ear:
            //   sRL = 0.5*(1 - hR), sRR = 0.5*(1 + hR), L ear = hLL*sRL + hLR*sRR = 0.5*(hLL+hLR) - 0.5*(hLL*hR - hLR*hR)...
            //   Let's use EXACT XtcDesign.h earRow equations!)
            cd u0, v0, g0, u1, v1, g1;
            earRow (A, 0, (size_t) k, u0, v0, g0);
            earRow (A, 1, (size_t) k, u1, v1, g1);
            // Solve min |u0*hL + v0*hR - g0|^2 + |u1*hL + v1*hR - g1|^2 + reg*(|hL-1|^2 + |hR-1|^2)
            const double pScale = std::max (std::norm (u0) + std::norm (v0) + std::norm (u1) + std::norm (v1), 1e-18);
            const double reg = lam * 0.5 * pScale;
            const cd a11 = std::norm (u0) + std::norm (u1) + reg;
            const cd a22 = std::norm (v0) + std::norm (v1) + reg;
            const cd a12 = std::conj (u0) * v0 + std::conj (u1) * v1;
            const cd r1  = std::conj (u0) * g0 + std::conj (u1) * g1 + reg;
            const cd r2  = std::conj (v0) * g0 + std::conj (v1) * g1 + reg;
            const cd det = a11 * a22 - a12 * std::conj (a12);
            cd hL (1.0), hR (1.0);
            if (std::abs (det) > 1e-24)
            {
                hL = (a22 * r1 - a12 * r2) / det;
                hR = (a11 * r2 - std::conj (a12) * r1) / det;
            }
            // Enforce LF06 envelope (+6 / -9 dB below 1.25 kHz, all-pass |H|=1.000 above 1.56 kHz)
            const double am = 1.0 - octaveRamp (fk, 1000.0, 1562.5);
            const double hi = std::pow (ceilLin, am);
            const double lo = std::pow (floorLin, am);
            auto capH = [lo, hi] (cd h)
            {
                const double m = std::abs (h);
                if (m < 1e-12) return cd (1.0);
                return h * (std::clamp (m, lo, hi) / m);
            };
            hL = capH (hL);
            hR = capH (hR);

            // Evaluate on unseen test sweep B using exact speaker feeds
            const cd sLL = 0.5 * (1.0 + hL), sRL = 0.5 * (1.0 - hR);
            const cd sLR = 0.5 * (1.0 - hL), sRR = 0.5 * (1.0 + hR);
            const cd yLL = sLL * B[0][(size_t) k] + sRL * B[2][(size_t) k];
            const cd yRL = sLL * B[1][(size_t) k] + sRL * B[3][(size_t) k];
            const cd yLR = sLR * B[0][(size_t) k] + sRR * B[2][(size_t) k];
            const cd yRR = sLR * B[1][(size_t) k] + sRR * B[3][(size_t) k];
            if (fk <= 1000.0)
            {
                numCoreL += std::norm (yLL); denCoreL += std::norm (yRL);
                numCoreR += std::norm (yRR); denCoreR += std::norm (yLR);
            }
            else
            {
                numHiL += std::norm (yLL); denHiL += std::norm (yRL);
                numHiR += std::norm (yRR); denHiR += std::norm (yLR);
            }
        }
        const double sepC = 0.5 * (10.0 * std::log10 ((numCoreL + 1e-30) / (denCoreL + 1e-30))
                                 + 10.0 * std::log10 ((numCoreR + 1e-30) / (denCoreR + 1e-30)));
        const double sepH = 0.5 * (10.0 * std::log10 ((numHiL + 1e-30) / (denHiL + 1e-30))
                                 + 10.0 * std::log10 ((numHiR + 1e-30) / (denHiR + 1e-30)));
        coreSum += sepC;
        hiSum   += sepH;
    }
    outCoreDb = (float) (0.5 * coreSum);
    outHiDb   = (float) (0.5 * hiSum);
}
} // namespace detail

inline Report analyze (const MeasuredSet& ms, float speakerHalfAngleDeg = 25.9f, float speakerDistCm = 200.0f)
{
    Report rep;
    rep.etcLeftDb.fill (-60.0f);
    rep.etcRightDb.fill (-60.0f);
    if (ms.longFront.empty() || ms.longFront[0].h[0].size() < 256)
        return rep;

    const double fs = ms.gridFs > 1000.0 ? ms.gridFs : 48000.0;
    rep.sampleRate          = fs;
    rep.speakerHalfAngleDeg = std::clamp (speakerHalfAngleDeg, 8.0f, 55.0f);
    rep.speakerDistCm       = std::clamp (speakerDistCm, 45.0f, 500.0f);
    rep.valid               = true;

    const size_t nSweeps = ms.longFront.size();
    const size_t nTaps   = ms.longFront[0].h[0].size();

    // 1) Direct arrival timing, seat lateral offset & L/R direct level symmetry
    double lagUsSum = 0.0, lvlDiffSum = 0.0, drrLSum = 0.0, drrRSum = 0.0;
    int pkLRef = 0, pkRRef = 0;
    const int preDir  = (int) std::lround (0.4e-3 * fs);
    const int postDir = (int) std::lround (1.0e-3 * fs);   // direct wavefront < 1.0 ms; >= 1.0 ms captures desk/near-wall reflections!
    const int postRev = (int) std::lround (120.0e-3 * fs);

    std::vector<double> envLAccum (nTaps, 0.0), envRAccum (nTaps, 0.0);
    for (size_t s = 0; s < nSweeps; ++s)
    {
        const auto& ll = ms.longFront[s].h[0];
        const auto& rr = ms.longFront[s].h[3];
        const int pkL = detail::findDirectPeak (ll);
        const int pkR = detail::findDirectPeak (rr);
        if (s == 0) { pkLRef = pkL; pkRRef = pkR; }

        const double tL = detail::findSubsamplePeak (ll, pkL);
        const double tR = detail::findSubsamplePeak (rr, pkR);
        lagUsSum += (tR - tL) / fs * 1.0e6;

        auto bandEnergy = [&] (const std::vector<float>& h, int a, int b)
        {
            const int i0 = std::max (0, a), i1 = std::min ((int) h.size(), b);
            double e = 0.0;
            for (int i = i0; i < i1; ++i) e += (double) h[(size_t) i] * (double) h[(size_t) i];
            return e;
        };
        const double eDirL = bandEnergy (ll, pkL - preDir, pkL + postDir);
        const double eDirR = bandEnergy (rr, pkR - preDir, pkR + postDir);
        const double eRevL = bandEnergy (ll, pkL + postDir, pkL + postRev);
        const double eRevR = bandEnergy (rr, pkR + postDir, pkR + postRev);
        lvlDiffSum += 10.0 * std::log10 ((eDirR + 1e-30) / (eDirL + 1e-30));
        drrLSum    += 10.0 * std::log10 ((eDirL + 1e-30) / (eRevL + 1e-30));
        drrRSum    += 10.0 * std::log10 ((eDirR + 1e-30) / (eRevR + 1e-30));

        // Hilbert band-limited (500 Hz - 10 kHz) analytic envelope aligned to each sweep's direct peak
        const auto eL = detail::hilbertBandEnvelope (ll, fs, 500.0, 10000.0);
        const auto eR = detail::hilbertBandEnvelope (rr, fs, 500.0, 10000.0);
        double maxL = 1e-12, maxR = 1e-12;
        for (int i = std::max (0, pkL - preDir); i < std::min ((int) eL.size(), pkL + preDir); ++i)
            maxL = std::max (maxL, (double) eL[(size_t) i]);
        for (int i = std::max (0, pkR - preDir); i < std::min ((int) eR.size(), pkR + preDir); ++i)
            maxR = std::max (maxR, (double) eR[(size_t) i]);
        for (int off = 0; off < (int) nTaps; ++off)
        {
            if (pkL + off < (int) eL.size()) envLAccum[(size_t) off] += ((double) eL[(size_t) (pkL + off)] / maxL) * ((double) eL[(size_t) (pkL + off)] / maxL);
            if (pkR + off < (int) eR.size()) envRAccum[(size_t) off] += ((double) eR[(size_t) (pkR + off)] / maxR) * ((double) eR[(size_t) (pkR + off)] / maxR);
        }
    }
    const double invS = 1.0 / (double) nSweeps;
    rep.lrArrivalLagUs = (float) (lagUsSum * invS);
    const double sinAng = std::max (0.15, std::sin ((double) rep.speakerHalfAngleDeg * kPi / 180.0));
    // Positive lagUs = R arrives later = head shifted LEFT (-xCm); negative lagUs = head shifted RIGHT (+xCm)
    rep.lrSeatOffsetCm = (float) (-rep.lrArrivalLagUs * 0.0343 / (2.0 * sinAng));
    rep.lrLevelDiffDb  = (float) (lvlDiffSum * invS);
    rep.drrLeftDb      = (float) (drrLSum * invS);
    rep.drrRightDb     = (float) (drrRSum * invS);
    rep.drrAsymDb      = rep.drrRightDb - rep.drrLeftDb;
    rep.hasSeatOffset  = std::abs (rep.lrSeatOffsetCm) >= 1.5f;

    // 2) Downsample normalized ETC to 0.2 ms bins (0..25.0 ms) for crisp UI plotting
    std::vector<float> envLDb (nTaps, -60.0f), envRDb (nTaps, -60.0f);
    for (size_t off = 0; off < nTaps; ++off)
    {
        envLDb[off] = (float) std::max (-60.0, 10.0 * std::log10 (envLAccum[off] * invS + 1e-12));
        envRDb[off] = (float) std::max (-60.0, 10.0 * std::log10 (envRAccum[off] * invS + 1e-12));
    }
    for (int b = 0; b < Report::kEtcBins; ++b)
    {
        const int i0 = std::max (0, (int) std::floor ((double) b * Report::kEtcStepMs * 1e-3 * fs));
        const int i1 = std::min ((int) nTaps, std::max (i0 + 1, (int) std::ceil ((double) (b + 1) * Report::kEtcStepMs * 1e-3 * fs)));
        float mL = -60.0f, mR = -60.0f;
        for (int i = i0; i < i1; ++i)
        {
            mL = std::max (mL, envLDb[(size_t) i]);
            mR = std::max (mR, envRDb[(size_t) i]);
        }
        rep.etcLeftDb[(size_t) b]  = mL;
        rep.etcRightDb[(size_t) b] = mR;
    }

    // 3) Discrete early reflector detection (0.65..35.0 ms, min separation 0.70 ms, threshold > -21 dB)
    const int iMin = std::max (1, (int) std::lround (0.65e-3 * fs));
    const int iMax = std::min ((int) nTaps - 2, (int) std::lround (35.0e-3 * fs));
    const int sepSmp = std::max (4, (int) std::lround (0.70e-3 * fs));
    const int halfMatch = std::max (2, (int) std::lround (0.28e-3 * fs));

    struct Cand { int off; float peakDb; float lDb; float rDb; };
    std::vector<Cand> cands;
    for (int i = iMin; i <= iMax; ++i)
    {
        const float v = std::max (envLDb[(size_t) i], envRDb[(size_t) i]);
        if (v < -21.0f) continue;
        // Local maximum check over +-0.22 ms
        const int r = std::max (2, (int) std::lround (0.22e-3 * fs));
        bool isMax = true;
        for (int j = std::max (iMin, i - r); j <= std::min (iMax, i + r); ++j)
            if (j != i && std::max (envLDb[(size_t) j], envRDb[(size_t) j]) > v) { isMax = false; break; }
        if (! isMax) continue;
        float lPeak = -60.0f, rPeak = -60.0f;
        for (int j = std::max (iMin, i - halfMatch); j <= std::min (iMax, i + halfMatch); ++j)
        {
            lPeak = std::max (lPeak, envLDb[(size_t) j]);
            rPeak = std::max (rPeak, envRDb[(size_t) j]);
        }
        cands.push_back ({ i, v, lPeak, rPeak });
    }
    std::sort (cands.begin(), cands.end(), [] (const Cand& a, const Cand& b) { return a.peakDb > b.peakDb; });
    std::vector<int> takenOffs;
    for (const auto& c : cands)
    {
        if (rep.reflections.size() >= 6) break;
        bool tooClose = false;
        for (int prev : takenOffs)
            if (std::abs (c.off - prev) < sepSmp) { tooClose = true; break; }
        if (tooClose) continue;
        takenOffs.push_back (c.off);

        Reflection rf;
        rf.delayMs = (float) ((double) c.off / fs * 1.0e3);
        rf.pathCm  = rf.delayMs * 34.3f;
        rf.relDb   = c.peakDb;
        rf.leftDb  = c.lDb;
        rf.rightDb = c.rDb;
        rf.side    = (c.lDb > c.rDb + 3.0f) ? -1 : (c.rDb > c.lDb + 3.0f) ? +1 : 0;
        if (rf.delayMs < 1.9f && rf.side == 0)       rf.category = 0;   // desk / monitor
        else if (rf.delayMs < 2.6f && rf.side != 0)  rf.category = 1;   // near-side reflector
        else if (rf.delayMs < 4.8f && rf.side == 0)  rf.category = 2;   // floor / ceiling 1st reflection
        else if (rf.delayMs < 12.0f)                 rf.category = 3;   // side wall / furniture
        else                                         rf.category = 4;   // rear wall / back reflection
        rep.reflections.push_back (rf);
    }
    for (int idx = 0; idx < (int) rep.reflections.size(); ++idx)
    {
        const auto& rf = rep.reflections[(size_t) idx];
        if (rep.strongestAsymIdx < 0 && (rf.side != 0 || rf.category == 3) && rf.delayMs <= 12.0f)
            rep.strongestAsymIdx = idx;
        if (rep.strongestSymIdx < 0 && rf.side == 0 && rf.delayMs <= 5.5f)
            rep.strongestSymIdx = idx;
    }
    // Fallback if all strong early reflections are symmetric or asymmetric
    if (rep.strongestAsymIdx < 0 && ! rep.reflections.empty())
    {
        for (int idx = 0; idx < (int) rep.reflections.size(); ++idx)
            if (idx != rep.strongestSymIdx && rep.reflections[(size_t) idx].delayMs <= 14.0f)
                { rep.strongestAsymIdx = idx; break; }
    }
    rep.hasSideReflector = rep.strongestAsymIdx >= 0;
    rep.hasSymReflector  = rep.strongestSymIdx >= 0;

    // 4) Low-frequency room modes (30 - 320 Hz): prominence over 1-octave smoothed local response
    {
        constexpr int Nm = 16384;
        const int Hm = Nm / 2 + 1;
        const double binHz = fs / (double) Nm;
        std::vector<double> magDb ((size_t) Hm, -60.0);
        std::vector<double> powAcc ((size_t) Hm, 0.0);
        for (size_t s = 0; s < nSweeps; ++s)
        {
            for (int q : { 0, 3 })
            {
                std::vector<cd> X ((size_t) Nm, 0.0);
                const auto& ir = ms.longFront[s].h[(size_t) q];
                const int pk = (q == 0) ? pkLRef : pkRRef;
                const int st = std::max (0, pk - preDir);
                const int en = std::min ((int) ir.size(), pk + postRev);
                for (int i = st; i < en && (i - st) < Nm; ++i) X[(size_t) (i - st)] = (double) ir[(size_t) i];
                fft (X, false);
                for (int k = 0; k < Hm; ++k) powAcc[(size_t) k] += std::norm (X[(size_t) k]);
            }
        }
        for (int k = 0; k < Hm; ++k) magDb[(size_t) k] = 10.0 * std::log10 (powAcc[(size_t) k] / double (nSweeps * 2) + 1e-30);
        std::vector<double> trend = magDb;
        octaveMean (trend, 1.0);
        const int kLo = std::max (2, (int) std::ceil (30.0 / binHz));
        const int kHi = std::min (Hm - 3, (int) std::floor (320.0 / binHz));
        struct MCand { float hz; float ex; };
        std::vector<MCand> mc;
        for (int k = kLo; k <= kHi; ++k)
        {
            const double ex = magDb[(size_t) k] - trend[(size_t) k];
            if (ex < 2.8) continue;
            if (magDb[(size_t) k] >= magDb[(size_t) (k - 1)] && magDb[(size_t) k] >= magDb[(size_t) (k + 1)])
                mc.push_back ({ (float) ((double) k * binHz), (float) ex });
        }
        std::sort (mc.begin(), mc.end(), [] (const MCand& a, const MCand& b) { return a.ex > b.ex; });
        for (const auto& c : mc)
        {
            if (rep.modes.size() >= 3) break;
            bool close = false;
            for (const auto& prev : rep.modes)
                if (std::abs (std::log2 (c.hz / std::max (prev.freqHz, 1.0f))) < 0.25f) { close = true; break; }
            if (! close)
                rep.modes.push_back ({ c.hz, c.ex });
        }
    }

    // 5) Multi-day room drift vs room-history.bin (when historical sittings are attached)
    if (! ms.historyLongFront.empty())
    {
        rep.historySittings = (int) std::max<size_t> (1, ms.historyLongFront.size() / std::max<size_t> (1, ms.longFront.size()));
        const auto spCur = windowedFrontSpectra (ms.longFront, fs, 8192, 40.0);
        const auto spHis = windowedFrontSpectra (ms.historyLongFront, fs, 8192, 40.0);
        const double binHz = fs / 8192.0;
        double simSum = 0.0; int simCnt = 0;
        double eCurEarly = 0.0, eHisEarly = 0.0;
        for (const auto& a : spCur)
            for (const auto& b : spHis)
            {
                cd dot (0.0); double na = 0.0, nb = 0.0;
                for (int k = 1; k <= 4096; ++k)
                {
                    const double fk = (double) k * binHz;
                    if (fk < 250.0 || fk > 800.0) continue;
                    for (int q = 0; q < 4; ++q)
                    {
                        dot += a[(size_t) q][(size_t) k] * std::conj (b[(size_t) q][(size_t) k]);
                        na  += std::norm (a[(size_t) q][(size_t) k]);
                        nb  += std::norm (b[(size_t) q][(size_t) k]);
                    }
                }
                if (na > 1e-18 && nb > 1e-18)
                {
                    simSum += std::abs (dot) / std::sqrt (na * nb);
                    ++simCnt;
                }
            }
        rep.historySimPct = simCnt > 0 ? (float) std::clamp (100.0 * simSum / (double) simCnt, 0.0, 100.0) : 100.0f;

        auto meanEarlyRel = [&] (const std::vector<FrontResponses>& v)
        {
            double acc = 0.0; int cnt = 0;
            const int d0 = (int) std::lround (1.0e-3 * fs), d1 = (int) std::lround (40.0e-3 * fs);
            for (const auto& fr : v)
                for (int q : { 0, 3 })
                {
                    const int pk = detail::findDirectPeak (fr.h[(size_t) q]);
                    double eDir = 0.0, eEar = 0.0;
                    for (int i = std::max (0, pk - preDir); i < std::min ((int) fr.h[(size_t) q].size(), pk + d0); ++i)
                        eDir += (double) fr.h[(size_t) q][(size_t) i] * (double) fr.h[(size_t) q][(size_t) i];
                    for (int i = std::max (0, pk + d0); i < std::min ((int) fr.h[(size_t) q].size(), pk + d1); ++i)
                        eEar += (double) fr.h[(size_t) q][(size_t) i] * (double) fr.h[(size_t) q][(size_t) i];
                    acc += 10.0 * std::log10 ((eEar + 1e-30) / (eDir + 1e-30));
                    ++cnt;
                }
            return cnt > 0 ? acc / (double) cnt : 0.0;
        };
        eCurEarly = meanEarlyRel (ms.longFront);
        eHisEarly = meanEarlyRel (ms.historyLongFront);
        rep.historyDriftDb = (float) (eCurEarly - eHisEarly);
    }

    // 6) 8-state What-If Counterfactual Simulator (actual 150 ms IRs + cross-sweep 2x2 XTC)
    detail::evalCrossSweepXtc (ms.longFront, fs, rep.baseSepCoreDb, rep.baseSepHiDb);
    const double absorbGain = std::pow (10.0, -10.0 / 20.0);   // -10 dB acoustic absorption
    for (int mask = 1; mask < 8; ++mask)
    {
        auto mod = ms.longFront;
        for (auto& fr : mod)
        {
            const int pkL = detail::findDirectPeak (fr.h[0]);
            const int pkR = detail::findDirectPeak (fr.h[3]);
            if ((mask & 1) != 0 && rep.strongestAsymIdx >= 0)
            {
                const auto& rf = rep.reflections[(size_t) rep.strongestAsymIdx];
                if (rf.side <= 0)
                {
                    detail::attenuateReflectionWindow (fr.h[0], pkL, fs, rf.delayMs, absorbGain);
                    detail::attenuateReflectionWindow (fr.h[1], pkL, fs, rf.delayMs, absorbGain);
                }
                if (rf.side >= 0)
                {
                    detail::attenuateReflectionWindow (fr.h[2], pkR, fs, rf.delayMs, absorbGain);
                    detail::attenuateReflectionWindow (fr.h[3], pkR, fs, rf.delayMs, absorbGain);
                }
            }
            if ((mask & 2) != 0 && rep.strongestSymIdx >= 0)
            {
                const auto& rf = rep.reflections[(size_t) rep.strongestSymIdx];
                detail::attenuateReflectionWindow (fr.h[0], pkL, fs, rf.delayMs, absorbGain);
                detail::attenuateReflectionWindow (fr.h[1], pkL, fs, rf.delayMs, absorbGain);
                detail::attenuateReflectionWindow (fr.h[2], pkR, fs, rf.delayMs, absorbGain);
                detail::attenuateReflectionWindow (fr.h[3], pkR, fs, rf.delayMs, absorbGain);
            }
            if ((mask & 4) != 0 && rep.hasSeatOffset)
            {
                // Shift R speaker arrival to match L speaker + match direct level
                const double shiftSmp = -(double) rep.lrArrivalLagUs * 1.0e-6 * fs;
                const float  lvlScale = (float) std::pow (10.0, -(double) rep.lrLevelDiffDb / 20.0);
                detail::fractionalShiftInPlace (fr.h[2], shiftSmp);
                detail::fractionalShiftInPlace (fr.h[3], shiftSmp);
                for (float& x : fr.h[2]) x *= lvlScale;
                for (float& x : fr.h[3]) x *= lvlScale;
            }
        }
        float cDb = rep.baseSepCoreDb, hDb = rep.baseSepHiDb;
        detail::evalCrossSweepXtc (mod, fs, cDb, hDb);
        rep.simCoreGainDb[(size_t) mask] = cDb - rep.baseSepCoreDb;
        rep.simHiGainDb[(size_t) mask]   = hDb - rep.baseSepHiDb;
    }

    // 7) Overall room acoustic readiness score for XTC (0..100)
    const float drrMean = 0.5f * (rep.drrLeftDb + rep.drrRightDb);
    const float drrPts  = std::clamp ((drrMean + 2.0f) / 12.0f, 0.0f, 1.0f) * 45.0f;
    const float symPts  = std::clamp (1.0f - (std::abs (rep.drrAsymDb) / 5.0f + std::abs (rep.lrSeatOffsetCm) / 12.0f) * 0.5f, 0.0f, 1.0f) * 25.0f;
    const float reflDb  = rep.reflections.empty() ? -24.0f : rep.reflections[0].relDb;
    const float reflPts = std::clamp ((-reflDb - 4.0f) / 16.0f, 0.0f, 1.0f) * 20.0f;
    const float modePen = rep.modes.empty() ? 0.0f : std::clamp ((rep.modes[0].excessDb - 3.0f) / 10.0f, 0.0f, 1.0f);
    const float modePts = (1.0f - modePen) * 10.0f;
    rep.roomScore = std::clamp ((int) std::lround (drrPts + symPts + reflPts + modePts), 10, 100);
    return rep;
}
} // namespace xtc::xray
