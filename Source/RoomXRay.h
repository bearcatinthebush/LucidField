// LucidField — Room Acoustic X-Ray & Counterfactual Improvement Simulator (header-only, JUCE-free).
//
// Extracts real room acoustics directly from the user's already-measured 150 ms in-ear impulse responses
// (MeasuredSet::longFront + optional room-history.bin) with zero extra measurements or room dimensions:
//   - GCC-PHAT (300 - 4000 Hz) direct arrival lag & seat lateral offset (LL vs RR)
//   - Mic/subwoofer-EQ-invariant 11-band 1/3-octave (400 - 4000 Hz) DRR, Early ratio, Contralateral early ratio
//     and causal 4th-order Butterworth Schroeder T15 decay time (380 - 4200 Hz) with pre-direct noise subtraction
//   - 4-channel (LL, RR, LR, RL) coherent Hilbert analytic ETC (0..25 ms, 400 - 6000 Hz) & discrete reflector map
//   - Low-frequency standing-wave room modes (30 - 250 Hz prominence + late ringing excess) and continuous
//     octave-weighted bass roughness (35 - 230 Hz) & L/R bass asymmetry (45 - 220 Hz)
//   - Multi-day room drift vs rolling room-history.bin (250 - 800 Hz complex correlation & EQ-invariant early drift)
//   - 8-state physical what-if improvement simulator with constrained contralateral direct-peak protection
//   - Calibrated 5-pillar Room Score (0..100): Direct (26) + Early (24) + Symmetry (18) + Bass (16) + XTC (16).
//   - For the screen only (no part of the score): decay time in three bands, where a reflection may come from in cm, and the
//     state of the room kept in a small file to compare with later (LucidField-room-baseline.bin).
#pragma once

#include "XtcDesign.h"
#include "HeadTrackBridge.h"
#include "RoomEqEngine.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace xtc::xray
{
struct Reflection
{
    float delayMs   = 0.0f;    // ms after direct sound (0.8..35.0 ms)
    float pathCm    = 0.0f;    // extra path length = delayMs * 34.3
    float relDb     = -60.0f;  // strongest ipsilateral side relative to direct peak (<= 0 dB)
    float leftDb    = -60.0f;  // LL reflection level (dB rel direct)
    float rightDb   = -60.0f;  // RR reflection level (dB rel direct)
    float contraDb  = -60.0f;  // strongest contralateral (LR/RL) reflection level rel ipsi direct (dB)
    float coherence = 1.0f;    // inter-sweep phase coherence across sweeps (0..1)
    int   side      = 0;       // -1 = Left stronger (>3 dB), 0 = Symmetric, +1 = Right stronger (>3 dB)
    int   category  = 0;       // 0=desk/monitor, 1=near-side, 2=front surface, ceiling or floor, 3=side-wall, 4=rear-wall

    // Where one flat surface would have to be to give this delay (first-order mirror image of the loudspeaker). An estimate
    bool  hasGeom       = false;
    int   geomKind      = 0;      // 1 = side wall, 2 = both side walls, 3 = level surface (desk, ceiling, floor), 4 = wall behind the head
    float wallDistCm    = 0.0f;   // from the middle to the wall
    float spkWallGapCm  = 0.0f;   // from the loudspeaker to the wall
    float hitForwardCm  = 0.0f;   // the point of reflection, in front of the ears
    float planeOffsetCm = 0.0f;   // above or below the line from ear to tweeter
    float rearDistCm    = 0.0f;   // from the head to the wall behind it
};

struct RoomMode
{
    float freqHz   = 0.0f;     // 30..250 Hz
    float excessDb = 0.0f;     // prominence over 1-octave local smooth (dB)
    float ringDb   = 0.0f;     // late (35-142 ms) vs early (0-35 ms) modal decay excess over trend (dB)
};

struct Report
{
    bool   valid               = false;
    double sampleRate          = 48000.0;
    float  speakerHalfAngleDeg = 25.9f;
    float  speakerDistCm       = 200.0f;

    float  lrArrivalLagUs      = 0.0f;   // positive = R speaker arrives later (seat slightly left)
    float  lrSeatOffsetCm      = 0.0f;   // estimated lateral seat offset (+right, -left)
    float  lrLevelDiffDb       = 0.0f;   // RR direct level - LL direct level (400-3200 Hz, dB)

    float  drrLeftDb           = 0.0f;   // 11-band 1/3-oct equalized DRR (400-4000 Hz, dB)
    float  drrRightDb          = 0.0f;
    float  drrLowMidDb         = 0.0f;   // 400-1000 Hz equalized DRR (warmth / early-wall clarity, dB)
    float  drrMidHiDb          = 0.0f;   // 1000-4000 Hz equalized DRR (vocal / XTC-core clarity, dB)
    float  drrAsymDb           = 0.0f;   // drrRightDb - drrLeftDb (+ = right more open, left more reflective)
    float  edtMs               = 0.0f;   // ISO 3382 Lundeby tail-compensated LS Schroeder T15 decay time (ms)
    float  t15LowMs            = 0.0f;   // decay time T15 of 125-350 Hz (ms); the three are for the screen, the score uses edtMs
    float  t15MidMs            = 0.0f;   // 350-1000 Hz, where XTC does most
    float  t15HighMs           = 0.0f;   // 1000-4000 Hz
    float  earlyRatioDb        = -20.0f; // 1.5-20 ms ipsilateral early-to-direct energy ratio (dB)
    float  contraEarlyDb       = -20.0f; // 1.2-20 ms contralateral early-to-ipsi-direct ratio (dB)
    float  bassRoughDb         = 0.0f;   // 35-230 Hz octave-weighted continuous modal roughness (dB)
    float  bassLrAsymDb        = 0.0f;   // 45-220 Hz octave-weighted L/R bass asymmetry (dB)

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
    float  historyDriftDb      = 0.0f;   // EQ-invariant early-reflection energy change vs archive (dB)
    float  historyBassDiffDb   = 0.0f;   // 32-180 Hz bass-state RMS difference vs archive (dB)

    // v1.9.4 3D Room-EQ Readiness Diagnostics (from XTCE spatial room-acoustics map + 150-400 Hz above-ART band)
    int    spatialRoomPoses    = 0;      // count of 3D room-acoustics anchors in XTCE (1 = front-only, >=3 = 3D map ready)
    float  aboveArtRoughDb     = 0.0f;   // 150-400 Hz Front modal/SBIR RMS roughness above Dirac ART (<150 Hz) ceiling (dB)
    float  spatialDriftLoDb    = 0.0f;   // 32-150 Hz worst off-center pose RMS deviation vs Front target (dB)
    float  spatialDriftHiDb    = 0.0f;   // 150-400 Hz worst off-center pose RMS deviation vs Front target (dB, e.g. Desk surge)

    // 8-state what-if counterfactual simulator (bit 0 = side absorb, bit 1 = ceiling/desk, bit 2 = seat center)
    float  baseSepCoreDb       = 0.0f;   // 250-1000 Hz cross-sweep XTC separation (positive dB)
    float  baseSepHiDb         = 0.0f;   // 1.0-4.5 kHz separation (positive dB); XTC works on it up to 1.56 kHz only
    std::array<float, 8> simCoreGainDb {};
    std::array<float, 8> simHiGainDb   {};
    bool   hasSideReflector    = false;
    bool   hasSymReflector     = false;
    bool   hasSeatOffset       = false;

    // 5-pillar calibrated score breakdown (sum clamped to 10..100)
    int    scoreDrr            = 0;      // 0..26 (Direct clarity: DRR_eq 19 + T15 7)
    int    scoreEarly          = 0;      // 0..24 (Early & contra cleanness: ipsi 12 + contra 12)
    int    scoreSym            = 0;      // 0..18 (L/R symmetry & seating)
    int    scoreBass           = 0;      // 0..16 (Continuous bass smoothness 8 + L/R bass balance 8)
    int    scoreXtc            = 0;      // 0..16 (Achievable cross-sweep XTC: core 11 + hi 5)
    int    roomScore           = 0;      // 10..100 overall acoustic readiness score for XTC
};

namespace detail
{
inline int findDirectPeak (const std::vector<float>& h, double fs = 48000.0) noexcept
{
    if (h.empty()) return 0;
    float mx = 0.0f;
    int idx = 0;
    for (size_t i = 0; i < h.size(); ++i)
    {
        const float a = std::abs (h[i]);
        if (a > mx) { mx = a; idx = (int) i; }
    }
    if (mx <= 0.0f) return 0;
    // ISO 3382 leading-edge direct-arrival lobe (>= 50% of global max within 1.5 ms before global max):
    // prevents jumping +0.25 ms onto the 2nd ear-canal resonance peak when its amplitude slightly exceeds lobe 1.
    const float thr = 0.50f * mx;
    const int lookback = std::max (1, (int) std::lround (1.5e-3 * std::max (8000.0, fs)));
    const int i0 = std::max (1, idx - lookback);
    for (int i = i0; i < idx; ++i)
    {
        const float a = std::abs (h[(size_t) i]);
        if (a >= thr && a >= std::abs (h[(size_t) (i - 1)]) && a >= std::abs (h[(size_t) (i + 1)]))
            return i;
    }
    return idx;
}

// Physical ITD-bounded contralateral direct-arrival peak finder:
// head shadow can make a +3..6 ms room reflection louder than the contralateral direct sound;
// searching strictly inside [pkIpsi + 0.04 ms, pkIpsi + 0.85 ms] guarantees the true direct wave is found.
inline int findContraDirectPeak (const std::vector<float>& hContra, int pkIpsi, double fs = 48000.0) noexcept
{
    if (hContra.empty()) return 0;
    const double safeFs = std::max (8000.0, fs);
    const int n = (int) hContra.size();
    const int lo = std::clamp (pkIpsi + (int) std::lround (0.04e-3 * safeFs), 0, n - 1);
    const int hi = std::clamp (pkIpsi + (int) std::lround (0.85e-3 * safeFs), lo, n - 1);
    float mx = 0.0f;
    int idx = lo;
    for (int i = lo; i <= hi; ++i)
    {
        const float a = std::abs (hContra[(size_t) i]);
        if (a > mx) { mx = a; idx = i; }
    }
    if (mx <= 0.0f)
        return std::min (pkIpsi + (int) std::lround (0.25e-3 * safeFs), n - 1);
    const float thr = 0.50f * mx;
    const int i0 = std::max (lo + 1, idx - std::max (1, (int) std::lround (0.35e-3 * safeFs)));
    for (int i = i0; i < idx; ++i)
    {
        const float a = std::abs (hContra[(size_t) i]);
        if (a >= thr && a >= std::abs (hContra[(size_t) (i - 1)]) && a >= std::abs (hContra[(size_t) (i + 1)]))
            return i;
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

// Band-limited (300 - 4000 Hz) GCC-PHAT arrival time difference (b relative to a, in microseconds).
// Immune to single-sample ear-canal resonance peak jitter and earbud insertion high-frequency tilt.
inline double gccPhatLagUs (const std::vector<float>& a, int pka, const std::vector<float>& b, int pkb,
                            double fs, int maxLagSmp = 0)
{
    if (a.empty() || b.empty()) return 0.0;
    const int effMaxLag = maxLagSmp > 0 ? maxLagSmp : std::max (48, (int) std::lround (1.0e-3 * fs));
    int Nc = 2048;
    while (Nc < std::max (effMaxLag * 4, (int) std::lround (5.0e-3 * fs)) && Nc < 16384) Nc <<= 1;
    std::vector<cd> A ((size_t) Nc, 0.0), B ((size_t) Nc, 0.0);
    const int pre = (int) std::lround (1.0e-3 * fs);
    const int len = std::max (32, std::min (Nc, (int) std::lround (3.5e-3 * fs)));
    for (int i = 0; i < len; ++i)
    {
        const double w = 0.5 - 0.5 * std::cos (2.0 * kPi * (double) i / (double) (len - 1));
        const int ia = pka - pre + i;
        const int ib = pkb - pre + i;
        if (ia >= 0 && ia < (int) a.size()) A[(size_t) i] = (double) a[(size_t) ia] * w;
        if (ib >= 0 && ib < (int) b.size()) B[(size_t) i] = (double) b[(size_t) ib] * w;
    }
    fft (A, false);
    fft (B, false);
    for (int k = 0; k < Nc; ++k)
    {
        const int kk = (k <= Nc / 2) ? k : (Nc - k);
        const double fk = (double) kk * fs / (double) Nc;
        const double w = octaveRamp (fk, 250.0, 380.0) * (1.0 - octaveRamp (fk, 3800.0, 5200.0));
        const cd cross = B[(size_t) k] * std::conj (A[(size_t) k]);
        A[(size_t) k] = cross / (std::abs (cross) + 1e-12) * w;
    }
    fft (A, true);
    int best = 0;
    double bestV = -1.0e18;
    const int lim = std::min (effMaxLag, Nc / 4);
    for (int lag = -lim; lag <= lim; ++lag)
    {
        const double v = A[(size_t) ((lag + Nc) % Nc)].real();
        if (v > bestV) { bestV = v; best = lag; }
    }
    const double y0 = A[(size_t) ((best - 1 + Nc) % Nc)].real();
    const double y1 = A[(size_t) ((best + Nc) % Nc)].real();
    const double y2 = A[(size_t) ((best + 1 + Nc) % Nc)].real();
    const double den = y0 - 2.0 * y1 + y2;
    const double frac = std::abs (den) > 1e-12 ? std::clamp (0.5 * (y0 - y2) / den, -0.5, 0.5) : 0.0;
    return ((double) (pkb - pka) + (double) best + frac) / fs * 1.0e6;
}

inline std::vector<cd> hilbertAnalyticBand (const std::vector<float>& h, double fs, double loHz, double hiHz)
{
    size_t N = 2048;
    while (N < h.size() * 2 && N < 131072) N <<= 1;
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
            w = 1.0 - octaveRamp (f, hiHz, std::min (0.48 * fs, hiHz * 1.40));
        X[k] *= (2.0 * w);   // analytic signal (double positive frequencies, zero negative frequencies)
    }
    fft (X, true);
    X.resize (h.size());
    return X;
}

inline std::vector<float> hilbertBandEnvelope (const std::vector<float>& h, double fs, double loHz, double hiHz)
{
    const auto z = hilbertAnalyticBand (h, fs, loHz, hiHz);
    std::vector<float> env (z.size(), 0.0f);
    for (size_t i = 0; i < z.size(); ++i)
        env[i] = (float) std::abs (z[i]);
    return env;
}

inline void fractionalShiftInPlace (std::vector<float>& h, double shiftSmp)
{
    if (h.empty() || std::abs (shiftSmp) < 1e-4) return;
    size_t N = 1024;
    while (N < h.size() * 2 && N < (size_t) (1u << 20)) N <<= 1;
    const size_t copyN = std::min (h.size(), N);
    std::vector<cd> X (N, 0.0);
    for (size_t i = 0; i < copyN; ++i) X[i] = (double) h[i];
    fft (X, false);
    const double c = -2.0 * kPi * shiftSmp / (double) N;
    for (size_t k = 1; k < N / 2; ++k)
    {
        const cd ph = std::polar (1.0, c * (double) k);
        X[k] *= ph;
        X[N - k] = std::conj (X[k]);
    }
    fft (X, true);
    for (size_t i = 0; i < copyN; ++i) h[i] = (float) X[i].real();
}

struct Biquad
{
    double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0, z1 = 0.0, z2 = 0.0;

    void setHP (double fc, double fs) noexcept
    {
        const double w = 2.0 * kPi * fc / fs, c = std::cos (w), s = std::sin (w);
        const double al = s / 1.4142135623730951, a0 = 1.0 + al;
        b0 = (1.0 + c) * 0.5 / a0; b1 = -(1.0 + c) / a0; b2 = b0;
        a1 = -2.0 * c / a0; a2 = (1.0 - al) / a0;
        z1 = z2 = 0.0;
    }

    void setLP (double fc, double fs) noexcept
    {
        const double w = 2.0 * kPi * fc / fs, c = std::cos (w), s = std::sin (w);
        const double al = s / 1.4142135623730951, a0 = 1.0 + al;
        b0 = (1.0 - c) * 0.5 / a0; b1 = (1.0 - c) / a0; b2 = b0;
        a1 = -2.0 * c / a0; a2 = (1.0 - al) / a0;
        z1 = z2 = 0.0;
    }

    double tick (double x) noexcept
    {
        const double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

struct BandAcoustics
{
    double drrEqDb      = 0.0;
    double drrLowMidDb  = 0.0;
    double drrMidHiDb   = 0.0;
    double earlyRatioDb = -20.0;
    double edtMs        = 120.0;
    double dirLevelDb   = 0.0;
    double t15Ms[3]     = { 20.0, 20.0, 20.0 };     // 125-350, 350-1000, 1000-4000 Hz (only when asked for)
};

// Decay time (T15, ms) of one band. The 2nd-order band-pass runs backwards in time (ISO 3382-1), so that its own ringing falls
// before the direct sound instead of lengthening the tail; what the 125 ms window cuts off is added from the slope of the late
// part (Lundeby). Xnoi, N, noiseNorm: spectrum of the quiet stretch before the direct sound, as in analyzeChannelBandAcoustics.
inline double computeBandT15Reversed (const std::vector<float>& h, int pk, double fs, double fLo, double fHi,
                                      const std::vector<cd>& Xnoi, size_t N, double noiseNorm)
{
    constexpr double kShortest = 20.0;
    const int size = (int) h.size();
    if (pk < 0 || pk >= size || ! (fs > 0.0)) return kShortest;
    int len = std::min (size - pk, (int) std::lround (125.0e-3 * fs));
    if (len < 64) return kShortest;

    Biquad hp, lp;
    hp.setHP (fLo, fs);
    lp.setLP (fHi, fs);
    std::vector<double> p ((size_t) len, 0.0);
    double noise = 0.0;
    if (noiseNorm > 0.0 && N > 2)
    {
        const double binHz = fs / (double) N;
        const int k0 = std::max (1, (int) std::floor (fLo / binHz));
        const int k1 = std::min ((int) (N / 2) - 1, (int) std::ceil (fHi / binHz));
        double sum = 0.0;
        for (int k = k0; k <= k1; ++k) sum += std::norm (Xnoi[(size_t) k]);
        noise = 2.0 * sum / (double) N * noiseNorm;
    }
    double total = 0.0, peak = 0.0;
    for (int i = size - 1; i >= pk; --i)
    {
        const double v = lp.tick (hp.tick ((double) h[(size_t) i]));
        if (i - pk >= len) continue;
        const double e = std::max (0.0, v * v - noise);
        p[(size_t) (i - pk)] = e;
        total += e;
        peak = std::max (peak, e);
    }

    // Slope of the late part from 22 ms on, in steps of 6 ms, down to the noise
    double tail = 0.0;
    {
        const int bin = std::max (16, (int) std::lround (0.012 * fs)), step = std::max (8, bin / 2);
        const double floorPow = std::max ({ 1.0e-18, 3.0 * noise, 1.0e-7 * peak });
        std::vector<double> x, y;
        for (int s0 = std::min (len, (int) std::lround (0.022 * fs)); s0 + bin <= len; s0 += step)
        {
            double m = 0.0;
            for (int i = 0; i < bin; ++i) m += p[(size_t) (s0 + i)];
            m /= (double) bin;
            if (m <= floorPow) break;
            x.push_back (((double) s0 + 0.5 * (double) bin) / fs);
            y.push_back (10.0 * std::log10 (m));
        }
        if (x.size() >= 4)
        {
            double mx = 0.0, my = 0.0, sxx = 0.0, sxy = 0.0;
            for (size_t i = 0; i < x.size(); ++i) { mx += x[i]; my += y[i]; }
            mx /= (double) x.size();
            my /= (double) x.size();
            for (size_t i = 0; i < x.size(); ++i) { sxx += (x[i] - mx) * (x[i] - mx); sxy += (x[i] - mx) * (y[i] - my); }
            const double slope = sxx > 1.0e-12 ? sxy / sxx : 0.0;      // dB per second
            if (slope < -6.0 && slope > -600.0)
            {
                const double atEnd = std::pow (10.0, (my + slope * ((double) len / fs - mx)) / 10.0);
                const double rest  = atEnd / (-slope * std::log (10.0) / 10.0) * fs;
                if (std::isfinite (rest) && rest > 0.0) tail = std::min (rest, 4.0 * total);
            }
        }
    }

    // Backward sum, then a straight line through -5 .. -20 dB of it (less where the response ends earlier)
    std::vector<double> d ((size_t) len, 0.0);
    double run = tail;
    for (int i = len - 1; i >= 0; --i) { run += p[(size_t) i]; d[(size_t) i] = run; }
    const double e0 = std::max (d[0], 1.0e-30);
    for (auto& v : d) v = 10.0 * std::log10 (std::max (v, 1.0e-30) / e0);
    const double dEnd = d[(size_t) (len - 1)];
    double hi = dEnd > -7.5 ? -3.0 : -5.0, lo = std::max (-20.0, dEnd + 2.0);
    if (hi - lo < 6.0 && dEnd < -6.0) { hi = -2.0; lo = std::max (-15.0, dEnd + 1.5); }
    double mt = 0.0, md = 0.0, stt = 0.0, stdb = 0.0;
    int cnt = 0;
    for (int i = 0; i < len; ++i)
        if (d[(size_t) i] <= hi && d[(size_t) i] >= lo) { mt += (double) i / fs; md += d[(size_t) i]; ++cnt; }
    if (cnt < 16) return kShortest;
    mt /= (double) cnt;
    md /= (double) cnt;
    for (int i = 0; i < len; ++i)
        if (d[(size_t) i] <= hi && d[(size_t) i] >= lo)
        {
            const double dt = (double) i / fs - mt;
            stt  += dt * dt;
            stdb += dt * (d[(size_t) i] - md);
        }
    const double slope = stt > 1.0e-12 ? stdb / stt : 0.0;
    if (! (slope < -10.0)) return kShortest;
    return std::clamp (-60.0 / slope * 1000.0, kShortest, 2000.0);
}

// Fills in where the surface would be. D = loudspeaker to head, half the angle between the loudspeakers; the reflected way is
// longer than D by pathCm. Leaves hasGeom false where the delay fits no such surface.
inline void computeEllipseGeometry (Reflection& rf, float speakerDistCm, float speakerHalfAngleDeg) noexcept
{
    rf.hasGeom = false;
    rf.geomKind = 0;
    rf.wallDistCm = rf.spkWallGapCm = rf.hitForwardCm = rf.planeOffsetCm = rf.rearDistCm = 0.0f;
    const double D = speakerDistCm, a = (double) speakerHalfAngleDeg * kPi / 180.0;
    const double xs = D * std::sin (a), zs = D * std::cos (a), L = D + (double) rf.pathCm;
    if (! std::isfinite (xs) || ! std::isfinite (zs) || ! std::isfinite (L) || D <= 0.0 || xs <= 0.0 || zs <= 0.0) return;

    if (rf.category == 1 || rf.category == 3)
    {
        if (L <= zs + 1.0) return;
        const double W = 0.5 * (xs + std::sqrt (L * L - zs * zs)), gap = W - xs;
        if (gap < 3.0 || 2.0 * W - xs <= 1.0) return;
        rf.geomKind     = rf.side != 0 ? 1 : 2;
        rf.wallDistCm   = (float) W;
        rf.spkWallGapCm = (float) gap;
        rf.hitForwardCm = (float) (zs * W / (2.0 * W - xs));
    }
    else if (rf.category == 0 || rf.category == 2)
    {
        if (L <= D + 0.5) return;
        rf.geomKind      = 3;
        rf.planeOffsetCm = (float) (0.5 * std::sqrt (L * L - D * D));
        rf.hitForwardCm  = (float) (0.5 * zs);
    }
    else if (rf.category == 4)
    {
        if (L <= xs + 1.0) return;
        const double B = 0.5 * (std::sqrt (L * L - xs * xs) - zs);
        if (B < 5.0) return;
        rf.geomKind   = 4;
        rf.rearDistCm = (float) B;
    }
    rf.hasGeom = rf.geomKind != 0;
}

// Time-domain partition FIRST -> FFT -> 11-band 1/3-octave (400 - 4000 Hz) ratio with raw pre-direct noise
// subtraction: cancels speaker/subwoofer/earbud-insertion EQ identically in every band with zero filter pre-ringing,
// while causal 4th-order Butterworth Schroeder backward integration yields accurate T15 decay time (ms).
inline BandAcoustics analyzeChannelBandAcoustics (const std::vector<float>& h, int pk, double fs, bool wantBandDecay = false)
{
    BandAcoustics out;
    if (h.empty()) return out;
    size_t N = 4096;
    while (N < h.size() * 2 && N < 131072) N <<= 1;
    const double binHz = fs / (double) N;

    const int preDir   = (int) std::lround (0.50e-3 * fs);
    const int dirEnd   = (int) std::lround (1.50e-3 * fs);   // direct wavefront + ear-canal resonance (<1.50 ms); >=1.68 ms is room/desk reflection
    const int earStart = (int) std::lround (1.20e-3 * fs);
    const int fadeSmp  = std::max (4, (int) std::lround (0.35e-3 * fs));
    const int earEnd   = (int) std::lround (20.0e-3 * fs);
    const int revEnd   = std::min ((int) h.size() - pk, (int) std::lround (125.0e-3 * fs));
    const int tailTap  = std::max (8, (int) std::lround (10.0e-3 * fs));

    std::vector<cd> Xdir (N, 0.0), XdirShort (N, 0.0), Xear (N, 0.0), Xrev (N, 0.0), Xnoi (N, 0.0);
    // Skip windowIR's initial 1.5 ms cosine fade-in when measuring the pre-direct noise floor so noise isn't underestimated
    const int nEnd = std::max (0, pk - (int) std::lround (0.80e-3 * fs));
    int nStart = (int) std::lround (1.50e-3 * fs);
    if (nEnd - nStart < 16) nStart = 0;
    const int nLen = std::max (0, nEnd - nStart);
    if (nLen >= 16)
    {
        for (int i = 0; i < nLen; ++i)
        {
            const double wn = 0.5 - 0.5 * std::cos (2.0 * kPi * (double) i / (double) (nLen - 1));
            Xnoi[(size_t) i] = (double) h[(size_t) (nStart + i)] * wn;
        }
        fft (Xnoi, false);
    }

    int dirEff = 0, dirShEff = 0, earEff = 0, revEff = 0;
    const int iStart = std::max (0, pk - preDir);
    const int iEnd   = std::min ((int) h.size(), pk + revEnd);
    for (int i = iStart; i < iEnd; ++i)
    {
        const int off = i - pk;
        auto rampDown = [off] (int center, int width)
        {
            const int c0 = center - width / 2;
            const int c1 = c0 + width;
            if (off <= c0) return 1.0;
            if (off >= c1) return 0.0;
            return 0.5 + 0.5 * std::cos (kPi * (double) (off - c0) / (double) width);
        };
        const double wPre = (off < -preDir + fadeSmp / 2)
                          ? (0.5 - 0.5 * std::cos (kPi * std::clamp ((double) (off + preDir) / std::max (1.0, 0.5 * (double) fadeSmp), 0.0, 1.0)))
                          : 1.0;
        const double wDir   = wPre * rampDown (dirEnd, fadeSmp);
        const double wDirSh = wPre * rampDown (earStart, fadeSmp);
        double wRev = (off < dirEnd - fadeSmp / 2) ? 0.0 : (1.0 - rampDown (dirEnd, fadeSmp));
        if (off > revEnd - tailTap)
            wRev *= 0.5 + 0.5 * std::cos (kPi * std::clamp ((double) (off - (revEnd - tailTap)) / (double) tailTap, 0.0, 1.0));
        double wEar = (off < earStart - fadeSmp / 2) ? 0.0 : (1.0 - rampDown (earStart, fadeSmp));
        if (off > earEnd)
            wEar = 0.0;
        else if (off > earEnd - fadeSmp * 2)
            wEar *= 0.5 + 0.5 * std::cos (kPi * (double) (off - (earEnd - fadeSmp * 2)) / (double) (fadeSmp * 2));

        const double v = (double) h[(size_t) i];
        const size_t idx = (size_t) (i - iStart);
        Xdir[idx]      = v * wDir;
        XdirShort[idx] = v * wDirSh;
        Xear[idx]      = v * wEar;
        Xrev[idx]      = v * wRev;
        if (wDir > 0.5)   ++dirEff;
        if (wDirSh > 0.5) ++dirShEff;
        if (wEar > 0.5)   ++earEff;
        if (wRev > 0.5)   ++revEff;
    }
    fft (Xdir, false);
    fft (XdirShort, false);
    fft (Xear, false);
    fft (Xrev, false);

    const double noiseNorm = nLen >= 16 ? (1.0 / (0.375 * (double) nLen)) : 0.0;
    static constexpr double kBands[11] = { 400.0, 500.0, 630.0, 800.0, 1000.0, 1250.0, 1600.0, 2000.0, 2500.0, 3150.0, 4000.0 };
    double sumDrr = 0.0, sumDrrLo = 0.0, sumDrrHi = 0.0, sumEarly = 0.0, sumDirPwr = 0.0;
    int cntLo = 0, cntHi = 0;
    for (int b = 0; b < 11; ++b)
    {
        const double fc = kBands[b];
        const int k0 = std::max (1, (int) std::floor ((fc / 1.122462) / binHz));
        const int k1 = std::min ((int) (N / 2) - 1, (int) std::ceil ((fc * 1.122462) / binHz));
        double eD = 0.0, eDs = 0.0, eE = 0.0, eR = 0.0, eN = 0.0;
        for (int k = k0; k <= k1; ++k)
        {
            eD  += std::norm (Xdir[(size_t) k]);
            eDs += std::norm (XdirShort[(size_t) k]);
            eE  += std::norm (Xear[(size_t) k]);
            eR  += std::norm (Xrev[(size_t) k]);
            if (noiseNorm > 0.0)
                eN += std::norm (Xnoi[(size_t) k]) * noiseNorm;
        }
        const double dC  = std::max (1e-24, eD  - std::min (0.25 * eD,  eN * (double) dirEff));
        const double dsC = std::max (1e-24, eDs - std::min (0.25 * eDs, eN * (double) dirShEff));
        const double eC  = std::max (1e-24, eE  - std::min (0.50 * eE,  eN * (double) earEff));
        const double rC  = std::max (1e-24, eR  - std::min (0.70 * eR,  eN * (double) revEff));
        const double drrB = std::clamp (10.0 * std::log10 (dC / rC), -12.0, 24.0);
        sumDrr   += drrB;
        if (fc <= 1000.0) { sumDrrLo += drrB; ++cntLo; }
        if (fc >= 1000.0) { sumDrrHi += drrB; ++cntHi; }
        sumEarly += std::clamp (10.0 * std::log10 (eC / dsC), -30.0, 12.0);
        if (fc <= 3200.0)
            sumDirPwr += dC / (double) std::max (1, k1 - k0 + 1);
    }
    out.drrEqDb      = sumDrr / 11.0;
    out.drrLowMidDb  = cntLo > 0 ? (sumDrrLo / (double) cntLo) : out.drrEqDb;
    out.drrMidHiDb   = cntHi > 0 ? (sumDrrHi / (double) cntHi) : out.drrEqDb;
    out.earlyRatioDb = sumEarly / 11.0;
    out.dirLevelDb   = 10.0 * std::log10 (sumDirPwr + 1e-30);

    // Causal 4th-order Butterworth bandpass (380 - 4200 Hz) + ISO 3382 Lundeby tail-compensated
    // least-squares Schroeder T15 decay time (eliminates 150 ms truncation bias on >350 ms rooms!).
    Biquad hp1, hp2, lp1, lp2;
    hp1.setHP (380.0, fs); hp2.setHP (380.0, fs);
    lp1.setLP (4200.0, fs); lp2.setLP (4200.0, fs);
    std::vector<double> bp (h.size(), 0.0);
    for (size_t i = 0; i < h.size(); ++i)
        bp[i] = lp2.tick (lp1.tick (hp2.tick (hp1.tick ((double) h[i]))));

    // Estimate in-band (380-4200 Hz) noise power spectrally from Xnoi (immune to causal Butterworth startup transients)
    double noiseBp = 0.0;
    if (noiseNorm > 0.0)
    {
        const int kb0 = std::max (1, (int) std::floor (380.0 / binHz));
        const int kb1 = std::min ((int) (N / 2) - 1, (int) std::ceil (4200.0 / binHz));
        double sumN = 0.0;
        for (int k = kb0; k <= kb1; ++k)
            sumN += std::norm (Xnoi[(size_t) k]);
        noiseBp = (2.0 * sumN / (double) N) * noiseNorm;
    }
    const int edtLen = std::max (1, revEnd);
    std::vector<double> pClean ((size_t) edtLen, 0.0);
    double totalClean = 0.0, peakClean = 0.0;
    for (int off = 0; off < edtLen; ++off)
    {
        const double v = bp[(size_t) (pk + off)];
        const double p = std::max (0.0, v * v - noiseBp);
        pClean[(size_t) off] = p;
        totalClean += p;
        if (p > peakClean) peakClean = p;
    }

    // Estimate late exponential tail decay (20..125 ms in overlapping 10 ms bins) for Lundeby truncation compensation
    double tailEnergy = 0.0;
    const int bSmp   = std::max (16, (int) std::lround (0.010 * fs));
    const int bStep  = std::max (8, bSmp / 2);
    const int bStart = std::min (edtLen, (int) std::lround (0.020 * fs));
    const double floorThr = std::max ({ 1.0e-18, noiseBp * 3.0, peakClean * 1.0e-7 });
    std::vector<double> lx, ly;
    for (int s0 = bStart; s0 + bSmp <= edtLen; s0 += bStep)
    {
        double pm = 0.0;
        for (int i = 0; i < bSmp; ++i) pm += pClean[(size_t) (s0 + i)];
        pm /= (double) bSmp;
        if (pm <= floorThr)
            break;   // reached noise floor or anechoic silence: stop before plateau biases slope
        lx.push_back (((double) s0 + 0.5 * (double) bSmp) / fs);
        ly.push_back (10.0 * std::log10 (pm));
    }
    if (lx.size() >= 4)
    {
        double mx = 0.0, my = 0.0;
        for (size_t i = 0; i < lx.size(); ++i) { mx += lx[i]; my += ly[i]; }
        mx /= (double) lx.size();
        my /= (double) lx.size();
        double sxx = 0.0, sxy = 0.0;
        for (size_t i = 0; i < lx.size(); ++i)
        {
            const double dx = lx[i] - mx;
            sxx += dx * dx;
            sxy += dx * (ly[i] - my);
        }
        if (sxx > 1.0e-12)
        {
            const double mDbPerSec = sxy / sxx;
            const double aDb       = my - mDbPerSec * mx;
            if (mDbPerSec < -6.0 && mDbPerSec > -600.0)
            {
                const double tEnd  = (double) edtLen / fs;
                const double pEnd  = std::pow (10.0, (aDb + mDbPerSec * tEnd) / 10.0);
                const double alpha = -mDbPerSec * std::log (10.0) / 10.0;
                const double rawTail = (pEnd / std::max (alpha, 1.0e-6)) * fs;
                if (std::isfinite (rawTail) && rawTail > 0.0)
                    tailEnergy = std::min (rawTail, totalClean * 4.0);
            }
        }
    }

    std::vector<double> edc ((size_t) edtLen, 0.0);
    double run = tailEnergy;
    for (int off = edtLen - 1; off >= 0; --off)
    {
        run += pClean[(size_t) off];
        edc[(size_t) off] = run;
    }
    const double e0   = std::max (edc[0], 1e-30);
    const double dEnd = 10.0 * std::log10 (std::max (edc[(size_t) (edtLen - 1)], 1e-30) / e0);
    const double hiDb = (dEnd > -7.5) ? -3.0 : -5.0;
    const double loDb = std::max (-20.0, dEnd + 2.0);

    // ISO 3382 least-squares linear regression over [loDb, hiDb]
    double sumT = 0.0, sumD = 0.0, sumTT = 0.0, sumTD = 0.0;
    int fitCnt = 0;
    int iA = -1, iB = -1;
    for (int off = 0; off < edtLen; ++off)
    {
        const double d = 10.0 * std::log10 (std::max (edc[(size_t) off], 1e-30) / e0);
        if (iA < 0 && d <= -5.0)  iA = off;
        if (iB < 0 && d <= -20.0) iB = off;
        if (d <= hiDb && d >= loDb)
        {
            const double t = (double) off / fs;
            sumT  += t;
            sumD  += d;
            sumTT += t * t;
            sumTD += t * d;
            ++fitCnt;
        }
    }
    bool lsOk = false;
    if (fitCnt >= 16)
    {
        const double denom = (double) fitCnt * sumTT - sumT * sumT;
        if (denom > 1.0e-12)
        {
            const double slopeDbPerSec = ((double) fitCnt * sumTD - sumT * sumD) / denom;
            if (slopeDbPerSec < -10.0)
            {
                out.edtMs = std::clamp (-60.0 / slopeDbPerSec * 1000.0, 20.0, 2000.0);
                lsOk = true;
            }
        }
    }
    if (! lsOk)
    {
        if (iA >= 0 && iB > iA)
            out.edtMs = std::clamp (((double) (iB - iA) / fs * 1000.0) * (60.0 / 15.0), 20.0, 2000.0);
        else if (iA >= 0 && edtLen > iA + 16)
        {
            const int iEnd2 = std::max (iA + 1, edtLen - tailTap);
            const double dEnd2 = 10.0 * std::log10 (std::max (edc[(size_t) iEnd2], 1e-30) / e0);
            out.edtMs = std::clamp (((double) (iEnd2 - iA) / fs * 1000.0) * (60.0 / std::max (1.0, -5.0 - dEnd2)), 20.0, 2000.0);
        }
        else
            out.edtMs = 20.0;
    }
    if (wantBandDecay)
    {
        static constexpr double kEdges[4] = { 125.0, 350.0, 1000.0, 4000.0 };
        for (int b = 0; b < 3; ++b)
            out.t15Ms[b] = computeBandT15Reversed (h, pk, fs, kEdges[b], kEdges[b + 1], Xnoi, N, noiseNorm);
    }
    return out;
}

inline double contraEarlyRelIpsiDb (const std::vector<float>& hIpsi, int pkIpsi,
                                    const std::vector<float>& hContra, int pkContra, double fs)
{
    if (hIpsi.empty() || hContra.empty()) return -30.0;
    size_t N = 4096;
    while (N < hIpsi.size() * 2 && N < 131072) N <<= 1;
    const double binHz = fs / (double) N;
    const int preDir  = (int) std::lround (0.50e-3 * fs);
    const int dirEnd  = (int) std::lround (1.50e-3 * fs);
    const int fadeSmp = std::max (4, (int) std::lround (0.35e-3 * fs));
    const int cStart  = (int) std::lround (1.20e-3 * fs);
    const int earEnd  = (int) std::lround (20.0e-3 * fs);

    std::vector<cd> Xdir (N, 0.0), Xctr (N, 0.0);
    for (int off = -preDir; off <= dirEnd + fadeSmp; ++off)
    {
        const int i = pkIpsi + off;
        if (i < 0 || i >= (int) hIpsi.size()) continue;
        const int c0 = dirEnd - fadeSmp / 2;
        const int c1 = c0 + fadeSmp;
        const double w = off >= c1 ? 0.0 : off > c0 ? (0.5 + 0.5 * std::cos (kPi * (double) (off - c0) / (double) fadeSmp)) : 1.0;
        Xdir[(size_t) (off + preDir)] = (double) hIpsi[(size_t) i] * w;
    }
    for (int off = cStart; off <= earEnd; ++off)
    {
        const int i = pkContra + off;
        if (i < 0 || i >= (int) hContra.size()) continue;
        double w = 1.0;
        if (off < cStart + fadeSmp)
            w *= 0.5 - 0.5 * std::cos (kPi * (double) (off - cStart) / (double) fadeSmp);
        if (off > earEnd - fadeSmp * 2)
            w *= 0.5 + 0.5 * std::cos (kPi * (double) (off - (earEnd - fadeSmp * 2)) / (double) (fadeSmp * 2));
        Xctr[(size_t) (off - cStart)] = (double) hContra[(size_t) i] * w;
    }
    fft (Xdir, false);
    fft (Xctr, false);

    static constexpr double kBands[11] = { 400.0, 500.0, 630.0, 800.0, 1000.0, 1250.0, 1600.0, 2000.0, 2500.0, 3150.0, 4000.0 };
    double sumDb = 0.0;
    for (int b = 0; b < 11; ++b)
    {
        const double fc = kBands[b];
        const int k0 = std::max (1, (int) std::floor ((fc / 1.122462) / binHz));
        const int k1 = std::min ((int) (N / 2) - 1, (int) std::ceil ((fc * 1.122462) / binHz));
        double eI = 0.0, eC = 0.0;
        for (int k = k0; k <= k1; ++k)
        {
            eI += std::norm (Xdir[(size_t) k]);
            eC += std::norm (Xctr[(size_t) k]);
        }
        sumDb += std::clamp (10.0 * std::log10 ((eC + 1e-24) / (eI + 1e-24)), -36.0, 6.0);
    }
    return sumDb / 11.0;
}

inline std::vector<RoomMode> analyzeModes (const std::vector<FrontResponses>& lf, double fs,
                                           double& outBassLrAsymDb, double& outBassRoughDb)
{
    outBassLrAsymDb = 0.0;
    outBassRoughDb  = 0.0;
    if (lf.empty()) return {};

    int scale = 1;
    while (fs > 48000.0 * scale * 1.5 && scale < 4) scale *= 2;
    const int Nm = 32768 * scale;    // 1.465 Hz/bin @ 48 kHz + parabolic sub-bin refinement (< 0.15 Hz!)
    const int Hm = Nm / 2 + 1;
    const double binHz = fs / (double) Nm;
    const int preDir = (int) std::lround (0.5e-3 * fs);
    const int splitS = (int) std::lround (35.0e-3 * fs);
    const int endS   = (int) std::lround (142.0e-3 * fs);
    const int tapS   = std::max (16, (int) std::lround (15.0e-3 * fs));

    std::vector<double> pMid ((size_t) Hm, 0.0), pSt ((size_t) Hm, 0.0);
    std::vector<double> pEar ((size_t) Hm, 0.0), pLat ((size_t) Hm, 0.0);
    std::vector<double> pL   ((size_t) Hm, 0.0), pR   ((size_t) Hm, 0.0);
    for (const auto& fr : lf)
    {
        const int pk0 = findDirectPeak (fr.h[0], fs);
        const int pk3 = findDirectPeak (fr.h[3], fs);
        const int stC = std::max (0, std::min (pk0, pk3) - preDir);
        const int enC = std::min ({ (int) fr.h[0].size(), (int) fr.h[1].size(),
                                    (int) fr.h[2].size(), (int) fr.h[3].size(),
                                    std::max (pk0, pk3) + endS });
        const int spC = std::min (enC, std::max (pk0, pk3) + splitS);

        auto fft4 = [&] (int a, int b) -> std::array<std::vector<cd>, 4>
        {
            std::array<std::vector<cd>, 4> S;
            const int segLen = std::min (Nm, std::max (0, b - a));
            const int tap = std::min (tapS, segLen / 4);
            for (int q = 0; q < 4; ++q)
            {
                const auto& ir = fr.h[(size_t) q];
                std::vector<cd> X ((size_t) Nm, 0.0);
                const int nUse = std::min (segLen, std::max (0, (int) ir.size() - a));
                for (int i = 0; i < nUse; ++i)
                {
                    double w = 1.0;
                    if (tap > 0 && i >= nUse - tap)
                        w = 0.5 + 0.5 * std::cos (kPi * (double) (i - (nUse - tap)) / (double) tap);
                    if (a > stC && tap > 0 && i < tap)
                        w *= 0.5 - 0.5 * std::cos (kPi * (double) i / (double) tap);
                    X[(size_t) i] = (double) ir[(size_t) (a + i)] * w;
                }
                fft (X, false);
                X.resize ((size_t) Hm);
                S[(size_t) q] = std::move (X);
            }
            return S;
        };

        const auto sTot = fft4 (stC, enC);
        const auto sEar = fft4 (stC, spC);
        const auto sLat = fft4 (spC, enC);
        for (int k = 0; k < Hm; ++k)
        {
            const cd mLT = sTot[0][(size_t) k] + sTot[2][(size_t) k];
            const cd mRT = sTot[1][(size_t) k] + sTot[3][(size_t) k];
            const double midT = 0.5 * (std::norm (mLT) + std::norm (mRT));
            const double lT   = std::norm (sTot[0][(size_t) k]);
            const double rT   = std::norm (sTot[3][(size_t) k]);
            pMid[(size_t) k] += midT;
            pSt[(size_t) k]  += 0.5 * (lT + rT);
            pL[(size_t) k]   += lT;
            pR[(size_t) k]   += rT;

            const cd mLE = sEar[0][(size_t) k] + sEar[2][(size_t) k];
            const cd mRE = sEar[1][(size_t) k] + sEar[3][(size_t) k];
            const cd mLL = sLat[0][(size_t) k] + sLat[2][(size_t) k];
            const cd mRL = sLat[1][(size_t) k] + sLat[3][(size_t) k];
            pEar[(size_t) k] += 0.36 * (std::norm (mLE) + std::norm (mRE))
                              + 0.14 * (std::norm (sEar[0][(size_t) k]) + std::norm (sEar[3][(size_t) k]));
            pLat[(size_t) k] += 0.36 * (std::norm (mLL) + std::norm (mRL))
                              + 0.14 * (std::norm (sLat[0][(size_t) k]) + std::norm (sLat[3][(size_t) k]));
        }
    }

    const double invN = 1.0 / (double) lf.size();
    std::vector<double> magDb ((size_t) Hm, -60.0), ringRatioDb ((size_t) Hm, -20.0);
    for (int k = 0; k < Hm; ++k)
    {
        // Match real stereo bass excitation & RoomEqEngine (0.72 coherent Mono L+R + 0.28 Stereo LL/RR)
        const double pComb = (0.72 * (0.25 * pMid[(size_t) k]) + 0.28 * pSt[(size_t) k]) * invN;
        magDb[(size_t) k]       = 10.0 * std::log10 (pComb + 1e-30);
        ringRatioDb[(size_t) k] = 10.0 * std::log10 ((pLat[(size_t) k] + 1e-30) / (pEar[(size_t) k] + 1e-30));
    }
    // Unified 3-pass IRLS robust local-linear baseline (>= 22 Hz): zero slope bias on +9 dB Dirac ART
    // house curves and zero peak/null pull!
    const auto trend     = robustLogLinearBaseline (magDb,       binHz, 22.0, 520.0, 0.65);
    const auto ringTrend = robustLogLinearBaseline (ringRatioDb, binHz, 22.0, 520.0, 0.65);

    // Continuous octave-weighted (1/k) bass roughness (35-230 Hz) and L/R asymmetry (45-220 Hz, DC-offset removed)
    const int kB0 = std::max (2, (int) std::ceil (35.0 / binHz));
    const int kB1 = std::min (Hm - 2, (int) std::floor (230.0 / binHz));
    double wSum = 0.0, roughAcc = 0.0, signedSum = 0.0, wLrSum = 0.0;
    for (int k = kB0; k <= kB1; ++k)
    {
        const double wk = 1.0 / (double) k;
        const double ex = magDb[(size_t) k] - trend[(size_t) k];
        const double rg = std::max (0.0, ringRatioDb[(size_t) k] - ringTrend[(size_t) k]);
        const double dev = std::max (0.0, ex) * (1.0 + 0.08 * rg) + 0.35 * std::max (0.0, -ex);
        roughAcc += wk * dev * dev;
        wSum     += wk;
        const double fk = (double) k * binHz;
        if (fk >= 45.0 && fk <= 220.0)
        {
            signedSum += wk * 10.0 * std::log10 ((pL[(size_t) k] + 1e-30) / (pR[(size_t) k] + 1e-30));
            wLrSum    += wk;
        }
    }
    outBassRoughDb = std::sqrt (roughAcc / std::max (1e-9, wSum));
    const double offDb = signedSum / std::max (1e-9, wLrSum);
    double lrAcc = 0.0;
    for (int k = kB0; k <= kB1; ++k)
    {
        const double fk = (double) k * binHz;
        if (fk < 45.0 || fk > 220.0) continue;
        const double wk = 1.0 / (double) k;
        const double d = 10.0 * std::log10 ((pL[(size_t) k] + 1e-30) / (pR[(size_t) k] + 1e-30)) - offDb;
        lrAcc += wk * d * d;
    }
    outBassLrAsymDb = std::sqrt (lrAcc / std::max (1e-9, wLrSum));

    const int kLo = std::max (2, (int) std::ceil (30.0 / binHz));
    const int kHi = std::min (Hm - 3, (int) std::floor (250.0 / binHz));
    std::vector<RoomMode> mc;
    for (int k = kLo; k <= kHi; ++k)
    {
        const double y0 = magDb[(size_t) (k - 1)];
        const double y1 = magDb[(size_t) k];
        const double y2 = magDb[(size_t) (k + 1)];
        if (! (y1 >= y0 && y1 >= y2)) continue;
        // Parabolic sub-bin interpolation for < 0.15 Hz modal frequency accuracy
        const double den = y0 - 2.0 * y1 + y2;
        const double frac = std::abs (den) > 1.0e-12 ? std::clamp (0.5 * (y0 - y2) / den, -0.5, 0.5) : 0.0;
        const double pkDb = y1 - 0.25 * (y0 - y2) * frac;
        const double trInterp = (frac >= 0.0)
                              ? (trend[(size_t) k] * (1.0 - frac) + trend[(size_t) (k + 1)] * frac)
                              : (trend[(size_t) k] * (1.0 + frac) + trend[(size_t) (k - 1)] * (-frac));
        const double ex = pkDb - trInterp;
        const double rg = ringRatioDb[(size_t) k] - ringTrend[(size_t) k];
        if (ex < 2.8) continue;
        mc.push_back ({ (float) (((double) k + frac) * binHz), (float) ex, (float) rg });
    }
    std::sort (mc.begin(), mc.end(), [] (const RoomMode& a, const RoomMode& b)
    {
        return (a.excessDb + 0.20f * std::max (0.0f, a.ringDb)) > (b.excessDb + 0.20f * std::max (0.0f, b.ringDb));
    });
    std::vector<RoomMode> modes;
    for (const auto& c : mc)
    {
        if (modes.size() >= 3) break;
        bool close = false;
        for (const auto& prev : modes)
            if (std::abs (std::log2 (c.freqHz / std::max (prev.freqHz, 1.0f))) < 0.25f) { close = true; break; }
        if (! close)
            modes.push_back (c);
    }
    return modes;
}

// Legacy fixed-offset reflection window attenuator (kept for unit-test compatibility)
inline void attenuateReflectionWindow (std::vector<float>& h, int directPk, double fs, double delayMs, double gainLin)
{
    if (h.empty() || delayMs < 0.4) return;
    size_t N = 1024;
    while (N < h.size() * 2 && N < (size_t) (1u << 20)) N <<= 1;
    const size_t copyN = std::min (h.size(), N);
    std::vector<cd> X (N, 0.0);
    for (size_t i = 0; i < copyN; ++i) X[i] = (double) h[i];
    fft (X, false);
    const double binHz = fs / (double) N;
    X[0] = 0.0;
    for (size_t k = 1; k < N / 2; ++k)
    {
        const double wHi = octaveRamp ((double) k * binHz, 320.0, 640.0);
        X[k] *= wHi;
        X[N - k] = std::conj (X[k]);
    }
    fft (X, true);

    const double t0 = (double) directPk + (delayMs - 0.35) * 1e-3 * fs;
    const double t1 = (double) directPk + (delayMs + 1.10) * 1e-3 * fs;
    const double fade = 0.25 * 1e-3 * fs;
    const int iStart = std::max (directPk + (int) std::lround (0.55e-3 * fs), (int) std::floor (t0 - fade));
    const int iEnd   = std::min ((int) copyN - 1, (int) std::ceil (t1 + fade));
    for (int i = iStart; i <= iEnd; ++i)
    {
        double w = 1.0;
        if ((double) i < t0)
            w = 0.5 - 0.5 * std::cos (kPi * std::clamp (((double) i - (t0 - fade)) / std::max (fade, 1.0), 0.0, 1.0));
        else if ((double) i > t1)
            w = 0.5 + 0.5 * std::cos (kPi * std::clamp (((double) i - t1) / std::max (fade, 1.0), 0.0, 1.0));
        const double hiOrig = X[(size_t) i].real();
        const double loOrig = (double) h[(size_t) i] - hiOrig;
        h[(size_t) i] = (float) (loOrig + hiOrig * (1.0 - w * (1.0 - gainLin)));
    }
}

// Smart 4-channel porous-absorber simulator: locates the reflection arrival peak near refIpsiPk + delayMs
// while strictly protecting the channel's direct HRTF & ear-canal tail (directPk + 1.20 ms guard).
inline void attenuateReflectionSmart (std::vector<float>& h, int directPk, int refIpsiPk, double fs,
                                      double delayMs, double gainLin)
{
    if (h.empty() || delayMs < 0.4) return;
    size_t N = 1024;
    while (N < h.size() * 2 && N < (size_t) (1u << 20)) N <<= 1;
    const size_t copyN = std::min (h.size(), N);
    std::vector<cd> X (N, 0.0);
    for (size_t i = 0; i < copyN; ++i) X[i] = (double) h[i];
    fft (X, false);
    const double binHz = fs / (double) N;
    X[0] = 0.0;
    for (size_t k = 1; k < N / 2; ++k)
    {
        const double wHi = octaveRamp ((double) k * binHz, 220.0, 480.0);
        X[k] *= wHi;
        X[N - k] = std::conj (X[k]);
    }
    fft (X, true);

    const int nomCenter = refIpsiPk + (int) std::lround (delayMs * 1e-3 * fs);
    const int guardSmp  = directPk  + (int) std::lround (1.20e-3 * fs);
    const int sLo = std::max (guardSmp, nomCenter - (int) std::lround (0.45e-3 * fs));
    const int sHi = std::min ((int) copyN - 1, nomCenter + (int) std::lround (0.65e-3 * fs));
    if (sLo >= sHi) return;

    int bestAt = std::clamp (nomCenter, sLo, sHi);
    double bestA = 0.0;
    for (int i = sLo; i <= sHi; ++i)
    {
        const double a = std::abs (X[(size_t) i].real());
        if (a > bestA) { bestA = a; bestAt = i; }
    }
    const double t0   = (double) bestAt - 0.40e-3 * fs;
    const double t1   = (double) bestAt + 1.05e-3 * fs;
    const double fade = 0.25e-3 * fs;
    const int iStart = std::max (guardSmp, (int) std::floor (t0 - fade));
    const int iEnd   = std::min ((int) copyN - 1, (int) std::ceil (t1 + fade));
    for (int i = iStart; i <= iEnd; ++i)
    {
        double w = 1.0;
        if ((double) i < t0)
            w = 0.5 - 0.5 * std::cos (kPi * std::clamp (((double) i - (t0 - fade)) / std::max (fade, 1.0), 0.0, 1.0));
        else if ((double) i > t1)
            w = 0.5 + 0.5 * std::cos (kPi * std::clamp (((double) i - t1) / std::max (fade, 1.0), 0.0, 1.0));
        const double hiOrig = X[(size_t) i].real();
        const double loOrig = (double) h[(size_t) i] - hiOrig;
        h[(size_t) i] = (float) (loOrig + hiOrig * (1.0 - w * (1.0 - gainLin)));
    }
}

inline FrontResponses shiftReflectionTail (const FrontResponses& src, double fs,
                                           double diffLatUs, double diffDepthUs = 0.0)
{
    FrontResponses out = src;
    if (std::abs (diffLatUs) < 1e-3 && std::abs (diffDepthUs) < 1e-3) return out;
    const int guard = (int) std::lround (0.75e-3 * fs);
    const int fade  = std::max (4, (int) std::lround (0.35e-3 * fs));
    const int pk0 = findDirectPeak (out.h[0], fs);
    const int pk3 = findDirectPeak (out.h[3], fs);
    const int pks[4] = { pk0, findContraDirectPeak (out.h[1], pk0, fs),
                         findContraDirectPeak (out.h[2], pk3, fs), pk3 };
    for (int q = 0; q < 4; ++q)
    {
        auto& h = out.h[(size_t) q];
        if (h.empty()) continue;
        const int pk = pks[q];
        const int i0 = std::min ((int) h.size(), pk + guard);
        const int i1 = std::min ((int) h.size(), i0 + fade);
        std::vector<float> dir (h.size(), 0.0f), tail (h.size(), 0.0f);
        for (int i = 0; i < (int) h.size(); ++i)
        {
            const double wt = (i < i0) ? 0.0 : (i >= i1) ? 1.0
                            : (0.5 - 0.5 * std::cos (kPi * (double) (i - i0) / (double) std::max (1, i1 - i0)));
            dir[(size_t) i]  = (float) ((double) h[(size_t) i] * (1.0 - wt));
            tail[(size_t) i] = (float) ((double) h[(size_t) i] * wt);
        }
        // Lateral head shift moves L-wall vs R-wall reflections oppositely (+-diffLatUs);
        // depth/height seating shift moves reflection tails relative to direct wavefront (+diffDepthUs, opposite ipsi/contra).
        const double latSign = (q < 2) ? +1.0 : -1.0;
        const double earSign = (q == 0 || q == 3) ? +1.0 : -1.0;
        const double shSmp   = (latSign * diffLatUs + earSign * diffDepthUs) * 1.0e-6 * fs;
        fractionalShiftInPlace (tail, shSmp);
        for (size_t i = 0; i < h.size(); ++i)
            h[i] = dir[i] + tail[i];
    }
    return out;
}

// Fast 60 ms cross-sweep 2x2 regularized XTC evaluator with realistic multi-sitting seating perturbation:
// trains regularized (+6/-9 dB capped, symLam = 0.015 matching XtcDesign::fitLong) per-ear side inverse on
// 6 ms direct-weighted plant of sweep A and scores actual crosstalk cancellation across lateral (+-110 us)
// and depth/height (+-110 us) tail-drift poses on sweep B.
inline void evalCrossSweepXtc (const std::vector<FrontResponses>& lf, double fs,
                               float& outCoreDb, float& outHiDb)
{
    outCoreDb = 0.0f;
    outHiDb   = 0.0f;
    if (lf.empty() || lf[0].h[0].empty()) return;

    std::vector<FrontResponses> pair;
    pair.push_back (lf[0]);
    pair.push_back (lf.size() >= 2 ? lf[1] : shiftReflectionTail (lf[0], fs, 45.0, 35.0));

    int N = 8192;
    while (N < (int) std::lround (0.085 * fs) && N < 65536) N <<= 1;
    const int H = N / 2 + 1;
    const double binHz = fs / (double) N;
    const auto spTrain = windowedFrontSpectra (pair, fs, N, 6.0);
    const std::vector<FrontResponses> pairP1 { shiftReflectionTail (pair[0], fs, +110.0,  +85.0),
                                               shiftReflectionTail (pair[1], fs, +110.0,  +85.0) };
    const std::vector<FrontResponses> pairP2 { shiftReflectionTail (pair[0], fs, -110.0,  +85.0),
                                               shiftReflectionTail (pair[1], fs, -110.0,  +85.0) };
    const std::vector<FrontResponses> pairP3 { shiftReflectionTail (pair[0], fs,  +85.0, -110.0),
                                               shiftReflectionTail (pair[1], fs,  +85.0, -110.0) };
    const std::vector<FrontResponses> pairP4 { shiftReflectionTail (pair[0], fs,  -85.0, -110.0),
                                               shiftReflectionTail (pair[1], fs,  -85.0, -110.0) };
    const auto sp1 = windowedFrontSpectra (pairP1, fs, N, 60.0);
    const auto sp2 = windowedFrontSpectra (pairP2, fs, N, 60.0);
    const auto sp3 = windowedFrontSpectra (pairP3, fs, N, 60.0);
    const auto sp4 = windowedFrontSpectra (pairP4, fs, N, 60.0);
    if (spTrain.size() < 2) return;

    const double ceilLin  = std::pow (10.0, 6.0 / 20.0);
    const double floorLin = std::pow (10.0, -9.0 / 20.0);
    const double lam      = 0.04;
    const double symLam   = 0.015;

    double coreSum = 0.0, hiSum = 0.0;
    for (size_t tr = 0; tr < 2; ++tr)
    {
        const size_t te = 1 - tr;
        const auto& A = spTrain[tr];
        std::vector<cd> hLA ((size_t) H, 1.0), hRA ((size_t) H, 1.0);
        for (int k = 1; k < H; ++k)
        {
            const double fk = (double) k * binHz;
            if (fk < 250.0 || fk > 4500.0) continue;
            cd u0, v0, g0, u1, v1, g1;
            earRow (A, 0, (size_t) k, u0, v0, g0);
            earRow (A, 1, (size_t) k, u1, v1, g1);
            const double pScale = std::max (std::norm (u0) + std::norm (v0) + std::norm (u1) + std::norm (v1), 1e-18);
            const double reg  = lam * 0.5 * pScale;
            const double sReg = symLam * 0.5 * pScale;
            const cd a11 = std::norm (u0) + std::norm (u1) + reg + sReg;
            const cd a22 = std::norm (v0) + std::norm (v1) + reg + sReg;
            const cd a12 = std::conj (u0) * v0 + std::conj (u1) * v1 - sReg;
            const cd r1  = std::conj (u0) * g0 + std::conj (u1) * g1 + reg;
            const cd r2  = std::conj (v0) * g0 + std::conj (v1) * g1 + reg;
            const cd det = a11 * a22 - a12 * std::conj (a12);
            cd hL (1.0), hR (1.0);
            if (std::abs (det) > 1e-24)
            {
                hL = (a22 * r1 - a12 * r2) / det;
                hR = (a11 * r2 - std::conj (a12) * r1) / det;
            }
            // Same hand-over as the real side filters (crossToNatural in XtcDesign.h): above it they are 1, the side sound
            // passes as with XTC off, so the forecast must not count any cancellation up there either.
            const double am = belowNaturalTop (fk, kSideNaturalHz);
            auto capH = [am, ceilLin, floorLin] (cd h)
            {
                const double m = std::abs (h);
                if (am <= 0.0 || m < 1e-12) return cd (1.0);
                const double c = std::clamp (m, floorLin, ceilLin);
                if (am >= 1.0) return h * (c / m);
                const cd z = am * (h / m) + (1.0 - am);
                const double zm = std::abs (z), t = std::max (0.0, 1.0 - 4.0 * zm);
                return std::pow (c, am) * (z / std::hypot (zm, 0.12 * t * t));
            };
            hLA[(size_t) k] = capH (hL);
            hRA[(size_t) k] = capH (hR);
        }

        double trCore = 0.0, trHi = 0.0;
        for (const auto* spTe : { &sp1, &sp2, &sp3, &sp4 })
        {
            const auto& B = (*spTe)[te];
            double numCoreL = 0.0, denCoreL = 0.0, numCoreR = 0.0, denCoreR = 0.0;
            double numHiL   = 0.0, denHiL   = 0.0, numHiR   = 0.0, denHiR   = 0.0;
            for (int k = 1; k < H; ++k)
            {
                const double fk = (double) k * binHz;
                if (fk < 250.0 || fk > 4500.0) continue;
                const cd hL = hLA[(size_t) k], hR = hRA[(size_t) k];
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
            trCore += 0.5 * (10.0 * std::log10 ((numCoreL + 1e-30) / (denCoreL + 1e-30))
                           + 10.0 * std::log10 ((numCoreR + 1e-30) / (denCoreR + 1e-30)));
            trHi   += 0.5 * (10.0 * std::log10 ((numHiL + 1e-30) / (denHiL + 1e-30))
                           + 10.0 * std::log10 ((numHiR + 1e-30) / (denHiR + 1e-30)));
        }
        coreSum += 0.25 * trCore;
        hiSum   += 0.25 * trHi;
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
    const int    preDir  = (int) std::lround (0.4e-3 * fs);

    // 1) GCC-PHAT direct arrival lag, 11-band EQ-invariant DRR/Early/T15, contra early ratio & 4-ch coherent ETC
    double lagUsSum = 0.0, lvlDiffSum = 0.0;
    double drrLSum = 0.0, drrRSum = 0.0, drrLoSum = 0.0, drrHiSum = 0.0, earLSum = 0.0, earRSum = 0.0;
    double ctrLSum = 0.0, ctrRSum = 0.0, edtSum = 0.0, t15Sum[3] = {};

    std::vector<double> envLAcc (nTaps, 0.0), envRAcc (nTaps, 0.0);
    std::vector<double> envCLAcc (nTaps, 0.0), envCRAcc (nTaps, 0.0);
    std::vector<cd>     cohLAcc (nTaps, 0.0), cohRAcc (nTaps, 0.0);

    for (size_t s = 0; s < nSweeps; ++s)
    {
        const auto& fr = ms.longFront[s];
        const int pk0 = detail::findDirectPeak (fr.h[0], fs);
        const int pk3 = detail::findDirectPeak (fr.h[3], fs);
        const int pk1 = detail::findContraDirectPeak (fr.h[1], pk0, fs);
        const int pk2 = detail::findContraDirectPeak (fr.h[2], pk3, fs);

        const auto bL = detail::analyzeChannelBandAcoustics (fr.h[0], pk0, fs, true);
        const auto bR = detail::analyzeChannelBandAcoustics (fr.h[3], pk3, fs, true);
        drrLSum    += bL.drrEqDb;
        drrRSum    += bR.drrEqDb;
        drrLoSum   += 0.5 * (bL.drrLowMidDb + bR.drrLowMidDb);
        drrHiSum   += 0.5 * (bL.drrMidHiDb  + bR.drrMidHiDb);
        earLSum    += bL.earlyRatioDb;
        earRSum    += bR.earlyRatioDb;
        edtSum     += 0.5 * (bL.edtMs + bR.edtMs);
        for (int b = 0; b < 3; ++b)
            t15Sum[b] += 0.5 * (bL.t15Ms[b] + bR.t15Ms[b]);
        lvlDiffSum += (bR.dirLevelDb - bL.dirLevelDb);
        lagUsSum   += detail::gccPhatLagUs (fr.h[0], pk0, fr.h[3], pk3, fs);
        ctrLSum    += detail::contraEarlyRelIpsiDb (fr.h[0], pk0, fr.h[1], pk1, fs);
        ctrRSum    += detail::contraEarlyRelIpsiDb (fr.h[3], pk3, fr.h[2], pk2, fs);

        // 400 - 6000 Hz 4-channel analytic envelopes aligned to each speaker's direct wavefront
        const auto z0 = detail::hilbertAnalyticBand (fr.h[0], fs, 400.0, 6000.0);
        const auto z1 = detail::hilbertAnalyticBand (fr.h[1], fs, 400.0, 6000.0);
        const auto z2 = detail::hilbertAnalyticBand (fr.h[2], fs, 400.0, 6000.0);
        const auto z3 = detail::hilbertAnalyticBand (fr.h[3], fs, 400.0, 6000.0);

        double maxL = 1e-12, maxR = 1e-12;
        cd refPhL (1.0, 0.0), refPhR (1.0, 0.0);
        for (int i = std::max (0, pk0 - preDir); i < std::min ((int) z0.size(), pk0 + preDir); ++i)
        {
            const double a = std::abs (z0[(size_t) i]);
            if (a > maxL) { maxL = a; refPhL = std::conj (z0[(size_t) i]) / maxL; }
        }
        for (int i = std::max (0, pk3 - preDir); i < std::min ((int) z3.size(), pk3 + preDir); ++i)
        {
            const double a = std::abs (z3[(size_t) i]);
            if (a > maxR) { maxR = a; refPhR = std::conj (z3[(size_t) i]) / maxR; }
        }
        for (int off = 0; off < (int) nTaps; ++off)
        {
            if (pk0 + off < (int) z0.size())
            {
                const cd v = z0[(size_t) (pk0 + off)] * refPhL / maxL;
                envLAcc[(size_t) off] += std::norm (v);
                cohLAcc[(size_t) off] += v;
            }
            if (pk3 + off < (int) z3.size())
            {
                const cd v = z3[(size_t) (pk3 + off)] * refPhR / maxR;
                envRAcc[(size_t) off] += std::norm (v);
                cohRAcc[(size_t) off] += v;
            }
            if (pk0 + off < (int) z1.size())
            {
                const double a = std::abs (z1[(size_t) (pk0 + off)]) / maxL;
                envCLAcc[(size_t) off] += a * a;
            }
            if (pk3 + off < (int) z2.size())
            {
                const double a = std::abs (z2[(size_t) (pk3 + off)]) / maxR;
                envCRAcc[(size_t) off] += a * a;
            }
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
    rep.drrLowMidDb    = (float) (drrLoSum * invS);
    rep.drrMidHiDb     = (float) (drrHiSum * invS);
    rep.drrAsymDb      = rep.drrRightDb - rep.drrLeftDb;
    rep.edtMs          = (float) (edtSum * invS);
    rep.t15LowMs       = (float) (t15Sum[0] * invS);
    rep.t15MidMs       = (float) (t15Sum[1] * invS);
    rep.t15HighMs      = (float) (t15Sum[2] * invS);
    rep.earlyRatioDb   = (float) (0.5 * (earLSum + earRSum) * invS);
    rep.contraEarlyDb  = (float) (0.5 * (ctrLSum + ctrRSum) * invS);
    rep.hasSeatOffset  = std::abs (rep.lrSeatOffsetCm) >= 1.5f;

    // 2) Downsample normalized ETC to 0.2 ms bins (0..25.0 ms) for crisp UI plotting + inter-sweep coherence
    std::vector<float> envLDb (nTaps, -60.0f), envRDb (nTaps, -60.0f);
    std::vector<float> envCLDb (nTaps, -60.0f), envCRDb (nTaps, -60.0f);
    std::vector<float> cohArr (nTaps, 1.0f);
    for (size_t off = 0; off < nTaps; ++off)
    {
        envLDb[off]  = (float) std::max (-60.0, 10.0 * std::log10 (envLAcc[off] * invS + 1e-12));
        envRDb[off]  = (float) std::max (-60.0, 10.0 * std::log10 (envRAcc[off] * invS + 1e-12));
        envCLDb[off] = (float) std::max (-60.0, 10.0 * std::log10 (envCLAcc[off] * invS + 1e-12));
        envCRDb[off] = (float) std::max (-60.0, 10.0 * std::log10 (envCRAcc[off] * invS + 1e-12));
        const double pTot = envLAcc[off] + envRAcc[off];
        if (nSweeps >= 2 && pTot > 1e-12)
        {
            const double pCoh = (std::norm (cohLAcc[off]) + std::norm (cohRAcc[off])) * invS;
            cohArr[off] = (float) std::clamp (pCoh / pTot, 0.0, 1.0);
        }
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

    // 3) 4-channel coherent discrete early reflector detection (0.80..35.0 ms, sub-sample peak + cross-wall contra match)
    const int iMin       = std::max (1, (int) std::lround (0.80e-3 * fs));
    const int iMax       = std::min ((int) nTaps - 2, (int) std::lround (35.0e-3 * fs));
    const int iContraMin = std::max (iMin, (int) std::lround (1.50e-3 * fs));   // strictly past direct ITD wave (<= 0.85 ms)
    const int sepSmp     = std::max (4, (int) std::lround (0.70e-3 * fs));
    const int halfMatch  = std::max (2, (int) std::lround (0.32e-3 * fs));
    const int halfContra = std::max (halfMatch, (int) std::lround (0.55e-3 * fs));   // covers +-17 cm head acoustic span
    const int rad        = std::max (2, (int) std::lround (0.24e-3 * fs));

    struct Cand { int off; double subOff; float peakDb; float lDb; float rDb; float cDb; float coh; };
    std::vector<Cand> cands;
    for (int i = iMin; i <= iMax; ++i)
    {
        const float v = std::max (envLDb[(size_t) i], envRDb[(size_t) i]);
        if (v < -21.0f) continue;
        // Unclamped on the left so the falling direct-sound tail never falsely triggers at iMin
        bool isMax = true;
        for (int j = std::max (0, i - rad); j <= std::min ((int) nTaps - 1, i + rad); ++j)
            if (j != i && std::max (envLDb[(size_t) j], envRDb[(size_t) j]) > v) { isMax = false; break; }
        if (! isMax) continue;

        // Parabolic sub-sample peak refinement on dominant channel envelope
        double subOff = (double) i;
        if (i > 0 && i + 1 < (int) nTaps)
        {
            const auto& dom = (envLDb[(size_t) i] >= envRDb[(size_t) i]) ? envLDb : envRDb;
            const double y0 = (double) dom[(size_t) (i - 1)];
            const double y1 = (double) dom[(size_t) i];
            const double y2 = (double) dom[(size_t) (i + 1)];
            const double den = y0 - 2.0 * y1 + y2;
            if (std::abs (den) > 1.0e-9)
                subOff = (double) i + std::clamp (0.5 * (y0 - y2) / den, -0.5, 0.5);
        }

        float lPeak = -60.0f, rPeak = -60.0f, cPeak = -60.0f, cohSum = 0.0f;
        int cohCnt = 0;
        for (int j = std::max (iMin, i - halfMatch); j <= std::min (iMax, i + halfMatch); ++j)
        {
            lPeak = std::max (lPeak, envLDb[(size_t) j]);
            rPeak = std::max (rPeak, envRDb[(size_t) j]);
            cohSum += cohArr[(size_t) j];
            ++cohCnt;
        }
        for (int j = std::max (iContraMin, i - halfContra); j <= std::min (iMax, i + halfContra); ++j)
            cPeak = std::max ({ cPeak, envCLDb[(size_t) j], envCRDb[(size_t) j] });

        const float cohMean = cohCnt > 0 ? cohSum / (float) cohCnt : 1.0f;
        if (nSweeps >= 2 && cohMean < 0.25f && v < -12.0f)
            continue;   // reject incoherent transient noise spikes
        cands.push_back ({ i, subOff, v, lPeak, rPeak, cPeak, cohMean });
    }
    std::sort (cands.begin(), cands.end(), [] (const Cand& a, const Cand& b) { return a.peakDb > b.peakDb; });

    // Geometry-aware reflector category cutoffs (1:1 at default 200 cm, adapts smoothly to desktop 90 cm vs living room 300 cm)
    const float gScale   = std::clamp (rep.speakerDistCm / 200.0f, 0.55f, 1.50f);
    const float deskCut  = 1.40f + 0.50f * gScale;   // 1.90 ms @ 200 cm
    const float nearCut  = 2.00f + 0.60f * gScale;   // 2.60 ms @ 200 cm
    const float symCut   = 3.20f + 1.60f * gScale;   // 4.80 ms @ 200 cm
    const float sideCut  = 9.00f + 3.00f * gScale;   // 12.0 ms @ 200 cm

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
        rf.delayMs   = (float) (c.subOff / fs * 1.0e3);
        rf.pathCm    = rf.delayMs * 34.3f;
        rf.relDb     = c.peakDb;
        rf.leftDb    = c.lDb;
        rf.rightDb   = c.rDb;
        rf.contraDb  = c.cDb;
        rf.coherence = c.coh;
        rf.side      = (c.lDb > c.rDb + 3.0f) ? -1 : (c.rDb > c.lDb + 3.0f) ? +1 : 0;
        if (rf.delayMs < deskCut && rf.side == 0)      rf.category = 0;   // desk / monitor
        else if (rf.delayMs < nearCut && rf.side != 0) rf.category = 1;   // near-side reflector
        else if (rf.delayMs < symCut && rf.side == 0)  rf.category = 2;   // front surface, ceiling or floor: the delay does not tell them apart
        else if (rf.delayMs < sideCut)                 rf.category = 3;   // side wall / furniture
        else                                           rf.category = 4;   // rear wall / back reflection
        detail::computeEllipseGeometry (rf, rep.speakerDistCm, rep.speakerHalfAngleDeg);
        rep.reflections.push_back (rf);
    }

    // Genuine acoustically treatable room/desk reflections start at >= 1.65 ms (protects <1.5 ms pinna/collar diffraction)
    // Align What-If masks strictly with geometry-aware symCut / sideCut cutoffs and keep them strictly disjoint!
    auto isSideTarget = [symCut, sideCut] (const Reflection& rf) noexcept
    {
        return rf.delayMs >= 1.65f && rf.delayMs <= sideCut && (rf.side != 0 || (rf.category == 3 && rf.delayMs >= symCut));
    };
    auto isSymTarget = [symCut] (const Reflection& rf) noexcept
    {
        return rf.delayMs >= 1.65f && rf.delayMs < symCut && rf.side == 0;
    };
    for (int idx = 0; idx < (int) rep.reflections.size(); ++idx)
    {
        const auto& rf = rep.reflections[(size_t) idx];
        if (rep.strongestAsymIdx < 0 && isSideTarget (rf))
            rep.strongestAsymIdx = idx;
        if (rep.strongestSymIdx < 0 && isSymTarget (rf))
            rep.strongestSymIdx = idx;
    }
    if (rep.strongestAsymIdx < 0 && ! rep.reflections.empty())
    {
        for (int idx = 0; idx < (int) rep.reflections.size(); ++idx)
            if (idx != rep.strongestSymIdx && rep.reflections[(size_t) idx].delayMs >= 1.65f
                && rep.reflections[(size_t) idx].delayMs <= 14.0f)
                { rep.strongestAsymIdx = idx; break; }
    }
    rep.hasSideReflector = rep.strongestAsymIdx >= 0;
    rep.hasSymReflector  = rep.strongestSymIdx >= 0;

    // 4) Low-frequency room modes (30 - 250 Hz) + continuous octave-weighted bass roughness & L/R asymmetry
    {
        double bassAsym = 0.0, bassRough = 0.0;
        rep.modes        = detail::analyzeModes (ms.longFront, fs, bassAsym, bassRough);
        rep.bassLrAsymDb = (float) bassAsym;
        rep.bassRoughDb  = (float) bassRough;
    }

    // 4b) v1.9.4 3D Room-EQ Readiness Diagnostics from XTCE spatial map (150-400 Hz above-ART roughness & Seat<->Desk drift)
    {
        std::vector<RoomEqPoseMap> localMaps = ms.roomEqPoses;
        if (localMaps.empty() && ! ms.longFront.empty())
        {
            RoomEqPoseMap frRm;
            if (extractRoomEqPoseMap (ms.longFront, fs, 0u, 0.0f, 0.0f, 0.0f, 28.0f, frRm))
                localMaps.push_back (std::move (frRm));
        }
        rep.spatialRoomPoses = (int) localMaps.size();
        auto rmsOverRange = [] (const RoomEqPoseMap& rm, double f0, double f1) -> double
        {
            const double loUse = std::max (f0, (double) rm.validLoHz);
            if (loUse > f1) return 0.0;
            double acc = 0.0; int cnt = 0;
            for (int b = 0; b < kRoomEqBins; ++b)
            {
                const double fb = roomEqBinFreqHz (b);
                if (fb < loUse || fb > f1) continue;
                const double e = (double) rm.midErrDb[(size_t) b];
                acc += e * e;
                ++cnt;
            }
            return cnt > 0 ? std::sqrt (acc / (double) cnt) : 0.0;
        };
        for (const auto& rm : localMaps)
        {
            if (rm.kind == 0u)
                rep.aboveArtRoughDb = (float) rmsOverRange (rm, 150.0, 400.0);
            else
            {
                const double dLo = rmsOverRange (rm, 32.0,  150.0);
                const double dHi = rmsOverRange (rm, 150.0, 400.0);
                rep.spatialDriftLoDb = std::max (rep.spatialDriftLoDb, (float) dLo);
                rep.spatialDriftHiDb = std::max (rep.spatialDriftHiDb, (float) dHi);
            }
        }
    }

    // 5) Multi-day room drift vs room-history.bin (per-speaker +-0.8 ms lag-aligned complex correlation over 250-800 Hz
    //    so normal sub-ms direct-peak lobe hops or 2 cm seating shifts never collapse similarity on an identical room!)
    if (! ms.historyLongFront.empty())
    {
        rep.historySittings = (int) std::max<size_t> (1, ms.historyLongFront.size() / std::max<size_t> (1, ms.longFront.size()));
        int simN = 8192;
        while (simN < (int) std::lround (0.06 * fs) && simN < 65536) simN <<= 1;
        const auto spCur = windowedFrontSpectra (ms.longFront, fs, simN, 40.0);
        const auto spHis = windowedFrontSpectra (ms.historyLongFront, fs, simN, 40.0);
        const double binHz = fs / (double) simN;
        const int kLo = std::max (1, (int) std::ceil (250.0 / binHz));
        const int kHi = std::min (simN / 2, (int) std::floor (800.0 / binHz));
        double simSum = 0.0;
        int simCnt = 0;
        for (const auto& a : spCur)
            for (const auto& b : spHis)
            {
                auto bestSpkSim = [&] (int q0, int q1) -> double
                {
                    double na = 0.0, nb = 0.0;
                    for (int k = kLo; k <= kHi; ++k)
                    {
                        na += std::norm (a[(size_t) q0][(size_t) k]) + std::norm (a[(size_t) q1][(size_t) k]);
                        nb += std::norm (b[(size_t) q0][(size_t) k]) + std::norm (b[(size_t) q1][(size_t) k]);
                    }
                    if (na <= 1e-18 || nb <= 1e-18) return 0.0;
                    double bestC = 0.0;
                    // Search +-0.8 ms in 0.05 ms steps (matches meas::matchSetups lag alignment)
                    for (int step = -16; step <= 16; ++step)
                    {
                        const double dt = (double) step * 5.0e-5;
                        cd dot (0.0);
                        for (int k = kLo; k <= kHi; ++k)
                        {
                            const cd ph = std::polar (1.0, 2.0 * kPi * (double) k * binHz * dt);
                            dot += (a[(size_t) q0][(size_t) k] * std::conj (b[(size_t) q0][(size_t) k])
                                  + a[(size_t) q1][(size_t) k] * std::conj (b[(size_t) q1][(size_t) k])) * ph;
                        }
                        bestC = std::max (bestC, dot.real() / std::sqrt (na * nb));      // the real part: turned over is not alike
                    }
                    return bestC;
                };
                simSum += 0.5 * (bestSpkSim (0, 1) + bestSpkSim (2, 3));
                ++simCnt;
            }
        rep.historySimPct = simCnt > 0 ? (float) std::clamp (100.0 * simSum / (double) simCnt, 0.0, 100.0) : 100.0f;

        // Mic/subwoofer-EQ-invariant early reflection drift vs archive
        double hisEarlySum = 0.0;
        int hisEarlyCnt = 0;
        for (const auto& fr : ms.historyLongFront)
        {
            for (int q : { 0, 3 })
            {
                const int pk = detail::findDirectPeak (fr.h[(size_t) q], fs);
                hisEarlySum += detail::analyzeChannelBandAcoustics (fr.h[(size_t) q], pk, fs).earlyRatioDb;
                ++hisEarlyCnt;
            }
        }
        const double hisEarlyMean = hisEarlyCnt > 0 ? hisEarlySum / (double) hisEarlyCnt : (double) rep.earlyRatioDb;
        rep.historyDriftDb = (float) ((double) rep.earlyRatioDb - hisEarlyMean);

        // 32-180 Hz bass-state RMS difference vs historical archive (detects Dirac/subwoofer drift)
        RoomEqPoseMap curRm, hisRm;
        if (extractRoomEqPoseMap (ms.longFront, fs, 0u, 0.0f, 0.0f, 0.0f, 28.0f, curRm)
            && extractRoomEqPoseMap (ms.historyLongFront, fs, 0u, 0.0f, 0.0f, 0.0f, 28.0f, hisRm))
        {
            double bAcc = 0.0; int bCnt = 0;
            for (int b = 0; b < kRoomEqBins; ++b)
            {
                const double fb = roomEqBinFreqHz (b);
                if (fb < 32.0 || fb > 180.0) continue;
                const double d = (double) curRm.midErrDb[(size_t) b] - (double) hisRm.midErrDb[(size_t) b];
                bAcc += d * d;
                ++bCnt;
            }
            if (bCnt > 0)
                rep.historyBassDiffDb = (float) std::sqrt (bAcc / (double) bCnt);
        }
    }

    // 6) 8-state What-If Counterfactual Simulator (constrained contralateral direct peak + 1.20 ms HRTF guard)
    detail::evalCrossSweepXtc (ms.longFront, fs, rep.baseSepCoreDb, rep.baseSepHiDb);
    const double absorbGain = std::pow (10.0, -10.0 / 20.0);   // -10 dB acoustic absorption
    for (int mask = 1; mask < 8; ++mask)
    {
        auto mod = ms.longFront;
        for (auto& fr : mod)
        {
            const int pk0 = detail::findDirectPeak (fr.h[0], fs);
            const int pk3 = detail::findDirectPeak (fr.h[3], fs);
            const int pk1 = detail::findContraDirectPeak (fr.h[1], pk0, fs);
            const int pk2 = detail::findContraDirectPeak (fr.h[2], pk3, fs);

            if ((mask & 1) != 0 && rep.hasSideReflector)
            {
                bool appliedSide = false;
                for (const auto& rf : rep.reflections)
                {
                    if (! isSideTarget (rf)) continue;
                    appliedSide = true;
                    if (rf.side <= 0)
                    {
                        detail::attenuateReflectionSmart (fr.h[0], pk0, pk0, fs, rf.delayMs, absorbGain);
                        detail::attenuateReflectionSmart (fr.h[1], pk1, pk0, fs, rf.delayMs, absorbGain);
                        if (rf.side < 0 && rf.category == 3)
                            detail::attenuateReflectionSmart (fr.h[2], pk2, pk3, fs, rf.delayMs, std::sqrt (absorbGain));
                    }
                    if (rf.side >= 0)
                    {
                        detail::attenuateReflectionSmart (fr.h[2], pk2, pk3, fs, rf.delayMs, absorbGain);
                        detail::attenuateReflectionSmart (fr.h[3], pk3, pk3, fs, rf.delayMs, absorbGain);
                        if (rf.side > 0 && rf.category == 3)
                            detail::attenuateReflectionSmart (fr.h[1], pk1, pk0, fs, rf.delayMs, std::sqrt (absorbGain));
                    }
                }
                if (! appliedSide && rep.strongestAsymIdx >= 0 && rep.strongestAsymIdx < (int) rep.reflections.size())
                {
                    const auto& rf = rep.reflections[(size_t) rep.strongestAsymIdx];
                    detail::attenuateReflectionSmart (fr.h[0], pk0, pk0, fs, rf.delayMs, absorbGain);
                    detail::attenuateReflectionSmart (fr.h[1], pk1, pk0, fs, rf.delayMs, absorbGain);
                    detail::attenuateReflectionSmart (fr.h[2], pk2, pk3, fs, rf.delayMs, absorbGain);
                    detail::attenuateReflectionSmart (fr.h[3], pk3, pk3, fs, rf.delayMs, absorbGain);
                }
            }
            if ((mask & 2) != 0 && rep.hasSymReflector)
            {
                for (const auto& rf : rep.reflections)
                {
                    if (! isSymTarget (rf)) continue;
                    detail::attenuateReflectionSmart (fr.h[0], pk0, pk0, fs, rf.delayMs, absorbGain);
                    detail::attenuateReflectionSmart (fr.h[1], pk1, pk0, fs, rf.delayMs, absorbGain);
                    detail::attenuateReflectionSmart (fr.h[2], pk2, pk3, fs, rf.delayMs, absorbGain);
                    detail::attenuateReflectionSmart (fr.h[3], pk3, pk3, fs, rf.delayMs, absorbGain);
                }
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

    // 7) Calibrated 5-pillar Room Acoustic Readiness Score for XTC (0..100):
    //    - Direct clarity (0..26): 1/3-oct equalized DRR (-2.5..+10.5 dB -> 19) + Schroeder T15 (40..420 ms -> 7)
    //    - Early & contralateral cleanness (0..24): ipsi early (-13..+0.5 dB -> 12) + contra early (-14..+0.5 dB -> 12)
    //    - L/R symmetry & seating (0..18): |drrAsymDb| + |lrSeatOffsetCm| + |lrLevelDiffDb|
    //    - Low-frequency mode & L/R balance (0..16): continuous bassRoughDb (8) + bassLrAsymDb (8)
    //    - Measured XTC achievability (0..16): baseSepCoreDb (11) + baseSepHiDb (5)
    const double drrMean = 0.5 * ((double) rep.drrLeftDb + (double) rep.drrRightDb);
    const double pDrr    = 19.0 * std::clamp ((drrMean + 2.5) / 13.0, 0.0, 1.0)
                         +  7.0 * std::clamp ((420.0 - (double) rep.edtMs) / 380.0, 0.0, 1.0);
    const double pEarly  = 12.0 * std::clamp ((-(double) rep.earlyRatioDb + 0.5) / 13.5, 0.0, 1.0)
                         + 12.0 * std::clamp ((-(double) rep.contraEarlyDb + 0.5) / 14.5, 0.0, 1.0);
    const double symPen  = std::abs ((double) rep.drrAsymDb) / 4.5 * 0.45
                         + std::abs ((double) rep.lrSeatOffsetCm) / 8.0 * 0.35
                         + std::abs ((double) rep.lrLevelDiffDb) / 5.0 * 0.20;
    const double pSym    = 18.0 * std::clamp (1.0 - symPen, 0.0, 1.0);
    const double pBass   =  8.0 * std::clamp (1.0 - std::max (0.0, (double) rep.bassRoughDb - 0.5) / 3.6, 0.0, 1.0)
                         +  8.0 * std::clamp (1.0 - std::max (0.0, (double) rep.bassLrAsymDb - 0.8) / 4.0, 0.0, 1.0);
    const double pXtc    = 11.0 * std::clamp (((double) rep.baseSepCoreDb - 2.0) / 10.0, 0.0, 1.0)
                         +  5.0 * std::clamp (((double) rep.baseSepHiDb - 1.5) / 8.0, 0.0, 1.0);

    rep.scoreDrr   = std::clamp ((int) std::lround (pDrr),   0, 26);
    rep.scoreEarly = std::clamp ((int) std::lround (pEarly), 0, 24);
    rep.scoreSym   = std::clamp ((int) std::lround (pSym),   0, 18);
    rep.scoreBass  = std::clamp ((int) std::lround (pBass),  0, 16);
    rep.scoreXtc   = std::clamp ((int) std::lround (pXtc),   0, 16);
    rep.roomScore  = std::clamp (rep.scoreDrr + rep.scoreEarly + rep.scoreSym + rep.scoreBass + rep.scoreXtc, 10, 100);
    return rep;
}

//------------------------------------------------------------------------------
// The state of the room at one time, to compare a later measurement with ("전/후"). It has its own small file: room-history.bin
// belongs to the filters and drops earlier measurements exactly when something in the room or in the bass has changed.
struct RoomBaselineSnapshot
{
    bool     valid            = false;
    bool     fromHistory      = false;   // nobody saved one: made from the newest earlier measurement (not stored)
    bool     sameAsNow        = false;   // made from the measurement that is in use now (not stored)
    int64_t  savedEpochMs     = 0;
    uint64_t frontFingerprint = 0;       // meas::fingerprintFront of the measurement
    uint32_t micCalMask       = 0;
    char     label[64]        {};        // UTF-8, "12-31 07:15 기준"

    int      roomScore        = 0;
    int      scoreDrr         = 0, scoreEarly = 0, scoreSym = 0, scoreBass = 0, scoreXtc = 0;
    float    drrLeftDb        = 0.0f, drrRightDb = 0.0f;
    float    lrSeatOffsetCm   = 0.0f, lrLevelDiffDb = 0.0f;
    float    edtMs            = 0.0f;
    float    t15LowMs         = 0.0f, t15MidMs = 0.0f, t15HighMs = 0.0f;
    float    earlyRatioDb     = -20.0f, contraEarlyDb = -20.0f;
    float    bassRoughDb      = 0.0f, bassLrAsymDb = 0.0f;

    std::array<float, Report::kEtcBins> etcLeftDb  {};
    std::array<float, Report::kEtcBins> etcRightDb {};

    float    rawPeakDb        = 0.0f, rawPeakHz = 0.0f;
    float    rawStdLoDb       = 0.0f, rawStdHiDb = 0.0f;
    std::array<float, kRoomEqBins>            raw54Db     {};
    std::array<float, roomeq::kFullCurveBins> fullLeftDb  {};
    std::array<float, roomeq::kFullCurveBins> fullRightDb {};
    std::array<float, roomeq::kFullCurveBins> fullAvgDb   {};

    void setLabel (const std::string& utf8) noexcept
    {
        size_t n = std::min (utf8.size(), sizeof (label) - 1);
        while (n > 0 && n < utf8.size() && ((unsigned char) utf8[n] & 0xc0u) == 0x80u) --n;      // never half a character
        std::memset (label, 0, sizeof (label));
        std::memcpy (label, utf8.data(), n);
    }
};

inline RoomBaselineSnapshot makeRoomBaseline (const Report& rep, const roomeq::CurveSnapshot& front, const roomeq::FullRangeRoomCurve& full)
{
    RoomBaselineSnapshot b;
    if (! rep.valid || ! front.valid || ! full.valid) return b;
    b.valid          = true;
    b.micCalMask     = full.micCalMask;
    b.roomScore      = rep.roomScore;
    b.scoreDrr       = rep.scoreDrr;
    b.scoreEarly     = rep.scoreEarly;
    b.scoreSym       = rep.scoreSym;
    b.scoreBass      = rep.scoreBass;
    b.scoreXtc       = rep.scoreXtc;
    b.drrLeftDb      = rep.drrLeftDb;
    b.drrRightDb     = rep.drrRightDb;
    b.lrSeatOffsetCm = rep.lrSeatOffsetCm;
    b.lrLevelDiffDb  = rep.lrLevelDiffDb;
    b.edtMs          = rep.edtMs;
    b.t15LowMs       = rep.t15LowMs;
    b.t15MidMs       = rep.t15MidMs;
    b.t15HighMs      = rep.t15HighMs;
    b.earlyRatioDb   = rep.earlyRatioDb;
    b.contraEarlyDb  = rep.contraEarlyDb;
    b.bassRoughDb    = rep.bassRoughDb;
    b.bassLrAsymDb   = rep.bassLrAsymDb;
    b.etcLeftDb      = rep.etcLeftDb;
    b.etcRightDb     = rep.etcRightDb;
    b.rawPeakDb      = front.rawPeakDb;
    b.rawPeakHz      = front.rawPeakHz;
    b.rawStdLoDb     = front.rawStdLoDb;
    b.rawStdHiDb     = front.rawStdHiDb;
    b.raw54Db        = front.rawDb;
    b.fullLeftDb     = full.leftDb;
    b.fullRightDb    = full.rightDb;
    b.fullAvgDb      = full.avgDb;
    return b;
}

constexpr uint32_t kRoomBaselineVersion = 1;

// "XTRB", version, then every stored field in this order, little-endian
template <typename Baseline, typename Fn>
void visitRoomBaseline (Baseline& b, Fn&& io)
{
    io (b.savedEpochMs); io (b.frontFingerprint); io (b.micCalMask); io (b.label);
    io (b.roomScore); io (b.scoreDrr); io (b.scoreEarly); io (b.scoreSym); io (b.scoreBass); io (b.scoreXtc);
    io (b.drrLeftDb); io (b.drrRightDb); io (b.lrSeatOffsetCm); io (b.lrLevelDiffDb);
    io (b.edtMs); io (b.t15LowMs); io (b.t15MidMs); io (b.t15HighMs);
    io (b.earlyRatioDb); io (b.contraEarlyDb); io (b.bassRoughDb); io (b.bassLrAsymDb);
    io (b.etcLeftDb); io (b.etcRightDb);
    io (b.rawPeakDb); io (b.rawPeakHz); io (b.rawStdLoDb); io (b.rawStdHiDb);
    io (b.raw54Db); io (b.fullLeftDb); io (b.fullRightDb); io (b.fullAvgDb);
}

inline std::vector<char> packRoomBaseline (const RoomBaselineSnapshot& b)
{
    std::vector<char> out { 'X', 'T', 'R', 'B' };
    auto put = [&out] (const auto& v)
    {
        const auto* p = reinterpret_cast<const char*> (&v);
        out.insert (out.end(), p, p + sizeof (v));
    };
    put (kRoomBaselineVersion);
    visitRoomBaseline (b, put);
    return out;
}

inline bool unpackRoomBaseline (const char* data, size_t size, RoomBaselineSnapshot& out)
{
    out = {};
    uint32_t version = 0;
    if (size < 8 || std::memcmp (data, "XTRB", 4) != 0) return false;
    std::memcpy (&version, data + 4, 4);
    if (version != kRoomBaselineVersion) return false;
    RoomBaselineSnapshot b;
    size_t at = 8;
    bool ok = true;
    visitRoomBaseline (b, [&] (auto& v)
    {
        if (at + sizeof (v) > size) { ok = false; return; }
        std::memcpy (&v, data + at, sizeof (v));
        at += sizeof (v);
    });
    if (! ok || at != size) return false;
    // A number that is none, or far outside what a room can have, means that this is not our file
    visitRoomBaseline (b, [&ok] (const auto& v)
    {
        using T = std::remove_cv_t<std::remove_reference_t<decltype (v)>>;
        if constexpr (std::is_same_v<T, float>)
            ok = ok && std::isfinite (v) && std::abs (v) < 1.0e5f;
        else if constexpr (! std::is_arithmetic_v<T> && ! std::is_array_v<T>)
            for (const float x : v) ok = ok && std::isfinite (x) && std::abs (x) < 1.0e5f;
    });
    if (! ok || b.roomScore < 0 || b.roomScore > 100) return false;
    b.label[sizeof (b.label) - 1] = 0;
    b.valid = true;
    out = b;
    return true;
}

inline bool saveRoomBaseline (const std::filesystem::path& file, const RoomBaselineSnapshot& b)
{
    if (! b.valid) return false;
    const auto bytes = packRoomBaseline (b);
    return xtc::ht::writeBytesResilient (file, bytes.data(), bytes.size());
}

inline bool loadRoomBaseline (const std::filesystem::path& file, RoomBaselineSnapshot& out)
{
    out = {};
    std::ifstream in (file, std::ios::binary);
    if (! in) return false;
    const std::vector<char> b ((std::istreambuf_iterator<char> (in)), std::istreambuf_iterator<char>());
    return unpackRoomBaseline (b.data(), b.size(), out);
}
} // namespace xtc::xray
