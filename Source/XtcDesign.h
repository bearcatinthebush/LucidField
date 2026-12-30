// ClearXTC — crosstalk-cancellation filter design (header-only, JUCE-free, unit-testable).
//
// Design principle ("no timbre change", centre-preserving):
//   * The symmetric 2x2 loudspeaker->ear plant diagonalises into a SUM (centre) and
//     DIFFERENCE (side) channel:  X_s = 1 + G,  X_d = 1 - G,  G = contra/ipsi transfer ratio.
//   * The SUM channel is not processed at all (H_s = 1, pure delay): mono / centre content
//     leaves the speakers identical to bypass, whatever the listener's head is like.
//   * Crosstalk vanishes when side content reaches the ears with the same response as centre
//     content:  (1-G) H_d = (1+G).  H_d is fitted to MANY heads at once (sphere models from
//     anthropometry + measured HRTFs) with a weighted minimax (Lawson) solve per frequency,
//     so the worst-fitting head is as good as possible. Where heads disagree, H_d backs off
//     toward 1 instead of producing errors that would be heard as colouration.
//   * |H_d| is capped at maxBoost (only bites in the deep bass).
#pragma once

#include "HeadAlign.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <type_traits>
#include <vector>

namespace xtc
{
using cd = std::complex<double>;
constexpr double kPi = 3.14159265358979323846;
constexpr double kSpeedOfSound = 343.0;
// Duda-Martens' series uses the opposite time convention; +1 keeps it, -1 conjugates so that
// the contralateral path lags (negative phase slope). Verified by design_test.
constexpr int kRigidSpherePhaseSign = -1;

inline double db (double v) { return 20.0 * std::log10 (std::max (v, 1e-9)); }

inline const std::vector<cd>& fftTwiddlesFwd64k()
{
    static const std::vector<cd> table = []
    {
        constexpr size_t kMaxN = 131072;
        std::vector<cd> t (kMaxN);
        for (size_t len = 2; len <= kMaxN; len <<= 1)
        {
            const double ang = -2.0 * kPi / double (len);
            const size_t half = len / 2;
            for (size_t j = 0; j < half; ++j)
                t[half + j] = std::polar (1.0, ang * double (j));
        }
        return t;
    }();
    return table;
}

inline void fft (std::vector<cd>& a, bool inverse)
{
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i)
    {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap (a[i], a[j]);
    }
    const auto& pre = fftTwiddlesFwd64k();
    std::vector<cd> tw;
    if (n > 131072)
        tw.resize (n / 2);
    for (size_t len = 2; len <= n; len <<= 1)
    {
        const size_t half = len / 2;
        if (len <= 131072)
        {
            const cd* __restrict tp = pre.data() + half;
            if (! inverse)
            {
                for (size_t i = 0; i < n; i += len)
                    for (size_t j = 0; j < half; ++j)
                    {
                        const cd u = a[i + j], v = a[i + j + half] * tp[j];
                        a[i + j] = u + v;
                        a[i + j + half] = u - v;
                    }
            }
            else
            {
                for (size_t i = 0; i < n; i += len)
                    for (size_t j = 0; j < half; ++j)
                    {
                        const cd u = a[i + j], v = a[i + j + half] * std::conj (tp[j]);
                        a[i + j] = u + v;
                        a[i + j + half] = u - v;
                    }
            }
        }
        else
        {
            const double ang = 2.0 * kPi / double (len) * (inverse ? 1.0 : -1.0);
            for (size_t j = 0; j < half; ++j)
                tw[j] = std::polar (1.0, ang * double (j));
            for (size_t i = 0; i < n; i += len)
                for (size_t j = 0; j < half; ++j)
                {
                    const cd u = a[i + j], v = a[i + j + half] * tw[j];
                    a[i + j] = u + v;
                    a[i + j + half] = u - v;
                }
        }
    }
    if (inverse)
    {
        const double invN = 1.0 / double (n);
        for (auto& x : a) x *= invN;
    }
}

// The bass that XTC adds through a side filter h: what is left of h without the plain delay it stands on (centreTap),
// below 350-600 Hz. Cut out with a symmetric slope: it stays in step with h, so taking it back really lowers the peaks it
// made (with a one-sided low-pass at the same place a quarter to a half of the limiting stayed). For Limiter.h.
inline std::vector<float> addedBassFilter (const std::vector<float>& h, int centreTap, double fs)
{
    constexpr double kFullHz = 350.0, kGoneHz = 600.0;
    size_t nfft = 1;
    while (nfft < 4 * h.size()) nfft *= 2;
    std::vector<cd> a (nfft);
    for (size_t i = 0; i < h.size(); ++i) a[i] = (double) h[i];
    if (centreTap >= 0 && centreTap < (int) h.size()) a[(size_t) centreTap] -= 1.0;
    fft (a, false);
    for (size_t k = 0; k <= nfft / 2; ++k)
    {
        const double f = (double) k * fs / (double) nfft;
        const double w = f <= kFullHz ? 1.0 : f >= kGoneHz ? 0.0 : 0.5 + 0.5 * std::cos (kPi * std::log (f / kFullHz) / std::log (kGoneHz / kFullHz));
        a[k] *= w;
        if (k > 0 && k < nfft / 2) a[nfft - k] *= w;
    }
    fft (a, true);
    int rateScale = 1;
    while (fs > 48000.0 * rateScale * 1.5) rateScale *= 2;
    // Tail beyond 53.3 ms (2560 taps @ 48 kHz) is <-33.7 dB for <600 Hz sidechain bass: cosine-taper to trim Stage-2 partitions 7 -> 4
    const size_t maxOut  = std::min (h.size(), (size_t) (2560 * rateScale));
    std::vector<float> e (maxOut);
    const size_t fadeIn  = std::min (e.size(), (size_t) std::lround (fs / 750.0));   // 64 taps at 48 kHz: the slope reaches before tap 0
    const size_t fadeOut = (maxOut < h.size()) ? std::min (e.size() / 4, (size_t) (256 * rateScale)) : 0;
    for (size_t i = 0; i < e.size(); ++i)
    {
        double win = 1.0;
        if (i < fadeIn)
            win *= 0.5 - 0.5 * std::cos (kPi * ((double) i + 0.5) / (double) fadeIn);
        if (fadeOut > 0 && i >= e.size() - fadeOut)
        {
            const size_t r = e.size() - 1 - i;
            win *= 0.5 - 0.5 * std::cos (kPi * ((double) r + 0.5) / (double) fadeOut);
        }
        e[i] = (float) (a[i].real() * win);
    }
    return e;
}

// v1.14.0 Zero-Phase Sub-Bass Split (<80-120 Hz) of an added-bass FIR (hBass = hSub + hUpper, 0 deg phase error):
//   Used by LookaheadLimiter's 2-band Sub-First mode so omnidirectional <90 Hz sub-bass yields before directional
//   90-350 Hz bass, preserving +2.65 dB more 100-300 Hz stereo separation on loud tracks with 0.000 ms latency.
inline std::vector<float> splitSubBassFilter (const std::vector<float>& hBass, double fs)
{
    if (hBass.empty()) return {};
    // 64..144 Hz log-cosine crossover (96.0 Hz geometric center): halves pre-tap-0 circular wraparound vs 80..120 Hz
    // (-5.35 dB lower wrap, 9.3x deeper 220 Hz stopband) while keeping <64 Hz sub-bass at 1.000 and 0.0 deg phase error.
    constexpr double kSubFullHz = 64.0, kSubGoneHz = 144.0;
    size_t nfft = 1;
    while (nfft < 4 * hBass.size()) nfft *= 2;
    std::vector<cd> a (nfft, 0.0);
    for (size_t i = 0; i < hBass.size(); ++i) a[i] = (double) hBass[i];
    fft (a, false);
    for (size_t k = 0; k <= nfft / 2; ++k)
    {
        const double f = (double) k * fs / (double) nfft;
        const double w = f <= kSubFullHz ? 1.0
                       : f >= kSubGoneHz ? 0.0
                       : 0.5 + 0.5 * std::cos (kPi * std::log (f / kSubFullHz) / std::log (kSubGoneHz / kSubFullHz));
        a[k] *= w;
        if (k > 0 && k < nfft / 2) a[nfft - k] *= w;
    }
    fft (a, true);
    std::vector<float> sub (hBass.size());
    const size_t edge = std::min (sub.size() / 4, (size_t) std::max<long> (8L, std::lround (fs / 750.0)));
    for (size_t i = 0; i < sub.size(); ++i)
    {
        double win = 1.0;
        if (i < edge)
            win *= 0.5 - 0.5 * std::cos (kPi * ((double) i + 0.5) / (double) edge);
        else if (i >= sub.size() - edge)
        {
            const size_t r = sub.size() - 1 - i;
            win *= 0.5 - 0.5 * std::cos (kPi * ((double) r + 0.5) / (double) edge);
        }
        sub[i] = (float) (a[i].real() * win);
    }
    return sub;
}

// ---------------------------------------------------------------------------
// Sphere head models. Radius = ITD-optimal radius of Algazi, Avendano & Duda (2001):
//   a = 0.51*W/2 + 0.019*H/2 + 0.18*D/2 + 32 mm   (W width, H height, D depth, mm)
// ---------------------------------------------------------------------------
struct HeadModel
{
    const char* name;
    double widthMm, heightMm, depthMm;
    double priority;   // weight in the blend (East-Asian heads highest)
};

inline const std::vector<HeadModel>& headModels()
{
    static const std::vector<HeadModel> m {
        { "Large East-Asian (KR male ~95th pct)", 170.0, 240.0, 200.0, 1.00 },
        { "Korean adult mean (1997 survey)",      161.0, 227.6, 192.0, 0.90 },
        { "Japanese adult male (AIST, approx.)",  159.0, 230.0, 192.0, 0.85 },
        { "Chinese adult male P50 (GB/T 10000)",  154.0, 225.0, 184.0, 0.85 },
        { "Chinese adult female P50 (GB/T 10000)",149.0, 215.0, 176.0, 0.75 },
        { "CAESAR Caucasian male mean",           151.5, 230.0, 195.4, 0.60 },
        { "CIPIC database mean",                  144.9, 214.6, 199.6, 0.60 },
        { "KEMAR manikin",                        152.0, 218.0, 191.0, 0.60 },
    };
    return m;
}

inline double algaziRadiusM (const HeadModel& h)
{
    return (0.51 * h.widthMm / 2.0 + 0.019 * h.heightMm / 2.0 + 0.18 * h.depthMm / 2.0 + 32.0) * 1e-3;
}

// Head circumference (tape around brow and back of the head) -> ITD radius: the Korean mean head
// (circumference ~57 cm) scaled uniformly, then Algazi. 57 cm -> 9.25 cm, 65 cm -> 10.1 cm.
inline double radiusFromCircumferenceM (double circumferenceCm)
{
    const auto& kr = headModels()[1];
    const double s = circumferenceCm / 57.0;
    return algaziRadiusM ({ "", kr.widthMm * s, kr.heightMm * s, kr.depthMm * s, 1.0 });
}

// Brown & Duda single-pole/zero head shadow; theta = incidence angle from the ear axis.
inline cd headShadow (double w, double theta, double a)
{
    const double w0 = kSpeedOfSound / a;
    const double aMin = 0.1, thetaMin = 150.0 * kPi / 180.0;
    const double alpha = (1.0 + aMin / 2.0) + (1.0 - aMin / 2.0) * std::cos (theta / thetaMin * kPi);
    return cd (1.0, alpha * w / (2.0 * w0)) / cd (1.0, w / (2.0 * w0));
}

inline double woodworth (double theta, double a)
{
    if (theta < kPi / 2.0) return -a / kSpeedOfSound * std::cos (theta);
    return a / kSpeedOfSound * (theta - kPi / 2.0);
}

// Brown & Duda approximation. Kept ONLY as the reference for estimating the ITD radius of
// measured heads (so size scaling stays consistent with the Algazi radii); not used as a plant.
inline cd sphereGBrownDuda (double w, double halfAngleDeg, double distanceM, double a, double earOffsetDeg)
{
    const double ts = halfAngleDeg * kPi / 180.0;
    const double r = std::max (distanceM, 2.0 * a);
    const double off = earOffsetDeg * kPi / 180.0;
    const double thI = kPi / 2.0 + off - ts, thC = kPi / 2.0 + off + ts;
    const double rI = std::sqrt (r * r + a * a - 2.0 * r * a * std::sin (ts));
    const double rC = std::sqrt (r * r + a * a + 2.0 * r * a * std::sin (ts));
    const double dt = woodworth (thC, a) - woodworth (thI, a);
    return (rI / rC) * headShadow (w, thC, a) / headShadow (w, thI, a) * std::polar (1.0, -w * dt);
}

// Exact rigid-sphere transfer function (Rayleigh series, Duda & Martens 1998 recurrence):
// pressure at a point on a rigid sphere of radius a, point source at distance r, incidence
// angle theta (between source direction and the ear's position vector), relative to the
// free-field pressure at the sphere centre. Includes near-field effects.
inline cd rigidSphereH (double w, double a, double r, double theta)
{
    const double mu = std::max (w * a / kSpeedOfSound, 1e-6), rho = r / a, x = std::cos (theta);
    const cd j (0.0, 1.0);
    const cd zr = 1.0 / (j * mu * rho), za = 1.0 / (j * mu);
    cd qr2 = zr, qr1 = zr * (1.0 - zr), qa2 = za, qa1 = za * (1.0 - za);
    double P2 = 1.0, P1 = x;
    cd sum = zr / (za * (za - 1.0));
    cd term = (3.0 * x * zr * (zr - 1.0)) / (za * (2.0 * za * za - 2.0 * za + 1.0));
    sum += term;
    double oldRatio = 1.0, newRatio = std::abs (term) / std::abs (sum);
    for (int m = 2; m < 400 && (oldRatio > 1e-9 || newRatio > 1e-9); ++m)
    {
        const cd Qr = -(2.0 * m - 1.0) * zr * qr1 + qr2;
        const cd Qa = -(2.0 * m - 1.0) * za * qa1 + qa2;
        const double P = ((2.0 * m - 1.0) * x * P1 - (m - 1.0) * P2) / m;
        term = ((2.0 * m + 1.0) * P * Qr) / ((m + 1.0) * za * Qa - qa1);
        sum += term;
        qr2 = qr1; qr1 = Qr; qa2 = qa1; qa1 = Qa; P2 = P1; P1 = P;
        oldRatio = newRatio; newRatio = std::abs (term) / std::abs (sum);
    }
    return (rho * std::exp (-j * mu) * sum) / (j * mu);
}

// Contra/ipsi ratio for the exact rigid sphere (ears earOffsetDeg behind the interaural axis).
inline cd sphereG (double w, double halfAngleDeg, double distanceM, double a, double earOffsetDeg)
{
    const double ts = halfAngleDeg * kPi / 180.0;
    const double r = std::max (distanceM, 2.0 * a);
    const double off = earOffsetDeg * kPi / 180.0;
    const double thI = kPi / 2.0 + off - ts, thC = kPi / 2.0 + off + ts;
    const cd g = rigidSphereH (w, a, r, thC) / rigidSphereH (w, a, r, thI);
    return kRigidSpherePhaseSign > 0 ? g : std::conj (g);
}

// ---------------------------------------------------------------------------
// Measured HRTFs (horizontal plane). Binary blob "XTCH" v1/v2, little endian:
//   char[4] "XTCH", u32 version(1 or 2), u32 fs, u32 taps, u32 nSubjects, then per subject:
//   u32 nameLen, char name[nameLen], f32 priority, u32 nAz,
//   nAz * { f32 azDeg (+ = source on the LEFT), f32 left[taps], f32 right[taps] }
// G(f, az) is precomputed per subject on a fixed grid as log-magnitude and unwrapped
// phase so it can be interpolated in frequency and azimuth without comb artefacts.
// Version 2 (own-ear files from 2026-12-17 on, Measure.h): the right-speaker IRs share the left
// speaker's time base and level, so per-ear ratios across the two speakers mean something.
// Version 1: each speaker normalised on its own (only within-speaker ratios are valid).
// ---------------------------------------------------------------------------
struct MeasuredSubject
{
    std::string name;
    double priority = 0.5;
    double radiusM = 0.09;                           // ITD-equivalent sphere radius (estimated on load)
    bool dummyHead = false;
    std::vector<double> azDeg;                       // 0..90, ascending (speaker half-angles)
    std::vector<std::vector<float>> logMag, phase;   // [az][bin]
    int position = 0;                                // own-ear files: n of "MyEars-<n>" (0 otherwise)
    // Own-ear files with both speakers on one time base (XTCH v2), one speaker angle: each ear's own
    // ratio, right speaker / left speaker (x at the left ear, y at the right ear). Same microphone on
    // both sides of each ratio, so a microphone mismatch cancels; the two speakers' (and the room's)
    // differences stay in. Smoothed like logMag/phase. Empty otherwise. See kPerEarLambda.
    std::vector<float> xLogMag, xPhase, yLogMag, yPhase;   // [bin]
};

// The raw responses at one front position of an own-ear measurement (XTCH v2: one time base and level):
// left speaker at the left ear, left at the right, right at the left, right at the right.
struct FrontResponses { std::array<std::vector<float>, 4> h; };

// Precomputed delay-normalized off-center pose inverse spectrum stored in the optional "XTPM" trailer
// (built from tracking ear measurements: Yaw-L, Yaw-R, Lean-Fwd, Shift-L, Shift-R, since 2026-12-24 also Desk).
struct CachedPoseSpectrum
{
    uint32_t kind   = 0;      // 1 = YawLeft, 2 = YawRight, 3 = LeanFwd, 4 = ShiftLeft, 5 = ShiftRight, 7 = Desk, 8 = Recline
    float    xCm    = 0.0f;   // acoustically/optically measured lateral offset (+right, -left)
    float    yCm    = 0.0f;   // optically measured vertical height offset (+up, -down; XTPM v3+)
    float    zCm    = 0.0f;   // acoustically/optically measured forward offset (+forward)
    float    yawDeg = 0.0f;   // acoustically/optically measured head rotation (+right, -left)
    // XTPM v2/v3 (2026-12-24 / 2026-12-26): true measured pose coordinates fitted to what the engine makes of the
    // loudspeakers there (HeadAlign.h). v3 adds vertical yCm for 4D Kriging + Recline pose (100% backward compatible).
    bool     truePose  = false;
    bool     legacyTag = false;   // true when loaded from a legacy LF03 XTPM trailer (needs LF04 bass phase continuity)
    bool     preLF05   = false;   // true when XTPM was fitted before LF05 (60 ms bass fit without 142 ms room-mode tail)
    double   binHz  = 0.0;
    std::vector<cd> hL, hR;
};

// Own-ear files written until 2026-12-24 can carry the front positions of earlier sittings with the same speaker
// set-up, as subjects "Earlier<k>-<n>" (k = 1 the newest of them, n the position).
// Only the pooled fit (Params::finePerEar) uses them; they are never heads of their own.
constexpr const char* kEarlierPrefix = "Earlier";

// Woodworth spherical-head ITD of a loudspeaker at this half-angle (adult mean head radius 8.9 cm -> ~231 us at 25.9 deg)
inline double woodworthItdUs (double angleDeg) noexcept
{
    const double rad = angleDeg * kPi / 180.0;
    return (8.9 / 34300.0) * (rad + std::sin (rad)) * 1.0e6;
}

// Woodworth spherical-head ITD inverse (adult mean head radius 8.9 cm -> ~231 us at 25.9 deg).
inline double woodworthAngleDegFromItdUs (double itdUsVal) noexcept
{
    const double target = std::clamp (itdUsVal, 50.0, 620.0);
    double lo = 6.0, hi = 65.0;
    for (int i = 0; i < 24; ++i)
    {
        const double mid = 0.5 * (lo + hi);
        const double rad = mid * kPi / 180.0;
        const double est = (8.9 / 34300.0) * (rad + std::sin (rad)) * 1.0e6;
        (est < target ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

// The loudspeakers' half-angle and the webcam's scale are one pair: a step to the side is made up for by scale * sin (angle),
// and a measurement solves the two together (meas::solvePlacement). Whoever changes one of them alone lets the sound run ahead
// of the head or lag behind it. The angle may differ from what the arrival times say by up to 16 degrees, of which 85 % count.
constexpr double kStepsVsItdMaxDeg = 16.0;
constexpr double kStepsAngleShare  = 0.85;

struct ClosedLoopResidual
{
    bool   valid      = false;
    double binHz      = 0.0;
    float  measLowDb  = 0.0f, measMidDb = 0.0f, measHighDb = 0.0f;
    float  postLowDb  = 0.0f, postMidDb = 0.0f, postHighDb = 0.0f;
    std::vector<cd> deltaL, deltaR;
};

// Compact 3D spatial room-acoustics map ("XTCE" v1 trailer, 54 log-spaced 1/12-octave bands 25.0..534 Hz,
// 216 B/channel/pose): captures yaw-invariant 4-path normalized relative room deviation for Front and every
// measured off-center 8/9-pose or 45s continuous-scan 3D anchor with < 0.08 dB fidelity vs full 16384-bin FFT.
static constexpr int    kRoomEqBins = 54;
static constexpr double kRoomEqF0Hz = 25.0;

inline double roomEqBinFreqHz (int idx) noexcept
{
    return kRoomEqF0Hz * std::pow (2.0, (double) idx / 12.0);
}

struct RoomEqPoseMap
{
    uint32_t kind      = 0;       // 0 = Front, 1..8 = tracking7 off-center, 16.. = 45s continuous scan anchor
    float    xCm       = 0.0f;
    float    yCm       = 0.0f;
    float    zCm       = 0.0f;
    float    validLoHz = 28.0f;   // 28 Hz for full 20-20k sweeps, 130 Hz for 45s continuous-scan micro-sweeps
    std::array<float, kRoomEqBins> midErrDb    {};   // 1/6-oct smoothed Mono (L+R) deviation vs Front 1-oct smooth ref (dB)
    std::array<float, kRoomEqBins> stereoErrDb {};   // 1/6-oct smoothed Stereo ipsi (LL/RR) deviation vs Front 1-oct smooth ref (dB)
};

// 3-pass Huber/Cauchy IRLS local-linear regression in log2(f) space (clamped >= minHz):
//   - Zero slope/edge bias at 25 Hz on sloping house curves (e.g. +9 dB Dirac ART / Harman shelf)
//   - Robustly downweights narrow room mode peaks (> +1.8 dB) and SBIR cancellation nulls (< -2.0 dB)
//     so peaks/nulls never drag the baseline target curve and create halo errors.
inline std::vector<double> robustLogLinearBaseline (const std::vector<double>& v, double binHz,
                                                    double minHz = 22.0, double maxHz = 1600.0,
                                                    double halfOct = 0.65)
{
    const int sz = (int) v.size();
    std::vector<double> ref = v;
    if (sz < 8 || binHz <= 0.0) return ref;
    const int minK = std::clamp ((int) std::ceil (minHz / binHz), 1, sz - 1);
    const int maxK = std::clamp ((int) std::ceil (maxHz / binHz), minK, sz - 1);

    std::vector<double> u ((size_t) sz, 0.0);
    for (int k = 1; k < sz; ++k) u[(size_t) k] = std::log2 ((double) k * binHz);
    const double rBase = std::pow (2.0, halfOct);
    const double rEdge = std::pow (2.0, 1.35 * halfOct);

    std::vector<double> rob ((size_t) sz, 1.0);
    for (int it = 0; it < 3; ++it)
    {
        std::vector<double> out = ref;
        for (int k = minK; k <= maxK; ++k)
        {
            const double uk = u[(size_t) k];
            const int lo = std::max (minK, (int) std::floor ((double) k / rBase));
            int hi = std::min (sz - 1, (int) std::ceil ((double) k * rBase));
            if (uk - u[(size_t) lo] < 0.45 * halfOct)
                hi = std::min (sz - 1, (int) std::ceil ((double) k * rEdge));
            const double span = std::max ({ halfOct, uk - u[(size_t) lo], u[(size_t) hi] - uk, 1.0e-6 });
            const double invSpan = 1.0 / (span * 1.05);
            const int stride = std::max (1, (hi - lo) / 160);

            double s0 = 0.0, s1 = 0.0, s2 = 0.0, sy0 = 0.0, sy1 = 0.0;
            for (int j = lo; j <= hi; j += stride)
            {
                const double du = u[(size_t) j] - uk;
                const double t  = std::min (1.0, std::abs (du) * invSpan);
                const double omt = 1.0 - t * t * t;
                const double wk = (omt * omt * omt) * ((double) stride / (double) j) * rob[(size_t) j];
                const double yj = v[(size_t) j];
                s0  += wk;
                s1  += wk * du;
                s2  += wk * du * du;
                sy0 += wk * yj;
                sy1 += wk * du * yj;
            }
            const double det = s0 * s2 - s1 * s1;
            if (det > 1.0e-18)      out[(size_t) k] = (s2 * sy0 - s1 * sy1) / det;
            else if (s0 > 1.0e-18)  out[(size_t) k] = sy0 / s0;
            else                    out[(size_t) k] = v[(size_t) k];
        }
        for (int k = 0; k < minK; ++k) out[(size_t) k] = out[(size_t) minK];
        ref = std::move (out);
        if (it < 2)
        {
            for (int k = minK; k <= maxK; ++k)
            {
                const double e = v[(size_t) k] - ref[(size_t) k];
                if (e > 1.8)
                {
                    const double d = (e - 1.8) / 1.2;
                    rob[(size_t) k] = 1.0 / (1.0 + d * d);
                }
                else if (e < -2.0)
                {
                    const double d = (-e - 2.0) / 1.2;
                    rob[(size_t) k] = 1.0 / (1.0 + d * d);
                }
                else
                {
                    rob[(size_t) k] = 1.0;
                }
            }
        }
    }
    return ref;
}

// Frequency-adaptive log-Gaussian smoothing (clamped >= minHz):
// 1/12-octave FWHM below 110 Hz (preserves sharp Q=8..15 low-frequency room modes),
// transitioning smoothly to 1/6-octave FWHM above 220 Hz (smooth & stable against head movement).
inline std::vector<double> adaptiveGaussianSmooth (const std::vector<double>& v, double binHz,
                                                   double minHz = 22.0, double maxHz = 1600.0)
{
    const int sz = (int) v.size();
    std::vector<double> out = v;
    if (sz < 8 || binHz <= 0.0) return out;
    const int minK = std::clamp ((int) std::ceil (minHz / binHz), 1, sz - 1);
    const int maxK = std::clamp ((int) std::ceil (maxHz / binHz), minK, sz - 1);

    std::vector<double> u ((size_t) sz, 0.0);
    for (int k = 1; k < sz; ++k) u[(size_t) k] = std::log2 ((double) k * binHz);

    for (int k = minK; k <= maxK; ++k)
    {
        const double f = (double) k * binHz;
        const double t = std::clamp (std::log2 (std::max (f, 1.0) / 110.0) / std::log2 (220.0 / 110.0), 0.0, 1.0);
        const double fwhm  = (1.0 / 12.0) * (1.0 - t) + (1.0 / 6.0) * t;
        const double sigma = fwhm / 2.354820045;
        const double r     = std::pow (2.0, 2.6 * sigma);
        const int lo = std::max (minK, (int) std::floor ((double) k / r));
        const int hi = std::min (sz - 1, (int) std::ceil ((double) k * r));
        const int stride = std::max (1, (hi - lo) / 128);
        const double uk = u[(size_t) k];
        double num = 0.0, den = 0.0;
        for (int j = lo; j <= hi; j += stride)
        {
            const double z  = (u[(size_t) j] - uk) / sigma;
            const double wk = std::exp (-0.5 * z * z) * ((double) stride / (double) j);
            num += wk * v[(size_t) j];
            den += wk;
        }
        out[(size_t) k] = den > 1.0e-18 ? (num / den) : v[(size_t) k];
    }
    for (int k = 0; k < minK; ++k) out[(size_t) k] = out[(size_t) minK];
    return out;
}

inline double octaveRamp (double f, double lo, double hi);

// Forward helper for extracting 54-bin 1/12-octave room deviation maps from 150-450 ms 4-channel IRs.
// Room EQ v2:
//   - Psychoacoustic Frequency-Dependent Windowing (450 ms <= 80 Hz -> 220 ms @ 180 Hz -> 140 ms >= 360 Hz)
//     when long 450 ms room IRs are supplied; uses full available tail (up to 166 ms) on 170 ms XTCL IRs.
//   - Full 4-path incoherent stereo power (0.25*(|S0|^2+|S1|^2+|S2|^2+|S3|^2)): yaw-invariant, captures
//     both ears' room energy without ipsilateral-only SBIR distortion.
//   - Single-scalar 4-path incoherent 500-1800 Hz gain normalization per sitting: eliminates the 400-1000 Hz
//     head-ITD / desk-comb offM bias and keeps Front + all off-center poses in one exact gain frame.
//   - Multi-sitting robust aggregation + Empirical-Bayes repeatability shrinkage so one-off sub-80 Hz sweep
//     rumble or mic-seal glitches never generate bogus EQ filters while repeatable room modes stay 100% sharp.
inline bool extractRoomEqPoseMap (const std::vector<FrontResponses>& irSet, double fs,
                                  uint32_t kind, float xCm, float yCm, float zCm, float validLoHz,
                                  RoomEqPoseMap& outMap,
                                  const std::vector<double>* frontMidRefDb = nullptr,
                                  const std::vector<double>* frontStRefDb  = nullptr,
                                  std::vector<double>* outFrontMidRefDb    = nullptr,
                                  std::vector<double>* outFrontStRefDb     = nullptr,
                                  std::array<float, kRoomEqBins>* outTargetCurveDb = nullptr)
{
    if (irSet.empty() || fs < 8000.0) return false;
    for (const auto& fr : irSet)
        if (fr.h[0].size() < 256 || fr.h[1].size() < 256 || fr.h[2].size() < 256 || fr.h[3].size() < 256)
            return false;

    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int N = 32768 * scale;    // 1.465 Hz/bin @ 48..384 kHz (682.7 ms FFT frame -> zero wrap for 450 ms FDW)
    const int H = N / 2 + 1;
    const double binHz = fs / (double) N;
    const int preDir   = (int) std::lround (2.0e-3 * fs);
    const int preFade  = std::max (4, (int) std::lround (1.5e-3 * fs));

    auto findPk = [] (const std::vector<float>& h) -> int
    {
        int pk = 0; float mx = 0.0f;
        for (size_t i = 0; i < h.size(); ++i)
            if (std::abs (h[i]) > mx) { mx = std::abs (h[i]); pk = (int) i; }
        return pk;
    };

    // Precompute FDW power-blending curves across [0..H-1]
    std::vector<double> wFdwLong ((size_t) H, 0.0), wFdwMid ((size_t) H, 0.0), wFdwShort ((size_t) H, 1.0);
    for (int k = 1; k < H; ++k)
    {
        const double f  = (double) k * binHz;
        const double wL = 1.0 - octaveRamp (f, 80.0, 180.0);
        const double wS = octaveRamp (f, 180.0, 360.0);
        const double wM = std::max (0.0, 1.0 - wL - wS);
        wFdwLong[(size_t) k]  = wL;
        wFdwMid[(size_t) k]   = wM;
        wFdwShort[(size_t) k] = wS;
    }
    wFdwLong[0] = 1.0; wFdwMid[0] = 0.0; wFdwShort[0] = 0.0;

    auto evalWindowPower = [&] (const FrontResponses& fr, int st, int pkMax, double winMs, double taperMs,
                                std::vector<double>& outPMid, std::vector<double>& outPSt)
    {
        const int endRef = pkMax + (int) std::lround (winMs * 1.0e-3 * fs);
        const int tapS   = (int) std::lround (taperMs * 1.0e-3 * fs);
        std::array<std::vector<cd>, 4> S;
        for (int q = 0; q < 4; ++q)
        {
            const auto& ir = fr.h[(size_t) q];
            const int en   = std::min ((int) ir.size(), endRef);
            const int len  = std::min (N, std::max (0, en - st));
            const int tap  = std::min (tapS, std::max (4, len / 4));
            const int pf   = std::min (preFade, std::max (0, len / 8));
            std::vector<cd> X ((size_t) N, 0.0);
            for (int i = 0; i < len; ++i)
            {
                double w = 1.0;
                if (i < pf && st > 0)
                    w *= 0.5 - 0.5 * std::cos (kPi * (double) i / (double) pf);
                if (i >= len - tap)
                    w *= 0.5 + 0.5 * std::cos (kPi * (double) (i - (len - tap)) / (double) tap);
                X[(size_t) i] = (double) ir[(size_t) (st + i)] * w;
            }
            fft (X, false);
            X.resize ((size_t) H);
            S[(size_t) q] = std::move (X);
        }
        outPMid.assign ((size_t) H, 0.0);
        outPSt.assign  ((size_t) H, 0.0);
        for (int k = 0; k < H; ++k)
        {
            const cd eL = S[0][(size_t) k] + S[2][(size_t) k];
            const cd eR = S[1][(size_t) k] + S[3][(size_t) k];
            outPMid[(size_t) k] = 0.5  * (std::norm (eL) + std::norm (eR));
            outPSt[(size_t) k]  = 0.25 * (std::norm (S[0][(size_t) k]) + std::norm (S[1][(size_t) k])
                                        + std::norm (S[2][(size_t) k]) + std::norm (S[3][(size_t) k]));
        }
    };

    const size_t nSit = irSet.size();
    std::vector<std::vector<double>> sitMidDb (nSit, std::vector<double> ((size_t) H, 0.0));
    std::vector<std::vector<double>> sitStDb  (nSit, std::vector<double> ((size_t) H, 0.0));

    for (size_t s = 0; s < nSit; ++s)
    {
        const auto& fr  = irSet[s];
        const int pk0   = findPk (fr.h[0]);
        const int pk3   = findPk (fr.h[3]);
        const int st    = std::max (0, std::min (pk0, pk3) - preDir);
        const int pkMax = std::max (pk0, pk3);
        int minIrLen = (int) fr.h[0].size();
        for (int q = 1; q < 4; ++q) minIrLen = std::min (minIrLen, (int) fr.h[(size_t) q].size());
        const double availTailMs = (double) std::max (0, minIrLen - pkMax) / fs * 1000.0;

        std::vector<double> pMid ((size_t) H, 0.0), pSt ((size_t) H, 0.0);
        if (availTailMs >= 300.0)
        {
            // Psychoacoustic 3-window FDW: 450 ms (<=80 Hz) -> 220 ms (180 Hz) -> 140 ms (>=360 Hz)
            const double longMs = std::min (450.0, availTailMs - 2.0);
            std::vector<double> pmL, psL, pmM, psM, pmS, psS;
            evalWindowPower (fr, st, pkMax, longMs, 40.0, pmL, psL);
            evalWindowPower (fr, st, pkMax, 220.0,  25.0, pmM, psM);
            evalWindowPower (fr, st, pkMax, 140.0,  15.0, pmS, psS);
            for (int k = 0; k < H; ++k)
            {
                pMid[(size_t) k] = wFdwLong[(size_t) k] * pmL[(size_t) k]
                                 + wFdwMid[(size_t) k]  * pmM[(size_t) k]
                                 + wFdwShort[(size_t) k]* pmS[(size_t) k];
                pSt[(size_t) k]  = wFdwLong[(size_t) k] * psL[(size_t) k]
                                 + wFdwMid[(size_t) k]  * psM[(size_t) k]
                                 + wFdwShort[(size_t) k]* psS[(size_t) k];
            }
        }
        else
        {
            // Standard 170 ms XTCL IR: use full available tail up to 166 ms with 18 ms raised-cosine taper
            const double useMs = std::clamp (availTailMs - 1.0, 20.0, 166.0);
            evalWindowPower (fr, st, pkMax, useMs, std::min (18.0, 0.2 * useMs), pMid, pSt);
        }

        // Single-scalar 4-path incoherent steady-state reference across 500-1800 Hz (log-weighted 1/k):
        // completely yaw-invariant, ITD-comb-free, and immune to 6 ms desk-reflection inflation!
        double refSum = 0.0, refW = 0.0;
        for (int k = 1; k < H; ++k)
        {
            const double f = (double) k * binHz;
            if (f >= 500.0 && f <= 1800.0)
            {
                const double wk = 1.0 / (double) k;
                refSum += wk * 10.0 * std::log10 (pSt[(size_t) k] + 1e-30);
                refW   += wk;
            }
        }
        const double incohRefDb = (refW > 1.0e-12) ? (refSum / refW) : 0.0;
        for (int k = 0; k < H; ++k)
        {
            sitMidDb[s][(size_t) k] = 10.0 * std::log10 (pMid[(size_t) k] + 1e-30) - incohRefDb;
            sitStDb[s][(size_t) k]  = 10.0 * std::log10 (pSt[(size_t) k]  + 1e-30) - incohRefDb;
        }
    }

    // Aggregate across sittings + estimate per-frequency repeatability spread for Empirical-Bayes shrinkage
    std::vector<double> midDb ((size_t) H, 0.0), stDb ((size_t) H, 0.0), rawSpread ((size_t) H, 0.0);
    if (nSit == 1)
    {
        midDb = sitMidDb[0];
        stDb  = sitStDb[0];
    }
    else if (nSit == 2)
    {
        for (int k = 0; k < H; ++k)
        {
            const double pM0 = std::pow (10.0, sitMidDb[0][(size_t) k] * 0.1);
            const double pM1 = std::pow (10.0, sitMidDb[1][(size_t) k] * 0.1);
            const double pS0 = std::pow (10.0, sitStDb[0][(size_t) k]  * 0.1);
            const double pS1 = std::pow (10.0, sitStDb[1][(size_t) k]  * 0.1);
            midDb[(size_t) k] = 10.0 * std::log10 (0.5 * (pM0 + pM1) + 1e-30);
            stDb[(size_t) k]  = 10.0 * std::log10 (0.5 * (pS0 + pS1) + 1e-30);
            rawSpread[(size_t) k] = 0.72 * std::abs (sitMidDb[0][(size_t) k] - sitMidDb[1][(size_t) k])
                                  + 0.28 * std::abs (sitStDb[0][(size_t) k]  - sitStDb[1][(size_t) k]);
        }
    }
    else
    {
        // >= 3 sittings (e.g. Front1 + Front2 + multi-day history): robust median + MAD rejects single-take outliers!
        std::vector<double> tmpM (nSit), tmpS (nSit), devM (nSit);
        auto medOf = [] (std::vector<double>& v) -> double
        {
            std::sort (v.begin(), v.end());
            const size_t n = v.size();
            return (n & 1u) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
        };
        for (int k = 0; k < H; ++k)
        {
            for (size_t s = 0; s < nSit; ++s)
            {
                tmpM[s] = sitMidDb[s][(size_t) k];
                tmpS[s] = sitStDb[s][(size_t) k];
            }
            const double mM = medOf (tmpM);
            const double mS = medOf (tmpS);
            midDb[(size_t) k] = mM;
            stDb[(size_t) k]  = mS;
            for (size_t s = 0; s < nSit; ++s)
                devM[s] = 0.72 * std::abs (sitMidDb[s][(size_t) k] - mM)
                        + 0.28 * std::abs (sitStDb[s][(size_t) k]  - mS);
            rawSpread[(size_t) k] = 1.4826 * medOf (devM);
        }
    }

    // Frequency-adaptive log-Gaussian smoothing (1/12-oct <= 110 Hz, 1/6-oct >= 220 Hz)
    // paired with 3-pass robust local-linear house-curve target (>= 22 Hz, zero slope bias & peak/null immunity).
    const auto midSm = adaptiveGaussianSmooth (midDb, binHz, 22.0, 1400.0);
    const auto stSm  = adaptiveGaussianSmooth (stDb,  binHz, 22.0, 1400.0);
    std::vector<double> spreadSm;
    if (nSit >= 2)
        spreadSm = adaptiveGaussianSmooth (rawSpread, binHz, 22.0, 1400.0);

    std::vector<double> localMidRef, localStRef;
    const std::vector<double>* useMidRef = frontMidRefDb;
    const std::vector<double>* useStRef  = frontStRefDb;
    if (useMidRef == nullptr || useMidRef->size() != (size_t) H)
    {
        localMidRef = robustLogLinearBaseline (midDb, binHz, 22.0, 1400.0, 0.70);
        useMidRef   = &localMidRef;
    }
    if (useStRef == nullptr || useStRef->size() != (size_t) H)
    {
        localStRef = robustLogLinearBaseline (stDb, binHz, 22.0, 1400.0, 0.70);
        useStRef   = &localStRef;
    }
    if (outFrontMidRefDb != nullptr) *outFrontMidRefDb = *useMidRef;
    if (outFrontStRefDb  != nullptr) *outFrontStRefDb  = *useStRef;

    auto sampleLin = [H, binHz] (const std::vector<double>& arr, double fHz) noexcept -> double
    {
        const double kf = std::clamp (fHz / binHz, 1.0, (double) (H - 1));
        const int k0 = std::clamp ((int) std::floor (kf), 1, H - 2);
        const double t = kf - (double) k0;
        return arr[(size_t) k0] * (1.0 - t) + arr[(size_t) (k0 + 1)] * t;
    };

    if (outTargetCurveDb != nullptr)
    {
        double ancM = 0.0, ancS = 0.0, ancW = 0.0;
        for (int k = 1; k < H; ++k)
        {
            const double f = (double) k * binHz;
            if (f >= 350.0 && f <= 550.0)
            {
                const double wk = 1.0 / (double) k;
                ancM += wk * (*useMidRef)[(size_t) k];
                ancS += wk * (*useStRef)[(size_t) k];
                ancW += wk;
            }
        }
        if (ancW > 1.0e-12) { ancM /= ancW; ancS /= ancW; }
        for (int b = 0; b < kRoomEqBins; ++b)
        {
            const double fb = roomEqBinFreqHz (b);
            const double tgt = 0.72 * (sampleLin (*useMidRef, fb) - ancM)
                             + 0.28 * (sampleLin (*useStRef,  fb) - ancS);
            (*outTargetCurveDb)[(size_t) b] = (float) std::clamp (std::isfinite (tgt) ? tgt : 0.0, -24.0, 24.0);
        }
    }

    outMap           = RoomEqPoseMap {};
    outMap.kind      = kind;
    outMap.xCm       = std::clamp (xCm, -65.0f, 65.0f);
    outMap.yCm       = std::clamp (yCm, -40.0f, 40.0f);
    outMap.zCm       = std::clamp (zCm, -60.0f, 90.0f);
    outMap.validLoHz = std::clamp (validLoHz, 20.0f, 250.0f);
    for (int b = 0; b < kRoomEqBins; ++b)
    {
        const double fb = roomEqBinFreqHz (b);
        double em = sampleLin (midSm, fb) - sampleLin (*useMidRef, fb);
        double es = sampleLin (stSm,  fb) - sampleLin (*useStRef,  fb);
        if (nSit >= 2 && ! spreadSm.empty())
        {
            const double sp     = sampleLin (spreadSm, fb);
            const double excess = std::max (0.0, sp - 0.85);
            const double wRep   = 1.0 / (1.0 + (excess / 1.8) * (excess / 1.8));
            em *= wRep;
            es *= wRep;
        }
        outMap.midErrDb[(size_t) b]    = (float) std::clamp (std::isfinite (em) ? em : 0.0, -24.0, 24.0);
        outMap.stereoErrDb[(size_t) b] = (float) std::clamp (std::isfinite (es) ? es : 0.0, -24.0, 24.0);
    }
    return true;
}

// Convenience wrapper: extracts the listener's preserved smooth 1-octave house curve (e.g. Dirac ART / Harman
// bass shelf) across the 54 Room EQ bins (25-534 Hz), anchored to 0.0 dB across 350-550 Hz.
inline bool extractRoomTargetCurveDb (const std::vector<FrontResponses>& irSet, double fs,
                                      std::array<float, kRoomEqBins>& outTargetDb)
{
    RoomEqPoseMap dummy;
    return extractRoomEqPoseMap (irSet, fs, 0u, 0.0f, 0.0f, 0.0f, 28.0f, dummy,
                                 nullptr, nullptr, nullptr, nullptr, &outTargetDb);
}

// Upgrades legacy XTCE v1 room-curve maps (which suffered from 400-1000 Hz head-ITD/desk-comb offM DC bias)
// or absent XTCE maps to zero-bias Room EQ v2 using the file's 150 ms XTCL longFront IRs.
// Shared by loadMeasuredSet() and meas::readXtch() so RawFile round-trips never re-stamp biased v1 maps as v2 (40-3).
inline void upgradeLegacyRoomEqPosesV1ToV2 (const std::vector<FrontResponses>& longFront, double fs,
                                            std::vector<RoomEqPoseMap>& roomEqPoses, uint32_t& ioVersion)
{
    if (longFront.empty() || fs < 8000.0 || (! roomEqPoses.empty() && ioVersion >= 2u))
        return;
    RoomEqPoseMap frontRm;
    if (! extractRoomEqPoseMap (longFront, fs, 0u, 0.0f, 0.0f, 0.0f, 28.0f, frontRm))
        return;
    if (roomEqPoses.empty())
    {
        roomEqPoses.push_back (std::move (frontRm));
        ioVersion = 2u;
        return;
    }
    double oldFrontBiasM = 0.0, oldFrontBiasS = 0.0;
    int biasCnt = 0;
    for (size_t idx = 0; idx < roomEqPoses.size(); ++idx)
    {
        if (roomEqPoses[idx].kind == 0u)
        {
            for (int b = 4; b <= 36; ++b)
            {
                oldFrontBiasM += (double) roomEqPoses[idx].midErrDb[(size_t) b]    - (double) frontRm.midErrDb[(size_t) b];
                oldFrontBiasS += (double) roomEqPoses[idx].stereoErrDb[(size_t) b] - (double) frontRm.stereoErrDb[(size_t) b];
                ++biasCnt;
            }
            roomEqPoses[idx] = frontRm;
            break;
        }
    }
    if (biasCnt > 0)
    {
        oldFrontBiasM /= (double) biasCnt;
        oldFrontBiasS /= (double) biasCnt;
        for (auto& rm : roomEqPoses)
        {
            if (rm.kind == 0u) continue;
            double msDiff = 0.0; int msCnt = 0;
            for (int b = 4; b <= 24; ++b) { msDiff += (double) rm.midErrDb[(size_t) b] - (double) rm.stereoErrDb[(size_t) b]; ++msCnt; }
            const double extraMidBias = (msCnt > 0) ? std::clamp (msDiff / (double) msCnt, -2.5, 2.5) : 0.0;
            for (int b = 0; b < kRoomEqBins; ++b)
            {
                rm.midErrDb[(size_t) b]    = (float) std::clamp ((double) rm.midErrDb[(size_t) b]    - oldFrontBiasM - extraMidBias, -24.0, 24.0);
                rm.stereoErrDb[(size_t) b] = (float) std::clamp ((double) rm.stereoErrDb[(size_t) b] - oldFrontBiasS,                -24.0, 24.0);
            }
        }
    }
    else
    {
        // Legacy XTCE v1 lacked a Front entry, so off-center v1 bias cannot be removed: keep only the unbiased v2 Front map.
        roomEqPoses = { std::move (frontRm) };
    }
    ioVersion = 2u;
}

struct MeasuredSet
{
    std::vector<FrontResponses> front;       // own-ear v2 files: 6 ms front positions of every sitting in the file
    std::vector<FrontResponses> longFront;   // XTCL trailer: 150 ms front positions, same sitting order as front
    double cachedFineBinHz = 0.0;            // XTCF trailer: precomputed default choice-3 fit at gridFs
    std::vector<cd> cachedFineHL, cachedFineHR;
    std::vector<CachedPoseSpectrum> cachedPoses; // XTPM trailer: precomputed off-center pose spectra for head tracking
    ClosedLoopResidual closedLoopResidual;       // XTCR trailer (v1.8.0): reversible coherent 2nd-stage multiplicative residual
    std::vector<RoomEqPoseMap> roomEqPoses;      // XTCE trailer (v1/v2): compact 54-bin 3D spatial room-acoustics map (25-534 Hz)
    uint32_t roomEqVersion = 0;                  // 0=none, 1=legacy XTCE v1, 2=Room EQ v2 (FDW + 4-path incoh + EB shrinkage)
    uint32_t micCalMask    = 0;                  // XTCM trailer: bit0=Left cal baked, bit1=Right cal baked (prevents double-cal!)
    uint64_t micCalHashL   = 0;
    uint64_t micCalHashR   = 0;
    double poseHalfAngleDeg = 25.9;              // XTPG trailer (or first subject |az| fallback): angle baked into XTPM
    double poseDistCm       = 200.0;             // XTPG trailer (or 200 cm legacy fallback): speaker distance baked into XTPM
    bool   hasPoseGeometry  = false;             // true when explicit XTPG trailer was present in the file
    double autoHalfAngleDeg = 25.9;              // XTPG v2 trailer: pure auto-estimated speaker half-angle (distinct from manual baked)
    double autoDistCm       = 200.0;             // XTPG v2 trailer: pure auto-estimated speaker distance
    bool   hasAutoGeometry  = false;             // true when XTPG v2 carried a valid auto-estimated speaker geometry
    std::vector<FrontResponses>     historyFront;     // optional rolling multi-day 6 ms front archive (room-history.bin)
    std::vector<FrontResponses>     historyLongFront; // optional rolling multi-day 150 ms front archive (room-history.bin)
    std::vector<CachedPoseSpectrum> historyPoses;     // LF06 (XTRH v2): lag-aligned multi-day off-center XTPM pose archive
    double frontItdUs       = 0.0;               // mean low-frequency front ITD (200-800 Hz, us) for legacy .xtch auto fallback
    int sittings = 0;                        // how many sittings they come from (0: none usable)
    double gridFs = 48000.0;
    int gridN = 4096;
    bool ownEars = false;   // an in-ear measurement (loaded with geometricSides): see kOwnEarsPhaseTaperHz
    bool perEar = false;    // every subject has xLogMag.. (an own-ear XTCH v2 file)
    std::vector<MeasuredSubject> subjects;

    bool empty() const { return subjects.empty(); }

    // one of the per-ear ratios of a subject at fHz (log-magnitude and unwrapped phase interpolated)
    cd ratio (const std::vector<float>& lm, const std::vector<float>& ph, double fHz) const
    {
        const double binF = std::clamp (fHz / gridFs * gridN, 0.0, gridN / 2.0 - 1.001);
        const int b0 = (int) binF; const double fb = binF - b0;
        return std::polar (std::exp ((1.0 - fb) * lm[(size_t) b0] + fb * lm[(size_t) b0 + 1]),
                           (1.0 - fb) * ph[(size_t) b0] + fb * ph[(size_t) b0 + 1]);
    }

    // freqScale > 1 emulates a larger head (Middlebrooks 1999): G_big(f) = G_subject(f * scale)
    cd G (const MeasuredSubject& s, double fHz, double halfAngleDeg, double freqScale = 1.0) const
    {
        fHz *= freqScale;
        const double binF = std::clamp (fHz / gridFs * gridN, 0.0, gridN / 2.0 - 1.001);
        const int b0 = (int) binF; const double fb = binF - b0;
        const auto& az = s.azDeg;
        const double a = std::clamp (halfAngleDeg, az.front(), az.back());
        size_t i1 = 1;
        while (i1 < az.size() - 1 && az[i1] < a) ++i1;
        const size_t i0 = az.size() > 1 ? i1 - 1 : 0;
        if (az.size() == 1) i1 = 0;
        const double fa = (i1 == i0) ? 0.0 : (a - az[i0]) / (az[i1] - az[i0]);
        auto at = [&] (const std::vector<std::vector<float>>& t, size_t ai)
        { return (1.0 - fb) * t[ai][(size_t) b0] + fb * t[ai][(size_t) b0 + 1]; };
        const double lm = (1.0 - fa) * at (s.logMag, i0) + fa * at (s.logMag, i1);
        const double ph = (1.0 - fa) * at (s.phase, i0) + fa * at (s.phase, i1);
        return std::polar (std::exp (lm), ph);
    }
};

// The half-angle written in an ear file, as it is to be used. Only one that its measurement cannot have come to gives way to the
// arrival times: the narrow 45 s scans of v1.8.0 (poses from kind 16 on) wrote 17.1 for some 30 degrees. A measurement in nine poses
// may come to 13.6 degrees off, and these arrival times differ from its own by up to 9. (Until 2026-12-31 the scans' limit held for both.)
inline double storedHalfAngleDeg (const MeasuredSet& ears) noexcept
{
    if (ears.frontItdUs < 90.0)
        return ears.autoHalfAngleDeg;
    bool scan = false;
    for (const auto& q : ears.cachedPoses)
        scan = scan || q.kind >= 16u;
    const double byItd = woodworthAngleDegFromItdUs (ears.frontItdUs);
    return std::abs (ears.autoHalfAngleDeg - byItd) > (scan ? 10.0 : kStepsAngleShare * kStepsVsItdMaxDeg + 0.4) ? byItd : ears.autoHalfAngleDeg;
}

inline float ownEarPositionWeight (int n);
inline double ownEarPerEarWeight (int position);
constexpr uint32_t kFineCacheTagLegacy = 0x4C463033u;   // "LF03" (legacy files: front auto-upgraded from XTCL, XTPM poses phase-aligned)
constexpr uint32_t kFineCacheTagLF04   = 0x4C463034u;   // "LF04" (v1.4-v1.8 files: front auto-upgraded to latest, XTPM preserved)
constexpr uint32_t kFineCacheTagLF05   = 0x4C463035u;   // "LF05" (v1.9-v1.15 files: front auto-upgraded to LF06 early-reflection subband 3, XTPM preserved)
constexpr uint32_t kFineCacheTag       = 0x4C463036u;   // "LF06" (v1.16.0: coherent 1.5-12 ms early-reflection subband 3 + 6 ms direct-mag cone)

// geometricSides: combine the left-source and right-source interaural ratios by their geometric
// mean instead of the arithmetic mean. For in-ear measurements this cancels a sensitivity / phase
// mismatch between the two microphones exactly (it multiplies one side's ratio and divides the other's).
// It also marks an own-ear file: positions named "MyEars-<n>" get ownEarPositionWeight (n).
// smoothOctaves: width of the smoothing of the measured responses and ratios (1/6 octave; the "BACCH
// style" own-ear choice reads the same file a second time with kExactSpotOctaves).
inline bool loadMeasuredSet (const void* data, size_t size, MeasuredSet& out, bool geometricSides = false,
                             double smoothOctaves = 1.0 / 6.0)
{
    const auto* p = static_cast<const uint8_t*> (data);
    const uint8_t* end = p + size;
    auto rd = [&] (void* dst, size_t n) { if (p + n > end) return false; std::memcpy (dst, p, n); p += n; return true; };
    char magic[4]; uint32_t version, fs, taps, nSub;
    if (! rd (magic, 4) || std::memcmp (magic, "XTCH", 4) != 0) return false;
    if (! rd (&version, 4) || (version != 1 && version != 2) || ! rd (&fs, 4) || ! rd (&taps, 4) || ! rd (&nSub, 4)) return false;

    out = MeasuredSet();
    out.ownEars = geometricSides;
    out.gridFs = fs;
    out.gridN = 1;
    while (out.gridN < (int) std::max<uint32_t> (taps * 4, 2048)) out.gridN *= 2;
    const int N = out.gridN, H = N / 2 + 1;

    int lastSitting = -1;
    bool gotFallbackAngle = false;
    for (uint32_t s = 0; s < nSub; ++s)
    {
        uint32_t nameLen, nAz; float prio;
        if (! rd (&nameLen, 4) || nameLen > 256) return false;
        std::string name (nameLen, ' ');
        if (! rd (name.data(), nameLen) || ! rd (&prio, 4) || ! rd (&nAz, 4)) return false;
        // own-ear files name their positions "MyEars-<n>" and store priority 1: weight them by posture
        if (geometricSides && prio == 1.0f && name.rfind ("MyEars-", 0) == 0)
            prio = ownEarPositionWeight (std::atoi (name.c_str() + 7));

        struct Raw { double az; std::vector<float> l, r; };
        std::vector<Raw> raw (nAz);
        for (auto& r : raw)
        {
            float az; r.l.resize (taps); r.r.resize (taps);
            if (! rd (&az, 4) || ! rd (r.l.data(), taps * 4) || ! rd (r.r.data(), taps * 4)) return false;
            r.az = az;
        }
        if (geometricSides && ! gotFallbackAngle && ! raw.empty() && std::abs (raw[0].az) >= 5.0)
        {
            out.poseHalfAngleDeg = std::clamp (std::abs (raw[0].az), 8.0, 55.0);
            gotFallbackAngle = true;
        }
        if (geometricSides)
        {
            // raw front responses of this sitting and of the earlier ones (see kEarlierPrefix)
            const bool earlier = name.rfind (kEarlierPrefix, 0) == 0;
            const size_t dash = name.rfind ('-');
            const int position = dash == std::string::npos || (! earlier && name.rfind ("MyEars-", 0) != 0) ? 0 : std::atoi (name.c_str() + dash + 1);
            if (version == 2 && nAz == 2 && raw[0].az * raw[1].az < 0.0 && ownEarPerEarWeight (position) > 0.0)
            {
                const Raw& l = raw[raw[0].az > 0.0 ? 0 : 1];
                const Raw& r = raw[raw[0].az > 0.0 ? 1 : 0];
                out.front.push_back ({ { l.l, l.r, r.l, r.r } });
                const int sitting = earlier ? std::atoi (name.c_str() + std::strlen (kEarlierPrefix)) : 0;
                if (sitting != lastSitting) ++out.sittings;
                lastSitting = sitting;
            }
            if (earlier) continue;
        }
        auto spectrum = [&] (const std::vector<float>& h)
        {
            std::vector<cd> x ((size_t) N, 0.0);
            for (size_t i = 0; i < h.size(); ++i) x[i] = h[i];
            fft (x, false);
            return x;
        };
        auto findAz = [&] (double az) -> const Raw*
        {
            for (auto& r : raw) if (std::abs (r.az - az) < 0.25) return &r;
            return nullptr;
        };

        MeasuredSubject subj; subj.name = name; subj.priority = prio;
        if (geometricSides && name.rfind ("MyEars-", 0) == 0) subj.position = std::atoi (name.c_str() + 7);
        std::vector<double> halves;
        for (auto& r : raw) if (r.az >= -0.01 && r.az <= 90.01) halves.push_back (std::round (r.az * 4.0) / 4.0);
        std::sort (halves.begin(), halves.end());
        halves.erase (std::unique (halves.begin(), halves.end()), halves.end());

        for (double a : halves)
        {
            std::vector<cd> gAcc ((size_t) H, 0.0), gSide[2]; int nAcc = 0;
            // source on the left (+a): ipsi = left ear, contra = right ear; mirror for the right side (-a)
            for (int side = 0; side < 2; ++side)
            {
                const Raw* r = findAz (side == 0 ? a : -a);
                if (r == nullptr) continue;
                const auto L = spectrum (r->l), R = spectrum (r->r);
                const auto& ip = side == 0 ? L : R;
                const auto& co = side == 0 ? R : L;
                double meanPow = 0; for (int k = 0; k < H; ++k) meanPow += std::norm (ip[(size_t) k]); meanPow /= H;
                gSide[side].resize ((size_t) H);
                for (int k = 0; k < H; ++k)
                {
                    gSide[side][(size_t) k] = co[(size_t) k] * std::conj (ip[(size_t) k]) / (std::norm (ip[(size_t) k]) + 1e-3 * meanPow);
                    gAcc[(size_t) k] += gSide[side][(size_t) k];
                }
                ++nAcc;
            }
            if (nAcc == 0) continue;
            if (geometricSides && nAcc == 2)
                for (int k = 0; k < H; ++k)
                {
                    // sqrt (g1 g2), the root on the same side as g1 + g2
                    const cd g1 = gSide[0][(size_t) k], g2 = gSide[1][(size_t) k];
                    cd r = std::sqrt (g1 * g2);
                    if (std::abs (r - 0.5 * (g1 + g2)) > std::abs (-r - 0.5 * (g1 + g2))) r = -r;
                    gAcc[(size_t) k] = 2.0 * r;   // divided by nAcc below
                }
            std::vector<float> lm ((size_t) H), ph ((size_t) H);
            double prev = 0.0, unwrap = 0.0;
            for (int k = 0; k < H; ++k)
            {
                const cd g = gAcc[(size_t) k] / double (nAcc);
                lm[(size_t) k] = (float) std::log (std::max (std::abs (g), 1e-6));
                const double argG = std::arg (g);
                if (k > 0)
                {
                    double d = argG - prev;
                    while (d > kPi) d -= 2 * kPi;
                    while (d < -kPi) d += 2 * kPi;
                    unwrap += d;
                }
                else unwrap = argG;
                prev = argG;
                ph[(size_t) k] = (float) unwrap;
            }
            // 1/6-octave smoothing (smoothOctaves; log-magnitude and unwrapped phase): removes individual
            // pinna/torso fine structure that no single filter could match anyway.
            auto smooth = [&] (const std::vector<float>& v)
            {
                std::vector<double> cum ((size_t) H + 1, 0.0);
                for (int k = 0; k < H; ++k) cum[(size_t) k + 1] = cum[(size_t) k] + v[(size_t) k];
                std::vector<float> o ((size_t) H);
                const double r = std::pow (2.0, 0.5 * smoothOctaves);
                for (int k = 0; k < H; ++k)
                {
                    const int lo = std::max (0, (int) std::floor (k / r)), hi = std::min (H - 1, (int) std::ceil (k * r));
                    o[(size_t) k] = (float) ((cum[(size_t) hi + 1] - cum[(size_t) lo]) / double (hi - lo + 1));
                }
                return o;
            };
            lm = smooth (lm);
            if (! geometricSides) ph = smooth (ph);
            else
            {
                // Own-ear measurements are taken in a room: reflections put notches in the ipsilateral
                // response, the per-bin phase of contra/ipsi jumps there and unwrapping picks +-2 pi
                // at random. The mean of that unwrapped phase bent the smoothed ratio (2026-12-17: the
                // own-ear filter lost to the generic model at 1-1.6 kHz on the very ears it was made
                // from). Here the phase is the circular mean (direction of the summed unit phasors),
                // unwrapped afterwards, when it is smooth. Lab HRTF sets keep the old path unchanged.
                std::vector<cd> cu ((size_t) H + 1, 0.0);
                for (int k = 0; k < H; ++k)
                    cu[(size_t) k + 1] = cu[(size_t) k] + std::polar (1.0, (double) ph[(size_t) k]);
                const double r = std::pow (2.0, 0.5 * smoothOctaves);
                double prevA = 0.0, acc = 0.0;
                for (int k = 0; k < H; ++k)
                {
                    const int lo = std::max (0, (int) std::floor (k / r)), hi = std::min (H - 1, (int) std::ceil (k * r));
                    const double ang = std::arg (cu[(size_t) hi + 1] - cu[(size_t) lo]);
                    if (k == 0) acc = ang;
                    else { double d = ang - prevA; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi; acc += d; }
                    prevA = ang; ph[(size_t) k] = (float) acc;
                }
            }
            subj.azDeg.push_back (a); subj.logMag.push_back (std::move (lm)); subj.phase.push_back (std::move (ph));

            // per-ear ratios (own-ear v2 files, one speaker angle): smoothed like the geometric G above
            if (version == 2 && geometricSides && nAcc == 2 && halves.size() == 1)
            {
                const auto Ll = spectrum (findAz (a)->l), Lr = spectrum (findAz (a)->r);     // left speaker
                const auto Rl = spectrum (findAz (-a)->l), Rr = spectrum (findAz (-a)->r);   // right speaker
                auto ratioOf = [&] (const std::vector<cd>& num, const std::vector<cd>& den, std::vector<float>& lmO, std::vector<float>& phO)
                {
                    double meanPow = 0; for (int k = 0; k < H; ++k) meanPow += std::norm (den[(size_t) k]); meanPow /= H;
                    std::vector<float> l ((size_t) H);
                    std::vector<cd> cu ((size_t) H + 1, 0.0);
                    for (int k = 0; k < H; ++k)
                    {
                        const cd g = num[(size_t) k] * std::conj (den[(size_t) k]) / (std::norm (den[(size_t) k]) + 1e-3 * meanPow);
                        l[(size_t) k] = (float) std::log (std::max (std::abs (g), 1e-6));
                        cu[(size_t) k + 1] = cu[(size_t) k] + (std::abs (g) > 1e-12 ? g / std::abs (g) : cd (1.0));
                    }
                    lmO = smooth (l);
                    phO.assign ((size_t) H, 0.0f);
                    const double r = std::pow (2.0, 0.5 * smoothOctaves);
                    double prevA = 0.0, acc = 0.0;
                    for (int k = 0; k < H; ++k)
                    {
                        const int lo = std::max (0, (int) std::floor (k / r)), hi = std::min (H - 1, (int) std::ceil (k * r));
                        const double ang = std::arg (cu[(size_t) hi + 1] - cu[(size_t) lo]);
                        if (k == 0) acc = ang;
                        else { double d = ang - prevA; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi; acc += d; }
                        prevA = ang; phO[(size_t) k] = (float) acc;
                    }
                };
                ratioOf (Rl, Ll, subj.xLogMag, subj.xPhase);
                ratioOf (Lr, Rr, subj.yLogMag, subj.yPhase);
            }
        }
        if (subj.azDeg.empty()) continue;

        // Head size from the low-frequency interaural delay at 30°, relative to the sphere
        // model measured the same way (phase slope 200-800 Hz).
        auto sphereDelay = [] (double a)
        {
            double ph = 0, prev = std::arg (sphereGBrownDuda (2 * kPi * 200.0, 30.0, 1.5, a, 10.0)), start = prev;
            for (double f = 210.0; f <= 800.0; f += 10.0)
            {
                const double cur = std::arg (sphereGBrownDuda (2 * kPi * f, 30.0, 1.5, a, 10.0));
                double d = cur - prev; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi;
                ph += d; prev = cur;
            }
            (void) start;
            return -ph / (2 * kPi * 600.0);
        };
        const MeasuredSet& self = out;
        const double phLo = std::arg (self.G (subj, 200.0, 30.0)), phHi = phLo + [&]
        {
            double acc = 0, prev = phLo;
            for (double f = 210.0; f <= 800.0; f += 10.0)
            {
                const double cur = std::arg (self.G (subj, f, 30.0));
                double d = cur - prev; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi;
                acc += d; prev = cur;
            }
            return acc;
        }();
        const double measDelay = -(phHi - phLo) / (2 * kPi * 600.0);
        const double ref = sphereDelay (0.09);
        subj.radiusM = std::clamp (0.09 * measDelay / ref, 0.07, 0.12);
        subj.dummyHead = name.find (" D") != std::string::npos && name.size() >= 2 && name[name.size() - 2] == 'D';
        out.subjects.push_back (std::move (subj));
    }
    {
        double fItdSum = 0.0; int fItdCnt = 0;
        double anyItdSum = 0.0; int anyItdCnt = 0;
        for (const auto& s : out.subjects)
        {
            if (s.azDeg.empty()) continue;
            const double phLo = std::arg (out.G (s, 200.0, s.azDeg[0]));
            double acc = 0.0, prev = phLo;
            for (double f = 210.0; f <= 800.0; f += 10.0)
            {
                const double cur = std::arg (out.G (s, f, s.azDeg[0]));
                double d = cur - prev; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi;
                acc += d; prev = cur;
            }
            const double itdUs = -acc / (2.0 * kPi * 600.0) * 1.0e6;
            if (itdUs > 60.0 && itdUs < 650.0)
            {
                if (s.name.rfind ("MyEars-", 0) == 0 && (s.position == 1 || s.position == 5))
                { fItdSum += itdUs; ++fItdCnt; }
                if (s.name.rfind (kEarlierPrefix, 0) != 0)
                { anyItdSum += itdUs; ++anyItdCnt; }
            }
        }
        out.frontItdUs = fItdCnt > 0 ? (fItdSum / (double) fItdCnt)
                       : anyItdCnt > 0 ? (anyItdSum / (double) anyItdCnt) : 0.0;
    }
    out.perEar = ! out.subjects.empty();
    for (const auto& s : out.subjects) out.perEar = out.perEar && ! s.xLogMag.empty();

    // Optional trailers behind XTCH (choices 0-2 read only XTCH above and stay bit-identical):
    //   "XTCL" v1: u32 longTaps, u32 nFront, nFront * 4 * f32[longTaps] (150 ms front responses)
    //   "XTCF" v1: u32 algoTag, f64 binHz, u32 nBins, 2 * nBins * { f32 re, f32 im } (precomputed choice-3 fit)
    if (geometricSides && version == 2 && ! out.front.empty() && end - p >= 16 && std::memcmp (p, "XTCL", 4) == 0)
    {
        p += 4;
        uint32_t lver = 0, ltaps = 0, nFront = 0;
        if (rd (&lver, 4) && rd (&ltaps, 4) && rd (&nFront, 4)
            && lver == 1 && ltaps > 0 && ltaps <= 65536 && nFront == (uint32_t) out.front.size()
            && (size_t) (end - p) >= (size_t) nFront * 4 * (size_t) ltaps * 4)
        {
            out.longFront.resize (nFront);
            for (uint32_t i = 0; i < nFront; ++i)
                for (size_t q = 0; q < 4; ++q)
                {
                    out.longFront[i].h[q].resize (ltaps);
                    rd (out.longFront[i].h[q].data(), (size_t) ltaps * 4);
                }
        }
        else p = end;
    }
    if (geometricSides && version == 2 && end - p >= 24 && std::memcmp (p, "XTCF", 4) == 0)
    {
        p += 4;
        uint32_t fver = 0, tag = 0, nBins = 0; double binHz = 0.0;
        if (rd (&fver, 4) && rd (&tag, 4) && rd (&binHz, 8) && rd (&nBins, 4)
            && fver == 1 && (tag == kFineCacheTag || tag == kFineCacheTagLF05 || tag == kFineCacheTagLF04 || tag == kFineCacheTagLegacy)
            && binHz > 0.0 && nBins > 0 && nBins <= 131073
            && (size_t) (end - p) >= (size_t) nBins * 16)
        {
            const bool acceptCache = (tag == kFineCacheTag) || out.longFront.empty();
            if (acceptCache)
            {
                out.cachedFineBinHz = binHz;
                out.cachedFineHL.resize (nBins);
                out.cachedFineHR.resize (nBins);
                for (auto* dst : { &out.cachedFineHL, &out.cachedFineHR })
                    for (uint32_t k = 0; k < nBins; ++k)
                    {
                        float re = 0.0f, im = 0.0f;
                        rd (&re, 4); rd (&im, 4);
                        (*dst)[k] = cd (re, im);
                    }
            }
            else
            {
                // Skip stale LF03/LF04 front cache so design() automatically upgrades Front to LF05 from XTCL,
                // while advancing p cleanly to parse trailing XTPM poses, XTPG geometry, and XTCR closed-loop residual.
                p += (size_t) nBins * 16;
            }
        }
    }
    if (geometricSides && version == 2 && end - p >= 16 && std::memcmp (p, "XTPM", 4) == 0)
    {
        p += 4;
        uint32_t pver = 0, ptag = 0, nPoses = 0;
        if (rd (&pver, 4) && rd (&ptag, 4) && rd (&nPoses, 4)
            && (pver == 1 || pver == 2 || pver == 3) && (ptag == kFineCacheTag || ptag == kFineCacheTagLF05 || ptag == kFineCacheTagLF04 || ptag == kFineCacheTagLegacy)
            && nPoses > 0 && nPoses <= 32)
        {
            for (uint32_t m = 0; m < nPoses; ++m)
            {
                CachedPoseSpectrum cp;
                cp.truePose  = pver >= 2;
                cp.legacyTag = (ptag == kFineCacheTagLegacy);
                cp.preLF05   = (ptag == kFineCacheTagLegacy || ptag == kFineCacheTagLF04);
                uint32_t pBins = 0;
                if (! rd (&cp.kind, 4) || ! rd (&cp.xCm, 4) || ! rd (&cp.zCm, 4) || ! rd (&cp.yawDeg, 4)
                    || (pver >= 3 && ! rd (&cp.yCm, 4))
                    || ! rd (&cp.binHz, 8) || ! rd (&pBins, 4)
                    || cp.binHz <= 0.0 || pBins == 0 || pBins > 131073
                    || (size_t) (end - p) < (size_t) pBins * 16)
                    break;
                cp.hL.resize (pBins);
                cp.hR.resize (pBins);
                for (auto* dst : { &cp.hL, &cp.hR })
                    for (uint32_t k = 0; k < pBins; ++k)
                    {
                        float re = 0.0f, im = 0.0f;
                        rd (&re, 4); rd (&im, 4);
                        (*dst)[k] = cd (re, im);
                    }
                out.cachedPoses.push_back (std::move (cp));
            }
        }
    }
    // Optional backward-compatible "XTPG" trailer:
    //   v1 (16 bytes): speaker geometry (bakedAng, bakedDist) baked into XTPM
    //   v2 (28 bytes): v1 + pure auto-estimated speaker geometry (autoAng, autoDist, hasAuto)
    if (geometricSides && version == 2 && end - p >= 16 && std::memcmp (p, "XTPG", 4) == 0)
    {
        p += 4;
        uint32_t gver = 0; float gAng = 0.0f, gDist = 0.0f;
        if (rd (&gver, 4) && rd (&gAng, 4) && rd (&gDist, 4)
            && (gver == 1 || gver == 2) && std::isfinite (gAng) && std::isfinite (gDist)
            && gAng >= 8.0f && gAng <= 55.0f && gDist >= 45.0f && gDist <= 500.0f)
        {
            out.poseHalfAngleDeg = (double) gAng;
            out.poseDistCm       = (double) gDist;
            out.hasPoseGeometry  = true;
            if (gver >= 2 && end - p >= 12)
            {
                float aAng = 0.0f, aDist = 0.0f; uint32_t hasAuto = 0;
                if (rd (&aAng, 4) && rd (&aDist, 4) && rd (&hasAuto, 4)
                    && hasAuto != 0 && std::isfinite (aAng) && std::isfinite (aDist)
                    && aAng >= 8.0f && aAng <= 55.0f && aDist >= 45.0f && aDist <= 500.0f)
                {
                    out.autoHalfAngleDeg = (double) aAng;
                    out.autoDistCm       = (double) aDist;
                    out.hasAutoGeometry  = true;
                }
            }
        }
    }
    // Optional backward-compatible "XTCR" trailer (v1.8.0):
    // Coherent 2nd-stage closed-loop multiplicative residual DeltaC(f) (pure LTI centre 0.000 dB, reversible).
    if (geometricSides && version == 2 && end - p >= 40 && std::memcmp (p, "XTCR", 4) == 0)
    {
        p += 4;
        uint32_t rver = 0, rBins = 0;
        double rBinHz = 0.0;
        float mLo = 0.0f, mMi = 0.0f, mHi = 0.0f, pLo = 0.0f, pMi = 0.0f, pHi = 0.0f;
        if (rd (&rver, 4) && rd (&rBinHz, 8) && rd (&rBins, 4)
            && rd (&mLo, 4) && rd (&mMi, 4) && rd (&mHi, 4)
            && rd (&pLo, 4) && rd (&pMi, 4) && rd (&pHi, 4)
            && rver == 1u && rBinHz > 0.0 && rBins > 0u && rBins <= 131073u
            && (size_t) (end - p) >= (size_t) rBins * 16)
        {
            ClosedLoopResidual cr;
            cr.binHz      = rBinHz;
            cr.measLowDb  = mLo; cr.measMidDb = mMi; cr.measHighDb = mHi;
            cr.postLowDb  = pLo; cr.postMidDb = pMi; cr.postHighDb = pHi;
            cr.deltaL.resize (rBins);
            cr.deltaR.resize (rBins);
            bool finiteOk = true;
            for (auto* dst : { &cr.deltaL, &cr.deltaR })
                for (uint32_t k = 0; k < rBins; ++k)
                {
                    float re = 1.0f, im = 0.0f;
                    rd (&re, 4); rd (&im, 4);
                    if (! std::isfinite (re) || ! std::isfinite (im)) finiteOk = false;
                    (*dst)[k] = cd (re, im);
                }
            if (finiteOk)
            {
                cr.valid = true;
                out.closedLoopResidual = std::move (cr);
            }
        }
    }
    // Optional backward-compatible "XTCE" trailer (v1 legacy / v2 Room EQ v2):
    // Compact 54-bin 1/12-octave 3D spatial room-acoustics map (25.0-534 Hz) for Front + off-center / 45s scan anchors.
    if (geometricSides && version == 2 && end - p >= 16 && std::memcmp (p, "XTCE", 4) == 0)
    {
        p += 4;
        uint32_t ever = 0, eBins = 0, nMaps = 0;
        if (rd (&ever, 4) && rd (&eBins, 4) && rd (&nMaps, 4)
            && (ever == 1u || ever == 2u) && eBins == (uint32_t) kRoomEqBins && nMaps > 0u && nMaps <= 32u)
        {
            out.roomEqVersion = ever;
            const size_t poseBytes = 20u + (size_t) kRoomEqBins * 8u;
            for (uint32_t m = 0; m < nMaps && (size_t) (end - p) >= poseBytes; ++m)
            {
                RoomEqPoseMap rm;
                if (! rd (&rm.kind, 4) || ! rd (&rm.xCm, 4) || ! rd (&rm.yCm, 4) || ! rd (&rm.zCm, 4) || ! rd (&rm.validLoHz, 4)
                    || ! rd (rm.midErrDb.data(), (size_t) kRoomEqBins * 4u)
                    || ! rd (rm.stereoErrDb.data(), (size_t) kRoomEqBins * 4u))
                    break;
                bool finOk = std::isfinite (rm.xCm) && std::isfinite (rm.yCm) && std::isfinite (rm.zCm) && std::isfinite (rm.validLoHz);
                for (int b = 0; b < kRoomEqBins && finOk; ++b)
                    if (! std::isfinite (rm.midErrDb[(size_t) b]) || ! std::isfinite (rm.stereoErrDb[(size_t) b]))
                        finOk = false;
                if (finOk)
                    out.roomEqPoses.push_back (std::move (rm));
            }
        }
    }
    // Optional backward-compatible "XTCM" trailer: dual L/R microphone calibration provenance baked into this file
    if (geometricSides && version == 2 && end - p >= 28 && std::memcmp (p, "XTCM", 4) == 0)
    {
        p += 4;
        uint32_t mver = 0, mflags = 0;
        uint64_t hL = 0, hR = 0;
        if (rd (&mver, 4) && rd (&mflags, 4) && rd (&hL, 8) && rd (&hR, 8) && mver == 1u)
        {
            out.micCalMask  = mflags & 3u;
            out.micCalHashL = hL;
            out.micCalHashR = hR;
        }
    }
    // Upgrade Front room-acoustics map cleanly from XTCL for legacy files (no XTCE or legacy XTCE v1 with offM DC bias)
    if (geometricSides)
        upgradeLegacyRoomEqPosesV1ToV2 (out.longFront, out.gridFs, out.roomEqPoses, out.roomEqVersion);
    return true;
}

// ---------------------------------------------------------------------------
struct Params
{
    double sampleRate   = 48000.0;
    double halfAngleDeg = 30.0;
    double distanceM    = 1.5;
    // 0 = robust blend (measured heads at their own size + scaled to East-Asian head sizes;
    //     sphere models only if no measured data), 1..8 = one sphere model,
    //     9 = measured heads at their original size only
    int    headModel    = 0;
    // Flat loudspeaker envelope ceiling (cf. Choueiri 2008/2018 J. Audio Eng. Soc.): the loudspeaker
    // "envelope" max(|H_s|,|H_d|) = max(1,|H_d|) is kept nearly flat. Peaks in it are what colour XTC
    // (room sound, off-sweet-spot, dynamic range). The ceiling only bites below ~400 Hz in the side
    // channel. 3 dB (user choice: no bass boost on wide content; 6 dB was tried and reverted).
    double maxBoostDb   = 3.0;
    // Floor for the difference-channel gain -> two-sided ±3 dB loudspeaker envelope. Without it the
    // minimax dug a -12 dB side-channel dip near 1.6-1.9 kHz (audible on wide stereo content);
    // with it the dip is -3 dB at a cost of only ~0.5 dB median cancellation (57-head analysis).
    double minGainDb    = -3.0;
    // Wider side envelope in the bass only (0 = off): +-bassEnvelopeDb from kBassEnvelopeHz[1] to
    // kBassEnvelopeHz[2], log-linear back to the envelope above at kBassEnvelopeHz[0] and [3]. It scales
    // the envelope (maxBoostDb and minGainDb together), so it needs maxBoostDb > 0.
    double bassEnvelopeDb = 0.0;
    double amount       = 1.0;    // always 1 in the plugin (0 used by tests)
    // Modelling delay at 48 kHz (scaled with the sample rate). 8 ms since 2026-12-17 (4 ms before): the
    // side filter's bass is a clamped integrator (phase near -80 degrees at 80-250 Hz), which needs time
    // BEFORE the main peak; with 4 ms the FIR reached only about 2 dB below the envelope there. Scored on
    // the user's three measurements (implemented per-ear FIRs, 9 honest cases, front positions, +-6 dB):
    // 125-400 Hz -8.8 -> -10.0 dB, 1-1.6 kHz -12.6 -> -13.4, no band worse; +-3 dB: -6.4 -> -7.1 and
    // -10.7 -> -11.2. 6 ms gave about half of it; 1536 instead of 1024 taps nothing. Costs 4 ms latency.
    int    delay48k     = 384;
    // Above this band XTC fades out to exact bypass: individual HRTFs differ too much for any
    // single filter to cancel there, and processing it would only colour side content.
    // Chosen from the 19-head SADIE II analysis: above ~5 kHz natural head shadow already gives
    // ~-13..-15 dB and XTC made the worst heads WORSE than plain stereo.
    double fadeStartHz  = 3500.0, fadeEndHz = 6000.0;
    // Optional multi-angle robustness control points: blend plants also fitted at the speaker
    // angle ±spread/2, ±spread. OFF by default: in the 57-head simulation (set 27.4°, true angle off by
    // 0/±3/±6/±9°) spread 4/6/10° was never better than 0 at any error and cost 1.5-4 dB when aligned,
    // because the multi-head minimax is already the limiting robustness constraint.
    double angleSpreadDeg = 0.0;
    // headModel 10 (custom size): measured heads frequency-scaled to this ITD radius (±3 %)
    double userRadiusM = 0.101;
    double userSizeSpread = 0.03;   // extra plants at userRadiusM * (1 ± spread); 0 = none
    // Lawson iterations of the multi-head fit: 30 = minimax (best worst case, default); 0 = weighted
    // least squares (best average, weights = subject priorities). The "my ears" mode uses 0: see
    // kOwnEarsFitIterations.
    int fitIterations = 30;
    // Own-ear sets with per-ear data (MeasuredSet::perEar): one side filter per speaker (see kPerEarLambda).
    // false: the symmetric filter of earlier versions (tests compare the two).
    bool perEar = true;
    // Coupled 2x2 direct/early-reflection multi-sitting solver (2048*scale taps) without the 85 ms room tail;
    // used by modes 0..2 when front responses are available.
    bool direct2x2 = false;
    // "Fine" (filter choice 3): full 85 ms 3-band 2D time-frequency room-reflection + ADMM solver (4096*scale taps).
    bool finePerEar = false;
    // "BACCH style" (head choice 5, 2026-12-18): see kExactSpotLambda. Only for own-ear per-ear sets read
    // with kExactSpotOctaves; ignored otherwise.
    bool exactSpot = false;
    // When true on fine own-ear mode, synthesize an extra kPoseCenterTracked (kind=6, 6-9 kHz extended band)
    // activated ONLY while 120 Hz optical head tracking is locked; keeps 0.000 dB centre pure delay & static LF03 bit-identical.
    bool enableTrackedHiBand = false;
    // "Fine" mode: share (0..1) of the side sound's (L-R) lost level above about 1 kHz that is given back, so
    // that at the two ears it is as loud as with XTC off (see kSideToneMatch). Magnitude only: the phase of the
    // side filters, the centre and everything below 800 Hz stay as they are.
    double sideToneMatch = 0.0;
    // "Fine" mode: above this frequency the side sound passes as with XTC off (see kSideNaturalHz). 0 = nowhere.
    double sideNaturalHz = 0.0;
    // LF05/LF06 Hybrid 60 ms + 6 ms Direct-Sound Coherence-Gated All-Pass High-Band (1.25-5.2 kHz, |H|=1.000):
    // keeps side magnitude strictly unity above 1.56 kHz (0.00 dB coloration) while transitioning 1.55-2.1 kHz
    // from 60 ms room-coherent phase into 6 ms direct-sound ear-specific phase up to 5.2 kHz (0 ms latency).
    bool   highBandAllPass = false;
    // v1.16.0 Upgrade #1: Direct-Sound-Only Bounded Smooth Magnitude Extension (1.25-4.8 kHz, 6 ms window only):
    // when highBandAllPass is active, restores coherence-gated bounded (+-3 dB) direct-sound magnitude + L/R ear
    // asymmetry from the 6 ms direct window (zero late room tail / <0.5% palm-mute loss) paired with common-mode
    // side-tone balance (cleaner 0.9-3.5 kHz timbre RMS than pure all-pass, +1.5..+3.5 dB direct & +0.7..+1.0 dB room XTC).
    bool   highBandDirectMag = true;
    // LF05 Frequency-Selective Hybrid Multi-Day Room-Invariant Core (0..1): below 220 Hz uses ONLY the latest
    // sitting (0 dB bass mode loss); above 350 Hz blends in the rolling multi-day room-invariant core (+1.6..+2.0 dB
    // on unseen days across 5-day leave-one-day-out validation).
    double roomInvariantMix = 0.0;
    // LF05 Analytic Z-Depth Pole-Frequency Warping: synthesizes physically warped Z-axis anchors (LeanFwd/Desk/Recline)
    // for uncovered Z regions (e.g. 15-sec Quick Front or missing/duplicate Recline) using Woodworth angle expansion.
    bool   synthAnalyticZ = true;
    // v1.8.0 Coherent 2nd-stage closed-loop multiplicative residual ("XTCR" trailer):
    // applies exact 2x2 cascade C1 = C0 * DeltaC (0.000 dB pure LTI centre, 0 ms latency) when present in MeasuredSet.
    bool   applyClosedLoopResidual = true;
    // v1.9.0 Zero-Extra-Latency 8192-tap (170 ms) 1000 Hz Bass Room-Mode Tail (0.00 ms added latency):
    // extends ONLY the causal tail (t > D) using existing 150 ms XTCL responses below ~235 Hz (+1.69 dB 60-160 Hz,
    // +0.83 dB 100-250 Hz cross-day LODO 8/8 wins; inactive when longFront is absent).
    bool   extendedBassTail = true;
    // Equalizer APO GUI-only mode (eqApoGuiHost): computes exact Front curves and 3D radar pose anchor coordinates
    // while skipping off-center pose 65536-pt resampling and 36-pass FIR synthesis (0.000000 dB curve difference).
    bool   curvesOnly = false;
    // Optional persistent 6-slot fitLong spectrum cache file in SignalFolder (never in Equalizer APO's config dir):
    // caches upgraded LF04 front fits, LF05 multi-day room-history fits, and 13.5 ms (delay48k=576) fits in ~0.4 ms.
    std::string fitCachePathUtf8;
    // Optional atomic rename/ACL-preserving mover (e.g. xtc::meas::moveFileOver) so LOCAL SERVICE and Users share the cache safely.
    bool (*fitCacheMoveFn) (const std::string&, const std::string&) = nullptr;
    const MeasuredSet* measured = nullptr;
};

constexpr int    kDeepDelay48k       = 576;   // 12.0 ms modeling delay (13.50 ms total latency @ 48 kHz; +0.66 dB bass)
constexpr double kAllPassHighHz[2]   = { 3200.0, 5200.0 };
constexpr double kAllPassDirectHz[2] = { 1450.0, 2000.0 };
constexpr double kDirectMagFadeHz[2] = { 3200.0, 4800.0 };
constexpr double kDirectMagCapDb     = 3.0;
constexpr double kDirectMagXtcrCapDb = 4.2;   // 41-5: headroom for validated 2nd-stage XTCR high-band ILC (strictly <= +6 dB)
constexpr double kDirectMagToneShare = 0.60;
constexpr double kMultiDaySplitHz[2] = { 220.0, 350.0 };

constexpr int kMeasuredOriginalIndex = 9;

// Side tone (2026-12-23, the user: distorted electric guitars sound blunt with XTC on). XTC makes the side
// sound equal to the centre at the ears, and the centre dips at 1-2 kHz, where the two loudspeakers cancel:
// guitars panned hard left and right lost 1.3-2.5 dB at 0.9-2.2 kHz. Above 1 kHz panning is carried by the
// phase, so the magnitude can go back to what it is with XTC off. 0.75 of the way: all of it overshot by
// 1.9 dB on other days (five sittings, computed), 0.75 by 1.2 dB, and one-sided sounds keep more separation.
constexpr double kSideToneMatch = 0.75;
// Shifted from 800-1200 to 1000-1350 Hz (2026-12-27 LF04): paired with polar crossToNatural, keeps 800-1000 Hz active
// XTC unboosted (+1.0..+1.8 dB in 1.0-1.25 kHz) while improving 0.9-2.2 kHz side timbre RMS (0.70 -> 0.67 dB).
constexpr double kSideToneHz[4] = { 1000.0, 1350.0, 8000.0, 11000.0 };   // in between the first two, out between the last two
constexpr double kSideToneMaxDb = 6.0;

// Natural top (2026-12-23, same complaint). Above about 1.25 kHz the long side filters cancel only right after
// measuring and in exactly that seat. On other days, 6 cm away or with a wrong zero they separated no better than
// XTC off, and what they added late filled the gaps between the pulses of a palm-muted distorted guitar: one
// guitar on one side lost 10-26 % of its pulsing at 0.8-5 kHz, two guitars about half that (computed on the
// user's ears; natural top: 0-4 %), and the 1-2 kHz dip came on top. So above it the side sound is left alone (crossover 1.0-1.56 kHz; the tone match evens out the crossover).
constexpr double kSideNaturalHz = 1250.0;

inline double octaveRamp (double f, double lo, double hi)        // smooth 0 -> 1 from lo to hi, in octaves
{
    const double x = std::clamp (std::log (std::max (f, 1.0) / lo) / std::log (hi / lo), 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

// "My ears" (an in-ear measurement at several head positions): weighted least squares over the
// positions, not minimax. Minimax let the deliberately moved positions (head turned 5 degrees) set
// the filter. Scored on the user's two real measurements (2026-12-17; each position with a filter made
// without it, microphone difference removed), at the two front positions, 125 Hz-3.5 kHz bands:
//   minimax              -6.2 -17.5  -9.9 -7.0 -7.5 / -8.1 -14.4 -11.5  -9.4 -6.7 dB
//   weighted LS (now)    -6.4 -18.0 -10.9 -8.3 -7.1 / -9.5 -15.7 -11.9 -10.7 -8.0
//   large head model     -6.5 -11.5 -11.2 -8.0 -5.8 / -9.3 -11.6 -12.3  -8.8 -5.6
// Position weights: see ownEarPositionWeight.
constexpr int kOwnEarsFitIterations = 0;

// Weight of position n (1-based, the order the measurement panel asks for them): 1 front, 2 head
// turned left, 3 turned right, 4 leaning forward, 5 front again, 6+ small posture changes (8, the desk, is left out
// altogether: buildPlants). Normal
// listening is near the front posture; the turns only keep the filter from depending on the exact spot.
inline float ownEarPositionWeight (int n)
{
    return n == 1 || n == 5 ? 2.0f : n == 2 || n == 3 ? 0.5f : 1.0f;
}

// "My ears", deep bass: below this the target phase is tapered linearly to 0 at 0 Hz (magnitude kept).
// The measurement window (2.5 ms before + 6 ms after the direct sound) resolves nothing down there,
// and a measured contra/ipsi ratio slightly above 1 (+0.4 dB at 20-40 Hz in the user's second
// measurement, 2026-12-17) turns the target phase toward -120 degrees at 20 Hz. No real filter can end
// there (it must be real at 0 Hz): the FIR collapsed onto the envelope floor, cutting side bass by
// 3 dB below 60 Hz (6.5 dB with the +-6 dB choice) where the head models give the +3 dB ceiling.
// With the taper: +2.5..+3.0 dB (+5.4..+6.0). Crosstalk at the front positions (each scored with a
// filter made without it, 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k Hz):
//   +-3 dB  -6.4 -18.0 -10.9  -8.3 -7.1 -> -6.0 -17.9 -10.7  -8.4 -7.1
//   +-6 dB  -9.0 -20.5 -16.4 -11.4 -8.0 -> -8.8 -21.0 -15.7 -11.6 -8.0
// (60 Hz was the cheapest start; 100 Hz cost 1.5 dB at 150-200 Hz). The first measurement, which never
// had the problem, moved by 0.1 dB at most. Head models are not tapered (their target ends near 0 deg).
constexpr double kOwnEarsPhaseTaperHz = 60.0;
constexpr int kLargeHeadIndex = 10;

// "My ears", per ear (BACCH-style: the real 2x2 room + head, not a symmetric head). The speakers play
//   left = centre + hL * side,  right = centre - hR * side
// (the centre is untouched as before, so mono content is never processed). hL and hR are fitted per
// frequency so that at each ear, with its own microphone on both sides of the ratio, the opposite
// channel cancels: left ear  hL - x hR = 1 + x,  right ear  y hL - hR = -(1 + y)
// (x, y: MeasuredSubject::xLogMag.., right speaker / left speaker at that ear). Least squares on the
// real crosstalk ratio (4 reweighting passes, started from the symmetric fit), with
// kPerEarLambda * |hL - hR|^2 keeping the two filters together where the data says little.
// Fitted at the listening pose only (ownEarPerEarWeight: positions 1 and 5; the turned-head positions
// 2 and 3 pulled the fit toward their own, much larger asymmetry and lost 3-4 dB at 0.4-1 kHz, the
// lean (4) cost up to 1 dB there too). Per ear only inside kPerEarBand: outside it both filters ARE the
// symmetric design (the 6 ms measurement window resolves nothing below; above, what one sitting
// measures differs from the next, and the fade to bypass starts at 3.5 kHz).
// Scored on the user's three measurements (2026-12-17, the third one 23:24), implemented FIRs, honest
// per-ear crosstalk median, mean over 9 cases (each session: filter made without the scored position,
// and filters made from the two OTHER sessions), 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k Hz:
//   front (1, 5)  +-3 dB  symmetric -6.6 -14.7 -10.3  -8.7 -6.2   per ear -6.4 -14.8 -10.7  -9.0 -6.2
//                 +-6 dB  symmetric -9.0 -16.3 -11.9  -9.9 -6.7   per ear -8.8 -17.3 -12.6 -10.0 -6.6
//   all five      +-6 dB  symmetric -7.5 -11.3  -6.6  -6.0 -4.9   per ear -7.4 -12.3  -7.0  -6.1 -4.9
// worst single case +1.0 dB. The first version (lambda 0.1, band to 2.5-3.5 kHz, positions 1/4/5, the
// MEAN of the per-ear pair used outside the band too) looked better on the first two sessions but on
// all three it lost 0.7 dB at 0.4-1 kHz (+-3, front) with single cases 2.7-3.8 dB worse.
constexpr double kPerEarLambda = 1.0;
constexpr double kPerEarBand[4] = { 100.0, 200.0, 2000.0, 3000.0 };   // 0 -> full -> full -> 0 (linear)

// Params::finePerEar, the pooled fit (2026-12-20). The robust fit above works on
// ratios smoothed over 1/6 octave, so it cannot follow the reflections in the room (the first ones arrive
// about 1.4 m after the crosstalk and are nearly as loud). Here hL and hR are the least-squares solution on
// the raw complex responses, over the front positions of EVERY sitting in the file, locally averaged over
// kFineOctaves; kFineTaps48k taps carry that detail (the latency is unchanged). At each ear
//   left:  L1 hL - R1 hR = L1 + R1      right:  -L2 hL + R2 hR = L2 + R2      (speaker L/R at ear 1/2)
// weighted by 1 / the wanted signal's energy there (over kFineNormOctaves, 4 passes), plus kFineLambda
// |hL - hR|^2; below 200 Hz the window resolves no left/right difference and the pair is held together.
// Detail taken from ONE sitting holds for minutes, not for hours; what several sittings share holds better.
// Filter from other sittings scored at a new one, the built plugin with +-6 dB and bass +-12 dB, per-ear
// crosstalk median at the front positions, 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k / 3.5-5k Hz:
//   new room (2026-12-19, three sittings 10-30 min apart)
//     XTC off            -4.0  -4.6  -4.1  -8.2 -6.4 -7.1
//     robust (choice 2) -17.8 -16.0  -7.0  -8.6 -6.3 -4.7
//     this, 1 sitting   -21.8 -23.8 -14.8 -12.9 -8.9 -8.7
//     this, 2 sittings  -22.7 -24.5 -15.5 -13.7 -9.3 -8.8
//   old room, hours apart, the sittings that look alike
//     robust            -14.5 -14.8 -13.1  -9.7 -7.4 -5.9
//     this, 1-2 pooled  -15.4 -16.4 -13.6 -11.0 -6.2 -6.2
//   old room, hours apart, every pair, also after something had moved
//     robust            -14.2 -15.4 -11.7  -9.4 -6.7 -7.0
//     this, 1 sitting   -14.9 -15.9 -10.1  -8.5 -4.4 -7.1
// (The first version of choice 3, 1/6 octave and one sitting: -21.0 -18.8 -9.8 -10.3 -7.9 -7.4 in the new
// room.) A sitting from another set-up spoils it (-15.8 -10.9 -7.9 at 0.4-2.5 kHz with the old room mixed
// in). Since 2026-12-24 a file holds one measurement only: see meas::adoptMeasurement.
constexpr double kFineLambda = 0.02;
// Decoupled left/right symmetry ridge |hL - hR|^2 and asymmetric envelope floor (2026-12-27 LF04):
// ceiling stays strictly +6 dB (+12 dB bass -> 0.00 dB extra speaker boost) while letting one speaker attenuate
// down to -9 dB in asymmetric rooms (+1.1..+1.3 dB in 500-800 Hz, 0.70 -> 0.67 dB timbre RMS).
constexpr double kFineSymLambda = 0.005;
constexpr double kFineFloorDb   = -9.0;
// In-solver low-bass target phase lead (2026-12-27 LF04): fixes reversed 160/200 Hz ITD (0%/0% -> 100%/100% same-day,
// 33%/23% -> 79%/56% cross-day across 5 days) while preserving/improving cross-day 100-250 Hz separation.
constexpr double kLongBassLeadDeg = 20.0;
constexpr double kLongBassLeadHz[4] = { 75.0, 145.0, 215.0, 280.0 };

inline cd bassLeadPhasor (double f) noexcept
{
    if (f <= kLongBassLeadHz[0] || f >= kLongBassLeadHz[3]) return cd (1.0, 0.0);
    const double w = octaveRamp (f, kLongBassLeadHz[0], kLongBassLeadHz[1])
                   * (1.0 - octaveRamp (f, kLongBassLeadHz[2], kLongBassLeadHz[3]));
    return std::polar (1.0, kLongBassLeadDeg * (kPi / 180.0) * w);
}
constexpr double kFineOctaves = 1.0 / 24.0;
constexpr double kFineNormOctaves = 1.0;
constexpr int    kFineTaps48k = 4096;
constexpr int    kFineExtendedBassTaps48k = 8192;
constexpr int    kFineBaseTaps48k = 2048;
constexpr double kLongBassTailMs = 142.0;
constexpr double kLongBassHpHz[2] = { 42.0, 62.0 };
constexpr double kLongBassCrossHz[2] = { 155.0, 235.0 };
// Above this band the short-window base fit is pulled (kFinePull) towards a coarse one over kFineCoarseOctaves.
constexpr double kFinePullHz[2] = { 2200.0, 3000.0 };
constexpr double kFinePull = 0.5;
constexpr double kFineCoarseOctaves = 1.0 / 3.0;
// 2D time-frequency Precedence + ADMM envelope-constrained fit below kLongCrossoverHz (2026-12-20): splits the
// room response into three power-complementary bands matched to measured inter-sitting coherence (long modal
// decay <380 Hz, Precedence ITD decay 380-1500 Hz, direct + early-reflection decay 1.5-2.75 kHz), enforces the
// loudspeaker magnitude envelope inside the time-domain solve via ADMM, and suppresses acausal pre-ringing.
constexpr double   kLongWindowMs = 150.0;
constexpr double   kLongDesignMs = 80.0;
constexpr double   kLongGraphMs = 100.0;
constexpr double   kLongCrossoverHz[2] = { 1950.0, 2750.0 };
constexpr double   kLongLowHz = 60.0;
constexpr double   kLongSubSplit1Hz[2] = { 280.0, 480.0 };
constexpr double   kLongSubSplit2Hz[2] = { 1250.0, 1750.0 };
constexpr double   kLongTailRidge = 0.85;
constexpr double   kLongPrePenalty = 2.5;
constexpr int      kLongAdmmIters = 10;
constexpr double   kLongAdmmRho = 0.15;
constexpr double   kLongWantedFloor = 0.15;   // see wantedEnergy
inline double ownEarPerEarWeight (int position)
{
    return position == 1 || position == 5 ? (double) ownEarPositionWeight (position) : 0.0;
}

// "My ears, BACCH style" (Params::exactSpot, head choice 5; 2026-12-18, single-sitting exact-spot
// variant). BACCH fits the filter to
// the spot where the ears were measured and bets that the listener sits there (moves are corrected by
// head tracking, which ClearXTC does not have). Here:
//   - only the front posture (positions 1 and 5): the turned / leaning positions get no weight
//   - per ear at every frequency (no kPerEarBand), kExactSpotLambda instead of kPerEarLambda
//   - fine detail kept: the measurement is smoothed over kExactSpotOctaves (magnitude and phase,
//     loadMeasuredSet) instead of 1/6 octave, and so is the design
//   - kExactSpotTaps48k taps (the fine detail needs them; the modelling delay and latency are unchanged)
//   - side envelope as Params says; one wider than +-kExactSpotHiDb is kept up to kExactSpotTaperHz[0]
//     and narrowed to +-kExactSpotHiDb from kExactSpotTaperHz[1]: with +-6 dB there the side reached
//     +6 dB at 2.5-6 kHz (music with the side 6 dB below the centre up to +2.0 dB louder there, the
//     robust design +0.3 dB) for 0.4-1.5 dB. The plugin uses +-3 dB (the user's choice after the
//     numbers below), so the taper does nothing there.
// Scored on the user's three measurements (implemented FIRs, per-ear crosstalk median at the front
// positions, 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k / 3.5-5k Hz). At +-3 dB (as in the plugin),
// robust choice 3 -> this:
//   same sitting (filter from the other front position)   -7.4 -15.4 -11.6  -9.7 -6.0  -7.8
//                                                     ->  -7.2 -17.6 -14.2 -12.3 -10.6 -11.5
//   another sitting (filters from the other sessions)     -6.9 -14.8 -11.0  -8.7 -6.4  -8.2
//                                                     ->  -6.9 -15.0 -10.6  -8.1 -3.7  -8.9
//   same sitting, head turned / leaning (2, 3, 4)          -4.8  -9.4  -3.0  -5.1 -4.7  -7.8
//                                                     ->  -4.9  -9.9  -3.2  -5.0 -3.1  -7.7
// Music (side 6 dB below the centre) changes by at most +0.8 dB (choice 3: +0.9 dB in the bass,
// at most +0.3 dB above). At +-6 dB (offered first), robust choice 4 -> this:
//   same sitting (filter from the other front position)  -10.7 -18.9 -13.9 -10.9 -6.8  -7.6
//                                                     -> -10.2 -23.2 -18.3 -14.2 -10.8 -11.5
//   another sitting (filters from the other sessions)    -9.6 -16.8 -13.2  -9.8 -6.6  -8.2
//                                                     ->  -9.3 -18.0 -12.1  -8.8 -3.7  -8.9
//   same sitting, head turned / leaning (2, 3, 4)          -6.8  -9.6  -2.7  -4.4 -4.1  -7.9
//                                                     ->  -6.7 -10.0  -2.9  -4.6 -3.1  -7.7
//   XTC off (front)                                        -2.1  -4.2  -3.8  -6.7 -3.9  -8.2
// So at either envelope: 2-4.5 dB deeper at 0.4-5 kHz while seated as measured, up to 3 dB shallower
// at 1-3.5 kHz after sitting down again (2.5-3.5 kHz then about plain stereo). Music with +-6 dB
// changed by -0.7..+2.1 dB below 1 kHz (as choice 4), up to +1.1 dB at 1-2.5 kHz and +0.8 dB above
// (choice 4: -0.1 and +0.3), hence the user's +-3 dB. Tried and left out: XTC up to 8-12 kHz (same sitting +0.9 dB at 5-10 kHz, another
// sitting or a turned head 1-2 dB WORSE than plain stereo there); a 12 ms modelling delay (+1.4 dB at
// 125-400 Hz, +4 ms latency); 4096 taps (nothing over 2048).
constexpr double kExactSpotLambda = 0.1;
constexpr double kExactSpotOctaves = 1.0 / 24.0;
constexpr int    kExactSpotTaps48k = 2048;
constexpr double kExactSpotHiDb = 3.0;
constexpr double kExactSpotTaperHz[2] = { 1600.0, 2500.0 };

// Params::bassEnvelopeDb, the plugin's own-ear choices 7 and 8 (2026-12-18).
// Widening the whole envelope only deepens the bass (another sitting, front,
// 125-400 Hz: +-3 -6.9, +-6 -9.7, +-9 -12.0, +-12 -13.5, +-15/20/30 the same) while 1-3.5 kHz gets
// shallower (+-12: 1-1.6 kHz -12.6 -> -11.7, worst case -5.2 -> -4.0 dB) and the side reaches +12 dB at
// 20-50 Hz (woofer travel, no audible crosstalk there). So: +-6 dB, +-12 dB at 100-300 Hz only.
// Scored on the user's four measurements (implemented FIRs, one sitting per filter, per-ear crosstalk
// median at the front positions, 125-400 / 400-1k / 1-1.6k / 1.6-2.5k / 2.5-3.5k / 3.5-5k Hz):
//   robust +-6 dB, another sitting   -9.7 -15.9 -12.6  -9.5  -6.7  -7.1
//                  + bass +-12 dB   -13.1 -15.9 -12.7  -9.5  -6.7  -7.1
//   robust +-6 dB, same sitting     -10.7 -18.2 -14.0 -10.8  -7.1  -7.2
//                  + bass +-12 dB   -16.8 -18.5 -14.0 -10.8  -7.0  -7.2
//   BACCH +-6 dB, another sitting    -9.4 -16.6 -11.9  -8.9  -4.4  -7.7
//                  + bass +-12 dB   -13.8 -17.1 -11.9  -9.1  -4.4  -7.7
//   BACCH +-6 dB, same sitting      -10.4 -23.5 -20.2 -14.4 -11.6 -11.9
//                  + bass +-12 dB   -19.9 -26.7 -20.4 -15.7 -13.3 -12.9
// The price: side content up to +12 dB at 100-300 Hz (music with the side 6 dB below the centre up to
// +5.6 dB louder below 500 Hz, +2.1 dB with +-6), one channel alone up to +7.3 dB (+3.3) for the
// limiter, more side ringing (energy outside +-2 ms -15.3 vs -17.6 dB). The centre is untouched.
constexpr double kBassEnvelopeHz[4] = { 50.0, 100.0, 300.0, 600.0 };

struct Result
{
    struct OffCenterPoseFir
    {
        uint32_t kind   = 0;      // 1 = YawLeft, 2 = YawRight, 3 = LeanFwd, 4 = ShiftLeft, 5 = ShiftRight, 7 = Desk, 8 = Recline (dyn::PoseKind)
        float    xCm    = 0.0f;
        float    yCm    = 0.0f;
        float    zCm    = 0.0f;
        float    yawDeg = 0.0f;
        bool     truePose = false;   // see CachedPoseSpectrum
        bool     synthetic = false;  // true for analytic Z-depth virtual anchors (LF05)
        std::vector<float> hd, hdR;
        std::vector<float> hdBass, hdBassR;   // v1.9.0 split-band <350-600 Hz pre-delay bass branch (hd = hdHi + hdBass)
    };

    // v1.14.0 Zero-Latency Dynamic High-Band (1.3-5.2 kHz) Phase Lock Table:
    // Parallel smooth-POCS delta FIRs H_delta(dTau) = H_base * (H_rel(dTau) - 1) spanning +-360 us in 12 us steps.
    // Center slot [halfSpan] is empty (exact 0.000000 dB bit-identical v1.13.2 Front); cCap=0.36 (< sqrt(2)-1)
    // guarantees zero phase singularities, <0.05 dB 1/3-oct timbre error, and 0.000 ms added latency.
    struct HighPhaseTable
    {
        int stepUs   = 12;
        int halfSpan = 30;   // 2*halfSpan + 1 = 61 slots covering [-360 .. +360 us]
        int tapLen   = 0;    // 1024*scale (Normal) or 1280*scale (Deep Bass)
        int peakTap  = 0;    // alignment tap matching dynamicConvolver's shifted hHi peak (latency - borrowedLookahead)
        std::vector<std::vector<float>> deltaL, deltaR;
    };

    // hd: side filter (the left speaker's when per ear); hdR: the right speaker's, empty = same as hd
    // hdBass/hdBassR (v1.9.0): when non-empty, exact <350-600 Hz bass branch with full 8/12 ms pre-delay so
    // hHi = hd - hdBass is strictly zero on [0..128*scale-1] and loses 0.00e+00 to lowAlignLookahead!
    std::vector<float> hs, hd, hdR, hdBass, hdBassR;
    std::vector<OffCenterPoseFir> poseBank;   // delay-normalized off-center pose FIRs for real-time head tracking
    HighPhaseTable highPhaseTable;            // v1.14.0 dynamic 1.3-5.2 kHz all-pass phase-lock delta table
    std::vector<float> spkDR;   // |hR| in dB for the display, empty when symmetric
    int latency = 0;
    int numPlants = 0;
    std::vector<float> freqs, spkD, sideMatch, separation, sepWorst, stereoRef;
};

struct Plant
{
    bool measured = false;
    double radius = 0.09, earOffset = 10.0;   // sphere
    const MeasuredSubject* subj = nullptr;    // measured
    double freqScale = 1.0;                   // measured, size-scaled (Middlebrooks)
    double angleOffset = 0.0;                 // deg, robustness control point
    double priority = 1.0;
    std::string label;
};

// Replicates every plant at speaker-angle offsets (nominal plant first, so plants[0] stays the reference).
inline void addAngleControlPoints (std::vector<Plant>& plants, double spread)
{
    if (spread <= 0.0) return;
    const size_t n = plants.size();
    const double offs[] = { -spread, -0.5 * spread, 0.5 * spread, spread };
    const double prio[] = { 0.7, 0.9, 0.9, 0.7 };
    for (int i = 0; i < 4; ++i)
        for (size_t k = 0; k < n; ++k)
        {
            Plant q = plants[k];
            q.angleOffset = offs[i];
            q.priority *= prio[i];
            q.label += " @" + std::to_string ((int) std::lround (offs[i])) + "deg";
            plants.push_back (q);
        }
}

inline std::vector<Plant> buildPlants (const Params& p)
{
    std::vector<Plant> plants;
    const auto& heads = headModels();
    const bool useMeasured = p.measured != nullptr && ! p.measured->empty();
    auto addSphere = [&] (const HeadModel& h, double off, double prio)
    {
        Plant pl; pl.radius = algaziRadiusM (h); pl.earOffset = off; pl.priority = prio;
        pl.label = std::string (h.name) + " sphere";
        plants.push_back (pl);
    };
    auto addMeasured = [&] (const MeasuredSubject& s, double targetRadius, double prio, const char* tag)
    {
        // The desk (8) and recline (9) poses are far from the upright seat: used for their own head-tracking filters only
        if (p.measured != nullptr && p.measured->ownEars && (s.position == 8 || s.position == 9)) return;
        // dummy heads (KEMAR/KU100) are less representative of real listeners than human subjects
        Plant pl; pl.measured = true; pl.subj = &s; pl.priority = prio * s.priority * (s.dummyHead ? 0.6 : 1.0);
        // BACCH style: fitted to the front posture alone (kExactSpotLambda)
        if (p.exactSpot && p.measured != nullptr && p.measured->ownEars && s.position != 1 && s.position != 5)
            pl.priority = 0.0;
        pl.freqScale = targetRadius > 0 ? std::clamp (targetRadius / s.radiusM, 0.8, 1.3) : 1.0;
        pl.label = s.name + tag;
        plants.push_back (pl);
    };

    if (p.headModel >= 1 && p.headModel <= (int) heads.size())
    {
        addSphere (heads[(size_t) p.headModel - 1], 10.0, 1.0);
        return plants;
    }
    if (! useMeasured)
    {
        for (const auto& h : heads)
            for (double off : { 6.0, 10.0, 14.0 })
                addSphere (h, off, h.priority);
        addAngleControlPoints (plants, p.angleSpreadDeg);
        return plants;
    }
    const double rLarge = algaziRadiusM (heads[0]), rKorean = algaziRadiusM (heads[1]);
    if (p.headModel == kLargeHeadIndex)
    {
        // one listener of known head size: every measured ear shape at that size, ±3 % for the
        // uncertainty of circumference -> ITD radius (first plant = display reference).
        // Study (tools/head_size_study, 27.4 deg, listener 10.1 cm): worst head -8.7 dB with the
        // default blend vs -10.8 dB with this, median about the same.
        for (int pass = 0; pass < 2; ++pass)
            for (const auto& s : p.measured->subjects)
                if (s.dummyHead == (pass == 1)) addMeasured (s, p.userRadiusM, 1.0, " -> your head size");
        if (p.userSizeSpread > 0.0)
        {
            for (const auto& s : p.measured->subjects) addMeasured (s, p.userRadiusM * (1.0 - p.userSizeSpread), 0.9, " -> your head size -");
            for (const auto& s : p.measured->subjects) addMeasured (s, p.userRadiusM * (1.0 + p.userSizeSpread), 0.9, " -> your head size +");
        }
        addAngleControlPoints (plants, p.angleSpreadDeg);
        return plants;
    }
    if (p.headModel == 0)
    {
        // humans scaled to the large East-Asian head first (first plant = display reference)
        for (int pass = 0; pass < 2; ++pass)
            for (const auto& s : p.measured->subjects)
                if (s.dummyHead == (pass == 1)) addMeasured (s, rLarge, 1.0, " -> large East-Asian size");
        for (const auto& s : p.measured->subjects) addMeasured (s, rKorean, 0.9, " -> Korean mean size");
    }
    for (const auto& s : p.measured->subjects) addMeasured (s, 0.0, p.headModel == 0 ? 0.7 : 1.0, " (original)");
    addAngleControlPoints (plants, p.angleSpreadDeg);
    return plants;
}

inline cd plantG (const Plant& pl, const Params& p, double w)
{
    const double ang = std::clamp (p.halfAngleDeg + pl.angleOffset, 1.0, 89.0);
    if (pl.measured)
        return p.measured->G (*pl.subj, w / (2.0 * kPi), ang, pl.freqScale);
    return sphereG (w, ang, p.distanceM, pl.radius, pl.earOffset);   // distance only matters for sphere models
}
// Smooth (soft-knee) magnitude ceiling: ~transparent well below the ceiling, never above it.
// A smooth limit keeps H_d smooth in frequency -> compact impulse response -> low latency.
// Compressor-style knee (infinite ratio, 3 dB wide) in the dB domain: exactly unchanged up to
// 1.5 dB below the ceiling, C1-smooth transition, never above the ceiling. Phase untouched.
inline cd softCap (cd h, double ceiling, double floor = 0.0)
{
    const double m = std::abs (h);
    if (m < 1e-12) return floor > 0.0 ? cd (floor) : h;
    constexpr double W = 3.0;
    const double in = 20.0 * std::log10 (m), T = 20.0 * std::log10 (ceiling);
    double out = in;
    if (in >= T + W / 2)      out = T;
    else if (in > T - W / 2)  out = in - (in - T + W / 2) * (in - T + W / 2) / (2.0 * W);
    if (floor > 0.0)          // mirrored knee: never below the floor (limits side-channel dips)
    {
        const double F = 20.0 * std::log10 (floor);
        if (out <= F - W / 2)      out = F;
        else if (out < F + W / 2)  out = out + (F + W / 2 - out) * (F + W / 2 - out) / (2.0 * W);
    }
    return out == in ? h : h * std::pow (10.0, (out - in) / 20.0);
}

// Weighted minimax fit of H_d over all plants at one frequency (Lawson's algorithm):
//   minimise  max_k  prio_k * |(1-G_k) H - (1+G_k)| / |1+G_k|
inline cd fitDifference (const std::vector<cd>& G, const std::vector<Plant>& plants, double ceiling, double floor = 0.0, int iterations = 30)
{
    const size_t K = G.size();
    if (K == 1)
    {
        const cd xs = 1.0 + G[0], xd = 1.0 - G[0];
        const double m = std::abs (xd);
        return softCap (m < 1e-12 ? cd (1e6) : xs / xd, ceiling, floor);
    }
    std::vector<double> w (K), err (K);
    for (size_t k = 0; k < K; ++k) w[k] = plants[k].priority;
    cd h = 1.0;
    for (int it = 0; it < std::max (1, iterations); ++it)
    {
        cd num = 0.0; double den = 0.0;
        for (size_t k = 0; k < K; ++k)
        {
            const cd xs = 1.0 + G[k], xd = 1.0 - G[k];
            const double s2 = std::max (std::norm (xs), 1e-6);   // relative error -> normalise by |X_s|^2
            num += w[k] * std::conj (xd) * xs / s2;
            den += w[k] * std::norm (xd) / s2;
        }
        h = softCap (den > 1e-18 ? num / den : cd (1e6), ceiling, floor);
        double sum = 0.0;
        for (size_t k = 0; k < K; ++k)
        {
            const cd xs = 1.0 + G[k], xd = 1.0 - G[k];
            err[k] = plants[k].priority * std::abs (xd * h - xs) / std::max (std::abs (xs), 1e-3);
            w[k] *= err[k] + 1e-9;
            sum += w[k];
        }
        if (sum <= 0) break;
        for (auto& x : w) x /= sum;
    }
    return h;
}

// The two side filters of the pooled fit (see kFineLambda) at k * binHz, without envelope and fade.
struct PooledFit
{
    double binHz = 0.0;
    std::vector<cd> hL, hR;
    std::vector<cd> baseL, baseR;   // 6 ms direct-sound pooled base inverse (LF06 hybrid all-pass)
    std::vector<std::array<std::vector<cd>, 4>> spectra;   // of the front responses, at the same bins
};

// mean over +-octaves/2 around each bin, in place
template <typename T>
inline void octaveMean (std::vector<T>& v, double octaves)
{
    const int H = (int) v.size();
    std::vector<T> cum ((size_t) H + 1, T (0.0));
    for (int k = 0; k < H; ++k) cum[(size_t) k + 1] = cum[(size_t) k] + v[(size_t) k];
    const double r = std::pow (2.0, 0.5 * octaves);
    for (int k = 0; k < H; ++k)
    {
        const int lo = std::max (0, (int) std::floor (k / r)), hi = std::min (H - 1, (int) std::ceil (k * r));
        v[(size_t) k] = (cum[(size_t) hi + 1] - cum[(size_t) lo]) / double (hi - lo + 1);
    }
}

// One ear (0 left, 1 right) of a front position at bin k: u hL + v hR is the side signal there (wanted: the
// same as g), g the centre; g + (u hL + v hR) the wanted channel, g - (u hL + v hR) the opposite one.
inline void earRow (const std::array<std::vector<cd>, 4>& h, size_t ear, size_t k, cd& u, cd& v, cd& g)
{
    const cd l = h[ear][k], r = h[ear + 2][k];
    u = ear == 0 ? l : -l;
    v = ear == 0 ? -r : r;
    g = l + r;
}

inline PooledFit fitPooled (const std::vector<FrontResponses>& front, double fs, int fftN = 0,
                            const std::vector<double>* ceilBin = nullptr, const std::vector<double>* floorBin = nullptr)
{
    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int N = fftN > 0 ? fftN : 8192 * scale, H = N / 2 + 1;
    PooledFit out;
    out.binHz = fs / double (N);
    out.hL.assign ((size_t) H, 1.0);
    out.hR.assign ((size_t) H, 1.0);

    auto& P = out.spectra;
    P.resize (front.size());
    for (size_t i = 0; i < front.size(); ++i)
        for (size_t q = 0; q < 4; ++q)
        {
            auto& x = P[i][q];
            x.assign ((size_t) N, 0.0);
            const auto& h = front[i].h[q];
            for (size_t n = 0; n < h.size() && n < x.size(); ++n) x[n] = h[n];
            fft (x, false);
            x.resize ((size_t) H);
        }

    std::vector<double> A11 ((size_t) H), A22 ((size_t) H), e ((size_t) H);
    std::vector<cd> A12 ((size_t) H), b1 ((size_t) H), b2 ((size_t) H), cL, cR;
    constexpr int kCoarsePasses = 3;
    for (int pass = 0; pass < kCoarsePasses + 4; ++pass)
    {
        const bool coarse = pass < kCoarsePasses;
        if (pass == kCoarsePasses) { cL = out.hL; cR = out.hR; }
        std::fill (A11.begin(), A11.end(), 0.0);
        std::fill (A22.begin(), A22.end(), 0.0);
        for (auto* v : { &A12, &b1, &b2 }) std::fill (v->begin(), v->end(), cd (0.0));
        for (const auto& h : P)
            for (size_t ear = 0; ear < 2; ++ear)
            {
                cd u, v, g;
                for (size_t k = 0; k < (size_t) H; ++k)
                {
                    earRow (h, ear, k, u, v, g);
                    e[k] = std::norm (g + u * out.hL[k] + v * out.hR[k]);
                }
                octaveMean (e, kFineNormOctaves);
                for (size_t k = 0; k < (size_t) H; ++k)
                {
                    earRow (h, ear, k, u, v, g);
                    const double w = 1.0 / (e[k] + 1e-30);
                    A11[k] += w * std::norm (u);
                    A22[k] += w * std::norm (v);
                    A12[k] += w * std::conj (u) * v;
                    b1[k] += w * std::conj (u) * g;
                    b2[k] += w * std::conj (v) * g;
                }
            }
        const double width = coarse ? kFineCoarseOctaves : kFineOctaves;
        octaveMean (A11, width);
        octaveMean (A22, width);
        for (auto* v : { &A12, &b1, &b2 }) octaveMean (*v, width);
        for (size_t k = 0; k < (size_t) H; ++k)
        {
            const double f = double (k) * out.binHz, mean = 0.5 * (A11[k] + A22[k]);
            const double low = 1.0 - std::clamp ((f - 100.0) / 100.0, 0.0, 1.0);
            const double top = std::clamp (std::log (std::max (f, 1.0) / kFinePullHz[0]) / std::log (kFinePullHz[1] / kFinePullHz[0]), 0.0, 1.0);
            const double lam = (kFineLambda + 30.0 * low * low + (coarse ? top : 0.0)) * mean;   // * |hL - hR|^2
            const double pull = coarse ? 0.0 : kFinePull * top * mean;                           // * |h - coarse|^2
            const double a = A11[k] + lam + pull, d = A22[k] + lam + pull;
            const cd o = A12[k] - lam;
            const cd q1 = coarse ? b1[k] : b1[k] + pull * cL[k], q2 = coarse ? b2[k] : b2[k] + pull * cR[k];
            const double det = a * d - std::norm (o);
            if (! (det > 1e-30)) continue;   // no signal here (keeps the last value)
            cd rL = (d * q1 - o * q2) / det;
            cd rR = (a * q2 - std::conj (o) * q1) / det;
            if (std::abs (rL - rR) < 1e-9 * (1.0 + std::abs (rL) + std::abs (rR)))
                rL = rR = 0.5 * (rL + rR);
            if (ceilBin != nullptr && floorBin != nullptr)
            {
                // Coupled 2x2 annulus projection: when one speaker hits the ceiling or floor, re-solve its partner
                // against the clamped value via damped projected Jacobi steps. The 1e-9 symmetry snap keeps symmetric
                // pairs identical bit-for-bit even when the unconstrained solution passes through z = 0.
                const double hi = (*ceilBin)[k], lo = (*floorBin)[k];
                auto clampAnnulus = [hi, lo] (cd z)
                {
                    const double m = std::abs (z);
                    if (m > hi) return z * (hi / m);
                    if (m < lo) return m > 1e-12 ? z * (lo / m) : cd (lo, 0.0);
                    return z;
                };
                if (std::abs (rL) > hi || std::abs (rL) < lo || std::abs (rR) > hi || std::abs (rR) < lo)
                {
                    rL = clampAnnulus (rL);
                    rR = clampAnnulus (rR);
                    for (int step = 0; step < 5; ++step)
                    {
                        cd nextL = a > 1e-30 ? (q1 - o * rR) / a : rL;
                        cd nextR = d > 1e-30 ? (q2 - std::conj (o) * rL) / d : rR;
                        if (std::abs (nextL - nextR) < 1e-9 * (1.0 + std::abs (nextL) + std::abs (nextR)))
                            nextL = nextR = 0.5 * (nextL + nextR);
                        nextL = clampAnnulus (nextL);
                        nextR = clampAnnulus (nextR);
                        cd midL = 0.5 * (rL + nextL), midR = 0.5 * (rR + nextR);
                        if (std::abs (midL - midR) < 1e-9 * (1.0 + std::abs (midL) + std::abs (midR)))
                            midL = midR = 0.5 * (midL + midR);
                        rL = clampAnnulus (midL);
                        rR = clampAnnulus (midR);
                    }
                }
            }
            out.hL[k] = rL;
            out.hR[k] = rR;
        }
    }
    return out;
}

// Arbitrary even-length real/complex DFT via Bluestein's chirp-z convolution (for the 8 kHz downsampled grid N2 = 2730).
struct ChirpDft
{
    size_t M = 0, P = 0;
    std::vector<cd> chirp, B, twFwd, twInv;

    explicit ChirpDft (size_t m) : M (m)
    {
        P = 1;
        while (P < 2 * M - 1) P <<= 1;
        chirp.resize (M);
        B.assign (P, 0.0);
        twFwd.resize (P);
        twInv.resize (P);
        for (size_t len = 2; len <= P; len <<= 1)
        {
            const size_t half = len / 2;
            const double ang = 2.0 * kPi / double (len);
            for (size_t j = 0; j < half; ++j)
            {
                const cd w = std::polar (1.0, -ang * double (j));
                twFwd[half + j] = w;
                twInv[half + j] = std::conj (w);
            }
        }
        for (size_t n = 0; n < M; ++n)
        {
            const uint64_t rem = ((uint64_t) n * (uint64_t) n) % (uint64_t) (2 * M);
            chirp[n] = std::polar (1.0, -kPi * double (rem) / double (M));
        }
        B[0] = std::conj (chirp[0]);
        for (size_t n = 1; n < M; ++n) B[n] = B[P - n] = std::conj (chirp[n]);
        fftPow2 (B, false);
    }

    void fftPow2 (std::vector<cd>& a, bool inverse) const
    {
        for (size_t i = 1, j = 0; i < P; ++i)
        {
            size_t bit = P >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap (a[i], a[j]);
        }
        const auto& twAll = inverse ? twInv : twFwd;
        for (size_t len = 2; len <= P; len <<= 1)
        {
            const size_t half = len / 2;
            const cd* __restrict tw = twAll.data() + half;
            for (size_t i = 0; i < P; i += len)
                for (size_t j = 0; j < half; ++j)
                {
                    const cd u = a[i + j], v = a[i + j + half] * tw[j];
                    a[i + j] = u + v;
                    a[i + j + half] = u - v;
                }
        }
        if (inverse)
        {
            const double invP = 1.0 / double (P);
            for (auto& x : a) x *= invP;
        }
    }

    std::vector<cd> forward (const std::vector<cd>& x) const
    {
        std::vector<cd> A (P, 0.0);
        for (size_t n = 0; n < M && n < x.size(); ++n) A[n] = x[n] * chirp[n];
        fftPow2 (A, false);
        for (size_t i = 0; i < P; ++i) A[i] *= B[i];
        fftPow2 (A, true);
        std::vector<cd> out (M);
        for (size_t k = 0; k < M; ++k) out[k] = A[k] * chirp[k];
        return out;
    }

    std::vector<cd> rfft (const double* a, size_t len) const
    {
        std::vector<cd> x (M, 0.0);
        for (size_t n = 0; n < M && n < len; ++n) x[n] = a[n];
        auto Y = forward (x);
        Y.resize (M / 2 + 1);
        return Y;
    }

    std::vector<double> irfft (const std::vector<cd>& S) const
    {
        std::vector<cd> Xc (M, 0.0);
        const size_t half = M / 2;
        if (! S.empty()) Xc[0] = S[0].real();
        if (half < S.size()) Xc[half] = S[half].real();
        for (size_t k = 1; k < half && k < S.size(); ++k)
        {
            Xc[k] = std::conj (S[k]);
            Xc[M - k] = S[k];
        }
        const auto y = forward (Xc);   // IDFT(X) = conj(DFT(conj(X))) / M
        std::vector<double> out (M);
        const double invM = 1.0 / double (M);
        for (size_t n = 0; n < M; ++n) out[n] = y[n].real() * invM;
        return out;
    }
};

// In-place Cholesky factorisation A -> L (lower triangle of row-major n x n SPD A) and triangular back-solve.
inline bool factorCholesky (std::vector<double>& A, int n)
{
    double* __restrict a = A.data();
    for (int i = 0; i < n; ++i)
    {
        double* __restrict li = a + (size_t) i * (size_t) n;
        for (int j = 0; j < i; ++j)
        {
            const double* __restrict lj = a + (size_t) j * (size_t) n;
            double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0, s5 = 0.0, s6 = 0.0, s7 = 0.0;
            int k = 0;
            for (; k + 7 < j; k += 8)
            {
                s0 += li[k]     * lj[k];     s1 += li[k + 1] * lj[k + 1];
                s2 += li[k + 2] * lj[k + 2]; s3 += li[k + 3] * lj[k + 3];
                s4 += li[k + 4] * lj[k + 4]; s5 += li[k + 5] * lj[k + 5];
                s6 += li[k + 6] * lj[k + 6]; s7 += li[k + 7] * lj[k + 7];
            }
            double sub = ((s0 + s1) + (s2 + s3)) + ((s4 + s5) + (s6 + s7));
            for (; k < j; ++k) sub += li[k] * lj[k];
            li[j] = (li[j] - sub) / lj[j];
        }
        double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0;
        int k = 0;
        for (; k + 3 < i; k += 4)
        {
            s0 += li[k]     * li[k];
            s1 += li[k + 1] * li[k + 1];
            s2 += li[k + 2] * li[k + 2];
            s3 += li[k + 3] * li[k + 3];
        }
        double sub = (s0 + s1) + (s2 + s3);
        for (; k < i; ++k) sub += li[k] * li[k];
        const double diag = li[i] - sub;
        if (! (diag > 1e-30)) return false;
        li[i] = std::sqrt (diag);
    }
    return true;
}

inline void solveCholeskyFactor (const std::vector<double>& L, std::vector<double>& b, int n)
{
    const double* __restrict a = L.data();
    double* __restrict x = b.data();
    for (int i = 0; i < n; ++i)
    {
        const double* __restrict li = a + (size_t) i * (size_t) n;
        double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0;
        int k = 0;
        for (; k + 3 < i; k += 4)
        {
            s0 += li[k]     * x[k];
            s1 += li[k + 1] * x[k + 1];
            s2 += li[k + 2] * x[k + 2];
            s3 += li[k + 3] * x[k + 3];
        }
        double sub = (s0 + s1) + (s2 + s3);
        for (; k < i; ++k) sub += li[k] * x[k];
        x[i] = (x[i] - sub) / li[i];
    }
    for (int i = n - 1; i >= 0; --i)
    {
        double s = x[i];
        for (int k = i + 1; k < n; ++k) s -= a[(size_t) k * (size_t) n + (size_t) i] * x[k];
        x[i] = s / a[(size_t) i * (size_t) n + (size_t) i];
    }
}

inline bool solveCholesky (std::vector<double>& A, std::vector<double>& b, int n)
{
    if (! factorCholesky (A, n)) return false;
    solveCholeskyFactor (A, b, n);
    return true;
}

// Smoothstep tail gate win(windowMs, 1.5 ms) around the direct sound at 2.5 ms, then N-point rfft (H = N/2+1 bins).
inline std::vector<std::array<std::vector<cd>, 4>> windowedFrontSpectra (const std::vector<FrontResponses>& src,
                                                                         double fs, int N, double windowMs)
{
    const int H = N / 2 + 1;
    std::vector<std::array<std::vector<cd>, 4>> P (src.size());
    for (size_t i = 0; i < src.size(); ++i)
        for (size_t q = 0; q < 4; ++q)
        {
            auto& x = P[i][q];
            x.assign ((size_t) N, 0.0);
            const auto& h = src[i].h[q];
            for (size_t n = 0; n < h.size() && n < (size_t) N; ++n)
            {
                const double tMs = double (n) / fs * 1e3 - 2.5;
                const double u = std::clamp ((windowMs - tMs) / 1.5, 0.0, 1.0);
                x[n] = double (h[n]) * (u * u * (3.0 - 2.0 * u));
            }
            fft (x, false);
            x.resize ((size_t) H);
        }
    return P;
}

inline std::vector<std::array<std::vector<cd>, 4>> frontSpectraForDisplay (const std::vector<FrontResponses>& front6,
                                                                           const std::vector<FrontResponses>& longFront,
                                                                           double fs)
{
    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int N = 16384 * scale;
    if (! longFront.empty())
        return windowedFrontSpectra (longFront, fs, N, kLongGraphMs);
    return windowedFrontSpectra (front6, fs, N, 1e6);
}

inline bool isDefaultFineParams (const Params& p)
{
    return std::abs (p.maxBoostDb - 6.0) < 1e-9 && std::abs (p.minGainDb - kFineFloorDb) < 1e-9
        && std::abs (p.bassEnvelopeDb - 12.0) < 1e-9 && p.delay48k == 384
        && std::abs (p.fadeStartHz - 3500.0) < 1e-9 && std::abs (p.fadeEndHz - 6000.0) < 1e-9
        && p.extendedBassTail;
}

// Long Precedence-weighted time-domain least-squares fit below kLongCrossoverHz, smoothly joined to the
// short-window pooled fit above it (and below kLongLowHz).
// What one ear gets of the wanted sound with the filters hL, hR (per bin, over kFineNormOctaves). The long fit weighs
// every bin by 1 / this. Usually it is well above the ear's own two paths; where it happens to vanish (seen at 0-30 Hz,
// inaudible), that one bin would get nearly all the weight and the filter would do little anywhere else: hence the floor.
inline void wantedEnergy (const std::array<std::vector<cd>, 4>& h, size_t ear, const std::vector<cd>& hL, const std::vector<cd>& hR,
                          std::vector<double>& e, std::vector<double>& own)
{
    cd u, v, g;
    e.resize (hL.size());
    own.resize (hL.size());
    for (size_t k = 0; k < hL.size(); ++k)
    {
        earRow (h, ear, k, u, v, g);
        e[k] = std::norm (g + u * hL[k] + v * hR[k]);
        own[k] = std::norm (u) + std::norm (v);
    }
    octaveMean (e, kFineNormOctaves);
    octaveMean (own, kFineNormOctaves);
    for (size_t k = 0; k < e.size(); ++k) e[k] = std::max (e[k], kLongWantedFloor * own[k]);
}

inline PooledFit fitLong (const std::vector<FrontResponses>& front6, const std::vector<FrontResponses>& longFront,
                          double fs, double maxBoostDb, double minGainDb, double bassEnvelopeDb,
                          int delay48k, double fadeStartHz, double fadeEndHz, bool withSpectra = true, bool roomTail = true,
                          bool extendedBass = true)
{
    int scale = 1;
    while (fs > 48000.0 * scale * 1.5) scale *= 2;
    const int N = 16384 * scale, H = N / 2 + 1;
    const int D0 = std::max (16, delay48k) * scale;
    const double binHz = fs / double (N);
    const double ceiling = std::pow (10.0, maxBoostDb / 20.0);
    const double floorLin = minGainDb <= -100.0 ? 0.0 : std::pow (10.0, minGainDb / 20.0);
    auto envScale = [&] (double f)
    {
        if (maxBoostDb <= 0.0) return 1.0;
        auto ramp = [f] (double a, double b)
        {
            return std::clamp ((std::log (std::max (f, 1.0)) - std::log (a)) / (std::log (b) - std::log (a)), 0.0, 1.0);
        };
        double e = maxBoostDb;
        if (bassEnvelopeDb > maxBoostDb)
        {
            const double x = std::min (ramp (kBassEnvelopeHz[0], kBassEnvelopeHz[1]), 1.0 - ramp (kBassEnvelopeHz[2], kBassEnvelopeHz[3]));
            e = std::max (e, maxBoostDb + x * (bassEnvelopeDb - maxBoostDb));
        }
        return e / maxBoostDb;
    };
    auto ceilAt  = [&] (double f) { return std::pow (ceiling, envScale (f)); };
    auto floorAt = [&] (double f)
    {
        if (floorLin <= 0.0) return 0.0;
        double fDb = minGainDb * envScale (f);
        if (bassEnvelopeDb > maxBoostDb && maxBoostDb > 0.0)
            fDb = -std::max (std::abs (minGainDb), maxBoostDb * envScale (f));   // exact match with defaultFineFloorDb(f)
        return std::pow (10.0, fDb / 20.0);
    };
    auto fadeAlpha = [&] (double f)
    {
        if (f <= fadeStartHz) return 1.0;
        if (f >= fadeEndHz)   return 0.0;
        const double x = std::clamp ((std::log (std::max (f, 1.0)) - std::log (fadeStartHz))
                                     / (std::log (fadeEndHz) - std::log (fadeStartHz)), 0.0, 1.0);
        return 0.5 * (1.0 + std::cos (kPi * x));
    };
    auto ceilFade  = [&] (double f) { return std::pow (ceilAt (f), fadeAlpha (f)); };
    auto floorFade = [&] (double f) { return floorLin > 0.0 ? std::pow (floorAt (f), fadeAlpha (f)) : 0.0; };

    // 1) Short-window coupled-envelope base design (6 ms responses, 2048*scale taps) on N = 16384*scale.
    std::vector<double> ceilGrid ((size_t) H), floorGrid ((size_t) H);
    for (int k = 0; k < H; ++k)
    {
        const double f = double (k) * binHz;
        ceilGrid[(size_t) k]  = ceilAt (f);
        floorGrid[(size_t) k] = floorAt (f);
    }
    auto baseFit = fitPooled (front6, fs, N, &ceilGrid, &floorGrid);
    for (int k = 0; k < H; ++k)
        if (std::abs (baseFit.hL[(size_t) k] - baseFit.hR[(size_t) k]) < 1e-9 * (1.0 + std::abs (baseFit.hL[(size_t) k]) + std::abs (baseFit.hR[(size_t) k])))
            baseFit.hL[(size_t) k] = baseFit.hR[(size_t) k] = 0.5 * (baseFit.hL[(size_t) k] + baseFit.hR[(size_t) k]);
    const int Lb = std::max (kFineBaseTaps48k * scale, 2 * D0 + 256 * scale);
    auto realiseBase = [&] (std::vector<cd> h)
    {
        for (int k = 0; k < H; ++k)
        {
            const double f = double (k) * binHz, m = std::max (std::abs (h[(size_t) k]), 1e-9);
            h[(size_t) k] *= std::clamp (m, floorAt (f), ceilAt (f)) / m;
        }
        const int kT = std::max (1, (int) std::lround (kOwnEarsPhaseTaperHz * double (N) / fs));
        const double ref = std::arg (h[(size_t) kT]);
        for (int k = 0; k < kT; ++k)
            h[(size_t) k] = std::polar (std::abs (h[(size_t) k]), ref * double (k) / double (kT));
        for (int k = 0; k < H; ++k)
        {
            const double f = double (k) * binHz;
            const double a = fadeAlpha (f);
            const cd v = h[(size_t) k];
            if (a <= 0.0 || std::abs (v) < 1e-12) h[(size_t) k] = cd (1.0);
            else if (a < 1.0) h[(size_t) k] = std::polar (std::pow (std::abs (v), a), a * std::arg (v));
        }
        const int fi = D0 / 2, fo = Lb / 4;
        auto winB = [&] (int i)
        {
            if (i < fi)        return std::pow (std::sin (0.5 * kPi * i / fi), 2.0);
            if (i >= Lb - fo)  return std::pow (std::cos (0.5 * kPi * (i - (Lb - fo)) / fo), 2.0);
            return 1.0;
        };
        std::vector<cd> X ((size_t) N, 0.0);
        for (int k = 0; k < H; ++k) X[(size_t) k] = h[(size_t) k] * std::polar (1.0, -2.0 * kPi * double (k) * double (D0) / double (N));
        X[(size_t) N / 2] = X[(size_t) N / 2].real();
        for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
        fft (X, true);
        std::vector<double> t ((size_t) Lb);
        for (int i = 0; i < Lb; ++i) t[(size_t) i] = X[(size_t) i].real() * winB (i);
        for (int pass = 0; pass < 24; ++pass)
        {
            X.assign ((size_t) N, 0.0);
            for (int i = 0; i < Lb; ++i) X[(size_t) i] = t[(size_t) i];
            fft (X, false);
            bool outside = false;
            for (int k = 1; k < H && ! outside; ++k)
            {
                const double fk = double (k) * binHz;
                const double top = db (ceilFade (fk)) + 0.25, bottom = floorLin > 0.0 ? db (floorFade (fk)) - 0.25 : -1e9;
                const double m = db (std::abs (X[(size_t) k]));
                outside = m > top || m < bottom;
            }
            if (! outside) break;
            for (int k = 0; k < H; ++k)
            {
                const double fk = double (k) * binHz;
                const double m = std::abs (X[(size_t) k]), c = std::clamp (m, floorFade (fk), ceilFade (fk));
                if (m > 1e-12 && c != m) X[(size_t) k] *= (c / m) * std::sqrt (c / m);
            }
            X[(size_t) N / 2] = X[(size_t) N / 2].real();
            for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
            fft (X, true);
            for (int i = 0; i < Lb; ++i) t[(size_t) i] = X[(size_t) i].real() * winB (i);
        }
        X.assign ((size_t) N, 0.0);
        for (int i = 0; i < Lb; ++i) X[(size_t) i] = t[(size_t) i];
        fft (X, false);
        std::vector<cd> out ((size_t) H);
        for (int k = 0; k < H; ++k) out[(size_t) k] = X[(size_t) k] * std::polar (1.0, 2.0 * kPi * double (k) * double (D0) / double (N));
        return out;
    };
    const auto baseL = realiseBase (std::move (baseFit.hL));
    const auto baseR = realiseBase (std::move (baseFit.hR));
    if (! roomTail)
    {
        PooledFit out;
        out.binHz = binHz;
        out.hL = baseL;
        out.hR = baseR;
        if (withSpectra)
            out.spectra = frontSpectraForDisplay (front6, longFront, fs);
        return out;
    }

    // 2) 3-band 2D Time-Frequency Precedence + ADMM envelope-constrained time-domain solve at ~8 kHz.
    const int DEC = std::max (1, (int) std::lround (fs / 8000.0));
    const double f2 = fs / double (DEC);
    const int N2 = (N / DEC) & ~1, K2 = N2 / 2 + 1;
    const int Llong = std::max (kFineTaps48k * scale, 2 * D0 + 256 * scale);
    const int T = Llong / DEC, D = D0 / DEC;
    const ChirpDft dft2 ((size_t) N2);

    const auto& src = ! longFront.empty() ? longFront : front6;
    auto Ptd = windowedFrontSpectra (src, fs, N, kLongDesignMs);
    // Research B (Eq-only, verified across all 7 poses + cross-day + 1-2.6 kHz timbre + 6 ms precedence):
    // Apply one common minimum-phase magnitude equalization across all 4 speaker-to-ear paths (keeping kFineLambda=0.02 and
    // kLongTailRidge=0.85 unchanged). Inter-ear ratios are invariant while ridge weighting becomes uniform across room dips
    // (+0.81/+0.97 dB recovery in the 185-262 Hz dip, lower timbre error in all 7 poses, 0 dB downside).
    if (! Ptd.empty())
    {
        std::vector<double> meanP ((size_t) H, 0.0);
        for (const auto& fr : Ptd)
            for (size_t q = 0; q < 4; ++q)
                for (int k = 0; k < H; ++k)
                    meanP[(size_t) k] += std::norm (fr[q][(size_t) k]);
        const double invC = 1.0 / double (Ptd.size() * 4);
        std::vector<double> cumP ((size_t) H + 1, 0.0);
        for (int k = 0; k < H; ++k) cumP[(size_t) k + 1] = cumP[(size_t) k] + meanP[(size_t) k] * invC;

        std::vector<double> eqDb ((size_t) H, 0.0);
        double midSum = 0.0; int midCnt = 0;
        for (int k = 0; k < H; ++k)
        {
            const double fk = double (k) * binHz;
            const int i0 = std::clamp ((int) std::floor ((fk / 1.15) / binHz), 0, H - 1);
            const int i1 = std::clamp ((int) std::ceil  ((fk * 1.15) / binHz) + 1, i0 + 1, H);
            const double s = (cumP[(size_t) i1] - cumP[(size_t) i0]) / double (i1 - i0);
            eqDb[(size_t) k] = -10.0 * std::log10 (std::max (s, 1.0e-18));
            if (fk > 100.0 && fk < 3000.0) { midSum += eqDb[(size_t) k]; ++midCnt; }
        }
        const double midMean = midCnt > 0 ? midSum / double (midCnt) : 0.0;
        for (int k = 0; k < H; ++k) eqDb[(size_t) k] = std::clamp (eqDb[(size_t) k] - midMean, -12.0, 12.0);
        const int kLo = std::clamp ((int) std::lround (90.0 / binHz), 0, H - 1);
        const int kHi = std::clamp ((int) std::lround (3500.0 / binHz), 0, H - 1);
        for (int k = 0; k < kLo; ++k) eqDb[(size_t) k] = eqDb[(size_t) kLo];
        for (int k = kHi + 1; k < H; ++k) eqDb[(size_t) k] = eqDb[(size_t) kHi];

        std::vector<cd> cep ((size_t) N, 0.0);
        constexpr double kDbToNep = 8.685889638065037;   // 20 / ln(10)
        for (int k = 0; k < H; ++k) cep[(size_t) k] = eqDb[(size_t) k] / kDbToNep;
        for (int k = 1; k < N / 2; ++k) cep[(size_t) (N - k)] = cep[(size_t) k];
        fft (cep, true);
        for (int i = 1; i < N / 2; ++i) cep[(size_t) i] *= 2.0;
        for (int i = N / 2 + 1; i < N; ++i) cep[(size_t) i] = 0.0;
        fft (cep, false);
        for (int k = 0; k < H; ++k)
        {
            const cd eq = std::exp (cep[(size_t) k]);
            for (auto& fr : Ptd)
                for (size_t q = 0; q < 4; ++q)
                    fr[q][(size_t) k] *= eq;
        }
    }

    const int off = (int) std::lround (3.75e-3 * f2);   // 3.75 ms lead for zero-phase whitening
    const int LnMax = std::min (N2, (int) ((kLongDesignMs + 12.0) * f2 / 1e3) + T);
    struct SubBand
    {
        std::vector<double> mask, w2;
        int len = 0;
    };
    const double bParams[3][4] = {
        { 4.2, 20.0, 0.27, 78.0 },   // < ~380 Hz: coherent room modes
        { 3.5, 10.5, 0.20, 58.0 },   // 380-1500 Hz: Precedence ITD core
        { 4.5,  5.5, 0.01, 18.0 },   // 1.5-2.75 kHz (v1.16.0): coherent 1.5-10 ms desk/wall first reflections, zero >18 ms diffuse tail
    };
    std::array<SubBand, 3> sub;
    for (int b = 0; b < 3; ++b)
    {
        sub[(size_t) b].mask.resize ((size_t) K2);
        sub[(size_t) b].w2.assign ((size_t) LnMax, 0.0);
        for (int n = 0; n < LnMax; ++n)
        {
            const double tMs = (double (n) - off - D) / f2 * 1e3 - 2.5;
            const double ug = std::clamp ((bParams[b][3] - tMs) / 4.0, 0.0, 1.0);
            const double gate = ug * ug * (3.0 - 2.0 * ug);
            const double w = (bParams[b][2] + (1.0 - bParams[b][2]) * std::exp (-std::max (tMs - bParams[b][0], 0.0) / bParams[b][1])) * gate;
            sub[(size_t) b].w2[(size_t) n] = w * w;
            if (w > 1e-12) sub[(size_t) b].len = n + 1;
        }
        sub[(size_t) b].len = std::clamp (std::max (sub[(size_t) b].len, T), T, LnMax);
    }
    const int pre1ms = (int) std::lround (1.0e-3 * f2);
    std::vector<double> ridge ((size_t) T);
    for (int i = 0; i < T; ++i)
    {
        const double ttPost = std::max (i - D, 0) / f2 * 1e3;
        const double ttPre  = std::max ((D - pre1ms) - i, 0) / f2 * 1e3;
        ridge[(size_t) i] = kFineLambda * (1.0 + kLongTailRidge * ttPost / 10.0 + kLongPrePenalty * ttPre);
    }
    const double lpCut = std::min (0.46 * f2, std::max (2800.0, kLongCrossoverHz[1] * 1.12));
    std::vector<double> LP2 ((size_t) K2), XF ((size_t) H);
    for (int k = 0; k < K2; ++k)
    {
        const double fr2 = double (k) * f2 / double (N2);
        LP2[(size_t) k] = 1.0 - std::clamp ((fr2 - lpCut) / 400.0, 0.0, 1.0);
        const double fk = std::max (fr2, 1.0);
        const double c1  = 1.0 - std::clamp ((std::log (fk) - std::log (kLongSubSplit1Hz[0])) / std::log (kLongSubSplit1Hz[1] / kLongSubSplit1Hz[0]), 0.0, 1.0);
        const double c12 = 1.0 - std::clamp ((std::log (fk) - std::log (kLongSubSplit2Hz[0])) / std::log (kLongSubSplit2Hz[1] / kLongSubSplit2Hz[0]), 0.0, 1.0);
        sub[0].mask[(size_t) k] = c1;
        sub[1].mask[(size_t) k] = std::sqrt (std::max (c12 * c12 - c1 * c1, 0.0));
        sub[2].mask[(size_t) k] = std::sqrt (std::max (1.0 - c12 * c12, 0.0));
    }
    for (int k = 0; k < H; ++k)
    {
        const double f = std::max (double (k) * binHz, 1.0);
        XF[(size_t) k] = 1.0 - std::clamp ((std::log (f) - std::log (kLongCrossoverHz[0])) / std::log (kLongCrossoverHz[1] / kLongCrossoverHz[0]), 0.0, 1.0);
    }

    const double symLam = minGainDb <= -6.0 ? kFineSymLambda : kFineLambda;
    const bool useBassLead = bassEnvelopeDb > maxBoostDb;
    auto hL = baseL, hR = baseR;
    const int nVar = 2 * T;
    const size_t E = Ptd.size() * 2;
    std::vector<double> A ((size_t) nVar * (size_t) nVar), rhs ((size_t) nVar), eSpec ((size_t) H), own, qDiag ((size_t) LnMax);
    std::vector<std::vector<cd>> wUList (E, std::vector<cd> ((size_t) K2)), wVList = wUList, wGList = wUList;
    std::vector<cd> shU ((size_t) K2), shV ((size_t) K2), shG ((size_t) K2);
    std::vector<std::vector<double>> urList (E), vrList (E);

    for (int it = 0; it < 2; ++it)
    {
        std::fill (A.begin(), A.end(), 0.0);
        std::fill (rhs.begin(), rhs.end(), 0.0);

        size_t eCursor = 0;
        for (const auto& h : Ptd)
            for (size_t ear = 0; ear < 2; ++ear, ++eCursor)
            {
                cd u, v, g;
                wantedEnergy (h, ear, hL, hR, eSpec, own);
                for (int k = 0; k < K2; ++k)
                {
                    earRow (h, ear, (size_t) k, u, v, g);
                    const double fr2 = double (k) * f2 / double (N2);
                    const double wShape = (k < H ? 1.0 / std::sqrt (eSpec[(size_t) k] + 1e-30) : 0.0) * LP2[(size_t) k];
                    wUList[eCursor][(size_t) k] = u * wShape;
                    wVList[eCursor][(size_t) k] = v * wShape;
                    wGList[eCursor][(size_t) k] = useBassLead ? (g * wShape * bassLeadPhasor (fr2)) : (g * wShape);
                }
            }

        for (int b = 0; b < 3; ++b)
        {
            const int Ln = sub[(size_t) b].len;
            const auto& w2 = sub[(size_t) b].w2;
            const auto& mask = sub[(size_t) b].mask;
            for (size_t eIdx = 0; eIdx < E; ++eIdx)
            {
                for (int k = 0; k < K2; ++k)
                {
                    const double mk = mask[(size_t) k];
                    shU[(size_t) k] = wUList[eIdx][(size_t) k] * mk;
                    shV[(size_t) k] = wVList[eIdx][(size_t) k] * mk;
                    shG[(size_t) k] = wGList[eIdx][(size_t) k] * mk;
                }
                const auto uu = dft2.irfft (shU), vv = dft2.irfft (shV), gg = dft2.irfft (shG);
                auto& ur = urList[eIdx]; auto& vr = vrList[eIdx];
                ur.resize ((size_t) Ln); vr.resize ((size_t) Ln);
                std::vector<double> yw2 ((size_t) Ln);
                for (int n = 0; n < Ln; ++n)
                {
                    ur[(size_t) n] = uu[(size_t) ((n - off + N2) % N2)];
                    vr[(size_t) n] = vv[(size_t) ((n - off + N2) % N2)];
                    yw2[(size_t) n] = gg[(size_t) ((n - (off + D) + 2 * N2) % N2)] * w2[(size_t) n];
                }
                for (int j = 0; j < T; ++j)
                {
                    double su = 0.0, sv = 0.0;
                    for (int n = j; n < Ln; ++n)
                    {
                        su += ur[(size_t) (n - j)] * yw2[(size_t) n];
                        sv += vr[(size_t) (n - j)] * yw2[(size_t) n];
                    }
                    rhs[(size_t) j] += su;
                    rhs[(size_t) (T + j)] += sv;
                }
            }

            auto dotWeighted = [&] (int i, int d)
            {
                const double* __restrict wp = w2.data() + i;
                const double* __restrict qp = qDiag.data();
                const int lim = Ln - i;
                double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0, s5 = 0.0, s6 = 0.0, s7 = 0.0;
                int k = d;
                for (; k + 7 < lim; k += 8)
                {
                    s0 += wp[k]     * qp[k];     s1 += wp[k + 1] * qp[k + 1];
                    s2 += wp[k + 2] * qp[k + 2]; s3 += wp[k + 3] * qp[k + 3];
                    s4 += wp[k + 4] * qp[k + 4]; s5 += wp[k + 5] * qp[k + 5];
                    s6 += wp[k + 6] * qp[k + 6]; s7 += wp[k + 7] * qp[k + 7];
                }
                double s = ((s0 + s1) + (s2 + s3)) + ((s4 + s5) + (s6 + s7));
                for (; k < lim; ++k) s += wp[k] * qp[k];
                return s;
            };
            auto addSymBlock = [&] (const std::vector<std::vector<double>>& X, int offR)
            {
                for (int d = 0; d < T; ++d)
                {
                    std::fill (qDiag.begin() + d, qDiag.begin() + Ln, 0.0);
                    for (size_t eIdx = 0; eIdx < E; ++eIdx)
                    {
                        const double* __restrict xp = X[eIdx].data();
                        double* __restrict qp = qDiag.data();
                        for (int k = d; k < Ln; ++k) qp[k] += xp[k] * xp[k - d];
                    }
                    const int maxI = T - d;
                    for (int i = 0; i < maxI; ++i)
                    {
                        const double s = dotWeighted (i, d);
                        A[(size_t) (offR + i) * (size_t) nVar + (size_t) (offR + i + d)] += s;
                        if (d > 0) A[(size_t) (offR + i + d) * (size_t) nVar + (size_t) (offR + i)] += s;
                    }
                }
            };
            addSymBlock (urList, 0);
            addSymBlock (vrList, T);

            for (int d = 0; d < T; ++d)
            {
                std::fill (qDiag.begin() + d, qDiag.begin() + Ln, 0.0);
                for (size_t eIdx = 0; eIdx < E; ++eIdx)
                {
                    const double* __restrict up = urList[eIdx].data(), * __restrict vp = vrList[eIdx].data();
                    double* __restrict qp = qDiag.data();
                    for (int k = d; k < Ln; ++k) qp[k] += up[k] * vp[k - d];
                }
                const int maxI = T - d;
                for (int i = 0; i < maxI; ++i)
                {
                    const double s = dotWeighted (i, d);
                    A[(size_t) i * (size_t) nVar + (size_t) (T + i + d)] += s;
                    A[(size_t) (T + i + d) * (size_t) nVar + (size_t) i] += s;
                }
            }
            for (int d = 1; d < T; ++d)
            {
                std::fill (qDiag.begin() + d, qDiag.begin() + Ln, 0.0);
                for (size_t eIdx = 0; eIdx < E; ++eIdx)
                {
                    const double* __restrict up = urList[eIdx].data(), * __restrict vp = vrList[eIdx].data();
                    double* __restrict qp = qDiag.data();
                    for (int k = d; k < Ln; ++k) qp[k] += vp[k] * up[k - d];
                }
                const int maxJ = T - d;
                for (int j = 0; j < maxJ; ++j)
                {
                    const double s = dotWeighted (j, d);
                    A[(size_t) (j + d) * (size_t) nVar + (size_t) (T + j)] += s;
                    A[(size_t) (T + j) * (size_t) nVar + (size_t) (j + d)] += s;
                }
            }
        }

        double tr = 0.0;
        for (int i = 0; i < nVar; ++i) tr += A[(size_t) i * (size_t) nVar + (size_t) i];
        const double eMean = tr / double (nVar);
        const double rho = kLongAdmmRho * eMean;
        for (int i = 0; i < T; ++i)
        {
            const double ri = ridge[(size_t) i] * eMean, si = symLam * eMean;
            A[(size_t) i * (size_t) nVar + (size_t) i] += ri + si + rho;
            A[(size_t) (T + i) * (size_t) nVar + (size_t) (T + i)] += ri + si + rho;
            A[(size_t) i * (size_t) nVar + (size_t) (T + i)] -= si;
            A[(size_t) (T + i) * (size_t) nVar + (size_t) i] -= si;
        }
        if (D >= 0 && D < T)
        {
            rhs[(size_t) D] += ridge[(size_t) D] * eMean;
            rhs[(size_t) (T + D)] += ridge[(size_t) D] * eMean;
        }
        if (! factorCholesky (A, nVar)) break;

        std::vector<double> sol = rhs, z ((size_t) nVar, 0.0), uDual ((size_t) nVar, 0.0), vc ((size_t) nVar);
        if (D >= 0 && D < T) { sol[(size_t) D] += rho; sol[(size_t) (T + D)] += rho; }
        solveCholeskyFactor (A, sol, nVar);
        z = sol;
        for (int ad = 0; ad < kLongAdmmIters; ++ad)
        {
            for (int i = 0; i < nVar; ++i) sol[(size_t) i] = rhs[(size_t) i] + rho * (z[(size_t) i] - uDual[(size_t) i]);
            solveCholeskyFactor (A, sol, nVar);
            for (int i = 0; i < nVar; ++i) vc[(size_t) i] = sol[(size_t) i] + uDual[(size_t) i];
            auto XL = dft2.rfft (vc.data(), (size_t) T);
            auto XR = dft2.rfft (vc.data() + T, (size_t) T);
            for (int k = 0; k < K2; ++k)
            {
                const double fr2 = double (k) * f2 / double (N2);
                const cd ph = std::polar (1.0, 2.0 * kPi * double (k * D) / double (N2));
                const double lf = kLongLowHz > 0.0 ? 1.0 - std::clamp ((fr2 - kLongLowHz) / (0.6 * kLongLowHz), 0.0, 1.0) : 0.0;
                const cd bLk = k < H ? baseL[(size_t) k] : cd (1.0);
                const cd bRk = k < H ? baseR[(size_t) k] : cd (1.0);
                const double xfk = k < H ? XF[(size_t) k] : 0.0;
                cd fL = (1.0 - lf) * (xfk * (XL[(size_t) k] * ph) + (1.0 - xfk) * bLk) + lf * bLk;
                cd fR = (1.0 - lf) * (xfk * (XR[(size_t) k] * ph) + (1.0 - xfk) * bRk) + lf * bRk;
                if (std::abs (fL - fR) < 1e-9 * (1.0 + std::abs (fL) + std::abs (fR))) fL = fR = 0.5 * (fL + fR);
                if (fr2 >= fadeEndHz) { fL = fR = cd (1.0); }
                else
                {
                    const double hi = ceilAt (fr2), lo = floorAt (fr2);
                    const double ml = std::abs (fL), mr = std::abs (fR);
                    fL = ml > 1e-9 ? fL * (std::clamp (ml, lo, hi) / ml) : cd (lo, 0.0);
                    fR = mr > 1e-9 ? fR * (std::clamp (mr, lo, hi) / mr) : cd (lo, 0.0);
                }
                XL[(size_t) k] = fL * std::conj (ph);
                XR[(size_t) k] = fR * std::conj (ph);
            }
            const auto zL = dft2.irfft (XL), zR = dft2.irfft (XR);
            for (int i = 0; i < T; ++i)
            {
                z[(size_t) i] = zL[(size_t) i];
                z[(size_t) (T + i)] = zR[(size_t) i];
            }
            for (int i = 0; i < nVar; ++i) uDual[(size_t) i] += sol[(size_t) i] - z[(size_t) i];
        }
        for (int i = 0; i < nVar; ++i) sol[(size_t) i] = rhs[(size_t) i] + rho * (z[(size_t) i] - uDual[(size_t) i]);
        solveCholeskyFactor (A, sol, nVar);

        const auto XL = dft2.rfft (sol.data(), (size_t) T);
        const auto XR = dft2.rfft (sol.data() + T, (size_t) T);
        for (int k = 0; k < H; ++k)
        {
            const cd ph = k < K2 ? std::polar (1.0, 2.0 * kPi * double (k * D) / double (N2)) : cd (0.0);
            const cd oL = k < K2 ? XL[(size_t) k] * ph : cd (0.0);
            const cd oR = k < K2 ? XR[(size_t) k] * ph : cd (0.0);
            hL[(size_t) k] = XF[(size_t) k] * oL + (1.0 - XF[(size_t) k]) * baseL[(size_t) k];
            hR[(size_t) k] = XF[(size_t) k] * oR + (1.0 - XF[(size_t) k]) * baseR[(size_t) k];
        }
    }

    PooledFit out;
    out.binHz = binHz;
    out.hL.resize ((size_t) H);
    out.hR.resize ((size_t) H);
    out.baseL = baseL;
    out.baseR = baseR;
    for (int k = 0; k < H; ++k)
    {
        const double f = double (k) * binHz;
        const double lf = 1.0 - std::clamp ((f - kLongLowHz) / (0.6 * kLongLowHz), 0.0, 1.0);
        cd vl = lf * baseL[(size_t) k] + (1.0 - lf) * hL[(size_t) k];
        cd vr = lf * baseR[(size_t) k] + (1.0 - lf) * hR[(size_t) k];
        if (std::abs (vl - vr) < 1e-9 * (1.0 + std::abs (vl) + std::abs (vr)))
            vl = vr = 0.5 * (vl + vr);
        if (f < fadeEndHz)
        {
            const double lo = floorFade (f), hi = ceilFade (f);
            const double ml = std::abs (vl), mr = std::abs (vr);
            vl = ml > 1e-9 ? vl * (std::clamp (ml, lo, hi) / ml) : cd (lo, 0.0);
            vr = mr > 1e-9 ? vr * (std::clamp (mr, lo, hi) / mr) : cd (lo, 0.0);
        }
        else vl = vr = cd (1.0);
        out.hL[(size_t) k] = vl;
        out.hR[(size_t) k] = vr;
    }

    // 3) v1.9.0 Zero-Extra-Latency 1500 Hz Extended Bass Room-Mode Tail (171 ms / 8192 taps @ 48 kHz, 0 ms added latency):
    //    Re-solves only the spatially broad room-modal band (42-235 Hz) at exact power-of-two decimation DECb = 32*scale
    //    (fb = 1500 Hz @ 48k, Nb = 512, Tb = 256, Db = 12/18, exact binHz parity, nVar = 512, ~30 ms) over the 142 ms XTCL decay.
    if (extendedBass && ! longFront.empty() && fs >= 24000.0)
    {
        const int Lbass = std::max (kFineExtendedBassTaps48k * scale, 2 * D0 + 256 * scale);
        const int DECb  = 32 * scale;
        const double fb = fs / double (DECb);
        const int Nb    = N / DECb;
        const int Kb    = Nb / 2 + 1;
        const int Tb    = Lbass / DECb;
        const int Db    = std::max (4, (int) std::lround (double (D0) / double (DECb)));
        if (Nb >= 2 * Tb && Tb >= 64 && Tb <= 300 && Kb <= H)
        {
            const ChirpDft dftB ((size_t) Nb);
            auto Pb = windowedFrontSpectra (longFront, fs, N, std::min (148.0, kLongBassTailMs + 6.0));
            if (! Pb.empty())
            {
                std::vector<double> meanP ((size_t) H, 0.0);
                for (const auto& fr : Pb)
                    for (size_t q = 0; q < 4; ++q)
                        for (int k = 0; k < H; ++k)
                            meanP[(size_t) k] += std::norm (fr[q][(size_t) k]);
                const double invC = 1.0 / double (Pb.size() * 4);
                std::vector<double> cumP ((size_t) H + 1, 0.0);
                for (int k = 0; k < H; ++k) cumP[(size_t) k + 1] = cumP[(size_t) k] + meanP[(size_t) k] * invC;

                std::vector<double> eqDb ((size_t) H, 0.0);
                double bSum = 0.0; int bCnt = 0;
                for (int k = 0; k < H; ++k)
                {
                    const double fk = double (k) * binHz;
                    const int i0 = std::clamp ((int) std::floor ((fk / 1.15) / binHz), 0, H - 1);
                    const int i1 = std::clamp ((int) std::ceil  ((fk * 1.15) / binHz) + 1, i0 + 1, H);
                    eqDb[(size_t) k] = -10.0 * std::log10 (std::max ((cumP[(size_t) i1] - cumP[(size_t) i0]) / double (i1 - i0), 1.0e-18));
                    if (fk > 65.0 && fk < 450.0) { bSum += eqDb[(size_t) k]; ++bCnt; }
                }
                const double bMean = bCnt > 0 ? bSum / double (bCnt) : 0.0;
                for (int k = 0; k < H; ++k) eqDb[(size_t) k] = std::clamp (eqDb[(size_t) k] - bMean, -12.0, 12.0);
                const int kLo = std::clamp ((int) std::lround (55.0 / binHz), 0, H - 1);
                const int kHi = std::clamp ((int) std::lround (450.0 / binHz), 0, H - 1);
                for (int k = 0; k < kLo; ++k) eqDb[(size_t) k] = eqDb[(size_t) kLo];
                for (int k = kHi + 1; k < H; ++k) eqDb[(size_t) k] = eqDb[(size_t) kHi];

                std::vector<cd> cep ((size_t) N, 0.0);
                constexpr double kDbToNep = 8.685889638065037;
                for (int k = 0; k < H; ++k) cep[(size_t) k] = eqDb[(size_t) k] / kDbToNep;
                for (int k = 1; k < N / 2; ++k) cep[(size_t) (N - k)] = cep[(size_t) k];
                fft (cep, true);
                for (int i = 1; i < N / 2; ++i) cep[(size_t) i] *= 2.0;
                for (int i = N / 2 + 1; i < N; ++i) cep[(size_t) i] = 0.0;
                fft (cep, false);
                for (int k = 0; k < H; ++k)
                {
                    const cd eq = std::exp (cep[(size_t) k]);
                    for (auto& fr : Pb)
                        for (size_t q = 0; q < 4; ++q)
                            fr[q][(size_t) k] *= eq;
                }

                const int offB = std::max (2, (int) std::lround (3.75e-3 * fb));
                int LnB = std::min (Nb, (int) ((kLongBassTailMs + 10.0) * fb / 1e3) + Tb);
                std::vector<double> w2B ((size_t) LnB, 0.0);
                int lastNzB = 0;
                for (int n = 0; n < LnB; ++n)
                {
                    const double tMs = (double (n) - offB - Db) / fb * 1e3 - 2.5;
                    const double ug = std::clamp ((kLongBassTailMs - tMs) / 6.0, 0.0, 1.0);
                    const double gate = ug * ug * (3.0 - 2.0 * ug);
                    const double w = (0.35 + 0.65 * std::exp (-std::max (tMs - 4.2, 0.0) / 38.0)) * gate;
                    w2B[(size_t) n] = w * w;
                    if (w2B[(size_t) n] > 0.0) lastNzB = n;
                }
                LnB = std::max (1, lastNzB + 1);
                w2B.resize ((size_t) LnB);
                const int pre1B = std::max (1, (int) std::lround (1.0e-3 * fb));
                std::vector<double> ridgeB ((size_t) Tb);
                for (int i = 0; i < Tb; ++i)
                {
                    const double ttPost = std::max (i - Db, 0) / fb * 1e3;
                    const double ttPre  = std::max ((Db - pre1B) - i, 0) / fb * 1e3;
                    ridgeB[(size_t) i] = kFineLambda * (1.0 + kLongTailRidge * ttPost / 10.0 + kLongPrePenalty * ttPre);
                }

                const auto stdL = out.hL, stdR = out.hR;
                auto bhL = stdL, bhR = stdR;
                const int nVarB = 2 * Tb;
                const size_t Eb = Pb.size() * 2;
                std::vector<double> Ab ((size_t) nVarB * (size_t) nVarB), rhsB ((size_t) nVarB), eSpecB ((size_t) H), ownB, qDiagB ((size_t) LnB);
                std::vector<cd> shUb ((size_t) Kb), shVb ((size_t) Kb), shGb ((size_t) Kb);
                std::vector<std::vector<double>> urB (Eb), vrB (Eb);
                auto bassShare = [] (double fk)
                {
                    return octaveRamp (fk, kLongBassHpHz[0], kLongBassHpHz[1])
                         * (1.0 - octaveRamp (fk, kLongBassCrossHz[0], kLongBassCrossHz[1]));
                };

                for (int it = 0; it < 2; ++it)
                {
                    std::fill (Ab.begin(), Ab.end(), 0.0);
                    std::fill (rhsB.begin(), rhsB.end(), 0.0);
                    size_t eIdx = 0;
                    for (const auto& h : Pb)
                        for (size_t ear = 0; ear < 2; ++ear, ++eIdx)
                        {
                            cd u, v, g;
                            wantedEnergy (h, ear, bhL, bhR, eSpecB, ownB);
                            for (int k = 0; k < Kb; ++k)
                            {
                                const double fk = double (k) * fb / double (Nb);
                                const double lp = 1.0 - std::clamp ((fk - (kLongBassCrossHz[1] + 50.0)) / 70.0, 0.0, 1.0);
                                const double hp = std::clamp ((fk - kLongBassHpHz[0] * 0.85) / 20.0, 0.0, 1.0);
                                earRow (h, ear, (size_t) k, u, v, g);
                                const double ws = (k < H ? 1.0 / std::sqrt (eSpecB[(size_t) k] + 1e-30) : 0.0) * lp * hp;
                                shUb[(size_t) k] = u * ws;
                                shVb[(size_t) k] = v * ws;
                                shGb[(size_t) k] = useBassLead ? (g * ws * bassLeadPhasor (fk)) : (g * ws);
                            }
                            const auto uu = dftB.irfft (shUb), vv = dftB.irfft (shVb), gg = dftB.irfft (shGb);
                            auto& ur = urB[eIdx]; auto& vr = vrB[eIdx];
                            ur.resize ((size_t) LnB); vr.resize ((size_t) LnB);
                            std::vector<double> yw2 ((size_t) LnB);
                            for (int n = 0; n < LnB; ++n)
                            {
                                ur[(size_t) n] = uu[(size_t) ((n - offB + Nb) % Nb)];
                                vr[(size_t) n] = vv[(size_t) ((n - offB + Nb) % Nb)];
                                yw2[(size_t) n] = gg[(size_t) ((n - (offB + Db) + 2 * Nb) % Nb)] * w2B[(size_t) n];
                            }
                            for (int j = 0; j < Tb; ++j)
                            {
                                double su = 0.0, sv = 0.0;
                                for (int n = j; n < LnB; ++n)
                                {
                                    su += ur[(size_t) (n - j)] * yw2[(size_t) n];
                                    sv += vr[(size_t) (n - j)] * yw2[(size_t) n];
                                }
                                rhsB[(size_t) j] += su;
                                rhsB[(size_t) (Tb + j)] += sv;
                            }
                        }

                    auto dotWB = [&] (int i, int d)
                    {
                        const double* __restrict wp = w2B.data() + i;
                        const double* __restrict qp = qDiagB.data();
                        const int lim = LnB - i;
                        double s = 0.0;
                        for (int k = d; k < lim; ++k) s += wp[k] * qp[k];
                        return s;
                    };
                    const int maxDB = std::min (Tb, LnB);
                    auto addSymB = [&] (const std::vector<std::vector<double>>& X, int offR)
                    {
                        for (int d = 0; d < maxDB; ++d)
                        {
                            std::fill (qDiagB.begin() + d, qDiagB.begin() + LnB, 0.0);
                            for (size_t e = 0; e < Eb; ++e)
                            {
                                const double* __restrict xp = X[e].data();
                                double* __restrict qp = qDiagB.data();
                                for (int k = d; k < LnB; ++k) qp[k] += xp[k] * xp[k - d];
                            }
                            const int maxI = std::min (Tb - d, LnB - d);
                            for (int i = 0; i < maxI; ++i)
                            {
                                const double s = dotWB (i, d);
                                Ab[(size_t) (offR + i) * (size_t) nVarB + (size_t) (offR + i + d)] += s;
                                if (d > 0) Ab[(size_t) (offR + i + d) * (size_t) nVarB + (size_t) (offR + i)] += s;
                            }
                        }
                    };
                    addSymB (urB, 0);
                    addSymB (vrB, Tb);
                    for (int d = 0; d < maxDB; ++d)
                    {
                        std::fill (qDiagB.begin() + d, qDiagB.begin() + LnB, 0.0);
                        for (size_t e = 0; e < Eb; ++e)
                        {
                            const double* __restrict up = urB[e].data(), * __restrict vp = vrB[e].data();
                            double* __restrict qp = qDiagB.data();
                            for (int k = d; k < LnB; ++k) qp[k] += up[k] * vp[k - d];
                        }
                        const int maxI = std::min (Tb - d, LnB - d);
                        for (int i = 0; i < maxI; ++i)
                        {
                            const double s = dotWB (i, d);
                            Ab[(size_t) i * (size_t) nVarB + (size_t) (Tb + i + d)] += s;
                            Ab[(size_t) (Tb + i + d) * (size_t) nVarB + (size_t) i] += s;
                        }
                    }
                    for (int d = 1; d < maxDB; ++d)
                    {
                        std::fill (qDiagB.begin() + d, qDiagB.begin() + LnB, 0.0);
                        for (size_t e = 0; e < Eb; ++e)
                        {
                            const double* __restrict up = urB[e].data(), * __restrict vp = vrB[e].data();
                            double* __restrict qp = qDiagB.data();
                            for (int k = d; k < LnB; ++k) qp[k] += vp[k] * up[k - d];
                        }
                        const int maxJ = std::min (Tb - d, LnB - d);
                        for (int j = 0; j < maxJ; ++j)
                        {
                            const double s = dotWB (j, d);
                            Ab[(size_t) (j + d) * (size_t) nVarB + (size_t) (Tb + j)] += s;
                            Ab[(size_t) (Tb + j) * (size_t) nVarB + (size_t) (j + d)] += s;
                        }
                    }

                    double trB = 0.0;
                    for (int i = 0; i < nVarB; ++i) trB += Ab[(size_t) i * (size_t) nVarB + (size_t) i];
                    if (! (trB > 1e-30)) break;
                    const double eMeanB = trB / double (nVarB);
                    const double rhoB   = kLongAdmmRho * eMeanB;
                    for (int i = 0; i < Tb; ++i)
                    {
                        const double ri = ridgeB[(size_t) i] * eMeanB, si = symLam * eMeanB;
                        Ab[(size_t) i * (size_t) nVarB + (size_t) i] += ri + si + rhoB;
                        Ab[(size_t) (Tb + i) * (size_t) nVarB + (size_t) (Tb + i)] += ri + si + rhoB;
                        Ab[(size_t) i * (size_t) nVarB + (size_t) (Tb + i)] -= si;
                        Ab[(size_t) (Tb + i) * (size_t) nVarB + (size_t) i] -= si;
                    }
                    if (Db >= 0 && Db < Tb)
                    {
                        rhsB[(size_t) Db] += ridgeB[(size_t) Db] * eMeanB;
                        rhsB[(size_t) (Tb + Db)] += ridgeB[(size_t) Db] * eMeanB;
                    }
                    if (! factorCholesky (Ab, nVarB)) break;

                    std::vector<double> solB = rhsB, zB ((size_t) nVarB, 0.0), uDualB ((size_t) nVarB, 0.0), vcB ((size_t) nVarB);
                    if (Db >= 0 && Db < Tb) { solB[(size_t) Db] += rhoB; solB[(size_t) (Tb + Db)] += rhoB; }
                    solveCholeskyFactor (Ab, solB, nVarB);
                    zB = solB;
                    for (int ad = 0; ad < kLongAdmmIters; ++ad)
                    {
                        for (int i = 0; i < nVarB; ++i) solB[(size_t) i] = rhsB[(size_t) i] + rhoB * (zB[(size_t) i] - uDualB[(size_t) i]);
                        solveCholeskyFactor (Ab, solB, nVarB);
                        for (int i = 0; i < nVarB; ++i) vcB[(size_t) i] = solB[(size_t) i] + uDualB[(size_t) i];
                        auto XL = dftB.rfft (vcB.data(), (size_t) Tb);
                        auto XR = dftB.rfft (vcB.data() + Tb, (size_t) Tb);
                        for (int k = 0; k < Kb; ++k)
                        {
                            const double fk = double (k) * fb / double (Nb);
                            const cd ph = std::polar (1.0, 2.0 * kPi * double (k * Db) / double (Nb));
                            const double wb = bassShare (fk);
                            cd fL = wb * (XL[(size_t) k] * ph) + (1.0 - wb) * stdL[(size_t) k];
                            cd fR = wb * (XR[(size_t) k] * ph) + (1.0 - wb) * stdR[(size_t) k];
                            if (std::abs (fL - fR) < 1e-9 * (1.0 + std::abs (fL) + std::abs (fR))) fL = fR = 0.5 * (fL + fR);
                            if (fk >= fadeEndHz) { fL = fR = cd (1.0); }
                            else
                            {
                                const double hi = ceilFade (fk), lo = floorFade (fk);
                                const double ml = std::abs (fL), mr = std::abs (fR);
                                fL = ml > 1e-9 ? fL * (std::clamp (ml, lo, hi) / ml) : cd (lo, 0.0);
                                fR = mr > 1e-9 ? fR * (std::clamp (mr, lo, hi) / mr) : cd (lo, 0.0);
                            }
                            XL[(size_t) k] = fL * std::conj (ph);
                            XR[(size_t) k] = fR * std::conj (ph);
                        }
                        const auto zL = dftB.irfft (XL), zR = dftB.irfft (XR);
                        for (int i = 0; i < Tb; ++i)
                        {
                            zB[(size_t) i] = zL[(size_t) i];
                            zB[(size_t) (Tb + i)] = zR[(size_t) i];
                            uDualB[(size_t) i] += solB[(size_t) i] - zB[(size_t) i];
                            uDualB[(size_t) (Tb + i)] += solB[(size_t) (Tb + i)] - zB[(size_t) (Tb + i)];
                        }
                    }
                    for (int i = 0; i < nVarB; ++i) solB[(size_t) i] = rhsB[(size_t) i] + rhoB * (zB[(size_t) i] - uDualB[(size_t) i]);
                    solveCholeskyFactor (Ab, solB, nVarB);

                    const auto XL = dftB.rfft (solB.data(), (size_t) Tb);
                    const auto XR = dftB.rfft (solB.data() + Tb, (size_t) Tb);
                    bhL = stdL;
                    bhR = stdR;
                    for (int k = 0; k < Kb && k < H; ++k)
                    {
                        const double fk = double (k) * fb / double (Nb);
                        const cd ph = std::polar (1.0, 2.0 * kPi * double (k * Db) / double (Nb));
                        const double wb = bassShare (fk);
                        cd vl = wb * (XL[(size_t) k] * ph) + (1.0 - wb) * stdL[(size_t) k];
                        cd vr = wb * (XR[(size_t) k] * ph) + (1.0 - wb) * stdR[(size_t) k];
                        if (std::abs (vl - vr) < 1e-9 * (1.0 + std::abs (vl) + std::abs (vr)))
                            vl = vr = 0.5 * (vl + vr);
                        if (fk < fadeEndHz)
                        {
                            const double lo = floorFade (fk), hi = ceilFade (fk);
                            const double ml = std::abs (vl), mr = std::abs (vr);
                            vl = ml > 1e-9 ? vl * (std::clamp (ml, lo, hi) / ml) : cd (lo, 0.0);
                            vr = mr > 1e-9 ? vr * (std::clamp (mr, lo, hi) / mr) : cd (lo, 0.0);
                        }
                        else vl = vr = cd (1.0);
                        bhL[(size_t) k] = vl;
                        bhR[(size_t) k] = vr;
                    }
                }
                out.hL = std::move (bhL);
                out.hR = std::move (bhR);
            }
        }
    }
    if (withSpectra)
        out.spectra = frontSpectraForDisplay (front6, longFront, fs);
    return out;
}

// The side envelope ceiling of precomputeDefaultFine at f (+6..+12 dB) and floor magnitude (9..12 dB)
inline double defaultFineEnvelopeDb (double f)
{
    auto ramp = [f] (double a, double b) { return std::clamp (std::log (std::max (f, 1.0) / a) / std::log (b / a), 0.0, 1.0); };
    return 6.0 + 6.0 * std::min (ramp (kBassEnvelopeHz[0], kBassEnvelopeHz[1]), 1.0 - ramp (kBassEnvelopeHz[2], kBassEnvelopeHz[3]));
}

inline double defaultFineFloorDb (double f)
{
    return std::max (std::abs (kFineFloorDb), defaultFineEnvelopeDb (f));
}

inline PooledFit precomputeDefaultFine (const std::vector<FrontResponses>& front6,
                                        const std::vector<FrontResponses>& longFront, double fs,
                                        bool extendedBass = true)
{
    return fitLong (front6, longFront, fs, 6.0, kFineFloorDb, 12.0, 384, 3500.0, 6000.0, false, true, extendedBass);
}

// 6-slot persistent fitLong spectrum ring cache ("LFC1") in SignalFolder:
// accelerates LF03/LF04 legacy upgrades, LF05 multi-day room-invariant fits, and 13.5 ms deep-bass reloads (2.4 s -> 0.4 ms).
struct FitCacheKey
{
    uint64_t lo = 0, hi = 0;
    bool operator== (const FitCacheKey& o) const noexcept { return lo == o.lo && hi == o.hi; }
};

inline FitCacheKey makeFitCacheKey (const std::vector<FrontResponses>& longFront,
                                    const std::vector<FrontResponses>& front6,
                                    double fs, int delay48k, double maxBoostDb, double minGainDb,
                                    double bassEnvDb, double fadeStartHz, double fadeEndHz, bool roomTail,
                                    bool extendedBass = true) noexcept
{
    auto hashFronts = [] (const std::vector<FrontResponses>& v) noexcept -> uint64_t
    {
        uint64_t h = 1469598103934665603ull;
        for (const auto& fr : v)
            for (size_t q = 0; q < 4; ++q)
            {
                h = (h ^ (uint64_t) fr.h[q].size()) * 1099511628211ull;
                for (size_t i = 0; i < fr.h[q].size(); i += (i < 256 ? 1 : 7))
                {
                    uint32_t bits = 0;
                    std::memcpy (&bits, &fr.h[q][i], 4);
                    h = (h ^ (uint64_t) bits) * 1099511628211ull;
                }
            }
        return h;
    };
    const uint64_t lo = ! longFront.empty() ? hashFronts (longFront) : hashFronts (front6);
    uint64_t hi = 1469598103934665603ull;
    auto mix = [&] (uint64_t v) noexcept { hi = (hi ^ v) * 1099511628211ull; };
    mix (kFineCacheTag);
    mix (hashFronts (front6));
    mix ((uint64_t) std::llround (fs * 100.0));
    mix ((uint64_t) delay48k);
    mix ((uint64_t) std::llround (maxBoostDb * 1000.0));
    mix ((uint64_t) std::llround ((minGainDb + 200.0) * 1000.0));
    mix ((uint64_t) std::llround (bassEnvDb * 1000.0));
    mix ((uint64_t) std::llround (fadeStartHz * 10.0));
    mix ((uint64_t) std::llround (fadeEndHz * 10.0));
    mix (roomTail ? 1ull : 0ull);
    mix (extendedBass ? 1ull : 0ull);
    mix ((uint64_t) longFront.size());
    mix ((uint64_t) front6.size());
    return { lo, hi };
}

inline bool loadFitCache (const std::string& cachePathUtf8, const FitCacheKey& want, PooledFit& out)
{
    out.baseL.clear();
    out.baseR.clear();
    if (cachePathUtf8.empty()) return false;
    std::ifstream in (std::filesystem::u8path (cachePathUtf8), std::ios::binary);
    if (! in) return false;
    uint32_t magic = 0, ver = 0, nSlots = 0;
    if (! in.read ((char*) &magic, 4) || ! in.read ((char*) &ver, 4) || ! in.read ((char*) &nSlots, 4))
        return false;
    if (magic != 0x3143464Cu || (ver != 1u && ver != 2u) || nSlots == 0 || nSlots > 8)
        return false;
    for (uint32_t s = 0; s < nSlots; ++s)
    {
        FitCacheKey k;
        double binHz = 0.0;
        uint32_t nBins = 0, hasBase = 0;
        if (! in.read ((char*) &k.lo, 8) || ! in.read ((char*) &k.hi, 8)
            || ! in.read ((char*) &binHz, 8) || ! in.read ((char*) &nBins, 4)
            || binHz <= 0.0 || nBins == 0 || nBins > 131073)
            return false;
        if (ver >= 2u && (! in.read ((char*) &hasBase, 4) || hasBase > 1u))
            return false;
        const size_t floatsPerBin = hasBase ? 8u : 4u;
        if (k == want)
        {
            std::vector<float> buf ((size_t) nBins * floatsPerBin);
            if (! in.read ((char*) buf.data(), (std::streamsize) (buf.size() * 4)))
                return false;
            out.binHz = binHz;
            out.hL.resize (nBins);
            out.hR.resize (nBins);
            if (hasBase)
            {
                out.baseL.resize (nBins);
                out.baseR.resize (nBins);
            }
            for (uint32_t i = 0; i < nBins; ++i)
            {
                const size_t o = (size_t) i * floatsPerBin;
                out.hL[i] = cd (buf[o + 0], buf[o + 1]);
                out.hR[i] = cd (buf[o + 2], buf[o + 3]);
                if (hasBase)
                {
                    out.baseL[i] = cd (buf[o + 4], buf[o + 5]);
                    out.baseR[i] = cd (buf[o + 6], buf[o + 7]);
                }
            }
            return true;
        }
        in.seekg ((std::streamoff) ((size_t) nBins * floatsPerBin * 4u), std::ios::cur);
    }
    return false;
}

inline void storeFitCache (const std::string& cachePathUtf8, const FitCacheKey& key, const PooledFit& fit,
                           bool (*moveFn) (const std::string&, const std::string&) = nullptr)
{
    if (cachePathUtf8.empty() || fit.hL.empty() || fit.hL.size() != fit.hR.size() || fit.binHz <= 0.0)
        return;
    struct Entry { FitCacheKey k; double binHz = 0.0; uint32_t nBins = 0, hasBase = 0; std::vector<float> data; };
    constexpr size_t kMaxSlots = 6;
    std::vector<Entry> slots;
    {
        std::ifstream in (std::filesystem::u8path (cachePathUtf8), std::ios::binary);
        uint32_t magic = 0, ver = 0, nSlots = 0;
        if (in && in.read ((char*) &magic, 4) && in.read ((char*) &ver, 4) && in.read ((char*) &nSlots, 4)
            && magic == 0x3143464Cu && (ver == 1u || ver == 2u) && nSlots <= 8)
        {
            for (uint32_t s = 0; s < nSlots; ++s)
            {
                Entry e;
                if (! in.read ((char*) &e.k.lo, 8) || ! in.read ((char*) &e.k.hi, 8)
                    || ! in.read ((char*) &e.binHz, 8) || ! in.read ((char*) &e.nBins, 4)
                    || e.binHz <= 0.0 || e.nBins == 0 || e.nBins > 131073)
                    break;
                if (ver >= 2u && (! in.read ((char*) &e.hasBase, 4) || e.hasBase > 1u))
                    break;
                e.data.resize ((size_t) e.nBins * (e.hasBase ? 8u : 4u));
                if (! in.read ((char*) e.data.data(), (std::streamsize) (e.data.size() * 4)))
                    break;
                if (! (e.k == key))
                    slots.push_back (std::move (e));
            }
        }
    }
    Entry cur;
    cur.k       = key;
    cur.binHz   = fit.binHz;
    cur.nBins   = (uint32_t) fit.hL.size();
    cur.hasBase = (fit.baseL.size() == fit.hL.size() && fit.baseR.size() == fit.hR.size()) ? 1u : 0u;
    const size_t fpb = cur.hasBase ? 8u : 4u;
    cur.data.resize ((size_t) cur.nBins * fpb);
    for (size_t i = 0; i < fit.hL.size(); ++i)
    {
        const size_t o = i * fpb;
        cur.data[o + 0] = (float) fit.hL[i].real();
        cur.data[o + 1] = (float) fit.hL[i].imag();
        cur.data[o + 2] = (float) fit.hR[i].real();
        cur.data[o + 3] = (float) fit.hR[i].imag();
        if (cur.hasBase)
        {
            cur.data[o + 4] = (float) fit.baseL[i].real();
            cur.data[o + 5] = (float) fit.baseL[i].imag();
            cur.data[o + 6] = (float) fit.baseR[i].real();
            cur.data[o + 7] = (float) fit.baseR[i].imag();
        }
    }
    slots.push_back (std::move (cur));
    while (slots.size() > kMaxSlots)
        slots.erase (slots.begin());

    std::error_code ec;
    const auto dst = std::filesystem::u8path (cachePathUtf8);
    std::filesystem::create_directories (dst.parent_path(), ec);
    static std::atomic<uint64_t> sTmpSeq { 1 };
    const uint64_t tick = (uint64_t) std::chrono::steady_clock::now().time_since_epoch().count();
    const uint64_t uniq = (tick ^ (uint64_t) (uintptr_t) &slots ^ (sTmpSeq.fetch_add (1, std::memory_order_relaxed) * 2654435761ull));
    const std::string tmpUtf8 = cachePathUtf8 + "." + std::to_string (uniq) + ".new";
    const auto tmp = std::filesystem::u8path (tmpUtf8);
    {
        std::ofstream o (tmp, std::ios::binary | std::ios::trunc);
        if (! o) return;
        const uint32_t magic = 0x3143464Cu, ver = 2u, nSlots = (uint32_t) slots.size();
        o.write ((const char*) &magic, 4);
        o.write ((const char*) &ver, 4);
        o.write ((const char*) &nSlots, 4);
        for (const auto& e : slots)
        {
            o.write ((const char*) &e.k.lo, 8);
            o.write ((const char*) &e.k.hi, 8);
            o.write ((const char*) &e.binHz, 8);
            o.write ((const char*) &e.nBins, 4);
            o.write ((const char*) &e.hasBase, 4);
            o.write ((const char*) e.data.data(), (std::streamsize) (e.data.size() * 4));
        }
        if (! o)
        {
            o.close();
            std::filesystem::remove (tmp, ec);
            return;
        }
    }
    if (moveFn != nullptr)
    {
        if (! moveFn (tmpUtf8, cachePathUtf8))
            std::filesystem::remove (tmp, ec);
    }
    else
    {
        std::filesystem::rename (tmp, dst, ec);
        if (ec) { std::filesystem::remove (dst, ec); ec.clear(); std::filesystem::rename (tmp, dst, ec); }
        if (ec) std::filesystem::remove (tmp, ec);
    }
}

inline Result design (const Params& p)
{
    Result res;
    int scale = 1;
    while (p.sampleRate > 48000.0 * scale * 1.5) scale *= 2;

    const bool can2x2 = p.perEar && p.headModel == kMeasuredOriginalIndex && p.angleSpreadDeg <= 0.0
                      && p.measured != nullptr && p.measured->ownEars && p.measured->perEar && p.measured->subjects.size() > 1
                      && ! p.measured->front.empty() && p.amount >= 1.0;
    const bool fine = p.finePerEar && can2x2;
    const bool direct2x2 = p.direct2x2 && ! fine && can2x2;
    const bool pooledMode = fine || direct2x2;
    const bool useExtBass = fine && p.extendedBassTail && p.measured != nullptr && ! p.measured->longFront.empty();
    const int N = (pooledMode ? 16384 : 8192) * scale;
    const int D = std::max (16, p.delay48k) * scale;
    // FIR length: 8192*scale for extended bass room-tail (when 150 ms XTCL is present), 4096*scale for 6 ms fine,
    // 2048*scale for direct 2x2 modes 0-2, 1024*scale for legacy 1D fallback.
    const bool exact = p.exactSpot && ! pooledMode && p.measured != nullptr && p.measured->ownEars;
    const int L = std::max ((useExtBass ? kFineExtendedBassTaps48k : (fine ? kFineTaps48k : (direct2x2 ? kFineBaseTaps48k : (exact ? kExactSpotTaps48k : 1024)))) * scale, 2 * D + 256 * scale);
    const double fs = p.sampleRate;
    const double ceiling = std::pow (10.0, p.maxBoostDb / 20.0);
    const double floorLin = p.minGainDb <= -100.0 ? 0.0 : std::pow (10.0, p.minGainDb / 20.0);
    // the envelope at f (as a multiple of the set one, in dB): as set, except BACCH style narrows it
    // above kExactSpotTaperHz and Params::bassEnvelopeDb widens it in the bass (log-linear in dB)
    auto envScale = [&] (double f)
    {
        auto ramp = [f] (double a, double b)   // 0 below a, 1 above b
        {
            return std::clamp ((std::log (std::max (f, 1.0)) - std::log (a)) / (std::log (b) - std::log (a)), 0.0, 1.0);
        };
        if (p.maxBoostDb <= 0.0) return 1.0;   // no ceiling above 0 dB to scale (and no division by zero)
        double e = p.maxBoostDb;
        if (exact && p.maxBoostDb > kExactSpotHiDb)
            e += ramp (kExactSpotTaperHz[0], kExactSpotTaperHz[1]) * (kExactSpotHiDb - p.maxBoostDb);
        if (p.bassEnvelopeDb > p.maxBoostDb)
        {
            const double x = std::min (ramp (kBassEnvelopeHz[0], kBassEnvelopeHz[1]), 1.0 - ramp (kBassEnvelopeHz[2], kBassEnvelopeHz[3]));
            e = std::max (e, p.maxBoostDb + x * (p.bassEnvelopeDb - p.maxBoostDb));
        }
        return e / p.maxBoostDb;
    };
    auto ceilAt  = [&] (double f) { return std::pow (ceiling, envScale (f)); };
    auto floorAt = [&] (double f)
    {
        if (floorLin <= 0.0) return 0.0;
        double fDb = p.minGainDb * envScale (f);
        if (p.bassEnvelopeDb > p.maxBoostDb && p.maxBoostDb > 0.0)
            fDb = -std::max (std::abs (p.minGainDb), p.maxBoostDb * envScale (f));
        return std::pow (10.0, fDb / 20.0);
    };
    const double amount = std::clamp (p.amount, 0.0, 1.0);

    const auto plants = buildPlants (p);
    res.numPlants = (int) plants.size();
    std::vector<cd> G (plants.size());
    // The HF fade only applies to multi-head fits on measured data (single sphere models keep full band).
    const bool useFade = plants.size() > 1 && plants[0].measured;

    // Fade to exact bypass across the fade band. Magnitude (in dB) and phase separately: a linear
    // complex mix of h and 1 could partially cancel when arg(h) is large and dig dips below the floor.
    auto fadeAt = [&] (cd h, double f) -> cd
    {
        if (! useFade) return h;
        const double x = std::clamp ((std::log (f + 1e-9) - std::log (p.fadeStartHz)) / (std::log (p.fadeEndHz) - std::log (p.fadeStartHz)), 0.0, 1.0);
        const double a = 0.5 * (1.0 + std::cos (kPi * x));   // 1 -> 0 across the fade band
        if (a >= 1.0) return h;
        if (a <= 0.0 || std::abs (h) < 1e-12) return 1.0;
        return std::polar (std::pow (std::abs (h), a), a * std::arg (h));
    };
    auto hdAt = [&] (double w, bool trueAmount) -> cd
    {
        for (size_t k = 0; k < plants.size(); ++k) G[k] = plantG (plants[k], p, w) * (trueAmount ? 1.0 : amount);
        return fadeAt (fitDifference (G, plants, ceilAt (w / (2.0 * kPi)), floorAt (w / (2.0 * kPi)), p.fitIterations), w / (2.0 * kPi));
    };

    // 1) raw per-bin fit
    const int Hn = N / 2 + 1;
    std::vector<cd> Hraw ((size_t) Hn), HrawR;
    if (! pooledMode)
        for (int k = 0; k < Hn; ++k)
            Hraw[(size_t) k] = hdAt (2.0 * kPi * double (k) * fs / double (N), false);

    // 1b) per ear (see kPerEarLambda): own-ear sets with per-ear data, every plant one measured position
    bool perEar = p.perEar && plants.size() > 1 && p.measured != nullptr && p.measured->ownEars
               && p.measured->perEar && amount == 1.0;
    double perEarWeight = 0.0;
    for (const auto& pl : plants)
    {
        perEar = perEar && pl.measured && pl.freqScale == 1.0 && pl.angleOffset == 0.0;
        if (pl.measured) perEarWeight += ownEarPerEarWeight (pl.subj->position);
    }
    perEar = perEar && perEarWeight > 0.0;
    const size_t K = plants.size();
    std::vector<cd> ratioX (K), ratioY (K);
    auto ratiosAt = [&] (double f)
    {
        for (size_t j = 0; j < K; ++j)
        {
            const auto& s = *plants[j].subj;
            ratioX[j] = p.measured->ratio (s.xLogMag, s.xPhase, f);
            ratioY[j] = p.measured->ratio (s.yLogMag, s.yPhase, f);
        }
    };
    PooledFit fit;
    double measuredBinHz = 0.0;   // of fit.spectra (fit.binHz can become finer below)
    std::vector<cd> invBaseL, invBaseR;
    double invBaseBinHz = 0.0, invMixApplied = 0.0;
    if (pooledMode)
    {
        perEar = true;
        if (fine && isDefaultFineParams (p) && ! p.measured->cachedFineHL.empty()
            && p.measured->cachedFineHR.size() == p.measured->cachedFineHL.size() && p.measured->cachedFineBinHz > 0.0)
        {
            fit.binHz = p.measured->cachedFineBinHz;
            fit.hL = p.measured->cachedFineHL;
            fit.hR = p.measured->cachedFineHR;
            fit.spectra = frontSpectraForDisplay (p.measured->front, p.measured->longFront, p.measured->gridFs);
        }
        else
        {
            const auto key = makeFitCacheKey (p.measured->longFront, p.measured->front, p.measured->gridFs,
                                              p.delay48k, p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb,
                                              p.fadeStartHz, p.fadeEndHz, fine, useExtBass);
            const bool needDirectBase = fine && p.sideNaturalHz > 0.0 && p.highBandAllPass && p.measured->longFront.size() >= 2;
            if (loadFitCache (p.fitCachePathUtf8, key, fit) && (! needDirectBase || ! fit.baseL.empty()))
            {
                fit.spectra = frontSpectraForDisplay (p.measured->front, p.measured->longFront, p.measured->gridFs);
            }
            else
            {
                fit = fitLong (p.measured->front, p.measured->longFront, p.measured->gridFs,
                               p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb, p.delay48k, p.fadeStartHz, p.fadeEndHz, true, fine, useExtBass);
                storeFitCache (p.fitCachePathUtf8, key, fit, p.fitCacheMoveFn);
            }
        }
        // LF05 Frequency-Selective Hybrid Multi-Day Room-Invariant Core:
        // keep < 220 Hz 100% on the latest sitting (preserves current bass room modes) while blending in the
        // multi-day room-invariant core above 350 Hz (+1.6..+2.0 dB on unseen next-day sittings).
        if (fine && p.roomInvariantMix > 0.01 && ! p.measured->historyLongFront.empty() && ! p.measured->historyFront.empty())
        {
            auto allF6 = p.measured->front;
            auto allLf = p.measured->longFront;
            allF6.insert (allF6.end(), p.measured->historyFront.begin(), p.measured->historyFront.end());
            allLf.insert (allLf.end(), p.measured->historyLongFront.begin(), p.measured->historyLongFront.end());
            const auto invKey = makeFitCacheKey (allLf, allF6, p.measured->gridFs,
                                                 p.delay48k, p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb,
                                                 p.fadeStartHz, p.fadeEndHz, true, false);
            const bool needDirectBase = p.sideNaturalHz > 0.0 && p.highBandAllPass && p.measured->longFront.size() >= 2;
            PooledFit fitInv;
            if (! loadFitCache (p.fitCachePathUtf8, invKey, fitInv) || (needDirectBase && fitInv.baseL.empty()))
            {
                fitInv = fitLong (allF6, allLf, p.measured->gridFs,
                                  p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb, p.delay48k, p.fadeStartHz, p.fadeEndHz, false, true, false);
                storeFitCache (p.fitCachePathUtf8, invKey, fitInv, p.fitCacheMoveFn);
            }
            const double mix = std::clamp (p.roomInvariantMix, 0.0, 1.0);
            const size_t nb = std::min ({ fit.hL.size(), fit.hR.size(), fitInv.hL.size(), fitInv.hR.size() });
            for (size_t k = 0; k < nb; ++k)
            {
                const double fk = (double) k * fit.binHz;
                const double wHi = mix * octaveRamp (fk, kMultiDaySplitHz[0], kMultiDaySplitHz[1]);
                if (wHi <= 0.0) continue;
                fit.hL[k] = (1.0 - wHi) * fit.hL[k] + wHi * fitInv.hL[k];
                fit.hR[k] = (1.0 - wHi) * fit.hR[k] + wHi * fitInv.hR[k];
            }
            if (! fitInv.baseL.empty() && fitInv.baseL.size() == fitInv.baseR.size())
            {
                invBaseL      = std::move (fitInv.baseL);
                invBaseR      = std::move (fitInv.baseR);
                invBaseBinHz  = fitInv.binHz;
                invMixApplied = mix;
            }
        }
        measuredBinHz = fit.binHz;
        if (std::abs (fit.binHz * double (N) / fs - 1.0) > 1e-9)
        {
            // another sample rate than the measurement's: its bins lie between the fit's. Eight times denser
            // bins (zeros around the impulse response of h - 1), then linear between them
            for (auto* h : { &fit.hL, &fit.hR })
            {
                const size_t n = 2 * (h->size() - 1), big = 8 * n;
                std::vector<cd> t (n, 0.0), wide (big, 0.0);
                for (size_t k = 1; k < n / 2; ++k) { t[k] = (*h)[k] - 1.0; t[n - k] = std::conj (t[k]); }
                t[0] = (*h)[0].real() - 1.0;
                fft (t, true);
                for (size_t i = 0; i < n; ++i) wide[i < n / 2 ? i : big - n + i] = t[i].real();
                fft (wide, false);
                h->resize (big / 2 + 1);
                for (size_t k = 0; k < h->size(); ++k) (*h)[k] = wide[k] + 1.0;
            }
            fit.binHz /= 8.0;
        }
        HrawR.resize ((size_t) Hn);
        for (int k = 0; k < Hn; ++k)
        {
            const double b = double (k) * fs / double (N) / fit.binHz;
            const size_t b0 = (size_t) (b + 1e-6);
            const double fb = std::max (0.0, b - double (b0));
            auto value = [&] (const std::vector<cd>& h) { return b0 + 1 < h.size() ? (1.0 - fb) * h[b0] + fb * h[b0 + 1] : cd (1.0); };
            Hraw[(size_t) k] = value (fit.hL);
            HrawR[(size_t) k] = value (fit.hR);
        }
    }
    else if (perEar)
    {
        const double lambda = exact ? kExactSpotLambda : kPerEarLambda;
        HrawR.resize ((size_t) Hn);
        for (int k = 0; k < Hn; ++k)
        {
            const double f = double (k) * fs / double (N);
            // per ear only inside kPerEarBand: outside it both filters are the symmetric design itself
            // (softCap (h0) = Hraw), not the mean of the per-ear fit
            const double t = exact ? 1.0
                           : std::clamp ((f - kPerEarBand[0]) / (kPerEarBand[1] - kPerEarBand[0]), 0.0, 1.0)
                             * std::clamp ((kPerEarBand[3] - f) / (kPerEarBand[3] - kPerEarBand[2]), 0.0, 1.0);
            if (t <= 0.0) { HrawR[(size_t) k] = Hraw[(size_t) k]; continue; }
            ratiosAt (f);
            // start: the symmetric weighted least squares (fitDifference with 0 iterations, no envelope)
            cd num = 0.0; double den = 0.0;
            for (size_t j = 0; j < K; ++j)
            {
                const cd g = plantG (plants[j], p, 2.0 * kPi * f), xs = 1.0 + g, xd = 1.0 - g;
                const double s2 = std::max (std::norm (xs), 1e-6);
                num += plants[j].priority * std::conj (xd) * xs / s2;
                den += plants[j].priority * std::norm (xd) / s2;
            }
            const cd h0 = den > 1e-18 ? num / den : cd (1.0);
            cd hL = h0, hR = h0;
            for (int it = 0; it < 4; ++it)
            {
                // rows: left ear hL - x hR = 1 + x, right ear y hL - hR = -(1 + y); each weighted by
                // 1 / |wanted signal at that ear|^2 (so the residual is the crosstalk ratio)
                cd A11 = 0.0, A12 = 0.0, A22 = 0.0, r1 = 0.0, r2 = 0.0;
                for (size_t j = 0; j < K; ++j)
                {
                    const double wq = ownEarPerEarWeight (plants[j].subj->position);
                    if (wq <= 0.0) continue;
                    const cd X = ratioX[j], Y = ratioY[j];
                    const double wl = wq / (std::norm ((1.0 + X) + (hL - X * hR)) + 1e-6);
                    const double wr = wq / (std::norm ((1.0 + Y) - (Y * hL - hR)) + 1e-6);
                    A11 += wl + wr * std::norm (Y);
                    A12 += -wl * X - wr * std::conj (Y);
                    A22 += wl * std::norm (X) + wr;
                    r1 += wl * (1.0 + X) - wr * std::conj (Y) * (1.0 + Y);
                    r2 += -wl * std::conj (X) * (1.0 + X) + wr * (1.0 + Y);
                }
                const cd lam = lambda * 0.5 * (A11 + A22);   // * |hL - hR|^2
                const cd a11 = A11 + lam, a22 = A22 + lam, a12 = A12 - lam;
                const cd det = a11 * a22 - a12 * std::conj (a12);
                if (std::abs (det) < 1e-18) break;
                hL = (a22 * r1 - a12 * r2) / det;
                hR = (a11 * r2 - std::conj (a12) * r1) / det;
            }
            // fades from the symmetric design (h0) to the per-ear pair across the band edges
            const cd m = h0 + t * (0.5 * (hL + hR) - h0), q = 0.5 * (hL - hR) * t;
            Hraw[(size_t) k]  = fadeAt (softCap (m + q, ceilAt (f), floorAt (f)), f);
            HrawR[(size_t) k] = fadeAt (softCap (m - q, ceilAt (f), floorAt (f)), f);
        }
    }
    if (plants.size() > 1 && plants[0].measured && p.measured->ownEars && ! pooledMode)
    {
        // own-ear deep bass: phase tapered to 0 at 0 Hz (see kOwnEarsPhaseTaperHz)
        const int kT = std::max (1, (int) std::lround (kOwnEarsPhaseTaperHz * double (N) / fs));
        for (auto* H : { &Hraw, &HrawR })
        {
            if (H->empty()) continue;
            const double ref = std::arg ((*H)[(size_t) kT]);
            for (int k = 0; k < kT; ++k)
                (*H)[(size_t) k] = std::polar (std::abs ((*H)[(size_t) k]), ref * double (k) / double (kT));
        }
    }

    // v1.9.0 Split-Band Disjoint Pre-Delay POCS:
    //   When fine && D >= 256*scale, splits each POCS pass into:
    //     h_lo (<350-600 Hz): full 8/12 ms pre-delay (fadeIn = 48*scale), routed to causal bassTracker (0 borrowed lookahead)
    //     h_hi (>350-600 Hz + delta[D]): strictly 0 on [0..128*scale-1], routed to low-only wavefrontTracker (0.00e+00 chop!)
    //   Total h = h_hi + h_lo achieves 0.00e+00 x=0 live parity, <-49.9 dB >1.7 kHz transparency, and +1.22 dB 60-160 Hz at 9.50 ms!
    const bool splitBass = fine && D >= 256 * scale;
    const int cutHi  = 128 * scale, fadeHi = std::min (std::max (D - cutHi - 64 * scale, cutHi / 8), cutHi / 2);
    const int fadeLo = std::min (D / 2, 48 * scale);
    const int fadeIn = D / 2, fadeOut = L / (fine ? 8 : 4);
    std::vector<double> wLpSplit;
    if (splitBass)
    {
        wLpSplit.resize ((size_t) Hn, 0.0);
        for (int k = 0; k < Hn; ++k)
        {
            const double fk = double (k) * fs / double (N);
            wLpSplit[(size_t) k] = fk <= 350.0 ? 1.0 : fk >= 600.0 ? 0.0
                                 : 0.5 + 0.5 * std::cos (kPi * std::log (fk / 350.0) / std::log (600.0 / 350.0));
        }
    }
    auto window = [&] (int i)
    {
        if (i < fadeIn)       return std::pow (std::sin (0.5 * kPi * i / fadeIn), 2.0);
        if (i >= L - fadeOut) return std::pow (std::cos (0.5 * kPi * (i - (L - fadeOut)) / fadeOut), 2.0);
        return 1.0;
    };
    auto windowLo = [&] (int i)
    {
        double w = 1.0;
        if (i < fadeLo)       w *= std::pow (std::sin (0.5 * kPi * ((double) i + 0.5) / double (fadeLo)), 2.0);
        if (i >= L - fadeOut) w *= std::pow (std::cos (0.5 * kPi * ((double) (i - (L - fadeOut)) + 0.5) / double (fadeOut)), 2.0);
        return w;
    };
    auto windowHi = [&] (int i)
    {
        if (i < cutHi) return 0.0;
        double w = 1.0;
        if (i < cutHi + fadeHi) w *= 0.5 - 0.5 * std::cos (kPi * ((double) (i - cutHi) + 0.5) / double (fadeHi));
        if (i >= L - fadeOut)   w *= std::pow (std::cos (0.5 * kPi * ((double) (i - (L - fadeOut)) + 0.5) / double (fadeOut)), 2.0);
        return w;
    };
    auto firFromBand = [&] (const std::vector<cd>& Hr, double fStartHz, double fEndHz, bool allPassCone = false,
                            int passLimit = -1, std::vector<float>* outBass = nullptr)
    {
        // 2) 1/6-octave smoothing of log-magnitude and phase, then re-apply the envelope.
        //    The per-frequency minimax can switch its active heads abruptly; smoothing keeps H_d
        //    realisable with a short modelling delay (no truncation dips below the envelope floor).
        //    The phase is the circular mean (angle of the summed unit phasors), not the mean of the
        //    unwrapped phase: where inconsistent plants (a real measurement at 5 head positions) make
        //    the per-bin phase jump by about pi, unwrapping picks +-2 pi at random, and smoothing turned
        //    those steps into group delays outside the FIR window: a -24 dB side-filter notch at 1.3 kHz
        //    (envelope -3 dB) and crosstalk 10 dB WORSE than plain stereo there (2026-12-17 measurement).
        std::vector<double> cl ((size_t) Hn + 1, 0.0);
        std::vector<cd> cp ((size_t) Hn + 1, 0.0);
        for (int k = 0; k < Hn; ++k)
        {
            const cd h = Hr[(size_t) k];
            cl[(size_t) k + 1] = cl[(size_t) k] + std::log (std::max (std::abs (h), 1e-9));
            cp[(size_t) k + 1] = cp[(size_t) k] + (std::abs (h) > 1e-12 ? h / std::abs (h) : cd (1.0));
        }
        const double r12 = std::pow (2.0, 0.5 * (exact ? kExactSpotOctaves : 1.0 / 6.0));   // 1/6 octave wide
        std::vector<cd> Df ((size_t) N);
        for (int k = 0; k < Hn; ++k)
        {
            // single-head designs are already smooth, the pooled fit has its own: no smoothing (keeps them exact)
            const bool smooth = plants.size() > 1 && ! pooledMode;
            const int lo = smooth ? std::max (0, (int) std::floor (k / r12)) : k;
            const int hi = smooth ? std::min (Hn - 1, (int) std::ceil (k * r12)) : k;
            const double n = double (hi - lo + 1);
            cd h = std::polar (std::exp ((cl[(size_t) hi + 1] - cl[(size_t) lo]) / n), std::arg (cp[(size_t) hi + 1] - cp[(size_t) lo]));
            const double f = double (k) * fs / double (N);
            if (! pooledMode && (! useFade || f < fEndHz)) h = softCap (h, ceilAt (f), floorAt (f));   // above the fade band it is exactly 1
            if (useFade && f >= fEndHz) h = 1.0;
            Df[(size_t) k] = h * std::polar (1.0, -2.0 * kPi * double (k) * double (D) / double (N));
        }
        std::vector<float> h ((size_t) L), hLo, hHi;
        auto projectSplit = [&] (const std::vector<cd>& Xspec)
        {
            std::vector<cd> Xlo ((size_t) N, 0.0), Xhi ((size_t) N, 0.0);
            for (int k = 0; k < Hn; ++k)
            {
                const cd dly = std::polar (1.0, -2.0 * kPi * double (k) * double (D) / double (N));
                const cd lo = (Xspec[(size_t) k] - dly) * wLpSplit[(size_t) k];
                Xlo[(size_t) k] = lo;
                Xhi[(size_t) k] = Xspec[(size_t) k] - lo;
            }
            Xlo[(size_t) N / 2] = Xlo[(size_t) N / 2].real();
            Xhi[(size_t) N / 2] = Xhi[(size_t) N / 2].real();
            for (int k = 1; k < N / 2; ++k)
            {
                Xlo[(size_t) (N - k)] = std::conj (Xlo[(size_t) k]);
                Xhi[(size_t) (N - k)] = std::conj (Xhi[(size_t) k]);
            }
            fft (Xlo, true);
            fft (Xhi, true);
            hLo.resize ((size_t) L);
            hHi.resize ((size_t) L);
            for (int i = 0; i < L; ++i)
            {
                hLo[(size_t) i] = float (Xlo[(size_t) i].real() * windowLo (i));
                hHi[(size_t) i] = float (Xhi[(size_t) i].real() * windowHi (i));
                h[(size_t) i]   = hHi[(size_t) i] + hLo[(size_t) i];
            }
        };
        if (splitBass)
        {
            projectSplit (Df);
        }
        else
        {
            Df[(size_t) N / 2] = Df[(size_t) N / 2].real();
            for (int k = 1; k < N / 2; ++k) Df[(size_t) (N - k)] = std::conj (Df[(size_t) k]);
            fft (Df, true);
            for (int i = 0; i < L; ++i) h[(size_t) i] = float (Df[(size_t) i].real() * window (i));
        }

        // 3) Envelope projection. Cutting the smoothed response to L windowed taps can push a measured-ear
        //    design past the envelope (2026-12-17 measurement: +4.7 dB at 270 Hz, -6.3 dB at 1.2 kHz with
        //    +-3 dB set). Alternate "magnitude inside the envelope" (hard clamp, phase kept) and "L windowed
        //    taps" until the FIR is within 0.25 dB of it below the fade end. Designs already inside are untouched.
        //    Up to 24 passes (12 until the per-ear filters: the user's first measurement needed 15 for one
        //    of them and ended 0.4 dB under the floor after 12).
        const bool hasValidXtcr = fine && perEar && p.applyClosedLoopResidual && p.measured != nullptr
                               && p.measured->closedLoopResidual.valid
                               && ! p.measured->closedLoopResidual.deltaL.empty()
                               && p.measured->closedLoopResidual.deltaL.size() == p.measured->closedLoopResidual.deltaR.size()
                               && p.measured->closedLoopResidual.binHz > 0.0;
        const double activeDirMagCapDb = hasValidXtcr ? kDirectMagXtcrCapDb : kDirectMagCapDb;
        const int maxPasses = passLimit >= 0 ? passLimit : (pooledMode ? (allPassCone ? 72 : 36) : 24);
        const double envTol = pooledMode ? 0.12 : 0.25;
        auto fadeAlphaD = [&] (double fk)
        {
            double a = 1.0;
            if (pooledMode && useFade && fk > fStartHz)
            {
                if (fk >= fEndHz) a = 0.0;
                else
                {
                    const double x = std::clamp ((std::log (std::max (fk, 1.0)) - std::log (fStartHz))
                                                 / (std::log (fEndHz) - std::log (fStartHz)), 0.0, 1.0);
                    a = 0.5 * (1.0 + std::cos (kPi * x));
                }
            }
            if (allPassCone && p.sideNaturalHz > 0.0)
            {
                const double wm = octaveRamp (fk, p.sideNaturalHz / 1.25, p.sideNaturalHz * 1.25);
                if (p.highBandDirectMag)
                {
                    const double cDb     = std::max (0.5, std::abs (db (ceilAt (fk))));
                    const double capFrac = std::min (1.0, activeDirMagCapDb / cDb);
                    const double wDir    = (1.0 - octaveRamp (fk, kDirectMagFadeHz[0], kDirectMagFadeHz[1])) * capFrac;
                    a = std::min (a, (1.0 - wm) + wm * wDir);
                }
                else
                {
                    a = std::min (a, 1.0 - wm);
                }
            }
            return a;
        };
        auto ceilProj  = [&] (double fk) { return std::pow (ceilAt (fk), fadeAlphaD (fk)); };
        auto floorProj = [&] (double fk) { return floorLin > 0.0 ? std::pow (floorAt (fk), fadeAlphaD (fk)) : 0.0; };
        std::vector<cd> XloCur, XhiCur;
        bool xLoDirty = true, xHiDirty = true;
        for (int pass = 0; pass < maxPasses; ++pass)
        {
            std::vector<cd> X ((size_t) N, 0.0);
            for (int i = 0; i < L; ++i) X[(size_t) i] = h[(size_t) i];
            fft (X, false);
            bool outsideLo = false, outsideHi = false;
            for (int k = 1; k < Hn; ++k)
            {
                const double fk = double (k) * fs / double (N);
                if (! pooledMode && useFade && fk >= fEndHz) break;
                const double top = db (ceilProj (fk)) + envTol, bottom = floorLin > 0.0 ? db (floorProj (fk)) - envTol : -1e9;
                const double m = db (std::abs (X[(size_t) k]));
                if (m > top || m < bottom)
                {
                    if (fk < 620.0)  outsideLo = true;
                    if (fk >= 340.0) outsideHi = true;
                    if (! splitBass) break;
                }
            }
            if (! outsideLo && ! outsideHi) break;
            std::vector<cd> Xprev;
            if (splitBass && (outsideLo != outsideHi))
                Xprev.assign (X.begin(), X.begin() + Hn);
            for (int k = 0; k < Hn; ++k)
            {
                const double fk = double (k) * fs / double (N);
                if (! pooledMode && useFade && fk >= fEndHz) break;
                const double m = std::abs (X[(size_t) k]);
                const double lo = floorProj (fk), hi = ceilProj (fk);
                const double c = std::clamp (m, lo, hi);
                // (the pooled fit's narrow peaks and dips settle too slowly with the plain step;
                //  for exact unit-magnitude all-pass bins where lo == hi, plain c/m projection is monotone and oscillation-free)
                if (m > 1e-12 && c != m)
                    X[(size_t) k] *= (fine && hi > lo * 1.001) ? (c / m) * std::sqrt (c / m) : (c / m);
                else if (m <= 1e-12 && lo >= 0.999)
                    X[(size_t) k] = std::polar (1.0, -2.0 * kPi * double (k) * double (D) / double (N));
            }
            if (splitBass)
            {
                if (outsideLo && outsideHi)
                {
                    projectSplit (X);
                    xLoDirty = true;
                    xHiDirty = true;
                }
                else if (outsideLo)
                {
                    if (xHiDirty)
                    {
                        XhiCur.assign ((size_t) N, 0.0);
                        for (int i = 0; i < L; ++i) XhiCur[(size_t) i] = hHi[(size_t) i];
                        fft (XhiCur, false);
                        xHiDirty = false;
                    }
                    std::vector<cd> Xlo ((size_t) N, 0.0);
                    for (int k = 0; k < Hn; ++k)
                        Xlo[(size_t) k] = (Xprev[(size_t) k] - XhiCur[(size_t) k])
                                        + (X[(size_t) k] - Xprev[(size_t) k]) * wLpSplit[(size_t) k];
                    Xlo[(size_t) N / 2] = Xlo[(size_t) N / 2].real();
                    for (int k = 1; k < N / 2; ++k) Xlo[(size_t) (N - k)] = std::conj (Xlo[(size_t) k]);
                    fft (Xlo, true);
                    for (int i = 0; i < L; ++i)
                    {
                        hLo[(size_t) i] = float (Xlo[(size_t) i].real() * windowLo (i));
                        h[(size_t) i]   = hHi[(size_t) i] + hLo[(size_t) i];
                    }
                    xLoDirty = true;
                }
                else
                {
                    // Freeze hLo (<600 Hz) and isolate high-band delta with (1 - wLpSplit) so extra high-band all-pass
                    // passes NEVER leak sub-350 Hz over-relaxation deltas into the 0..127-chopped hHi branch!
                    if (xLoDirty)
                    {
                        XloCur.assign ((size_t) N, 0.0);
                        for (int i = 0; i < L; ++i) XloCur[(size_t) i] = hLo[(size_t) i];
                        fft (XloCur, false);
                        xLoDirty = false;
                    }
                    std::vector<cd> Xhi ((size_t) N, 0.0);
                    for (int k = 0; k < Hn; ++k)
                        Xhi[(size_t) k] = (Xprev[(size_t) k] - XloCur[(size_t) k])
                                        + (X[(size_t) k] - Xprev[(size_t) k]) * (1.0 - wLpSplit[(size_t) k]);
                    Xhi[(size_t) N / 2] = Xhi[(size_t) N / 2].real();
                    for (int k = 1; k < N / 2; ++k) Xhi[(size_t) (N - k)] = std::conj (Xhi[(size_t) k]);
                    fft (Xhi, true);
                    for (int i = 0; i < L; ++i)
                    {
                        hHi[(size_t) i] = float (Xhi[(size_t) i].real() * windowHi (i));
                        h[(size_t) i]   = hHi[(size_t) i] + hLo[(size_t) i];
                    }
                    xHiDirty = true;
                }
            }
            else
            {
                X[(size_t) N / 2] = X[(size_t) N / 2].real();
                for (int k = 1; k < N / 2; ++k) X[(size_t) (N - k)] = std::conj (X[(size_t) k]);
                fft (X, true);
                for (int i = 0; i < L; ++i) h[(size_t) i] = float (X[(size_t) i].real() * window (i));
            }
        }
        if (outBass != nullptr)
        {
            if (splitBass) *outBass = std::move (hLo);
            else           outBass->clear();
        }
        return h;
    };
    auto firFrom = [&] (const std::vector<cd>& Hr, bool allPassCone = false, int passLimit = -1, std::vector<float>* outBass = nullptr)
    {
        return firFromBand (Hr, p.fadeStartHz, p.fadeEndHz, allPassCone, passLimit, outBass);
    };

    const bool naturalTop = fine && p.sideNaturalHz > 0.0;
    const bool sideTone   = fine && p.sideToneMatch > 0.0;
    res.hs.assign ((size_t) L, 0.0f);
    res.hs[(size_t) D] = 1.0f;                      // centre: exact pure delay
    if (! naturalTop)
    {
        res.hd = firFrom (Hraw, false, -1, &res.hdBass);
        if (perEar) res.hdR = firFrom (HrawR, false, -1, &res.hdBassR);
    }
    res.latency = D;

    // Save pre-crossover front spectra for Analytic Z-Depth Pole-Frequency Warping before crossToNatural mutates Hraw/HrawR.
    const std::vector<cd> HfrontBaseL = (fine && perEar) ? Hraw : std::vector<cd>{};
    const std::vector<cd> HfrontBaseR = (fine && perEar) ? HrawR : std::vector<cd>{};

    // LF06 Hybrid 60 ms (<1.45 kHz) + 6 ms Direct-Sound (1.45->5.2 kHz) Per-Ear Coherence-Gated High-Band:
    // extends direct-wavefront phase up to 5.2 kHz and (when highBandDirectMag is active) bounded 6 ms direct
    // magnitude (+-3 dB, fading cleanly to |H|=1.000 over 3.2-4.8 kHz) with zero late room tail.
    std::vector<double> frontAllPassCohL, frontAllPassCohR;
    std::vector<double> frontDirectCohL, frontDirectCohR;
    std::vector<cd>     HdirL, HdirR;
    if (fine && p.sideNaturalHz > 0.0 && p.highBandAllPass && p.measured != nullptr && p.measured->longFront.size() >= 2)
    {
        std::vector<FrontResponses> twoFront { p.measured->longFront[0], p.measured->longFront[1] };
        const double spBinHz = p.measured->gridFs / double (N);
        auto computePerEarCoh2 = [&] (double winMs, std::vector<double>& outL, std::vector<double>& outR)
        {
            const auto sp = windowedFrontSpectra (twoFront, p.measured->gridFs, N, winMs);
            outL.assign ((size_t) Hn, 0.0);
            outR.assign ((size_t) Hn, 0.0);
            for (int k = 0; k < Hn; ++k)
            {
                const size_t b = (size_t) std::clamp ((int) std::lround ((double (k) * fs / double (N)) / spBinHz), 0, Hn - 1);
                const cd g0L = sp[0][1][b] / (sp[0][0][b] + cd (1e-12, 0.0));
                const cd g1L = sp[1][1][b] / (sp[1][0][b] + cd (1e-12, 0.0));
                const cd g0R = sp[0][2][b] / (sp[0][3][b] + cd (1e-12, 0.0));
                const cd g1R = sp[1][2][b] / (sp[1][3][b] + cd (1e-12, 0.0));
                outL[(size_t) k] = std::cos (std::arg (g0L * std::conj (g1L)));
                outR[(size_t) k] = std::cos (std::arg (g0R * std::conj (g1R)));
            }
            octaveMean (outL, 1.0 / 3.0);
            octaveMean (outR, 1.0 / 3.0);
            for (int k = 0; k < Hn; ++k)
            {
                const double cl = std::clamp (outL[(size_t) k], 0.0, 1.0);
                const double cr = std::clamp (outR[(size_t) k], 0.0, 1.0);
                outL[(size_t) k] = cl * cl;
                outR[(size_t) k] = cr * cr;
            }
        };
        std::vector<double> c60L, c60R, c6L, c6R;
        computePerEarCoh2 (60.0, c60L, c60R);
        computePerEarCoh2 (6.0,  c6L,  c6R);
        frontAllPassCohL.resize ((size_t) Hn, 0.0);
        frontAllPassCohR.resize ((size_t) Hn, 0.0);
        for (int k = 0; k < Hn; ++k)
        {
            const double wd = octaveRamp (double (k) * fs / double (N), kAllPassDirectHz[0], kAllPassDirectHz[1]);
            frontAllPassCohL[(size_t) k] = (1.0 - wd) * c60L[(size_t) k] + wd * c6L[(size_t) k];
            frontAllPassCohR[(size_t) k] = (1.0 - wd) * c60R[(size_t) k] + wd * c6R[(size_t) k];
        }
        frontDirectCohL = std::move (c6L);
        frontDirectCohR = std::move (c6R);

        // 6 ms direct-sound base inverse (reused directly from fitLong or cached in LFC1 with roomTail=false)
        double dirBinHz = measuredBinHz;
        std::vector<cd> bL = fit.baseL, bR = fit.baseR;
        if (bL.empty() || bL.size() != bR.size())
        {
            const auto baseKey = makeFitCacheKey ({}, p.measured->front, p.measured->gridFs,
                                                  p.delay48k, p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb,
                                                  p.fadeStartHz, p.fadeEndHz, false, false);
            PooledFit baseCached;
            if (loadFitCache (p.fitCachePathUtf8, baseKey, baseCached))
            {
                dirBinHz = baseCached.binHz;
                bL = std::move (baseCached.hL);
                bR = std::move (baseCached.hR);
            }
            else
            {
                auto bf = fitLong (p.measured->front, {}, p.measured->gridFs,
                                   p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb,
                                   p.delay48k, p.fadeStartHz, p.fadeEndHz, false, false, false);
                storeFitCache (p.fitCachePathUtf8, baseKey, bf, p.fitCacheMoveFn);
                dirBinHz = bf.binHz;
                bL = std::move (bf.hL);
                bR = std::move (bf.hR);
            }
        }
        if (invMixApplied > 0.0 && ! bL.empty() && bL.size() == bR.size()
            && invBaseL.size() == bL.size() && std::abs (dirBinHz - invBaseBinHz) < 1e-6)
        {
            for (size_t k = 0; k < bL.size(); ++k)
            {
                const double fk = (double) k * dirBinHz;
                const double wHi = invMixApplied * octaveRamp (fk, kMultiDaySplitHz[0], kMultiDaySplitHz[1]);
                if (wHi <= 0.0) continue;
                bL[k] = (1.0 - wHi) * bL[k] + wHi * invBaseL[k];
                bR[k] = (1.0 - wHi) * bR[k] + wHi * invBaseR[k];
            }
        }
        if (! bL.empty() && bL.size() == bR.size() && dirBinHz > 0.0)
        {
            if (std::abs (dirBinHz * double (N) / fs - 1.0) > 1e-9)
            {
                for (auto* h : { &bL, &bR })
                {
                    const size_t n = 2 * (h->size() - 1), big = 8 * n;
                    std::vector<cd> t (n, 0.0), wide (big, 0.0);
                    for (size_t k = 1; k < n / 2; ++k) { t[k] = (*h)[k] - 1.0; t[n - k] = std::conj (t[k]); }
                    t[0] = (*h)[0].real() - 1.0;
                    fft (t, true);
                    for (size_t i = 0; i < n; ++i) wide[i < n / 2 ? i : big - n + i] = t[i].real();
                    fft (wide, false);
                    h->resize (big / 2 + 1);
                    for (size_t k = 0; k < h->size(); ++k) (*h)[k] = wide[k] + 1.0;
                }
                dirBinHz /= 8.0;
            }
            HdirL.resize ((size_t) Hn);
            HdirR.resize ((size_t) Hn);
            for (int k = 0; k < Hn; ++k)
            {
                const double b = double (k) * fs / double (N) / dirBinHz;
                const size_t b0 = (size_t) (b + 1e-6);
                const double fb = std::max (0.0, b - double (b0));
                auto val = [&] (const std::vector<cd>& h) { return b0 + 1 < h.size() ? (1.0 - fb) * h[b0] + fb * h[b0 + 1] : cd (1.0); };
                HdirL[(size_t) k] = val (bL);
                HdirR[(size_t) k] = val (bR);
            }
        }
    }

    // Natural top (see kSideNaturalHz): C1-smooth unit-chord polar crossover toward 1.0.
    // Preserves exact log-linear magnitude |H|^(1-w) without linear complex-cancellation dips, while
    // using the unit-chord direction ap*(H/|H|) + (1-ap) so phase stays smooth across +-pi without winding.
    // When cohPtr is non-null (LF05/LF06 Hybrid All-Pass), magnitude still fades to 1.000 above 1.56 kHz
    // (0.00 dB coloration) while unit-magnitude phase transitions 1.55-2.1 kHz into 6 ms direct phase up to 5.2 kHz.
    const auto* cohUseL = (naturalTop && ! frontAllPassCohL.empty()) ? &frontAllPassCohL : nullptr;
    const auto* cohUseR = (naturalTop && ! frontAllPassCohR.empty()) ? &frontAllPassCohR : nullptr;
    const bool apCone = (cohUseL != nullptr);
    const bool dirMagOn = apCone && p.highBandDirectMag && ! HdirL.empty() && ! frontDirectCohL.empty();
    auto crossToNatural = [&] (std::vector<cd>& H, const std::vector<double>* cohPtr = nullptr,
                               const std::vector<cd>* frontRefPtr = nullptr,
                               const std::vector<cd>* directRefPtr = nullptr,
                               const std::vector<double>* dirCohPtr = nullptr)
    {
        const double fLo = p.sideNaturalHz / 1.25, fHi = p.sideNaturalHz * 1.25;
        // Upgrade #2: when highBandDirectMag is active, fitLong subband 3 (1.5-2.75 kHz) already zeroes >18 ms diffuse
        // reverberation while cancelling coherent 1.5-10 ms desk/first-wall reflections; transition smoothly into 6 ms Hdir
        // across 1.35-2.20 kHz so early reflections in 1.25-2.2 kHz stay cancelled without late-tail smearing.
        const double fEarlyLo = dirMagOn ? 1350.0 : fLo;
        const double fEarlyHi = dirMagOn ? 2200.0 : fHi;
        for (int k = 0; k < Hn && k < (int) H.size(); ++k)
        {
            const double fk = double (k) * fs / double (N);
            const double wm = octaveRamp (fk, fLo, fHi);
            const double am = 1.0 - wm;
            const double wDirM = octaveRamp (fk, fEarlyLo, fEarlyHi);
            double ap = am;
            if (cohPtr != nullptr && (size_t) k < cohPtr->size())
            {
                const double wp = octaveRamp (fk, kAllPassHighHz[0], kAllPassHighHz[1]);
                ap = std::max (am, (1.0 - wp) * (*cohPtr)[(size_t) k]);
            }
            const cd v = H[(size_t) k];
            const double m = std::abs (v);
            if (ap <= 0.0 || m < 1e-12) H[(size_t) k] = cd (1.0);
            else if (am < 1.0 || ap < 1.0)
            {
                cd up = v / m;
                cd z;
                double outM = std::pow (m, am);
                if (cohPtr != nullptr && frontRefPtr != nullptr && (size_t) k < frontRefPtr->size())
                {
                    // frontRefPtr is Center's already-realized FIR spectrum (after crossToNatural + firFrom + matchSideTone),
                    // so its phasor and bounded direct magnitude match Center seamlessly during 3D Kriging pose blending.
                    const cd vf = (*frontRefPtr)[(size_t) k];
                    const double mf = std::abs (vf);
                    const cd uc = mf > 1e-12 ? (vf / mf) : cd (1.0);
                    z = am * up + (1.0 - am) * uc;
                    if (dirMagOn && mf > 1e-9)
                        outM = std::pow (m, am) * std::pow (mf, wm);
                }
                else
                {
                    if (cohPtr != nullptr && directRefPtr != nullptr && (size_t) k < directRefPtr->size())
                    {
                        const cd vd = (*directRefPtr)[(size_t) k];
                        const double md = std::abs (vd);
                        const double wd = octaveRamp (fk, dirMagOn ? fEarlyLo : kAllPassDirectHz[0],
                                                          dirMagOn ? fEarlyHi : kAllPassDirectHz[1]);
                        if (wd > 0.0)
                        {
                            const cd ud = md > 1e-12 ? (vd / md) : cd (1.0);
                            const cd umix = (1.0 - wd) * up + wd * ud;
                            const double um = std::abs (umix);
                            if (um > 1e-12) up = umix / um;
                        }
                        if (dirMagOn && dirCohPtr != nullptr && (size_t) k < dirCohPtr->size() && md > 1e-12)
                        {
                            const double wMagFade = 1.0 - octaveRamp (fk, kDirectMagFadeHz[0], kDirectMagFadeHz[1]);
                            const double dirDb    = std::clamp (db (md), -kDirectMagCapDb, kDirectMagCapDb)
                                                  * (*dirCohPtr)[(size_t) k] * wMagFade;
                            const double earlyDb  = std::clamp (db (m), -kDirectMagCapDb, kDirectMagCapDb)
                                                  * (*cohPtr)[(size_t) k];
                            const double hiMagDb  = (1.0 - wDirM) * earlyDb + wDirM * dirDb;
                            const double roomDb   = db (m);
                            outM = std::pow (10.0, (am * roomDb + wm * hiMagDb) / 20.0);
                        }
                    }
                    z = ap * up + (1.0 - ap);
                }
                const double zm = std::abs (z);
                const double t = std::max (0.0, 1.0 - 4.0 * zm);
                const double den = std::hypot (zm, 0.12 * t * t);
                H[(size_t) k] = outM * (z / den);
            }
        }
    };
    if (naturalTop)
    {
        // Use 4 quick POCS passes ONLY for the pre-sideTone 1/3-octave energy probe (<=0.033 dB vs 36 passes);
        // matchSideTone immediately follows with full 36 passes for the final output FIR.
        const int prePasses = (sideTone && ! fit.spectra.empty()) ? 4 : -1;
        crossToNatural (Hraw, cohUseL, nullptr, HdirL.empty() ? nullptr : &HdirL,
                        frontDirectCohL.empty() ? nullptr : &frontDirectCohL);
        res.hd = firFrom (Hraw, apCone, prePasses, &res.hdBass);
        if (perEar)
        {
            crossToNatural (HrawR, cohUseR, nullptr, HdirR.empty() ? nullptr : &HdirR,
                            frontDirectCohR.empty() ? nullptr : &frontDirectCohR);
            res.hdR = firFrom (HrawR, apCone, prePasses, &res.hdBassR);
        }
    }

    // Side tone (see kSideToneMatch): a gain on the side filters HL, HR (of which hL, hR are the FIRs) that brings the
    // side sound at the two ears toward its XTC-off level. energy (XL, XR, on, off, binHz): the side sound's energy
    // per bin with the filters and without, summed over the ears of the measured position(s) the filters are for.
    std::vector<double> frontSideToneGain ((size_t) Hn, 1.0);
    auto matchSideTone = [&] (std::vector<cd>& HL, std::vector<cd>& HR, std::vector<float>& hL, std::vector<float>& hR,
                              auto&& energy, bool useApCone = false, std::vector<double>* outGain = nullptr,
                              std::vector<float>* outBassL = nullptr, std::vector<float>* outBassR = nullptr)
    {
        auto spectrumOf = [&] (const std::vector<float>& h)
        {
            std::vector<cd> X ((size_t) N, 0.0);
            for (int i = 0; i < L; ++i) X[(size_t) ((i - D + N) % N)] = h[(size_t) i];
            fft (X, false);
            X.resize ((size_t) Hn);
            return X;
        };
        std::vector<double> on, off;
        double binHz = 0.0;
        energy (spectrumOf (hL), spectrumOf (hR), on, off, binHz);
        octaveMean (on, 1.0 / 3.0);
        octaveMean (off, 1.0 / 3.0);
        for (int k = 1; k < Hn; ++k)
        {
            const double f = double (k) * fs / double (N);
            double w = octaveRamp (f, kSideToneHz[0], kSideToneHz[1]) * (1.0 - octaveRamp (f, kSideToneHz[2], kSideToneHz[3]));
            double effShare = p.sideToneMatch;
            double minAdjDb = 0.0;
            bool clampDirEnv = false;
            double wm = 0.0, wMagFade = 1.0;
            if (useApCone && naturalTop)
            {
                wm = octaveRamp (f, p.sideNaturalHz / 1.25, p.sideNaturalHz * 1.25);
                if (dirMagOn)
                {
                    wMagFade = 1.0 - octaveRamp (f, kDirectMagFadeHz[0], kDirectMagFadeHz[1]);
                    w *= wMagFade;
                    effShare = (1.0 - wm) * p.sideToneMatch + wm * std::min (p.sideToneMatch, kDirectMagToneShare);
                    minAdjDb = -2.0 * wm;
                    clampDirEnv = (wm > 0.0);
                }
                else
                {
                    w *= (1.0 - wm);
                }
            }
            const size_t m = (size_t) std::lround (f / binHz);
            if (w <= 0.0 || m >= on.size()) continue;
            const double lostDb = 10.0 * std::log10 ((off[m] + 1e-30) / (on[m] + 1e-30));
            double adjDb = w * std::clamp (effShare * lostDb, minAdjDb, kSideToneMaxDb);
            if (clampDirEnv)
            {
                // 41-1: C1-continuous transition envelope matching firFrom; directional no-harm bounds guarantee lo <= 0 <= hi (zero UB, zero 1004 Hz cliff!)
                const double envHiDb = (1.0 - wm) * p.maxBoostDb + wm * (kDirectMagCapDb * wMagFade);
                const double envLoDb = (1.0 - wm) * p.minGainDb  - wm * (kDirectMagCapDb * wMagFade);
                const double mL0     = db (std::max (std::abs (HL[(size_t) k]), 1e-9));
                const double mR0     = db (std::max (std::abs (HR[(size_t) k]), 1e-9));
                const double loAdj   = std::min (0.0, envLoDb - std::min (mL0, mR0));
                const double hiAdj   = std::max (0.0, envHiDb - std::max (mL0, mR0));
                adjDb = std::clamp (adjDb, loAdj, hiAdj);
            }
            const double g = std::pow (10.0, adjDb / 20.0);
            HL[(size_t) k] *= g;
            HR[(size_t) k] *= g;
            if (outGain != nullptr && (size_t) k < outGain->size()) (*outGain)[(size_t) k] = g;
        }
        hL = firFrom (HL, useApCone, -1, outBassL);
        hR = firFrom (HR, useApCone, -1, outBassR);
    };
    if (sideTone && ! fit.spectra.empty())
        matchSideTone (Hraw, HrawR, res.hd, res.hdR, [&] (const std::vector<cd>& XL, const std::vector<cd>& XR,
                                                         std::vector<double>& on, std::vector<double>& off, double& binHz)
        {
            const size_t bins = fit.spectra[0][0].size();
            binHz = measuredBinHz;
            on.assign (bins, 0.0);
            off.assign (bins, 0.0);
            for (const auto& h : fit.spectra)
                for (size_t ear = 0; ear < 2; ++ear)
                    for (size_t k = 0; k < bins; ++k)
                    {
                        const double b = std::min (double (k) * measuredBinHz / fs * N, N / 2.0 - 1.0);
                        const size_t b0 = (size_t) b;
                        const double fb = b - double (b0);
                        cd u, v, g;
                        earRow (h, ear, k, u, v, g);
                        on[k]  += std::norm (u * ((1.0 - fb) * XL[b0] + fb * XL[b0 + 1]) + v * ((1.0 - fb) * XR[b0] + fb * XR[b0 + 1]));
                        off[k] += std::norm (u + v);
                    }
        }, apCone, &frontSideToneGain, &res.hdBass, &res.hdBassR);
    // v1.8.0 Closed-Loop 2nd-Stage Coherent ILC Multiplicative Residual ("XTCR"):
    // Exact 2x2 cascade C1 = C0 * DeltaC in Mid-Side coordinates:
    //   H1L =  0.5 * (dL - dR) + 0.5 * (dL + dR) * H0L
    //   H1R = -0.5 * (dL - dR) + 0.5 * (dL + dR) * H0R
    // Preserves Mono Centre (L = R) at exact 0.000 dB pure delay, 0 ms added latency, and enforces the loudspeaker
    // envelope below 1.25 kHz and strict |H| = 1.000 all-pass transparency above 1.56 kHz via firFrom(..., apCone).
    const bool useXtcr = fine && perEar && p.applyClosedLoopResidual && p.measured != nullptr
                      && p.measured->closedLoopResidual.valid
                      && ! p.measured->closedLoopResidual.deltaL.empty()
                      && p.measured->closedLoopResidual.deltaL.size() == p.measured->closedLoopResidual.deltaR.size()
                      && p.measured->closedLoopResidual.binHz > 0.0;
    auto evalXtcrDmDs = [&] (double fk, cd& outDm, cd& outDs) noexcept
    {
        outDm = cd (0.0, 0.0);
        outDs = cd (1.0, 0.0);
        if (! useXtcr) return;
        const auto& cr = p.measured->closedLoopResidual;
        const double b  = fk / cr.binHz;
        const size_t b0 = (size_t) std::max (0.0, b);
        const double fb = std::max (0.0, b - double (b0));
        if (b0 + 1 >= cr.deltaL.size()) return;
        cd dL = (1.0 - fb) * cr.deltaL[b0] + fb * cr.deltaL[b0 + 1];
        cd dR = (1.0 - fb) * cr.deltaR[b0] + fb * cr.deltaR[b0 + 1];
        // Taper XTCR cleanly to identity (1, 0) above kAllPassHighHz (4.4-5.2 kHz) so residual energy above the
        // high-band active cone never fights firFrom's unit-magnitude ceiling in POCS.
        if (naturalTop && apCone)
        {
            const double wHi = 1.0 - octaveRamp (fk, kAllPassHighHz[0], kAllPassHighHz[1]);
            dL = cd (1.0, 0.0) + wHi * (dL - cd (1.0, 0.0));
            dR = cd (1.0, 0.0) + wHi * (dR - cd (1.0, 0.0));
        }
        outDm = 0.5 * (dL - dR);
        outDs = 0.5 * (dL + dR);
    };
    auto applyXtcrCascade = [&] (std::vector<cd>& HL, std::vector<cd>& HR)
    {
        if (! useXtcr) return;
        for (int k = 0; k < Hn && k < (int) HL.size() && k < (int) HR.size(); ++k)
        {
            cd dm, ds;
            evalXtcrDmDs (double (k) * fs / double (N), dm, ds);
            HL[(size_t) k] =  dm + ds * HL[(size_t) k];
            HR[(size_t) k] = -dm + ds * HR[(size_t) k];
        }
    };
    // Save pre-XTCR front spectra so off-center poses anchor sub-bass to pre-XTCR Front and apply XTCR exactly ONCE
    const std::vector<cd> HpreXtcrL = Hraw;
    const std::vector<cd> HpreXtcrR = HrawR;
    if (useXtcr)
    {
        auto realizedOf = [&] (const std::vector<float>& h)
        {
            std::vector<cd> X ((size_t) N, 0.0);
            for (int i = 0; i < L && i < (int) h.size(); ++i) X[(size_t) ((i - D + N) % N)] = h[(size_t) i];
            fft (X, false);
            X.resize ((size_t) Hn);
            return X;
        };
        Hraw  = realizedOf (res.hd);
        HrawR = realizedOf (res.hdR.empty() ? res.hd : res.hdR);
        applyXtcrCascade (Hraw, HrawR);
        res.hd  = firFrom (Hraw,  apCone, -1, &res.hdBass);
        res.hdR = firFrom (HrawR, apCone, -1, &res.hdBassR);
    }
    // Realized Center FIR spectra (after crossToNatural + firFrom + matchSideTone) so all off-center poses
    // lock seamlessly onto Center's exact 4096-tap all-pass phase above 1.0-1.56 kHz with zero comb notches.
    std::vector<cd> HfrontRealL, HfrontRealR;
    if (naturalTop && apCone && ! p.curvesOnly)
    {
        auto realizedSpec = [&] (const std::vector<float>& h)
        {
            std::vector<cd> X ((size_t) N, 0.0);
            for (int i = 0; i < L && i < (int) h.size(); ++i) X[(size_t) ((i - D + N) % N)] = h[(size_t) i];
            fft (X, false);
            X.resize ((size_t) Hn);
            return X;
        };
        HfrontRealL = realizedSpec (res.hd);
        HfrontRealR = realizedSpec (res.hdR.empty() ? res.hd : res.hdR);
    }

    auto findPoseToneSubject = [&] (uint32_t kind) -> const MeasuredSubject*
    {
        static constexpr int zone[9] = { 0, 2, 3, 4, 6, 7, 0, 8, 9 };   // MyEars-<n> of each kind
        if (p.measured == nullptr || kind >= 9u || zone[kind] <= 0) return nullptr;
        for (const auto& q : p.measured->subjects)
            if (q.position == zone[kind] && ! q.xLogMag.empty() && ! q.yLogMag.empty()) return &q;
        return nullptr;
    };

    // the same for a head-tracking pose filter, from the 6 ms responses of its own zone in the ear file
    auto matchPoseTone = [&] (const CachedPoseSpectrum& pose, std::vector<cd>& HL, std::vector<cd>& HR,
                              std::vector<float>& hL, std::vector<float>& hR,
                              std::vector<float>* outBassL = nullptr, std::vector<float>* outBassR = nullptr)
    {
        const uint32_t kind = pose.kind;
        const MeasuredSubject* s = findPoseToneSubject (kind);
        if (s == nullptr) return;
        double lag = 0.0, gain = 1.0;                            // shifted poses run behind the wavefront tracker
        const double spkDistCm = std::clamp (p.distanceM * 100.0, 45.0, 500.0);
        if (pose.truePose)
            lag = std::clamp (headDelaySeconds (pose.xCm, pose.zCm, spkDistCm, p.halfAngleDeg), -kLowAlignMaxUs * 1.0e-6, kLowAlignMaxUs * 1.0e-6);
        else if (kind >= 4u)
        {
            const double a = p.halfAngleDeg * kPi / 180.0, sx = spkDistCm * std::sin (a), sz = spkDistCm * std::cos (a);
            const double dL = std::hypot (sx + pose.xCm, sz), dR = std::hypot (sx - pose.xCm, sz);
            lag  = (dL - dR) / 34300.0;
            gain = std::clamp (dR / dL, 0.75, 1.33);
        }
        matchSideTone (HL, HR, hL, hR, [&] (const std::vector<cd>& XL, const std::vector<cd>& XR,
                                            std::vector<double>& on, std::vector<double>& off, double& binHz)
        {
            binHz = fs / double (N);
            on.assign ((size_t) Hn, 0.0);
            off.assign ((size_t) Hn, 0.0);
            for (int k = 0; k < Hn; ++k)
            {
                const double f = double (k) * binHz;
                const cd r = std::polar (gain, -2.0 * kPi * f * lag * (pose.truePose ? lowAlignShare (f) : 1.0));
                const cd x = p.measured->ratio (s->xLogMag, s->xPhase, f) * r, y = p.measured->ratio (s->yLogMag, s->yPhase, f) / r;
                on[(size_t) k]  = std::norm (XL[(size_t) k] - x * XR[(size_t) k]) + std::norm (y * XL[(size_t) k] - XR[(size_t) k]);
                off[(size_t) k] = std::norm (1.0 - x) + std::norm (y - 1.0);
            }
        }, apCone, nullptr, outBassL, outBassR);
    };

    // Multi-pose head-tracking filter bank (delay-normalized to peak at D so convex interpolation is 100% comb-free):
    //   1. Prefer full 150 ms precomputed XTPM pose spectra from tracking measurements.
    //   2. Fall back seamlessly on legacy 5-position files by extracting turned-head (MyEars-2, MyEars-3) ear-shadow deltas.
    if (pooledMode && p.measured != nullptr)
    {
        auto resamplePoseSpec = [&] (double srcBinHz, std::vector<cd> sL, std::vector<cd> sR,
                                     std::vector<cd>& dstL, std::vector<cd>& dstR,
                                     uint32_t poseKind = 0u, bool posePreLF05 = false)
        {
            if (std::abs (srcBinHz * double (N) / fs - 1.0) > 1e-9)
            {
                for (auto* h : { &sL, &sR })
                {
                    const size_t n = 2 * (h->size() - 1), big = 8 * n;
                    std::vector<cd> t (n, 0.0), wide (big, 0.0);
                    for (size_t k = 1; k < n / 2; ++k) { t[k] = (*h)[k] - 1.0; t[n - k] = std::conj (t[k]); }
                    t[0] = (*h)[0].real() - 1.0;
                    fft (t, true);
                    for (size_t i = 0; i < n; ++i) wide[i < n / 2 ? i : big - n + i] = t[i].real();
                    fft (wide, false);
                    h->resize (big / 2 + 1);
                    for (size_t k = 0; k < h->size(); ++k) (*h)[k] = wide[k] + 1.0;
                }
                srcBinHz /= 8.0;
            }
            dstL.resize ((size_t) Hn);
            dstR.resize ((size_t) Hn);
            const double loHz   = (useExtBass && posePreLF05) ? kLongBassCrossHz[0] : ((poseKind >= 16u) ? 115.0 : 75.0);
            const double spanHz = (useExtBass && posePreLF05) ? (kLongBassCrossHz[1] - kLongBassCrossHz[0]) : 70.0;
            for (int k = 0; k < Hn; ++k)
            {
                const double fk = double (k) * fs / double (N);
                const double b = fk / srcBinHz;
                const size_t b0 = (size_t) (b + 1e-6);
                const double fb = std::max (0.0, b - double (b0));
                auto val = [&] (const std::vector<cd>& h) { return b0 + 1 < h.size() ? (1.0 - fb) * h[b0] + fb * h[b0 + 1] : cd (1.0); };
                // Anchor deep modal sub-bass smoothly to pre-XTCR LF05 142 ms Front (avoiding double XTCR cascade!)
                const double wPose = fk <= loHz ? 0.0 : fk >= loHz + spanHz ? 1.0 : 0.5 - 0.5 * std::cos (kPi * (fk - loHz) / spanHz);
                dstL[(size_t) k] = (1.0 - wPose) * HpreXtcrL[(size_t) k] + wPose * val (sL);
                dstR[(size_t) k] = (1.0 - wPose) * HpreXtcrR[(size_t) k] + wPose * val (sR);
            }
        };

        bool reclineSkippedDup = false;
        if (! p.measured->cachedPoses.empty())
        {
            const double measAngDeg = std::clamp (std::abs (p.measured->poseHalfAngleDeg), 8.0, 55.0);
            const double measDistCm = std::clamp (p.measured->poseDistCm, 45.0, 500.0);
            const double playAngDeg = std::clamp (std::abs (p.halfAngleDeg), 8.0, 55.0);
            const double playDistCm = std::clamp (p.distanceM * 100.0, 45.0, 500.0);

            auto poseLike4D = [] (double ax, double ay, double az, double ayaw, double bx, double by, double bz, double byaw) noexcept
            {
                const double d2 = ((ax - bx) / 9.0) * ((ax - bx) / 9.0) + ((ay - by) / 11.0) * ((ay - by) / 11.0)
                                + ((az - bz) / 18.0) * ((az - bz) / 18.0) + ((ayaw - byaw) / 20.0) * ((ayaw - byaw) / 20.0);
                const double r  = std::sqrt (3.0 * d2);
                return (1.0 + r) * std::exp (-r);
            };

            for (const auto& cp : p.measured->cachedPoses)
            {
                if (cp.hL.empty() || cp.hL.size() != cp.hR.size() || cp.binHz <= 0.0 || res.poseBank.size() >= 31)
                    continue;
                // Skip duplicate truePose anchors sitting inside the Front sweet-spot bubble (matches PoseBlend::kMaxAnchorLikeness
                // for 9-pose or kScanMaxAnchorLikeness for 45s dense scan poses) so Kriging stays well-conditioned.
                if (cp.truePose)
                {
                    double maxL = poseLike4D (cp.xCm, cp.yCm, cp.zCm, cp.yawDeg, 0.0, 0.0, 0.0, 0.0);
                    for (const auto& prev : res.poseBank)
                        if (prev.truePose)
                            maxL = std::max (maxL, poseLike4D (cp.xCm, cp.yCm, cp.zCm, cp.yawDeg, prev.xCm, prev.yCm, prev.zCm, prev.yawDeg));
                    const double dupLim = (cp.kind >= 16u) ? 0.968 : 0.948;
                    if (maxL >= dupLim)
                    {
                        if (cp.kind == 8u) reclineSkippedDup = true;
                        continue;
                    }
                }
                Result::OffCenterPoseFir pf;
                pf.kind     = cp.kind;
                pf.xCm      = cp.xCm;
                pf.yCm      = cp.yCm;
                pf.zCm      = cp.zCm;
                pf.yawDeg   = cp.yawDeg;
                pf.truePose = cp.truePose;
                if (! p.curvesOnly)
                {
                    std::vector<cd> srcHL = cp.hL, srcHR = cp.hR;
                    // Keep legacy LF03 XTPM off-center poses phase-coherent with LF04 Front in 105-280 Hz
                    if (cp.legacyTag && fine)
                    {
                        for (size_t k = 0; k < srcHL.size(); ++k)
                        {
                            const cd phLead = bassLeadPhasor ((double) k * cp.binHz);
                            srcHL[k] *= phLead;
                            srcHR[k] *= phLead;
                        }
                    }
                    // LF06 Multi-Day All-Pose Invariant Bank (XTRH v2): keep < 220 Hz on latest sitting
                    // while blending same-setup historical poses > 350 Hz (+0.91 dB across 5 off-center poses in LODO).
                    if (fine && p.roomInvariantMix > 0.01 && ! p.measured->historyPoses.empty())
                    {
                        std::vector<const CachedPoseSpectrum*> matched;
                        for (const auto& hp : p.measured->historyPoses)
                        {
                            if (hp.truePose != cp.truePose) continue;
                            const bool freeKind = (cp.kind >= 16u || hp.kind >= 16u);
                            if (! freeKind && hp.kind != cp.kind) continue;
                            if (hp.hL.size() != srcHL.size() || hp.hR.size() != srcHR.size()
                                || std::abs (hp.binHz - cp.binHz) > 1e-6) continue;
                            if (std::abs (hp.xCm - cp.xCm) > 6.0f || std::abs (hp.yCm - cp.yCm) > 6.0f
                                || std::abs (hp.zCm - cp.zCm) > 8.0f || std::abs (hp.yawDeg - cp.yawDeg) > 10.0f) continue;
                            if (freeKind && poseLike4D (cp.xCm, cp.yCm, cp.zCm, cp.yawDeg,
                                                        hp.xCm, hp.yCm, hp.zCm, hp.yawDeg) < 0.86) continue;
                            matched.push_back (&hp);
                        }
                        if (! matched.empty())
                        {
                            const double invN = 1.0 / double (matched.size() + 1);
                            const double mix  = std::clamp (p.roomInvariantMix, 0.0, 1.0);
                            for (size_t k = 0; k < srcHL.size(); ++k)
                            {
                                const double wHi = mix * octaveRamp ((double) k * cp.binHz, kMultiDaySplitHz[0], kMultiDaySplitHz[1]);
                                if (wHi <= 0.0) continue;
                                cd avgL = srcHL[k], avgR = srcHR[k];
                                for (const auto* hp : matched) { avgL += hp->hL[k]; avgR += hp->hR[k]; }
                                avgL *= invN; avgR *= invN;
                                srcHL[k] = (1.0 - wHi) * srcHL[k] + wHi * avgL;
                                srcHR[k] = (1.0 - wHi) * srcHR[k] + wHi * avgR;
                            }
                        }
                    }
                    // Re-warp baked XTPM low-frequency wavefront phase if playback speaker geometry differs from measured geometry
                    if (cp.truePose)
                    {
                        const double lagMeas = std::clamp (headDelaySeconds (cp.xCm, cp.zCm, measDistCm, measAngDeg),
                                                           -kLowAlignMaxUs * 1.0e-6, kLowAlignMaxUs * 1.0e-6);
                        const double lagPlay = std::clamp (headDelaySeconds (cp.xCm, cp.zCm, playDistCm, playAngDeg),
                                                           -kLowAlignMaxUs * 1.0e-6, kLowAlignMaxUs * 1.0e-6);
                        const double dLagUs  = (lagPlay - lagMeas) * 1.0e6;
                        if (std::abs (dLagUs) > 0.2)
                        {
                            for (size_t k = 0; k < srcHL.size(); ++k)
                            {
                                const double f   = (double) k * cp.binHz;
                                const double usF = dLagUs * lowAlignShare (f);
                                if (std::abs (usF) <= 1.0e-4) continue;
                                const double most  = std::pow (10.0, defaultFineEnvelopeDb (f) / 20.0);
                                const double least = std::pow (10.0, -defaultFineFloorDb (f) / 20.0);
                                const cd turn      = std::polar (1.0, 2.0 * kPi * f * usF * 1.0e-6);
                                const cd l = srcHL[k], r = srcHR[k];
                                const cd over      = std::conj (l + r) / (std::norm (l + r) + 1.0e-3);
                                auto inside = [&] (cd h, double was)
                                {
                                    const double m = std::max (std::abs (h), 1.0e-9);
                                    return h * (std::clamp (m, std::min (least, was), std::max (most, was)) / m);
                                };
                                srcHL[k] = inside (l + (1.0 - std::conj (turn)) * (1.0 - l * l) * over, std::abs (l));
                                srcHR[k] = inside (r + (1.0 - turn) * (1.0 - r * r) * over, std::abs (r));
                            }
                        }
                    }
                    std::vector<cd> pHL, pHR;
                    resamplePoseSpec (cp.binHz, std::move (srcHL), std::move (srcHR), pHL, pHR, cp.kind, cp.preLF05);
                    const bool willMatchTone = sideTone && (findPoseToneSubject (cp.kind) != nullptr);
                    // For 45s Continuous Scan poses (kind >= 16) that have no discrete MyEars-N zone subject,
                    // apply Front's calibrated side-tone compensation so off-center 1.0-1.56 kHz timbre never drops -1.5..-3 dB.
                    if (sideTone && ! willMatchTone)
                        for (int k = 1; k < Hn; ++k)
                        {
                            pHL[(size_t) k] *= frontSideToneGain[(size_t) k];
                            pHR[(size_t) k] *= frontSideToneGain[(size_t) k];
                        }
                    applyXtcrCascade (pHL, pHR);   // apply XTCR once BEFORE crossToNatural (HfrontRealL/R already carry 1x XTCR)
                    if (naturalTop)
                    {
                        crossToNatural (pHL, cohUseL, HfrontRealL.empty() ? nullptr : &HfrontRealL);
                        crossToNatural (pHR, cohUseR, HfrontRealR.empty() ? nullptr : &HfrontRealR);
                        // v1.16.0 Upgrade #4B: For Z-depth poses (LeanFwd/Desk/Recline), preserve each pose's own
                        // measured 6 ms direct-sound 1.25-4.8 kHz acoustic shift (wider speaker angle / ITD pole shift)
                        // with unintended lateral dTau stripped and phase deviation bounded <= +-55 deg (guarantees
                        // <= -1.35 dB worst 50% Kriging midpoint dip while gaining +0.8..+2.2 dB room / +1.4..+3.9 dB direct).
                        if (dirMagOn && ! frontDirectCohL.empty() && ! frontDirectCohR.empty()
                            && (cp.kind == 3u || cp.kind == 7u || cp.kind == 8u))
                        {
                            if (const MeasuredSubject* sZ = findPoseToneSubject (cp.kind))
                            {
                                const double dTauZ = headDelaySeconds ((double) cp.xCm, (double) cp.zCm, measDistCm, measAngDeg);
                                constexpr double kZMagLo = 0.7498942093324559;   // -2.5 dB
                                constexpr double kZMagHi = 1.3335214321633240;   // +2.5 dB
                                for (int k = 1; k < Hn; ++k)
                                {
                                    const double fk   = double (k) * fs / double (N);
                                    const double wLo  = octaveRamp (fk, 1350.0, 1750.0);
                                    const double wHi  = 1.0 - octaveRamp (fk, kAllPassHighHz[0], kAllPassHighHz[1]);
                                    if (wLo <= 0.0 || wHi <= 0.0) continue;
                                    const double wMag = 1.0 - octaveRamp (fk, kDirectMagFadeHz[0], kDirectMagFadeHz[1]);
                                    const cd stripL   = std::polar (1.0, -2.0 * kPi * fk * dTauZ);
                                    auto capZ = [] (cd c) { const double m = std::abs (c); return m > 0.55 ? c * (0.55 / m) : c; };
                                    const cd cL  = capZ (p.measured->ratio (sZ->xLogMag, sZ->xPhase, fk) * stripL);
                                    const cd cR  = capZ (p.measured->ratio (sZ->yLogMag, sZ->yPhase, fk) * std::conj (stripL));
                                    const cd pr  = cL * cR;
                                    const cd den = cd (1.0) - pr + cd (0.05, 0.0);
                                    const cd hOptL = (cd (1.0) + 2.0 * cL + pr) / den;
                                    const cd hOptR = (cd (1.0) + 2.0 * cR + pr) / den;
                                    // Smooth branch-cut-free phasor bound: z = uBase + r*uOpt (r <= 0.78 -> |dPh| <= arcsin(0.78) = 51.3 deg,
                                    // smoothly returning to Front at +-180 deg -> zero Gibbs cliff and <= -1.0 dB midpoint Kriging dip!)
                                    auto blendZ = [&] (cd hBase, cd hOpt, double coh)
                                    {
                                        const double mBase = std::max (std::abs (hBase), 1e-9);
                                        const double mOpt  = std::clamp (std::abs (hOpt), kZMagLo, kZMagHi);
                                        const cd uBase = hBase / mBase;
                                        const cd uOpt  = std::abs (hOpt) > 1e-9 ? (hOpt / std::abs (hOpt)) : uBase;
                                        const double rPh = 0.78 * wLo * wHi * coh;
                                        const cd zPh   = uBase + rPh * uOpt;
                                        const cd uOut  = std::abs (zPh) > 1e-6 ? (zPh / std::abs (zPh)) : uBase;
                                        // Fade magnitude back toward Front when uOpt opposes uBase (cos < 0) so midpoint never dips
                                        const double align = std::clamp (0.5 + 0.5 * std::real (uOpt * std::conj (uBase)), 0.0, 1.0);
                                        const double mOut  = std::clamp (mBase * std::pow (mOpt / mBase, wLo * wMag * coh * align), kZMagLo, kZMagHi);
                                        return mOut * uOut;
                                    };
                                    pHL[(size_t) k] = blendZ (pHL[(size_t) k], hOptL, frontDirectCohL[(size_t) k]);
                                    pHR[(size_t) k] = blendZ (pHR[(size_t) k], hOptR, frontDirectCohR[(size_t) k]);
                                }
                            }
                        }
                    }
                    const int posePrePasses = willMatchTone ? 2 : -1;
                    pf.hd  = firFrom (pHL, apCone, posePrePasses, &pf.hdBass);
                    pf.hdR = firFrom (pHR, apCone, posePrePasses, &pf.hdBassR);
                    if (willMatchTone) matchPoseTone (cp, pHL, pHR, pf.hd, pf.hdR, &pf.hdBass, &pf.hdBassR);
                }
                res.poseBank.push_back (std::move (pf));
            }
        }
        else if (p.measured->perEar)
        {
            // Legacy 5-position own-ear file fallback: extract head-rotation ear-shadow deltas from MyEars-2 & MyEars-3
            const MeasuredSubject* sFront = nullptr;
            for (const auto& s : p.measured->subjects)
                if (s.position == 1 || s.position == 5) { sFront = &s; break; }

            if (sFront != nullptr && ! sFront->xPhase.empty() && ! sFront->yPhase.empty())
            {
                auto phaseDiffAt = [&] (const MeasuredSubject& s, double fHz)
                {
                    const double bf = std::clamp (fHz / p.measured->gridFs * p.measured->gridN, 0.0, p.measured->gridN / 2.0 - 1.001);
                    const size_t b0 = (size_t) bf;
                    const double fb = bf - (double) b0;
                    const double px = (1.0 - fb) * s.xPhase[b0] + fb * s.xPhase[b0 + 1];
                    const double py = (1.0 - fb) * s.yPhase[b0] + fb * s.yPhase[b0 + 1];
                    return px - py;
                };
                const double baseSlope = (phaseDiffAt (*sFront, 900.0) - phaseDiffAt (*sFront, 250.0)) / (2.0 * kPi * 650.0);

                auto solve2x2 = [] (cd X, cd Y, double lam, cd& outL, cd& outR)
                {
                    cd hL = 1.0, hR = 1.0;
                    for (int it = 0; it < 3; ++it)
                    {
                        const double wl = 1.0 / (std::norm ((1.0 + X) + (hL - X * hR)) + 1e-4);
                        const double wr = 1.0 / (std::norm ((1.0 + Y) - (Y * hL - hR)) + 1e-4);
                        const cd A11 = wl + wr * std::norm (Y), A22 = wl * std::norm (X) + wr;
                        const cd A12 = -wl * X - wr * std::conj (Y);
                        const cd r1  = wl * (1.0 + X) - wr * std::conj (Y) * (1.0 + Y);
                        const cd r2  = -wl * std::conj (X) * (1.0 + X) + wr * (1.0 + Y);
                        const cd rg  = lam * 0.5 * (A11 + A22);
                        const cd a11 = A11 + rg, a22 = A22 + rg, a12 = A12 - rg;
                        const cd det = a11 * a22 - a12 * std::conj (a12);
                        if (std::abs (det) < 1e-18) break;
                        hL = (a22 * r1 - a12 * r2) / det;
                        hR = (a11 * r2 - std::conj (a12) * r1) / det;
                    }
                    outL = hL; outR = hR;
                };

                bool hasLeftYaw = false, hasRightYaw = false;
                for (const auto& s : p.measured->subjects)
                {
                    if ((s.position != 2 && s.position != 3) || s.xLogMag.empty() || s.yLogMag.empty())
                        continue;
                    // px - py = arg(R_L / L_L) - arg(L_R / R_R) = -w * (ITD_R - ITD_L) = +w * (ITD_L - ITD_R),
                    // so d(px - py)/dw = +(ITD_L - ITD_R): positive when head turns RIGHT (+yaw), negative when LEFT (-yaw)!
                    const double turnSlope = (phaseDiffAt (s, 900.0) - phaseDiffAt (s, 250.0)) / (2.0 * kPi * 650.0);
                    const double diffUs = (turnSlope - baseSlope) * 1.0e6;
                    const float yawDeg = (float) std::clamp (diffUs / 19.5, -25.0, 25.0);
                    if (std::abs (yawDeg) < 2.0f)
                        continue;
                    const uint32_t kind = yawDeg < 0.0f ? 1u : 2u;
                    if ((kind == 1u && hasLeftYaw) || (kind == 2u && hasRightYaw))
                        continue;

                    Result::OffCenterPoseFir pf;
                    pf.kind   = kind;
                    pf.yawDeg = yawDeg;
                    if (! p.curvesOnly)
                    {
                        std::vector<cd> pHL = HpreXtcrL, pHR = HpreXtcrR;
                        for (int k = 1; k < Hn; ++k)
                        {
                            const double fk = double (k) * fs / double (N);
                            if (fk <= 220.0 || fk >= 3500.0) continue;
                            const double wBand = (fk < 420.0 ? 0.5 - 0.5 * std::cos (kPi * (fk - 220.0) / 200.0) : 1.0)
                                               * (fk > 2500.0 ? 0.5 + 0.5 * std::cos (kPi * (fk - 2500.0) / 1000.0) : 1.0);
                            cd fL, fR, tL, tR;
                            solve2x2 (p.measured->ratio (sFront->xLogMag, sFront->xPhase, fk),
                                      p.measured->ratio (sFront->yLogMag, sFront->yPhase, fk), 0.15, fL, fR);
                            solve2x2 (p.measured->ratio (s.xLogMag, s.xPhase, fk),
                                      p.measured->ratio (s.yLogMag, s.yPhase, fk), 0.15, tL, tR);
                            auto applyDelta = [wBand] (cd base, cd turn, cd frontRef)
                            {
                                if (std::abs (frontRef) < 1e-6 || std::abs (turn) < 1e-6) return base;
                                const cd ratio = turn / frontRef;
                                const double magDb = std::clamp (20.0 * std::log10 (std::abs (ratio)), -4.2, 4.2) * wBand;
                                const double ang   = std::clamp (std::arg (ratio), -0.90, 0.90) * wBand;
                                return base * std::polar (std::pow (10.0, magDb / 20.0), ang);
                            };
                            pHL[(size_t) k] = applyDelta (HpreXtcrL[(size_t) k], tL, fL);
                            pHR[(size_t) k] = applyDelta (HpreXtcrR[(size_t) k], tR, fR);
                        }
                        applyXtcrCascade (pHL, pHR);
                        if (naturalTop)
                        {
                            crossToNatural (pHL, cohUseL, HfrontRealL.empty() ? nullptr : &HfrontRealL);
                            crossToNatural (pHR, cohUseR, HfrontRealR.empty() ? nullptr : &HfrontRealR);
                        }
                        pf.hd  = firFrom (pHL, apCone, -1, &pf.hdBass);
                        pf.hdR = firFrom (pHR, apCone, -1, &pf.hdBassR);
                    }
                    res.poseBank.push_back (std::move (pf));
                    if (kind == 1u) hasLeftYaw = true; else hasRightYaw = true;
                }
            }
        }

        // LF05 Analytic Z-Depth Pole-Frequency Warping:
        // Moving forward/back by dz widens/narrows speaker half-angle theta0 -> theta(dz), scaling the direct XTC
        // pole frequency by Woodworth ratio R(dz) = (theta(dz)+sin theta(dz))/(theta0+sin theta0).
        // Synthesizes missing Z anchors for 15-sec Quick Front (LeanFwd/Desk/Recline) or replaces a skipped duplicate Recline in 9-pose files.
        if (fine && perEar && naturalTop && p.synthAnalyticZ && ! p.measured->longFront.empty()
            && ! HfrontBaseL.empty() && HfrontBaseL.size() == HfrontBaseR.size() && res.poseBank.size() < 31)
        {
            const bool hadCachedPoses = ! p.measured->cachedPoses.empty();
            bool hasLeanFwd = false, hasDesk = false, hasRecline = false;
            for (const auto& pf : res.poseBank)
            {
                if (! pf.truePose) continue;
                if (pf.zCm >= 8.0f && pf.zCm <= 22.0f && std::abs (pf.xCm) <= 6.0f) hasLeanFwd = true;
                if (pf.zCm >  22.0f && std::abs (pf.xCm) <= 8.0f)                   hasDesk    = true;
                if (pf.zCm <= -5.0f && std::abs (pf.xCm) <= 6.0f)                   hasRecline = true;
            }
            if (! hadCachedPoses || reclineSkippedDup)
            {
                const double th0 = std::clamp (std::abs (p.halfAngleDeg), 8.0, 55.0) * (kPi / 180.0);
                const double distCm = std::clamp (p.distanceM * 100.0, 45.0, 500.0);
                const double sx = distCm * std::sin (th0), sz = distCm * std::cos (th0);
                const double f0 = th0 + std::sin (th0);
                auto smoothOct3 = [&] (const std::vector<cd>& H)
                {
                    std::vector<double> cl ((size_t) Hn + 1, 0.0);
                    std::vector<cd> cpSum ((size_t) Hn + 1, 0.0);
                    for (int k = 0; k < Hn; ++k)
                    {
                        const double m = std::abs (H[(size_t) k]);
                        cl[(size_t) k + 1]    = cl[(size_t) k] + std::log (std::max (m, 1e-9));
                        cpSum[(size_t) k + 1] = cpSum[(size_t) k] + (m > 1e-12 ? H[(size_t) k] / m : cd (1.0));
                    }
                    const double r12 = std::pow (2.0, 1.0 / 6.0);
                    std::vector<cd> sm ((size_t) Hn, cd (1.0));
                    for (int k = 0; k < Hn; ++k)
                    {
                        const int lo = std::max (0, (int) std::floor (k / r12));
                        const int hi = std::min (Hn - 1, (int) std::ceil (k * r12));
                        sm[(size_t) k] = std::polar (std::exp ((cl[(size_t) hi + 1] - cl[(size_t) lo]) / double (hi - lo + 1)),
                                                     std::arg (cpSum[(size_t) hi + 1] - cpSum[(size_t) lo]));
                    }
                    return sm;
                };
                const auto HsmL = smoothOct3 (HfrontBaseL), HsmR = smoothOct3 (HfrontBaseR);
                auto warpForZ = [&] (const std::vector<cd>& Hsrc, const std::vector<cd>& Hsm, double dzCm)
                {
                    const double th1 = std::atan2 (sx, std::max (35.0, sz - dzCm));
                    const double ratio = std::clamp ((th1 + std::sin (th1)) / std::max (f0, 1e-6), 0.72, 1.45);
                    const double binHzOut = fs / double (N);
                    std::vector<cd> out ((size_t) Hn, cd (1.0, 0.0));
                    auto interpPolar = [&] (const std::vector<cd>& arr, int b0, double fb, double& magOut, cd& uOut)
                    {
                        const cd v0 = arr[(size_t) b0], v1 = arr[(size_t) (b0 + 1)];
                        const double m0 = std::max (std::abs (v0), 1e-9), m1 = std::max (std::abs (v1), 1e-9);
                        magOut = std::exp ((1.0 - fb) * std::log (m0) + fb * std::log (m1));
                        const cd u = (1.0 - fb) * (v0 / m0) + fb * (v1 / m1);
                        const double um = std::abs (u);
                        uOut = um > 1e-9 ? u / um : cd (1.0);
                    };
                    for (int k = 0; k < Hn; ++k)
                    {
                        const double fk = double (k) * binHzOut;
                        const double b = std::clamp (fk * ratio / binHzOut, 0.0, double (Hn - 1) - 1e-6);
                        const int b0 = (int) b;
                        const double fb = b - double (b0);
                        double mf = 1.0, ms = 1.0; cd uf (1.0), us (1.0);
                        interpPolar (Hsrc, b0, fb, mf, uf);
                        interpPolar (Hsm,  b0, fb, ms, us);
                        const double ms0 = std::max (std::abs (Hsm[(size_t) k]), 1e-9);
                        const cd     us0 = Hsm[(size_t) k] / ms0;
                        const double mb0 = std::max (std::abs (Hsrc[(size_t) k]), 1e-9);
                        const cd     ub0 = Hsrc[(size_t) k] / mb0;
                        // Above 500-900 Hz, warp only the 1/3-octave smooth direct-sound trend so fine room combs stay in-phase with Front
                        const double wFine = 1.0 - octaveRamp (fk, 500.0, 900.0);
                        const double mDir  = mb0 * (ms / ms0);
                        const cd     uDir  = ub0 * (us * std::conj (us0));
                        const double mWarp = std::pow (mf, wFine) * std::pow (mDir, 1.0 - wFine);
                        const cd     uMix  = wFine * uf + (1.0 - wFine) * uDir;
                        const cd     uWarp = std::abs (uMix) > 1e-9 ? uMix / std::abs (uMix) : ub0;
                        const double wBlend = 1.0 - octaveRamp (fk, 1200.0, 1800.0);
                        const double mFin   = std::pow (mWarp, wBlend) * std::pow (mb0, 1.0 - wBlend);
                        const cd     uFin   = wBlend * uWarp + (1.0 - wBlend) * ub0;
                        out[(size_t) k] = std::abs (uFin) > 1e-9 ? (mFin * (uFin / std::abs (uFin))) : Hsrc[(size_t) k];
                    }
                    return out;
                };
                struct VirtZ { uint32_t kind; float zCm; bool needed; };
                const VirtZ targets[] = {
                    { 3u, +15.0f, ! hadCachedPoses && ! hasLeanFwd },
                    { 7u, +29.0f, ! hadCachedPoses && ! hasDesk },
                    { 8u, -12.0f, (! hadCachedPoses || reclineSkippedDup) && ! hasRecline }
                };
                for (const auto& t : targets)
                {
                    if (! t.needed || res.poseBank.size() >= 31) continue;
                    Result::OffCenterPoseFir pf;
                    pf.kind      = t.kind;
                    pf.zCm       = t.zCm;
                    pf.truePose  = true;
                    pf.synthetic = true;
                    if (! p.curvesOnly)
                    {
                        auto pHL = warpForZ (HfrontBaseL, HsmL, (double) t.zCm);
                        auto pHR = warpForZ (HfrontBaseR, HsmR, (double) t.zCm);
                        if (sideTone)
                            for (int k = 1; k < Hn; ++k) { pHL[(size_t) k] *= frontSideToneGain[(size_t) k]; pHR[(size_t) k] *= frontSideToneGain[(size_t) k]; }
                        applyXtcrCascade (pHL, pHR);
                        crossToNatural (pHL, cohUseL, HfrontRealL.empty() ? nullptr : &HfrontRealL);
                        crossToNatural (pHR, cohUseR, HfrontRealR.empty() ? nullptr : &HfrontRealR);
                        pf.hd  = firFrom (pHL, apCone, -1, &pf.hdBass);
                        pf.hdR = firFrom (pHR, apCone, -1, &pf.hdBassR);
                    }
                    res.poseBank.push_back (std::move (pf));
                }
            }
        }

        // Synthesize kPoseCenterTracked (kind = 6u): exact 0.000 dB centre pure delay + static LF03 below 2.5 kHz,
        // extending side-channel pinna cancellation to 6.0-9.0 kHz ONLY when 120 Hz optical head tracking is locked.
        if (fine && p.enableTrackedHiBand && fs >= 24000.0)
        {
            const double hiStart = std::min (6000.0, 0.38 * fs);
            const double hiEnd   = std::min (9000.0, 0.46 * fs);
            if (hiEnd > p.fadeStartHz + 500.0)
            {
                auto hiFit = fitLong (p.measured->front, {}, p.measured->gridFs,
                                      p.maxBoostDb, p.minGainDb, p.bassEnvelopeDb,
                                      p.delay48k, hiStart, hiEnd, false, false, false);
                std::vector<cd> tHL, tHR;
                resamplePoseSpec (hiFit.binHz, hiFit.hL, hiFit.hR, tHL, tHR);
                for (int k = 0; k < Hn; ++k)
                {
                    const double fk = double (k) * fs / double (N);
                    const double u = std::clamp ((fk - 2500.0) / 900.0, 0.0, 1.0);
                    const double wHi = u * u * (3.0 - 2.0 * u);
                    tHL[(size_t) k] = (1.0 - wHi) * Hraw[(size_t) k]  + wHi * tHL[(size_t) k];
                    tHR[(size_t) k] = (1.0 - wHi) * HrawR[(size_t) k] + wHi * tHR[(size_t) k];
                }
                Result::OffCenterPoseFir trCenter;
                trCenter.kind = 6u;   // kPoseCenterTracked
                trCenter.hd   = firFromBand (tHL, hiStart, hiEnd, false, -1, &trCenter.hdBass);
                trCenter.hdR  = firFromBand (tHR, hiStart, hiEnd, false, -1, &trCenter.hdBassR);
                res.poseBank.push_back (std::move (trCenter));
            }
        }
    }

    // v1.14.0 Upgrade #1: Synthesize Zero-Latency Parallel Dynamic High-Band (1.4-5.2 kHz) Phase Lock Table
    // Realizes H_delta(dTau) = H_base * (H_rel(dTau) - 1) via 8-pass smooth-POCS across +-600 us in 12 us steps
    // (matching kLowAlignMaxUs = 625 us). Runs POCS at 24 kHz radix-2 subband (-90.2 dB upsample accuracy, 2-16x faster).
    // Skipped in curvesOnly (GUI preview) and whenever highBandAllPass is OFF.
    if (naturalTop && apCone && ! p.curvesOnly && p.measured != nullptr
        && p.measured->longFront.size() >= 2 && ! HfrontRealL.empty() && ! frontAllPassCohL.empty())
    {
        const int Nhp = 4096 * scale;
        const int Hhp = Nhp / 2 + 1;
        const double hpBin = fs / (double) Nhp;
        const int borrowedStd = 128 * scale;   // matches SpeakerWavefrontTracker::lowAlignLookahead(fs) exactly (shiftSamples = 0)
        const int Dfir = std::max (128 * scale, res.latency - borrowedStd);
        const int Lfir = (Dfir <= 256 * scale)
                       ? (1024 * scale)
                       : (((Dfir + 768 * scale + 255) / 256) * 256);

        // Decimate POCS inner loop to 24 kHz (Nyquist 12 kHz >> 6.4 kHz band edge -> -88.7 dB out-of-band, -90.2 dB exact)
        int dec = (fs >= 44100.0) ? (2 * scale) : 1;
        if (dec > 1 && (Nhp % dec != 0 || Lfir % dec != 0 || Dfir % dec != 0 || Nhp / dec < 1024))
            dec = 1;
        const int Nsub = Nhp / dec;
        const int Hsub = Nsub / 2 + 1;
        const int Lsub = Lfir / dec;
        const int Dsub = Dfir / dec;

        // Compute pooled 6 ms direct crosstalk ratios C_L = RL/LL and C_R = LR/RR at Nhp bin spacing (only up to Hsub!)
        const auto sp6 = windowedFrontSpectra (p.measured->longFront, p.measured->gridFs, Nhp, 6.0);
        const double sp6Bin = p.measured->gridFs / (double) Nhp;
        std::vector<cd> CL ((size_t) Hsub, 0.0), CR ((size_t) Hsub, 0.0);
        for (int k = 0; k < Hsub; ++k)
        {
            const double f = (double) k * hpBin;
            const size_t b = (size_t) std::clamp ((int) std::lround (f / sp6Bin), 0, Hhp - 1);
            cd nL (0.0), nR (0.0);
            double dL = 1e-18, dR = 1e-18;
            for (const auto& Psp : sp6)
            {
                nL += Psp[2][b] * std::conj (Psp[0][b]); dL += std::norm (Psp[0][b]);
                nR += Psp[1][b] * std::conj (Psp[3][b]); dR += std::norm (Psp[3][b]);
            }
            CL[(size_t) k] = nL / dL;
            CR[(size_t) k] = nR / dR;
        }
        // Sample realized base spectra HfrontRealL/R and coherence frontAllPassCohL/R onto Hsub bins (0..12 kHz)
        auto sampleSpecN = [&] (const std::vector<cd>& src)
        {
            std::vector<cd> dst ((size_t) Hsub, cd (1.0));
            const double srcBin = fs / (double) N;
            for (int k = 0; k < Hsub; ++k)
            {
                const double pos = ((double) k * hpBin) / srcBin;
                const size_t i0 = std::min (src.size() - 1, (size_t) std::max (0.0, pos));
                const size_t i1 = std::min (src.size() - 1, i0 + 1);
                const double fr = std::clamp (pos - (double) i0, 0.0, 1.0);
                dst[(size_t) k] = (1.0 - fr) * src[i0] + fr * src[i1];
            }
            return dst;
        };
        auto sampleRealN = [&] (const std::vector<double>& src)
        {
            std::vector<double> dst ((size_t) Hsub, 0.0);
            const double srcBin = fs / (double) N;
            for (int k = 0; k < Hsub; ++k)
            {
                const double pos = ((double) k * hpBin) / srcBin;
                const size_t i0 = std::min (src.size() - 1, (size_t) std::max (0.0, pos));
                const size_t i1 = std::min (src.size() - 1, i0 + 1);
                const double fr = std::clamp (pos - (double) i0, 0.0, 1.0);
                dst[(size_t) k] = (1.0 - fr) * src[i0] + fr * src[i1];
            }
            return dst;
        };
        const auto HbL = sampleSpecN (HfrontRealL);
        const auto HbR = sampleSpecN (HfrontRealR.empty() ? HfrontRealL : HfrontRealR);
        const auto cL  = sampleRealN (frontAllPassCohL);
        const auto cR  = sampleRealN (frontAllPassCohR);

        // Precompute subband window, full-rate taper window, frequency masks, and alignment phase (Dsub)
        const int edgeSub = std::min (std::max (8, (64 * scale) / dec), std::min (Dsub, Lsub - Dsub) / 2);
        std::vector<double> winSub ((size_t) Lsub, 1.0);
        for (int i = 0; i < edgeSub; ++i)
        {
            const double s = std::sin (0.5 * kPi * (double) i / (double) std::max (1, edgeSub));
            winSub[(size_t) i] = winSub[(size_t) (Lsub - 1 - i)] = s * s;
        }
        const int edgeFull = std::min (64 * scale, std::min (Dfir, Lfir - Dfir) / 2);
        std::vector<double> winFull ((size_t) Lfir, 1.0);
        for (int i = 0; i < edgeFull; ++i)
        {
            const double s = std::sin (0.5 * kPi * (double) i / (double) std::max (1, edgeFull));
            winFull[(size_t) i] = winFull[(size_t) (Lfir - 1 - i)] = s * s;
        }
        std::vector<double> wLo ((size_t) Hsub, 0.0), wHi ((size_t) Hsub, 0.0), bm ((size_t) Hsub, 0.0);
        std::vector<cd> phD ((size_t) Hsub);
        for (int k = 0; k < Hsub; ++k)
        {
            const double f = (double) k * hpBin;
            wLo[(size_t) k] = octaveRamp (f, 1400.0, 1750.0);   // avoids 1.0-1.4 kHz XTPM overlap while keeping 1.6-5.2 kHz lock
            wHi[(size_t) k] = 1.0 - octaveRamp (f, kAllPassHighHz[0], kAllPassHighHz[1]);
            bm [(size_t) k] = octaveRamp (f, 1050.0, 1400.0) * (1.0 - octaveRamp (f, kAllPassHighHz[1], 6400.0));
            phD[(size_t) k] = std::polar (1.0, -2.0 * kPi * (double) k * (double) Dsub / (double) Nsub);
        }

        // Precompute singularity-free capped direct ratios (cCap = 0.36 < sqrt(2) - 1 guarantees |1 + 2 c' + cL cR| >= 0.15 > 0)
        static constexpr double kCapC = 0.36;
        std::vector<cd> cLcap ((size_t) Hsub), cRcap ((size_t) Hsub), prodC ((size_t) Hsub), invDenC ((size_t) Hsub), uL0 ((size_t) Hsub), uR0 ((size_t) Hsub);
        for (int k = 0; k < Hsub; ++k)
        {
            auto cap = [] (cd c) { const double m = std::abs (c); return m > kCapC ? c * (kCapC / m) : c; };
            cLcap[(size_t) k]   = cap (CL[(size_t) k]);
            cRcap[(size_t) k]   = cap (CR[(size_t) k]);
            prodC[(size_t) k]   = cLcap[(size_t) k] * cRcap[(size_t) k];
            invDenC[(size_t) k] = cd (1.0) / (cd (1.0) - prodC[(size_t) k] + cd (1e-9));
            const cd hL0 = (cd (1.0) + 2.0 * cLcap[(size_t) k] + prodC[(size_t) k]) * invDenC[(size_t) k];
            const cd hR0 = (cd (1.0) + 2.0 * cRcap[(size_t) k] + prodC[(size_t) k]) * invDenC[(size_t) k];
            uL0[(size_t) k] = std::abs (hL0) > 1e-9 ? hL0 / std::abs (hL0) : cd (1.0);
            uR0[(size_t) k] = std::abs (hR0) > 1e-9 ? hR0 / std::abs (hR0) : cd (1.0);
        }

        constexpr int kStepUs   = 12;
        constexpr int kHalfSpan = 50;   // +-600 us (matches kLowAlignMaxUs = 625 us; +2.4..2.6 dB at x=12..16 cm)
        const int numSlots = 2 * kHalfSpan + 1;
        res.highPhaseTable.stepUs   = kStepUs;
        res.highPhaseTable.halfSpan = kHalfSpan;
        res.highPhaseTable.tapLen   = Lfir;
        res.highPhaseTable.peakTap  = Dfir;
        res.highPhaseTable.deltaL.resize ((size_t) numSlots);
        res.highPhaseTable.deltaR.resize ((size_t) numSlots);

        std::vector<cd> dSL ((size_t) Hsub), dSR ((size_t) Hsub), Xsub ((size_t) Nsub), Xup ((size_t) Nhp);
        std::vector<double> tBuf ((size_t) Lsub), tgtMagL ((size_t) Hsub), tgtMagR ((size_t) Hsub);
        auto runPocs = [&] (const std::vector<cd>& Hb, const std::vector<cd>& Hd, const std::vector<double>& tgtM)
        {
            Xsub.assign ((size_t) Nsub, 0.0);
            for (int k = 0; k < Hsub; ++k) Xsub[(size_t) k] = Hd[(size_t) k] * phD[(size_t) k];
            Xsub[(size_t) (Nsub / 2)] = Xsub[(size_t) (Nsub / 2)].real();
            for (int k = 1; k < Nsub / 2; ++k) Xsub[(size_t) (Nsub - k)] = std::conj (Xsub[(size_t) k]);
            fft (Xsub, true);
            for (int i = 0; i < Lsub; ++i) tBuf[(size_t) i] = Xsub[(size_t) i].real() * winSub[(size_t) i];
            for (int pass = 0; pass < 8; ++pass)
            {
                Xsub.assign ((size_t) Nsub, 0.0);
                for (int i = 0; i < Lsub; ++i) Xsub[(size_t) i] = tBuf[(size_t) i];
                fft (Xsub, false);
                for (int k = 0; k < Hsub; ++k)
                {
                    const double m = bm[(size_t) k];
                    if (m <= 0.0) { Xsub[(size_t) k] = 0.0; continue; }
                    const cd hDel = (Xsub[(size_t) k] * std::conj (phD[(size_t) k])) * m;
                    const cd hTot = Hb[(size_t) k] + hDel;
                    const double mTot = std::abs (hTot);
                    Xsub[(size_t) k] = mTot > 1e-9
                                     ? ((hTot * (tgtM[(size_t) k] / mTot) - Hb[(size_t) k]) * m) * phD[(size_t) k]
                                     : cd (0.0);
                }
                Xsub[(size_t) (Nsub / 2)] = Xsub[(size_t) (Nsub / 2)].real();
                for (int k = 1; k < Nsub / 2; ++k) Xsub[(size_t) (Nsub - k)] = std::conj (Xsub[(size_t) k]);
                fft (Xsub, true);
                for (int i = 0; i < Lsub; ++i) tBuf[(size_t) i] = Xsub[(size_t) i].real() * winSub[(size_t) i];
            }
            std::vector<float> out ((size_t) Lfir);
            if (dec == 1)
            {
                for (int i = 0; i < Lfir; ++i) out[(size_t) i] = (float) tBuf[(size_t) i];
                return out;
            }
            // Exact zero-padded frequency-domain upsampling from 24 kHz (Nsub) -> fs (Nhp), -90.2 dB accuracy
            Xsub.assign ((size_t) Nsub, 0.0);
            for (int i = 0; i < Lsub; ++i) Xsub[(size_t) i] = tBuf[(size_t) i];
            fft (Xsub, false);
            Xup.assign ((size_t) Nhp, 0.0);
            Xup[0] = Xsub[0];
            for (int k = 1; k < Nsub / 2; ++k)
            {
                Xup[(size_t) k]         = Xsub[(size_t) k];
                Xup[(size_t) (Nhp - k)] = std::conj (Xsub[(size_t) k]);
            }
            fft (Xup, true);
            for (int i = 0; i < Lfir; ++i) out[(size_t) i] = (float) (Xup[(size_t) i].real() * winFull[(size_t) i]);
            return out;
        };

        std::vector<double> mL0 ((size_t) Hsub, 1.0), mR0 ((size_t) Hsub, 1.0);
        for (int k = 0; k < Hsub; ++k)
        {
            const cd hL0 = (cd (1.0) + 2.0 * cLcap[(size_t) k] + prodC[(size_t) k]) * invDenC[(size_t) k];
            const cd hR0 = (cd (1.0) + 2.0 * cRcap[(size_t) k] + prodC[(size_t) k]) * invDenC[(size_t) k];
            mL0[(size_t) k] = std::max (std::abs (hL0), 1e-9);
            mR0[(size_t) k] = std::max (std::abs (hR0), 1e-9);
        }

        for (int s = -kHalfSpan; s <= kHalfSpan; ++s)
        {
            const size_t idx = (size_t) (s + kHalfSpan);
            if (s == 0) continue;   // center slot strictly empty -> exact 0.000000 dB bypass at Front!
            const double dTau = (double) (s * kStepUs) * 1.0e-6;
            std::fill (dSL.begin(), dSL.end(), cd (0.0));
            std::fill (dSR.begin(), dSR.end(), cd (0.0));
            for (int k = 0; k < Hsub; ++k)
            {
                tgtMagL[(size_t) k] = std::abs (HbL[(size_t) k]);
                tgtMagR[(size_t) k] = std::abs (HbR[(size_t) k]);
            }
            for (int k = 1; k < Hsub; ++k)
            {
                const double wBase = wLo[(size_t) k] * wHi[(size_t) k];
                if (wBase <= 0.0) continue;
                const double f = (double) k * hpBin;
                // SpeakerWavefrontTracker lowOnly already compensates lowAlignShare(f) * dTau below ~1.6 kHz;
                // rotate only by the remaining (1 - lowAlignShare(f)) * dTau so low + high phase sums to exact 1.000 * dTau.
                const double dTauRem = dTau * (1.0 - lowAlignShare (f));
                const cd rot = std::polar (1.0, +2.0 * kPi * f * dTauRem);
                const cd hLd = (cd (1.0) + 2.0 * cLcap[(size_t) k] * rot + prodC[(size_t) k]) * invDenC[(size_t) k];
                const cd hRd = (cd (1.0) + 2.0 * cRcap[(size_t) k] * std::conj (rot) + prodC[(size_t) k]) * invDenC[(size_t) k];
                const double apL = wBase * cL[(size_t) k];
                const double apR = wBase * cR[(size_t) k];
                auto dPhOf = [] (cd zN, cd u0)
                {
                    const cd uN = std::abs (zN) > 1e-9 ? zN / std::abs (zN) : cd (1.0);
                    const cd dU = uN * std::conj (u0);
                    return std::atan2 (dU.imag(), dU.real());
                };
                const double dPhL = apL * dPhOf (hLd, uL0[(size_t) k]);
                const double dPhR = apR * dPhOf (hRd, uR0[(size_t) k]);
                double gL = 1.0, gR = 1.0;
                // v1.16.0 Upgrade #4A: When highBandDirectMag is active, extend lateral high-band tracking to include
                // common-mode-damped (0.35x CM + 1.0x diff) bounded direct magnitude inside [-2.8..+2.8 dB] (fading 3.2-4.8 kHz).
                if (dirMagOn)
                {
                    const double wMag = 1.0 - octaveRamp (f, kDirectMagFadeHz[0], kDirectMagFadeHz[1]);
                    if (wMag > 0.0)
                    {
                        const double rawL   = 20.0 * std::log10 (std::max (std::abs (hLd) / mL0[(size_t) k], 1e-6));
                        const double rawR   = 20.0 * std::log10 (std::max (std::abs (hRd) / mR0[(size_t) k], 1e-6));
                        const double cm     = 0.5 * (rawL + rawR);
                        const double df     = 0.5 * (rawL - rawR);
                        const double hbLDb  = 20.0 * std::log10 (std::max (std::abs (HbL[(size_t) k]), 1e-9));
                        const double hbRDb  = 20.0 * std::log10 (std::max (std::abs (HbR[(size_t) k]), 1e-9));
                        // 41-2: Keep lo <= 0 <= hi against Center's actual envelope so dTau -> 0 approaches 0.0000 dB smoothly without a +-12 us V-jump
                        const double wmHp   = octaveRamp (f, p.sideNaturalHz / 1.25, p.sideNaturalHz * 1.25);
                        const double capHp  = useXtcr ? kDirectMagXtcrCapDb : kDirectMagCapDb;
                        const double envCap = (1.0 - wmHp) * p.maxBoostDb + wmHp * (capHp * wMag);
                        const double dLDb   = std::clamp (std::clamp (0.35 * cm + df, -1.8, 1.8) * 0.65 * apL * wMag,
                                                          std::min (0.0, -envCap - hbLDb), std::max (0.0, envCap - hbLDb));
                        const double dRDb   = std::clamp (std::clamp (0.35 * cm - df, -1.8, 1.8) * 0.65 * apR * wMag,
                                                          std::min (0.0, -envCap - hbRDb), std::max (0.0, envCap - hbRDb));
                        gL = std::pow (10.0, dLDb / 20.0);
                        gR = std::pow (10.0, dRDb / 20.0);
                        tgtMagL[(size_t) k] = std::abs (HbL[(size_t) k]) * gL;
                        tgtMagR[(size_t) k] = std::abs (HbR[(size_t) k]) * gR;
                    }
                }
                if (apL > 0.0) dSL[(size_t) k] = HbL[(size_t) k] * (std::polar (gL, dPhL) - cd (1.0));
                if (apR > 0.0) dSR[(size_t) k] = HbR[(size_t) k] * (std::polar (gR, dPhR) - cd (1.0));
            }
            res.highPhaseTable.deltaL[idx] = runPocs (HbL, dSL, tgtMagL);
            res.highPhaseTable.deltaR[idx] = runPocs (HbR, dSR, tgtMagR);
        }
    }

    // Pooled fit: the curves at the front positions it was made for, from the raw responses of every sitting
    // (1/6 octave energy), not from the smoothed ratios at all five positions: those miss the very detail
    // the filter follows, and showed peaks above 0 dB where the crosstalk is in fact lowered.
    struct EarCurves { std::vector<double> sep, match, ref; };   // dB per measured bin
    std::vector<EarCurves> earCurves;
    const int dense = 4 * N;   // the implemented FIRs, read between these bins
    std::vector<cd> fineHL, fineHR;
    if (pooledMode)
    {
        auto response = [&] (const std::vector<float>& h)
        {
            std::vector<cd> X ((size_t) dense, 0.0);
            for (int n = 0; n < L; ++n) X[(size_t) ((n - D + dense) % dense)] = h[(size_t) n];
            fft (X, false);
            return X;
        };
        fineHL = response (res.hd);
        fineHR = response (res.hdR);
        const auto& HL = fineHL, & HR = fineHR;
        const size_t bins = fit.spectra[0][0].size();
        for (const auto& h : fit.spectra)
            for (size_t ear = 0; ear < 2; ++ear)
            {
                std::vector<double> leak (bins), want (bins), side (bins), centre (bins), leakOff (bins), wantOff (bins);
                for (size_t k = 0; k < bins; ++k)
                {
                    const double b = std::min (double (k) * measuredBinHz / fs * dense, dense / 2.0 - 1.0);
                    const size_t b0 = (size_t) b;
                    const double fb = b - double (b0);
                    cd u, v, g;
                    earRow (h, ear, k, u, v, g);
                    cd hEvalL = (1.0 - fb) * HL[b0] + fb * HL[b0 + 1];
                    cd hEvalR = (1.0 - fb) * HR[b0] + fb * HR[b0 + 1];
                    if (useXtcr)
                    {
                        cd dm, ds;
                        evalXtcrDmDs (double (k) * measuredBinHz, dm, ds);
                        if (std::abs (ds) > 0.25)
                        {
                            hEvalL = (hEvalL - dm) / ds;
                            hEvalR = (hEvalR + dm) / ds;
                        }
                    }
                    const cd s = u * hEvalL + v * hEvalR;
                    leak[k] = std::norm (g - s); want[k] = std::norm (g + s);
                    side[k] = std::norm (s);     centre[k] = std::norm (g);
                    leakOff[k] = std::norm (g - (u + v)); wantOff[k] = std::norm (g + (u + v));
                }
                for (auto* e : { &leak, &want, &side, &centre, &leakOff, &wantOff }) octaveMean (*e, 1.0 / 6.0);
                EarCurves c;
                for (size_t k = 0; k < bins; ++k)
                {
                    auto ratio = [] (double a, double b) { return 0.5 * db ((a + 1e-30) / (b + 1e-30)); };   // of energies
                    c.sep.push_back (ratio (leak[k], want[k]));
                    c.match.push_back (ratio (side[k], centre[k]));
                    c.ref.push_back (ratio (leakOff[k], wantOff[k]));
                }
                earCurves.push_back (std::move (c));
            }
    }

    // Display curves: reference = first plant (large East-Asian sphere, or the chosen head);
    // worst = worst crosstalk over every head in the set.
    const int P = 240;
    for (int i = 0; i < P; ++i)
    {
        const double f = 20.0 * std::pow (1000.0, double (i) / (P - 1));
        if (f >= fs * 0.5) break;
        const double w = 2.0 * kPi * f;
        // the IMPLEMENTED filter (smoothed, enveloped, windowed FIR), not the raw per-bin fit,
        // so the panel shows what is actually applied
        cd hd = 0.0, hdR = 0.0;
        if (pooledMode)
        {
            const double bd = std::min (f / fs * dense, dense / 2.0 - 1.0);
            const size_t bd0 = (size_t) bd;
            const double fbd = bd - double (bd0);
            hd  = (1.0 - fbd) * fineHL[bd0] + fbd * fineHL[bd0 + 1];
            hdR = (1.0 - fbd) * fineHR[bd0] + fbd * fineHR[bd0 + 1];
        }
        else
        {
            for (int n = 0; n < L; ++n) hd += double (res.hd[(size_t) n]) * std::polar (1.0, -w * double (n - D) / fs);
            if (perEar) for (int n = 0; n < L; ++n) hdR += double (res.hdR[(size_t) n]) * std::polar (1.0, -w * double (n - D) / fs);
            else hdR = hd;
        }
        const cd hm = 0.5 * (hd + hdR);
        // Reference curves = per-frequency MEDIAN over all heads in the design (it used to be the
        // first head only, which could look far better than a typical listener, e.g. -45 dB dips).
        // Per ear: the crosstalk at each ear of every measured position (both filters, the real 2x2).
        double worst = -200.0;
        std::vector<double> seps, matches, gs;
        if (perEar && ! pooledMode) ratiosAt (f);
        for (const auto& c : earCurves)
        {
            const double b = std::min (f / measuredBinHz, (double) c.sep.size() - 1.001);
            const size_t b0 = (size_t) b;
            auto at = [&] (const std::vector<double>& v) { return v[b0] + (b - double (b0)) * (v[b0 + 1] - v[b0]); };
            seps.push_back (at (c.sep)); matches.push_back (at (c.match)); gs.push_back (at (c.ref));
            worst = std::max (worst, seps.back());
        }
        for (size_t k = 0; k < plants.size() && ! pooledMode; ++k)
        {
            const cd g = plantG (plants[k], p, w);
            const cd rs = 1.0 + g, rd = (1.0 - g) * hm;
            if (perEar)
            {
                const cd X = ratioX[k], Y = ratioY[k], u = hd - X * hdR, v = Y * hd - hdR;
                for (const double sep : { db (std::abs ((1.0 + X) - u) / std::max (std::abs ((1.0 + X) + u), 1e-12)),
                                          db (std::abs ((1.0 + Y) + v) / std::max (std::abs ((1.0 + Y) - v), 1e-12)) })
                {
                    worst = std::max (worst, sep);
                    seps.push_back (sep);
                }
            }
            else
            {
                const double sep = db (std::abs (rs - rd) / std::max (std::abs (rs + rd), 1e-12));
                worst = std::max (worst, sep);
                seps.push_back (sep);
            }
            matches.push_back (db (std::abs (rd) / std::max (std::abs (rs), 1e-12)));
            gs.push_back (db (std::abs (g)));
        }
        auto median = [] (std::vector<double>& v)
        {
            if (v.empty()) return 0.0;
            const auto mid = v.begin() + (ptrdiff_t) (v.size() / 2);
            std::nth_element (v.begin(), mid, v.end());
            if ((v.size() & 1u) != 0u)
                return *mid;
            return 0.5 * (*std::max_element (v.begin(), mid) + *mid);
        };
        const double refSep = median (seps), refMatch = median (matches), refG = median (gs);
        res.freqs.push_back ((float) f);
        res.spkD.push_back ((float) db (std::abs (hd)));
        if (perEar) res.spkDR.push_back ((float) db (std::abs (hdR)));
        res.sideMatch.push_back ((float) refMatch);
        res.separation.push_back ((float) refSep);
        res.sepWorst.push_back ((float) worst);
        res.stereoRef.push_back ((float) refG);
    }
    return res;
}
} // namespace xtc
