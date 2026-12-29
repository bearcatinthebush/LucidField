#pragma once

// Ear-aimed webcam zero ("귀로 영점 맞추기").
//
// A webcam knows how far the head has moved, but not where the filter's own spot is: [영점] simply calls wherever
// the head happens to be "0 cm". Here the ears find that spot, once, and nobody has to look for a position:
//   - Twin probe: harmonic lines in one programme channel and the same lines 4 Hz higher in the other, sent through
//     the XTC filter. What the filter fails to cancel meets its twin at the ear and beats, so leftover crosstalk is
//     heard as a 4 Hz wobble. Late room sound is left out of the filter used here (+-1.5 ms), not out of the room.
//   - Two probes, the right feed 60 us early and 60 us late around a trial delay. When both wobble equally, the
//     trial delay is the one the head needs. The listener only answers which of the two wobbles more.
//   - The answers go into a posterior over the head's offset. The head may drift meanwhile: the webcam reports it
//     and every answer is booked at the delay the head really had.
//   - The result shifts the webcam zero, so from then on head tracking corrects towards the measured spot.
// Sign: a head displaced to the RIGHT by d needs the RIGHT feed later by d (as SpeakerWavefrontTracker does).
// Pure arithmetic, no JUCE and no audio device: see tests/ear_aim_test.cpp.

#include "XtcDesign.h"
#include "HeadTrackBridge.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace xtc::aim
{
constexpr double kProbeUs       = 60.0;    // each probe misses the trial delay by this much
constexpr double kMaxOffsetUs   = 130.0;   // beyond about 5 cm the balance has a false twin: ask for the usual seat
constexpr double kGoodSdUs      = 9.0;
constexpr double kUsableSdUs    = 14.0;
constexpr double kClearUs       = 38.0;    // a trial this far off is easy: it tells hearing from guessing
constexpr int    kMinAnswers    = 7;
constexpr int    kMaxAnswers    = 20;
constexpr double kHalfAngleDeg  = 25.9;    // the geometry SpeakerWavefrontTracker::setHeadOffset uses
constexpr double kSpeakerDistCm = 200.0;

// arrival difference (us) the wavefront tracker removes for a head at (x, z): + = right speaker nearer
inline double delayUsAt (double xCm, double zCm = 0.0, double halfAngleDeg = kHalfAngleDeg, double speakerDistCm = kSpeakerDistCm)
{
    const double a = std::clamp (halfAngleDeg, 8.0, 55.0) * kPi / 180.0;
    const double d = std::clamp (speakerDistCm, 45.0, 500.0);
    const double sx = d * std::sin (a), sz = d * std::cos (a);
    return (std::hypot (sx + xCm, std::max (35.0, sz - zCm)) - std::hypot (sx - xCm, std::max (35.0, sz - zCm))) / 34300.0 * 1.0e6;
}

inline double lateralCmFor (double delayUs, double halfAngleDeg = kHalfAngleDeg, double speakerDistCm = kSpeakerDistCm)
{
    double lo = -60.0, hi = 60.0;
    for (int i = 0; i < 50; ++i) { const double m = 0.5 * (lo + hi); (delayUsAt (m, 0.0, halfAngleDeg, speakerDistCm) < delayUs ? lo : hi) = m; }
    return 0.5 * (lo + hi);
}

//------------------------------------------------------------------------------
struct Probe
{
    static constexpr int kLoHz = 1500, kHiHz = 4000, kStepHz = 25, kBeatHz = 4, kBlockHz = 500;
    static constexpr double kLevelDb = -26.0;   // rms of the louder feed
    std::vector<int> hz;                        // lines of the first twin; the second is kBeatHz higher
    std::array<std::vector<cd>, 2> a, b;        // [speaker][line]: feeds of the left-only and right-only programme
    bool valid() const { return ! hz.empty(); }
};

// hL, hR: side filters as FIRs (left = s + hL * d, right = s - hR * d) delayed by `latency` samples.
// front: measured responses, only used to let the bands beat together (steadier to hear; the balance stays put).
inline Probe makeProbe (const std::vector<float>& hL, const std::vector<float>& hR, int latency, double fs,
                        const std::vector<FrontResponses>& front, double frontFs)
{
    Probe p;
    if (hL.empty() || hL.size() != hR.size() || latency <= 0 || latency >= (int) hL.size() || fs < 16000.0)
        return p;
    auto direct = [&] (const std::vector<float>& h, double f)   // the filter's first +-1.5 ms (0.5 ms fade)
    {
        cd s = 0.0;
        const int keep = (int) std::ceil (0.002 * fs);
        for (int n = std::max (0, latency - keep); n <= std::min ((int) h.size() - 1, latency + keep); ++n)
        {
            const double t = std::abs (n - latency) / fs * 1000.0;
            s += (double) h[(size_t) n] * std::clamp ((2.0 - t) / 0.5, 0.0, 1.0) * std::polar (1.0, -2.0 * kPi * f * (n - latency) / fs);
        }
        return s;
    };
    uint32_t rng = 20261222u;
    for (int f = Probe::kLoHz; f <= Probe::kHiHz; f += Probe::kStepHz)
    {
        rng = rng * 1664525u + 1013904223u;
        const cd w = std::polar (std::pow (10.0, -3.0 / 20.0 * std::log2 (f / (double) Probe::kLoHz)), 2.0 * kPi * (rng >> 8) / 16777216.0);
        const double g = f + Probe::kBeatHz;
        p.hz.push_back (f);
        p.a[0].push_back (w * 0.5 * (1.0 + direct (hL, f)));
        p.a[1].push_back (w * 0.5 * (1.0 - direct (hR, f)));
        p.b[0].push_back (w * 0.5 * (1.0 - direct (hL, g)));
        p.b[1].push_back (w * 0.5 * (1.0 + direct (hR, g)));
    }
    const size_t n = p.hz.size();

    // beat phase per 500 Hz block, for a probe that misses by +60 us at the measured spot
    if (! front.empty() && frontFs > 0.0)
    {
        const int blocks = (Probe::kHiHz - Probe::kLoHz) / Probe::kBlockHz;
        auto blockOf = [&] (size_t i) { return (size_t) std::min (blocks - 1, (p.hz[i] - Probe::kLoHz) / Probe::kBlockHz); };
        std::vector<std::vector<cd>> beat;
        for (size_t q = 0; q < std::min<size_t> (2, front.size()); ++q)
            for (int ear = 0; ear < 2; ++ear)
            {
                std::vector<cd> c ((size_t) blocks, 0.0);
                auto room = [&] (int spk, double f)
                {
                    const auto& h = front[q].h[(size_t) (2 * spk + ear)];
                    cd s = 0.0, z = 1.0; const cd r = std::polar (1.0, -2.0 * kPi * f / frontFs);
                    for (float v : h) { s += (double) v * z; z *= r; }
                    return s;
                };
                for (size_t i = 0; i < n; ++i)
                {
                    const double f = p.hz[i], g = f + Probe::kBeatHz;
                    const cd x = p.a[0][i] * room (0, f) + p.a[1][i] * std::polar (1.0, -2.0 * kPi * f * kProbeUs * 1e-6) * room (1, f);
                    const cd y = p.b[0][i] * room (0, g) + p.b[1][i] * std::polar (1.0, -2.0 * kPi * g * kProbeUs * 1e-6) * room (1, g);
                    c[blockOf (i)] += std::conj (x) * y;
                }
                beat.push_back (std::move (c));
            }
        std::vector<double> psi ((size_t) blocks, 0.0);
        for (int it = 0; it < 200; ++it)
        {
            std::vector<cd> sum ((size_t) blocks, 0.0);
            for (const auto& c : beat)
            {
                cd s = 0.0;
                for (size_t k = 0; k < psi.size(); ++k) s += c[k] * std::polar (1.0, psi[k]);
                for (size_t k = 0; k < psi.size(); ++k) sum[k] += c[k] * std::polar (1.0, -std::arg (s));
            }
            for (size_t k = 0; k < psi.size(); ++k) psi[k] = -std::arg (sum[k]);
        }
        for (size_t i = 0; i < n; ++i)
            for (auto& s : p.b) s[i] *= std::polar (1.0, psi[blockOf (i)]);
    }

    double loud = 0.0;
    for (size_t s = 0; s < 2; ++s)
    {
        double e = 0.0;
        for (size_t i = 0; i < n; ++i) e += 0.5 * (std::norm (p.a[s][i]) + std::norm (p.b[s][i]));
        loud = std::max (loud, e);
    }
    const double g = std::pow (10.0, Probe::kLevelDb / 20.0) / std::sqrt (loud + 1e-30);
    for (auto* t : { &p.a, &p.b }) for (auto& s : *t) for (auto& v : s) v *= g;
    return p;
}

// One second (fs samples, every line is a whole number of Hz, so it loops without a seam); right feed later by delayUs.
inline void render (const Probe& p, double delayUs, int fs, std::vector<float>& left, std::vector<float>& right)
{
    std::vector<float> table ((size_t) fs);
    for (int i = 0; i < fs; ++i) table[(size_t) i] = (float) std::cos (2.0 * kPi * i / fs);
    for (size_t s = 0; s < 2; ++s)
    {
        auto& out = s == 0 ? left : right;
        out.assign ((size_t) fs, 0.0f);
        for (size_t i = 0; i < p.hz.size(); ++i)
            for (int twin = 0; twin < 2; ++twin)
            {
                const int f = p.hz[i] + (twin != 0 ? Probe::kBeatHz : 0);
                if (2 * f >= fs) continue;
                const cd c = twin != 0 ? p.b[s][i] : p.a[s][i];
                double turns = std::arg (c) / (2.0 * kPi) - (s == 1 ? f * delayUs * 1e-6 : 0.0);
                turns -= std::floor (turns);
                const float m = (float) std::abs (c);
                int k = (int) std::lround (turns * fs) % fs;
                for (int t = 0; t < fs; ++t)
                {
                    out[(size_t) t] += m * table[(size_t) k];
                    if ((k += f) >= fs) k -= fs;
                }
            }
    }
}

//------------------------------------------------------------------------------
// Which trial delay balances the two probes, from "early / same / late wobbles more" answers.
// The listener's sharpness is unknown and estimated along, so guessing never looks like a result.
class OffsetEstimator
{
public:
    enum Answer { earlyMore = -1, same = 0, lateMore = 1 };   // early = right feed 60 us earlier than the trial delay

    OffsetEstimator()
    {
        for (int c = 0; c < kC; ++c)
            for (int s = 0; s < kS; ++s)
                logp[(size_t) c][(size_t) s] = -0.5 * std::pow (offsetAt (c) / 55.0, 2.0);
    }

    // trialUs: right feed delay minus what the head's movement since the start asks for
    void add (double trialUs, Answer a)
    {
        for (int c = 0; c < kC; ++c)
            for (int s = 0; s < kS; ++s)
            {
                // The wobble difference grows up to about 100 us, then falls again to a false balance near 190 us.
                const double d = trialUs - offsetAt (c), m = std::abs (d);
                const double u = (m <= 100.0 ? m : std::max (-100.0, 100.0 - (m - 100.0) * 1.1)) * (d < 0.0 ? -1.0 : 1.0);
                const double early = phi ((-u - kSameUs) / kSpread[(size_t) s]), late = phi ((u - kSameUs) / kSpread[(size_t) s]);
                const double pr = a == earlyMore ? early : a == lateMore ? late : std::max (0.0, 1.0 - early - late);
                logp[(size_t) c][(size_t) s] += std::log (0.92 * pr + 0.08 / 3.0);
            }
        booked.emplace_back (trialUs, a);
        ++count;
    }

    int    answers() const { return count; }
    double mean() const { double m, s; moments (m, s); return m; }
    double sd() const   { double m, s; moments (m, s); return s; }
    // next trial delay: close to the best guess to sharpen it, and in between clearly off to either side
    double next() const
    {
        static constexpr std::array<double, 6> kStep { 0.0, kClearUs, -kClearUs, 10.0, -kClearUs, kClearUs };
        return mean() + kStep[(size_t) count % kStep.size()];
    }
    bool finished() const { return count >= kMaxAnswers || (count >= kMinAnswers && sd() < kGoodSdUs && consistent()); }
    bool usable() const   { return sd() <= kUsableSdUs && std::abs (mean()) <= kMaxOffsetUs && consistent(); }

    // The easy trials must have been answered to the right side, at most one in five wrong ("same" counts half).
    bool consistent() const
    {
        const double m = mean();
        double easy = 0.0, wrong = 0.0;
        for (const auto& [us, a] : booked)
        {
            const double d = us - m;
            if (std::abs (d) < 0.6 * kClearUs || std::abs (d) > 150.0) continue;
            easy += 1.0;
            wrong += a == same ? 0.5 : (d > 0.0) == (a == lateMore) ? 0.0 : 1.0;
        }
        return easy >= 4.0 && wrong <= 0.2 * easy;
    }

private:
    static constexpr int kC = 121, kS = 5;
    static constexpr double kSameUs = 8.0;
    static constexpr std::array<double, kS> kSpread { 9.0, 15.0, 25.0, 42.0, 70.0 };
    static double offsetAt (int c) { return -180.0 + 3.0 * c; }
    static double phi (double x) { return 0.5 * std::erfc (-x / std::sqrt (2.0)); }

    void moments (double& m, double& s) const
    {
        double top = -1e300, w = 0.0, x = 0.0, xx = 0.0;
        for (const auto& r : logp) for (double v : r) top = std::max (top, v);
        for (int c = 0; c < kC; ++c)
            for (double v : logp[(size_t) c]) { const double p = std::exp (v - top); w += p; x += p * offsetAt (c); xx += p * offsetAt (c) * offsetAt (c); }
        m = x / w;
        s = std::sqrt (std::max (0.0, xx / w - m * m));
    }

    std::array<std::array<double, kS>, kC> logp {};
    std::vector<std::pair<double, Answer>> booked;
    int count = 0;
};

//------------------------------------------------------------------------------
// Raw webcam readings (PoseBlock::raw... + optional 3-ruler depth concordance diagnostics) of the head
struct HeadReading
{
    double cx = 0.5, cy = 0.5, width = 0.18, yaw = 0.0;
    float  nodDeg = 0.0f, picBoxRatio = 0.0f, zeroPicBoxRatio = 0.0f, upperScaleRatio = 0.0f;
    bool   has3dTemplateLock = false, lowerOccluded = false;
};

inline xtc::ht::PersistedConfig zeroAt (const HeadReading& r,
                                        float lensTanHalfHfov2 = xtc::ht::kDefaultTanHalfHfov2,
                                        float lensRadialK1 = 0.0f)
{
    xtc::ht::PersistedConfig c;
    c.hasZero          = true;
    c.zeroCx           = (float) r.cx;
    c.zeroCy           = (float) r.cy;
    c.zeroFaceW        = (float) r.width;
    c.zeroYawDeg       = (float) r.yaw;
    c.lensTanHalfHfov2 = xtc::ht::clampTanHalfHfov2 (lensTanHalfHfov2);
    c.lensRadialK1     = xtc::ht::clampRadialK1 (lensRadialK1);
    return c;
}

// what the engine's delay would change by if the head moved from `from` to `now`
inline double movedUs (const HeadReading& from, const HeadReading& now, bool mirrorX, float cameraDistCm, float scale,
                       double halfAngleDeg = kHalfAngleDeg, double speakerDistCm = kSpeakerDistCm,
                       float lensTanHalfHfov2 = xtc::ht::kDefaultTanHalfHfov2, float lensRadialK1 = 0.0f,
                       float frameAspect = 9.0f / 16.0f)
{
    const float lensT  = xtc::ht::clampTanHalfHfov2 (lensTanHalfHfov2);
    const float lensK1 = xtc::ht::clampRadialK1 (lensRadialK1);
    float x = 0.0f, z = 0.0f, yaw = 0.0f;
    xtc::ht::computeMetricPose ((float) now.cx, (float) now.width, (float) now.yaw,
                                zeroAt (from, lensT, lensK1), mirrorX, cameraDistCm, scale,
                                x, z, yaw, (float) now.cy, frameAspect);
    const float roomYaw = yaw + (float) xtc::lookingAtCameraDeg (x, z, cameraDistCm);
    const float tz      = now.has3dTemplateLock
                        ? xtc::ht::trustedDepthConcordantCm (z, cameraDistCm, roomYaw,
                                                             now.nodDeg, now.picBoxRatio, now.zeroPicBoxRatio,
                                                             true, now.upperScaleRatio, now.lowerOccluded)
                        : xtc::ht::trustedDepthCm (z, cameraDistCm, roomYaw);
    float uNowCx = (float) now.cx, uNowCy = (float) now.cy, uNowW = (float) now.width;
    if (std::abs (lensK1) >= 1.0e-5f)
        xtc::ht::undistortNormPose (uNowCx, uNowCy, uNowW, lensT, lensK1, frameAspect, uNowCx, uNowCy, uNowW);
    const float tx      = xtc::ht::trustedLateralCm (x, z, tz, uNowCx, mirrorX, scale, lensT);
    return delayUsAt (tx, tz, halfAngleDeg, speakerDistCm);
}

// The webcam zero for which a head at `ref` is reported offsetUs to the right (so the engine applies that delay there).
// Depth and rotation: `ref` becomes 0, the ears say nothing about them.
inline xtc::ht::PersistedConfig zeroFor (const HeadReading& ref, double offsetUs, bool mirrorX, float cameraDistCm, float scale,
                                         double halfAngleDeg = kHalfAngleDeg, double speakerDistCm = kSpeakerDistCm,
                                         float lensTanHalfHfov2 = xtc::ht::kDefaultTanHalfHfov2, float lensRadialK1 = 0.0f,
                                         float frameAspect = 9.0f / 16.0f)
{
    const float lensT  = xtc::ht::clampTanHalfHfov2 (lensTanHalfHfov2);
    const float lensK1 = xtc::ht::clampRadialK1 (lensRadialK1);
    auto c = zeroAt (ref, lensT, lensK1);
    float uRefCx = (float) ref.cx, uRefCy = (float) ref.cy, uRefW = (float) ref.width;
    if (std::abs (lensK1) >= 1.0e-5f)
        xtc::ht::undistortNormPose (uRefCx, uRefCy, uRefW, lensT, lensK1, frameAspect, uRefCx, uRefCy, uRefW);
    const double want = lateralCmFor (offsetUs, halfAngleDeg, speakerDistCm);
    const double cmPerWidth = (mirrorX ? 1.0 : -1.0) * (double) lensT
                            * (double) xtc::ht::asDistanceCm (cameraDistCm) * (double) std::clamp (scale, 0.35f, 2.8f);
    const float uZeroCx = (float) ((double) uRefCx - want / cmPerWidth);
    if (std::abs (lensK1) >= 1.0e-5f)
        xtc::ht::distortNormPose (uZeroCx, uRefCy, uRefW, lensT, lensK1, frameAspect, c.zeroCx, c.zeroCy, c.zeroFaceW);
    else
        c.zeroCx = std::clamp (uZeroCx, 0.05f, 0.95f);
    return c;
}

//------------------------------------------------------------------------------
// The sound of the whole procedure and the bookkeeping of the answers. fill() runs on the playing thread; answer(),
// playing(), canAnswer() and answers() may be called from another one.
class Run
{
public:
    static constexpr double kTurnSec = 1.25, kFadeSec = 0.04, kPauseSec = 0.3;

    Run (Probe p, HeadReading start, bool mirrorX, float cameraDistCm, float scale, uint32_t seed,
         double speakerHalfAngleDeg = kHalfAngleDeg, double speakerDistanceCm = kSpeakerDistCm,
         float lensTanHalfHfov2 = xtc::ht::kDefaultTanHalfHfov2, float lensRadialK1 = 0.0f,
         float frameAspect = 9.0f / 16.0f)
        : probe (std::move (p)), ref (start), mirror (mirrorX), distCm (cameraDistCm), scl (scale),
          spkHalfAngleDeg (speakerHalfAngleDeg), spkDistCm (speakerDistanceCm),
          lensT (xtc::ht::clampTanHalfHfov2 (lensTanHalfHfov2)),
          lensK1 (xtc::ht::clampRadialK1 (lensRadialK1)),
          aspect (std::clamp (frameAspect, 0.35f, 1.5f)),
          rng (seed | 1u) {}

    enum Said { firstMore = 0, secondMore = 1, alike = 2 };
    bool answer (Said s) { if (! open.exchange (false)) return false; given = (int) s; return true; }
    int  playing() const { return now.load(); }       // 0 first sound, 1 second sound, -1 pause
    bool canAnswer() const { return open.load(); }
    int  answers() const { return booked.load(); }
    const OffsetEstimator& estimate() const { return est; }   // once fill() has returned false
    xtc::ht::PersistedConfig zero() const { return zeroFor (ref, est.mean(), mirror, distCm, scl, spkHalfAngleDeg, spkDistCm, lensT, lensK1, aspect); }

    // Next n samples (n <= about 0.1 s). head: a new webcam reading, or null. Returns false when enough is known.
    bool fill (float* L, float* R, int n, int fs, const HeadReading* head)
    {
        if (head != nullptr)
        {
            moved = movedUs (ref, *head, mirror, distCm, scl, spkHalfAngleDeg, spkDistCm, lensT, lensK1, aspect);
            movedSum += moved;
            ++movedCount;
        }
        const int64_t turn = (int64_t) (kTurnSec * fs), fade = (int64_t) (kFadeSec * fs), pause = (int64_t) (kPauseSec * fs), round = 2 * turn + pause;
        if (newTrial)
        {
            feed = est.next() + moved;
            rng = rng * 1664525u + 1013904223u;
            earlyFirst = (rng >> 20) % 2u == 0u;
            for (int k = 0; k < 2; ++k)
                render (probe, feed + ((k == 0) == earlyFirst ? -kProbeUs : kProbeUs), fs, loop[(size_t) k][0], loop[(size_t) k][1]);
            newTrial = false;
            movedSum = 0.0; movedCount = 0;
            pos = -pause;
        }
        const int got = given.exchange (-1);
        for (int i = 0; i < n; ++i, ++pos)
        {
            const int64_t at = pos < 0 ? round - 1 : pos % round;
            float g = 0.0f;
            const size_t k = at < turn ? 0 : 1;
            if (at < 2 * turn)
            {
                const int64_t in = at % turn, edge = std::min (in, turn - 1 - in);
                g = edge >= fade ? 1.0f : 0.5f - 0.5f * (float) std::cos (kPi * (double) edge / (double) fade);
            }
            if (got >= 0) g *= 1.0f - (float) (i + 1) / (float) n;
            const size_t s = (size_t) (std::max<int64_t> (0, pos) % fs);
            L[i] = g * loop[k][0][s];
            R[i] = g * loop[k][1][s];
        }
        const int64_t at = pos < 0 ? round - 1 : pos % round;
        now = got >= 0 || at >= 2 * turn ? -1 : at < turn ? 0 : 1;
        if (got < 0)
        {
            if (pos > turn + turn / 3) open = true;      // both have been heard
            return true;
        }
        newTrial = true;
        if (movedCount >= 3)                             // without a face in sight the answer cannot be booked
        {
            const bool early = (got == (int) firstMore) == earlyFirst;
            est.add (feed - movedSum / movedCount, got == (int) alike ? OffsetEstimator::same : early ? OffsetEstimator::earlyMore : OffsetEstimator::lateMore);
            booked = est.answers();
        }
        return ! est.finished();
    }

private:
    Probe probe;
    HeadReading ref;
    bool mirror;
    float distCm, scl;
    double spkHalfAngleDeg = kHalfAngleDeg, spkDistCm = kSpeakerDistCm;
    float lensT = xtc::ht::kDefaultTanHalfHfov2, lensK1 = 0.0f, aspect = 9.0f / 16.0f;
    uint32_t rng;
    OffsetEstimator est;
    std::array<std::array<std::vector<float>, 2>, 2> loop;    // [first / second sound][left / right]
    bool earlyFirst = true, newTrial = true;
    double feed = 0.0, moved = 0.0, movedSum = 0.0;
    int movedCount = 0;
    int64_t pos = 0;
    std::atomic<int> now { -1 }, given { -1 }, booked { 0 };
    std::atomic<bool> open { false };
};
} // namespace xtc::aim
