// The course of a guided ear measurement, without any sound device: what is played next, when a pose is ready, whether the
// recorder has heard its sweeps well, and which pose is asked for again. The player (MeasureAudio.cpp) carries the sound,
// the test puts a simulated room in its place.
#pragma once

#include "Measure.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <string>
#include <vector>

namespace xtc::meas
{
enum class GuidedStage : int
{
    waitStart   = 0,
    guidingPose = 1,
    lockingZone = 2,
    sweepingL   = 3,
    gapLR       = 4,
    sweepingR   = 5,
    postTail    = 6,        // the silence behind the sweeps, and until the recording of them has been looked at
    finishing   = 7
};

// Why a pose is measured once more
enum class Again : int { no = 0, broken = 1, moved = 2, loud = 3, drowned = 4 };

struct GuidedProgress
{
    GuidedStage stage        = GuidedStage::waitStart;
    int         zoneIndex    = 0;
    double      elapsedSec   = 0.0;
    double      stageSec     = 0.0;
    float       holdProgress = 0.0f;
    bool        inTarget     = false;
    bool        camLocked    = false;
    float       relXCm       = 0.0f;
    float       relYCm       = 0.0f;
    float       relZCm       = 0.0f;
    float       relYawDeg    = 0.0f;
    int         take         = 0;            // of this pose: 0 the first
    Again       again        = Again::no;    // why it is not the first
    bool        stopped      = false;        // it cannot go on like this: only the last words are still to come
};

struct GuidedPoseSample
{
    bool  camLocked   = false;
    float xCm         = 0.0f;
    float yCm         = 0.0f;
    float zCm         = 0.0f;
    float trustedZCm  = 0.0f;                 // concordant trusted depth (filters raw monocular lighting drift)
    bool  hasTrustedZ = false;
    float yawDeg      = 0.0f;
    bool  nearSeat    = true;                 // false: far from the zero, a brisk session waits until the listener is back
};

struct GuidedScheduleOut
{
    std::vector<double> actualStartL;        // seconds of played sound, of the take that counts
    std::vector<double> actualStartR;
    std::vector<int>    take;                // which one that is, per pose
    bool                usedPoseAutoTrigger = false;
    double              heardAfterSec = -1.0;   // recording time minus played time (the way through the room comes on top)
    int                 repeats = 0;
};

// An inaudible (-90 dBFS RMS) signal that keeps HDMI, eARC and receivers from closing their silence gate
struct KeepAliveGen
{
    uint32_t rng = 0x517E1234u;
    float next() noexcept
    {
        rng = rng * 1664525u + 1013904223u;
        const double u1 = ((rng >> 8) / 16777216.0) - 0.5;
        rng = rng * 1664525u + 1013904223u;
        const double u2 = ((rng >> 8) / 16777216.0) - 0.5;
        return (float) ((u1 + u2) * 8.0e-5);   // TPDF ~ -89.7 dBFS RMS (-82 dBFS peak), inaudible & toggles 16/24-bit PCM
    }
};

class GuidedSession
{
public:
    std::string error;                       // why it stopped before the end
    bool        patient = false;             // for tests that run faster than the clock: wait for every verdict

    // recRate 0: the recorder is on its own, nothing can be heard here. webcam: false if nobody looks where the head is
    GuidedSession (const Sequence& sequence, const Prompts* spoken, double playRate, double recRate, bool webcam,
                   std::function<GuidedPoseSample()> poseNow, std::function<void (int)> poseLocked, const std::atomic<bool>* stop = nullptr)
        : s (sequence), prompts (spoken), fs (playRate), recFs (recRate), readPose (std::move (poseNow)), onLock (std::move (poseLocked)), cancel (stop)
    {
        amp = std::pow (10.0, s.levelDb / 20.0);
        for (const double v : makeSweep (fs, amp, s.sweepSec)) sweep.push_back ((float) v);
        beepMove  = beep (660.0);
        beepLock  = beep (880.0);
        beepCount = beep (1000.0);
        beepEnd   = beep (990.0);

        done.actualStartL.assign ((size_t) s.positions, 0.0);
        done.actualStartR.assign ((size_t) s.positions, 0.0);
        done.take.assign ((size_t) s.positions, 0);
        done.usedPoseAutoTrigger = true;
        worth.assign ((size_t) s.positions, 0);

        trig.resetSession();
        noCamSec = webcam ? std::clamp (s.pauseSec - 1.2, 2.5, 5.5) : s.brisk ? 0.5 : 2.4;

        // The wait: the spoken start and three beeps
        if (s.wait >= 4.0)
        {
            std::vector<float> w ((size_t) std::lround (s.wait * fs), 0.0f);
            auto add = [&] (const std::vector<float>& clip, double sec)
            {
                const size_t at = (size_t) std::lround (sec * fs);
                for (size_t i = 0; i < clip.size() && at + i < w.size(); ++i) w[at + i] += clip[i];
            };
            add (speech (prompts ? &prompts->start : nullptr, std::max (0.5, s.wait - 3.6)), 0.3);
            for (int c = 3; c >= 1; --c) add (beepCount, s.wait - (double) c);
            both (w, true);
        }
        else if (s.wait > 0.05)
        {
            const uint64_t until = ahead() + (uint64_t) std::lround (s.wait * fs);
            if (const auto clip = s.brisk ? speech (prompts ? &prompts->start : nullptr, s.wait - 0.5) : std::vector<float> {}; ! clip.empty())
            {
                keepAlive (0.5);                           // the television opens its sound first
                both (clip, true);
            }
            keepAlive ((double) (until - std::min (until, ahead())) / fs);
        }
        waitEnd = ahead();
        if (waitEnd == 0)
            beginPose (0, 0, Again::no);
    }

    // Every few milliseconds. audible: frames heard in the room so far, rec: everything recorded until now (nullptr: nothing).
    // false: it is over, complete or with an error
    bool step (uint64_t audible, const std::vector<std::vector<float>>* rec)
    {
        const double sec = (double) audible / fs;
        heard = audible;
        seen  = readPose ? readPose() : GuidedPoseSample {};
        eval  = {};

        if (stage == GuidedStage::waitStart)
        {
            if (audible >= waitEnd)
                beginPose (0, audible, Again::no);
        }
        else if (stage == GuidedStage::guidingPose)
        {
            const float effZ = seen.hasTrustedZ ? seen.trustedZCm : seen.zCm;
            if (audible < promptEnd)          // nothing starts while somebody is still speaking
            {
                trig.beginZone (zone, sec);
                eval.relXCm    = trig.hasBaseZero ? (seen.xCm - trig.baseX) * trig.inferredSign : 0.0f;
                eval.relYCm    = trig.hasBaseZero ? (seen.yCm - trig.baseY) : 0.0f;
                eval.relZCm    = trig.hasBaseZero ? (effZ - trig.baseZ) : 0.0f;
                eval.relYawDeg = trig.hasBaseZero ? (seen.yawDeg - trig.baseYaw) * trig.inferredSign : 0.0f;
            }
            else
            {
                if (trig.activeZone != zone)
                    trig.beginZone (zone, sec);
                trig.nearSeat = ! s.brisk || seen.nearSeat;
                eval = trig.update (s.protocol, zone, sec, seen.camLocked, seen.xCm, effZ, seen.yawDeg, seen.yCm);
                if (eval.readyToFire)
                    playSweeps (audible);
            }
        }
        else if (stage == GuidedStage::finishing)
        {
            if (audible >= finishEnd && queued() == 0)
                return false;
        }
        else if (audible < tailEnd)
        {
            stage = audible < startL ? GuidedStage::lockingZone : audible < endL ? GuidedStage::sweepingL
                  : audible < startR ? GuidedStage::gapLR       : audible < endR ? GuidedStage::sweepingR : GuidedStage::postTail;
            if (seen.camLocked && (stage == GuidedStage::sweepingL || stage == GuidedStage::sweepingR))
                where[stage == GuidedStage::sweepingL ? 0 : 1].add (seen);
        }
        else
        {
            stage = GuidedStage::postTail;
            lookAt (audible, rec);
        }
        return true;
    }

    // The device has run out of sound
    void ranDry() noexcept
    {
        if (stage >= GuidedStage::lockingZone && stage <= GuidedStage::postTail) dry = true;
    }

    // The next n frames for the device, interleaved
    void render (float* out, int channels, size_t n)
    {
        if (queued() < n)
            keepAliveFrames (n - queued());
        for (size_t i = 0; i < n; ++i)
            for (int c = 0; c < channels; ++c)
                out[i * (size_t) channels + (size_t) c] = c == 0 ? qL[qRead + i] : c == 1 ? qR[qRead + i] : 0.0f;
        qRead += n;
        total += n;
        if (qRead > 32768 && qRead * 2 >= qL.size())
        {
            qL.erase (qL.begin(), qL.begin() + (ptrdiff_t) qRead);
            qR.erase (qR.begin(), qR.begin() + (ptrdiff_t) qRead);
            qRead = 0;
        }
    }

    uint64_t rendered() const noexcept { return total; }

    // How much sound the device should have in store: little while waiting for a pose, so that its sweeps follow at once
    size_t leadFrames() const noexcept { return stage == GuidedStage::guidingPose ? (size_t) std::lround (0.1 * fs) : SIZE_MAX; }

    const GuidedScheduleOut& schedule() const noexcept { return done; }

    GuidedProgress progress() const noexcept
    {
        GuidedProgress p;
        p.stage        = stage;
        p.zoneIndex    = std::clamp (zone, 0, s.positions - 1);
        p.elapsedSec   = (double) heard / fs;
        p.stageSec     = heard >= stageStart ? (double) (heard - stageStart) / fs : 0.0;
        p.holdProgress = eval.holdProgress;
        p.inTarget     = eval.inTarget;
        p.camLocked    = seen.camLocked;
        p.relXCm       = eval.relXCm;
        p.relYCm       = eval.relYCm;
        p.relZCm       = eval.relZCm;
        p.relYawDeg    = eval.relYawDeg;
        p.take         = take;
        p.again        = again;
        p.stopped      = ! error.empty();
        return p;
    }

private:
    static constexpr int kMostTakes = 3, kMostRepeats = 6;

    struct Mean
    {
        double x = 0.0, yaw = 0.0;
        int n = 0;
        void add (const GuidedPoseSample& p) noexcept { x += p.xCm; yaw += p.yawDeg; ++n; }
    };

    //---- what is played
    std::vector<float> beep (double hz) const
    {
        std::vector<float> b ((size_t) std::lround (0.12 * fs));
        for (size_t i = 0; i < b.size(); ++i)
            b[i] = (float) (0.035 * std::sin (kPi * (double) i / (double) b.size()) * std::sin (2.0 * kPi * hz * (double) i / fs));
        return b;
    }

    std::vector<float> speech (const Prompt* p, double maxSec) const
    {
        if (p == nullptr || p->x.empty() || p->fs <= 0.0 || maxSec < 0.4) return {};
        double pk = 0.0;
        for (double v : p->x) pk = std::max (pk, std::abs (v));
        if (pk <= 0.0) return {};
        size_t b = 0, e = p->x.size();
        while (b < e && std::abs (p->x[b]) < 0.01 * pk) ++b;
        while (e > b && std::abs (p->x[e - 1]) < 0.01 * pk) --e;
        const size_t m = std::min ((size_t) ((double) (e - b) * fs / p->fs), (size_t) (maxSec * fs)), fade = (size_t) (0.05 * fs);
        std::vector<float> y (m);
        for (size_t i = 0; i < m; ++i)
        {
            const double t = (double) b + (double) i * p->fs / fs;
            const size_t i0 = (size_t) t;
            const double fr = t - (double) i0;
            const double v = i0 + 1 < e ? p->x[i0] * (1.0 - fr) + p->x[i0 + 1] * fr : p->x[std::min (i0, e - 1)];
            y[i] = (float) (v * amp / pk * (m - i < fade ? (double) (m - i) / (double) fade : 1.0));
        }
        return y;
    }

    size_t   queued() const noexcept { return qL.size() - qRead; }
    uint64_t ahead()  const noexcept { return total + (uint64_t) queued(); }     // the next frame to be put in

    void keepAliveFrames (size_t n)
    {
        qL.reserve (qL.size() + n);
        qR.reserve (qR.size() + n);
        for (size_t i = 0; i < n; ++i) { qL.push_back (aliveL.next()); qR.push_back (aliveR.next()); }
    }
    void keepAlive (double sec) { keepAliveFrames ((size_t) std::max<long> (0L, std::lround (sec * fs))); }
    void silence (double sec)                                                     // nothing at all: around the sweeps
    {
        const size_t n = (size_t) std::max<long> (0L, std::lround (sec * fs));
        qL.insert (qL.end(), n, 0.0f);
        qR.insert (qR.end(), n, 0.0f);
    }
    void both (const std::vector<float>& clip, bool alive = false)
    {
        for (const float v : clip) { qL.push_back (v + (alive ? aliveL.next() : 0.0f)); qR.push_back (v + (alive ? aliveR.next() : 0.0f)); }
    }
    void oneSpeaker (bool left)
    {
        auto& on = left ? qL : qR;
        auto& off = left ? qR : qL;
        on.insert (on.end(), sweep.begin(), sweep.end());
        off.insert (off.end(), sweep.size(), 0.0f);
    }

    //---- the course
    void beginPose (int k, uint64_t audible, Again why)
    {
        if (k != zone || why == Again::no) take = 0;
        zone       = k;
        again      = why;
        stage      = GuidedStage::guidingPose;
        stageStart = audible;
        const bool goesOn = s.brisk && k > 0 && why == Again::no;                  // the same front once more: nothing to say
        trig.holdRequiredSec = goesOn ? 0.3 : 0.8;
        if (! goesOn)
        {
            both (beepMove);
            keepAlive (0.18);
            const Prompt* say = prompts == nullptr ? nullptr : why != Again::no ? &prompts->again : k > 0 && k < (int) prompts->move.size() ? &prompts->move[(size_t) k] : nullptr;
            if (const auto clip = speech (say, 5.5); ! clip.empty())
                both (clip);
            else if (say != nullptr)
            {
                keepAlive (0.12);
                both (beepMove);
            }
        }
        keepAlive (goesOn ? 0.05 : 0.25);
        promptEnd = ahead();
        if (k == 0 && why != Again::no)
            trig.hasBaseZero = false;                      // the front is where the listener sits now
        trig.noCamFallbackSec = why == Again::no ? noCamSec : 1.0;
        trig.beginZone (k, (double) audible / fs);
    }

    void playSweeps (uint64_t audible)
    {
        if ((zone == 0 || (zone == 4 && s.protocol == Protocol::tracking7)) && seen.camLocked && ! trig.hasBaseZero)
            trig.setFrontBaseline (seen.xCm, seen.hasTrustedZ ? seen.trustedZCm : seen.zCm, seen.yawDeg, seen.yCm);
        if (onLock)
            onLock (zone);
        both (beepLock);
        silence (0.50);                                    // more than the 0.3 s that the analysis looks at before a sweep
        startL = ahead();  oneSpeaker (true);   endL = ahead();
        silence (s.gapLRSec);
        startR = ahead();  oneSpeaker (false);  endR = ahead();
        silence (s.brisk ? s.afterSec() + 0.15 : 1.05);
        tailEnd    = ahead();
        stage      = GuidedStage::lockingZone;
        stageStart = audible;
        where[0] = where[1] = {};
        dry = false;
    }

    // The sweeps of this pose are over: on to the next one, or the same one again
    void lookAt (uint64_t audible, const std::vector<std::vector<float>>* rec)
    {
        Again why = Again::no;
        if (rec != nullptr && recFs > 0.0 && judging)
        {
            if (! verdict.valid())
            {
                if (audible < tailEnd + (uint64_t) (0.15 * fs))      // the end of the silence is still on its way to the recording
                    return;
                const double after = (double) (*rec)[0].size() / recFs - (double) audible / fs;
                const size_t from  = (size_t) std::max (0.0, ((double) startL / fs + after - 1.1) * recFs);
                done.heardAfterSec = after;
                std::vector<std::vector<float>> cut (2);
                for (size_t c = 0; c < 2; ++c)
                {
                    const auto& ch = (*rec)[(*rec).size() > c && (*rec)[c].size() == (*rec)[0].size() ? c : 0];
                    cut[c].assign (ch.begin() + (ptrdiff_t) std::min (from, ch.size()), ch.end());
                }
                verdict = std::async (std::launch::async, [this, cut = std::move (cut)] () mutable { return judge.judge (std::move (cut), recFs, s, cancel); });
                asked = std::chrono::steady_clock::now();
            }
            if (patient) verdict.wait();
            if (verdict.wait_for (std::chrono::seconds (0)) != std::future_status::ready)
            {
                if (std::chrono::steady_clock::now() - asked < std::chrono::seconds (8))
                    return;
                judging = false;                                      // too busy a computer: the analysis at the end decides
            }
            else
            {
                const Take t = verdict.get();
                if (cancel != nullptr && cancel->load()) return;
                if (t == Take::hopeless) { stopWith (judge.why); return; }
                if (t == Take::again)    why = judge.tooLoud ? Again::loud : judge.drowned ? Again::drowned : Again::broken;
            }
        }
        if (why == Again::no && dry)
            why = Again::broken;
        if (why == Again::no && where[0].n >= 5 && where[1].n >= 5
            && (std::abs (where[1].x / where[1].n - where[0].x / where[0].n) > 1.0 || std::abs (where[1].yaw / where[1].n - where[0].yaw / where[0].n) > 3.0))
            why = Again::moved;                                       // between the two loudspeakers: they no longer belong together

        // The best take counts, of equal ones the last
        if (const int w = why == Again::no ? 3 : why == Again::moved ? 2 : 1; w >= worth[(size_t) zone])
        {
            worth[(size_t) zone]             = w;
            done.actualStartL[(size_t) zone] = (double) startL / fs;
            done.actualStartR[(size_t) zone] = (double) startR / fs;
            done.take[(size_t) zone]         = take;
        }
        if (why != Again::no && worth[(size_t) zone] < 3 && take + 1 < (why == Again::moved ? 2 : kMostTakes) && done.repeats < kMostRepeats)
        {
            ++take;
            ++done.repeats;
            beginPose (zone, audible, why);
            return;
        }
        if (zone == 0 && worth[0] == 1 && rec != nullptr && judging)
        {
            stopWith (judge.why.empty() ? std::string ("측정음이 녹음되지 않아요. 스피커가 켜져 있는지, 마이크가 꽂혔는지 확인해 주세요.") : judge.why);
            return;
        }
        if (zone + 1 < s.positions)
        {
            beginPose (zone + 1, audible, Again::no);
            return;
        }
        // USB one-stop 2-phase session: when caller cleared `end` and provided `phase2`, play one gentle move chime +
        // the Phase-2 transition voice instead of the final triple-beep so the listener keeps the mics in and returns to Front.
        if (prompts != nullptr && prompts->end.x.empty() && ! prompts->phase2.x.empty())
        {
            if (! s.brisk) { both (beepMove); keepAlive (0.25); }
            finish (audible, &prompts->phase2);
            return;
        }
        for (int i = 0; i < 3 && ! s.brisk; ++i) { both (beepEnd); keepAlive (i < 2 ? 0.08 : 0.35); }
        finish (audible, prompts != nullptr ? &prompts->end : nullptr);
    }

    void stopWith (const std::string& why)
    {
        error = why;
        finish (heard, prompts != nullptr ? &prompts->stop : nullptr);
    }

    void finish (uint64_t audible, const Prompt* say)
    {
        if (const auto clip = speech (say, 5.0); ! clip.empty()) both (clip);
        keepAlive (std::max (0.6, s.tailSec));
        finishEnd  = ahead();
        stage      = GuidedStage::finishing;
        stageStart = audible;
    }

    const Sequence     s;
    const Prompts*     prompts;
    const double       fs, recFs;
    std::function<GuidedPoseSample()> readPose;
    std::function<void (int)>         onLock;
    const std::atomic<bool>*          cancel;

    double             amp = 0.0, noCamSec = 2.4;
    std::vector<float> sweep, beepMove, beepLock, beepCount, beepEnd;
    std::vector<float> qL, qR;                   // what is to be played, from qRead on
    size_t             qRead = 0;
    uint64_t           total = 0, heard = 0;     // frames given to the device, and heard
    KeepAliveGen       aliveL { 0x517E1234u }, aliveR { 0x9E3779B9u };

    PoseAutoTriggerState             trig;
    PoseAutoTriggerState::EvalResult eval;
    GuidedPoseSample                 seen;
    GuidedStage stage = GuidedStage::waitStart;
    int         zone = 0, take = 0;
    Again       again = Again::no;
    uint64_t    waitEnd = 0, stageStart = 0, promptEnd = 0, startL = 0, endL = 0, startR = 0, endR = 0, tailEnd = 0, finishEnd = 0;
    Mean        where[2];                        // of the head during the left and the right sweep
    bool        dry = false, judging = true;
    std::vector<int>  worth;                     // of the take that counts: 3 good, 2 moved, 1 broken
    GuidedScheduleOut done;

    TakeJudge         judge;
    std::future<Take> verdict;                   // last: it is waited for before the rest goes away
    std::chrono::steady_clock::time_point asked;
};
} // namespace xtc::meas
