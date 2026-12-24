// A guided ear measurement from its first word to the poses in the file, without any sound device: the session (GuidedTake.h)
// plays into a simulated room, a pretend listener follows its words in front of a pretend webcam, and a recorder with a clock
// of its own listens. The sound breaks off, the listener moves, plugs are missing, as it happens.
#include "GuidedTake.h"

#include <cstdio>
#include <mutex>
#include <random>
#include <thread>

using namespace xtc;
using namespace xtc::meas;

namespace
{
constexpr double kFs = 48000.0;
constexpr int    kTaps = 640, kTick = 480;               // of the room, and 10 ms

struct Pose { double x = 0.0, z = 0.0, yaw = 0.0; };     // cm to the right, cm forward, deg to the right

// As the user really sat (2026-12-24), the sideways ones a little less far, the desk where the listener works
const Pose kTrue[8] = { { 0.1, 0.0, 0.2 }, { -1.7, 0.4, -11.7 }, { 2.6, 0.6, 12.3 }, { 1.3, 8.8, 1.9 },
                        { -0.1, 0.0, -0.2 }, { -9.6, 1.6, 4.0 }, { 10.4, 1.8, -5.6 }, { 2.0, 26.0, -3.0 } };

// Four paths (left speaker to both ears, right speaker to both ears) around a sphere, each with one reflection
std::array<std::vector<float>, 4> roomAt (const Pose& p)
{
    const double sx = 200.0 * std::sin (25.9 * kPi / 180.0), sz = 200.0 * std::cos (25.9 * kPi / 180.0);
    std::array<std::vector<float>, 4> h;
    for (int spk = 0; spk < 2; ++spk)
    {
        const double side = spk == 0 ? -1.0 : 1.0, dx = side * sx - p.x, dz = sz - p.z, d = std::hypot (dx, dz);
        const double az = std::abs (std::atan2 (dx, dz) * 180.0 / kPi - p.yaw);
        const double shift = -(9.5 / 34300.0) * (std::cos ((100.0 - az) * kPi / 180.0) - std::cos ((100.0 - 25.9) * kPi / 180.0));
        const double at = 120.0 / kFs + (d - 200.0) / 34300.0 + shift;
        for (int ear = 0; ear < 2; ++ear)
        {
            const bool other = ear != spk;
            constexpr int N = 4096;
            std::vector<cd> H ((size_t) N, 0.0);
            for (int k = 0; k <= N / 2; ++k)
            {
                const double w = 2.0 * kPi * k * kFs / N;
                cd v = std::polar (200.0 / d, -w * at);
                if (other && k > 0) v *= sphereGBrownDuda (w, std::clamp (az, 2.0, 85.0), 2.0, 0.095, 10.0);
                v += (other ? 0.22 : 0.24) * std::polar (1.0, -w * (at + (other ? 4.35e-3 : 1.38e-3))) / (1.0 + cd (0.0, w / (2.0 * kPi * 3200.0)));
                H[(size_t) k] = v;
            }
            H[(size_t) (N / 2)] = H[(size_t) (N / 2)].real();
            for (int k = 1; k < N / 2; ++k) H[(size_t) (N - k)] = std::conj (H[(size_t) k]);
            fft (H, true);
            auto& out = h[(size_t) (2 * spk + ear)];
            out.resize ((size_t) kTaps);
            for (int i = 0; i < kTaps; ++i) out[(size_t) i] = (float) H[(size_t) i].real();
        }
    }
    return h;
}

struct Hole { int zone, take, speaker; double from, to; };      // parts of the sweep

struct Setting
{
    const char* name = "";
    bool   webcam = true, usb = true;
    double camScale = 0.93;                 // this listener's face is smaller than the usual one
    double level = 1.0;                     // of the recording
    double clockPpm = 17.0;
    bool   speakersOn = true, mono = false, rightDead = false;
    std::vector<Hole> holes;
    std::vector<std::pair<int, int>> moves; // zone and take in which the head goes 2 cm aside between the two sweeps
    double lostMs = 0.0;                    // of the recording, somewhere between two poses
    double sayEverySec = 2.5;               // how long the spoken guides are
};

struct Result
{
    bool ended = false;
    std::string error;
    double seconds = 0.0;
    GuidedScheduleOut schedule;
    std::vector<std::vector<float>> rec;
    std::vector<OpticalZoneSample> cam;
    std::vector<Again> reasons;
    Sequence seq;
};

struct Reading { double x = 0, z = 0, yaw = 0, cx = 0; int n = 0; };

Result run (const Setting& set)
{
    Result out;
    auto seq = Sequence::makeTracking7 (4.5);
    Prompts prompts;
    auto word = [&] (double sec) { Prompt p; p.fs = 16000.0; p.x.resize ((size_t) (sec * p.fs)); for (size_t i = 0; i < p.x.size(); ++i) p.x[i] = std::sin (0.2 * (double) i); return p; };
    prompts.start = word (0.6);
    prompts.end = prompts.again = prompts.stop = word (1.5);
    prompts.move.assign (8, word (set.sayEverySec));

    std::mt19937 rng (7);
    std::normal_distribution<double> gauss;
    Pose at = kTrue[0];
    Pose from = at;
    int  goingTo = 0;
    double leftAt = 0.0, now = 0.0, aside = 0.0, off[3] = {}, offAt = 0.0;

    auto look = [&]
    {
        // What the tracker says wanders by a millimetre sideways, half a centimetre in depth and a third of a degree, slowly
        for (; offAt < now; offAt += 0.01)
            for (double& o : off) o = 0.98 * o + 0.199 * gauss (rng);
        GuidedPoseSample p;
        p.camLocked = set.webcam;
        p.xCm    = (float) ((at.x + aside + 0.08 * off[0]) * set.camScale + 0.6);          // the old zero is a little off
        p.zCm    = (float) ((at.z + 0.4 * off[1]) * set.camScale - 0.8);
        p.yawDeg = (float) (at.yaw - lookingAtCameraDeg (at.x, at.z, 184.0) + 0.3 * off[2] + 0.7);
        return p;
    };
    int locks = 0;
    GuidedSession session (seq, &prompts, kFs, set.usb ? kFs : 0.0, set.webcam, look, [&] (int) { ++locks; });
    session.patient = true;

    std::vector<std::array<Reading, 3>> seen (8);
    std::array<std::array<std::vector<float>, 4>, 8> rooms;
    for (int k = 0; k < 8; ++k) rooms[(size_t) k] = roomAt (kTrue[k]);
    std::array<std::vector<float>, 4> between;                  // the room while the head is 2 cm aside

    std::vector<float> device, chunk;                           // what the device still has to play
    std::vector<float> spk[2] = { std::vector<float> (kTaps, 0.0f), std::vector<float> (kTaps, 0.0f) };
    std::vector<float> ear[2];                                  // everything that has reached the ears, on the clock of the player
    const size_t late = (size_t) (0.12 * kFs);                  // television and air
    for (auto& e : ear) e.assign (late, 0.0f);
    out.rec.assign (2, {});
    auto& rec = out.rec;
    uint64_t recorded = 0;                                      // frames by the clock of the recorder
    size_t lost = 0;
    std::vector<std::array<float, 16>> sinc (1024);             // 16 taps at 1024 places between two samples
    for (size_t f = 0; f < sinc.size(); ++f)
        for (int i = 0; i < 16; ++i)
        {
            const double t = (double) (i - 7) - (double) f / 1024.0, w = 0.5 + 0.5 * std::cos (kPi * t / 8.5);
            sinc[f][(size_t) i] = (float) (std::abs (t) < 1.0e-9 ? 1.0 : std::sin (kPi * t) / (kPi * t) * w);
        }
    uint32_t noise = 1;
    auto hiss = [&] { noise = noise * 1664525u + 1013904223u; return (float) (((noise >> 8) / 16777216.0 - 0.5) * 1.6e-4); };

    int lastTake = -1, lastZone = -1;
    for (int tick = 0; tick < 100 * 400; ++tick)                // 400 s at most
    {
        now = (double) tick * kTick / kFs;
        // The device plays
        const auto progress = session.progress();
        if (device.size() < (size_t) (2 * kTick)) device.resize ((size_t) (2 * kTick), 0.0f);
        for (int c = 0; c < 2; ++c)
        {
            auto& s = spk[c];
            std::copy (s.begin() + (long) s.size() - (kTaps - 1), s.end(), s.begin());
            s.resize ((size_t) (kTaps - 1 + kTick));
            for (int i = 0; i < kTick; ++i) s[(size_t) (kTaps - 1 + i)] = device[(size_t) (2 * i + c)];
        }
        device.erase (device.begin(), device.begin() + 2 * kTick);

        // The listener: goes to the new pose a second after the word has begun, and is there 1.2 s later
        if (progress.stage == GuidedStage::guidingPose && progress.zoneIndex != goingTo) { goingTo = progress.zoneIndex; from = at; leftAt = now + 1.0; }
        const double way = std::clamp ((now - leftAt) / 1.2, 0.0, 1.0), ease = way * way * (3.0 - 2.0 * way);
        at = { from.x + ease * (kTrue[goingTo].x - from.x), from.z + ease * (kTrue[goingTo].z - from.z), from.yaw + ease * (kTrue[goingTo].yaw - from.yaw) };
        bool movesNow = false;
        for (const auto& [zone, take] : set.moves)
            movesNow = movesNow || (progress.zoneIndex == zone && progress.take == take && progress.stage >= GuidedStage::gapLR && progress.stage <= GuidedStage::sweepingR);
        if (movesNow && aside == 0.0) { aside = 2.0; between = roomAt ({ at.x + aside, at.z, at.yaw }); }
        if (! movesNow) aside = 0.0;

        // The room
        const auto& room = movesNow ? between : rooms[(size_t) goingTo];
        const size_t base = ear[0].size();
        for (auto& e : ear) e.resize (base + kTick, 0.0f);
        for (int c = 0; c < 2 && set.speakersOn; ++c)
        {
            float loud = 0.0f;
            for (const float v : spk[c]) loud = std::max (loud, std::abs (v));
            if (loud < 1.0e-3f) continue;                                                     // only the keep-alive
            for (int e = 0; e < 2; ++e)
            {
                const auto& h = room[(size_t) (2 * c + e)];
                float* y = ear[e].data() + base;
                for (int t = 0; t < kTaps; ++t)
                {
                    const float g = h[(size_t) t] * (float) set.level;
                    const float* x = spk[c].data() + (kTaps - 1 - t);
                    for (int i = 0; i < kTick; ++i) y[i] += g * x[i];
                }
            }
            // The sound breaks off behind the player: nothing of it reaches the room
            for (const auto& q : set.holes)
                if (q.zone == progress.zoneIndex && q.take == progress.take && q.speaker == c
                    && (progress.stage == GuidedStage::sweepingL || progress.stage == GuidedStage::sweepingR
                        || progress.stage == GuidedStage::gapLR || progress.stage == GuidedStage::postTail || progress.stage == GuidedStage::lockingZone))
                {
                    // where this tick lies in the sweep: from the lock on the left one starts after the beep and half a second
                    const double sweepAt = progress.stageSec - 0.12 - 0.50 - (c == 0 ? 0.0 : seq.sweepSec + seq.gapLRSec);
                    if (sweepAt / seq.sweepSec >= q.from - 0.05 && sweepAt / seq.sweepSec <= q.to + 0.05)
                        for (auto& e : ear) std::fill (e.begin() + (long) base, e.end(), 0.0f);
                }
        }

        // The recorder, on its own clock
        for (;; ++recorded)
        {
            const double pos = (double) recorded / (1.0 + set.clockPpm * 1.0e-6);
            const size_t i0 = (size_t) pos;
            if (i0 + 9 >= ear[0].size()) break;
            const auto& w = sinc[(size_t) ((pos - (double) i0) * 1024.0)];
            for (int e = 0; e < 2; ++e)
            {
                float v = hiss();
                if (i0 >= 7)
                    for (int i = 0; i < 16; ++i) v += w[(size_t) i] * ear[e][i0 - 7 + (size_t) i];
                if (e == 1 && set.rightDead) v = hiss() * 0.01f;
                if (e == 1 && set.mono) continue;
                rec[(size_t) e].push_back (v);
            }
        }
        if (set.lostMs > 0.0 && lost == 0 && progress.zoneIndex == 3 && progress.stage == GuidedStage::guidingPose)
        {
            lost = (size_t) (set.lostMs * 1.0e-3 * kFs);
            for (auto& r : rec) r.resize (r.size() - lost);
        }

        // The panel notes where the head was during the sweeps
        if (progress.stage >= GuidedStage::sweepingL && progress.stage <= GuidedStage::sweepingR && set.webcam)
        {
            const auto p = look();
            auto& r = seen[(size_t) progress.zoneIndex][(size_t) progress.take];
            r.x += p.xCm; r.z += p.zCm; r.yaw += p.yawDeg; r.cx += 0.52 - (at.x + aside) / (1.498 * 184.0); ++r.n;
        }
        if (progress.stage == GuidedStage::guidingPose && progress.again != Again::no && (progress.take != lastTake || progress.zoneIndex != lastZone))
        {
            out.reasons.push_back (progress.again);
            lastTake = progress.take;
            lastZone = progress.zoneIndex;
        }

        const uint64_t audible = session.rendered() > device.size() / 2 ? session.rendered() - device.size() / 2 : 0;
        if (! session.step (audible, set.usb ? &rec : nullptr)) { out.ended = true; break; }
        const size_t keep = std::min<size_t> (9600, session.leadFrames()), have = device.size() / 2;
        if (have < keep)
        {
            chunk.resize (2 * (keep - have));
            session.render (chunk.data(), 2, keep - have);
            device.insert (device.end(), chunk.begin(), chunk.end());
        }
    }
    out.error    = session.error;
    out.seconds  = now;
    out.schedule = session.schedule();
    out.seq      = seq;
    out.seq.customStartL  = out.schedule.actualStartL;
    out.seq.customStartR  = out.schedule.actualStartR;
    out.seq.heardAfterSec = out.schedule.heardAfterSec;
    if (rec[1].size() != rec[0].size()) rec[1] = rec[0];
    for (int k = 0; k < 8; ++k)
    {
        const auto& r = seen[(size_t) k][(size_t) out.schedule.take[(size_t) k]];
        OpticalZoneSample o;
        if (r.n >= 4)
        {
            o.camValid = true;
            o.meanXCm = (float) (r.x / r.n); o.meanZCm = (float) (r.z / r.n); o.meanYawDeg = (float) (r.yaw / r.n);
            o.rawCx = (float) (r.cx / r.n); o.rawCy = 0.6f; o.rawFaceW = 0.0595f;
        }
        out.cam.push_back (o);
    }
    if (set.webcam && locks != 8 + out.schedule.repeats && out.error.empty()) out.error = "locks";
    return out;
}

std::mutex sayLock;
int failures = 0;
void check (bool ok, const char* what)
{
    const std::lock_guard<std::mutex> l (sayLock);
    std::printf ("  %s %s\n", ok ? "PASS" : "FAIL", what);
    std::fflush (stdout);
    if (! ok) ++failures;
}

// How far the poses that webcam and sound give together are from the true ones
struct Errors { double x = 0.0, z = 0.0, yaw = 0.0, scale = 0.0, zero = 0.0; };
Errors errorsOf (Analysis& a, const Result& r, const Setting& set)
{
    Errors e;
    const auto cal = applyOpticalPoseCalibration (a, r.cam, false, 1.0f, 184.0f);
    for (size_t k = 0; k < a.pos.size(); ++k)
    {
        if (! a.pos[k].ok) continue;
        e.x   = std::max (e.x,   std::abs (a.pos[k].camXCm - kTrue[k].x));
        e.z   = std::max (e.z,   std::abs (a.pos[k].camZCm - kTrue[k].z));
        e.yaw = std::max (e.yaw, std::abs (a.pos[k].camYawDeg - kTrue[k].yaw));
    }
    e.scale = std::abs (cal.newScale * set.camScale - 1.0);
    e.zero  = std::abs (cal.zeroCx - 0.52) * 1.498 * 184.0;
    return e;
}

bool samePoses (const Analysis& a, const Analysis& b)
{
    bool same = a.error.empty() && b.error.empty() && a.pos.size() == b.pos.size() && a.clockPpm == b.clockPpm;
    for (size_t k = 0; same && k < a.pos.size(); ++k)
        same = a.pos[k].ok && b.pos[k].ok && a.pos[k].lFromL == b.pos[k].lFromL && a.pos[k].rFromL == b.pos[k].rFromL
            && a.pos[k].lFromR == b.pos[k].lFromR && a.pos[k].rFromR == b.pos[k].rFromR;
    return same;
}

void tell (const char* name, const Result& r, const Analysis* a = nullptr, const Errors* e = nullptr)
{
    const std::lock_guard<std::mutex> l (sayLock);
    std::printf ("  %-34s %5.0f s, %d again", name, r.seconds, r.schedule.repeats);
    if (a != nullptr) std::printf (", %d poses good, clock %+.1f ppm", a->numOk(), a->clockPpm);
    if (e != nullptr) std::printf (", off by %.1f / %.1f cm, %.1f deg, scale %.1f %%, zero %.2f cm", e->x, e->z, e->yaw, 100.0 * e->scale, e->zero);
    if (! r.error.empty()) std::printf (", \"%s\"", r.error.c_str());
    std::printf ("\n");
    std::fflush (stdout);
}

bool close (const Errors& e) { return e.x < 1.0 && e.z < 3.0 && e.yaw < 1.5 && e.scale < 0.05 && e.zero < 0.3; }

// The sound of 2026-12-23 01:14: it broke off in five of fourteen sweeps, for one to five seconds
const std::vector<Hole> kHolesOfThatNight = { { 1, 0, 1, 0.0, 1.0 }, { 3, 0, 1, 0.0, 1.0 }, { 4, 0, 0, 0.0, 1.0 }, { 4, 0, 1, 0.1, 1.0 }, { 6, 0, 1, 0.35, 0.7 } };
} // namespace

int main()
{
    std::printf ("Guided ear measurement in a simulated room\n");
    std::vector<std::thread> all;

    all.emplace_back ([]
    {
        Setting set;
        auto r = run (set);
        auto a = analyze (r.rec, kFs, r.seq, 6.0, nullptr, true), strict = analyze (r.rec, kFs, r.seq);
        const bool same = samePoses (a, strict);
        const auto e = errorsOf (a, r, set);
        tell ("nothing goes wrong", r, &a, &e);
        check (r.ended && r.error.empty() && r.schedule.repeats == 0 && a.error.empty() && a.numOk() == 8 && std::abs (a.clockPpm - 17.0) < 4.0 && r.seconds < 130.0,
               "a quiet session: no pose is asked for twice, eight are good");
        check (same, "leaving nothing out gives exactly what the strict reading gives");
        check (close (e), "webcam and sound together: 1 cm, 1.5 deg, 5 % and 0.3 cm");
    });
    all.emplace_back ([]
    {
        Setting set;
        set.holes = kHolesOfThatNight;
        auto r = run (set);
        auto a = analyze (r.rec, kFs, r.seq, 6.0, nullptr, true);
        const auto e = errorsOf (a, r, set);
        tell ("the sound breaks off as on 12-23", r, &a, &e);
        check (r.ended && r.error.empty() && r.schedule.repeats == 4 && a.error.empty() && a.numOk() == 8 && close (e)
               && std::all_of (r.reasons.begin(), r.reasons.end(), [] (Again w) { return w == Again::broken; }),
               "every pose whose sound broke off is measured again at once, and all eight are good");
    });
    all.emplace_back ([]
    {
        Setting set;
        set.holes = { { 6, 0, 0, 0.2, 0.8 }, { 6, 1, 0, 0.0, 1.0 }, { 6, 2, 1, 0.3, 0.6 }, { 2, 0, 0, 0.4, 0.7 }, { 2, 1, 1, 0.4, 0.7 } };
        auto r = run (set);
        auto a = analyze (r.rec, kFs, r.seq, 6.0, nullptr, true);
        const auto e = errorsOf (a, r, set);
        tell ("one pose never succeeds", r, &a, &e);
        bool good = false;
        const auto text = a.error.empty() ? report (a, &good) : a.error;
        check (r.ended && r.error.empty() && r.schedule.repeats == 4 && a.numOk() == 7 && ! a.pos[6].ok && r.schedule.take[2] == 2 && e.x < 1.0 && e.yaw < 1.5
               && buildOffCenterPoseSpectra (a, 25.9).size() == 5 && good && text.find ("빼고 만들었어요") != std::string::npos,
               "after three takes it goes on without that pose, and the rest makes a file");
    });
    all.emplace_back ([]
    {
        Setting set;
        set.moves = { { 0, 0 }, { 5, 0 } };
        auto r = run (set);
        auto a = analyze (r.rec, kFs, r.seq, 6.0, nullptr, true);
        const auto e = errorsOf (a, r, set);
        tell ("the head moves between the sweeps", r, &a, &e);
        check (r.ended && r.error.empty() && r.schedule.repeats == 2 && a.numOk() == 8 && close (e)
               && r.reasons == std::vector<Again> { Again::moved, Again::moved }, "who moves between the loudspeakers is asked once more");
    });
    all.emplace_back ([]
    {
        Setting set;
        set.webcam = false;
        set.holes = { { 3, 0, 1, 0.2, 0.6 } };
        auto r = run (set);
        auto a = analyze (r.rec, kFs, r.seq, 6.0, nullptr, true);
        tell ("without a webcam", r, &a);
        check (r.ended && r.error.empty() && r.schedule.repeats == 1 && a.numOk() == 8 && r.seconds < 160.0, "without a webcam the words set the pace, and a broken pose is still asked for again");
    });
    all.emplace_back ([]
    {
        Setting set;
        set.usb = false;                       // the recorder is on its own: only the webcam can say anything
        set.moves = { { 2, 0 } };
        auto r = run (set);
        auto a = analyze (r.rec, kFs, r.seq);
        const auto e = errorsOf (a, r, set);
        tell ("a recorder on its own", r, &a, &e);
        check (r.ended && r.error.empty() && r.schedule.repeats == 1 && r.schedule.heardAfterSec < 0.0 && a.error.empty() && a.numOk() == 8 && close (e),
               "its recording is read by the times that count, the take before the repeated one is passed over");
    });
    all.emplace_back ([]
    {
        Setting off, much, one, dead;
        off.speakersOn = false;
        much.level = 6.0;
        one.mono = true;
        dead.rightDead = true;
        const auto a = run (off), b = run (much), c = run (one), d = run (dead);
        tell ("loudspeakers off", a);
        tell ("far too loud", b);
        tell ("one microphone for both ears", c);
        tell ("a plug is not in", d);
        check (a.ended && a.error.find ("측정음이 녹음되지 않아요") != std::string::npos && a.seconds < 45.0, "without sound it stops at the first pose and says so");
        check (b.ended && b.error.find ("너무 커요") != std::string::npos && b.schedule.repeats == 1 && b.seconds < 35.0, "a recording that is too loud stops it at the first pose");
        check (c.ended && c.error.find ("똑같아요") != std::string::npos && c.seconds < 30.0, "a mono recorder stops it at the first pose");
        check (d.ended && d.error.find ("한쪽 귀") != std::string::npos && d.seconds < 30.0, "so does a microphone that hears nothing");
    });
    all.emplace_back ([]
    {
        // Nothing but noise: whatever its peaks happen to look like, it is never called anything else
        const auto s = Sequence::makeTracking7 (4.5);
        int right = 0;
        for (unsigned seed = 1; seed <= 16; ++seed)
        {
            std::mt19937 rng (seed);
            std::normal_distribution<float> gauss (0.0f, seed % 2 == 0 ? 1.0e-4f : 3.0e-3f);
            std::vector<std::vector<float>> cut (2, std::vector<float> ((size_t) (8.4 * kFs)));
            for (auto& c : cut) for (auto& v : c) v = gauss (rng);
            if (seed % 4 == 0) for (int i = 0; i < 200; ++i) cut[0][(size_t) (2.0 * kFs) + (size_t) i] += 0.5f * std::exp (-0.03f * (float) i);      // somebody touches the plug
            TakeJudge judge;
            right += judge.judge (std::move (cut), kFs, s) == Take::again && judge.why.find ("측정음이 녹음되지 않아요") != std::string::npos ? 1 : 0;
        }
        check (right == 16, "noise is never taken for sweeps");

        Setting quiet;
        quiet.level = 0.01;                    // 40 dB below the usual, a listener who measures at night
        const auto r = run (quiet);
        const auto a = analyze (r.rec, kFs, r.seq, 6.0, nullptr, true);
        tell ("very quiet", r, &a);
        check (r.ended && r.error.empty() && r.schedule.repeats == 0 && a.error.empty() && a.numOk() == 8, "a very quiet measurement is still one");
    });
    all.emplace_back ([]
    {
        Setting set;
        set.lostMs = 6.0;                      // the recording has a gap that nobody has noticed
        auto r = run (set);
        const auto a = analyze (r.rec, kFs, r.seq, 6.0, nullptr, true);
        tell ("6 ms of the recording are lost", r, &a);
        check (r.ended && ! a.error.empty() && a.error.find ("밀렸어요") != std::string::npos, "a gap between two poses is not taken for the clock of the recorder");
    });
    for (auto& t : all) t.join();
    std::printf ("%s\n", failures == 0 ? "ALL TESTS PASSED" : "SOME TESTS FAILED");
    return failures == 0 ? 0 : 1;
}
