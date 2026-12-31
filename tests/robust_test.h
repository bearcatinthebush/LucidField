// Damaged files, several programs at the same moment, a host that writes its numbers with a comma (the audit of 2027-01-01).
// Nothing of this PC is touched: every file lies in a folder of its own below %TEMP%. Included by processor_test.cpp
#pragma once
#include "ClosedLoop.h"
#include "DynamicConvolver.h"
#include "EarProfiles.h"
#include "HeadTrackBridge.h"
#include "ListeningHabits.h"
#include "Measure.h"
#include "MicCalibration.h"
#include "XtcDesign.h"
#include "../tools/LoopbackTask.h"
#include <clocale>
#include <chrono>
#include <functional>
#include <map>
#include <random>
#include <thread>

namespace robusttest
{
namespace fs = std::filesystem;
using Check = void (*) (bool, const char*);
const float kNoNumber = std::numeric_limits<float>::quiet_NaN();

struct Folder
{
    fs::path dir;
    explicit Folder (const char* what)
    {
        std::error_code ec;
        dir = fs::temp_directory_path (ec) / ("LucidField-" + std::string (what) + "-" + std::to_string (GetCurrentProcessId()) + "-" + std::to_string (GetTickCount64()));
        fs::create_directories (dir, ec);
    }
    ~Folder() { std::error_code ec; fs::remove_all (dir, ec); }
    std::string operator() (const std::string& name) const { return (dir / name).u8string(); }
};

inline std::string bytesOf (const std::string& path)
{
    std::ifstream i (fs::u8path (path), std::ios::binary);
    return { std::istreambuf_iterator<char> (i), std::istreambuf_iterator<char>() };
}
inline void write (const std::string& path, const std::string& bytes)
{
    std::ofstream o (fs::u8path (path), std::ios::binary | std::ios::trunc);
    o.write (bytes.data(), (std::streamsize) bytes.size());
}
template <class T> std::string with (std::string bytes, size_t at, T v) { std::memcpy (bytes.data() + at, &v, sizeof (v)); return bytes; }

// The host's language: numbers with a comma
struct CommaCountry
{
    std::locale was;
    std::string wasC;
    bool there = false;
    CommaCountry()
    {
        wasC = std::setlocale (LC_ALL, nullptr);
        for (const char* loc : { "de-DE", "fr-FR", "de_DE.UTF-8" })
        {
            try
            {
                was = std::locale::global (std::locale (loc));
                if (std::string ("1,5") == [] { char t[8]; std::snprintf (t, sizeof (t), "%.1f", 1.5); return std::string (t); }())
                {
                    there = true;
                    break;
                }
                std::locale::global (was);
            }
            catch (const std::exception&) {}
        }
    }
    ~CommaCountry() { std::locale::global (was); std::setlocale (LC_ALL, wasC.c_str()); }
};

//------------------------------------------------------------------------------
inline void sharedMap (Check check)
{
    using namespace xtc::ht;
    using Map = HeadTrackSharedMap;
    const Folder folder ("map");
    const auto path = folder ("map.bin");

    // An event of this name: the lock cannot be made, as for a program with fewer rights than the one that made it
    {
        Map w, r, late;
        ControlBlock c {}, seen {};
        c.enabled = 1; c.zeroCx = 0.31f;
        const bool first = w.open (path, true) && w.writeControl (c);
        const HANDLE other = CreateEventW (nullptr, TRUE, FALSE, Map::LockName (Map::lockIdOf (path)).text);
        c.zeroCx = 0.9f;
        const bool refused = ! w.writeControl (c) && ! late.open (path, true);
        const bool same = r.open (path, false) && r.readControl (seen) && seen.zeroCx == 0.31f;
        CloseHandle (other);
        const bool again = w.writeControl (c) && r.readControl (seen) && seen.zeroCx == 0.9f;
        check (first && refused && same && again, "shared memory: nobody writes without having the lock");
    }
    // Being written at this moment, or by somebody who died over it: the reader's copy stays as it was
    {
        Map w, r;
        ControlBlock c {}; PoseBlock p {};
        c.zeroCx = 0.31f; p.xCm = 3.0f;
        const auto picture = std::make_unique<PreviewBlock>(), mine = std::make_unique<PreviewBlock>();
        picture->width = 640; picture->height = 360;
        bool ok = w.open (path, true) && w.writeControl (c) && w.writePose (p) && w.writePreview (*picture) && r.open (path, false);
        {
            auto bytes = bytesOf (path);
            auto* all = reinterpret_cast<SharedLayout*> (bytes.data());
            all->control.seq |= 1u; all->control.zeroCx = 0.77f;
            all->pose.seq    |= 1u; all->pose.xCm = 77.0f;
            all->preview.seq |= 1u; all->preview.width = 77;
            write (folder ("half.bin"), bytes);
        }
        Map half;
        ok = ok && half.open (folder ("half.bin"), false);
        ControlBlock myControl {}; PoseBlock myPose {};
        myControl.zeroCx = 0.123f; myPose.xCm = 1.23f; mine->width = 12;
        uint64_t seq = 0;
        const bool untouched = ! half.readControl (myControl) && myControl.zeroCx == 0.123f && ! half.readPose (myPose) && myPose.xCm == 1.23f
                            && ! half.readPreview (*mine, seq) && mine->width == 12 && seq == 0;
        const bool whole = r.readControl (myControl) && myControl.zeroCx == 0.31f && r.readPose (myPose) && myPose.xCm == 3.0f && r.readPreview (*mine, seq) && mine->width == 640;
        check (ok && untouched && whole, "shared memory: a half-written block does not reach the reader");
    }
    // The plugin and the tracker open a new file at the same moment: what the first one wrote there stays
    {
        int kept = 0;
        constexpr int rounds = 80;
        for (int i = 0; i < rounds; ++i)
        {
            const auto fresh = folder ("new" + std::to_string (i) + ".bin");
            std::atomic<int> here { 0 };
            const auto together = [&here] { here.fetch_add (1); while (here.load() < 3) std::this_thread::yield(); };
            std::thread a ([&] { Map m; ControlBlock c {}; c.enabled = 1; c.recenterToken = 77; together(); if (m.open (fresh, true)) m.writeControl (c); });
            std::thread b ([&] { Map m; together(); m.open (fresh, true); });
            std::thread d ([&] { Map m; PoseBlock p {}; p.xCm = 3.5f; together(); if (m.open (fresh, true)) m.writePose (p); });
            a.join(); b.join(); d.join();
            {
                Map r; ControlBlock c {}; PoseBlock p {};
                kept += r.open (fresh, false) && r.readControl (c) && c.recenterToken == 77u && r.readPose (p) && p.xCm == 3.5f ? 1 : 0;
            }
            std::error_code ec;
            fs::remove (fs::u8path (fresh), ec);
        }
        std::printf ("[shared memory] opened by three at once: %d of %d times nothing was lost\n", kept, rounds);
        check (kept == rounds, "shared memory: two that open a new file at once do not wipe it");
    }
    // The picture of the zero
    {
        std::vector<float> picture (48 * 36), back (48 * 36, 0.5f);
        for (size_t i = 0; i < picture.size(); ++i) picture[i] = (float) i * 0.001f;
        RefFaceSize size, got;
        size.shape = 1.2f; size.edges = 0.9f;
        const auto file = folder ("zero.bin");
        bool ok = saveRefTemplateFile (picture.data(), picture.size(), file, size) && loadRefTemplateFile (back.data(), back.size(), file, &got)
               && back == picture && std::abs (got.shape - 1.2f) < 1.0e-6f && std::abs (got.edges - 0.9f) < 1.0e-6f;
        const auto good = bytesOf (file);
        const auto refused = [&] (const std::string& bytes)
        {
            write (file, bytes);
            std::fill (back.begin(), back.end(), 0.5f);
            got.shape = 0.123f;
            return ! loadRefTemplateFile (back.data(), back.size(), file, &got) && std::all_of (back.begin(), back.end(), [] (float v) { return v == 0.5f; }) && got.shape == 0.123f;
        };
        const bool broken = refused (with (good, 8 + 4 * 1000, kNoNumber)) && refused (good.substr (0, 8 + 4 * 1000)) && refused (good.substr (0, 6)) && refused ({}) && refused (with (good, 4, 0xFFFFFFFFu));
        write (file, good.substr (0, 8 + 4 * picture.size()));                          // the first versions wrote nothing but the picture
        const bool older = loadRefTemplateFile (back.data(), back.size(), file, &got) && back == picture && got.shape == RefFaceSize().shape;
        check (ok && broken && older, "picture of the zero: a damaged one changes nothing, the one of an older version is read");
    }
}

//------------------------------------------------------------------------------
// Everything an ear file gives to the filters
inline bool believable (const xtc::MeasuredSet& m)
{
    const auto real = [] (const auto& v) { return std::all_of (v.begin(), v.end(), [] (float x) { return std::isfinite (x); }); };
    const auto reals = [] (const std::vector<xtc::cd>& v) { return std::all_of (v.begin(), v.end(), [] (const xtc::cd& x) { return std::isfinite (x.real()) && std::isfinite (x.imag()); }); };
    bool ok = std::isfinite (m.poseHalfAngleDeg) && std::isfinite (m.poseDistCm) && std::isfinite (m.autoHalfAngleDeg) && std::isfinite (m.autoDistCm)
           && std::isfinite (m.frontItdUs) && std::isfinite (m.cachedFineBinHz) && m.gridFs >= 8000.0 && m.cachedFineHL.size() == m.cachedFineHR.size() && reals (m.cachedFineHL) && reals (m.cachedFineHR);
    for (const auto& s : m.subjects)
    {
        ok = ok && std::isfinite (s.priority) && std::isfinite (s.radiusM) && real (s.xLogMag) && real (s.xPhase) && real (s.yLogMag) && real (s.yPhase);
        for (const auto* part : { &s.logMag, &s.phase }) for (const auto& v : *part) ok = ok && real (v);
    }
    for (const auto* part : { &m.front, &m.longFront }) for (const auto& f : *part) for (const auto& h : f.h) ok = ok && real (h);
    for (const auto& c : m.cachedPoses)
        ok = ok && std::isfinite (c.xCm) && std::isfinite (c.yCm) && std::isfinite (c.zCm) && std::isfinite (c.yawDeg) && c.binHz > 0.0 && c.hL.size() == c.hR.size() && reals (c.hL) && reals (c.hR);
    ok = ok && reals (m.closedLoopResidual.deltaL) && reals (m.closedLoopResidual.deltaR);
    for (const auto& r : m.roomEqPoses) ok = ok && std::isfinite (r.xCm) && std::isfinite (r.validLoHz) && real (r.midErrDb) && real (r.stereoErrDb);
    return ok;
}

inline void earFiles (Check check)
{
    using namespace xtc;
    const Folder folder ("ears");
    const auto path = folder ("ears.xtch");

    meas::RawFile raw;
    raw.version = 2; raw.fs = 48000; raw.taps = 256; raw.longTaps = 1024;
    raw.poseHalfAngleDeg = 25.9; raw.poseDistCm = 200.0; raw.hasPoseGeometry = true;
    for (const char* name : { "MyEars-1", "MyEars-5" })
    {
        meas::RawSubject s;
        s.name = name; s.az = { 25.9f, -25.9f };
        s.l.assign (2, std::vector<float> (raw.taps, 0.0f)); s.r = s.l;
        s.l[0][32] = 1.0f; s.r[0][44] = 0.65f; s.r[1][32] = 1.0f; s.l[1][44] = 0.65f;
        raw.subjects.push_back (s);
        FrontResponses f;
        for (auto& h : f.h) h.assign (raw.longTaps, 0.0f);
        f.h[0][32] = f.h[3][32] = 1.0f; f.h[1][44] = f.h[2][44] = 0.65f;
        raw.longFront.push_back (f);
    }
    CachedPoseSpectrum pose;
    pose.kind = 5u; pose.xCm = 15.0f; pose.truePose = true; pose.binHz = 48000.0 / 1024.0;
    pose.hL.assign (513, cd (0.8, 0.1)); pose.hR = pose.hL;
    raw.cachedPoses.push_back (pose);
    raw.closedLoop.valid = true; raw.closedLoop.binHz = 48000.0 / 256.0;
    raw.closedLoop.deltaL.assign (129, cd (1.01, 0.0)); raw.closedLoop.deltaR = raw.closedLoop.deltaL;

    const bool wrote = meas::writeXtch (path, raw);
    const std::string good = bytesOf (path);
    const size_t l = good.find ("XTCL"), f = good.find ("XTCF"), p = good.find ("XTPM"), g = good.find ("XTPG"), c = good.find ("XTCR");
    MeasuredSet whole;
    const bool reads = wrote && loadMeasuredSet (good.data(), good.size(), whole, true);
    const bool parts = reads && believable (whole) && whole.subjects.size() == 2 && whole.longFront.size() == 2 && ! whole.cachedFineHL.empty() && whole.cachedPoses.size() == 1
                    && whole.hasPoseGeometry && whole.closedLoopResidual.valid && l < f && f < p && p < g && g < c && c < good.size();
    check (parts, "ear file: the one for this test is whole");
    if (! parts) return;

    // What the head of the file says, and a value that is none, in the responses: nothing of it is used
    const size_t name = 24, prio = name + 8, nAz = prio + 4, az = nAz + 4, first = az + 4, long1 = l + 16 + 4 * 100;
    const auto refused = [&] (const std::string& bytes, bool alsoRaw = true)
    {
        MeasuredSet m = whole;
        write (path, bytes);
        meas::RawFile r;
        return ! loadMeasuredSet (bytes.data(), bytes.size(), m, true) && (m.subjects.empty() || m.subjects.size() == whole.subjects.size())      // empty or as before
            && m.subjects.empty() == m.front.empty() && (! alsoRaw || ! meas::readXtch (path, r));
    };
    const bool head = refused (with (good, 8, 100u)) && refused (with (good, 8, 2000000u)) && refused (with (good, 12, 8u), false) && refused (with (good, 12, 70000u))
                   && refused (with (good, 16, 0u), false) && refused (with (good, 16, 5000u)) && refused (with (good, nAz, 0x7FFFFFFFu)) && refused (with (good, nAz, 0xFFFFFFFFu))
                   && refused (with (good, nAz, 0u), false) && refused (with (good, 20, 300u)) && refused (good.substr (0, first + 700)) && refused (good.substr (0, 18)) && refused ({});
    bool values = true;
    for (const float v : { kNoNumber, std::numeric_limits<float>::infinity(), 3.0e30f })
        values = values && refused (with (good, first + 4 * 30, v)) && (v == 3.0e30f || (refused (with (good, prio, v)) && refused (with (good, az, v))));
    check (head && values, "ear file: refused when its head or its responses cannot be");

    // The parts behind them: the damaged one and what follows it are left out, and the filters are worked out anew from the responses
    const auto gives = [&] (const std::string& bytes) { MeasuredSet m; m.subjects.clear(); if (! loadMeasuredSet (bytes.data(), bytes.size(), m, true) || ! believable (m)) m.subjects.clear(); return m; };
    const auto noLong = gives (with (good, long1, kNoNumber)), noFit = gives (with (good, f + 24 + 4 * 11, kNoNumber)), noFitGrid = gives (with (good, f + 12, std::numeric_limits<double>::infinity())),
               noPose = gives (with (good, p + 16 + 16 + 4 + 12 + 4 * 21, kNoNumber)), poseNowhere = gives (with (good, p + 16 + 4, kNoNumber)), noLoop = gives (with (good, good.find ("XTCR") + 44 + 4 * 5, kNoNumber));
    const bool behind = noLong.subjects.size() == 2 && noLong.longFront.empty() && noLong.cachedFineHL.empty()
                     && noFit.subjects.size() == 2 && noFit.longFront.size() == 2 && noFit.cachedFineHL.empty() && noFit.cachedPoses.empty()
                     && noFitGrid.subjects.size() == 2 && noFitGrid.cachedFineHL.empty()
                     && noPose.subjects.size() == 2 && ! noPose.cachedFineHL.empty() && noPose.cachedPoses.empty() && poseNowhere.subjects.size() == 2 && poseNowhere.cachedPoses.empty()
                     && noLoop.subjects.size() == 2 && noLoop.cachedPoses.size() == 1 && ! noLoop.closedLoopResidual.valid;
    check (behind, "ear file: a damaged part behind the responses is left out");

    // Bytes changed at random, and files cut off anywhere: either refused or everything in it can be
    std::mt19937 rng (20270101u);
    int taken = 0, kept = 0;
    bool safe = true;
    for (int i = 0; i < 400; ++i)
    {
        std::string bytes = good;
        const int many = 1 + (int) (rng() % 6);
        for (int k = 0; k < many; ++k)
        {
            const size_t places[] = { rng() % 64, l + rng() % 20, f + rng() % 32, p + rng() % 48, g + rng() % 28, c + rng() % 48, rng() % good.size(), rng() % good.size() };
            bytes[places[rng() % 8]] = (char) (rng() & 255u);
        }
        if (i % 4 == 0) bytes.resize (rng() % good.size());
        MeasuredSet m;
        if (loadMeasuredSet (bytes.data(), bytes.size(), m, true)) { ++taken; safe = safe && believable (m); }
        meas::RawFile r;
        write (path, bytes);
        if (meas::readXtch (path, r))
        {
            ++kept;
            for (const auto& s : r.subjects) for (const auto* side : { &s.l, &s.r }) for (const auto& h : *side) for (const float v : h) safe = safe && std::isfinite (v);
            for (const auto& q : r.cachedPoses) for (const auto& v : q.hL) safe = safe && std::isfinite (v.real()) && std::isfinite (v.imag());
        }
    }
    std::printf ("[ear file] 400 damaged ones: %d still taken by the plugin, %d by the measuring part, all of them with possible values: %d\n", taken, kept, safe ? 1 : 0);
    check (safe && taken > 20 && kept > 20 && taken < 395, "ear file: whatever is damaged in it, only possible values come out");

    // A recording with values that are none
    std::vector<std::vector<float>> sound (2, std::vector<float> (1000, 0.25f)), back;
    sound[0][10] = kNoNumber; sound[1][20] = std::numeric_limits<float>::infinity(); sound[1][21] = -std::numeric_limits<float>::infinity();
    double rate = 0.0;
    const bool wav = meas::writeWav (folder ("a.wav"), 48000.0, sound) && meas::readWav (folder ("a.wav"), rate, back) && rate == 48000.0 && back.size() == 2 && back[0].size() == 1000
                  && back[0][10] == 0.0f && back[1][20] == 0.0f && back[1][21] == 0.0f && back[0][9] == 0.25f && back[1][999] == 0.25f;
    check (wav, "recording: a value that is none becomes silence");

    // All-zero HRIR and null/tiny buffer: zero NaNs in logMag/phase, no UB on null input
    {
        meas::RawFile zeroRaw;
        zeroRaw.version = 2; zeroRaw.fs = 48000; zeroRaw.taps = 256;
        meas::RawSubject zs;
        zs.name = "MyEars-1"; zs.az = { 25.9f, -25.9f };
        zs.l.assign (2, std::vector<float> (256, 0.0f)); zs.r = zs.l;
        zeroRaw.subjects.push_back (zs);
        const auto zeroPath = folder ("zero_hrir.xtch");
        MeasuredSet zm;
        const bool wroteZero = meas::writeXtch (zeroPath, zeroRaw);
        const auto zBytes = bytesOf (zeroPath);
        const bool zeroLoaded = wroteZero && loadMeasuredSet (zBytes.data(), zBytes.size(), zm, true) && believable (zm);
        const bool nullRefused = ! loadMeasuredSet (nullptr, 100, zm, true) && ! loadMeasuredSet (good.data(), 10, zm, true);
        check (zeroLoaded && nullRefused, "ear file: all-zero HRIR stays finite and null/short buffers are refused safely");
    }
}

//------------------------------------------------------------------------------
inline void fitCache (Check check)
{
    using namespace xtc;
    const Folder folder ("cache");
    const auto path = folder ("fit.bin");
    const FitCacheKey a { 11, 12 }, b { 21, 22 }, c { 31, 32 };
    const auto fitOf = [] (float v) { PooledFit f; f.binHz = 2.5; f.hL.assign (300, cd (v, -0.25)); f.hR.assign (300, cd (0.125, v)); return f; };
    const auto is = [&] (const FitCacheKey& k, float v) { PooledFit f; return loadFitCache (path, k, f) && f.binHz == 2.5 && f.hL.size() == 300 && f.hR.size() == 300 && f.hL[299] == cd (v, -0.25) && f.hR[0] == cd (0.125, v); };
    storeFitCache (path, a, fitOf (0.5f));
    storeFitCache (path, b, fitOf (0.75f));
    const std::string good = bytesOf (path);
    const bool both = is (a, 0.5f) && is (b, 0.75f) && good.size() == 12 + 2 * (32 + 300 * 16) + 8;

    bool noticed = true;
    std::mt19937 rng (7);
    for (int i = 0; i < 60; ++i)
    {
        std::string bytes = good;
        const size_t at = i < 12 ? (size_t) i : i < 20 ? good.size() - (size_t) (i - 11) : rng() % good.size();
        bytes[at] = (char) (bytes[at] ^ (1 << (rng() % 8)));
        write (path, bytes);
        noticed = noticed && ! is (a, 0.5f) && ! is (b, 0.75f);
    }
    write (path, good.substr (0, good.size() - 100));
    noticed = noticed && ! is (a, 0.5f) && ! is (b, 0.75f);
    storeFitCache (path, c, fitOf (0.25f));                                    // over a damaged one: a new file
    const bool renewed = is (c, 0.25f) && ! is (a, 0.5f);

    std::string older = with (good.substr (0, good.size() - 8), 4, 2u);        // version 1.6 to 1.18: the same without the sum
    write (path, older);
    const bool reads = is (a, 0.5f) && is (b, 0.75f);
    write (path, with (older, 12 + 32 + 4 * 700, kNoNumber));
    const bool one = ! is (a, 0.5f) && is (b, 0.75f);
    write (path, older);
    storeFitCache (path, c, fitOf (0.25f));
    const bool taken = is (a, 0.5f) && is (b, 0.75f) && is (c, 0.25f) && bytesOf (path)[4] == 3;
    check (both && noticed && renewed && reads && one && taken, "kept filters: one wrong bit is noticed, the file of an older version is taken over");
}

//------------------------------------------------------------------------------
// The low bass is played by one convolver of two in the old bank and by two of three in the new one: together always once
inline void bankChange (Check check)
{
    using namespace xtc::dyn;
    static constexpr int kLat = 384, kBlock = 256;
    const auto spike = [] (float gain) { std::vector<PoseFilterTapSet> v (1); v[0].kind = kPoseCenter; v[0].hd.assign (1024, 0.0f); v[0].hd[kLat] = gain; v[0].hdR = v[0].hd; return v; };
    struct Three
    {
        std::unique_ptr<DynamicSideConvolver> part[3] { std::make_unique<DynamicSideConvolver>(), std::make_unique<DynamicSideConvolver>(), std::make_unique<DynamicSideConvolver>() };
        std::atomic<uint64_t> commits { 0 };
        std::vector<float> in = std::vector<float> (kBlock, 1.0f);
        std::vector<float> out[3][2];
        Three() { for (auto& p : part) p->prepare (48000.0); for (auto& o : out) for (auto& s : o) s.assign (kBlock, 0.0f); }
        // The new banks of all three, made known at once
        void commit (const std::vector<PoseFilterTapSet>& a, const std::vector<PoseFilterTapSet>& b, const std::vector<PoseFilterTapSet>& c)
        {
            const int i = part[0]->stagePoseBank (a, nullptr, kLat, -1, true), j = part[1]->stagePoseBank (b, part[0].get(), kLat, i, true), k = part[2]->stagePoseBank (c, part[0].get(), kLat, i, true);
            commits.fetch_add (1);
            part[0]->commitStagedBank (i); part[1]->commitStagedBank (j); part[2]->commitStagedBank (k);
            commits.fetch_add (1);
        }
        void two (uint64_t onlyCommit) { for (auto& s : out[2]) std::fill (s.begin(), s.end(), 0.0f);
                                         part[0]->processPair (in.data(), out[0][0].data(), out[0][1].data(), *part[1], out[1][0].data(), out[1][1].data(), kBlock, &commits, onlyCommit); }
        void three() { part[0]->processTriple (in.data(), out[0][0].data(), out[0][1].data(), *part[1], out[1][0].data(), out[1][1].data(), *part[2], out[2][0].data(), out[2][1].data(), kBlock, &commits); }
        float farthestFromOne() const
        {
            float worst = 0.0f;
            for (size_t side = 0; side < 2; ++side)
                for (size_t i = 0; i < (size_t) kBlock; ++i)
                    worst = std::max (worst, std::abs (out[0][side][i] + out[1][side][i] + out[2][side][i] - 1.0f));
            return worst;
        }
    };
    // As in the Equalizer APO editor: two play the kept filter, the third has a bank of nothing; then the finished design comes
    float worst = 0.0f, unchanged = 0.0f, after = 0.0f, silentThird = 0.0f;
    for (int turn = 0; turn < 8; ++turn)                                       // the new banks at every place between two changes (512 samples)
    {
        const auto t = std::make_unique<Three>();
        t->commit (spike (0.5f), spike (0.5f), spike (0.0f));
        for (auto& p : t->part) p->reset();
        const uint64_t chosen = t->commits.load();
        for (int i = 0; i < 24 + turn; ++i) t->two (chosen);
        worst = std::max (worst, t->farthestFromOne());
        t->commit (spike (0.5f), spike (0.2f), spike (0.3f));
        // Chosen before the commit: the pair may not take the new banks, their low bass is in the third
        for (int i = 0; i < 8; ++i) { t->two (chosen); unchanged = std::max (unchanged, t->farthestFromOne()); }
        for (int i = 0; i < 24; ++i) { t->three(); after = std::max (after, t->farthestFromOne()); }
        silentThird = std::max (silentThird, std::abs (t->out[2][0][kBlock - 1] - 0.3f));
    }
    std::printf ("[filter change] sum of the parts, farthest from 1: before %.5f, held back %.5f, during and after the change %.5f\n", worst, unchanged, after);
    check (worst < 1.0e-3f && unchanged < 1.0e-3f && after < 1.0e-3f && silentThird < 1.0e-3f, "filter change: the low bass is never there twice nor missing");

    // Multi-threaded concurrent commit race: audio thread runs processTriple + snapWeightsToTarget(false) + clearSignalHistory(false)
    // while another thread commits banks whose three parts always sum to 1.0 (verifies atomic pinCommitTogether)
    {
        const auto t = std::make_unique<Three>();
        t->commit (spike (0.5f), spike (0.5f), spike (0.0f));
        for (auto& p : t->part) p->reset();
        for (int i = 0; i < 16; ++i) t->three();
        std::atomic<bool> stop { false };
        std::thread writer ([&]
        {
            for (int n = 0; ! stop.load(); ++n)
            {
                const float c = (n & 1) ? 0.35f : 0.0f;
                t->commit (spike (0.5f), spike (0.5f - c), spike (c));
                std::this_thread::yield();
            }
        });
        float raceWorst = 0.0f;
        for (int i = 0; i < 600; ++i)
        {
            if (i % 97 == 0)
                for (auto& p : t->part) p->snapWeightsToTarget (false);
            t->three();
            raceWorst = std::max (raceWorst, t->farthestFromOne());
        }
        stop.store (true);
        writer.join();
        // Verify clearSignalHistory(false) does not swap curAudioBank mid-commit when pinned to an older commit
        const auto t2 = std::make_unique<Three>();
        t2->commit (spike (0.5f), spike (0.5f), spike (0.0f));
        for (auto& p : t2->part) p->reset();
        const uint64_t pinned = t2->commits.load();
        for (int i = 0; i < 16; ++i) t2->two (pinned);
        t2->commit (spike (0.25f), spike (0.25f), spike (0.5f));
        for (auto& p : t2->part) p->clearSignalHistory (false);
        for (int i = 0; i < 16; ++i) t2->two (pinned);
        const float heldAfterClear = t2->farthestFromOne();
        std::printf ("[filter change] concurrent race farthest from 1: %.5f, held after clearSignalHistory(false): %.5f\n",
                     raceWorst, heldAfterClear);
        check (raceWorst < 1.0e-3f && heldAfterClear < 1.0e-3f, "filter change: concurrent triple commits stay atomic and clearSignalHistory(false) never swaps banks");
    }
}

inline void cliAndCancel (Check check)
{
    // LoopbackTask CLI parsing & glitch floor clamp
    {
        const auto h1 = LoopbackTask::from ({ "--help" });
        const auto h2 = LoopbackTask::from ({ "-h" });
        const auto h3 = LoopbackTask::from ({ "/?" });
        const auto u1 = LoopbackTask::from ({ "--bogus" });
        const auto u2 = LoopbackTask::from ({ "-20", "-30" });
        const auto m1 = LoopbackTask::from ({ "--monitor", "15" });
        const auto g0 = LoopbackTask::from ({ "--glitch" });
        const auto g1 = LoopbackTask::from ({ "--glitch", "0.5" });
        const auto b1 = LoopbackTask::from ({ "--cold", "-100" });
        const auto b2 = LoopbackTask::from ({ "5" });
        const bool ok = h1.what == LoopbackTask::What::usage && h2.what == LoopbackTask::What::usage && h3.what == LoopbackTask::What::usage
                     && u1.what == LoopbackTask::What::unknown && u1.word == "--bogus" && u2.what == LoopbackTask::What::unknown
                     && m1.what == LoopbackTask::What::monitor && m1.seconds == 15.0
                     && g0.what == LoopbackTask::What::glitch && g0.seconds == 10.0
                     && g1.what == LoopbackTask::What::glitch && g1.seconds == 1.0
                     && b1.what == LoopbackTask::What::bursts && b1.cold && b1.levelDb == -60.0
                     && b2.what == LoopbackTask::What::bursts && ! b2.cold && b2.levelDb == -3.0;
        check (ok, "loopback_check CLI: help, unknown flags, clamps and --glitch minimum duration");
    }

    // Immediate &cancel short-circuit in closed-loop, live-verify, and continuous-scan detectors
    {
        std::vector<std::vector<float>> bigRec (2, std::vector<float> (48000 * 50, 0.01f));
        const std::atomic<bool> cancelled { true };
        const auto t0 = std::chrono::steady_clock::now();
        const bool r1 = xtc::closedloop::isClosedLoopRecording (bigRec, 48000.0, {}, &cancelled);
        const bool r2 = xtc::closedloop::isLiveVerifyRecording (bigRec, 48000.0, {}, &cancelled);
        const bool r3 = xtc::meas::isContinuousScanRecording (bigRec, 48000.0, {}, &cancelled);
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds> (std::chrono::steady_clock::now() - t0).count();
        std::printf ("[cancel] detectors returned in %lld ms with cancel=true\n", (long long) ms);
        check (! r1 && ! r2 && ! r3 && ms < 50, "recording detectors: pre-cancelled call exits immediately without FFT work");
    }
}

//------------------------------------------------------------------------------
inline void habitsAndNumbers (Check check)
{
    using xtc::habits::ListeningHabits;
    ListeningHabits h;
    std::mt19937 rng (3);
    for (int i = 0; i < 200000; ++i)
        h.recordSecond (-9.87f + 0.001f * (float) (rng() % 2000), 1.0f, 3.21f + 0.001f * (float) (rng() % 4000), (rng() & 7u) == 0);
    const auto same = [] (const ListeningHabits& a, const ListeningHabits& b)
    {
        const auto alike = [] (double x, double y) { return std::abs (x - y) <= 1.0e-13 * std::max (std::abs (x), 1.0); };
        return a.totalSec == b.totalSec && a.sweetSec == b.sweetSec && a.reclineSec == b.reclineSec && a.deskSec == b.deskSec && a.guardActiveSec == b.guardActiveSec
            && alike (a.sumXCm, b.sumXCm) && alike (a.sumYCm, b.sumYCm) && alike (a.sumZCm, b.sumZCm);
    };
    ListeningHabits here, there, twice = h;
    const bool plain = ListeningHabits::parse (h.serialize(), here) && same (h, here);
    twice.add (h);
    const bool added = twice.totalSec == 2 * h.totalSec && std::abs (twice.meanXCm() - h.meanXCm()) < 1.0e-5f;

    // What cannot be is put right: more seconds in one place than there were at all, sums beyond every place that counts
    ListeningHabits odd;
    const bool read = ListeningHabits::parse ("version=2\ntotal_sec=100\nsweet_sec=90\nrecline_sec=90\ndesk_sec=5000000000\nguard_active_sec=101\nsum_x_cm=1e300\nsum_y_cm=nan\nsum_z_cm=-inf\n", odd);
    const bool possible = read && odd.sweetSec + odd.reclineSec + odd.deskSec <= odd.totalSec && odd.guardActiveSec <= odd.totalSec && std::abs (odd.meanXCm()) <= 35.0f
                       && odd.meanYCm() == 0.0f && std::isfinite (odd.meanZCm()) && ! ListeningHabits::parse ("total_sec=5\n", odd) && ! ListeningHabits::parse ("", odd);

    std::string cal = "* a microphone with phase\n", turned = cal;
    for (int i = 0; i <= 60; ++i)
    {
        const double f = 20.0 * std::pow (1000.0, i / 60.0), db = 1.5 * std::sin (0.21 * i), ph = -0.004 * f + 20.0 * std::sin (0.13 * i);
        char t[96];
        std::snprintf (t, sizeof (t), "%.3f\t%+.4f\t%.4f\n", f, db, ph);            cal += t;
        std::snprintf (t, sizeof (t), "%.3f\t%+.4f\t%.4f\n", f, db, ph + 1080.0);   turned += t;
    }
    bool comma = false, commaRan = false;
    {
        const CommaCountry abroad;
        commaRan = abroad.there;
        xtc::miccal::MicCalCurve m;
        comma = ListeningHabits::parse (h.serialize(), there) && same (h, there) && h.serialize().find (',') == std::string::npos
             && m.parseFromText (cal, "a.cal") && m.hasPhase && m.freqHz.size() == 61 && std::abs (m.magDb[7] - 1.4924) < 1.0e-3 && std::abs (m.freqHz[60] - 20000.0) < 1.0;
    }
    check (plain && added && possible, "listening habits: written and read without loss, impossible numbers put right");
    if (! (comma && commaRan)) std::printf ("[numbers] the country with a comma: there %d, read %d\n", commaRan ? 1 : 0, comma ? 1 : 0);
    check (comma && commaRan, "numbers: read and written the same where a comma stands before the decimals");

    // Three whole turns more in the file say the same. The faded edges of the phase must not notice them
    xtc::miccal::MicCalCurve one, three;
    std::vector<xtc::cd> x, y;
    double most = 0.0;
    const bool parsed = one.parseFromText (cal, "a.cal") && three.parseFromText (turned, "b.cal");
    one.buildInverseSpectrum (16384, 48000.0, x);
    three.buildInverseSpectrum (16384, 48000.0, y);
    for (size_t k = 0; k < x.size(); ++k) most = std::max (most, std::abs (x[k] - y[k]));
    std::printf ("[microphone] phase given three turns later: the correction differs by %.1e at most\n", most);
    check (parsed && most < 1.0e-6, "microphone: whole turns in the phase of its file change nothing");
}

// The list of the profiles: held by another program, damaged, gone, from a later version. Nobody's measurement gets lost by it
inline void profileList (Check check)
{
    namespace pro = xtc::profiles;
    const Folder dir ("profiles");
    const std::string sig = dir.dir.u8string(), ears = dir ("my-ears.xtch"), index = dir ("profiles/index.txt"), usual = pro::defaultProfileNameUtf8();
    const auto of = [&] (const std::string& id) { return bytesOf (dir ("profiles/" + id + "/ears.xtch")); };
    const auto files = [&]
    {
        std::map<std::string, std::string> all;
        for (const auto& e : fs::recursive_directory_iterator (dir.dir))
            if (e.is_regular_file()) all[e.path().u8string()] = bytesOf (e.path().u8string());
        return all;
    };
    const auto shut = [] (const std::string& path) { return CreateFileW (fs::u8path (path).c_str(), GENERIC_READ, 0, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr); };
    const auto whole = [&] { auto how = pro::IndexFile::none; pro::loadIndex (sig, &how); return how == pro::IndexFile::whole; };
    const auto nameOf = [] (const pro::ProfileStoreState& s, const std::string& id) { const auto* p = s.find (id); return p != nullptr ? p->name : std::string ("(gone)"); };
    pro::ProfileHeadTrack h;
    bool picture = false;
    std::string second, none;

    // One listener, then a second one, whose measurement is in use
    write (ears, "FIRST");
    const auto one = pro::ensureInitialized (sig, ears);
    const bool first = one.list.size() == 1 && one.activeId == "default" && nameOf (one, "default") == usual && of ("default") == "FIRST" && whole();
    const bool made = pro::createProfileFromActive (sig, ears, "Second", second);
    write (ears, "SECOND");
    check (first && made && pro::syncActiveProfile (sig, ears) && of ("default") == "FIRST" && of (second) == "SECOND" && whole(), "profiles: the first measurement gets a profile by itself, the second one its own");

    auto was = files();
    HANDLE held = shut (index);
    const bool refused = pro::ensureInitialized (sig, ears).list.empty() && ! pro::createProfileFromActive (sig, ears, "Third", none, false)
                      && ! pro::syncActiveProfile (sig, ears) && ! pro::activateProfile (sig, ears, "default", h, picture);
    CloseHandle (held);
    const bool untouched = files() == was;
    if (! (refused && untouched)) std::printf ("[profiles] list held by another program: refused %d, untouched %d\n", refused ? 1 : 0, untouched ? 1 : 0);
    check (held != INVALID_HANDLE_VALUE && refused && untouched && pro::ensureInitialized (sig, ears).list.size() == 2, "profiles: a list that another program holds is left alone, and so is every profile");

    // Damaged in many ways: made anew from the folders, with the names that are left
    const std::string good = bytesOf (index), cut = good.substr (0, good.rfind ("profile=") + 14);
    struct Damage { const char* what; std::string bytes; bool gone, nameLeft, activeLeft; };
    int right = 0;
    const std::vector<Damage> all { { "zeros", std::string (good.size(), '\0'), false, false, false }, { "empty", "", false, false, false }, { "gone", "", true, false, false },
                                    { "cut off", cut, false, false, true }, { "saved by an editor", "\xEF\xBB\xBF" + good, false, true, true } };
    for (const auto& d : all)
    {
        write (index, d.bytes);
        if (d.gone) { std::error_code ec; fs::remove (fs::u8path (index), ec); }
        write (ears, d.activeLeft ? "SECOND, NEWER" : "SECOND");        // measured anew and not in the profile yet: the list still says whose it is
        const auto s = pro::ensureInitialized (sig, ears);
        const bool ok = s.list.size() == 2 && s.activeId == second && nameOf (s, "default") == usual && nameOf (s, second) == (d.nameLeft ? "Second" : usual + " 2")
                     && of ("default") == "FIRST" && of (second) == "SECOND" && whole();
        if (! ok) std::printf ("[profiles] list %s: %d profiles, in use %s, first \"%s\", second \"%s\"\n", d.what, (int) s.list.size(), s.activeId.c_str(), of ("default").c_str(), of (second).c_str());
        right += ok ? 1 : 0;
    }
    check (right == (int) all.size(), "profiles: a damaged list is made anew from the folders, and everybody keeps their measurement");

    // It is not certain whose measurement is in use: one profile more, and nobody's is written over
    const std::string zeros (good.size(), '\0');
    write (index, zeros);
    write (ears, "THIRD");
    const auto three = pro::ensureInitialized (sig, ears);
    const bool stranger = three.list.size() == 3 && of (three.activeId) == "THIRD" && of ("default") == "FIRST" && of (second) == "SECOND" && whole();
    const bool backToTwo = pro::activateProfile (sig, ears, second, h, picture) && bytesOf (ears) == "SECOND" && pro::deleteInactiveProfile (sig, three.activeId);
    write (dir ("profiles/default/ears.xtch"), "SECOND");
    write (index, zeros);
    const auto alike = pro::ensureInitialized (sig, ears);
    const bool copies = alike.list.size() == 3 && alike.activeId != "default" && alike.activeId != second && of (alike.activeId) == "SECOND" && whole();
    check (stranger && backToTwo && copies, "profiles: a measurement that nobody can be told for gets a profile of its own");

    // That profile cannot be made: nothing is left of it, and the others stay
    write (xtc::ht::seatZeroFilePathUtf8 (sig), "x");
    write (index, zeros);
    write (ears, "FOURTH");
    was = files();
    held = shut (xtc::ht::seatZeroFilePathUtf8 (sig));
    const bool notMade = pro::ensureInitialized (sig, ears).list.empty();
    CloseHandle (held);
    check (held != INVALID_HANDLE_VALUE && notMade && files() == was, "profiles: a profile that cannot be made leaves nothing behind");

    // Nobody's measurement is in use: all are there to choose from, and nothing is stored before one is chosen
    std::error_code ec;
    fs::remove (fs::u8path (ears), ec);
    was = files();
    const auto choice = pro::ensureInitialized (sig, ears);
    const bool shown = choice.list.size() == 3 && choice.active() == nullptr && files() == was;
    check (shown && pro::activateProfile (sig, ears, second, h, picture) && bytesOf (ears) == "SECOND" && whole() && pro::loadIndex (sig).activeId == second, "profiles: without a list and without a measurement in use one can be chosen");

    // A later version's list is not for this one to change
    write (index, "version=2\n" + good.substr (good.find ('\n') + 1));
    was = files();
    const bool later = pro::ensureInitialized (sig, ears).list.empty() && ! pro::createProfileFromActive (sig, ears, "Fifth", none) && ! pro::syncActiveProfile (sig, ears);
    check (later && files() == was, "profiles: the list of a later version stays as it is");
}

inline void run (Check check)
{
    profileList (check);
    sharedMap (check);
    earFiles (check);
    fitCache (check);
    bankChange (check);
    cliAndCancel (check);
    habitsAndNumbers (check);
}
} // namespace robusttest
