// The measuring panel from its start button to the result, without a sound device, a recorder, a voice or a webcam.
// This file takes the place of Source/MeasureAudio.cpp: whatever the panel plays goes through the pretend room of
// pretend_room.h to a pretend recorder, as fast as the computer can.
#include "MeasureAudio.h"
#include "MeasurePanel.h"
#include "PluginProcessor.h"
#include "GuidedTake.h"
#include "pretend_room.h"

#include <windows.h>
#include <cstdio>

using ui::K;
using namespace xtc::meas;

//==============================================================================
namespace
{
std::atomic<bool> takeDone { false };                     // the poses are recorded, the computing begins
std::atomic<bool> holdClosing { false };                  // the closing step goes on until it is stopped
std::atomic<int>  closingSteps { 0 };
std::atomic<double> takeSec { 0.0 }, closingSec { 0.0 };  // how long the last ones would have taken with real loudspeakers
constexpr double kLate = 0.12;                            // television and air

float hiss()
{
    static uint32_t n = 1;
    n = n * 1664525u + 1013904223u;
    return (float) (((n >> 8) / 16777216.0 - 0.5) * 1.6e-4);
}

// n new samples of one loudspeaker, the kTaps - 1 before them in front, to both ears
void intoRoom (const std::array<std::vector<float>, 4>& room, int speaker, const float* x, int n, float* const ear[2])
{
    for (int e = 0; e < 2; ++e)
    {
        const auto& h = room[(size_t) (2 * speaker + e)];
        for (int t = 0; t < kTaps; ++t)
        {
            const float g = h[(size_t) t];
            const float* q = x + (kTaps - 1 - t);
            float* y = ear[e];
            for (int i = 0; i < n; ++i) y[i] += g * q[i];
        }
    }
}
}

namespace xtc::meas
{
std::vector<Device> listDevices (bool) { return {}; }
std::string findDeviceName (bool, const std::string&) { return "Pretend recorder"; }
std::string findUsbRecorder() { return "Pretend recorder"; }
void applyKeepAliveOutsideSweeps (const Sequence&, double, std::vector<float>&, std::vector<float>&) {}
int  makeVoicePrompts (const std::string&, double, int, std::string&, Protocol, bool) { return 0; }
void ensureParentAclInheritance (const std::string&, bool) {}
bool moveFileOver (const std::string& from, const std::string& to)
{
    return MoveFileExW (std::filesystem::u8path (from).c_str(), std::filesystem::u8path (to).c_str(), MOVEFILE_REPLACE_EXISTING) != 0;
}
bool playStereoAudition (const std::string&, const std::atomic<bool>*, const std::function<void (int)>&, std::string&) { return false; }
bool playStereoStream (const std::string&, const std::atomic<bool>*, const std::function<bool (float*, float*, int, double)>&, std::string&) { return false; }
bool verifySystemLoopback (const std::string&, LoopbackReport&, const std::atomic<bool>*) { return false; }
bool playAndRecord (const std::string&, const std::string&, const Sequence&, const Prompts*, std::vector<std::vector<float>>*, double*, std::string& error,
                    const std::function<void (double)>&, const std::atomic<bool>*) { error = "not in this test"; return false; }

bool playGuidedAndRecord (const std::string&, const std::string&, const Sequence& s, const Prompts* prompts, bool webcam,
                          const std::function<GuidedPoseSample()>& readPose, const std::function<void (int)>& onZoneLock, GuidedScheduleOut& outSchedule,
                          std::vector<std::vector<float>>* rec, double* recFs, std::string& error,
                          const std::function<void (const GuidedProgress&)>& progress, const std::atomic<bool>* cancel)
{
    *recFs = kFs;
    rec->assign (2, {});
    GuidedSession session (s, prompts, kFs, kFs, webcam, readPose, onZoneLock, cancel);
    session.patient = true;
    std::vector<std::array<std::vector<float>, 4>> rooms;
    for (int k = 0; k < s.positions; ++k) rooms.push_back (roomAt (kTrue[s.positions == 2 ? 4 * k : k]));
    std::vector<float> device, chunk, spk[2] = { std::vector<float> (kTaps - 1, 0.0f), std::vector<float> (kTaps - 1, 0.0f) };
    for (auto& r : *rec)
        for (int i = 0; i < (int) (kLate * kFs); ++i) r.push_back (hiss());
    for (int tick = 0; tick < 100 * 600; ++tick)
    {
        if (cancel != nullptr && cancel->load()) { error = "측정을 멈췄어요."; return false; }
        const auto now = session.progress();
        if (progress) progress (now);
        takeSec = (double) tick * kTick / kFs;
        if (device.size() < (size_t) (2 * kTick)) device.resize ((size_t) (2 * kTick), 0.0f);
        float heard[2][kTick];
        for (auto& e : heard) for (float& v : e) v = hiss();
        for (int c = 0; c < 2; ++c)
        {
            spk[c].erase (spk[c].begin(), spk[c].end() - (kTaps - 1));
            float loud = 0.0f;
            for (int i = 0; i < kTick; ++i) spk[c].push_back (device[(size_t) (2 * i + c)]);
            for (const float v : spk[c]) loud = std::max (loud, std::abs (v));
            float* const ear[2] = { heard[0], heard[1] };
            if (loud > 1.0e-3f) intoRoom (rooms[(size_t) now.zoneIndex], c, spk[c].data(), kTick, ear);
        }
        device.erase (device.begin(), device.begin() + 2 * kTick);
        for (int e = 0; e < 2; ++e) (*rec)[(size_t) e].insert ((*rec)[(size_t) e].end(), heard[e], heard[e] + kTick);

        const uint64_t audible = session.rendered() > device.size() / 2 ? session.rendered() - device.size() / 2 : 0;
        if (! session.step (audible, rec)) break;
        const size_t keep = std::min<size_t> (9600, session.leadFrames()), have = device.size() / 2;
        if (have < keep)
        {
            chunk.resize (2 * (keep - have));
            session.render (chunk.data(), 2, keep - have);
            device.insert (device.end(), chunk.begin(), chunk.end());
        }
    }
    outSchedule = session.schedule();
    error = session.error;
    takeDone = true;
    return error.empty();
}

bool playCustomAndRecord (const std::string&, const std::string&, const std::function<bool (double, int, std::vector<std::vector<float>>&, std::string&)>& buildAudio,
                          std::vector<std::vector<float>>* rec, double* recFs, std::string& error,
                          const std::function<void (double)>& progress, const std::atomic<bool>* cancel)
{
    std::vector<std::vector<float>> out;
    if (! buildAudio (kFs, 2, out, error)) return false;
    ++closingSteps;
    closingSec = (double) out[0].size() / kFs;
    while (holdClosing && cancel != nullptr && ! cancel->load()) { if (progress) progress (3.0); Sleep (2); }
    if (cancel != nullptr && cancel->load()) { error = "측정을 멈췄어요."; return false; }
    const int n = (int) out[0].size(), late = (int) (kLate * kFs);
    *recFs = kFs;
    rec->assign (2, std::vector<float> ((size_t) (late + n + kTaps)));
    for (auto& r : *rec) for (float& v : r) v = hiss();
    const auto room = roomAt (kTrue[4]);
    for (int c = 0; c < 2; ++c)
    {
        std::vector<float> x ((size_t) (kTaps - 1), 0.0f);
        x.insert (x.end(), out[(size_t) c].begin(), out[(size_t) c].end());
        x.resize (x.size() + (size_t) kTaps, 0.0f);
        float* const ear[2] = { (*rec)[0].data() + late, (*rec)[1].data() + late };
        intoRoom (room, c, x.data(), n, ear);
    }
    return true;
}
} // namespace xtc::meas

//==============================================================================
int main()
{
    std::setvbuf (stdout, nullptr, _IONBF, 0);
    juce::ScopedJuceInitialiser_GUI init;
    int failed = 0;
    auto check = [&failed] (bool ok, const char* what) { std::printf ("  %s  %s\n", ok ? "ok  " : "FAIL", what); if (! ok) ++failed; };

    const auto tmp = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("lucidfield_panel_take");
    tmp.deleteRecursively();
    const auto ears = tmp.getChildFile ("config").getChildFile ("my-ears.xtch"), records = tmp.getChildFile ("records"), sig = tmp.getChildFile ("sig");
    for (const auto& d : { ears.getParentDirectory(), records, sig }) d.createDirectory();
    SetEnvironmentVariableW (L"CLEARXTC_MYEARS_FILE", ears.getFullPathName().toWideCharPointer());
    SetEnvironmentVariableW (L"CLEARXTC_RECORDS_DIR", records.getFullPathName().toWideCharPointer());
    SetEnvironmentVariableW (L"CLEARXTC_SIGNAL_DIR", sig.getFullPathName().toWideCharPointer());
    auto inUse = [&ears] { RawFile f; readXtch (ears.getFullPathName().toStdString(), f); return f; };
    auto newestTake = [&records]
    {
        auto d = records.findChildFiles (juce::File::findDirectories, false);
        d.sort();
        return d.isEmpty() ? juce::File() : d.getLast();
    };
    {
        ClearXtcProcessor proc;
        proc.prepareToPlay (48000.0, 480);
        MeasurePanel panel (proc);
        panel.setSize (980, 610);
        panel.pretendUsbRecorder (true);

        auto button = [&panel] (const char* text) -> juce::Button*
        {
            for (auto* c : panel.getChildren())
                if (auto* b = dynamic_cast<juce::Button*> (c))
                    if (b->isVisible() && b->getButtonText() == K (text)) return b;
            return nullptr;
        };
        auto press = [&] (const char* text)
        {
            auto* b = button (text);
            if (b == nullptr || ! b->isEnabled() || b->onClick == nullptr) { std::printf ("  FAIL  no button \"%s\"\n", text); ++failed; return; }
            b->onClick();
        };
        auto until = [] (const std::function<bool()>& there, double sec)
        {
            const auto t0 = juce::Time::getMillisecondCounterHiRes();
            while (! there())
            {
                if (juce::Time::getMillisecondCounterHiRes() - t0 > 1000.0 * sec) return false;
                juce::Thread::sleep (2);
            }
            return true;
        };
        auto seconds = [t0 = juce::Time::getMillisecondCounterHiRes()] () mutable
        {
            const auto now = juce::Time::getMillisecondCounterHiRes();
            return 0.001 * (now - std::exchange (t0, now));
        };
        auto start = [&] { takeDone = false; closingSteps = 0; press ("시작"); };
        auto says = [&panel] (const char* text) { return panel.getShownText().contains (K (text)); };
        auto logs = [&panel] (const char* text) { return panel.getLogText().contains (K (text)); };
        auto show = [&] (const char* name, double calc)
        {
            std::printf ("[%s] poses %.0f s, closing step %.0f s, computing here %.1f s\n  screen: %s\n", name, takeSec.load(), closingSteps > 0 ? closingSec.load() : 0.0, calc,
                         panel.getShownText().toRawUTF8());
        };

        // 1) all eight poses and the closing step, taken into use
        check (says ("약 3분 10초"), "how long eight poses take is said as it is, with changing the pose and the computing");
        start();
        check (until ([&] { return takeDone.load(); }, 300.0), "eight poses are played and recorded");
        seconds();
        check (until ([&] { return panel.pollJob(); }, 300.0) && panel.hasResultToUse() && closingSteps == 1, "eight poses and the closing step end with a measurement");
        show ("eight poses", seconds());
        check (! says ("건너뛰었어요"), "nothing is said to be left out");
        press ("이 측정값 쓰기");
        const auto moved = inUse().cachedPoses.size();
        check (! panel.hasResultToUse() && moved > 0 && says ("의자 다리 끝 자리에 표시해 두세요. 3 cm만 밀려도 얕아져요."), "it is used, with filters for a moved head and chair-position guidance");

        // 2) the quick front, stopped during the closing step: what was measured before it stays
        press ("빠른 정면");
        check (says ("기존 다중 자세는 그대로 이어 써요") && says ("약 45초"), "the quick front says that the other poses go on, and how long it takes");
        holdClosing = true;
        start();
        check (until ([&] { return closingSteps == 1; }, 300.0), "the quick front comes to its closing step");
        panel.pollJob();
        press ("멈추기");
        seconds();
        check (until ([&] { return panel.pollJob(); }, 60.0), "it stops");
        show ("quick front, stopped at the end", seconds());
        holdClosing = false;
        check (panel.hasResultToUse() && says ("잘 쟀어요") && says ("마무리 보정은 건너뛰었어요"), "stopped in the closing step: the measurement before it can be used, and the screen says so");
        check (newestTake().getChildFile (K ("분석 결과.txt")).loadFileAsString().contains (K ("건너뛰었어요")), "... and the record says so");
        press ("이 측정값 쓰기");
        check (! panel.hasResultToUse() && says ("움직였을 때는 전에 잰 값도 함께 써요") && says ("의자 다리 끝 자리에 표시해 두세요. 3 cm만 밀려도 얕아져요.") && inUse().cachedPoses.size() == moved, "... it is used, the filters for a moved head go on");

        // 3) stopped while it computes: the recording is there and can be opened
        press ("다시 재기");
        start();
        check (until ([&] { return takeDone.load(); }, 300.0), "the quick front is recorded");
        press ("멈추기");
        check (until ([&] { return panel.pollJob(); }, 60.0), "it stops");
        const auto wav = newestTake().getChildFile (K ("녹음.wav"));
        show ("quick front, stopped while computing", 0.0);
        check (! panel.hasResultToUse() && closingSteps == 0 && says ("녹음은 남아 있어요") && wav.existsAsFile(), "stopped while computing: the screen says that the recording is there");
        panel.analyzeFile (wav);
        check (until ([&] { return panel.pollJob(); }, 120.0) && panel.hasResultToUse(), "... and the recording can be opened");

        // 4) the whole quick front, for its time
        press ("다시 재기");
        start();
        until ([&] { return takeDone.load(); }, 300.0);
        seconds();
        check (until ([&] { return panel.pollJob(); }, 300.0) && panel.hasResultToUse() && closingSteps == 1, "the quick front and its closing step end with a measurement");
        show ("quick front", seconds());

        // 5) it cannot be saved: nothing is lost, and it can be tried again
        const auto blocked = tmp.getChildFile ("a-file");
        blocked.replaceWithText ("x");
        SetEnvironmentVariableW (L"CLEARXTC_MYEARS_FILE", blocked.getChildFile ("my-ears.xtch").getFullPathName().toWideCharPointer());
        press ("이 측정값 쓰기");
        std::printf ("  screen: %s\n", panel.getShownText().toRawUTF8());
        check (panel.hasResultToUse() && says ("저장하지 못했어요") && says ("잰 것은 그대로 있어요") && ! says ("재지 못했어요"), "not saved: the screen does not say that it was not measured");
        SetEnvironmentVariableW (L"CLEARXTC_MYEARS_FILE", ears.getFullPathName().toWideCharPointer());
        press ("이 측정값 쓰기");
        check (! panel.hasResultToUse() && says ("새 측정값을 쓰고 있어요"), "... and the next press saves it");

        // 6) the microphones are corrected differently from then on: the filters for a moved head cannot go on, and that is said before and after
        const auto cal = tmp.getChildFile ("mic.cal");
        cal.replaceWithText ("20 -1.0\n100 -0.5\n1000 0.0\n10000 0.8\n20000 1.5\n");
        juce::String err;
        for (const bool right : { false, true }) proc.setMicCalFile (right, cal, err);
        press ("빠른 정면");
        std::printf ("  screen: %s\n", panel.getShownText().toRawUTF8());
        check (says ("움직일 때 쓰던 필터는 빠져요") && ! says ("그대로 이어 써요"), "other microphone correction: said before the start");
        start();
        check (until ([&] { return panel.pollJob(); }, 300.0) && panel.hasResultToUse(), "the quick front ends with a measurement");
        press ("이 측정값 쓰기");
        std::printf ("  screen: %s\n  log: %s\n", panel.getShownText().toRawUTF8(), panel.getLogText().fromLastOccurrenceOf ("\n", false, false).toRawUTF8());
        check (inUse().cachedPoses.empty() && says ("마이크 보정이 달라져서 정면만 맞춰요") && logs ("마이크 보정이 전과 다름"), "... and after it");
        press ("다시 재기");
        check (says ("정면만 새로 재고"), "with the same correction nothing is said before the next one");

        // No record gives the loudspeakers' distance as a number: a take knows it far too roughly, and the sound does not need it
        int withAngle = 0, withDistance = 0;
        for (const auto& d : records.findChildFiles (juce::File::findDirectories, false))
        {
            const auto said = d.getChildFile (K ("분석 결과.txt")).loadFileAsString();
            withAngle += said.contains (K ("반각")) ? 1 : 0;
            for (int at = said.indexOf (K ("거리 ")); at >= 0; at = said.indexOf (at + 3, K ("거리 ")))
                withDistance += juce::CharacterFunctions::isDigit (said[at + 3]) ? 1 : 0;
        }
        std::printf ("  records that tell the loudspeakers' angle: %d, their distance: %d\n", withAngle, withDistance);
        check (withAngle >= 2 && withDistance == 0, "the records tell the loudspeakers' angle and no distance");

        // 7) the window is closed in the middle
        holdClosing = true;
        start();
        check (until ([&] { return closingSteps == 1; }, 300.0), "another one comes to its closing step");
        seconds();
    }
    std::printf ("closed, the panel is gone\n");
    SetEnvironmentVariableW (L"CLEARXTC_SIGNAL_DIR", nullptr);
    SetEnvironmentVariableW (L"CLEARXTC_RECORDS_DIR", nullptr);
    tmp.deleteRecursively();
    std::printf (failed == 0 ? "\nAll checks passed\n" : "\n%d checks FAILED\n", failed);
    return failed == 0 ? 0 : 1;
}
