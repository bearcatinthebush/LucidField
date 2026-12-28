#include "MeasurePanel.h"
#include "MeasureAudio.h"
#include "ClosedLoop.h"

#include <chrono>
#include <condition_variable>

using ui::K;
using ui::Kind;
using ui::Weight;

namespace
{
constexpr int kEdge = 32, kTabs = 31;          // from the window's side to the text; the middle of the line of tabs

std::string U (const juce::String& s) { return s.toStdString(); }
juce::String S (const std::string& s) { return juce::String::fromUTF8 (s.c_str()); }

juce::String env (const char* name) { return juce::SystemStats::getEnvironmentVariable (name, {}); }

// "35초", "1분 50초"
juce::String about (double seconds)
{
    if (seconds < 57.5)
        return juce::String (5 * (int) std::lround (seconds / 5.0)) + K ("초");
    const int s = 10 * (int) std::lround (seconds / 10.0);
    return juce::String (s / 60) + K ("분") + (s % 60 > 0 ? " " + juce::String (s % 60) + K ("초") : juce::String());
}

struct Pose { const char* name; const char* say; const char* more; };
const Pose kPoses[] = {
    { "정면",        "두 스피커 한가운데를 보세요",      "음악 들을 때처럼 편하게 앉으세요." },
    { "왼쪽 보기",   "고개만 왼쪽으로 조금 돌리세요",    "정면과 왼쪽 스피커의 중간쯤이에요." },
    { "오른쪽 보기", "고개만 오른쪽으로 조금 돌리세요",  "정면과 오른쪽 스피커의 중간쯤이에요." },
    { "앞으로",      "몸을 앞으로 조금 숙이세요",        "얼굴은 정면을 본 채로요." },
    { "정면",        "처음 자세로 돌아오세요",           "두 스피커 한가운데를 보세요." },
    { "왼쪽으로",    "몸을 왼쪽으로 조금 옮기세요",      "화면을 본 채로요." },
    { "오른쪽으로",  "몸을 오른쪽으로 조금 옮기세요",    "가운데를 지나 오른쪽으로요. 화면을 본 채로요." },
    { "책상",        "책상에서 일할 때처럼 앉으세요",    "앞으로 나와 앉아 화면을 보세요." },
    { "기대기",      "의자 등받이에 편하게 기대세요",    "등받이에 기댄 채로 정면을 보세요." }
};

juce::File recordsRoot()
{
    if (env ("LUCIDFIELD_RECORDS_DIR").isNotEmpty())
        return juce::File (env ("LUCIDFIELD_RECORDS_DIR"));
    if (env ("CLEARXTC_RECORDS_DIR").isNotEmpty())
        return juce::File (env ("CLEARXTC_RECORDS_DIR"));
    const auto docs = juce::File::getSpecialLocation (juce::File::userDocumentsDirectory);
    const auto lfDir = docs.getChildFile (K ("LucidField 측정 기록"));
    if (lfDir.isDirectory())
        return lfDir;
    const auto legacyDir = docs.getChildFile (K ("ClearXTC 측정 기록"));
    if (legacyDir.isDirectory())
        return legacyDir;
    return lfDir;
}

juce::File newestRecorderWav()
{
    juce::Array<juce::File> roots;
    juce::File::findFileSystemRoots (roots);
    juce::File best;
    juce::Time bestTime;
    for (const auto& r : roots)
    {
        if (! r.isOnRemovableDrive() || ! r.isDirectory()) continue;
        int seen = 0;
        for (const auto& e : juce::RangedDirectoryIterator (r, true, "*.wav", juce::File::findFiles))
        {
            if (++seen > 5000) break;
            if (e.getModificationTime() > bestTime) { bestTime = e.getModificationTime(); best = e.getFile(); }
        }
    }
    return best;
}

bool installFile (const juce::File& src, const juce::File& target, xtc::meas::Adopted& how)
{
    target.getParentDirectory().createDirectory();
    const auto histFile = target.getSiblingFile ("room-history.bin");
    const auto tmp = target.getSiblingFile (target.getFileName() + ".new");
    how = xtc::meas::adoptMeasurement (U (src.getFullPathName()), U (target.getFullPathName()), U (tmp.getFullPathName()));
    bool physSetupChanged   = how.otherSetup;
    bool bassOrSetupChanged = how.otherSetup || how.bassChanged;
    if (how.ok && target.existsAsFile() && ! bassOrSetupChanged)
    {
        xtc::meas::RawFile rNew, rOld;
        if (xtc::meas::readXtch (U (tmp.getFullPathName()), rNew) && xtc::meas::readXtch (U (target.getFullPathName()), rOld)
            && ! rNew.longFront.empty() && ! rOld.longFront.empty() && rNew.fs == rOld.fs)
        {
            const auto sm = xtc::meas::matchSetups (rNew.longFront, rOld.longFront, (double) rNew.fs);
            if (sm.similarity < xtc::meas::kSameSetupSimilarity)
                physSetupChanged = true;
            if (physSetupChanged || sm.bassStateChanged)
            {
                bassOrSetupChanged = true;
                if (sm.bassStateChanged && ! physSetupChanged)
                    how.bassChanged = true;
            }
        }
    }
    if (how.ok && target.existsAsFile() && ! physSetupChanged)
        xtc::meas::appendRoomHistoryFromXtch (U (histFile.getFullPathName()), U (target.getFullPathName()),
                                              target.getLastModificationTime().toMilliseconds(), false);
    const bool ok = how.ok && xtc::meas::moveFileOver (U (tmp.getFullPathName()), U (target.getFullPathName()));
    tmp.deleteFile();
    if (ok)
        xtc::meas::appendRoomHistoryFromXtch (U (histFile.getFullPathName()), U (target.getFullPathName()),
                                              juce::Time::currentTimeMillis(), physSetupChanged);
    return ok;
}

struct MeasuringFlagHub
{
    std::mutex mtx;
    std::mutex fileOpMtx;
    std::condition_variable cv;
    int refs = 0;
    std::thread beatThread;

    void acquire()
    {
        bool start = false;
        {
            std::lock_guard<std::mutex> l (mtx);
            if (++refs == 1)
                start = true;
        }
        if (start)
        {
            {
                std::lock_guard<std::mutex> fl (fileOpMtx);
                MeasurePanel::writeMeasuringFlag (juce::Time::currentTimeMillis() + 6000);
            }
            std::lock_guard<std::mutex> l (mtx);
            if (refs > 0 && ! beatThread.joinable())
            {
                beatThread = std::thread ([this]
                {
                    std::unique_lock<std::mutex> lk (mtx);
                    while (refs > 0)
                    {
                        cv.wait_for (lk, std::chrono::milliseconds (1200), [this] { return refs <= 0; });
                        if (refs <= 0) break;
                        lk.unlock();
                        {
                            std::lock_guard<std::mutex> fl (fileOpMtx);
                            bool alive = false;
                            {
                                std::lock_guard<std::mutex> rl (mtx);
                                alive = (refs > 0);
                            }
                            if (alive)
                                MeasurePanel::writeMeasuringFlag (juce::Time::currentTimeMillis() + 6000);
                        }
                        lk.lock();
                    }
                });
            }
        }
    }

    void release()
    {
        std::thread toJoin;
        bool checkDelete = false;
        {
            std::lock_guard<std::mutex> l (mtx);
            if (refs > 0 && --refs == 0)
            {
                checkDelete = true;
                toJoin = std::move (beatThread);
            }
        }
        if (checkDelete)
        {
            cv.notify_all();
            if (toJoin.joinable())
                toJoin.join();
            std::lock_guard<std::mutex> fl (fileOpMtx);
            bool stillZero = false;
            {
                std::lock_guard<std::mutex> l (mtx);
                stillZero = (refs == 0);
            }
            if (stillZero)
            {
                const auto file = ClearXtcProcessor::getMeasuringFlagFile();
                if (file != juce::File()) file.deleteFile();
            }
        }
    }
};

MeasuringFlagHub& measuringFlagHub()
{
    static MeasuringFlagHub hub;
    return hub;
}

struct ZoneAccum
{
    double sx = 0, sx2 = 0, sz = 0, sy = 0, sy2 = 0;
    double scx = 0, scy = 0, sfw = 0, sry = 0;
    int n = 0;
    void add (const xtc::ht::PoseBlock& p) noexcept
    {
        sx  += p.xCm;    sx2 += (double) p.xCm * p.xCm;
        sz  += p.zCm;
        sy  += p.yawDeg; sy2 += (double) p.yawDeg * p.yawDeg;
        scx += p.rawCx;  scy += p.rawCy;
        sfw += p.rawFaceW; sry += p.rawYawDeg;
        ++n;
    }
    xtc::ht::RecordedZonePose finish (int idx, double startL, double startR) const noexcept
    {
        xtc::ht::RecordedZonePose z {};
        z.zoneIndex    = idx;
        z.actualStartL = startL;
        z.actualStartR = startR;
        z.samples      = n;
        if (n >= 4)
        {
            const double inv = 1.0 / (double) n;
            const double mx  = sx * inv, my = sy * inv;
            z.camValid   = true;
            z.meanXCm    = (float) mx;
            z.meanZCm    = (float) (sz * inv);
            z.meanYawDeg = (float) my;
            z.stdXCm     = (float) std::sqrt (std::max (0.0, sx2 * inv - mx * mx));
            z.stdYawDeg  = (float) std::sqrt (std::max (0.0, sy2 * inv - my * my));
            z.rawCx      = (float) (scx * inv);
            z.rawCy      = (float) (scy * inv);
            z.rawFaceW   = (float) (sfw * inv);
            z.rawYawDeg  = (float) (sry * inv);
        }
        return z;
    }
};
const char* kNoUsbRecorder   = "USB로 연결한 녹음기를 찾지 못했어요. 녹음기를 USB 마이크로 연결하거나, '시작'을 눌러 따로 녹음해 주세요.";
const char* kSessionName     = "자세_세션.txt";            // beside a recording: when its sweeps were and where the webcam saw the head
const char* kScanTrajName    = "연속스캔_자세궤적.txt";    // beside a 45s continuous scan recording: 30 Hz 4D webcam trajectory
const char* kRefTplName      = "영점_얼굴.bin";            // beside a recording: frontal face template paired with that session's zero
const char* kNothingRecorded = "소리가 녹음되지 않았어요. 녹음기가 USB 마이크로 연결됐는지 확인해 주세요.";
} // namespace

juce::String MeasurePanel::outputDevice()
{
    if (env ("CLEARXTC_MEASURE_OUT").isNotEmpty())
        return env ("CLEARXTC_MEASURE_OUT");
    const auto cfg = ClearXtcProcessor::getMyEarsFile().getSiblingFile ("config.txt");
    juce::StringArray lines;
    if (! cfg.existsAsFile()) return {};
    lines.addLines (cfg.loadFileAsString());
    juce::String device;
    for (const auto& l : lines)
    {
        const auto t = l.trim();
        if (t.startsWithIgnoreCase ("Device:"))
            device = t.fromFirstOccurrenceOf (":", false, false).upToFirstOccurrenceOf (";", false, false).trim();
        else if (t.startsWithIgnoreCase ("VSTPlugin:")
                 && (t.containsIgnoreCase ("LucidField") || t.containsIgnoreCase ("ClearXTC")))
            return device.equalsIgnoreCase ("all") ? juce::String() : device;
    }
    return {};
}

MeasurePanel::MeasurePanel (ClearXtcProcessor& p) : proc (p)
{
    if (const auto wait = env ("CLEARXTC_MEASURE_WAIT"); wait.isNotEmpty())
        waitSec = juce::jlimit (0.0, 120.0, wait.getDoubleValue());

    const char* names[] = { "9자세", "연속 스캔", "빠른 정면", "2차 보정", "효과 확인" };
    for (int i = 0; i < 5; ++i)
    {
        modeButtons[i].setButtonText (K (names[i]));
        ui::style (modeButtons[i], Kind::tab);
        modeButtons[i].onClick = [this, i] { setMode ((Mode) i); };
        addAndMakeVisible (modeButtons[i]);
    }

    startButton.setButtonText       (K ("시작"));
    usbButton.setButtonText         (K ("USB 마이크로 시작"));
    openButton.setButtonText        (K ("녹음 파일 열기"));
    stopButton.setButtonText        (K ("멈추기"));
    useButton.setButtonText         (K ("이 측정값 쓰기"));
    newProfileButton.setButtonText  (K ("새 프로필로 저장"));
    profileSaveButton.setButtonText (K ("저장"));
    profileCancelButton.setButtonText (K ("취소"));
    previewButton.setButtonText     (K ("미리 듣기"));
    clearRefineButton.setButtonText (K ("보정 지우기"));
    againButton.setButtonText       (K ("다시 재기"));
    zeroButton.setButtonText        (K ("이 자리를 영점으로"));
    doneButton.setButtonText        (K ("완료"));
    logButton.setButtonText         (K ("자세한 기록"));

    startButton.onClick = [this]
    {
        const Job j = mode == Mode::scan45 ? Job::scanPlay
                    : mode == Mode::refine ? Job::refinePlay
                    : mode == Mode::check  ? Job::checkPlay : Job::play;
        start (j);
    };
    usbButton.onClick = [this]
    {
        const Job j = mode == Mode::scan45 ? Job::scanUsb
                    : mode == Mode::refine ? Job::refineUsb
                    : mode == Mode::check  ? Job::checkUsb : Job::live;
        start (j);
    };
    openButton.onClick          = [this] { chooseRecording(); };
    stopButton.onClick          = [this] { cancel = true; };
    useButton.onClick           = [this] { useMeasurement(); };
    newProfileButton.onClick    = [this] { beginNewProfileSave(); };
    profileSaveButton.onClick   = [this] { saveAsNewProfile(); };
    profileCancelButton.onClick = [this] { namingProfile = false; updateButtons(); refresh(); };
    previewButton.onClick       = [this] { setPreviewing (! previewing); };
    clearRefineButton.onClick   = [this] { clearRefinement(); };
    againButton.onClick         = [this] { setMode (mode); };
    zeroButton.onClick          = [this] { if (onZeroHere) onZeroHere(); };
    doneButton.onClick          = [this] { if (onDone) onDone(); };
    logButton.onClick           = [this] { showLog (! log.isVisible()); };
    camSwitch.onClick           = [this]
    {
        proc.setHeadTrackingEnabled (! camOn);
        watchWebcam();
        refresh();
    };

    for (auto* b : { &useButton, &zeroButton, &profileSaveButton }) ui::style (*b, Kind::filled);
    ui::style (logButton, Kind::text);
    logButton.getProperties().set ("subdued", true);
    for (auto* b : { &startButton, &usbButton, &openButton, &stopButton, &useButton, &newProfileButton, &previewButton, &clearRefineButton, &againButton, &zeroButton, &doneButton, &profileSaveButton, &profileCancelButton })
        addChildComponent (*b);
    addAndMakeVisible (logButton);
    addAndMakeVisible (camSwitch);

    profileNameEdit.setMultiLine (false);
    profileNameEdit.setReturnKeyStartsNewLine (false);
    profileNameEdit.setFont (ui::font (13.0f));
    profileNameEdit.setInputRestrictions (32);
    profileNameEdit.setTextToShowWhenEmpty (K ("새 프로필 이름"), ui::mute());
    profileNameEdit.onReturnKey = [this] { saveAsNewProfile(); };
    profileNameEdit.onEscapeKey = [this] { namingProfile = false; updateButtons(); refresh(); };
    addChildComponent (profileNameEdit);

    log.setMultiLine (true, true);
    log.setReadOnly (true);
    log.setScrollbarsShown (true);
    log.setCaretVisible (false);
    log.setFont (ui::font (12.0f));
    log.setLineSpacing (1.35f);
    log.setIndents (0, 0);
    log.setBorder ({});
    addChildComponent (log);

    setMode (Mode::poses8);
    startTimerHz (12);
}

MeasurePanel::~MeasurePanel()
{
    stopTimer();
    setPreviewing (false);
    cancel = true;
    if (worker.joinable())
        worker.join();
    cancelPendingTplIfUnused();
}

void MeasurePanel::cancelPendingTplIfUnused()
{
    lastPlayedSessionMs = 0;
    if (pendingTplActive.exchange (false))
        proc.cancelHeadTrackPendingTemplateSnapshot();
}

void MeasurePanel::visibilityChanged()
{
    if (isVisible())
    {
        if (outcome != Outcome::measured && outcome != Outcome::played)     // these two still wait for something
            setMode (mode);
        deviceName = outputDevice();
        lookForRecorder();
        watchWebcam();
        updateButtons();
        refresh();
    }
    else
    {
        if (! worker.joinable() && pendingTplActive.load() && outcome != Outcome::played)
        {
            cancelPendingTplIfUnused();
            // Do not keep a zero calibration whose matching pending-reftpl.bin has been reverted/removed
            result.calibration.applied = false;
            result.calibration.hasZero = false;
        }
        setPreviewing (false);
        namingProfile = false;
        cameraView.clear();
    }
    if (onVisibilityChange)
        onVisibilityChange();
}

xtc::meas::Sequence MeasurePanel::sequenceFor (Mode m, bool usb) const
{
    if (m == Mode::poses8) return xtc::meas::Sequence::makeTracking7 (waitSec);
    // With the webcam it begins as soon as the head is still where the seat is, without it there is time to sit back
    if (m == Mode::front2 && usb) return xtc::meas::Sequence::makeQuickFrontUsb (juce::jmin (waitSec, camFollows ? 3.0 : 6.5));
    if (m == Mode::front2) return xtc::meas::Sequence::makeQuickFront2 (waitSec);
    if (m == Mode::scan45)
    {
        xtc::meas::Sequence s;
        s.protocol = xtc::meas::Protocol::continuousScan;
        s.positions = 24;
        s.wait = usb ? juce::jmin (waitSec, 3.0) : juce::jmin (waitSec, 6.0);
        return s;
    }
    if (m == Mode::refine)
    {
        xtc::meas::Sequence s;
        s.protocol = xtc::meas::Protocol::quickFront2;
        s.positions = 2;
        s.wait = usb ? juce::jmin (waitSec, 3.0) : waitSec;
        return s;
    }
    xtc::closedloop::LiveVerifySpec check;
    check.wait = waitSec;
    return check.toSequence();
}

double MeasurePanel::modeLengthSec (Mode m, bool usb) const
{
    if (m == Mode::scan45)
        return xtc::meas::ContinuousScanSpec::make (juce::jmin (waitSec, 6.0), usb).length();
    if (m == Mode::refine)
    {
        xtc::closedloop::ClosedLoopSpec cl;
        cl.wait = usb ? juce::jmin (waitSec, 3.0) : waitSec;
        return cl.length();
    }
    return sequenceFor (m, usb).length();
}

// Also back to the beginning: a measurement not taken into use stays in the records only
void MeasurePanel::setMode (Mode m)
{
    if (worker.joinable()) return;
    cancelPendingTplIfUnused();
    setPreviewing (false);
    mode = m;
    seq = sequenceFor (m, usbReady());
    for (int i = 0; i < 5; ++i)
        modeButtons[i].setToggleState (i == (int) m, juce::dontSendNotification);
    outcome = Outcome::none;
    namingProfile = false;
    result = {};
    resultFile = juce::File();
    shownForPicture.reset();
    showLog (false);
    updateButtons();
    refresh();
}

void MeasurePanel::applyTheme()
{
    log.applyColourToAllText (ui::ink(), true);
    profileNameEdit.applyColourToAllText (ui::ink(), true);
    profileNameEdit.setTextToShowWhenEmpty (K ("새 프로필 이름"), ui::mute());
    repaint();
}

bool MeasurePanel::writeMeasuringFlag (juce::int64 untilMs)
{
    return ClearXtcProcessor::writeSignalFile (ClearXtcProcessor::getMeasuringFlagFile(), juce::String (untilMs));
}

MeasurePanel::MeasuringFlagLease::MeasuringFlagLease()  { measuringFlagHub().acquire(); }
MeasurePanel::MeasuringFlagLease::~MeasuringFlagLease() { measuringFlagHub().release(); }

void MeasurePanel::timerCallback()
{
    pollJob();
    if (! isVisible())
        return;
    if (! worker.joinable() && juce::Time::currentTimeMillis() - lookedMs > 2500)
        lookForRecorder();
    watchWebcam();
    if (previewing && juce::Time::currentTimeMillis() - previewRenewedMs > 2000)
        setPreviewing (true);
    refresh();
}

// Is a recorder connected that can listen at once? Asking Windows takes some ten milliseconds, so another thread does it
void MeasurePanel::lookForRecorder()
{
    lookedMs = juce::Time::currentTimeMillis();
    if (looking->exchange (true))
        return;
    juce::Component::SafePointer<MeasurePanel> safe (this);
    juce::Thread::launch ([safe, busy = looking]
    {
        const auto want = env ("CLEARXTC_MEASURE_IN");
        const bool there = ! (want.isNotEmpty() ? xtc::meas::findDeviceName (true, U (want)) : xtc::meas::findUsbRecorder()).empty();
        busy->store (false);
        juce::MessageManager::callAsync ([safe, there]
        {
            if (safe == nullptr || safe->usbRecorder.exchange (there) == there)
                return;
            if (! safe->worker.joinable() && (safe->outcome == Outcome::none || safe->outcome == Outcome::stopped || safe->outcome == Outcome::failed))
                safe->seq = safe->sequenceFor (safe->mode, there);
            safe->updateButtons();
            safe->refresh();
            safe->repaint();
        });
    });
}

void MeasurePanel::watchWebcam()
{
    proc.getHeadTrackState (ctrl, pose);
    const int64_t now = xtc::ht::nowEpochMs();
    camOn      = ctrl.enabled != 0;
    camAlive   = pose.heartbeatMs > 0 && now - pose.heartbeatMs < 2000;
    camFollows = camOn && camAlive && pose.status == xtc::ht::kStatusTracking && now - pose.frameMs < 700;
    if (camSwitch.getToggleState() != camOn)
        camSwitch.setOn (camOn);
    if (camOn)
        proc.renewHeadTrackPreviewLease (2000);
    if (! camOn || ! xtc::ht::cameraDelivers (pose))
    {
        if (cameraView.hasPicture()) { cameraView.clear(); repaint(); }
        return;
    }
    if (cameraView.update ([this] (xtc::ht::PreviewBlock& picture, uint64_t& last) { return proc.readHeadTrackPreview (picture, last); },
                           ctrl.mirrorX == 0))
        repaint (pictureArea.getSmallestIntegerContainer());
}

void MeasurePanel::setPreviewing (bool on)
{
    on = on && hasResultToUse() && ! worker.joinable();
    if (on)
    {
        const bool passAuto = result.autoGeomValid;
        const bool passFrontItd = ! passAuto && result.frontItdAngleValid;
        ClearXtcProcessor::setCandidateAbPreview (resultFile, 7500,
                                                  passAuto ? result.autoSpkAngle  : (passFrontItd ? result.frontItdAngle : 0.0f),
                                                  passAuto ? result.autoSpkDistCm : (passFrontItd ? proc.getSpeakerDistCm() : 0.0f));
        previewRenewedMs = juce::Time::currentTimeMillis();
    }
    else if (previewing)
        ClearXtcProcessor::clearCandidateAbPreview();
    if (on == previewing) return;
    previewing = on;
    previewButton.setButtonText (on ? K ("쓰던 것 듣기") : K ("미리 듣기"));
    updateButtons();
    refresh();
}

//==============================================================================
// What to change about the pose, while the webcam sees one that is not the wanted one (xtc::meas::PoseAutoTriggerState::update)
MeasurePanel::Scene::Note MeasurePanel::poseHint (int k) const
{
    using Axis = xtc::meas::PoseAxis;
    if (! guidedSeen.load())     return { K ("얼굴이 보이지 않아요. 잠시 뒤에 이대로 이어서 재요."), true };
    if (guidedOnTarget.load())   return { K ("좋아요. 그대로 멈춰 주세요.") };
    const auto t = xtc::meas::targetSpecForZone (seq.protocol, k);
    const float x = guidedX.load(), z = guidedZ.load(), turn = guidedYaw.load();
    const auto sideways = [x] { return x > 0.0f ? K ("조금 더 왼쪽으로 오세요.") : K ("조금 더 오른쪽으로 오세요."); };
    switch (t.axis)
    {
        case Axis::front:
            if (std::abs (z) > 4.5f)              return { z > 0.0f ? K ("조금 더 뒤로 앉으세요.") : K ("조금 더 앞으로 앉으세요.") };
            if (std::abs (x) > t.maxCrossX)       return { sideways() };
            return { K ("고개를 정면으로 돌리세요.") };
        case Axis::yawLeft:
        case Axis::yawRight:
            if (std::abs (x) > t.maxCrossX)       return { K ("몸은 그대로 두고 고개만 돌리세요.") };
            return { (turn < t.minVal) == (t.axis == Axis::yawRight) ? K ("조금 더 돌리세요.") : K ("조금 덜 돌리세요.") };
        case Axis::leanFwd:
            if (z < t.minVal)                     return { K ("조금 더 앞으로 오세요.") };
            if (z > t.maxVal)                     return { K ("조금 뒤로 가세요.") };
            if (std::abs (x) > t.maxCrossX)       return { sideways() };
            return { K ("고개는 정면을 보세요.") };
        case Axis::shiftLeft:
        case Axis::shiftRight:
            if (x < t.minVal)                     return { K ("조금 더 오른쪽으로 가세요.") };
            if (x > t.maxVal)                     return { K ("조금 더 왼쪽으로 가세요.") };
            return { K ("고개는 정면을 보세요.") };
        case Axis::recline:
            if (std::abs (x) > t.maxCrossX)       return { sideways() };
            if (std::abs (turn) > t.maxCrossY)    return { K ("고개는 정면을 보세요.") };
            return { K ("등받이에 조금 더 편하게 기대어 앉으세요.") };
    }
    return {};
}

MeasurePanel::Scene::Note MeasurePanel::webcamNote() const
{
    if (! camOn)
        return { K ("켜고 재면 움직일 때 더 잘 맞아요.") };
    if (camFollows)
        return { mode == Mode::check ? K ("어떤 자세였는지도 함께 적어 둬요.") : K ("자세를 맞추고 멈추면 저절로 소리가 나요.") };
    if (camAlive && pose.status == xtc::ht::kStatusCameraError)
        return { K ("카메라를 열 수 없어요. 다른 앱이 쓰고 있는지 확인해 주세요."), true };
    if (camAlive && pose.status == xtc::ht::kStatusSearchingFace)
        return xtc::ht::cameraSeesNothing (pose) ? Scene::Note { K ("화면이 깜깜해요. 렌즈 덮개를 확인해 주세요."), true } : Scene::Note { K ("얼굴을 찾고 있어요.") };
    return { ctrl.preferredCamera[0] != '\0' ? K ("고른 웹캠이 연결되어 있지 않아요. 이대로 시작하면 말과 시간에 맞춰 재요.")
                                             : K ("웹캠을 기다리고 있어요. 이대로 시작하면 말과 시간에 맞춰 재요.") };
}

juce::String MeasurePanel::statusLine() const
{
    if (! worker.joinable())
    {
        const auto dur = K ("약 ") + about (modeLengthSec (mode, usbReady()));
        const auto dev = deviceName.isEmpty() ? K ("기본 출력 장치에서 재생해요") : deviceName + K ("에서 재생해요");
        return dur + " · " + dev;
    }
    const double t = elapsed.load();
    if (running == Job::analyze || t < 0.0)
        return {};
    if (running == Job::scanPlay || running == Job::scanUsb)
    {
        const auto ss = xtc::meas::ContinuousScanSpec::make (juce::jmin (waitSec, 6.0), running == Job::scanUsb);
        if (t < ss.wait) return {};
        const int rem = juce::jmax (0, (int) std::ceil (ss.length() - t));
        const int f = scanFrameNow.load();
        if (f < 0)  return K ("정면 기준 · ") + juce::String (rem) + K ("초 남았어요");
        if (f < ss.frames) return K ("스캔 ") + juce::String (f + 1) + " / " + juce::String (ss.frames) + " · " + juce::String (rem) + K ("초 남았어요");
        return K ("마무리 정면 · ") + juce::String (rem) + K ("초 남았어요");
    }
    if (running == Job::refinePlay || running == Job::refineUsb)
    {
        xtc::closedloop::ClosedLoopSpec cl;
        cl.wait = (running == Job::refineUsb) ? juce::jmin (waitSec, 3.0) : waitSec;
        if (t < cl.wait) return {};
        const int rem = juce::jmax (0, (int) std::ceil (cl.length() - t));
        return K ("2차 잔차 측정 · ") + juce::String (rem) + K ("초 남았어요");
    }
    if (t < seq.wait)
        return {};
    if (guided.load())
        return juce::String (juce::jlimit (1, seq.positions, guidedZone.load() + 1)) + " / " + juce::String (seq.positions);
    return juce::String (seq.poseAt (t) + 1) + " / " + juce::String (seq.positions) + ", " + juce::String (juce::jmax (0, (int) std::ceil (seq.length() - t))) + K ("초 남았어요");
}

MeasurePanel::Scene MeasurePanel::sceneNow() const
{
    using xtc::meas::GuidedStage;
    Scene s;
    s.poses = seq.positions;
    auto say = [&s] (const juce::String& text, bool warn = false) { if (text.isNotEmpty()) s.notes.push_back ({ text, warn }); };
    const juce::String noPhantom = K ("48V(팬텀 파워)는 꼭 꺼 두세요. 켜면 마이크가 망가져요.");

    if (! worker.joinable())
    {
        switch (outcome)
        {
            case Outcome::none:
                if (mode == Mode::scan45)
                {
                    s.poses = 0;
                    s.head = K ("45초 동안 천천히 움직이며 3D 스캔해요");
                    say (K ("처음과 마지막 5초는 정면에서 멈추고, 가운데 32초 동안 좌우·앞뒤로 천천히 움직이세요."));
                    say (noPhantom, true);
                    say (camOn ? K ("웹캠 위치와 함께 최대 25개 고밀도 3D 필터로 자동 합성돼요.")
                               : K ("웹캠을 켜 두면 움직인 위치가 고밀도 3D 필터로 정확히 매핑돼요."));
                    break;
                }
                if (mode == Mode::refine)
                {
                    s.poses = 0;
                    s.head = K ("지금 필터 위에 남은 잔차만 정밀 보정해요");
                    say (K ("마이크를 끼우고 정면에서 30초만 가만히 계세요. 원본 측정과 다중 자세는 건드리지 않아요."));
                    say (noPhantom, true);
                    if (proc.hasClosedLoopRefinement())
                    {
                        const auto ci = proc.getClosedLoopInfo();
                        say (K ("현재 2차 보정 적용 중 (중역 ") + ui::number (ci.measMidDb, 1) + " → " + ui::number (ci.postMidDb, 1) + K (" dB). 아래에서 언제든 원복할 수 있어요."));
                    }
                    else
                        say (usbReady() ? K ("녹음기가 연결됐어요. 시작하면 바로 2차 보정 신호를 재생해요.")
                                        : K ("시작을 누르고 ") + juce::String ((int) waitSec) + K ("초 안에 녹음을 켜 주세요."));
                    break;
                }
                if (mode == Mode::check)
                {
                    s.head = K ("지금 귀에 들리는 그대로 재 봐요");
                    say (K ("마이크를 끼우고, XTC를 켠 채 원하는 자세로 가만히 계세요. 필터는 바꾸지 않아요."));
                    say (noPhantom, true);
                    say (usbReady() ? K ("녹음기가 연결됐어요. 시작하면 ") + juce::String ((int) waitSec) + K ("초 뒤에 재요.")
                                    : K ("시작을 누르고 ") + juce::String ((int) waitSec) + K ("초 안에 녹음을 켜 주세요."));
                    break;
                }
                s.head = K ("마이크를 귀에 끼우세요");
                say (K ("L이 왼쪽 귀예요. 녹음기의 플러그인 파워를 켜 주세요."));
                say (noPhantom, true);
                say (K ("문, 커튼, 책상, 의자는 음악 들을 때처럼 두세요."));
                say (usbReady() ? K ("녹음기가 연결됐어요. 시작하면 나머지는 말로 안내해요.")
                                : K ("시작을 누르고 ") + juce::String ((int) waitSec) + K ("초 안에 녹음을 켜면, 나머지는 말로 안내해요."));
                break;

            case Outcome::played:
                s.pose = s.poses;
                s.head = K ("녹음을 멈추세요");
                say (K ("녹음기를 USB로 연결하고 방금 녹음한 파일을 열어 주세요."));
                break;

            case Outcome::measured:
            {
                s.poses = s.pose = result.isContinuousScan || result.isRefinement ? 0 : result.poses;
                if (result.isRefinement)
                {
                    s.head = K ("2차 정밀 보정을 만들었어요");
                    s.numbers = 2;
                    s.numberName[0] = K ("보정 전");
                    s.numberName[1] = K ("보정 후");
                    s.number[0] = (float) result.depth.before;
                    s.number[1] = (float) result.depth.now;
                    say (K ("저역 ") + ui::number (result.refineLowBefore, 1) + " → " + ui::number (result.refineLowAfter, 1)
                         + K (" dB · 교차 검증 이득 ") + ui::number ((float) result.refineGainDb, 2, true) + " dB");
                    say (previewing ? K ("지금은 2차 보정 소리로 들려요. 아직 저장하지 않았어요.")
                                    : K ("원본 측정과 다중 자세는 그대로 유지되며, 언제든 원복할 수 있어요."));
                    break;
                }
                if (result.isContinuousScan)
                {
                    s.head = result.good ? K ("3D 공간 스캔이 끝났어요") : K ("정면 기준만 수집됐어요");
                    if (result.depth.ok)
                    {
                        s.numbers = 2;
                        s.numberName[0] = K ("쓰던 필터");
                        s.numberName[1] = K ("새 필터");
                        s.number[0] = (float) result.depth.before;
                        s.number[1] = (float) result.depth.now;
                    }
                    say (K ("유효 프레임 ") + juce::String (result.scanAccepted) + " / " + juce::String (result.scanTotal)
                         + K (" · 고밀도 4D 앵커 ") + juce::String (result.scanAnchors) + K ("개 (총 ") + juce::String (1 + result.scanAnchors) + K ("자세)"));
                    say (previewing ? K ("지금은 새 3D 스캔 필터로 들려요. 아직 바꾼 것은 아니에요.")
                                    : K ("바꾸기 전에 미리 들어보거나 새 프로필로 저장할 수 있어요."));
                    break;
                }
                s.head = result.good ? K ("잘 쟀어요") : K ("다시 재는 게 좋아요");
                const bool compared = result.good && result.depth.ok, still = compared && mode == Mode::front2 && result.depth.before - result.depth.now < 2.0;
                if (compared)
                {
                    s.numbers = 2;
                    s.numberName[0] = K ("쓰던 필터");
                    s.numberName[1] = K ("새 필터");
                    s.number[0] = (float) result.depth.before;
                    s.number[1] = (float) result.depth.now;
                    say (K ("방금 잰 값으로 계산한, 반대쪽 귀로 새는 소리예요. 낮을수록 좋아요."));
                }
                juce::StringArray l;
                l.addLines (result.log);
                int shown = 0;
                for (const auto& line : l)
                    if (line.trimStart().startsWith (K ("주의:")) && ++shown <= 2)
                        say (line.fromFirstOccurrenceOf (":", false, false).trim(), true);
                if (previewing)
                    say (K ("지금은 새 측정값으로 들려요. 아직 바꾼 것은 아니에요."));
                else if (shown == 0 && still)
                    say (K ("쓰던 필터도 아직 잘 맞아요. 바꾸지 않아도 돼요."));
                else if (shown == 0)
                    say (previewButton.isVisible() ? K ("바꾸기 전에 지금 쓰는 것과 번갈아 들어 볼 수 있어요.") : K ("쓰기를 누르면 바로 소리에 적용돼요."));
                if (result.calibration.applied)
                {
                    if (result.calibration.hasZero)
                        say ((result.calibration.scaleCalibrated ? K ("헤드트래킹의 영점과 거리 배율도 함께 맞춰요.") : K ("헤드트래킹의 영점도 함께 맞춰요."))
                             + (result.calibration.mirrorFlipped ? K (" 좌우가 뒤집힌 웹캠도 바로잡아요.") : juce::String()));
                    else if (result.calibration.scaleCalibrated || result.calibration.mirrorFlipped)
                        say ((result.calibration.scaleCalibrated ? K ("헤드트래킹의 거리 배율도 함께 맞춰요.") : K ("좌우가 뒤집힌 웹캠도 바로잡아요."))
                             + (result.calibration.scaleCalibrated && result.calibration.mirrorFlipped ? K (" 좌우가 뒤집힌 웹캠도 바로잡아요.") : juce::String())
                             + K (" 영점은 그대로 둬요."));
                }
                break;
            }

            case Outcome::checked:
                s.pose = s.poses = result.isRefinement ? 0 : 2;
                s.numbers = 3;
                s.numberName[0] = K ("저음");
                s.numberName[1] = K ("중음");
                s.numberName[2] = K ("중고음");
                std::copy (std::begin (result.left), std::end (result.left), std::begin (s.number));
                if (result.isRefinement)
                {
                    s.head = K ("이미 1차 필터가 최적화되어 있어요");
                    say (K ("교차 검증 이득이 작아(") + ui::number ((float) result.refineGainDb, 2, true) + K (" dB) 억지로 보정하지 않고 지금 필터를 그대로 두는 게 좋아요."));
                    break;
                }
                s.head = ! result.xtcWasOn ? K ("XTC가 꺼진 채로 쟀어요") : result.good ? K ("잘 되고 있어요") : K ("생각보다 많이 새고 있어요");
                say (K ("한쪽 스피커의 소리가 반대쪽 귀에 이만큼 작게 들려요. 낮을수록 좋아요."));
                if (result.xtcWasOn && ! result.good)
                    say (K ("잰 자리에 앉았는지, 웹캠의 영점이 맞는지 확인해 주세요."), true);
                break;

            case Outcome::stopped:
                s.head = K ("멈췄어요");
                say (K ("다시 재려면 시작을 누르세요."));
                break;

            case Outcome::failed:
                s.head = running == Job::analyze ? K ("이 녹음은 쓸 수 없어요") : K ("재지 못했어요");
                say (result.error, true);
                break;

            case Outcome::inUse:
                s.poses = s.pose = (result.isRefinement || result.isContinuousScan) ? 0 : result.poses;
                s.head = result.isRefinement ? K ("2차 잔차 보정을 쓰고 있어요") : K ("새 측정값을 쓰고 있어요");
                say (usedNote);
                if (result.calibration.applied && result.calibration.hasZero)
                    say (K ("헤드트래킹도 이 자리에 맞춰 켰어요."));
                else if (askForZero)
                    say (K ("웹캠에도 이 자리를 알려 주세요. 그대로 앉아 아래를 누르면 돼요."));
                break;
        }
        return s;
    }

    const double t = elapsed.load();
    if (t == -2.0 || running == Job::analyze || t < 0.0)
    {
        s.head = t == -2.0 ? K ("계산하고 있어요") : running == Job::analyze ? K ("녹음을 읽고 있어요") : K ("준비하고 있어요");
        say (t == -2.0 && mode == Mode::poses8 ? K ("10초쯤 걸려요.") : K ("잠시만 기다려 주세요."));
        return s;
    }

    if (running == Job::scanPlay || running == Job::scanUsb)
    {
        s.poses = 0;
        const auto ss = xtc::meas::ContinuousScanSpec::make (juce::jmin (waitSec, 6.0), running == Job::scanUsb);
        if (t < ss.wait)
        {
            s.head = (running == Job::scanPlay ? K ("녹음을 켜고 ") : juce::String()) + K ("정면을 보세요");
            say (juce::String (juce::jmax (1, (int) std::ceil (ss.wait - t))) + K ("초 뒤에 시작해요."));
            return s;
        }
        const int f = scanFrameNow.load();
        if (f < 0)
        {
            s.head = K ("정면에서 잠시 멈춰 주세요");
            say (K ("시작 정면 기준음을 재고 있어요. 신호음이 두 번 울리면 천천히 움직여 주세요."));
        }
        else if (f < ss.frames)
        {
            s.head = K ("천천히 좌우·앞뒤로 움직여 주세요");
            say (K ("한 자세마다 1~2초씩 잠시 멈추듯 천천히 움직이면 더 촘촘하게 수집돼요 (")
                 + juce::String (f + 1) + " / " + juce::String (ss.frames) + ").");
        }
        else
        {
            s.head = K ("정면으로 돌아와 멈춰 주세요");
            say (K ("마무리 정면 기준음을 재고 있어요. 곧 끝나요."));
        }
        return s;
    }
    if (running == Job::refinePlay || running == Job::refineUsb)
    {
        s.poses = 2;
        xtc::closedloop::ClosedLoopSpec cl;
        cl.wait = (running == Job::refineUsb) ? juce::jmin (waitSec, 3.0) : waitSec;
        if (t < cl.wait)
        {
            s.head = (running == Job::refinePlay ? K ("녹음을 켜고 ") : juce::String()) + K ("정면을 보세요");
            say (juce::String (juce::jmax (1, (int) std::ceil (cl.wait - t))) + K ("초 뒤에 2차 보정 신호를 재생해요."));
            return s;
        }
        const int k = t >= cl.startL (1) - 0.5 ? 1 : 0;
        s.pose = t >= cl.cueAt (1) ? 2 : k;
        s.poseDone = (float) juce::jlimit (0.0, 1.0, (t - (k == 0 ? cl.wait : cl.cueAt (0))) / cl.period());
        s.head = s.pose >= 2 ? K ("다 됐어요") : K ("정면에서 가만히 계세요");
        say (s.pose >= 2 && running == Job::refinePlay ? K ("이제 녹음을 멈추고 녹음 파일을 열어 주세요.")
                                                       : K ("현재 필터를 통과한 소리로 남은 잔차를 정밀 측정하고 있어요."));
        return s;
    }

    const bool staged = guided.load(), byWebcam = staged && guidedByCam.load();
    const bool byHand = running == Job::play || running == Job::checkPlay;                               // a recorder on its own
    const auto stage = (GuidedStage) guidedStage.load();
    if (staged ? guidedStage.load() <= (int) GuidedStage::waitStart : t < seq.wait)
    {
        s.head = (byHand ? K ("녹음을 켜고 ") : juce::String()) + (mode == Mode::check ? K ("가만히 계세요") : K ("정면을 보세요"));
        say (juce::String (juce::jmax (1, (int) std::ceil (seq.wait - t))) + K ("초 뒤에 시작해요."));
        if (camMissing.load())
            say (K ("웹캠이 연결되어 있지 않아 말과 시간에 맞춰 재요."), true);
        return s;
    }

    const int k = juce::jlimit (0, seq.positions - 1, staged ? guidedZone.load() : seq.poseAt (t));
    if (guidedStopped.load())
    {
        s.pose = k;
        s.head = K ("재지 못했어요");
        return s;
    }
    if (staged ? stage == GuidedStage::finishing : t >= seq.cueAt (seq.positions - 1))
    {
        s.pose = s.poses;
        s.head = K ("다 됐어요");
        if (byHand) say (K ("이제 녹음을 멈추세요."));
        return s;
    }

    s.pose = k;
    bool sounding = false, after = false;
    if (staged)
    {
        const double sound = 0.62 + 2.0 * seq.sweepSec + seq.gapLRSec + (seq.brisk ? seq.afterSec() + 0.15 : 1.05);       // from the lock to the end of the silence behind it
        sounding = stage >= GuidedStage::lockingZone && stage <= GuidedStage::sweepingR;
        after    = stage == GuidedStage::postTail;
        s.poseDone = stage == GuidedStage::guidingPose ? 0.2f * guidedHeld.load() : (float) juce::jlimit (0.2, 1.0, 0.2 + 0.8 * guidedStageSec.load() / sound);
    }
    else
    {
        const double from = k == 0 ? seq.wait : seq.cueAt (k - 1), to = seq.cueAt (k);
        sounding = t >= seq.startL (k) - 0.3 && t < seq.startR (k) + seq.sweepSec;
        after    = t >= seq.startR (k) + seq.sweepSec;
        s.poseDone = (float) juce::jlimit (0.0, 1.0, (t - from) / (to - from));
    }

    if (mode == Mode::check)
    {
        s.head = K ("가만히 계세요");
        say (K ("지금 귀에 들리는 소리를 그대로 재고 있어요."));
    }
    else if (sounding)
    {
        s.head = K ("움직이지 마세요");
        say (K ("측정음이 나오고 있어요."));
    }
    else if (after && staged && ! byHand)
    {
        s.head = K ("그대로 계세요");
        say (K ("잘 담겼는지 보고 있어요."));
    }
    else if (after)
    {
        s.head = K ("좋아요");
        say (k + 1 < seq.positions ? K ("다음 자세로 갈게요.") : K ("거의 끝났어요."));
    }
    else
    {
        const auto again = (xtc::meas::Again) guidedAgain.load();
        const bool still = mode == Mode::front2 && k > 0;
        s.head = again != xtc::meas::Again::no ? K ("그대로 한 번 더 잴게요") : still ? K ("그대로 계세요") : K (kPoses[k].say);
        say (again == xtc::meas::Again::broken ? K ("소리가 잠깐 끊겼어요.") : again == xtc::meas::Again::moved ? K ("재는 사이에 머리가 움직였어요.")
             : again == xtc::meas::Again::loud ? K ("소리가 너무 크게 담겼어요.") : again == xtc::meas::Again::drowned ? K ("다른 소리가 섞였어요.")
             : still ? K ("같은 자세로 한 번 더 재요.") : K (kPoses[k].more));
        if (byWebcam)
        {
            const auto hint = poseHint (k);
            say (hint.text, hint.warn);
        }
    }

    if (byWebcam && stage == GuidedStage::guidingPose && guidedSeen.load())
    {
        using Axis = xtc::meas::PoseAxis;
        const auto target = xtc::meas::targetSpecForZone (seq.protocol, k);
        s.gauge = true;
        s.onTarget = guidedOnTarget.load();
        s.held = guidedHeld.load();
        s.from = target.minVal;
        s.to = target.maxVal;
        s.lowEnd = K ("왼쪽");
        s.highEnd = K ("오른쪽");
        s.low = -22.0f;
        s.high = 22.0f;
        s.value = guidedX.load();
        if (target.axis == Axis::yawLeft || target.axis == Axis::yawRight)
        {
            s.low = -26.0f;
            s.high = 26.0f;
            s.value = guidedYaw.load();
        }
        else if (target.axis == Axis::leanFwd)
        {
            s.lowEnd = K ("뒤");
            s.highEnd = K ("앞");
            s.low = -6.0f;
            s.high = k == xtc::meas::Sequence::kDeskPose ? 80.0f : 26.0f;
            s.value = guidedZ.load();
        }
        else if (target.axis == Axis::recline)
        {
            s.lowEnd = K ("아래");
            s.highEnd = K ("위");
            s.low = -24.0f;
            s.high = 6.0f;
            s.value = guidedY.load();
        }
        else if (target.axis == Axis::front)
        {
            s.from = -target.maxCrossX;
            s.to = target.maxCrossX;
        }
    }
    return s;
}

void MeasurePanel::showScene (const Scene& s)
{
    shownForPicture = std::make_unique<Scene> (s);
    repaint();
}

void MeasurePanel::pretendUsbRecorder (bool there)
{
    lookedMs = juce::Time::currentTimeMillis() + 60000;
    usbRecorder = there;
    setMode (mode);
}

void MeasurePanel::refresh()
{
    const auto s = sceneNow();
    juce::String now = s.head;
    auto add = [&now] (float v, float step) { now << ' ' << (int) std::lround (v / step); };
    for (const auto& n : s.notes) now << '|' << n.text << (int) n.warn;
    now << '|' << s.poses << ' ' << s.pose << ' ' << s.numbers << (int) s.gauge << (int) s.onTarget << statusLine() << webcamNote().text;
    add (s.poseDone, 0.005f); add (s.value, 0.1f); add (s.held, 0.02f);
    for (const float v : s.number) add (v, 0.1f);
    if (now != drawn)
    {
        drawn = now;
        repaint();
    }
}

//==============================================================================
void MeasurePanel::paint (juce::Graphics& g)
{
    const float x0 = (float) kEdge, x1 = (float) leftEnd, w = x1 - x0;
    if (! log.isVisible())
    {
        const auto s = shownForPicture != nullptr ? *shownForPicture : sceneNow();
        const float headBase = down (100.0f);
        ui::sayIn (g, ui::font (24.0f).withExtraKerningFactor (-0.015f), ui::ink(), s.head, x0, headBase, w);
        float y = headBase + 22.0f * scale;
        if (s.numbers > 0)
        {
            const float step = juce::jmin (132.0f, w / 3.0f), base = headBase + 30.0f * scale;
            const float numOff = 33.0f * scale;
            for (int b = 0; b < s.numbers; ++b)
            {
                const float x = x0 + (float) b * step;
                ui::say (g, ui::font (12.0f), ui::sub(), s.numberName[b], x, base);
                const float nw = ui::say (g, ui::font (30.0f, Weight::light).withExtraKerningFactor (-0.025f), ui::ink(), ui::number (s.number[b], 1), x, base + numOff);
                ui::say (g, ui::font (12.5f), ui::sub(), "dB", x + nw + 4.0f, base + numOff);
            }
            y = base + numOff + 16.0f * scale;
        }
        for (const auto& n : s.notes)
        {
            if (n.warn)
                ui::warnDot (g, x0 - 13.0f, y + 14.0f, 13.0f);
            y += ui::sayBlock (g, 13.0f, n.warn ? ui::ink() : ui::sub(), n.text, { x0, y, w, 20.0f }, 1.6f) + 4.0f;
        }
        const bool showLiveRadar   = worker.joinable() && (running == Job::scanPlay || running == Job::scanUsb) && elapsed.load() >= 0.0;
        const bool showResultRadar = ! worker.joinable() && outcome == Outcome::measured && result.isContinuousScan && ! result.scanPoints.empty();
        if (showLiveRadar || showResultRadar)
        {
            const float rTop = juce::jmax (y + 6.0f, down (218.0f));
            const float rBot = down (320.0f);
            if (rBot - rTop >= 48.0f)
                paintScanRadar (g, rTop, rBot - rTop);
        }
        else
        {
            if (s.gauge)
                paintGauge (g, s, down (212.0f));
            if (s.poses > 0 && s.numbers == 0)
                paintPoses (g, s, down (270.0f));
        }
    }

    const float bottom = (float) getHeight() - 35.0f;
    ui::sayIn (g, ui::font (12.5f), ui::sub(), statusLine(), x0, bottom, (float) logButton.getX() - x0 - 20.0f);
    if (profileNameEdit.isVisible())
    {
        g.setColour (ui::line());
        g.fillRect ((float) profileNameEdit.getX(), (float) profileNameEdit.getBottom() - 1.0f, (float) profileNameEdit.getWidth(), 1.0f);
    }

    cameraView.paint (g, pictureArea, nullptr, camFollows ? pose.faceBox : nullptr);
    const float right = pictureArea.getX(), column = (float) (getWidth() - kEdge) - right;
    if (! cameraView.hasPicture() && (! camOn || xtc::ht::cameraDelivers (pose)))
        ui::say (g, ui::font (12.5f), ui::sub(), camOn ? K ("카메라를 여는 중이에요") : K ("켜면 여기에 보여요"), pictureArea.getCentreX(), pictureArea.getCentreY() + 4.0f, 0.5f);
    const auto note = webcamNote();
    const float top = (float) camSwitch.getBottom() + 10.0f;
    if (note.warn)
        ui::warnDot (g, right - 13.0f, top + 13.0f, 12.5f);
    ui::sayBlock (g, 12.5f, ui::sub(), note.text, { right, top, column, 44.0f }, 1.6f);
}

// A line with the wanted stretch marked, the head on it as a dot, and a ring that closes while the head is still
void MeasurePanel::paintGauge (juce::Graphics& g, const Scene& s, float y)
{
    const float x0 = (float) kEdge, w = (float) leftEnd - x0;
    auto at = [&] (float v) { return x0 + w * juce::jlimit (0.0f, 1.0f, (v - s.low) / (s.high - s.low)); };
    const juce::Rectangle<float> wanted (at (s.from), y - 10.0f, at (s.to) - at (s.from), 20.0f);
    g.setColour (ui::line());
    g.fillRect (x0, y - 1.0f, w, 2.0f);
    g.setColour (ui::wash());
    g.fillRoundedRectangle (wanted, 2.0f);
    g.setColour (ui::ink());
    g.fillRect (wanted.withSizeKeepingCentre (wanted.getWidth(), 2.0f));
    ui::say (g, ui::font (11.5f), ui::mute(), s.lowEnd, x0, y + 21.0f);
    ui::say (g, ui::font (11.5f), ui::mute(), s.highEnd, x0 + w, y + 21.0f, 1.0f);

    const float x = juce::jlimit (x0 + 7.0f, x0 + w - 7.0f, at (s.value));
    g.setColour (ui::bg());
    g.fillEllipse (x - 9.0f, y - 9.0f, 18.0f, 18.0f);
    g.setColour (ui::accent());
    g.fillEllipse (x - 6.5f, y - 6.5f, 13.0f, 13.0f);
    if (s.held > 0.01f)
    {
        juce::Path ring;
        ring.addCentredArc (x, y, 11.5f, 11.5f, 0.0f, 0.0f, juce::MathConstants<float>::twoPi * juce::jmin (1.0f, s.held), true);
        g.strokePath (ring, juce::PathStrokeType (2.0f));
    }
}

void MeasurePanel::paintPoses (juce::Graphics& g, const Scene& s, float y)
{
    const float x0 = (float) kEdge, w = ((float) leftEnd - x0 - 8.0f * (float) (s.poses - 1)) / (float) s.poses;
    const auto f = ui::font (11.5f);
    auto name = [&s, this] (int i)
    {
        if (s.poses >= xtc::meas::Sequence::kDeskPose) return K (kPoses[juce::jlimit (0, (int) std::size (kPoses) - 1, i)].name);
        if (s.poses != 2) return juce::String (i + 1);
        return mode == Mode::check ? (i == 0 ? K ("첫 번째") : K ("두 번째")) : (i == 0 ? K ("정면") : K ("정면, 한 번 더"));
    };
    bool all = true;
    for (int i = 0; i < s.poses; ++i) all = all && ui::textWidth (f, name (i)) <= w + 4.0f;
    for (int i = 0; i < s.poses; ++i)
    {
        const float x = x0 + (float) i * (w + 8.0f);
        g.setColour (i < s.pose ? ui::ink() : ui::line());
        g.fillRect (x, y - 1.0f, w, 2.0f);
        if (i == s.pose)
        {
            g.setColour (ui::accent());
            g.fillRect (x, y - 1.0f, w * s.poseDone, 2.0f);
        }
        if (all)
            ui::say (g, f, i == s.pose ? ui::ink() : s.pose < 0 || i < s.pose ? ui::sub() : ui::mute(), name (i), x, y + 22.0f);
        else if (i == s.pose)          // too narrow for all of them: only the one that counts
            ui::say (g, f, ui::ink(), name (i), juce::jmin (x, (float) leftEnd - ui::textWidth (f, name (i))), y + 22.0f);
    }
}

void MeasurePanel::paintScanRadar (juce::Graphics& g, float y, float h)
{
    const float x0 = (float) kEdge, w = (float) leftEnd - x0;
    const juce::Rectangle<float> box (x0, y, w, h);
    g.setColour (ui::wash().withMultipliedAlpha (0.55f));
    g.fillRoundedRectangle (box, 6.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (box, 6.0f, 1.0f);

    // Map x in [-28, +28] cm horizontally, z in [-18, +38] cm vertically (+z toward speakers at top)
    auto ptAt = [&] (float rx, float rz) -> juce::Point<float>
    {
        const float nx = juce::jlimit (0.04f, 0.96f, 0.5f + rx / 56.0f);
        const float nz = juce::jlimit (0.08f, 0.92f, 1.0f - (rz + 18.0f) / 56.0f);
        return { box.getX() + nx * box.getWidth(), box.getY() + nz * box.getHeight() };
    };
    const auto origin = ptAt (0.0f, 0.0f);
    g.setColour (ui::line());
    g.drawHorizontalLine (juce::roundToInt (origin.y), box.getX() + 10.0f, box.getRight() - 10.0f);
    g.drawVerticalLine   (juce::roundToInt (origin.x), box.getY() + 8.0f,  box.getBottom() - 8.0f);
    ui::say (g, ui::font (10.5f), ui::mute(), K ("스피커 방향"), box.getCentreX(), box.getY() + 14.0f, 0.5f);
    ui::say (g, ui::font (10.5f), ui::mute(), K ("좌"), box.getX() + 8.0f, origin.y - 4.0f);
    ui::say (g, ui::font (10.5f), ui::mute(), K ("우"), box.getRight() - 8.0f, origin.y - 4.0f, 1.0f);

    g.setColour (ui::ink().withMultipliedAlpha (0.45f));
    g.drawEllipse (origin.x - 4.0f, origin.y - 4.0f, 8.0f, 8.0f, 1.2f);

    if (worker.joinable())
    {
        std::vector<std::pair<float, float>> dots;
        {
            const std::lock_guard<std::mutex> lk (scanLock);
            dots = liveScanDots;
        }
        g.setColour (ui::ink().withMultipliedAlpha (0.45f));
        for (const auto& d : dots)
        {
            const auto p = ptAt (d.first, d.second);
            g.fillEllipse (p.x - 2.5f, p.y - 2.5f, 5.0f, 5.0f);
        }
        if (scanLiveSeen.load())
        {
            const auto cur = ptAt (scanLiveX.load(), scanLiveZ.load());
            g.setColour (ui::accent());
            g.fillEllipse (cur.x - 5.0f, cur.y - 5.0f, 10.0f, 10.0f);
        }
    }
    else
    {
        g.setColour (ui::accent());
        for (const auto& d : result.scanPoints)
        {
            const auto p = ptAt (d.first, d.second);
            g.fillEllipse (p.x - 3.5f, p.y - 3.5f, 7.0f, 7.0f);
        }
    }
}

void MeasurePanel::resized()
{
    // The columns of the main screen, the strip at the bottom that the editor draws a line over
    const int column = juce::jlimit (300, 360, juce::roundToInt (0.306f * (float) getWidth()));
    rightStart = getWidth() - kEdge - column;
    leftEnd = rightStart - 48;
    scale = juce::jlimit (0.7f, 1.15f, ((float) getHeight() - 140.0f) / 410.0f);

    int x = kEdge;
    for (int i = 0; i < 5; ++i)
        x = ui::placeWords (modeButtons[i], x, kTabs) + 16;

    pictureArea = { (float) rightStart, 24.0f, (float) column, (float) column * 9.0f / 16.0f };
    camSwitch.setBounds (rightStart, (int) pictureArea.getBottom() + 14, camSwitch.idealWidth(), 28);
    ui::placeWords (logButton, getWidth() - kEdge, getHeight() - 40, true);

    const int top = (int) down (100.0f) - 24, row = (int) down (336.0f);
    log.setBounds (kEdge, top, leftEnd - kEdge, row - 18 - top);
    if (namingProfile)
    {
        const int saveW = 84, cancelW = 84;
        const int editW = juce::jmax (140, leftEnd - kEdge - saveW - cancelW - 16);
        profileNameEdit.setBounds (kEdge, row + 2, editW, 32);
        profileSaveButton.setBounds (kEdge + editW + 8, row, saveW, 36);
        profileCancelButton.setBounds (kEdge + editW + 8 + saveW + 8, row, cancelW, 36);
    }
    else
    {
        x = kEdge;
        int curRow = row;
        auto placeWrap = [&] (juce::TextButton& b)
        {
            if (! b.isVisible()) return;
            const int bw = juce::jmax (104, (int) std::ceil (ui::textWidth (ui::font (12.5f, Weight::medium), b.getButtonText())) + 34);
            if (x > kEdge && x + bw > leftEnd)
            {
                x = kEdge;
                curRow += 44;
            }
            x = placeButton (b, x, curRow);
        };
        for (auto* b : { &useButton, &newProfileButton, &previewButton, &zeroButton, &doneButton, usbReady() ? &usbButton : &startButton, usbReady() ? &startButton : &usbButton, &clearRefineButton, &stopButton })
            placeWrap (*b);
        // [녹음 파일 열기] comes first once there is a recording to open
        if (outcome == Outcome::played) { placeWrap (openButton); placeWrap (againButton); }
        else                            { placeWrap (againButton); placeWrap (openButton); }
    }
}

int MeasurePanel::placeButton (juce::TextButton& b, int x, int y)
{
    if (! b.isVisible()) return x;
    const int w = juce::jmax (104, (int) std::ceil (ui::textWidth (ui::font (12.5f, Weight::medium), b.getButtonText())) + 34);
    b.setBounds (x, y, w, 36);
    return x + w + 8;
}

void MeasurePanel::showLog (bool show)
{
    log.setVisible (show);
    logButton.setButtonText (show ? K ("기록 닫기") : K ("자세한 기록"));
    resized();
    repaint();
}

void MeasurePanel::addLog (const juce::String& text)
{
    log.moveCaretToEnd();
    log.insertTextAtCaret ((log.isEmpty() ? juce::String() : juce::String ("\n")) + text);
    log.moveCaretToEnd();
}

void MeasurePanel::updateButtons()
{
    const bool busy = worker.joinable(), usable = hasResultToUse() && ! busy;
    const bool hasEars = proc.getMyEarsPositions() > 0 || ClearXtcProcessor::getMyEarsFile().existsAsFile();
    const bool atStart = ! busy && (outcome == Outcome::none || outcome == Outcome::stopped || outcome == Outcome::failed);
    for (int i = 0; i < 5; ++i)
    {
        const bool needEars = (i == (int) Mode::check || i == (int) Mode::refine);
        modeButtons[i].setEnabled (! busy && (! needEars || hasEars));
    }
    camSwitch.setEnabled (! busy);
    startButton.setVisible (atStart);
    usbButton.setVisible (atStart);
    startButton.setButtonText (usbReady() ? K ("따로 녹음해서 재기") : K ("시작"));
    usbButton.setButtonText (usbReady() ? K ("시작") : K ("USB 마이크로 시작"));
    ui::style (startButton, usbReady() ? Kind::quiet : Kind::filled);
    ui::style (usbButton, usbReady() ? Kind::filled : Kind::quiet);
    openButton.setVisible (atStart || (! busy && outcome == Outcome::played));
    ui::style (openButton, outcome == Outcome::played ? Kind::filled : Kind::quiet);
    clearRefineButton.setVisible (atStart && mode == Mode::refine && proc.hasClosedLoopRefinement());
    ui::style (clearRefineButton, Kind::quiet);
    stopButton.setVisible (busy);
    if (! usable) namingProfile = false;
    useButton.setButtonText (result.isRefinement ? K ("이 보정 쓰기") : K ("이 측정값 쓰기"));
    useButton.setVisible (usable && ! namingProfile);
    newProfileButton.setVisible (usable && hasEars && ! namingProfile && ! result.isRefinement);
    previewButton.setVisible (usable && hasEars && ! namingProfile);
    profileNameEdit.setVisible (usable && namingProfile);
    profileSaveButton.setVisible (usable && namingProfile);
    profileCancelButton.setVisible (usable && namingProfile);
    zeroButton.setVisible (! busy && outcome == Outcome::inUse && askForZero && onZeroHere != nullptr);
    doneButton.setVisible (! busy && (outcome == Outcome::inUse || outcome == Outcome::checked) && onDone != nullptr);
    ui::style (doneButton, zeroButton.isVisible() ? Kind::quiet : Kind::filled);
    againButton.setVisible (! busy && ! atStart && ! namingProfile);
    resized();
}

void MeasurePanel::chooseRecording()
{
    if (worker.joinable()) return;
    const auto newest = newestRecorderWav();
    const auto from = newest != juce::File() ? newest : juce::File::getSpecialLocation (juce::File::userDocumentsDirectory);
    chooser = std::make_unique<juce::FileChooser> (K ("녹음한 WAV 파일을 고르세요"), from, "*.wav;*.WAV");
    juce::Component::SafePointer<MeasurePanel> safe (this);
    chooser->launchAsync (juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles,
                          [safe] (const juce::FileChooser& fc)
                          {
                              if (safe != nullptr && fc.getResult() != juce::File())
                                  safe->analyzeFile (fc.getResult());
                          });
}

void MeasurePanel::analyzeFile (const juce::File& wav)
{
    start (Job::analyze, wav);
}

void MeasurePanel::start (Job job, const juce::File& wav)
{
    if (worker.joinable()) return;
    // Keep the live pending-reftpl.bin captured during Job::play alive when opening that recording via Job::analyze
    const bool afterPlay = (job == Job::analyze && outcome == Outcome::played && pendingTplActive.load());
    const int64_t playedMs = afterPlay ? lastPlayedSessionMs : 0;
    if (! afterPlay)
        cancelPendingTplIfUnused();
    else
        lastPlayedSessionMs = 0;
    setPreviewing (false);
    shownForPicture.reset();
    if (job != Job::analyze)
        seq = sequenceFor (mode, job == Job::live);
    cancel = false; finished = false; elapsed = -1.0;
    guided = false; guidedStage = -1; guidedZone = -1; guidedStageSec = 0.0;
    guidedHeld = 0.0f; guidedX = 0.0f; guidedY = 0.0f; guidedZ = 0.0f; guidedYaw = 0.0f;
    guidedOnTarget = false; guidedSeen = false; camMissing = false;
    guidedByCam = false; guidedAgain = 0; guidedStopped = false;
    scanFrameNow = -2; scanLiveX = 0.0f; scanLiveZ = 0.0f; scanLiveSeen = false;
    {
        const std::lock_guard<std::mutex> lk (scanLock);
        liveScanDots.clear();
    }
    running = job;
    outcome = Outcome::none;
    namingProfile = false;
    result = {};
    resultFile = juce::File();
    applied = false;
    log.clear();
    if (job == Job::analyze)
        addLog (K ("녹음 파일: ") + wav.getFullPathName());
    worker = std::thread ([this, job, wav, playedMs] { work (job, wav, playedMs); });
    updateButtons();
    refresh();
}

bool MeasurePanel::pollJob()
{
    if (! worker.joinable()) return true;
    if (! finished.load()) return false;
    worker.join();
    guided = false;
    {
        const std::lock_guard<std::mutex> l (handoverLock);
        result = std::move (handover);
        handover = {};
    }
    resultFile = result.file;
    addLog (result.log);
    outcome = result.error.isNotEmpty() ? (cancel.load() ? Outcome::stopped : Outcome::failed)
            : result.checked            ? Outcome::checked
            : result.file != juce::File() ? Outcome::measured : Outcome::played;
    if (outcome == Outcome::played)
        lastPlayedSessionMs = result.playedSessionMs;
    else if (outcome == Outcome::stopped || outcome == Outcome::failed || ! result.keepPendingTpl)
        cancelPendingTplIfUnused();
    updateButtons();
    refresh();
    return true;
}

void MeasurePanel::clearRefinement()
{
    if (worker.joinable()) return;
    setPreviewing (false);
    if (proc.clearClosedLoopRefinement())
    {
        addLog (K ("2차 잔차 보정을 지우고 원본 1차 필터로 되돌렸어요."));
        if (onProfileChanged) onProfileChanged();
    }
    updateButtons();
    refresh();
}

void MeasurePanel::useMeasurement()
{
    if (! hasResultToUse() || worker.joinable()) return;
    setPreviewing (false);
    const auto target = ClearXtcProcessor::getMyEarsFile();
    if (result.isRefinement)
    {
        if (target == juce::File() || ! resultFile.existsAsFile()
            || ! xtc::profiles::copyFileAtomic (std::filesystem::u8path (U (resultFile.getFullPathName())),
                                                std::filesystem::u8path (U (target.getFullPathName())), true))
        {
            result.error = K ("2차 보정 파일을 저장하지 못했어요. 폴더의 권한을 확인해 주세요.");
            addLog (result.error);
            outcome = Outcome::failed;
            updateButtons();
            refresh();
            return;
        }
        applied = true;
        proc.notifyEarsFileReplaced();
        proc.syncActiveEarProfile();
        outcome = Outcome::inUse;
        askForZero = false;
        usedNote = K ("원본 측정과 다중 자세는 그대로 유지되며, 2차 보정 탭에서 언제든 원복할 수 있어요.");
        addLog (K ("2차 잔차 보정 적용 완료: ") + target.getFullPathName());
        if (onProfileChanged) onProfileChanged();
        updateButtons();
        refresh();
        return;
    }
    if (target != juce::File() && target.existsAsFile())
        target.copyFileTo (resultFile.getSiblingFile (K ("이전 측정값.xtch")));
    xtc::meas::Adopted how;
    if (target == juce::File() || ! resultFile.existsAsFile() || ! installFile (resultFile, target, how))
    {
        result.error = K ("귀 측정 파일을 저장하지 못했어요. 폴더의 권한을 확인해 주세요.");
        addLog (K ("저장하지 못한 파일: ") + target.getFullPathName());
        outcome = Outcome::failed;
        updateButtons();
        refresh();
        return;
    }
    applied = true;
    // Monotonic stamp bump + seat ears-id cache invalidation + immediate local reload
    proc.notifyEarsFileReplaced();
    outcome = Outcome::inUse;
    usedNote = how.keptPoses  ? K ("정면은 새로 잰 값으로, 움직였을 때는 전에 잰 값도 함께 써요.")
             : how.otherSetup ? K ("스피커 배치가 달라져서 정면만 맞춰요. 움직임까지 맞추려면 9자세로 재 주세요.") : K ("이제 이 값으로 소리를 맞춰요.");
    addLog (K ("귀 측정 파일을 바꿨어요: ") + target.getFullPathName());
    if (how.keptPoses || how.otherSetup)
        addLog (K (how.keptPoses ? "움직였을 때의 필터는 전에 잰 것을 이어 써요" : "움직였을 때의 필터는 뺐어요") + K (" (배치가 닮은 정도 ")
                + juce::String (juce::roundToInt (100.0 * how.match.similarity)) + K ("%, 좌우 도달 차이 ") + ui::number ((float) how.match.speakerLagUs, 0, true) + K (" us)."));

    auto cal = result.calibration;
    if (cal.applied && cal.hasZero)
    {
        // Only promote zeroFaceW/zeroYawDeg when its exact matching frontal refTpl is staged on disk
        const std::string sigFolderUtf8 = ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString();
        const std::string pendPath = xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolderUtf8);
        std::vector<float> tmpTpl (48 * 36);
        xtc::ht::RefFaceSize sz;
        bool haveMatchingTpl = pendingTplActive.load()
                            && xtc::ht::loadRefTemplateFile (tmpTpl.data(), tmpTpl.size(), pendPath, &sz);
        if (! haveMatchingTpl && result.tplFile.existsAsFile()
            && xtc::ht::loadRefTemplateFile (tmpTpl.data(), tmpTpl.size(), U (result.tplFile.getFullPathName()), &sz))
        {
            haveMatchingTpl = xtc::ht::saveRefTemplateFile (tmpTpl.data(), tmpTpl.size(), pendPath, sz);
        }
        if (! haveMatchingTpl)
            cal.hasZero = false;
    }
    if (cal.applied)
    {
        if (cal.hasZero)
        {
            pendingTplActive = false;
            lastPlayedSessionMs = 0;
        }
        else
            cancelPendingTplIfUnused();
        proc.applyUnifiedHeadTrackCalibration (true, cal.mirrorX, cal.newScale, cal.hasZero, cal.zeroCx, cal.zeroCy, cal.zeroFaceW, cal.zeroYawDeg);
        result.calibration.hasZero = cal.hasZero;
        addLog ((cal.hasZero ? K ("헤드트래킹의 영점을 맞추고 켰어요.") : K ("헤드트래킹을 켰어요. 영점은 그대로 둬요."))
                + (cal.scaleCalibrated ? K (" 거리 배율 ") + juce::String (cal.newScale, 2) : juce::String())
                + (cal.mirrorFlipped ? K (" 좌우 반전도 바로잡았어요.") : juce::String()));
    }
    askForZero = (! cal.applied || ! cal.hasZero) && ! result.old && proc.isHeadTrackingEnabled();
    if (result.autoGeomValid)
        proc.setSpeakerGeometry (result.autoSpkAngle, result.autoSpkDistCm, false, false);
    else if (result.frontItdAngleValid)
        proc.setSpeakerGeometry (result.frontItdAngle,
                                 how.otherSetup ? xtc::ht::kDefaultSpeakerDistCm : proc.getSpeakerDistCm(), false, false);
    else if (how.otherSetup || proc.isSpeakerGeometryManual())
        proc.setSpeakerGeometry (xtc::ht::kDefaultSpeakerHalfAngleDeg,
                                 how.otherSetup ? xtc::ht::kDefaultSpeakerDistCm : proc.getSpeakerDistCm(), false, false);
    proc.syncActiveEarProfile();
    if (onProfileChanged) onProfileChanged();
    updateButtons();
    refresh();
}

void MeasurePanel::beginNewProfileSave()
{
    if (! hasResultToUse() || worker.joinable()) return;
    const auto st = proc.getEarProfiles();
    const std::string suggested = xtc::profiles::makeUniqueName (st, "\xED\x94\x84\xEB\xA1\x9C\xED\x95\x84 " + std::to_string (st.list.size() + 1));
    namingProfile = true;
    profileNameEdit.setText (juce::String::fromUTF8 (suggested.c_str()), false);
    updateButtons();
    profileNameEdit.grabKeyboardFocus();
    profileNameEdit.selectAll();
    repaint();
}

void MeasurePanel::saveAsNewProfile()
{
    if (! hasResultToUse() || worker.joinable()) return;
    const auto desired = profileNameEdit.getText().trim();
    if (desired.isEmpty())
    {
        profileNameEdit.grabKeyboardFocus();
        return;
    }
    setPreviewing (false);
    namingProfile = false;

    // 1. Preserve the previously active listener's ears & zero BEFORE installing the new listener's measurement!
    proc.syncActiveEarProfile();

    const auto target = ClearXtcProcessor::getMyEarsFile();
    if (target == juce::File() || ! resultFile.existsAsFile()
        || ! xtc::profiles::copyFileAtomic (std::filesystem::u8path (U (resultFile.getFullPathName())),
                                            std::filesystem::u8path (U (target.getFullPathName())), true))
    {
        result.error = K ("새 프로필의 귀 측정 파일을 저장하지 못했어요. 폴더의 권한을 확인해 주세요.");
        addLog (K ("저장하지 못한 파일: ") + target.getFullPathName());
        outcome = Outcome::failed;
        updateButtons();
        refresh();
        return;
    }
    // Seed a clean single-sitting room-history.bin for this brand-new listener profile so the previous listener's history never leaks in
    const auto histFile = target.getSiblingFile ("room-history.bin");
    xtc::meas::appendRoomHistoryFromXtch (U (histFile.getFullPathName()), U (target.getFullPathName()),
                                          juce::Time::currentTimeMillis(), true);
    applied = true;
    proc.notifyEarsFileReplaced();

    const std::string sigFolderUtf8 = ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString();
    auto cal = result.calibration;
    if (cal.applied && cal.hasZero)
    {
        const std::string pendPath = xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolderUtf8);
        std::vector<float> tmpTpl (48 * 36);
        xtc::ht::RefFaceSize sz;
        bool haveMatchingTpl = pendingTplActive.load()
                            && xtc::ht::loadRefTemplateFile (tmpTpl.data(), tmpTpl.size(), pendPath, &sz);
        if (! haveMatchingTpl && result.tplFile.existsAsFile()
            && xtc::ht::loadRefTemplateFile (tmpTpl.data(), tmpTpl.size(), U (result.tplFile.getFullPathName()), &sz))
        {
            haveMatchingTpl = xtc::ht::saveRefTemplateFile (tmpTpl.data(), tmpTpl.size(), pendPath, sz);
        }
        if (! haveMatchingTpl)
            cal.hasZero = false;
    }
    if (cal.applied && cal.hasZero)
    {
        pendingTplActive = false;
        lastPlayedSessionMs = 0;
        // Pass syncActiveProfileNow = false: profiles/index.txt still points at the previous listener until registerCurrentAsNewProfile()!
        proc.applyUnifiedHeadTrackCalibration (true, cal.mirrorX, cal.newScale, true, cal.zeroCx, cal.zeroCy, cal.zeroFaceW, cal.zeroYawDeg, false);
        result.calibration.hasZero = true;
    }
    else
    {
        // New listener without a paired webcam zero: clear previous listener's face templates & zero (room map stays shared!)
        cancelPendingTplIfUnused();
        xtc::profiles::clearActivePerListenerTemplates (sigFolderUtf8);
        proc.clearHeadTrackZeroForProfile();
        result.calibration.hasZero = false;
    }

    if (result.autoGeomValid)
        proc.setSpeakerGeometry (result.autoSpkAngle, result.autoSpkDistCm, false, false);
    else if (result.frontItdAngleValid)
        proc.setSpeakerGeometry (result.frontItdAngle, xtc::ht::kDefaultSpeakerDistCm, false, false);

    juce::String profErr;
    if (! proc.registerCurrentAsNewProfile (desired, profErr))
    {
        result.error = profErr.isNotEmpty() ? profErr : K ("새 프로필을 저장하지 못했어요.");
        addLog (result.error);
        outcome = Outcome::failed;
        updateButtons();
        refresh();
        return;
    }
    if (onProfileChanged) onProfileChanged();

    outcome = Outcome::inUse;
    usedNote = K ("'") + proc.getActiveEarProfileName() + K ("' 프로필로 저장하고 바로 적용했어요.");
    addLog (K ("새 프로필 저장: ") + proc.getActiveEarProfileName() + K (" (") + target.getFullPathName() + K (")"));
    askForZero = (! cal.applied || ! cal.hasZero) && ! result.old && proc.isHeadTrackingEnabled();
    updateButtons();
    refresh();
}

//==============================================================================
void MeasurePanel::work (Job job, juce::File wav, int64_t playedSessionMs)
{
    using namespace xtc::meas;
    Sequence runSeq = seq;
    Finished out;
    auto& text = out.log;
    auto finish = [&]
    {
        text = text.trimEnd();
        {
            const std::lock_guard<std::mutex> l (handoverLock);
            handover = out;
        }
        finished = true;
    };
    auto fail = [&] (const juce::String& why)
    {
        text << why;
        out.error = why;
        finish();
    };

    const std::string sigFolderUtf8   = ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString();
    const std::string poseSessionPath = xtc::ht::measurePoseSessionFilePathUtf8 (sigFolderUtf8);
    const std::string poseHistoryPath = xtc::ht::measurePoseHistoryFilePathUtf8 (sigFolderUtf8);
    const std::string liveVerifyHistPath = xtc::ht::liveVerifyHistoryFilePathUtf8 (sigFolderUtf8);

    std::vector<std::vector<float>> rec;
    double fs = 0.0;
    juce::File recordDir;
    auto newRecordDir = [&]
    {
        recordDir = recordsRoot().getChildFile (juce::Time::getCurrentTime().formatted ("%Y%m%d-%H%M%S"));
        if (recordDir.exists()) recordDir = recordDir.getNonexistentSibling();
        recordDir.createDirectory();
    };

    xtc::ht::MeasurePoseSession liveSession;
    bool hasLiveSession = false;
    std::vector<ScanPoseSample> liveScanTraj;
    double scanFrontCxSum = 0.0, scanFrontCySum = 0.0, scanFrontFwSum = 0.0, scanFrontYawSum = 0.0;
    int    scanFrontRawCnt = 0;
    bool   scanMirrorAtCap = false;
    float  scanScaleAtCap  = 1.0f;
    const auto liveVerifyMetaFile = ClearXtcProcessor::getSignalFolder().getChildFile ("LucidField-live-verify.txt");
    const auto liveScanTrajFile   = ClearXtcProcessor::getSignalFolder().getChildFile ("LucidField-scan-traj.txt");
    xtc::closedloop::LiveVerifyPosture verifyPosture {};
    const int64_t wavModMs = (job == Job::analyze && wav.existsAsFile()) ? wav.getLastModificationTime().toMilliseconds() : 0;

    auto makeLiveClosedLoopOpts = [&] (const juce::File& earsFile)
    {
        xtc::closedloop::RuntimeDesignOpts opts;
        opts.highBandAllPass      = proc.isAllPassHighEnabled();
        opts.extendedBassTail     = true;
        opts.delay48k             = proc.isDeepBassEnabled() ? xtc::kDeepDelay48k : 384;
        opts.roomInvariantMix     = (double) proc.getRoomInvariantMix();
        opts.halfAngleDegOverride = (double) proc.getSpeakerHalfAngleDeg();
        opts.distCmOverride       = (double) proc.getSpeakerDistCm();
        if (earsFile != juce::File())
        {
            const auto hf = earsFile.getSiblingFile ("room-history.bin");
            if (hf.existsAsFile())
                opts.roomHistoryPathUtf8 = U (hf.getFullPathName());
        }
        return opts;
    };

    if (job == Job::scanPlay || job == Job::scanUsb)
    {
        const auto sSpec = ContinuousScanSpec::make (juce::jmin (waitSec, 6.0), job == Job::scanUsb);
        std::string err, inName;
        if (job == Job::scanUsb)
        {
            const auto want = env ("CLEARXTC_MEASURE_IN");
            inName = want.isNotEmpty() ? findDeviceName (true, U (want)) : findUsbRecorder();
            if (inName.empty())
                return fail (K (kNoUsbRecorder));
        }
        double lastTrajT = -1.0, lastDotT = -1.0;
        xtc::ht::PersistedConfig uncalZero {};
        bool haveUncalZero = false, snapshottedScanTpl = false;
        bool played = false;
        {
            MeasuringFlagLease flag;
            for (int waited = 0; waited < 350; waited += 10)
            {
                bool fromExt = false;
                const auto tel = proc.getLiveTelemetry (fromExt);
                if (! fromExt || (tel.flags & xtc::bridge::kFlagEngineNotRunning) != 0)
                    { juce::Thread::sleep (40); break; }
                if ((tel.flags & xtc::bridge::kFlagMeasuring) != 0)
                    { juce::Thread::sleep (30); break; }
                juce::Thread::sleep (10);
            }
            played = playCustomAndRecord (
                U (outputDevice()), inName,
                [&] (double fsOut, int chOut, std::vector<std::vector<float>>& chBuffers, std::string&)
                {
                    std::vector<float> bufL, bufR;
                    makeContinuousScanSequence (sSpec, fsOut, bufL, bufR, nullptr);
                    chBuffers.assign ((size_t) std::max (2, chOut), std::vector<float> (bufL.size(), 0.0f));
                    chBuffers[0] = std::move (bufL);
                    chBuffers[1] = std::move (bufR);
                    return true;
                },
                job == Job::scanUsb ? &rec : nullptr, &fs, err,
                [&] (double t)
                {
                    elapsed = t;
                    int fIdx = -1;
                    if (t < sSpec.wait) fIdx = -2;
                    else if (t < sSpec.scanBegin()) fIdx = -1;
                    else if (t < sSpec.closeStartL() - 0.5)
                        fIdx = juce::jlimit (0, sSpec.frames - 1, (int) ((t - sSpec.scanBegin()) / sSpec.framePeriod()));
                    else fIdx = sSpec.frames;
                    scanFrameNow = fIdx;

                    if (t - lastTrajT >= 0.030)
                    {
                        lastTrajT = t;
                        ScanPoseSample sp {};
                        sp.tSec = t;
                        xtc::ht::ControlBlock c {};
                        xtc::ht::PoseBlock p {};
                        if (proc.getHeadTrackState (c, p) && c.enabled != 0
                            && p.status == xtc::ht::kStatusTracking && (xtc::ht::nowEpochMs() - p.frameMs) < 700)
                        {
                            scanMirrorAtCap = (c.mirrorX != 0);
                            scanScaleAtCap  = std::clamp (c.acousticScaleFactor, 0.35f, 2.8f);
                            const bool inFrontAnchor = (t >= sSpec.openStartL() && t <= sSpec.openStartR() + sSpec.anchorSweepSec)
                                                    || (t >= sSpec.closeStartL() && t <= sSpec.closeStartR() + sSpec.anchorSweepSec);
                            if (inFrontAnchor && p.rawFaceW > 0.02f)
                            {
                                if (! snapshottedScanTpl && t >= sSpec.openStartL() + 0.25)
                                {
                                    proc.triggerHeadTrackPendingTemplateSnapshot();
                                    pendingTplActive = true;
                                    snapshottedScanTpl = true;
                                }
                                scanFrontCxSum  += p.rawCx;
                                scanFrontCySum  += p.rawCy;
                                scanFrontFwSum  += p.rawFaceW;
                                scanFrontYawSum += p.rawYawDeg;
                                ++scanFrontRawCnt;
                            }
                            const bool hasCalZero = (p.zeroCalibrated == xtc::ht::kZeroFits || p.zeroCalibrated == xtc::ht::kZeroInRoom)
                                                 && c.zeroFaceW > 0.02f;
                            if (! hasCalZero && ! haveUncalZero && p.rawFaceW > 0.02f && t >= sSpec.openStartL())
                            {
                                uncalZero.hasZero      = true;
                                uncalZero.zeroCx       = p.rawCx;
                                uncalZero.zeroCy       = p.rawCy;
                                uncalZero.zeroFaceW    = p.rawFaceW;
                                uncalZero.zeroYawDeg   = p.rawYawDeg;
                                uncalZero.cameraDistCm = xtc::ht::distanceByFaceCm (p.rawFaceW);
                                haveUncalZero = true;
                            }
                            const float refCy   = hasCalZero ? c.zeroCy : (haveUncalZero ? uncalZero.zeroCy : p.rawCy);
                            const float refFw   = hasCalZero ? c.zeroFaceW : (haveUncalZero ? uncalZero.zeroFaceW : std::max (0.02f, p.rawFaceW));
                            const float camDist = hasCalZero ? xtc::ht::webcamDistanceCm (p, c) : xtc::ht::distanceByFaceCm (refFw);
                            float rawX = p.xCm, rawZ = p.zCm, camYaw = p.yawDeg;
                            if (! hasCalZero && haveUncalZero)
                                xtc::ht::computeMetricPose (p.rawCx, p.rawFaceW, p.rawYawDeg, uncalZero,
                                                            c.mirrorX != 0, camDist, scanScaleAtCap, rawX, rawZ, camYaw);
                            const float roomYaw = camYaw + (float) xtc::lookingAtCameraDeg (rawX, rawZ, camDist);
                            xtc::ht::PosePrecisionBlock prec {};
                            const bool havePrec = hasCalZero && proc.getHeadTrackPrecision (prec) && std::abs (prec.captureEpochMs - p.frameMs) <= 50;
                            const float tz      = havePrec
                                                ? xtc::ht::trustedDepthConcordantCm (rawZ, camDist, roomYaw, prec.nodDeg,
                                                                                     prec.picBoxRatio, prec.zeroPicBoxRatio,
                                                                                     (prec.flags & 1u) != 0u)
                                                : xtc::ht::trustedDepthCm (rawZ, camDist, roomYaw);
                            const float zScale  = std::clamp (scanScaleAtCap, 0.75f, 1.10f);
                            const float zCurTr  = std::clamp (camDist - tz / zScale, 25.0f, std::max (320.0f, camDist + 140.0f));
                            sp.seen   = true;
                            sp.xCm    = xtc::ht::trustedLateralCm (rawX, rawZ, tz, p.rawCx, c.mirrorX != 0, scanScaleAtCap);
                            sp.yCm    = xtc::ht::computeHeightCmAtDepth (p.rawCy, zCurTr, refCy, camDist, scanScaleAtCap);
                            sp.zCm    = tz;
                            sp.yawDeg = roomYaw;
                        }
                        liveScanTraj.push_back (sp);
                        scanLiveSeen = sp.seen;
                        if (sp.seen)
                        {
                            scanLiveX = sp.xCm;
                            scanLiveZ = sp.zCm;
                            if (fIdx >= 0 && fIdx < sSpec.frames && t - lastDotT >= 0.22)
                            {
                                lastDotT = t;
                                const std::lock_guard<std::mutex> lk (scanLock);
                                if (liveScanDots.size() < 256)
                                    liveScanDots.emplace_back (sp.xCm, sp.zCm);
                            }
                        }
                    }
                }, &cancel);
        }
        if (! played)
            return fail (S (err));

        if (! liveScanTraj.empty())
            saveScanTrajectory (U (liveScanTrajFile.getFullPathName()), liveScanTraj);
        if (job == Job::scanPlay)
        {
            text << K ("45초 3D 연속 스캔 재생이 끝났어요. 녹음을 멈추고 녹음 파일을 열면 고밀도 3D 필터 맵을 만들어요.");
            finish();
            return;
        }
        if (rec.empty() || rec[0].empty())
            return fail (K (kNothingRecorded));
        newRecordDir();
        writeWav (U (recordDir.getChildFile (K ("녹음.wav")).getFullPathName()), fs, rec);
        if (! liveScanTraj.empty())
            saveScanTrajectory (U (recordDir.getChildFile (K (kScanTrajName)).getFullPathName()), liveScanTraj);
    }
    else if (job == Job::refinePlay || job == Job::refineUsb)
    {
        const auto curFile = ClearXtcProcessor::getMyEarsFile();
        RawFile baseRaw;
        if (curFile == juce::File() || ! curFile.existsAsFile() || ! readXtch (U (curFile.getFullPathName()), baseRaw))
            return fail (K ("2차 보정을 시작하려면 먼저 내 귀 측정 파일이 필요해요."));

        std::string err, inName;
        if (job == Job::refineUsb)
        {
            const auto want = env ("CLEARXTC_MEASURE_IN");
            inName = want.isNotEmpty() ? findDeviceName (true, U (want)) : findUsbRecorder();
            if (inName.empty())
                return fail (K (kNoUsbRecorder));
        }
        xtc::closedloop::ClosedLoopSpec clSpec;
        clSpec.wait = (job == Job::refineUsb) ? juce::jmin (waitSec, 3.0) : waitSec;
        bool played = false;
        {
            // CRITICAL: makeClosedLoopSequence pre-convolves with C0 -> audiodg MUST stay bypassed during sweep!
            MeasuringFlagLease flag;
            for (int waited = 0; waited < 350; waited += 10)
            {
                bool fromExt = false;
                const auto tel = proc.getLiveTelemetry (fromExt);
                if (! fromExt || (tel.flags & xtc::bridge::kFlagEngineNotRunning) != 0)
                    { juce::Thread::sleep (40); break; }
                if ((tel.flags & xtc::bridge::kFlagMeasuring) != 0)
                    { juce::Thread::sleep (30); break; }
                juce::Thread::sleep (10);
            }
            const auto clOpts = makeLiveClosedLoopOpts (curFile);
            played = playCustomAndRecord (
                U (outputDevice()), inName,
                [&] (double fsOut, int chOut, std::vector<std::vector<float>>& chBuffers, std::string& bErr)
                {
                    std::vector<float> bufL, bufR;
                    if (! xtc::closedloop::makeClosedLoopSequence (clSpec, fsOut, baseRaw, bufL, bufR, bErr, nullptr, clOpts))
                        return false;
                    chBuffers.assign ((size_t) std::max (2, chOut), std::vector<float> (bufL.size(), 0.0f));
                    chBuffers[0] = std::move (bufL);
                    chBuffers[1] = std::move (bufR);
                    return true;
                },
                job == Job::refineUsb ? &rec : nullptr, &fs, err,
                [&] (double t) { elapsed = t; }, &cancel);
        }
        if (! played)
            return fail (S (err));
        if (job == Job::refinePlay)
        {
            text << K ("2차 보정 신호 재생이 끝났어요. 녹음을 멈추고 녹음 파일을 열면 잔차를 계산해요.");
            finish();
            return;
        }
        if (rec.empty() || rec[0].empty())
            return fail (K (kNothingRecorded));
        newRecordDir();
        writeWav (U (recordDir.getChildFile (K ("녹음.wav")).getFullPathName()), fs, rec);
    }
    else if (job == Job::checkPlay || job == Job::checkUsb)
    {
        // Play raw sweeps WITHOUT MeasuringFlag so audiodg.exe keeps XTC + 120 Hz Head Tracking ACTIVE!
        xtc::closedloop::LiveVerifySpec vSpec;
        vSpec.wait = runSeq.wait;
        const Sequence vSeq = vSpec.toSequence();
        std::string err, inName;
        if (job == Job::checkUsb)
        {
            const auto want = env ("CLEARXTC_MEASURE_IN");
            inName = want.isNotEmpty() ? findDeviceName (true, U (want)) : findUsbRecorder();
            if (inName.empty())
                return fail (K (kNoUsbRecorder));
        }
        const auto voiceDir = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("clearxtc_lv_voice_v2");
        Prompts prompts;
        if (makeVoicePrompts (U (voiceDir.getFullPathName()), vSeq.wait, vSeq.positions, err, Protocol::liveVerify) > 0)
            loadPrompts (U (voiceDir.getFullPathName()), vSeq.positions, prompts);

        double sumX = 0, sumZ = 0, sumYaw = 0, sumFps = 0; int nPose = 0;
        bool sawHtOn = false, sawLocked = false;
        bool sawXtcOn = false, sawXtcOff = false;
        int seenTaps = 0;
        err.clear();
        const bool played = playAndRecord (U (outputDevice()), inName, vSeq, &prompts,
                                           job == Job::checkUsb ? &rec : nullptr, &fs, err,
                                           [&] (double t)
                                           {
                                               elapsed = t;
                                               bool inSweep = false;
                                               for (int zk = 0; zk < vSeq.positions; ++zk)
                                                   if (t >= vSeq.startL (zk) && t <= vSeq.startR (zk) + vSeq.sweepSec)
                                                       inSweep = true;
                                               if (inSweep)
                                               {
                                                   bool ext = false;
                                                   const auto tel = proc.getLiveTelemetry (ext);
                                                   const uint32_t offMask = xtc::bridge::kFlagCompareOff | xtc::bridge::kFlagMeasuring
                                                                          | xtc::bridge::kFlagHostBypassed | xtc::bridge::kFlagEngineNotRunning;
                                                   const bool engOn = ((tel.flags & offMask) == 0 && ! proc.isCompareOff());
                                                   if (engOn) sawXtcOn = true;
                                                   else       sawXtcOff = true;
                                                   if (tel.activeTaps > 0) seenTaps = (int) tel.activeTaps;
                                               }
                                               xtc::ht::ControlBlock c {};
                                               xtc::ht::PoseBlock p {};
                                               if (proc.getHeadTrackState (c, p))
                                               {
                                                   if (c.enabled != 0) sawHtOn = true;
                                                   const bool locked = (c.enabled != 0 && p.status == xtc::ht::kStatusTracking
                                                                        && (p.zeroCalibrated == xtc::ht::kZeroFits || p.zeroCalibrated == xtc::ht::kZeroInRoom)
                                                                        && (xtc::ht::nowEpochMs() - p.frameMs) < 700);
                                                   if (locked)
                                                   {
                                                       sawLocked = true;
                                                       if (inSweep)
                                                       {
                                                           const float camDist = xtc::ht::webcamDistanceCm (p, c);
                                                           const float roomYaw = p.yawDeg + (float) xtc::lookingAtCameraDeg (p.xCm, p.zCm, camDist);
                                                           xtc::ht::PosePrecisionBlock prec {};
                                                           const bool havePrec = proc.getHeadTrackPrecision (prec)
                                                                              && std::abs (prec.captureEpochMs - p.frameMs) <= 50;
                                                           const float tz      = havePrec
                                                                               ? xtc::ht::trustedDepthConcordantCm (p.zCm, camDist, roomYaw, prec.nodDeg,
                                                                                                                    prec.picBoxRatio, prec.zeroPicBoxRatio,
                                                                                                                    (prec.flags & 1u) != 0u)
                                                                               : xtc::ht::trustedDepthCm (p.zCm, camDist, roomYaw);
                                                           sumX += xtc::ht::trustedLateralCm (p.xCm, p.zCm, tz, p.rawCx, c.mirrorX != 0, c.acousticScaleFactor);
                                                           sumZ += tz;
                                                           sumYaw += p.yawDeg;
                                                           sumFps += p.fps;
                                                           ++nPose;
                                                       }
                                                   }
                                               }
                                           }, &cancel);
        if (! played)
            return fail (S (err));

        if (! sawXtcOn && ! sawXtcOff)
        {
            bool ext = false;
            const auto tel = proc.getLiveTelemetry (ext);
            const uint32_t offMask = xtc::bridge::kFlagCompareOff | xtc::bridge::kFlagMeasuring
                                   | xtc::bridge::kFlagHostBypassed | xtc::bridge::kFlagEngineNotRunning;
            sawXtcOn  = ((tel.flags & offMask) == 0 && ! proc.isCompareOff());
            sawXtcOff = ! sawXtcOn;
            if (tel.activeTaps > 0) seenTaps = (int) tel.activeTaps;
        }

        verifyPosture.valid      = true;
        verifyPosture.htOn       = sawHtOn;
        verifyPosture.htLocked   = sawLocked;
        verifyPosture.xtcActive  = sawXtcOn && ! sawXtcOff;
        verifyPosture.activeTaps = seenTaps;
        if (nPose > 0)
        {
            verifyPosture.xCm    = (float) (sumX   / (double) nPose);
            verifyPosture.zCm    = (float) (sumZ   / (double) nPose);
            verifyPosture.yawDeg = (float) (sumYaw / (double) nPose);
            verifyPosture.fps    = (float) (sumFps / (double) nPose);
        }
        xtc::ht::LiveVerifySessionRecord lvRec {};
        lvRec.createdEpochMs = xtc::ht::nowEpochMs();
        lvRec.htOn           = verifyPosture.htOn;
        lvRec.htLocked       = verifyPosture.htLocked;
        lvRec.xtcActive      = verifyPosture.xtcActive;
        lvRec.activeTaps     = verifyPosture.activeTaps;
        lvRec.xCm            = verifyPosture.xCm;
        lvRec.zCm            = verifyPosture.zCm;
        lvRec.yawDeg         = verifyPosture.yawDeg;
        lvRec.fps            = verifyPosture.fps;
        xtc::ht::appendLiveVerifyHistory (lvRec, liveVerifyHistPath);
        ClearXtcProcessor::writeSignalFile (liveVerifyMetaFile,
            juce::String (lvRec.createdEpochMs) + " " + juce::String (lvRec.htOn ? 1 : 0) + " "
            + juce::String (lvRec.htLocked ? 1 : 0) + " " + juce::String (lvRec.xtcActive ? 1 : 0) + " "
            + juce::String (lvRec.activeTaps) + " "
            + juce::String (lvRec.xCm, 2) + " " + juce::String (lvRec.zCm, 2) + " "
            + juce::String (lvRec.yawDeg, 2) + " " + juce::String (lvRec.fps, 1));

        if (job == Job::checkPlay)
        {
            text << K ("재생이 끝났어요. 녹음을 멈추고 녹음 파일을 열면 결과가 나와요.");
            finish();
            return;
        }
        if (rec.empty() || rec[0].empty())
            return fail (K (kNothingRecorded));
        newRecordDir();
        writeWav (U (recordDir.getChildFile (K ("녹음.wav")).getFullPathName()), fs, rec);
    }
    else if (job == Job::play || job == Job::live)
    {
        std::string err;
        std::string inName;
        if (job == Job::live)
        {
            const auto want = env ("CLEARXTC_MEASURE_IN");
            inName = want.isNotEmpty() ? findDeviceName (true, U (want)) : findUsbRecorder();
            if (inName.empty())
                return fail (K (kNoUsbRecorder));
        }
        const auto voiceFolderName = runSeq.protocol == Protocol::tracking7   ? "clearxtc_voice_t9"
                                   : runSeq.brisk                             ? "clearxtc_voice_qfu"
                                   : runSeq.protocol == Protocol::quickFront2 ? "clearxtc_voice_qf2"
                                                                              : "clearxtc_voice";
        const auto voiceDir = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile (voiceFolderName);
        Prompts prompts;
        if (makeVoicePrompts (U (voiceDir.getFullPathName()), runSeq.wait, runSeq.positions, err, runSeq.protocol, runSeq.brisk) > 0)
            loadPrompts (U (voiceDir.getFullPathName()), runSeq.positions, prompts);
        else
            text << S (err) << "\n";

        // Snapshot webcam state right before starting playback.
        // Only look for the poses when head tracking is enabled AND the tracker daemon has a live heartbeat with an open camera
        // stream (kStatusSearchingFace or kStatusTracking). When the camera is unplugged or failing to open, the spoken guide alone
        // sets the pace.
        xtc::ht::ControlBlock startCtrl {};
        xtc::ht::PoseBlock startPose {};
        proc.getHeadTrackState (startCtrl, startPose);
        const int64_t startNowMs = xtc::ht::nowEpochMs();
        const bool startTrackerAlive = (startPose.heartbeatMs > 0 && (startNowMs - startPose.heartbeatMs) < 2500);
        const bool startCameraOpen   = startTrackerAlive
                                    && (startPose.status == xtc::ht::kStatusSearchingFace
                                        || startPose.status == xtc::ht::kStatusTracking);
        const bool byCam      = (startCtrl.enabled != 0 && startCameraOpen);
        const bool poseByPose = byCam || job == Job::live;     // a recorder on USB is heard at once: a pose whose sound broke off is asked for again
        if (startCtrl.enabled != 0 && ! startCameraOpen)
        {
            camMissing = true;
            text << K ("웹캠이 연결되어 있지 않아 말과 시간에 맞춰 쟀어요.\n");
        }

        std::vector<std::array<ZoneAccum, 3>> accum ((size_t) juce::jmax (1, runSeq.positions));     // of every take of a pose
        GuidedScheduleOut gSched;
        bool played = false;
        bool tplCaptured = false;
        {
            MeasuringFlagLease flag;
            for (int waited = 0; waited < 350; waited += 10)
            {
                bool fromExt = false;
                const auto tel = proc.getLiveTelemetry (fromExt);
                if (! fromExt || (tel.flags & xtc::bridge::kFlagEngineNotRunning) != 0)
                    { juce::Thread::sleep (40); break; }
                if ((tel.flags & xtc::bridge::kFlagMeasuring) != 0)
                    { juce::Thread::sleep (30); break; }   // 20 ms dry/wet fade-out completion guarantee
                juce::Thread::sleep (10);
            }
            err.clear();

            if (poseByPose)
            {
                guided = true;
                guidedByCam = byCam;
                played = playGuidedAndRecord (
                    U (outputDevice()), inName, runSeq, &prompts, byCam,
                    [&, uncalRefCy = 0.5f, uncalRefFw = 0.0f] () mutable -> GuidedPoseSample
                    {
                        xtc::ht::ControlBlock c {};
                        xtc::ht::PoseBlock p {};
                        GuidedPoseSample sOut;
                        if (proc.getHeadTrackState (c, p) && c.enabled != 0
                            && p.status == xtc::ht::kStatusTracking && (xtc::ht::nowEpochMs() - p.frameMs) < 700)
                        {
                            const bool hasCalZero = (p.zeroCalibrated == xtc::ht::kZeroFits || p.zeroCalibrated == xtc::ht::kZeroInRoom)
                                                 && c.zeroFaceW > 0.02f;
                            if (! hasCalZero && uncalRefFw <= 0.02f && p.rawFaceW > 0.02f)
                            {
                                uncalRefCy = p.rawCy;
                                uncalRefFw = p.rawFaceW;
                            }
                            const float refCy   = hasCalZero ? c.zeroCy : uncalRefCy;
                            const float refFw   = hasCalZero ? c.zeroFaceW : (uncalRefFw > 0.02f ? uncalRefFw : std::max (0.02f, p.rawFaceW));
                            const float camDist = hasCalZero ? xtc::ht::webcamDistanceCm (p, c) : xtc::ht::distanceByFaceCm (refFw);
                            const float roomYaw = p.yawDeg + (float) xtc::lookingAtCameraDeg (p.xCm, p.zCm, camDist);
                            xtc::ht::PosePrecisionBlock prec {};
                            const bool  havePrec = proc.getHeadTrackPrecision (prec)
                                                && std::abs (prec.captureEpochMs - p.frameMs) <= 50;
                            const float tz      = havePrec
                                                ? xtc::ht::trustedDepthConcordantCm (p.zCm, camDist, roomYaw, prec.nodDeg,
                                                                                     prec.picBoxRatio, prec.zeroPicBoxRatio,
                                                                                     (prec.flags & 1u) != 0u)
                                                : xtc::ht::trustedDepthCm (p.zCm, camDist, roomYaw);
                            const float zScale  = std::clamp (std::clamp (c.acousticScaleFactor, 0.35f, 2.8f), 0.75f, 1.10f);
                            const float zCurTr  = std::clamp (camDist - tz / zScale, 25.0f, std::max (320.0f, camDist + 140.0f));

                            sOut.camLocked = true;
                            sOut.xCm       = xtc::ht::trustedLateralCm (p.xCm, p.zCm, tz, p.rawCx, c.mirrorX != 0, c.acousticScaleFactor);
                            sOut.yCm       = xtc::ht::computeHeightCmAtDepth (p.rawCy, zCurTr, refCy, camDist, c.acousticScaleFactor);
                            sOut.zCm       = p.zCm;
                            sOut.yawDeg    = p.yawDeg;
                            sOut.nearSeat  = ! hasCalZero || (std::abs (sOut.xCm) < 12.0f && std::abs (tz) < 15.0f);
                        }
                        return sOut;
                    },
                    [&] (int zIdx)
                    {
                        // Snapshot the exact frontal reference template on Zone 0 lock (or Zone 4 Front-2 if Zone 0 missed lock)
                        // into LucidField-pending-reftpl.bin; promoted atomically on [이 측정값 쓰기]!
                        if (zIdx == 0 || (zIdx == 4 && ! tplCaptured))
                        {
                            xtc::ht::ControlBlock c {};
                            xtc::ht::PoseBlock p {};
                            if (proc.getHeadTrackState (c, p) && c.enabled != 0
                                && p.status == xtc::ht::kStatusTracking && (xtc::ht::nowEpochMs() - p.frameMs) < 700)
                            {
                                proc.triggerHeadTrackPendingTemplateSnapshot();
                                pendingTplActive = true;
                                tplCaptured = true;
                            }
                        }
                    },
                    gSched, job == Job::live ? &rec : nullptr, &fs, err,
                    [&] (const GuidedProgress& gp)
                    {
                        elapsed         = gp.elapsedSec;
                        guidedStage     = (int) gp.stage;
                        guidedZone      = gp.zoneIndex;
                        guidedStageSec  = gp.stageSec;
                        guidedHeld      = gp.holdProgress;
                        guidedOnTarget  = gp.inTarget;
                        guidedSeen      = gp.camLocked;
                        guidedX         = gp.relXCm;
                        guidedY         = gp.relYCm;
                        guidedZ         = gp.relZCm;
                        guidedYaw       = gp.relYawDeg;
                        guidedAgain     = (int) gp.again;
                        guidedStopped   = gp.stopped;

                        // Sample optical pose during the exact audible sweep window of this zone
                        if (gp.zoneIndex >= 0 && gp.zoneIndex < (int) accum.size()
                            && (gp.stage == GuidedStage::sweepingL || gp.stage == GuidedStage::gapLR || gp.stage == GuidedStage::sweepingR))
                        {
                            xtc::ht::ControlBlock c {};
                            xtc::ht::PoseBlock p {};
                            if (proc.getHeadTrackState (c, p) && c.enabled != 0
                                && p.status == xtc::ht::kStatusTracking && (xtc::ht::nowEpochMs() - p.frameMs) < 700)
                            {
                                accum[(size_t) gp.zoneIndex][(size_t) juce::jlimit (0, 2, gp.take)].add (p);
                            }
                        }
                    }, &cancel);
            }
            else
            {
                guided = false;
                played = playAndRecord (
                    U (outputDevice()), inName, runSeq, &prompts, job == Job::live ? &rec : nullptr, &fs, err,
                    [&] (double t)
                    {
                        elapsed = t;
                        xtc::ht::ControlBlock c {};
                        xtc::ht::PoseBlock p {};
                        if (proc.getHeadTrackState (c, p) && c.enabled != 0
                            && p.status == xtc::ht::kStatusTracking && (xtc::ht::nowEpochMs() - p.frameMs) < 700)
                        {
                            for (int zk = 0; zk < runSeq.positions; ++zk)
                                if (t >= runSeq.startL (zk) + 0.15 && t <= runSeq.startR (zk) + runSeq.sweepSec)
                                    accum[(size_t) zk][0].add (p);
                        }
                    }, &cancel);
            }
        }
        if (! played)
            return fail (S (err));

        // Build & persist unified pose-schedule session (both single latest + 10-entry ring history for multi-take batches!)
        liveSession.createdEpochMs   = xtc::ht::nowEpochMs();
        liveSession.protocol         = (int) runSeq.protocol;
        liveSession.webcamDriven     = (poseByPose && gSched.usedPoseAutoTrigger
                                        && gSched.actualStartL.size() == (size_t) runSeq.positions);
        liveSession.mirrorXAtCapture = (startCtrl.mirrorX != 0);
        liveSession.camDistAtCapture = xtc::ht::webcamDistanceCm (startPose, startCtrl);
        liveSession.scaleAtCapture   = startCtrl.acousticScaleFactor > 0.1f ? startCtrl.acousticScaleFactor : 1.0f;
        liveSession.sweepSec         = runSeq.sweepSec;
        liveSession.gapLRSec         = runSeq.gapLRSec;
        liveSession.heardAfterSec    = liveSession.webcamDriven && job == Job::live ? gSched.heardAfterSec : -1.0;
        liveSession.zones.clear();
        int validCamCount = 0;
        for (int zk = 0; zk < runSeq.positions; ++zk)
        {
            const double stL = liveSession.webcamDriven ? gSched.actualStartL[(size_t) zk] : runSeq.startL (zk);
            const double stR = liveSession.webcamDriven ? gSched.actualStartR[(size_t) zk] : runSeq.startR (zk);
            auto zp = accum[(size_t) zk][liveSession.webcamDriven ? (size_t) juce::jlimit (0, 2, gSched.take[(size_t) zk]) : 0].finish (zk, stL, stR);
            if (zp.camValid) ++validCamCount;
            liveSession.zones.push_back (zp);
        }
        liveSession.webcamUsed = (validCamCount > 0);
        hasLiveSession = true;

        if (liveSession.webcamDriven)
        {
            runSeq.customStartL = gSched.actualStartL;
            runSeq.customStartR = gSched.actualStartR;
            runSeq.heardAfterSec = gSched.heardAfterSec;
            if (gSched.repeats > 0)
                text << K ("다시 잰 횟수: ") << gSched.repeats << "\n";
        }
        xtc::ht::saveMeasurePoseSession (liveSession, poseSessionPath);
        xtc::ht::appendMeasurePoseHistory (liveSession, poseHistoryPath);

        if (liveSession.webcamUsed)
            text << K ("웹캠이 본 자세: ") << validCamCount << " / " << runSeq.positions << "\n";

        if (job == Job::play)
        {
            out.playedSessionMs = liveSession.createdEpochMs;
            out.keepPendingTpl  = pendingTplActive.load();
            // Archive pending-reftpl.bin keyed by session timestamp (ring of 10) so closing the window
            // or opening another WAV while copying from an external recorder never loses this session's zero face photo.
            if (out.keepPendingTpl && liveSession.createdEpochMs > 0)
            {
                std::vector<float> tmpTpl (48 * 36);
                xtc::ht::RefFaceSize sz;
                const std::string pendPath = xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolderUtf8);
                if (xtc::ht::loadRefTemplateFile (tmpTpl.data(), tmpTpl.size(), pendPath, &sz))
                {
                    const auto sigDir = ClearXtcProcessor::getSignalFolder();
                    const auto ringFile = sigDir.getChildFile ("LucidField-tpl-" + juce::String (liveSession.createdEpochMs) + ".bin");
                    xtc::ht::saveRefTemplateFile (tmpTpl.data(), tmpTpl.size(), U (ringFile.getFullPathName()), sz);
                    auto archived = sigDir.findChildFiles (juce::File::findFiles, false, "LucidField-tpl-*.bin");
                    std::sort (archived.begin(), archived.end(), [] (const juce::File& a, const juce::File& b) { return a.getFileName() > b.getFileName(); });
                    for (int k = 10; k < archived.size(); ++k)
                        archived[k].deleteFile();
                }
            }
            text << K ("재생이 끝났어요. 녹음을 멈추고 녹음 파일을 열면 계산을 시작해요.");
            finish();
            return;
        }
        if (rec.empty() || rec[0].empty())
            return fail (K (kNothingRecorded));
        newRecordDir();
        writeWav (U (recordDir.getChildFile (K ("녹음.wav")).getFullPathName()), fs, rec);
        xtc::ht::saveMeasurePoseSession (liveSession, U (recordDir.getChildFile (K (kSessionName)).getFullPathName()));     // when its sweeps were: to read it again
    }
    else
    {
        if (! readWav (U (wav.getFullPathName()), fs, rec) || rec.empty() || rec[0].empty())
            return fail (K ("파일을 읽지 못했어요. WAV 파일(16, 24, 32비트)인지 확인해 주세요."));
        newRecordDir();
        wav.copyFileTo (recordDir.getChildFile (K ("녹음.wav")));
    }

    elapsed = -2.0;
    text << S (format ("녹음: %.1f초, %d채널, %.0f Hz\n", (double) rec[0].size() / fs, (int) rec.size(), fs));
    const auto logFile  = recordDir.getChildFile (K ("분석 결과.txt"));
    const auto baseFile = ClearXtcProcessor::getMyEarsFile();

    // 0) Auto-detect Live Active-XTC & Head-Tracking Real-Ear Verification (read-only: never modifies my-ears.xtch!)
    if (job == Job::checkUsb || xtc::closedloop::isLiveVerifyRecording (rec, fs))
    {
        if (! verifyPosture.valid)
        {
            const int64_t nowMs = xtc::ht::nowEpochMs();
            const auto lvHist = xtc::ht::loadLiveVerifyHistory (liveVerifyHistPath);
            const xtc::ht::LiveVerifySessionRecord* bestRec = nullptr;
            int64_t bestDiff = 15LL * 60LL * 1000LL + 1LL;
            if (wavModMs > 0)
            {
                for (const auto& r : lvHist)
                {
                    const int64_t d = std::abs (r.createdEpochMs - wavModMs);
                    if (d < bestDiff) { bestDiff = d; bestRec = &r; }
                }
            }
            if (bestRec == nullptr && ! lvHist.empty())
            {
                // Immediate single-take fallback when recorder RTC is unset (only if playback ended < 2 min ago)
                const int64_t ageMs = nowMs - lvHist[0].createdEpochMs;
                if (ageMs >= -60000 && ageMs <= 120000)
                    bestRec = &lvHist[0];
            }
            if (bestRec != nullptr)
            {
                verifyPosture = { true, bestRec->htOn, bestRec->htLocked, bestRec->xtcActive, bestRec->activeTaps,
                                  bestRec->xCm, bestRec->zCm, bestRec->yawDeg, bestRec->fps };
            }
            else if (liveVerifyMetaFile.existsAsFile())
            {
                std::istringstream iss (liveVerifyMetaFile.loadFileAsString().trim().toStdString());
                int64_t ts = 0; int onI = 0, lkI = 0, xtcI = 1, tapsI = 0; float px = 0, pz = 0, py = 0, pf = 0;
                if (iss >> ts >> onI >> lkI >> xtcI >> tapsI >> px >> pz >> py >> pf)
                {
                    const bool nearMod = (wavModMs > 0 && std::abs (ts - wavModMs) <= 15LL * 60LL * 1000LL);
                    const bool justNow = (nowMs - ts >= -60000 && nowMs - ts <= 120000);
                    if (nearMod || justNow)
                        verifyPosture = { true, onI != 0, lkI != 0, xtcI != 0, tapsI, px, pz, py, pf };
                }
            }
        }
        xtc::closedloop::LiveVerifySpec vSpec;
        const auto vRep = xtc::closedloop::analyzeLiveVerify (std::move (rec), fs, vSpec, verifyPosture, &cancel);
        if (! vRep.ok)
        {
            out.error = S (vRep.error);
            text << out.error << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
            logFile.replaceWithText (text);
            finish();
            return;
        }
        const auto& left = vRep.sep100Db;            // 125-400, 400-1000, 1000-1600, 1600-2500, 2500-3500 Hz, ...
        out.checked  = true;
        out.good     = ! vRep.weak;
        out.xtcWasOn = ! verifyPosture.valid || verifyPosture.xtcActive;
        out.left[0]  = (float) left[0];               // 125-400 Hz (저음)
        out.left[1]  = (float) vRep.sepCore100Db;     // 250-1000 Hz (중음, 귀 측정과 동일 핵심 대역)
        out.left[2]  = (float) left[2];               // 1.0-1.6 kHz (중고음 전환 대역)
        text << S (vRep.summaryText) << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
        logFile.replaceWithText (text);
        finish();
        return;
    }

    // 1) Coherent 2nd-Stage Closed-Loop Residual Refinement ("XTCR" trailer, reversible, zero-C0^-1)
    if (job == Job::refineUsb || xtc::closedloop::isClosedLoopRecording (rec, fs))
    {
        RawFile baseRaw, refinedRaw;
        if (baseFile == juce::File() || ! baseFile.existsAsFile() || ! readXtch (U (baseFile.getFullPathName()), baseRaw))
        {
            out.error = K ("2차 보정 기준이 될 기존 귀 측정 파일이 없어요. 먼저 귀 측정을 진행해 주세요.");
            text << out.error << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
            logFile.replaceWithText (text);
            finish();
            return;
        }
        xtc::closedloop::ClosedLoopSpec clSpec;
        const auto clOpts = makeLiveClosedLoopOpts (baseFile);
        const auto clRep = xtc::closedloop::analyzeClosedLoopIlc (std::move (rec), fs, clSpec, baseRaw, refinedRaw, &cancel, clOpts);
        if (! clRep.ok)
        {
            out.error = S (clRep.error);
            text << out.error << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
            logFile.replaceWithText (text);
            finish();
            return;
        }
        out.isRefinement    = true;
        out.refineApplied   = clRep.applied;
        out.refineGainDb    = clRep.unseenGainDb;
        out.refineLowBefore = (float) clRep.measLowDb;
        out.refineLowAfter  = (float) clRep.postLowDb;
        text << S (clRep.summaryText) << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
        if (clRep.applied)
        {
            const auto outFile = recordDir.getChildFile ("ClearXTC-my-ears.xtch");
            if (writeXtch (U (outFile.getFullPathName()), refinedRaw))
            {
                out.file   = outFile;
                out.poses  = 2;
                out.good   = true;
                out.depth  = { true, clRep.measMidDb, clRep.postMidDb };
            }
            else
            {
                out.error = K ("2차 보정 파일을 저장하지 못했어요.");
            }
        }
        else
        {
            out.checked  = true;
            out.good     = true;
            out.xtcWasOn = true;
            out.left[0]  = (float) clRep.measLowDb;
            out.left[1]  = (float) clRep.measMidDb;
            out.left[2]  = (float) clRep.measHighDb;
        }
        logFile.replaceWithText (text);
        finish();
        return;
    }

    // 1b) 45-Second Continuous Free-Move 3D Acoustic Scan (Protocol::continuousScan)
    if (job == Job::scanUsb || isContinuousScanRecording (rec, fs))
    {
        if (liveScanTraj.empty() && job == Job::analyze)
        {
            const auto siblingTraj = wav.getSiblingFile (K (kScanTrajName));
            if (siblingTraj.existsAsFile())
                loadScanTrajectory (U (siblingTraj.getFullPathName()), liveScanTraj);
            else if (liveScanTrajFile.existsAsFile())
            {
                const int64_t ageMs = juce::Time::currentTimeMillis() - liveScanTrajFile.getLastModificationTime().toMilliseconds();
                if (ageMs >= -60000 && ageMs <= 20LL * 60LL * 1000LL)
                    loadScanTrajectory (U (liveScanTrajFile.getFullPathName()), liveScanTraj);
            }
        }
        const double spkAngle  = (double) proc.getSpeakerHalfAngleDeg();
        const double spkDistCm = (double) proc.getSpeakerDistCm();
        const auto sSpec = ContinuousScanSpec::make (juce::jmin (waitSec, 6.0), job == Job::scanUsb);
        RawFile scanRaw;
        const auto sRep = analyzeContinuousScan (std::move (rec), fs, sSpec, liveScanTraj, spkAngle, spkDistCm, scanRaw, &cancel);
        if (! sRep.ok)
        {
            out.error = S (sRep.error);
            text << out.error << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
            logFile.replaceWithText (text);
            finish();
            return;
        }
        if (! liveScanTraj.empty() && job == Job::analyze)
            saveScanTrajectory (U (recordDir.getChildFile (K (kScanTrajName)).getFullPathName()), liveScanTraj);

        out.isContinuousScan = true;
        out.scanAnchors      = sRep.anchorsSaved;
        out.scanAccepted     = sRep.framesAccepted;
        out.scanTotal        = sRep.framesTotal;
        out.poses            = 1 + sRep.anchorsSaved;
        out.good             = sRep.anchorsSaved >= 3;
        out.autoGeomValid    = sRep.hasAutoGeometry;
        out.autoSpkAngle     = (float) sRep.autoHalfAngleDeg;
        out.autoSpkDistCm    = (float) sRep.autoDistCm;
        for (const auto& cp : scanRaw.cachedPoses)
            out.scanPoints.emplace_back (cp.xCm, cp.zCm);
        if (job == Job::scanUsb && scanFrontRawCnt >= 4)
        {
            const double inv = 1.0 / (double) scanFrontRawCnt;
            out.calibration.applied       = true;
            out.calibration.mirrorFlipped = sRep.mirrorFlipped;
            out.calibration.mirrorX       = sRep.mirrorFlipped ? ! scanMirrorAtCap : scanMirrorAtCap;
            out.calibration.newScale      = scanScaleAtCap;
            out.calibration.zeroCx        = (float) (scanFrontCxSum  * inv);
            out.calibration.zeroCy        = (float) (scanFrontCySum  * inv);
            out.calibration.zeroFaceW     = (float) (scanFrontFwSum  * inv);
            out.calibration.zeroYawDeg    = (float) (scanFrontYawSum * inv);
            bool pairedTpl = false;
            if (pendingTplActive.load())
            {
                const std::string pendPath = xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolderUtf8);
                const auto dstTpl = recordDir.getChildFile (K (kRefTplName));
                std::vector<float> tmpTpl (48 * 36);
                xtc::ht::RefFaceSize sz;
                if (xtc::ht::loadRefTemplateFile (tmpTpl.data(), tmpTpl.size(), pendPath, &sz)
                    && xtc::ht::saveRefTemplateFile (tmpTpl.data(), tmpTpl.size(), U (dstTpl.getFullPathName()), sz))
                {
                    out.tplFile = dstTpl;
                    pairedTpl   = true;
                }
            }
            out.calibration.hasZero = pairedTpl;
            out.keepPendingTpl      = pairedTpl;
        }

        text << S (sRep.summaryText);
        const auto file = recordDir.getChildFile ("ClearXTC-my-ears.xtch");
        if (writeXtch (U (file.getFullPathName()), scanRaw))
        {
            const std::string existingPath = (baseFile != juce::File() && baseFile.existsAsFile()) ? U (baseFile.getFullPathName()) : std::string();
            out.file  = file;
            out.depth = compareFrontFilters (U (file.getFullPathName()), existingPath);
            if (out.depth.ok)
                text << S (format ("정면 기준 반대쪽 귀 잔류음(250–1000 Hz): 쓰던 필터 %.1f dB, 새 필터 %.1f dB\n", out.depth.before, out.depth.now));
            text << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
        }
        else
        {
            out.error = K ("3D 스캔 측정 파일을 저장하지 못했어요.");
            text << "\n" << out.error;
        }
        logFile.replaceWithText (text);
        finish();
        return;
    }

    // 2) Open-loop ear measurement: exact runSeq for USB live, or ring-history variable-schedule + timestamp matching for WAVs
    const double spkAngle  = (double) proc.getSpeakerHalfAngleDeg();
    const double spkDistCm = (double) proc.getSpeakerDistCm();
    Analysis a;
    if (job == Job::live)
    {
        a = analyze (std::move (rec), fs, runSeq, 6.0, &cancel, true, spkAngle, spkDistCm);
    }
    else
    {
        const int64_t nowMs = xtc::ht::nowEpochMs();
        const auto poseHist = xtc::ht::loadMeasurePoseHistory (poseHistoryPath, poseSessionPath);
        const double recDurSec = (double) rec[0].size() / std::max (1.0, fs);
        bool matchedVarHist = false;

        // First scan recent (< 4 h) variable-schedule sessions in history (newest first);
        // exact variable timing uniquely identifies the exact WAV even across multi-take Zoom H1 batches!
        const auto couldBe = [&] (const xtc::ht::MeasurePoseSession& s)
        {
            if (! s.webcamDriven || s.zones.empty()) return false;
            const int64_t ageMs = nowMs - s.createdEpochMs;
            if (ageMs < -60000 || ageMs > 4LL * 3600LL * 1000LL) return false;
            const double spanSec = (s.zones.back().actualStartR + s.sweepSec) - s.zones.front().actualStartL;
            return recDurSec >= spanSec * 0.90;
        };
        const auto readAs = [&] (const xtc::ht::MeasurePoseSession& s, bool partly, bool itsOwn = false)
        {
            Sequence candSeq = (s.protocol == (int) Protocol::quickFront2)
                             ? Sequence::makeQuickFront2 (0.0)
                             : Sequence::makeTracking7 (0.0);
            candSeq.positions = (int) s.zones.size();
            candSeq.sweepSec  = s.sweepSec;
            candSeq.gapLRSec  = s.gapLRSec;
            if (itsOwn) candSeq.heardAfterSec = s.heardAfterSec;
            for (const auto& z : s.zones)
            {
                candSeq.customStartL.push_back (z.actualStartL);
                candSeq.customStartR.push_back (z.actualStartR);
            }
            return analyze (rec, fs, candSeq, 6.0, &cancel, partly, spkAngle, spkDistCm);
        };
        const auto takeIt = [&] (Analysis&& found, const xtc::ht::MeasurePoseSession& s)
        {
            a = std::move (found);
            a.matchedHintSchedule = true;
            liveSession = s;
            hasLiveSession = a.error.empty();
            matchedVarHist = true;
        };
        // A recording that this panel has kept has its session beside it, however old it is
        if (xtc::ht::MeasurePoseSession beside; xtc::ht::loadMeasurePoseSession (U (wav.getSiblingFile (K (kSessionName)).getFullPathName()), beside) && beside.webcamDriven)
        {
            auto cand = readAs (beside, false, true);
            if (cand.dropout || cand.missing)       // the sound broke off, or was away for a whole pose: what is left of it
                cand = readAs (beside, true, true);
            if (cand.error.empty())
            {
                takeIt (std::move (cand), beside);
                out.old = nowMs - beside.createdEpochMs > 4LL * 3600LL * 1000LL;
            }
        }
        for (const auto& s : poseHist)
        {
            if (matchedVarHist || cancel.load()) break;
            if (! couldBe (s)) continue;
            auto cand = readAs (s, false);
            if (cand.dropout)                       // this one, but the sound broke off somewhere: what is left of it
                cand = readAs (s, true);
            if (cand.error.empty() || cand.dropout)
            {
                takeIt (std::move (cand), s);
                break;
            }
        }

        if (! matchedVarHist)
        {
            a = analyzeAutoOpenLoop (rec, fs, 6.0, &cancel, nullptr, spkAngle, spkDistCm);
            if (a.error.empty())
            {
                // For fixed-cadence recordings, match only a same-protocol webcam session within +-15 min of WAV mtime
                // (or < 2 min ago fallback when recorder RTC is unset), preventing stale/wrong batch mis-pairing!
                const xtc::ht::MeasurePoseSession* bestFixed = nullptr;
                int64_t bestDiff = 15LL * 60LL * 1000LL + 1LL;
                if (wavModMs > 0)
                {
                    for (const auto& s : poseHist)
                    {
                        if (s.webcamDriven || ! s.webcamUsed) continue;
                        if (s.zones.size() != a.pos.size() || s.protocol != (int) a.protocol) continue;
                        const int64_t d = std::abs (s.createdEpochMs - wavModMs);
                        if (d < bestDiff) { bestDiff = d; bestFixed = &s; }
                    }
                }
                if (bestFixed == nullptr)
                {
                    for (const auto& s : poseHist)
                    {
                        if (s.webcamDriven || ! s.webcamUsed) continue;
                        if (s.zones.size() != a.pos.size() || s.protocol != (int) a.protocol) continue;
                        const int64_t ageMs = nowMs - s.createdEpochMs;
                        if (ageMs >= -60000 && ageMs <= 120000) { bestFixed = &s; break; }
                    }
                }
                if (bestFixed != nullptr)
                {
                    liveSession = *bestFixed;
                    hasLiveSession = true;
                }
            }
            else
                // Whole sweeps are missing: the session in which the others are where they should be
                for (const auto& s : poseHist)
                {
                    if (cancel.load()) break;
                    if (! couldBe (s)) continue;
                    if (auto cand = readAs (s, true); cand.error.empty())
                    {
                        takeIt (std::move (cand), s);
                        break;
                    }
                }
        }
    }
    if (! a.error.empty())
    {
        out.error = S (a.error);
        text << out.error << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
        logFile.replaceWithText (text);
        finish();
        return;
    }

    // When its sweeps were belongs beside every recording that is kept. The history on this PC knows the last ten only
    if (hasLiveSession && job != Job::live)
        xtc::ht::saveMeasurePoseSession (liveSession, U (recordDir.getChildFile (K (kSessionName)).getFullPathName()));

    // 3) Pair with webcam pose session -> automatic speaker geometry, mirror polarity, speed-of-sound scale, Front-avg zero!
    double effectiveSpkAngle  = spkAngle;
    double effectiveSpkDistCm = spkDistCm;
    const bool sessionMatches = hasLiveSession && liveSession.webcamUsed
                             && liveSession.zones.size() == a.pos.size()
                             && (job == Job::live || a.matchedHintSchedule
                                 || ((int) a.protocol == liveSession.protocol && ! liveSession.webcamDriven));
    std::vector<OpticalZoneSample> optZones;
    if (sessionMatches)
    {
        optZones.reserve (liveSession.zones.size());
        for (const auto& z : liveSession.zones)
        {
            OpticalZoneSample os;
            os.camValid   = z.camValid;
            os.meanXCm    = z.meanXCm;
            os.meanZCm    = z.meanZCm;
            os.meanYawDeg = z.meanYawDeg;
            os.stdXCm     = z.stdXCm;
            os.stdYawDeg  = z.stdYawDeg;
            os.rawCx      = z.rawCx;
            os.rawCy      = z.rawCy;
            os.rawFaceW   = z.rawFaceW;
            os.rawYawDeg  = z.rawYawDeg;
            optZones.push_back (os);
        }
    }
    if (a.commonTime && a.frontMeanItdUs >= 90.0)
    {
        const double itdAng = woodworthAngleDegFromItdUs (a.frontMeanItdUs);
        if (itdAng >= 10.0 && itdAng <= 50.0)
        {
            out.frontItdAngleValid = true;
            out.frontItdAngle      = (float) itdAng;
        }
    }
    // Always auto-estimate speaker geometry directly from the in-ear measurement (9-pose triangulation or Quick Front ITD)
    {
        double estAng = spkAngle, estDist = spkDistCm;
        const double capScale = sessionMatches ? (double) liveSession.scaleAtCapture : (double) proc.getHeadTrackAcousticScale();
        bool gotDist = false;
        if (estimateSpeakerGeometry (a, optZones, estAng, estDist, estAng, estDist, capScale, &gotDist))
        {
            out.autoGeomValid = true;
            out.autoSpkAngle  = (float) estAng;
            out.autoSpkDistCm = (float) estDist;
            effectiveSpkAngle  = estAng;
            effectiveSpkDistCm = estDist;
            recomputeAcousticPoses (a, effectiveSpkAngle, effectiveSpkDistCm);
            if (gotDist)
                text << S (format ("스피커 배치 자동 인식: 반각 %.1f° · 거리 %.2f m\n", effectiveSpkAngle, effectiveSpkDistCm * 0.01));
            else
                text << S (format ("스피커 반각 자동 인식: %.1f° (거리 %.2f m 유지)\n", effectiveSpkAngle, effectiveSpkDistCm * 0.01));
        }
        else if (out.frontItdAngleValid)
        {
            effectiveSpkAngle  = (double) out.frontItdAngle;
            out.autoGeomValid  = true;
            out.autoSpkAngle   = (float) effectiveSpkAngle;
            out.autoSpkDistCm  = (float) effectiveSpkDistCm;
            recomputeAcousticPoses (a, effectiveSpkAngle, effectiveSpkDistCm);
            text << S (format ("스피커 반각 자동 인식(정면 ITD): %.1f° (거리 %.2f m 유지)\n", effectiveSpkAngle, effectiveSpkDistCm * 0.01));
        }
    }
    if (sessionMatches)
    {
        out.calibration = applyOpticalPoseCalibration (a, optZones, liveSession.mirrorXAtCapture, liveSession.scaleAtCapture,
                                                 liveSession.camDistAtCapture);
        const bool hadCalBeforeOld = out.calibration.applied;
        out.calibration.applied = out.calibration.applied && ! out.old;       // the webcam may look from somewhere else by now

        // Pair zeroFaceW / zeroYawDeg strictly with its exact frontal refTpl (never overwrite live zero against another template)
        if (out.calibration.hasZero)
        {
            const std::string pendPath = xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolderUtf8);
            const auto dstTpl = recordDir.getChildFile (K (kRefTplName));
            std::vector<float> tmpTpl (48 * 36);
            xtc::ht::RefFaceSize sz;
            const auto tryArchive = [&] (const std::string& srcPath) -> bool
            {
                if (! xtc::ht::loadRefTemplateFile (tmpTpl.data(), tmpTpl.size(), srcPath, &sz))
                    return false;
                if (! xtc::ht::saveRefTemplateFile (tmpTpl.data(), tmpTpl.size(), U (dstTpl.getFullPathName()), sz))
                    return false;
                out.tplFile = dstTpl;
                return true;
            };
            bool pairedTpl = false;
            if (job == Job::live)
            {
                pairedTpl = pendingTplActive.load() && tryArchive (pendPath);
                out.keepPendingTpl = pairedTpl && out.calibration.applied;
            }
            else
            {
                const auto siblingTpl = wav.getSiblingFile (K (kRefTplName));
                const auto ringTpl = liveSession.createdEpochMs > 0
                                   ? ClearXtcProcessor::getSignalFolder().getChildFile ("LucidField-tpl-" + juce::String (liveSession.createdEpochMs) + ".bin")
                                   : juce::File();
                if (siblingTpl.existsAsFile() && tryArchive (U (siblingTpl.getFullPathName())))
                    pairedTpl = true;
                else if (playedSessionMs > 0 && liveSession.createdEpochMs == playedSessionMs
                         && pendingTplActive.load() && tryArchive (pendPath))
                {
                    pairedTpl = true;
                    out.keepPendingTpl = out.calibration.applied;
                }
                else if (ringTpl != juce::File() && ringTpl.existsAsFile() && tryArchive (U (ringTpl.getFullPathName())))
                {
                    pairedTpl = true;
                }
            }
            if (! pairedTpl)
                out.calibration.hasZero = false;
        }
        if (hadCalBeforeOld)
        {
            auto summary = S (out.calibration.summaryLog);
            if (! out.calibration.applied)
                summary = summary.replace (K (", 정면을 영점으로"), K (", 옛 녹음이라 영점은 지금 것 유지"));
            else if (! out.calibration.hasZero)
                summary = summary.replace (K (", 정면을 영점으로"), juce::String());
            text << summary;
        }
    }

    const std::string existingPath = (baseFile != juce::File() && baseFile.existsAsFile()) ? U (baseFile.getFullPathName()) : std::string();
    text << S (report (a, &out.good, existingPath, effectiveSpkAngle));
    out.poses = a.numOk();

    const auto file = recordDir.getChildFile ("ClearXTC-my-ears.xtch");
    if (writeXtch (U (file.getFullPathName()), a, effectiveSpkAngle, effectiveSpkDistCm,
                   out.autoGeomValid, out.autoSpkAngle, out.autoSpkDistCm))
    {
        out.file = file;
        out.depth = compareFrontFilters (U (file.getFullPathName()), existingPath);
        if (out.depth.ok)
            text << S (format ("방금 잰 귀에서 반대쪽 귀에 남는 소리(250–1000 Hz, 계산값): 쓰던 필터 %.1f dB, 새 필터 %.1f dB\n", out.depth.before, out.depth.now));
        text << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
    }
    else
    {
        out.error = K ("결과를 저장하지 못했어요. 문서 폴더에 쓸 수 있는지 확인해 주세요.");
        text << "\n" << out.error << "\n" << file.getFullPathName();
    }
    logFile.replaceWithText (text);
    finish();
}
