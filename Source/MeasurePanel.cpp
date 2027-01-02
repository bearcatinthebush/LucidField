#include "MeasurePanel.h"
#include "MeasureAudio.h"
#include "ClosedLoop.h"
#include "AppUpdater.h"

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
    { "정면",        "등받이에 편하게 기대어 정면을 보세요",  "평소 음악 들을 때처럼 편하게 앉으세요." },
    { "왼쪽 보기",   "고개만 왼쪽으로 조금 돌리세요",          "등은 기댄 채로, 정면과 왼쪽 스피커 중간쯤이에요." },
    { "오른쪽 보기", "고개만 오른쪽으로 조금 돌리세요",        "정면과 오른쪽 스피커의 중간쯤이에요." },
    { "바로 앉기",   "등받이에서 등을 떼고 허리를 세우세요",   "살짝 앞으로 앉아 정면을 보세요." },
    { "정면",        "다시 등받이에 편하게 기대어 앉으세요",   "처음 정면 자세로 돌아오세요." },
    { "왼쪽으로",    "몸을 왼쪽으로 조금 옮기세요",            "화면을 본 채로요." },
    { "오른쪽으로",  "몸을 오른쪽으로 조금 옮기세요",          "가운데를 지나 오른쪽으로요. 화면을 본 채로요." },
    { "책상",        "책상에서 일할 때처럼 앉으세요",          "앞으로 다가앉아 화면을 보세요." },
    { "마무리 보정", "다시 편하게 기대어 정면을 보세요",       "남은 잔차를 정밀 보정해요." }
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

// On drives that are plugged in only. (juce's isOnRemovableDrive() says yes to network drives and CDs too: with a NAS the window
// stood still while all of it was looked through.) The window waits for this: after a second and a half the newest so far does
juce::File newestRecorderWav()
{
    juce::Array<juce::File> roots;
    juce::File::findFileSystemRoots (roots);
    juce::File best;
    juce::Time bestTime;
    const auto began = juce::Time::getMillisecondCounter();
    for (const auto& r : roots)
    {
        if (GetDriveTypeW (r.getFullPathName().toWideCharPointer()) != DRIVE_REMOVABLE || ! r.isDirectory()) continue;
        for (const auto& e : juce::RangedDirectoryIterator (r, true, "*", juce::File::findFiles))
        {
            if (juce::Time::getMillisecondCounter() - began > 1500) return best;
            if (e.getFile().hasFileExtension ("wav") && e.getModificationTime() > bestTime) { bestTime = e.getModificationTime(); best = e.getFile(); }
        }
    }
    return best;
}

bool installFile (const juce::File& src, const juce::File& target, xtc::meas::Adopted& how,
                  const uint8_t* visFp32 = nullptr, bool* outPhysSetupChanged = nullptr)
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
    if (outPhysSetupChanged != nullptr) *outPhysSetupChanged = physSetupChanged;
    if (how.ok && target.existsAsFile() && ! physSetupChanged)
        xtc::meas::appendRoomHistoryFromXtch (U (histFile.getFullPathName()), U (target.getFullPathName()),
                                              target.getLastModificationTime().toMilliseconds(), false);
    const bool ok = how.ok && xtc::meas::moveFileOver (U (tmp.getFullPathName()), U (target.getFullPathName()));
    tmp.deleteFile();
    if (ok)
        xtc::meas::appendRoomHistoryFromXtch (U (histFile.getFullPathName()), U (target.getFullPathName()),
                                              juce::Time::currentTimeMillis(), physSetupChanged, visFp32);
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
    double sDist = 0, sAsp = 0;
    int n = 0, nDist = 0, nAsp = 0;
    void add (const xtc::ht::PoseBlock& p) noexcept
    {
        sx  += p.xCm;    sx2 += (double) p.xCm * p.xCm;
        sz  += p.zCm;
        sy  += p.yawDeg; sy2 += (double) p.yawDeg * p.yawDeg;
        scx += p.rawCx;  scy += p.rawCy;
        sfw += p.rawFaceW; sry += p.rawYawDeg;
        if (p.cameraDistCm >= xtc::ht::kNearestCm && p.cameraDistCm <= xtc::ht::kFarthestCm)
        {
            sDist += p.cameraDistCm;
            ++nDist;
        }
        if (p.frameWidth > 0 && p.frameHeight > 0)
        {
            sAsp += std::clamp ((double) p.frameHeight / (double) p.frameWidth, 0.35, 1.5);
            ++nAsp;
        }
        ++n;
    }
    float meanCamDistCm() const noexcept   { return nDist > 0 ? (float) (sDist / (double) nDist) : 0.0f; }
    float meanFrameAspect() const noexcept { return nAsp > 0 ? (float) (sAsp / (double) nAsp) : 0.0f; }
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

    const char* names[] = { "정밀 측정", "빠른 정면", "효과 확인" };
    for (int i = 0; i < 3; ++i)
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
    clearRefineButton.setButtonText (K ("2차 보정 원복"));
    refineOnlyButton.setButtonText  (K ("2차 보정음만 따로 재생"));
    againButton.setButtonText       (K ("다시 재기"));
    zeroButton.setButtonText        (K ("이 자리를 영점으로"));
    doneButton.setButtonText        (K ("완료"));
    logButton.setButtonText         (K ("자세한 기록"));
    micCalButton.setButtonText      (K ("마이크 보정"));

    startButton.onClick = [this] { start (mode == Mode::check ? Job::checkPlay : Job::play); };
    usbButton.onClick   = [this] { start (mode == Mode::check ? Job::checkUsb  : Job::live); };
    openButton.onClick          = [this] { chooseRecording(); };
    stopButton.onClick          = [this] { cancel = true; };
    useButton.onClick           = [this] { useMeasurement(); };
    newProfileButton.onClick    = [this] { beginNewProfileSave(); };
    profileSaveButton.onClick   = [this] { saveAsNewProfile(); };
    profileCancelButton.onClick = [this] { namingProfile = false; updateButtons(); refresh(); };
    previewButton.onClick       = [this] { setPreviewing (! previewing); };
    clearRefineButton.onClick   = [this] { clearRefinement(); };
    refineOnlyButton.onClick    = [this] { start (Job::refinePlay); };
    againButton.onClick         = [this] { setMode (mode); };
    zeroButton.onClick          = [this] { if (onZeroHere) onZeroHere(); };
    doneButton.onClick          = [this] { if (onDone) onDone(); };
    logButton.onClick           = [this] { showLog (! log.isVisible()); };
    micCalButton.onClick        = [this] { openMicCalMenu(); };
    camSwitch.onClick           = [this]
    {
        proc.setHeadTrackingEnabled (! camOn);
        watchWebcam();
        refresh();
    };

    for (auto* b : { &useButton, &zeroButton, &profileSaveButton }) ui::style (*b, Kind::filled);
    ui::style (logButton, Kind::text);
    logButton.getProperties().set ("subdued", true);
    ui::style (micCalButton, Kind::text);
    micCalButton.getProperties().set ("subdued", true);
    ui::style (refineOnlyButton, Kind::text);
    refineOnlyButton.getProperties().set ("subdued", true);
    for (auto* b : { &startButton, &usbButton, &openButton, &stopButton, &useButton, &newProfileButton, &previewButton, &clearRefineButton, &refineOnlyButton, &againButton, &zeroButton, &doneButton, &profileSaveButton, &profileCancelButton })
        addChildComponent (*b);
    addAndMakeVisible (logButton);
    addAndMakeVisible (micCalButton);
    addAndMakeVisible (camSwitch);
    updateMicCalButton();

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
    closing = true;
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
    if (m == Mode::poses8) return xtc::meas::Sequence::makeTracking7 (waitSec, 8);
    // With the webcam it begins as soon as the head is still where the seat is, without it there is time to sit back
    if (m == Mode::front2 && usb) return xtc::meas::Sequence::makeQuickFrontUsb (juce::jmin (waitSec, camFollows ? 3.0 : 6.5));
    if (m == Mode::front2) return xtc::meas::Sequence::makeQuickFront2 (waitSec);
    xtc::closedloop::LiveVerifySpec check;
    check.wait = waitSec;
    return check.toSequence();
}

// Until there is a result. The sequence knows neither how long somebody takes to change the pose nor the computing: six real
// takes of eight poses lasted 142 to 204 s (the middle one 156), and the result came 36 s after them with the closing step
double MeasurePanel::modeLengthSec (Mode m, bool usb) const
{
    const double closingStep = xtc::closedloop::ClosedLoopSpec::makeInlineUsb().length();
    if (m == Mode::poses8)
        return sequenceFor (m, usb).length() + 42.0 + (usb ? closingStep + 21.0 : 0.0);
    if (m == Mode::front2 && usb)
        return sequenceFor (m, true).length() + closingStep + 8.0;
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
    for (int i = 0; i < 3; ++i)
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
    if (recProbe->ready.exchange (false, std::memory_order_acq_rel))
    {
        const bool there = recProbe->present.load (std::memory_order_relaxed);
        if (usbRecorder.exchange (there) != there)
        {
            if (! worker.joinable() && (outcome == Outcome::none || outcome == Outcome::stopped || outcome == Outcome::failed))
                seq = sequenceFor (mode, there);
            updateButtons();
            refresh();
            repaint();
        }
    }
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
    if (recProbe->busy.exchange (true, std::memory_order_acq_rel))
        return;
   #if JUCE_WINDOWS
    auto st = recProbe;
    if (! xtc::updater::runPinned ([st]
    {
        const auto want = env ("CLEARXTC_MEASURE_IN");
        const bool there = ! (want.isNotEmpty() ? xtc::meas::findDeviceName (true, U (want))
                                                : xtc::meas::findUsbRecorder()).empty();
        st->present.store (there, std::memory_order_relaxed);
        st->ready.store (true, std::memory_order_release);
        st->busy.store (false, std::memory_order_release);
    }))
        st->busy.store (false, std::memory_order_release);
   #else
    recProbe->busy.store (false, std::memory_order_release);
   #endif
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
    return poseHintFor (seq.protocol, k, 7.5f);
}

MeasurePanel::Scene::Note MeasurePanel::poseHintFor (xtc::meas::Protocol proto, int k, float maxFrontZ) const
{
    using Axis = xtc::meas::PoseAxis;
    if (! guidedSeen.load())     return { K ("얼굴이 보이지 않아요. 잠시 뒤에 이대로 이어서 재요."), true };
    if (guidedOnTarget.load())   return { K ("좋아요. 그대로 멈춰 주세요.") };
    const auto t = xtc::meas::targetSpecForZone (proto, k);
    const float x = guidedX.load(), z = guidedZ.load(), turn = guidedYaw.load();
    const auto sideways = [x] { return x > 0.0f ? K ("조금 더 왼쪽으로 오세요.") : K ("조금 더 오른쪽으로 오세요."); };
    switch (t.axis)
    {
        case Axis::front:
            if (std::abs (z) > maxFrontZ)         return { z > 0.0f ? K ("조금 더 뒤로 앉으세요.") : K ("조금 더 앞으로 앉으세요.") };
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
    if (running == Job::analyze)
        return {};
    if (running == Job::live)
    {
        const int ph = inlinePhase.load();
        const int totalSteps = seq.positions + 1;
        if (ph == 1) return juce::String (totalSteps) + " / " + juce::String (totalSteps) + K (" · 1차 계산 중");
        if (ph == 2) return juce::String (totalSteps) + " / " + juce::String (totalSteps) + K (" · 마무리 정면 맞추기");
        if (ph == 3)
        {
            const auto cl = xtc::closedloop::ClosedLoopSpec::makeInlineUsb();
            const int rem = juce::jmax (0, (int) std::ceil (cl.length() - inlinePhase2Elapsed.load()));
            return K ("마무리 2차 보정 · ") + juce::String (rem) + K ("초 남았어요");
        }
        if (ph == 4) return cancel.load() ? juce::String() : K ("마무리 2차 보정 계산 중");
        if (t < 0.0 || t < seq.wait) return {};
        if (guided.load())
            return juce::String (juce::jlimit (1, seq.positions, guidedZone.load() + 1)) + " / " + juce::String (totalSteps);
        return juce::String (seq.poseAt (t) + 1) + " / " + juce::String (totalSteps);
    }
    if (t < 0.0)
        return {};
    if (running == Job::refinePlay)
    {
        xtc::closedloop::ClosedLoopSpec cl;
        cl.wait = waitSec;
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

bool MeasurePanel::otherMicThanInUse() const
{
    if (proc.getMyEarsPositions() <= 0) return false;
    const auto mc = proc.getDualMicCal();
    uint64_t l = 0, r = 0;
    proc.getCurrentEarsMicCalHashes (l, r);
    return proc.getCurrentEarsMicCalMask() != mc.mask() || l != mc.hashL() || r != mc.hashR();
}

MeasurePanel::Scene MeasurePanel::sceneNow() const
{
    using xtc::meas::GuidedStage;
    Scene s;
    s.poses = seq.positions;
    auto say = [&s] (const juce::String& text, bool warn = false, bool minor = false) { if (text.isNotEmpty()) s.notes.push_back ({ text, warn, minor }); };
    const juce::String noPhantom = K ("48V(팬텀 파워)는 꼭 꺼 두세요. 켜면 마이크가 망가져요.");

    if (! worker.joinable())
    {
        switch (outcome)
        {
            case Outcome::none:
                if (mode == Mode::check)
                {
                    s.head = K ("지금 귀에 들리는 그대로 재 봐요");
                    say (K ("마이크를 끼우고, XTC를 켠 채 원하는 자세로 가만히 계세요. 필터는 바꾸지 않아요."));
                    say (noPhantom, true);
                    say (usbReady() ? K ("녹음기가 연결됐어요. 시작하면 ") + juce::String ((int) waitSec) + K ("초 뒤에 재요.")
                                    : K ("시작을 누르고 ") + juce::String ((int) waitSec) + K ("초 안에 녹음을 켜 주세요."));
                    break;
                }
                s.poses = usbReady() ? (seq.positions + 1) : seq.positions;
                if (mode == Mode::front2)
                {
                    s.head = K ("편하게 기대어 정면을 보세요");
                    if (otherMicThanInUse())
                    {
                        say (K ("L이 왼쪽 귀예요. 정면만 새로 재요."));
                        say (K ("마이크 보정이 전과 달라서, 움직일 때 쓰던 필터는 빠져요."), true);
                    }
                    else if (proc.getMyEarsPositions() > 2)
                        say (K ("L이 왼쪽 귀예요. 정면만 새로 재고 기존 다중 자세는 그대로 이어 써요."));
                    else
                        say (K ("L이 왼쪽 귀예요. 정면만 새로 재고 지금 필터를 갱신해요."));
                    say (noPhantom, true);
                    say (usbReady() ? K ("녹음기가 연결됐어요. 정면 측정 뒤 2차 정밀 보정까지 한 번에 끝나요.")
                                    : K ("시작을 누르고 ") + juce::String ((int) waitSec) + K ("초 안에 녹음을 켜 주세요."));
                    if (proc.hasClosedLoopRefinement())
                    {
                        const auto ci = proc.getClosedLoopInfo();
                        say (K ("현재 2차 보정 적용 중 (중음 ") + ui::number (ci.measMidDb, 1) + " → " + ui::number (ci.postMidDb, 1) + K (" dB). 아래에서 원복할 수 있어요."));
                    }
                    break;
                }
                s.head = K ("마이크를 귀에 끼우세요");
                say (K ("L이 왼쪽 귀예요. 등받이가 있으면 평소처럼 편하게 기대어 앉으세요."));
                say (noPhantom, true);
                say (usbReady() ? K ("녹음기가 연결됐어요. 8자세 측정 뒤 마무리 2차 보정까지 한 번에 끝나요.")
                                : K ("시작을 누르고 ") + juce::String ((int) waitSec) + K ("초 안에 녹음을 켜면, 나머지는 말로 안내해요."));
                if (proc.hasClosedLoopRefinement())
                {
                    const auto ci = proc.getClosedLoopInfo();
                    say (K ("현재 2차 보정 적용 중 (중음 ") + ui::number (ci.measMidDb, 1) + " → " + ui::number (ci.postMidDb, 1) + K (" dB). 아래에서 원복할 수 있어요."));
                }
                else
                    say (K ("문, 커튼, 책상, 의자는 음악 들을 때처럼 두세요."));
                break;

            case Outcome::played:
                s.pose = s.poses;
                s.head = K ("녹음을 멈추세요");
                say (K ("녹음기를 USB로 연결하고 방금 녹음한 파일을 열어 주세요."));
                break;

            case Outcome::measured:
            {
                s.poses = s.pose = result.isContinuousScan || result.isRefinement ? 0 : result.poses;
                s.reclined = s.poses > xtc::meas::Sequence::kReclinePose;
                if (result.isRefinement)
                {
                    s.head = K ("2차 정밀 보정을 만들었어요");
                    s.numbers = 2;
                    s.numberName[0] = K ("보정 전");
                    s.numberName[1] = K ("보정 후");
                    s.number[0] = (float) result.depth.before;
                    s.number[1] = (float) result.depth.now;
                    say (K ("중음(400–1.6k) 기준 · 저음(125–400) ") + ui::number (result.refineLowBefore, 1) + " → " + ui::number (result.refineLowAfter, 1)
                         + K (" dB (낮을수록 또렷) · 교차 검증 개선 +") + ui::number (std::abs ((float) result.refineGainDb), 2) + K (" dB"));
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
                    say (K ("방금 잰 귀 기준 핵심 중음(250–1k Hz) 예측 크로스토크 캔슬이에요. 낮을수록 또렷해요."));
                    s.notes.back().minor = true;
                }
                juce::StringArray l;
                l.addLines (result.log);
                int shown = 0;
                for (const auto& line : l)
                    if (line.trimStart().startsWith (K ("주의:")) && ++shown <= 2)
                        say (line.fromFirstOccurrenceOf (":", false, false).trim(), true);
                if (result.refineApplied)
                {
                    say (K ("2차 폐루프 정밀 보정 자동 적용 (저음 ") + ui::number (result.refineLowBefore, 1) + " → "
                         + ui::number (result.refineLowAfter, 1) + K (" · 중음 ") + ui::number (result.refineMidBefore, 1) + " → "
                         + ui::number (result.refineMidAfter, 1) + K (" dB, 교차검증 ")
                         + ui::number ((float) result.refineGainDb, 2, true) + K (" dB)"));
                    s.notes.back().minor = true;
                }
                if (result.closingSkipped)
                    say (K ("마무리 보정은 건너뛰었어요. 앞에서 잰 것은 그대로 쓸 수 있어요."));
                if (result.dropsMovementPoses && result.dropsMovementWhy.isNotEmpty())
                    say (result.dropsMovementWhy, true);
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
                s.numberName[0] = K ("저음 125–400");
                s.numberName[1] = K ("중음 400–1.6k");
                s.numberName[2] = K ("중고음 1.6–3.5k");
                for (int b = 0; b < 3; ++b) s.number[b] = result.left[b];
                if (result.isRefinement)
                {
                    s.head = K ("이미 1차 필터가 최적화되어 있어요");
                    say (K ("교차 검증 이득이 작아(") + ui::number ((float) result.refineGainDb, 2, true) + K (" dB) 억지로 보정하지 않고 지금 필터를 그대로 두는 게 좋아요."));
                    break;
                }
                s.head = ! result.xtcWasOn ? K ("XTC가 꺼진 채로 쟀어요") : result.good ? K ("잘 되고 있어요") : K ("생각보다 많이 새고 있어요");
                say (K ("실제 귀에서 녹음한 크로스토크 캔슬(방 포함 0–100 ms)이에요. 낮을수록 또렷해요."));
                if (std::abs (result.core100) > 0.01f || std::abs (result.left6[1]) > 0.01f)
                    say (K ("직접음(0–6 ms) ") + ui::number (result.left6[0], 1) + " / " + ui::number (result.left6[1], 1)
                         + " / " + ui::number (result.left6[2], 1) + K (" dB · 핵심(250–1k) ") + ui::number (result.core100, 1) + " dB");
                if (result.savedToMain)
                    say (K ("이 실측 수치가 메인 화면에 바로 반영됐어요."));
                if (result.xtcWasOn && ! result.good)
                    say (K ("잰 자리에 앉았는지, 웹캠의 영점이 맞는지 확인해 주세요."), true);
                break;

            case Outcome::stopped:
                s.head = K ("멈췄어요");
                if (result.recording != juce::File())
                    say (K ("녹음은 남아 있어요. 녹음 파일 열기를 누르면 이어서 계산할 수 있어요."));
                else
                    say (K ("다시 재려면 시작을 누르세요."));
                break;

            case Outcome::failed:
                s.head = hasResultToUse()        ? K ("저장하지 못했어요")
                       : running == Job::analyze ? K ("이 녹음은 쓸 수 없어요") : K ("재지 못했어요");
                say (result.error, true);
                if (hasResultToUse())
                    say (K ("잰 것은 그대로 있어요. 아래에서 다시 누르면 돼요."));
                break;

            case Outcome::inUse:
                s.poses = s.pose = (result.isRefinement || result.isContinuousScan) ? 0 : result.poses;
                s.reclined = s.poses > xtc::meas::Sequence::kReclinePose;
                s.head = result.isRefinement ? K ("2차 잔차 보정을 쓰고 있어요") : K ("새 측정값을 쓰고 있어요");
                say (usedNote, usedNoteWarns);
                if (! result.isRefinement && ! result.isContinuousScan)
                    say (K ("의자 다리 끝 자리에 표시해 두세요. 3 cm만 밀려도 얕아져요."), false, true);
                if (result.calibration.applied && result.calibration.hasZero)
                    say (K ("헤드트래킹도 이 자리에 맞춰 켰어요."));
                else if (askForZero)
                    say (K ("웹캠에도 이 자리를 알려 주세요. 그대로 앉아 아래를 누르면 돼요."));
                break;
        }
        return s;
    }

    const double t = elapsed.load();
    if (running == Job::live)
    {
        const int ph = inlinePhase.load();
        s.poses = seq.positions + 1;
        if (ph == 1)
        {
            s.pose = seq.positions;
            s.poseDone = 0.08f;
            s.head = K ("마무리 보정을 준비하고 있어요");
            say (K ("1차 필터를 계산하고 있어요. 등받이에 편하게 기대어 정면을 보세요."));
            return s;
        }
        if (ph == 2)
        {
            s.pose = seq.positions;
            s.poseDone = 0.10f + 0.15f * guidedHeld.load();
            s.head = K ("다시 편하게 기대어 정면을 보세요");
            say (K ("남은 잔차를 정밀 보정할게요. 정면 영점에서 잠시 멈춰 주세요."));
            if (guidedByCam.load())
            {
                const auto hint = poseHintFor (xtc::meas::Protocol::tracking7, 4, 6.5f);
                say (hint.text, hint.warn);
                if (guidedSeen.load())
                {
                    const auto target = xtc::meas::targetSpecForZone (xtc::meas::Protocol::tracking7, 4);
                    s.gauge    = true;
                    s.onTarget = guidedOnTarget.load();
                    s.held     = guidedHeld.load();
                    s.from     = -target.maxCrossX;
                    s.to       =  target.maxCrossX;
                    s.lowEnd   = K ("왼쪽");
                    s.highEnd  = K ("오른쪽");
                    s.low      = -22.0f;
                    s.high     =  22.0f;
                    s.value    = guidedX.load();
                }
            }
            return s;
        }
        if (ph == 3)
        {
            const auto cl = xtc::closedloop::ClosedLoopSpec::makeInlineUsb();
            const double p2t = inlinePhase2Elapsed.load();
            s.pose = seq.positions;
            s.poseDone = (float) juce::jlimit (0.25, 1.0, 0.25 + 0.75 * p2t / std::max (1.0, cl.length()));
            const bool doneSweeps = p2t >= cl.cueAt (cl.pairs - 1);
            s.head = doneSweeps ? K ("다 됐어요") : K ("움직이지 마세요");
            say (doneSweeps ? K ("마무리 정밀 보정을 정리하고 있어요.") : K ("마무리 2차 정밀 보정음이 나오고 있어요."));
            return s;
        }
        if (ph == 4)
        {
            s.pose = s.poses;
            s.head = cancel.load() ? K ("정리하고 있어요") : K ("마무리 보정을 계산하고 있어요");
            say (K ("잠시만 기다려 주세요."));
            return s;
        }
    }

    if (t == -2.0 || running == Job::analyze || t < 0.0)
    {
        s.head = t == -2.0 ? K ("계산하고 있어요") : running == Job::analyze ? K ("녹음을 읽고 있어요") : K ("준비하고 있어요");
        say (t == -2.0 && mode == Mode::poses8 ? K ("10초쯤 걸려요.") : K ("잠시만 기다려 주세요."));
        return s;
    }

    if (running == Job::refinePlay)
    {
        s.poses = 2;
        xtc::closedloop::ClosedLoopSpec cl;
        cl.wait = waitSec;
        if (t < cl.wait)
        {
            s.head = K ("녹음을 켜고 정면을 보세요");
            say (juce::String (juce::jmax (1, (int) std::ceil (cl.wait - t))) + K ("초 뒤에 2차 보정 신호를 재생해요."));
            return s;
        }
        const int k = t >= cl.startL (1) - 0.5 ? 1 : 0;
        s.pose = t >= cl.cueAt (1) ? 2 : k;
        s.poseDone = (float) juce::jlimit (0.0, 1.0, (t - (k == 0 ? cl.wait : cl.cueAt (0))) / cl.period());
        s.head = s.pose >= 2 ? K ("다 됐어요") : K ("정면에서 가만히 계세요");
        say (s.pose >= 2 ? K ("이제 녹음을 멈추고 녹음 파일을 열어 주세요.")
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
        if (running == Job::live)
        {
            s.pose = seq.positions;
            s.head = K ("다시 편하게 기대어 정면을 보세요");
            say (K ("1단계 측정이 끝났어요. 곧바로 마무리 2차 정밀 보정을 이어갈게요."));
            return s;
        }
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
                ui::sayIn (g, ui::font (12.0f), ui::sub(), s.numberName[b], x, base, step - 6.0f);
                const float nw = ui::say (g, ui::font (30.0f, Weight::light).withExtraKerningFactor (-0.025f), ui::ink(), ui::number (s.number[b], 1), x, base + numOff);
                ui::say (g, ui::font (12.5f), ui::sub(), "dB", x + nw + 4.0f, base + numOff);
            }
            y = base + numOff + 16.0f * scale;
        }
        const float contentLimit = (float) buttonsTopY - 12.0f;
        // The smallest window has no room for all that a full result says: what only explains a number gives way, the last of it first
        std::vector<char> gone (s.notes.size(), 0);
        if (std::any_of (s.notes.begin(), s.notes.end(), [] (const Scene::Note& n) { return n.minor; }))
        {
            std::vector<float> tall;
            float end = y;
            for (const auto& n : s.notes)
                end += tall.emplace_back (ui::lines (ui::font (13.0f), 13.0f, ui::sub(), n.text, w, 1.6f).getHeight() + 4.0f);
            for (size_t i = s.notes.size(); i-- > 0 && end > contentLimit;)
                if (s.notes[i].minor)
                {
                    gone[i] = 1;
                    end -= tall[i];
                }
        }
        for (size_t i = 0; i < s.notes.size(); ++i)
        {
            const auto& n = s.notes[i];
            if (gone[i] != 0)
                continue;
            if (n.warn)
                ui::warnDot (g, x0 - 13.0f, y + 14.0f, 13.0f);
            y += ui::sayBlock (g, 13.0f, n.warn ? ui::ink() : ui::sub(), n.text, { x0, y, w, 20.0f }, 1.6f) + 4.0f;
        }
        notesEnd = y - 4.0f;
        const bool showResultRadar = ! worker.joinable() && outcome == Outcome::measured && result.isContinuousScan && ! result.scanPoints.empty();
        if (showResultRadar)
        {
            const float rTop = juce::jmax (y + 6.0f, down (218.0f));
            const float rBot = juce::jmin (down (320.0f), contentLimit);
            if (rBot - rTop >= 48.0f)
                paintScanRadar (g, rTop, rBot - rTop);
        }
        else
        {
            const float posesY = juce::jmin (juce::jmax (y + 18.0f, down (270.0f)), contentLimit - 24.0f);
            float gaugeY = juce::jmax (y + 16.0f, down (212.0f));
            if (s.poses > 0 && s.numbers == 0)
                gaugeY = juce::jmin (gaugeY, posesY - 44.0f);
            else
                gaugeY = juce::jmin (gaugeY, contentLimit - 24.0f);
            if (s.gauge && gaugeY >= y + 6.0f)
                paintGauge (g, s, gaugeY);
            if (s.poses > 0 && s.numbers == 0)
            {
                const float pY = juce::jmin (juce::jmax (s.gauge ? gaugeY + 44.0f : y + 16.0f, down (270.0f)), contentLimit - 24.0f);
                if (pY >= y + 4.0f)
                    paintPoses (g, s, pY);
            }
        }
    }

    const float bottom = (float) getHeight() - 35.0f;
    const int rightAnchorX = micCalButton.isVisible() ? micCalButton.getX() : logButton.getX();
    ui::sayIn (g, ui::font (12.5f), ui::sub(), statusLine(), x0, bottom, (float) rightAnchorX - x0 - 16.0f);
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
        if (s.reclined && i == xtc::meas::Sequence::kReclinePose) return K ("기대기");
        if (s.poses >= xtc::meas::Sequence::kDeskPose) return K (kPoses[juce::jlimit (0, (int) std::size (kPoses) - 1, i)].name);
        if (s.poses == 3) return i == 0 ? K ("정면") : i == 1 ? K ("정면, 한 번 더") : K ("마무리 보정");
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

    g.setColour (ui::accent());
    for (const auto& d : result.scanPoints)
    {
        const auto p = ptAt (d.first, d.second);
        g.fillEllipse (p.x - 3.5f, p.y - 3.5f, 7.0f, 7.0f);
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
    for (int i = 0; i < 3; ++i)
        x = ui::placeWords (modeButtons[i], x, kTabs) + 16;

    pictureArea = { (float) rightStart, 24.0f, (float) column, (float) column * 9.0f / 16.0f };
    camSwitch.setBounds (rightStart, (int) pictureArea.getBottom() + 14, camSwitch.idealWidth(), 28);
    ui::placeWords (logButton, getWidth() - kEdge, getHeight() - 40, true);
    ui::placeWords (micCalButton, logButton.getX() - 16, getHeight() - 40, true);

    const int top = (int) down (100.0f) - 24;
    const int footerLimitY = getHeight() - 64;   // safely above the bottom footer strip & divider line
    int row = (int) down (336.0f);
    if (namingProfile)
    {
        row = juce::jmin (row, footerLimitY - 36);
        buttonsTopY = row;
        log.setBounds (kEdge, top, leftEnd - kEdge, juce::jmax (40, buttonsTopY - 14 - top));
        const int saveW = 84, cancelW = 84;
        const int editW = juce::jmax (140, leftEnd - kEdge - saveW - cancelW - 16);
        profileNameEdit.setBounds (kEdge, row + 2, editW, 32);
        profileSaveButton.setBounds (kEdge + editW + 8, row, saveW, 36);
        profileCancelButton.setBounds (kEdge + editW + 8 + saveW + 8, row, cancelW, 36);
    }
    else
    {
        std::vector<juce::TextButton*> ordered;
        for (auto* b : { &useButton, &newProfileButton, &previewButton, &zeroButton, &doneButton,
                         usbReady() ? &usbButton : &startButton, usbReady() ? &startButton : &usbButton,
                         &clearRefineButton, &stopButton })
            if (b->isVisible()) ordered.push_back (b);
        if (outcome == Outcome::played)
        {
            if (openButton.isVisible())  ordered.push_back (&openButton);
            if (againButton.isVisible()) ordered.push_back (&againButton);
        }
        else
        {
            if (againButton.isVisible()) ordered.push_back (&againButton);
            if (openButton.isVisible())  ordered.push_back (&openButton);
        }
        // Pre-measure wrapped height so multi-row button blocks & refineOnlyButton never straddle the footer divider!
        int simX = kEdge, simRows = ordered.empty() ? 0 : 1;
        for (auto* b : ordered)
        {
            const int bw = juce::jmax (104, (int) std::ceil (ui::textWidth (ui::font (12.5f, Weight::medium), b->getButtonText())) + 34);
            if (simX > kEdge && simX + bw > leftEnd) { simX = kEdge; ++simRows; }
            simX += bw + 8;
        }
        const int blockH = (simRows > 0 ? (simRows * 36 + (simRows - 1) * 8) : 0)
                         + (refineOnlyButton.isVisible() ? 24 : 0);
        row = juce::jmax ((int) down (240.0f), juce::jmin (row, footerLimitY - blockH));
        buttonsTopY = row;
        log.setBounds (kEdge, top, leftEnd - kEdge, juce::jmax (40, buttonsTopY - 14 - top));

        x = kEdge;
        int curRow = row;
        for (auto* b : ordered)
        {
            const int bw = juce::jmax (104, (int) std::ceil (ui::textWidth (ui::font (12.5f, Weight::medium), b->getButtonText())) + 34);
            if (x > kEdge && x + bw > leftEnd)
            {
                x = kEdge;
                curRow += 44;
            }
            x = placeButton (*b, x, curRow);
        }
        if (refineOnlyButton.isVisible())
            ui::placeWords (refineOnlyButton, kEdge, (simRows > 0 ? curRow + 48 : curRow + 12));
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
    for (int i = 0; i < 3; ++i)
    {
        const bool needEars = (i == (int) Mode::check);
        modeButtons[i].setEnabled (! busy && (! needEars || hasEars));
    }
    camSwitch.setEnabled (! busy);
    micCalButton.setEnabled (! busy);
    updateMicCalButton();
    startButton.setVisible (atStart);
    usbButton.setVisible (atStart);
    startButton.setButtonText (usbReady() ? K ("따로 녹음해서 재기") : K ("시작"));
    usbButton.setButtonText (usbReady() ? K ("시작") : K ("USB 마이크로 시작"));
    ui::style (startButton, usbReady() ? Kind::quiet : Kind::filled);
    ui::style (usbButton, usbReady() ? Kind::filled : Kind::quiet);
    openButton.setVisible (atStart || (! busy && outcome == Outcome::played));
    ui::style (openButton, outcome == Outcome::played ? Kind::filled : Kind::quiet);
    clearRefineButton.setVisible (atStart && mode != Mode::check && proc.hasClosedLoopRefinement());
    ui::style (clearRefineButton, Kind::quiet);
    refineOnlyButton.setVisible (atStart && mode != Mode::check && ! usbReady() && hasEars);
    stopButton.setVisible (busy);
    if (! usable) namingProfile = false;
    useButton.setButtonText (result.isRefinement ? K ("이 보정 쓰기") : K ("이 측정값 쓰기"));
    useButton.setVisible (usable && ! namingProfile);
    newProfileButton.setVisible (usable && hasEars && ! namingProfile && ! result.isRefinement && ! result.preAdoptedPoses);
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
    const auto newest = outcome == Outcome::stopped && result.recording.existsAsFile() ? result.recording : newestRecorderWav();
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

void MeasurePanel::updateMicCalButton()
{
    const auto mc = proc.getDualMicCal();
    juce::String txt = K ("마이크 보정");
    if (mc.bothValid())       txt = K ("마이크 보정 (L·R)");
    else if (mc.left.valid)   txt = K ("마이크 보정 (L)");
    else if (mc.right.valid)  txt = K ("마이크 보정 (R)");
    if (micCalButton.getButtonText() != txt)
    {
        micCalButton.setButtonText (txt);
        micCalButton.getProperties().set ("subdued", ! mc.anyValid());
        resized();
    }
}

void MeasurePanel::chooseMicCalFile (bool isRight)
{
    const auto startDir = juce::File::getSpecialLocation (juce::File::userHomeDirectory).getChildFile ("Downloads");
    const auto from = startDir.isDirectory() ? startDir : juce::File::getSpecialLocation (juce::File::userDocumentsDirectory);
    const auto title = isRight ? K ("오른쪽(R) 이어마이크 칼리브레이션 파일 선택")
                               : K ("왼쪽(L) 이어마이크 칼리브레이션 파일 선택");
    chooser = std::make_unique<juce::FileChooser> (title, from, "*.cal;*.txt;*.frd;*.csv;*.CAL;*.TXT;*.FRD;*.CSV");
    juce::Component::SafePointer<MeasurePanel> safe (this);
    chooser->launchAsync (juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles,
                          [safe, isRight] (const juce::FileChooser& fc)
                          {
                              if (safe == nullptr) return;
                              const auto picked = fc.getResult();
                              if (picked == juce::File()) return;
                              juce::String err;
                              if (safe->proc.setMicCalFile (isRight, picked, err))
                              {
                                  safe->updateMicCalButton();
                                  const auto mc = safe->proc.getDualMicCal();
                                  const auto& c = isRight ? mc.right : mc.left;
                                  safe->addLog ((isRight ? K ("오른쪽(R) 마이크 보정 적용: ") : K ("왼쪽(L) 마이크 보정 적용: "))
                                                + juce::String::fromUTF8 (c.name.c_str()) + " · "
                                                + juce::String::fromUTF8 (c.rangeSummary().c_str()));
                              }
                              else if (err.isNotEmpty())
                              {
                                  safe->addLog (K ("마이크 보정 파일 읽기 실패: ") + err);
                                  safe->showLog (true);
                              }
                          });
}

void MeasurePanel::openMicCalMenu()
{
    const auto mc = proc.getDualMicCal();
    juce::PopupMenu menu;
    const juce::String lLbl = mc.left.valid
        ? (K ("왼쪽(L): ") + juce::String::fromUTF8 (mc.left.name.c_str()) + K (" · 변경..."))
        : K ("왼쪽(L) 칼리브레이션 파일 불러오기...");
    const juce::String rLbl = mc.right.valid
        ? (K ("오른쪽(R): ") + juce::String::fromUTF8 (mc.right.name.c_str()) + K (" · 변경..."))
        : K ("오른쪽(R) 칼리브레이션 파일 불러오기...");
    menu.addItem (1, lLbl, true, mc.left.valid);
    menu.addItem (2, K ("왼쪽(L) 보정 해제"), mc.left.valid, false);
    menu.addSeparator();
    menu.addItem (3, rLbl, true, mc.right.valid);
    menu.addItem (4, K ("오른쪽(R) 보정 해제"), mc.right.valid, false);
    if (mc.anyValid())
    {
        menu.addSeparator();
        if (mc.left.valid)
            menu.addItem (91, "L · " + juce::String::fromUTF8 (mc.left.rangeSummary().c_str()), false, false);
        if (mc.right.valid)
            menu.addItem (92, "R · " + juce::String::fromUTF8 (mc.right.rangeSummary().c_str()), false, false);
    }
    juce::Component::SafePointer<MeasurePanel> safe (this);
    menu.showMenuAsync (juce::PopupMenu::Options().withTargetComponent (&micCalButton).withMinimumWidth (250),
                        [safe] (int choice)
                        {
                            if (safe == nullptr || choice == 0) return;
                            if (choice == 1)      safe->chooseMicCalFile (false);
                            else if (choice == 2) { safe->proc.clearMicCalChannel (false); safe->updateMicCalButton(); }
                            else if (choice == 3) safe->chooseMicCalFile (true);
                            else if (choice == 4) { safe->proc.clearMicCalChannel (true);  safe->updateMicCalButton(); }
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
    inlinePhase = 0; inlinePhase2Elapsed = 0.0;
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
    if (outcome != Outcome::stopped || ! result.recording.existsAsFile())
        result.recording = juce::File();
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
        usedNote = K ("원본 측정과 다중 자세는 그대로 유지되며, '2차 보정 원복'으로 언제든 되돌릴 수 있어요.");
        addLog (K ("2차 잔차 보정 적용 완료: ") + target.getFullPathName());
        if (onProfileChanged) onProfileChanged();
        updateButtons();
        refresh();
        return;
    }
    if (target != juce::File() && target.existsAsFile())
        target.copyFileTo (resultFile.getSiblingFile (K ("이전 측정값.xtch")));
    xtc::ht::RoomVisionBlock rvNow {};
    const bool hasVisFpNow = proc.getHeadTrackRoomVision (rvNow) && (rvNow.flags & 1u) != 0u;
    xtc::meas::Adopted how;
    bool physSetupChanged = false;
    if (target == juce::File() || ! resultFile.existsAsFile()
        || ! installFile (resultFile, target, how, hasVisFpNow ? rvNow.visFp : nullptr, &physSetupChanged))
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
    const bool keptPoses = how.keptPoses || result.preAdoptedPoses;
    usedNoteWarns = how.leftOut() && ! result.preAdoptedPoses;
    usedNote = keptPoses
                 ? (result.refineApplied ? K ("정면과 2차 보정은 새로 잰 값으로, 움직였을 때는 전에 잰 값도 함께 써요.")
                                         : K ("정면은 새로 잰 값으로, 움직였을 때는 전에 잰 값도 함께 써요."))
             : how.otherSetup ? K ("스피커 배치가 달라져서 정면만 맞춰요. 움직임까지 맞추려면 정밀 측정으로 재 주세요.")
             : how.otherMic ? K ("마이크 보정이 달라져서 정면만 맞춰요. 움직임까지 맞추려면 정밀 측정으로 재 주세요.")
             : how.otherFormat ? K ("녹음 방식이 달라져서 정면만 맞춰요. 움직임까지 맞추려면 정밀 측정으로 재 주세요.")
             : result.refineApplied ? K ("1차 측정과 2차 폐루프 정밀 보정을 함께 적용했어요. 언제든 원복할 수 있어요.")
                                    : K ("이제 이 값으로 소리를 맞춰요.");
    addLog (K ("귀 측정 파일을 바꿨어요: ") + target.getFullPathName());
    if (how.otherFormat)
        addLog (K ("움직였을 때의 필터는 뺐어요 (샘플레이트나 형식이 전과 다름)."));
    else if (keptPoses || how.leftOut())
        addLog (K (keptPoses ? "움직였을 때의 필터는 전에 잰 것을 이어 써요"
                 : how.otherMic  ? "움직였을 때의 필터는 뺐어요, 마이크 보정이 전과 다름" : "움직였을 때의 필터는 뺐어요") + K (" (배치가 닮은 정도 ")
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
        proc.applyUnifiedHeadTrackCalibration (true, cal.mirrorX, cal.newScale, cal.hasZero, cal.zeroCx, cal.zeroCy, cal.zeroFaceW, cal.zeroYawDeg,
                                               true, cal.faceDepthCalibrated ? cal.faceDepthScale : -1.0f,
                                               cal.lensCalibrated ? cal.lensTanHalfHfov2 : -1.0f,
                                               cal.lensCalibrated ? cal.lensRadialK1 : 99.0f);
        result.calibration.hasZero = cal.hasZero;
        addLog ((cal.hasZero ? K ("헤드트래킹의 영점을 맞추고 켰어요.") : K ("헤드트래킹을 켰어요. 영점은 그대로 둬요."))
                + (cal.scaleCalibrated ? K (" 거리 배율 ") + juce::String (cal.newScale, 2) : juce::String())
                + (cal.mirrorFlipped ? K (" 좌우 반전도 바로잡았어요.") : juce::String()));
    }
    auto syncXtchStoredDist = [&] (float wantDistCm)
    {
        xtc::meas::RawFile rawNew;
        if (! xtc::meas::readXtch (U (target.getFullPathName()), rawNew))
            return;
        const bool needAuto = rawNew.hasAutoGeometry && std::abs (rawNew.autoDistCm - wantDistCm) > 0.05f;
        const bool needPose = rawNew.hasPoseGeometry && std::abs (rawNew.poseDistCm - wantDistCm) > 0.05f;
        if (! needAuto && ! needPose)
            return;
        if (rawNew.hasAutoGeometry) rawNew.autoDistCm = wantDistCm;
        if (rawNew.hasPoseGeometry) rawNew.poseDistCm = wantDistCm;
        const auto tmpXtch = target.getSiblingFile (target.getFileName() + ".new");
        if (xtc::meas::writeXtch (U (tmpXtch.getFullPathName()), rawNew))
        {
            xtc::meas::moveFileOver (U (tmpXtch.getFullPathName()), U (target.getFullPathName()));
            proc.notifyEarsFileReplaced();
        }
        tmpXtch.deleteFile();
    };
    askForZero = (! cal.applied || ! cal.hasZero) && ! result.old && proc.isHeadTrackingEnabled();
    const bool setupChanged = how.otherSetup || physSetupChanged;
    if (result.autoGeomValid)
    {
        if (setupChanged)
        {
            const float dCm  = result.seenDistOk ? result.seenDistCm     : xtc::ht::kDefaultSpeakerDistCm;
            const float dW   = result.seenDistOk ? result.seenDistWeight : 0.0f;
            const float dLag = result.seenDistOk ? result.seenDistLagUs  : 0.0f;
            syncXtchStoredDist (dCm);
            proc.setSpeakerGeometry (result.autoSpkAngle, dCm, false, false, dW, dLag);
        }
        else
        {
            syncXtchStoredDist (result.autoSpkDistCm);
            proc.setSpeakerGeometry (result.autoSpkAngle, result.autoSpkDistCm, false, false, result.autoSpkDistWeight, result.autoSpkDistLagUs);
        }
    }
    else if (result.frontItdAngleValid)
    {
        if (setupChanged)
        {
            syncXtchStoredDist (xtc::ht::kDefaultSpeakerDistCm);
            proc.setSpeakerGeometry (result.frontItdAngle, xtc::ht::kDefaultSpeakerDistCm, false, false, 0.0f, 0.0f);
        }
        else if (result.frontDistValid)
        {
            syncXtchStoredDist (result.frontDistCm);
            proc.setSpeakerGeometry (keptPoses ? proc.getSpeakerHalfAngleDeg() : result.frontItdAngle,
                                     result.frontDistCm, false, false, result.frontDistWeight, result.frontDistLagUs);
        }
        else if (! keptPoses)
            proc.setSpeakerGeometry (result.frontItdAngle, proc.getSpeakerDistCm(), false, false);
    }
    else if (setupChanged)
    {
        syncXtchStoredDist (xtc::ht::kDefaultSpeakerDistCm);
        proc.setSpeakerGeometry (xtc::ht::kDefaultSpeakerHalfAngleDeg, xtc::ht::kDefaultSpeakerDistCm, false, false, 0.0f, 0.0f);
    }
    else if (proc.isSpeakerGeometryManual() && ! keptPoses)
        proc.setSpeakerGeometry (xtc::ht::kDefaultSpeakerHalfAngleDeg, proc.getSpeakerDistCm(), false, false);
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
    if (! proc.syncActiveEarProfile())
    {
        result.error = K ("지금 쓰는 프로필을 저장하지 못해서 바꾸지 않았어요. 다시 눌러 주세요.");
        addLog (result.error);
        outcome = Outcome::failed;
        updateButtons();
        refresh();
        return;
    }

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
    xtc::ht::RoomVisionBlock rvNew {};
    const bool hasVisFpNew = proc.getHeadTrackRoomVision (rvNew) && (rvNew.flags & 1u) != 0u;
    xtc::meas::appendRoomHistoryFromXtch (U (histFile.getFullPathName()), U (target.getFullPathName()),
                                          juce::Time::currentTimeMillis(), true, hasVisFpNew ? rvNew.visFp : nullptr);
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
        // Reset faceDepthScale to 1.0f if not calibrated on this brand-new listener (never inherit previous listener's depth scale!)
        proc.applyUnifiedHeadTrackCalibration (true, cal.mirrorX, cal.newScale, true, cal.zeroCx, cal.zeroCy, cal.zeroFaceW, cal.zeroYawDeg,
                                               false, cal.faceDepthCalibrated ? cal.faceDepthScale : 1.0f,
                                               cal.lensCalibrated ? cal.lensTanHalfHfov2 : -1.0f,
                                               cal.lensCalibrated ? cal.lensRadialK1 : 99.0f);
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

    // A brand-new listener profile must start from this take's standalone distance (never pooled with the previous listener's weight)
    auto syncNewProfDist = [&] (float wantDistCm)
    {
        xtc::meas::RawFile rawNew;
        if (! xtc::meas::readXtch (U (target.getFullPathName()), rawNew))
            return;
        const bool needAuto = rawNew.hasAutoGeometry && std::abs (rawNew.autoDistCm - wantDistCm) > 0.05f;
        const bool needPose = rawNew.hasPoseGeometry && std::abs (rawNew.poseDistCm - wantDistCm) > 0.05f;
        if (! needAuto && ! needPose)
            return;
        if (rawNew.hasAutoGeometry) rawNew.autoDistCm = wantDistCm;
        if (rawNew.hasPoseGeometry) rawNew.poseDistCm = wantDistCm;
        const auto tmpXtch = target.getSiblingFile (target.getFileName() + ".new");
        if (xtc::meas::writeXtch (U (tmpXtch.getFullPathName()), rawNew))
        {
            xtc::meas::moveFileOver (U (tmpXtch.getFullPathName()), U (target.getFullPathName()));
            proc.notifyEarsFileReplaced();
        }
        tmpXtch.deleteFile();
    };
    if (result.autoGeomValid)
    {
        const float newDistCm  = result.seenDistOk ? result.seenDistCm     : xtc::ht::kDefaultSpeakerDistCm;
        const float newDistW   = result.seenDistOk ? result.seenDistWeight : 0.0f;
        const float newDistLag = result.seenDistOk ? result.seenDistLagUs  : 0.0f;
        syncNewProfDist (newDistCm);
        proc.setSpeakerGeometry (result.autoSpkAngle, newDistCm, false, false, newDistW, newDistLag);
    }
    else if (result.frontItdAngleValid)
    {
        syncNewProfDist (xtc::ht::kDefaultSpeakerDistCm);
        proc.setSpeakerGeometry (result.frontItdAngle, xtc::ht::kDefaultSpeakerDistCm, false, false, 0.0f, 0.0f);
    }
    else
    {
        syncNewProfDist (xtc::ht::kDefaultSpeakerDistCm);
        proc.setSpeakerGeometry (xtc::ht::kDefaultSpeakerHalfAngleDeg, xtc::ht::kDefaultSpeakerDistCm, false, false, 0.0f, 0.0f);
    }

    juce::String profErr;
    if (! proc.registerCurrentAsNewProfile (desired, profErr))
    {
        // The list still names the listener before. Their own files are put back into use: otherwise the next change of the zero
        // would store this measurement over their ears.
        applied = ! proc.reloadActiveEarProfile();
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
    const auto liveVerifyMetaFile = ClearXtcProcessor::getSignalFolder().getChildFile ("LucidField-live-verify.txt");
    const auto liveScanTrajFile   = ClearXtcProcessor::getSignalFolder().getChildFile ("LucidField-scan-traj.txt");
    xtc::closedloop::LiveVerifyPosture verifyPosture {};
    const int64_t wavModMs = (job == Job::analyze && wav.existsAsFile()) ? wav.getLastModificationTime().toMilliseconds() : 0;

    // USB one-stop Phase 2 state (shared across Stage 1 -> Stage 1 analysis -> Phase 2 front-return lock & closed-loop capture)
    std::unique_ptr<MeasuringFlagLease> livePhase2Lease;
    std::string liveInName;
    Prompts livePrompts;
    bool liveByCam = false;
    GuidedPoseSample stage1FrontBase {};
    bool hasStage1FrontBase = false;
    auto readGuidedPose = [this, uncalRefCy = 0.5f, uncalRefFw = 0.0f] () mutable -> GuidedPoseSample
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
            xtc::ht::PosePrecisionBlock prec {};
            const bool  havePrec = proc.getHeadTrackPrecision (prec)
                                && std::abs (prec.captureEpochMs - p.frameMs) <= 50;
            const float lensT   = (havePrec && prec.lensTanHalfHfov2 > 0.5f)
                                ? xtc::ht::clampTanHalfHfov2 (prec.lensTanHalfHfov2) : xtc::ht::kDefaultTanHalfHfov2;
            const float lensK1  = havePrec ? xtc::ht::clampRadialK1 (prec.lensRadialK1) : 0.0f;
            const float fAsp    = (p.frameWidth > 0 && p.frameHeight > 0)
                                ? (float) p.frameHeight / (float) p.frameWidth : (9.0f / 16.0f);
            const float camDist = hasCalZero ? xtc::ht::webcamDistanceCm (p, c) : xtc::ht::distanceByFaceCm (refFw, lensT);
            const float roomYaw = p.yawDeg + (float) xtc::lookingAtCameraDeg (p.xCm, p.zCm, camDist);
            const float tz      = havePrec
                                ? xtc::ht::trustedDepthConcordantCm (p.zCm, camDist, roomYaw, prec.nodDeg,
                                                                     prec.picBoxRatio, prec.zeroPicBoxRatio,
                                                                     (prec.flags & 1u) != 0u,
                                                                     (prec.flags & 4u) != 0u ? prec.upperScaleRatio : 0.0f,
                                                                     (prec.flags & 2u) != 0u)
                                : xtc::ht::trustedDepthCm (p.zCm, camDist, roomYaw);
            const float zScale  = std::clamp (std::clamp (c.acousticScaleFactor, 0.35f, 2.8f), 0.75f, 1.10f);
            const float zCurTr  = std::clamp (camDist - tz / zScale, 25.0f, std::max (320.0f, camDist + 140.0f));
            float uRawCx = p.rawCx, uRawCy = p.rawCy, uRawW = p.rawFaceW;
            float uRefCx = c.zeroCx, uRefCy = refCy, uRefW = std::max (0.02f, refFw);
            if (std::abs (lensK1) >= 1.0e-5f)
            {
                xtc::ht::undistortNormPose (p.rawCx, p.rawCy, p.rawFaceW, lensT, lensK1, fAsp, uRawCx, uRawCy, uRawW);
                xtc::ht::undistortNormPose (c.zeroCx, refCy, std::max (0.02f, refFw), lensT, lensK1, fAsp, uRefCx, uRefCy, uRefW);
            }
            float latRefCx = uRawCx;
            if (havePrec && (prec.flags & 8u) != 0u && std::isfinite (prec.reserved[0])
                && prec.reserved[0] >= 0.02f && prec.reserved[0] <= 0.98f)
            {
                float uRCx = prec.reserved[0], uRCy = p.rawCy, uRW = p.rawFaceW;
                if (std::abs (lensK1) >= 1.0e-5f)
                    xtc::ht::undistortNormPose (prec.reserved[0], p.rawCy, p.rawFaceW, lensT, lensK1, fAsp, uRCx, uRCy, uRW);
                latRefCx = uRCx;
            }

            sOut.camLocked   = true;
            sOut.xCm         = xtc::ht::trustedLateralCm (p.xCm, p.zCm, tz, latRefCx, c.mirrorX != 0, c.acousticScaleFactor, lensT);
            sOut.yCm         = xtc::ht::computeHeightCmAtDepth (uRawCy, zCurTr, uRefCy, camDist, c.acousticScaleFactor, fAsp, lensT);
            sOut.zCm         = p.zCm;
            sOut.trustedZCm  = tz;
            sOut.hasTrustedZ = true;
            sOut.yawDeg      = p.yawDeg;
            sOut.nearSeat    = ! hasCalZero || (std::abs (sOut.xCm) < 12.0f && std::abs (tz) < 15.0f);
        }
        return sOut;
    };

    auto makeLiveClosedLoopOpts = [&] (const juce::File& earsFile)
    {
        xtc::closedloop::RuntimeDesignOpts opts;
        opts.extendedBassTail     = true;
        opts.delay48k             = 384;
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

    if (job == Job::refinePlay)
    {
        const auto curFile = ClearXtcProcessor::getMyEarsFile();
        RawFile baseRaw;
        if (curFile == juce::File() || ! curFile.existsAsFile() || ! readXtch (U (curFile.getFullPathName()), baseRaw))
            return fail (K ("2차 보정을 시작하려면 먼저 내 귀 측정 파일이 필요해요."));

        std::string err;
        xtc::closedloop::ClosedLoopSpec clSpec;
        clSpec.wait = waitSec;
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
                U (outputDevice()), {},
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
                nullptr, &fs, err,
                [&] (double t) { elapsed = t; }, &cancel);
        }
        if (! played)
            return fail (S (err));
        text << K ("2차 보정 신호 재생이 끝났어요. 녹음을 멈추고 녹음 파일을 열면 잔차를 계산해요.");
        finish();
        return;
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
                                                                                                                    (prec.flags & 1u) != 0u,
                                                                                                                    (prec.flags & 4u) != 0u ? prec.upperScaleRatio : 0.0f,
                                                                                                                    (prec.flags & 2u) != 0u)
                                                                               : xtc::ht::trustedDepthCm (p.zCm, camDist, roomYaw);
                                                           const float lensT  = (havePrec && prec.lensTanHalfHfov2 > 0.5f)
                                                                              ? xtc::ht::clampTanHalfHfov2 (prec.lensTanHalfHfov2) : xtc::ht::kDefaultTanHalfHfov2;
                                                           const float lensK1 = havePrec ? xtc::ht::clampRadialK1 (prec.lensRadialK1) : 0.0f;
                                                           const float fAsp   = (p.frameWidth > 0 && p.frameHeight > 0)
                                                                              ? (float) p.frameHeight / (float) p.frameWidth : (9.0f / 16.0f);
                                                           float uRawCx = p.rawCx, uRawCy = p.rawCy, uRawW = p.rawFaceW;
                                                           if (std::abs (lensK1) >= 1.0e-5f)
                                                               xtc::ht::undistortNormPose (p.rawCx, p.rawCy, p.rawFaceW, lensT, lensK1, fAsp, uRawCx, uRawCy, uRawW);
                                                           sumX += xtc::ht::trustedLateralCm (p.xCm, p.zCm, tz, uRawCx, c.mirrorX != 0, c.acousticScaleFactor, lensT);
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
            liveInName = inName;
        }
        const auto voiceFolderName = runSeq.protocol == Protocol::tracking7   ? "clearxtc_voice_t8_v3"
                                   : runSeq.brisk                             ? "clearxtc_voice_qfu_v3"
                                   : runSeq.protocol == Protocol::quickFront2 ? "clearxtc_voice_qf_v3"
                                                                              : "clearxtc_voice_v3";
        const auto voiceDir = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile (voiceFolderName);
        Prompts prompts;
        if (makeVoicePrompts (U (voiceDir.getFullPathName()), runSeq.wait, runSeq.positions, err, runSeq.protocol, runSeq.brisk) > 0)
            loadPrompts (U (voiceDir.getFullPathName()), runSeq.positions, prompts);
        else
            text << S (err) << "\n";
        livePrompts = prompts;
        // For USB one-stop 2-phase capture, suppress Stage 1's "측정이 모두 끝났습니다" so the user keeps the mics in for Phase 2!
        Prompts stage1Prompts = prompts;
        if (job == Job::live)
            stage1Prompts.end = {};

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
        liveByCam = byCam;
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
        // Single MeasuringFlagLease stays alive continuously across Stage 1 + Stage-1 calc + Phase 2 for Job::live!
        livePhase2Lease = std::make_unique<MeasuringFlagLease>();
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
                U (outputDevice()), inName, runSeq, &stage1Prompts, byCam,
                readGuidedPose,
                [&] (int zIdx)
                {
                    if (zIdx == 0 || (zIdx == 4 && ! hasStage1FrontBase))
                    {
                        const auto fp = readGuidedPose();
                        if (fp.camLocked)
                        {
                            stage1FrontBase = fp;
                            hasStage1FrontBase = true;
                        }
                    }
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
                U (outputDevice()), inName, runSeq, &stage1Prompts, job == Job::live ? &rec : nullptr, &fs, err,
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
        if (job != Job::live)
            livePhase2Lease.reset();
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
        const auto capDiskCfg = xtc::ht::loadPersistedConfig (sigFolderUtf8);
        liveSession.faceDepthScaleAtCapture   = capDiskCfg.faceDepthScale;
        liveSession.lensTanHalfHfov2AtCapture = capDiskCfg.lensTanHalfHfov2;
        liveSession.lensRadialK1AtCapture     = capDiskCfg.lensRadialK1;
        liveSession.frameAspectAtCapture      = (startPose.frameWidth > 0 && startPose.frameHeight > 0)
                                              ? std::clamp ((float) startPose.frameHeight / (float) startPose.frameWidth, 0.35f, 1.5f)
                                              : (9.0f / 16.0f);
        liveSession.sweepSec         = runSeq.sweepSec;
        liveSession.gapLRSec         = runSeq.gapLRSec;
        liveSession.heardAfterSec    = liveSession.webcamDriven && job == Job::live ? gSched.heardAfterSec : -1.0;
        liveSession.zones.clear();
        int validCamCount = 0;
        double sumSweptDist = 0.0, sumSweptAsp = 0.0;
        int nSweptDist = 0, nSweptAsp = 0;
        for (int zk = 0; zk < runSeq.positions; ++zk)
        {
            const double stL = liveSession.webcamDriven ? gSched.actualStartL[(size_t) zk] : runSeq.startL (zk);
            const double stR = liveSession.webcamDriven ? gSched.actualStartR[(size_t) zk] : runSeq.startR (zk);
            const auto& acc  = accum[(size_t) zk][liveSession.webcamDriven ? (size_t) juce::jlimit (0, 2, gSched.take[(size_t) zk]) : 0];
            auto zp = acc.finish (zk, stL, stR);
            if (zp.camValid)
            {
                ++validCamCount;
                if (acc.meanCamDistCm() > 1.0f)   { sumSweptDist += acc.meanCamDistCm();   ++nSweptDist; }
                if (acc.meanFrameAspect() > 0.1f) { sumSweptAsp  += acc.meanFrameAspect(); ++nSweptAsp;  }
            }
            liveSession.zones.push_back (zp);
        }
        if (nSweptDist > 0) liveSession.camDistAtCapture     = xtc::ht::asDistanceCm ((float) (sumSweptDist / (double) nSweptDist));
        if (nSweptAsp > 0)  liveSession.frameAspectAtCapture = std::clamp ((float) (sumSweptAsp / (double) nSweptAsp), 0.35f, 1.5f);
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
        out.recording = recordDir.getChildFile (K ("녹음.wav"));
        writeWav (U (out.recording.getFullPathName()), fs, rec);
        xtc::ht::saveMeasurePoseSession (liveSession, U (recordDir.getChildFile (K (kSessionName)).getFullPathName()));     // when its sweeps were: to read it again
    }
    else
    {
        if (! readWav (U (wav.getFullPathName()), fs, rec) || rec.empty() || rec[0].empty())
            return fail (K ("파일을 읽지 못했어요. WAV 파일(16, 24, 32비트)인지 확인해 주세요."));
        if (const auto coarse = recordingTooCoarse (fs); ! coarse.empty())
            return fail (S (coarse));
        newRecordDir();
        wav.copyFileTo (recordDir.getChildFile (K ("녹음.wav")));
    }

    if (job == Job::live)
        inlinePhase = 1;
    else
        elapsed = -2.0;
    text << S (format ("녹음: %.1f초, %d채널, %.0f Hz\n", (double) rec[0].size() / fs, (int) rec.size(), fs));
    const auto activeMicCal = proc.getDualMicCal();
    const xtc::miccal::DualMicCal* micCalPtr = activeMicCal.anyValid() ? &activeMicCal : nullptr;
    if (micCalPtr != nullptr)
    {
        juce::String mcLog = K ("이어마이크 칼리브레이션 적용: ");
        if (activeMicCal.left.valid)
            mcLog += K ("왼쪽 ") + juce::String::fromUTF8 (activeMicCal.left.name.c_str()) + " (" + juce::String::fromUTF8 (activeMicCal.left.rangeSummary().c_str()) + ")";
        if (activeMicCal.bothValid()) mcLog += " · ";
        if (activeMicCal.right.valid)
            mcLog += K ("오른쪽 ") + juce::String::fromUTF8 (activeMicCal.right.name.c_str()) + " (" + juce::String::fromUTF8 (activeMicCal.right.rangeSummary().c_str()) + ")";
        text << mcLog << "\n";
    }
    const auto logFile  = recordDir.getChildFile (K ("분석 결과.txt"));
    const auto baseFile = ClearXtcProcessor::getMyEarsFile();

    // 0) Auto-detect Live Active-XTC & Head-Tracking Real-Ear Verification (read-only: never modifies my-ears.xtch!)
    if (job == Job::checkUsb || (job == Job::analyze && xtc::closedloop::isLiveVerifyRecording (rec, fs, {}, &cancel)))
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
                xtc::ht::TextIn iss (liveVerifyMetaFile.loadFileAsString().trim().toStdString());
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
        const auto vRep = xtc::closedloop::analyzeLiveVerify (std::move (rec), fs, vSpec, verifyPosture, &cancel, micCalPtr);
        if (! vRep.ok)
        {
            out.error = S (vRep.error);
            text << out.error << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
            logFile.replaceWithText (text);
            finish();
            return;
        }
        out.checked        = true;
        out.good           = ! vRep.weak;
        out.xtcWasOn       = ! verifyPosture.valid || verifyPosture.xtcActive;
        out.left[0]        = (float) vRep.sep100Db[0];     // 125-400 Hz (저음)
        out.left[1]        = (float) vRep.sepMid100Db;     // 400-1.6k Hz (중음)
        out.left[2]        = (float) vRep.sepHi100Db;      // 1.6-3.5k Hz (중고음)
        out.left6[0]       = (float) vRep.sep6Db[0];
        out.left6[1]       = (float) vRep.sepMid6Db;
        out.left6[2]       = (float) vRep.sepHi6Db;
        out.core100        = (float) vRep.sepCore100Db;
        out.core6          = (float) vRep.sepCore6Db;
        out.micCalMask     = vRep.micCalMask;

        // 39-2: Persist real-ear measured XTC cancellation ONLY when verification passed (!vRep.weak),
        // posture metadata is known (or captured live via USB), webcam zero is not displaced (when HT is ON),
        // and tracked posture is within the front sweet spot.
        const bool htActive     = verifyPosture.valid ? verifyPosture.htOn : proc.isHeadTrackingEnabled();
        const auto seatSt       = proc.getSeatZeroState();
        const bool zeroAtSeat   = ! htActive || ! seatSt.off;
        const bool postureKnown = verifyPosture.valid || (job == Job::checkUsb);
        const bool onFrontSeat  = postureKnown && zeroAtSeat
                               && (! verifyPosture.valid || ! verifyPosture.htOn
                                   || (verifyPosture.htLocked && std::abs (verifyPosture.xCm) < 5.0f && std::abs (verifyPosture.zCm) < 18.0f));
        const bool freshForEars = (job != Job::analyze) || (wavModMs == 0) || ! baseFile.existsAsFile()
                               || (wavModMs >= baseFile.getLastModificationTime().toMilliseconds() - 300000LL);
        if (out.xtcWasOn && out.good && onFrontSeat && freshForEars && baseFile.existsAsFile())
        {
            ClearXtcProcessor::LiveVerifyRecord lvr;
            lvr.valid           = true;
            lvr.measuredMs      = (wavModMs > 0) ? wavModMs : juce::Time::currentTimeMillis();
            lvr.activeTaps      = (verifyPosture.valid && verifyPosture.activeTaps > 0) ? verifyPosture.activeTaps : proc.getActiveTaps();
            for (int b = 0; b < 3; ++b)
            {
                lvr.band100[b] = -out.left[b];
                lvr.band6[b]   = -out.left6[b];
            }
            lvr.core100         = -out.core100;
            lvr.core6           = -out.core6;
            out.savedToMain     = proc.saveLiveVerifyRecord (lvr);
        }
        text << S (vRep.summaryText) << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
        logFile.replaceWithText (text);
        finish();
        return;
    }

    // 1) Coherent 2nd-Stage Closed-Loop Residual Refinement ("XTCR" trailer, reversible, zero-C0^-1)
    if (job == Job::analyze)
    {
        const bool isStdCl    = xtc::closedloop::isClosedLoopRecording (rec, fs, {}, &cancel);
        const auto clInlineSp = xtc::closedloop::ClosedLoopSpec::makeInlineUsb();
        const bool isInlineCl = ! isStdCl && xtc::closedloop::isClosedLoopRecording (rec, fs, clInlineSp, &cancel);
        if (isStdCl || isInlineCl)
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
            const xtc::closedloop::ClosedLoopSpec clSpec = isInlineCl ? clInlineSp : xtc::closedloop::ClosedLoopSpec {};
            const auto clOpts = makeLiveClosedLoopOpts (baseFile);
            const auto clRep = xtc::closedloop::analyzeClosedLoopIlc (std::move (rec), fs, clSpec, baseRaw, refinedRaw, &cancel, clOpts, micCalPtr);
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
            out.refineMidBefore = (float) clRep.measMidDb;
            out.refineMidAfter  = (float) clRep.postMidDb;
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
    }

    // 1b) Legacy 45-Second Continuous Free-Move 3D Acoustic Scan WAV backward compatibility
    const bool isScan = job == Job::analyze && isContinuousScanRecording (rec, fs, {}, &cancel);
    if (cancel.load())
        return fail (K ("측정을 멈췄어요."));             // none of the above looked at all of it
    if (isScan)
    {
        if (liveScanTraj.empty())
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
        const auto sSpec = ContinuousScanSpec::make (juce::jmin (waitSec, 6.0), false);
        RawFile scanRaw;
        const auto sRep = analyzeContinuousScan (std::move (rec), fs, sSpec, liveScanTraj, spkAngle, spkDistCm, scanRaw, &cancel, micCalPtr);
        if (! sRep.ok)
        {
            out.error = S (sRep.error);
            text << out.error << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
            logFile.replaceWithText (text);
            finish();
            return;
        }
        if (! liveScanTraj.empty())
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

        text << S (sRep.summaryText);
        const auto file = recordDir.getChildFile ("ClearXTC-my-ears.xtch");
        if (writeXtch (U (file.getFullPathName()), scanRaw))
        {
            const std::string existingPath = (baseFile != juce::File() && baseFile.existsAsFile()) ? U (baseFile.getFullPathName()) : std::string();
            out.file  = file;
            out.depth = compareFrontFilters (U (file.getFullPathName()), existingPath);
            if (out.depth.ok)
                text << S (format ("정면 기준 크로스토크 캔슬(250–1000 Hz, 예측): 쓰던 필터 %.1f dB, 새 필터 %.1f dB\n", out.depth.before, out.depth.now));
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
        a = analyze (std::move (rec), fs, runSeq, 6.0, &cancel, true, spkAngle, spkDistCm, micCalPtr);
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
            return analyze (rec, fs, candSeq, 6.0, &cancel, partly, spkAngle, spkDistCm, micCalPtr);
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
            a = analyzeAutoOpenLoop (rec, fs, 6.0, &cancel, nullptr, spkAngle, spkDistCm, micCalPtr);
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
    // Where the loudspeakers stand and how the webcam's picture counts are solved together, or both stay as they are (solvePlacement)
    {
        WebcamSettings at;
        if (sessionMatches)
            at = { liveSession.mirrorXAtCapture, liveSession.scaleAtCapture, liveSession.camDistAtCapture, liveSession.faceDepthScaleAtCapture,
                   liveSession.lensTanHalfHfov2AtCapture, liveSession.lensRadialK1AtCapture, liveSession.frameAspectAtCapture };
        else
            at.scale = proc.getHeadTrackAcousticScale();

        PlacementInUse inUse;
        const auto cfgNow      = xtc::ht::loadPersistedConfig (sigFolderUtf8);
        inUse.halfAngleDeg     = spkAngle;
        inUse.distCm           = spkDistCm;
        // Never pool an archived old WAV backwards into newer live weights, nor double-count
        inUse.distWeight       = out.old ? 0.0 : cfgNow.speakerDistWeight;
        inUse.distLagUs        = out.old ? 0.0 : cfgNow.speakerDistLagUs;
        inUse.scale            = cfgNow.acousticScaleFactor;
        inUse.lensTanHalfHfov2 = cfgNow.lensTanHalfHfov2;
        inUse.lensRadialK1     = cfgNow.lensRadialK1;
        // The usual angle beside a file that has none of its own says nothing about where the loudspeakers stood
        if (RawFile now; baseFile != juce::File() && baseFile.existsAsFile() && readXtch (U (baseFile.getFullPathName()), now)
                         && (now.hasAutoGeometry || std::abs (spkAngle - (double) xtc::ht::kDefaultSpeakerHalfAngleDeg) > 0.05))
        {
            inUse.frontItdUs = frontMeanItdUs (now);
            if (! out.old && inUse.distLagUs <= 0.0)
                inUse.distLagUs = frontLagUs (now);
        }

        const auto placed  = solvePlacement (a, optZones, at, inUse);
        effectiveSpkAngle  = placed.halfAngleDeg;
        effectiveSpkDistCm = placed.distCm;
        out.seenDistOk     = placed.seen.ok();
        if (out.seenDistOk)
        {
            out.seenDistCm     = (float) std::clamp (1.0 / placed.seen.perCm, 45.0, 500.0);
            out.seenDistWeight = (float) std::min (6500.0, placed.seen.weight);
            out.seenDistLagUs  = (float) std::max (0.0, placed.seen.frontLagUs);
        }
        if (sessionMatches)
            out.calibration = placed.webcam;
        if (placed.valid)
        {
            out.autoGeomValid = true;
            out.autoSpkAngle  = (float) placed.halfAngleDeg;
            out.autoSpkDistCm = (float) placed.distCm;
            out.autoSpkDistWeight = (float) placed.distWeight;
            out.autoSpkDistLagUs  = (float) placed.distLagUs;
        }
        else if (placed.byFront)
        {
            // Keep out.autoGeomValid = false for a Quick Front so an existing 8-pose shift-calibrated angle
            // is preserved when adopting poses, while relocated setups / new profiles cleanly apply frontItdAngle.
            out.frontItdAngleValid = true;
            out.frontItdAngle      = (float) placed.halfAngleDeg;
            if (placed.distWeight > 0.0)
            {
                out.frontDistValid  = true;
                out.frontDistCm     = (float) placed.distCm;
                out.frontDistWeight = (float) placed.distWeight;
                out.frontDistLagUs  = (float) placed.distLagUs;
            }
        }

        // No number for the loudspeakers' distance, here or on any screen: one take tells it only within a quarter metre or more, and
        // at the measured seat the sound does not depend on it at all (1.7 to 2.3 m: the same samples)
        if (placed.bySteps)
            text << S (format ("스피커 반각 자동 인식: %.1f°\n", effectiveSpkAngle));
        else if (placed.valid || placed.byFront)
        {
            const char* how = inUse.frontItdUs <= 0.0                          ? "스피커 반각 자동 인식(정면 ITD): %.1f°\n"
                            : std::abs (effectiveSpkAngle - spkAngle) < 0.05 ? "스피커 반각은 쓰던 값 그대로: %.1f° (이번 측정만으로는 알 수 없어요)\n"
                                                                             : "스피커가 옮겨진 만큼 반각을 고쳤어요: %.1f°\n";
            text << S (format (how, effectiveSpkAngle));
        }
    }
    if (sessionMatches)
    {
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
        // USB One-Stop Phase 2: In-memory Stage-1 C0 -> webcam frontal return lock -> 14.9 s closed-loop XTCR calibration
        // while keeping the single MeasuringFlagLease alive continuously!
        if (job == Job::live && ! cancel.load())
        {
            RawFile stage1Raw;
            if (readXtch (U (file.getFullPathName()), stage1Raw) && ! stage1Raw.longFront.empty())
            {
                const bool  savedAutoGeomValid = out.autoGeomValid;
                const float savedAutoSpkAngle  = out.autoSpkAngle;
                const float savedAutoSpkDistCm = out.autoSpkDistCm, savedAutoSpkDistWeight = out.autoSpkDistWeight, savedAutoSpkDistLagUs = out.autoSpkDistLagUs;
                // For Quick Front with a compatible existing multi-pose file, pre-adopt off-center XTPM/XTCE & autoDistCm
                // so Phase 2 designs C0 with the exact inherited geometry and keeps all poses in one unified .xtch!
                if (runSeq.protocol == Protocol::quickFront2 && baseFile != juce::File() && baseFile.existsAsFile())
                {
                    const auto adoptedTmp = recordDir.getChildFile ("stage1-adopted.xtch");
                    const auto ad = adoptMeasurement (U (file.getFullPathName()), U (baseFile.getFullPathName()), U (adoptedTmp.getFullPathName()));
                    RawFile adRaw;
                    if (ad.ok && ad.keptPoses && readXtch (U (adoptedTmp.getFullPathName()), adRaw))
                    {
                        stage1Raw = std::move (adRaw);
                        out.preAdoptedPoses = true;
                        if (stage1Raw.hasAutoGeometry)
                        {
                            effectiveSpkAngle = stage1Raw.autoHalfAngleDeg;
                            if (out.frontDistValid)
                            {
                                effectiveSpkDistCm    = out.frontDistCm;
                                stage1Raw.autoDistCm  = (float) effectiveSpkDistCm;
                                if (stage1Raw.hasPoseGeometry) stage1Raw.poseDistCm = (float) effectiveSpkDistCm;
                                out.autoGeomValid     = true;
                                out.autoSpkAngle      = (float) effectiveSpkAngle;
                                out.autoSpkDistCm     = out.frontDistCm;
                                out.autoSpkDistWeight = out.frontDistWeight;
                                out.autoSpkDistLagUs  = out.frontDistLagUs;
                            }
                            else
                            {
                                effectiveSpkDistCm    = stage1Raw.autoDistCm;
                                out.autoGeomValid     = true;
                                out.autoSpkAngle      = (float) effectiveSpkAngle;
                                out.autoSpkDistCm     = (float) effectiveSpkDistCm;
                                out.autoSpkDistWeight = -1.0f;
                            }
                        }
                        else if (stage1Raw.hasPoseGeometry)
                        {
                            effectiveSpkAngle  = stage1Raw.poseHalfAngleDeg;
                            effectiveSpkDistCm = out.frontDistValid ? out.frontDistCm : stage1Raw.poseDistCm;
                        }
                    }
                    adoptedTmp.deleteFile();
                }

                // CRITICAL: fresh measurement starts at age=0h -> AUDIODG.EXE runs roomInvariantMix=0.0!
                xtc::closedloop::RuntimeDesignOpts inlineClOpts;
                inlineClOpts.extendedBassTail     = true;
                inlineClOpts.delay48k             = 384;
                inlineClOpts.roomInvariantMix     = 0.0;
                inlineClOpts.halfAngleDegOverride = effectiveSpkAngle;
                inlineClOpts.distCmOverride       = effectiveSpkDistCm;

                // Phase 2 Front-Return Gate: wait until listener returns comfortably to the backrest Front zero
                inlinePhase = 2;
                if (liveByCam && hasStage1FrontBase)
                {
                    PoseAutoTriggerState p2Trig;
                    p2Trig.resetSession();
                    p2Trig.holdRequiredSec = 0.65;
                    p2Trig.maxWaitSec      = 8.0;
                    p2Trig.maxFrontZ       = 6.5f;
                    if (out.calibration.mirrorFlipped)
                    {
                        p2Trig.inferredSign = -1.0f;
                        p2Trig.signLocked   = true;
                    }
                    const float baseZ = stage1FrontBase.hasTrustedZ ? stage1FrontBase.trustedZCm : stage1FrontBase.zCm;
                    p2Trig.setFrontBaseline (stage1FrontBase.xCm, baseZ, stage1FrontBase.yawDeg, stage1FrontBase.yCm);
                    p2Trig.beginZone (4, 0.0);
                    const int64_t p2StartMs = xtc::ht::nowEpochMs();
                    while (! cancel.load())
                    {
                        const double nowS = 0.001 * (double) (xtc::ht::nowEpochMs() - p2StartMs);
                        const auto fp = readGuidedPose();
                        const float p2Z = fp.hasTrustedZ ? fp.trustedZCm : fp.zCm;
                        const auto ev = p2Trig.update (Protocol::tracking7, 4, nowS,
                                                       fp.camLocked, fp.xCm, p2Z, fp.yawDeg, fp.yCm);
                        guidedSeen     = fp.camLocked;
                        guidedOnTarget = ev.inTarget;
                        guidedHeld     = ev.holdProgress;
                        guidedX        = ev.relXCm;
                        guidedY        = ev.relYCm;
                        guidedZ        = ev.relZCm;
                        guidedYaw      = ev.relYawDeg;
                        if (ev.readyToFire)
                            break;
                        juce::Thread::sleep (20);
                    }
                }
                else
                {
                    const int settleMs = (runSeq.protocol == Protocol::tracking7) ? 2000 : 400;
                    for (int w = 0; w < settleMs && ! cancel.load(); w += 25)
                        juce::Thread::sleep (25);
                }

                // Phase 2 Closed-Loop 14.9 s playback & capture (still under the single MeasuringFlagLease!)
                std::vector<std::vector<float>> recCl;
                double fsCl = 0.0;
                std::string clErr;
                bool clPlayed = false;
                const auto clInline = xtc::closedloop::ClosedLoopSpec::makeInlineUsb();
                if (! cancel.load())
                {
                    inlinePhase = 3;
                    inlinePhase2Elapsed = 0.0;
                    Prompts p2Prompts;
                    p2Prompts.end = livePrompts.end;
                    clPlayed = playCustomAndRecord (
                        U (outputDevice()), liveInName,
                        [&] (double fsOut, int chOut, std::vector<std::vector<float>>& chBuffers, std::string& bErr)
                        {
                            std::vector<float> bufL, bufR;
                            if (! xtc::closedloop::makeClosedLoopSequence (clInline, fsOut, stage1Raw, bufL, bufR, bErr, &p2Prompts, inlineClOpts))
                                return false;
                            chBuffers.assign ((size_t) std::max (2, chOut), std::vector<float> (bufL.size(), 0.0f));
                            chBuffers[0] = std::move (bufL);
                            chBuffers[1] = std::move (bufR);
                            return true;
                        },
                        &recCl, &fsCl, clErr,
                        [&] (double t) { inlinePhase2Elapsed = t; }, &cancel);
                }
                // Phase 2 capture done -> release bypass lease immediately before ILC math
                livePhase2Lease.reset();

                inlinePhase = 4;
                bool mergedXtcr = false;
                if (cancel.load())
                {
                    // Every pose is in by now: a stop leaves out the closing step, not the three minutes before it
                }
                else if (clPlayed && ! recCl.empty() && ! recCl[0].empty())
                {
                    writeWav (U (recordDir.getChildFile (K ("녹음_2차폐루프.wav")).getFullPathName()), fsCl, recCl);
                    RawFile refinedRaw;
                    const auto clRep = xtc::closedloop::analyzeClosedLoopIlc (std::move (recCl), fsCl, clInline, stage1Raw, refinedRaw, &cancel, inlineClOpts, micCalPtr);
                    if (clRep.ok && clRep.applied && writeXtch (U (file.getFullPathName()), refinedRaw))
                    {
                        mergedXtcr = true;
                        out.refineApplied   = true;
                        out.refineGainDb    = clRep.unseenGainDb;
                        out.refineLowBefore = (float) clRep.measLowDb;
                        out.refineLowAfter  = (float) clRep.postLowDb;
                        out.refineMidBefore = (float) clRep.measMidDb;
                        out.refineMidAfter  = (float) clRep.postMidDb;
                        text << S (format ("2차 폐루프 정밀 보정 자동 적용 (저음 %.1f → %.1f dB, 중음 %.1f → %.1f dB, 교차검증 %+.2f dB)\n",
                                           clRep.measLowDb, clRep.postLowDb, clRep.measMidDb, clRep.postMidDb, clRep.unseenGainDb));
                    }
                    else if (clRep.ok)
                    {
                        text << S (format ("2차 폐루프 점검: 1차 필터가 이미 최적화되어 추가 잔차 보정은 생략했어요 (교차검증 %+.2f dB).\n",
                                           clRep.unseenGainDb));
                    }
                    else
                    {
                        text << K ("2차 폐루프 보정 생략: ") << S (clRep.error) << K (" (1차 측정 결과는 그대로 보존됐어요)\n");
                    }
                }
                else
                {
                    text << K ("2차 폐루프 보정 생략: ") << S (clErr.empty() ? "녹음이 비어 있어요." : clErr) << K (" (1차 측정 결과는 그대로 보존됐어요)\n");
                }
                // If XTCR wasn't merged, `file` still holds the unadopted Stage-1 front file -> restore pre-adoption geom too
                if (! mergedXtcr)
                {
                    out.preAdoptedPoses = false;
                    out.autoGeomValid   = savedAutoGeomValid;
                    out.autoSpkAngle    = savedAutoSpkAngle;
                    out.autoSpkDistCm     = savedAutoSpkDistCm;
                    out.autoSpkDistWeight = savedAutoSpkDistWeight;
                    out.autoSpkDistLagUs  = savedAutoSpkDistLagUs;
                }
            }
        }
        livePhase2Lease.reset();
        if (closing.load())
            return fail (K ("측정을 멈췄어요."));
        if (job == Job::live && cancel.load() && ! out.refineApplied)
        {
            out.closingSkipped = true;
            text << K ("마무리 보정은 멈춰서 건너뛰었어요 (1차 측정 결과는 그대로 보존됐어요)\n");
        }

        out.file = file;
        if (! out.preAdoptedPoses && runSeq.protocol == Protocol::quickFront2 && ! existingPath.empty())
        {
            const auto chkTmp = recordDir.getChildFile ("adopt-check.xtch");
            const auto adChk = adoptMeasurement (U (file.getFullPathName()), existingPath, U (chkTmp.getFullPathName()));
            chkTmp.deleteFile();
            if (adChk.leftOut())
            {
                out.dropsMovementPoses = true;
                out.dropsMovementWhy = adChk.otherSetup
                    ? K ("스피커 배치가 달라져서 적용하면 기존 다중 자세 필터는 빠져요.")
                    : adChk.otherMic
                        ? K ("마이크 보정이 달라져서 적용하면 기존 다중 자세 필터는 빠져요.")
                        : K ("녹음 방식이 달라져서 적용하면 기존 다중 자세 필터는 빠져요.");
            }
        }
        out.depth = compareFrontFilters (U (file.getFullPathName()), existingPath);
        if (out.depth.ok)
            text << S (format ("방금 잰 귀 기준 핵심 중음(250–1000 Hz, 예측 크로스토크 캔슬): 쓰던 필터 %.1f dB, 새 필터 %.1f dB\n", out.depth.before, out.depth.now));
        text << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
    }
    else
    {
        livePhase2Lease.reset();
        out.error = K ("결과를 저장하지 못했어요. 문서 폴더에 쓸 수 있는지 확인해 주세요.");
        text << "\n" << out.error << "\n" << file.getFullPathName();
    }
    logFile.replaceWithText (text);
    finish();
}
