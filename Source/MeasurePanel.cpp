#include "MeasurePanel.h"
#include "MeasureAudio.h"
#include "ClosedLoop.h"
#include "Look.h"

#include <chrono>
#include <condition_variable>

namespace
{
using ui::K;
std::string U (const juce::String& s) { return s.toStdString(); }
juce::String S (const std::string& s) { return juce::String::fromUTF8 (s.c_str()); }

juce::String env (const char* name) { return juce::SystemStats::getEnvironmentVariable (name, {}); }

juce::String xtcDevice()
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

bool installFile (const juce::File& src, const juce::File& target, xtc::meas::MergeResult& merged)
{
    target.getParentDirectory().createDirectory();
    const auto tmp = target.getSiblingFile (target.getFileName() + ".new");
    merged = xtc::meas::mergeSittings (U (src.getFullPathName()), U (target.getFullPathName()), U (tmp.getFullPathName()));
    const bool ok = merged.ok && xtc::meas::moveFileOver (U (tmp.getFullPathName()), U (target.getFullPathName()));
    tmp.deleteFile();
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

struct ZoneInfo { const char* shortLabel; const char* guide; };
const ZoneInfo kTrack7Zones[7] = {
    { "① 정면 1",      "평소 자리에 앉아 두 스피커 한가운데 응시" },
    { "② 좌회전 12°",  "제자리에서 고개만 왼쪽 스피커 절반쯤 회전" },
    { "③ 우회전 12°",  "제자리에서 고개만 오른쪽 스피커 절반쯤 회전" },
    { "④ 앞숙임 8cm",  "정면을 본 채 상체만 앞으로 살짝 숙임" },
    { "⑤ 정면 2",      "다시 처음 정면 중앙 자세로 정확히 복귀" },
    { "⑥ 좌이동 8cm",  "화면을 본 채 상체를 왼쪽으로 살짝 이동" },
    { "⑦ 우이동 8cm",  "화면을 본 채 가운데에서 오른쪽으로 살짝 이동" }
};

const ZoneInfo kQuick2Zones[2] = {
    { "① 정면 기준 1", "평소 자리에 앉아 두 스피커 한가운데 응시" },
    { "② 정면 기준 2", "움직이지 말고 같은 정면 자세 그대로 유지 (시계·SNR 보정)" }
};

const ZoneInfo kLiveVerifyZones[2] = {
    { "① 검증 1회", "XTC·트래킹 현재 상태에서 원하는 청취 자세 유지" },
    { "② 검증 2회", "같은 자세 그대로 유지 (SNR 평균)" }
};

const char* kStepTitles[] = { "마이크 · 웹캠 준비", "통합 측정 실행", "분석 · 교정 · 적용" };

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
} // namespace

MeasurePanel::MeasurePanel (ClearXtcProcessor& p) : proc (p)
{
    defaultWaitSec = env ("CLEARXTC_MEASURE_WAIT").isNotEmpty()
                   ? juce::jlimit (0.0, 120.0, env ("CLEARXTC_MEASURE_WAIT").getDoubleValue())
                   : 15.0;
    seq = xtc::meas::Sequence::makeTracking7 (defaultWaitSec);

    modeTrack7Button.setButtonText (K ("7구역 통합"));
    modeQuickButton.setButtonText  (K ("빠른 정면"));
    modeVerifyButton.setButtonText (K ("실측 검증"));
    modeTrack7Button.setConnectedEdges (juce::Button::ConnectedOnRight);
    modeQuickButton.setConnectedEdges  (juce::Button::ConnectedOnLeft | juce::Button::ConnectedOnRight);
    modeVerifyButton.setConnectedEdges (juce::Button::ConnectedOnLeft);
    modeTrack7Button.onClick = [this] { setUiMode (UiMode::tracking7); };
    modeQuickButton.onClick  = [this] { setUiMode (UiMode::quickFront2); };
    modeVerifyButton.onClick = [this] { setUiMode (UiMode::liveVerify); };

    camToggleButton.setButtonText  (K ("웹캠 켜기 (통합 교정)"));
    playButton.setButtonText       (K ("측정음 재생"));
    analyzeButton.setButtonText    (K ("녹음 파일 분석"));
    liveButton.setButtonText       (K ("USB로 바로 측정"));
    closedLoopButton.setButtonText (K ("폐루프 보정"));
    stopButton.setButtonText       (K ("멈추기"));
    previewAbButton.setButtonText  (K ("새 측정 미리듣기"));
    useButton.setButtonText        (K ("이 측정값 쓰기"));
    closeButton.setButtonText      (K ("돌아가기"));
    logButton.setButtonText        (K ("상세 기록"));

    camToggleButton.onClick  = [this] { toggleWebcam(); };
    playButton.onClick       = [this] { start (uiMode == UiMode::liveVerify ? Kind::liveVerifyPlay : Kind::play); };
    analyzeButton.onClick    = [this] { chooseRecording(); };
    liveButton.onClick       = [this] { start (uiMode == UiMode::liveVerify ? Kind::liveVerifyUsb  : Kind::live); };
    closedLoopButton.onClick = [this] { start (Kind::closedLoop); };
    stopButton.onClick       = [this] { cancel = true; };
    previewAbButton.onClick  = [this] { toggleCandidatePreview(); };
    useButton.onClick        = [this] { useMeasurement(); };
    closeButton.onClick      = [this] { stopCandidatePreview(); if (onClose) onClose(); };
    logButton.onClick        = [this] { showLog (! logShown); };

    for (auto* b : { &modeTrack7Button, &modeQuickButton, &modeVerifyButton, &camToggleButton,
                     &playButton, &analyzeButton, &liveButton, &closedLoopButton,
                     &stopButton, &previewAbButton, &useButton, &closeButton, &logButton })
        addAndMakeVisible (*b);

    progress.setFont (ui::font (13.4f, true));
    progress.setBorderSize ({});
    progress.setMinimumHorizontalScale (0.72f);
    addAndMakeVisible (progress);

    log.setMultiLine (true, true);
    log.setReadOnly (true);
    log.setScrollbarsShown (true);
    log.setCaretVisible (false);
    log.setFont (ui::font (12.4f));
    addChildComponent (log);

    const auto out = xtcDevice();
    doneText = K ("출력 대상: ") + (out.isNotEmpty() ? juce::String ("\"") + out + "\"" : K ("기본 출력 장치"))
             + K ("  ·  웹캠 연결 시 자세 유도·영점·배율 교정까지 한 번에 진행됩니다");
    doneTone = ui::Tone::sub;
    applyTheme();
    addLog (doneText);
    updateButtons();
    updateProgress();
    startTimerHz (12);
}

MeasurePanel::~MeasurePanel()
{
    stopTimer();
    stopCandidatePreview();
    cancel = true;
    if (worker.joinable())
        worker.join();
}

void MeasurePanel::visibilityChanged()
{
    if (! isVisible())
        stopCandidatePreview();
    if (onVisibilityChange)
        onVisibilityChange();
}

void MeasurePanel::setUiMode (UiMode m)
{
    if (worker.joinable()) return;
    uiMode = m;
    if (m == UiMode::quickFront2)
    {
        selectedProtocol = xtc::meas::Protocol::quickFront2;
        seq = xtc::meas::Sequence::makeQuickFront2 (defaultWaitSec);
    }
    else if (m == UiMode::tracking7)
    {
        selectedProtocol = xtc::meas::Protocol::tracking7;
        seq = xtc::meas::Sequence::makeTracking7 (defaultWaitSec);
    }
    else
    {
        selectedProtocol = xtc::meas::Protocol::liveVerify;
        xtc::closedloop::LiveVerifySpec vSpec;
        vSpec.wait = defaultWaitSec;
        seq = vSpec.toSequence();
    }
    applyTheme();
}

void MeasurePanel::toggleWebcam()
{
    if (worker.joinable()) return;
    const bool enable = ! proc.isHeadTrackingEnabled();
    proc.setHeadTrackingEnabled (enable);
    if (enable)
    {
        proc.renewHeadTrackPreviewLease (2500);
        doneText = K ("웹캠 트래커를 켰습니다 (로그인 시 자동 실행 · 끄면 해제). 얼굴이 인식되면 자세 유도 자동 발사가 켜집니다.");
        doneTone = ui::Tone::accent;
    }
    else
    {
        hasPreviewFrame = false;
        doneText = K ("웹캠을 껐습니다. 웹캠 없이 기존 음성 안내 + 고정 타이머로 귀 측정이 가능합니다.");
        doneTone = ui::Tone::sub;
    }
    updateButtons();
    updateProgress();
    repaint();
}

void MeasurePanel::applyTheme()
{
    ui::plain (modeTrack7Button);
    ui::plain (modeQuickButton);
    ui::plain (modeVerifyButton);
    modeTrack7Button.setToggleState (uiMode == UiMode::tracking7,   juce::dontSendNotification);
    modeQuickButton.setToggleState  (uiMode == UiMode::quickFront2, juce::dontSendNotification);
    modeVerifyButton.setToggleState (uiMode == UiMode::liveVerify,  juce::dontSendNotification);

    if (camEnabledNow)
        ui::tinted (camToggleButton, ui::tealSoft(), ui::teal());
    else
        ui::plain (camToggleButton);

    ui::primary (playButton);
    ui::primary (analyzeButton);
    ui::primary (useButton);
    for (auto* b : { &liveButton, &closedLoopButton, &stopButton, &closeButton, &logButton })
        ui::plain (*b);

    if (previewingCandidate)
        ui::tinted (previewAbButton, ui::tealSoft(), ui::teal());
    else
        ui::plain (previewAbButton);

    log.setColour (juce::TextEditor::backgroundColourId, ui::cardTint());
    log.setColour (juce::TextEditor::textColourId, ui::text());
    log.setColour (juce::TextEditor::outlineColourId, ui::line());
    log.setColour (juce::TextEditor::focusedOutlineColourId, ui::accent());
    log.setColour (juce::TextEditor::highlightColourId, ui::accentSoft());
    log.setColour (juce::TextEditor::highlightedTextColourId, ui::text());
    log.applyColourToAllText (ui::text(), true);
    updateProgress();
    repaint();
}

bool MeasurePanel::writeMeasuringFlag (juce::int64 untilMs)
{
    return ClearXtcProcessor::writeSignalFile (ClearXtcProcessor::getMeasuringFlagFile(), juce::String (untilMs));
}

MeasurePanel::MeasuringFlagLease::MeasuringFlagLease()  { measuringFlagHub().acquire(); }
MeasurePanel::MeasuringFlagLease::~MeasuringFlagLease() { measuringFlagHub().release(); }

int MeasurePanel::currentActiveZoneIndex() const
{
    if (! worker.joinable() || running == Kind::analyze || running == Kind::closedLoop)
        return -1;
    if (guidedUsedWebcam.load())
        return guidedZone.load();
    const double e = elapsed.load();
    const double waitSec = activeWaitLen.load() >= 0.0 ? activeWaitLen.load() : seq.wait;
    if (e < 0.0) return -1;
    if (e < waitSec) return 0;
    return juce::jlimit (0, seq.positions - 1, (int) ((e - waitSec - seq.leadSec) / seq.period()));
}

void MeasurePanel::timerCallback()
{
    pollJob();
    updateProgress();
    updateButtons();

    if (isVisible())
    {
        xtc::ht::ControlBlock ctrl {};
        xtc::ht::PoseBlock pose {};
        bool dirtyVisual = false;
        if (proc.getHeadTrackState (ctrl, pose))
        {
            const int64_t now = xtc::ht::nowEpochMs();
            const bool en     = (ctrl.enabled != 0);
            const bool alive  = (pose.heartbeatMs > 0 && (now - pose.heartbeatMs) < 2000);
            const bool locked = (en && alive && pose.status == xtc::ht::kStatusTracking && (now - pose.frameMs) < 700);
            if (en != camEnabledNow || alive != camTrackerAlive || locked != camTrackingNow
                || pose.status != livePose.status
                || (locked && (std::abs (pose.xCm - livePose.xCm) > 0.12f || std::abs (pose.yawDeg - livePose.yawDeg) > 0.35f)))
            {
                dirtyVisual = true;
            }
            liveCtrl        = ctrl;
            livePose        = pose;
            camEnabledNow   = en;
            camTrackerAlive = alive;
            camTrackingNow  = locked;

            if (en)
            {
                proc.renewHeadTrackPreviewLease (2000);
                if (proc.readHeadTrackPreview (previewLuma, previewSeq))
                {
                    juce::Image::BitmapData bd (previewImage, juce::Image::BitmapData::writeOnly);
                    const bool mirrorDraw = (ctrl.mirrorX == 0);
                    for (int y = 0; y < xtc::ht::kPreviewH; ++y)
                    {
                        auto* dstRow = reinterpret_cast<juce::PixelARGB*> (bd.getLinePointer (y));
                        const uint8_t* srcRow = previewLuma + y * xtc::ht::kPreviewW;
                        for (int x = 0; x < xtc::ht::kPreviewW; ++x)
                        {
                            const int sx = mirrorDraw ? (xtc::ht::kPreviewW - 1 - x) : x;
                            const uint8_t lum = srcRow[sx];
                            dstRow[x].setARGB (255, lum, lum, (uint8_t) juce::jmin (255, (int) lum + 6));
                        }
                    }
                    hasPreviewFrame = true;
                    dirtyVisual = true;
                }
            }
            else if (hasPreviewFrame)
            {
                hasPreviewFrame = false;
                dirtyVisual = true;
            }
        }
        if (dirtyVisual)
        {
            if (camEnabledNow)
                ui::tinted (camToggleButton, ui::tealSoft(), ui::teal());
            else
                ui::plain (camToggleButton);
            camToggleButton.setButtonText (camEnabledNow ? (camTrackingNow ? K ("웹캠 잠금됨 · 끄기") : K ("웹캠 대기 중 · 끄기"))
                                                         : K ("웹캠 켜기 (통합 교정)"));
            repaint (camPreviewArea.getUnion (poseStripArea));
        }

        if (previewingCandidate && hasResultToUse())
        {
            const int64_t now = juce::Time::currentTimeMillis();
            if (now - lastPreviewRenewMs > 2000)
            {
                ClearXtcProcessor::setCandidateAbPreview (resultFile, 7500);
                lastPreviewRenewMs = now;
            }
        }
    }
}

void MeasurePanel::toggleCandidatePreview()
{
    if (! hasResultToUse() || worker.joinable())
        return;
    previewingCandidate = ! previewingCandidate;
    if (previewingCandidate)
    {
        ClearXtcProcessor::setCandidateAbPreview (resultFile, 7500);
        lastPreviewRenewMs = juce::Time::currentTimeMillis();
        previewAbButton.setButtonText (K ("새 측정 청음 중 (클릭=기존)"));
        ui::tinted (previewAbButton, ui::tealSoft(), ui::teal());
        doneText = K ("무틱 A/B 미리듣기: 새 측정 필터로 재생 중 (클릭하면 기존 측정으로 전환)");
        doneTone = ui::Tone::accent;
    }
    else
    {
        ClearXtcProcessor::clearCandidateAbPreview();
        previewAbButton.setButtonText (K ("새 측정 미리듣기"));
        ui::plain (previewAbButton);
        doneText = K ("무틱 A/B 미리듣기: 기존 적용 측정 필터로 복귀됨");
        doneTone = ui::Tone::sub;
    }
    updateProgress();
    repaint();
}

void MeasurePanel::stopCandidatePreview()
{
    if (previewingCandidate)
    {
        previewingCandidate = false;
        ClearXtcProcessor::clearCandidateAbPreview();
        previewAbButton.setButtonText (K ("새 측정 미리듣기"));
        ui::plain (previewAbButton);
    }
}

void MeasurePanel::drawCameraPreview (juce::Graphics& g, juce::Rectangle<float> r)
{
    g.setColour (ui::isDark() ? juce::Colour (0xff0c1119) : juce::Colour (0xff151c27));
    g.fillRoundedRectangle (r, 10.0f);
    g.setColour (camTrackingNow ? ui::teal() : ui::line());
    g.drawRoundedRectangle (r, 10.0f, camTrackingNow ? 1.4f : 1.0f);

    const auto viewR = r.reduced (4.0f).withTrimmedBottom (18.0f);
    if (camEnabledNow && hasPreviewFrame)
    {
        g.saveState();
        g.reduceClipRegion (viewR.toNearestInt());
        g.drawImageWithin (previewImage, (int) viewR.getX(), (int) viewR.getY(),
                           (int) viewR.getWidth(), (int) viewR.getHeight(),
                           juce::RectanglePlacement::centred);

        const float sc = juce::jmin (viewR.getWidth() / (float) xtc::ht::kPreviewW,
                                     viewR.getHeight() / (float) xtc::ht::kPreviewH);
        const float iw = (float) xtc::ht::kPreviewW * sc, ih = (float) xtc::ht::kPreviewH * sc;
        const juce::Rectangle<float> imgR (viewR.getCentreX() - 0.5f * iw, viewR.getCentreY() - 0.5f * ih, iw, ih);

        g.setColour (juce::Colours::white.withAlpha (0.30f));
        g.drawVerticalLine ((int) imgR.getCentreX(), imgR.getY() + 3.0f, imgR.getBottom() - 3.0f);
        g.drawHorizontalLine ((int) imgR.getCentreY(), imgR.getX() + 3.0f, imgR.getRight() - 3.0f);

        if (camTrackingNow && livePose.faceBox[2] > 0.02f)
        {
            const bool mirrorDraw = (liveCtrl.mirrorX == 0);
            const float bxNorm = mirrorDraw ? (1.0f - livePose.faceBox[0] - livePose.faceBox[2]) : livePose.faceBox[0];
            const juce::Rectangle<float> fb (imgR.getX() + bxNorm * iw, imgR.getY() + livePose.faceBox[1] * ih,
                                             livePose.faceBox[2] * iw, livePose.faceBox[3] * ih);
            g.setColour (ui::good());
            g.drawRoundedRectangle (fb, 3.5f, 1.6f);
        }
        g.restoreState();
    }
    else
    {
        g.setColour (juce::Colour (0xff94a3b8));
        g.setFont (ui::font (11.1f));
        const bool hasPrefCam = (liveCtrl.preferredCamera[0] != '\0');
        const juce::String msg = ! camEnabledNow
            ? K ("웹캠 꺼짐\n(타이머 측정 가능)")
            : (camTrackerAlive && livePose.status == xtc::ht::kStatusCameraError
                   ? K ("카메라 점유됨")
                   : (hasPrefCam ? K ("선택한 웹캠\n연결 안 됨") : K ("USB 웹캠 대기 중")));
        g.drawFittedText (msg, viewR.reduced (6.0f).toNearestInt(), juce::Justification::centred, 2);
    }

    // Bottom status caption bar inside camera preview
    const juce::Rectangle<float> capR (r.getX() + 6.0f, r.getBottom() - 19.0f, r.getWidth() - 12.0f, 16.0f);
    juce::String cap;
    juce::Colour capCol = juce::Colour (0xffcbd5e1);
    if (camTrackingNow)
    {
        cap << (int) std::lround (livePose.fps) << K (" fps · 얼굴 잠금");
        capCol = ui::good();
    }
    else if (camEnabledNow)
    {
        if (camTrackerAlive && livePose.status == xtc::ht::kStatusSearchingFace)
            cap = xtc::ht::cameraSeesNothing (livePose) ? K ("렌즈 덮개 확인") : K ("얼굴 탐색 중...");
        else if (camTrackerAlive && livePose.status == xtc::ht::kStatusCameraError)
            cap = K ("카메라 열기 실패");
        else if (liveCtrl.preferredCamera[0] != '\0')
            cap = K ("웹캠 USB 연결 확인");
        else
            cap = K ("웹캠 연결 대기");
        capCol = (camTrackerAlive && livePose.status == xtc::ht::kStatusCameraError) ? ui::bad() : ui::warn();
    }
    else
    {
        cap = K ("웹캠 미리보기");
    }
    g.setColour (capCol);
    g.setFont (ui::font (10.8f, true));
    g.drawText (cap, capR, juce::Justification::centred, true);
}

void MeasurePanel::drawPoseGuideStrip (juce::Graphics& g, juce::Rectangle<float> ps)
{
    g.setColour (ui::cardTint());
    g.fillRoundedRectangle (ps, 10.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (ps, 10.0f, 1.0f);

    const bool isTrack7 = (selectedProtocol == xtc::meas::Protocol::tracking7);
    const bool isVerify = (uiMode == UiMode::liveVerify);
    const int nZones    = isTrack7 ? 7 : 2;
    const auto* zones   = isTrack7 ? kTrack7Zones : (isVerify ? kLiveVerifyZones : kQuick2Zones);
    const int activeIdx = currentActiveZoneIndex();
    const bool guidedOn = worker.joinable() && guidedUsedWebcam.load() && activeIdx >= 0 && activeIdx < nZones;
    const int gStage    = guidedStage.load();

    // Row 1 (top 20 px): Header title + live pose numbers
    const juce::String headerGuide = (uiMode == UiMode::liveVerify)
        ? K ("실시간 실측 검증 (약 19초): XTC·트래킹을 켠 채 현재 자세의 실제 귀 분리도(dB)를 측정 (기존 필터 유지)")
        : (activeIdx >= 0 && activeIdx < nZones
            ? (K ("목표 자세: ") + K (zones[activeIdx].shortLabel) + K (" — ") + K (zones[activeIdx].guide))
            : (camTrackingNow
                ? (isTrack7 ? K ("웹캠 통합 7구역 모드 준비됨 · 자세 맞추고 0.8초 정지하면 자동 발사 · 영점/배율/좌우반전 자동 교정")
                            : K ("웹캠 통합 정면 모드 준비됨 · 정면 정지 시 자동 발사 + 영점 자동 동기화"))
                : (isTrack7 ? K ("7구역 통합 측정: 웹캠을 켜면 자세 유도·영점·배율까지 한 번에, 꺼두면 기존 타이머로 측정")
                            : K ("빠른 정면 측정 (약 37초): 정면 중앙 자세만 빠르게 2회 연속 측정"))));

    const float rightReadoutW = camTrackingNow ? 168.0f : 0.0f;
    g.setColour (activeIdx >= 0 ? ui::accent() : ui::sub());
    g.setFont (ui::font (11.8f, activeIdx >= 0 || camTrackingNow));
    g.drawText (headerGuide,
                juce::Rectangle<float> (ps.getX() + 12.0f, ps.getY() + 6.0f, ps.getWidth() - 24.0f - rightReadoutW, 18.0f),
                juce::Justification::centredLeft, true);

    if (camTrackingNow)
    {
        const float showX   = guidedOn ? guidedRelX.load()   : livePose.xCm;
        const float showYaw = guidedOn ? guidedRelYaw.load() : livePose.yawDeg;
        const int yawInt = (int) std::lround (showYaw);
        const juce::String camTxt = (showX >= 0.05f ? "+" : "") + juce::String (showX, 1) + " cm · "
                                  + (yawInt > 0 ? "+" : "") + juce::String (yawInt) + K ("°");
        g.setColour (ui::teal());
        g.setFont (ui::font (11.5f, true));
        g.drawText (camTxt, juce::Rectangle<float> (ps.getRight() - rightReadoutW - 10.0f, ps.getY() + 6.0f, rightReadoutW, 18.0f),
                    juce::Justification::centredRight, true);
    }

    // Row 2 (middle 28 px): Live Interactive Pose Target Gauge (or idle mode badge)
    const juce::Rectangle<float> gaugeR (ps.getX() + 12.0f, ps.getY() + 28.0f, ps.getWidth() - 24.0f, 26.0f);
    g.setColour (ui::card());
    g.fillRoundedRectangle (gaugeR, 6.5f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (gaugeR, 6.5f, 1.0f);

    if (guidedOn)
    {
        const bool sweeping = (gStage >= (int) xtc::meas::GuidedStage::lockingZone
                               && gStage <= (int) xtc::meas::GuidedStage::sweepingR);
        if (sweeping)
        {
            g.setColour (ui::warnSoft());
            g.fillRoundedRectangle (gaugeR.reduced (1.0f), 5.5f);
            g.setColour (ui::warn());
            g.setFont (ui::font (11.8f, true));
            g.drawText (K ("측정음 재생 중 · 그대로 움직이지 마세요!"), gaugeR, juce::Justification::centred);
        }
        else if (gStage == (int) xtc::meas::GuidedStage::guidingPose)
        {
            if (! guidedCamLocked.load())
            {
                g.setColour (ui::warn());
                g.setFont (ui::font (11.5f, true));
                g.drawText (K ("웹캠 얼굴 대기 중 · 얼굴이 잡히면 자동 발사, 미잠금 시 타이머로 자동 진행됩니다"),
                            gaugeR.reduced (8.0f, 0.0f), juce::Justification::centred, true);
            }
            else
            {
            const auto spec = xtc::meas::targetSpecForZone (selectedProtocol, activeIdx);
            float spanMin = -22.0f, spanMax = +22.0f, curVal = guidedRelX.load();
            juce::String unit = " cm";
            if (spec.axis == xtc::meas::PoseAxis::yawLeft || spec.axis == xtc::meas::PoseAxis::yawRight)
            {
                spanMin = -26.0f; spanMax = +26.0f; curVal = guidedRelYaw.load(); unit = K ("°");
            }
            else if (spec.axis == xtc::meas::PoseAxis::leanFwd)
            {
                spanMin = -6.0f; spanMax = +18.0f; curVal = guidedRelZ.load(); unit = " cm";
            }

            const float trackX = gaugeR.getX() + 10.0f;
            const float trackW = juce::jmax (60.0f, gaugeR.getWidth() - 142.0f);
            const float trackY = gaugeR.getCentreY();
            auto toX = [&] (float v)
            {
                const float t = juce::jlimit (0.0f, 1.0f, (v - spanMin) / (spanMax - spanMin));
                return trackX + t * trackW;
            };

            // Base rail
            g.setColour (ui::grid());
            g.fillRoundedRectangle (trackX, trackY - 3.5f, trackW, 7.0f, 3.5f);

            // Green target zone bracket
            const float zx0 = toX (spec.minVal), zx1 = toX (spec.maxVal);
            const bool inTgt = guidedInTarget.load();
            g.setColour (inTgt ? ui::good().withAlpha (0.45f) : ui::teal().withAlpha (0.28f));
            g.fillRoundedRectangle (zx0, trackY - 6.0f, juce::jmax (8.0f, zx1 - zx0), 12.0f, 4.0f);
            g.setColour (inTgt ? ui::good() : ui::teal());
            g.drawRoundedRectangle (zx0, trackY - 6.0f, juce::jmax (8.0f, zx1 - zx0), 12.0f, 4.0f, 1.2f);

            // Live head position dot
            const float dx = toX (curVal);
            g.setColour (inTgt ? ui::good() : ui::accent());
            g.fillEllipse (dx - 6.5f, trackY - 6.5f, 13.0f, 13.0f);
            g.setColour (juce::Colours::white);
            g.fillEllipse (dx - 2.5f, trackY - 2.5f, 5.0f, 5.0f);

            // Hold-still progress badge on right
            const float hp = guidedHold01.load();
            const juce::Rectangle<float> holdR (gaugeR.getRight() - 124.0f, gaugeR.getY() + 4.0f, 116.0f, gaugeR.getHeight() - 8.0f);
            g.setColour (inTgt ? ui::goodSoft() : ui::cardTint());
            g.fillRoundedRectangle (holdR, 4.5f);
            if (hp > 0.01f)
            {
                g.setColour (ui::good().withAlpha (0.35f));
                g.fillRoundedRectangle (holdR.withWidth (holdR.getWidth() * juce::jlimit (0.0f, 1.0f, hp)), 4.5f);
            }
            g.setColour (inTgt ? ui::good() : ui::sub());
            g.setFont (ui::font (11.0f, true));
            const juce::String holdTxt = inTgt
                ? (K ("정지 잠금 ") + juce::String ((int) std::lround (hp * 100.0f)) + "%")
                : (K ("목표 ") + juce::String (spec.targetVal, 0) + unit);
            g.drawText (holdTxt, holdR, juce::Justification::centred, true);
            }
        }
        else
        {
            g.setColour (ui::sub());
            g.setFont (ui::font (11.5f));
            g.drawText (gStage == (int) xtc::meas::GuidedStage::waitStart
                            ? K ("녹음을 켜고 정면을 보세요 · 카운트다운 뒤 자세 유도 측정이 시작됩니다")
                            : K ("다음 구역 안내 준비 중..."),
                        gaugeR, juce::Justification::centred, true);
        }
    }
    else
    {
        g.setColour (isVerify ? ui::accent() : (camTrackingNow ? ui::teal() : ui::sub()));
        g.setFont (ui::font (11.4f, isVerify || camTrackingNow));
        const juce::String idleTxt = isVerify
            ? (worker.joinable()
                ? K ("실측 검증음 재생 중 · XTC·트래킹 현재 상태 그대로 원하는 자세를 유지하세요")
                : K ("실측 검증 대기 중: XTC·트래킹을 원하는 상태로 두고 [측정음 재생] 또는 [USB로 바로 측정]을 누르세요"))
            : (camTrackingNow
                ? K ("자동 발사 대기 중: [측정음 재생] 또는 [USB로 바로 측정]을 누르면 각 구역 자세 잠금 후 자동 진행됩니다")
                : (camEnabledNow
                    ? K ("웹캠 켜짐: [측정음 재생] 후 15초 내 자리에 앉으면 얼굴 잠금과 동시에 자세 유도 자동 발사가 켜집니다")
                    : K ("[웹캠 켜기]를 먼저 누르고 재면 움직일 때 더 잘 맞습니다 · 웹캠 없이도 잴 수 있습니다")));
        g.drawText (idleTxt, gaugeR.reduced (8.0f, 0.0f), juce::Justification::centredLeft, true);
    }

    // Row 3 (bottom 32 px): Zone pills
    const float padX = 12.0f, gap = 6.0f;
    const float rowY = ps.getY() + 60.0f, rowH = ps.getBottom() - rowY - 8.0f;
    const float cellW = (ps.getWidth() - 2.0f * padX - (float) (nZones - 1) * gap) / (float) nZones;
    for (int i = 0; i < nZones; ++i)
    {
        const juce::Rectangle<float> cell (ps.getX() + padX + (float) i * (cellW + gap), rowY, cellW, rowH);
        const bool isCur  = (i == activeIdx);
        const bool isDone = (activeIdx > i);
        g.setColour (isCur ? ui::accent() : (isDone ? ui::goodSoft() : ui::card()));
        g.fillRoundedRectangle (cell, 6.5f);
        g.setColour (isCur ? ui::accent() : (isDone ? ui::good() : ui::line()));
        g.drawRoundedRectangle (cell, 6.5f, 1.0f);

        g.setColour (isCur ? juce::Colours::white : (isDone ? ui::good() : ui::text()));
        g.setFont (ui::font (11.3f, isCur || isDone));
        g.drawText (K (zones[i].shortLabel), cell.reduced (3.0f, 0.0f), juce::Justification::centred, true);
    }
}

void MeasurePanel::paint (juce::Graphics& g)
{
    const auto r = getLocalBounds().toFloat().reduced (0.5f);
    g.setColour (ui::card());
    g.fillRoundedRectangle (r, 12.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (r, 12.0f, 1.0f);

    g.setColour (ui::text());
    g.setFont (ui::font (16.6f, true));
    g.drawText (K ("귀 측정 · 트래킹 통합"), juce::Rectangle<int> (22, 14, 174, 32), juce::Justification::centredLeft);

    // Safety pill: never apply 48V phantom power to EarEqual electret mics
    const auto warnText = K ("48V 금지");
    const auto wf = ui::font (11.2f, true);
    const float pw = juce::GlyphArrangement::getStringWidth (wf, warnText) + 18.0f;
    const juce::Rectangle<float> pill (198.0f, 17.5f, pw, 24.0f);
    g.setColour (ui::warnSoft());
    g.fillRoundedRectangle (pill, 12.0f);
    g.setColour (ui::warn());
    g.setFont (wf);
    g.drawText (warnText, pill, juce::Justification::centred);

    if (! camPreviewArea.isEmpty())
        drawCameraPreview (g, camPreviewArea.toFloat());
    if (! poseStripArea.isEmpty())
        drawPoseGuideStrip (g, poseStripArea.toFloat());

    const juce::String stepTexts[3] = {
        K ("귀 마이크 착용 (L=왼쪽 · 플러그인 파워 켜기)\n웹캠 켜면 자세 유도·영점·배율 자동 교정"),
        uiMode == UiMode::liveVerify
            ? K ("원하는 청취 자세(정면·옆 이동·회전) 유지\nXTC·트래킹 켠 채 약 19초 검증음 재생")
            : (selectedProtocol == xtc::meas::Protocol::tracking7
                ? (camEnabledNow ? K ("외장 녹음기(15초 대기) 또는 USB 직결\n목표 자세 0.8초 정지 시 측정음 자동 발사")
                                 : K ("시작 후 15초 내 녹음 켜기 · 음악 정지\n음성 안내대로 7구역 측정 (약 1분 36초)"))
                : K ("시작 후 15초 내 녹음 켜기 · 음악 정지\n정면 자세 그대로 2회 측정 (약 37초)")),
        uiMode == UiMode::liveVerify
            ? K ("WAV 불러오면 대역별 실제 귀 분리도 표시\n읽기 전용 · 기존 귀 필터는 변경 안 함")
            : K ("WAV 불러오면 웹캠 자세·배율 자동 매칭\n미리듣기 비교 후 원클릭 적용·트래킹 켜기")
    };

    for (int i = 0; i < 3; ++i)
    {
        const auto c = cards[i].toFloat();
        g.setColour (ui::cardTint());
        g.fillRoundedRectangle (c, 10.0f);
        g.setColour (ui::line());
        g.drawRoundedRectangle (c, 10.0f, 1.0f);

        const juce::Rectangle<float> badge (c.getX() + 13.0f, c.getY() + 11.0f, 21.0f, 21.0f);
        g.setColour (ui::accent());
        g.fillEllipse (badge);
        g.setColour (juce::Colours::white);
        g.setFont (ui::font (11.8f, true));
        g.drawText (juce::String (i + 1), badge, juce::Justification::centred);

        g.setColour (ui::text());
        g.setFont (ui::font (13.8f, true));
        g.drawText (K (kStepTitles[i]), juce::Rectangle<float> (badge.getRight() + 8.0f, badge.getY(), c.getWidth() - 48.0f, 21.0f),
                    juce::Justification::centredLeft, true);

        g.setColour (ui::sub());
        g.setFont (ui::font (12.0f));
        g.drawFittedText (stepTexts[i],
                          juce::Rectangle<float> (c.getX() + 13.0f, badge.getBottom() + 6.0f, c.getWidth() - 26.0f, 38.0f).toNearestInt(),
                          juce::Justification::topLeft, 2, 0.90f);
    }
}

void MeasurePanel::resized()
{
    auto r = getLocalBounds().reduced (22, 14);
    auto top = r.removeFromTop (32);
    closeButton.setBounds (top.removeFromRight (74));
    top.removeFromRight (6);
    closedLoopButton.setBounds (top.removeFromRight (86));
    top.removeFromRight (8);
    modeVerifyButton.setBounds (top.removeFromRight (74));
    modeQuickButton.setBounds (top.removeFromRight (74));
    modeTrack7Button.setBounds (top.removeFromRight (92));
    r.removeFromTop (10);

    // Unified top strip: Left 174px webcam preview + Right interactive pose target gauge & 7-zone pills
    auto topStrip = r.removeFromTop (98);
    camPreviewArea = topStrip.removeFromLeft (174);
    topStrip.removeFromLeft (10);
    poseStripArea = topStrip;
    r.removeFromTop (10);

    auto row = r.removeFromTop (126);
    const int gap = 10, w = (row.getWidth() - 2 * gap) / 3;
    for (int i = 0; i < 3; ++i)
    {
        cards[i] = i == 2 ? row : row.removeFromLeft (w);
        row.removeFromLeft (gap);
    }
    auto buttonsOf = [] (juce::Rectangle<int> c) { return c.reduced (13, 10).removeFromBottom (32); };
    camToggleButton.setBounds (buttonsOf (cards[0]));
    auto b2 = buttonsOf (cards[1]);
    playButton.setBounds (b2.removeFromLeft ((b2.getWidth() - 8) * 10 / 20));
    b2.removeFromLeft (8);
    liveButton.setBounds (b2);
    analyzeButton.setBounds (buttonsOf (cards[2]).removeFromLeft (juce::jmin (168, cards[2].getWidth() - 26)));

    r.removeFromTop (10);
    auto status = r.removeFromTop (34);
    logButton.setBounds (status.removeFromRight (80));
    status.removeFromRight (6);
    if (stopButton.isVisible())
    {
        stopButton.setBounds (status.removeFromRight (88));
        status.removeFromRight (6);
    }
    if (useButton.isVisible())
    {
        const int useW = pendingCal.applied ? 186 : 132;
        useButton.setBounds (status.removeFromRight (useW));
        status.removeFromRight (6);
    }
    if (previewAbButton.isVisible())
    {
        previewAbButton.setBounds (status.removeFromRight (152));
        status.removeFromRight (8);
    }
    progress.setBounds (status);
    r.removeFromTop (8);
    log.setBounds (r);
}

void MeasurePanel::showLog (bool show)
{
    logShown = show;
    log.setVisible (show);
    logButton.setButtonText (show ? K ("기록 접기") : K ("상세 기록"));
}

void MeasurePanel::addLog (const juce::String& text)
{
    log.moveCaretToEnd();
    log.insertTextAtCaret ((log.isEmpty() ? juce::String() : juce::String ("\n")) + text);
    log.moveCaretToEnd();
}

void MeasurePanel::updateButtons()
{
    const bool busy = worker.joinable();
    const bool hasBaseFile = proc.getMyEarsPositions() > 0 || ClearXtcProcessor::getMyEarsFile().existsAsFile();
    modeTrack7Button.setEnabled (! busy);
    modeQuickButton.setEnabled (! busy);
    modeVerifyButton.setEnabled (! busy && hasBaseFile);
    camToggleButton.setEnabled (! busy);
    playButton.setEnabled (! busy);
    analyzeButton.setEnabled (! busy);
    liveButton.setEnabled (! busy);
    closedLoopButton.setEnabled (! busy && hasBaseFile);
    closeButton.setEnabled (! busy);
    stopButton.setVisible (busy);
    const bool canUse = hasResultToUse() && ! busy;
    useButton.setButtonText (pendingCal.applied ? K ("이 측정값 쓰기 · 트래킹 적용") : K ("이 측정값 쓰기"));
    useButton.setVisible (canUse);
    previewAbButton.setVisible (canUse && hasBaseFile);
    if (! getLocalBounds().isEmpty())
        resized();
}

void MeasurePanel::chooseRecording()
{
    if (worker.joinable()) return;
    const auto newest = newestRecorderWav();
    const auto start = newest != juce::File() ? newest : juce::File::getSpecialLocation (juce::File::userDocumentsDirectory);
    chooser = std::make_unique<juce::FileChooser> (K ("분석할 녹음 파일(WAV)을 고르세요"), start, "*.wav;*.WAV");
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
    start (Kind::analyze, wav);
}

void MeasurePanel::start (Kind kind, const juce::File& wav)
{
    if (worker.joinable()) return;
    stopCandidatePreview();
    cancel = false; finished = false; elapsed = -1.0;
    guidedStage = -1; guidedZone = -1; guidedHold01 = 0.0f; guidedInTarget = false; guidedCamLocked = false; guidedUsedWebcam = false;
    camFallbackNotice = false;
    running = kind;
    resultFile = juce::File();
    pendingCal = xtc::meas::UnifiedOpticalCalibration {};
    pendingCalWorker = xtc::meas::UnifiedOpticalCalibration {};
    applied = false;
    log.clear();
    if (kind == Kind::analyze) addLog (K ("녹음 파일: ") + wav.getFullPathName());
    else if (kind == Kind::liveVerifyPlay || kind == Kind::liveVerifyUsb)
    {
        activeWaitLen = seq.wait;
        addLog (K ("실시간 활성 XTC·트래킹 실측 검증을 시작합니다 (XTC가 켜진 상태 그대로 유지 · ")
                + juce::String ((int) seq.wait) + K ("초 뒤 검증음 재생 · 원하는 자세에서 정지 유지)."));
    }
    else if (kind == Kind::closedLoop)
    {
        const double wSec = juce::jmin (seq.wait, 15.0);
        activeWaitLen = wSec;
        addLog (K ("폐루프 2차 잔차 검증·보정을 준비합니다. ") + juce::String ((int) wSec) + K ("초 뒤에 검증음이 나옵니다 (정면을 본 채로 움직이지 마세요)."));
    }
    else
    {
        activeWaitLen = seq.wait;
        const auto mName = selectedProtocol == xtc::meas::Protocol::tracking7 ? K ("7구역 통합 측정") : K ("빠른 정면 측정");
        addLog (mName + K ("을 준비합니다. ") + juce::String ((int) seq.wait) + K ("초 뒤에 측정음이 나옵니다."));
        if (camEnabledNow && ! (camTrackerAlive && (livePose.status == xtc::ht::kStatusSearchingFace
                                                    || livePose.status == xtc::ht::kStatusTracking)))
        {
            camFallbackNotice = true;
            addLog (K ("웹캠이 연결되어 있지 않아 일반 타이머 측정으로 진행합니다(웹캠 트래킹 측정을 원하면 USB 연결을 확인하세요)."));
        }
    }
    worker = std::thread ([this, kind, wav] { work (kind, wav); });
    updateButtons();
    updateProgress();
    repaint (poseStripArea);
}

bool MeasurePanel::pollJob()
{
    if (! worker.joinable()) return true;
    if (! finished.load()) return false;
    worker.join();
    guidedStage = -1;
    guidedZone  = -1;
    guidedHold01 = 0.0f;
    guidedCamLocked = false;
    guidedUsedWebcam = false;
    juce::String text, reason;
    {
        const std::lock_guard<std::mutex> l (resultLock);
        text = resultText;
        reason = resultReason;
        resultFile = resultPending;
        pendingCal = pendingCalWorker;
    }
    addLog (text);
    juce::StringArray lines;
    lines.addLines (text);
    lines.removeEmptyStrings();
    doneText = {};
    for (const auto& l : lines)
        if (l.startsWith (K ("판정:"))) doneText = l.upToFirstOccurrenceOf (".", false, false);
    if (doneText.isNotEmpty() && reason.isEmpty())
    {
        const bool good = doneText.startsWith (K ("판정: 좋음"))
                       || doneText.startsWith (K ("판정: 양호"))
                       || doneText.startsWith (K ("판정: 기준치 완료"));
        if (pendingCal.applied)
            doneText << K (" · 웹캠 영점")
                     << (pendingCal.scaleCalibrated ? (K ("·배율(") + juce::String (pendingCal.newScale, 2) + K ("×)")) : juce::String())
                     << (pendingCal.mirrorFlipped ? K ("·좌우반전") : juce::String())
                     << K (" 교정 준비됨");
        doneTone = good ? ui::Tone::good : ui::Tone::warn;
        if (! good || text.contains (K ("실측 검증")) || text.contains (K ("폐루프 2단계")))
            showLog (true);
    }
    else if ((running == Kind::play || running == Kind::closedLoop || running == Kind::liveVerifyPlay) && reason.isEmpty())
    {
        doneText = (running == Kind::liveVerifyPlay)
            ? K ("실측 검증음 재생 완료 · 녹음을 멈추고 [녹음 파일 분석]을 누르세요")
            : K ("재생 완료 · 녹음을 멈추고 [녹음 파일 분석]을 누르세요 (웹캠 자세 자동 매칭)");
        doneTone = ui::Tone::good;
    }
    else
    {
        doneText = K ("실패: ") + (reason.isNotEmpty() ? reason : lines.isEmpty() ? juce::String() : lines[lines.size() - 1]);
        doneTone = ui::Tone::bad;
        showLog (true);
    }
    updateButtons();
    updateProgress();
    repaint();
    return true;
}

void MeasurePanel::updateProgress()
{
    juce::String t;
    if (worker.joinable())
    {
        const double e = elapsed.load();
        const double waitSec = activeWaitLen.load() >= 0.0 ? activeWaitLen.load() : seq.wait;
        if (e == -2.0) t = K ("음향 응답·방 반사 캐시 및 웹캠 교정 계산 중...");
        else if (running == Kind::analyze) t = K ("녹음 파일 읽고 측정 방식·웹캠 자세 세션 자동 매칭 중...");
        else if (e < 0.0) t = K ("오디오 장치 준비 중...");
        else if (guidedUsedWebcam.load())
        {
            const int st = guidedStage.load();
            const int zk = juce::jlimit (1, seq.positions, guidedZone.load() + 1);
            if (st == (int) xtc::meas::GuidedStage::waitStart)
                t = K ("시작까지 ") + juce::String (juce::jmax (1, (int) std::ceil (waitSec - e))) + K ("초 · 녹음을 켜고 정면을 보세요");
            else if (st == (int) xtc::meas::GuidedStage::guidingPose)
                t = K ("구역 ") + juce::String (zk) + "/" + juce::String (seq.positions)
                  + (! guidedCamLocked.load() ? K (" · 웹캠 얼굴 대기 중 (미잠금 시 타이머 자동 진행)")
                     : (guidedInTarget.load() ? K (" · 자세 일치! 0.8초 정지 유지 중...") : K (" · 화면 목표 범위로 머리를 맞추세요")));
            else if (st >= (int) xtc::meas::GuidedStage::lockingZone && st <= (int) xtc::meas::GuidedStage::sweepingR)
                t = K ("구역 ") + juce::String (zk) + "/" + juce::String (seq.positions) + K (" 측정음 재생 중 · 움직이지 마세요");
            else if (st == (int) xtc::meas::GuidedStage::finishing)
                t = K ("통합 측정 마무리 중...");
            else
                t = K ("구역 ") + juce::String (zk) + "/" + juce::String (seq.positions) + K (" 완료 · 다음 구역 이동 준비");
        }
        else if (e < waitSec)
        {
            const bool isLv = (running == Kind::liveVerifyPlay || running == Kind::liveVerifyUsb);
            t = K ("시작까지 ") + juce::String ((int) std::ceil (waitSec - e))
              + (isLv ? K ("초 · 녹음을 켜고 원하는 자세를 유지하세요") : K ("초 · 녹음을 켜고 정면을 보세요"));
        }
        else
        {
            const double tot = activeTotalLen.load() > 1.0 ? activeTotalLen.load() : seq.length();
            if (running == Kind::closedLoop)
            {
                t = K ("폐루프 2차 검증음 재생 중 · 남은 시간 ")
                  + juce::String (juce::jmax (0, (int) std::ceil (tot - e))) + K ("초");
            }
            else if (running == Kind::liveVerifyPlay || running == Kind::liveVerifyUsb)
            {
                const int k = juce::jlimit (1, seq.positions, (int) ((e - waitSec - seq.leadSec) / seq.period()) + 1);
                t = K ("실측 검증 ") + juce::String (k) + "/" + juce::String (seq.positions) + K (" · 남은 시간 ")
                  + juce::String (juce::jmax (0, (int) std::ceil (tot - e))) + K ("초");
            }
            else
            {
                const int k = juce::jlimit (1, seq.positions, (int) ((e - waitSec - seq.leadSec) / seq.period()) + 1);
                t = (camFallbackNotice.load() ? K ("웹캠 미연결(타이머) · ") : juce::String())
                  + K ("측정 구역 ") + juce::String (k) + "/" + juce::String (seq.positions) + K (" · 남은 시간 ")
                  + juce::String (juce::jmax (0, (int) std::ceil (tot - e))) + K ("초");
            }
        }
        progress.setColour (juce::Label::textColourId, ui::warn());
        repaint (poseStripArea);
    }
    else
    {
        t = doneText;
        progress.setColour (juce::Label::textColourId, ui::fgOf (doneTone));
    }
    if (t != progress.getText())
        progress.setText (t, juce::dontSendNotification);
    progress.repaint();
}

void MeasurePanel::useMeasurement()
{
    if (! hasResultToUse() || worker.joinable()) return;
    stopCandidatePreview();
    const auto target = ClearXtcProcessor::getMyEarsFile();
    if (target != juce::File() && target.existsAsFile())
        target.copyFileTo (resultFile.getSiblingFile (K ("이전 측정값.xtch")));
    xtc::meas::MergeResult merged;
    if (target == juce::File() || ! resultFile.existsAsFile() || ! installFile (resultFile, target, merged))
    {
        addLog (K ("내 귀 측정 파일을 저장하지 못했습니다: ") + target.getFullPathName());
        doneText = K ("실패: 내 귀 측정 파일을 저장하지 못했습니다.");
        doneTone = ui::Tone::bad;
        updateProgress();
        return;
    }
    applied = true;
    addLog (K ("내 귀 측정 파일을 적용했습니다(오디오 엔진이 1초 안에 자동 반영합니다): ") + target.getFullPathName());
    doneText = K ("적용 완료");
    if (merged.sittings > 1)
        doneText << K (" · 같은 배치 측정 ") << merged.sittings << K ("회 합침");
    else if (merged.dropped > 0)
        doneText << K (" · 배치가 달라 이전 측정은 제외됨");
    addLog (K ("합쳐진 측정 회차: ") + juce::String (juce::jmax (1, merged.sittings)) + K ("회")
            + (merged.dropped > 0 ? K (" (스피커 배치가 다른 이전 측정 ") + juce::String (merged.dropped) + K ("회 제외)") : juce::String()));

    if (pendingCal.applied)
    {
        proc.applyUnifiedHeadTrackCalibration (true, pendingCal.mirrorX, pendingCal.newScale,
                                               pendingCal.hasZero, pendingCal.zeroCx, pendingCal.zeroCy,
                                               pendingCal.zeroFaceW, pendingCal.zeroYawDeg);
        juce::String htMsg = K ("헤드트래킹 통합 교정 적용 및 활성화 완료 (영점");
        if (pendingCal.scaleCalibrated) htMsg << K (" · 거리배율 ") << juce::String (pendingCal.newScale, 2) << K ("×");
        if (pendingCal.mirrorFlipped)   htMsg << K (" · 좌우반전 교정");
        htMsg << K (" · 로그인 시 자동 실행, 끄면 해제)");
        addLog (htMsg);
        doneText << K (" · 트래킹 교정·활성화 완료");
        pendingCal = xtc::meas::UnifiedOpticalCalibration {};
    }
    else if (proc.isHeadTrackingEnabled())
    {
        // Measured without the webcam: the next zero tells it where this seat is
        addLog (K ("웹캠에게 이 자리를 알려 주세요: 잰 자세 그대로 앉아 [영점]을 한 번 누르면 됩니다."));
        doneText << K (" · 그대로 앉아 [영점] 한 번");
    }

    doneTone = ui::Tone::good;
    updateButtons();
    updateProgress();
}

void MeasurePanel::work (Kind kind, juce::File wav)
{
    using namespace xtc::meas;
    Sequence runSeq = seq;
    juce::String text, reason;
    juce::File result;
    UnifiedOpticalCalibration workerCal;
    auto finish = [&]
    {
        {
            const std::lock_guard<std::mutex> l (resultLock);
            resultText       = text.trimEnd();
            resultReason     = reason;
            resultPending    = result;
            pendingCalWorker = workerCal;
        }
        finished = true;
    };
    auto fail = [&] (const juce::String& why)
    {
        text << why;
        reason = why;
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
    const auto liveVerifyMetaFile = ClearXtcProcessor::getSignalFolder().getChildFile ("LucidField-live-verify.txt");
    xtc::closedloop::LiveVerifyPosture verifyPosture {};
    const int64_t wavModMs = (kind == Kind::analyze && wav.existsAsFile()) ? wav.getLastModificationTime().toMilliseconds() : 0;

    if (kind == Kind::liveVerifyPlay || kind == Kind::liveVerifyUsb)
    {
        // Play raw sweeps WITHOUT MeasuringFlag so audiodg.exe keeps XTC + 120 Hz Head Tracking ACTIVE!
        xtc::closedloop::LiveVerifySpec vSpec;
        vSpec.wait = runSeq.wait;
        const Sequence vSeq = vSpec.toSequence();
        activeWaitLen  = vSeq.wait;
        activeTotalLen = vSeq.length();

        std::string err, inName;
        if (kind == Kind::liveVerifyUsb)
        {
            const auto want = env ("CLEARXTC_MEASURE_IN");
            inName = want.isNotEmpty() ? findDeviceName (true, U (want)) : findDeviceName (true, "H1");
            if (inName.empty() && want.isEmpty()) inName = findDeviceName (true, "ZOOM");
            if (inName.empty())
                return fail (K ("USB로 연결된 녹음기(입력 장치)를 찾지 못했습니다. [측정음 재생]을 사용하거나 USB를 확인하세요."));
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
        const bool played = playAndRecord (U (xtcDevice()), inName, vSeq, &prompts,
                                           kind == Kind::liveVerifyUsb ? &rec : nullptr, &fs, err,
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
                                                                        && (xtc::ht::nowEpochMs() - p.frameMs) < 700);
                                                   if (locked)
                                                   {
                                                       sawLocked = true;
                                                       if (inSweep)
                                                       {
                                                           sumX += p.xCm; sumZ += p.zCm; sumYaw += p.yawDeg; sumFps += p.fps; ++nPose;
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

        if (kind == Kind::liveVerifyPlay)
        {
            text << K ("실시간 활성 XTC·트래킹 검증음 재생이 끝났습니다. 녹음을 멈추고 [녹음 파일 분석]을 누르면 현재 자세의 대역별 실측 분리도(dB)를 보여줍니다.");
            finish();
            return;
        }
        if (rec.empty() || rec[0].empty())
            return fail (K ("USB 녹음기에서 소리가 녹음되지 않았습니다."));
        newRecordDir();
        writeWav (U (recordDir.getChildFile (K ("녹음.wav")).getFullPathName()), fs, rec);
    }
    else if (kind == Kind::closedLoop)
    {
        const auto baseFile = ClearXtcProcessor::getMyEarsFile();
        RawFile baseRaw;
        if (baseFile == juce::File() || ! baseFile.existsAsFile() || ! readXtch (U (baseFile.getFullPathName()), baseRaw))
            return fail (K ("기존 내 귀 측정 파일을 찾지 못했습니다. 먼저 귀 측정을 완료하세요."));

        xtc::closedloop::ClosedLoopSpec clSpec;
        clSpec.wait = juce::jmin (runSeq.wait, 15.0);
        activeWaitLen = clSpec.wait;
        activeTotalLen = clSpec.length();

        const auto want = env ("CLEARXTC_MEASURE_IN");
        std::string inName = want.isNotEmpty() ? findDeviceName (true, U (want)) : findDeviceName (true, "H1");
        if (inName.empty() && want.isEmpty()) inName = findDeviceName (true, "ZOOM");
        const bool usbLive = ! inName.empty();

        const auto voiceDir = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("clearxtc_cl_voice");
        Prompts prompts;
        std::string voiceErr;
        if (clSpec.wait >= 4.0 && makeVoicePrompts (U (voiceDir.getFullPathName()), clSpec.wait, 2, voiceErr) > 0)
            loadPrompts (U (voiceDir.getFullPathName()), 2, prompts);

        std::string err;
        bool played = false;
        {
            MeasuringFlagLease flag;
            juce::Thread::sleep (400);
            played = playCustomAndRecord (U (xtcDevice()), inName,
                [&] (double fsOut, int chOut, std::vector<std::vector<float>>& bufs, std::string& eOut)
                {
                    if (chOut < 2) { eOut = "스테레오 출력 장치가 아닙니다."; return false; }
                    bufs.resize (2);
                    return xtc::closedloop::makeClosedLoopSequence (clSpec, fsOut, baseRaw, bufs[0], bufs[1], eOut, &prompts);
                },
                usbLive ? &rec : nullptr, &fs, err,
                [&] (double t) { elapsed = t; }, &cancel);
        }
        if (! played)
            return fail (S (err));
        if (! usbLive)
        {
            text << K ("폐루프 검증음 재생이 끝났습니다. 녹음기를 멈추고 USB로 연결한 뒤 [녹음 파일 분석]으로 WAV를 불러오면 자동 판별·2차 보정됩니다.");
            finish();
            return;
        }
        if (rec.empty() || rec[0].empty())
            return fail (K ("USB 녹음기에서 소리가 녹음되지 않았습니다."));
        newRecordDir();
        writeWav (U (recordDir.getChildFile (K ("녹음.wav")).getFullPathName()), fs, rec);
    }
    else if (kind == Kind::play || kind == Kind::live)
    {
        activeWaitLen  = runSeq.wait;
        activeTotalLen = runSeq.length();
        std::string err;
        std::string inName;
        if (kind == Kind::live)
        {
            const auto want = env ("CLEARXTC_MEASURE_IN");
            inName = want.isNotEmpty() ? findDeviceName (true, U (want)) : findDeviceName (true, "H1");
            if (inName.empty() && want.isEmpty()) inName = findDeviceName (true, "ZOOM");
            if (inName.empty())
                return fail (K ("USB로 연결된 녹음기(입력 장치)를 찾지 못했습니다. 녹음기를 USB 오디오 인터페이스로 연결하거나 [측정음 재생]을 사용하세요."));
        }
        const auto voiceFolderName = runSeq.protocol == Protocol::tracking7   ? "clearxtc_voice_t7"
                                   : runSeq.protocol == Protocol::quickFront2 ? "clearxtc_voice_qf2"
                                                                              : "clearxtc_voice";
        const auto voiceDir = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile (voiceFolderName);
        Prompts prompts;
        if (makeVoicePrompts (U (voiceDir.getFullPathName()), runSeq.wait, runSeq.positions, err, runSeq.protocol) > 0)
            loadPrompts (U (voiceDir.getFullPathName()), runSeq.positions, prompts);
        else
            text << S (err) << "\n";

        // Snapshot webcam state right before starting playback.
        // Only enter interactive playGuidedAndRecord when head tracking is enabled AND the tracker daemon has a live
        // heartbeat with an open camera stream (kStatusSearchingFace or kStatusTracking). When the camera is unplugged
        // or failing to open, fall back cleanly to fixed-schedule playAndRecord (200 ms full buffer, no dead pose waits).
        xtc::ht::ControlBlock startCtrl {};
        xtc::ht::PoseBlock startPose {};
        proc.getHeadTrackState (startCtrl, startPose);
        const int64_t startNowMs = xtc::ht::nowEpochMs();
        const bool startTrackerAlive = (startPose.heartbeatMs > 0 && (startNowMs - startPose.heartbeatMs) < 2500);
        const bool startCameraOpen   = startTrackerAlive
                                    && (startPose.status == xtc::ht::kStatusSearchingFace
                                        || startPose.status == xtc::ht::kStatusTracking);
        const bool useGuided = (startCtrl.enabled != 0 && startCameraOpen);
        if (startCtrl.enabled != 0 && ! startCameraOpen)
        {
            camFallbackNotice = true;
            text << K ("웹캠이 연결되어 있지 않아 일반 타이머 측정으로 진행합니다(웹캠 트래킹 측정을 원하면 USB 연결을 확인하세요).\n");
        }

        std::vector<ZoneAccum> accum ((size_t) juce::jmax (1, runSeq.positions));
        GuidedScheduleOut gSched;
        bool played = false;
        bool tplCaptured = false;
        {
            MeasuringFlagLease flag;
            juce::Thread::sleep (400);
            err.clear();

            if (useGuided)
            {
                guidedUsedWebcam = true;
                played = playGuidedAndRecord (
                    U (xtcDevice()), inName, runSeq, &prompts,
                    [&] () -> GuidedPoseSample
                    {
                        xtc::ht::ControlBlock c {};
                        xtc::ht::PoseBlock p {};
                        GuidedPoseSample sOut;
                        if (proc.getHeadTrackState (c, p) && c.enabled != 0
                            && p.status == xtc::ht::kStatusTracking && (xtc::ht::nowEpochMs() - p.frameMs) < 700)
                        {
                            sOut.camLocked = true;
                            sOut.xCm       = p.xCm;
                            sOut.zCm       = p.zCm;
                            sOut.yawDeg    = p.yawDeg;
                        }
                        return sOut;
                    },
                    [&] (int zIdx)
                    {
                        // Snapshot the exact frontal reference template on Zone 0 lock (or Zone 4 Front-2 if Zone 0 missed lock)
                        // into LucidField-pending-reftpl.bin; promoted atomically on [이 측정값 쓰기 · 트래킹 적용]!
                        if (zIdx == 0 || (zIdx == 4 && ! tplCaptured))
                        {
                            xtc::ht::ControlBlock c {};
                            xtc::ht::PoseBlock p {};
                            if (proc.getHeadTrackState (c, p) && c.enabled != 0
                                && p.status == xtc::ht::kStatusTracking && (xtc::ht::nowEpochMs() - p.frameMs) < 700)
                            {
                                proc.triggerHeadTrackPendingTemplateSnapshot();
                                tplCaptured = true;
                            }
                        }
                    },
                    gSched, kind == Kind::live ? &rec : nullptr, &fs, err,
                    [&] (const GuidedProgress& gp)
                    {
                        elapsed         = gp.elapsedSec;
                        guidedStage     = (int) gp.stage;
                        guidedZone      = gp.zoneIndex;
                        guidedHold01    = gp.holdProgress;
                        guidedInTarget  = gp.inTarget;
                        guidedCamLocked = gp.camLocked;
                        guidedRelX      = gp.relXCm;
                        guidedRelZ      = gp.relZCm;
                        guidedRelYaw    = gp.relYawDeg;

                        // Sample optical pose during the exact audible sweep window of this zone
                        if (gp.zoneIndex >= 0 && gp.zoneIndex < (int) accum.size()
                            && (gp.stage == GuidedStage::sweepingL || gp.stage == GuidedStage::gapLR || gp.stage == GuidedStage::sweepingR))
                        {
                            xtc::ht::ControlBlock c {};
                            xtc::ht::PoseBlock p {};
                            if (proc.getHeadTrackState (c, p) && c.enabled != 0
                                && p.status == xtc::ht::kStatusTracking && (xtc::ht::nowEpochMs() - p.frameMs) < 700)
                            {
                                accum[(size_t) gp.zoneIndex].add (p);
                            }
                        }
                    }, &cancel);
            }
            else
            {
                guidedUsedWebcam = false;
                played = playAndRecord (
                    U (xtcDevice()), inName, runSeq, &prompts, kind == Kind::live ? &rec : nullptr, &fs, err,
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
                                    accum[(size_t) zk].add (p);
                        }
                    }, &cancel);
            }
        }
        if (! played)
            return fail (S (err));

        // Build & persist unified pose-schedule session (both single latest + 10-entry ring history for multi-take batches!)
        liveSession.createdEpochMs   = xtc::ht::nowEpochMs();
        liveSession.protocol         = (int) runSeq.protocol;
        liveSession.webcamDriven     = (useGuided && gSched.usedPoseAutoTrigger
                                        && gSched.actualStartL.size() == (size_t) runSeq.positions);
        liveSession.mirrorXAtCapture = (startCtrl.mirrorX != 0);
        liveSession.camDistAtCapture = startCtrl.cameraDistCm > 10.0f ? startCtrl.cameraDistCm : 90.0f;
        liveSession.scaleAtCapture   = startCtrl.acousticScaleFactor > 0.1f ? startCtrl.acousticScaleFactor : 1.0f;
        liveSession.sweepSec         = runSeq.sweepSec;
        liveSession.gapLRSec         = runSeq.gapLRSec;
        liveSession.zones.clear();
        int validCamCount = 0;
        for (int zk = 0; zk < runSeq.positions; ++zk)
        {
            const double stL = liveSession.webcamDriven ? gSched.actualStartL[(size_t) zk] : runSeq.startL (zk);
            const double stR = liveSession.webcamDriven ? gSched.actualStartR[(size_t) zk] : runSeq.startR (zk);
            auto zp = accum[(size_t) zk].finish (zk, stL, stR);
            if (zp.camValid) ++validCamCount;
            liveSession.zones.push_back (zp);
        }
        liveSession.webcamUsed = (validCamCount > 0);
        hasLiveSession = true;

        if (liveSession.webcamDriven)
        {
            runSeq.customStartL = gSched.actualStartL;
            runSeq.customStartR = gSched.actualStartR;
        }
        xtc::ht::saveMeasurePoseSession (liveSession, poseSessionPath);
        xtc::ht::appendMeasurePoseHistory (liveSession, poseHistoryPath);

        if (liveSession.webcamUsed)
            text << K ("웹캠 자세 세션 기록 완료 (") << validCamCount << "/" << runSeq.positions
                 << (liveSession.webcamDriven ? K ("구역 · 자세 잠금 자동 발사)\n") : K ("구역 · 타이머 연동)\n"));

        if (kind == Kind::play)
        {
            text << K ("측정음 재생이 끝났습니다. 녹음기 녹음을 멈추고 USB로 연결한 뒤 [녹음 파일 분석]을 누르세요.");
            finish();
            return;
        }
        if (rec.empty() || rec[0].empty())
            return fail (K ("녹음된 소리가 없습니다. 녹음기가 USB 오디오 장치로 연결됐는지 확인하세요."));
        newRecordDir();
        writeWav (U (recordDir.getChildFile (K ("녹음.wav")).getFullPathName()), fs, rec);
    }
    else
    {
        if (! readWav (U (wav.getFullPathName()), fs, rec) || rec.empty() || rec[0].empty())
            return fail (K ("녹음 파일을 읽지 못했습니다. WAV 파일(16/24/32비트)인지 확인하세요."));
        newRecordDir();
        wav.copyFileTo (recordDir.getChildFile (K ("녹음.wav")));
    }

    elapsed = -2.0;
    text << S (format ("녹음: %.1f초, %d채널, %.0f Hz\n", (double) rec[0].size() / fs, (int) rec.size(), fs));
    const auto logFile  = recordDir.getChildFile (K ("분석 결과.txt"));
    const auto baseFile = ClearXtcProcessor::getMyEarsFile();

    // 0) Auto-detect Live Active-XTC & Head-Tracking Real-Ear Verification (read-only: never modifies my-ears.xtch!)
    if (kind == Kind::liveVerifyUsb || xtc::closedloop::isLiveVerifyRecording (rec, fs))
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
            reason = S (vRep.error);
            text << reason << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
            logFile.replaceWithText (text);
            finish();
            return;
        }
        text << S (vRep.summaryText) << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
        logFile.replaceWithText (text);
        finish();
        return;
    }

    // 1) Auto-detect Closed-Loop 2nd-Stage Residual Calibration recording
    if (baseFile != juce::File() && baseFile.existsAsFile()
        && (kind == Kind::closedLoop || xtc::closedloop::isClosedLoopRecording (rec, fs)))
    {
        RawFile baseRaw, refinedRaw;
        if (! readXtch (U (baseFile.getFullPathName()), baseRaw))
        {
            reason = K ("기존 내 귀 측정 파일을 읽지 못했습니다.");
            text << reason;
            logFile.replaceWithText (text);
            finish();
            return;
        }
        xtc::closedloop::ClosedLoopSpec clSpec;
        const auto rep = xtc::closedloop::analyzeClosedLoop (std::move (rec), fs, clSpec, baseRaw, refinedRaw, &cancel);
        if (! rep.ok)
        {
            reason = S (rep.error);
            text << reason << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
            logFile.replaceWithText (text);
            finish();
            return;
        }
        text << S (rep.summaryText);
        const auto file = recordDir.getChildFile ("ClearXTC-my-ears.xtch");
        if (writeXtch (U (file.getFullPathName()), refinedRaw))
        {
            result = file;
            text << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
        }
        else
        {
            reason = K ("2차 보정 측정 파일을 저장하지 못했습니다: ") + file.getFullPathName();
            text << "\n" << reason;
        }
        logFile.replaceWithText (text);
        finish();
        return;
    }

    // 2) Open-loop ear measurement: exact runSeq for USB live, or ring-history variable-schedule + timestamp matching for WAVs
    Analysis a;
    if (kind == Kind::live)
    {
        a = analyze (std::move (rec), fs, runSeq, 6.0, &cancel);
    }
    else
    {
        const int64_t nowMs = xtc::ht::nowEpochMs();
        const auto poseHist = xtc::ht::loadMeasurePoseHistory (poseHistoryPath, poseSessionPath);
        const double recDurSec = (double) rec[0].size() / std::max (1.0, fs);
        bool matchedVarHist = false;

        // First scan recent (< 4 h) variable-schedule sessions in history (newest first);
        // exact 14-sweep variable timing uniquely identifies the exact WAV even across multi-take Zoom H1 batches!
        for (const auto& s : poseHist)
        {
            if (cancel.load()) break;
            if (! s.webcamDriven || s.zones.empty()) continue;
            const int64_t ageMs = nowMs - s.createdEpochMs;
            if (ageMs < -60000 || ageMs > 4LL * 3600LL * 1000LL) continue;
            const double spanSec = (s.zones.back().actualStartR + s.sweepSec) - s.zones.front().actualStartL;
            if (recDurSec < spanSec * 0.90) continue;

            Sequence candSeq = (s.protocol == (int) Protocol::quickFront2)
                             ? Sequence::makeQuickFront2 (0.0)
                             : Sequence::makeTracking7 (0.0);
            candSeq.positions = (int) s.zones.size();
            candSeq.sweepSec  = s.sweepSec;
            candSeq.gapLRSec  = s.gapLRSec;
            candSeq.customStartL.clear();
            candSeq.customStartR.clear();
            for (const auto& z : s.zones)
            {
                candSeq.customStartL.push_back (z.actualStartL);
                candSeq.customStartR.push_back (z.actualStartR);
            }
            auto cand = analyze (rec, fs, candSeq, 6.0, &cancel);
            if (cand.error.empty())
            {
                cand.matchedHintSchedule = true;
                a = std::move (cand);
                liveSession = s;
                hasLiveSession = true;
                matchedVarHist = true;
                break;
            }
            if (cand.error.find ("끊겼습니다") != std::string::npos)
            {
                a = std::move (cand);
                matchedVarHist = true;
                break;
            }
        }

        if (! matchedVarHist)
        {
            a = analyzeAutoOpenLoop (rec, fs, 6.0, &cancel, nullptr);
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
        }
    }
    if (! a.error.empty())
    {
        reason = S (a.error);
        text << reason << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
        logFile.replaceWithText (text);
        finish();
        return;
    }

    // 3) Pair with webcam pose session -> mirror polarity auto-check, speed-of-sound scale, Front-avg zero, webcam-grounded XTPM anchors!
    const bool sessionMatches = hasLiveSession && liveSession.webcamUsed
                             && liveSession.zones.size() == a.pos.size()
                             && (kind == Kind::live || a.matchedHintSchedule
                                 || ((int) a.protocol == liveSession.protocol && ! liveSession.webcamDriven));
    if (sessionMatches)
    {
        std::vector<OpticalZoneSample> optZones;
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
        workerCal = applyOpticalPoseCalibration (a, optZones, liveSession.mirrorXAtCapture, liveSession.scaleAtCapture,
                                                 liveSession.camDistAtCapture);
        if (workerCal.applied)
        {
            text << S (workerCal.summaryLog);
            xtc::ht::saveMeasurePoseSession (liveSession, U (recordDir.getChildFile (K ("자세_세션.txt")).getFullPathName()));
        }
    }

    const std::string existingPath = (baseFile != juce::File() && baseFile.existsAsFile()) ? U (baseFile.getFullPathName()) : std::string();
    text << S (report (a, nullptr, existingPath));

    const auto file = recordDir.getChildFile ("ClearXTC-my-ears.xtch");
    if (writeXtch (U (file.getFullPathName()), a, ClearXtcProcessor::kSpeakerHalfAngleDeg))
    {
        result = file;
        text << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
    }
    else
    {
        reason = K ("측정 결과 파일을 저장하지 못했습니다: ") + file.getFullPathName();
        text << "\n" << reason;
    }
    logFile.replaceWithText (text);
    finish();
}
