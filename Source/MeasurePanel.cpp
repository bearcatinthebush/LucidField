#include "MeasurePanel.h"
#include "MeasureAudio.h"
#include "ClosedLoop.h"
#include "Look.h"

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

struct MeasuringFlag
{
    juce::int64 lastBeat = 0;
    void beat()
    {
        const auto now = juce::Time::currentTimeMillis();
        if (now - lastBeat < 1000) return;
        lastBeat = now;
        MeasurePanel::writeMeasuringFlag (now + 6000);
    }
    ~MeasuringFlag()
    {
        const auto file = ClearXtcProcessor::getMeasuringFlagFile();
        if (file != juce::File()) file.deleteFile();
    }
};

struct ZoneInfo { const char* shortLabel; const char* guide; };
const ZoneInfo kTrack7Zones[7] = {
    { "① 정면 1",      "평소 자리에 앉아 두 스피커 한가운데 응시" },
    { "② 좌회전 12°",  "제자리에서 고개만 왼쪽 스피커 절반쯤 회전" },
    { "③ 우회전 12°",  "제자리에서 고개만 오른쪽 스피커 절반쯤 회전" },
    { "④ 앞숙임 8cm",  "정면을 본 채 상체만 앞으로 살짝 숙임" },
    { "⑤ 정면 2",      "다시 처음 정면 중앙 자세로 정확히 복귀" },
    { "⑥ 좌이동 10cm", "정면을 본 채 상체를 왼쪽으로 주먹 하나 이동" },
    { "⑦ 우이동 10cm", "정면을 본 채 상체를 오른쪽으로 주먹 하나 이동" }
};

const ZoneInfo kQuick2Zones[2] = {
    { "① 정면 기준 1", "평소 자리에 앉아 두 스피커 한가운데 응시" },
    { "② 정면 기준 2", "움직이지 말고 같은 정면 자세 그대로 유지 (시계·SNR 보정)" }
};

const char* kStepTitles[] = { "마이크 착용", "측정음 녹음", "분석 · 비교 · 적용" };
} // namespace

MeasurePanel::MeasurePanel (ClearXtcProcessor& p) : proc (p)
{
    defaultWaitSec = env ("CLEARXTC_MEASURE_WAIT").isNotEmpty()
                   ? juce::jlimit (0.0, 120.0, env ("CLEARXTC_MEASURE_WAIT").getDoubleValue())
                   : 15.0;
    seq = xtc::meas::Sequence::makeTracking7 (defaultWaitSec);

    modeTrack7Button.setButtonText (K ("7구역 트래킹 (권장)"));
    modeQuickButton.setButtonText  (K ("빠른 정면"));
    modeTrack7Button.setConnectedEdges (juce::Button::ConnectedOnRight);
    modeQuickButton.setConnectedEdges  (juce::Button::ConnectedOnLeft);
    modeTrack7Button.onClick = [this] { setMeasureProtocol (xtc::meas::Protocol::tracking7); };
    modeQuickButton.onClick  = [this] { setMeasureProtocol (xtc::meas::Protocol::quickFront2); };

    playButton.setButtonText       (K ("측정음 재생"));
    analyzeButton.setButtonText    (K ("녹음 파일 분석"));
    liveButton.setButtonText       (K ("USB로 바로 측정"));
    closedLoopButton.setButtonText (K ("폐루프 보정"));
    stopButton.setButtonText       (K ("멈추기"));
    previewAbButton.setButtonText  (K ("새 측정 미리듣기"));
    useButton.setButtonText        (K ("이 측정값 쓰기"));
    closeButton.setButtonText      (K ("돌아가기"));
    logButton.setButtonText        (K ("상세 기록"));

    playButton.onClick       = [this] { start (Kind::play); };
    analyzeButton.onClick    = [this] { chooseRecording(); };
    liveButton.onClick       = [this] { start (Kind::live); };
    closedLoopButton.onClick = [this] { start (Kind::closedLoop); };
    stopButton.onClick       = [this] { cancel = true; };
    previewAbButton.onClick  = [this] { toggleCandidatePreview(); };
    useButton.onClick        = [this] { useMeasurement(); };
    closeButton.onClick      = [this] { stopCandidatePreview(); if (onClose) onClose(); };
    logButton.onClick        = [this] { showLog (! logShown); };

    for (auto* b : { &modeTrack7Button, &modeQuickButton, &playButton, &analyzeButton, &liveButton,
                     &closedLoopButton, &stopButton, &previewAbButton, &useButton, &closeButton, &logButton })
        addAndMakeVisible (*b);

    progress.setFont (ui::font (13.6f, true));
    progress.setBorderSize ({});
    progress.setMinimumHorizontalScale (0.74f);
    addAndMakeVisible (progress);

    log.setMultiLine (true, true);
    log.setReadOnly (true);
    log.setScrollbarsShown (true);
    log.setCaretVisible (false);
    log.setFont (ui::font (12.4f));
    addChildComponent (log);

    const auto out = xtcDevice();
    doneText = K ("출력 대상: ") + (out.isNotEmpty() ? juce::String ("\"") + out + "\"" : K ("기본 출력 장치"))
             + K ("  ·  측정 중에는 XTC·트래킹이 자동으로 일시 해제됩니다");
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

void MeasurePanel::setMeasureProtocol (xtc::meas::Protocol proto)
{
    if (worker.joinable()) return;
    selectedProtocol = proto;
    seq = (proto == xtc::meas::Protocol::quickFront2)
        ? xtc::meas::Sequence::makeQuickFront2 (defaultWaitSec)
        : xtc::meas::Sequence::makeTracking7 (defaultWaitSec);
    applyTheme();
}

void MeasurePanel::applyTheme()
{
    ui::plain (modeTrack7Button);
    ui::plain (modeQuickButton);
    modeTrack7Button.setToggleState (selectedProtocol == xtc::meas::Protocol::tracking7,   juce::dontSendNotification);
    modeQuickButton.setToggleState  (selectedProtocol == xtc::meas::Protocol::quickFront2, juce::dontSendNotification);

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

int MeasurePanel::currentActiveZoneIndex() const
{
    if (! worker.joinable() || running == Kind::analyze || running == Kind::closedLoop)
        return -1;
    const double e = elapsed.load();
    const double waitSec = activeWaitLen.load() >= 0.0 ? activeWaitLen.load() : seq.wait;
    if (e < 0.0) return -1;
    if (e < waitSec) return 0;   // preparing for zone 1 (front)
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
        if (proc.getHeadTrackState (ctrl, pose))
        {
            const int64_t now = xtc::ht::nowEpochMs();
            const bool locked = (ctrl.enabled != 0 && pose.status == xtc::ht::kStatusTracking && (now - pose.frameMs) < 700);
            if (locked != camTrackingNow || (locked && std::abs (pose.xCm - livePose.xCm) > 0.15f)
                || (locked && std::abs (pose.yawDeg - livePose.yawDeg) > 0.4f))
            {
                livePose = pose;
                camTrackingNow = locked;
                repaint (poseStripArea);
            }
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

void MeasurePanel::paint (juce::Graphics& g)
{
    const auto r = getLocalBounds().toFloat().reduced (0.5f);
    g.setColour (ui::card());
    g.fillRoundedRectangle (r, 12.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (r, 12.0f, 1.0f);

    g.setColour (ui::text());
    g.setFont (ui::font (17.0f, true));
    g.drawText (K ("내 귀 인이어 측정"), juce::Rectangle<int> (22, 14, 152, 32), juce::Justification::centredLeft);

    // Safety pill: never apply 48V phantom power to EarEqual electret mics
    const auto warnText = K ("플러그인 파워 전용 · 48V 금지");
    const auto wf = ui::font (11.5f, true);
    const float pw = juce::GlyphArrangement::getStringWidth (wf, warnText) + 20.0f;
    const juce::Rectangle<float> pill (176.0f, 17.0f, pw, 25.0f);
    g.setColour (ui::warnSoft());
    g.fillRoundedRectangle (pill, 12.5f);
    g.setColour (ui::warn());
    g.setFont (wf);
    g.drawText (warnText, pill, juce::Justification::centred);

    // Interactive Multi-Zone Pose Guide Strip
    if (! poseStripArea.isEmpty())
    {
        const auto ps = poseStripArea.toFloat();
        g.setColour (ui::cardTint());
        g.fillRoundedRectangle (ps, 10.0f);
        g.setColour (ui::line());
        g.drawRoundedRectangle (ps, 10.0f, 1.0f);

        const bool isTrack7 = (selectedProtocol == xtc::meas::Protocol::tracking7);
        const int nZones    = isTrack7 ? 7 : 2;
        const auto* zones   = isTrack7 ? kTrack7Zones : kQuick2Zones;
        const int activeIdx = currentActiveZoneIndex();

        // Top line inside strip: active pose guide + live webcam pose badge if connected
        const juce::String headerGuide = activeIdx >= 0 && activeIdx < nZones
            ? (K ("현재 목표 자세: ") + K (zones[activeIdx].shortLabel) + K (" — ") + K (zones[activeIdx].guide))
            : (isTrack7 ? K ("7구역 트래킹 측정 (약 1분 36초): 정면 최고 분리도 + 고개 회전·자리 이동 6구역 다점 필터 동시 생성")
                        : K ("빠른 정면 측정 (약 37초): 정면 중앙 자세만 빠르게 2회 연속 측정하여 정면 필터 생성"));
        g.setColour (activeIdx >= 0 ? ui::accent() : ui::sub());
        g.setFont (ui::font (12.0f, activeIdx >= 0));
        g.drawText (headerGuide, juce::Rectangle<float> (ps.getX() + 12.0f, ps.getY() + 6.0f, ps.getWidth() - 210.0f, 18.0f),
                    juce::Justification::centredLeft, true);

        if (camTrackingNow)
        {
            const int yawInt = (int) std::lround (livePose.yawDeg);
            const juce::String camTxt = K ("웹캠 실시간: ")
                + (livePose.xCm >= 0.05f ? "+" : "") + juce::String (livePose.xCm, 1) + " cm · "
                + (yawInt > 0 ? "+" : "") + juce::String (yawInt) + K ("°");
            g.setColour (ui::teal());
            g.setFont (ui::font (11.6f, true));
            g.drawText (camTxt, juce::Rectangle<float> (ps.getRight() - 204.0f, ps.getY() + 6.0f, 192.0f, 18.0f),
                        juce::Justification::centredRight, true);
        }

        // Zone pills row
        const float padX = 10.0f, gap = 6.0f;
        const float rowY = ps.getY() + 28.0f, rowH = ps.getBottom() - rowY - 7.0f;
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
            g.setFont (ui::font (11.6f, isCur || isDone));
            g.drawText (K (zones[i].shortLabel), cell.reduced (4.0f, 0.0f), juce::Justification::centred, true);
        }
    }

    const juce::String stepTexts[3] = {
        K ("귀 마이크 착용 (L = 왼쪽 귀)\n녹음기 플러그인 파워 켜기 · 음악 정지"),
        selectedProtocol == xtc::meas::Protocol::tracking7
            ? K ("시작 후 15초 내 녹음 켜기\n음성 안내대로 7구역 자세 측정 (1분 36초)")
            : K ("시작 후 15초 내 녹음 켜기\n정면 자세 그대로 2회 측정 (37초)"),
        K ("녹음 파일 자동 판별 (7구역·5위치·폐루프)\n무틱 미리듣기 비교 후 [이 측정값 쓰기]")
    };

    for (int i = 0; i < 3; ++i)
    {
        const auto c = cards[i].toFloat();
        g.setColour (ui::cardTint());
        g.fillRoundedRectangle (c, 10.0f);
        g.setColour (ui::line());
        g.drawRoundedRectangle (c, 10.0f, 1.0f);

        const juce::Rectangle<float> badge (c.getX() + 14.0f, c.getY() + 13.0f, 22.0f, 22.0f);
        g.setColour (ui::accent());
        g.fillEllipse (badge);
        g.setColour (juce::Colours::white);
        g.setFont (ui::font (12.0f, true));
        g.drawText (juce::String (i + 1), badge, juce::Justification::centred);

        g.setColour (ui::text());
        g.setFont (ui::font (14.2f, true));
        g.drawText (K (kStepTitles[i]), juce::Rectangle<float> (badge.getRight() + 9.0f, badge.getY(), c.getWidth() - 52.0f, 22.0f),
                    juce::Justification::centredLeft);

        g.setColour (ui::sub());
        g.setFont (ui::font (12.3f));
        g.drawFittedText (stepTexts[i],
                          juce::Rectangle<float> (c.getX() + 14.0f, badge.getBottom() + 7.0f, c.getWidth() - 28.0f, 40.0f).toNearestInt(),
                          juce::Justification::topLeft, 2, 0.92f);
    }
}

void MeasurePanel::resized()
{
    auto r = getLocalBounds().reduced (22, 14);
    auto top = r.removeFromTop (32);
    closeButton.setBounds (top.removeFromRight (84));
    top.removeFromRight (6);
    closedLoopButton.setBounds (top.removeFromRight (94));
    top.removeFromRight (8);
    modeQuickButton.setBounds (top.removeFromRight (82));
    modeTrack7Button.setBounds (top.removeFromRight (138));
    r.removeFromTop (10);

    poseStripArea = r.removeFromTop (60);
    r.removeFromTop (10);

    auto row = r.removeFromTop (138);
    const int gap = 10, w = (row.getWidth() - 2 * gap) / 3;
    for (int i = 0; i < 3; ++i)
    {
        cards[i] = i == 2 ? row : row.removeFromLeft (w);
        row.removeFromLeft (gap);
    }
    auto buttonsOf = [] (juce::Rectangle<int> c) { return c.reduced (14, 12).removeFromBottom (34); };
    auto b2 = buttonsOf (cards[1]);
    playButton.setBounds (b2.removeFromLeft ((b2.getWidth() - 8) * 10 / 20));
    b2.removeFromLeft (8);
    liveButton.setBounds (b2);
    analyzeButton.setBounds (buttonsOf (cards[2]).removeFromLeft (juce::jmin (168, cards[2].getWidth() - 28)));

    r.removeFromTop (10);
    auto status = r.removeFromTop (36);
    logButton.setBounds (status.removeFromRight (82));
    status.removeFromRight (6);
    if (stopButton.isVisible())
    {
        stopButton.setBounds (status.removeFromRight (92));
        status.removeFromRight (6);
    }
    if (useButton.isVisible())
    {
        useButton.setBounds (status.removeFromRight (134));
        status.removeFromRight (6);
    }
    if (previewAbButton.isVisible())
    {
        previewAbButton.setBounds (status.removeFromRight (156));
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
    playButton.setEnabled (! busy);
    analyzeButton.setEnabled (! busy);
    liveButton.setEnabled (! busy);
    closedLoopButton.setEnabled (! busy && hasBaseFile);
    closeButton.setEnabled (! busy);
    stopButton.setVisible (busy);
    const bool canUse = hasResultToUse() && ! busy;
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
    running = kind;
    resultFile = juce::File();
    applied = false;
    log.clear();
    if (kind == Kind::analyze) addLog (K ("녹음 파일: ") + wav.getFullPathName());
    else if (kind == Kind::closedLoop)
    {
        const double wSec = juce::jmin (seq.wait, 15.0);
        activeWaitLen = wSec;
        addLog (K ("폐루프 2차 잔차 검증·보정을 준비합니다. ") + juce::String ((int) wSec) + K ("초 뒤에 검증음이 나옵니다 (정면을 본 채로 움직이지 마세요)."));
    }
    else
    {
        activeWaitLen = seq.wait;
        const auto mName = selectedProtocol == xtc::meas::Protocol::tracking7 ? K ("7구역 트래킹 측정") : K ("빠른 정면 측정");
        addLog (mName + K ("을 준비합니다. ") + juce::String ((int) seq.wait) + K ("초 뒤에 측정음이 나옵니다."));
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
    juce::String text, reason;
    {
        const std::lock_guard<std::mutex> l (resultLock);
        text = resultText;
        reason = resultReason;
        resultFile = resultPending;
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
        const bool good = doneText.startsWith (K ("판정: 좋음"));
        doneTone = good ? ui::Tone::good : ui::Tone::warn;
        if (! good) showLog (true);
    }
    else if ((running == Kind::play || running == Kind::closedLoop) && reason.isEmpty())
    {
        doneText = K ("재생 완료 · 녹음을 멈추고 [녹음 파일 분석]을 누르세요");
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
        if (e == -2.0) t = K ("음향 응답 및 다점 방 반사 캐시 계산 중...");
        else if (running == Kind::analyze) t = K ("녹음 파일 읽고 측정 방식 자동 판별 중...");
        else if (e < 0.0) t = K ("오디오 장치 준비 중...");
        else if (e < waitSec) t = K ("시작까지 ") + juce::String ((int) std::ceil (waitSec - e)) + K ("초 · 녹음을 켜고 정면을 보세요");
        else
        {
            const double tot = activeTotalLen.load() > 1.0 ? activeTotalLen.load() : seq.length();
            if (running == Kind::closedLoop)
            {
                t = K ("폐루프 2차 검증음 재생 중 · 남은 시간 ")
                  + juce::String (juce::jmax (0, (int) std::ceil (tot - e))) + K ("초");
            }
            else
            {
                const int k = juce::jlimit (1, seq.positions, (int) ((e - waitSec - seq.leadSec) / seq.period()) + 1);
                t = K ("측정 구역 ") + juce::String (k) + "/" + juce::String (seq.positions) + K (" · 남은 시간 ")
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
    doneTone = ui::Tone::good;
    updateButtons();
    updateProgress();
}

void MeasurePanel::work (Kind kind, juce::File wav)
{
    using namespace xtc::meas;
    const Sequence runSeq = seq;
    juce::String text, reason;
    juce::File result;
    auto finish = [&]
    {
        {
            const std::lock_guard<std::mutex> l (resultLock);
            resultText = text.trimEnd();
            resultReason = reason;
            resultPending = result;
        }
        finished = true;
    };
    auto fail = [&] (const juce::String& why)
    {
        text << why;
        reason = why;
        finish();
    };

    std::vector<std::vector<float>> rec;
    double fs = 0.0;
    juce::File recordDir;
    auto newRecordDir = [&]
    {
        recordDir = recordsRoot().getChildFile (juce::Time::getCurrentTime().formatted ("%Y%m%d-%H%M%S"));
        if (recordDir.exists()) recordDir = recordDir.getNonexistentSibling();
        recordDir.createDirectory();
    };

    // Optional live webcam sampling at each sweep zone for automatic acoustic-to-optical scale & zero calibration!
    std::vector<float> camZoneX ((size_t) juce::jmax (1, runSeq.positions), 0.0f);
    std::vector<int>   camZoneN ((size_t) juce::jmax (1, runSeq.positions), 0);
    bool recenteredAtZone1 = false, recenteredAtZone5 = false;

    if (kind == Kind::closedLoop)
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
            MeasuringFlag flag;
            flag.beat();
            juce::Thread::sleep (400);
            played = playCustomAndRecord (U (xtcDevice()), inName,
                [&] (double fsOut, int chOut, std::vector<std::vector<float>>& bufs, std::string& eOut)
                {
                    if (chOut < 2) { eOut = "스테레오 출력 장치가 아닙니다."; return false; }
                    bufs.resize (2);
                    return xtc::closedloop::makeClosedLoopSequence (clSpec, fsOut, baseRaw, bufs[0], bufs[1], eOut, &prompts);
                },
                usbLive ? &rec : nullptr, &fs, err,
                [&] (double t) { elapsed = t; flag.beat(); }, &cancel);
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

        bool played = false;
        {
            MeasuringFlag flag;
            flag.beat();
            juce::Thread::sleep (400);
            err.clear();
            played = playAndRecord (U (xtcDevice()), inName, runSeq, &prompts, kind == Kind::live ? &rec : nullptr, &fs, err,
                                    [&] (double t)
                                    {
                                        elapsed = t;
                                        flag.beat();
                                        // Lock webcam zero-point automatically during Front sweeps (Zone 1 & Zone 5)!
                                        xtc::ht::ControlBlock c {};
                                        xtc::ht::PoseBlock p {};
                                        if (proc.getHeadTrackState (c, p) && c.enabled != 0 && p.status == xtc::ht::kStatusTracking)
                                        {
                                            if (! recenteredAtZone1 && t >= runSeq.startL (0) + 0.3 && t <= runSeq.startL (0) + 1.2)
                                            {
                                                proc.triggerHeadTrackRecenter();
                                                recenteredAtZone1 = true;
                                            }
                                            if (runSeq.positions >= 5 && ! recenteredAtZone5
                                                && t >= runSeq.startL (4) + 0.3 && t <= runSeq.startL (4) + 1.2)
                                            {
                                                proc.triggerHeadTrackRecenter();
                                                recenteredAtZone5 = true;
                                            }
                                            for (int zk = 0; zk < runSeq.positions; ++zk)
                                                if (t >= runSeq.startL (zk) + 0.2 && t <= runSeq.startR (zk) + runSeq.sweepSec)
                                                {
                                                    camZoneX[(size_t) zk] += p.xCm;
                                                    camZoneN[(size_t) zk] += 1;
                                                }
                                        }
                                    }, &cancel);
        }
        if (! played)
            return fail (S (err));
        if (recenteredAtZone1)
            text << K ("웹캠 영점(0 cm · 0°)을 정면 측정 자세에 맞춰 자동으로 동기화했습니다.\n");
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

    // 1) Auto-detect Closed-Loop 2nd-Stage Residual Calibration recording (4 sweeps at +4.80 s / 12.80 s cadence)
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
        showLog (true);
        finish();
        return;
    }

    // 2) Open-loop ear measurement: exact runSeq for live USB, or automatic protocol detection (7-zone / 5-pos / 2-front) for WAV files!
    const auto a = (kind == Kind::live) ? analyze (std::move (rec), fs, runSeq, 6.0, &cancel)
                                        : analyzeAutoOpenLoop (rec, fs, 6.0, &cancel);
    if (! a.error.empty())
    {
        reason = S (a.error);
        text << reason << "\n" << K ("기록 폴더: ") << recordDir.getFullPathName();
        logFile.replaceWithText (text);
        finish();
        return;
    }

    // If USB live 7-zone ran while webcam was actively tracking lateral Zones 6 & 7, auto-calibrate camera scale to speed-of-sound!
    if (kind == Kind::live && a.protocol == Protocol::tracking7 && a.pos.size() >= 7
        && camZoneN[5] >= 4 && camZoneN[6] >= 4)
    {
        const float camSpanCm = (camZoneX[6] / (float) camZoneN[6]) - (camZoneX[5] / (float) camZoneN[5]);
        const float acSpanCm  = a.pos[6].estXCm - a.pos[5].estXCm;
        if (std::abs (camSpanCm) > 4.0f && std::abs (acSpanCm) > 5.0f && camSpanCm * acSpanCm > 0.0f)
        {
            xtc::ht::ControlBlock curCtrl {};
            xtc::ht::PoseBlock curPose {};
            proc.getHeadTrackState (curCtrl, curPose);
            const float baseScale = curCtrl.acousticScaleFactor > 0.1f ? curCtrl.acousticScaleFactor : 1.0f;
            const float newScale  = juce::jlimit (0.45f, 2.4f, baseScale * (acSpanCm / camSpanCm));
            proc.setHeadTrackAcousticScale (newScale);
            text << S (format ("웹캠-음속 거리 배율 자동 교정 완료 (음향 실측 폭 %.1f cm 기준)\n", std::abs (acSpanCm)));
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
