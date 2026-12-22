#include "EarAimPanel.h"
#include "MeasureAudio.h"
#include "MeasurePanel.h"

using ui::K;

namespace
{
struct Webcam
{
    ClearXtcProcessor& proc;
    int64_t lastFrame = 0, seenMs = 0;
    xtc::ht::ControlBlock ctrl {};
    // true with a new picture of a tracked face
    bool read (xtc::aim::HeadReading& out)
    {
        xtc::ht::PoseBlock p {};
        const auto now = xtc::ht::nowEpochMs();
        if (! proc.getHeadTrackState (ctrl, p) || p.status != xtc::ht::kStatusTracking || now - p.frameMs > 700 || p.frameMs == lastFrame)
            return false;
        lastFrame = p.frameMs;
        seenMs = now;
        out = { p.rawCx, p.rawCy, p.rawFaceW, p.rawYawDeg };
        return true;
    }
};
}

EarAimPanel::EarAimPanel (ClearXtcProcessor& p) : proc (p)
{
    firstButton.setButtonText (K ("① 더 떨림"));
    sameButton.setButtonText (K ("비슷함"));
    secondButton.setButtonText (K ("② 더 떨림"));
    firstButton.onClick  = [this] { answer (0); };
    sameButton.onClick   = [this] { answer (2); };
    secondButton.onClick = [this] { answer (1); };
    closeButton.onClick  = [this] { stop(); setVisible (false); if (onClose) onClose(); };
    for (auto* b : { &firstButton, &sameButton, &secondButton, &closeButton })
        addAndMakeVisible (*b);
    applyTheme();
    updateButtons();
}

EarAimPanel::~EarAimPanel()
{
    stopTimer();
    stop();
}

void EarAimPanel::applyTheme()
{
    ui::primary (firstButton);
    ui::plain (sameButton);
    ui::primary (secondButton);
    ui::plain (closeButton);
    repaint();
}

void EarAimPanel::start (const juce::String& outputDevice)
{
    stop();
    xtc::ht::ControlBlock c {}; xtc::ht::PoseBlock p {};
    proc.getHeadTrackState (c, p);
    trackingWasOn = c.enabled != 0;
    if (! trackingWasOn)
        proc.setHeadTrackingEnabled (true);
    cancel = finished = faceLost = false;
    playing = -1; answers = 0; ask = false;
    phase = (int) Phase::waiting;
    shownText = {};
    updateButtons();
    repaint();
    worker = std::thread ([this, dev = outputDevice.toStdString()] { work (dev); });
    startTimerHz (30);
}

void EarAimPanel::stop()
{
    cancel = true;
    if (! worker.joinable())
        return;
    worker.join();
    stopTimer();
    if (phase.load() != (int) Phase::done && ! trackingWasOn)
        proc.setHeadTrackingEnabled (false);
    phase = (int) Phase::idle;
    playing = -1;
}

void EarAimPanel::answer (int which)
{
    {
        const std::lock_guard<std::mutex> l (runLock);
        if (run != nullptr) run->answer ((xtc::aim::Run::Said) which);
    }
    pollRun();
    updateButtons();
}

void EarAimPanel::finish (Phase p, const juce::String& text)
{
    {
        const std::lock_guard<std::mutex> l (resultLock);
        resultText = text;
    }
    phase = (int) p;
    finished = true;
}

void EarAimPanel::work (std::string device)
{
    using namespace xtc::aim;
    const auto probe = proc.makeAimProbe();
    if (! probe.valid())
        return finish (Phase::failed, K ("귀 측정값이 없습니다.\n[귀 측정]을 먼저 해 주세요."));

    // where the head is now: one second of steady pictures
    Webcam cam { proc };
    HeadReading ref, r;
    {
        std::vector<HeadReading> seen;
        const auto t0 = juce::Time::getMillisecondCounter();
        auto from = t0;
        for (;;)
        {
            if (cancel) return finish (Phase::failed, {});
            const auto now = juce::Time::getMillisecondCounter();
            if (cam.read (r))
            {
                if (! seen.empty() && std::abs (movedUs (seen.front(), r, false, cam.ctrl.cameraDistCm, 1.0f)) > 30.0) seen.clear();
                if (seen.empty()) from = now;
                seen.push_back (r);
            }
            else if (xtc::ht::nowEpochMs() - cam.seenMs > 500)
                seen.clear();
            if (seen.size() >= 8 && now - from >= 1000) break;
            if (now - t0 > 40000)
                return finish (Phase::failed, K ("웹캠에서 얼굴을 찾지 못했습니다.\n카메라 선택과 조명을 확인해 주세요."));
            juce::Thread::sleep (8);
        }
        ref = { 0.0, 0.0, 0.0, 0.0 };
        const double n = (double) seen.size();
        for (const auto& s : seen) { ref.cx += s.cx / n; ref.cy += s.cy / n; ref.width += s.width / n; ref.yaw += s.yaw / n; }
    }
    const auto ctrl = cam.ctrl;
    const bool mir = ctrl.mirrorX != 0;
    proc.triggerHeadTrackPendingTemplateSnapshot();   // the zero applied at the end keeps the face picture its rotation refers to

    Run trials (probe, ref, mir, ctrl.cameraDistCm, ctrl.acousticScaleFactor, (uint32_t) juce::Random::getSystemRandom().nextInt());
    std::string error;
    bool played = false;
    {
        MeasurePanel::MeasuringFlagLease aside;
        juce::Thread::sleep (400);
        cam.seenMs = xtc::ht::nowEpochMs();
        { const std::lock_guard<std::mutex> l (runLock); run = &trials; }
        phase = (int) Phase::listening;
        const Fill fill = [&] (float* L, float* R, int n, double fs)
        {
            const bool fresh = cam.read (r);
            faceLost = xtc::ht::nowEpochMs() - cam.seenMs > 1500;
            return trials.fill (L, R, n, (int) std::lround (fs), fresh ? &r : nullptr);
        };
        played = silentPlayer ? silentPlayer (cancel, fill) : xtc::meas::playStereoStream (device, &cancel, fill, error);
        { const std::lock_guard<std::mutex> l (runLock); run = nullptr; }
    }
    const auto& est = trials.estimate();
    if (cancel) return finish (Phase::failed, {});
    if (! played) return finish (Phase::failed, juce::String::fromUTF8 (error.c_str()));
    if (std::abs (est.mean()) > kMaxOffsetUs)
        return finish (Phase::failed, K ("한가운데에서 많이 벗어난 자리 같습니다.\n두 스피커 가운데에 앉아 다시 해 주세요."));
    if (! est.usable())
        return finish (Phase::failed, K ("답이 서로 엇갈려 영점을 바꾸지 않았습니다.\n조용할 때 다시 해 보세요."));

    {
        const std::lock_guard<std::mutex> l (resultLock);
        newZero = trials.zero();
        mirror = mir;
        scale = ctrl.acousticScaleFactor;
    }
    const double cm = lateralCmFor (est.mean());
    finish (Phase::done, (std::abs (cm) < 0.3 ? K ("지금 자리가 거의 정확했습니다.")
                                             : (cm > 0.0 ? K ("오른쪽으로 ") : K ("왼쪽으로 ")) + juce::String (std::abs (cm), 1) + K (" cm 어긋나 있었습니다."))
                         + K ("\n이제 웹캠이 알아서 맞춥니다."));
}

void EarAimPanel::pollRun()
{
    const std::lock_guard<std::mutex> l (runLock);
    playing = run != nullptr ? run->playing() : -1;
    ask     = run != nullptr && run->canAnswer();
    answers = run != nullptr ? run->answers() : 0;
}

void EarAimPanel::timerCallback()
{
    pollRun();
    if (finished.exchange (false))
    {
        if (worker.joinable()) worker.join();
        stopTimer();
        xtc::ht::PersistedConfig z;
        {
            const std::lock_guard<std::mutex> l (resultLock);
            shownText = resultText;
            z = newZero;
        }
        if (phase.load() == (int) Phase::done)
            proc.applyUnifiedHeadTrackCalibration (true, mirror, scale, true, z.zeroCx, z.zeroCy, z.zeroFaceW, z.zeroYawDeg);
        else if (! trackingWasOn)
            proc.setHeadTrackingEnabled (false);
    }
    updateButtons();
    repaint();
}

void EarAimPanel::showState (Phase p, int answersSoFar, int nowPlaying, const juce::String& text)
{
    phase = (int) p; answers = answersSoFar; playing = nowPlaying; shownText = text;
    ask = p == Phase::listening;
    updateButtons();
    repaint();
}

void EarAimPanel::updateButtons()
{
    const auto p = (Phase) phase.load();
    for (auto* b : { &firstButton, &sameButton, &secondButton })
    {
        b->setVisible (p == Phase::waiting || p == Phase::listening);
        b->setEnabled (ask);
    }
    closeButton.setButtonText (p == Phase::waiting || p == Phase::listening ? K ("그만두기") : K ("닫기"));
}

void EarAimPanel::resized()
{
    auto r = getLocalBounds();
    closeButton.setBounds (r.removeFromBottom (32));
    r.removeFromBottom (8);
    auto row = r.removeFromBottom (36);
    const int w = (row.getWidth() - 12) / 3;
    firstButton.setBounds (row.removeFromLeft (w));
    row.removeFromLeft (6);
    secondButton.setBounds (row.removeFromRight (w));
    row.removeFromRight (6);
    sameButton.setBounds (row);
    r.removeFromBottom (6);
    progressArea = r.removeFromBottom (18);
    textArea = r.removeFromTop (72);
    soundArea = r;
}

void EarAimPanel::paint (juce::Graphics& g)
{
    g.fillAll (ui::card());
    const auto p = (Phase) phase.load();
    auto t = textArea;
    g.setColour (ui::text());
    g.setFont (ui::font (15.0f, true));
    g.drawText (K ("귀로 영점 맞추기"), t.removeFromTop (28), juce::Justification::centredLeft, true);

    juce::String line = shownText;
    ui::Tone tone = p == Phase::done ? ui::Tone::good : p == Phase::failed ? ui::Tone::warn : ui::Tone::sub;
    if (p == Phase::waiting)   line = K ("늘 듣는 자리에 편하게 앉으세요.\n웹캠에서 얼굴을 찾고 있습니다.");
    if (p == Phase::listening) line = faceLost.load() ? K ("얼굴이 웹캠에 보이지 않습니다.\n화면 쪽을 봐 주세요.") : K ("편하게 앉아 들으세요.\n둘 중 어느 소리가 더 떨리나요?");
    if (p == Phase::listening && faceLost.load()) tone = ui::Tone::warn;
    g.setFont (ui::font (12.6f));
    if (p == Phase::waiting || p == Phase::listening)
    {
        g.setColour (ui::fgOf (tone));
        g.drawFittedText (line, t, juce::Justification::topLeft, 2);

        const float d = (float) juce::jmin (soundArea.getHeight() - 8, soundArea.getWidth() / 2 - 24, 84);
        for (int k = 0; k < 2; ++k)
        {
            const float cx = (float) soundArea.getX() + (float) soundArea.getWidth() * (k == 0 ? 0.28f : 0.72f), cy = (float) soundArea.getCentreY();
            const juce::Rectangle<float> c (cx - 0.5f * d, cy - 0.5f * d, d, d);
            const bool on = playing == k;
            g.setColour (on ? ui::accent() : ui::cardTint());
            g.fillEllipse (c);
            g.setColour (on ? ui::accent() : ui::line());
            g.drawEllipse (c, 1.2f);
            g.setColour (on ? ui::card() : ui::sub());
            g.setFont (ui::font (juce::jmax (16.0f, 0.36f * d), true));
            g.drawText (k == 0 ? "1" : "2", c, juce::Justification::centred);
        }
        if (p == Phase::listening)
        {
            g.setColour (ui::sub());
            g.setFont (ui::font (11.6f));
            g.drawText (juce::String (answers + 1) + K ("번째 · 보통 16번, 1분 남짓이면 끝납니다"), progressArea, juce::Justification::centred, true);
        }
    }
    else if (line.isNotEmpty())
    {
        const auto box = textArea.withTrimmedTop (34).withHeight (64).toFloat();
        g.setColour (ui::bgOf (tone));
        g.fillRoundedRectangle (box, 9.0f);
        g.setColour (ui::fgOf (tone));
        g.setFont (ui::font (12.8f, true));
        g.drawFittedText (line, box.reduced (12.0f, 6.0f).toNearestInt(), juce::Justification::centredLeft, 3);
    }
}
