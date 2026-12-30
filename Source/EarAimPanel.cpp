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
    float   distCm = 90.0f;                  // how far away it is
    float   lensT  = xtc::ht::kDefaultTanHalfHfov2;
    float   lensK1 = 0.0f;
    float   aspect = 9.0f / 16.0f;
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
        if (p.frameWidth > 0 && p.frameHeight > 0)
            aspect = std::clamp ((float) p.frameHeight / (float) p.frameWidth, 0.35f, 1.5f);
        xtc::ht::PosePrecisionBlock prec {};
        const bool havePrec = proc.getHeadTrackPrecision (prec);
        if (havePrec && prec.lensTanHalfHfov2 > 0.5f)
        {
            lensT  = xtc::ht::clampTanHalfHfov2 (prec.lensTanHalfHfov2);
            lensK1 = xtc::ht::clampRadialK1 (prec.lensRadialK1);
        }
        distCm = xtc::ht::webcamDistanceCm (p, ctrl);
        out = { p.rawCx, p.rawCy, p.rawFaceW, p.rawYawDeg };
        if (havePrec && (prec.flags & 1u) != 0u)
        {
            out.has3dTemplateLock = true;
            out.nodDeg            = prec.nodDeg;
            out.picBoxRatio       = prec.picBoxRatio;
            out.zeroPicBoxRatio   = prec.zeroPicBoxRatio;
            out.upperScaleRatio   = (prec.flags & 4u) != 0u ? prec.upperScaleRatio : 0.0f;
            out.lowerOccluded     = (prec.flags & 2u) != 0u;
        }
        return true;
    }
};
}

EarAimPanel::EarAimPanel (ClearXtcProcessor& p) : proc (p)
{
    setWantsKeyboardFocus (true);
    sameButton.setButtonText (K ("비슷해요"));
    againButton.setButtonText (K ("다시 하기"));
    ui::style (closeButton, ui::Kind::text);
    closeButton.getProperties().set ("subdued", true);
    firstButton.onClick  = [this] { answer (0); };
    sameButton.onClick   = [this] { answer (2); };
    secondButton.onClick = [this] { answer (1); };
    closeButton.onClick  = [this] { stop(); setVisible (false); if (onClose) onClose(); };
    againButton.onClick  = [this] { if (onAgain) onAgain(); };
    for (auto* b : { (juce::TextButton*) &firstButton, &sameButton, (juce::TextButton*) &secondButton, &closeButton, &againButton })
        addAndMakeVisible (*b);
    updateButtons();
}

EarAimPanel::~EarAimPanel()
{
    stopTimer();
    stop();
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
    if (isShowing())
        grabKeyboardFocus();
}

void EarAimPanel::stop()
{
    cancel = true;
    if (! worker.joinable())
        return;
    worker.join();
    stopTimer();
    // Close stop() vs Phase::done race: if work() finished just before stop() joined and timerCallback() never applied it,
    // cancel the pending template snapshot and restore original tracking state cleanly.
    const bool unconsumedDone = finished.exchange (false) && phase.load() == (int) Phase::done;
    if (unconsumedDone)
        proc.cancelHeadTrackPendingTemplateSnapshot();
    if ((phase.load() != (int) Phase::done || unconsumedDone) && ! trackingWasOn)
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
        return finish (Phase::failed, K ("먼저 귀를 재 주세요."));

    // where the head is now: capture a fresh frontal template first, then average one second of steady pictures on it
    Webcam cam { proc };
    {
        const auto pcfg = xtc::ht::loadPersistedConfig (ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString());
        cam.lensT  = pcfg.lensTanHalfHfov2;
        cam.lensK1 = pcfg.lensRadialK1;
    }
    HeadReading ref, r;
    bool pendingTplSent = false;
    auto abortPending = [&] (Phase p, const juce::String& msg)
    {
        if (pendingTplSent) { proc.cancelHeadTrackPendingTemplateSnapshot(); pendingTplSent = false; }
        finish (p, msg);
    };
    {
        std::vector<HeadReading> seen;
        const auto t0 = juce::Time::getMillisecondCounter();
        auto from = t0;
        for (;;)
        {
            if (cancel) return abortPending (Phase::failed, {});
            const auto now = juce::Time::getMillisecondCounter();
            if (cam.read (r))
            {
                if (! pendingTplSent)
                {
                    proc.triggerHeadTrackPendingTemplateSnapshot();
                    pendingTplSent = true;
                    // Give the tracker's 0.5 s ZeroTaker time to lock the fresh frontal photo before averaging ref
                    for (int w = 0; w < 65 && ! cancel; ++w) juce::Thread::sleep (10);
                    seen.clear();
                    continue;
                }
                const float rDist = xtc::ht::calibratedDistanceCm ((float) r.cx, (float) r.cy, (float) r.width, cam.lensT, cam.lensK1, cam.aspect);
                if (! seen.empty() && std::abs (movedUs (seen.front(), r, false, rDist, 1.0f, kHalfAngleDeg, kSpeakerDistCm, cam.lensT, cam.lensK1, cam.aspect)) > 30.0)
                    seen.clear();
                if (seen.empty()) from = now;
                seen.push_back (r);
            }
            else if (xtc::ht::nowEpochMs() - cam.seenMs > 500)
                seen.clear();
            if (seen.size() >= 8 && now - from >= 1000) break;
            if (now - t0 > 40000)
                return abortPending (Phase::failed, K ("웹캠에서 얼굴을 찾지 못했어요. 카메라와 조명을 확인해 주세요."));
            juce::Thread::sleep (8);
        }
        ref = { 0.0, 0.0, 0.0, 0.0 };
        const double n = (double) seen.size();
        for (const auto& s : seen) { ref.cx += s.cx / n; ref.cy += s.cy / n; ref.width += s.width / n; ref.yaw += s.yaw / n; }
    }
    const auto ctrl = cam.ctrl;
    const bool mir = ctrl.mirrorX != 0;
    const double spkAngle = (double) proc.getSpeakerHalfAngleDeg();
    const double spkDist  = (double) proc.getSpeakerDistCm();
    // Compute metric camera distance directly from the fresh `ref` (not stale backupPcfg.cameraDistCm frozen during pending.active)
    const float refDistCm = xtc::ht::calibratedDistanceCm ((float) ref.cx, (float) ref.cy, (float) ref.width,
                                                           cam.lensT, cam.lensK1, cam.aspect);

    Run trials (probe, ref, mir, refDistCm, ctrl.acousticScaleFactor, (uint32_t) juce::Random::getSystemRandom().nextInt(),
                spkAngle, spkDist, cam.lensT, cam.lensK1, cam.aspect);
    std::string error;
    bool played = false;
    {
        MeasurePanel::MeasuringFlagLease aside;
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
    if (cancel) return abortPending (Phase::failed, {});
    if (! played) return abortPending (Phase::failed, juce::String::fromUTF8 (error.c_str()));
    if (std::abs (est.mean()) > kMaxOffsetUs)
        return abortPending (Phase::failed, K ("한가운데에서 많이 벗어난 자리 같아요. 두 스피커 가운데에 앉아 다시 해 주세요."));
    if (! est.usable())
        return abortPending (Phase::failed, K ("답이 서로 엇갈렸어요. 조용할 때 다시 해 보세요."));

    {
        const std::lock_guard<std::mutex> l (resultLock);
        newZero = trials.zero();
        mirror = mir;
        scale = ctrl.acousticScaleFactor;
    }
    const double cm = lateralCmFor (est.mean(), spkAngle, spkDist);
    finish (Phase::done, (std::abs (cm) < 0.3 ? K ("지금 자리가 거의 정확했어요.")
                                             : (cm > 0.0 ? K ("오른쪽으로 ") : K ("왼쪽으로 ")) + juce::String (std::abs (cm), 1) + K (" cm 어긋나 있었어요."))
                         + K (" 이제 웹캠이 알아서 맞춰요."));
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
    const bool running = p == Phase::waiting || p == Phase::listening;
    for (auto* b : { (juce::TextButton*) &firstButton, &sameButton, (juce::TextButton*) &secondButton })
    {
        b->setVisible (running);
        b->setEnabled (ask);
    }
    for (auto* b : { &firstButton, &secondButton })
        if (const bool now = playing == b->number - 1; now != b->sounding)
        {
            b->sounding = now;
            b->repaint();
        }
    againButton.setVisible (p == Phase::failed && onAgain != nullptr);
    if (const auto text = running ? K ("그만두기") : K ("닫기"); text != closeButton.getButtonText())
    {
        closeButton.setButtonText (text);
        resized();
    }
}

void EarAimPanel::resized()
{
    left = 14;
    right = getWidth() - ui::kReach;
    const int width = right - left, bottom = getHeight();
    ui::placeWords (closeButton, right, 19, true);

    // From below: the progress line, the third answer, the two circles in what is left under the question
    sameButton.setBounds (left, bottom - 86, width, 32);
    const int top = juce::jmin (128, bottom - 86 - 118), room = bottom - 86 - 14 - top;
    firstButton.setBounds (left, top, width / 2 - 4, room);
    secondButton.setBounds (left + width / 2 + 4, top, width / 2 - 4, room);
    // Keep "다시 하기" cleanly anchored at the bottom so long multi-line error messages never collide with it
    againButton.setBounds (left, bottom - 32, 110, 32);
}

bool EarAimPanel::keyPressed (const juce::KeyPress& key)
{
    const auto p = (Phase) phase.load();
    if (key == juce::KeyPress::escapeKey)
    {
        stop();
        setVisible (false);
        if (onClose) onClose();
        return true;
    }
    if (p == Phase::listening && ask)
    {
        const auto ch = key.getTextCharacter();
        if (ch == '1') { answer (0); return true; }
        if (ch == '2') { answer (1); return true; }
        if (key == juce::KeyPress::spaceKey || ch == '3') { answer (2); return true; }
    }
    return false;
}

void EarAimPanel::Answer::paintButton (juce::Graphics& g, bool over, bool down)
{
    const auto r = getLocalBounds().toFloat();
    const float d = juce::jmin (r.getHeight() - 30.0f, r.getWidth() - 24.0f, 104.0f);
    const auto c = juce::Rectangle<float> (d, d).withCentre ({ r.getCentreX(), r.getY() + 0.5f * juce::jmin (r.getHeight() - 30.0f, 128.0f) });
    if (sounding)
    {
        g.setColour (ui::ink());
        g.fillEllipse (c);
    }
    else
    {
        g.setColour (isEnabled() && (over || down) ? ui::fill() : ui::bg());
        g.fillEllipse (c);
        g.setColour (ui::off());
        g.drawEllipse (c.reduced (0.5f), 1.0f);
    }
    ui::say (g, ui::font (26.0f), sounding ? ui::bg() : ui::sub(), juce::String (number), c.getCentreX(), c.getCentreY() + 9.6f, 0.5f);
    ui::say (g, ui::font (12.5f), isEnabled() ? ui::ink() : ui::off(), getButtonText(), c.getCentreX(), c.getBottom() + 24.0f, 0.5f);
}

void EarAimPanel::paint (juce::Graphics& g)
{
    g.fillAll (ui::bg());
    const auto p = (Phase) phase.load();
    const float x = (float) left, w = (float) (right - left);
    ui::say (g, ui::font (12.5f, ui::Weight::medium), ui::ink(), K ("귀로 영점 맞추기"), x, 23.75f);

    const bool lost = p == Phase::listening && faceLost.load();
    const auto head = p == Phase::waiting ? K ("늘 듣는 자리에 편하게 앉으세요") : lost ? K ("얼굴이 보이지 않아요") : p == Phase::listening ? K ("어느 소리가 더 떨리나요?")
                    : p == Phase::done ? K ("영점을 맞췄어요") : p == Phase::failed && shownText.isNotEmpty() ? K ("영점을 바꾸지 않았어요") : juce::String();
    const auto more = p == Phase::waiting ? K ("웹캠에서 얼굴을 찾고 있어요") : lost ? K ("화면 쪽을 봐 주세요") : p == Phase::listening ? K ("둘 다 들은 뒤에 골라 주세요") : shownText;
    if (lost || (p == Phase::failed && head.isNotEmpty()))
        ui::warnDot (g, x - 13.0f, 72.0f, 17.0f);
    ui::sayIn (g, ui::font (17.0f), ui::ink(), head, x, 72.0f, w);
    ui::sayBlock (g, 12.5f, ui::sub(), more, { x, 84.0f, w, 60.0f });

    if (p == Phase::listening)
    {
        const float y = (float) getHeight() - 34.0f;
        g.setColour (ui::line());
        g.fillRect (x, y, w, 2.0f);
        g.setColour (ui::accent());
        g.fillRect (x, y, w * juce::jmin (1.0f, (float) answers / 16.0f), 2.0f);
        const juce::String progTxt = answers >= 16
            ? K ("거의 끝났어요 (") + juce::String (answers + 1) + K ("번째 · 정밀도 확인 중)")
            : juce::String (answers + 1) + K ("번째, 보통 16번이면 끝나요");
        ui::say (g, ui::font (11.5f), ui::sub(), progTxt, x, y + 21.0f);
    }
}
