#include "PluginEditor.h"

using ui::K;

namespace
{
constexpr const char* kEngineName = "실측 방 반사 상쇄";

float textWidth (const juce::Font& f, const juce::String& s)
{
    return juce::GlyphArrangement::getStringWidth (f, s);
}

juce::String fmtSignedDb (float v, int dec = 1)
{
    if (std::abs (v) < 0.05f)
        v = 0.0f;
    auto s = juce::String (v, dec);
    if (v > 0.04f) s = "+" + s;
    return s.replace ("-", K ("−")) + " dB";
}

juce::String fmtSignedVal (float v, int dec, const char* unit)
{
    const float eps = dec <= 0 ? 0.45f : 0.05f;
    if (std::abs (v) < eps) v = 0.0f;
    if (dec <= 0)
    {
        const int iv = (int) std::lround (v);
        auto s = juce::String (iv);
        if (iv > 0) s = "+" + s;
        return s.replace ("-", K ("−")) + K (unit);
    }
    auto s = juce::String (v, dec);
    if (v > eps * 0.9f) s = "+" + s;
    return s.replace ("-", K ("−")) + K (unit);
}
} // namespace

//==============================================================================
ResponseView::ResponseView()
{
    tabSepButton.setButtonText (K ("분리도 예측"));
    tabFilterButton.setButtonText (K ("스피커 필터"));
    tabSepButton.setConnectedEdges (juce::Button::ConnectedOnRight);
    tabFilterButton.setConnectedEdges (juce::Button::ConnectedOnLeft);
    tabSepButton.onClick    = [this] { setTab (0); };
    tabFilterButton.onClick = [this] { setTab (1); };
    addChildComponent (tabSepButton);
    addChildComponent (tabFilterButton);

    detailButton.setButtonText (K ("상세"));
    detailButton.onClick = [this]
    {
        detail = ! detail;
        detailButton.setButtonText (detail ? K ("기본") : K ("상세"));
        repaint();
    };
    addChildComponent (detailButton);
    applyTheme();
    setTab (0);
}

void ResponseView::applyTheme()
{
    ui::plain (tabSepButton);
    ui::plain (tabFilterButton);
    ui::plain (detailButton);
    repaint();
}

void ResponseView::setTab (int t)
{
    tab = juce::jlimit (0, 1, t);
    tabSepButton.setToggleState (tab == 0, juce::dontSendNotification);
    tabFilterButton.setToggleState (tab == 1, juce::dontSendNotification);
    detailButton.setVisible (hasFile && tab == 0);
    repaint();
}

void ResponseView::setHasFile (bool b)
{
    if (b != hasFile)
    {
        hasFile = b;
        tabSepButton.setVisible (b);
        tabFilterButton.setVisible (b);
        detailButton.setVisible (b && tab == 0);
        repaint();
    }
}

void ResponseView::setCurves (ClearXtcProcessor::Curves c)
{
    curves = std::move (c);
    updateBandSummaries();
    repaint();
}

void ResponseView::updateBandSummaries()
{
    auto bandMed = [&] (float fLo, float fHi)
    {
        std::vector<float> vals;
        for (size_t i = 0; i < curves.f.size() && i < curves.sep.size(); ++i)
            if (curves.f[i] >= fLo && curves.f[i] < fHi)
                vals.push_back (curves.sep[i]);
        if (vals.empty()) return 0.0f;
        const auto mid = vals.begin() + (ptrdiff_t) (vals.size() / 2);
        std::nth_element (vals.begin(), mid, vals.end());
        if ((vals.size() & 1u) != 0u)
            return *mid;
        return 0.5f * (*std::max_element (vals.begin(), mid) + *mid);
    };
    bandLowDb  = bandMed (125.0f, 400.0f);
    bandMidDb  = bandMed (400.0f, 1600.0f);
    bandHighDb = bandMed (1600.0f, 3500.0f);
}

void ResponseView::resized()
{
    const int pad = 16;
    tabSepButton.setBounds (pad, 12, 90, 28);
    tabFilterButton.setBounds (pad + 90, 12, 90, 28);
    detailButton.setBounds (getWidth() - pad - 54, 12, 54, 28);
}

void ResponseView::paint (juce::Graphics& g)
{
    auto r = getLocalBounds().toFloat();
    g.setColour (ui::card());
    g.fillRoundedRectangle (r.reduced (0.5f), 12.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (r.reduced (0.5f), 12.0f, 1.0f);

    if (! hasFile)
    {
        g.setColour (ui::text());
        g.setFont (ui::font (15.0f, true));
        g.drawText (K ("음향 분석"), juce::Rectangle<float> (18.0f, 12.0f, 140.0f, 28.0f), juce::Justification::centredLeft);

        auto c = r.reduced (24.0f).withTrimmedTop (28.0f);
        g.setFont (ui::font (16.5f, true));
        g.drawText (K ("내 귀 측정 파일이 없습니다"), c.withTrimmedBottom (c.getHeight() * 0.5f - 4.0f), juce::Justification::centredBottom);
        g.setColour (ui::sub());
        g.setFont (ui::font (13.2f));
        g.drawText (K ("오른쪽 위의 [귀 측정]을 눌러 7구역 정밀 측정을 진행하거나 기록을 불러오세요"),
                    c.withTrimmedTop (c.getHeight() * 0.5f + 4.0f), juce::Justification::centredTop);
        return;
    }

    // Header summary chips to the right of the tab buttons
    const float chipRight = (tab == 0 ? (float) detailButton.getX() - 10.0f : r.getWidth() - 16.0f);
    const float chipLeft  = (float) tabFilterButton.getRight() + 12.0f;
    if (chipRight > chipLeft + 80.0f)
    {
        g.setFont (ui::font (12.0f, true));
        juce::String summary;
        if (tab == 0 && ! curves.sep.empty())
        {
            const bool compact = (chipRight - chipLeft) < 255.0f;
            auto numOnly = [] (float v)
            {
                if (std::abs (v) < 0.05f) v = 0.0f;
                auto s = juce::String (v, 1);
                if (v > 0.04f) s = "+" + s;
                return s.replace ("-", K ("−"));
            };
            summary = compact
                ? (K ("저역 ") + numOnly (bandLowDb) + K (" · 중역 ") + numOnly (bandMidDb) + K (" · 중고역 ") + fmtSignedDb (bandHighDb))
                : (K ("저역 ") + fmtSignedDb (bandLowDb) + K ("  ·  중역 ") + fmtSignedDb (bandMidDb) + K ("  ·  중고역 ") + fmtSignedDb (bandHighDb));
        }
        else if (tab == 1)
            summary = K ("센터(L+R) 0.0 dB 순수 지연  ·  사이드 한도 ±6 dB (저음 ±12 dB)");
        g.setColour (ui::sub());
        g.drawText (summary, juce::Rectangle<float> (chipLeft, 12.0f, chipRight - chipLeft, 28.0f), juce::Justification::centredRight, true);
    }

    struct Item { const char* name; juce::Colour c; };
    std::vector<Item> items;
    const bool perEar = ! curves.spkDR.empty();
    if (tab == 0)
    {
        items.push_back ({ "일반 스테레오(끔)", ui::offCurve() });
        items.push_back ({ "현재 XTC(측정 자세)", ui::accent() });
        if (detail)
        {
            items.push_back ({ "가장 불리한 자세", ui::worstCurve() });
            items.push_back ({ "귀 옆/센터 비율", ui::matchCurve() });
        }
    }
    else
    {
        items.push_back ({ perEar ? "왼쪽 스피커 사이드(hL)" : "사이드 필터", ui::spkLCurve() });
        if (perEar) items.push_back ({ "오른쪽 스피커 사이드(hR)", ui::spkRCurve() });
        items.push_back ({ "센터 통과 기준(0 dB)", ui::offCurve() });
    }

    const auto lf = ui::font (11.8f);
    g.setFont (lf);
    float lx = 18.0f;
    const float ly = 44.0f;
    for (const auto& it : items)
    {
        const auto nm = K (it.name);
        const float w = 18.0f + textWidth (lf, nm) + 16.0f;
        g.setColour (it.c);
        g.fillRoundedRectangle (lx, ly + 8.5f, 13.0f, 3.0f, 1.5f);
        g.setColour (ui::sub());
        g.drawText (nm, juce::Rectangle<float> (lx + 17.0f, ly, w - 17.0f, 20.0f), juce::Justification::centredLeft);
        lx += w;
    }

    const auto plot = r.withTrimmedLeft (50.0f).withTrimmedRight (18.0f).withTrimmedTop (70.0f).withTrimmedBottom (28.0f);
    if (plot.getWidth() < 40.0f || plot.getHeight() < 40.0f)
        return;

    const float dbTop  = tab == 1 ? 15.0f : (detail ? 18.0f : 6.0f);
    const float dbBot  = tab == 1 ? -15.0f : (detail ? -42.0f : -36.0f);
    const float dbStep = tab == 1 ? 3.0f : 6.0f;
    auto xOf = [&] (float f) { return plot.getX() + plot.getWidth() * std::log10 (juce::jlimit (20.0f, 20000.0f, f) / 20.0f) / 3.0f; };
    auto yOf = [&] (float d) { d = juce::jlimit (dbBot, dbTop, d); return plot.getY() + (dbTop - d) / (dbTop - dbBot) * plot.getHeight(); };

    g.setFont (ui::font (11.0f));
    const float freqs[] = { 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 };
    const char* fl[]    = { "20", "50", "100", "200", "500", "1k", "2k", "5k", "10k", "20k" };
    for (int i = 0; i < 10; ++i)
    {
        const float fx = xOf (freqs[i]);
        g.setColour (ui::grid());
        g.drawVerticalLine ((int) fx, plot.getY(), plot.getBottom());
        g.setColour (ui::muted());
        g.drawText (fl[i], juce::Rectangle<float> (fx - 18.0f, plot.getBottom() + 5.0f, 36.0f, 14.0f), juce::Justification::centred);
    }
    for (float d = dbBot; d <= dbTop + 0.01f; d += dbStep)
    {
        const float fy = yOf (d);
        const bool zero = std::abs (d) < 0.01f;
        g.setColour (zero ? ui::zeroLine() : ui::grid());
        g.drawHorizontalLine ((int) fy, plot.getX(), plot.getRight());
        const float labelMod = tab == 1 ? 6.0f : 12.0f;
        if (zero || std::fmod (std::abs (d), labelMod) < 0.01f)
        {
            g.setColour (ui::muted());
            g.drawText (zero ? juce::String ("0 dB") : juce::String ((int) std::lround (d)).replace ("-", K ("−")),
                        juce::Rectangle<float> (2.0f, fy - 7.0f, plot.getX() - 8.0f, 14.0f), juce::Justification::centredRight);
        }
    }

    auto pathOf = [&] (const std::vector<float>& v)
    {
        juce::Path p;
        for (size_t i = 0; i < v.size() && i < curves.f.size(); ++i)
        {
            const float px = xOf (curves.f[i]), py = yOf (v[i]);
            if (i == 0) p.startNewSubPath (px, py); else p.lineTo (px, py);
        }
        return p;
    };
    auto drawCurve = [&] (const std::vector<float>& v, juce::Colour c, float thickness)
    {
        if (v.empty() || v.size() != curves.f.size()) return;
        g.setColour (c);
        g.strokePath (pathOf (v), juce::PathStrokeType (thickness, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
    };

    g.saveState();
    g.reduceClipRegion (plot.toNearestInt());

    if (tab == 0)
    {
        if (! curves.sep.empty() && curves.sep.size() == curves.f.size() && curves.ref.size() == curves.f.size())
        {
            auto area = pathOf (curves.sep);
            for (size_t i = curves.ref.size(); i-- > 0;)
                area.lineTo (xOf (curves.f[i]), yOf (curves.ref[i]));
            area.closeSubPath();
            g.setColour (ui::accent().withAlpha (ui::isDark() ? 0.16f : 0.09f));
            g.fillPath (area);
        }
        drawCurve (curves.ref, ui::offCurve(), 1.9f);
        if (detail)
        {
            drawCurve (curves.sepWorst, ui::worstCurve().withAlpha (0.82f), 1.4f);
            drawCurve (curves.match, ui::matchCurve(), 1.8f);
        }
        drawCurve (curves.sep, ui::accent(), 2.6f);
    }
    else
    {
        const float baseEnv = 6.0f;
        const float bassEnv = 12.0f;
        juce::Path envHi, envLo;
        for (size_t i = 0; i < curves.f.size(); ++i)
        {
            const float f = curves.f[i];
            auto ramp = [f] (float a, float b)
            {
                return juce::jlimit (0.0f, 1.0f, (std::log (juce::jmax (f, 1.0f)) - std::log (a)) / (std::log (b) - std::log (a)));
            };
            float e = baseEnv + juce::jmin (ramp (50.0f, 100.0f), 1.0f - ramp (300.0f, 600.0f)) * (bassEnv - baseEnv);
            if (f >= 6000.0f) e = 0.0f;
            else if (f > 3500.0f) e *= 0.5f * (1.0f + std::cos (juce::MathConstants<float>::pi * ramp (3500.0f, 6000.0f)));
            const float px = xOf (f);
            if (i == 0) { envHi.startNewSubPath (px, yOf (e)); envLo.startNewSubPath (px, yOf (-e)); }
            else        { envHi.lineTo (px, yOf (e));          envLo.lineTo (px, yOf (-e)); }
        }
        const float dashes[] = { 4.0f, 4.0f };
        juce::Path dashedHi, dashedLo;
        juce::PathStrokeType (1.2f).createDashedStroke (dashedHi, envHi, dashes, 2);
        juce::PathStrokeType (1.2f).createDashedStroke (dashedLo, envLo, dashes, 2);
        g.setColour (ui::warn().withAlpha (ui::isDark() ? 0.55f : 0.45f));
        g.fillPath (dashedHi);
        g.fillPath (dashedLo);

        drawCurve (curves.spkD, ui::spkLCurve(), 2.3f);
        if (perEar)
            drawCurve (curves.spkDR, ui::spkRCurve(), 2.1f);
    }

    g.restoreState();
}

//==============================================================================
EngineMonitorCard::EngineMonitorCard (ClearXtcProcessor& processor)
    : proc (processor), aimPanel (processor)
{
    tabMonitorButton.setButtonText (K ("신호 모니터"));
    tabTrackButton.setButtonText   (K ("헤드트래킹"));
    tabMonitorButton.setConnectedEdges (juce::Button::ConnectedOnRight);
    tabTrackButton.setConnectedEdges   (juce::Button::ConnectedOnLeft);
    tabMonitorButton.onClick = [this] { setTab (0); };
    tabTrackButton.onClick   = [this] { setTab (1); };
    addAndMakeVisible (tabMonitorButton);
    addAndMakeVisible (tabTrackButton);

    stageModeButton.setButtonText (K ("카메라 화면"));
    stageModeButton.onClick = [this] { setShowCameraPreview (! showCameraFeed); };
    addChildComponent (stageModeButton);

    cameraCombo.setTextWhenNothingSelected (K ("자동 (실물 USB 웹캠 우선)"));
    cameraCombo.onChange = [this]
    {
        if (updatingCombo) return;
        const int id = cameraCombo.getSelectedId();
        if (id <= 1)
            proc.setHeadTrackPreferredCamera ({});
        else if (id - 2 < knownCameraItems.size())
            proc.setHeadTrackPreferredCamera (knownCameraItems[id - 2]);
    };
    addChildComponent (cameraCombo);

    distMinusButton.setConnectedEdges (juce::Button::ConnectedOnRight);
    distPlusButton.setConnectedEdges  (juce::Button::ConnectedOnLeft);
    distMinusButton.setRepeatSpeed (400, 120);
    distPlusButton.setRepeatSpeed  (400, 120);
    distMinusButton.onClick = [this] { proc.setHeadTrackCameraDistCm (ctrl.cameraDistCm - 5.0f); };
    distPlusButton.onClick  = [this] { proc.setHeadTrackCameraDistCm (ctrl.cameraDistCm + 5.0f); };
    addChildComponent (distMinusButton);
    addChildComponent (distPlusButton);

    mirrorButton.setButtonText (K ("좌우 반전: 끔"));
    mirrorButton.onClick = [this] { proc.setHeadTrackMirrorX (ctrl.mirrorX == 0); };
    addChildComponent (mirrorButton);

    // While the zero lies away from the measured seat the two buttons offer the two ways out (updateSeatButtons)
    recenterBigButton.onClick = [this] { if (seat.off && zeroCountdown() == 0) proc.restoreSeatZero(); else startZeroCountdown(); };
    addChildComponent (recenterBigButton);

    aimButton.onClick = [this]
    {
        if (seat.off || (zeroIsSeat && zeroCountdown() > 0)) { startZeroCountdown (true); return; }
        zeroAtMs = 0.0;
        const auto device = beforeAim ? beforeAim() : juce::String();
        aimPanel.setVisible (true);
        updateChildVisibility();
        aimPanel.start (device);
    };
    addChildComponent (aimButton);
    aimPanel.onClose = [this] { updateChildVisibility(); repaint(); };
    addChildComponent (aimPanel);

    applyTheme();
    setTab (0);
}

void EngineMonitorCard::applyTheme()
{
    ui::plain (tabMonitorButton);
    ui::plain (tabTrackButton);
    tabMonitorButton.setToggleState (tab == 0, juce::dontSendNotification);
    tabTrackButton.setToggleState   (tab == 1, juce::dontSendNotification);

    ui::plain (stageModeButton);
    ui::plain (distMinusButton);
    ui::plain (distPlusButton);
    if (ctrl.mirrorX != 0)
        ui::tinted (mirrorButton, ui::accentSoft(), ui::accent());
    else
        ui::plain (mirrorButton);
    updateSeatButtons();
    aimPanel.applyTheme();

    cameraCombo.setColour (juce::ComboBox::backgroundColourId, ui::isDark() ? ui::cardTint() : ui::card());
    cameraCombo.setColour (juce::ComboBox::textColourId, ui::text());
    cameraCombo.setColour (juce::ComboBox::outlineColourId, ui::line());
    cameraCombo.setColour (juce::ComboBox::arrowColourId, ui::sub());
    repaint();
}

void EngineMonitorCard::setTab (int t)
{
    tab = juce::jlimit (0, 1, t);
    if (tab != 1)
        stopAim();
    tabMonitorButton.setToggleState (tab == 0, juce::dontSendNotification);
    tabTrackButton.setToggleState   (tab == 1, juce::dontSendNotification);
    updateChildVisibility();
    repaint();
}

void EngineMonitorCard::setShowCameraPreview (bool showCam)
{
    showCameraFeed = showCam;
    stageModeButton.setButtonText (showCameraFeed ? K ("레이더 보기") : K ("카메라 화면"));
    repaint();
}

void EngineMonitorCard::stopAim()
{
    if (! aimPanel.isVisible())
        return;
    aimPanel.stop();
    aimPanel.setVisible (false);
    updateChildVisibility();
}

void EngineMonitorCard::updateSeatButtons()
{
    recenterBigButton.setButtonText (seat.off ? K ("잰 자리로 되돌리기") : K ("지금 자세로 영점"));
    aimButton.setButtonText         (seat.off ? K ("여기가 잰 자리")     : K ("귀로 영점 맞추기"));
    const int left = zeroCountdown();
    if (left > 0)
        (zeroIsSeat ? aimButton : recenterBigButton).setButtonText (K ("정면을 봐 주세요 ") + juce::String (left));
    if (left > 0 ? ! zeroIsSeat : seat.off) { ui::primary (recenterBigButton); ui::plain (aimButton); }
    else                                    { ui::plain (recenterBigButton);   ui::primary (aimButton); }
}

int EngineMonitorCard::zeroCountdown() const noexcept
{
    return zeroAtMs <= 0.0 ? 0 : juce::jmax (1, (int) std::ceil ((zeroAtMs - juce::Time::getMillisecondCounterHiRes()) / 1000.0));
}

void EngineMonitorCard::startZeroCountdown (bool thisIsTheMeasuredSeat)
{
    zeroAtMs   = zeroAtMs > 0.0 ? 0.0 : juce::Time::getMillisecondCounterHiRes() + 3000.0;
    zeroIsSeat = thisIsTheMeasuredSeat;
    zeroShown  = zeroCountdown();
    updateSeatButtons();
    repaint();
}

void EngineMonitorCard::updateChildVisibility()
{
    const bool ht = (tab == 1) && ! aimPanel.isVisible();
    aimButton.setVisible (ht);
    stageModeButton.setVisible (ht);
    cameraCombo.setVisible (ht);
    distMinusButton.setVisible (ht);
    distPlusButton.setVisible (ht);
    mirrorButton.setVisible (ht);
    recenterBigButton.setVisible (ht);
}

void EngineMonitorCard::resized()
{
    const int pad = 16;
    tabMonitorButton.setBounds (pad, 12, 82, 28);
    tabTrackButton.setBounds   (pad + 82, 12, 82, 28);

    auto body = getLocalBounds().reduced (pad, 12).withTrimmedTop (36);
    actionRowArea = body.removeFromBottom (32);
    body.removeFromBottom (7);
    distRowArea   = body.removeFromBottom (30);
    body.removeFromBottom (7);
    camRowArea    = body.removeFromBottom (30);
    body.removeFromBottom (8);
    stageArea     = body;

    stageModeButton.setBounds (stageArea.getRight() - 80, stageArea.getY() + 7, 73, 24);
    cameraCombo.setBounds (camRowArea.withTrimmedLeft (52));

    auto dr = distRowArea;
    mirrorButton.setBounds (dr.removeFromRight (96));
    dr.removeFromRight (8);
    distBoxArea = dr.withTrimmedLeft (44);
    auto dbx = distBoxArea;
    distMinusButton.setBounds (dbx.removeFromLeft (28));
    distPlusButton.setBounds  (dbx.removeFromRight (28));

    auto ar = actionRowArea;
    recenterBigButton.setBounds (ar.removeFromLeft ((ar.getWidth() - 8) * 9 / 20));
    ar.removeFromLeft (8);
    aimButton.setBounds (ar);
    aimPanel.setBounds (getLocalBounds().reduced (pad, 12).withTrimmedTop (36));
    updateChildVisibility();
}

void EngineMonitorCard::syncCameraList (const xtc::ht::ControlBlock& htCtrl, const xtc::ht::PoseBlock& htPose)
{
    juce::StringArray fresh;
    for (uint32_t i = 0; i < htPose.cameraCount && i < xtc::ht::kMaxCameras; ++i)
        if (htPose.cameras[i][0] != '\0')
            fresh.add (juce::String::fromUTF8 (htPose.cameras[i]));

   #if JUCE_WINDOWS
    // Even while ClearXtcTracker.exe is OFF, list connected cameras in the dropdown (zero-LED COM moniker query)
    if (fresh.isEmpty() && tab == 1 && isVisible())
    {
        const int64_t now = juce::Time::currentTimeMillis();
        if (localProbedCameras.isEmpty() || (now - lastLocalCamProbeMs) > 3500)
        {
            lastLocalCamProbeMs = now;
            localProbedCameras.clear();
            for (const auto& nm : xtc::ht::listSystemVideoCameraNames())
                localProbedCameras.add (juce::String::fromUTF8 (nm.c_str()));
        }
        fresh = localProbedCameras;
    }
   #endif

    const juce::String pref = juce::String::fromUTF8 (htCtrl.preferredCamera);
    if (pref.isNotEmpty() && ! fresh.contains (pref))
        fresh.add (pref);

    if (fresh != knownCameraItems || cameraCombo.getNumItems() == 0)
    {
        updatingCombo = true;
        knownCameraItems = fresh;
        cameraCombo.clear (juce::dontSendNotification);
        cameraCombo.addItem (K ("자동 (실물 USB 웹캠 우선)"), 1);
        for (int i = 0; i < knownCameraItems.size(); ++i)
            cameraCombo.addItem (knownCameraItems[i], i + 2);
        updatingCombo = false;
    }

    const int wantId = pref.isEmpty() ? 1 : (knownCameraItems.indexOf (pref) >= 0 ? knownCameraItems.indexOf (pref) + 2 : 1);
    if (cameraCombo.getSelectedId() != wantId && ! cameraCombo.isPopupActive())
    {
        updatingCombo = true;
        cameraCombo.setSelectedId (wantId, juce::dontSendNotification);
        updatingCombo = false;
    }
}

void EngineMonitorCard::update (const xtc::bridge::EngineTelemetry& t, bool externalEngine, bool localCompareOff,
                                const xtc::ht::ControlBlock& htCtrl, const xtc::ht::PoseBlock& htPose)
{
    tel          = t;
    fromEngine   = externalEngine;
    compareOffUi = localCompareOff;
    const bool prevMirror = (ctrl.mirrorX != 0);
    ctrl         = htCtrl;
    pose         = htPose;

    if ((ctrl.mirrorX != 0) != prevMirror)
    {
        mirrorButton.setButtonText (ctrl.mirrorX != 0 ? K ("좌우 반전: 켬") : K ("좌우 반전: 끔"));
        if (ctrl.mirrorX != 0) ui::tinted (mirrorButton, ui::accentSoft(), ui::accent());
        else                   ui::plain (mirrorButton);
    }

    syncCameraList (ctrl, pose);

    auto glide = [] (float cur, float target)
    {
        return target > cur ? cur + 0.55f * (target - cur) : cur + 0.28f * (target - cur);
    };
    smoothMid   = glide (smoothMid,   t.midRmsDb);
    smoothSide  = glide (smoothSide,  t.sideInRmsDb);
    smoothDelta = glide (smoothDelta, t.xtcDeltaRmsDb);
    smoothGr    = glide (smoothGr,    t.limiterGrDb);

    const int64_t nowEpoch = xtc::ht::nowEpochMs();
    const bool trackerFresh = (ctrl.enabled != 0 && pose.status == xtc::ht::kStatusTracking && (nowEpoch - pose.frameMs) < 700);
    const float targetX   = trackerFresh ? pose.xCm    : ((t.flags & xtc::bridge::kFlagHeadTrackLocked) != 0 ? t.trackXCm    : 0.0f);
    const float targetZ   = trackerFresh ? pose.zCm    : ((t.flags & xtc::bridge::kFlagHeadTrackLocked) != 0 ? t.trackZCm    : 0.0f);
    const float targetYaw = trackerFresh ? pose.yawDeg : ((t.flags & xtc::bridge::kFlagHeadTrackLocked) != 0 ? t.trackYawDeg : 0.0f);
    smoothXCm    += 0.45f * (targetX   - smoothXCm);
    smoothZCm    += 0.45f * (targetZ   - smoothZCm);
    smoothYawDeg += 0.45f * (targetYaw - smoothYawDeg);

    const bool htOn = (ctrl.enabled != 0) || ((t.flags & xtc::bridge::kFlagHeadTrackOn) != 0);
    recenterBigButton.setEnabled (htOn);
    if (! htOn)
        zeroAtMs = 0.0;
    if (zeroAtMs > 0.0 && juce::Time::getMillisecondCounterHiRes() >= zeroAtMs)
    {
        zeroAtMs = 0.0;
        proc.triggerHeadTrackRecenter (zeroIsSeat);
    }

    auto seatNow = proc.getSeatZeroState();
    seatNow.off = seatNow.off && htOn;
    const bool seatChanged = seatNow.off != seat.off;
    seat = seatNow;
    const float targetUp = trackerFresh && seat.hasZero
                             ? xtc::ht::computeHeightCm (pose.rawCy, pose.rawFaceW, seat.zeroCy, seat.zeroFaceW,
                                                         ctrl.cameraDistCm, ctrl.acousticScaleFactor)
                             : 0.0f;
    smoothUpCm += 0.45f * (targetUp - smoothUpCm);
    if (trackerFresh)
        lastFaceCut = xtc::ht::faceCutAt (pose.faceBox);
    if (seatChanged || zeroCountdown() != zeroShown)
    {
        zeroShown = zeroCountdown();
        updateSeatButtons();
    }

    if (tab == 1 && showCameraFeed && ctrl.enabled != 0)
    {
        proc.renewHeadTrackPreviewLease (2000);
        if (proc.readHeadTrackPreview (previewLuma, previewSeq))
        {
            juce::Image::BitmapData bd (previewImage, juce::Image::BitmapData::writeOnly);
            const bool mirrorDraw = (ctrl.mirrorX == 0);   // natural mirror view for unmirrored UVC stream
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
        }
    }
    else if (ctrl.enabled == 0)
    {
        hasPreviewFrame = false;
    }

    repaint();
}

void EngineMonitorCard::paint (juce::Graphics& g)
{
    const auto r = getLocalBounds().toFloat();
    g.setColour (ui::card());
    g.fillRoundedRectangle (r.reduced (0.5f), 12.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (r.reduced (0.5f), 12.0f, 1.0f);

    const float pad = 16.0f;

    // Top-right badge (shows live engine status on Tab 0, or live FPS/camera state on Tab 1)
    juce::String badgeText;
    ui::Tone badgeTone = ui::Tone::sub;
    const int64_t nowEpoch = xtc::ht::nowEpochMs();
    const bool htOn          = (ctrl.enabled != 0) || ((tel.flags & xtc::bridge::kFlagHeadTrackOn) != 0);
    const bool trackerAlive  = (pose.heartbeatMs > 0 && (nowEpoch - pose.heartbeatMs) < 2000);
    const bool trackerLocked = (htOn && trackerAlive && pose.status == xtc::ht::kStatusTracking && (nowEpoch - pose.frameMs) < 700)
                            || ((tel.flags & xtc::bridge::kFlagHeadTrackLocked) != 0);
    const float shownFps     = pose.fps > 1.0f ? pose.fps : (tel.trackFps > 1.0f ? tel.trackFps : 60.0f);

    if (tab == 0)
    {
        badgeText = fromEngine ? K ("오디오 엔진 직결") : K ("내부 처리");
        badgeTone = fromEngine ? ui::Tone::good : ui::Tone::sub;
    }
    else
    {
        if (! htOn)
        {
            badgeText = K ("트래킹 꺼짐");
            badgeTone = ui::Tone::sub;
        }
        else if (trackerLocked)
        {
            badgeText = juce::String ((int) std::lround (shownFps)) + K (" fps 추적 중");
            badgeTone = ui::Tone::good;
        }
        else if (trackerAlive && pose.status == xtc::ht::kStatusSearchingFace)
        {
            badgeText = xtc::ht::cameraSeesNothing (pose) ? K ("렌즈 덮개 확인") : K ("얼굴 탐색 중");
            badgeTone = ui::Tone::warn;
        }
        else if (trackerAlive && pose.status == xtc::ht::kStatusCameraError)
        {
            badgeText = K ("카메라 점유됨");
            badgeTone = ui::Tone::bad;
        }
        else
        {
            badgeText = K ("웹캠 대기 중");
            badgeTone = ui::Tone::warn;
        }
    }

    const auto sf = ui::font (11.2f, true);
    const float sw = textWidth (sf, badgeText) + 16.0f;
    const float maxBadgeW = juce::jmax (54.0f, r.getWidth() - (float) tabTrackButton.getRight() - pad - 8.0f);
    const float bw = juce::jmin (sw, maxBadgeW);
    const juce::Rectangle<float> badge (r.getWidth() - pad - bw, 15.0f, bw, 22.0f);
    g.setColour (ui::bgOf (badgeTone));
    g.fillRoundedRectangle (badge, 11.0f);
    g.setColour (ui::fgOf (badgeTone));
    g.setFont (sf);
    g.drawText (badgeText, badge.reduced (5.0f, 0.0f), juce::Justification::centred, true);

    if (tab == 0)
        drawMonitorTab (g, r);
    else if (! aimPanel.isVisible())
        drawHeadTrackTab (g, r);
}

void EngineMonitorCard::drawMonitorTab (juce::Graphics& g, juce::Rectangle<float> r)
{
    const float pad = 16.0f;
    const bool cmpOff = compareOffUi || (tel.flags & xtc::bridge::kFlagCompareOff) != 0;
    const bool meas   = (tel.flags & xtc::bridge::kFlagMeasuring) != 0;
    const bool engOff = (tel.flags & (xtc::bridge::kFlagEngineNotRunning | xtc::bridge::kFlagHostBypassed)) != 0;
    const bool hasEars = tel.earsPositions > 0;
    const bool xtcActive = hasEars && ! cmpOff && ! meas && ! engOff && tel.activeTaps > 0;

    const float topY = 48.0f;
    const float boxH = 74.0f;
    const float availH = juce::jmax (116.0f, r.getHeight() - topY - boxH - 22.0f);
    const float rowH = availH / 4.0f;

    auto drawMeter = [&] (int idx, const char* title, const juce::String& valText, float norm01, juce::Colour barCol)
    {
        const float y = topY + (float) idx * rowH;
        g.setColour (ui::text());
        g.setFont (ui::font (12.3f, true));
        g.drawText (K (title), juce::Rectangle<float> (pad, y, r.getWidth() * 0.54f, 18.0f), juce::Justification::centredLeft);

        g.setColour (ui::sub());
        g.setFont (ui::font (11.9f));
        g.drawText (valText, juce::Rectangle<float> (pad, y, r.getWidth() - 2.0f * pad, 18.0f), juce::Justification::centredRight);

        const juce::Rectangle<float> track (pad, y + 20.5f, r.getWidth() - 2.0f * pad, 8.2f);
        g.setColour (ui::grid());
        g.fillRoundedRectangle (track, 4.1f);
        const float fillW = track.getWidth() * juce::jlimit (0.0f, 1.0f, norm01);
        if (fillW > 2.0f)
        {
            g.setColour (barCol);
            g.fillRoundedRectangle (track.withWidth (fillW), 4.1f);
        }
    };

    auto dbText = [] (float d)
    {
        return d <= -72.0f ? K ("무음") : juce::String (d, 1).replace ("-", K ("−")) + " dBFS";
    };
    auto dbNorm = [] (float d) { return juce::jlimit (0.0f, 1.0f, (d + 60.0f) / 60.0f); };

    const auto centreBarCol = ui::isDark() ? ui::offCurve().brighter (0.20f) : ui::offCurve().darker (0.15f);
    drawMeter (0, "센터 (L+R · 순수 지연)", dbText (smoothMid),  dbNorm (smoothMid),  centreBarCol);
    drawMeter (1, "입력 사이드 (L−R 원본)", dbText (smoothSide), dbNorm (smoothSide), ui::accent());
    drawMeter (2, "XTC 상쇄파 (주입 출력)",
               ! xtcActive ? K ("꺼짐") : dbText (smoothDelta),
               ! xtcActive ? 0.0f : dbNorm (smoothDelta),
               ui::teal());

    const float grAbs = juce::jmax (0.0f, -smoothGr);
    const juce::String grTxt = grAbs < 0.05f ? K ("대기 (0.0 dB)") : K ("−") + juce::String (grAbs, 1) + K (" dB 보호");
    drawMeter (3, "리미터 (−0.3 dBFS)", grTxt, juce::jlimit (0.0f, 1.0f, grAbs / 9.0f), ui::warn());

    // Bottom diagnostic box
    const juce::Rectangle<float> box (pad, r.getHeight() - boxH - 12.0f, r.getWidth() - 2.0f * pad, boxH);
    g.setColour (ui::cardTint());
    g.fillRoundedRectangle (box, 9.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (box, 9.0f, 1.0f);

    const int taps = (int) tel.activeTaps;
    const double sr = tel.sampleRate > 0 ? (double) tel.sampleRate : 48000.0;
    juce::String line1 = K ("엔진: ") + K (kEngineName);
    if (taps > 0)
    {
        line1 << " · " << taps << K ("탭");
        if (tel.poseBins > 1)
            line1 << " (" << (int) tel.poseBins << K ("자세 보간)");
        else
            line1 << " (" << juce::String ((int) std::lround (1000.0 * (double) taps / sr)) << " ms)";
    }
    else
    {
        line1 << K (" · 바이패스 지연");
    }

    juce::String line2;
    juce::Colour c2 = ui::sub();
    if ((tel.flags & xtc::bridge::kFlagFileReadError) != 0)
    {
        line2 = K ("오디오 엔진이 측정 파일을 읽지 못했습니다(권한 확인)");
        c2 = ui::bad();
    }
    else if (! hasEars)
    {
        line2 = K ("측정 파일이 없어 XTC 없이 지연만 통과합니다");
        c2 = ui::warn();
    }
    else if (engOff)
    {
        line2 = K ("Equalizer APO에서 LucidField 전원이 꺼져 있거나 오디오가 멈춰 있습니다");
        c2 = ui::warn();
    }
    else if (meas)
    {
        line2 = K ("측정 중이라 XTC가 자동으로 일시 해제되었습니다");
        c2 = ui::warn();
    }
    else if (cmpOff)
    {
        line2 = K ("동일 음량·지연 비교 꺼짐 상태 (창 닫으면 자동 복귀)");
        c2 = ui::warn();
    }
    else if (ctrl.enabled != 0)
    {
        const int64_t nowEpoch = xtc::ht::nowEpochMs();
        const bool locked = (pose.status == xtc::ht::kStatusTracking && (nowEpoch - pose.frameMs) < 700)
                         || ((tel.flags & xtc::bridge::kFlagHeadTrackLocked) != 0);
        if (locked)
        {
            line2 = K ("트래킹 보정 중: 가로 ") + fmtSignedVal (smoothXCm, 1, " cm")
                  + K (" · 회전 ") + fmtSignedVal (smoothYawDeg, 0, "°")
                  + K (" (파면 ") + fmtSignedVal (tel.trackDelayUs, 0, " μs") + ")";
            c2 = ui::teal();
        }
        else
        {
            line2 = K ("트래킹 대기 중: 웹캠 연결 시 실시간 위치·각도 보정이 자동 작동합니다");
            c2 = ui::sub();
        }
    }
    else if (smoothMid > -52.0f && (smoothMid - smoothSide) > 18.0f && (smoothMid - smoothDelta) > 18.0f)
    {
        line2 = K ("재생 소리가 거의 모노(센터)라 켜고 꺼도 차이가 작습니다");
        c2 = ui::warn();
    }
    else if (smoothDelta > -58.0f)
    {
        line2 = K ("좌우 크로스토크 상쇄파가 정상 출력되고 있습니다");
        c2 = ui::good();
    }
    else
    {
        line2 = K ("재생 대기 중 · 위 [좌·우 체감음]으로 바로 확인하세요");
        c2 = ui::sub();
    }

    g.setColour (ui::text());
    g.setFont (ui::font (12.1f, true));
    g.drawText (line1, juce::Rectangle<float> (box.getX() + 12.0f, box.getY() + 9.0f, box.getWidth() - 24.0f, 20.0f),
                juce::Justification::centredLeft, true);

    g.setColour (c2);
    g.setFont (ui::font (11.7f));
    g.drawFittedText (line2, juce::Rectangle<float> (box.getX() + 12.0f, box.getY() + 31.0f, box.getWidth() - 24.0f, 34.0f).toNearestInt(),
                      juce::Justification::topLeft, 2, 0.92f);
}

// "영점이 오른쪽 5 · 앞 6 cm 벗어남": where the zero lies, seen from the measured seat
static juce::String seatOffText (const ClearXtcProcessor::SeatZeroState& s)
{
    const int x = (int) std::lround (std::abs (s.xCm)), z = (int) std::lround (std::abs (s.zCm));
    juce::StringArray parts;
    if (x > 0) parts.add ((s.xCm > 0.0f ? K ("오른쪽 ") : K ("왼쪽 ")) + juce::String (x));
    if (z > 0) parts.add ((s.zCm > 0.0f ? K ("앞 ") : K ("뒤 ")) + juce::String (z));
    return K ("영점이 ") + parts.joinIntoString (K (" · ")) + K (" cm 벗어남");
}

void EngineMonitorCard::drawHeadTrackTab (juce::Graphics& g, juce::Rectangle<float>)
{
    const auto st = stageArea.toFloat();
    g.setColour (ui::isDark() ? juce::Colour (0xff101620) : ui::cardTint());
    g.fillRoundedRectangle (st, 10.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (st, 10.0f, 1.0f);

    const int64_t nowEpoch = xtc::ht::nowEpochMs();
    const bool htOn          = (ctrl.enabled != 0) || ((tel.flags & xtc::bridge::kFlagHeadTrackOn) != 0);
    const bool trackerAlive  = (pose.heartbeatMs > 0 && (nowEpoch - pose.heartbeatMs) < 2000);
    const bool trackerLocked = (htOn && trackerAlive && pose.status == xtc::ht::kStatusTracking && (nowEpoch - pose.frameMs) < 700)
                            || ((tel.flags & xtc::bridge::kFlagHeadTrackLocked) != 0);

    if (showCameraFeed)
    {
        // Live 160x90 Camera Viewport
        const auto viewRect = st.reduced (8.0f).withTrimmedTop (26.0f).withTrimmedBottom (22.0f);
        g.setColour (juce::Colour (0xff0b0f16));
        g.fillRoundedRectangle (viewRect, 7.0f);

        if (ctrl.enabled != 0 && hasPreviewFrame)
        {
            g.saveState();
            g.reduceClipRegion (viewRect.toNearestInt());
            g.drawImageWithin (previewImage, (int) viewRect.getX(), (int) viewRect.getY(),
                               (int) viewRect.getWidth(), (int) viewRect.getHeight(),
                               juce::RectanglePlacement::centred);

            // Compute exact fitted image rectangle to overlay face bounding box & zero crosshair
            const float scale = juce::jmin (viewRect.getWidth() / (float) xtc::ht::kPreviewW,
                                            viewRect.getHeight() / (float) xtc::ht::kPreviewH);
            const float iw = (float) xtc::ht::kPreviewW * scale, ih = (float) xtc::ht::kPreviewH * scale;
            const juce::Rectangle<float> imgR (viewRect.getCentreX() - 0.5f * iw, viewRect.getCentreY() - 0.5f * ih, iw, ih);

            // Center sweet-spot crosshair
            g.setColour (juce::Colours::white.withAlpha (0.32f));
            g.drawVerticalLine ((int) imgR.getCentreX(), imgR.getY() + 4.0f, imgR.getBottom() - 4.0f);
            g.drawHorizontalLine ((int) imgR.getCentreY(), imgR.getX() + 4.0f, imgR.getRight() - 4.0f);

            if (trackerLocked && pose.faceBox[2] > 0.02f)
            {
                const bool mirrorDraw = (ctrl.mirrorX == 0);
                const float bxNorm = mirrorDraw ? (1.0f - pose.faceBox[0] - pose.faceBox[2]) : pose.faceBox[0];
                const juce::Rectangle<float> fb (imgR.getX() + bxNorm * iw,
                                                 imgR.getY() + pose.faceBox[1] * ih,
                                                 pose.faceBox[2] * iw,
                                                 pose.faceBox[3] * ih);
                g.setColour (ui::good());
                g.drawRoundedRectangle (fb, 4.0f, 1.8f);
            }
            g.restoreState();
        }
        else
        {
            g.setColour (juce::Colour (0xff94a3b8));
            g.setFont (ui::font (12.0f));
            const bool hasPrefCam = (ctrl.preferredCamera[0] != '\0');
            const juce::String msg = ! htOn
                ? K ("아래 [트래킹 켬]을 누르면 카메라가 켜집니다\n(끄면 카메라 전원·LED가 즉시 해제됨)")
                : (trackerAlive && pose.status == xtc::ht::kStatusCameraError
                       ? K ("선택한 카메라를 열 수 없습니다\n(다른 앱 점유 여부를 확인하세요)")
                       : (hasPrefCam
                              ? K ("선택한 웹캠이 연결되어 있지 않습니다\n(USB 케이블·허브 연결을 확인하세요)")
                              : K ("실물 USB 웹캠 연결 대기 중\n(연결 시 720p 고프레임으로 자동 표시)")));
            g.drawFittedText (msg, viewRect.reduced (12.0f).toNearestInt(), juce::Justification::centred, 2);
        }

        // Top-left camera info caption
        juce::String camCap;
        if (ctrl.enabled != 0 && trackerAlive && pose.frameWidth > 0)
        {
            camCap << (int) pose.frameWidth << "x" << (int) pose.frameHeight << " · "
                   << (int) std::lround (pose.fps) << " fps";
            if (pose.meanLuma > 0.5f)
                camCap << (xtc::ht::cameraSeesNothing (pose) ? K (" · 깜깜함")
                         : pose.meanLuma < 32.0f ? K (" · 조명 어두움") : K (" · 밝기 양호"));
        }
        else
        {
            camCap = K ("카메라 미리보기");
        }
        g.setColour (ui::sub());
        g.setFont (ui::font (11.4f, true));
        g.drawText (camCap, juce::Rectangle<float> (st.getX() + 12.0f, st.getY() + 8.0f, st.getWidth() - 102.0f, 20.0f),
                    juce::Justification::centredLeft, true);
    }
    else
    {
        // Crisp Top-Down Acoustic Sweet-Spot Radar
        g.setColour (ui::sub());
        g.setFont (ui::font (11.5f, true));
        const juce::String radarTitle = tel.poseBins > 1
            ? (K ("스윗스팟 레이더 · ") + juce::String ((int) tel.poseBins) + K ("구역 다점 보간"))
            : K ("스윗스팟 레이더 · 연속 파면 추적");
        if (seat.off && htOn)
            g.setColour (ui::warn());
        g.drawText (seat.off && htOn ? seatOffText (seat) : radarTitle,
                    juce::Rectangle<float> (st.getX() + 12.0f, st.getY() + 8.0f, st.getWidth() - 102.0f, 20.0f),
                    juce::Justification::centredLeft, true);

        const auto radar = st.withTrimmedTop (32.0f).withTrimmedBottom (24.0f).reduced (14.0f, 2.0f);
        const float cx = radar.getCentreX();
        const float cy = radar.getY() + radar.getHeight() * 0.62f;
        const float rad = juce::jmin (radar.getWidth() * 0.36f, radar.getHeight() * 0.44f);

        // Speaker icons at +-25.9 deg near top of radar
        const float spkY = radar.getY() + 8.0f;
        const float spkSpread = juce::jmin (radar.getWidth() * 0.34f, rad * 1.35f);
        for (int side : { -1, 1 })
        {
            const float sx = cx + (float) side * spkSpread;
            g.setColour (ui::grid());
            g.drawLine (sx, spkY + 8.0f, cx, cy, 1.0f);
            const juce::Rectangle<float> sb (sx - 13.0f, spkY, 26.0f, 15.0f);
            g.setColour (side < 0 ? ui::spkLCurve().withAlpha (0.18f) : ui::spkRCurve().withAlpha (0.18f));
            g.fillRoundedRectangle (sb, 4.0f);
            g.setColour (side < 0 ? ui::spkLCurve() : ui::spkRCurve());
            g.drawRoundedRectangle (sb, 4.0f, 1.2f);
            g.setFont (ui::font (10.5f, true));
            g.drawText (side < 0 ? "L" : "R", sb, juce::Justification::centred);
        }

        // Sweet-spot range rings (+-10 cm inner ring, +-25 cm outer ring) & crosshairs
        g.setColour (ui::line());
        g.drawEllipse (cx - rad, cy - rad * 0.72f, 2.0f * rad, 1.44f * rad, 1.0f);
        g.setColour (ui::grid());
        g.drawEllipse (cx - rad * 0.42f, cy - rad * 0.30f, 0.84f * rad, 0.60f * rad, 1.0f);
        g.drawHorizontalLine ((int) cy, cx - rad - 8.0f, cx + rad + 8.0f);
        g.drawVerticalLine ((int) cx, cy - rad * 0.75f, cy + rad * 0.75f);

        // Measured zone anchor dots (+-10 cm lateral, +8 cm forward)
        if (tel.poseBins >= 5)
        {
            g.setColour (ui::teal().withAlpha (0.45f));
            g.fillEllipse (cx - rad * 0.42f - 3.0f, cy - 3.0f, 6.0f, 6.0f);
            g.fillEllipse (cx + rad * 0.42f - 3.0f, cy - 3.0f, 6.0f, 6.0f);
            g.fillEllipse (cx - 3.0f, cy - rad * 0.28f - 3.0f, 6.0f, 6.0f);
        }

        // The measured seat, when the zero (centre of the radar) lies away from it
        if (seat.off && htOn)
        {
            const float sx = cx - juce::jlimit (-1.15f, 1.15f, seat.xCm / 24.0f) * rad;
            const float sy = cy + juce::jlimit (-0.95f, 0.95f, seat.zCm / 22.0f) * (rad * 0.68f);
            g.setColour (ui::warn());
            g.drawEllipse (sx - 8.0f, sy - 8.0f, 16.0f, 16.0f, 2.0f);
        }

        // Live tracked listener head position & nose heading vector
        const float normX = juce::jlimit (-1.15f, 1.15f, smoothXCm / 24.0f);
        const float normZ = juce::jlimit (-0.95f, 0.95f, smoothZCm / 22.0f);
        const float hx = cx + normX * rad;
        const float hy = cy - normZ * (rad * 0.68f);
        const float yawRad = smoothYawDeg * (juce::MathConstants<float>::pi / 180.0f);
        const juce::Colour headCol = (! htOn) ? ui::muted() : (trackerLocked ? ui::teal() : ui::accent());

        // Heading arrow (0 deg = straight up toward center between L & R speakers; +yaw = turned right)
        const float nx = hx + std::sin (yawRad) * 16.5f;
        const float ny = hy - std::cos (yawRad) * 16.5f;
        g.setColour (headCol);
        g.drawLine (hx, hy, nx, ny, 2.4f);
        g.fillEllipse (hx - 9.0f, hy - 9.0f, 18.0f, 18.0f);
        g.setColour (ui::card());
        g.fillEllipse (hx - 4.0f, hy - 4.0f, 8.0f, 8.0f);
    }

    // Bottom readout strip inside stageArea
    juce::String poseLine;
    juce::Colour poseCol = ui::sub();
    if (! htOn)
    {
        poseLine = K ("정면 고정 · 켜면 로그인 시 자동 실행 (끄면 해제)");
    }
    else if (zeroCountdown() > 0)
    {
        poseLine = K ("음악을 듣는 자세로 정면을 봐 주세요 · ") + juce::String (zeroCountdown()) + K ("초 뒤에 영점을 잡습니다");
        poseCol = ui::accent();
    }
    else if (trackerLocked)
    {
        poseLine = K ("가로 ") + fmtSignedVal (smoothXCm, 1, "")
                 + K (" · 앞뒤 ") + fmtSignedVal (smoothZCm, 1, "")
                 + (seat.hasZero ? K (" · 위아래 ") + fmtSignedVal (smoothUpCm, 1, " cm") : juce::String (" cm"))
                 + K (" · 회전 ") + fmtSignedVal (smoothYawDeg, 0, "°")
                 + K (" · 보정 ") + fmtSignedVal (tel.trackDelayUs, 0, " μs");
        poseCol = ui::teal();
    }
    else if (trackerAlive && pose.status == xtc::ht::kStatusSearchingFace)
    {
        poseLine = xtc::ht::cameraSeesNothing (pose) ? K ("화면이 깜깜해요 · 웹캠의 렌즈 덮개를 확인해 주세요")
                 : lastFaceCut < 0 ? K ("얼굴이 화면 위로 벗어났어요 · 웹캠을 조금 위로 향하게 해 주세요")
                 : lastFaceCut > 0 ? K ("얼굴이 화면 아래로 벗어났어요 · 웹캠을 조금 아래로 향하게 해 주세요")
                                   : K ("카메라 연결됨 · 정면에 얼굴이 보이도록 앉아 주세요");
        poseCol = ui::warn();
    }
    else if (trackerAlive && pose.status == xtc::ht::kStatusCameraError)
    {
        poseLine = K ("선택한 카메라를 열 수 없습니다 · 다른 앱 점유를 확인하세요");
        poseCol = ui::bad();
    }
    else if (ctrl.preferredCamera[0] != '\0')
    {
        poseLine = K ("선택한 웹캠 연결 안 됨 · USB 연결을 확인하세요");
        poseCol = ui::warn();
    }
    else
    {
        poseLine = K ("USB 웹캠 연결 대기 중 · 연결 시 자동 추적 시작");
    }
    g.setColour (poseCol);
    g.setFont (ui::font (11.4f, true));
    g.drawText (poseLine, juce::Rectangle<float> (st.getX() + 8.0f, st.getBottom() - 22.0f, st.getWidth() - 16.0f, 18.0f),
                juce::Justification::centred, true);

    // Row labels for Camera & Distance controls
    g.setColour (ui::sub());
    g.setFont (ui::font (11.8f, true));
    g.drawText (K ("카메라"), camRowArea.withWidth (48), juce::Justification::centredLeft);
    g.drawText (K ("거리"),   distRowArea.withWidth (40), juce::Justification::centredLeft);

    // Custom distance stepper value box between distMinusButton and distPlusButton
    const auto dbf = distBoxArea.toFloat().reduced (0.5f);
    g.setColour (ui::cardTint());
    g.fillRoundedRectangle (dbf, 8.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (dbf, 8.0f, 1.0f);
    g.setColour (ui::text());
    g.setFont (ui::font (12.4f, true));
    const auto valArea = distBoxArea.withTrimmedLeft (28).withTrimmedRight (28);
    g.drawText (juce::String ((int) std::lround (ctrl.cameraDistCm > 10.0f ? ctrl.cameraDistCm : 90.0f)) + " cm",
                valArea, juce::Justification::centred, true);
}

//==============================================================================
NumberField::NumberField (juce::RangedAudioParameter& p, juce::String unitText, int decimalsIn, float buttonStep)
    : param (p), unit (std::move (unitText)), decimals (decimalsIn), step (buttonStep)
{
    box.setEditable (true, true, false);
    box.setJustificationType (juce::Justification::centred);
    box.setFont (ui::font (15.4f, true));
    box.setColour (juce::Label::backgroundColourId, juce::Colours::transparentBlack);
    box.setColour (juce::Label::outlineColourId, juce::Colours::transparentBlack);
    box.setMouseCursor (juce::MouseCursor::IBeamCursor);
    box.onEditorShow = [this]
    {
        if (auto* ed = box.getCurrentTextEditor())
        {
            ed->setJustification (juce::Justification::centred);
            ed->setInputRestrictions (8, "0123456789.,-+");
            ed->setText (juce::String (current(), decimals), false);
            ed->selectAll();
        }
    };
    box.onTextChange = [this]
    {
        const auto t = box.getText().replace (juce::String::fromUTF8 ("\xe2\x88\x92"), "-").replaceCharacter (',', '.')
                                    .retainCharacters ("0123456789.-+");
        if (t.containsAnyOf ("0123456789"))
            set (t.getFloatValue());
        else
            show (current());
    };
    addAndMakeVisible (box);

    for (auto* b : { &minus, &plus })
    {
        b->setColour (juce::TextButton::buttonColourId, juce::Colours::transparentBlack);
        b->setRepeatSpeed (420, 130);
        addAndMakeVisible (*b);
    }
    minus.setConnectedEdges (juce::Button::ConnectedOnRight);
    plus.setConnectedEdges (juce::Button::ConnectedOnLeft);
    minus.onClick = [this] { set (current() - step); };
    plus.onClick  = [this] { set (current() + step); };

    applyTheme();
    attachment = std::make_unique<juce::ParameterAttachment> (param, [this] (float v) { show (v); });
    attachment->sendInitialUpdate();
}

void NumberField::applyTheme()
{
    box.setColour (juce::Label::textColourId, ui::text());
    box.setColour (juce::Label::textWhenEditingColourId, ui::text());
    box.setColour (juce::Label::backgroundWhenEditingColourId, ui::card());
    box.setColour (juce::Label::outlineWhenEditingColourId, ui::accent());
    for (auto* b : { &minus, &plus })
    {
        b->setColour (juce::TextButton::buttonColourId, juce::Colours::transparentBlack);
        b->setColour (juce::TextButton::textColourOffId, ui::text());
    }
    repaint();
}

void NumberField::paint (juce::Graphics& g)
{
    const auto r = getLocalBounds().toFloat().reduced (0.5f);
    g.setColour (ui::cardTint());
    g.fillRoundedRectangle (r, 8.0f);
    g.setColour (ui::line());
    g.drawRoundedRectangle (r, 8.0f, 1.0f);
    g.drawVerticalLine (minus.getRight(), r.getY() + 1.0f, r.getBottom() - 1.0f);
    g.drawVerticalLine (plus.getX(), r.getY() + 1.0f, r.getBottom() - 1.0f);
}

void NumberField::resized()
{
    auto r = getLocalBounds();
    const int bw = juce::jmin (36, r.getWidth() / 4);
    minus.setBounds (r.removeFromLeft (bw));
    plus.setBounds (r.removeFromRight (bw));
    box.setBounds (r.reduced (2, 1));
}

void NumberField::mouseWheelMove (const juce::MouseEvent&, const juce::MouseWheelDetails& wheel)
{
    const float d = wheel.deltaY != 0.0f ? wheel.deltaY : -wheel.deltaX;
    if (d != 0.0f)
        set (current() + (d > 0.0f ? step : -step));
}

void NumberField::set (float v)
{
    const auto& range = param.getNormalisableRange();
    v = range.snapToLegalValue (juce::jlimit (range.start, range.end, v));
    if (std::abs (v - current()) > 1.0e-4f)
        attachment->setValueAsCompleteGesture (v);
    show (v);
}

void NumberField::show (float v)
{
    if (std::abs (v) < 0.05f)
        v = 0.0f;
    box.setText (juce::String (v, decimals).replace ("-", juce::String::fromUTF8 ("\xe2\x88\x92")) + unit, juce::dontSendNotification);
}

//==============================================================================
juce::File ClearXtcEditor::getThemeFile()
{
    return ClearXtcProcessor::getSignalFolder().getChildFile ("LucidField-theme.txt");
}

bool ClearXtcEditor::loadSavedDarkTheme()
{
    const auto f = getThemeFile();
    if (f.existsAsFile())
        return f.loadFileAsString().trim().equalsIgnoreCase ("dark");
    const auto legacyLocal = ClearXtcProcessor::getSignalFolder().getChildFile ("ClearXTC-theme.txt");
    if (legacyLocal.existsAsFile())
        return legacyLocal.loadFileAsString().trim().equalsIgnoreCase ("dark");
    if (juce::SystemStats::getEnvironmentVariable ("CLEARXTC_SIGNAL_DIR", {}).isEmpty()
        && juce::SystemStats::getEnvironmentVariable ("LUCIDFIELD_SIGNAL_DIR", {}).isEmpty())
    {
        const auto legacyGlobal = juce::File::getSpecialLocation (juce::File::commonApplicationDataDirectory)
                                      .getChildFile ("ClearXTC").getChildFile ("ClearXTC-theme.txt");
        if (legacyGlobal.existsAsFile())
            return legacyGlobal.loadFileAsString().trim().equalsIgnoreCase ("dark");
    }
    return false;
}

void ClearXtcEditor::setDarkTheme (bool dark, bool persist)
{
    ui::setDark (dark);
    if (persist)
        ClearXtcProcessor::writeSignalFile (getThemeFile(), dark ? "dark" : "light");
    applyTheme();
}

void ClearXtcEditor::applyTheme()
{
    look.syncTheme();
    const bool dark = ui::isDark();
    ui::plain (lightThemeButton);
    ui::plain (darkThemeButton);
    lightThemeButton.setToggleState (! dark, juce::dontSendNotification);
    darkThemeButton.setToggleState  (dark,   juce::dontSendNotification);

    ui::plain (checkOutButton);
    if (activeHelper == HelperTask::audition)
        ui::primary (auditionButton);
    else
        ui::plain (auditionButton);

    if (hasFileNow) ui::plain (measureButton); else ui::primary (measureButton);
    ui::plain (bannerCloseButton);
    updateCompareButton();
    updateHeadTrackButtons();

    engineSpecLabel.setColour (juce::Label::textColourId, ui::sub());
    view.applyTheme();
    monitorCard.applyTheme();
    if (output != nullptr)
        output->applyTheme();
    measurePanel.applyTheme();
    sendLookAndFeelChange();
    repaint();
}

ClearXtcEditor::ClearXtcEditor (ClearXtcProcessor& p)
    : AudioProcessorEditor (&p), proc (p), monitorCard (p), measurePanel (p)
{
    proc.editorOpened();
    ui::setDark (loadSavedDarkTheme());
    look.syncTheme();
    juce::LookAndFeel::getDefaultLookAndFeel().setDefaultSansSerifTypefaceName ("Malgun Gothic");
    setLookAndFeel (&look);

    addAndMakeVisible (view);
    addAndMakeVisible (monitorCard);

    lightThemeButton.setConnectedEdges (juce::Button::ConnectedOnRight);
    darkThemeButton.setConnectedEdges  (juce::Button::ConnectedOnLeft);
    lightThemeButton.onClick = [this] { setDarkTheme (false); };
    darkThemeButton.onClick  = [this] { setDarkTheme (true); };
    addAndMakeVisible (lightThemeButton);
    addAndMakeVisible (darkThemeButton);

    checkOutButton.setButtonText (K ("출력 점검"));
    checkOutButton.onClick = [this] { runLoopbackVerify(); };
    addAndMakeVisible (checkOutButton);

    auditionButton.setButtonText (K ("좌·우 체감음"));
    auditionButton.onClick = [this] { toggleAudition(); };
    addAndMakeVisible (auditionButton);

    measureButton.setButtonText (K ("귀 측정"));
    measureButton.onClick = [this]
    {
        if (measurePanel.isVisible())
        {
            if (! measurePanel.isBusy())
                measurePanel.setVisible (false);
        }
        else
        {
            monitorCard.stopAim();
            stopAudioHelperThread();
            measurePanel.setVisible (true);
        }
        resized();
    };
    addAndMakeVisible (measureButton);
    measurePanel.onVisibilityChange = [this] { updateOverlayVisibility(); repaint(); };
    measurePanel.onClose = [this] { measurePanel.setVisible (false); resized(); };

    bannerCloseButton.setButtonText (K ("닫기"));
    bannerCloseButton.onClick = [this]
    {
        stopAudioHelperThread();
        showBanner = false;
        bannerCloseButton.setVisible (false);
        resized();
        repaint();
    };
    addChildComponent (bannerCloseButton);

    compareOffState = proc.isCompareOff();
    compareButton.onClick = [this] { setCompareOff (! compareOffState); };
    addAndMakeVisible (compareButton);

    htEnabledUi = proc.isHeadTrackingEnabled();
    trackToggleButton.onClick = [this]
    {
        const bool next = ! htEnabledUi;
        htEnabledUi = next;
        if (! next)
            monitorCard.stopAim();
        proc.setHeadTrackingEnabled (next);
        if (next)
            monitorCard.setTab (1);   // automatically reveal Sweet-Spot Radar when enabled
        updateHeadTrackButtons();
        repaint();
    };
    trackZeroButton.setButtonText (K ("영점"));
    trackZeroButton.onClick = [this]
    {
        if (monitorCard.isZeroOffSeat() && monitorCard.zeroCountdown() == 0) proc.restoreSeatZero();
        else monitorCard.startZeroCountdown();
        updateHeadTrackButtons();
    };
    addAndMakeVisible (trackToggleButton);
    addAndMakeVisible (trackZeroButton);
    monitorCard.beforeAim = [this]
    {
        stopAudioHelperThread();
        showBanner = false;
        bannerCloseButton.setVisible (false);
        resized();
        return targetOutputDevice();
    };

    engineSpecLabel.setFont (ui::font (12.0f));
    engineSpecLabel.setJustificationType (juce::Justification::centredLeft);
    engineSpecLabel.setMinimumHorizontalScale (0.68f);
    engineSpecLabel.setBorderSize ({});
    addAndMakeVisible (engineSpecLabel);
    updateEngineSpec (proc.getMyEarsPositions(), proc.getMyEarsSittings(), proc.getActiveTaps(), 48000.0);

    output = std::make_unique<NumberField> (*p.apvts.getParameter ("output"), " dB", 1, 0.5f);
    addAndMakeVisible (*output);

    addChildComponent (measurePanel);
    applyTheme();
    updateOverlayVisibility();

    setResizable (true, true);
    setResizeLimits (820, 510, 1800, 1120);
    setSize (980, 610);
    startTimerHz (24);
    timerCallback();
}

ClearXtcEditor::~ClearXtcEditor()
{
    stopTimer();
    stopAudioHelperThread();
    if (compareOffState) setCompareOff (false);
    proc.editorClosed();
    setLookAndFeel (nullptr);
}

juce::String ClearXtcEditor::targetOutputDevice() const
{
    const auto e = juce::SystemStats::getEnvironmentVariable ("CLEARXTC_MEASURE_OUT", {});
    if (e.isNotEmpty()) return e;
    const auto cfg = ClearXtcProcessor::getMyEarsFile().getSiblingFile ("config.txt");
    if (! cfg.existsAsFile()) return {};
    juce::String device;
    for (const auto& l : juce::StringArray::fromLines (cfg.loadFileAsString()))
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

void ClearXtcEditor::stopAudioHelperThread()
{
    helperCancel = true;
    if (helperThread.joinable())
        helperThread.join();
    activeHelper = HelperTask::none;
    helperDone = false;
    auditionPhase = -1;
    auditionButton.setButtonText (K ("좌·우 체감음"));
    ui::plain (auditionButton);
    checkOutButton.setEnabled (true);
}

void ClearXtcEditor::toggleAudition()
{
    if (measurePanel.isBusy())
        return;
    if (activeHelper == HelperTask::audition)
    {
        stopAudioHelperThread();
        showBanner = false;
        bannerCloseButton.setVisible (false);
        resized();
        repaint();
        return;
    }
    if (measurePanel.isVisible())
        measurePanel.setVisible (false);
    monitorCard.stopAim();
    stopAudioHelperThread();
    helperCancel = false;
    helperDone = false;
    auditionPhase = 0;
    activeHelper = HelperTask::audition;
    auditionButton.setButtonText (K ("체감음 정지"));
    ui::primary (auditionButton);

    bannerText = K ("◀ 왼쪽 스피커 재생 중 — 아래 [XTC 켜짐 / 꺼짐]을 눌러 공간 확장을 바로 비교해 보세요");
    bannerTone = ui::Tone::accent;
    showBanner = true;
    bannerCloseButton.setVisible (true);
    resized();
    repaint();

    const auto dev = targetOutputDevice().toStdString();
    helperThread = std::thread ([this, dev]
    {
        std::string err;
        const bool ok = xtc::meas::playStereoAudition (dev, &helperCancel,
                                                       [this] (int ph) { auditionPhase = ph; }, err);
        if (! ok && ! helperCancel.load())
        {
            const std::lock_guard<std::mutex> l (bannerLock);
            pendingBannerText = juce::String::fromUTF8 (err.c_str());
            pendingBannerTone = ui::Tone::bad;
        }
        helperDone = true;
    });
}

void ClearXtcEditor::runLoopbackVerify()
{
    if (measurePanel.isBusy())
        return;
    if (measurePanel.isVisible())
        measurePanel.setVisible (false);
    if (activeHelper != HelperTask::none)
        stopAudioHelperThread();
    monitorCard.stopAim();

    helperCancel = false;
    helperDone = false;
    activeHelper = HelperTask::verify;
    checkOutButton.setEnabled (false);
    bannerText = K ("PC 디지털 출력 루프백 점검 중... (약 2초 동안 작은 확인 신호를 측정합니다)");
    bannerTone = ui::Tone::accent;
    showBanner = true;
    bannerCloseButton.setVisible (true);
    resized();
    repaint();

    const auto dev = targetOutputDevice().toStdString();
    helperThread = std::thread ([this, dev]
    {
        xtc::meas::LoopbackReport rep;
        xtc::meas::verifySystemLoopback (dev, rep, &helperCancel);
        {
            const std::lock_guard<std::mutex> l (bannerLock);
            pendingBannerText = juce::String::fromUTF8 (rep.summary.c_str());
            pendingBannerTone = rep.xtcDetected ? ui::Tone::good : (rep.ok ? ui::Tone::warn : ui::Tone::bad);
        }
        helperDone = true;
    });
}

void ClearXtcEditor::updateOverlayVisibility()
{
    const bool mp = measurePanel.isVisible();
    if (mp)
        monitorCard.stopAim();
    view.setVisible (! mp);
    monitorCard.setVisible (! mp);
    compareButton.setVisible (! mp);
    trackToggleButton.setVisible (! mp);
    trackZeroButton.setVisible (! mp);
    engineSpecLabel.setVisible (! mp);
    if (output != nullptr)
        output->setVisible (! mp);
}

void ClearXtcEditor::updateEngineSpec (int positions, int sittings, int taps, double sr)
{
    juce::String spec;
    if (positions <= 0 || taps <= 0)
    {
        spec = K ("측정 파일 대기 중 · 순수 지연 통과");
    }
    else
    {
        if (positions >= 7)
            spec << K ("7구역 다점 · ");
        if (sittings > 1)
            spec << K ("측정 ") << sittings << K ("회 합침 · ");
        const double useSr = sr >= 8000.0 ? sr : 48000.0;
        const int tailMs = (int) std::lround (1000.0 * (double) taps / useSr);
        if (tailMs >= 40)
            spec << K ("좌·우 2×2 · ") << tailMs << K (" ms 방 반사·정재파 제어 (") << taps << K ("탭)");
        else
            spec << K ("내 귀 실측 크로스토크 제어 (") << taps << K ("탭)");
    }
    engineSpecLabel.setText (spec, juce::dontSendNotification);
}

void ClearXtcEditor::setCompareOff (bool off)
{
    compareOffState = off;
    engineFollowed = false;
    compareSwitchedAt = juce::Time::currentTimeMillis();
    proc.setCompareOff (off);
    compareFlagWritten = 0;
    if (off)
    {
        renewCompareFlag();
    }
    else
    {
        ClearXtcProcessor::writeSignalFile (ClearXtcProcessor::getCompareFlagFile(), "0");
        ClearXtcProcessor::getCompareFlagFile().deleteFile();
    }
    updateCompareButton();
    repaint();
}

void ClearXtcEditor::renewCompareFlag()
{
    const auto now = juce::Time::currentTimeMillis();
    if (ClearXtcProcessor::writeSignalFile (ClearXtcProcessor::getCompareFlagFile(), juce::String (now + 8000)))
        compareFlagWritten = now;
    else
        compareFlagWritten = now - 1500;
}

void ClearXtcEditor::updateCompareButton()
{
    const bool off = compareOffState || ! hasFileNow;
    compareButton.setButtonText (off ? K ("XTC 꺼짐") : K ("XTC 켜짐"));
    compareButton.setEnabled (hasFileNow || compareOffState);
    if (off)
        ui::tinted (compareButton, ui::warnSoft(), ui::warn());
    else
        ui::primary (compareButton);
}

void ClearXtcEditor::updateHeadTrackButtons()
{
    if (htEnabledUi)
    {
        trackToggleButton.setButtonText (htLockedUi ? K ("트래킹 추적중") : K ("트래킹 켜짐"));
        ui::tinted (trackToggleButton, htLockedUi ? ui::tealSoft() : ui::accentSoft(), htLockedUi ? ui::teal() : ui::accent());
    }
    else
    {
        trackToggleButton.setButtonText (K ("트래킹 꺼짐"));
        ui::plain (trackToggleButton);
    }
    trackZeroButton.setEnabled (htEnabledUi);
    // Pressed away from the measured seat, the same button puts the zero back
    const int left = monitorCard.zeroCountdown();
    trackZeroButton.setButtonText (left > 0 ? K ("정면 ") + juce::String (left) : monitorCard.isZeroOffSeat() ? K ("되돌림") : K ("영점"));
    if (left > 0)
        ui::primary (trackZeroButton);
    else if (monitorCard.isZeroOffSeat())
        ui::tinted (trackZeroButton, ui::warnSoft(), ui::warn());
    else
        ui::plain (trackZeroButton);
}

void ClearXtcEditor::timerCallback()
{
    if (activeHelper == HelperTask::audition && ! helperDone.load())
    {
        const int ph = auditionPhase.load();
        const juce::String want = ph == 0 ? K ("◀ 왼쪽 스피커 재생 중 — [XTC 켜짐 / 꺼짐]으로 음장 확장을 비교해 보세요")
                                : ph == 1 ? K ("● 가운데(센터) 재생 중 — 켜고 꺼도 보컬·센터 음색은 완전히 같습니다")
                                          : K ("▶ 오른쪽 스피커 재생 중 — [XTC 켜짐 / 꺼짐]으로 음장 확장을 비교해 보세요");
        if (want != bannerText) { bannerText = want; repaint (bannerArea); }
    }
    if (helperDone.load())
    {
        const auto finishedKind = activeHelper;
        stopAudioHelperThread();
        if (finishedKind == HelperTask::verify)
        {
            const std::lock_guard<std::mutex> l (bannerLock);
            if (pendingBannerText.isNotEmpty())
            {
                bannerText = pendingBannerText;
                bannerTone = pendingBannerTone;
                pendingBannerText.clear();
                showBanner = true;
                bannerCloseButton.setVisible (true);
            }
        }
        else if (finishedKind == HelperTask::audition)
        {
            const std::lock_guard<std::mutex> l (bannerLock);
            if (pendingBannerText.isNotEmpty())
            {
                bannerText = pendingBannerText;
                bannerTone = pendingBannerTone;
                pendingBannerText.clear();
                showBanner = true;
                bannerCloseButton.setVisible (true);
            }
            else
            {
                showBanner = false;
                bannerCloseButton.setVisible (false);
            }
        }
        resized();
        repaint();
    }

    if (compareOffState)
    {
        const auto now = juce::Time::currentTimeMillis();
        if (now - compareFlagWritten > 2000)
            renewCompareFlag();
        if (! engineFollowed && now - lastStatusRead > 250)
        {
            lastStatusRead = now;
            juce::StringPairArray kv;
            for (auto& line : juce::StringArray::fromLines (ClearXtcProcessor::getEngineStatusFile().loadFileAsString()))
                kv.set (line.upToFirstOccurrenceOf ("=", false, false).trim(), line.fromFirstOccurrenceOf ("=", false, false).trim());
            engineFollowed = kv["compare_off"] == "1" && kv["host"].isNotEmpty()
                          && kv["time"].getLargeIntValue() >= compareSwitchedAt - 50;
        }
    }
    else if (compareSwitchedAt > 0 && (juce::Time::currentTimeMillis() - compareSwitchedAt) < 3000)
    {
        const auto f = ClearXtcProcessor::getCompareFlagFile();
        if (f.existsAsFile())
            f.deleteFile();
    }

    const bool measBusy = measurePanel.isBusy();
    checkOutButton.setEnabled (! measBusy && activeHelper != HelperTask::verify);
    auditionButton.setEnabled (! measBusy);

    bool fromExternalEngine = false;
    const auto tel = proc.getLiveTelemetry (fromExternalEngine);
    if (compareOffState && fromExternalEngine && (tel.flags & xtc::bridge::kFlagCompareOff) != 0)
        engineFollowed = true;

    xtc::ht::ControlBlock htCtrl {};
    xtc::ht::PoseBlock htPose {};
    proc.getHeadTrackState (htCtrl, htPose);
    const int64_t nowEpoch = xtc::ht::nowEpochMs();
    const bool newHtOn     = (htCtrl.enabled != 0) || ((tel.flags & xtc::bridge::kFlagHeadTrackOn) != 0);
    const bool newHtLocked = (htCtrl.enabled != 0 && htPose.status == xtc::ht::kStatusTracking && (nowEpoch - htPose.frameMs) < 700)
                          || ((tel.flags & xtc::bridge::kFlagHeadTrackLocked) != 0);
    if (newHtOn != htEnabledUi || newHtLocked != htLockedUi)
    {
        htEnabledUi = newHtOn;
        htLockedUi  = newHtLocked;
        updateHeadTrackButtons();
    }

    const bool zeroWasOff = monitorCard.isZeroOffSeat();
    monitorCard.update (tel, fromExternalEngine, compareOffState, htCtrl, htPose);
    if (monitorCard.isZeroOffSeat() != zeroWasOff || monitorCard.zeroCountdown() != zeroShown)
    {
        zeroShown = monitorCard.zeroCountdown();
        updateHeadTrackButtons();
    }

    const int positions = proc.getMyEarsPositions();
    const int sittings  = proc.getMyEarsSittings();
    const int taps      = proc.getActiveTaps();
    const bool hasFile  = positions > 0;
    if (positions != lastMyEars)
    {
        lastMyEars = positions;
        view.setHasFile (hasFile);
        hasFileNow = hasFile;
        updateCompareButton();
        if (hasFile) ui::plain (measureButton); else ui::primary (measureButton);
        measureButton.repaint();
    }

    const bool engineReadErr  = (tel.flags & xtc::bridge::kFlagFileReadError) != 0;
    const bool engineInactive = (tel.flags & (xtc::bridge::kFlagEngineNotRunning | xtc::bridge::kFlagHostBypassed)) != 0;
    if (fromExternalEngine && ! engineInactive && tel.sampleRate >= 8000)
        proc.syncDisplaySampleRate ((double) tel.sampleRate);

    const int v = proc.getCurveVersion();
    if (v != lastVersion)
    {
        lastVersion = v;
        auto c = proc.getCurves();
        sampleRate = c.sampleRate;
        perEar = ! c.spkDR.empty();
        view.setCurves (std::move (c));
    }

    const int specPos  = (fromExternalEngine && ! engineInactive) ? (int) tel.earsPositions : positions;
    const int specSits = (fromExternalEngine && ! engineInactive && tel.sittingsMerged > 0) ? (int) tel.sittingsMerged : sittings;
    const int specTaps = (fromExternalEngine && ! engineInactive) ? (int) tel.activeTaps : taps;
    const double specSr = (fromExternalEngine && tel.sampleRate > 0) ? (double) tel.sampleRate : (sampleRate > 0.0 ? sampleRate : 48000.0);
    const int specSrInt = (int) std::lround (specSr);
    if (specPos != lastSpecPos || specSits != lastSittings || specTaps != lastTaps || specSrInt != lastSpecSr)
    {
        lastSpecPos  = specPos;
        lastSittings = specSits;
        lastTaps     = specTaps;
        lastSpecSr   = specSrInt;
        updateEngineSpec (specPos, specSits, specTaps, specSr);
    }

    const bool engineHasEars = fromExternalEngine ? (tel.earsPositions > 0) : hasFile;
    const bool measuring     = proc.isMeasureBypassed() || (tel.flags & xtc::bridge::kFlagMeasuring) != 0;
    const bool audioActive   = tel.lastAudioMs > 0 && (juce::Time::currentTimeMillis() - tel.lastAudioMs) <= 450;

    if (engineInactive != engineInactiveNow || measuring != measuringNow)
    {
        engineInactiveNow = engineInactive;
        measuringNow = measuring;
        repaint (dockCardArea);
    }

    juce::String newStatus;
    ui::Tone newTone = ui::Tone::good;
    if (measuring)
    {
        newStatus = K ("측정 진행 중");
        newTone = ui::Tone::warn;
    }
    else if (engineReadErr)
    {
        newStatus = K ("측정 파일 읽기 오류");
        newTone = ui::Tone::bad;
    }
    else if (engineInactive)
    {
        newStatus = K ("엔진 비활성 · 전원 확인");
        newTone = ui::Tone::warn;
    }
    else if (! engineHasEars)
    {
        newStatus = K ("측정 파일 필요");
        newTone = ui::Tone::warn;
    }
    else if (compareOffState || (tel.flags & xtc::bridge::kFlagCompareOff) != 0)
    {
        newStatus = (fromExternalEngine && engineFollowed) ? K ("비교 꺼짐 · 엔진 반영됨") : K ("비교 꺼짐");
        newTone = ui::Tone::warn;
    }
    else if ((tel.flags & xtc::bridge::kFlagCandidateAbOn) != 0)
    {
        newStatus = K ("새 측정 미리듣기 중");
        newTone = ui::Tone::accent;
    }
    else if (fromExternalEngine && ! audioActive)
    {
        newStatus = K ("엔진 연결됨 · 대기 중");
        newTone = ui::Tone::good;
    }
    else
    {
        newStatus = fromExternalEngine ? K ("엔진 작동 중") : K ("XTC 작동 중");
        newTone = ui::Tone::good;
    }

    const double sr = tel.sampleRate > 0 ? (double) tel.sampleRate : sampleRate;
    const int lat = tel.latencySamples > 0 ? (int) tel.latencySamples : proc.getLatencySamples();
    juce::String newInfo;
    if (sr > 0.0)
        newInfo << (std::abs (std::fmod (sr, 1000.0)) < 1.0 ? juce::String ((int) std::lround (sr / 1000.0)) : juce::String (sr / 1000.0, 1))
                << " kHz · " << K ("지연 ") << juce::String (1000.0 * (double) lat / sr, 1) << " ms";
    const int sits = fromExternalEngine && tel.sittingsMerged > 0 ? (int) tel.sittingsMerged : proc.getMyEarsSittings();
    if (sits > 0)
        newInfo << K (" · 측정 ") << sits << K ("회");
    if (htEnabledUi)
        newInfo << (htLockedUi ? K (" · 트래킹 활성") : K (" · 웹캠 대기"));
    else if (hasFile && ! perEar)
        newInfo << K (" · 구형 대칭 파일");

    if (newStatus != status || newInfo != info || newTone != statusTone)
    {
        status = newStatus;
        info = newInfo;
        statusTone = newTone;
        repaint (topArea);
    }
}

void ClearXtcEditor::paint (juce::Graphics& g)
{
    g.fillAll (ui::bg());

    auto top = topArea.toFloat();
    g.setColour (ui::text());
    g.setFont (ui::font (20.5f, true));
    g.drawText ("LucidField", top.removeFromLeft (112.0f), juce::Justification::centredLeft);

    const auto sf = ui::font (12.4f, true);
    const float pw = textWidth (sf, status) + 30.0f;
    const auto pill = top.removeFromLeft (pw).withSizeKeepingCentre (pw, 26.0f);
    g.setColour (ui::bgOf (statusTone));
    g.fillRoundedRectangle (pill, 13.0f);
    g.setColour (ui::fgOf (statusTone));
    g.fillEllipse (pill.getX() + 10.0f, pill.getCentreY() - 3.5f, 7.0f, 7.0f);
    g.setFont (sf);
    g.drawText (status, pill.withTrimmedLeft (21.5f), juce::Justification::centredLeft);

    top.removeFromLeft (8.0f);
    g.setColour (ui::sub());
    g.setFont (ui::font (12.0f));
    g.drawText (info, top, juce::Justification::centredLeft, true);

    if (showBanner && ! bannerArea.isEmpty())
    {
        const auto br = bannerArea.toFloat();
        const auto bCol = ui::fgOf (bannerTone);
        const auto bBg  = ui::bgOf (bannerTone);
        g.setColour (bBg);
        g.fillRoundedRectangle (br, 8.0f);
        g.setColour (bCol.withAlpha (0.35f));
        g.drawRoundedRectangle (br, 8.0f, 1.0f);
        g.setColour (bCol);
        g.setFont (ui::font (12.4f, true));
        g.drawText (bannerText, br.withTrimmedLeft (14.0f).withTrimmedRight (68.0f), juce::Justification::centredLeft, true);
    }

    if (! measurePanel.isVisible() && ! dockCardArea.isEmpty())
    {
        const auto dc = dockCardArea.toFloat().reduced (0.5f);
        g.setColour (ui::card());
        g.fillRoundedRectangle (dc, 12.0f);
        g.setColour (ui::line());
        g.drawRoundedRectangle (dc, 12.0f, 1.0f);

        g.setColour (ui::sub());
        g.setFont (ui::font (11.8f, true));
        g.drawText (K ("동일 음량 비교"), xtcArea.withHeight (18), juce::Justification::centredLeft);
        g.drawText (K ("헤드트래킹"),     trackArea.withHeight (18), juce::Justification::centredLeft);
        g.drawText (K ("적용 엔진"),      engineArea.withHeight (18), juce::Justification::centredLeft);
        g.drawText (K ("출력 음량"),      outputArea.withHeight (18), juce::Justification::centredLeft);

        if (! engineBoxArea.isEmpty())
        {
            const auto eb = engineBoxArea.toFloat().reduced (0.5f);
            g.setColour (ui::cardTint());
            g.fillRoundedRectangle (eb, 8.0f);
            g.setColour (ui::line());
            g.drawRoundedRectangle (eb, 8.0f, 1.0f);

            const bool engOn = hasFileNow && ! compareOffState && ! engineInactiveNow && ! measuringNow;
            g.setColour (engOn ? ui::teal() : ui::muted());
            g.fillEllipse (eb.getX() + 10.5f, eb.getCentreY() - 3.5f, 7.0f, 7.0f);

            const auto nf = ui::font (12.6f, true);
            const auto nm = K (kEngineName);
            const float nw = textWidth (nf, nm);
            g.setColour (ui::text());
            g.setFont (nf);
            g.drawText (nm, juce::Rectangle<float> (eb.getX() + 21.5f, eb.getY(), nw + 4.0f, eb.getHeight()),
                        juce::Justification::centredLeft);

            const float divX = eb.getX() + 21.5f + nw + 9.5f;
            g.setColour (ui::line());
            g.drawVerticalLine ((int) std::lround (divX), eb.getY() + 8.0f, eb.getBottom() - 8.0f);
        }
    }
}

void ClearXtcEditor::resized()
{
    auto area = getLocalBounds().reduced (18, 14);
    auto top = area.removeFromTop (36);
    measureButton.setBounds (top.removeFromRight (80).withSizeKeepingCentre (80, 32));
    top.removeFromRight (6);
    auditionButton.setBounds (top.removeFromRight (104).withSizeKeepingCentre (104, 32));
    top.removeFromRight (6);
    checkOutButton.setBounds (top.removeFromRight (84).withSizeKeepingCentre (84, 32));
    top.removeFromRight (8);
    auto themeSeg = top.removeFromRight (108).withSizeKeepingCentre (108, 32);
    lightThemeButton.setBounds (themeSeg.removeFromLeft (57));
    darkThemeButton.setBounds  (themeSeg);
    top.removeFromRight (8);
    topArea = top;

    area.removeFromTop (10);

    if (showBanner)
    {
        bannerArea = area.removeFromTop (32);
        bannerCloseButton.setBounds (bannerArea.getRight() - 58, bannerArea.getY() + 4, 52, 24);
        area.removeFromTop (10);
    }
    else
    {
        bannerArea = {};
    }

    const auto fullBelowTop = area;
    measurePanel.setBounds (fullBelowTop);

    dockCardArea = area.removeFromBottom (82);
    area.removeFromBottom (12);

    // Split workspace: Left Acoustic Graph (65%) + Right Live Engine & Head-Tracking Card (35%)
    const int rightW = juce::jlimit (282, 376, (int) std::lround (area.getWidth() * 0.35f));
    auto rightArea = area.removeFromRight (rightW);
    area.removeFromRight (12);
    view.setBounds (area);
    monitorCard.setBounds (rightArea);

    auto dock = dockCardArea.reduced (14, 10);
    xtcArea = dock.removeFromLeft (118);
    dock.removeFromLeft (10);
    trackArea = dock.removeFromLeft (168);
    dock.removeFromLeft (10);
    outputArea = dock.removeFromRight (152);
    dock.removeFromRight (10);
    engineArea = dock;
    engineBoxArea = engineArea.withTrimmedTop (22).withHeight (38);

    const float nw = textWidth (ui::font (12.6f, true), K (kEngineName));
    const int specLeft = (int) std::lround (21.5f + nw + 17.5f);

    compareButton.setBounds (xtcArea.withTrimmedTop (22).withHeight (38));
    auto trRow = trackArea.withTrimmedTop (22).withHeight (38);
    trackZeroButton.setBounds (trRow.removeFromRight (52));
    trRow.removeFromRight (4);
    trackToggleButton.setBounds (trRow);

    engineSpecLabel.setBounds (engineBoxArea.withTrimmedLeft (specLeft).withTrimmedRight (8));
    output->setBounds (outputArea.withTrimmedTop (22).withHeight (38));
    updateOverlayVisibility();
}
