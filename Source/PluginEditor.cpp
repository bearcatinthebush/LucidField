#include "PluginEditor.h"

using ui::K;
using ui::Kind;
using ui::Weight;

namespace
{
constexpr int kEdge    = 32;      // from the window's sides to the text
constexpr int kTop     = 72;      // where both columns begin
constexpr int kHeader  = 30;      // the middle of the header's line
constexpr int kFooter  = 80;      // the strip with the switches
constexpr int kGap     = 48;      // between the columns
constexpr int kDotRoom = 14;      // a warning's dot stands left of the text

juce::String frequency (float hz)
{
    return hz < 1000.0f ? juce::String ((int) std::lround (hz)) + " Hz" : juce::String (hz / 1000.0f, hz < 9950.0f ? 1 : 0) + " kHz";
}
} // namespace

//==============================================================================
ResponseView::ResponseView()
{
    separationTab.setButtonText (K ("분리도"));
    filterTab.setButtonText (K ("필터"));
    separationTab.onClick = [this] { setTab (0); };
    filterTab.onClick     = [this] { setTab (1); };
    ui::style (separationTab, Kind::tab);
    ui::style (filterTab, Kind::tab);

    detailButton.getProperties().set ("px", 11.5);
    detailButton.getProperties().set ("subdued", true);
    ui::style (detailButton, Kind::text);
    detailButton.onClick = [this] { setDetail (! detail); };

    measureButton.setButtonText (K ("귀 재기 시작"));
    ui::style (measureButton, Kind::filled);
    measureButton.onClick = [this] { if (onMeasure) onMeasure(); };

    for (auto* b : { &separationTab, &filterTab, &detailButton, &measureButton })
        addChildComponent (*b);
    measureButton.setVisible (true);
    setTab (0);
}

void ResponseView::setTab (int t)
{
    tab = juce::jlimit (0, 1, t);
    pointed = -1;
    separationTab.setToggleState (tab == 0, juce::dontSendNotification);
    filterTab.setToggleState (tab == 1, juce::dontSendNotification);
    detailButton.setVisible (hasFile && tab == 0);
    detailButton.setButtonText (detail ? K ("간단히") : K ("상세"));
    fitRange();
    resized();
    repaint();
}

void ResponseView::setDetail (bool on)
{
    detail = on;
    setTab (tab);
}

void ResponseView::setHasFile (bool b)
{
    if (b == hasFile) return;
    hasFile = b;
    separationTab.setVisible (b);
    filterTab.setVisible (b);
    measureButton.setVisible (! b);
    setTab (tab);
}

void ResponseView::setCurves (ClearXtcProcessor::Curves c)
{
    curves = std::move (c);
    pointed = -1;
    const float edges[] = { 125.0f, 400.0f, 1600.0f, 3500.0f };
    for (int b = 0; b < 3; ++b)
    {
        std::vector<float> v;
        for (size_t i = 0; i < curves.f.size() && i < curves.sep.size(); ++i)
            if (curves.f[i] >= edges[b] && curves.f[i] < edges[b + 1])
                v.push_back (curves.sep[i]);
        band[b] = 0.0f;
        if (v.empty()) continue;
        const auto mid = v.begin() + (ptrdiff_t) (v.size() / 2);
        std::nth_element (v.begin(), mid, v.end());
        band[b] = (v.size() & 1u) != 0u ? *mid : 0.5f * (*std::max_element (v.begin(), mid) + *mid);
    }

    // How far the filter may go: 6 dB either way, 12 dB between 100 and 300 Hz, nothing above 6 kHz
    limitHigh.clear();
    limitLow.clear();
    for (const float f : curves.f)
    {
        auto ramp = [f] (float a, float b) { return juce::jlimit (0.0f, 1.0f, std::log (juce::jmax (f, 1.0f) / a) / std::log (b / a)); };
        float e = 6.0f + 6.0f * juce::jmin (ramp (50.0f, 100.0f), 1.0f - ramp (300.0f, 600.0f));
        e *= 0.5f * (1.0f + std::cos (juce::MathConstants<float>::pi * ramp (3500.0f, 6000.0f)));
        limitHigh.push_back (e);
        limitLow.push_back (-e);
    }
    fitRange();
    repaint();
}

void ResponseView::fitRange()
{
    topDb    = tab == 1 ? 15.0f : detail ? 10.0f : 6.0f;
    bottomDb = tab == 1 ? -15.0f : -30.0f;
    if (tab == 1) return;
    float low = 0.0f, high = 0.0f;
    for (const auto& l : linesShown())
        for (const float v : *l.v)
            if (std::isfinite (v)) { low = juce::jmin (low, v); high = juce::jmax (high, v); }
    while (low < bottomDb - 0.5f && bottomDb > -60.0f) bottomDb -= 10.0f;
    while (high > topDb + 0.5f && topDb < 30.0f) topDb += 5.0f;
}

std::vector<ResponseView::Line> ResponseView::linesShown() const
{
    if (tab == 1)
    {
        const bool both = curves.spkDR.empty();
        std::vector<Line> l { { both ? K ("두 스피커") : K ("왼쪽 스피커"), &curves.spkD, ui::ink(), 2.0f, false } };
        if (! both) l.push_back ({ K ("오른쪽 스피커"), &curves.spkDR, ui::accent(), 2.0f, false });
        l.push_back ({ K ("한도"), &limitHigh, ui::sub(), 1.2f, true });
        return l;
    }
    std::vector<Line> l { { K ("켬"), &curves.sep, ui::ink(), 2.0f, false }, { K ("끔"), &curves.ref, ui::off(), 1.5f, false } };
    if (detail)
    {
        l.push_back ({ K ("나쁜 자세"), &curves.sepWorst, ui::sub(), 1.0f, false });
        l.push_back ({ K ("옆 소리"), &curves.match, ui::accent(), 1.5f, false });
    }
    return l;
}

juce::Rectangle<float> ResponseView::plotArea() const
{
    return { (float) ui::kReach + 26.0f, 102.0f, (float) getWidth() - 2.0f * (float) ui::kReach - 26.0f, (float) getHeight() - 124.0f };
}

float ResponseView::xOf (float hz) const
{
    const auto p = plotArea();
    return p.getX() + p.getWidth() * std::log10 (juce::jlimit (20.0f, 20000.0f, hz) / 20.0f) / 3.0f;
}

float ResponseView::yOf (float db) const
{
    const auto p = plotArea();
    return p.getY() + (topDb - juce::jlimit (bottomDb - 3.0f, topDb + 3.0f, db)) / (topDb - bottomDb) * p.getHeight();
}

void ResponseView::resized()
{
    const int right = getWidth() - ui::kReach;
    const int left  = ui::placeWords (separationTab, ui::placeWords (filterTab, right, 19, true) - 20, 19, true);
    column = juce::jmin (132, (left - 24 - ui::kReach) / 3);
    ui::placeWords (detailButton, right, 82, true);
    measureButton.setBounds (ui::kReach, 152, 132, 36);
}

void ResponseView::mouseMove (const juce::MouseEvent& e)
{
    int now = -1;
    if (hasFile && curves.f.size() > 1 && plotArea().expanded (4.0f).contains (e.position))
    {
        const float hz = 20.0f * std::pow (1000.0f, (e.position.x - plotArea().getX()) / plotArea().getWidth());
        now = (int) (std::lower_bound (curves.f.begin(), curves.f.end(), hz) - curves.f.begin());
        now = juce::jlimit (0, (int) curves.f.size() - 1, now);
    }
    if (now != pointed)
    {
        pointed = now;
        repaint();
    }
}

void ResponseView::mouseExit (const juce::MouseEvent&)
{
    pointed = -1;
    repaint();
}

juce::String ResponseView::getTooltip()
{
    const auto at = getMouseXYRelative();
    if (! hasFile || at.y > 94) return {};
    if (at.y > 68)
        return tab == 1 ? K ("옆에서 나는 소리에만 거는 필터예요. 가운데 소리는 두 스피커에서 그대로 나와요.")
             : detail   ? K ("나쁜 자세는 잰 자세 가운데 가장 많이 새는 자세예요. 옆 소리는 한쪽에서 난 소리가 가운데 소리에 견줘 얼마나 크게 들리는지예요.") : juce::String();
    const char* range[] = { "125–400 Hz", "400–1600 Hz", "1.6–3.5 kHz" };
    const int b = (at.x - ui::kReach) / juce::jmax (1, column);
    if (at.x < ui::kReach || b > 2) return {};
    return K ("한쪽 스피커의 소리가 반대쪽 귀에 얼마나 작게 들리는지예요. 귀를 잰 값으로 계산했고, ") + K (range[b]) + K ("의 가운데값이에요.");
}

void ResponseView::paint (juce::Graphics& g)
{
    const float x0 = (float) ui::kReach, x1 = (float) (getWidth() - ui::kReach);
    if (! hasFile)
    {
        ui::say (g, ui::font (24.0f), ui::ink(), K ("먼저 귀를 재 주세요"), x0, 82.0f);
        ui::sayBlock (g, 13.0f, ui::sub(), K ("귀에 끼우는 마이크로 2분쯤 재면 그 값으로 소리를 맞춰요."), { x0, 102.0f, x1 - x0, 40.0f });
        return;
    }

    const char* names[] = { "저음", "중음", "중고음" };
    for (int b = 0; b < 3; ++b)
    {
        const float x = x0 + (float) (b * column);
        ui::say (g, ui::font (12.0f), ui::sub(), K (names[b]), x, 23.0f);
        if (curves.sep.empty()) continue;                      // the filter is still being computed
        const float w = ui::say (g, ui::font (30.0f, Weight::light).withExtraKerningFactor (-0.025f), ui::ink(), ui::number (band[b], 1), x, 59.0f);
        ui::say (g, ui::font (12.5f), ui::sub(), "dB", x + w + 4.0f, 59.0f);
    }

    // What the lines are. Under the mouse also what they are worth there
    const auto shown = linesShown();
    const auto tiny = ui::font (11.5f);
    const bool pointing = pointed >= 0 && pointed < (int) curves.f.size();
    const float y = 86.0f, legendRight = detailButton.isVisible() ? (float) (detailButton.getX() + ui::kReach) - 18.0f : x1;
    const float value = pointing ? 33.0f : 0.0f;
    float need = 0.0f;
    for (const auto& l : shown) need += 22.0f + ui::textWidth (tiny, l.name) + value + 16.0f;
    const bool tight = need - 16.0f > legendRight - x0;
    float x = legendRight;
    for (size_t k = shown.size(); k-- > 0;)
    {
        const auto& l = shown[k];
        if (pointing && pointed < (int) l.v->size())
            ui::say (g, tiny, ui::ink(), ui::number ((*l.v)[(size_t) pointed], 1), x, y, 1.0f);
        x -= value;
        x -= ui::say (g, tiny, ui::sub(), l.name, x, y, 1.0f) + 6.0f;
        const float mark = tight ? 10.0f : 16.0f;
        g.setColour (l.colour);
        if (l.dashed)
            for (float d = 0.0f; d < mark; d += 6.0f) g.fillRect (x - mark + d, y - 4.0f - 0.5f * l.width, juce::jmin (4.0f, mark - d), l.width);
        else
            g.fillRect (x - mark, y - 4.0f - 0.5f * l.width, mark, l.width);
        x -= mark + (tight ? 10.0f : 16.0f);
    }
    const auto caption = pointing ? frequency (curves.f[(size_t) pointed]) : tab == 1 ? K ("옆 소리에 거는 필터, 가운데 소리는 그대로예요") : K ("반대쪽 귀로 새는 소리, 낮을수록 좋아요");
    if (ui::textWidth (tiny, caption) < x - x0)
        ui::say (g, tiny, pointing ? ui::ink() : ui::sub(), caption, x0, y);

    const auto plot = plotArea();
    if (plot.getWidth() < 40.0f || plot.getHeight() < 40.0f)
        return;
    const auto axis = ui::font (10.5f);
    for (float d = tab == 1 ? 12.0f : 10.0f * std::floor (topDb / 10.0f); d >= bottomDb; d -= tab == 1 ? 6.0f : 10.0f)
    {
        const int line = (int) yOf (d);
        g.setColour (std::abs (d) < 0.1f ? ui::off() : ui::grid());
        g.fillRect (plot.getX(), (float) line, plot.getWidth(), 1.0f);
        ui::say (g, axis, ui::mute(), ui::number (d, 0), plot.getX() - 10.0f, (float) line + 4.3f, 1.0f);
    }
    const float hz[] = { 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 };
    const char* hzText[] = { "20", "50", "100", "200", "500", "1k", "2k", "5k", "10k", "20k Hz" };
    float limit = 1.0e6f;
    for (const int i : { 9, 0, 8, 7, 6, 5, 4, 3, 2, 1 })       // from the right; one without room is left out
    {
        const float wide = ui::textWidth (axis, hzText[i]), at = i == 0 ? 0.0f : i == 9 ? 1.0f : 0.5f, from = xOf (hz[i]) - at * wide;
        if (i != 0 && (from + wide > limit - 6.0f || (i != 9 && from < plot.getX() + ui::textWidth (axis, "20") + 6.0f))) continue;
        ui::say (g, axis, ui::mute(), hzText[i], xOf (hz[i]), plot.getBottom() + 18.0f, at);
        if (i != 0) limit = from;
    }

    if (curves.sep.empty())
    {
        ui::say (g, ui::font (12.5f), ui::sub(), K ("필터를 계산하고 있어요"), plot.getCentreX(), plot.getCentreY(), 0.5f);
        return;
    }
    auto pathOf = [&] (const std::vector<float>& v)
    {
        juce::Path p;
        for (size_t i = 0; i < v.size() && i < curves.f.size(); ++i)
        {
            const juce::Point<float> at (xOf (curves.f[i]), yOf (v[i]));
            if (i == 0) p.startNewSubPath (at); else p.lineTo (at);
        }
        return p;
    };
    auto draw = [&] (const std::vector<float>& v, const Line& l)
    {
        if (v.empty() || v.size() != curves.f.size()) return;
        const juce::PathStrokeType stroke (l.width, juce::PathStrokeType::curved, juce::PathStrokeType::rounded);
        g.setColour (l.colour);
        if (! l.dashed) { g.strokePath (pathOf (v), stroke); return; }
        const float dashes[] = { 4.0f, 4.0f };
        juce::Path d;
        juce::PathStrokeType (l.width).createDashedStroke (d, pathOf (v), dashes, 2);
        g.fillPath (d);
    };
    {
        juce::Graphics::ScopedSaveState state (g);
        g.reduceClipRegion (plot.expanded (0.0f, 1.0f).getSmallestIntegerContainer());
        if (tab == 0 && ! curves.sep.empty() && curves.sep.size() == curves.f.size() && curves.ref.size() == curves.f.size())
        {
            auto between = pathOf (curves.sep);
            for (size_t i = curves.ref.size(); i-- > 0;)
                between.lineTo (xOf (curves.f[i]), yOf (curves.ref[i]));
            between.closeSubPath();
            g.setColour (ui::wash());
            g.fillPath (between);
        }
        for (size_t k = shown.size(); k-- > 0;)            // the first one last: on top
            draw (*shown[k].v, shown[k]);
        if (tab == 1)
            draw (limitLow, shown.back());
        if (pointing)
        {
            const float px = xOf (curves.f[(size_t) pointed]);
            g.setColour (ui::mute());
            g.fillRect (px - 0.5f, plot.getY(), 1.0f, plot.getHeight());
            for (size_t k = shown.size(); k-- > 0;)
                if (! shown[k].dashed && pointed < (int) shown[k].v->size())
                {
                    const float py = yOf ((*shown[k].v)[(size_t) pointed]);
                    g.setColour (ui::bg());
                    g.fillEllipse (px - 5.0f, py - 5.0f, 10.0f, 10.0f);
                    g.setColour (shown[k].colour);
                    g.fillEllipse (px - 3.5f, py - 3.5f, 7.0f, 7.0f);
                }
        }
    }
}

//==============================================================================
SidePanel::SidePanel (ClearXtcProcessor& processor)
    : proc (processor), aimPanel (processor)
{
    const char* names[] = { "위치", "신호 모니터", "카메라" };
    for (int i = 0; i < 3; ++i)
    {
        tabs[i].setButtonText (K (names[i]));
        ui::style (tabs[i], Kind::tab);
        tabs[i].onClick = [this, i] { setTab ((Tab) i); };
        addAndMakeVisible (tabs[i]);
    }

    checkButton.setButtonText (K ("출력 점검"));
    checkButton.onClick = [this] { if (onCheckOutput) onCheckOutput(); };

    // While the zero lies away from the measured seat the two buttons offer the two ways out (updateChildren)
    zeroButton.onClick = [this]
    {
        if (seat.off && zeroCountdown() == 0) proc.restoreSeatZero();
        else startZeroCountdown();
    };
    aimButton.onClick = [this]
    {
        if (seat.off || (zeroIsSeat && zeroCountdown() > 0)) startZeroCountdown (true);
        else startAim();
    };
    aimPanel.onClose = [this] { updateChildren(); repaint(); };
    aimPanel.onAgain = [this] { startAim(); };

    cameraCombo.setTextWhenNothingSelected (K ("자동"));
    cameraCombo.onChange = [this]
    {
        if (fillingCombo) return;
        const int id = cameraCombo.getSelectedId();
        if (id <= 1)
            proc.setHeadTrackPreferredCamera ({});
        else if (id - 2 < cameras.size())
            proc.setHeadTrackPreferredCamera (cameras[id - 2]);
    };
    mirrorSwitch.onClick = [this] { proc.setHeadTrackMirrorX (ctrl.mirrorX == 0); };
    guardOn = proc.isPhaseGuardEnabled();
    guardSwitch.onClick = [this]
    {
        guardOn = ! guardOn;
        guardSwitchedAt = juce::Time::currentTimeMillis();
        proc.setPhaseGuardEnabled (guardOn, true);
        updateChildren();
        repaint();
    };

    for (juce::Component* c : { (juce::Component*) &checkButton, (juce::Component*) &zeroButton, (juce::Component*) &aimButton, (juce::Component*) &cameraCombo,
                                (juce::Component*) &mirrorSwitch, (juce::Component*) &guardSwitch, (juce::Component*) &aimPanel })
        addChildComponent (c);
    setTab (Tab::position);
}

void SidePanel::setTab (Tab t)
{
    tab = t;
    if (tab != Tab::camera)
        cameraView.clear();                                    // not the old picture when it is opened again
    stopAim();
    for (int i = 0; i < 3; ++i)
        tabs[i].setToggleState (i == (int) tab, juce::dontSendNotification);
    resized();
    drawn.clear();
    repaint();
}

void SidePanel::startAim()
{
    zeroAtMs = 0.0;
    if (tab != Tab::position)
        setTab (Tab::position);
    const auto device = beforeAim ? beforeAim() : juce::String();
    aimPanel.setVisible (true);
    updateChildren();
    aimPanel.start (device);
}

void SidePanel::stopAim()
{
    if (! aimPanel.isVisible())
        return;
    aimPanel.stop();
    aimPanel.setVisible (false);
    updateChildren();
}

int SidePanel::zeroCountdown() const noexcept
{
    return zeroAtMs <= 0.0 ? 0 : juce::jmax (1, (int) std::ceil ((zeroAtMs - juce::Time::getMillisecondCounterHiRes()) / 1000.0));
}

void SidePanel::startZeroCountdown (bool thisIsTheMeasuredSeat)
{
    zeroAtMs   = zeroAtMs > 0.0 ? 0.0 : juce::Time::getMillisecondCounterHiRes() + 3000.0;
    zeroIsSeat = thisIsTheMeasuredSeat;
    zeroFailedAtMs = zeroTakenAtMs = 0.0;
    updateChildren();
    repaint();
}

void SidePanel::updateChildren()
{
    const bool aiming = aimPanel.isVisible();
    for (auto& b : tabs) b.setVisible (! aiming);
    checkButton.setVisible (tab == Tab::signal);
    guardSwitch.setVisible (tab == Tab::signal);
    for (auto* b : { &zeroButton, &aimButton }) b->setVisible (tab == Tab::position && ! aiming);
    for (juce::Component* c : { (juce::Component*) &cameraCombo, (juce::Component*) &mirrorSwitch })
        c->setVisible (tab == Tab::camera);
    if (tab == Tab::signal)
    {
        const int gRow = monitorRows().size();
        const int swH  = juce::jlimit (18, 22, (int) std::floor (rowHeight) - 1);
        const int midY = (int) std::lround (rowTop + ((float) gRow + 0.5f) * rowHeight);
        guardSwitch.setBounds (right - 34, midY - swH / 2, 34, swH);
        guardSwitch.setOn (guardOn);
    }

    const int count = zeroCountdown();
    const auto counting = K ("정면을 봐 주세요 ") + juce::String (count);
    zeroButton.setButtonText (count > 0 && ! zeroIsSeat ? counting : seat.off ? K ("잰 자리로 되돌리기") : K ("여기를 영점으로"));
    aimButton.setButtonText  (count > 0 && zeroIsSeat   ? counting : seat.off ? K ("여기가 잰 자리")     : K ("귀로 맞추기"));
    ui::style (zeroButton, (count > 0 ? ! zeroIsSeat : seat.off || zeroOutOfReach || zeroMissing) ? Kind::filled : Kind::quiet);
    ui::style (aimButton, count > 0 && zeroIsSeat ? Kind::filled : Kind::quiet);
    zeroButton.setEnabled (trackingOn);
    mirrorSwitch.setOn (ctrl.mirrorX != 0);
}

void SidePanel::resized()
{
    left = kDotRoom;
    right = getWidth() - ui::kReach;
    bottom = getHeight();
    const int width = right - left;

    int x = left;
    for (auto& b : tabs) x = ui::placeWords (b, x, 19) + 20;

    const juce::Rectangle<int> buttons (left, bottom - 32, width, 32);
    checkButton.setBounds (buttons);
    zeroButton.setBounds (buttons.withWidth ((width - 8) / 2));
    aimButton.setBounds (buttons.withTrimmedLeft ((width - 8) / 2 + 8));
    aimPanel.setBounds (getLocalBounds());

    // Signal monitor: four meters, a gap, five lines + anti-phase switch, a note — fits cleanly at 820x510 min window
    const float scale = juce::jmin (1.1f, (float) (bottom - 88) / 360.0f);
    meterHeight = juce::jmax (25.0f, 35.0f * scale);

    // Webcam: the picture in the shape of the webcam's own, and two lines
    if (tab == Tab::camera)
    {
        const float h = juce::jmin ((float) width * 9.0f / 16.0f, (float) (bottom - 40 - 31 - 60));
        pictureArea = { (float) left, 40.0f, h * 16.0f / 9.0f, h };
        rowTop = pictureArea.getBottom() + 31.0f;
        rowHeight = juce::jlimit (28.0f, 42.0f, ((float) bottom - rowTop) / 2.0f);
        auto middle = [&] (int row) { return (int) std::lround (rowTop + ((float) row + 0.5f) * rowHeight); };
        cameraCombo.setBounds (left + 56, middle (0) - 13, width - 56, 26);
        mirrorSwitch.setBounds (right - 34, middle (1) - 12, 34, 24);
    }
    else
    {
        rowTop = 40.0f + 4.0f * meterHeight + juce::jmax (7.0f, 9.0f * scale);
        rowHeight = juce::jmax (20.0f, 25.0f * scale);
    }
    updateChildren();
}

bool SidePanel::cameraRuns() const noexcept { return ctrl.enabled != 0 && cameraView.hasPicture(); }

void SidePanel::syncCameraList()
{
    juce::StringArray fresh;
    for (uint32_t i = 0; i < pose.cameraCount && i < xtc::ht::kMaxCameras; ++i)
        if (pose.cameras[i][0] != '\0')
            fresh.add (juce::String::fromUTF8 (pose.cameras[i]));

   #if JUCE_WINDOWS
    // The tracker is off: ask Windows for the names, which does not switch a webcam on
    if (fresh.isEmpty() && tab == Tab::camera && isShowing())
    {
        const int64_t now = juce::Time::currentTimeMillis();
        if (now - lastProbeMs > 3500)
        {
            lastProbeMs = now;
            probedCameras.clear();
            for (const auto& name : xtc::ht::listSystemVideoCameraNames())
                probedCameras.add (juce::String::fromUTF8 (name.c_str()));
        }
        fresh = probedCameras;
    }
   #endif

    const juce::String chosen = juce::String::fromUTF8 (ctrl.preferredCamera);
    if (chosen.isNotEmpty() && ! fresh.contains (chosen))
        fresh.add (chosen);

    const juce::ScopedValueSetter<bool> filling (fillingCombo, true);
    if (fresh != cameras || cameraCombo.getNumItems() == 0)
    {
        cameras = fresh;
        cameraCombo.clear (juce::dontSendNotification);
        cameraCombo.addItem (K ("자동"), 1);
        for (int i = 0; i < cameras.size(); ++i)
            cameraCombo.addItem (cameras[i], i + 2);
    }
    const int want = chosen.isEmpty() ? 1 : cameras.indexOf (chosen) + 2;
    if (cameraCombo.getSelectedId() != want && ! cameraCombo.isPopupActive())
        cameraCombo.setSelectedId (want, juce::dontSendNotification);
}

void SidePanel::update (const xtc::bridge::EngineTelemetry& t, bool externalEngine, bool localCompareOff,
                        const xtc::ht::ControlBlock& htCtrl, const xtc::ht::PoseBlock& htPose,
                        const xtc::ht::PosePrecisionBlock* htPrec)
{
    using namespace xtc::bridge;
    tel = t;
    fromEngine = externalEngine;
    compareIsOff = localCompareOff;
    ctrl = htCtrl;
    pose = htPose;
    syncCameraList();

    auto glide = [] (float& now, float target) { now += (target > now ? 0.55f : 0.28f) * (target - now); };
    glide (midDb,     t.midRmsDb);
    glide (sideDb,    t.sideInRmsDb);
    glide (cancelDb,  t.xtcDeltaRmsDb);
    glide (limiterDb, t.limiterGrDb);

    const int64_t now = xtc::ht::nowEpochMs();
    const bool face = ctrl.enabled != 0 && pose.status == xtc::ht::kStatusTracking && now - pose.frameMs < 700;
    const bool engineFollows = (t.flags & kFlagHeadTrackLocked) != 0;
    trackingOn     = ctrl.enabled != 0 || (t.flags & kFlagHeadTrackOn) != 0;
    trackerAlive   = pose.heartbeatMs > 0 && now - pose.heartbeatMs < 2000;
    zeroMissing    = face && pose.zeroCalibrated == xtc::ht::kZeroNone;
    zeroOutOfReach = face && pose.zeroCalibrated == xtc::ht::kZeroOutOfReach;
    const bool fresh = face && ! zeroOutOfReach && ! zeroMissing;
    headSeen = face ? fresh : engineFollows;

    const float camDist = xtc::ht::webcamDistanceCm (pose, ctrl);
    const float rawX    = fresh ? pose.xCm : engineFollows ? t.trackXCm : 0.0f;
    const float rawZ    = fresh ? pose.zCm : engineFollows ? t.trackZCm : 0.0f;
    // The camera sees how far the head is turned away from itself; shown is the turn in the room, as the engine uses it
    const float yaw0    = (fresh ? pose.yawDeg : engineFollows ? t.trackYawDeg : 0.0f)
                        + (float) xtc::lookingAtCameraDeg (rawX, rawZ, camDist);
    // Match the audio engine's trustedDepthConcordantCm() + trustedLateralCm() gates so radar and AUDIODG agree 1:1
    const bool havePrec = fresh && htPrec != nullptr && std::abs (htPrec->captureEpochMs - pose.frameMs) <= 50;
    const float z       = fresh ? (havePrec
                                   ? xtc::ht::trustedDepthConcordantCm (pose.zCm, camDist, yaw0, htPrec->nodDeg,
                                                                        htPrec->picBoxRatio, htPrec->zeroPicBoxRatio,
                                                                        (htPrec->flags & 1u) != 0u)
                                   : xtc::ht::trustedDepthCm (pose.zCm, camDist, yaw0))
                                : engineFollows ? t.trackZCm : 0.0f;
    const float x       = fresh ? xtc::ht::trustedLateralCm (pose.xCm, pose.zCm, z, pose.rawCx, ctrl.mirrorX != 0, ctrl.acousticScaleFactor)
                                : engineFollows ? t.trackXCm : 0.0f;
    const float yaw     = (fresh ? pose.yawDeg : engineFollows ? t.trackYawDeg : 0.0f)
                        + (float) xtc::lookingAtCameraDeg (x, z, camDist);
    xCm    += 0.45f * (x - xCm);
    zCm    += 0.45f * (z - zCm);
    yawDeg += 0.45f * (yaw - yawDeg);
    radarWide = std::hypot (xCm, zCm) > (radarWide ? 0.75f * kNearCm : kNearCm);
    radarCm  += 0.25f * ((radarWide ? kWideCm : kNearCm) - radarCm);

    const double ms = juce::Time::getMillisecondCounterHiRes();
    if (! trackingOn)
        zeroAtMs = zeroAskedAtMs = 0.0;
    if (zeroAskedAtMs > 0.0 && pose.appliedRecenterTok == ctrl.recenterToken)
    {
        zeroAskedAtMs = 0.0;
        zeroTakenAtMs = ms;
        proc.syncActiveEarProfile();
    }
    else if (zeroAskedAtMs > 0.0 && ms > zeroAskedAtMs + 4000.0)   // the face went away just then: the tracker gives up after 2.5 s
    {
        zeroAskedAtMs = 0.0;
        zeroFailedAtMs = ms;
    }
    if (zeroAtMs > 0.0 && ms >= zeroAtMs)
    {
        if (face)
        {
            zeroAtMs = 0.0;
            zeroAskedAtMs = ms;
            proc.triggerHeadTrackRecenter (zeroIsSeat);
        }
        else if (ms >= zeroAtMs + 1500.0)   // lost only for a moment: wait for it, but not longer
        {
            zeroAtMs = 0.0;
            zeroFailedAtMs = ms;
        }
    }

    const auto followedBefore = seat.followed;
    const bool firstLook = ! seat.hasZero;
    seat = proc.getSeatZeroState();
    seat.off = seat.off && trackingOn;
    if (! firstLook && seat.followed > followedBefore)
    {
        webcamTurnedAtMs = ms;
        proc.syncActiveEarProfile();
    }
    float up = 0.0f;
    if (fresh && seat.hasZero)
    {
        const float z0          = xtc::ht::distanceByFaceCm (seat.zeroFaceW);
        const float roomYawDeg  = pose.yawDeg + (float) xtc::lookingAtCameraDeg (pose.xCm, pose.zCm, z0);
        const float trustedZ    = havePrec
                                ? xtc::ht::trustedDepthConcordantCm (pose.zCm, z0, roomYawDeg, htPrec->nodDeg,
                                                                     htPrec->picBoxRatio, htPrec->zeroPicBoxRatio,
                                                                     (htPrec->flags & 1u) != 0u)
                                : xtc::ht::trustedDepthCm (pose.zCm, z0, roomYawDeg);
        const float zScale      = std::clamp (std::clamp (ctrl.acousticScaleFactor, 0.35f, 2.8f), 0.75f, 1.10f);
        const float zCurTrusted = std::clamp (z0 - trustedZ / zScale, 25.0f, std::max (320.0f, z0 + 140.0f));
        up = xtc::ht::computeHeightCmAtDepth (pose.rawCy, zCurTrusted, seat.zeroCy, z0, ctrl.acousticScaleFactor);
    }
    upCm += 0.45f * (up - upCm);
    if (juce::Time::currentTimeMillis() - guardSwitchedAt > 1200)
        guardOn = fromEngine && (tel.flags & kFlagEngineNotRunning) == 0 ? (tel.flags & kFlagPhaseGuardOn) != 0 : proc.isPhaseGuardEnabled();
    const float gTarget = guardOn ? juce::jlimit (0.0f, 1.0f, tel.phaseGuardShare) : 1.0f;
    guardShare += (gTarget < guardShare ? 0.55f : 0.25f) * (gTarget - guardShare);
    if ((tab == Tab::position || tab == Tab::signal) && (lastHabitsReadMs == 0 || juce::Time::currentTimeMillis() - lastHabitsReadMs > 4000))
    {
        lastHabitsReadMs = juce::Time::currentTimeMillis();
        const auto hf = ClearXtcProcessor::getHabitsFile();
        if (! hf.existsAsFile() || ! xtc::habits::ListeningHabits::parse (hf.loadFileAsString().toStdString(), habits))
            habits = {};
    }
    if (fresh)
        lastFaceCut = xtc::ht::faceCutAt (pose.faceBox);
    updateChildren();

    bool newPicture = false;
    if (ctrl.enabled == 0 || ! xtc::ht::cameraDelivers (pose))
        cameraView.clear();
    else if (tab == Tab::camera && isVisible())
    {
        proc.renewHeadTrackPreviewLease (2000);
        newPicture = cameraView.update ([this] (xtc::ht::PreviewBlock& picture, uint64_t& seq) { return proc.readHeadTrackPreview (picture, seq); },
                                        ctrl.mirrorX == 0);   // like a mirror
    }

    // A new picture only when something in it is different
    juce::String look;
    auto add = [&look] (float v, float step) { look << (int) std::lround (v / step) << ' '; };
    look << (int) trackingOn << (int) headSeen << (int) seat.off << (int) guardOn << ' ';
    if (tab == Tab::signal)
    {
        for (const float v : { midDb, sideDb, cancelDb, limiterDb }) add (v, 0.1f);
        add (guardShare, 0.02f);
        look << monitorRows().getAllValues().joinIntoString ("|") << monitorNote();
    }
    else if (tab == Tab::position)
    {
        const auto m = positionMessage();
        add (xCm, 0.05f); add (zCm, 0.05f); add (yawDeg, 0.5f); add (upCm, 0.1f); add (radarCm, 0.2f);
        add (proc.getSpeakerHalfAngleDeg(), 0.2f); add (proc.getSpeakerDistCm(), 2.0f);
        look << m.text << m.more << (int) m.warn << ' ' << (int) (habits.totalSec / 60)
             << ' ' << (int) spatialDemoOn << ' ' << (int) std::lround (spatialDemoAzDeg)
             << ' ' << (int) ((tel.flags & kFlagSpatial71Active) != 0);
    }
    else
        look << (int) cameraRuns() << (int) (pose.meanLuma < 32.0f) << (int) std::lround (pose.fps) << ' ' << (int) pose.frameWidth << ' '
             << (int) xtc::ht::cameraSeesNothing (pose) << (int) trackerAlive << (int) pose.status;
    if (look != drawn || newPicture)
    {
        drawn = look;
        repaint();
    }
}

//==============================================================================
SidePanel::Engine SidePanel::engineState() const
{
    using namespace xtc::bridge;
    const auto f = tel.flags;
    if (proc.isMeasureBypassed() || (f & kFlagMeasuring) != 0) return Engine::measuring;
    if ((f & kFlagFileReadError) != 0)                         return Engine::fileError;
    if ((f & kFlagHostBypassed) != 0)                          return Engine::switchedOff;
    if ((f & kFlagEngineNotRunning) != 0)                      return Engine::idle;
    if (tel.earsPositions == 0)                                return Engine::noEars;
    if (compareIsOff || (f & kFlagCompareOff) != 0)            return Engine::compareOff;
    if ((f & kFlagCandidateAbOn) != 0)                         return Engine::candidate;
    const bool sounding = tel.lastAudioMs > 0 && juce::Time::currentTimeMillis() - tel.lastAudioMs <= 450;
    return fromEngine && ! sounding ? Engine::waiting : Engine::working;
}

juce::String SidePanel::engineTrouble() const
{
    switch (engineState())
    {
        case Engine::fileError:   return K ("소리 엔진이 귀 측정 파일을 읽지 못했어요. 파일의 권한을 확인해 주세요.");
        case Engine::switchedOff: return K ("Equalizer APO에서 LucidField가 꺼져 있어요.");
        default:                  return {};
    }
}

juce::String SidePanel::monitorNote() const
{
    switch (engineState())
    {
        case Engine::idle:       return K ("소리가 멈췄거나 Equalizer APO에서 꺼져 있어요");
        case Engine::noEars:     return K ("귀를 재기 전이라 소리를 그대로 내보내요");
        case Engine::measuring:  return K ("측정이 끝나면 저절로 다시 켜져요");
        case Engine::compareOff: return K ("창을 닫으면 XTC가 다시 켜져요");
        case Engine::working:    return midDb > -52.0f && midDb - sideDb > 18.0f && midDb - cancelDb > 18.0f ? K ("거의 모노인 소리라 켜고 꺼도 차이가 작아요") : juce::String();
        default:                 return {};
    }
}

juce::StringPairArray SidePanel::monitorRows() const
{
    juce::StringPairArray rows;
    const auto state = engineState();
    const char* engine = state == Engine::working ? "작동 중" : state == Engine::waiting ? "소리 기다리는 중" : state == Engine::idle ? "쉬는 중"
                       : state == Engine::switchedOff ? "꺼져 있음" : state == Engine::fileError ? "파일을 못 읽음" : state == Engine::noEars ? "귀 측정 필요"
                       : state == Engine::measuring ? "측정하느라 멈춤" : state == Engine::candidate ? "새 측정 미리 듣는 중"
                       : fromEngine && (tel.flags & xtc::bridge::kFlagCompareOff) == 0 && (tel.flags & xtc::bridge::kFlagEngineNotRunning) == 0 ? "끄는 중" : "XTC 꺼짐";
    rows.set (K ("엔진"), K (engine));

    const int poses = (int) tel.earsPositions, sittings = (int) tel.sittingsMerged, taps = (int) tel.activeTaps;
    const double fs = tel.sampleRate >= 8000 ? (double) tel.sampleRate : 48000.0;
    rows.set (K ("측정"), poses <= 0 ? K ("없음") : (sittings > 1 ? juce::String (sittings) + K ("회, ") : juce::String()) + juce::String (poses) + K ("자세"));
    rows.set (K ("필터"), poses <= 0 || taps <= 0 ? K ("없음") : juce::String (taps) + K ("탭, ") + juce::String ((int) std::lround (1000.0 * taps / fs)) + " ms");
    if (trackingOn)
        rows.set (K ("보정"), headSeen ? ui::number (tel.trackDelayUs, 0, true) + K (" μs") : K ("기다리는 중"));
    const double khz = 0.001 * fs, delay = 1000.0 * (tel.latencySamples > 0 ? (double) tel.latencySamples : (double) proc.getLatencySamples()) / fs;
    const bool sp71Act = (tel.flags & xtc::bridge::kFlagSpatial71Active) != 0;
    rows.set (K ("형식"), juce::String (khz, std::abs (khz - std::round (khz)) < 0.001 ? 0 : 1)
                        + K (sp71Act ? " kHz · 7.1, 지연 " : " kHz, 지연 ") + juce::String (delay, 1) + " ms");
    return rows;
}

juce::String SidePanel::trackingState (bool& trouble) const
{
    trouble = false;
    if (! trackingOn)        return {};
    if (zeroCountdown() > 0) return K ("정면을 봐 주세요");
    trouble = true;
    if (zeroOutOfReach || zeroMissing) return K ("영점이 필요해요");
    if (headSeen && seat.off) return K ("영점이 벗어났어요");
    if (! headSeen && trackerAlive && pose.status == xtc::ht::kStatusCameraError) return K ("카메라를 열 수 없어요");
    if (! headSeen && trackerAlive && xtc::ht::cameraSeesNothing (pose))          return K ("렌즈 덮개를 봐 주세요");
    trouble = false;
    if (headSeen)            return K ("추적 중");
    return trackerAlive && pose.status == xtc::ht::kStatusSearchingFace ? K ("얼굴 찾는 중") : K ("웹캠 기다리는 중");
}

// "오른쪽 3 cm, 뒤 6 cm, 위 4 cm": where the zero lies, seen from the measured seat
static juce::String awayFromSeat (const ClearXtcProcessor::SeatZeroState& s)
{
    const int x = (int) std::lround (std::abs (s.xCm)), z = (int) std::lround (std::abs (s.zCm)), y = (int) std::lround (std::abs (s.yCm));
    juce::StringArray parts;
    if (x > 0) parts.add ((s.xCm > 0.0f ? K ("오른쪽 ") : K ("왼쪽 ")) + juce::String (x) + " cm");
    if (z > 0) parts.add ((s.zCm > 0.0f ? K ("앞 ") : K ("뒤 ")) + juce::String (z) + " cm");
    if (y > 0) parts.add ((s.yCm > 0.0f ? K ("위 ") : K ("아래 ")) + juce::String (y) + " cm");
    return parts.joinIntoString (", ");
}

SidePanel::Message SidePanel::positionMessage() const
{
    if (! trackingOn)
        return { K ("헤드트래킹이 꺼져 있어요"), K ("켜 두면 PC를 켤 때마다 저절로 시작해요") };
    if (const int n = zeroCountdown(); n > 0)
        return { K ("음악 들을 때처럼 정면을 봐 주세요"), juce::String (n) + K ("초 뒤에 이 자리를 영점으로 잡아요") };
    if (zeroFailed())
        return { K ("얼굴이 안 보여서 영점을 못 잡았어요"), K ("화면 쪽을 보고 다시 눌러 주세요"), true };
    if (zeroOutOfReach)
        return { K ("웹캠을 옮겼나요?"), K ("듣는 자리에서 영점을 다시 잡아 주세요"), true };
    if (zeroMissing)
        return { K ("이 프로필의 영점이 아직 없어요"), K ("듣는 자리에서 '여기를 영점으로'나 '귀로 맞추기'를 눌러 주세요"), true };
    if (headSeen)
        return seat.off    ? Message { K ("영점이 잰 자리에서 벗어났어요"), awayFromSeat (seat), true }
             : zeroTaken() ? Message { K ("영점을 잡았어요"), K ("웹캠을 다른 곳으로 옮길 때만 다시 눌러 주세요") }
             : webcamTurned() ? Message { K ("웹캠이 돌아가서 영점도 함께 옮겼어요"), K ("다시 누르지 않아도 돼요") } : Message {};
    if (trackerAlive && pose.status == xtc::ht::kStatusSearchingFace)
        return xtc::ht::cameraSeesNothing (pose) ? Message { K ("화면이 깜깜해요"), K ("웹캠의 렌즈 덮개를 확인해 주세요"), true }
             : lastFaceCut < 0 ? Message { K ("얼굴이 화면 위로 벗어났어요"), K ("웹캠을 조금 위로 향하게 해 주세요"), true }
             : lastFaceCut > 0 ? Message { K ("얼굴이 화면 아래로 벗어났어요"), K ("웹캠을 조금 아래로 향하게 해 주세요"), true }
                               : Message { K ("얼굴을 찾고 있어요"), K ("웹캠에 얼굴이 보이게 앉아 주세요") };
    if (trackerAlive && pose.status == xtc::ht::kStatusCameraError)
        return { K ("카메라를 열 수 없어요"), K ("다른 앱이 쓰고 있는지 확인해 주세요"), true };
    if (ctrl.preferredCamera[0] != '\0')
        return { K ("고른 웹캠이 연결되어 있지 않아요"), K ("USB 연결을 확인해 주세요"), true };
    return { K ("웹캠을 기다리고 있어요"), K ("USB 웹캠을 연결하면 저절로 시작해요") };
}

juce::String SidePanel::getTooltip()
{
    const auto at = getMouseXYRelative();
    if (aimPanel.isVisible() || at.y < 40) return {};
    if (tab == Tab::position)
    {
        if (at.y >= 40 && at.y <= 92)
        {
            const float ang = proc.getSpeakerHalfAngleDeg();
            const float dist = proc.getSpeakerDistCm();
            return K ("스피커 배치: 반각 ") + juce::String (ang, 1) + K ("° (좌우 ") + juce::String (2.0f * ang, 1)
                 + K ("°) · 거리 ") + juce::String ((int) std::lround (dist)) + K (" cm (프로필 메뉴에서 바꿀 수 있어요)");
        }
        if (habits.totalSec >= 60 && at.y >= bottom - 108)
        {
            const int mins = (int) (habits.totalSec / 60);
            juce::String tip = K ("누적 청취 자세 (") + juce::String (mins) + K ("분): 정면 ") + juce::String (habits.sweetPct())
                             + K ("%, 기대기 ") + juce::String (habits.reclinePct()) + K ("%, 책상 ") + juce::String (habits.deskPct()) + "%";
            if (habits.guardActiveSec > 0)
                tip << K (" · 역위상 보호 작동 ") << juce::String ((int) habits.guardActiveSec) << K ("초");
            return tip;
        }
        return {};
    }
    if (tab != Tab::signal) return {};
    switch ((int) (((float) at.y - 40.0f) / meterHeight))
    {
        case 0:  return K ("두 스피커에서 똑같이 나는 소리예요. XTC가 건드리지 않아요.");
        case 1:  return K ("왼쪽과 오른쪽이 서로 다른 소리예요. 이 소리만 XTC를 거쳐요.");
        case 2:  return K ("반대쪽 귀로 새는 소리를 지우려고 XTC가 더하는 소리예요.");
        case 3:  return K ("소리가 넘칠 때만 잠깐 줄여요. 0이면 쉬고 있는 거예요.");
        default: break;
    }
    const float gy = rowTop + (float) monitorRows().size() * rowHeight;
    if (at.y >= gy && at.y <= gy + rowHeight)
    {
        juce::String tip = K ("인공 역위상 소리의 저음 뭉침과 귀 압박만 줄여요. 일반 스테레오는 건드리지 않아요.");
        if (habits.guardActiveSec > 0)
            tip << K (" (누적 작동 ") << juce::String ((int) habits.guardActiveSec) << K ("초)");
        return tip;
    }
    return {};
}

//==============================================================================
void SidePanel::paint (juce::Graphics& g)
{
    if (aimPanel.isVisible())
        return;
    if (tab == Tab::signal)        paintSignal (g);
    else if (tab == Tab::position) paintPosition (g);
    else                           paintCamera (g);
}

void SidePanel::paintMessage (juce::Graphics& g, const Message& m, float baseline)
{
    if (m.warn)
        ui::warnDot (g, (float) left - 13.0f, baseline, 12.5f);
    ui::sayIn (g, ui::font (12.5f), ui::ink(), m.text, (float) left, baseline, (float) (right - left));
    ui::sayIn (g, ui::font (12.5f), ui::sub(), m.more, (float) left, baseline + 21.0f, (float) (right - left));
}

void SidePanel::paintSignal (juce::Graphics& g)
{
    const float x0 = (float) left, x1 = (float) right;
    const auto f = ui::font (12.5f);
    auto meter = [&] (int i, const char* name, const juce::String& value, const char* unit, float share, juce::Colour c)
    {
        const float y = 40.0f + (float) i * meterHeight, base = y + 11.5f, bar = y + juce::jmin (20.0f, meterHeight - 8.0f);
        ui::say (g, f, ui::sub(), K (name), x0, base);
        ui::say (g, f, ui::ink(), value, x1 - (*unit != 0 ? ui::say (g, f, ui::sub(), unit, x1, base, 1.0f) + 4.0f : 0.0f), base, 1.0f);
        g.setColour (ui::line());
        g.fillRect (x0, bar, x1 - x0, 3.0f);
        g.setColour (c);
        g.fillRect (x0, bar, (x1 - x0) * juce::jlimit (0.0f, 1.0f, share), 3.0f);
    };
    auto level = [&] (int i, const char* name, float db, juce::Colour c)
    {
        const bool silent = db <= -72.0f;
        meter (i, name, silent ? K ("무음") : ui::number (db, 1), silent ? "" : "dB", (db + 60.0f) / 60.0f, c);
    };
    level (0, "센터", midDb, ui::ink());
    level (1, "사이드", sideDb, ui::ink());
    const auto state = engineState();
    if (tel.activeTaps > 0 && (state == Engine::working || state == Engine::waiting || state == Engine::candidate))
        level (2, "상쇄음", cancelDb, ui::accent());
    else
        meter (2, "상쇄음", K ("꺼짐"), "", 0.0f, ui::accent());
    meter (3, "리미터", ui::number (juce::jmin (0.0f, limiterDb), 1), "dB", -limiterDb / 9.0f, ui::ink());

    const auto rows = monitorRows();
    for (int i = 0; i < rows.size(); ++i)
    {
        const float y = rowTop + (float) i * rowHeight, base = y + 0.5f * rowHeight + 4.75f;
        if (i > 0)
        {
            g.setColour (ui::line());
            g.fillRect (x0, y, x1 - x0, 1.0f);
        }
        ui::say (g, f, ui::sub(), rows.getAllKeys()[i], x0, base);
        ui::say (g, f, ui::ink(), rows.getAllValues()[i], x1, base, 1.0f);
    }
    {
        const float gy = rowTop + (float) rows.size() * rowHeight, base = gy + 0.5f * rowHeight + 4.75f;
        g.setColour (ui::line());
        g.fillRect (x0, gy, x1 - x0, 1.0f);
        ui::say (g, f, ui::sub(), K ("역위상 보호"), x0, base);
        if (guardOn && guardShare < 0.96f)
        {
            const int pct = juce::jlimit (1, 99, (int) std::lround (100.0f * (1.0f - guardShare)));
            ui::say (g, ui::font (11.5f), ui::accent(), K ("완화 ") + juce::String (pct) + "%", x1 - 44.0f, base, 1.0f);
        }
    }
    ui::sayIn (g, ui::font (11.5f), ui::sub(), monitorNote(), x0, (float) bottom - 41.0f, x1 - x0);
}

void SidePanel::paintPosition (juce::Graphics& g)
{
    // From above and to scale: the zero in the middle, 10 and 25 cm around it (60 cm while the listener is farther away)
    const float top = 40.0f, height = (float) bottom - (habits.totalSec >= 60 ? 134.0f : 116.0f) - top, width = (float) (right - left);
    const float r = juce::jmin (0.28f * width, (height - 10.0f) / 2.42f, 120.0f);
    const juce::Point<float> c ((float) left + 0.5f * width, top + 0.6f * (height - 2.42f * r - 10.0f) + 10.0f + 1.42f * r);
    const float perCm = r / radarCm;
    for (const float cm : { 10.0f, kNearCm, kWideCm })
        if (const float ring = perCm * cm; ring < 1.05f * r)
        {
            g.setColour (ui::line());
            g.drawEllipse (c.x - ring, c.y - ring, 2.0f * ring, 2.0f * ring, 1.0f);
            if (ring > 0.9f * r)
                ui::say (g, ui::font (10.5f), ui::mute(), juce::String ((int) cm) + " cm", c.x + 0.74f * ring + 4.0f, c.y + 0.74f * ring + 6.0f);
        }
    g.setColour (ui::line());
    g.fillRect (c.x - 4.0f, c.y - 0.5f, 8.0f, 1.0f);
    g.fillRect (c.x - 0.5f, c.y - 4.0f, 1.0f, 8.0f);
    const auto speaker = trackingOn ? ui::ink() : ui::mute();
    const float drawDeg = juce::jlimit (10.0f, 44.0f, proc.getSpeakerHalfAngleDeg());
    const float spkRad  = juce::degreesToRadians (drawDeg);
    const float spkDx   = juce::jmin (0.45f * width - 16.0f, juce::jlimit (0.34f * r, 1.45f * r, 1.42f * r * std::tan (spkRad)));
    for (const float s : { -1.0f, 1.0f })
    {
        juce::Path box, front;
        box.addRoundedRectangle (-11.0f, -6.0f, 22.0f, 12.0f, 1.5f);
        front.addRectangle (-6.0f, 4.7f, 12.0f, 2.6f);
        const auto turned = juce::AffineTransform::rotation (spkRad * s).translated (c.x + spkDx * s, c.y - 1.42f * r);
        g.setColour (speaker);
        g.strokePath (box, juce::PathStrokeType (1.3f), turned);
        g.fillPath (front, turned);
    }

    // Draw virtual 7.1 surround speaker ring whenever live 5.1/7.1 audio or the 7.1 head-tracking demo is active
    const bool showSpatialRing = spatialDemoOn || (tel.flags & xtc::bridge::kFlagSpatial71Active) != 0;
    if (showSpatialRing)
    {
        struct VirtSpk { float azDeg; const char* tag; };
        static constexpr VirtSpk kRing[5] = {
            {   0.0f, "C"  },
            { +90.0f, "SR" },
            { +122.0f,"RR" },
            { -122.0f,"RL" },
            { -90.0f, "SL" }
        };
        const float vr = 1.18f * r;
        for (const auto& vs : kRing)
        {
            const float rad = juce::degreesToRadians (vs.azDeg);
            const float vx  = c.x + vr * std::sin (rad);
            const float vy  = c.y - vr * std::cos (rad);
            float diffDeg = std::abs (spatialDemoAzDeg - vs.azDeg);
            if (diffDeg > 180.0f) diffDeg = 360.0f - diffDeg;
            const bool lit = spatialDemoOn ? (diffDeg < 18.0f) : true;
            g.setColour (lit ? ui::accent() : ui::mute());
            g.fillEllipse (vx - (lit ? 4.5f : 3.2f), vy - (lit ? 4.5f : 3.2f), lit ? 9.0f : 6.4f, lit ? 9.0f : 6.4f);
            ui::say (g, ui::font (9.5f), lit ? ui::accent() : ui::mute(), vs.tag, vx, vy + (vs.azDeg == 0.0f ? -8.0f : 14.0f), 0.5f);
        }
        if (spatialDemoOn)
        {
            // Live orbiting / active virtual sound source marker on the 360-deg room ring
            const float sRad = juce::degreesToRadians (spatialDemoAzDeg);
            const float sx   = c.x + vr * std::sin (sRad);
            const float sy   = c.y - vr * std::cos (sRad);
            g.setColour (ui::accent().withAlpha (0.28f));
            g.fillEllipse (sx - 10.0f, sy - 10.0f, 20.0f, 20.0f);
            g.setColour (ui::accent());
            g.drawEllipse (sx - 10.0f, sy - 10.0f, 20.0f, 20.0f, 1.5f);
            g.fillEllipse (sx - 4.0f, sy - 4.0f, 8.0f, 8.0f);
        }
    }

    auto at = [&] (float x, float z)
    {
        juce::Point<float> p (perCm * x, -perCm * z);
        if (const float d = p.getDistanceFromOrigin(); d > 1.12f * r) p *= 1.12f * r / d;
        return c + p;
    };
    if (seat.off)          // the measured seat, seen from the zero in the middle
    {
        const auto p = at (-seat.xCm, -seat.zCm);
        juce::Path ring, dashed;
        ring.addEllipse (p.x - 9.0f, p.y - 9.0f, 18.0f, 18.0f);
        const float dashes[] = { 3.0f, 3.0f };
        juce::PathStrokeType (1.4f).createDashedStroke (dashed, ring, dashes, 2);
        g.setColour (ui::ink());
        g.fillPath (dashed);
    }
    if (trackingOn)
    {
        juce::Path head;
        head.addEllipse (-11.0f, -11.0f, 22.0f, 22.0f);
        head.addTriangle (-4.8f, -9.8f, 0.0f, -19.0f, 4.8f, -9.8f);
        head.setUsingNonZeroWinding (true);
        const auto p = at (xCm, zCm);
        g.setColour (headSeen ? ui::accent() : ui::off());
        g.fillPath (head, juce::AffineTransform::rotation (juce::degreesToRadians (yawDeg)).translated (p.x, p.y));
    }

    const auto message = positionMessage();
    if (message.text.isNotEmpty())
    {
        paintMessage (g, message, (float) bottom - 72.0f);
        return;
    }
    if (habits.totalSec >= 60)
    {
        const juce::String summary = K ("평소 평균: 가로 ") + ui::number (habits.meanXCm(), 1, true)
                                   + K (", 위아래 ") + ui::number (habits.meanYCm(), 1, true)
                                   + K (", 앞뒤 ") + ui::number (habits.meanZCm(), 1, true)
                                   + K (" cm · 정면 ") + juce::String (habits.sweetPct()) + "%";
        ui::sayIn (g, ui::font (10.5f), ui::mute(), summary, (float) left, (float) bottom - 95.0f, width);
    }
    struct Value { const char* name; float v; int decimals; const char* unit; };
    std::vector<Value> values { { "가로", xCm, 1, "cm" }, { "앞뒤", zCm, 1, "cm" } };
    if (seat.hasZero) values.push_back ({ "위아래", upCm, 1, "cm" });
    values.push_back ({ "회전", yawDeg, 0, "" });
    const float step = juce::jmin (104.0f, (width - 48.0f) / (float) (values.size() - 1));
    for (size_t i = 0; i < values.size(); ++i)
    {
        const float x = (float) left + (float) i * step;
        ui::say (g, ui::font (11.5f), ui::sub(), K (values[i].name), x, (float) bottom - 75.0f);
        const float w = ui::say (g, ui::font (16.0f), ui::ink(), ui::number (values[i].v, values[i].decimals, true) + (*values[i].unit == 0 ? K ("°") : juce::String()), x, (float) bottom - 53.0f);
        ui::say (g, ui::font (11.5f), ui::sub(), values[i].unit, x + w + 3.0f, (float) bottom - 53.0f);
    }
}

void SidePanel::paintCamera (juce::Graphics& g)
{
    const float x0 = (float) left, x1 = (float) right;
    const juce::Point<float> zero (seat.zeroCx, seat.zeroCy);
    cameraView.paint (g, pictureArea, seat.hasZero && ! zeroOutOfReach ? &zero : nullptr, headSeen || zeroOutOfReach ? pose.faceBox : nullptr);
    const auto tiny = ui::font (11.5f);
    if (! cameraRuns())
    {
        const auto m = trackingOn ? positionMessage() : Message { K ("헤드트래킹을 켜면 여기에 보여요"), {} };
        const bool opening = trackingOn && (m.text.isEmpty() || xtc::ht::cameraDelivers (pose));
        ui::say (g, ui::font (12.5f), ui::sub(), opening ? K ("카메라를 여는 중이에요") : m.text, pictureArea.getCentreX(), pictureArea.getCentreY() - (m.more.isEmpty() || opening ? -4.0f : 6.0f), 0.5f);
        if (! opening)
            ui::say (g, tiny, ui::mute(), m.more, pictureArea.getCentreX(), pictureArea.getCentreY() + 14.0f, 0.5f);
    }
    else if (trackerAlive && pose.frameWidth > 0)
    {
        const float base = pictureArea.getBottom() + 20.0f;
        ui::say (g, tiny, ui::sub(), juce::String ((int) pose.frameWidth) + K ("×") + juce::String ((int) pose.frameHeight) + ", " + juce::String ((int) std::lround (pose.fps)) + " fps"
                                      + (cameraView.isMagnified() ? K (", 얼굴 쪽 확대") : juce::String()), x0, base);
        if (pose.meanLuma > 0.5f)
        {
            const bool blind = xtc::ht::cameraSeesNothing (pose), dim = pose.meanLuma < 32.0f;
            const float w = ui::say (g, tiny, ui::sub(), blind ? K ("깜깜해요") : dim ? K ("조명이 어두워요") : K ("밝기 좋음"), x1, base, 1.0f);
            if (blind || dim) ui::warnDot (g, x1 - w - 12.0f, base, 11.5f);
        }
    }

    const auto f = ui::font (12.5f);
    const char* names[] = { "카메라", "좌우 반전" };
    for (int i = 0; i < 2; ++i)
    {
        const float y = rowTop + (float) i * rowHeight, base = y + 0.5f * rowHeight + 4.75f;
        if (i > 0)
        {
            g.setColour (ui::line());
            g.fillRect (x0, y, x1 - x0, 1.0f);
        }
        ui::say (g, f, ui::sub(), K (names[i]), x0, base);
    }
}

//==============================================================================
NumberField::NumberField (juce::RangedAudioParameter& p, juce::String nameText, juce::String unitText, int decimalsIn, float buttonStep)
    : param (p), name (std::move (nameText)), unit (std::move (unitText)), decimals (decimalsIn), step (buttonStep)
{
    box.setEditable (true, true, false);
    box.setJustificationType (juce::Justification::centredRight);
    box.setFont (ui::font (18.0f));
    box.setBorderSize ({});
    box.setMinimumHorizontalScale (1.0f);
    box.setMouseCursor (juce::MouseCursor::IBeamCursor);
    box.onEditorShow = [this]
    {
        if (auto* ed = box.getCurrentTextEditor())
        {
            ed->setJustification (juce::Justification::centredRight);
            ed->setInputRestrictions (8, "0123456789.,-+");
            ed->setText (juce::String (current(), decimals), false);
            ed->selectAll();
        }
    };
    box.onTextChange = [this]
    {
        const auto t = box.getText().replace (K ("−"), "-").replaceCharacter (',', '.').retainCharacters ("0123456789.-+");
        if (t.containsAnyOf ("0123456789"))
            set (t.getFloatValue());
        else
            show (current());
    };
    addAndMakeVisible (box);

    for (auto* b : { &minus, &plus })
    {
        ui::style (*b, Kind::text);
        b->getProperties().set ("px", 19.0);
        b->setRepeatSpeed (420, 130);
        addAndMakeVisible (*b);
    }
    minus.onClick = [this] { set (current() - step); };
    plus.onClick  = [this] { set (current() + step); };

    attachment = std::make_unique<juce::ParameterAttachment> (param, [this] (float v) { show (v); });
    attachment->sendInitialUpdate();
}

void NumberField::applyTheme()
{
    box.repaint();
    repaint();
}

void NumberField::paint (juce::Graphics& g)
{
    const float base = 0.5f * (float) getHeight() + 6.0f;
    ui::say (g, ui::font (12.5f), ui::sub(), name, 0.0f, base - 0.8f);
    ui::say (g, ui::font (12.5f), ui::sub(), unit, (float) box.getRight() + 4.0f, base);
}

void NumberField::resized()
{
    auto r = getLocalBounds();
    plus.setBounds (r.removeFromRight (28).withSizeKeepingCentre (28, 28));
    r.removeFromRight (28);                                    // the unit
    box.setBounds (r.removeFromRight (52).withSizeKeepingCentre (52, 28));
    r.removeFromRight (4);
    minus.setBounds (r.removeFromRight (28).withSizeKeepingCentre (28, 28));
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
    box.setText (ui::number (v, decimals), juce::dontSendNotification);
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
    themeButton.setButtonText (ui::isDark() ? K ("밝게") : K ("어둡게"));
    if (output != nullptr)
        output->applyTheme();
    profileEdit.applyColourToAllText (ui::ink(), true);
    profileEdit.setTextToShowWhenEmpty (K ("프로필 이름"), ui::mute());
    measurePanel.applyTheme();
    sendLookAndFeelChange();
    repaint();
}

static juce::File windowFile() { return ClearXtcProcessor::getSignalFolder().getChildFile ("LucidField-window.txt"); }

juce::Point<int> ClearXtcEditor::savedSize()
{
    const auto size = juce::StringArray::fromTokens (windowFile().loadFileAsString(), false);
    juce::Point<int> s (980, 610);
    if (size.size() >= 2 && size[0].getIntValue() > 0 && size[1].getIntValue() > 0)
        s = { size[0].getIntValue(), size[1].getIntValue() };
    if (const auto* screen = juce::Desktop::getInstance().getDisplays().getPrimaryDisplay())     // it may be another one now
        s = { juce::jmin (s.x, screen->userArea.getWidth() - 20), juce::jmin (s.y, screen->userArea.getHeight() - 60) };
    return s;
}

ClearXtcEditor::ClearXtcEditor (ClearXtcProcessor& p)
    : AudioProcessorEditor (&p), proc (p), side (p), measurePanel (p)
{
    proc.editorOpened();
    ui::setDark (loadSavedDarkTheme());
    juce::LookAndFeel::getDefaultLookAndFeel().setDefaultSansSerifTypefaceName ("Malgun Gothic");
    setLookAndFeel (&look);

    addAndMakeVisible (view);
    addAndMakeVisible (side);
    view.onMeasure = [this] { showMeasurement (true); };

    auditionButton.setButtonText (K ("입체 체감음"));
    auditionButton.onClick = [this] { toggleAudition(); };
    measureButton.setButtonText (K ("귀 측정"));
    measureButton.onClick = [this] { showMeasurement (! measurePanel.isVisible()); };
    themeButton.onClick = [this] { setDarkTheme (! ui::isDark()); };
    profileButton.onClick = [this] { openProfileMenu(); };
    profileButton.setTooltip (K ("측정 프로필을 바꾸거나 관리해요."));
    profileConfirmButton.setButtonText (K ("저장"));
    profileCancelButton.setButtonText  (K ("취소"));
    profileConfirmButton.onClick = [this] { commitProfilePrompt(); };
    profileCancelButton.onClick  = [this] { cancelProfilePrompt(); };
    ui::style (profileConfirmButton, Kind::text);
    ui::style (profileCancelButton,  Kind::text);
    profileCancelButton.getProperties().set ("subdued", true);
    profileEdit.setMultiLine (false);
    profileEdit.setReturnKeyStartsNewLine (false);
    profileEdit.setFont (ui::font (12.5f));
    profileEdit.setInputRestrictions (32);
    profileEdit.setTextToShowWhenEmpty (K ("프로필 이름"), ui::mute());
    profileEdit.onReturnKey = [this] { commitProfilePrompt(); };
    profileEdit.onEscapeKey = [this] { cancelProfilePrompt(); };
    for (auto* b : { &auditionButton, &measureButton }) ui::style (*b, Kind::text);
    addAndMakeVisible (auditionButton);
    addAndMakeVisible (measureButton);
    addAndMakeVisible (themeButton);
    addChildComponent (profileButton);
    addChildComponent (profileEdit);
    addChildComponent (profileConfirmButton);
    addChildComponent (profileCancelButton);

    noticeCloseButton.onClick = [this] { stopHelper(); tell ({}); };
    addChildComponent (noticeCloseButton);

    side.onCheckOutput = [this] { runLoopbackVerify(); };
    side.beforeAim = [this]
    {
        stopHelper();
        tell ({});
        return MeasurePanel::outputDevice();
    };

    compareOffState = proc.isCompareOff();
    compareSwitch.onClick = [this] { setCompareOff (! compareOffState); };
    trackingSwitch.onClick = [this]
    {
        const bool on = ! trackingShown;
        if (! on)
            side.stopAim();
        proc.setHeadTrackingEnabled (on);
        if (on)
            side.setTab (SidePanel::Tab::position);
        trackingShown = on;
        trackingSwitchedAt = juce::Time::currentTimeMillis();
        updateSwitches();
    };
    addAndMakeVisible (compareSwitch);
    addAndMakeVisible (trackingSwitch);

    output = std::make_unique<NumberField> (*p.apvts.getParameter ("output"), K ("출력"), "dB", 1, 0.5f);
    addAndMakeVisible (*output);

    measurePanel.onVisibilityChange = [this] { resized(); repaint(); };
    measurePanel.onDone = [this] { showMeasurement (false); };
    measurePanel.onProfileChanged = [this] { syncProfileUi(); };
    measurePanel.onZeroHere = [this]
    {
        showMeasurement (false);
        side.setTab (SidePanel::Tab::position);
        side.startZeroCountdown (true);
    };
    addChildComponent (measurePanel);
    applyTheme();
    updateSwitches();

    setResizable (true, true);
    setResizeLimits (820, 510, 1800, 1120);
    const auto size = savedSize();
    setSize (juce::jlimit (820, 1800, size.x), juce::jlimit (510, 1120, size.y));
    sizeAtStart = { getWidth(), getHeight() };
    startTimerHz (24);
    timerCallback();
}

ClearXtcEditor::~ClearXtcEditor()
{
    stopTimer();
    stopHelper();
    if (compareOwnedByEditor) setCompareOff (false);
    if (sizeAtStart != juce::Point<int> (getWidth(), getHeight()))
        ClearXtcProcessor::writeSignalFile (windowFile(), juce::String (getWidth()) + " " + juce::String (getHeight()));
    proc.editorClosed();
    setLookAndFeel (nullptr);
}

void ClearXtcEditor::showMeasurement (bool open)
{
    if (measurePanel.isVisible() == open || measurePanel.isBusy())
        return;
    if (open)
    {
        cancelProfilePrompt();
        side.stopAim();
        stopHelper();
        tell ({});
    }
    measurePanel.setVisible (open);
}

void ClearXtcEditor::syncProfileUi()
{
    const auto name = hasFileNow ? proc.getActiveEarProfileName() : juce::String();
    if (name != lastProfileLabel)
    {
        lastProfileLabel = name;
        profileButton.setButtonText (name);
        resized();
        repaint (0, 0, getWidth(), 2 * kHeader);
    }
}

void ClearXtcEditor::openProfileMenu()
{
    if (measurePanel.isBusy()) return;
    const auto st = proc.getEarProfiles();
    if (st.list.empty()) return;

    juce::PopupMenu menu;
    for (int i = 0; i < (int) st.list.size(); ++i)
    {
        const auto& p = st.list[(size_t) i];
        menu.addItem (i + 1, juce::String::fromUTF8 (p.name.c_str()), true, p.id == st.activeId);
    }
    menu.addSeparator();
    const float curAng  = proc.getSpeakerHalfAngleDeg();
    const float curDist = proc.getSpeakerDistCm();
    const bool  isManual = proc.isSpeakerGeometryManual();
    juce::PopupMenu spkMenu;
    spkMenu.addItem (2001, K ("자동 (귀 측정으로 자동 추정)"), true, ! isManual);
    spkMenu.addItem (2010, K ("직접 입력..."), true, isManual);
    menu.addSubMenu (K ("스피커 배치 (") + K (isManual ? "직접 · " : "자동 · ")
                     + juce::String (curAng, 1) + K ("° · ") + juce::String (curDist * 0.01f, 2) + " m)", spkMenu);
    const bool sp71On = proc.isSpatial71Enabled();
    menu.addItem (2020, K ("7.1 공간 음향 (5.1/7.1 입력)"), true, sp71On);
    menu.addSeparator();
    menu.addItem (1001, K ("새 이름으로 복제 저장..."));
    menu.addItem (1002, K ("이름 바꾸기..."));
    menu.addItem (1003, K ("현재 프로필 삭제"), st.list.size() > 1);

    juce::Component::SafePointer<ClearXtcEditor> safe (this);
    menu.showMenuAsync (juce::PopupMenu::Options().withTargetComponent (&profileButton).withMinimumWidth (180),
                        [safe, st, curAng, curDist] (int choice)
                        {
                            if (safe == nullptr || choice == 0) return;
                            if (choice >= 1 && choice <= (int) st.list.size())
                            {
                                const auto& chosen = st.list[(size_t) (choice - 1)];
                                if (chosen.id == st.activeId) return;
                                juce::String err;
                                if (safe->proc.switchEarProfile (chosen.id, err))
                                {
                                    safe->syncProfileUi();
                                    safe->tell (K ("'") + juce::String::fromUTF8 (chosen.name.c_str()) + K ("' 프로필로 바꿨어요."));
                                }
                                else if (err.isNotEmpty())
                                    safe->tell (err, true);
                            }
                            else if (choice == 2001)
                            {
                                safe->proc.setSpeakerGeometryAuto();
                                safe->tell (K ("스피커 배치를 자동으로 맞췄어요 (")
                                            + juce::String (safe->proc.getSpeakerHalfAngleDeg(), 1) + K ("° · ")
                                            + juce::String ((int) std::lround (safe->proc.getSpeakerDistCm())) + K (" cm)."));
                            }
                            else if (choice == 2010)
                            {
                                safe->beginProfilePrompt (4, juce::String (curAng, 1) + ", " + juce::String ((int) std::lround (curDist)));
                            }
                            else if (choice == 2020)
                            {
                                const bool next = ! safe->proc.isSpatial71Enabled();
                                safe->proc.setSpatial71Enabled (next);
                                safe->tell (K (next ? "7.1 공간 음향을 켰어요 (5.1/7.1 입력 시 자동 작동, 2채널 음악은 원음 유지)."
                                                    : "7.1 공간 음향을 껐어요."));
                            }
                            else if (choice == 1001)
                            {
                                const auto defName = xtc::profiles::makeUniqueName (st, "\xED\x94\x84\xEB\xA1\x9C\xED\x95\x84 " + std::to_string (st.list.size() + 1));
                                safe->beginProfilePrompt (1, juce::String::fromUTF8 (defName.c_str()));
                            }
                            else if (choice == 1002)
                            {
                                if (const auto* act = st.active())
                                    safe->beginProfilePrompt (2, juce::String::fromUTF8 (act->name.c_str()));
                            }
                            else if (choice == 1003)
                            {
                                if (const auto* act = st.active())
                                {
                                    safe->profilePromptTargetId = act->id;
                                    safe->beginProfilePrompt (3, juce::String::fromUTF8 (act->name.c_str()));
                                }
                            }
                        });
}

void ClearXtcEditor::beginProfilePrompt (int mode, const juce::String& initial)
{
    stopHelper();
    tell ({});
    profilePromptMode = mode;
    if (mode == 3)
    {
        profilePromptLabel = K ("'") + initial + K ("' 프로필을 삭제할까요?");
        profileConfirmButton.setButtonText (K ("삭제"));
        profileEdit.setVisible (false);
    }
    else if (mode == 4)
    {
        profilePromptLabel = K ("각도°, 거리cm");
        profileConfirmButton.setButtonText (K ("적용"));
        profileEdit.setTextToShowWhenEmpty (K ("예: 25.9, 200"), ui::mute());
        profileEdit.setText (initial, false);
        profileEdit.setVisible (true);
    }
    else
    {
        profilePromptLabel = mode == 1 ? K ("복제 이름") : K ("새 이름");
        profileConfirmButton.setButtonText (K ("저장"));
        profileEdit.setTextToShowWhenEmpty (K ("프로필 이름"), ui::mute());
        profileEdit.setText (initial, false);
        profileEdit.setVisible (true);
    }
    profileConfirmButton.setVisible (true);
    profileCancelButton.setVisible (true);
    resized();
    if (profileEdit.isVisible())
    {
        profileEdit.grabKeyboardFocus();
        profileEdit.selectAll();
    }
    repaint (0, 0, getWidth(), 2 * kHeader);
}

void ClearXtcEditor::cancelProfilePrompt()
{
    if (profilePromptMode == 0) return;
    profilePromptMode = 0;
    profilePromptTargetId.clear();
    profilePromptLabel.clear();
    profileEdit.setVisible (false);
    profileConfirmButton.setVisible (false);
    profileCancelButton.setVisible (false);
    resized();
    repaint (0, 0, getWidth(), 2 * kHeader);
}

void ClearXtcEditor::commitProfilePrompt()
{
    const int mode = profilePromptMode;
    const auto text = profileEdit.getText().trim();
    const auto targetId = profilePromptTargetId;
    if (mode == 0) return;
    if ((mode == 1 || mode == 2 || mode == 4) && text.isEmpty())
    {
        profileEdit.grabKeyboardFocus();
        return;
    }
    cancelProfilePrompt();

    juce::String err;
    if (mode == 4)
    {
        const auto toks = juce::StringArray::fromTokens (text.replaceCharacter (',', ' ').replaceCharacter ('/', ' '), " \t", "");
        if (toks.isEmpty() || ! toks[0].containsAnyOf ("0123456789"))
        {
            tell (K ("'각도, 거리cm' 형식으로 입력해 주세요 (예: 25.9, 200)."), true);
            return;
        }
        const float ang = toks[0].getFloatValue();
        float dist = proc.getSpeakerDistCm();
        if (toks.size() >= 2 && toks[1].containsAnyOf ("0123456789"))
        {
            dist = toks[1].getFloatValue();
            if (dist >= 0.45f && dist <= 5.5f)
                dist *= 100.0f;   // accept meters like "2.0" seamlessly
        }
        if (! std::isfinite (ang) || ang < 8.0f || ang > 55.0f || ! std::isfinite (dist) || dist < 45.0f || dist > 500.0f)
        {
            tell (K ("각도는 8~55°, 거리는 45~500 cm 범위로 입력해 주세요."), true);
            return;
        }
        proc.setSpeakerGeometry (ang, dist);
        tell (K ("스피커 배치를 ") + juce::String (ang, 1) + K ("° · ") + juce::String ((int) std::lround (dist)) + K (" cm로 맞췄어요."));
        return;
    }
    if (mode == 1)
    {
        if (proc.duplicateCurrentEarProfile (text, err))
        {
            syncProfileUi();
            tell (K ("'") + proc.getActiveEarProfileName() + K ("' 프로필을 저장했어요."));
        }
        else if (err.isNotEmpty())
            tell (err, true);
    }
    else if (mode == 2)
    {
        const auto st = proc.getEarProfiles();
        if (proc.renameEarProfile (st.activeId, text, err))
        {
            syncProfileUi();
            tell (K ("프로필 이름을 '") + proc.getActiveEarProfileName() + K ("'으로 바꿨어요."));
        }
        else if (err.isNotEmpty())
            tell (err, true);
    }
    else if (mode == 3)
    {
        if (proc.deleteEarProfile (targetId, err))
        {
            syncProfileUi();
            tell (K ("프로필을 삭제하고 '") + proc.getActiveEarProfileName() + K ("' 프로필로 바꿨어요."));
        }
        else if (err.isNotEmpty())
            tell (err, true);
    }
}

//==============================================================================
void ClearXtcEditor::showNotice (const juce::String& text, bool warn) { tell (text, warn); }

void ClearXtcEditor::tell (const juce::String& text, bool warn)
{
    helperText = text;
    helperWarns = warn;
    updateNotice();
}

void ClearXtcEditor::updateNotice()
{
    const auto trouble = side.engineTrouble();
    const auto want = (measurePanel.isVisible() || profilePromptMode != 0) ? juce::String() : helperText.isNotEmpty() ? helperText : trouble;
    const bool warn = helperText.isNotEmpty() ? helperWarns : true, closable = (profilePromptMode == 0) && want.isNotEmpty() && helperText.isNotEmpty();
    if (want == noticeText && warn == noticeWarns && closable == noticeCloseButton.isVisible())
        return;
    noticeText = want;
    noticeWarns = warn;
    noticeCloseButton.setVisible (closable);
    resized();
    repaint (0, 0, getWidth(), 2 * kHeader);
}

void ClearXtcEditor::stopHelper()
{
    helperCancel = true;
    if (helperThread.joinable())
        helperThread.join();
    activeHelper = HelperTask::none;
    helperDone = false;
    auditionPhase = -1;
    spatialDemoAz = 0.0f;
    side.setSpatialDemo (false, 0.0f);
    helperResult = {};
    auditionButton.setButtonText (K ("입체 체감음"));
    resized();
}

void ClearXtcEditor::toggleAudition()
{
    if (measurePanel.isBusy())
        return;
    if (activeHelper == HelperTask::audition || activeHelper == HelperTask::spatial71)
    {
        stopHelper();
        tell ({});
        return;
    }

    juce::PopupMenu menu;
    menu.addItem (1, K ("7.1 헤드트래킹 공간 체험 (360°)"));
    menu.addItem (2, K ("스테레오 좌·중앙·우 체감"));
    juce::Component::SafePointer<ClearXtcEditor> safe (this);
    menu.showMenuAsync (juce::PopupMenu::Options().withTargetComponent (&auditionButton).withMinimumWidth (210),
                        [safe] (int choice)
                        {
                            if (safe == nullptr) return;
                            if (choice == 1)      safe->startSpatial71Audition();
                            else if (choice == 2) safe->startStereoAudition();
                        });
}

void ClearXtcEditor::startStereoAudition()
{
    if (measurePanel.isBusy())
        return;
    stopHelper();
    tell ({});
    side.stopAim();
    helperCancel = false;
    auditionPhase = 0;
    activeHelper = HelperTask::audition;
    auditionButton.setButtonText (K ("멈추기"));
    resized();

    helperThread = std::thread ([this, device = MeasurePanel::outputDevice().toStdString()]
    {
        std::string error;
        const bool ok = xtc::meas::playStereoAudition (device, &helperCancel, [this] (int phase) { auditionPhase = phase; }, error);
        if (! ok && ! helperCancel.load())
        {
            const std::lock_guard<std::mutex> l (resultLock);
            helperResult = juce::String::fromUTF8 (error.c_str());
            helperResultWarns = true;
        }
        helperDone = true;
    });
    timerCallback();
}

void ClearXtcEditor::startSpatial71Audition()
{
    if (measurePanel.isBusy())
        return;
    stopHelper();
    tell ({});
    side.stopAim();
    side.setTab (SidePanel::Tab::position);
    helperCancel = false;
    auditionPhase = 0;
    spatialDemoAz = -30.0f;
    side.setSpatialDemo (true, -30.0f);
    activeHelper = HelperTask::spatial71;
    auditionButton.setButtonText (K ("멈추기"));
    resized();

    const float headRadM = proc.getMeasuredHeadRadiusM();
    helperThread = std::thread ([this, headRadM, device = MeasurePanel::outputDevice().toStdString()]
    {
        std::string error;
        const bool ok = xtc::meas::playSpatial71Audition (
            device, &helperCancel, headRadM,
            [this] (float& outYaw, float& outX, float& outZ)
            {
                xtc::ht::ControlBlock c {};
                xtc::ht::PoseBlock p {};
                xtc::ht::PosePrecisionBlock prec {};
                if (! proc.getHeadTrackState (c, p) || c.enabled == 0
                    || p.status != xtc::ht::kStatusTracking
                    || (p.zeroCalibrated != xtc::ht::kZeroFits && p.zeroCalibrated != xtc::ht::kZeroInRoom)
                    || (xtc::ht::nowEpochMs() - p.frameMs) > 700)
                {
                    outYaw = outX = outZ = 0.0f;
                    return;
                }
                const float camDist = xtc::ht::webcamDistanceCm (p, c);
                const float yaw0    = p.yawDeg + (float) xtc::lookingAtCameraDeg (p.xCm, p.zCm, camDist);
                const bool havePrec = proc.getHeadTrackPrecision (prec) && std::abs (prec.captureEpochMs - p.frameMs) <= 50;
                const float tz      = havePrec
                                    ? xtc::ht::trustedDepthConcordantCm (p.zCm, camDist, yaw0, prec.nodDeg,
                                                                         prec.picBoxRatio, prec.zeroPicBoxRatio, (prec.flags & 1u) != 0u)
                                    : xtc::ht::trustedDepthCm (p.zCm, camDist, yaw0);
                const float tx      = xtc::ht::trustedLateralCm (p.xCm, p.zCm, tz, p.rawCx, c.mirrorX != 0, c.acousticScaleFactor);
                outX   = tx;
                outZ   = tz;
                outYaw = p.yawDeg + (float) xtc::lookingAtCameraDeg (tx, tz, camDist);
            },
            [this] (int phase, float azDeg)
            {
                auditionPhase.store (phase, std::memory_order_relaxed);
                spatialDemoAz.store (azDeg, std::memory_order_relaxed);
            },
            error);
        if (! ok && ! helperCancel.load())
        {
            const std::lock_guard<std::mutex> l (resultLock);
            helperResult = juce::String::fromUTF8 (error.c_str());
            helperResultWarns = true;
        }
        helperDone = true;
    });
    timerCallback();
}

void ClearXtcEditor::runLoopbackVerify()
{
    if (measurePanel.isBusy())
        return;
    stopHelper();
    side.stopAim();
    helperCancel = false;
    activeHelper = HelperTask::verify;
    tell (K ("작은 소리를 2초쯤 내면서 PC의 출력을 확인하고 있어요."));

    helperThread = std::thread ([this, device = MeasurePanel::outputDevice().toStdString()]
    {
        xtc::meas::LoopbackReport report;
        xtc::meas::verifySystemLoopback (device, report, &helperCancel);
        {
            const std::lock_guard<std::mutex> l (resultLock);
            helperResult = juce::String::fromUTF8 (report.summary.c_str());
            helperResultWarns = ! report.xtcDetected;
        }
        helperDone = true;
    });
}

//==============================================================================
void ClearXtcEditor::setCompareOff (bool off)
{
    compareOffState = off;
    compareOwnedByEditor = off;
    compareSwitchedAt = juce::Time::currentTimeMillis();
    proc.setCompareOff (off);
    compareFlagWritten = 0;
    if (off)
    {
        renewCompareFlag();
    }
    else
    {
        const auto cf = ClearXtcProcessor::getCompareFlagFile();
        for (int attempt = 0; attempt < 25 && cf.existsAsFile(); ++attempt)
            if (! cf.deleteFile()) juce::Thread::sleep (5);
        if (cf.existsAsFile())
            ClearXtcProcessor::writeSignalFile (cf, "0");
    }
    updateSwitches();
}

void ClearXtcEditor::renewCompareFlag()
{
    const auto now = juce::Time::currentTimeMillis();
    if (ClearXtcProcessor::writeSignalFile (ClearXtcProcessor::getCompareFlagFile(), juce::String (now + 8000)))
        compareFlagWritten = now;
    else if (compareFlagWritten > 0)
        compareFlagWritten = now - 1500;
}

void ClearXtcEditor::updateSwitches()
{
    compareSwitch.setOn (hasFileNow && ! compareOffState);
    compareSwitch.setEnabled (hasFileNow || compareOffState);
    trackingSwitch.setOn (trackingShown);
}

void ClearXtcEditor::timerCallback()
{
    if (activeHelper == HelperTask::audition && ! helperDone.load())
    {
        const int phase = auditionPhase.load();
        juce::String msg;
        if (phase == 0)      msg = K ("왼쪽 스피커에서만 나는 소리예요.");
        else if (phase == 1) msg = K ("가운데에서 나는 소리예요.");
        else if (phase == 2) msg = K ("오른쪽 스피커에서만 나는 소리예요.");
        else if (phase == 3) msg = K ("360° 입체 회전 중: 소리가 오른쪽·뒤로 돌아요.");
        else if (phase == 4) msg = K ("360° 입체 회전 중: 소리가 머리 뒤쪽을 지나가요.");
        else                 msg = K ("360° 입체 회전 중: 소리가 왼쪽·앞으로 돌아와요.");
        if (hasFileNow)
            msg += (phase == 1 ? K (" 켜고 꺼도 음색이 같아요.") : K (" 아래에서 XTC를 껐다 켜며 비교해 보세요."));
        tell (msg);
    }
    else if (activeHelper == HelperTask::spatial71 && ! helperDone.load())
    {
        const int phase = auditionPhase.load (std::memory_order_relaxed);
        const float az  = spatialDemoAz.load (std::memory_order_relaxed);
        side.setSpatialDemo (true, az);
        juce::String msg;
        if      (phase == 0) msg = K ("7.1 체험 · 앞 왼쪽 (FL)");
        else if (phase == 1) msg = K ("7.1 체험 · 중앙 (FC)");
        else if (phase == 2) msg = K ("7.1 체험 · 앞 오른쪽 (FR)");
        else if (phase == 3) msg = K ("7.1 체험 · 오른쪽 옆 (SR +90°)");
        else if (phase == 4) msg = K ("7.1 체험 · 오른쪽 뒤 (RR +122°)");
        else if (phase == 5) msg = K ("7.1 체험 · 정뒤 (180°)");
        else if (phase == 6) msg = K ("7.1 체험 · 왼쪽 뒤 (RL −122°)");
        else if (phase == 7) msg = K ("7.1 체험 · 왼쪽 옆 (SL −90°)");
        else                 msg = K ("7.1 체험 · 360° 방 고정 회전 (") + juce::String ((int) std::lround (az)) + K ("°)");
        if (phase >= 4 && phase <= 6)
            msg += trackingShown ? K (" — 고개를 좌우로 살짝 돌려 보면 뒤쪽 고정이 뚜렷해요.")
                                 : K (" — 헤드트래킹을 켜고 고개를 돌리면 앞·뒤가 확실히 갈려요.");
        else if (phase == 3 || phase == 7 || phase == 8)
            msg += trackingShown ? K (" — 고개를 돌려도 소리가 방에 고정돼요.")
                                 : K (" — 헤드트래킹을 켜면 고개를 돌려도 방에 고정돼요.");
        tell (msg);
    }
    if (helperDone.load())
    {
        juce::String result;
        {
            const std::lock_guard<std::mutex> l (resultLock);
            result = helperResult;
        }
        const bool warns = helperResultWarns;
        stopHelper();
        tell (result, warns);
    }

    // Yield Editor ownership immediately BEFORE renewing if another surface (e.g. System Tray) turned XTC back ON
    const auto nowMs = juce::Time::currentTimeMillis();
    if (compareOwnedByEditor && compareFlagWritten > 0 && nowMs - compareSwitchedAt > 600)
    {
        const auto cf = ClearXtcProcessor::getCompareFlagFile();
        const bool clearedExternally = ! cf.existsAsFile() || cf.loadFileAsString().trim() == "0";
        if (clearedExternally)
        {
            compareOwnedByEditor = false;
            compareOffState      = false;
            compareSwitchedAt    = 0;
            compareFlagWritten   = 0;
            proc.setCompareOff (false);
            updateSwitches();
        }
    }

    if (compareOwnedByEditor)
    {
        if (compareFlagWritten == 0 || nowMs - compareFlagWritten > 2000)
            renewCompareFlag();
    }
    else if (compareSwitchedAt > 0 && nowMs - compareSwitchedAt < 3000)
    {
        const auto f = ClearXtcProcessor::getCompareFlagFile();
        if (f.existsAsFile())
        {
            // Only remove a stale lease from before this Editor switched ON; never delete a newer lease written by Tray
            const int64_t deadline = f.loadFileAsString().trim().getLargeIntValue();
            if (deadline <= compareSwitchedAt + 8500)
                f.deleteFile();
        }
    }

    const bool busy = measurePanel.isBusy();
    side.setCheckEnabled (activeHelper != HelperTask::verify);
    measureButton.setEnabled (! busy);

    bool fromEngine = false;
    auto tel = proc.getLiveTelemetry (fromEngine);
    xtc::ht::ControlBlock control {};
    xtc::ht::PoseBlock pose {};
    xtc::ht::PosePrecisionBlock prec {};
    proc.getHeadTrackState (control, pose);
    const bool havePrec = proc.getHeadTrackPrecision (prec);
    if (control.enabled == 0 && nowMs - trackingSwitchedAt < 1000)     // just switched off: the engine
        tel.flags &= ~(uint32_t) (xtc::bridge::kFlagHeadTrackOn | xtc::bridge::kFlagHeadTrackLocked);   // says so a moment later
    if (! compareOwnedByEditor && (compareSwitchedAt == 0 || nowMs - compareSwitchedAt > 1500))
    {
        const bool extCompareOff = proc.isCompareOff()
                                || (fromEngine && (tel.flags & xtc::bridge::kFlagEngineNotRunning) == 0
                                    && (tel.flags & xtc::bridge::kFlagCompareOff) != 0);
        if (extCompareOff != compareOffState)
        {
            compareOffState = extCompareOff;
            updateSwitches();
        }
    }
    side.update (tel, fromEngine, compareOffState, control, pose, havePrec ? &prec : nullptr);

    bool trouble = false;
    const auto state = side.trackingState (trouble);
    const bool tracking = control.enabled != 0 || (tel.flags & xtc::bridge::kFlagHeadTrackOn) != 0;
    if (tracking != trackingShown || state != trackingText || trouble != trackingTrouble)
    {
        trackingShown = tracking;
        trackingText = state;
        trackingTrouble = trouble;
        updateSwitches();
        repaint (0, getHeight() - kFooter, getWidth(), kFooter);
    }
    updateNotice();

    const int positions = proc.getMyEarsPositions();
    if (positions != lastMyEars)
    {
        lastMyEars = positions;
        hasFileNow = positions > 0;
        view.setHasFile (hasFileNow);
        updateSwitches();
        syncProfileUi();
        resized();
    }
    else if (hasFileNow && ++profilePollTick >= 48)
    {
        profilePollTick = 0;
        syncProfileUi();
    }

    const bool engineRests = (tel.flags & (xtc::bridge::kFlagEngineNotRunning | xtc::bridge::kFlagHostBypassed)) != 0;
    if (fromEngine && ! engineRests && tel.sampleRate >= 8000)
        proc.syncDisplaySampleRate ((double) tel.sampleRate);
    if (const int v = proc.getCurveVersion(); v != lastVersion)
    {
        lastVersion = v;
        view.setCurves (proc.getCurves());
    }
}

void ClearXtcEditor::paint (juce::Graphics& g)
{
    g.fillAll (ui::bg());
    ui::say (g, ui::font (15.0f, Weight::medium), ui::ink(), "LucidField", (float) kEdge, (float) kHeader + 5.7f);

    if (profilePromptMode != 0)
    {
        const float base = (float) kHeader + 4.75f;
        if (profilePromptMode == 3)
        {
            ui::warnDot (g, (float) noticeArea.getX() - 13.0f, base, 12.5f);
            ui::sayIn (g, ui::font (12.5f), ui::ink(), profilePromptLabel, (float) noticeArea.getX(), base, (float) noticeArea.getWidth());
        }
        else
        {
            ui::say (g, ui::font (12.5f), ui::sub(), profilePromptLabel, (float) noticeArea.getX(), base);
            g.setColour (ui::line());
            g.fillRect ((float) profileEdit.getX(), (float) profileEdit.getBottom() - 1.0f, (float) profileEdit.getWidth(), 1.0f);
        }
    }
    else if (noticeText.isNotEmpty())
    {
        const auto l = ui::lines (ui::font (12.5f), 12.5f, ui::ink(), noticeText, (float) noticeArea.getWidth(), 1.5f);
        const float top = (float) kHeader - 0.5f * l.getHeight();
        l.draw (g, noticeArea.toFloat().withY (top).withHeight (l.getHeight() + 2.0f));
        if (noticeWarns)
            ui::warnDot (g, (float) noticeArea.getX() - 13.0f, top + 12.5f, 12.5f);
    }

    g.setColour (ui::line());
    g.fillRect (0, getHeight() - kFooter, getWidth(), 1);
    if (! measurePanel.isVisible() && trackingText.isNotEmpty())
    {
        const float base = (float) (getHeight() - kFooter / 2) + 5.0f, x = (float) trackingSwitch.getRight() + (trackingTrouble ? 27.0f : 14.0f);
        if (trackingTrouble)
            ui::warnDot (g, x - 13.0f, base, 12.5f);
        ui::sayIn (g, ui::font (12.5f), ui::sub(), trackingText, x, base, (float) output->getX() - x - 16.0f);
    }
}

void ClearXtcEditor::resized()
{
    if (output == nullptr)
        return;
    const bool measuring = measurePanel.isVisible();
    const int w = getWidth(), h = getHeight();

    themeButton.setBounds (w - kEdge - 21, kHeader - 15, 28, 28);
    measureButton.setButtonText (measuring ? K ("닫기") : K ("귀 측정"));
    const bool prompting = (! measuring && profilePromptMode != 0);
    auditionButton.setVisible (! measuring && ! prompting);
    profileButton.setVisible  (! measuring && ! prompting && hasFileNow);
    int x = ui::placeWords (measureButton, w - kEdge - 40, kHeader, true);
    if (prompting)
    {
        x = ui::placeWords (profileCancelButton, x - 26, kHeader, true);
        x = ui::placeWords (profileConfirmButton, x - 18, kHeader, true);
        if (profilePromptMode == 3)
        {
            noticeArea = { 164, 0, juce::jmax (120, x - 24 - 164), 2 * kHeader };
        }
        else
        {
            const int labelW = (int) std::ceil (ui::textWidth (ui::font (12.5f), profilePromptLabel)) + 12;
            const int editX  = 164 + labelW;
            const int editW  = juce::jlimit (120, 240, x - 22 - editX);
            noticeArea = { 164, 0, labelW, 2 * kHeader };
            profileEdit.setBounds (editX, kHeader - 14, editW, 26);
        }
    }
    else
    {
        if (! measuring)
            x = ui::placeWords (auditionButton, x - 26, kHeader, true);
        if (! measuring && hasFileNow)
        {
            const int pw = profileButton.idealWidth();
            profileButton.setBounds (x - 20 - pw + ui::kReach, kHeader - 14, pw, 28);
            x = profileButton.getX() + ui::kReach;
        }
        noticeArea = { 164, 0, juce::jmax (80, x - 26 - 28 - 164), 2 * kHeader };
    }
    if (noticeCloseButton.isVisible() && ! prompting)
    {
        const auto l = ui::lines (ui::font (12.5f), 12.5f, ui::ink(), noticeText, (float) noticeArea.getWidth(), 1.5f);
        noticeCloseButton.setBounds (noticeArea.getX() + (int) std::ceil (l.getWidth()) + 6, kHeader - 14, 28, 28);
    }

    // Two columns, the right one of nearly fixed width, over the strip with the switches
    const int below = h - 120, column = juce::jlimit (300, 360, juce::roundToInt (0.306f * (float) w));
    const int split = w - kEdge - column;
    view.setBounds (kEdge - ui::kReach, kTop, split - kGap - kEdge + 2 * ui::kReach, below + 6 - kTop);
    side.setBounds (split - kDotRoom, kTop, column + kDotRoom + ui::kReach, below - kTop);

    const int middle = h - kFooter / 2;
    compareSwitch.setBounds (kEdge, middle - 14, compareSwitch.idealWidth(), 28);
    trackingSwitch.setBounds (kEdge + view.columnWidth(), middle - 14, trackingSwitch.idealWidth(), 28);
    output->setBounds (w - kEdge - 196 + 9, middle - 15, 196, 30);

    measurePanel.setBounds (0, 2 * kHeader, w, h - 2 * kHeader);
    for (juce::Component* c : { (juce::Component*) &view, (juce::Component*) &side, (juce::Component*) &compareSwitch, (juce::Component*) &trackingSwitch, (juce::Component*) output.get() })
        c->setVisible (! measuring);
}
