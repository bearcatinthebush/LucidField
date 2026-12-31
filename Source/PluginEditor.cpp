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
    return hz < 1000.0f ? juce::String ((int) std::lround (hz)) + " Hz"
                        : (hz < 9950.0f ? juce::String (hz / 1000.0f, 1) : juce::String ((int) std::lround (hz / 1000.0f))) + " kHz";
}

juce::String reflectionName (const xtc::xray::Reflection& rf)
{
    if (rf.category == 0) return K ("책상·모니터");
    if (rf.category == 1) return rf.side < 0 ? K ("좌측 근접") : K ("우측 근접");
    if (rf.category == 2) return K ("천장·바닥");
    if (rf.category == 3) return rf.side < 0 ? K ("좌측 벽") : rf.side > 0 ? K ("우측 벽") : K ("측벽 반사");
    return K ("뒷벽 반사");
}

juce::String whole (float v) { return juce::String ((int) std::lround (v)); }
} // namespace

//==============================================================================
ResponseView::ResponseView()
{
    separationTab.setButtonText (K ("분리도"));
    filterTab.setButtonText (K ("필터"));
    roomTab.setButtonText (K ("방 진단"));
    separationTab.onClick = [this] { setTab (0); };
    filterTab.onClick     = [this] { setTab (1); };
    roomTab.onClick       = [this] { setTab (2); };
    ui::style (separationTab, Kind::tab);
    ui::style (filterTab, Kind::tab);
    ui::style (roomTab, Kind::tab);

    const char* simNames[3] = { "측면 반사 흡음 (−10 dB)", "천장·책상 억제 (−10 dB)", "좌석 중앙 정렬 (0 cm)" };
    for (int i = 0; i < 3; ++i)
    {
        simButtons[i].setButtonText (K (simNames[i]));
        simButtons[i].getProperties().set ("px", 11.5);
        ui::style (simButtons[i], Kind::text);
        simButtons[i].onClick = [this, i] { setRoomSimMask (roomSimMask ^ (1 << i)); };
        addChildComponent (simButtons[i]);
    }

    etcSubTab.setButtonText (K ("반사 ETC"));
    eqSubTab.setButtonText  (K ("룸 커브"));
    etcSubTab.getProperties().set ("px", 11.5);
    eqSubTab.getProperties().set  ("px", 11.5);
    ui::style (etcSubTab, Kind::tab);
    ui::style (eqSubTab,  Kind::tab);
    etcSubTab.onClick = [this] { setRoomSubView (0); };
    eqSubTab.onClick  = [this] { setRoomSubView (1); };
    etcSubTab.setToggleState (true, juce::dontSendNotification);
    addChildComponent (etcSubTab);
    addChildComponent (eqSubTab);

    const char* curveNames[4] = { "합산", "L·R", "L−R", "16k" };
    const char* curveTips[4]  = { "두 스피커를 함께 본 룸 커브예요.", "왼쪽과 오른쪽 스피커를 따로 봐요.",
                                  "왼쪽에서 오른쪽을 뺀 차이예요.", "20 Hz–16 kHz까지 넓게 봐요." };
    for (int i = 0; i < 4; ++i)
    {
        curveButtons[i].setButtonText (K (curveNames[i]));
        curveButtons[i].setTooltip (K (curveTips[i]));
        curveButtons[i].getProperties().set ("px", 11.0);
        ui::style (curveButtons[i], Kind::tab);
        curveButtons[i].onClick = [this, i]
        {
            if (i < 3) setRoomCurve (i, roomCurveWide);
            else       setRoomCurve (roomCurveMode, ! roomCurveWide);
        };
        addChildComponent (curveButtons[i]);
    }
    compareButton.onClick = [this] { setRoomCompare (! roomCompare); };
    saveButton.onClick    = [this] { if (onRoomMenu) onRoomMenu (saveButton); };
    saveButton.setTooltip (K ("비교할 기준 저장, 진단 요약 복사, 룸 커브 파일 내보내기"));
    addChildComponent (compareButton);
    addChildComponent (saveButton);

    measureButton.setButtonText (K ("귀 재기 시작"));
    ui::style (measureButton, Kind::filled);
    measureButton.onClick = [this] { if (onMeasure) onMeasure(); };

    for (auto* b : { &separationTab, &filterTab, &roomTab, &measureButton })
        addChildComponent (*b);
    measureButton.setVisible (true);
    setTab (0);
}

void ResponseView::setRoomSimMask (int mask)
{
    roomSimMask = mask & 7;
    for (int i = 0; i < 3; ++i)
        simButtons[i].setToggleState ((roomSimMask & (1 << i)) != 0, juce::dontSendNotification);
    repaint();
}

void ResponseView::setRoomSubView (int sub)
{
    const int clean = juce::jlimit (0, 1, sub);
    if (clean == roomSubView && tab == 2)
    {
        updateRoomButtons();
        return;
    }
    roomSubView = clean;
    pointed = -1;
    updateRoomButtons();
    if (hasFile && tab == 2 && roomReport.valid && roomSubView == 1)
        refreshRoomEqSnapshot();
    resized();
    repaint();
}

void ResponseView::updateRoomButtons()
{
    const bool showRoom = (hasFile && tab == 2 && roomReport.valid);
    etcSubTab.setVisible (showRoom);
    eqSubTab.setVisible  (showRoom);
    etcSubTab.setToggleState (roomSubView == 0, juce::dontSendNotification);
    eqSubTab.setToggleState  (roomSubView == 1, juce::dontSendNotification);
    for (int i = 0; i < 3; ++i)
        simButtons[i].setVisible (showRoom && roomSubView == 0);
    for (int i = 0; i < 4; ++i)
    {
        curveButtons[i].setVisible (showRoom && roomSubView == 1);
        curveButtons[i].setToggleState (i < 3 ? roomCurveMode == i : roomCurveWide, juce::dontSendNotification);
    }
    compareButton.setVisible (showRoom);
    saveButton.setVisible (showRoom);
    compareButton.setEnabled (hasRoomBaseline);
    compareButton.setToggleState (roomCompare, juce::dontSendNotification);
    juce::String tip = K ("비교할 기준이 없어요. [저장]에서 현재 상태를 기준으로 저장하세요.");
    if (hasRoomBaseline)
        tip = K ("저장한 기준이나 이전 측정을 지금 측정 뒤에 겹쳐 봐요.");
    if (isComparingRooms())
    {
        tip = juce::Time (roomBefore.savedEpochMs).formatted ("%m-%d %H:%M")
            + (roomBefore.fromHistory ? K ("에 잰 이전 측정과 비교하고 있어요.") : K ("에 저장한 기준과 비교하고 있어요."));
        if (roomBefore.sameAsNow)
            tip = K ("현재 측정과 동일한 기준이에요 — 변경 후 재측정하면 차이가 표시돼요");
        if (roomBefore.micCalMask != roomNow.micCalMask)
            tip += K (" 마이크 보정이 서로 달라서 높은 소리는 견줄 수 없어요.");
    }
    compareButton.setTooltip (tip);
}

void ResponseView::setRoomCurve (int mode, bool wide)
{
    roomCurveMode = juce::jlimit (0, 2, mode);
    roomCurveWide = wide;
    pointed = -1;
    loadRoomExtras();
    updateRoomButtons();
    repaint();
}

void ResponseView::setRoomCompare (bool on)
{
    roomCompare = on && hasRoomBaseline;
    pointed = -1;
    loadRoomExtras();
    updateRoomButtons();
    repaint();
}

void ResponseView::roomBaselineChanged()
{
    roomBefore = {};
    hasRoomBaseline = onHasRoomBaseline && onHasRoomBaseline();
    setRoomCompare (roomCompare);
}

void ResponseView::dropRoomData()
{
    roomReport.valid = false;
    roomEqPreview.load ({});
    roomEqSnap = {};
    fullCurve  = {};
    roomBefore = {};
    roomNow    = {};
}

const xtc::roomeq::FullRangeRoomCurve& ResponseView::getFullRoomCurve()
{
    if (! fullCurve.valid && hasFile && onNeedFullRoomCurve)
        fullCurve = onNeedFullRoomCurve();
    return fullCurve;
}

void ResponseView::loadRoomExtras()
{
    if (! hasFile || tab != 2 || ! roomReport.valid) return;
    if (roomCurveMode != 0 || roomCurveWide)
        getFullRoomCurve();
    if (! roomCompare) return;
    if (! roomNow.valid && onNeedRoomNow)       roomNow    = onNeedRoomNow();
    if (! roomBefore.valid && onNeedRoomBefore) roomBefore = onNeedRoomBefore();
}

void ResponseView::refreshRoomEqSnapshot()
{
    if (roomEqPreview.empty() && hasFile && onNeedRoomEqMaps)
    {
        const auto maps = onNeedRoomEqMaps();
        std::array<float, xtc::kRoomEqBins> tgt {};
        const bool hasTgt = (onNeedRoomEqTarget && onNeedRoomEqTarget (tgt));
        roomEqPreview.load (maps, hasTgt ? &tgt : nullptr);
    }
    roomEqSnap = roomEqPreview.evaluate (livePoseXCm, livePoseYCm, livePoseZCm, livePoseLocked);
}

void ResponseView::setMicCalSummary (uint32_t activeMask, uint64_t activeHashL, uint64_t activeHashR,
                                     uint32_t bakedMask,  uint64_t bakedHashL,  uint64_t bakedHashR)
{
    if (micCalActiveMask == activeMask && micCalActiveHashL == activeHashL && micCalActiveHashR == activeHashR
        && micCalBakedMask == bakedMask && micCalBakedHashL == bakedHashL && micCalBakedHashR == bakedHashR)
        return;
    micCalActiveMask  = activeMask;
    micCalActiveHashL = activeHashL;
    micCalActiveHashR = activeHashR;
    micCalBakedMask   = bakedMask;
    micCalBakedHashL  = bakedHashL;
    micCalBakedHashR  = bakedHashR;
    if (tab == 2) repaint();
}

void ResponseView::invalidateRoomViews()
{
    dropRoomData();
    if (hasFile && tab == 2)
    {
        refreshRoomXRay (true);
        updateRoomButtons();
        resized();
    }
    repaint();
}

void ResponseView::updateRoomEqPose (float xCm, float yCm, float zCm, bool trackingLocked)
{
    const bool changed = (trackingLocked != livePoseLocked)
                      || (trackingLocked && (std::abs (xCm - livePoseXCm) > 0.25f
                                             || std::abs (yCm - livePoseYCm) > 0.25f
                                             || std::abs (zCm - livePoseZCm) > 0.25f));
    livePoseXCm = xCm; livePoseYCm = yCm; livePoseZCm = zCm; livePoseLocked = trackingLocked;
    if (changed && hasFile && tab == 2 && roomSubView == 1 && ! roomEqPreview.empty())
    {
        refreshRoomEqSnapshot();
        repaint();
    }
}

void ResponseView::refreshRoomXRay (bool force)
{
    if (! hasFile || ! onNeedRoomXRay) return;
    if (force || ! roomReport.valid)
    {
        roomReport = onNeedRoomXRay();
        if (onNeedRoomEqMaps)
        {
            const auto maps = onNeedRoomEqMaps();
            std::array<float, xtc::kRoomEqBins> tgt {};
            const bool hasTgt = (onNeedRoomEqTarget && onNeedRoomEqTarget (tgt));
            roomEqPreview.load (maps, hasTgt ? &tgt : nullptr);
        }
        refreshRoomEqSnapshot();
        hasRoomBaseline = onHasRoomBaseline && onHasRoomBaseline();
        roomCompare = roomCompare && hasRoomBaseline;
    }
    loadRoomExtras();
    simButtons[0].setEnabled (roomReport.valid && roomReport.hasSideReflector);
    simButtons[1].setEnabled (roomReport.valid && roomReport.hasSymReflector);
    simButtons[2].setEnabled (roomReport.valid && roomReport.hasSeatOffset);
    if (! simButtons[0].isEnabled()) roomSimMask &= ~1;
    if (! simButtons[1].isEnabled()) roomSimMask &= ~2;
    if (! simButtons[2].isEnabled()) roomSimMask &= ~4;
    for (int i = 0; i < 3; ++i)
        simButtons[i].setToggleState ((roomSimMask & (1 << i)) != 0, juce::dontSendNotification);
}

void ResponseView::setPoseAnchors (std::vector<ClearXtcProcessor::PoseAnchorPoint> anchors)
{
    poseAnchors = std::move (anchors);
    stageDrawn.clear();
}

void ResponseView::setTab (int t)
{
    tab = juce::jlimit (0, 2, t);
    pointed = -1;
    separationTab.setToggleState (tab == 0, juce::dontSendNotification);
    filterTab.setToggleState (tab == 1, juce::dontSendNotification);
    roomTab.setToggleState (tab == 2, juce::dontSendNotification);
    if (tab == 2)
        refreshRoomXRay (false);
    updateRoomButtons();
    stageDrawn.clear();
    fitRange();
    resized();
    repaint();
}

void ResponseView::setHasFile (bool b)
{
    if (b == hasFile) return;
    hasFile = b;
    separationTab.setVisible (b);
    filterTab.setVisible (b);
    roomTab.setVisible (b);
    measureButton.setVisible (! b);
    if (! b) { roomReport = {}; dropRoomData(); roomSimMask = 0; hasCurveSep = false; poseAnchors.clear(); }
    setTab (tab);
}

void ResponseView::setCurves (ClearXtcProcessor::Curves c)
{
    curves = std::move (c);
    pointed = -1;
    dropRoomData();
    if (tab == 2)
    {
        refreshRoomXRay (true);
        updateRoomButtons();
        resized();
    }
    // Canonical 3-band separation (125-400 / 400-1.6k / 1.6-3.5k Hz, positive dB)
    // Used identically by top KPIs, Live Soundstage HUD, and [효과 확인] real-ear verification.
    limitHigh.clear();
    limitLow.clear();
    for (const float f : curves.f)
    {
        auto ramp = [f] (float a, float b) { return juce::jlimit (0.0f, 1.0f, std::log (juce::jmax (f, 1.0f) / a) / std::log (b / a)); };
        const float bassBump = juce::jmin (ramp (50.0f, 100.0f), 1.0f - ramp (300.0f, 600.0f));
        const float hiBase   = 6.0f + 6.0f * bassBump;
        const float loBase   = -juce::jmax (9.0f, hiBase);
        const float taper    = 0.5f * (1.0f + std::cos (juce::MathConstants<float>::pi * ramp (1000.0f, 1562.5f)));
        limitHigh.push_back (hiBase * taper);
        limitLow.push_back  (loBase * taper);
    }

    rebuildDisplayedBands();
    stageDrawn.clear();
    fitRange();
    repaint();
}

void ResponseView::setLiveVerify (const ClearXtcProcessor::LiveVerifyRecord& rec)
{
    liveVerify = rec;
    rebuildDisplayedBands();
    stageDrawn.clear();
    repaint();
}

void ResponseView::setClosedLoopInfo (const ClearXtcProcessor::ClosedLoopInfo& info)
{
    clInfo = info;
}

void ResponseView::rebuildDisplayedBands()
{
    const float edges[4] = { 125.0f, 400.0f, 1600.0f, 3500.0f };
    auto medianPos = [] (std::vector<float>& v, float defVal)
    {
        if (v.empty()) return defVal;
        const auto mid = v.begin() + (ptrdiff_t) (v.size() / 2);
        std::nth_element (v.begin(), mid, v.end());
        const float m = (v.size() & 1u) != 0u ? *mid : 0.5f * (*std::max_element (v.begin(), mid) + *mid);
        return std::isfinite (m) ? m : defVal;
    };

    if (curves.f.empty() || curves.sep.size() != curves.f.size())
    {
        hasCurveSep = liveVerify.valid;
        for (int b = 0; b < 3; ++b)
        {
            predBand[b] = 0.0f;
            band[b] = liveVerify.valid ? liveVerify.band100[b] : 0.0f;
            curveOnSep[b] = juce::jmax (0.0f, band[b]);
        }
        return;
    }

    for (int b = 0; b < 3; ++b)
    {
        std::vector<float> vOn, vOff;
        for (size_t i = 0; i < curves.f.size(); ++i)
        {
            if (curves.f[i] < edges[b] || curves.f[i] >= edges[b + 1]) continue;
            if (std::isfinite (curves.sep[i])) vOn.push_back (-curves.sep[i]);
            if (i < curves.ref.size() && std::isfinite (curves.ref[i])) vOff.push_back (-curves.ref[i]);
        }
        predBand[b]    = medianPos (vOn, 0.0f);
        curveOffSep[b] = juce::jmax (0.0f, medianPos (vOff, curveOffSep[b]));
        // Real-ear measured [효과 확인] takes priority over open-loop prediction;
        // Live Soundstage Front baseline matches top KPI 1:1 with 0.0 dB discrepancy.
        band[b]       = liveVerify.valid ? liveVerify.band100[b] : predBand[b];
        curveOnSep[b] = juce::jmax (0.0f, band[b]);
    }
    hasCurveSep = true;
}

void ResponseView::updateStageHud (const StageHudInput& in)
{
    stageIn = in;
    auto glide = [] (float& now, float target) { now += (target > now ? 0.55f : 0.28f) * (target - now); };
    glide (midDb,  in.tel.midRmsDb);
    glide (sideDb, in.tel.sideInRmsDb);
    for (int b = 0; b < 3; ++b)
    {
        glide (hudBandDb[b], in.tel.bandDb[b]);
        hudBandPan[b]   += 0.42f * (in.tel.bandPan[b]   - hudBandPan[b]);
        hudBandWidth[b] += 0.35f * (in.tel.bandWidth[b] - hudBandWidth[b]);
        hudBandCorr[b]  += 0.35f * (in.tel.bandCorr[b]  - hudBandCorr[b]);
    }
    for (int s = 0; s < 9; ++s)
        glide (hudStageArc[s], in.tel.stageArc[s]);

    if (! hasFile || tab != 0)
        return;

    juce::String look;
    auto add = [&look] (float v, float step) { look << (int) std::lround (v / step) << ' '; };
    for (int b = 0; b < 3; ++b)
    {
        add (hudBandDb[b], 0.4f); add (hudBandPan[b], 0.02f); add (hudBandWidth[b], 0.02f); add (hudBandCorr[b], 0.02f);
    }
    for (int s = 0; s < 9; ++s) add (hudStageArc[s], 0.015f);
    add (midDb, 0.5f); add (sideDb, 0.5f);
    add (stageIn.xCm, 0.2f); add (stageIn.yCm, 0.3f); add (stageIn.zCm, 0.2f); add (stageIn.yawDeg, 1.0f);
    add (stageIn.speakerHalfAngle, 0.2f);
    add (stageIn.tel.limiterGrDb, 0.25f); add (stageIn.tel.phaseGuardShare, 0.02f);
    look << (int) stageIn.compareIsOff << (int) stageIn.measureBypassed << (int) stageIn.trackingOn
         << (int) stageIn.headSeen << (int) stageIn.seatOff << ' ' << (int) stageIn.tel.flags << ' '
         << (int) stageIn.tel.poseBins << ' ' << (int) stageIn.tel.activeTaps << ' '
         << (int) hasCurveSep << ' ' << (int) stageIn.tel.earsPositions << ' ' << (int) poseAnchors.size();
    if (look != stageDrawn)
    {
        stageDrawn = look;
        repaint();
    }
}

void ResponseView::fitRange()
{
    topDb    = 15.0f;
    bottomDb = -15.0f;
}

std::vector<ResponseView::Line> ResponseView::linesShown() const
{
    const bool both = curves.spkDR.empty();
    std::vector<Line> l { { both ? K ("두 스피커") : K ("왼쪽 스피커"), &curves.spkD, ui::ink(), 2.0f, false } };
    if (! both) l.push_back ({ K ("오른쪽 스피커"), &curves.spkDR, ui::accent(), 2.0f, false });
    l.push_back ({ K ("한도"), &limitHigh, ui::sub(), 1.2f, true });
    return l;
}

juce::Rectangle<float> ResponseView::plotArea() const
{
    return { (float) ui::kReach + 26.0f, 102.0f, (float) getWidth() - 2.0f * (float) ui::kReach - 26.0f, (float) getHeight() - 124.0f };
}

juce::Rectangle<float> ResponseView::etcArea() const
{
    const float w = (float) getWidth() - 2.0f * (float) ui::kReach - 26.0f;
    const float h = juce::jlimit (64.0f, 168.0f, ((float) getHeight() - 228.0f) * 0.72f);
    return { (float) ui::kReach + 26.0f, 98.0f, w, h };
}

juce::Rectangle<float> ResponseView::reflectionRow (int i) const
{
    const float x0 = (float) ui::kReach, x1 = (float) (getWidth() - ui::kReach);
    const float lowY = etcArea().getBottom() + 26.0f;
    const float step = juce::jlimit (15.5f, 20.5f, ((float) getHeight() - 6.0f - (lowY + 24.0f) - 36.0f) / 3.0f);
    return { x0, lowY + 22.0f + (float) i * step - 0.72f * step, (x1 - x0) * 0.53f - 14.0f, step };
}

juce::Rectangle<float> ResponseView::roomEqPlotArea() const
{
    const float w = (float) getWidth() - 2.0f * (float) ui::kReach - 26.0f;
    const float h = juce::jmax (78.0f, (float) getHeight() - 102.0f - 44.0f);
    return { (float) ui::kReach + 26.0f, 102.0f, w, h };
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
    const int xFlt  = ui::placeWords (roomTab, right, 19, true) - 16;
    const int xSep  = ui::placeWords (filterTab, xFlt, 19, true) - 16;
    const int left  = ui::placeWords (separationTab, xSep, 19, true);
    column = juce::jlimit (76, 132, (left - 18 - ui::kReach) / 3);
    const int xEtc = ui::placeWords (eqSubTab, right, 82, true) - 18;
    ui::placeWords (etcSubTab, xEtc, 82, true);
    compareButton.place (saveButton.place (right, 50) - 16, 50);
    int xCurve = ui::placeWords (curveButtons[3], right, getHeight() - 12, true) - 20;
    for (int i = 2; i >= 0; --i)
        xCurve = ui::placeWords (curveButtons[i], xCurve, getHeight() - 12, true) - 12;
    measureButton.setBounds (ui::kReach, 152, 132, 36);

    const auto ea = etcArea();
    const float x0 = (float) ui::kReach;
    const float totalW = (float) (right - ui::kReach);
    const int simX = (int) std::lround (x0 + totalW * 0.53f) + 12;
    const int simStartY = (int) std::lround (ea.getBottom() + 36.0f);
    const int simStep = juce::jlimit (18, 24, (getHeight() - 10 - simStartY - 30) / 3);
    for (int i = 0; i < 3; ++i)
        ui::placeWords (simButtons[i], simX, simStartY + i * simStep + 9, false);
}

void ResponseView::mouseMove (const juce::MouseEvent& e)
{
    int now = -1;
    if (hasFile && tab == 2 && roomReport.valid && roomSubView == 0 && etcArea().expanded (4.0f).contains (e.position))
    {
        const auto ea = etcArea();
        const float frac = juce::jlimit (0.0f, 1.0f, (e.position.x - ea.getX()) / juce::jmax (1.0f, ea.getWidth()));
        const float ms   = frac * 25.0f;
        now = juce::jlimit (0, xtc::xray::Report::kEtcBins - 1, (int) std::lround (ms / xtc::xray::Report::kEtcStepMs));
    }
    else if (hasFile && tab == 2 && roomReport.valid && roomSubView == 1 && roomEqSnap.valid && roomEqPlotArea().expanded (4.0f).contains (e.position))
    {
        const auto pa = roomEqPlotArea();
        const float frac = juce::jlimit (0.0f, 1.0f, (e.position.x - pa.getX()) / juce::jmax (1.0f, pa.getWidth()));
        const double lo = roomCurveWide ? 20.0 : 25.0, hi = roomCurveWide ? 16000.0 : 600.0;
        const double fHz = lo * std::pow (hi / lo, (double) frac);
        const auto freq = roomFrequencies();                          // evenly spaced in octaves
        const double steps = std::log2 (fHz / (double) freq.front()) / std::log2 ((double) freq[1] / (double) freq[0]);
        now = juce::jlimit (0, (int) freq.size() - 1, (int) std::lround (steps));
    }
    else if (hasFile && tab == 1 && curves.f.size() > 1 && plotArea().expanded (4.0f).contains (e.position))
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

juce::String ResponseView::getTooltip() { return tooltipAt (getMouseXYRelative()); }

juce::String ResponseView::tooltipAt (juce::Point<int> at)
{
    if (! hasFile) return {};
    if (tab == 2 && roomReport.valid)
    {
        if (at.y <= 68 && at.x >= ui::kReach)
        {
            const int b = (at.x - ui::kReach) / juce::jmax (1, column);
            if (b > 2) return {};
            const auto kpi = roomKpis()[(size_t) b];
            const auto unit = roomSubView == 0 && b == 0 ? kpi.unit : " " + kpi.unit;
            const juce::String change = kpi.was.isEmpty() ? juce::String()
                                      : beforeWord() + " " + kpi.was + unit + K (" → 현재 ") + kpi.value + unit + K (" · ");
            if (roomSubView == 1)
            {
                if (! roomEqSnap.valid)
                    return {};
                if (showsFullCurve() && roomCurveMode != 0)
                {
                    if (b < 2)
                        return change + (b == 0 ? K ("25–600 Hz") : K ("600–4000 Hz")) + K ("에서 왼쪽과 오른쪽 스피커의 크기 차이(RMS)예요.");
                    const float d = fullCurve.lrMaxDiffDb;
                    return change + K ("25–4000 Hz에서 가장 벌어진 곳: ") + frequency (fullCurve.lrMaxDiffHz) + K ("에서 ")
                         + (d > 0.0f ? K ("왼쪽") : K ("오른쪽")) + K (" 스피커가 ") + ui::number (std::abs (d), 1) + K (" dB 커요.");
                }
                if (isComparingRooms())
                    return change + K (b == 0 ? "32–420 Hz에서 기준 곡선보다 가장 솟은 곳이에요."
                                              : b == 1 ? "35–150 Hz에서 기준 곡선과의 편차(표준편차)예요. 작을수록 평탄해요."
                                                       : "150–400 Hz에서 기준 곡선과의 편차(표준편차)예요. 작을수록 평탄해요.");
                if (b == 0)
                {
                    juce::String tip = K ("32–420 Hz 기준 곡선 대비 최대 공진 피크 ") + ui::number (roomEqSnap.rawPeakDb, 1, true)
                                     + " dB (" + juce::String ((int) std::lround (roomEqSnap.rawPeakHz)) + " Hz)";
                    if (roomEqSnap.rawDipDb < -0.5f && roomEqSnap.rawDipHz > 1.0f)
                        tip += K (" · 최대 딥 ") + ui::number (roomEqSnap.rawDipDb, 1)
                             + " dB (" + juce::String ((int) std::lround (roomEqSnap.rawDipHz)) + " Hz)";
                    return tip;
                }
                if (b == 1)
                    return K ("35–150 Hz 기준 곡선 대비 실측 룸 커브 편차(표준편차): ") + ui::number (roomEqSnap.rawStdLoDb, 2)
                         + K (" dB (Dirac ART·하우스 커브 등 완만한 성향은 기준 곡선으로 보존)");
                if (b == 2)
                    return K ("150–400 Hz 기준 곡선 대비 실측 룸 커브 편차(표준편차): ") + ui::number (roomEqSnap.rawStdHiDb, 2) + " dB";
                return {};
            }
            if (b == 0)
            {
                juce::String tip = change + K ("5대 항목 점수: 직접 ") + juce::String (roomReport.scoreDrr) + "/26 · "
                                 + K ("반사 ") + juce::String (roomReport.scoreEarly) + "/24 · "
                                 + K ("대칭 ") + juce::String (roomReport.scoreSym) + "/18 · "
                                 + K ("저역 ") + juce::String (roomReport.scoreBass) + "/16 · XTC "
                                 + juce::String (roomReport.scoreXtc) + "/16";
                if (roomReport.historySittings > 0)
                    tip += K (" (과거 ") + juce::String (roomReport.historySittings) + K ("회 일관성 ")
                         + juce::String ((int) std::lround (roomReport.historySimPct)) + K ("% · 반사 변화 ")
                         + ui::number (roomReport.historyDriftDb, 1, true) + " dB)";
                return tip;
            }
            if (b == 1)
                return change + K ("1/3옥타브 보정 DRR: 왼쪽 ") + ui::number (roomReport.drrLeftDb, 1, true)
                     + K (" · 오른쪽 ") + ui::number (roomReport.drrRightDb, 1, true)
                     + K (" dB (중저역 ") + ui::number (roomReport.drrLowMidDb, 1, true)
                     + K (" / 중고역 ") + ui::number (roomReport.drrMidHiDb, 1, true)
                     + K (" dB) · 잔향 T15 ") + whole (roomReport.edtMs)
                     + K (" ms (저역 125–350 Hz ") + whole (roomReport.t15LowMs) + K (" · 중역 350–1k Hz ") + whole (roomReport.t15MidMs)
                     + K (" · 고역 1–4k Hz ") + whole (roomReport.t15HighMs)
                     + K (" ms) · 반대귀 반사 ") + ui::number (roomReport.contraEarlyDb, 1) + " dB";
            if (b == 2)
                return change + K ("GCC-PHAT 도착 시간차 ") + ui::number (roomReport.lrArrivalLagUs, 0, true)
                     + K (" μs · 직접음 음량차 ") + ui::number (roomReport.lrLevelDiffDb, 2, true)
                     + K (" dB · 저역 좌우차 ") + ui::number (roomReport.bassLrAsymDb, 1) + " dB";
        }
        if (roomSubView == 0)
            for (int i = 0; i < (int) juce::jmin<size_t> (roomReport.reflections.size(), 3); ++i)
                if (reflectionRow (i).contains (at.toFloat()))
                    return reflectionTooltip (roomReport.reflections[(size_t) i]);
        if (roomSubView == 1 && at.y >= getHeight() - 26)
        {
            juce::String tip = K ("실측 룸 커브(25–534 Hz, 450 ms 가변 창)예요. 측정만 표시하며 오디오 신호는 변경하지 않아요.");
            if (showsFullCurve())
                tip = K ("두 귀에 닿는 소리로 본 스피커별 룸 커브(20 Hz–20 kHz, 150 ms 가변 창)예요. 측정만 표시하며 오디오 신호는 변경하지 않아요.");
            else if (isComparingRooms())
                tip = K ("비교하는 동안은 머리 위치를 따라가지 않고, 두 측정을 각각 잰 자리에서 150 ms 창으로 그려요.");
            if (micCalActiveMask != 0u)
            {
                const juce::String ch = (micCalActiveMask == 3u) ? "L·R" : (micCalActiveMask == 1u ? "L" : "R");
                const bool lAct = (micCalActiveMask & 1u) != 0u, rAct = (micCalActiveMask & 2u) != 0u;
                const bool lBak = (micCalBakedMask  & 1u) != 0u, rBak = (micCalBakedMask  & 2u) != 0u;
                const bool conflict = (lAct && lBak && micCalActiveHashL != micCalBakedHashL)
                                   || (rAct && rBak && micCalActiveHashR != micCalBakedHashR);
                const bool exactBaked = ! conflict && (! lAct || (lBak && micCalActiveHashL == micCalBakedHashL))
                                                   && (! rAct || (rBak && micCalActiveHashR == micCalBakedHashR));
                tip += K (" · 이어마이크 보정(") + ch
                     + (conflict ? K (") 다른 보정 포함됨 (재측정 시 교체)")
                                 : exactBaked ? K (") 측정 시 반영됨") : K (") 실시간 반영 중"));
            }
            else if (micCalBakedMask != 0u)
            {
                tip += K (" · 현재 측정 파일에는 이전 마이크 보정이 포함되어 있어요");
            }
            return tip;
        }
        return {};
    }
    if (tab == 0)
    {
        if (at.y > 68)
        {
            const float x0 = (float) ui::kReach, totalW = (float) (getWidth() - 2 * ui::kReach);
            const float splitX = x0 + totalW * 0.47f + 10.0f;
            if ((float) at.x < splitX)
                return K ("실시간 음장 레이더예요. 점선 안쪽이 실제 스피커 각도이며, XTC가 켜지면 음상이 좌우 끝(±90°)까지 넓어져요.");
            const float hudBottom = (float) getHeight() - 6.0f;
            const float kpiLineY  = hudBottom - 54.0f;
            if ((float) at.y >= kpiLineY)
                return K ("음장 폭은 실제 스피커 각도 대비 음상이 넓어진 비율, 위상 상관은 좌우 신호 일치도(+1 모노 · 0 스테레오 · −1 역위상), 실효 분리는 지금 음악 기준 체감 좌우 분리도예요.");
            float liveSep[3] {}, offSep[3] {};
            bool xtcActive = false;
            computeLiveBandSep (liveSep, offSep, xtcActive);
            const float barHdrY  = 102.0f + 16.0f;
            const float barAvail = juce::jmax (72.0f, kpiLineY - 12.0f - (barHdrY + 12.0f));
            const float barStep  = juce::jlimit (24.0f, 44.0f, barAvail / 3.0f);
            const float barTop   = barHdrY + 12.0f + juce::jmax (0.0f, 0.5f * (barAvail - 3.0f * barStep));
            if ((float) at.y < barTop || (float) at.y >= barTop + 3.0f * barStep)
                return {};
            const int b = juce::jlimit (0, 2, (int) std::floor (((float) at.y - barTop) / juce::jmax (1.0f, barStep)));
            const char* bLabels[3] = { "저음(125–400 Hz)", "중음(400–1.6 kHz)", "중고음(1.6–3.5 kHz)" };
            auto timesStr = [] (float db)
            {
                const float x = std::pow (10.0f, juce::jmax (0.0f, db) / 20.0f);
                return x >= 10.0f ? juce::String ((int) std::lround (x)) : juce::String (x, 1);
            };
            const juce::String basis = liveVerify.valid ? K (" (정면 실측 기준)") : K (" (정면 예측 기준)");
            if (! xtcActive)
                return K (bLabels[b]) + K (" 크로스토크 캔슬: 현재 XTC 꺼짐 — 원래 ") + ui::number (-offSep[b], 1)
                     + K (" dB (반대 귀 소리 약 ") + timesStr (offSep[b]) + K ("배 감소)");
            return K (bLabels[b]) + K (" 크로스토크 캔슬") + basis + K (": 원래 ") + ui::number (-offSep[b], 1) + K (" dB (") + timesStr (offSep[b])
                 + K ("배) → 지금 ") + ui::number (-liveSep[b], 1) + K (" dB (반대 귀 소리 약 ") + timesStr (liveSep[b])
                 + K ("배 감소). 회색이 원래 상태, 청록색이 XTC로 늘어난 감쇠예요.");
        }
    }
    else if (at.y > 94)
    {
        return {};
    }
    else if (at.y > 68)
    {
        return K ("옆에서 나는 소리에만 거는 필터예요. 가운데 소리는 두 스피커에서 그대로 나와요.");
    }
    if (at.x >= getWidth() - ui::kReach - 135 && at.y >= 38 && at.y <= 68)
    {
        return liveVerify.valid
            ? K ("효과 확인에서 실제 귀 마이크로 녹음한 크로스토크 캔슬(방 포함 0–100 ms) 실측 수치예요. 낮을수록 반대쪽 귀 소리가 더 많이 지워져요.")
            : K ("귀 측정값으로 계산한 정면 예측 크로스토크 캔슬이에요. [귀 측정 → 효과 확인]을 실행하면 실제 귀 실측 수치로 바뀌어요.");
    }
    const char* bNames[] = { "저음", "중음", "중고음" };
    const char* range[]  = { "125–400 Hz", "400–1.6 kHz", "1.6–3.5 kHz" };
    const int b = (at.x - ui::kReach) / juce::jmax (1, column);
    if (at.x < ui::kReach || b > 2) return {};
    if (liveVerify.valid)
    {
        juce::String tip = K (bNames[b]) + "(" + K (range[b]) + K (") 실측 크로스토크 캔슬: ")
                         + ui::number (-liveVerify.band100[b], 1) + K (" dB (방 포함 0–100 ms · 직접음 ")
                         + ui::number (-liveVerify.band6[b], 1) + K (" dB)");
        if (b == 1 && liveVerify.core100 > 0.01f)
            tip += K (" · 핵심(250–1k) ") + ui::number (-liveVerify.core100, 1) + " dB";
        tip += K (". 예측값 ") + ui::number (-predBand[b], 1) + K (" dB · XTC 끄면 ") + ui::number (-curveOffSep[b], 1)
             + K (" dB. 낮을수록 반대쪽 귀 소리가 더 많이 지워져요.");
        return tip;
    }
    juce::String tip = K (bNames[b]) + "(" + K (range[b]) + K (") 정면 예측 크로스토크 캔슬: ")
                     + ui::number (-predBand[b], 1) + K (" dB (XTC 끄면 ") + ui::number (-curveOffSep[b], 1) + K (" dB)");
    if (clInfo.active)
    {
        const float clPost = (b == 0) ? clInfo.postLowDb : (b == 1 ? clInfo.postMidDb : clInfo.postHighDb);
        tip += K (" · 2차 보정 ") + ui::number (clPost, 1) + " dB";
    }
    tip += K (". [귀 측정 → 효과 확인]을 실행하면 실제 귀 실측 수치로 바뀌어요.");
    return tip;
}

juce::String ResponseView::reflectionTooltip (const xtc::xray::Reflection& rf) const
{
    juce::String t = reflectionName (rf);
    if (rf.geomKind == 1 || rf.geomKind == 2)
        t = (rf.geomKind == 2 ? K ("좌우 대칭 벽") : rf.side < 0 ? K ("좌측 벽") : K ("우측 벽")) + K (" 추정: 스피커 옆 ") + whole (rf.spkWallGapCm)
          + K (" cm (중앙에서 ") + whole (rf.wallDistCm) + K (" cm) · 반사점 귀 앞 ") + whole (rf.hitForwardCm) + " cm";
    else if (rf.geomKind == 3)
        t = (rf.category == 0 ? K ("책상·모니터 면") : K ("천장·바닥 면")) + K (" 추정: 귀-트위터 축에서 수직 ") + whole (rf.planeOffsetCm)
          + K (" cm · 반사점 앞 ") + whole (rf.hitForwardCm) + " cm";
    else if (rf.geomKind == 4)
        t = K ("뒷벽 추정: 머리 뒤 약 ") + whole (rf.rearDistCm) + " cm";
    t += K (" · 좌 ") + ui::number (rf.leftDb, 1) + K (" / 우 ") + ui::number (rf.rightDb, 1) + K (" dB · 반대귀 ") + ui::number (rf.contraDb, 1)
       + K (" dB · 일관성 ") + whole (100.0f * rf.coherence) + "%";
    if (rf.geomKind != 0)
        t += K (" (1차 거울 반사 기하 추정치 · 스피커 거리·각도 기준)");
    return t;
}

// Plain characters only ("-", not "−"): this is pasted into other programs
juce::String ResponseView::roomSummaryText (juce::Time day)
{
    if (! roomReport.valid) return {};
    const auto& r = roomReport;
    const auto& full = getFullRoomCurve();
    const auto room = roomEqPreview.evaluate (0.0f, 0.0f, 0.0f, false);
    auto num = [] (float v, int decimals = 1, bool plus = false) { return ui::number (v, decimals, plus).replace (K ("−"), "-"); };
    static const char* const calibrated[4] = { "없음", "L", "R", "L·R" };

    juce::String t = K ("[LucidField 방 진단 요약 · ") + day.formatted ("%Y-%m-%d") + K (" · 마이크 보정 ") + K (calibrated[full.micCalMask & 3u]) + "]\n";
    t += K ("방 점수: ") + juce::String (r.roomScore) + K ("점 (직접 ") + juce::String (r.scoreDrr) + K ("/26 · 반사 ") + juce::String (r.scoreEarly)
       + K ("/24 · 대칭 ") + juce::String (r.scoreSym) + K ("/18 · 저역 ") + juce::String (r.scoreBass) + K ("/16 · XTC ") + juce::String (r.scoreXtc) + "/16)\n";
    t += K ("직접음 비(DRR): ") + num (0.5f * (r.drrLeftDb + r.drrRightDb), 1, true) + K (" dB (좌 ") + num (r.drrLeftDb, 1, true) + K (" / 우 ") + num (r.drrRightDb, 1, true)
       + K (") | 좌석 편차: ") + num (r.lrSeatOffsetCm, 1, true) + K (" cm | 음량차: ") + num (r.lrLevelDiffDb, 1, true) + " dB\n";
    t += K ("3대역 잔향 T15: 저역(125-350 Hz) ") + whole (r.t15LowMs) + K (" ms · 중역(350-1k Hz) ") + whole (r.t15MidMs)
       + K (" ms · 고역(1-4k Hz) ") + whole (r.t15HighMs) + " ms\n";
    t += K ("주요 반사:");
    if (r.reflections.empty()) t += K (" 뚜렷한 초기 반사 없음");
    t += "\n";
    for (size_t i = 0; i < juce::jmin<size_t> (r.reflections.size(), 3); ++i)
    {
        const auto& rf = r.reflections[i];
        t += "  " + juce::String ((int) i + 1) + ") " + reflectionName (rf) + " " + num (rf.delayMs) + " ms (" + whole (rf.pathCm) + " cm) " + num (rf.relDb) + " dB";
        if (rf.geomKind == 1 || rf.geomKind == 2)
            t += K (" — 스피커 옆 약 ") + whole (rf.spkWallGapCm) + K (" cm · 반사점 귀 앞 ") + whole (rf.hitForwardCm) + " cm";
        else if (rf.geomKind == 3)
            t += K (" — 귀-트위터 축에서 수직 약 ") + whole (rf.planeOffsetCm) + K (" cm · 앞 ") + whole (rf.hitForwardCm) + " cm";
        else if (rf.geomKind == 4)
            t += K (" — 머리 뒤 약 ") + whole (rf.rearDistCm) + " cm";
        t += "\n";
    }
    juce::StringArray modes;
    for (size_t i = 0; i < juce::jmin<size_t> (r.modes.size(), 2); ++i)
        modes.add (whole (r.modes[i].freqHz) + " Hz (" + num (r.modes[i].excessDb, 1, true) + " dB)");
    t += K ("룸모드: ") + (modes.isEmpty() ? K ("뚜렷한 저역 공진 없음") : modes.joinIntoString (K (" · ")));
    if (room.valid) t += K (" | 룸 커브 기복: 저역 ") + num (room.rawStdLoDb) + K (" / 중저역 ") + num (room.rawStdHiDb) + " dB";
    if (full.valid) t += K (" | 좌우차(25-600): ") + num (full.lrDiffRmsLoDb) + " dB";
    t += "\n";
    if (isComparingRooms())
        t += (roomBefore.fromHistory ? K ("이전 측정 대비") : K ("기준 대비")) + K (": 방 점수 ") + num ((float) (r.roomScore - roomBefore.roomScore), 0, true)
           + K (" · DRR ") + num (0.5f * (r.drrLeftDb + r.drrRightDb - roomBefore.drrLeftDb - roomBefore.drrRightDb), 1, true)
           + K (" dB · 초기반사 ") + num (r.earlyRatioDb - roomBefore.earlyRatioDb, 1, true) + " dB\n";
    return t;
}

void ResponseView::paintRoomXRay (juce::Graphics& g)
{
    const float x0 = (float) ui::kReach, x1 = (float) (getWidth() - ui::kReach);
    if (! roomReport.valid)
    {
        ui::say (g, ui::font (13.0f), ui::sub(), K ("150 ms 방 응답이 있는 귀 측정 파일에서 방 진단을 볼 수 있어요."), x0, 120.0f);
        return;
    }

    const auto& rep = roomReport;
    const bool comparing = isComparingRooms();
    paintRoomKpis (g, roomKpis());

    const auto ea = etcArea();
    const auto tiny = ui::font (11.5f);
    const float capRight = juce::jmax (x0 + 80.0f, (float) etcSubTab.getX() - 6.0f);
    const bool hovering = pointed >= 0 && pointed < xtc::xray::Report::kEtcBins;
    auto louder = [] (const auto& snap, int b) { return juce::jmax (snap.etcLeftDb[(size_t) b], snap.etcRightDb[(size_t) b]); };
    if (hovering && comparing)
    {
        const float now = louder (rep, pointed), was = louder (roomBefore, pointed);
        const juce::String cap = juce::String ((float) pointed * xtc::xray::Report::kEtcStepMs, 1) + K (" ms · 현재 ") + ui::number (now, 1)
                               + " / " + beforeWord() + " " + ui::number (was, 1) + K (" dB (차이 ") + ui::number (now - was, 1, true) + ")";
        ui::sayIn (g, tiny, ui::ink(), cap, x0, 84.0f, capRight - x0);
    }
    else if (comparing)
    {
        std::vector<RoomLine> named (1);
        named[0].colour = ui::mute();
        named[0].stroke = Stroke::dashed;
        named[0].name   = K (roomBefore.label) + K (" · 초기 반사 ") + ui::number (rep.earlyRatioDb - roomBefore.earlyRatioDb, 1, true) + " dB";
        named[0].shortName = K (roomBefore.label);
        paintRoomLegend (g, named, x0, capRight);
    }
    else if (hovering)
    {
        const float msVal = (float) pointed * xtc::xray::Report::kEtcStepMs;
        const juce::String cap = juce::String (msVal, 1) + " ms (" + juce::String ((int) std::lround (msVal * 34.3f))
                               + " cm) · L " + ui::number (rep.etcLeftDb[(size_t) pointed], 1)
                               + " / R " + ui::number (rep.etcRightDb[(size_t) pointed], 1) + " dB";
        ui::sayIn (g, tiny, ui::ink(), cap, x0, 84.0f, capRight - x0);
    }
    else
    {
        auto scores = [&rep] (bool outOf)
        {
            auto one = [outOf] (int points, const char* most) { return juce::String (points) + (outOf ? most : ""); };
            return K ("직접 ") + one (rep.scoreDrr, "/26") + K (" · 반사 ") + one (rep.scoreEarly, "/24") + K (" · 대칭 ") + one (rep.scoreSym, "/18")
                 + K (" · 저역 ") + one (rep.scoreBass, "/16") + " · XTC " + one (rep.scoreXtc, "/16");
        };
        juce::StringArray caps { scores (true), scores (false) };
        if (rep.historySittings > 0)
            caps.insert (0, caps[0] + K (" · 일관성 ") + juce::String ((int) std::lround (rep.historySimPct)) + "%");
        int i = 0;
        while (i + 1 < caps.size() && ui::textWidth (tiny, caps[i]) > capRight - x0) ++i;
        ui::sayIn (g, tiny, ui::sub(), caps[i], x0, 84.0f, capRight - x0);
    }

    const auto axis = ui::font (10.5f);
    auto xMs = [&] (float ms) { return ea.getX() + ea.getWidth() * juce::jlimit (0.0f, 1.0f, ms / 25.0f); };
    auto yDb = [&] (float dbVal) { return ea.getY() + (0.0f - juce::jlimit (-34.0f, 0.0f, dbVal)) / 34.0f * ea.getHeight(); };
    for (const float d : { 0.0f, -10.0f, -20.0f, -30.0f })
    {
        const float ly = std::round (yDb (d));
        g.setColour (std::abs (d) < 0.1f ? ui::off() : ui::grid());
        g.fillRect (ea.getX(), ly, ea.getWidth(), 1.0f);
        ui::say (g, axis, ui::mute(), ui::number (d, 0), ea.getX() - 8.0f, ly + 4.0f, 1.0f);
    }
    for (const float ms : { 0.0f, 5.0f, 10.0f, 15.0f, 20.0f, 25.0f })
    {
        const float lx = xMs (ms);
        const float anc = ms < 0.5f ? 0.0f : ms > 24.5f ? 1.0f : 0.5f;
        ui::say (g, axis, ui::mute(), ms > 24.5f ? "25 ms" : juce::String ((int) ms), lx, ea.getBottom() + 14.0f, anc);
    }
    {
        juce::Graphics::ScopedSaveState st (g);
        g.reduceClipRegion (ea.expanded (0.0f, 1.0f).getSmallestIntegerContainer());
        juce::Path pL, pR, fill;
        for (int b = 0; b < xtc::xray::Report::kEtcBins; ++b)
        {
            const float px = xMs ((float) b * xtc::xray::Report::kEtcStepMs);
            const float yl = yDb (rep.etcLeftDb[(size_t) b]);
            const float yr = yDb (rep.etcRightDb[(size_t) b]);
            if (b == 0) { pL.startNewSubPath (px, yl); pR.startNewSubPath (px, yr); fill.startNewSubPath (px, ea.getBottom()); fill.lineTo (px, juce::jmin (yl, yr)); }
            else        { pL.lineTo (px, yl); pR.lineTo (px, yr); fill.lineTo (px, juce::jmin (yl, yr)); }
        }
        fill.lineTo (xMs ((float) (xtc::xray::Report::kEtcBins - 1) * xtc::xray::Report::kEtcStepMs), ea.getBottom());
        fill.closeSubPath();
        g.setColour (ui::wash());
        g.fillPath (fill);
        if (comparing)
        {
            juce::Path before, dashed;
            for (int b = 0; b < xtc::xray::Report::kEtcBins; ++b)
            {
                const juce::Point<float> p (xMs ((float) b * xtc::xray::Report::kEtcStepMs), yDb (louder (roomBefore, b)));
                if (b == 0) before.startNewSubPath (p); else before.lineTo (p);
            }
            const float dashLen[2] = { 3.0f, 3.0f };
            juce::PathStrokeType (1.2f, juce::PathStrokeType::curved, juce::PathStrokeType::butt).createDashedStroke (dashed, before, dashLen, 2);
            g.setColour (ui::mute());
            g.fillPath (dashed);
        }
        g.setColour (ui::accent());
        g.strokePath (pR, juce::PathStrokeType (1.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
        g.setColour (ui::ink());
        g.strokePath (pL, juce::PathStrokeType (1.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

        for (size_t i = 0; i < rep.reflections.size() && i < 4; ++i)
        {
            const auto& rf = rep.reflections[i];
            if (rf.delayMs > 24.8f) continue;
            const float rx = xMs (rf.delayMs), ry = yDb (rf.relDb);
            const auto col = rf.relDb > -11.0f ? ui::warn() : (rf.side > 0 ? ui::accent() : ui::ink());
            g.setColour (ui::bg());
            g.fillEllipse (rx - 4.0f, ry - 4.0f, 8.0f, 8.0f);
            g.setColour (col);
            g.fillEllipse (rx - 2.6f, ry - 2.6f, 5.2f, 5.2f);
        }
        if (hovering)
        {
            const float px = xMs ((float) pointed * xtc::xray::Report::kEtcStepMs);
            g.setColour (ui::mute());
            g.fillRect (px - 0.5f, ea.getY(), 1.0f, ea.getHeight());
        }
    }

    // Lower 2-column detail: Left = detected reflections + room modes, Right = interactive 8-state What-If simulator
    const float lowY = ea.getBottom() + 26.0f;
    const float splitX = x0 + (x1 - x0) * 0.53f;
    const float leftEnd = splitX - 14.0f;
    const float rightStart = splitX + 2.0f;

    ui::say (g, tiny, ui::sub(), K ("주요 반사 · 룸모드"), x0, lowY);
    ui::say (g, tiny, ui::sub(), K ("가상 개선 시뮬레이션"), rightStart, lowY);
    g.setColour (ui::line());
    g.fillRect (x0, lowY + 7.0f, leftEnd - x0, 1.0f);
    g.fillRect (rightStart, lowY + 7.0f, x1 - rightStart, 1.0f);

    const float barY = (float) getHeight() - 6.0f;
    const float rowStep = juce::jlimit (15.5f, 20.5f, (barY - (lowY + 24.0f) - 36.0f) / 3.0f);
    const int nShow = (int) juce::jmin<size_t> (rep.reflections.size(), 3);
    for (int i = 0; i < nShow; ++i)
    {
        const auto& rf = rep.reflections[(size_t) i];
        const float by = lowY + 22.0f + (float) i * rowStep;
        if (rf.relDb > -11.0f)
            ui::warnDot (g, x0 + 3.0f, by, 9.0f);
        const float tx = rf.relDb > -11.0f ? x0 + 11.0f : x0;
        const juce::String desc = reflectionName (rf) + " " + juce::String (rf.delayMs, 1) + " ms (" + juce::String ((int) std::lround (rf.pathCm)) + " cm)";
        const juce::String valStr = ui::number (rf.relDb, 1) + " dB";
        const float vw = ui::say (g, tiny, rf.relDb > -11.0f ? ui::ink() : ui::sub(), valStr, leftEnd, by, 1.0f);
        ui::sayIn (g, tiny, ui::ink(), desc, tx, by, leftEnd - tx - vw - 6.0f);
    }
    if (nShow == 0)
        ui::sayIn (g, tiny, ui::sub(), K ("뚜렷한 초기 반사가 없어요"), x0, lowY + 22.0f, leftEnd - x0);

    const float modeY = lowY + 24.0f + (float) juce::jmax (1, nShow) * rowStep;
    g.setColour (ui::line());
    g.fillRect (x0, modeY - 11.0f, leftEnd - x0, 1.0f);
    juce::String modeStr;
    if (rep.modes.empty())
        modeStr = K ("룸모드: 뚜렷한 저역 공진 없음");
    else
    {
        juce::StringArray msArr;
        for (size_t i = 0; i < rep.modes.size() && i < 2; ++i)
            msArr.add (juce::String ((int) std::lround (rep.modes[i].freqHz)) + " Hz (" + ui::number (rep.modes[i].excessDb, 1, true) + ")");
        modeStr = K ("룸모드: ") + msArr.joinIntoString (" · ") + " dB";
    }
    const auto modeFont = ui::font (11.0f);
    if (ui::textWidth (modeFont, modeStr) > leftEnd - x0)
        modeStr = modeStr.fromFirstOccurrenceOf (": ", false, false);
    ui::sayIn (g, modeFont, ui::sub(), modeStr, x0, modeY + 2.0f, leftEnd - x0);

    const juce::String symNote = std::abs (rep.drrAsymDb) < 0.8f
                               ? K ("좌우 방 반사 균형이 고른 편이에요")
                               : rep.drrAsymDb > 0.0f
                                 ? K ("오른쪽이 더 트임 · 좌측 반사 ") + ui::number (rep.drrAsymDb, 1, true) + " dB"
                                 : K ("왼쪽이 더 트임 · 우측 반사 ") + ui::number (-rep.drrAsymDb, 1, true) + " dB";
    ui::sayIn (g, ui::font (11.0f), ui::mute(), symNote, x0, modeY + 16.5f, leftEnd - x0);

    // Draw crisp vector check circles beside the 3 simulator toggle buttons
    for (int i = 0; i < 3; ++i)
    {
        const auto bnd = simButtons[i].getBounds().toFloat();
        const float cy = bnd.getCentreY(), cx = rightStart + 5.0f;
        const bool on = (roomSimMask & (1 << i)) != 0;
        const bool en = simButtons[i].isEnabled();
        if (on && en)
        {
            g.setColour (ui::accent());
            g.fillEllipse (cx - 3.8f, cy - 3.8f, 7.6f, 7.6f);
        }
        else
        {
            g.setColour (en ? ui::off() : ui::line());
            g.drawEllipse (cx - 3.6f, cy - 3.6f, 7.2f, 7.2f, 1.2f);
        }
    }

    const float resY = (float) simButtons[2].getBottom() + 12.0f;
    g.setColour (ui::line());
    g.fillRect (rightStart, resY - 11.0f, x1 - rightStart, 1.0f);
    if (roomSimMask == 0)
    {
        ui::sayIn (g, ui::font (11.0f), ui::mute(), K ("위 항목을 눌러 개선 폭을 예측해 보세요"), rightStart, resY + 2.0f, x1 - rightStart);
        const auto metaFont = ui::font (10.5f);
        juce::String diagMeta = K ("T15 저 ") + ui::number (rep.t15LowMs, 0) + K (" · 중 ") + ui::number (rep.t15MidMs, 0)
                              + K (" · 고 ") + ui::number (rep.t15HighMs, 0) + " ms";
        const juce::String contra = K (" · 반대귀 ") + ui::number (rep.contraEarlyDb, 1) + " dB";
        if (ui::textWidth (metaFont, diagMeta + contra) <= x1 - rightStart)
            diagMeta += contra;
        ui::sayIn (g, metaFont, ui::mute(), diagMeta, rightStart, resY + 16.5f, x1 - rightStart);
    }
    else
    {
        const float dCore = rep.simCoreGainDb[(size_t) roomSimMask];
        const float dHi   = rep.simHiGainDb[(size_t) roomSimMask];
        const bool better = (dCore >= 0.05f || dHi >= 0.05f);
        const juce::String pred = K ("예상 개선: 핵심 ") + ui::number (dCore, 2, true)
                                + K (" · 고역 ") + ui::number (dHi, 2, true) + " dB";
        ui::sayIn (g, ui::font (11.5f, Weight::medium), better ? ui::accent() : ui::ink(), pred, rightStart, resY + 2.0f, x1 - rightStart);
        ui::sayIn (g, ui::font (10.5f), ui::mute(), K ("실측 150 ms 교차검증 예측치"), rightStart, resY + 16.5f, x1 - rightStart);
    }
}

int ResponseView::MarkedWord::place (int right, int middleY)
{
    const int w = (int) std::ceil (ui::textWidth (ui::font (11.5f, Weight::medium), getButtonText())) + 12;
    setBounds (right - w - ui::kReach, middleY - 14, w + 2 * ui::kReach, 28);
    return right - w;
}

void ResponseView::MarkedWord::paintButton (juce::Graphics& g, bool over, bool)
{
    const bool on = mark == Mark::ring && getToggleState();
    const float a = isEnabled() ? 1.0f : 0.38f;
    const auto words = (on ? ui::accent() : over && isEnabled() ? ui::sub() : ui::ink()).withMultipliedAlpha (a);
    const float x = (float) ui::kReach, right = (float) (getWidth() - ui::kReach), cy = 0.5f * (float) getHeight(), base = cy + 0.38f * 11.5f;
    const auto f = ui::font (11.5f, on ? Weight::medium : Weight::regular);
    if (mark == Mark::arrow)
    {
        ui::say (g, f, words, getButtonText(), x, base);
        juce::Path v;
        v.startNewSubPath (right - 6.4f, cy - 1.8f);
        v.lineTo (right - 3.2f, cy + 1.8f);
        v.lineTo (right, cy - 1.8f);
        g.setColour (ui::mute().withMultipliedAlpha (a));
        g.strokePath (v, juce::PathStrokeType (1.3f));
        return;
    }
    if (on)
    {
        g.setColour (ui::accent().withMultipliedAlpha (a));
        g.fillEllipse (x, cy - 3.8f, 7.6f, 7.6f);
    }
    else
    {
        g.setColour (ui::off().withMultipliedAlpha (a));
        g.drawEllipse (x + 0.2f, cy - 3.6f, 7.2f, 7.2f, 1.2f);
    }
    ui::say (g, f, words, getButtonText(), right, base, 1.0f);
}

//------------------------------------------------------------------------------
std::array<ResponseView::RoomKpi, 3> ResponseView::roomKpis() const
{
    std::array<RoomKpi, 3> k;
    const bool changes = isComparingRooms() && ! roomBefore.sameAsNow;
    enum class Goal { high, low, zero, size };        // where it is better: "size" looks at that alone, "zero" at a place
    auto set = [&] (RoomKpi& kpi, juce::StringArray names, float now, float was, int decimals, const char* unit, bool plus, Goal goal, bool warn)
    {
        const float r = decimals > 0 ? 10.0f : 1.0f;
        const float a = std::round (now * r) / r, b = std::round (was * r) / r;       // the change is that of the numbers shown
        kpi.names = std::move (names);
        kpi.value = ui::number (now, decimals, plus);
        kpi.unit  = K (unit);
        kpi.warn  = warn;
        if (! changes) return;
        const float gain = goal == Goal::high ? a - b : goal == Goal::low ? b - a : std::abs (b) - std::abs (a);
        const float change = goal == Goal::size ? -gain : a - b;
        kpi.change = "(" + ui::number (change, std::abs (change) < 9.95f ? decimals : 0, true) + ")";
        kpi.was    = ui::number (was, decimals, plus);
        kpi.better = gain > 0.01f ? 1 : gain < -0.01f ? -1 : 0;
    };
    if (roomSubView == 0)
    {
        const auto& r = roomReport;
        const float drr = 0.5f * (r.drrLeftDb + r.drrRightDb), drrWas = 0.5f * (roomBefore.drrLeftDb + roomBefore.drrRightDb);
        set (k[0], { K ("방 점수"), K ("점수") },     (float) r.roomScore, (float) roomBefore.roomScore, 0, "점", false, Goal::high, r.roomScore < 55);
        set (k[1], { K ("직접음 비"), K ("직접음") }, drr,                 drrWas,                       1, "dB", true,  Goal::high, drr < 2.0f);
        set (k[2], { K ("좌우 대칭"), K ("대칭") },   r.lrSeatOffsetCm,    roomBefore.lrSeatOffsetCm,    1, "cm", true,  Goal::zero, std::abs (r.lrSeatOffsetCm) >= 3.5f);
    }
    else if (showsFullCurve() && roomCurveMode != 0)
    {
        const auto was = xtc::roomeq::leftRightDiff (roomBefore.fullLeftDb, roomBefore.fullRightDb);
        const auto at  = frequency (fullCurve.lrMaxDiffHz);
        set (k[0], { K ("저·중역 좌우차(25–600)"), K ("저·중역 좌우차"), K ("저·중역 좌우차"), K ("저·중역 차"), K ("저·중역") },
             fullCurve.lrDiffRmsLoDb, was.rmsLoDb, 1, "dB", false, Goal::low, false);
        set (k[1], { K ("고역 좌우차(600–4k)"), K ("고역 좌우차"), K ("고역 좌우차"), K ("고역 차"), K ("고역") },
             fullCurve.lrDiffRmsHiDb, was.rmsHiDb, 1, "dB", false, Goal::low, false);
        set (k[2], { K ("최대 좌우차 · ") + at, K ("최대 좌우차 · ") + at, K ("최대 좌우차"), K ("최대 차"), K ("최대") },
             fullCurve.lrMaxDiffDb, was.maxDb, 1, "dB", true, Goal::size, false);
    }
    else
    {
        // Compared are the two measurements themselves, each at its seat; otherwise the curve follows the head
        const bool  cmp  = isComparingRooms();
        const float peak = cmp ? roomNow.rawPeakDb : roomEqSnap.rawPeakDb, peakHz = cmp ? roomNow.rawPeakHz : roomEqSnap.rawPeakHz;
        const float low  = cmp ? roomNow.rawStdLoDb : roomEqSnap.rawStdLoDb, mid = cmp ? roomNow.rawStdHiDb : roomEqSnap.rawStdHiDb;
        const auto  name = K ("최대 피크");
        set (k[0], { peakHz > 1.0f && column >= 104 ? name + K (" · ") + juce::String ((int) std::lround (peakHz)) + " Hz" : name, name, K ("피크") },
             peak, roomBefore.rawPeakDb, 1, "dB", peak > 0.05f, Goal::low, peak > 4.5f);
        set (k[1], { K ("저역 기복"), K ("저역 기복"), K ("저역") },       low, roomBefore.rawStdLoDb, 1, "dB", false, Goal::low, low > 3.5f);
        set (k[2], { K ("중저역 기복"), K ("중저역 기복"), K ("중저역") }, mid, roomBefore.rawStdHiDb, 1, "dB", false, Goal::low, mid > 3.0f);
    }
    return k;
}

void ResponseView::paintRoomKpis (juce::Graphics& g, const std::array<RoomKpi, 3>& kpis) const
{
    const float x0 = (float) ui::kReach, room = (float) column - 6.0f, numPx = column < 98 ? 24.0f : 30.0f;
    const auto words = ui::font (12.0f), badge = ui::font (11.5f, Weight::medium);
    const auto large = ui::font (numPx, Weight::light).withExtraKerningFactor (-0.025f);
    // The change stands beside its number; in a small window, where that is too wide, all three stand beside the names
    bool beside = true;
    for (const auto& k : kpis)
        if (k.change.isNotEmpty())
            beside = beside && ui::textWidth (large, k.value) + 4.0f + ui::textWidth (words, k.unit) + 5.0f + ui::textWidth (badge, k.change) <= room;
    int level = 0;
    auto nameRoom = [&] (size_t b) { return b < 2 && kpis[b + 1].warn ? room - 9.0f : room; };      // the dot of the next one
    auto fits = [&]
    {
        for (size_t b = 0; b < 3; ++b)
            if (ui::textWidth (words, kpis[b].names[level]) + (beside || kpis[b].change.isEmpty() ? 0.0f : 4.0f + ui::textWidth (badge, kpis[b].change)) > nameRoom (b))
                return false;
        return true;
    };
    while (level + 1 < kpis[0].names.size() && ! fits()) ++level;
    for (int b = 0; b < 3; ++b)
    {
        const auto& k = kpis[(size_t) b];
        const float x = x0 + (float) (b * column);
        if (k.warn)
            ui::warnDot (g, x - 9.0f, 23.0f, 10.0f);
        const float nameW = ui::sayIn (g, words, ui::sub(), k.names[level], x, 23.0f, nameRoom ((size_t) b));
        const float w     = ui::say (g, large, ui::ink(), k.value, x, 58.0f);
        const float unitW = ui::say (g, words, ui::sub(), k.unit, x + w + 4.0f, 58.0f);
        if (k.change.isEmpty()) continue;
        const auto c = k.better > 0 ? ui::accent() : k.better < 0 ? ui::warn() : ui::mute();
        if (beside) ui::say (g, badge, c, k.change, x + w + 4.0f + unitW + 5.0f, 58.0f);
        else        ui::say (g, badge, c, k.change, x + nameW + 4.0f, 23.0f);
    }
}

// The marks and names of the curves; shorter names where the long ones have no room
void ResponseView::paintRoomLegend (juce::Graphics& g, const std::vector<RoomLine>& all, float x, float right) const
{
    const auto f = ui::font (11.5f);
    const float mark = 12.0f, gap = 12.0f;
    float wide = -gap;
    for (const auto& l : all)
        if (l.name.isNotEmpty()) wide += gap + mark + 4.0f + ui::textWidth (f, l.name);
    const bool shorter = x + wide > right + 2.0f;
    for (const auto& l : all)
    {
        if (l.name.isEmpty()) continue;
        const auto name = shorter && l.shortName.isNotEmpty() ? l.shortName : l.name;
        if (x + mark + 4.0f + ui::textWidth (f, name) > right + 2.0f) break;
        g.setColour (l.colour);
        if (l.stroke == Stroke::dotted)
            for (float d = 0.0f; d < mark; d += 4.0f) g.fillRect (x + d, 80.2f, juce::jmin (2.0f, mark - d), 1.3f);
        else if (l.stroke == Stroke::dashed)
            for (float d = 0.0f; d < mark; d += 5.0f)
            {
                if (d > 4.0f && ! l.second.isTransparent()) g.setColour (l.second);
                g.fillRect (x + d, 80.0f, juce::jmin (3.0f, mark - d), 1.5f);
            }
        else
            g.fillRect (x, 79.5f, mark, 2.0f);
        x += mark + 4.0f;
        x += ui::say (g, f, ui::sub(), name, x, 84.0f) + gap;
    }
}

//------------------------------------------------------------------------------
std::vector<float> ResponseView::roomFrequencies() const
{
    std::vector<float> f;
    if (! showsFullCurve())
        f.assign (roomEqSnap.freqHz.begin(), roomEqSnap.freqHz.end());
    else
        for (const float hz : fullCurve.freqHz)
            if (hz <= (roomCurveWide ? 16000.0f : 600.0f) && (roomCurveWide || hz >= 25.0f))
                f.push_back (hz);
    return f;
}

std::vector<ResponseView::RoomLine> ResponseView::roomLines() const
{
    std::vector<RoomLine> lines;
    const bool cmp = isComparingRooms();
    const auto before = cmp ? K (roomBefore.label) : juce::String();
    auto add = [&] (const juce::String& name, const juce::String& shortName, juce::Colour colour, float px, Stroke stroke, auto&& value)
    {
        RoomLine l;
        l.name = name; l.shortName = shortName; l.colour = colour; l.px = px; l.stroke = stroke;
        if (! showsFullCurve())
            for (size_t b = 0; b < roomEqSnap.freqHz.size(); ++b) l.db.push_back (value (b));
        else
            for (size_t b = 0; b < fullCurve.freqHz.size(); ++b)
                if (fullCurve.freqHz[b] <= (roomCurveWide ? 16000.0f : 600.0f) && (roomCurveWide || fullCurve.freqHz[b] >= 25.0f))
                    l.db.push_back (value (b));
        lines.push_back (std::move (l));
    };
    if (! showsFullCurve())
    {
        const auto& s = roomEqSnap;
        if (s.hasTargetRef)
            add (K ("기준 곡선"), {}, cmp ? ui::off() : ui::mute(), 1.25f, Stroke::dotted, [&] (size_t b) { return s.targetDb[b]; });
        if (cmp)
        {
            add (before, {}, ui::mute(), 1.3f, Stroke::dashed, [&] (size_t b) { return roomBefore.raw54Db[b]; });
            add (K ("현재 측정"), {}, ui::ink(), 2.0f, Stroke::solid, [&] (size_t b) { return roomNow.raw54Db[b]; });
            return lines;
        }
        if (s.tracking3D && s.frontWeight < 0.96f)
            add (K ("정면"), {}, ui::off(), 1.35f, Stroke::dashed, [&] (size_t b) { return s.frontRawDb[b]; });
        add (K ("실측 룸 커브"), {}, ui::ink(), 2.0f, Stroke::solid, [&] (size_t b) { return s.rawDb[b]; });
        return lines;
    }
    const auto& full = fullCurve;
    if (roomCurveMode == 0)
    {
        if (cmp) add (before, {}, ui::mute(), 1.3f, Stroke::dashed, [&] (size_t b) { return roomBefore.fullAvgDb[b]; });
        add (cmp ? K ("현재 측정") : K ("두 스피커 평균"), {}, ui::ink(), 2.0f, Stroke::solid, [&] (size_t b) { return full.avgDb[b]; });
    }
    else if (roomCurveMode == 1)
    {
        const auto paleL = ui::ink().withAlpha (0.45f), paleR = ui::accent().withAlpha (0.6f);
        if (cmp)
        {
            add (before, {}, paleL, 1.3f, Stroke::dashed, [&] (size_t b) { return roomBefore.fullLeftDb[b]; });
            lines.back().second = paleR;
            add ({}, {}, paleR, 1.3f, Stroke::dashed, [&] (size_t b) { return roomBefore.fullRightDb[b]; });
        }
        add (K ("오른쪽 스피커"), K ("오른쪽"), ui::accent(), 1.8f, Stroke::solid, [&] (size_t b) { return full.rightDb[b]; });
        add (K ("왼쪽 스피커"), K ("왼쪽"), ui::ink(), 1.8f, Stroke::solid, [&] (size_t b) { return full.leftDb[b]; });
    }
    else
    {
        if (cmp) add (before, {}, ui::mute(), 1.3f, Stroke::dashed, [&] (size_t b) { return roomBefore.fullLeftDb[b] - roomBefore.fullRightDb[b]; });
        add (K ("왼쪽 − 오른쪽"), {}, ui::ink(), 1.8f, Stroke::solid, [&] (size_t b) { return full.leftDb[b] - full.rightDb[b]; });
    }
    return lines;
}

juce::String ResponseView::roomCurveReadout (int i) const
{
    const auto freq = roomFrequencies();
    if (i < 0 || i >= (int) freq.size()) return {};
    const auto head = frequency (freq[(size_t) i]) + K (" · ");
    const bool cmp = isComparingRooms();
    auto nowWas = [&] (float now, float was)
    {
        return K ("현재 ") + ui::number (now, 1, true) + " / " + beforeWord() + " " + ui::number (was, 1, true)
             + K (" dB (차이 ") + ui::number (now - was, 1, true) + ")";
    };
    if (! showsFullCurve())
    {
        const auto& s = roomEqSnap;
        const auto b = (size_t) i;
        if (cmp) return head + nowWas (roomNow.raw54Db[b], roomBefore.raw54Db[b]);
        return head + (s.hasTargetRef ? K ("기준 ") + ui::number (s.targetDb[b], 1, true) + K (" · ") : juce::String())
             + K ("실측 ") + ui::number (s.rawDb[b], 1, true) + K (" · 편차 ") + ui::number (s.errDb[b], 1, true) + " dB";
    }
    const auto b = (size_t) (i + (int) std::lround (24.0 * std::log2 ((double) freq.front() / xtc::roomeq::kFullCurveF0Hz)));
    const float l = fullCurve.leftDb[b], r = fullCurve.rightDb[b];
    if (roomCurveMode == 0)
        return head + (cmp ? nowWas (fullCurve.avgDb[b], roomBefore.fullAvgDb[b]) : K ("평균 ") + ui::number (fullCurve.avgDb[b], 1, true) + " dB");
    if (cmp && roomCurveMode == 1)
        return head + "L " + ui::number (l, 1, true) + " (" + ui::number (l - roomBefore.fullLeftDb[b], 1, true) + ")" + K (" · ")
                    + "R " + ui::number (r, 1, true) + " (" + ui::number (r - roomBefore.fullRightDb[b], 1, true) + ") dB";
    if (cmp)
        return head + nowWas (l - r, roomBefore.fullLeftDb[b] - roomBefore.fullRightDb[b]);
    return head + "L " + ui::number (l, 1, true) + K (" · ") + "R " + ui::number (r, 1, true) + K (" · 차 ") + ui::number (l - r, 1, true) + " dB";
}

juce::StringArray ResponseView::roomCurveNotes() const
{
    juce::StringArray notes;
    if (roomCurveMode == 2 && showsFullCurve())
        notes.add (K ("+는 왼쪽이, −는 오른쪽이 큼"));
    else if (showsFullCurve())
        notes.add (K ("350–550 Hz 평균이 0 dB"));
    else if (isComparingRooms())
        notes.add (K ("두 측정 모두 잰 자리 기준"));
    else
    {
        const auto& s = roomEqSnap;
        notes.add ((s.hasTargetRef ? K ("기준 곡선 대비 · 저역 ") : K ("실측 룸 커브 · 35–150 Hz ")) + ui::number (s.rawStdLoDb, 1)
                   + K (" · 중저역 ") + ui::number (s.rawStdHiDb, 1) + " dB");
        if (s.rawDipDb < -1.0f && s.rawDipHz > 1.0f)
            notes.add (K ("최대 딥 ") + ui::number (s.rawDipDb, 1) + " dB (" + juce::String ((int) std::lround (s.rawDipHz)) + " Hz)");
        if (s.tracking3D && s.frontWeight < 0.96f)
            notes.add (K ("3D 위치 (") + ui::number (s.poseXCm, 0, true) + ", " + ui::number (s.poseZCm, 0, true) + " cm)");
        else
            notes.add (s.numPoses >= 2 ? K ("3D ") + juce::String (s.numPoses) + K ("자세 (정면)") : K ("정면"));
    }
    if (micCalActiveMask != 0u)
        notes.add (K ("마이크 ") + (micCalActiveMask == 3u ? "L·R" : micCalActiveMask == 1u ? "L" : "R"));
    return notes;
}

void ResponseView::paintRoomEqView (juce::Graphics& g)
{
    const float x0 = (float) ui::kReach;
    if (! roomReport.valid || ! roomEqSnap.valid)
    {
        ui::say (g, ui::font (13.0f), ui::sub(), K ("150 ms 방 응답이 있는 귀 측정 파일에서 룸 커브를 볼 수 있어요."), x0, 120.0f);
        return;
    }
    paintRoomKpis (g, roomKpis());

    const auto freq  = roomFrequencies();
    const auto lines = roomLines();
    const int  count = (int) freq.size();
    const bool full = showsFullCurve(), wide = full && roomCurveWide, difference = full && roomCurveMode == 2, comparing = isComparingRooms();
    const bool withPinna = wide && ! difference;            // from 1.5 kHz on the ear itself adds up to 15 dB

    // Caption line left of [반사 ETC] [룸 커브]
    const auto tiny = ui::font (11.5f);
    const float capRight = juce::jmax (x0 + 80.0f, (float) etcSubTab.getX() - 8.0f);
    const bool hovering = pointed >= 0 && pointed < count;
    if (hovering)
        ui::sayIn (g, tiny, ui::ink(), roomCurveReadout (pointed), x0, 84.0f, capRight - x0);
    else if (comparing && roomBefore.sameAsNow)
    {
        const auto all = K ("현재 측정과 동일한 기준이에요 — 변경 후 재측정하면 차이가 표시돼요");
        ui::sayIn (g, tiny, ui::sub(), ui::textWidth (tiny, all) <= capRight - x0 ? all : K ("현재 측정과 동일한 기준이에요"), x0, 84.0f, capRight - x0);
    }
    else
    {
        auto named = lines;
        if (full || comparing) std::reverse (named.begin(), named.end());         // what it is about comes first
        paintRoomLegend (g, named, x0, capRight);
    }

    const auto pa = roomEqPlotArea();
    float minVal = 0.0f, maxVal = 0.0f, stepDb = 6.0f;
    for (const auto& l : lines)
        for (const float v : l.db)
        {
            minVal = juce::jmin (minVal, v);
            maxVal = juce::jmax (maxVal, v);
        }
    float topLim = 12.0f, botLim = -12.0f;
    if (difference)
    {
        const float most = juce::jmax (maxVal, -minVal);
        topLim = most > 11.5f ? 24.0f : most > 5.5f ? 12.0f : 6.0f;
        botLim = -topLim;
        stepDb = 0.5f * topLim;
    }
    else if (maxVal > 10.8f)
    {
        topLim = juce::jmin (24.0f, 6.0f * std::ceil ((maxVal + 1.2f) / 6.0f));
        if (withPinna && topLim < 24.0f && (topLim - maxVal) / (topLim + 12.0f) * pa.getHeight() < 18.0f)
            topLim += 6.0f;                                 // the words in the corner need room above the curve
        botLim = (minVal >= -5.0f) ? -6.0f
                                   : juce::jmax (-24.0f, 6.0f * std::floor ((minVal - 1.2f) / 6.0f));
    }
    else if (minVal < -10.8f)
    {
        botLim = juce::jmax (-24.0f, 6.0f * std::floor ((minVal - 1.2f) / 6.0f));
        topLim = (maxVal <= 5.0f) ? 6.0f
                                  : juce::jmin (24.0f, 6.0f * std::ceil ((maxVal + 1.2f) / 6.0f));
    }
    const float spanDb = juce::jmax (12.0f, topLim - botLim);
    const float loHz = wide ? 20.0f : 25.0f, hiHz = wide ? 16000.0f : 600.0f;

    auto xEq = [&] (float fHz) -> float
    {
        const float u = std::log (juce::jlimit (loHz, hiHz, fHz) / loHz) / std::log (hiHz / loHz);
        return pa.getX() + pa.getWidth() * u;
    };
    auto yEq = [&] (float dbVal) -> float
    {
        return pa.getY() + (topLim - juce::jlimit (botLim - 1.5f, topLim + 1.5f, dbVal)) / spanDb * pa.getHeight();
    };

    const auto axis = ui::font (10.5f);
    for (float d = topLim; d >= botLim - 0.1f; d -= stepDb)
    {
        const float ly = std::round (yEq (d));
        g.setColour (std::abs (d) < 0.1f ? ui::off() : ui::grid());
        g.fillRect (pa.getX(), ly, pa.getWidth(), 1.0f);
        ui::say (g, axis, ui::mute(), ui::number (d, 0, d > 0.5f), pa.getX() - 8.0f, ly + 4.0f, 1.0f);
    }

    struct Tick { float hz; const char* label; };
    static const Tick narrowTicks[] = { { 25, "25" }, { 40, "40" }, { 63, "63" }, { 100, "100" }, { 150, "150" }, { 250, "250" }, { 400, "400" }, { 600, "600 Hz" } };
    static const Tick wideTicks[]   = { { 20, "20" }, { 40, "40" }, { 80, "80" }, { 160, "160" }, { 315, "315" }, { 630, "630" }, { 1250, "1.25k" },
                                        { 2500, "2.5k" }, { 5000, "5k" }, { 10000, "10k" }, { 16000, "16 kHz" } };
    const Tick* ticks = wide ? wideTicks : narrowTicks;
    const int nTicks = wide ? 11 : 8;
    const float lastFrom = pa.getRight() - ui::textWidth (axis, ticks[nTicks - 1].label);        // the last one has the unit
    for (int i = 0; i < nTicks; ++i)
    {
        const float lx = xEq (ticks[i].hz);
        const float anc = (i == 0) ? 0.0f : (i == nTicks - 1) ? 1.0f : 0.5f;
        if (i > 0 && i < nTicks - 1)
        {
            g.setColour (ui::grid());
            g.fillRect (std::round (lx), pa.getY(), 1.0f, pa.getHeight());
            if (lx + 0.5f * ui::textWidth (axis, ticks[i].label) > lastFrom - 5.0f) continue;
        }
        ui::say (g, axis, ui::mute(), ticks[i].label, lx, pa.getBottom() + 13.0f, anc);
    }

    {
        juce::Graphics::ScopedSaveState st (g);
        g.reduceClipRegion (pa.expanded (1.0f, 2.0f).getSmallestIntegerContainer());

        // Between the two curves that are to be told apart: measured and reference, now and before, left and right, or the zero line
        const auto& top = lines.back();
        const std::vector<float>* against = nullptr;
        if (full && roomCurveMode == 1)                 against = &lines[lines.size() - 2].db;
        else if (comparing && ! difference)             against = &lines[lines.size() - 2].db;
        else if (! full && roomEqSnap.hasTargetRef)     against = &lines.front().db;
        if (against != nullptr || difference || ! full)
        {
            juce::Path between;
            for (int b = 0; b < count; ++b)
            {
                const juce::Point<float> p (xEq (freq[(size_t) b]), yEq (top.db[(size_t) b]));
                if (b == 0) between.startNewSubPath (p); else between.lineTo (p);
            }
            for (int b = count - 1; b >= 0; --b)
                between.lineTo (xEq (freq[(size_t) b]), yEq (against != nullptr ? (*against)[(size_t) b] : 0.0f));
            between.closeSubPath();
            g.setColour (full ? ui::wash() : ui::accent().withAlpha (ui::isDark() ? 0.13f : 0.10f));
            g.fillPath (between);
        }
        if (withPinna)
        {
            g.setColour (ui::mute());
            const float lx = std::round (xEq (1500.0f));
            for (float y = pa.getY(); y < pa.getBottom(); y += 5.0f)
                g.fillRect (lx, y, 1.0f, juce::jmin (2.0f, pa.getBottom() - y));
        }
        for (const auto& l : lines)
        {
            juce::Path p;
            for (int b = 0; b < count; ++b)
            {
                const juce::Point<float> at (xEq (freq[(size_t) b]), yEq (l.db[(size_t) b]));
                if (b == 0) p.startNewSubPath (at); else p.lineTo (at);
            }
            const juce::PathStrokeType pen (l.px, juce::PathStrokeType::curved, juce::PathStrokeType::rounded);
            g.setColour (l.colour);
            if (l.stroke == Stroke::solid)
            {
                g.strokePath (p, pen);
                continue;
            }
            juce::Path broken;
            const float dots[2] = { 2.0f, 3.0f }, dashes[2] = { 4.0f, 3.0f };
            pen.createDashedStroke (broken, p, l.stroke == Stroke::dotted ? dots : dashes, 2);
            g.fillPath (broken);
        }

        // Mark peak resonance dot when clearly audible (>= +2.0 dB above reference)
        const float peakDb = comparing ? roomNow.rawPeakDb : roomEqSnap.rawPeakDb, peakHz = comparing ? roomNow.rawPeakHz : roomEqSnap.rawPeakHz;
        if (! full && peakDb >= 2.0f && peakHz >= 25.0f && peakHz <= 600.0f)
        {
            const int pkBin = juce::jlimit (0, xtc::kRoomEqBins - 1,
                                            (int) std::lround (12.0 * std::log2 ((double) peakHz / xtc::kRoomEqF0Hz)));
            const float rx = xEq (freq[(size_t) pkBin]);
            const float ry = yEq (top.db[(size_t) pkBin]);
            g.setColour (ui::bg());
            g.fillEllipse (rx - 4.0f, ry - 4.0f, 8.0f, 8.0f);
            g.setColour (peakDb > 4.5f ? ui::warn() : ui::accent());
            g.fillEllipse (rx - 2.6f, ry - 2.6f, 5.2f, 5.2f);
        }

        if (hovering)
        {
            const float px = xEq (freq[(size_t) pointed]);
            g.setColour (ui::mute());
            g.fillRect (px - 0.5f, pa.getY(), 1.0f, pa.getHeight());
            for (const auto& l : lines)
            {
                const float py = yEq (l.db[(size_t) pointed]);
                g.setColour (ui::bg());  g.fillEllipse (px - 3.6f, py - 3.6f, 7.2f, 7.2f);
                g.setColour (l.colour);  g.fillEllipse (px - 2.3f, py - 2.3f, 4.6f, 4.6f);
            }
        }
    }
    if (withPinna)
    {
        const auto note = K ("1.5 kHz↑ 귀 공명 포함");
        const float w = ui::textWidth (axis, note);
        g.setColour (ui::bg().withAlpha (0.85f));
        g.fillRect (pa.getRight() - w - 4.0f, pa.getY() + 1.0f, w + 4.0f, 14.0f);
        ui::say (g, axis, ui::mute(), note, pa.getRight() - 2.0f, pa.getY() + 11.5f, 1.0f);
    }

    // The line under the plot, left of [합산] [L·R] [L−R] · [16k]: as many of its parts as have room, none of them cut
    const auto noteFont = ui::font (11.0f);
    const float sumY = (float) getHeight() - 8.0f;
    const float notesRight = (float) (curveButtons[0].getX() + ui::kReach) - 14.0f;
    const auto notes = roomCurveNotes();
    juce::String line = notes[0];
    for (int i = 1; i < notes.size(); ++i)
        if (const auto longer = line + K (" · ") + notes[i]; ui::textWidth (noteFont, longer) <= notesRight - x0)
            line = longer;
    ui::sayIn (g, noteFont, ui::sub(), line, x0, sumY, notesRight - x0);
    ui::say (g, noteFont, ui::mute(), K ("·"), 0.5f * (float) (curveButtons[2].getRight() + curveButtons[3].getX()), sumY, 0.5f);
}

void ResponseView::computeLiveBandSep (float outSep[3], float outOff[3], bool& outActiveXtc) const noexcept
{
    using namespace xtc::bridge;
    const auto f = stageIn.tel.flags;
    // 39-3: kFlagEngineNotRunning means Windows paused idle WASAPI audiodg stream — XTC remains armed (Standby)!
    const bool blocked = stageIn.measureBypassed
                      || stageIn.compareIsOff
                      || (f & (kFlagMeasuring | kFlagFileReadError | kFlagHostBypassed | kFlagCompareOff)) != 0u;
    const bool xtcActive = hasCurveSep && (stageIn.tel.earsPositions > 0 || ! curves.sep.empty() || liveVerify.valid)
                        && (stageIn.tel.activeTaps > 0 || (f & kFlagEngineNotRunning) != 0u) && ! blocked;
    outActiveXtc = xtcActive;

    // 39-4: Uncompensated webcam-zero offset degrades with tight untracked rOff; tracked (x,y,z) matches 3D poseAnchors!
    const float zeroErr3D = stageIn.seatOff
                          ? std::sqrt (stageIn.seatOffsetXCm * stageIn.seatOffsetXCm
                                     + 0.65f * stageIn.seatOffsetYCm * stageIn.seatOffsetYCm
                                     + stageIn.seatOffsetZCm * stageIn.seatOffsetZCm)
                          : 0.0f;
    const float trkX = stageIn.xCm, trkY = stageIn.yCm, trkZ = stageIn.zCm;
    const float dZero3D = std::sqrt (trkX * trkX + 0.65f * trkY * trkY + trkZ * trkZ);

    const bool headLive  = stageIn.trackingOn && stageIn.headSeen;
    const bool multiPose = headLive && (stageIn.tel.poseBins > 1 || ! poseAnchors.empty());
    const bool guardOn   = (f & kFlagPhaseGuardOn) != 0u;
    const float guardShare = guardOn ? juce::jlimit (0.15f, 1.0f, stageIn.tel.phaseGuardShare) : 1.0f;

    // Distance to nearest 3D measured/synthetic pose anchor (x, y, z) when multi-pose tracking is live
    float dAnchor = dZero3D;
    if (multiPose && ! poseAnchors.empty())
    {
        for (const auto& a : poseAnchors)
        {
            const float dx = trkX - a.xCm, dy = trkY - a.yCm, dz = trkZ - a.zCm;
            const float d  = std::sqrt (dx * dx + 0.65f * dy * dy + dz * dz) + (a.synthetic ? 2.5f : 0.0f);
            dAnchor = juce::jmin (dAnchor, d);
        }
    }

    // Sweet-spot radii: untracked static vs Quick-Front wavefront tracking vs multi-pose
    const float rOff[3]   = { 18.0f, 8.5f, 4.2f };
    const float rWave[3]  = { 34.0f, 18.0f, 5.5f };
    const float rMulti[3] = { 44.0f, 30.0f, 8.0f };

    for (int b = 0; b < 3; ++b)
    {
        // 39-2: Floor baseline at min(curveOffSep, curveOnSep) so off-axis movement never increases separation upward
        const float effOff = juce::jmin (curveOffSep[b], curveOnSep[b]);
        outOff[b] = xtcActive ? effOff : curveOffSep[b];
        if (! xtcActive)
        {
            outSep[b] = curveOffSep[b];
            continue;
        }
        const float zeroPenalty = zeroErr3D > 0.0f ? std::exp (-0.5f * (zeroErr3D / rOff[b]) * (zeroErr3D / rOff[b])) : 1.0f;
        const float dEff = multiPose ? dAnchor : dZero3D;
        const float rad  = multiPose ? rMulti[b] : (headLive ? rWave[b] : rOff[b]);
        const float distFactor = std::exp (-0.5f * (dEff / rad) * (dEff / rad));
        const float yawExcess  = multiPose ? juce::jmax (0.0f, std::abs (stageIn.yawDeg) - 18.0f) : std::abs (stageIn.yawDeg);
        const float yawScale   = (b == 2) ? 10.0f : 18.0f;
        const float yawPenalty = std::exp (-0.5f * (yawExcess / yawScale) * (yawExcess / yawScale));
        float keep = juce::jlimit (0.0f, 1.0f, zeroPenalty * distFactor * yawPenalty);
        if (b < 2 && guardShare < 0.99f)
            keep *= guardShare;
        outSep[b] = effOff + keep * (curveOnSep[b] - effOff);
    }
}

void ResponseView::paintStageHud (juce::Graphics& g)
{
    const float x0 = (float) ui::kReach, x1 = (float) (getWidth() - ui::kReach);
    const float totalW = x1 - x0;
    const float hudBottom = (float) getHeight() - 6.0f;
    if (totalW < 180.0f || hudBottom - 98.0f < 120.0f)
        return;

    float liveSep[3] {}, offSep[3] {};
    bool xtcActive = false;
    computeLiveBandSep (liveSep, offSep, xtcActive);

    const auto flg = stageIn.tel.flags;
    const bool isMeasuring  = stageIn.measureBypassed || (flg & xtc::bridge::kFlagMeasuring) != 0u;
    const bool isHostBypass = (flg & xtc::bridge::kFlagHostBypassed) != 0u;
    const bool isFileErr    = (flg & xtc::bridge::kFlagFileReadError) != 0u;
    const bool isStandby    = xtcActive && (flg & xtc::bridge::kFlagEngineNotRunning) != 0u;
    const bool limAct   = xtcActive && ! isStandby && stageIn.tel.limiterGrDb < -0.5f;
    const bool guardAct = xtcActive && ! isStandby && (flg & xtc::bridge::kFlagPhaseGuardOn) != 0u && stageIn.tel.phaseGuardShare < 0.92f;
    const bool monoAudio = ! isStandby && midDb > -56.0f && (midDb - sideDb > 18.0f);
    juce::String statusTxt = (curves.sep.empty() && ! liveVerify.valid) ? K ("필터를 계산하고 있어요")
                           : isMeasuring        ? K ("귀 측정 중")
                           : isFileErr          ? K ("측정 파일 읽기 오류")
                           : isHostBypass       ? K ("Equalizer APO에서 꺼짐")
                           : ! xtcActive        ? K ("원본 (XTC 꺼짐)")
                           : limAct             ? (K ("리미터 ") + ui::number (stageIn.tel.limiterGrDb, 1) + " dB")
                           : guardAct           ? K ("역위상 보호 작동")
                           : isStandby          ? K ("대기 중 (재생 시 작동)")
                           : monoAudio          ? K ("모노 구간 (센터 순수 통과)")
                           : (stageIn.trackingOn && stageIn.headSeen && (stageIn.tel.poseBins > 1 || ! poseAnchors.empty()))
                                                ? K ("헤드트래킹 보정 중")
                                                : K ("XTC 확장 중");
    const auto statusCol = (limAct || guardAct || isFileErr) ? ui::warn()
                         : (xtcActive && ! monoAudio && ! isStandby) ? ui::accent() : ui::mute();

    // Caption bar (matches y = 86 rhythm of Filter & Room tabs); when live-verified, also shows direct-sound & core directly!
    const auto capFont = ui::font (11.5f);
    const float stW = ui::say (g, capFont, statusCol, statusTxt, x1, 86.0f, 1.0f);
    const float leftAvail = juce::jmax (60.0f, totalW - stW - 10.0f);
    juce::String leftCap = K ("실시간 음장 · ±90°");
    if (liveVerify.valid)
    {
        const juce::String fullCap = K ("직접음 ") + ui::number (-liveVerify.band6[0], 1) + " / "
                                   + ui::number (-liveVerify.band6[1], 1) + " / " + ui::number (-liveVerify.band6[2], 1)
                                   + K (" dB · 핵심(250–1k) ") + ui::number (-liveVerify.core100, 1) + " dB";
        const juce::String slimCap = K ("직접음 ") + ui::number (-liveVerify.band6[0], 1) + "/"
                                   + ui::number (-liveVerify.band6[1], 1) + "/" + ui::number (-liveVerify.band6[2], 1)
                                   + K (" · 핵심 ") + ui::number (-liveVerify.core100, 1) + " dB";
        leftCap = (ui::textWidth (capFont, fullCap) <= leftAvail) ? fullCap : slimCap;
    }
    ui::sayIn (g, capFont, ui::sub(), leftCap, x0, 86.0f, leftAvail);
    g.setColour (ui::line());
    g.fillRect (x0, 95.0f, totalW, 1.0f);

    if (curves.sep.empty() && ! liveVerify.valid)
    {
        ui::say (g, ui::font (12.5f), ui::sub(), K ("필터를 계산하고 있어요"), x0 + 0.5f * totalW, 96.0f + 0.5f * (hudBottom - 96.0f), 0.5f);
        return;
    }

    const float halfAngDeg  = juce::jlimit (10.0f, 45.0f, stageIn.speakerHalfAngle);
    const float gainMid     = juce::jmax (0.0f, liveSep[1] - offSep[1]);
    const float maxStageDeg = xtcActive ? juce::jlimit (halfAngDeg, 84.0f, halfAngDeg + gainMid * 3.8f) : halfAngDeg;
    const float maxStageRad = juce::degreesToRadians (maxStageDeg);
    const float spkRad      = juce::degreesToRadians (halfAngDeg);

    // Responsive 2-column split inside ResponseView:
    //   Left (47%):  Spacious +-90 deg Binaural Soundstage Arc Radar + marker legend
    //   Right (53%): Live 3-Band Pose-Compensated Separation Bars + Bottom 3-Stat KPI Strip
    const float colGap  = 20.0f;
    const float radarW  = std::round (totalW * 0.47f);
    const float infoX   = x0 + radarW + colGap;
    const float infoW   = x1 - infoX;
    const float hudTop  = 102.0f;
    const float hudH    = hudBottom - hudTop;

    // 1) Left half: +-90 deg Binaural Soundstage Arc Radar
    const float arcR  = juce::jlimit (56.0f, 134.0f, juce::jmin (radarW * 0.44f, (hudH - 54.0f) * 0.88f));
    const float cx    = x0 + 0.5f * radarW;
    const float baseY = hudTop + 0.5f * (hudH - (arcR + 48.0f)) + 16.0f + arcR;

    for (const float frac : { 0.5f, 1.0f })
    {
        const float rr = arcR * frac;
        juce::Path semi;
        semi.addCentredArc (cx, baseY, rr, rr, 0.0f, -juce::MathConstants<float>::halfPi, juce::MathConstants<float>::halfPi, true);
        g.setColour (ui::line());
        g.strokePath (semi, juce::PathStrokeType (1.0f));
    }
    g.setColour (ui::line());
    g.fillRect (cx - arcR, baseY, 2.0f * arcR, 1.0f);
    for (const float deg : { -60.0f, -30.0f, 0.0f, 30.0f, 60.0f })
    {
        const float a = juce::degreesToRadians (deg);
        g.setColour (ui::grid());
        g.drawLine (cx, baseY, cx + arcR * std::sin (a), baseY - arcR * std::cos (a), 1.0f);
    }
    const auto tiny = ui::font (10.5f);
    ui::say (g, tiny, ui::mute(), K ("−90°"), cx - arcR - 2.0f, baseY + 13.0f, 0.0f);
    ui::say (g, tiny, ui::mute(), K ("0°"), cx, baseY - arcR - 6.0f, 0.5f);
    ui::say (g, tiny, ui::mute(), K ("+90°"), cx + arcR + 2.0f, baseY + 13.0f, 1.0f);

    // Subtle reachable soundstage envelope arc (+-maxStageDeg) so XTC ON/OFF span is visible even while paused
    {
        juce::Path spanArc;
        spanArc.addCentredArc (cx, baseY, arcR, arcR, 0.0f, -maxStageRad, maxStageRad, true);
        g.setColour (xtcActive ? ui::accent().withAlpha (0.48f) : ui::off().withAlpha (0.45f));
        g.strokePath (spanArc, juce::PathStrokeType (2.0f));
    }

    // Physical speaker angle wedge (dashed) + speaker markers
    for (const float s : { -1.0f, 1.0f })
    {
        const float a = spkRad * s;
        const float sx = cx + arcR * std::sin (a), sy = baseY - arcR * std::cos (a);
        juce::Path ray, dashed;
        ray.startNewSubPath (cx, baseY); ray.lineTo (sx, sy);
        const float dashes[] = { 3.0f, 3.0f };
        juce::PathStrokeType (1.0f).createDashedStroke (dashed, ray, dashes, 2);
        g.setColour (ui::off());
        g.fillPath (dashed);

        juce::Path box;
        box.addRoundedRectangle (-6.5f, -3.5f, 13.0f, 7.0f, 1.2f);
        g.setColour (ui::ink());
        g.strokePath (box, juce::PathStrokeType (1.2f), juce::AffineTransform::rotation (a).translated (cx + (arcR + 7.0f) * std::sin (a), baseY - (arcR + 7.0f) * std::cos (a)));
    }

    // Live 9-sector angular soundstage fan (zero-energy bins collapse cleanly toward origin)
    float peakArc = 0.0f;
    for (float v : hudStageArc) peakArc = juce::jmax (peakArc, v);
    if (peakArc > 0.015f)
    {
        juce::Path fan, rim;
        fan.startNewSubPath (cx, baseY);
        const int steps = 32;
        for (int k = 0; k <= steps; ++k)
        {
            const float u = -1.0f + 2.0f * (float) k / (float) steps;
            const float pos = (u + 1.0f) * 4.0f;
            const int i0 = juce::jlimit (0, 8, (int) std::floor (pos));
            const int i1 = juce::jlimit (0, 8, i0 + 1);
            const float f = pos - (float) i0;
            const float mag = hudStageArc[i0] * (1.0f - f) + hudStageArc[i1] * f;
            const float rad = arcR * juce::jlimit (0.03f, 0.98f, 0.03f + 0.95f * mag);
            const float ang = u * maxStageRad;
            const float px = cx + rad * std::sin (ang);
            const float py = baseY - rad * std::cos (ang);
            fan.lineTo (px, py);
            if (k == 0) rim.startNewSubPath (px, py); else rim.lineTo (px, py);
        }
        fan.closeSubPath();
        const auto col = xtcActive ? ui::accent() : ui::off();
        g.setColour (col.withAlpha (0.18f));
        g.fillPath (fan);
        g.setColour (col);
        g.strokePath (rim, juce::PathStrokeType (1.8f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
    }

    // 3 frequency-band centroid markers on the arc (Low ring, Mid accent dot, High ink diamond)
    for (int b = 0; b < 3; ++b)
    {
        if (hudBandDb[b] <= -58.0f) continue;
        const float lvl = juce::jlimit (0.28f, 0.94f, (hudBandDb[b] + 58.0f) / 48.0f);
        const float ang = juce::jlimit (-1.0f, 1.0f, hudBandPan[b]) * maxStageRad;
        const float px = cx + (arcR * lvl) * std::sin (ang);
        const float py = baseY - (arcR * lvl) * std::cos (ang);
        if (b == 0)
        {
            g.setColour (ui::sub());
            g.drawEllipse (px - 4.5f, py - 4.5f, 9.0f, 9.0f, 1.4f);
        }
        else if (b == 1)
        {
            g.setColour (ui::bg());
            g.fillEllipse (px - 5.5f, py - 5.5f, 11.0f, 11.0f);
            g.setColour (xtcActive ? ui::accent() : ui::ink());
            g.fillEllipse (px - 4.2f, py - 4.2f, 8.4f, 8.4f);
        }
        else
        {
            juce::Path dia;
            dia.startNewSubPath (px, py - 4.6f); dia.lineTo (px + 4.6f, py);
            dia.lineTo (px, py + 4.6f); dia.lineTo (px - 4.6f, py); dia.closeSubPath();
            g.setColour (ui::ink());
            g.fillPath (dia);
        }
    }
    // Listener center head dot
    g.setColour (ui::ink());
    g.fillEllipse (cx - 3.5f, baseY - 3.5f, 7.0f, 7.0f);

    // Compact legend centered beneath the radar baseline
    const float legY = baseY + 29.0f;
    const juce::String lLow = K ("저음"), lMid = K ("중음"), lHi = K ("중고음");
    const float wLow = ui::textWidth (tiny, lLow), wMid = ui::textWidth (tiny, lMid), wHi = ui::textWidth (tiny, lHi);
    const float legTotal = (10.0f + wLow) + 14.0f + (10.0f + wMid) + 14.0f + (10.0f + wHi);
    float lx = cx - 0.5f * legTotal;
    g.setColour (ui::sub());
    g.drawEllipse (lx, legY - 6.5f, 6.0f, 6.0f, 1.2f);
    ui::say (g, tiny, ui::sub(), lLow, lx + 10.0f, legY);
    lx += 10.0f + wLow + 14.0f;
    g.setColour (xtcActive ? ui::accent() : ui::ink());
    g.fillEllipse (lx, legY - 6.5f, 6.0f, 6.0f);
    ui::say (g, tiny, ui::sub(), lMid, lx + 10.0f, legY);
    lx += 10.0f + wMid + 14.0f;
    juce::Path ld;
    ld.startNewSubPath (lx + 3.0f, legY - 7.0f); ld.lineTo (lx + 6.5f, legY - 3.5f);
    ld.lineTo (lx + 3.0f, legY); ld.lineTo (lx - 0.5f, legY - 3.5f); ld.closeSubPath();
    g.setColour (ui::ink());
    g.fillPath (ld);
    ui::say (g, tiny, ui::sub(), lHi, lx + 10.0f, legY);

    // 2) Right half: Live 3-Band Pose-Compensated Separation Bars + Bottom 3-Stat KPI Strip
    const float kpiLineY = hudBottom - 54.0f;
    const float barHdrY  = hudTop + 16.0f;
    ui::say (g, ui::font (11.5f), ui::sub(), K ("실시간 좌우 분리"), infoX, barHdrY);
    ui::say (g, tiny, ui::mute(), infoW >= 235.0f ? K ("원래 → 지금 · 낮을수록 또렷") : K ("원래 → 지금"), x1, barHdrY, 1.0f);

    const float barAvail = juce::jmax (72.0f, kpiLineY - 12.0f - (barHdrY + 12.0f));
    const float barStep  = juce::jlimit (24.0f, 44.0f, barAvail / 3.0f);
    const float barTop   = barHdrY + 12.0f + juce::jmax (0.0f, 0.5f * (barAvail - 3.0f * barStep));
    const bool compactLbl = infoW < 270.0f;
    const char* bNamesFull[3] = { "저음 125–400 Hz", "중음 400–1.6 kHz", "중고음 1.6–3.5 kHz" };
    const char* bNamesSlim[3] = { "저음 125–400",    "중음 400–1.6k",    "중고음 1.6–3.5k" };
    const auto f115 = ui::font (11.5f);
    for (int b = 0; b < 3; ++b)
    {
        const float y = barTop + (float) b * barStep;
        const float base = y + 10.5f;
        const float barY = y + juce::jmin (19.0f, barStep - 8.0f);
        const bool activeBand = hudBandDb[b] > -56.0f;
        g.setColour (activeBand ? (b == 1 ? ui::accent() : ui::ink()) : ui::line());
        g.fillEllipse (infoX, base - 6.5f, 5.0f, 5.0f);

        const float gain = liveSep[b] - offSep[b];
        const juce::String dbStr = ui::number (-liveSep[b], 1) + " dB";
        const float dbW = ui::say (g, f115, xtcActive ? ui::ink() : ui::sub(), dbStr, x1, base, 1.0f);
        float rightEdge = x1 - dbW - 6.0f;
        if (xtcActive && gain >= 0.25f)
        {
            const float offW = ui::say (g, tiny, ui::mute(), ui::number (-offSep[b], 1) + K (" →"), x1 - dbW - 4.0f, base, 1.0f);
            rightEdge = x1 - dbW - 4.0f - offW - 6.0f;
        }
        const float maxLblW = juce::jmax (40.0f, rightEdge - (infoX + 10.0f));
        ui::sayIn (g, f115, activeBand ? ui::ink() : ui::sub(), K (compactLbl ? bNamesSlim[b] : bNamesFull[b]), infoX + 10.0f, base, maxLblW);

        // Two-tone bar (0..30 dB full scale): neutral gray = natural XTC-OFF baseline, teal = extra separation gained by XTC
        const float baseW = infoW * juce::jlimit (0.0f, 1.0f, offSep[b] / 30.0f);
        const float curW  = infoW * juce::jlimit (0.0f, 1.0f, liveSep[b] / 30.0f);
        g.setColour (ui::line());
        g.fillRect (infoX, barY, infoW, 3.5f);
        g.setColour (ui::off());
        g.fillRect (infoX, barY, juce::jmin (baseW, curW), 3.5f);
        if (xtcActive && curW > baseW)
        {
            g.setColour (ui::accent());
            g.fillRect (infoX + baseW, barY, curW - baseW, 3.5f);
        }
        // Natural XTC-OFF baseline tick
        const float offX = infoX + baseW;
        g.setColour (ui::sub());
        g.fillRect (offX - 0.5f, barY - 1.5f, 1.0f, 6.5f);
    }

    // 3) Bottom Right KPI Strip: Soundstage Width %, Phase Correlation r, Energy-Weighted Effective Separation dB
    const bool silent = (hudBandDb[0] <= -62.0f && hudBandDb[1] <= -62.0f && hudBandDb[2] <= -62.0f);
    const float avgWidth = silent ? 0.0f : (0.20f * hudBandWidth[0] + 0.50f * hudBandWidth[1] + 0.30f * hudBandWidth[2]);
    // Hard-pan (L=1, R=0) has side/sqrt(mid^2+side^2) == 1/sqrt(2) ~= 0.7071 -> normalize so full speaker span == 100%
    const float spanFill = juce::jlimit (0.0f, 1.0f, avgWidth / 0.7071f);
    const float stagePct = silent ? 0.0f : (spanFill * (maxStageDeg / halfAngDeg) * 100.0f);
    // Use worst active band correlation when any band goes anti-phase (< -0.2), otherwise energy-weighted average across active bands
    float corrVal = 1.0f;
    float wSum = 0.0f, sepWeighted = 0.0f, corrWeighted = 0.0f, worstCorr = 1.0f;
    bool hasAnyActiveBand = false;
    for (int b = 0; b < 3; ++b)
    {
        const float e = hudBandDb[b] <= -62.0f ? 0.0f : std::pow (10.0f, hudBandDb[b] / 20.0f);
        if (e > 0.0f)
        {
            hasAnyActiveBand = true;
            wSum += e;
            sepWeighted  += e * liveSep[b];
            corrWeighted += e * hudBandCorr[b];
            worstCorr     = juce::jmin (worstCorr, hudBandCorr[b]);
        }
    }
    if (hasAnyActiveBand && wSum > 1.0e-5f)
        corrVal = (worstCorr < -0.20f) ? worstCorr : (corrWeighted / wSum);
    const float effSep = (hasAnyActiveBand && wSum > 1.0e-5f) ? (sepWeighted / wSum) : liveSep[1];

    g.setColour (ui::line());
    g.fillRect (infoX, kpiLineY, infoW, 1.0f);
    struct HudStat { const char* name; juce::String val; const char* unit; bool warn; };
    const HudStat stats[3] = {
        { "음장 폭",   silent ? K ("—") : juce::String ((int) std::lround (stagePct)), silent ? "" : "%", false },
        { "위상 상관", silent ? K ("—") : ui::number (corrVal, 2, true),               "",                ! silent && corrVal < -0.35f },
        { "실효 분리", silent ? K ("—") : ui::number (-effSep, 1),                     silent ? "" : "dB", false }
    };
    const float colStep = infoW / 3.0f;
    const float valPx   = infoW < 220.0f ? 14.5f : 16.0f;
    for (int i = 0; i < 3; ++i)
    {
        const float sx = infoX + (float) i * colStep;
        if (stats[i].warn)
            ui::warnDot (g, sx - 9.0f, hudBottom - 36.0f, 10.0f);
        ui::say (g, ui::font (11.5f), ui::sub(), K (stats[i].name), sx, hudBottom - 36.0f);
        const float vw = ui::say (g, ui::font (valPx), silent ? ui::mute() : ui::ink(), stats[i].val, sx, hudBottom - 14.0f);
        if (*stats[i].unit != 0)
            ui::say (g, ui::font (10.5f), ui::sub(), stats[i].unit, sx + vw + 3.0f, hudBottom - 14.0f);
    }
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
    if (tab == 2)
    {
        if (roomSubView == 1) paintRoomEqView (g);
        else                  paintRoomXRay (g);
        return;
    }

    const char* names[] = { "저음", "중음", "중고음" };
    const float numPx = column < 98 ? 24.0f : 30.0f;
    float lastNumRight = x0;
    for (int b = 0; b < 3; ++b)
    {
        const float x = x0 + (float) (b * column);
        ui::say (g, ui::font (12.0f), ui::sub(), K (names[b]), x, 23.0f);
        if (curves.sep.empty() && ! liveVerify.valid) continue;  // the filter is still being computed
        const float w = ui::say (g, ui::font (numPx, Weight::light).withExtraKerningFactor (-0.025f), ui::ink(), ui::number (-band[b], 1), x, 59.0f);
        const float uw = ui::say (g, ui::font (12.5f), ui::sub(), "dB", x + w + 4.0f, 59.0f);
        lastNumRight = x + w + 4.0f + uw;
    }
    if (! curves.sep.empty() || liveVerify.valid)
    {
        const auto tagFont = ui::font (11.5f, liveVerify.valid ? Weight::medium : Weight::regular);
        const juce::String fullTag = liveVerify.valid ? K ("효과 확인 실측") : K ("귀 측정 예측");
        const juce::String slimTag = liveVerify.valid ? K ("실측 기준") : K ("예측 기준");
        const float dotPad = liveVerify.valid ? 11.0f : 0.0f;
        const float room = x1 - lastNumRight - 10.0f;
        const juce::String tagTxt = (ui::textWidth (tagFont, fullTag) + dotPad <= room) ? fullTag : slimTag;
        if (ui::textWidth (tagFont, tagTxt) + dotPad <= room)
        {
            const float tw = ui::say (g, tagFont, liveVerify.valid ? ui::accent() : ui::mute(), tagTxt, x1, 59.0f, 1.0f);
            if (liveVerify.valid)
            {
                g.setColour (ui::accent());
                g.fillEllipse (x1 - tw - 9.0f, 59.0f - 6.5f, 5.0f, 5.0f);
            }
        }
    }

    if (tab == 0)
    {
        paintStageHud (g);
        return;
    }

    // Filter tab (tab == 1): what the lines are, and under the mouse what they are worth there
    const auto shown = linesShown();
    const auto tiny = ui::font (11.5f);
    const bool pointing = pointed >= 0 && pointed < (int) curves.f.size();
    const float y = 86.0f, legendRight = x1;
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
    const auto caption = pointing ? frequency (curves.f[(size_t) pointed]) : K ("옆 소리에 거는 필터, 가운데 소리는 그대로예요");
    if (ui::textWidth (tiny, caption) < x - x0)
        ui::say (g, tiny, pointing ? ui::ink() : ui::sub(), caption, x0, y);

    const auto plot = plotArea();
    if (plot.getWidth() < 40.0f || plot.getHeight() < 40.0f)
        return;
    const auto axis = ui::font (10.5f);
    for (float d = 12.0f; d >= bottomDb; d -= 6.0f)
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
        for (size_t k = shown.size(); k-- > 0;)            // the first one last: on top
            draw (*shown[k].v, shown[k]);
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
    const char* names[] = { "위치", "카메라" };
    for (int i = 0; i < 2; ++i)
    {
        tabs[i].setButtonText (K (names[i]));
        ui::style (tabs[i], Kind::tab);
        tabs[i].onClick = [this, i] { setTab ((Tab) i); };
        addAndMakeVisible (tabs[i]);
    }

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

    for (juce::Component* c : { (juce::Component*) &zeroButton, (juce::Component*) &aimButton, (juce::Component*) &cameraCombo,
                                (juce::Component*) &mirrorSwitch, (juce::Component*) &aimPanel })
        addChildComponent (c);
    setTab (Tab::position);
}

void SidePanel::setTab (Tab t)
{
    tab = t;
    if (tab != Tab::camera)
        cameraView.clear();                                    // not the old picture when it is opened again
    stopAim();
    for (int i = 0; i < 2; ++i)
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
    aimPanel.grabKeyboardFocus();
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
    for (auto* b : { &zeroButton, &aimButton }) b->setVisible (tab == Tab::position && ! aiming);
    for (juce::Component* c : { (juce::Component*) &cameraCombo, (juce::Component*) &mirrorSwitch })
        c->setVisible (tab == Tab::camera);

    const int count = zeroCountdown();
    const auto counting = K ("정면을 봐 주세요 ") + juce::String (count);
    zeroButton.setButtonText (count > 0 && ! zeroIsSeat ? counting : seat.off ? K ("잰 자리로 되돌리기") : K ("여기를 영점으로"));
    aimButton.setButtonText  (count > 0 && zeroIsSeat   ? counting : seat.off ? K ("여기가 잰 자리")     : K ("귀로 맞추기"));
    ui::style (zeroButton, (count > 0 ? ! zeroIsSeat : seat.off || zeroOutOfReach || zeroMissing) ? Kind::filled : Kind::quiet);
    ui::style (aimButton, count > 0 && zeroIsSeat ? Kind::filled : Kind::quiet);
    zeroButton.setEnabled (trackingOn);
    aimButton.setEnabled (seat.off || tel.earsPositions > 0 || proc.getMyEarsPositions() > 0);
    mirrorSwitch.setOn (ctrl.mirrorX != 0);
}

void SidePanel::resized()
{
    left = kDotRoom;
    right = getWidth() - ui::kReach;
    bottom = getHeight();
    const int width = right - left;

    int x = left;
    for (auto& b : tabs) x = ui::placeWords (b, x, 19) + 15;

    const juce::Rectangle<int> buttons (left, bottom - 32, width, 32);
    zeroButton.setBounds (buttons.withWidth ((width - 8) / 2));
    aimButton.setBounds (buttons.withTrimmedLeft ((width - 8) / 2 + 8));
    aimPanel.setBounds (getLocalBounds());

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
    // The tracker is off: enumerate DirectShow/MF cameras asynchronously so the message thread never stalls
    if (fresh.isEmpty() && tab == Tab::camera && isShowing())
    {
        {
            const std::lock_guard<std::mutex> lk (camProbe->mtx);
            probedCameras = camProbe->names;
        }
        const int64_t now = juce::Time::currentTimeMillis();
        if (now - lastProbeMs > 3500 && ! camProbe->busy.exchange (true, std::memory_order_acq_rel))
        {
            lastProbeMs = now;
            auto st = camProbe;
            std::thread ([st]
            {
                juce::StringArray found;
                for (const auto& name : xtc::ht::listSystemVideoCameraNames())
                    found.add (juce::String::fromUTF8 (name.c_str()));
                {
                    const std::lock_guard<std::mutex> lk (st->mtx);
                    st->names = std::move (found);
                }
                st->busy.store (false, std::memory_order_release);
            }).detach();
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
                        const xtc::ht::PosePrecisionBlock* htPrec, bool editorOwnsCompareOff)
{
    using namespace xtc::bridge;
    tel = t;
    fromEngine = externalEngine;
    compareIsOff = localCompareOff;
    compareOwnedByEd = editorOwnsCompareOff;
    ctrl = htCtrl;
    pose = htPose;
    syncCameraList();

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
                                                                        (htPrec->flags & 1u) != 0u,
                                                                        (htPrec->flags & 4u) != 0u ? htPrec->upperScaleRatio : 0.0f,
                                                                        (htPrec->flags & 2u) != 0u)
                                   : xtc::ht::trustedDepthCm (pose.zCm, camDist, yaw0))
                                : engineFollows ? t.trackZCm : 0.0f;
    const float lensT   = (havePrec && htPrec->lensTanHalfHfov2 > 0.5f)
                        ? xtc::ht::clampTanHalfHfov2 (htPrec->lensTanHalfHfov2) : xtc::ht::kDefaultTanHalfHfov2;
    const float lensK1  = havePrec ? xtc::ht::clampRadialK1 (htPrec->lensRadialK1) : 0.0f;
    const float fAsp    = (pose.frameWidth > 0 && pose.frameHeight > 0)
                        ? (float) pose.frameHeight / (float) pose.frameWidth : (9.0f / 16.0f);
    float uRawCx = pose.rawCx, uRawCy = pose.rawCy, uRawW = pose.rawFaceW;
    if (fresh && std::abs (lensK1) >= 1.0e-5f)
        xtc::ht::undistortNormPose (pose.rawCx, pose.rawCy, pose.rawFaceW, lensT, lensK1, fAsp, uRawCx, uRawCy, uRawW);
    float latRefCx = uRawCx;
    if (havePrec && (htPrec->flags & 8u) != 0u && std::isfinite (htPrec->reserved[0])
        && htPrec->reserved[0] >= 0.02f && htPrec->reserved[0] <= 0.98f)
    {
        float uRCx = htPrec->reserved[0], uRCy = pose.rawCy, uRW = pose.rawFaceW;
        if (std::abs (lensK1) >= 1.0e-5f)
            xtc::ht::undistortNormPose (htPrec->reserved[0], pose.rawCy, pose.rawFaceW, lensT, lensK1, fAsp, uRCx, uRCy, uRW);
        latRefCx = uRCx;
    }
    const float x       = fresh ? xtc::ht::trustedLateralCm (pose.xCm, pose.zCm, z, latRefCx, ctrl.mirrorX != 0, ctrl.acousticScaleFactor, lensT)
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
        const float z0          = xtc::ht::calibratedDistanceCm (seat.zeroCx, seat.zeroCy, seat.zeroFaceW, lensT, lensK1, fAsp);
        const float roomYawDeg  = pose.yawDeg + (float) xtc::lookingAtCameraDeg (pose.xCm, pose.zCm, z0);
        const float trustedZ    = havePrec
                                ? xtc::ht::trustedDepthConcordantCm (pose.zCm, z0, roomYawDeg, htPrec->nodDeg,
                                                                     htPrec->picBoxRatio, htPrec->zeroPicBoxRatio,
                                                                     (htPrec->flags & 1u) != 0u,
                                                                     (htPrec->flags & 4u) != 0u ? htPrec->upperScaleRatio : 0.0f,
                                                                     (htPrec->flags & 2u) != 0u)
                                : xtc::ht::trustedDepthCm (pose.zCm, z0, roomYawDeg);
        const float zScale      = std::clamp (std::clamp (ctrl.acousticScaleFactor, 0.35f, 2.8f), 0.75f, 1.10f);
        const float zCurTrusted = std::clamp (z0 - trustedZ / zScale, 25.0f, std::max (320.0f, z0 + 140.0f));
        float uZeroCx = seat.zeroCx, uZeroCy = seat.zeroCy, uZeroW = seat.zeroFaceW;
        if (std::abs (lensK1) >= 1.0e-5f)
            xtc::ht::undistortNormPose (seat.zeroCx, seat.zeroCy, seat.zeroFaceW, lensT, lensK1, fAsp, uZeroCx, uZeroCy, uZeroW);
        up = xtc::ht::computeHeightCmAtDepth (uRawCy, zCurTrusted, uZeroCy, z0, ctrl.acousticScaleFactor, fAsp, lensT);
    }
    upCm += 0.45f * (up - upCm);
    if (tab == Tab::position && (lastHabitsReadMs == 0 || juce::Time::currentTimeMillis() - lastHabitsReadMs > 4000))
    {
        lastHabitsReadMs = juce::Time::currentTimeMillis();
        const auto hf = ClearXtcProcessor::getHabitsFile();
        if (! hf.existsAsFile())
        {
            habits = {};
        }
        else
        {
            std::string raw;
            xtc::habits::ListeningHabits parsed {};
            if (xtc::ht::readTextFileResilient (hf.getFullPathName().toStdString(), raw)
                && xtc::habits::ListeningHabits::parse (raw, parsed))
                habits = parsed;
        }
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
    look << (int) trackingOn << (int) headSeen << (int) seat.off << ' ';
    if (tab == Tab::position)
    {
        const auto m = positionMessage();
        add (xCm, 0.05f); add (zCm, 0.05f); add (yawDeg, 0.5f); add (upCm, 0.1f); add (radarCm, 0.2f);
        add (proc.getSpeakerHalfAngleDeg(), 0.2f); add (proc.getSpeakerDistCm(), 2.0f);
        look << m.text << m.more << (int) m.warn << ' ' << (int) (habits.totalSec / 60)
             << ' ' << (int) seat.hasZero << ' ' << (int) tel.earsPositions << ' ' << proc.getCurveVersion();
    }
    else
    {
        const auto m = positionMessage();
        look << (int) cameraRuns() << (int) (pose.meanLuma < 32.0f) << (int) std::lround (pose.fps) << ' ' << (int) pose.frameWidth << ' '
             << (int) xtc::ht::cameraSeesNothing (pose) << (int) trackerAlive << (int) pose.status << ' '
             << (int) seat.hasZero << ' ' << m.text << m.more;
    }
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
        if ((float) at.y >= spkTipTop && (float) at.y <= spkTipBottom)
        {
            const float ang = proc.getSpeakerHalfAngleDeg();
            const float dist = proc.getSpeakerDistCm();
            return K ("귀 측정으로 자동 인식된 스피커 배치: 반각 ") + juce::String (ang, 1) + K ("° (좌우 ") + juce::String (2.0f * ang, 1)
                 + K ("°) · 거리 ") + juce::String ((int) std::lround (dist)) + K (" cm");
        }
        if (habits.totalSec >= 60 && habitsTipY > 0.0f && (float) at.y >= habitsTipY - 12.0f && (float) at.y <= habitsTipY + 6.0f)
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
    return {};
}

//==============================================================================
void SidePanel::paint (juce::Graphics& g)
{
    if (aimPanel.isVisible())
        return;
    if (tab == Tab::position) paintPosition (g);
    else                      paintCamera (g);
}

void SidePanel::paintMessage (juce::Graphics& g, const Message& m, float baseline)
{
    if (m.warn)
        ui::warnDot (g, (float) left - 13.0f, baseline, 12.5f);
    ui::sayIn (g, ui::font (12.5f), ui::ink(), m.text, (float) left, baseline, (float) (right - left));
    ui::sayIn (g, ui::font (12.5f), ui::sub(), m.more, (float) left, baseline + 21.0f, (float) (right - left));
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
    spkTipTop    = c.y - 1.42f * r - 14.0f;
    spkTipBottom = c.y - 1.42f * r + 14.0f;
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

    auto at = [&] (float x, float z)
    {
        juce::Point<float> p (perCm * x, -perCm * z);
        if (const float d = p.getDistanceFromOrigin(); d > 1.12f * r) p *= 1.12f * r / d;
        return c + p;
    };
    // Live 3D sweet-spot acoustic field contours (4 cm peak & 9 cm core around measured seat) + pose anchors
    const float seatX = seat.off ? -seat.xCm : 0.0f;
    const float seatZ = seat.off ? -seat.zCm : 0.0f;
    if (tel.earsPositions > 0)
    {
        const auto sc = at (seatX, seatZ);
        const float coreR = juce::jmin (0.95f * r, perCm * 9.0f);
        const float peakR = juce::jmin (0.65f * r, perCm * 4.0f);
        if (coreR > 4.0f)
        {
            g.setColour (ui::accent().withAlpha (trackingOn ? 0.06f : 0.03f));
            g.fillEllipse (sc.x - coreR, sc.y - coreR, 2.0f * coreR, 2.0f * coreR);
            g.setColour (ui::accent().withAlpha (trackingOn ? 0.22f : 0.12f));
            g.drawEllipse (sc.x - coreR, sc.y - coreR, 2.0f * coreR, 2.0f * coreR, 1.0f);
        }
        if (peakR > 2.5f)
        {
            g.setColour (ui::accent().withAlpha (trackingOn ? 0.11f : 0.05f));
            g.fillEllipse (sc.x - peakR, sc.y - peakR, 2.0f * peakR, 2.0f * peakR);
            g.setColour (ui::accent().withAlpha (trackingOn ? 0.36f : 0.18f));
            g.drawEllipse (sc.x - peakR, sc.y - peakR, 2.0f * peakR, 2.0f * peakR, 1.0f);
        }
        const auto anchors = proc.getActivePoseAnchors();
        for (const auto& a : anchors)
        {
            if (std::hypot (a.xCm, a.zCm) < 3.0f) continue;
            const juce::Point<float> ap (perCm * (seatX + a.xCm), -perCm * (seatZ + a.zCm));
            if (ap.getDistanceFromOrigin() > 1.08f * r) continue;
            const auto pt = c + ap;
            if (a.synthetic)
            {
                g.setColour (ui::accent().withAlpha (trackingOn ? 0.42f : 0.22f));
                g.drawEllipse (pt.x - 2.3f, pt.y - 2.3f, 4.6f, 4.6f, 1.1f);
            }
            else
            {
                g.setColour (ui::accent().withAlpha (trackingOn ? 0.46f : 0.24f));
                g.fillEllipse (pt.x - 2.2f, pt.y - 2.2f, 4.4f, 4.4f);
            }
        }
    }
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
    if (trackingOn && headSeen && tel.earsPositions > 0)
    {
        const float dx = xCm - seatX, dz = zCm - seatZ;
        const float distCm = std::hypot (dx, dz);
        juce::String coach;
        juce::Colour coachCol = ui::sub();
        if (distCm <= 4.0f)
        {
            coach    = K ("스위트스팟 정중앙");
            coachCol = ui::accent();
        }
        else
        {
            juce::StringArray dirs;
            const int ax = (int) std::lround (std::abs (dx));
            const int az = (int) std::lround (std::abs (dz));
            if (std::abs (dx) >= 2.5f && ax > 0)
                dirs.add ((dx > 0.0f ? K ("왼쪽 ") : K ("오른쪽 ")) + juce::String (ax) + " cm");
            if (std::abs (dz) >= 2.5f && az > 0)
                dirs.add ((dz > 0.0f ? K ("뒤로 ") : K ("앞으로 ")) + juce::String (az) + " cm");
            if (dirs.isEmpty())
            {
                coach    = K ("핵심 영역");
                coachCol = ui::accent();
            }
            else
            {
                coach    = (distCm <= 9.0f ? K ("핵심 영역 · ") : K ("권장 이동: ")) + dirs.joinIntoString (K (" · "));
                coachCol = distCm <= 9.0f ? ui::sub() : ui::ink();
            }
        }
        const float coachY = (float) bottom - (habits.totalSec >= 60 ? 113.0f : 95.0f);
        ui::sayIn (g, ui::font (11.5f), coachCol, coach, (float) left, coachY, width);
    }
    if (habits.totalSec >= 60)
    {
        habitsTipY = (float) bottom - 95.0f;
        const juce::String summary = width < 290.0f
            ? (K ("평소: 가로 ") + ui::number (habits.meanXCm(), 1, true)
               + K (", 위 ") + ui::number (habits.meanYCm(), 1, true)
               + K (", 앞 ") + ui::number (habits.meanZCm(), 1, true)
               + K (" · 정면 ") + juce::String (habits.sweetPct()) + "%")
            : (K ("평소 평균: 가로 ") + ui::number (habits.meanXCm(), 1, true)
               + K (", 위아래 ") + ui::number (habits.meanYCm(), 1, true)
               + K (", 앞뒤 ") + ui::number (habits.meanZCm(), 1, true)
               + K (" cm · 정면 ") + juce::String (habits.sweetPct()) + "%");
        ui::sayIn (g, ui::font (10.5f), ui::mute(), summary, (float) left, habitsTipY, width);
    }
    else
    {
        habitsTipY = 0.0f;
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
    view.onNeedRoomXRay = [this] { return proc.getRoomXRayReport(); };
    view.onNeedRoomEqMaps = [this] { return proc.getRoomEqPoseMaps(); };
    view.onNeedRoomEqTarget = [this] (std::array<float, xtc::kRoomEqBins>& dst) { return proc.getRoomEqTargetCurveDb (dst); };
    view.onNeedFullRoomCurve = [this] { return proc.getFullRangeRoomCurve(); };
    view.onHasRoomBaseline   = [this] { return proc.hasRoomBaseline(); };
    view.onNeedRoomBefore    = [this] { return proc.getRoomBaselineSnapshot(); };
    view.onNeedRoomNow       = [this] { return proc.getCurrentRoomSnapshot(); };
    view.onRoomMenu          = [this] (juce::Component& button) { openRoomMenu (button); };

    auditionButton.setButtonText (K ("입체 체감음"));
    auditionButton.setTooltip (K ("좌·중앙·우 및 360° 회전 체감음을 재생해 XTC 효과를 바로 비교해요."));
    auditionButton.onClick = [this] { toggleAudition(); };
    measureButton.setButtonText (K ("귀 측정"));
    measureButton.setTooltip (K ("내 귀와 방을 측정해 맞춤 XTC 필터를 만들고 방 진단을 확인해요."));
    measureButton.onClick = [this] { showMeasurement (! measurePanel.isVisible()); };
    themeButton.setTooltip (K ("밝은 화면 / 어두운 화면 전환"));
    themeButton.onClick = [this] { setDarkTheme (! ui::isDark()); };
    compareSwitch.setTooltip (K ("크로스토크 상쇄(XTC) 켜기/끄기 비교"));
    trackingSwitch.setTooltip (K ("웹캠 120 Hz 헤드트래킹 켜기/끄기"));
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

    noticeCloseButton.onClick = [this]
    {
        stopHelper();
        if (showedJustUpdatedNotice && ! cachedUpdateState.justUpdatedTo.empty())
        {
            const auto sig = ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString();
            auto st = xtc::updater::loadUpdateState (sig);
            if (! st.justUpdatedTo.empty())
            {
                st.justUpdatedTo.clear();
                xtc::updater::saveUpdateState (sig, st);
            }
            cachedUpdateState.justUpdatedTo.clear();
        }
        tell ({});
    };
    addChildComponent (noticeCloseButton);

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
    stopUpdateWorker();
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
    const auto name = hasFileNow ? proc.getActiveEarProfileName() : juce::String ("v" LUCIDFIELD_VERSION_STR);
    if (name != lastProfileLabel)
    {
        lastProfileLabel = name;
        profileButton.setButtonText (name);
        resized();
        repaint (0, 0, getWidth(), 2 * kHeader);
    }
}

void ClearXtcEditor::updateProfileTooltip (const xtc::bridge::EngineTelemetry& tel)
{
    const int poses    = tel.earsPositions > 0 ? (int) tel.earsPositions : proc.getMyEarsPositions();
    const int sittings = tel.sittingsMerged > 0 ? (int) tel.sittingsMerged : proc.getMyEarsSittings();
    const int taps     = tel.activeTaps > 0 ? (int) tel.activeTaps : proc.getActiveTaps();
    const double fs    = tel.sampleRate >= 8000 ? (double) tel.sampleRate : 48000.0;
    const double khz   = 0.001 * fs;
    const double delay = 1000.0 * (tel.latencySamples > 0 ? (double) tel.latencySamples : (double) proc.getLatencySamples()) / fs;

    juce::String tip;
    if (poses > 0)
    {
        tip = K ("LucidField v") + juce::String (LUCIDFIELD_VERSION_STR) + K (" · ");
        if (sittings > 1) tip += juce::String (sittings) + K ("회, ");
        tip += juce::String (poses) + K ("자세");
        if (taps > 0) tip += K (" · ") + juce::String (taps) + K ("탭");
        tip += K (" · ") + juce::String (khz, std::abs (khz - std::round (khz)) < 0.001 ? 0 : 1) + K (" kHz · 지연 ")
             + juce::String (delay, 1) + " ms";
    }
    else
    {
        tip = K ("LucidField v") + juce::String (LUCIDFIELD_VERSION_STR) + K (" · 업데이트 및 설정 메뉴");
    }
    if (tip != lastProfileTooltip)
    {
        lastProfileTooltip = tip;
        profileButton.setTooltip (tip);
    }
}

void ClearXtcEditor::openProfileMenu()
{
    if (measurePanel.isBusy()) return;
    const auto st = proc.getEarProfiles();
    const std::string sig = ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString();
    cachedUpdateState = xtc::updater::loadUpdateState (sig);
    const bool autoUpdOn = xtc::updater::isAutoUpdateEnabled (sig);

    juce::PopupMenu menu;
    if (! st.list.empty())
    {
        for (int i = 0; i < (int) st.list.size(); ++i)
        {
            const auto& p = st.list[(size_t) i];
            menu.addItem (i + 1, juce::String::fromUTF8 (p.name.c_str()), true, p.id == st.activeId);
        }
        menu.addSeparator();
        const bool secNow = proc.isSecondListenerDetected();
        menu.addItem (2027, secNow ? K ("2인 청취 자동 완화 · 2인 감지 중") : K ("2인 청취 자동 완화 (웹캠 감지)"),
                      true, proc.isDualZoneEnabled());
        menu.addItem (2025, K ("역위상 보호 (인공 역위상 완화)"), true, proc.isPhaseGuardEnabled());
        menu.addSeparator();
        menu.addItem (1001, K ("새 이름으로 복제 저장..."));
        menu.addItem (1002, K ("이름 바꾸기..."));
        menu.addItem (1003, K ("현재 프로필 삭제"), st.list.size() > 1);
        menu.addSeparator();
    }

    // Independent Left / Right In-Ear Microphone Calibration submenu (always available, default OFF)
    {
        const auto mc = proc.getDualMicCal();
        const uint32_t bakedMask = proc.getCurrentEarsMicCalMask();
        uint64_t bakedHashL = 0, bakedHashR = 0;
        proc.getCurrentEarsMicCalHashes (bakedHashL, bakedHashR);
        juce::PopupMenu calMenu;
        const juce::String lLbl = mc.left.valid
            ? (K ("왼쪽(L): ") + juce::String::fromUTF8 (mc.left.name.c_str()) + K (" · 변경..."))
            : K ("왼쪽(L) 파일 불러오기...");
        const juce::String rLbl = mc.right.valid
            ? (K ("오른쪽(R): ") + juce::String::fromUTF8 (mc.right.name.c_str()) + K (" · 변경..."))
            : K ("오른쪽(R) 파일 불러오기...");
        calMenu.addItem (2040, lLbl, true, mc.left.valid);
        calMenu.addItem (2041, K ("왼쪽(L) 보정 해제"), mc.left.valid, false);
        calMenu.addSeparator();
        calMenu.addItem (2042, rLbl, true, mc.right.valid);
        calMenu.addItem (2043, K ("오른쪽(R) 보정 해제"), mc.right.valid, false);
        if (mc.anyValid())
        {
            calMenu.addSeparator();
            if (mc.left.valid)
                calMenu.addItem (2048, "L · " + juce::String::fromUTF8 (mc.left.rangeSummary().c_str()), false, false);
            if (mc.right.valid)
                calMenu.addItem (2049, "R · " + juce::String::fromUTF8 (mc.right.rangeSummary().c_str()), false, false);
            if (hasFileNow)
            {
                // 40-2: Compare exact calibration hashes (not just bitmask!) so swapped .cal files are never mislabeled
                const bool lBak = (bakedMask & 1u) != 0u, rBak = (bakedMask & 2u) != 0u;
                const bool conflict = (mc.left.valid  && lBak && mc.hashL() != bakedHashL)
                                   || (mc.right.valid && rBak && mc.hashR() != bakedHashR);
                const bool exactBaked = ! conflict
                                     && (! mc.left.valid  || (lBak && mc.hashL() == bakedHashL))
                                     && (! mc.right.valid || (rBak && mc.hashR() == bakedHashR));
                const juce::String stTxt = conflict
                    ? K ("다른 보정이 측정에 포함되어 있어요 (새 보정은 다음 귀 측정부터 반영)")
                    : exactBaked
                        ? K ("현재 측정 시 이미 반영됨 (이중 보정 차단)")
                        : K ("방 진단·룸 커브에 실시간 반영 중 (재측정 시 XTC 포함)");
                calMenu.addItem (2050, stTxt, false, false);
            }
        }
        else if (hasFileNow && bakedMask != 0u)
        {
            calMenu.addSeparator();
            calMenu.addItem (2050, K ("현재 측정 파일에는 이전 마이크 보정이 포함되어 있어요"), false, false);
        }
        const juce::String calTitle = mc.bothValid() ? K ("이어마이크 칼리브레이션 (L·R)")
                                    : mc.left.valid  ? K ("이어마이크 칼리브레이션 (L)")
                                    : mc.right.valid ? K ("이어마이크 칼리브레이션 (R)")
                                                     : K ("이어마이크 칼리브레이션 (미적용)");
        menu.addSubMenu (calTitle, calMenu);
        menu.addSeparator();
    }

    const bool hasNewer = ! cachedUpdateState.latestVersion.empty()
                       && xtc::ver::isNewerStable (cachedUpdateState.latestVersion, LUCIDFIELD_VERSION_STR);
    const juce::String latestLabel = "v" + juce::String::fromUTF8 (cachedUpdateState.latestVersion.c_str());
    if (updateState->busy.load (std::memory_order_acquire) || (hasNewer && cachedUpdateState.status == "downloading"))
        menu.addItem (2030, (hasNewer ? latestLabel + K (" 업데이트 다운로드 중... (") + juce::String (cachedUpdateState.progressPct) + "%)"
                                      : K ("업데이트 확인 중...")), false, false);
    else if (hasNewer && cachedUpdateState.status == "waiting_editor_close")
        menu.addItem (2030, latestLabel + K (" 준비 완료 (편집기 닫으면 자동 적용)"), false, false);
    else if (hasNewer && (cachedUpdateState.status == "available" || cachedUpdateState.status == "ready_admin" || cachedUpdateState.status == "error"))
        menu.addItem (2030, latestLabel + K (" 지금 업데이트"), true, false);
    else
        menu.addItem (2030, K ("현재 최신 버전 (v") + juce::String (LUCIDFIELD_VERSION_STR) + K (") · 업데이트 확인"), true, false);
    menu.addItem (2031, K ("자동 업데이트"), true, autoUpdOn);

    juce::Component::SafePointer<ClearXtcEditor> safe (this);
    menu.showMenuAsync (juce::PopupMenu::Options().withTargetComponent (&profileButton).withMinimumWidth (210),
                        [safe, st, hasNewer] (int choice)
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
                            else if (choice == 2027)
                            {
                                const bool next = ! safe->proc.isDualZoneEnabled();
                                safe->proc.setDualZoneEnabled (next, true);
                                safe->tell (next ? K ("2인 청취 자동 완화를 켰어요. 웹캠에 2명이 함께 잡히면 옆자리 위상 왜곡을 자동으로 줄여요.")
                                                 : K ("2인 청취 자동 완화를 껐어요."));
                            }
                            else if (choice == 2025)
                            {
                                const bool next = ! safe->proc.isPhaseGuardEnabled();
                                safe->proc.setPhaseGuardEnabled (next, true);
                                safe->tell (next ? K ("역위상 보호를 켰어요. 인공 역위상 소리의 저음 뭉침과 귀 압박만 줄여요.")
                                                 : K ("역위상 보호를 껐어요."));
                            }
                            else if (choice == 2040)
                                safe->chooseMicCalFile (false);
                            else if (choice == 2041)
                            {
                                safe->proc.clearMicCalChannel (false);
                                safe->tell (K ("왼쪽(L) 이어마이크 칼리브레이션을 해제했어요."));
                            }
                            else if (choice == 2042)
                                safe->chooseMicCalFile (true);
                            else if (choice == 2043)
                            {
                                safe->proc.clearMicCalChannel (true);
                                safe->tell (K ("오른쪽(R) 이어마이크 칼리브레이션을 해제했어요."));
                            }
                            else if (choice == 2030)
                            {
                                if (hasNewer && (safe->cachedUpdateState.status == "available"
                                                 || safe->cachedUpdateState.status == "ready_admin"
                                                 || safe->cachedUpdateState.status == "error"))
                                    safe->startUpdateInstall (true);
                                else
                                    safe->startUpdateCheck (true);
                            }
                            else if (choice == 2031)
                            {
                                const std::string sigDir = ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString();
                                const bool next = ! xtc::updater::isAutoUpdateEnabled (sigDir);
                                xtc::updater::setAutoUpdateEnabled (sigDir, next);
                                if (next)
                                    xtc::updater::clearTrackerUserExited (sigDir);
                               #if JUCE_WINDOWS
                                xtc::ht::syncTrackerAutostartRegistry (safe->proc.isHeadTrackingEnabled() || next,
                                                                       xtc::ht::findTrackerExePath());
                               #endif
                                safe->tell (next ? K ("자동 업데이트를 켰어요. 새 버전이 나오면 백그라운드에서 자동으로 적용해요.")
                                                 : K ("자동 업데이트를 껐어요. 새 버전 알림만 띄워 드릴게요."));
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

void ClearXtcEditor::chooseMicCalFile (bool isRight)
{
    const auto startDir = juce::File::getSpecialLocation (juce::File::userHomeDirectory).getChildFile ("Downloads");
    const auto from = startDir.isDirectory() ? startDir : juce::File::getSpecialLocation (juce::File::userDocumentsDirectory);
    const auto title = isRight ? K ("오른쪽(R) 이어마이크 칼리브레이션 파일 선택")
                               : K ("왼쪽(L) 이어마이크 칼리브레이션 파일 선택");
    micCalChooser = std::make_unique<juce::FileChooser> (title, from, "*.cal;*.txt;*.frd;*.csv;*.CAL;*.TXT;*.FRD;*.CSV");
    juce::Component::SafePointer<ClearXtcEditor> safe (this);
    micCalChooser->launchAsync (juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles,
                                [safe, isRight] (const juce::FileChooser& fc)
                                {
                                    if (safe == nullptr) return;
                                    const auto picked = fc.getResult();
                                    if (picked == juce::File()) return;
                                    juce::String err;
                                    if (safe->proc.setMicCalFile (isRight, picked, err))
                                    {
                                        const auto mc = safe->proc.getDualMicCal();
                                        const auto& c = isRight ? mc.right : mc.left;
                                        uint64_t bHL = 0, bHR = 0;
                                        safe->proc.getCurrentEarsMicCalHashes (bHL, bHR);
                                        safe->view.setMicCalSummary (mc.mask(), mc.hashL(), mc.hashR(),
                                                                     safe->proc.getCurrentEarsMicCalMask(), bHL, bHR);
                                        safe->view.invalidateRoomViews();
                                        safe->tell ((isRight ? K ("오른쪽(R) 마이크 보정(") : K ("왼쪽(L) 마이크 보정("))
                                                    + juce::String::fromUTF8 (c.name.c_str())
                                                    + K (")을 적용했어요. 방 진단·룸 커브와 다음 측정에 자동 반영돼요."));
                                    }
                                    else if (err.isNotEmpty())
                                    {
                                        safe->tell (K ("마이크 보정 파일 읽기 실패: ") + err, true);
                                    }
                                });
}

void ClearXtcEditor::openRoomMenu (juce::Component& below)
{
    const bool ready = view.getRoomReport().valid;
    juce::PopupMenu menu;
    menu.addItem (1, K ("현재 상태를 기준(Before)으로 저장"), ready);
    menu.addItem (2, K ("저장된 기준 지우기"), proc.hasSavedRoomBaseline());
    menu.addSeparator();
    menu.addItem (3, K ("진단 요약 클립보드 복사"), ready);
    menu.addItem (4, K ("룸 커브 REW 파일 내보내기 (.txt)"), ready);
    juce::Component::SafePointer<ClearXtcEditor> safe (this);
    menu.showMenuAsync (juce::PopupMenu::Options().withTargetComponent (&below).withMinimumWidth (210),
                        [safe] (int choice) { if (safe != nullptr && choice != 0) safe->chosenFromRoomMenu (choice); });
}

void ClearXtcEditor::chosenFromRoomMenu (int choice)
{
    if (choice == 1)
    {
        const bool saved = proc.saveCurrentRoomBaseline();
        view.roomBaselineChanged();
        tell (saved ? K ("현재 상태를 기준으로 저장했어요. 방을 바꾸고 다시 재면 [비교]로 차이를 볼 수 있어요.") : K ("기준을 저장하지 못했어요."), ! saved);
    }
    else if (choice == 2)
    {
        proc.clearRoomBaseline();
        view.roomBaselineChanged();
        tell (proc.hasSavedRoomBaseline() ? K ("저장된 기준을 지우지 못했어요.") : K ("저장된 기준을 지웠어요."), proc.hasSavedRoomBaseline());
    }
    else if (choice == 3)
    {
        const auto text = view.roomSummaryText (juce::Time::getCurrentTime());
        if (text.isEmpty()) return;
        juce::SystemClipboard::copyTextToClipboard (text.replace ("\n", "\r\n"));
        tell (K ("방 진단 요약을 복사했어요. 붙여 넣기로 쓰세요."));
    }
    else if (choice == 4)
        exportRoomCurves();
}

bool ClearXtcEditor::writeRoomCurves (const xtc::roomeq::FullRangeRoomCurve& curve, const juce::File& chosen, juce::String& writtenAs)
{
    using xtc::roomeq::CurveChannel;
    struct Part { const char* ending; CurveChannel channel; };
    const Part parts[3] = { { "_L", CurveChannel::left }, { "_R", CurveChannel::right }, { "_Avg", CurveChannel::average } };
    const auto folder = chosen.getParentDirectory();
    const auto base   = chosen.getFileNameWithoutExtension();
    const auto type   = chosen.getFileExtension().isEmpty() ? juce::String (".txt") : chosen.getFileExtension();
    if (! curve.valid || base.isEmpty() || ! folder.isDirectory()) return false;
    for (int n = 1; n < 1000; ++n)
    {
        writtenAs = n == 1 ? base : base + "_" + juce::String (n);
        bool taken = false;             // an earlier export stays as it is
        for (const auto& p : parts)
            taken = taken || folder.getChildFile (writtenAs + p.ending + type).exists();
        if (taken) continue;
        for (const auto& p : parts)
            if (! folder.getChildFile (writtenAs + p.ending + type).replaceWithText (juce::String (xtc::roomeq::formatRewTxt (curve, p.channel))))
                return false;
        return true;
    }
    return false;
}

void ClearXtcEditor::exportRoomCurves()
{
    const auto curve = view.getFullRoomCurve();
    if (! curve.valid)
    {
        tell (K ("내보낼 룸 커브가 없어요."), true);
        return;
    }
    const auto file = juce::File::getSpecialLocation (juce::File::userDocumentsDirectory)
                          .getChildFile ("LucidField_RoomCurve_" + juce::Time::getCurrentTime().formatted ("%Y%m%d") + ".txt");
    roomCurveChooser = std::make_unique<juce::FileChooser> (K ("룸 커브 REW 파일 내보내기"), file, "*.txt;*.frd");
    juce::Component::SafePointer<ClearXtcEditor> safe (this);
    roomCurveChooser->launchAsync (juce::FileBrowserComponent::saveMode | juce::FileBrowserComponent::canSelectFiles,
                                   [safe, curve] (const juce::FileChooser& fc)
                                   {
                                       if (safe == nullptr) return;
                                       const auto picked = fc.getResult();
                                       if (picked == juce::File()) return;
                                       juce::String name;
                                       const bool written = writeRoomCurves (curve, picked, name);
                                       safe->tell (written ? K ("REW 룸 커브(L·R·Avg) 3개 파일을 저장했어요")
                                                             + (name == picked.getFileNameWithoutExtension() ? juce::String() : K (" (이름: ") + name + ")")
                                                           : K ("룸 커브 파일을 저장하지 못했어요."), ! written);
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
    if ((mode == 1 || mode == 2) && text.isEmpty())
    {
        profileEdit.grabKeyboardFocus();
        return;
    }
    cancelProfilePrompt();

    juce::String err;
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
    helperResult = {};
    auditionButton.setButtonText (K ("입체 체감음"));
    resized();
}

void ClearXtcEditor::toggleAudition()
{
    if (measurePanel.isBusy())
        return;
    const bool wasPlaying = activeHelper == HelperTask::audition;
    stopHelper();
    tell ({});
    if (wasPlaying)
        return;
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

void ClearXtcEditor::stopUpdateWorker()
{
    if (updateState != nullptr)
        updateState->cancel.store (true, std::memory_order_release);
}

void ClearXtcEditor::startUpdateCheck (bool manual)
{
   #if JUCE_WINDOWS
    if (xtc::updater::isNetworkUpdateDisabled())
    {
        if (manual)
            tell (K ("현재 최신 버전(v") + juce::String (LUCIDFIELD_VERSION_STR) + K (")을 사용 중이에요."));
        return;
    }
    if (updateState->busy.exchange (true, std::memory_order_acq_rel))
        return;
    updateState->cancel.store (false, std::memory_order_release);
    if (manual)
        tell (K ("최신 버전을 확인하고 있어요..."));

    const std::string sig = ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString();
    auto state = updateState;
    juce::Component::SafePointer<ClearXtcEditor> safeThis (this);
    std::thread ([state, safeThis, sig, manual]
    {
        struct BusyReset
        {
            std::shared_ptr<UpdateWorkerState> s;
            bool armed = true;
            ~BusyReset() { if (armed) s->busy.store (false, std::memory_order_release); }
        } guard { state };
        auto postNotice = [&state] (const juce::String& msg, bool warn)
        {
            const std::lock_guard<std::mutex> lk (state->noticeLock);
            state->pendingNotice    = msg;
            state->pendingWarns     = warn;
            state->hasPendingNotice = true;
        };
        xtc::updater::ReleaseInfo info;
        bool hasUpd = false;
        std::string err;
        auto st = xtc::updater::loadUpdateState (sig);
        const bool ok = xtc::updater::checkLatestRelease (LUCIDFIELD_VERSION_STR, info, hasUpd, err, &state->cancel);
        st.lastCheckMs = xtc::ht::nowEpochMs();
        if (! ok)
        {
            if (manual && ! state->cancel.load (std::memory_order_acquire))
                postNotice (juce::String::fromUTF8 (err.c_str()), true);
            xtc::updater::saveUpdateState (sig, st);
            return;
        }
        st.latestVersion = info.normalizedVer;
        st.zipName       = info.zipName;
        st.zipUrl        = info.zipUrl;
        st.zipSha256     = info.zipSha256;
        if (! hasUpd)
        {
            st.status = "up_to_date";
            st.errorMsg.clear();
            xtc::updater::saveUpdateState (sig, st);
            if (manual)
                postNotice (K ("현재 최신 버전(v") + juce::String (LUCIDFIELD_VERSION_STR) + K (")을 사용 중이에요."), false);
            return;
        }
        st.status = "available";
        st.errorMsg.clear();
        xtc::updater::saveUpdateState (sig, st);

        const bool wantAuto = manual || xtc::updater::isAutoUpdateEnabled (sig);
        if (! wantAuto)
        {
            postNotice (K ("새 버전 v") + juce::String::fromUTF8 (info.normalizedVer.c_str())
                        + K ("이 나왔어요. 프로필 메뉴에서 업데이트할 수 있어요."), false);
            return;
        }
        if (state->cancel.load (std::memory_order_acquire))
            return;
        guard.armed = false;
        state->busy.store (false, std::memory_order_release);
        juce::MessageManager::callAsync ([safeThis, manual]
        {
            if (safeThis != nullptr)
                safeThis->startUpdateInstall (manual);
        });
    }).detach();
   #else
    (void) manual;
   #endif
}

void ClearXtcEditor::startUpdateInstall (bool allowAdminPrompt)
{
   #if JUCE_WINDOWS
    if (xtc::updater::isNetworkUpdateDisabled()) return;
    if (updateState->busy.exchange (true, std::memory_order_acq_rel)) return;
    updateState->cancel.store (false, std::memory_order_release);

    const std::string sig     = ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString();
    const std::string mapPath = ClearXtcProcessor::getHeadTrackMapFile().getFullPathName().toStdString();
    xtc::updater::clearTrackerUserExited (sig);
    const std::string hostExe = juce::File::getSpecialLocation (juce::File::currentExecutableFile).getFullPathName().toStdString();
    xtc::ht::ControlBlock cCur {}; xtc::ht::PoseBlock pCur {};
    proc.getHeadTrackState (cCur, pCur);
    const DWORD liveTrackerPid = (pCur.heartbeatMs > 0 && (xtc::ht::nowEpochMs() - pCur.heartbeatMs) < 3000) ? pCur.trackerPid : 0;
    const bool isStandaloneWrapper = (proc.wrapperType == juce::AudioProcessor::wrapperType_Standalone);
    auto state = updateState;

    std::thread ([state, sig, mapPath, hostExe, liveTrackerPid, isStandaloneWrapper, allowAdminPrompt]
    {
        struct BusyReset { std::shared_ptr<UpdateWorkerState> s; ~BusyReset() { s->busy.store (false, std::memory_order_release); } } guard { state };
        auto postNotice = [&state] (const juce::String& msg, bool warn)
        {
            const std::lock_guard<std::mutex> lk (state->noticeLock);
            state->pendingNotice    = msg;
            state->pendingWarns     = warn;
            state->hasPendingNotice = true;
        };
        auto st = xtc::updater::loadUpdateState (sig);
        if (st.latestVersion.empty() || ! xtc::ver::isNewerStable (st.latestVersion, LUCIDFIELD_VERSION_STR))
            return;
        const juce::String verLbl = "v" + juce::String::fromUTF8 (st.latestVersion.c_str());
        std::filesystem::path stageDir;
        std::error_code ec;
        const bool alreadyStaged = ! st.stagedDir.empty()
                                && std::filesystem::is_regular_file (std::filesystem::u8path (st.stagedDir) / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe", ec)
                                && ! ec;
        if (alreadyStaged)
        {
            stageDir = std::filesystem::u8path (st.stagedDir);
        }
        else
        {
            xtc::updater::ReleaseInfo info;
            if (! xtc::updater::isHex64 (st.zipSha256) || st.zipUrl.empty() || st.zipName.empty())
            {
                bool hasUpd = false; std::string chkErr;
                if (xtc::updater::checkLatestRelease (LUCIDFIELD_VERSION_STR, info, hasUpd, chkErr, &state->cancel) && hasUpd)
                {
                    st.latestVersion = info.normalizedVer;
                    st.zipName       = info.zipName;
                    st.zipUrl        = info.zipUrl;
                    st.zipSha256     = info.zipSha256;
                    st.lastCheckMs   = xtc::ht::nowEpochMs();
                    xtc::updater::saveUpdateState (sig, st);
                }
            }
            else
            {
                info.valid         = true;
                info.tagName       = "v" + st.latestVersion;
                info.normalizedVer = st.latestVersion;
                info.zipName       = st.zipName;
                info.zipUrl        = st.zipUrl;
                info.zipSha256     = st.zipSha256;
            }

            st.status = "downloading";
            st.progressPct = 0;
            xtc::updater::saveUpdateState (sig, st);
            postNotice (verLbl + K (" 다운로드 중... 0%"), false);

            std::string dlErr;
            const bool dlOk = xtc::updater::downloadAndStageRelease (
                info, stageDir,
                [&] (int pct)
                {
                    st.progressPct = pct;
                    xtc::updater::saveUpdateState (sig, st);
                    postNotice (verLbl + K (" 다운로드 중... ") + juce::String (pct) + "%", false);
                },
                &state->cancel, dlErr);
            if (! dlOk)
            {
                st.status   = "error";
                st.errorMsg = dlErr;
                xtc::updater::saveUpdateState (sig, st);
                if (! state->cancel.load (std::memory_order_acquire))
                    postNotice (juce::String::fromUTF8 (dlErr.c_str()), true);
                return;
            }
            st.stagedDir   = xtc::updater::utf8FromWide (stageDir.wstring());
            st.progressPct = 100;
            xtc::updater::saveUpdateState (sig, st);
        }

        if (state->cancel.load (std::memory_order_acquire))
            return;

        const auto topo = xtc::updater::detectInstallTopology (hostExe);
        if (topo.kind == xtc::updater::InstallKind::eqApoAdmin)
        {
            st.status = "ready_admin";
            xtc::updater::saveUpdateState (sig, st);
            if (! allowAdminPrompt)
            {
                postNotice (verLbl + K (" 업데이트가 준비되었어요. 프로필 메뉴에서 관리자 승인으로 설치할 수 있어요."), false);
                return;
            }
            if (xtc::updater::isEqualizerApoEditorRunning())
            {
                st.status = "waiting_editor_close";
                xtc::updater::saveUpdateState (sig, st);
                // Ensure tracker daemon is alive so the user can trigger UAC install from the tray once Editor.exe closes
                xtc::ht::HeadTrackSharedMap tmpShm;
                tmpShm.open (mapPath, false);
                xtc::ht::ensureTrackerProcessState (true, tmpShm, true, false);
                postNotice (verLbl + K (" 업데이트 준비 완료 — Equalizer APO 편집기를 닫은 뒤 트레이에서 설치해 주세요."), false);
                return;
            }
            if (liveTrackerPid != 0)
                xtc::updater::requestGracefulTrackerStop (sig);
            std::string err;
            if (xtc::updater::launchDetachedUpdater (stageDir, st.latestVersion, sig, liveTrackerPid, 0, {}, true, err))
                postNotice (K ("LucidField ") + verLbl + K ("으로 업데이트되었어요."), false);
            else
                postNotice (juce::String::fromUTF8 (err.c_str()), true);
            return;
        }

        if (topo.kind == xtc::updater::InstallKind::eqApoXt)
        {
            if (xtc::updater::isEqualizerApoEditorRunning() || xtc::updater::isMeasuringActive (sig))
            {
                st.status = "waiting_editor_close";
                xtc::updater::saveUpdateState (sig, st);
                // Ensure tracker daemon is running so it applies the staged update within 2 s of Editor.exe closing
                xtc::ht::HeadTrackSharedMap tmpShm;
                tmpShm.open (mapPath, false);
                xtc::ht::ensureTrackerProcessState (true, tmpShm, true, false);
                postNotice (verLbl + K (" 업데이트 준비 완료 — Equalizer APO 편집기를 닫는 즉시 자동 설치돼요."), false);
                return;
            }
            if (liveTrackerPid != 0)
                xtc::updater::requestGracefulTrackerStop (sig);
            const bool isStandaloneApp = topo.hasStandaloneExe && isStandaloneWrapper;
            const DWORD uiPid = isStandaloneApp ? GetCurrentProcessId() : 0;
            const std::string relaunch = isStandaloneApp ? topo.standaloneExePath : std::string();
            std::string err;
            if (xtc::updater::launchDetachedUpdater (stageDir, st.latestVersion, sig, liveTrackerPid, uiPid, relaunch, false, err))
            {
                if (isStandaloneApp)
                    juce::MessageManager::callAsync ([] { juce::JUCEApplicationBase::quit(); });
                else
                    postNotice (verLbl + K (" 업데이트를 적용하고 있어요..."), false);
            }
            else
                postNotice (juce::String::fromUTF8 (err.c_str()), true);
            return;
        }

        if (topo.kind == xtc::updater::InstallKind::standaloneOnly)
        {
            const bool isStandaloneApp = topo.hasStandaloneExe && isStandaloneWrapper;
            if (liveTrackerPid != 0)
                xtc::updater::requestGracefulTrackerStop (sig);
            std::string err;
            const DWORD uiPid = isStandaloneApp ? GetCurrentProcessId() : 0;
            const std::string relaunch = isStandaloneApp ? topo.standaloneExePath : std::string();
            if (xtc::updater::launchDetachedUpdater (stageDir, st.latestVersion, sig, liveTrackerPid, uiPid, relaunch, false, err))
            {
                if (isStandaloneApp)
                    juce::MessageManager::callAsync ([] { juce::JUCEApplicationBase::quit(); });
                else
                    postNotice (K ("LucidField ") + verLbl + K (" 업데이트 완료 — DAW에서 플러그인을 다시 불러오면 새 버전이 적용돼요."), false);
            }
            else
                postNotice (juce::String::fromUTF8 (err.c_str()), true);
            return;
        }

        postNotice (K ("자동 설치 경로를 찾지 못했어요. GitHub Releases에서 직접 설치해 주세요."), true);
    }).detach();
   #else
    (void) allowAdminPrompt;
   #endif
}

void ClearXtcEditor::pollUpdateState (bool trackerAlive)
{
   #if JUCE_WINDOWS
    {
        const std::lock_guard<std::mutex> lk (updateState->noticeLock);
        if (updateState->hasPendingNotice)
        {
            updateState->hasPendingNotice = false;
            tell (updateState->pendingNotice, updateState->pendingWarns);
        }
    }
    const int64_t nowMs = xtc::ht::nowEpochMs();
    if (lastUpdateStatePollMs != 0 && nowMs - lastUpdateStatePollMs < 2000)
        return;
    lastUpdateStatePollMs = nowMs;

    const std::string sig = ClearXtcProcessor::getSignalFolder().getFullPathName().toStdString();
    if (! reconciledUpdateState)
    {
        reconciledUpdateState = true;
        cachedUpdateState = xtc::updater::reconcileUpdateState (sig, LUCIDFIELD_VERSION_STR,
                                                                ! updateState->busy.load (std::memory_order_acquire));
    }
    else
    {
        cachedUpdateState = xtc::updater::loadUpdateState (sig);
    }

    if (! showedJustUpdatedNotice && ! cachedUpdateState.justUpdatedTo.empty()
        && xtc::ver::compare (cachedUpdateState.justUpdatedTo, LUCIDFIELD_VERSION_STR) == 0
        && helperText.isEmpty())
    {
        showedJustUpdatedNotice = true;
        const juce::String justVer = juce::String::fromUTF8 (cachedUpdateState.justUpdatedTo.c_str());
        cachedUpdateState.justUpdatedTo.clear();
        xtc::updater::saveUpdateState (sig, cachedUpdateState);
        tell (K ("LucidField v") + justVer + K ("으로 자동 업데이트되었어요."));
    }
    else if (! notifiedAvailableVersion
             && (cachedUpdateState.status == "available" || cachedUpdateState.status == "ready_admin" || cachedUpdateState.status == "waiting_editor_close")
             && ! cachedUpdateState.latestVersion.empty()
             && xtc::ver::isNewerStable (cachedUpdateState.latestVersion, LUCIDFIELD_VERSION_STR)
             && helperText.isEmpty())
    {
        if (cachedUpdateState.status == "available" && xtc::updater::isAutoUpdateEnabled (sig))
            ; // background auto-update will download shortly
        else
        {
            notifiedAvailableVersion = true;
            const juce::String vStr = "v" + juce::String::fromUTF8 (cachedUpdateState.latestVersion.c_str());
            if (cachedUpdateState.status == "ready_admin")
                tell (vStr + K (" 업데이트가 준비되었어요. 프로필 메뉴에서 관리자 승인으로 설치할 수 있어요."));
            else if (cachedUpdateState.status == "waiting_editor_close")
                tell (vStr + K (" 업데이트 준비 완료 — Equalizer APO 편집기를 닫으면 적용돼요."));
            else
                tell (K ("새 버전 ") + vStr + K ("이 나왔어요. 프로필 메뉴에서 업데이트할 수 있어요."));
        }
    }

    if (! startupUpdateCheckDone && ! xtc::updater::isNetworkUpdateDisabled())
    {
        startupUpdateCheckDone = true;
        if (! trackerAlive && (nowMs - cachedUpdateState.lastCheckMs >= xtc::updater::kCheckThrottleMs))
            startUpdateCheck (false);
    }
   #else
    (void) trackerAlive;
   #endif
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
    side.update (tel, fromEngine, compareOffState, control, pose, havePrec ? &prec : nullptr, compareOwnedByEditor);
    {
        const auto& seatSt = side.getSeatState();
        ResponseView::StageHudInput sh {};
        sh.tel              = tel;
        sh.fromEngine       = fromEngine;
        sh.compareIsOff     = compareOffState;
        sh.measureBypassed  = proc.isMeasureBypassed();
        sh.trackingOn       = side.isTrackingOn();
        sh.headSeen         = side.isHeadSeen();
        sh.seatOff          = seatSt.off;
        sh.xCm              = side.getDisplayedXCm();
        sh.yCm              = side.getDisplayedYCm();
        sh.zCm              = side.getDisplayedZCm();
        sh.yawDeg           = side.getDisplayedYawDeg();
        sh.seatOffsetXCm    = seatSt.xCm;
        sh.seatOffsetYCm    = seatSt.yCm;
        sh.seatOffsetZCm    = seatSt.zCm;
        sh.speakerHalfAngle = proc.getSpeakerHalfAngleDeg();
        view.updateStageHud (sh);
    }
    updateProfileTooltip (tel);
    const bool trackerDaemonAlive = (pose.heartbeatMs > 0 && (xtc::ht::nowEpochMs() - pose.heartbeatMs) < 2000 && pose.trackerPid != 0);
    pollUpdateState (trackerDaemonAlive);
    view.updateRoomEqPose (side.getDisplayedXCm(), side.getDisplayedYCm(), side.getDisplayedZCm(), side.isHeadTrackedLive());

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
        const auto mc = proc.getDualMicCal();
        uint64_t bHL = 0, bHR = 0;
        proc.getCurrentEarsMicCalHashes (bHL, bHR);
        view.setMicCalSummary (mc.mask(), mc.hashL(), mc.hashR(), proc.getCurrentEarsMicCalMask(), bHL, bHR);
        updateSwitches();
        syncProfileUi();
        resized();
    }
    else if (hasFileNow && ++profilePollTick >= 48)
    {
        profilePollTick = 0;
        syncProfileUi();
    }

    if (const int mcv = proc.getMicCalVersion(); mcv != lastMicCalVersion)
    {
        lastMicCalVersion = mcv;
        const auto mc = proc.getDualMicCal();
        uint64_t bHL = 0, bHR = 0;
        proc.getCurrentEarsMicCalHashes (bHL, bHR);
        view.setMicCalSummary (mc.mask(), mc.hashL(), mc.hashR(), proc.getCurrentEarsMicCalMask(), bHL, bHR);
        view.invalidateRoomViews();
    }

    const bool engineRests = (tel.flags & (xtc::bridge::kFlagEngineNotRunning | xtc::bridge::kFlagHostBypassed)) != 0;
    if (fromEngine && ! engineRests && tel.sampleRate >= 8000)
        proc.syncDisplaySampleRate ((double) tel.sampleRate);
    if (const int v = proc.getCurveVersion(); v != lastVersion)
    {
        lastVersion = v;
        const auto mc = proc.getDualMicCal();
        uint64_t bHL = 0, bHR = 0;
        proc.getCurrentEarsMicCalHashes (bHL, bHR);
        view.setMicCalSummary (mc.mask(), mc.hashL(), mc.hashR(), proc.getCurrentEarsMicCalMask(), bHL, bHR);
        view.setClosedLoopInfo (proc.getClosedLoopInfo());
        view.setCurves (proc.getCurves());
        view.setPoseAnchors (proc.getActivePoseAnchors());
    }
    if (const int vv = proc.getLiveVerifyVersion(); vv != lastVerifyVersion)
    {
        lastVerifyVersion = vv;
        view.setClosedLoopInfo (proc.getClosedLoopInfo());
        view.setLiveVerify (proc.getLiveVerifyRecord());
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
        juce::Graphics::ScopedSaveState clipSt (g);
        g.reduceClipRegion (noticeArea.expanded (18, 0).withY (4).withHeight (2 * kHeader - 8));
        const auto l = ui::lines (ui::font (12.5f), 12.5f, ui::ink(), noticeText, (float) noticeArea.getWidth(), 1.35f);
        const float maxH = (float) (2 * kHeader - 10);
        const float drawH = juce::jmin (l.getHeight(), maxH);
        const float top = juce::jmax (5.0f, (float) kHeader - 0.5f * drawH);
        l.draw (g, noticeArea.toFloat().withY (top).withHeight (drawH + 2.0f));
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
    profileButton.setVisible  (! measuring && ! prompting);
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
        {
            x = ui::placeWords (auditionButton, x - 26, kHeader, true);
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
    const int trackX = juce::jmax (compareSwitch.getRight() + 18, kEdge + view.columnWidth());
    trackingSwitch.setBounds (trackX, middle - 14, trackingSwitch.idealWidth(), 28);
    output->setBounds (w - kEdge - 196 + 9, middle - 15, 196, 30);

    measurePanel.setBounds (0, 2 * kHeader, w, h - 2 * kHeader);
    for (juce::Component* c : { (juce::Component*) &view, (juce::Component*) &side, (juce::Component*) &compareSwitch, (juce::Component*) &trackingSwitch, (juce::Component*) output.get() })
        c->setVisible (! measuring);
}
