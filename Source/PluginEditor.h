#pragma once

#include <juce_audio_utils/juce_audio_utils.h>
#include "PluginProcessor.h"
#include "MeasurePanel.h"
#include "EarAimPanel.h"
#include "MeasureAudio.h"
#include "Look.h"
#include "CameraView.h"
#include "ListeningHabits.h"
#include "AppUpdater.h"

#include <atomic>
#include <mutex>
#include <thread>

// Left column: top separation KPIs + live soundstage HUD (tab 0), side filters (tab 1), or Room Diagnosis / Room Curve (tab 2)
class ResponseView : public juce::Component, public juce::TooltipClient
{
public:
    struct StageHudInput
    {
        xtc::bridge::EngineTelemetry tel {};
        bool  fromEngine       = false;
        bool  compareIsOff     = false;
        bool  measureBypassed  = false;
        bool  trackingOn       = false;
        bool  headSeen         = false;
        bool  seatOff          = false;
        float xCm              = 0.0f;
        float yCm              = 0.0f;
        float zCm              = 0.0f;
        float yawDeg           = 0.0f;
        float seatOffsetXCm    = 0.0f;
        float seatOffsetYCm    = 0.0f;
        float seatOffsetZCm    = 0.0f;
        float speakerHalfAngle = 30.0f;
    };

    ResponseView();
    void setCurves (ClearXtcProcessor::Curves c);
    void setLiveVerify (const ClearXtcProcessor::LiveVerifyRecord& rec);
    void setClosedLoopInfo (const ClearXtcProcessor::ClosedLoopInfo& info);
    void setPoseAnchors (std::vector<ClearXtcProcessor::PoseAnchorPoint> anchors);
    bool  isShowingMeasuredSep() const noexcept { return liveVerify.valid; }
    float getDisplayedBandSep (int b) const noexcept { return (b >= 0 && b < 3) ? -band[b] : 0.0f; }
    float getLiveFrontBandSep (int b) const noexcept { return (b >= 0 && b < 3) ? -curveOnSep[b] : 0.0f; }
    void  computeLiveBandSepForTest (float outSep[3], float outOff[3], bool& outActiveXtc) const noexcept
    {
        computeLiveBandSep (outSep, outOff, outActiveXtc);
    }
    void setHasFile (bool b);
    int  getTab() const { return tab; }
    void setTab (int t);                       // 0 = 분리도 (실시간 음장), 1 = 필터, 2 = 방 진단
    int  columnWidth() const { return column; }   // from one number to the next; the switches below stand in the same columns
    int  getRoomSimMask() const noexcept { return roomSimMask; }
    void setRoomSimMask (int mask);
    int  getRoomSubView() const noexcept { return roomSubView; }
    void setRoomSubView (int sub);             // 0 = 반사 ETC, 1 = 룸 커브
    int  getRoomCurveMode() const noexcept { return roomCurveMode; }
    bool isRoomCurveWide() const noexcept  { return roomCurveWide; }
    void setRoomCurve (int mode, bool wide);   // 0 = 합산, 1 = L·R, 2 = L−R; 25-600 Hz or 20 Hz-16 kHz
    bool isComparingRooms() const noexcept { return roomCompare && roomBefore.valid && roomNow.valid; }
    void setRoomCompare (bool on);             // the room before a change behind the room now
    void roomBaselineChanged();                // saved or cleared: read it anew
    juce::String roomSummaryText (juce::Time day);      // the diagnosis in words, for the clipboard
    const xtc::roomeq::FullRangeRoomCurve& getFullRoomCurve();
    void setMicCalSummary (uint32_t activeMask, uint64_t activeHashL, uint64_t activeHashR,
                           uint32_t bakedMask,  uint64_t bakedHashL,  uint64_t bakedHashR);
    void invalidateRoomViews();
    void updateRoomEqPose (float xCm, float yCm, float zCm, bool trackingLocked);
    void updateStageHud (const StageHudInput& in);
    const xtc::roomeq::CurveSnapshot& getRoomEqSnapshot() const noexcept { return roomEqSnap; }
    const xtc::xray::Report& getRoomReport() const noexcept { return roomReport; }
    std::function<void()> onMeasure;           // without an ear file: opens the measurement
    std::function<xtc::xray::Report()> onNeedRoomXRay;                  // lazily computes Room Acoustic X-Ray on tab 2
    std::function<std::vector<xtc::RoomEqPoseMap>()> onNeedRoomEqMaps;  // lazily loads XTCE 3D room maps for live curve preview
    std::function<bool(std::array<float, xtc::kRoomEqBins>&)> onNeedRoomEqTarget; // lazily loads preserved smooth reference curve
    std::function<xtc::roomeq::FullRangeRoomCurve()> onNeedFullRoomCurve;         // 20 Hz-20 kHz, left and right apart
    std::function<bool()> onHasRoomBaseline;                                      // is there anything to compare with
    std::function<xtc::xray::RoomBaselineSnapshot()> onNeedRoomBefore, onNeedRoomNow;
    std::function<void (juce::Component&)> onRoomMenu;                            // [저장]: opens the list below that button

    void paint (juce::Graphics&) override;
    void resized() override;
    void mouseMove (const juce::MouseEvent&) override;
    void mouseExit (const juce::MouseEvent&) override;
    juce::String getTooltip() override;
    juce::String tooltipAt (juce::Point<int> at);      // what resting there tells

private:
    struct Line { juce::String name; const std::vector<float>* v; juce::Colour colour; float width; bool dashed; };
    std::vector<Line> linesShown() const;
    juce::Rectangle<float> plotArea() const;
    juce::Rectangle<float> etcArea() const;
    juce::Rectangle<float> roomEqPlotArea() const;
    juce::Rectangle<float> reflectionRow (int i) const;      // one of the lines under "주요 반사"
    juce::String reflectionTooltip (const xtc::xray::Reflection& rf) const;
    void refreshRoomXRay (bool force = false);
    void refreshRoomEqSnapshot();
    void dropRoomData();                                     // to be asked for again
    void loadRoomExtras();                                   // what the chosen view needs besides the report
    void updateRoomButtons();

    // The three numbers above 방 진단, and how they differ from the room they are compared with
    struct RoomKpi
    {
        juce::StringArray names;                // from the longest to the shortest
        juce::String value, unit, change, was;  // change: "(+0.6)", was: "+4.0"; empty without a comparison
        int  better = 0;                        // the change: 1 for the better, -1 for the worse
        bool warn   = false;
    };
    std::array<RoomKpi, 3> roomKpis() const;
    void paintRoomKpis (juce::Graphics&, const std::array<RoomKpi, 3>&) const;
    juce::String beforeWord() const { return juce::String::fromUTF8 (roomBefore.fromHistory ? "이전" : "기준"); }

    // The curves of 룸 커브, from the back to the front, all over the same frequencies
    enum class Stroke { solid, dotted, dashed };
    struct RoomLine
    {
        juce::String name, shortName;           // empty: not named above the plot
        juce::Colour colour, second;            // second: the other colour of a pair that has one name
        float  px = 2.0f;
        Stroke stroke = Stroke::solid;
        std::vector<float> db;
    };
    std::vector<float> roomFrequencies() const;
    std::vector<RoomLine> roomLines() const;
    bool showsFullCurve() const noexcept { return fullCurve.valid && (roomCurveMode != 0 || roomCurveWide); }
    juce::String roomCurveReadout (int i) const;
    juce::StringArray roomCurveNotes() const;                // the line under the plot, in parts
    void paintRoomLegend (juce::Graphics&, const std::vector<RoomLine>&, float x, float right) const;
    void rebuildDisplayedBands();
    void computeLiveBandSep (float outSep[3], float outOff[3], bool& outActiveXtc, float* outCoreGain = nullptr) const noexcept;
    void paintStageHud (juce::Graphics&);
    void paintRoomXRay (juce::Graphics&);
    void paintRoomEqView (juce::Graphics&);
    void fitRange();                           // tall enough for the curves shown
    float xOf (float hz) const;
    float yOf (float db) const;

    ClearXtcProcessor::Curves curves;
    ClearXtcProcessor::LiveVerifyRecord liveVerify {};
    ClearXtcProcessor::ClosedLoopInfo   clInfo {};
    std::vector<float> limitHigh, limitLow;    // what the filter may do at most, over curves.f
    float predBand[3] = {}, band[3] = {}, topDb = 15.0f, bottomDb = -15.0f;
    int  tab = 0, column = 132, pointed = -1;  // pointed: frequency index (tab 1) or ETC/RoomEQ bin (tab 2)
    bool hasFile = false;
    // Live soundstage HUD state (rendered inside tab 0 below the 3 separation numbers)
    StageHudInput stageIn {};
    float midDb = -96.0f, sideDb = -96.0f;
    float hudBandDb[3]    = { -96.0f, -96.0f, -96.0f };
    float hudBandPan[3]   = { 0.0f, 0.0f, 0.0f };
    float hudBandWidth[3] = { 0.0f, 0.0f, 0.0f };
    float hudBandCorr[3]  = { 1.0f, 1.0f, 1.0f };
    float hudStageArc[9]  = {};
    float curveOnSep[3]   = { 10.0f, 14.0f, 6.0f };    // Front XTC-ON separation (positive dB, matches band[0..2]) for 125-400 / 400-1.6k / 1.6-3.5k
    float curveOffSep[3]  = { 1.2f, 3.2f, 4.2f };      // Front XTC-OFF natural separation (positive dB) for 125-400 / 400-1.6k / 1.6-3.5k
    float curveCoreOnSep  = 16.0f;                     // Front XTC-ON core 250-1000 Hz separation (liveVerify.core100 priority)
    float curveCoreOffSep = 2.8f;                      // Front XTC-OFF natural 250-1000 Hz separation
    bool  hasCurveSep     = false;
    std::vector<ClearXtcProcessor::PoseAnchorPoint> poseAnchors;
    juce::String stageDrawn;
    xtc::xray::Report roomReport;
    xtc::roomeq::PreviewModel roomEqPreview;
    xtc::roomeq::CurveSnapshot roomEqSnap;
    int  roomSimMask = 0;                      // bit 0=side absorb, 1=ceiling/desk, 2=seat center
    int  roomSubView = 0;                      // 0=반사 ETC, 1=룸 커브
    uint32_t micCalActiveMask = 0, micCalBakedMask = 0;
    uint64_t micCalActiveHashL = 0, micCalActiveHashR = 0;
    uint64_t micCalBakedHashL  = 0, micCalBakedHashR  = 0;
    float livePoseXCm = 0.0f, livePoseYCm = 0.0f, livePoseZCm = 0.0f;
    bool  livePoseLocked = false;
    juce::TextButton separationTab, filterTab, roomTab, measureButton;
    juce::TextButton etcSubTab, eqSubTab;
    juce::TextButton simButtons[3];

    // Bare words with a mark: a ring in front that is filled while it is on, or an arrow behind that opens a list
    class MarkedWord : public juce::TextButton
    {
    public:
        enum class Mark { ring, arrow };
        MarkedWord (const juce::String& text, Mark m) : juce::TextButton (text), mark (m) {}
        int  place (int right, int middleY);    // right end of words and mark; returns their left end
        void paintButton (juce::Graphics&, bool over, bool down) override;
    private:
        Mark mark;
    };
    MarkedWord compareButton { juce::String::fromUTF8 ("비교"), MarkedWord::Mark::ring },
               saveButton    { juce::String::fromUTF8 ("저장"), MarkedWord::Mark::arrow };
    juce::TextButton curveButtons[4];          // 합산, L·R, L−R, 16k
    int  roomCurveMode = 0;
    bool roomCurveWide = false, roomCompare = false, hasRoomBaseline = false;
    xtc::roomeq::FullRangeRoomCurve fullCurve;
    xtc::xray::RoomBaselineSnapshot roomBefore, roomNow;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (ResponseView)
};

// Right column, one of two: where the head is (opens here) and webcam picture & settings
class SidePanel : public juce::Component, public juce::TooltipClient
{
public:
    enum class Tab { position, camera };
    explicit SidePanel (ClearXtcProcessor& processor);

    void update (const xtc::bridge::EngineTelemetry& t, bool externalEngine, bool localCompareOff,
                 const xtc::ht::ControlBlock& htCtrl, const xtc::ht::PoseBlock& htPose,
                 const xtc::ht::PosePrecisionBlock* htPrec = nullptr, bool editorOwnsCompareOff = true);
    Tab  getTab() const noexcept { return tab; }
    bool showsPicture() const noexcept { return cameraRuns(); }     // of the webcam
    float getDisplayedZCm() const noexcept { return zCm; }
    void setTab (Tab t);

    // [여기를 영점으로] takes the pose 3 s after the click. At the click itself the listener looks at this window and reaches for
    // the mouse: on 2026-12-23 that put the zero 4 cm beside the listening pose, with the head turned by more than 26 deg.
    // Without a face in the picture at that moment there is no zero, and the panel says so.
    void startZeroCountdown (bool thisIsTheMeasuredSeat = false);   // clicked again while it runs: cancelled
    int  zeroCountdown() const noexcept;                            // whole seconds left, 0 = not running
    bool zeroFailed() const noexcept { return zeroFailedAtMs > 0.0 && juce::Time::getMillisecondCounterHiRes() - zeroFailedAtMs < 5000.0; }
    bool zeroTaken() const noexcept  { return zeroTakenAtMs > 0.0 && juce::Time::getMillisecondCounterHiRes() - zeroTakenAtMs < 6000.0; }
    void forgetZeroMessage() noexcept { zeroTakenAtMs = 0.0; }
    bool webcamTurned() const noexcept { return webcamTurnedAtMs > 0.0 && juce::Time::getMillisecondCounterHiRes() - webcamTurnedAtMs < 8000.0; }

    // For the switch below: "추적 중", "얼굴 찾는 중", ... trouble: something is to be done about it
    juce::String trackingState (bool& trouble) const;
    // To be known on every tab: the engine cannot do its work. Empty while all is well
    juce::String engineTrouble() const;

    void stopAim();                                                 // ends [귀로 맞추기] if it is running
    EarAimPanel& getAimPanel() noexcept { return aimPanel; }
    std::function<juce::String()> beforeAim;                        // makes room for the probe sound, returns the output device
    float getDisplayedXCm() const noexcept { return xCm; }
    float getDisplayedYCm() const noexcept { return upCm; }
    float getDisplayedYawDeg() const noexcept { return yawDeg; }
    bool  isTrackingOn() const noexcept { return trackingOn; }
    bool  isHeadSeen() const noexcept { return headSeen; }
    bool  isHeadTrackedLive() const noexcept { return trackingOn && headSeen; }
    const ClearXtcProcessor::SeatZeroState& getSeatState() const noexcept { return seat; }

    void paint (juce::Graphics&) override;
    void resized() override;
    juce::String getTooltip() override;
    juce::String tooltipAt (juce::Point<int> at);      // what resting there tells

private:
    struct Message { juce::String text, more; bool warn = false; };
    enum class Engine { working, waiting, idle, switchedOff, fileError, noEars, measuring, compareOff, candidate };
    Engine  engineState() const;
    Message positionMessage() const;                                // empty while the head is followed and the zero is right
    void syncCameraList();
    void updateChildren();
    void startAim();
    bool cameraRuns() const noexcept;
    void paintPosition (juce::Graphics&);
    void paintCamera (juce::Graphics&);
    void paintMessage (juce::Graphics&, const Message&, float baseline);

    ClearXtcProcessor& proc;
    Tab tab = Tab::position;
    juce::TextButton tabs[2];
    juce::TextButton zeroButton, aimButton;
    juce::ComboBox   cameraCombo;
    ui::Switch       mirrorSwitch { juce::String::fromUTF8 ("좌우 반전"), false };
    EarAimPanel      aimPanel;
    int left = 0, right = 0, bottom = 0;                            // of what is drawn; the panel itself is a little larger
    float rowTop = 0.0f, rowHeight = 0.0f;
    juce::Rectangle<float> pictureArea;

    xtc::bridge::EngineTelemetry tel {};
    xtc::ht::ControlBlock ctrl {};
    xtc::ht::PoseBlock pose {};
    ClearXtcProcessor::SeatZeroState seat;                          // webcam zero against the seat where the ears were measured
    double zeroAtMs = 0.0;                                          // when the zero will be taken (getMillisecondCounterHiRes), 0 = no countdown
    double zeroFailedAtMs = 0.0;                                    // when a zero could not be taken because no face was seen
    double zeroAskedAtMs = 0.0, zeroTakenAtMs = 0.0;                // when the tracker was asked for a zero (0: it has answered), when it had one
    double webcamTurnedAtMs = 0.0;                                  // when the tracker moved the zero because the webcam points elsewhere
    bool   zeroIsSeat = false;
    bool   zeroMissing = false;                                     // this profile has no calibrated webcam zero yet
    bool   zeroOutOfReach = false;                                  // the webcam was moved: the zero does not fit what it sees
    bool   fromEngine = false, compareIsOff = false, compareOwnedByEd = true, trackingOn = false, headSeen = false, trackerAlive = false;
    xtc::habits::ListeningHabits habits {};
    int64_t lastHabitsReadMs = 0;
    float  xCm = 0.0f, zCm = 0.0f, yawDeg = 0.0f, upCm = 0.0f;
    static constexpr float kNearCm = 25.0f, kWideCm = 60.0f;
    float  radarCm = kNearCm;                                       // how far the picture from above reaches; wide while the listener is farther away
    bool   radarWide = false;
    int    lastFaceCut = 0;                                         // where the picture cut the face when it was last seen (xtc::ht::faceCutAt)
    juce::String drawn;                                             // all that the last picture showed: no new one while nothing changes

    ui::CameraView cameraView;
    juce::StringArray cameras, probedCameras;
    int64_t lastProbeMs = 0;
    bool fillingCombo = false;
    float spkTipTop = 40.0f, spkTipBottom = 92.0f, habitsTipY = 0.0f;
    struct CameraProbeState
    {
        std::atomic<bool> busy { false };
        std::mutex mtx;
        juce::StringArray names;
    };
    std::shared_ptr<CameraProbeState> camProbe = std::make_shared<CameraProbeState>();

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (SidePanel)
};

// A value to type, to step with − and + (held: repeated) or to turn with the mouse wheel
class NumberField : public juce::Component
{
public:
    NumberField (juce::RangedAudioParameter& p, juce::String nameText, juce::String unitText, int decimals, float buttonStep);
    void applyTheme();
    void paint (juce::Graphics&) override;
    void resized() override;
    void mouseWheelMove (const juce::MouseEvent&, const juce::MouseWheelDetails&) override;

private:
    void show (float v);
    void set (float v);
    float current() const { return param.convertFrom0to1 (param.getValue()); }

    juce::RangedAudioParameter& param;
    juce::String name, unit;
    int decimals;
    float step;
    juce::Label box;
    juce::TextButton minus { juce::String::fromUTF8 ("\xe2\x88\x92") }, plus { "+" };
    std::unique_ptr<juce::ParameterAttachment> attachment;
};

class ClearXtcEditor : public juce::AudioProcessorEditor, private juce::Timer
{
public:
    explicit ClearXtcEditor (ClearXtcProcessor&);
    ~ClearXtcEditor() override;

    void paint (juce::Graphics&) override;
    void resized() override;
    bool isDarkTheme() const noexcept { return ui::isDark(); }
    void setDarkTheme (bool dark, bool persist = true);
    ResponseView& getResponseView() noexcept { return view; }
    // Writes <name>_L, <name>_R and <name>_Avg beside the file chosen; with a number if one of them is there already
    static bool writeRoomCurves (const xtc::roomeq::FullRangeRoomCurve& curve, const juce::File& chosen, juce::String& writtenAs);
    void chosenFromRoomMenu (int choice);      // of [저장]: 1 keep as the baseline, 2 forget it, 3 copy the summary, 4 export
    SidePanel& getSidePanel() noexcept { return side; }
    juce::Rectangle<int> getProfileButtonBounds() const noexcept { return profileButton.getBounds(); }
    juce::String getDisplayedProfileName() const { return profileButton.getButtonText(); }
    juce::String getProfileTooltip() { return profileButton.getTooltip(); }
    void refreshUiNow() { timerCallback(); }
    void showNotice (const juce::String& text, bool warn);      // for a picture of it

private:
    void timerCallback() override;
    void applyTheme();
    static juce::File getThemeFile();
    static bool loadSavedDarkTheme();
    static juce::Point<int> savedSize();                        // of the window, as it was left the last time
    void showMeasurement (bool open);
    void setCompareOff (bool off);
    void renewCompareFlag();
    void updateSwitches();

    void toggleAudition();
    void stopHelper();
    void tell (const juce::String& text, bool warn = false);    // the line in the header; empty: nothing to say
    void updateNotice();
    void syncProfileUi();
    void updateProfileTooltip (const xtc::bridge::EngineTelemetry& tel);
    void openProfileMenu();
    void chooseMicCalFile (bool isRight);
    void openRoomMenu (juce::Component& below);
    void exportRoomCurves();
    void beginProfilePrompt (int mode, const juce::String& initial = {});
    void commitProfilePrompt();
    void cancelProfilePrompt();
    void stopUpdateWorker();
    void startUpdateCheck (bool manual);
    void startUpdateInstall (bool allowAdminPrompt);
    void pollUpdateState (bool trackerAlive);

    ui::StudioLook look;
    juce::TooltipWindow tooltips { this, 600 };
    ClearXtcProcessor& proc;
    ResponseView view;
    SidePanel side;
    std::unique_ptr<NumberField> output;

    ui::ProfileButton profileButton;                            // listener profile switcher in header
    juce::TextEditor  profileEdit;
    juce::TextButton  profileConfirmButton, profileCancelButton;
    int profilePromptMode = 0;                                  // 0=none, 1=duplicate, 2=rename, 3=confirmDelete
    int profilePollTick = 0;
    std::string profilePromptTargetId;
    juce::String profilePromptLabel, lastProfileLabel, lastProfileTooltip;

    juce::TextButton auditionButton, measureButton;             // [입체 체감음], [귀 측정] or [닫기]
    ui::ThemeButton  themeButton;
    ui::CloseButton  noticeCloseButton;
    ui::Switch compareSwitch  { "XTC" };
    ui::Switch trackingSwitch { juce::String::fromUTF8 ("헤드트래킹") };

    bool compareOffState = false, compareOwnedByEditor = false;
    bool trackingShown = false, trackingTrouble = false;
    juce::String trackingText;
    juce::int64 compareFlagWritten = 0, compareSwitchedAt = 0, trackingSwitchedAt = 0;
    juce::Point<int> sizeAtStart;
    int themeShown = 0;                                         // ui::themeVersion() of what this window shows

    MeasurePanel measurePanel;

    // Works for [입체 체감음], only ever after a click
    enum class HelperTask { none, audition };
    std::thread helperThread;
    std::atomic<bool> helperCancel { false }, helperDone { false };
    std::atomic<int> auditionPhase { -1 };                      // 0 left, 1 centre, 2 right, 3..5 360-deg binaural orbit
    HelperTask activeHelper = HelperTask::none;
    std::mutex resultLock;
    juce::String helperResult;                                  // what the thread has to say at its end
    bool helperResultWarns = false;

    // Non-blocking detached background updater (0 ms UI thread blocking on close; syncs via LucidField-update-state.txt)
    struct UpdateWorkerState
    {
        std::atomic<bool> cancel { false };
        std::atomic<bool> busy   { false };
        std::mutex        noticeLock;
        juce::String      pendingNotice;
        bool              pendingWarns = false;
        bool              hasPendingNotice = false;
        bool              hasPendingInstall = false;
        bool              pendingInstallManual = false;

        void notify (const juce::String& text, bool warns)          // from the worker; pollUpdateState shows it
        {
            const std::lock_guard<std::mutex> l (noticeLock);
            pendingNotice    = text;
            pendingWarns     = warns;
            hasPendingNotice = true;
        }
        void requestInstall (bool allowAdmin)                       // polled on UI timer (never callAsync from detached DLL thread)
        {
            const std::lock_guard<std::mutex> l (noticeLock);
            hasPendingInstall    = true;
            pendingInstallManual = allowAdmin;
        }
    };
    std::shared_ptr<UpdateWorkerState> updateState = std::make_shared<UpdateWorkerState>();
    bool reconciledUpdateState = false;
    bool startupUpdateCheckDone = false, notifiedAvailableVersion = false, showedJustUpdatedNotice = false;
    int64_t lastUpdateStatePollMs = 0;
    xtc::updater::UpdateState cachedUpdateState {};

    juce::String helperText, noticeText;                        // from the buttons above; what the header shows
    bool helperWarns = false, noticeWarns = false;
    juce::Rectangle<int> noticeArea;

    int lastVersion = -1, lastVerifyVersion = -1, lastMyEars = -1, lastMicCalVersion = -1;
    bool hasFileNow = true;
    std::unique_ptr<juce::FileChooser> micCalChooser, roomCurveChooser;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (ClearXtcEditor)
};
