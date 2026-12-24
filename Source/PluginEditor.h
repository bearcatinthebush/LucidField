#pragma once

#include <juce_audio_utils/juce_audio_utils.h>
#include "PluginProcessor.h"
#include "MeasurePanel.h"
#include "EarAimPanel.h"
#include "MeasureAudio.h"
#include "Look.h"
#include "CameraView.h"

#include <atomic>
#include <mutex>
#include <thread>

// Left main card: acoustic prediction graph with two clean tabs:
//   0 = 분리도 예측 (plain stereo vs active XTC + 3-band dB summary chips)
//   1 = 스피커 필터 (left/right side-channel filter gains + envelope guides + 0 dB centre reference)
class ResponseView : public juce::Component
{
public:
    ResponseView();
    void setCurves (ClearXtcProcessor::Curves c);
    void setHasFile (bool b);
    int getTab() const { return tab; }
    void setTab (int t);
    void applyTheme();
    void paint (juce::Graphics&) override;
    void resized() override;

private:
    ClearXtcProcessor::Curves curves;
    int tab = 0;   // 0 = separation, 1 = speaker filter gains
    bool hasFile = false, detail = false;
    float bandLowDb = 0.0f, bandMidDb = 0.0f, bandHighDb = 0.0f;
    juce::TextButton tabSepButton, tabFilterButton, detailButton;

    void updateBandSummaries();

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (ResponseView)
};

// Right card: dual-tab live engine telemetry & 120 Hz optical head-tracking control/radar/camera view:
//   0 = 신호 모니터 (4 live audio meters directly from audiodg.exe + diagnostic summary)
//   1 = 헤드트래킹  (Top-down Sweet-Spot Radar / Live Camera View + camera selector + distance + zero-point)
class EngineMonitorCard : public juce::Component
{
public:
    explicit EngineMonitorCard (ClearXtcProcessor& processor);
    void update (const xtc::bridge::EngineTelemetry& t, bool externalEngine, bool localCompareOff,
                 const xtc::ht::ControlBlock& htCtrl, const xtc::ht::PoseBlock& htPose);
    int  getTab() const noexcept { return tab; }
    void setTab (int t);
    bool isShowingCameraPreview() const noexcept { return tab == 1 && showCameraFeed; }
    void setShowCameraPreview (bool showCam);
    void stopAim();                                  // ends [귀로 영점 맞추기] if it is running
    bool isZeroOffSeat() const noexcept { return seat.off; }   // the webcam zero was pressed away from the measured seat
    // [영점] takes the pose 3 s after the click. At the click itself the listener looks at this window and reaches for the
    // mouse: on 2026-12-23 that put the zero 4 cm beside the listening pose, with the head turned by more than 26 deg.
    // Without a face in the picture at that moment there is no zero, and the card says so.
    void startZeroCountdown (bool thisIsTheMeasuredSeat = false);   // clicked again while it runs: cancelled
    int  zeroCountdown() const noexcept;                            // whole seconds left, 0 = not running
    bool zeroFailed() const noexcept { return zeroFailedAtMs > 0.0 && juce::Time::getMillisecondCounterHiRes() - zeroFailedAtMs < 5000.0; }
    bool needsNewZero() const noexcept { return zeroOutOfReach; }   // the webcam was moved: the zero does not fit what it sees
    int  zeroLook() const noexcept { return zeroCountdown() + (seat.off ? 16 : 0) + (zeroOutOfReach ? 32 : 0) + (zeroFailed() ? 64 : 0); }
    EarAimPanel& getAimPanel() noexcept { return aimPanel; }
    std::function<juce::String()> beforeAim;         // makes room for the probe sound, returns the output device
    void applyTheme();
    void paint (juce::Graphics&) override;
    void resized() override;

private:
    void syncCameraList (const xtc::ht::ControlBlock& htCtrl, const xtc::ht::PoseBlock& htPose);
    void updateChildVisibility();
    void updateSeatButtons();
    void drawMonitorTab (juce::Graphics& g, juce::Rectangle<float> r);
    void drawHeadTrackTab (juce::Graphics& g, juce::Rectangle<float> r);

    ClearXtcProcessor& proc;
    int  tab = 0;   // 0 = live signal monitor, 1 = head tracking
    bool showCameraFeed = false;

    juce::TextButton tabMonitorButton, tabTrackButton;
    juce::TextButton stageModeButton;         // [카메라 화면] / [레이더 보기]
    juce::ComboBox   cameraCombo;
    juce::TextButton distMinusButton { juce::String::fromUTF8 ("\xe2\x88\x92") }, distPlusButton { "+" };
    juce::TextButton mirrorButton;
    juce::TextButton recenterBigButton;
    juce::TextButton aimButton;               // [귀로 영점 맞추기]
    EarAimPanel aimPanel;

    juce::Rectangle<int> stageArea, camRowArea, distBoxArea, distRowArea, actionRowArea;

    xtc::bridge::EngineTelemetry tel {};
    xtc::ht::ControlBlock ctrl {};
    xtc::ht::PoseBlock pose {};
    ClearXtcProcessor::SeatZeroState seat;    // webcam zero against the seat where the ears were measured
    double zeroAtMs = 0.0;                    // when the zero will be taken (getMillisecondCounterHiRes), 0 = no countdown
    double zeroFailedAtMs = 0.0;              // when a zero could not be taken because no face was seen
    bool zeroIsSeat = false;
    bool zeroOutOfReach = false;
    int  zeroShown = 0;                       // what the buttons show (zeroLook)
    bool fromEngine = false;
    bool compareOffUi = false;
    float smoothMid = -96.0f, smoothSide = -96.0f, smoothDelta = -96.0f, smoothGr = 0.0f;
    float smoothXCm = 0.0f, smoothZCm = 0.0f, smoothYawDeg = 0.0f, smoothUpCm = 0.0f;
    static constexpr float kRadarNearCm = 25.0f, kRadarWideCm = 60.0f;
    float radarCm = kRadarNearCm;       // how far the radar reaches; wide while the listener is farther from the zero
    bool  radarWide = false;
    int   lastFaceCut = 0;                  // where the picture cut the face when it was last seen (xtc::ht::faceCutAt)

    ui::CameraView cameraView;
    juce::StringArray knownCameraItems;
    juce::StringArray localProbedCameras;
    int64_t lastLocalCamProbeMs = 0;
    bool updatingCombo = false;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (EngineMonitorCard)
};

// Direct numeric stepper field (click to type, -/+ buttons with auto-repeat, or mouse wheel)
class NumberField : public juce::Component
{
public:
    NumberField (juce::RangedAudioParameter& p, juce::String unitText, int decimals, float buttonStep);
    void applyTheme();
    void paint (juce::Graphics&) override;
    void resized() override;
    void mouseWheelMove (const juce::MouseEvent&, const juce::MouseWheelDetails&) override;

private:
    void show (float v);
    void set (float v);
    float current() const { return param.convertFrom0to1 (param.getValue()); }

    juce::RangedAudioParameter& param;
    juce::String unit;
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
    EngineMonitorCard& getMonitorCard() noexcept { return monitorCard; }
    void refreshUiNow() { timerCallback(); }

private:
    void timerCallback() override;
    void applyTheme();
    static juce::File getThemeFile();
    static bool loadSavedDarkTheme();
    void updateEngineSpec (int positions, int sittings, int taps, double sr);
    void updateOverlayVisibility();
    void setCompareOff (bool off);
    void renewCompareFlag();
    void updateCompareButton();
    void updateHeadTrackButtons();

    void toggleAudition();
    void runLoopbackVerify();
    void stopAudioHelperThread();
    juce::String targetOutputDevice() const;

    ui::LightLook look;
    ClearXtcProcessor& proc;
    ResponseView view;
    EngineMonitorCard monitorCard;
    std::unique_ptr<NumberField> output;
    juce::Label engineSpecLabel;

    ui::ThemeSegButton lightThemeButton { false };   // [라이트]
    ui::ThemeSegButton darkThemeButton  { true };    // [다크]
    juce::TextButton checkOutButton;                 // [출력 점검]
    juce::TextButton auditionButton;                 // [좌·우 체감음]
    juce::TextButton measureButton;                  // [귀 측정]
    juce::TextButton bannerCloseButton;              // dismisses verification banner
    juce::TextButton compareButton;                  // [XTC 켜짐 / 꺼짐]
    juce::TextButton trackToggleButton;              // [트래킹 켬 / 끔]
    juce::TextButton trackZeroButton;                // [영점]

    bool compareOffState = false;
    bool engineFollowed = false;
    bool htEnabledUi = false;
    bool htLockedUi = false;
    int  zeroShown = 0;                              // what [영점] shows (EngineMonitorCard::zeroLook)
    juce::int64 compareFlagWritten = 0, lastStatusRead = 0, compareSwitchedAt = 0;

    MeasurePanel measurePanel;

    // Background worker for user-clicked [좌·우 체감음] or [출력 점검] (never runs automatically)
    enum class HelperTask { none, audition, verify };
    std::thread helperThread;
    std::atomic<bool> helperCancel { false }, helperDone { false };
    std::atomic<int> auditionPhase { -1 };   // 0 L, 1 C, 2 R
    HelperTask activeHelper = HelperTask::none;
    std::mutex bannerLock;
    juce::String bannerText, pendingBannerText;
    ui::Tone bannerTone = ui::Tone::accent, pendingBannerTone = ui::Tone::accent;
    bool showBanner = false;

    juce::String status, info;
    ui::Tone statusTone = ui::Tone::good;
    juce::Rectangle<int> topArea, bannerArea, dockCardArea, xtcArea, trackArea, engineArea, engineBoxArea, outputArea;

    int lastVersion = -1, lastMyEars = -1, lastSpecPos = -1, lastSittings = -1, lastTaps = -1, lastSpecSr = -1;
    double sampleRate = 0.0;
    bool perEar = false;
    bool hasFileNow = true;
    bool engineInactiveNow = false;
    bool measuringNow = false;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (ClearXtcEditor)
};
