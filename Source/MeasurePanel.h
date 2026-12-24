#pragma once

#include <juce_gui_basics/juce_gui_basics.h>
#include "PluginProcessor.h"
#include "Measure.h"
#include "Look.h"
#include "CameraView.h"

#include <atomic>
#include <mutex>
#include <thread>

// Unified Head-Tracking + In-Ear Measurement Workspace:
//   - Brings webcam preview, 1-click camera toggle, real-time pose target guidance, ear measurement,
//     acoustic-optical calibration (mirrorX polarity, speed-of-sound scale, Front-averaged optical zero,
//     webcam-grounded XTPM pose anchors), and 1-click apply + tracking activation into a single screen.
//   - Modes:
//       1) [8구역 통합 (권장)]: Front-1, Yaw-L 12°, Yaw-R 12°, Lean-Fwd 8cm, Front-2, Shift-L 8cm, Shift-R 8cm, Desk (about 25cm forward).
//          When webcam is locked: interactively waits in each zone and auto-fires sweeps after 0.8 s rock-still lock!
//          When webcam is absent/off: falls back seamlessly to fixed voice-guided timer (~1m 50s).
//       2) [빠른 정면]: 2 repeated front sweeps (~37s) for fast stationary calibration + clock drift removal.
//     There was a third one until 2026-12-24, a closed-loop correction with the filter switched on. Room and ears are linear:
//     it only measured the front once more. The five times the user recorded it, the corrected filter separated the ears by
//     +0.1, -1.5, -2.3, +0.5 and -0.4 dB more than the one it started from (250-1000 Hz, on other recordings but for the third).
//   - Saves exact sweep schedule + optical zone poses to LucidField-measure-poses.txt on BOTH standalone recorder
//     playback ([측정음 재생]) and USB live capture ([USB로 바로 측정]), so [녹음 파일 분석] automatically pairs
//     WAV files with webcam calibration data!
class MeasurePanel : public juce::Component, private juce::Timer
{
public:
    explicit MeasurePanel (ClearXtcProcessor&);
    ~MeasurePanel() override;

    void paint (juce::Graphics&) override;
    void resized() override;
    void applyTheme();
    void visibilityChanged() override;
    std::function<void()> onClose;
    std::function<void()> onVisibilityChange;

    void analyzeFile (const juce::File& wav);
    bool pollJob();
    bool isBusy() const { return worker.joinable(); }
    juce::String getLogText() const { return log.getText(); }
    bool hasResultToUse() const { return resultFile != juce::File() && ! applied; }

    static bool writeMeasuringFlag (juce::int64 untilMs);

    // Process-wide ref-counted RAII lease for LucidField-measuring.flag:
    // refreshes the flag on a dedicated background thread (zero disk I/O or ACL calls inside WASAPI loops)
    // and only deletes the file when the last active holder (MeasurePanel / EarAimPanel) releases it.
    class MeasuringFlagLease
    {
    public:
        MeasuringFlagLease();
        ~MeasuringFlagLease();
        MeasuringFlagLease (const MeasuringFlagLease&) = delete;
        MeasuringFlagLease& operator= (const MeasuringFlagLease&) = delete;
    };

private:
    enum class Kind { play, analyze, live, liveVerifyPlay, liveVerifyUsb };
    enum class UiMode { tracking7, quickFront2, liveVerify };
    void setUiMode (UiMode m);
    void start (Kind, const juce::File& wav = {});
    void work (Kind, juce::File wav);
    void timerCallback() override;
    void updateProgress();
    void chooseRecording();
    void toggleCandidatePreview();
    void stopCandidatePreview();
    void toggleWebcam();
    void useMeasurement();
    void updateButtons();
    void addLog (const juce::String&);
    void showLog (bool);
    int  currentActiveZoneIndex() const;
    void drawCameraPreview (juce::Graphics&, juce::Rectangle<float>);
    void drawPoseGuideStrip (juce::Graphics&, juce::Rectangle<float>);

    ClearXtcProcessor& proc;
    juce::Label progress;
    juce::TextButton modeTrack7Button, modeQuickButton, modeVerifyButton;
    juce::TextButton camToggleButton;
    juce::TextButton playButton, analyzeButton, liveButton, stopButton;
    juce::TextButton previewAbButton, useButton, closeButton, logButton;
    juce::TextEditor log;
    bool logShown = false;
    juce::Rectangle<int> camPreviewArea;
    juce::Rectangle<int> poseStripArea;
    juce::Rectangle<int> cards[3];
    std::unique_ptr<juce::FileChooser> chooser;

    UiMode uiMode = UiMode::tracking7;
    xtc::meas::Protocol selectedProtocol = xtc::meas::Protocol::tracking7;
    double defaultWaitSec = 15.0;
    xtc::meas::Sequence seq;

    bool previewingCandidate = false;
    int64_t lastPreviewRenewMs = 0;

    // Live webcam snapshot & picture inside the unified panel
    xtc::ht::ControlBlock liveCtrl {};
    xtc::ht::PoseBlock    livePose {};
    bool camEnabledNow   = false;
    bool camTrackerAlive = false;
    bool camTrackingNow  = false;
    ui::CameraView cameraView;

    // Real-time interactive pose-lock telemetry from worker thread
    std::atomic<int>   guidedStage      { -1 };
    std::atomic<int>   guidedZone       { -1 };
    std::atomic<float> guidedHold01     { 0.0f };
    std::atomic<bool>  guidedInTarget   { false };
    std::atomic<bool>  guidedCamLocked  { false };
    std::atomic<bool>  guidedUsedWebcam { false };
    std::atomic<bool>  camFallbackNotice { false };
    std::atomic<float> guidedRelX       { 0.0f };
    std::atomic<float> guidedRelZ       { 0.0f };
    std::atomic<float> guidedRelYaw     { 0.0f };

    std::thread worker;
    std::atomic<bool> cancel { false }, finished { false };
    std::atomic<double> elapsed { -1.0 }, activeTotalLen { 0.0 }, activeWaitLen { 15.0 };
    Kind running = Kind::play;
    std::mutex resultLock;
    juce::String resultText, resultReason;
    juce::File resultPending;
    juce::File resultFile;
    xtc::meas::UnifiedOpticalCalibration pendingCalWorker, pendingCal;
    bool applied = false;
    juce::String doneText;
    ui::Tone doneTone = ui::Tone::sub;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (MeasurePanel)
};
