#pragma once

#include <juce_gui_basics/juce_gui_basics.h>
#include "PluginProcessor.h"
#include "Measure.h"
#include "Look.h"

#include <atomic>
#include <mutex>
#include <thread>

// Revamped In-Ear Measurement Panel:
//   - Modes:
//       1) [7구역 트래킹 (권장)] (~1m 36s): Front-1, Yaw-L 12°, Yaw-R 12°, Lean-Fwd 8cm, Front-2, Shift-L 10cm, Shift-R 10cm.
//          Builds both the pooled multi-sitting 150 ms front filter AND the 5 off-center 150 ms XTPM pose filters,
//          plus auto-calibrates webcam zero-point & acoustic scale when a webcam is active during measurement!
//       2) [빠른 정면] (~37s): 2 repeated front sweeps for fast stationary calibration + clock drift removal.
//       3) [폐루프 보정] (~42s): C0-preconvolved in-ear residual verification & 2nd-stage calibration.
//   - [녹음 파일 분석] automatically detects all 4 WAV formats (7-zone, legacy 5-pos, 2-front, closed-loop).
//   - Glitch-free [새 측정 미리듣기] A/B toggle lets the listener compare the new .xtch on live music without
//     touching Equalizer APO's config folder (zero reload ticks) before clicking [이 측정값 쓰기].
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

private:
    enum class Kind { play, analyze, live, closedLoop };
    void setMeasureProtocol (xtc::meas::Protocol proto);
    void start (Kind, const juce::File& wav = {});
    void work (Kind, juce::File wav);
    void timerCallback() override;
    void updateProgress();
    void chooseRecording();
    void toggleCandidatePreview();
    void stopCandidatePreview();
    void useMeasurement();
    void updateButtons();
    void addLog (const juce::String&);
    void showLog (bool);
    int  currentActiveZoneIndex() const;

    ClearXtcProcessor& proc;
    juce::Label progress;
    juce::TextButton modeTrack7Button, modeQuickButton;
    juce::TextButton playButton, analyzeButton, liveButton, closedLoopButton, stopButton;
    juce::TextButton previewAbButton, useButton, closeButton, logButton;
    juce::TextEditor log;
    bool logShown = false;
    juce::Rectangle<int> poseStripArea;
    juce::Rectangle<int> cards[3];
    std::unique_ptr<juce::FileChooser> chooser;

    xtc::meas::Protocol selectedProtocol = xtc::meas::Protocol::tracking7;
    double defaultWaitSec = 15.0;
    xtc::meas::Sequence seq;

    bool previewingCandidate = false;
    int64_t lastPreviewRenewMs = 0;

    // Live webcam pose snapshot during measurement for visual pose guidance & automatic webcam scale calibration
    xtc::ht::PoseBlock livePose {};
    bool camTrackingNow = false;

    std::thread worker;
    std::atomic<bool> cancel { false }, finished { false };
    std::atomic<double> elapsed { -1.0 }, activeTotalLen { 0.0 }, activeWaitLen { 15.0 };
    Kind running = Kind::play;
    std::mutex resultLock;
    juce::String resultText, resultReason;
    juce::File resultPending;
    juce::File resultFile;
    bool applied = false;
    juce::String doneText;
    ui::Tone doneTone = ui::Tone::sub;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (MeasurePanel)
};
