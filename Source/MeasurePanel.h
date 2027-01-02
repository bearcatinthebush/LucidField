#pragma once

#include <juce_gui_basics/juce_gui_basics.h>
#include "PluginProcessor.h"
#include "Measure.h"
#include "Look.h"
#include "CameraView.h"

#include <atomic>
#include <mutex>
#include <thread>

// The ear measurement, in place of the main screen while it is open. One instruction at a time at the left, the webcam at the right.
//   정밀 측정   8 poses (reclined/natural front, yaw L/R, upright, front2, shift L/R, desk) + automatic USB one-stop 2nd-stage closed-loop (XTCR)
//   빠른 정면   the front twice + automatic off-center inheritance + automatic USB one-stop 2nd-stage closed-loop (XTCR)
//   효과 확인   sweeps through the filter as it runs: how much really still reaches the far ear. Changes nothing
// Standalone WAV opening ([녹음 파일 열기]) keeps full backward compatibility for 8/9-pose, quick front, closed-loop, legacy 45s scan, and verify WAVs.
// With the webcam each pose is waited for, and the sweep starts by itself once the head has been still for 0.8 s; without it a voice
// and a fixed schedule lead through the poses. When the sweeps were played and what the webcam saw meanwhile is written down
// (xtc::ht::MeasurePoseSession), so that a recording made with a separate recorder finds them when it is opened.
//
// There was a fourth one until 2026-12-24, a closed-loop correction with the filter switched on. Room and ears are linear: it only
// measured the front once more. The five times the user recorded it, the corrected filter separated the ears by +0.1, -1.5, -2.3,
// +0.5 and -0.4 dB more than the one it started from (250-1000 Hz, on other recordings but for the third).
class MeasurePanel : public juce::Component, private juce::Timer
{
public:
    explicit MeasurePanel (ClearXtcProcessor&);
    ~MeasurePanel() override;

    void paint (juce::Graphics&) override;
    void resized() override;
    void applyTheme();
    void visibilityChanged() override;
    std::function<void()> onVisibilityChange;
    std::function<void()> onZeroHere;                      // the listener still sits where the ears were measured
    std::function<void()> onDone;                          // back to the main screen
    std::function<void()> onProfileChanged;                // active listener profile was added or updated

    void analyzeFile (const juce::File& wav);
    bool pollJob();
    bool isBusy() const { return worker.joinable(); }
    juce::String getLogText() const { return log.getText(); }
    juce::String getShownText() const { return drawn; }    // the words of the left side
    bool hasResultToUse() const { return resultFile != juce::File() && ! applied; }

    // The output the filter sits on, by Equalizer APO's config. Empty: Windows' default
    static juce::String outputDevice();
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

    // All that the left side shows
    struct Scene
    {
        struct Note { juce::String text; bool warn = false; bool minor = false; };   // minor: gives way where there is no room for all
        juce::String head;                                 // the instruction, large
        std::vector<Note> notes;                           // under it
        int   poses = 8, pose = -1;                        // pose: the one being taken, 0-based; those before it are done
        float poseDone = 0.0f;                             // 0..1 of that one
        bool  reclined = false;                            // the ninth is the one leaning back of an old recording, not the closing step
        int   numbers = 0;                                 // so many large ones: 효과 확인 has three, a new measurement two
        juce::String numberName[3];
        float number[3] = {};
        bool  gauge = false, onTarget = false;             // where the head is, against where it should be
        float value = 0.0f, from = 0.0f, to = 0.0f, low = -1.0f, high = 1.0f, held = 0.0f;
        juce::String lowEnd, highEnd;
    };
    void pretendUsbRecorder (bool there);                  // for pictures, as is showScene
    void showScene (const Scene& s);                       // for a picture of it; stays until the next click
    bool notesFit() const noexcept { return notesEnd <= (float) buttonsTopY; }   // in the last picture none of them ran behind the buttons

private:
    enum class Mode { poses8, front2, check };
    enum class Job { play, analyze, live, refinePlay, checkPlay, checkUsb };
    enum class Outcome { none, played, measured, checked, stopped, failed, inUse };

    // What the worker hands over at its end
    struct Finished
    {
        juce::String log, error;
        juce::File file;                                   // a measurement that can be used
        juce::File recording;                              // of a whole take, when only the computing after it was stopped
        bool closingSkipped = false;                       // stopped during the closing step: what was measured before it counts
        xtc::meas::UnifiedOpticalCalibration calibration;
        int  poses = 0;
        bool good = true, checked = false, xtcWasOn = true;
        bool isRefinement = false, isContinuousScan = false, refineApplied = false, preAdoptedPoses = false;
        double refineGainDb = 0.0;
        float refineLowBefore = 0.0f, refineLowAfter = 0.0f;
        float refineMidBefore = 0.0f, refineMidAfter = 0.0f;
        int   scanAnchors = 0, scanAccepted = 0, scanTotal = 0;
        std::vector<std::pair<float, float>> scanPoints;   // captured (xCm, zCm) anchors for 2D coverage radar
        float left[3] = {};                                // 효과 확인 (0-100 ms room-included leakage dB, neg): 125-400 / 400-1.6k / 1.6-3.5k
        float left6[3] = {};                               // 효과 확인 (0-6 ms direct-sound leakage dB, neg):    125-400 / 400-1.6k / 1.6-3.5k
        float core100 = 0.0f, core6 = 0.0f;                // 효과 확인 (250-1000 Hz core band leakage dB, neg)
        bool  savedToMain = false;                         // true when this real-ear verify result was persisted to the main screen
        uint32_t micCalMask = 0;
        xtc::meas::BeforeAfter depth;                      // the filter in use and the new one, at the ears just measured
        bool old = false;                                  // a recording from another time: the webcam keeps its zero
        juce::File tplFile;                                // archived frontal refTpl paired with calibration.zero*
        int64_t playedSessionMs = 0;                       // createdEpochMs of a Job::play session owning pending-reftpl.bin
        bool keepPendingTpl = false;                       // live pending-reftpl.bin matches this result; keep until use/cancel
        bool autoGeomValid = false;                        // true when speaker geometry was auto-estimated from this measurement
        float autoSpkAngle = xtc::ht::kDefaultSpeakerHalfAngleDeg;
        float autoSpkDistCm = xtc::ht::kDefaultSpeakerDistCm;
        float autoSpkDistWeight = -1.0f, autoSpkDistLagUs = 0.0f;   // see xtc::meas::PlacementInUse
        bool seenDistOk = false;                           // standalone distance of this take alone (new profile / new room)
        float seenDistCm = xtc::ht::kDefaultSpeakerDistCm, seenDistWeight = 0.0f, seenDistLagUs = 0.0f;
        bool frontDistValid = false;                       // Quick Front seat-shift distance update from front lag
        float frontDistCm = xtc::ht::kDefaultSpeakerDistCm, frontDistWeight = 0.0f, frontDistLagUs = 0.0f;
        bool frontItdAngleValid = false;                   // front-pose Woodworth ITD angle fallback for relocated quickFront2
        float frontItdAngle = xtc::ht::kDefaultSpeakerHalfAngleDeg;
        bool dropsMovementPoses = false;                   // Quick Front will drop previously measured multi-pose filters on apply
        juce::String dropsMovementWhy;
    };

    void setMode (Mode m);
    xtc::meas::Sequence sequenceFor (Mode m, bool usb) const;
    double modeLengthSec (Mode m, bool usb) const;
    bool usbReady() const { return usbRecorder.load(); }
    void lookForRecorder();
    void start (Job, const juce::File& wav = {});
    void work (Job, juce::File wav, int64_t playedSessionMs = 0);
    void timerCallback() override;
    void watchWebcam();
    void chooseRecording();
    void openMicCalMenu();
    void chooseMicCalFile (bool isRight);
    void updateMicCalButton();
    void setPreviewing (bool on);
    void useMeasurement();
    void clearRefinement();
    void beginNewProfileSave();
    void saveAsNewProfile();
    void updateButtons();
    void addLog (const juce::String&);
    void showLog (bool);
    Scene sceneNow() const;
    Scene::Note poseHint (int pose) const;
    Scene::Note poseHintFor (xtc::meas::Protocol proto, int pose, float maxFrontZ = 7.5f) const;
    Scene::Note webcamNote() const;
    juce::String statusLine() const;
    bool otherMicThanInUse() const;                        // the microphones are corrected differently from the measurement in use
    void refresh();                                        // draws again if anything on it is different
    float down (float y) const { return 60.0f + scale * (y - 60.0f); }
    int   placeButton (juce::TextButton&, int x, int y);
    void  paintGauge (juce::Graphics&, const Scene&, float y);
    void  paintPoses (juce::Graphics&, const Scene&, float y);
    void  paintScanRadar (juce::Graphics&, float y, float h);

    ClearXtcProcessor& proc;
    juce::TextButton modeButtons[3];
    juce::TextButton startButton, usbButton, openButton, stopButton, useButton, newProfileButton, previewButton, clearRefineButton, refineOnlyButton, againButton, zeroButton, doneButton, logButton, micCalButton;
    juce::TextEditor profileNameEdit;
    juce::TextButton profileSaveButton, profileCancelButton;
    bool namingProfile = false;
    ui::Switch camSwitch { juce::String::fromUTF8 ("웹캠으로 자세 보기") };
    juce::TextEditor log;
    std::unique_ptr<juce::FileChooser> chooser;
    int leftEnd = 0, rightStart = 0;                       // of the two columns
    int buttonsTopY = 336;                                 // top Y of the bottom action button block (keeps notes/poses overlap-free)
    float notesEnd = 0.0f;                                 // where the notes under the head ended when last painted
    float scale = 1.0f;                                    // of the distances down the left column
    juce::Rectangle<float> pictureArea;
    juce::String drawn, deviceName;
    std::unique_ptr<Scene> shownForPicture;

    std::atomic<bool> usbRecorder { false };               // one is connected: it is asked for first, and the quick front is quicker
    struct RecorderProbeState
    {
        std::atomic<bool> busy { false }, ready { false }, present { false };
    };
    std::shared_ptr<RecorderProbeState> recProbe = std::make_shared<RecorderProbeState>();
    juce::int64 lookedMs = 0;

    Mode mode = Mode::poses8;
    double waitSec = 15.0;
    xtc::meas::Sequence seq;

    Outcome outcome = Outcome::none;
    Finished result;
    juce::String usedNote;                                 // after [이 측정값 쓰기]: what is used now
    bool usedNoteWarns = false;
    bool askForZero = false;                               // ... and the webcam does not know this seat yet
    bool previewing = false;
    int64_t previewRenewedMs = 0;

    xtc::ht::ControlBlock ctrl {};
    xtc::ht::PoseBlock    pose {};
    bool camOn = false, camAlive = false, camFollows = false;
    ui::CameraView cameraView;

    // From the worker while it plays
    std::atomic<double> elapsed { -1.0 };                  // seconds, -1 before the first sound, -2 while computing
    std::atomic<int>    guidedStage { -1 }, guidedZone { -1 }, guidedAgain { 0 };
    std::atomic<double> guidedStageSec { 0.0 };
    std::atomic<float>  guidedHeld { 0.0f }, guidedX { 0.0f }, guidedY { 0.0f }, guidedZ { 0.0f }, guidedYaw { 0.0f };
    std::atomic<bool>   guided { false };                  // pose by pose, each when it is ready: guidedStage tells how far it is
    std::atomic<bool>   guidedByCam { false }, guidedOnTarget { false }, guidedSeen { false }, guidedStopped { false }, camMissing { false };

    // USB one-stop Phase 2 closed-loop live progress (0 = Stage 1, 1 = Stage-1 calc, 2 = Phase-2 front lock, 3 = Phase-2 sweep, 4 = Phase-2 ILC calc)
    std::atomic<int>    inlinePhase { 0 };
    std::atomic<double> inlinePhase2Elapsed { 0.0 };

    std::thread worker;
    std::atomic<bool> cancel { false }, finished { false };
    std::atomic<bool> closing { false };                   // the window goes away: nothing more is worth computing
    Job running = Job::play;
    std::mutex handoverLock;
    Finished handover;
    juce::File resultFile;
    bool applied = false;
    int64_t lastPlayedSessionMs = 0;
    std::atomic<bool> pendingTplActive { false };
    void cancelPendingTplIfUnused();

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (MeasurePanel)
};
