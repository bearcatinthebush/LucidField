#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_dsp/juce_dsp.h>
#include <thread>
#include "XtcDesign.h"
#include "Limiter.h"
#include "EngineBridge.h"
#include "HeadTrackBridge.h"
#include "EarAim.h"
#include "DynamicConvolver.h"
#include "RoomEqEngine.h"
#include "MicCalibration.h"
#include "ContentPhaseGuard.h"
#include "ListeningHabits.h"
#include "EarProfiles.h"
#include "RoomXRay.h"

namespace xtc::meas { struct RoomHistorySitting; }

class ClearXtcProcessor : public juce::AudioProcessor,
                          private juce::AudioProcessorValueTreeState::Listener,
                          private juce::Thread
{
public:
    ClearXtcProcessor();
    ~ClearXtcProcessor() override;

    void prepareToPlay (double sampleRate, int samplesPerBlock) override;
    void releaseResources() override {}
    bool isBusesLayoutSupported (const BusesLayout&) const override;
    void processBlock (juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
    void processBlockBypassed (juce::AudioBuffer<float>&, juce::MidiBuffer&) override;

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }

    const juce::String getName() const override { return "LucidField"; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    bool isMidiEffect() const override { return false; }
    double getTailLengthSeconds() const override { return tailSeconds.load(); }

    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram (int) override {}
    const juce::String getProgramName (int) override { return {}; }
    void changeProgramName (int, const juce::String&) override {}

    void getStateInformation (juce::MemoryBlock&) override;
    void setStateInformation (const void*, int) override;

    static juce::AudioProcessorValueTreeState::ParameterLayout createLayout();
    juce::AudioProcessorValueTreeState apvts;

    static constexpr double kSpeakerHalfAngleDeg = 25.9;

    struct Curves
    {
        std::vector<float> f, spkD, spkDR, match, sep, sepWorst, ref;
        int latency = 0, numPlants = 0, numMeasured = 0, activeTaps = 0, numPoseBins = 1;
        double sampleRate = 0.0;
    };
    Curves getCurves() const;
    int getCurveVersion() const { return curveVersion.load(); }
    float getLimiterGainDb() const { return limiterGainDb.load(); }
    float getBassShare() const { return bassShare.load(); }   // of the bass XTC adds: the least let through in the last block
    float getPhaseGuardShare() const { return meterGuardShare.load (std::memory_order_relaxed); }
    bool isPhaseGuardEnabled() const { return phaseGuardEnabled.load (std::memory_order_relaxed); }
    void setPhaseGuardEnabled (bool enable, bool persist = true);
    static juce::File getPhaseGuardFile();

    // v1.17.0: Automatic 2-Person Listener Detection & Opt-In Safe Stage Softening (default OFF)
    bool isDualZoneEnabled() const { return dualZoneEnabled.load (std::memory_order_relaxed); }
    void setDualZoneEnabled (bool enable, bool persist = true);
    static juce::File getDualZoneFile();
    bool isSecondListenerDetected() const noexcept { return liveSecondListener.load (std::memory_order_relaxed); }
    void setSimulatedSecondListener (bool enable) noexcept { simSecondListener.store (enable, std::memory_order_release); }
    bool getHeadTrackRoomVision (xtc::ht::RoomVisionBlock& outRv) const;

    // Read-only Room Curve data (25-534 Hz 3D position map for Room Diagnosis → "룸 커브")
    int  getRoomEqPoseCount() const noexcept { return roomEqPoseCount.load (std::memory_order_relaxed); }
    std::vector<xtc::RoomEqPoseMap> getRoomEqPoseMaps();
    bool getRoomEqTargetCurveDb (std::array<float, xtc::kRoomEqBins>& outTargetDb);

    int  getRoomHistoryCount() const { return roomHistoryCount.load (std::memory_order_relaxed); }
    float getRoomInvariantMix() const { return roomInvariantMixVal.load (std::memory_order_relaxed); }

    struct ClosedLoopInfo
    {
        bool  active     = false;
        float measLowDb  = 0.0f, measMidDb = 0.0f, measHighDb = 0.0f;
        float postLowDb  = 0.0f, postMidDb = 0.0f, postHighDb = 0.0f;
    };
    bool hasClosedLoopRefinement() const { return closedLoopActive.load (std::memory_order_relaxed); }
    ClosedLoopInfo getClosedLoopInfo() const;
    bool clearClosedLoopRefinement();

    // Real-ear measured crosstalk cancellation persisted from [효과 확인] (positive magnitude dB on disk; UI displays negative crosstalk dB)
    struct LiveVerifyRecord
    {
        bool    valid      = false;
        int64_t measuredMs = 0;
        int     activeTaps = 0;
        float   band100[3] = {};    // 0-100 ms room-included: 125-400 / 400-1.6k / 1.6-3.5k Hz
        float   band6[3]   = {};    // 0-6 ms direct sound:    125-400 / 400-1.6k / 1.6-3.5k Hz
        float   core100    = 0.0f;  // 250-1000 Hz, 0-100 ms
        float   core6      = 0.0f;  // 250-1000 Hz, 0-6 ms
    };
    static juce::File getLiveVerifyResultFile();
    LiveVerifyRecord getLiveVerifyRecord() const;
    int  getLiveVerifyVersion() const noexcept { return liveVerifyVersion.load (std::memory_order_relaxed); }
    bool saveLiveVerifyRecord (const LiveVerifyRecord& rec);
    void refreshLiveVerifyRecord();

    // Dual Left / Right In-Ear Microphone Calibration (persisted in %ProgramData%\LucidField\, cross-session safe)
    xtc::miccal::DualMicCal getDualMicCal() const;
    int      getMicCalVersion() const noexcept { return micCalVersion.load (std::memory_order_relaxed); }
    uint32_t getCurrentEarsMicCalMask() const noexcept { return myEarsMicCalMask.load (std::memory_order_relaxed); }
    void     getCurrentEarsMicCalHashes (uint64_t& outL, uint64_t& outR) const noexcept
    {
        outL = myEarsMicCalHashL.load (std::memory_order_relaxed);
        outR = myEarsMicCalHashR.load (std::memory_order_relaxed);
    }
    bool     setMicCalFile (bool isRight, const juce::File& file, juce::String& errOut);
    void     clearMicCalChannel (bool isRight);

    struct PoseAnchorPoint { uint32_t kind = 0; float xCm = 0.0f; float yCm = 0.0f; float zCm = 0.0f; bool synthetic = false; };
    std::vector<PoseAnchorPoint> getActivePoseAnchors() const;
    // Room Acoustic X-Ray & Counterfactual Simulator (lazily computed and cached from myEars.longFront + room-history.bin)
    xtc::xray::Report getRoomXRayReport();
    // 20 Hz - 20 kHz of the same measurement, the left and the right loudspeaker apart ("룸 커브" → L·R, L−R, 16k)
    xtc::roomeq::FullRangeRoomCurve getFullRangeRoomCurve();

    // "비교": the room before and after a change. What is saved stands in a small file of its own; as long as nobody saved
    // anything, the newest earlier measurement of the room history takes its place, whatever has changed since then.
    static juce::File getRoomBaselineFile();
    bool hasSavedRoomBaseline() const;
    bool hasRoomBaseline();                                         // something to compare with, saved or from the history
    bool saveCurrentRoomBaseline();
    void clearRoomBaseline();
    xtc::xray::RoomBaselineSnapshot getRoomBaselineSnapshot();      // before
    xtc::xray::RoomBaselineSnapshot getCurrentRoomSnapshot();       // now, made the same way: this one measurement, at its seat
    int getMyEarsPositions() const { return myEarsCount.load(); }
    int getMyEarsSittings() const { return mySittings.load(); }
    int getActiveTaps() const { return activeFilterTaps.load(); }
    int getActivePoseBins() const { return activePoseBins.load(); }
    bool hasMyEarsReadError() const { return myEarsReadError.load(); }

    // Snapshot of real-time telemetry: prefers the live system audio engine (audiodg.exe) via shared memory
    // when this processor is merely an idle panel instance inside Equalizer APO's Editor.exe.
    xtc::bridge::EngineTelemetry getLiveTelemetry (bool& fromExternalEngine) const;

    // 120 Hz Optical Head-Tracking control & telemetry (cross-session via C:\ProgramData\ClearXTC)
    bool isHeadTrackingEnabled() const;
    void setHeadTrackingEnabled (bool enable);
    // thisIsTheMeasuredSeat: the pose taken as zero is also remembered as the seat where the ears were measured.
    // The first zero after a new ear file is always remembered (the panel asks for it right after the measurement).
    void triggerHeadTrackRecenter (bool thisIsTheMeasuredSeat = false);
    struct SeatZeroState
    {
        bool known = false, off = false; float xCm = 0.0f, zCm = 0.0f, yCm = 0.0f;
        bool hasZero = false; float zeroCx = 0.5f, zeroCy = 0.5f, zeroFaceW = 0.18f;   // the present zero, for the height readout and the picture
        uint32_t followed = 0;                                                         // how often it was moved after a turned webcam
    };
    SeatZeroState getSeatZeroState();                 // present zero against the measured seat; the panel polls this
    bool restoreSeatZero();                           // puts the zero back to the measured seat, wherever the head is now
    void setHeadTrackMirrorX (bool mirror);
    void setHeadTrackAcousticScale (float scale);
    float getHeadTrackAcousticScale() const noexcept { return cfgScale.load (std::memory_order_relaxed); }
    void triggerHeadTrackPendingTemplateSnapshot();
    void cancelHeadTrackPendingTemplateSnapshot();
    // Twin probe for the ear-aimed webcam zero, through the filter used while tracking (invalid without own-ear data)
    xtc::aim::Probe makeAimProbe();
    void applyUnifiedHeadTrackCalibration (bool enableTracking, bool mirrorX, float acousticScale,
                                           bool hasZero, float zeroCx, float zeroCy, float zeroFaceW, float zeroYawDeg,
                                           bool syncActiveProfileNow = true, float faceDepthScale = -1.0f,
                                           float lensTanHalfHfov2 = -1.0f, float lensRadialK1 = 99.0f);
    void setHeadTrackPreferredCamera (const juce::String& camName);
    void renewHeadTrackPreviewLease (int64_t durationMs = 2500);
    bool getHeadTrackState (xtc::ht::ControlBlock& outCtrl, xtc::ht::PoseBlock& outPose) const;
    bool getHeadTrackPrecision (xtc::ht::PosePrecisionBlock& outPrec) const;
    bool readHeadTrackPreview (xtc::ht::PreviewBlock& picture, uint64_t& lastSeq) const;
    // Test / simulation injection hook (when no external webcam process is running in unit tests)
    void setSimulatedHeadPose (bool enable, float xCm, float zCm, float yawDeg, float yCm = 0.0f) noexcept;
    float getLiveTrackYCm() const noexcept { return liveTrackYCm.load (std::memory_order_relaxed); }

    float getSpeakerHalfAngleDeg() const noexcept { return cfgSpeakerHalfAngleDeg.load (std::memory_order_relaxed); }
    float getSpeakerDistCm() const noexcept       { return cfgSpeakerDistCm.load (std::memory_order_relaxed); }
    bool  isSpeakerGeometryManual() const noexcept{ return cfgSpeakerGeomManual.load (std::memory_order_relaxed); }
    bool  isMyEarsFullLoadedForTest() const noexcept { return myEarsFullLoaded.load (std::memory_order_acquire); }
    // distWeight, distLagUs: what is known about the distance (meas::PlacementInUse); < 0 = nothing but the distance itself
    void  setSpeakerGeometry (float halfAngleDeg, float distCm, bool manual = true, bool syncActiveProfileNow = true,
                              float distWeight = -1.0f, float distLagUs = 0.0f);
    void  setSpeakerGeometryAuto();

    // Multi-listener ear profiles (each listener keeps their own .xtch + face templates + seat zero; room map stays shared)
    xtc::profiles::ProfileStoreState getEarProfiles() const;
    juce::String getActiveEarProfileName() const;
    bool switchEarProfile (const std::string& profileId, juce::String& errOut);
    bool duplicateCurrentEarProfile (const juce::String& name, juce::String& errOut);
    bool renameEarProfile (const std::string& profileId, const juce::String& newName, juce::String& errOut);
    bool deleteEarProfile (const std::string& profileId, juce::String& errOut);
    bool syncActiveEarProfile();      // false: what the present listener uses could not be kept
    bool reloadActiveEarProfile();    // back to what the active profile holds, without storing what is in use now
    void clearHeadTrackZeroForProfile();
    bool registerCurrentAsNewProfile (const juce::String& name, juce::String& errOut);
    void notifyEarsFileReplaced();

    // Glitch-free Candidate Measurement A/B Preview (audiodg crossfades candidate .xtch without touching EQ APO config folder)
    static juce::File getCandidateAbFile();
    static bool setCandidateAbPreview (const juce::File& candidateXtch, int64_t durationMs = 8000,
                                       float overrideHalfAngleDeg = 0.0f, float overrideDistCm = 0.0f);
    static void clearCandidateAbPreview();
    bool isCandidateAbActive() const noexcept { return candidateAbActive.load (std::memory_order_relaxed); }

    static juce::File getMyEarsFile();
    static juce::File getSignalFolder();
    static bool writeSignalFile (const juce::File& file, const juce::String& text);
    static juce::File getMeasuringFlagFile();
    static juce::File getCompareFlagFile();
    static juce::File getEngineStatusFile();
    static juce::File getLiveTelemetryFile();
    static juce::File getHeadTrackMapFile();
    static juce::File getHabitsFile();

    bool isMeasureBypassed() const { return measureBypass.load(); }
    void setCompareOff (bool off) { localCompareOff = off; if (! off) compareOff = false; }
    bool isCompareOff() const { return localCompareOff.load() || compareOff.load(); }
    void editorOpened() noexcept { activeEditors.fetch_add (1, std::memory_order_relaxed); }
    void editorClosed() noexcept { activeEditors.fetch_sub (1, std::memory_order_relaxed); }
    void syncDisplaySampleRate (double externalRate) noexcept;

private:
    void parameterChanged (const juce::String& parameterID, float newValue) override;
    void run() override;
    void checkMeasuringFlag();
    void checkCompareFlag();
    void checkPhaseGuardFlag();
    void checkDualZoneFlag();
    void checkMicCalFiles (bool forceReload = false);
    std::vector<xtc::RoomEqPoseMap> buildEffectiveRoomEqMapsLocked (const xtc::MeasuredSet& activeSet,
                                                                    std::array<float, xtc::kRoomEqBins>* outTargetDb = nullptr) const;
    void checkCandidateAbFile();
    void checkHeadTrackBridge();
    void writeEngineStatus();
    void stepListeningHabits (int64_t nowMs);
    void flushListeningHabits();
    bool saveListeningHabits();
    void publishTelemetry (bool fromAudioThread, int64_t nowMs) noexcept;
    void checkMyEarsFile (bool forceReload = false);
    uint64_t computeGuiCurvesStaticKey (double targetRate) const;
    bool tryLoadGuiCurvesCache();
    void saveGuiCurvesCache (uint64_t staticKey, int64_t measEpochMs,
                             const Curves& c, const std::vector<PoseAnchorPoint>& anchors,
                             const std::vector<float>& centerHd, const std::vector<float>& centerHdR,
                             const std::vector<float>& centerHdBass, const std::vector<float>& centerHdBassR,
                             int roomEqPoseCnt) const;
    static juce::File getFitCacheFile();
    static juce::File getGuiCurvesCacheFile();

    juce::CriticalSection designLock;
    xtc::Params readParams (double sampleRate, const xtc::MeasuredSet* setOverride = nullptr) const;
    void redesign (bool loadNow = false);
    void prepareAudioChainLocked (double sampleRate, int samplesPerBlock);
    void prepareGuiFastChainLocked (double sampleRate, int samplesPerBlock);
    void updateAudioHeadPose (int64_t nowMs, int blockSamples = 0) noexcept;

    float processDry (const float* inL, const float* inR, float* outL, float* outR, int n, bool limit);
    float processChain (float* L, float* R, int n, double& outDeltaSum2);
    juce::AudioBuffer<float> scratch;
    juce::AudioBuffer<float> sideBuf;
    juce::AudioBuffer<float> dryBuf;
    std::vector<float> sideMonoIn;
    std::vector<float> guardLo, guardMd;
    xtc::dyn::ContentPhaseGuard phaseGuard;
    float dualXtcScale = 1.0f;
    std::atomic<bool> phaseGuardEnabled { false };
    std::atomic<bool> dualZoneEnabled { false };
    std::atomic<bool> liveSecondListener { false };
    std::atomic<bool> simSecondListener { false };
    std::atomic<bool> liveVisFpValid { false };
    std::atomic<bool> visFpEvaluatedForCurrentEars { false };
    std::array<uint8_t, 32> liveVisFp {};
    juce::SpinLock visFpLock;
   #if JUCE_WINDOWS
    juce::SpinLock designerHandleLock;
    void*          designerNativeHandle = nullptr;
   #endif
    std::atomic<float> cachedCurVisSim { -1.0f };
    std::atomic<int>  roomEqPoseCount { 0 };
    juce::CriticalSection dspFlagLock;
    std::atomic<int>  roomHistoryCount { 0 };
    std::atomic<float> roomInvariantMixVal { 0.0f };
    std::atomic<bool> closedLoopActive { false };
    ClosedLoopInfo    closedLoopInfo {};
    std::atomic<float> meterGuardShare { 1.0f };

    xtc::MeasuredSet myEars;
    xtc::MeasuredSet candidateEars;
    juce::String activeCandidatePath;
    std::atomic<bool>  candidateAbActive { false };
    std::atomic<bool>  candHasGeom { false };
    std::atomic<float> candHalfAngleDeg { xtc::ht::kDefaultSpeakerHalfAngleDeg };
    std::atomic<float> candDistCm       { xtc::ht::kDefaultSpeakerDistCm };

    std::atomic<int> myEarsCount { 0 }, mySittings { 0 }, activeFilterTaps { 0 }, activePoseBins { 1 };
    std::atomic<bool> myEarsReadError { false };
    std::atomic<bool> myEarsFullLoaded { false };
    juce::CriticalSection myEarsCheckLock;
    juce::Time myEarsTime, myEarsHistTime;
    juce::int64 myEarsSize = -1, myEarsHistSize = -1;
    int64_t myEarsStampVal = 0;
    std::atomic<int64_t> myEarsMeasuredEpochMs { 0 };
    std::shared_ptr<std::atomic<bool>> aliveFlag = std::make_shared<std::atomic<bool>> (true);
    void bumpEarsStamp();

    std::atomic<bool> measureBypass { false };
    juce::int64 measureUntil = 0;
    int measureMissingCount = 0;
    std::atomic<bool> compareOff { false }, localCompareOff { false };
    juce::int64 compareUntil = 0;
    float wetMix = 1.0f;
    juce::SmoothedValue<float> dryGain;
    LookaheadLimiter dryLimiter;

    std::atomic<juce::uint32> blocksProcessed { 0 };
    juce::uint32 blocksSeen = 0;
    juce::String lastEngineStatus;
    const bool engineStatusWriter;
    const bool eqApoGuiHost;
    const bool eqApoEditPipeHost;
    std::atomic<int> activeEditors { 0 };

    // Real-time smoothed metering & execution timing state (updated lock-free on audio thread)
    std::atomic<float> meterMidLin2 { 0.0f }, meterSideLin2 { 0.0f }, meterDeltaLin2 { 0.0f }, meterOutPeak { 0.0f };
    // Zero-allocation 3-band live spatial & 9-sector soundstage HUD meter (runs only while audio is active)
    struct LiveStageMeter
    {
        void prepare (double sr) noexcept
        {
            const double fs = std::max (8000.0, sr);
            aLo = (float) (1.0 - std::exp (-2.0 * xtc::kPi * 400.0 / fs));
            aHi = (float) (1.0 - std::exp (-2.0 * xtc::kPi * 1600.0 / fs));
            microLen = std::max (32, (int) std::lround (0.0025 * fs));   // ~2.5 ms sample-rate-invariant micro-window
            reset();
        }
        void reset() noexcept
        {
            lp1L = lp1R = lp2L = lp2R = 0.0f;
            beginBlock();
            for (int b = 0; b < 3; ++b)
            {
                bandDb[b].store (-96.0f, std::memory_order_relaxed);
                bandPan[b].store (0.0f, std::memory_order_relaxed);
                bandWidth[b].store (0.0f, std::memory_order_relaxed);
                bandCorr[b].store (1.0f, std::memory_order_relaxed);
            }
            for (int s = 0; s < 9; ++s)
                stageArc[s].store (0.0f, std::memory_order_relaxed);
        }
        void beginBlock() noexcept
        {
            for (int b = 0; b < 3; ++b) { eL[b] = eR[b] = eLR[b] = 0.0; }
            for (int s = 0; s < 9; ++s) arcAcc[s] = 0.0f;
            uL2 = uR2 = uLR = 0.0f;
            uCnt = 0;
            arcWeightSum = 0.0f;
        }
        void flushMicro() noexcept
        {
            if (uCnt <= 0) return;
            const float wSamples = (float) uCnt;
            const float tot = uL2 + uR2;
            if (tot > 1.0e-12f)
            {
                const float amp = std::sqrt (tot / (2.0f * wSamples));
                const float pan = std::clamp ((uR2 - uL2) / tot, -1.0f, 1.0f);
                const float r   = std::clamp (uLR / std::sqrt (uL2 * uR2 + 1.0e-24f), -1.0f, 1.0f);
                const float coh = std::max (0.0f, r);
                // Overlap decomposition: overlap == 0 on hard-pan (L=1,R=0) and == 1 on balanced L/R.
                // Prevents hard-panned sources from spawning a 34% false center ghost lobe!
                const float overlap      = std::clamp ((2.0f * std::sqrt (std::max (0.0f, uL2 * uR2))) / (tot + 1.0e-24f), 0.0f, 1.0f);
                const float diffuseShare = overlap * (1.0f - coh);
                const float pointShare   = 1.0f - 0.65f * diffuseShare;
                auto deposit = [this] (float pos, float val) noexcept
                {
                    pos = std::clamp (pos, 0.0f, 8.0f);
                    const int i0 = (int) pos;
                    const int i1 = std::min (8, i0 + 1);
                    const float f = pos - (float) i0;
                    arcAcc[i0] += val * (1.0f - f);
                    arcAcc[i1] += val * f;
                };
                deposit ((pan + 1.0f) * 4.0f, pointShare * amp * wSamples);
                if (diffuseShare > 1.0e-3f)
                {
                    const float spread = std::clamp (1.2f + 2.6f * diffuseShare, 0.5f, 3.8f);
                    const float center = 4.0f + pan * 1.4f;
                    const float wing   = 0.55f * diffuseShare * amp * wSamples;
                    deposit (center - spread, wing);
                    deposit (center + spread, wing);
                }
            }
            uL2 = uR2 = uLR = 0.0f;
            arcWeightSum += wSamples;
            uCnt = 0;
        }
        void accumulate (const float* L, const float* R, int m) noexcept
        {
            for (int i = 0; i < m; ++i)
            {
                const float xl = L[i], xr = R[i];
                lp1L += aLo * (xl - lp1L); lp1R += aLo * (xr - lp1R);
                lp2L += aHi * (xl - lp2L); lp2R += aHi * (xr - lp2R);
                const float b0L = lp1L,        b0R = lp1R;
                const float b1L = lp2L - lp1L, b1R = lp2R - lp1R;
                const float b2L = xl - lp2L,   b2R = xr - lp2R;
                eL[0] += (double) b0L * b0L; eR[0] += (double) b0R * b0R; eLR[0] += (double) b0L * b0R;
                eL[1] += (double) b1L * b1L; eR[1] += (double) b1R * b1R; eLR[1] += (double) b1L * b1R;
                eL[2] += (double) b2L * b2L; eR[2] += (double) b2R * b2R; eLR[2] += (double) b2L * b2R;
                const float ml = b1L + b2L, mr = b1R + b2R;
                uL2 += ml * ml; uR2 += mr * mr; uLR += ml * mr;
                if (++uCnt >= microLen) flushMicro();
            }
        }
        void commit (int totalN, float sr, bool sleeping) noexcept
        {
            if (totalN <= 0) return;
            const float safeSr = std::max (8000.0f, sr);
            const float rel    = 1.0f - std::exp (-(float) totalN / (0.14f  * safeSr));
            const float riseA  = 1.0f - std::exp (-(float) totalN / (0.025f * safeSr));
            if (sleeping)
            {
                lp1L = lp1R = lp2L = lp2R = 0.0f;
                for (int b = 0; b < 3; ++b)
                {
                    const float pDb = bandDb[b].load (std::memory_order_relaxed);
                    bandDb[b].store (pDb + rel * (-96.0f - pDb), std::memory_order_relaxed);
                    bandPan[b].store (bandPan[b].load (std::memory_order_relaxed) * (1.0f - rel), std::memory_order_relaxed);
                    bandWidth[b].store (bandWidth[b].load (std::memory_order_relaxed) * (1.0f - rel), std::memory_order_relaxed);
                    const float pCr = bandCorr[b].load (std::memory_order_relaxed);
                    bandCorr[b].store (pCr + rel * (1.0f - pCr), std::memory_order_relaxed);
                }
                for (int s = 0; s < 9; ++s)
                    stageArc[s].store (stageArc[s].load (std::memory_order_relaxed) * (1.0f - rel), std::memory_order_relaxed);
                return;
            }
            flushMicro();
            const double invN = 1.0 / (double) totalN;
            const float dirA  = 1.0f - std::exp (-(float) totalN / (0.055f * safeSr));
            auto sm = [rel, riseA] (std::atomic<float>& st, float cur, bool fastRise = true) noexcept
            {
                const float prev = st.load (std::memory_order_relaxed);
                const float a = (fastRise && cur > prev) ? riseA : rel;
                st.store (prev + a * (cur - prev), std::memory_order_relaxed);
            };
            auto smDir = [dirA] (std::atomic<float>& st, float cur) noexcept
            {
                const float prev = st.load (std::memory_order_relaxed);
                st.store (prev + dirA * (cur - prev), std::memory_order_relaxed);
            };
            for (int b = 0; b < 3; ++b)
            {
                const double avgE = 0.5 * (eL[b] + eR[b]) * invN;
                const float dbVal = avgE <= 1.0e-10 ? -96.0f : std::max (-96.0f, (float) (10.0 * std::log10 (avgE)));
                sm (bandDb[b], dbVal, true);
                if (avgE > 1.0e-8)
                {
                    const double tot = eL[b] + eR[b] + 1.0e-24;
                    const float pan  = (float) std::clamp ((eR[b] - eL[b]) / tot, -1.0, 1.0);
                    const float corr = (float) std::clamp (eLR[b] / std::sqrt (eL[b] * eR[b] + 1.0e-30), -1.0, 1.0);
                    const double midE  = std::max (0.0, 0.25 * (eL[b] + eR[b] + 2.0 * eLR[b]));
                    const double sideE = std::max (0.0, 0.25 * (eL[b] + eR[b] - 2.0 * eLR[b]));
                    const float wid  = (float) std::clamp (std::sqrt (sideE / (midE + sideE + 1.0e-24)), 0.0, 1.0);
                    smDir (bandPan[b], pan);
                    smDir (bandWidth[b], wid);
                    smDir (bandCorr[b], corr);
                }
                else
                {
                    bandPan[b].store (bandPan[b].load (std::memory_order_relaxed) * (1.0f - rel), std::memory_order_relaxed);
                    bandWidth[b].store (bandWidth[b].load (std::memory_order_relaxed) * (1.0f - rel), std::memory_order_relaxed);
                    const float pCr = bandCorr[b].load (std::memory_order_relaxed);
                    bandCorr[b].store (pCr + rel * (1.0f - pCr), std::memory_order_relaxed);
                }
            }
            const float invW = arcWeightSum > 0.0f ? (1.0f / arcWeightSum) : 0.0f;
            for (int s = 0; s < 9; ++s)
            {
                const float avgA = arcAcc[s] * invW;
                // Softer -58..-8 dBFS normalization window keeps quiet passages & dynamic classical recordings visible
                const float norm = avgA <= 1.0e-6f ? 0.0f : std::clamp ((20.0f * std::log10 (avgA) + 58.0f) / 50.0f, 0.0f, 1.0f);
                sm (stageArc[s], norm, true);
            }
        }
        float aLo = 0.032f, aHi = 0.19f;
        int   microLen = 120;
        float lp1L = 0.0f, lp1R = 0.0f, lp2L = 0.0f, lp2R = 0.0f;
        double eL[3] = {}, eR[3] = {}, eLR[3] = {};
        float arcAcc[9] = {};
        float uL2 = 0.0f, uR2 = 0.0f, uLR = 0.0f;
        int   uCnt = 0;
        float arcWeightSum = 0.0f;
        std::atomic<float> bandDb[3]    { -96.0f, -96.0f, -96.0f };
        std::atomic<float> bandPan[3]   { 0.0f, 0.0f, 0.0f };
        std::atomic<float> bandWidth[3] { 0.0f, 0.0f, 0.0f };
        std::atomic<float> bandCorr[3]  { 1.0f, 1.0f, 1.0f };
        std::atomic<float> stageArc[9]  { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    } liveStageMeter;

    mutable juce::CriticalSection xrayLock;
    uint64_t cachedXRayKey = 0;
    xtc::xray::Report cachedXRayReport;
    struct RoomCache      // not inside the processor itself: 13 kB
    {
        uint64_t fullKey = 0, nowKey = 0, earlierKey = 0;
        xtc::roomeq::FullRangeRoomCurve full;
        xtc::xray::RoomBaselineSnapshot now, earlier;
    };
    const std::unique_ptr<RoomCache> roomCache { std::make_unique<RoomCache>() };
    uint64_t roomDiagnosisKey (float speakerHalfAngleDeg, float speakerDistCm, const xtc::miccal::DualMicCal& cal);
    bool findEarlierSitting (xtc::meas::RoomHistorySitting& out);
    xtc::xray::RoomBaselineSnapshot getEarlierRoomSnapshot();
    std::atomic<int64_t> lastAudioBlockMs { 0 };
    std::atomic<uint32_t> maxBlockProcUs { 0 }, blockOverruns { 0 };
    std::atomic<bool> hostBypassActive { false };
    uint32_t cachedHostPid = 0;
    uint32_t cachedInstanceId = 0;
    char cachedHostName[48] = {};
    xtc::bridge::SharedTelemetryMap engineTelemetryOut;
    mutable juce::CriticalSection externalTelemetryLock;
    mutable xtc::bridge::SharedTelemetryMap externalTelemetryIn;
    int telemetrySampleAccum = 0;

    // Cross-session 120 Hz optical head-tracking shared memory + hold/glide audio state:
    //   headTrackAudioShm: read-only lock-free mapping dedicated exclusively to audio/designer read (never closed at runtime)
    //   headTrackCtrlShm:  writable GUI/control mapping protected by htCtrlLock
    mutable juce::CriticalSection profileLock;
    void applyProfileHeadTrackState (const xtc::profiles::ProfileHeadTrack& ht);
    mutable juce::CriticalSection htCtrlLock;
    mutable juce::SpinLock seatIdCacheLock;
    std::string seatEarsIdSnapshot;
    int64_t seatEarsStampSnapshot = 0;
    xtc::ht::HeadTrackSharedMap headTrackAudioShm;
    mutable xtc::ht::HeadTrackSharedMap headTrackCtrlShm;
    bool readOrInitControlBlock (const xtc::ht::PersistedConfig& pcfg, xtc::ht::ControlBlock& ctrl) const;
    void pollIdleHeadTrackTelemetry() noexcept;
    void pollHeadTrackRoomVision() noexcept;
    std::string earsFileId();                         // content id of the active ear file (cached by its time and size)
    bool webcamElsewhere() const;
    bool webcamStands() const;
    float webcamAspect() const;
    void rememberSeatZero (const xtc::ht::PersistedConfig& zero, const std::string& folder);
    std::string seatEarsId;
    int64_t seatEarsStamp = 0, seatCheckedMs = 0;
    uint32_t seatPendingToken = 0;                    // recenter token whose zero becomes the measured seat
    int64_t  seatPendingSinceMs = 0;
    bool restoringSeat = false;
    SeatZeroState seatState;
    std::atomic<bool> htConfigEnabled { false };
    std::atomic<uint32_t> cfgZeroSeq { 0 };           // even-seq lock-free snapshot guard for cfgZero* + cfgScale
    std::atomic<bool> cfgHasZero { false };
    std::atomic<bool> cfgZeroWriting { false };       // one writer at a time: the panel's thread or the worker
    std::atomic<float> cfgZeroCx { 0.5f }, cfgZeroCy { 0.5f }, cfgZeroFaceW { 0.18f }, cfgScale { 1.0f };
    bool profilesHealedOnce = false;
    void publishCfgZero (const xtc::ht::PersistedConfig& pcfg) noexcept
    {
        // The only way to these values. Never called by the audio thread, which only reads them and never waits
        while (cfgZeroWriting.exchange (true, std::memory_order_acquire))
            std::this_thread::yield();
        cfgZeroSeq.fetch_add (1u, std::memory_order_acq_rel);       // odd: being written
        std::atomic_thread_fence (std::memory_order_seq_cst);
        cfgZeroCx.store    (pcfg.zeroCx, std::memory_order_relaxed);
        cfgZeroCy.store    (pcfg.zeroCy, std::memory_order_relaxed);
        cfgZeroFaceW.store (pcfg.zeroFaceW, std::memory_order_relaxed);
        cfgScale.store     (pcfg.acousticScaleFactor, std::memory_order_relaxed);
        cfgHasZero.store   (pcfg.hasZero && pcfg.zeroFaceW > 0.02f, std::memory_order_relaxed);
        std::atomic_thread_fence (std::memory_order_seq_cst);
        cfgZeroSeq.fetch_add (1u, std::memory_order_acq_rel);
        cfgZeroWriting.store (false, std::memory_order_release);
    }
    std::atomic<float> cfgSpeakerHalfAngleDeg { xtc::ht::kDefaultSpeakerHalfAngleDeg };
    std::atomic<float> cfgSpeakerDistCm       { xtc::ht::kDefaultSpeakerDistCm };
    std::atomic<bool>  cfgSpeakerGeomManual   { false };
    std::atomic<bool>  speakerGeomSetInSession { false };
    std::atomic<bool> simPoseEnabled { false };
    std::atomic<float> simXCm { 0.0f }, simYCm { 0.0f }, simZCm { 0.0f }, simYawDeg { 0.0f };

    std::atomic<bool>  liveHtOn { false }, liveHtLocked { false };
    std::atomic<float> liveTrackXCm { 0.0f }, liveTrackYCm { 0.0f }, liveTrackZCm { 0.0f }, liveTrackYawDeg { 0.0f };
    std::atomic<float> liveTrackDelayUs { 0.0f }, liveTrackFps { 0.0f };
    int64_t lastValidPoseMs = 0;
    int64_t lastYFrameMs = 0;
    float   prevRawYCm = 0.0f;
    bool    hasPrevRawY = false;
    xtc::ht::ControlBlock cachedAudioCtrl {};
    bool    hasCachedAudioCtrl = false;
    float   heldXCm = 0.0f, heldYCm = 0.0f, heldYVel = 0.0f, heldZCm = 0.0f, heldYawDeg = 0.0f, heldRoomYawDeg = 0.0f;
    bool    hasSentPose = false, sentHiBand = false, sentAlign = false;
    float   sentXCm = 0.0f, sentYCm = 0.0f, sentZCm = 0.0f, sentYawDeg = 0.0f;
    bool    hasSentWavefront = false;
    float   sentWaveXCm = 0.0f, sentWaveZCm = 0.0f;
    float   sentSpkHalfAngle = xtc::ht::kDefaultSpeakerHalfAngleDeg, sentSpkDistCm = xtc::ht::kDefaultSpeakerDistCm;
    float   cameraDistCm = 90.0f;            // the webcam's distance from the zero, for the head's rotation in the room (audio thread)

    xtc::habits::ListeningHabits listeningHabits;      // only what is not in the file yet
    bool    habitsLoaded = false, habitsDirty = false;
    int64_t lastHabitSampleMs = 0, lastHabitSaveMs = 0;

    xtc::dyn::DynamicSideConvolver dynamicConvolver;
    xtc::dyn::SpeakerWavefrontTracker wavefrontTracker;
    xtc::dyn::DynamicSideConvolver bassConvolver;           // v1.14.0 directional 90-350 Hz upper bass branch
    xtc::dyn::SpeakerWavefrontTracker bassTracker;
    xtc::dyn::DynamicSideConvolver subConvolver;            // v1.14.0 omnidirectional <90 Hz sub-bass branch (yields first in limiter)
    xtc::dyn::SpeakerWavefrontTracker subTracker;
    juce::AudioBuffer<float> bassBuf;
    juce::AudioBuffer<float> subBuf;
    void setEnginePose (float xCm, float zCm, float yawDeg, bool hiBand, bool align, float yCm = 0.0f, bool bypassHysteresis = false) noexcept;
    int borrowedLookahead = 0;   // samples taken from the (empty) start of the side filters for the low-only alignment
    std::atomic<bool> splitBassPreDelay { false };   // v1.9.0: true when bassConvolver runs full-pre-delay hLo -> causal bassTracker
    std::atomic<bool> subBandEnabled { false };      // v1.14.0: true in live audio engine (2-band Sub-First limiter)
    std::atomic<uint64_t> bankCommitSeq { 0 };       // even/odd lock-free fence for atomic 4-convolver bank commits
    std::atomic<int> pendingXtcDelaySamples { 0 };
    int appliedXtcDelaySamples = 0;
    int delayXfadeRem = 0, delayXfadeFrom = 0, delayXfadeTo = 0;
    int dryDelayApplied = 0, dryDelayXfadeRem = 0, dryDelayXfadeFrom = 0, dryDelayXfadeTo = 0;
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::None> centreDelay { 1 << 13 };
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::None> sideRefDelay { 1 << 13 };
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::None> bypassDelay { 1 << 16 };
    juce::SmoothedValue<float> outGain;
    LookaheadLimiter limiter;
    std::atomic<float> limiterGainDb { 0.0f }, bassShare { 1.0f };

    std::atomic<bool> dirty { true };
    std::atomic<double> currentSampleRate { 0.0 };
    std::atomic<double> displaySampleRate { 0.0 };
    std::atomic<int> reportedLatencySamples { 456 };
    int maxBlock = 512;
    bool prepared = false;
    bool audioChainPrepared = false;
    double cachedGuiCenterRate = 0.0;
    std::vector<float> cachedGuiCenterHd, cachedGuiCenterHdR, cachedGuiCenterHdBass, cachedGuiCenterHdBassR;
    int  fullSilentSamples = 0, sideSilentSamples = 0;
    bool engineSleeping = false, convolverSleeping = false;
    std::atomic<double> tailSeconds { 0.1 };

    std::string getCurrentEarsFingerprint() const;

    mutable juce::SpinLock curveLock;
    Curves curves;
    LiveVerifyRecord liveVerifyRecord;
    std::vector<PoseAnchorPoint> activePoseAnchors;
    std::atomic<int> curveVersion { 0 };
    std::atomic<int> liveVerifyVersion { 0 };
    mutable juce::CriticalSection micCalLock;
    xtc::miccal::DualMicCal micCal;
    int64_t micCalStamp = 0;
    std::atomic<int> micCalVersion { 0 };
    std::atomic<uint32_t> myEarsMicCalMask  { 0 };
    std::atomic<uint64_t> myEarsMicCalHashL { 0 };
    std::atomic<uint64_t> myEarsMicCalHashR { 0 };

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (ClearXtcProcessor)
};
