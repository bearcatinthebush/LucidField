#include "PluginProcessor.h"
#include "PluginEditor.h"
#include "AppUpdater.h"
#include "MeasureAudio.h"

namespace
{
const char* kParamIds[] = { "output" };

constexpr double kWideEnvelopeDb = 6.0;
constexpr double kWideFloorDb    = 9.0;   // matches xtc::kFineFloorDb (-9 dB asymmetric floor, +6 dB ceiling unchanged)
constexpr double kBassEnvelopeDb = 12.0;

constexpr const char* kMyEarsFileName        = "LucidField-my-ears.xtch";
constexpr const char* kLegacyMyEarsFileName  = "ClearXTC-my-ears.xtch";
constexpr const char* kMeasuringFileName     = "LucidField-measuring.flag";
constexpr const char* kCompareFileName       = "LucidField-compare-off.flag";
constexpr const char* kPhaseGuardFileName    = "LucidField-guard.txt";
constexpr const char* kDualZoneFileName      = "LucidField-dualzone.flag";
constexpr const char* kRoomHistoryFileName   = "room-history.bin";
constexpr const char* kRoomBaselineFileName  = "LucidField-room-baseline.bin";
constexpr const char* kCandidateAbFileName   = "LucidField-candidate-ab.txt";
constexpr const char* kCandidateEarsPrefix   = "LucidField-candidate-";   // + <hex>.xtch, a copy the audio engine can read
constexpr const char* kEngineStatusFileName  = "LucidField-engine.txt";
constexpr const char* kLiveTelemetryFileName = "LucidField-live-v4.bin";
constexpr const char* kHeadTrackMapFileName  = "LucidField-headtrack-v1.bin";
constexpr const char* kHabitsFileName        = "LucidField-habits.txt";
constexpr const char* kFitCacheFileName      = "LucidField-fitcache-v1.bin";
constexpr const char* kGuiCurvesCacheFileName= "LucidField-curves-v1.bin";
constexpr const char* kLiveVerifyResultFileName = "LucidField-live-verify-results.txt";

// Calibrates measured responses for each ear whose microphone file was not yet in use when they were recorded (bakedMask), never twice.
// Returns the ears that are calibrated now
uint32_t applyPendingMicCal (const xtc::miccal::DualMicCal& cal, uint32_t bakedMask, double fs, std::vector<xtc::FrontResponses>& front)
{
    xtc::miccal::DualMicCal pending;
    if (cal.left.valid  && (bakedMask & 1u) == 0u) pending.left  = cal.left;
    if (cal.right.valid && (bakedMask & 2u) == 0u) pending.right = cal.right;
    if (pending.anyValid() && ! front.empty())
        pending.applyToFrontResponses (front, fs);
    return (bakedMask | pending.mask()) & 3u;
}

// The room curve (25-534 Hz) of these responses alone, at the seat where they were taken
xtc::roomeq::CurveSnapshot measuredRoomCurve (const std::vector<xtc::FrontResponses>& front, double fs)
{
    xtc::RoomEqPoseMap map {};
    std::array<float, xtc::kRoomEqBins> target {};
    if (! xtc::extractRoomEqPoseMap (front, fs, 0u, 0.0f, 0.0f, 0.0f, 28.0f, map, nullptr, nullptr, nullptr, nullptr, &target))
        return {};
    xtc::roomeq::PreviewModel model;
    model.load ({ map }, &target);
    return model.evaluate (0.0f, 0.0f, 0.0f, false);
}

juce::String exeName()
{
    return juce::File::getSpecialLocation (juce::File::hostApplicationPath).getFileName();
}

bool cmdLineHasEditPipe()
{
   #if JUCE_WINDOWS
    const auto* cmd = GetCommandLineW();
    return cmd != nullptr && juce::String (cmd).containsIgnoreCase ("--edit-pipe");
   #else
    return false;
   #endif
}

bool isEqualizerApoEditPipeHost()
{
    if (juce::SystemStats::getEnvironmentVariable ("CLEARXTC_ENGINE_STATUS", {}) == "1")
        return false;
    return exeName().equalsIgnoreCase ("EqualizerAPOHost.exe") && cmdLineHasEditPipe();
}

bool isEqualizerApoGuiHost()
{
    if (juce::SystemStats::getEnvironmentVariable ("CLEARXTC_ENGINE_STATUS", {}) == "1")
        return false;
    if (juce::SystemStats::getEnvironmentVariable ("CLEARXTC_FORCE_EQAPO_GUI", {}) == "1")
        return true;
    return exeName().equalsIgnoreCase ("Editor.exe") || isEqualizerApoEditPipeHost();
}

bool inAudioEngine()
{
    if (juce::SystemStats::getEnvironmentVariable ("CLEARXTC_ENGINE_STATUS", {}) == "1")
        return true;
    const auto exe = exeName();
    if (exe.equalsIgnoreCase ("audiodg.exe"))
        return true;
    if (exe.equalsIgnoreCase ("EqualizerAPOHost.exe") && ! cmdLineHasEditPipe())
        return true;
    return false;
}

void clearBadSamples (juce::AudioBuffer<float>& b)
{
    for (int c = 0; c < 2; ++c)
    {
        auto* x = b.getWritePointer (c);
        for (int i = 0, n = b.getNumSamples(); i < n; ++i)
            if (! (std::abs (x[i]) <= 1000.0f))
                x[i] = std::isfinite (x[i]) ? std::copysign (1000.0f, x[i]) : 0.0f;
    }
}

juce::AudioParameterFloatAttributes withUnit (const juce::String& unit, int decimals)
{
    return juce::AudioParameterFloatAttributes()
        .withLabel (unit)
        .withStringFromValueFunction ([unit, decimals] (float v, int) { return juce::String (v, decimals) + " " + unit; })
        .withValueFromStringFunction ([] (const juce::String& s) { return s.getFloatValue(); });
}

inline float energyToDb (float e) noexcept
{
    return e > 1.0e-10f ? 10.0f * std::log10 (e) : -96.0f;
}

inline float ampToDb (float a) noexcept
{
    return a > 1.0e-5f ? 20.0f * std::log10 (a) : -96.0f;
}

bool moveSharedCacheFileOver (const std::string& fromUtf8, const std::string& toUtf8)
{
    std::error_code ec;
    const auto src = std::filesystem::u8path (fromUtf8);
    const auto dst = std::filesystem::u8path (toUtf8);
    std::ifstream in (src, std::ios::binary);
    if (in)
    {
        std::vector<char> bytes ((std::istreambuf_iterator<char> (in)), std::istreambuf_iterator<char>());
        in.close();
        if (! bytes.empty() && xtc::ht::writeBytesResilient (dst, bytes.data(), bytes.size()))
        {
            std::filesystem::remove (src, ec);
            return true;
        }
    }
    const bool moved = xtc::meas::moveFileOver (fromUtf8, toUtf8);
    std::filesystem::remove (src, ec);
    return moved;
}

bool readSharedCacheFile (const std::string& pathUtf8, std::vector<char>& bytes)
{
    return xtc::profiles::readBinaryResilient (std::filesystem::u8path (pathUtf8), bytes) && ! bytes.empty();
}
} // namespace

juce::AudioProcessorValueTreeState::ParameterLayout ClearXtcProcessor::createLayout()
{
    using namespace juce;
    std::vector<std::unique_ptr<RangedAudioParameter>> p;
    p.push_back (std::make_unique<AudioParameterFloat> (ParameterID { "output", 1 }, "Output",
                                                        NormalisableRange<float> (-24.0f, 12.0f, 0.1f), 0.0f, withUnit ("dB", 1)));
    return { p.begin(), p.end() };
}

ClearXtcProcessor::ClearXtcProcessor()
    : AudioProcessor (BusesProperties()
                          .withInput ("Input", juce::AudioChannelSet::stereo(), true)
                          .withOutput ("Output", juce::AudioChannelSet::stereo(), true)),
      juce::Thread ("ClearXTC designer"),
      apvts (*this, nullptr, "PARAMS", createLayout()),
      engineStatusWriter (inAudioEngine()),
      eqApoGuiHost (isEqualizerApoGuiHost()),
      eqApoEditPipeHost (isEqualizerApoEditPipeHost())
{
    setLatencySamples (reportedLatencySamples.load());
   #if JUCE_WINDOWS
    cachedHostPid = (uint32_t) GetCurrentProcessId();
   #endif
    static std::atomic<uint32_t> sNextInstance { 1 };
    cachedInstanceId = (cachedHostPid << 8) ^ (sNextInstance.fetch_add (1, std::memory_order_relaxed) * 2654435761u);
    if (cachedInstanceId == 0)
        cachedInstanceId = 1;
    const auto h = exeName();
    const auto* hu = h.toRawUTF8();
    const size_t hl = std::min (std::strlen (hu), sizeof (cachedHostName) - 1);
    std::memcpy (cachedHostName, hu, hl);
    cachedHostName[hl] = '\0';

    if (engineStatusWriter)
        engineTelemetryOut.open (getLiveTelemetryFile(), true);

    checkHeadTrackBridge();
    checkMeasuringFlag();
    checkCompareFlag();
    checkPhaseGuardFlag();
    checkDualZoneFlag();
    checkMicCalFiles (true);
    checkCandidateAbFile();
    if (eqApoGuiHost)
    {
        if (cfgSpeakerGeomManual.load (std::memory_order_relaxed) || ! tryLoadGuiCurvesCache())
        {
            // Cold cache miss: peek 20-byte XTCH header (<0.1 ms) so frame 0 shows "필터를 계산하고 있어요"
            // instead of flashing "먼저 귀를 재 주세요", and let the background designer thread load & solve.
            const auto f = getMyEarsFile();
            if (f != juce::File() && f.existsAsFile())
            {
                juce::FileInputStream in (f);
                uint32_t hdr[5] = {};
                if (in.openedOk() && in.read (hdr, sizeof (hdr)) == sizeof (hdr)
                    && std::memcmp (&hdr[0], "XTCH", 4) == 0 && hdr[4] > 0 && hdr[4] <= 32)
                {
                    myEarsCount.store ((int) hdr[4], std::memory_order_relaxed);
                }
            }
            dirty = true;
        }
    }
    else
    {
        checkMyEarsFile();
    }
    if (engineStatusWriter)
        publishTelemetry (false, juce::Time::currentTimeMillis());

    for (auto* id : kParamIds)
        apvts.addParameterListener (id, this);
    startThread (juce::Thread::Priority::low);
}

// Waits for the thread that computes the filters, however long its last design takes (a second or two, longer on a busy computer).
// juce's stopThread (2000) killed it after two seconds. A killed thread never gives back the lock it holds, the one of the heap or of
// the environment variables for example, and then the whole program around the plugin stands still for good (seen in a test, 2027-01-01).
// During ExitProcess, Windows terminates worker threads before DLL teardown without clearing JUCE's handle; checking the native OS
// handle directly avoids a 2.2 s hang and Debug jassertfalse while still never calling TerminateThread on an alive designer thread.
static void endDesignerThread (juce::Thread& thread, juce::SpinLock& hLock, void*& nativeHandle)
{
   #if JUCE_WINDOWS
    thread.signalThreadShouldExit();
    thread.notify();
    HANDLE h = nullptr;
    {
        const juce::SpinLock::ScopedLockType sl (hLock);
        if (nativeHandle != nullptr)
            DuplicateHandle (GetCurrentProcess(), (HANDLE) nativeHandle, GetCurrentProcess(),
                             &h, SYNCHRONIZE | THREAD_SET_INFORMATION, FALSE, 0);
    }
    if (h != nullptr)
    {
        if (WaitForSingleObject (h, 100) == WAIT_TIMEOUT)
        {
            SetThreadPriority (h, THREAD_PRIORITY_NORMAL);          // somebody waits for it now
            WaitForSingleObject (h, INFINITE);
        }
        CloseHandle (h);
        if (! thread.waitForThreadToExit (50))
        {
            thread.stopThread (0);   // OS thread is already dead (ExitProcess): clear JUCE's stale handle so ~Thread() never hangs in stopThread(-1)
            return;
        }
    }
    else if (! thread.waitForThreadToExit (100))
    {
        if (const HANDLE fb = OpenThread (SYNCHRONIZE | THREAD_SET_INFORMATION, FALSE,
                                          (DWORD) (juce::pointer_sized_uint) thread.getThreadId()))
        {
            SetThreadPriority (fb, THREAD_PRIORITY_NORMAL);
            while (! thread.waitForThreadToExit (100) && WaitForSingleObject (fb, 0) == WAIT_TIMEOUT) {}
            CloseHandle (fb);
            if (! thread.waitForThreadToExit (50))
            {
                thread.stopThread (0);
                return;
            }
        }
        else
            thread.stopThread (2000);
    }
   #else
    (void) hLock; (void) nativeHandle;
    thread.stopThread (-1);
   #endif
}

ClearXtcProcessor::~ClearXtcProcessor()
{
    if (aliveFlag != nullptr)
        aliveFlag->store (false, std::memory_order_release);
   #if JUCE_WINDOWS
    endDesignerThread (*this, designerHandleLock, designerNativeHandle);
    {
        const juce::SpinLock::ScopedLockType sl (designerHandleLock);
        if (designerNativeHandle != nullptr)
        {
            CloseHandle ((HANDLE) designerNativeHandle);
            designerNativeHandle = nullptr;
        }
    }
   #else
    stopThread (-1);
   #endif
    flushListeningHabits();
    if (engineStatusWriter)
        engineTelemetryOut.unpublish (cachedInstanceId);
    for (auto* id : kParamIds)
        apvts.removeParameterListener (id, this);
}

bool ClearXtcProcessor::isBusesLayoutSupported (const BusesLayout& layouts) const
{
    return layouts.getMainInputChannelSet() == juce::AudioChannelSet::stereo()
        && layouts.getMainOutputChannelSet() == juce::AudioChannelSet::stereo();
}

xtc::Params ClearXtcProcessor::readParams (double sampleRate, const xtc::MeasuredSet* setOverride) const
{
    xtc::Params p;
    p.sampleRate     = sampleRate;
    const bool useCandGeom = (setOverride == &candidateEars) && candHasGeom.load (std::memory_order_relaxed);
    p.halfAngleDeg   = (double) (useCandGeom ? candHalfAngleDeg.load (std::memory_order_relaxed) : getSpeakerHalfAngleDeg());
    p.distanceM      = (double) (useCandGeom ? candDistCm.load (std::memory_order_relaxed) : getSpeakerDistCm()) * 0.01;
    p.measured       = setOverride != nullptr ? setOverride : &myEars;
    p.headModel      = xtc::kMeasuredOriginalIndex;
    p.fitIterations  = xtc::kOwnEarsFitIterations;
    p.maxBoostDb          = kWideEnvelopeDb;
    p.minGainDb           = -kWideFloorDb;
    p.bassEnvelopeDb      = kBassEnvelopeDb;
    p.finePerEar          = true;
    p.enableTrackedHiBand = false;   // the 6-9 kHz extension lowered the side sound by 1-1.6 dB at 5-8 kHz without separating better (2026-12-23)
    p.sideToneMatch       = xtc::kSideToneMatch;
    p.sideNaturalHz       = xtc::kSideNaturalHz;
    p.delay48k            = xtc::Params().delay48k;
    p.roomInvariantMix    = (double) roomInvariantMixVal.load (std::memory_order_relaxed);
    p.synthAnalyticZ      = true;
    p.curvesOnly          = eqApoGuiHost;
    p.fitCachePathUtf8    = getFitCacheFile().getFullPathName().toStdString();
    p.fitCacheMoveFn      = &moveSharedCacheFileOver;
    p.fitCacheReadFn      = &readSharedCacheFile;
    return p;
}

void ClearXtcProcessor::parameterChanged (const juce::String& parameterID, float)
{
    if (parameterID != "output")
        dirty = true;
}

void ClearXtcProcessor::syncDisplaySampleRate (double externalRate) noexcept
{
    if (externalRate < 8000.0 || (! eqApoGuiHost && prepared))
        return;
    const double prevDisp = displaySampleRate.exchange (externalRate, std::memory_order_relaxed);
    double curCurveSr = 0.0;
    {
        const juce::SpinLock::ScopedLockType lock (curveLock);
        curCurveSr = curves.sampleRate;
    }
    if (std::abs (prevDisp - externalRate) > 1.0 && std::abs (curCurveSr - externalRate) > 1.0)
        dirty = true;
}

void ClearXtcProcessor::redesign (bool loadNow)
{
    const juce::ScopedLock sl (designLock);
    if (! loadNow && ! dirty.load())
        return;
    const double liveRate = currentSampleRate.load();
    const bool hasAudioRate = liveRate > 0.0;
    const double extRate = displaySampleRate.load (std::memory_order_relaxed);
    const bool useExtForCurves = ! loadNow
                              && ((eqApoGuiHost && activeEditors.load (std::memory_order_relaxed) > 0) || ! hasAudioRate)
                              && extRate >= 8000.0;

    const bool useCand = candidateAbActive.load (std::memory_order_relaxed) && ! candidateEars.empty();
    const xtc::MeasuredSet& activeSet = useCand ? candidateEars : myEars;
    const double designRate = useExtForCurves ? extRate : (hasAudioRate ? liveRate : (activeSet.gridFs > 0.0 ? activeSet.gridFs : 48000.0));

    dirty = false;
    const auto params = readParams (designRate, &activeSet);
    xtc::Result r;
    const bool active = ! activeSet.empty();
    if (active)
        r = xtc::design (params);
    else
    {
        int s = 1;
        while (designRate > 48000.0 * s * 1.5) s *= 2;
        r.latency = params.delay48k * s;
        r.hd.assign ((size_t) r.latency + 1, 0.0f);
        r.hd[(size_t) r.latency] = 1.0f;
        r.hs = r.hd;
    }

    int scale = 1;
    while (designRate > 48000.0 * scale * 1.5) scale *= 2;
    jassert (r.latency == params.delay48k * scale);
    juce::ignoreUnused (scale);
    jassert (r.hdR.empty() || r.hdR.size() == r.hd.size());

    int spatialPoses = 0;
    std::vector<PoseAnchorPoint> anchors;
    for (const auto& pf : r.poseBank)
    {
        if (xtc::dyn::isOffSeatPose (pf.kind))
        {
            ++spatialPoses;
            if (pf.truePose)
                anchors.push_back ({ pf.kind, pf.xCm, pf.yCm, pf.zCm, pf.synthetic });
        }
    }
    const int numPoseBins = active ? (1 + spatialPoses) : 1;
    activeFilterTaps = active ? (int) r.hd.size() : 0;
    activePoseBins   = numPoseBins;
    tailSeconds      = (double) r.hd.size() / designRate;

    if ((! eqApoGuiHost || audioChainPrepared) && hasAudioRate && std::abs (designRate - liveRate) < 1.0)
    {
        // v1.9.0 Split-Band Disjoint Pre-Delay Recovery:
        //   When r.hdBass is populated (fine own-ear mode with borrowedLookahead > 0):
        //     - h_lo = r.hdBass (<350-600 Hz) keeps FULL 8/12 ms pre-delay (zero early() cut!) -> bassConvolver -> causal bassTracker (base 16)
        //     - h_hi = r.hd - r.hdBass (>350-600 Hz + delta[D]) is strictly 0 on [0..cut-1], so shiftCut loses 0.00e+00 -> wavefrontTracker (base 144)
        //   Otherwise (bypass / fallback), keep the legacy early() + addedBassFilter path.
        const bool useSplit = (borrowedLookahead > 0 && ! r.hdBass.empty() && r.hdBass.size() == r.hd.size());
        auto earlyLegacy = [this] (std::vector<float> h)
        {
            const size_t cut = (size_t) borrowedLookahead, fade = cut / 8;
            if (cut == 0 || h.size() <= cut + fade)
                return h;
            for (size_t i = 0; i < fade; ++i)
                h[cut + i] *= 0.5f - 0.5f * std::cos (juce::MathConstants<float>::pi * ((float) i + 0.5f) / (float) fade);
            h.erase (h.begin(), h.begin() + (std::ptrdiff_t) cut);
            h.resize (h.size() + cut, 0.0f);
            return h;
        };
        auto shiftHi = [this] (const std::vector<float>& hTot, const std::vector<float>& hLo)
        {
            std::vector<float> hHi = hTot;
            for (size_t i = 0; i < hLo.size() && i < hHi.size(); ++i) hHi[i] -= hLo[i];
            const size_t cut = (size_t) borrowedLookahead;
            if (cut > 0 && hHi.size() > cut)
            {
                hHi.erase (hHi.begin(), hHi.begin() + (std::ptrdiff_t) cut);
                hHi.resize (hHi.size() + cut, 0.0f);
            }
            return hHi;
        };
        std::vector<xtc::dyn::PoseFilterTapSet> bank, bassBank, subBank;
        bank.reserve (1 + r.poseBank.size());
        bassBank.reserve (1 + r.poseBank.size());
        subBank.reserve (1 + r.poseBank.size());
        auto splitSubAndUpper = [designRate] (const std::vector<float>& bFullL, const std::vector<float>& bFullR,
                                              xtc::dyn::PoseFilterTapSet& outUp, xtc::dyn::PoseFilterTapSet& outSub)
        {
            const bool same = (&bFullL == &bFullR) || (bFullL == bFullR);
            outSub.hd  = xtc::splitSubBassFilter (bFullL, designRate);
            outSub.hdR = same ? outSub.hd : xtc::splitSubBassFilter (bFullR, designRate);
            outUp.hd.resize (bFullL.size());
            for (size_t i = 0; i < bFullL.size(); ++i)
                outUp.hd[i] = bFullL[i] - (i < outSub.hd.size() ? outSub.hd[i] : 0.0f);
            if (same)
                outUp.hdR = outUp.hd;
            else
            {
                outUp.hdR.resize (bFullR.size());
                for (size_t i = 0; i < bFullR.size(); ++i)
                    outUp.hdR[i] = bFullR[i] - (i < outSub.hdR.size() ? outSub.hdR[i] : 0.0f);
            }
        };
        {
            const auto& rHdR     = r.hdR.empty()     ? r.hd     : r.hdR;
            const auto& rHdBassR = r.hdBassR.empty() ? r.hdBass : r.hdBassR;
            xtc::dyn::PoseFilterTapSet center, bCenter, sCenter;
            center.kind = bCenter.kind = sCenter.kind = xtc::dyn::kPoseCenter;
            if (useSplit)
            {
                center.hd   = shiftHi (r.hd,  r.hdBass);
                center.hdR  = shiftHi (rHdR,  rHdBassR);
                splitSubAndUpper (r.hdBass, rHdBassR, bCenter, sCenter);
            }
            else
            {
                center.hd   = earlyLegacy (r.hd);
                center.hdR  = earlyLegacy (rHdR);
                // Non-split fallback: bassTracker runs at wfBaseDelay (no borrowedLookahead), so keep unshifted r.latency!
                const auto bFullL = xtc::addedBassFilter (r.hd, r.latency, designRate);
                const auto bFullR = (&rHdR == &r.hd) ? bFullL : xtc::addedBassFilter (rHdR, r.latency, designRate);
                splitSubAndUpper (bFullL, bFullR, bCenter, sCenter);
            }
            bank.push_back (std::move (center));
            bassBank.push_back (std::move (bCenter));
            subBank.push_back (std::move (sCenter));
        }
        for (const auto& pf : r.poseBank)
        {
            if ((int) bank.size() >= xtc::dyn::kMaxPoseBins) break;
            if (pf.hd.empty()) continue;
            const auto& pHdR     = pf.hdR.empty()     ? pf.hd     : pf.hdR;
            const auto& pHdBassR = pf.hdBassR.empty() ? pf.hdBass : pf.hdBassR;
            xtc::dyn::PoseFilterTapSet item, bItem, sItem;
            item.kind = bItem.kind = sItem.kind = pf.kind;
            item.xCm  = bItem.xCm  = sItem.xCm  = pf.xCm;
            item.yCm  = bItem.yCm  = sItem.yCm  = pf.yCm;
            item.zCm  = bItem.zCm  = sItem.zCm  = pf.zCm;
            item.yawDeg = bItem.yawDeg = sItem.yawDeg = pf.yawDeg;
            item.truePose = bItem.truePose = sItem.truePose = pf.truePose;
            if (useSplit && pf.hdBass.size() == pf.hd.size())
            {
                item.hd   = shiftHi (pf.hd, pf.hdBass);
                item.hdR  = shiftHi (pHdR,  pHdBassR);
                splitSubAndUpper (pf.hdBass, pHdBassR, bItem, sItem);
            }
            else
            {
                item.hd   = earlyLegacy (pf.hd);
                item.hdR  = earlyLegacy (pHdR);
                const auto bFullL = xtc::addedBassFilter (pf.hd, r.latency, designRate);
                const auto bFullR = (&pHdR == &pf.hd) ? bFullL : xtc::addedBassFilter (pHdR, r.latency, designRate);
                splitSubAndUpper (bFullL, bFullR, bItem, sItem);
            }
            bank.push_back (std::move (item));
            bassBank.push_back (std::move (bItem));
            subBank.push_back (std::move (sItem));
        }
        // Stage all 3 convolver banks into idle slots BEFORE publishing, then commit atomically under bankCommitSeq
        // so dynamicConvolver, bassConvolver, subConvolver, splitBass, and centreDelay swap on the exact same sample!
        const int sMain = dynamicConvolver.stagePoseBank (bank, nullptr, r.latency, -1, useSplit);
        const int sBass = bassConvolver.stagePoseBank (bassBank, &dynamicConvolver, r.latency, sMain, useSplit);
        const int sSub  = subConvolver.stagePoseBank  (subBank,  &dynamicConvolver, r.latency, sMain, useSplit);
        bankCommitSeq.fetch_add (1ull, std::memory_order_seq_cst);   // odd: pause audio swap boundary during ~20 ns publish
        dynamicConvolver.commitStagedBank (sMain);
        bassConvolver.commitStagedBank (sBass);
        subConvolver.commitStagedBank (sSub);
        splitBassPreDelay.store (useSplit, std::memory_order_release);
        subBandEnabled.store (true, std::memory_order_release);
        pendingXtcDelaySamples.store (r.latency, std::memory_order_release);
        bankCommitSeq.fetch_add (1ull, std::memory_order_seq_cst);   // even: all 3 banks + delay ready atomically
    }
    roomEqPoseCount.store ((int) activeSet.roomEqPoses.size(), std::memory_order_relaxed);

    Curves c;
    c.f = r.freqs; c.spkD = r.spkD; c.spkDR = r.spkDR; c.match = r.sideMatch;
    c.sep = r.separation; c.sepWorst = r.sepWorst; c.ref = r.stereoRef;
    const int limLat = (audioChainPrepared && ! useExtForCurves)
                     ? (wavefrontTracker.getBaseLatency() - borrowedLookahead + limiter.getLatency())
                     : std::max (2, (int) std::round (1.5e-3 * designRate));
    c.latency     = r.latency + limLat;
    c.numPlants   = r.numPlants;
    c.numMeasured = (int) activeSet.subjects.size();
    c.activeTaps  = activeFilterTaps.load();
    c.numPoseBins = numPoseBins;
    c.sampleRate  = designRate;
    if (! prepared || (hasAudioRate && std::abs (designRate - liveRate) < 1.0 && c.latency != reportedLatencySamples.load (std::memory_order_relaxed)))
    {
        const int newLat = c.latency;
        reportedLatencySamples.store (newLat, std::memory_order_release);
        auto* mm = juce::MessageManager::getInstanceWithoutCreating();
        if (! prepared || engineStatusWriter || mm == nullptr || mm->isThisTheMessageThread())
            setLatencySamples (newLat);
        else
        {
            auto alive = aliveFlag;
            juce::MessageManager::callAsync ([this, alive, newLat] ()
            {
                if (alive != nullptr && alive->load (std::memory_order_acquire))
                    setLatencySamples (newLat);
            });
        }
    }
    if (active && ! useCand)
    {
        cachedGuiCenterRate    = designRate;
        cachedGuiCenterHd      = r.hd;
        cachedGuiCenterHdR     = r.hdR;
        cachedGuiCenterHdBass  = r.hdBass;
        cachedGuiCenterHdBassR = r.hdBassR;
    }
    const int64_t measMsForCache = myEarsMeasuredEpochMs.load (std::memory_order_relaxed);
    const uint64_t cacheStaticKey = (active && ! useCand) ? computeGuiCurvesStaticKey (designRate) : 0;
    if (cacheStaticKey != 0)
    {
        saveGuiCurvesCache (cacheStaticKey, measMsForCache, c, anchors,
                            r.hd, r.hdR, r.hdBass, r.hdBassR, (int) activeSet.roomEqPoses.size());
    }

    {
        const juce::SpinLock::ScopedLockType lock (curveLock);
        curves = std::move (c);
        activePoseAnchors = std::move (anchors);
    }
    ++curveVersion;
}

ClearXtcProcessor::Curves ClearXtcProcessor::getCurves() const
{
    const juce::SpinLock::ScopedLockType lock (curveLock);
    return curves;
}

ClearXtcProcessor::ClosedLoopInfo ClearXtcProcessor::getClosedLoopInfo() const
{
    const juce::SpinLock::ScopedLockType lock (curveLock);
    return closedLoopInfo;
}

juce::File ClearXtcProcessor::getLiveVerifyResultFile()
{
    return getSignalFolder().getChildFile (kLiveVerifyResultFileName);
}

std::string ClearXtcProcessor::getCurrentEarsFingerprint() const
{
    const auto f = getMyEarsFile();
    if (f == juce::File() || ! f.existsAsFile())
        return {};
    const int64_t diskStamp = f.getLastModificationTime().toMilliseconds() * 31 + f.getSize();
    {
        const juce::SpinLock::ScopedLockType sl (seatIdCacheLock);
        if (! seatEarsIdSnapshot.empty() && seatEarsStampSnapshot == diskStamp)
            return seatEarsIdSnapshot;
    }
    return xtc::ht::computeEarsFileIdUtf8 (f.getFullPathName().toStdString());
}

ClearXtcProcessor::LiveVerifyRecord ClearXtcProcessor::getLiveVerifyRecord() const
{
    if (candidateAbActive.load (std::memory_order_relaxed))
        return {};
    const juce::SpinLock::ScopedLockType lock (curveLock);
    return liveVerifyRecord;
}

void ClearXtcProcessor::refreshLiveVerifyRecord()
{
    LiveVerifyRecord found {};
    const std::string earsId = getCurrentEarsFingerprint();
    if (! earsId.empty())
    {
        const auto vf = getLiveVerifyResultFile();
        std::string rawUtf8;
        if (vf.existsAsFile() && xtc::ht::readTextFileResilient (vf.getFullPathName().toStdString(), rawUtf8))
        {
            juce::StringArray lines;
            lines.addLines (juce::String::fromUTF8 (rawUtf8.c_str()));
            for (const auto& raw : lines)
            {
                const auto ln = raw.trim();
                if (ln.isEmpty() || ln.startsWithChar ('#')) continue;
                xtc::ht::TextIn iss (ln.toStdString());
                int ver = 0, dbI = 0, apI = 1, rmMode = 0, taps = 0;
                int64_t ts = 0;
                std::string id;
                float b100[3] {}, b6[3] {}, c100 = 0.0f, c6 = 0.0f;
                bool parsed = false;
                if (iss >> ver >> id >> dbI >> apI)
                {
                    auto readFloats = [&] ()
                    {
                        std::string tok[8];
                        for (int k = 0; k < 8; ++k)
                            if (! (iss >> tok[k])) return false;
                        return xtc::ht::readFloat (tok[0], b100[0]) && xtc::ht::readFloat (tok[1], b100[1]) && xtc::ht::readFloat (tok[2], b100[2])
                            && xtc::ht::readFloat (tok[3], b6[0])   && xtc::ht::readFloat (tok[4], b6[1])   && xtc::ht::readFloat (tok[5], b6[2])
                            && xtc::ht::readFloat (tok[6], c100)    && xtc::ht::readFloat (tok[7], c6);
                    };
                    if (ver == 2 || ver == 3)
                        parsed = (bool) (iss >> rmMode >> taps >> ts) && readFloats();
                    else if (ver == 1)
                    {
                        rmMode = 0;
                        parsed = (bool) (iss >> taps >> ts) && readFloats();
                    }
                }
                // Only accept standard-latency records (dbI == 0) measured without the high-band extension of versions
                // 1.5 to 1.17 (apI == 0) and without legacy 3D Room EQ (rmMode == 0)
                if (parsed && id == earsId && dbI == 0 && apI == 0 && rmMode == 0
                    && std::isfinite (b100[0]) && std::isfinite (b100[1]) && std::isfinite (b100[2])
                    && std::isfinite (b6[0])   && std::isfinite (b6[1])   && std::isfinite (b6[2])
                    && std::isfinite (c100)    && std::isfinite (c6))
                {
                    found.valid      = true;
                    found.measuredMs = ts;
                    found.activeTaps = taps;
                    for (int i = 0; i < 3; ++i) { found.band100[i] = b100[i]; found.band6[i] = b6[i]; }
                    found.core100    = c100;
                    found.core6      = c6;
                    break;
                }
            }
        }
    }
    bool changed = false;
    {
        const juce::SpinLock::ScopedLockType lock (curveLock);
        changed = (liveVerifyRecord.valid != found.valid)
               || (liveVerifyRecord.measuredMs != found.measuredMs)
               || (liveVerifyRecord.activeTaps != found.activeTaps)
               || std::abs (liveVerifyRecord.band100[0] - found.band100[0]) > 0.01f
               || std::abs (liveVerifyRecord.band100[1] - found.band100[1]) > 0.01f
               || std::abs (liveVerifyRecord.band100[2] - found.band100[2]) > 0.01f
               || std::abs (liveVerifyRecord.band6[0]   - found.band6[0])   > 0.01f
               || std::abs (liveVerifyRecord.band6[1]   - found.band6[1])   > 0.01f
               || std::abs (liveVerifyRecord.band6[2]   - found.band6[2])   > 0.01f
               || std::abs (liveVerifyRecord.core100    - found.core100)    > 0.01f
               || std::abs (liveVerifyRecord.core6      - found.core6)      > 0.01f;
        liveVerifyRecord = found;
    }
    if (changed)
        liveVerifyVersion.fetch_add (1, std::memory_order_release);
}

bool ClearXtcProcessor::saveLiveVerifyRecord (const LiveVerifyRecord& rec)
{
    if (! rec.valid) return false;
    const std::string earsId = getCurrentEarsFingerprint();
    if (earsId.empty()) return false;

    LiveVerifyRecord toSave = rec;
    if (toSave.activeTaps <= 0)
        toSave.activeTaps = activeFilterTaps.load (std::memory_order_relaxed);
    if (toSave.measuredMs <= 0)
        toSave.measuredMs = juce::Time::currentTimeMillis();

    auto fmtLine = [&] (const std::string& id, const LiveVerifyRecord& r)
    {
        xtc::ht::TextOut out;
        out << "2 " << id << " 0 0 0 " << r.activeTaps << ' ' << (long long) r.measuredMs
            << std::fixed << std::setprecision (2)
            << ' ' << r.band100[0] << ' ' << r.band100[1] << ' ' << r.band100[2]
            << ' ' << r.band6[0]   << ' ' << r.band6[1]   << ' ' << r.band6[2]
            << ' ' << r.core100    << ' ' << r.core6;
        return juce::String (out.str());
    };

    juce::StringArray outLines;
    outLines.add ("# LucidField live-verify results v2");
    outLines.add (fmtLine (earsId, toSave));

    const auto vf = getLiveVerifyResultFile();
    std::string prevRaw;
    if (vf.existsAsFile() && xtc::ht::readTextFileResilient (vf.getFullPathName().toStdString(), prevRaw))
    {
        juce::StringArray prev;
        prev.addLines (juce::String::fromUTF8 (prevRaw.c_str()));
        for (const auto& raw : prev)
        {
            if (outLines.size() >= 17) break;
            const auto ln = raw.trim();
            if (ln.isEmpty() || ln.startsWithChar ('#')) continue;
            xtc::ht::TextIn iss (ln.toStdString());
            int ver = 0, dbI = 0, apI = 1, rmMode = 0;
            std::string id;
            if ((iss >> ver >> id >> dbI >> apI) && (ver == 1 || ver == 2 || ver == 3))
            {
                if (ver >= 2 && ! (iss >> rmMode)) continue;
                if (id == earsId && dbI == 0 && apI == 0 && rmMode == 0)
                    continue;
                outLines.add (ln);
            }
        }
    }
    const bool wrote = writeSignalFile (vf, outLines.joinIntoString ("\n") + "\n");
    {
        const juce::SpinLock::ScopedLockType lock (curveLock);
        liveVerifyRecord = toSave;
    }
    liveVerifyVersion.fetch_add (1, std::memory_order_release);
    return wrote;
}

bool ClearXtcProcessor::clearClosedLoopRefinement()
{
    const auto f = getMyEarsFile();
    if (f == juce::File() || ! f.existsAsFile())
        return false;
    if (! xtc::meas::stripClosedLoopTrailer (f.getFullPathName().toStdString(), xtc::meas::moveFileOver))
        return false;
    syncActiveEarProfile();
    bumpEarsStamp();
    checkMyEarsFile (true);
    return true;
}

juce::File ClearXtcProcessor::getMyEarsFile()
{
    for (const char* key : { "LUCIDFIELD_MYEARS_FILE", "CLEARXTC_MYEARS_FILE" })
    {
        const auto env = juce::SystemStats::getEnvironmentVariable (key, {});
        if (env.isNotEmpty())
            return juce::File (env);
    }
    auto pickInDir = [] (const juce::File& dir) -> juce::File
    {
        const auto primary = dir.getChildFile (kMyEarsFileName);
        if (primary.existsAsFile())
            return primary;
        const auto legacy = dir.getChildFile (kLegacyMyEarsFileName);
        if (legacy.existsAsFile())
            return legacy;
        return primary;
    };
   #if JUCE_WINDOWS
    const auto cfg = juce::WindowsRegistry::getValue (R"(HKEY_LOCAL_MACHINE\SOFTWARE\EqualizerAPO\ConfigPath)");
    if (cfg.isNotEmpty() && juce::File (cfg).isDirectory())
        return pickInDir (juce::File (cfg));
    const auto eqXtDir = juce::File::getSpecialLocation (juce::File::userApplicationDataDirectory)
                             .getParentDirectory().getChildFile ("Local").getChildFile ("EqualizerAPO-XT").getChildFile ("config");
    if (eqXtDir.getChildFile ("config.txt").existsAsFile())
        return pickInDir (eqXtDir);
   #endif
    // Standalone app & DAW VST3 hosts without Equalizer APO: store in dedicated ears/ subfolder apart from signal flags
    return pickInDir (getSignalFolder().getChildFile ("ears"));
}

juce::File ClearXtcProcessor::getSignalFolder()
{
    for (const char* key : { "LUCIDFIELD_SIGNAL_DIR", "CLEARXTC_SIGNAL_DIR" })
    {
        const auto dir = juce::SystemStats::getEnvironmentVariable (key, {});
        if (dir.isNotEmpty())
            return juce::File (dir);
    }
    for (const char* key : { "LUCIDFIELD_MYEARS_FILE", "CLEARXTC_MYEARS_FILE" })
    {
        const auto ears = juce::SystemStats::getEnvironmentVariable (key, {});
        if (ears.isNotEmpty())
            return juce::File (ears).getParentDirectory();
    }
    return juce::File::getSpecialLocation (juce::File::commonApplicationDataDirectory).getChildFile ("LucidField");
}

bool ClearXtcProcessor::writeSignalFile (const juce::File& file, const juce::String& text)
{
    if (file == juce::File() || ! file.getParentDirectory().createDirectory())
        return false;
    return xtc::ht::writeBytesResilient (std::filesystem::u8path (file.getFullPathName().toStdString()),
                                         text.toRawUTF8(), text.getNumBytesAsUTF8());
}

juce::File ClearXtcProcessor::getMeasuringFlagFile() { return getSignalFolder().getChildFile (kMeasuringFileName); }
juce::File ClearXtcProcessor::getCompareFlagFile()   { return getSignalFolder().getChildFile (kCompareFileName); }
juce::File ClearXtcProcessor::getPhaseGuardFile()    { return getSignalFolder().getChildFile (kPhaseGuardFileName); }
juce::File ClearXtcProcessor::getDualZoneFile()      { return getSignalFolder().getChildFile (kDualZoneFileName); }
juce::File ClearXtcProcessor::getCandidateAbFile()   { return getSignalFolder().getChildFile (kCandidateAbFileName); }

uint64_t ClearXtcProcessor::roomDiagnosisKey (float spkAng, float spkDist, const xtc::miccal::DualMicCal& mcSnap)
{
    uint64_t key = 1469598103934665603ull;
    auto mix = [&] (uint64_t v) noexcept { key = (key ^ v) * 1099511628211ull; };
    {
        const juce::ScopedLock slChk (myEarsCheckLock);
        mix ((uint64_t) myEarsTime.toMilliseconds());
        mix ((uint64_t) myEarsSize);
        mix ((uint64_t) myEarsHistTime.toMilliseconds());
        mix ((uint64_t) myEarsHistSize);
    }
    mix ((uint64_t) std::llround ((double) spkAng * 20.0));
    mix ((uint64_t) std::llround ((double) spkDist * 2.0));
    mix ((uint64_t) myEarsCount.load (std::memory_order_relaxed));
    mix ((uint64_t) roomHistoryCount.load (std::memory_order_relaxed));
    mix ((uint64_t) mcSnap.mask());
    mix (mcSnap.hashL());
    mix (mcSnap.hashR());
    return key == 0 ? 1 : key;
}

xtc::xray::Report ClearXtcProcessor::getRoomXRayReport()
{
    if (! myEarsFullLoaded.load (std::memory_order_acquire))
        checkMyEarsFile (true);

    const float spkAng  = getSpeakerHalfAngleDeg();
    const float spkDist = getSpeakerDistCm();
    const auto  mcSnap  = getDualMicCal();
    const uint64_t key  = roomDiagnosisKey (spkAng, spkDist, mcSnap);
    {
        const juce::ScopedLock slX (xrayLock);
        if (cachedXRayKey == key && cachedXRayReport.valid)
            return cachedXRayReport;
    }

    xtc::MeasuredSet earsCopy;
    {
        const juce::ScopedLock slDes (designLock);
        earsCopy = myEars;
    }
    // 40-2: Refresh 3D roomEqPoses (with off-center LTI mic-cal delta propagation) BEFORE mutating longFront!
    earsCopy.roomEqPoses = buildEffectiveRoomEqMapsLocked (earsCopy, nullptr);
    applyPendingMicCal (mcSnap, earsCopy.micCalMask, earsCopy.gridFs, earsCopy.longFront);
    // Also calibrate matched-mask history sittings so post-hoc MicCal never injects fake multi-day drift!
    applyPendingMicCal (mcSnap, earsCopy.micCalMask, earsCopy.gridFs, earsCopy.historyLongFront);
    auto rep = xtc::xray::analyze (earsCopy, spkAng, spkDist);
    {
        const juce::ScopedLock slX (xrayLock);
        cachedXRayKey    = key;
        cachedXRayReport = rep;
    }
    return rep;
}

xtc::roomeq::FullRangeRoomCurve ClearXtcProcessor::getFullRangeRoomCurve()
{
    if (! myEarsFullLoaded.load (std::memory_order_acquire))
        checkMyEarsFile (true);
    const auto cal = getDualMicCal();
    const uint64_t key = roomDiagnosisKey (getSpeakerHalfAngleDeg(), getSpeakerDistCm(), cal);
    {
        const juce::ScopedLock slX (xrayLock);
        if (roomCache->fullKey == key && roomCache->full.valid)
            return roomCache->full;
    }
    std::vector<xtc::FrontResponses> front;
    double   fs   = 48000.0;
    uint32_t mask = 0;
    {
        const juce::ScopedLock slDes (designLock);
        front = myEars.longFront;
        fs    = myEars.gridFs;
        mask  = myEars.micCalMask;
    }
    mask = applyPendingMicCal (cal, mask, fs, front);
    xtc::roomeq::FullRangeRoomCurve curve;
    if (! xtc::roomeq::extractFullRangeRoomCurve (front, fs, curve))
        return {};
    curve.micCalMask = mask;
    const juce::ScopedLock slX (xrayLock);
    roomCache->fullKey = key;
    roomCache->full    = curve;
    return curve;
}

//------------------------------------------------------------------------------
// "비교". Before and now are made the same way from one measurement each, at the seat where it was taken: the curve shown otherwise
// follows the head (up to 2 dB at 12 cm) and is averaged with earlier measurements, which would halve what has changed.
juce::File ClearXtcProcessor::getRoomBaselineFile() { return getSignalFolder().getChildFile (kRoomBaselineFileName); }

bool ClearXtcProcessor::hasSavedRoomBaseline() const
{
    xtc::xray::RoomBaselineSnapshot b;
    return xtc::xray::loadRoomBaseline (std::filesystem::u8path (getRoomBaselineFile().getFullPathName().toStdString()), b);
}

bool ClearXtcProcessor::hasRoomBaseline()
{
    xtc::meas::RoomHistorySitting unused;
    return hasSavedRoomBaseline() || findEarlierSitting (unused);
}

bool ClearXtcProcessor::saveCurrentRoomBaseline()
{
    auto b = getCurrentRoomSnapshot();
    if (! b.valid) return false;
    const auto now = juce::Time::getCurrentTime();
    b.savedEpochMs = now.toMilliseconds();
    b.setLabel ((now.formatted ("%m-%d %H:%M") + juce::String::fromUTF8 (" 기준")).toStdString());
    const auto file = getRoomBaselineFile();
    return file.getParentDirectory().createDirectory().wasOk()
        && xtc::xray::saveRoomBaseline (std::filesystem::u8path (file.getFullPathName().toStdString()), b);
}

void ClearXtcProcessor::clearRoomBaseline() { getRoomBaselineFile().deleteFile(); }

xtc::xray::RoomBaselineSnapshot ClearXtcProcessor::getRoomBaselineSnapshot()
{
    if (! myEarsFullLoaded.load (std::memory_order_acquire))
        checkMyEarsFile (true);
    xtc::xray::RoomBaselineSnapshot b;
    if (! xtc::xray::loadRoomBaseline (std::filesystem::u8path (getRoomBaselineFile().getFullPathName().toStdString()), b))
        return getEarlierRoomSnapshot();
    const juce::ScopedLock slDes (designLock);
    b.sameAsNow = ! myEars.longFront.empty() && xtc::meas::fingerprintFront (myEars.longFront) == b.frontFingerprint;
    return b;
}

xtc::xray::RoomBaselineSnapshot ClearXtcProcessor::getCurrentRoomSnapshot()
{
    const auto rep  = getRoomXRayReport();
    const auto full = getFullRangeRoomCurve();
    const auto cal  = getDualMicCal();
    const uint64_t key = roomDiagnosisKey (getSpeakerHalfAngleDeg(), getSpeakerDistCm(), cal);
    {
        const juce::ScopedLock slX (xrayLock);
        if (roomCache->nowKey == key && roomCache->now.valid)
            return roomCache->now;
    }
    std::vector<xtc::FrontResponses> front;
    double   fs   = 48000.0;
    uint32_t mask = 0;
    {
        const juce::ScopedLock slDes (designLock);
        front = myEars.longFront;
        fs    = myEars.gridFs;
        mask  = myEars.micCalMask;
    }
    if (front.empty()) return {};
    const uint64_t fingerprint = xtc::meas::fingerprintFront (front);
    applyPendingMicCal (cal, mask, fs, front);
    auto b = xtc::xray::makeRoomBaseline (rep, measuredRoomCurve (front, fs), full);
    b.frontFingerprint = fingerprint;
    b.savedEpochMs     = myEarsMeasuredEpochMs.load (std::memory_order_relaxed);
    const juce::ScopedLock slX (xrayLock);
    roomCache->nowKey = key;
    roomCache->now    = b;
    return b;
}

// The newest measurement of the room history that is not the one in use. attachRoomHistoryToMeasuredSet would leave it out exactly
// when it is worth comparing: another bass state, moved loudspeakers, another microphone calibration
bool ClearXtcProcessor::findEarlierSitting (xtc::meas::RoomHistorySitting& out)
{
    if (! myEarsFullLoaded.load (std::memory_order_acquire))
        checkMyEarsFile (true);
    const auto file = getMyEarsFile().getSiblingFile (kRoomHistoryFileName);
    double   fs  = 0.0;
    uint64_t now = 0;
    {
        const juce::ScopedLock slDes (designLock);
        if (myEars.longFront.empty()) return false;
        fs  = myEars.gridFs;
        now = xtc::meas::fingerprintFront (myEars.longFront);
    }
    std::vector<xtc::meas::RoomHistorySitting> list;
    if (! file.existsAsFile() || ! xtc::meas::loadRoomHistory (file.getFullPathName().toStdString(), fs, list))
        return false;
    bool found = false;
    for (auto& s : list)
        if (s.fingerprint != now && ! s.longFront.empty() && (! found || s.epochMs > out.epochMs))
        {
            out   = std::move (s);
            found = true;
        }
    return found;
}

xtc::xray::RoomBaselineSnapshot ClearXtcProcessor::getEarlierRoomSnapshot()
{
    const float spkAng  = getSpeakerHalfAngleDeg();
    const float spkDist = getSpeakerDistCm();
    const auto  cal     = getDualMicCal();
    const auto  history = getMyEarsFile().getSiblingFile (kRoomHistoryFileName);      // as it is now, not as it was at the last look
    const uint64_t key  = roomDiagnosisKey (spkAng, spkDist, cal) ^ ((uint64_t) history.getLastModificationTime().toMilliseconds() * 1099511628211ull);
    {
        const juce::ScopedLock slX (xrayLock);
        if (roomCache->earlierKey == key && roomCache->earlier.valid)
            return roomCache->earlier;
    }
    xtc::meas::RoomHistorySitting sitting;
    if (! findEarlierSitting (sitting)) return {};
    xtc::MeasuredSet ears;
    {
        const juce::ScopedLock slDes (designLock);
        ears.gridFs = myEars.gridFs;
    }
    ears.longFront  = std::move (sitting.longFront);
    ears.micCalMask = applyPendingMicCal (cal, sitting.micCalMask, ears.gridFs, ears.longFront);
    xtc::roomeq::FullRangeRoomCurve full;
    if (! xtc::roomeq::extractFullRangeRoomCurve (ears.longFront, ears.gridFs, full)) return {};
    full.micCalMask = ears.micCalMask;
    auto b = xtc::xray::makeRoomBaseline (xtc::xray::analyze (ears, spkAng, spkDist), measuredRoomCurve (ears.longFront, ears.gridFs), full);
    b.fromHistory      = true;
    b.frontFingerprint = sitting.fingerprint;
    b.savedEpochMs     = sitting.epochMs;
    b.setLabel ("이전 측정");
    const juce::ScopedLock slX (xrayLock);
    roomCache->earlierKey = key;
    roomCache->earlier    = b;
    return b;
}

xtc::miccal::DualMicCal ClearXtcProcessor::getDualMicCal() const
{
    const juce::ScopedLock sl (micCalLock);
    return micCal;
}

void ClearXtcProcessor::checkMicCalFiles (bool forceReload)
{
    const auto sigDir = getSignalFolder();
    if (sigDir == juce::File()) return;
    auto fileStamp = [] (const juce::File& f) -> int64_t
    {
        if (! f.existsAsFile()) return 0;
        return f.getLastModificationTime().toMilliseconds() * 31 + f.getSize() + 1;
    };
    const int64_t st = fileStamp (sigDir.getChildFile (xtc::miccal::kMicCalMetaFile)) * 131
                     + fileStamp (sigDir.getChildFile (xtc::miccal::kMicCalLeftFile)) * 37
                     + fileStamp (sigDir.getChildFile (xtc::miccal::kMicCalRightFile));
    bool needLoad = forceReload;
    {
        const juce::ScopedLock sl (micCalLock);
        if (st != micCalStamp)
        {
            micCalStamp = st;
            needLoad = true;
        }
    }
    if (! needLoad) return;

    xtc::miccal::DualMicCal fresh;
    xtc::miccal::loadDualMicCal (sigDir.getFullPathName().toStdString(), fresh);
    bool changed = false;
    {
        const juce::ScopedLock sl (micCalLock);
        if (micCalStamp != st) return;                     // changed while this was read, and read again by another thread: that is the newer one
        changed = (fresh.mask() != micCal.mask()
                || fresh.hashL() != micCal.hashL()
                || fresh.hashR() != micCal.hashR()
                || fresh.left.name != micCal.left.name
                || fresh.right.name != micCal.right.name);
        micCal = std::move (fresh);
    }
    if (changed)
    {
        micCalVersion.fetch_add (1, std::memory_order_release);
        {
            const juce::ScopedLock slX (xrayLock);
            cachedXRayKey = roomCache->fullKey = roomCache->nowKey = roomCache->earlierKey = 0;
        }
        notify();
    }
}

bool ClearXtcProcessor::setMicCalFile (bool isRight, const juce::File& file, juce::String& errOut)
{
    errOut.clear();
    if (file == juce::File() || ! file.existsAsFile())
    {
        errOut = juce::String::fromUTF8 ("파일을 찾을 수 없어요.");
        return false;
    }
    if (file.getSize() > 2 * 1024 * 1024)
    {
        errOut = juce::String::fromUTF8 ("칼리브레이션 파일이 너무 커요(최대 2 MB).");
        return false;
    }
    const auto rawText = file.loadFileAsString().toStdString();
    const auto dispName = file.getFileName().toStdString();
    std::string errUtf8;
    const auto sigDir = getSignalFolder().getFullPathName().toStdString();
    if (! xtc::miccal::saveDualMicCalChannel (sigDir, isRight, rawText, dispName, &errUtf8))
    {
        errOut = juce::String::fromUTF8 (errUtf8.c_str());
        return false;
    }
    checkMicCalFiles (true);
    return true;
}

void ClearXtcProcessor::clearMicCalChannel (bool isRight)
{
    const auto sigDir = getSignalFolder().getFullPathName().toStdString();
    xtc::miccal::clearDualMicCalChannel (sigDir, isRight);
    checkMicCalFiles (true);
}

std::vector<xtc::RoomEqPoseMap> ClearXtcProcessor::buildEffectiveRoomEqMapsLocked (
    const xtc::MeasuredSet& activeSet,
    std::array<float, xtc::kRoomEqBins>* outTargetDb) const
{
    auto maps = activeSet.roomEqPoses;
    if (activeSet.longFront.empty() || activeSet.gridFs < 8000.0)
    {
        if (outTargetDb != nullptr) outTargetDb->fill (0.0f);
        return maps;
    }

    const auto mcSnap = getDualMicCal();
    xtc::miccal::DualMicCal pending;
    if (mcSnap.left.valid  && (activeSet.micCalMask & 1u) == 0u) pending.left  = mcSnap.left;
    if (mcSnap.right.valid && (activeSet.micCalMask & 2u) == 0u) pending.right = mcSnap.right;

    std::vector<xtc::FrontResponses> frontPool = activeSet.longFront;
    // Pool up to 2 recent compatible multi-day history sittings (attachRoomHistoryToMeasuredSet already enforces exact micCalMask/Hash parity!)
    if (! pending.anyValid() && ! activeSet.historyLongFront.empty())
    {
        const size_t addN = std::min<size_t> (2u, activeSet.historyLongFront.size());
        for (size_t i = 0; i < addN; ++i)
            frontPool.push_back (activeSet.historyLongFront[i]);
    }
    if (pending.anyValid())
        pending.applyToFrontResponses (frontPool, activeSet.gridFs);

    const bool hasFrontV2 = (activeSet.roomEqVersion >= 2u)
                         && std::any_of (maps.begin(), maps.end(), [] (const auto& rm) { return rm.kind == 0u; });

    // Preserve 450 ms FDW XTCE v2 Front resolution: when no live mic-cal delta or multi-day pool applies,
    // keep maps untouched (computing outTargetDb into a scratch map only if requested).
    if (! pending.anyValid() && hasFrontV2 && frontPool.size() == activeSet.longFront.size())
    {
        if (outTargetDb != nullptr)
        {
            xtc::RoomEqPoseMap tmpFront {};
            xtc::extractRoomEqPoseMap (frontPool, activeSet.gridFs, 0u, 0.0f, 0.0f, 0.0f, 28.0f,
                                       tmpFront, nullptr, nullptr, nullptr, nullptr, outTargetDb);
        }
        return maps;
    }

    // Matched-window LTI mic-cal delta: always diff calibrated vs uncalibrated on the EXACT SAME 150 ms XTCL
    // window (zero 150 ms-vs-450 ms modal bias!), and add uniformly to the preserved 450 ms FDW Front & off-center poses.
    if (pending.anyValid() && hasFrontV2 && frontPool.size() == activeSet.longFront.size())
    {
        xtc::RoomEqPoseMap raw150 {}, cal150 {};
        const bool okRaw = xtc::extractRoomEqPoseMap (activeSet.longFront, activeSet.gridFs, 0u, 0.0f, 0.0f, 0.0f, 28.0f, raw150);
        const bool okCal = xtc::extractRoomEqPoseMap (frontPool,           activeSet.gridFs, 0u, 0.0f, 0.0f, 0.0f, 28.0f,
                                                      cal150, nullptr, nullptr, nullptr, nullptr, outTargetDb);
        if (okRaw && okCal)
        {
            for (auto& rm : maps)
            {
                for (int b = 0; b < xtc::kRoomEqBins; ++b)
                {
                    const float dM = cal150.midErrDb[(size_t) b]    - raw150.midErrDb[(size_t) b];
                    const float dS = cal150.stereoErrDb[(size_t) b] - raw150.stereoErrDb[(size_t) b];
                    rm.midErrDb[(size_t) b]    = std::clamp (rm.midErrDb[(size_t) b]    + dM, -24.0f, 24.0f);
                    rm.stereoErrDb[(size_t) b] = std::clamp (rm.stereoErrDb[(size_t) b] + dS, -24.0f, 24.0f);
                }
            }
        }
        return maps;
    }

    const bool needRebuildFront = pending.anyValid() || maps.empty() || (frontPool.size() > activeSet.longFront.size()) || (outTargetDb != nullptr);
    if (needRebuildFront)
    {
        xtc::RoomEqPoseMap raw150 {};
        const bool haveRaw150 = pending.anyValid()
                             && xtc::extractRoomEqPoseMap (activeSet.longFront, activeSet.gridFs, 0u, 0.0f, 0.0f, 0.0f, 28.0f, raw150);

        xtc::RoomEqPoseMap frontRm {};
        if (xtc::extractRoomEqPoseMap (frontPool, activeSet.gridFs, 0u, 0.0f, 0.0f, 0.0f, 28.0f,
                                       frontRm, nullptr, nullptr, nullptr, nullptr, outTargetDb))
        {
            // Propagate exact matched-window LTI mic-cal delta to off-center 3D poses so Desk/Recline/Shift never jump
            if (pending.anyValid() && haveRaw150)
            {
                for (auto& rm : maps)
                {
                    if (rm.kind == 0u) continue;
                    for (int b = 0; b < xtc::kRoomEqBins; ++b)
                    {
                        const float dM = frontRm.midErrDb[(size_t) b]    - raw150.midErrDb[(size_t) b];
                        const float dS = frontRm.stereoErrDb[(size_t) b] - raw150.stereoErrDb[(size_t) b];
                        rm.midErrDb[(size_t) b]    = std::clamp (rm.midErrDb[(size_t) b]    + dM, -24.0f, 24.0f);
                        rm.stereoErrDb[(size_t) b] = std::clamp (rm.stereoErrDb[(size_t) b] + dS, -24.0f, 24.0f);
                    }
                }
            }
            bool replaced = false;
            for (auto& rm : maps)
                if (rm.kind == 0u) { rm = frontRm; replaced = true; break; }
            if (! replaced)
                maps.insert (maps.begin(), frontRm);
        }
    }
    return maps;
}

std::vector<xtc::RoomEqPoseMap> ClearXtcProcessor::getRoomEqPoseMaps()
{
    if (! myEarsFullLoaded.load (std::memory_order_acquire))
        checkMyEarsFile (true);
    const juce::ScopedLock slDes (designLock);
    return buildEffectiveRoomEqMapsLocked (myEars, nullptr);
}

bool ClearXtcProcessor::getRoomEqTargetCurveDb (std::array<float, xtc::kRoomEqBins>& outTargetDb)
{
    if (! myEarsFullLoaded.load (std::memory_order_acquire))
        checkMyEarsFile (true);
    const juce::ScopedLock slDes (designLock);
    if (myEars.longFront.empty() || myEars.gridFs < 8000.0)
        return false;
    buildEffectiveRoomEqMapsLocked (myEars, &outTargetDb);
    return true;
}

std::vector<ClearXtcProcessor::PoseAnchorPoint> ClearXtcProcessor::getActivePoseAnchors() const
{
    const juce::SpinLock::ScopedLockType lock (curveLock);
    return activePoseAnchors;
}
juce::File ClearXtcProcessor::getEngineStatusFile()  { return getSignalFolder().getChildFile (kEngineStatusFileName); }
juce::File ClearXtcProcessor::getLiveTelemetryFile() { return getSignalFolder().getChildFile (kLiveTelemetryFileName); }
juce::File ClearXtcProcessor::getHeadTrackMapFile()   { return getSignalFolder().getChildFile (kHeadTrackMapFileName); }
juce::File ClearXtcProcessor::getHabitsFile()         { return getSignalFolder().getChildFile (kHabitsFileName); }
juce::File ClearXtcProcessor::getFitCacheFile()       { return getSignalFolder().getChildFile (kFitCacheFileName); }
juce::File ClearXtcProcessor::getGuiCurvesCacheFile() { return getSignalFolder().getChildFile (kGuiCurvesCacheFileName); }

uint64_t ClearXtcProcessor::computeGuiCurvesStaticKey (double targetRate) const
{
    const auto f = getMyEarsFile();
    if (f == juce::File() || ! f.existsAsFile()) return 0;
    const auto hist = f.getSiblingFile (kRoomHistoryFileName);
    const auto sf   = getSignalFolder().getChildFile ("LucidField-ears-stamp.txt");
    const int64_t stampVal = sf.existsAsFile() ? sf.loadFileAsString().trim().getLargeIntValue() : 0;
    const bool hasHist     = hist.existsAsFile() && hist.getSize() > 32;

    uint64_t h = 1469598103934665603ull;
    auto mix = [&] (uint64_t v) noexcept { h = (h ^ v) * 1099511628211ull; };
    mix (xtc::kFineCacheTag);
    mix (0x4C463930ull);   // "LF90" (v1.9.0: 8192-tap 1 kHz bass room-mode tail + 1.33 ms pre-delay window + scan angle self-heal)
    mix ((uint64_t) f.getLastModificationTime().toMilliseconds());
    mix ((uint64_t) f.getSize());
    mix ((uint64_t) stampVal);
    mix (hasHist ? (uint64_t) hist.getLastModificationTime().toMilliseconds() : 0ull);
    mix (hasHist ? (uint64_t) hist.getSize() : 0ull);
    mix ((uint64_t) std::llround (targetRate));
    mix ((uint64_t) std::llround (getSpeakerHalfAngleDeg() * 20.0f));
    mix ((uint64_t) std::llround (getSpeakerDistCm() * 2.0f));
    return h == 0 ? 1ull : h;
}

void ClearXtcProcessor::saveGuiCurvesCache (uint64_t staticKey, int64_t measEpochMs,
                                            const Curves& c, const std::vector<PoseAnchorPoint>& anchors,
                                            const std::vector<float>& centerHd, const std::vector<float>& centerHdR,
                                            const std::vector<float>& centerHdBass, const std::vector<float>& centerHdBassR,
                                            int roomEqPoseCnt) const
{
    if (staticKey == 0 || c.f.empty() || c.sep.size() != c.f.size() || centerHd.empty()) return;
    std::string cachedId;
    {
        const juce::SpinLock::ScopedLockType sl (seatIdCacheLock);
        cachedId = seatEarsIdSnapshot;
    }
    juce::MemoryBlock mb;
    juce::MemoryOutputStream o (mb, false);
    o.writeInt ((int) 0x33434647u);   // "GFC3" v10 (lean startup cache: keeps nRmPoses & baked XTCM hashes, drops unused frontRm)
    o.writeInt (10);                  // since v10 with how much alike the room looked, and a checksum at the end
    o.writeInt64 ((int64_t) staticKey);
    o.writeInt64 (measEpochMs);
    o.writeFloat (cachedCurVisSim.load (std::memory_order_relaxed));
    o.writeDouble (c.sampleRate);
    o.writeInt (c.latency);
    o.writeInt (c.numPlants);
    o.writeInt (c.numMeasured);
    o.writeInt (mySittings.load (std::memory_order_relaxed));
    o.writeInt (c.activeTaps);
    o.writeInt (c.numPoseBins);
    o.writeInt (roomHistoryCount.load (std::memory_order_relaxed));
    o.writeFloat (roomInvariantMixVal.load (std::memory_order_relaxed));
    o.writeInt ((int) myEarsMicCalMask.load (std::memory_order_relaxed));
    o.writeInt64 ((int64_t) myEarsMicCalHashL.load (std::memory_order_relaxed));
    o.writeInt64 ((int64_t) myEarsMicCalHashR.load (std::memory_order_relaxed));
    {
        const auto cl = getClosedLoopInfo();
        o.writeByte (cl.active ? 1 : 0);
        o.writeFloat (cl.measLowDb);  o.writeFloat (cl.measMidDb);  o.writeFloat (cl.measHighDb);
        o.writeFloat (cl.postLowDb);  o.writeFloat (cl.postMidDb);  o.writeFloat (cl.postHighDb);
    }
    o.writeString (juce::String (cachedId));
    const uint32_t nPts = (uint32_t) c.f.size();
    o.writeInt ((int) nPts);
    for (const auto* v : { &c.f, &c.spkD, &c.spkDR, &c.match, &c.sep, &c.sepWorst, &c.ref })
    {
        const uint32_t vn = (uint32_t) v->size();
        o.writeInt ((int) vn);
        if (vn > 0)
            o.write (v->data(), (size_t) vn * sizeof (float));
    }
    const uint32_t nAnc = (uint32_t) std::min<size_t> (anchors.size(), xtc::dyn::kMaxPoseBins);
    o.writeInt ((int) nAnc);
    for (uint32_t i = 0; i < nAnc; ++i)
    {
        o.writeInt ((int) anchors[i].kind);
        o.writeFloat (anchors[i].xCm);
        o.writeFloat (anchors[i].yCm);
        o.writeFloat (anchors[i].zCm);
        o.writeByte (anchors[i].synthetic ? 1 : 0);
    }
    for (const auto* fir : { &centerHd, &centerHdR, &centerHdBass, &centerHdBassR })
    {
        const uint32_t fn = (uint32_t) fir->size();
        o.writeInt ((int) fn);
        if (fn > 0)
            o.write (fir->data(), (size_t) fn * sizeof (float));
    }
    o.writeInt (std::clamp (roomEqPoseCnt, 0, 64));
    o.flush();
    o.writeInt64 ((int64_t) xtc::fnv1a64 (mb.getData(), mb.getSize()));
    o.flush();

    const auto dst = getGuiCurvesCacheFile();
    dst.getParentDirectory().createDirectory();
    xtc::ht::writeBytesResilient (std::filesystem::u8path (dst.getFullPathName().toStdString()),
                                  mb.getData(), mb.getSize());
}

bool ClearXtcProcessor::tryLoadGuiCurvesCache()
{
    if (candidateAbActive.load (std::memory_order_relaxed)) return false;
    bool fromExt = false;
    const auto tel = getLiveTelemetry (fromExt);
    const double wantRate = (fromExt && tel.sampleRate >= 8000) ? (double) tel.sampleRate : 48000.0;
    const uint64_t wantKey = computeGuiCurvesStaticKey (wantRate);
    if (wantKey == 0) return false;

    std::vector<char> raw;
    if (! readSharedCacheFile (getGuiCurvesCacheFile().getFullPathName().toStdString(), raw) || raw.size() < 88) return false;
    const size_t body = raw.size() - 8;
    {
        uint64_t sum = 0;
        std::memcpy (&sum, raw.data() + body, 8);
        if (sum != xtc::fnv1a64 (raw.data(), body)) return false;
    }
    auto allReal = [] (const std::vector<float>& v) noexcept
    {
        return std::all_of (v.begin(), v.end(), [] (float x) { return std::isfinite (x); });
    };
    juce::MemoryInputStream in (raw.data(), body, false);
    if ((uint32_t) in.readInt() != 0x33434647u || in.readInt() != 10) return false;
    if ((uint64_t) in.readInt64() != wantKey) return false;
    const int64_t measEpochMs = in.readInt64();
    const float   savedVisSim = in.readFloat();

    Curves c;
    c.sampleRate  = in.readDouble();
    c.latency     = in.readInt();
    c.numPlants   = in.readInt();
    c.numMeasured = in.readInt();
    const int sittings = in.readInt();
    c.activeTaps  = in.readInt();
    c.numPoseBins = in.readInt();
    const int histCnt  = in.readInt();
    const float invMix = in.readFloat();
    const uint32_t cachedMcMask  = (uint32_t) in.readInt();
    const uint64_t cachedMcHashL = (uint64_t) in.readInt64();
    const uint64_t cachedMcHashR = (uint64_t) in.readInt64();
    ClosedLoopInfo cachedCl {};
    cachedCl.active     = in.readByte() != 0;
    cachedCl.measLowDb  = in.readFloat(); cachedCl.measMidDb = in.readFloat(); cachedCl.measHighDb = in.readFloat();
    cachedCl.postLowDb  = in.readFloat(); cachedCl.postMidDb = in.readFloat(); cachedCl.postHighDb = in.readFloat();
    const auto cachedEarsId = in.readString().toStdString();
    const int nPts = in.readInt();
    if (nPts <= 1 || nPts > 1024) return false;

    if (! (c.sampleRate >= 8000.0 && c.sampleRate <= 1.0e6) || ! std::isfinite (savedVisSim) || ! (invMix >= 0.0f && invMix <= 1.0f)
        || ! allReal ({ cachedCl.measLowDb, cachedCl.measMidDb, cachedCl.measHighDb, cachedCl.postLowDb, cachedCl.postMidDb, cachedCl.postHighDb }))
        return false;

    // The share of the earlier days grows with the age of the measurement: the curves are good as long as it is the one they were
    // worked out with, by the same rule as in run(). (Without the likeness of the room, that share looked wrong from the tenth hour
    // on wherever the webcam sees the room unchanged, and every start worked everything out again.)
    if (histCnt > 0 && measEpochMs > 0)
    {
        const double ageH = std::max (0.0, (double) (juce::Time::currentTimeMillis() - measEpochMs) / 3600000.0);
        if (std::abs (xtc::meas::roomInvariantMixFor (ageH, savedVisSim) - invMix) >= 0.05f)
            return false;
    }

    for (auto* v : { &c.f, &c.spkD, &c.spkDR, &c.match, &c.sep, &c.sepWorst, &c.ref })
    {
        const int vn = in.readInt();
        if (vn < 0 || vn > 1024 || (vn != 0 && vn != nPts))
            return false;
        v->resize ((size_t) vn);
        if (vn > 0 && in.read (v->data(), (size_t) vn * sizeof (float)) != (int) ((size_t) vn * sizeof (float)))
            return false;
        if (! allReal (*v))
            return false;
    }
    if ((int) c.f.size() != nPts || (int) c.sep.size() != nPts)
        return false;
    const int nAnc = in.readInt();
    if (nAnc < 0 || nAnc > xtc::dyn::kMaxPoseBins) return false;
    std::vector<PoseAnchorPoint> anchors ((size_t) nAnc);
    for (int i = 0; i < nAnc; ++i)
    {
        anchors[(size_t) i].kind      = (uint32_t) in.readInt();
        anchors[(size_t) i].xCm       = in.readFloat();
        anchors[(size_t) i].yCm       = in.readFloat();
        anchors[(size_t) i].zCm       = in.readFloat();
        anchors[(size_t) i].synthetic = in.readByte() != 0;
        if (! allReal ({ anchors[(size_t) i].xCm, anchors[(size_t) i].yCm, anchors[(size_t) i].zCm }))
            return false;
    }

    const int nHd = in.readInt();
    if (nHd <= 0 || nHd > 131072) return false;
    std::vector<float> hd ((size_t) nHd);
    if (in.read (hd.data(), (size_t) nHd * sizeof (float)) != (int) ((size_t) nHd * sizeof (float)))
        return false;
    const int nHdR = in.readInt();
    if (nHdR < 0 || (nHdR != 0 && nHdR != nHd)) return false;
    std::vector<float> hdR ((size_t) nHdR);
    if (nHdR > 0 && in.read (hdR.data(), (size_t) nHdR * sizeof (float)) != (int) ((size_t) nHdR * sizeof (float)))
        return false;
    const int nHdB = in.readInt();
    if (nHdB < 0 || (nHdB != 0 && nHdB != nHd)) return false;
    std::vector<float> hdBass ((size_t) nHdB);
    if (nHdB > 0 && in.read (hdBass.data(), (size_t) nHdB * sizeof (float)) != (int) ((size_t) nHdB * sizeof (float)))
        return false;
    const int nHdBR = in.readInt();
    if (nHdBR < 0 || (nHdBR != 0 && nHdBR != nHd)) return false;
    std::vector<float> hdBassR ((size_t) nHdBR);
    if (nHdBR > 0 && in.read (hdBassR.data(), (size_t) nHdBR * sizeof (float)) != (int) ((size_t) nHdBR * sizeof (float)))
        return false;

    const int nRmPoses = in.readInt();
    if (nRmPoses < 0 || nRmPoses > 64) return false;
    if (! allReal (hd) || ! allReal (hdR) || ! allReal (hdBass) || ! allReal (hdBassR)) return false;

    // Record exact file timestamps so run() tick 0 does NOT immediately re-read .xtch unless files actually change
    const auto f    = getMyEarsFile();
    const auto hist = f.getSiblingFile (kRoomHistoryFileName);
    const auto sf   = getSignalFolder().getChildFile ("LucidField-ears-stamp.txt");
    {
        const juce::ScopedLock slCheck (myEarsCheckLock);
        myEarsTime     = f.getLastModificationTime();
        myEarsSize     = f.getSize();
        myEarsStampVal = sf.existsAsFile() ? sf.loadFileAsString().trim().getLargeIntValue() : 0;
        myEarsHistTime = hist.existsAsFile() ? hist.getLastModificationTime() : juce::Time();
        myEarsHistSize = hist.existsAsFile() ? hist.getSize() : -1;
        myEarsFullLoaded.store (false, std::memory_order_release);
    }
    {
        const juce::ScopedLock slDes (designLock);
        cachedGuiCenterRate    = c.sampleRate;
        cachedGuiCenterHd      = std::move (hd);
        cachedGuiCenterHdR     = std::move (hdR);
        cachedGuiCenterHdBass  = std::move (hdBass);
        cachedGuiCenterHdBassR = std::move (hdBassR);
    }
    roomEqPoseCount.store (nRmPoses, std::memory_order_relaxed);
    myEarsMicCalMask.store  (cachedMcMask,  std::memory_order_relaxed);
    myEarsMicCalHashL.store (cachedMcHashL, std::memory_order_relaxed);
    myEarsMicCalHashR.store (cachedMcHashR, std::memory_order_relaxed);
    myEarsMeasuredEpochMs.store (measEpochMs, std::memory_order_relaxed);
    displaySampleRate.store (c.sampleRate, std::memory_order_relaxed);
    myEarsCount.store (c.numMeasured, std::memory_order_relaxed);
    mySittings.store (sittings, std::memory_order_relaxed);
    activeFilterTaps.store (c.activeTaps, std::memory_order_relaxed);
    activePoseBins.store (c.numPoseBins, std::memory_order_relaxed);
    reportedLatencySamples.store (c.latency, std::memory_order_relaxed);
    roomHistoryCount.store (histCnt, std::memory_order_relaxed);
    roomInvariantMixVal.store (invMix, std::memory_order_relaxed);
    cachedCurVisSim.store (savedVisSim, std::memory_order_relaxed);
    // 43-4: Mark visual-room evaluation settled when GFC3 already carries a valid visSim or <6h invMix==0 so Editor startup never forces a redundant full .xtch redesign on tick 0
    {
        bool visAlreadySettled = (histCnt <= 0) || (savedVisSim >= 0.0f);
        if (! visAlreadySettled && measEpochMs > 0)
        {
            const double ageHours = std::max (0.0, (double) (juce::Time::currentTimeMillis() - measEpochMs) / 3600000.0);
            if (ageHours < 6.0 && invMix <= 1.0e-4f)
                visAlreadySettled = true;
        }
        visFpEvaluatedForCurrentEars.store (visAlreadySettled, std::memory_order_release);
    }
    closedLoopActive.store (cachedCl.active, std::memory_order_relaxed);
    {
        const juce::SpinLock::ScopedLockType lock (curveLock);
        closedLoopInfo = cachedCl;
    }
    if (! cachedEarsId.empty())
    {
        const juce::ScopedLock sl (htCtrlLock);
        seatEarsId    = cachedEarsId;
        seatEarsStamp = f.getLastModificationTime().toMilliseconds() * 31 + f.getSize();
        const juce::SpinLock::ScopedLockType slId (seatIdCacheLock);
        seatEarsIdSnapshot    = cachedEarsId;
        seatEarsStampSnapshot = seatEarsStamp;
    }
    {
        const juce::SpinLock::ScopedLockType lock (curveLock);
        curves = std::move (c);
        activePoseAnchors = std::move (anchors);
    }
    refreshLiveVerifyRecord();
    curveVersion.store (1, std::memory_order_release);
    dirty.store (false, std::memory_order_release);
    return true;
}

bool ClearXtcProcessor::setCandidateAbPreview (const juce::File& candidateXtch, int64_t durationMs,
                                               float overrideHalfAngleDeg, float overrideDistCm)
{
    if (candidateXtch == juce::File() || ! candidateXtch.existsAsFile())
        return false;
    // The audio engine (audiodg) runs as LOCAL SERVICE and cannot open files in the user's Documents: give it a
    // copy in the signal folder. The name follows the file's time and size, so a new result is a new name; the
    // panel calls this every few seconds to renew the time, and then the copy is already there.
    const auto copy = getSignalFolder().getChildFile (kCandidateEarsPrefix
        + juce::String::toHexString (candidateXtch.getLastModificationTime().toMilliseconds() * 31 + candidateXtch.getSize()) + ".xtch");
    if (! copy.existsAsFile() && ! (copy.getParentDirectory().createDirectory() && candidateXtch.copyFileTo (copy)))
        return false;
    const int64_t until = juce::Time::currentTimeMillis() + juce::jmax<int64_t> (1500, durationMs);
    juce::String body = juce::String (until) + "\n" + copy.getFullPathName();
    if (overrideHalfAngleDeg >= 8.0f && overrideHalfAngleDeg <= 55.0f && overrideDistCm >= 45.0f && overrideDistCm <= 500.0f)
        body += "\n" + juce::String (overrideHalfAngleDeg, 2) + " " + juce::String (overrideDistCm, 1);
    return writeSignalFile (getCandidateAbFile(), body);
}

void ClearXtcProcessor::clearCandidateAbPreview()
{
    writeSignalFile (getCandidateAbFile(), "0\n");
    getCandidateAbFile().deleteFile();
    for (const auto& f : getSignalFolder().findChildFiles (juce::File::findFiles, false, juce::String (kCandidateEarsPrefix) + "*.xtch"))
        f.deleteFile();
}

//==============================================================================
// 120 Hz Optical Head-Tracking Control & Shared-Memory Bridge
bool ClearXtcProcessor::readOrInitControlBlock (const xtc::ht::PersistedConfig& pcfg, xtc::ht::ControlBlock& ctrl) const
{
    if (headTrackCtrlShm.readControl (ctrl))
        return true;

    ctrl = xtc::ht::ControlBlock {};
    ctrl.updatedMs           = xtc::ht::nowEpochMs();
    ctrl.enabled             = pcfg.enabled ? 1u : 0u;
    ctrl.mirrorX             = pcfg.mirrorX ? 1u : 0u;
    ctrl.cameraDistCm        = pcfg.cameraDistCm;
    ctrl.acousticScaleFactor = pcfg.acousticScaleFactor;
    ctrl.recenterToken       = pcfg.recenterToken;
    if (pcfg.hasZero)
    {
        ctrl.zeroCx     = pcfg.zeroCx;
        ctrl.zeroCy     = pcfg.zeroCy;
        ctrl.zeroFaceW  = pcfg.zeroFaceW;
        ctrl.zeroYawDeg = pcfg.zeroYawDeg;
    }
    std::snprintf (ctrl.preferredCamera, sizeof (ctrl.preferredCamera), "%s", pcfg.preferredCamera.c_str());
    return false;
}

void ClearXtcProcessor::checkHeadTrackBridge()
{
    const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();

    if (! engineStatusWriter)
    {
        const juce::ScopedLock sl (htCtrlLock);
        if (! profilesHealedOnce)
        {
            profilesHealedOnce = true;
            xtc::profiles::healStoredProfiles (sigFolder);
        }
        bool cfgLoaded = false, cfgHealed = false;
        const auto pcfg = xtc::ht::loadPersistedConfig (sigFolder, &cfgLoaded, &cfgHealed);
        if (cfgLoaded)
        {
            if (cfgHealed)
                xtc::ht::savePersistedConfig (pcfg, sigFolder);
            htConfigEnabled.store (pcfg.enabled, std::memory_order_relaxed);
            publishCfgZero (pcfg);
            cfgSpeakerGeomManual.store (pcfg.speakerGeometryManual, std::memory_order_relaxed);
            const float prevAng  = cfgSpeakerHalfAngleDeg.exchange (pcfg.speakerHalfAngleDeg, std::memory_order_relaxed);
            const float prevDist = cfgSpeakerDistCm.exchange       (pcfg.speakerDistCm, std::memory_order_relaxed);
            if (std::abs (prevAng - pcfg.speakerHalfAngleDeg) > 0.05f || std::abs (prevDist - pcfg.speakerDistCm) > 0.5f)
                dirty = true;
        }
        if (! headTrackCtrlShm.isOpenWritable())
            headTrackCtrlShm.open (mapFile, true);
        if (headTrackCtrlShm.isOpenWritable())
        {
            xtc::ht::ControlBlock ctrl {};
            if (! headTrackCtrlShm.readControl (ctrl))
            {
                if (! headTrackCtrlShm.isControlInitialized())
                {
                    readOrInitControlBlock (pcfg, ctrl);
                    headTrackCtrlShm.writeControl (ctrl);
                }
                else
                {
                    ctrl.enabled = pcfg.enabled ? 1u : 0u;
                }
            }
            else if (cfgHealed || pcfg.hasZero)
            {
                // Single-writer SHM sync: keep ControlBlock's zero, distance & acousticScale aligned with persisted config
                // after tracker updates or 39-1/40-1 auto-heals, without disturbing active tokens.
                xtc::ht::PoseBlock pose {};
                const bool poseOk = headTrackCtrlShm.readPose (pose);
                const int64_t nowMs = xtc::ht::nowEpochMs();
                const bool controlQuiet = (nowMs - ctrl.updatedMs > 1500);
                const bool recenterSettled = (! poseOk || pose.appliedRecenterTok == ctrl.recenterToken || nowMs - ctrl.updatedMs > 3000);
                const bool scaleDiff = std::abs (ctrl.acousticScaleFactor - pcfg.acousticScaleFactor) > 0.005f;
                const bool zeroDiff  = pcfg.hasZero
                                    && (std::abs (ctrl.cameraDistCm - pcfg.cameraDistCm) > 0.05f
                                     || std::abs (ctrl.zeroCx - pcfg.zeroCx) > 1.0e-4f
                                     || std::abs (ctrl.zeroCy - pcfg.zeroCy) > 1.0e-4f
                                     || std::abs (ctrl.zeroFaceW - pcfg.zeroFaceW) > 1.0e-4f
                                     || std::abs (ctrl.zeroYawDeg - pcfg.zeroYawDeg) > 0.05f);
                if ((cfgHealed && (scaleDiff || zeroDiff)) || (controlQuiet && recenterSettled && (zeroDiff || scaleDiff)))
                {
                    ctrl.acousticScaleFactor = pcfg.acousticScaleFactor;
                    if (pcfg.hasZero)
                    {
                        ctrl.cameraDistCm = pcfg.cameraDistCm;
                        ctrl.zeroCx       = pcfg.zeroCx;
                        ctrl.zeroCy       = pcfg.zeroCy;
                        ctrl.zeroFaceW    = pcfg.zeroFaceW;
                        ctrl.zeroYawDeg   = pcfg.zeroYawDeg;
                    }
                    headTrackCtrlShm.writeControl (ctrl);
                }
            }
           #if JUCE_WINDOWS
            const bool htOn = (ctrl.enabled != 0);
            const bool wantDaemon = htOn || xtc::updater::isAutoUpdateEnabled (sigFolder);
            if (wantDaemon)
            {
                const bool suppress = ! htOn && xtc::updater::wasTrackerUserExitedThisBoot (sigFolder);
                xtc::ht::ensureTrackerProcessState (true, headTrackCtrlShm, ! htOn, suppress);
            }
           #endif
        }
    }
    else
    {
        bool engLoaded = false;
        const auto pcfg = xtc::ht::loadPersistedConfig (sigFolder, &engLoaded);
        if (engLoaded)
        {
            htConfigEnabled.store (pcfg.enabled, std::memory_order_relaxed);
            publishCfgZero (pcfg);
            cfgSpeakerGeomManual.store (pcfg.speakerGeometryManual, std::memory_order_relaxed);
            const float prevAng  = cfgSpeakerHalfAngleDeg.exchange (pcfg.speakerHalfAngleDeg, std::memory_order_relaxed);
            const float prevDist = cfgSpeakerDistCm.exchange       (pcfg.speakerDistCm, std::memory_order_relaxed);
            if (std::abs (prevAng - pcfg.speakerHalfAngleDeg) > 0.05f || std::abs (prevDist - pcfg.speakerDistCm) > 0.5f)
                dirty = true;
        }
    }

    // Open dedicated read-only audio-thread mapping once (never closed/unmapped while processor lives!)
    if (! headTrackAudioShm.isOpen())
        headTrackAudioShm.open (mapFile, false);
    pollHeadTrackRoomVision();
}

void ClearXtcProcessor::pollHeadTrackRoomVision() noexcept
{
    bool secDet = simSecondListener.load (std::memory_order_acquire);
    // 43-4: Keep RoomVisionBlock polling active during A/B compare-off so 2nd-listener badge & room fingerprint stay live
    if (! secDet && headTrackAudioShm.isOpen())
    {
        xtc::ht::RoomVisionBlock rv {};
        if (headTrackAudioShm.readRoomVision (rv) && rv.updatedMs > 0 && (xtc::ht::nowEpochMs() - rv.updatedMs) < 12000)
        {
            secDet = ((rv.flags & 2u) != 0u);
            if ((rv.flags & 1u) != 0u)
            {
                const juce::SpinLock::ScopedTryLockType tl (visFpLock);
                if (tl.isLocked())
                {
                    std::memcpy (liveVisFp.data(), rv.visFp, 32);
                    liveVisFpValid.store (true, std::memory_order_release);
                }
            }
        }
    }
    liveSecondListener.store (secDet, std::memory_order_relaxed);
}

bool ClearXtcProcessor::isHeadTrackingEnabled() const
{
    if (simPoseEnabled.load (std::memory_order_relaxed))
        return true;
    const juce::ScopedLock sl (htCtrlLock);
    xtc::ht::ControlBlock ctrl {};
    if (headTrackCtrlShm.isOpen() && headTrackCtrlShm.readControl (ctrl))
        return ctrl.enabled != 0;
    if (headTrackAudioShm.isOpen() && headTrackAudioShm.readControl (ctrl))
        return ctrl.enabled != 0;
    return htConfigEnabled.load (std::memory_order_relaxed);
}

void ClearXtcProcessor::setHeadTrackingEnabled (bool enable)
{
    const juce::ScopedLock sl (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
    if (! headTrackCtrlShm.isOpenWritable())
        headTrackCtrlShm.open (mapFile, true);
    if (! headTrackAudioShm.isOpen())
        headTrackAudioShm.open (mapFile, false);

    auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
    pcfg.enabled = enable;
    xtc::ht::savePersistedConfig (pcfg, sigFolder);
    htConfigEnabled.store (enable, std::memory_order_relaxed);

    xtc::ht::ControlBlock ctrl {};
    readOrInitControlBlock (pcfg, ctrl);
    ctrl.updatedMs = xtc::ht::nowEpochMs();
    ctrl.enabled   = enable ? 1u : 0u;
    headTrackCtrlShm.writeControl (ctrl);

   #if JUCE_WINDOWS
    if (enable)
        xtc::updater::clearTrackerUserExited (sigFolder);
    const bool wantDaemon = enable || xtc::updater::isAutoUpdateEnabled (sigFolder);
    const bool suppress   = ! enable && xtc::updater::wasTrackerUserExitedThisBoot (sigFolder);
    xtc::ht::ensureTrackerProcessState (wantDaemon, headTrackCtrlShm, ! enable, suppress);
   #endif
}

void ClearXtcProcessor::triggerHeadTrackRecenter (bool thisIsTheMeasuredSeat)
{
    const juce::ScopedLock sl (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
    if (! headTrackCtrlShm.isOpenWritable())
        headTrackCtrlShm.open (mapFile, true);
    auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
    xtc::ht::ControlBlock ctrl {};
    readOrInitControlBlock (pcfg, ctrl);
    ctrl.updatedMs = xtc::ht::nowEpochMs();
    ++ctrl.recenterToken;
    pcfg.recenterToken = ctrl.recenterToken;
    const auto seat = xtc::ht::loadSeatZero (sigFolder);
    xtc::ht::PoseBlock pose {};
    const bool seen = headTrackCtrlShm.readPose (pose) && pose.status == xtc::ht::kStatusTracking;
    const float seenAsp = xtc::ht::frameAspectOf (pose);
    if (thisIsTheMeasuredSeat || ! seat.valid || webcamElsewhere() || seat.earsId != earsFileId()
        || (! webcamStands() && xtc::ht::webcamMovedSince (seat, seen ? pose.rawFaceW : pcfg.zeroFaceW,
                                                           seen ? pose.rawCy : pcfg.zeroCy,
                                                           pcfg.lensTanHalfHfov2, pcfg.lensRadialK1,
                                                           seen ? pose.rawCx : pcfg.zeroCx, seenAsp)))
    {
        seatPendingToken   = ctrl.recenterToken;
        seatPendingSinceMs = ctrl.updatedMs;
    }
    xtc::ht::savePersistedConfig (pcfg, sigFolder);
    headTrackCtrlShm.writeControl (ctrl);
    seatCheckedMs = 0;
}

//==============================================================================
// Webcam zero <-> measured seat
std::string ClearXtcProcessor::earsFileId()
{
    const auto f = getMyEarsFile();
    if (f == juce::File() || ! f.existsAsFile())
        return {};
    const int64_t stamp = f.getLastModificationTime().toMilliseconds() * 31 + f.getSize();
    if (stamp != seatEarsStamp || seatEarsId.empty())
    {
        const auto id = xtc::ht::computeEarsFileIdUtf8 (f.getFullPathName().toStdString());
        if (id.empty())
            return {};
        seatEarsId    = id;
        seatEarsStamp = stamp;
        const juce::SpinLock::ScopedLockType slId (seatIdCacheLock);
        seatEarsIdSnapshot    = id;
        seatEarsStampSnapshot = stamp;
    }
    return seatEarsId;
}

void ClearXtcProcessor::rememberSeatZero (const xtc::ht::PersistedConfig& zero, const std::string& folder)
{
    xtc::ht::SeatZero s;
    s.earsId  = earsFileId();
    s.camera  = zero.preferredCamera;
    s.cx      = zero.zeroCx;
    s.cy      = zero.zeroCy;
    s.faceW   = zero.zeroFaceW;
    s.yawDeg  = zero.zeroYawDeg;
    s.camDistCm = zero.cameraDistCm;
    s.savedMs = xtc::ht::nowEpochMs();
    if (s.earsId.empty() || ! xtc::ht::saveSeatZero (s, folder))
        return;
    std::vector<float> tpl (48 * 36);                 // the face picture that goes with it (turn = 0 there)
    xtc::ht::RefFaceSize size;
    if (xtc::ht::loadRefTemplateFile (tpl.data(), tpl.size(), xtc::ht::refTemplateFilePathUtf8 (folder), &size))
        xtc::ht::saveRefTemplateFile (tpl.data(), tpl.size(), xtc::ht::seatTemplateFilePathUtf8 (folder), size);
}

// The tracker sees that no zero of the past fits: the webcam stands in another place now
bool ClearXtcProcessor::webcamElsewhere() const
{
    xtc::ht::ControlBlock ctrl {};
    xtc::ht::PoseBlock pose {};
    return getHeadTrackState (ctrl, pose) && pose.status == xtc::ht::kStatusTracking && pose.zeroCalibrated == xtc::ht::kZeroOutOfReach
        && xtc::ht::nowEpochMs() - pose.heartbeatMs < 2000;
}

float ClearXtcProcessor::webcamAspect() const
{
    xtc::ht::ControlBlock ctrl {};
    xtc::ht::PoseBlock pose {};
    getHeadTrackState (ctrl, pose);
    return xtc::ht::frameAspectOf (pose);
}

// The tracker sees by the room in the picture that the webcam stands where it stood: a zero far from the seat is only another place
bool ClearXtcProcessor::webcamStands() const
{
    xtc::ht::ControlBlock ctrl {};
    xtc::ht::PoseBlock pose {};
    return getHeadTrackState (ctrl, pose) && pose.zeroCalibrated == xtc::ht::kZeroInRoom && xtc::ht::nowEpochMs() - pose.heartbeatMs < 2000;
}

ClearXtcProcessor::SeatZeroState ClearXtcProcessor::getSeatZeroState()
{
    bool didRememberSeat = false;
    SeatZeroState snap;
    {
        const juce::ScopedLock sl (htCtrlLock);
        const int64_t now = xtc::ht::nowEpochMs();
        if (seatCheckedMs != 0 && now - seatCheckedMs < 400)
            return seatState;
        seatCheckedMs = now;
        const auto folder = getSignalFolder().getFullPathName().toStdString();
        const auto cfg = xtc::ht::loadPersistedConfig (folder);
        if (seatPendingToken != 0)
        {
            // The tracker saves the new zero first and then publishes the token it has applied
            xtc::ht::PoseBlock pose {};
            if (headTrackCtrlShm.readPose (pose) && pose.appliedRecenterTok == seatPendingToken)
            {
                rememberSeatZero (xtc::ht::loadPersistedConfig (folder), folder);
                seatPendingToken = 0;
                didRememberSeat = true;
            }
            else if (now - seatPendingSinceMs > 5000)
                seatPendingToken = 0;                     // no face at that moment: the tracker has dropped it, the old zero stays
        }
        const auto seat = xtc::ht::loadSeatZero (folder);
        const float aspect = webcamAspect();
        seatState = SeatZeroState {};
        seatState.hasZero = cfg.hasZero; seatState.zeroCx = cfg.zeroCx; seatState.zeroCy = cfg.zeroCy; seatState.zeroFaceW = cfg.zeroFaceW;
        seatState.followed = cfg.zeroFollowed;
        if (seat.valid && cfg.hasZero && seatPendingToken == 0 && ! webcamElsewhere() && seat.earsId == earsFileId() && seat.camera == cfg.preferredCamera
            && (webcamStands() || ! xtc::ht::webcamMovedSince (seat, cfg.zeroFaceW, cfg.zeroCy, cfg.lensTanHalfHfov2, cfg.lensRadialK1, cfg.zeroCx, aspect)))
        {
            seatState.known = true;
            xtc::ht::zeroOffsetFromSeat (seat, cfg, cfg.mirrorX, cfg.acousticScaleFactor, seatState.xCm, seatState.zCm, aspect);
            float uZeroCx = cfg.zeroCx, uZeroCy = cfg.zeroCy, uZeroW = cfg.zeroFaceW;
            float uSeatCx = seat.cx,    uSeatCy = seat.cy,    uSeatW = seat.faceW;
            if (std::abs (cfg.lensRadialK1) >= 1.0e-5f)
            {
                xtc::ht::undistortNormPose (cfg.zeroCx, cfg.zeroCy, cfg.zeroFaceW, cfg.lensTanHalfHfov2, cfg.lensRadialK1, aspect, uZeroCx, uZeroCy, uZeroW);
                xtc::ht::undistortNormPose (seat.cx,    seat.cy,    seat.faceW,    cfg.lensTanHalfHfov2, cfg.lensRadialK1, aspect, uSeatCx, uSeatCy, uSeatW);
            }
            seatState.yCm = xtc::ht::computeHeightCm (uZeroCy, uZeroW, uSeatCy, uSeatW,
                                                      xtc::ht::distanceByFaceCm (uSeatW, cfg.lensTanHalfHfov2),
                                                      cfg.acousticScaleFactor, aspect, cfg.lensTanHalfHfov2);
            // What a wrong zero costs on the user's own ears (250-1000 Hz, same day): 2.5 cm sideways ~-2.5 dB, 4 cm sideways -4.2 dB,
            // 4 cm vertical height ~-5 dB (height is not tracked by the filters), and >6.5 cm depth pushes PoseBlend off the front filter.
            seatState.off = std::abs (seatState.xCm) > 2.5f || std::abs (seatState.zCm) > 6.5f || std::abs (seatState.yCm) > 3.5f;
        }
        snap = seatState;
    }
    if (didRememberSeat)
        syncActiveEarProfile();
    return snap;
}

bool ClearXtcProcessor::restoreSeatZero()
{
    {
        const juce::ScopedLock sl (htCtrlLock);
        const auto folder = getSignalFolder().getFullPathName().toStdString();
        const auto seat = xtc::ht::loadSeatZero (folder);
        const auto cfg = xtc::ht::loadPersistedConfig (folder);
        if (! seat.valid || webcamElsewhere() || seat.earsId != earsFileId()
            || (! webcamStands() && xtc::ht::webcamMovedSince (seat, cfg.zeroFaceW, cfg.zeroCy, cfg.lensTanHalfHfov2, cfg.lensRadialK1, cfg.zeroCx, webcamAspect())))
            return false;
        // Applying a zero also promotes the pending face picture: use the seat's own, or keep the present one
        std::vector<float> tpl (48 * 36);
        xtc::ht::RefFaceSize size;
        if (xtc::ht::loadRefTemplateFile (tpl.data(), tpl.size(), xtc::ht::seatTemplateFilePathUtf8 (folder), &size)
            || xtc::ht::loadRefTemplateFile (tpl.data(), tpl.size(), xtc::ht::refTemplateFilePathUtf8 (folder), &size))
            xtc::ht::saveRefTemplateFile (tpl.data(), tpl.size(), xtc::ht::pendingRefTemplateFilePathUtf8 (folder), size);
        seatPendingToken = 0;
        restoringSeat = true;
        applyUnifiedHeadTrackCalibration (cfg.enabled, cfg.mirrorX, cfg.acousticScaleFactor, true, seat.cx, seat.cy, seat.faceW, seat.yawDeg);
        restoringSeat = false;
        seatCheckedMs = 0;
    }
    syncActiveEarProfile();
    return true;
}

void ClearXtcProcessor::setHeadTrackMirrorX (bool mirror)
{
    const juce::ScopedLock sl (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
    if (! headTrackCtrlShm.isOpenWritable()) headTrackCtrlShm.open (mapFile, true);
    auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
    pcfg.mirrorX = mirror;
    xtc::ht::savePersistedConfig (pcfg, sigFolder);

    xtc::ht::ControlBlock ctrl {};
    readOrInitControlBlock (pcfg, ctrl);
    ctrl.updatedMs = xtc::ht::nowEpochMs();
    ctrl.mirrorX   = mirror ? 1u : 0u;
    headTrackCtrlShm.writeControl (ctrl);
}

void ClearXtcProcessor::setHeadTrackAcousticScale (float scale)
{
    scale = juce::jlimit (0.35f, 2.8f, scale);
    {
        const juce::ScopedLock sl (htCtrlLock);
        const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
        const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
        if (! headTrackCtrlShm.isOpenWritable()) headTrackCtrlShm.open (mapFile, true);
        auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
        pcfg.acousticScaleFactor = scale;
        xtc::ht::savePersistedConfig (pcfg, sigFolder);
        publishCfgZero (pcfg);

        xtc::ht::ControlBlock ctrl {};
        readOrInitControlBlock (pcfg, ctrl);
        ctrl.updatedMs           = xtc::ht::nowEpochMs();
        ctrl.acousticScaleFactor = scale;
        headTrackCtrlShm.writeControl (ctrl);
    }
    syncActiveEarProfile();
}

void ClearXtcProcessor::triggerHeadTrackPendingTemplateSnapshot()
{
    const juce::ScopedLock sl (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
    if (! headTrackCtrlShm.isOpenWritable()) headTrackCtrlShm.open (mapFile, true);
    const auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
    xtc::ht::ControlBlock ctrl {};
    readOrInitControlBlock (pcfg, ctrl);
    ctrl.updatedMs       = xtc::ht::nowEpochMs();
    ctrl.pendingTplToken = xtc::ht::nextPendingTplSnapshot (ctrl.pendingTplToken);
    headTrackCtrlShm.writeControl (ctrl);
}

void ClearXtcProcessor::cancelHeadTrackPendingTemplateSnapshot()
{
    const juce::ScopedLock sl (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
    if (! headTrackCtrlShm.isOpenWritable()) headTrackCtrlShm.open (mapFile, true);
    const auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
    xtc::ht::ControlBlock ctrl {};
    readOrInitControlBlock (pcfg, ctrl);
    if (ctrl.pendingTplToken == 0u || (ctrl.pendingTplToken & xtc::ht::kPendingTplCancelBit) != 0u)
        return;
    ctrl.updatedMs       = xtc::ht::nowEpochMs();
    ctrl.pendingTplToken = xtc::ht::cancelPendingTplValue (ctrl.pendingTplToken);
    headTrackCtrlShm.writeControl (ctrl);
}

void ClearXtcProcessor::applyUnifiedHeadTrackCalibration (bool enableTracking, bool mirrorX, float acousticScale,
                                                          bool hasZero, float zeroCx, float zeroCy, float zeroFaceW, float zeroYawDeg,
                                                          bool syncActiveProfileNow, float faceDepthScale,
                                                          float lensTanHalfHfov2, float lensRadialK1)
{
    acousticScale = juce::jlimit (0.35f, 2.8f, acousticScale);
    bool shouldSyncProfile = false;
    {
        const juce::ScopedLock sl (htCtrlLock);
        shouldSyncProfile = syncActiveProfileNow && ! restoringSeat;
        const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
        const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
        if (! headTrackCtrlShm.isOpenWritable())
            headTrackCtrlShm.open (mapFile, true);
        if (! headTrackAudioShm.isOpen())
            headTrackAudioShm.open (mapFile, false);

        auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
        const float prevDepthScale = pcfg.faceDepthScale;
        const float prevLensT      = pcfg.lensTanHalfHfov2;
        const float prevLensK1     = pcfg.lensRadialK1;
        pcfg.enabled             = enableTracking;
        pcfg.mirrorX             = mirrorX;
        pcfg.acousticScaleFactor = acousticScale;
        if (faceDepthScale > 0.1f)
            pcfg.faceDepthScale  = juce::jlimit (0.72f, 1.32f, faceDepthScale);
        if (lensTanHalfHfov2 > 0.5f)
        {
            pcfg.lensTanHalfHfov2       = xtc::ht::clampTanHalfHfov2 (lensTanHalfHfov2);
            pcfg.lensAcousticCalibrated = true;
        }
        if (std::abs (lensRadialK1) <= 1.0f)
        {
            pcfg.lensRadialK1           = xtc::ht::clampRadialK1 (lensRadialK1);
            pcfg.lensAcousticCalibrated = true;
        }
        const bool opticsChanged = std::abs (pcfg.faceDepthScale - prevDepthScale) > 0.004f
                                || std::abs (pcfg.lensTanHalfHfov2 - prevLensT) > 0.002f
                                || std::abs (pcfg.lensRadialK1 - prevLensK1) > 0.001f;
        if (hasZero)
        {
            pcfg.hasZero    = true;
            pcfg.zeroCx     = juce::jlimit (0.05f, 0.95f, zeroCx);
            pcfg.zeroCy     = juce::jlimit (0.05f, 0.95f, zeroCy);
            pcfg.zeroFaceW  = juce::jlimit (0.02f, 0.85f, zeroFaceW);
            pcfg.zeroYawDeg = juce::jlimit (-45.0f, 45.0f, zeroYawDeg);
            pcfg.cameraDistCm = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                               pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, webcamAspect());
            // Promote pending Zone-0 refTpl immediately on disk too in case tracker daemon is not running yet
            std::vector<float> tmpTpl (48 * 36);
            xtc::ht::RefFaceSize size;
            const auto pendPath = xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolder);
            const auto livePath = xtc::ht::refTemplateFilePathUtf8 (sigFolder);
            if (xtc::ht::loadRefTemplateFile (tmpTpl.data(), tmpTpl.size(), pendPath, &size))
            {
                size.depthScale = pcfg.faceDepthScale;
                xtc::ht::saveRefTemplateFile (tmpTpl.data(), tmpTpl.size(), pendPath, size);
                xtc::ht::saveRefTemplateFile (tmpTpl.data(), tmpTpl.size(), livePath, size);
            }
        }
        else if (opticsChanged && pcfg.hasZero && pcfg.zeroFaceW > 0.02f)
        {
            // Keep cameraDistCm consistent when lens optics calibrate without replacing zero
            pcfg.cameraDistCm = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                               pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, webcamAspect());
        }
        xtc::ht::savePersistedConfig (pcfg, sigFolder);
        if (hasZero && ! restoringSeat)
        {
            rememberSeatZero (pcfg, sigFolder);           // a zero from the measurement itself, or found by ear for it
            seatPendingToken = 0;
            seatCheckedMs = 0;
        }
        htConfigEnabled.store (enableTracking, std::memory_order_relaxed);
        publishCfgZero (pcfg);

        xtc::ht::ControlBlock ctrl {};
        readOrInitControlBlock (pcfg, ctrl);
        ctrl.updatedMs           = xtc::ht::nowEpochMs();
        ctrl.enabled             = enableTracking ? 1u : 0u;
        ctrl.mirrorX             = mirrorX ? 1u : 0u;
        ctrl.cameraDistCm        = pcfg.cameraDistCm;
        ctrl.acousticScaleFactor = acousticScale;
        if (hasZero || opticsChanged)
        {
            ++ctrl.customZeroToken;
            if (ctrl.customZeroToken == 0) ctrl.customZeroToken = 1u;
            ctrl.zeroCx     = pcfg.zeroCx;
            ctrl.zeroCy     = pcfg.zeroCy;
            ctrl.zeroFaceW  = pcfg.hasZero ? pcfg.zeroFaceW : 0.0f;
            ctrl.zeroYawDeg = pcfg.hasZero ? pcfg.zeroYawDeg : 0.0f;
        }
        headTrackCtrlShm.writeControl (ctrl);

       #if JUCE_WINDOWS
        if (enableTracking)
            xtc::updater::clearTrackerUserExited (sigFolder);
        const bool wantDaemon = enableTracking || xtc::updater::isAutoUpdateEnabled (sigFolder);
        const bool suppress   = ! enableTracking && xtc::updater::wasTrackerUserExitedThisBoot (sigFolder);
        xtc::ht::ensureTrackerProcessState (wantDaemon, headTrackCtrlShm, ! enableTracking, suppress);
       #endif
    }
    if (shouldSyncProfile)
        syncActiveEarProfile();
}

void ClearXtcProcessor::setHeadTrackPreferredCamera (const juce::String& camName)
{
    const juce::ScopedLock sl (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
    if (! headTrackCtrlShm.isOpenWritable()) headTrackCtrlShm.open (mapFile, true);
    auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
    const std::string newCam = camName.toStdString();
    if (pcfg.preferredCamera != newCam)
    {
        // Reset per-camera lens calibration immediately even if tracker daemon is currently OFF
        pcfg.preferredCamera        = newCam;
        pcfg.lensTanHalfHfov2       = xtc::ht::kDefaultTanHalfHfov2;
        pcfg.lensRadialK1           = 0.0f;
        pcfg.lensAcousticCalibrated = false;
        if (pcfg.hasZero && pcfg.zeroFaceW > 0.02f)
            pcfg.cameraDistCm = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                               pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, webcamAspect());
    }
    xtc::ht::savePersistedConfig (pcfg, sigFolder);

    xtc::ht::ControlBlock ctrl {};
    readOrInitControlBlock (pcfg, ctrl);
    ctrl.updatedMs    = xtc::ht::nowEpochMs();
    ctrl.cameraDistCm = pcfg.cameraDistCm;
    std::snprintf (ctrl.preferredCamera, sizeof (ctrl.preferredCamera), "%s", pcfg.preferredCamera.c_str());
    headTrackCtrlShm.writeControl (ctrl);
}

void ClearXtcProcessor::renewHeadTrackPreviewLease (int64_t durationMs)
{
    const juce::ScopedLock sl (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
    if (! headTrackCtrlShm.isOpenWritable()) headTrackCtrlShm.open (mapFile, true);
    const int64_t untilMs = xtc::ht::nowEpochMs() + juce::jmax<int64_t> (500, durationMs);
    if (headTrackCtrlShm.writePreviewLease (untilMs))
        return;
    xtc::ht::ControlBlock ctrl {};
    if (! headTrackCtrlShm.readControl (ctrl))
    {
        if (headTrackCtrlShm.isControlInitialized())
            return;
        const auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
        readOrInitControlBlock (pcfg, ctrl);
    }
    ctrl.previewUntilMs = untilMs;
    headTrackCtrlShm.writeControl (ctrl);
}

xtc::aim::Probe ClearXtcProcessor::makeAimProbe()
{
    if (! myEarsFullLoaded.load (std::memory_order_acquire))
        checkMyEarsFile (true);
    xtc::MeasuredSet ears;
    {
        const juce::ScopedLock sl (designLock);
        ears = myEars;
    }
    if (ears.empty() || ! ears.perEar)
        return {};
    const double fs = 48000.0;
    auto prm = readParams (fs, &ears);
    prm.sideToneMatch = 0.0;       // the probe (1.5-4 kHz) listens for what the plain XTC filter fails to cancel
    prm.sideNaturalHz = 0.0;
    const auto r = xtc::design (prm);
    const auto* hL = &r.hd;
    const auto* hR = r.hdR.empty() ? &r.hd : &r.hdR;
    for (const auto& pose : r.poseBank)
        if (pose.kind == xtc::dyn::kPoseCenterTracked && ! pose.hdR.empty()) { hL = &pose.hd; hR = &pose.hdR; }
    return xtc::aim::makeProbe (*hL, *hR, r.latency, fs, ears.front, ears.gridFs);
}

bool ClearXtcProcessor::getHeadTrackState (xtc::ht::ControlBlock& outCtrl, xtc::ht::PoseBlock& outPose) const
{
    const juce::ScopedLock sl (htCtrlLock);
    const auto mapFile = getHeadTrackMapFile().getFullPathName().toStdString();
    if (! engineStatusWriter)
    {
        if (! headTrackCtrlShm.isOpenWritable())
            headTrackCtrlShm.open (mapFile, true);
    }
    else if (! headTrackCtrlShm.isOpen())
    {
        headTrackCtrlShm.open (mapFile, false);
    }
    const bool cOk = headTrackCtrlShm.readControl (outCtrl);
    const bool pOk = headTrackCtrlShm.readPose (outPose);
    if (! cOk)
    {
        const auto pcfg = xtc::ht::loadPersistedConfig (getSignalFolder().getFullPathName().toStdString());
        outCtrl.enabled             = pcfg.enabled ? 1u : 0u;
        outCtrl.mirrorX             = pcfg.mirrorX ? 1u : 0u;
        outCtrl.cameraDistCm        = pcfg.cameraDistCm;
        outCtrl.acousticScaleFactor = pcfg.acousticScaleFactor;
        if (pcfg.hasZero)
        {
            outCtrl.zeroCx     = pcfg.zeroCx;
            outCtrl.zeroCy     = pcfg.zeroCy;
            outCtrl.zeroFaceW  = pcfg.zeroFaceW;
            outCtrl.zeroYawDeg = pcfg.zeroYawDeg;
        }
        std::snprintf (outCtrl.preferredCamera, sizeof (outCtrl.preferredCamera), "%s", pcfg.preferredCamera.c_str());
    }
    return cOk || pOk;
}

bool ClearXtcProcessor::getHeadTrackPrecision (xtc::ht::PosePrecisionBlock& outPrec) const
{
    if (headTrackAudioShm.isOpen() && headTrackAudioShm.readPrecision (outPrec))
        return true;
    const juce::ScopedLock sl (htCtrlLock);
    if (! headTrackCtrlShm.isOpen())
    {
        const auto mapFile = getHeadTrackMapFile().getFullPathName().toStdString();
        headTrackCtrlShm.open (mapFile, ! engineStatusWriter);
    }
    return headTrackCtrlShm.isOpen() && headTrackCtrlShm.readPrecision (outPrec);
}

//==============================================================================
// Multi-listener ear profiles
void ClearXtcProcessor::applyProfileHeadTrackState (const xtc::profiles::ProfileHeadTrack& ht)
{
    const juce::ScopedLock sl (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto mapFile   = getHeadTrackMapFile().getFullPathName().toStdString();
    if (! headTrackCtrlShm.isOpenWritable())
        headTrackCtrlShm.open (mapFile, true);
    if (! headTrackAudioShm.isOpen())
        headTrackAudioShm.open (mapFile, false);

    // Preserve global hardware preferences (enabled, preferredCamera, mirrorX) and room map!
    auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
    xtc::profiles::applyProfileHeadTrackToConfig (ht, pcfg, webcamAspect());
    xtc::ht::savePersistedConfig (pcfg, sigFolder);

    publishCfgZero (pcfg);
    speakerGeomSetInSession.store (false, std::memory_order_relaxed);
    cfgSpeakerGeomManual.store (pcfg.speakerGeometryManual, std::memory_order_relaxed);
    const float prevAng  = cfgSpeakerHalfAngleDeg.exchange (pcfg.speakerHalfAngleDeg, std::memory_order_relaxed);
    const float prevDist = cfgSpeakerDistCm.exchange       (pcfg.speakerDistCm, std::memory_order_relaxed);
    if (std::abs (prevAng - pcfg.speakerHalfAngleDeg) > 0.05f || std::abs (prevDist - pcfg.speakerDistCm) > 0.5f)
        dirty = true;

    seatPendingToken = 0;
    seatCheckedMs    = 0;
    seatEarsStamp    = 0;
    seatEarsId.clear();
    {
        const juce::SpinLock::ScopedLockType slId (seatIdCacheLock);
        seatEarsIdSnapshot.clear();
        seatEarsStampSnapshot = 0;
    }

    xtc::ht::ControlBlock ctrl {};
    readOrInitControlBlock (pcfg, ctrl);
    ctrl.updatedMs           = xtc::ht::nowEpochMs();
    ctrl.cameraDistCm        = pcfg.cameraDistCm;
    ctrl.acousticScaleFactor = pcfg.acousticScaleFactor;
    ++ctrl.customZeroToken;
    if (ctrl.customZeroToken == 0u) ctrl.customZeroToken = 1u;
    ctrl.zeroCx     = pcfg.zeroCx;
    ctrl.zeroCy     = pcfg.zeroCy;
    ctrl.zeroFaceW  = pcfg.hasZero ? pcfg.zeroFaceW : 0.0f;   // 0.0f signals tracker to clear zero + refTpl
    ctrl.zeroYawDeg = pcfg.hasZero ? pcfg.zeroYawDeg : 0.0f;
    headTrackCtrlShm.writeControl (ctrl);
}

void ClearXtcProcessor::notifyEarsFileReplaced()
{
    {
        const juce::ScopedLock sl (htCtrlLock);
        seatEarsStamp = 0;
        seatEarsId.clear();
        seatCheckedMs = 0;
        const juce::SpinLock::ScopedLockType slId (seatIdCacheLock);
        seatEarsIdSnapshot.clear();
        seatEarsStampSnapshot = 0;
    }
    bumpEarsStamp();
    checkMyEarsFile (true);
}

xtc::profiles::ProfileStoreState ClearXtcProcessor::getEarProfiles() const
{
    const juce::ScopedLock sl (profileLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto earsFile  = getMyEarsFile();
    const auto earsPath  = earsFile != juce::File() ? earsFile.getFullPathName().toStdString() : std::string();
    return xtc::profiles::ensureInitialized (sigFolder, earsPath);
}

juce::String ClearXtcProcessor::getActiveEarProfileName() const
{
    const auto st = getEarProfiles();
    if (const auto* act = st.active())
        return juce::String::fromUTF8 (act->name.c_str());
    return juce::String::fromUTF8 (xtc::profiles::defaultProfileNameUtf8().c_str());
}

bool ClearXtcProcessor::syncActiveEarProfile()
{
    const juce::ScopedLock sl (profileLock);
    const juce::ScopedLock slHt (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto earsFile  = getMyEarsFile();
    if (earsFile == juce::File() || ! earsFile.existsAsFile())
        return true;                                        // nobody has measured yet
    return xtc::profiles::syncActiveProfile (sigFolder, earsFile.getFullPathName().toStdString());
}

bool ClearXtcProcessor::reloadActiveEarProfile()
{
    const juce::ScopedLock slEars (myEarsCheckLock);
    {
        const juce::ScopedLock sl (profileLock);
        const juce::ScopedLock slHt (htCtrlLock);
        const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
        const auto earsFile  = getMyEarsFile();
        const auto activeId  = xtc::profiles::loadIndex (sigFolder).activeId;
        xtc::profiles::ProfileHeadTrack ht;
        bool hasRefTpl = false;
        if (earsFile == juce::File() || activeId.empty()
            || ! xtc::profiles::activateProfile (sigFolder, earsFile.getFullPathName().toStdString(), activeId, ht, hasRefTpl, false))
            return false;
        applyProfileHeadTrackState (ht);
    }
    bumpEarsStamp();
    checkMyEarsFile (true);
    return true;
}

void ClearXtcProcessor::setSpeakerGeometry (float halfAngleDeg, float distCm, bool manual, bool syncActiveProfileNow,
                                            float distWeight, float distLagUs)
{
    halfAngleDeg = xtc::ht::clampSpeakerHalfAngle (halfAngleDeg);
    distCm       = xtc::ht::clampSpeakerDistCm (distCm);
    const juce::ScopedLock slEars (myEarsCheckLock);
    speakerGeomSetInSession.store (true, std::memory_order_relaxed);
    {
        const juce::ScopedLock slProf (profileLock);
        const juce::ScopedLock sl (htCtrlLock);
        const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
        auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
        pcfg.speakerHalfAngleDeg   = halfAngleDeg;
        if (distWeight >= 0.0f || std::abs (pcfg.speakerDistCm - distCm) > 0.05f)
        {
            pcfg.speakerDistWeight = distWeight >= 0.0f ? xtc::ht::clampSpeakerDistWeight (distWeight) : xtc::ht::usualDistWeight (distCm);
            pcfg.speakerDistLagUs  = distWeight >= 0.0f ? xtc::ht::clampSpeakerDistLagUs  (distLagUs)  : 0.0f;
        }
        pcfg.speakerDistCm         = distCm;
        pcfg.speakerGeometryManual = manual;
        xtc::ht::savePersistedConfig (pcfg, sigFolder);
        cfgSpeakerHalfAngleDeg.store (halfAngleDeg, std::memory_order_relaxed);
        cfgSpeakerDistCm.store       (distCm, std::memory_order_relaxed);
        cfgSpeakerGeomManual.store   (manual, std::memory_order_relaxed);
        if (syncActiveProfileNow)
        {
            const auto earsFile = getMyEarsFile();
            if (earsFile != juce::File() && earsFile.existsAsFile())
                xtc::profiles::syncActiveProfile (sigFolder, earsFile.getFullPathName().toStdString());
        }
    }
    dirty = true;
    notify();
}

void ClearXtcProcessor::setSpeakerGeometryAuto()
{
    if (! myEarsFullLoaded.load (std::memory_order_acquire))
        checkMyEarsFile (true);
    float autoAng  = xtc::ht::kDefaultSpeakerHalfAngleDeg;
    float autoDist = xtc::ht::kDefaultSpeakerDistCm;
    {
        const juce::ScopedLock dl (designLock);
        if (! myEars.empty())
        {
            if (myEars.hasAutoGeometry)
            {
                autoAng  = xtc::ht::clampSpeakerHalfAngle ((float) xtc::storedHalfAngleDeg (myEars));
                autoDist = xtc::ht::clampSpeakerDistCm    ((float) myEars.autoDistCm);
            }
            else if (myEars.frontItdUs >= 90.0)
            {
                autoAng  = xtc::ht::clampSpeakerHalfAngle ((float) xtc::woodworthAngleDegFromItdUs (myEars.frontItdUs));
                autoDist = myEars.hasPoseGeometry
                         ? xtc::ht::clampSpeakerDistCm ((float) myEars.poseDistCm)
                         : xtc::ht::kDefaultSpeakerDistCm;
            }
            else if (myEars.hasPoseGeometry)
            {
                autoAng  = xtc::ht::clampSpeakerHalfAngle ((float) myEars.poseHalfAngleDeg);
                autoDist = xtc::ht::clampSpeakerDistCm    ((float) myEars.poseDistCm);
            }
        }
    }
    setSpeakerGeometry (autoAng, autoDist, false, true);
}

void ClearXtcProcessor::clearHeadTrackZeroForProfile()
{
    xtc::profiles::ProfileHeadTrack emptyHt;
    emptyHt.hasZero               = false;
    emptyHt.acousticScaleFactor   = 1.0f;
    emptyHt.speakerHalfAngleDeg   = getSpeakerHalfAngleDeg();
    emptyHt.speakerDistCm         = getSpeakerDistCm();
    emptyHt.speakerDistWeight     = 0.0f;
    emptyHt.speakerDistLagUs      = 0.0f;
    emptyHt.speakerGeometryManual = isSpeakerGeometryManual();
    applyProfileHeadTrackState (emptyHt);
}

bool ClearXtcProcessor::registerCurrentAsNewProfile (const juce::String& name, juce::String& errOut)
{
    const juce::ScopedLock slEars (myEarsCheckLock);
    const juce::ScopedLock sl (profileLock);
    const juce::ScopedLock slHt (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto earsFile  = getMyEarsFile();
    if (earsFile == juce::File() || ! earsFile.existsAsFile())
    {
        errOut = juce::String::fromUTF8 ("저장할 귀 측정 파일이 없어요.");
        return false;
    }
    std::string newId;
    if (! xtc::profiles::createProfileFromActive (sigFolder, earsFile.getFullPathName().toStdString(),
                                                  name.toStdString(), newId, /*syncPreviousFirst=*/false))
    {
        errOut = juce::String::fromUTF8 ("새 프로필을 저장하지 못했어요.");
        return false;
    }
    return true;
}

bool ClearXtcProcessor::duplicateCurrentEarProfile (const juce::String& name, juce::String& errOut)
{
    const juce::ScopedLock slEars (myEarsCheckLock);
    const juce::ScopedLock sl (profileLock);
    const juce::ScopedLock slHt (htCtrlLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    const auto earsFile  = getMyEarsFile();
    if (earsFile == juce::File() || ! earsFile.existsAsFile())
    {
        errOut = juce::String::fromUTF8 ("복제할 귀 측정 파일이 없어요.");
        return false;
    }
    std::string newId;
    if (! xtc::profiles::createProfileFromActive (sigFolder, earsFile.getFullPathName().toStdString(),
                                                  name.toStdString(), newId, /*syncPreviousFirst=*/true))
    {
        errOut = juce::String::fromUTF8 ("프로필을 복제하지 못했어요.");
        return false;
    }
    return true;
}

bool ClearXtcProcessor::switchEarProfile (const std::string& profileId, juce::String& errOut)
{
    if (isMeasureBypassed())
    {
        errOut = juce::String::fromUTF8 ("측정 중에는 프로필을 바꿀 수 없어요.");
        return false;
    }
    // Serialize the entire profile switch against the background designer thread's checkMyEarsFile()
    // and checkHeadTrackBridge() (strict lock order: myEarsCheckLock -> profileLock -> htCtrlLock -> designLock,
    // deadlock-free) so neither can read a mid-switch headtrack.cfg or overwrite the newly activated profile.
    const juce::ScopedLock slEars (myEarsCheckLock);
    xtc::profiles::ProfileHeadTrack ht;
    bool hasRefTpl = false;
    {
        const juce::ScopedLock sl (profileLock);
        const juce::ScopedLock slHt (htCtrlLock);
        const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
        const auto earsFile  = getMyEarsFile();
        if (earsFile == juce::File())
        {
            errOut = juce::String::fromUTF8 ("귀 측정 파일 경로를 찾을 수 없어요.");
            return false;
        }
        if (! xtc::profiles::activateProfile (sigFolder, earsFile.getFullPathName().toStdString(), profileId, ht, hasRefTpl))
        {
            errOut = juce::String::fromUTF8 ("선택한 프로필을 불러오지 못했어요.");
            return false;
        }
        applyProfileHeadTrackState (ht);
    }
    juce::ignoreUnused (hasRefTpl);
    bumpEarsStamp();
    checkMyEarsFile (true);
    return true;
}

bool ClearXtcProcessor::renameEarProfile (const std::string& profileId, const juce::String& newName, juce::String& errOut)
{
    const juce::ScopedLock sl (profileLock);
    const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
    if (! xtc::profiles::renameProfile (sigFolder, profileId, newName.toStdString()))
    {
        errOut = juce::String::fromUTF8 ("프로필 이름을 바꾸지 못했어요.");
        return false;
    }
    return true;
}

bool ClearXtcProcessor::deleteEarProfile (const std::string& profileId, juce::String& errOut)
{
    if (isMeasureBypassed())
    {
        errOut = juce::String::fromUTF8 ("측정 중에는 프로필을 삭제할 수 없어요.");
        return false;
    }
    // Strict lock hierarchy: myEarsCheckLock -> profileLock -> htCtrlLock -> ProfileProcessLock.
    // Release ProfileProcessLock before checkMyEarsFile(true) so designLock never starves the 2 s cross-process mutex.
    bool switched = false, deleted = false;
    const juce::ScopedLock slEars (myEarsCheckLock);
    {
        const juce::ScopedLock sl (profileLock);
        const juce::ScopedLock slHt (htCtrlLock);
        const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
        const auto earsFile  = getMyEarsFile();
        const xtc::profiles::ProfileProcessLock whole (sigFolder);
        if (! whole.ok())
        {
            errOut = juce::String::fromUTF8 ("프로필을 삭제하지 못했어요.");
            return false;
        }
        const auto st = xtc::profiles::ensureInitialized (sigFolder, earsFile != juce::File() ? earsFile.getFullPathName().toStdString() : std::string());
        if (st.list.size() <= 1)
        {
            errOut = juce::String::fromUTF8 (st.list.empty() ? "프로필을 삭제하지 못했어요." : "마지막 프로필은 삭제할 수 없어요.");
            return false;
        }
        if (st.activeId == profileId)
        {
            std::string fallbackId;
            for (const auto& p : st.list)
                if (p.id != profileId) { fallbackId = p.id; break; }
            if (fallbackId.empty() || earsFile == juce::File())
            {
                errOut = juce::String::fromUTF8 ("선택한 프로필을 불러오지 못했어요.");
                return false;
            }
            xtc::profiles::ProfileHeadTrack ht;
            bool hasRefTpl = false;
            if (! xtc::profiles::activateProfile (sigFolder, earsFile.getFullPathName().toStdString(), fallbackId, ht, hasRefTpl))
            {
                errOut = juce::String::fromUTF8 ("선택한 프로필을 불러오지 못했어요.");
                return false;
            }
            applyProfileHeadTrackState (ht);
            switched = true;
        }
        deleted = xtc::profiles::deleteInactiveProfile (sigFolder, profileId);
        if (! deleted)
            errOut = juce::String::fromUTF8 ("프로필을 삭제하지 못했어요.");
    }
    if (switched)
    {
        bumpEarsStamp();
        checkMyEarsFile (true);
    }
    return deleted;
}

bool ClearXtcProcessor::readHeadTrackPreview (xtc::ht::PreviewBlock& picture, uint64_t& lastSeq) const
{
    const juce::ScopedLock sl (htCtrlLock);
    if (! headTrackCtrlShm.isOpen())
        return false;
    return headTrackCtrlShm.readPreview (picture, lastSeq);
}

bool ClearXtcProcessor::getHeadTrackRoomVision (xtc::ht::RoomVisionBlock& outRv) const
{
    const juce::ScopedLock sl (htCtrlLock);
    if (! headTrackCtrlShm.isOpen())
        return false;
    return headTrackCtrlShm.readRoomVision (outRv);
}

void ClearXtcProcessor::setSimulatedHeadPose (bool enable, float xCm, float zCm, float yawDeg, float yCm) noexcept
{
    simXCm.store (xCm, std::memory_order_relaxed);
    simYCm.store (yCm, std::memory_order_relaxed);
    simZCm.store (zCm, std::memory_order_relaxed);
    simYawDeg.store (yawDeg, std::memory_order_relaxed);
    simPoseEnabled.store (enable, std::memory_order_release);
}

void ClearXtcProcessor::setEnginePose (float xCm, float zCm, float yawDeg, bool hiBand, bool align, float yCm, bool bypassHysteresis) noexcept
{
    const bool returningToZero = (xCm == 0.0f && yCm == 0.0f && zCm == 0.0f && yawDeg == 0.0f)
                              && (sentXCm != 0.0f || sentYCm != 0.0f || sentZCm != 0.0f || sentYawDeg != 0.0f
                                  || sentWaveXCm != 0.0f || sentWaveZCm != 0.0f);

    // 1) Split hysteresis: 8-pose partitioned FFT convolver updates on 0.12 cm / 0.30 deg steps
    const bool updateConv = bypassHysteresis || ! hasSentPose || hiBand != sentHiBand || returningToZero
                         || std::abs (xCm - sentXCm) > 0.12f || std::abs (yCm - sentYCm) > 0.12f
                         || std::abs (zCm - sentZCm) > 0.20f || std::abs (yawDeg - sentYawDeg) > 0.30f;
    if (updateConv)
    {
        hasSentPose = true; sentHiBand = hiBand;
        sentXCm = xCm; sentYCm = yCm; sentZCm = zCm; sentYawDeg = yawDeg;
        dynamicConvolver.setTargetPose (xCm, zCm, yawDeg, hiBand, cameraDistCm, yCm);
        bassConvolver.setTargetPose (xCm, zCm, yawDeg, hiBand, cameraDistCm, yCm);
        subConvolver.setTargetPose (xCm, zCm, yawDeg, hiBand, cameraDistCm, yCm);
    }

    // 2) SpeakerWavefrontTracker has its own click-free 64-sample linear phase interpolator:
    //    feed continuous 0.025 cm (0.6 us) updates without 0.15 cm staircase quantization
    const bool useCandGeom = candidateAbActive.load (std::memory_order_relaxed) && candHasGeom.load (std::memory_order_relaxed);
    const float spkAngle = useCandGeom ? candHalfAngleDeg.load (std::memory_order_relaxed)
                                       : cfgSpeakerHalfAngleDeg.load (std::memory_order_relaxed);
    const float spkDist  = useCandGeom ? candDistCm.load (std::memory_order_relaxed)
                                       : cfgSpeakerDistCm.load (std::memory_order_relaxed);
    const bool spkChanged = std::abs (spkAngle - sentSpkHalfAngle) > 0.05f || std::abs (spkDist - sentSpkDistCm) > 0.5f;
    const bool updateWave = bypassHysteresis || ! hasSentWavefront || align != sentAlign
                         || returningToZero || spkChanged
                         || std::abs (xCm - sentWaveXCm) > 0.025f || std::abs (zCm - sentWaveZCm) > 0.08f;
    if (updateWave)
    {
        hasSentWavefront = true; sentAlign = align;
        sentWaveXCm = xCm; sentWaveZCm = zCm;
        sentSpkHalfAngle = spkAngle; sentSpkDistCm = spkDist;
        wavefrontTracker.setHeadOffset (align, xCm, zCm, (double) spkDist, (double) spkAngle);
        bassTracker.setHeadOffset (align, xCm, zCm, (double) spkDist, (double) spkAngle);
        subTracker.setHeadOffset (align, xCm, zCm, (double) spkDist, (double) spkAngle);
    }
}

void ClearXtcProcessor::updateAudioHeadPose (int64_t nowMs, int blockSamples) noexcept
{
    if (measureBypass.load (std::memory_order_relaxed))
    {
        heldXCm = heldYCm = heldYVel = heldZCm = heldYawDeg = heldRoomYawDeg = 0.0f;
        liveHtOn.store (false, std::memory_order_relaxed);
        liveHtLocked.store (false, std::memory_order_relaxed);
        setEnginePose (0.0f, 0.0f, 0.0f, false, false, 0.0f, true);
        liveTrackXCm.store (0.0f, std::memory_order_relaxed);
        liveTrackYCm.store (0.0f, std::memory_order_relaxed);
        liveTrackZCm.store (0.0f, std::memory_order_relaxed);
        liveTrackYawDeg.store (0.0f, std::memory_order_relaxed);
        liveTrackDelayUs.store (wavefrontTracker.getAppliedDelayDiffUs(), std::memory_order_relaxed);
        liveSecondListener.store (false, std::memory_order_relaxed);
        return;
    }

    const bool cmpBypass = isCompareOff();
    if (simPoseEnabled.load (std::memory_order_acquire))
    {
        heldXCm    = simXCm.load (std::memory_order_relaxed);
        heldYCm    = simYCm.load (std::memory_order_relaxed);
        heldZCm    = simZCm.load (std::memory_order_relaxed);
        heldYawDeg = simYawDeg.load (std::memory_order_relaxed);
        heldRoomYawDeg = heldYawDeg;
        liveHtOn.store (true, std::memory_order_relaxed);
        liveHtLocked.store (true, std::memory_order_relaxed);
        liveTrackFps.store (120.0f, std::memory_order_relaxed);
        setEnginePose (heldXCm, heldZCm, heldYawDeg, ! cmpBypass, ! cmpBypass, heldYCm, true);
        liveTrackXCm.store (heldXCm, std::memory_order_relaxed);
        liveTrackYCm.store (heldYCm, std::memory_order_relaxed);
        liveTrackZCm.store (heldZCm, std::memory_order_relaxed);
        liveTrackYawDeg.store (heldYawDeg, std::memory_order_relaxed);
        liveTrackDelayUs.store (wavefrontTracker.getAppliedDelayDiffUs(), std::memory_order_relaxed);
        liveSecondListener.store (simSecondListener.load (std::memory_order_acquire), std::memory_order_relaxed);
        return;
    }

    bool htOn = htConfigEnabled.load (std::memory_order_relaxed);
    xtc::ht::ControlBlock ctrl {};
    xtc::ht::PoseBlock pose {};
    bool havePose = false;
    if (headTrackAudioShm.isOpen())
    {
        if (headTrackAudioShm.readControl (ctrl))
        {
            cachedAudioCtrl    = ctrl;
            hasCachedAudioCtrl = true;
        }
        else if (hasCachedAudioCtrl)
        {
            ctrl = cachedAudioCtrl;
        }
        if (hasCachedAudioCtrl)
        {
            htOn = (ctrl.enabled != 0);
            const float cDist = xtc::ht::webcamDistanceCm ({}, ctrl);
            if (std::isfinite (cDist)) cameraDistCm = cDist;
        }
        havePose = headTrackAudioShm.readPose (pose);
        if (havePose)
        {
            const float pDist = xtc::ht::webcamDistanceCm (pose, ctrl);
            if (std::isfinite (pDist)) cameraDistCm = pDist;
        }
    }

    liveHtOn.store (htOn, std::memory_order_relaxed);
    if (! htOn)
    {
        heldXCm = heldYCm = heldYVel = heldZCm = heldYawDeg = heldRoomYawDeg = 0.0f;
        lastValidPoseMs = 0;
        lastYFrameMs = 0;
        hasPrevRawY = false;
        liveHtLocked.store (false, std::memory_order_relaxed);
        liveTrackFps.store (0.0f, std::memory_order_relaxed);
        setEnginePose (0.0f, 0.0f, 0.0f, false, false, 0.0f, true);
        liveTrackXCm.store (0.0f, std::memory_order_relaxed);
        liveTrackYCm.store (0.0f, std::memory_order_relaxed);
        liveTrackZCm.store (0.0f, std::memory_order_relaxed);
        liveTrackYawDeg.store (0.0f, std::memory_order_relaxed);
        liveTrackDelayUs.store (wavefrontTracker.getAppliedDelayDiffUs(), std::memory_order_relaxed);
        liveSecondListener.store (simSecondListener.load (std::memory_order_acquire), std::memory_order_relaxed);
        return;
    }

    const int64_t epochNow = xtc::ht::nowEpochMs();
    const bool poseFinite = havePose
                         && std::isfinite (pose.xCm) && std::isfinite (pose.zCm) && std::isfinite (pose.yawDeg)
                         && std::isfinite (pose.rawCx) && std::isfinite (pose.rawCy) && std::isfinite (pose.rawFaceW);
    const bool freshLock = poseFinite && pose.status == xtc::ht::kStatusTracking
                        && (pose.zeroCalibrated == xtc::ht::kZeroFits || pose.zeroCalibrated == xtc::ht::kZeroInRoom)
                        && pose.frameMs > 0 && (epochNow - pose.frameMs) < 650;
    xtc::ht::PosePrecisionBlock prec {};
    bool havePrec = poseFinite && headTrackAudioShm.readPrecision (prec)
                 && std::abs (prec.captureEpochMs - pose.frameMs) <= 50;
    if (havePrec && (! std::isfinite (prec.vxCmPerSec) || ! std::isfinite (prec.vyawDegPerSec)
                     || ! std::isfinite (prec.nodDeg) || ! std::isfinite (prec.picBoxRatio)
                     || ! std::isfinite (prec.zeroPicBoxRatio) || ! std::isfinite (prec.upperScaleRatio)))
        havePrec = false;

    const float srNow  = (float) juce::jmax (8000.0, currentSampleRate.load (std::memory_order_relaxed));
    const float blkSec = blockSamples > 0 ? std::clamp ((float) blockSamples / srNow, 0.0005f, 0.10f) : 0.010f;

    if (freshLock)
    {
        // v1.16.0 Upgrade #5: Compensate full SHM frame age (up to 16.7 ms @ 60 Hz) + half audio block + XTC FIR peak latency
        // (clamped <= 30 ms, +-0.95 cm / +-1.80 deg, still smoothly faded to 0.0 at shmAge >= 70 ms via braked lastVel).
        float poseXNow   = std::clamp (pose.xCm, -90.0f, 90.0f);
        float poseYawNow = std::clamp (pose.yawDeg, -75.0f, 75.0f);
        if (havePrec)
        {
            const float firSec   = (float) juce::jmax (0, reportedLatencySamples.load (std::memory_order_relaxed)) / srNow;
            const float shmAge   = std::max (0.0f, (float) (epochNow - prec.captureEpochMs) * 1.0e-3f);
            const float leadFade = std::clamp ((0.070f - shmAge) / 0.035f, 0.0f, 1.0f);   // 1.0 at <=35 ms -> 0.0 at >=70 ms
            const float leadDt   = leadFade * std::clamp (shmAge + 0.5f * blkSec + firSec, 0.0f, 0.030f);
            poseXNow   += std::clamp (prec.vxCmPerSec    * leadDt, -0.95f, 0.95f);
            poseYawNow += std::clamp (prec.vyawDegPerSec * leadDt, -1.80f, 1.80f);
        }

        const float roomYawRaw   = poseYawNow + (float) xtc::lookingAtCameraDeg (poseXNow, pose.zCm, cameraDistCm);
        heldZCm = havePrec
                ? xtc::ht::trustedDepthConcordantCm (pose.zCm, cameraDistCm, roomYawRaw, prec.nodDeg,
                                                     prec.picBoxRatio, prec.zeroPicBoxRatio, (prec.flags & 1u) != 0u,
                                                     (prec.flags & 4u) != 0u ? prec.upperScaleRatio : 0.0f,
                                                     (prec.flags & 2u) != 0u)
                : xtc::ht::trustedDepthCm (pose.zCm, cameraDistCm, roomYawRaw);
        bool  useCfgZero = false;
        float zeroCxNow = ctrl.zeroCx, zeroCyNow = ctrl.zeroCy, zeroFaceWNow = ctrl.zeroFaceW, scaleNow = ctrl.acousticScaleFactor;
        if (ctrl.updatedMs == 0 || (epochNow - ctrl.updatedMs) > 1500)
        {
            for (int attempt = 0; attempt < 2; ++attempt)
            {
                const uint32_t s1 = cfgZeroSeq.load (std::memory_order_acquire);
                if ((s1 & 1u) != 0u) continue;
                const bool  hz = cfgHasZero.load   (std::memory_order_relaxed);
                const float cx = cfgZeroCx.load    (std::memory_order_relaxed);
                const float cy = cfgZeroCy.load    (std::memory_order_relaxed);
                const float fw = cfgZeroFaceW.load (std::memory_order_relaxed);
                const float sc = cfgScale.load     (std::memory_order_relaxed);
                std::atomic_thread_fence (std::memory_order_acquire);
                if (cfgZeroSeq.load (std::memory_order_acquire) == s1)
                {
                    if (hz) { useCfgZero = true; zeroCxNow = cx; zeroCyNow = cy; zeroFaceWNow = fw; scaleNow = sc; }
                    break;
                }
            }
        }
        (void) useCfgZero;
        const float lensT        = (havePrec && prec.lensTanHalfHfov2 > 0.5f)
                                 ? xtc::ht::clampTanHalfHfov2 (prec.lensTanHalfHfov2) : xtc::ht::kDefaultTanHalfHfov2;
        const float lensK1       = havePrec ? xtc::ht::clampRadialK1 (prec.lensRadialK1) : 0.0f;
        const float frameAsp     = (pose.frameWidth > 0 && pose.frameHeight > 0)
                                 ? (float) pose.frameHeight / (float) pose.frameWidth : (9.0f / 16.0f);
        float uRawCx = pose.rawCx, uRawCy = pose.rawCy, uRawW = pose.rawFaceW;
        if (std::abs (lensK1) >= 1.0e-5f)
            xtc::ht::undistortNormPose (pose.rawCx, pose.rawCy, pose.rawFaceW, lensT, lensK1, frameAsp, uRawCx, uRawCy, uRawW);
        // When RoomKeeper followed a turned webcam, use room-frame at.cx (prec.reserved[0], bit 3) so depth noise adds zero lateral sway
        const bool haveRoomAtCx  = havePrec && (prec.flags & 8u) != 0u
                                && std::isfinite (prec.reserved[0]) && prec.reserved[0] >= 0.02f && prec.reserved[0] <= 0.98f;
        float latRefCx = uRawCx;
        if (haveRoomAtCx)
        {
            float uRCx = prec.reserved[0], uRCy = pose.rawCy, uRW = pose.rawFaceW;
            if (std::abs (lensK1) >= 1.0e-5f)
                xtc::ht::undistortNormPose (prec.reserved[0], pose.rawCy, pose.rawFaceW, lensT, lensK1, frameAsp, uRCx, uRCy, uRW);
            latRefCx = uRCx;
        }
        heldXCm                  = xtc::ht::trustedLateralCm (poseXNow, pose.zCm, heldZCm, latRefCx, ctrl.mirrorX != 0, scaleNow, lensT);
        if (zeroFaceWNow > 0.02f && pose.rawFaceW > 0.02f && std::isfinite (zeroCxNow) && std::isfinite (zeroCyNow))
        {
            const float zScale      = std::clamp (std::clamp (scaleNow, 0.35f, 2.8f), 0.75f, 1.10f);
            const float z0          = xtc::ht::asDistanceCm (cameraDistCm);
            const float zCurTrusted = std::clamp (z0 - heldZCm / zScale, 25.0f, std::max (320.0f, z0 + 140.0f));
            float uZeroCx = zeroCxNow, uZeroCy = zeroCyNow, uZeroW = zeroFaceWNow;
            if (std::abs (lensK1) >= 1.0e-5f)
                xtc::ht::undistortNormPose (zeroCxNow, zeroCyNow, zeroFaceWNow, lensT, lensK1, frameAsp, uZeroCx, uZeroCy, uZeroW);
            const float rawY        = xtc::ht::computeHeightCmAtDepth (uRawCy, zCurTrusted, uZeroCy, z0, scaleNow, frameAsp, lensT);
            if (std::isfinite (rawY))
            {
                // Update true One-Euro input derivative ONLY on new webcam frames (never divide tracking error by ASIO block dt!)
                if (pose.frameMs != lastYFrameMs)
                {
                    const float frameDt = (lastYFrameMs > 0 && pose.frameMs > lastYFrameMs)
                                        ? std::clamp ((float) (pose.frameMs - lastYFrameMs) * 1.0e-3f, 0.006f, 0.25f) : 0.033f;
                    if (hasPrevRawY)
                    {
                        const float dxY = (rawY - prevRawYCm) / frameDt;
                        const float aDY = 1.0f / (1.0f + (1.0f / (2.0f * (float) xtc::kPi * 2.0f)) / frameDt);
                        heldYVel        = aDY * dxY + (1.0f - aDY) * heldYVel;
                    }
                    else
                    {
                        heldYVel    = 0.0f;
                        hasPrevRawY = true;
                    }
                    prevRawYCm   = rawY;
                    lastYFrameMs = pose.frameMs;
                }
                const float dtSec  = blockSamples > 0 ? blkSec : 0.030f;
                const float errY   = std::abs (rawY - heldYCm);
                const float uErrY  = std::clamp ((errY - 0.22f) / 0.85f, 0.0f, 1.0f);
                const float sErrY  = uErrY * uErrY * (3.0f - 2.0f * uErrY);
                const float cutY   = 0.08f + 5.8f * sErrY + 0.35f * std::max (0.0f, std::abs (heldYVel) - 2.5f);
                const float alphaY = 1.0f / (1.0f + (1.0f / (2.0f * (float) xtc::kPi * cutY)) / dtSec);
                heldYCm += alphaY * (rawY - heldYCm);
            }
        }
        if (! std::isfinite (heldXCm)) heldXCm = 0.0f;
        if (! std::isfinite (heldYCm)) heldYCm = 0.0f;
        if (! std::isfinite (heldZCm)) heldZCm = 0.0f;
        heldYawDeg      = poseYawNow;
        heldRoomYawDeg  = poseYawNow + (float) xtc::lookingAtCameraDeg (heldXCm, heldZCm, cameraDistCm);
        lastValidPoseMs = nowMs;
        liveHtLocked.store (true, std::memory_order_relaxed);
        liveTrackFps.store (std::isfinite (pose.fps) ? pose.fps : 0.0f, std::memory_order_relaxed);
    }
    else
    {
        liveHtLocked.store (false, std::memory_order_relaxed);
        liveTrackFps.store (havePose && std::isfinite (pose.fps) && (epochNow - pose.heartbeatMs) < 1800 ? pose.fps : 0.0f, std::memory_order_relaxed);
        // Hold last valid pose for 1.8 s during brief face occlusion (drinking water / hand movement), then glide softly to center
        if (lastValidPoseMs == 0 || (nowMs - lastValidPoseMs) > 1800)
        {
            // Sample-rate & block-size invariant exponential return to center (tau = 0.245 s, matching 0.96^k at 10 ms blocks)
            const float decay  = std::exp (-blkSec / 0.245f);
            const float vDecay = std::exp (-blkSec / 0.062f);
            heldXCm        *= decay;
            heldYCm        *= decay;
            heldYVel       *= vDecay;
            heldZCm        *= decay;
            heldYawDeg     *= decay;
            heldRoomYawDeg *= decay;
            hasPrevRawY     = false;
            if (std::abs (heldXCm) < 0.02f)        heldXCm = 0.0f;
            if (std::abs (heldYCm) < 0.02f)        heldYCm = 0.0f;
            if (std::abs (heldZCm) < 0.02f)        heldZCm = 0.0f;
            if (std::abs (heldYawDeg) < 0.02f)     heldYawDeg = 0.0f;
            if (std::abs (heldRoomYawDeg) < 0.02f) heldRoomYawDeg = 0.0f;
        }
    }

    const bool hiBandLock = (! cmpBypass) && (freshLock || (lastValidPoseMs > 0 && (nowMs - lastValidPoseMs) <= 1800));
    setEnginePose (heldXCm, heldZCm, heldYawDeg, hiBandLock, ! cmpBypass, heldYCm);
    liveTrackXCm.store (heldXCm, std::memory_order_relaxed);
    liveTrackYCm.store (heldYCm, std::memory_order_relaxed);
    liveTrackZCm.store (heldZCm, std::memory_order_relaxed);
    liveTrackYawDeg.store (heldYawDeg, std::memory_order_relaxed);
    liveTrackDelayUs.store (wavefrontTracker.getAppliedDelayDiffUs(), std::memory_order_relaxed);

    // v1.17.0: Poll RoomVisionBlock lock-free for sustained 2nd-listener presence & visual room fingerprint
    bool secDet = simSecondListener.load (std::memory_order_acquire);
    if (! secDet && ! cmpBypass && headTrackAudioShm.isOpen())
    {
        xtc::ht::RoomVisionBlock rv {};
        if (headTrackAudioShm.readRoomVision (rv) && rv.updatedMs > 0 && (epochNow - rv.updatedMs) < 12000)
        {
            secDet = ((rv.flags & 2u) != 0u);
            if ((rv.flags & 1u) != 0u)
            {
                const juce::SpinLock::ScopedTryLockType tl (visFpLock);
                if (tl.isLocked())
                {
                    std::memcpy (liveVisFp.data(), rv.visFp, 32);
                    liveVisFpValid.store (true, std::memory_order_release);
                }
            }
        }
    }
    liveSecondListener.store (secDet, std::memory_order_relaxed);
}

// Read-only SHM telemetry poll for designer thread when audio is idle: never touches audio-thread held* or convolvers!
void ClearXtcProcessor::pollIdleHeadTrackTelemetry() noexcept
{
    if (measureBypass.load (std::memory_order_relaxed))
    {
        liveHtOn.store (false, std::memory_order_relaxed);
        liveHtLocked.store (false, std::memory_order_relaxed);
        liveSecondListener.store (false, std::memory_order_relaxed);
        return;
    }
    if (simPoseEnabled.load (std::memory_order_acquire))
    {
        liveHtOn.store (true, std::memory_order_relaxed);
        liveHtLocked.store (true, std::memory_order_relaxed);
        liveTrackXCm.store (simXCm.load (std::memory_order_relaxed), std::memory_order_relaxed);
        liveTrackYCm.store (simYCm.load (std::memory_order_relaxed), std::memory_order_relaxed);
        liveTrackZCm.store (simZCm.load (std::memory_order_relaxed), std::memory_order_relaxed);
        liveTrackYawDeg.store (simYawDeg.load (std::memory_order_relaxed), std::memory_order_relaxed);
        liveTrackFps.store (120.0f, std::memory_order_relaxed);
        liveSecondListener.store (simSecondListener.load (std::memory_order_acquire), std::memory_order_relaxed);
        return;
    }
    bool htOn = htConfigEnabled.load (std::memory_order_relaxed);
    xtc::ht::ControlBlock ctrl {};
    xtc::ht::PoseBlock pose {};
    bool havePose = false;
    if (headTrackAudioShm.isOpen())
    {
        if (headTrackAudioShm.readControl (ctrl))
            htOn = (ctrl.enabled != 0);
        havePose = headTrackAudioShm.readPose (pose);
    }
    liveHtOn.store (htOn, std::memory_order_relaxed);
    if (! htOn)
    {
        liveHtLocked.store (false, std::memory_order_relaxed);
        liveTrackFps.store (0.0f, std::memory_order_relaxed);
        liveTrackXCm.store (0.0f, std::memory_order_relaxed);
        liveTrackYCm.store (0.0f, std::memory_order_relaxed);
        liveTrackZCm.store (0.0f, std::memory_order_relaxed);
        liveTrackYawDeg.store (0.0f, std::memory_order_relaxed);
        liveSecondListener.store (simSecondListener.load (std::memory_order_acquire), std::memory_order_relaxed);
        return;
    }
    const int64_t epochNow = xtc::ht::nowEpochMs();
    const bool freshLock = havePose && pose.status == xtc::ht::kStatusTracking
                        && (pose.zeroCalibrated == xtc::ht::kZeroFits || pose.zeroCalibrated == xtc::ht::kZeroInRoom)
                        && pose.frameMs > 0 && (epochNow - pose.frameMs) < 650
                        && std::isfinite (pose.xCm) && std::isfinite (pose.zCm) && std::isfinite (pose.yawDeg);
    liveHtLocked.store (freshLock, std::memory_order_relaxed);
    liveTrackFps.store (havePose && std::isfinite (pose.fps) && (epochNow - pose.heartbeatMs) < 1800 ? pose.fps : 0.0f, std::memory_order_relaxed);
    if (freshLock)
    {
        liveTrackXCm.store (std::clamp (pose.xCm, -90.0f, 90.0f), std::memory_order_relaxed);
        liveTrackZCm.store (std::clamp (pose.zCm, -90.0f, 90.0f), std::memory_order_relaxed);
        liveTrackYawDeg.store (std::clamp (pose.yawDeg, -75.0f, 75.0f), std::memory_order_relaxed);
    }
    bool secDet = simSecondListener.load (std::memory_order_acquire);
    if (! secDet && headTrackAudioShm.isOpen())
    {
        xtc::ht::RoomVisionBlock rv {};
        if (headTrackAudioShm.readRoomVision (rv) && rv.updatedMs > 0 && (epochNow - rv.updatedMs) < 12000)
        {
            secDet = ((rv.flags & 2u) != 0u);
            if ((rv.flags & 1u) != 0u)
            {
                const juce::SpinLock::ScopedTryLockType tl (visFpLock);
                if (tl.isLocked())
                {
                    std::memcpy (liveVisFp.data(), rv.visFp, 32);
                    liveVisFpValid.store (true, std::memory_order_release);
                }
            }
        }
    }
    liveSecondListener.store (secDet, std::memory_order_relaxed);
}

//==============================================================================
void ClearXtcProcessor::publishTelemetry (bool fromAudioThread, int64_t nowMs) noexcept
{
    if (! engineStatusWriter)
        return;
    if (! fromAudioThread && ! engineTelemetryOut.isOpen())
        engineTelemetryOut.open (getLiveTelemetryFile(), true);

    xtc::bridge::EngineTelemetry t {};
    t.heartbeatMs    = nowMs;
    t.lastAudioMs    = lastAudioBlockMs.load (std::memory_order_relaxed);
    t.hostPid        = cachedHostPid;
    t.instanceId     = cachedInstanceId;
    t.sampleRate     = (uint32_t) std::lround (currentSampleRate.load (std::memory_order_relaxed));
    t.activeTaps     = (uint32_t) juce::jmax (0, activeFilterTaps.load (std::memory_order_relaxed));
    t.latencySamples = (uint32_t) juce::jmax (0, reportedLatencySamples.load (std::memory_order_relaxed));
    t.earsPositions  = (uint32_t) juce::jmax (0, myEarsCount.load (std::memory_order_relaxed));
    t.sittingsMerged = (uint32_t) juce::jmax (0, mySittings.load (std::memory_order_relaxed));
    uint32_t fl      = xtc::bridge::kFlagInAudioEngine;
    if (isCompareOff())                          fl |= xtc::bridge::kFlagCompareOff;
    if (measureBypass.load())                    fl |= xtc::bridge::kFlagMeasuring;
    if (hostBypassActive.load())                 fl |= xtc::bridge::kFlagHostBypassed;
    if (myEarsReadError.load())                  fl |= xtc::bridge::kFlagFileReadError;
    if (liveHtOn.load (std::memory_order_relaxed))      fl |= xtc::bridge::kFlagHeadTrackOn;
    if (liveHtLocked.load (std::memory_order_relaxed))  fl |= xtc::bridge::kFlagHeadTrackLocked;
    if (candidateAbActive.load (std::memory_order_relaxed)) fl |= xtc::bridge::kFlagCandidateAbOn;
    if (phaseGuardEnabled.load (std::memory_order_relaxed)) fl |= xtc::bridge::kFlagPhaseGuardOn;
    if (dualZoneEnabled.load (std::memory_order_relaxed))   fl |= xtc::bridge::kFlagDualZoneOn;
    if (liveSecondListener.load (std::memory_order_relaxed)) fl |= xtc::bridge::kFlagSecondListener;
    t.flags          = fl;
    t.outputGainDb   = apvts.getRawParameterValue ("output")->load();
    t.midRmsDb       = energyToDb (meterMidLin2.load (std::memory_order_relaxed));
    t.sideInRmsDb    = energyToDb (meterSideLin2.load (std::memory_order_relaxed));
    t.xtcDeltaRmsDb  = energyToDb (meterDeltaLin2.load (std::memory_order_relaxed));
    t.outPeakDb      = ampToDb (meterOutPeak.load (std::memory_order_relaxed));
    t.limiterGrDb    = limiterGainDb.load (std::memory_order_relaxed);
    std::memcpy (t.hostName, cachedHostName, sizeof (t.hostName));
    t.poseBins       = (uint32_t) juce::jmax (1, activePoseBins.load (std::memory_order_relaxed));
    t.trackXCm       = liveTrackXCm.load (std::memory_order_relaxed);
    t.trackZCm       = liveTrackZCm.load (std::memory_order_relaxed);
    t.trackYawDeg    = liveTrackYawDeg.load (std::memory_order_relaxed);
    t.trackDelayUs   = liveTrackDelayUs.load (std::memory_order_relaxed);
    t.trackFps       = liveTrackFps.load (std::memory_order_relaxed);
    t.maxBlockUs     = maxBlockProcUs.load (std::memory_order_relaxed);
    t.overrunCount   = blockOverruns.load (std::memory_order_relaxed);
    t.phaseGuardShare= meterGuardShare.load (std::memory_order_relaxed);
    for (int b = 0; b < xtc::bridge::EngineTelemetry::kHudBands; ++b)
    {
        t.bandDb[b]    = liveStageMeter.bandDb[b].load (std::memory_order_relaxed);
        t.bandPan[b]   = liveStageMeter.bandPan[b].load (std::memory_order_relaxed);
        t.bandWidth[b] = liveStageMeter.bandWidth[b].load (std::memory_order_relaxed);
        t.bandCorr[b]  = liveStageMeter.bandCorr[b].load (std::memory_order_relaxed);
    }
    for (int s = 0; s < xtc::bridge::EngineTelemetry::kStageSectors; ++s)
        t.stageArc[s] = liveStageMeter.stageArc[s].load (std::memory_order_relaxed);
    engineTelemetryOut.publish (t);
}

xtc::bridge::EngineTelemetry ClearXtcProcessor::getLiveTelemetry (bool& fromExternalEngine) const
{
    const int64_t now = juce::Time::currentTimeMillis();
    const int64_t localAudio = lastAudioBlockMs.load (std::memory_order_relaxed);

    if (! engineStatusWriter && (eqApoGuiHost || localAudio == 0 || now - localAudio > 500))
    {
        bool extOk = false;
        xtc::bridge::EngineTelemetry ext {};
        {
            const juce::ScopedLock slExt (externalTelemetryLock);
            if (externalTelemetryIn.open (getLiveTelemetryFile(), false))
                extOk = externalTelemetryIn.read (ext) && ext.heartbeatMs > 0 && (now - ext.heartbeatMs) < 2200;
        }
        if (extOk)
        {
            if (ext.lastAudioMs == 0 || (now - ext.lastAudioMs) > 450)
            {
                ext.midRmsDb      = -96.0f;
                ext.sideInRmsDb   = -96.0f;
                ext.xtcDeltaRmsDb = -96.0f;
                ext.outPeakDb     = -96.0f;
                ext.limiterGrDb   = 0.0f;
                ext.phaseGuardShare = 1.0f;
                for (int b = 0; b < xtc::bridge::EngineTelemetry::kHudBands; ++b)
                {
                    ext.bandDb[b] = -96.0f; ext.bandPan[b] = 0.0f; ext.bandWidth[b] = 0.0f; ext.bandCorr[b] = 1.0f;
                }
                for (int s = 0; s < xtc::bridge::EngineTelemetry::kStageSectors; ++s)
                    ext.stageArc[s] = 0.0f;
            }
            fromExternalEngine = true;
            return ext;
        }
        if (eqApoGuiHost)
        {
            fromExternalEngine = true;
            xtc::bridge::EngineTelemetry inactive {};
            inactive.heartbeatMs    = now;
            inactive.sampleRate     = (uint32_t) std::lround (currentSampleRate.load() > 0.0 ? currentSampleRate.load() : 48000.0);
            inactive.activeTaps     = (uint32_t) juce::jmax (0, activeFilterTaps.load (std::memory_order_relaxed));
            inactive.latencySamples = (uint32_t) juce::jmax (0, reportedLatencySamples.load (std::memory_order_relaxed));
            inactive.earsPositions  = (uint32_t) juce::jmax (0, myEarsCount.load (std::memory_order_relaxed));
            inactive.sittingsMerged = (uint32_t) juce::jmax (0, mySittings.load (std::memory_order_relaxed));
            inactive.poseBins       = (uint32_t) juce::jmax (1, activePoseBins.load (std::memory_order_relaxed));
            inactive.flags          = xtc::bridge::kFlagEngineNotRunning
                                    | (isCompareOff() ? xtc::bridge::kFlagCompareOff : 0u)
                                    | (measureBypass.load() ? xtc::bridge::kFlagMeasuring : 0u)
                                    | (myEarsReadError.load() ? xtc::bridge::kFlagFileReadError : 0u)
                                    | (phaseGuardEnabled.load (std::memory_order_relaxed) ? xtc::bridge::kFlagPhaseGuardOn : 0u)
                                    | (dualZoneEnabled.load (std::memory_order_relaxed) ? xtc::bridge::kFlagDualZoneOn : 0u)
                                    | (liveSecondListener.load (std::memory_order_relaxed) ? xtc::bridge::kFlagSecondListener : 0u);
            inactive.outputGainDb   = apvts.getRawParameterValue ("output")->load();
            return inactive;
        }
    }

    fromExternalEngine = engineStatusWriter;
    xtc::bridge::EngineTelemetry t {};
    t.heartbeatMs    = now;
    t.lastAudioMs    = localAudio;
    t.hostPid        = cachedHostPid;
    t.instanceId     = cachedInstanceId;
    t.sampleRate     = (uint32_t) std::lround (currentSampleRate.load (std::memory_order_relaxed));
    t.activeTaps     = (uint32_t) juce::jmax (0, activeFilterTaps.load (std::memory_order_relaxed));
    t.latencySamples = (uint32_t) juce::jmax (0, reportedLatencySamples.load (std::memory_order_relaxed));
    t.earsPositions  = (uint32_t) juce::jmax (0, myEarsCount.load (std::memory_order_relaxed));
    t.sittingsMerged = (uint32_t) juce::jmax (0, mySittings.load (std::memory_order_relaxed));
    uint32_t fl      = engineStatusWriter ? xtc::bridge::kFlagInAudioEngine : 0u;
    if (isCompareOff())         fl |= xtc::bridge::kFlagCompareOff;
    if (measureBypass.load())   fl |= xtc::bridge::kFlagMeasuring;
    if (hostBypassActive.load())fl |= xtc::bridge::kFlagHostBypassed;
    if (myEarsReadError.load()) fl |= xtc::bridge::kFlagFileReadError;
    if (liveHtOn.load (std::memory_order_relaxed))     fl |= xtc::bridge::kFlagHeadTrackOn;
    if (liveHtLocked.load (std::memory_order_relaxed)) fl |= xtc::bridge::kFlagHeadTrackLocked;
    if (candidateAbActive.load (std::memory_order_relaxed)) fl |= xtc::bridge::kFlagCandidateAbOn;
    if (phaseGuardEnabled.load (std::memory_order_relaxed)) fl |= xtc::bridge::kFlagPhaseGuardOn;
    if (dualZoneEnabled.load (std::memory_order_relaxed))   fl |= xtc::bridge::kFlagDualZoneOn;
    if (liveSecondListener.load (std::memory_order_relaxed)) fl |= xtc::bridge::kFlagSecondListener;
    t.flags          = fl;
    t.outputGainDb   = apvts.getRawParameterValue ("output")->load();
    const bool activeAudio = localAudio > 0 && (now - localAudio) <= 450;
    t.midRmsDb       = activeAudio ? energyToDb (meterMidLin2.load (std::memory_order_relaxed)) : -96.0f;
    t.sideInRmsDb    = activeAudio ? energyToDb (meterSideLin2.load (std::memory_order_relaxed)) : -96.0f;
    t.xtcDeltaRmsDb  = activeAudio ? energyToDb (meterDeltaLin2.load (std::memory_order_relaxed)) : -96.0f;
    t.outPeakDb      = activeAudio ? ampToDb (meterOutPeak.load (std::memory_order_relaxed)) : -96.0f;
    t.limiterGrDb    = activeAudio ? limiterGainDb.load (std::memory_order_relaxed) : 0.0f;
    std::memcpy (t.hostName, cachedHostName, sizeof (t.hostName));
    t.poseBins       = (uint32_t) juce::jmax (1, activePoseBins.load (std::memory_order_relaxed));
    t.trackXCm       = liveTrackXCm.load (std::memory_order_relaxed);
    t.trackZCm       = liveTrackZCm.load (std::memory_order_relaxed);
    t.trackYawDeg    = liveTrackYawDeg.load (std::memory_order_relaxed);
    t.trackDelayUs   = liveTrackDelayUs.load (std::memory_order_relaxed);
    t.trackFps       = liveTrackFps.load (std::memory_order_relaxed);
    t.maxBlockUs     = maxBlockProcUs.load (std::memory_order_relaxed);
    t.overrunCount   = blockOverruns.load (std::memory_order_relaxed);
    t.phaseGuardShare= activeAudio ? meterGuardShare.load (std::memory_order_relaxed) : 1.0f;
    for (int b = 0; b < xtc::bridge::EngineTelemetry::kHudBands; ++b)
    {
        t.bandDb[b]    = activeAudio ? liveStageMeter.bandDb[b].load (std::memory_order_relaxed) : -96.0f;
        t.bandPan[b]   = activeAudio ? liveStageMeter.bandPan[b].load (std::memory_order_relaxed) : 0.0f;
        t.bandWidth[b] = activeAudio ? liveStageMeter.bandWidth[b].load (std::memory_order_relaxed) : 0.0f;
        t.bandCorr[b]  = activeAudio ? liveStageMeter.bandCorr[b].load (std::memory_order_relaxed) : 1.0f;
    }
    for (int s = 0; s < xtc::bridge::EngineTelemetry::kStageSectors; ++s)
        t.stageArc[s] = activeAudio ? liveStageMeter.stageArc[s].load (std::memory_order_relaxed) : 0.0f;
    return t;
}

void ClearXtcProcessor::stepListeningHabits (int64_t nowMs)
{
    if (! engineStatusWriter)
        return;
    if (! habitsLoaded)
    {
        habitsLoaded = true;
        std::string raw;
        xtc::habits::ListeningHabits found {};
        if (xtc::ht::readTextFileResilient (std::filesystem::u8path (getHabitsFile().getFullPathName().toStdString()), raw)
            && ! xtc::habits::ListeningHabits::parse (raw, found))
            writeSignalFile (getHabitsFile(), found.serialize());   // reset legacy polluted v1 file to clean v2
        lastHabitSaveMs = nowMs;
    }

    const int64_t lastAud = lastAudioBlockMs.load (std::memory_order_relaxed);
    const float sigEnergy = meterMidLin2.load (std::memory_order_relaxed) + meterSideLin2.load (std::memory_order_relaxed);
    const bool audioActive = lastAud > 0 && (nowMs - lastAud) <= 600
                          && sigEnergy > 1.0e-6f   // >= -60 dBFS RMS: ignore silent Windows idle audio streams
                          && ! measureBypass.load (std::memory_order_relaxed)
                          && ! isCompareOff()
                          && ! hostBypassActive.load (std::memory_order_relaxed);
    if (audioActive && liveHtLocked.load (std::memory_order_relaxed)
        && (lastHabitSampleMs == 0 || (nowMs - lastHabitSampleMs) >= 950))
    {
        lastHabitSampleMs = nowMs;
        const bool guardSoft = phaseGuardEnabled.load (std::memory_order_relaxed)
                            && meterGuardShare.load (std::memory_order_relaxed) < 0.90f;
        if (listeningHabits.recordSecond (liveTrackXCm.load (std::memory_order_relaxed),
                                          liveTrackYCm.load (std::memory_order_relaxed),
                                          liveTrackZCm.load (std::memory_order_relaxed),
                                          guardSoft))
            habitsDirty = true;
    }
    if (habitsDirty && (nowMs - lastHabitSaveMs) >= 30000)
    {
        if (saveListeningHabits())
        {
            habitsDirty = false;
            lastHabitSaveMs = nowMs;
        }
    }
}

// Adds the seconds noted since the last time to those in the file. There can be two engines (two outputs, or the one before
// during an update), and each of them used to put its own old total back over the other's.
bool ClearXtcProcessor::saveListeningHabits()
{
    const auto f = getHabitsFile();
    xtc::habits::ListeningHabits all {};
    if (f.existsAsFile())
    {
        std::string raw;
        if (! xtc::ht::readTextFileResilient (std::filesystem::u8path (f.getFullPathName().toStdString()), raw))
            return false;                                   // in use: the seconds stay here until the next time
        if (! xtc::habits::ListeningHabits::parse (raw, all))
            all = {};
    }
    all.add (listeningHabits);
    if (! writeSignalFile (f, all.serialize()))
        return false;
    listeningHabits = {};
    return true;
}

void ClearXtcProcessor::flushListeningHabits()
{
    if (! engineStatusWriter || ! habitsDirty)
        return;
    if (saveListeningHabits())
        habitsDirty = false;
}

void ClearXtcProcessor::writeEngineStatus()
{
    if (! engineStatusWriter)
        return;
    if (lastAudioBlockMs.load (std::memory_order_relaxed) == 0)
    {
        xtc::bridge::EngineTelemetry cur {};
        if (engineTelemetryOut.read (cur) && cur.instanceId != 0 && cur.instanceId != cachedInstanceId && cur.lastAudioMs > 0
            && (juce::Time::currentTimeMillis() - cur.heartbeatMs) < 1500)
            return;
    }
    const auto n = blocksProcessed.load();
    const bool audio = n != blocksSeen;
    const juce::String state = juce::String ("compare_off=") + (compareOff.load() ? "1" : "0")
                             + "\nmeasuring=" + (measureBypass.load() ? "1" : "0")
                             + "\nears_loaded=" + juce::String (myEarsCount.load())
                             + "\nsittings=" + juce::String (mySittings.load())
                             + "\ntaps=" + juce::String (activeFilterTaps.load())
                             + "\nposes=" + juce::String (activePoseBins.load())
                             + "\nheadtrack=" + (liveHtOn.load (std::memory_order_relaxed) ? "1" : "0")
                             + "\noverruns=" + juce::String (blockOverruns.load (std::memory_order_relaxed));
    if (state == lastEngineStatus)
        return;
    blocksSeen = n;
    if (writeSignalFile (getEngineStatusFile(), "host=" + exeName() + "\n" + state
                                                + "\nmax_block_us=" + juce::String (maxBlockProcUs.load (std::memory_order_relaxed))
                                                + "\naudio=" + (audio ? "1" : "0")
                                                + "\ntime=" + juce::String (juce::Time::currentTimeMillis()) + "\n"))
        lastEngineStatus = state;
}

void ClearXtcProcessor::checkCompareFlag()
{
    const auto f = getCompareFlagFile();
    if (f == juce::File() || ! f.existsAsFile())
        compareUntil = 0;
    else if (const auto t = f.loadFileAsString().trim(); t.isNotEmpty() && t.containsOnly ("0123456789"))
        compareUntil = t.getLargeIntValue();
    compareOff = compareUntil > juce::Time::currentTimeMillis();
}

void ClearXtcProcessor::checkPhaseGuardFlag()
{
    const juce::ScopedLock sl (dspFlagLock);
    const auto f = getPhaseGuardFile();
    if (f == juce::File())
        return;
    std::string raw;
    if (! xtc::ht::readTextFileResilient (f.getFullPathName().toStdString(), raw))
        return;
    const auto t = juce::String::fromUTF8 (raw.c_str()).trim();
    if (t == "0" || t.equalsIgnoreCase ("off") || t.equalsIgnoreCase ("false"))
        phaseGuardEnabled.store (false, std::memory_order_relaxed);
    else if (t == "1" || t.equalsIgnoreCase ("on") || t.equalsIgnoreCase ("true"))
        phaseGuardEnabled.store (true, std::memory_order_relaxed);
}

void ClearXtcProcessor::setPhaseGuardEnabled (bool enable, bool persist)
{
    const juce::ScopedLock sl (dspFlagLock);
    if (persist)
        writeSignalFile (getPhaseGuardFile(), enable ? "1" : "0");
    phaseGuardEnabled.store (enable, std::memory_order_relaxed);
}

void ClearXtcProcessor::checkDualZoneFlag()
{
    const juce::ScopedLock sl (dspFlagLock);
    const auto f = getDualZoneFile();
    if (f == juce::File()) return;
    bool want = false;
    if (f.existsAsFile())
    {
        std::string raw;
        if (! xtc::ht::readTextFileResilient (f.getFullPathName().toStdString(), raw))
            return;
        const auto t = juce::String::fromUTF8 (raw.c_str()).trim();
        if (t == "1" || t.equalsIgnoreCase ("on") || t.equalsIgnoreCase ("true"))
            want = true;
        else if (t == "0" || t.equalsIgnoreCase ("off") || t.equalsIgnoreCase ("false"))
            want = false;
        else
            return;
    }
    dualZoneEnabled.store (want, std::memory_order_relaxed);
}

void ClearXtcProcessor::setDualZoneEnabled (bool enable, bool persist)
{
    const juce::ScopedLock sl (dspFlagLock);
    if (persist)
        writeSignalFile (getDualZoneFile(), enable ? "1" : "0");
    dualZoneEnabled.store (enable, std::memory_order_relaxed);
}

void ClearXtcProcessor::checkMeasuringFlag()
{
    const auto f = getMeasuringFlagFile();
    const int64_t now = juce::Time::currentTimeMillis();
    if (f == juce::File() || ! f.existsAsFile())
    {
        // Require 2 consecutive missing polls (15 ms apart) so a transient unlink/rename during
        // non-atomic file replacement never drops measureBypass mid-sweep!
        if (measureUntil > now && ++measureMissingCount < 2)
            return;
        measureUntil = 0;
        measureMissingCount = 0;
    }
    else
    {
        measureMissingCount = 0;
        if (const auto t = f.loadFileAsString().trim(); t.isNotEmpty() && t.containsOnly ("0123456789"))
            measureUntil = t.getLargeIntValue();
    }
    measureBypass = measureUntil > now;
}

void ClearXtcProcessor::checkCandidateAbFile()
{
    const auto f = getCandidateAbFile();
    int64_t until = 0;
    juce::String candPath;
    bool hasOvGeom = false;
    float ovAng = xtc::ht::kDefaultSpeakerHalfAngleDeg, ovDist = xtc::ht::kDefaultSpeakerDistCm;
    if (f != juce::File() && f.existsAsFile())
    {
        juce::StringArray lines = juce::StringArray::fromLines (f.loadFileAsString());
        if (lines.size() >= 2)
        {
            const auto t = lines[0].trim();
            if (t.isNotEmpty() && t.containsOnly ("0123456789"))
                until = t.getLargeIntValue();
            candPath = lines[1].trim();
        }
        if (lines.size() >= 3)
        {
            juce::StringArray toks;
            toks.addTokens (lines[2].trim(), " \t,", "");
            if (toks.size() >= 2)
            {
                const float a = toks[0].getFloatValue(), d = toks[1].getFloatValue();
                if (a >= 8.0f && a <= 55.0f && d >= 45.0f && d <= 500.0f)
                {
                    hasOvGeom = true;
                    ovAng  = xtc::ht::clampSpeakerHalfAngle (a);
                    ovDist = xtc::ht::clampSpeakerDistCm (d);
                }
            }
        }
    }
    const bool wantCand = (until > juce::Time::currentTimeMillis() && candPath.isNotEmpty() && juce::File (candPath).existsAsFile());
    if (wantCand)
    {
        const bool geomChanged = (hasOvGeom != candHasGeom.load (std::memory_order_relaxed))
                              || (hasOvGeom && (std::abs (ovAng - candHalfAngleDeg.load (std::memory_order_relaxed)) > 0.05f
                                                || std::abs (ovDist - candDistCm.load (std::memory_order_relaxed)) > 0.5f));
        if (! candidateAbActive.load() || candPath != activeCandidatePath || geomChanged)
        {
            juce::MemoryBlock mb;
            xtc::MeasuredSet loaded;
            if (juce::File (candPath).loadFileAsData (mb) && xtc::loadMeasuredSet (mb.getData(), mb.getSize(), loaded, true) && ! loaded.empty())
            {
                {
                    const juce::ScopedLock sl (designLock);
                    candidateEars       = std::move (loaded);
                    activeCandidatePath = candPath;
                    candHalfAngleDeg.store (ovAng, std::memory_order_relaxed);
                    candDistCm.store       (ovDist, std::memory_order_relaxed);
                    candHasGeom.store      (hasOvGeom, std::memory_order_relaxed);
                    candidateAbActive.store (true, std::memory_order_release);
                }
                liveVerifyVersion.fetch_add (1, std::memory_order_release);
                dirty = true;
            }
        }
    }
    else if (candidateAbActive.load())
    {
        {
            const juce::ScopedLock sl (designLock);
            candidateAbActive.store (false, std::memory_order_release);
            candHasGeom.store (false, std::memory_order_relaxed);
            candidateEars = xtc::MeasuredSet();
            activeCandidatePath.clear();
        }
        liveVerifyVersion.fetch_add (1, std::memory_order_release);
        dirty = true;
    }
}

void ClearXtcProcessor::bumpEarsStamp()
{
    const auto sf = getSignalFolder().getChildFile ("LucidField-ears-stamp.txt");
    const int64_t prev = sf.existsAsFile() ? sf.loadFileAsString().trim().getLargeIntValue() : 0;
    const int64_t next = std::max<int64_t> (prev + 1, juce::Time::currentTimeMillis());
    writeSignalFile (sf, juce::String (next));
    notify();
}

void ClearXtcProcessor::checkMyEarsFile (bool forceReload)
{
    const juce::ScopedLock slCheck (myEarsCheckLock);
    const auto f = getMyEarsFile();
    if (f == juce::File() || ! f.existsAsFile())
    {
        myEarsReadError = false;
        const bool hadEars = myEarsCount.load (std::memory_order_relaxed) > 0;
        if (hadEars || myEarsSize >= 0)
        {
            const juce::ScopedLock sl (designLock);
            myEars = xtc::MeasuredSet();
            myEarsCount = 0;
            mySittings  = 0;
            myEarsSize  = -1;
            myEarsTime  = juce::Time();
            myEarsHistSize = -1;
            myEarsHistTime = juce::Time();
            roomHistoryCount.store (0, std::memory_order_relaxed);
            roomInvariantMixVal.store (0.0f, std::memory_order_relaxed);
            roomEqPoseCount.store (0, std::memory_order_relaxed);
            myEarsMicCalMask.store  (0u, std::memory_order_relaxed);
            myEarsMicCalHashL.store (0ull, std::memory_order_relaxed);
            myEarsMicCalHashR.store (0ull, std::memory_order_relaxed);
            closedLoopActive.store (false, std::memory_order_relaxed);
            {
                const juce::SpinLock::ScopedLockType slId (seatIdCacheLock);
                seatEarsIdSnapshot.clear();
                seatEarsStampSnapshot = 0;
            }
            {
                const juce::SpinLock::ScopedLockType clLock (curveLock);
                closedLoopInfo = {};
                liveVerifyRecord = {};
            }
            liveVerifyVersion.fetch_add (1, std::memory_order_release);
            dirty = true;
        }
        myEarsFullLoaded.store (true, std::memory_order_release);
        return;
    }
    const auto t = f.getLastModificationTime();
    const auto size = f.getSize();
    const auto sf = getSignalFolder().getChildFile ("LucidField-ears-stamp.txt");
    const int64_t stampVal = sf.existsAsFile() ? sf.loadFileAsString().trim().getLargeIntValue() : 0;
    const auto histFile = f.getSiblingFile (kRoomHistoryFileName);
    const auto histTime = histFile.existsAsFile() ? histFile.getLastModificationTime() : juce::Time();
    const auto histSize = histFile.existsAsFile() ? histFile.getSize() : -1;
    if (! forceReload && t == myEarsTime && size == myEarsSize && stampVal == myEarsStampVal
        && histTime == myEarsHistTime && histSize == myEarsHistSize && ! myEarsReadError.load())
        return;
    std::vector<char> rawBytes;
    if (! xtc::profiles::readBinaryResilient (std::filesystem::u8path (f.getFullPathName().toStdString()), rawBytes)
        || rawBytes.empty())
    {
        myEarsReadError = true;
        return;
    }
    myEarsTime     = t;
    myEarsSize     = size;
    myEarsStampVal = stampVal;
    myEarsHistTime = histTime;
    myEarsHistSize = histSize;
    xtc::MeasuredSet fresh;
    if (! xtc::loadMeasuredSet (rawBytes.data(), rawBytes.size(), fresh, true) || fresh.empty())
    {
        myEarsReadError = true;
        return;
    }
    myEarsReadError = false;
    // Compute FNV-1a 64-bit earsFileId from the already-loaded memory buffer (avoids re-reading 1.46 MB in getSeatZeroState)
    if (! rawBytes.empty())
    {
        uint64_t hId = 1469598103934665603ull;
        const auto* bytes = reinterpret_cast<const uint8_t*> (rawBytes.data());
        for (size_t i = 0, n = rawBytes.size(); i < n; ++i)
            hId = (hId ^ bytes[i]) * 1099511628211ull;
        char hex[24];
        std::snprintf (hex, sizeof (hex), "%llx", (unsigned long long) hId);
        const juce::ScopedLock slHt (htCtrlLock);
        seatEarsId    = hex;
        seatEarsStamp = t.toMilliseconds() * 31 + size;
        const juce::SpinLock::ScopedLockType slId (seatIdCacheLock);
        seatEarsIdSnapshot    = hex;
        seatEarsStampSnapshot = seatEarsStamp;
    }
    refreshLiveVerifyRecord();
    int64_t histEpochMs = 0;
    std::array<uint8_t, 32> snapVisFp {};
    bool haveVisFp = false;
    if (liveVisFpValid.load (std::memory_order_acquire))
    {
        const juce::SpinLock::ScopedLockType slVp (visFpLock);
        snapVisFp = liveVisFp;
        haveVisFp = true;
    }
    visFpEvaluatedForCurrentEars.store (haveVisFp, std::memory_order_relaxed);
    float curVisSim = -1.0f, bestHistVisSim = -1.0f;
    const int histCount = histFile.existsAsFile()
                        ? xtc::meas::attachRoomHistoryToMeasuredSet (histFile.getFullPathName().toStdString(), fresh, &histEpochMs,
                                                                     haveVisFp ? snapVisFp.data() : nullptr, &curVisSim, &bestHistVisSim)
                        : 0;
    cachedCurVisSim.store (curVisSim, std::memory_order_relaxed);
    const int64_t measMs = histEpochMs > 0 ? histEpochMs : t.toMilliseconds();
    myEarsMeasuredEpochMs.store (measMs, std::memory_order_relaxed);
    const double ageHours = std::max (0.0, (double) (juce::Time::currentTimeMillis() - measMs) / 3600000.0);
    const float invMix = histCount > 0 ? xtc::meas::roomInvariantMixFor (ageHours, curVisSim) : 0.0f;
    roomHistoryCount.store (histCount, std::memory_order_relaxed);
    roomInvariantMixVal.store (invMix, std::memory_order_relaxed);
    ClosedLoopInfo freshCl {};
    if (fresh.closedLoopResidual.valid)
    {
        freshCl.active     = true;
        freshCl.measLowDb  = fresh.closedLoopResidual.measLowDb;
        freshCl.measMidDb  = fresh.closedLoopResidual.measMidDb;
        freshCl.measHighDb = fresh.closedLoopResidual.measHighDb;
        freshCl.postLowDb  = fresh.closedLoopResidual.postLowDb;
        freshCl.postMidDb  = fresh.closedLoopResidual.postMidDb;
        freshCl.postHighDb = fresh.closedLoopResidual.postHighDb;
    }
    closedLoopActive.store (freshCl.active, std::memory_order_relaxed);
    {
        const juce::SpinLock::ScopedLockType clLock (curveLock);
        closedLoopInfo = freshCl;
    }
    bool   loadedNonEmpty = false;
    bool   loadedHasAuto  = false;
    float  loadedAutoAng  = 0.0f;
    float  loadedAutoDist = 0.0f;
    {
        const juce::ScopedLock sl (designLock);
        myEars = std::move (fresh);
        myEarsCount = (int) myEars.subjects.size();
        mySittings = myEars.sittings;
        myEarsMicCalMask.store  (myEars.micCalMask,  std::memory_order_relaxed);
        myEarsMicCalHashL.store (myEars.micCalHashL, std::memory_order_relaxed);
        myEarsMicCalHashR.store (myEars.micCalHashR, std::memory_order_relaxed);
        roomEqPoseCount.store ((int) myEars.roomEqPoses.size(), std::memory_order_relaxed);
        loadedNonEmpty = ! myEars.empty();
        if (loadedNonEmpty && myEars.hasAutoGeometry)
        {
            loadedHasAuto  = true;
            loadedAutoAng  = xtc::ht::clampSpeakerHalfAngle ((float) xtc::storedHalfAngleDeg (myEars));
            loadedAutoDist = xtc::ht::clampSpeakerDistCm    ((float) myEars.autoDistCm);
        }
    }
    const bool initialLoad = ! myEarsFullLoaded.load (std::memory_order_acquire);
    if (loadedNonEmpty)
    {
        // Hold htCtrlLock across read-modify-write so setSpeakerGeometry / applyProfileHeadTrackState never race.
        // Read the current on-disk headtrack.cfg rather than trusting stale in-RAM atomics so a passive secondary
        // instance sharing the same signal folder never clobbers another instance's freshly switched/edited geometry.
        const juce::ScopedLock slHt (htCtrlLock);
        if (! speakerGeomSetInSession.load (std::memory_order_relaxed))
        {
            const auto sigFolder = getSignalFolder().getFullPathName().toStdString();
            bool diskLoaded = false;
            auto pcfg = xtc::ht::loadPersistedConfig (sigFolder, &diskLoaded);
            const bool  curManual = diskLoaded ? pcfg.speakerGeometryManual : cfgSpeakerGeomManual.load (std::memory_order_relaxed);
            const float curAng    = diskLoaded ? pcfg.speakerHalfAngleDeg   : cfgSpeakerHalfAngleDeg.load (std::memory_order_relaxed);
            const float curDist   = diskLoaded ? pcfg.speakerDistCm         : cfgSpeakerDistCm.load       (std::memory_order_relaxed);
            if (diskLoaded)
            {
                cfgSpeakerHalfAngleDeg.store (curAng,    std::memory_order_relaxed);
                cfgSpeakerDistCm.store       (curDist,   std::memory_order_relaxed);
                cfgSpeakerGeomManual.store   (curManual, std::memory_order_relaxed);
            }
            float syncAng = curAng, syncDist = curDist;
            bool needAutoGeomSync = false;
            bool allowDiskWrite   = false;
            if (loadedHasAuto)
            {
                syncAng  = loadedAutoAng;
                syncDist = loadedAutoDist;
                needAutoGeomSync = curManual
                                || std::abs (syncAng  - curAng)  > 0.05f
                                || std::abs (syncDist - curDist) > 0.5f;
                allowDiskWrite   = ! engineStatusWriter;
            }
            else if (curManual)
            {
                // Pre-v1.3 file without 9-pose auto geometry: clear the stuck legacy manual flag
                // while preserving the profile's existing on-disk angle/distance until the next measurement.
                // Only write disk on initial load or explicit reload (switchEarProfile / notifyEarsFileReplaced),
                // never from a passive background poll of a secondary instance.
                needAutoGeomSync = true;
                allowDiskWrite   = ! engineStatusWriter && (forceReload || initialLoad) && diskLoaded;
            }
            if (needAutoGeomSync)
            {
                cfgSpeakerHalfAngleDeg.store (syncAng,  std::memory_order_relaxed);
                cfgSpeakerDistCm.store       (syncDist, std::memory_order_relaxed);
                cfgSpeakerGeomManual.store   (false,    std::memory_order_relaxed);
                if (allowDiskWrite)
                {
                    if (loadedHasAuto)
                    {
                        if (std::abs (pcfg.speakerDistCm - syncDist) > 0.5f)
                        {
                            pcfg.speakerDistWeight = xtc::ht::usualDistWeight (syncDist);
                            pcfg.speakerDistLagUs  = 0.0f;
                        }
                        pcfg.speakerHalfAngleDeg = syncAng;
                        pcfg.speakerDistCm       = syncDist;
                    }
                    pcfg.speakerGeometryManual = false;
                    xtc::ht::savePersistedConfig (pcfg, sigFolder);
                }
            }
        }
    }
    myEarsFullLoaded.store (true, std::memory_order_release);
    if (engineStatusWriter)
        checkHeadTrackBridge();
    dirty = true;
}

void ClearXtcProcessor::run()
{
   #if JUCE_WINDOWS
    {
        HANDLE dup = nullptr;
        if (DuplicateHandle (GetCurrentProcess(), GetCurrentThread(), GetCurrentProcess(),
                             &dup, SYNCHRONIZE | THREAD_SET_INFORMATION, FALSE, 0))
        {
            const juce::SpinLock::ScopedLockType sl (designerHandleLock);
            if (designerNativeHandle != nullptr)
                CloseHandle ((HANDLE) designerNativeHandle);
            designerNativeHandle = dup;
        }
    }
    HANDLE dirWatch = INVALID_HANDLE_VALUE;
    juce::String watchedDir;
    auto ensureDirWatch = [&] ()
    {
        const auto sig = getSignalFolder();
        const auto path = sig.getFullPathName();
        if (path == watchedDir && dirWatch != INVALID_HANDLE_VALUE)
            return;
        if (dirWatch != INVALID_HANDLE_VALUE)
        {
            FindCloseChangeNotification (dirWatch);
            dirWatch = INVALID_HANDLE_VALUE;
        }
        sig.createDirectory();
        watchedDir = path;
        dirWatch = FindFirstChangeNotificationW (path.toWideCharPointer(), FALSE,
                                                 FILE_NOTIFY_CHANGE_FILE_NAME | FILE_NOTIFY_CHANGE_LAST_WRITE | FILE_NOTIFY_CHANGE_SIZE);
    };
    ensureDirWatch();
   #endif

    for (int tick = 0; ! threadShouldExit(); ++tick)
    {
        wait (15);   // 15 ms tick; stopThread() wakes immediately via notify() with 0 ms blocking
        if (threadShouldExit())
            break;
        const int64_t nowMs = juce::Time::currentTimeMillis();

        // Zero-I/O in-memory expiry for compare_off and measuring leases
        bool flagExpired = false;
        if (compareOff.load (std::memory_order_relaxed) && compareUntil > 0 && nowMs >= compareUntil)
        {
            compareOff.store (false, std::memory_order_relaxed);
            flagExpired = true;
        }
        if (measureBypass.load (std::memory_order_relaxed) && measureUntil > 0 && nowMs >= measureUntil)
        {
            measureBypass.store (false, std::memory_order_relaxed);
            flagExpired = true;
        }

        bool dirChanged = false;
       #if JUCE_WINDOWS
        if (tick % 32 == 0)
            ensureDirWatch();
        if (dirWatch != INVALID_HANDLE_VALUE)
        {
            while (WaitForSingleObject (dirWatch, 0) == WAIT_OBJECT_0)
            {
                dirChanged = true;
                if (! FindNextChangeNotification (dirWatch))
                {
                    FindCloseChangeNotification (dirWatch);
                    dirWatch = INVALID_HANDLE_VALUE;
                    break;
                }
            }
        }
        else
        {
            dirChanged = (tick % 4 == 0);   // fallback if directory notification unavailable
        }
       #else
        dirChanged = (tick % 4 == 0);
       #endif

        const bool fallback2s = (tick % 133 == 0);
        if (dirChanged || fallback2s || measureMissingCount > 0)
        {
            checkCompareFlag();
            checkMeasuringFlag();
            checkPhaseGuardFlag();
            checkDualZoneFlag();
            checkMicCalFiles();
            checkCandidateAbFile();
            checkMyEarsFile();
            refreshLiveVerifyRecord();
            if (engineStatusWriter)
            {
                if (! headTrackAudioShm.isOpen())
                    headTrackAudioShm.open (getHeadTrackMapFile().getFullPathName().toStdString(), false);
                bool engCfgLoaded = false;
                const auto pcfg = xtc::ht::loadPersistedConfig (getSignalFolder().getFullPathName().toStdString(), &engCfgLoaded);
                if (engCfgLoaded)
                {
                    htConfigEnabled.store (pcfg.enabled, std::memory_order_relaxed);
                    publishCfgZero (pcfg);
                    cfgSpeakerGeomManual.store (pcfg.speakerGeometryManual, std::memory_order_relaxed);
                    const float prevAng  = cfgSpeakerHalfAngleDeg.exchange (pcfg.speakerHalfAngleDeg, std::memory_order_relaxed);
                    const float prevDist = cfgSpeakerDistCm.exchange       (pcfg.speakerDistCm, std::memory_order_relaxed);
                    if (std::abs (prevAng - pcfg.speakerHalfAngleDeg) > 0.05f || std::abs (prevDist - pcfg.speakerDistCm) > 0.5f)
                        dirty = true;
                }
            }
            else if (! eqApoGuiHost || activeEditors.load (std::memory_order_relaxed) > 0)
            {
                checkHeadTrackBridge();
            }
        }
        else
        {
            if (candidateAbActive.load (std::memory_order_relaxed) && tick % 8 == 0)
                checkCandidateAbFile();
            if (tick % 20 == 0)
                checkMyEarsFile();   // catches direct external edits to .xtch outside the signal folder within 300 ms
            if (! engineStatusWriter && (! eqApoGuiHost || activeEditors.load (std::memory_order_relaxed) > 0) && tick % 32 == 0)
                checkHeadTrackBridge();
            if (engineStatusWriter && ! headTrackAudioShm.isOpen() && tick % 32 == 0)
                headTrackAudioShm.open (getHeadTrackMapFile().getFullPathName().toStdString(), false);
        }

        if (tick % 32 == 0)
        {
            pollHeadTrackRoomVision();
            if (liveVisFpValid.load (std::memory_order_acquire)
                && roomHistoryCount.load (std::memory_order_relaxed) > 0
                && ! visFpEvaluatedForCurrentEars.exchange (true, std::memory_order_acq_rel))
            {
                checkMyEarsFile (true);
            }
        }

        if (tick % 66 == 0)
            stepListeningHabits (nowMs);

        // Refresh age-aware & visual-room-state-aware multi-day room-invariant mix every ~60 s
        if (tick % 4000 == 0 && roomHistoryCount.load (std::memory_order_relaxed) > 0)
        {
            const int64_t measMs = myEarsMeasuredEpochMs.load (std::memory_order_relaxed);
            if (measMs > 0)
            {
                const double ageHours = std::max (0.0, (double) (nowMs - measMs) / 3600000.0);
                const float  wantMix  = xtc::meas::roomInvariantMixFor (ageHours, cachedCurVisSim.load (std::memory_order_relaxed));
                if (std::abs (wantMix - roomInvariantMixVal.load (std::memory_order_relaxed)) >= 0.05f)
                {
                    roomInvariantMixVal.store (wantMix, std::memory_order_relaxed);
                    dirty = true;
                }
            }
        }

        if (threadShouldExit())
            break;
        if (dirty.load())
        {
            if (! myEarsFullLoaded.load (std::memory_order_acquire))
                checkMyEarsFile (true);
            if (threadShouldExit())
                break;
            redesign();
        }

        if (threadShouldExit())
            break;
        if (dirChanged || flagExpired || tick % 4 == 0)
        {
            writeEngineStatus();
            if (engineStatusWriter)
            {
                if (nowMs - lastAudioBlockMs.load (std::memory_order_relaxed) > 250)
                    pollIdleHeadTrackTelemetry();
                publishTelemetry (false, nowMs);
            }
        }
    }

   #if JUCE_WINDOWS
    if (dirWatch != INVALID_HANDLE_VALUE)
        FindCloseChangeNotification (dirWatch);
   #endif
}

void ClearXtcProcessor::prepareAudioChainLocked (double sampleRate, int samplesPerBlock)
{
    currentSampleRate = sampleRate;
    maxBlock = juce::jlimit (1, 4096, samplesPerBlock);
    const juce::dsp::ProcessSpec spec { sampleRate, (juce::uint32) maxBlock, 2 };
    const juce::dsp::ProcessSpec mono { sampleRate, (juce::uint32) maxBlock, 1 };

    int scale = 1;
    while (sampleRate > 48000.0 * scale * 1.5) scale *= 2;
    const int xtcDelay    = xtc::Params().delay48k * scale;
    const int maxXtcDelay = xtcDelay;
    const int totalLookahead = std::max (2, (int) std::round (1.5e-3 * sampleRate));
    const int wfBaseDelay    = std::min (xtc::dyn::SpeakerWavefrontTracker::kSincHalfTaps, totalLookahead / 2);
    const int limLookahead   = std::max (1, totalLookahead - wfBaseDelay);

    limiter.prepareWithSamples (sampleRate, limLookahead);
    dynamicConvolver.prepare (sampleRate);
    bassConvolver.prepare (sampleRate);
    subConvolver.prepare (sampleRate);
    borrowedLookahead = xtc::kSideNaturalHz > 0.0 ? xtc::dyn::SpeakerWavefrontTracker::lowAlignLookahead (sampleRate) : 0;
    wavefrontTracker.prepare (sampleRate, wfBaseDelay + borrowedLookahead, borrowedLookahead > 0);
    bassTracker.prepare      (sampleRate, wfBaseDelay, false, true);
    subTracker.prepare       (sampleRate, wfBaseDelay, false, true);
    maxBlockProcUs.store (0u, std::memory_order_relaxed);
    blockOverruns.store (0u, std::memory_order_relaxed);
    sideMonoIn.assign ((size_t) maxBlock, 0.0f);
    guardLo.assign ((size_t) maxBlock, 1.0f);
    guardMd.assign ((size_t) maxBlock, 1.0f);
    phaseGuard.prepare (sampleRate);
    dualXtcScale = 1.0f;
    liveStageMeter.prepare (sampleRate);
    meterGuardShare.store (1.0f, std::memory_order_relaxed);
    audioChainPrepared = true;
    redesign (true);
    dynamicConvolver.reset();
    bassConvolver.reset();
    subConvolver.reset();
    hasSentPose = false;

    const int pendingAfterDesign = pendingXtcDelaySamples.load (std::memory_order_acquire);
    const int actualXtcDelay     = (pendingAfterDesign >= borrowedLookahead && pendingAfterDesign <= maxXtcDelay)
                                 ? pendingAfterDesign : xtcDelay;
    appliedXtcDelaySamples = actualXtcDelay;
    delayXfadeRem = 0; delayXfadeFrom = delayXfadeTo = actualXtcDelay;
    dryDelayApplied = actualXtcDelay;
    dryDelayXfadeRem = 0; dryDelayXfadeFrom = dryDelayXfadeTo = actualXtcDelay;
    pendingXtcDelaySamples.store (actualXtcDelay, std::memory_order_release);

    centreDelay.prepare (mono);
    centreDelay.setMaximumDelayInSamples (maxXtcDelay + 1);
    centreDelay.setDelay ((float) (actualXtcDelay - borrowedLookahead));
    centreDelay.reset();

    sideRefDelay.prepare (mono);
    sideRefDelay.setMaximumDelayInSamples (maxXtcDelay + 1);
    sideRefDelay.setDelay ((float) (actualXtcDelay - borrowedLookahead));
    sideRefDelay.reset();
    scratch.setSize (2, maxBlock);
    sideBuf.setSize (2, maxBlock);
    bassBuf.setSize (2, maxBlock);
    subBuf.setSize (2, maxBlock);

    const int latency = actualXtcDelay + wfBaseDelay + limiter.getLatency();
    jassert (latency == actualXtcDelay - borrowedLookahead + wavefrontTracker.getBaseLatency() + limiter.getLatency());
    reportedLatencySamples = latency;
    setLatencySamples (latency);

    bypassDelay.prepare (spec);
    bypassDelay.setMaximumDelayInSamples (maxXtcDelay + 1);
    bypassDelay.setDelay ((float) actualXtcDelay);
    bypassDelay.reset();
    dryLimiter.prepareWithSamples (sampleRate, wfBaseDelay + limiter.getLatency());
    jassert (dryLimiter.getLatency() == wfBaseDelay + limiter.getLatency());
    dryBuf.setSize (2, maxBlock);

    outGain.reset (sampleRate, 0.05);
    outGain.setCurrentAndTargetValue (juce::Decibels::decibelsToGain (apvts.getRawParameterValue ("output")->load()));
    wetMix = measureBypass.load() || isCompareOff() ? 0.0f : 1.0f;
    dryGain.reset (sampleRate, 0.02);
    dryGain.setCurrentAndTargetValue (measureBypass.load() ? 1.0f : outGain.getTargetValue());
    fullSilentSamples = sideSilentSamples = 0;
    engineSleeping = convolverSleeping = false;
    telemetrySampleAccum = 0;
    prepared = true;

    if (engineStatusWriter)
        publishTelemetry (false, juce::Time::currentTimeMillis());
}

void ClearXtcProcessor::prepareGuiFastChainLocked (double sampleRate, int samplesPerBlock)
{
    currentSampleRate = sampleRate;
    maxBlock = juce::jlimit (1, 4096, samplesPerBlock);
    const juce::dsp::ProcessSpec spec { sampleRate, (juce::uint32) maxBlock, 2 };
    const juce::dsp::ProcessSpec mono { sampleRate, (juce::uint32) maxBlock, 1 };

    int scale = 1;
    while (sampleRate > 48000.0 * scale * 1.5) scale *= 2;
    const int xtcDelay    = xtc::Params().delay48k * scale;
    const int maxXtcDelay = xtcDelay;
    const int totalLookahead = std::max (2, (int) std::round (1.5e-3 * sampleRate));
    const int wfBaseDelay    = std::min (xtc::dyn::SpeakerWavefrontTracker::kSincHalfTaps, totalLookahead / 2);
    const int limLookahead   = std::max (1, totalLookahead - wfBaseDelay);

    limiter.prepareWithSamples (sampleRate, limLookahead);
    dynamicConvolver.prepare (sampleRate);
    bassConvolver.prepare (sampleRate);
    subConvolver.prepare (sampleRate);
    borrowedLookahead = xtc::kSideNaturalHz > 0.0 ? xtc::dyn::SpeakerWavefrontTracker::lowAlignLookahead (sampleRate) : 0;
    wavefrontTracker.prepare (sampleRate, wfBaseDelay + borrowedLookahead, borrowedLookahead > 0);
    bassTracker.prepare      (sampleRate, wfBaseDelay, false, true);
    subTracker.prepare       (sampleRate, wfBaseDelay, false, true);
    maxBlockProcUs.store (0u, std::memory_order_relaxed);
    blockOverruns.store (0u, std::memory_order_relaxed);
    sideMonoIn.assign ((size_t) maxBlock, 0.0f);
    guardLo.assign ((size_t) maxBlock, 1.0f);
    guardMd.assign ((size_t) maxBlock, 1.0f);
    phaseGuard.prepare (sampleRate);
    dualXtcScale = 1.0f;
    liveStageMeter.prepare (sampleRate);
    meterGuardShare.store (1.0f, std::memory_order_relaxed);

    auto early = [this] (std::vector<float> h)
    {
        const size_t cut = (size_t) borrowedLookahead, fade = cut / 8;
        if (cut == 0 || h.size() <= cut + fade)
            return h;
        for (size_t i = 0; i < fade; ++i)
            h[cut + i] *= 0.5f - 0.5f * std::cos (juce::MathConstants<float>::pi * ((float) i + 0.5f) / (float) fade);
        h.erase (h.begin(), h.begin() + (std::ptrdiff_t) cut);
        h.resize (h.size() + cut, 0.0f);
        return h;
    };
    // Lean 2-convolver GUI fast chain for Equalizer APO Editor.exe AnalysisThread (< 18 ms / 64k samples):
    // bassConvolver carries the unsplit low-frequency filter (hSub + hUpper == hBass identically below ceiling),
    // keeping Front IR parity 0.00e+00 vs AUDIODG.EXE while avoiding a 3rd 8192-tap FFT convolver in Editor.exe.
    const bool useSplit = (borrowedLookahead > 0 && ! cachedGuiCenterHdBass.empty() && cachedGuiCenterHdBass.size() == cachedGuiCenterHd.size());
    std::vector<xtc::dyn::PoseFilterTapSet> bank (1), bassBank (1);
    bank[0].kind = bassBank[0].kind = xtc::dyn::kPoseCenter;
    const auto& cHdR     = cachedGuiCenterHdR.empty()     ? cachedGuiCenterHd     : cachedGuiCenterHdR;
    const auto& cHdBassR = cachedGuiCenterHdBassR.empty() ? cachedGuiCenterHdBass : cachedGuiCenterHdBassR;
    if (useSplit)
    {
        auto shiftHi = [this] (const std::vector<float>& hTot, const std::vector<float>& hLo)
        {
            std::vector<float> hHi = hTot;
            for (size_t i = 0; i < hLo.size() && i < hHi.size(); ++i) hHi[i] -= hLo[i];
            const size_t cut = (size_t) borrowedLookahead;
            if (cut > 0 && hHi.size() > cut)
            {
                hHi.erase (hHi.begin(), hHi.begin() + (std::ptrdiff_t) cut);
                hHi.resize (hHi.size() + cut, 0.0f);
            }
            return hHi;
        };
        bank[0].hd      = shiftHi (cachedGuiCenterHd, cachedGuiCenterHdBass);
        bank[0].hdR     = shiftHi (cHdR,              cHdBassR);
        bassBank[0].hd  = cachedGuiCenterHdBass;
        bassBank[0].hdR = cHdBassR;
    }
    else
    {
        bank[0].hd      = early (cachedGuiCenterHd);
        bank[0].hdR     = early (cHdR);
        bassBank[0].hd  = xtc::addedBassFilter (cachedGuiCenterHd, xtcDelay, sampleRate);
        bassBank[0].hdR = (&cHdR == &cachedGuiCenterHd) ? bassBank[0].hd : xtc::addedBassFilter (cHdR, xtcDelay, sampleRate);
    }

    // The third convolver begins with nothing: when the first full design arrives with a low bass of its own, all three go over from
    // the banks above to the new ones in the same moment
    std::vector<xtc::dyn::PoseFilterTapSet> noSub (1);
    noSub[0].kind = xtc::dyn::kPoseCenter;
    noSub[0].hd.assign (cachedGuiCenterHd.size(), 0.0f);
    noSub[0].hdR = noSub[0].hd;

    dynamicConvolver.loadPoseBank (bank, nullptr, xtcDelay, useSplit);
    bassConvolver.loadPoseBank (bassBank, &dynamicConvolver, xtcDelay, useSplit);
    subConvolver.loadPoseBank (noSub, &dynamicConvolver, xtcDelay, useSplit);
    splitBassPreDelay.store (useSplit, std::memory_order_release);
    subBandEnabled.store (false, std::memory_order_release);
    dynamicConvolver.reset();
    bassConvolver.reset();
    subConvolver.reset();
    activeFilterTaps.store ((int) cachedGuiCenterHd.size(), std::memory_order_relaxed);
    tailSeconds = (double) cachedGuiCenterHd.size() / sampleRate;
    audioChainPrepared = true;
    hasSentPose = false;

    appliedXtcDelaySamples = xtcDelay;
    delayXfadeRem = 0; delayXfadeFrom = delayXfadeTo = xtcDelay;
    dryDelayApplied = xtcDelay;
    dryDelayXfadeRem = 0; dryDelayXfadeFrom = dryDelayXfadeTo = xtcDelay;
    pendingXtcDelaySamples.store (xtcDelay, std::memory_order_release);

    centreDelay.prepare (mono);
    centreDelay.setMaximumDelayInSamples (maxXtcDelay + 1);
    centreDelay.setDelay ((float) (xtcDelay - borrowedLookahead));
    centreDelay.reset();

    sideRefDelay.prepare (mono);
    sideRefDelay.setMaximumDelayInSamples (maxXtcDelay + 1);
    sideRefDelay.setDelay ((float) (xtcDelay - borrowedLookahead));
    sideRefDelay.reset();
    scratch.setSize (2, maxBlock);
    sideBuf.setSize (2, maxBlock);
    bassBuf.setSize (2, maxBlock);
    subBuf.setSize (2, maxBlock);

    const int latency = xtcDelay + wfBaseDelay + limiter.getLatency();
    jassert (latency == xtcDelay - borrowedLookahead + wavefrontTracker.getBaseLatency() + limiter.getLatency());
    reportedLatencySamples = latency;
    setLatencySamples (latency);

    bypassDelay.prepare (spec);
    bypassDelay.setMaximumDelayInSamples (maxXtcDelay + 1);
    bypassDelay.setDelay ((float) xtcDelay);
    bypassDelay.reset();
    dryLimiter.prepareWithSamples (sampleRate, wfBaseDelay + limiter.getLatency());
    dryBuf.setSize (2, maxBlock);

    outGain.reset (sampleRate, 0.05);
    outGain.setCurrentAndTargetValue (juce::Decibels::decibelsToGain (apvts.getRawParameterValue ("output")->load()));
    wetMix = measureBypass.load() || isCompareOff() ? 0.0f : 1.0f;
    dryGain.reset (sampleRate, 0.02);
    dryGain.setCurrentAndTargetValue (measureBypass.load() ? 1.0f : outGain.getTargetValue());
    fullSilentSamples = sideSilentSamples = 0;
    engineSleeping = convolverSleeping = false;
    telemetrySampleAccum = 0;
    prepared = true;
}

void ClearXtcProcessor::prepareToPlay (double sampleRate, int samplesPerBlock)
{
    if (eqApoEditPipeHost)
    {
        // Dedicated Equalizer APO-XT UI-only child process (EqualizerAPOHost.exe --edit-pipe):
        // never runs AnalysisThread, so skip DSP allocation completely (<0.1 ms instant panel open).
        currentSampleRate = sampleRate;
        maxBlock = juce::jmax (1, samplesPerBlock);
        audioChainPrepared = false;
        int scale = 1;
        while (sampleRate > 48000.0 * scale * 1.5) scale *= 2;
        const int xtcDelay = xtc::Params().delay48k * scale;
        const int totalLookahead = std::max (2, (int) std::round (1.5e-3 * sampleRate));
        reportedLatencySamples.store (xtcDelay + totalLookahead, std::memory_order_relaxed);
        setLatencySamples (xtcDelay + totalLookahead);
        prepared = true;
        return;
    }

    // Check fast GUI warm path first under designLock; if full audio-chain prep is needed and myEars isn't loaded yet,
    // release designLock BEFORE calling checkMyEarsFile(true) to preserve strict lock order (myEarsCheckLock -> designLock)!
    {
        const juce::ScopedLock sl (designLock);
        if (eqApoGuiHost && ! myEarsFullLoaded.load (std::memory_order_acquire)
            && ! dirty.load (std::memory_order_acquire)
            && ! candidateAbActive.load (std::memory_order_relaxed)
            && ! cachedGuiCenterHd.empty() && std::abs (cachedGuiCenterRate - sampleRate) < 1.0)
        {
            prepareGuiFastChainLocked (sampleRate, samplesPerBlock);
            return;
        }
        if (myEarsFullLoaded.load (std::memory_order_acquire))
        {
            prepareAudioChainLocked (sampleRate, samplesPerBlock);
            return;
        }
    }
    checkMyEarsFile (true);
    {
        const juce::ScopedLock sl (designLock);
        prepareAudioChainLocked (sampleRate, samplesPerBlock);
    }
}

float ClearXtcProcessor::processDry (const float* inL, const float* inR, float* outL, float* outR, int n, bool limit)
{
    const int wantDryDelay = appliedXtcDelaySamples > 0 ? appliedXtcDelaySamples : pendingXtcDelaySamples.load (std::memory_order_acquire);
    if (wantDryDelay > 0 && wantDryDelay != dryDelayApplied && dryDelayXfadeRem == 0)
    {
        if (wetMix >= 0.9999f)
        {
            bypassDelay.setDelay ((float) wantDryDelay);
            dryDelayApplied = wantDryDelay;
        }
        else
        {
            dryDelayXfadeFrom = dryDelayApplied > 0 ? dryDelayApplied : wantDryDelay;
            dryDelayXfadeTo   = wantDryDelay;
            dryDelayXfadeRem  = xtc::dyn::DynamicSideConvolver::kB1;   // 39-5: match Stage-1 64-sample peak swap
            dryDelayApplied   = wantDryDelay;
        }
    }
    for (int i = 0; i < n; ++i)
    {
        const float g = dryGain.getNextValue();
        bypassDelay.pushSample (0, inL[i]);
        bypassDelay.pushSample (1, inR[i]);
        if (dryDelayXfadeRem > 0)
        {
            const float a = (float) (xtc::dyn::DynamicSideConvolver::kB1 - dryDelayXfadeRem)
                          * (1.0f / (float) xtc::dyn::DynamicSideConvolver::kB1);
            const float lOld = bypassDelay.popSample (0, (float) dryDelayXfadeFrom, false);
            const float lNew = bypassDelay.popSample (0, (float) dryDelayXfadeTo,   true);
            const float rOld = bypassDelay.popSample (1, (float) dryDelayXfadeFrom, false);
            const float rNew = bypassDelay.popSample (1, (float) dryDelayXfadeTo,   true);
            outL[i] = (lOld + a * (lNew - lOld)) * g;
            outR[i] = (rOld + a * (rNew - rOld)) * g;
            if (--dryDelayXfadeRem == 0)
                bypassDelay.setDelay ((float) dryDelayXfadeTo);
        }
        else
        {
            outL[i] = bypassDelay.popSample (0) * g;
            outR[i] = bypassDelay.popSample (1) * g;
        }
    }
    dryLimiter.setCeiling (limit ? juce::Decibels::decibelsToGain (-0.3f) : 1.0e6f);
    return dryLimiter.process (outL, outR, n);
}

void ClearXtcProcessor::processBlock (juce::AudioBuffer<float>& buffer, juce::MidiBuffer&)
{
    juce::ScopedNoDenormals noDenormals;
    if (eqApoEditPipeHost || (eqApoGuiHost && activeEditors.load (std::memory_order_relaxed) > 0))
    {
        buffer.clear();
        return;
    }
    if (buffer.getNumChannels() < 2 || ! prepared || ! audioChainPrepared)
        return;
    const int64_t t0Ticks = juce::Time::getHighResolutionTicks();
    clearBadSamples (buffer);
    ++blocksProcessed;
    hostBypassActive.store (false, std::memory_order_relaxed);

    const int n = buffer.getNumSamples();
    const int64_t nowMs = juce::Time::currentTimeMillis();
    // Note: live Deep Bass (8 <-> 12 ms) delay transitions are latched & 512-sample crossfaded inside
    // processChain() synchronously with dynamicConvolver's Stage-2 bank swap (zero click, zero Mid/Side tear).
    const bool measuring = measureBypass.load();
    const float target = measuring || isCompareOff() ? 0.0f : 1.0f;
    const float wantOutGain = juce::Decibels::decibelsToGain (apvts.getRawParameterValue ("output")->load());
    dryGain.setTargetValue (measuring ? 1.0f : wantOutGain);

    // Check whether the incoming block is pure digital silence (Windows idle WASAPI stream / paused player)
    bool blockIsZero = (n > 0);
    if (blockIsZero)
    {
        const float* pL = buffer.getReadPointer (0);
        const float* pR = buffer.getReadPointer (1);
        for (int i = 0; i < n; ++i)
            if (std::abs (pL[i]) > 1.0e-15f || std::abs (pR[i]) > 1.0e-15f)
                { blockIsZero = false; break; }
    }
    const bool wasEngineSleeping = engineSleeping;
    if (! blockIsZero || wetMix != 1.0f || target != 1.0f)
    {
        fullSilentSamples = 0;
        engineSleeping    = false;
    }
    if (wasEngineSleeping || engineSleeping)
    {
        const int wantXtcDelay = pendingXtcDelaySamples.load (std::memory_order_acquire);
        if (wantXtcDelay > 0 && wantXtcDelay != appliedXtcDelaySamples)
        {
            centreDelay.setDelay  ((float) std::max (0, wantXtcDelay - borrowedLookahead));
            sideRefDelay.setDelay ((float) std::max (0, wantXtcDelay - borrowedLookahead));
            bypassDelay.setDelay  ((float) wantXtcDelay);
            appliedXtcDelaySamples = dryDelayApplied = wantXtcDelay;
            delayXfadeRem = dryDelayXfadeRem = 0;
        }
    }

    // Always poll lock-free SHM (~15 ns) so simulated poses, candidate geometry switches, and UI delay readout stay 100% live even on silence
    updateAudioHeadPose (nowMs, n);

    // If waking from deep silence (all audio delay/FIR rings guaranteed 0), snap tracked delay & weights directly to live pose
    // (keep banks pinned until processPair/processTriple swaps all grouped convolvers atomically under bankCommitSeq)
    if (wasEngineSleeping && ! engineSleeping)
    {
        wavefrontTracker.snapToTarget();
        bassTracker.snapToTarget();
        subTracker.snapToTarget();
        dynamicConvolver.snapWeightsToTarget (false);
        bassConvolver.snapWeightsToTarget (false);
        subConvolver.snapWeightsToTarget (false);
    }

    double sumMid2 = 0.0, sumSide2 = 0.0, sumDelta2 = 0.0;
    float blkPeak = 0.0f;
    float blkMinGain = 1.0f;

    const int xtcTailTaps = std::max ({ 1024, activeFilterTaps.load (std::memory_order_relaxed),
                                        (int) std::ceil (tailSeconds.load (std::memory_order_relaxed)
                                                         * std::max (8000.0, currentSampleRate.load (std::memory_order_relaxed))) });
    const int fullDrainNeed = xtcTailTaps + appliedXtcDelaySamples
                            + 4 * std::max (144, borrowedLookahead + 16)
                            + limiter.getLatency() + dryLimiter.getLatency() + 512;

    if (engineSleeping && blockIsZero && wetMix == 1.0f && target == 1.0f)
    {
        // Zero-cost bit-exact idle path: all convolvers, delay lines, wavefront rings, and limiters are already zeroed.
        // Keep tracked delay & live telemetry readout locked to target while rings are zeroed.
        wavefrontTracker.snapToTarget();
        bassTracker.snapToTarget();
        subTracker.snapToTarget();
        liveTrackDelayUs.store (wavefrontTracker.getAppliedDelayDiffUs(), std::memory_order_relaxed);
        outGain.setCurrentAndTargetValue (wantOutGain);
        dryGain.setCurrentAndTargetValue (dryGain.getTargetValue());
    }
    else if (wetMix == 1.0f && target == 1.0f)
    {
        dryGain.setCurrentAndTargetValue (dryGain.getTargetValue());
        liveStageMeter.beginBlock();
        for (int pos = 0; pos < n; pos += maxBlock)
        {
            const int m = juce::jmin (maxBlock, n - pos);
            float* ioL = buffer.getWritePointer (0, pos);
            float* ioR = buffer.getWritePointer (1, pos);
            float* dL  = dryBuf.getWritePointer (0);
            float* dR  = dryBuf.getWritePointer (1);
            // Tap pre-outGain input so the soundstage radar stays alive regardless of Output trim (-3..-12 dB).
            liveStageMeter.accumulate (ioL, ioR, m);
            // Keep dry bypassDelay & dryLimiter rings/tpHist primed for clickless Compare A/B,
            // but disable 4x true-peak limiting on the discarded dry buffer during 100% wet playback!
            processDry (ioL, ioR, dL, dR, m, false);
            double chainDelta2 = 0.0;
            blkMinGain = juce::jmin (blkMinGain, processChain (ioL, ioR, m, chainDelta2));
            sumDelta2 += chainDelta2;
            for (int i = 0; i < m; ++i)
            {
                const float mid  = 0.5f * (dL[i] + dR[i]);
                const float side = 0.5f * (dL[i] - dR[i]);
                sumMid2   += (double) mid * (double) mid;
                sumSide2  += (double) side * (double) side;
                blkPeak    = juce::jmax (blkPeak, juce::jmax (std::abs (ioL[i]), std::abs (ioR[i])));
            }
        }
        if (blockIsZero && blkPeak <= 1.0e-15f
            && (! phaseGuardEnabled.load (std::memory_order_relaxed) || phaseGuard.isSettledIdle())
            && limiter.isUnityIdle() && dryLimiter.isUnityIdle())
        {
            fullSilentSamples += n;
            if (fullSilentSamples >= fullDrainNeed)
            {
                centreDelay.reset();
                sideRefDelay.reset();
                bypassDelay.reset();
                dynamicConvolver.clearSignalHistory (false);
                bassConvolver.clearSignalHistory (false);
                subConvolver.clearSignalHistory (false);
                wavefrontTracker.clearSignalHistory();
                bassTracker.clearSignalHistory();
                subTracker.clearSignalHistory();
                liveTrackDelayUs.store (wavefrontTracker.getAppliedDelayDiffUs(), std::memory_order_relaxed);
                limiter.reset();
                dryLimiter.reset();
                phaseGuard.reset();
                meterGuardShare.store (1.0f, std::memory_order_relaxed);
                convolverSleeping = true;
                engineSleeping    = true;
            }
        }
    }
    else
    {
        const float step = 1.0f / (0.02f * (float) currentSampleRate.load());
        liveStageMeter.beginBlock();
        for (int pos = 0; pos < n; pos += maxBlock)
        {
            const int m = juce::jmin (maxBlock, n - pos);
            for (int c = 0; c < 2; ++c)
                scratch.copyFrom (c, 0, buffer, c, pos, m);
            double chainDelta2 = 0.0;
            const float gWet = processChain (scratch.getWritePointer (0), scratch.getWritePointer (1), m, chainDelta2);
            float* io[] = { buffer.getWritePointer (0, pos), buffer.getWritePointer (1, pos) };
            liveStageMeter.accumulate (io[0], io[1], m);
            const float gDry = processDry (io[0], io[1], dryBuf.getWritePointer (0), dryBuf.getWritePointer (1), m, ! measuring);
            blkMinGain = juce::jmin (blkMinGain, wetMix >= 0.5f ? gWet : gDry);
            const float* wet[] = { scratch.getReadPointer (0), scratch.getReadPointer (1) };
            const float* dry[] = { dryBuf.getReadPointer (0), dryBuf.getReadPointer (1) };
            for (int i = 0; i < m; ++i)
            {
                wetMix = target > wetMix ? juce::jmin (target, wetMix + step) : juce::jmax (target, wetMix - step);
                const float outL = dry[0][i] + wetMix * (wet[0][i] - dry[0][i]);
                const float outR = dry[1][i] + wetMix * (wet[1][i] - dry[1][i]);
                const float mid  = 0.5f * (dry[0][i] + dry[1][i]);
                const float side = 0.5f * (dry[0][i] - dry[1][i]);
                sumMid2   += (double) mid * (double) mid;
                sumSide2  += (double) side * (double) side;
                blkPeak    = juce::jmax (blkPeak, juce::jmax (std::abs (outL), std::abs (outR)));
                io[0][i]   = outL;
                io[1][i]   = outR;
            }
            sumDelta2 += chainDelta2 * (double) (wetMix * wetMix);
        }
    }

    if (n > 0)
    {
        const float sr = (float) juce::jmax (8000.0, currentSampleRate.load (std::memory_order_relaxed));
        const float alpha = 1.0f - std::exp (-(float) n / (0.11f * sr));
        auto smooth = [alpha] (std::atomic<float>& st, float cur)
        {
            const float prev = st.load (std::memory_order_relaxed);
            st.store (cur > prev ? prev + 0.55f * (cur - prev) : prev + alpha * (cur - prev), std::memory_order_relaxed);
        };
        smooth (meterMidLin2,   (float) (sumMid2 / (double) n));
        smooth (meterSideLin2,  (float) (sumSide2 / (double) n));
        smooth (meterDeltaLin2, (float) (sumDelta2 / (double) n));
        liveStageMeter.commit (n, sr, engineSleeping && blockIsZero && wetMix == 1.0f && target == 1.0f);
        const float prevPk = meterOutPeak.load (std::memory_order_relaxed);
        meterOutPeak.store (blkPeak > prevPk ? blkPeak : prevPk * (1.0f - 0.5f * alpha), std::memory_order_relaxed);

        const float gr = juce::Decibels::gainToDecibels (blkMinGain, -60.0f);
        const float decayDb = 15.0f * (float) n / sr;
        limiterGainDb.store (juce::jmin (0.0f, juce::jmin (gr, limiterGainDb.load (std::memory_order_relaxed) + decayDb)),
                             std::memory_order_relaxed);
    }

    if (n > 0)
    {
        const int64_t elapsedTicks = juce::Time::getHighResolutionTicks() - t0Ticks;
        const int64_t tps = juce::jmax<int64_t> (1, juce::Time::getHighResolutionTicksPerSecond());
        const uint32_t elapsedUs = (uint32_t) juce::jmax<int64_t> (0, (elapsedTicks * 1000000LL) / tps);
        uint32_t prevMax = maxBlockProcUs.load (std::memory_order_relaxed);
        while (elapsedUs > prevMax && ! maxBlockProcUs.compare_exchange_weak (prevMax, elapsedUs, std::memory_order_relaxed)) {}
        const double srBudget = juce::jmax (8000.0, currentSampleRate.load (std::memory_order_relaxed));
        const uint32_t budgetUs = (uint32_t) ((1000000.0 * (double) n) / srBudget);
        if (budgetUs > 0 && elapsedUs > budgetUs)
            blockOverruns.fetch_add (1u, std::memory_order_relaxed);
    }
    const bool firstAudioBlock = (lastAudioBlockMs.load (std::memory_order_relaxed) == 0);
    lastAudioBlockMs.store (nowMs, std::memory_order_relaxed);
    telemetrySampleAccum += n;
    const int telStride = juce::jmax (1, (int) std::lround (0.008 * juce::jmax (8000.0, currentSampleRate.load (std::memory_order_relaxed))));
    if (engineStatusWriter && (firstAudioBlock || telemetrySampleAccum >= telStride))
    {
        telemetrySampleAccum = 0;
        publishTelemetry (true, nowMs);
    }
}

float ClearXtcProcessor::processChain (float* L, float* R, int n, double& outDeltaSum2)
{
    outDeltaSum2 = 0.0;
    float minGain = 1.0f, minShare = 1.0f, minGuard = 1.0f;
    const bool guardOn = phaseGuardEnabled.load (std::memory_order_relaxed);

    outGain.setTargetValue (juce::Decibels::decibelsToGain (apvts.getRawParameterValue ("output")->load()));
    for (int pos = 0; pos < n; pos += maxBlock)
    {
        const int m = juce::jmin (maxBlock, n - pos);

        float* dIn  = sideMonoIn.data();
        float* sbL  = sideBuf.getWritePointer (0);
        float* sbR  = sideBuf.getWritePointer (1);
        float* upL  = bassBuf.getWritePointer (0);
        float* upR  = bassBuf.getWritePointer (1);
        float* subL = subBuf.getWritePointer (0);
        float* subR = subBuf.getWritePointer (1);
        // Synchronize live Deep Bass (8 <-> 12 ms) delay transitions with dynamicConvolver's exact bank swap sample!
        // Gate on even bankCommitSeq so centreDelay never swaps ahead of an in-progress 4-convolver commit.
        int delaySwapAt = -1, delaySwapLat = 0;
        const bool commitIdle = ((bankCommitSeq.load (std::memory_order_seq_cst) & 1ull) == 0ull);
        const int curBankLat  = dynamicConvolver.getCurrentBankLatency();
        const int pendBankLat = dynamicConvolver.getPendingBankLatency();
        if (commitIdle && (convolverSleeping || dynamicConvolver.isCold()))
        {
            const int wantLat = pendBankLat > 0 ? pendBankLat : pendingXtcDelaySamples.load (std::memory_order_acquire);
            if (wantLat > 0 && wantLat != appliedXtcDelaySamples && delayXfadeRem == 0)
            {
                delaySwapAt  = 0;
                delaySwapLat = wantLat;
            }
        }
        else if (commitIdle && dynamicConvolver.hasPendingBankSwap() && pendBankLat > 0 && pendBankLat != appliedXtcDelaySamples && delayXfadeRem == 0)
        {
            const int at = xtc::dyn::DynamicSideConvolver::kB2 - dynamicConvolver.getPos2();
            if (at >= 0 && at < m)
            {
                delaySwapAt  = at;
                delaySwapLat = pendBankLat;
            }
        }
        else if (curBankLat > 0 && curBankLat != appliedXtcDelaySamples && delayXfadeRem == 0)
        {
            delaySwapAt  = 0;
            delaySwapLat = curBankLat;
        }

        // v1.17.0: Optional 2-Person Safe Stage softening (smoothly scales XTC delta to 0.30 when 2nd listener is present)
        const bool dualSoft = dualZoneEnabled.load (std::memory_order_relaxed)
                           && liveSecondListener.load (std::memory_order_relaxed)
                           && ! measureBypass.load (std::memory_order_relaxed);
        const float dualTarget = dualSoft ? 0.30f : 1.0f;
        const float dualAlpha  = 1.0f - std::exp (-1.0f / (0.60f * (float) std::max (8000.0, currentSampleRate.load (std::memory_order_relaxed))));

        float maxAbsSide = 0.0f;
        for (int i = 0; i < m; ++i)
        {
            if (i == delaySwapAt && delaySwapLat > 0 && delaySwapLat != appliedXtcDelaySamples)
            {
                delayXfadeFrom = appliedXtcDelaySamples > 0 ? appliedXtcDelaySamples : delaySwapLat;
                delayXfadeTo   = delaySwapLat;
                delayXfadeRem  = xtc::dyn::DynamicSideConvolver::kB1;   // 39-5: match the Stage-1 64-sample swap
                appliedXtcDelaySamples = delaySwapLat;
            }
            const float rawL = L[pos + i];
            const float rawR = R[pos + i];
            phaseGuard.step (rawL, rawR, guardOn, guardLo[(size_t) i], guardMd[(size_t) i]);
            if (dualSoft || dualXtcScale < 0.9999f)
            {
                dualXtcScale += dualAlpha * (dualTarget - dualXtcScale);
                if (! dualSoft && dualXtcScale > 0.9995f) dualXtcScale = 1.0f;
                guardLo[(size_t) i] *= dualXtcScale;
                guardMd[(size_t) i] *= dualXtcScale;
            }
            const float s = 0.5f * (rawL + rawR);
            const float d = 0.5f * (rawL - rawR);
            centreDelay.pushSample (0, s);
            sideRefDelay.pushSample (0, d);
            if (delayXfadeRem > 0)
            {
                const float oldD = (float) std::max (0, delayXfadeFrom - borrowedLookahead);
                const float newD = (float) std::max (0, delayXfadeTo   - borrowedLookahead);
                const float a    = (float) (xtc::dyn::DynamicSideConvolver::kB1 - delayXfadeRem)
                                 * (1.0f / (float) xtc::dyn::DynamicSideConvolver::kB1);
                const float sOld = centreDelay.popSample  (0, oldD, false);
                const float sNew = centreDelay.popSample  (0, newD, true);
                const float dOld = sideRefDelay.popSample (0, oldD, false);
                const float dNew = sideRefDelay.popSample (0, newD, true);
                L[pos + i] = sOld + a * (sNew - sOld);
                R[pos + i] = dOld + a * (dNew - dOld);
                if (--delayXfadeRem == 0)
                {
                    centreDelay.setDelay  (newD);
                    sideRefDelay.setDelay (newD);
                }
            }
            else
            {
                L[pos + i] = centreDelay.popSample (0);
                R[pos + i] = sideRefDelay.popSample (0);   // exact xtcDelay-aligned dry side reference
            }
            dIn[i]     = d;
            maxAbsSide = std::max (maxAbsSide, std::abs (d));
        }
        const int sideDrainNeed = std::max ({ 1024, activeFilterTaps.load (std::memory_order_relaxed),
                                              (int) std::ceil (tailSeconds.load (std::memory_order_relaxed)
                                                               * std::max (8000.0, currentSampleRate.load (std::memory_order_relaxed))) }) + 1024;
        const uint64_t commitSeen = bankCommitSeq.load (std::memory_order_seq_cst);   // before the next line: banks for three convolvers bring it with them
        const bool useSub = subBandEnabled.load (std::memory_order_acquire);
        const bool sideAsleepThisSub = (maxAbsSide <= 1.0e-15f && convolverSleeping);
        if (sideAsleepThisSub)
        {
            std::memset (sbL,  0, (size_t) m * sizeof (float));
            std::memset (sbR,  0, (size_t) m * sizeof (float));
            std::memset (upL,  0, (size_t) m * sizeof (float));
            std::memset (upR,  0, (size_t) m * sizeof (float));
            if (useSub)
            {
                std::memset (subL, 0, (size_t) m * sizeof (float));
                std::memset (subR, 0, (size_t) m * sizeof (float));
            }
        }
        else
        {
            if (convolverSleeping)
            {
                convolverSleeping = false;
                dynamicConvolver.snapWeightsToTarget (false);     // the newest banks are taken together just below
                bassConvolver.snapWeightsToTarget (false);
                if (useSub) subConvolver.snapWeightsToTarget (false);
                bassTracker.snapToTarget();
                if (useSub) subTracker.snapToTarget();
            }
            if (useSub)
                dynamicConvolver.processTriple (dIn, sbL, sbR, bassConvolver, upL, upR, subConvolver, subL, subR, m, &bankCommitSeq);
            else
                dynamicConvolver.processPair (dIn, sbL, sbR, bassConvolver, upL, upR, m, &bankCommitSeq, commitSeen);
            if (maxAbsSide <= 1.0e-15f)
            {
                sideSilentSamples += m;
                if (sideSilentSamples >= sideDrainNeed)
                {
                    dynamicConvolver.clearSignalHistory (false);
                    bassConvolver.clearSignalHistory (false);
                    bassTracker.clearSignalHistory();
                    if (useSub)
                    {
                        subConvolver.clearSignalHistory (false);
                        subTracker.clearSignalHistory();
                    }
                    convolverSleeping = true;
                }
            }
            else
            {
                sideSilentSamples = 0;
            }
        }
        const bool useSplit = dynamicConvolver.isCurrentBankSplitBass();
        if (useSub)
        {
            for (int i = 0; i < m; ++i)
            {
                const float g     = outGain.getNextValue();
                const float s     = L[pos + i];
                const float dRef  = R[pos + i];
                const float aLo   = guardLo[(size_t) i];
                const float aMd   = guardMd[(size_t) i];
                const float dSubL = subL[i];
                const float dSubR = -subR[i];
                const float dUpL  = upL[i];
                const float dUpR  = -upR[i];
                const float dMdL  = sbL[i] - dRef;
                const float dMdR  = dRef - sbR[i];
                const float dlTot = useSplit ? (aLo * (dSubL + dUpL) + aMd * dMdL) : (aMd * dMdL + (aLo - aMd) * (dSubL + dUpL));
                const float drTot = useSplit ? (aLo * (dSubR + dUpR) + aMd * dMdR) : (aMd * dMdR + (aLo - aMd) * (dSubR + dUpR));
                outDeltaSum2 += 0.5 * ((double) (dlTot * g) * (double) (dlTot * g) + (double) (drTot * g) * (double) (drTot * g));
                // In both split & non-split modes, keep (sbL - dRef) free of unaligned dLoL before wavefrontTracker
                // (eliminates 2.67 ms bass comb echo when useSplit == false && aLo != aMd!).
                L[pos + i] = (s + dRef + aMd * dMdL) * g;
                R[pos + i] = (s - dRef + aMd * dMdR) * g;
                upL[i]     = dUpL  * g;
                upR[i]     = dUpR  * g;
                subL[i]    = dSubL * g;
                subR[i]    = dSubR * g;
                minGuard   = std::min (minGuard, std::min (aLo, aMd));
            }
            wavefrontTracker.processInPlace (L + pos, R + pos, m);
            if (! sideAsleepThisSub)
            {
                bassTracker.processInPlace (upL, upR, m);
                subTracker.processInPlace (subL, subR, m);
            }
            if (useSplit)
            {
                for (int i = 0; i < m; ++i)
                {
                    const float aLo = guardLo[(size_t) i];
                    upL[i]  *= aLo; upR[i]  *= aLo;
                    subL[i] *= aLo; subR[i] *= aLo;
                    L[pos + i] += upL[i] + subL[i];
                    R[pos + i] += upR[i] + subR[i];
                }
            }
            else
            {
                for (int i = 0; i < m; ++i)
                {
                    const float aLo = guardLo[(size_t) i];
                    const float aMd = guardMd[(size_t) i];
                    const float diff = aLo - aMd;
                    if (diff != 0.0f)
                    {
                        L[pos + i] += diff * (upL[i] + subL[i]);
                        R[pos + i] += diff * (upR[i] + subR[i]);
                    }
                    upL[i]  *= aLo; upR[i]  *= aLo;
                    subL[i] *= aLo; subR[i] *= aLo;
                }
            }
            liveTrackDelayUs.store (wavefrontTracker.getAppliedDelayDiffUs(), std::memory_order_relaxed);
            minGain  = std::min (minGain, limiter.process (L + pos, R + pos, subL, subR, upL, upR, m));
        }
        else
        {
            for (int i = 0; i < m; ++i)
            {
                const float g     = outGain.getNextValue();
                const float s     = L[pos + i];
                const float dRef  = R[pos + i];
                const float aLo   = guardLo[(size_t) i];
                const float aMd   = guardMd[(size_t) i];
                const float dLoL  = upL[i];
                const float dLoR  = -upR[i];
                const float dMdL  = sbL[i] - dRef;
                const float dMdR  = dRef - sbR[i];
                const float dlTot = useSplit ? (aLo * dLoL + aMd * dMdL) : (aMd * dMdL + (aLo - aMd) * dLoL);
                const float drTot = useSplit ? (aLo * dLoR + aMd * dMdR) : (aMd * dMdR + (aLo - aMd) * dLoR);
                outDeltaSum2 += 0.5 * ((double) (dlTot * g) * (double) (dlTot * g) + (double) (drTot * g) * (double) (drTot * g));
                L[pos + i] = (s + dRef + aMd * dMdL) * g;
                R[pos + i] = (s - dRef + aMd * dMdR) * g;
                upL[i]     = dLoL * g;
                upR[i]     = dLoR * g;
                minGuard   = std::min (minGuard, std::min (aLo, aMd));
            }
            wavefrontTracker.processInPlace (L + pos, R + pos, m);
            if (! sideAsleepThisSub)
                bassTracker.processInPlace (upL, upR, m);
            if (useSplit)
            {
                for (int i = 0; i < m; ++i)
                {
                    const float aLo = guardLo[(size_t) i];
                    upL[i] *= aLo; upR[i] *= aLo;
                    L[pos + i] += upL[i];
                    R[pos + i] += upR[i];
                }
            }
            else
            {
                for (int i = 0; i < m; ++i)
                {
                    const float aLo  = guardLo[(size_t) i];
                    const float aMd  = guardMd[(size_t) i];
                    const float diff = aLo - aMd;
                    if (diff != 0.0f)
                    {
                        L[pos + i] += diff * upL[i];
                        R[pos + i] += diff * upR[i];
                    }
                    upL[i] *= aLo; upR[i] *= aLo;
                }
            }
            liveTrackDelayUs.store (wavefrontTracker.getAppliedDelayDiffUs(), std::memory_order_relaxed);
            minGain  = std::min (minGain, limiter.process (L + pos, R + pos, upL, upR, m));
        }
        minShare = std::min (minShare, limiter.getLowestBassShare());
    }
    bassShare.store (minShare, std::memory_order_relaxed);
    // For the screen only: 0.55 and 0.12 of the way per 10 ms, however long the host's blocks are
    const float prevG = meterGuardShare.load (std::memory_order_relaxed);
    const float tens  = (float) n / (float) std::max (80.0, 0.010 * currentSampleRate.load (std::memory_order_relaxed));
    meterGuardShare.store (minGuard + std::pow (minGuard < prevG ? 0.45f : 0.88f, tens) * (prevG - minGuard), std::memory_order_relaxed);
    return minGain;
}

void ClearXtcProcessor::processBlockBypassed (juce::AudioBuffer<float>& buffer, juce::MidiBuffer&)
{
    juce::ScopedNoDenormals noDenormals;
    if (eqApoEditPipeHost || (eqApoGuiHost && activeEditors.load (std::memory_order_relaxed) > 0))
    {
        buffer.clear();
        return;
    }
    if (buffer.getNumChannels() < 2 || ! prepared || ! audioChainPrepared)
        return;
    fullSilentSamples = 0;
    engineSleeping    = false;
    const int64_t t0Ticks = juce::Time::getHighResolutionTicks();
    clearBadSamples (buffer);
    ++blocksProcessed;
    hostBypassActive.store (true, std::memory_order_relaxed);

    const int64_t nowMs = juce::Time::currentTimeMillis();
    updateAudioHeadPose (nowMs, buffer.getNumSamples());

    const int n = buffer.getNumSamples();
    double sumMid2 = 0.0, sumSide2 = 0.0;
    float blkPeak = 0.0f;
    for (int pos = 0; pos < n; pos += maxBlock)
    {
        const int m = juce::jmin (maxBlock, n - pos);
        for (int c = 0; c < 2; ++c)
            scratch.copyFrom (c, 0, buffer, c, pos, m);
        double unusedDelta2 = 0.0;
        processChain (scratch.getWritePointer (0), scratch.getWritePointer (1), m, unusedDelta2);
        dryGain.setCurrentAndTargetValue (1.0f);
        float* io[] = { buffer.getWritePointer (0, pos), buffer.getWritePointer (1, pos) };
        processDry (io[0], io[1], io[0], io[1], m, false);
        for (int i = 0; i < m; ++i)
        {
            const float mid  = 0.5f * (io[0][i] + io[1][i]);
            const float side = 0.5f * (io[0][i] - io[1][i]);
            sumMid2  += (double) mid * (double) mid;
            sumSide2 += (double) side * (double) side;
            blkPeak   = juce::jmax (blkPeak, juce::jmax (std::abs (io[0][i]), std::abs (io[1][i])));
        }
    }
    if (n > 0)
    {
        const float sr = (float) juce::jmax (8000.0, currentSampleRate.load (std::memory_order_relaxed));
        meterMidLin2.store   ((float) (sumMid2 / (double) n), std::memory_order_relaxed);
        meterSideLin2.store  ((float) (sumSide2 / (double) n), std::memory_order_relaxed);
        meterOutPeak.store   (blkPeak, std::memory_order_relaxed);
        liveStageMeter.commit (n, sr, true);
    }
    meterDeltaLin2.store (0.0f, std::memory_order_relaxed);
    limiterGainDb.store (0.0f, std::memory_order_relaxed);
    if (n > 0)
    {
        const int64_t elapsedTicks = juce::Time::getHighResolutionTicks() - t0Ticks;
        const int64_t tps = juce::jmax<int64_t> (1, juce::Time::getHighResolutionTicksPerSecond());
        const uint32_t elapsedUs = (uint32_t) juce::jmax<int64_t> (0, (elapsedTicks * 1000000LL) / tps);
        uint32_t prevMax = maxBlockProcUs.load (std::memory_order_relaxed);
        while (elapsedUs > prevMax && ! maxBlockProcUs.compare_exchange_weak (prevMax, elapsedUs, std::memory_order_relaxed)) {}
        const double srBudget = juce::jmax (8000.0, currentSampleRate.load (std::memory_order_relaxed));
        const uint32_t budgetUs = (uint32_t) ((1000000.0 * (double) n) / srBudget);
        if (budgetUs > 0 && elapsedUs > budgetUs)
            blockOverruns.fetch_add (1u, std::memory_order_relaxed);
    }
    const bool firstAudioBlock = (lastAudioBlockMs.load (std::memory_order_relaxed) == 0);
    lastAudioBlockMs.store (nowMs, std::memory_order_relaxed);
    telemetrySampleAccum += n;
    const int telStride = juce::jmax (1, (int) std::lround (0.008 * juce::jmax (8000.0, currentSampleRate.load (std::memory_order_relaxed))));
    if (engineStatusWriter && (firstAudioBlock || telemetrySampleAccum >= telStride))
    {
        telemetrySampleAccum = 0;
        publishTelemetry (true, nowMs);
    }
}

void ClearXtcProcessor::getStateInformation (juce::MemoryBlock& dest)
{
    if (auto xml = apvts.copyState().createXml())
        copyXmlToBinary (*xml, dest);
}

void ClearXtcProcessor::setStateInformation (const void* data, int size)
{
    if (auto xml = getXmlFromBinary (data, size))
        if (xml->hasTagName (apvts.state.getType()))
        {
            auto tree = juce::ValueTree::fromXml (*xml);
            for (int i = tree.getNumChildren(); --i >= 0;)
            {
                const auto id = tree.getChild (i).getProperty ("id").toString();
                if (apvts.getParameter (id) == nullptr)
                    tree.removeChild (i, nullptr);
            }
            apvts.replaceState (tree);
        }
    if (curveVersion.load() == 0)
        dirty = true;
}

juce::AudioProcessorEditor* ClearXtcProcessor::createEditor()
{
    if (! eqApoGuiHost && curveVersion.load() == 0)
        redesign (false);
    return new ClearXtcEditor (*this);
}

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
    return new ClearXtcProcessor();
}
