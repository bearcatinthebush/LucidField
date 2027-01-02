#pragma once

// Lock-free cross-session shared-memory telemetry bridge between Equalizer APO's audio engine
// (audiodg.exe running as NT AUTHORITY\LOCAL SERVICE in Session 0) and the GUI panel instance
// (Editor.exe running as the user in Session 1). Backed by a small memory-mapped file inside
// C:\ProgramData\ClearXTC (never in Equalizer APO's config folder, so zero config reloads occur).

#include <juce_core/juce_core.h>
#include <atomic>
#include <cstdint>
#include <cstring>

#if JUCE_WINDOWS
 #ifndef WIN32_LEAN_AND_MEAN
  #define WIN32_LEAN_AND_MEAN
 #endif
 #ifndef NOMINMAX
  #define NOMINMAX
 #endif
 #include <windows.h>
#endif

namespace xtc::bridge
{
constexpr uint32_t kMagic   = 0x43585434u;   // "CXT4"
constexpr uint32_t kVersion = 4u;

enum EngineFlags : uint32_t
{
    kFlagCompareOff       = 1u << 0,
    kFlagMeasuring        = 1u << 1,
    kFlagHostBypassed     = 1u << 2,
    kFlagFileReadError    = 1u << 3,
    kFlagInAudioEngine    = 1u << 4,
    kFlagEngineNotRunning = 1u << 5,
    kFlagHeadTrackOn      = 1u << 6,
    kFlagHeadTrackLocked  = 1u << 7,
    kFlagCandidateAbOn    = 1u << 8,
    kFlagPhaseGuardOn     = 1u << 9,
    // bit 10 reserved (high-band extension of versions 1.5 to 1.17); bit 11 reserved (deep-bass); bits 12..13 reserved (3D Room EQ); bit 14 reserved (world-stage)
    kFlagDualZoneOn       = 1u << 15,
    kFlagSecondListener   = 1u << 16
};

struct EngineTelemetry
{
    uint32_t magic          = kMagic;
    uint32_t version        = kVersion;
    uint64_t seq            = 0;        // seqlock counter (even = stable, odd = writing)
    int64_t  heartbeatMs    = 0;        // updated on designer ticks and audio blocks
    int64_t  lastAudioMs    = 0;        // timestamp of most recent processBlock
    uint32_t hostPid        = 0;
    uint32_t instanceId     = 0;        // distinguishes active vs idle plugin instances
    uint32_t sampleRate     = 0;
    uint32_t activeTaps     = 0;        // 0 when no measurement file is loaded (XTC inactive)
    uint32_t latencySamples = 0;
    uint32_t earsPositions  = 0;        // 0 = no valid measurement loaded in the engine
    uint32_t sittingsMerged = 0;
    uint32_t flags          = 0;
    float    outputGainDb   = 0.0f;
    float    midRmsDb       = -96.0f;   // (L + R) / 2 level leaving/entering engine
    float    sideInRmsDb    = -96.0f;   // (L - R) / 2 stereo difference entering XTC
    float    xtcDeltaRmsDb  = -96.0f;   // RMS(wet - dry): actual cross-cancellation signal injected
    float    outPeakDb      = -96.0f;
    float    limiterGrDb    = 0.0f;     // <= 0 dB gain reduction in real engine
    char     hostName[48]   = {};
    // Head-tracking & multi-pose engine telemetry reported live from audiodg.exe:
    uint32_t poseBins       = 1;        // 1 = front filter only, 2..6 = multi-pose filter bank active
    float    trackXCm       = 0.0f;     // + = right speaker side, - = left speaker side
    float    trackZCm       = 0.0f;     // + = forward toward speakers, - = backward
    float    trackYawDeg    = 0.0f;     // + = turned right, - = turned left
    float    trackDelayUs   = 0.0f;     // live differential speaker delay (tauR - tauL) in microseconds
    float    trackFps       = 0.0f;     // camera frame rate observed by engine
    uint32_t maxBlockUs     = 0;        // worst-case processBlock execution time in microseconds
    uint32_t overrunCount   = 0;        // count of processBlock calls exceeding block duration budget
    float    phaseGuardShare= 1.0f;     // 1.0 = full XTC, < 1.0 = anti-phase guard softening excess delta
    // Real-time 3-band spatial & soundstage HUD telemetry (60-250 Hz, 250-1600 Hz, 1.6-8 kHz)
    static constexpr int kHudBands     = 3;
    static constexpr int kStageSectors = 9;
    float    bandDb[kHudBands]       = { -96.0f, -96.0f, -96.0f };  // band RMS level (dBFS)
    float    bandPan[kHudBands]      = { 0.0f, 0.0f, 0.0f };        // -1 (hard L) .. 0 (center) .. +1 (hard R)
    float    bandWidth[kHudBands]    = { 0.0f, 0.0f, 0.0f };        // 0 (mono) .. 1 (full stereo width)
    float    bandCorr[kHudBands]     = { 1.0f, 1.0f, 1.0f };        // -1 (anti-phase) .. +1 (in-phase mono)
    float    stageArc[kStageSectors] = {};                          // 0..1 angular energy distribution (L -> C -> R)
};

static_assert (sizeof (EngineTelemetry) <= 448, "EngineTelemetry fits comfortably inside the 512-byte shared memory page");

class SharedTelemetryMap
{
public:
    SharedTelemetryMap() = default;
    ~SharedTelemetryMap() { close(); }

    bool isOpen() const noexcept { return mappedPtr.load (std::memory_order_acquire) != nullptr; }

    bool open (const juce::File& file, bool writable)
    {
        if (isOpen() && isWritable == writable && mappedPath == file.getFullPathName())
            return true;
        close();
       #if JUCE_WINDOWS
        if (file == juce::File())
            return false;
        if (writable)
            file.getParentDirectory().createDirectory();

        SECURITY_DESCRIPTOR sd {};
        SECURITY_ATTRIBUTES sa {};
        SECURITY_ATTRIBUTES* psa = nullptr;
        if (writable && InitializeSecurityDescriptor (&sd, SECURITY_DESCRIPTOR_REVISION)
            && SetSecurityDescriptorDacl (&sd, TRUE, nullptr, FALSE))
        {
            sa.nLength = sizeof (sa);
            sa.lpSecurityDescriptor = &sd;
            sa.bInheritHandle = FALSE;
            psa = &sa;
        }

        const DWORD access = writable ? (GENERIC_READ | GENERIC_WRITE) : GENERIC_READ;
        const DWORD share  = FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE;
        const DWORD disp   = writable ? OPEN_ALWAYS : OPEN_EXISTING;
        HANDLE hf = CreateFileW (file.getFullPathName().toWideCharPointer(), access, share, psa, disp, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (hf == INVALID_HANDLE_VALUE)
            return false;

        if (writable)
        {
            LARGE_INTEGER sz {};
            if (! GetFileSizeEx (hf, &sz) || sz.QuadPart < 512)
            {
                char zeros[512] = {};
                DWORD written = 0;
                SetFilePointer (hf, 0, nullptr, FILE_BEGIN);
                WriteFile (hf, zeros, sizeof (zeros), &written, nullptr);
            }
        }

        HANDLE hm = CreateFileMappingW (hf, psa, writable ? PAGE_READWRITE : PAGE_READONLY, 0, 512, nullptr);
        CloseHandle (hf);
        if (hm == nullptr)
            return false;

        void* ptr = MapViewOfFile (hm, writable ? FILE_MAP_ALL_ACCESS : FILE_MAP_READ, 0, 0, 512);
        if (ptr == nullptr)
        {
            CloseHandle (hm);
            return false;
        }
        mappedPath = file.getFullPathName();
        {
            // publish() runs on the audio thread: it must not see the memory before it is said whether it may write there
            const juce::SpinLock::ScopedLockType lock (publishLock);
            mapHandle  = hm;
            isWritable = writable;
            mappedPtr.store (static_cast<EngineTelemetry*> (ptr), std::memory_order_release);
        }
        return true;
       #else
        juce::ignoreUnused (file, writable);
        return false;
       #endif
    }

    void close()
    {
       #if JUCE_WINDOWS
        EngineTelemetry* was = nullptr;
        {
            const juce::SpinLock::ScopedLockType lock (publishLock);    // nobody is writing there any more
            was = mappedPtr.exchange (nullptr, std::memory_order_acq_rel);
            isWritable = false;
        }
        if (was != nullptr)
            UnmapViewOfFile (was);
        if (mapHandle != nullptr)
        {
            CloseHandle ((HANDLE) mapHandle);
            mapHandle = nullptr;
        }
       #endif
        mappedPath.clear();
    }

    void publish (const EngineTelemetry& src) noexcept
    {
        const juce::SpinLock::ScopedTryLockType lock (publishLock);
        EngineTelemetry* const to = mappedPtr.load (std::memory_order_acquire);
        if (! lock.isLocked() || to == nullptr || ! isWritable)
            return;
       #if JUCE_WINDOWS
        // Never let an unused/less-recent secondary endpoint instance overwrite an alive primary audio instance
        const int64_t hbAge = src.heartbeatMs - to->heartbeatMs;
        if (to->magic == kMagic && to->version == kVersion
            && to->instanceId != 0 && to->instanceId != src.instanceId)
        {
            const int64_t curAuAge = src.heartbeatMs - to->lastAudioMs;
            const int64_t srcAuAge = src.heartbeatMs - src.lastAudioMs;
            const bool curAlive  = to->heartbeatMs > 0 && hbAge >= -500 && hbAge < 1500;
            const bool curActive = to->lastAudioMs > 0 && curAuAge >= -500 && curAuAge < 450;
            const bool srcActive = src.lastAudioMs > 0 && srcAuAge >= -500 && srcAuAge < 450;
            if ((! srcActive && curActive) || (curAlive && to->lastAudioMs > src.lastAudioMs))
                return;
        }
        volatile LONG64* seqPtr = reinterpret_cast<volatile LONG64*> (&to->seq);
        const uint64_t curSeq = (uint64_t) InterlockedCompareExchange64 (seqPtr, 0, 0);
        uint64_t writeSeq = curSeq + 1ull;
        if ((curSeq & 1ull) != 0ull)
        {
            // Reclaim an orphaned odd seqlock left behind if an earlier audiodg.exe crashed mid-publish (or NTP stepped backwards)
            const bool staleOdd = (to->magic != kMagic || to->version != kVersion
                                   || to->heartbeatMs <= 0
                                   || (src.heartbeatMs > 0 && (hbAge > 2500 || hbAge < -2500)));
            if (! staleOdd)
                return;   // another live instance is mid-write; skip non-blockingly on RT thread
            writeSeq = curSeq + 2ull;   // keep odd while reclaiming via atomic CAS
        }
        if ((uint64_t) InterlockedCompareExchange64 (seqPtr, (LONG64) writeSeq, (LONG64) curSeq) != curSeq)
            return;
        MemoryBarrier();
        to->magic   = kMagic;
        to->version = kVersion;
        constexpr size_t kPayOff = offsetof (EngineTelemetry, heartbeatMs);
        std::memcpy (reinterpret_cast<char*> (to) + kPayOff,
                     reinterpret_cast<const char*> (&src) + kPayOff,
                     sizeof (EngineTelemetry) - kPayOff);
        MemoryBarrier();
        InterlockedExchange64 (seqPtr, (LONG64) (writeSeq + 1ull));
       #else
        juce::ignoreUnused (src);
       #endif
    }

    void unpublish (uint32_t instanceId) noexcept
    {
        const juce::SpinLock::ScopedLockType lock (publishLock);
        EngineTelemetry* const to = mappedPtr.load (std::memory_order_acquire);
        if (to == nullptr || ! isWritable || instanceId == 0)
            return;
       #if JUCE_WINDOWS
        if (to->magic == kMagic && to->version == kVersion && to->instanceId == instanceId)
        {
            volatile LONG64* seqPtr = reinterpret_cast<volatile LONG64*> (&to->seq);
            for (int attempt = 0; attempt < 8; ++attempt)
            {
                const uint64_t curSeq = (uint64_t) InterlockedCompareExchange64 (seqPtr, 0, 0);
                if ((curSeq & 1ull) != 0ull) { SwitchToThread(); continue; }
                const uint64_t writeSeq = curSeq + 1ull;
                if ((uint64_t) InterlockedCompareExchange64 (seqPtr, (LONG64) writeSeq, (LONG64) curSeq) != curSeq)
                    continue;
                MemoryBarrier();
                if (to->instanceId == instanceId)
                {
                    to->heartbeatMs = 0;
                    to->lastAudioMs = 0;
                    to->instanceId  = 0;
                }
                MemoryBarrier();
                InterlockedExchange64 (seqPtr, (LONG64) (writeSeq + 1ull));
                break;
            }
        }
       #endif
    }

    bool read (EngineTelemetry& dst) const noexcept
    {
        const EngineTelemetry* const from = mappedPtr.load (std::memory_order_acquire);
        if (from == nullptr)
            return false;
       #if JUCE_WINDOWS
        volatile const uint64_t* seqPtr = &from->seq;
        for (int attempt = 0; attempt < 4; ++attempt)
        {
            const uint64_t s1 = *seqPtr;
            if ((s1 & 1ull) != 0ull)
                continue;
            MemoryBarrier();
            EngineTelemetry tmp;
            std::memcpy (&tmp, from, sizeof (EngineTelemetry));
            MemoryBarrier();
            const uint64_t s2 = *seqPtr;
            if (s1 == s2 && tmp.magic == kMagic && tmp.version == kVersion && s1 > 0)
            {
                dst = tmp;
                return true;
            }
        }
       #else
        juce::ignoreUnused (dst);
       #endif
        return false;
    }

private:
    juce::SpinLock publishLock;
    void* mapHandle = nullptr;
    std::atomic<EngineTelemetry*> mappedPtr { nullptr };
    bool isWritable = false;
    juce::String mappedPath;
};
} // namespace xtc::bridge
