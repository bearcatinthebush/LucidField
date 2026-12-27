// Windows audio utilities for ClearXTC:
//  1) In-ear sweep playback + optional USB mic capture + Korean SAPI voice prompts.
//  2) Atomic file replacement with automatic parent-folder ACL inheritance guarantee (LOCAL SERVICE readable).
//  3) User-triggered stereo L -> Centre -> R audition signal and WASAPI loopback self-verification.
#pragma once

#include "GuidedTake.h"
#include "Measure.h"

#include <atomic>
#include <functional>
#include <string>
#include <vector>

namespace xtc::meas
{
struct Device { std::string name, id; };
std::vector<Device> listDevices (bool capture);
std::string findDeviceName (bool capture, const std::string& part);
std::string findUsbRecorder();                            // a Zoom H1 that is connected as a microphone; empty: none

// Adds an inaudible (-90 dBFS RMS TPDF) keep-alive signal outside every sweep and its quiet guard margin
// ([startL - 0.50 s, startR + sweepSec + 1.05 s]) so HDMI/eARC/AVR outputs never silence-gate during long waits.
void applyKeepAliveOutsideSweeps (const Sequence& s, double fs, std::vector<float>& L, std::vector<float>& R);

bool playAndRecord (const std::string& outPart, const std::string& inPart, const Sequence& s, const Prompts* prompts,
                    std::vector<std::vector<float>>* rec, double* recFs, std::string& error,
                    const std::function<void (double)>& progress = {}, const std::atomic<bool>* cancel = nullptr);

// Pose by pose: waits until the listener has taken the pose and holds still (webcam: seen; without one: a moment after the spoken
// guide), plays its sweeps, and with a USB recorder looks at them at once and measures the pose again if the sound broke off
// (GuidedTake.h). outSchedule: when the sweeps that count were played, exact to the sample.
bool playGuidedAndRecord (const std::string& outPart, const std::string& inPart,
                          const Sequence& s, const Prompts* prompts, bool webcam,
                          const std::function<GuidedPoseSample()>& readPose,
                          const std::function<void (int zoneIndex)>& onZoneLock,
                          GuidedScheduleOut& outSchedule,
                          std::vector<std::vector<float>>* rec, double* recFs, std::string& error,
                          const std::function<void (const GuidedProgress&)>& progress = {},
                          const std::atomic<bool>* cancel = nullptr);

// General WASAPI render + optional capture helper for custom sequences (such as Closed-Loop C0-preconvolved sweeps).
bool playCustomAndRecord (const std::string& outPart, const std::string& inPart,
                          const std::function<bool (double fsOut, int chOut, std::vector<std::vector<float>>& chBuffers, std::string& err)>& buildAudio,
                          std::vector<std::vector<float>>* rec, double* recFs, std::string& error,
                          const std::function<void (double)>& progress = {}, const std::atomic<bool>* cancel = nullptr);

int makeVoicePrompts (const std::string& dir, double waitSeconds, int positions, std::string& error,
                      Protocol protocol = Protocol::legacy5, bool brisk = false);     // brisk: Sequence::makeQuickFrontUsb

// Ensures `utf8Path` inherits ACLs from its parent folder (critical on Windows when replacing files inside
// Equalizer APO's config folder so audiodg.exe running as NT AUTHORITY\LOCAL SERVICE never loses read access).
void ensureParentAclInheritance (const std::string& utf8Path);

// Atomic rename `from` -> `to` with brief busy retries + parent ACL inheritance enforcement.
bool moveFileOver (const std::string& from, const std::string& to);

// User-triggered stereo stage audition (Left -> Centre -> Right warm band-limited noise at -24 dBFS).
// phaseCallback receives 0 = Left, 1 = Centre, 2 = Right. Never called automatically.
bool playStereoAudition (const std::string& outPart, const std::atomic<bool>* cancel,
                         const std::function<void (int)>& phaseCallback, std::string& error);

// Live 120 Hz head-tracked 7.1 virtual surround audition streamed in real time through WASAPI -> LucidField XTC.
// Walks a crisp acoustic test stimulus around FL(-30), FC(0), FR(+30), SR(+90), RR(+135), Back(180), RL(-135), SL(-90),
// and a slow 360-deg room orbit while polling live head pose (roomYawDeg, xCm, zCm) so rear speakers stay pinned in the room!
// statusCallback receives (phase 0..8, sourceRoomAzDeg).
bool playSpatial71Audition (const std::string& outPart, const std::atomic<bool>* cancel, float headRadiusM,
                            const std::function<void (float& outRoomYawDeg, float& outXCm, float& outZCm)>& readHeadPose,
                            const std::function<void (int, float)>& statusCallback, std::string& error);

// Streams stereo made on the fly: fill (L, R, n, sampleRate) writes the next n samples, called on this thread with about
// 80 ms queued; it returns false to end. Ends with a short fade, also when cancelled. Other channels stay silent.
bool playStereoStream (const std::string& outPart, const std::atomic<bool>* cancel,
                       const std::function<bool (float*, float*, int, double)>& fill, std::string& error,
                       double queueSec = 0.08);

struct LoopbackReport
{
    bool   ok            = false;
    bool   xtcDetected   = false;
    double crossDb       = -96.0;   // opposite-channel cancellation energy relative to main channel (dB)
    double centreErrDb   = 0.0;     // deviation of (L+R) from pure delay (dB)
    double latencyMs     = 0.0;
    std::string deviceName;
    std::string summary;            // concise Korean summary for the panel banner
};

// User-triggered 2.2 s quiet (-32 dBFS) L/R burst + simultaneous WASAPI loopback deconvolution check.
bool verifySystemLoopback (const std::string& outPart, LoopbackReport& report,
                           const std::atomic<bool>* cancel = nullptr);
} // namespace xtc::meas
