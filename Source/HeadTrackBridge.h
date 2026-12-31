#pragma once

// Lock-free cross-session shared-memory bridge for ClearXTC 120 Hz Optical Head Tracking.
// Connects:
//   1. ClearXtcTracker.exe (Session 1 user process capturing UVC webcam via Media Foundation at up to 120 fps)
//   2. ClearXTC.vst3 inside audiodg.exe (Session 0 LOCAL SERVICE audio engine reading pose in ~15 ns)
//   3. ClearXTC.vst3 inside Editor.exe / standalone host (Session 1 UI controlling camera, zero-point, and preview)
//
// Plain C++17 + Win32 header (zero JUCE dependency so ClearXtcTracker.exe compiles to a tiny standalone binary).

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwchar>
#include <filesystem>
#include <fstream>
#include <memory>
#include <new>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
 #ifndef WIN32_LEAN_AND_MEAN
  #define WIN32_LEAN_AND_MEAN
 #endif
 #ifndef NOMINMAX
  #define NOMINMAX
 #endif
 #include <windows.h>
 #include <objbase.h>
 #include <oleauto.h>
 #include <shlobj.h>
#endif

namespace xtc::ht
{
constexpr uint32_t kMagic        = 0x43584854u;   // "CXHT"
constexpr uint32_t kVersion      = 3u;
constexpr int      kPreviewW     = 640;   // at most; PreviewBlock says how large the picture is
constexpr int      kPreviewH     = 360;
constexpr int      kPreviewBytes = kPreviewW * kPreviewH;
constexpr int      kMaxCameras   = 8;

enum TrackerStatus : uint32_t
{
    kStatusOff           = 0,   // head tracking disabled
    kStatusWaitingCamera = 1,   // enabled, waiting for physical USB webcam hot-plug
    kStatusSearchingFace = 2,   // camera streaming, looking for listener's face
    kStatusTracking      = 3,   // locked onto face, streaming 120 Hz pose
    kStatusCameraError   = 4    // camera busy by another exclusive app or open error
};

struct ControlBlock
{
    uint64_t seq                 = 0;        // seqlock (even = valid, odd = writing)
    int64_t  updatedMs           = 0;
    uint32_t enabled             = 0;        // 1 = run tracker & apply dynamic XTC, 0 = off (releases webcam)
    uint32_t previewSubscribers  = 0;        // >0 or previewUntilMs > now -> publish the preview picture
    int64_t  previewUntilMs      = 0;        // timestamp lease from UI panel (expires automatically when panel closes)
    uint32_t recenterToken       = 0;        // increment to lock current raw face pose as (0 cm, 0 cm, 0 deg)
    uint32_t mirrorX             = 0;        // 1 = invert horizontal & yaw sign (for pre-mirrored cameras)
    float    cameraDistCm        = 90.0f;    // how far away the webcam was at the last zero, as long as the tracker does not say (webcamDistanceCm)
    float    acousticScaleFactor = 1.0f;     // auto-calibrated ratio against in-ear speed-of-sound measurement
    uint32_t customZeroToken     = 0;        // increment to apply exact calibrated (zeroCx, zeroCy, zeroFaceW, zeroYawDeg) + promote pending refTpl
    uint32_t pendingTplToken     = 0;        // bit 31 = 0: capture fresh frontal refTpl at Zone 0 (backing up current zero); bit 31 = 1: cancel & restore backup
    float    zeroCx              = 0.5f;
    float    zeroCy              = 0.5f;
    float    zeroFaceW           = 0.18f;
    float    zeroYawDeg          = 0.0f;
    char     preferredCamera[128]= {};       // "" = auto (real hardware UVC camera first), else exact/partial name
};

constexpr uint32_t kPendingTplCancelBit = 0x80000000u;

inline uint32_t nextPendingTplSnapshot (uint32_t cur) noexcept
{
    const uint32_t n = (cur & ~kPendingTplCancelBit) + 1u;
    return (n == 0u || (n & kPendingTplCancelBit) != 0u) ? 1u : n;
}

inline uint32_t cancelPendingTplValue (uint32_t cur) noexcept
{
    return cur != 0u ? (cur | kPendingTplCancelBit) : 0u;
}

// PoseBlock::zeroCalibrated
enum ZeroState : uint32_t
{
    kZeroNone       = 0,
    kZeroFits       = 1,
    kZeroInRoom     = 3,   // it fits, and the room in the picture shows that the webcam stands where it stood: the listener may sit
                           // anywhere, at the desk half a metre in front of the seat too
    kZeroOutOfReach = 2    // the face is far nearer or farther than at the zero: the webcam has been moved. The pose is then
                           // counted from where the face was found and must not steer the sound
};

struct PoseBlock
{
    uint64_t seq                 = 0;        // seqlock (even = valid, odd = writing)
    int64_t  heartbeatMs         = 0;        // tracker process liveness timestamp (epoch ms)
    int64_t  frameMs             = 0;        // timestamp of most recent camera frame (epoch ms)
    uint32_t trackerPid          = 0;
    uint32_t status              = kStatusOff;
    uint32_t frameWidth          = 0;
    uint32_t frameHeight         = 0;
    float    fps                 = 0.0f;
    float    meanLuma            = 0.0f;     // 0..255 raw room brightness diagnostic
    // Calibrated metric listener head pose relative to the sweet-spot zero point:
    //   xCm:    + = listener moved right (towards Right speaker), - = moved left
    //   zCm:    + = listener leaned forward (closer to speakers), - = leaned back
    //   yawDeg: + = listener turned head right, - = turned head left
    float    xCm                 = 0.0f;
    float    zCm                 = 0.0f;
    float    yawDeg              = 0.0f;
    float    confidence          = 0.0f;     // 0..1 tracking confidence; -1 = no picture at all (lens cover closed, no light)
    // Raw un-zeroed normalized coordinates (used for zero-point persistence & live measurement alignment)
    float    rawCx               = 0.5f;
    float    rawCy               = 0.5f;
    float    rawFaceW            = 0.18f;
    float    rawYawDeg           = 0.0f;
    // Normalized face bounding box in raw image coordinates [0..1] (x, y, w, h)
    float    faceBox[4]          = { 0.0f, 0.0f, 0.0f, 0.0f };
    uint32_t zeroCalibrated      = 0;        // kZeroNone, kZeroFits, kZeroInRoom or kZeroOutOfReach
    uint32_t appliedRecenterTok  = 0;
    char     activeCamera[128]   = {};
    uint32_t cameraCount         = 0;
    char     cameras[kMaxCameras][96] = {};
    float    cameraDistCm        = 0.0f;     // how far away the webcam is, told by the size of the face at the zero; 0: not known
};

// The camera runs but shows nothing: the lens cover is closed or there is no light at all
inline bool cameraSeesNothing (const PoseBlock& p) noexcept
{
    return p.status == kStatusSearchingFace && p.confidence < 0.0f;
}

struct PreviewBlock
{
    uint64_t seq                 = 0;        // seqlock
    int64_t  frameMs             = 0;
    uint16_t width               = 0;
    uint16_t height              = 0;
    uint32_t reserved            = 0;
    float    region[4]           = { 0.0f, 0.0f, 1.0f, 1.0f };   // which part of the camera's picture this is (x, y, w, h in 0..1)
    uint8_t  luma[kPreviewBytes] = {};       // width x height 8-bit grayscale (unmirrored raw sensor frame)
};

constexpr uint32_t kPrecisionMagic = 0x4C465052u;   // "LFPR"

// Trailing precision telemetry block placed AFTER PreviewBlock so ControlBlock (200 B),
// PoseBlock (1008 B), and kPreviewAt remain 100% ABI-compatible across hot-swapped builds.
struct PosePrecisionBlock
{
    uint64_t seq             = 0;        // seqlock (even = valid, odd = writing)
    uint32_t magic           = 0;        // kPrecisionMagic when populated by v1.0.2+ tracker
    uint32_t flags           = 0;        // bit 0: onFace lock; bit 1: lowerOccluded; bit 2: upperScaleRatio valid; bit 3: roomAtCx valid
    int64_t  captureEpochMs  = 0;        // exact post-UVC-arrival epoch timestamp (fixes pre-wait frameMs lag)
    float    vxCmPerSec      = 0.0f;     // 2-frame-confirmed gated lateral velocity (cm/s)
    float    vyawDegPerSec   = 0.0f;     // 2-frame-confirmed gated yaw velocity (deg/s)
    float    nodDeg          = 0.0f;     // 3D HeadFit pitch angle (+ = nodded down, deg)
    float    rollDeg         = 0.0f;     // 3D HeadFit roll angle (deg)
    float    picBoxRatio     = 1.0f;     // live fit.w / boxWPx ratio
    float    zeroPicBoxRatio = 1.0f;     // reference refSize.picture / refSize.box at zero
    float    upperScaleRatio = 1.0f;     // v1.13.0: rigid upper-face (v<-0.02) scale / full-face f.w (1.0 = rigid)
    float    lensTanHalfHfov2 = 0.0f;    // v1.13.0: live calibrated 2*tan(HFOV/2) (0 = default 1.498)
    float    lensRadialK1     = 0.0f;    // v1.13.0: live calibrated 1st-order radial distortion k1
    float    reserved[1]      = {};      // reserved[0] = roomAtCx (room-frame cx when RoomKeeper followed a turned webcam, gated by bit 3)
};
static_assert (sizeof (PosePrecisionBlock) == 64, "PosePrecisionBlock stays 64-byte aligned");

constexpr uint32_t kRoomVisionMagic = 0x4C465256u;   // "LFRV"

// Trailing room-vision & multi-listener telemetry block (v1.17.0):
// Placed AFTER PosePrecisionBlock so all prior offsets remain 100% ABI-compatible across hot-swaps.
// Carries an illumination-invariant 4x4 spatial gradient room fingerprint (zero raw pixels!) and
// sustained 2nd-listener presence detection.
struct RoomVisionBlock
{
    uint64_t seq         = 0;        // seqlock (even = valid, odd = writing)
    uint32_t magic       = 0;        // kRoomVisionMagic when populated
    uint32_t flags       = 0;        // bit 0: visFp valid; bit 1: sustained 2nd listener detected
    int64_t  updatedMs   = 0;
    uint32_t faceCount   = 0;        // sustained visible listener count (0, 1, 2+)
    uint32_t reserved    = 0;
    uint8_t  visFp[32]   = {};       // 16-cell (4x4) L2-normalized (|gx|, |gy|) room background descriptor
};
static_assert (sizeof (RoomVisionBlock) == 64, "RoomVisionBlock stays 64-byte aligned");

inline float visualFingerprintSimilarity (const uint8_t a[32], const uint8_t b[32]) noexcept
{
    double dot = 0.0, na = 0.0, nb = 0.0;
    for (int i = 0; i < 32; ++i)
    {
        const double va = (double) a[i], vb = (double) b[i];
        dot += va * vb; na += va * va; nb += vb * vb;
    }
    if (na < 1.0 || nb < 1.0) return 0.0f;
    return (float) std::clamp (dot / std::sqrt (na * nb), 0.0, 1.0);
}

// The preview comes last before optional extensions: it may grow without moving what the audio engine reads
struct SharedLayout
{
    uint32_t           magic   = kMagic;
    uint32_t           version = kVersion;
    ControlBlock       control;
    PoseBlock          pose;
    PreviewBlock       preview;
    PosePrecisionBlock precision;
    RoomVisionBlock    roomVision;
};

constexpr size_t kSharedMapBytes = 262144;
constexpr size_t kPreviewAt      = offsetof (SharedLayout, preview);
constexpr size_t kPrecisionAt    = offsetof (SharedLayout, precision);
constexpr size_t kRoomVisionAt   = offsetof (SharedLayout, roomVision);
static_assert (sizeof (SharedLayout) <= kSharedMapBytes, "HeadTrack SharedLayout fits in 256 KB");
static_assert (sizeof (ControlBlock) == 200 && sizeof (PoseBlock) == 1008, "a tracker and a plugin of two versions share this memory for a moment");

constexpr float kDefaultSpeakerHalfAngleDeg = 25.9f;
constexpr float kDefaultSpeakerDistCm       = 200.0f;

inline float clampSpeakerHalfAngle (float deg) noexcept
{
    return std::isfinite (deg) ? std::clamp (deg, 8.0f, 55.0f) : kDefaultSpeakerHalfAngleDeg;
}

// A distance that was measured before 2027-01-01 came without its weight: as much as one short way of 12 cm tells
inline float usualDistWeight (float distCm) noexcept { return std::abs (distCm - kDefaultSpeakerDistCm) > 0.05f ? 150.0f : 0.0f; }
inline float storedNumber (const std::string& text, float most) noexcept        // of a settings file: 0 when it is none
{
    const float v = (float) std::atof (text.c_str());
    return std::isfinite (v) ? std::clamp (v, 0.0f, most) : 0.0f;
}

inline float clampSpeakerDistCm (float cm) noexcept
{
    return std::isfinite (cm) ? std::clamp (cm, 45.0f, 500.0f) : kDefaultSpeakerDistCm;
}
inline float clampSpeakerDistWeight (float w) noexcept
{
    return std::isfinite (w) ? std::clamp (w, 0.0f, 1.0e4f) : 0.0f;
}
inline float clampSpeakerDistLagUs (float us) noexcept
{
    return std::isfinite (us) ? std::clamp (us, 0.0f, 950.0f) : 0.0f;
}

struct PersistedConfig
{
    bool        enabled             = false;
    bool        mirrorX             = false;
    float       cameraDistCm        = 90.0f;
    float       acousticScaleFactor = 1.0f;
    std::string preferredCamera;
    bool        hasZero             = false;
    float       zeroCx              = 0.5f;
    float       zeroCy              = 0.5f;
    float       zeroFaceW           = 0.18f;
    float       zeroYawDeg          = 0.0f;
    uint32_t    recenterToken       = 1;
    uint32_t    zeroFollowed        = 0;       // how often the tracker has moved the zero in the picture after a turned webcam
    float       speakerHalfAngleDeg = kDefaultSpeakerHalfAngleDeg;
    float       speakerDistCm       = kDefaultSpeakerDistCm;
    float       speakerDistWeight   = 0.0f;    // how much the measurements behind that distance have told (meas::PlacementInUse); 0 = none
    float       speakerDistLagUs    = 0.0f;    // the front's lag between the ears at that distance; 0 = not known
    bool        speakerGeometryManual = false;
    float       faceDepthScale      = 1.0f;    // personal 3D face-depth / ear-pivot scale [0.72..1.32], 1.0 = generic
    float       lensTanHalfHfov2    = 1.498f;  // v1.13.0: acoustically calibrated 2*tan(HFOV/2) [0.90..2.60]
    float       lensRadialK1        = 0.0f;    // v1.13.0: acoustically calibrated 1st-order radial distortion k1 [-0.25..+0.10]
    bool        lensAcousticCalibrated = false;// 37-1: true ONLY when calibrated from speed-of-sound acoustic measurement
};

// Standard 84-deg diagonal 16:9 webcam (Elgato Facecam MK.2 24mm equiv) -> ~73.7 deg horizontal FOV -> 2*tan(HFOV/2) = 1.498
constexpr float kDefaultTanHalfHfov2 = 1.498f;

inline float clampTanHalfHfov2 (float t) noexcept
{
    return std::isfinite (t) ? std::clamp (t, 0.90f, 2.60f) : kDefaultTanHalfHfov2;
}

inline float clampRadialK1 (float k1) noexcept
{
    return std::isfinite (k1) ? std::clamp (k1, -0.25f, 0.10f) : 0.0f;
}

// Removes 1st-order Brown-Conrady radial barrel/pincushion distortion from normalized (cx, cy, faceW).
// Strictly bounded inside the monotone invertible domain (ru <= 0.92/sqrt(-3*k1)) so barrel corners never fold.
// Bit-identical no-op (0 flops) when |radialK1| < 1e-5.
inline void undistortNormPose (float rawCx, float rawCy, float rawFaceW,
                               float tanHalfHfov2, float radialK1, float frameAspect,
                               float& outCx, float& outCy, float& outFaceW) noexcept
{
    if (std::abs (radialK1) < 1.0e-5f)
    {
        outCx = rawCx; outCy = rawCy; outFaceW = rawFaceW;
        return;
    }
    const float T   = clampTanHalfHfov2 (tanHalfHfov2);
    const float k1  = clampRadialK1 (radialK1);
    const float asp = std::clamp (frameAspect, 0.35f, 1.5f);
    const float xd  = (rawCx - 0.5f) * T;
    const float yd  = (rawCy - 0.5f) * T * asp;
    const float rd  = std::hypot (xd, yd);
    const float ruMax = (k1 < -1.0e-5f) ? (0.92f / std::sqrt (-3.0f * k1)) : 4.0f;
    const float rdMax = ruMax * (1.0f + k1 * ruMax * ruMax);
    const float rdEff = std::min (rd, rdMax);
    float ru = std::min (rdEff, ruMax);
    for (int it = 0; it < 4; ++it)
    {
        const float f  = ru * (1.0f + k1 * ru * ru) - rdEff;
        const float df = std::max (0.15f, 1.0f + 3.0f * k1 * ru * ru);
        ru = std::clamp (ru - f / df, 0.0f, ruMax);
    }
    const float scaleRad = rd > 1.0e-6f ? (ru / rd) : 1.0f;
    const float xu   = xd * scaleRad;
    const float yu   = yd * scaleRad;
    const float jacX = std::max (0.55f, 1.0f + k1 * (3.0f * xu * xu + yu * yu));
    outCx    = std::clamp (0.5f + xu / T, 0.02f, 0.98f);
    outCy    = std::clamp (0.5f + yu / (T * asp), 0.02f, 0.98f);
    outFaceW = std::clamp (rawFaceW / jacX, 0.02f, 0.90f);
}

// How far away the webcam is nobody has to type in: the size of the face at the zero tells it. The detector's box around an
// adult's face is this wide (one user at 75, 80 and 180 cm: 15.9, 16.9 and 16.1 cm). Faces differ by some 5 %, less than a
// guessed distance is wrong, and to the side the error of the lens drops out: there the face itself is the ruler.
constexpr float kFaceBoxCm = 16.4f;
constexpr float kNearestCm = 30.0f, kFarthestCm = 450.0f;                      // where a webcam may stand
inline float asDistanceCm (float cm) noexcept { return std::clamp (cm, kNearestCm, kFarthestCm); }
inline float distanceByFaceCm (float faceW, float tanHalfHfov2 = kDefaultTanHalfHfov2) noexcept
{
    return asDistanceCm (kFaceBoxCm / (clampTanHalfHfov2 (tanHalfHfov2) * std::max (0.02f, faceW)));
}

// Unified calibrated camera distance helper applying radial undistortion before computing kFaceBoxCm / (T * uFaceW)
inline float calibratedDistanceCm (float cx, float cy, float faceW,
                                   float tanHalfHfov2 = kDefaultTanHalfHfov2,
                                   float radialK1 = 0.0f,
                                   float frameAspect = 9.0f / 16.0f) noexcept
{
    float uCx = cx, uCy = cy, uW = faceW;
    if (std::abs (radialK1) >= 1.0e-5f)
        undistortNormPose (cx, cy, faceW, tanHalfHfov2, radialK1, frameAspect, uCx, uCy, uW);
    return distanceByFaceCm (uW, tanHalfHfov2);
}

// Forward Brown-Conrady radial distortion for normalized (uCx, uCy, uFaceW) — exact inverse of undistortNormPose
inline void distortNormPose (float uCx, float uCy, float uFaceW,
                             float tanHalfHfov2, float radialK1, float frameAspect,
                             float& outCx, float& outCy, float& outFaceW) noexcept
{
    if (std::abs (radialK1) < 1.0e-5f)
    {
        outCx    = std::clamp (uCx, 0.05f, 0.95f);
        outCy    = std::clamp (uCy, 0.05f, 0.95f);
        outFaceW = std::clamp (uFaceW, 0.02f, 0.85f);
        return;
    }
    const float T     = clampTanHalfHfov2 (tanHalfHfov2);
    const float k1    = clampRadialK1 (radialK1);
    const float asp   = std::clamp (frameAspect, 0.35f, 1.5f);
    const float xu    = (uCx - 0.5f) * T;
    const float yu    = (uCy - 0.5f) * T * asp;
    const float ru    = std::hypot (xu, yu);
    const float ruMax = (k1 < -1.0e-5f) ? (0.92f / std::sqrt (-3.0f * k1)) : 4.0f;
    const float r     = std::min (ru, ruMax);
    const float mul   = 1.0f + k1 * r * r;
    const float xd    = xu * mul;
    const float yd    = yu * mul;
    const float jacX  = std::max (0.55f, 1.0f + k1 * (3.0f * xu * xu + yu * yu));
    outCx    = std::clamp (0.5f + xd / T, 0.05f, 0.95f);
    outCy    = std::clamp (0.5f + yd / (T * asp), 0.05f, 0.95f);
    outFaceW = std::clamp (uFaceW * jacX, 0.02f, 0.85f);
}

// Forward Brown-Conrady radial distortion for normalized horizontal coordinate uCx at uCy (exact inverse of undistortNormPose)
inline float distortNormX (float uCx, float uCy, float tanHalfHfov2, float radialK1, float frameAspect = 9.0f / 16.0f) noexcept
{
    float ox = uCx, oy = uCy, ow = 0.18f;
    distortNormPose (uCx, uCy, ow, tanHalfHfov2, radialK1, frameAspect, ox, oy, ow);
    return ox;
}

inline float webcamDistanceCm (const PoseBlock& pose, const ControlBlock& ctrl) noexcept
{
    return asDistanceCm (pose.cameraDistCm >= kNearestCm && pose.cameraDistCm <= kFarthestCm ? pose.cameraDistCm : ctrl.cameraDistCm);
}

constexpr float kFarthestPoseCm = 90.0f;      // forwards or backwards. A desk may stand 60 cm in front of the seat

// Converts raw normalized face state -> calibrated metric listener pose (xCm, zCm, yawDeg)
inline void computeMetricPose (float rawCx, float rawFaceW, float rawYawSensorDeg,
                               const PersistedConfig& zeroCfg, bool mirrorX,
                               float cameraDistCm, float acousticScale,
                               float& outXCm, float& outZCm, float& outYawDeg,
                               float rawCy = 0.5f, float frameAspect = 9.0f / 16.0f) noexcept
{
    const float T     = clampTanHalfHfov2 (zeroCfg.lensTanHalfHfov2);
    const float k1    = clampRadialK1 (zeroCfg.lensRadialK1);
    const float z0    = asDistanceCm (cameraDistCm);
    float refCx = zeroCfg.hasZero ? zeroCfg.zeroCx : 0.5f;
    float refCy = zeroCfg.hasZero ? zeroCfg.zeroCy : 0.5f;
    float refW  = zeroCfg.hasZero ? std::max (0.02f, zeroCfg.zeroFaceW) : std::max (0.02f, rawFaceW);
    const float refYaw= zeroCfg.hasZero ? zeroCfg.zeroYawDeg : 0.0f;
    float curCx = rawCx, curCy = rawCy, curW = std::max (0.02f, rawFaceW);
    if (std::abs (k1) >= 1.0e-5f)
    {
        undistortNormPose (refCx, refCy, refW, T, k1, frameAspect, refCx, refCy, refW);
        undistortNormPose (curCx, curCy, curW, T, k1, frameAspect, curCx, curCy, curW);
    }

    const float zCur  = std::clamp (z0 * (refW / std::max (0.02f, curW)), 25.0f, std::max (320.0f, z0 + 140.0f));
    // The scale tells how much larger this listener's face is than most: lateral x uses the full acoustic scale, while
    // monocular depth z caps upward amplification at 1.10x so a stale/high scale never magnifies depth noise into the desk zone.
    const float scale  = std::clamp (acousticScale, 0.35f, 2.8f);
    const float zScale = std::clamp (scale, 0.75f, 1.10f);
    outZCm = std::clamp ((z0 - zCur) * zScale, -kFarthestPoseCm, kFarthestPoseCm);   // + = leaned forward toward speakers

    // Raw unmirrored UVC sensor facing listener: listener moving RIGHT (+x) moves face LEFT in raw sensor (rawCx < refCx)
    const float sign  = mirrorX ? 1.0f : -1.0f;
    // The place beside the camera's axis now less that at the zero point: straight forward from a zero beside the middle of the
    // picture is not a step to the side
    outXCm   = std::clamp (sign * T * ((curCx - 0.5f) * zCur - (refCx - 0.5f) * z0) * scale, -65.0f, 65.0f);
    // estimateYawRawSensorDeg already returns + when nose moves left in raw sensor (listener turned RIGHT);
    // if camera pre-mirrors its UVC stream (mirrorX == true), invert yaw sign accordingly.
    outYawDeg = std::clamp ((mirrorX ? -1.0f : 1.0f) * (rawYawSensorDeg - refYaw), -45.0f, 45.0f);
}

// How much closer to the camera a face of this width is than one of refFaceW (cm, not limited). A face that turns up beyond
// kOutOfReachCm means that the webcam has been moved, or that the listener sits somewhere else altogether. One that was
// followed there from the seat has only leaned forward (ZeroReach in the tracker).
constexpr float kOutOfReachCm = 45.0f;
inline float closerThanCm (float faceW, float refFaceW, float cameraDistCm) noexcept
{
    const float z0 = asDistanceCm (cameraDistCm);
    return z0 - z0 * std::max (0.02f, refFaceW) / std::max (0.02f, faceW);
}

// The part of a depth reading worth following. Two metres away a face-width change of 6-8 % during a slight nod or turn
// reads as +8..+12 cm forward; letting that yank PoseBlend onto the Lean-Fwd filter collapses Front separation from 15.6 to
// 8.1 dB (measured 2026-12-25). A 4th-order super-Gaussian gate scaled by camera distance (~14 cm at 176 cm, ~5.6 cm at 70 cm)
// whose deadband widens with room-frame yaw suppresses small/yaw-induced depth noise near the seat while passing genuine
// forward leans and desk distances (+28..41 cm) even while turning the head at the desk.
inline float trustedDepthCm (float zCm, float cameraDistCm, float roomYawDeg = 0.0f) noexcept
{
    const float exYaw = std::max (0.0f, std::abs (roomYawDeg) - 3.0f);
    const float doubt = 0.08f * asDistanceCm (cameraDistCm) + 0.55f * exYaw;
    const float u     = zCm / std::max (1.0f, doubt);
    const float u2    = u * u;
    return zCm * (1.0f - std::exp (-0.5f * u2 * u2));
}

// 3-ruler concordance depth gate: distinguishes genuine rolling-chair / forward-lean shifts
// (where 3D HeadFit width, rigid upper-face skull width, and multi-scale FaceDetector box width scale together)
// from monocular lighting / shadow / talking / hand-on-chin / nod drift.
// When upperFullRatio <= 0.5 (legacy callers or pre-v1.13 trackers), behaves bit-identically to the 2-ruler gate.
inline float trustedDepthConcordantCm (float zCm, float cameraDistCm, float roomYawDeg,
                                       float nodDeg, float picBoxRatio, float zeroPicBoxRatio,
                                       bool has3dTemplateLock,
                                       float upperFullRatio = 0.0f, bool lowerOccluded = false) noexcept
{
    if (! has3dTemplateLock || picBoxRatio <= 0.2f || zeroPicBoxRatio <= 0.2f)
        return trustedDepthCm (zCm, cameraDistCm, roomYawDeg);

    const float pbErr    = std::abs (picBoxRatio - zeroPicBoxRatio) / std::max (0.25f, zeroPicBoxRatio);
    const float exYaw    = std::max (0.0f, std::abs (roomYawDeg) - 3.0f);
    const float exNod    = std::max (0.0f, std::abs (nodDeg) - 4.0f);
    const bool  hasUpper = (upperFullRatio > 0.5f && upperFullRatio < 1.5f);
    const float poseOk   = std::exp (-(exYaw * exYaw + exNod * exNod) / 36.0f);
    const float pbAgree  = std::max (0.0f, 1.0f - pbErr / 0.035f);
    float agree    = pbAgree * poseOk;
    float disagree = std::clamp ((pbErr - 0.045f) / 0.055f, 0.0f, 1.5f);
    float gain     = 0.048f;
    if (hasUpper)
    {
        const float ufErr   = std::abs (upperFullRatio - 1.0f);
        const float ufAgree = lowerOccluded ? 0.0f
                                            : std::max (0.0f, 1.0f - std::max (0.0f, ufErr - 0.012f) / 0.025f);
        agree    *= ufAgree;
        disagree += std::clamp ((ufErr - 0.025f) / 0.035f, 0.0f, 1.5f) + (lowerOccluded ? 0.85f : 0.0f);
        gain      = 0.056f;
    }
    const float baseFrac = 0.080f - gain * agree + 0.045f * disagree;
    const float doubt    = baseFrac * asDistanceCm (cameraDistCm) + 0.55f * exYaw + 0.40f * exNod;
    const float u        = zCm / std::max (1.0f, doubt);
    const float u2       = u * u;
    return zCm * (1.0f - std::exp (-0.5f * u2 * u2));
}

// Removes false lateral parallax dx caused by untrusted monocular face-width jitter (rawZCm != trustedZCm)
// whenever the face sits off the horizontal optical axis (rawCx != 0.5), while preserving exact pinhole
// parallax rejection on genuine desk leans (where trustedZCm == rawZCm -> dzCur == 0).
inline float trustedLateralCm (float rawXCm, float rawZCm, float trustedZCm,
                               float rawCx, bool mirrorX, float acousticScale,
                               float tanHalfHfov2 = kDefaultTanHalfHfov2) noexcept
{
    const float scale  = std::clamp (acousticScale, 0.35f, 2.8f);
    const float zScale = std::clamp (scale, 0.75f, 1.10f);
    const float dzCur  = (rawZCm - trustedZCm) / zScale;   // zCurTrusted - zCurRaw
    const float sign   = mirrorX ? 1.0f : -1.0f;
    return std::clamp (rawXCm + sign * clampTanHalfHfov2 (tanHalfHfov2) * (rawCx - 0.5f) * dzCur * scale, -65.0f, 65.0f);
}

// Height of the head against the zero, + = higher (cm). Uses the exact optical-axis (0.5) pinhole difference
// matching outXCm so purely horizontal forward/back movement from an off-axis zero produces 0.0 cm false height.
inline float computeHeightCmAtDepth (float rawCy, float zCur, float zeroCy, float z0,
                                     float acousticScale, float frameAspect = 9.0f / 16.0f,
                                     float tanHalfHfov2 = kDefaultTanHalfHfov2) noexcept
{
    const float z0Clamped   = asDistanceCm (z0);
    const float zCurClamped = std::clamp (zCur, 25.0f, std::max (320.0f, z0Clamped + 140.0f));
    const float scale       = std::clamp (acousticScale, 0.35f, 2.8f);
    return std::clamp (((0.5f - rawCy) * zCurClamped - (0.5f - zeroCy) * z0Clamped)
                       * clampTanHalfHfov2 (tanHalfHfov2) * frameAspect * scale,
                       -40.0f, 40.0f);
}

inline float computeHeightCm (float rawCy, float rawFaceW, float zeroCy, float zeroFaceW, float cameraDistCm,
                              float acousticScale, float frameAspect = 9.0f / 16.0f,
                              float tanHalfHfov2 = kDefaultTanHalfHfov2) noexcept
{
    const float z0   = asDistanceCm (cameraDistCm);
    const float zCur = std::clamp (z0 * (std::max (0.02f, zeroFaceW) / std::max (0.02f, rawFaceW)),
                                   25.0f, std::max (320.0f, z0 + 140.0f));
    return computeHeightCmAtDepth (rawCy, zCur, zeroCy, z0, acousticScale, frameAspect, tanHalfHfov2);
}

// Which edge of the camera picture touches the face box (x, y, w, h in 0..1): -1 = the upper, +1 = the lower, 0 = neither.
// A face cut off there is lost as soon as the listener comes closer; the cure is to tilt the camera, not to sit differently.
inline int faceCutAt (const float (&box)[4]) noexcept
{
    if (box[2] < 0.02f || box[3] < 0.02f)
        return 0;
    return box[1] < 0.015f ? -1 : (box[1] + box[3] > 0.985f ? 1 : 0);
}

#ifdef _WIN32
inline std::wstring toWide (const std::string& utf8)
{
    if (utf8.empty()) return {};
    const int n = MultiByteToWideChar (CP_UTF8, 0, utf8.c_str(), -1, nullptr, 0);
    std::wstring w ((size_t) std::max (0, n - 1), L'\0');
    if (n > 1) MultiByteToWideChar (CP_UTF8, 0, utf8.c_str(), -1, w.data(), n);
    return w;
}

inline std::string toUtf8 (const std::wstring& w)
{
    if (w.empty()) return {};
    const int n = WideCharToMultiByte (CP_UTF8, 0, w.c_str(), -1, nullptr, 0, nullptr, nullptr);
    std::string s ((size_t) std::max (0, n - 1), '\0');
    if (n > 1) WideCharToMultiByte (CP_UTF8, 0, w.c_str(), -1, s.data(), n, nullptr, nullptr);
    return s;
}

inline int64_t nowEpochMs() noexcept
{
    FILETIME ft {};
    GetSystemTimeAsFileTime (&ft);
    ULARGE_INTEGER u {};
    u.LowPart  = ft.dwLowDateTime;
    u.HighPart = ft.dwHighDateTime;
    // Windows FILETIME (100-ns intervals since 1601-01-01) -> Unix epoch ms (1970-01-01)
    return (int64_t) ((u.QuadPart - 116444736000000000ULL) / 10000ULL);
}

inline std::string defaultSignalFolderUtf8()
{
    char buf[2048] = {};
    for (const char* envKey : { "LUCIDFIELD_SIGNAL_DIR", "CLEARXTC_SIGNAL_DIR" })
    {
        DWORD n = GetEnvironmentVariableA (envKey, buf, (DWORD) sizeof (buf));
        if (n > 0 && n < sizeof (buf))
            return std::string (buf, n);
    }
    for (const char* envKey : { "LUCIDFIELD_MYEARS_FILE", "CLEARXTC_MYEARS_FILE" })
    {
        DWORD n = GetEnvironmentVariableA (envKey, buf, (DWORD) sizeof (buf));
        if (n > 0 && n < sizeof (buf))
            return std::filesystem::u8path (std::string (buf, n)).parent_path().u8string();
    }

    PWSTR progData = nullptr;
    if (SUCCEEDED (SHGetKnownFolderPath (FOLDERID_ProgramData, 0, nullptr, &progData)) && progData != nullptr)
    {
        std::wstring dir = std::wstring (progData) + L"\\LucidField";
        CoTaskMemFree (progData);
        return toUtf8 (dir);
    }
    return "C:\\ProgramData\\LucidField";
}
#else
inline int64_t nowEpochMs() noexcept { return 0; }
inline std::string defaultSignalFolderUtf8() { return "/tmp/LucidField"; }
#endif

// The tracker gets pictures from a camera. Otherwise (unplugged, in use elsewhere, tracker gone) the last one is not to be shown
inline bool cameraDelivers (const PoseBlock& p) noexcept
{
    return (p.status == kStatusTracking || p.status == kStatusSearchingFace) && nowEpochMs() - p.heartbeatMs < 2000;
}

inline std::string sharedMapFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-headtrack-v1.bin").u8string();
}

inline std::string findActiveEarsFileUtf8 (const std::string& sigFolder = defaultSignalFolderUtf8())
{
   #ifdef _WIN32
    char envBuf[2048] = {};
    for (const char* key : { "LUCIDFIELD_MYEARS_FILE", "CLEARXTC_MYEARS_FILE" })
    {
        const DWORD n = GetEnvironmentVariableA (key, envBuf, (DWORD) sizeof (envBuf));
        if (n > 0 && n < sizeof (envBuf))
            return std::string (envBuf, n);
    }
    auto pickInDir = [] (const std::filesystem::path& dir) -> std::string
    {
        std::error_code ec;
        const auto primary = dir / "LucidField-my-ears.xtch";
        if (std::filesystem::is_regular_file (primary, ec) && ! ec) return primary.u8string();
        const auto legacy = dir / "ClearXTC-my-ears.xtch";
        if (std::filesystem::is_regular_file (legacy, ec) && ! ec) return legacy.u8string();
        return primary.u8string();
    };
    HKEY hk = nullptr;
    if (RegOpenKeyExW (HKEY_LOCAL_MACHINE, L"SOFTWARE\\EqualizerAPO", 0, KEY_READ, &hk) == ERROR_SUCCESS)
    {
        wchar_t val[2048] = {};
        DWORD sz = sizeof (val), type = 0;
        const bool ok = (RegQueryValueExW (hk, L"ConfigPath", nullptr, &type, reinterpret_cast<LPBYTE> (val), &sz) == ERROR_SUCCESS
                         && (type == REG_SZ || type == REG_EXPAND_SZ));
        RegCloseKey (hk);
        if (ok && val[0] != L'\0')
        {
            std::error_code ec;
            const std::filesystem::path p (val);
            if (std::filesystem::is_directory (p, ec) && ! ec)
                return pickInDir (p);
        }
    }
    PWSTR localApp = nullptr;
    if (SUCCEEDED (SHGetKnownFolderPath (FOLDERID_LocalAppData, 0, nullptr, &localApp)) && localApp != nullptr)
    {
        const auto eqXtDir = std::filesystem::path (localApp) / L"EqualizerAPO-XT" / L"config";
        CoTaskMemFree (localApp);
        std::error_code ec;
        if (std::filesystem::is_regular_file (eqXtDir / L"config.txt", ec) && ! ec)
            return pickInDir (eqXtDir);
    }
    return pickInDir (std::filesystem::u8path (sigFolder) / "ears");
   #else
    return (std::filesystem::u8path (sigFolder) / "ears" / "LucidField-my-ears.xtch").u8string();
   #endif
}

inline std::string configFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-headtrack.cfg").u8string();
}

inline std::string candidateAbFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-candidate-ab.txt").u8string();
}

inline std::string measurePoseSessionFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-measure-poses.txt").u8string();
}

inline std::string measurePoseHistoryFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-measure-history.txt").u8string();
}

inline std::string liveVerifyHistoryFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-live-verify-history.txt").u8string();
}

inline std::string refTemplateFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-reftpl.bin").u8string();
}

inline std::string pendingRefTemplateFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-pending-reftpl.bin").u8string();
}

// The face the zero picture was taken from. Follows the picture in its file, where older versions do not look.
struct RefFaceSize
{
    float shape   = 0.0f;   // height to width of the detector's box, 0: not known (an older file)
    // What each of the tracker's three rulers read at the zero, in face widths
    float edges   = 0.0f;   // from one outer edge of the head to the other, 0: not seen
    float picture = 1.0f;   // the zero picture laid onto the face
    float box     = 1.0f;   // the detector's box
    float front   = kFrontNotRead;   // how far the listener was turned from the webcam at the zero (rad)
    float depthScale = 1.0f;         // personal 3D face depth / ear-pivot scale [0.72..1.32] (v1.13.0+)
    static constexpr float kFrontNotRead = 9.0f;
    bool  frontRead() const noexcept { return std::abs (front) < 1.0f; }
};

// The width of a face is counted by the detector's box, which also tells the distance. In versions before 2026-12-25 each zero
// took over the ruler of the one before, and that crept away from the box (15 % within a day): a zero of theirs is recounted.
inline bool countByTheBox (float& faceW, RefFaceSize& size) noexcept
{
    const float by = std::clamp (size.box, 0.5f, 2.0f);
    if (std::abs (by - 1.0f) < 1.0e-3f)
        return false;
    faceW         = std::clamp (faceW * by, 0.02f, 0.85f);
    size.edges   /= by;
    size.picture /= by;
    size.box      = 1.0f;
    return true;
}

inline bool writeBytesResilient (const std::filesystem::path& target, const void* data, size_t size, bool toDisk = false);     // below
inline bool readTextFileResilient (const std::filesystem::path& path, std::string& outText);

// Persistent frontal reference template (48x36 normalized luma floats) so zeroYawDeg stays exact across reboots & reconnects
inline bool saveRefTemplateFile (const float* tpl, size_t count, const std::string& filePathUtf8, const RefFaceSize& size)
{
    if (tpl == nullptr || count == 0 || filePathUtf8.empty()) return false;
    const uint32_t head[2] = { 0x5254504Cu, (uint32_t) count };        // "RTPL"
    const float    tail[6] = { size.shape, size.edges, size.picture, size.box, size.front, std::clamp (size.depthScale, 0.72f, 1.32f) };
    std::string bytes;
    bytes.reserve (sizeof (head) + count * sizeof (float) + sizeof (tail));
    bytes.append ((const char*) head, sizeof (head));
    bytes.append ((const char*) tpl, count * sizeof (float));
    bytes.append ((const char*) tail, sizeof (tail));
    return writeBytesResilient (std::filesystem::u8path (filePathUtf8), bytes.data(), bytes.size());
}

inline bool loadRefTemplateFile (float* outTpl, size_t expectedCount, const std::string& filePathUtf8,
                                 RefFaceSize* outSize = nullptr, bool* outHealed = nullptr)
{
    if (outHealed != nullptr) *outHealed = false;
    if (outTpl == nullptr || expectedCount == 0 || filePathUtf8.empty()) return false;
    std::string bytes;
    if (! readTextFileResilient (std::filesystem::u8path (filePathUtf8), bytes))
        return false;
    size_t at = 0;
    auto take = [&] (void* to, size_t n) { if (bytes.size() - at < n) return false; std::memcpy (to, bytes.data() + at, n); at += n; return true; };
    uint32_t magic = 0, n = 0;
    if (! take (&magic, 4) || ! take (&n, 4) || magic != 0x5254504Cu || n != (uint32_t) expectedCount)
        return false;
    std::vector<float> picture (expectedCount);
    if (! take (picture.data(), expectedCount * sizeof (float))
        || ! std::all_of (picture.begin(), picture.end(), [] (float v) { return std::isfinite (v); }))
        return false;
    RefFaceSize size;
    if (! take (&size.shape, 4) || ! (size.shape > 0.3f && size.shape < 3.0f))
        size = {};
    else
    {
        if (! take (&size.edges, 4) || ! (size.edges > 0.4f && size.edges < 2.0f))
            size.edges = 0.0f;
        for (float* v : { &size.picture, &size.box })
            if (! take (v, 4) || ! (*v > 0.7f && *v < 1.4f))
                *v = 1.0f;
        if (! take (&size.front, 4) || ! size.frontRead())
            size.front = RefFaceSize::kFrontNotRead;                    // not in the files of versions before 2026-12-25 03:00
        float rawDepthScale = 1.0f;
        if (! take (&rawDepthScale, 4) || ! (rawDepthScale >= 0.70f && rawDepthScale <= 1.35f))
            size.depthScale = 1.0f;                                     // not in files before v1.13.0
        else if (rawDepthScale <= 0.725f)
        {
            // 39-1: Auto-heal legacy floor-slammed 0.72 faceDepthScale inside reftpl.bin too
            size.depthScale = 1.0f;
            if (outHealed != nullptr) *outHealed = true;
        }
        else
            size.depthScale = rawDepthScale;
    }
    std::copy (picture.begin(), picture.end(), outTpl);                 // only now: a broken file leaves the caller's picture alone
    if (outSize != nullptr)
        *outSize = size;
    return true;
}

// Per-zone optical pose & sample-accurate sweep timing captured during unified head-tracking + ear measurement.
// Saved during BOTH standalone recorder playback ([측정음 재생]) and USB live capture so standalone WAV analysis
// gets exact variable sweep timestamps, mirror polarity auto-check, speed-of-sound scale calibration, and XTPM anchors.
struct RecordedZonePose
{
    int    zoneIndex    = 0;
    double actualStartL = 0.0;
    double actualStartR = 0.0;
    bool   camValid     = false;
    float  meanXCm      = 0.0f;
    float  meanZCm      = 0.0f;
    float  meanYawDeg   = 0.0f;
    float  stdXCm       = 0.0f;
    float  stdYawDeg    = 0.0f;
    float  rawCx        = 0.5f;
    float  rawCy        = 0.5f;
    float  rawFaceW     = 0.18f;
    float  rawYawDeg    = 0.0f;
    int    samples      = 0;
};

struct MeasurePoseSession
{
    int64_t createdEpochMs   = 0;
    int     protocol         = 1;     // xtc::meas::Protocol (tracking7=1, quickFront2=2)
    bool    webcamDriven     = false; // true if pose-locked auto-trigger timing was used
    bool    webcamUsed       = false; // true if webcam tracked during sweeps
    bool    mirrorXAtCapture = false;
    float   camDistAtCapture = 90.0f;
    float   scaleAtCapture   = 1.0f;
    float   faceDepthScaleAtCapture = 1.0f;
    float   lensTanHalfHfov2AtCapture = kDefaultTanHalfHfov2;
    float   lensRadialK1AtCapture     = 0.0f;
    float   frameAspectAtCapture      = 9.0f / 16.0f;
    double  sweepSec         = 2.4;
    double  gapLRSec         = 1.15;
    double  heardAfterSec    = -1.0;  // the recording has its sweeps so much later than they were played. < 0: not known
    std::vector<RecordedZonePose> zones;
};

inline bool saveMeasurePoseSession (const MeasurePoseSession& s, const std::string& filePathUtf8)
{
    std::error_code ec;
    const auto target = std::filesystem::u8path (filePathUtf8);
    if (target.has_parent_path())
        std::filesystem::create_directories (target.parent_path(), ec);
    const auto tmp = std::filesystem::u8path (filePathUtf8 + "." + std::to_string ((unsigned) nowEpochMs()) + ".tmp");
    {
        std::ofstream o (tmp, std::ios::binary | std::ios::trunc);
        if (! o) return false;
        o << "version=1\n"
          << "created_ms=" << s.createdEpochMs << "\n"
          << "protocol=" << s.protocol << "\n"
          << "webcam_driven=" << (s.webcamDriven ? 1 : 0) << "\n"
          << "webcam_used=" << (s.webcamUsed ? 1 : 0) << "\n"
          << "mirror_x=" << (s.mirrorXAtCapture ? 1 : 0) << "\n"
          << "cam_dist_cm=" << s.camDistAtCapture << "\n"
          << "scale=" << s.scaleAtCapture << "\n"
          << "face_depth_scale=" << std::clamp (s.faceDepthScaleAtCapture, 0.72f, 1.32f) << "\n"
          << "lens_tan_hfov2=" << clampTanHalfHfov2 (s.lensTanHalfHfov2AtCapture) << "\n"
          << "lens_k1=" << clampRadialK1 (s.lensRadialK1AtCapture) << "\n"
          << "frame_aspect=" << std::clamp (s.frameAspectAtCapture, 0.35f, 1.5f) << "\n"
          << "sweep_sec=" << s.sweepSec << "\n"
          << "gap_lr_sec=" << s.gapLRSec << "\n"
          << "heard_after_sec=" << s.heardAfterSec << "\n"
          << "zone_count=" << s.zones.size() << "\n";
        for (const auto& z : s.zones)
        {
            char line[512];
            std::snprintf (line, sizeof (line),
                           "zone=%d %.6f %.6f %d %.4f %.4f %.4f %.4f %.4f %.5f %.5f %.5f %.4f %d\n",
                           z.zoneIndex, z.actualStartL, z.actualStartR, z.camValid ? 1 : 0,
                           z.meanXCm, z.meanZCm, z.meanYawDeg, z.stdXCm, z.stdYawDeg,
                           z.rawCx, z.rawCy, z.rawFaceW, z.rawYawDeg, z.samples);
            o << line;
        }
    }
   #ifdef _WIN32
    if (MoveFileExW (tmp.wstring().c_str(), target.wstring().c_str(), MOVEFILE_REPLACE_EXISTING))
        return true;
    DeleteFileW (tmp.wstring().c_str());
    return false;
   #else
    std::filesystem::rename (tmp, target, ec);
    return ! ec;
   #endif
}

inline bool loadMeasurePoseSession (const std::string& filePathUtf8, MeasurePoseSession& out)
{
    out = MeasurePoseSession {};
    std::ifstream in (std::filesystem::u8path (filePathUtf8));
    if (! in) return false;
    std::string line;
    int version = 0;
    while (std::getline (in, line))
    {
        if (! line.empty() && line.back() == '\r') line.pop_back();
        const auto eq = line.find ('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr (0, eq);
        const std::string v = line.substr (eq + 1);
        if      (k == "version")       version              = std::atoi (v.c_str());
        else if (k == "created_ms")    out.createdEpochMs   = std::strtoll (v.c_str(), nullptr, 10);
        else if (k == "protocol")      out.protocol         = std::atoi (v.c_str());
        else if (k == "webcam_driven") out.webcamDriven     = (v == "1");
        else if (k == "webcam_used")   out.webcamUsed       = (v == "1");
        else if (k == "mirror_x")      out.mirrorXAtCapture = (v == "1");
        else if (k == "cam_dist_cm")   out.camDistAtCapture = asDistanceCm ((float) std::atof (v.c_str()));
        else if (k == "scale")         out.scaleAtCapture   = std::clamp ((float) std::atof (v.c_str()), 0.35f, 2.8f);
        else if (k == "face_depth_scale") out.faceDepthScaleAtCapture = std::clamp ((float) std::atof (v.c_str()), 0.72f, 1.32f);
        else if (k == "lens_tan_hfov2")   out.lensTanHalfHfov2AtCapture = clampTanHalfHfov2 ((float) std::atof (v.c_str()));
        else if (k == "lens_k1")          out.lensRadialK1AtCapture     = clampRadialK1 ((float) std::atof (v.c_str()));
        else if (k == "frame_aspect")     out.frameAspectAtCapture      = std::clamp ((float) std::atof (v.c_str()), 0.35f, 1.5f);
        else if (k == "sweep_sec")     out.sweepSec         = std::clamp (std::atof (v.c_str()), 0.5, 10.0);
        else if (k == "gap_lr_sec")    out.gapLRSec         = std::clamp (std::atof (v.c_str()), 0.2, 5.0);
        else if (k == "heard_after_sec") out.heardAfterSec  = std::clamp (std::atof (v.c_str()), -1.0, 60.0);
        else if (k == "zone")
        {
            RecordedZonePose z {};
            int validInt = 0;
            std::istringstream iss (v);
            if (iss >> z.zoneIndex >> z.actualStartL >> z.actualStartR >> validInt
                    >> z.meanXCm >> z.meanZCm >> z.meanYawDeg >> z.stdXCm >> z.stdYawDeg
                    >> z.rawCx >> z.rawCy >> z.rawFaceW >> z.rawYawDeg >> z.samples)
            {
                z.camValid = (validInt != 0);
                out.zones.push_back (z);
            }
        }
    }
    return version == 1 && ! out.zones.empty();
}

// Ring history of up to 10 recent measurement pose sessions (prevents multi-recording batch overwrite on Zoom H1)
inline bool appendMeasurePoseHistory (const MeasurePoseSession& s, const std::string& historyPathUtf8, size_t maxEntries = 10)
{
    std::vector<MeasurePoseSession> all;
    {
        std::ifstream in (std::filesystem::u8path (historyPathUtf8));
        if (in)
        {
            std::string block, line;
            auto flushBlock = [&]
            {
                if (block.empty()) return;
                std::istringstream ss (block);
                MeasurePoseSession cur;
                int ver = 0;
                std::string l;
                while (std::getline (ss, l))
                {
                    if (! l.empty() && l.back() == '\r') l.pop_back();
                    const auto eq = l.find ('=');
                    if (eq == std::string::npos) continue;
                    const std::string k = l.substr (0, eq), v = l.substr (eq + 1);
                    if      (k == "version")       ver                  = std::atoi (v.c_str());
                    else if (k == "created_ms")    cur.createdEpochMs   = std::strtoll (v.c_str(), nullptr, 10);
                    else if (k == "protocol")      cur.protocol         = std::atoi (v.c_str());
                    else if (k == "webcam_driven") cur.webcamDriven     = (v == "1");
                    else if (k == "webcam_used")   cur.webcamUsed       = (v == "1");
                    else if (k == "mirror_x")      cur.mirrorXAtCapture = (v == "1");
                    else if (k == "cam_dist_cm")   cur.camDistAtCapture = asDistanceCm ((float) std::atof (v.c_str()));
                    else if (k == "scale")         cur.scaleAtCapture   = std::clamp ((float) std::atof (v.c_str()), 0.35f, 2.8f);
                    else if (k == "face_depth_scale") cur.faceDepthScaleAtCapture = std::clamp ((float) std::atof (v.c_str()), 0.72f, 1.32f);
                    else if (k == "lens_tan_hfov2")   cur.lensTanHalfHfov2AtCapture = clampTanHalfHfov2 ((float) std::atof (v.c_str()));
                    else if (k == "lens_k1")          cur.lensRadialK1AtCapture     = clampRadialK1 ((float) std::atof (v.c_str()));
                    else if (k == "frame_aspect")     cur.frameAspectAtCapture      = std::clamp ((float) std::atof (v.c_str()), 0.35f, 1.5f);
                    else if (k == "sweep_sec")     cur.sweepSec         = std::clamp (std::atof (v.c_str()), 0.5, 10.0);
                    else if (k == "gap_lr_sec")    cur.gapLRSec         = std::clamp (std::atof (v.c_str()), 0.2, 5.0);
                    else if (k == "heard_after_sec") cur.heardAfterSec  = std::clamp (std::atof (v.c_str()), -1.0, 60.0);
                    else if (k == "zone")
                    {
                        RecordedZonePose z {};
                        int validInt = 0;
                        std::istringstream iss (v);
                        if (iss >> z.zoneIndex >> z.actualStartL >> z.actualStartR >> validInt
                                >> z.meanXCm >> z.meanZCm >> z.meanYawDeg >> z.stdXCm >> z.stdYawDeg
                                >> z.rawCx >> z.rawCy >> z.rawFaceW >> z.rawYawDeg >> z.samples)
                        {
                            z.camValid = (validInt != 0);
                            cur.zones.push_back (z);
                        }
                    }
                }
                if (ver == 1 && ! cur.zones.empty()) all.push_back (std::move (cur));
                block.clear();
            };
            while (std::getline (in, line))
            {
                if (line == "---SESSION---") flushBlock();
                else block += line + "\n";
            }
            flushBlock();
        }
    }
    all.insert (all.begin(), s);
    if (all.size() > maxEntries) all.resize (maxEntries);

    std::error_code ec;
    const auto target = std::filesystem::u8path (historyPathUtf8);
    if (target.has_parent_path()) std::filesystem::create_directories (target.parent_path(), ec);
    const auto tmp = std::filesystem::u8path (historyPathUtf8 + "." + std::to_string ((unsigned) nowEpochMs()) + ".tmp");
    {
        std::ofstream o (tmp, std::ios::binary | std::ios::trunc);
        if (! o) return false;
        for (const auto& it : all)
        {
            o << "---SESSION---\n"
              << "version=1\n"
              << "created_ms=" << it.createdEpochMs << "\n"
              << "protocol=" << it.protocol << "\n"
              << "webcam_driven=" << (it.webcamDriven ? 1 : 0) << "\n"
              << "webcam_used=" << (it.webcamUsed ? 1 : 0) << "\n"
              << "mirror_x=" << (it.mirrorXAtCapture ? 1 : 0) << "\n"
              << "cam_dist_cm=" << it.camDistAtCapture << "\n"
              << "scale=" << it.scaleAtCapture << "\n"
              << "face_depth_scale=" << std::clamp (it.faceDepthScaleAtCapture, 0.72f, 1.32f) << "\n"
              << "lens_tan_hfov2=" << clampTanHalfHfov2 (it.lensTanHalfHfov2AtCapture) << "\n"
              << "lens_k1=" << clampRadialK1 (it.lensRadialK1AtCapture) << "\n"
              << "frame_aspect=" << std::clamp (it.frameAspectAtCapture, 0.35f, 1.5f) << "\n"
              << "sweep_sec=" << it.sweepSec << "\n"
              << "gap_lr_sec=" << it.gapLRSec << "\n"
              << "heard_after_sec=" << it.heardAfterSec << "\n"
              << "zone_count=" << it.zones.size() << "\n";
            for (const auto& z : it.zones)
            {
                char buf[512];
                std::snprintf (buf, sizeof (buf),
                               "zone=%d %.6f %.6f %d %.4f %.4f %.4f %.4f %.4f %.5f %.5f %.5f %.4f %d\n",
                               z.zoneIndex, z.actualStartL, z.actualStartR, z.camValid ? 1 : 0,
                               z.meanXCm, z.meanZCm, z.meanYawDeg, z.stdXCm, z.stdYawDeg,
                               z.rawCx, z.rawCy, z.rawFaceW, z.rawYawDeg, z.samples);
                o << buf;
            }
        }
    }
   #ifdef _WIN32
    if (MoveFileExW (tmp.wstring().c_str(), target.wstring().c_str(), MOVEFILE_REPLACE_EXISTING)) return true;
    DeleteFileW (tmp.wstring().c_str());
    return false;
   #else
    std::filesystem::rename (tmp, target, ec);
    return ! ec;
   #endif
}

inline std::vector<MeasurePoseSession> loadMeasurePoseHistory (const std::string& historyPathUtf8,
                                                               const std::string& legacySinglePathUtf8 = {})
{
    std::vector<MeasurePoseSession> all;
    std::ifstream in (std::filesystem::u8path (historyPathUtf8));
    if (in)
    {
        std::string block, line;
        auto flushBlock = [&]
        {
            if (block.empty()) return;
            std::istringstream ss (block);
            MeasurePoseSession cur;
            int ver = 0;
            std::string l;
            while (std::getline (ss, l))
            {
                if (! l.empty() && l.back() == '\r') l.pop_back();
                const auto eq = l.find ('=');
                if (eq == std::string::npos) continue;
                const std::string k = l.substr (0, eq), v = l.substr (eq + 1);
                if      (k == "version")       ver                  = std::atoi (v.c_str());
                else if (k == "created_ms")    cur.createdEpochMs   = std::strtoll (v.c_str(), nullptr, 10);
                else if (k == "protocol")      cur.protocol         = std::atoi (v.c_str());
                else if (k == "webcam_driven") cur.webcamDriven     = (v == "1");
                else if (k == "webcam_used")   cur.webcamUsed       = (v == "1");
                else if (k == "mirror_x")      cur.mirrorXAtCapture = (v == "1");
                else if (k == "cam_dist_cm")      cur.camDistAtCapture          = asDistanceCm ((float) std::atof (v.c_str()));
                else if (k == "scale")            cur.scaleAtCapture            = std::clamp ((float) std::atof (v.c_str()), 0.35f, 2.8f);
                else if (k == "face_depth_scale") cur.faceDepthScaleAtCapture   = std::clamp ((float) std::atof (v.c_str()), 0.72f, 1.32f);
                else if (k == "lens_tan_hfov2")   cur.lensTanHalfHfov2AtCapture = clampTanHalfHfov2 ((float) std::atof (v.c_str()));
                else if (k == "lens_k1")          cur.lensRadialK1AtCapture     = clampRadialK1 ((float) std::atof (v.c_str()));
                else if (k == "frame_aspect")     cur.frameAspectAtCapture      = std::clamp ((float) std::atof (v.c_str()), 0.35f, 1.5f);
                else if (k == "sweep_sec")        cur.sweepSec                  = std::clamp (std::atof (v.c_str()), 0.5, 10.0);
                else if (k == "gap_lr_sec")    cur.gapLRSec         = std::clamp (std::atof (v.c_str()), 0.2, 5.0);
                else if (k == "heard_after_sec") cur.heardAfterSec  = std::clamp (std::atof (v.c_str()), -1.0, 60.0);
                else if (k == "zone")
                {
                    RecordedZonePose z {};
                    int validInt = 0;
                    std::istringstream iss (v);
                    if (iss >> z.zoneIndex >> z.actualStartL >> z.actualStartR >> validInt
                            >> z.meanXCm >> z.meanZCm >> z.meanYawDeg >> z.stdXCm >> z.stdYawDeg
                            >> z.rawCx >> z.rawCy >> z.rawFaceW >> z.rawYawDeg >> z.samples)
                    {
                        z.camValid = (validInt != 0);
                        cur.zones.push_back (z);
                    }
                }
            }
            if (ver == 1 && ! cur.zones.empty()) all.push_back (std::move (cur));
            block.clear();
        };
        while (std::getline (in, line))
        {
            if (line == "---SESSION---") flushBlock();
            else block += line + "\n";
        }
        flushBlock();
    }
    if (all.empty() && ! legacySinglePathUtf8.empty())
    {
        MeasurePoseSession s;
        if (loadMeasurePoseSession (legacySinglePathUtf8, s))
            all.push_back (std::move (s));
    }
    return all;
}

struct LiveVerifySessionRecord
{
    int64_t createdEpochMs = 0;
    bool    htOn           = false;
    bool    htLocked       = false;
    bool    xtcActive      = true;
    int     activeTaps     = 0;
    float   xCm            = 0.0f;
    float   zCm            = 0.0f;
    float   yawDeg         = 0.0f;
    float   fps            = 0.0f;
};

inline bool appendLiveVerifyHistory (const LiveVerifySessionRecord& rec, const std::string& pathUtf8, size_t maxEntries = 10)
{
    std::vector<LiveVerifySessionRecord> all;
    {
        std::ifstream in (std::filesystem::u8path (pathUtf8));
        std::string line;
        while (in && std::getline (in, line))
        {
            std::istringstream iss (line);
            LiveVerifySessionRecord r {};
            int onI = 0, lkI = 0, xtcI = 1;
            if (iss >> r.createdEpochMs >> onI >> lkI >> xtcI >> r.activeTaps >> r.xCm >> r.zCm >> r.yawDeg >> r.fps)
            {
                r.htOn = (onI != 0); r.htLocked = (lkI != 0); r.xtcActive = (xtcI != 0);
                all.push_back (r);
            }
        }
    }
    all.insert (all.begin(), rec);
    if (all.size() > maxEntries) all.resize (maxEntries);
    std::error_code ec;
    const auto target = std::filesystem::u8path (pathUtf8);
    if (target.has_parent_path()) std::filesystem::create_directories (target.parent_path(), ec);
    const auto tmp = std::filesystem::u8path (pathUtf8 + "." + std::to_string ((unsigned) nowEpochMs()) + ".tmp");
    {
        std::ofstream o (tmp, std::ios::binary | std::ios::trunc);
        if (! o) return false;
        for (const auto& r : all)
            o << r.createdEpochMs << " " << (r.htOn ? 1 : 0) << " " << (r.htLocked ? 1 : 0) << " "
              << (r.xtcActive ? 1 : 0) << " " << r.activeTaps << " "
              << r.xCm << " " << r.zCm << " " << r.yawDeg << " " << r.fps << "\n";
    }
   #ifdef _WIN32
    if (MoveFileExW (tmp.wstring().c_str(), target.wstring().c_str(), MOVEFILE_REPLACE_EXISTING)) return true;
    DeleteFileW (tmp.wstring().c_str());
    return false;
   #else
    std::filesystem::rename (tmp, target, ec);
    return ! ec;
   #endif
}

inline std::vector<LiveVerifySessionRecord> loadLiveVerifyHistory (const std::string& pathUtf8)
{
    std::vector<LiveVerifySessionRecord> all;
    std::ifstream in (std::filesystem::u8path (pathUtf8));
    std::string line;
    while (in && std::getline (in, line))
    {
        std::istringstream iss (line);
        LiveVerifySessionRecord r {};
        int onI = 0, lkI = 0, xtcI = 1;
        if (iss >> r.createdEpochMs >> onI >> lkI >> xtcI >> r.activeTaps >> r.xCm >> r.zCm >> r.yawDeg >> r.fps)
        {
            r.htOn = (onI != 0); r.htLocked = (lkI != 0); r.xtcActive = (xtcI != 0);
            all.push_back (r);
        }
    }
    return all;
}

// Returns true when `target` lives inside the cross-session Windows signal folder (%ProgramData%\LucidField or ClearXTC)
// shared between Session-0 audiodg.exe (LOCAL SERVICE) and Session-1 Editor.exe / LucidFieldTracker.exe (Interactive User).
inline bool isCrossSessionSignalPath (const std::filesystem::path& target) noexcept
{
   #ifdef _WIN32
    wchar_t pdBuf[MAX_PATH] = {};
    const DWORD pdLen = GetEnvironmentVariableW (L"ProgramData", pdBuf, MAX_PATH);
    std::wstring low = target.wstring();
    for (auto& ch : low)
    {
        if (ch == L'/') ch = L'\\';
        else if (ch >= L'A' && ch <= L'Z') ch = (wchar_t) (ch - L'A' + L'a');
    }
    if (pdLen > 0 && pdLen < MAX_PATH)
    {
        std::wstring pd (pdBuf, pdLen);
        for (auto& ch : pd)
        {
            if (ch == L'/') ch = L'\\';
            else if (ch >= L'A' && ch <= L'Z') ch = (wchar_t) (ch - L'A' + L'a');
        }
        if (! pd.empty() && pd.back() != L'\\') pd.push_back (L'\\');
        if (low.rfind (pd + L"lucidfield\\", 0) == 0 || low.rfind (pd + L"clearxtc\\", 0) == 0)
            return true;
    }
    return low.find (L"\\programdata\\lucidfield\\") != std::wstring::npos
        || low.find (L"\\programdata\\clearxtc\\") != std::wstring::npos;
   #else
    (void) target;
    return false;
   #endif
}

// Replaces `target` with `data[0..size)` atomically via MoveFileExW (retrying across transient Windows
// Defender / indexer locks), falling back to a shared in-place write + FlushFileBuffers when an external
// scanner holds `target` without FILE_SHARE_DELETE.
// toDisk: the new contents are on the disk before they take the place of the old ones. A power cut then leaves one or the other whole.
inline bool writeBytesResilient (const std::filesystem::path& target, const void* data, size_t size, bool toDisk)
{
    std::error_code ec;
    if (target.has_parent_path())
        std::filesystem::create_directories (target.parent_path(), ec);
    static std::atomic<uint32_t> sSeq { 1u };
    const uint32_t seq = sSeq.fetch_add (1u, std::memory_order_relaxed);
   #ifdef _WIN32
    const auto tmp = std::filesystem::u8path (target.u8string() + "."
                                              + std::to_string ((unsigned) nowEpochMs()) + "."
                                              + std::to_string ((unsigned) GetCurrentThreadId()) + "."
                                              + std::to_string (seq) + ".tmp");
    const auto tw = tmp.wstring(), dw = target.wstring();
    SECURITY_DESCRIPTOR sd {};
    SECURITY_ATTRIBUTES sa {};
    SECURITY_ATTRIBUTES* psa = nullptr;
    if (isCrossSessionSignalPath (target)
        && InitializeSecurityDescriptor (&sd, SECURITY_DESCRIPTOR_REVISION)
        && SetSecurityDescriptorDacl (&sd, TRUE, nullptr, FALSE))
    {
        sa.nLength = sizeof (sa);
        sa.lpSecurityDescriptor = &sd;
        sa.bInheritHandle = FALSE;
        psa = &sa;
    }
    {
        HANDLE hTmp = CreateFileW (tw.c_str(), GENERIC_WRITE,
                                   FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                   psa, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (hTmp == INVALID_HANDLE_VALUE)
            return false;
        const auto* srcBytes = static_cast<const char*> (data);
        size_t done = 0;
        bool wrOk = true;
        while (done < size)
        {
            const DWORD chunk = (DWORD) std::min<size_t> (size - done, 1u << 20);
            DWORD written = 0;
            if (! WriteFile (hTmp, srcBytes + done, chunk, &written, nullptr) || written == 0)
            {
                wrOk = false;
                break;
            }
            done += (size_t) written;
        }
        if (toDisk && wrOk) FlushFileBuffers (hTmp);
        CloseHandle (hTmp);
        if (! wrOk)
        {
            DeleteFileW (tw.c_str());
            return false;
        }
    }
    const int maxMoveAttempts = (size <= 65536u) ? 12 : 60;
    for (int attempt = 0; attempt < maxMoveAttempts; ++attempt)
    {
        if (MoveFileExW (tw.c_str(), dw.c_str(), MOVEFILE_REPLACE_EXISTING))
            return true;
        Sleep (attempt < 12 ? 2 : 5);
    }
    DeleteFileW (tw.c_str());
    // Fallback when an AV scanner holds `target` with FILE_SHARE_READ|FILE_SHARE_WRITE (no DELETE):
    // overwrite in place with full sharing so a config/profile update is never silently lost.
    for (int attempt = 0; attempt < 30; ++attempt)
    {
        HANDLE h = CreateFileW (dw.c_str(), GENERIC_WRITE,
                                FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                psa, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (h != INVALID_HANDLE_VALUE)
        {
            const auto* srcBytes = static_cast<const char*> (data);
            size_t done = 0;
            bool wrOk = true;
            while (done < size)
            {
                const DWORD chunk = (DWORD) std::min<size_t> (size - done, 1u << 20);
                DWORD written = 0;
                if (! WriteFile (h, srcBytes + done, chunk, &written, nullptr) || written == 0) { wrOk = false; break; }
                done += (size_t) written;
            }
            const bool trOk = wrOk && (SetEndOfFile (h) != 0);
            FlushFileBuffers (h);
            CloseHandle (h);
            if (trOk) return true;
        }
        Sleep (5);
    }
    return false;
   #else
    const auto tmp = std::filesystem::u8path (target.u8string() + "."
                                              + std::to_string ((unsigned) nowEpochMs()) + "."
                                              + std::to_string (seq) + ".tmp");
    {
        std::ofstream o (tmp, std::ios::binary | std::ios::trunc);
        if (! o) return false;
        if (size > 0) o.write (static_cast<const char*> (data), (std::streamsize) size);
        o.flush();
        if (! o.good()) { o.close(); std::filesystem::remove (tmp, ec); return false; }
    }
    std::filesystem::rename (tmp, target, ec);
    if (! ec) return true;
    std::filesystem::remove (tmp, ec);
    return false;
   #endif
}

// Reads a small text config file with FILE_SHARE_DELETE enabled (so concurrent MoveFileExW never hits
// ERROR_SHARING_VIOLATION) and retries across transient AV locks or 0-byte fallback truncations.
inline bool readTextFileResilient (const std::filesystem::path& path, std::string& outText)
{
    outText.clear();
   #ifdef _WIN32
    const auto pw = path.wstring();
    for (int attempt = 0; attempt < 50; ++attempt)
    {
        HANDLE h = CreateFileW (pw.c_str(), GENERIC_READ,
                                FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (h != INVALID_HANDLE_VALUE)
        {
            LARGE_INTEGER sz {};
            const bool szOk = (GetFileSizeEx (h, &sz) != 0);
            if (szOk && sz.QuadPart > 0 && sz.QuadPart < (1LL << 22))
            {
                std::string buf ((size_t) sz.QuadPart, '\0');
                DWORD got = 0;
                const bool rdOk = (ReadFile (h, buf.data(), (DWORD) sz.QuadPart, &got, nullptr) != 0) && got > 0;
                CloseHandle (h);
                if (rdOk)
                {
                    buf.resize ((size_t) got);
                    outText = std::move (buf);
                    return true;
                }
            }
            else
            {
                CloseHandle (h);
                if (attempt >= 12) return false;
            }
        }
        else
        {
            const DWORD err = GetLastError();
            if (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND)
                return false;
        }
        Sleep (attempt < 15 ? 2 : 5);
    }
    return false;
   #else
    std::ifstream in (path, std::ios::binary);
    if (! in) return false;
    std::ostringstream ss; ss << in.rdbuf();
    outText = ss.str();
    return ! outText.empty();
   #endif
}

inline PersistedConfig loadPersistedConfig (const std::string& folder = defaultSignalFolderUtf8(),
                                            bool* outLoaded = nullptr, bool* outHealed = nullptr)
{
    if (outLoaded != nullptr) *outLoaded = false;
    if (outHealed != nullptr) *outHealed = false;
    PersistedConfig cfg;
    const auto primaryPath = std::filesystem::u8path (configFilePathUtf8 (folder));
    std::string content;
    bool ok = readTextFileResilient (primaryPath, content);
    if (! ok)
    {
        // Seamless one-time fallback from legacy ClearXTC config if upgrading in place
        ok = readTextFileResilient (std::filesystem::u8path (folder) / "ClearXTC-headtrack.cfg", content);
       #ifdef _WIN32
        if (! ok)
        {
            char envBuf[32] = {};
            if (GetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", envBuf, sizeof (envBuf)) == 0
                && GetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", envBuf, sizeof (envBuf)) == 0)
            {
                ok = readTextFileResilient (std::filesystem::u8path ("C:\\ProgramData\\ClearXTC\\ClearXTC-headtrack.cfg"), content);
            }
        }
       #endif
    }
    if (! ok)
        return cfg;
    if (outLoaded != nullptr) *outLoaded = true;
    std::istringstream in (content);
    std::string line;
    bool sawGeomManual = false, sawDistWeight = false;
    float rawLensT = kDefaultTanHalfHfov2, rawLensK1 = 0.0f;
    while (std::getline (in, line))
    {
        if (! line.empty() && line.back() == '\r') line.pop_back();
        const auto eq = line.find ('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr (0, eq);
        const std::string v = line.substr (eq + 1);
        if      (k == "enabled")          cfg.enabled             = (v == "1" || v == "true");
        else if (k == "mirror_x")         cfg.mirrorX             = (v == "1" || v == "true");
        else if (k == "camera_dist_cm")   cfg.cameraDistCm        = asDistanceCm ((float) std::atof (v.c_str()));
        else if (k == "acoustic_scale")   cfg.acousticScaleFactor = std::clamp ((float) std::atof (v.c_str()), 0.35f, 2.8f);
        else if (k == "preferred_camera") cfg.preferredCamera     = v;
        else if (k == "has_zero")         cfg.hasZero             = (v == "1" || v == "true");
        else if (k == "zero_cx")          cfg.zeroCx              = std::clamp ((float) std::atof (v.c_str()), 0.05f, 0.95f);
        else if (k == "zero_cy")          cfg.zeroCy              = std::clamp ((float) std::atof (v.c_str()), 0.05f, 0.95f);
        else if (k == "zero_face_w")      cfg.zeroFaceW           = std::clamp ((float) std::atof (v.c_str()), 0.02f, 0.85f);
        else if (k == "zero_yaw_deg")     cfg.zeroYawDeg          = std::clamp ((float) std::atof (v.c_str()), -45.0f, 45.0f);
        else if (k == "recenter_token")        cfg.recenterToken       = (uint32_t) std::strtoul (v.c_str(), nullptr, 10);
        else if (k == "zero_followed")         cfg.zeroFollowed        = (uint32_t) std::strtoul (v.c_str(), nullptr, 10);
        else if (k == "speaker_half_angle_deg") cfg.speakerHalfAngleDeg   = clampSpeakerHalfAngle ((float) std::atof (v.c_str()));
        else if (k == "speaker_dist_cm")        cfg.speakerDistCm         = clampSpeakerDistCm ((float) std::atof (v.c_str()));
        else if (k == "speaker_dist_weight")    { cfg.speakerDistWeight = storedNumber (v, 1.0e4f); sawDistWeight = true; }
        else if (k == "speaker_dist_lag_us")    cfg.speakerDistLagUs      = storedNumber (v, 950.0f);
        else if (k == "speaker_geom_manual")    { cfg.speakerGeometryManual = (v == "1" || v == "true"); sawGeomManual = true; }
        else if (k == "face_depth_scale")        cfg.faceDepthScale        = std::clamp ((float) std::atof (v.c_str()), 0.72f, 1.32f);
        else if (k == "lens_tan_hfov2")          rawLensT                  = clampTanHalfHfov2 ((float) std::atof (v.c_str()));
        else if (k == "lens_k1")                 rawLensK1                 = clampRadialK1 ((float) std::atof (v.c_str()));
        else if (k == "lens_acoustic")           cfg.lensAcousticCalibrated = (v == "1" || v == "true");
    }
    if (! sawGeomManual && (std::abs (cfg.speakerHalfAngleDeg - kDefaultSpeakerHalfAngleDeg) > 0.15f
                            || std::abs (cfg.speakerDistCm - kDefaultSpeakerDistCm) > 1.0f))
        cfg.speakerGeometryManual = true;
    if (! sawDistWeight)
        cfg.speakerDistWeight = usualDistWeight (cfg.speakerDistCm);
    // 37-1: Auto-heal any unverified RoomKeeper-drifted lens_tan_hfov2 (absent or lens_acoustic=0) back to default 1.498
    if (cfg.lensAcousticCalibrated)
    {
        cfg.lensTanHalfHfov2 = rawLensT;
        cfg.lensRadialK1     = rawLensK1;
    }
    else
    {
        const float healedDist = cfg.hasZero ? distanceByFaceCm (cfg.zeroFaceW, kDefaultTanHalfHfov2) : cfg.cameraDistCm;
        const bool wasDrifted  = std::abs (rawLensT - kDefaultTanHalfHfov2) > 1.0e-4f
                              || std::abs (rawLensK1) > 1.0e-5f
                              || (cfg.hasZero && std::abs (cfg.cameraDistCm - healedDist) > 1.0f);
        cfg.lensTanHalfHfov2 = kDefaultTanHalfHfov2;
        cfg.lensRadialK1     = 0.0f;
        if (cfg.hasZero)
            cfg.cameraDistCm = healedDist;
        if (wasDrifted && outHealed != nullptr)
            *outHealed = true;
    }
    // 39-1: Auto-heal any legacy 0.72 hard-clamp floor slam caused by unregularized 2-point yaw regression
    if (cfg.faceDepthScale <= 0.725f)
    {
        cfg.faceDepthScale = 1.0f;
        if (outHealed != nullptr)
            *outHealed = true;
    }
    // 40-1: Auto-heal feedback-spiral-collapsed (acousticScale < 0.74 && rawLensT < 1.26) configs
    // Test rawLensT (before 37-1 resets cfg.lensTanHalfHfov2) so legacy lens_acoustic=0 spiral files also heal scale!
    // Not a scale that a measurement has solved (lens_acoustic=1; 0.65 is the least it can come to): that one is half of a pair with
    // the loudspeakers' half-angle. Until 2026-12-31 it was healed as well, in the moment the measurement was put to use: 0.85
    // beside the angle solved for 0.71, a fifth too much for every step to the side.
    if (cfg.acousticScaleFactor > 0.1f && rawLensT < 1.26f
        && cfg.acousticScaleFactor < (cfg.lensAcousticCalibrated ? 0.65f : 0.74f))
    {
        cfg.lensTanHalfHfov2       = kDefaultTanHalfHfov2;
        cfg.lensRadialK1           = 0.0f;
        cfg.lensAcousticCalibrated = false;
        cfg.acousticScaleFactor    = 0.85f;
        if (cfg.hasZero && cfg.zeroFaceW > 0.02f)
            cfg.cameraDistCm = distanceByFaceCm (cfg.zeroFaceW, cfg.lensTanHalfHfov2);
        if (outHealed != nullptr)
            *outHealed = true;
    }
    return cfg;
}

inline bool savePersistedConfig (const PersistedConfig& cfg, const std::string& folder = defaultSignalFolderUtf8())
{
    std::ostringstream o;
    o << "enabled=" << (cfg.enabled ? 1 : 0) << "\n"
      << "mirror_x=" << (cfg.mirrorX ? 1 : 0) << "\n"
      << "camera_dist_cm=" << cfg.cameraDistCm << "\n"
      << "acoustic_scale=" << cfg.acousticScaleFactor << "\n"
      << "preferred_camera=" << cfg.preferredCamera << "\n"
      << "has_zero=" << (cfg.hasZero ? 1 : 0) << "\n"
      << "zero_cx=" << cfg.zeroCx << "\n"
      << "zero_cy=" << cfg.zeroCy << "\n"
      << "zero_face_w=" << cfg.zeroFaceW << "\n"
      << "zero_yaw_deg=" << cfg.zeroYawDeg << "\n"
      << "recenter_token=" << cfg.recenterToken << "\n"
      << "zero_followed=" << cfg.zeroFollowed << "\n"
      << "speaker_half_angle_deg=" << clampSpeakerHalfAngle (cfg.speakerHalfAngleDeg) << "\n"
      << "speaker_dist_cm=" << clampSpeakerDistCm (cfg.speakerDistCm) << "\n"
      << "speaker_dist_weight=" << clampSpeakerDistWeight (cfg.speakerDistWeight) << "\n"
      << "speaker_dist_lag_us=" << clampSpeakerDistLagUs (cfg.speakerDistLagUs) << "\n"
      << "speaker_geom_manual=" << (cfg.speakerGeometryManual ? 1 : 0) << "\n"
      << "face_depth_scale=" << std::clamp (cfg.faceDepthScale, 0.72f, 1.32f) << "\n"
      << "lens_tan_hfov2=" << clampTanHalfHfov2 (cfg.lensTanHalfHfov2) << "\n"
      << "lens_k1=" << clampRadialK1 (cfg.lensRadialK1) << "\n"
      << "lens_acoustic=" << (cfg.lensAcousticCalibrated ? 1 : 0) << "\n";
    const auto text = o.str();
    const auto target = std::filesystem::u8path (folder) / "LucidField-headtrack.cfg";
    return writeBytesResilient (target, text.data(), text.size());
}

// FNV-1a 64-bit lowercase hex digest of an ear measurement file (matches ClearXtcProcessor::earsFileId() & seat-zero.txt)
inline std::string computeEarsFileIdUtf8 (const std::string& earsPathUtf8)
{
    if (earsPathUtf8.empty()) return {};
    std::ifstream in (std::filesystem::u8path (earsPathUtf8), std::ios::binary);
    if (! in) return {};
    uint64_t h = 1469598103934665603ull;
    char buf[4096];
    std::streamsize total = 0;
    while (in.read (buf, sizeof (buf)) || in.gcount() > 0)
    {
        const std::streamsize n = in.gcount();
        total += n;
        for (std::streamsize i = 0; i < n; ++i)
            h = (h ^ (uint8_t) buf[i]) * 1099511628211ull;
        if (n < (std::streamsize) sizeof (buf)) break;
    }
    if (total <= 0) return {};
    char hex[24];
    std::snprintf (hex, sizeof (hex), "%llx", (unsigned long long) h);
    return hex;
}

//==============================================================================
// Webcam pose of the seat where the ears were measured. The zero means only "the head is at the measured seat", so
// pressing it anywhere else leaves the front filter in use with no arrival correction: 5-8 cm to the side is enough to
// lose the separation above 1 kHz. This file remembers the seat, so the panel can say so and put the zero back.
struct SeatZero
{
    bool        valid   = false;
    std::string earsId;                 // ear file it belongs to
    std::string camera;                 // camera it was seen with
    float       cx      = 0.5f;
    float       cy      = 0.5f;
    float       faceW   = 0.18f;
    float       yawDeg  = 0.0f;         // read on the face picture that belongs to it
    float       camDistCm = 0.0f;       // how far away the webcam was, 0 = from an older version, not known
    int64_t     savedMs = 0;
};

inline std::string seatZeroFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-seat-zero.txt").u8string();
}

inline std::string seatTemplateFilePathUtf8 (const std::string& folder = defaultSignalFolderUtf8())
{
    return (std::filesystem::u8path (folder) / "LucidField-seat-reftpl.bin").u8string();
}

inline bool saveSeatZero (const SeatZero& seat, const std::string& folder = defaultSignalFolderUtf8())
{
    std::ostringstream o;
    o << "ears=" << seat.earsId << "\ncamera=" << seat.camera << "\ncx=" << seat.cx << "\ncy=" << seat.cy
      << "\nface_w=" << seat.faceW << "\nyaw=" << seat.yawDeg << "\ncam_dist=" << seat.camDistCm << "\nsaved_ms=" << seat.savedMs << "\n";
    const auto text = o.str();
    return writeBytesResilient (std::filesystem::u8path (seatZeroFilePathUtf8 (folder)), text.data(), text.size());
}

inline SeatZero loadSeatZero (const std::string& folder = defaultSignalFolderUtf8())
{
    SeatZero s;
    std::string content;
    if (! readTextFileResilient (std::filesystem::u8path (seatZeroFilePathUtf8 (folder)), content))
        return s;
    std::istringstream in (content);
    std::string line;
    bool haveCx = false, haveW = false;
    while (std::getline (in, line))
    {
        if (! line.empty() && line.back() == '\r') line.pop_back();
        const auto eq = line.find ('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr (0, eq), v = line.substr (eq + 1);
        if      (k == "ears")     s.earsId  = v;
        else if (k == "camera")   s.camera  = v;
        else if (k == "cx")     { s.cx      = std::clamp ((float) std::atof (v.c_str()), 0.05f, 0.95f); haveCx = true; }
        else if (k == "cy")       s.cy      = std::clamp ((float) std::atof (v.c_str()), 0.05f, 0.95f);
        else if (k == "face_w") { s.faceW   = std::clamp ((float) std::atof (v.c_str()), 0.02f, 0.85f); haveW = true; }
        else if (k == "yaw")      s.yawDeg  = std::clamp ((float) std::atof (v.c_str()), -45.0f, 45.0f);
        else if (k == "cam_dist") s.camDistCm = std::clamp ((float) std::atof (v.c_str()), 0.0f, kFarthestCm);
        else if (k == "saved_ms") s.savedMs = (int64_t) std::strtoll (v.c_str(), nullptr, 10);
    }
    s.valid = haveCx && haveW && ! s.earsId.empty();
    return s;
}

// The webcam has been moved since the seat was remembered: its position in the picture says nothing about the seat any more.
// Who sits up or sinks down in the same seat does so by less than 10 cm. A webcam tilted by 4.3 degrees lifts a head two metres
// away by 15 cm (on 2026-12-24 it was 35 cm between two zeros of one day, and the old seat went on being offered).
constexpr float kTiltedCm = 15.0f;
inline bool webcamMovedSince (const SeatZero& seat, float faceWNow, float cyNow,
                              float tanHalfHfov2 = kDefaultTanHalfHfov2,
                              float radialK1 = 0.0f, float cxNow = 0.5f,
                              float frameAspect = 9.0f / 16.0f) noexcept
{
    float sCx = seat.cx, sCy = seat.cy, sW = seat.faceW;
    float nCx = cxNow,   nCy = cyNow,   nW = faceWNow;
    if (std::abs (radialK1) >= 1.0e-5f)
    {
        undistortNormPose (seat.cx, seat.cy, seat.faceW, tanHalfHfov2, radialK1, frameAspect, sCx, sCy, sW);
        undistortNormPose (cxNow,   cyNow,   faceWNow,   tanHalfHfov2, radialK1, frameAspect, nCx, nCy, nW);
    }
    const float cameraDistCm = distanceByFaceCm (sW, tanHalfHfov2);
    return std::abs (closerThanCm (nW, sW, cameraDistCm)) > kOutOfReachCm
        || std::abs (computeHeightCm (nCy, nW, sCy, sW, cameraDistCm, 1.0f, frameAspect, tanHalfHfov2)) > kTiltedCm;
}

// Where the present zero lies, seen from the measured seat: + = right, + = forward (cm)
inline void zeroOffsetFromSeat (const SeatZero& seat, const PersistedConfig& zero, bool mirrorX,
                                float acousticScale, float& outXCm, float& outZCm,
                                float frameAspect = 9.0f / 16.0f) noexcept
{
    PersistedConfig ref;
    ref.hasZero          = true;
    ref.zeroCx           = seat.cx;
    ref.zeroCy           = seat.cy;
    ref.zeroFaceW        = seat.faceW;
    ref.lensTanHalfHfov2 = zero.lensTanHalfHfov2;
    ref.lensRadialK1     = zero.lensRadialK1;
    float sCx = seat.cx, sCy = seat.cy, sW = seat.faceW;
    if (std::abs (ref.lensRadialK1) >= 1.0e-5f)
        undistortNormPose (seat.cx, seat.cy, seat.faceW, ref.lensTanHalfHfov2, ref.lensRadialK1, frameAspect, sCx, sCy, sW);
    float yaw = 0.0f;
    computeMetricPose (zero.zeroCx, zero.zeroFaceW, 0.0f, ref, mirrorX,
                       distanceByFaceCm (sW, ref.lensTanHalfHfov2),
                       acousticScale, outXCm, outZCm, yaw, zero.zeroCy, frameAspect);
}

#ifdef _WIN32
// Security for something that several users' processes share: nobody is kept out
struct OpenToAll
{
    SECURITY_DESCRIPTOR sd {};
    SECURITY_ATTRIBUTES sa {};
    bool ok = false;
    OpenToAll() noexcept
    {
        ok = InitializeSecurityDescriptor (&sd, SECURITY_DESCRIPTOR_REVISION) && SetSecurityDescriptorDacl (&sd, TRUE, nullptr, FALSE);
        sa.nLength = sizeof (sa);
        sa.lpSecurityDescriptor = &sd;
        sa.bInheritHandle = FALSE;
    }
    OpenToAll (const OpenToAll&) = delete;
    OpenToAll& operator= (const OpenToAll&) = delete;
    SECURITY_ATTRIBUTES* get() noexcept { return ok ? &sa : nullptr; }
};

// A lock across the processes of a session. held stays false when it could not be had: then nothing may be written.
struct SessionLock
{
    HANDLE h    = nullptr;
    bool   held = false;
    SessionLock() = default;
    SessionLock (const wchar_t* name, DWORD waitMs) noexcept { take (name, waitMs); }
    ~SessionLock()
    {
        if (held) ReleaseMutex (h);
        if (h != nullptr) CloseHandle (h);
    }
    SessionLock (const SessionLock&) = delete;
    SessionLock& operator= (const SessionLock&) = delete;
    bool take (const wchar_t* name, DWORD waitMs) noexcept
    {
        OpenToAll all;                                          // an older build or a process with more rights may ask for it as well
        h = CreateMutexW (all.get(), FALSE, name);
        if (h == nullptr) return false;
        const DWORD r = WaitForSingleObject (h, waitMs);
        return held = r == WAIT_OBJECT_0 || r == WAIT_ABANDONED;
    }
};
#endif

class HeadTrackSharedMap
{
public:
    HeadTrackSharedMap() = default;
    ~HeadTrackSharedMap() { close(); }

    bool isOpen() const noexcept { return layout.load (std::memory_order_acquire) != nullptr; }
    bool isOpenWritable() const noexcept { return isOpen() && isWritable; }

   #ifdef _WIN32
    // The lock of one shared file: the known name for the real one, its own for each of the files that tests make
    static uint32_t lockIdOf (const std::string& utf8File)
    {
        if (isCrossSessionSignalPath (std::filesystem::u8path (utf8File)))
            return 0u;
        uint32_t id = 2166136261u;
        for (char c : utf8File)
            id = (id ^ (uint8_t) (c == '/' ? '\\' : c >= 'A' && c <= 'Z' ? (char) (c - 'A' + 'a') : c)) * 16777619u;
        return id != 0u ? id : 1u;
    }
    struct LockName
    {
        wchar_t text[64] = {};
        explicit LockName (uint32_t id) noexcept
        {
            if (id == 0u) std::swprintf (text, 64, L"Local\\LucidField_HeadTrack_Ctrl_v1");
            else          std::swprintf (text, 64, L"Local\\LucidField_HeadTrack_Ctrl_v1_%08x", id);
        }
    };
   #endif

    bool open (const std::string& utf8File, bool writable)
    {
        if (layout.load (std::memory_order_acquire) != nullptr && isWritable == writable && path == utf8File)
            return true;
        close();
       #ifdef _WIN32
        if (utf8File.empty())
            return false;
        if (writable)
        {
            std::error_code ec;
            std::filesystem::create_directories (std::filesystem::u8path (utf8File).parent_path(), ec);
        }

        // Who may write makes the file, lengthens it and sets it up under the lock: two that come at the same time must not wipe
        // out what the other has written already
        const uint32_t id = lockIdOf (utf8File);
        SessionLock one;
        if (writable && ! one.take (LockName (id).text, 1000))
            return false;
        OpenToAll all;
        SECURITY_ATTRIBUTES* psa = writable ? all.get() : nullptr;

        const DWORD access = writable ? (GENERIC_READ | GENERIC_WRITE) : GENERIC_READ;
        const DWORD share  = FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE;
        const DWORD disp   = writable ? OPEN_ALWAYS : OPEN_EXISTING;
        const auto wpath   = toWide (utf8File);
        HANDLE hf = CreateFileW (wpath.c_str(), access, share, psa, disp, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (hf == INVALID_HANDLE_VALUE)
            return false;

        // An older version left a shorter file (its preview was smaller): keep what is in it and only make it longer.
        // Who may only read takes it as it is, as long as control and pose are there.
        LARGE_INTEGER sz {};
        const size_t had = GetFileSizeEx (hf, &sz) ? (size_t) sz.QuadPart : 0;
        if (writable && had < kSharedMapBytes)
        {
            LARGE_INTEGER to {};
            to.QuadPart = (LONGLONG) kSharedMapBytes;           // what is added reads as zeros
            if (! SetFilePointerEx (hf, to, nullptr, FILE_BEGIN) || ! SetEndOfFile (hf))
            {
                CloseHandle (hf);
                return false;
            }
        }
        const size_t bytes = writable ? kSharedMapBytes : std::min (had, kSharedMapBytes);
        if (bytes < kPreviewAt)
        {
            CloseHandle (hf);
            return false;
        }

        HANDLE hm = CreateFileMappingW (hf, psa, writable ? PAGE_READWRITE : PAGE_READONLY, 0, (DWORD) bytes, nullptr);
        CloseHandle (hf);
        if (hm == nullptr)
            return false;

        void* ptr = MapViewOfFile (hm, writable ? FILE_MAP_ALL_ACCESS : FILE_MAP_READ, 0, 0, bytes);
        if (ptr == nullptr)
        {
            CloseHandle (hm);
            return false;
        }
        auto* ptrLayout = static_cast<SharedLayout*> (ptr);
        if (writable && (ptrLayout->magic != kMagic || ptrLayout->version != kVersion))
        {
            std::memset (ptrLayout, 0, sizeof (SharedLayout));
            ptrLayout->control.cameraDistCm        = 90.0f;
            ptrLayout->control.acousticScaleFactor = 1.0f;
            ptrLayout->version = kVersion;
            MemoryBarrier();
            ptrLayout->magic   = kMagic;                        // last: from here on others read it
            MemoryBarrier();
        }
        mapHandle     = hm;
        hasPreview    = bytes >= kPrecisionAt;
        hasPrecision  = bytes >= kRoomVisionAt;
        hasRoomVision = bytes >= sizeof (SharedLayout);
        isWritable    = writable;
        lockId.store (id, std::memory_order_relaxed);
        path         = utf8File;
        layout.store (ptrLayout, std::memory_order_release);
        return true;
       #else
        (void) utf8File; (void) writable;
        return false;
       #endif
    }

    void close() noexcept
    {
       #ifdef _WIN32
        SharedLayout* ptrLayout = layout.exchange (nullptr, std::memory_order_acq_rel);
        if (ptrLayout != nullptr)
        {
            UnmapViewOfFile (ptrLayout);
        }
        if (mapHandle != nullptr)
        {
            CloseHandle ((HANDLE) mapHandle);
            mapHandle = nullptr;
        }
       #endif
        isWritable    = false;
        hasPreview    = false;
        hasPrecision  = false;
        hasRoomVision = false;
        path.clear();
    }

    // Lock-free atomic preview lease renewal: never touches control.seq or clobbers concurrent Tray/Editor writes!
    bool writePreviewLease (int64_t previewUntilMs) noexcept
    {
        SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! isWritable || ! isControlInitialized()) return false;
       #ifdef _WIN32
        InterlockedExchange64 (reinterpret_cast<volatile LONG64*> (&lp->control.previewUntilMs), (LONG64) previewUntilMs);
        return true;
       #else
        (void) previewUntilMs;
        return false;
       #endif
    }

    bool writeControl (const ControlBlock& src) noexcept
    {
        SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! isWritable) return false;
       #ifdef _WIN32
        // Cross-process named mutex serializes multi-writer ControlBlock RMW (Editor / Tray / Daemon)
        // while keeping audiodg.exe's readControl() seqlock 100% lock-free!
        const SessionLock one (LockName (lockId.load (std::memory_order_relaxed)).text, 250);
        if (! one.held)
            return false;   // never mutate ControlBlock without holding cross-process writer mutex
        lp->magic   = kMagic;
        lp->version = kVersion;
        volatile LONG64* seqPtr = reinterpret_cast<volatile LONG64*> (&lp->control.seq);
        const uint64_t curSeq = (uint64_t) InterlockedCompareExchange64 (seqPtr, 0, 0);
        const uint64_t wseq   = (curSeq & ~1ull) + 1ull;
        InterlockedExchange64 (seqPtr, (LONG64) wseq);
        MemoryBarrier();
        // Preserve any concurrent lock-free previewUntilMs bump if newer than src.previewUntilMs
        const int64_t livePreview = (int64_t) InterlockedCompareExchange64 (
            reinterpret_cast<volatile LONG64*> (&lp->control.previewUntilMs), 0, 0);
        ControlBlock copy = src;
        if (livePreview > copy.previewUntilMs)
            copy.previewUntilMs = livePreview;
        constexpr size_t kPayOff = offsetof (ControlBlock, updatedMs);
        std::memcpy (reinterpret_cast<char*> (&lp->control) + kPayOff,
                     reinterpret_cast<const char*> (&copy) + kPayOff,
                     sizeof (ControlBlock) - kPayOff);
        MemoryBarrier();
        InterlockedExchange64 (seqPtr, (LONG64) (wseq + 1ull));
        return true;
       #else
        (void) src;
        return false;
       #endif
    }

    bool isControlInitialized() const noexcept
    {
        const SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || lp->magic != kMagic || lp->version != kVersion) return false;
       #ifdef _WIN32
        volatile const uint64_t* seqPtr = &lp->control.seq;
        return *seqPtr > 0ull;
       #else
        return false;
       #endif
    }

    bool readControl (ControlBlock& dst) const noexcept
    {
        const SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || lp->magic != kMagic || lp->version != kVersion) return false;
       #ifdef _WIN32
        volatile const uint64_t* seqPtr = &lp->control.seq;
        for (int attempt = 0; attempt < 128; ++attempt)
        {
            const uint64_t s1 = *seqPtr;
            if (s1 == 0ull) return false;
            if ((s1 & 1ull) != 0ull) { YieldProcessor(); continue; }
            MemoryBarrier();
            ControlBlock tmp;                       // a half-written one never reaches the caller, who may go on using dst
            std::memcpy (&tmp, &lp->control, sizeof (ControlBlock));
            MemoryBarrier();
            const uint64_t s2 = *seqPtr;
            if (s1 == s2) { dst = tmp; return true; }
            YieldProcessor();
        }
       #else
        (void) dst;
       #endif
        return false;
    }

    bool writePose (const PoseBlock& src) noexcept
    {
        SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! isWritable) return false;
       #ifdef _WIN32
        lp->magic   = kMagic;
        lp->version = kVersion;
        volatile uint64_t* seqPtr = &lp->pose.seq;
        const uint64_t wseq = (*seqPtr & ~1ull) + 1ull;
        *seqPtr = wseq;
        MemoryBarrier();
        PoseBlock copy = src;
        copy.seq = wseq;
        std::memcpy (&lp->pose, &copy, sizeof (PoseBlock));
        MemoryBarrier();
        *seqPtr = wseq + 1ull;
        return true;
       #else
        (void) src;
        return false;
       #endif
    }

    bool readPose (PoseBlock& dst) const noexcept
    {
        const SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || lp->magic != kMagic || lp->version != kVersion) return false;
       #ifdef _WIN32
        volatile const uint64_t* seqPtr = &lp->pose.seq;
        for (int attempt = 0; attempt < 64; ++attempt)
        {
            const uint64_t s1 = *seqPtr;
            if (s1 == 0ull) return false;
            if ((s1 & 1ull) != 0ull) { YieldProcessor(); continue; }
            MemoryBarrier();
            PoseBlock tmp;
            std::memcpy (&tmp, &lp->pose, sizeof (PoseBlock));
            MemoryBarrier();
            const uint64_t s2 = *seqPtr;
            if (s1 == s2) { dst = tmp; return true; }
            YieldProcessor();
        }
       #else
        (void) dst;
       #endif
        return false;
    }

    bool writePreview (const PreviewBlock& src) noexcept
    {
        SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! isWritable || ! hasPreview || (size_t) src.width * src.height > (size_t) kPreviewBytes) return false;
       #ifdef _WIN32
        volatile uint64_t* seqPtr = &lp->preview.seq;
        const uint64_t wseq = (*seqPtr & ~1ull) + 1ull;
        *seqPtr = wseq;
        MemoryBarrier();
        lp->preview.frameMs = src.frameMs;
        lp->preview.width   = src.width;
        lp->preview.height  = src.height;
        std::memcpy (lp->preview.region, src.region, sizeof (src.region));
        std::memcpy (lp->preview.luma, src.luma, (size_t) src.width * src.height);
        MemoryBarrier();
        *seqPtr = wseq + 1ull;
        return true;
       #else
        (void) src;
        return false;
       #endif
    }

    // Nobody is looking any more: the last picture does not stay in the shared file
    void clearPreview() noexcept
    {
        SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! isWritable || ! hasPreview || lp->preview.width == 0) return;
       #ifdef _WIN32
        volatile uint64_t* seqPtr = &lp->preview.seq;
        const uint64_t wseq = (*seqPtr & ~1ull) + 1ull;
        *seqPtr = wseq;
        MemoryBarrier();
        lp->preview.width = lp->preview.height = 0;
        std::memset (lp->preview.luma, 0, (size_t) kPreviewBytes);
        MemoryBarrier();
        *seqPtr = wseq + 1ull;
       #endif
    }

    bool readPreview (PreviewBlock& dst, uint64_t& lastSeq) const noexcept
    {
        const SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! hasPreview || lp->magic != kMagic || lp->version != kVersion)
            return false;
       #ifdef _WIN32
        volatile const uint64_t* seqPtr = &lp->preview.seq;
        std::unique_ptr<PreviewBlock> tmp;          // 230 kB, not for the stack; made only when there is something new
        for (int attempt = 0; attempt < 64; ++attempt)
        {
            const uint64_t s1 = *seqPtr;
            if (s1 == 0ull || s1 == lastSeq)
                return false;
            if ((s1 & 1ull) != 0ull) { YieldProcessor(); continue; }
            if (tmp == nullptr)
                tmp.reset (new (std::nothrow) PreviewBlock);
            if (tmp == nullptr)
                return false;
            MemoryBarrier();
            tmp->frameMs = lp->preview.frameMs;
            tmp->width   = lp->preview.width;
            tmp->height  = lp->preview.height;
            std::memcpy (tmp->region, lp->preview.region, sizeof (tmp->region));
            const size_t n = (size_t) tmp->width * tmp->height;
            std::memcpy (tmp->luma, lp->preview.luma, std::min (n, (size_t) kPreviewBytes));
            MemoryBarrier();
            const uint64_t s2 = *seqPtr;
            if (s1 == s2)
            {
                lastSeq = s1;
                if (n == 0 || n > (size_t) kPreviewBytes)
                    return false;                   // taken away: the caller keeps the last one that was whole
                dst.seq     = s1;
                dst.frameMs = tmp->frameMs;
                dst.width   = tmp->width;
                dst.height  = tmp->height;
                std::memcpy (dst.region, tmp->region, sizeof (dst.region));
                std::memcpy (dst.luma, tmp->luma, n);
                return true;
            }
            YieldProcessor();
        }
       #else
        (void) dst; (void) lastSeq;
       #endif
        return false;
    }

    bool writePrecision (const PosePrecisionBlock& src) noexcept
    {
        SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! isWritable || ! hasPrecision) return false;
       #ifdef _WIN32
        volatile uint64_t* seqPtr = &lp->precision.seq;
        const uint64_t wseq = (*seqPtr & ~1ull) + 1ull;
        *seqPtr = wseq;
        MemoryBarrier();
        PosePrecisionBlock copy = src;
        copy.seq   = wseq;
        copy.magic = kPrecisionMagic;
        std::memcpy (&lp->precision, &copy, sizeof (PosePrecisionBlock));
        MemoryBarrier();
        *seqPtr = wseq + 1ull;
        return true;
       #else
        (void) src;
        return false;
       #endif
    }

    bool readPrecision (PosePrecisionBlock& dst) const noexcept
    {
        const SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! hasPrecision || lp->magic != kMagic || lp->version != kVersion)
            return false;
       #ifdef _WIN32
        volatile const uint64_t* seqPtr = &lp->precision.seq;
        for (int attempt = 0; attempt < 8; ++attempt)
        {
            const uint64_t s1 = *seqPtr;
            if (s1 == 0ull) return false;
            if ((s1 & 1ull) != 0ull) { YieldProcessor(); continue; }
            MemoryBarrier();
            PosePrecisionBlock tmp;
            std::memcpy (&tmp, &lp->precision, sizeof (PosePrecisionBlock));
            MemoryBarrier();
            if (*seqPtr == s1 && tmp.magic == kPrecisionMagic)
            {
                dst = tmp;
                return true;
            }
            YieldProcessor();
        }
       #else
        (void) dst;
       #endif
        return false;
    }

    bool writeRoomVision (const RoomVisionBlock& src) noexcept
    {
        SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! isWritable || ! hasRoomVision) return false;
       #ifdef _WIN32
        volatile uint64_t* seqPtr = &lp->roomVision.seq;
        const uint64_t wseq = (*seqPtr & ~1ull) + 1ull;
        *seqPtr = wseq;
        MemoryBarrier();
        RoomVisionBlock copy = src;
        copy.seq   = wseq;
        copy.magic = kRoomVisionMagic;
        std::memcpy (&lp->roomVision, &copy, sizeof (RoomVisionBlock));
        MemoryBarrier();
        *seqPtr = wseq + 1ull;
        return true;
       #else
        (void) src;
        return false;
       #endif
    }

    bool readRoomVision (RoomVisionBlock& dst) const noexcept
    {
        const SharedLayout* lp = layout.load (std::memory_order_acquire);
        if (lp == nullptr || ! hasRoomVision || lp->magic != kMagic || lp->version != kVersion)
            return false;
       #ifdef _WIN32
        volatile const uint64_t* seqPtr = &lp->roomVision.seq;
        for (int attempt = 0; attempt < 8; ++attempt)
        {
            const uint64_t s1 = *seqPtr;
            if (s1 == 0ull) return false;
            if ((s1 & 1ull) != 0ull) { YieldProcessor(); continue; }
            MemoryBarrier();
            RoomVisionBlock tmp;
            std::memcpy (&tmp, &lp->roomVision, sizeof (RoomVisionBlock));
            MemoryBarrier();
            if (*seqPtr == s1 && tmp.magic == kRoomVisionMagic)
            {
                dst = tmp;
                return true;
            }
            YieldProcessor();
        }
       #else
        (void) dst;
       #endif
        return false;
    }

private:
    void*                      mapHandle     = nullptr;
    std::atomic<SharedLayout*> layout { nullptr };
    bool                       isWritable    = false;
    bool                       hasPreview    = false;
    bool                       hasPrecision  = false;   // the file is long enough for it
    bool                       hasRoomVision = false;
    std::atomic<uint32_t>      lockId { 0u };           // which lock belongs to the file (LockName); it lies in what was padding
    std::string                path;
};

#ifdef _WIN32
// Finds ClearXtcTracker.exe next to the loaded ClearXTC.vst3 module (or build output folders during dev/test).
inline std::wstring findTrackerExePath()
{
    HMODULE hm = nullptr;
    if (! GetModuleHandleExW (GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                              reinterpret_cast<LPCWSTR> (&findTrackerExePath), &hm))
        return {};
    wchar_t modPath[MAX_PATH * 4] = {};
    const DWORD len = GetModuleFileNameW (hm, modPath, (DWORD) (sizeof (modPath) / sizeof (wchar_t)));
    if (len == 0)
        return {};
    const std::filesystem::path here (modPath);
    const auto dir = here.parent_path();

    // 1. Same directory as LucidField.vst3 / LucidField.exe (deployed bundle, Release ZIP & Release build)
    const std::filesystem::path candidates[] = {
        dir / L"LucidFieldTracker.exe",
        dir / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe",
        dir.parent_path() / L"VST3" / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe",
        dir.parent_path() / L"LucidFieldTracker.exe",
        dir.parent_path().parent_path() / L"Release" / L"LucidFieldTracker.exe",
        dir.parent_path().parent_path().parent_path() / L"Release" / L"LucidFieldTracker.exe",
        dir / L"ClearXtcTracker.exe",
        dir.parent_path().parent_path() / L"Release" / L"ClearXtcTracker.exe"
    };
    for (const auto& c : candidates)
    {
        std::error_code ec;
        if (std::filesystem::exists (c, ec))
            return c.wstring();
    }
    return {};
}

inline void syncTrackerAutostartRegistry (bool enable, const std::wstring& exePath)
{
    // Never touch user HKCU Run registry during unit tests
    char envBuf[64] = {};
    if (GetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", envBuf, sizeof (envBuf)) > 0
        || GetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", envBuf, sizeof (envBuf)) > 0
        || GetEnvironmentVariableA ("LUCIDFIELD_MYEARS_FILE", envBuf, sizeof (envBuf)) > 0
        || GetEnvironmentVariableA ("LUCIDFIELD_SIGNAL_DIR", envBuf, sizeof (envBuf)) > 0)
        return;

    HKEY hk = nullptr;
    if (RegOpenKeyExW (HKEY_CURRENT_USER, L"Software\\Microsoft\\Windows\\CurrentVersion\\Run",
                       0, KEY_SET_VALUE, &hk) != ERROR_SUCCESS)
        return;
    RegDeleteValueW (hk, L"ClearXTC Tracker");
    if (enable && ! exePath.empty())
    {
        const std::wstring cmd = L"\"" + exePath + L"\" --background";
        RegSetValueExW (hk, L"LucidField Tracker", 0, REG_SZ,
                        reinterpret_cast<const BYTE*> (cmd.c_str()),
                        (DWORD) ((cmd.size() + 1) * sizeof (wchar_t)));
    }
    else
    {
        RegDeleteValueW (hk, L"LucidField Tracker");
    }
    RegCloseKey (hk);
}

inline bool isTrackerAliveInShm (const HeadTrackSharedMap& shm, bool acceptIdleOffStatus = false) noexcept
{
    PoseBlock pose {};
    const int64_t now = nowEpochMs();
    if (! shm.readPose (pose) || pose.heartbeatMs <= 0 || (now - pose.heartbeatMs) >= 1800)
        return false;
    if (acceptIdleOffStatus)
        return pose.trackerPid != 0;
    return pose.status != kStatusOff;
}

inline bool ensureTrackerProcessState (bool shouldRun, const HeadTrackSharedMap& shm,
                                       bool acceptIdleOffStatus = false, bool suppressSpawn = false)
{
    // Never touch HKCU\Run or spawn live background tracker processes during unit tests or build-time VST3 scanners
    char envBuf[64] = {};
    if (GetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", envBuf, sizeof (envBuf)) > 0
        || GetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", envBuf, sizeof (envBuf)) > 0
        || GetEnvironmentVariableA ("LUCIDFIELD_MYEARS_FILE", envBuf, sizeof (envBuf)) > 0
        || GetEnvironmentVariableA ("LUCIDFIELD_SIGNAL_DIR", envBuf, sizeof (envBuf)) > 0)
        return true;

    {
        wchar_t hostMod[MAX_PATH * 2] = {};
        if (GetModuleFileNameW (nullptr, hostMod, (DWORD) (sizeof (hostMod) / sizeof (hostMod[0]))) > 0)
        {
            std::wstring fn = std::filesystem::path (hostMod).filename().wstring();
            for (wchar_t& c : fn)
                if (c >= L'A' && c <= L'Z') c = (wchar_t) (c - L'A' + L'a');
            if (fn == L"juce_vst3_helper.exe" || fn == L"vst3validator.exe" || fn == L"pluginval.exe")
                return true;
        }
    }

    const auto exe = findTrackerExePath();
    syncTrackerAutostartRegistry (shouldRun, exe);
    if (! shouldRun || suppressSpawn)
        return true;   // tracker observes control.enabled == 0 in shared memory, releases camera, and stays resident or exits cleanly

    if (isTrackerAliveInShm (shm, acceptIdleOffStatus))
        return true;   // already alive (including camera-off idle tray/updater daemon when acceptIdleOffStatus == true)

    if (exe.empty())
        return false;

    std::wstring cmd = L"\"" + exe + L"\" --background";
    STARTUPINFOW si {};
    si.cb = sizeof (si);
    PROCESS_INFORMATION pi {};
    if (! CreateProcessW (exe.c_str(), cmd.data(), nullptr, nullptr, FALSE,
                          CREATE_NO_WINDOW | DETACHED_PROCESS, nullptr, nullptr, &si, &pi))
        return false;
    CloseHandle (pi.hThread);
    CloseHandle (pi.hProcess);
    return true;
}

// Lightweight zero-LED COM moniker friendly-name enumerator for UI camera dropdown when ClearXtcTracker is off.
// Uses only ole32/oleaut32 (already linked by JUCE) and never opens or powers on any webcam hardware!
inline std::vector<std::string> listSystemVideoCameraNames()
{
    std::vector<std::string> names;
    struct MinimalCreateDevEnum : public IUnknown
    {
        virtual HRESULT STDMETHODCALLTYPE CreateClassEnumerator (REFCLSID clsidDeviceClass, IEnumMoniker** ppEnumMoniker, DWORD dwFlags) = 0;
    };
    static const GUID kClsidSystemDeviceEnum        = { 0x62BE5D10, 0x60EB, 0x11d0, { 0xBD, 0x3B, 0x00, 0xA0, 0xC9, 0x11, 0xCE, 0x86 } };
    static const GUID kIidCreateDevEnum             = { 0x29840822, 0x5B84, 0x11d0, { 0xBD, 0x3B, 0x00, 0xA0, 0xC9, 0x11, 0xCE, 0x86 } };
    static const GUID kClsidVideoInputDeviceCategory= { 0x860BB310, 0x5D01, 0x11d0, { 0xBD, 0x3B, 0x00, 0xA0, 0xC9, 0x11, 0xCE, 0x86 } };
    static const GUID kIidPropertyBag               = { 0x55272A00, 0x42CB, 0x11CE, { 0x81, 0x35, 0x00, 0xAA, 0x00, 0x4B, 0xB8, 0x51 } };

    const HRESULT hrCo = CoInitializeEx (nullptr, COINIT_APARTMENTTHREADED);
    MinimalCreateDevEnum* devEnum = nullptr;
    if (SUCCEEDED (CoCreateInstance (kClsidSystemDeviceEnum, nullptr, CLSCTX_INPROC_SERVER, kIidCreateDevEnum, reinterpret_cast<void**> (&devEnum)))
        && devEnum != nullptr)
    {
        IEnumMoniker* enumMon = nullptr;
        if (devEnum->CreateClassEnumerator (kClsidVideoInputDeviceCategory, &enumMon, 0) == S_OK && enumMon != nullptr)
        {
            IMoniker* mon = nullptr;
            ULONG fetched = 0;
            while (enumMon->Next (1, &mon, &fetched) == S_OK && mon != nullptr)
            {
                IPropertyBag* bag = nullptr;
                if (SUCCEEDED (mon->BindToStorage (nullptr, nullptr, kIidPropertyBag, reinterpret_cast<void**> (&bag))) && bag != nullptr)
                {
                    VARIANT var;
                    VariantInit (&var);
                    if (SUCCEEDED (bag->Read (L"FriendlyName", &var, nullptr)) && var.vt == VT_BSTR && var.bstrVal != nullptr)
                    {
                        const auto nm = toUtf8 (var.bstrVal);
                        if (! nm.empty() && std::find (names.begin(), names.end(), nm) == names.end())
                            names.push_back (nm);
                    }
                    VariantClear (&var);
                    bag->Release();
                }
                mon->Release();
                if ((int) names.size() >= kMaxCameras)
                    break;
            }
            enumMon->Release();
        }
        devEnum->Release();
    }
    if (SUCCEEDED (hrCo))
        CoUninitialize();
    return names;
}
#endif

} // namespace xtc::ht
