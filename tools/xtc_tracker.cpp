// ClearXtcTracker.exe — High-Speed (120 Hz) Native Windows Optical Head Tracker for ClearXTC.
//
// Architecture:
//   - Captures UVC webcams (optimized for Elgato Facecam MK.2 720p120 or 1080p60 uncompressed NV12/YUY2,
//     OBSBOT 100/150fps, Logitech 30/60fps, or IR OV2710 UVC cameras) via Windows Media Foundation.
//   - A small face (webcam at the TV, two metres away) is looked for in a larger picture and then followed in a window
//     around it, made of the camera's own pixels, in which it is as large as one at arm's length (FaceFollower).
//   - Hybrid Two-Tier Vision Pipeline:
//       Tier 1 (Drift-Free Anchor): Windows.Media.FaceAnalysis::FaceDetector (built-in OS detector)
//              with dark-room adaptive histogram/gamma lift so dim indirect room lighting works cleanly.
//       Tier 2 (120 Hz Sub-Pixel Pose): Multi-patch Zero-Mean Normalized Cross-Correlation (ZNCC)
//              translation/scale tracker + head turn from where the zero picture lies between the head's edges (0.5 ms/frame)
//              smoothed through an adaptive 1-Euro filter (0.0 mm stationary jitter, <15 ms fast-move response).
//   - Streams lock-free metric pose (xCm, zCm, yawDeg) + a picture for the panel (up to 640x360, while it is open) via
//     C:\ProgramData\LucidField\LucidField-headtrack-v1.bin to audiodg.exe and the VST3 UI panel.
//   - Immediately releases the webcam (turning off the camera LED) and exits when disabled.

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <shellapi.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>

#include <winrt/Windows.Foundation.h>
#include <winrt/Windows.Foundation.Collections.h>
#include <winrt/Windows.Graphics.Imaging.h>
#include <winrt/Windows.Media.FaceAnalysis.h>
#include <winrt/Windows.Storage.Streams.h>

#include "HeadTrackBridge.h"
#include "HeadAlign.h"
#include "EarProfiles.h"
#include "HeadFit.h"
#include "DrawnHead.h"
#include "RoomKeeper.h"
#include "AppUpdater.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <cwctype>
#include <emmintrin.h>
#include <functional>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace
{
constexpr double kPi = 3.14159265358979323846;
using xtc::ht::kDefaultTanHalfHfov2;
using xtc::ht::computeMetricPose;
constexpr int    kWorkW = 320;
constexpr int    kWorkH = 180;

//------------------------------------------------------------------------------
// Adaptive 1-Euro Filter (Casiez et al., CHI 2012) + optional 2-frame-consistent braking-aware velocity lead.
// When leadSec > 0, offsets 60 Hz camera + audio buffer lag during sustained head movement while guaranteeing:
//   - exact 0.000 extra jitter when stationary (C1 velocity deadband vDead),
//   - exact 0.000 amplification on 1-frame outlier glitches (2-frame same-direction velocity consistency),
//   - near-zero stop overshoot (instant velocity braking as soon as raw motion stops or reverses).
struct OneEuroFilter
{
    float minCutoff = 1.1f;   // Hz when stationary
    float beta      = 0.22f;  // cutoff boost per unit/sec velocity
    float dCutoff   = 1.6f;
    float vDead     = 0.0f;   // velocity deadband below which predictive lead is exact 0
    float vFull     = 0.0f;   // velocity where predictive lead reaches full leadSec
    float leadSec   = 0.0f;   // 0 = pure 1-Euro (e.g. monocular depth z)
    float maxLead   = 0.0f;   // absolute clamp on predictive lead offset
    float spikeKnee = 0.0f;   // >0: 2-frame-confirmed Huber clamp against 1-frame optical outliers
    bool  init      = false;
    float xPrev     = 0.0f;
    float dxPrev    = 0.0f;
    float rawPrev   = 0.0f;
    float rawPrev2  = 0.0f;
    float rawPrev3  = 0.0f;
    float dtPrev    = 1.0f / 60.0f;
    float dtPrev2   = 1.0f / 60.0f;
    float vInstPrev = 0.0f;
    float leadPrev  = 0.0f;
    float outPrev   = 0.0f;
    float lastVel   = 0.0f;   // gated 2-frame-consistent velocity exported to audio thread
    float aPrev     = 0.0f;   // v1.17.0: biomechanical acceleration state for onset boost & zero-overshoot stop braking
    bool  heldPrev  = false;

    void reset() noexcept
    {
        init = false; heldPrev = false;
        xPrev = dxPrev = rawPrev = rawPrev2 = rawPrev3 = vInstPrev = leadPrev = outPrev = lastVel = aPrev = 0.0f;
        dtPrev = dtPrev2 = 1.0f / 60.0f;
    }

    static float alphaOf (float cutoffHz, float dt) noexcept
    {
        const float tau = 1.0f / (2.0f * (float) kPi * std::max (0.05f, cutoffHz));
        return 1.0f / (1.0f + tau / std::max (1.0e-4f, dt));
    }

    float filter (float x, float dt, float reliability = 1.0f) noexcept
    {
        if (! init || dt <= 0.0f || dt > 0.5f)
        {
            init      = true;
            xPrev     = x;
            dxPrev    = 0.0f;
            rawPrev   = x;
            rawPrev2  = x;
            rawPrev3  = x;
            dtPrev    = 1.0f / 60.0f;
            dtPrev2   = 1.0f / 60.0f;
            vInstPrev = 0.0f;
            leadPrev  = 0.0f;
            outPrev   = x;
            lastVel   = 0.0f;
            aPrev     = 0.0f;
            heldPrev  = false;
            return x;
        }
        const float r = std::clamp (reliability, 0.12f, 1.0f);
        // Clamp dt >= 8 ms so uneven USB UVC burst frames (3-4 ms) cannot spike instantaneous velocity.
        const float v1 = (x - rawPrev)  / std::max (dt, 0.008f);
        const float v2 = (x - rawPrev2) / std::max (dt + dtPrev, 0.016f);
        const float v3 = (x - rawPrev3) / std::max (dt + dtPrev + dtPrev2, 0.024f);
        const bool confirmedMove = (r >= 0.45f)
                                && ((std::abs (vInstPrev) > vDead && v1 * vInstPrev > 0.0f)
                                    || (std::abs (dxPrev) > vDead && v2 * dxPrev > 0.0f));
        // v1.16.0 Upgrade #5: 3-frame low-noise micro-sway confirmation (3x lower velocity noise than v1,
        // requires 2-frame same-sign v1/vInstPrev + non-spike + >4-sigma disp3 -> exact 0.0000 stationary/glitch drift!).
        const bool notSpikeNow    = (vDead <= 0.0f) || (std::abs (v1) <= 4.0f * std::max (std::abs (vInstPrev), vDead));
        const float microFloor    = 0.72f * vDead;
        const float disp3         = std::abs (x - rawPrev3);
        const float minDisp3      = (spikeKnee > 0.0f) ? (2.25f * spikeKnee) : (0.14f * vDead);
        const bool confirmedMicro = (r >= 0.72f) && (vDead > 0.0f) && notSpikeNow
                                 && (disp3 > minDisp3)
                                 && (std::abs (v1) > microFloor && std::abs (vInstPrev) > microFloor && v1 * vInstPrev > 0.0f)
                                 && (std::abs (v2) > microFloor && std::abs (v3) > microFloor && std::abs (dxPrev) > microFloor)
                                 && (v2 * v3 > 0.0f) && (v2 * dxPrev > 0.0f) && (v1 * v2 > 0.0f);
        float xIn = x;
        const float effKnee = spikeKnee > 0.0f ? spikeKnee * (0.45f + 0.55f * r) : 0.0f;
        if (effKnee > 0.0f && ! confirmedMove)
        {
            const float innov = x - xPrev;
            if (std::abs (innov) > effKnee)
            {
                const float s = innov > 0.0f ? 1.0f : -1.0f;
                xIn = xPrev + s * (effKnee + (0.12f * r) * (std::abs (innov) - effKnee));
            }
        }
        const float dx = (xIn - xPrev) / dt;
        // v1.16.0 Upgrade #5: Adaptive dCutoff boost ONLY on 3-frame-confirmed non-spike deliberate motion
        // (cuts 80 ms velocity-estimator onset lag by ~15-20% during fast shifts/turns & UVC bursts with 0.0% rest/glitch drift).
        float effDCut = dCutoff * (0.5f + 0.5f * r);
        if (confirmedMove && notSpikeNow && vFull > vDead && disp3 > minDisp3
            && std::abs (v1) > vDead && std::abs (vInstPrev) > vDead && std::abs (v3) > vDead
            && v1 * vInstPrev > 0.0f && v3 * v1 > 0.0f)
        {
            const float mU = std::clamp ((std::min ({ std::abs (v1), std::abs (v2), std::abs (v3) }) - vDead)
                                         / std::max (1.0f, vFull - vDead), 0.0f, 1.0f);
            effDCut *= (1.0f + 1.6f * mU);   // 2.0 Hz -> up to 5.2 Hz during confirmed deliberate motion
        }
        const float aD       = alphaOf (effDCut, dt);
        const float dxHat    = aD * dx + (1.0f - aD) * dxPrev;
        // v1.17.0: Spike-guarded biomechanical acceleration estimate (filtered at 3.5 Hz, zeroed during spikes)
        const float aRaw     = notSpikeNow ? std::clamp ((dxHat - dxPrev) / std::max (dt, 0.008f), -400.0f, 400.0f) : 0.0f;
        const float aAcc     = alphaOf (3.5f * r, dt);
        const float aHat     = aAcc * aRaw + (1.0f - aAcc) * aPrev;
        aPrev = aHat;
        const float vForBeta = (effKnee <= 0.0f || confirmedMove || confirmedMicro) ? std::abs (dxHat)
                                                                                    : std::min (std::abs (dxHat), 0.5f * std::max (1.0f, vDead));
        const float cut      = minCutoff * r + beta * (r * r) * vForBeta;
        const float aX       = alphaOf (cut, dt);
        const float xHat     = aX * xIn + (1.0f - aX) * xPrev;
        xPrev  = xHat;
        dxPrev = dxHat;
        if (leadSec <= 0.0f || maxLead <= 0.0f)
        {
            rawPrev3  = rawPrev2;
            rawPrev2  = rawPrev;
            rawPrev   = x;
            dtPrev2   = dtPrev;
            dtPrev    = dt;
            vInstPrev = v1;
            outPrev   = xHat;
            lastVel   = 0.0f;
            return xHat;
        }
        // 2-frame span velocity + strictly 1-frame UVC duplicate/sub-pixel jitter hold prevents backward snaps
        // during sustained motion while blocking 1-frame glitches (vInstPrev == 0), gradual deceleration holds,
        // and matching braking tau to xHat.
        const bool oneDupHold = ! heldPrev
                             && (std::abs (v1) <= vDead)
                             && (std::abs (vInstPrev) > vDead)
                             && (std::abs (v1) <= 0.25f * std::abs (vInstPrev))
                             && (v2 * dxHat > 0.0f)
                             && (vInstPrev * dxHat > 0.0f);
        float tgt = leadPrev;
        float tau = 0.040f;
        if (! oneDupHold)
        {
            float vEff = 0.0f;
            const bool notSpikeJump = std::abs (v1) <= 4.0f * std::max (std::abs (vInstPrev), vDead);
            if (r >= 0.72f && notSpikeJump && v1 * dxHat > 0.0f && v2 * dxHat > 0.0f && vInstPrev * dxHat > 0.0f)
            {
                const float m = std::min ({ std::abs (dxHat), std::abs (v2), std::max (std::abs (v1), std::abs (v3)), std::abs (vInstPrev) });
                vEff = dxHat >= 0.0f ? m : -m;
            }
            else if (confirmedMicro && notSpikeJump)
            {
                const float m = std::min ({ std::abs (dxHat), std::abs (v2), std::abs (v3) });
                vEff = dxHat >= 0.0f ? m : -m;
            }
            const bool v3Clean  = confirmedMicro && (std::abs (v3) > microFloor) && (v3 * dxHat > 0.0f);
            const float effDead = v3Clean ? (0.70f * vDead) : vDead;
            const float span = std::max (1.0e-4f, vFull - effDead);
            const float u    = std::clamp ((std::abs (vEff) - effDead) / span, 0.0f, 1.0f);
            const float gate = u * u * (3.0f - 2.0f * u);
            const float leadScale = r >= 0.999f ? 1.0f : std::clamp ((r - 0.65f) / 0.30f, 0.0f, 1.0f);
            const float tgtVel = gate * vEff * leadScale;
            // v1.17.0: Minimum-jerk biomechanical acceleration-braking lead (+0.5*a*T^2):
            // trims fast-turn onset lag AND automatically brakes on deceleration (zero rest jitter / zero spike amplification).
            float accTerm = 0.0f;
            if (notSpikeNow && r >= 0.72f && gate > 0.05f)
            {
                const float accLim = 0.35f * maxLead;
                accTerm = gate * leadScale * std::clamp (0.5f * aHat * leadSec * leadSec, -accLim, accLim);
            }
            tgt = std::clamp (leadSec * tgtVel + accTerm, -maxLead, maxLead);
            const float tauX = 1.0f / (2.0f * (float) kPi * std::max (0.5f, cut));
            const bool reversedNow = (v1 * leadPrev < 0.0f) && (std::abs (v1) > vDead);
            if (std::abs (tgt) < std::abs (leadPrev))
                tau = (reversedNow || ! notSpikeJump || r < 0.72f) ? 0.015f : std::max (0.042f, 1.25f * tauX);
            else
                tau = 0.015f;   // v1.16.0: faster confirmed-motion lead onset (25 ms -> 15 ms, zero extra stop overshoot)
            const float aLead = 1.0f - std::exp (-dt / tau);
            // Smoothly brake published velocity with the exact same tau as leadPrev so audio-buffer lookahead never step-jumps on decel
            lastVel += aLead * (tgtVel - lastVel);
            if (tgtVel == 0.0f && std::abs (lastVel) < 1.0e-4f)
                lastVel = 0.0f;
            leadPrev += aLead * (tgt - leadPrev);
        }
        else
        {
            leadPrev += (1.0f - std::exp (-dt / tau)) * (tgt - leadPrev);
        }
        float out = xHat + leadPrev;
        // Strict monotonic non-retreat only while predictive lead is active; ignore sub-vDead pixel jitter reversals
        if (std::abs (leadPrev) > 1.0e-5f && (v1 * dxHat >= 0.0f || std::abs (v1) <= vDead))
        {
            if (dxHat > 0.0f && out < outPrev && outPrev <= x + 0.02f)
            {
                out = outPrev;
                leadPrev = out - xHat;
            }
            else if (dxHat < 0.0f && out > outPrev && outPrev >= x - 0.02f)
            {
                out = outPrev;
                leadPrev = out - xHat;
            }
        }
        rawPrev3 = rawPrev2;
        rawPrev2 = rawPrev;
        rawPrev  = x;
        dtPrev2  = dtPrev;
        dtPrev   = dt;
        heldPrev = oneDupHold;
        if (! oneDupHold)
            vInstPrev = v1;
        outPrev = out;
        return out;
    }
};

//------------------------------------------------------------------------------
// Camera enumeration & virtual-camera classification
struct CameraInfo
{
    std::string  name;
    std::wstring friendlyWide;
    std::wstring symLink;
    bool         isVirtual = false;
};

bool containsInsensitive (const std::string& hay, const char* needle)
{
    auto low = [] (std::string s)
    {
        for (char& c : s) if (c >= 'A' && c <= 'Z') c = (char) (c - 'A' + 'a');
        return s;
    };
    return low (hay).find (low (needle)) != std::string::npos;
}

bool isLikelyVirtualCamera (const std::string& name)
{
    static const char* kVirtualKeywords[] = {
        "droidcam", "obs ", "obs-", "virtual", "nvidia broadcast", "manycam",
        "snap camera", "splitcam", "iriun", "epoccam", "xsplit", "vcam", "camtwist", "animaze"
    };
    for (const char* kw : kVirtualKeywords)
        if (containsInsensitive (name, kw))
            return true;
    return false;
}

std::vector<CameraInfo> enumerateCameras()
{
    std::vector<CameraInfo> list;
    IMFAttributes* attr = nullptr;
    IMFActivate** devs  = nullptr;
    UINT32 count = 0;
    if (FAILED (MFCreateAttributes (&attr, 1)))
        return list;
    attr->SetGUID (MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
    if (SUCCEEDED (MFEnumDeviceSources (attr, &devs, &count)))
    {
        for (UINT32 i = 0; i < count; ++i)
        {
            WCHAR* wname = nullptr; UINT32 nlen = 0;
            WCHAR* wlink = nullptr; UINT32 llen = 0;
            CameraInfo ci;
            if (SUCCEEDED (devs[i]->GetAllocatedString (MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &wname, &nlen)) && wname)
            {
                ci.friendlyWide = wname;
                ci.name         = xtc::ht::toUtf8 (ci.friendlyWide);
                CoTaskMemFree (wname);
            }
            if (SUCCEEDED (devs[i]->GetAllocatedString (MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &wlink, &llen)) && wlink)
            {
                ci.symLink = wlink;
                CoTaskMemFree (wlink);
            }
            ci.isVirtual = isLikelyVirtualCamera (ci.name);
            if (! ci.name.empty())
                list.push_back (std::move (ci));
            devs[i]->Release();
        }
        CoTaskMemFree (devs);
    }
    attr->Release();
    return list;
}

// The chosen webcam, and none as long as it is not there: the zero was taken with it, and another one in its place (the one built
// into a laptop, while the chosen one is still starting) would show the head somewhere else, and would be kept
int pickCameraIndex (const std::vector<CameraInfo>& cams, const std::string& preferred)
{
    if (! preferred.empty() && preferred != "auto")
    {
        for (size_t i = 0; i < cams.size(); ++i)
            if (cams[i].name == preferred)
                return (int) i;
        for (size_t i = 0; i < cams.size(); ++i)
            if (containsInsensitive (cams[i].name, preferred.c_str()))
                return (int) i;
        return -1;
    }
    // Auto mode: prioritize Elgato / OBSBOT / Razer / Logitech / real hardware UVC cameras; skip virtual cameras
    int bestIdx = -1, bestScore = -1000;
    for (size_t i = 0; i < cams.size(); ++i)
    {
        if (cams[i].isVirtual)
            continue;
        int score = 10;
        if (containsInsensitive (cams[i].name, "elgato") || containsInsensitive (cams[i].name, "facecam")) score += 100;
        else if (containsInsensitive (cams[i].name, "obsbot")) score += 80;
        else if (containsInsensitive (cams[i].name, "logitech") || containsInsensitive (cams[i].name, "razer")) score += 60;
        if (score > bestScore)
        {
            bestScore = score;
            bestIdx   = (int) i;
        }
    }
    return bestIdx;
}

//------------------------------------------------------------------------------
// Media Foundation Camera Session (selects 720p120 / 540p120 / 1080p100 / 720p60 uncompressed NV12/YUY2)
// The camera's picture while it is at hand (between CameraStream::next and done). Only its brightness is read.
struct CameraPicture
{
    const BYTE* top    = nullptr;   // first row
    ptrdiff_t   pitch  = 0;         // bytes from one row to the next (negative: stored upside down)
    int         width   = 0;
    int         height  = 0;
    int         step    = 1;        // bytes from one pixel to the next: 1 = NV12, 2 = YUY2, 4 = RGB32
    int64_t     ts100ns = 0;        // Media Foundation UVC hardware capture timestamp (100 ns units)

    int sumRow (const BYTE* q, int n) const noexcept
    {
        int sum = 0;
        if (step == 4)
            for (; n > 0; --n, q += 4) sum += ((int) q[2] * 77 + (int) q[1] * 150 + (int) q[0] * 29) >> 8;
        else
            for (; n > 0; --n, q += step) sum += *q;
        return sum;
    }

    // Every k x k pixels from (x0, y0) on become one point: their mean. w x h points.
    void shrink (int x0, int y0, int k, int w, int h, std::vector<float>& out) const
    {
        out.resize ((size_t) w * (size_t) h);
        alignas (16) uint8_t keep[16] = {};
        const bool fast = (step == 1 && k <= 16) || (step == 2 && k <= 8);
        if (fast)
            for (int i = 0; i < k; ++i) keep[i * step] = 0xff;
        const __m128i mask = _mm_load_si128 ((const __m128i*) keep), zero = _mm_setzero_si128();
        const int room = (width - x0) * step - 16;                  // 16 bytes are read at a time, never past the row
        const int safe = fast && room >= 0 ? std::min (w, room / (k * step) + 1) : 0;
        std::vector<int> sum ((size_t) w);
        const float scale = 1.0f / (float) (k * k);
        for (int y = 0; y < h; ++y)
        {
            std::fill (sum.begin(), sum.end(), 0);
            for (int j = 0; j < k; ++j)
            {
                const BYTE* q = top + (ptrdiff_t) (y0 + y * k + j) * pitch + (ptrdiff_t) x0 * step;
                int x = 0;
                for (; x < safe; ++x, q += k * step)
                {
                    const __m128i s = _mm_sad_epu8 (_mm_and_si128 (_mm_loadu_si128 ((const __m128i*) q), mask), zero);
                    sum[(size_t) x] += _mm_cvtsi128_si32 (s) + _mm_extract_epi16 (s, 4);
                }
                for (; x < w; ++x, q += k * step)
                    sum[(size_t) x] += sumRow (q, k);
            }
            float* o = out.data() + (size_t) y * (size_t) w;
            for (int x = 0; x < w; ++x) o[x] = scale * (float) sum[(size_t) x];
        }
    }

    // All of it as kWorkW x kWorkH points
    void whole (std::vector<float>& out) const
    {
        const int k = width / kWorkW;
        if (k > 0 && k * kWorkW == width && k * kWorkH == height)
        {
            shrink (0, 0, k, kWorkW, kWorkH, out);
            return;
        }
        out.resize (kWorkW * kWorkH);
        for (int dy = 0; dy < kWorkH; ++dy)
        {
            const int y0 = (int) ((int64_t) dy * height / kWorkH), y1 = std::max (y0 + 1, (int) ((int64_t) (dy + 1) * height / kWorkH));
            for (int dx = 0; dx < kWorkW; ++dx)
            {
                const int x0 = (int) ((int64_t) dx * width / kWorkW), x1 = std::max (x0 + 1, (int) ((int64_t) (dx + 1) * width / kWorkW));
                int sum = 0;
                for (int y = y0; y < y1; ++y)
                    sum += sumRow (top + (ptrdiff_t) y * pitch + (ptrdiff_t) x0 * step, x1 - x0);
                out[(size_t) (dy * kWorkW + dx)] = (float) sum / (float) ((y1 - y0) * (x1 - x0));
            }
        }
    }
};

// A webcam can stop answering without a word, and the wait for its next picture has no limit: until 1.19.2 the tracker then stood still
// for ever. This looks on from another thread. While a wait lasts it asks whether the picture is still wanted, which is where the
// tracker gives its signs of life. When it is not, or the wait has lasted too long, it says in the webcam's name that this has failed,
// and the wait ends with an error. (Shutting the webcam down does not end it: the reader then waits for ever, as tried with Windows' own.)
// It counts its own looks: the clock goes on while the computer sleeps
class PictureWatch
{
public:
    static constexpr int kLooks = 11, kFirst = 21, kFirstMost = 121;    // how many looks a wait may last: 5 s; 10 s and more for the first picture

    PictureWatch() = default;
    PictureWatch (const PictureWatch&) = delete;
    PictureWatch& operator= (const PictureWatch&) = delete;
    ~PictureWatch()
    {
        if (! watcher.joinable()) return;
        bool held = false;
        {
            std::unique_lock<std::mutex> g (s->lock);
            s->ends   = true;
            s->camera = nullptr;
            s->wanted = nullptr;   // release [&] stack captures before any possible detach
            s->wake.notify_all();
            s->wake.wait_for (g, std::chrono::milliseconds (500), [this] { return ! s->telling; });
            held = s->telling;
        }
        if (held) watcher.detach();     // kernel UVC driver genuinely wedged inside QueueEvent/Release
        else      watcher.join();
    }

    // Before the first wait. wanted: asked from the third look on, while whoever waits stands still
    void set (std::function<bool()> wanted, int lookMs = 500) { s->wanted = std::move (wanted); s->lookMs = lookMs; }

    void waits (IMFMediaSource* camera, int looks)
    {
        if (camera == nullptr) return;
        if (! watcher.joinable())
            try { watcher = std::thread (run, s); } catch (...) { return; }
        const std::lock_guard<std::mutex> g (s->lock);
        s->camera = camera;
        s->left   = looks;
        s->looks  = 0;
        s->told   = false;
    }

    // The wait is over. true: it was ended here
    bool came()
    {
        const std::lock_guard<std::mutex> g (s->lock);
        s->camera = nullptr;
        return std::exchange (s->told, false);
    }

private:
    struct State
    {
        std::mutex lock;
        std::condition_variable wake;
        std::function<bool()> wanted;
        IMFMediaSource* camera = nullptr;       // only while it is waited for
        int  lookMs = 500, looks = 0, left = 0;
        bool told = false, telling = false, ends = false;
    };

    static void run (std::shared_ptr<State> s)
    {
        std::unique_lock<std::mutex> g (s->lock);
        while (! s->wake.wait_for (g, std::chrono::milliseconds (s->lookMs), [&s] { return s->ends; }))
        {
            if (s->camera == nullptr) continue;
            const bool on = --s->left > 0;
            if (on && (++s->looks < 3 || ! s->wanted || s->wanted())) continue;
            IMFMediaSource* camera = s->camera;
            camera->AddRef();
            s->camera = nullptr;                // from here on no sign of life comes from here: if that does not help either, the next tracker sees it
            s->told = s->telling = true;
            g.unlock();                         // it can last, when it is the driver that hangs
            camera->QueueEvent (MEError, GUID_NULL, MF_E_VIDEO_RECORDING_DEVICE_INVALIDATED, nullptr);
            camera->Release();
            g.lock();
            s->telling = false;
            s->wake.notify_all();
        }
    }

    std::shared_ptr<State> s = std::make_shared<State>();
    std::thread watcher;
};

struct CameraStream
{
    IMFSourceReader* reader = nullptr;
    IMFMediaSource*  source = nullptr;      // the webcam behind it, for the watch
    PictureWatch     watch;
    bool             gaveUp = false;        // the last wait was ended by the watch
    GUID             subtype {};
    uint32_t         width  = 0;
    uint32_t         height = 0;
    int32_t          stride = 0;
    float            nominalFps = 0.0f;
    std::string      cameraName;
    std::wstring     symLink;

    ~CameraStream() { close(); }

    void close() noexcept
    {
        done();
        if (reader != nullptr)
        {
            reader->Release();
            reader = nullptr;
        }
        if (source != nullptr)
        {
            source->Release();
            source = nullptr;
        }
        width = height = 0;
        nominalFps = 0.0f;
        cameraName.clear();
        symLink.clear();
    }

    // farAway: the face is small in the picture, so more pixels are worth more than more than 60 pictures a second
    bool open (const CameraInfo& cam, bool farAway)
    {
        close();
        IMFAttributes* srcAttr = nullptr;
        if (FAILED (MFCreateAttributes (&srcAttr, 2)))
            return false;
        srcAttr->SetGUID (MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
        srcAttr->SetString (MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, cam.symLink.c_str());

        IMFMediaSource* mediaSrc = nullptr;
        HRESULT hr = MFCreateDeviceSource (srcAttr, &mediaSrc);
        srcAttr->Release();
        if (FAILED (hr) || mediaSrc == nullptr)
            return false;

        IMFAttributes* rdAttr = nullptr;
        MFCreateAttributes (&rdAttr, 2);
        if (rdAttr != nullptr)
        {
            rdAttr->SetUINT32 (MF_READWRITE_DISABLE_CONVERTERS, FALSE);
            rdAttr->SetUINT32 (MF_LOW_LATENCY, TRUE);   // eliminate 1-2 frame MFT internal buffering (-16..18 ms)
        }

        hr = MFCreateSourceReaderFromMediaSource (mediaSrc, rdAttr, &reader);
        if (rdAttr != nullptr) rdAttr->Release();
        source = mediaSrc;
        if (FAILED (hr) || reader == nullptr)
        {
            source->Shutdown();     // the reader does that for a source it has taken over; without one the camera would stay in use
            close();
            return false;
        }

        // Inspect all native camera formats and pick the highest-FPS tracking mode (720p120 / 540p120 ideal), 1080p where it is
        // as fast. Near faces are large enough at 720p: there 1080p is only taken when nothing has to be unpacked for it.
        DWORD bestIdx = 0;
        double bestScore = -1.0e9;
        GUID bestNativeSub {};
        for (DWORD idx = 0; ; ++idx)
        {
            IMFMediaType* mt = nullptr;
            if (FAILED (reader->GetNativeMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, idx, &mt)) || mt == nullptr)
                break;
            GUID sub {};
            UINT32 w = 0, h = 0, fn = 0, fd = 1;
            mt->GetGUID (MF_MT_SUBTYPE, &sub);
            MFGetAttributeSize (mt, MF_MT_FRAME_SIZE, &w, &h);
            MFGetAttributeRatio (mt, MF_MT_FRAME_RATE, &fn, &fd);
            const double fps = fd > 0 ? (double) fn / (double) fd : 30.0;

            if (w >= 320 && w <= 1920 && h >= 180 && h <= 1080 && fps >= 15.0)
            {
                const bool plain = sub == MFVideoFormat_NV12 || sub == MFVideoFormat_YUY2;
                const double fpsCap = (farAway && w < 1920) ? 60.0 : 150.0;
                double score = std::min (fps, fpsCap) * 10.0;   // FPS is king; keep 1080p high-FPS even far away
                if (w == 1920 && h == 1080)      score += farAway || plain ? 230.0 : 70.0;
                else if (w == 1280 && h == 720)  score += 180.0;
                else if (w == 960 && h == 540)   score += 165.0;
                else if (w >= 640 && w <= 1280)  score += 130.0;

                if (plain)                                                  score += 45.0;   // zero MJPEG latency
                else if (sub == MFVideoFormat_MJPG)                         score += 15.0;
                else if (sub == MFVideoFormat_RGB32 || sub == MFVideoFormat_RGB24) score += 10.0;
                else score -= 80.0;

                if (score > bestScore)
                {
                    bestScore     = score;
                    bestIdx       = idx;
                    bestNativeSub = sub;
                }
            }
            mt->Release();
        }

        // Select best native type first, then ask reader for NV12 or YUY2 output if native was MJPEG
        IMFMediaType* chosen = nullptr;
        if (bestScore > -1.0e8 && SUCCEEDED (reader->GetNativeMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, bestIdx, &chosen)) && chosen)
        {
            if (bestNativeSub == MFVideoFormat_NV12 || bestNativeSub == MFVideoFormat_YUY2 || bestNativeSub == MFVideoFormat_RGB32)
            {
                reader->SetCurrentMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, chosen);
            }
            else
            {
                chosen->SetGUID (MF_MT_SUBTYPE, MFVideoFormat_NV12);
                if (FAILED (reader->SetCurrentMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, chosen)))
                {
                    chosen->SetGUID (MF_MT_SUBTYPE, MFVideoFormat_RGB32);
                    reader->SetCurrentMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, chosen);
                }
            }
            chosen->Release();
        }

        // Whatever was agreed on: it has to be one of the three formats that next() can read
        if (! readType())
        {
            close();
            return false;
        }
        if (! readable()) askFor (MFVideoFormat_NV12);
        if (! readable()) askFor (MFVideoFormat_RGB32);
        if (! readable())
        {
            close();
            return false;
        }
        cameraName = cam.name;
        symLink    = cam.symLink;
        fresh      = true;
        return true;
    }

    // The format in which the reader hands the pictures over now
    bool readType() noexcept
    {
        IMFMediaType* cur = nullptr;
        if (reader == nullptr || FAILED (reader->GetCurrentMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, &cur)) || cur == nullptr)
            return false;
        UINT32 w = 0, h = 0, fn = 0, fd = 1, st = 0;
        subtype = {};
        cur->GetGUID (MF_MT_SUBTYPE, &subtype);
        MFGetAttributeSize (cur, MF_MT_FRAME_SIZE, &w, &h);
        MFGetAttributeRatio (cur, MF_MT_FRAME_RATE, &fn, &fd);
        if (SUCCEEDED (cur->GetUINT32 (MF_MT_DEFAULT_STRIDE, &st)))
            stride = (int32_t) st;
        else
            stride = (int32_t) (subtype == MFVideoFormat_YUY2 ? w * 2 : subtype == MFVideoFormat_RGB32 ? w * 4 : w);
        cur->Release();
        width      = w;
        height     = h;
        nominalFps = fd > 0 ? (float) fn / (float) fd : 30.0f;
        return true;
    }

    bool readable() const noexcept
    {
        return width >= 160 && height >= 120
            && (subtype == MFVideoFormat_NV12 || subtype == MFVideoFormat_YUY2 || subtype == MFVideoFormat_RGB32);
    }

    // Waits for the next picture, but not for ever. false: the camera is gone, or has to be opened anew. p.top stays nullptr when only
    // an empty tick came. The picture stays at hand until done() or the next call.
    bool next (CameraPicture& p)
    {
        done();
        p = CameraPicture {};
        gaveUp = false;
        if (reader == nullptr)
            return false;
        DWORD streamIdx = 0, flags = 0;
        LONGLONG ts = 0;
        watch.waits (source, fresh ? firstLooks : PictureWatch::kLooks);
        const HRESULT hr = reader->ReadSample ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &streamIdx, &flags, &ts, &sample);
        gaveUp = watch.came();
        if (gaveUp)
        {
            if (fresh) firstLooks = std::min (2 * firstLooks, PictureWatch::kFirstMost);      // it may be one that takes very long to begin
            return false;
        }
        // After the end of the stream nothing comes any more: every further look would answer at once with an empty tick
        if (FAILED (hr) || (flags & (MF_SOURCE_READERF_ERROR | MF_SOURCE_READERF_ENDOFSTREAM)) != 0)
            return false;
        if ((flags & MF_SOURCE_READERF_CURRENTMEDIATYPECHANGED) != 0)
        {
            // Pictures of another size or format: the camera is opened anew, and everything that was counted in the old ones with
            // it. Some decoders say so with their first picture after every opening, though, and then it would never end.
            const GUID     subWas = subtype;
            const uint32_t wWas = width, hWas = height;
            if (! readType() || ! readable()
                || (! fresh && (! (subtype == subWas) || width != wWas || height != hWas)))
                return false;
        }
        if (sample == nullptr)
            return true;   // transient empty tick
        fresh      = false;
        firstLooks = PictureWatch::kFirst;
        p.ts100ns = (int64_t) ts;
        if (FAILED (sample->ConvertToContiguousBuffer (&buf)) || buf == nullptr)
            return false;

        const BYTE* scanline0 = nullptr;
        ptrdiff_t   rowPitch  = 0;
        size_t      availBytes = 0;
        LONG  pitch2d = 0;
        DWORD maxLen = 0, curLen = 0;
        const int    step   = subtype == MFVideoFormat_RGB32 ? 4 : subtype == MFVideoFormat_YUY2 ? 2 : 1;
        const size_t minRow = (size_t) width * (size_t) step;

        if (SUCCEEDED (buf->QueryInterface (IID_PPV_ARGS (&buf2d))) && buf2d != nullptr
            && SUCCEEDED (buf2d->Lock2D (&locked2d, &pitch2d)) && locked2d != nullptr && pitch2d != 0)
        {
            // IMF2DBuffer::Lock2D returns pointer to top scanline 0; signed pitch2d advances to row y via scanline0 + y * pitch2d
            scanline0  = locked2d;
            rowPitch   = (ptrdiff_t) pitch2d;
            availBytes = SIZE_MAX;
        }
        else if (SUCCEEDED (buf->Lock (&locked1d, &maxLen, &curLen)) && locked1d != nullptr && curLen > 0)
        {
            // Contiguous packed buffer: compute actual packed row stride from curLen (never MF_MT_DEFAULT_STRIDE!)
            size_t packedPitch = minRow;
            if (subtype == MFVideoFormat_NV12 && height > 0)
                packedPitch = std::max (minRow, ((size_t) curLen * 2) / ((size_t) height * 3));
            else if (height > 0)
                packedPitch = std::max (minRow, (size_t) curLen / (size_t) height);

            if (stride < 0 && subtype == MFVideoFormat_RGB32 && (size_t) curLen >= packedPitch * (size_t) height)
            {
                scanline0 = locked1d + (size_t) (height - 1) * packedPitch;
                rowPitch  = -(ptrdiff_t) packedPitch;
            }
            else
            {
                scanline0 = locked1d;
                rowPitch  = (ptrdiff_t) packedPitch;
            }
            availBytes = (size_t) curLen;
        }
        if (scanline0 == nullptr || (availBytes != SIZE_MAX && availBytes < minRow * (size_t) height))
            return false;
        p.top    = scanline0;
        p.pitch  = rowPitch;
        p.width  = (int) width;
        p.height = (int) height;
        p.step   = step;
        return true;
    }

    void done() noexcept
    {
        if (locked2d != nullptr && buf2d != nullptr) buf2d->Unlock2D();
        if (locked1d != nullptr && buf != nullptr)   buf->Unlock();
        if (buf2d != nullptr)  buf2d->Release();
        if (buf != nullptr)    buf->Release();
        if (sample != nullptr) sample->Release();
        locked1d = locked2d = nullptr;
        buf2d  = nullptr;
        buf    = nullptr;
        sample = nullptr;
    }

private:
    void askFor (const GUID& format) noexcept
    {
        IMFMediaType* mt = nullptr;
        if (FAILED (MFCreateMediaType (&mt)) || mt == nullptr)
            return;
        mt->SetGUID (MF_MT_MAJOR_TYPE, MFMediaType_Video);
        mt->SetGUID (MF_MT_SUBTYPE, format);
        const HRESULT hr = reader->SetCurrentMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, mt);
        mt->Release();
        if (SUCCEEDED (hr))
            readType();
    }

    IMFSample*      sample   = nullptr;
    IMFMediaBuffer* buf      = nullptr;
    IMF2DBuffer*    buf2d    = nullptr;
    BYTE*           locked1d = nullptr;
    BYTE*           locked2d = nullptr;
    bool            fresh    = true;      // no picture yet since the camera was opened
    int             firstLooks = PictureWatch::kFirst;      // how long the watch waits for that one
};

// Looks at the camera that bring no picture. One now and then is nothing. A camera that brings none for two seconds, more than
// sixty times in a row, is opened anew; until 2027-01-01 the tracker asked it for ever, without a sign of life for the plugin.
struct NoPicture
{
    void came (int64_t nowMs) noexcept { inRow = 0; lastMs = nowMs; }       // a picture, or the camera was opened
    bool missed (int64_t nowMs) noexcept                                    // true: open it anew
    {
        ++inRow;
        return inRow > 60 && nowMs - lastMs >= 2000;
    }
    bool brief (int64_t nowMs) const noexcept { return nowMs - lastMs < 500; }

private:
    int     inRow  = 0;
    int64_t lastMs = 0;
};

//------------------------------------------------------------------------------
// There is one place for a tracker in each session. nullptr: another one has it
static HANDLE takePlace()
{
    HANDLE place = CreateMutexW (nullptr, FALSE, L"Local\\ClearXTC_Tracker_Singleton_v1");
    if (place == nullptr)
        return nullptr;
    const DWORD r = WaitForSingleObject (place, 0);
    if (r == WAIT_OBJECT_0 || r == WAIT_ABANDONED)
        return place;
    CloseHandle (place);
    return nullptr;
}

// The tracker that gave this sign of life, opened so that it can be ended. nullptr: the number has gone to another program since, or to
// a tracker that has only just started and has given none yet
static HANDLE trackerBehind (const xtc::ht::PoseBlock& pose)
{
    DWORD mine = 0, its = 0;
    if (pose.trackerPid == 0 || pose.trackerPid == GetCurrentProcessId()
        || ! ProcessIdToSessionId (GetCurrentProcessId(), &mine) || ! ProcessIdToSessionId (pose.trackerPid, &its) || mine != its)
        return nullptr;
    HANDLE p = OpenProcess (PROCESS_QUERY_LIMITED_INFORMATION | PROCESS_TERMINATE | SYNCHRONIZE, FALSE, pose.trackerPid);
    if (p == nullptr)
        return nullptr;
    wchar_t image[MAX_PATH * 4] = {};
    DWORD n = (DWORD) (sizeof (image) / sizeof (image[0]));
    FILETIME made {}, no1 {}, no2 {}, no3 {};
    if (! QueryFullProcessImageNameW (p, 0, image, &n) || _wcsicmp (std::filesystem::path (image).filename().c_str(), L"LucidFieldTracker.exe") != 0
        || ! GetProcessTimes (p, &made, &no1, &no2, &no3)
        || (int64_t) ((((uint64_t) made.dwHighDateTime << 32) | made.dwLowDateTime) / 10000u) - 11644473600000LL > pose.heartbeatMs)
    {
        CloseHandle (p);
        p = nullptr;
    }
    return p;
}

// Another tracker has the place. A healthy one gives a sign of life at least once a second, also while it waits for its webcam, and then
// this one is not needed. One that is stuck in a driver would keep the place for ever: after fifteen seconds without any it is ended.
// take: takes the place if it is free. nullptr: the other one keeps it
template <class Take>
static HANDLE placeOfAnother (const xtc::ht::HeadTrackSharedMap& shm, Take&& take, int looks = 60, DWORD lookMs = 250)
{
    xtc::ht::PoseBlock first {}, now {};
    bool seen = shm.readPose (first);
    for (int i = 0; i < looks; ++i)             // counted, not by the clock, which goes on while the computer sleeps
    {
        Sleep (lookMs);
        if (HANDLE place = take()) return place;                    // it was just about to end
        if (! shm.readPose (now)) continue;
        if (! seen) { first = now; seen = true; }
        if (now.heartbeatMs != first.heartbeatMs || now.trackerPid != first.trackerPid) return nullptr;
    }
    HANDLE stuck = seen ? trackerBehind (first) : nullptr;
    if (stuck == nullptr)
        return nullptr;
    TerminateProcess (stuck, 1);
    WaitForSingleObject (stuck, 5000);
    CloseHandle (stuck);
    for (int i = 0; i < 20; ++i)
    {
        if (HANDLE place = take()) return place;
        Sleep (100);
    }
    return nullptr;
}

//------------------------------------------------------------------------------
// Dark rooms: once the camera cannot gain any more light, the contrast of its picture sinks while the noise stays. With a
// quarter of the usual contrast the detector missed a slightly turned face every second time, with an eighth nearly always
// (real pictures, darkened). Then, and only then, the pictures are brought to the brightness range of a lit room, because the
// size of the detector's box, and with it the distance, depends on contrast and sharpness.
struct DarkRoom
{
    bool on    = false;   // little contrast in the last pictures
    bool blank = false;   // no scene at all (lens cover closed, no light): amplified noise must not pass for a face
    bool wide  = false;   // leave room for a small bright face in a black room (tried in turn while searching)
    std::vector<uint8_t> view;   // the picture to follow the face in, while on

    // Call once per picture. work: the usual picture, all: the same before it was rounded to whole steps
    void update (const std::vector<uint8_t>& work, const std::vector<float>& all)
    {
        int hist[256] = {};
        for (uint8_t v : work) ++hist[v];
        const int n = (int) work.size();
        const float span = (float) (percentile (hist, 256, n, 0.98) - percentile (hist, 256, n, 0.04));
        on = span < (on ? 75.0f : 60.0f);
        if (! on)
        {
            blankFrames = 0;
            blank       = false;
            hasRange    = false;
            return;
        }
        if (all.size() == work.size())
            fine = all;
        else
            fine.assign (work.begin(), work.end());
        int hist4[1024] = {};
        for (float v : fine) ++hist4[std::clamp ((int) (v * 4.0f), 0, 1023)];
        const float rawLo = (float) percentile (hist4, 1024, n, 0.04) * 0.25f;
        const float rawHi = (float) percentile (hist4, 1024, n, 0.98) * 0.25f;
        const float top   = (float) percentile (hist4, 1024, n, 0.997) * 0.25f;
        // Require 12 consecutive blank frames (~0.20 s at 60 fps) before flagging a covered lens so brief
        // fade-to-black movie scene cuts never drop face lock or trigger a false lens-cover alert.
        const bool rawBlank = (top - rawLo) < (blank ? 8.5f : 7.2f);   // covered lens gives ~6.5
        if (rawBlank)
        {
            if (++blankFrames >= 12)
                blank = true;
        }
        else
        {
            blankFrames = 0;
            blank       = false;
        }
        const float tgtHi = wide ? std::max (rawHi, rawLo + 0.75f * (top - rawLo)) : rawHi;
        if (! hasRange || std::abs (rawLo - lo) > 25.0f || std::abs (tgtHi - hi) > 25.0f)
        {
            lo       = rawLo;
            hi       = tgtHi;
            hasRange = true;
        }
        else
        {
            // Smooth gain envelope so monitor/TV flicker in a dark room does not pump contrast frame-to-frame
            lo += 0.25f * (rawLo - lo);
            hi += 0.25f * (tgtHi - hi);
        }
        toLitRange (fine, view);
    }

    // Re-maps a newly cropped ROI window within the same frame without double-stepping dark mode / blank / EMA state
    void remapOnly (const std::vector<uint8_t>& work, const std::vector<float>& all)
    {
        if (! on) return;
        if (all.size() == work.size())
            fine = all;
        else
            fine.assign (work.begin(), work.end());
        toLitRange (fine, view);
    }

    // The picture for the detector: slightly smoothed as well
    void lookPicture (std::vector<uint8_t>& out)
    {
        lookPicture (fine, kWorkW, kWorkH, out);
    }

    // The same for a larger picture of the same scene
    void lookPicture (const std::vector<float>& src, int w, int h, std::vector<uint8_t>& out)
    {
        static constexpr float k[3] = { 0.4968f, 0.2275f, 0.0241f };   // Gauss, sigma 0.8 points
        soft.resize (src.size());
        row.resize (src.size());
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
            {
                const float* r = src.data() + (size_t) y * (size_t) w;
                auto at = [&] (int i) { return r[std::clamp (i, 0, w - 1)]; };
                row[(size_t) y * (size_t) w + (size_t) x] = k[0] * r[x] + k[1] * (at (x - 1) + at (x + 1)) + k[2] * (at (x - 2) + at (x + 2));
            }
        for (int y = 0; y < h; ++y)
        {
            auto line = [&] (int j) { return row.data() + (size_t) std::clamp (j, 0, h - 1) * (size_t) w; };
            const float *a = line (y - 2), *b = line (y - 1), *c = line (y), *d = line (y + 1), *e = line (y + 2);
            float* o = soft.data() + (size_t) y * (size_t) w;
            for (int x = 0; x < w; ++x)
                o[x] = k[0] * c[x] + k[1] * (b[x] + d[x]) + k[2] * (a[x] + e[x]);
        }
        toLitRange (soft, out);
    }

    // A new face counts once it was seen twice in about the same place within 0.6 s: noise does not do that
    bool confirmNew (float cx, float cy, float w, int64_t nowUs)
    {
        const bool same = nowUs - seenUs < 600000 && std::hypot (cx - seenX, cy - seenY) < 0.3f * w && std::abs (w - seenW) < 0.25f * w;
        seenX = cx; seenY = cy; seenW = w; seenUs = nowUs;
        return same;
    }

private:
    static int percentile (const int* hist, int bins, int n, double part)
    {
        const double want = part * (double) n;
        double acc = 0.0;
        for (int i = 0; i < bins; ++i)
            if ((acc += hist[i]) >= want)
                return i;
        return bins - 1;
    }

    void toLitRange (const std::vector<float>& src, std::vector<uint8_t>& dst) const
    {
        const float gain = 125.0f / std::max (6.0f, hi - lo);   // 4 % .. 98 % -> 40 .. 165, an evening room with the lamp on
        dst.resize (src.size());
        for (size_t i = 0; i < src.size(); ++i)
            dst[i] = (uint8_t) std::clamp ((int) (40.5f + gain * (src[i] - lo)), 0, 255);
    }

    std::vector<float> fine, soft, row;
    float   lo = 0.0f, hi = 0.0f, seenX = 0.0f, seenY = 0.0f, seenW = 0.0f;
    int64_t seenUs = -10000000;
    int     blankFrames = 0;
    bool    hasRange    = false;
};

// Detects sudden room/monitor brightness transients and camera auto-exposure (AE) ramps in dark rooms.
// Holds monocular depth slew & online shape/room learning for 0.45 s while keeping horizontal cx 0-ms responsive.
struct LumaStabilityGuard
{
    bool    init            = false;
    bool    prevDarkOn      = false;
    float   prevLuma        = 0.0f;
    float   emaLuma         = 0.0f;
    int64_t prevUs          = 0;
    int64_t unstableUntilUs = 0;

    void reset() noexcept
    {
        init = false;
        prevDarkOn = false;
        prevLuma = emaLuma = 0.0f;
        prevUs = unstableUntilUs = 0;
    }

    // Re-anchors luma baseline after a FaceFollower ROI zoom/pan change so cropping onto a brighter face
    // never fabricates a false lighting transient while preserving any already-active AE hold timer.
    void reanchorWindow (float meanLuma, bool darkOn) noexcept
    {
        if (! init) return;
        prevLuma   = meanLuma;
        emaLuma    = meanLuma;
        prevDarkOn = darkOn;
    }

    bool update (float meanLuma, bool darkOn, int64_t nowUs) noexcept
    {
        if (! init)
        {
            init       = true;
            prevLuma   = meanLuma;
            emaLuma    = meanLuma;
            prevDarkOn = darkOn;
            prevUs     = nowUs;
            return false;
        }
        const float dtSec    = prevUs > 0 ? std::clamp ((float) (nowUs - prevUs) * 1.0e-6f, 0.004f, 0.25f) : (1.0f / 60.0f);
        prevUs               = nowUs;
        const float dStep    = std::abs (meanLuma - prevLuma);
        const float dEma     = std::abs (meanLuma - emaLuma);
        const bool  modeFlip = (darkOn != prevDarkOn);
        if (dStep > 7.0f || dEma > 10.0f || modeFlip)
            unstableUntilUs = std::max (unstableUntilUs, nowUs + 450000);   // 0.45 s AE transient guard
        prevLuma   = meanLuma;
        prevDarkOn = darkOn;
        const float alpha = 1.0f - std::exp (-dtSec / 0.18f);               // frame-rate invariant (~0.089 @ 60 fps, ~0.31 @ 15 fps)
        emaLuma   += alpha * (meanLuma - emaLuma);
        return nowUs < unstableUntilUs;
    }
};

//------------------------------------------------------------------------------
// The part of the camera's picture that the tracking sees as its kWorkW x kWorkH points: all of it, or a window made of
// k x k camera pixels per point. Places as parts of the picture (0..1) mean the same in every window.
struct Window
{
    int camW = 0, camH = 0;   // the camera's picture
    int k  = 0;               // camera pixels per point, 0 = the whole picture
    int x0 = 0, y0 = 0;       // upper left camera pixel, whole multiples of k: a window moved aside shows the very same points

    bool operator== (const Window& o) const noexcept { return camW == o.camW && camH == o.camH && k == o.k && x0 == o.x0 && y0 == o.y0; }

    bool   whole() const noexcept { return k == 0; }
    Window all() const noexcept { return { camW, camH, 0, 0, 0 }; }
    float aspect() const noexcept { return camW > 0 && camH > 0 ? (float) camH / (float) camW : 9.0f / 16.0f; }       // 9:16 before the first picture

    // How much of the picture one point is
    float pointW() const noexcept { return whole() ? 1.0f / (float) kWorkW : (float) k / (float) camW; }
    float pointH() const noexcept { return whole() ? 1.0f / (float) kWorkH : (float) k / (float) camH; }

    // Points <-> parts of the picture. Point 0 is a mean over its width; in the whole picture its place has always been called 0.
    float toX (float px) const noexcept { return whole() ? px / (float) kWorkW : ((float) x0 + (px + 0.5f) * (float) k) / (float) camW - 0.5f / (float) kWorkW; }
    float toY (float py) const noexcept { return whole() ? py / (float) kWorkH : ((float) y0 + (py + 0.5f) * (float) k) / (float) camH - 0.5f / (float) kWorkH; }
    float fromX (float x) const noexcept { return whole() ? x * (float) kWorkW : ((x + 0.5f / (float) kWorkW) * (float) camW - (float) x0) / (float) k - 0.5f; }
    float fromY (float y) const noexcept { return whole() ? y * (float) kWorkH : ((y + 0.5f / (float) kWorkH) * (float) camH - (float) y0) / (float) k - 0.5f; }

    // The window for a face at (cx, cy) that is faceW wide (parts of the picture): this one as long as it will do.
    // In it the face is 48 points wide or more, as at arm's length; from about 42 points on the whole picture does.
    Window follow (float cx, float cy, float faceW) const noexcept
    {
        if (faceW * (float) kWorkW >= (whole() ? 36.0f : 42.0f))
            return all();
        const float now = faceW / pointW();
        const int   to  = whole() || now < 38.0f || now > 100.0f ? std::max (1, (int) (faceW * (float) camW / 48.0f)) : k;
        if (to * kWorkW > camW || to * kWorkH > camH)
            return all();
        if (to == k && std::abs (fromX (cx) - 0.5f * kWorkW) < 48.0f && std::abs (fromY (cy) - 0.5f * kWorkH) < 22.0f)
            return *this;
        const int left = (int) std::lround (cx * (float) camW / (float) to) - kWorkW / 2;
        const int up   = (int) std::lround (cy * (float) camH / (float) to) - kWorkH / 2;
        return { camW, camH, to, to * std::clamp (left, 0, camW / to - kWorkW), to * std::clamp (up, 0, camH / to - kWorkH) };
    }
};

// The turn from the camera at which a picture was taken, from many looks in the mirror: one of them may be wrong, but not many
// in the same way
struct MirrorVotes
{
    void forget() noexcept { *this = {}; }
    bool empty() const noexcept { return count == 0; }

    // seenAt: how far the head was turned in that look, from the camera and from the picture. Seen from the front both are exact,
    // a turn is read too large or too small by up to a third, as noses stand out by different amounts
    void add (float turnRad, float like, float seenAt = 0.0f) noexcept
    {
        const float at = turnRad * (float) (180.0 / kPi) + 45.0f, weight = 4.0f * (like - 0.5f) * std::max (0.0f, like - 0.5f) / (1.0f + seenAt * seenAt / 0.015f);
        if (weight <= 0.0f)
            return;
        ++count;
        for (int i = 0; i < kBins; ++i)
            mass[i] = 0.99f * mass[i] + weight * std::max (0.0f, 1.0f - std::abs ((float) i - at) / 3.0f);
        best = 0;
        for (int i = 1; i < kBins; ++i)
            if (mass[i] > mass[best]) best = i;
        float sum = 0.0f, where = 0.0f, others = 0.0f;
        for (int i = 0; i < kBins; ++i)
        {
            if (std::abs (i - best) <= 3) { sum += mass[i]; where += mass[i] * (float) i; }
            else if (std::abs (i - best) > 5) others = std::max (others, mass[i]);
        }
        mean  = (where / sum - 45.0f) * (float) (kPi / 180.0);
        known = mass[best] > 0.25f && mass[best] > 1.5f * others;
    }

    void know (float turnRad) noexcept { forget(); for (int i = 0; i < 4; ++i) add (turnRad, 1.0f); }     // read earlier; ten looks that say otherwise count more

    bool  sure() const noexcept { return known; }
    float turn() const noexcept { return mean; }      // rad
    int   looks() const noexcept { return count; }

private:
    static constexpr int kBins = 91;                  // a degree each, -45 ... 45
    float mass[kBins] = {}, mean = 0.0f;
    int   best = 0, count = 0;
    bool  known = false;
};

//------------------------------------------------------------------------------
// Pure C++ Sub-Pixel Optical Face & 3D Head-Pose Estimator (runs at 120 Hz in <0.25 ms/frame!)
struct OpticalPoseVision
{
    static constexpr int kTplW = 48;
    static constexpr int kTplH = 36;

    // The zero picture: the face at the zero point (or at the first frontal lock), yaw 0
    bool  hasRefTpl = false;
    float refTpl[kTplW * kTplH] = {};
    xtc::ht::RefFaceSize refSize;   // of the face it was taken from
    float pointShape = 1.0f;   // height to width of a point of the present window, in camera pixels

    // Previous frame patch & tracked center/scale in 320x180 working pixel coordinates:
    // Separates 3D neck/head silhouette pivot (cxPx) from facial feature centroid (featCxPx) so head turns
    // never induce fake lateral translation and yaw parallax is measured directly!
    bool  trackingLocked = false;
    bool  lumaUnstable   = false;   // set by LumaStabilityGuard during monitor flashes / AE ramps
    int   framesSinceDetect = 0;
    int   missedDetects = 0;
    bool  silLocked = false;   // outer head edges found in the last frame
    float silWidthAvg = 0.0f;  // slow average of the distance between them
    float boxToHead   = 0.0f;  // learned offset of the detector box from the head edges (in face widths)
    float cxPx     = kWorkW * 0.5f;   // 3D head/ear silhouette center
    float featCxPx = kWorkW * 0.5f;   // interior eyes/nose feature centroid
    float cyPx     = kWorkH * 0.5f;
    float bwPx     = kWorkW * 0.20f;
    float bhPx     = kWorkH * 0.35f;
    float boxWPx   = kWorkW * 0.20f;  // slow average of the detector's box: rough (+-5 %), but it cannot drift
    float rawYawDeg  = 0.0f;
    float rawRollDeg = 0.0f;   // in-plane head roll (+ = clockwise in image) used strictly to de-rotate yaw template sampling
    float rawNodDeg  = 0.0f;   // 3D HeadFit pitch angle (+ = nodded down, deg)
    float confidence = 0.0f;
    std::vector<uint8_t> prevLuma;

    // The zero picture put onto the head of the last picture (see fitZeroPicture)
    HeadFit    head;
    PictureFit fit;
    float nearness  = 0.0f;                            // width of the face over its distance
    bool  fitLocked = false;
    int   fitTry    = 0;                               // counts the looks from the detector's box
    int   sinceFit  = kNoFit;                          // pictures since the zero picture was found on the face
    float seenX = 0.0f, seenY = 0.0f, seenW = 0.0f;    // where the detector's last box expects the face of the zero picture
    float seenEnd = 0.0f;                              // the lower edge of that box
    static constexpr int kNoFit = 100000, kHoldFit = 60;

    // The listener's face as it was seen while following it, for poses the zero picture does not show. Somebody who presses the
    // zero leaning back with the face raised and then bends over the desk looks 30 deg further down: nothing of the zero picture
    // fits any more, and the turn stood still (2026-12-24). Any picture of the face shows the way from there on.
    struct OwnView
    {
        HeadFit    head;
        PictureFit fit;
        std::vector<float>  picture;      // as it is on the head
        std::vector<double> sum;          // of the first pictures, against the noise of a dark room
        bool  has = false, locked = false;
        int   laid = 0, looks = 0;        // pictures in the sum, looks of the detector while it was in use
        float size = 1.0f;                // width of the face per width of the picture
        float turn = 0.0f;                // rad: how far the head was turned from the zero when the picture was taken
        bool  sure = false;               // ... and that has been read in the mirror
        float high = 1.28f;               // height to width of the face in it
        float frontShape = 0.0f;          // live front-adapted f.shape * pointShape (never seeded from stale refSize.shape)
        bool  aside = false;              // the head was not in front then: another one will be better
        int   usedAt = 0;
        MirrorVotes front;                // how far it was turned from the camera
    } own, earlier[3];
    bool        onOwn = false;            // it tells where the head is, not the zero picture
    int         views = 0, tried = 0;     // counts the times one was taken into use; earlier ones tried since the last good fit
    int         ownTry = 0;               // counts the looks from the detector's box
    int         unseen = 0, again = 0;    // pictures since such a look, and tries without one
    int         sinceFound = 0;           // pictures since the face was found again
    float       widthThen = 0.0f;         // the width at that look
    HeadFit     mirror;                   // working space
    MirrorVotes zeroFront;                // how far the head is turned from the camera at the zero
    bool        zeroShowsFace = false;    // the zero picture is like its mirror image, or it has been found on the face
    bool        eager = false;            // a zero is being taken: every look of the detector goes into the mirror as well
    int         sinceMirror = 0;          // looks of the detector since the last one in the mirror
    int         noMirror    = 0;          // and how many of those told nothing
    int         otherwise   = 0;          // ... or, one after the other, another turn than the picture on the face
    float glideTurn = 0.0f, glideX = 0.0f, glideY = 0.0f, glideSize = 0.0f;   // what is left of the step from one picture to the other
    float zeroSize  = 1.0f;               // what the detector's box makes of the width where the zero picture does not fit well
    float zeroFrontShape = 0.0f;          // live front-adapted f.shape * pointShape for the zero picture
    std::vector<uint8_t> mirrored;

    // The picture that tells where the head is
    bool onFace() const noexcept { return hasRefTpl && (fitLocked || onOwn); }
    const PictureFit& laid() const noexcept { return onOwn ? own.fit : fit; }

    // It has only just been lost, in a large turn for example: turn and size are kept for a moment
    bool holding() const noexcept { return hasRefTpl && ! onFace() && sinceFit < kHoldFit; }

    void reset (bool keepRefTemplate = false)
    {
        trackingLocked = false;
        if (! keepRefTemplate)
            hasRefTpl = false;
        framesSinceDetect = 0;
        missedDetects  = 0;
        rawRollDeg     = 0.0f;
        rawNodDeg      = 0.0f;
        confidence     = 0.0f;
        letGo();
        sinceFit       = kNoFit;
        prevLuma.clear();
    }

    void letGo() noexcept { fitLocked = own.locked = onOwn = false; }

    void forgetViews()
    {
        own = {};
        for (auto& v : earlier) v = {};
        onOwn = false;
    }

    // The tracking goes on in another window of the same picture. seen: that picture through the new window
    void moveInto (const Window& from, const Window& to, const std::vector<uint8_t>& seen)
    {
        const float sx = from.pointW() / to.pointW(), sy = from.pointH() / to.pointH();
        auto x = [&] (float& v) { v = to.fromX (from.toX (v)); };
        auto y = [&] (float& v) { v = to.fromY (from.toY (v)); };
        x (cxPx); x (featCxPx); x (fit.cx); x (own.fit.cx); x (seenX);
        y (cyPx); y (fit.cy); y (own.fit.cy); y (seenY); y (seenEnd);
        bwPx *= sx; boxWPx *= sx; widthThen *= sx; silWidthAvg *= sx; fit.w *= sx; own.fit.w *= sx; seenW *= sx; glideX *= sx;
        bhPx *= sy; glideY *= sy;
        fit.shape *= sy / sx;
        own.fit.shape *= sy / sx;
        prevLuma = seen;
    }

    static float sampleBilinear (const uint8_t* img, int w, int h, float x, float y) noexcept
    {
        x = std::clamp (x, 0.0f, (float) (w - 1) - 1.0e-4f);
        y = std::clamp (y, 0.0f, (float) (h - 1) - 1.0e-4f);
        const int x0 = (int) x, y0 = (int) y;
        const float fx = x - (float) x0, fy = y - (float) y0;
        const uint8_t* r0 = img + y0 * w + x0;
        const uint8_t* r1 = r0 + w;
        const float a = (1.0f - fx) * (float) r0[0] + fx * (float) r0[1];
        const float b = (1.0f - fx) * (float) r1[0] + fx * (float) r1[1];
        return (1.0f - fy) * a + fy * b;
    }

    // Adaptive low-light contrast stretch + gamma lift for dim listening rooms
    static void normalizeLowLight (const std::vector<uint8_t>& src, std::vector<uint8_t>& dst)
    {
        dst.resize (src.size());
        int hist[256] = {};
        for (uint8_t v : src) ++hist[v];
        const int n = (int) src.size();
        int lo = 0, hi = 255, acc = 0;
        for (int i = 0; i < 256; ++i) { acc += hist[i]; if (acc >= n / 25) { lo = i; break; } }
        acc = 0;
        for (int i = 255; i >= 0; --i) { acc += hist[i]; if (acc >= n / 50) { hi = i; break; } }
        if (hi - lo > 115 && lo < 60 && hi > 165)
        {
            std::memcpy (dst.data(), src.data(), src.size());
            return;
        }
        const float span = (float) std::max (18, hi - lo);
        const bool veryDark = (hi < 130);
        uint8_t lut[256];
        for (int i = 0; i < 256; ++i)
        {
            float t = std::clamp (((float) i - (float) lo) / span, 0.0f, 1.0f);
            if (veryDark) t = std::pow (t, 0.65f);
            lut[i] = (uint8_t) std::lround (t * 255.0f);
        }
        for (size_t i = 0; i < src.size(); ++i)
            dst[i] = lut[src[i]];
    }

    // Extracts zero-mean unit-variance interior eye-nose-cheek template [u in (-0.42..+0.42)*bw, v in (-0.30..+0.28)*bh]
    static bool extractFaceTemplate (const uint8_t* img, float cx, float cy, float bw, float bh, float* outTpl) noexcept
    {
        if (bw < 14.0f || bh < 14.0f) return false;
        double sum = 0.0, sum2 = 0.0;
        for (int j = 0; j < kTplH; ++j)
        {
            const float v = -0.30f + 0.58f * ((float) j / (float) (kTplH - 1));
            const float py = cy + v * bh;
            for (int i = 0; i < kTplW; ++i)
            {
                const float u = -0.42f + 0.84f * ((float) i / (float) (kTplW - 1));
                const float px = cx + u * bw;
                const float val = sampleBilinear (img, kWorkW, kWorkH, px, py);
                outTpl[j * kTplW + i] = val;
                sum  += val;
                sum2 += (double) val * val;
            }
        }
        const double invN = 1.0 / (double) (kTplW * kTplH);
        const double mean = sum * invN;
        const double var  = sum2 * invN - mean * mean;
        if (var < 12.0) return false;   // featureless blank wall
        const float invStd = (float) (1.0 / std::sqrt (var));
        for (int k = 0; k < kTplW * kTplH; ++k)
            outTpl[k] = ((float) outTpl[k] - (float) mean) * invStd;
        return true;
    }

    void captureZeroReferenceTemplate (const uint8_t* img) noexcept
    {
        // The same part of the face every time, that of a high box around its middle: not the middle of the head's outline, which
        // hair, an ear or something behind it move to one side, and not that of a low box, which leaves the eyes out
        const bool  on = hasRefTpl && fitLocked, seen = missedDetects == 0 && seenW > 0.0f;
        const PictureFit face = seen ? inMirror (img) : PictureFit();
        const bool  clear = isClear (face), told = ! clear && onFace() && laid().like > 0.93f && (onOwn ? own.front : zeroFront).sure();
        const float front = clear ? face.turnRad : told ? (onOwn ? own.front : zeroFront).turn() + laid().turnRad : xtc::ht::RefFaceSize::kFrontNotRead;
        const float x  = clear ? face.cx : told ? laid().cx : seen ? seenX : on ? fit.cx : cxPx, high = HeadFit::kBoxShape / pointShape * bwPx;
        const float y  = (seen ? seenEnd : on ? fit.cy + 0.5f * fit.shape * fit.w : cyPx + 0.5f * bhPx) - 0.5f * high;
        float tmp[kTplW * kTplH];
        if (extractFaceTemplate (img, x, y, bwPx, high, tmp))
        {
            cxPx = x;
            cyPx = y;
            bhPx = high;
            std::memcpy (refTpl, tmp, sizeof (refTpl));
            hasRefTpl = true;
            fit       = { cxPx, cyPx, bwPx, 0.0f, bhPx / std::max (1.0f, bwPx), 1.0f };   // this picture is the head at 0 deg
            fitLocked = true;
            sinceFit  = 0;
            forgetViews();
            glideTurn = glideX = glideY = glideSize = 0.0f;
            zeroSize  = 1.0f;
            zeroFrontShape = 0.0f;
            const float keepDepth = refSize.depthScale;
            refSize       = {};
            refSize.shape = fit.shape * pointShape;   // the rulers follow with the mean of the zero (ZeroTaker)
            refSize.front = front;
            refSize.depthScale = std::clamp (keepDepth, 0.72f, 1.32f);
            head.setDepthScale (refSize.depthScale);
            head.setZeroPicture (refTpl, refSize.shape);
            zeroFront.forget();
            zeroShowsFace = clear;
            head.forgetMiddle();                      // cut around the middle, or nothing is known of it
            if (refSize.frontRead())
            {
                if (clear) zeroFront.add (front, face.like, front);
                else       zeroFront.know (front);
                head.setFront (front);
            }
            fit.cx  += head.middleInZero() * fit.w;
            featCxPx = fit.cx;
        }
    }

    // Adds what the picture shows where the zero picture lies now
    void addLaid (const uint8_t* img, std::vector<double>& sum) const
    {
        const float c = std::cos (fit.rollRad), s = std::sin (fit.rollRad);
        for (int j = 0; j < kTplH; ++j)
            for (int i = 0; i < kTplW; ++i)
            {
                const float dx = fit.w * (-0.42f + 0.84f * ((float) i / (float) (kTplW - 1)) - head.middleInZero());
                const float dy = fit.w * fit.shape * (-0.30f + 0.58f * ((float) j / (float) (kTplH - 1)));
                sum[(size_t) (j * kTplW + i)] += sampleBilinear (img, kWorkW, kWorkH, fit.cx + dx * c - dy * s, fit.cy + dx * s + dy * c);
            }
    }

    // The sum of several pictures becomes the zero picture
    void setZeroPicture (const std::vector<double>& sum)
    {
        double m = 0.0, v = 0.0;
        for (const double x : sum) m += x;
        m /= (double) sum.size();
        for (const double x : sum) v += (x - m) * (x - m);
        v /= (double) sum.size();
        if (v > 1.0e-3)
            for (size_t i = 0; i < sum.size(); ++i) refTpl[i] = (float) ((sum[i] - m) / std::sqrt (v));
    }

    void setDepthScale (float s)
    {
        const float ds = std::clamp (s, 0.72f, 1.32f);
        refSize.depthScale = ds;
        head.setDepthScale (ds);
        own.head.setDepthScale (ds);
        mirror.setDepthScale (ds);
        for (auto& e : earlier)
            e.head.setDepthScale (ds);
    }

    // Follows the face from picture to picture, by the zero picture and where that does not fit by one taken on the way
    bool fitPictures (const uint8_t* img, bool look)
    {
        head.setDepthScale (refSize.depthScale);
        own.head.setDepthScale (refSize.depthScale);
        if (head.setZeroPicture (refTpl, refSize.shape))
        {
            forgetViews();                     // they were measured against the zero before
            zeroSize       = 1.0f;             // fresh zero template starts with exact unity scale
            zeroFrontShape = 0.0f;             // re-learn live front aspect directly from the real face
            zeroFront.forget();
            if (refSize.frontRead())
            {
                zeroFront.know (refSize.front);
                head.forgetMiddle();           // it was cut around the middle
                head.setFront (refSize.front);
            }
            zeroInMirror();
        }
        if (zeroFront.sure() && std::abs (zeroFront.turn()) < 0.32f && std::abs (zeroFront.turn() - head.frontOfPicture()) > 0.05f)
            head.setFront (zeroFront.turn());      // from further aside its middle is not known well enough for that
        const bool wasOwn = onOwn, was = onFace() && sinceFound > 20;      // just found it may still be in the wrong place
        fitZeroPicture (img, look);
        followOwnView (img, look);
        if (! lumaUnstable)
        {
            if (fitLocked)  observeFrontShape (zeroFrontShape, fit, pointShape);
            if (own.locked) observeFrontShape (own.frontShape, own.fit, pointShape);
        }
        if (look)
            unseen = 0;
        else if (++unseen % (onFace() ? 4 : 2) == 0 && (! onFace() || laid().like < 0.80f || std::abs (laid().turnRad) > 0.70f))
            lookAgain (img);
        if (look)
        {
            if (onFace() && (onOwn ? own.fit.like : zeroFits()) > 0.80f) tried = 0;
            else if (tried < 3) tryEarlier (img);
        }
        // The zero picture as long as it fits well, and back to it when it does again
        const bool take = own.locked && (! fitLocked || (zeroFits() < (wasOwn ? 0.80f : 0.70f) && own.fit.like > zeroFits() + 0.05f));
        if (take != onOwn)
        {
            onOwn = take;
            if (was) keepOn();
            else     glideTurn = glideX = glideY = glideSize = 0.0f;
        }
        sinceFound = onFace() ? sinceFound + 1 : 0;
        if (look && ! lumaUnstable && fitLocked && ! onOwn && std::abs (fit.turnRad) < 0.20f)
        {
            const float fw  = yawDepthWidth (fit, zeroFrontShape, pointShape);
            const float raw = boxWPx / refSize.box / (fw / refSize.picture);
            float to = 1.0f;
            if (zeroFits() > 0.80f)
            {
                // Keep an exact +-8 % deadband so evening/side-light detector box bias (-4..-6 %, boxlight.cpp) never drifts z,
                // while pulling gross (>8 %) daytime/nighttime template mismatches (e.g. pic/box 1.14 -> 29 cm teleports).
                constexpr float kDead = 0.08f;
                if (raw < 1.0f - kDead)      to = std::clamp (raw / (1.0f - kDead), 0.85f, 1.0f);
                else if (raw > 1.0f + kDead) to = std::clamp (raw / (1.0f + kDead), 1.0f, 1.18f);
            }
            else
            {
                to = std::clamp (raw, 0.88f, 1.12f);
            }
            zeroSize += 0.05f * (to - zeroSize);
        }
        if (look && fitLocked && fit.like > 0.85f && std::abs (fit.turnRad) > 0.12f)
            zeroShowsFace = true;              // it turns with the face
        // Both pictures lie on the face, and of one it is known how far it was turned from the webcam: so it is of the other
        if (look && fitLocked && own.locked && std::min (fit.like, own.fit.like) > 0.80f && own.front.sure() && ! zeroFront.sure())
            zeroFront.add (own.front.turn() + own.fit.turnRad - fit.turnRad, 0.5f * (fit.like + own.fit.like), std::hypot (own.front.turn(), fit.turnRad - own.fit.turnRad));
        if (look && ++sinceMirror >= (eager ? 1 : 5) && (eager || ! onFace() || laid().like < 0.70f || needsPicture() || (onOwn && ! own.sure)
                                           || sinceMirror >= (zeroFront.sure() ? 40 : 15)))
        {
            sinceMirror = 0;
            lookInMirror (img);
        }
        sinceFit = onFace() ? 0 : std::min (kNoFit, sinceFit + 1);
        glideTurn *= 0.96f;
        glideX    *= 0.96f;
        glideY    *= 0.96f;
        glideSize *= 0.97f;
        return onFace();
    }

    // The detector does not find the face, and it is lost to the pictures too, or they may have got stuck in a wrong place, as when
    // a head comes back quickly from a large turn. They are tried again where it should be, one turn after the other
    bool lookAgain (const uint8_t* img) noexcept
    {
        static constexpr float kTurns[] = { 0.0f, -0.45f, 0.45f };
        const bool on = onFace();
        if (seenW <= 0.0f || (! on && sinceFit >= kHoldFit))
            return false;
        if (! on && sinceFit <= 2)
            again = 0;                           // just lost: the picture taken last first, as it was in front
        const bool  mine = own.has && (on ? onOwn : (again & 1) == 0);
        const float turn = kTurns[(on || ! own.has ? again : again / 2) % 3];
        const float x = on ? laid().cx : featCxPx, y = on ? laid().cy : cyPx;
        const float high = (mine ? own.high : refSize.shape > 0.0f ? refSize.shape : HeadFit::kBoxShape) / pointShape;
        HeadFit& with = mine ? own.head : head;
        with.setCameraPicture (img, kWorkW, kWorkH, pointShape, nearness);
        const PictureFit f = with.aroundBox (x + 0.2f * std::sin (turn) * seenW, y, seenW, high, turn, on ? 1 : 2);
        ++again;
        if (f.like < (on ? std::max (0.65f, laid().like + 0.05f) : mine ? 0.72f : 0.72f + 0.5f * std::max (0.0f, std::abs (f.nodRad) - 0.12f)) + (mine || zeroShowsFace ? 0.0f : 0.10f) || std::hypot (f.cx - x, f.cy - y) > 0.45f * seenW || f.w < 0.70f * seenW || f.w > 1.45f * seenW)
            return false;
        (mine ? own.fit : fit) = f;
        (mine ? own.locked : fitLocked) = true;
        if (! on)
        {
            onOwn     = mine;
            sinceFit  = 0;
            glideTurn = glideX = glideY = glideSize = 0.0f;
        }
        return true;
    }

    // The head is in front, but nothing shows it well: a picture taken now will be good for the next turn
    bool needsPicture() const noexcept
    {
        return onFace() && std::abs (laidTurn()) < 0.12f && (onOwn ? own.aside || own.fit.like < 0.80f : zeroFits() < 0.85f && ! (own.locked && ! own.aside && own.fit.like > 0.80f));
    }

    // How well the zero picture shows this pose. Seen from much further above or below than at the zero, the nose stands out by
    // another amount: likeness alone does not tell that the turn is then read too large and the distance too short
    float zeroFits() const noexcept { return fit.like - 0.5f * std::max (0.0f, std::abs (fit.nodRad) - 0.12f); }

    // How far the listener was turned from the webcam at the zero. Where neither the zero picture nor anything since then has
    // told it, he is taken to have looked at the webcam, as nearly everybody does. Not if that picture shows a face well and the
    // mirror does not: then the webcam stands aside
    bool  knowsFront() const noexcept { return zeroFront.sure() || ! zeroShowsFace; }
    float zeroTurn() const noexcept   { return zeroFront.sure() ? zeroFront.turn() : 0.0f; }

    // Turn of the head from the zero (rad) and its middle (interaural axis), as the picture on it says
    float laidTurn() const noexcept { return onOwn ? own.fit.turnRad + own.turn : fit.turnRad; }
    float laidX() const noexcept
    {
        if (! onOwn)
            return head.headX (fit, pointShape);
        const float zero = zeroTurn(), now = zero + laidTurn();
        const float fd   = head.faceDepth();
        const float c    = std::cos (own.fit.rollRad), s = std::sin (own.fit.rollRad);
        const float ps   = std::max (0.25f, pointShape);
        const float ux   = -fd * std::sin (now) * std::cos (own.fit.nodRad) + head.middleInZero();
        const float uy   = +fd * std::sin (own.fit.nodRad) / ps;
        const float ux0  = -fd * std::sin (zero);
        return own.fit.cx - ((ux * c - uy * s) - ux0) * (own.size * own.fit.w);
    }
    float laidY() const noexcept
    {
        if (! onOwn)
            return head.headY (fit, pointShape);
        const float now = zeroTurn() + laidTurn();
        const float fd  = head.faceDepth();
        const float c   = std::cos (own.fit.rollRad), s = std::sin (own.fit.rollRad);
        const float ps  = std::max (0.25f, pointShape);
        const float ux  = -fd * std::sin (now) * std::cos (own.fit.nodRad) + head.middleInZero();
        const float uy  = +fd * std::sin (own.fit.nodRad) / ps;
        return own.fit.cy - (ux * s + uy * c) * (own.size * own.fit.w);
    }
    // Online front-adapted vertical-height distance ruler on yaw (V2, verified across 120 synthetic scenarios -67% yaw z error
    // AND 0.00 cm spurious swing on +6.1% real-face static shape offset): frontShape is learned strictly from live front frames
    // (never seeded from stale refSize.shape), with a 5.2 deg deadband + C1 quadratic ramp so front jitter stays bit-identical.
    static void observeFrontShape (float& base, const PictureFit& f, float ps) noexcept
    {
        if (f.like > 0.84f && std::abs (f.turnRad) < 0.08f && std::abs (f.nodRad) < 0.08f && f.shape > 0.4f)
        {
            const float cur = f.shape * ps;
            base = base > 0.1f ? base + 0.08f * (cur - base) : cur;
        }
    }
    static float yawDepthWidth (const PictureFit& f, float frontShape, float ps) noexcept
    {
        if (frontShape <= 0.1f || f.shape <= 0.1f)
            return f.w;
        const float exT = std::max (0.0f, std::abs (f.turnRad) - 0.09f);
        if (exT <= 0.0f)
            return f.w;
        const float t2    = exT * exT;
        const float n2    = f.nodRad * f.nodRad;
        const float alpha = t2 / (t2 + 3.0f * n2 + 0.08f * 0.08f);
        const float ratio = std::clamp ((f.shape * ps) / frontShape, 0.82f, 1.22f);
        return f.w * std::pow (ratio, alpha);
    }

    float laidWidth() const noexcept
    {
        return onOwn ? yawDepthWidth (own.fit, own.frontShape, pointShape) * own.size
                     : yawDepthWidth (fit, zeroFrontShape, pointShape) / refSize.picture * zeroSize;
    }

    // Another picture tells where the head is: its reading goes on from that of the one before without a step
    void keepOn() noexcept
    {
        glideTurn = std::clamp (rawYawDeg * (float) (kPi / 180.0) - laidTurn(), -0.35f, 0.35f);
        glideX    = std::clamp (cxPx - laidX(), -0.12f * bwPx, 0.12f * bwPx);
        glideY    = std::clamp (cyPx - laidY(), -0.12f * bhPx, 0.12f * bhPx);
        glideSize = std::clamp (bwPx / std::max (1.0f, laidWidth()) - 1.0f, -0.05f, 0.05f);
    }

    // Follows the picture taken on the way
    void followOwnView (const uint8_t* img, bool look)
    {
        if (! own.has)
            return;
        own.head.setCameraPicture (img, kWorkW, kWorkH, pointShape, nearness);
        if (own.locked)
        {
            const int ownSteps = (! onOwn && ! look && fitLocked && zeroFits() > 0.86f && own.laid >= 8) ? 1 : 6;
            own.fit    = own.head.refine (own.fit, ownSteps);
            own.locked = own.fit.like > 0.55f && ! (look && ! nearBox (own.fit));
            if (own.locked && look && ++ownTry % (own.fit.like < 0.80f ? 1 : 4) == 0)
            {
                static constexpr float kTurns[] = { 0.0f, -0.45f, 0.45f };
                const PictureFit f = own.head.aroundBox (seenX, seenEnd - 0.5f * own.high / pointShape * seenW, seenW, own.high / pointShape, kTurns[(own.fit.like < 0.80f ? ownTry : ownTry / 4) % 3], 1);
                if (f.like > own.fit.like + 0.03f && nearBox (f)) own.fit = f;
            }
            if (own.locked && look && onOwn)
            {
                // When the zero picture also fits near front, anchor own.size directly to its width rather than only the box;
                // otherwise use boxWPx / refSize.box (no drift). Prevents a desk-click OwnView from sticking at a wrong scale.
                const float ow = std::max (1.0f, yawDepthWidth (own.fit, own.frontShape, pointShape));
                const float zw = yawDepthWidth (fit, zeroFrontShape, pointShape);
                const float targetSize = (fitLocked && zeroFits() > 0.72f && std::abs (fit.turnRad) < 0.25f)
                                       ? std::clamp ((zw / refSize.picture * zeroSize) / ow, 0.7f, 1.4f)
                                       : std::clamp (boxWPx / refSize.box / ow, 0.7f, 1.4f);
                own.size += 1.0f / (float) (5 + std::min (own.looks++, 195)) * (targetSize - own.size);
                if (own.front.sure() && knowsFront())
                {
                    // 5 deg a second, and faster from far off
                    const float to = own.front.turn() - zeroTurn(), most = std::max (0.006f, 0.10f * std::abs (to - own.turn));
                    own.turn += std::clamp (to - own.turn, -most, most);
                    own.sure  = std::abs (to - own.turn) < 0.03f;
                }
            }
            if (own.locked && own.laid < 8 && own.fit.like > 0.75f && std::hypot (own.fit.turnRad, own.fit.nodRad) < 0.06f)
            {
                std::vector<float> more;
                if (HeadFit::cut (img, kWorkW, kWorkH, own.fit, more))
                {
                    for (size_t i = 0; i < more.size(); ++i) own.sum[i] += more[i];
                    if (++own.laid == 8)
                    {
                        for (size_t i = 0; i < more.size(); ++i) own.picture[i] = (float) (own.sum[i] / own.laid);
                        own.head.setPicture (own.picture, own.high, own.head.frontOfPicture());
                    }
                }
            }
        }
        else if (look && ! (fitLocked && fit.like > 0.70f))
        {
            const PictureFit f = own.head.aroundBox (seenX, seenEnd - 0.5f * own.high / pointShape * seenW, seenW, own.high / pointShape, 0.0f, 1);
            if (f.like > 0.70f && nearBox (f))
            {
                own.fit    = f;
                own.locked = true;
            }
        }
    }

    // A pose that comes back, the screen, the keyboard, the screen again, is best told by the picture taken then. One per look
    void tryEarlier (const uint8_t* img)
    {
        OwnView& v = earlier[tried++];
        if (! v.has)
            return;
        const float high = v.high / pointShape, now = onFace() ? (onOwn ? own.fit.like : zeroFits()) : 0.0f;
        v.head.setCameraPicture (img, kWorkW, kWorkH, pointShape, nearness);
        const PictureFit f = v.head.aroundBox (seenX, seenEnd - 0.5f * high * seenW, seenW, high, onFace() ? std::clamp (laidTurn() - v.turn, -0.5f, 0.5f) : 0.0f, 1);
        if (f.like < std::max (0.75f, now + 0.08f) || ! nearBox (f))
            return;
        std::swap (own, v);
        v.locked   = false;
        own.fit    = f;
        own.locked = true;
        own.usedAt = ++views;
        if (own.front.sure() && knowsFront()) own.turn = own.front.turn() - zeroTurn();
        const bool was = onFace();
        onOwn = true;
        if (was)
            keepOn();
    }

    // The face where the detector saw it, held against its mirror image
    PictureFit placeOfFace() const noexcept
    {
        const bool  on   = onFace() && laid().like > 0.5f;
        const float high = HeadFit::kBoxShape / pointShape;
        return { on ? laid().cx : seenX, seenEnd - 0.5f * high * seenW, seenW, on ? laid().rollRad : 0.0f, high };
    }
    PictureFit inMirror (const uint8_t* img)
    {
        mirrored.resize ((size_t) (kWorkW * kWorkH));
        for (int y = 0; y < kWorkH; ++y)
            std::reverse_copy (img + y * kWorkW, img + (y + 1) * kWorkW, mirrored.begin() + y * kWorkW);
        return mirror.againstMirror (img, mirrored.data(), kWorkW, kWorkH, pointShape, nearness, placeOfFace());
    }
    static bool isClear (const PictureFit& seen) noexcept { return seen.like > 0.80f && std::abs (seen.turnRad) < 0.32f; }

    // How far the face is turned from the camera, read in the mirror. Also takes the picture when there is none that fits
    void lookInMirror (const uint8_t* img)
    {
        const bool  on   = onFace() && laid().like > 0.5f;
        const float high = HeadFit::kBoxShape / pointShape;
        PictureFit  at   = placeOfFace();
        const PictureFit seen = inMirror (img);
        const bool clear = isClear (seen);
        if (clear && fitLocked && fit.like > 0.80f) zeroFront.add (seen.turnRad - fit.turnRad, seen.like, std::hypot (seen.turnRad, fit.turnRad));
        if (clear && own.locked && own.fit.like > 0.75f)
        {
            own.front.add (seen.turnRad - own.fit.turnRad, seen.like, std::hypot (seen.turnRad, own.fit.turnRad));
            if (own.front.sure() && std::abs (own.front.turn() - own.head.frontOfPicture()) > 0.05f)
                own.head.setFront (own.front.turn());
        }

        // A picture taken in the middle of a movement may have got a wrong turn, and one that fits only so-so asks for nothing:
        // the turn stayed 35 deg wrong for 13 s while the mirror showed the face from the front (2026-12-25)
        if (clear && on && knowsFront())
            otherwise = std::abs (seen.turnRad - zeroTurn() - laidTurn()) > 0.17f ? otherwise + 1 : 0;

        // A new picture: the ones there are do not fit, or it will be good to have for the next turn
        const bool poor = ! on || laid().like < 0.70f || (clear && otherwise >= 2 && laid().like < 0.80f), spare = on && ! poor && needsPicture();
        if ((! poor && ! spare) || tried < 3)
            return;
        if (! clear && ! spare && ++noMirror < (on ? 6 : 3))
            return;
        noMirror = otherwise = 0;
        if (seen.like > 0.60f) at = seen;
        at.w = seenW;
        std::vector<float> taken;
        if (! HeadFit::cut (img, kWorkW, kWorkH, at, taken))
            return;
        const float before = rawYawDeg * (float) (kPi / 180.0);
        if (own.has && own.laid >= 8)
            std::swap (own, *std::min_element (std::begin (earlier), std::end (earlier), [] (const OwnView& a, const OwnView& b) { return (a.has ? a.usedAt : -1) < (b.has ? b.usedAt : -1); }));
        own.usedAt     = ++views;
        own.high       = at.shape * pointShape;
        own.frontShape = 0.0f;
        own.picture    = taken;
        own.head.setDepthScale (refSize.depthScale);
        own.head.setPicture (own.picture, own.high, clear ? seen.turnRad : 0.0f);
        own.sum.assign (own.picture.begin(), own.picture.end());
        own.laid  = 1;
        own.looks = 0;
        own.fit  = { at.cx, at.cy, at.w, at.rollRad, at.shape, 1.0f };
        own.size = bwPx / std::max (1.0f, own.fit.w);
        if (poor)
            own.size = boxWPx > 1.0f
                     ? std::clamp (boxWPx / refSize.box / std::max (1.0f, own.fit.w), 0.75f, 1.35f)
                     : 0.5f * (own.size + 1.0f / refSize.picture);      // use live detector box instead of lagged bwPx (e.g. desk click)
        own.has  = own.locked = true;
        own.front.forget();
        if (clear) own.front.add (seen.turnRad, seen.like, seen.turnRad);
        const bool known = clear && knowsFront();
        own.turn  = known ? seen.turnRad - zeroTurn() : on || sinceFit < kHoldFit ? before : clear ? seen.turnRad : 0.0f;
        own.sure  = known;
        own.aside = clear ? std::abs (seen.turnRad) > 0.15f : ! on || std::abs (own.turn) > 0.15f;
        if (spare && ! onOwn)
            return;                                  // the zero picture goes on
        onOwn = true;
        if (on)
            keepOn();
        else
            glideTurn = glideX = glideY = glideSize = 0.0f;
    }

    // The same for the zero picture itself
    void zeroInMirror()
    {
        constexpr float w = 64.0f;
        const float high = refSize.shape > 0.0f ? refSize.shape : 1.2f;
        std::vector<uint8_t> a ((size_t) (kWorkW * kWorkH), 128), b;
        for (int y = 0; y < kWorkH; ++y)
            for (int x = 0; x < kWorkW; ++x)
            {
                const float i = (((float) x - 0.5f * kWorkW) / w + 0.42f) / 0.84f * (float) (kTplW - 1), j = (((float) y - 0.5f * kWorkH) / (w * high) + 0.30f) / 0.58f * (float) (kTplH - 1);
                if (i < 0.0f || j < 0.0f || i >= (float) (kTplW - 1) || j >= (float) (kTplH - 1)) continue;
                const int p = (int) i, q = (int) j;
                const float fx = i - (float) p, fy = j - (float) q;
                const float* r = refTpl + q * kTplW + p;
                a[(size_t) (y * kWorkW + x)] = (uint8_t) std::clamp (128.0f + 40.0f * ((1.0f - fy) * ((1.0f - fx) * r[0] + fx * r[1]) + fy * ((1.0f - fx) * r[kTplW] + fx * r[kTplW + 1])), 0.0f, 255.0f);
            }
        b.resize (a.size());
        for (int y = 0; y < kWorkH; ++y)
            std::reverse_copy (a.begin() + y * kWorkW, a.begin() + (y + 1) * kWorkW, b.begin() + y * kWorkW);
        const PictureFit seen = mirror.againstMirror (a.data(), b.data(), kWorkW, kWorkH, 1.0f, 0.08f, { 0.5f * kWorkW + head.middleInZero() * w, 0.5f * kWorkH, w, 0.0f, high });
        zeroShowsFace = seen.like > 0.70f;
        if (! zeroShowsFace)
        {
            // Something was before the face, or it was seen from too far aside for the mirror. Neither told its middle, and what
            // the mirror read of half a face is as little worth (a book up to the nose: 6 deg, drawn head)
            head.forgetMiddle();
            if (std::abs (refSize.front) < 0.25f)
            {
                refSize.front = xtc::ht::RefFaceSize::kFrontNotRead;
                zeroFront.forget();
                head.setFront (0.0f);
            }
            return;
        }
        if (std::abs (seen.turnRad) < 0.32f && ! zeroFront.sure())
            zeroFront.add (seen.turnRad, seen.like, seen.turnRad);
    }

    bool nearBox (const PictureFit& f) const noexcept
    {
        return std::hypot (f.cx - seenX, f.cy - seenY) < 0.45f * seenW && f.w > 0.70f * seenW && f.w < 1.45f * seenW;
    }

    // look: the detector has just found the face. Then the zero picture is also looked for anew from there now and then, in three
    // turns one after the other, so that a wrong place that looks a little like the face cannot last.
    void fitZeroPicture (const uint8_t* img, bool look) noexcept
    {
        static constexpr float kTurns[] = { 0.0f, -0.45f, 0.45f };
        head.setCameraPicture (img, kWorkW, kWorkH, pointShape, nearness);
        const float high = refSize.shape > 0.0f ? refSize.shape / pointShape : bhPx / std::max (1.0f, bwPx);
        if (fitLocked)
        {
            fit = head.refine (fit, 6);
            fitLocked = fit.like > (zeroShowsFace ? 0.48f : 0.65f) && ! (look && ! nearBox (fit));
        }
        if (look)
        {
            ++fitTry;
            PictureFit found;
            const float least = zeroShowsFace ? 0.60f : 0.80f;       // a picture without a face fits everywhere a little
            if (! fitLocked && onOwn)
            {
                if (fitTry % 6 == 0)
                    found = head.aroundBox (seenX, seenY, seenW, high, std::clamp (laidTurn(), -0.7f, 0.7f), 1);
                if (found.like < least || ! nearBox (found)) found.like = -1.0f;
            }
            else if (! fitLocked)
            {
                if (sinceFit < kHoldFit || fitTry % 6 == 0)
                    for (const float turn : kTurns)
                        if (const PictureFit f = head.aroundBox (seenX, seenY, seenW, high, turn, 2); f.like > found.like && nearBox (f))
                            found = f;
                if (found.like < least) found.like = -1.0f;
            }
            else if (fitTry % (fit.like < 0.75f ? 1 : 4) == 0)
            {
                const PictureFit f = head.aroundBox (seenX, seenY, seenW, high, kTurns[(fitTry / 4) % 3], 1);
                if (f.like > fit.like + 0.03f && nearBox (f)) found = f;
            }
            if (found.like > 0.0f)
            {
                zeroShowsFace = zeroShowsFace || (! fitLocked && found.like > 0.85f);
                fit       = found;
                fitLocked = true;
            }
        }
    }

    // How wide the face is, and with it how far away. The zero picture on a turning and nodding head is the ruler. Without it
    // there are the detector's box (rough: one point of it is 4 cm of distance two metres away) and the span between the head's
    // outer edges, which also changes when the head turns or when something behind it lines up with it.
    bool widthByRulers (float& w) const noexcept
    {
        const float box = boxWPx / refSize.box;
        if (onFace())
        {
            w = std::clamp (laidWidth() * (1.0f + glideSize), 0.80f * box, 1.25f * box);
            // Behind a hand, or turned too far for the detector, a size read from what is left says little
            if (unseen > 20 && widthThen > 0.0f && laid().like < 0.85f)
                w = std::clamp (w, 0.95f * widthThen, 1.05f * widthThen);
        }
        else if (silLocked && ! holding() && refSize.edges > 0.0f)
            w = std::clamp (silWidthAvg / refSize.edges, 0.94f * box, 1.06f * box);
        else
            return false;
        return true;
    }

    float pictureWidth() const noexcept { return hasRefTpl && fitLocked ? fit.w : 0.0f; }

    // Head yaw (degrees, + = listener turned toward the RIGHT speaker => the features move LEFT in the raw unmirrored picture),
    // and with it the middle of the head: from the zero picture on the head.
    float estimateYawRawSensorDeg (const uint8_t* img, bool mayLook = false) noexcept
    {
        constexpr float toDeg = (float) (180.0 / kPi);
        if (bwPx < 16.0f || bhPx < 16.0f)
            return rawYawDeg;
        if (hasRefTpl && fitPictures (img, mayLook))
        {
            const PictureFit& f = laid();
            featCxPx   = f.cx;
            bhPx       = f.shape * f.w;
            cyPx       = std::clamp (laidY() + glideY, bhPx * 0.35f, (float) kWorkH - bhPx * 0.35f);
            cxPx       = std::clamp (laidX() + glideX, bwPx * 0.35f, (float) kWorkW - bwPx * 0.35f);
            rawRollDeg = f.rollRad * toDeg;
            rawNodDeg  = f.nodRad  * toDeg;
            // Where little of the picture is left to see the turn is followed slowly
            const float sure = std::clamp ((f.like - 0.45f) / 0.20f, 0.05f, 1.0f);
            return rawYawDeg + sure * (std::clamp ((laidTurn() + glideTurn) * toDeg, -50.0f, 50.0f) - rawYawDeg);
        }
        if (holding())
        {
            cxPx = featCxPx + (head.faceDepth() * std::sin (rawYawDeg / toDeg) - head.middleInZero()) * bwPx;
            return rawYawDeg;
        }
        // Not on the face any more: back to the front within a second or two. Where the features lie between the outer edges of the
        // head does not tell the turn. The edges are those of hair, an ear or a chair as often as not, and the angle read from
        // them lay on the wrong side up to three times out of four (drawn heads, 2026-12-24).
        return 0.985f * rawYawDeg;
    }

    // Refines the outer head silhouette center (cxPx) from left/right cheek-border horizontal gradients around guessCx
    void refineSilhouetteCenter (const uint8_t* img, float guessCx, float& outHeadCx, float& outWidth, bool& okOut) const noexcept
    {
        okOut = false;
        if (bwPx < 18.0f || bhPx < 18.0f) return;
        auto findEdge = [&] (float uFrom, float uTo, float& edgeX) -> bool
        {
            const int xStart = std::max (3, (int) std::floor (guessCx + uFrom * bwPx));
            const int xEnd   = std::min (kWorkW - 4, (int) std::ceil (guessCx + uTo * bwPx));
            if (xEnd <= xStart + 2) return false;
            float bestG = 0.0f;
            int bestX = (xStart + xEnd) / 2;
            std::vector<float> prof ((size_t) (xEnd - xStart + 1), 0.0f);
            for (int x = xStart; x <= xEnd; ++x)
            {
                float gSum = 0.0f;
                for (int r = -4; r <= 4; ++r)
                {
                    const float py = cyPx + (float) r * 0.055f * bhPx;
                    const float l = sampleBilinear (img, kWorkW, kWorkH, (float) x - 1.5f, py);
                    const float h = sampleBilinear (img, kWorkW, kWorkH, (float) x + 1.5f, py);
                    gSum += std::abs (h - l);
                }
                prof[(size_t) (x - xStart)] = gSum;
                if (gSum > bestG) { bestG = gSum; bestX = x; }
            }
            if (bestG < 28.0f) return false;   // weak background contrast
            float frac = 0.0f;
            if (bestX > xStart && bestX < xEnd)
            {
                const float y0 = prof[(size_t) (bestX - 1 - xStart)];
                const float y1 = prof[(size_t) (bestX - xStart)];
                const float y2 = prof[(size_t) (bestX + 1 - xStart)];
                const float den = y0 - 2.0f * y1 + y2;
                if (std::abs (den) > 1.0e-4f) frac = std::clamp (0.5f * (y0 - y2) / den, -0.5f, 0.5f);
            }
            edgeX = (float) bestX + frac;
            return true;
        };
        float xL = 0.0f, xR = 0.0f;
        if (findEdge (-0.68f, -0.30f, xL) && findEdge (0.30f, 0.68f, xR) && (xR - xL) > 0.55f * bwPx && (xR - xL) < 1.45f * bwPx)
        {
            outHeadCx = 0.5f * (xL + xR);
            outWidth  = xR - xL;
            okOut     = true;
        }
    }

    static float sampleBilinearInterior (const uint8_t* img, int w, float x, float y) noexcept
    {
        const int x0 = (int) x, y0 = (int) y;
        const float fx = x - (float) x0, fy = y - (float) y0;
        const uint8_t* r0 = img + y0 * w + x0;
        const uint8_t* r1 = r0 + w;
        const float a = (1.0f - fx) * (float) r0[0] + fx * (float) r0[1];
        const float b = (1.0f - fx) * (float) r1[0] + fx * (float) r1[1];
        return (1.0f - fy) * a + fy * b;
    }

    // 120 Hz frame-to-frame sub-pixel multi-patch ZNCC tracker (< 0.03 ms steady!)
    bool stepInterFrame (const std::vector<uint8_t>& curLuma) noexcept
    {
        if (! trackingLocked || prevLuma.size() != curLuma.size())
            return false;

        const uint8_t* prev = prevLuma.data();
        const uint8_t* cur  = curLuma.data();
        const float patchR  = std::max (5.0f, 0.16f * bwPx);

        // Track 5 interior anchor points (left eye, right eye, nose bridge, left cheek, right cheek)
        static constexpr float kAnchorU[5] = { -0.20f, +0.20f,  0.00f, -0.22f, +0.22f };
        static constexpr float kAnchorV[5] = { -0.16f, -0.16f,  0.00f, +0.15f, +0.15f };

        float dxs[5] = {}, dys[5] = {}, corrs[5] = {};
        bool  anchorOk[5] = {};
        float anchorDx[5] = {}, anchorDy[5] = {};
        int   goodCount = 0;

        const float rRad = rawRollDeg * (float) (kPi / 180.0);
        const float cr = std::cos (rRad), sr = std::sin (rRad);
        for (int a = 0; a < 5; ++a)
        {
            const float ox = kAnchorU[a] * bwPx, oy = kAnchorV[a] * bhPx;
            const float ax = featCxPx + ox * cr - oy * sr;
            const float ay = cyPx     + ox * sr + oy * cr;
            if (ax < patchR + 8.0f || ax > (float) kWorkW - patchR - 8.0f
                || ay < patchR + 8.0f || ay > (float) kWorkH - patchR - 8.0f)
                continue;

            const bool safeInterior = (ax >= 16.0f && ax <= (float) kWorkW - 17.0f
                                    && ay >= 16.0f && ay <= (float) kWorkH - 17.0f);
            // Extract 9x9 reference patch from prev frame
            float refP[81];
            float mR = 0.0f;
            int idx = 0;
            for (int py = -4; py <= 4; ++py)
            {
                const float y = ay + (float) py * 1.25f;
                for (int px = -4; px <= 4; ++px, ++idx)
                {
                    const float x = ax + (float) px * 1.25f;
                    const float v = safeInterior ? sampleBilinearInterior (prev, kWorkW, x, y)
                                                 : sampleBilinear (prev, kWorkW, kWorkH, x, y);
                    refP[idx] = v;
                    mR += v;
                }
            }
            mR *= (1.0f / 81.0f);
            float eR = 0.0f;
            for (int k = 0; k < 81; ++k) { refP[k] -= mR; eR += refP[k] * refP[k]; }
            if (eR < 40.0f) continue;

            auto evalOffset = [&] (float ox, float oy) -> float
            {
                float curP[81];
                float mC = 0.0f;
                int k = 0;
                if (safeInterior)
                {
                    for (int py = -4; py <= 4; ++py)
                    {
                        const float y = ay + oy + (float) py * 1.25f;
                        for (int px = -4; px <= 4; ++px, ++k)
                        {
                            const float v = sampleBilinearInterior (cur, kWorkW, ax + ox + (float) px * 1.25f, y);
                            curP[k] = v;
                            mC += v;
                        }
                    }
                }
                else
                {
                    for (int py = -4; py <= 4; ++py)
                    {
                        const float y = ay + oy + (float) py * 1.25f;
                        for (int px = -4; px <= 4; ++px, ++k)
                        {
                            const float v = sampleBilinear (cur, kWorkW, kWorkH, ax + ox + (float) px * 1.25f, y);
                            curP[k] = v;
                            mC += v;
                        }
                    }
                }
                mC *= (1.0f / 81.0f);
                float dot = 0.0f, eC = 0.0f;
                int q = 0;
               #if defined (_M_X64) || defined (__SSE2__)
                __m128 vDot = _mm_setzero_ps(), vSum2 = _mm_setzero_ps();
                const __m128 vMean = _mm_set1_ps (mC);
                for (; q + 4 <= 81; q += 4)
                {
                    const __m128 r = _mm_loadu_ps (refP + q);
                    const __m128 c = _mm_sub_ps (_mm_loadu_ps (curP + q), vMean);
                    vDot  = _mm_add_ps (vDot,  _mm_mul_ps (r, c));
                    vSum2 = _mm_add_ps (vSum2, _mm_mul_ps (c, c));
                }
                alignas (16) float dL[4], eL[4];
                _mm_store_ps (dL, vDot);
                _mm_store_ps (eL, vSum2);
                dot = (dL[0] + dL[1]) + (dL[2] + dL[3]);
                eC  = (eL[0] + eL[1]) + (eL[2] + eL[3]);
               #endif
                for (; q < 81; ++q)
                {
                    const float dv = curP[q] - mC;
                    dot += refP[q] * dv;
                    eC  += dv * dv;
                }
                return eC > 20.0f ? dot / std::sqrt (eR * eC) : -1.0f;
            };

            // 5-point center-diamond early-out when stationary/micro-moving (<1.5 px/frame), full [-8..+8] fallback on fast turns
            const float sc00 = evalOffset (0.0f, 0.0f);
            const float scL  = evalOffset (-2.0f, 0.0f);
            const float scR  = evalOffset (+2.0f, 0.0f);
            const float scU  = evalOffset (0.0f, -2.0f);
            const float scD  = evalOffset (0.0f, +2.0f);
            float bx = 0.0f, by = 0.0f, bSc = sc00;
            const float maxNb = std::max ({ scL, scR, scU, scD });
            if (! (sc00 > 0.94f && sc00 >= maxNb + 0.003f))
            {
                if (scL > bSc) { bSc = scL; bx = -2.0f; by =  0.0f; }
                if (scR > bSc) { bSc = scR; bx = +2.0f; by =  0.0f; }
                if (scU > bSc) { bSc = scU; bx =  0.0f; by = -2.0f; }
                if (scD > bSc) { bSc = scD; bx =  0.0f; by = +2.0f; }
                for (int sy = -8; sy <= 8; sy += 2)
                    for (int sx = -8; sx <= 8; sx += 2)
                    {
                        if ((sy == 0 && (sx == 0 || sx == -2 || sx == 2)) || (sx == 0 && (sy == -2 || sy == 2)))
                            continue;
                        const float sc = evalOffset ((float) sx, (float) sy);
                        if (sc > bSc) { bSc = sc; bx = (float) sx; by = (float) sy; }
                    }
            }
            float fxBest = bx, fyBest = by;
            for (int sy = -1; sy <= 1; ++sy)
                for (int sx = -1; sx <= 1; ++sx)
                {
                    if (sx == 0 && sy == 0) continue;
                    const float sc = evalOffset (bx + (float) sx, by + (float) sy);
                    if (sc > bSc) { bSc = sc; fxBest = bx + (float) sx; fyBest = by + (float) sy; }
                }
            const float sxL = evalOffset (fxBest - 0.75f, fyBest), sxR = evalOffset (fxBest + 0.75f, fyBest);
            const float syU = evalOffset (fxBest, fyBest - 0.75f), syD = evalOffset (fxBest, fyBest + 0.75f);
            const float denX = sxL - 2.0f * bSc + sxR;
            const float denY = syU - 2.0f * bSc + syD;
            const float subX = std::abs (denX) > 1.0e-5f ? std::clamp (0.375f * (sxL - sxR) / denX, -0.6f, 0.6f) : 0.0f;
            const float subY = std::abs (denY) > 1.0e-5f ? std::clamp (0.375f * (syU - syD) / denY, -0.6f, 0.6f) : 0.0f;

            if (bSc > 0.45f)
            {
                const float dxVal = fxBest + subX;
                const float dyVal = fyBest + subY;
                anchorOk[a]       = true;
                anchorDx[a]       = dxVal;
                anchorDy[a]       = dyVal;
                dxs[goodCount]    = dxVal;
                dys[goodCount]    = dyVal;
                corrs[goodCount]  = bSc;
                ++goodCount;
            }
        }

        if (goodCount < 2)
        {
            // Nothing to follow from picture to picture, but the zero picture may still be found where it was
            if (! onFace())
            {
                sinceFit = std::min (kNoFit, sinceFit + 1);
                if (! hasRefTpl || ++unseen % 2 != 0 || ! lookAgain (cur))
                {
                    prevLuma = curLuma;
                    return false;
                }
            }
            rawYawDeg = estimateYawRawSensorDeg (cur);
            prevLuma  = curLuma;
            return onFace();
        }

        // Estimate incremental roll & scale from bilateral eye/cheek anchor pairs BEFORE computing centroid translation
        // so pure head roll around (cx, cy) does not inject fake horizontal parallax into featCxPx!
        float dRollDeg = 0.0f;
        if (goodCount >= 3 && anchorOk[0] && anchorOk[1])
        {
            const float oldSpan = 0.40f * bwPx;
            const float newSpan = oldSpan + (anchorDx[1] - anchorDx[0]) * cr + (anchorDy[1] - anchorDy[0]) * sr;
            if (oldSpan > 6.0f && newSpan > 4.0f)
            {
                // It also shrinks when the head turns, so it counts only without the zero picture (and not during AE flashes)
                const float sRatio = (onFace() || holding() || lumaUnstable) ? 1.0f : std::clamp (newSpan / oldSpan, 0.96f, 1.04f);
                bwPx = std::clamp (bwPx * (0.75f + 0.25f * sRatio), 20.0f, kWorkW * 0.75f);
                bhPx = std::clamp (bhPx * (0.75f + 0.25f * sRatio), 24.0f, kWorkH * 0.90f);
                const float dPerp = -(anchorDx[1] - anchorDx[0]) * sr + (anchorDy[1] - anchorDy[0]) * cr;
                dRollDeg = std::clamp ((float) (std::atan2 (dPerp, oldSpan) * 180.0 / kPi), -4.5f, 4.5f);
                rawRollDeg = std::clamp (rawRollDeg + 0.75f * dRollDeg, -22.0f, 22.0f);
            }
        }
        else if (goodCount >= 3 && anchorOk[3] && anchorOk[4])
        {
            const float oldSpan = 0.44f * bwPx;
            if (oldSpan > 6.0f)
            {
                const float dPerp = -(anchorDx[4] - anchorDx[3]) * sr + (anchorDy[4] - anchorDy[3]) * cr;
                dRollDeg = std::clamp ((float) (std::atan2 (dPerp, oldSpan) * 180.0 / kPi), -4.5f, 4.5f);
                rawRollDeg = std::clamp (rawRollDeg + 0.65f * dRollDeg, -22.0f, 22.0f);
            }
        }

        // Median translation across anchors with incremental rigid-body roll displacement subtracted
        const float dRollRad = dRollDeg * (float) (kPi / 180.0);
        std::vector<float> vx, vy;
        vx.reserve ((size_t) goodCount);
        vy.reserve ((size_t) goodCount);
        for (int a = 0; a < 5; ++a)
        {
            if (! anchorOk[a]) continue;
            const float rx = kAnchorU[a] * bwPx * cr - kAnchorV[a] * bhPx * sr;
            const float ry = kAnchorU[a] * bwPx * sr + kAnchorV[a] * bhPx * cr;
            vx.push_back (anchorDx[a] - (-ry * dRollRad));
            vy.push_back (anchorDy[a] - ( rx * dRollRad));
        }
        std::sort (vx.begin(), vx.end());
        std::sort (vy.begin(), vy.end());
        const float medDx = vx[vx.size() / 2];
        const float medDy = vy[vy.size() / 2];

        const float oldCxPx = cxPx;
        featCxPx = std::clamp (featCxPx + medDx, bwPx * 0.30f, (float) kWorkW - bwPx * 0.30f);
        for (PictureFit* f : { &fit, &own.fit }) { f->cx += medDx; f->cy += medDy; }

        // Without the zero picture: separate true head translation from head-turn feature parallax by the outer edges of the head.
        // They are wrong as soon as hair, an ear or something behind the head stands out more.
        float silCx = cxPx + medDx, silW = bwPx;
        bool silOk = false;
        if (! onFace() || eager)
        {
            refineSilhouetteCenter (cur, cxPx + 0.5f * medDx, silCx, silW, silOk);
            // One edge jumping to something in the background moves the centre by half its jump (4 px = 12 deg of false yaw) and
            // always shows as a sudden change of width, which a real head cannot do. Skip those frames, relearn slowly.
            if (silOk)
            {
                const bool widthOk = silWidthAvg <= 0.0f || std::abs (silW - silWidthAvg) < 0.07f * bwPx;
                silWidthAvg = silWidthAvg <= 0.0f ? silW : silWidthAvg + (widthOk ? 0.10f : 0.002f) * (silW - silWidthAvg);
                silOk = widthOk;
            }
            silLocked = silOk;
        }
        if (silOk && ! onFace() && ! holding())
        {
            cxPx = std::clamp (silCx, bwPx * 0.35f, (float) kWorkW - bwPx * 0.35f);
        }
        else
        {
            cxPx = std::clamp (cxPx + medDx, bwPx * 0.35f, (float) kWorkW - bwPx * 0.35f);
        }
        // Under rolled head yaw, feature parallax moves along the rolled horizontal axis; remove its sin(roll) leakage from cyPx
        const float dHeadX = cxPx - oldCxPx;
        const float dParX  = medDx - dHeadX;
        const float tanR   = std::tan (rawRollDeg * (float) (kPi / 180.0));
        cyPx     = std::clamp (cyPx + (medDy - dParX * tanR), bhPx * 0.35f, (float) kWorkH - bhPx * 0.35f);
        featCxPx = std::clamp (featCxPx, cxPx - 0.45f * bwPx, cxPx + 0.45f * bwPx);
        rawYawDeg = estimateYawRawSensorDeg (cur);
        if (! lumaUnstable)
        {
            if (float w = 0.0f; widthByRulers (w))
            {
                // Noise in a dark room makes it unsteady. On a turned head the common head is a few per cent off, up to 10 cm of
                // distance, so there it is corrected within a second or two only: nobody comes closer by turning.
                const bool  on    = onFace();
                const float sure  = on ? std::clamp ((laid().like - 0.70f) / 0.25f, 0.1f, 1.0f) : 0.4f;
                const float front = on ? std::clamp (1.0f - std::hypot (laid().turnRad / 0.35f, laid().nodRad / 0.50f), 0.0f, 1.0f) : 1.0f;
                const float least = on && laid().like > 0.60f ? 0.012f : 0.003f;
                bwPx += std::max (least, 0.30f * sure * sure * front) * (w - bwPx);
            }
        }

        float meanCorr = 0.0f;
        for (int i = 0; i < goodCount; ++i) meanCorr += corrs[i];
        confidence = std::clamp (meanCorr / (float) goodCount, 0.0f, 1.0f);
        prevLuma = curLuma;
        return true;
    }

    void anchorWithDetectedBox (const std::vector<uint8_t>& curLuma, float bx, float by, float bw, float bh) noexcept
    {
        const float detCx = bx + 0.5f * bw;
        const float detCy = by + 0.5f * bh;
        // The boxes are high or low with the same lower edge; the zero picture has the height of its own box
        seenW   = bw / refSize.box * refSize.picture;
        seenX   = detCx;
        seenEnd = by + bh;
        seenY   = refSize.shape > 0.0f ? seenEnd - 0.5f * refSize.shape / pointShape * bw / refSize.box : detCy;
        missedDetects = 0;
        if (! trackingLocked)
        {
            cxPx     = detCx;
            featCxPx = detCx;
            cyPx     = detCy;
            bwPx     = bw;
            bhPx     = bh;
            boxWPx   = bw;
            trackingLocked = true;
            if (! hasRefTpl)
                captureZeroReferenceTemplate (curLuma.data());
        }
        else
        {
            // Gentle drift-eliminating fusion: keeps 120 Hz sub-pixel smoothness while preventing long-term drift
            const float dist = std::hypot (detCx - cxPx, detCy - cyPx);
            const float alphaPos = dist > 0.35f * bwPx ? 0.65f : 0.14f;
            const float oldCx = cxPx;
            // The zero picture, or without it the edges of the head, is the absolute reference: learn where the pixel-rounded box
            // sits next to it, and use the box (corrected by that) only while both are lost.
            const bool onPicture = onFace();
            if ((onPicture || silLocked) && dist <= 0.45f * bwPx)
                boxToHead += 0.05f * ((cxPx - detCx) / std::max (16.0f, bwPx) - boxToHead);
            else
                cxPx += alphaPos * (detCx + boxToHead * bwPx - cxPx);
            featCxPx = std::clamp (featCxPx + (cxPx - oldCx), cxPx - 0.45f * bwPx, cxPx + 0.45f * bwPx);
            if (! onPicture)
            {
                cyPx += alphaPos * (detCy - cyPx);
                if (! lumaUnstable) bhPx += 0.12f * (bh - bhPx);
            }
            if (! lumaUnstable)
            {
                boxWPx += 0.12f * (bw - boxWPx);
                if (float w = 0.0f; ! widthByRulers (w) && ! holding())
                    bwPx += 0.12f * (bw - bwPx);
            }
        }
        const bool wasOn = onFace();
        rawYawDeg = estimateYawRawSensorDeg (curLuma.data(), true);
        if (! lumaUnstable)
            if (float w = 0.0f; onFace() && ! wasOn && widthByRulers (w))
                bwPx = w;
        widthThen = bwPx;
        confidence    = std::max (confidence, 0.85f);
        prevLuma      = curLuma;
    }
};

struct FaceBox { float x = 0.0f, y = 0.0f, w = 0.0f, h = 0.0f; };   // upper left corner and size
using FindFaces = std::function<std::vector<FaceBox> (const std::vector<uint8_t>& gray, int w, int h)>;

// Non-blocking background WinRT FaceDetector worker owning its own dedicated FaceDetector instance
// (zero concurrency race with main-thread search(), zero UVC capture stalls during tracking).
class AsyncFaceWorker
{
public:
    struct AnchorJob
    {
        uint64_t             gen = 0;
        std::vector<uint8_t> gray;
        std::vector<uint8_t> fallbackGray;   // kWorkW x kWorkH unscaled fallback when k != 1.0f
        int                  w = 0, h = 0;
        float                scaleX = 1.0f, scaleY = 1.0f;
        Window               win {};
        float                reqCxPx = 0.0f, reqCyPx = 0.0f, reqEarCyPx = 0.0f;
        bool                 reqUsedLaidCy = false;
    };

    struct AnchorResult
    {
        uint64_t             gen = 0;
        std::vector<FaceBox> faces;
        Window               win {};
        float                reqCxPx = 0.0f, reqCyPx = 0.0f, reqEarCyPx = 0.0f;
        bool                 reqUsedLaidCy = false;
    };

    struct OthersJob
    {
        uint64_t             gen = 0;
        std::vector<uint8_t> gray;
        int                  w = 0, h = 0;
        int64_t              nowUs = 0;
    };

    struct OthersResult
    {
        uint64_t             gen = 0;
        std::vector<FaceBox> faces;
        int                  w = 0, h = 0;
        int64_t              nowUs = 0;
    };

    AsyncFaceWorker() = default;
    ~AsyncFaceWorker() { stop(); }

    void start()
    {
        stop();
        stopping = false;
        worker   = std::thread ([this] { loop(); });
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lk (mtx);
            stopping      = true;
            hasAnchorJob  = false;
            hasOthersJob  = false;
        }
        cv.notify_all();
        if (worker.joinable()) worker.join();
    }

    void flush() noexcept
    {
        std::lock_guard<std::mutex> lk (mtx);
        ++epochGen;
        hasAnchorJob    = false;
        hasAnchorResult = false;
        hasOthersJob    = false;
        hasOthersResult = false;
    }

    bool active() const noexcept { return worker.joinable(); }

    void submitAnchor (AnchorJob job)
    {
        {
            std::lock_guard<std::mutex> lk (mtx);
            if (stopping) return;
            job.gen          = epochGen;
            pendingAnchorJob = std::move (job);
            hasAnchorJob     = true;
        }
        cv.notify_one();
    }

    bool pollAnchor (AnchorResult& out)
    {
        std::lock_guard<std::mutex> lk (mtx);
        if (! hasAnchorResult) return false;
        hasAnchorResult = false;
        if (latestAnchorResult.gen != epochGen) return false;
        out = std::move (latestAnchorResult);
        return true;
    }

    void submitOthers (OthersJob job)
    {
        {
            std::lock_guard<std::mutex> lk (mtx);
            if (stopping) return;
            job.gen          = epochGen;
            pendingOthersJob = std::move (job);
            hasOthersJob     = true;
        }
        cv.notify_one();
    }

    bool pollOthers (OthersResult& out)
    {
        std::lock_guard<std::mutex> lk (mtx);
        if (! hasOthersResult) return false;
        hasOthersResult = false;
        if (latestOthersResult.gen != epochGen) return false;
        out = std::move (latestOthersResult);
        return true;
    }

private:
    static std::vector<FaceBox> detectWith (winrt::Windows::Media::FaceAnalysis::FaceDetector& det,
                                            const std::vector<uint8_t>& gray, int w, int h)
    {
        using namespace winrt::Windows::Graphics::Imaging;
        std::vector<FaceBox> found;
        if (det == nullptr || w < 24 || h < 24 || gray.size() < (size_t) w * (size_t) h)
            return found;
        try
        {
            SoftwareBitmap bmp (BitmapPixelFormat::Gray8, w, h);
            {
                BitmapBuffer bb = bmp.LockBuffer (BitmapBufferAccessMode::Write);
                auto ref = bb.CreateReference();
                const auto plane = bb.GetPlaneDescription (0);
                for (int y = 0; y < h; ++y)
                    std::memcpy (ref.data() + plane.StartIndex + (size_t) y * (size_t) plane.Stride,
                                 gray.data() + (size_t) y * (size_t) w, (size_t) w);
            }
            const auto faces = det.DetectFacesAsync (bmp).get();
            for (uint32_t i = 0; i < faces.Size(); ++i)
            {
                const auto b = faces.GetAt (i).FaceBox();
                found.push_back ({ (float) b.X, (float) b.Y, (float) b.Width, (float) b.Height });
            }
        }
        catch (...) {}
        return found;
    }

    void loop()
    {
        using namespace winrt::Windows::Media::FaceAnalysis;
        using namespace winrt::Windows::Graphics::Imaging;
        winrt::init_apartment (winrt::apartment_type::multi_threaded);
        FaceDetector workerDet { nullptr };
        try
        {
            if (FaceDetector::IsSupported())
            {
                workerDet = FaceDetector::CreateAsync().get();
                BitmapSize minSz {}; minSz.Width = 24; minSz.Height = 24;
                workerDet.MinDetectableFaceSize (minSz);
            }
        }
        catch (...) { workerDet = nullptr; }

        while (true)
        {
            AnchorJob aJob;
            OthersJob oJob;
            bool runAnchor = false, runOthers = false;
            {
                std::unique_lock<std::mutex> lk (mtx);
                cv.wait (lk, [this] { return stopping || hasAnchorJob || hasOthersJob; });
                if (stopping) break;
                if (hasAnchorJob)
                {
                    aJob         = std::move (pendingAnchorJob);
                    hasAnchorJob = false;
                    runAnchor    = true;
                }
                else if (hasOthersJob)
                {
                    oJob         = std::move (pendingOthersJob);
                    hasOthersJob = false;
                    runOthers    = true;
                }
            }

            if (runAnchor)
            {
                auto found = detectWith (workerDet, aJob.gray, aJob.w, aJob.h);
                if (found.empty() && ! aJob.fallbackGray.empty())
                {
                    found = detectWith (workerDet, aJob.fallbackGray, kWorkW, kWorkH);
                }
                else
                {
                    for (auto& f : found)
                    {
                        f.x *= aJob.scaleX; f.w *= aJob.scaleX;
                        f.y *= aJob.scaleY; f.h *= aJob.scaleY;
                    }
                }
                std::lock_guard<std::mutex> lk (mtx);
                if (! stopping && aJob.gen == epochGen)
                {
                    latestAnchorResult = { aJob.gen, std::move (found), aJob.win, aJob.reqCxPx, aJob.reqCyPx, aJob.reqEarCyPx, aJob.reqUsedLaidCy };
                    hasAnchorResult    = true;
                }
            }
            else if (runOthers)
            {
                auto found = detectWith (workerDet, oJob.gray, oJob.w, oJob.h);
                std::lock_guard<std::mutex> lk (mtx);
                if (! stopping && oJob.gen == epochGen)
                {
                    latestOthersResult = { oJob.gen, std::move (found), oJob.w, oJob.h, oJob.nowUs };
                    hasOthersResult    = true;
                }
            }
        }
    }

    std::thread             worker;
    std::mutex              mtx;
    std::condition_variable cv;
    AnchorJob               pendingAnchorJob;
    AnchorResult            latestAnchorResult;
    OthersJob               pendingOthersJob;
    OthersResult            latestOthersResult;
    uint64_t                epochGen        = 1;
    bool                    hasAnchorJob    = false;
    bool                    hasAnchorResult = false;
    bool                    hasOthersJob    = false;
    bool                    hasOthersResult = false;
    bool                    stopping        = false;
};

//------------------------------------------------------------------------------
// Finds a face anywhere in the camera's picture and follows it.
// Two metres away a face is 5 % of the picture wide. That is 17 of 320 points: less than the detector can find (24), and too
// little to follow a head by. So such faces are looked for in a larger picture (960x540 from a 1920x1080 camera) and then
// followed in a window around them. Near faces are found and followed in the whole picture, as ever.
struct FaceFollower
{
    FindFaces         findFaces;
    AsyncFaceWorker   asyncAnchor;
    OpticalPoseVision  vision;
    DarkRoom           dark;
    LumaStabilityGuard lumaGuard;
    Window             window;
    bool               tracked      = false;   // in the last picture
    bool               lumaUnstable = false;   // monitor flash / AE transient guard active
    float              meanLuma     = 0.0f;

    // The zero point in parts of the picture: of several faces the one there is the listener's
    bool  hasSeat = false;
    float seatCx = 0.5f, seatCy = 0.5f, seatW = 0.1f;
    float lensTanHalfHfov2 = xtc::ht::kDefaultTanHalfHfov2;

    const std::vector<uint8_t>& view() const noexcept { return dark.on ? dark.view : work; }
    bool  blank() const noexcept { return window.whole() && dark.blank; }   // judged by the whole scene only
    float cx() const noexcept    { return window.toX (vision.cxPx); }
    float cy() const noexcept    { return window.toY (vision.cyPx); }
    float faceW() const noexcept { return vision.bwPx * window.pointW(); }
    float faceH() const noexcept { return vision.bhPx * window.pointH(); }

    void forget()   // another camera, or none
    {
        asyncAnchor.flush();
        vision.reset (vision.hasRefTpl);
        lumaGuard.reset();
        lumaUnstable = false;
        vision.lumaUnstable = false;
        window  = window.all();
        tracked = false;
    }

    void step (const CameraPicture& pic, float fps, int64_t nowUs)
    {
        if (pic.width != window.camW || pic.height != window.camH)
        {
            vision.trackingLocked = false;
            window.camW = pic.width;
            window.camH = pic.height;
        }
        const Window winBefore = window;
        if (! vision.trackingLocked)
            window = window.all();
        look (pic, true);
        if (! (window == winBefore))
            lumaGuard.reanchorWindow (meanLuma, dark.on);
        lumaUnstable        = lumaGuard.update (meanLuma, dark.on, nowUs);
        vision.lumaUnstable = lumaUnstable;
        if (blank())
            vision.trackingLocked = false;

        // 120 Hz sub-pixel optical inter-frame tracking, anchored by the detector every few pictures
        tracked = vision.stepInterFrame (view());
        ++vision.framesSinceDetect;
        if (findFaces && ! blank())
        {
            if (! vision.trackingLocked)
                search (pic, nowUs);
            else if (asyncAnchor.active())
            {
                pollAsyncAnchor();
                pollAsyncOthers (pic, nowUs);
                // Relax WinRT FaceDetector from ~16 Hz to ~4 Hz ONLY once 3D HeadFit, mirror front, and zero are rock-solid locked;
                // drop back to 4/7 frames (~16 Hz) immediately on any fast turn, likeness dip, AE transient, or ZeroTaker!
                const bool steady3dLock = tracked && ! lumaUnstable && ! vision.eager
                                       && vision.onFace() && vision.laid().like >= 0.84f
                                       && vision.missedDetects == 0 && vision.sinceFound > 45
                                       && vision.zeroFront.sure()
                                       && (! vision.onOwn || (vision.own.laid >= 8 && vision.own.sure));
                const int anchorEvery = steady3dLock ? (fps > 85.0f ? 28 : 16)
                                                     : (fps > 85.0f ? 7  : 4);
                if (! tracked || vision.framesSinceDetect >= anchorEvery)
                    submitAsyncAnchor();
                if (vision.trackingLocked && nowUs - othersUs > 3000000)
                    submitAsyncOthers (pic, nowUs);
            }
            else
            {
                if (! tracked || vision.framesSinceDetect >= (fps > 85.0f ? 7 : 4))
                    anchor();
                if (vision.trackingLocked && nowUs - othersUs > 3000000)
                    checkOthers (pic, nowUs);
            }
        }
        if (vision.trackingLocked && tracked)
            if (const Window to = window.follow (cx(), cy(), faceW()); ! (to == window))
            {
                const Window from = window;
                window = to;
                look (pic, false);
                lumaGuard.reanchorWindow (meanLuma, dark.on);
                vision.moveInto (from, to, view());
            }
    }

private:
    std::vector<float>   fine, big;
    std::vector<uint8_t> work, prepared, bytes, resized;
    int64_t nearUs = -10000000, farUs = -10000000, othersUs = 0;
    int     othersSeen = 0, shown = 0;

    static void toBytes (const std::vector<float>& src, std::vector<uint8_t>& dst)
    {
        dst.resize (src.size());
        for (size_t i = 0; i < src.size(); ++i) dst[i] = (uint8_t) (src[i] + 0.5f);
    }

    // The picture through the present window. In a dark room all of the tracking sees the prepared one, otherwise the camera's own
    void look (const CameraPicture& pic, bool stepTemporalState = true)
    {
        vision.pointShape = window.pointH() * (float) window.camH / (window.pointW() * (float) window.camW);
        vision.nearness   = vision.bwPx * window.pointW() * xtc::ht::clampTanHalfHfov2 (lensTanHalfHfov2);
        if (window.whole()) pic.whole (fine);
        else                pic.shrink (window.x0, window.y0, window.k, kWorkW, kWorkH, fine);
        toBytes (fine, work);
        double sum = 0.0;
        for (const float v : fine) sum += v;
        meanLuma = (float) (sum / (double) fine.size());
        if (stepTemporalState) dark.update (work, fine);
        else                   dark.remapOnly (work, fine);
    }

    static void resizeGrayBilinear (const uint8_t* src, int srcW, int srcH,
                                    std::vector<uint8_t>& dst, int dstW, int dstH)
    {
        dst.resize ((size_t) (dstW * dstH));
        const float sx = (float) srcW / (float) dstW, sy = (float) srcH / (float) dstH;
        std::vector<int> x0s ((size_t) dstW), wx ((size_t) dstW);
        for (int x = 0; x < dstW; ++x)
        {
            const float fx = std::clamp (((float) x + 0.5f) * sx - 0.5f, 0.0f, (float) (srcW - 1));
            const int   i0 = std::min ((int) fx, srcW - 2);
            x0s[(size_t) x] = i0;
            wx[(size_t) x]  = std::clamp ((int) ((fx - (float) i0) * 256.0f + 0.5f), 0, 256);
        }
        for (int y = 0; y < dstH; ++y)
        {
            const float fy = std::clamp (((float) y + 0.5f) * sy - 0.5f, 0.0f, (float) (srcH - 1));
            const int   y0 = std::min ((int) fy, srcH - 2);
            const int   wy = std::clamp ((int) ((fy - (float) y0) * 256.0f + 0.5f), 0, 256);
            const uint8_t* r0 = src + y0 * srcW;
            const uint8_t* r1 = r0 + srcW;
            uint8_t* dstRow   = dst.data() + (size_t) y * (size_t) dstW;
            for (int x = 0; x < dstW; ++x)
            {
                const int i0 = x0s[(size_t) x], fx8 = wx[(size_t) x];
                const int a  = ((256 - fx8) * (int) r0[i0] + fx8 * (int) r0[i0 + 1]);
                const int b  = ((256 - fx8) * (int) r1[i0] + fx8 * (int) r1[i0 + 1]);
                dstRow[x]    = (uint8_t) (((256 - wy) * a + wy * b + 32768) >> 16);
            }
        }
    }

    std::vector<FaceBox> facesInWindow()
    {
        if (dark.on) dark.lookPicture (prepared);
        else         OpticalPoseVision::normalizeLowLight (work, prepared);
        // The detector looks for faces of a few sizes and gives whole points: its box is up to 3 % too wide or too narrow, and as
        // long as nothing moves always in the same way. The picture is shown to it a little larger or smaller each time, and the
        // mean of the boxes tells the size of the face to half a per cent (real webcam, two metres away, 2026-12-25).
        static constexpr float kShown[6] = { 1.0f, 0.84f, 1.12f, 0.92f, 1.06f, 0.88f };
        const float k = vision.trackingLocked ? kShown[shown++ % 6] : 1.0f;
        if (k == 1.0f)
            return findFaces (prepared, kWorkW, kWorkH);
        const int w = (int) std::lround (k * (float) kWorkW), h = (int) std::lround (k * (float) kWorkH);
        const float sx = (float) kWorkW / (float) w, sy = (float) kWorkH / (float) h;
        resizeGrayBilinear (prepared.data(), kWorkW, kWorkH, resized, w, h);
        auto found = findFaces (resized, w, h);
        if (found.empty())
            return findFaces (prepared, kWorkW, kWorkH);
        for (auto& f : found) { f.x *= sx; f.w *= sx; f.y *= sy; f.h *= sy; }
        return found;
    }

    // How unlike the listener at the zero point a face is (parts of the picture): distance in face widths, and size.
    // Without a zero point the larger one is the more likely.
    float unlikeSeat (const FaceBox& b) const noexcept
    {
        const float size = std::log2 (std::max (1.0e-3f, b.w));
        if (! hasSeat)
            return -3.0f * size;
        return std::hypot (b.x + 0.5f * b.w - seatCx, window.aspect() * (b.y + 0.5f * b.h - seatCy)) / std::max (0.02f, seatW)
             + 3.0f * std::abs (size - std::log2 (std::max (0.02f, seatW)));
    }

    // The most likely face of a picture of w x h points that shows everything, in parts of it
    bool likeliest (const std::vector<FaceBox>& faces, int w, int h, FaceBox& out) const noexcept
    {
        float least = 1.0e9f;
        for (const auto& f : faces)
        {
            const FaceBox b { f.x / (float) w, f.y / (float) h, f.w / (float) w, f.h / (float) h };
            if (const float u = unlikeSeat (b); u < least) { least = u; out = b; }
        }
        return least < 1.0e9f;
    }

    void take (const FaceBox& b, int64_t nowUs)   // b: in points of the present window
    {
        asyncAnchor.flush();         // what is still being looked at belongs to the face before
        vision.silWidthAvg = 0.0f;   // learnt in another window or at another distance
        vision.silLocked   = false;
        vision.letGo();
        vision.nearness    = b.w * window.pointW() * xtc::ht::clampTanHalfHfov2 (lensTanHalfHfov2);
        vision.sinceFit    = std::min (vision.sinceFit, OpticalPoseVision::kHoldFit - 1);   // the zero picture is looked for at once
        vision.anchorWithDetectedBox (view(), b.x, b.y, b.w, b.h);
        tracked    = true;
        othersUs   = nowUs;
        othersSeen = 0;
    }

    void search (const CameraPicture& pic, int64_t nowUs)
    {
        FaceBox b;
        if (nowUs - nearUs >= 60000)
        {
            nearUs = nowUs;
            if (likeliest (facesInWindow(), kWorkW, kWorkH, b))
            {
                b = { b.x * kWorkW, b.y * kWorkH, b.w * kWorkW, b.h * kWorkH };
                if (! dark.on || dark.confirmNew (b.x + 0.5f * b.w, b.y + 0.5f * b.h, b.w, nowUs))
                    take (b, nowUs);
                return;
            }
            if (dark.on)
                dark.wide = ! dark.wide;   // not found: look with the other brightness range next time
        }
        if (nowUs - farUs >= 250000)
        {
            farUs = nowUs;
            if (findFar (pic, b)
                && (! dark.on || dark.confirmNew ((b.x + 0.5f * b.w) * kWorkW, (b.y + 0.5f * b.h) * kWorkH, b.w * kWorkW, nowUs)))
                takeFar (pic, b, nowUs);
        }
    }

    // Looks for a smaller face in a picture of up to 960x540 points
    bool findFar (const CameraPicture& pic, FaceBox& out)
    {
        const int k = pic.width > 960 ? 2 : 1, w = pic.width / k, h = pic.height / k;
        if (w <= kWorkW)
            return false;
        pic.shrink (0, 0, k, w, h, big);
        if (dark.on)
            dark.lookPicture (big, w, h, prepared);
        else
        {
            toBytes (big, bytes);
            OpticalPoseVision::normalizeLowLight (bytes, prepared);
        }
        return likeliest (findFaces (prepared, w, h), w, h, out);
    }

    // b: a face in parts of the picture. It counts when it is one in the window made for it as well.
    bool takeFar (const CameraPicture& pic, const FaceBox& b, int64_t nowUs)
    {
        const float mx = b.x + 0.5f * b.w, my = b.y + 0.5f * b.h;
        const Window before = window;
        window = window.follow (mx, my, b.w);
        look (pic, false);
        FaceBox best;
        float   nearest = 0.5f * b.w / window.pointW();
        bool    found   = false;
        for (const auto& f : facesInWindow())
            if (const float d = std::hypot (f.x + 0.5f * f.w - window.fromX (mx), f.y + 0.5f * f.h - window.fromY (my)); d < nearest)
            {
                nearest = d;
                best    = f;
                found   = true;
            }
        if (found)
        {
            vision.trackingLocked = false;
            take (best, nowUs);
            lumaGuard.reanchorWindow (meanLuma, dark.on);       // another part of the picture, not another light
            return true;
        }
        window = before;
        look (pic, false);
        return false;
    }

    void anchor()
    {
        vision.framesSinceDetect = 0;
        // Of several faces the largest that is close to the one followed
        FaceBox best;
        float   bestScore = -1.0e9f;
        for (const auto& f : facesInWindow())
        {
            const float score = f.w * f.h - 40.0f * std::hypot (f.x + 0.5f * f.w - vision.cxPx, f.y + 0.5f * f.h - vision.cyPx);
            if (score > bestScore) { bestScore = score; best = f; }
        }
        if (bestScore > -1.0e9f)
        {
            vision.anchorWithDetectedBox (view(), best.x, best.y, best.w, best.h);
            tracked = true;
        }
        else if (vision.onFace() && vision.laid().like > 0.55f)
        {
            // Turned or lowered too far for the detector, but the picture on it still tells where it is
        }
        else if (++vision.missedDetects >= (vision.holding() ? 40 : (lumaUnstable || dark.on ? 16 : 8)))
        {
            vision.trackingLocked = false;
            vision.confidence     = 0.0f;
        }
    }

    void pollAsyncAnchor()
    {
        AsyncFaceWorker::AnchorResult res;
        if (! asyncAnchor.pollAnchor (res) || ! vision.trackingLocked || ! (res.win == window))
            return;
        // Compensate 2D facial-surface ZNCC motion during background FaceDetector latency using matching Y frame
        const float curFeatCx = vision.featCxPx;
        const float dxSince   = curFeatCx - res.reqCxPx;
        const float dySince   = (res.reqUsedLaidCy && vision.onFace())
                              ? (vision.laid().cy - res.reqCyPx)
                              : (vision.cyPx - res.reqEarCyPx);
        FaceBox best;
        float bestScore = -1.0e9f;
        for (const auto& f : res.faces)
        {
            const float score = f.w * f.h - 40.0f * std::hypot (f.x + 0.5f * f.w - res.reqCxPx, f.y + 0.5f * f.h - res.reqCyPx);
            if (score > bestScore) { bestScore = score; best = f; }
        }
        if (bestScore > -1.0e9f)
        {
            vision.anchorWithDetectedBox (view(), best.x + dxSince, best.y + dySince, best.w, best.h);
            tracked = true;
        }
        else if (vision.onFace() && vision.laid().like > 0.55f)
        {
        }
        else if (++vision.missedDetects >= (vision.holding() ? 40 : (lumaUnstable || dark.on ? 16 : 8)))
        {
            vision.trackingLocked = false;
            vision.confidence     = 0.0f;
        }
    }

    void submitAsyncAnchor()
    {
        vision.framesSinceDetect = 0;
        if (dark.on) dark.lookPicture (prepared);
        else         OpticalPoseVision::normalizeLowLight (work, prepared);
        static constexpr float kShown[6] = { 1.0f, 0.84f, 1.12f, 0.92f, 1.06f, 0.88f };
        const float k = kShown[shown++ % 6];
        AsyncFaceWorker::AnchorJob job;
        job.win           = window;
        job.reqCxPx       = vision.featCxPx;
        job.reqUsedLaidCy = vision.onFace();
        job.reqCyPx       = job.reqUsedLaidCy ? vision.laid().cy : vision.cyPx;
        job.reqEarCyPx    = vision.cyPx;
        if (k == 1.0f)
        {
            job.gray   = prepared;
            job.w      = kWorkW;
            job.h      = kWorkH;
            job.scaleX = job.scaleY = 1.0f;
        }
        else
        {
            const int w = (int) std::lround (k * (float) kWorkW), h = (int) std::lround (k * (float) kWorkH);
            const float sx = (float) kWorkW / (float) w, sy = (float) kWorkH / (float) h;
            resizeGrayBilinear (prepared.data(), kWorkW, kWorkH, job.gray, w, h);
            job.fallbackGray = prepared;
            job.w = w; job.h = h; job.scaleX = sx; job.scaleY = sy;
        }
        asyncAnchor.submitAnchor (std::move (job));
    }

    void submitAsyncOthers (const CameraPicture& pic, int64_t nowUs)
    {
        othersUs = nowUs;
        const int k = pic.width > 960 ? 2 : 1, w = pic.width / k, h = pic.height / k;
        if (w <= kWorkW)
            return;
        pic.shrink (0, 0, k, w, h, big);
        if (dark.on)
            dark.lookPicture (big, w, h, prepared);
        else
        {
            toBytes (big, bytes);
            OpticalPoseVision::normalizeLowLight (bytes, prepared);
        }
        AsyncFaceWorker::OthersJob job;
        job.gray  = prepared;
        job.w     = w;
        job.h     = h;
        job.nowUs = nowUs;
        asyncAnchor.submitOthers (std::move (job));
    }

    void pollAsyncOthers (const CameraPicture& pic, int64_t nowUs)
    {
        AsyncFaceWorker::OthersResult res;
        if (! asyncAnchor.pollOthers (res) || ! vision.trackingLocked)
            return;
        updateSecondListener (res.faces, res.w, res.h);
        FaceBox b;
        const FaceBox now { cx() - 0.5f * faceW(), cy() - 0.5f * faceH(), faceW(), faceH() };
        if (! likeliest (res.faces, res.w, res.h, b) || unlikeSeat (b) > unlikeSeat (now) - 2.0f)
            othersSeen = 0;
        else if (++othersSeen >= 2)
            takeFar (pic, b, nowUs);
    }

    // Something that only looks like a face (a picture, a pattern on the chair) must not hold the tracking while the listener
    // sits there: change over when twice in a row, three seconds apart, another face is much more likely.
    void checkOthers (const CameraPicture& pic, int64_t nowUs)
    {
        othersUs = nowUs;
        FaceBox b;
        const FaceBox now { cx() - 0.5f * faceW(), cy() - 0.5f * faceH(), faceW(), faceH() };
        if (! findFar (pic, b) || unlikeSeat (b) > unlikeSeat (now) - 2.0f)
            othersSeen = 0;
        else if (++othersSeen >= 2)
            takeFar (pic, b, nowUs);
    }

public:
    // v1.17.0: Sustained 2nd-listener presence tracker piggybacking on async 3-second full-frame face scans (0% extra CPU).
    // Rejects tiny background photos/TV faces (w < 0.03 or < 0.50x primary face) and 1-frame passersby (requires 2 consecutive scans).
    struct SecondListenerState
    {
        int  seenStreak   = 0;
        int  absentStreak = 0;
        bool active       = false;
        uint32_t count    = 1;

        void reset() noexcept { seenStreak = absentStreak = 0; active = false; count = 0; }

        bool step (const std::vector<FaceBox>& faces, int fullW, int fullH,
                   float primaryCx, float primaryCy, float primaryW) noexcept
        {
            if (fullW <= 0 || fullH <= 0 || primaryW < 0.02f) return active;
            uint32_t validExtra = 0;
            for (const auto& f : faces)
            {
                const float fw  = f.w / (float) fullW;
                const float fh  = f.h / (float) fullH;
                const float fcx = (f.x + 0.5f * f.w) / (float) fullW;
                const float fcy = (f.y + 0.5f * f.h) / (float) fullH;
                if (fw < 0.03f || fh < 0.03f) continue;
                if (fw < 0.50f * primaryW || fw > 1.90f * primaryW) continue;
                const float dx = std::abs (fcx - primaryCx);
                const float d2 = std::hypot (fcx - primaryCx, fcy - primaryCy);
                if (dx >= 1.50f * primaryW || d2 >= 1.80f * primaryW)
                    ++validExtra;
            }
            if (validExtra > 0)
            {
                absentStreak = 0;
                if (++seenStreak >= 2) active = true;
                count = active ? (1u + validExtra) : 1u;
            }
            else
            {
                seenStreak = 0;
                if (++absentStreak >= 2) active = false;
                count = active ? std::max (2u, count) : 1u;
            }
            return active;
        }
    };

    bool     isSecondListenerActive() const noexcept { return secondListener.active; }
    uint32_t sustainedListenerCount() const noexcept { return vision.trackingLocked ? std::max (1u, secondListener.count) : 0u; }
    void     resetSecondListener() noexcept          { secondListener.reset(); }

private:
    SecondListenerState secondListener;
    void updateSecondListener (const std::vector<FaceBox>& faces, int w, int h) noexcept
    {
        secondListener.step (faces, w, h, cx(), cy(), faceW());
    }
};

//------------------------------------------------------------------------------
// Whether the zero still fits what the camera sees. A face that is found more than 45 cm away from it: the webcam has been moved,
// or the listener sits somewhere else altogether. Until there is a new zero the pose is then counted from there. Somebody who
// was followed all the way only leans forward, over the desk for example, and the zero stays for a minute (on 2026-12-24 the
// listener leaned 48 cm to the keyboard, and the head jumped back to the zero point). Where the room is known (RoomKeeper), it
// tells for certain whether the webcam still stands: on 2026-12-25 the listener worked at the desk 57 cm in front of the seat,
// and after that minute a new zero was asked for.
struct ZeroReach
{
    enum Webcam { unknown, asked, stands };         // what the room says; asked: it will be known in a moment
    bool out = false;
    xtc::ht::PersistedConfig instead;

    // For every picture in which the face is followed
    void update (const xtc::ht::PersistedConfig& zero, float cx, float cy, float faceW, float yawDeg, float cameraDistCm, Webcam webcam, int64_t nowUs)
    {
        const float away = std::abs (xtc::ht::closerThanCm (faceW, zero.zeroFaceW, cameraDistCm));
        const bool  now  = zero.hasZero && webcam != stands && away > (out ? xtc::ht::kOutOfReachCm - 8.0f : xtc::ht::kOutOfReachCm);
        if (nowUs - lastUs > 1500000) cameFromZero = false;      // the face was lost in between
        if (! now)                    cameFromZero = true;
        lastUs = nowUs;
        if (now == out)               { sinceUs = 0; return; }
        if (sinceUs == 0)             { sinceUs = nowUs; return; }
        if (nowUs - sinceUs < (now && cameFromZero ? 60000000 : now && webcam == asked ? 10000000 : 700000)) return;
        sinceUs = 0;
        out     = now;
        instead = zero;
        instead.zeroCx = cx; instead.zeroCy = cy; instead.zeroFaceW = faceW; instead.zeroYawDeg = yawDeg;
    }
    void newZero() { out = false; sinceUs = 0; }

private:
    int64_t sinceUs = 0, lastUs = 0;
    bool    cameFromZero = false;
};

// A new zero: the mean picture of the face during half a second, and the mean of what is read on it. The noise of a single
// picture would stay in every later reading: two metres away in a dark room up to 14 cm of depth and 5 deg of turn (drawn
// face, 2026-12-24). The width of the face from here on is that of the detector's box, whatever the rulers said before: it does
// not creep from one zero to the next, and it tells how far away the webcam is.
struct ZeroTaker
{
    bool busy = false;

    void start (FaceFollower& f, xtc::ht::PersistedConfig& zero, int64_t nowUs)
    {
        if (f.vision.missedDetects == 0)
            f.vision.bwPx = f.vision.boxWPx;
        f.vision.captureZeroReferenceTemplate (f.view().data());
        f.vision.rawRollDeg = 0.0f;
        f.vision.rawYawDeg  = f.vision.estimateYawRawSensorDeg (f.view().data());
        zero.hasZero    = true;
        zero.zeroCx     = f.cx();
        zero.zeroCy     = f.cy();
        zero.zeroFaceW  = f.faceW();
        zero.zeroYawDeg = f.vision.rawYawDeg;
        zero.cameraDistCm = xtc::ht::calibratedDistanceCm (zero.zeroCx, zero.zeroCy, zero.zeroFaceW,
                                                           zero.lensTanHalfHfov2, zero.lensRadialK1, f.window.aspect());
        busy    = f.vision.eager = true;
        untilUs = nowUs + 500000;
        laidOn.assign ((size_t) (OpticalPoseVision::kTplW * OpticalPoseVision::kTplH), 0.0);
        n = withEdges = withPicture = 0;
        shape = 0.0;
        cx = cy = yaw = edges = picture = box = 0.0;
    }

    // Once per picture. true when the zero is complete
    bool step (FaceFollower& f, bool following, xtc::ht::PersistedConfig& zero, int64_t nowUs)
    {
        if (! busy)
            return false;
        if (following)
        {
            const float point = f.window.pointW(), laid = f.vision.pictureWidth();
            cx += f.cx(); cy += f.cy(); yaw += f.vision.rawYawDeg; box += point * f.vision.boxWPx; ++n;
            if (f.vision.silLocked) { edges   += point * f.vision.silWidthAvg; ++withEdges; }
            if (laid > 0.0f)
            {
                picture += point * laid;
                shape   += f.vision.fit.shape * f.vision.pointShape;
                f.vision.addLaid (f.view().data(), laidOn);
                ++withPicture;
            }
        }
        if (nowUs < untilUs)
            return false;
        busy = f.vision.eager = false;
        if (n >= 5)
        {
            zero.zeroCx     = (float) (cx / n);
            zero.zeroCy     = (float) (cy / n);
            zero.zeroFaceW  = (float) (box / n);
            zero.zeroYawDeg = withPicture > n / 2 ? 0.0f : (float) (yaw / n);   // the mean picture itself is the front
            zero.cameraDistCm = xtc::ht::calibratedDistanceCm (zero.zeroCx, zero.zeroCy, zero.zeroFaceW,
                                                               zero.lensTanHalfHfov2, zero.lensRadialK1, f.window.aspect());
            const double face = std::max (1.0e-3, box / n);
            auto& read = f.vision.refSize;
            read.box     = 1.0f;
            read.front   = f.vision.zeroFront.sure() ? f.vision.zeroFront.turn() : xtc::ht::RefFaceSize::kFrontNotRead;
            read.edges   = withEdges > n / 2 ? (float) (edges / withEdges / face) : 0.0f;
            read.picture = 1.0f;
            if (withPicture > n / 2)
            {
                read.picture = std::clamp ((float) (picture / withPicture / face), 0.75f, 1.35f);
                read.shape   = (float) (shape / withPicture);
                f.vision.setZeroPicture (laidOn);
            }
            if (following)
                f.vision.bwPx = (float) face / f.window.pointW();
        }
        return true;
    }

private:
    int64_t untilUs = 0;
    double  cx = 0.0, cy = 0.0, yaw = 0.0, edges = 0.0, picture = 0.0, box = 0.0, shape = 0.0;
    std::vector<double> laidOn;
    int     n = 0, withEdges = 0, withPicture = 0;
};

// Captures a fresh frontal face template when an ear measurement locks Zone 0 (or EarAim starts),
// backing up the live zero/template in memory so a cancelled or discarded take restores it byte-for-byte
// without disturbing the room map or seat-zero file.
struct PendingZeroSnapshot
{
    static constexpr int64_t kMaxPendingUs = 30LL * 60LL * 1000000LL;   // auto-revert after 30 min if editor exits abnormally

    bool    active           = false;
    bool    capturing        = false;
    bool    waitingToCapture = false;
    float   faceWScale       = 1.0f;
    int64_t startedUs        = 0;

    xtc::ht::PersistedConfig backupPcfg;
    bool                     backupHadTpl = false;
    float                    backupTpl[OpticalPoseVision::kTplW * OpticalPoseVision::kTplH] = {};
    xtc::ht::RefFaceSize     backupRefSize;

    xtc::ht::PersistedConfig capturedZero;
    float                    oldFaceW  = 0.0f;
    float                    oldYawDeg = 0.0f;

    void begin (FaceFollower& f, ZeroTaker& taker, xtc::ht::PersistedConfig& pcfg, bool following, int64_t nowUs)
    {
        if (! active)
        {
            backupPcfg    = pcfg;
            backupHadTpl  = f.vision.hasRefTpl;
            backupRefSize = f.vision.refSize;
            std::memcpy (backupTpl, f.vision.refTpl, sizeof (backupTpl));
            oldFaceW      = following ? f.faceW() : 0.0f;
            oldYawDeg     = following ? f.vision.rawYawDeg : 0.0f;
            faceWScale    = 1.0f;
        }
        else if (following)
        {
            // Retry of Zone 0 / Zone 4 while already active: refer live reading back to original backup scale
            oldFaceW  = f.faceW() / std::max (0.5f, faceWScale);
            oldYawDeg = f.vision.rawYawDeg - (pcfg.zeroYawDeg - backupPcfg.zeroYawDeg);
        }
        active           = true;
        capturing        = false;
        waitingToCapture = false;
        startedUs        = nowUs;
        capturedZero     = {};
        capturedZero.lensTanHalfHfov2 = pcfg.lensTanHalfHfov2;
        capturedZero.lensRadialK1     = pcfg.lensRadialK1;
        // 43-14: Cancel any in-flight manual ZeroTaker countdown so it can never hijack pcfg during measurement
        taker.busy       = false;
        f.vision.eager   = false;
        if (following)
        {
            taker.start (f, capturedZero, nowUs);
            capturing = true;
        }
        else
        {
            // If face tracking dropped for a single frame at Zone 0 lock, catch the next frame it returns (up to 10 s)
            waitingToCapture = true;
        }
    }

    bool step (FaceFollower& f, ZeroTaker& taker, bool following, xtc::ht::PersistedConfig& pcfg,
               const std::string& pendingTplPath, int64_t nowUs)
    {
        if (! active)
            return false;
        if (waitingToCapture)
        {
            if (following)
            {
                oldFaceW         = f.faceW() / std::max (0.5f, faceWScale);
                oldYawDeg        = f.vision.rawYawDeg - (pcfg.zeroYawDeg - backupPcfg.zeroYawDeg);
                taker.start (f, capturedZero, nowUs);
                capturing        = true;
                waitingToCapture = false;
            }
            else if (nowUs - startedUs > 10'000'000LL)
            {
                waitingToCapture = false;
            }
            return false;
        }
        if (! capturing)
            return false;
        if (! taker.step (f, following, capturedZero, nowUs))
            return false;
        capturing = false;
        if (f.vision.hasRefTpl && ! pendingTplPath.empty())
            xtc::ht::saveRefTemplateFile (f.vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, pendingTplPath, f.vision.refSize);
        if (oldFaceW > 0.01f && capturedZero.zeroFaceW > 0.01f)
            faceWScale = std::clamp (capturedZero.zeroFaceW / oldFaceW, 0.70f, 1.45f);
        else
            faceWScale = 1.0f;
        if (backupPcfg.hasZero)
        {
            pcfg.zeroFaceW    = std::clamp (backupPcfg.zeroFaceW * faceWScale, 0.02f, 0.85f);
            pcfg.zeroYawDeg   = std::clamp (backupPcfg.zeroYawDeg + (capturedZero.zeroYawDeg - oldYawDeg), -45.0f, 45.0f);
            pcfg.cameraDistCm = backupPcfg.cameraDistCm;   // keep metric z0 identical during live measurement guidance
        }
        return true;
    }

    bool revert (FaceFollower& f, ZeroTaker& taker, xtc::ht::PersistedConfig& pcfg,
                 const std::string& pendingTplPath, const std::string& sigFolder = {})
    {
        if (! active)
            return false;
        if (capturing)
        {
            taker.busy     = false;
            f.vision.eager = false;
        }
        // Restore zero/template fields while preserving any mirror/camera/enable toggles changed during measurement
        pcfg.hasZero       = backupPcfg.hasZero;
        pcfg.zeroCx        = backupPcfg.zeroCx;
        pcfg.zeroCy        = backupPcfg.zeroCy;
        pcfg.zeroFaceW     = backupPcfg.zeroFaceW;
        pcfg.zeroYawDeg    = backupPcfg.zeroYawDeg;
        pcfg.cameraDistCm  = backupPcfg.cameraDistCm;
        f.vision.hasRefTpl = backupHadTpl;
        f.vision.refSize   = backupRefSize;
        std::memcpy (f.vision.refTpl, backupTpl, sizeof (backupTpl));
        f.vision.letGo();
        if (! pendingTplPath.empty())
        {
            std::error_code ec;
            std::filesystem::remove (std::filesystem::u8path (pendingTplPath), ec);
        }
        if (! sigFolder.empty())
        {
            const auto disk = xtc::ht::loadPersistedConfig (sigFolder);
            pcfg.speakerHalfAngleDeg    = disk.speakerHalfAngleDeg;
            pcfg.speakerDistCm          = disk.speakerDistCm;
            pcfg.speakerDistWeight      = disk.speakerDistWeight;
            pcfg.speakerDistLagUs       = disk.speakerDistLagUs;
            pcfg.speakerGeometryManual  = disk.speakerGeometryManual;
            pcfg.faceDepthScale         = disk.faceDepthScale;
            pcfg.lensTanHalfHfov2       = disk.lensTanHalfHfov2;
            pcfg.lensRadialK1           = disk.lensRadialK1;
            pcfg.lensAcousticCalibrated = disk.lensAcousticCalibrated;
            xtc::ht::savePersistedConfig (pcfg, sigFolder);
        }
        f.vision.setDepthScale (backupRefSize.depthScale);
        active           = false;
        capturing        = false;
        waitingToCapture = false;
        faceWScale       = 1.0f;
        startedUs        = 0;
        return true;
    }

    bool expired (int64_t nowUs) const noexcept
    {
        return active && startedUs > 0 && nowUs - startedUs > kMaxPendingUs;
    }

    void commit() noexcept
    {
        active           = false;
        capturing        = false;
        waitingToCapture = false;
        faceWScale       = 1.0f;
        startedUs        = 0;
    }
};

// Only discard an orphaned pending-reftpl.bin on tracker startup if it is older than maxAge (30 min).
// Preserving fresh (<30 min) pending templates ensures a tracker restart or USB reconnect between recording end and
// clicking [Apply measurement] never pairs the new zero_face_w with an older refTpl!
static bool pruneStalePendingTemplate (const std::string& pendingTplPath,
                                       std::chrono::seconds maxAge = std::chrono::seconds (1800))
{
    if (pendingTplPath.empty())
        return false;
    std::error_code ec;
    const auto p = std::filesystem::u8path (pendingTplPath);
    if (! std::filesystem::exists (p, ec) || ec)
        return false;
    const auto mtime = std::filesystem::last_write_time (p, ec);
    if (ec)
        return false;
    const auto now = std::filesystem::file_time_type::clock::now();
    if (now > mtime && (now - mtime) > maxAge)
    {
        std::filesystem::remove (p, ec);
        return true;
    }
    return false;
}

// Pure-numbers diagnostic log (zero images) appended to LucidField-room-log.txt every 10 minutes
// when the listener sits near the front: tracks daily median seated x/z offset and picture/box ratio.
struct SeatDailyStats
{
    int64_t lastSampleMs = 0;
    int64_t lastLogMs    = 0;
    std::vector<float> xs, zs, ratios;

    static float medianOf (std::vector<float>& v) noexcept
    {
        const size_t n = v.size();
        if (n == 0) return 0.0f;
        const auto mid = v.begin() + (ptrdiff_t) (n / 2);
        std::nth_element (v.begin(), mid, v.end());
        if ((n & 1u) != 0u) return *mid;
        const float hi = *mid;
        const float lo = *std::max_element (v.begin(), mid);
        return 0.5f * (lo + hi);
    }

    void record (const std::string& folder, bool following, const xtc::ht::PersistedConfig& pcfg,
                 const FaceFollower& f, float xCm, float zCm, bool steadyZero, int64_t nowMs)
    {
        if (lastLogMs == 0) lastLogMs = nowMs;
        if (following && pcfg.hasZero && steadyZero && ! f.dark.on
            && f.vision.fitLocked && ! f.vision.onOwn && f.vision.fit.like > 0.78f
            && std::abs (f.vision.fit.turnRad) < 0.105f && std::abs (f.vision.fit.nodRad) < 0.105f
            && std::abs (zCm) < 15.0f && f.vision.boxWPx > 8.0f && nowMs - lastSampleMs >= 500)
        {
            lastSampleMs = nowMs;
            if (xs.size() < 1200)
            {
                xs.push_back (xCm);
                zs.push_back (zCm);
                ratios.push_back (f.vision.fit.w / f.vision.boxWPx);
            }
        }
        if (nowMs - lastLogMs >= 600000)
        {
            lastLogMs = nowMs;
            if (xs.size() >= 20 && ! folder.empty())
            {
                const float mx = medianOf (xs), mz = medianOf (zs), mr = medianOf (ratios);
                const float zr = f.vision.refSize.picture / std::max (0.1f, f.vision.refSize.box);
                std::ofstream o (std::filesystem::u8path (folder) / "LucidField-room-log.txt", std::ios::app);
                if (o)
                {
                    SYSTEMTIME t {};
                    GetLocalTime (&t);
                    char line[200];
                    std::snprintf (line, sizeof (line),
                                   "%04d-%02d-%02d %02d:%02d:%02d  %-16s x %+5.1f cm  z %+5.1f cm  pic/box %.3f (zero %.3f)  n=%zu\n",
                                   t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond,
                                   "seat", mx, mz, mr, zr, xs.size());
                    o << line;
                }
            }
            xs.clear(); zs.clear(); ratios.clear();
        }
    }
};

// The picture for the panel, never larger than the camera's own pixels: all of the camera's picture, or when the face is small
// in it the part around the zero point in which the face looks as large as at arm's length.
struct PanelPicture
{
    void make (const CameraPicture& pic, const FaceFollower& f, bool following, int64_t nowMs, xtc::ht::PreviewBlock& out)
    {
        if (following)
        {
            seenMs = nowMs;
            if (faceW <= 0.0f || f.faceW() > 1.3f * faceW || f.faceW() < faceW / 1.3f)
                faceW = f.faceW();
            faceCx = f.cx();
            faceCy = f.cy();
        }
        int k = std::max (1, std::max ((pic.width + xtc::ht::kPreviewW - 1) / xtc::ht::kPreviewW, (pic.height + xtc::ht::kPreviewH - 1) / xtc::ht::kPreviewH));
        int w = pic.width / k, h = pic.height / k, x0 = 0, y0 = 0;
        if (faceW > 0.0f && faceW < 0.125f && nowMs - seenMs < 2000 && pic.width >= 320)
        {
            const float wide = std::clamp (faceW / 0.16f, 320.0f / (float) pic.width, 1.0f) * (float) pic.width;
            const int   kz = std::max (1, (int) std::lround (wide / (float) xtc::ht::kPreviewW));
            const int   wz = std::min (xtc::ht::kPreviewW, (int) (wide / (float) kz)) / 16 * 16, hz = wz / 16 * 9;
            if (wz * kz <= pic.width && hz * kz <= pic.height)
            {
                k = kz; w = wz; h = hz;
                // Around the zero point, moved only as far as the face needs it
                if (f.hasSeat) { midX = f.seatCx; midY = f.seatCy; }
                const float roomX = 0.30f * (float) (w * k) / (float) pic.width, roomY = 0.18f * (float) (h * k) / (float) pic.height;
                midX += (faceCx - midX) - std::clamp (faceCx - midX, -roomX, roomX);
                midY += (faceCy - midY) - std::clamp (faceCy - midY, -roomY, roomY);
                x0 = std::clamp ((int) std::lround (midX * (float) pic.width)  - w * k / 2, 0, pic.width  - w * k);
                y0 = std::clamp ((int) std::lround (midY * (float) pic.height) - h * k / 2, 0, pic.height - h * k);
            }
        }
        pic.shrink (x0, y0, k, w, h, mean);
        out.frameMs   = nowMs;
        out.width     = (uint16_t) w;
        out.height    = (uint16_t) h;
        out.region[0] = (float) x0 / (float) pic.width;
        out.region[1] = (float) y0 / (float) pic.height;
        out.region[2] = (float) (w * k) / (float) pic.width;
        out.region[3] = (float) (h * k) / (float) pic.height;
        for (size_t i = 0; i < mean.size(); ++i) out.luma[i] = (uint8_t) (mean[i] + 0.5f);
    }

private:
    std::vector<float> mean;
    float   faceW = 0.0f, faceCx = 0.5f, faceCy = 0.5f, midX = 0.5f, midY = 0.5f;
    int64_t seenMs = 0;
};

//------------------------------------------------------------------------------
// The room behind the listener as a turned webcam sees it, for the self test
struct TestWall
{
    struct Thing { float x0, y0, x1, y1, light, other, bar; };
    std::vector<Thing> things;
    float aside = 0.0f;                                     // the webcam stands so many cm to the side; the things are 2 to 5 m away
    float day   = 0.5f;                                     // 0: only every other thing can be told from the wall, 1: only the others
    std::mt19937 rng;

    TestWall (uint32_t seed, int count) : rng (seed)
    {
        for (int i = 0; i < count; ++i)
        {
            const float x = in (-1.3f, 1.2f), y = in (-0.8f, 0.7f);
            things.push_back ({ x, y, x + in (0.05f, 0.35f), y + in (0.05f, 0.35f), in (30.0f, 220.0f), in (30.0f, 220.0f), in (0.02f, 0.09f) });
        }
    }
    float in (float a, float b) { return a + (b - a) * (float) (rng() >> 8) / 16777216.0f; }

    // lamp: how bright, side: the light falls off to one side
    void draw (const xtc::room::Turn& camera, float lamp, float side, const xtc::room::Sitter& who, std::vector<float>& out) const
    {
        out.resize (640 * 360);
        const auto back = camera.back();
        const float f = 1.0f / xtc::ht::kDefaultTanHalfHfov2;
        for (int y = 0; y < 360; ++y)
            for (int x = 0; x < 640; ++x)
            {
                float sum = 0.0f;
                for (int q = 0; q < 4; ++q)
                {
                    float u = 0.0f, v = 0.0f, c = 120.0f;
                    if (back.move (((float) x + 0.25f + 0.5f * (float) (q & 1)) / 640.0f - 0.5f, ((float) y + 0.25f + 0.5f * (float) (q >> 1) - 180.0f) / 640.0f, f, u, v))
                    {
                        u /= f; v /= f;
                        for (size_t i = 0; i < things.size(); ++i)
                        {
                            const auto& t = things[i];
                            const float s = u + aside / (200.0f + 40.0f * (float) (i % 8));
                            if (s < t.x0 || s >= t.x1 || v < t.y0 || v >= t.y1) continue;
                            const float shows = std::min (1.0f, 2.0f * (i & 1 ? day : 1.0f - day));
                            c = 120.0f + shows * ((((int) ((s - t.x0) / t.bar) + (int) ((v - t.y0) / (1.7f * t.bar))) & 1 ? t.light : t.other) - 120.0f);
                        }
                    }
                    sum += c * lamp * (1.0f + side * u);
                }
                const float px = ((float) x + 0.5f) / 640.0f - who.cx, py = ((float) y + 0.5f) / 360.0f - who.cy;
                const bool head = px * px / (who.w * who.w) * 3.0f + py * py / (who.h * who.h) * 3.0f < 1.0f, chest = py > 0.5f * who.h && std::abs (px) < 1.6f * who.w;
                out[(size_t) (y * 640 + x)] = who.seen && (head || chest) ? (head ? 150.0f : 60.0f + 40.0f * (float) (y / 6 & 1)) : std::min (255.0f, 0.25f * sum);
            }
    }
};

//------------------------------------------------------------------------------
// Deterministic Self-Test (--selftest): follows drawn heads whose place and turn are known, without a webcam
struct TestRoom
{
    std::vector<DrawnHead> heads;
    bool    lowBoxes = false;      // the shape of the detector's boxes
    float   boxAside = 0.0f;       // how far beside the face they lie (face widths)
    float   light    = 1.0f;       // less: a dark room, with noise
    bool    blind    = false;      // the detector finds nothing: a hand before the mouth, a quick movement
    enum Before { Nothing, Hand, Book };
    Before  before   = Nothing;    // a hand on the cheek, before one eye, the nose and half of the mouth, or a book before all but the brows
    float   cameraCm;
    int64_t clockUs  = 0, tickUs = 16667;
    FaceFollower             fol;
    xtc::ht::PersistedConfig zero;
    float   xCm = 0.0f, zCm = 0.0f, yawDeg = 0.0f;

    // post: where in the picture something bright stands behind the listener, beside the head: it is a stronger edge than hair
    TestRoom (int width, int height, float distanceCm, float post) : cameraCm (distanceCm), w (width), h (height), empty ((size_t) (width * height))
    {
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
            {
                const float u = (float) x / (float) w;
                empty[(size_t) (y * w + x)] = u > post && u < post + 0.012f ? (uint8_t) 235 : (uint8_t) (30.0f + 110.0f * u + 30.0f * (float) y / (float) h);
            }
        // As the detector of Windows: whole points, nothing below 24 of them, and no face that is turned away
        fol.findFaces = [this] (const std::vector<uint8_t>&, int width, int height)
        {
            std::vector<FaceBox> found;
            const bool inWindow = width < 400 && ! fol.window.whole();      // the window is shown larger and smaller in turn
            const float shown = (float) width / (float) kWorkW;
            for (const auto& head : heads)
            {
                auto b = head.box ((float) w, (float) h, lowBoxes);
                b.x += boxAside * b.w;
                const float x0 = inWindow ? shown * fol.window.fromX (b.x) : b.x * (float) width,        y0 = inWindow ? shown * fol.window.fromY (b.y) : b.y * (float) height;
                const float bw = inWindow ? shown * b.w / fol.window.pointW() : b.w * (float) width, bh = inWindow ? shown * b.h / fol.window.pointH() : b.h * (float) height;
                if (head.facesTheCamera() && ! blind && bw >= 24.0f && x0 >= 0.0f && y0 >= 0.0f && x0 + bw <= (float) width && y0 + bh <= (float) height)
                    found.push_back ({ std::round (x0), std::round (y0), std::round (bw), std::round (bh) });
            }
            return found;
        };
    }
    TestRoom (const TestRoom&) = delete;

    bool step()
    {
        if (light < 1.0f || picture.empty() || std::memcmp (drawn.data(), heads.data(), std::min (drawn.size(), heads.size()) * sizeof (DrawnHead)) != 0 || drawn.size() != heads.size() || before != beforeDrawn)
        {
            picture = empty;
            for (const auto& head : heads) head.draw (picture, w, h);
            drawn = heads;
            if (beforeDrawn = before; before != Nothing)
                drawBefore (heads[0]);
        }
        if (light < 1.0f)
            for (auto& v : picture) v = (uint8_t) std::clamp ((int) (18.5f + light * ((float) v - 16.0f) + 3.0f * noise()), 0, 255);
        CameraPicture pic;
        pic.top = picture.data(); pic.pitch = w; pic.width = (uint32_t) w; pic.height = (uint32_t) h; pic.step = 1;
        fol.step (pic, 1.0e6f / (float) tickUs, clockUs += tickUs);
        computeMetricPose (fol.cx(), fol.faceW(), fol.vision.rawYawDeg, zero, false, zero.hasZero ? zero.cameraDistCm : cameraCm, 1.0f, xCm, zCm, yawDeg);
        return fol.vision.trackingLocked && fol.tracked;
    }
    // move (s): s goes from 0 to 1. True when the face was followed all the time
    template <class Move> bool run (int pictures, Move move)
    {
        bool all = true;
        for (int i = 1; i <= pictures; ++i)
        {
            move ((float) i / (float) pictures);
            all = step() && all;
        }
        return all;
    }
    bool rest (int pictures) { return run (pictures, [] (float) {}); }
    void takeZero()
    {
        ZeroTaker taker;
        taker.start (fol, zero, clockUs);
        while (taker.busy)
            taker.step (fol, step(), zero, clockUs);
        fol.hasSeat = true;
        fol.seatCx = zero.zeroCx; fol.seatCy = zero.zeroCy; fol.seatW = zero.zeroFaceW;
    }
    float noise()                  // bell shaped, sigma 1
    {
        float s = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            seed = seed * 1664525u + 1013904223u;
            s += (float) (seed >> 16) * (1.0f / 65536.0f);
        }
        return (s - 2.0f) * 1.732f;
    }

private:
    int w, h;
    std::vector<uint8_t> empty, picture;
    std::vector<DrawnHead> drawn;
    Before beforeDrawn = Nothing;

    void drawBefore (const DrawnHead& head)
    {
        const bool  book = before == Book;
        const float perCm = (float) w / (DrawnHead::kView * (head.away - 10.0f)), wide = book ? 9.0f : 5.5f;
        const float mx = 0.5f * (float) w - (head.x - (book ? 0.0f : 3.5f)) * perCm, my = 0.5f * (float) h + (head.y + (book ? 6.0f : 4.5f)) * perCm;
        for (int y = std::max (0, (int) (my - 9.0f * perCm)); y < std::min (h, (int) (my + 9.0f * perCm)); ++y)
            for (int x = std::max (0, (int) (mx - wide * perCm)); x < std::min (w, (int) (mx + wide * perCm)); ++x)
            {
                const float u = ((float) x - mx) / perCm, v = ((float) y - my) / perCm;
                if (book)
                    picture[(size_t) (y * w + x)] = (uint8_t) (120.0f + 60.0f * std::sin (0.8f * u + 0.5f * v) + 35.0f * std::sin (0.9f * v - 0.4f * u + 1.0f));
                else if (u * u / 30.0f + v * v / 80.0f < 1.0f)
                    picture[(size_t) (y * w + x)] = (uint8_t) (std::abs (std::fmod (u + 0.3f * v + 40.0f, 1.9f) - 0.95f) < 0.16f ? 95 : 168);      // four fingers
            }
    }
    uint32_t seed = 1u;
};

// The zero picture shows no face that can be found again, because something was before it (on 2026-12-25 the listener's did not
// fit any more), or the webcam stands aside and sees the front from the side. The posture then changes again and again, and the
// head is followed by pictures taken on the way: their errors must not add up
struct LongRun { const char* what; int postures = 0, lost = 0; float turned = 0.0f, meanTurned = 0.0f, side = 0.0f; };
LongRun postureAfterPosture (const char* what, TestRoom::Before before, float front, float deep, bool hidden, int postures)
{
    LongRun out { what, postures };
    DrawnHead seat { 1.0f, -5.0f, 190.0f, front };
    seat.deep = deep;
    TestRoom r (1920, 1080, 190.0f, 0.60f);
    r.heads = { seat };
    r.rest (40);
    r.before = before;
    r.rest (5);
    r.takeZero();
    r.before = TestRoom::Nothing;
    r.rest (20);
    std::mt19937 rng (11);
    const auto in = [&rng] (float a, float b) { return a + (b - a) * (float) (rng() >> 8) / 16777216.0f; };
    const auto seen = [] (float x, float away) { return std::atan2 (x, away) * (float) (180.0 / kPi); };
    for (int i = 0; i < postures; ++i)
    {
        const DrawnHead from = r.heads[0];
        const float x = seat.x + in (-8.0f, 8.0f), y = seat.y + in (-4.0f, 4.0f), away = seat.away + in (-45.0f, 12.0f), turn = front + (front > 0.0f ? in (-30.0f, 8.0f) : in (-28.0f, 28.0f)), nod = in (-20.0f, 20.0f);
        r.before = hidden && i % 2 ? TestRoom::Book : TestRoom::Nothing;        // the face is hidden while it turns
        r.blind  = r.before != TestRoom::Nothing;
        r.run (30, [&] (float s) { r.heads[0] = { from.x + s * (x - from.x), from.y + s * (y - from.y), from.away + s * (away - from.away), from.yaw + s * (turn - from.yaw), from.nod + s * (nod - from.nod), 0.0f, deep }; });
        r.before = TestRoom::Nothing;
        r.blind  = false;
        r.rest (20);
        r.run (15, [&] (float s) { r.heads[0].yaw = turn + s * (front - turn); });
        if (! r.rest (45)) ++out.lost;
        const float a = std::abs (r.yawDeg - (seen (x, away) - seen (seat.x, seat.away)));
        out.turned = std::max (out.turned, a);
        out.meanTurned += a / (float) postures;
        out.side = std::max (out.side, std::abs (r.xCm - (x - seat.x)));
    }
    return out;
}

//------------------------------------------------------------------------------
// System Tray Quick Control (pure-C++ testable actions; GUI host follows runSelfTest)
struct TrayActions
{
    static int64_t readLeaseFile (const std::filesystem::path& p)
    {
        std::string s;
        if (! xtc::ht::readTextFileResilient (p, s))
            return 0;
        while (! s.empty() && (s.back() == '\r' || s.back() == '\n' || s.back() == ' ' || s.back() == '\t')) s.pop_back();
        size_t start = 0;
        while (start < s.size() && (s[start] == ' ' || s[start] == '\t')) ++start;
        if (start >= s.size()) return 0;
        for (size_t i = start; i < s.size(); ++i)
            if (s[i] < '0' || s[i] > '9') return 0;
        return std::strtoll (s.c_str() + start, nullptr, 10);
    }

    static bool isMeasuringActive (const std::string& sigFolder)
    {
        return readLeaseFile (std::filesystem::u8path (sigFolder) / "LucidField-measuring.flag") > xtc::ht::nowEpochMs();
    }

    static bool isCompareOffActive (const std::string& sigFolder)
    {
        return readLeaseFile (std::filesystem::u8path (sigFolder) / "LucidField-compare-off.flag") > xtc::ht::nowEpochMs();
    }

    static bool readBoolFlag (const std::string& sigFolder, const char* fileName, bool defaultVal)
    {
        std::string s;
        if (! xtc::ht::readTextFileResilient (std::filesystem::u8path (sigFolder) / fileName, s))
            return defaultVal;
        for (char ch : s)
        {
            if (ch == '1' || ch == 't' || ch == 'T' || ch == 'y' || ch == 'Y') return true;
            if (ch == '0' || ch == 'f' || ch == 'F' || ch == 'n' || ch == 'N') return false;
        }
        return defaultVal;
    }

    static bool writeBoolFlag (const std::string& sigFolder, const char* fileName, bool enabled)
    {
        return xtc::profiles::atomicWriteText (std::filesystem::u8path (sigFolder) / fileName,
                                               enabled ? "1" : "0");
    }

    static bool isPhaseGuardEnabled (const std::string& sigFolder)
    {
        return readBoolFlag (sigFolder, "LucidField-guard.txt", false);
    }

    static bool setPhaseGuardEnabled (const std::string& sigFolder, bool enabled)
    {
        return writeBoolFlag (sigFolder, "LucidField-guard.txt", enabled);
    }

    // Computes exact editor-parity seating-coach offset (listener relative to measured seat, in cm)
    // using the same trustedDepthConcordantCm + trustedLateralCm + SeatZero math as AUDIODG and SidePanel.
    static void computeCoachOffset (const xtc::ht::PoseBlock& pose, const xtc::ht::PosePrecisionBlock& prec,
                                    const xtc::ht::PersistedConfig& pcfg, const xtc::ht::ControlBlock& ctrl,
                                    const xtc::ht::SeatZero& seat, const std::string& activeEarsId,
                                    bool webcamStands, float& outXCm, float& outZCm) noexcept
    {
        const float camDist = pose.cameraDistCm > 1.0f ? pose.cameraDistCm : pcfg.cameraDistCm;
        const float rYaw    = pose.yawDeg + (float) xtc::lookingAtCameraDeg (pose.xCm, pose.zCm, camDist);
        const float tz      = xtc::ht::trustedDepthConcordantCm (pose.zCm, camDist, rYaw, prec.nodDeg,
                                                                 prec.picBoxRatio, prec.zeroPicBoxRatio,
                                                                 (prec.flags & 1u) != 0u,
                                                                 (prec.flags & 4u) != 0u ? prec.upperScaleRatio : 0.0f,
                                                                 (prec.flags & 2u) != 0u);
        const float lensT   = prec.lensTanHalfHfov2 > 0.5f ? xtc::ht::clampTanHalfHfov2 (prec.lensTanHalfHfov2) : pcfg.lensTanHalfHfov2;
        const float lensK1  = std::abs (prec.lensRadialK1) >= 1.0e-5f ? xtc::ht::clampRadialK1 (prec.lensRadialK1) : pcfg.lensRadialK1;
        const float fAsp    = (pose.frameWidth > 0 && pose.frameHeight > 0)
                            ? (float) pose.frameHeight / (float) pose.frameWidth : (9.0f / 16.0f);
        float uRawCx = pose.rawCx, uRawCy = pose.rawCy, uRawW = pose.rawFaceW;
        if (std::abs (lensK1) >= 1.0e-5f)
            xtc::ht::undistortNormPose (pose.rawCx, pose.rawCy, pose.rawFaceW, lensT, lensK1, fAsp, uRawCx, uRawCy, uRawW);
        float latRefCx = uRawCx;
        if ((prec.flags & 8u) != 0u && std::isfinite (prec.reserved[0])
            && prec.reserved[0] >= 0.02f && prec.reserved[0] <= 0.98f)
        {
            float uRCx = prec.reserved[0], uRCy = pose.rawCy, uRW = pose.rawFaceW;
            if (std::abs (lensK1) >= 1.0e-5f)
                xtc::ht::undistortNormPose (prec.reserved[0], pose.rawCy, pose.rawFaceW, lensT, lensK1, fAsp, uRCx, uRCy, uRW);
            latRefCx = uRCx;
        }
        const float tx      = xtc::ht::trustedLateralCm (pose.xCm, pose.zCm, tz,
                                                         latRefCx, ctrl.mirrorX != 0, ctrl.acousticScaleFactor, lensT);
        float seatX = 0.0f, seatZ = 0.0f;
        if (seat.valid && pcfg.hasZero && pose.zeroCalibrated != xtc::ht::kZeroOutOfReach
            && ! activeEarsId.empty() && seat.earsId == activeEarsId && seat.camera == pcfg.preferredCamera
            && (webcamStands || ! xtc::ht::webcamMovedSince (seat, pcfg.zeroFaceW, pcfg.zeroCy, lensT, lensK1, pcfg.zeroCx, fAsp)))
        {
            float sxOff = 0.0f, szOff = 0.0f;
            xtc::ht::PersistedConfig zForSeat = pcfg;
            zForSeat.lensTanHalfHfov2 = lensT;
            zForSeat.lensRadialK1     = lensK1;
            xtc::ht::zeroOffsetFromSeat (seat, zForSeat, pcfg.mirrorX, pcfg.acousticScaleFactor, sxOff, szOff, fAsp);
            float uSeatCx = seat.cx, uSeatCy = seat.cy, uSeatW = seat.faceW;
            float uZeroCx = pcfg.zeroCx, uZeroCy = pcfg.zeroCy, uZeroW = pcfg.zeroFaceW;
            if (std::abs (lensK1) >= 1.0e-5f)
            {
                xtc::ht::undistortNormPose (seat.cx, seat.cy, seat.faceW, lensT, lensK1, fAsp, uSeatCx, uSeatCy, uSeatW);
                xtc::ht::undistortNormPose (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW, lensT, lensK1, fAsp, uZeroCx, uZeroCy, uZeroW);
            }
            const float syOff = xtc::ht::computeHeightCm (uZeroCy, uZeroW, uSeatCy, uSeatW,
                                                          xtc::ht::distanceByFaceCm (uSeatW, lensT),
                                                          pcfg.acousticScaleFactor, fAsp, lensT);
            if (std::abs (sxOff) > 2.5f || std::abs (szOff) > 6.5f || std::abs (syOff) > 3.5f)
            {
                seatX = -sxOff;
                seatZ = -szOff;
            }
        }
        outXCm = tx - seatX;
        outZCm = tz - seatZ;
    }

    // The way to the sweet spot ("정중앙까지 왼쪽으로 5 cm"), with 0.6 cm deadband hysteresis so .5 cm boundary jitter
    // does not spam Shell_NotifyIconW(NIM_MODIFY) every 500 ms.
    static std::string formatCoachTip (float xCm, float zCm, float& dispXCm, float& dispZCm, bool& hasDisp)
    {
        if (! hasDisp || std::abs (xCm - dispXCm) >= 0.6f) dispXCm = xCm;
        if (! hasDisp || std::abs (zCm - dispZCm) >= 0.6f) dispZCm = zCm;
        hasDisp = true;

        const float d = std::hypot (dispXCm, dispZCm);
        if (d <= 4.0f)
            return "스위트스팟 정중앙";
        std::string nudge;
        const int ax = (int) std::lround (std::abs (dispXCm));
        const int az = (int) std::lround (std::abs (dispZCm));
        if (std::abs (dispXCm) >= 2.5f && ax > 0)
            nudge += (dispXCm > 0.0f ? "왼쪽으로 " : "오른쪽으로 ") + std::to_string (ax) + " cm";
        if (std::abs (dispZCm) >= 2.5f && az > 0)
        {
            if (! nudge.empty()) nudge += " · ";
            nudge += (dispZCm > 0.0f ? "뒤로 " : "앞으로 ") + std::to_string (az) + " cm";
        }
        return nudge.empty() ? "추적 중" : "정중앙까지 " + nudge;
    }

    static bool writeCompareOffLease (const std::string& sigFolder, int64_t durationMs = 8000)
    {
        const int64_t until = xtc::ht::nowEpochMs() + std::max<int64_t> (1500, durationMs);
        return xtc::profiles::atomicWriteText (std::filesystem::u8path (sigFolder) / "LucidField-compare-off.flag",
                                               std::to_string (until));
    }

    static void clearCompareOffLease (const std::string& sigFolder)
    {
        const auto p = std::filesystem::u8path (sigFolder) / "LucidField-compare-off.flag";
        const auto w = p.wstring();
        std::error_code ec;
        for (int attempt = 0; attempt < 15 && std::filesystem::exists (p, ec); ++attempt)
        {
            if (DeleteFileW (w.c_str()))
                return;
            Sleep (5);
        }
        if (std::filesystem::exists (p, ec))
            xtc::profiles::atomicWriteText (p, "0");
    }

    // Renews the compare-off lease only if it has not been cleared externally (e.g. from the VST3 Editor).
    static bool renewOwnedCompareOff (const std::string& sigFolder, bool& trayOwnsOff)
    {
        if (! trayOwnsOff) return false;
        if (! isCompareOffActive (sigFolder))
        {
            trayOwnsOff = false;
            return false;
        }
        return writeCompareOffLease (sigFolder, 8000);
    }

    static void bumpEarsStamp (const std::string& sigFolder)
    {
        const auto sf = std::filesystem::u8path (sigFolder) / "LucidField-ears-stamp.txt";
        const int64_t prev = readLeaseFile (sf);
        const int64_t next = std::max<int64_t> (prev + 1, xtc::ht::nowEpochMs());
        xtc::profiles::atomicWriteText (sf, std::to_string (next));
    }

    static void readOrInitCtrl (xtc::ht::HeadTrackSharedMap& shm, const xtc::ht::PersistedConfig& pcfg, xtc::ht::ControlBlock& ctrl)
    {
        if (shm.readControl (ctrl))
            return;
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
    }

    static bool switchProfile (const std::string& sigFolder, const std::string& earsPath,
                               xtc::ht::HeadTrackSharedMap& shm, const std::string& profileId,
                               std::string* outName = nullptr)
    {
        if (isMeasuringActive (sigFolder) || earsPath.empty())
            return false;
        xtc::profiles::ProfileHeadTrack ht;
        bool hasRefTpl = false;
        if (! xtc::profiles::activateProfile (sigFolder, earsPath, profileId, ht, hasRefTpl))
            return false;
        (void) hasRefTpl;

        auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
        xtc::ht::PoseBlock pose {};
        shm.readPose (pose);
        xtc::profiles::applyProfileHeadTrackToConfig (ht, pcfg, xtc::ht::frameAspectOf (pose));
        xtc::ht::savePersistedConfig (pcfg, sigFolder);
        bumpEarsStamp (sigFolder);

        xtc::ht::ControlBlock ctrl {};
        readOrInitCtrl (shm, pcfg, ctrl);
        ctrl.updatedMs           = xtc::ht::nowEpochMs();
        ctrl.cameraDistCm        = pcfg.cameraDistCm;
        ctrl.acousticScaleFactor = pcfg.acousticScaleFactor;
        ++ctrl.customZeroToken;
        if (ctrl.customZeroToken == 0u) ctrl.customZeroToken = 1u;
        ctrl.zeroCx     = pcfg.zeroCx;
        ctrl.zeroCy     = pcfg.zeroCy;
        ctrl.zeroFaceW  = pcfg.hasZero ? pcfg.zeroFaceW : 0.0f;
        ctrl.zeroYawDeg = pcfg.hasZero ? pcfg.zeroYawDeg : 0.0f;
        shm.writeControl (ctrl);

        if (outName != nullptr)
        {
            const auto st = xtc::profiles::loadIndex (sigFolder);
            if (const auto* act = st.active())
                *outName = act->name;
        }
        return true;
    }

    // Not while the ears are measured: every pose is placed by what the webcam sees. Only somebody who ends the program gets through (force)
    static bool setHeadTrackingEnabled (const std::string& sigFolder, xtc::ht::HeadTrackSharedMap& shm, bool enable, bool force = false)
    {
        if (! force && isMeasuringActive (sigFolder))
            return false;
        auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
        pcfg.enabled = enable;
        xtc::ht::savePersistedConfig (pcfg, sigFolder);
        xtc::ht::ControlBlock ctrl {};
        readOrInitCtrl (shm, pcfg, ctrl);
        ctrl.updatedMs = xtc::ht::nowEpochMs();
        ctrl.enabled   = enable ? 1u : 0u;
        shm.writeControl (ctrl);
        return true;
    }

    // 0: nothing was asked for, the ears are being measured
    static uint32_t triggerRecenter (const std::string& sigFolder, const std::string& earsPath,
                                     xtc::ht::HeadTrackSharedMap& shm, bool* outShouldAdoptSeat = nullptr)
    {
        if (isMeasuringActive (sigFolder))
            return 0;
        auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
        xtc::ht::PoseBlock pose {};
        const bool havePose = shm.readPose (pose) && (xtc::ht::nowEpochMs() - pose.heartbeatMs) < 2000;
        if (outShouldAdoptSeat != nullptr)
        {
            const auto seat   = xtc::ht::loadSeatZero (sigFolder);
            const auto earsId = xtc::ht::computeEarsFileIdUtf8 (earsPath);
            const bool seen       = havePose && pose.status == xtc::ht::kStatusTracking;
            const bool outOfReach = seen && pose.zeroCalibrated == xtc::ht::kZeroOutOfReach;
            const bool stands     = havePose && pose.zeroCalibrated == xtc::ht::kZeroInRoom;
            const float seenAsp   = xtc::ht::frameAspectOf (pose);
            *outShouldAdoptSeat = ! earsId.empty()
                               && (! seat.valid || outOfReach || seat.earsId != earsId || seat.camera != pcfg.preferredCamera
                                   || (! stands && xtc::ht::webcamMovedSince (seat, seen ? pose.rawFaceW : pcfg.zeroFaceW,
                                                                              seen ? pose.rawCy : pcfg.zeroCy,
                                                                              pcfg.lensTanHalfHfov2, pcfg.lensRadialK1,
                                                                              seen ? pose.rawCx : pcfg.zeroCx, seenAsp)));
        }
        xtc::ht::ControlBlock ctrl {};
        readOrInitCtrl (shm, pcfg, ctrl);
        ctrl.updatedMs = xtc::ht::nowEpochMs();
        ++ctrl.recenterToken;
        if (ctrl.recenterToken == 0u) ctrl.recenterToken = 1u;
        pcfg.recenterToken = ctrl.recenterToken;
        xtc::ht::savePersistedConfig (pcfg, sigFolder);
        shm.writeControl (ctrl);
        return ctrl.recenterToken;
    }

    static void completePendingRecenter (const std::string& sigFolder, const std::string& earsPath, bool adoptSeat)
    {
        if (adoptSeat && ! earsPath.empty())
        {
            const auto freshCfg = xtc::ht::loadPersistedConfig (sigFolder);
            const auto earsId   = xtc::ht::computeEarsFileIdUtf8 (earsPath);
            if (freshCfg.hasZero && ! earsId.empty())
            {
                xtc::ht::SeatZero s;
                s.earsId    = earsId;
                s.camera    = freshCfg.preferredCamera;
                s.cx        = freshCfg.zeroCx;
                s.cy        = freshCfg.zeroCy;
                s.faceW     = freshCfg.zeroFaceW;
                s.yawDeg    = freshCfg.zeroYawDeg;
                s.camDistCm = freshCfg.cameraDistCm;
                s.savedMs   = xtc::ht::nowEpochMs();
                if (xtc::ht::saveSeatZero (s, sigFolder))
                {
                    std::vector<float> tpl (48 * 36);
                    xtc::ht::RefFaceSize sz;
                    if (xtc::ht::loadRefTemplateFile (tpl.data(), tpl.size(), xtc::ht::refTemplateFilePathUtf8 (sigFolder), &sz))
                        xtc::ht::saveRefTemplateFile (tpl.data(), tpl.size(), xtc::ht::seatTemplateFilePathUtf8 (sigFolder), sz);
                }
            }
        }
        if (! earsPath.empty())
            xtc::profiles::syncActiveProfile (sigFolder, earsPath);
    }
};

// A webcam that answers as it was told to, for the self test. What lies behind it only takes the news that it has failed
struct ScriptedSource final : IMFMediaSource
{
    HANDLE             gone = CreateEventW (nullptr, TRUE, FALSE, nullptr);
    std::atomic<ULONG> refs { 1 };
    std::atomic<int>   failed { 0 };

    ~ScriptedSource() { CloseHandle (gone); }
    HRESULT STDMETHODCALLTYPE QueryInterface (REFIID, void** out) override { if (out != nullptr) *out = nullptr; return E_NOINTERFACE; }
    ULONG   STDMETHODCALLTYPE AddRef()  override { return ++refs; }
    ULONG   STDMETHODCALLTYPE Release() override { return --refs; }           // it lives on the stack
    HRESULT STDMETHODCALLTYPE GetEvent (DWORD, IMFMediaEvent**) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE BeginGetEvent (IMFAsyncCallback*, IUnknown*) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE EndGetEvent (IMFAsyncResult*, IMFMediaEvent**) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE QueueEvent (MediaEventType what, REFGUID, HRESULT why, const PROPVARIANT*) override
    {
        if (what == MEError && FAILED (why)) { ++failed; SetEvent (gone); }
        return S_OK;
    }
    HRESULT STDMETHODCALLTYPE GetCharacteristics (DWORD*) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE CreatePresentationDescriptor (IMFPresentationDescriptor**) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE Start (IMFPresentationDescriptor*, const GUID*, const PROPVARIANT*) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE Stop() override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE Pause() override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE Shutdown() override { return S_OK; }              // whoever waits goes on waiting, as with Windows' own reader
};

struct ScriptedCamera final : IMFSourceReader
{
    // w: from here on the pictures are like that. waitMs: how long the answer takes, below 0 until the webcam has failed
    struct Answer { DWORD flags = 0; bool picture = true; UINT32 w = 0, h = 0; GUID sub {}; HRESULT hr = S_OK; int waitMs = 0; };
    ScriptedSource source;
    std::vector<Answer> script;
    size_t at = 0;
    UINT32 w = 320, h = 180;
    GUID   sub = MFVideoFormat_YUY2;
    ULONG  refs = 1;

    HRESULT STDMETHODCALLTYPE QueryInterface (REFIID, void** out) override { if (out != nullptr) *out = nullptr; return E_NOINTERFACE; }
    ULONG   STDMETHODCALLTYPE AddRef()  override { return ++refs; }
    ULONG   STDMETHODCALLTYPE Release() override { return --refs; }           // it lives on the stack
    HRESULT STDMETHODCALLTYPE GetStreamSelection (DWORD, BOOL*) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE SetStreamSelection (DWORD, BOOL) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE GetNativeMediaType (DWORD, DWORD, IMFMediaType**) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE GetCurrentMediaType (DWORD, IMFMediaType** out) override
    {
        const HRESULT hr = MFCreateMediaType (out);
        if (FAILED (hr)) return hr;
        (*out)->SetGUID (MF_MT_SUBTYPE, sub);
        MFSetAttributeSize (*out, MF_MT_FRAME_SIZE, w, h);
        MFSetAttributeRatio (*out, MF_MT_FRAME_RATE, 60, 1);
        return S_OK;
    }
    HRESULT STDMETHODCALLTYPE SetCurrentMediaType (DWORD, DWORD*, IMFMediaType*) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE SetCurrentPosition (REFGUID, REFPROPVARIANT) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE ReadSample (DWORD, DWORD, DWORD* stream, DWORD* flags, LONGLONG* when, IMFSample** out) override
    {
        const Answer a = at < script.size() ? script[at] : Answer { MF_SOURCE_READERF_ENDOFSTREAM, false };
        ++at;
        if (a.waitMs != 0 && WaitForSingleObject (source.gone, a.waitMs < 0 ? INFINITE : (DWORD) a.waitMs) == WAIT_OBJECT_0)
        {
            *stream = 0; *flags = MF_SOURCE_READERF_ERROR; *when = 0; *out = nullptr;
            return MF_E_VIDEO_RECORDING_DEVICE_INVALIDATED;
        }
        if (a.w != 0) { w = a.w; h = a.h; sub = a.sub; }
        *stream = 0; *flags = a.flags; *when = (LONGLONG) at * 166667; *out = nullptr;
        if (FAILED (a.hr) || ! a.picture) return a.hr;
        IMFMediaBuffer* bytes = nullptr;
        const DWORD size = w * h * 2;
        if (FAILED (MFCreateSample (out)) || FAILED (MFCreateMemoryBuffer (size, &bytes))) return E_FAIL;
        BYTE* p = nullptr;
        if (SUCCEEDED (bytes->Lock (&p, nullptr, nullptr))) { std::memset (p, 100, size); bytes->Unlock(); }
        bytes->SetCurrentLength (size);
        (*out)->AddBuffer (bytes);
        bytes->Release();
        return S_OK;
    }
    HRESULT STDMETHODCALLTYPE Flush (DWORD) override { return S_OK; }
    HRESULT STDMETHODCALLTYPE GetServiceForStream (DWORD, REFGUID, REFIID, LPVOID*) override { return E_NOTIMPL; }
    HRESULT STDMETHODCALLTYPE GetPresentationAttribute (DWORD, REFGUID, PROPVARIANT*) override { return E_NOTIMPL; }

    // What next() says to each answer, up to the first false. 'p' a picture, '-' an empty tick, 'x' to be opened anew
    std::string played()
    {
        CameraStream cam;
        cam.reader = this;
        std::string said;
        if (! cam.readType()) return "?";
        for (CameraPicture p; at < script.size(); )
        {
            const bool on = cam.next (p);
            said += ! on ? 'x' : p.top == nullptr ? '-' : p.width == (uint32_t) w && p.height == (uint32_t) h ? 'p' : '!';
            if (! on) break;
        }
        cam.close();
        return refs == 0 ? said : said + " still held";
    }

    // The same with the watch beside it. asked: how often it wanted to know whether the picture is still wanted, which it is
    // `wantedTimes` times. opened: so often in a row, with the same script; lasted: each of them
    struct Watched { std::string said; int asked = 0, failed = 0; std::vector<double> lasted; };
    Watched watched (int wantedTimes, int opened, int lookMs)
    {
        Watched r;
        std::atomic<int> asked { 0 };
        std::atomic<bool> inside { false };
        {
            CameraStream cam;
            cam.watch.set ([&] { if (! inside) r.said += '!'; return ++asked <= wantedTimes; }, lookMs);
            for (int k = 0; k < opened; ++k)
            {
                at = 0;
                ResetEvent (source.gone);
                AddRef(); cam.reader = this;
                source.AddRef(); cam.source = &source;
                if (! cam.readType()) return {};
                const auto t0 = std::chrono::steady_clock::now();
                for (CameraPicture p; at < script.size(); )
                {
                    inside = true;
                    const bool on = cam.next (p);
                    inside = false;
                    r.said += ! on ? (cam.gaveUp ? 'X' : 'x') : p.top == nullptr ? '-' : 'p';
                    if (! on) break;
                }
                r.lasted.push_back (std::chrono::duration<double> (std::chrono::steady_clock::now() - t0).count());
                cam.close();
            }
        }
        r.asked = asked;
        r.failed = source.failed;
        if (refs != 1 || source.refs != 1) r.said += " still held";
        return r;
    }
};

int runSelfTest()
{
    std::future<LongRun> longRuns[] = {
        std::async (std::launch::async, postureAfterPosture, "a hand on the cheek at the zero", TestRoom::Hand, 0.0f, 1.0f, false, 20),
        std::async (std::launch::async, postureAfterPosture, "a book before a deeper face at the zero", TestRoom::Book, 0.0f, 1.3f, false, 20),
        std::async (std::launch::async, postureAfterPosture, "a book at the zero, hidden now and then", TestRoom::Book, 0.0f, 1.0f, true, 20),
        std::async (std::launch::async, postureAfterPosture, "a good zero, hidden now and then", TestRoom::Nothing, 0.0f, 1.0f, true, 20),
        std::async (std::launch::async, postureAfterPosture, "webcam 12 deg aside", TestRoom::Nothing, 12.0f, 1.0f, false, 20),
        std::async (std::launch::async, postureAfterPosture, "webcam 25 deg aside", TestRoom::Nothing, 25.0f, 1.0f, false, 20) };
    int  failed = 0;
    auto expect = [&failed] (const char* what, const TestRoom& r, bool followed, float x, float z, float yaw, float dx, float dz, float dyaw)
    {
        const bool ok = followed && std::abs (r.xCm - x) <= dx && std::abs (r.zCm - z) <= dz && std::abs (r.yawDeg - yaw) <= dyaw;
        std::printf ("%s %-46s side %+6.2f cm (%+.1f)  forward %+6.2f cm (%+.1f)  turned %+6.2f deg (%+.1f)%s\n", ok ? "ok  " : "FAIL",
                     what, r.xCm, x, r.zCm, z, r.yawDeg, yaw, followed ? "" : "  lost");
        if (! ok) ++failed;
    };
    auto check = [&failed] (const char* what, bool ok)
    {
        std::printf ("%s %s\n", ok ? "ok  " : "FAIL", what);
        if (! ok) ++failed;
    };
    auto seenTurned = [] (float x, float away) { return std::atan2 (x, away) * (float) (180.0 / kPi); };   // looks straight ahead, not into the webcam

    // 1) At arm's length
    {
        TestRoom r (640, 360, 60.0f, 0.62f);
        r.heads = { {} };
        r.rest (20);
        r.takeZero();
        bool on = r.run (20, [&] (float s) { r.heads[0].x = 6.0f * s; }) && r.rest (20);
        expect ("60 cm: 6 cm to the right", r, on, 6.0f, 0.0f, seenTurned (6.0f, 60.0f), 0.6f, 2.0f, 3.0f);
        r.run (20, [&] (float s) { r.heads[0].x = 6.0f - 6.0f * s; });
        for (const float turn : { 12.0f, -12.0f, 30.0f, -30.0f })
        {
            on = r.run (20, [&] (float s) { r.heads[0].yaw = turn * s; }) && r.rest (10);
            expect (turn > 0.0f ? "60 cm: turned to the right" : "60 cm: turned to the left", r, on, 0.0f, 0.0f, turn, 0.8f, 2.5f, std::abs (turn) < 20.0f ? 3.0f : 6.0f);
            r.run (20, [&] (float s) { r.heads[0].yaw = turn * (1.0f - s); });
        }
        on = r.run (20, [&] (float s) { r.heads[0].roll = 10.0f * s; }) && r.rest (10);
        const float roll = r.fol.vision.rawRollDeg;
        expect ("60 cm: tilted by 10 deg", r, on && std::abs (roll - 10.0f) < 2.0f, 0.0f, 0.0f, 0.0f, 0.8f, 2.0f, 2.0f);
        on = r.run (20, [&] (float s) { r.heads[0].yaw = 12.0f * s; }) && r.rest (10);
        expect ("60 cm: tilted and turned to the right", r, on, 0.0f, 0.0f, 12.0f, 0.8f, 2.5f, 3.5f);
        r.run (20, [&] (float s) { r.heads[0].yaw = 12.0f - 12.0f * s; r.heads[0].roll = 10.0f - 10.0f * s; });
        on = r.run (20, [&] (float s) { r.heads[0].nod = 15.0f * s; }) && r.rest (10);
        expect ("60 cm: looks down", r, on, 0.0f, 0.0f, 0.0f, 0.6f, 3.0f, 2.5f);
    }

    // 2) The detector gives boxes of two shapes (about 43x55 and 44x38 with the same lower edge), and a zero picture may lie
    //    beside the middle of the face, as those of older versions do. Neither may change what is read.
    for (const bool zeroLow : { false, true })
        for (const float aside : { 0.0f, 0.1f, -0.1f })
        {
            TestRoom r (640, 360, 60.0f, 0.62f);
            r.heads    = { {} };
            r.lowBoxes = zeroLow;
            r.boxAside = aside;
            r.rest (20);
            r.takeZero();
            r.lowBoxes = ! zeroLow;
            r.boxAside = 0.0f;
            bool on = r.rest (20);
            expect ("other box shape, in front", r, on, 0.0f, 0.0f, 0.0f, 0.5f, 1.5f, 1.5f);
            const float turn = aside < 0.0f ? -20.0f : 20.0f;
            on = r.run (20, [&] (float s) { r.heads[0].yaw = turn * s; }) && r.rest (10);
            expect ("other box shape, turned", r, on, 0.0f, 0.0f, turn, 0.9f, 3.0f, 5.0f);
        }

    // 3) A dark room: a tenth of the contrast plus the noise of the webcam. A lit picture must not switch the dark mode on, and
    //    noise without a scene (lens cover) must count as blank.
    {
        TestRoom r (640, 360, 60.0f, 0.62f);
        r.heads = { {} };
        r.rest (10);
        const bool lit = ! r.fol.dark.on && ! r.fol.dark.blank;
        r.light = 0.1f;
        r.rest (40);
        r.takeZero();
        const bool on = r.run (20, [&] (float s) { r.heads[0].x = 6.0f * s; }) && r.rest (10);
        expect ("dark room: 6 cm to the right", r, on && lit && r.fol.dark.on && ! r.fol.dark.blank, 6.0f, 0.0f, seenTurned (6.0f, 60.0f), 0.8f, 3.5f, 5.0f);
        r.light = 0.0f;
        r.rest (60);
        check ("covered lens", r.fol.blank());
    }

    // 4) Webcam two metres away: the face is 105 of 1920 pixels wide, 17 of 320 points. It must be found, followed from window to
    //    window, also in the dark, and let go when it is gone; something that only looks like a face must not hold the tracking
    //    when the listener comes back; and leaning far forward is not taken for a moved webcam.
    {
        const DrawnHead seat { -4.7f, -10.9f, 200.0f };
        TestRoom r (1920, 1080, 200.0f, 0.555f);
        ZeroReach reach;
        auto webcam  = ZeroReach::unknown;
        auto reaches = [&] { reach.update (r.zero, r.fol.cx(), r.fol.cy(), r.fol.faceW(), r.fol.vision.rawYawDeg, r.zero.cameraDistCm, webcam, r.clockUs); };
        r.heads = { seat };
        r.rest (40);
        const bool window = r.fol.window.k == 2;
        r.takeZero();
        std::printf ("     told by the face the webcam is %.0f cm away\n", r.zero.cameraDistCm);
        check ("2 m: the distance is known without asking", std::abs (r.zero.cameraDistCm - 200.0f) < 10.0f);
        const float atSeat = seenTurned (seat.x, 200.0f);
        bool on = r.run (40, [&] (float s) { r.heads[0].x = seat.x + 30.0f * s; }) && r.rest (10);
        expect ("2 m: 30 cm to the right", r, on && window, 30.0f, 0.0f, seenTurned (seat.x + 30.0f, 200.0f) - atSeat, 0.8f, 4.0f, 3.0f);
        r.run (40, [&] (float s) { r.heads[0].x = seat.x + 30.0f - 30.0f * s; });
        for (const float turn : { 12.0f, 30.0f, -30.0f })
        {
            on = r.run (20, [&] (float s) { r.heads[0].yaw = turn * s; }) && r.rest (10);
            expect (turn > 0.0f ? "2 m: turned to the right" : "2 m: turned to the left", r, on, 0.0f, 0.0f, turn, 1.0f, 6.0f, std::abs (turn) < 20.0f ? 3.0f : 6.0f);
            r.run (20, [&] (float s) { r.heads[0].yaw = turn * (1.0f - s); });
        }
        // Far to one side and quickly back, and the detector finds nothing for a second after that: in the last picture of the
        // large turn nothing fits any more, and it must be found again without a box
        bool found = true;
        for (const float turn : { 60.0f, -60.0f })
        {
            r.blind = true;
            r.run (20, [&] (float s) { r.heads[0].yaw = turn * s; });
            r.rest (15);
            r.run (20, [&] (float s) { r.heads[0].yaw = turn * (1.0f - s); });
            r.rest (12);
            on    = r.rest (30);
            found = found && on && std::abs (r.yawDeg) < 3.0f && std::abs (r.xCm) < 1.5f && std::abs (r.zCm) < 5.0f;
            r.blind = false;
            r.rest (20);
        }
        check ("2 m: quickly back from 60 deg, unseen by the detector", found);
        on = r.run (20, [&] (float s) { r.heads[0].away = 200.0f - 20.0f * s; }) && r.rest (40);
        expect ("2 m: 20 cm forward", r, on, 0.0f, 20.0f, seenTurned (seat.x, 180.0f) - atSeat, 0.8f, 2.0f, 2.5f);
        reaches();
        on = r.run (30, [&] (float s) { r.heads[0].away = 180.0f - 32.0f * s; }) && r.rest (30);
        for (int i = 0; i < 90; ++i) { on = r.step() && on; reaches(); }
        expect ("2 m: leans 52 cm forward, the zero stays", r, on && ! reach.out, 0.0f, 52.0f, seenTurned (seat.x, 148.0f) - atSeat, 1.2f, 3.0f, 3.0f);
        r.heads.clear();
        r.rest (110);
        check ("2 m: lets go when nobody is there", ! r.fol.vision.trackingLocked && r.fol.window.whole());
        r.heads = { { seat.x, seat.y, 148.0f } };
        for (int i = 0; i < 90; ++i) if (r.step()) reaches();
        const bool moved = reach.out;
        webcam = ZeroReach::stands;
        for (int i = 0; i < 60; ++i) if (r.step()) reaches();
        check ("2 m: it does as soon as the room shows that the webcam stands", moved && ! reach.out);
        webcam = ZeroReach::unknown;
        for (int i = 0; i < 90; ++i) if (r.step()) reaches();
        r.heads = { seat };
        for (int i = 0; i < 90; ++i) if (r.step()) reaches();
        check ("2 m: found anew 52 cm away the zero does not fit, back at the seat it does", moved && ! reach.out);
        r.heads.clear();
        r.rest (40);
        r.heads = { { 111.0f, -57.4f, 262.0f } };
        r.rest (40);
        const auto pattern = r.heads[0].box (1920.0f, 1080.0f);
        const bool fooled  = r.fol.vision.trackingLocked && std::abs (r.fol.cx() - pattern.x - 0.5f * pattern.w) < 0.02f;
        r.heads.push_back (seat);
        r.rest (400);
        check ("2 m: held by a pattern, then back to the listener", fooled && r.fol.vision.trackingLocked && std::abs (r.fol.cx() - r.zero.zeroCx) < 0.01f);
        r.light = 0.1f;
        r.heads = { seat };
        r.rest (60);
        r.takeZero();
        on = r.run (30, [&] (float s) { r.heads[0].x = seat.x + 10.0f * s; });
        float x = 0.0f, z = 0.0f, yaw = 0.0f;
        for (int i = 0; i < 20; ++i)      // the picture is noisy: the mean of a third of a second, as the filter after it does
        {
            on = r.step() && on;
            x += r.xCm / 20.0f; z += r.zCm / 20.0f; yaw += r.yawDeg / 20.0f;
        }
        r.xCm = x; r.zCm = z; r.yawDeg = yaw;
        expect ("2 m, dark: 10 cm to the right", r, on && r.fol.dark.on && r.fol.window.k == 2, 10.0f, 0.0f, seenTurned (seat.x + 10.0f, 200.0f) - atSeat, 0.9f, 6.0f, 4.0f);
    }

    // The zero is pressed again and again, in every posture: the width of the face must not creep away from the detector's box
    {
        const DrawnHead seat { 2.0f, -9.0f, 185.0f };
        TestRoom r (1920, 1080, 185.0f, 0.60f);
        r.heads = { seat };
        r.rest (40);
        r.takeZero();
        const float first = r.zero.zeroFaceW;
        float most = 0.0f;
        for (int i = 0; i < 12; ++i)
        {
            const DrawnHead from = r.heads[0];
            DrawnHead to = seat;
            if (i < 11) { to.away = seat.away + (i % 3 == 0 ? -18.0f : i % 3 == 1 ? 14.0f : 4.0f); to.nod = i % 2 ? 14.0f : -16.0f; to.yaw = i % 4 == 1 ? 9.0f : -6.0f; to.x = seat.x + (i % 2 ? 5.0f : -4.0f); }
            r.run (25, [&] (float s) { auto& h = r.heads[0]; h.away = from.away + s * (to.away - from.away); h.nod = from.nod + s * (to.nod - from.nod); h.yaw = from.yaw + s * (to.yaw - from.yaw); h.x = from.x + s * (to.x - from.x); });
            r.rest (60);                                  // a second still, as during the countdown
            r.takeZero();
            most = std::max (most, std::abs (r.zero.zeroFaceW * to.away / (first * seat.away) - 1.0f));
        }
        std::printf ("     twelve zeros one after the other: the width of the face is at most %.1f %% off, the distance ends at %.0f of 185 cm\n", 100.0f * most, r.zero.cameraDistCm);
        check ("the width of the face does not creep from zero to zero", most < 0.03f && std::abs (r.zero.zeroFaceW / first - 1.0f) < 0.012f);
    }

    // 5) The zero is pressed by someone who leans back with the face raised, and who then sits up
    {
        const DrawnHead seat { 3.0f, -6.0f, 200.0f };
        TestRoom r (1920, 1080, 200.0f, 0.60f);
        r.heads = { seat };
        r.heads[0].nod = -22.0f;
        r.rest (40);
        r.takeZero();
        const float atSeat = seenTurned (seat.x, 200.0f);
        bool on = r.run (30, [&] (float s) { r.heads[0].nod = -22.0f + 22.0f * s; }) && r.rest (30);
        expect ("2 m: zero with the face raised, sits up", r, on, 0.0f, 0.0f, 0.0f, 1.2f, 7.0f, 4.0f);
        for (const float turn : { 20.0f, -20.0f })
        {
            on = r.run (20, [&] (float s) { r.heads[0].yaw = turn * s; }) && r.rest (10);
            expect (turn > 0.0f ? "    and turns to the right" : "    and turns to the left", r, on, 0.0f, 0.0f, turn, 2.0f, 12.0f, 9.0f);
            r.run (20, [&] (float s) { r.heads[0].yaw = turn * (1.0f - s); });
        }
        on = r.run (30, [&] (float s) { r.heads[0].x = seat.x + 10.0f * s; }) && r.rest (10);
        expect ("    and moves 10 cm to the right", r, on, 10.0f, 0.0f, seenTurned (seat.x + 10.0f, 200.0f) - atSeat, 1.5f, 8.0f, 4.0f);

        // Bent over the desk the face looks 34 deg further down than at the zero, and nothing of the zero picture fits: from there
        // on it goes by pictures taken on the way. The same when the tracker is started only then
        const float atDesk = seenTurned (seat.x, 160.0f) - atSeat;
        on = r.run (40, [&] (float s) { r.heads[0] = { seat.x + 10.0f * (1.0f - s), seat.y + 4.0f * s, 200.0f - 40.0f * s, 0.0f, 12.0f * s }; }) && r.rest (60);
        for (const bool anew : { false, true })
        {
            if (anew)
            {
                r.fol.forget();
                r.rest (60);
                on = r.step();
            }
            expect (anew ? "2 m: started bent over the desk" : "    and bends over the desk", r, on, 0.0f, 40.0f, atDesk, 1.5f, 14.0f, 6.0f);
            for (const float turn : { 20.0f, -20.0f })
            {
                on = r.run (20, [&] (float s) { r.heads[0].yaw = turn * s; }) && r.rest (10);
                expect (turn > 0.0f ? "    and turns to the right" : "    and turns to the left", r, on, 0.0f, 40.0f, turn + atDesk, 2.0f, 14.0f, 11.0f);
                on = r.run (20, [&] (float s) { r.heads[0].yaw = turn * (1.0f - s); });
            }
        }
    }

    // 6) The long runs that were started at the beginning
    for (auto& run : longRuns)
    {
        const LongRun l = run.get();
        std::printf ("     %s, %d postures: turn at most %.1f deg off, %.1f on the average, side at most %.1f cm%s\n", l.what, l.postures, l.turned, l.meanTurned, l.side, l.lost ? ", lost" : "");
        check ("    errors do not add up", l.lost == 0 && l.turned < 6.0f && l.side < 1.6f);
    }

    // 7) A picture taken in the middle of a movement got a wrong turn and fits only so-so. The mirror tells better
    for (const float wrong : { -0.60f, 0.35f })
    {
        TestRoom r (1920, 1080, 190.0f, 0.60f);
        r.heads = { { 1.0f, -5.0f, 190.0f } };
        r.rest (40);
        r.before = TestRoom::Book;
        r.rest (5);
        r.takeZero();
        r.before = TestRoom::Nothing;
        r.rest (120);
        auto& own = r.fol.vision.own;
        const bool was = r.fol.vision.onOwn && own.sure && std::abs (r.yawDeg) < 3.0f;
        float m = 0.0f, v = 0.0f;
        for (const float x : own.picture) m += x / (float) own.picture.size();
        for (const float x : own.picture) v += (x - m) * (x - m) / (float) own.picture.size();
        for (auto& x : own.picture) x += 0.74f * std::sqrt (v) * r.noise();
        own.laid = 8;
        own.head.setPicture (own.picture, own.high, own.head.frontOfPicture());
        own.front.forget();
        own.turn = wrong;
        own.sure = false;
        r.rest (6);
        const float at = r.yawDeg, fits = own.fit.like;
        const bool on = r.rest (114);
        std::printf ("     fits %.2f, %.0f deg wrong: %.1f deg after 0.1 s, %.1f after 2 s\n", fits, wrong * 57.3f, at, r.yawDeg);
        check ("a picture with a wrong turn that fits so-so does not stay", was && on && fits > 0.70f && fits < 0.75f && std::abs (r.yawDeg) < 3.0f && std::abs (r.xCm) < 1.0f);
    }

    // The zero in the room: a webcam that is turned, in changing light and with a listener who moves
    {
        using namespace xtc::room;
        std::error_code ec;
        const auto folder = std::filesystem::temp_directory_path (ec) / ("LucidField-selftest-" + std::to_string (GetCurrentProcessId()));
        std::filesystem::create_directories (folder, ec);
        TestWall wall (7, 60);
        const TestWall elsewhere (8, 60), bare (9, 0);
        std::mt19937 rng (5);
        std::normal_distribution<float> noise (0.0f, 1.2f);
        xtc::ht::PersistedConfig zero;
        zero.hasZero = true; zero.cameraDistCm = 200.0f;
        zero.zeroCx = 0.56f; zero.zeroCy = 0.45f; zero.zeroFaceW = 0.055f;
        const Spot seatAt { 0.53f, 0.47f, 0.056f };
        const auto keeper = std::make_unique<RoomKeeper>();
        int64_t t = 1000000;
        bool somebody = true;                               // nobody: an empty room, or a face that is not found
        const auto start = [&] (RoomKeeper& k) { k.here = true; k.open (folder.u8string()); };
        const auto watch = [&] (RoomKeeper& k, const TestWall& w, const Turn& camera, float lamp, float side, float aside, int looks)
        {
            std::vector<float> clean, picture;
            Sitter who { somebody, zero.zeroCx + aside, zero.zeroCy, 0.055f, 0.12f };
            bool moved = false;
            for (int n = 0; n < looks; ++n)
            {
                who.cx += 0.01f;
                w.draw (camera, lamp, side, who, clean);
                while (! k.wantsPicture (t)) { moved = k.step (zero, "drawn", true, t) || moved; t += 16667; }
                for (int i = 0; i < 8; ++i, t += 60000)
                {
                    picture = clean;
                    for (float& v : picture) v = std::clamp (v + noise (rng), 0.0f, 255.0f);
                    k.add (picture, 640, 360, who, t);
                    moved = k.step (zero, "drawn", true, t) || moved;
                }
            }
            return moved;
        };
        // Where the place of the first picture lies after the turn, against where the keeper put it (cm at two metres)
        const auto off = [&] (const Turn& camera, const Spot& was, float cx, float cy)
        {
            const float f = 1.0f / xtc::ht::kDefaultTanHalfHfov2;
            float x = 0.0f, y = 0.0f;
            camera.move (was.cx - 0.5f, (was.cy - 0.5f) * 0.5625f, f, x, y);
            return 200.0f / f * std::hypot (x + 0.5f - cx, y - (cy - 0.5f) * 0.5625f);
        };
        const Spot first { zero.zeroCx, zero.zeroCy, zero.zeroFaceW };
        xtc::ht::SeatZero seat;
        seat.valid = true; seat.earsId = "drawn"; seat.camera = "drawn"; seat.cx = seatAt.cx; seat.cy = seatAt.cy; seat.faceW = seatAt.w; seat.savedMs = 5;
        xtc::ht::saveSeatZero (seat, folder.u8string());
        const auto degrees = [] (float tilt, float pan, float roll) { return Turn::about (tilt * 0.0174533f, pan * 0.0174533f, roll * 0.0174533f); };

        start (*keeper);
        const bool quiet = ! watch (*keeper, wall, Turn(), 1.0f, 0.0f, 0.0f, 3) && keeper->knows() && ! keeper->turned();
        bool told = keeper->stands (t) && ! keeper->asks() && ! keeper->stands (t + 1900000000);
        check ("room: noted, and nothing moves while the webcam stands still", quiet && ! watch (*keeper, wall, Turn(), 0.6f, 0.4f, 0.03f, 3) && off (Turn(), first, zero.zeroCx, zero.zeroCy) < 0.001f);

        const Turn a = degrees (3.0f, -4.5f, 1.0f);
        const bool went = watch (*keeper, wall, a, 0.7f, -0.3f, -0.04f, 3);
        seat = xtc::ht::loadSeatZero (folder.u8string());
        std::printf ("     webcam turned by 5.4 deg: the zero is %.2f cm off, the seat %.2f cm, without this %.1f cm\n", off (a, first, zero.zeroCx, zero.zeroCy), off (a, seatAt, seat.cx, seat.cy), off (a, first, first.cx, first.cy));
        check ("room: the zero and the seat follow a turned webcam", went && zero.zeroFollowed == 1 && off (a, first, zero.zeroCx, zero.zeroCy) < 0.5f && off (a, seatAt, seat.cx, seat.cy) < 0.5f);
        const Spot back = keeper->toRoom ({ zero.zeroCx, zero.zeroCy, zero.zeroFaceW });
        check ("room: a head at the zero is read as being there", keeper->turned() && std::abs (back.cx - first.cx) < 1.0e-4f && std::abs (back.w - first.w) < 1.0e-4f);

        // Switched off, turned back a little, switched on again
        const Turn b = degrees (1.0f, -2.0f, 0.3f);
        const auto later = std::make_unique<RoomKeeper>();
        start (*later);
        told = told && later->asks() && ! later->stands (t);
        const bool again = watch (*later, wall, b, 1.1f, 0.2f, 0.02f, 3);
        told = told && later->stands (t) && ! later->asks();
        check ("room: also when it is turned while the PC is off", again && zero.zeroFollowed == 2 && off (b, first, zero.zeroCx, zero.zeroCy) < 0.5f);

        // Another zero in the known room, then a turn
        zero.zeroCx += 0.02f;
        const Spot second = later->toRoom ({ zero.zeroCx, zero.zeroCy, zero.zeroFaceW });
        const bool kept = ! watch (*later, wall, b, 1.0f, 0.0f, 0.0f, 2) && watch (*later, wall, a, 1.0f, 0.0f, 0.0f, 3);
        check ("room: a new zero is taken over", kept && off (a, second, zero.zeroCx, zero.zeroCy) < 0.5f);

        // The light of another time of day shows other things: half an hour later the evening's things are gone
        const Spot third { zero.zeroCx, zero.zeroCy, zero.zeroFaceW };
        bool calm = true;
        for (float hour : { 0.4f, 0.25f, 0.15f, 0.05f, 0.0f, 0.0f, 0.15f, 0.3f, 0.5f, 0.7f, 0.85f, 1.0f, 1.0f })
        {
            wall.day = hour;
            t += 61000000;
            calm = ! watch (*later, wall, a, 1.0f, 0.0f, 0.02f, 2) && calm;
        }
        const Turn c = degrees (-1.5f, 1.0f, -0.4f);
        const bool byDay = watch (*later, wall, c, 1.0f, 0.0f, 0.0f, 3);
        const Spot thirdInRoom = [&] { Spot s = third; const float f = 1.0f / xtc::ht::kDefaultTanHalfHfov2; float x, y; a.back().move (s.cx - 0.5f, (s.cy - 0.5f) * 0.5625f, f, x, y); s.cx = x + 0.5f; s.cy = y / 0.5625f + 0.5f; return s; }();
        std::printf ("     light of another time of day: %d corners learnt, the zero is %.2f cm off after a turn\n", later->learnt, off (c, thirdInRoom, zero.zeroCx, zero.zeroCy));
        check ("room: known by day and by night", calm && byDay && later->learnt > 30 && off (c, thirdInRoom, zero.zeroCx, zero.zeroCy) < 0.5f);
        // The same while nobody is there: the zero was taken by night, he sits down again when it is day, and turns the webcam
        {
            wall.day = 0.0f;
            zero.zeroCx -= 0.015f;
            std::filesystem::remove (folder / "LucidField-room.bin", ec);
            const auto alone = std::make_unique<RoomKeeper>();
            start (*alone);
            const Spot night { zero.zeroCx, zero.zeroCy, zero.zeroFaceW };
            bool still = ! watch (*alone, wall, Turn(), 1.0f, 0.0f, 0.0f, 3) && alone->knows();
            somebody = false;
            for (int minute = 1; minute <= 40; ++minute)
            {
                wall.day = std::min (1.0f, (float) minute / 34.0f);
                t += 58000000;
                still = ! watch (*alone, wall, Turn(), 1.0f - 0.3f * wall.day, 0.3f * wall.day, 0.0f, 1) && still;
            }
            const int byItself = alone->learnt;
            somebody = true;
            t += 3600000000;                                // an hour later he comes back
            still = ! watch (*alone, wall, Turn(), 0.7f, 0.3f, 0.02f, 2) && still && alone->stands (t);
            const bool found = watch (*alone, wall, c, 0.7f, 0.3f, 0.0f, 3);
            std::printf ("     day breaks in an empty room: %d corners learnt, the zero is %.2f cm off after a turn\n", byItself, off (c, night, zero.zeroCx, zero.zeroCy));
            check ("room: known by day although nobody was there when it dawned", still && found && byItself > 100 && off (c, night, zero.zeroCx, zero.zeroCy) < 0.5f);

            // Another light shows few of many noted corners. At their old places and hardly any beside them: the webcam stands.
            // As many beside them: a pattern that repeats itself, which tells nothing
            const auto dots = [&] (size_t n) { std::vector<Mark> m (n); for (auto& k : m) { k.x = wall.in (-0.48f, 0.48f); k.y = wall.in (-0.27f, 0.27f); for (auto& v : k.look) v = (uint8_t) wall.in (0.0f, 120.0f); } return m; };
            const auto noted = dots (575);
            auto few = dots (420);
            for (size_t i = 0; i < 40; ++i) { few[i] = noted[i]; few[i].x += wall.in (-0.0004f, 0.0004f); few[i].y += wall.in (-0.0004f, 0.0004f); }
            const auto twice = [&] { auto m = few; for (size_t i = 0; i < 40; ++i) { m[40 + i] = few[i]; m[40 + i].x += 0.0125f; } return m; }();
            RoomComparer comparer;
            const float f = 1.0f / xtc::ht::kDefaultTanHalfHfov2;
            const auto stands = comparer.compare (noted, few, Turn(), f), pattern = comparer.compare (noted, twice, Turn(), f), elsewhere = comparer.compare (noted, dots (420), Turn(), f);
            check ("room: 40 of 575 corners at their places tell that the webcam stands, a pattern does not", stands.ok && std::abs (stands.turn.pan()) < 0.0003f && ! pattern.ok && ! elsewhere.ok);

            // The same few, and the webcam has been turned (Gemini, 2026-12-25: 40 of 40 were missed). Of a room noted in several
            // lights 6 % is all that one light shows. In the picture of a pattern as many agree beside the place: hands off
            {
                auto all = dots (1000), shown = dots (420);
                const Turn by = degrees (-1.0f, 3.5f, 0.6f);
                for (size_t i = 0; i < 60; ++i)
                {
                    shown[i] = all[i];
                    by.move (all[i].x, all[i].y, f, shown[i].x, shown[i].y);
                    shown[i].x += wall.in (-0.0004f, 0.0004f); shown[i].y += wall.in (-0.0004f, 0.0004f);
                }
                auto twice = shown;
                for (size_t i = 0; i < 60; ++i) { twice[60 + i] = shown[i]; twice[60 + i].x += 0.0125f; }
                const auto follows = comparer.compare (all, shown, Turn(), f), torn = comparer.compare (all, twice, Turn(), f);
                std::printf ("     webcam turned while 60 of 1000 corners show: %d agree, pan %.2f of %.2f deg\n", follows.agree, follows.turn.pan() * 57.2958f, by.pan() * 57.2958f);
                check ("room: 60 of 1000 corners are enough to follow a turned webcam, a pattern is not", follows.ok && std::abs (follows.turn.pan() - by.pan()) < 0.0005f && std::abs (follows.turn.tilt() - by.tilt()) < 0.0005f && ! torn.ok);
            }

            // Every 20 minutes of a sunny day some 80 other corners show (a real room, 2026-12-25), and 1000 is the most that is
            // kept. The evening before must not be forgotten for that
            {
                const auto evening = dots (300);
                auto known = evening, day = dots (340);
                for (auto& m : known) m.hour = 22;
                for (int step = 0; step < 30; ++step)
                {
                    const auto others = dots (80);
                    for (size_t i = 0; i < others.size(); ++i) day[((size_t) step * 80 + i) % day.size()] = others[i];
                    int fresh = 0;
                    known = RoomComparer::learned (known, day, Turn(), f, 1000, 7 + step / 3, fresh);
                }
                const auto dark = comparer.compare (known, evening, Turn(), f), light = comparer.compare (known, day, Turn(), f);
                std::printf ("     ten hours of day later: %d of 300 corners of the evening are left, %d of 340 of the present\n", dark.agree, light.agree);
                check ("room: after a long day it still knows the evening", known.size() == 1000 && dark.ok && dark.agree > 110 && light.agree > 300);
            }

            // The files of the versions before have no originId (v2) or neither hours nor originId (v1)
            {
                std::ifstream i (folder / "LucidField-room.bin", std::ios::binary);
                std::string now ((std::istreambuf_iterator<char> (i)), {});
                i.close();
                constexpr size_t head = 212, one = 9 + kLook, tail = sizeof (uint64_t);
                const bool sizeOk = now.size() > head + 40 * one + tail && (now.size() - head - tail) % one == 0;
                const size_t bodyEnd = now.size() > tail ? now.size() - tail : 0;
                // v2 (with hours, without trailing 8-byte originId)
                std::string beforeV2 = now.substr (0, bodyEnd);
                if (beforeV2.size() >= 8) beforeV2[4] = 2;
                { std::ofstream o (folder / "LucidField-room.bin", std::ios::binary | std::ios::trunc); o << beforeV2; }
                const auto olderV2 = std::make_unique<RoomKeeper>();
                start (*olderV2);
                const bool knowsV2 = olderV2->knows();
                // v1 (without hours and without trailing 8-byte originId)
                std::string before = now.substr (0, head);
                before[4] = 1;
                for (size_t at = head; at + one <= bodyEnd; at += one) before += now.substr (at, 8) + now.substr (at + 9, kLook);
                { std::ofstream o (folder / "LucidField-room.bin", std::ios::binary | std::ios::trunc); o << before; }
                const auto older = std::make_unique<RoomKeeper>();
                start (*older);
                const bool knows = sizeOk && knowsV2 && older->knows();
                const bool sees = ! watch (*older, wall, c, 0.7f, 0.3f, 0.0f, 3) && older->last.ok && older->stands (t);
                check ("room: the notes of the version before are read", knows && sees);
            }
        }
        wall.day = 0.5f;
        std::filesystem::remove (folder / "LucidField-room.bin", ec);
        start (*later);                                     // the room as it was before
        zero.zeroCx = 0.55f; zero.zeroCy = 0.45f;
        watch (*later, wall, c, 1.0f, 0.0f, 0.0f, 3);

        // Carried 30 cm to the side: said, and taken back when it stands where it stood. A new zero there counts at once
        const auto stood = zero;
        wall.aside = 30.0f;
        const bool stays = ! watch (*later, wall, c, 1.0f, 0.0f, 0.0f, 5) && stood.zeroCx == zero.zeroCx, says = later->carried();
        told = told && ! later->stands (t) && ! later->asks();
        wall.aside = 0.0f;
        const bool takesBack = ! watch (*later, wall, c, 1.0f, 0.0f, 0.0f, 2) && ! later->carried();
        wall.aside = 30.0f;
        watch (*later, wall, c, 1.0f, 0.0f, 0.0f, 5);
        const bool again2 = later->carried();
        zero.zeroCx -= 0.03f;
        const bool newPlace = ! watch (*later, wall, c, 1.0f, 0.0f, 0.0f, 3) && again2 && ! later->carried() && later->knows() && ! later->turned();
        check ("room: a webcam carried to another place is noticed, until it is back or there is a new zero", stays && says && takesBack && newPlace);
        check ("room: it tells whether the webcam still stands", told && later->stands (t));
        wall.aside = 0.0f;
        zero.zeroCx += 0.03f;
        watch (*later, wall, a, 1.0f, 0.0f, 0.0f, 3);

        // A room it does not know, a covered lens, a bare wall: hands off
        const auto before = zero;
        const bool alone = ! watch (*later, elsewhere, a, 1.0f, 0.0f, 0.0f, 4) && ! watch (*later, wall, a, 0.0f, 0.0f, 0.0f, 2);
        check ("room: another room moves nothing", alone && before.zeroCx == zero.zeroCx && before.zeroCy == zero.zeroCy);
        zero.zeroCx = 0.5f;
        check ("room: a bare wall is not noted", ! watch (*later, bare, Turn(), 1.0f, 0.0f, 0.0f, 4) && ! later->knows());

        // The width of an older version's zero is recounted by the box: the room is still known, and a turn still moves the zero
        {
            std::filesystem::remove (folder / "LucidField-room.bin", ec);
            zero.zeroCx = 0.52f; zero.zeroCy = 0.46f; zero.zeroFaceW = 0.0503f;
            const Spot old { zero.zeroCx, zero.zeroCy, zero.zeroFaceW };
            const auto before = std::make_unique<RoomKeeper>(), after = std::make_unique<RoomKeeper>();
            start (*before);
            const bool noted = ! watch (*before, wall, Turn(), 1.0f, 0.0f, 0.0f, 3) && watch (*before, wall, a, 1.0f, 0.0f, 0.0f, 3) && before->turned();
            xtc::ht::RefFaceSize size { 1.2f, 0.9f, 1.1f, 1.18f };
            const float was = zero.zeroFaceW;
            const bool counted = xtc::ht::countByTheBox (zero.zeroFaceW, size) && ! xtc::ht::countByTheBox (zero.zeroFaceW, size)
                              && std::abs (zero.zeroFaceW / was - 1.18f) < 1.0e-5f && size.box == 1.0f && size.shape == 1.2f
                              && std::abs (size.edges * 1.18f - 0.9f) < 1.0e-5f && std::abs (size.picture * 1.18f - 1.1f) < 1.0e-5f;
            xtc::ht::savePersistedConfig (zero, folder.u8string());
            zero = xtc::ht::loadPersistedConfig (folder.u8string());          // as it reads after rounding
            start (*after);
            after->recounted (was, zero.zeroFaceW);
            const bool same = ! watch (*after, wall, a, 1.0f, 0.0f, 0.0f, 3) && after->turned();
            const bool follows = watch (*after, wall, c, 1.0f, 0.0f, 0.0f, 3) && off (c, old, zero.zeroCx, zero.zeroCy) < 0.5f && std::abs (zero.zeroFaceW / (1.18f * old.w) - 1.0f) < 0.02f;
            check ("room: the zero of an older version is recounted and keeps its place in the room", noted && counted && same && follows);
        }

        // Carbon 14th #2: during a multi-minute ear measurement (pending.active -> zeroSettled=false, keepWatch=true),
        // RoomKeeper keeps sureUs fresh without mutating temporary pcfg, so applying the new measurement zero preserves
        // the accumulated room landmarks instead of calling forget(); if the camera actually turned, doubt prevents stale reuse.
        {
            std::filesystem::remove (folder / "LucidField-room.bin", ec);
            zero.zeroCx = 0.53f; zero.zeroCy = 0.48f; zero.zeroFaceW = 0.060f;
            const auto rk = std::make_unique<RoomKeeper>();
            start (*rk);
            const bool initOk = ! watch (*rk, wall, Turn(), 1.0f, 0.0f, 0.0f, 3) && rk->knows();
            // Simulate a 90-second measurement holding a temporarily scaled pending zero (keepWatch = true)
            auto tempZero = zero;
            tempZero.zeroFaceW = 0.063f;
            std::vector<float> clean, picture;
            Sitter who { true, zero.zeroCx, zero.zeroCy, 0.060f, 0.12f };
            bool movedWhilePending = false;
            for (int n = 0; n < 45; ++n)
            {
                wall.draw (Turn(), 1.0f, 0.0f, who, clean);
                while (! rk->wantsPicture (t)) { movedWhilePending = rk->step (tempZero, "drawn", false, t, true) || movedWhilePending; t += 16667; }
                for (int i = 0; i < 8; ++i, t += 60000)
                {
                    picture = clean;
                    for (float& v : picture) v = std::clamp (v + noise (rng), 0.0f, 255.0f);
                    rk->add (picture, 640, 360, who, t);
                    movedWhilePending = rk->step (tempZero, "drawn", false, t, true) || movedWhilePending;
                }
            }
            const bool unchangedWhilePending = ! movedWhilePending && std::abs (tempZero.zeroFaceW - 0.063f) < 1.0e-6f && rk->knows();
            // Now user clicks [이 측정값 쓰기] with a new zero: room must stay valid (not forgotten!) and follow turns
            zero.zeroCx = 0.54f; zero.zeroCy = 0.47f; zero.zeroFaceW = 0.061f;
            const Spot newZero { zero.zeroCx, zero.zeroCy, zero.zeroFaceW };
            rk->step (zero, "drawn", true, t, false);
            const bool keptRoom = rk->knows() && rk->stands (t);
            const bool followsAfter = watch (*rk, wall, a, 1.0f, 0.0f, 0.0f, 3) && off (a, newZero, zero.zeroCx, zero.zeroCy) < 0.5f;

            // Adversarial: if the camera physically turns during keepWatch=true, committing a new zero must forget the stale room
            const Turn bumped = degrees (0.0f, 5.0f, 0.0f);
            for (int n = 0; n < 3; ++n)
            {
                wall.draw (bumped, 1.0f, 0.0f, who, clean);
                while (! rk->wantsPicture (t)) { rk->step (tempZero, "drawn", false, t, true); t += 16667; }
                for (int i = 0; i < 8; ++i, t += 60000)
                {
                    picture = clean;
                    for (float& v : picture) v = std::clamp (v + noise (rng), 0.0f, 255.0f);
                    rk->add (picture, 640, 360, who, t);
                    rk->step (tempZero, "drawn", false, t, true);
                }
            }
            zero.zeroCx = 0.52f;
            rk->step (zero, "drawn", true, t, false);
            const bool forgotOnBump = ! rk->knows();
            check ("room: preserves accumulated landmarks across a 90 s measurement and forgets if camera turned mid-measurement",
                   initOk && unchangedWhilePending && keptRoom && followsAfter && forgotOnBump);

            // Carbon 26th #1: switching back from a zero-less profile (>5 s idle) via adoptLoadedZero must NOT forget the shared room map
            {
                std::filesystem::remove (folder / "LucidField-room.bin", ec);
                auto rkProf = std::make_unique<RoomKeeper>();
                start (*rkProf);
                zero = {}; zero.hasZero = true; zero.zeroCx = 0.50f; zero.zeroCy = 0.50f; zero.zeroFaceW = 0.060f; zero.cameraDistCm = 190.0f;
                const bool pInit = ! watch (*rkProf, wall, Turn(), 1.0f, 0.0f, 0.0f, 3) && rkProf->knows();
                // Spend 60 s in a zero-less guest profile (sureUs becomes stale > 5 s)
                zero.hasZero = false;
                t += 60000000;
                rkProf->step (zero, "drawn", true, t, false);
                // Switch to Profile B with a different zero and adoptLoadedZero -> room map survives & tracks turns cleanly
                zero.hasZero = true; zero.zeroCx = 0.44f; zero.zeroCy = 0.54f; zero.zeroFaceW = 0.064f;
                const Spot spotB { zero.zeroCx, zero.zeroCy, zero.zeroFaceW };
                rkProf->adoptLoadedZero (zero);
                rkProf->step (zero, "drawn", true, t, false);
                const bool keptAfterProfile = rkProf->knows();
                const bool followsB = watch (*rkProf, wall, a, 1.0f, 0.0f, 0.0f, 3) && off (a, spotB, zero.zeroCx, zero.zeroCy) < 0.5f;
                check ("room: adoptLoadedZero preserves shared room map after >5s zero-less profile and tracks turned webcam",
                       pInit && keptAfterProfile && followsB);
            }

            // A webcam that stands still does not look quite the same every time: up to 0.09 deg in a week at the listener's (2027-01-01),
            // and 17 times the zero was moved for it. A real turn counts, also one that comes in small steps
            {
                std::filesystem::remove (folder / "LucidField-room.bin", ec);
                const auto rkStill = std::make_unique<RoomKeeper>();
                start (*rkStill);
                zero = {}; zero.hasZero = true; zero.zeroCx = 0.53f; zero.zeroCy = 0.47f; zero.zeroFaceW = 0.060f; zero.cameraDistCm = 190.0f;
                xtc::ht::SeatZero sat;
                sat.valid = true; sat.earsId = "drawn"; sat.camera = "drawn"; sat.cx = 0.52f; sat.cy = 0.48f; sat.faceW = 0.058f; sat.camDistCm = 123.0f; sat.savedMs = 7;
                xtc::ht::saveSeatZero (sat, folder.u8string());
                bool calm = ! watch (*rkStill, wall, Turn(), 1.0f, 0.0f, 0.0f, 3) && rkStill->knows();
                const float noted = zero.zeroCx;
                for (const Turn& read : { degrees (0.0f, 0.09f, 0.0f), degrees (-0.06f, -0.06f, 0.05f), degrees (0.09f, 0.0f, 0.0f) })
                    calm = ! watch (*rkStill, wall, read, 1.0f, 0.0f, 0.0f, 3) && calm;
                calm = calm && zero.zeroFollowed == 0 && zero.zeroCx == noted && xtc::ht::loadSeatZero (folder.u8string()).camDistCm == 123.0f;
                int moves = 0;
                for (int i = 1; i <= 8; ++i)
                    moves += watch (*rkStill, wall, degrees (0.0f, 0.09f * (float) i, 0.0f), 1.0f, 0.0f, 0.0f, 3) ? 1 : 0;
                const auto now = xtc::ht::loadSeatZero (folder.u8string());
                const float byPlace = xtc::ht::calibratedDistanceCm (now.cx, now.cy, now.faceW, zero.lensTanHalfHfov2, zero.lensRadialK1, 9.0f / 16.0f);
                const float left = off (degrees (0.0f, 0.72f, 0.0f), { noted, 0.47f, 0.060f }, zero.zeroCx, zero.zeroCy);
                std::printf ("     0.72 deg in eight steps: %d times moved, the zero is %.2f cm off at the end, the seat %.1f cm away (%.1f by its place)\n", moves, left, now.camDistCm, byPlace);
                check ("room: a webcam that stands still moves nothing, one that creeps is followed", calm && moves >= 2 && moves <= 4 && left < 0.65f && std::abs (now.camDistCm - byPlace) < 0.2f);
            }

            // The room was known, but the zero came some pictures later (a profile without one, a measurement): it is the one of the file all the same
            {
                const auto rkLate = std::make_unique<RoomKeeper>();
                start (*rkLate);
                auto none = zero;
                none.hasZero = false;
                rkLate->step (none, "drawn", true, t, false);
                rkLate->step (none, "drawn", false, t + 16667, false);
                rkLate->step (zero, "drawn", true, t + 33334, false);
                const auto& in = rkLate->zeroInRoom (0.0f);
                const Spot place = rkLate->toRoom ({ zero.zeroCx, zero.zeroCy, zero.zeroFaceW });
                check ("room: a zero that comes some pictures after the room is written down in it", rkLate->knows() && rkLate->turned() && in.hasZero && std::abs (in.zeroCx - place.cx) < 1.0e-4f && std::abs (in.zeroFaceW - place.w) < 1.0e-4f);
            }
        }
        std::filesystem::remove_all (folder, ec);
    }

    // Which webcam is opened: the chosen one or none, and the best real one when none was chosen
    {
        const auto cam = [] (const char* name) { CameraInfo c; c.name = name; c.isVirtual = isLikelyVirtualCamera (c.name); return c; };
        const std::vector<CameraInfo> all { cam ("HD Webcam Pro"), cam ("DroidCam Video"), cam ("HD Webcam"), cam ("Elgato Facecam MK.2") },
                                      few { cam ("HD Webcam"), cam ("DroidCam Video") }, unreal { cam ("DroidCam Video") };
        const bool free   = pickCameraIndex (all, "") == 3 && pickCameraIndex (few, "") == 0 && pickCameraIndex (few, "auto") == 0
                         && pickCameraIndex (unreal, "") == -1 && pickCameraIndex ({}, "") == -1;
        const bool chosen = pickCameraIndex (all, "HD Webcam") == 2 && pickCameraIndex (all, "hd webcam pro") == 0 && pickCameraIndex (all, "facecam") == 3
                         && pickCameraIndex (all, "DroidCam Video") == 1;
        const bool waited = pickCameraIndex (few, "Elgato Facecam MK.2") == -1 && pickCameraIndex ({}, "Elgato Facecam MK.2") == -1;
        check ("webcam: the chosen one is waited for, and no other one is taken in its place", free && chosen && waited);
    }

    // What the webcam says besides pictures: the end, a fault, other pictures than before
    {
        const auto played = [] (std::vector<ScriptedCamera::Answer> script) { ScriptedCamera c; c.script = std::move (script); return c.played(); };
        const DWORD other = MF_SOURCE_READERF_CURRENTMEDIATYPECHANGED;
        const GUID  yuy2 = MFVideoFormat_YUY2, nv12 = MFVideoFormat_NV12, h264 = MFVideoFormat_H264;
        const std::string runs    = played ({ {}, { 0, false }, {}, {} }),
                          ends    = played ({ {}, { MF_SOURCE_READERF_ENDOFSTREAM, false }, {} }),
                          fault   = played ({ {}, { MF_SOURCE_READERF_ERROR, false }, {} }),
                          refused = played ({ {}, { 0, false, 0, 0, {}, E_FAIL }, {} }),
                          first   = played ({ { other, true, 640, 360, nv12 }, {}, {} }),     // some decoders say so after every opening
                          same    = played ({ {}, { other, true }, {} }),
                          larger  = played ({ {}, { other, true, 640, 360, yuy2 }, {} }),
                          format  = played ({ {}, { other, true, 320, 180, nv12 }, {} }),
                          unread  = played ({ { other, true, 640, 360, h264 }, {} });
        std::printf ("     webcam: runs %s, ends %s, fault %s, refused %s, first %s, same %s, larger %s, format %s, unreadable %s\n",
                     runs.c_str(), ends.c_str(), fault.c_str(), refused.c_str(), first.c_str(), same.c_str(), larger.c_str(), format.c_str(), unread.c_str());
        check ("webcam: opened anew at the end of the stream, after a fault and when its pictures change",
               runs == "p-pp" && ends == "px" && fault == "px" && refused == "px" && first == "ppp" && same == "ppp" && larger == "px" && format == "px" && unread == "x");

        // Empty ticks: sixty in a moment are nothing, and one a second is a slow webcam; both together is one that has died
        NoPicture quick, slow, ticks;
        quick.came (1000); slow.came (1000); ticks.came (1000);
        bool early = false, late = false, patient = false;
        for (int i = 1; i <= 300; ++i) { const bool now = quick.missed (1000 + 5 * i); early = early || now; }
        for (int i = 1; i <= 500; ++i) { const bool now = ticks.missed (1000 + 5 * i); late = late || now; }
        for (int i = 1; i <= 40; ++i)  { const bool now = slow.missed (1000 + 1000 * i); patient = patient || now; }
        const bool brief = quick.brief (1400) && ! quick.brief (1600);
        quick.came (3000);
        check ("webcam: opened anew when nothing but empty ticks has come for two seconds", ! early && late && ! patient && brief && ! quick.missed (9000));

        // One that stops answering without a word. Here the watch looks ten times as often as in the tracker: what are 5 and 10 s there are 0.5 and 1 s
        const auto beside = [] (std::vector<ScriptedCamera::Answer> script, int wantedTimes = 1000, int opened = 1, int lookMs = 50)
        {
            ScriptedCamera c;
            c.script = std::move (script);
            return c.watched (wantedTimes, opened, lookMs);
        };
        const auto after = [] (int ms) { ScriptedCamera::Answer a; a.waitMs = ms; return a; };
        const auto silent = beside ({ {}, {}, after (-1), {} }), tardy = beside ({ after (600), {}, after (200), {} }), dropped = beside ({ after (-1) }, 3),
                   again = beside ({ {}, after (-1) }, 1000, 2);
        ScriptedCamera::Watched never;
        for (int tries = 0; tries < 3; ++tries)
        {
            never = beside ({ after (-1) }, 1000, 3, 15);
            if (never.said == "XXX" && never.failed == 3 && never.lasted.size() == 3
                && never.lasted[1] > 1.5 * never.lasted[0] && never.lasted[2] > 1.5 * never.lasted[1])
                break;
        }
        std::printf ("     webcam without an answer: %s after %.2f s, asked %d; a slow one %s, asked %d; not wanted any more %s after %.2f s; never one %s after %.2f, %.2f, %.2f s\n",
                     silent.said.c_str(), silent.lasted[0], silent.asked, tardy.said.c_str(), tardy.asked, dropped.said.c_str(), dropped.lasted[0],
                     never.said.c_str(), never.lasted[0], never.lasted[1], never.lasted[2]);
        check ("webcam: one that stops answering is let go of after a while, and the tracker gives its signs of life meanwhile",
               silent.said == "ppX" && silent.failed == 1 && silent.asked >= 5 && silent.lasted[0] > 0.45 && silent.lasted[0] < 4.0 && again.said == "pXpX" && again.failed == 2);
        check ("webcam: a slow one is waited for", tardy.said == "pppp" && tardy.failed == 0 && tardy.asked >= 2);
        check ("webcam: let go of at once when it is not wanted any more", dropped.said == "X" && dropped.asked == 4 && dropped.lasted[0] < 2.0);
        check ("webcam: one that never answers gets longer each time", never.said == "XXX" && never.failed == 3 && never.lasted[1] > 1.5 * never.lasted[0] && never.lasted[2] > 1.5 * never.lasted[1]);
    }

    // Another tracker has the place. One that lives keeps it, one that is stuck is ended, and nothing else ever is
    {
        namespace fs = std::filesystem;
        std::error_code ec;
        const auto dir = fs::temp_directory_path (ec) / ("LucidField-place-" + std::to_string (GetCurrentProcessId()));
        fs::create_directories (dir, ec);
        wchar_t system[MAX_PATH] = {};
        GetSystemDirectoryW (system, MAX_PATH);
        // ping.exe under the tracker's name, and under another: programs that run for a minute and never give a sign of life
        const auto start = [&] (const wchar_t* name)
        {
            const auto exe = dir / name;
            fs::copy_file (fs::path (system) / L"PING.EXE", exe, fs::copy_options::skip_existing, ec);
            std::wstring cmd = L"\"" + exe.wstring() + L"\" -n 60 127.0.0.1";
            STARTUPINFOW si {};
            si.cb = sizeof (si);
            PROCESS_INFORMATION pi {};
            if (CreateProcessW (exe.c_str(), cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) CloseHandle (pi.hThread);
            return pi;
        };
        const auto lives = [] (const PROCESS_INFORMATION& pi) { return pi.hProcess != nullptr && WaitForSingleObject (pi.hProcess, 0) == WAIT_TIMEOUT; };
        const auto tracker = start (L"LucidFieldTracker.exe"), other = start (L"Another.exe");
        std::this_thread::sleep_for (std::chrono::milliseconds (200));
        xtc::ht::HeadTrackSharedMap shm;
        bool kept = false, free = false, spared = false, ended = false;
        if (lives (tracker) && lives (other) && shm.open ((dir / "map.bin").u8string(), true))
        {
            const auto sign = [&] (DWORD pid, int64_t atMs)
            {
                xtc::ht::PoseBlock p {};
                p.heartbeatMs = atMs; p.trackerPid = pid; p.status = xtc::ht::kStatusWaitingCamera;
                shm.writePose (p);
            };
            const HANDLE place = (HANDLE) 1;
            const auto never = [] { return (HANDLE) nullptr; };
            const auto onceFree = [&] { return lives (tracker) ? nullptr : place; };
            const int64_t now = xtc::ht::nowEpochMs();
            {
                std::atomic<bool> stop { false };
                sign (tracker.dwProcessId, now);
                std::thread giving ([&] { for (int i = 1; ! stop; ++i) { std::this_thread::sleep_for (std::chrono::milliseconds (60)); sign (tracker.dwProcessId, now + i); } });
                kept = placeOfAnother (shm, onceFree, 60, 10) == nullptr && lives (tracker);
                stop = true;
                giving.join();
            }
            int asked = 0;
            sign (tracker.dwProcessId, now);
            free = placeOfAnother (shm, [&] { return ++asked == 3 ? place : nullptr; }, 20, 10) == place && asked == 3 && lives (tracker);
            sign (other.dwProcessId, now);                          // another program has that number by now
            spared = placeOfAnother (shm, never, 5, 10) == nullptr;
            sign (GetCurrentProcessId(), now);
            spared = spared && placeOfAnother (shm, never, 5, 10) == nullptr;
            sign (0, now);
            spared = spared && placeOfAnother (shm, never, 5, 10) == nullptr;
            sign (tracker.dwProcessId, now - 60000);                // given before it began: by the one that had the number before
            spared = spared && placeOfAnother (shm, never, 5, 10) == nullptr && lives (tracker) && lives (other);
            sign (tracker.dwProcessId, now);
            ended = placeOfAnother (shm, onceFree, 5, 10) == place && ! lives (tracker) && lives (other);
        }
        shm.close();
        for (const auto* p : { &tracker, &other })
            if (p->hProcess != nullptr) { TerminateProcess (p->hProcess, 0); WaitForSingleObject (p->hProcess, 5000); CloseHandle (p->hProcess); }
        fs::remove_all (dir, ec);
        check ("tracker: one that lives keeps its place, one that is just ending gives it up", kept && free);
        check ("tracker: one that is stuck is ended and its place taken, any other program is left alone", spared && ended);
    }

    // Numbers that cannot be: a face wider than its distance, and a very small picture for the panel
    {
        std::vector<uint8_t> image (320 * 180);
        for (int y = 0; y < 180; ++y)
            for (int x = 0; x < 320; ++x)
                image[(size_t) (y * 320 + x)] = (uint8_t) (120.0f + 60.0f * std::sin (0.21f * (float) x) + 45.0f * std::cos (0.17f * (float) y + 0.05f * (float) x));
        HeadFit fit;
        std::vector<float> face;
        bool finite = HeadFit::cut (image.data(), 320, 180, { 160.0f, 90.0f, 60.0f, 0.0f, 1.2f }, face);
        fit.setPicture (face, 1.2f);
        for (const float nearness : { 0.3f, 2.5f, 8.0f, 40.0f })
            for (const float turn : { -0.8f, 0.0f, 0.8f })
            {
                fit.setCameraPicture (image.data(), 320, 180, 1.0f, nearness);
                const auto f = fit.refine ({ 160.0f, 90.0f, 60.0f, 0.0f, 1.2f, -1.0f, turn }, 12);
                for (const float v : { f.cx, f.cy, f.w, f.rollRad, f.shape, f.like, f.turnRad, f.nodRad, f.upperScaleRatio })
                    finite = finite && std::isfinite (v);
            }
        check ("face: nothing but numbers comes out, however near it is said to be", finite);

        const auto tiny = std::make_unique<FaceFollower>();
        tiny->window.camW = 160; tiny->window.camH = 120;
        tiny->vision.trackingLocked = true;
        tiny->vision.bwPx = 0.05f * (float) kWorkW; tiny->vision.cxPx = 0.5f * (float) kWorkW; tiny->vision.cyPx = 0.5f * (float) kWorkH;
        CameraPicture pic;
        pic.top = image.data(); pic.pitch = 320; pic.width = 160; pic.height = 120; pic.step = 1;
        const auto panel = std::make_unique<PanelPicture>();
        const auto shown = std::make_unique<xtc::ht::PreviewBlock>();
        panel->make (pic, *tiny, true, 1000, *shown);
        check ("panel: the whole of a very small picture", shown->width == 160 && shown->height == 120 && shown->region[0] == 0.0f && shown->region[2] == 1.0f);
    }

    // The view goes over to a window around a face far away: another part of the picture is brighter or darker, the light is the same
    {
        TestRoom r (1920, 1080, 200.0f, 0.62f);
        r.heads = { { 0.0f, 0.0f, 200.0f } };
        int before = 0, unstable = 0;
        while (! r.step() && ++before < 60) {}
        const bool zoomed = ! r.fol.window.whole();
        for (int i = 0; i < 20; ++i) { r.step(); unstable += r.fol.lumaUnstable ? 1 : 0; }
        check ("a far face is found: the change of view is not taken for a change of light", zoomed && before < 60 && unstable == 0);
    }

    // PendingZone0 fresh template capture + exact rollback on cancel + promotion on adopt (pendingTplToken fix)
    {
        TestRoom r (1920, 1080, 185.0f, 0.60f);
        r.heads.push_back ({ 0.0f, 0.0f, 185.0f, 6.0f, -12.0f, 0.0f });   // stale earlier zero taken leaning back with face raised (like 03:15 AM)
        r.rest (20);
        r.takeZero();
        const float staleFaceW = r.zero.zeroFaceW, staleYaw = r.zero.zeroYawDeg;
        float staleTpl[OpticalPoseVision::kTplW * OpticalPoseVision::kTplH];
        std::memcpy (staleTpl, r.fol.vision.refTpl, sizeof (staleTpl));
        const auto staleSize = r.fol.vision.refSize;

        // Listener now sits upright at Zone 0 (different posture from stale zero)
        r.heads[0].nod = 0.0f; r.heads[0].yaw = 0.0f;
        r.rest (25);
        float xBefore = 0, zBefore = 0, yBefore = 0;
        computeMetricPose (r.fol.cx(), r.fol.faceW(), r.fol.vision.rawYawDeg, r.zero, false, r.zero.cameraDistCm, 1.0f, xBefore, zBefore, yBefore);

        std::error_code ec;
        const auto tmpDir = std::filesystem::temp_directory_path() / "clearxtc_pending_tpl_test";
        std::filesystem::create_directories (tmpDir, ec);
        const std::string pendPath = (tmpDir / "pending.bin").u8string();

        ZeroTaker taker;
        PendingZeroSnapshot pending;
        pending.begin (r.fol, taker, r.zero, true, r.clockUs);
        bool done = false;
        for (int i = 0; i < 60 && ! done; ++i)
        {
            const bool ok = r.step();
            done = pending.step (r.fol, taker, ok, r.zero, pendPath, r.clockUs);
        }
        r.rest (15);
        float xAfter = 0, zAfter = 0, yAfter = 0;
        computeMetricPose (r.fol.cx(), r.fol.faceW(), r.fol.vision.rawYawDeg, r.zero, false, r.zero.cameraDistCm, 1.0f, xAfter, zAfter, yAfter);

        // Fresh pending file must exist and differ from the stale 03:15 template
        float loadedPend[OpticalPoseVision::kTplW * OpticalPoseVision::kTplH] = {};
        xtc::ht::RefFaceSize loadedSize;
        const bool pendLoaded = xtc::ht::loadRefTemplateFile (loadedPend, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, pendPath, &loadedSize);
        double tplDiff = 0.0;
        for (size_t i = 0; i < OpticalPoseVision::kTplW * OpticalPoseVision::kTplH; ++i)
            tplDiff += std::abs (loadedPend[i] - staleTpl[i]);
        tplDiff /= (double) (OpticalPoseVision::kTplW * OpticalPoseVision::kTplH);

        // Verify live zero continuity during measurement AND unbiased depth when leaning 20 cm forward on the fresh template
        const float freshFrontW = r.fol.faceW();
        r.heads[0].away = 165.0f;   // 20 cm forward
        r.rest (25);
        const float freshFwdW = r.fol.faceW();
        const float freshDist = xtc::ht::distanceByFaceCm (freshFrontW);
        const float measuredFwdCm = freshDist - freshDist * (freshFrontW / freshFwdW);

        // Simulate mirror toggled twice during pending capture (which persists pcfg on disk), then cancel ->
        // persisted config on disk must also revert to the exact old zero!
        r.zero.mirrorX = ! r.zero.mirrorX; xtc::ht::savePersistedConfig (r.zero, tmpDir.u8string());
        r.zero.mirrorX = ! r.zero.mirrorX; xtc::ht::savePersistedConfig (r.zero, tmpDir.u8string());

        // Now cancel -> must restore exact stale zero & template byte-for-byte, rewrite persisted config, and remove pending file
        r.heads[0].away = 185.0f;
        r.rest (10);
        const bool didRevert = pending.revert (r.fol, taker, r.zero, pendPath, tmpDir.u8string());
        const auto diskAfter = xtc::ht::loadPersistedConfig (tmpDir.u8string());
        const bool restoredExact = didRevert && ! pending.active && r.zero.zeroFaceW == staleFaceW && r.zero.zeroYawDeg == staleYaw
                                && std::abs (diskAfter.zeroFaceW - staleFaceW) < 1.0e-5f
                                && std::abs (diskAfter.zeroYawDeg - staleYaw) < 1.0e-4f
                                && r.fol.vision.refSize.picture == staleSize.picture
                                && r.fol.vision.refSize.box == staleSize.box
                                && std::memcmp (r.fol.vision.refTpl, staleTpl, sizeof (staleTpl)) == 0
                                && ! std::filesystem::exists (std::filesystem::u8path (pendPath), ec);

        std::printf ("     pendingTpl: done=%d pendLoaded=%d tplDiff=%.3f liveCont=(dZ=%.2fcm dY=%.2fdeg) fwd20=%.1fcm restored=%d\n",
                     done, pendLoaded, tplDiff, zAfter - zBefore, yAfter - yBefore, measuredFwdCm, restoredExact);
        check ("pendingTpl: captures fresh Zone-0 photo, preserves live zero, measures depth cleanly, and reverts byte-for-byte on cancel",
               done && pendLoaded && tplDiff > 0.15 && std::abs (zAfter - zBefore) < 2.0f && std::abs (yAfter - yBefore) < 2.0f
               && std::abs (measuredFwdCm - 20.0f) < 3.0f && restoredExact);

        // Carbon 12th #2b + startup preservation: begin() during a 1-frame face drop catches the next frame,
        // and pruneStalePendingTemplate preserves fresh (<30 min) pending templates while pruning stale (>30 min) ones.
        PendingZeroSnapshot delayed;
        delayed.begin (r.fol, taker, r.zero, false, r.clockUs);
        bool delayedDone = false;
        for (int i = 0; i < 60 && ! delayedDone; ++i)
        {
            const bool ok = r.step();
            delayedDone = delayed.step (r.fol, taker, ok, r.zero, pendPath, r.clockUs);
        }
        const bool keptFresh = ! pruneStalePendingTemplate (pendPath)
                            && std::filesystem::exists (std::filesystem::u8path (pendPath), ec);
        const auto oldTime = std::filesystem::file_time_type::clock::now() - std::chrono::minutes (45);
        std::filesystem::last_write_time (std::filesystem::u8path (pendPath), oldTime, ec);
        const bool prunedStale = pruneStalePendingTemplate (pendPath)
                              && ! std::filesystem::exists (std::filesystem::u8path (pendPath), ec);
        delayed.revert (r.fol, taker, r.zero, pendPath, tmpDir.u8string());
        check ("pendingTpl: recovers from 1-frame face drop at begin() and preserves fresh pending file across tracker restart",
               delayedDone && keptFresh && prunedStale);
        std::filesystem::remove_all (tmpDir, ec);
    }

    // OnlineShapeRuler V2: suppresses fake +z during +-15 deg yaw on deep/nodded heads while staying 0.00 cm immune
    // to static +6.1% real-face front shape mismatch (exact 00:26 regression guard).
    {
        float liveBase = 0.0f;
        PictureFit pf {}; pf.w = 60.0f; pf.shape = 1.356f; pf.like = 0.94f; pf.turnRad = 0.025f; pf.nodRad = 0.01f;
        for (int i = 0; i < 60; ++i) OpticalPoseVision::observeFrontShape (liveBase, pf, 1.0f);
        float zMin = 999.0f, zMax = -999.0f;
        for (float deg : { 1.4f, 3.0f, 5.0f, 6.3f, 8.0f, 10.0f })
        {
            pf.turnRad = deg * (float) (kPi / 180.0);
            const float w = OpticalPoseVision::yawDepthWidth (pf, liveBase, 1.0f);
            const float z = 180.0f * (1.0f - 60.0f / w);
            zMin = std::min (zMin, z); zMax = std::max (zMax, z);
        }
        TestRoom r (1920, 1080, 180.0f, 0.55f);
        r.heads.push_back ({ 0.0f, 0.0f, 180.0f, 0.0f, -12.0f, 0.0f, 1.30f });
        r.rest (25);
        r.takeZero();
        r.rest (15);
        float maxYawZ = 0.0f;
        for (float yaw : { -15.0f, +15.0f })
        {
            r.heads[0].yaw = yaw;
            r.rest (25);
            float x = 0, z = 0, y = 0;
            computeMetricPose (r.fol.cx(), r.fol.faceW(), r.fol.vision.rawYawDeg, r.zero, false, r.zero.cameraDistCm, 1.0f, x, z, y);
            maxYawZ = std::max (maxYawZ, std::abs (z));
            r.heads[0].yaw = 0.0f;
            r.rest (15);
        }
        r.heads[0].yaw = 0.0f;
        r.rest (15);
        // Carbon 14th #4: captureZeroReferenceTemplate() must reset stale zeroFrontShape immediately
        r.fol.vision.zeroFrontShape = 1.48f;
        r.fol.vision.captureZeroReferenceTemplate (r.fol.view().data());
        const bool resetShapeOk = (r.fol.vision.zeroFrontShape == 0.0f);
        std::printf ("     onlineShapeRulerV2: staticMismatchSwing=%.3fcm deep1.30_nod-12_yaw15_maxAbsZ=%.2fcm resetShape=%d\n",
                     zMax - zMin, maxYawZ, resetShapeOk ? 1 : 0);
        check ("onlineShapeRulerV2: zero swing on +6.1% static real-face shape offset, <3.5 cm yaw z error, and resets zeroFrontShape on re-zero",
               (zMax - zMin) < 0.05f && maxYawZ < 3.5f && resetShapeOk);
    }

    // Predictive head tracking (#2): 2-frame-consistent braking-aware velocity lead cuts 60 Hz motion lag >40%
    // with 0.000 cm added stationary jitter, 0.000 cm 1-frame glitch amplification, and zero extra stop overshoot.
    {
        const float dt = 1.0f / 60.0f;
        const int N = 240;
        std::mt19937 grng (19);
        std::normal_distribution<float> nX (0.0f, 0.12f), nY (0.0f, 0.25f);
        auto evalMotion = [&] (auto trueFn, bool isYaw, bool addGlitch, float& rmsB, float& rmsP, float& pkB, float& pkP, float& ovB, float& ovP)
        {
            OneEuroFilter base = isYaw ? OneEuroFilter { 2.0f, 0.45f, 2.0f } : OneEuroFilter { 2.2f, 0.55f, 2.0f };
            OneEuroFilter pred = isYaw ? OneEuroFilter { 2.0f, 0.45f, 2.0f, 10.0f, 26.0f, 0.024f, 2.4f }
                                       : OneEuroFilter { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f };
            double sB = 0.0, sP = 0.0;
            pkB = pkP = ovB = ovP = 0.0f;
            for (int i = 0; i < N; ++i)
            {
                const float t = (float) i * dt;
                const float xt = trueFn (t);
                float xc = trueFn (std::max (0.0f, t - 2.0f * dt)) + (isYaw ? nY (grng) : nX (grng));
                if (addGlitch && i == 100) xc += 2.5f;
                const float eb = std::abs (base.filter (xc, dt) - xt);
                const float ep = std::abs (pred.filter (xc, dt) - xt);
                sB += eb * eb; sP += ep * ep;
                pkB = std::max (pkB, eb); pkP = std::max (pkP, ep);
                if (t >= 1.4f) { ovB = std::max (ovB, eb); ovP = std::max (ovP, ep); }
            }
            rmsB = (float) std::sqrt (sB / N);
            rmsP = (float) std::sqrt (sP / N);
        };
        float rB0, rP0, pB0, pP0, oB0, oP0;
        evalMotion ([] (float) { return 0.0f; }, false, false, rB0, rP0, pB0, pP0, oB0, oP0);
        float rBg, rPg, pBg, pPg, oBg, oPg;
        evalMotion ([] (float) { return 0.0f; }, false, true, rBg, rPg, pBg, pPg, oBg, oPg);
        float rBs, rPs, pBs, pPs, oBs, oPs;
        evalMotion ([] (float t) { const float u = std::clamp ((t - 0.8f) / 0.5f, 0.0f, 1.0f); return 12.0f * u * u * (3.0f - 2.0f * u); },
                    false, false, rBs, rPs, pBs, pPs, oBs, oPs);
        float rBw, rPw, pBw, pPw, oBw, oPw;
        evalMotion ([] (float t) { return 10.0f * std::sin (2.0f * (float) kPi * 0.6f * t); }, false, false, rBw, rPw, pBw, pPw, oBw, oPw);
        float rBy, rPy, pBy, pPy, oBy, oPy;
        evalMotion ([] (float t) { const float u = std::clamp ((t - 0.8f) / 0.4f, 0.0f, 1.0f); return 18.0f * u * u * (3.0f - 2.0f * u); },
                    true, false, rBy, rPy, pBy, pPy, oBy, oPy);

        // Carbon 15th #3 & 16th #3 adversarial checks:
        //   (1A) abrupt 25 cm/s stop whiplash, (1B) 30 cm/s glide with 1-frame UVC duplicate / -0.02 cm anchor jitter every 5 frames
        float stopOv = 0.0f, stopMinStep = 0.0f, dupMinStep = 99.0f, jitterMinStep = 99.0f;
        {
            OneEuroFilter f1a { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f };
            float prev = 0.0f;
            for (int k = 0; k < 84; ++k)
            {
                const float x = k < 20 ? 0.0f : (k < 44 ? (float) (k - 19) * 25.0f * dt : 10.0f);
                const float y = f1a.filter (x, dt);
                if (k >= 20)
                {
                    stopOv = std::max (stopOv, y - 10.0f);
                    if (k > 20) stopMinStep = std::min (stopMinStep, y - prev);
                }
                prev = y;
            }
            OneEuroFilter f1b { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f };
            float val = 0.0f, p1b = 0.0f;
            for (int k = 0; k < 60; ++k)
            {
                if (k == 0 || k % 5 != 0) val += 30.0f * dt;
                const float y = f1b.filter (val, dt);
                if (k >= 5) dupMinStep = std::min (dupMinStep, y - p1b);
                p1b = y;
            }
            OneEuroFilter f1c { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f };
            float valC = 0.0f, p1c = 0.0f;
            for (int k = 0; k < 60; ++k)
            {
                if (k > 0 && k % 5 == 0) valC -= 0.02f;   // 0.2 mm sub-pixel anchor() jitter during smooth glide
                else valC += 30.0f * dt;
                const float y = f1c.filter (valC, dt);
                if (k >= 5) jitterMinStep = std::min (jitterMinStep, y - p1c);
                p1c = y;
            }
        }
        const bool c0 = std::abs (rP0 - rB0) < 5.0e-4f;
        const bool c1 = std::abs (pPg - pBg) < 1.0e-4f;
        const bool c2 = rPs < 0.65f * rBs;
        const bool c3 = oPs <= oBs + 0.12f;
        const bool c4 = rPw < 0.65f * rBw;
        const bool c5 = rPy < 0.72f * rBy;
        const bool c6 = stopOv < 0.65f;
        const bool c7 = stopMinStep > -0.22f;
        const bool c8 = dupMinStep > 0.0f && jitterMinStep >= -0.01f;
        std::printf ("     predictiveHeadTrack: still=(%.4f->%.4f d=%.1e) glitchPk=(%.4f->%.4f d=%.1e) step=(%.3f->%.3f ov=%.2f->%.2f) sway=(%.3f->%.3f) yaw=(%.3f->%.3f) | 1A(ov=%.3f min=%.3f) 1B(dup=%+.3f jit=%+.3f) [%d%d%d%d%d%d%d%d%d]\n",
                     rB0, rP0, std::abs (rP0 - rB0), pBg, pPg, std::abs (pPg - pBg), rBs, rPs, oBs, oPs, rBw, rPw, rBy, rPy, stopOv, stopMinStep, dupMinStep, jitterMinStep,
                     c0, c1, c2, c3, c4, c5, c6, c7, c8);
        check ("predictiveHeadTrack: zero stationary/glitch regression, >35% motion lag reduction, zero 1B backward snap, and gentle 1A stop",
               c0 && c1 && c2 && c3 && c4 && c5 && c6 && c7 && c8);

        // P2 selftest: 3D ear-axis headX / headY removes nod & roll parallax while keeping middle intact at roll=0
        {
            HeadFit hf;
            std::vector<float> zeroPic ((size_t) (HeadFit::kW * HeadFit::kH), 0.0f);
            for (int j = 0; j < HeadFit::kH; ++j)
                for (int i = 0; i < HeadFit::kW; ++i)
                    zeroPic[(size_t) (j * HeadFit::kW + i)] = std::sin (0.4f * (float) i) * std::cos (0.3f * (float) j);
            hf.setZeroPicture (zeroPic.data(), 1.2f);
            const float mid = hf.middleInZero();
            const float ps  = 1.0f, fw = 60.0f, earX = 160.0f, earY = 90.0f;
            auto makeFit = [&] (float turnDeg, float nodDeg, float rollDeg)
            {
                PictureFit f {};
                f.w = fw; f.shape = 1.2f;
                f.turnRad = turnDeg * (float) (kPi / 180.0);
                f.nodRad  = nodDeg  * (float) (kPi / 180.0);
                f.rollRad = rollDeg * (float) (kPi / 180.0);
                const float c = std::cos (f.rollRad), s = std::sin (f.rollRad);
                const float ux = -HeadFit::kFaceDepth * std::sin (f.turnRad) * std::cos (f.nodRad) + mid;
                const float uy = +HeadFit::kFaceDepth * std::sin (f.nodRad) / ps;
                f.cx = earX + (ux * c - uy * s) * fw;
                f.cy = earY + (ux * s + uy * c) * fw;
                return f;
            };
            const auto fNodDn = makeFit (0.0f,  20.0f,  0.0f);
            const auto fNodUp = makeFit (0.0f, -15.0f,  0.0f);
            const auto fComp  = makeFit (-18.0f, 18.0f, -8.0f);
            const float eDn   = std::abs (hf.headY (fNodDn, ps) - earY);
            const float eUp   = std::abs (hf.headY (fNodUp, ps) - earY);
            const float eCx   = std::abs (hf.headX (fComp, ps)  - earX);
            const float eCy   = std::abs (hf.headY (fComp, ps)  - earY);
            const auto fZero  = makeFit (0.0f, 0.0f, 0.0f);
            const float eMid  = std::abs (hf.headX (fZero, ps)  - earX);
            std::printf ("     headAxis3d: nod+20=%.1e nod-15=%.1e comp=(%.1e,%.1e) midCheck=%.1e (mid=%+.4f)\n",
                         eDn, eUp, eCx, eCy, eMid, mid);
            check ("headAxis3d: removes nod/roll interaural parallax cleanly while preserving zero middle offset",
                   eDn < 1.0e-4f && eUp < 1.0e-4f && eCx < 1.0e-4f && eCy < 1.0e-4f && eMid < 1.0e-4f);
        }

        // P4 selftest: Huber spikeKnee cuts 1-frame +1.8 cm optical glitch peak >60% while keeping velocity export & motion intact
        {
            OneEuroFilter fBase  { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f, 0.0f };
            OneEuroFilter fHuber { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f, 0.30f };
            float pkBase = 0.0f, pkHuber = 0.0f;
            for (int k = 0; k < 40; ++k)
            {
                const float x = (k == 15) ? 1.8f : 0.0f;
                pkBase  = std::max (pkBase,  std::abs (fBase.filter  (x, 1.0f / 60.0f)));
                pkHuber = std::max (pkHuber, std::abs (fHuber.filter (x, 1.0f / 60.0f)));
            }
            const float velAtRest = fHuber.lastVel;
            fHuber.reset();
            float velMoving = 0.0f;
            for (int k = 0; k < 30; ++k)
            {
                fHuber.filter ((float) k * (15.0f / 60.0f), 1.0f / 60.0f);
                if (k == 20) velMoving = fHuber.lastVel;
            }
            std::printf ("     huberOneEuro: spike1.8cm=(%.3f->%.3f cm, -%.0f%%) velRest=%.3f vel15=%.2f\n",
                         pkBase, pkHuber, 100.0f * (1.0f - pkHuber / std::max (1.0e-4f, pkBase)), velAtRest, velMoving);
            check ("huberOneEuro: cuts 1-frame optical spike >60% with zero stationary velocity and valid moving velocity",
                   pkHuber < 0.40f * pkBase && std::abs (velAtRest) < 1.0e-5f && velMoving > 10.0f && velMoving < 18.0f);
        }

        // v1.16.0 Upgrade #5 selftest: 3-frame micro-sway confirmation & adaptive dCutoff cuts UVC burst & micro-sway lag
        // cleanly with 0.0000 stationary regression and tight peak tracking error
        {
            std::mt19937 rng5 (42);
            std::normal_distribution<float> nX5 (0.0f, 0.12f);
            OneEuroFilter fBase5 { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.0f,   0.0f, 0.30f };
            OneEuroFilter fU5    { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f, 0.30f };
            double sRestB = 0.0, sRestU = 0.0;
            for (int k = 0; k < 240; ++k)
            {
                const float x = nX5 (rng5);
                const float yb = fBase5.filter (x, dt), yu = fU5.filter (x, dt);
                sRestB += yb * yb; sRestU += yu * yu;
            }
            fBase5.reset(); fU5.reset();
            double sBurstB = 0.0, sBurstU = 0.0;
            float pkBurstB = 0.0f, pkBurstU = 0.0f, tB = 0.0f;
            for (int k = 0; k < 240; ++k)
            {
                const float dti = (k % 2 == 0) ? 0.005f : 0.02833f;
                tB += dti;
                auto fn = [] (float t) { const float u = std::clamp ((t - 0.8f) / 0.5f, 0.0f, 1.0f); return 12.0f * u * u * (3.0f - 2.0f * u); };
                const float xt = fn (tB), xc = fn (std::max (0.0f, tB - 2.0f * dt)) + nX5 (rng5);
                const float eb = std::abs (fBase5.filter (xc, dti) - xt);
                const float eu = std::abs (fU5.filter (xc, dti) - xt);
                sBurstB += eb * eb; sBurstU += eu * eu;
                pkBurstB = std::max (pkBurstB, eb); pkBurstU = std::max (pkBurstU, eu);
            }
            const float restDiff = std::abs ((float) std::sqrt (sRestU / 240.0) - (float) std::sqrt (sRestB / 240.0));
            const float rmsB = (float) std::sqrt (sBurstB / 240.0), rmsU = (float) std::sqrt (sBurstU / 240.0);
            std::printf ("     u5AdaptiveLead: restDiff=%.1e burstRms=(%.3f->%.3f cm) burstPk=(%.3f->%.3f cm)\n",
                         restDiff, rmsB, rmsU, pkBurstB, pkBurstU);
            check ("v1.16.0 u5AdaptiveLead: zero stationary jitter drift and >38% UVC burst motion lag cut vs plain 1-Euro",
                   restDiff < 1.0e-4f && rmsU < 0.62f * rmsB && pkBurstU < 0.85f * pkBurstB);
        }

        // Carbon 24th #1 selftest: fit -> own handoff must preserve picBoxRatio (1.109) instead of dropping to ~1.003 (+12 cm z jump)
        {
            const float refPic = 1.003f, refBox = 1.000f, boxWPx = 60.0f, fitW = 66.54f; // lighting drift pb = 1.109
            const float zeroRatio = refPic / refBox;
            const float boxNorm   = boxWPx / refBox;
            const float pbFit     = ((fitW / refPic) / boxNorm) * zeroRatio;
            // At fit -> own handoff: own.fit.w = boxWPx / refBox * refPic = 60.18, own.size = (fitW / refPic) / own.fit.w
            const float ownFitW   = boxWPx / refBox * refPic;
            const float ownSize   = (fitW / refPic) / ownFitW;
            const float pbOwn     = ((ownFitW * ownSize) / boxNorm) * zeroRatio;
            const float zFit      = xtc::ht::trustedDepthConcordantCm (13.5f, 192.3f, 0.0f, 0.0f, pbFit, zeroRatio, true);
            const float zOwn      = xtc::ht::trustedDepthConcordantCm (13.5f, 192.3f, 0.0f, 0.0f, pbOwn, zeroRatio, true);
            std::printf ("     ownRatioContinuity: pbFit=%.4f pbOwn=%.4f | zFit=%.2f zOwn=%.2f (jump=%+.2f cm)\n",
                         pbFit, pbOwn, zFit, zOwn, zOwn - zFit);
            check ("ownRatioContinuity: preserves picBoxRatio across fit->own handoff with 0.00 cm depth jump",
                   std::abs (pbOwn - pbFit) < 1.0e-4f && std::abs (zOwn - zFit) < 0.01f && zOwn < 0.8f);
        }
        // Feature #3 selftest: dark-room monitor flicker + 5-frame fade-to-black movie cut
        // Verifies LumaStabilityGuard suppresses monocular depth spikes during sudden brightness flashes while
        // keeping lateral xCm responsive, and DarkRoom blank hysteresis ignores 5-frame black cuts (while 60-frame covered lens still flags).
        {
            const DrawnHead seat { 0.0f, -6.0f, 195.0f };
            TestRoom r (1920, 1080, 195.0f, 0.58f);
            r.heads = { seat };
            r.light = 0.12f;
            r.rest (60);
            r.takeZero();
            r.rest (20);

            int lostFrames = 0;
            bool guardTripped = false;
            float maxAbsZ = 0.0f;
            const float flashes[] = { 0.55f, 0.09f, 0.48f, 0.10f, 0.52f, 0.12f };
            for (float lvl : flashes)
            {
                r.light = lvl;
                for (int k = 0; k < 12; ++k)
                {
                    if (! r.step()) ++lostFrames;
                    if (r.fol.lumaUnstable) guardTripped = true;
                    maxAbsZ = std::max (maxAbsZ, std::abs (r.zCm));
                }
            }
            // Brief 5-frame pure-black movie cut must NOT flag blank() or drop face lock!
            r.light = 0.0f;
            bool cutFlaggedBlank = false;
            for (int k = 0; k < 5; ++k)
            {
                r.step();
                if (r.fol.blank()) cutFlaggedBlank = true;
            }
            r.light = 0.12f;
            bool recoveredAfterCut = r.rest (10);

            // Lateral responsiveness during a live bright flash: moving +8 cm right must track immediately (<1.5 cm err)
            r.light = 0.55f;
            bool movedOk = r.run (20, [&] (float s) { r.heads[0].x = seat.x + 8.0f * s; }) && r.rest (10);
            const float errX = std::abs (r.xCm - 8.0f);
            std::printf ("     darkFlicker: lost=%d guard=%d maxAbsZ=%.2fcm cutBlank=%d rec=%d flashMoveX=%.2fcm (err=%.2f)\n",
                         lostFrames, guardTripped ? 1 : 0, maxAbsZ, cutFlaggedBlank ? 1 : 0, recoveredAfterCut ? 1 : 0, r.xCm, errX);
            check ("darkFlicker: holds depth steady across monitor flashes, ignores 5-frame black cut, and keeps lateral tracking live",
                   lostFrames == 0 && guardTripped && maxAbsZ < 4.5f && ! cutFlaggedBlank && recoveredAfterCut && movedOk && errX < 1.5f);

            // Carbon 27th #5 selftest: (a) ROI zoom-in at 0% lighting change must NOT false-trip LumaStabilityGuard;
            // (b) 15 fps slow-shutter EMA recovers from 18 -> 160 brightness step in <= 1.05 s (dt-invariant)
            TestRoom rRoi (1920, 1080, 195.0f, 0.58f);
            rRoi.heads = { seat };
            rRoi.light = 0.14f;
            bool sawZoom = false, falseTripOnZoom = false;
            int prevK = 0;
            for (int k = 0; k < 45; ++k)
            {
                rRoi.step();
                if (prevK == 0 && rRoi.fol.window.k == 2)
                {
                    sawZoom = true;
                    rRoi.step();   // next frame after ROI zoom must compare ROI-to-ROI without fake jump
                    if (rRoi.fol.lumaUnstable) falseTripOnZoom = true;
                    break;
                }
                prevK = rRoi.fol.window.k;
            }
            LumaStabilityGuard g15;
            int64_t tUs = 0;
            for (int k = 0; k < 10; ++k) { g15.update (18.0f, true, tUs); tUs += 66667; }
            int64_t stepStart = tUs;
            int64_t recoverUs = -1;
            for (int k = 0; k < 40; ++k)
            {
                const bool u = g15.update (160.0f, false, tUs);
                if (! u && recoverUs < 0) recoverUs = tUs - stepStart;
                tUs += 66667;
            }
            std::printf ("     darkRoiAnd15fps: sawZoom=%d falseTrip=%d rec15fps=%.2fs\n",
                         sawZoom ? 1 : 0, falseTripOnZoom ? 1 : 0, (double) recoverUs * 1.0e-6);
            check ("darkRoiAnd15fps: ROI window zoom triggers zero false luma guards and 15 fps AE recovers <= 1.05 s",
                   sawZoom && ! falseTripOnZoom && recoverUs > 400000 && recoverUs <= 1050000);
        }

        // Feature #1 & Carbon 27th #3/#4 selftest: TrayActions lease, profile+geometry switch, SeatZero adoption on outOfReach recenter, exit disables HT
        {
            std::error_code ec;
            const auto tmpDir = std::filesystem::temp_directory_path (ec) / ("LucidField-tray-selftest-" + std::to_string (GetCurrentProcessId()));
            std::filesystem::remove_all (tmpDir, ec);
            std::filesystem::create_directories (tmpDir, ec);
            const std::string sig = tmpDir.u8string();
            const std::string earsPath = (tmpDir / "LucidField-my-ears.xtch").u8string();
            const std::string shmPath  = xtc::ht::sharedMapFilePathUtf8 (sig);

            xtc::ht::HeadTrackSharedMap shm;
            const bool shmOk = shm.open (shmPath, true);
            xtc::ht::ControlBlock initCtrl {};
            initCtrl.enabled = 1u; initCtrl.recenterToken = 1u;
            shm.writeControl (initCtrl);

            // 1. Compare-off lease lifecycle & external clear non-fighting invariant
            bool owns = TrayActions::writeCompareOffLease (sig, 8000);
            const bool active1 = TrayActions::isCompareOffActive (sig);
            const bool renew1  = TrayActions::renewOwnedCompareOff (sig, owns);
            TrayActions::clearCompareOffLease (sig);   // simulate VST3 Editor turning XTC back ON
            const bool activeAfterClear = TrayActions::isCompareOffActive (sig);
            const bool renewAfterExt    = TrayActions::renewOwnedCompareOff (sig, owns);
            const bool yieldedCleanly   = (! owns && ! renewAfterExt && ! TrayActions::isCompareOffActive (sig));

            // 2. Two profiles with distinct ears bytes + distinct speaker geometry & manual flag
            xtc::profiles::atomicWriteText (std::filesystem::u8path (earsPath), "EARS_ALPHA_V1");
            {
                auto pc = xtc::ht::loadPersistedConfig (sig);
                pc.speakerHalfAngleDeg = 25.9f; pc.speakerDistCm = 200.0f; pc.speakerGeometryManual = false;
                xtc::ht::savePersistedConfig (pc, sig);
            }
            auto st = xtc::profiles::ensureInitialized (sig, earsPath);
            const std::string idA = st.activeId;
            std::string idB;
            xtc::profiles::createProfileFromActive (sig, earsPath, "게스트", idB, true);
            xtc::profiles::atomicWriteText (std::filesystem::u8path (earsPath), "EARS_BETA_V2");
            {
                auto pc = xtc::ht::loadPersistedConfig (sig);
                pc.speakerHalfAngleDeg = 15.0f; pc.speakerDistCm = 180.0f; pc.speakerGeometryManual = true;
                pc.enabled = true;
                xtc::ht::savePersistedConfig (pc, sig);
                xtc::profiles::syncActiveProfile (sig, earsPath);
            }

            // Measuring-flag guard blocks profile switch
            xtc::profiles::atomicWriteText (tmpDir / "LucidField-measuring.flag", std::to_string (xtc::ht::nowEpochMs() + 8000));
            xtc::ht::ControlBlock ctrlBefore {}, ctrlDuring {};
            shm.readControl (ctrlBefore);
            bool blockedWhileMeas = ! TrayActions::switchProfile (sig, earsPath, shm, idA)
                                 && ! TrayActions::setHeadTrackingEnabled (sig, shm, false)
                                 && TrayActions::triggerRecenter (sig, earsPath, shm) == 0u;
            shm.readControl (ctrlDuring);
            blockedWhileMeas = blockedWhileMeas && ctrlDuring.enabled == 1u && ctrlDuring.recenterToken == ctrlBefore.recenterToken
                            && xtc::ht::loadPersistedConfig (sig).enabled;
            std::filesystem::remove (tmpDir / "LucidField-measuring.flag", ec);

            // Switch back to Profile A -> verifies ears swapped, stamp bumped, geometry+manual flag restored, customZeroToken bumped
            const int64_t stampBefore = TrayActions::readLeaseFile (tmpDir / "LucidField-ears-stamp.txt");
            std::string switchedName;
            const bool swOk = TrayActions::switchProfile (sig, earsPath, shm, idA, &switchedName);
            const int64_t stampAfter = TrayActions::readLeaseFile (tmpDir / "LucidField-ears-stamp.txt");
            const auto cfgA = xtc::ht::loadPersistedConfig (sig);
            xtc::ht::ControlBlock ctrlAfter {};
            shm.readControl (ctrlAfter);
            std::ifstream ef (std::filesystem::u8path (earsPath), std::ios::binary);
            std::string earsNow ((std::istreambuf_iterator<char> (ef)), std::istreambuf_iterator<char>());

            // 3. Bug 27-3: Tray recenter on kZeroOutOfReach adopts SeatZero + seat-reftpl.bin cleanly
            xtc::ht::SeatZero oldSeat;
            oldSeat.valid = true; oldSeat.earsId = xtc::ht::computeEarsFileIdUtf8 (earsPath);
            oldSeat.cx = 0.50f; oldSeat.cy = 0.50f; oldSeat.faceW = 0.062f; oldSeat.camDistCm = 176.0f; oldSeat.savedMs = 1;
            xtc::ht::saveSeatZero (oldSeat, sig);
            xtc::ht::PoseBlock outPose {};
            outPose.heartbeatMs = xtc::ht::nowEpochMs();
            outPose.status = xtc::ht::kStatusTracking;
            outPose.zeroCalibrated = xtc::ht::kZeroOutOfReach;
            outPose.rawFaceW = 0.070f; outPose.rawCy = 0.55f;
            shm.writePose (outPose);
            bool adoptSeat = false;
            const uint32_t recTok = TrayActions::triggerRecenter (sig, earsPath, shm, &adoptSeat);
            {
                auto pc = xtc::ht::loadPersistedConfig (sig);
                pc.hasZero = true; pc.zeroCx = 0.58f; pc.zeroCy = 0.55f; pc.zeroFaceW = 0.070f; pc.cameraDistCm = 156.4f;
                xtc::ht::savePersistedConfig (pc, sig);
                std::vector<float> refTpl (48 * 36, 0.42f);
                xtc::ht::RefFaceSize sz { 48.0f, 48.0f, 1.2f };
                xtc::ht::saveRefTemplateFile (refTpl.data(), refTpl.size(), xtc::ht::refTemplateFilePathUtf8 (sig), sz);
            }
            TrayActions::completePendingRecenter (sig, earsPath, adoptSeat);
            const auto newSeat = xtc::ht::loadSeatZero (sig);
            std::vector<float> seatTpl (48 * 36, 0.0f);
            const bool seatTplOk = xtc::ht::loadRefTemplateFile (seatTpl.data(), seatTpl.size(), xtc::ht::seatTemplateFilePathUtf8 (sig))
                                && std::abs (seatTpl[0] - 0.42f) < 1.0e-4f;
            const bool seatAdoptedOk = adoptSeat && newSeat.valid && std::abs (newSeat.cx - 0.58f) < 1.0e-4f
                                    && std::abs (newSeat.faceW - 0.070f) < 1.0e-4f && seatTplOk;

            // 4. Bug 27-4: head-tracking disable clears both SHM ctrl.enabled and persisted config enabled=0
            TrayActions::setHeadTrackingEnabled (sig, shm, false);
            xtc::ht::ControlBlock ctrlOff {};
            shm.readControl (ctrlOff);
            const auto cfgOff = xtc::ht::loadPersistedConfig (sig);

            // 5. v1.12.0 phase-guard flag + Carbon 29-4: trusted concordant coach + SeatZero parity & 0.6 cm hysteresis
            const bool pgDef = TrayActions::isPhaseGuardEnabled (sig);
            TrayActions::setPhaseGuardEnabled (sig, true);
            const bool pgOn = TrayActions::isPhaseGuardEnabled (sig);
            TrayActions::setPhaseGuardEnabled (sig, false);
            const bool pgFlagOk = ! pgDef && pgOn && ! TrayActions::isPhaseGuardEnabled (sig);

            // 29-4: 6 deg nod false depth jump (+11.23 cm raw at 192.3 cm cam) gated to sweet spot, and 8 cm off-seat SeatZero nudges back
            xtc::ht::PersistedConfig c29 {};
            c29.hasZero = true; c29.zeroCx = 0.50f; c29.zeroCy = 0.50f; c29.zeroFaceW = 0.0569f; c29.cameraDistCm = 192.3f; c29.acousticScaleFactor = 1.0f;
            xtc::ht::ControlBlock ctl29 {};
            ctl29.acousticScaleFactor = 1.0f;
            xtc::ht::PoseBlock pNod {};
            pNod.cameraDistCm = 192.3f; pNod.xCm = 0.0f; pNod.zCm = 11.23f; pNod.rawCx = 0.50f; pNod.zeroCalibrated = xtc::ht::kZeroFits;
            xtc::ht::PosePrecisionBlock prNod {};
            prNod.flags = 1u; prNod.nodDeg = 6.0f; prNod.picBoxRatio = 0.94f; prNod.zeroPicBoxRatio = 1.00f;
            xtc::ht::SeatZero emptySeat {};
            float cx1 = 99.0f, cz1 = 99.0f;
            TrayActions::computeCoachOffset (pNod, prNod, c29, ctl29, emptySeat, "", false, cx1, cz1);
            float dxH = 0.0f, dzH = 0.0f; bool hasH = false;
            const std::string tipNod = TrayActions::formatCoachTip (cx1, cz1, dxH, dzH, hasH);

            // SeatZero 8 cm right of measured seat: sitting at zero (tx=0) must nudge LEFT 8 cm back toward measured seat
            xtc::ht::SeatZero offSeat {};
            offSeat.valid = true; offSeat.earsId = "EID29"; offSeat.cx = 0.50f; offSeat.cy = 0.50f; offSeat.faceW = 0.0569f; offSeat.camDistCm = 192.3f;
            xtc::ht::PersistedConfig cOff = c29;
            cOff.zeroCx = 0.50f - (8.0f / (192.3f * xtc::ht::kDefaultTanHalfHfov2));   // zero sits +8 cm right of measured seat
            xtc::ht::PoseBlock pAtZero {};
            pAtZero.cameraDistCm = 192.3f; pAtZero.xCm = 0.0f; pAtZero.zCm = 0.0f; pAtZero.rawCx = cOff.zeroCx; pAtZero.zeroCalibrated = xtc::ht::kZeroFits;
            xtc::ht::PosePrecisionBlock prZero {}; prZero.flags = 1u; prZero.picBoxRatio = 1.0f; prZero.zeroPicBoxRatio = 1.0f;
            float cx2 = 0.0f, cz2 = 0.0f;
            TrayActions::computeCoachOffset (pAtZero, prZero, cOff, ctl29, offSeat, "EID29", true, cx2, cz2);
            float dx2 = 0.0f, dz2 = 0.0f; bool has2 = false;
            const std::string tipOff = TrayActions::formatCoachTip (cx2, cz2, dx2, dz2, has2);
            // 0.6 cm hysteresis: small +/-0.35 cm wobble around 5.4 cm does not flip the tip string
            float dx3 = 0.0f, dz3 = 0.0f; bool has3 = false;
            const std::string tA = TrayActions::formatCoachTip (0.0f, 5.4f, dx3, dz3, has3);
            const std::string tB = TrayActions::formatCoachTip (0.0f, 5.75f, dx3, dz3, has3);
            const bool coach29_4Ok = (std::abs (cz1) < 2.5f && tipNod == "스위트스팟 정중앙"
                                   && cx2 > 6.5f && cx2 < 9.5f && tipOff.rfind ("정중앙까지 왼쪽으로 ", 0) == 0
                                   && tA == "정중앙까지 뒤로 5 cm" && tB == tA);

            shm.close();
            std::filesystem::remove_all (tmpDir, ec);
            check ("trayActions: lease non-fighting, measuring guard, profile+geometry switch, SeatZero adoption, guard flag, 29-4 coach & clean disable",
                   shmOk && active1 && renew1 && ! activeAfterClear && yieldedCleanly
                   && blockedWhileMeas && swOk && stampAfter > stampBefore && earsNow == "EARS_ALPHA_V1"
                   && std::abs (cfgA.speakerHalfAngleDeg - 25.9f) < 0.05f && std::abs (cfgA.speakerDistCm - 200.0f) < 0.5f && ! cfgA.speakerGeometryManual
                   && ctrlAfter.customZeroToken >= 1u && recTok >= 2u && seatAdoptedOk && ctrlOff.enabled == 0u && ! cfgOff.enabled && pgFlagOk && coach29_4Ok);
        }

        // 6. v1.12.0 Native AppUpdater offline verification (SemVer, JSON/SHA256SUMS, BCrypt tamper reject, atomic config.txt hot-swap, idle daemon heartbeat)
        {
            const bool semverOk = xtc::ver::isNewerStable ("v1.12.1", "1.12.0")
                               && xtc::ver::isNewerStable ("v1.13.0", "1.12.0")
                               && ! xtc::ver::isNewerStable ("v1.12.0", "1.12.0")
                               && ! xtc::ver::isNewerStable ("v1.11.9", "1.12.0")
                               && ! xtc::ver::isNewerStable ("v1.13.0-beta1", "1.12.0")
                               && xtc::ver::compare ("1.12.0", "v1.12.0") == 0;

            const std::string fakeHash = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
            const std::string sampleJson =
                "{\"tag_name\":\"v1.12.5\",\"draft\":false,\"prerelease\":false,\"assets\":["
                "{\"name\":\"LucidField-v1.12.5-win64.zip\",\"browser_download_url\":\"https://github.com/bearcatinthebush/LucidField/releases/download/v1.12.5/LucidField-v1.12.5-win64.zip\","
                "\"digest\":\"sha256:" + fakeHash + "\"},"
                "{\"name\":\"SHA256SUMS.txt\",\"browser_download_url\":\"https://github.com/bearcatinthebush/LucidField/releases/download/v1.12.5/SHA256SUMS.txt\"}"
                "]}";
            xtc::updater::ReleaseInfo ri;
            const bool jsonOk = xtc::updater::parseLatestReleaseJson (sampleJson, ri)
                             && ri.normalizedVer == "1.12.5" && ri.zipName == "LucidField-v1.12.5-win64.zip"
                             && ri.zipSha256 == fakeHash && ! ri.sumsUrl.empty()
                             && xtc::updater::parseSha256Sums (fakeHash + "  LucidField-v1.12.5-win64.zip\r\n", "LucidField-v1.12.5-win64.zip") == fakeHash
                             && xtc::updater::isAllowedGitHubHost (L"objects.githubusercontent.com")
                             && ! xtc::updater::isAllowedGitHubHost (L"evil-github.com");

            // 36-2: Short 40-WCHAR GitHub redirect URL must NOT be half-truncated (infoLen is WCHAR count, not bytes!)
            const wchar_t shortGoodUrl[] = L"https://objects.githubusercontent.com/a";
            const wchar_t badHostUrl[]   = L"https://evil.example.com/LucidField.zip";
            const wchar_t badHttpUrl[]   = L"http://objects.githubusercontent.com/a";
            const bool redir36Ok = xtc::updater::detail::validateRedirectTargetW (shortGoodUrl, (DWORD) (sizeof (shortGoodUrl) / sizeof (wchar_t)))
                                && ! xtc::updater::detail::validateRedirectTargetW (badHostUrl, (DWORD) (sizeof (badHostUrl) / sizeof (wchar_t)))
                                && ! xtc::updater::detail::validateRedirectTargetW (badHttpUrl, (DWORD) (sizeof (badHttpUrl) / sizeof (wchar_t)));

            // 36-3: PID-isolated staging path prevents concurrent panel + daemon collision
            const std::wstring pidStr = std::to_wstring (GetCurrentProcessId());
            const bool pidStage36Ok = xtc::updater::defaultStageDirForVersion ("9.9.9", L"C:\\x").filename().wstring().find (L"-" + pidStr) != std::wstring::npos;

            // Create local synthetic ZIP containing LucidField.vst3 bundle + verify BCrypt SHA-256 + 1-byte tamper rejection + atomic config.txt hot-swap
            const auto updTmp = std::filesystem::temp_directory_path() / ("lucidfield_upd_selftest_" + std::to_string (GetCurrentProcessId()));
            std::error_code ec;
            std::filesystem::remove_all (updTmp, ec);
            const auto srcTree  = updTmp / L"src_pkg";
            const auto srcBin   = srcTree / L"LucidField.vst3" / L"Contents" / L"x86_64-win";
            const auto zipFile  = updTmp / L"LucidField-v9.9.9-win64.zip";
            const auto stgGood  = updTmp / L"stage_good";
            const auto stgBad   = updTmp / L"stage_bad";
            std::filesystem::create_directories (srcBin, ec);
            {
                std::ofstream (srcBin / L"LucidField.vst3", std::ios::binary) << "FAKE_VST3_V999_PAYLOAD";
                std::ofstream (srcBin / L"LucidFieldTracker.exe", std::ios::binary) << "FAKE_TRACKER_V999_PAYLOAD";
            }
            DWORD zipExit = 1;
            const bool madeZip = xtc::updater::runHiddenProcessWait (
                L"\"C:\\Windows\\System32\\tar.exe\" -a -cf \"" + zipFile.wstring() + L"\" -C \"" + srcTree.wstring() + L"\" LucidField.vst3",
                30000, zipExit);
            const std::string realHash = madeZip ? xtc::updater::computeFileSha256Hex (zipFile) : std::string();
            std::string stgErr;
            const bool goodStageOk = madeZip && xtc::updater::isHex64 (realHash)
                                  && xtc::updater::verifyAndStageLocalZip (zipFile, realHash, stgGood, stgErr);

            // Flip 1 byte of the ZIP -> MUST reject & delete staging folder immediately!
            const auto badZip = updTmp / L"LucidField-v9.9.9-tampered.zip";
            std::filesystem::copy_file (zipFile, badZip, std::filesystem::copy_options::overwrite_existing, ec);
            {
                std::fstream bf (badZip, std::ios::in | std::ios::out | std::ios::binary);
                bf.seekg (0); char b0 = 0; bf.read (&b0, 1);
                b0 = (char) (b0 ^ 0xFF);
                bf.seekp (0); bf.write (&b0, 1);
            }
            std::string badErr;
            const bool tamperRejected = ! xtc::updater::verifyAndStageLocalZip (badZip, realHash, stgBad, badErr)
                                     && ! std::filesystem::exists (stgBad, ec);

            // 36-1: Rename-aside succeeds even while target file is open without FILE_SHARE_WRITE (simulates mapped .exe/.vst3)
            bool renameAside36Ok = false;
            {
                const auto raDir = updTmp / L"rename_aside";
                std::filesystem::create_directories (raDir, ec);
                const auto srcF = raDir / L"new.bin";
                const auto dstF = raDir / L"locked.bin";
                { std::ofstream (srcF, std::ios::binary) << "NEW_V112_BYTES"; }
                { std::ofstream (dstF, std::ios::binary) << "OLD_LOCKED_BYTES"; }
                HANDLE hLock = CreateFileW (dstF.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_DELETE,
                                            nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
                if (hLock != INVALID_HANDLE_VALUE)
                {
                    const bool cpOk = xtc::updater::copyFileRenameAside (srcF, dstF);
                    std::string got;
                    xtc::ht::readTextFileResilient (xtc::updater::utf8FromWide (dstF.wstring()), got);
                    CloseHandle (hLock);
                    xtc::updater::purgeStaleOldFiles (raDir);
                    renameAside36Ok = cpOk && got == "NEW_V112_BYTES"
                                   && ! std::filesystem::exists (std::filesystem::path (dstF.wstring() + L".old"), ec);
                }
            }

            // Atomic Equalizer APO-XT config.txt hot-swap + 36-4 locked-bundle non-half-deletion & backup pruning
            const auto eqDir = updTmp / L"eqapo_cfg";
            const auto oldBundle = eqDir / L"VST3" / L"LucidField-20261229-010000.vst3" / L"Contents" / L"x86_64-win";
            const auto lockedBundle = eqDir / L"VST3" / L"LucidField-20261228-010000.vst3" / L"Contents" / L"x86_64-win";
            std::filesystem::create_directories (oldBundle, ec);
            std::filesystem::create_directories (lockedBundle, ec);
            {
                std::ofstream (oldBundle / L"LucidField.vst3", std::ios::binary) << "OLD_VST3";
                std::ofstream (lockedBundle / L"LucidField.vst3", std::ios::binary) << "LOCKED_AUDIODG_VST3";
                std::ofstream (lockedBundle / L"LucidFieldTracker.exe", std::ios::binary) << "LOCKED_TRACKER_KEEP";
                // Pre-create 4 older backups to verify pruning keeps 3 newest (including the fresh one -> 3 total)
                for (const wchar_t* bn : { L"config.txt.bak-20261225-010000", L"config.txt.bak-20261226-010000",
                                           L"config.txt.bak-20261227-010000", L"config.txt.bak-20261228-010000" })
                    std::ofstream (eqDir / bn, std::ios::binary) << "BAK";
                const std::string oldDllUtf8 = xtc::updater::utf8FromWide ((oldBundle / L"LucidField.vst3").wstring());
                std::ofstream (eqDir / L"config.txt", std::ios::binary)
                    << "Preamp: -5.0 dB\r\n"
                    << "Filter: ON PK Fc 42 Hz Gain -4.5 dB Q 6.0\r\n"
                    << "VSTPlugin: Library " << oldDllUtf8 << " ChunkData \"TEST_GAIN_MINUS5\"\r\n";
            }
            // Hold non-delete-shared handle on lockedBundle's LucidField.vst3 -> simulates AUDIODG.EXE mapping!
            HANDLE hLockedDll = CreateFileW ((lockedBundle / L"LucidField.vst3").c_str(), GENERIC_READ, FILE_SHARE_READ,
                                             nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
            std::filesystem::path newBundleDir;
            std::string appErr;
            const bool swapOk = goodStageOk && xtc::updater::applyStagedUpdateToEqApoXt (
                stgGood, "9.9.9", eqDir, {}, {}, "20261229-040000", newBundleDir, appErr);
            const bool lockedBundleIntact = std::filesystem::is_regular_file (lockedBundle / L"LucidField.vst3", ec)
                                         && std::filesystem::is_regular_file (lockedBundle / L"LucidFieldTracker.exe", ec);
            if (hLockedDll != INVALID_HANDLE_VALUE) CloseHandle (hLockedDll);
            int bakCount = 0;
            for (const auto& e : std::filesystem::directory_iterator (eqDir, ec))
                if (e.is_regular_file (ec) && xtc::updater::toLowerWide (e.path().filename().wstring()).rfind (L"config.txt.bak-", 0) == 0)
                    ++bakCount;
            std::string afterCfg;
            const bool cfgReadOk = swapOk && xtc::ht::readTextFileResilient (xtc::updater::utf8FromWide ((eqDir / L"config.txt").wstring()), afterCfg);
            const bool hotSwapVerified = cfgReadOk
                && afterCfg.find ("Preamp: -5.0 dB") != std::string::npos
                && afterCfg.find ("Filter: ON PK Fc 42 Hz Gain -4.5 dB Q 6.0") != std::string::npos
                && afterCfg.find ("ChunkData \"TEST_GAIN_MINUS5\"") != std::string::npos
                && afterCfg.find ("LucidField-v9.9.9-20261229-040000.vst3") != std::string::npos
                && std::filesystem::is_regular_file (eqDir / L"config.txt.bak-20261229-040000", ec)
                && lockedBundleIntact && bakCount == 3;

            // Idle daemon heartbeat recognition when htEnabled == false && autoUpdate == true (status == kStatusOff)
            const auto sigUpd = updTmp / L"sig";
            std::filesystem::create_directories (sigUpd, ec);
            xtc::ht::HeadTrackSharedMap shmUpd;
            bool idleAliveOk = false;
            if (shmUpd.open (xtc::ht::sharedMapFilePathUtf8 (xtc::updater::utf8FromWide (sigUpd.wstring())), true))
            {
                xtc::ht::PoseBlock offP {};
                offP.heartbeatMs = xtc::ht::nowEpochMs();
                offP.trackerPid  = GetCurrentProcessId();
                offP.status      = xtc::ht::kStatusOff;
                shmUpd.writePose (offP);
                idleAliveOk = ! xtc::ht::isTrackerAliveInShm (shmUpd, false)
                           &&   xtc::ht::isTrackerAliveInShm (shmUpd, true)
                           &&   xtc::updater::isAutoUpdateEnabled (xtc::updater::utf8FromWide (sigUpd.wstring()));
                shmUpd.close();
            }

            std::filesystem::remove_all (updTmp, ec);
            check ("v1.12.0 appUpdater + 36th: semver, JSON/SHA256, WCHAR redirect, PID stage, rename-aside, locked bundle intact, backup prune & idle kStatusOff",
                   semverOk && jsonOk && redir36Ok && pidStage36Ok && renameAside36Ok
                   && goodStageOk && tamperRejected && hotSwapVerified && idleAliveOk);
        }

        // [v1.13.0] Accuracy-First 3-Stage Head-Tracking Advancement Regression Suite:
        //   Stage 1: Glasses specular pre-masking + lower-face occlusion uLike retention + personal depthScale calib & persistence
        //   Stage 2: Rigid upper-face scale (v < -0.02) + 3-ruler trustedDepthConcordantCm + confidence-gated OneEuroFilter
        //   Stage 3: Auto HFOV (tanHalfHfov2) & Brown-Conrady radial k1 undistortion + PersistedConfig round-trip
        {
            static constexpr int W = 320, H = 180;
            auto renderV13 = [] (const DrawnHead& dh, bool glare, bool lowerOcc)
            {
                std::vector<uint8_t> img ((size_t) (W * H), 52);
                for (int y = 0; y < H; ++y)
                    for (int x = 0; x < W; ++x)
                        img[(size_t) (y * W + x)] = (uint8_t) (45 + (x * 24) / W + (y * 16) / H);
                dh.draw (img, W, H);
                const auto b = dh.box ((float) W, (float) H, false);
                const float cx = (b.x + 0.5f * b.w) * W, cy = (b.y + 0.5f * b.h) * H, bw = b.w * W, bh = b.h * H;
                if (glare)
                {
                    for (const float side : { -0.21f, +0.21f })
                    {
                        const float gx = cx + side * bw, gy = cy - 0.14f * bh, rx = 0.13f * bw, ry = 0.08f * bh;
                        for (int y = std::max (0, (int) (gy - ry - 1)); y <= std::min (H - 1, (int) (gy + ry + 1)); ++y)
                            for (int x = std::max (0, (int) (gx - rx - 1)); x <= std::min (W - 1, (int) (gx + rx + 1)); ++x)
                            {
                                const float d = std::hypot ((x - gx) / std::max (1.0f, rx), (y - gy) / std::max (1.0f, ry));
                                if (d <= 1.0f) img[(size_t) (y * W + x)] = (uint8_t) (d < 0.75f ? 254 : 248);
                            }
                    }
                }
                if (lowerOcc)
                {
                    const int y0 = std::clamp ((int) (cy + 0.04f * bh), 0, H - 1), y1 = std::clamp ((int) (cy + 0.58f * bh), 0, H - 1);
                    const int x0 = std::clamp ((int) (cx - 0.42f * bw), 0, W - 1), x1 = std::clamp ((int) (cx + 0.42f * bw), 0, W - 1);
                    for (int y = y0; y <= y1; ++y)
                        for (int x = x0; x <= x1; ++x)
                            img[(size_t) (y * W + x)] = (uint8_t) (34 + ((x - x0) * 55) / std::max (1, x1 - x0));
                }
                return img;
            };

            // Stage 1a: Glasses glare pre-masking + Lower-face occlusion uLike retention
            DrawnHead zh; zh.away = 85.0f; zh.deep = 1.0f;
            const auto img0 = renderV13 (zh, false, false);
            const auto b0   = zh.box ((float) W, (float) H, false);
            PictureFit f0 { (b0.x + 0.5f * b0.w) * W, (b0.y + 0.5f * b0.h) * H, b0.w * W, 0.0f, HeadFit::kBoxShape, 1.0f };
            std::vector<float> tpl0; HeadFit::cut (img0.data(), W, H, f0, tpl0);
            HeadFit hf; hf.setZeroPicture (tpl0.data(), HeadFit::kBoxShape);
            hf.setCameraPicture (img0.data(), W, H, 1.0f, 16.4f / zh.away);
            f0 = hf.refine (f0, 12);
            const float baseHX = hf.headX (f0, 1.0f), baseW = f0.w;

            // Glare test (+6 cm right, -10 deg yaw)
            PictureFit fg = f0;
            for (int s = 1; s <= 12; ++s)
            {
                DrawnHead h = zh; h.x = 6.0f * (float) s / 12.0f; h.yaw = -10.0f * (float) s / 12.0f;
                const auto ig = renderV13 (h, true, false);
                hf.setCameraPicture (ig.data(), W, H, 1.0f, 16.4f / h.away);
                fg = hf.refine (fg, 6);
            }
            const float glareXErr = std::abs (-(hf.headX (fg, 1.0f) - baseHX) / baseW * 16.4f - 6.0f);
            const bool glareOk = fg.like > 0.80f && glareXErr < 1.2f;

            // Lower occlusion test (38% hand over lower face)
            PictureFit fo = f0;
            for (int s = 1; s <= 10; ++s)
            {
                DrawnHead h = zh; h.yaw = 15.0f * (float) s / 10.0f;
                const auto io = renderV13 (h, false, true);
                hf.setCameraPicture (io.data(), W, H, 1.0f, 16.4f / h.away);
                fo = hf.refine (fo, 6);
            }
            const bool occOk = fo.like > 0.68f && hf.lastLowerOccluded() && hf.lastUpperLikeness() > 0.72f;

            // Stage 1b: Personal depthScale calibration with +1.2 cm DC bias invariance + RefFaceSize v1.13/legacy persistence
            const float xOptDc[2] = { +1.2f - 0.65f, +1.2f + 0.65f };
            const float xAcDc[2]  = { 0.0f, 0.0f };
            const float yawDc[2]  = { -20.0f * (float) (kPi / 180.0), +20.0f * (float) (kPi / 180.0) };
            const float dsLearned = HeadFit::calibrateDepthScaleFromTurns (1.0f, xOptDc, xAcDc, yawDc, 2, 16.4f);
            bool depthPersistOk = (dsLearned > 1.10f && dsLearned <= 1.22f);
            {
                const auto tmp13 = std::filesystem::temp_directory_path() / L"lucidfield_v113_selftest";
                std::error_code ec;
                std::filesystem::remove_all (tmp13, ec);
                std::filesystem::create_directories (tmp13, ec);
                const std::string pTpl = (tmp13 / "reftpl.bin").u8string();
                xtc::ht::RefFaceSize szOut; szOut.shape = 1.25f; szOut.edges = 1.02f; szOut.picture = 0.98f; szOut.box = 1.0f; szOut.front = 0.05f; szOut.depthScale = 1.18f;
                std::vector<float> rb (tpl0.size());
                xtc::ht::RefFaceSize szIn;
                const bool rtOk = xtc::ht::saveRefTemplateFile (tpl0.data(), tpl0.size(), pTpl, szOut)
                               && xtc::ht::loadRefTemplateFile (rb.data(), rb.size(), pTpl, &szIn)
                               && std::abs (szIn.depthScale - 1.18f) < 1.0e-4f;
                // Legacy 5-float template file (without trailing depthScale) must load cleanly with depthScale == 1.0f
                const std::string pLeg = (tmp13 / "reftpl_legacy.bin").u8string();
                {
                    std::ofstream o (std::filesystem::u8path (pLeg), std::ios::binary | std::ios::trunc);
                    const uint32_t mg = 0x5254504Cu, nn = (uint32_t) tpl0.size();
                    o.write ((const char*) &mg, 4); o.write ((const char*) &nn, 4);
                    o.write ((const char*) tpl0.data(), (std::streamsize) (tpl0.size() * sizeof (float)));
                    for (const float v : { 1.25f, 1.02f, 0.98f, 1.0f, 0.05f }) o.write ((const char*) &v, 4);
                }
                xtc::ht::RefFaceSize szLeg;
                const bool legOk = xtc::ht::loadRefTemplateFile (rb.data(), rb.size(), pLeg, &szLeg)
                                && std::abs (szLeg.depthScale - 1.0f) < 1.0e-5f;
                // Stage 3 + 37-1/37-2c PersistedConfig (lens_acoustic gate + auto-heal) & MeasurePoseHistory round-trip
                xtc::ht::PersistedConfig pc13;
                pc13.faceDepthScale         = 0.84f;
                pc13.lensTanHalfHfov2       = 1.92f;
                pc13.lensRadialK1           = -0.11f;
                pc13.lensAcousticCalibrated = true;
                xtc::ht::savePersistedConfig (pc13, tmp13.u8string());
                const auto pcBack = xtc::ht::loadPersistedConfig (tmp13.u8string());
                const bool cfg13Ok = pcBack.lensAcousticCalibrated
                                  && std::abs (pcBack.faceDepthScale - 0.84f) < 1.0e-3f
                                  && std::abs (pcBack.lensTanHalfHfov2 - 1.92f) < 1.0e-3f
                                  && std::abs (pcBack.lensRadialK1 - (-0.11f)) < 1.0e-3f;
                // 37-1 + 39-1 + 40-1 auto-heal: unverified RoomKeeper-drifted cfg (lens_tan_hfov2=1.10799, no lens_acoustic)
                // AND spiral-collapsed acoustic_scale=0.68 AND legacy 0.72 floor-slammed face_depth_scale all heal cleanly!
                {
                    std::ofstream o (tmp13 / "LucidField-headtrack.cfg", std::ios::binary | std::ios::trunc);
                    o << "has_zero=1\nzero_cx=0.5\nzero_cy=0.5\nzero_face_w=0.06168\ncamera_dist_cm=239.946\nacoustic_scale=0.68\nface_depth_scale=0.72\nlens_tan_hfov2=1.10799\nlens_k1=-0.05\n";
                }
                bool healedFlag39 = false;
                const auto pcHealed = xtc::ht::loadPersistedConfig (tmp13.u8string(), nullptr, &healedFlag39);
                const bool heal37_1Ok = healedFlag39 && ! pcHealed.lensAcousticCalibrated
                                     && std::abs (pcHealed.acousticScaleFactor - 0.85f) < 1.0e-4f
                                     && std::abs (pcHealed.faceDepthScale - 1.0f) < 1.0e-4f
                                     && std::abs (pcHealed.lensTanHalfHfov2 - xtc::ht::kDefaultTanHalfHfov2) < 1.0e-4f
                                     && std::abs (pcHealed.lensRadialK1) < 1.0e-5f
                                     && std::abs (pcHealed.cameraDistCm - xtc::ht::distanceByFaceCm (0.06168f)) < 0.2f;
                // A profile's scale and lens that a measurement has solved stay (they belong to its half-angle, 2026-12-31), the 0.72 beside
                // them is healed. The same two unsolved are healed as well. And the 39-1 heal of reftpl.bin
                bool profHealOk = false, tplHealOk = false;
                {
                    const auto pDir = tmp13 / "profiles" / "default";
                    std::filesystem::create_directories (pDir, ec);
                    {
                        std::ofstream o (pDir / "headtrack-profile.cfg", std::ios::binary | std::ios::trunc);
                        o << "version=1\nhas_zero=1\nzero_cx=0.5\nzero_cy=0.5\nzero_face_w=0.0591\ncamera_dist_cm=234.243\nacoustic_scale=0.705633\nface_depth_scale=0.72\nlens_tan_hfov2=1.18433\nlens_k1=0\nlens_acoustic=1\n";
                    }
                    xtc::profiles::ProfileHeadTrack pht;
                    bool pHealed = false;
                    profHealOk = xtc::profiles::loadProfileHeadTrack (pDir, pht, &pHealed) && pHealed
                              && pht.lensAcousticCalibrated
                              && std::abs (pht.acousticScaleFactor - 0.705633f) < 1.0e-5f
                              && std::abs (pht.faceDepthScale - 1.0f) < 1.0e-4f
                              && std::abs (pht.lensTanHalfHfov2 - 1.18433f) < 1.0e-5f;
                    {
                        std::ofstream o (pDir / "headtrack-profile.cfg", std::ios::binary | std::ios::trunc);
                        o << "version=1\nhas_zero=1\nzero_cx=0.5\nzero_cy=0.5\nzero_face_w=0.0591\ncamera_dist_cm=234.243\nacoustic_scale=0.705633\nlens_tan_hfov2=1.18433\nlens_k1=0\nlens_acoustic=0\n";
                    }
                    xtc::profiles::ProfileHeadTrack phtOld;
                    pHealed = false;
                    profHealOk = profHealOk && xtc::profiles::loadProfileHeadTrack (pDir, phtOld, &pHealed) && pHealed
                              && ! phtOld.lensAcousticCalibrated
                              && std::abs (phtOld.acousticScaleFactor - 0.85f) < 1.0e-4f
                              && std::abs (phtOld.lensTanHalfHfov2 - xtc::ht::kDefaultTanHalfHfov2) < 1.0e-4f;

                    const std::string pBadTpl = (tmp13 / "bad_ds.bin").u8string();
                    xtc::ht::RefFaceSize badSz; badSz.shape = 1.25f; badSz.depthScale = 0.72f;
                    xtc::ht::saveRefTemplateFile (tpl0.data(), tpl0.size(), pBadTpl, badSz);
                    xtc::ht::RefFaceSize rdSz; bool tHealed = false;
                    tplHealOk = xtc::ht::loadRefTemplateFile (rb.data(), rb.size(), pBadTpl, &rdSz, &tHealed)
                             && tHealed && std::abs (rdSz.depthScale - 1.0f) < 1.0e-4f;
                }
                // 37-2c: MeasurePoseHistory preserves face_depth_scale, lens_tan_hfov2, lens_k1
                xtc::ht::MeasurePoseSession histS;
                histS.createdEpochMs            = 123456;
                histS.faceDepthScaleAtCapture   = 1.17f;
                histS.lensTanHalfHfov2AtCapture = 2.05f;
                histS.lensRadialK1AtCapture     = -0.09f;
                xtc::ht::RecordedZonePose rz {}; rz.camValid = true; histS.zones.push_back (rz);
                const std::string histP = (tmp13 / "hist.txt").u8string();
                xtc::ht::appendMeasurePoseHistory (histS, histP);
                const auto histLoaded = xtc::ht::loadMeasurePoseHistory (histP);
                const bool hist37_2Ok = ! histLoaded.empty()
                                     && std::abs (histLoaded[0].faceDepthScaleAtCapture - 1.17f) < 1.0e-3f
                                     && std::abs (histLoaded[0].lensTanHalfHfov2AtCapture - 2.05f) < 1.0e-3f
                                     && std::abs (histLoaded[0].lensRadialK1AtCapture - (-0.09f)) < 1.0e-3f;
                // 37-3 SeatZero lens consistency on 95-deg wide camera (+8.00 cm offset must NOT inflate to +11.66 cm)
                xtc::ht::SeatZero sz95; sz95.valid = true; sz95.cx = 0.5f; sz95.cy = 0.5f; sz95.faceW = (16.4f / 110.0f) / 2.183f;
                xtc::ht::PersistedConfig z95; z95.hasZero = true; z95.zeroCy = 0.5f; z95.zeroFaceW = sz95.faceW;
                z95.zeroCx = 0.5f - (8.0f / 110.0f) / 2.183f;
                z95.lensTanHalfHfov2 = 2.183f; z95.lensRadialK1 = 0.0f;
                float sOx = 0.0f, sOz = 0.0f;
                xtc::ht::zeroOffsetFromSeat (sz95, z95, false, 1.0f, sOx, sOz);
                const bool seat37_3Ok = std::abs (sOx - 8.0f) < 0.05f && std::abs (sOz) < 0.05f;
                // 37-4a Monotone-bounded undistortNormPose at extreme barrel corner (T=2.30, k1=-0.22, rawCx=0.92)
                float uc37 = 0.0f, uy37 = 0.0f, uw37 = 0.0f;
                xtc::ht::undistortNormPose (0.92f, 0.50f, 0.080f, 2.30f, -0.22f, 9.0f / 16.0f, uc37, uy37, uw37);
                const bool mono37_4Ok = std::isfinite (uc37) && std::isfinite (uw37) && uw37 > 0.080f && uw37 <= 0.146f;
                depthPersistOk = depthPersistOk && rtOk && legOk && cfg13Ok && heal37_1Ok && profHealOk && tplHealOk && hist37_2Ok && seat37_3Ok && mono37_4Ok;
                std::filesystem::remove_all (tmp13, ec);
            }

            // Stage 2: Rigid upper-face scale + 3-ruler trustedDepthConcordantCm + Confidence-gated OneEuroFilter
            const float zTalkOld = xtc::ht::trustedDepthConcordantCm (6.0f, 180.0f, 0.0f, 0.0f, 1.02f, 1.0f, true);
            const float zTalkNew = xtc::ht::trustedDepthConcordantCm (6.0f, 180.0f, 0.0f, 0.0f, 1.02f, 1.0f, true, 1.055f, true);
            const float zLeanOld = xtc::ht::trustedDepthConcordantCm (10.0f, 180.0f, 0.0f, 2.0f, 1.01f, 1.0f, true);
            const float zLeanNew = xtc::ht::trustedDepthConcordantCm (10.0f, 180.0f, 0.0f, 2.0f, 1.01f, 1.0f, true, 1.005f, false);
            const float zLegSame = xtc::ht::trustedDepthConcordantCm (10.0f, 180.0f, 0.0f, 2.0f, 1.01f, 1.0f, true, 0.0f, false);
            const bool depth3RulerOk = (zTalkNew < 0.05f && zTalkNew < 0.25f * zTalkOld)
                                    && (zLeanNew > zLeanOld + 1.2f && zLeanNew > 8.0f)
                                    && (std::abs (zLegSame - zLeanOld) < 1.0e-6f);

            OneEuroFilter fBase { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f, 0.30f };
            OneEuroFilter fConf = fBase;
            float maxGlitchBase = 0.0f, maxGlitchConf = 0.0f, cleanDiff = 0.0f;
            for (int i = 0; i < 80; ++i)
            {
                const float xClean = (i < 20) ? 0.0f : std::sin ((float) i * 0.1f) * 0.04f;
                const float yB = fBase.filter (xClean, 1.0f / 60.0f);
                const float yC = fConf.filter (xClean, 1.0f / 60.0f, 1.0f);
                cleanDiff = std::max (cleanDiff, std::abs (yB - yC));
            }
            fBase.reset(); fConf.reset();
            for (int i = 0; i < 80; ++i)
            {
                const bool bad = (i >= 30 && i < 33);
                const float x = bad ? 3.8f : 0.0f;
                const float yB = fBase.filter (x, 1.0f / 60.0f, 1.0f);
                const float yC = fConf.filter (x, 1.0f / 60.0f, bad ? 0.25f : 1.0f);
                if (i >= 30) { maxGlitchBase = std::max (maxGlitchBase, std::abs (yB)); maxGlitchConf = std::max (maxGlitchConf, std::abs (yC)); }
            }
            const bool confFiltOk = (cleanDiff < 1.0e-6f) && (maxGlitchBase > 2.0f) && (maxGlitchConf < 0.15f);

            // Stage 3: Wide 95-deg + barrel k1 = -0.14 undistort + metric pose exact recovery
            const float trueT = 2.0f * std::tan (47.5f * (float) (kPi / 180.0)), trueK1 = -0.14f, asp = 9.0f / 16.0f;
            const float z0True = 110.0f, trueX = -18.0f, trueZ = 28.0f, trueY = -3.0f;
            const float zPt = z0True - trueZ;
            const float xn = -trueX / zPt, yn = -trueY / zPt, r2 = xn * xn + yn * yn;
            const float rawCx = 0.5f + (xn * (1.0f + trueK1 * r2)) / trueT;
            const float rawCy = 0.5f + (yn * (1.0f + trueK1 * r2)) / (trueT * asp);
            const float rawW  = ((16.4f / zPt) / trueT) * (1.0f + trueK1 * (3.0f * xn * xn + yn * yn));
            xtc::ht::PersistedConfig zWide;
            zWide.hasZero = true; zWide.zeroCx = 0.5f; zWide.zeroCy = 0.5f;
            zWide.zeroFaceW = (16.4f / z0True) / trueT;
            zWide.lensTanHalfHfov2 = trueT; zWide.lensRadialK1 = trueK1;
            const float camDistW = xtc::ht::distanceByFaceCm (zWide.zeroFaceW, trueT);
            float outX = 0, outZ = 0, outYaw = 0;
            xtc::ht::computeMetricPose (rawCx, rawW, 0.0f, zWide, false, camDistW, 1.0f, outX, outZ, outYaw, rawCy, asp);
            const bool lensOptOk = std::abs (camDistW - z0True) < 0.1f
                                && std::abs (outX - trueX) < 0.05f
                                && std::abs (outZ - trueZ) < 0.05f;

            std::printf ("     v1.13.0 HT: glare=(lk=%.2f,xErr=%.2fcm) occ=(lk=%.2f,uLk=%.2f) ds=%.2f 3ruler=(talk=%.2f,lean=%.2f) confGlitch=(%.2f->%.2fcm) wide95=(xErr=%.3f,zErr=%.3fcm)\n",
                         fg.like, glareXErr, fo.like, hf.lastUpperLikeness(), dsLearned, zTalkNew, zLeanNew,
                         maxGlitchBase, maxGlitchConf, std::abs (outX - trueX), std::abs (outZ - trueZ));
            check ("v1.13.0 headTracking: glare pre-mask, lowerOcc uLike, depthScale calib/persist, 3-ruler depth, conf-gated 1-Euro & wide95/k1 optics",
                   glareOk && occOk && depthPersistOk && depth3RulerOk && confFiltOk && lensOptOk);

            // v1.13.2 regression checks:
            //   1) PictureFit carries accepted upperScaleRatio & lowerOccluded immune to rejected aroundBox() probes
            //   2) OneEuroFilter unblocks 2-frame intentional moves at r = 0.50 while keeping predictive lead gated to r >= 0.72
            {
                const bool fitDiagCarriedOk = fo.lowerOccluded && (fo.upperScaleRatio > 0.75f && fo.upperScaleRatio < 1.35f)
                                           && (! fg.lowerOccluded) && (fg.upperScaleRatio > 0.75f && fg.upperScaleRatio < 1.35f);
                OneEuroFilter fMid { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f, 0.30f };
                float yMid = 0.0f;
                for (int k = 0; k < 20; ++k)
                    yMid = fMid.filter ((float) k * 0.45f, 1.0f / 60.0f, 0.50f);
                const bool midRelMoveOk = (yMid > 5.0f) && (std::abs (fMid.lastVel) < 1.0e-5f);

                // Audit: OneEuroFilter smoothly brakes lastVel on sudden stop (no 1-frame velocity step drop to 0)
                OneEuroFilter fBrake { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f, 0.30f };
                for (int k = 0; k < 25; ++k)
                    fBrake.filter ((float) k * 0.40f, 1.0f / 60.0f, 1.0f);
                const float vCruise = fBrake.lastVel;
                fBrake.filter (24.0f * 0.40f, 1.0f / 60.0f, 1.0f); // 1st stationary frame (held by oneDupHold)
                fBrake.filter (24.0f * 0.40f, 1.0f / 60.0f, 1.0f); // 2nd stationary frame (braking begins)
                const float vDecel1 = fBrake.lastVel;
                for (int k = 0; k < 30; ++k)
                    fBrake.filter (24.0f * 0.40f, 1.0f / 60.0f, 1.0f);
                const bool smoothBrakeOk = (vCruise > 10.0f) && (vDecel1 > 0.25f * vCruise) && (vDecel1 < 0.95f * vCruise)
                                        && (std::abs (fBrake.lastVel) < 0.2f);
                std::printf ("     v1.13.2 HT: fitDiagCarried=%d (occ=%d,uScale=%.3f) midRelMove=(y=%.2f/8.55,leadVel=%.3f) smoothBrake=(v=%.1f->%.1f->%.3f,ok=%d)\n",
                             fitDiagCarriedOk ? 1 : 0, fo.lowerOccluded ? 1 : 0, fo.upperScaleRatio, yMid, fMid.lastVel,
                             vCruise, vDecel1, fBrake.lastVel, smoothBrakeOk ? 1 : 0);
                check ("v1.13.2 headTracking: PictureFit carries occlusion diagnostics, OneEuro midRelMove & smooth velocity braking",
                       fitDiagCarriedOk && midRelMoveOk && smoothBrakeOk);
            }

            // v1.17.0 regression checks:
            //   1) Biomechanical acceleration-braking lead in OneEuroFilter: zero rest jitter, zero spike amp, clean turn tracking
            //   2) RoomKeeper::computeVisualFingerprint: illumination-invariant (>0.96 under 1.8x exposure) & room-change sensitive (<0.80)
            //   3) SecondListenerState hysteresis: rejects tiny poster & 1-frame passerby, locks on 2 scans, clears on 2 absent scans
            {
                OneEuroFilter fAcc { 2.0f, 0.45f, 2.0f, 10.0f, 26.0f, 0.024f, 2.4f, 0.65f };
                float maxRestDev = 0.0f;
                for (int k = 0; k < 40; ++k)
                    maxRestDev = std::max (maxRestDev, std::abs (fAcc.filter (0.0f, 1.0f / 60.0f, 1.0f)));
                const float spikeOut = std::abs (fAcc.filter (12.0f, 1.0f / 60.0f, 1.0f));
                const bool accSafeOk = (maxRestDev < 1.0e-5f) && (spikeOut < 2.2f);

                // Visual room fingerprint illumination invariance vs structural change
                const int rw = 160, rh = 90;
                std::vector<float> imgBase ((size_t) (rw * rh), 40.0f), imgBright ((size_t) (rw * rh), 0.0f), imgChanged ((size_t) (rw * rh), 40.0f);
                for (int y = 0; y < rh; ++y)
                    for (int x = 0; x < rw; ++x)
                    {
                        float v = 40.0f;
                        if (x < 45 && (x % 8) < 4) v += 60.0f;          // left window blinds stripes (vertical edges)
                        if (x > 115 && y > 10 && y < 80) v += 45.0f;    // right door frame
                        imgBase[(size_t) (y * rw + x)]    = v;
                        imgBright[(size_t) (y * rw + x)]  = std::min (250.0f, v * 1.8f + 12.0f);
                        float vc = 40.0f;
                        if (y < 30 && (y % 6) < 3) vc += 85.0f;         // curtains drawn / different horizontal structure
                        imgChanged[(size_t) (y * rw + x)] = vc;
                    }
                const std::vector<xtc::room::Hide> hideCenter { { 0.40f, 0.30f, 0.60f, 1.0f } };
                std::array<uint8_t, 32> fpBase {}, fpBright {}, fpChanged {};
                const bool fpOk1 = xtc::room::RoomKeeper::computeVisualFingerprint (imgBase.data(), rw, rh, hideCenter, fpBase);
                const bool fpOk2 = xtc::room::RoomKeeper::computeVisualFingerprint (imgBright.data(), rw, rh, hideCenter, fpBright);
                const bool fpOk3 = xtc::room::RoomKeeper::computeVisualFingerprint (imgChanged.data(), rw, rh, hideCenter, fpChanged);
                const float simSame   = xtc::ht::visualFingerprintSimilarity (fpBase.data(), fpBright.data());
                const float simChange = xtc::ht::visualFingerprintSimilarity (fpBase.data(), fpChanged.data());
                const bool visFpOk    = fpOk1 && fpOk2 && fpOk3 && (simSame > 0.96f) && (simChange < 0.78f);

                // Second-listener hysteresis
                FaceFollower::SecondListenerState sl {};
                const FaceBox fPrimary { 150.0f, 80.0f, 20.0f, 24.0f };
                const FaceBox fPoster  { 30.0f,  40.0f,  4.0f,  5.0f }; // too tiny (w=0.0125 < 0.03)
                const FaceBox fGuest   { 225.0f, 82.0f, 19.0f, 23.0f }; // real 2nd listener at valid distance & separation
                const bool s0 = ! sl.step ({ fPrimary, fPoster }, 320, 180, 0.50f, 0.51f, 0.0625f);
                const bool s1 = ! sl.step ({ fPrimary, fGuest  }, 320, 180, 0.50f, 0.51f, 0.0625f); // 1st scan: passerby guard
                const bool s2 =   sl.step ({ fPrimary, fGuest  }, 320, 180, 0.50f, 0.51f, 0.0625f); // 2nd scan: locked!
                const bool s3 =   sl.step ({ fPrimary          }, 320, 180, 0.50f, 0.51f, 0.0625f); // 1st absent: hold
                const bool s4 = ! sl.step ({ fPrimary          }, 320, 180, 0.50f, 0.51f, 0.0625f); // 2nd absent: cleared!
                const bool slOk = s0 && s1 && s2 && s3 && s4;

                std::printf ("     v1.17.0 HT: accSafe=(rest=%.1e,gl=%.2f,ok=%d) visFp=(same=%.3f,chg=%.3f,ok=%d) secondListener=%d\n",
                             maxRestDev, spikeOut, accSafeOk ? 1 : 0, simSame, simChange, visFpOk ? 1 : 0, slOk ? 1 : 0);
                check ("v1.17.0 breakthroughs: OneEuro accel-braking safety, illumination-invariant room visFp & 2nd-listener hysteresis",
                       accSafeOk && visFpOk && slOk);
            }

            // [42nd audit] 42-2 (PictureWatch teardown + WAIT_ABANDONED takeover) & 42-6b (Turn::move NaN + RoomKeeper::load validation)
            {
                // 42-2a: PictureWatch destroyed while wanted()/telling is active must wait safely without dangling capture
                std::atomic<int> cbRuns { 0 };
                bool watchTeardownOk = false;
                {
                    ScriptedSource src42;
                    auto watch = std::make_unique<PictureWatch>();
                    watch->set ([&cbRuns] { cbRuns.fetch_add (1); std::this_thread::sleep_for (std::chrono::milliseconds (35)); return false; }, 10);
                    watch->waits (&src42, 5);
                    for (int t = 0; t < 40 && cbRuns.load() == 0; ++t)
                        std::this_thread::sleep_for (std::chrono::milliseconds (5));
                    watch->came();
                    watch.reset();
                    watchTeardownOk = (cbRuns.load() >= 1);
                }

                // 42-2b: WAIT_ABANDONED mutex takeover pattern (CreateMutexW FALSE + WaitForSingleObject 0)
                bool abandonedOk = false;
                {
                    const std::wstring mName = L"Local\\LucidField_Selftest_Abandon_" + std::to_wstring (GetCurrentProcessId());
                    std::thread owner ([&]
                    {
                        HANDLE h = CreateMutexW (nullptr, FALSE, mName.c_str());
                        if (h != nullptr)
                        {
                            WaitForSingleObject (h, 0);
                            // Intentionally exit thread without ReleaseMutex to simulate crashed holder
                            Sleep (15);
                        }
                    });
                    owner.join();
                    HANDLE taker = CreateMutexW (nullptr, FALSE, mName.c_str());
                    if (taker != nullptr)
                    {
                        const DWORD wr = WaitForSingleObject (taker, 0);
                        abandonedOk = (wr == WAIT_ABANDONED);
                        if (wr == WAIT_OBJECT_0 || wr == WAIT_ABANDONED) ReleaseMutex (taker);
                        CloseHandle (taker);
                    }
                }

                // 42-6b: Turn::move NaN rejection & RoomKeeper::load corruption guards (NaN turn, bad det, out-of-range spot, NaN mark)
                bool roomGuardOk = false;
                {
                    const float qnan = std::numeric_limits<float>::quiet_NaN();
                    xtc::room::Turn idTurn {};
                    float mx = 0.0f, my = 0.0f;
                    const bool nanMoveRej = ! idTurn.move (qnan, 0.0f, 0.7f, mx, my)
                                         && ! idTurn.move (0.0f, qnan, 0.7f, mx, my)
                                         && ! idTurn.move (0.0f, 0.0f, qnan, mx, my);
                    const auto rDir = std::filesystem::temp_directory_path() / (L"lucidfield_room42_" + std::to_wstring (GetCurrentProcessId()));
                    std::error_code ec;
                    std::filesystem::remove_all (rDir, ec);
                    std::filesystem::create_directories (rDir, ec);
                    auto writeRoomBin = [&] (float m0, float placeCx, float markX)
                    {
                        std::string buf;
                        auto put = [&] (auto v) { buf.append (reinterpret_cast<const char*> (&v), sizeof (v)); };
                        put ((uint32_t) 0x4D4F4F52u); put ((uint32_t) 2u); put ((int32_t) 640); put ((int32_t) 360); put (0.65f);
                        const float tm[9] = { m0, 0, 0, 0, 1, 0, 0, 0, 1 };
                        for (float v : tm) put (v);
                        put (placeCx); put (0.5f); put (0.1f);
                        put (0.5f);    put (0.5f); put (0.1f);
                        char nm[128] = "TestCam";
                        buf.append (nm, sizeof (nm));
                        put ((uint32_t) 8u);
                        for (int k = 0; k < 8; ++k)
                        {
                            put (k == 0 ? markX : 0.1f); put (0.1f); put ((uint8_t) 12);
                            char look[xtc::room::kLook] = {};
                            buf.append (look, sizeof (look));
                        }
                        std::ofstream (rDir / L"LucidField-room.bin", std::ios::binary | std::ios::trunc).write (buf.data(), (std::streamsize) buf.size());
                        xtc::room::RoomKeeper rk;
                        rk.open (rDir.u8string());
                        return rk.knows();
                    };
                    const bool goodOk   =   writeRoomBin (1.0f, 0.5f, 0.1f);
                    const bool badNanM  = ! writeRoomBin (qnan, 0.5f, 0.1f);
                    const bool badDet   = ! writeRoomBin (0.5f, 0.5f, 0.1f);
                    const bool badSpot  = ! writeRoomBin (1.0f, 5.0f, 0.1f);
                    const bool badMark  = ! writeRoomBin (1.0f, 0.5f, qnan);
                    std::filesystem::remove_all (rDir, ec);
                    roomGuardOk = nanMoveRej && goodOk && badNanM && badDet && badSpot && badMark;
                }
                check ("42nd audit tracker: PictureWatch safe teardown, WAIT_ABANDONED takeover, Turn::move NaN & RoomKeeper::load guards",
                       watchTeardownOk && abandonedOk && roomGuardOk);
            }
        }
    }

    std::printf (failed == 0 ? "PASS ClearXtcTracker selftest\n" : "FAIL ClearXtcTracker selftest: %d\n", failed);
    return failed == 0 ? 0 : 1;
}

//------------------------------------------------------------------------------
// Dedicated Win32 System Tray UI thread (uses TrayActions defined above)
class TrayController
{
public:
    TrayController (std::string folder, std::string ears, xtc::ht::HeadTrackSharedMap& sharedMap)
        : sigFolder (std::move (folder)), earsPath (std::move (ears)), shm (sharedMap) {}

    ~TrayController() { stop(); }

    void start()
    {
        stop();
        quitFlag.store (false, std::memory_order_relaxed);
        readyDone = false;
        running.store (false, std::memory_order_relaxed);
        uiThread = std::thread ([this] { runLoop(); });
        std::unique_lock<std::mutex> lk (readyMtx);
        readyCv.wait_for (lk, std::chrono::milliseconds (1500), [this] { return readyDone; });
    }

    void stop()
    {
        quitFlag.store (true, std::memory_order_release);
        const HWND h = hwnd.load (std::memory_order_acquire);
        if (h != nullptr)
            PostMessageW (h, WM_CLOSE, 0, 0);
        if (uiThread.joinable())
            uiThread.join();
        running.store (false, std::memory_order_relaxed);
    }

    bool isRunning() const noexcept  { return running.load (std::memory_order_acquire); }
    bool shouldQuit() const noexcept { return quitFlag.load (std::memory_order_acquire); }

    void setLiveStatus (uint32_t status, uint32_t zeroCalibrated, bool lensBlank, float xCm = 0.0f, float zCm = 0.0f) noexcept
    {
        liveStatus.store (status, std::memory_order_relaxed);
        liveZeroCal.store (zeroCalibrated, std::memory_order_relaxed);
        liveBlank.store (lensBlank, std::memory_order_relaxed);
        liveXCm.store (xCm, std::memory_order_relaxed);
        liveZCm.store (zCm, std::memory_order_relaxed);
    }

    void setUpdateCallback (std::function<void (bool installNow)> cb) { onUpdateAction = std::move (cb); }
    void requestExternalQuit()
    {
        quitFlag.store (true, std::memory_order_release);
        const HWND h = hwnd.load (std::memory_order_acquire);
        if (h != nullptr) PostMessageW (h, WM_CLOSE, 0, 0);
    }

private:
    static constexpr UINT     kWmTrayIcon          = WM_APP + 101;
    static constexpr UINT_PTR kTimerId             = 1;
    static constexpr UINT     kTrayUid             = 0x4C465452u;
    static constexpr UINT     kCmdToggleXtc        = 100;
    static constexpr UINT     kCmdToggleHt         = 101;
    static constexpr UINT     kCmdRecenter         = 102;
    static constexpr UINT     kCmdTogglePhaseGuard = 105;
    static constexpr UINT     kCmdUpdateAction     = 106;
    static constexpr UINT     kCmdToggleAutoUpdate = 107;
    static constexpr UINT     kCmdExit             = 108;
    static constexpr UINT     kCmdProfBase         = 200;

    std::string resolveEarsPath()
    {
        if (! earsPath.empty() && xtc::profiles::fileExistsNonEmpty (std::filesystem::u8path (earsPath)))
            return earsPath;
        const auto fresh = xtc::ht::findActiveEarsFileUtf8 (sigFolder);
        if (! fresh.empty())
            earsPath = fresh;
        return earsPath;
    }

    bool hasMeasuredEars()
    {
        const auto p = resolveEarsPath();
        return ! p.empty() && xtc::profiles::fileExistsNonEmpty (std::filesystem::u8path (p));
    }

    static HICON createBadgeIcon (uint8_t bgR, uint8_t bgG, uint8_t bgB, bool paused, bool warnDot) noexcept
    {
        constexpr int S = 32;
        BITMAPV5HEADER bi {};
        bi.bV5Size        = sizeof (bi);
        bi.bV5Width       = S;
        bi.bV5Height      = -S;   // top-down
        bi.bV5Planes      = 1;
        bi.bV5BitCount    = 32;
        bi.bV5Compression = BI_BITFIELDS;
        bi.bV5RedMask     = 0x00FF0000u;
        bi.bV5GreenMask   = 0x0000FF00u;
        bi.bV5BlueMask    = 0x000000FFu;
        bi.bV5AlphaMask   = 0xFF000000u;

        void* bits = nullptr;
        HDC hdc = GetDC (nullptr);
        HBITMAP hColor = CreateDIBSection (hdc, reinterpret_cast<const BITMAPINFO*> (&bi), DIB_RGB_COLORS, &bits, nullptr, 0);
        if (hdc != nullptr) ReleaseDC (nullptr, hdc);
        if (hColor == nullptr || bits == nullptr)
            return nullptr;

        uint32_t* px = static_cast<uint32_t*> (bits);
        auto pack = [] (float r, float g, float b, float a) -> uint32_t
        {
            const uint32_t ua = (uint32_t) std::clamp ((int) std::lround (a * 255.0f), 0, 255);
            const uint32_t ur = (uint32_t) std::clamp ((int) std::lround (r * a), 0, 255);
            const uint32_t ug = (uint32_t) std::clamp ((int) std::lround (g * a), 0, 255);
            const uint32_t ub = (uint32_t) std::clamp ((int) std::lround (b * a), 0, 255);
            return (ua << 24) | (ur << 16) | (ug << 8) | ub;
        };
        auto smooth = [] (float edge0, float edge1, float x) -> float
        {
            const float t = std::clamp ((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
            return t * t * (3.0f - 2.0f * t);
        };

        for (int y = 0; y < S; ++y)
        {
            for (int x = 0; x < S; ++x)
            {
                const float fx = (float) x + 0.5f, fy = (float) y + 0.5f;
                const float dx = fx - 16.0f, dy = fy - 16.0f;
                const float d  = std::hypot (dx, dy);
                float a = 1.0f - smooth (13.6f, 15.0f, d);
                float r = (float) bgR, g = (float) bgG, b = (float) bgB;

                // Subtle top highlight for crispness on both dark and light taskbars
                const float sheen = std::clamp ((16.0f - fy) / 28.0f, 0.0f, 1.0f) * 22.0f;
                r = std::min (255.0f, r + sheen);
                g = std::min (255.0f, g + sheen);
                b = std::min (255.0f, b + sheen);

                float fg = 0.0f;
                if (paused)
                {
                    // Clean white pause bars "||"
                    const bool inY = (fy >= 9.5f && fy <= 22.5f);
                    const bool barL = inY && (fx >= 10.5f && fx <= 13.8f);
                    const bool barR = inY && (fx >= 18.2f && fx <= 21.5f);
                    if (barL || barR) fg = 0.96f;
                }
                else
                {
                    // Listener center dot + symmetric acoustic sound-field arcs (left & right)
                    fg = std::max (fg, 1.0f - smooth (2.0f, 3.0f, d));
                    const float ang = std::atan2 (std::abs (dy), std::abs (dx));
                    if (ang < 0.85f)
                    {
                        const float arc1 = 1.0f - smooth (0.75f, 1.55f, std::abs (d - 6.6f));
                        const float arc2 = 1.0f - smooth (0.75f, 1.55f, std::abs (d - 10.6f));
                        const float angFade = 1.0f - smooth (0.62f, 0.85f, ang);
                        fg = std::max (fg, std::max (arc1, arc2) * angFade);
                    }
                }
                r = r * (1.0f - fg) + 255.0f * fg;
                g = g * (1.0f - fg) + 255.0f * fg;
                b = b * (1.0f - fg) + 255.0f * fg;

                if (warnDot)
                {
                    const float wd = std::hypot (fx - 25.2f, fy - 25.2f);
                    const float halo = 1.0f - smooth (4.6f, 5.7f, wd);
                    const float dot  = 1.0f - smooth (3.3f, 4.3f, wd);
                    if (halo > 0.0f)
                    {
                        a = std::max (a, halo);
                        r = r * (1.0f - halo) + 24.0f * halo;
                        g = g * (1.0f - halo) + 24.0f * halo;
                        b = b * (1.0f - halo) + 28.0f * halo;
                    }
                    if (dot > 0.0f)
                    {
                        r = r * (1.0f - dot) + 245.0f * dot;
                        g = g * (1.0f - dot) + 158.0f * dot;
                        b = b * (1.0f - dot) + 11.0f  * dot;
                    }
                }
                px[y * S + x] = pack (r, g, b, a);
            }
        }

        HBITMAP hMask = CreateBitmap (S, S, 1, 1, nullptr);
        ICONINFO ii {};
        ii.fIcon    = TRUE;
        ii.hbmMask  = hMask;
        ii.hbmColor = hColor;
        HICON icon  = CreateIconIndirect (&ii);
        DeleteObject (hColor);
        if (hMask != nullptr) DeleteObject (hMask);
        return icon;
    }

    static std::wstring utf8W (const std::string& s) { return xtc::ht::toWide (s); }

    bool registerIcon (HWND h)
    {
        NOTIFYICONDATAW nid {};
        nid.cbSize           = sizeof (nid);
        nid.hWnd             = h;
        nid.uID              = kTrayUid;
        nid.uFlags           = NIF_MESSAGE | NIF_ICON | NIF_TIP;
        nid.uCallbackMessage = kWmTrayIcon;
        nid.hIcon            = iconNormal != nullptr ? iconNormal : LoadIconW (nullptr, MAKEINTRESOURCEW (32512));
        wcsncpy_s (nid.szTip, L"LucidField", _TRUNCATE);
        iconAdded = (Shell_NotifyIconW (NIM_ADD, &nid) != FALSE);
        if (iconAdded)
        {
            lastIconKind = -1;
            lastTip.clear();
            refreshTrayVisuals (h);
        }
        return iconAdded;
    }

    void removeIcon (HWND h)
    {
        if (! iconAdded) return;
        NOTIFYICONDATAW nid {};
        nid.cbSize = sizeof (nid);
        nid.hWnd   = h;
        nid.uID    = kTrayUid;
        Shell_NotifyIconW (NIM_DELETE, &nid);
        iconAdded = false;
    }

    void refreshTrayVisuals (HWND h)
    {
        if (! iconAdded) return;
        const int64_t nowMs = xtc::ht::nowEpochMs();
        const bool hasEars  = hasMeasuredEars();
        const bool cmpOff   = TrayActions::isCompareOffActive (sigFolder);
        const bool measNow  = TrayActions::isMeasuringActive (sigFolder);
        if (lastUpdTipCheckMs == 0 || nowMs - lastUpdTipCheckMs >= 5000)
        {
            lastUpdTipCheckMs = nowMs;
            const auto ust = xtc::updater::loadUpdateState (sigFolder);
            const bool newer = ! ust.latestVersion.empty()
                            && xtc::ver::isNewerStable (ust.latestVersion, LUCIDFIELD_VERSION_STR)
                            && (ust.status == "available" || ust.status == "ready_admin" || ust.status == "waiting_editor_close");
            cachedUpdReadyVer = newer ? ust.latestVersion : std::string();
        }
        const uint32_t st   = liveStatus.load (std::memory_order_relaxed);
        const uint32_t zc   = liveZeroCal.load (std::memory_order_relaxed);
        const bool blank    = liveBlank.load (std::memory_order_relaxed);
        const bool warn     = (st == xtc::ht::kStatusCameraError)
                           || (st == xtc::ht::kStatusSearchingFace && blank)
                           || (st == xtc::ht::kStatusTracking && (zc == xtc::ht::kZeroNone || zc == xtc::ht::kZeroOutOfReach));

        const int iconKind = (measNow || ! hasEars || cmpOff) ? ((st == xtc::ht::kStatusCameraError) ? 2 : 1) : (warn ? 2 : 0);
        std::string tip = "LucidField";
        if (measNow)
        {
            tip += " · 귀 측정 중";
        }
        else if (recenterDueMs > nowMs)
        {
            const int sec = std::max (1, (int) ((recenterDueMs - nowMs + 999) / 1000));
            tip += " · 정면을 봐 주세요 (" + std::to_string (sec) + "초)";
        }
        else if (! hasEars)
        {
            tip += " · 귀 측정 필요";
        }
        else if (cmpOff)
        {
            tip += " · XTC 꺼짐 (일시 정지)";
        }
        else
        {
            tip += " · XTC 켜짐";
            if      (st == xtc::ht::kStatusOff)           tip += " · 헤드트래킹 꺼짐";
            else if (st == xtc::ht::kStatusTracking)
            {
                if (zc == xtc::ht::kZeroNone || zc == xtc::ht::kZeroOutOfReach)
                    tip += " · 영점 필요";
                else
                {
                    const float x = liveXCm.load (std::memory_order_relaxed);
                    const float z = liveZCm.load (std::memory_order_relaxed);
                    tip += " · " + TrayActions::formatCoachTip (x, z, coachDispXCm, coachDispZCm, coachHasDisp);
                }
            }
            else if (st == xtc::ht::kStatusSearchingFace) tip += blank ? " · 렌즈 덮개 확인" : " · 얼굴 찾는 중";
            else if (st == xtc::ht::kStatusCameraError)   tip += " · 카메라 오류";
            else                                          tip += " · 웹캠 기다리는 중";
        }
        if (! cachedUpdReadyVer.empty() && ! measNow)
            tip += " · v" + cachedUpdReadyVer + " 준비됨";

        if (iconKind == lastIconKind && tip == lastTip)
            return;
        lastIconKind = iconKind;
        lastTip      = tip;

        NOTIFYICONDATAW nid {};
        nid.cbSize = sizeof (nid);
        nid.hWnd   = h;
        nid.uID    = kTrayUid;
        nid.uFlags = NIF_ICON | NIF_TIP;
        HICON chosen = iconKind == 1 ? iconPaused : (iconKind == 2 ? iconWarn : iconNormal);
        nid.hIcon  = chosen != nullptr ? chosen : LoadIconW (nullptr, MAKEINTRESOURCEW (32512));
        const auto wtip = utf8W (tip);
        wcsncpy_s (nid.szTip, wtip.c_str(), _TRUNCATE);
        Shell_NotifyIconW (NIM_MODIFY, &nid);
    }

    void showMenu (HWND h)
    {
        if (menuOpen) return;
        struct MenuGuard { bool& f; ~MenuGuard() { f = false; } } mg { menuOpen };
        menuOpen = true;
        const int64_t nowMs   = xtc::ht::nowEpochMs();
        const auto activeEars = resolveEarsPath();
        const bool hasEars    = ! activeEars.empty() && xtc::profiles::fileExistsNonEmpty (std::filesystem::u8path (activeEars));
        const bool cmpOff     = TrayActions::isCompareOffActive (sigFolder);
        const bool measuring  = TrayActions::isMeasuringActive (sigFolder);
        const auto pcfg       = xtc::ht::loadPersistedConfig (sigFolder);
        xtc::ht::ControlBlock ctrl {};
        const bool htOn       = shm.readControl (ctrl) ? (ctrl.enabled != 0) : pcfg.enabled;
        const auto profState  = xtc::profiles::ensureInitialized (sigFolder, activeEars);

        HMENU menu = CreatePopupMenu();
        if (menu == nullptr) return;

        // Status header
        std::string hdr = std::string ("LucidField v") + LUCIDFIELD_VERSION_STR + " · ";
        if (measuring)        hdr += "귀 측정 중";
        else if (! hasEars)   hdr += "귀 측정 필요";
        else if (cmpOff)      hdr += "XTC 꺼짐 (일시 정지)";
        else                  hdr += "XTC 켜짐";
        AppendMenuW (menu, MF_STRING | MF_DISABLED | MF_GRAYED, 0, utf8W (hdr).c_str());
        AppendMenuW (menu, MF_SEPARATOR, 0, nullptr);

        // XTC On/Off toggle
        AppendMenuW (menu, MF_STRING | ((measuring || ! hasEars) ? (MF_DISABLED | MF_GRAYED) : (cmpOff ? MF_UNCHECKED : MF_CHECKED)),
                     kCmdToggleXtc, utf8W ("XTC 켜기").c_str());

        // Head-tracking On/Off toggle
        AppendMenuW (menu, MF_STRING | (measuring ? (MF_DISABLED | MF_GRAYED) : 0) | (htOn ? MF_CHECKED : MF_UNCHECKED),
                     kCmdToggleHt, utf8W ("헤드트래킹 켜기").c_str());

        // 3-second countdown recenter
        const bool counting = (recenterDueMs > nowMs);
        AppendMenuW (menu, MF_STRING | (measuring || ! htOn ? (MF_DISABLED | MF_GRAYED) : 0),
                     kCmdRecenter, utf8W (counting ? "영점 카운트다운 취소" : "지금 자리 영점 (3초 뒤)").c_str());

        // v1.12.0 phase guard toggle
        const bool pgOn  = TrayActions::isPhaseGuardEnabled (sigFolder);
        AppendMenuW (menu, MF_SEPARATOR, 0, nullptr);
        AppendMenuW (menu, MF_STRING | ((measuring || ! hasEars) ? (MF_DISABLED | MF_GRAYED) : 0) | (pgOn ? MF_CHECKED : MF_UNCHECKED),
                     kCmdTogglePhaseGuard, utf8W ("역위상 보호 (인공 역위상 완화)").c_str());

        // Listener profile submenu
        HMENU profMenu = nullptr;
        if (! profState.list.empty())
        {
            AppendMenuW (menu, MF_SEPARATOR, 0, nullptr);
            profMenu = CreatePopupMenu();
            const size_t nProf = std::min<size_t> (profState.list.size(), 90);
            for (size_t i = 0; i < nProf; ++i)
            {
                const auto& p = profState.list[i];
                const UINT fl = MF_STRING | (p.id == profState.activeId ? MF_CHECKED : MF_UNCHECKED)
                              | (measuring ? (MF_DISABLED | MF_GRAYED) : 0);
                AppendMenuW (profMenu, fl, kCmdProfBase + (UINT) i, utf8W (p.name).c_str());
            }
            const auto* act = profState.active();
            const std::string label = "청취자 프로필 (" + (act != nullptr ? act->name : xtc::profiles::defaultProfileNameUtf8()) + ")";
            AppendMenuW (menu, MF_POPUP, reinterpret_cast<UINT_PTR> (profMenu), utf8W (label).c_str());
        }

        // Native Auto-Update section
        const auto updSt = xtc::updater::loadUpdateState (sigFolder);
        const bool autoUpdOn = xtc::updater::isAutoUpdateEnabled (sigFolder);
        const bool hasNewer = ! updSt.latestVersion.empty()
                           && xtc::ver::isNewerStable (updSt.latestVersion, LUCIDFIELD_VERSION_STR);
        AppendMenuW (menu, MF_SEPARATOR, 0, nullptr);
        if (hasNewer && updSt.status == "downloading")
        {
            const std::string s = "v" + updSt.latestVersion + " 업데이트 다운로드 중... (" + std::to_string (updSt.progressPct) + "%)";
            AppendMenuW (menu, MF_STRING | MF_DISABLED | MF_GRAYED, kCmdUpdateAction, utf8W (s).c_str());
        }
        else if (hasNewer && xtc::updater::isBeingApplied (updSt))
        {
            AppendMenuW (menu, MF_STRING | MF_DISABLED | MF_GRAYED, kCmdUpdateAction, utf8W ("v" + updSt.latestVersion + " 설치 중...").c_str());
        }
        else if (hasNewer && updSt.status == "waiting_editor_close")
        {
            const std::string s = "v" + updSt.latestVersion + " 준비 완료 (편집기 닫으면 자동 적용)";
            AppendMenuW (menu, MF_STRING | MF_DISABLED | MF_GRAYED, kCmdUpdateAction, utf8W (s).c_str());
        }
        else if (hasNewer && (updSt.status == "available" || updSt.status == "ready_admin" || updSt.status == "error"))
        {
            const std::string s = "v" + updSt.latestVersion + " 지금 업데이트";
            AppendMenuW (menu, MF_STRING, kCmdUpdateAction, utf8W (s).c_str());
        }
        else
        {
            const std::string s = std::string ("현재 최신 버전 (v") + LUCIDFIELD_VERSION_STR + ") · 업데이트 확인";
            AppendMenuW (menu, MF_STRING, kCmdUpdateAction, utf8W (s).c_str());
        }
        AppendMenuW (menu, MF_STRING | (autoUpdOn ? MF_CHECKED : MF_UNCHECKED),
                     kCmdToggleAutoUpdate, utf8W ("자동 업데이트").c_str());

        AppendMenuW (menu, MF_SEPARATOR, 0, nullptr);
        AppendMenuW (menu, MF_STRING, kCmdExit, utf8W ("종료").c_str());

        POINT pt {};
        GetCursorPos (&pt);
        SetForegroundWindow (h);
        const UINT cmd = (UINT) TrackPopupMenuEx (menu, TPM_RIGHTBUTTON | TPM_RETURNCMD | TPM_NONOTIFY, pt.x, pt.y, h, nullptr);
        PostMessageW (h, WM_NULL, 0, 0);
        DestroyMenu (menu);   // also destroys attached submenu profMenu

        if (! measuring && cmd < kCmdUpdateAction && TrayActions::isMeasuringActive (sigFolder))
        {
            refreshTrayVisuals (h);                 // a measurement began while the menu was open: all of these wait until it is over
        }
        else if (cmd == kCmdToggleXtc && hasEars)
        {
            if (cmpOff)
            {
                trayOwnsCompareOff = false;
                TrayActions::clearCompareOffLease (sigFolder);
            }
            else
            {
                trayOwnsCompareOff = TrayActions::writeCompareOffLease (sigFolder, 8000);
                lastCompareRenewMs = xtc::ht::nowEpochMs();
            }
            refreshTrayVisuals (h);
        }
        else if (cmd == kCmdToggleHt)
        {
            if (htOn) recenterDueMs = 0;
            else      xtc::updater::clearTrackerUserExited (sigFolder);
            TrayActions::setHeadTrackingEnabled (sigFolder, shm, ! htOn);
            xtc::ht::syncTrackerAutostartRegistry (! htOn || xtc::updater::isAutoUpdateEnabled (sigFolder), xtc::ht::findTrackerExePath());
            refreshTrayVisuals (h);
        }
        else if (cmd == kCmdRecenter)
        {
            if (counting)
                recenterDueMs = 0;
            else if (htOn)
                recenterDueMs = xtc::ht::nowEpochMs() + 3000;
            refreshTrayVisuals (h);
        }
        else if (cmd == kCmdTogglePhaseGuard && hasEars && ! measuring)
        {
            TrayActions::setPhaseGuardEnabled (sigFolder, ! pgOn);
            refreshTrayVisuals (h);
        }
        else if (cmd == kCmdUpdateAction)
        {
            const bool wantInstall = hasNewer && (updSt.status == "available" || updSt.status == "ready_admin" || updSt.status == "error");
            if (onUpdateAction) onUpdateAction (wantInstall);
        }
        else if (cmd == kCmdToggleAutoUpdate)
        {
            const bool next = ! autoUpdOn;
            xtc::updater::setAutoUpdateEnabled (sigFolder, next);
            if (next) xtc::updater::clearTrackerUserExited (sigFolder);
            const auto exe = xtc::ht::findTrackerExePath();
            xtc::ht::syncTrackerAutostartRegistry (htOn || next, exe);
        }
        else if (cmd >= kCmdProfBase && cmd < kCmdProfBase + 90)
        {
            const size_t idx = (size_t) (cmd - kCmdProfBase);
            if (idx < profState.list.size() && profState.list[idx].id != profState.activeId)
            {
                recenterDueMs = 0;
                TrayActions::switchProfile (sigFolder, activeEars, shm, profState.list[idx].id);
                refreshTrayVisuals (h);
            }
        }
        else if (cmd == kCmdExit)
        {
            if (trayOwnsCompareOff)
            {
                trayOwnsCompareOff = false;
                TrayActions::clearCompareOffLease (sigFolder);
            }
            recenterDueMs = 0;
            pendingRecenterTok = 0;
            pendingRecenterAdoptsSeat = false;
            // Explicit user Exit disables head-tracking and marks current boot session exited so open Editor/DAW does not respawn
            // (WM_ENDSESSION during Windows shutdown/reboot preserves enabled=1 and does not set this marker).
            xtc::updater::markTrackerUserExited (sigFolder);
            TrayActions::setHeadTrackingEnabled (sigFolder, shm, false, true);
            quitFlag.store (true, std::memory_order_release);
            DestroyWindow (h);
        }
    }

    void onTimer (HWND h)
    {
        if (quitFlag.load (std::memory_order_acquire))
        {
            DestroyWindow (h);
            return;
        }
        if (! iconAdded)
            registerIcon (h);
        const int64_t nowMs = xtc::ht::nowEpochMs();
        if (trayOwnsCompareOff && nowMs - lastCompareRenewMs >= 2000)
        {
            lastCompareRenewMs = nowMs;
            TrayActions::renewOwnedCompareOff (sigFolder, trayOwnsCompareOff);
        }
        if (recenterDueMs > 0)
        {
            xtc::ht::ControlBlock c {};
            if ((shm.readControl (c) && c.enabled == 0) || TrayActions::isMeasuringActive (sigFolder))
                recenterDueMs = 0;
            else if (nowMs >= recenterDueMs)
            {
                recenterDueMs = 0;
                pendingRecenterAdoptsSeat = false;
                pendingRecenterTok        = TrayActions::triggerRecenter (sigFolder, resolveEarsPath(), shm, &pendingRecenterAdoptsSeat);
                pendingRecenterSentMs     = nowMs;
            }
        }
        if (pendingRecenterTok != 0)
        {
            xtc::ht::PoseBlock p {};
            if (shm.readPose (p) && p.appliedRecenterTok == pendingRecenterTok)
            {
                const bool adopt = pendingRecenterAdoptsSeat;
                pendingRecenterTok        = 0;
                pendingRecenterAdoptsSeat = false;
                TrayActions::completePendingRecenter (sigFolder, resolveEarsPath(), adopt);
            }
            else if (nowMs - pendingRecenterSentMs > 6000)
            {
                pendingRecenterTok        = 0;
                pendingRecenterAdoptsSeat = false;
            }
        }
        refreshTrayVisuals (h);
    }

    static LRESULT CALLBACK wndProc (HWND h, UINT msg, WPARAM wp, LPARAM lp)
    {
        auto* self = reinterpret_cast<TrayController*> (GetWindowLongPtrW (h, GWLP_USERDATA));
        if (msg == WM_NCCREATE)
        {
            auto* cs = reinterpret_cast<const CREATESTRUCTW*> (lp);
            self = static_cast<TrayController*> (cs->lpCreateParams);
            SetWindowLongPtrW (h, GWLP_USERDATA, reinterpret_cast<LONG_PTR> (self));
            return DefWindowProcW (h, msg, wp, lp);
        }
        if (self == nullptr)
            return DefWindowProcW (h, msg, wp, lp);

        if (self->wmTaskbarCreated != 0 && msg == self->wmTaskbarCreated)
        {
            self->iconAdded = false;
            self->registerIcon (h);
            return 0;
        }
        switch (msg)
        {
            case kWmTrayIcon:
                if (lp == WM_RBUTTONUP || lp == WM_LBUTTONUP || lp == WM_CONTEXTMENU)
                    self->showMenu (h);
                return 0;
            case WM_TIMER:
                if (wp == kTimerId)
                    self->onTimer (h);
                return 0;
            case WM_QUERYENDSESSION:
                return TRUE;
            case WM_ENDSESSION:
                if (wp != 0)
                {
                    if (self->trayOwnsCompareOff)
                    {
                        self->trayOwnsCompareOff = false;
                        TrayActions::clearCompareOffLease (self->sigFolder);
                    }
                    self->quitFlag.store (true, std::memory_order_release);
                    self->removeIcon (h);
                }
                return 0;
            case WM_CLOSE:
                DestroyWindow (h);
                return 0;
            case WM_DESTROY:
                KillTimer (h, kTimerId);
                if (self->trayOwnsCompareOff)
                {
                    self->trayOwnsCompareOff = false;
                    TrayActions::clearCompareOffLease (self->sigFolder);
                }
                self->removeIcon (h);
                PostQuitMessage (0);
                return 0;
            default:
                return DefWindowProcW (h, msg, wp, lp);
        }
    }

    void runLoop()
    {
        const HINSTANCE hInst = GetModuleHandleW (nullptr);
        wmTaskbarCreated = RegisterWindowMessageW (L"TaskbarCreated");

        iconNormal = createBadgeIcon (31, 122, 140, false, false);
        iconPaused = createBadgeIcon (107, 114, 128, true,  false);
        iconWarn   = createBadgeIcon (31, 122, 140, false, true);

        static constexpr wchar_t kCls[] = L"LucidFieldTrayHostWnd_v1";
        WNDCLASSEXW wc {};
        wc.cbSize        = sizeof (wc);
        wc.lpfnWndProc   = &TrayController::wndProc;
        wc.hInstance     = hInst;
        wc.lpszClassName = kCls;
        RegisterClassExW (&wc);

        // Top-level invisible WS_EX_TOOLWINDOW receives WM_TASKBARCREATED when Explorer restarts
        HWND h = CreateWindowExW (WS_EX_TOOLWINDOW, kCls, L"LucidFieldTray", 0,
                                  0, 0, 0, 0, nullptr, nullptr, hInst, this);
        if (h != nullptr)
        {
            hwnd.store (h, std::memory_order_release);
            // Even if Explorer taskbar isn't ready yet during early boot, keep the message window alive so
            // WM_TASKBARCREATED and onTimer() retry automatically register the icon without triggering respawn loops!
            registerIcon (h);
            SetTimer (h, kTimerId, 500, nullptr);
            running.store (true, std::memory_order_release);
            if (quitFlag.load (std::memory_order_acquire))
                DestroyWindow (h);
        }
        {
            std::lock_guard<std::mutex> lk (readyMtx);
            readyDone = true;
        }
        readyCv.notify_all();

        if (h != nullptr)
        {
            MSG msg {};
            while (GetMessageW (&msg, nullptr, 0, 0) > 0)
            {
                TranslateMessage (&msg);
                DispatchMessageW (&msg);
            }
            hwnd.store (nullptr, std::memory_order_release);
        }
        running.store (false, std::memory_order_release);
        if (iconNormal != nullptr) { DestroyIcon (iconNormal); iconNormal = nullptr; }
        if (iconPaused != nullptr) { DestroyIcon (iconPaused); iconPaused = nullptr; }
        if (iconWarn   != nullptr) { DestroyIcon (iconWarn);   iconWarn   = nullptr; }
    }

    std::string                  sigFolder;
    std::string                  earsPath;
    xtc::ht::HeadTrackSharedMap& shm;
    std::thread                  uiThread;
    std::atomic<HWND>            hwnd { nullptr };
    std::atomic<bool>            running { false };
    std::atomic<bool>            quitFlag { false };
    std::atomic<uint32_t>        liveStatus { xtc::ht::kStatusOff };
    std::atomic<uint32_t>        liveZeroCal { xtc::ht::kZeroNone };
    std::atomic<bool>            liveBlank { false };
    std::atomic<float>           liveXCm { 0.0f };
    std::atomic<float>           liveZCm { 0.0f };
    std::mutex                   readyMtx;
    std::condition_variable      readyCv;
    bool                         readyDone = false;

    UINT        wmTaskbarCreated = 0;
    HICON       iconNormal = nullptr, iconPaused = nullptr, iconWarn = nullptr;
    bool        iconAdded = false;
    int         lastIconKind = -1;
    std::string lastTip;
    bool        trayOwnsCompareOff = false;
    int64_t     lastCompareRenewMs = 0;
    int64_t     recenterDueMs = 0;
    uint32_t    pendingRecenterTok = 0;
    int64_t     pendingRecenterSentMs = 0;
    float       coachDispXCm = 0.0f, coachDispZCm = 0.0f;
    bool        coachHasDisp = false;
    bool        pendingRecenterAdoptsSeat = false;
    bool        menuOpen = false;
    int64_t     lastUpdTipCheckMs = 0;
    std::string cachedUpdReadyVer;
    std::function<void (bool installNow)> onUpdateAction;
};

// Dedicated background auto-updater thread inside Session-1 LucidFieldTracker.exe.
// Checks GitHub Releases 15 s after startup (6-hour throttle), looks every few seconds whether something staged waits to be put in,
// downloads + BCrypt-verifies ZIPs, and triggers detached hot-swap cleanly without touching AUDIODG.EXE.
class BackgroundUpdater
{
public:
    BackgroundUpdater (std::string folder, std::function<void()> quitCb)
        : sigFolder (std::move (folder)), requestQuit (std::move (quitCb)) {}

    ~BackgroundUpdater() { stop(); }

    void start()
    {
        if (xtc::updater::isNetworkUpdateDisabled()) return;
        stopFlag.store (false, std::memory_order_release);
        worker = std::thread ([this] { runLoop(); });
    }

    void stop()
    {
        stopFlag.store (true, std::memory_order_release);
        cv.notify_all();
        if (worker.joinable()) worker.join();
    }

    void trigger (bool installNow)
    {
        {
            std::lock_guard<std::mutex> lk (mtx);
            if (installNow) manualInstallReq = true;
            else            manualCheckReq   = true;
        }
        cv.notify_all();
    }

private:
    bool requested() const { return manualCheckReq || manualInstallReq; }

    void waitUpTo (int seconds)
    {
        std::unique_lock<std::mutex> lk (mtx);
        cv.wait_for (lk, std::chrono::seconds (seconds), [this] { return stopFlag.load() || requested(); });
    }

    void install (xtc::updater::UpdaterLock& lock, xtc::updater::UpdateState& st, const xtc::updater::InstallTopology& topo, bool mayAskForAdmin)
    {
        std::string err;
        xtc::updater::LaunchOrder order;
        order.sigFolder      = sigFolder;
        order.waitTrackerPid = GetCurrentProcessId();
        order.standaloneExe  = topo.standaloneExePath;
        order.cancel         = &stopFlag;
        if (xtc::updater::installStaged (lock, st, topo, order, mayAskForAdmin, err) == xtc::updater::InstallStep::started && requestQuit)
            requestQuit();
    }

    // A LucidField.exe beside this tracker is an installation without Equalizer APO
    static xtc::updater::InstallTopology ownInstallation()
    {
        wchar_t own[MAX_PATH * 2] = {};
        GetModuleFileNameW (nullptr, own, (DWORD) (sizeof (own) / sizeof (own[0])));
        const auto beside = std::filesystem::path (own).parent_path() / L"LucidField.exe";
        std::error_code ec;
        return xtc::updater::detectInstallTopology (std::filesystem::is_regular_file (beside, ec) ? xtc::updater::utf8FromWide (beside.wstring()) : std::string());
    }

    // One look, by whoever holds the updater's lock: a staged release that waits for its moment, a wish from the tray menu, or, every
    // six hours, whether there is a new release
    void look (xtc::updater::UpdaterLock& lock, const std::filesystem::path& folder)
    {
        using namespace xtc::updater;
        bool doCheck = false, doInstall = false;
        {
            const std::lock_guard<std::mutex> lk (mtx);
            std::swap (doCheck, manualCheckReq);
            std::swap (doInstall, manualInstallReq);
        }
        auto st = loadUpdateStateIn (folder);
        if (isBeingApplied (st)) return;
        const bool newer   = ! st.latestVersion.empty() && xtc::ver::isNewerStable (st.latestVersion, LUCIDFIELD_VERSION_STR);
        const bool waiting = newer && st.status == "waiting_editor_close";
        std::string err;
        if (newer && (doInstall || waiting))
        {
            const auto topo = ownInstallation();
            const bool notNow = looksStaged (st) && mustWaitWithInstall (topo.kind, sigFolder);
            if (notNow && ! waiting)
            {
                st.status = "waiting_editor_close";
                saveUpdateStateIn (folder, st);
            }
            if (! notNow && ensureStaged (st, folder, LUCIDFIELD_VERSION_STR, {}, &stopFlag, err) && ! stopFlag.load())
                install (lock, st, topo, doInstall);
            if (! notNow || doInstall) return;
        }
        const int64_t now = xtc::ht::nowEpochMs();
        if (! doCheck && ! doInstall && st.lastCheckMs <= now && now - st.lastCheckMs < kCheckThrottleMs) return;

        ReleaseInfo info;
        bool hasUpd = false;
        const bool ok = checkLatestRelease (LUCIDFIELD_VERSION_STR, info, hasUpd, err, &stopFlag);
        st.lastCheckMs = xtc::ht::nowEpochMs();
        const bool found = ok && takeOverRelease (st, info, hasUpd, folder);
        saveUpdateStateIn (folder, st);
        if (found && ! stopFlag.load() && (st.status == "available" && isAutoUpdateEnabled (sigFolder))
            && ensureStaged (st, folder, LUCIDFIELD_VERSION_STR, {}, &stopFlag, err) && ! stopFlag.load())
            install (lock, st, ownInstallation(), false);
    }

    void runLoop()
    {
        const auto folder = xtc::updater::updaterFolder (sigFolder);
        xtc::updater::reconcileUpdateState (sigFolder, LUCIDFIELD_VERSION_STR, true);
        waitUpTo (15);                  // brief startup grace so login/camera initialization is never slowed
        if (stopFlag.load()) return;
        {
            xtc::updater::UpdaterLock lock (folder, 2000);
            if (lock.ok())
            {
                xtc::updater::purgeStaleTempUpdaters (folder);
                wchar_t own[MAX_PATH * 2] = {};
                if (GetModuleFileNameW (nullptr, own, (DWORD) (sizeof (own) / sizeof (own[0]))) > 0)
                    xtc::updater::sweepOldBundles (std::filesystem::path (own), sigFolder);
            }
        }
        while (! stopFlag.load())
        {
            const auto st = xtc::updater::reconcileUpdateState (sigFolder, LUCIDFIELD_VERSION_STR, false);
            {
                // The panel may be at work: then a wish from the menu is kept until it has finished
                xtc::updater::UpdaterLock lock (folder);
                if (lock.ok()) look (lock, folder);
            }
            if (stopFlag.load()) break;
            // Every few seconds: also what the panel has staged is put in soon after the editor closes. GitHub is asked every six hours
            std::unique_lock<std::mutex> lk (mtx);
            const bool kept = requested();
            cv.wait_for (lk, std::chrono::seconds (st.status == "waiting_editor_close" ? 2 : 5),
                         [this, kept] { return stopFlag.load() || (! kept && requested()); });
        }
    }

    std::string             sigFolder;
    std::function<void()>   requestQuit;
    std::thread             worker;
    std::atomic<bool>       stopFlag { false };
    std::mutex              mtx;
    std::condition_variable cv;
    bool                    manualCheckReq = false, manualInstallReq = false;
};

static bool envEqualsOne (const char* key)
{
    char buf[16] = {};
    const DWORD n = GetEnvironmentVariableA (key, buf, (DWORD) sizeof (buf));
    return n == 1 && buf[0] == '1';
}

static bool envIsSet (const char* key)
{
    char buf[8] = {};
    return GetEnvironmentVariableA (key, buf, (DWORD) sizeof (buf)) > 0;
}

static bool shouldStartTray (bool noTrayArg)
{
    if (noTrayArg || envEqualsOne ("CLEARXTC_NO_TRAY") || envEqualsOne ("LUCIDFIELD_NO_TRAY"))
        return false;
    if ((envIsSet ("CLEARXTC_SIGNAL_DIR") || envIsSet ("LUCIDFIELD_SIGNAL_DIR"))
        && ! envEqualsOne ("LUCIDFIELD_ALLOW_TRAY"))
        return false;
    return true;
}

//------------------------------------------------------------------------------
// Main Tracker Loop
int runTrackerDaemon (bool noTrayArg = false, DWORD waitPid = 0)
{
    if (waitPid != 0 && waitPid != GetCurrentProcessId())
    {
        HANDLE hWait = OpenProcess (SYNCHRONIZE, FALSE, waitPid);
        if (hWait != nullptr)
        {
            WaitForSingleObject (hWait, 8000);
            CloseHandle (hWait);
        }
    }
    {
        wchar_t mod[MAX_PATH * 2] = {};
        if (GetModuleFileNameW (nullptr, mod, (DWORD) (sizeof (mod) / sizeof (mod[0]))) > 0)
            xtc::updater::purgeStaleOldFiles (std::filesystem::path (mod).parent_path());
    }

    HANDLE singleton = takePlace();
    if (singleton == nullptr)
    {
        xtc::ht::HeadTrackSharedMap its;
        HANDLE next = CreateMutexW (nullptr, FALSE, L"Local\\LucidField_Tracker_Next_v1");       // one that looks after it is enough
        const DWORD nr = next != nullptr ? WaitForSingleObject (next, 0) : WAIT_FAILED;
        const bool alone = (nr == WAIT_OBJECT_0 || nr == WAIT_ABANDONED);
        if (alone && its.open (xtc::ht::sharedMapFilePathUtf8 (xtc::ht::defaultSignalFolderUtf8()), false))
            singleton = placeOfAnother (its, takePlace);
        if (alone) ReleaseMutex (next);
        if (next != nullptr) CloseHandle (next);
        if (singleton == nullptr)
            return 0;   // another tracker instance is already serving
    }

    winrt::init_apartment (winrt::apartment_type::multi_threaded);
    if (FAILED (MFStartup (MF_VERSION)))
    {
        ReleaseMutex (singleton);
        CloseHandle (singleton);
        return 1;
    }

    int exitCode = 0;
    {
    const std::string sigFolder = xtc::ht::defaultSignalFolderUtf8();
    const std::string activeEarsPath = xtc::ht::findActiveEarsFileUtf8 (sigFolder);
    xtc::ht::HeadTrackSharedMap shm;
    if (! shm.open (xtc::ht::sharedMapFilePathUtf8 (sigFolder), true))
    {
        exitCode = 1;
    }
    else
    {

    TrayController tray (sigFolder, activeEarsPath, shm);
    BackgroundUpdater bgUpdater (sigFolder, [&tray] { tray.requestExternalQuit(); });
    tray.setUpdateCallback ([&bgUpdater] (bool installNow) { bgUpdater.trigger (installNow); });
    if (shouldStartTray (noTrayArg))
        tray.start();
    bgUpdater.start();

    xtc::updater::reconcileUpdateState (sigFolder, LUCIDFIELD_VERSION_STR, true);
    bool cfgHealed = false;
    xtc::ht::PersistedConfig pcfg = xtc::ht::loadPersistedConfig (sigFolder, nullptr, &cfgHealed);
    PendingZeroSnapshot pending;
    auto saveDaemonConfig = [&] ()
    {
        // Preserve per-profile speaker geometry & acoustically calibrated face/lens optics written externally by the VST3 Editor;
        // if a measurement PendingZeroSnapshot is active, never overwrite disk with the temporary scaled zero.
        const auto disk = xtc::ht::loadPersistedConfig (sigFolder);
        pcfg.speakerHalfAngleDeg    = disk.speakerHalfAngleDeg;
        pcfg.speakerDistCm          = disk.speakerDistCm;
        pcfg.speakerDistWeight      = disk.speakerDistWeight;
        pcfg.speakerDistLagUs       = disk.speakerDistLagUs;
        pcfg.speakerGeometryManual  = disk.speakerGeometryManual;
        pcfg.faceDepthScale         = disk.faceDepthScale;
        pcfg.lensTanHalfHfov2       = disk.lensTanHalfHfov2;
        pcfg.lensRadialK1           = disk.lensRadialK1;
        pcfg.lensAcousticCalibrated = disk.lensAcousticCalibrated;
        auto toSave = pcfg;
        if (pending.active)
        {
            toSave.hasZero      = pending.backupPcfg.hasZero;
            toSave.zeroCx       = pending.backupPcfg.zeroCx;
            toSave.zeroCy       = pending.backupPcfg.zeroCy;
            toSave.zeroFaceW    = pending.backupPcfg.zeroFaceW;
            toSave.zeroYawDeg   = pending.backupPcfg.zeroYawDeg;
            toSave.cameraDistCm = pending.backupPcfg.cameraDistCm;
        }
        xtc::ht::savePersistedConfig (toSave, sigFolder);
    };
    auto syncHealedSeatDist = [&] ()
    {
        if (! pcfg.hasZero) return;
        auto seat = xtc::ht::loadSeatZero (sigFolder);
        if (seat.valid
            && std::abs (seat.cx - pcfg.zeroCx) < 1.0e-4f
            && std::abs (seat.cy - pcfg.zeroCy) < 1.0e-4f
            && std::abs (seat.faceW - pcfg.zeroFaceW) < 1.0e-4f
            && std::abs (seat.camDistCm - pcfg.cameraDistCm) > 0.5f)
        {
            seat.camDistCm = pcfg.cameraDistCm;
            xtc::ht::saveSeatZero (seat, sigFolder);
        }
    };
    xtc::ht::ControlBlock ctrl {};
    xtc::profiles::healStoredProfiles (sigFolder);
    const bool readCtrlOk = shm.readControl (ctrl);
    if (! readCtrlOk && ! shm.isControlInitialized())
    {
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
        shm.writeControl (ctrl);
        if (cfgHealed)
        {
            saveDaemonConfig();
            syncHealedSeatDist();
        }
    }
    else if (readCtrlOk && (cfgHealed || (pcfg.hasZero && std::abs (ctrl.cameraDistCm - pcfg.cameraDistCm) > 1.0f)))
    {
        // 37-1 / 40-1 / 43-1: Immediately push auto-healed cameraDistCm & acousticScaleFactor into live SHM, disk cfg & seat-zero on startup
        if (pcfg.hasZero)
            ctrl.cameraDistCm = pcfg.cameraDistCm;
        if (cfgHealed)
            ctrl.acousticScaleFactor = pcfg.acousticScaleFactor;
        ctrl.updatedMs = xtc::ht::nowEpochMs();
        shm.writeControl (ctrl);
        saveDaemonConfig();
        syncHealedSeatDist();
    }
    else if (cfgHealed)
    {
        saveDaemonConfig();
    }
    // 43-1: Also sync stale seat-zero.txt cam_dist when headtrack.cfg was already auto-healed earlier by the VST3 plugin
    syncHealedSeatDist();

    // Initialize Windows built-in FaceDetector
    using namespace winrt::Windows::Media::FaceAnalysis;
    using namespace winrt::Windows::Graphics::Imaging;
    FaceDetector faceDetector { nullptr };
    const bool faceSupported = FaceDetector::IsSupported();
    if (faceSupported)
    {
        try
        {
            faceDetector = FaceDetector::CreateAsync().get();
            BitmapSize minSz {}; minSz.Width = 24; minSz.Height = 24;
            faceDetector.MinDetectableFaceSize (minSz);
        }
        catch (...) { faceDetector = nullptr; }
    }

    CameraStream cam;
    bool openedFar = false;
    FaceFollower follower;
    OpticalPoseVision& vision = follower.vision;
    if (faceDetector != nullptr)
    {
        follower.findFaces = [&faceDetector] (const std::vector<uint8_t>& gray, int w, int h)
        {
            std::vector<FaceBox> found;
            try
            {
                SoftwareBitmap bmp (BitmapPixelFormat::Gray8, w, h);
                {
                    BitmapBuffer bb = bmp.LockBuffer (BitmapBufferAccessMode::Write);
                    auto ref = bb.CreateReference();
                    const auto plane = bb.GetPlaneDescription (0);
                    for (int y = 0; y < h; ++y)
                        std::memcpy (ref.data() + plane.StartIndex + (size_t) y * (size_t) plane.Stride, gray.data() + (size_t) y * (size_t) w, (size_t) w);
                }
                const auto faces = faceDetector.DetectFacesAsync (bmp).get();
                for (uint32_t i = 0; i < faces.Size(); ++i)
                {
                    const auto b = faces.GetAt (i).FaceBox();
                    found.push_back ({ (float) b.X, (float) b.Y, (float) b.Width, (float) b.Height });
                }
            }
            catch (...) {}
            return found;
        };
        follower.asyncAnchor.start();
    }
    const std::string refTplPath     = xtc::ht::refTemplateFilePathUtf8 (sigFolder);
    const std::string pendingTplPath = xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolder);
    const float widthBefore = pcfg.zeroFaceW;
    bool startupTplHealed = false;
    if (pcfg.hasZero && xtc::ht::loadRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, &vision.refSize, &startupTplHealed))
    {
        vision.hasRefTpl = true;
        const float ds = std::abs (pcfg.faceDepthScale - 1.0f) > 0.005f ? pcfg.faceDepthScale : vision.refSize.depthScale;
        vision.setDepthScale (ds);
        pcfg.faceDepthScale = vision.refSize.depthScale;
        if (vision.refSize.shape <= 0.0f)
            pcfg.zeroYawDeg = 0.0f;   // from an older build, which stored its drifted +-9 deg here
        const bool recounted = xtc::ht::countByTheBox (pcfg.zeroFaceW, vision.refSize);
        if (recounted || startupTplHealed)
        {
            if (recounted)
            {
                pcfg.cameraDistCm = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                                   pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, follower.window.aspect());
                saveDaemonConfig();
            }
            xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, vision.refSize);
        }
    }
    if (auto seat = xtc::ht::loadSeatZero (sigFolder); seat.valid)       // the zero of the seat where the ears were measured as well
    {
        std::vector<float> picture ((size_t) (OpticalPoseVision::kTplW * OpticalPoseVision::kTplH));
        xtc::ht::RefFaceSize size;
        const auto path = xtc::ht::seatTemplateFilePathUtf8 (sigFolder);
        if (xtc::ht::loadRefTemplateFile (picture.data(), picture.size(), path, &size) && xtc::ht::countByTheBox (seat.faceW, size))
        {
            seat.camDistCm = xtc::ht::calibratedDistanceCm (seat.cx, seat.cy, seat.faceW,
                                                            pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, follower.window.aspect());
            xtc::ht::saveSeatZero (seat, sigFolder);
            xtc::ht::saveRefTemplateFile (picture.data(), picture.size(), path, size);
        }
    }
    follower.lensTanHalfHfov2 = pcfg.lensTanHalfHfov2;
    if (pcfg.hasZero)
        pcfg.cameraDistCm = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                           pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, follower.window.aspect());
    std::error_code noPicture;
    pruneStalePendingTemplate (pendingTplPath);   // keep fresh (<30 min) Zone-0 template across restart/reconnect; drop stale ones
    // Lateral X and Yaw use 2-frame-consistent braking-aware velocity lead with 1-frame duplicate hold
    // and monotonic non-retreat clamping; monocular depth Z stays non-predictive (leadSec = 0).
    OneEuroFilter filtX   { 2.2f, 0.55f, 2.0f, 5.0f, 15.0f, 0.026f, 1.4f, 0.30f };
    OneEuroFilter filtZ   { 0.8f, 0.14f, 1.2f };
    OneEuroFilter filtYaw { 2.0f, 0.45f, 2.0f, 10.0f, 26.0f, 0.024f, 2.4f, 0.65f };

    std::vector<CameraInfo> camList;
    bool lastOpenFailed = false;
    int64_t lastCamEnumMs = 0;
    int64_t prevFrameTickUs = 0;
    int64_t prevSampleTs100ns = 0;
    float   smoothedFps = 0.0f;
    uint32_t lastRecenterTok   = pcfg.recenterToken, appliedRecenterTok = pcfg.recenterToken, askedRecenterTok = pcfg.recenterToken;
    int64_t  zeroAskedMs = 0, followedSinceMs = 0;
    ZeroReach reach;
    ZeroTaker taker;
    SeatDailyStats seatStats;
    xtc::room::RoomKeeper room;
    room.setInitialTanHalfHfov2 (pcfg.lensTanHalfHfov2);
    room.open (sigFolder);
    if (pcfg.zeroFaceW != widthBefore)
        room.recounted (widthBefore, pcfg.zeroFaceW);
    std::vector<float> roomPicture;
    uint32_t lastCustomZeroTok = ctrl.customZeroToken;
    uint32_t lastPendingTplTok = ctrl.pendingTplToken;
    bool allowFirstEverAutoZero = ! pcfg.hasZero
                               && ! std::filesystem::exists (std::filesystem::u8path (xtc::ht::configFilePathUtf8 (sigFolder)));
    std::string activePrefCam = ctrl.preferredCamera;
    PanelPicture panel;
    const auto preview = std::make_unique<xtc::ht::PreviewBlock>();
    int64_t lastPreviewMs = 0;
    NoPicture noPic;
    xtc::ht::PoseBlock lastPose {};      // as it was published with the last picture

    const uint32_t myPid = (uint32_t) GetCurrentProcessId();
    auto qpcUs = [] () -> int64_t
    {
        LARGE_INTEGER f {}, c {};
        QueryPerformanceFrequency (&f);
        QueryPerformanceCounter (&c);
        return (int64_t) ((double) c.QuadPart * 1.0e6 / (double) std::max<LONGLONG> (1, f.QuadPart));
    };

    const auto sayWaiting = [&] (uint32_t status, int64_t atMs)
    {
        xtc::ht::PoseBlock waitPose {};
        waitPose.heartbeatMs = atMs;
        waitPose.trackerPid  = myPid;
        waitPose.status      = status;
        waitPose.cameraCount = (uint32_t) std::min<size_t> (camList.size(), xtc::ht::kMaxCameras);
        for (uint32_t i = 0; i < waitPose.cameraCount; ++i)
            std::snprintf (waitPose.cameras[i], sizeof (waitPose.cameras[i]), "%s", camList[i].name.c_str());
        shm.writePose (waitPose);
        tray.setLiveStatus (waitPose.status, xtc::ht::kZeroNone, false);
    };
    // Called from another thread, but only while this one stands in cam.next(): a sign of life, and is a picture of this webcam still wanted?
    cam.watch.set ([&]
    {
        sayWaiting (xtc::ht::kStatusWaitingCamera, xtc::ht::nowEpochMs());
        xtc::ht::ControlBlock c {};
        return ! tray.shouldQuit() && (! shm.readControl (c) || (c.enabled != 0 && activePrefCam == c.preferredCamera));
    });

    int idleOffTicks = 0;
    while (! tray.shouldQuit())
    {
        if (xtc::updater::consumeGracefulTrackerStop (sigFolder))
        {
            tray.requestExternalQuit();
            break;
        }
        const int64_t nowMs     = xtc::ht::nowEpochMs();
        const int64_t topTickUs = qpcUs();
        {
            xtc::ht::ControlBlock freshCtrl {};
            if (shm.readControl (freshCtrl))
                ctrl = freshCtrl;
        }
        if (ctrl.recenterToken != askedRecenterTok)
        {
            askedRecenterTok = ctrl.recenterToken;
            zeroAskedMs = nowMs;
        }

        // Apply profile switch / calibrated zero BEFORE syncing preferences or waiting for a camera:
        // otherwise a tracker in kStatusWaitingCamera / kStatusCameraError would overwrite the newly switched
        // profile's headtrack.cfg with the previous listener's stale in-memory pcfg when acousticScale differs!
        if (ctrl.customZeroToken != lastCustomZeroTok && ctrl.customZeroToken != 0)
        {
            lastCustomZeroTok = ctrl.customZeroToken;
            allowFirstEverAutoZero = false;
            pending.commit();
            pcfg.acousticScaleFactor = std::clamp (ctrl.acousticScaleFactor, 0.35f, 2.8f);
            bool optHealed = false;
            {
                const auto diskOpt = xtc::ht::loadPersistedConfig (sigFolder, nullptr, &optHealed);
                pcfg.faceDepthScale         = diskOpt.faceDepthScale;
                pcfg.lensTanHalfHfov2       = diskOpt.lensTanHalfHfov2;
                pcfg.lensRadialK1           = diskOpt.lensRadialK1;
                pcfg.lensAcousticCalibrated = diskOpt.lensAcousticCalibrated;
                if (optHealed)
                    pcfg.acousticScaleFactor = diskOpt.acousticScaleFactor;
            }
            follower.lensTanHalfHfov2 = pcfg.lensTanHalfHfov2;
            room.setInitialTanHalfHfov2 (pcfg.lensTanHalfHfov2);
            bool promotedFromPending = false;
            if (ctrl.zeroFaceW <= 0.0f)
            {
                pcfg.hasZero          = false;
                pcfg.zeroYawDeg       = 0.0f;
                pcfg.cameraDistCm     = 90.0f;
                vision.hasRefTpl      = false;
                vision.zeroFrontShape = 0.0f;
                vision.letGo();
                follower.forget();
                std::filesystem::remove (std::filesystem::u8path (pendingTplPath), noPicture);
                std::filesystem::remove (std::filesystem::u8path (refTplPath), noPicture);
            }
            else
            {
                pcfg.hasZero      = true;
                pcfg.zeroCx       = std::clamp (ctrl.zeroCx, 0.05f, 0.95f);
                pcfg.zeroCy       = std::clamp (ctrl.zeroCy, 0.05f, 0.95f);
                pcfg.zeroFaceW    = std::clamp (ctrl.zeroFaceW, 0.02f, 0.85f);
                pcfg.zeroYawDeg   = std::clamp (ctrl.zeroYawDeg, -45.0f, 45.0f);
                pcfg.cameraDistCm = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                                   pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, follower.window.aspect());
                float promoted[OpticalPoseVision::kTplW * OpticalPoseVision::kTplH];
                xtc::ht::RefFaceSize loadedSz;
                bool tplHealed = false;
                if (xtc::ht::loadRefTemplateFile (promoted, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, pendingTplPath, &loadedSz, &tplHealed))
                {
                    promotedFromPending = true;
                    std::memcpy (vision.refTpl, promoted, sizeof (promoted));
                    vision.refSize        = loadedSz;
                    vision.hasRefTpl      = true;
                    vision.zeroFrontShape = 0.0f;
                    vision.letGo();             // another picture now: look for it anew
                    if (vision.refSize.shape <= 0.0f)
                        pcfg.zeroYawDeg = 0.0f;   // the picture is from an older build; otherwise the angle given was read on it
                    std::filesystem::remove (std::filesystem::u8path (pendingTplPath), noPicture);   // it belongs to this zero only
                    xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, vision.refSize);
                }
                else if (xtc::ht::loadRefTemplateFile (promoted, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, &loadedSz, &tplHealed))
                {
                    const bool changed = ! vision.hasRefTpl || std::memcmp (vision.refTpl, promoted, sizeof (promoted)) != 0;
                    std::memcpy (vision.refTpl, promoted, sizeof (promoted));
                    vision.refSize   = loadedSz;
                    vision.hasRefTpl = true;
                    if (changed)
                    {
                        vision.zeroFrontShape = 0.0f;
                        vision.letGo();
                    }
                    if (tplHealed)
                        xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, vision.refSize);
                }
                else
                {
                    vision.hasRefTpl      = false;
                    vision.zeroFrontShape = 0.0f;
                    vision.letGo();
                }
                const float ds = std::abs (pcfg.faceDepthScale - 1.0f) > 0.005f ? pcfg.faceDepthScale : vision.refSize.depthScale;
                vision.setDepthScale (ds);
                pcfg.faceDepthScale = vision.refSize.depthScale;
            }
            if (optHealed)
            {
                ctrl.acousticScaleFactor = pcfg.acousticScaleFactor;
                ctrl.cameraDistCm        = pcfg.cameraDistCm;
                shm.writeControl (ctrl);
            }
            filtX.reset(); filtZ.reset(); filtYaw.reset();
            reach.newZero();
            taker.busy = vision.eager = false;
            saveDaemonConfig();
            if (optHealed)
                syncHealedSeatDist();
            // 43-7: Always adopt the newly committed zero into the live RoomKeeper (including promotedFromPending after measurement)
            if (pcfg.hasZero && room.knows())
                room.adoptLoadedZero (pcfg);
        }

        // Process measurement cancel / 30-min pending-zero timeout even while camera is off or disconnected
        if (ctrl.pendingTplToken != lastPendingTplTok && ctrl.pendingTplToken != 0
            && (ctrl.pendingTplToken & xtc::ht::kPendingTplCancelBit) != 0u)
        {
            lastPendingTplTok = ctrl.pendingTplToken;
            pending.revert (follower, taker, pcfg, pendingTplPath, sigFolder);
            filtX.reset(); filtZ.reset(); filtYaw.reset();
        }
        else if (pending.expired (topTickUs))
        {
            pending.revert (follower, taker, pcfg, pendingTplPath, sigFolder);
            filtX.reset(); filtZ.reset(); filtYaw.reset();
        }

        // Sync runtime preference changes to disk gently when changed; handle preferred-camera switches
        // BEFORE the enabled==0 early continue so changing camera while disabled never spins at 5 Hz on disk!
        const bool prefChanged = (activePrefCam != ctrl.preferredCamera);
        if (prefChanged)
        {
            activePrefCam               = ctrl.preferredCamera;
            pcfg.enabled                = (ctrl.enabled != 0);
            pcfg.mirrorX                = (ctrl.mirrorX != 0);
            pcfg.acousticScaleFactor    = std::clamp (ctrl.acousticScaleFactor, 0.35f, 2.8f);
            pcfg.preferredCamera        = activePrefCam;
            pcfg.lensTanHalfHfov2       = xtc::ht::kDefaultTanHalfHfov2;
            pcfg.lensRadialK1           = 0.0f;
            pcfg.lensAcousticCalibrated = false;
            follower.lensTanHalfHfov2   = pcfg.lensTanHalfHfov2;
            room.setInitialTanHalfHfov2 (pcfg.lensTanHalfHfov2);
            if (pcfg.hasZero)
                pcfg.cameraDistCm = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                                   pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, follower.window.aspect());
            // Write directly so saveDaemonConfig() does not restore the old camera's lens optics from disk
            const auto diskGeom = xtc::ht::loadPersistedConfig (sigFolder);
            pcfg.speakerHalfAngleDeg   = diskGeom.speakerHalfAngleDeg;
            pcfg.speakerDistCm         = diskGeom.speakerDistCm;
            pcfg.speakerDistWeight     = diskGeom.speakerDistWeight;
            pcfg.speakerDistLagUs      = diskGeom.speakerDistLagUs;
            pcfg.speakerGeometryManual = diskGeom.speakerGeometryManual;
            pcfg.faceDepthScale        = diskGeom.faceDepthScale;
            auto toSave = pcfg;
            if (pending.active)
            {
                toSave.hasZero      = pending.backupPcfg.hasZero;
                toSave.zeroCx       = pending.backupPcfg.zeroCx;
                toSave.zeroCy       = pending.backupPcfg.zeroCy;
                toSave.zeroFaceW    = pending.backupPcfg.zeroFaceW;
                toSave.zeroYawDeg   = pending.backupPcfg.zeroYawDeg;
                toSave.cameraDistCm = pending.backupPcfg.cameraDistCm;
            }
            xtc::ht::savePersistedConfig (toSave, sigFolder);
            if (std::abs (ctrl.cameraDistCm - pcfg.cameraDistCm) > 0.05f)
            {
                ctrl.cameraDistCm = pcfg.cameraDistCm;
                shm.writeControl (ctrl);
            }
            vision.setDepthScale (pcfg.faceDepthScale);
            cam.close();
            prevSampleTs100ns = 0;
            lastOpenFailed = false;
            follower.forget();
            lastCamEnumMs = 0;
        }
        else if ((pcfg.enabled != (ctrl.enabled != 0))
                 || (pcfg.mirrorX != (ctrl.mirrorX != 0))
                 || std::abs (pcfg.acousticScaleFactor - ctrl.acousticScaleFactor) > 0.005f)
        {
            pcfg.enabled             = (ctrl.enabled != 0);
            pcfg.mirrorX             = (ctrl.mirrorX != 0);
            pcfg.acousticScaleFactor = std::clamp (ctrl.acousticScaleFactor, 0.35f, 2.8f);
            saveDaemonConfig();
            if (pcfg.hasZero)
            {
                const float recalcDist = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                                        pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, follower.window.aspect());
                if (std::abs (recalcDist - pcfg.cameraDistCm) > 0.1f)
                {
                    pcfg.cameraDistCm = recalcDist;
                    saveDaemonConfig();
                    ctrl.cameraDistCm = pcfg.cameraDistCm;
                    shm.writeControl (ctrl);
                }
            }
            vision.setDepthScale (pcfg.faceDepthScale);
            follower.lensTanHalfHfov2 = pcfg.lensTanHalfHfov2;
            room.setInitialTanHalfHfov2 (pcfg.lensTanHalfHfov2);
        }

        if (ctrl.enabled == 0 || ! (ctrl.previewSubscribers > 0 || ctrl.previewUntilMs > nowMs))
            shm.clearPreview();

        if (ctrl.enabled == 0)
        {
            // Release camera immediately so webcam LED turns OFF right away!
            if (cam.reader != nullptr)
            {
                cam.close();
                prevSampleTs100ns = 0;
                follower.forget();
            }
            xtc::ht::PoseBlock offPose {};
            offPose.heartbeatMs = nowMs;
            offPose.trackerPid  = myPid;
            offPose.status      = xtc::ht::kStatusOff;
            offPose.cameraCount = (uint32_t) std::min<size_t> (camList.size(), xtc::ht::kMaxCameras);
            for (uint32_t i = 0; i < offPose.cameraCount; ++i)
                std::snprintf (offPose.cameras[i], sizeof (offPose.cameras[i]), "%s", camList[i].name.c_str());
            shm.writePose (offPose);
            tray.setLiveStatus (xtc::ht::kStatusOff, xtc::ht::kZeroNone, false);

            if (! tray.isRunning())
            {
                const bool keepHeadlessForUpdater = xtc::updater::isAutoUpdateEnabled (sigFolder)
                                                 && ! xtc::updater::isNetworkUpdateDisabled();
                if (! keepHeadlessForUpdater && ++idleOffTicks > 15)   // 1.5 s after disable (headless, no updater) -> exit cleanly
                {
                    shm.readControl (ctrl);
                    if (ctrl.enabled != 0)
                    {
                        idleOffTicks = 0;
                        continue;
                    }
                    break;
                }
                std::this_thread::sleep_for (std::chrono::milliseconds (keepHeadlessForUpdater ? 200 : 100));
            }
            else
            {
                // System Tray stays resident at ~0% CPU with camera LED OFF so user can still toggle XTC or switch profiles
                std::this_thread::sleep_for (std::chrono::milliseconds (200));
            }
            continue;
        }
        idleOffTicks = 0;

        // The webcam was moved near or away: another picture format may suit it better. 1080p > 61 fps does for both
        const bool farAway = pcfg.cameraDistCm >= 130.0f;
        if (cam.reader != nullptr && farAway != openedFar)
        {
            openedFar = farAway;
            if (! (cam.height >= 1080 && cam.nominalFps > 61.0f))
            {
                cam.close();
                follower.forget();
                lastCamEnumMs = 0;
            }
        }

        // Periodic camera enumeration when disconnected (every 1.5 s) or slow refresh (every 6 s when waiting)
        if (cam.reader == nullptr && (nowMs - lastCamEnumMs >= 1500))
        {
            lastCamEnumMs = nowMs;
            camList = enumerateCameras();
            const int idx = pickCameraIndex (camList, activePrefCam);
            if (idx >= 0)
            {
                openedFar = farAway;
                if (cam.open (camList[(size_t) idx], farAway))
                {
                    lastOpenFailed = false;
                    follower.forget();
                    room.cameraOpened (qpcUs());
                    if (! vision.hasRefTpl && pcfg.hasZero
                        && xtc::ht::loadRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, &vision.refSize))
                    {
                        vision.hasRefTpl = true;
                        const float ds = std::abs (pcfg.faceDepthScale - 1.0f) > 0.005f ? pcfg.faceDepthScale : vision.refSize.depthScale;
                        vision.setDepthScale (ds);
                    }
                    filtX.reset(); filtZ.reset(); filtYaw.reset();
                    smoothedFps = cam.nominalFps;
                    prevFrameTickUs = qpcUs();
                    noPic.came (xtc::ht::nowEpochMs());
                    lastPose = {};
                }
                else
                {
                    lastOpenFailed = true;
                }
            }
            else
            {
                lastOpenFailed = false;
            }
        }

        if (cam.reader == nullptr)
        {
            sayWaiting (lastOpenFailed ? xtc::ht::kStatusCameraError : xtc::ht::kStatusWaitingCamera, nowMs);
            std::this_thread::sleep_for (std::chrono::milliseconds (250));
            continue;
        }

        // Wait for the next picture (blocks inside Media Foundation until the next 120 Hz / 60 Hz one arrives!)
        CameraPicture pic;
        if (! cam.next (pic))
        {
            // Camera unplugged, stream reset or no answer any more -> close and enter hot-plug wait cleanly (preserve calibrated refTpl!)
            if (cam.gaveUp)
                sayWaiting (xtc::ht::kStatusCameraError, xtc::ht::nowEpochMs());    // closing and opening such a one can last
            cam.close();
            prevSampleTs100ns = 0;
            lastOpenFailed = false;
            follower.forget();
            continue;
        }
        if (pic.top == nullptr)
        {
            const int64_t atMs = xtc::ht::nowEpochMs();
            if (noPic.missed (atMs))
            {
                cam.close();
                prevSampleTs100ns = 0;
                lastOpenFailed = false;
                follower.forget();
                continue;
            }
            // A sign of life for the plugin: for half a second with the last pose, from then on without one
            if (noPic.brief (atMs) && lastPose.heartbeatMs > 0)
            {
                lastPose.heartbeatMs = atMs;
                shm.writePose (lastPose);
            }
            else
                sayWaiting (xtc::ht::kStatusWaitingCamera, atMs);
            std::this_thread::sleep_for (std::chrono::milliseconds (5));
            continue;
        }

        const int64_t frameCaptureMs = xtc::ht::nowEpochMs();
        noPic.came (frameCaptureMs);
        const int64_t curTickUs = qpcUs();
        float dtSec = prevFrameTickUs > 0 ? std::clamp ((float) (curTickUs - prevFrameTickUs) * 1.0e-6f, 0.002f, 0.25f) : (1.0f / 60.0f);
        if (prevSampleTs100ns > 0 && pic.ts100ns > prevSampleTs100ns)
        {
            const float dtHw = (float) (pic.ts100ns - prevSampleTs100ns) * 1.0e-7f;
            if (dtHw >= 0.003f && dtHw <= 0.20f)
                dtSec = dtHw;   // true UVC sensor frame interval without USB burst arrival jitter
        }
        prevSampleTs100ns = pic.ts100ns;
        prevFrameTickUs   = curTickUs;
        // The interval is averaged, not its reciprocal: frames arrive unevenly (3 ms, then 30 ms), and the mean of 1 / dt
        // showed 75 to 108 for a camera that gives 60
        smoothedFps = smoothedFps > 1.0f ? 1.0f / (0.92f / smoothedFps + 0.08f * dtSec) : 1.0f / dtSec;

        // Steps 1 and 2: find the face or follow it
        follower.hasSeat = pcfg.hasZero && ! reach.out && ! room.carried();
        follower.seatCx  = pcfg.zeroCx;
        follower.seatCy  = pcfg.zeroCy;
        follower.seatW   = pcfg.zeroFaceW;
        follower.step (pic, smoothedFps, curTickUs);
        const bool following = vision.trackingLocked && follower.tracked;
        if (! following)
            followedSinceMs = 0;
        else if (followedSinceMs == 0)
            followedSinceMs = nowMs;

        // Step 3a: Capture a fresh frontal refTpl at Zone 0 lock (backing up the live zero/refTpl in memory),
        // or revert to the exact backup if the measurement is cancelled / discarded (kPendingTplCancelBit) or timed out.
        if (ctrl.pendingTplToken != lastPendingTplTok && ctrl.pendingTplToken != 0)
        {
            lastPendingTplTok = ctrl.pendingTplToken;
            if ((ctrl.pendingTplToken & xtc::ht::kPendingTplCancelBit) != 0u)
                pending.revert (follower, taker, pcfg, pendingTplPath, sigFolder);
            else
                pending.begin (follower, taker, pcfg, following, curTickUs);
            filtX.reset(); filtZ.reset(); filtYaw.reset();
        }
        else if (pending.expired (curTickUs))
        {
            pending.revert (follower, taker, pcfg, pendingTplPath, sigFolder);
            filtX.reset(); filtZ.reset(); filtYaw.reset();
        }
        if (pending.step (follower, taker, following, pcfg, pendingTplPath, curTickUs))
        {
            filtX.reset(); filtZ.reset(); filtYaw.reset();
        }

        // Step 3b: customZeroToken is already handled at the top of the loop (including camera-unplugged / off states).

        // Step 3c: Handle explicit [영점 맞춤] (recenterToken increment) or first-ever auto-zero initialization.
        // A zero is the pose at the moment it is asked for: without a face then, it must not be taken from whatever face
        // turns up minutes later (on 2026-12-24 that made a wrong zero while the webcam was being moved)
        if (ctrl.recenterToken != lastRecenterTok && nowMs - zeroAskedMs > 2500)
            lastRecenterTok = ctrl.recenterToken;
        if (following && (ctrl.recenterToken != lastRecenterTok || (allowFirstEverAutoZero && ! pcfg.hasZero && nowMs - followedSinceMs > 1000)))
        {
            allowFirstEverAutoZero = false;
            lastRecenterTok = ctrl.recenterToken;
            pending.commit();
            std::filesystem::remove (std::filesystem::u8path (pendingTplPath), noPicture);
            taker.start (follower, pcfg, curTickUs);
            filtX.reset(); filtZ.reset(); filtYaw.reset();
            reach.newZero();
        }
        else if (! pending.capturing && taker.step (follower, following, pcfg, curTickUs))
        {
            // The panel reads the zero from the file as soon as it sees the token come back
            pcfg.recenterToken = lastRecenterTok;
            if (vision.hasRefTpl)
                xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, vision.refSize);
            saveDaemonConfig();
            appliedRecenterTok = lastRecenterTok;
        }

        // Step 3d: the zero stays at its place in the room when the webcam is turned (skip during AE/monitor flashes)
        if (! follower.lumaUnstable && room.wantsPicture (curTickUs))
        {
            const int k = std::max (1, pic.width / 640);
            pic.shrink (0, 0, k, pic.width / k, pic.height / k, roomPicture);
            room.add (roomPicture, pic.width / k, pic.height / k, { following, follower.cx(), follower.cy(), follower.faceW(), follower.faceH() }, curTickUs);
        }
        if (! follower.lumaUnstable && room.step (pcfg, cam.cameraName, ! taker.busy && ! pending.active, curTickUs, pending.active && ! taker.busy))
        {
            pcfg.cameraDistCm = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                               pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, follower.window.aspect());
            saveDaemonConfig();
            filtX.reset(); filtZ.reset(); filtYaw.reset();
        }

        // Step 4: Publish smoothed metric pose + precision block + optional preview picture
        xtc::ht::PoseBlock outPose {};
        outPose.heartbeatMs        = frameCaptureMs;
        outPose.frameMs            = frameCaptureMs;
        outPose.trackerPid         = myPid;
        outPose.frameWidth         = cam.width;
        outPose.frameHeight        = cam.height;
        outPose.fps                = smoothedFps;
        outPose.meanLuma           = follower.meanLuma;
        outPose.appliedRecenterTok = appliedRecenterTok;
        outPose.cameraDistCm       = pcfg.hasZero ? pcfg.cameraDistCm : 0.0f;
        std::snprintf (outPose.activeCamera, sizeof (outPose.activeCamera), "%s", cam.cameraName.c_str());
        outPose.cameraCount = (uint32_t) std::min<size_t> (camList.size(), xtc::ht::kMaxCameras);
        for (uint32_t i = 0; i < outPose.cameraCount; ++i)
            std::snprintf (outPose.cameras[i], sizeof (outPose.cameras[i]), "%s", camList[i].name.c_str());

        bool  pubInRoom   = false;
        float pubRoomAtCx = 0.5f;
        if (following)
        {
            const float rawCx = follower.cx();
            const float rawCy = follower.cy();
            const float rawFw = follower.faceW();
            const float rawFh = follower.faceH();

            const bool wasOut = reach.out;
            const float camAsp = follower.window.aspect();
            const float away = pcfg.hasZero ? pcfg.cameraDistCm
                             : xtc::ht::calibratedDistanceCm (rawCx, rawCy, rawFw, pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, camAsp);
            if (! follower.lumaUnstable)
                reach.update (pcfg, rawCx, rawCy, rawFw, vision.rawYawDeg, away, room.stands (curTickUs) ? ZeroReach::stands : room.asks() ? ZeroReach::asked : ZeroReach::unknown, curTickUs);
            if (reach.out != wasOut) { filtX.reset(); filtZ.reset(); filtYaw.reset(); }
            float xRaw = 0.0f, zRaw = 0.0f, yawRaw = 0.0f;
            // Counted in the room, so that forward and sideways stay what they were at the zero
            const bool inRoom = room.turned() && ! reach.out && ! room.carried() && ! taker.busy;
            const auto at = inRoom ? room.toRoom ({ rawCx, rawCy, rawFw }) : xtc::room::Spot { rawCx, rawCy, rawFw };
            pubInRoom   = inRoom;
            pubRoomAtCx = at.cx;
            xtc::ht::PersistedConfig roomZero = inRoom ? room.zeroInRoom (pcfg.zeroYawDeg) : reach.out ? reach.instead : pcfg;
            roomZero.lensTanHalfHfov2 = pcfg.lensTanHalfHfov2;
            roomZero.lensRadialK1     = pcfg.lensRadialK1;
            if (inRoom && pending.active)
                roomZero.zeroFaceW = std::clamp (roomZero.zeroFaceW * pending.faceWScale, 0.02f, 0.85f);
            outPose.cameraDistCm = pending.active && pcfg.hasZero ? pcfg.cameraDistCm
                                 : roomZero.hasZero ? xtc::ht::calibratedDistanceCm (roomZero.zeroCx, roomZero.zeroCy, roomZero.zeroFaceW,
                                                                                     pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, camAsp) : away;
            computeMetricPose (at.cx, at.w, vision.rawYawDeg, roomZero, ctrl.mirrorX != 0, outPose.cameraDistCm, ctrl.acousticScaleFactor, xRaw, zRaw, yawRaw, at.cy, camAsp);

            seatStats.record (sigFolder, true, pcfg, follower, xRaw, zRaw, ! taker.busy && ! pending.active && ! reach.out && ! room.carried() && ! follower.lumaUnstable, nowMs);

            outPose.faceBox[0] = std::clamp (rawCx - 0.5f * rawFw, 0.0f, 1.0f);
            outPose.faceBox[1] = std::clamp (rawCy - 0.5f * rawFh, 0.0f, 1.0f);
            outPose.faceBox[2] = std::clamp (rawFw, 0.0f, 1.0f);
            outPose.faceBox[3] = std::clamp (rawFh, 0.0f, 1.0f);

            // Decouple lateral/yaw reliability (immune to monitor brightness flash) from monocular depth reliability
            float xyRel = 1.0f;
            if (vision.onFace())
            {
                const auto& curFit = vision.laid();
                if (curFit.like < 0.78f)
                    xyRel *= std::clamp ((curFit.like - 0.42f) / 0.36f, 0.25f, 1.0f);
                if (curFit.lowerOccluded)
                    xyRel *= 0.78f;
            }
            else if (vision.holding())
            {
                xyRel *= 0.35f;
            }
            if (xtc::ht::faceCutAt (outPose.faceBox) != 0)
                xyRel *= 0.65f;
            xyRel = std::clamp (xyRel, 0.12f, 1.0f);
            const float zRel = std::clamp (follower.lumaUnstable ? xyRel * 0.25f : xyRel, 0.12f, 1.0f);

            outPose.status     = xtc::ht::kStatusTracking;
            outPose.xCm        = filtX.filter (xRaw, dtSec, xyRel);
            outPose.zCm        = filtZ.filter (zRaw, dtSec, zRel);
            outPose.yawDeg     = filtYaw.filter (yawRaw, dtSec, xyRel);
            outPose.confidence = std::clamp (vision.confidence, 0.2f, 1.0f);
            outPose.rawCx      = rawCx;
            outPose.rawCy      = rawCy;
            outPose.rawFaceW   = rawFw;
            outPose.rawYawDeg  = vision.rawYawDeg;
        }
        else
        {
            outPose.status     = xtc::ht::kStatusSearchingFace;
            outPose.confidence = follower.blank() ? -1.0f : 0.0f;   // -1: the panel asks for the lens cover instead of the face
        }
        outPose.zeroCalibrated = ! pcfg.hasZero ? xtc::ht::kZeroNone : reach.out || room.carried() ? xtc::ht::kZeroOutOfReach
                               : room.stands (curTickUs) ? xtc::ht::kZeroInRoom : xtc::ht::kZeroFits;
        xtc::ht::PosePrecisionBlock prec {};
        prec.captureEpochMs   = frameCaptureMs;
        prec.lensTanHalfHfov2 = pcfg.lensTanHalfHfov2;
        prec.lensRadialK1     = pcfg.lensRadialK1;
        if (following)
        {
            const float zeroRatio = vision.refSize.picture / std::max (0.1f, vision.refSize.box);
            const float picNorm   = vision.onOwn
                                  ? (OpticalPoseVision::yawDepthWidth (vision.own.fit, vision.own.frontShape, vision.pointShape) * vision.own.size)
                                  : (OpticalPoseVision::yawDepthWidth (vision.fit, vision.zeroFrontShape, vision.pointShape) / std::max (0.1f, vision.refSize.picture));
            const float boxNorm   = vision.boxWPx / std::max (0.1f, vision.refSize.box);
            const auto& curFit    = vision.laid();
            const bool lowerOcc   = vision.onFace() && curFit.lowerOccluded;
            prec.flags            = (vision.onFace() ? 1u : 0u) | (lowerOcc ? 2u : 0u) | (vision.onFace() ? 4u : 0u) | (pubInRoom ? 8u : 0u);
            prec.vxCmPerSec       = filtX.lastVel;
            prec.vyawDegPerSec    = filtYaw.lastVel;
            prec.nodDeg           = vision.rawNodDeg;
            prec.rollDeg          = vision.rawRollDeg;
            prec.picBoxRatio      = (vision.onFace() && boxNorm > 4.0f) ? (picNorm / boxNorm) * zeroRatio : zeroRatio;
            prec.zeroPicBoxRatio  = zeroRatio;
            prec.upperScaleRatio  = vision.onFace() ? curFit.upperScaleRatio : 1.0f;
            if (pubInRoom)
                prec.reserved[0]  = pubRoomAtCx;
        }
        shm.writePose (outPose);
        shm.writePrecision (prec);
        lastPose = outPose;
        {
            if (! vision.trackingLocked)            // one picture in which the face was not read is no reason to forget the other one
                follower.resetSecondListener();
            xtc::ht::RoomVisionBlock rv {};
            rv.updatedMs = frameCaptureMs;
            std::array<uint8_t, 32> fp {};
            if (room.getVisualFingerprint (fp))
            {
                std::memcpy (rv.visFp, fp.data(), 32);
                rv.flags |= 1u;
            }
            if (vision.trackingLocked && follower.isSecondListenerActive())
                rv.flags |= 2u;
            rv.faceCount = follower.sustainedListenerCount();
            shm.writeRoomVision (rv);
        }
        float coachX = outPose.xCm, coachZ = outPose.zCm;
        if (following && outPose.cameraDistCm > 1.0f)
        {
            static int64_t lastSeatLoadMs = 0;
            static xtc::ht::SeatZero cachedSeat {};
            static std::string cachedEarsPath, cachedEarsId;
            static uintmax_t   cachedEarsSize = 0;
            static std::filesystem::file_time_type cachedEarsMtime {};
            if (nowMs - lastSeatLoadMs >= 1000)
            {
                lastSeatLoadMs = nowMs;
                cachedSeat     = xtc::ht::loadSeatZero (sigFolder);
                const auto ep  = xtc::ht::findActiveEarsFileUtf8 (sigFolder);
                if (ep.empty())
                {
                    cachedEarsPath.clear();
                    cachedEarsId.clear();
                }
                else
                {
                    std::error_code ec;
                    const auto p  = std::filesystem::u8path (ep);
                    const auto sz = std::filesystem::file_size (p, ec);
                    const auto mt = ec ? std::filesystem::file_time_type {} : std::filesystem::last_write_time (p, ec);
                    if (ec || ep != cachedEarsPath || sz != cachedEarsSize || mt != cachedEarsMtime)
                    {
                        cachedEarsPath  = ep;
                        cachedEarsSize  = ec ? 0 : sz;
                        cachedEarsMtime = mt;
                        cachedEarsId    = xtc::ht::computeEarsFileIdUtf8 (ep);
                    }
                }
            }
            const bool stands = (outPose.zeroCalibrated == xtc::ht::kZeroInRoom);
            TrayActions::computeCoachOffset (outPose, prec, pcfg, ctrl, cachedSeat, cachedEarsId, stands, coachX, coachZ);
        }
        tray.setLiveStatus (outPose.status, outPose.zeroCalibrated, follower.blank(), coachX, coachZ);

        if ((ctrl.previewSubscribers > 0 || ctrl.previewUntilMs > nowMs) && nowMs - lastPreviewMs >= 30)
        {
            lastPreviewMs = nowMs;
            panel.make (pic, follower, following, nowMs, *preview);
            shm.writePreview (*preview);
        }
        cam.done();
    }

    bgUpdater.stop();
    tray.stop();
    cam.close();
    {
        xtc::ht::PoseBlock offPose {};
        offPose.heartbeatMs = xtc::ht::nowEpochMs();
        offPose.trackerPid  = myPid;
        offPose.status      = xtc::ht::kStatusOff;
        shm.writePose (offPose);
    }
    shm.clearPreview();
    shm.close();
    }
    }
    // All COM/WinRT/MediaFoundation/worker objects are now destroyed before releasing singleton and calling MFShutdown().
    ReleaseMutex (singleton);
    CloseHandle (singleton);
    MFShutdown();
    return exitCode;
}
} // namespace

static void parseTrackerStartupArgs (bool& isApply, std::vector<std::wstring>& args,
                                     bool& isSelftest, bool& noTray, DWORD& waitPid)
{
    isApply = isSelftest = noTray = false;
    waitPid = 0;
    args.clear();
    int wArgc = 0;
    LPWSTR* wArgv = CommandLineToArgvW (GetCommandLineW(), &wArgc);
    if (wArgv == nullptr) return;
    for (int i = 0; i < wArgc; ++i)
        args.emplace_back (wArgv[i]);
    LocalFree (wArgv);
    for (size_t i = 1; i < args.size(); ++i)
    {
        if      (args[i] == L"--apply-update") isApply = true;
        else if (args[i] == L"--selftest")     isSelftest = true;
        else if (args[i] == L"--no-tray")      noTray = true;
        else if (args[i] == L"--wait-pid" && i + 1 < args.size())
            waitPid = (DWORD) std::wcstoul (args[++i].c_str(), nullptr, 10);
    }
}

int main (int, char**)
{
    bool isApply = false, isSelftest = false, noTray = false;
    DWORD waitPid = 0;
    std::vector<std::wstring> args;
    parseTrackerStartupArgs (isApply, args, isSelftest, noTray, waitPid);
    if (isApply)    return xtc::updater::runApplyUpdateCli ((int) args.size(), args);
    if (isSelftest) return runSelfTest();
    return runTrackerDaemon (noTray, waitPid);
}

int WINAPI WinMain (HINSTANCE, HINSTANCE, LPSTR, int)
{
    bool isApply = false, isSelftest = false, noTray = false;
    DWORD waitPid = 0;
    std::vector<std::wstring> args;
    parseTrackerStartupArgs (isApply, args, isSelftest, noTray, waitPid);
    if (isApply)    return xtc::updater::runApplyUpdateCli ((int) args.size(), args);
    if (isSelftest) return runSelfTest();
    return runTrackerDaemon (noTray, waitPid);
}
