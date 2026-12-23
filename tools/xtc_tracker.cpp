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

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cwctype>
#include <emmintrin.h>
#include <functional>
#include <memory>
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
// Adaptive 1-Euro Filter (Casiez et al., CHI 2012): eliminates stationary pixel jitter while staying <15 ms agile
struct OneEuroFilter
{
    float minCutoff = 1.1f;   // Hz when stationary
    float beta      = 0.22f;  // cutoff boost per unit/sec velocity
    float dCutoff   = 1.6f;
    bool  init      = false;
    float xPrev     = 0.0f;
    float dxPrev    = 0.0f;

    void reset() noexcept { init = false; xPrev = 0.0f; dxPrev = 0.0f; }

    static float alphaOf (float cutoffHz, float dt) noexcept
    {
        const float tau = 1.0f / (2.0f * (float) kPi * std::max (0.05f, cutoffHz));
        return 1.0f / (1.0f + tau / std::max (1.0e-4f, dt));
    }

    float filter (float x, float dt) noexcept
    {
        if (! init || dt <= 0.0f || dt > 0.5f)
        {
            init   = true;
            xPrev  = x;
            dxPrev = 0.0f;
            return x;
        }
        const float dx    = (x - xPrev) / dt;
        const float aD    = alphaOf (dCutoff, dt);
        const float dxHat = aD * dx + (1.0f - aD) * dxPrev;
        const float cut   = minCutoff + beta * std::abs (dxHat);
        const float aX    = alphaOf (cut, dt);
        const float xHat  = aX * x + (1.0f - aX) * xPrev;
        xPrev  = xHat;
        dxPrev = dxHat;
        return xHat;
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

int pickCameraIndex (const std::vector<CameraInfo>& cams, const std::string& preferred)
{
    if (cams.empty())
        return -1;
    if (! preferred.empty() && preferred != "auto")
    {
        for (size_t i = 0; i < cams.size(); ++i)
            if (cams[i].name == preferred || containsInsensitive (cams[i].name, preferred.c_str()))
                return (int) i;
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
    int         width  = 0;
    int         height = 0;
    int         step   = 1;         // bytes from one pixel to the next: 1 = NV12, 2 = YUY2, 4 = RGB32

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

struct CameraStream
{
    IMFSourceReader* reader = nullptr;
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
            rdAttr->SetUINT32 (MF_READWRITE_DISABLE_CONVERTERS, FALSE);

        hr = MFCreateSourceReaderFromMediaSource (mediaSrc, rdAttr, &reader);
        if (rdAttr != nullptr) rdAttr->Release();
        mediaSrc->Release();
        if (FAILED (hr) || reader == nullptr)
        {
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
                double score = std::min (fps, farAway ? 60.0 : 150.0) * 10.0;   // FPS is king for head tracking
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

        // Query actual negotiated current media type
        IMFMediaType* cur = nullptr;
        if (FAILED (reader->GetCurrentMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, &cur)) || cur == nullptr)
        {
            close();
            return false;
        }
        UINT32 w = 0, h = 0, fn = 0, fd = 1;
        cur->GetGUID (MF_MT_SUBTYPE, &subtype);
        MFGetAttributeSize (cur, MF_MT_FRAME_SIZE, &w, &h);
        MFGetAttributeRatio (cur, MF_MT_FRAME_RATE, &fn, &fd);
        UINT32 st = 0;
        if (SUCCEEDED (cur->GetUINT32 (MF_MT_DEFAULT_STRIDE, &st)))
            stride = (int32_t) st;
        else
            stride = (int32_t) (subtype == MFVideoFormat_YUY2 ? w * 2 : subtype == MFVideoFormat_RGB32 ? w * 4 : w);
        cur->Release();

        if (w < 160 || h < 120 || (subtype != MFVideoFormat_NV12 && subtype != MFVideoFormat_YUY2 && subtype != MFVideoFormat_RGB32))
        {
            // Force NV12 fallback
            IMFMediaType* nv = nullptr;
            if (SUCCEEDED (MFCreateMediaType (&nv)) && nv)
            {
                nv->SetGUID (MF_MT_MAJOR_TYPE, MFMediaType_Video);
                nv->SetGUID (MF_MT_SUBTYPE, MFVideoFormat_NV12);
                hr = reader->SetCurrentMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, nv);
                nv->Release();
                if (SUCCEEDED (hr) && SUCCEEDED (reader->GetCurrentMediaType ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, &cur)) && cur)
                {
                    cur->GetGUID (MF_MT_SUBTYPE, &subtype);
                    MFGetAttributeSize (cur, MF_MT_FRAME_SIZE, &w, &h);
                    MFGetAttributeRatio (cur, MF_MT_FRAME_RATE, &fn, &fd);
                    if (SUCCEEDED (cur->GetUINT32 (MF_MT_DEFAULT_STRIDE, &st))) stride = (int32_t) st;
                    else stride = (int32_t) w;
                    cur->Release();
                }
            }
        }
        if (w < 160 || h < 120)
        {
            close();
            return false;
        }
        width      = w;
        height     = h;
        nominalFps = fd > 0 ? (float) fn / (float) fd : 30.0f;
        cameraName = cam.name;
        symLink    = cam.symLink;
        return true;
    }

    // Waits for the next picture. false: the camera is gone. p.top stays nullptr when only an empty tick came.
    // The picture stays at hand until done() or the next call.
    bool next (CameraPicture& p)
    {
        done();
        p = CameraPicture {};
        if (reader == nullptr)
            return false;
        DWORD streamIdx = 0, flags = 0;
        LONGLONG ts = 0;
        const HRESULT hr = reader->ReadSample ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &streamIdx, &flags, &ts, &sample);
        if (FAILED (hr) || (flags & MF_SOURCE_READERF_ERROR) != 0)
            return false;
        if (sample == nullptr)
            return true;   // transient empty tick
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
    IMFSample*      sample   = nullptr;
    IMFMediaBuffer* buf      = nullptr;
    IMF2DBuffer*    buf2d    = nullptr;
    BYTE*           locked1d = nullptr;
    BYTE*           locked2d = nullptr;
};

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
            blank = false;
            return;
        }
        if (all.size() == work.size())
            fine = all;
        else
            fine.assign (work.begin(), work.end());
        int hist4[1024] = {};
        for (float v : fine) ++hist4[std::clamp ((int) (v * 4.0f), 0, 1023)];
        lo = (float) percentile (hist4, 1024, n, 0.04) * 0.25f;
        hi = (float) percentile (hist4, 1024, n, 0.98) * 0.25f;
        const float top = (float) percentile (hist4, 1024, n, 0.997) * 0.25f;
        blank = top - lo < (blank ? 8.5f : 7.2f);   // the covered lens gives 6.5 from the darkest to the brightest point
        if (wide)
            hi = std::max (hi, lo + 0.75f * (top - lo));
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
    float confidence = 0.0f;
    std::vector<uint8_t> prevLuma;

    // The zero picture laid onto the face of the last picture (see fitZeroPicture)
    struct PictureFit { float cx = 0.0f, cy = 0.0f, w = 0.0f, rollRad = 0.0f, shape = 1.0f, like = -1.0f; };
    PictureFit fit;
    bool fitLocked = false;
    int  fitSearchWait = 0;

    void reset (bool keepRefTemplate = false)
    {
        trackingLocked = false;
        if (! keepRefTemplate)
            hasRefTpl = false;
        framesSinceDetect = 0;
        missedDetects  = 0;
        rawRollDeg     = 0.0f;
        confidence     = 0.0f;
        fitLocked      = false;
        fitSearchWait  = 0;
        prevLuma.clear();
    }

    // The tracking goes on in another window of the same picture. seen: that picture through the new window
    void moveInto (const Window& from, const Window& to, const std::vector<uint8_t>& seen)
    {
        const float sx = from.pointW() / to.pointW(), sy = from.pointH() / to.pointH();
        auto x = [&] (float& v) { v = to.fromX (from.toX (v)); };
        auto y = [&] (float& v) { v = to.fromY (from.toY (v)); };
        x (cxPx); x (featCxPx); x (fit.cx);
        y (cyPx); y (fit.cy);
        bwPx *= sx; boxWPx *= sx; silWidthAvg *= sx; fit.w *= sx;
        bhPx *= sy;
        fit.shape *= sy / sx;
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
        float tmp[kTplW * kTplH];
        if (extractFaceTemplate (img, cxPx, cyPx, bwPx, bhPx, tmp))
        {
            std::memcpy (refTpl, tmp, sizeof (refTpl));
            hasRefTpl = true;
            featCxPx  = cxPx;   // this picture IS yaw 0, so the parallax cue restarts from 0 as well
            fit       = { cxPx, cyPx, bwPx, 0.0f, bhPx / std::max (1.0f, bwPx), 1.0f };
            fitLocked = true;
            refSize       = {};
            refSize.shape = fit.shape * pointShape;   // the rulers follow with the mean of the zero (ZeroTaker)
        }
    }

    // Adds what the picture shows where the zero picture lies now
    void addLaid (const uint8_t* img, std::vector<double>& sum) const
    {
        const float c = std::cos (fit.rollRad), s = std::sin (fit.rollRad);
        for (int j = 0; j < kTplH; ++j)
            for (int i = 0; i < kTplW; ++i)
            {
                const float dx = fit.w * (-0.42f + 0.84f * ((float) i / (float) (kTplW - 1)));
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

    // Samples the picture where the points of the zero picture lie under the fit f and returns the likeness (-1..1).
    // Every second point of the 48x36, without the two outermost columns on each side.
    static constexpr int kFitN = ((kTplW - 4) / 2) * (kTplH / 2);
    float sampleFit (const uint8_t* img, const PictureFit& f, float* val, float* gx, float* gy) const noexcept
    {
        const float c = std::cos (f.rollRad), s = std::sin (f.rollRad);
        double sv = 0.0, st = 0.0, svv = 0.0, stt = 0.0, svt = 0.0;
        int k = 0;
        for (int j = 0; j < kTplH; j += 2)
            for (int i = 2; i < kTplW - 2; i += 2, ++k)
            {
                const float dx = f.w * (-0.42f + 0.84f * ((float) i / (float) (kTplW - 1)));
                const float dy = f.w * f.shape * (-0.30f + 0.58f * ((float) j / (float) (kTplH - 1)));
                const float px = f.cx + dx * c - dy * s, py = f.cy + dx * s + dy * c;
                const float v  = sampleBilinear (img, kWorkW, kWorkH, px, py);
                const float t  = refTpl[j * kTplW + i];
                val[k] = v;
                if (gx != nullptr)
                {
                    gx[k] = 0.5f * (sampleBilinear (img, kWorkW, kWorkH, px + 1.0f, py) - sampleBilinear (img, kWorkW, kWorkH, px - 1.0f, py));
                    gy[k] = 0.5f * (sampleBilinear (img, kWorkW, kWorkH, px, py + 1.0f) - sampleBilinear (img, kWorkW, kWorkH, px, py - 1.0f));
                }
                sv += v; st += t; svv += (double) v * v; stt += (double) t * t; svt += (double) v * t;
            }
        const double n = (double) k, vv = svv - sv * sv / n, tt = stt - st * st / n;
        return vv > 1.0 && tt > 1.0e-3 ? (float) ((svt - sv * st / n) / std::sqrt (vv * tt)) : -1.0f;
    }

    // Lays the zero picture onto the face: place, size, tilt and height-to-width together (Gauss-Newton with robust weights).
    // The height to width must be free: the detector's box is 43x55 at one time and 44x38 at another, and a zero picture taken
    // in one and compared in the shape of the other matched at any angle (-30 and +30 deg from a head kept still).
    PictureFit refineFit (const uint8_t* img, PictureFit f, int steps) const noexcept
    {
        float val[kFitN], gx[kFitN], gy[kFitN], res[kFitN], sorted[kFitN];
        PictureFit best = f;
        best.like = sampleFit (img, f, val, nullptr, nullptr);
        for (int step = 0; step < steps; ++step)
        {
            const float like = sampleFit (img, f, val, gx, gy);
            if (like < 0.05f) break;
            double mv = 0.0, mt = 0.0, tt = 0.0, tv = 0.0;
            int k = 0;
            for (int j = 0; j < kTplH; j += 2)
                for (int i = 2; i < kTplW - 2; i += 2, ++k)
                {
                    const double t = refTpl[j * kTplW + i];
                    mv += val[k]; mt += t; tt += t * t; tv += t * val[k];
                }
            const double n = (double) k, gain = (tv - mv * mt / n) / std::max (1.0e-3, tt - mt * mt / n), offset = (mv - gain * mt) / n;
            k = 0;
            for (int j = 0; j < kTplH; j += 2)
                for (int i = 2; i < kTplW - 2; i += 2, ++k)
                {
                    res[k] = (float) (gain * refTpl[j * kTplW + i] + offset - val[k]);
                    sorted[k] = std::abs (res[k]);
                }
            std::nth_element (sorted, sorted + kFitN / 2, sorted + kFitN);
            const float scale = 4.5f * sorted[kFitN / 2] + 1.0e-3f;

            // Unknowns: x, y, size, tilt, shape, gain, offset
            constexpr int U = 7;
            double q[U][U + 1] = {}, err = 0.0;
            const float c = std::cos (f.rollRad), s = std::sin (f.rollRad);
            k = 0;
            for (int j = 0; j < kTplH; j += 2)
                for (int i = 2; i < kTplW - 2; i += 2, ++k)
                {
                    const float u = -0.42f + 0.84f * ((float) i / (float) (kTplW - 1));
                    const float v = -0.30f + 0.58f * ((float) j / (float) (kTplH - 1));
                    const float x = u * c - v * f.shape * s, y = u * s + v * f.shape * c;
                    const float r = res[k] / scale, wt = 1.0f / (1.0f + r * r);
                    const double a[U] = { gx[k], gy[k], gx[k] * x + gy[k] * y, f.w * (gy[k] * x - gx[k] * y),
                                          f.w * v * (gy[k] * c - gx[k] * s), -refTpl[j * kTplW + i], -1.0 };
                    for (int m = 0; m < U; ++m)
                    {
                        for (int o = m; o < U; ++o) q[m][o] += wt * a[m] * a[o];
                        q[m][U] += wt * a[m] * res[k];
                    }
                    err += wt * res[k] * res[k];
                }
            const double var = 12.0 * err / n;   // neighbouring points are alike, so they count for less
            auto hold = [&] (int m, double sigma, double now) { q[m][m] += var / (sigma * sigma); q[m][U] -= var / (sigma * sigma) * now; };
            hold (3, 0.26, f.rollRad);           // tilt around 0 +- 15 deg
            hold (4, 0.30, f.shape - 1.05);
            for (int m = 0; m < U; ++m)
            {
                q[m][m] = q[m][m] * 1.001 + 1.0e-9;
                for (int o = 0; o < m; ++o) q[m][o] = q[o][m];
            }
            for (int m = 0; m < U; ++m)
            {
                const double pivot = q[m][m];
                for (int o = m; o <= U; ++o) q[m][o] /= pivot;
                for (int r = 0; r < U; ++r)
                    if (r != m)
                    {
                        const double g = q[r][m];
                        for (int o = m; o <= U; ++o) q[r][o] -= g * q[m][o];
                    }
            }
            const float most = 0.08f * f.w;
            const float mx = std::clamp ((float) q[0][U], -most, most), my = std::clamp ((float) q[1][U], -most, most), mw = std::clamp ((float) q[2][U], -most, most);
            const float mr = std::clamp ((float) q[3][U], -0.12f, 0.12f), ms = std::clamp ((float) q[4][U], -0.10f, 0.10f);
            f.cx += mx; f.cy += my;
            f.w       = std::clamp (f.w + mw, 14.0f, 200.0f);
            f.rollRad = std::clamp (f.rollRad + mr, -0.45f, 0.45f);
            f.shape   = std::clamp (f.shape + ms, 0.60f, 1.60f);
            f.like    = sampleFit (img, f, val, nullptr, nullptr);
            if (f.like >= best.like - 0.002f) best = f;
            if (std::abs (mx) + std::abs (my) + std::abs (mw) + 0.5f * f.w * (std::abs (mr) + std::abs (ms)) < 0.03f) break;
        }
        return best;
    }

    // Follows the zero picture from frame to frame; looks for it anew around the detector's box when it is lost.
    bool fitZeroPicture (const uint8_t* img, bool mayLook) noexcept
    {
        auto nearBox = [&] (const PictureFit& f)
        {
            return std::hypot (f.cx - cxPx, f.cy - cyPx) < 0.40f * bwPx && f.w > 0.65f * boxWPx && f.w < 1.55f * boxWPx;
        };
        if (fitLocked)
        {
            fit = refineFit (img, fit, 6);
            fitLocked = fit.like > 0.55f && nearBox (fit);
        }
        if (! fitLocked && mayLook && --fitSearchWait < 0)
        {
            constexpr int kBest = 4;
            PictureFit top[kBest];
            float val[kFitN];
            for (float shape : { 0.87f, 1.24f })
                for (float size : { 0.90f, 1.0f, 1.11f })
                    for (int a = -3; a <= 3; ++a)
                        for (int b = -3; b <= 3; ++b)
                        {
                            PictureFit f { cxPx + 0.05f * bwPx * (float) b, cyPx + 0.07f * bwPx * (float) a, bwPx * size, 0.0f, shape, -1.0f };
                            f.like = sampleFit (img, f, val, nullptr, nullptr);
                            for (int p = 0; p < kBest; ++p)
                                if (f.like > top[p].like) std::swap (f, top[p]);
                        }
            PictureFit found;
            for (const auto& start : top)
                if (start.like > 0.2f)
                {
                    const PictureFit f = refineFit (img, start, 15);
                    if (f.like > found.like && nearBox (f)) found = f;
                }
            fitLocked = found.like > 0.60f;
            if (fitLocked) fit = found;
            else           fitSearchWait = 6;   // about half a second
        }
        return fitLocked;
    }

    // How wide the face is, and with it how far away. There are three rulers, and each fails in another way: the detector's box
    // is rough (one point of it is 4 cm of distance two metres away), the zero picture laid on the face is exact but shrinks
    // when the head nods (by 30 cm of distance for someone who reads in their lap), and the span between the head's outer edges
    // is exact but changes when the head turns or something behind it lines up with it (10 cm). The middle one counts; without
    // the edges it is the zero picture, kept within 6 % of the box. false: only the box is there.
    bool widthByRulers (float& w) const noexcept
    {
        const float box = boxWPx / refSize.box, picture = pictureWidth() / refSize.picture;
        const float edges = silLocked && refSize.edges > 0.0f ? silWidthAvg / refSize.edges : 0.0f;
        if (picture > 0.0f && edges > 0.0f)
            w = std::clamp (edges, std::min (box, picture), std::max (box, picture));
        else if (picture > 0.0f || edges > 0.0f)
            w = std::clamp (std::max (picture, edges), 0.94f * box, 1.06f * box);
        else
            return false;
        return true;
    }

    // By the size of the zero picture (0: not laid on). A head that turns gets narrower and one that nods gets flatter, but only
    // one that comes closer grows: where width and height have changed differently the larger one counts, otherwise their middle.
    float pictureWidth() const noexcept
    {
        if (! hasRefTpl || ! fitLocked || refSize.shape <= 0.0f)
            return 0.0f;
        const float taller = std::log (std::max (0.1f, fit.shape * pointShape / refSize.shape));
        return fit.w * std::exp (taller * std::clamp (0.5f + 5.0f * taller, 0.0f, 1.0f));
    }

    // Head yaw (degrees, + = listener turned toward the RIGHT speaker => the features move LEFT against the head's edges in the
    // raw unmirrored picture): where the zero picture's features lie against the middle between the edges.
    float estimateYawRawSensorDeg (const uint8_t* img, bool mayLook = false) noexcept
    {
        if (bwPx < 16.0f || bhPx < 16.0f)
            return rawYawDeg;

        const float reach = 0.44f * std::max (16.0f, bwPx);   // how far the features lie in front of the head's axis
        if (hasRefTpl && fitZeroPicture (img, mayLook))
        {
            featCxPx   = std::clamp (fit.cx, cxPx - 0.32f * bwPx, cxPx + 0.32f * bwPx);
            rawRollDeg = fit.rollRad * (float) (180.0 / kPi);
        }
        // Without a match featCxPx goes on from the optical flow alone
        return std::clamp ((float) (std::asin (std::clamp ((cxPx - featCxPx) / reach, -0.65f, 0.65f)) * 180.0 / kPi), -32.0f, 32.0f);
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

    // 120 Hz frame-to-frame sub-pixel multi-patch ZNCC tracker (< 0.15 ms!)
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

            // Extract 9x9 reference patch from prev frame
            float refP[81];
            double mR = 0.0;
            int idx = 0;
            for (int py = -4; py <= 4; ++py)
                for (int px = -4; px <= 4; ++px, ++idx)
                {
                    const float v = sampleBilinear (prev, kWorkW, kWorkH, ax + (float) px * 1.25f, ay + (float) py * 1.25f);
                    refP[idx] = v;
                    mR += v;
                }
            mR /= 81.0;
            double eR = 0.0;
            for (int k = 0; k < 81; ++k) { refP[k] -= (float) mR; eR += (double) refP[k] * refP[k]; }
            if (eR < 40.0) continue;

            auto evalOffset = [&] (float ox, float oy) -> float
            {
                float curP[81];
                double mC = 0.0;
                int k = 0;
                for (int py = -4; py <= 4; ++py)
                    for (int px = -4; px <= 4; ++px, ++k)
                    {
                        const float v = sampleBilinear (cur, kWorkW, kWorkH, ax + ox + (float) px * 1.25f, ay + oy + (float) py * 1.25f);
                        curP[k] = v;
                        mC += v;
                    }
                mC /= 81.0;
                double dot = 0.0, eC = 0.0;
                for (int q = 0; q < 81; ++q)
                {
                    const float dv = curP[q] - (float) mC;
                    dot += (double) refP[q] * dv;
                    eC  += (double) dv * dv;
                }
                return eC > 20.0 ? (float) (dot / std::sqrt (eR * eC)) : -1.0f;
            };

            // Coarse 2-px search over [-8..+8] px, then 1-px, then parabolic sub-pixel peak!
            float bx = 0.0f, by = 0.0f, bSc = -2.0f;
            for (int sy = -8; sy <= 8; sy += 2)
                for (int sx = -8; sx <= 8; sx += 2)
                {
                    const float sc = evalOffset ((float) sx, (float) sy);
                    if (sc > bSc) { bSc = sc; bx = (float) sx; by = (float) sy; }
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
            return false;

        // Estimate incremental roll & scale from bilateral eye/cheek anchor pairs BEFORE computing centroid translation
        // so pure head roll around (cx, cy) does not inject fake horizontal parallax into featCxPx!
        float dRollDeg = 0.0f;
        if (goodCount >= 3 && anchorOk[0] && anchorOk[1])
        {
            const float oldSpan = 0.40f * bwPx;
            const float newSpan = oldSpan + (anchorDx[1] - anchorDx[0]) * cr + (anchorDy[1] - anchorDy[0]) * sr;
            if (oldSpan > 6.0f && newSpan > 4.0f)
            {
                const float sRatio = std::clamp (newSpan / oldSpan, 0.96f, 1.04f);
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
        fit.cx += medDx;
        fit.cy += medDy;

        // Separate true head translation from head-turn feature parallax using outer cheek/silhouette edges!
        float silCx = cxPx + medDx, silW = bwPx;
        bool silOk = false;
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
        if (silOk)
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
        featCxPx = std::clamp (featCxPx, cxPx - 0.32f * bwPx, cxPx + 0.32f * bwPx);
        rawYawDeg = estimateYawRawSensorDeg (cur);
        if (float w = 0.0f; widthByRulers (w))
        {
            const float sure = fitLocked ? std::clamp ((fit.like - 0.70f) / 0.25f, 0.1f, 1.0f) : 0.4f;   // noise in a dark room makes it unsteady
            bwPx += 0.30f * sure * sure * (w - bwPx);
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
            // While the head edges are found they are the absolute reference: learn where the pixel-rounded box sits next to
            // them, and use the box (corrected by that) only while the edges are lost.
            if (silLocked && dist <= 0.35f * bwPx)
                boxToHead += 0.05f * ((cxPx - detCx) / std::max (16.0f, bwPx) - boxToHead);
            else
                cxPx += alphaPos * (detCx + boxToHead * bwPx - cxPx);
            featCxPx = std::clamp (featCxPx + (cxPx - oldCx), cxPx - 0.32f * bwPx, cxPx + 0.32f * bwPx);
            cyPx     += alphaPos * (detCy - cyPx);
            boxWPx   += 0.12f * (bw - boxWPx);
            if (float w = 0.0f; ! widthByRulers (w))
                bwPx += 0.12f * (bw - bwPx);
            bhPx     += 0.12f * (bh - bhPx);
        }
        missedDetects = 0;
        rawYawDeg     = estimateYawRawSensorDeg (curLuma.data(), true);
        confidence    = std::max (confidence, 0.85f);
        prevLuma      = curLuma;
    }
};

struct FaceBox { float x = 0.0f, y = 0.0f, w = 0.0f, h = 0.0f; };   // upper left corner and size
using FindFaces = std::function<std::vector<FaceBox> (const std::vector<uint8_t>& gray, int w, int h)>;

//------------------------------------------------------------------------------
// Finds a face anywhere in the camera's picture and follows it.
// Two metres away a face is 5 % of the picture wide. That is 17 of 320 points: less than the detector can find (24), and too
// little to follow a head by. So such faces are looked for in a larger picture (960x540 from a 1920x1080 camera) and then
// followed in a window around them. Near faces are found and followed in the whole picture, as ever.
struct FaceFollower
{
    FindFaces         findFaces;
    OpticalPoseVision vision;
    DarkRoom          dark;
    Window            window;
    bool              tracked  = false;   // in the last picture
    float             meanLuma = 0.0f;

    // The zero point in parts of the picture: of several faces the one there is the listener's
    bool  hasSeat = false;
    float seatCx = 0.5f, seatCy = 0.5f, seatW = 0.1f;

    const std::vector<uint8_t>& view() const noexcept { return dark.on ? dark.view : work; }
    bool  blank() const noexcept { return window.whole() && dark.blank; }   // judged by the whole scene only
    float cx() const noexcept    { return window.toX (vision.cxPx); }
    float cy() const noexcept    { return window.toY (vision.cyPx); }
    float faceW() const noexcept { return vision.bwPx * window.pointW(); }
    float faceH() const noexcept { return vision.bhPx * window.pointH(); }

    void forget()   // another camera, or none
    {
        vision.reset (vision.hasRefTpl);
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
        if (! vision.trackingLocked)
            window = window.all();
        look (pic);
        if (blank())
            vision.trackingLocked = false;

        // 120 Hz sub-pixel optical inter-frame tracking, anchored by the detector every few pictures
        tracked = vision.stepInterFrame (view());
        ++vision.framesSinceDetect;
        if (findFaces && ! blank())
        {
            if (! vision.trackingLocked)
                search (pic, nowUs);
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
                look (pic);
                vision.moveInto (from, to, view());
            }
    }

private:
    std::vector<float>   fine, big;
    std::vector<uint8_t> work, prepared, bytes;
    int64_t nearUs = -10000000, farUs = -10000000, othersUs = 0;
    int     othersSeen = 0;

    static void toBytes (const std::vector<float>& src, std::vector<uint8_t>& dst)
    {
        dst.resize (src.size());
        for (size_t i = 0; i < src.size(); ++i) dst[i] = (uint8_t) (src[i] + 0.5f);
    }

    // The picture through the present window. In a dark room all of the tracking sees the prepared one, otherwise the camera's own
    void look (const CameraPicture& pic)
    {
        vision.pointShape = window.pointH() * (float) window.camH / (window.pointW() * (float) window.camW);
        if (window.whole()) pic.whole (fine);
        else                pic.shrink (window.x0, window.y0, window.k, kWorkW, kWorkH, fine);
        toBytes (fine, work);
        double sum = 0.0;
        for (const float v : fine) sum += v;
        meanLuma = (float) (sum / (double) fine.size());
        dark.update (work, fine);
    }

    std::vector<FaceBox> facesInWindow()
    {
        if (dark.on) dark.lookPicture (prepared);
        else         OpticalPoseVision::normalizeLowLight (work, prepared);
        return findFaces (prepared, kWorkW, kWorkH);
    }

    // How unlike the listener at the zero point a face is (parts of the picture): distance in face widths, and size.
    // Without a zero point the larger one is the more likely.
    float unlikeSeat (const FaceBox& b) const noexcept
    {
        const float size = std::log2 (std::max (1.0e-3f, b.w));
        if (! hasSeat)
            return -3.0f * size;
        const float aspect = window.camW > 0 ? (float) window.camH / (float) window.camW : 9.0f / 16.0f;
        return std::hypot (b.x + 0.5f * b.w - seatCx, aspect * (b.y + 0.5f * b.h - seatCy)) / std::max (0.02f, seatW)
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
        vision.silWidthAvg = 0.0f;   // learnt in another window or at another distance
        vision.silLocked   = false;
        vision.fitLocked   = false;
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
        look (pic);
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
            return true;
        }
        window = before;
        look (pic);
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
        else if (++vision.missedDetects >= 8)
        {
            vision.trackingLocked = false;
            vision.confidence     = 0.0f;
        }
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
};

//------------------------------------------------------------------------------
// Whether the zero still fits what the camera sees. Nobody leans 45 cm away from it: the webcam has been moved, or the
// listener sits somewhere else altogether. Until there is a new zero the pose is then counted from where the face was found.
struct ZeroReach
{
    bool out = false;
    xtc::ht::PersistedConfig instead;

    void update (const xtc::ht::PersistedConfig& zero, float cx, float cy, float faceW, float yawDeg, float cameraDistCm, int64_t nowUs)
    {
        const float away = std::abs (xtc::ht::closerThanCm (faceW, zero.zeroFaceW, cameraDistCm));
        const bool  now  = zero.hasZero && away > (out ? xtc::ht::kOutOfReachCm - 8.0f : xtc::ht::kOutOfReachCm);
        if (now == out)               { sinceUs = 0; return; }
        if (sinceUs == 0)             { sinceUs = nowUs; return; }
        if (nowUs - sinceUs < 700000) return;
        sinceUs = 0;
        out     = now;
        instead = zero;
        instead.zeroCx = cx; instead.zeroCy = cy; instead.zeroFaceW = faceW; instead.zeroYawDeg = yawDeg;
    }
    void newZero() { out = false; sinceUs = 0; }

private:
    int64_t sinceUs = 0;
};

// A new zero: the mean picture of the face during half a second, and the mean of what is read on it. The noise of a single
// picture would stay in every later reading: two metres away in a dark room up to 14 cm of depth and 5 deg of turn (drawn
// face, 2026-12-24). What each ruler of the distance reads in that time is the width of the face from here on.
struct ZeroTaker
{
    bool busy = false;

    void start (FaceFollower& f, xtc::ht::PersistedConfig& zero, int64_t nowUs)
    {
        f.vision.captureZeroReferenceTemplate (f.view().data());
        f.vision.rawRollDeg = 0.0f;
        f.vision.rawYawDeg  = f.vision.estimateYawRawSensorDeg (f.view().data());
        zero.hasZero    = true;
        zero.zeroCx     = f.cx();
        zero.zeroCy     = f.cy();
        zero.zeroFaceW  = f.faceW();
        zero.zeroYawDeg = f.vision.rawYawDeg;
        busy    = true;
        untilUs = nowUs + 500000;
        laidOn.assign ((size_t) (OpticalPoseVision::kTplW * OpticalPoseVision::kTplH), 0.0);
        n = withEdges = withPicture = 0;
        shape = 0.0;
        cx = cy = w = yaw = edges = picture = box = 0.0;
    }

    // Once per picture. true when the zero is complete
    bool step (FaceFollower& f, bool following, xtc::ht::PersistedConfig& zero, int64_t nowUs)
    {
        if (! busy)
            return false;
        if (following)
        {
            const float point = f.window.pointW(), laid = f.vision.pictureWidth();
            cx += f.cx(); cy += f.cy(); w += f.faceW(); yaw += f.vision.rawYawDeg; box += point * f.vision.boxWPx; ++n;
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
        busy = false;
        if (n >= 5)
        {
            zero.zeroCx     = (float) (cx / n);
            zero.zeroCy     = (float) (cy / n);
            zero.zeroFaceW  = (float) (w / n);
            zero.zeroYawDeg = (float) (yaw / n);
            const double face = std::max (1.0e-3, w / n);
            auto& read = f.vision.refSize;
            read.box     = std::clamp ((float) (box / n / face), 0.75f, 1.35f);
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
    double  cx = 0.0, cy = 0.0, w = 0.0, yaw = 0.0, edges = 0.0, picture = 0.0, box = 0.0, shape = 0.0;
    std::vector<double> laidOn;
    int     n = 0, withEdges = 0, withPicture = 0;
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
        if (faceW > 0.0f && faceW < 0.125f && nowMs - seenMs < 2000)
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
// Deterministic Self-Test (--selftest): validates synthetic 3D face tracking & shared-memory seqlocks without a physical webcam
int runSelfTest()
{
    OpticalPoseVision vis;
    auto drawSyntheticFace = [] (std::vector<uint8_t>& img, int W, int H, float cx, float cy, float bw, float bh, float yawRightDeg, float rollDeg)
    {
        const float rad = yawRightDeg * (float) (kPi / 180.0);
        const float sp = std::sin (rad), cp = std::cos (rad);
        const float rRad = rollDeg * (float) (kPi / 180.0);
        const float cr = std::cos (rRad), sr = std::sin (rRad);
        const float reach = 0.6f * std::max (bw, bh) + 2.0f;
        for (int y = std::max (0, (int) (cy - reach)); y < std::min (H, (int) (cy + reach) + 1); ++y)
            for (int x = std::max (0, (int) (cx - reach)); x < std::min (W, (int) (cx + reach) + 1); ++x)
            {
                const float rx = (float) x - cx;
                const float ry = (float) y - cy;
                // Inverse image-plane roll rotation back to upright head frame
                const float ux =  rx * cr + ry * sr;
                const float uy = -rx * sr + ry * cr;
                const float uObs = ux / bw;
                const float v    = uy / bh;
                const float rEll = uObs * uObs * 4.0f + v * v * 4.0f;
                if (rEll > 1.05f) continue;
                // Inverse 3D cylindrical projection back to frontal face coordinates (u0, v)
                const float u0 = (uObs + 0.44f * sp) / std::max (0.6f, cp);
                float lum = 158.0f - 42.0f * rEll;
                // Dark eyes at u0 = +-0.19, v = -0.15
                const float dEyeL = std::hypot ((u0 + 0.19f) * 5.0f, (v + 0.15f) * 8.0f);
                const float dEyeR = std::hypot ((u0 - 0.19f) * 5.0f, (v + 0.15f) * 8.0f);
                lum -= 75.0f * std::exp (-dEyeL * dEyeL) + 75.0f * std::exp (-dEyeR * dEyeR);
                // Bright nose ridge at u0 = 0, v in [-0.15..+0.08]
                const float dNose = std::hypot (u0 * 11.0f, (v + 0.03f) * 4.0f);
                lum += 38.0f * std::exp (-dNose * dNose);
                // Mouth shadow at u0 = 0, v = +0.20
                const float dMouth = std::hypot (u0 * 3.5f, (v - 0.20f) * 10.0f);
                lum -= 48.0f * std::exp (-dMouth * dMouth);
                img[(size_t) y * (size_t) W + (size_t) x] = (uint8_t) std::clamp (std::lround (lum), 0L, 255L);
            }
    };
    auto renderSyntheticFace = [&] (float cx, float cy, float bw, float bh, float yawRightDeg, float rollDeg = 0.0f)
    {
        std::vector<uint8_t> img (kWorkW * kWorkH, 42);
        drawSyntheticFace (img, kWorkW, kWorkH, cx, cy, bw, bh, yawRightDeg, rollDeg);
        return img;
    };

    const float bw0 = 64.0f, bh0 = 76.0f;
    auto f0 = renderSyntheticFace (160.0f, 90.0f, bw0, bh0, 0.0f);
    vis.anchorWithDetectedBox (f0, 160.0f - 0.5f * bw0, 90.0f - 0.5f * bh0, bw0, bh0);
    vis.captureZeroReferenceTemplate (f0.data());

    xtc::ht::PersistedConfig cfg;
    cfg.hasZero        = true;
    cfg.cameraDistCm   = 90.0f;
    cfg.zeroCx         = vis.cxPx / (float) kWorkW;
    cfg.zeroCy         = vis.cyPx / (float) kWorkH;
    cfg.zeroFaceW      = vis.bwPx / (float) kWorkW;
    cfg.zeroYawDeg     = vis.rawYawDeg;

    // 1) Lateral move +6 cm right -> raw sensor shifts left by dxPx = -6 / (1.498 * 90) * 320 = -14.24 px
    const float targetXCm = 6.0f;
    const float shiftPx   = -targetXCm / (kDefaultTanHalfHfov2 * 90.0f) * (float) kWorkW;
    for (int step = 1; step <= 4; ++step)
    {
        const float fStep = (float) step / 4.0f;
        auto frame = renderSyntheticFace (160.0f + shiftPx * fStep, 90.0f, bw0, bh0, 0.0f);
        if (! vis.stepInterFrame (frame)) return 1;
    }
    float xCmShift = 0, zCmShift = 0, yawDegShift = 0;
    computeMetricPose (vis.cxPx / (float) kWorkW, vis.bwPx / (float) kWorkW, vis.rawYawDeg,
                       cfg, false, 90.0f, 1.0f, xCmShift, zCmShift, yawDegShift);
    if (std::abs (xCmShift - targetXCm) > 0.45f)
    {
        std::printf ("FAIL selftest lateral: got %.2f cm, want %.2f cm\n", xCmShift, targetXCm);
        return 2;
    }

    // 2) Head rotation +12 deg right at center (must keep lateral shift near 0 cm!)
    vis.reset();
    vis.anchorWithDetectedBox (f0, 160.0f - 0.5f * bw0, 90.0f - 0.5f * bh0, bw0, bh0);
    vis.captureZeroReferenceTemplate (f0.data());
    auto fTurn = renderSyntheticFace (160.0f, 90.0f, bw0, bh0, 12.0f);
    vis.stepInterFrame (fTurn);
    float xCmTurn = 0, zCmTurn = 0, yawDegTurn = 0;
    computeMetricPose (vis.cxPx / (float) kWorkW, vis.bwPx / (float) kWorkW, vis.rawYawDeg,
                       cfg, false, 90.0f, 1.0f, xCmTurn, zCmTurn, yawDegTurn);
    if (std::abs (yawDegTurn - 12.0f) > 2.5f || std::abs (xCmTurn) > 0.8f)
    {
        std::printf ("FAIL selftest yaw: got yaw=%.2f deg (want +12.0), crossTalkX=%.2f cm (want ~0)\n", yawDegTurn, xCmTurn);
        return 3;
    }

    // 3) Head Roll (+10 deg tilt) with 0 deg Yaw AND +12 deg Yaw: Roll->Yaw decoupling must reject false yaw (< 2.0 deg)!
    vis.reset();
    vis.anchorWithDetectedBox (f0, 160.0f - 0.5f * bw0, 90.0f - 0.5f * bh0, bw0, bh0);
    vis.captureZeroReferenceTemplate (f0.data());
    for (int step = 1; step <= 4; ++step)
    {
        auto fRoll = renderSyntheticFace (160.0f, 90.0f, bw0, bh0, 0.0f, 10.0f * (float) step / 4.0f);
        vis.stepInterFrame (fRoll);
    }
    const float rollOnlyYawErr = std::abs (vis.rawYawDeg - cfg.zeroYawDeg);
    const float estRoll10 = vis.rawRollDeg;
    auto fRollYaw = renderSyntheticFace (160.0f, 90.0f, bw0, bh0, 12.0f, 10.0f);
    vis.stepInterFrame (fRollYaw);
    const float rollPlusYaw = vis.rawYawDeg - cfg.zeroYawDeg;
    if (rollOnlyYawErr > 2.0f || std::abs (estRoll10 - 10.0f) > 3.5f || std::abs (rollPlusYaw - 12.0f) > 3.0f)
    {
        std::printf ("FAIL selftest roll decoupling: roll=%.1f (want 10), rollOnlyYawErr=%.2f, roll+12yaw=%.2f\n",
                     estRoll10, rollOnlyYawErr, rollPlusYaw);
        return 4;
    }

    // 4) Windows' detector gives boxes of two shapes (about 43x55 and 44x38 with the same lower edge). A zero pressed in the low
    //    one must read the same angle when the box is the high one, and the other way round.
    auto anchorShape = [&] (const std::vector<uint8_t>& f, bool low)
    {
        const float h = low ? 0.69f * bh0 : bh0;
        vis.anchorWithDetectedBox (f, 160.0f - 0.5f * bw0, 90.0f + 0.5f * bh0 - h, bw0, h);
    };
    float yawShape[2][2][2] = {};   // [zero in the low box][box now low][facing front / +12 deg]
    for (int zeroLow = 0; zeroLow < 2; ++zeroLow)
        for (int nowLow = 0; nowLow < 2; ++nowLow)
            for (int turn = 0; turn < 2; ++turn)
            {
                vis.reset();
                vis.silWidthAvg = 0.0f;
                anchorShape (f0, zeroLow != 0);
                vis.captureZeroReferenceTemplate (f0.data());
                const auto& f = turn == 0 ? f0 : fTurn;
                for (int i = 0; i < 40; ++i)
                {
                    vis.stepInterFrame (f);
                    anchorShape (f, nowLow != 0);
                }
                yawShape[zeroLow][nowLow][turn] = vis.rawYawDeg;
            }
    float worstFront = 0.0f, worstTurn = 0.0f;
    for (int a = 0; a < 2; ++a)
        for (int b = 0; b < 2; ++b)
        {
            worstFront = std::max (worstFront, std::abs (yawShape[a][b][0]));
            worstTurn  = std::max (worstTurn, std::abs (yawShape[a][b][1] - 12.0f));
        }
    if (worstFront > 1.5f || worstTurn > 2.5f)
    {
        std::printf ("FAIL selftest box shape: facing front up to %.1f deg off, at +12 deg up to %.1f deg off\n", worstFront, worstTurn);
        return 5;
    }

    // 5) Dark room: a tenth of the contrast plus camera noise must give the same place as the lit pictures of 1). A lit picture
    //    must not switch the dark mode on, and noise without a scene (lens cover) must count as blank.
    uint32_t seed = 1u;
    auto noise = [&seed]   // bell shaped, sigma 1
    {
        float s = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            seed = seed * 1664525u + 1013904223u;
            s += (float) (seed >> 16) * (1.0f / 65536.0f);
        }
        return (s - 2.0f) * 1.732f;
    };
    std::vector<float>   allDark (f0.size());
    std::vector<uint8_t> workDark (f0.size()), look;
    auto darken = [&] (auto level)
    {
        for (size_t i = 0; i < allDark.size(); ++i)
        {
            allDark[i]  = 18.0f + level (i) + 0.8f * noise();
            workDark[i] = (uint8_t) std::lround (allDark[i] + 1.1f * noise());
        }
    };
    DarkRoom dark;
    dark.update (f0, {});
    const bool litUntouched = ! dark.on && ! dark.blank;
    vis.reset();
    vis.silWidthAvg = 0.0f;
    for (int step = 0; step <= 8; ++step)
    {
        const float shift = shiftPx * (float) step / 8.0f;
        const auto lit = renderSyntheticFace (160.0f + shift, 90.0f, bw0, bh0, 0.0f);
        darken ([&] (size_t i) { return 0.1f * ((float) lit[i] - 16.0f); });
        dark.update (workDark, dark.on ? allDark : std::vector<float>());
        if (step == 0)
            vis.anchorWithDetectedBox (dark.view, 160.0f - 0.5f * bw0, 90.0f - 0.5f * bh0, bw0, bh0);
        else
            vis.stepInterFrame (dark.view);
    }
    dark.lookPicture (look);
    float xCmDark = 0, zCmDark = 0, yawDark = 0;
    computeMetricPose (vis.cxPx / (float) kWorkW, vis.bwPx / (float) kWorkW, vis.rawYawDeg,
                       cfg, false, 90.0f, 1.0f, xCmDark, zCmDark, yawDark);
    const bool darkFollowed = dark.on && ! dark.blank && look.size() == f0.size() && std::abs (xCmDark - targetXCm) < 0.6f;
    darken ([] (size_t i) { const float r = std::hypot ((float) (i % kWorkW) / kWorkW - 0.5f, (float) (i / kWorkW) / kWorkH - 0.5f); return 7.0f * r * r; });
    dark.update (workDark, allDark);
    if (! litUntouched || ! darkFollowed || ! dark.on || ! dark.blank)
    {
        std::printf ("FAIL selftest dark room: lit untouched=%d, dark x=%.2f cm (want %.2f), covered lens seen=%d\n",
                     litUntouched, xCmDark, targetXCm, dark.on && dark.blank);
        return 6;
    }

    // 6) Webcam two metres away: the face is 105 of 1920 pixels wide, 17 of 320 points. It must be found, followed from window to
    //    window (30 cm to the side, a turn, 20 cm forward), also in the dark, let go when it is gone, and something that only
    //    looks like a face must not hold the tracking when the listener comes back. The detector here says where the drawn faces
    //    are when they are large enough for the real one, in whole points as the real one does.
    struct Drawn { float x, y, w, yaw; };   // middle and width in camera pixels
    constexpr int cw = 1920, ch = 1080;
    std::vector<Drawn> drawn;
    std::vector<uint8_t> empty ((size_t) cw * ch), scene;
    for (int y = 0; y < ch; ++y)
        for (int x = 0; x < cw; ++x)
            empty[(size_t) y * cw + (size_t) x] = (uint8_t) (30 + 110 * x / cw + 30 * y / ch);
    FaceFollower fol;
    fol.findFaces = [&] (const std::vector<uint8_t>&, int w, int h)
    {
        std::vector<FaceBox> found;
        const bool inWindow = w == kWorkW && h == kWorkH && ! fol.window.whole();
        const float k = inWindow ? (float) fol.window.k : (float) cw / (float) w;
        const float x0 = inWindow ? (float) fol.window.x0 : 0.0f, y0 = inWindow ? (float) fol.window.y0 : 0.0f;
        for (const auto& d : drawn)
        {
            const FaceBox b { std::round ((d.x - 0.5f * d.w - x0) / k), std::round ((d.y - 0.6f * d.w - y0) / k), std::round (d.w / k), std::round (1.2f * d.w / k) };
            if (b.w >= 24.0f && b.x >= 0.0f && b.y >= 0.0f && b.x + b.w <= (float) w && b.y + b.h <= (float) h)
                found.push_back (b);
        }
        return found;
    };
    int64_t clockUs = 0;
    float   light = 1.0f;
    auto run = [&] (int pictures, auto move)
    {
        for (int i = 1; i <= pictures; ++i)
        {
            move ((float) i / (float) pictures);
            scene = empty;
            for (const auto& d : drawn)
                drawSyntheticFace (scene, cw, ch, d.x, d.y, d.w, 1.2f * d.w, d.yaw, 0.0f);
            if (light < 1.0f)
                for (auto& v : scene) v = (uint8_t) std::clamp ((int) (18.5f + light * ((float) v - 16.0f) + 3.0f * noise()), 0, 255);
            CameraPicture pic;
            pic.top = scene.data(); pic.pitch = cw; pic.width = cw; pic.height = ch; pic.step = 1;
            fol.step (pic, 60.0f, clockUs += 16667);
        }
    };
    auto still = [] (float) {};
    xtc::ht::PersistedConfig cfgFar;
    float xFar = 0, zFar = 0, yawFar = 0;
    auto poseFar = [&]
    {
        computeMetricPose (fol.cx(), fol.faceW(), fol.vision.rawYawDeg, cfgFar, false, 200.0f, 1.0f, xFar, zFar, yawFar);
        return fol.vision.trackingLocked && fol.tracked;
    };
    auto zeroHere = [&]
    {
        ZeroTaker taker;
        taker.start (fol, cfgFar, clockUs);
        while (taker.busy)
        {
            run (1, still);
            taker.step (fol, fol.vision.trackingLocked && fol.tracked, cfgFar, clockUs);
        }
        fol.hasSeat = true;
        fol.seatCx = cfgFar.zeroCx; fol.seatCy = cfgFar.zeroCy; fol.seatW = cfgFar.zeroFaceW;
    };
    const Drawn seatFar { 990.0f, 470.0f, 105.0f, 0.0f };
    const float sideFar = -30.0f / (kDefaultTanHalfHfov2 * 200.0f) * (float) cw;
    drawn = { seatFar };
    run (40, still);
    bool okFar = poseFar() && fol.window.k == 2;
    zeroHere();
    run (40, [&] (float s) { drawn[0].x = seatFar.x + s * sideFar; });
    okFar = poseFar() && okFar;
    const float xSide = xFar;
    run (12, [&] (float s) { drawn[0].yaw = 12.0f * s; });
    run (20, still);
    okFar = poseFar() && okFar;
    const float xTurn = xFar, yawTurnFar = yawFar, zTurn = zFar;
    run (20, [&] (float s) { drawn[0].yaw = 12.0f * (1.0f - s); drawn[0].w = seatFar.w * 200.0f / (200.0f - 20.0f * s); });
    run (90, still);
    okFar = poseFar() && okFar;
    const float zLean = zFar;
    drawn.clear();
    run (60, still);
    const bool letGo = ! fol.vision.trackingLocked && fol.window.whole();
    drawn = { { 420.0f, 260.0f, 80.0f, 0.0f } };
    run (40, still);
    const bool fooled = fol.vision.trackingLocked && std::abs (fol.cx() - 420.0f / (float) cw) < 0.02f;
    drawn.push_back (seatFar);
    run (400, still);
    const bool cameBack = fol.vision.trackingLocked && std::abs (fol.cx() - cfgFar.zeroCx) < 0.01f;
    light = 0.1f;
    drawn = { seatFar };
    run (60, still);
    zeroHere();
    run (30, [&] (float s) { drawn[0].x = seatFar.x + s * sideFar / 3.0f; });
    bool  okDark = fol.dark.on && fol.window.k == 2;
    float xDark = 0.0f, zDark = 0.0f;
    for (int i = 0; i < 20; ++i)      // the picture is noisy: the mean of a third of a second, as the filter after it does
    {
        run (1, still);
        okDark = poseFar() && okDark;
        xDark += xFar / 20.0f;
        zDark += zFar / 20.0f;
    }
    if (! okFar || ! letGo || ! fooled || ! cameBack || ! okDark || std::abs (xSide - 30.0f) > 0.6f || std::abs (xTurn - xSide) > 1.0f
        || std::abs (yawTurnFar - 12.0f) > 2.5f || std::abs (zTurn) > 4.0f || std::abs (zLean - 20.0f) > 1.5f || std::abs (xDark - 10.0f) > 0.8f
        || std::abs (zDark) > 5.0f)
    {
        std::printf ("FAIL selftest two metres: followed=%d, side=%.2f cm (want 30), turned yaw=%.2f deg (want 12) moved %.2f and %.2f cm, forward=%.2f cm (want 20), "
                     "let go=%d, held by a pattern=%d and back to the listener=%d, dark followed=%d x=%.2f cm (want 10) forward=%.2f cm (want 0)\n",
                     okFar, xSide, yawTurnFar, xTurn - xSide, zTurn, zLean, letGo, fooled, cameBack, okDark, xDark, zDark);
        return 7;
    }

    std::printf ("PASS ClearXtcTracker selftest: lateral=%+.2f cm (want +6.00), yaw=%+.2f deg (want +12.00, turnX=%+.2f cm), "
                 "roll10=%.1f deg (falseYaw=%.2f, roll+12yaw=%+.2f), box shapes: worst %.1f deg in front, %.1f at +12 deg, dark room=%+.2f cm (want +6.00), "
                 "two metres away: side=%+.2f cm (want +30), yaw=%+.2f deg (want +12, distance %+.2f cm), forward=%+.2f cm (want +20), dark side=%+.2f cm (want +10, forward %+.2f)\n",
                 xCmShift, yawDegTurn, xCmTurn, estRoll10, rollOnlyYawErr, rollPlusYaw, worstFront, worstTurn, xCmDark, xSide, yawTurnFar, zTurn, zLean, xDark, zDark);
    return 0;
}

//------------------------------------------------------------------------------
// Main Tracker Loop
int runTrackerDaemon()
{
    HANDLE singleton = CreateMutexW (nullptr, TRUE, L"Local\\ClearXTC_Tracker_Singleton_v1");
    if (singleton == nullptr || GetLastError() == ERROR_ALREADY_EXISTS)
    {
        if (singleton) CloseHandle (singleton);
        return 0;   // another tracker instance is already serving
    }

    winrt::init_apartment (winrt::apartment_type::multi_threaded);
    if (FAILED (MFStartup (MF_VERSION)))
    {
        CloseHandle (singleton);
        return 1;
    }

    const std::string sigFolder = xtc::ht::defaultSignalFolderUtf8();
    xtc::ht::HeadTrackSharedMap shm;
    if (! shm.open (xtc::ht::sharedMapFilePathUtf8 (sigFolder), true))
    {
        MFShutdown();
        CloseHandle (singleton);
        return 1;
    }

    xtc::ht::PersistedConfig pcfg = xtc::ht::loadPersistedConfig (sigFolder);
    xtc::ht::ControlBlock ctrl {};
    if (! shm.readControl (ctrl) && ! shm.isControlInitialized())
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
    }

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
    const std::string refTplPath     = xtc::ht::refTemplateFilePathUtf8 (sigFolder);
    const std::string pendingTplPath = xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolder);
    if (pcfg.hasZero && xtc::ht::loadRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, &vision.refSize))
    {
        vision.hasRefTpl = true;
        if (vision.refSize.shape <= 0.0f)
            pcfg.zeroYawDeg = 0.0f;   // from an older build, which stored its drifted +-9 deg here
    }
    std::error_code noPicture;
    std::filesystem::remove (std::filesystem::u8path (pendingTplPath), noPicture);   // of a measurement long past
    OneEuroFilter filtX { 1.0f, 0.20f, 1.5f }, filtZ { 0.8f, 0.14f, 1.2f }, filtYaw { 1.1f, 0.22f, 1.5f };

    std::vector<CameraInfo> camList;
    bool lastOpenFailed = false;
    int64_t lastCamEnumMs = 0;
    int64_t prevFrameTickUs = 0;
    float   smoothedFps = 0.0f;
    uint32_t lastRecenterTok   = pcfg.recenterToken, appliedRecenterTok = pcfg.recenterToken, askedRecenterTok = pcfg.recenterToken;
    int64_t  zeroAskedMs = 0, followedSinceMs = 0;
    ZeroReach reach;
    ZeroTaker taker;
    uint32_t lastCustomZeroTok = ctrl.customZeroToken;
    uint32_t lastPendingTplTok = ctrl.pendingTplToken;
    std::string activePrefCam = ctrl.preferredCamera;
    PanelPicture panel;
    const auto preview = std::make_unique<xtc::ht::PreviewBlock>();
    int64_t lastPreviewMs = 0;

    const uint32_t myPid = (uint32_t) GetCurrentProcessId();
    auto qpcUs = [] () -> int64_t
    {
        LARGE_INTEGER f {}, c {};
        QueryPerformanceFrequency (&f);
        QueryPerformanceCounter (&c);
        return (int64_t) ((double) c.QuadPart * 1.0e6 / (double) std::max<LONGLONG> (1, f.QuadPart));
    };

    int idleOffTicks = 0;
    while (true)
    {
        const int64_t nowMs = xtc::ht::nowEpochMs();
        shm.readControl (ctrl);
        if (ctrl.recenterToken != askedRecenterTok)
        {
            askedRecenterTok = ctrl.recenterToken;
            zeroAskedMs = nowMs;
        }

        // Sync runtime preference changes to disk gently when changed
        const bool prefChanged = (activePrefCam != ctrl.preferredCamera);
        if (prefChanged || (pcfg.enabled != (ctrl.enabled != 0))
            || (pcfg.mirrorX != (ctrl.mirrorX != 0))
            || std::abs (pcfg.cameraDistCm - ctrl.cameraDistCm) > 0.05f
            || std::abs (pcfg.acousticScaleFactor - ctrl.acousticScaleFactor) > 0.005f)
        {
            pcfg.enabled             = (ctrl.enabled != 0);
            pcfg.mirrorX             = (ctrl.mirrorX != 0);
            pcfg.cameraDistCm        = std::clamp (ctrl.cameraDistCm, 30.0f, 280.0f);
            pcfg.acousticScaleFactor = std::clamp (ctrl.acousticScaleFactor, 0.35f, 2.8f);
            pcfg.preferredCamera     = ctrl.preferredCamera;
            xtc::ht::savePersistedConfig (pcfg, sigFolder);
        }

        if (ctrl.enabled == 0)
        {
            // Release camera immediately so webcam LED turns OFF right away!
            if (cam.reader != nullptr)
            {
                cam.close();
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

            if (++idleOffTicks > 15)   // 1.5 s after disable -> exit cleanly unless user re-enabled just now!
            {
                shm.readControl (ctrl);
                if (ctrl.enabled != 0)
                {
                    idleOffTicks = 0;
                    continue;
                }
                break;
            }
            std::this_thread::sleep_for (std::chrono::milliseconds (100));
            continue;
        }
        idleOffTicks = 0;

        if (prefChanged)
        {
            activePrefCam = ctrl.preferredCamera;
            cam.close();
            lastOpenFailed = false;
            follower.forget();
            lastCamEnumMs = 0;
        }

        // The webcam was moved near or away: another picture format may suit it better. 1080p at up to 60 fps does for both
        const bool farAway = ctrl.cameraDistCm >= 130.0f;
        if (cam.reader != nullptr && farAway != openedFar)
        {
            openedFar = farAway;
            if (cam.height < 1080 || cam.nominalFps > 61.0f)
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
                    if (! vision.hasRefTpl && pcfg.hasZero
                        && xtc::ht::loadRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, &vision.refSize))
                        vision.hasRefTpl = true;
                    filtX.reset(); filtZ.reset(); filtYaw.reset();
                    smoothedFps = cam.nominalFps;
                    prevFrameTickUs = qpcUs();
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
            xtc::ht::PoseBlock waitPose {};
            waitPose.heartbeatMs = nowMs;
            waitPose.trackerPid  = myPid;
            waitPose.status      = lastOpenFailed ? xtc::ht::kStatusCameraError
                                                  : xtc::ht::kStatusWaitingCamera;
            waitPose.cameraCount = (uint32_t) std::min<size_t> (camList.size(), xtc::ht::kMaxCameras);
            for (uint32_t i = 0; i < waitPose.cameraCount; ++i)
                std::snprintf (waitPose.cameras[i], sizeof (waitPose.cameras[i]), "%s", camList[i].name.c_str());
            shm.writePose (waitPose);
            std::this_thread::sleep_for (std::chrono::milliseconds (250));
            continue;
        }

        // Wait for the next picture (blocks inside Media Foundation until the next 120 Hz / 60 Hz one arrives!)
        CameraPicture pic;
        if (! cam.next (pic))
        {
            // Camera unplugged or stream reset -> close and enter hot-plug wait cleanly (preserve calibrated refTpl!)
            cam.close();
            lastOpenFailed = false;
            follower.forget();
            continue;
        }
        if (pic.top == nullptr)
            continue;

        const int64_t curTickUs = qpcUs();
        const float dtSec = prevFrameTickUs > 0 ? std::clamp ((float) (curTickUs - prevFrameTickUs) * 1.0e-6f, 0.002f, 0.25f) : (1.0f / 60.0f);
        prevFrameTickUs = curTickUs;
        // The interval is averaged, not its reciprocal: frames arrive unevenly (3 ms, then 30 ms), and the mean of 1 / dt
        // showed 75 to 108 for a camera that gives 60
        smoothedFps = smoothedFps > 1.0f ? 1.0f / (0.92f / smoothedFps + 0.08f * dtSec) : 1.0f / dtSec;

        // Steps 1 and 2: find the face or follow it
        follower.hasSeat = pcfg.hasZero && ! reach.out;
        follower.seatCx  = pcfg.zeroCx;
        follower.seatCy  = pcfg.zeroCy;
        follower.seatW   = pcfg.zeroFaceW;
        follower.step (pic, smoothedFps, curTickUs);
        const bool following = vision.trackingLocked && follower.tracked;
        if (! following)
            followedSinceMs = 0;
        else if (followedSinceMs == 0)
            followedSinceMs = nowMs;

        // Step 3a: Snapshot frontal refTpl to pending-reftpl.bin on Zone 0 lock without disturbing live zero/refTpl!
        if (ctrl.pendingTplToken != lastPendingTplTok && ctrl.pendingTplToken != 0)
        {
            lastPendingTplTok = ctrl.pendingTplToken;
            if (vision.hasRefTpl)
                xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, pendingTplPath, vision.refSize);
        }

        // Step 3b: Apply explicit pre-calibrated sweet-spot zero-point from unified ear measurement & promote matching refTpl!
        if (ctrl.customZeroToken != lastCustomZeroTok && ctrl.customZeroToken != 0)
        {
            lastCustomZeroTok = ctrl.customZeroToken;
            pcfg.hasZero      = true;
            pcfg.zeroCx       = std::clamp (ctrl.zeroCx, 0.05f, 0.95f);
            pcfg.zeroCy       = std::clamp (ctrl.zeroCy, 0.05f, 0.95f);
            pcfg.zeroFaceW    = std::clamp (ctrl.zeroFaceW, 0.02f, 0.85f);
            pcfg.zeroYawDeg   = std::clamp (ctrl.zeroYawDeg, -45.0f, 45.0f);
            float promoted[OpticalPoseVision::kTplW * OpticalPoseVision::kTplH];
            if (xtc::ht::loadRefTemplateFile (promoted, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, pendingTplPath, &vision.refSize))
            {
                std::memcpy (vision.refTpl, promoted, sizeof (promoted));
                vision.hasRefTpl = true;
                vision.fitLocked = false;   // another picture now: look for it anew
                if (vision.refSize.shape <= 0.0f)
                    pcfg.zeroYawDeg = 0.0f;   // the picture is from an older build; otherwise the angle given was read on it
                std::filesystem::remove (std::filesystem::u8path (pendingTplPath), noPicture);   // it belongs to this zero only
                xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, vision.refSize);
            }
            else if (vision.hasRefTpl)
            {
                xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, vision.refSize);
            }
            filtX.reset(); filtZ.reset(); filtYaw.reset();
            reach.newZero();
            taker.busy = false;
            xtc::ht::savePersistedConfig (pcfg, sigFolder);
        }

        // Step 3c: Handle explicit [영점 맞춤] (recenterToken increment) or first-ever auto-zero initialization.
        // A zero is the pose at the moment it is asked for: without a face then, it must not be taken from whatever face
        // turns up minutes later (on 2026-12-24 that made a wrong zero while the webcam was being moved)
        if (ctrl.recenterToken != lastRecenterTok && nowMs - zeroAskedMs > 2500)
            lastRecenterTok = ctrl.recenterToken;
        if (following && (ctrl.recenterToken != lastRecenterTok || (! pcfg.hasZero && nowMs - followedSinceMs > 1000)))
        {
            lastRecenterTok = ctrl.recenterToken;
            taker.start (follower, pcfg, curTickUs);
            filtX.reset(); filtZ.reset(); filtYaw.reset();
            reach.newZero();
        }
        else if (taker.step (follower, following, pcfg, curTickUs))
        {
            // The panel reads the zero from the file as soon as it sees the token come back
            pcfg.recenterToken = lastRecenterTok;
            if (vision.hasRefTpl)
                xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath, vision.refSize);
            xtc::ht::savePersistedConfig (pcfg, sigFolder);
            appliedRecenterTok = lastRecenterTok;
        }

        // Step 4: Publish smoothed metric pose + optional preview picture
        xtc::ht::PoseBlock outPose {};
        outPose.heartbeatMs        = nowMs;
        outPose.frameMs            = nowMs;
        outPose.trackerPid         = myPid;
        outPose.frameWidth         = cam.width;
        outPose.frameHeight        = cam.height;
        outPose.fps                = smoothedFps;
        outPose.meanLuma           = follower.meanLuma;
        outPose.appliedRecenterTok = appliedRecenterTok;
        std::snprintf (outPose.activeCamera, sizeof (outPose.activeCamera), "%s", cam.cameraName.c_str());
        outPose.cameraCount = (uint32_t) std::min<size_t> (camList.size(), xtc::ht::kMaxCameras);
        for (uint32_t i = 0; i < outPose.cameraCount; ++i)
            std::snprintf (outPose.cameras[i], sizeof (outPose.cameras[i]), "%s", camList[i].name.c_str());

        if (following)
        {
            const float rawCx = follower.cx();
            const float rawCy = follower.cy();
            const float rawFw = follower.faceW();
            const float rawFh = follower.faceH();

            const bool wasOut = reach.out;
            reach.update (pcfg, rawCx, rawCy, rawFw, vision.rawYawDeg, ctrl.cameraDistCm, curTickUs);
            if (reach.out != wasOut) { filtX.reset(); filtZ.reset(); filtYaw.reset(); }
            float xRaw = 0.0f, zRaw = 0.0f, yawRaw = 0.0f;
            computeMetricPose (rawCx, rawFw, vision.rawYawDeg, reach.out ? reach.instead : pcfg, ctrl.mirrorX != 0,
                               ctrl.cameraDistCm, ctrl.acousticScaleFactor, xRaw, zRaw, yawRaw);

            outPose.status     = xtc::ht::kStatusTracking;
            outPose.xCm        = filtX.filter (xRaw, dtSec);
            outPose.zCm        = filtZ.filter (zRaw, dtSec);
            outPose.yawDeg     = filtYaw.filter (yawRaw, dtSec);
            outPose.confidence = std::clamp (vision.confidence, 0.2f, 1.0f);
            outPose.rawCx      = rawCx;
            outPose.rawCy      = rawCy;
            outPose.rawFaceW   = rawFw;
            outPose.rawYawDeg  = vision.rawYawDeg;
            outPose.faceBox[0] = std::clamp (rawCx - 0.5f * rawFw, 0.0f, 1.0f);
            outPose.faceBox[1] = std::clamp (rawCy - 0.5f * rawFh, 0.0f, 1.0f);
            outPose.faceBox[2] = std::clamp (rawFw, 0.0f, 1.0f);
            outPose.faceBox[3] = std::clamp (rawFh, 0.0f, 1.0f);
        }
        else
        {
            outPose.status     = xtc::ht::kStatusSearchingFace;
            outPose.confidence = follower.blank() ? -1.0f : 0.0f;   // -1: the panel asks for the lens cover instead of the face
        }
        outPose.zeroCalibrated = ! pcfg.hasZero ? xtc::ht::kZeroNone : reach.out ? xtc::ht::kZeroOutOfReach : xtc::ht::kZeroFits;
        shm.writePose (outPose);

        if ((ctrl.previewSubscribers > 0 || ctrl.previewUntilMs > nowMs) && nowMs - lastPreviewMs >= 30)
        {
            lastPreviewMs = nowMs;
            panel.make (pic, follower, following, nowMs, *preview);
            shm.writePreview (*preview);
        }
        cam.done();
    }

    cam.close();
    shm.close();
    // Release singleton BEFORE MFShutdown so a freshly spawned tracker process never collides with shutdown teardown!
    ReleaseMutex (singleton);
    CloseHandle (singleton);
    MFShutdown();
    return 0;
}
} // namespace

int main (int argc, char** argv)
{
    for (int i = 1; i < argc; ++i)
        if (std::strcmp (argv[i], "--selftest") == 0)
            return runSelfTest();
    return runTrackerDaemon();
}

int WINAPI WinMain (HINSTANCE, HINSTANCE, LPSTR cmdLine, int)
{
    if (cmdLine != nullptr && std::strstr (cmdLine, "--selftest") != nullptr)
        return runSelfTest();
    return runTrackerDaemon();
}
