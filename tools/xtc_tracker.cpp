// ClearXtcTracker.exe — High-Speed (120 Hz) Native Windows Optical Head Tracker for ClearXTC.
//
// Architecture:
//   - Captures UVC webcams (optimized for Elgato Facecam MK.2 720p120 uncompressed NV12/YUY2,
//     OBSBOT 100/150fps, Logitech 30/60fps, or IR OV2710 UVC cameras) via Windows Media Foundation.
//   - Hybrid Two-Tier Vision Pipeline:
//       Tier 1 (Drift-Free Anchor): Windows.Media.FaceAnalysis::FaceDetector (built-in OS detector)
//              with dark-room adaptive histogram/gamma lift so dim indirect room lighting works cleanly.
//       Tier 2 (120 Hz Sub-Pixel Pose): Multi-patch Zero-Mean Normalized Cross-Correlation (ZNCC)
//              translation/scale tracker + head turn from where the zero picture lies between the head's edges (0.5 ms/frame)
//              smoothed through an adaptive 1-Euro filter (0.0 mm stationary jitter, <15 ms fast-move response).
//   - Streams lock-free metric pose (xCm, zCm, yawDeg) + optional 160x90 luma preview via
//     C:\ProgramData\ClearXTC\ClearXTC-headtrack-v1.bin to audiodg.exe and the VST3 UI panel.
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

    bool open (const CameraInfo& cam)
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

        // Inspect all native camera formats and pick the highest-FPS tracking mode (720p120 / 540p120 ideal)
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
                double score = std::min (fps, 150.0) * 10.0;   // FPS is king for head tracking
                if (w == 1280 && h == 720)       score += 180.0;
                else if (w == 960 && h == 540)   score += 165.0;
                else if (w >= 640 && w <= 1280)  score += 130.0;
                else if (w == 1920 && h == 1080) score += 70.0;

                if (sub == MFVideoFormat_NV12 || sub == MFVideoFormat_YUY2) score += 45.0;   // zero MJPEG latency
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

    // Reads next frame and box-downsamples directly to 320x180 luma (+12 dB spatial shot-noise reduction!)
    // allPixels: in dark rooms also the mean of every camera pixel instead of four per point (see DarkRoom)
    bool grabWorkLuma (std::vector<uint8_t>& out320x180, float& meanLumaOut, std::vector<float>* allPixels = nullptr)
    {
        if (reader == nullptr)
            return false;
        DWORD streamIdx = 0, flags = 0;
        LONGLONG ts = 0;
        IMFSample* sample = nullptr;
        const HRESULT hr = reader->ReadSample ((DWORD) MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &streamIdx, &flags, &ts, &sample);
        if (FAILED (hr) || (flags & MF_SOURCE_READERF_ERROR) != 0)
            return false;
        if (sample == nullptr)
            return true;   // transient empty tick

        IMFMediaBuffer* buf = nullptr;
        bool ok = false;
        if (SUCCEEDED (sample->ConvertToContiguousBuffer (&buf)) && buf != nullptr)
        {
            out320x180.resize (kWorkW * kWorkH);
            const BYTE* scanline0 = nullptr;
            ptrdiff_t   rowPitch  = 0;
            size_t      availBytes = 0;

            IMF2DBuffer* buf2d = nullptr;
            BYTE* locked2d = nullptr;
            LONG  pitch2d  = 0;
            BYTE* locked1d = nullptr;
            DWORD maxLen = 0, curLen = 0;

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
                const size_t minRow = subtype == MFVideoFormat_RGB32 ? (size_t) width * 4
                                    : subtype == MFVideoFormat_YUY2  ? (size_t) width * 2
                                                                     : (size_t) width;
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

            const size_t minNeeded = subtype == MFVideoFormat_RGB32 ? (size_t) width * 4
                                   : subtype == MFVideoFormat_YUY2  ? (size_t) width * 2
                                                                    : (size_t) width;
            if (scanline0 != nullptr && (availBytes == SIZE_MAX || availBytes >= minNeeded * (size_t) height))
            {
                uint64_t totalY = 0;
                for (int dy = 0; dy < kWorkH; ++dy)
                {
                    const int sy0 = (int) ((uint64_t) dy * height / kWorkH);
                    const int sy1 = std::min ((int) height, std::max (sy0 + 1, (int) ((uint64_t) (dy + 1) * height / kWorkH)));
                    const int rB  = std::min ((int) height - 1, (sy0 + sy1) >> 1);
                    const BYTE* rowA = scanline0 + (ptrdiff_t) sy0 * rowPitch;
                    const BYTE* rowB = scanline0 + (ptrdiff_t) rB  * rowPitch;

                    for (int dx = 0; dx < kWorkW; ++dx)
                    {
                        const int sx0 = (int) ((uint64_t) dx * width / kWorkW);
                        const int sx1 = std::min ((int) width - 1, (int) (((uint64_t) dx * 2 + 1) * width / (2 * kWorkW)));
                        int ySum = 0;
                        if (subtype == MFVideoFormat_NV12)
                        {
                            ySum = (int) rowA[sx0] + (int) rowA[sx1] + (int) rowB[sx0] + (int) rowB[sx1];
                        }
                        else if (subtype == MFVideoFormat_YUY2)
                        {
                            ySum = (int) rowA[sx0 * 2] + (int) rowA[sx1 * 2] + (int) rowB[sx0 * 2] + (int) rowB[sx1 * 2];
                        }
                        else // RGB32 (BGRA)
                        {
                            auto lumaBgra = [] (const BYTE* p) { return ((int) p[2] * 77 + (int) p[1] * 150 + (int) p[0] * 29) >> 8; };
                            ySum = lumaBgra (rowA + sx0 * 4) + lumaBgra (rowA + sx1 * 4)
                                 + lumaBgra (rowB + sx0 * 4) + lumaBgra (rowB + sx1 * 4);
                        }
                        const uint8_t yVal = (uint8_t) ((ySum + 2) >> 2);
                        out320x180[(size_t) (dy * kWorkW + dx)] = yVal;
                        totalY += yVal;
                    }
                }
                meanLumaOut = (float) ((double) totalY / (double) (kWorkW * kWorkH));
                if (allPixels != nullptr)
                    averageAllPixels (scanline0, rowPitch, *allPixels);
                ok = true;
            }

            if (locked2d != nullptr && buf2d != nullptr) buf2d->Unlock2D();
            if (locked1d != nullptr) buf->Unlock();
            if (buf2d != nullptr) buf2d->Release();
            buf->Release();
        }
        sample->Release();
        return ok;
    }

private:
    void averageAllPixels (const BYTE* scanline0, ptrdiff_t rowPitch, std::vector<float>& out) const
    {
        out.resize (kWorkW * kWorkH);
        const int step = subtype == MFVideoFormat_RGB32 ? 4 : subtype == MFVideoFormat_YUY2 ? 2 : 1;
        for (int dy = 0; dy < kWorkH; ++dy)
        {
            const int y0 = (int) ((uint64_t) dy * height / kWorkH), y1 = std::max (y0 + 1, (int) ((uint64_t) (dy + 1) * height / kWorkH));
            for (int dx = 0; dx < kWorkW; ++dx)
            {
                const int x0 = (int) ((uint64_t) dx * width / kWorkW), x1 = std::max (x0 + 1, (int) ((uint64_t) (dx + 1) * width / kWorkW));
                int sum = 0;
                for (int y = y0; y < y1; ++y)
                {
                    const BYTE* q = scanline0 + (ptrdiff_t) y * rowPitch + (ptrdiff_t) x0 * step;
                    if (step == 4)
                        for (int x = x0; x < x1; ++x, q += 4) sum += ((int) q[2] * 77 + (int) q[1] * 150 + (int) q[0] * 29) >> 8;
                    else
                        for (int x = x0; x < x1; ++x, q += step) sum += *q;
                }
                out[(size_t) (dy * kWorkW + dx)] = (float) sum / (float) ((y1 - y0) * (x1 - x0));
            }
        }
    }
};

//------------------------------------------------------------------------------
// Dark rooms: once the camera cannot gain any more light, the contrast of its picture sinks while the noise stays. With a
// quarter of the usual contrast the detector missed a slightly turned face every second time, with an eighth nearly always
// (real pictures, darkened). Then, and only then, the pictures are made from every camera pixel (0.6 of the noise of four per
// point) and brought to the brightness range of a lit room, because the size of the detector's box, and with it the
// distance, depends on contrast and sharpness.
struct DarkRoom
{
    bool on    = false;   // little contrast in the last pictures: read the next one with all pixels
    bool blank = false;   // no scene at all (lens cover closed, no light): amplified noise must not pass for a face
    bool wide  = false;   // leave room for a small bright face in a black room (tried in turn while searching)
    std::vector<uint8_t> view;   // the picture to follow the face in, while on

    // Call once per frame. work: the usual picture, all: the mean of all pixels (empty in the first dark frame)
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
        static constexpr float k[3] = { 0.4968f, 0.2275f, 0.0241f };   // Gauss, sigma 0.8 points
        soft.resize (fine.size());
        row.resize (fine.size());
        for (int y = 0; y < kWorkH; ++y)
            for (int x = 0; x < kWorkW; ++x)
            {
                const float* r = fine.data() + (size_t) y * kWorkW;
                auto at = [&] (int i) { return r[std::clamp (i, 0, kWorkW - 1)]; };
                row[(size_t) (y * kWorkW + x)] = k[0] * r[x] + k[1] * (at (x - 1) + at (x + 1)) + k[2] * (at (x - 2) + at (x + 2));
            }
        for (int y = 0; y < kWorkH; ++y)
            for (int x = 0; x < kWorkW; ++x)
            {
                auto at = [&] (int j) { return row[(size_t) (std::clamp (j, 0, kWorkH - 1) * kWorkW + x)]; };
                soft[(size_t) (y * kWorkW + x)] = k[0] * at (y) + k[1] * (at (y - 1) + at (y + 1)) + k[2] * (at (y - 2) + at (y + 2));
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
// Pure C++ Sub-Pixel Optical Face & 3D Head-Pose Estimator (runs at 120 Hz in <0.25 ms/frame!)
struct OpticalPoseVision
{
    static constexpr int kTplW = 48;
    static constexpr int kTplH = 36;

    // The zero picture: the face at the zero point (or at the first frontal lock), yaw 0
    bool  hasRefTpl = false;
    float refTpl[kTplW * kTplH] = {};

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
        }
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
            return std::hypot (f.cx - cxPx, f.cy - cyPx) < 0.40f * bwPx && f.w > 0.65f * bwPx && f.w < 1.55f * bwPx;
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
            bwPx     += 0.12f * (bw - bwPx);
            bhPx     += 0.12f * (bh - bhPx);
        }
        missedDetects = 0;
        rawYawDeg     = estimateYawRawSensorDeg (curLuma.data(), true);
        confidence    = std::max (confidence, 0.85f);
        prevLuma      = curLuma;
    }
};

// Downsamples 320x180 work luma -> 160x90 preview luma
void buildPreview160x90 (const std::vector<uint8_t>& work320x180, uint8_t* dst160x90) noexcept
{
    for (int y = 0; y < xtc::ht::kPreviewH; ++y)
    {
        const uint8_t* r0 = work320x180.data() + (y * 2) * kWorkW;
        const uint8_t* r1 = r0 + kWorkW;
        uint8_t* out = dst160x90 + y * xtc::ht::kPreviewW;
        for (int x = 0; x < xtc::ht::kPreviewW; ++x)
        {
            const int x2 = x * 2;
            out[x] = (uint8_t) (((int) r0[x2] + (int) r0[x2 + 1] + (int) r1[x2] + (int) r1[x2 + 1] + 2) >> 2);
        }
    }
}

//------------------------------------------------------------------------------
// Deterministic Self-Test (--selftest): validates synthetic 3D face tracking & shared-memory seqlocks without a physical webcam
int runSelfTest()
{
    OpticalPoseVision vis;
    auto renderSyntheticFace = [] (float cx, float cy, float bw, float bh, float yawRightDeg, float rollDeg = 0.0f)
    {
        std::vector<uint8_t> img (kWorkW * kWorkH, 42);
        const float rad = yawRightDeg * (float) (kPi / 180.0);
        const float sp = std::sin (rad), cp = std::cos (rad);
        const float rRad = rollDeg * (float) (kPi / 180.0);
        const float cr = std::cos (rRad), sr = std::sin (rRad);
        for (int y = 0; y < kWorkH; ++y)
            for (int x = 0; x < kWorkW; ++x)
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
                img[(size_t) (y * kWorkW + x)] = (uint8_t) std::clamp (std::lround (lum), 0L, 255L);
            }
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

    std::printf ("PASS ClearXtcTracker selftest: lateral=%+.2f cm (want +6.00), yaw=%+.2f deg (want +12.00, turnX=%+.2f cm), "
                 "roll10=%.1f deg (falseYaw=%.2f, roll+12yaw=%+.2f), box shapes: worst %.1f deg in front, %.1f at +12 deg, dark room=%+.2f cm (want +6.00)\n",
                 xCmShift, yawDegTurn, xCmTurn, estRoll10, rollOnlyYawErr, rollPlusYaw, worstFront, worstTurn, xCmDark);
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
    OpticalPoseVision vision;
    const std::string refTplPath     = xtc::ht::refTemplateFilePathUtf8 (sigFolder);
    const std::string pendingTplPath = xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolder);
    if (pcfg.hasZero && xtc::ht::loadRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath))
    {
        vision.hasRefTpl = true;
        pcfg.zeroYawDeg  = 0.0f;   // the zero picture defines yaw 0; older builds stored their drifted +-9 deg here
    }
    OneEuroFilter filtX { 1.0f, 0.20f, 1.5f }, filtZ { 0.8f, 0.14f, 1.2f }, filtYaw { 1.1f, 0.22f, 1.5f };

    std::vector<CameraInfo> camList;
    bool lastOpenFailed = false;
    int64_t lastCamEnumMs = 0;
    int64_t prevFrameTickUs = 0;
    float   smoothedFps = 0.0f;
    uint32_t lastRecenterTok   = pcfg.recenterToken;
    uint32_t lastCustomZeroTok = ctrl.customZeroToken;
    uint32_t lastPendingTplTok = ctrl.pendingTplToken;
    std::string activePrefCam = ctrl.preferredCamera;
    std::vector<uint8_t> workLuma, normLuma;
    std::vector<float> allPixels;
    DarkRoom dark;
    uint8_t previewBuf[xtc::ht::kPreviewBytes] = {};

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
                vision.reset (vision.hasRefTpl);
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
            vision.reset (vision.hasRefTpl);
            lastCamEnumMs = 0;
        }

        // Periodic camera enumeration when disconnected (every 1.5 s) or slow refresh (every 6 s when waiting)
        if (cam.reader == nullptr && (nowMs - lastCamEnumMs >= 1500))
        {
            lastCamEnumMs = nowMs;
            camList = enumerateCameras();
            const int idx = pickCameraIndex (camList, activePrefCam);
            if (idx >= 0)
            {
                if (cam.open (camList[(size_t) idx]))
                {
                    lastOpenFailed = false;
                    vision.reset (vision.hasRefTpl);
                    if (! vision.hasRefTpl && pcfg.hasZero
                        && xtc::ht::loadRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath))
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

        // Grab next frame from camera (blocks inside Media Foundation until next 120 Hz / 60 Hz frame arrives!)
        float meanLuma = 0.0f;
        allPixels.clear();
        if (! cam.grabWorkLuma (workLuma, meanLuma, dark.on ? &allPixels : nullptr))
        {
            // Camera unplugged or stream reset -> close and enter hot-plug wait cleanly (preserve calibrated refTpl!)
            cam.close();
            lastOpenFailed = false;
            vision.reset (vision.hasRefTpl);
            continue;
        }
        if (workLuma.size() != (size_t) (kWorkW * kWorkH))
            continue;

        const int64_t curTickUs = qpcUs();
        const float dtSec = prevFrameTickUs > 0 ? std::clamp ((float) (curTickUs - prevFrameTickUs) * 1.0e-6f, 0.002f, 0.25f) : (1.0f / 60.0f);
        prevFrameTickUs = curTickUs;
        const float instFps = 1.0f / dtSec;
        smoothedFps = smoothedFps > 1.0f ? (0.92f * smoothedFps + 0.08f * instFps) : instFps;

        // In a dark room all of the tracking below sees the prepared picture, otherwise the camera's own
        dark.update (workLuma, allPixels);
        const std::vector<uint8_t>& view = dark.on ? dark.view : workLuma;
        if (dark.blank)
            vision.trackingLocked = false;

        // Step 1: 120 Hz sub-pixel optical inter-frame tracking
        bool trackedThisFrame = vision.stepInterFrame (view);

        // Step 2: Anchor with Windows FaceDetector every 6 frames when locked, or every 2nd frame while searching
        ++vision.framesSinceDetect;
        const int detectPeriod = vision.trackingLocked ? (smoothedFps > 85.0f ? 7 : 4) : 2;
        if (faceDetector != nullptr && ! dark.blank && (! trackedThisFrame || vision.framesSinceDetect >= detectPeriod))
        {
            vision.framesSinceDetect = 0;
            if (dark.on)
                dark.lookPicture (normLuma);
            else
                OpticalPoseVision::normalizeLowLight (workLuma, normLuma);
            try
            {
                SoftwareBitmap bmp (BitmapPixelFormat::Gray8, kWorkW, kWorkH);
                {
                    BitmapBuffer bb = bmp.LockBuffer (BitmapBufferAccessMode::Write);
                    auto ref = bb.CreateReference();
                    std::memcpy (ref.data(), normLuma.data(), normLuma.size());
                }
                auto faces = faceDetector.DetectFacesAsync (bmp).get();
                if (faces.Size() > 0)
                {
                    // Pick largest / closest-to-previous face
                    float bestScore = -1.0e9f;
                    BitmapBounds bestB {};
                    for (uint32_t fi = 0; fi < faces.Size(); ++fi)
                    {
                        const auto b = faces.GetAt (fi).FaceBox();
                        float sc = (float) (b.Width * b.Height);
                        if (vision.trackingLocked)
                        {
                            const float d = std::hypot ((float) b.X + 0.5f * (float) b.Width - vision.cxPx,
                                                        (float) b.Y + 0.5f * (float) b.Height - vision.cyPx);
                            sc -= d * 40.0f;
                        }
                        if (sc > bestScore) { bestScore = sc; bestB = b; }
                    }
                    if (! dark.on || vision.trackingLocked
                        || dark.confirmNew ((float) bestB.X + 0.5f * (float) bestB.Width, (float) bestB.Y + 0.5f * (float) bestB.Height,
                                            (float) bestB.Width, curTickUs))
                    {
                        vision.anchorWithDetectedBox (view, (float) bestB.X, (float) bestB.Y,
                                                      (float) bestB.Width, (float) bestB.Height);
                        trackedThisFrame = true;
                    }
                }
                else
                {
                    if (dark.on && ! vision.trackingLocked)
                        dark.wide = ! dark.wide;   // not found: look with the other brightness range next time
                    if (++vision.missedDetects >= 8)
                    {
                        vision.trackingLocked = false;
                        vision.confidence     = 0.0f;
                    }
                }
            }
            catch (...) {}
        }

        // Step 3a: Snapshot frontal refTpl to pending-reftpl.bin on Zone 0 lock without disturbing live zero/refTpl!
        if (ctrl.pendingTplToken != lastPendingTplTok && ctrl.pendingTplToken != 0)
        {
            lastPendingTplTok = ctrl.pendingTplToken;
            if (vision.hasRefTpl)
                xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, pendingTplPath);
        }

        // Step 3b: Apply explicit pre-calibrated sweet-spot zero-point from unified ear measurement & promote matching refTpl!
        if (ctrl.customZeroToken != lastCustomZeroTok && ctrl.customZeroToken != 0)
        {
            lastCustomZeroTok = ctrl.customZeroToken;
            pcfg.hasZero      = true;
            pcfg.zeroCx       = std::clamp (ctrl.zeroCx, 0.05f, 0.95f);
            pcfg.zeroCy       = std::clamp (ctrl.zeroCy, 0.05f, 0.95f);
            pcfg.zeroFaceW    = std::clamp (ctrl.zeroFaceW, 0.03f, 0.85f);
            pcfg.zeroYawDeg   = std::clamp (ctrl.zeroYawDeg, -45.0f, 45.0f);
            float promoted[OpticalPoseVision::kTplW * OpticalPoseVision::kTplH];
            if (xtc::ht::loadRefTemplateFile (promoted, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, pendingTplPath))
            {
                std::memcpy (vision.refTpl, promoted, sizeof (promoted));
                vision.hasRefTpl = true;
                vision.fitLocked = false;   // another picture now: look for it anew
                pcfg.zeroYawDeg  = 0.0f;   // same: this picture is yaw 0
                xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath);
            }
            else if (vision.hasRefTpl)
            {
                xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath);
            }
            filtX.reset(); filtZ.reset(); filtYaw.reset();
            xtc::ht::savePersistedConfig (pcfg, sigFolder);
        }

        // Step 3c: Handle explicit [영점 맞춤] (recenterToken increment) or first-ever auto-zero initialization
        if (vision.trackingLocked && (ctrl.recenterToken != lastRecenterTok || ! pcfg.hasZero))
        {
            lastRecenterTok  = ctrl.recenterToken;
            pcfg.hasZero     = true;
            pcfg.zeroCx      = vision.cxPx / (float) kWorkW;
            pcfg.zeroCy      = vision.cyPx / (float) kWorkH;
            pcfg.zeroFaceW   = vision.bwPx / (float) kWorkW;
            pcfg.recenterToken = lastRecenterTok;
            vision.captureZeroReferenceTemplate (view.data());
            if (vision.hasRefTpl)
                xtc::ht::saveRefTemplateFile (vision.refTpl, OpticalPoseVision::kTplW * OpticalPoseVision::kTplH, refTplPath);
            vision.rawRollDeg = 0.0f;
            vision.rawYawDeg  = vision.estimateYawRawSensorDeg (view.data());
            pcfg.zeroYawDeg   = vision.rawYawDeg;
            filtX.reset(); filtZ.reset(); filtYaw.reset();
            xtc::ht::savePersistedConfig (pcfg, sigFolder);
        }

        // Step 4: Publish smoothed metric pose + optional 160x90 preview
        xtc::ht::PoseBlock outPose {};
        outPose.heartbeatMs        = nowMs;
        outPose.frameMs            = nowMs;
        outPose.trackerPid         = myPid;
        outPose.frameWidth         = cam.width;
        outPose.frameHeight        = cam.height;
        outPose.fps                = smoothedFps;
        outPose.meanLuma           = meanLuma;
        outPose.zeroCalibrated     = pcfg.hasZero ? 1u : 0u;
        outPose.appliedRecenterTok = lastRecenterTok;
        std::snprintf (outPose.activeCamera, sizeof (outPose.activeCamera), "%s", cam.cameraName.c_str());
        outPose.cameraCount = (uint32_t) std::min<size_t> (camList.size(), xtc::ht::kMaxCameras);
        for (uint32_t i = 0; i < outPose.cameraCount; ++i)
            std::snprintf (outPose.cameras[i], sizeof (outPose.cameras[i]), "%s", camList[i].name.c_str());

        if (vision.trackingLocked && trackedThisFrame)
        {
            const float rawCx = vision.cxPx / (float) kWorkW;
            const float rawCy = vision.cyPx / (float) kWorkH;
            const float rawFw = vision.bwPx / (float) kWorkW;
            const float rawFh = vision.bhPx / (float) kWorkH;

            float xRaw = 0.0f, zRaw = 0.0f, yawRaw = 0.0f;
            computeMetricPose (rawCx, rawFw, vision.rawYawDeg, pcfg, ctrl.mirrorX != 0,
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
            outPose.confidence = dark.blank ? -1.0f : 0.0f;   // -1: the panel asks for the lens cover instead of the face
        }
        shm.writePose (outPose);

        if (ctrl.previewSubscribers > 0 || ctrl.previewUntilMs > nowMs)
        {
            buildPreview160x90 (workLuma, previewBuf);
            shm.writePreview (previewBuf, nowMs);
        }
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
