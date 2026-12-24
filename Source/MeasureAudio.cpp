#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <aclapi.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <functiondiscoverykeys_devpkey.h>
#include <ksmedia.h>
#include <sapi.h>

#include "MeasureAudio.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cwctype>
#include <filesystem>
#include <mutex>
#include <unordered_set>

namespace xtc::meas
{
namespace
{
std::wstring wide (const std::string& s)
{
    const int n = MultiByteToWideChar (CP_UTF8, 0, s.c_str(), -1, nullptr, 0);
    std::wstring w ((size_t) std::max (0, n - 1), L'\0');
    if (n > 1) MultiByteToWideChar (CP_UTF8, 0, s.c_str(), -1, w.data(), n);
    return w;
}

std::string utf8 (const wchar_t* w)
{
    const int n = WideCharToMultiByte (CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    std::string s ((size_t) std::max (0, n - 1), '\0');
    if (n > 1) WideCharToMultiByte (CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr);
    return s;
}

bool containsNoCase (const std::string& text, const std::string& part)
{
    auto low = [] (const std::string& s)
    {
        auto w = wide (s);
        for (auto& c : w) c = (wchar_t) std::towlower (c);
        return w;
    };
    return low (text).find (low (part)) != std::wstring::npos;
}

struct Com
{
    HRESULT hr;
    Com() : hr (CoInitializeEx (nullptr, COINIT_MULTITHREADED)) {}
    ~Com() { if (SUCCEEDED (hr)) CoUninitialize(); }
};

template <typename T> struct Ptr
{
    T* p = nullptr;
    ~Ptr() { if (p) p->Release(); }
    T** operator&() { return &p; }
    T* operator->() const { return p; }
    explicit operator bool() const { return p != nullptr; }
};

std::string nameOf (IMMDevice* d)
{
    std::string name;
    Ptr<IPropertyStore> ps;
    if (SUCCEEDED (d->OpenPropertyStore (STGM_READ, &ps)))
    {
        PROPVARIANT v; PropVariantInit (&v);
        if (SUCCEEDED (ps->GetValue (PKEY_Device_FriendlyName, &v)) && v.vt == VT_LPWSTR) name = utf8 (v.pwszVal);
        PropVariantClear (&v);
    }
    return name;
}

std::string idOf (IMMDevice* d)
{
    std::string id;
    LPWSTR w = nullptr;
    if (SUCCEEDED (d->GetId (&w))) { id = utf8 (w); CoTaskMemFree (w); }
    return id;
}

bool matchesDevicePart (const std::string& name, const std::string& id, const std::string& part)
{
    if (containsNoCase (name, part) || containsNoCase (id, part))
        return true;
    const auto lb = part.find ('{'), rb = part.find ('}', lb == std::string::npos ? 0 : lb);
    if (lb != std::string::npos && rb != std::string::npos && rb > lb + 4)
    {
        const auto guid = part.substr (lb, rb - lb + 1);
        if (containsNoCase (id, guid))
            return true;
    }
    return false;
}

IMMDevice* findDevice (EDataFlow flow, const std::string& part)
{
    Ptr<IMMDeviceEnumerator> en;
    if (FAILED (CoCreateInstance (__uuidof (MMDeviceEnumerator), nullptr, CLSCTX_ALL, IID_PPV_ARGS (&en)))) return nullptr;
    IMMDevice* dev = nullptr;
    if (part.empty() || (part.size() == 3 && containsNoCase (part, "all")))
    {
        en->GetDefaultAudioEndpoint (flow, eConsole, &dev);
        return dev;
    }
    Ptr<IMMDeviceCollection> all; UINT count = 0;
    if (SUCCEEDED (en->EnumAudioEndpoints (flow, DEVICE_STATE_ACTIVE, &all)) && SUCCEEDED (all->GetCount (&count)))
        for (UINT i = 0; i < count && dev == nullptr; ++i)
        {
            IMMDevice* d = nullptr;
            if (FAILED (all->Item (i, &d))) continue;
            if (matchesDevicePart (nameOf (d), idOf (d), part)) dev = d; else d->Release();
        }
    return dev;
}

struct Stream
{
    IAudioClient* client = nullptr;
    WAVEFORMATEX* wf = nullptr;
    UINT32 frames = 0;
    bool open (IMMDevice* dev, std::string& error, DWORD streamFlags = 0)
    {
        if (dev == nullptr || FAILED (dev->Activate (__uuidof (IAudioClient), CLSCTX_ALL, nullptr, (void**) &client)))
        { error = "소리 장치를 열지 못했습니다."; return false; }
        if (FAILED (client->GetMixFormat (&wf))) { error = "소리 장치 형식을 읽지 못했습니다."; return false; }
        bool isFloat = wf->wFormatTag == WAVE_FORMAT_IEEE_FLOAT;
        if (wf->wFormatTag == WAVE_FORMAT_EXTENSIBLE) isFloat = ((WAVEFORMATEXTENSIBLE*) wf)->SubFormat == KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;
        if (! isFloat || wf->wBitsPerSample != 32) { error = "지원하지 않는 소리 장치 형식입니다(32비트 실수가 아님)."; return false; }
        if (FAILED (client->Initialize (AUDCLNT_SHAREMODE_SHARED, streamFlags, 2000000, 0, wf, nullptr)))
        { error = "소리 장치를 시작하지 못했습니다(다른 프로그램이 독점하고 있을 수 있음)."; return false; }
        client->GetBufferSize (&frames);
        return true;
    }
    ~Stream() { if (client) client->Release(); if (wf) CoTaskMemFree (wf); }
};

struct KeepAliveGen
{
    uint32_t rng = 0x517E1234u;
    float next() noexcept
    {
        rng = rng * 1664525u + 1013904223u;
        const double u1 = ((rng >> 8) / 16777216.0) - 0.5;
        rng = rng * 1664525u + 1013904223u;
        const double u2 = ((rng >> 8) / 16777216.0) - 0.5;
        return (float) ((u1 + u2) * 8.0e-5);   // TPDF ~ -89.7 dBFS RMS (-82 dBFS peak), inaudible & toggles 16/24-bit PCM
    }
};
} // namespace

void applyKeepAliveOutsideSweeps (const Sequence& s, double fs, std::vector<float>& L, std::vector<float>& R)
{
    const size_t n = std::min (L.size(), R.size());
    if (n == 0 || fs <= 0.0) return;

    // Quiet guard margin around every zone's sweep pair: 0.50 s before L sweep through 1.05 s after R sweep stays 100% untouched.
    constexpr double kPreGuardSec  = 0.50;
    constexpr double kPostGuardSec = 1.05;
    std::vector<std::pair<size_t, size_t>> quietRanges;
    quietRanges.reserve ((size_t) std::max (0, s.positions));
    for (int k = 0; k < s.positions; ++k)
    {
        const double t0 = std::max (0.0, s.startL (k) - kPreGuardSec);
        const double t1 = s.startR (k) + s.sweepSec + kPostGuardSec;
        const size_t i0 = std::min (n, (size_t) std::floor (t0 * fs));
        const size_t i1 = std::min (n, (size_t) std::ceil  (t1 * fs));
        if (i1 > i0) quietRanges.push_back ({ i0, i1 });
    }

    const size_t rampN = std::max<size_t> (1, (size_t) std::lround (0.005 * fs));
    KeepAliveGen genL { 0x517E1234u }, genR { 0x9E3779B9u };
    size_t rIdx = 0;
    for (size_t i = 0; i < n; ++i)
    {
        while (rIdx < quietRanges.size() && i >= quietRanges[rIdx].second)
            ++rIdx;
        if (rIdx < quietRanges.size() && i >= quietRanges[rIdx].first && i < quietRanges[rIdx].second)
            continue;   // strictly untouched inside sweep + deconvolution guard window

        float env = 1.0f;
        if (rIdx < quietRanges.size() && quietRanges[rIdx].first > i && quietRanges[rIdx].first - i < rampN)
            env = std::min (env, (float) (quietRanges[rIdx].first - i) / (float) rampN);
        if (rIdx > 0 && i >= quietRanges[rIdx - 1].second && i - quietRanges[rIdx - 1].second < rampN)
            env = std::min (env, (float) (i - quietRanges[rIdx - 1].second) / (float) rampN);

        L[i] += env * genL.next();
        R[i] += env * genR.next();
    }
}

std::vector<Device> listDevices (bool capture)
{
    Com com;
    std::vector<Device> out;
    Ptr<IMMDeviceEnumerator> en;
    if (FAILED (CoCreateInstance (__uuidof (MMDeviceEnumerator), nullptr, CLSCTX_ALL, IID_PPV_ARGS (&en)))) return out;
    Ptr<IMMDeviceCollection> all; UINT count = 0;
    if (FAILED (en->EnumAudioEndpoints (capture ? eCapture : eRender, DEVICE_STATE_ACTIVE, &all)) || FAILED (all->GetCount (&count))) return out;
    for (UINT i = 0; i < count; ++i)
    {
        Ptr<IMMDevice> d;
        if (SUCCEEDED (all->Item (i, &d))) out.push_back ({ nameOf (d.p), idOf (d.p) });
    }
    return out;
}

std::string findDeviceName (bool capture, const std::string& part)
{
    for (const auto& d : listDevices (capture))
        if (matchesDevicePart (d.name, d.id, part)) return d.name;
    return {};
}

bool playAndRecord (const std::string& outPart, const std::string& inPart, const Sequence& s, const Prompts* prompts,
                    std::vector<std::vector<float>>* rec, double* recFs, std::string& error,
                    const std::function<void (double)>& progress, const std::atomic<bool>* cancel)
{
    Com com;
    Ptr<IMMDevice> outDev;
    outDev.p = findDevice (eRender, outPart);
    if (! outDev) { error = "출력 장치를 찾지 못했습니다: " + outPart; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    const double fsOut = out.wf->nSamplesPerSec;
    const int chOut = out.wf->nChannels;
    std::vector<float> L, R;
    makeSequence (s, fsOut, L, R, prompts);
    applyKeepAliveOutsideSweeps (s, fsOut, L, R);
    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 장치를 열지 못했습니다."; return false; }

    Stream in;
    Ptr<IMMDevice> inDev;
    Ptr<IAudioCaptureClient> cap;
    int chIn = 0;
    if (rec != nullptr)
    {
        inDev.p = findDevice (eCapture, inPart);
        if (! inDev) { error = "입력 장치를 찾지 못했습니다: " + inPart; return false; }
        if (! in.open (inDev.p, error)) return false;
        if (FAILED (in.client->GetService (IID_PPV_ARGS (&cap)))) { error = "입력 장치를 열지 못했습니다."; return false; }
        chIn = in.wf->nChannels;
        *recFs = in.wf->nSamplesPerSec;
        rec->assign ((size_t) std::max (chIn, 2), {});
        in.client->Start();
    }
    size_t written = 0;
    out.client->Start();
    const ULONGLONG t0 = GetTickCount64();
    ULONGLONG lastProgress = 0;
    bool ok = true;
    while (GetTickCount64() - t0 < (ULONGLONG) (s.length() * 1000.0) + 1500)
    {
        if (cancel != nullptr && cancel->load()) { error = "측정을 멈췄습니다."; ok = false; break; }
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad)))
        {
            error = "측정음 출력 장치가 중간에 끊겼습니다(TV나 스피커가 꺼졌거나 장치가 바뀌었을 수 있음). 다시 측정하세요.";
            ok = false;
            break;
        }
        const UINT32 n = std::min<UINT32> (out.frames - pad, (UINT32) (written < L.size() ? L.size() - written : 0));
        BYTE* p = nullptr;
        if (n > 0 && SUCCEEDED (rr->GetBuffer (n, &p)))
        {
            float* f = (float*) p;
            for (UINT32 i = 0; i < n; ++i)
                for (int c = 0; c < chOut; ++c) f[(size_t) i * chOut + c] = c == 0 ? L[written + i] : c == 1 ? R[written + i] : 0.0f;
            rr->ReleaseBuffer (n, 0);
            written += n;
        }
        if (cap)
        {
            UINT32 ps = 0;
            HRESULT hr = S_OK;
            while (SUCCEEDED (hr = cap->GetNextPacketSize (&ps)) && ps > 0)
            {
                BYTE* d = nullptr; UINT32 fr = 0; DWORD flags = 0;
                if (FAILED (hr = cap->GetBuffer (&d, &fr, &flags, nullptr, nullptr))) break;
                const float* f = (const float*) d;
                const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
                for (UINT32 i = 0; i < fr; ++i)
                    for (int c = 0; c < chIn; ++c) (*rec)[(size_t) c].push_back (silent ? 0.0f : f[(size_t) i * chIn + c]);
                cap->ReleaseBuffer (fr);
            }
            if (FAILED (hr))
            {
                error = "녹음 장치가 중간에 끊겼습니다(USB 연결을 확인하세요). 다시 측정하세요.";
                ok = false;
                break;
            }
        }
        const ULONGLONG now = GetTickCount64() - t0;
        if (progress && now - lastProgress >= 50) { lastProgress = now; progress ((double) now / 1000.0); }
        Sleep (5);
    }
    out.client->Stop();
    if (cap) in.client->Stop();
    if (ok && written < L.size())
    {
        error = "측정음을 끝까지 재생하지 못했습니다(소리 장치가 멈췄을 수 있음). 다시 측정하세요.";
        ok = false;
    }
    if (rec != nullptr && chIn == 1) (*rec)[1] = (*rec)[0];
    return ok;
}

bool playCustomAndRecord (const std::string& outPart, const std::string& inPart,
                          const std::function<bool (double fsOut, int chOut, std::vector<std::vector<float>>& chBuffers, std::string& err)>& buildAudio,
                          std::vector<std::vector<float>>* rec, double* recFs, std::string& error,
                          const std::function<void (double)>& progress, const std::atomic<bool>* cancel)
{
    Com com;
    Ptr<IMMDevice> outDev;
    outDev.p = findDevice (eRender, outPart);
    if (! outDev) { error = "출력 장치를 찾지 못했습니다: " + outPart; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    const double fsOut = out.wf->nSamplesPerSec;
    const int chOut = out.wf->nChannels;

    std::vector<std::vector<float>> chBufs;
    if (! buildAudio || ! buildAudio (fsOut, chOut, chBufs, error) || chBufs.empty() || chBufs[0].empty())
    {
        if (error.empty()) error = "측정 신호를 생성하지 못했습니다.";
        return false;
    }
    const size_t totalFrames = chBufs[0].size();
    for (const auto& b : chBufs)
        if (b.size() != totalFrames) { error = "채널 버퍼 길이가 일치하지 않습니다."; return false; }

    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 장치를 열지 못했습니다."; return false; }

    Stream in;
    Ptr<IMMDevice> inDev;
    Ptr<IAudioCaptureClient> cap;
    int chIn = 0;
    if (rec != nullptr)
    {
        inDev.p = findDevice (eCapture, inPart);
        if (! inDev) { error = "입력 장치를 찾지 못했습니다: " + inPart; return false; }
        if (! in.open (inDev.p, error)) return false;
        if (FAILED (in.client->GetService (IID_PPV_ARGS (&cap)))) { error = "입력 장치를 열지 못했습니다."; return false; }
        chIn = in.wf->nChannels;
        *recFs = in.wf->nSamplesPerSec;
        rec->assign ((size_t) std::max (chIn, 2), {});
        in.client->Start();
    }

    size_t written = 0;
    out.client->Start();
    const double durSec = (double) totalFrames / fsOut;
    const ULONGLONG t0 = GetTickCount64();
    ULONGLONG lastProgress = 0;
    bool ok = true;
    while (GetTickCount64() - t0 < (ULONGLONG) (durSec * 1000.0) + 1800)
    {
        if (cancel != nullptr && cancel->load()) { error = "측정을 멈췄습니다."; ok = false; break; }
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad)))
        {
            error = "출력 장치가 중간에 끊겼습니다. 다시 시도하세요.";
            ok = false;
            break;
        }
        const UINT32 n = std::min<UINT32> (out.frames - pad, (UINT32) (written < totalFrames ? totalFrames - written : 0));
        BYTE* p = nullptr;
        if (n > 0 && SUCCEEDED (rr->GetBuffer (n, &p)))
        {
            float* f = (float*) p;
            const int nSrcCh = (int) chBufs.size();
            for (UINT32 i = 0; i < n; ++i)
                for (int c = 0; c < chOut; ++c)
                    f[(size_t) i * chOut + c] = c < nSrcCh ? chBufs[(size_t) c][written + i] : 0.0f;
            rr->ReleaseBuffer (n, 0);
            written += n;
        }
        if (cap)
        {
            UINT32 ps = 0;
            HRESULT hr = S_OK;
            while (SUCCEEDED (hr = cap->GetNextPacketSize (&ps)) && ps > 0)
            {
                BYTE* d = nullptr; UINT32 fr = 0; DWORD flags = 0;
                if (FAILED (hr = cap->GetBuffer (&d, &fr, &flags, nullptr, nullptr))) break;
                const float* f = (const float*) d;
                const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
                for (UINT32 i = 0; i < fr; ++i)
                    for (int c = 0; c < chIn; ++c) (*rec)[(size_t) c].push_back (silent ? 0.0f : f[(size_t) i * chIn + c]);
                cap->ReleaseBuffer (fr);
            }
            if (FAILED (hr))
            {
                error = "녹음 장치가 중간에 끊겼습니다(USB 연결 확인).";
                ok = false;
                break;
            }
        }
        const ULONGLONG now = GetTickCount64() - t0;
        if (progress && now - lastProgress >= 50) { lastProgress = now; progress ((double) now / 1000.0); }
        Sleep (5);
    }
    out.client->Stop();
    if (cap) in.client->Stop();
    if (ok && written < totalFrames)
    {
        error = "측정음을 끝까지 재생하지 못했습니다.";
        ok = false;
    }
    if (rec != nullptr && chIn == 1) (*rec)[1] = (*rec)[0];
    return ok;
}

bool playGuidedAndRecord (const std::string& outPart, const std::string& inPart,
                          const Sequence& s, const Prompts* prompts,
                          const std::function<GuidedPoseSample()>& readPose,
                          const std::function<void (int zoneIndex)>& onZoneLock,
                          GuidedScheduleOut& outSchedule,
                          std::vector<std::vector<float>>* rec, double* recFs, std::string& error,
                          const std::function<void (const GuidedProgress&)>& progress,
                          const std::atomic<bool>* cancel)
{
    outSchedule = GuidedScheduleOut {};
    if (s.positions <= 0) { error = "잘못된 측정 구역 수입니다."; return false; }

    Com com;
    Ptr<IMMDevice> outDev;
    outDev.p = findDevice (eRender, outPart);
    if (! outDev) { error = "출력 장치를 찾지 못했습니다: " + outPart; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    const double fsOut = out.wf->nSamplesPerSec;
    const int chOut = out.wf->nChannels;
    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 장치를 열지 못했습니다."; return false; }

    Stream in;
    Ptr<IMMDevice> inDev;
    Ptr<IAudioCaptureClient> cap;
    int chIn = 0;
    if (rec != nullptr)
    {
        inDev.p = findDevice (eCapture, inPart);
        if (! inDev) { error = "입력 장치를 찾지 못했습니다: " + inPart; return false; }
        if (! in.open (inDev.p, error)) return false;
        if (FAILED (in.client->GetService (IID_PPV_ARGS (&cap)))) { error = "입력 장치를 열지 못했습니다."; return false; }
        chIn = in.wf->nChannels;
        *recFs = in.wf->nSamplesPerSec;
        rec->assign ((size_t) std::max (chIn, 2), {});
        in.client->Start();
    }

    const double amp = std::pow (10.0, s.levelDb / 20.0);
    const auto sweepD = makeSweep (fsOut, amp, s.sweepSec);
    std::vector<float> sweepF (sweepD.size());
    for (size_t i = 0; i < sweepD.size(); ++i) sweepF[i] = (float) sweepD[i];

    auto makeBeep = [fsOut] (double freqHz, double durSec = 0.12)
    {
        const size_t n = std::max<size_t> (1, (size_t) std::lround (durSec * fsOut));
        std::vector<float> b (n);
        for (size_t i = 0; i < n; ++i)
            b[i] = (float) (0.035 * std::sin (kPi * (double) i / (double) n) * std::sin (2.0 * kPi * freqHz * (double) i / fsOut));
        return b;
    };
    auto resamplePrompt = [fsOut, amp] (const Prompt* p, double maxLenSec) -> std::vector<float>
    {
        if (p == nullptr || p->x.empty() || p->fs <= 0.0 || maxLenSec < 0.4) return {};
        double pk = 0.0;
        for (double v : p->x) pk = std::max (pk, std::abs (v));
        if (pk <= 0.0) return {};
        size_t b = 0, e = p->x.size();
        while (b < e && std::abs (p->x[b]) < 0.01 * pk) ++b;
        while (e > b && std::abs (p->x[e - 1]) < 0.01 * pk) --e;
        const size_t m = std::min ((size_t) ((double) (e - b) * fsOut / p->fs), (size_t) (maxLenSec * fsOut));
        const size_t fade = (size_t) (0.05 * fsOut);
        std::vector<float> y (m);
        for (size_t i = 0; i < m; ++i)
        {
            const double t = (double) b + (double) i * p->fs / fsOut;
            const size_t i0 = (size_t) t;
            const double fr = t - (double) i0;
            const double v = i0 + 1 < e ? p->x[i0] * (1.0 - fr) + p->x[i0 + 1] * fr : p->x[std::min (i0, e - 1)];
            const double env = (m - i < fade) ? (double) (m - i) / (double) fade : 1.0;
            y[i] = (float) (v * amp / pk * env);
        }
        return y;
    };

    const auto beepMove  = makeBeep (660.0, 0.12);
    const auto beepLock  = makeBeep (880.0, 0.12);
    const auto beepCount = makeBeep (1000.0, 0.12);
    const auto beepEnd1  = makeBeep (990.0, 0.12);

    // Continuous ring queue of scheduled stereo samples; guarantees exact sample-clock timestamps & zero clicks.
    // Non-sweep waits/prompts receive an inaudible (-90 dBFS RMS) TPDF keep-alive so HDMI/eARC/AVR never silence-gates,
    // while every sweep and its quiet guard margin (0.50 s pre-sweep, gapLR, 1.05 s post-sweep tail) stays strictly 0.0f.
    std::vector<float> qL, qR;
    size_t qRead = 0;
    uint64_t totalRendered = 0;
    KeepAliveGen kaL { 0x517E1234u }, kaR { 0x9E3779B9u };
    auto compactQueue = [&]
    {
        if (qRead > 32768 && qRead * 2 >= qL.size())
        {
            qL.erase (qL.begin(), qL.begin() + (ptrdiff_t) qRead);
            qR.erase (qR.begin(), qR.begin() + (ptrdiff_t) qRead);
            qRead = 0;
        }
    };
    auto queuedFrames = [&] () -> size_t { return qL.size() - qRead; };
    auto futureFrameIndex = [&] () -> uint64_t { return totalRendered + (uint64_t) queuedFrames(); };
    auto appendExactSilence = [&] (double sec)
    {
        const size_t n = (size_t) std::max<long> (0L, std::lround (sec * fsOut));
        qL.insert (qL.end(), n, 0.0f);
        qR.insert (qR.end(), n, 0.0f);
    };
    auto appendKeepAlive = [&] (size_t n)
    {
        qL.reserve (qL.size() + n);
        qR.reserve (qR.size() + n);
        for (size_t i = 0; i < n; ++i)
        {
            qL.push_back (kaL.next());
            qR.push_back (kaR.next());
        }
    };
    auto appendSilence = [&] (double sec)
    {
        const size_t n = (size_t) std::max<long> (0L, std::lround (sec * fsOut));
        appendKeepAlive (n);
    };
    auto appendMono = [&] (const std::vector<float>& clip, bool withKeepAlive = false)
    {
        if (! withKeepAlive)
        {
            qL.insert (qL.end(), clip.begin(), clip.end());
            qR.insert (qR.end(), clip.begin(), clip.end());
            return;
        }
        qL.reserve (qL.size() + clip.size());
        qR.reserve (qR.size() + clip.size());
        for (float v : clip)
        {
            qL.push_back (v + kaL.next());
            qR.push_back (v + kaR.next());
        }
    };
    auto appendSingleSpeaker = [&] (const std::vector<float>& clip, bool leftSpeaker)
    {
        if (leftSpeaker)
        {
            qL.insert (qL.end(), clip.begin(), clip.end());
            qR.insert (qR.end(), clip.size(), 0.0f);
        }
        else
        {
            qL.insert (qL.end(), clip.size(), 0.0f);
            qR.insert (qR.end(), clip.begin(), clip.end());
        }
    };

    // Build initial wait buffer (spoken prompt + 3-2-1 countdown beeps + inaudible keep-alive)
    if (s.wait >= 4.0)
    {
        const size_t waitN = (size_t) std::lround (s.wait * fsOut);
        std::vector<float> wBuf (waitN, 0.0f);
        const auto sp = resamplePrompt (prompts ? &prompts->start : nullptr, std::max (0.5, s.wait - 3.6));
        const size_t oSp = (size_t) std::lround (0.3 * fsOut);
        for (size_t i = 0; i < sp.size() && oSp + i < waitN; ++i) wBuf[oSp + i] += sp[i];
        for (int c = 3; c >= 1; --c)
        {
            const size_t ob = (size_t) std::lround ((s.wait - (double) c) * fsOut);
            for (size_t i = 0; i < beepCount.size() && ob + i < waitN; ++i) wBuf[ob + i] += beepCount[i];
        }
        appendMono (wBuf, true);
    }
    else if (s.wait > 0.05)
    {
        appendSilence (s.wait);
    }
    const uint64_t waitEndFrame = futureFrameIndex();

    outSchedule.actualStartL.assign ((size_t) s.positions, 0.0);
    outSchedule.actualStartR.assign ((size_t) s.positions, 0.0);
    outSchedule.usedPoseAutoTrigger = true;

    PoseAutoTriggerState trig;
    trig.resetSession();
    trig.noCamFallbackSec = std::clamp (s.pauseSec - 1.2, 2.5, 5.5);

    GuidedStage stage = (waitEndFrame > 0) ? GuidedStage::waitStart : GuidedStage::guidingPose;
    int zone = 0;
    uint64_t stageStartFrame = 0;
    uint64_t zonePromptEndFrame = 0;
    uint64_t curSweepLStart = 0, curSweepLEnd = 0, curSweepRStart = 0, curSweepREnd = 0, curTailEnd = 0;
    uint64_t finishEndFrame = 0;
    bool zonePromptQueued = false;
    bool lockCbFired = false;

    auto queueZonePrompt = [&] (int zIdx)
    {
        appendMono (beepMove);
        appendSilence (0.18);
        if (zIdx > 0 && prompts != nullptr && zIdx < (int) prompts->move.size())
        {
            const auto mp = resamplePrompt (&prompts->move[(size_t) zIdx], 5.5);
            if (! mp.empty()) appendMono (mp);
            else { appendSilence (0.12); appendMono (beepMove); }
        }
        appendSilence (0.25);
        zonePromptEndFrame = futureFrameIndex();
        zonePromptQueued = true;
    };

    if (stage == GuidedStage::guidingPose)
    {
        queueZonePrompt (0);
        trig.beginZone (0, 0.0);
    }

    const UINT32 lowLatencyCap = std::max<UINT32> (256, std::min<UINT32> (out.frames, (UINT32) std::lround (0.045 * fsOut)));
    out.client->Start();
    ULONGLONG lastProgress = 0;
    bool ok = true;
    bool done = false;

    while (! done)
    {
        if (cancel != nullptr && cancel->load()) { error = "측정을 멈췄습니다."; ok = false; break; }

        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad)))
        {
            error = "측정음 출력 장치가 중간에 끊겼습니다(TV나 스피커가 꺼졌거나 장치가 바뀌었을 수 있음). 다시 측정하세요.";
            ok = false;
            break;
        }

        // Exact real-time audible frame index in the room (accounts for WASAPI output buffer padding)
        const uint64_t audibleFrame = totalRendered > (uint64_t) pad ? (totalRendered - (uint64_t) pad) : 0;
        const double audibleSec = (double) audibleFrame / fsOut;

        GuidedPoseSample ps {};
        if (readPose) ps = readPose();

        PoseAutoTriggerState::EvalResult eval {};
        if (stage == GuidedStage::waitStart)
        {
            if (audibleFrame >= waitEndFrame)
            {
                stage = GuidedStage::guidingPose;
                stageStartFrame = audibleFrame;
                zone = 0;
                zonePromptQueued = false;
                queueZonePrompt (0);
                trig.beginZone (0, audibleSec);
            }
        }
        else if (stage == GuidedStage::guidingPose)
        {
            if (! zonePromptQueued)
                queueZonePrompt (zone);

            // Evaluate pose once the spoken guide has finished playing so user doesn't trigger mid-prompt
            const bool promptDone = (audibleFrame >= zonePromptEndFrame);
            if (promptDone)
            {
                if (trig.activeZone != zone)
                    trig.beginZone (zone, audibleSec);
                eval = trig.update (s.protocol, zone, audibleSec, ps.camLocked, ps.xCm, ps.zCm, ps.yawDeg);
            }
            else
            {
                trig.beginZone (zone, audibleSec);
                eval.relXCm    = trig.hasBaseZero ? (ps.xCm - trig.baseX) * trig.inferredSign : 0.0f;
                eval.relZCm    = trig.hasBaseZero ? (ps.zCm - trig.baseZ) : 0.0f;
                eval.relYawDeg = trig.hasBaseZero ? (ps.yawDeg - trig.baseYaw) * trig.inferredSign : 0.0f;
            }

            if (promptDone && eval.readyToFire)
            {
                if (zone == 0 && ps.camLocked && ! trig.hasBaseZero)
                    trig.setFrontBaseline (ps.xCm, ps.zCm, ps.yawDeg);
                if (onZoneLock && ! lockCbFired)
                {
                    onZoneLock (zone);
                    lockCbFired = true;
                }

                // Queue lock chime + 0.50 s strictly-zero settle (>0.3 s deconvolution pre-window) + L sweep + gap + R sweep + 1.05 s zero tail
                appendMono (beepLock);
                appendExactSilence (0.50);
                curSweepLStart = futureFrameIndex();
                appendSingleSpeaker (sweepF, true);
                curSweepLEnd = futureFrameIndex();
                appendExactSilence (s.gapLRSec);
                curSweepRStart = futureFrameIndex();
                appendSingleSpeaker (sweepF, false);
                curSweepREnd = futureFrameIndex();
                appendExactSilence (1.05);
                curTailEnd = futureFrameIndex();

                outSchedule.actualStartL[(size_t) zone] = (double) curSweepLStart / fsOut;
                outSchedule.actualStartR[(size_t) zone] = (double) curSweepRStart / fsOut;

                stage = GuidedStage::lockingZone;
                stageStartFrame = audibleFrame;
            }
        }
        else if (stage == GuidedStage::lockingZone || stage == GuidedStage::sweepingL
                 || stage == GuidedStage::gapLR || stage == GuidedStage::sweepingR || stage == GuidedStage::postTail)
        {
            if (audibleFrame < curSweepLStart)      stage = GuidedStage::lockingZone;
            else if (audibleFrame < curSweepLEnd)   stage = GuidedStage::sweepingL;
            else if (audibleFrame < curSweepRStart) stage = GuidedStage::gapLR;
            else if (audibleFrame < curSweepREnd)   stage = GuidedStage::sweepingR;
            else if (audibleFrame < curTailEnd)     stage = GuidedStage::postTail;
            else
            {
                ++zone;
                lockCbFired = false;
                if (zone < s.positions)
                {
                    stage = GuidedStage::guidingPose;
                    stageStartFrame = audibleFrame;
                    zonePromptQueued = false;
                    queueZonePrompt (zone);
                    trig.beginZone (zone, audibleSec);
                }
                else
                {
                    // Queue completion chime (3 beeps) + spoken end prompt + tail
                    appendMono (beepEnd1); appendSilence (0.08);
                    appendMono (beepEnd1); appendSilence (0.08);
                    appendMono (beepEnd1); appendSilence (0.35);
                    if (prompts != nullptr)
                    {
                        const auto ep = resamplePrompt (&prompts->end, 5.0);
                        if (! ep.empty()) appendMono (ep);
                    }
                    appendSilence (std::max (0.6, s.tailSec));
                    finishEndFrame = futureFrameIndex();
                    stage = GuidedStage::finishing;
                    stageStartFrame = audibleFrame;
                }
            }
        }
        else if (stage == GuidedStage::finishing)
        {
            if (audibleFrame >= finishEndFrame && queuedFrames() == 0)
                done = true;
        }

        // Keep WASAPI render buffer fed cleanly (short 45 ms lead-ahead while waiting for pose, full buffer during sweeps)
        const bool keepLowLatency = (stage == GuidedStage::guidingPose);
        const UINT32 targetFill = keepLowLatency ? lowLatencyCap : out.frames;
        if (pad < targetFill)
        {
            const UINT32 want = targetFill - pad;
            if (queuedFrames() < (size_t) want)
            {
                const size_t deficit = (size_t) want - queuedFrames();
                if (stage == GuidedStage::guidingPose || stage == GuidedStage::waitStart || stage == GuidedStage::finishing)
                {
                    appendKeepAlive (deficit);
                }
                else
                {
                    qL.insert (qL.end(), deficit, 0.0f);
                    qR.insert (qR.end(), deficit, 0.0f);
                }
            }
            BYTE* p = nullptr;
            if (want > 0 && SUCCEEDED (rr->GetBuffer (want, &p)))
            {
                float* f = (float*) p;
                for (UINT32 i = 0; i < want; ++i)
                {
                    const float lSmp = qL[qRead + i];
                    const float rSmp = qR[qRead + i];
                    for (int c = 0; c < chOut; ++c)
                        f[(size_t) i * chOut + c] = (c == 0) ? lSmp : (c == 1) ? rSmp : 0.0f;
                }
                rr->ReleaseBuffer (want, 0);
                qRead += want;
                totalRendered += want;
                compactQueue();
            }
        }

        if (cap)
        {
            UINT32 psN = 0;
            HRESULT hr = S_OK;
            while (SUCCEEDED (hr = cap->GetNextPacketSize (&psN)) && psN > 0)
            {
                BYTE* d = nullptr; UINT32 fr = 0; DWORD flags = 0;
                if (FAILED (hr = cap->GetBuffer (&d, &fr, &flags, nullptr, nullptr))) break;
                const float* f = (const float*) d;
                const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
                for (UINT32 i = 0; i < fr; ++i)
                    for (int c = 0; c < chIn; ++c)
                        (*rec)[(size_t) c].push_back (silent ? 0.0f : f[(size_t) i * chIn + c]);
                cap->ReleaseBuffer (fr);
            }
            if (FAILED (hr))
            {
                error = "녹음 장치가 중간에 끊겼습니다(USB 연결을 확인하세요). 다시 측정하세요.";
                ok = false;
                break;
            }
        }

        const ULONGLONG nowTick = GetTickCount64();
        if (progress && nowTick - lastProgress >= 40)
        {
            lastProgress = nowTick;
            GuidedProgress gp;
            gp.stage        = stage;
            gp.zoneIndex    = std::clamp (zone, 0, s.positions - 1);
            gp.elapsedSec   = audibleSec;
            gp.stageSec     = audibleFrame >= stageStartFrame ? (double) (audibleFrame - stageStartFrame) / fsOut : 0.0;
            gp.holdProgress = eval.holdProgress;
            gp.inTarget     = eval.inTarget;
            gp.camLocked    = ps.camLocked;
            gp.relXCm       = eval.relXCm;
            gp.relZCm       = eval.relZCm;
            gp.relYawDeg    = eval.relYawDeg;
            progress (gp);
        }
        Sleep (5);
    }

    out.client->Stop();
    if (cap) in.client->Stop();
    if (rec != nullptr && chIn == 1) (*rec)[1] = (*rec)[0];
    return ok;
}

int makeVoicePrompts (const std::string& dir, double waitSeconds, int positions, std::string& error, Protocol protocol)
{
    Com com;
    Ptr<ISpObjectTokenCategory> cat;
    Ptr<IEnumSpObjectTokens> tokens;
    Ptr<ISpObjectToken> token;
    ULONG got = 0;
    if (FAILED (CoCreateInstance (CLSID_SpObjectTokenCategory, nullptr, CLSCTX_ALL, IID_PPV_ARGS (&cat)))
        || FAILED (cat->SetId (SPCAT_VOICES, FALSE))
        || FAILED (cat->EnumTokens (L"Language=412", nullptr, &tokens))
        || tokens->Next (1, &token, &got) != S_OK || got != 1)
    {
        error = "Windows 한국어 음성이 없어 삐 소리로만 안내합니다.";
        return 0;
    }
    Ptr<ISpVoice> voice;
    if (FAILED (CoCreateInstance (CLSID_SpVoice, nullptr, CLSCTX_ALL, IID_PPV_ARGS (&voice))) || FAILED (voice->SetVoice (token.p)))
    {
        error = "Windows 음성을 시작하지 못해 삐 소리로만 안내합니다.";
        return 0;
    }
    voice->SetRate (1);

    std::vector<std::pair<std::string, std::string>> texts;
    const std::string waitTxt = std::to_string ((int) std::lround (waitSeconds));
    if (protocol == Protocol::tracking7)
    {
        const std::string howMany = std::to_string (positions);
        texts = {
            { "start", waitTxt + "초 뒤에 " + howMany + "구역 정밀 측정을 시작합니다. 녹음을 켜고 음악 들을 때처럼 앉아 정면을 보세요." },
            { "pos2",  "고개만 왼쪽으로 조금 돌리세요. 정면과 왼쪽 스피커 중간입니다." },
            { "pos3",  "고개만 오른쪽으로 조금 돌리세요. 정면과 오른쪽 스피커 중간입니다." },
            { "pos4",  "정면을 보고, 상체를 앞으로 살짝만 숙이세요." },
            { "pos5",  "다시 원래 정면 자세로 돌아오세요." },
            { "pos6",  "화면을 본 채로, 상체를 왼쪽으로 살짝만 옮기세요." },
            { "pos7",  "화면을 보고, 이번엔 가운데에서 오른쪽으로 살짝만 옮기세요." },
            { "pos8",  "이제 평소 책상에서 하듯, 앞으로 나와 앉아 화면을 보세요." },
            { "end",   howMany + "구역 측정이 끝났습니다. 녹음을 멈추세요." }
        };
    }
    else if (protocol == Protocol::liveVerify)
    {
        texts = {
            { "start", waitTxt + "초 뒤에 실시간 실측 검증을 시작합니다. 녹음을 켜고 검증하고 싶은 청취 자세를 그대로 유지하세요." },
            { "pos2",  "움직이지 말고 같은 자세를 그대로 유지하세요." },
            { "end",   "실측 검증이 끝났습니다. 녹음을 멈추세요." }
        };
    }
    else if (protocol == Protocol::quickFront2)
    {
        texts = {
            { "start", waitTxt + "초 뒤에 빠른 정면 측정을 시작합니다. 음악 들을 때처럼 앉아 두 스피커 한가운데를 보세요." },
            { "pos2",  "그대로 움직이지 말고 정면을 유지하세요." },
            { "end",   "측정이 끝났습니다. 녹음을 멈추세요." }
        };
    }
    else
    {
        texts = {
            { "start", waitTxt + "초 뒤에 시작합니다. 녹음을 켜고, 음악 들을 때처럼 앉아 두 스피커 한가운데를 보세요. 측정음이 나올 때는 움직이지 마세요." },
            { "pos2", "고개를 왼쪽으로, 코끝 1센티만." },
            { "pos3", "정면에서 오른쪽으로, 코끝 1센티만." },
            { "pos4", "정면에서, 몸을 2센티만 앞으로." },
            { "pos5", "원래 자세로, 두 스피커 한가운데." },
            { "end", "끝났습니다. 녹음을 멈추세요." }
        };
        for (int k = 6; k <= positions; ++k) texts.push_back ({ "pos" + std::to_string (k), "자세를 아주 조금만 바꾸세요." });
    }

    CreateDirectoryW (wide (dir).c_str(), nullptr);
    int count = 0;
    for (const auto& [name, text] : texts)
    {
        Ptr<ISpStream> stream;
        WAVEFORMATEX wfx {};
        wfx.wFormatTag = WAVE_FORMAT_PCM; wfx.nChannels = 1; wfx.nSamplesPerSec = 48000;
        wfx.wBitsPerSample = 16; wfx.nBlockAlign = 2; wfx.nAvgBytesPerSec = 96000;
        const auto path = wide (dir + "\\" + name + ".wav");
        if (FAILED (CoCreateInstance (CLSID_SpStream, nullptr, CLSCTX_ALL, IID_PPV_ARGS (&stream)))
            || FAILED (stream->BindToFile (path.c_str(), SPFM_CREATE_ALWAYS, &SPDFID_WaveFormatEx, &wfx, 0)))
            continue;
        if (SUCCEEDED (voice->SetOutput (stream.p, TRUE)) && SUCCEEDED (voice->Speak (wide (text).c_str(), SPF_DEFAULT, nullptr)))
            ++count;
        voice->SetOutput (nullptr, TRUE);
        stream->Close();
    }
    if (count == 0) error = "목소리 안내를 만들지 못해 삐 소리로만 안내합니다.";
    return count;
}

void ensureParentAclInheritance (const std::string& utf8Path)
{
    auto w = wide (utf8Path);
    if (w.empty()) return;
    PACL dacl = nullptr;
    PSECURITY_DESCRIPTOR sd = nullptr;
    if (GetNamedSecurityInfoW (w.c_str(), SE_FILE_OBJECT, DACL_SECURITY_INFORMATION,
                               nullptr, nullptr, &dacl, nullptr, &sd) == ERROR_SUCCESS)
    {
        SECURITY_DESCRIPTOR_CONTROL ctrl = 0;
        DWORD rev = 0;
        if (sd != nullptr && GetSecurityDescriptorControl (sd, &ctrl, &rev)
            && (ctrl & SE_DACL_PROTECTED) != 0)
        {
            SetNamedSecurityInfoW (w.data(), SE_FILE_OBJECT,
                                   DACL_SECURITY_INFORMATION | UNPROTECTED_DACL_SECURITY_INFORMATION,
                                   nullptr, nullptr, dacl, nullptr);
        }
        if (sd != nullptr) LocalFree (sd);
    }
}

bool moveFileOver (const std::string& from, const std::string& to)
{
    const auto f = wide (from), t = wide (to);
    const auto parentF = std::filesystem::path (f).parent_path().wstring();
    const auto parentT = std::filesystem::path (t).parent_path().wstring();
    const bool sameParent = (! parentT.empty() && parentF == parentT);

    static std::mutex aclCacheLock;
    static std::unordered_set<std::wstring> verifiedParents;

    for (int attempt = 0; attempt < 40; ++attempt)
    {
        if (MoveFileExW (f.c_str(), t.c_str(), MOVEFILE_REPLACE_EXISTING))
        {
            bool needAclCheck = true;
            if (sameParent)
            {
                const std::lock_guard<std::mutex> l (aclCacheLock);
                if (verifiedParents.count (parentT) > 0)
                    needAclCheck = false;
            }
            if (needAclCheck)
            {
                ensureParentAclInheritance (to);
                if (sameParent)
                {
                    // Once the parent directory itself is confirmed to pass inherited DACL to newly created siblings,
                    // avoid redundant GetNamedSecurityInfoW / SetNamedSecurityInfoW syscalls on periodic flag heartbeats.
                    ensureParentAclInheritance (utf8 (parentT.c_str()));
                    const std::lock_guard<std::mutex> l (aclCacheLock);
                    verifiedParents.insert (parentT);
                }
            }
            return true;
        }
        Sleep (5);
    }
    return false;
}

bool playStereoAudition (const std::string& outPart, const std::atomic<bool>* cancel,
                         const std::function<void (int)>& phaseCallback, std::string& error)
{
    Com com;
    Ptr<IMMDevice> outDev;
    outDev.p = findDevice (eRender, outPart);
    if (! outDev) { error = "출력 장치를 찾지 못했습니다."; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    const double fs = out.wf->nSamplesPerSec;
    const int chOut = out.wf->nChannels;
    if (chOut < 2) { error = "스테레오 출력 장치가 아닙니다."; return false; }

    // Build one smooth cycle: Left (1.5 s) -> gap (0.15 s) -> Centre (1.2 s) -> gap (0.15 s) -> Right (1.5 s) -> gap (0.20 s)
    auto makeBurst = [fs] (double durSec, uint32_t seed)
    {
        const size_t n = (size_t) std::lround (durSec * fs);
        const size_t fade = (size_t) std::lround (0.08 * fs);
        std::vector<float> buf (n, 0.0f);
        // Kellet pink-noise filter band-limited to 150 Hz .. 4.2 kHz (no pure-tone drone so room modes are not excited
        // and broadband ITD/ILD spatial expansion is unmistakable when toggling XTC on/off)
        double b0 = 0, b1 = 0, b2 = 0, hp1 = 0, hp2 = 0, lp1 = 0, lp2 = 0;
        const double aHp = std::exp (-2.0 * kPi * 150.0 / fs);
        const double aLp = 1.0 - std::exp (-2.0 * kPi * 4200.0 / fs);
        uint32_t rng = seed;
        for (size_t i = 0; i < n; ++i)
        {
            rng = rng * 1664525u + 1013904223u;
            const double w = ((rng >> 8) / 16777216.0) * 2.0 - 1.0;
            b0 = 0.99765 * b0 + w * 0.0990460;
            b1 = 0.96300 * b1 + w * 0.2965164;
            b2 = 0.57000 * b2 + w * 1.0526913;
            const double pink = (b0 + b1 + b2 + w * 0.1848) * 0.22;
            hp1 = aHp * hp1 + (1.0 - aHp) * pink;
            const double hi1 = pink - hp1;
            hp2 = aHp * hp2 + (1.0 - aHp) * hi1;
            const double hi2 = hi1 - hp2;
            lp1 += aLp * (hi2 - lp1);
            lp2 += aLp * (lp1 - lp2);
            double env = 1.0;
            if (i < fade) env = 0.5 - 0.5 * std::cos (kPi * double (i) / double (fade));
            else if (n - 1 - i < fade) env = 0.5 - 0.5 * std::cos (kPi * double (n - 1 - i) / double (fade));
            buf[i] = (float) (lp2 * 0.42 * env);   // ~ -22 dBFS smooth broadband pink noise
        }
        return buf;
    };

    const auto bL = makeBurst (1.55, 0x13579BDFu);
    const auto bC = makeBurst (1.20, 0x2468ACE1u);
    const auto bR = makeBurst (1.55, 0x97531ECAu);
    const size_t gap = (size_t) std::lround (0.16 * fs);
    const size_t cycleLen = bL.size() + gap + bC.size() + gap + bR.size() + gap;
    std::vector<float> L (cycleLen, 0.0f), R (cycleLen, 0.0f);
    size_t p0 = 0;
    std::copy (bL.begin(), bL.end(), L.begin() + (long) p0);
    const size_t cStart = p0 + bL.size() + gap;
    for (size_t i = 0; i < bC.size(); ++i)
        L[cStart + i] = R[cStart + i] = bC[i] * 0.70710678f;
    const size_t rStart = cStart + bC.size() + gap;
    std::copy (bR.begin(), bR.end(), R.begin() + (long) rStart);

    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 버퍼를 열지 못했습니다."; return false; }

    const size_t totalSamples = cycleLen * 4;   // 4 cycles (~19 s max), user can stop anytime
    size_t written = 0;
    int lastPhase = -1;
    out.client->Start();
    const ULONGLONG tStart = GetTickCount64();
    while (written < totalSamples && GetTickCount64() - tStart < 25000)
    {
        if (cancel != nullptr && cancel->load()) break;
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad))) { error = "출력 장치가 끊겼습니다."; break; }
        const size_t played = written > pad ? written - pad : 0;
        const size_t inCycle = played % cycleLen;
        const int phase = inCycle < cStart ? 0 : (inCycle < rStart ? 1 : 2);
        if (phase != lastPhase)
        {
            lastPhase = phase;
            if (phaseCallback) phaseCallback (phase);
        }
        const UINT32 n = std::min<UINT32> (out.frames - pad, (UINT32) (totalSamples - written));
        BYTE* ptr = nullptr;
        if (n > 0 && SUCCEEDED (rr->GetBuffer (n, &ptr)))
        {
            float* f = (float*) ptr;
            for (UINT32 i = 0; i < n; ++i)
            {
                const size_t idx = (written + i) % cycleLen;
                for (int c = 0; c < chOut; ++c)
                    f[(size_t) i * chOut + c] = c == 0 ? L[idx] : c == 1 ? R[idx] : 0.0f;
            }
            rr->ReleaseBuffer (n, 0);
            written += n;
        }
        Sleep (8);
    }
    // Wait out remaining buffer unless cancelled
    while (cancel == nullptr || ! cancel->load())
    {
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad)) || pad == 0) break;
        const size_t played = written > pad ? written - pad : 0;
        const size_t inCycle = played % cycleLen;
        const int phase = inCycle < cStart ? 0 : (inCycle < rStart ? 1 : 2);
        if (phase != lastPhase) { lastPhase = phase; if (phaseCallback) phaseCallback (phase); }
        Sleep (10);
    }
    out.client->Stop();
    return true;
}

bool playStereoStream (const std::string& outPart, const std::atomic<bool>* cancel,
                       const std::function<bool (float*, float*, int, double)>& fill, std::string& error)
{
    Com com;
    Ptr<IMMDevice> outDev;
    outDev.p = findDevice (eRender, outPart);
    if (! outDev) { error = "출력 장치를 찾지 못했습니다."; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    const double fs = out.wf->nSamplesPerSec;
    const int chOut = out.wf->nChannels;
    if (chOut < 2) { error = "스테레오 출력 장치가 아닙니다."; return false; }
    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 버퍼를 열지 못했습니다."; return false; }

    const UINT32 queue = std::min<UINT32> (out.frames, (UINT32) std::lround (0.08 * fs));
    std::vector<float> L (queue), R (queue);
    bool ok = true, last = false;
    out.client->Start();
    while (! last)
    {
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad))) { error = "출력 장치가 끊겼습니다."; ok = false; break; }
        const UINT32 n = pad < queue ? queue - pad : 0;
        if (n >= (UINT32) std::lround (0.01 * fs))
        {
            last = (cancel != nullptr && cancel->load()) || ! fill (L.data(), R.data(), (int) n, fs);
            BYTE* ptr = nullptr;
            if (last && cancel != nullptr && cancel->load())
                fill (L.data(), R.data(), (int) n, fs);
            if (FAILED (rr->GetBuffer (n, &ptr))) { error = "출력 장치가 끊겼습니다."; ok = false; break; }
            float* f = (float*) ptr;
            for (UINT32 i = 0; i < n; ++i)
            {
                const float g = last ? 1.0f - (float) (i + 1) / (float) n : 1.0f;
                for (int c = 0; c < chOut; ++c)
                    f[(size_t) i * chOut + c] = c == 0 ? g * L[i] : c == 1 ? g * R[i] : 0.0f;
            }
            rr->ReleaseBuffer (n, 0);
        }
        Sleep (5);
    }
    for (int i = 0; ok && i < 40; ++i)
    {
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad)) || pad == 0) break;
        Sleep (5);
    }
    out.client->Stop();
    return ok;
}

bool verifySystemLoopback (const std::string& outPart, LoopbackReport& report, const std::atomic<bool>* cancel)
{
    report = {};
    Com com;
    Ptr<IMMDevice> dev;
    dev.p = findDevice (eRender, outPart);
    if (! dev) { report.summary = "출력 장치를 찾지 못했습니다."; return false; }
    report.deviceName = nameOf (dev.p);

    Stream render, loop;
    std::string err;
    if (! render.open (dev.p, err, 0) || ! loop.open (dev.p, err, AUDCLNT_STREAMFLAGS_LOOPBACK))
    {
        report.summary = err.empty() ? "출력 루프백 장치를 열지 못했습니다." : err;
        return false;
    }
    const double fs = render.wf->nSamplesPerSec;
    const int ch = render.wf->nChannels;
    if (ch < 2) { report.summary = "스테레오 출력 장치가 아닙니다."; return false; }

    Ptr<IAudioRenderClient> rr;
    Ptr<IAudioCaptureClient> cap;
    if (FAILED (render.client->GetService (IID_PPV_ARGS (&rr))) || FAILED (loop.client->GetService (IID_PPV_ARGS (&cap))))
    {
        report.summary = "루프백 스트림을 시작하지 못했습니다.";
        return false;
    }

    // Single continuous WASAPI session (no Stop/Reset/Start HDMI re-open pop, and continuous -70 dBFS keep-alive
    // dither prevents Windows silent-stream suppression and prevents render-buffer underrun discontinuities at tail end):
    //   Phase 1: 0.28 s inaudible -70 dBFS wake pre-roll -> checks background audio before emitting any test burst
    //   Phase 2: 0.08 s lead + 0.60 s L + 0.36 s gap + 0.60 s R + 0.40 s tail (~2.32 s total)
    const size_t checkFrames = (size_t) std::lround (0.28 * fs);
    const size_t lead = (size_t) std::lround (0.08 * fs);
    const size_t blen = (size_t) std::lround (0.60 * fs);
    const size_t gap  = (size_t) std::lround (0.36 * fs);
    const size_t tail = (size_t) std::lround (0.40 * fs);
    const size_t total = lead + blen + gap + blen + tail;

    uint32_t rng = 0xC0FFEE11u;
    auto nextRand = [&rng] ()
    {
        rng = rng * 1664525u + 1013904223u;
        return ((rng >> 8) / 16777216.0) * 2.0 - 1.0;
    };

    std::vector<float> L (total, 0.0f), R (total, 0.0f), sigLg (total, 0.0f), sigRg (total, 0.0f);
    for (size_t i = 0; i < total; ++i)
    {
        const float dither = (float) (3.0e-4 * nextRand());   // -70 dBFS inaudible stream keep-alive
        L[i] = R[i] = dither;
    }
    const size_t fade = (size_t) std::lround (0.02 * fs);
    for (size_t i = 0; i < blen; ++i)
    {
        double v = nextRand() * 0.040;   // ~ -28 dBFS peak (-32.8 dBFS RMS)
        if (i < fade) v *= 0.5 - 0.5 * std::cos (kPi * double (i) / double (fade));
        else if (blen - 1 - i < fade) v *= 0.5 - 0.5 * std::cos (kPi * double (blen - 1 - i) / double (fade));
        const float s = (float) v;
        L[lead + i] = s;
        sigLg[lead + i] = s;
        R[lead + blen + gap + i] = s;
        sigRg[lead + blen + gap + i] = s;
    }

    std::vector<float> fullRecL, fullRecR;
    fullRecL.reserve (checkFrames + total + (size_t) fs);
    fullRecR.reserve (checkFrames + total + (size_t) fs);
    size_t sentPre = 0, burstBase = 0, writtenBurst = 0;
    bool bgChecked = false;
    uint32_t ditherRng = 0x517E1234u;
    auto keepAliveSample = [&ditherRng] ()
    {
        ditherRng = ditherRng * 1664525u + 1013904223u;
        return (float) ((((ditherRng >> 8) / 16777216.0) * 2.0 - 1.0) * 3.0e-4);
    };

    loop.client->Start();
    render.client->Start();
    const ULONGLONG t0 = GetTickCount64();
    while (GetTickCount64() - t0 < 6000)
    {
        if (cancel != nullptr && cancel->load())
        {
            render.client->Stop(); loop.client->Stop();
            report.summary = "점검을 취소했습니다.";
            return false;
        }

        // Capture all pending loopback packets first
        UINT32 ps = 0;
        while (SUCCEEDED (cap->GetNextPacketSize (&ps)) && ps > 0)
        {
            BYTE* d = nullptr; UINT32 fr = 0; DWORD flags = 0;
            if (FAILED (cap->GetBuffer (&d, &fr, &flags, nullptr, nullptr))) break;
            const float* f = (const float*) d;
            const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
            for (UINT32 i = 0; i < fr; ++i)
            {
                fullRecL.push_back (silent ? 0.0f : f[(size_t) i * ch + 0]);
                fullRecR.push_back (silent ? 0.0f : f[(size_t) i * ch + 1]);
            }
            cap->ReleaseBuffer (fr);
        }

        if (! bgChecked && fullRecL.size() >= checkFrames)
        {
            const size_t skip = std::min (fullRecL.size(), (size_t) std::lround (0.06 * fs));
            double bgSum2 = 0.0;
            size_t bgCount = 0;
            for (size_t i = skip; i < checkFrames; ++i, ++bgCount)
                bgSum2 += 0.5 * ((double) fullRecL[i] * fullRecL[i] + (double) fullRecR[i] * fullRecR[i]);
            const double bgRms = bgCount > 0 ? std::sqrt (bgSum2 / (double) bgCount) : 0.0;
            if (bgRms > 0.006)   // > -44.4 dBFS background audio playing
            {
                render.client->Stop(); loop.client->Stop();
                report.summary = "재생 중인 다른 소리(브라우저·음악 등)가 있어 점검을 멈췄습니다 — 재생을 잠시 멈추고 다시 눌러 주세요.";
                return false;
            }
            bgChecked = true;
            burstBase = sentPre;
        }

        if (bgChecked && fullRecL.size() >= burstBase + total + (size_t) std::lround (0.15 * fs))
            break;

        // Keep render buffer continuously fed so WASAPI never underruns
        UINT32 pad = 0;
        if (FAILED (render.client->GetCurrentPadding (&pad))) break;
        const UINT32 space = render.frames > pad ? render.frames - pad : 0;
        const UINT32 n = std::min<UINT32> (space, (UINT32) std::max<size_t> (256, (size_t) (0.04 * fs)));
        BYTE* p = nullptr;
        if (n > 0 && SUCCEEDED (rr->GetBuffer (n, &p)))
        {
            float* f = (float*) p;
            for (UINT32 i = 0; i < n; ++i)
            {
                float sL = 0.0f, sR = 0.0f;
                if (! bgChecked)
                {
                    sL = sR = keepAliveSample();
                    ++sentPre;
                }
                else if (writtenBurst < total)
                {
                    sL = L[writtenBurst];
                    sR = R[writtenBurst];
                    ++writtenBurst;
                }
                else
                {
                    sL = sR = keepAliveSample();
                }
                for (int c = 0; c < ch; ++c)
                    f[(size_t) i * ch + c] = c == 0 ? sL : c == 1 ? sR : 0.0f;
            }
            rr->ReleaseBuffer (n, 0);
        }
        Sleep (4);
    }
    render.client->Stop();
    loop.client->Stop();

    if (! bgChecked || fullRecL.size() < burstBase + lead + blen + gap + blen)
    {
        report.summary = "루프백 녹음 길이가 부족합니다(출력 장치 상태를 확인하고 다시 시도하세요).";
        return false;
    }

    const std::vector<float> recL (fullRecL.begin() + (ptrdiff_t) burstBase, fullRecL.end());
    const std::vector<float> recR (fullRecR.begin() + (ptrdiff_t) burstBase, fullRecR.end());

    // Full-timeline zero-padded linear deconvolution (N >= rec + total prevents any circular wrap-around aliasing)
    int N = 1;
    while ((size_t) N < recL.size() + total) N *= 2;
    auto gate = [] (const std::vector<float>& x, size_t a, size_t b)
    {
        std::vector<float> y (x.size(), 0.0f);
        for (size_t i = a; i < std::min (b, x.size()); ++i) y[i] = x[i];
        return y;
    };
    const size_t preGate  = std::min (lead, (size_t) (0.04 * fs));
    const size_t postGate = (size_t) (0.34 * fs);   // covers 200 ms WASAPI shared buffer + 9.5 ms latency + 85 ms FIR tail
    const auto recLa = gate (recL, lead - preGate, lead + blen + postGate);
    const auto recRa = gate (recR, lead - preGate, lead + blen + postGate);
    const auto recLb = gate (recL, lead + blen + gap - preGate, lead + 2 * blen + gap + postGate);
    const auto recRb = gate (recR, lead + blen + gap - preGate, lead + 2 * blen + gap + postGate);

    auto deconv = [N] (const std::vector<float>& y, const std::vector<float>& x)
    {
        std::vector<cd> Y ((size_t) N, 0.0), X ((size_t) N, 0.0);
        for (size_t i = 0; i < y.size() && i < (size_t) N; ++i) Y[i] = y[i];
        for (size_t i = 0; i < x.size() && i < (size_t) N; ++i) X[i] = x[i];
        fft (Y, false); fft (X, false);
        double xm = 0.0;
        for (const auto& v : X) xm += std::norm (v);
        xm /= double (N);
        for (int k = 0; k < N; ++k)
            Y[(size_t) k] = Y[(size_t) k] * std::conj (X[(size_t) k]) / (std::norm (X[(size_t) k]) + 1e-4 * xm);
        fft (Y, true);
        std::vector<double> h ((size_t) N);
        for (int i = 0; i < N; ++i) h[(size_t) i] = Y[(size_t) i].real();
        return h;
    };

    // hXY = output channel X response to input channel Y, all aligned on the exact same latency origin
    const auto hLL = deconv (recLa, sigLg), hRL = deconv (recRa, sigLg);
    const auto hLR = deconv (recLb, sigRg), hRR = deconv (recRb, sigRg);

    const int searchLim = std::min (N / 2, (int) (0.60 * fs));
    int pkL = 0, pkR = 0;
    for (int i = 0; i < searchLim; ++i)
    {
        if (std::abs (hLL[(size_t) i]) > std::abs (hLL[(size_t) pkL])) pkL = i;
        if (std::abs (hRR[(size_t) i]) > std::abs (hRR[(size_t) pkR])) pkR = i;
    }
    const int wPre = (int) (0.008 * fs), wPost = (int) (0.092 * fs);
    auto eng = [&] (const std::vector<double>& h, int pk)
    {
        double e = 0.0;
        for (int i = std::max (0, pk - wPre); i < std::min (N, pk + wPost); ++i) e += h[(size_t) i] * h[(size_t) i];
        return e;
    };
    const double eMain  = eng (hLL, pkL) + eng (hRR, pkR);
    const double eCross = eng (hRL, pkL) + eng (hLR, pkR);
    if (eMain < 1e-5)
    {
        report.summary = "출력 신호가 감지되지 않았습니다(음소거 또는 출력 장치를 확인하세요).";
        return false;
    }
    report.crossDb = 10.0 * std::log10 ((eCross + 1e-30) / eMain);

    // Direct time-domain opposite-channel RMS cross-check in the steady middle half of each burst
    auto rmsRange = [] (const std::vector<float>& v, size_t a, size_t b)
    {
        double e = 0.0; size_t cnt = 0;
        for (size_t i = a; i < std::min (b, v.size()); ++i, ++cnt) e += (double) v[i] * v[i];
        return cnt > 0 ? 10.0 * std::log10 (e / (double) cnt + 1e-24) : -120.0;
    };
    const size_t latOff = (size_t) std::max (0, pkL);
    const size_t a1 = latOff + lead + blen / 4, b1 = latOff + lead + 3 * blen / 4;
    const size_t a2 = a1 + blen + gap,          b2 = b1 + blen + gap;
    const double burstOppDb = std::min (rmsRange (recR, a1, b1) - rmsRange (recL, a1, b1),
                                        rmsRange (recL, a2, b2) - rmsRange (recR, a2, b2));

    // Centre path check: centred input (x, x) produces hC_L = hLL + hLR on L and hC_R = hRL + hRR on R.
    auto centreResidualDb = [&] (const std::vector<double>& hA, const std::vector<double>& hB, int pkHint)
    {
        int pk = pkHint;
        for (int i = std::max (0, pkHint - 8); i <= std::min (N - 1, pkHint + 8); ++i)
            if (std::abs (hA[(size_t) i] + hB[(size_t) i]) > std::abs (hA[(size_t) pk] + hB[(size_t) pk])) pk = i;
        double ePeak = 0.0, eRest = 0.0;
        for (int i = std::max (0, pk - wPre); i < std::min (N, pk + wPost); ++i)
        {
            const double v = hA[(size_t) i] + hB[(size_t) i];
            if (std::abs (i - pk) <= 2) ePeak += v * v;
            else                        eRest += v * v;
        }
        return 10.0 * std::log10 ((eRest + 1e-30) / std::max (ePeak, 1e-30));
    };
    report.centreErrDb = std::max (centreResidualDb (hLL, hLR, pkL), centreResidualDb (hRL, hRR, pkR));
    report.latencyMs = double (pkL) / fs * 1000.0;
    report.ok = true;
    report.xtcDetected = (report.crossDb > -28.0 && report.crossDb < -0.5 && burstOppDb > -38.0 && report.centreErrDb < -25.0);

    char buf[256];
    if (report.xtcDetected)
        std::snprintf (buf, sizeof (buf), "실제 PC 출력 검증 완료: 반대 채널 XTC 상쇄파 %.1f dB 정상 출력 · 센터 순수지연 잔차 %.0f dB",
                       report.crossDb, report.centreErrDb);
    else
        std::snprintf (buf, sizeof (buf), "PC 출력에서 XTC 상쇄파가 감지되지 않음(반대 채널 %.1f dB) — 비교 꺼짐 상태이거나 Equalizer APO 장치 연결을 확인하세요",
                       report.crossDb);
    report.summary = buf;
    return true;
}
} // namespace xtc::meas
