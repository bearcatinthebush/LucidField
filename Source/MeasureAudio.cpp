#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <aclapi.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <avrt.h>
#include <functiondiscoverykeys_devpkey.h>
#include <ksmedia.h>
#include <sapi.h>

#include "MeasureAudio.h"
#include "SpatialSurround.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cwctype>
#include <filesystem>
#include <mutex>
#include <unordered_set>

#pragma comment (lib, "avrt.lib")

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
        { error = "소리 장치를 열지 못했어요."; return false; }
        if (FAILED (client->GetMixFormat (&wf))) { error = "소리 장치의 형식을 읽지 못했어요."; return false; }
        bool isFloat = wf->wFormatTag == WAVE_FORMAT_IEEE_FLOAT;
        if (wf->wFormatTag == WAVE_FORMAT_EXTENSIBLE) isFloat = ((WAVEFORMATEXTENSIBLE*) wf)->SubFormat == KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;
        if (! isFloat || wf->wBitsPerSample != 32) { error = "지원하지 않는 형식의 소리 장치예요(32비트 실수가 아님)."; return false; }
        if (FAILED (client->Initialize (AUDCLNT_SHAREMODE_SHARED, streamFlags, 2000000, 0, wf, nullptr)))
        { error = "소리 장치를 시작하지 못했어요. 다른 프로그램이 혼자 쓰고 있을 수 있어요."; return false; }
        client->GetBufferSize (&frames);
        return true;
    }
    ~Stream() { if (client) client->Release(); if (wf) CoTaskMemFree (wf); }
};

// While it lives this thread comes before everything that is not sound
struct SoundFirst
{
    DWORD  index = 0;
    HANDLE task  = AvSetMmThreadCharacteristicsW (L"Pro Audio", &index);
    ~SoundFirst() { if (task != nullptr) AvRevertMmThreadCharacteristics (task); }
};

// Hands over what the recorder has delivered. What got lost on the way (the device says so and its clock agrees) becomes silence
// of the same length: everything behind it stays where it belongs
struct Recording
{
    UINT64 next = 0, nextQpc = 0;

    bool read (IAudioCaptureClient* cap, int channels, double fs, std::vector<std::vector<float>>& rec)
    {
        UINT32 waiting = 0;
        HRESULT hr = S_OK;
        while (SUCCEEDED (hr = cap->GetNextPacketSize (&waiting)) && waiting > 0)
        {
            BYTE* d = nullptr; UINT32 fr = 0; DWORD flags = 0; UINT64 at = 0, qpc = 0;
            if (FAILED (hr = cap->GetBuffer (&d, &fr, &flags, &at, &qpc))) break;
            if ((flags & AUDCLNT_BUFFERFLAGS_DATA_DISCONTINUITY) != 0 && next > 0 && at > next && qpc > nextQpc)
            {
                const double lost = (double) (at - next) / fs, byClock = (double) (qpc - nextQpc) * 1.0e-7;
                if (lost < 3.0 && std::abs (lost - byClock) < 0.005)
                    for (int c = 0; c < channels; ++c) rec[(size_t) c].insert (rec[(size_t) c].end(), (size_t) (at - next), 0.0f);
            }
            next    = at + fr;
            nextQpc = qpc + (UINT64) std::llround ((double) fr / fs * 1.0e7);
            const float* f = (const float*) d;
            const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
            for (UINT32 i = 0; i < fr; ++i)
                for (int c = 0; c < channels; ++c) rec[(size_t) c].push_back (silent ? 0.0f : f[(size_t) i * channels + c]);
            cap->ReleaseBuffer (fr);
        }
        return SUCCEEDED (hr);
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

std::string findUsbRecorder()
{
    const auto devices = listDevices (true);
    for (const char* part : { "H1", "ZOOM" })
        for (const auto& d : devices)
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
    if (! outDev) { error = "출력 장치를 찾지 못했어요: " + outPart; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    const double fsOut = out.wf->nSamplesPerSec;
    const int chOut = out.wf->nChannels;
    std::vector<float> L, R;
    makeSequence (s, fsOut, L, R, prompts);
    applyKeepAliveOutsideSweeps (s, fsOut, L, R);
    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 장치를 열지 못했어요."; return false; }

    Stream in;
    Ptr<IMMDevice> inDev;
    Ptr<IAudioCaptureClient> cap;
    Recording recording;
    int chIn = 0;
    if (rec != nullptr)
    {
        inDev.p = findDevice (eCapture, inPart);
        if (! inDev) { error = "녹음 장치를 찾지 못했어요: " + inPart; return false; }
        if (! in.open (inDev.p, error)) return false;
        if (FAILED (in.client->GetService (IID_PPV_ARGS (&cap)))) { error = "녹음 장치를 열지 못했어요."; return false; }
        chIn = in.wf->nChannels;
        *recFs = in.wf->nSamplesPerSec;
        rec->assign ((size_t) std::max (chIn, 2), {});
        in.client->Start();
    }
    const SoundFirst first;
    size_t written = 0;
    out.client->Start();
    const ULONGLONG t0 = GetTickCount64();
    ULONGLONG lastProgress = 0;
    bool ok = true;
    while (GetTickCount64() - t0 < (ULONGLONG) (s.length() * 1000.0) + 1500)
    {
        if (cancel != nullptr && cancel->load()) { error = "측정을 멈췄어요."; ok = false; break; }
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad)))
        {
            error = "재는 도중 출력 장치가 끊겼어요. TV나 스피커가 꺼졌는지 확인하고 다시 재 주세요.";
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
        if (cap && ! recording.read (cap.p, chIn, *recFs, *rec))
        {
            error = "재는 도중 녹음기가 끊겼어요. USB 연결을 확인하고 다시 재 주세요.";
            ok = false;
            break;
        }
        const ULONGLONG now = GetTickCount64() - t0;
        if (progress && now - lastProgress >= 50) { lastProgress = now; progress ((double) now / 1000.0); }
        Sleep (5);
    }
    out.client->Stop();
    if (cap) in.client->Stop();
    if (ok && written < L.size())
    {
        error = "측정음을 끝까지 재생하지 못했어요. 다시 재 주세요.";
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
    if (! outDev) { error = "출력 장치를 찾지 못했어요: " + outPart; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    const double fsOut = out.wf->nSamplesPerSec;
    const int chOut = out.wf->nChannels;

    std::vector<std::vector<float>> chBufs;
    if (! buildAudio || ! buildAudio (fsOut, chOut, chBufs, error) || chBufs.empty() || chBufs[0].empty())
    {
        if (error.empty()) error = "측정음을 만들지 못했어요.";
        return false;
    }
    const size_t totalFrames = chBufs[0].size();
    for (const auto& b : chBufs)
        if (b.size() != totalFrames) { error = "채널마다 측정음의 길이가 달라요."; return false; }

    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 장치를 열지 못했어요."; return false; }

    Stream in;
    Ptr<IMMDevice> inDev;
    Ptr<IAudioCaptureClient> cap;
    int chIn = 0;
    if (rec != nullptr)
    {
        inDev.p = findDevice (eCapture, inPart);
        if (! inDev) { error = "녹음 장치를 찾지 못했어요: " + inPart; return false; }
        if (! in.open (inDev.p, error)) return false;
        if (FAILED (in.client->GetService (IID_PPV_ARGS (&cap)))) { error = "녹음 장치를 열지 못했어요."; return false; }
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
        if (cancel != nullptr && cancel->load()) { error = "측정을 멈췄어요."; ok = false; break; }
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad)))
        {
            error = "출력 장치가 끊겼어요. 다시 해 주세요.";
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
                error = "녹음기가 끊겼어요. USB 연결을 확인해 주세요.";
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
        error = "측정음을 끝까지 재생하지 못했어요.";
        ok = false;
    }
    if (rec != nullptr && chIn == 1) (*rec)[1] = (*rec)[0];
    return ok;
}

bool playGuidedAndRecord (const std::string& outPart, const std::string& inPart,
                          const Sequence& s, const Prompts* prompts, bool webcam,
                          const std::function<GuidedPoseSample()>& readPose,
                          const std::function<void (int zoneIndex)>& onZoneLock,
                          GuidedScheduleOut& outSchedule,
                          std::vector<std::vector<float>>* rec, double* recFs, std::string& error,
                          const std::function<void (const GuidedProgress&)>& progress,
                          const std::atomic<bool>* cancel)
{
    outSchedule = GuidedScheduleOut {};
    if (s.positions <= 0) { error = "측정할 자세의 수가 잘못됐어요."; return false; }

    Com com;
    Ptr<IMMDevice> outDev;
    outDev.p = findDevice (eRender, outPart);
    if (! outDev) { error = "출력 장치를 찾지 못했어요: " + outPart; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 장치를 열지 못했어요."; return false; }

    Stream in;
    Ptr<IMMDevice> inDev;
    Ptr<IAudioCaptureClient> cap;
    Recording recording;
    int chIn = 0;
    if (rec != nullptr)
    {
        inDev.p = findDevice (eCapture, inPart);
        if (! inDev) { error = "녹음 장치를 찾지 못했어요: " + inPart; return false; }
        if (! in.open (inDev.p, error)) return false;
        if (FAILED (in.client->GetService (IID_PPV_ARGS (&cap)))) { error = "녹음 장치를 열지 못했어요."; return false; }
        chIn = in.wf->nChannels;
        *recFs = in.wf->nSamplesPerSec;
        rec->assign ((size_t) std::max (chIn, 2), {});
    }

    GuidedSession session (s, prompts, out.wf->nSamplesPerSec, rec != nullptr ? *recFs : 0.0, webcam, readPose, onZoneLock, cancel);
    const SoundFirst first;
    if (cap) in.client->Start();
    out.client->Start();
    ULONGLONG lastProgress = 0;
    bool ok = true;
    for (;;)
    {
        if (cancel != nullptr && cancel->load()) { error = "측정을 멈췄어요."; ok = false; break; }

        UINT32 pad = 0;                                    // frames that the device still has to play
        if (FAILED (out.client->GetCurrentPadding (&pad)))
        {
            error = "재는 도중 출력 장치가 끊겼어요. TV나 스피커가 꺼졌는지 확인하고 다시 재 주세요.";
            ok = false;
            break;
        }
        if (cap && ! recording.read (cap.p, chIn, *recFs, *rec))
        {
            error = "재는 도중 녹음기가 끊겼어요. USB 연결을 확인하고 다시 재 주세요.";
            ok = false;
            break;
        }
        if (pad == 0 && session.rendered() > 0)
            session.ranDry();
        if (! session.step (session.rendered() > (uint64_t) pad ? session.rendered() - pad : 0, rec))
        {
            error = session.error;
            ok = error.empty();
            break;
        }

        const UINT32 keep = (UINT32) std::min<size_t> (out.frames, session.leadFrames());
        BYTE* p = nullptr;
        if (pad < keep && SUCCEEDED (rr->GetBuffer (keep - pad, &p)))
        {
            session.render ((float*) p, out.wf->nChannels, keep - pad);
            rr->ReleaseBuffer (keep - pad, 0);
        }

        const ULONGLONG now = GetTickCount64();
        if (progress && now - lastProgress >= 40)
        {
            lastProgress = now;
            progress (session.progress());
        }
        Sleep (5);
    }
    outSchedule = session.schedule();
    out.client->Stop();
    if (cap) in.client->Stop();
    if (rec != nullptr && chIn == 1) (*rec)[1] = (*rec)[0];
    return ok;
}

int makeVoicePrompts (const std::string& dir, double waitSeconds, int positions, std::string& error, Protocol protocol, bool brisk)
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
        error = "Windows 한국어 음성이 없어서 삐 소리로만 안내해요.";
        return 0;
    }
    Ptr<ISpVoice> voice;
    if (FAILED (CoCreateInstance (CLSID_SpVoice, nullptr, CLSCTX_ALL, IID_PPV_ARGS (&voice))) || FAILED (voice->SetVoice (token.p)))
    {
        error = "Windows 음성을 시작하지 못해서 삐 소리로만 안내해요.";
        return 0;
    }
    voice->SetRate (1);

    std::vector<std::pair<std::string, std::string>> texts;
    const std::string waitTxt = std::to_string ((int) std::lround (waitSeconds));
    if (protocol == Protocol::tracking7)
    {
        const std::string howMany = std::to_string (positions);
        texts = {
            { "start", waitTxt + "초 뒤에 " + howMany + "자세 측정을 시작합니다. 녹음을 켜고 음악 들을 때처럼 앉아 정면을 보세요." },
            { "pos2",  "고개만 왼쪽으로 조금 돌리세요. 정면과 왼쪽 스피커 중간입니다." },
            { "pos3",  "고개만 오른쪽으로 조금 돌리세요. 정면과 오른쪽 스피커 중간입니다." },
            { "pos4",  "정면을 보고, 상체를 앞으로 살짝만 숙이세요." },
            { "pos5",  "다시 원래 정면 자세로 돌아오세요." },
            { "pos6",  "화면을 본 채로, 상체를 왼쪽으로 살짝만 옮기세요." },
            { "pos7",  "화면을 보고, 이번엔 가운데에서 오른쪽으로 살짝만 옮기세요." },
            { "pos8",  "이제 평소 책상에서 하듯, 앞으로 나와 앉아 화면을 보세요." },
            { "pos9",  "이제 의자 등받이에 편하게 기대어 앉아 정면을 보세요." },
            { "end",   "측정이 끝났습니다. 녹음을 멈추세요." }
        };
    }
    else if (protocol == Protocol::liveVerify)
    {
        texts = {
            { "start", waitTxt + "초 뒤에 효과 확인을 시작합니다. 녹음을 켜고, 듣는 자세 그대로 가만히 계세요." },
            { "pos2",  "움직이지 말고 그대로 계세요." },
            { "end",   "효과 확인이 끝났습니다. 녹음을 멈추세요." }
        };
    }
    else if (protocol == Protocol::quickFront2 && brisk)
    {
        texts = {
            { "start", "음악 들을 때처럼 앉아 정면을 보세요." },
            { "end",   "끝났습니다." }
        };
    }
    else if (protocol == Protocol::quickFront2)
    {
        texts = {
            { "start", waitTxt + "초 뒤에 빠른 정면 측정을 시작합니다. 녹음을 켜고 음악 들을 때처럼 앉아 정면을 보세요." },
            { "pos2",  "그대로 정면을 보고 계세요." },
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

    texts.push_back ({ "again", "잘 안 담겼어요. 그대로 한 번 더 잴게요." });
    texts.push_back ({ "stop",  "측정을 멈췄습니다. 화면을 봐 주세요." });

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
    if (count == 0) error = "목소리 안내를 만들지 못해서 삐 소리로만 안내해요.";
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
    if (! outDev) { error = "출력 장치를 찾지 못했어요."; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    const double fs = out.wf->nSamplesPerSec;
    const int chOut = out.wf->nChannels;
    if (chOut < 2) { error = "스테레오 출력 장치가 아니에요."; return false; }

    // Build one smooth cycle:
    //   Phase 0: Left (1.45 s) -> gap (0.16 s)
    //   Phase 1: Centre (1.05 s) -> gap (0.16 s)
    //   Phase 2: Right (1.45 s) -> gap (0.22 s)
    //   Phases 3-5: 6.40 s continuous 360 deg horizontal binaural orbit (0 -> +90R -> 180Back -> -90L -> 0) -> gap (0.30 s)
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

    const auto bL = makeBurst (1.45, 0x13579BDFu);
    const auto bC = makeBurst (1.05, 0x2468ACE1u);
    const auto bR = makeBurst (1.45, 0x97531ECAu);
    const auto bO = makeBurst (6.40, 0x5A3C91E7u);
    const size_t gap  = (size_t) std::lround (0.16 * fs);
    const size_t gap2 = (size_t) std::lround (0.22 * fs);
    const size_t gap3 = (size_t) std::lround (0.30 * fs);
    const size_t cStart = bL.size() + gap;
    const size_t rStart = cStart + bC.size() + gap;
    const size_t oStart = rStart + bR.size() + gap2;
    const size_t oLen   = bO.size();
    const size_t cycleLen = oStart + oLen + gap3;
    std::vector<float> L (cycleLen, 0.0f), R (cycleLen, 0.0f);
    std::copy (bL.begin(), bL.end(), L.begin());
    for (size_t i = 0; i < bC.size(); ++i)
        L[cStart + i] = R[cStart + i] = bC[i] * 0.70710678f;
    std::copy (bR.begin(), bR.end(), R.begin() + (ptrdiff_t) rStart);

    // Synthesize physically grounded 360-deg horizontal binaural orbit:
    //   Woodworth spherical ITD (4-point cubic Lagrange) + Brown-Duda head shadow (1-pole/zero) + rear pinna shelf
    {
        constexpr double kHeadA = 0.092, kC = 343.0, kW0 = kC / kHeadA;
        constexpr double kThetaMin = 150.0 * kPi / 180.0;
        const double kT = 1.0 / fs;
        const double kRearAlpha = 1.0 - std::exp (-2.0 * kPi * 1800.0 / fs);
        constexpr int kDlyMask = 511;
        double dlyBuf[512] = {};
        int dlyW = 0;
        double hsPrevX[2] = {}, hsPrevY[2] = {}, rearLp = 0.0;

        auto readCubic = [&] (double delaySmp) -> double
        {
            const double d = std::clamp (delaySmp, 1.0, 500.0);
            const int i0 = (int) std::floor (d);
            const double u = d - (double) i0;
            const double y0 = dlyBuf[(dlyW - i0 + 1) & kDlyMask];
            const double y1 = dlyBuf[(dlyW - i0)     & kDlyMask];
            const double y2 = dlyBuf[(dlyW - i0 - 1) & kDlyMask];
            const double y3 = dlyBuf[(dlyW - i0 - 2) & kDlyMask];
            const double c0 = y1;
            const double c1 = -y0 / 3.0 - 0.5 * y1 + y2 - y3 / 6.0;
            const double c2 = 0.5 * y0 - y1 + 0.5 * y2;
            const double c3 = -y0 / 6.0 + 0.5 * y1 - 0.5 * y2 + y3 / 6.0;
            return ((c3 * u + c2) * u + c1) * u + c0;
        };
        auto earIncidence = [] (double az, double earAz) -> double
        {
            double d = std::fmod (az - earAz + 3.0 * kPi, 2.0 * kPi) - kPi;
            return std::abs (d);   // [0, pi]: 0 = directly facing that ear, pi = opposite side
        };
        auto woodworthDelaySec = [kHeadA, kC] (double th) -> double
        {
            return (kHeadA / kC) * (th < 0.5 * kPi ? (1.0 - std::cos (th)) : (1.0 + (th - 0.5 * kPi)));
        };

        for (size_t i = 0; i < oLen; ++i)
        {
            const double frac = (double) i / (double) std::max<size_t> (1, oLen - 1);
            const double az   = 2.0 * kPi * frac;   // 0 (Front) -> +pi/2 (Right) -> pi (Back) -> 3pi/2 (Left) -> 2pi (Front)
            const double rear = std::max (0.0, -std::cos (az));
            const double xIn  = (double) bO[i];
            rearLp += kRearAlpha * (xIn - rearLp);
            // Gentle rear-hemisphere pinna darkening (-3.5 dB above 1.8 kHz directly behind)
            const double src = xIn - 0.34 * rear * (xIn - rearLp);

            dlyW = (dlyW + 1) & kDlyMask;
            dlyBuf[dlyW] = src;

            const double th[2] = { earIncidence (az, -0.5 * kPi), earIncidence (az, +0.5 * kPi) };
            double earOut[2] = {};
            for (int e = 0; e < 2; ++e)
            {
                const double dSmp = 4.0 + woodworthDelaySec (th[e]) * fs;
                const double xDel = readCubic (dSmp);
                const double thCl = std::min (th[e], kThetaMin);
                const double al   = 1.05 + 0.95 * std::cos (thCl / kThetaMin * kPi);
                // Bilinear transform of H(s) = (1 + al * s / (2*w0)) / (1 + s / (2*w0))
                const double k    = 1.0 / (kW0 * kT);
                const double inv  = 1.0 / (1.0 + k);
                const double b0   = (1.0 + al * k) * inv;
                const double b1   = (1.0 - al * k) * inv;
                const double a1   = (1.0 - k) * inv;
                const double y    = b0 * xDel + b1 * hsPrevX[e] - a1 * hsPrevY[e];
                hsPrevX[e] = xDel;
                hsPrevY[e] = y;
                earOut[e]  = y * 0.78;
            }
            L[oStart + i] = (float) earOut[0];
            R[oStart + i] = (float) earOut[1];
        }
    }

    auto phaseOf = [&] (size_t inCycle) -> int
    {
        if (inCycle < cStart) return 0;
        if (inCycle < rStart) return 1;
        if (inCycle < oStart) return 2;
        const size_t rel = inCycle - oStart;
        if (rel < oLen / 3)       return 3;   // Front -> Right -> Back-Right
        if (rel < (2 * oLen) / 3) return 4;   // Back arc
        return 5;                             // Back-Left -> Left -> Front
    };

    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 장치를 열지 못했어요."; return false; }

    const size_t totalSamples = cycleLen * 3;   // 3 full cycles (~33 s max), user can stop anytime
    size_t written = 0;
    int lastPhase = -1;
    out.client->Start();
    const ULONGLONG tStart = GetTickCount64();
    while (written < totalSamples && GetTickCount64() - tStart < 40000)
    {
        if (cancel != nullptr && cancel->load()) break;
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad))) { error = "출력 장치가 끊겼어요."; break; }
        const size_t played = written > pad ? written - pad : 0;
        const int phase = phaseOf (played % cycleLen);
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
        const int phase = phaseOf (played % cycleLen);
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
    if (! outDev) { error = "출력 장치를 찾지 못했어요."; return false; }
    Stream out;
    if (! out.open (outDev.p, error)) return false;
    const double fs = out.wf->nSamplesPerSec;
    const int chOut = out.wf->nChannels;
    if (chOut < 2) { error = "스테레오 출력 장치가 아니에요."; return false; }
    Ptr<IAudioRenderClient> rr;
    if (FAILED (out.client->GetService (IID_PPV_ARGS (&rr)))) { error = "출력 장치를 열지 못했어요."; return false; }

    const UINT32 queue = std::min<UINT32> (out.frames, (UINT32) std::lround (0.08 * fs));
    std::vector<float> L (queue), R (queue);
    bool ok = true, last = false;
    out.client->Start();
    while (! last)
    {
        UINT32 pad = 0;
        if (FAILED (out.client->GetCurrentPadding (&pad))) { error = "출력 장치가 끊겼어요."; ok = false; break; }
        const UINT32 n = pad < queue ? queue - pad : 0;
        if (n >= (UINT32) std::lround (0.01 * fs))
        {
            last = (cancel != nullptr && cancel->load()) || ! fill (L.data(), R.data(), (int) n, fs);
            BYTE* ptr = nullptr;
            if (last && cancel != nullptr && cancel->load())
                fill (L.data(), R.data(), (int) n, fs);
            if (FAILED (rr->GetBuffer (n, &ptr))) { error = "출력 장치가 끊겼어요."; ok = false; break; }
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

bool playSpatial71Audition (const std::string& outPart, const std::atomic<bool>* cancel, float headRadiusM,
                            const std::function<void (float& outRoomYawDeg, float& outXCm, float& outZCm)>& readHeadPose,
                            const std::function<void (int, float)>& statusCallback, std::string& error)
{
    struct Stage { double durSec; double azDeg; bool orbit; };
    static constexpr Stage kStages[9] = {
        { 2.6,  -30.0, false },   // 0: Front Left
        { 2.2,    0.0, false },   // 1: Front Centre
        { 2.6,  +30.0, false },   // 2: Front Right
        { 3.5,  +90.0, false },   // 3: Side Right
        { 4.2, +135.0, false },   // 4: Rear Right (Wallach front-back test)
        { 4.2,  180.0, false },   // 5: Dead Behind
        { 4.2, -135.0, false },   // 6: Rear Left
        { 3.5,  -90.0, false },   // 7: Side Left
        { 7.0,    0.0, true  }    // 8: Smooth 360-deg room-locked orbit
    };
    double totalSec = 0.0;
    for (const auto& s : kStages) totalSec += s.durSec;

    xtc::spatial::SurroundRenderer renderer;
    bool prepared = false;
    double elapsedSec = 0.0;
    int lastPhase = -1;
    uint32_t rng = 0x71A0D103u;
    double pk0 = 0.0, pk1 = 0.0, pk2 = 0.0, pk3 = 0.0, hpState = 0.0, hpPrev = 0.0, lpState = 0.0;
    double pulsePhase = 0.0;
    double tonePhase  = 0.0;
    std::vector<float> mono;

    return playStereoStream (outPart, cancel, [&] (float* outL, float* outR, int n, double fs) -> bool
    {
        if (! prepared)
        {
            renderer.prepare (fs);
            prepared = true;
        }
        if (elapsedSec >= totalSec * 2.0)   // up to 2 cycles (~68 s); user can stop anytime
            return false;

        mono.resize ((size_t) n);
        const double cycleT = std::fmod (elapsedSec, totalSec);
        int stageIdx = 8;
        double stageLocal = 0.0, acc = 0.0;
        for (int k = 0; k < 9; ++k)
        {
            if (cycleT < acc + kStages[k].durSec || k == 8)
            {
                stageIdx = k;
                stageLocal = std::max (0.0, cycleT - acc);
                break;
            }
            acc += kStages[k].durSec;
        }

        const Stage& st = kStages[stageIdx];
        const double srcAz = st.orbit
                           ? xtc::spatial::wrapDeg (360.0 * (stageLocal / std::max (0.1, st.durSec)))
                           : st.azDeg;

        if (stageIdx != lastPhase || st.orbit)
        {
            lastPhase = stageIdx;
            if (statusCallback)
                statusCallback (stageIdx, (float) srcAz);
        }

        // Crisp localization-optimized broadband plucked bursts (3.2 plucks/sec, 200 Hz..7.5 kHz pink + subtle woody chord)
        const double hpA = std::exp (-2.0 * xtc::spatial::kPi * 160.0 / fs);
        const double lpA = 1.0 - std::exp (-2.0 * xtc::spatial::kPi * 7200.0 / fs);
        const double dt  = 1.0 / fs;
        const double stageDur = st.durSec;
        for (int i = 0; i < n; ++i)
        {
            const double tInStage = stageLocal + (double) i * dt;
            // Gentle 35 ms crossfade at stage boundaries (zero click between virtual speakers)
            double edgeEnv = 1.0;
            if (! st.orbit)
            {
                if (tInStage < 0.035) edgeEnv = 0.5 - 0.5 * std::cos (xtc::spatial::kPi * tInStage / 0.035);
                else if (stageDur - tInStage < 0.045) edgeEnv = std::max (0.0, 0.5 - 0.5 * std::cos (xtc::spatial::kPi * (stageDur - tInStage) / 0.045));
            }
            pulsePhase += 3.2 * dt;
            if (pulsePhase >= 1.0) pulsePhase -= 1.0;
            const double env = (pulsePhase < 0.015 ? (pulsePhase / 0.015) : std::exp (-6.5 * (pulsePhase - 0.015))) * 0.85 + 0.15;

            rng = rng * 1664525u + 1013904223u;
            const double w = (((rng >> 8) / 16777216.0) * 2.0 - 1.0);
            pk0 = 0.997 * pk0 + w * 0.029;
            pk1 = 0.985 * pk1 + w * 0.032;
            pk2 = 0.950 * pk2 + w * 0.048;
            pk3 = 0.850 * pk3 + w * 0.095;
            const double pink = (pk0 + pk1 + pk2 + pk3 + 0.055 * w);
            hpState = hpA * (hpState + pink - hpPrev);
            hpPrev  = pink;
            lpState += lpA * (hpState - lpState);

            tonePhase += 2.0 * xtc::spatial::kPi * 440.0 * dt;
            if (tonePhase > 2.0 * xtc::spatial::kPi) tonePhase -= 2.0 * xtc::spatial::kPi;
            const double body = 0.08 * (std::sin (tonePhase) + 0.5 * std::sin (1.5 * tonePhase));
            mono[(size_t) i] = (float) (0.28 * edgeEnv * env * (lpState + body));
        }

        float headYaw = 0.0f, headX = 0.0f, headZ = 0.0f;
        if (readHeadPose)
            readHeadPose (headYaw, headX, headZ);

        // Front Left / Centre / Front Right play directly as crisp stereo reference;
        // Side / Rear / 360-deg Orbit run through the live head-tracked binaural surround engine!
        if (stageIdx == 0)
        {
            for (int i = 0; i < n; ++i) { outL[i] = mono[(size_t) i] * 0.85f; outR[i] = 0.0f; }
        }
        else if (stageIdx == 1)
        {
            for (int i = 0; i < n; ++i) { outL[i] = outR[i] = mono[(size_t) i] * 0.62f; }
        }
        else if (stageIdx == 2)
        {
            for (int i = 0; i < n; ++i) { outL[i] = 0.0f; outR[i] = mono[(size_t) i] * 0.85f; }
        }
        else
        {
            renderer.renderSingleSource (mono.data(), outL, outR, n, srcAz, (double) headYaw, (double) headX, (double) headZ,
                                         (double) headRadiusM, true);
        }

        elapsedSec += (double) n * dt;
        return true;
    }, error);
}

bool verifySystemLoopback (const std::string& outPart, LoopbackReport& report, const std::atomic<bool>* cancel)
{
    report = {};
    Com com;
    Ptr<IMMDevice> dev;
    dev.p = findDevice (eRender, outPart);
    if (! dev) { report.summary = "출력 장치를 찾지 못했어요."; return false; }
    report.deviceName = nameOf (dev.p);

    Stream render, loop;
    std::string err;
    if (! render.open (dev.p, err, 0) || ! loop.open (dev.p, err, AUDCLNT_STREAMFLAGS_LOOPBACK))
    {
        report.summary = err.empty() ? "출력되는 소리를 읽지 못했어요." : err;
        return false;
    }
    const double fs = render.wf->nSamplesPerSec;
    const int ch = render.wf->nChannels;
    if (ch < 2) { report.summary = "스테레오 출력 장치가 아니에요."; return false; }

    Ptr<IAudioRenderClient> rr;
    Ptr<IAudioCaptureClient> cap;
    if (FAILED (render.client->GetService (IID_PPV_ARGS (&rr))) || FAILED (loop.client->GetService (IID_PPV_ARGS (&cap))))
    {
        report.summary = "출력되는 소리를 읽지 못했어요.";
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
            report.summary = "점검을 그만뒀어요.";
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
                report.summary = "다른 소리가 나고 있어서 점검하지 못했어요. 재생을 멈추고 다시 눌러 주세요.";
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
        report.summary = "출력되는 소리를 끝까지 읽지 못했어요. 다시 눌러 주세요.";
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
        report.summary = "PC에서 소리가 나가지 않아요. 음소거인지, 출력 장치가 맞는지 확인해 주세요.";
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
        std::snprintf (buf, sizeof (buf), "XTC가 걸린 소리가 제대로 나가고 있어요. 상쇄음 %.1f dB, 가운데 소리의 오차 %.0f dB.",
                       report.crossDb, report.centreErrDb);
    else
        std::snprintf (buf, sizeof (buf), "PC에서 나가는 소리에 XTC가 걸려 있지 않아요. XTC 스위치와 Equalizer APO를 확인해 주세요.");
    report.summary = buf;
    return true;
}
} // namespace xtc::meas
