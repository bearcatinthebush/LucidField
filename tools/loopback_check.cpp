// End-to-end check of what really leaves the PC (Equalizer APO / system-wide ClearXTC):
// plays a quiet noise burst on the LEFT channel only, then on the RIGHT only, records the default
// output device's loopback at the same time and deconvolves the recording with the known bursts.
//  1. XTC active?   With L-only input, plain stereo gives a silent R output. ClearXTC's
//                   crosstalk canceller puts a (filtered, inverted) signal on R -> level R/L.
//  2. Symmetry:     the L and R paths must have the same delay and level.
// Usage: loopback_check --help
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <ksmedia.h>
#include <endpointvolume.h>
#include <algorithm>
#include <string>

#include "XtcDesign.h"
#include "LoopbackTask.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

using xtc::cd;

namespace
{
std::vector<double> deconvolve (const std::vector<float>& rec, const std::vector<float>& sig, int N)
{
    std::vector<cd> Y ((size_t) N, 0.0), X ((size_t) N, 0.0);
    for (size_t i = 0; i < rec.size() && i < (size_t) N; ++i) Y[i] = rec[i];
    for (size_t i = 0; i < sig.size() && i < (size_t) N; ++i) X[i] = sig[i];
    xtc::fft (Y, false);
    xtc::fft (X, false);
    // Tikhonov regularisation relative to the MEAN excitation power (relative to the max it biased
    // the few percent of noise bins that happen to be weak)
    double xm = 0;
    for (auto& v : X) xm += std::norm (v);
    xm /= N;
    for (int k = 0; k < N; ++k) Y[(size_t) k] = Y[(size_t) k] * std::conj (X[(size_t) k]) / (std::norm (X[(size_t) k]) + 1e-4 * xm);
    xtc::fft (Y, true);
    std::vector<double> h ((size_t) N);
    for (int i = 0; i < N; ++i) h[(size_t) i] = Y[(size_t) i].real();
    return h;
}

int peakOf (const std::vector<double>& h, int lim)
{
    int p = 0; double m = 0;
    for (int i = 0; i < lim; ++i) if (std::abs (h[(size_t) i]) > m) { m = std::abs (h[(size_t) i]); p = i; }
    return p;
}

double energy (const std::vector<double>& h, int a, int b)
{
    double e = 0;
    for (int i = std::max (0, a); i < std::min ((int) h.size(), b); ++i) e += h[(size_t) i] * h[(size_t) i];
    return e;
}

// delay (samples) and level (dB) of b relative to a: weighted phase slope over 300 Hz - 3 kHz
void relativeDelay (const std::vector<double>& a, const std::vector<double>& b, int peak, double fs, double& tau, double& gainDb)
{
    // The window starts 1024 samples before the peak. The responses come from a circular deconvolution,
    // so a start before index 0 wraps to the end (clamping it left a short-latency peak at the window edge).
    const int G = 8192, n = (int) a.size(), start = peak - 1024;
    std::vector<cd> A ((size_t) G, 0.0), B ((size_t) G, 0.0);
    for (int i = 0; i < G && i < n; ++i)
    {
        const int j = ((start + i) % n + n) % n;
        const double w = 0.5 - 0.5 * std::cos (2.0 * xtc::kPi * i / (G - 1));
        A[(size_t) i] = a[(size_t) j] * w;
        B[(size_t) i] = b[(size_t) j] * w;
    }
    xtc::fft (A, false);
    xtc::fft (B, false);
    double num = 0, den = 0, ea = 0, eb = 0, prev = 0, unwrap = 0;
    bool first = true;
    for (int k = 1; k < G / 2; ++k)
    {
        const double f = k * fs / G;
        if (f < 300.0 || f > 3000.0) continue;
        const cd r = B[(size_t) k] * std::conj (A[(size_t) k]);
        const double ph = std::arg (r);
        if (first) { unwrap = ph; first = false; }
        else { double d = ph - prev; while (d > xtc::kPi) d -= 2 * xtc::kPi; while (d < -xtc::kPi) d += 2 * xtc::kPi; unwrap += d; }
        prev = ph;
        const double w = std::abs (r), om = 2.0 * xtc::kPi * k / G;
        num += w * om * unwrap; den += w * om * om;
        ea += std::norm (A[(size_t) k]); eb += std::norm (B[(size_t) k]);
    }
    tau = -num / std::max (den, 1e-30);
    gainDb = 10.0 * std::log10 (eb / std::max (ea, 1e-30));
}
} // namespace

int main (int argc, char** argv)
{
    const auto task = LoopbackTask::from (std::vector<std::string> (argv + std::min (1, argc), argv + argc));
    if (task.what == LoopbackTask::What::usage || task.what == LoopbackTask::What::unknown)
    {
        const bool asked = task.what == LoopbackTask::What::usage;
        if (! asked) std::printf ("Not understood: %s  (nothing was played)\n\n", task.word.c_str());
        std::printf ("loopback_check [level] [--cold]     plays quiet noise left, then right, and looks at what leaves the PC\n"
                     "                                    level: %.0f to %.0f dBFS, default -26\n"
                     "loopback_check --monitor [seconds]  plays nothing: listens to what is playing (default 30)\n"
                     "loopback_check --glitch [seconds]   plays a 997 Hz tone and looks for gaps (default 10)\n",
                     LoopbackTask::kQuietest, LoopbackTask::kLoudest);
        return asked ? 0 : 1;
    }
    const double levelDb = task.levelDb;
    if (FAILED (CoInitializeEx (nullptr, COINIT_MULTITHREADED))) return 1;

    IMMDeviceEnumerator* en = nullptr;
    IMMDevice* dev = nullptr;
    IAudioClient *rc = nullptr, *cc = nullptr;
    IAudioRenderClient* rr = nullptr;
    IAudioCaptureClient* cap = nullptr;
    WAVEFORMATEX* wf = nullptr;
    struct ComGuard
    {
        IMMDeviceEnumerator*& en; IMMDevice*& dev; IAudioClient*& rc; IAudioClient*& cc;
        IAudioRenderClient*& rr; IAudioCaptureClient*& cap; WAVEFORMATEX*& wf;
        ~ComGuard()
        {
            if (cap) cap->Release();
            if (rr)  rr->Release();
            if (cc)  cc->Release();
            if (rc)  rc->Release();
            if (dev) dev->Release();
            if (en)  en->Release();
            if (wf)  CoTaskMemFree (wf);
            CoUninitialize();
        }
    } comGuard { en, dev, rc, cc, rr, cap, wf };
    auto fail = [] (const char* what, HRESULT hr) { std::printf ("FAILED: %s (0x%08lx)\n", what, (unsigned long) hr); return 2; };

    HRESULT hr = CoCreateInstance (__uuidof (MMDeviceEnumerator), nullptr, CLSCTX_ALL, IID_PPV_ARGS (&en));
    if (FAILED (hr)) return fail ("device enumerator", hr);
    // optional: CLEARXTC_DEVICE=<part of the endpoint id> picks a specific output instead of the default
    wchar_t want[128] = {};
    const DWORD nWant = GetEnvironmentVariableW (L"CLEARXTC_DEVICE", want, 128);
    if (nWant > 0 && nWant < 128)
    {
        IMMDeviceCollection* all = nullptr;
        UINT count = 0;
        if (SUCCEEDED (en->EnumAudioEndpoints (eRender, DEVICE_STATE_ACTIVE, &all)) && SUCCEEDED (all->GetCount (&count)))
            for (UINT i = 0; i < count && dev == nullptr; ++i)
            {
                IMMDevice* d = nullptr;
                LPWSTR id = nullptr;
                if (SUCCEEDED (all->Item (i, &d)) && SUCCEEDED (d->GetId (&id)))
                {
                    if (wcsstr (id, want) != nullptr) dev = d; else d->Release();
                    CoTaskMemFree (id);
                }
            }
        if (all != nullptr) all->Release();
        if (dev == nullptr) { std::printf ("No active output device matches CLEARXTC_DEVICE\n"); return 2; }
    }
    else if (FAILED (hr = en->GetDefaultAudioEndpoint (eRender, eConsole, &dev))) return fail ("default output", hr);
    {
        LPWSTR id = nullptr;
        if (SUCCEEDED (dev->GetId (&id))) { std::printf ("Output device id: %ls\n", id); CoTaskMemFree (id); }
    }
    if (FAILED (hr = dev->Activate (__uuidof (IAudioClient), CLSCTX_ALL, nullptr, (void**) &rc))) return fail ("render client", hr);
    if (FAILED (hr = dev->Activate (__uuidof (IAudioClient), CLSCTX_ALL, nullptr, (void**) &cc))) return fail ("capture client", hr);
    if (FAILED (hr = rc->GetMixFormat (&wf))) return fail ("mix format", hr);

    bool isFloat = wf->wFormatTag == WAVE_FORMAT_IEEE_FLOAT;
    if (wf->wFormatTag == WAVE_FORMAT_EXTENSIBLE)
        isFloat = ((WAVEFORMATEXTENSIBLE*) wf)->SubFormat == KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;
    const int ch = wf->nChannels;
    const double fs = wf->nSamplesPerSec;
    std::printf ("Output device mix format: %d ch, %.0f Hz, %s\n", ch, fs, isFloat ? "float" : "not float");
    if (! isFloat || wf->wBitsPerSample != 32 || ch < 2) { std::printf ("Unsupported mix format.\n"); return 3; }

    const REFERENCE_TIME bufDur = 2000000;   // 200 ms
    if (FAILED (hr = rc->Initialize (AUDCLNT_SHAREMODE_SHARED, 0, bufDur, 0, wf, nullptr))) return fail ("render init", hr);
    if (FAILED (hr = cc->Initialize (AUDCLNT_SHAREMODE_SHARED, AUDCLNT_STREAMFLAGS_LOOPBACK, bufDur, 0, wf, nullptr))) return fail ("loopback init", hr);
    if (FAILED (hr = rc->GetService (IID_PPV_ARGS (&rr)))) return fail ("render service", hr);
    if (FAILED (hr = cc->GetService (IID_PPV_ARGS (&cap)))) return fail ("capture service", hr);
    UINT32 bufFrames = 0;
    if (FAILED (hr = rc->GetBufferSize (&bufFrames)) || bufFrames == 0) return fail ("render buffer", hr);
    auto start = [&] (bool both) { return SUCCEEDED (hr = cc->Start()) && (! both || SUCCEEDED (hr = rc->Start())); };
    auto room  = [&] (UINT32& frames)          // that can be written now; false: the device is gone
    {
        UINT32 pad = 0;
        if (FAILED (hr = rc->GetCurrentPadding (&pad)) || pad > bufFrames) return false;
        frames = bufFrames - pad;
        return true;
    };

    // ---- monitor mode: record what is playing (no test sound) and look for output-limiter action ----
    // ClearXTC's limiter holds the output at -0.3 dBFS, so while it works the 10 ms window peaks pile
    // up right at the ceiling. Usage: loopback_check --monitor <seconds>
    if (task.what == LoopbackTask::What::monitor)
    {
        const double secs = task.seconds;
        if (IAudioEndpointVolume* vol = nullptr; SUCCEEDED (dev->Activate (__uuidof (IAudioEndpointVolume), CLSCTX_ALL, nullptr, (void**) &vol)))
        {
            float db = 0, scalar = 0;
            BOOL mute = FALSE;
            vol->GetMasterVolumeLevel (&db);
            vol->GetMasterVolumeLevelScalar (&scalar);
            vol->GetMute (&mute);
            DWORD hw = 0;
            vol->QueryHardwareSupport (&hw);
            std::printf ("Windows volume: %.0f %% (%.1f dB)%s, %s volume control\n", scalar * 100.0f, db, mute ? " MUTED" : "",
                         (hw & ENDPOINT_HARDWARE_SUPPORT_VOLUME) ? "hardware" : "software");
            vol->Release();
        }
        std::vector<float> peaks;   // per 10 ms window, max |L|,|R|
        const int win = std::max (1, (int) (0.01 * fs));
        float cur = 0.0f;
        int inWin = 0;
        if (! start (false)) return fail ("capture start", hr);
        const ULONGLONG t0 = GetTickCount64();
        while (GetTickCount64() - t0 < (ULONGLONG) (secs * 1000.0))
        {
            UINT32 ps = 0;
            while (SUCCEEDED (cap->GetNextPacketSize (&ps)) && ps > 0)
            {
                BYTE* d = nullptr; UINT32 fr = 0; DWORD flags = 0;
                if (FAILED (cap->GetBuffer (&d, &fr, &flags, nullptr, nullptr))) break;
                const float* f = (const float*) d;
                const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
                for (UINT32 i = 0; i < fr; ++i)
                {
                    if (! silent) cur = std::max ({ cur, std::abs (f[(size_t) i * ch]), std::abs (f[(size_t) i * ch + 1]) });
                    if (++inWin == win) { peaks.push_back (cur); cur = 0.0f; inWin = 0; }
                }
                cap->ReleaseBuffer (fr);
            }
            Sleep (5);
        }
        cc->Stop();
        auto dbOf = [] (float x) { return 20.0 * std::log10 (std::max (x, 1e-9f)); };
        size_t active = 0, nearCeil = 0, above1 = 0, above3 = 0;
        float mx = 0.0f;
        for (float p : peaks)
        {
            mx = std::max (mx, p);
            if (dbOf (p) < -40.0) continue;
            ++active;
            if (dbOf (p) >= -0.5) ++nearCeil;
            if (dbOf (p) >= -1.0) ++above1;
            if (dbOf (p) >= -3.0) ++above3;
        }
        std::printf ("Recorded %.1f s, %zu windows with sound (%.0f %%)\n", peaks.size() * 0.01, active,
                     peaks.empty() ? 0.0 : 100.0 * active / peaks.size());
        if (active == 0) { std::printf ("Nothing was playing - start some music and run again.\n"); return 4; }
        auto pct = [&] (size_t k) { return 100.0 * k / active; };
        std::printf ("Highest output peak: %.2f dBFS (limiter ceiling -0.30 dBFS)\n", dbOf (mx));
        std::printf ("Share of sounding time with peaks within 0.2 dB of the ceiling (limiter working): %.1f %%\n", pct (nearCeil));
        std::printf ("  peaks >= -1 dBFS: %.1f %%,  >= -3 dBFS: %.1f %%\n", pct (above1), pct (above3));
        return 0;
    }

    // ---- glitch mode: a steady 997 Hz tone (L = R, the untouched centre path) for N seconds; every
    // 10 ms window is fitted with a sine of that frequency and checked for dropouts, distortion and
    // time jumps. Used to see what an Equalizer APO config reload does to the running sound.
    // Usage: loopback_check --glitch <seconds>
    if (task.what == LoopbackTask::What::glitch)
    {
        const double secs = task.seconds;
        const double f0 = 997.0, w0 = 2.0 * xtc::kPi * f0 / fs;
        const double amp = std::pow (10.0, -26.0 / 20.0) * std::sqrt (2.0);
        const size_t total = (size_t) (secs * fs);
        std::vector<float> rec;
        size_t written = 0;
        if (! start (true)) return fail ("start", hr);
        const ULONGLONG t0 = GetTickCount64();
        int disc = 0;
        std::vector<double> discAt;
        while (rec.size() < total && GetTickCount64() - t0 < (ULONGLONG) (secs * 1000.0) + 4000)
        {
            UINT32 n = 0;
            if (! room (n)) return fail ("output device", hr);
            BYTE* p = nullptr;
            if (n > 0 && SUCCEEDED (rr->GetBuffer (n, &p)))
            {
                float* f = (float*) p;
                for (UINT32 i = 0; i < n; ++i)
                {
                    const float v = (float) (amp * std::sin (w0 * (double) (written + i)));
                    for (int c = 0; c < ch; ++c) f[(size_t) i * ch + c] = c < 2 ? v : 0.0f;
                }
                rr->ReleaseBuffer (n, 0);
                written += n;
            }
            UINT32 ps = 0;
            while (SUCCEEDED (cap->GetNextPacketSize (&ps)) && ps > 0)
            {
                BYTE* d = nullptr; UINT32 fr = 0; DWORD flags = 0;
                if (FAILED (cap->GetBuffer (&d, &fr, &flags, nullptr, nullptr))) break;
                if (flags & AUDCLNT_BUFFERFLAGS_DATA_DISCONTINUITY) { ++disc; discAt.push_back (rec.size() / fs); }
                const float* f = (const float*) d;
                const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
                for (UINT32 i = 0; i < fr; ++i) rec.push_back (silent ? 0.0f : f[(size_t) i * ch]);
                cap->ReleaseBuffer (fr);
            }
            Sleep (3);
        }
        rc->Stop();
        cc->Stop();

        const int win = std::max (1, (int) std::lround (0.01 * fs));
        struct W { double t, a, ph, res; };
        std::vector<W> ws;
        for (size_t s0 = (size_t) (0.5 * fs); s0 + (size_t) win <= rec.size(); s0 += (size_t) win)
        {
            double c = 0, s = 0;
            for (int i = 0; i < win; ++i) { const double x = rec[s0 + (size_t) i]; c += x * std::cos (w0 * (double) (s0 + i)); s += x * std::sin (w0 * (double) (s0 + i)); }
            const double a = 2.0 / win * std::sqrt (c * c + s * s), ph = std::atan2 (s, c);
            double e = 0;
            for (int i = 0; i < win; ++i)
            {
                const double model = a * std::cos (w0 * (double) (s0 + i) - ph);
                const double r = rec[s0 + (size_t) i] - model;
                e += r * r;
            }
            ws.push_back ({ s0 / fs, a, ph, std::sqrt (e / win) / std::max (a / std::sqrt (2.0), 1e-12) });
        }
        if (ws.empty()) { std::printf ("nothing recorded\n"); return 4; }
        std::vector<double> amps; for (auto& w : ws) amps.push_back (w.a);
        std::sort (amps.begin(), amps.end());
        const double med = amps[amps.size() / 2];
        std::printf ("Recorded %.1f s of a 997 Hz tone (%.1f dBFS at the output), %d capture discontinuities", rec.size() / fs, 20 * std::log10 (med / std::sqrt (2.0) + 1e-12), disc);
        for (double t : discAt) std::printf (" @%.2fs", t);
        std::printf ("\n");
        int events = 0;
        for (size_t k = 0; k < ws.size(); ++k)
        {
            const auto& w = ws[k];
            const bool drop = w.a < 0.5 * med, dist = w.res > 0.05;
            double jump = 0;
            if (k > 0)
            {
                double d = w.ph - ws[k - 1].ph;
                while (d > xtc::kPi) d -= 2 * xtc::kPi;
                while (d < -xtc::kPi) d += 2 * xtc::kPi;
                jump = d;
            }
            if (drop || dist || std::abs (jump) > 0.05)
            {
                if (++events <= 40)
                    std::printf ("  %6.2f s: level %+5.1f dB, distortion %5.1f %%, phase step %+.2f rad (%+.0f us)%s%s\n", w.t,
                                 20 * std::log10 (w.a / std::max (med, 1e-12) + 1e-12), 100 * w.res, jump, jump / w0 / fs * 1e6 * fs / fs,
                                 drop ? "  DROPOUT" : "", dist ? "  GLITCH" : "");
            }
        }
        std::printf (events == 0 ? "=> no dropouts, glitches or time jumps\n" : "=> %d disturbed 10 ms windows\n", events);
        return 0;
    }

    // test signal: pre-roll | 2 s noise L | 1 s gap | 2 s noise R | tail
    // The pre-roll carries an inaudible -70 dBFS noise so the audio engine is already running and
    // the plugin is settled when the bursts start (use --cold to measure from a cold start instead).
    const bool cold = task.cold;
    const int pre = (int) ((cold ? 0.5 : 3.0) * fs), burst = (int) (2.0 * fs), gap = (int) (1.0 * fs);
    const int total = pre + burst + gap + burst;
    std::vector<float> sigL ((size_t) total, 0.0f), sigR ((size_t) total, 0.0f);
    const double amp = std::min (1.0, std::pow (10.0, levelDb / 20.0) * std::sqrt (3.0));   // uniform noise with that RMS, never clipped
    unsigned rng = 0x1234567u;
    auto noise = [&] { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) / 16777216.0) * 2.0 - 1.0; };
    const int fade = (int) (0.01 * fs);
    for (int i = 0; i < burst; ++i)
    {
        double w = 1.0;
        if (i < fade) w = (double) i / fade;
        if (burst - i < fade) w = (double) (burst - i) / fade;
        sigL[(size_t) (pre + i)] = (float) (amp * w * noise());
        sigR[(size_t) (pre + burst + gap + i)] = (float) (amp * w * noise());
    }
    if (! cold)
        for (int i = 0; i < pre - fade; ++i)
        {
            sigL[(size_t) i] = (float) (3e-4 * noise());   // about -70 dBFS: keeps the stream running
            sigR[(size_t) i] = (float) (3e-4 * noise());
        }

    std::vector<float> recL, recR;
    int discontinuities = 0, silentPackets = 0;
    const size_t wantFrames = (size_t) total + (size_t) fs;   // + 1 s for latency
    if (! start (true)) return fail ("start", hr);
    size_t written = 0;
    const ULONGLONG t0 = GetTickCount64();
    while (recL.size() < wantFrames && GetTickCount64() - t0 < (ULONGLONG) (1000.0 * wantFrames / fs) + 4000)
    {
        UINT32 n = 0;
        if (! room (n)) return fail ("output device", hr);
        if (n > 0)
        {
            BYTE* p = nullptr;
            if (SUCCEEDED (rr->GetBuffer (n, &p)))
            {
                float* f = (float*) p;
                for (UINT32 i = 0; i < n; ++i)
                {
                    const size_t idx = written + i;
                    const float l = idx < (size_t) total ? sigL[idx] : 0.0f;
                    const float r = idx < (size_t) total ? sigR[idx] : 0.0f;
                    for (int c = 0; c < ch; ++c)
                        f[(size_t) i * ch + c] = c == 0 ? l : c == 1 ? r : 0.0f;
                }
                rr->ReleaseBuffer (n, 0);
                written += n;
            }
        }

        UINT32 ps = 0;
        while (SUCCEEDED (cap->GetNextPacketSize (&ps)) && ps > 0)
        {
            BYTE* d = nullptr; UINT32 fr = 0; DWORD flags = 0;
            if (FAILED (cap->GetBuffer (&d, &fr, &flags, nullptr, nullptr))) break;
            const float* f = (const float*) d;
            if (flags & AUDCLNT_BUFFERFLAGS_DATA_DISCONTINUITY) ++discontinuities;
            if (flags & AUDCLNT_BUFFERFLAGS_SILENT) silentPackets += 1;
            for (UINT32 i = 0; i < fr; ++i)
            {
                const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
                recL.push_back (silent ? 0.0f : f[(size_t) i * ch]);
                recR.push_back (silent ? 0.0f : f[(size_t) i * ch + 1]);
            }
            cap->ReleaseBuffer (fr);
        }
        Sleep (5);
    }
    rc->Stop();
    cc->Stop();
    std::printf ("Played %.1f s, recorded %.1f s of the output (wall clock %.1f s), %d discontinuities, %d silent packets\n",
                 written / fs, recL.size() / fs, (GetTickCount64() - t0) / 1000.0, discontinuities, silentPackets);
    double burstOppDb = 0.0;   // opposite-channel level during the bursts (worst of both), relative to the driven channel
    {
        // recorded level in the middle of each burst vs what was played
        auto rmsOf = [] (const std::vector<float>& v, size_t a, size_t b)
        {
            double e = 0; size_t n = 0;
            for (size_t i = a; i < std::min (b, v.size()); ++i) { e += (double) v[i] * v[i]; ++n; }
            return n ? 20.0 * std::log10 (std::sqrt (e / n) + 1e-12) : -999.0;
        };
        const size_t a1 = (size_t) (pre + burst / 4), b1 = (size_t) (pre + 3 * burst / 4);
        const size_t a2 = a1 + (size_t) (burst + gap), b2 = b1 + (size_t) (burst + gap);
        std::printf ("Recorded level, middle of L burst: L %.1f / R %.1f dBFS; middle of R burst: L %.1f / R %.1f dBFS (played %.1f dBFS)\n",
                     rmsOf (recL, a1, b1), rmsOf (recR, a1, b1), rmsOf (recL, a2, b2), rmsOf (recR, a2, b2), levelDb);
        burstOppDb = std::min (rmsOf (recR, a1, b1) - rmsOf (recL, a1, b1), rmsOf (recL, a2, b2) - rmsOf (recR, a2, b2));
    }

    // Time-gate each burst (from 50 ms before it to 300 ms after it ends) so the other burst's
    // response cannot leak into the deconvolution as noise.
    auto gate = [] (const std::vector<float>& v, int from, int to)
    {
        std::vector<float> g (v.size(), 0.0f);
        for (int i = std::max (0, from); i < std::min ((int) v.size(), to); ++i) g[(size_t) i] = v[(size_t) i];
        return g;
    };
    const int gL0 = pre - (int) (0.05 * fs), gL1 = pre + burst + (int) (0.3 * fs);
    const int gR0 = gL0 + burst + gap, gR1 = gL1 + burst + gap;
    const auto sigLg = gate (sigL, gL0, gL1), sigRg = gate (sigR, gR0, gR1);
    const auto recLa = gate (recL, gL0, gL1), recRa = gate (recR, gL0, gL1);   // during the L burst
    const auto recLb = gate (recL, gR0, gR1), recRb = gate (recR, gR0, gR1);   // during the R burst
    int N = 1;
    while (N < (int) (recL.size() + sigL.size())) N <<= 1;
    const auto hLL = deconvolve (recLa, sigLg, N), hRL = deconvolve (recRa, sigLg, N);   // out L / out R  from  in L
    const auto hRR = deconvolve (recRb, sigRg, N), hLR = deconvolve (recLb, sigRg, N);   // out R / out L  from  in R
    const int lim = std::min (N / 2, (int) fs);   // latency below 1 s
    const int pL = peakOf (hLL, lim), pR = peakOf (hRR, lim);
    std::printf ("Path latency (incl. Windows buffering): L %.1f ms, R %.1f ms\n", 1000.0 * pL / fs, 1000.0 * pR / fs);
    std::printf ("Main peaks: L->L %.3f, R->R %.3f | opposite at same time: L->R %.3f, R->L %.3f\n",
                 hLL[(size_t) pL], hRR[(size_t) pR], hRL[(size_t) pL], hLR[(size_t) pR]);

    // 1. crosstalk canceller output on the opposite channel
    const int a = pL - (int) (0.005 * fs), b = pL + (int) (0.040 * fs);
    const double eMain = std::min (energy (hLL, a, b), energy (hRR, a, b));
    const double xL = 10.0 * std::log10 (energy (hRL, a, b) / std::max (energy (hLL, a, b), 1e-30));
    const double xR = 10.0 * std::log10 (energy (hLR, a, b) / std::max (energy (hRR, a, b), 1e-30));
    std::printf ("\n[1] XTC: opposite-channel output for one-sided input: L->R %+.1f dB, R->L %+.1f dB\n", xL, xR);
    std::printf ("    (plain stereo / bypass: below about -40 dB; ClearXTC active: roughly -15..-3 dB)\n");
    // Also require real opposite-channel signal during the bursts (and non-silent main paths): with muted/silent
    // output, near-zero noise can produce a bogus ~0 dB ratio.
    std::printf ("    opposite channel during the bursts: %+.1f dB\n", burstOppDb);
    const bool xtcOn = eMain >= 1e-5 && xL > -30.0 && xR > -30.0 && xL < -0.5 && xR < -0.5 && burstOppDb > -40.0;
    std::printf ("    => %s\n", xtcOn ? "XTC IS APPLIED to the real output" : "NO crosstalk cancellation in the real output");

    // 1b. centre (L+R) must be a pure delay: ClearXTC leaves the sum channel untouched.
    //     By linearity, out L for a centred input = hLL + hLR. Residual = energy outside the main tap.
    {
        std::vector<double> c (hLL.size());
        for (size_t i = 0; i < c.size(); ++i) c[i] = hLL[i] + hLR[i];
        const int pc = peakOf (c, lim);
        const double mainTap = c[(size_t) pc] * c[(size_t) pc];
        const double all = energy (c, pc - (int) (0.005 * fs), pc + (int) (0.040 * fs));
        const double resDb = 10.0 * std::log10 (std::max (all - mainTap, 1e-30) / std::max (mainTap, 1e-30));
        std::printf ("\n[1b] Centre (L+R) path: residual outside one delayed sample %+.1f dB (pure delay: below about -35 dB)\n", resDb);
        std::printf ("    => %s\n", resDb < -35.0 ? "centre is passed through unchanged (delay only)" : "centre is being changed");
    }

    // 2. symmetry: delay and level of the R path relative to the L path
    double tau = 0, gdb = 0;
    relativeDelay (hLL, hRR, pL, fs, tau, gdb);
    std::printf ("\n[2] Symmetry: R path vs L path delay %+.3f samples (%+.1f us), level %+.2f dB\n", tau, tau / fs * 1e6, gdb);
    std::printf ("    => %s\n", std::abs (tau) < 0.1 && std::abs (gdb) < 0.2 ? "left and right are processed identically"
                                                                            : "left and right differ - see numbers above");
    return 0;
}
