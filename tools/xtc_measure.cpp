// xtc_measure - personal loudspeaker-to-ear measurement with in-ear microphones, command line.
// The plugin panel does the same (Source/Measure.h, Source/MeasureAudio.*); this tool is for tests
// (selftest in CI) and for measuring without the panel.
//
// The measurement sequence: K head positions; at each, an exponential sine sweep (20 Hz-20 kHz)
// from the LEFT speaker, then one from the RIGHT speaker, then a pause in which a spoken prompt says
// how to move the head very slightly. Both ears are recorded at once (left mic = channel 1).
//
//   xtc_measure list                                   output / input devices (for --out / --in)
//   xtc_measure play [--out <name part>] [--positions 5] [--level -15] [--wait 20] [--voice | --prompts <dir>]
//   xtc_measure live --in <name part> [--out <name part>] [--wav rec.wav] [... as play]
//     --wait: seconds before the start (countdown at its end); --voice: Korean spoken prompts
//     (Windows voice); --prompts: folder with start.wav, pos2.wav .. pos<K>.wav, end.wav
//   xtc_measure voice <dir> [--wait 20] [--positions 5]   only write the spoken prompts
//   xtc_measure analyze <recording.wav> [--angle 25.2] [--file out.xtch] [--positions 5] [--window-ms 6]
//   xtc_measure apply <newest.xtch> <file in use.xtch> --file out.xtch   what [use this measurement] writes (meas::adoptMeasurement)
//   xtc_measure compare <newest.xtch> <file in use.xtch>    how much either leaves at the far ear as it was just measured (meas::compareFrontFilters)
//   xtc_measure selftest <sadie_hrir.xtch> [--save-recording fake.wav]
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <shellapi.h>

#include "Measure.h"
#include "MeasureAudio.h"
#include "ClosedLoop.h"

#include <charconv>
#include <cstdlib>
#include <filesystem>
#include <map>

using namespace xtc;
using namespace xtc::meas;

namespace
{
std::string utf8 (const wchar_t* w)
{
    const int n = WideCharToMultiByte (CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    std::string s ((size_t) std::max (0, n - 1), '\0');
    if (n > 1) WideCharToMultiByte (CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr);
    return s;
}

// ---------------------------------------------------------------------------------------------
// selftest: synthetic recording from a SADIE II subject (+ desk reflection, noise, mic mismatch,
// clock drift, unknown start) -> analysis -> compare with the truth -> design -> cancellation
struct RawSet { double fs; int taps; std::vector<std::pair<std::string, std::map<int, std::pair<std::vector<float>, std::vector<float>>>>> subj; };
bool readRaw (const char* path, RawSet& r)
{
    RawFile file;                       // read and checked in one place only
    if (! readXtch (path, file)) return false;
    r = {};
    r.fs   = file.fs;
    r.taps = (int) file.taps;
    for (const auto& s : file.subjects)
    {
        std::map<int, std::pair<std::vector<float>, std::vector<float>>> m;
        for (size_t i = 0; i < s.az.size(); ++i)
            m[(int) std::lround (s.az[i])] = { s.l[i], s.r[i] };
        r.subj.push_back ({ s.name, std::move (m) });
    }
    return ! r.subj.empty();
}

int selftest (const char* sadiePath, const std::string& saveRecording)
{
    RawSet raw;
    if (! readRaw (sadiePath, raw)) { std::printf ("측정 데이터를 읽지 못했습니다\n"); return 1; }
    MeasuredSet sadie;
    {
        std::ifstream f (pathOf (sadiePath), std::ios::binary);
        std::vector<char> blob ((std::istreambuf_iterator<char> (f)), std::istreambuf_iterator<char>());
        loadMeasuredSet (blob.data(), blob.size(), sadie);
    }
    if (raw.subj.size() <= 16 || sadie.subjects.size() <= 16)
    {
        std::printf ("자체 검사에는 17개 이상의 측정 개체가 포함된 SADIE 파일이 필요합니다.\n");
        return 1;
    }
    const double fs = raw.fs, angle = 26.0;
    Sequence s;
    s.wait = 20.0;   // like the recorder mode: time to walk back and sit down
    // fake spoken prompts (voiced, syllable rhythm, speech formants) in place of the real voice files
    auto fakeSpeech = [&] (double sec, double f0)
    {
        Prompt p; p.fs = fs; p.x.resize ((size_t) (sec * fs));
        for (size_t i = 0; i < p.x.size(); ++i)
        {
            const double t = (double) i / fs, syl = std::max (0.0, std::sin (2 * kPi * 4.0 * t));
            double v = 0;
            for (int h = 1; h * f0 < 4000.0; ++h)
            {
                const double f = h * f0;
                const double w = std::exp (-std::pow ((f - 700.0) / 300.0, 2)) + 0.6 * std::exp (-std::pow ((f - 1800.0) / 400.0, 2)) + 0.1;
                v += w * std::sin (2 * kPi * f * t) / std::sqrt ((double) h);
            }
            p.x[i] = syl * v;
        }
        return p;
    };
    Prompts fake;
    fake.start = fakeSpeech (6.0, 210.0); fake.end = fakeSpeech (3.0, 200.0);
    fake.move.assign ((size_t) s.positions, {});
    for (int k = 1; k < s.positions; ++k) fake.move[(size_t) k] = fakeSpeech (2.5, 190.0 + 10.0 * k);
    std::vector<float> spL, spR, cueL, cueR;
    makeSequence (s, fs, spL, spR, &fake);
    makeSequence (s, fs, cueL, cueR, &fake, false);   // the beeps and prompts alone
    int failures = 0;
    auto check = [&] (bool ok, const char* what) { if (! ok) { std::printf ("  실패: %s\n", what); ++failures; } };

    // WAV files: 32-bit float (what the H1essential records) round trip, and 24-bit PCM reading
    {
        std::vector<std::vector<float>> x (2, std::vector<float> (1000));
        for (int i = 0; i < 1000; ++i) { x[0][(size_t) i] = (float) std::sin (0.01 * i) * 0.5f; x[1][(size_t) i] = -x[0][(size_t) i]; }
        const bool written = writeWav ("selftest_f32.wav", 48000, x);
        double fsR = 0; std::vector<std::vector<float>> y;
        const bool okF = written && readWav ("selftest_f32.wav", fsR, y) && fsR == 48000 && y.size() == 2 && y[0] == x[0] && y[1] == x[1];
        // 24-bit PCM, written by hand
        {
            std::ofstream f ("selftest_p24.wav", std::ios::binary);
            auto w32 = [&] (unsigned v) { f.write ((const char*) &v, 4); };
            auto w16 = [&] (unsigned v) { const uint16_t t = (uint16_t) v; f.write ((const char*) &t, 2); };
            f.write ("RIFF", 4); w32 (36 + 1000 * 6); f.write ("WAVE", 4);
            f.write ("fmt ", 4); w32 (16); w16 (1); w16 (2); w32 (44100); w32 (44100 * 6); w16 (6); w16 (24);
            f.write ("data", 4); w32 (1000 * 6);
            for (int i = 0; i < 1000; ++i)
                for (int c = 0; c < 2; ++c)
                {
                    const int32_t v = (int32_t) std::lround (x[(size_t) c][(size_t) i] * 8388607.0);
                    const unsigned char b[3] = { (unsigned char) (v & 255), (unsigned char) ((v >> 8) & 255), (unsigned char) ((v >> 16) & 255) };
                    f.write ((const char*) b, 3);
                }
        }
        double maxErr = 1;
        const bool okP = readWav ("selftest_p24.wav", fsR, y) && fsR == 44100 && y.size() == 2;
        if (okP) { maxErr = 0; for (int c = 0; c < 2; ++c) for (int i = 0; i < 1000; ++i) maxErr = std::max (maxErr, (double) std::abs (y[(size_t) c][(size_t) i] - x[(size_t) c][(size_t) i])); }
        std::remove ("selftest_f32.wav"); std::remove ("selftest_p24.wav");
        std::printf ("[WAV] 32비트 실수 왕복: %s, 24비트 읽기 오차 %.1e\n", okF ? "정확" : "틀림", maxErr);
        check (okF && okP && maxErr < 1e-6, "WAV 파일 읽기/쓰기");
    }

    // Keep-alive outside sweeps: strictly 0.0f inside every sweep + guard margin [-0.50 s, +1.05 s], -90 dBFS RMS in waits
    {
        const Sequence s7 = Sequence::makeTracking7 (15.0);
        std::vector<float> rawL, rawR, kaL, kaR;
        makeSequence (s7, 48000.0, rawL, rawR, nullptr, true);
        kaL = rawL; kaR = rawR;
        applyKeepAliveOutsideSweeps (s7, 48000.0, kaL, kaR);
        double maxSweepGuardDiff = 0.0;
        for (int k = 0; k < s7.positions; ++k)
        {
            const size_t i0 = (size_t) std::max (0.0, std::floor ((s7.startL (k) - 0.50) * 48000.0));
            const size_t i1 = std::min (rawL.size(), (size_t) std::ceil ((s7.startR (k) + s7.sweepSec + 1.05) * 48000.0));
            for (size_t i = i0; i < i1; ++i)
            {
                maxSweepGuardDiff = std::max (maxSweepGuardDiff, (double) std::abs (kaL[i] - rawL[i]));
                maxSweepGuardDiff = std::max (maxSweepGuardDiff, (double) std::abs (kaR[i] - rawR[i]));
            }
        }
        double eWait = 0.0, pkWait = 0.0;
        const size_t w0 = (size_t) (1.0 * 48000.0), w1 = (size_t) (5.0 * 48000.0);
        for (size_t i = w0; i < w1; ++i)
        {
            eWait += 0.5 * ((double) kaL[i] * kaL[i] + (double) kaR[i] * kaR[i]);
            pkWait = std::max (pkWait, (double) std::max (std::abs (kaL[i]), std::abs (kaR[i])));
        }
        const double rmsDb = 10.0 * std::log10 (eWait / (double) (w1 - w0) + 1e-30);
        std::printf ("[keep-alive] 스윕·보호구간 오차 %.1e (기대 0), 대기구간 RMS %.1f dBFS (피크 %.1e)\n",
                     maxSweepGuardDiff, rmsDb, pkWait);
        check (maxSweepGuardDiff == 0.0 && rmsDb > -95.0 && rmsDb < -84.0 && pkWait < 1.0e-4,
               "비(非)스윕 대기 구간 keep-alive 및 스윕 보호 구간 0.0f 유지");
    }

    for (size_t subjIdx : { (size_t) 13, (size_t) 16 })   // two human subjects with 25/26/27 degree data
    {
        const auto& subj = raw.subj[subjIdx].second;
        std::printf ("\n== 가짜 녹음: %s, %d도, 위치 %d곳 (책상 반사, 잡음, 마이크 감도 차이, 시계 차이,\n"
                     "   앉기 전 마이크 부딪힘과 발소리, 목소리 안내, 쉬는 동안 기침 포함)\n", raw.subj[subjIdx].first.c_str(), (int) angle, s.positions);
        // the listener's IRs incl. a desk reflection 2.5 ms later at -10 dB (part of the truth too)
        const int refl = (int) std::lround (0.0025 * fs);
        auto nearestIR = [&] (int az) -> const std::pair<std::vector<float>, std::vector<float>>&
        {
            auto best = subj.begin();
            for (auto it = subj.begin(); it != subj.end(); ++it) if (std::abs (it->first - az) < std::abs (best->first - az)) best = it;
            return best->second;
        };
        auto withRefl = [&] (const std::vector<float>& h)
        {
            std::vector<float> o (h.size() + (size_t) refl, 0.0f);
            for (size_t i = 0; i < h.size(); ++i) { o[i] += h[i]; o[i + (size_t) refl] += 0.316f * h[i]; }
            return o;
        };
        // head moves by up to 2 degrees between positions
        const int offs[] = { 0, 1, -1, 0, 1 };
        // the recorder was started 17.7 s before the PC began to play (plus the 20 s wait)
        const size_t n = spL.size(), lead = (size_t) (17.7 * fs);
        std::vector<std::vector<float>> rec (2, std::vector<float> (n + lead + (size_t) fs, 0.0f));
        // the beeps and voice reach both ears
        for (size_t i = 0; i < n; ++i)
            if (cueL[i] != 0.0f) { const float v = 0.25f * (cueL[i] + cueR[i]); rec[0][lead + i] += v; rec[1][lead + i] += 0.8f * v; }
        // before the first sweep: the mics bumped while putting them in (near full scale, with a
        // click), footsteps walking back to the seat, clothes rustling
        {
            unsigned rr = 777u;
            auto rnd = [&] { rr = rr * 1664525u + 1013904223u; return ((rr >> 8) / 16777216.0) * 2.0 - 1.0; };
            auto thump = [&] (double t0, double amp, double f, int ch)
            {
                const size_t o = (size_t) (t0 * fs);
                for (size_t i = 0; i < (size_t) (0.25 * fs); ++i)
                {
                    const double t = (double) i / fs;
                    const double v = (i == 0 ? 0.99 : 0.0) + amp * std::exp (-t / 0.03) * std::sin (2 * kPi * f * t);
                    for (int c = 0; c < 2; ++c) if (ch < 0 || ch == c) rec[(size_t) c][o + i] = (float) std::clamp (rec[(size_t) c][o + i] + v, -0.99, 0.99);
                }
            };
            for (double t : { 3.0, 7.5, 12.0, 18.0, 25.0, 31.0 }) thump (t, 0.9, 40.0, ((int) t) % 2);
            for (double t = 26.0; t < 33.0; t += 0.6) thump (t, 0.2, 60.0, -1);
            for (size_t i = 0; i < (size_t) fs; ++i) { const double v = 0.1 * rnd(); rec[0][(size_t) (35.0 * fs) + i] += (float) v; rec[1][(size_t) (35.0 * fs) + i] += (float) (0.7 * v); }
            // a cough in the pause after position 2 (after the prompt, before the next sweep window)
            const size_t c0 = lead + (size_t) ((s.cueAt (1) + 3.2) * fs);
            double lp = 0;
            for (size_t i = 0; i < (size_t) (0.3 * fs); ++i)
            {
                lp += 0.3 * (rnd() - lp);
                const double v = 0.05 * std::sin (kPi * (double) i / (0.3 * fs)) * lp * 3.0;
                rec[0][c0 + i] += (float) v; rec[1][c0 + i] += (float) v;
            }
        }
        for (int k = 0; k < s.positions; ++k)
        {
            const int az = (int) angle + offs[k];
            const auto& fromL = nearestIR (az);    // source on the left
            const auto& fromR = nearestIR (-az);
            const std::vector<float> hLL = withRefl (fromL.first), hRL = withRefl (fromL.second);
            const std::vector<float> hLR = withRefl (fromR.first), hRR = withRefl (fromR.second);
            const size_t a0 = (size_t) std::lround (s.startL (k) * fs), a1 = (size_t) std::lround (s.startR (k) * fs);
            const size_t sn = (size_t) std::lround (Sequence::sweep * fs);
            for (size_t i = 0; i < sn; ++i)
                for (size_t j = 0; j < hLL.size(); ++j)
                {
                    rec[0][lead + a0 + i + j] += spL[a0 + i] * hLL[j];
                    rec[1][lead + a0 + i + j] += spL[a0 + i] * hRL[j];
                    rec[0][lead + a1 + i + j] += spR[a1 + i] * hLR[j];
                    rec[1][lead + a1 + i + j] += spR[a1 + i] * hRR[j];
                }
        }
        // right mic 1 dB more sensitive, noise at -75 dBFS, recorder clock 40 ppm fast
        unsigned rng = 12345u;
        auto noise = [&] { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) / 16777216.0) * 2.0 - 1.0; };
        std::vector<std::vector<float>> out (2, std::vector<float> (rec[0].size()));
        const double ratio = 1.0 + 40e-6;
        // Lanczos (8 lobes) between samples, like a real recorder's clean sampling. Linear interpolation
        // (used until 2026-12-17) is a low-pass that depends on the fractional position, which drifts by
        // 40 ppm: the left and right sweeps, 4.5 s apart, got different responses (up to 0.5 dB near
        // 6 kHz), an error of the fake recording that only the per-ear (cross-sweep) ratios can see.
        constexpr int lobes = 8;
        for (size_t c = 0; c < 2; ++c)
            for (size_t i = 0; i < out[c].size(); ++i)
            {
                const double t = (double) i * ratio;
                const long i0 = (long) std::floor (t);
                double v = 0.0;
                for (long k = i0 - lobes + 1; k <= i0 + lobes; ++k)
                {
                    if (k < 0 || k >= (long) rec[c].size()) continue;
                    const double u = t - (double) k;
                    const double w = std::abs (u) < 1e-9 ? 1.0 : lobes * std::sin (kPi * u) * std::sin (kPi * u / lobes) / (kPi * kPi * u * u);
                    v += rec[c][(size_t) k] * w;
                }
                if (c == 1) v *= 1.122;
                out[c][i] = (float) (v + 0.000178 * 1.732 * noise());
            }

        const auto a = analyze (out, fs, s, 6.0);
        check (a.error.empty(), "녹음에서 측정음을 찾지 못함");
        if (! a.error.empty()) { std::printf ("  %s\n", a.error.c_str()); continue; }

        // Regression test (10th review #1): mid-sweep dropouts (40-1060 Hz mute) MUST be caught even when high-freq tail passes 0.3*mx!
        if (subjIdx == 13)
        {
            const double logSpan = std::log (Sequence::f2 / Sequence::f1);
            const double t40   = s.sweepSec * std::log (40.0   / Sequence::f1) / logSpan;
            const double t1060 = s.sweepSec * std::log (1060.0 / Sequence::f1) / logSpan;
            const double t450  = s.sweepSec * std::log (450.0  / Sequence::f1) / logSpan;
            const double t1000 = s.sweepSec * std::log (1000.0 / Sequence::f1) / logSpan;
            auto muteSliceToRoomNoise = [&] (std::vector<std::vector<float>>& rBuf, double swStartSec, double dt0, double dt1, double ampNoise, unsigned seed)
            {
                const size_t i0 = (size_t) std::lround (((double) lead + (swStartSec + dt0) * fs) / ratio);
                const size_t i1 = std::min (rBuf[0].size(), (size_t) std::lround (((double) lead + (swStartSec + dt1) * fs) / ratio));
                unsigned sRng = seed;
                for (size_t i = i0; i < i1; ++i)
                    for (size_t c = 0; c < 2; ++c)
                    {
                        sRng = sRng * 1664525u + 1013904223u;
                        const double u = ((sRng >> 8) / 16777216.0) * 2.0 - 1.0;
                        rBuf[c][i] = (float) (ampNoise * u);
                    }
            };

            // 1A) Single sweep (5구역 우) loses 40-1060 Hz -> replaced with -43 dBFS ambient noise
            auto outDropOne = out;
            muteSliceToRoomNoise (outDropOne, s.startR (s.positions - 1), t40, t1060, 0.007, 1111u);
            const auto aDropOne = analyze (outDropOne, fs, s, 6.0);
            const bool caughtOne = (aDropOne.dropout
                                    && aDropOne.error.find ("5번째 자세, 오른쪽") != std::string::npos);
            std::printf ("[중도 끊김 1개] %s -> %s\n", caughtOne ? "검출 성공" : "놓침", aDropOne.error.c_str());
            check (caughtOne, "스윕 1개 중저역(40-1060 Hz) 중도 끊김 검출");

            // 1B) ALL sweeps lose 40-1060 Hz simultaneously (worst case: cross-sweep median cannot catch it!)
            auto outDropAll = out;
            for (int kk = 0; kk < s.positions; ++kk)
            {
                muteSliceToRoomNoise (outDropAll, s.startL (kk), t40, t1060, 0.007, 2000u + (unsigned) kk * 2u);
                muteSliceToRoomNoise (outDropAll, s.startR (kk), t40, t1060, 0.007, 2001u + (unsigned) kk * 2u);
            }
            const auto aDropAll = analyze (outDropAll, fs, s, 6.0);
            const bool caughtAll = (aDropAll.dropout && ! aDropAll.error.empty());
            std::printf ("[중도 끊김 전체] %s -> %s\n", caughtAll ? "검출 성공" : "놓침", aDropAll.error.c_str());
            check (caughtAll, "전 스윕 중저역(40-1060 Hz) 중도 끊김 검출");

            // 1C) Noiseless exact-zero 450-1000 Hz dropout on zone 3 Left
            auto recZero = rec;
            const size_t z0 = lead + (size_t) std::lround ((s.startL (2) + t450) * fs);
            const size_t z1 = std::min (recZero[0].size(), lead + (size_t) std::lround ((s.startL (2) + t1000) * fs));
            for (size_t i = z0; i < z1; ++i) { recZero[0][i] = 0.0f; recZero[1][i] = 0.0f; }
            const auto aDropZero = analyze (recZero, fs, s, 6.0);
            const bool caughtZero = (aDropZero.dropout
                                     && aDropZero.error.find ("3번째 자세, 왼쪽") != std::string::npos);
            std::printf ("[무잡음 0.0f 끊김] %s -> %s\n", caughtZero ? "검출 성공" : "놓침", aDropZero.error.c_str());
            check (caughtZero, "무잡음 450-1000 Hz 완전 무음 중도 끊김 검출");
        }

        std::printf ("\n%s", report (a).c_str());
        // both speakers on one time base: the recorder clock (40 ppm off) must be found and removed
        std::printf ("[시계] 녹음기 시계 차이 추정 %+.1f ppm (가짜 녹음: 40 ppm), 두 스피커 같은 시간축: %s\n", a.clockPpm, a.commonTime ? "예" : "아니오");
        check (a.commonTime && std::abs (std::abs (a.clockPpm) - 40.0) < 3.0, "녹음기 시계 차이 추정");

        // truths: the listener's IRs (with the desk reflection, no mic mismatch), full length and
        // cut with the same window as the analysis (measurement accuracy is judged on the latter)
        const std::string tmpM = "selftest_measured.xtch", tmpW = "selftest_truth_win.xtch", tmpF = "selftest_truth_full.xtch";
        writeXtch (tmpM, a, angle);
        Analysis tWin, tFull; tWin.fs = tFull.fs = fs; tWin.taps = tFull.taps = a.taps;
        const int pre = (int) std::lround (kPreMs * 1e-3 * fs);
        for (int k = 0; k < s.positions; ++k)
        {
            const int az = (int) angle + offs[k];
            const auto lL = withRefl (nearestIR (az).first), rL = withRefl (nearestIR (az).second);
            const auto lR = withRefl (nearestIR (-az).first), rR = withRefl (nearestIR (-az).second);
            auto dbl = [] (const std::vector<float>& h) { return std::vector<double> (h.begin(), h.end()); };
            auto peakOf = [] (const std::vector<float>& h) { size_t p = 0; for (size_t i = 0; i < h.size(); ++i) if (std::abs (h[i]) > std::abs (h[p])) p = i; return (long) p; };
            PositionResult w, f;
            const long sl = peakOf (lL) - pre, sr = peakOf (rR) - pre;
            w.lFromL = windowIR (dbl (lL), sl, 1.0, fs, 6.0, a.taps); w.rFromL = windowIR (dbl (rL), sl, 1.0, fs, 6.0, a.taps);
            w.lFromR = windowIR (dbl (lR), sr, 1.0, fs, 6.0, a.taps); w.rFromR = windowIR (dbl (rR), sr, 1.0, fs, 6.0, a.taps);
            // on the left speaker's time base, as the analysis does (its window starts at its own peak too)
            delayIR (w.lFromR, (double) (sr - sl)); delayIR (w.rFromR, (double) (sr - sl));
            auto pad = [&] (std::vector<float> h) { h.resize ((size_t) a.taps, 0.0f); return h; };
            f.lFromL = pad (lL); f.rFromL = pad (rL); f.lFromR = pad (lR); f.rFromR = pad (rR);
            tWin.pos.push_back (w); tFull.pos.push_back (f);
        }
        tWin.commonTime = tFull.commonTime = true;   // per-ear ratios too (XTCH v2)
        writeXtch (tmpW, tWin, angle);
        writeXtch (tmpF, tFull, angle);
        MeasuredSet mm, tw, tf;
        auto load = [] (const std::string& p, MeasuredSet& m)
        {
            std::ifstream f (p, std::ios::binary);
            std::vector<char> blob ((std::istreambuf_iterator<char> (f)), std::istreambuf_iterator<char>());
            return loadMeasuredSet (blob.data(), blob.size(), m, true);   // geometric: mic mismatch cancels
        };
        check (load (tmpM, mm) && load (tmpW, tw) && load (tmpF, tf) && mm.subjects.size() == (size_t) s.positions, "결과 파일 읽기");
        std::remove (tmpM.c_str()); std::remove (tmpW.c_str()); std::remove (tmpF.c_str());
        if (mm.subjects.size() != (size_t) s.positions) continue;

        // the symmetric ratio G and, when both sets have them, each ear's own ratio (right speaker /
        // left speaker at that ear: needs both speakers on one time base and level)
        // (per-ear maxima in eDb / ePh)
        auto compare = [&] (const MeasuredSet& x, const MeasuredSet& y, double& maxDb, double& maxPh, double* eDb = nullptr, double* ePh = nullptr)
        {
            maxDb = 0; maxPh = 0;
            double pDb = 0, pPh = 0;
            auto add = [&] (cd gx, cd gy, double& mDb, double& mPh)
            {
                mDb = std::max (mDb, std::abs (db (std::abs (gx)) - db (std::abs (gy))));
                mPh = std::max (mPh, std::abs (std::arg (gx / gy)));
            };
            for (int k = 0; k < s.positions; ++k)
                for (double f = 300; f <= 6000; f *= std::pow (2.0, 1.0 / 12.0))
                {
                    const auto& sx = x.subjects[(size_t) k];
                    const auto& sy = y.subjects[(size_t) k];
                    add (x.G (sx, f, angle), y.G (sy, f, angle), maxDb, maxPh);
                    if (x.perEar && y.perEar)
                    {
                        add (x.ratio (sx.xLogMag, sx.xPhase, f), y.ratio (sy.xLogMag, sy.xPhase, f), pDb, pPh);
                        add (x.ratio (sx.yLogMag, sx.yPhase, f), y.ratio (sy.yLogMag, sy.yPhase, f), pDb, pPh);
                    }
                }
            if (eDb != nullptr) *eDb = pDb;
            if (ePh != nullptr) *ePh = pPh;
        };
        double mDb, mPh, wDb, wPh, eDb = 9, ePh = 9;
        compare (mm, tw, mDb, mPh, &eDb, &ePh);
        compare (tw, tf, wDb, wPh);
        check (mm.perEar && tw.perEar && tf.perEar, "두 스피커 같은 시간축 파일 (귀별 비율)");
        std::printf ("[정확도] 측정값 vs 같은 창으로 자른 정답 (300 Hz-6 kHz, 위치 %d곳, 두 귀 사이 비율): 크기 최대 %.2f dB, 위상 최대 %.3f rad\n", s.positions, mDb, mPh);
        std::printf ("         (참고: 6 ms 창으로 자른 효과 자체는 크기 최대 %.2f dB, 위상 최대 %.3f rad)\n", wDb, wPh);
        std::printf ("         귀별 비율 (오른쪽 스피커 / 왼쪽 스피커, 같은 귀): 크기 최대 %.2f dB, 위상 최대 %.3f rad\n", eDb, ePh);
        check (mDb < 0.5 && mPh < 0.06, "측정 정확도");
        // Per-ear ratios compare two sweeps, each windowed from its own ipsilateral peak. SADIE H4's
        // ipsilateral responses have two peaks 14 samples apart of almost the same height (0.43 / 0.41):
        // the analysis (reflection, noise, clock) and the clean truth can pick different ones, which
        // moves a 6 ms window by 0.3 ms (0.5 dB / 0.09 rad here; H7: 0.14 dB / 0.02 rad).
        check (eDb < 0.75 && ePh < 0.12, "귀별 비율 정확도");

        // the recorder may be set to 44.1 kHz while the PC plays at 48 kHz: same recording, resampled
        MeasuredSet m2;
        if (subjIdx == 13)
        {
            const double fs2 = 44100.0, r = fs / fs2, fc = 0.5 * fs2 / fs * 0.92;   // cut-off, cycles per input sample
            const int half = 32;
            std::vector<std::vector<float>> out2 (2, std::vector<float> ((size_t) ((double) out[0].size() / r)));
            for (size_t c = 0; c < 2; ++c)
                for (size_t m = 0; m < out2[c].size(); ++m)
                {
                    const double t = (double) m * r;
                    const long k0 = (long) std::floor (t);
                    double acc = 0;
                    for (long k = k0 - half + 1; k <= k0 + half; ++k)
                    {
                        if (k < 0 || k >= (long) out[c].size()) continue;
                        const double u = t - (double) k;
                        const double sinc = std::abs (u) < 1e-9 ? 1.0 : std::sin (2 * kPi * fc * u) / (2 * kPi * fc * u);
                        acc += out[c][(size_t) k] * 2 * fc * sinc * (0.5 + 0.5 * std::cos (kPi * u / half));
                    }
                    out2[c][m] = (float) acc;
                }
            if (! saveRecording.empty())
            {
                const bool saved = writeWav (saveRecording, fs2, out2);
                std::printf ("가짜 녹음(44.1 kHz) 저장: %s\n", saved ? saveRecording.c_str() : "안 됨");
                check (saved, "가짜 녹음 저장");
            }
            const auto a2 = analyze (out2, fs2, s, 6.0);
            check (a2.error.empty(), "44.1 kHz 녹음에서 측정음을 찾지 못함");
            const std::string tmp2 = "selftest_44k.xtch";
            if (a2.error.empty() && writeXtch (tmp2, a2, angle) && load (tmp2, m2) && m2.subjects.size() == (size_t) s.positions)
            {
                double d2, p2;
                compare (m2, tw, d2, p2);
                std::printf ("[녹음기 44.1 kHz] 측정값 vs 정답: 크기 최대 %.2f dB, 위상 최대 %.3f rad\n", d2, p2);
                check (d2 < 0.5 && p2 < 0.06, "44.1 kHz 녹음 정확도");
            }
            else check (false, "44.1 kHz 결과 파일");
            std::remove (tmp2.c_str());
        }

        // design from the measurement vs the default blend, scored per band on the full true ears
        struct Band { double lo, hi; };
        const Band bands[] = { { 300, 1000 }, { 1000, 1600 }, { 1600, 2500 }, { 2500, 3500 }, { 3500, 6000 }, { 6000, 9000 } };
        // Honest per-ear crosstalk on the full, unsmoothed true IRs (both speakers, both ears): at each
        // ear the unwanted channel over the wanted one, with both speaker filters (the same filter twice
        // for symmetric designs). Until 2026-12-17 this used the smoothed symmetric ratio G, which a
        // per-ear design cannot be scored on.
        auto dtft = [] (const std::vector<float>& h, double w)
        {
            cd acc = 0;
            for (size_t i = 0; i < h.size(); ++i) acc += (double) h[i] * std::polar (1.0, -w * (double) i);
            return acc;
        };
        // Median in dB over the band, both ears and every position: a mean of power ratios is set by the
        // deepest notches of the raw ipsilateral responses (+13 dB at 6-9 kHz for one SADIE head).
        auto score = [&] (const Result& r, const Band& bd)
        {
            const auto& hdR = r.hdR.empty() ? r.hd : r.hdR;
            std::vector<double> v;
            for (double f = bd.lo; f <= bd.hi; f *= std::pow (2.0, 1.0 / 24.0))
            {
                cd hl = 0, hr = 0;
                const double w = 2 * kPi * f / fs;
                for (size_t i = 0; i < r.hd.size(); ++i)
                {
                    const cd e = std::polar (1.0, -w * ((double) i - r.latency));
                    hl += (double) r.hd[i] * e; hr += (double) hdR[i] * e;
                }
                for (const auto& pk : tFull.pos)   // every head position the listener used
                {
                    const cd ll = dtft (pk.lFromL, w), rl = dtft (pk.rFromL, w), lr = dtft (pk.lFromR, w), rr = dtft (pk.rFromR, w);
                    const cd x = lr / ll, y = rl / rr, u = hl - x * hr, vv = y * hl - hr;
                    v.push_back (db (std::abs ((1.0 + x) - u) / std::abs ((1.0 + x) + u)));
                    v.push_back (db (std::abs ((1.0 + y) + vv) / std::abs ((1.0 + y) - vv)));
                }
            }
            std::nth_element (v.begin(), v.begin() + (long) (v.size() / 2), v.end());
            return v[v.size() / 2];
        };
        Params pm; pm.halfAngleDeg = angle; pm.measured = &mm; pm.headModel = kMeasuredOriginalIndex;
        pm.fitIterations = kOwnEarsFitIterations;   // as the plugin
        // fair comparison: the generic design must not have seen this listener (leave this subject out)
        MeasuredSet others = sadie;
        others.subjects.erase (others.subjects.begin() + (long) subjIdx);
        Params pb; pb.halfAngleDeg = angle; pb.measured = &others;
        // The plugin's "my ears" model uses the normal 3.5-6 kHz fade (the 5-8 kHz fade was dropped on
        // 2026-12-11, see PluginProcessor::readParams). The wider band is printed for reference only:
        // this score uses the same symmetric, smoothed ratio the filter is designed from, so it flatters
        // the high band; scored on raw per-ear HRIRs the wider band gave no gain.
        Params pw = pm; pw.fadeStartHz = 5000; pw.fadeEndHz = 8000;
        const auto rMinimax = design (pm), rWide = design (pw), rBlend = design (pb);
        std::printf ("[효과] 이 귀의 머리 위치 %d곳, 양쪽 귀 크로스토크 (중간값):\n", s.positions);
        std::printf ("   %-14s %14s %16s %20s\n", "대역", "기본 블렌드", "측정값", "8 kHz까지(참고)");
        double gMin = 0, gWide = 0, gLow = 0; bool notWorse = true; int nBands = 0, nLow = 0;
        for (const auto& bd : bands)
        {
            const double bl = score (rBlend, bd), mn = score (rMinimax, bd), wd = score (rWide, bd);
            std::printf ("   %4.0f-%4.0f Hz %12.1f dB %14.1f dB %18.1f dB\n", bd.lo, bd.hi, bl, mn, wd);
            gMin += bl - mn; gWide += bl - wd; ++nBands;
            if (bd.hi <= 3500) { gLow += bl - mn; ++nLow; }
            notWorse = notWorse && mn < bl + 0.5;
        }
        std::printf ("   대역 평균 개선: %.1f dB, 300 Hz-3.5 kHz 평균 %.1f dB (8 kHz까지 넓히면 %.1f dB, 참고)\n",
                     gMin / nBands, gLow / nLow, gWide / nBands);
        // How much the measurement gains depends on how well the blend already fits this person (the two
        // SADIE test listeners: 0.8 and 1.8 dB over all bands). The old "> 1.5 dB" limit was met only
        // through the flattered 3.5-6 kHz score of the 8 kHz filter, so the check is now: never worse
        // in any band, and better on average.
        check (notWorse && gMin / nBands > 0.5, "측정값 필터가 모든 대역에서 같거나 좋고, 평균 0.5 dB 이상 좋아야 함");
        if (! m2.empty())   // the filter designed from the 44.1 kHz recording must work as well
        {
            Params p2 = pm; p2.measured = &m2;
            const auto r2 = design (p2);
            double worst = 0;
            for (const auto& bd : bands) worst = std::max (worst, std::abs (score (r2, bd) - score (rMinimax, bd)));
            std::printf ("   44.1 kHz 녹음으로 만든 필터: 대역별 차이 최대 %.2f dB\n", worst);
            check (worst < 0.5, "44.1 kHz 녹음으로 만든 필터");
        }
    }

    // ---- Closed-Loop 2nd-Stage Calibration selftest ----
    {
        std::printf ("\n== 폐루프 2단계 잔차 보정 자체 검사\n");
        const auto& subj = raw.subj[13].second;
        auto nearestIR = [&] (int az) -> const std::pair<std::vector<float>, std::vector<float>>&
        {
            auto best = subj.begin();
            for (auto it = subj.begin(); it != subj.end(); ++it) if (std::abs (it->first - az) < std::abs (best->first - az)) best = it;
            return best->second;
        };
        const int refl = (int) std::lround (0.0025 * fs);
        auto withRefl = [&] (const std::vector<float>& h, float rGain, int rOff)
        {
            std::vector<float> o (h.size() + (size_t) rOff + 64, 0.0f);
            for (size_t i = 0; i < h.size(); ++i) { o[i] += h[i]; o[i + (size_t) rOff] += rGain * h[i]; }
            return o;
        };

        // 1) Build baseline RawFile (with 8192-tap longFront)
        Analysis baseAn; baseAn.fs = fs; baseAn.taps = 512; baseAn.longTaps = 8192; baseAn.commonTime = true;
        const int pre = (int) std::lround (kPreMs * 1e-3 * fs);
        for (int k = 0; k < 5; ++k)
        {
            const auto lL = withRefl (nearestIR (26).first, 0.30f, refl), rL = withRefl (nearestIR (26).second, 0.30f, refl);
            const auto lR = withRefl (nearestIR (-26).first, 0.30f, refl), rR = withRefl (nearestIR (-26).second, 0.30f, refl);
            auto dbl = [] (const std::vector<float>& h) { return std::vector<double> (h.begin(), h.end()); };
            auto pkOf = [] (const std::vector<float>& h) { size_t p = 0; for (size_t i = 0; i < h.size(); ++i) if (std::abs (h[i]) > std::abs (h[p])) p = i; return (long) p; };
            const long sl = pkOf (lL) - pre, sr = pkOf (rR) - pre;
            PositionResult pr;
            pr.lFromL = windowIR (dbl (lL), sl, 1.0, fs, 6.0, 512);
            pr.rFromL = windowIR (dbl (rL), sl, 1.0, fs, 6.0, 512);
            pr.lFromR = windowIR (dbl (lR), sr, 1.0, fs, 6.0, 512);
            pr.rFromR = windowIR (dbl (rR), sr, 1.0, fs, 6.0, 512);
            pr.longIR = { windowIR (dbl (lL), sl, 1.0, fs, kLongWindowMs, 8192),
                          windowIR (dbl (rL), sl, 1.0, fs, kLongWindowMs, 8192),
                          windowIR (dbl (lR), sr, 1.0, fs, kLongWindowMs, 8192),
                          windowIR (dbl (rR), sr, 1.0, fs, kLongWindowMs, 8192) };
            delayIR (pr.lFromR, (double) (sr - sl)); delayIR (pr.rFromR, (double) (sr - sl));
            delayIR (pr.longIR[2], (double) (sr - sl)); delayIR (pr.longIR[3], (double) (sr - sl));
            baseAn.pos.push_back (std::move (pr));
        }
        const std::string clBasePath = "selftest_cl_base.xtch";
        writeXtch (clBasePath, baseAn, 25.9);
        RawFile baseRaw;
        const bool baseOk = readXtch (clBasePath, baseRaw);
        std::remove (clBasePath.c_str());
        check (baseOk, "폐루프 기준 측정 파일 생성");

        if (baseOk)
        {
            // Simulate operating-point hardware drift (+1.5 dB & +2 samples delay on Right speaker + stronger 3.4 ms reflection)
            closedloop::ClosedLoopSpec clSpec; clSpec.wait = 4.0;
            std::vector<float> clL, clR;
            std::string clErr;
            const bool clMade = closedloop::makeClosedLoopSequence (clSpec, fs, baseRaw, clL, clR, clErr);
            check (clMade, "폐루프 검증음 시퀀스 생성");
            if (clMade)
            {
                auto hLL = withRefl (nearestIR (26).first, 0.30f, refl);
                auto hRL = withRefl (nearestIR (26).second, 0.30f, refl);
                auto hLR = withRefl (nearestIR (-26).first, 0.36f, (int) std::lround (0.0034 * fs));
                auto hRR = withRefl (nearestIR (-26).second, 0.36f, (int) std::lround (0.0034 * fs));
                hLR.insert (hLR.begin(), 2, 0.0f); hRR.insert (hRR.begin(), 2, 0.0f);
                for (float& v : hLR) v *= 1.1885f;   // +1.5 dB right speaker drift
                for (float& v : hRR) v *= 1.1885f;

                const size_t lead = (size_t) (2.3 * fs);
                std::vector<std::vector<float>> recCL (2, std::vector<float> (clL.size() + lead + 8192, 0.0f));
                for (size_t i = 0; i < clL.size(); ++i)
                {
                    const float sL = clL[i], sR = clR[i];
                    if (sL == 0.0f && sR == 0.0f) continue;
                    for (size_t j = 0; j < hLL.size(); ++j)
                    {
                        recCL[0][lead + i + j] += sL * hLL[j];
                        recCL[1][lead + i + j] += sL * hRL[j];
                    }
                    for (size_t j = 0; j < hLR.size(); ++j)
                    {
                        recCL[0][lead + i + j] += sR * hLR[j];
                        recCL[1][lead + i + j] += sR * hRR[j];
                    }
                }
                // Apply +40 ppm recorder clock drift
                std::vector<std::vector<float>> drifted (2, std::vector<float> (recCL[0].size()));
                constexpr int lobes = 8;
                const double ratio = 1.0 + 40e-6;
                for (size_t c = 0; c < 2; ++c)
                    for (size_t i = 0; i < drifted[c].size(); ++i)
                    {
                        const double t = (double) i * ratio;
                        const long i0 = (long) std::floor (t);
                        double v = 0.0;
                        for (long k = i0 - lobes + 1; k <= i0 + lobes; ++k)
                        {
                            if (k < 0 || k >= (long) recCL[c].size()) continue;
                            const double u = t - (double) k;
                            const double w = std::abs (u) < 1e-9 ? 1.0 : lobes * std::sin (kPi * u) * std::sin (kPi * u / lobes) / (kPi * kPi * u * u);
                            v += recCL[c][(size_t) k] * w;
                        }
                        drifted[c][i] = (float) v;
                    }

                const bool autoDet = closedloop::isClosedLoopRecording (drifted, fs, clSpec);
                RawFile refined;
                const auto rep = closedloop::analyzeClosedLoopIlc (drifted, fs, clSpec, baseRaw, refined);
                bool frontsKept = refined.longFront.size() == baseRaw.longFront.size();
                for (size_t k = 0; frontsKept && k < baseRaw.longFront.size(); ++k) frontsKept = refined.longFront[k].h == baseRaw.longFront[k].h;
                std::printf ("[폐루프] 자동 판별: %s, 시계 %+.1f ppm (정답 -40), 실측 저역/중역 %+.1f / %+.1f dB -> 2차 보정 %+.1f / %+.1f dB\n",
                             autoDet ? "정확" : "실패", rep.clockPpm, rep.measLowDb, rep.measMidDb, rep.postLowDb, rep.postMidDb);
                check (autoDet && rep.ok && std::abs (std::abs (rep.clockPpm) - 40.0) < 3.5 && rep.postMidDb < rep.measMidDb - 0.8,
                       "폐루프 2단계 자동 판별·시계 동기·잔차 분리도 개선");
                check (rep.applied && refined.closedLoop.valid && frontsKept, "폐루프 2단계 보정은 따로 붙고, 잰 정면 응답은 그대로");
            }
        }
    }

    std::printf (failures ? "\n자체 검사 실패 (%d)\n" : "\n자체 검사 모두 통과\n", failures);
    return failures;
}

bool isValueOption (const std::string& s)
{
    for (const char* opt : { "--positions", "--wait", "--level", "--angle", "--window-ms",
                             "--prompts", "--out", "--in", "--wav", "--file", "--base", "--save-recording" })
        if (s == opt) return true;
    return false;
}

std::string arg (int argc, char** argv, int optStart, const char* name, const std::string& def = {})
{
    for (int i = optStart; i < argc; )
    {
        const std::string cur = argv[i];
        if (isValueOption (cur))
        {
            if (cur == name && i + 1 < argc)
            {
                const std::string val = argv[i + 1];
                // 43-11: Reject another --flag swallowed as an option value (allow negative numbers like --level -15)
                if (val.rfind ("--", 0) == 0)
                    return def;
                return val;
            }
            i += 2;
        }
        else
            ++i;
    }
    return def;
}

void printUsage()
{
    std::printf ("사용법:\n"
                 "  xtc_measure list\n"
                 "  xtc_measure play [--out <출력 장치 이름 일부>] [--positions 5] [--level -15] [--wait 20] [--voice | --prompts <안내 음성 폴더>]\n"
                 "  xtc_measure live --in <입력 장치 이름 일부> [--out ...] [--wav 녹음.wav] [--wait ...] [--voice]\n"
                 "  xtc_measure voice <폴더> [--wait 20]\n"
                 "  xtc_measure analyze <녹음.wav> [--angle 25.2] [--file ClearXTC-my-ears.xtch]   (폐루프 WAV 자동 판별 포함)\n"
                 "  xtc_measure closedloop-play [--file ClearXTC-my-ears.xtch] [--out ...] [--wait 15]\n"
                 "  xtc_measure refine <폐루프녹음.wav> [--base ClearXTC-my-ears.xtch] [--file ClearXTC-my-ears.xtch]\n"
                 "  xtc_measure apply <새 측정.xtch> <쓰던 측정.xtch> --file <결과.xtch>\n"
                 "  xtc_measure compare <새 측정.xtch> <쓰던 측정.xtch>\n"
                 "  xtc_measure selftest <sadie_hrir.xtch> [--save-recording 가짜.wav]\n");
}

int runAnalyze (const std::string& wav, const std::string& file, double angle, double windowMs, const Sequence& s, bool explicitPositions = false)
{
    std::vector<std::vector<float>> rec; double fs = 0;
    if (! readWav (wav, fs, rec)) { std::printf ("녹음 파일을 읽지 못했습니다: %s\n", wav.c_str()); return 2; }
    if (const auto coarse = recordingTooCoarse (fs); ! coarse.empty()) { std::printf ("%s\n", coarse.c_str()); return 2; }
    std::printf ("녹음: %.1f초, %zu채널, %.0f Hz\n", rec[0].size() / fs, rec.size(), fs);
    const auto a = explicitPositions ? analyze (rec, fs, s, windowMs) : analyzeAutoOpenLoop (rec, fs, windowMs);
    if (! a.error.empty()) { std::printf ("%s\n", a.error.c_str()); return 3; }
    std::printf ("\n%s", report (a).c_str());
    if (! writeXtch (file, a, angle)) { std::printf ("결과 파일을 쓰지 못했습니다: %s\n", file.c_str()); return 4; }
    std::printf ("\n내 귀 측정 파일 저장: %s (스피커 각도 %.1f도)\n", file.c_str(), angle);
    return 0;
}

// The second step (closed loop), worked out as in the panel. Writes the file only when the correction helps
int runRefine (std::vector<std::vector<float>> rec, double fs, const RawFile& base, const std::string& file,
               const closedloop::ClosedLoopSpec& spec = {})
{
    RawFile refined;
    const auto rep = closedloop::analyzeClosedLoopIlc (std::move (rec), fs, spec, base, refined);
    if (! rep.ok) { std::printf ("%s\n", rep.error.c_str()); return 3; }
    std::printf ("\n%s", rep.summaryText.c_str());
    if (! rep.applied) { std::printf ("\n파일은 쓰지 않았습니다.\n"); return 0; }
    if (! writeXtch (file, refined)) { std::printf ("결과 파일을 쓰지 못했습니다: %s\n", file.c_str()); return 4; }
    std::printf ("\n폐루프 2차 보정 파일 저장: %s\n", file.c_str());
    return 0;
}
} // namespace

int main (int, char**)
{
    SetConsoleOutputCP (CP_UTF8);
    // arguments as UTF-8 (the narrow argv would lose characters outside the ANSI code page)
    std::vector<std::string> args;
    {
        int n = 0;
        if (LPWSTR* w = CommandLineToArgvW (GetCommandLineW(), &n))
        {
            for (int i = 0; i < n; ++i) args.push_back (utf8 (w[i]));
            LocalFree (w);
        }
    }
    std::vector<char*> argvU;
    for (auto& a : args) argvU.push_back (a.data());
    const int argc = (int) argvU.size();
    char** argv = argvU.data();

    const std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "--help" || mode == "-h" || mode == "/?") { printUsage(); return 0; }
    int reqPosArgs = -1;
    if (mode == "list" || mode == "play" || mode == "live" || mode == "closedloop-play") reqPosArgs = 0;
    else if (mode == "voice" || mode == "analyze" || mode == "refine" || mode == "selftest") reqPosArgs = 1;
    else if (mode == "apply" || mode == "compare") reqPosArgs = 2;
    if (reqPosArgs < 0) { printUsage(); return 1; }
    for (int i = 2; i < std::min (argc, 2 + reqPosArgs); ++i)
    {
        const std::string cur = argv[i];
        if (cur == "--help" || cur == "-h" || cur == "/?") { printUsage(); return 0; }
        // 43-11: Reject --flags passed in positional argument slots (e.g. `xtc_measure voice --voice`)
        if (cur.rfind ("--", 0) == 0)
        {
            std::printf ("필수 인자 자리에 옵션이 들어왔습니다: %s\n", cur.c_str());
            printUsage();
            return 1;
        }
    }
    if (argc < 2 + reqPosArgs) { printUsage(); return 1; }

    const int optStart = 2 + reqPosArgs;
    bool optionsOk = true;
    for (int i = optStart; i < argc; )
    {
        const std::string cur = argv[i];
        if (cur == "--help" || cur == "-h" || cur == "/?") { printUsage(); return 0; }
        if (isValueOption (cur))
        {
            if (i + 1 >= argc || std::string (argv[i + 1]).rfind ("--", 0) == 0)
            {
                std::printf ("%s 뒤에 값을 적어 주세요.\n", cur.c_str());
                optionsOk = false;
                break;
            }
            i += 2;
        }
        else if (cur == "--voice")
            ++i;
        else
        {
            std::printf ("알 수 없는 옵션입니다: %s\n", cur.c_str());
            optionsOk = false;
            ++i;
        }
    }
    auto hasFlag = [&] (const char* f)
    {
        for (int i = optStart; i < argc; )
        {
            const std::string cur = argv[i];
            if (cur == f) return true;
            i += isValueOption (cur) ? 2 : 1;
        }
        return false;
    };
    const bool explicitPositions = hasFlag ("--positions");
    auto number = [&] (const char* name, double usual, double lo, double hi)
    {
        const std::string given = arg (argc, argv, optStart, name);
        if (given.empty()) return usual;
        char* end = nullptr;
        const double v = std::strtod (given.c_str(), &end);
        if (*end == 0 && v >= lo && v <= hi) return v;
        std::printf ("%s에는 %g부터 %g까지의 숫자를 적어 주세요: %s\n", name, lo, hi, given.c_str());
        optionsOk = false;
        return usual;
    };
    auto intNumber = [&] (const char* name, int usual, int lo, int hi)
    {
        const std::string given = arg (argc, argv, optStart, name);
        if (given.empty()) return usual;
        int v = 0;
        const auto res = std::from_chars (given.data(), given.data() + given.size(), v);
        if (res.ec == std::errc() && res.ptr == given.data() + given.size() && v >= lo && v <= hi) return v;
        std::printf ("%s에는 %d부터 %d까지의 정수를 적어 주세요: %s\n", name, lo, hi, given.c_str());
        optionsOk = false;
        return usual;
    };
    const int    reqPos   = intNumber ("--positions", 8, 1, 20);
    const double reqWait  = number ("--wait", 0, 0, 120);
    const double levelDb  = number ("--level", -15, -40, -3);
    const double angle    = number ("--angle", 25.9, 8, 55);
    const double windowMs = number ("--window-ms", 6, 2, 20);
    if (! optionsOk) return 1;
    const bool tracking = reqPos >= 7 && reqPos <= 9;
    Sequence s = tracking     ? Sequence::makeTracking7 (reqWait, reqPos)
               : reqPos == 2 ? Sequence::makeQuickFront2 (reqWait)
               : Sequence {};
    if (! tracking && reqPos != 2) { s.positions = reqPos; s.wait = reqWait; }
    s.levelDb = levelDb;
    const double voiceWaitSec = (mode == "closedloop-play") ? (s.wait >= 1.0 ? s.wait : 3.0) : s.wait;
    Prompts prompts;
    std::string promptDir = arg (argc, argv, optStart, "--prompts");
    std::string tempVoiceDir;
    struct TempDirGuard
    {
        std::string& dir;
        ~TempDirGuard()
        {
            if (! dir.empty())
            {
                std::error_code ec;
                std::filesystem::remove_all (pathOf (dir), ec);
            }
        }
    } tempVoiceGuard { tempVoiceDir };
    if (promptDir.empty() && hasFlag ("--voice") && (mode == "play" || mode == "live" || mode == "closedloop-play"))
    {
        wchar_t tmp[MAX_PATH + 1] = {};
        GetTempPathW ((DWORD) std::size (tmp), tmp);
        tempVoiceDir = utf8 (tmp) + "clearxtc_voice_" + std::to_string (GetCurrentProcessId());
        std::error_code ec;
        std::filesystem::remove_all (pathOf (tempVoiceDir), ec);
        promptDir = tempVoiceDir;
        std::string err;
        if (makeVoicePrompts (promptDir, voiceWaitSec, s.positions, err, s.protocol) == 0) std::printf ("%s\n", err.c_str());
    }
    if (! promptDir.empty())
        std::printf ("목소리 안내 %d개를 읽었습니다.\n", loadPrompts (promptDir, s.positions, prompts));

    const std::string earsFile = arg (argc, argv, optStart, "--file", "ClearXTC-my-ears.xtch");
    auto progress = [last = -1] (double t) mutable { const int sec = (int) t; if (sec != last && sec % 5 == 0) { std::printf ("  %d초...\n", sec); last = sec; } };
    if (mode == "list")
    {
        for (bool capture : { false, true })
        {
            std::printf (capture ? "\n입력 장치 (--in):\n" : "\n출력 장치 (--out):\n");
            for (const auto& d : listDevices (capture)) std::printf ("  %s   %s\n", d.name.c_str(), d.id.c_str());
        }
        return 0;
    }
    if (mode == "voice")
    {
        std::string err;
        const int n = makeVoicePrompts (argv[2], s.wait, s.positions, err, s.protocol);
        std::printf (n > 0 ? "목소리 안내 %d개를 만들었습니다: %s\n" : "%d개: %s\n", n, n > 0 ? argv[2] : err.c_str());
        return n > 0 ? 0 : 2;
    }
    if (mode == "play")
    {
        std::printf ("재생: %.0f초 (시작 전 대기 %.0f초 포함), 측정 위치 %d곳\n", s.length(), s.wait, s.positions);
        std::string err;
        if (playAndRecord (arg (argc, argv, optStart, "--out"), {}, s, &prompts, nullptr, nullptr, err, progress)) return 0;
        std::printf ("%s\n", err.c_str());
        return 2;
    }
    if (mode == "live")
    {
        std::printf ("재생과 녹음: %.0f초 (시작 전 대기 %.0f초 포함), 측정 위치 %d곳\n", s.length(), s.wait, s.positions);
        std::vector<std::vector<float>> rec; double fs = 0;
        std::string err;
        if (! playAndRecord (arg (argc, argv, optStart, "--out"), arg (argc, argv, optStart, "--in"), s, &prompts, &rec, &fs, err, progress))
        { std::printf ("%s\n", err.c_str()); return 2; }
        const std::string wav = arg (argc, argv, optStart, "--wav", "xtc_measure_recording.wav");
        if (rec.empty() || rec[0].empty()) { std::printf ("녹음된 소리가 없습니다.\n"); return 2; }
        if (! writeWav (wav, fs, rec)) { std::printf ("녹음을 저장하지 못했습니다: %s\n", wav.c_str()); return 4; }
        std::printf ("녹음 저장: %s\n", wav.c_str());
        return runAnalyze (wav, earsFile, angle, windowMs, s, true);
    }
    if (mode == "analyze")
    {
        std::vector<std::vector<float>> rec; double fs = 0;
        if (readWav (argv[2], fs, rec) && recordingTooCoarse (fs).empty())
        {
            // 43-11: Never use a not-yet-created --file output path as --base (would break closed-loop auto-detection)
            std::string baseP = arg (argc, argv, optStart, "--base");
            if (baseP.empty())
            {
                std::error_code ec;
                baseP = std::filesystem::is_regular_file (pathOf (earsFile), ec) && ! ec
                      ? earsFile : std::string ("ClearXTC-my-ears.xtch");
            }
            RawFile baseR;
            if (readXtch (baseP, baseR))
            {
                const auto inlineSp = closedloop::ClosedLoopSpec::makeInlineUsb();
                if (closedloop::isClosedLoopRecording (rec, fs))
                    return runRefine (std::move (rec), fs, baseR, arg (argc, argv, optStart, "--file", baseP), {});
                if (closedloop::isClosedLoopRecording (rec, fs, inlineSp))
                    return runRefine (std::move (rec), fs, baseR, arg (argc, argv, optStart, "--file", baseP), inlineSp);
            }
        }
        return runAnalyze (argv[2], earsFile, angle, windowMs, s, explicitPositions);
    }
    if (mode == "refine")
    {
        std::vector<std::vector<float>> rec; double fs = 0;
        if (! readWav (argv[2], fs, rec)) { std::printf ("녹음 파일을 읽지 못했습니다: %s\n", argv[2]); return 2; }
        if (const auto coarse = recordingTooCoarse (fs); ! coarse.empty()) { std::printf ("%s\n", coarse.c_str()); return 2; }
        const std::string baseP = arg (argc, argv, optStart, "--base", "ClearXTC-my-ears.xtch");
        RawFile baseR;
        if (! readXtch (baseP, baseR)) { std::printf ("기존 내 귀 측정 파일을 읽지 못했습니다: %s\n", baseP.c_str()); return 2; }
        const auto inlineSp = closedloop::ClosedLoopSpec::makeInlineUsb();
        const bool isInline = ! closedloop::isClosedLoopRecording (rec, fs) && closedloop::isClosedLoopRecording (rec, fs, inlineSp);
        return runRefine (std::move (rec), fs, baseR, arg (argc, argv, optStart, "--file", baseP), isInline ? inlineSp : closedloop::ClosedLoopSpec {});
    }
    if (mode == "closedloop-play")
    {
        const std::string baseP = arg (argc, argv, optStart, "--file", "ClearXTC-my-ears.xtch");
        RawFile baseR;
        if (! readXtch (baseP, baseR)) { std::printf ("기존 내 귀 측정 파일을 읽지 못했습니다: %s\n", baseP.c_str()); return 2; }
        closedloop::ClosedLoopSpec cs; cs.wait = s.wait >= 1.0 ? s.wait : (s.wait > 0.0 ? 3.0 : 15.0); cs.levelDb = s.levelDb;
        std::string err;
        const bool ok = playCustomAndRecord (arg (argc, argv, optStart, "--out"), {},
            [&] (double fsOut, int, std::vector<std::vector<float>>& bufs, std::string& eOut)
            {
                bufs.resize (2);
                return closedloop::makeClosedLoopSequence (cs, fsOut, baseR, bufs[0], bufs[1], eOut, &prompts);
            }, nullptr, nullptr, err, progress);
        if (! ok) { std::printf ("%s\n", err.c_str()); return 2; }
        return 0;
    }
    if (mode == "apply")
    {
        const std::string out = arg (argc, argv, optStart, "--file");
        if (out.empty()) { std::printf ("--file <결과.xtch>가 필요합니다.\n"); return 1; }
        const auto r = adoptMeasurement (argv[2], argv[3], out);
        if (! r.ok) { std::printf ("저장하지 못했습니다.\n"); return 4; }
        if (r.keptPoses || r.leftOut())
            std::printf ("움직였을 때의 필터: %s (배치가 닮은 정도 %.3f, 좌우 도달 차이 %+.0f us)\n",
                         r.keptPoses ? "쓰던 것을 이어 씀" : r.otherSetup ? "배치가 달라 뺌" : r.otherMic ? "마이크 보정이 달라 뺌" : "녹음 방식이 달라 뺌",
                         r.match.similarity, r.match.speakerLagUs);
        else
            std::printf ("새 측정 그대로\n");
        return 0;
    }
    if (mode == "compare")
    {
        const auto r = compareFrontFilters (argv[2], argv[3]);
        if (! r.ok) { std::printf ("견줄 수 없습니다. 정면을 두 번 잰 파일이 필요합니다.\n"); return 4; }
        std::printf ("반대쪽 귀에 남는 소리(250-1000 Hz): 쓰던 필터 %.1f dB, 새 필터 %.1f dB\n", r.before, r.now);
        return 0;
    }
    if (mode == "selftest") return selftest (argv[2], arg (argc, argv, optStart, "--save-recording"));

    printUsage();
    return 1;
}
