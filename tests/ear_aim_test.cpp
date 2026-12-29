// Checks the ear-aimed webcam zero (Source/EarAim.h) without sound, camera or JUCE.
//   ear_aim_test                              arithmetic, signs, simulated listeners
//   ear_aim_test ears.xtch rec.wav [rec.wav]  the whole procedure in measured rooms: filter from one sitting,
//                                             listener in another one (whole 150 ms response), noisy answers, drifting head
#include "EarAim.h"
#include "Measure.h"

#include <cstdio>
#include <fstream>
#include <iterator>
#include <random>

using namespace xtc;
using namespace xtc::aim;

namespace
{
int failures = 0;
void check (bool ok, const char* what) { if (! ok) { std::printf ("  FAIL: %s\n", what); ++failures; } }

cd lineAt (const std::vector<float>& x, int hz)   // one-second loop: amplitude of a whole-Hz line
{
    cd s = 0.0, z = 1.0; const cd r = std::polar (1.0, -2.0 * kPi * hz / (double) x.size());
    for (float v : x) { s += (double) v * z; z *= r; }
    return 2.0 * s / (double) x.size();
}

struct Session { double offset = 0.0, sd = 0.0; int answers = 0; bool usable = false; };

// Runs the panel's procedure. wobble(delayUs) = rms wobble depth; the head wanders, the webcam reads it with an error.
template <typename Wobble> Session listen (Wobble&& wobble, double truthShiftPerCm, double answerSdDb, double lapse, uint32_t seed)
{
    std::mt19937 rng (seed);
    std::normal_distribution<double> nd; std::uniform_real_distribution<double> ud;
    OffsetEstimator e;
    double headCm = 0.0;
    while (! e.finished())
    {
        const double heardFrom = delayUsAt (headCm);
        const double feed = e.next() + heardFrom + nd (rng) * 2.0;      // the trial is fixed a moment earlier
        headCm = std::clamp (headCm + 0.25 * nd (rng), -1.5, 1.5);
        const double head = headCm * truthShiftPerCm;                   // what the ears really get
        const double seen = delayUsAt (headCm + 0.1 * nd (rng));        // what the webcam says
        const double d = 20.0 * std::log10 (wobble (feed - kProbeUs - head) / wobble (feed + kProbeUs - head)) + answerSdDb * nd (rng);
        auto a = std::abs (d) < 1.0 ? OffsetEstimator::same : d > 0.0 ? OffsetEstimator::earlyMore : OffsetEstimator::lateMore;
        if (ud (rng) < lapse) a = (OffsetEstimator::Answer) ((int) (ud (rng) * 3.0) - 1);
        e.add (feed - seen, a);
    }
    return { e.mean(), e.sd(), e.answers(), e.usable() };
}

struct Tally { double e2 = 0.0, worst = 0.0, answers = 0.0; int kept = 0, runs = 0; };
void book (Tally& t, const Session& s, double truth)
{
    ++t.runs; t.answers += s.answers;
    if (! s.usable) return;
    ++t.kept; t.e2 += (s.offset - truth) * (s.offset - truth); t.worst = std::max (t.worst, std::abs (s.offset - truth));
}
double rms (const Tally& t) { return std::sqrt (t.e2 / std::max (1, t.kept)); }

void arithmetic()
{
    // sign and size: 1 cm to the right -> the engine delays the right feed by about 25 us
    check (delayUsAt (1.0) > 24.0 && delayUsAt (1.0) < 27.0 && std::abs (lateralCmFor (delayUsAt (3.3)) - 3.3) < 1e-6, "1 cm right = about 25 us, and back");

    // zero: with the new zero the very same picture is reported offsetUs away, for either camera direction and any scale
    double worst = 0.0;
    for (bool mirror : { false, true })
        for (float scale : { 0.8f, 1.0f, 1.3f })
            for (float dist : { 60.0f, 90.0f, 150.0f })
                for (double want : { -90.0, -20.0, 0.0, 55.0, 110.0 })
                {
                    const HeadReading ref { 0.53, 0.44, 0.17, 3.0 };
                    const auto z = zeroFor (ref, want, mirror, dist, scale);
                    float x, dz, yaw;
                    xtc::ht::computeMetricPose ((float) ref.cx, (float) ref.width, (float) ref.yaw, z, mirror, dist, scale, x, dz, yaw);
                    worst = std::max ({ worst, std::abs (delayUsAt (x, dz) - want), (double) std::abs (dz), (double) std::abs (yaw) });
                }
    std::printf ("[zero] largest error of the reported delay %.3f us\n", worst);
    check (worst < 0.2, "webcam zero reproduces the offset the ears found");

    // probe: the loop carries exactly the intended lines, at the intended level, with the right feed delayed
    std::vector<float> h ((size_t) 1024, 0.0f), g = h;
    h[384] = 0.6f; h[390] = -0.2f; g[384] = 0.5f; g[389] = 0.15f;
    const auto p = makeProbe (h, g, 384, 48000.0, {}, 0.0);
    check (p.valid() && p.hz.size() == 101, "probe has its lines");
    for (int fs : { 44100, 48000, 96000 })
    {
        std::vector<float> l, r;
        render (p, 73.0, fs, l, r);
        double err = 0.0, peak = 0.0, e = 0.0, sum = 0.0;
        for (size_t i = 0; i < p.hz.size(); i += 9)
            for (int t = 0; t < 2; ++t)
            {
                const int f = p.hz[i] + t * Probe::kBeatHz;
                const cd wl = t ? p.b[0][i] : p.a[0][i], wr = (t ? p.b[1][i] : p.a[1][i]) * std::polar (1.0, -2.0 * kPi * f * 73e-6);
                err = std::max ({ err, std::abs (lineAt (l, f) - wl), std::abs (lineAt (r, f) - wr) }); sum = std::max (sum, std::abs (wl));
            }
        for (const auto* c : { &l, &r }) { double q = 0.0; for (float v : *c) { peak = std::max (peak, (double) std::abs (v)); q += (double) v * v; } e = std::max (e, q / fs); }
        std::printf ("[probe] %d Hz: line error %.5f of %.5f, level %.1f dBFS rms, peak %.2f\n", fs, err, sum, 10.0 * std::log10 (e), peak);
        check (err < 2e-3 * sum, "rendered lines and right-feed delay are exact");
        check (std::abs (10.0 * std::log10 (e) - Probe::kLevelDb) < 0.1 && peak < 0.5, "probe level as intended, far from clipping");
    }
}

void listeners()
{
    // An ideal wobble curve: deeper the further the feed delay is from what the head needs
    auto curve = [] (double off) { return [off] (double d) { const double x = (d - off) / 95.0; return 0.12 + 0.75 * (1.0 - std::exp (-x * x)); }; };
    Tally sharp, dull, guess;
    for (int k = 0; k < 200; ++k)
    {
        const double off = -100.0 + k;
        book (sharp, listen (curve (off), delayUsAt (1.0), 1.5, 0.03, 100 + k), off);
        book (dull,  listen (curve (off), delayUsAt (1.0), 4.0, 0.10, 900 + k), off);
        book (guess, listen ([] (double) { return 0.4; }, delayUsAt (1.0), 5.0, 0.3, 5000 + k), 0.0);
    }
    for (auto [n, t] : { std::pair { "sure", sharp }, { "unsure", dull }, { "guessing", guess } })
        std::printf ("[listener] %-8s result in %3d of %d, error rms %4.1f max %5.1f us (%.1f / %.1f mm), %.1f answers\n",
                     n, t.kept, t.runs, rms (t), t.worst, 10.0 * lateralCmFor (rms (t)), 10.0 * lateralCmFor (t.worst), t.answers / t.runs);
    check (sharp.kept > 190 && rms (sharp) < 10.0 && sharp.worst < 35.0, "a sure listener finds the offset");
    check (rms (dull) < 16.0, "an unsure listener is not led astray");
    check (guess.kept < guess.runs / 5, "guessing is refused instead of moving the zero");
}

// The real output of a whole run, heard by simulated ears in a simple room: head `offCm` to the right of the filter's
// spot, drifting, seen by a webcam (mirrored or not). Returns the offset the finished zero reports for the head.
double wholeRun (double offCm, bool mirror, uint32_t seed, int& answers)
{
    // room: the far speaker arrives 12 samples later at 0.6; the ideal side filter for it is (1 + G) / (1 - G)
    const int fs = 48000, cross = 12;
    std::vector<float> h ((size_t) 1024, 0.0f);
    h[384] = 1.0f; for (int k = 1; k <= 5; ++k) h[(size_t) (384 + cross * k)] = 2.0f * (float) std::pow (0.6, k);
    const auto p = makeProbe (h, h, 384, fs, {}, 0.0);
    const float dist = 80.0f, scale = 1.1f;
    const double cmPerWidth = (mirror ? 1.0 : -1.0) * xtc::ht::kDefaultTanHalfHfov2 * dist * scale;
    std::mt19937 rng (seed); std::normal_distribution<double> nd;
    const HeadReading start { 0.47, 0.5, 0.2, 2.0 };
    Run run (p, start, mirror, dist, scale, seed);
    std::vector<float> L (960), R (960), heard[2][2];
    double drift = 0.0; bool more = true;
    for (int block = 0; more && block < 20000; ++block)
    {
        drift = std::clamp (drift + 0.02 * nd (rng), -1.5, 1.5);
        HeadReading r = start; r.cx += (drift + 0.05 * nd (rng)) / cmPerWidth;
        const int n = 480 + (int) (rng() % 480u), was = run.playing();
        more = run.fill (L.data(), R.data(), n, fs, &r);
        for (int i = 0; i < n; ++i) if (std::abs (L[(size_t) i]) > 0.99f) { check (false, "no clipping"); return 1e9; }
        if (was >= 0 && was == run.playing())
            for (int s = 0; s < 2; ++s) heard[was][s].insert (heard[was][s].end(), (s ? R : L).begin(), (s ? R : L).begin() + n);
        const size_t from = 4800, len = (size_t) fs;              // one second: whole cycles of every line
        if (! run.canAnswer() || heard[0][0].size() < from + len || heard[1][0].size() < from + len) continue;
        double wob[2] = {};
        const double lead = delayUsAt (offCm + drift) * 1e-6;     // the right speaker is this much nearer
        for (int k = 0; k < 2; ++k)
        {
            double beat = 0.0, e = 0.0;
            for (size_t i = 0; i < p.hz.size(); i += 5)
            {
                cd ears[2][2];                                    // [twin][ear]
                for (int t = 0; t < 2; ++t)
                {
                    const int f = p.hz[i] + t * Probe::kBeatHz;
                    cd x[2];
                    for (int s = 0; s < 2; ++s)
                    {
                        cd z = 1.0; const cd q = std::polar (1.0, -2.0 * kPi * f / fs);
                        for (size_t m = from; m < from + len; ++m) { x[s] += (double) heard[k][s][m] * z; z *= q; }
                    }
                    const cd g = 0.6 * std::polar (1.0, -2.0 * kPi * f * cross / (double) fs);
                    x[1] *= std::polar (1.0, 2.0 * kPi * f * lead);
                    ears[t][0] = x[0] + g * x[1];
                    ears[t][1] = g * x[0] + x[1];
                }
                for (int ear = 0; ear < 2; ++ear)
                {
                    beat += std::norm (std::conj (ears[0][ear]) * ears[1][ear]);
                    e += std::pow (std::norm (ears[0][ear]) + std::norm (ears[1][ear]), 2.0);
                }
            }
            wob[k] = beat / e;
        }
        const double d = 10.0 * std::log10 (wob[0] / wob[1]) + 1.5 * nd (rng);
        check (run.answer (std::abs (d) < 1.0 ? Run::alike : d > 0.0 ? Run::firstMore : Run::secondMore), "answer accepted once");
        check (! run.answer (Run::alike), "no second answer to the same pair");
        for (auto& k : heard) for (auto& s : k) s.clear();
    }
    answers = run.answers();
    if (more || ! run.estimate().usable()) return 1e9;
    float x, z, yaw;
    xtc::ht::computeMetricPose ((float) start.cx, (float) start.width, (float) start.yaw, run.zero(), mirror, dist, scale, x, z, yaw);
    return x;
}

void wholeRuns()
{
    for (bool mirror : { false, true })
        for (double off : { -3.0, -1.0, 0.0, 2.0, 3.5 })
        {
            int answers = 0;
            const double got = wholeRun (off, mirror, (uint32_t) (1000 + 10 * off + mirror), answers);
            std::printf ("[run] head %+.1f cm, camera %-8s -> webcam zero reports %+.2f cm (%d answers)\n", off, mirror ? "mirrored" : "normal", got, answers);
            check (std::abs (got - off) < 0.6, "the finished zero puts the head where it really is, on the right side");
        }
}

// critical-band wobble (rms over bands and ears) of the probe at the ears of one measured seat
struct Seat
{
    std::vector<std::array<std::vector<cd>, 4>> a, b;   // [front take][path][line]
    const Probe* p = nullptr;
    double wobble (double us) const
    {
        double e = 0.0; int n = 0;
        for (size_t t = 0; t < a.size(); ++t)
            for (size_t ear = 0; ear < 2; ++ear)
            {
                std::vector<cd> x (p->hz.size()), y (p->hz.size());
                for (size_t i = 0; i < x.size(); ++i)
                {
                    const double f = p->hz[i], g = f + Probe::kBeatHz;
                    x[i] = p->a[0][i] * a[t][ear][i] + p->a[1][i] * std::polar (1.0, -2e-6 * kPi * f * us) * a[t][2 + ear][i];
                    y[i] = p->b[0][i] * b[t][ear][i] + p->b[1][i] * std::polar (1.0, -2e-6 * kPi * g * us) * b[t][2 + ear][i];
                }
                for (double c = Probe::kLoHz; c <= Probe::kHiHz;)
                {
                    const double bw = 24.7 * (4.37 * c / 1000.0 + 1.0); cd s = 0.0; double q = 1e-30;
                    for (size_t i = 0; i < x.size(); ++i)
                    {
                        const double w = std::exp (-kPi * std::pow ((p->hz[i] - c) / bw, 2.0));
                        s += w * std::conj (x[i]) * y[i]; q += w * (std::norm (x[i]) + std::norm (y[i]));
                    }
                    e += std::norm (2.0 * s / q); ++n; c += 0.5 * bw;
                }
            }
        return std::sqrt (e / n);
    }
};

cd tone (const std::vector<float>& h, double f, double fs, size_t upTo)
{
    cd s = 0.0, z = 1.0; const cd r = std::polar (1.0, -2.0 * kPi * f / fs);
    for (size_t i = 0; i < std::min (upTo, h.size()); ++i) { s += (double) h[i] * z; z *= r; }
    return s;
}

int rooms (const std::vector<std::string>& argv)
{
    std::ifstream in (std::filesystem::u8path (argv[0]), std::ios::binary);
    const std::vector<char> bytes ((std::istreambuf_iterator<char> (in)), {});
    MeasuredSet set;
    if (! loadMeasuredSet (bytes.data(), bytes.size(), set, true) || set.empty()) { std::printf ("cannot read %s\n", argv[0].c_str()); return 1; }
    Params par; par.sampleRate = 48000.0; par.measured = &set; par.headModel = kMeasuredOriginalIndex; par.finePerEar = true;
    par.maxBoostDb = 6.0; par.minGainDb = -6.0; par.bassEnvelopeDb = 12.0; par.enableTrackedHiBand = true;
    const auto res = design (par);
    const std::vector<float>* hL = &res.hd, * hR = res.hdR.empty() ? &res.hd : &res.hdR;
    for (const auto& q : res.poseBank) if (q.kind == 6u) { hL = &q.hd; hR = &q.hdR; }
    const auto probe = makeProbe (*hL, *hR, res.latency, 48000.0, set.front, set.gridFs);
    if (! probe.valid()) { std::printf ("no probe\n"); return 1; }

    for (size_t i = 1; i < argv.size(); ++i)
    {
        std::vector<std::vector<float>> ch; double fs = 48000.0;
        if (! meas::readWav (argv[i], fs, ch)) { std::printf ("cannot read %s\n", argv[i].c_str()); return 1; }
        const auto rec = meas::analyzeAutoOpenLoop (ch, fs, 6.0);
        if (! rec.error.empty()) { std::printf ("%s\n", rec.error.c_str()); return 1; }
        Seat seat; seat.p = &probe;
        std::vector<std::array<std::vector<float>, 4>> direct;
        for (size_t k : { (size_t) 0, (size_t) 4 })
        {
            const auto& q = rec.pos[k];
            std::array<std::vector<cd>, 4> a, b;
            for (size_t path = 0; path < 4; ++path)
                for (int f : probe.hz)
                {
                    a[path].push_back (tone (q.longIR[path], f, fs, 1u << 20));
                    b[path].push_back (tone (q.longIR[path], f + Probe::kBeatHz, fs, 1u << 20));
                }
            seat.a.push_back (a); seat.b.push_back (b);
            direct.push_back ({ q.lFromL, q.rFromL, q.lFromR, q.rFromR });
        }
        // crosstalk of the direct sound with the engine's filter, 1 - 3.5 kHz: what ARRIVES at the ears up to 1.5 ms after
        // the peak. The side sound is therefore cut after the filter, not before it: the filter's later taps cancel later
        // reflections, and counted against a room without those reflections they would look like leakage.
        std::vector<double> hz;
        for (double f = 1000.0; f <= 3500.0; f += 25.0) hz.push_back (f);
        size_t peak = 0; for (size_t n = 0; n < direct[0][0].size(); ++n) if (std::abs (direct[0][0][n]) > std::abs (direct[0][0][peak])) peak = n;
        const size_t end = peak + (size_t) (0.0015 * fs);
        std::vector<std::array<std::vector<cd>, 4>> P, Q;   // the centre and the filtered side sound of each path
        for (const auto& d : direct)
        {
            std::array<std::vector<cd>, 4> x, y;
            for (size_t path = 0; path < 4; ++path)
            {
                const auto& h = path < 2 ? *hL : *hR;
                std::vector<float> side ((size_t) res.latency + end, 0.0f);
                for (size_t n = 0; n < std::min (h.size(), side.size()); ++n)
                    for (size_t m = 0; m < std::min (d[path].size(), side.size() - n); ++m) side[n + m] += h[n] * d[path][m];
                for (double f : hz)
                {
                    x[path].push_back (tone (d[path], f, fs, end));
                    y[path].push_back (tone (side, f, fs, side.size()) * std::polar (1.0, 2.0 * kPi * f * res.latency / fs));
                }
            }
            P.push_back (x); Q.push_back (y);
        }
        auto crosstalk = [&] (double us)
        {
            double all = 0.0;
            for (auto [lo, hi] : { std::pair { 1000.0, 1600.0 }, { 1600.0, 2500.0 }, { 2500.0, 3500.0 } })
            {
                double leak = 0.0, want = 0.0;
                for (size_t q = 0; q < P.size(); ++q)
                    for (size_t ear = 0; ear < 2; ++ear)
                        for (size_t k = 0; k < hz.size(); ++k)
                        {
                            if (hz[k] < lo || hz[k] >= hi) continue;
                            const cd late = std::polar (1.0, -2e-6 * kPi * hz[k] * us), g = P[q][ear][k] + P[q][2 + ear][k] * late;
                            const cd s = (ear == 0 ? 1.0 : -1.0) * (Q[q][ear][k] - Q[q][2 + ear][k] * late);
                            leak += std::norm (g - s); want += std::norm (g + s);
                        }
                all += 10.0 * std::log10 (leak / want) / 3.0;
            }
            return all;
        };
        double best = 0.0, low = 1e9;
        for (double us = -160.0; us <= 160.0; us += 2.0) if (const double x = crosstalk (us); x < low) { low = x; best = us; }

        std::vector<double> grid;   // the wobble curve, read off between 4 us steps
        for (double us = -480.0; us <= 480.0; us += 4.0) grid.push_back (seat.wobble (us));
        auto w = [&] (double us) { const double x = std::clamp ((us + 480.0) / 4.0, 0.0, (double) grid.size() - 1.001); const size_t k = (size_t) x; return grid[k] + (x - k) * (grid[k + 1] - grid[k]); };
        Tally t; double after = 0.0, mean = 0.0;
        for (uint32_t k = 0; k < 60; ++k)
        {
            const auto s = listen (w, delayUsAt (1.0), 2.0, 0.05, 77 + k);
            book (t, s, best);
            if (s.usable) { after += crosstalk (s.offset); mean += s.offset; }
        }
        const std::string name = std::filesystem::u8path (argv[i]).parent_path().filename().u8string();
        std::printf ("[room] %s best %+4.0f found %+4.0f us | result %2d/%d error rms %4.1f us = %.1f mm | %.1f answers | direct crosstalk: as sat %.1f, aimed %.1f, ideal %.1f dB\n",
                     name.c_str(), best, mean / std::max (1, t.kept), t.kept, t.runs, rms (t), 10.0 * lateralCmFor (rms (t)), t.answers / t.runs, crosstalk (0.0), after / std::max (1, t.kept), low);
    }
    return 0;
}
} // namespace

int wmain (int argc, wchar_t** argv)
{
    std::vector<std::string> files;
    for (int i = 1; i < argc; ++i) files.push_back (xtc::ht::toUtf8 (argv[i]));
    if (files.size() >= 2) return rooms (files);
    arithmetic();
    listeners();
    wholeRuns();
    // Audit: zeroFor() under radial barrel distortion (k1 = -0.15) must distort (cx, cy, faceW) jointly so
    // sitting at ref reports exact target offsetX with 0.00 cm fake depth (z) and 0.00 cm fake height (y)!
    {
        const float lensT = 2.0f * std::tan (45.0f * (float) (kPi / 180.0)), lensK1 = -0.15f, asp = 9.0f / 16.0f;
        const HeadReading ref { 0.62, 0.36, 0.14, 0.0 };
        const float dist = xtc::ht::calibratedDistanceCm ((float) ref.cx, (float) ref.cy, (float) ref.width, lensT, lensK1, asp);
        const double wantUs = delayUsAt (4.0);
        const auto zCfg = zeroFor (ref, wantUs, false, dist, 1.0f, kHalfAngleDeg, kSpeakerDistCm, lensT, lensK1, asp);
        float rx = 0.0f, rz = 0.0f, ryaw = 0.0f;
        xtc::ht::computeMetricPose ((float) ref.cx, (float) ref.width, 0.0f, zCfg, false, dist, 1.0f, rx, rz, ryaw, (float) ref.cy, asp);
        std::printf ("[barrelZeroFor] wantX=+4.00cm -> gotX=%+.3fcm gotZ=%+.4fcm (want 0.0000)\n", rx, rz);
        check (std::abs (rx - 4.0f) < 0.05f && std::abs (rz) < 0.02f, "zeroFor barrel distortion round-trip yields zero fake depth");
    }
    std::printf (failures == 0 ? "ALL PASS\n" : "%d FAILED\n", failures);
    return failures;
}
