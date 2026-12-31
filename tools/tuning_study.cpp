// Tuning study: how much cancellation does each design constraint cost, and what does relaxing it
// cost in timbre? Scores the custom (your-head-size) model on listeners the design has NOT seen:
//   * SADIE II humans, leave-one-out (design without the listener), scaled to your head size
//   * RIEC humans (optional), design from all of SADIE II, radii re-estimated from the 90-degree
//     interaural phase delay (RIEC is not plausible below ~300 Hz, so its low band starts at 500 Hz)
// Metrics per listener (power average over 1/12-octave bins, NO bins skipped):
//   low  = crosstalk 250 Hz (RIEC: 500 Hz) - 1 kHz,  mid = 1 - 3.5 kHz,  high = 3.5 - 8 kHz
//   colour = worst |side/centre| at the ear, 200 Hz - 8 kHz (0 dB = no timbre change)
//   head_turn = mid-band crosstalk with the listener's true angle 3 deg off (head turned / mis-set)
//   tuning_study <sadie.xtch> [riec.xtch] [circumference cm] [half-angle deg]
#include "XtcDesign.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iterator>
#include <string>

using namespace xtc;

static cd firResponse (const std::vector<float>& h, double w, int delay)
{
    cd acc = 0;
    for (size_t n = 0; n < h.size(); ++n) acc += double (h[n]) * std::polar (1.0, -w * double (n));
    return acc * std::polar (1.0, w * double (delay));
}

static bool loadSet (const char* path, MeasuredSet& m)
{
    std::ifstream f (path, std::ios::binary);
    std::vector<char> blob ((std::istreambuf_iterator<char> (f)), std::istreambuf_iterator<char>());
    return ! blob.empty() && loadMeasuredSet (blob.data(), blob.size(), m);
}

struct Metrics { double low, mid, high, colour, turn; };

// Precomputed H_d on a fixed 1/12-octave grid (the FIR DFT is the expensive part)
struct Grid { std::vector<double> f; std::vector<cd> hd; };
static Grid makeGrid (const Result& r, double fs)
{
    Grid g;
    for (double f = 200.0; f <= 8000.0 * 1.0001; f *= std::pow (2.0, 1.0 / 12.0))
    {
        g.f.push_back (f);
        g.hd.push_back (firResponse (r.hd, 2 * kPi * f / fs, r.latency));
    }
    return g;
}

static Result truncated (Result r, int taps)
{
    if (taps <= 0 || taps >= (int) r.hd.size()) return r;
    r.hd.resize ((size_t) taps);
    const int fade = taps / 4;
    for (int i = taps - fade; i < taps; ++i) r.hd[(size_t) i] *= (float) std::pow (std::cos (0.5 * kPi * (i - (taps - fade)) / fade), 2.0);
    return r;
}

static Metrics score (const Grid& g, const MeasuredSet& m, const MeasuredSubject& s, double freqScale, double angle, double lowStart)
{
    auto band = [&] (double lo, double hi, double angOff)
    {
        double acc = 0; int n = 0;
        for (size_t i = 0; i < g.f.size(); ++i)
        {
            if (g.f[i] < lo || g.f[i] > hi) continue;
            const cd G = m.G (s, g.f[i], angle + angOff, freqScale);
            const cd rs = 1.0 + G, rd = (1.0 - G) * g.hd[i];
            acc += std::norm (rs - rd) / std::norm (rs + rd); ++n;
        }
        return 10.0 * std::log10 (acc / std::max (n, 1));
    };
    double colour = 0;
    for (size_t i = 0; i < g.f.size(); ++i)
    {
        const cd G = m.G (s, g.f[i], angle, freqScale);
        colour = std::max (colour, std::abs (db (std::abs ((1.0 - G) * g.hd[i]) / std::abs (1.0 + G))));
    }
    const double turn = 0.5 * (band (1000, 3500, 3.0) + band (1000, 3500, -3.0));
    return { band (lowStart, 1000, 0), band (1000, 3500, 0), band (3500, 8000, 0), colour, turn };
}

int main (int argc, char** argv)
{
    MeasuredSet sadie, riec;
    if (! loadSet (argc > 1 ? argv[1] : "data/sadie_hrir.xtch", sadie)) { std::printf ("no SADIE data\n"); return 1; }
    const bool haveRiec = argc > 2 && std::string (argv[2]) != "-" && loadSet (argv[2], riec);
    const double circ = argc > 3 ? std::atof (argv[3]) : 66.0, angle = argc > 4 ? std::atof (argv[4]) : 27.4;
    const double rUser = radiusFromCircumferenceM (circ);

    // --angle: cost of a wrong speaker-angle setting (or sitting off-axis / head turned), current
    // default blend, SADIE II humans at their own size, leave-one-out; median of the band average.
    if (argc > 5 && std::string (argv[5]) == "--angle")
    {
        for (int model : { 0, kLargeHeadIndex })
        {
            std::printf ("\n%s, set to %.1f deg, listeners scaled to %.0f cm; true angle differs by:\n",
                         model == 0 ? "default blend" : "very large head model", angle, circ);
            std::printf ("%10s %12s %12s %12s\n", "error", "250-1k", "1-3.5k", "3.5-8k");
            std::vector<Grid> grids;
            std::vector<const MeasuredSubject*> who;
            for (size_t k = 0; k < sadie.subjects.size(); ++k)
            {
                if (sadie.subjects[k].dummyHead) continue;
                MeasuredSet loo = sadie; loo.subjects.erase (loo.subjects.begin() + (long) k);
                Params p; p.halfAngleDeg = angle; p.measured = &loo; p.headModel = model; p.userRadiusM = rUser;
                grids.push_back (makeGrid (design (p), p.sampleRate));
                who.push_back (&sadie.subjects[k]);
            }
            for (double err : { 0.0, -3.0, 3.0, -6.0, 6.0, -9.0, 9.0 })
            {
                std::vector<double> lo, mid, hi;
                for (size_t i = 0; i < grids.size(); ++i)
                {
                    const auto m = score (grids[i], sadie, *who[i], std::clamp (rUser / who[i]->radiusM, 0.8, 1.3), angle + err, 250.0);
                    lo.push_back (m.low); mid.push_back (m.mid); hi.push_back (m.high);
                }
                auto med = [] (std::vector<double> v) { std::sort (v.begin(), v.end()); return v[v.size() / 2]; };
                std::printf ("%+9.0f deg %9.1f dB %9.1f dB %9.1f dB\n", err, med (lo), med (mid), med (hi));
            }
        }
        return 0;
    }

    // --distance: how much does sitting closer/farther than the HRTF measurement distance cost?
    // Exact rigid-sphere model (near field included), head radius from the circumference argument.
    // Filter designed for the measurement distance (1.2 m) vs the listener's true distance, and a
    // filter designed for the true distance (what a distance setting could give).
    if (argc > 5 && std::string (argv[5]) == "--distance")
    {
        const double centres[] = { 250, 400, 630, 1000, 1600, 2500, 4000 };
        HeadModel h { "listener", 0, 0, 0, 1.0 };
        // sphere of the listener's ITD radius: back out width/height/depth by scaling the Korean mean head
        const auto& kr = headModels()[1];
        const double s = circ / 57.0;
        h.widthMm = kr.widthMm * s; h.heightMm = kr.heightMm * s; h.depthMm = kr.depthMm * s;
        const double a = algaziRadiusM (h);
        // single-sphere filter: exact inverse with the same +-3 dB envelope (evaluated analytically)
        auto Hd = [&] (double w, double dist)
        {
            const cd G = sphereG (w, angle, dist, a, 10.0);
            return softCap ((1.0 + G) / (1.0 - G), std::pow (10.0, 3.0 / 20.0), std::pow (10.0, -3.0 / 20.0));
        };
        std::printf ("rigid sphere, radius %.2f cm (%.0f cm circumference), half-angle %.1f deg; crosstalk at the ear in dB\n", a * 100, circ, angle);
        std::printf ("%-44s", "listener distance / filter designed for");
        for (double fc : centres) std::printf ("%7.0f", fc);
        std::printf ("\n");
        for (double d : { 0.5, 0.7, 1.0, 1.2, 1.5, 2.0, 3.0 })
            for (int matched = 0; matched < 2; ++matched)
            {
                if (matched && std::abs (d - 1.2) < 1e-9) continue;
                char label[64]; std::snprintf (label, sizeof label, "%.1f m / %s", d, matched ? "same distance" : "1.2 m (measurement)");
                std::printf ("%-44s", label);
                for (double fc : centres)
                {
                    double acc = 0; int n = 0;
                    for (double f = fc / std::pow (2.0, 1.0 / 6.0); f <= fc * std::pow (2.0, 1.0 / 6.0); f *= std::pow (2.0, 1.0 / 24.0))
                    {
                        const double w = 2 * kPi * f;
                        const cd G = sphereG (w, angle, d, a, 10.0);
                        const cd hd = Hd (w, matched ? d : 1.2);
                        const cd rs = 1.0 + G, rd = (1.0 - G) * hd;
                        acc += std::norm (rs - rd) / std::norm (rs + rd); ++n;
                    }
                    std::printf ("%7.1f", 10.0 * std::log10 (acc / n));
                }
                std::printf ("\n");
            }
        return 0;
    }

    // --bands: where does high-frequency cancellation get lost? Median crosstalk per 1/3 octave over the
    // 18 SADIE II humans (scaled to your head size) for: plain stereo, the current design (leave-one-out),
    // dip floor -6 dB, a filter fitted to the listener's OWN ears (same +-3 dB envelope / +-12 dB),
    // and that own-ear filter with the head turned 2 degrees.
    if (argc > 5 && std::string (argv[5]) == "--bands")
    {
        const double centres[] = { 500, 800, 1000, 1250, 1600, 2000, 2500, 3150, 4000, 5000, 6300, 8000 };
        auto bandDb = [&] (const Grid& g, const MeasuredSubject& s, double fs, double angOff)
        {
            std::vector<double> out;
            for (double fc : centres)
            {
                double acc = 0; int n = 0;
                for (size_t i = 0; i < g.f.size(); ++i)
                {
                    if (g.f[i] < fc / std::pow (2.0, 1.0 / 6.0) || g.f[i] > fc * std::pow (2.0, 1.0 / 6.0)) continue;
                    const cd G = sadie.G (s, g.f[i], angle + angOff, std::clamp (rUser / s.radiusM, 0.8, 1.3));
                    const cd rs = 1.0 + G, rd = (1.0 - G) * g.hd[i];
                    acc += std::norm (rs - rd) / std::norm (rs + rd); ++n;
                }
                out.push_back (10.0 * std::log10 (acc / std::max (n, 1)));
            }
            (void) fs;
            return out;
        };
        struct Row { const char* name; std::vector<std::vector<double>> per; };
        std::vector<Row> rows = { { "plain stereo (no XTC)", {} }, { "now (+-3 dB envelope)", {} }, { "dip floor -6 dB", {} },
                                  { "your OWN ears, +-3 dB envelope", {} }, { "your OWN ears, +-12 dB envelope", {} },
                                  { "OWN ears +-3 dB, head turned 2 deg", {} } };
        for (size_t k = 0; k < sadie.subjects.size(); ++k)
        {
            const auto& s = sadie.subjects[k];
            if (s.dummyHead) continue;
            MeasuredSet loo = sadie; loo.subjects.erase (loo.subjects.begin() + (long) k);
            MeasuredSet own = sadie; own.subjects = { s };
            auto designFor = [&] (const MeasuredSet& m, double floorDb, double boostDb)
            {
                Params p; p.halfAngleDeg = angle; p.headModel = kLargeHeadIndex; p.userRadiusM = rUser; p.measured = &m;
                p.minGainDb = floorDb; p.maxBoostDb = boostDb;
                if (&m == &own) p.userSizeSpread = 0.0;
                return makeGrid (design (p), p.sampleRate);
            };
            Grid plain = designFor (loo, -3, 3);
            for (auto& h : plain.hd) h = 1.0;
            const auto gNow = designFor (loo, -3, 3), gFloor = designFor (loo, -6, 3);
            const auto gOwn = designFor (own, -3, 3), gOwnWide = designFor (own, -12, 12);
            rows[0].per.push_back (bandDb (plain, s, 48000, 0));
            rows[1].per.push_back (bandDb (gNow, s, 48000, 0));
            rows[2].per.push_back (bandDb (gFloor, s, 48000, 0));
            rows[3].per.push_back (bandDb (gOwn, s, 48000, 0));
            rows[4].per.push_back (bandDb (gOwnWide, s, 48000, 0));
            auto worse = bandDb (gOwn, s, 48000, 2.0);              // of the two sides, band by band
            const auto other = bandDb (gOwn, s, 48000, -2.0);
            for (size_t b = 0; b < worse.size(); ++b) worse[b] = std::max (worse[b], other[b]);
            rows[5].per.push_back (worse);
        }
        std::printf ("median crosstalk at the ear (dB, lower = better), 18 people scaled to %.0f cm, half-angle %.1f deg\n", circ, angle);
        std::printf ("%-36s", "Hz");
        for (double fc : centres) std::printf ("%7.0f", fc);
        std::printf ("\n");
        for (const auto& r : rows)
        {
            std::printf ("%-36s", r.name);
            for (size_t b = 0; b < std::size (centres); ++b)
            {
                std::vector<double> v; for (const auto& p : r.per) v.push_back (p[b]);
                std::sort (v.begin(), v.end());
                std::printf ("%7.1f", v[v.size() / 2]);
            }
            std::printf ("\n");
        }
        return 0;
    }

    if (haveRiec)
    {
        // re-estimate RIEC radii from the 90-degree interaural phase delay, calibrated to SADIE II
        auto itd90 = [] (const MeasuredSet& m, const MeasuredSubject& s)
        {
            double acc = 0, prev = std::arg (m.G (s, 500.0, 90.0));
            for (double f = 510.0; f <= 1000.0; f += 10.0)
            {
                const double cur = std::arg (m.G (s, f, 90.0));
                double d = cur - prev; while (d > kPi) d -= 2 * kPi; while (d < -kPi) d += 2 * kPi;
                acc += d; prev = cur;
            }
            return -acc / (2 * kPi * 500.0);
        };
        std::vector<double> it, ra;
        for (const auto& s : sadie.subjects) if (! s.dummyHead) { it.push_back (itd90 (sadie, s)); ra.push_back (s.radiusM); }
        std::sort (it.begin(), it.end()); std::sort (ra.begin(), ra.end());
        const double k = ra[ra.size() / 2] / it[it.size() / 2];
        for (auto& s : riec.subjects) s.radiusM = std::clamp (k * itd90 (riec, s), 0.07, 0.12);
    }

    struct Config { std::string name; std::function<void (Params&)> set; int firTaps = 0; };  // firTaps > 0: truncate H_d (cos^2 fade-out over the last quarter)
    const std::vector<Config> configs = {
        { "baseline (now)",               [] (Params&) {} },
        { "boost ceiling +4.5 dB",        [] (Params& p) { p.maxBoostDb = 4.5; } },
        { "boost ceiling +6 dB",          [] (Params& p) { p.maxBoostDb = 6.0; } },
        { "dip floor -4.5 dB",            [] (Params& p) { p.minGainDb = -4.5; } },
        { "dip floor -6 dB",              [] (Params& p) { p.minGainDb = -6.0; } },
        { "envelope +-4.5 dB",            [] (Params& p) { p.maxBoostDb = 4.5; p.minGainDb = -4.5; } },
        { "XTC band to 5-8 kHz",          [] (Params& p) { p.fadeStartHz = 5000; p.fadeEndHz = 8000; } },
        { "XTC band to 2.5-4.5 kHz",      [] (Params& p) { p.fadeStartHz = 2500; p.fadeEndHz = 4500; } },
        { "modelling delay 256 (5.3 ms)", [] (Params& p) { p.delay48k = 256; } },
        { "modelling delay 384 (8 ms)",   [] (Params& p) { p.delay48k = 384; } },
        { "size spread 0 %",              [] (Params& p) { p.userSizeSpread = 0.0; } },
        { "size spread 6 %",              [] (Params& p) { p.userSizeSpread = 0.06; } },
        { "angle control points +-3 deg", [] (Params& p) { p.angleSpreadDeg = 3.0; } },
        { "FIR 2048 taps (now 4096)",     [] (Params&) {}, 2048 },
        { "FIR 1024 taps",                [] (Params&) {}, 1024 },
        { "FIR 512 taps",                 [] (Params&) {}, 512 },
    };

    auto pct = [] (std::vector<double> v, double q) { std::sort (v.begin(), v.end()); return v[(size_t) std::lround (q * (v.size() - 1))]; };
    std::printf ("custom head model, %.0f cm (radius %.2f cm), half-angle %.1f deg. Crosstalk in dB (lower = better), "
                 "median / 90th percentile over listeners; speaker env = side-channel gain range at the speakers (timbre cost).\n", circ, rUser * 100, angle);
    std::printf ("%-30s | %-44s | %s\n", "", "SADIE II, leave-one-out (18 people)", haveRiec ? "RIEC, never seen (103 people)" : "");
    std::printf ("%-30s %-13s | %11s %11s %11s %11s |", "config", "speaker env", "250-1k", "1-3.5k", "3.5-8k", "turned 3deg");
    if (haveRiec) std::printf (" %11s %11s %11s %11s", "500-1k", "1-3.5k", "3.5-8k", "turned 3deg");
    std::printf ("\n");

    for (const auto& c : configs)
    {
        Params base; base.halfAngleDeg = angle; base.headModel = kLargeHeadIndex; base.userRadiusM = rUser;
        c.set (base);
        std::vector<Metrics> sm, rm;
        double envLo = 0, envHi = 0;
        {
            Params p = base; p.measured = &sadie;
            const auto r = truncated (design (p), c.firTaps);
            for (double f = 20.0; f < 20000.0; f *= std::pow (2.0, 1.0 / 24.0))
            {
                const double m = db (std::abs (firResponse (r.hd, 2 * kPi * f / p.sampleRate, r.latency)));
                envLo = std::min (envLo, m); envHi = std::max (envHi, m);
            }
        }
        for (size_t k = 0; k < sadie.subjects.size(); ++k)
        {
            const auto& s = sadie.subjects[k];
            if (s.dummyHead) continue;
            MeasuredSet loo = sadie;
            loo.subjects.erase (loo.subjects.begin() + (long) k);
            Params p = base; p.measured = &loo;
            const auto g = makeGrid (truncated (design (p), c.firTaps), p.sampleRate);
            sm.push_back (score (g, sadie, s, std::clamp (rUser / s.radiusM, 0.8, 1.3), angle, 250.0));
        }
        if (haveRiec)
        {
            Params p = base; p.measured = &sadie;
            const auto g = makeGrid (truncated (design (p), c.firTaps), p.sampleRate);
            for (const auto& s : riec.subjects)
                if (! s.dummyHead) rm.push_back (score (g, riec, s, std::clamp (rUser / s.radiusM, 0.8, 1.3), angle, 500.0));
        }
        auto col = [&] (const std::vector<Metrics>& v, double Metrics::* f)
        {
            std::vector<double> x; for (const auto& m : v) x.push_back (m.*f);
            char buf[32]; std::snprintf (buf, sizeof buf, "%5.1f/%5.1f", pct (x, 0.5), pct (x, 0.9)); return std::string (buf);
        };
        char env[32]; std::snprintf (env, sizeof env, "%+.1f..%+.1f dB", envLo, envHi);
        std::printf ("%-30s %-13s | %11s %11s %11s %11s |", c.name.c_str(), env, col (sm, &Metrics::low).c_str(), col (sm, &Metrics::mid).c_str(),
                     col (sm, &Metrics::high).c_str(), col (sm, &Metrics::turn).c_str());
        if (haveRiec)
            std::printf (" %11s %11s %11s %11s", col (rm, &Metrics::low).c_str(), col (rm, &Metrics::mid).c_str(), col (rm, &Metrics::high).c_str(),
                         col (rm, &Metrics::turn).c_str());
        std::printf ("\n");
        std::fflush (stdout);
    }
    return 0;
}
