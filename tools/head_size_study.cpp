// Head-size study: how well do the head-model designs cancel crosstalk for a listener whose head is
// much larger than average? "Listeners" = every human SADIE II subject frequency-scaled to the
// listener's ITD radius (Middlebrooks 1999). Scored over 200 Hz - 3.5 kHz on the real FIRs.
//   head_size_study <sadie_hrir.xtch> [half-angle deg]
#include "XtcDesign.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>

using namespace xtc;

static cd firResponse (const std::vector<float>& h, double w, int delay)
{
    cd acc = 0;
    for (size_t n = 0; n < h.size(); ++n) acc += double (h[n]) * std::polar (1.0, -w * double (n));
    return acc * std::polar (1.0, w * double (delay));
}

// worst crosstalk over [fLo, fHi] for one listener (bins where the envelope is deliberately active are skipped)
static double worstCrosstalk (const Result& r, const Plant& pl, const Params& p, double fLo, double fHi)
{
    double sep = -999;
    const double ceiling = std::pow (10.0, p.maxBoostDb / 20.0), floorLin = std::pow (10.0, p.minGainDb / 20.0);
    for (double f = fLo; f <= fHi * 1.0001; f *= std::pow (2.0, 1.0 / 12.0))
    {
        const double w = 2 * kPi * f / p.sampleRate;
        const cd hd = firResponse (r.hd, w, r.latency);
        const cd g = plantG (pl, p, 2 * kPi * f);
        const double ideal = std::abs ((1.0 + g) / (1.0 - g));
        if (ideal > 0.8 * ceiling || ideal < floorLin / 0.8) continue;
        const cd rs = 1.0 + g, rd = (1.0 - g) * hd;
        sep = std::max (sep, db (std::abs (rs - rd) / std::abs (rs + rd)));
    }
    return sep;
}

int main (int argc, char** argv)
{
    MeasuredSet ms;
    {
        std::ifstream f (argc > 1 ? argv[1] : "data/sadie_hrir.xtch", std::ios::binary);
        std::vector<char> blob ((std::istreambuf_iterator<char> (f)), std::istreambuf_iterator<char>());
        if (blob.empty() || ! loadMeasuredSet (blob.data(), blob.size(), ms)) { std::printf ("no HRTF data\n"); return 1; }
    }
    const double angle = argc > 2 ? std::atof (argv[2]) : 27.4;

    // Split-half check of a COMBINED design: SADIE II + half of another set (even entries) vs SADIE II
    // alone, both scored on the other half (odd entries, never seen) and on SADIE II.
    //   head_size_study <sadie.xtch> <angle> --combine <other.xtch> <circumference cm> <fLo Hz>
    // The other set's head radii are re-estimated from the 90-degree interaural phase delay
    // (500 Hz-1 kHz), calibrated to SADIE II, because RIEC's data below ~300 Hz is not plausible.
    if (argc > 4 && std::string (argv[3]) == "--combine")
    {
        MeasuredSet other;
        {
            std::ifstream f (argv[4], std::ios::binary);
            std::vector<char> blob ((std::istreambuf_iterator<char> (f)), std::istreambuf_iterator<char>());
            if (blob.empty() || ! loadMeasuredSet (blob.data(), blob.size(), other)) { std::printf ("cannot read %s\n", argv[4]); return 1; }
        }
        if (other.gridN != ms.gridN || other.gridFs != ms.gridFs) { std::printf ("grid mismatch %d/%d\n", other.gridN, ms.gridN); return 1; }
        const double circ = argc > 5 ? std::atof (argv[5]) : 60.0, fLo = argc > 6 ? std::atof (argv[6]) : 500.0;
        const double rUser = radiusFromCircumferenceM (circ);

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
        std::vector<double> sItd, sRad;
        for (const auto& s : ms.subjects) if (! s.dummyHead) { sItd.push_back (itd90 (ms, s)); sRad.push_back (s.radiusM); }
        auto median = [] (std::vector<double> v) { std::sort (v.begin(), v.end()); return v[v.size() / 2]; };
        const double kItd = median (sRad) / median (sItd);
        std::vector<double> oRad;
        for (auto& s : other.subjects) { s.radiusM = std::clamp (kItd * itd90 (other, s), 0.07, 0.12); oRad.push_back (s.radiusM * 100); }
        std::sort (oRad.begin(), oRad.end());
        std::printf ("other set re-estimated ITD radius: 10%% %.2f / median %.2f / 90%% %.2f cm (SADIE median %.2f cm)\n",
                     oRad[oRad.size() / 10], oRad[oRad.size() / 2], oRad[oRad.size() * 9 / 10], median (sRad) * 100);

        MeasuredSet train = ms, testHalf = ms;
        testHalf.subjects.clear();
        for (size_t k = 0; k < other.subjects.size(); ++k)
            (k % 2 == 0 ? train : testHalf).subjects.push_back (other.subjects[k]);
        std::printf ("training: %zu SADIE + %zu other; testing on %zu unseen others\n",
                     ms.subjects.size(), train.subjects.size() - ms.subjects.size(), testHalf.subjects.size());

        auto pct = [] (std::vector<double> v, double q) { std::sort (v.begin(), v.end()); return v[(size_t) std::lround (q * (v.size() - 1))]; };
        for (int scaled = 0; scaled < 2; ++scaled)
        {
            std::printf (scaled ? "\nlisteners scaled to YOUR head (%.0f cm -> %.2f cm), %.0f Hz-3.5 kHz worst bin:\n"
                                : "\nlisteners at their OWN size (custom model still designed for %.0f cm -> %.2f cm), %.0f Hz-3.5 kHz:\n",
                         circ, rUser * 100, fLo);
            std::printf ("  %-34s %-20s %8s %8s %8s\n", "design (custom model)", "scored on", "median", "90%", "worst");
            for (int combined = 0; combined < 2; ++combined)
            {
                Params p; p.halfAngleDeg = angle; p.headModel = kLargeHeadIndex; p.userRadiusM = rUser;
                p.measured = combined ? &train : &ms;
                const auto r = design (p);
                for (int which = 0; which < 2; ++which)
                {
                    const MeasuredSet& m = which == 0 ? ms : testHalf;
                    std::vector<double> v;
                    for (const auto& s : m.subjects)
                    {
                        if (s.dummyHead) continue;
                        Plant pl; pl.measured = true; pl.subj = &s;
                        pl.freqScale = scaled ? std::clamp (rUser / s.radiusM, 0.8, 1.3) : 1.0;
                        Params pe = p; pe.measured = &m;
                        v.push_back (worstCrosstalk (r, pl, pe, fLo, 3500));
                    }
                    std::printf ("  %-34s %-20s %6.1f dB %6.1f dB %6.1f dB\n",
                                 which == 0 ? (combined ? "SADIE + half of other" : "SADIE only (now)") : "",
                                 which == 0 ? "SADIE (18)" : "other half (unseen)", pct (v, 0.5), pct (v, 0.9), pct (v, 1.0));
                }
            }
        }
        return 0;
    }

    // Cross-population check: designs built from the SADIE II set, scored on ANOTHER measured set
    // (e.g. the RIEC set of Japanese listeners) that the design has never seen.
    // NOTE: uses the loader's head-radius estimate (200-800 Hz at 30 deg). For RIEC that band is not
    // physically plausible and most radii clamp to 7 cm, so prefer --combine (re-estimates radii).
    //
    // Result 2026-11-24 (RIEC, 103 people, 27.4 deg, large-head scaling, 500 Hz-3.5 kHz, --combine):
    //   SADIE-only custom design on unseen RIEC listeners: median -13.1, worst -9.1 dB
    //   (SADIE listeners -16.0 / -10.8 dB). Adding half of RIEC to the minimax made BOTH sets worse
    //   (RIEC unseen -10.4 / -4.9 dB, SADIE -9.3 / -8.3 dB), so the design stays SADIE-only.
    //   head_size_study <sadie.xtch> <angle> --test <other.xtch> [circumference cm]
    if (argc > 4 && std::string (argv[3]) == "--test")
    {
        MeasuredSet ts;
        {
            std::ifstream f (argv[4], std::ios::binary);
            std::vector<char> blob ((std::istreambuf_iterator<char> (f)), std::istreambuf_iterator<char>());
            if (blob.empty() || ! loadMeasuredSet (blob.data(), blob.size(), ts)) { std::printf ("cannot read %s\n", argv[4]); return 1; }
        }
        const double circ = argc > 5 ? std::atof (argv[5]) : 60.0;
        // lower edge of the scored band (RIEC's data is not physically plausible below ~300 Hz)
        const double fLo = argc > 6 ? std::atof (argv[6]) : 200.0;
        const double rUser = radiusFromCircumferenceM (circ);
        auto radii = [] (const MeasuredSet& m)
        {
            std::vector<double> r;
            for (const auto& s : m.subjects) if (! s.dummyHead) r.push_back (s.radiusM * 100);
            std::sort (r.begin(), r.end());
            return r;
        };
        if (std::getenv ("HSS_DEBUG") != nullptr)
            for (const MeasuredSet* m : { &ms, &ts })
                for (size_t k = 0; k < 3; ++k)
                {
                    const auto& s = m->subjects[k];
                    std::printf ("%-14s r=%.2f cm  G(30deg):", s.name.c_str(), s.radiusM * 100);
                    for (double f : { 100.0, 200.0, 300.0, 400.0, 600.0, 800.0 })
                    {
                        const cd g = m->G (s, f, 30.0);
                        std::printf ("  %3.0fHz %+5.1fdB %+6.0fus", f, db (std::abs (g)), -std::arg (g) / (2 * kPi * f) * 1e6);
                    }
                    std::printf ("\n");
                }
        const auto rs = radii (ms), rt = radii (ts);
        std::printf ("ITD radius, design set (%zu humans): min %.2f / median %.2f / max %.2f cm\n", rs.size(), rs.front(), rs[rs.size() / 2], rs.back());
        std::printf ("ITD radius, test set   (%zu humans): min %.2f / median %.2f / max %.2f cm\n", rt.size(), rt.front(), rt[rt.size() / 2], rt.back());

        struct Design { const char* name; int model; };
        const Design designs[] = { { "current blend (KR mean + large East-Asian)", 0 },
                                   { "measured heads, original size", kMeasuredOriginalIndex },
                                   { "your head size (custom)", kLargeHeadIndex } };
        auto pct = [] (std::vector<double> v, double q) { std::sort (v.begin(), v.end()); return v[(size_t) std::lround (q * (v.size() - 1))]; };
        for (int scaled = 0; scaled < 2; ++scaled)
        {
            if (scaled == 0) std::printf ("\nTest listeners at their OWN head size, half-angle %.1f deg, %.0f Hz-3.5 kHz worst bin:\n", angle, fLo);
            else std::printf ("\nTest listeners scaled to YOUR head size (%.0f cm -> %.2f cm), half-angle %.1f deg:\n", circ, rUser * 100, angle);
            std::printf ("  %-44s %13s %8s %8s %8s\n", "design (built from SADIE II only)", "set", "median", "90%", "worst");
            for (const auto& d : designs)
            {
                Params p; p.measured = &ms; p.halfAngleDeg = angle; p.headModel = d.model; p.userRadiusM = rUser;
                const auto r = design (p);
                for (int which = 0; which < 2; ++which)
                {
                    const MeasuredSet& m = which == 0 ? ms : ts;
                    std::vector<double> v;
                    for (const auto& s : m.subjects)
                    {
                        if (s.dummyHead) continue;
                        Plant pl; pl.measured = true; pl.subj = &s;
                        pl.freqScale = scaled ? std::clamp (rUser / s.radiusM, 0.8, 1.3) : 1.0;
                        // optional azimuth-reference offset for the test set (HSS_TEST_ANGLE_OFFSET, deg)
                        if (which == 1 && std::getenv ("HSS_TEST_ANGLE_OFFSET") != nullptr)
                            pl.angleOffset = std::atof (std::getenv ("HSS_TEST_ANGLE_OFFSET"));
                        // score with the listener's own HRTFs: plantG reads p.measured, so point it at the set
                        Params pe = p; pe.measured = &m;
                        v.push_back (worstCrosstalk (r, pl, pe, fLo, 3500));
                    }
                    std::printf ("  %-44s %13s %6.1f dB %6.1f dB %6.1f dB\n", which == 0 ? d.name : "",
                                 which == 0 ? "SADIE (seen)" : "test (unseen)", pct (v, 0.5), pct (v, 0.9), pct (v, 1.0));
                }
            }
        }
        return 0;
    }

    struct Design { const char* name; int model; double userR; };
    const Design designs[] = { { "current blend (KR mean + large East-Asian)", 0, 0 },
                               { "measured heads, original size",           kMeasuredOriginalIndex, 0 },
                               { "large head 9.8 cm",                        kLargeHeadIndex, 0.098 },
                               { "large head 10.1 cm",                       kLargeHeadIndex, 0.101 },
                               { "large head 10.4 cm",                       kLargeHeadIndex, 0.104 } };

    std::printf ("speaker half-angle %.1f deg, %zu measured sets; crosstalk 200 Hz-3.5 kHz (worst bin per listener)\n", angle, ms.subjects.size());
    for (double listenerR : { 0.0925, 0.098, 0.101, 0.104 })
    {
        std::printf ("\nlistener ITD radius %.2f cm (humans scaled to it):\n", listenerR * 100);
        std::printf ("  %-44s %8s %8s %8s\n", "design", "median", "worst", "best");
        for (const auto& d : designs)
        {
            Params p; p.measured = &ms; p.halfAngleDeg = angle; p.headModel = d.model;
            if (d.userR > 0) p.userRadiusM = d.userR;
            const auto r = design (p);
            std::vector<double> v;
            for (const auto& s : ms.subjects)
            {
                if (s.dummyHead) continue;
                Plant pl; pl.measured = true; pl.subj = &s;
                pl.freqScale = std::clamp (listenerR / s.radiusM, 0.8, 1.3);
                v.push_back (worstCrosstalk (r, pl, p, 200, 3500));
            }
            std::sort (v.begin(), v.end());
            std::printf ("  %-44s %6.1f dB %6.1f dB %6.1f dB\n", d.name, v[v.size() / 2], v.back(), v.front());
        }
    }

    // Leave-one-out: are 18 humans enough? Design WITHOUT person k, score on person k (an unseen
    // listener), versus the design that includes k. A big gap means more measured people would help.
    for (const double circ : { 57.0, 62.0 })
    {
        const double rUser = radiusFromCircumferenceM (circ);
        std::printf ("\nleave-one-out, custom head model, circumference %.0f cm (radius %.2f cm):\n", circ, rUser * 100);
        std::printf ("  %-8s %10s %10s\n", "person", "included", "left out");
        Params p; p.measured = &ms; p.halfAngleDeg = angle; p.headModel = kLargeHeadIndex; p.userRadiusM = rUser;
        const auto rAll = design (p);
        std::vector<double> in, out;
        for (size_t k = 0; k < ms.subjects.size(); ++k)
        {
            const auto& s = ms.subjects[k];
            if (s.dummyHead) continue;
            MeasuredSet loo = ms;
            loo.subjects.erase (loo.subjects.begin() + (long) k);
            Params q = p; q.measured = &loo;
            const auto rLoo = design (q);
            Plant pl; pl.measured = true; pl.subj = &s; pl.freqScale = std::clamp (rUser / s.radiusM, 0.8, 1.3);
            const double a = worstCrosstalk (rAll, pl, p, 200, 3500), b = worstCrosstalk (rLoo, pl, p, 200, 3500);
            in.push_back (a); out.push_back (b);
            std::printf ("  %-8s %7.1f dB %7.1f dB\n", s.name.substr (s.name.find_last_of (' ') + 1).c_str(), a, b);
        }
        auto med = [] (std::vector<double> v) { std::sort (v.begin(), v.end()); return v[v.size() / 2]; };
        std::printf ("  median  %7.1f dB %7.1f dB\n", med (in), med (out));
        std::printf ("  worst   %7.1f dB %7.1f dB\n", *std::max_element (in.begin(), in.end()), *std::max_element (out.begin(), out.end()));
    }
    return 0;
}
