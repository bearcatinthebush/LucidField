// What loopback_check was asked to do. Read before any sound device is touched: with words it does not know it plays nothing.
// (It took every other word for a level: "--help" was 0, the loudest there is.)
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

struct LoopbackTask
{
    enum class What { usage, unknown, bursts, monitor, glitch };
    static constexpr double kQuietest = -60.0, kLoudest = -3.0, kShortest = 0.5, kShortestGlitch = 1.0, kLongest = 3600.0;

    What        what    = What::bursts;
    double      levelDb = -26.0;        // of the test noise, dBFS RMS
    double      seconds = 30.0;
    bool        cold    = false;
    std::string word;                   // the one that was not understood

    static LoopbackTask from (const std::vector<std::string>& words)
    {
        LoopbackTask t;
        const auto number = [] (const std::string& s, double& x)
        {
            char* end = nullptr;
            const double v = std::strtod (s.c_str(), &end);
            if (s.empty() || *end != 0 || ! std::isfinite (v)) return false;
            x = v;
            return true;
        };
        bool level = false, seconds = false;
        for (const auto& w : words)
        {
            const bool first = &w == words.data(), timed = t.what == What::monitor || t.what == What::glitch;
            if (w == "--help" || w == "-h" || w == "/?")    { t.what = What::usage; return t; }
            if (first && w == "--monitor")                  t.what = What::monitor;
            else if (first && w == "--glitch")              { t.what = What::glitch; t.seconds = 10.0; }
            else if (! timed && ! t.cold && w == "--cold")  t.cold = true;
            else if (timed && ! seconds && number (w, t.seconds))      seconds = true;
            else if (! timed && ! level && number (w, t.levelDb))      level = true;
            else                                            { t.what = What::unknown; t.word = w; return t; }
        }
        t.levelDb = std::clamp (t.levelDb, kQuietest, kLoudest);
        t.seconds = std::clamp (t.seconds, t.what == What::glitch ? kShortestGlitch : kShortest, kLongest);
        return t;
    }
};
