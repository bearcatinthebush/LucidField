#pragma once

// Lightweight, Privacy-Safe Numeric Listening Habit & Anti-Phase Guard Statistics (2026-12-26).
//
// Stores ONLY aggregated numeric counters in C:\ProgramData\LucidField\LucidField-habits.txt
// (never audio samples, never camera images, never file paths or PII). Updated at 1 Hz from
// the audio engine's designer thread while audio is actively playing and head tracking is locked.

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>

namespace xtc::habits
{
struct ListeningHabits
{
    uint64_t totalSec       = 0;   // total tracked active-listening seconds
    uint64_t sweetSec       = 0;   // seconds inside sweet spot (|x|<=5, |y|<=4, |z|<=8 cm)
    uint64_t reclineSec     = 0;   // seconds reclined or lower (y <= -3.5 cm or z <= -6.0 cm)
    uint64_t deskSec        = 0;   // seconds sitting forward at the desk (z >= +15.0 cm)
    uint64_t guardActiveSec = 0;   // seconds where ContentPhaseGuard actively softened (share < 0.90)
    double   sumXCm         = 0.0;
    double   sumYCm         = 0.0;
    double   sumZCm         = 0.0;

    bool recordSecond (float xCm, float yCm, float zCm, bool guardSoftening) noexcept
    {
        if (! std::isfinite (xCm) || ! std::isfinite (yCm) || ! std::isfinite (zCm))
            return false;
        // Exclude off-seat / standing / monitor-hug outliers from seated listening statistics
        if (std::abs (xCm) > 35.0f || std::abs (yCm) > 22.0f || zCm < -35.0f || zCm > 55.0f)
            return false;
        ++totalSec;
        // Mutually exclusive posture buckets so sweetPct + reclinePct + deskPct <= 100% always
        if (zCm >= 15.0f)
            ++deskSec;
        else if (zCm < 6.0f && (yCm <= -3.5f || zCm <= -6.0f))
            ++reclineSec;
        else if (std::abs (xCm) <= 5.0f && std::abs (yCm) <= 4.0f && std::abs (zCm) <= 8.0f)
            ++sweetSec;
        if (guardSoftening)
            ++guardActiveSec;
        sumXCm += (double) xCm;
        sumYCm += (double) yCm;
        sumZCm += (double) zCm;
        return true;
    }

    // The seconds noted since the file was last written, added to what is in it now
    void add (const ListeningHabits& o) noexcept
    {
        totalSec   += o.totalSec;   sweetSec += o.sweetSec; reclineSec     += o.reclineSec;
        deskSec    += o.deskSec;    guardActiveSec += o.guardActiveSec;
        sumXCm     += o.sumXCm;     sumYCm   += o.sumYCm;   sumZCm         += o.sumZCm;
    }

    // No part can be more than the whole, and no sum more than so many seconds can give (the limits of recordSecond)
    void keepPossible() noexcept
    {
        totalSec       = std::min<uint64_t> (totalSec, 1000000000000ull);
        sweetSec       = std::min (sweetSec, totalSec);
        reclineSec     = std::min (reclineSec, totalSec - sweetSec);
        deskSec        = std::min (deskSec, totalSec - sweetSec - reclineSec);
        guardActiveSec = std::min (guardActiveSec, totalSec);
        const double n = (double) totalSec;
        sumXCm = std::isfinite (sumXCm) ? std::clamp (sumXCm, -35.0 * n, 35.0 * n) : 0.0;
        sumYCm = std::isfinite (sumYCm) ? std::clamp (sumYCm, -22.0 * n, 22.0 * n) : 0.0;
        sumZCm = std::isfinite (sumZCm) ? std::clamp (sumZCm, -35.0 * n, 55.0 * n) : 0.0;
    }

    float meanXCm() const noexcept { return totalSec > 0 ? (float) (sumXCm / (double) totalSec) : 0.0f; }
    float meanYCm() const noexcept { return totalSec > 0 ? (float) (sumYCm / (double) totalSec) : 0.0f; }
    float meanZCm() const noexcept { return totalSec > 0 ? (float) (sumZCm / (double) totalSec) : 0.0f; }
    int   sweetPct()   const noexcept { return totalSec > 0 ? (int) std::lround (100.0 * (double) sweetSec   / (double) totalSec) : 0; }
    int   reclinePct() const noexcept { return totalSec > 0 ? (int) std::lround (100.0 * (double) reclineSec / (double) totalSec) : 0; }
    int   deskPct()    const noexcept { return totalSec > 0 ? (int) std::lround (100.0 * (double) deskSec    / (double) totalSec) : 0; }

    std::string serialize() const
    {
        std::ostringstream oss;
        oss.imbue (std::locale::classic());        // a point, whatever the host's language is
        oss << std::setprecision (15);             // six digits would round the sums after a few hours
        oss << "version=2\n"
            << "total_sec=" << totalSec << "\n"
            << "sweet_sec=" << sweetSec << "\n"
            << "recline_sec=" << reclineSec << "\n"
            << "desk_sec=" << deskSec << "\n"
            << "guard_active_sec=" << guardActiveSec << "\n"
            << "sum_x_cm=" << sumXCm << "\n"
            << "sum_y_cm=" << sumYCm << "\n"
            << "sum_z_cm=" << sumZCm << "\n";
        return oss.str();
    }

    static bool parse (const std::string& text, ListeningHabits& out)
    {
        ListeningHabits h {};
        std::istringstream iss (text);
        std::string line;
        int version = 0;
        bool any = false;
        while (std::getline (iss, line))
        {
            const auto eq = line.find ('=');
            if (eq == std::string::npos) continue;
            const std::string k = line.substr (0, eq);
            const std::string v = line.substr (eq + 1);
            auto number = [&v] (auto& to) noexcept      // not stod: its decimal point is the one of the host's language
            {
                const char* p = v.data();
                const char* e = p + v.size();
                while (p != e && (*p == ' ' || *p == '\t')) ++p;
                auto got = to;
                const bool ok = std::from_chars (p, e, got).ec == std::errc();
                if (ok) to = got;
                return ok;
            };
            if      (k == "version")          number (version);
            else if (k == "total_sec")        any = number (h.totalSec) || any;
            else if (k == "sweet_sec")        number (h.sweetSec);
            else if (k == "recline_sec")      number (h.reclineSec);
            else if (k == "desk_sec")         number (h.deskSec);
            else if (k == "guard_active_sec") number (h.guardActiveSec);
            else if (k == "sum_x_cm")         number (h.sumXCm);
            else if (k == "sum_y_cm")         number (h.sumYCm);
            else if (k == "sum_z_cm")         number (h.sumZCm);
        }
        // Reject legacy v1 files (which could double-count desk+recline or include silent/off-seat samples)
        if (! any || version < 2) return false;
        h.keepPossible();
        out = h;
        return true;
    }
};
} // namespace xtc::habits
