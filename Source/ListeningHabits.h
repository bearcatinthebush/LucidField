#pragma once

// Lightweight, Privacy-Safe Numeric Listening Habit & Anti-Phase Guard Statistics (2026-12-26).
//
// Stores ONLY aggregated numeric counters in C:\ProgramData\LucidField\LucidField-habits.txt
// (never audio samples, never camera images, never file paths or PII). Updated at 1 Hz from
// the audio engine's designer thread while audio is actively playing and head tracking is locked.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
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

    void recordSecond (float xCm, float yCm, float zCm, bool guardSoftening) noexcept
    {
        if (! std::isfinite (xCm) || ! std::isfinite (yCm) || ! std::isfinite (zCm))
            return;
        ++totalSec;
        if (std::abs (xCm) <= 5.0f && std::abs (yCm) <= 4.0f && std::abs (zCm) <= 8.0f)
            ++sweetSec;
        if (yCm <= -3.5f || zCm <= -6.0f)
            ++reclineSec;
        if (zCm >= 15.0f)
            ++deskSec;
        if (guardSoftening)
            ++guardActiveSec;
        sumXCm += (double) std::clamp (xCm, -60.0f, 60.0f);
        sumYCm += (double) std::clamp (yCm, -35.0f, 35.0f);
        sumZCm += (double) std::clamp (zCm, -60.0f, 90.0f);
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
        oss << "version=1\n"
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
        bool any = false;
        while (std::getline (iss, line))
        {
            const auto eq = line.find ('=');
            if (eq == std::string::npos) continue;
            const std::string k = line.substr (0, eq);
            const std::string v = line.substr (eq + 1);
            try
            {
                if      (k == "total_sec")        { h.totalSec       = std::stoull (v); any = true; }
                else if (k == "sweet_sec")        { h.sweetSec       = std::stoull (v); }
                else if (k == "recline_sec")      { h.reclineSec     = std::stoull (v); }
                else if (k == "desk_sec")         { h.deskSec        = std::stoull (v); }
                else if (k == "guard_active_sec") { h.guardActiveSec = std::stoull (v); }
                else if (k == "sum_x_cm")         { h.sumXCm         = std::stod (v); }
                else if (k == "sum_y_cm")         { h.sumYCm         = std::stod (v); }
                else if (k == "sum_z_cm")         { h.sumZCm         = std::stod (v); }
            }
            catch (...) {}
        }
        if (! any) return false;
        out = h;
        return true;
    }
};
} // namespace xtc::habits
