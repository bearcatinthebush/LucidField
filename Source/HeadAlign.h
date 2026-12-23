#pragma once

// Where the head is and what the engine does to the loudspeakers for it (dyn::SpeakerWavefrontTracker), in one place: the
// measurement does the same to the responses it makes the pose filters from (meas::buildOffCenterPoseSpectra), so that a
// filter made at a pose fits when the head is at that pose.

#include <algorithm>
#include <cmath>

namespace xtc
{
constexpr double kLowAlignHz      = 1100.0;   // the near loudspeaker is delayed below this only: half of the delay is gone here ...
constexpr double kLowAlignSigmaHz = 180.0;    // ... along a bell-shaped slope this wide
constexpr double kLowAlignMaxUs   = 625.0;    // 24 cm to the side; farther out it stays there

// How much of the delay a frequency gets, 1 ... 0
inline double lowAlignShare (double hz) noexcept
{
    return 0.5 * (1.0 - std::erf ((hz - kLowAlignHz) / (kLowAlignSigmaHz * std::sqrt (2.0))));
}

// By how much the sound of the left loudspeaker arrives later at a head at (xCm, zCm) than that of the right one (s).
// xCm: + = right of the measured seat, zCm: + = closer to the loudspeakers. Positive: the right loudspeaker is the near one.
inline double headDelaySeconds (double xCm, double zCm, double speakerDistCm = 200.0, double halfAngleDeg = 25.9) noexcept
{
    constexpr double deg2rad = 3.14159265358979323846 / 180.0;
    const double spkX = speakerDistCm * std::sin (halfAngleDeg * deg2rad);
    const double spkZ = speakerDistCm * std::cos (halfAngleDeg * deg2rad);
    const double dL = std::hypot (spkX + xCm, std::max (35.0, spkZ - zCm));
    const double dR = std::hypot (spkX - xCm, std::max (35.0, spkZ - zCm));
    return (dL - dR) / 34300.0;
}

// A webcam reads how far a head is turned away from itself. Somebody who moves 10 cm to the right and keeps looking at the
// screen stays at 0 deg for it, but has turned 7 deg to the left in the room, and that is what the ears hear. This is the
// rotation in the room (deg, + = right) of a head at (xCm, zCm) that looks into the camera; add what the camera reads.
inline double lookingAtCameraDeg (double xCm, double zCm, double cameraDistCm) noexcept
{
    return -std::atan2 (xCm, std::max (25.0, cameraDistCm - zCm)) * 180.0 / 3.14159265358979323846;
}
} // namespace xtc
