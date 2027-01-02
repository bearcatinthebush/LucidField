// A pretend listener in a pretend room, for the tests that measure without any sound device
#pragma once

#include "Measure.h"

#include <array>
#include <vector>

namespace
{
using namespace xtc;

constexpr double kFs = 48000.0;
constexpr int    kTaps = 640, kTick = 480;               // of the room, and 10 ms

struct Pose { double x = 0.0, y = 0.0, z = 0.0, yaw = 0.0; };   // cm right, cm up, cm forward, deg right

// As the user really sat (2026-12-24..26), the sideways ones a little less far, the desk forward, and recline back/lower
const Pose kTrue[9] = { { 0.1, 0.0, 0.0, 0.2 }, { -1.7, 0.0, 0.4, -11.7 }, { 2.6, 0.0, 0.6, 12.3 }, { 1.3, 0.5, 8.8, 1.9 },
                        { -0.1, 0.0, 0.0, -0.2 }, { -9.6, 0.0, 1.6, 4.0 }, { 10.4, 0.0, 1.8, -5.6 }, { 2.0, 6.0, 26.0, -3.0 },
                        { 0.4, -7.0, -10.0, 0.5 } };

// Four paths (left speaker to both ears, right speaker to both ears) around a sphere, each with one reflection
// (later: the reflection comes so many ms later, another day)
std::array<std::vector<float>, 4> roomAt (const Pose& p, double later = 0.0)
{
    const double sx = 200.0 * std::sin (25.9 * kPi / 180.0), sz = 200.0 * std::cos (25.9 * kPi / 180.0);
    std::array<std::vector<float>, 4> h;
    for (int spk = 0; spk < 2; ++spk)
    {
        const double side = spk == 0 ? -1.0 : 1.0, dx = side * sx - p.x, dz = sz - p.z, d = std::hypot (dx, dz);
        const double az = std::abs (std::atan2 (dx, dz) * 180.0 / kPi - p.yaw);
        const double shift = -(9.5 / 34300.0) * (std::cos ((100.0 - az) * kPi / 180.0) - std::cos ((100.0 - 25.9) * kPi / 180.0));
        const double at = 120.0 / kFs + (d - 200.0) / 34300.0 + shift;
        for (int ear = 0; ear < 2; ++ear)
        {
            const bool other = ear != spk;
            constexpr int N = 4096;
            std::vector<cd> H ((size_t) N, 0.0);
            for (int k = 0; k <= N / 2; ++k)
            {
                const double w = 2.0 * kPi * k * kFs / N;
                cd v = std::polar (200.0 / d, -w * at);
                if (other && k > 0) v *= sphereGBrownDuda (w, std::clamp (az, 2.0, 85.0), 2.0, 0.095, 10.0);
                v += (other ? 0.22 : 0.24) * std::polar (1.0, -w * (at + later * 1.0e-3 + (other ? 4.35e-3 : 1.38e-3))) / (1.0 + cd (0.0, w / (2.0 * kPi * 3200.0)));
                H[(size_t) k] = v;
            }
            H[(size_t) (N / 2)] = H[(size_t) (N / 2)].real();
            for (int k = 1; k < N / 2; ++k) H[(size_t) (N - k)] = std::conj (H[(size_t) k]);
            fft (H, true);
            auto& out = h[(size_t) (2 * spk + ear)];
            out.resize ((size_t) kTaps);
            for (int i = 0; i < kTaps; ++i) out[(size_t) i] = (float) H[(size_t) i].real();
        }
    }
    return h;
}
} // namespace
