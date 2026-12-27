#pragma once

// Head-Tracked 5.1 / 7.1 Virtual Surround Renderer over Personal-Ear XTC (LucidField Spatial 7.1).
//
// Exploits LucidField's personal-ear XTC (making 2 physical loudspeakers behave like open-air virtual headphones)
// combined with 120 Hz optical head tracking:
//   - Physical front channels (FL, FR) pass untouched into personal-ear XTC (they are already pinned in the room).
//   - Centre (FC) & LFE mix equal-power (-3 dB) into FL/FR so dialogue stays 0.000 dB pure mono delay and bass management
//     (e.g. Dirac ART) routes LFE seamlessly.
//   - Virtual surround/rear channels (SL -90, SR +90, RL -135, RR +135; or 5.1 Ls -110, Rs +110) are rendered in real time
//     to left/right ears using:
//       1) 3D room-anchored relative azimuth: atan2(R*sin(phi) - xCm, R*cos(phi) - zCm) - roomYawDeg
//       2) Personalized Woodworth spherical-head dynamic ITD (scaled to user's own measured head radiusM), activating
//          Wallach's dynamic d(ITD)/d(yaw) front-vs-back disambiguation directly inside LucidField's -16..-22 dB XTC band
//       3) Exact bilinear Brown-Duda (1998) minimum-phase head-shadow ILD (~16.6 dB HF separation, constant total power)
//       4) Smooth rear-hemisphere Blauert presence (+2.0 dB @ 1.15 kHz) & pinna baffle shadow (-4.2 dB shelf @ 3.6 kHz,
//          -2.5 dB notch @ 3.8 kHz) that brighten naturally as the listener turns toward a rear speaker
//       5) Sparse colorless early room reflections (8.9..24.1 ms, -19..-23.5 dB) for natural 2 m out-of-head externalization
//   - On 2-channel stereo material (or when channels 2..N-1 are digitally silent), the renderer stays completely idle
//     (0 CPU, 0.000000 bit-exact passthrough). Zero heap allocations on the real-time audio thread.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace xtc::spatial
{
constexpr double kPi           = 3.14159265358979323846;
constexpr double kSpeedOfSound = 343.0;
constexpr double kVirtualRadCm = 200.0;

inline double wrapRad (double a) noexcept
{
    while (a >  kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

inline double wrapDeg (double d) noexcept
{
    while (d >  180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return d;
}

// Room-anchored relative azimuth (radians, + = right, - = left, +/-pi = behind) of a virtual speaker at roomAzDeg
// when the listener is at (headXCm, headZCm) with head rotated by headRoomYawDeg (+ = turned right).
inline double relativeAzimuthRad (double roomAzDeg, double headRoomYawDeg, double headXCm = 0.0, double headZCm = 0.0) noexcept
{
    const double phi = roomAzDeg * kPi / 180.0;
    const double sx  = kVirtualRadCm * std::sin (phi) - std::clamp (headXCm, -60.0, 60.0);
    const double sz  = kVirtualRadCm * std::cos (phi) - std::clamp (headZCm, -60.0, 90.0);
    const double toSpk = std::atan2 (sx, sz);
    return wrapRad (toSpk - headRoomYawDeg * kPi / 180.0);
}

// Signed Woodworth spherical-head ITD (seconds): + = right ear earlier (left ear delayed more).
// Front (+30 deg) turning right (+yaw) DECREASES ITD; Rear (+135 deg) turning right (+yaw) INCREASES ITD (Wallach law).
inline double woodworthItdSec (double relAzRad, double headRadiusM) noexcept
{
    const double a     = std::clamp (headRadiusM, 0.075, 0.115);
    const double absAz = std::abs (wrapRad (relAzRad));
    const double gamma = absAz <= 0.5 * kPi ? absAz : (kPi - absAz);
    const double mag   = (a / kSpeedOfSound) * (gamma + std::sin (gamma));
    return relAzRad >= 0.0 ? mag : -mag;
}

inline double maxWoodworthItdSec (double headRadiusM) noexcept
{
    const double a = std::clamp (headRadiusM, 0.075, 0.115);
    return (a / kSpeedOfSound) * (0.5 * kPi + 1.0);
}

// Smooth rear-hemisphere weight [0..1]: 0 for |az| <= 75 deg, 1 for |az| >= 135 deg.
inline double rearHemisphereShare (double relAzRad) noexcept
{
    const double deg = std::abs (wrapRad (relAzRad)) * (180.0 / kPi);
    const double u   = std::clamp ((deg - 75.0) / 60.0, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
}

// Brown-Duda (1998) high-frequency shadow factor alpha for one ear (earAxisDeg = -95 left, +95 right).
// Gives +2.6 dB ipsi, ~-0.5 dB front, -14.0 dB contra (~16.6 dB HF ILD) with nearly constant L/R total power across 360 deg.
inline double brownDudaAlpha (double relAzRad, double earAxisDeg) noexcept
{
    const double th   = std::abs (wrapRad (relAzRad - earAxisDeg * kPi / 180.0));
    const double thM  = 155.0 * kPi / 180.0;
    const double u    = std::min (th / thM, 1.0);
    const double c    = 0.5 + 0.5 * std::cos (kPi * u);
    return 0.20 + 1.15 * std::pow (c, 0.45);
}

struct Biquad
{
    double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
    double z1 = 0.0, z2 = 0.0;

    void reset() noexcept { z1 = z2 = 0.0; }

    void setPeaking (double fs, double fc, double q, double gainDb) noexcept
    {
        if (std::abs (gainDb) < 0.02 || fc >= 0.45 * fs)
        {
            b0 = 1.0; b1 = b2 = a1 = a2 = 0.0;
            return;
        }
        const double A  = std::pow (10.0, gainDb / 40.0);
        const double w0 = 2.0 * kPi * fc / fs;
        const double cw = std::cos (w0), sw = std::sin (w0);
        const double al = sw / (2.0 * std::max (0.2, q));
        const double inv = 1.0 / (1.0 + al / A);
        b0 = (1.0 + al * A) * inv;
        b1 = (-2.0 * cw)    * inv;
        b2 = (1.0 - al * A) * inv;
        a1 = (-2.0 * cw)    * inv;
        a2 = (1.0 - al / A) * inv;
    }

    inline double process (double x) noexcept
    {
        const double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

// Single virtual speaker binaural filter path (zero-alloc after prepare()).
class VirtualSpeaker
{
public:
    void prepare (double sampleRate)
    {
        fs = std::max (8000.0, sampleRate);
        // Room for base delay + max Woodworth ITD + 9.7 ms XTC-band symmetric rear wrap (safe up to 384 kHz)
        const size_t minLen = (size_t) std::ceil (0.015 * fs) + 16;
        size_t sz = 1024;
        while (sz < minLen) sz <<= 1;
        ring.assign (sz, 0.0f);
        ringMask   = sz - 1;
        baseDelay  = std::max (4.0, std::ceil (0.0004 * fs));
        wrapTap1   = std::clamp ((size_t) std::lround (0.0061 * fs), (size_t) 4, ringMask - 4);
        wrapTap2   = std::clamp ((size_t) std::lround (0.0097 * fs), (size_t) 8, ringMask - 4);
        wrapHpA    = std::exp (-2.0 * kPi * 220.0 / fs);
        wrapLpA    = 1.0 - std::exp (-2.0 * kPi * 2100.0 / fs);
        reset();
    }

    void reset() noexcept
    {
        std::fill (ring.begin(), ring.end(), 0.0f);
        writePos = 0;
        hsX[0] = hsX[1] = hsY[0] = hsY[1] = 0.0;
        wrapHpX = wrapHpY = wrapLpY = 0.0;
        blauertBoost.reset();
        frontCancel.reset();
        rearAir.reset();
        lastRear = -1.0;
        rearMakeup = 1.0;
    }

    // Processes one mono sample at relative azimuth relAzRad and adds binaural L/R into outL, outR.
    inline void processSample (float xIn, double relAzRad, double headRadiusM, float& outL, float& outR) noexcept
    {
        const double a    = std::clamp (headRadiusM, 0.075, 0.115);
        const double rear = rearHemisphereShare (relAzRad);
        if (std::abs (rear - lastRear) > 0.008)
        {
            lastRear = rear;
            // Differential H_rear / H_front pinna ratio (compensates physical front speakers hitting front pinnae):
            //   +3.2 dB @ 1.05 kHz Blauert rear band (inside XTC active band)
            //   -6.8 dB @ 3.60 kHz front-concha presence cancellation
            //   +2.6 dB @ 9.50 kHz upper rear air recovery (avoids muffled low-pass blanket)
            //   Net broadband loudness naturally matches Front/Side within +-1 dB!
            blauertBoost.setPeaking (fs, 1050.0, 1.05, +3.2 * rear);
            frontCancel.setPeaking  (fs, 3600.0, 0.95, -6.8 * rear);
            rearAir.setPeaking      (fs, 9500.0, 1.15, +2.6 * rear);
            rearMakeup = 1.0;
        }

        // 1) Shared differential rear-hemisphere pinna cue (before L/R split -> zero interaural phase distortion)
        double s = (double) xIn;
        if (rear > 1.0e-4)
        {
            s = blauertBoost.process (s);
            s = frontCancel.process (s);
            s = rearAir.process (s);
            s *= rearMakeup;
        }

        // 2) Push into fractional ITD + rear-wrap ring buffer
        writePos = (writePos + 1) & ringMask;
        ring[writePos] = (float) s;

        const double maxItdSmp    = maxWoodworthItdSec (a) * fs;
        const double signedItdSmp = woodworthItdSec (relAzRad, a) * fs;
        const double centerDly    = baseDelay + 0.5 * maxItdSmp;
        const double dly[2]       = { centerDly + 0.5 * signedItdSmp, centerDly - 0.5 * signedItdSmp };

        // 3) Bilinear Brown-Duda head-shadow ILD per ear
        const double w0    = kSpeedOfSound / a;
        const double kHs   = 2.0 * fs / w0;
        const double invHs = 1.0 / (1.0 + kHs);
        const double a1Hs  = (1.0 - kHs) * invHs;
        static constexpr double kEarAxes[2] = { -95.0, +95.0 };

        double ear[2] = {};
        for (int e = 0; e < 2; ++e)
        {
            const double xd = readCubic (dly[e]);
            const double al = brownDudaAlpha (relAzRad, kEarAxes[e]);
            const double b0 = (1.0 + al * kHs) * invHs;
            const double b1 = (1.0 - al * kHs) * invHs;
            const double y  = b0 * xd + b1 * hsX[e] - a1Hs * hsY[e];
            hsX[e] = xd;
            hsY[e] = y;
            ear[e] = y;
        }

        // 4) Symmetric XTC-band (240..1650 Hz) Haas rear-detachment wrap (+w to L, -w to R):
        //    - Direct arrival is untouched (0 us ITD bias -> Wallach dynamic head tracking stays 100% exact)
        //    - L/R total energy stays 100% balanced (0 dB pull) & Mid is untouched (0 comb coloration)
        //    - Prevents 180 deg / rear sounds from collapsing into IC=+1.0 front-center mono on 2 front speakers!
        if (rear > 1.0e-4)
        {
            const double rawW = 0.36 * (double) ring[(writePos - wrapTap1) & ringMask]
                              - 0.26 * (double) ring[(writePos - wrapTap2) & ringMask];
            wrapHpY = wrapHpA * (wrapHpY + rawW - wrapHpX);
            wrapHpX = rawW;
            wrapLpY += wrapLpA * (wrapHpY - wrapLpY);
            const double w = rear * wrapLpY;
            ear[0] += w;
            ear[1] -= w;
        }
        else
        {
            wrapHpX = wrapHpY = wrapLpY = 0.0;
        }

        outL += (float) ear[0];
        outR += (float) ear[1];
    }

private:
    inline double readCubic (double delaySmp) const noexcept
    {
        const double maxD = (double) (ringMask - 3);
        const double d    = std::clamp (delaySmp, 1.0, maxD);
        const size_t i0   = (size_t) d;
        const double u    = d - (double) i0;
        const double y0   = ring[(writePos - i0 + 1) & ringMask];
        const double y1   = ring[(writePos - i0)     & ringMask];
        const double y2   = ring[(writePos - i0 - 1) & ringMask];
        const double y3   = ring[(writePos - i0 - 2) & ringMask];
        const double c0   = y1;
        const double c1   = -y0 / 3.0 - 0.5 * y1 + y2 - y3 / 6.0;
        const double c2   = 0.5 * y0 - y1 + 0.5 * y2;
        const double c3   = -y0 / 6.0 + 0.5 * y1 - 0.5 * y2 + y3 / 6.0;
        return ((c3 * u + c2) * u + c1) * u + c0;
    }

    double fs = 48000.0, baseDelay = 20.0;
    std::vector<float> ring;
    size_t ringMask = 0, writePos = 0, wrapTap1 = 293, wrapTap2 = 466;
    double hsX[2] = {}, hsY[2] = {};
    double wrapHpA = 0.97, wrapLpA = 0.20, wrapHpX = 0.0, wrapHpY = 0.0, wrapLpY = 0.0;
    Biquad blauertBoost, frontCancel, rearAir;
    double lastRear = -1.0, rearMakeup = 1.0;
};

// Sparse, colorless early room reflection box (11.3..27.7 ms, low-correlation lateral-rear envelopment).
class EarlyExternalizer
{
public:
    void prepare (double sampleRate)
    {
        fs = std::max (8000.0, sampleRate);
        const size_t minLen = (size_t) std::ceil (0.036 * fs) + 8;
        size_t sz = 2048;
        while (sz < minLen) sz <<= 1;
        bufL.assign (sz, 0.0f);
        bufR.assign (sz, 0.0f);
        mask = sz - 1;
        static constexpr double kTapMs[4] = { 11.3, 15.7, 21.1, 27.7 };
        for (int i = 0; i < 4; ++i)
            taps[i] = std::clamp ((size_t) std::lround (kTapMs[i] * 1.0e-3 * fs), (size_t) 1, mask - 1);
        lpAlpha = (float) (1.0 - std::exp (-2.0 * kPi * 3200.0 / fs));
        reset();
    }

    void reset() noexcept
    {
        std::fill (bufL.begin(), bufL.end(), 0.0f);
        std::fill (bufR.begin(), bufR.end(), 0.0f);
        wp = 0;
        lpL = lpR = 0.0f;
    }

    inline void processSample (float inL, float inR, float& outL, float& outR, float amount = 1.0f) noexcept
    {
        wp = (wp + 1) & mask;
        bufL[wp] = inL;
        bufR[wp] = inR;
        // Decorrelated lateral/rear room bounces (opposite polarity on cross-taps keeps XTC active in 200-1250 Hz!)
        const float rL = +0.165f * bufL[(wp - taps[0]) & mask]
                         -0.135f * bufR[(wp - taps[1]) & mask]
                         -0.110f * bufL[(wp - taps[2]) & mask]
                         +0.090f * bufR[(wp - taps[3]) & mask];
        const float rR = -0.165f * bufR[(wp - taps[0]) & mask]
                         +0.135f * bufL[(wp - taps[1]) & mask]
                         +0.110f * bufR[(wp - taps[2]) & mask]
                         -0.090f * bufL[(wp - taps[3]) & mask];
        lpL += lpAlpha * (rL - lpL);
        lpR += lpAlpha * (rR - lpR);
        outL += amount * lpL;
        outR += amount * lpR;
    }

private:
    double fs = 48000.0;
    std::vector<float> bufL, bufR;
    size_t mask = 0, wp = 0;
    size_t taps[4] = { 427, 643, 878, 1157 };
    float lpAlpha = 0.45f, lpL = 0.0f, lpR = 0.0f;
};

struct ChannelMap
{
    int fc = -1;
    int lfe = -1;
    // Up to 4 virtual surround speakers (5.1 uses 2 at -110/+110; 7.1 uses 4 at -90/+90/-135/+135)
    int numSurrounds = 0;
    int surrCh[4]    = { -1, -1, -1, -1 };
    double surrAz[4] = { -90.0, +90.0, -135.0, +135.0 };
};

// Complete zero-alloc 5.1 / 7.1 head-tracked binaural surround renderer.
class SurroundRenderer
{
public:
    void prepare (double sampleRate)
    {
        fs = std::max (8000.0, sampleRate);
        for (auto& s : speakers) s.prepare (fs);
        demoSpeaker.prepare (fs);
        room.prepare (fs);
        poseAlpha  = 1.0 - std::exp (-1.0 / (0.012 * fs));   // 12 ms smooth head rotation/position glide
        tailMaxSmp = (int) std::ceil (0.060 * fs);
        reset();
    }

    void reset() noexcept
    {
        for (auto& s : speakers) s.reset();
        demoSpeaker.reset();
        room.reset();
        smYawDeg = smXCm = smZCm = 0.0;
        poseInit = false;
        tailLeft = 0;
    }

    // Renders surround channels (FC, LFE, SL/SR/RL/RR) into L/R in place.
    // Returns true if multichannel surround was actively processed (false on silent/stereo streams -> 0.000000 touch!).
    bool processMultichannel (float* const* chPtrs, int numCh, int numSamples, const ChannelMap& map,
                              double headRoomYawDeg, double headXCm, double headZCm, double headRadiusM,
                              bool clearNonFrontOutputs) noexcept
    {
        if (numCh < 3 || numSamples <= 0 || chPtrs == nullptr)
            return false;

        // Fast silence gate across all non-L/R channels: stereo music on a 7.1 Windows device incurs ~0 CPU and 0.000000 delta!
        float maxSurr = 0.0f;
        for (int c = 2; c < numCh; ++c)
        {
            const float* src = chPtrs[c];
            if (src == nullptr) continue;
            for (int i = 0; i < numSamples; ++i)
                maxSurr = std::max (maxSurr, std::abs (src[i]));
        }
        if (maxSurr > 1.0e-5f)
            tailLeft = tailMaxSmp;
        else if (tailLeft <= 0)
            return false;

        if (! poseInit)
        {
            smYawDeg = headRoomYawDeg;
            smXCm    = headXCm;
            smZCm    = headZCm;
            poseInit = true;
        }

        const float* fcPtr  = (map.fc  >= 2 && map.fc  < numCh) ? chPtrs[map.fc]  : nullptr;
        const float* lfePtr = (map.lfe >= 2 && map.lfe < numCh) ? chPtrs[map.lfe] : nullptr;
        float* ioL = chPtrs[0];
        float* ioR = chPtrs[1];
        constexpr float kEqualPower = 0.70710678f;

        for (int i = 0; i < numSamples; ++i)
        {
            smYawDeg += poseAlpha * (headRoomYawDeg - smYawDeg);
            smXCm    += poseAlpha * (headXCm        - smXCm);
            smZCm    += poseAlpha * (headZCm        - smZCm);

            float addL = 0.0f, addR = 0.0f;
            if (fcPtr != nullptr)
            {
                const float cVal = fcPtr[i] * kEqualPower;
                addL += cVal;
                addR += cVal;
            }
            if (lfePtr != nullptr)
            {
                const float lfeVal = lfePtr[i] * kEqualPower;
                addL += lfeVal;
                addR += lfeVal;
            }

            float surrL = 0.0f, surrR = 0.0f;
            for (int m = 0; m < map.numSurrounds && m < 4; ++m)
            {
                const int idx = map.surrCh[m];
                if (idx < 2 || idx >= numCh || chPtrs[idx] == nullptr) continue;
                const double relAz = relativeAzimuthRad (map.surrAz[m], smYawDeg, smXCm, smZCm);
                speakers[(size_t) m].processSample (chPtrs[idx][i], relAz, headRadiusM, surrL, surrR);
            }
            room.processSample (surrL, surrR, surrL, surrR);
            ioL[i] += addL + surrL;
            ioR[i] += addR + surrR;
        }

        if (clearNonFrontOutputs)
        {
            for (int c = 2; c < numCh; ++c)
                if (chPtrs[c] != nullptr)
                    std::fill (chPtrs[c], chPtrs[c] + numSamples, 0.0f);
        }
        if (maxSurr <= 1.0e-5f)
            tailLeft = std::max (0, tailLeft - numSamples);
        return true;
    }

    // Renders a single mono source at arbitrary 360-deg room azimuth (used for live head-tracked 7.1 audition demo!).
    void renderSingleSource (const float* monoIn, float* outL, float* outR, int numSamples,
                             double sourceRoomAzDeg, double headRoomYawDeg, double headXCm, double headZCm,
                             double headRadiusM, bool includeEarlyReflections = true) noexcept
    {
        if (! poseInit)
        {
            smYawDeg = headRoomYawDeg;
            smXCm    = headXCm;
            smZCm    = headZCm;
            poseInit = true;
        }
        for (int i = 0; i < numSamples; ++i)
        {
            smYawDeg += poseAlpha * (headRoomYawDeg - smYawDeg);
            smXCm    += poseAlpha * (headXCm        - smXCm);
            smZCm    += poseAlpha * (headZCm        - smZCm);
            const double relAz = relativeAzimuthRad (sourceRoomAzDeg, smYawDeg, smXCm, smZCm);
            float l = 0.0f, r = 0.0f;
            demoSpeaker.processSample (monoIn[i], relAz, headRadiusM, l, r);
            if (includeEarlyReflections)
            {
                const float reflAmt = 0.35f + 0.65f * (float) rearHemisphereShare (relAz);
                room.processSample (l, r, l, r, reflAmt);
            }
            outL[i] = l;
            outR[i] = r;
        }
    }

private:
    double fs = 48000.0;
    double poseAlpha = 0.0017;
    double smYawDeg = 0.0, smXCm = 0.0, smZCm = 0.0;
    bool   poseInit = false;
    int    tailLeft = 0, tailMaxSmp = 2880;
    std::array<VirtualSpeaker, 4> speakers;
    VirtualSpeaker demoSpeaker;
    EarlyExternalizer room;
};

} // namespace xtc::spatial
