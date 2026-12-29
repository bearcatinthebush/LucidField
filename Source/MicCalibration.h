#pragma once

// LucidField — Dual Left/Right In-Ear Microphone Calibration Engine (header-only, JUCE-free).
//
// Supports standard REW / Dayton / UMIK / Cross-Spectrum / Soundman / FRD calibration files:
//   - Tabular rows of "freqHz  magDb  [phaseDeg]" separated by whitespace, tab, comma, or semicolon
//   - UTF-8 BOM & CRLF tolerant; skips '#', '*', ';', '//', '"' comments and non-numeric header lines
//   - Standard acoustics sign convention: table gives the microphone's measured sensitivity M(f) in dB
//     (e.g. -3.0 dB @ 30 Hz means the mic is 3 dB weak there -> compensation applies +3.0 dB)
//   - Causal minimum-phase inverse constructed via real-cepstrum Hilbert transform (zero pre-ringing,
//     preserves direct-sound arrival causality); optional measured phase column applied directly if present
//   - Independent Left (ch 0) and Right (ch 1) calibration files, persisted in %ProgramData%\LucidField\
//     with cross-session DACL permissions so Editor.exe and AUDIODG.EXE stay seamlessly in sync.

#include "XtcDesign.h"
#include "HeadTrackBridge.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace xtc::miccal
{

struct MicCalCurve
{
    bool        valid    = false;
    bool        hasPhase = false;
    std::string name;
    uint64_t    hash     = 0;
    double      minHz    = 0.0;
    double      maxHz    = 0.0;
    double      minDb    = 0.0;
    double      maxDb    = 0.0;
    std::vector<double> freqHz;
    std::vector<double> magDb;
    std::vector<double> phaseDeg;

    void clear()
    {
        *this = MicCalCurve {};
    }

    static uint64_t fnv1a64 (const void* ptr, size_t len, uint64_t seed = 14695981039346656037ULL) noexcept
    {
        const auto* p = static_cast<const uint8_t*> (ptr);
        uint64_t h = seed;
        for (size_t i = 0; i < len; ++i)
        {
            h ^= (uint64_t) p[i];
            h *= 1099511628211ULL;
        }
        return h;
    }

    // Parses a calibration file's UTF-8/ASCII text. Returns true when >= 3 valid points span >= 1 octave.
    bool parseFromText (const std::string& rawText, const std::string& displayName = {}, std::string* outErr = nullptr)
    {
        clear();
        if (rawText.empty())
        {
            if (outErr) *outErr = "칼리브레이션 파일이 비어 있어요.";
            return false;
        }

        // Strip UTF-8 BOM if present
        size_t startPos = 0;
        if (rawText.size() >= 3
            && (unsigned char) rawText[0] == 0xEF
            && (unsigned char) rawText[1] == 0xBB
            && (unsigned char) rawText[2] == 0xBF)
            startPos = 3;

        struct Row { double f, m, ph; bool hasPh; };
        std::vector<Row> rows;
        rows.reserve (256);

        std::istringstream in (rawText.substr (startPos));
        std::string line;
        while (std::getline (in, line))
        {
            if (! line.empty() && line.back() == '\r') line.pop_back();
            size_t p = 0;
            while (p < line.size() && (line[p] == ' ' || line[p] == '\t')) ++p;
            if (p >= line.size()) continue;
            const char c0 = line[p];
            if (c0 == '#' || c0 == '*' || c0 == ';' || c0 == '"' || (c0 == '/' && p + 1 < line.size() && line[p + 1] == '/'))
                continue;
            // Must begin with a digit, '+', '-', or '.'
            if (! ((c0 >= '0' && c0 <= '9') || c0 == '+' || c0 == '-' || c0 == '.'))
                continue;

            // Replace commas / semicolons with spaces for universal CSV/TSV/space parsing
            std::string clean = line.substr (p);
            for (char& ch : clean)
                if (ch == ',' || ch == ';' || ch == '\t') ch = ' ';

            std::istringstream ls (clean);
            double f = 0.0, m = 0.0, ph = 0.0;
            if (! (ls >> f >> m)) continue;
            if (! std::isfinite (f) || ! std::isfinite (m)) continue;
            if (f < 1.0 || f > 120000.0 || m < -80.0 || m > 160.0) continue;

            bool gotPh = false;
            if (ls >> ph && std::isfinite (ph) && std::abs (ph) <= 7200.0)
                gotPh = true;
            rows.push_back ({ f, m, gotPh ? ph : 0.0, gotPh });
        }

        if (rows.size() < 3)
        {
            if (outErr) *outErr = "유효한 주파수-감도(Hz, dB) 데이터를 3개 이상 찾지 못했어요.";
            return false;
        }

        std::sort (rows.begin(), rows.end(), [] (const Row& a, const Row& b) { return a.f < b.f; });

        // Merge duplicate frequencies (within 0.01%)
        std::vector<Row> merged;
        merged.reserve (rows.size());
        for (const auto& r : rows)
        {
            if (! merged.empty() && std::abs (r.f - merged.back().f) <= 1.0e-4 * std::max (1.0, r.f))
            {
                merged.back().m = 0.5 * (merged.back().m + r.m);
                if (r.hasPh && merged.back().hasPh)
                    merged.back().ph = 0.5 * (merged.back().ph + r.ph);
            }
            else
            {
                merged.push_back (r);
            }
        }

        if (merged.size() < 3 || merged.back().f < merged.front().f * 2.0)
        {
            if (outErr) *outErr = "칼리브레이션 주파수 범위가 너무 좁아요(최소 1옥타브 이상 필요).";
            return false;
        }

        // Check if values are absolute SPL (e.g. +70..+100 dB) vs relative sensitivity around 0 dB.
        // Only remove a huge absolute offset (> 18 dB at 400..2000 Hz) so genuine relative L/R capsule
        // sensitivity differences (e.g. -1.5 dB vs +0.3 dB) are faithfully preserved!
        double midSum = 0.0; int midCnt = 0;
        for (const auto& r : merged)
            if (r.f >= 400.0 && r.f <= 2000.0) { midSum += r.m; ++midCnt; }
        if (midCnt == 0)
            for (const auto& r : merged) { midSum += r.m; ++midCnt; }
        const double midMean = midSum / (double) std::max (1, midCnt);
        const double absOff  = (std::abs (midMean) > 18.0) ? midMean : 0.0;

        int phCount = 0;
        double phMin = 1e9, phMax = -1e9;
        freqHz.reserve (merged.size());
        magDb.reserve (merged.size());
        phaseDeg.reserve (merged.size());
        minDb = 1e9;
        maxDb = -1e9;
        for (const auto& r : merged)
        {
            const double mRel = std::clamp (r.m - absOff, -24.0, 24.0);
            freqHz.push_back (r.f);
            magDb.push_back (mRel);
            phaseDeg.push_back (r.hasPh ? r.ph : 0.0);
            minDb = std::min (minDb, mRel);
            maxDb = std::max (maxDb, mRel);
            if (r.hasPh)
            {
                ++phCount;
                phMin = std::min (phMin, r.ph);
                phMax = std::max (phMax, r.ph);
            }
        }

        hasPhase = (phCount >= (int) (merged.size() * 8 / 10)) && ((phMax - phMin) > 0.5);
        minHz    = freqHz.front();
        maxHz    = freqHz.back();
        name     = displayName;
        valid    = true;

        uint64_t h = 14695981039346656037ULL;
        h = fnv1a64 (freqHz.data(), freqHz.size() * sizeof (double), h);
        h = fnv1a64 (magDb.data(),  magDb.size()  * sizeof (double), h);
        if (hasPhase)
            h = fnv1a64 (phaseDeg.data(), phaseDeg.size() * sizeof (double), h);
        hash = h;
        return true;
    }

    // Log2-frequency piecewise linear interpolation with flat edge hold outside [minHz, maxHz]
    double evalMagDb (double fHz) const noexcept
    {
        if (! valid || freqHz.empty()) return 0.0;
        if (fHz <= freqHz.front()) return magDb.front();
        if (fHz >= freqHz.back())  return magDb.back();
        auto it = std::lower_bound (freqHz.begin(), freqHz.end(), fHz);
        if (it == freqHz.begin()) return magDb.front();
        if (it == freqHz.end())   return magDb.back();
        const size_t i1 = (size_t) (it - freqHz.begin());
        const size_t i0 = i1 - 1;
        const double u0 = std::log2 (freqHz[i0]);
        const double u1 = std::log2 (freqHz[i1]);
        const double t  = (u1 > u0 + 1.0e-12) ? std::clamp ((std::log2 (fHz) - u0) / (u1 - u0), 0.0, 1.0) : 0.0;
        return magDb[i0] * (1.0 - t) + magDb[i1] * t;
    }

    double evalPhaseDeg (double fHz) const noexcept
    {
        if (! valid || ! hasPhase || freqHz.empty()) return 0.0;
        if (fHz <= freqHz.front()) return phaseDeg.front();
        if (fHz >= freqHz.back())  return phaseDeg.back();
        auto it = std::lower_bound (freqHz.begin(), freqHz.end(), fHz);
        if (it == freqHz.begin()) return phaseDeg.front();
        if (it == freqHz.end())   return phaseDeg.back();
        const size_t i1 = (size_t) (it - freqHz.begin());
        const size_t i0 = i1 - 1;
        const double u0 = std::log2 (freqHz[i0]);
        const double u1 = std::log2 (freqHz[i1]);
        const double t  = (u1 > u0 + 1.0e-12) ? std::clamp ((std::log2 (fHz) - u0) / (u1 - u0), 0.0, 1.0) : 0.0;
        return phaseDeg[i0] * (1.0 - t) + phaseDeg[i1] * t;
    }

    // Compensation gain in dB (-M(f)): clamped safely to [-18, +18] dB with subsonic (<18 Hz) boost guard
    double evalInverseGainDb (double fHz) const noexcept
    {
        if (! valid) return 0.0;
        double g = std::clamp (-evalMagDb (std::max (fHz, 1.0)), -18.0, 18.0);
        if (fHz < 18.0 && g > 0.0)
        {
            const double w = octaveRamp (std::max (fHz, 1.0), 8.0, 18.0);
            g *= w;
        }
        return g;
    }

    // Builds causal minimum-phase inverse spectrum H_inv[0..N-1] (Hermitian symmetric, length N power of 2).
    // If the calibration file includes explicit phase data, applies exact (-magDb, -phaseDeg) instead.
    void buildInverseSpectrum (size_t N, double fs, std::vector<cd>& outInv) const
    {
        outInv.assign (N, cd (1.0, 0.0));
        if (! valid || N < 64 || fs < 8000.0) return;

        const size_t H = N / 2 + 1;
        const double binHz = fs / (double) N;
        const double dbToLn = std::log (10.0) / 20.0;

        if (hasPhase)
        {
            outInv[0] = cd (std::pow (10.0, evalInverseGainDb (binHz) / 20.0), 0.0);
            for (size_t k = 1; k < H - 1; ++k)
            {
                const double f   = (double) k * binHz;
                const double mag = std::pow (10.0, evalInverseGainDb (f) / 20.0);
                // Smoothly taper phase near DC (<15 Hz) and Nyquist (>0.47*fs) for real impulse symmetry
                const double phW = octaveRamp (f, 10.0, 18.0) * (1.0 - octaveRamp (f, 0.45 * fs, 0.49 * fs));
                const double ph  = -evalPhaseDeg (f) * (kPi / 180.0) * phW;
                outInv[k]        = std::polar (mag, ph);
                outInv[N - k]    = std::conj (outInv[k]);
            }
            outInv[H - 1] = cd (std::pow (10.0, evalInverseGainDb (0.5 * fs) / 20.0), 0.0);
            return;
        }

        // Real-cepstrum Hilbert transform -> strictly causal minimum-phase inverse (zero pre-ringing!)
        std::vector<cd> logM (N, 0.0);
        logM[0] = evalInverseGainDb (binHz) * dbToLn;
        for (size_t k = 1; k < H - 1; ++k)
        {
            const double lm = evalInverseGainDb ((double) k * binHz) * dbToLn;
            logM[k]     = lm;
            logM[N - k] = lm;
        }
        logM[H - 1] = evalInverseGainDb (0.5 * fs) * dbToLn;

        fft (logM, true);
        for (size_t n = 1; n < N / 2; ++n) logM[n] *= 2.0;
        for (size_t n = N / 2 + 1; n < N; ++n) logM[n] = 0.0;
        fft (logM, false);

        for (size_t k = 0; k < N; ++k)
            outInv[k] = std::exp (logM[k]);
    }

    // Applies causal minimum-phase inverse to an impulse response in-place (zero wrap-around, zero pre-ringing).
    void applyToIrInPlace (std::vector<double>& ir, double fs) const
    {
        if (! valid || ir.empty() || fs < 8000.0) return;
        size_t N = 4096;
        const size_t need = ir.size() + (size_t) std::lround (0.08 * fs);
        while (N < need) N <<= 1;
        std::vector<cd> inv;
        buildInverseSpectrum (N, fs, inv);
        std::vector<cd> X (N, 0.0);
        for (size_t i = 0; i < ir.size(); ++i) X[i] = ir[i];
        fft (X, false);
        for (size_t k = 0; k < N; ++k) X[k] *= inv[k];
        fft (X, true);
        for (size_t i = 0; i < ir.size(); ++i) ir[i] = X[i].real();
    }

    void applyToIrInPlace (std::vector<float>& ir, double fs) const
    {
        if (! valid || ir.empty() || fs < 8000.0) return;
        std::vector<double> tmp (ir.size());
        for (size_t i = 0; i < ir.size(); ++i) tmp[i] = (double) ir[i];
        applyToIrInPlace (tmp, fs);
        for (size_t i = 0; i < ir.size(); ++i) ir[i] = (float) tmp[i];
    }

    // Compact UI summary e.g. "20–20k Hz (-2.4..+1.8 dB)"
    std::string rangeSummary() const
    {
        if (! valid) return {};
        char buf[96] = {};
        if (maxHz >= 1000.0)
            std::snprintf (buf, sizeof (buf), "%.0f–%.1fk Hz (%+.1f..%+.1f dB)", minHz, maxHz * 0.001, minDb, maxDb);
        else
            std::snprintf (buf, sizeof (buf), "%.0f–%.0f Hz (%+.1f..%+.1f dB)", minHz, maxHz, minDb, maxDb);
        return std::string (buf);
    }
};

struct DualMicCal
{
    MicCalCurve left;
    MicCalCurve right;

    bool anyValid()  const noexcept { return left.valid || right.valid; }
    bool bothValid() const noexcept { return left.valid && right.valid; }
    uint32_t mask()  const noexcept { return (left.valid ? 1u : 0u) | (right.valid ? 2u : 0u); }
    uint64_t hashL() const noexcept { return left.valid  ? left.hash  : 0ULL; }
    uint64_t hashR() const noexcept { return right.valid ? right.hash : 0ULL; }

    const MicCalCurve* forEar (int earIdx) const noexcept
    {
        if (earIdx == 0) return left.valid  ? &left  : nullptr;
        if (earIdx == 1) return right.valid ? &right : nullptr;
        return nullptr;
    }

    // Applies L mic cal to Left-ear paths (h[0]=LL, h[2]=LR) and R mic cal to Right-ear paths (h[1]=RL, h[3]=RR).
    void applyToFrontResponses (std::vector<FrontResponses>& irSet, double fs) const
    {
        if (! anyValid() || irSet.empty() || fs < 8000.0) return;
        // Precompute inverse spectra once per FFT size for fast multi-sitting calibration
        size_t maxLen = 0;
        for (const auto& fr : irSet)
            for (int q = 0; q < 4; ++q)
                maxLen = std::max (maxLen, fr.h[(size_t) q].size());
        if (maxLen == 0) return;
        size_t N = 4096;
        const size_t need = maxLen + (size_t) std::lround (0.08 * fs);
        while (N < need) N <<= 1;

        std::vector<cd> invL, invR;
        if (left.valid)  left.buildInverseSpectrum  (N, fs, invL);
        if (right.valid) right.buildInverseSpectrum (N, fs, invR);

        std::vector<cd> X (N, 0.0);
        auto applyOne = [&] (std::vector<float>& h, const std::vector<cd>& inv)
        {
            if (h.empty() || inv.empty()) return;
            std::fill (X.begin(), X.end(), cd (0.0, 0.0));
            for (size_t i = 0; i < h.size(); ++i) X[i] = (double) h[i];
            fft (X, false);
            for (size_t k = 0; k < N; ++k) X[k] *= inv[k];
            fft (X, true);
            for (size_t i = 0; i < h.size(); ++i) h[i] = (float) X[i].real();
        };
        for (auto& fr : irSet)
        {
            if (left.valid)  { applyOne (fr.h[0], invL); applyOne (fr.h[2], invL); }
            if (right.valid) { applyOne (fr.h[1], invR); applyOne (fr.h[3], invR); }
        }
    }
};

//------------------------------------------------------------------------------
// Shared %ProgramData%\LucidField\ persistence (cross-session DACL safe for Editor.exe & AUDIODG.EXE)
inline constexpr const char* kMicCalMetaFile  = "LucidField-miccal.cfg";
inline constexpr const char* kMicCalLeftFile  = "LucidField-miccal-L.cal";
inline constexpr const char* kMicCalRightFile = "LucidField-miccal-R.cal";

inline std::string joinPath (const std::string& dir, const char* file)
{
    if (dir.empty()) return std::string (file);
    const char back = dir.back();
    if (back == '\\' || back == '/') return dir + file;
    return dir + "\\" + file;
}

inline bool loadDualMicCal (const std::string& sigDirUtf8, DualMicCal& out)
{
    out = DualMicCal {};
    if (sigDirUtf8.empty()) return false;

    std::string metaText;
    std::string nameL, nameR;
    bool activeL = false, activeR = false;
    if (xtc::ht::readTextFileResilient (joinPath (sigDirUtf8, kMicCalMetaFile), metaText))
    {
        std::istringstream in (metaText);
        std::string line;
        while (std::getline (in, line))
        {
            if (! line.empty() && line.back() == '\r') line.pop_back();
            const size_t eq = line.find ('=');
            if (eq == std::string::npos) continue;
            const std::string k = line.substr (0, eq);
            const std::string v = line.substr (eq + 1);
            if      (k == "left_active")  activeL = (v == "1");
            else if (k == "right_active") activeR = (v == "1");
            else if (k == "left_name")    nameL   = v;
            else if (k == "right_name")   nameR   = v;
        }
    }

    if (activeL)
    {
        std::string txtL;
        if (xtc::ht::readTextFileResilient (joinPath (sigDirUtf8, kMicCalLeftFile), txtL))
            out.left.parseFromText (txtL, nameL.empty() ? "L.cal" : nameL);
    }
    if (activeR)
    {
        std::string txtR;
        if (xtc::ht::readTextFileResilient (joinPath (sigDirUtf8, kMicCalRightFile), txtR))
            out.right.parseFromText (txtR, nameR.empty() ? "R.cal" : nameR);
    }
    return out.anyValid();
}

inline bool saveMicCalMeta (const std::string& sigDirUtf8,
                            bool activeL, const std::string& nameL,
                            bool activeR, const std::string& nameR)
{
    auto cleanVal = [] (std::string s)
    {
        for (char& c : s)
            if (c == '\r' || c == '\n') c = ' ';
        return s;
    };
    std::ostringstream o;
    o << "left_active="  << (activeL ? 1 : 0) << "\n"
      << "left_name="    << cleanVal (nameL)  << "\n"
      << "right_active=" << (activeR ? 1 : 0) << "\n"
      << "right_name="   << cleanVal (nameR)  << "\n";
    const std::string body = o.str();
    return xtc::ht::writeBytesResilient (joinPath (sigDirUtf8, kMicCalMetaFile), body.data(), body.size());
}

inline bool saveDualMicCalChannel (const std::string& sigDirUtf8, bool isRight,
                                   const std::string& rawText, const std::string& displayName,
                                   std::string* outErr = nullptr)
{
    MicCalCurve test;
    if (! test.parseFromText (rawText, displayName, outErr))
        return false;

    DualMicCal cur;
    loadDualMicCal (sigDirUtf8, cur);

    const std::string dstPath = joinPath (sigDirUtf8, isRight ? kMicCalRightFile : kMicCalLeftFile);
    if (! xtc::ht::writeBytesResilient (dstPath, rawText.data(), rawText.size()))
    {
        if (outErr) *outErr = "칼리브레이션 파일을 저장하지 못했어요.";
        return false;
    }

    const bool actL = isRight ? cur.left.valid  : true;
    const bool actR = isRight ? true            : cur.right.valid;
    const std::string nmL = isRight ? cur.left.name  : displayName;
    const std::string nmR = isRight ? displayName    : cur.right.name;
    return saveMicCalMeta (sigDirUtf8, actL, nmL, actR, nmR);
}

inline bool clearDualMicCalChannel (const std::string& sigDirUtf8, bool isRight)
{
    DualMicCal cur;
    loadDualMicCal (sigDirUtf8, cur);
    const bool actL = isRight ? cur.left.valid  : false;
    const bool actR = isRight ? false           : cur.right.valid;
    const std::string nmL = isRight ? cur.left.name  : std::string {};
    const std::string nmR = isRight ? std::string {} : cur.right.name;
    return saveMicCalMeta (sigDirUtf8, actL, nmL, actR, nmR);
}

} // namespace xtc::miccal
