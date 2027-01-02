#pragma once

// LucidField — Dual Left/Right In-Ear Microphone Calibration Engine (header-only, JUCE-free).
//
// Supports standard REW / Dayton / UMIK / Cross-Spectrum / Soundman / FRD calibration files:
//   - Tabular rows of "freqHz  magDb  [phaseDeg]" separated by whitespace, tab, comma, or semicolon; decimal commas where the
//     numbers are separated by something else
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
#include <charconv>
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

    // "20 -1,3" comes from a country where a comma stands before the decimals. It does only if every comma of the line stands between
    // two digits, something else parts the numbers, and there is no point: "20,-1,3" are three numbers
    static void pointsForCommas (std::string& line)
    {
        const auto digit = [&] (size_t i) { return i < line.size() && line[i] >= '0' && line[i] <= '9'; };
        const size_t from = line.find_first_not_of (" \t;"), to = line.find_last_not_of (" \t;");
        if (from == std::string::npos || line.find ('.') != std::string::npos || line.find_first_of (" \t;", from) > to)
            return;
        for (size_t i = from; i <= to; ++i)
            if (line[i] == ',' && ! (i > 0 && digit (i - 1) && digit (i + 1)))
                return;
        std::replace (line.begin(), line.end(), ',', '.');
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

        auto parseDoubleStrict = [] (const std::string& tok, double& outVal) -> bool
        {
            // Not strtod: its decimal point is the one of the host's language, and where that is a comma every file would be refused
            const char* p = tok.data();
            const char* e = p + tok.size();
            if (p != e && *p == '+')
            {
                ++p;                                        // from_chars does not know it
                if (p != e && *p == '-') return false;
            }
            double v = 0.0;
            const auto got = std::from_chars (p, e, v);
            if (got.ec != std::errc() || got.ptr != e || ! std::isfinite (v))
                return false;
            outVal = v;
            return true;
        };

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

            // Comments at the end of the line
            for (size_t c = p; c < line.size(); ++c)
                if (line[c] == '#' || (line[c] == '/' && c + 1 < line.size() && line[c + 1] == '/')) { line.resize (c); break; }
            pointsForCommas (line);

            // Strict tokenization on whitespace / comma / semicolon.
            // Rejects unprefixed date/range headers like "2026-12-29" or "20-20k Hz" that stream >> would misparse.
            std::vector<std::string> toks;
            toks.reserve (4);
            size_t i = p;
            while (i < line.size())
            {
                while (i < line.size() && (line[i] == ' ' || line[i] == '\t' || line[i] == ',' || line[i] == ';')) ++i;
                if (i >= line.size()) break;
                const size_t start = i;
                while (i < line.size() && line[i] != ' ' && line[i] != '\t' && line[i] != ',' && line[i] != ';') ++i;
                toks.emplace_back (line.substr (start, i - start));
                if (toks.size() > 3) break;
            }
            if (toks.size() < 2 || toks.size() > 3) continue;

            double f = 0.0, m = 0.0, ph = 0.0;
            if (! parseDoubleStrict (toks[0], f) || ! parseDoubleStrict (toks[1], m))
                continue;
            if (f < 1.0 || f > 120000.0 || m < -80.0 || m > 160.0)
                continue;

            bool gotPh = false;
            if (toks.size() == 3)
            {
                if (! parseDoubleStrict (toks[2], ph) || std::abs (ph) > 7200.0)
                    continue;
                gotPh = true;
            }
            rows.push_back ({ f, m, gotPh ? ph : 0.0, gotPh });
        }

        if (rows.size() < 3)
        {
            if (outErr) *outErr = "유효한 주파수-감도(Hz, dB) 데이터를 3개 이상 찾지 못했어요.";
            return false;
        }

        std::sort (rows.begin(), rows.end(), [] (const Row& a, const Row& b) { return a.f < b.f; });

        // Merge duplicate frequencies (within 0.01%) using exact arithmetic mean (no last-row bias)
        // and circular-safe phase averaging relative to the first phase sample in each bucket.
        std::vector<Row> merged;
        merged.reserve (rows.size());
        for (size_t idx = 0; idx < rows.size(); )
        {
            const double fRef = rows[idx].f;
            double mSum = rows[idx].m;
            int    mCnt = 1;
            double phRef = 0.0, phSum = 0.0;
            int    phCnt = 0;
            if (rows[idx].hasPh) { phRef = rows[idx].ph; phSum = rows[idx].ph; phCnt = 1; }
            size_t j = idx + 1;
            while (j < rows.size() && std::abs (rows[j].f - fRef) <= 1.0e-4 * std::max (1.0, rows[j].f))
            {
                mSum += rows[j].m;
                ++mCnt;
                if (rows[j].hasPh)
                {
                    if (phCnt == 0) { phRef = rows[j].ph; phSum = rows[j].ph; phCnt = 1; }
                    else            { phSum += phRef + std::remainder (rows[j].ph - phRef, 360.0); ++phCnt; }
                }
                ++j;
            }
            merged.push_back ({ fRef, mSum / (double) mCnt, phCnt > 0 ? (phSum / (double) phCnt) : 0.0, phCnt > 0 });
            idx = j;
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

        // Continuously unwrap measured phase across valid phase rows and interpolate any sparse missing-phase rows
        // in log2-frequency so wrapped +-180 deg jumps never invert at 0 deg and missing rows never spike to 0 deg.
        int phCount = 0;
        std::vector<size_t> validPhIdx;
        validPhIdx.reserve (merged.size());
        for (size_t k = 0; k < merged.size(); ++k)
            if (merged[k].hasPh) { ++phCount; validPhIdx.push_back (k); }

        std::vector<double> unwrappedPh (merged.size(), 0.0);
        double phMin = 1e9, phMax = -1e9;
        if (! validPhIdx.empty())
        {
            unwrappedPh[validPhIdx[0]] = merged[validPhIdx[0]].ph;
            phMin = phMax = unwrappedPh[validPhIdx[0]];
            for (size_t v = 1; v < validPhIdx.size(); ++v)
            {
                const size_t iPrev = validPhIdx[v - 1];
                const size_t iCur  = validPhIdx[v];
                const double prev  = unwrappedPh[iPrev];
                const double cur   = prev + std::remainder (merged[iCur].ph - prev, 360.0);
                unwrappedPh[iCur]  = cur;
                phMin = std::min (phMin, cur);
                phMax = std::max (phMax, cur);
            }
            // Fill any sparse missing-phase rows by log2-freq interpolation between nearest valid neighbors
            for (size_t k = 0; k < validPhIdx.front(); ++k)
                unwrappedPh[k] = unwrappedPh[validPhIdx.front()];
            for (size_t v = 0; v + 1 < validPhIdx.size(); ++v)
            {
                const size_t i0 = validPhIdx[v];
                const size_t i1 = validPhIdx[v + 1];
                if (i1 <= i0 + 1) continue;
                const double u0 = std::log2 (merged[i0].f);
                const double u1 = std::log2 (merged[i1].f);
                for (size_t k = i0 + 1; k < i1; ++k)
                {
                    const double t = (u1 > u0 + 1.0e-12)
                                   ? std::clamp ((std::log2 (merged[k].f) - u0) / (u1 - u0), 0.0, 1.0)
                                   : 0.0;
                    unwrappedPh[k] = unwrappedPh[i0] * (1.0 - t) + unwrappedPh[i1] * t;
                }
            }
            for (size_t k = validPhIdx.back() + 1; k < merged.size(); ++k)
                unwrappedPh[k] = unwrappedPh[validPhIdx.back()];
        }

        freqHz.reserve (merged.size());
        magDb.reserve (merged.size());
        phaseDeg.reserve (merged.size());
        minDb = 1e9;
        maxDb = -1e9;
        for (size_t k = 0; k < merged.size(); ++k)
        {
            const auto& r = merged[k];
            const double mRel = std::clamp (r.m - absOff, -24.0, 24.0);
            freqHz.push_back (r.f);
            magDb.push_back (mRel);
            phaseDeg.push_back (unwrappedPh[k]);
            minDb = std::min (minDb, mRel);
            maxDb = std::max (maxDb, mRel);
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

    // Compensation gain in dB (-M(f)): clamped safely to [-18, +18] dB with subsonic (<18 Hz) and
    // ultrasonic (>min(maxHz, 20 kHz)) boost guards so 96–384 kHz measurements never amplify ultrasonic noise.
    double evalInverseGainDb (double fHz) const noexcept
    {
        if (! valid) return 0.0;
        double g = std::clamp (-evalMagDb (std::max (fHz, 1.0)), -18.0, 18.0);
        if (fHz < 18.0 && g > 0.0)
        {
            const double w = octaveRamp (std::max (fHz, 1.0), 8.0, 18.0);
            g *= w;
        }
        const double hiStart = std::min (maxHz > 100.0 ? maxHz : 20000.0, 20000.0);
        if (fHz > hiStart && g > 0.0)
        {
            const double w = 1.0 - octaveRamp (fHz, hiStart, hiStart * 1.25);
            g *= w;
        }
        return g;
    }

    // Builds causal minimum-phase inverse spectrum H_inv[0..N-1] (Hermitian symmetric, length N power of 2).
    // If the calibration file includes explicit phase data, decomposes measured phase into minimum-phase +
    // excess phase, strips any acausal bulk linear-phase advance (from unreferenced lab propagation delay)
    // so applyToIrInPlace never suffers circular wrap-around, and applies the remaining causal excess phase cleanly.
    void buildInverseSpectrum (size_t N, double fs, std::vector<cd>& outInv) const
    {
        outInv.assign (N, cd (1.0, 0.0));
        if (! valid || N < 64 || fs < 8000.0) return;

        const size_t H = N / 2 + 1;
        const double binHz = fs / (double) N;
        const double dbToLn = std::log (10.0) / 20.0;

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

        if (! hasPhase)
            return;

        // Compute continuous excess inverse phase (already-unwrapped measured inverse phase minus continuous minimum-phase inverse)
        std::vector<double> exPh (H, 0.0);
        const double hiStop = std::min (0.45 * fs, (maxHz > 100.0 ? maxHz : 20000.0));
        for (size_t k = 1; k < H - 1; ++k)
        {
            const double f    = (double) k * binHz;
            const double mpPh = logM[k].imag();
            exPh[k] = -evalPhaseDeg (f) * (kPi / 180.0) - mpPh;
        }
        // Estimate bulk linear phase slope over [300 Hz .. min(8000 Hz, maxHz, 0.4*fs)]:
        // positive slope d(exPh)/d(omega) > 0 corresponds to a non-causal time advance (from propagation delay in cal file).
        const double fitLo = std::max (300.0, minHz);
        const double fitHi = std::min ({ 8000.0, maxHz > 0.0 ? maxHz : 8000.0, 0.40 * fs });
        double sw = 0.0, sW = 0.0, sP = 0.0, sWW = 0.0, sWP = 0.0;
        for (size_t k = 1; k < H - 1; ++k)
        {
            const double f = (double) k * binHz;
            if (f < fitLo || f > fitHi) continue;
            const double om = 2.0 * kPi * f;
            sw += 1.0; sW += om; sP += exPh[k]; sWW += om * om; sWP += om * exPh[k];
        }
        double acausalAdvSec = 0.0, wholeTurns = 0.0;
        const double denom = sw * sWW - sW * sW;
        if (sw >= 8.0 && denom > 1.0e-6)
        {
            const double slopeSec = (sw * sWP - sW * sP) / denom;
            if (slopeSec > 0.0)
                acausalAdvSec = slopeSec;   // strip non-causal advance; keep causal delay & zero-delay excess phase
            // A file may begin at 720 instead of 0 degrees. Whole turns mean nothing, except where the phase is faded out below
            // 18 Hz and above the last frequency of the file: there they would wind through all angles.
            wholeTurns = 2.0 * kPi * std::round ((sP - slopeSec * sW) / sw / (2.0 * kPi));
        }

        outInv[0]     = cd (std::abs (outInv[0]), 0.0);
        outInv[H - 1] = cd (std::abs (outInv[H - 1]), 0.0);
        const double loEdge = (minHz > 0.0) ? minHz : 20.0;
        const double hiEdge = (maxHz > loEdge) ? maxHz : 20000.0;
        for (size_t k = 1; k < H - 1; ++k)
        {
            const double f        = (double) k * binHz;
            const double fClamped = std::clamp (f, loEdge, hiEdge);
            const double phW      = octaveRamp (f, 10.0, 18.0) * (1.0 - octaveRamp (f, hiStop, std::min (0.49 * fs, hiStop * 1.15)));
            const double exC      = (exPh[k] - wholeTurns - acausalAdvSec * (2.0 * kPi * fClamped)) * phW;
            const double totP     = logM[k].imag() + exC;
            outInv[k]             = std::polar (std::abs (outInv[k]), totP);
            outInv[N - k]         = std::conj (outInv[k]);
        }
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
