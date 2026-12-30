// Semantic version metadata and comparison helpers for LucidField.
#pragma once

#include <cctype>
#include <cstdlib>
#include <string>

#ifndef LUCIDFIELD_VERSION_STR
#define LUCIDFIELD_VERSION_STR "1.15.0"
#endif

namespace xtc::ver
{
struct SemVer
{
    int  major      = 0;
    int  minor      = 0;
    int  patch      = 0;
    bool prerelease = false;
    bool valid      = false;
};

inline SemVer parse (const std::string& raw) noexcept
{
    SemVer out {};
    size_t i = 0;
    while (i < raw.size() && std::isspace ((unsigned char) raw[i])) ++i;
    if (i < raw.size() && (raw[i] == 'v' || raw[i] == 'V')) ++i;
    if (i >= raw.size() || ! std::isdigit ((unsigned char) raw[i]))
        return out;

    auto readInt = [&] (int& dst) -> bool
    {
        if (i >= raw.size() || ! std::isdigit ((unsigned char) raw[i]))
            return false;
        long v = 0;
        while (i < raw.size() && std::isdigit ((unsigned char) raw[i]))
        {
            v = v * 10 + (raw[i] - '0');
            if (v > 999999) return false;
            ++i;
        }
        dst = (int) v;
        return true;
    };

    if (! readInt (out.major))
        return out;
    if (i < raw.size() && raw[i] == '.')
    {
        ++i;
        if (! readInt (out.minor))
            return out;
    }
    if (i < raw.size() && raw[i] == '.')
    {
        ++i;
        if (! readInt (out.patch))
            return out;
    }
    if (i < raw.size() && raw[i] == '-')
    {
        out.prerelease = true;
        // Advance past prerelease/build metadata tokens
        while (i < raw.size() && ! std::isspace ((unsigned char) raw[i])) ++i;
    }
    else if (i < raw.size() && raw[i] == '+')
    {
        while (i < raw.size() && ! std::isspace ((unsigned char) raw[i])) ++i;
    }
    while (i < raw.size() && std::isspace ((unsigned char) raw[i])) ++i;
    if (i != raw.size())
        return SemVer {};

    out.valid = true;
    return out;
}

inline int compare (const SemVer& a, const SemVer& b) noexcept
{
    if (a.major != b.major) return a.major < b.major ? -1 : 1;
    if (a.minor != b.minor) return a.minor < b.minor ? -1 : 1;
    if (a.patch != b.patch) return a.patch < b.patch ? -1 : 1;
    return 0;
}

inline int compare (const std::string& a, const std::string& b) noexcept
{
    const auto va = parse (a);
    const auto vb = parse (b);
    if (! va.valid || ! vb.valid) return 0;
    return compare (va, vb);
}

inline std::string normalize (const std::string& raw)
{
    const auto v = parse (raw);
    if (! v.valid) return {};
    return std::to_string (v.major) + "." + std::to_string (v.minor) + "." + std::to_string (v.patch);
}

// Returns true strictly when remoteTag is a valid non-prerelease version strictly greater than localVer
// (including upgrading a prerelease like 1.15.0-rc1 to the final 1.15.0 release).
inline bool isNewerStable (const std::string& remoteTag, const std::string& localVer) noexcept
{
    const auto r = parse (remoteTag);
    const auto l = parse (localVer);
    if (! r.valid || r.prerelease || ! l.valid)
        return false;
    const int cmp = compare (r, l);
    return cmp > 0 || (cmp == 0 && l.prerelease);
}
} // namespace xtc::ver
