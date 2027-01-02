// Semantic version metadata and comparison helpers for LucidField.
#pragma once

#include <string>

#ifndef LUCIDFIELD_VERSION_STR
#define LUCIDFIELD_VERSION_STR "1.19.4"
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

// "v1.18.0", "1.18.0-rc.1", "1.18.0+build.5": what stands behind - and + is letters, digits, dots and hyphens and nothing else.
// The tag comes from the network and goes into file names and command lines
inline SemVer parse (const std::string& raw) noexcept
{
    const auto digit = [] (char c) { return c >= '0' && c <= '9'; };
    const auto space = [] (char c) { return c == ' ' || (c >= '\t' && c <= '\r'); };
    const auto inTag = [&] (char c) { return digit (c) || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '.' || c == '-'; };
    SemVer out {};
    size_t i = 0;
    while (i < raw.size() && space (raw[i])) ++i;
    if (i < raw.size() && (raw[i] == 'v' || raw[i] == 'V')) ++i;

    auto readInt = [&] (int& dst) -> bool
    {
        if (i >= raw.size() || ! digit (raw[i]))
            return false;
        long v = 0;
        while (i < raw.size() && digit (raw[i]))
        {
            v = v * 10 + (raw[i] - '0');
            if (v > 999999) return false;
            ++i;
        }
        dst = (int) v;
        return true;
    };
    auto readTag = [&] () -> bool
    {
        const size_t from = ++i;
        while (i < raw.size() && inTag (raw[i])) ++i;
        return i > from;
    };

    if (! readInt (out.major))
        return SemVer {};
    if (i < raw.size() && raw[i] == '.')
    {
        ++i;
        if (! readInt (out.minor))
            return SemVer {};
    }
    if (i < raw.size() && raw[i] == '.')
    {
        ++i;
        if (! readInt (out.patch))
            return SemVer {};
    }
    if (i < raw.size() && raw[i] == '-')
    {
        out.prerelease = true;
        if (! readTag()) return SemVer {};
    }
    if (i < raw.size() && raw[i] == '+' && ! readTag())
        return SemVer {};
    while (i < raw.size() && space (raw[i])) ++i;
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
