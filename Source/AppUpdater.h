// Native zero-dependency Windows auto-updater for LucidField (WinHTTP + BCrypt SHA-256).
// Runs strictly in Session 1 (LucidFieldTracker.exe background daemon or UI panel), NEVER in AUDIODG.EXE.
#pragma once

#include "HeadTrackBridge.h"
#include "Version.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #ifndef NOMINMAX
    #define NOMINMAX
  #endif
  #include <windows.h>
  #include <winhttp.h>
  #include <bcrypt.h>
  #include <shellapi.h>
  #include <tlhelp32.h>
  #include <winsvc.h>
#endif

namespace xtc::updater
{
static constexpr const char* kRepoOwner            = "bearcatinthebush";
static constexpr const char* kRepoName             = "LucidField";
static constexpr int64_t     kCheckThrottleMs      = 6LL * 3600LL * 1000LL;   // 6 hours
static constexpr uint64_t    kMaxZipBytes          = 120ULL * 1024ULL * 1024ULL;
static constexpr const char* kAutoUpdateFileName   = "LucidField-autoupdate.txt";
static constexpr const char* kUpdateStateFileName  = "LucidField-update-state.txt";
static constexpr const char* kUserExitedFileName   = "LucidField-tracker-exited.txt";

struct ReleaseInfo
{
    bool        valid            = false;
    bool        draft            = false;
    bool        prerelease       = false;
    std::string tagName;
    std::string normalizedVer;
    std::string zipName;
    std::string zipUrl;
    std::string zipSha256;       // 64-hex lowercase from SHA256SUMS.txt or GitHub asset digest
    std::string sumsUrl;
};

struct UpdateState
{
    int64_t     lastCheckMs    = 0;
    std::string latestVersion;
    std::string zipName;
    std::string zipUrl;
    std::string zipSha256;
    std::string stagedDir;
    std::string status         = "up_to_date";   // up_to_date | available | downloading | waiting_editor_close | ready_admin | applied | error
    int         progressPct    = 0;
    std::string justUpdatedTo;
    std::string errorMsg;
};

enum class InstallKind
{
    unknown = 0,
    eqApoXt,       // User-writable Equalizer APO-XT config folder -> UAC-free <50 ms hot-swap
    eqApoAdmin,    // Program Files Equalizer APO -> requires one-click UAC elevation
    standaloneOnly // Standalone exe / user DAW VST3 without Equalizer APO
};

struct InstallTopology
{
    InstallKind kind = InstallKind::unknown;
    std::string eqApoConfigDir;
    std::string eqApoInstallDir;
    std::string commonVst3Dir;     // C:\Program Files\Common Files\VST3
    std::string userVst3Dir;       // %LOCALAPPDATA%\Programs\Common\VST3
    std::string standaloneExePath;
    bool        hasUserVst3      = false;
    bool        hasStandaloneExe = false;
};

inline std::string utf8FromWide (const std::wstring& w)
{
   #ifdef _WIN32
    if (w.empty()) return {};
    const int n = WideCharToMultiByte (CP_UTF8, 0, w.c_str(), (int) w.size(), nullptr, 0, nullptr, nullptr);
    if (n <= 0) return {};
    std::string s ((size_t) n, '\0');
    WideCharToMultiByte (CP_UTF8, 0, w.c_str(), (int) w.size(), s.data(), n, nullptr, nullptr);
    return s;
   #else
    (void) w; return {};
   #endif
}

inline std::wstring wideFromUtf8 (const std::string& s)
{
   #ifdef _WIN32
    if (s.empty()) return {};
    const int n = MultiByteToWideChar (CP_UTF8, 0, s.c_str(), (int) s.size(), nullptr, 0);
    if (n <= 0) return {};
    std::wstring w ((size_t) n, L'\0');
    MultiByteToWideChar (CP_UTF8, 0, s.c_str(), (int) s.size(), w.data(), n);
    return w;
   #else
    (void) s; return {};
   #endif
}

inline std::string toLowerAscii (std::string s)
{
    for (char& c : s)
        if (c >= 'A' && c <= 'Z') c = (char) (c - 'A' + 'a');
    return s;
}

inline std::wstring toLowerWide (std::wstring s)
{
    for (wchar_t& c : s)
        if (c >= L'A' && c <= L'Z') c = (wchar_t) (c - L'A' + L'a');
    return s;
}

inline std::string sanitizeOneLine (std::string s)
{
    for (char& c : s)
        if (c == '\r' || c == '\n') c = ' ';
    return s;
}

inline bool isHex64 (const std::string& s) noexcept
{
    if (s.size() != 64) return false;
    for (unsigned char c : s)
        if (! ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')))
            return false;
    return true;
}

// Disables live GitHub WinHTTP polling automatically during unit tests / CI runs.
inline bool isNetworkUpdateDisabled() noexcept
{
   #ifdef _WIN32
    char buf[16] = {};
    return GetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", buf, sizeof (buf)) > 0
        || GetEnvironmentVariableA ("LUCIDFIELD_SIGNAL_DIR", buf, sizeof (buf)) > 0
        || GetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", buf, sizeof (buf)) > 0
        || GetEnvironmentVariableA ("LUCIDFIELD_MYEARS_FILE", buf, sizeof (buf)) > 0
        || GetEnvironmentVariableA ("LUCIDFIELD_DISABLE_NET_UPDATE", buf, sizeof (buf)) > 0;
   #else
    return true;
   #endif
}

inline std::string joinPath (const std::string& dir, const char* file)
{
    if (dir.empty()) return file;
    const char last = dir.back();
    return (last == '\\' || last == '/') ? (dir + file) : (dir + "\\" + file);
}

//------------------------------------------------------------------------------
// Auto-update preference & shared state files (resilient atomic I/O)
inline bool isAutoUpdateEnabled (const std::string& sigFolder)
{
    std::string raw;
    if (! xtc::ht::readTextFileResilient (joinPath (sigFolder, kAutoUpdateFileName), raw))
        return true;   // default ON when file does not exist
    for (unsigned char c : raw)
    {
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        return c != '0';
    }
    return true;
}

inline bool setAutoUpdateEnabled (const std::string& sigFolder, bool enabled)
{
    const std::string val = enabled ? "1" : "0";
    return xtc::ht::writeBytesResilient (joinPath (sigFolder, kAutoUpdateFileName), val.data(), val.size());
}

inline int64_t currentBootEpochMs() noexcept
{
   #ifdef _WIN32
    return xtc::ht::nowEpochMs() - (int64_t) GetTickCount64();
   #else
    return 0;
   #endif
}

inline bool markTrackerUserExited (const std::string& sigFolder)
{
    const std::string val = std::to_string (currentBootEpochMs());
    return xtc::ht::writeBytesResilient (joinPath (sigFolder, kUserExitedFileName), val.data(), val.size());
}

inline void clearTrackerUserExited (const std::string& sigFolder)
{
    std::error_code ec;
    std::filesystem::remove (std::filesystem::u8path (joinPath (sigFolder, kUserExitedFileName)), ec);
}

inline bool wasTrackerUserExitedThisBoot (const std::string& sigFolder)
{
    std::string raw;
    if (! xtc::ht::readTextFileResilient (joinPath (sigFolder, kUserExitedFileName), raw))
        return false;
    try
    {
        const int64_t stored = std::stoll (raw);
        const int64_t diff   = std::abs (currentBootEpochMs() - stored);
        return stored > 0 && diff < 120000LL;   // same Windows boot session (within 2 min clock skew)
    }
    catch (...) { return false; }
}

inline UpdateState loadUpdateState (const std::string& sigFolder)
{
    UpdateState st;
    std::string raw;
    if (! xtc::ht::readTextFileResilient (joinPath (sigFolder, kUpdateStateFileName), raw))
        return st;
    std::istringstream iss (raw);
    std::string line;
    while (std::getline (iss, line))
    {
        if (! line.empty() && line.back() == '\r') line.pop_back();
        const auto eq = line.find ('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr (0, eq);
        const std::string v = line.substr (eq + 1);
        try
        {
            if      (k == "last_check_ms")   st.lastCheckMs   = std::stoll (v);
            else if (k == "latest_version")  st.latestVersion = v;
            else if (k == "zip_name")        st.zipName       = v;
            else if (k == "zip_url")         st.zipUrl        = v;
            else if (k == "zip_sha256")      st.zipSha256     = v;
            else if (k == "staged_dir")      st.stagedDir     = v;
            else if (k == "status")          st.status        = v.empty() ? "up_to_date" : v;
            else if (k == "progress_pct")    st.progressPct   = std::clamp (std::stoi (v), 0, 100);
            else if (k == "just_updated_to") st.justUpdatedTo = v;
            else if (k == "error_msg")       st.errorMsg      = v;
        }
        catch (...) {}
    }
    return st;
}

inline bool saveUpdateState (const std::string& sigFolder, const UpdateState& st)
{
    std::ostringstream o;
    o << "last_check_ms="   << st.lastCheckMs << "\n"
      << "latest_version="  << sanitizeOneLine (st.latestVersion) << "\n"
      << "zip_name="        << sanitizeOneLine (st.zipName) << "\n"
      << "zip_url="         << sanitizeOneLine (st.zipUrl) << "\n"
      << "zip_sha256="      << sanitizeOneLine (st.zipSha256) << "\n"
      << "staged_dir="      << sanitizeOneLine (st.stagedDir) << "\n"
      << "status="          << sanitizeOneLine (st.status.empty() ? "up_to_date" : st.status) << "\n"
      << "progress_pct="    << std::clamp (st.progressPct, 0, 100) << "\n"
      << "just_updated_to=" << sanitizeOneLine (st.justUpdatedTo) << "\n"
      << "error_msg="       << sanitizeOneLine (st.errorMsg) << "\n";
    const std::string body = o.str();
    return xtc::ht::writeBytesResilient (joinPath (sigFolder, kUpdateStateFileName), body.data(), body.size());
}

// Reconciles stale LucidField-update-state.txt after manual deploy_eqapo/install*.ps1 upgrades or mid-download kills:
// removes orphaned %TEMP% stage folders, clears stale waiting_editor_close/downloading states, and prevents 2 s spin loops.
inline UpdateState reconcileUpdateState (const std::string& sigFolder, const std::string& runningVersion,
                                         bool allowResetDownloading = true)
{
    auto st = loadUpdateState (sigFolder);
    bool changed = false;
    const bool hasNewer = ! st.latestVersion.empty()
                       && xtc::ver::isNewerStable (st.latestVersion, runningVersion);
    if (! hasNewer && (! st.stagedDir.empty() || st.status == "waiting_editor_close"
                       || st.status == "downloading" || st.status == "available" || st.status == "ready_admin"))
    {
        if (! st.stagedDir.empty())
        {
            std::error_code ec;
            const auto sp = std::filesystem::u8path (st.stagedDir);
            const auto low = toLowerWide (sp.wstring());
            if (low.find (L"lucidfield-stage-") != std::wstring::npos || low.find (L"lucidfieldupdate") != std::wstring::npos)
                std::filesystem::remove_all (sp, ec);
            st.stagedDir.clear();
        }
        st.status      = "up_to_date";
        st.progressPct = 0;
        st.errorMsg.clear();
        changed = true;
    }
    else if (hasNewer && allowResetDownloading && st.status == "downloading")
    {
        st.status      = "available";
        st.progressPct = 0;
        changed = true;
    }
    if (changed)
        saveUpdateState (sigFolder, st);
    return st;
}

inline std::string trackerStopFlagPathUtf8 (const std::string& sigFolder)
{
    return joinPath (sigFolder, "LucidField-tracker-stop.flag");
}

// Signals a running LucidFieldTracker.exe to exit gracefully in <100 ms before launching a detached update swap.
inline void requestGracefulTrackerStop (const std::string& sigFolder) noexcept
{
    try
    {
        const std::string body = std::to_string (xtc::ht::nowEpochMs());
        xtc::ht::writeBytesResilient (trackerStopFlagPathUtf8 (sigFolder), body.data(), body.size());
    }
    catch (...) {}
}

inline bool consumeGracefulTrackerStop (const std::string& sigFolder) noexcept
{
    try
    {
        const auto p = std::filesystem::u8path (trackerStopFlagPathUtf8 (sigFolder));
        std::string raw;
        if (! xtc::ht::readTextFileResilient (p, raw))
            return false;
        std::error_code ec;
        std::filesystem::remove (p, ec);
        const int64_t ts  = std::stoll (raw);
        const int64_t age = xtc::ht::nowEpochMs() - ts;
        return ts > 0 && age >= -5000 && age <= 15000;
    }
    catch (...) { return false; }
}

//------------------------------------------------------------------------------
// Pure C++ GitHub Release JSON & SHA256SUMS.txt parsers (offline unit-testable)
inline bool isAllowedGitHubHost (const std::wstring& hostRaw) noexcept
{
    const std::wstring h = toLowerWide (hostRaw);
    if (h == L"api.github.com" || h == L"github.com"
        || h == L"objects.githubusercontent.com"
        || h == L"release-assets.githubusercontent.com")
        return true;
    const std::wstring suffix = L".githubusercontent.com";
    return h.size() > suffix.size()
        && h.compare (h.size() - suffix.size(), suffix.size(), suffix) == 0;
}

inline std::string parseSha256Sums (const std::string& text, const std::string& targetFileName)
{
    const std::string wantLower = toLowerAscii (targetFileName);
    std::istringstream iss (text);
    std::string line;
    while (std::getline (iss, line))
    {
        if (! line.empty() && line.back() == '\r') line.pop_back();
        size_t p = 0;
        while (p < line.size() && (line[p] == ' ' || line[p] == '\t')) ++p;
        if (p + 64 > line.size()) continue;
        const std::string hash = line.substr (p, 64);
        if (! isHex64 (hash)) continue;
        p += 64;
        if (p >= line.size() || (line[p] != ' ' && line[p] != '\t')) continue;
        while (p < line.size() && (line[p] == ' ' || line[p] == '\t')) ++p;
        if (p < line.size() && line[p] == '*') ++p;
        std::string name = line.substr (p);
        while (! name.empty() && (name.back() == ' ' || name.back() == '\t')) name.pop_back();
        const auto slash = name.find_last_of ("/\\");
        if (slash != std::string::npos) name = name.substr (slash + 1);
        if (toLowerAscii (name) == wantLower)
            return toLowerAscii (hash);
    }
    return {};
}

namespace detail
{
inline bool readJsonString (const std::string& s, size_t& pos, std::string& out)
{
    if (pos >= s.size() || s[pos] != '"') return false;
    ++pos;
    out.clear();
    while (pos < s.size())
    {
        const char c = s[pos++];
        if (c == '"') return true;
        if (c == '\\' && pos < s.size())
        {
            const char e = s[pos++];
            switch (e)
            {
                case '"':  out.push_back ('"'); break;
                case '\\': out.push_back ('\\'); break;
                case '/':  out.push_back ('/'); break;
                case 'n':  out.push_back ('\n'); break;
                case 'r':  out.push_back ('\r'); break;
                case 't':  out.push_back ('\t'); break;
                case 'u':
                    if (pos + 4 <= s.size()) pos += 4;
                    break;
                default: out.push_back (e); break;
            }
        }
        else
            out.push_back (c);
    }
    return false;
}

inline void skipWs (const std::string& s, size_t& pos) noexcept
{
    while (pos < s.size() && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\r' || s[pos] == '\n'))
        ++pos;
}

inline bool skipJsonValue (const std::string& s, size_t& pos)
{
    skipWs (s, pos);
    if (pos >= s.size()) return false;
    const char c = s[pos];
    if (c == '"')
    {
        std::string tmp;
        return readJsonString (s, pos, tmp);
    }
    if (c == '{' || c == '[')
    {
        const char open = c, close = (c == '{' ? '}' : ']');
        int depth = 1;
        ++pos;
        while (pos < s.size() && depth > 0)
        {
            if (s[pos] == '"') { std::string tmp; if (! readJsonString (s, pos, tmp)) return false; continue; }
            if (s[pos] == open) ++depth;
            else if (s[pos] == close) --depth;
            ++pos;
        }
        return depth == 0;
    }
    while (pos < s.size() && s[pos] != ',' && s[pos] != '}' && s[pos] != ']'
           && s[pos] != ' ' && s[pos] != '\t' && s[pos] != '\r' && s[pos] != '\n')
        ++pos;
    return true;
}

inline bool readJsonBool (const std::string& s, size_t& pos, bool& out)
{
    skipWs (s, pos);
    if (s.compare (pos, 4, "true") == 0)  { out = true;  pos += 4; return true; }
    if (s.compare (pos, 5, "false") == 0) { out = false; pos += 5; return true; }
    return false;
}

inline bool endsWithNoCase (const std::string& s, const char* suf)
{
    const std::string ls = toLowerAscii (s);
    const std::string lf = toLowerAscii (suf);
    return ls.size() >= lf.size() && ls.compare (ls.size() - lf.size(), lf.size(), lf) == 0;
}

inline bool startsWithNoCase (const std::string& s, const char* pre)
{
    const std::string ls = toLowerAscii (s);
    const std::string lp = toLowerAscii (pre);
    return ls.size() >= lp.size() && ls.compare (0, lp.size(), lp) == 0;
}
} // namespace detail

inline bool parseLatestReleaseJson (const std::string& json, ReleaseInfo& out)
{
    out = {};
    size_t pos = 0;
    detail::skipWs (json, pos);
    if (pos >= json.size() || json[pos] != '{')
        return false;
    ++pos;

    while (pos < json.size())
    {
        detail::skipWs (json, pos);
        if (pos >= json.size()) break;
        if (json[pos] == '}') break;
        if (json[pos] == ',') { ++pos; continue; }

        std::string key;
        if (! detail::readJsonString (json, pos, key)) return false;
        detail::skipWs (json, pos);
        if (pos >= json.size() || json[pos] != ':') return false;
        ++pos;
        detail::skipWs (json, pos);

        if (key == "tag_name")
        {
            if (! detail::readJsonString (json, pos, out.tagName)) return false;
        }
        else if (key == "draft")
        {
            if (! detail::readJsonBool (json, pos, out.draft)) return false;
        }
        else if (key == "prerelease")
        {
            if (! detail::readJsonBool (json, pos, out.prerelease)) return false;
        }
        else if (key == "assets" && pos < json.size() && json[pos] == '[')
        {
            ++pos;
            while (pos < json.size())
            {
                detail::skipWs (json, pos);
                if (pos >= json.size()) break;
                if (json[pos] == ']') { ++pos; break; }
                if (json[pos] == ',') { ++pos; continue; }
                if (json[pos] != '{') { if (! detail::skipJsonValue (json, pos)) return false; continue; }
                ++pos;
                std::string aName, aUrl, aDigest;
                while (pos < json.size())
                {
                    detail::skipWs (json, pos);
                    if (pos >= json.size()) break;
                    if (json[pos] == '}') { ++pos; break; }
                    if (json[pos] == ',') { ++pos; continue; }
                    std::string ak;
                    if (! detail::readJsonString (json, pos, ak)) return false;
                    detail::skipWs (json, pos);
                    if (pos >= json.size() || json[pos] != ':') return false;
                    ++pos;
                    detail::skipWs (json, pos);
                    if (ak == "name" && pos < json.size() && json[pos] == '"')
                        detail::readJsonString (json, pos, aName);
                    else if (ak == "browser_download_url" && pos < json.size() && json[pos] == '"')
                        detail::readJsonString (json, pos, aUrl);
                    else if (ak == "digest" && pos < json.size() && json[pos] == '"')
                        detail::readJsonString (json, pos, aDigest);
                    else
                        if (! detail::skipJsonValue (json, pos)) return false;
                }
                if (detail::startsWithNoCase (aName, "LucidField-") && detail::endsWithNoCase (aName, "-win64.zip")
                    && out.zipUrl.empty())
                {
                    out.zipName = aName;
                    out.zipUrl  = aUrl;
                    if (detail::startsWithNoCase (aDigest, "sha256:"))
                    {
                        const std::string h = toLowerAscii (aDigest.substr (7));
                        if (isHex64 (h)) out.zipSha256 = h;
                    }
                }
                else if (toLowerAscii (aName) == "sha256sums.txt" && out.sumsUrl.empty())
                {
                    out.sumsUrl = aUrl;
                }
            }
        }
        else
        {
            if (! detail::skipJsonValue (json, pos)) return false;
        }
    }

    const auto parsed = xtc::ver::parse (out.tagName);
    if (! parsed.valid) return false;
    out.normalizedVer = xtc::ver::normalize (out.tagName);
    if (parsed.prerelease) out.prerelease = true;
    out.valid = ! out.zipUrl.empty() && ! out.zipName.empty();
    return out.valid;
}

#ifdef _WIN32
//------------------------------------------------------------------------------
// Windows BCrypt SHA-256 verification
inline std::string computeFileSha256Hex (const std::filesystem::path& filePath)
{
    std::ifstream in (filePath, std::ios::binary);
    if (! in) return {};

    BCRYPT_ALG_HANDLE hAlg = nullptr;
    BCRYPT_HASH_HANDLE hHash = nullptr;
    if (! BCRYPT_SUCCESS (BCryptOpenAlgorithmProvider (&hAlg, BCRYPT_SHA256_ALGORITHM, nullptr, 0)))
        return {};

    DWORD objLen = 0, cbData = 0, hashLen = 0;
    std::string hex;
    if (BCRYPT_SUCCESS (BCryptGetProperty (hAlg, BCRYPT_OBJECT_LENGTH, (PUCHAR) &objLen, sizeof (objLen), &cbData, 0))
        && BCRYPT_SUCCESS (BCryptGetProperty (hAlg, BCRYPT_HASH_LENGTH, (PUCHAR) &hashLen, sizeof (hashLen), &cbData, 0))
        && hashLen == 32)
    {
        std::vector<UCHAR> hashObj (objLen);
        if (BCRYPT_SUCCESS (BCryptCreateHash (hAlg, &hHash, hashObj.data(), objLen, nullptr, 0, 0)))
        {
            std::vector<char> buf (65536);
            bool ok = true;
            while (in)
            {
                in.read (buf.data(), (std::streamsize) buf.size());
                const std::streamsize got = in.gcount();
                if (got > 0 && ! BCRYPT_SUCCESS (BCryptHashData (hHash, (PUCHAR) buf.data(), (ULONG) got, 0)))
                {
                    ok = false;
                    break;
                }
            }
            if (ok && ! in.bad())
            {
                UCHAR digest[32] = {};
                if (BCRYPT_SUCCESS (BCryptFinishHash (hHash, digest, 32, 0)))
                {
                    static constexpr char kHex[] = "0123456789abcdef";
                    hex.resize (64);
                    for (int i = 0; i < 32; ++i)
                    {
                        hex[(size_t) (2 * i)]     = kHex[(digest[i] >> 4) & 0xF];
                        hex[(size_t) (2 * i + 1)] = kHex[digest[i] & 0xF];
                    }
                }
            }
            BCryptDestroyHash (hHash);
        }
    }
    BCryptCloseAlgorithmProvider (hAlg, 0);
    return hex;
}

//------------------------------------------------------------------------------
// WinHTTP HTTPS GET / File Download with strict TLS & GitHub host allowlist
namespace detail
{
// Pure offline-testable WinHTTP redirect target validator.
// NOTE: In WinHTTP WINHTTP_CALLBACK_STATUS_REDIRECT, infoLen is the WCHAR count (including NUL), NOT bytes!
inline bool validateRedirectTargetW (const wchar_t* wInfo, DWORD infoLen) noexcept
{
    if (wInfo == nullptr || infoLen == 0)
        return false;
    const size_t wLen = wcsnlen (wInfo, (size_t) infoLen);
    if (wLen == 0)
        return false;
    URL_COMPONENTSW uc {};
    uc.dwStructSize     = sizeof (uc);
    uc.dwHostNameLength = (DWORD) -1;
    if (! WinHttpCrackUrl (wInfo, (DWORD) wLen, 0, &uc)
        || uc.nScheme != INTERNET_SCHEME_HTTPS
        || uc.lpszHostName == nullptr
        || uc.dwHostNameLength == 0)
        return false;
    return isAllowedGitHubHost (std::wstring (uc.lpszHostName, uc.dwHostNameLength));
}

inline bool winHttpDownload (const std::string& urlUtf8,
                             const std::string& acceptHeader,
                             uint64_t maxBytes,
                             std::string* outMemory,
                             const std::filesystem::path* outFile,
                             const std::function<void (int pct)>& onProgress,
                             const std::atomic<bool>* cancel,
                             std::string& errorOut)
{
    const std::wstring ua = wideFromUtf8 (std::string ("LucidField-Updater/") + LUCIDFIELD_VERSION_STR);
    HINTERNET hSession = WinHttpOpen (ua.c_str(), WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,
                                      WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (hSession == nullptr)
    {
        errorOut = "네트워크 세션을 열지 못했어요.";
        return false;
    }

    auto closeReqConn = [] (HINTERNET& hConn, HINTERNET& hReq)
    {
        if (hReq)  { WinHttpCloseHandle (hReq);  hReq  = nullptr; }
        if (hConn) { WinHttpCloseHandle (hConn); hConn = nullptr; }
    };
    auto cleanup = [&] (HINTERNET hConn, HINTERNET hReq)
    {
        closeReqConn (hConn, hReq);
        WinHttpCloseHandle (hSession);
    };

    WinHttpSetTimeouts (hSession, 5000, 5000, 10000, 10000);
    DWORD tlsProtos = WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_2 | 0x00002000u /* TLS 1.3 */;
    if (! WinHttpSetOption (hSession, WINHTTP_OPTION_SECURE_PROTOCOLS, &tlsProtos, sizeof (tlsProtos)))
    {
        tlsProtos = WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_2;
        WinHttpSetOption (hSession, WINHTTP_OPTION_SECURE_PROTOCOLS, &tlsProtos, sizeof (tlsProtos));
    }
    // Manual redirect loop (WINHTTP_OPTION_REDIRECT_POLICY_NEVER): validates every hop BEFORE connecting
    // without ever closing HINTERNET inside a WinHTTP status callback!
    DWORD redir = WINHTTP_OPTION_REDIRECT_POLICY_NEVER;
    WinHttpSetOption (hSession, WINHTTP_OPTION_REDIRECT_POLICY, &redir, sizeof (redir));

    std::wstring hdrs;
    if (! acceptHeader.empty())
        hdrs = wideFromUtf8 ("Accept: " + acceptHeader + "\r\n");

    std::wstring curUrl = wideFromUtf8 (urlUtf8);
    HINTERNET hConn = nullptr, hReq = nullptr;
    DWORD statusCode = 0;

    for (int hop = 0; hop <= 5; ++hop)
    {
        if (cancel != nullptr && cancel->load())
        {
            cleanup (hConn, hReq);
            errorOut = "업데이트를 취소했어요.";
            return false;
        }
        URL_COMPONENTSW uc {};
        uc.dwStructSize      = sizeof (uc);
        uc.dwHostNameLength  = (DWORD) -1;
        uc.dwUrlPathLength   = (DWORD) -1;
        uc.dwExtraInfoLength = (DWORD) -1;
        if (! WinHttpCrackUrl (curUrl.c_str(), (DWORD) curUrl.size(), 0, &uc)
            || uc.nScheme != INTERNET_SCHEME_HTTPS
            || uc.lpszHostName == nullptr || uc.dwHostNameLength == 0
            || uc.lpszUrlPath == nullptr)
        {
            cleanup (hConn, hReq);
            errorOut = hop == 0 ? "안전하지 않은 업데이트 주소예요." : "허용되지 않은 리다이렉트 호스트가 차단됐어요.";
            return false;
        }
        const std::wstring host (uc.lpszHostName, uc.dwHostNameLength);
        if (! isAllowedGitHubHost (host))
        {
            cleanup (hConn, hReq);
            errorOut = hop == 0 ? "허용되지 않은 업데이트 호스트예요." : "허용되지 않은 리다이렉트 호스트가 차단됐어요.";
            return false;
        }
        const std::wstring path (uc.lpszUrlPath, uc.dwUrlPathLength + uc.dwExtraInfoLength);

        closeReqConn (hConn, hReq);
        hConn = WinHttpConnect (hSession, host.c_str(), uc.nPort, 0);
        if (hConn == nullptr) { cleanup (hConn, hReq); errorOut = "GitHub 서버에 연결하지 못했어요."; return false; }

        hReq = WinHttpOpenRequest (hConn, L"GET", path.c_str(), nullptr,
                                   WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE);
        if (hReq == nullptr) { cleanup (hConn, hReq); errorOut = "업데이트 요청을 만들지 못했어요."; return false; }

        const bool reqOk = WinHttpSendRequest (hReq, hdrs.empty() ? WINHTTP_NO_ADDITIONAL_HEADERS : hdrs.c_str(),
                                               hdrs.empty() ? 0 : (DWORD) hdrs.size(),
                                               WINHTTP_NO_REQUEST_DATA, 0, 0, 0)
                        && WinHttpReceiveResponse (hReq, nullptr);
        if (! reqOk)
        {
            cleanup (hConn, hReq);
            errorOut = "업데이트 서버 응답을 받지 못했어요.";
            return false;
        }

        statusCode = 0;
        DWORD statusSize = sizeof (statusCode);
        if (! WinHttpQueryHeaders (hReq, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                                   WINHTTP_HEADER_NAME_BY_INDEX, &statusCode, &statusSize, WINHTTP_NO_HEADER_INDEX))
        {
            cleanup (hConn, hReq);
            errorOut = "업데이트 서버 응답 상태를 읽지 못했어요.";
            return false;
        }
        if (statusCode == 301 || statusCode == 302 || statusCode == 303 || statusCode == 307 || statusCode == 308)
        {
            if (hop == 5)
            {
                cleanup (hConn, hReq);
                errorOut = "리다이렉트가 너무 많아요.";
                return false;
            }
            DWORD locBytes = 0;
            WinHttpQueryHeaders (hReq, WINHTTP_QUERY_LOCATION, WINHTTP_HEADER_NAME_BY_INDEX, nullptr, &locBytes, WINHTTP_NO_HEADER_INDEX);
            if (locBytes < sizeof (wchar_t) || locBytes > 16384)
            {
                cleanup (hConn, hReq);
                errorOut = "리다이렉트 주소를 읽지 못했어요.";
                return false;
            }
            std::wstring nextLoc (locBytes / sizeof (wchar_t) + 1, L'\0');
            if (! WinHttpQueryHeaders (hReq, WINHTTP_QUERY_LOCATION, WINHTTP_HEADER_NAME_BY_INDEX,
                                       nextLoc.data(), &locBytes, WINHTTP_NO_HEADER_INDEX))
            {
                cleanup (hConn, hReq);
                errorOut = "리다이렉트 주소를 읽지 못했어요.";
                return false;
            }
            nextLoc.resize (wcsnlen (nextLoc.c_str(), nextLoc.size()));
            if (! validateRedirectTargetW (nextLoc.c_str(), (DWORD) (nextLoc.size() + 1)))
            {
                cleanup (hConn, hReq);
                errorOut = "허용되지 않은 리다이렉트 호스트가 차단됐어요.";
                return false;
            }
            curUrl = std::move (nextLoc);
            continue;
        }
        break;
    }

    if (statusCode != 200)
    {
        cleanup (hConn, hReq);
        errorOut = "업데이트 서버 오류 (HTTP " + std::to_string (statusCode) + ").";
        return false;
    }

    uint64_t contentLen = 0;
    wchar_t clBuf[64] = {}; DWORD clSize = sizeof (clBuf);
    if (WinHttpQueryHeaders (hReq, WINHTTP_QUERY_CONTENT_LENGTH, WINHTTP_HEADER_NAME_BY_INDEX,
                             clBuf, &clSize, WINHTTP_NO_HEADER_INDEX))
    {
        contentLen = std::wcstoull (clBuf, nullptr, 10);
        if (contentLen > maxBytes)
        {
            cleanup (hConn, hReq);
            errorOut = "업데이트 파일 크기가 안전 상한을 넘었어요.";
            return false;
        }
    }

    std::ofstream ofs;
    if (outFile != nullptr)
    {
        std::error_code ec;
        std::filesystem::create_directories (outFile->parent_path(), ec);
        ofs.open (*outFile, std::ios::binary | std::ios::trunc);
        if (! ofs) { cleanup (hConn, hReq); errorOut = "임시 다운로드 파일을 만들지 못했어요."; return false; }
    }
    if (outMemory != nullptr) outMemory->clear();

    std::vector<char> buf (65536);
    uint64_t totalRead = 0;
    int lastPct = -1;
    for (;;)
    {
        if (cancel != nullptr && cancel->load())
        {
            cleanup (hConn, hReq);
            errorOut = "업데이트를 취소했어요.";
            return false;
        }
        DWORD avail = 0;
        if (! WinHttpQueryDataAvailable (hReq, &avail))
        {
            cleanup (hConn, hReq);
            errorOut = "다운로드 중 연결이 끊겼어요.";
            return false;
        }
        if (avail == 0) break;
        while (avail > 0)
        {
            const DWORD want = (DWORD) std::min<DWORD> (avail, (DWORD) buf.size());
            DWORD got = 0;
            if (! WinHttpReadData (hReq, buf.data(), want, &got) || got == 0)
            {
                cleanup (hConn, hReq);
                errorOut = "다운로드 데이터를 읽지 못했어요.";
                return false;
            }
            totalRead += got;
            if (totalRead > maxBytes)
            {
                cleanup (hConn, hReq);
                errorOut = "업데이트 파일 크기가 안전 상한을 넘었어요.";
                return false;
            }
            if (outMemory != nullptr) outMemory->append (buf.data(), got);
            if (outFile   != nullptr) ofs.write (buf.data(), (std::streamsize) got);
            avail -= got;

            if (onProgress && contentLen > 0)
            {
                const int pct = (int) std::clamp<uint64_t> ((totalRead * 100ULL) / contentLen, 0ULL, 100ULL);
                if (pct != lastPct) { lastPct = pct; onProgress (pct); }
            }
        }
    }
    if (outFile != nullptr)
    {
        ofs.flush();
        if (! ofs) { cleanup (hConn, hReq); errorOut = "다운로드 파일 저장에 실패했어요."; return false; }
    }
    cleanup (hConn, hReq);
    return true;
}
} // namespace detail

inline bool checkLatestRelease (const std::string& currentVersion, ReleaseInfo& outInfo,
                                bool& outHasUpdate, std::string& errorOut,
                                const std::atomic<bool>* cancel = nullptr)
{
    outInfo = {};
    outHasUpdate = false;
    if (isNetworkUpdateDisabled())
    {
        errorOut = "테스트 모드에서는 네트워크 확인을 건너뛰어요.";
        return false;
    }

    const std::string apiUrl = std::string ("https://api.github.com/repos/") + kRepoOwner + "/" + kRepoName + "/releases/latest";
    std::string json;
    if (! detail::winHttpDownload (apiUrl, "application/vnd.github+json", 2ULL * 1024ULL * 1024ULL,
                                   &json, nullptr, {}, cancel, errorOut))
        return false;

    if (! parseLatestReleaseJson (json, outInfo))
    {
        errorOut = "최신 릴리스 정보를 해석하지 못했어요.";
        return false;
    }

    if (outInfo.draft || outInfo.prerelease)
    {
        outHasUpdate = false;
        return true;
    }

    outHasUpdate = xtc::ver::isNewerStable (outInfo.tagName, currentVersion);
    if (outHasUpdate && ! outInfo.sumsUrl.empty())
    {
        std::string sumsTxt, sumsErr;
        if (detail::winHttpDownload (outInfo.sumsUrl, "text/plain", 64ULL * 1024ULL,
                                     &sumsTxt, nullptr, {}, cancel, sumsErr))
        {
            const std::string parsedHash = parseSha256Sums (sumsTxt, outInfo.zipName);
            if (isHex64 (parsedHash))
                outInfo.zipSha256 = parsedHash;   // 1st priority: SHA256SUMS.txt
        }
    }
    return true;
}

inline bool runHiddenProcessWait (const std::wstring& cmdLine, DWORD timeoutMs, DWORD& exitCodeOut)
{
    STARTUPINFOW si {};
    si.cb = sizeof (si);
    si.dwFlags = STARTF_USESHOWWINDOW;
    si.wShowWindow = SW_HIDE;
    PROCESS_INFORMATION pi {};
    std::wstring mutableCmd = cmdLine;
    if (! CreateProcessW (nullptr, mutableCmd.data(), nullptr, nullptr, FALSE,
                          CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi))
        return false;
    const DWORD waited = WaitForSingleObject (pi.hProcess, timeoutMs);
    bool ok = (waited == WAIT_OBJECT_0);
    exitCodeOut = 1;
    if (ok) GetExitCodeProcess (pi.hProcess, &exitCodeOut);
    else    TerminateProcess (pi.hProcess, 1);
    CloseHandle (pi.hThread);
    CloseHandle (pi.hProcess);
    return ok && exitCodeOut == 0;
}

// Offline-testable ZIP SHA-256 verification + extraction + bundle integrity verification.
inline bool verifyAndStageLocalZip (const std::filesystem::path& zipPath,
                                    const std::string& expectedSha256,
                                    const std::filesystem::path& stageDir,
                                    std::string& errorOut)
{
    auto wipeStage = [&]
    {
        std::error_code ec;
        std::filesystem::remove_all (stageDir, ec);
    };

    if (! isHex64 (expectedSha256))
    {
        errorOut = "릴리스 SHA-256 검증 해시가 없어 설치를 중단했어요.";
        wipeStage();
        return false;
    }
    const std::string actual = computeFileSha256Hex (zipPath);
    if (actual.empty() || toLowerAscii (actual) != toLowerAscii (expectedSha256))
    {
        errorOut = "다운로드 파일의 SHA-256 무결성 검증에 실패했어요.";
        wipeStage();
        return false;
    }

    wipeStage();
    std::error_code ec;
    std::filesystem::create_directories (stageDir, ec);
    if (ec)
    {
        errorOut = "업데이트 임시 폴더를 만들지 못했어요.";
        return false;
    }

    const std::wstring wZip   = zipPath.wstring();
    const std::wstring wStage = stageDir.wstring();
    wchar_t sysDirBuf[MAX_PATH] = {};
    const std::wstring sysDir = GetSystemDirectoryW (sysDirBuf, MAX_PATH) > 0
                              ? std::wstring (sysDirBuf) : std::wstring (L"C:\\Windows\\System32");
    DWORD code = 1;
    bool extracted = runHiddenProcessWait (L"\"" + sysDir + L"\\tar.exe\" -xf \"" + wZip + L"\" -C \"" + wStage + L"\"", 60000, code);
    if (! extracted)
    {
        auto escPsSingle = [] (const std::wstring& s)
        {
            std::wstring r;
            r.reserve (s.size() + 4);
            for (wchar_t c : s) { if (c == L'\'') r.push_back (L'\''); r.push_back (c); }
            return r;
        };
        const std::wstring psExe = sysDir + L"\\WindowsPowerShell\\v1.0\\powershell.exe";
        const std::wstring psCmd = L"\"" + psExe + L"\" -NoProfile -NonInteractive -ExecutionPolicy Bypass -Command \"Expand-Archive -LiteralPath '"
                                 + escPsSingle (wZip) + L"' -DestinationPath '" + escPsSingle (wStage) + L"' -Force\"";
        extracted = runHiddenProcessWait (psCmd, 90000, code);
    }
    if (! extracted)
    {
        errorOut = "업데이트 압축 파일을 풀지 못했어요.";
        wipeStage();
        return false;
    }

    // Reject symlinks / NTFS junctions / reparse points inside extracted stage tree
    for (const auto& entry : std::filesystem::recursive_directory_iterator (stageDir, ec))
    {
        if (ec) break;
        const DWORD attrs = GetFileAttributesW (entry.path().c_str());
        if (attrs == INVALID_FILE_ATTRIBUTES || (attrs & FILE_ATTRIBUTE_REPARSE_POINT) != 0
            || std::filesystem::is_symlink (entry.symlink_status (ec)))
        {
            errorOut = "업데이트 압축 파일에 안전하지 않은 링크가 포함되어 있어요.";
            wipeStage();
            return false;
        }
    }
    ec.clear();

    const auto vstDll  = stageDir / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidField.vst3";
    const auto trkExe  = stageDir / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe";
    const bool filesOk = std::filesystem::is_regular_file (vstDll, ec) && ! ec && std::filesystem::file_size (vstDll, ec) > 0
                      && std::filesystem::is_regular_file (trkExe, ec) && ! ec && std::filesystem::file_size (trkExe, ec) > 0;
    if (! filesOk)
    {
        errorOut = "업데이트 번들 안에 필수 파일이 빠져 있어요.";
        wipeStage();
        return false;
    }
    return true;
}

inline std::filesystem::path defaultStageDirForVersion (const std::string& ver)
{
    wchar_t tmp[MAX_PATH] = {};
    GetTempPathW (MAX_PATH, tmp);
    return std::filesystem::path (tmp) / wideFromUtf8 ("LucidField-stage-v" + ver + "-" + std::to_string (GetCurrentProcessId()));
}

inline bool downloadAndStageRelease (const ReleaseInfo& info,
                                     std::filesystem::path& outStageDir,
                                     const std::function<void (int pct)>& onProgress,
                                     const std::atomic<bool>* cancel,
                                     std::string& errorOut)
{
    if (! info.valid || info.normalizedVer.empty())
    {
        errorOut = "업데이트 릴리스 정보가 올바르지 않아요.";
        return false;
    }
    if (! isHex64 (info.zipSha256))
    {
        errorOut = "릴리스 SHA-256 해시가 없어 안전을 위해 설치하지 않았어요.";
        return false;
    }
    outStageDir = defaultStageDirForVersion (info.normalizedVer);
    const auto zipPath = outStageDir.parent_path()
                       / wideFromUtf8 ("LucidField-dl-v" + info.normalizedVer + "-" + std::to_string (GetCurrentProcessId()) + ".zip");
    std::error_code ec;
    std::filesystem::remove (zipPath, ec);

    if (! detail::winHttpDownload (info.zipUrl, "application/octet-stream", kMaxZipBytes,
                                   nullptr, &zipPath, onProgress, cancel, errorOut))
    {
        std::filesystem::remove (zipPath, ec);
        return false;
    }
    const bool ok = verifyAndStageLocalZip (zipPath, info.zipSha256, outStageDir, errorOut);
    std::filesystem::remove (zipPath, ec);
    return ok;
}

//------------------------------------------------------------------------------
// Runtime guards & Install topology detection
inline bool isMeasuringActive (const std::string& sigFolder)
{
    std::string raw;
    if (! xtc::ht::readTextFileResilient (joinPath (sigFolder, "LucidField-measuring.flag"), raw))
        return false;
    try
    {
        const int64_t untilMs = std::stoll (raw);
        return untilMs > xtc::ht::nowEpochMs();
    }
    catch (...) { return false; }
}

inline bool isEqualizerApoEditorRunning()
{
    HANDLE snap = CreateToolhelp32Snapshot (TH32CS_SNAPPROCESS, 0);
    if (snap == INVALID_HANDLE_VALUE) return false;
    PROCESSENTRY32W pe {};
    pe.dwSize = sizeof (pe);
    bool found = false;
    if (Process32FirstW (snap, &pe))
    {
        do
        {
            if (toLowerWide (pe.szExeFile) == L"editor.exe")
            {
                HANDLE hProc = OpenProcess (PROCESS_QUERY_LIMITED_INFORMATION, FALSE, pe.th32ProcessID);
                if (hProc != nullptr)
                {
                    wchar_t img[MAX_PATH * 2] = {};
                    DWORD sz = (DWORD) (sizeof (img) / sizeof (img[0]));
                    if (QueryFullProcessImageNameW (hProc, 0, img, &sz))
                    {
                        if (toLowerWide (img).find (L"equalizerapo") != std::wstring::npos)
                            found = true;
                    }
                    CloseHandle (hProc);
                }
                else
                {
                    // If we can't query image path (elevated Editor.exe), play safe and treat it as running
                    found = true;
                }
                if (found) break;
            }
        } while (Process32NextW (snap, &pe));
    }
    CloseHandle (snap);
    return found;
}

inline bool canWriteDirectory (const std::filesystem::path& dir)
{
    std::error_code ec;
    if (! std::filesystem::is_directory (dir, ec)) return false;
    const auto probe = dir / (L".lf_write_probe_" + std::to_wstring (GetCurrentProcessId()) + L".tmp");
    HANDLE h = CreateFileW (probe.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS,
                            FILE_ATTRIBUTE_TEMPORARY | FILE_FLAG_DELETE_ON_CLOSE, nullptr);
    if (h == INVALID_HANDLE_VALUE) return false;
    CloseHandle (h);
    return true;
}

inline std::string readRegistryString (HKEY root, const wchar_t* subKey, const wchar_t* valName)
{
    HKEY hk = nullptr;
    if (RegOpenKeyExW (root, subKey, 0, KEY_READ | KEY_WOW64_64KEY, &hk) != ERROR_SUCCESS
        && RegOpenKeyExW (root, subKey, 0, KEY_READ, &hk) != ERROR_SUCCESS)
        return {};
    wchar_t buf[1024] = {};
    DWORD cb = sizeof (buf);
    DWORD type = 0;
    std::string out;
    if (RegQueryValueExW (hk, valName, nullptr, &type, reinterpret_cast<LPBYTE> (buf), &cb) == ERROR_SUCCESS
        && (type == REG_SZ || type == REG_EXPAND_SZ) && cb >= sizeof (wchar_t))
    {
        const size_t chars = cb / sizeof (wchar_t);
        std::wstring ws (buf, chars > 0 && buf[chars - 1] == L'\0' ? chars - 1 : chars);
        out = utf8FromWide (ws);
    }
    RegCloseKey (hk);
    return out;
}

inline InstallTopology detectInstallTopology (const std::string& loadedModulePathUtf8 = {})
{
    InstallTopology topo;
    topo.eqApoConfigDir  = readRegistryString (HKEY_LOCAL_MACHINE, L"SOFTWARE\\EqualizerAPO", L"ConfigPath");
    topo.eqApoInstallDir = readRegistryString (HKEY_LOCAL_MACHINE, L"SOFTWARE\\EqualizerAPO", L"InstallPath");

    wchar_t envBuf[MAX_PATH] = {};
    if (GetEnvironmentVariableW (L"CommonProgramFiles", envBuf, MAX_PATH) > 0)
        topo.commonVst3Dir = utf8FromWide (std::wstring (envBuf) + L"\\VST3");
    if (GetEnvironmentVariableW (L"LOCALAPPDATA", envBuf, MAX_PATH) > 0)
    {
        const std::wstring localApp (envBuf);
        topo.userVst3Dir = utf8FromWide (localApp + L"\\Programs\\Common\\VST3");
        // Fallback when HKLM\SOFTWARE\EqualizerAPO is absent (matches HeadTrackBridge.h:460)
        if (topo.eqApoConfigDir.empty())
        {
            std::error_code fallbackEc;
            const auto xtCfg = std::filesystem::path (localApp) / L"EqualizerAPO-XT" / L"config";
            if (std::filesystem::is_regular_file (xtCfg / L"config.txt", fallbackEc) && ! fallbackEc)
                topo.eqApoConfigDir = utf8FromWide (xtCfg.wstring());
        }
    }

    std::error_code ec;
    if (! topo.userVst3Dir.empty())
    {
        const auto uv = std::filesystem::u8path (topo.userVst3Dir) / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidField.vst3";
        topo.hasUserVst3 = std::filesystem::is_regular_file (uv, ec) && ! ec;
    }

    if (! loadedModulePathUtf8.empty())
    {
        const auto p = std::filesystem::u8path (loadedModulePathUtf8);
        if (toLowerWide (p.filename().wstring()) == L"lucidfield.exe")
        {
            topo.standaloneExePath = loadedModulePathUtf8;
            topo.hasStandaloneExe  = true;
        }
    }

    if (! topo.eqApoConfigDir.empty())
    {
        const auto cfgDir = std::filesystem::u8path (topo.eqApoConfigDir);
        const auto cfgTxt = cfgDir / L"config.txt";
        if (std::filesystem::is_regular_file (cfgTxt, ec) && ! ec)
        {
            // Verify Equalizer APO config (or its same-dir Include: files) actually references LucidField/ClearXTC
            // so Standalone/DAW users who happen to have unrelated Equalizer APO configs aren't misclassified as eqApoXt.
            bool eqRefsLucid = false;
            std::vector<std::filesystem::path> seen;
            auto scanInc = [&] (auto&& self, const std::filesystem::path& fPath, int depth) -> void
            {
                if (eqRefsLucid || depth > 3) return;
                std::error_code sEc;
                if (! std::filesystem::is_regular_file (fPath, sEc) || sEc) return;
                const auto canon = std::filesystem::weakly_canonical (fPath, sEc);
                for (const auto& s : seen) if (toLowerWide (s.wstring()) == toLowerWide (canon.wstring())) return;
                seen.push_back (canon);
                std::string txt;
                if (! xtc::ht::readTextFileResilient (utf8FromWide (canon.wstring()), txt)) return;
                const std::string low = toLowerAscii (txt);
                if (low.find ("lucidfield") != std::string::npos || low.find ("clearxtc") != std::string::npos)
                {
                    eqRefsLucid = true;
                    return;
                }
                std::istringstream iss (txt);
                std::string ln;
                while (std::getline (iss, ln))
                {
                    if (! ln.empty() && ln.back() == '\r') ln.pop_back();
                    size_t i = 0;
                    while (i < ln.size() && (ln[i] == ' ' || ln[i] == '\t')) ++i;
                    if (toLowerAscii (ln).compare (i, 8, "include:") == 0)
                    {
                        i += 8;
                        while (i < ln.size() && (ln[i] == ' ' || ln[i] == '\t')) ++i;
                        std::string inc = ln.substr (i);
                        while (! inc.empty() && (inc.back() == ' ' || inc.back() == '\t')) inc.pop_back();
                        if (inc.size() >= 2 && inc.front() == '"' && inc.back() == '"') inc = inc.substr (1, inc.size() - 2);
                        if (! inc.empty())
                        {
                            std::filesystem::path incP = std::filesystem::u8path (inc);
                            if (incP.is_relative()) incP = canon.parent_path() / incP;
                            self (self, incP, depth + 1);
                        }
                    }
                }
            };
            scanInc (scanInc, cfgTxt, 0);
            if (eqRefsLucid || (! topo.hasStandaloneExe && ! topo.hasUserVst3))
                topo.kind = canWriteDirectory (cfgDir) ? InstallKind::eqApoXt : InstallKind::eqApoAdmin;
        }
    }
    if (topo.kind == InstallKind::unknown)
    {
        if (! topo.commonVst3Dir.empty())
        {
            const auto cv = std::filesystem::u8path (topo.commonVst3Dir) / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidField.vst3";
            if (std::filesystem::is_regular_file (cv, ec) && ! ec)
                topo.kind = InstallKind::eqApoAdmin;
        }
    }
    if (topo.kind == InstallKind::unknown && (topo.hasUserVst3 || topo.hasStandaloneExe))
        topo.kind = InstallKind::standaloneOnly;
    return topo;
}

//------------------------------------------------------------------------------
// Equalizer APO config.txt atomic DLL path rewriter (preserves all other lines & ChunkData/gain!)
inline bool rewriteConfigTxtPluginPath (const std::string& configText, const std::string& newDllPath,
                                        std::string& outText, int& replacedCount)
{
    replacedCount = 0;
    const bool needsQuotes = (newDllPath.find (' ') != std::string::npos);
    const std::string formattedLib = needsQuotes ? ("\"" + newDllPath + "\"") : newDllPath;

    outText.clear();
    outText.reserve (configText.size() + 256);

    size_t pos = 0;
    while (pos < configText.size())
    {
        size_t nl = configText.find ('\n', pos);
        const bool hasNl = (nl != std::string::npos);
        const size_t lineEnd = hasNl ? nl : configText.size();
        const bool hasCr = (lineEnd > pos && configText[lineEnd - 1] == '\r');
        const size_t textEnd = hasCr ? (lineEnd - 1) : lineEnd;
        const std::string line = configText.substr (pos, textEnd - pos);

        // Parse: ^[ \t]*#?[ \t]*VSTPlugin:[ \t]*Library[ \t]+(<quoted-or-token>) (tolerating optional UTF-8 BOM on line 1)
        size_t i = 0;
        if (pos == 0 && line.size() >= 3
            && (unsigned char) line[0] == 0xEF && (unsigned char) line[1] == 0xBB && (unsigned char) line[2] == 0xBF)
            i = 3;
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) ++i;
        if (i < line.size() && line[i] == '#') { ++i; while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) ++i; }

        bool matched = false;
        const std::string lowerLine = toLowerAscii (line);
        if (lowerLine.compare (i, 10, "vstplugin:") == 0)
        {
            i += 10;
            while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) ++i;
            if (lowerLine.compare (i, 7, "library") == 0
                && (i + 7 < line.size() && (line[i + 7] == ' ' || line[i + 7] == '\t')))
            {
                i += 7;
                while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) ++i;
                const size_t tokStart = i;
                size_t tokEnd = i;
                if (i < line.size() && line[i] == '"')
                {
                    ++i;
                    while (i < line.size() && line[i] != '"') ++i;
                    if (i < line.size()) ++i;
                    tokEnd = i;
                }
                else
                {
                    while (i < line.size() && line[i] != ' ' && line[i] != '\t') ++i;
                    tokEnd = i;
                }
                const std::string tokLower = lowerLine.substr (tokStart, tokEnd - tokStart);
                if (tokEnd > tokStart
                    && (tokLower.find ("lucidfield") != std::string::npos || tokLower.find ("clearxtc") != std::string::npos))
                {
                    outText.append (line, 0, tokStart);
                    outText.append (formattedLib);
                    outText.append (line, tokEnd, line.size() - tokEnd);
                    ++replacedCount;
                    matched = true;
                }
            }
        }
        if (! matched)
            outText.append (line);
        if (hasCr) outText.push_back ('\r');
        if (hasNl) outText.push_back ('\n');
        pos = hasNl ? (nl + 1) : configText.size();
    }
    return true;
}

inline std::string currentTimestampCompact()
{
    const std::time_t t = std::time (nullptr);
    std::tm lt {};
    localtime_s (&lt, &t);
    char buf[32] = {};
    std::snprintf (buf, sizeof (buf), "%04d%02d%02d-%02d%02d%02d",
                   lt.tm_year + 1900, lt.tm_mon + 1, lt.tm_mday, lt.tm_hour, lt.tm_min, lt.tm_sec);
    return buf;
}

inline void purgeStaleOldFiles (const std::filesystem::path& rootDir) noexcept
{
    std::error_code ec;
    if (rootDir.empty() || ! std::filesystem::is_directory (rootDir, ec)) return;
    for (const auto& entry : std::filesystem::recursive_directory_iterator (rootDir, ec))
    {
        if (! entry.is_regular_file (ec)) continue;
        const auto fn = toLowerWide (entry.path().filename().wstring());
        if (fn.size() > 4 && fn.substr (fn.size() - 4) == L".old")
        {
            std::error_code rmEc;
            std::filesystem::remove (entry.path(), rmEc);
        }
    }
}

inline void purgeStaleTempUpdaters() noexcept
{
    wchar_t tmp[MAX_PATH] = {};
    if (GetTempPathW (MAX_PATH, tmp) == 0) return;
    const std::wstring selfName = [] ()
    {
        wchar_t mod[MAX_PATH * 2] = {};
        GetModuleFileNameW (nullptr, mod, (DWORD) (sizeof (mod) / sizeof (mod[0])));
        return toLowerWide (std::filesystem::path (mod).filename().wstring());
    }();
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator (std::filesystem::path (tmp), ec))
    {
        if (! entry.is_regular_file (ec)) continue;
        const auto fn = toLowerWide (entry.path().filename().wstring());
        if (fn != selfName && fn.rfind (L"lucidfieldupdater-", 0) == 0 && fn.size() > 4 && fn.substr (fn.size() - 4) == L".exe")
        {
            std::error_code rmEc;
            std::filesystem::remove (entry.path(), rmEc);
        }
    }
}

// Atomic NTFS rename-aside file copy that succeeds even while the target .exe/.vst3 is mapped in memory.
inline bool copyFileRenameAside (const std::filesystem::path& src, const std::filesystem::path& dst)
{
    std::error_code ec;
    std::filesystem::create_directories (dst.parent_path(), ec);
    if (std::filesystem::copy_file (src, dst, std::filesystem::copy_options::overwrite_existing, ec) && ! ec)
        return true;
    const auto oldPath = std::filesystem::path (dst.wstring() + L".old");
    MoveFileExW (dst.c_str(), oldPath.c_str(), MOVEFILE_REPLACE_EXISTING);
    ec.clear();
    const bool ok = std::filesystem::copy_file (src, dst, std::filesystem::copy_options::overwrite_existing, ec) && ! ec;
    std::error_code rmEc;
    std::filesystem::remove (oldPath, rmEc);   // succeeds if already unmapped; otherwise cleaned on next startup
    return ok;
}

inline bool copyTreeRenameAside (const std::filesystem::path& srcDir, const std::filesystem::path& dstDir)
{
    std::error_code ec;
    if (! std::filesystem::is_directory (srcDir, ec)) return false;
    purgeStaleOldFiles (dstDir);
    std::filesystem::create_directories (dstDir, ec);
    for (const auto& entry : std::filesystem::recursive_directory_iterator (srcDir, ec))
    {
        const auto rel = std::filesystem::relative (entry.path(), srcDir, ec);
        if (ec) return false;
        const auto target = dstDir / rel;
        if (entry.is_directory (ec))
        {
            std::filesystem::create_directories (target, ec);
        }
        else if (entry.is_regular_file (ec))
        {
            if (! copyFileRenameAside (entry.path(), target))
                return false;
        }
    }
    return true;
}

inline bool spawnTrackerProcess (const std::filesystem::path& exe, DWORD waitOldPid = 0, bool dropAdminViaExplorer = false)
{
    std::error_code ec;
    if (exe.empty() || ! std::filesystem::is_regular_file (exe, ec)) return false;
    std::wstring cmd = L"\"" + exe.wstring() + L"\" --background";
    if (waitOldPid != 0)
        cmd += L" --wait-pid " + std::to_wstring (waitOldPid);

    if (dropAdminViaExplorer)
    {
        // 37-5: Enable SeImpersonatePrivilege on our elevated token and call CreateProcessWithTokenW
        // without illegal DETACHED_PROCESS (which fails 100% with ERROR_INVALID_PARAMETER = 87).
        HANDLE hSelfTok = nullptr;
        if (OpenProcessToken (GetCurrentProcess(), TOKEN_ADJUST_PRIVILEGES | TOKEN_QUERY, &hSelfTok))
        {
            TOKEN_PRIVILEGES tp {};
            if (LookupPrivilegeValueW (nullptr, L"SeImpersonatePrivilege", &tp.Privileges[0].Luid))
            {
                tp.PrivilegeCount = 1;
                tp.Privileges[0].Attributes = SE_PRIVILEGE_ENABLED;
                AdjustTokenPrivileges (hSelfTok, FALSE, &tp, sizeof (tp), nullptr, nullptr);
            }
            CloseHandle (hSelfTok);
        }
        HWND shellWnd = GetShellWindow();
        DWORD shellPid = 0;
        if (shellWnd != nullptr && GetWindowThreadProcessId (shellWnd, &shellPid) != 0 && shellPid != 0)
        {
            HANDLE hShell = OpenProcess (PROCESS_QUERY_LIMITED_INFORMATION, FALSE, shellPid);
            if (hShell != nullptr)
            {
                HANDLE hShellTok = nullptr;
                if (OpenProcessToken (hShell, TOKEN_DUPLICATE, &hShellTok))
                {
                    HANDLE hPrimTok = nullptr;
                    if (DuplicateTokenEx (hShellTok, TOKEN_QUERY | TOKEN_ASSIGN_PRIMARY | TOKEN_DUPLICATE | TOKEN_ADJUST_DEFAULT | TOKEN_ADJUST_SESSIONID,
                                          nullptr, SecurityImpersonation, TokenPrimary, &hPrimTok))
                    {
                        STARTUPINFOW si {}; si.cb = sizeof (si);
                        PROCESS_INFORMATION pi {};
                        std::wstring cmdMut = cmd;
                        const bool ok = CreateProcessWithTokenW (hPrimTok, 0, exe.c_str(), cmdMut.data(),
                                                                 CREATE_NO_WINDOW,
                                                                 nullptr, nullptr, &si, &pi) != FALSE;
                        if (ok) { CloseHandle (pi.hThread); CloseHandle (pi.hProcess); }
                        CloseHandle (hPrimTok);
                        CloseHandle (hShellTok);
                        CloseHandle (hShell);
                        if (ok) return true;
                    }
                    else
                    {
                        CloseHandle (hShellTok);
                        CloseHandle (hShell);
                    }
                }
                else
                {
                    CloseHandle (hShell);
                }
            }
        }
    }

    STARTUPINFOW si {}; si.cb = sizeof (si);
    PROCESS_INFORMATION pi {};
    std::wstring cmdMut = cmd;
    if (CreateProcessW (exe.c_str(), cmdMut.data(), nullptr, nullptr, FALSE,
                        CREATE_NO_WINDOW | DETACHED_PROCESS, nullptr, nullptr, &si, &pi))
    {
        CloseHandle (pi.hThread);
        CloseHandle (pi.hProcess);
        return true;
    }
    return false;
}

inline std::string resolveCurrentTrackerExeUtf8()
{
    wchar_t mod[MAX_PATH * 2] = {};
    if (GetModuleFileNameW (nullptr, mod, (DWORD) (sizeof (mod) / sizeof (mod[0]))) > 0)
    {
        const std::filesystem::path self (mod);
        if (toLowerWide (self.filename().wstring()) == L"lucidfieldtracker.exe")
            return utf8FromWide (self.wstring());
    }
    const auto found = xtc::ht::findTrackerExePath();
    return found.empty() ? std::string() : utf8FromWide (found);
}

// Offline-testable Equalizer APO-XT atomic hot-swap installer (zero UAC, zero Audiosrv restart!).
inline bool applyStagedUpdateToEqApoXt (const std::filesystem::path& stageDir,
                                        const std::string& versionStr,
                                        const std::filesystem::path& eqApoConfigDir,
                                        const std::filesystem::path& userVst3Dir,
                                        const std::filesystem::path& standaloneExePath,
                                        const std::string& stamp,
                                        std::filesystem::path& outNewBundleDir,
                                        std::string& errorOut)
{
    std::error_code ec;
    const auto srcBundle = stageDir / L"LucidField.vst3";
    if (! std::filesystem::is_directory (srcBundle, ec))
    {
        errorOut = "스테이징된 LucidField.vst3 폴더가 없어요.";
        return false;
    }

    const auto vstDir = eqApoConfigDir / L"VST3";
    std::filesystem::create_directories (vstDir, ec);
    const std::string folderName = "LucidField-v" + versionStr + "-" + (stamp.empty() ? currentTimestampCompact() : stamp) + ".vst3";
    outNewBundleDir = vstDir / wideFromUtf8 (folderName);
    std::filesystem::create_directories (outNewBundleDir, ec);
    std::filesystem::copy (srcBundle, outNewBundleDir,
                           std::filesystem::copy_options::recursive | std::filesystem::copy_options::overwrite_existing, ec);
    if (ec)
    {
        errorOut = "새 VST3 번들을 Equalizer APO-XT 폴더에 복사하지 못했어요.";
        return false;
    }

    const auto newDll = outNewBundleDir / L"Contents" / L"x86_64-win" / L"LucidField.vst3";
    if (! std::filesystem::is_regular_file (newDll, ec) || ec)
    {
        errorOut = "복사된 VST3 파일 검증에 실패했어요.";
        return false;
    }

    const auto cfgPath = eqApoConfigDir / L"config.txt";
    // Collect config.txt + any bounded same-directory Include: sub-files so Include:-based setups rewrite & stay protected
    std::vector<std::filesystem::path> eqCfgFiles;
    auto collectIncludes = [&] (auto&& self, const std::filesystem::path& filePath, int depth) -> void
    {
        if (depth > 3) return;
        std::error_code fEc;
        if (! std::filesystem::is_regular_file (filePath, fEc) || fEc) return;
        const auto canon = std::filesystem::weakly_canonical (filePath, fEc);
        const auto rootCanon = std::filesystem::weakly_canonical (eqApoConfigDir, fEc);
        if (! rootCanon.empty() && toLowerWide (canon.wstring()).rfind (toLowerWide (rootCanon.wstring()), 0) != 0)
            return;
        for (const auto& seen : eqCfgFiles)
            if (toLowerWide (seen.wstring()) == toLowerWide (canon.wstring())) return;
        eqCfgFiles.push_back (canon);
        std::string txt;
        if (! xtc::ht::readTextFileResilient (utf8FromWide (canon.wstring()), txt)) return;
        std::istringstream iss (txt);
        std::string ln;
        bool firstLine = true;
        while (std::getline (iss, ln))
        {
            if (! ln.empty() && ln.back() == '\r') ln.pop_back();
            size_t i = 0;
            if (firstLine && ln.size() >= 3 && (unsigned char) ln[0] == 0xEF && (unsigned char) ln[1] == 0xBB && (unsigned char) ln[2] == 0xBF)
                i = 3;
            firstLine = false;
            while (i < ln.size() && (ln[i] == ' ' || ln[i] == '\t')) ++i;
            if (toLowerAscii (ln).compare (i, 8, "include:") == 0)
            {
                i += 8;
                while (i < ln.size() && (ln[i] == ' ' || ln[i] == '\t')) ++i;
                std::string inc = ln.substr (i);
                while (! inc.empty() && (inc.back() == ' ' || inc.back() == '\t')) inc.pop_back();
                if (inc.size() >= 2 && inc.front() == '"' && inc.back() == '"')
                    inc = inc.substr (1, inc.size() - 2);
                if (! inc.empty())
                {
                    std::filesystem::path incPath = std::filesystem::u8path (inc);
                    if (incPath.is_relative()) incPath = canon.parent_path() / incPath;
                    self (self, incPath, depth + 1);
                }
            }
        }
    };
    collectIncludes (collectIncludes, cfgPath, 0);

    int totalRep = 0;
    const std::string bakStamp = stamp.empty() ? currentTimestampCompact() : stamp;
    for (const auto& fPath : eqCfgFiles)
    {
        std::string curCfg;
        if (! xtc::ht::readTextFileResilient (utf8FromWide (fPath.wstring()), curCfg))
        {
            if (fPath == eqCfgFiles.front())
            {
                errorOut = "Equalizer APO config.txt를 읽지 못했어요.";
                return false;
            }
            continue;
        }
        std::string newCfg;
        int nRep = 0;
        rewriteConfigTxtPluginPath (curCfg, utf8FromWide (newDll.wstring()), newCfg, nRep);
        if (nRep > 0)
        {
            const auto bakPath = fPath.parent_path() / wideFromUtf8 (utf8FromWide (fPath.filename().wstring()) + ".bak-" + bakStamp);
            xtc::ht::writeBytesResilient (utf8FromWide (bakPath.wstring()), curCfg.data(), curCfg.size());
            if (! xtc::ht::writeBytesResilient (utf8FromWide (fPath.wstring()), newCfg.data(), newCfg.size()))
            {
                errorOut = "Equalizer APO config.txt를 원자적으로 교체하지 못했어요.";
                return false;
            }
            totalRep += nRep;
        }
    }
    if (! eqCfgFiles.empty() && totalRep == 0)
    {
        // Clean up the newly copied bundle so aborted runs never leave orphaned 15+ MB bundles behind
        std::filesystem::remove_all (outNewBundleDir, ec);
        outNewBundleDir.clear();
        errorOut = "Equalizer APO config.txt에서 LucidField 항목을 찾지 못해 자동 교체를 중단했어요.";
        return false;
    }

    // Also update optional user DAW VST3 & standalone LucidField.exe via NTFS rename-aside (never fails on mapped binaries!)
    if (! userVst3Dir.empty())
    {
        const auto dstUserVst = userVst3Dir / L"LucidField.vst3";
        if (std::filesystem::is_directory (dstUserVst, ec) && ! ec)
            copyTreeRenameAside (srcBundle, dstUserVst);
    }
    if (! standaloneExePath.empty())
    {
        const auto srcExe = stageDir / L"LucidField.exe";
        if (std::filesystem::is_regular_file (srcExe, ec) && ! ec && std::filesystem::is_regular_file (standaloneExePath, ec))
            copyFileRenameAside (srcExe, standaloneExePath);
    }

    // Safe old bundle cleanup:
    //  - Never half-delete a bundle whose LucidField.vst3 DLL is still mapped by AUDIODG.EXE!
    //  - Protect bundles referenced in config.txt OR any Include: sub-file!
    //  - Keep the 1 newest previous bundle intact for manual rollback when >= 2 old bundles exist.
    std::string cfgLower;
    for (const auto& fPath : eqCfgFiles)
    {
        std::string part;
        if (xtc::ht::readTextFileResilient (utf8FromWide (fPath.wstring()), part))
        {
            cfgLower += toLowerAscii (part);
            cfgLower.push_back ('\n');
        }
    }
    const std::wstring newNameLower = toLowerWide (outNewBundleDir.filename().wstring());
    std::vector<std::pair<std::filesystem::file_time_type, std::filesystem::path>> oldBundles;
    for (const auto& entry : std::filesystem::directory_iterator (vstDir, ec))
    {
        if (! entry.is_directory (ec)) continue;
        const std::wstring bn = toLowerWide (entry.path().filename().wstring());
        if (bn == newNameLower) continue;
        const bool isOurs = (bn.rfind (L"lucidfield", 0) == 0 || bn.rfind (L"clearxtc", 0) == 0)
                         && bn.size() > 5 && bn.substr (bn.size() - 5) == L".vst3";
        if (! isOurs) continue;
        if (cfgLower.find (toLowerAscii (utf8FromWide (bn))) != std::string::npos) continue;
        std::error_code tEc;
        oldBundles.push_back ({ entry.last_write_time (tEc), entry.path() });
    }
    std::sort (oldBundles.begin(), oldBundles.end(),
               [] (const auto& a, const auto& b) { return a.first > b.first; });   // newest first
    const size_t keepRollback = (oldBundles.size() > 1) ? 1u : 0u;
    for (size_t idx = keepRollback; idx < oldBundles.size(); ++idx)
    {
        const auto& bp = oldBundles[idx].second;
        const auto innerDll = bp / L"Contents" / L"x86_64-win" / L"LucidField.vst3";
        std::error_code rmEc;
        if (std::filesystem::is_regular_file (innerDll, rmEc) && ! rmEc)
        {
            // Probe-delete the VST3 DLL FIRST: if AUDIODG.EXE still maps it, leave the entire bundle intact (no half-deleted bundle!)
            if (! std::filesystem::remove (innerDll, rmEc) || rmEc)
                continue;
        }
        rmEc.clear();
        std::filesystem::remove_all (bp, rmEc);
    }

    // Prune older *.bak-* files across config.txt and any Include: sub-files, keeping the 3 most recent backups per file
    for (const auto& fPath : eqCfgFiles)
    {
        const std::wstring prefix = toLowerWide (fPath.filename().wstring()) + L".bak-";
        std::vector<std::pair<std::filesystem::file_time_type, std::filesystem::path>> oldBaks;
        for (const auto& entry : std::filesystem::directory_iterator (fPath.parent_path(), ec))
        {
            if (! entry.is_regular_file (ec)) continue;
            const std::wstring fn = toLowerWide (entry.path().filename().wstring());
            if (fn.rfind (prefix, 0) == 0)
            {
                std::error_code tEc;
                oldBaks.push_back ({ entry.last_write_time (tEc), entry.path() });
            }
        }
        std::sort (oldBaks.begin(), oldBaks.end(),
                   [] (const auto& a, const auto& b) { return a.first > b.first; });
        for (size_t idx = 3; idx < oldBaks.size(); ++idx)
        {
            std::error_code rmEc;
            std::filesystem::remove (oldBaks[idx].second, rmEc);
        }
    }
    return true;
}

// Program Files Equalizer APO elevated updater (stops Audiosrv, rename-aside replaces Common Files\VST3, always restarts Audiosrv).
inline bool applyStagedUpdateAdmin (const std::filesystem::path& stageDir,
                                    const std::filesystem::path& commonVst3Dir,
                                    std::string& errorOut)
{
    std::error_code ec;
    const auto srcBundle = stageDir / L"LucidField.vst3";
    if (! std::filesystem::is_directory (srcBundle, ec))
    {
        errorOut = "스테이징된 LucidField.vst3 폴더가 없어요.";
        return false;
    }

    SC_HANDLE scm = OpenSCManagerW (nullptr, nullptr, SC_MANAGER_CONNECT);
    SC_HANDLE svc = scm ? OpenServiceW (scm, L"Audiosrv", SERVICE_STOP | SERVICE_START | SERVICE_QUERY_STATUS) : nullptr;
    bool stoppedAudio = false;
    if (svc != nullptr)
    {
        SERVICE_STATUS ss {};
        if (ControlService (svc, SERVICE_CONTROL_STOP, &ss))
        {
            stoppedAudio = true;
            for (int i = 0; i < 50; ++i)
            {
                if (QueryServiceStatus (svc, &ss) && ss.dwCurrentState == SERVICE_STOPPED) break;
                Sleep (200);
            }
        }
    }

    const auto dstBundle = commonVst3Dir / L"LucidField.vst3";
    const bool copyOk = copyTreeRenameAside (srcBundle, dstBundle);
    if (! copyOk)
        errorOut = "Program Files VST3 폴더에 복사하지 못했어요.";

    if (svc != nullptr)
    {
        if (stoppedAudio)
            StartServiceW (svc, 0, nullptr);
        CloseServiceHandle (svc);
    }
    if (scm != nullptr)
        CloseServiceHandle (scm);
    return copyOk;
}

inline bool launchDetachedUpdater (const std::filesystem::path& stageDir,
                                   const std::string& versionStr,
                                   const std::string& sigFolder,
                                   DWORD waitTrackerPid,
                                   DWORD waitUiPid,
                                   const std::string& relaunchUiExe,
                                   bool needAdmin,
                                   std::string& errorOut,
                                   const std::string& oldTrackerExeUtf8 = {})
{
    std::error_code ec;
    const auto stagedTracker = stageDir / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe";
    if (! std::filesystem::is_regular_file (stagedTracker, ec) || ec)
    {
        errorOut = "스테이징된 업데이터 실행 파일이 없어요.";
        return false;
    }
    wchar_t tmpDir[MAX_PATH] = {};
    GetTempPathW (MAX_PATH, tmpDir);
    const auto updaterCopy = std::filesystem::path (tmpDir)
                           / wideFromUtf8 ("LucidFieldUpdater-v" + versionStr + "-" + std::to_string (GetCurrentProcessId()) + ".exe");
    std::filesystem::copy_file (stagedTracker, updaterCopy, std::filesystem::copy_options::overwrite_existing, ec);
    if (ec)
    {
        errorOut = "임시 업데이터 파일을 복사하지 못했어요.";
        return false;
    }

    const std::string oldTrk = oldTrackerExeUtf8.empty() ? resolveCurrentTrackerExeUtf8() : oldTrackerExeUtf8;
    const bool selfElevating = needAdmin && (waitTrackerPid != 0 && waitTrackerPid == GetCurrentProcessId());

    std::wstring args = L"--apply-update \"" + stageDir.wstring() + L"\" --version \"" + wideFromUtf8 (versionStr)
                      + L"\" --sig-dir \"" + wideFromUtf8 (sigFolder) + L"\"";
    if (waitTrackerPid != 0) args += L" --wait-pid " + std::to_wstring (waitTrackerPid);
    if (waitUiPid != 0)      args += L" --wait-ui-pid " + std::to_wstring (waitUiPid);
    if (! relaunchUiExe.empty()) args += L" --relaunch-ui \"" + wideFromUtf8 (relaunchUiExe) + L"\"";
    if (! oldTrk.empty())        args += L" --old-tracker \"" + wideFromUtf8 (oldTrk) + L"\"";
    if (needAdmin)               args += L" --admin";
    if (selfElevating)           args += L" --relaunch-tracker-non-elevated";

    if (needAdmin)
    {
        SHELLEXECUTEINFOW sei {};
        sei.cbSize       = sizeof (sei);
        sei.fMask        = selfElevating ? 0u : SEE_MASK_NOCLOSEPROCESS;
        sei.lpVerb       = L"runas";
        sei.lpFile       = updaterCopy.c_str();
        sei.lpParameters = args.c_str();
        sei.nShow        = SW_HIDE;
        if (! ShellExecuteExW (&sei))
        {
            std::filesystem::remove (updaterCopy, ec);
            errorOut = "관리자 권한 승인이 취소됐어요.";
            return false;
        }
        if (selfElevating)
        {
            // Do NOT wait on the elevated child (avoid 6 s self-deadlock!): caller will exit immediately
            // and the elevated updater will finish + relaunch the new tracker non-elevated via Explorer's token.
            if (sei.hProcess != nullptr) CloseHandle (sei.hProcess);
            return true;
        }
        if (sei.hProcess != nullptr)
        {
            WaitForSingleObject (sei.hProcess, 60000);
            DWORD ecAdmin = 1;
            GetExitCodeProcess (sei.hProcess, &ecAdmin);
            CloseHandle (sei.hProcess);
            std::filesystem::remove (updaterCopy, ec);
            if (ecAdmin == 2)
            {
                errorOut = "Equalizer APO 편집기나 측정이 열려 있어 보류됐어요. 닫은 뒤 다시 설치해 주세요.";
                return false;
            }
            if (ecAdmin != 0)
            {
                errorOut = "관리자 권한 업데이트 적용에 실패했어요.";
                return false;
            }
            // Refresh HKCU Run & relaunch tracker cleanly in the non-elevated user session!
            const auto topo = detectInstallTopology (relaunchUiExe);
            const auto newTrk = std::filesystem::u8path (topo.commonVst3Dir) / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe";
            const auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
            const bool wantDaemon = pcfg.enabled || isAutoUpdateEnabled (sigFolder);
            xtc::ht::syncTrackerAutostartRegistry (wantDaemon, newTrk.wstring());
            if (wantDaemon)
                spawnTrackerProcess (newTrk, waitTrackerPid, false);
        }
        return true;
    }

    std::wstring fullCmd = L"\"" + updaterCopy.wstring() + L"\" " + args;
    STARTUPINFOW si {};
    si.cb = sizeof (si);
    PROCESS_INFORMATION pi {};
    if (! CreateProcessW (updaterCopy.c_str(), fullCmd.data(), nullptr, nullptr, FALSE,
                          CREATE_NO_WINDOW | DETACHED_PROCESS, nullptr, nullptr, &si, &pi))
    {
        errorOut = "업데이터 프로세스를 실행하지 못했어요.";
        return false;
    }
    CloseHandle (pi.hThread);
    CloseHandle (pi.hProcess);
    return true;
}

inline int runApplyUpdateCli (int argc, const std::vector<std::wstring>& argv)
{
    purgeStaleTempUpdaters();

    std::wstring stageDirW, versionW, sigDirW, relaunchUiW, oldTrackerW;
    DWORD waitPid = 0, waitUiPid = 0;
    bool isAdminMode = false, relaunchNonElevated = false;

    for (int i = 1; i < argc; ++i)
    {
        if      (argv[(size_t) i] == L"--apply-update" && i + 1 < argc) stageDirW   = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--version"      && i + 1 < argc) versionW    = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--sig-dir"      && i + 1 < argc) sigDirW     = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--relaunch-ui"  && i + 1 < argc) relaunchUiW = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--old-tracker"  && i + 1 < argc) oldTrackerW = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--wait-pid"     && i + 1 < argc) waitPid     = (DWORD) std::wcstoul (argv[(size_t) ++i].c_str(), nullptr, 10);
        else if (argv[(size_t) i] == L"--wait-ui-pid"  && i + 1 < argc) waitUiPid   = (DWORD) std::wcstoul (argv[(size_t) ++i].c_str(), nullptr, 10);
        else if (argv[(size_t) i] == L"--admin")                        isAdminMode = true;
        else if (argv[(size_t) i] == L"--relaunch-tracker-non-elevated") relaunchNonElevated = true;
    }

    const std::string sigFolder  = sigDirW.empty() ? xtc::ht::defaultSignalFolderUtf8() : utf8FromWide (sigDirW);
    const std::string versionStr = utf8FromWide (versionW);
    const std::filesystem::path stageDir (stageDirW);

    auto waitForPid = [] (DWORD pid)
    {
        if (pid == 0 || pid == GetCurrentProcessId()) return;
        HANDLE h = OpenProcess (SYNCHRONIZE, FALSE, pid);
        if (h != nullptr)
        {
            WaitForSingleObject (h, 6000);
            CloseHandle (h);
        }
    };
    waitForPid (waitPid);
    waitForPid (waitUiPid);

    auto relaunchOldTracker = [&] ()
    {
        if (! isAdminMode || relaunchNonElevated)
        {
            const std::filesystem::path oldTrk = ! oldTrackerW.empty()
                                               ? std::filesystem::path (oldTrackerW)
                                               : std::filesystem::path (xtc::ht::findTrackerExePath());
            if (! oldTrk.empty())
                spawnTrackerProcess (oldTrk, waitPid, isAdminMode && relaunchNonElevated);
        }
    };

    // Re-check measuring & Equalizer APO Editor right before touching config.txt!
    if (isMeasuringActive (sigFolder) || isEqualizerApoEditorRunning())
    {
        auto st = loadUpdateState (sigFolder);
        st.status    = "waiting_editor_close";
        st.stagedDir = utf8FromWide (stageDir.wstring());
        saveUpdateState (sigFolder, st);
        relaunchOldTracker();
        return 2;   // distinct exit code: deferred, NOT applied
    }

    const auto topo = detectInstallTopology (utf8FromWide (relaunchUiW));
    std::string err;
    std::filesystem::path newBundleDir;
    bool applied = false;

    if (isAdminMode || topo.kind == InstallKind::eqApoAdmin)
    {
        applied = applyStagedUpdateAdmin (stageDir, std::filesystem::u8path (topo.commonVst3Dir), err);
        newBundleDir = std::filesystem::u8path (topo.commonVst3Dir) / L"LucidField.vst3";
    }
    else if (topo.kind == InstallKind::eqApoXt)
    {
        applied = applyStagedUpdateToEqApoXt (stageDir, versionStr,
                                              std::filesystem::u8path (topo.eqApoConfigDir),
                                              std::filesystem::u8path (topo.userVst3Dir),
                                              std::filesystem::u8path (topo.standaloneExePath),
                                              currentTimestampCompact(), newBundleDir, err);
    }
    else if (topo.kind == InstallKind::standaloneOnly)
    {
        if (topo.hasUserVst3)
        {
            const auto dstUser = std::filesystem::u8path (topo.userVst3Dir) / L"LucidField.vst3";
            if (copyTreeRenameAside (stageDir / L"LucidField.vst3", dstUser))
            {
                applied = true;
                newBundleDir = dstUser;
            }
        }
        if (topo.hasStandaloneExe)
        {
            const auto dstExe = std::filesystem::u8path (topo.standaloneExePath);
            if (copyFileRenameAside (stageDir / L"LucidField.exe", dstExe))
                applied = true;
            const auto besideTrk = dstExe.parent_path() / L"LucidFieldTracker.exe";
            copyFileRenameAside (stageDir / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe", besideTrk);
        }
        if (! applied) err = "설치된 LucidField 경로를 찾지 못했어요.";
    }
    else
    {
        err = "설치된 Equalizer APO 경로를 찾지 못했어요.";
    }

    auto st = loadUpdateState (sigFolder);
    if (applied)
    {
        st.status        = "applied";
        st.justUpdatedTo = versionStr;
        st.stagedDir.clear();
        st.errorMsg.clear();
        st.progressPct   = 100;
        saveUpdateState (sigFolder, st);
        std::error_code ec;
        std::filesystem::remove_all (stageDir, ec);
        std::filesystem::remove (std::filesystem::u8path (joinPath (sigFolder, "LucidField-roomeq.flag")), ec);

        if (! isAdminMode || relaunchNonElevated)
        {
            std::filesystem::path newTrk = newBundleDir.empty()
                                         ? std::filesystem::path()
                                         : (newBundleDir / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe");
            if ((newTrk.empty() || ! std::filesystem::is_regular_file (newTrk, ec)) && ! relaunchUiW.empty())
                newTrk = std::filesystem::path (relaunchUiW).parent_path() / L"LucidFieldTracker.exe";
            const auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
            const bool wantDaemon = pcfg.enabled || isAutoUpdateEnabled (sigFolder);
            if (! newTrk.empty() && std::filesystem::is_regular_file (newTrk, ec))
            {
                if (! isAdminMode)
                    xtc::ht::syncTrackerAutostartRegistry (wantDaemon, newTrk.wstring());
                if (wantDaemon)
                    spawnTrackerProcess (newTrk, waitPid, isAdminMode && relaunchNonElevated);
            }
            if (! isAdminMode && ! relaunchUiW.empty() && std::filesystem::is_regular_file (relaunchUiW, ec))
            {
                std::wstring uiCmd = L"\"" + relaunchUiW + L"\"";
                STARTUPINFOW si {}; si.cb = sizeof (si);
                PROCESS_INFORMATION pi {};
                if (CreateProcessW (relaunchUiW.c_str(), uiCmd.data(), nullptr, nullptr, FALSE,
                                    DETACHED_PROCESS, nullptr, nullptr, &si, &pi))
                {
                    CloseHandle (pi.hThread);
                    CloseHandle (pi.hProcess);
                }
            }
        }
        return 0;
    }

    st.status   = "error";
    st.errorMsg = err;
    saveUpdateState (sigFolder, st);
    relaunchOldTracker();
    return 1;
}
#endif // _WIN32
} // namespace xtc::updater
