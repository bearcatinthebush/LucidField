// Native zero-dependency Windows auto-updater for LucidField (WinHTTP + BCrypt SHA-256).
// Runs strictly in Session 1 (LucidFieldTracker.exe background daemon or UI panel), NEVER in AUDIODG.EXE.
#pragma once

#include "HeadTrackBridge.h"
#include "Version.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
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
  #include <aclapi.h>
  #include <sddl.h>
  #include <shellapi.h>
  #include <tlhelp32.h>
  #include <userenv.h>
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
static constexpr int64_t     kApplyingMs           = 2LL * 60LL * 1000LL;     // an update that has not been put in by then has failed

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
    std::string stagedSha256;                    // of everything in stagedDir (stagedTreeSha256): nothing else is ever run or put in
    std::string status         = "up_to_date";   // up_to_date | available | downloading | waiting_editor_close | ready_admin | applying | applied | error
    int64_t     applyingSinceMs = 0;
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

// 43-2: Convert UTF-8 string -> std::filesystem::path via wideFromUtf8 so non-ASCII/Korean Windows accounts never hit CP_ACP / MB_ERR_INVALID_CHARS std::system_error
inline std::filesystem::path pathFromUtf8Safe (const std::string& utf8) noexcept
{
   #ifdef _WIN32
    return std::filesystem::path (wideFromUtf8 (utf8));
   #else
    return std::filesystem::path (utf8);
   #endif
}

// 43-5: Parse Equalizer APO config.txt Include: token safely (strict UTF-8 first, then legacy ANSI/CP949 fallback without throwing)
inline std::filesystem::path pathFromConfigToken (const std::string& raw) noexcept
{
   #ifdef _WIN32
    if (raw.empty()) return {};
    UINT cp = CP_UTF8;
    DWORD flags = MB_ERR_INVALID_CHARS;
    int n = MultiByteToWideChar (cp, flags, raw.data(), (int) raw.size(), nullptr, 0);
    if (n <= 0)
    {
        cp = CP_ACP;
        flags = 0;
        n = MultiByteToWideChar (cp, flags, raw.data(), (int) raw.size(), nullptr, 0);
    }
    if (n <= 0) return {};
    std::wstring w ((size_t) n, L'\0');
    MultiByteToWideChar (cp, flags, raw.data(), (int) raw.size(), w.data(), n);
    return std::filesystem::path (w);
   #else
    return std::filesystem::path (raw);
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

#ifdef _WIN32
// Runs fn on a thread of its own that keeps the module this code is in (the plugin's DLL) loaded until fn has ended, however soon
// the host lets the plugin go. (The C++ runtime does the same for a std::thread since Visual Studio 2015; this does not lean on it)
inline bool runPinned (std::function<void()> fn)
{
    struct Work { std::function<void()> fn; HMODULE module = nullptr; };
    auto work = std::make_unique<Work>();
    work->fn = std::move (fn);
    if (! GetModuleHandleExW (GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS, reinterpret_cast<LPCWSTR> (&runPinned), &work->module))
        return false;
    const HMODULE module = work->module;
    const HANDLE h = CreateThread (nullptr, 0, [] (LPVOID p) -> DWORD
    {
        HMODULE own = nullptr;
        {
            const std::unique_ptr<Work> w (static_cast<Work*> (p));
            own = w->module;
            try { w->fn(); } catch (...) {}
        }
        FreeLibraryAndExitThread (own, 0);
    }, work.get(), 0, nullptr);
    if (h == nullptr)
    {
        FreeLibrary (module);
        return false;
    }
    work.release();
    CloseHandle (h);
    return true;
}

// Waits for a process (or the like) in steps, so that a panel being closed does not have to wait with it
inline bool waitUnlessCancelled (HANDLE h, DWORD timeoutMs, const std::atomic<bool>* cancel)
{
    const ULONGLONG until = GetTickCount64() + timeoutMs;
    for (;;)
    {
        const ULONGLONG now = GetTickCount64();
        if (WaitForSingleObject (h, (DWORD) std::min<ULONGLONG> (200, now < until ? until - now : 0)) == WAIT_OBJECT_0) return true;
        if (GetTickCount64() >= until || (cancel != nullptr && cancel->load())) return false;
    }
}

//------------------------------------------------------------------------------
// Where the updater keeps its state and what it has fetched: a folder that nobody but this user (and the system) can write to.
// Up to 1.18 the state lay in C:\ProgramData\LucidField, where every account can write, and the program it named was run as it was.
// A test with a signal folder of its own has the updater's one inside that
inline std::filesystem::path updaterFolder (const std::string& sigFolder)
{
    const auto sig = std::filesystem::u8path (sigFolder);
    if (! xtc::ht::isCrossSessionSignalPath (sig / L"x"))
        return sig / L"updater";
    PWSTR p = nullptr;
    std::filesystem::path home;
    if (SUCCEEDED (SHGetKnownFolderPath (FOLDERID_LocalAppData, 0, nullptr, &p)) && p != nullptr)
        home = p;
    CoTaskMemFree (p);
    return home.empty() ? home : home / L"LucidField" / L"updater";
}

// Full access for this user, the system and administrators, none for anybody else
class OwnersOnly
{
public:
    explicit OwnersOnly (bool folder)
    {
        HANDLE tok = nullptr;
        LPWSTR sid = nullptr;
        if (OpenProcessToken (GetCurrentProcess(), TOKEN_QUERY, &tok))
        {
            alignas (TOKEN_USER) BYTE buf[256] = {};
            DWORD n = 0;
            if (GetTokenInformation (tok, TokenUser, buf, sizeof (buf), &n))
                ConvertSidToStringSidW (reinterpret_cast<TOKEN_USER*> (buf)->User.Sid, &sid);
            CloseHandle (tok);
        }
        if (sid == nullptr) return;
        const std::wstring how  = folder ? L";OICI;FA;;;" : L";;GA;;;";
        const std::wstring text = L"D:P(A" + how + L"SY)(A" + how + L"BA)(A" + how + sid + L")";
        LocalFree (sid);
        if (ConvertStringSecurityDescriptorToSecurityDescriptorW (text.c_str(), SDDL_REVISION_1, &sd, nullptr))
        {
            sa.nLength = sizeof (sa);
            sa.lpSecurityDescriptor = sd;
        }
    }
    ~OwnersOnly() { if (sd != nullptr) LocalFree (sd); }
    OwnersOnly (const OwnersOnly&) = delete;
    OwnersOnly& operator= (const OwnersOnly&) = delete;

    bool ok() const noexcept { return sd != nullptr; }
    SECURITY_ATTRIBUTES* attributes() noexcept { return ok() ? &sa : nullptr; }
    PACL dacl() const noexcept
    {
        BOOL present = FALSE, defaulted = FALSE;
        PACL acl = nullptr;
        return ok() && GetSecurityDescriptorDacl (sd, &present, &acl, &defaulted) && present ? acl : nullptr;
    }

private:
    SECURITY_ATTRIBUTES sa {};
    PSECURITY_DESCRIPTOR sd = nullptr;
};

inline bool isPlainFolder (const std::filesystem::path& dir) noexcept
{
    const DWORD a = GetFileAttributesW (dir.c_str());
    return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY) != 0 && (a & FILE_ATTRIBUTE_REPARSE_POINT) == 0;
}

// Makes that folder, or sees to it once that nobody else can write to the one that is there. false: it cannot be had, or is a link
inline bool makeUpdaterFolder (const std::filesystem::path& dir)
{
    static std::mutex lock;
    static std::wstring made;
    const std::lock_guard<std::mutex> l (lock);
    if (dir.empty()) return false;
    if (made == dir.wstring() && isPlainFolder (dir)) return true;
    std::error_code ec;
    std::filesystem::create_directories (dir.parent_path(), ec);
    OwnersOnly own (true);
    if (! own.ok()) return false;
    if (! CreateDirectoryW (dir.c_str(), own.attributes())
        && (! isPlainFolder (dir)
            || SetNamedSecurityInfoW (const_cast<wchar_t*> (dir.c_str()), SE_FILE_OBJECT, DACL_SECURITY_INFORMATION | PROTECTED_DACL_SECURITY_INFORMATION,
                                      nullptr, nullptr, own.dacl(), nullptr) != ERROR_SUCCESS))
        return false;
    made = dir.wstring();
    return true;
}

// Whoever changes the updater's state, fetches a release or puts one in holds this: the panel, the tracker and the program that
// swaps the files are three processes. It belongs to the thread that took it
class UpdaterLock
{
public:
    explicit UpdaterLock (const std::filesystem::path& folder, DWORD waitMs = 0)
    {
        std::wstring name = L"Local\\LucidField_Updater_v1", low = toLowerWide (folder.wstring());
        if (low.size() < 19 || low.compare (low.size() - 19, 19, L"\\lucidfield\\updater") != 0)      // a test's own
        {
            uint64_t id = 1469598103934665603ull;
            for (wchar_t c : low) id = (id ^ (uint64_t) c) * 1099511628211ull;
            name += L"_" + std::to_wstring (id);
        }
        OwnersOnly own (false);
        h = CreateMutexW (own.attributes(), FALSE, name.c_str());
        take (waitMs);
    }
    ~UpdaterLock() { release(); if (h != nullptr) CloseHandle (h); }
    UpdaterLock (const UpdaterLock&) = delete;
    UpdaterLock& operator= (const UpdaterLock&) = delete;

    bool take (DWORD waitMs)
    {
        if (h == nullptr || held) return held;
        const DWORD r = WaitForSingleObject (h, waitMs);
        return held = (r == WAIT_OBJECT_0 || r == WAIT_ABANDONED);
    }
    void release() { if (held) { ReleaseMutex (h); held = false; } }
    bool ok() const noexcept { return held; }

private:
    HANDLE h = nullptr;
    bool held = false;
};

// Only what the updater itself has made is ever deleted: a folder (no link) whose name begins with LucidField-stage- and that lies
// directly in the updater's own folder or, from versions up to 1.18, in this user's %TEMP%. Not by the look of its path alone
inline bool isOurStageFolder (const std::filesystem::path& dir, const std::filesystem::path& updFolder, bool allowTemp = true)
{
    std::error_code ec;
    if (! dir.is_absolute()) return false;
    for (const auto& part : dir)
        if (part == L"..") return false;
    if (! isPlainFolder (dir)) return false;
    const auto real = std::filesystem::canonical (dir, ec);
    if (ec || toLowerWide (real.filename().wstring()).rfind (L"lucidfield-stage-", 0) != 0) return false;
    wchar_t tmp[MAX_PATH + 1] = {};
    const std::filesystem::path temp = (allowTemp && GetTempPathW (MAX_PATH + 1, tmp) > 0) ? std::filesystem::path (tmp) : std::filesystem::path();
    for (const auto& home : { updFolder, temp })
        if (! home.empty() && std::filesystem::equivalent (real.parent_path(), home, ec) && ! ec)
            return true;
    return false;
}

inline bool removeStageFolder (const std::string& stagedDirUtf8, const std::filesystem::path& updFolder)
{
    const auto dir = std::filesystem::u8path (stagedDirUtf8);
    if (stagedDirUtf8.empty() || ! isOurStageFolder (dir, updFolder)) return false;
    std::error_code ec;
    std::filesystem::remove_all (dir, ec);
    return ! ec;
}
#endif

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
    if (! xtc::ht::readTextFileResilient (pathFromUtf8Safe (joinPath (sigFolder, kAutoUpdateFileName)), raw))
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
    return xtc::ht::writeBytesResilient (pathFromUtf8Safe (joinPath (sigFolder, kAutoUpdateFileName)), val.data(), val.size());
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
    return xtc::ht::writeBytesResilient (pathFromUtf8Safe (joinPath (sigFolder, kUserExitedFileName)), val.data(), val.size());
}

inline void clearTrackerUserExited (const std::string& sigFolder)
{
    std::error_code ec;
    std::filesystem::remove (pathFromUtf8Safe (joinPath (sigFolder, kUserExitedFileName)), ec);
}

inline bool wasTrackerUserExitedThisBoot (const std::string& sigFolder)
{
    std::string raw;
    if (! xtc::ht::readTextFileResilient (pathFromUtf8Safe (joinPath (sigFolder, kUserExitedFileName)), raw))
        return false;
    try
    {
        const int64_t stored = std::stoll (raw);
        const int64_t diff   = std::abs (currentBootEpochMs() - stored);
        return stored > 0 && diff < 120000LL;   // same Windows boot session (within 2 min clock skew)
    }
    catch (...) { return false; }
}

inline UpdateState parseUpdateState (const std::string& raw)
{
    UpdateState st;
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
            else if (k == "staged_sha256")   st.stagedSha256  = v;
            else if (k == "applying_since_ms") st.applyingSinceMs = std::stoll (v);
            else if (k == "status")          st.status        = v.empty() ? "up_to_date" : v;
            else if (k == "progress_pct")    st.progressPct   = std::clamp (std::stoi (v), 0, 100);
            else if (k == "just_updated_to") st.justUpdatedTo = v;
            else if (k == "error_msg")       st.errorMsg      = v;
        }
        catch (...) {}
    }
    return st;
}

#ifdef _WIN32
inline UpdateState loadUpdateStateIn (const std::filesystem::path& updFolder)
{
    std::string raw;
    return ! updFolder.empty() && xtc::ht::readTextFileResilient (updFolder / kUpdateStateFileName, raw) ? parseUpdateState (raw) : UpdateState {};
}

inline UpdateState loadUpdateState (const std::string& sigFolder) { return loadUpdateStateIn (updaterFolder (sigFolder)); }

// Only by those who hold the UpdaterLock
inline bool saveUpdateStateIn (const std::filesystem::path& updFolder, const UpdateState& st)
{
    if (! isPlainFolder (updFolder) && ! makeUpdaterFolder (updFolder)) return false;
    xtc::ht::TextOut o;
    o << "last_check_ms="   << st.lastCheckMs << "\n"
      << "latest_version="  << sanitizeOneLine (st.latestVersion) << "\n"
      << "zip_name="        << sanitizeOneLine (st.zipName) << "\n"
      << "zip_url="         << sanitizeOneLine (st.zipUrl) << "\n"
      << "zip_sha256="      << sanitizeOneLine (st.zipSha256) << "\n"
      << "staged_dir="      << sanitizeOneLine (st.stagedDir) << "\n"
      << "staged_sha256="   << sanitizeOneLine (st.stagedSha256) << "\n"
      << "status="          << sanitizeOneLine (st.status.empty() ? "up_to_date" : st.status) << "\n"
      << "applying_since_ms=" << st.applyingSinceMs << "\n"
      << "progress_pct="    << std::clamp (st.progressPct, 0, 100) << "\n"
      << "just_updated_to=" << sanitizeOneLine (st.justUpdatedTo) << "\n"
      << "error_msg="       << sanitizeOneLine (st.errorMsg) << "\n";
    const std::string body = o.str();
    return xtc::ht::writeBytesResilient (updFolder / kUpdateStateFileName, body.data(), body.size());
}

inline bool saveUpdateState (const std::string& sigFolder, const UpdateState& st) { return saveUpdateStateIn (updaterFolder (sigFolder), st); }

// A small change of the state from outside the updater's own work. false: somebody is at work, nothing was changed
template <typename Change>
inline bool changeUpdateState (const std::string& sigFolder, DWORD waitMs, Change change)
{
    const auto folder = updaterFolder (sigFolder);
    UpdaterLock lock (folder, waitMs);
    if (! lock.ok()) return false;
    auto st = loadUpdateStateIn (folder);
    change (st);
    return saveUpdateStateIn (folder, st);
}

inline void dropStaged (UpdateState& st, const std::filesystem::path& updFolder)
{
    removeStageFolder (st.stagedDir, updFolder);
    st.stagedDir.clear();
    st.stagedSha256.clear();
}

inline bool isBeingApplied (const UpdateState& st) noexcept
{
    const int64_t age = xtc::ht::nowEpochMs() - st.applyingSinceMs;
    return st.status == "applying" && age >= 0 && age < kApplyingMs;
}

// The state file of versions up to 1.18, where everybody could write to it. When a release was last looked for and what has just
// been put in are taken over from it, nothing else, and it goes. Its stage folder only goes if it is one
inline void retireOldUpdateState (const std::string& sigFolder, const std::filesystem::path& updFolder)
{
    const auto oldFile = std::filesystem::u8path (joinPath (sigFolder, kUpdateStateFileName));
    std::string raw;
    std::error_code ec;
    if (! std::filesystem::exists (oldFile, ec)) return;
    if (xtc::ht::readTextFileResilient (oldFile, raw))
    {
        const auto old = parseUpdateState (raw);
        // Legacy v1.18 only ever staged in %TEMP%: never allow world-writable ProgramData state to delete inside private updFolder
        removeStageFolder (old.stagedDir, {});
        if (! std::filesystem::exists (updFolder / kUpdateStateFileName, ec))
        {
            UpdateState st;
            st.lastCheckMs   = old.lastCheckMs > 0 && old.lastCheckMs <= xtc::ht::nowEpochMs() ? old.lastCheckMs : 0;
            st.justUpdatedTo = xtc::ver::normalize (old.justUpdatedTo);
            saveUpdateStateIn (updFolder, st);
        }
    }
    std::filesystem::remove (oldFile, ec);
}

// Reconciles stale LucidField-update-state.txt after manual deploy_eqapo/install*.ps1 upgrades or mid-download kills:
// removes orphaned stage folders, clears stale waiting_editor_close/downloading states, and prevents 2 s spin loops.
// While somebody else is at work the state is only read
inline UpdateState reconcileUpdateState (const std::string& sigFolder, const std::string& runningVersion,
                                         bool allowResetDownloading = true)
{
    const auto folder = updaterFolder (sigFolder);
    UpdaterLock lock (folder);
    if (! lock.ok()) return loadUpdateStateIn (folder);
    makeUpdaterFolder (folder);
    retireOldUpdateState (sigFolder, folder);
    auto st = loadUpdateStateIn (folder);
    bool changed = false;
    const bool hasNewer = ! st.latestVersion.empty()
                       && xtc::ver::isNewerStable (st.latestVersion, runningVersion);
    if (! hasNewer && (! st.stagedDir.empty() || st.status == "waiting_editor_close" || st.status == "applying"
                       || st.status == "downloading" || st.status == "available" || st.status == "ready_admin"))
    {
        dropStaged (st, folder);
        st.status      = "up_to_date";
        st.progressPct = 0;
        st.errorMsg.clear();
        changed = true;
    }
    else if (hasNewer && ((allowResetDownloading && st.status == "downloading")
                          || (st.status == "applying" && ! isBeingApplied (st))))
    {
        st.status      = "available";
        st.progressPct = 0;
        changed = true;
    }
    if (changed)
        saveUpdateStateIn (folder, st);
    return st;
}
#endif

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
        xtc::ht::writeBytesResilient (pathFromUtf8Safe (trackerStopFlagPathUtf8 (sigFolder)), body.data(), body.size());
    }
    catch (...) {}
}

inline bool consumeGracefulTrackerStop (const std::string& sigFolder) noexcept
{
    try
    {
        const auto p = pathFromUtf8Safe (trackerStopFlagPathUtf8 (sigFolder));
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
// GitHub's two servers for the files of a release; github.com sends on to them. Not *.githubusercontent.com: raw., gist. and others
// there serve what anybody has uploaded
inline bool isReleaseFileHost (const std::wstring& hostRaw) noexcept
{
    const std::wstring h = toLowerWide (hostRaw);
    return h == L"objects.githubusercontent.com" || h == L"release-assets.githubusercontent.com";
}

inline bool isAllowedGitHubHost (const std::wstring& hostRaw) noexcept
{
    const std::wstring h = toLowerWide (hostRaw);
    return h == L"api.github.com" || h == L"github.com" || isReleaseFileHost (h);
}

// https://github.com/<our repository>/releases/download/<tag>/<file> and nothing behind it
inline bool isOwnReleaseUrl (const std::string& url)
{
    const std::string start = toLowerAscii (std::string ("https://github.com/") + kRepoOwner + "/" + kRepoName + "/releases/download/");
    if (toLowerAscii (url).compare (0, start.size(), start) != 0) return false;
    const std::string rest = url.substr (start.size());
    const auto slash = rest.find ('/');
    if (slash == std::string::npos) return false;
    const auto plainName = [] (const std::string& s)
    {
        if (s.empty() || s.front() == '.' || s.find ("..") != std::string::npos) return false;
        for (char c : s)
            if (! ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '.' || c == '-' || c == '_' || c == '+'))
                return false;
        return true;
    };
    return plainName (rest.substr (0, slash)) && plainName (rest.substr (slash + 1));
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
                {
                    const auto unit = [&s] (size_t at) -> int          // the four hex digits there; -1 = none
                    {
                        int v = 0;
                        for (size_t i = at; i < at + 4; ++i)
                        {
                            const char h = i < s.size() ? s[i] : ' ';
                            const int d = h >= '0' && h <= '9' ? h - '0' : h >= 'a' && h <= 'f' ? h - 'a' + 10 : h >= 'A' && h <= 'F' ? h - 'A' + 10 : -1;
                            if (d < 0) return -1;
                            v = v * 16 + d;
                        }
                        return v;
                    };
                    int cp = unit (pos);
                    if (cp < 0) return false;
                    pos += 4;
                    if (cp >= 0xD800 && cp < 0xDC00)                   // the first half of a pair
                    {
                        const int low = s.compare (pos, 2, "\\u") == 0 ? unit (pos + 2) : -1;
                        if (low >= 0xDC00 && low < 0xE000) { cp = 0x10000 + ((cp - 0xD800) << 10) + (low - 0xDC00); pos += 6; }
                    }
                    if (cp >= 0xD800 && cp < 0xE000) cp = 0xFFFD;
                    if (cp < 0x80)         out.push_back ((char) cp);
                    else if (cp < 0x800)   { out.push_back ((char) (0xC0 | (cp >> 6))); out.push_back ((char) (0x80 | (cp & 0x3F))); }
                    else if (cp < 0x10000) { out.push_back ((char) (0xE0 | (cp >> 12))); out.push_back ((char) (0x80 | ((cp >> 6) & 0x3F))); out.push_back ((char) (0x80 | (cp & 0x3F))); }
                    else                   { out.push_back ((char) (0xF0 | (cp >> 18))); out.push_back ((char) (0x80 | ((cp >> 12) & 0x3F))); out.push_back ((char) (0x80 | ((cp >> 6) & 0x3F))); out.push_back ((char) (0x80 | (cp & 0x3F))); }
                    break;
                }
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
    const size_t from = pos;
    while (pos < s.size() && s[pos] != ',' && s[pos] != '}' && s[pos] != ']'
           && s[pos] != ' ' && s[pos] != '\t' && s[pos] != '\r' && s[pos] != '\n')
        ++pos;
    return pos > from;      // nothing there is no value: who asked again at the same place would never come to an end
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

    bool closedRoot = false;
    while (pos < json.size())
    {
        detail::skipWs (json, pos);
        if (pos >= json.size()) return false;
        if (json[pos] == '}') { closedRoot = true; ++pos; break; }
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
            bool closedAssets = false;
            while (pos < json.size())
            {
                detail::skipWs (json, pos);
                if (pos >= json.size()) return false;
                if (json[pos] == ']') { closedAssets = true; ++pos; break; }
                if (json[pos] == ',') { ++pos; continue; }
                if (json[pos] != '{') { if (! detail::skipJsonValue (json, pos)) return false; continue; }
                ++pos;
                std::string aName, aUrl, aDigest;
                bool closedAsset = false;
                while (pos < json.size())
                {
                    detail::skipWs (json, pos);
                    if (pos >= json.size()) return false;
                    if (json[pos] == '}') { closedAsset = true; ++pos; break; }
                    if (json[pos] == ',') { ++pos; continue; }
                    std::string ak;
                    if (! detail::readJsonString (json, pos, ak)) return false;
                    detail::skipWs (json, pos);
                    if (pos >= json.size() || json[pos] != ':') return false;
                    ++pos;
                    detail::skipWs (json, pos);
                    if (ak == "name" && pos < json.size() && json[pos] == '"')
                    {
                        if (! detail::readJsonString (json, pos, aName)) return false;
                    }
                    else if (ak == "browser_download_url" && pos < json.size() && json[pos] == '"')
                    {
                        if (! detail::readJsonString (json, pos, aUrl)) return false;
                    }
                    else if (ak == "digest" && pos < json.size() && json[pos] == '"')
                    {
                        if (! detail::readJsonString (json, pos, aDigest)) return false;
                    }
                    else
                        if (! detail::skipJsonValue (json, pos)) return false;
                }
                if (! closedAsset) return false;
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
            if (! closedAssets) return false;
        }
        else
        {
            if (! detail::skipJsonValue (json, pos)) return false;
        }
    }
    if (! closedRoot) return false;

    const auto parsed = xtc::ver::parse (out.tagName);
    if (! parsed.valid) return false;
    out.normalizedVer = xtc::ver::normalize (out.tagName);
    if (parsed.prerelease) out.prerelease = true;
    if (! isOwnReleaseUrl (out.sumsUrl)) out.sumsUrl.clear();
    out.valid = isOwnReleaseUrl (out.zipUrl) && ! out.zipName.empty();
    return out.valid;
}

#ifdef _WIN32
//------------------------------------------------------------------------------
// Windows BCrypt SHA-256 verification
class Sha256
{
public:
    Sha256()
    {
        DWORD objLen = 0, cb = 0;
        ok = BCRYPT_SUCCESS (BCryptOpenAlgorithmProvider (&alg, BCRYPT_SHA256_ALGORITHM, nullptr, 0))
          && BCRYPT_SUCCESS (BCryptGetProperty (alg, BCRYPT_OBJECT_LENGTH, (PUCHAR) &objLen, sizeof (objLen), &cb, 0));
        obj.resize (objLen);
        ok = ok && BCRYPT_SUCCESS (BCryptCreateHash (alg, &hash, obj.data(), objLen, nullptr, 0, 0));
    }
    ~Sha256()
    {
        if (hash != nullptr) BCryptDestroyHash (hash);
        if (alg != nullptr)  BCryptCloseAlgorithmProvider (alg, 0);
    }
    Sha256 (const Sha256&) = delete;
    Sha256& operator= (const Sha256&) = delete;

    void add (const void* data, size_t n) { ok = ok && BCRYPT_SUCCESS (BCryptHashData (hash, (PUCHAR) const_cast<void*> (data), (ULONG) n, 0)); }
    std::string hex()                                        // "" = it could not be computed
    {
        UCHAR digest[32] = {};
        if (! ok || ! BCRYPT_SUCCESS (BCryptFinishHash (hash, digest, sizeof (digest), 0))) return {};
        std::string s;
        for (UCHAR b : digest) { s.push_back ("0123456789abcdef"[b >> 4]); s.push_back ("0123456789abcdef"[b & 15]); }
        return s;
    }

private:
    BCRYPT_ALG_HANDLE  alg = nullptr;
    BCRYPT_HASH_HANDLE hash = nullptr;
    std::vector<UCHAR> obj;
    bool ok = false;
};

inline std::string computeFileSha256Hex (const std::filesystem::path& filePath)
{
    std::ifstream in (filePath, std::ios::binary);
    if (! in) return {};
    Sha256 sha;
    std::vector<char> buf (65536);
    while (in)
    {
        in.read (buf.data(), (std::streamsize) buf.size());
        if (in.gcount() > 0) sha.add (buf.data(), (size_t) in.gcount());
    }
    return in.bad() ? std::string() : sha.hex();
}

// One number for everything in a staged release: the names of its files and the SHA-256 of each. "" = there is a link in it, or
// something cannot be read
inline std::string stagedTreeSha256 (const std::filesystem::path& stageDir)
{
    std::error_code ec;
    std::vector<std::string> files;
    if (! isPlainFolder (stageDir)) return {};
    for (std::filesystem::recursive_directory_iterator it (stageDir, ec), end; ! ec && it != end; it.increment (ec))
    {
        const DWORD a = GetFileAttributesW (it->path().c_str());
        if (a == INVALID_FILE_ATTRIBUTES || (a & FILE_ATTRIBUTE_REPARSE_POINT) != 0) return {};
        if ((a & FILE_ATTRIBUTE_DIRECTORY) != 0) continue;
        const std::string sha = computeFileSha256Hex (it->path());
        if (sha.empty()) return {};
        files.push_back (toLowerAscii (it->path().lexically_relative (stageDir).generic_u8string()) + "|" + sha + "\n");
    }
    if (ec || files.empty()) return {};
    std::sort (files.begin(), files.end());
    Sha256 all;
    for (const auto& f : files) all.add (f.data(), f.size());
    return all.hex();
}

inline std::filesystem::path stagedTrackerExe (const std::filesystem::path& stageDir)
{
    return stageDir / L"LucidField.vst3" / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe";
}

// Something is staged (a look). Whether it is what was unpacked there is asked before it is used: stagedIsWhole
inline bool looksStaged (const UpdateState& st)
{
    std::error_code ec;
    return ! st.stagedDir.empty() && isHex64 (st.stagedSha256)
        && std::filesystem::is_regular_file (stagedTrackerExe (std::filesystem::u8path (st.stagedDir)), ec) && ! ec;
}

inline bool stagedIsWhole (const UpdateState& st, const std::filesystem::path& updFolder)
{
    return looksStaged (st) && isOurStageFolder (std::filesystem::u8path (st.stagedDir), updFolder, false)
        && stagedTreeSha256 (std::filesystem::u8path (st.stagedDir)) == toLowerAscii (st.stagedSha256);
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
    return isReleaseFileHost (std::wstring (uc.lpszHostName, uc.dwHostNameLength));
}

// What may be asked for in the first place: the look at the latest release, and the files of a release of ours
inline std::string latestReleaseUrl() { return std::string ("https://api.github.com/repos/") + kRepoOwner + "/" + kRepoName + "/releases/latest"; }
inline bool isOwnStartUrl (const std::string& url) { return url == latestReleaseUrl() || isOwnReleaseUrl (url); }

inline bool winHttpDownload (const std::string& urlUtf8,
                             const std::string& acceptHeader,
                             uint64_t maxBytes,
                             std::string* outMemory,
                             const std::filesystem::path* outFile,
                             const std::function<void (int pct)>& onProgress,
                             const std::atomic<bool>* cancel,
                             std::string& errorOut)
{
    if (! isOwnStartUrl (urlUtf8))
    {
        errorOut = "안전하지 않은 업데이트 주소예요.";
        return false;
    }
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
        if (hop == 0 ? ! isAllowedGitHubHost (host) : ! isReleaseFileHost (host))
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

    std::string json;
    if (! detail::winHttpDownload (detail::latestReleaseUrl(), "application/vnd.github+json", 2ULL * 1024ULL * 1024ULL,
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
            {
                if (isHex64 (outInfo.zipSha256) && outInfo.zipSha256 != parsedHash)      // GitHub's own number for the file says another one
                {
                    outHasUpdate = false;
                    errorOut = "릴리스 파일의 검증 해시가 서로 달라 업데이트를 멈췄어요.";
                    return false;
                }
                outInfo.zipSha256 = parsedHash;   // 1st priority: SHA256SUMS.txt
            }
        }
    }
    return true;
}

inline bool runHiddenProcessWait (const std::wstring& cmdLine, DWORD timeoutMs, DWORD& exitCodeOut,
                                  const std::atomic<bool>* cancel = nullptr)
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
    const bool ok = waitUnlessCancelled (pi.hProcess, timeoutMs, cancel);
    exitCodeOut = 1;
    if (ok) GetExitCodeProcess (pi.hProcess, &exitCodeOut);
    else
    {
        TerminateProcess (pi.hProcess, 1);
        WaitForSingleObject (pi.hProcess, 2000);        // its files can only be deleted when it is gone
        exitCodeOut = 1;
    }
    CloseHandle (pi.hThread);
    CloseHandle (pi.hProcess);
    return ok && exitCodeOut == 0;
}

// Looks through a ZIP's list of contents before anything is unpacked. Refused are names that lead out of the folder (.., a slash in
// front, a colon), control characters and what Windows cannot have in a name, links, encrypted entries, two entries of one name,
// sizes beyond reason, and a list that says other than the entries themselves do
inline bool zipContentsAreSafe (const std::filesystem::path& zipPath)
{
    std::ifstream in (zipPath, std::ios::binary);
    in.seekg (0, std::ios::end);
    const int64_t fileSize = in ? (int64_t) in.tellg() : 0;
    const auto read = [&] (int64_t at, size_t n, std::string& out)
    {
        if (at < 0 || at + (int64_t) n > fileSize) return false;
        out.resize (n);
        in.clear();
        in.seekg (at);
        in.read (out.data(), (std::streamsize) n);
        return in.gcount() == (std::streamsize) n;
    };
    const auto u16 = [] (const std::string& s, size_t at) { return (uint32_t) (uint8_t) s[at] | ((uint32_t) (uint8_t) s[at + 1] << 8); };
    const auto u32 = [&u16] (const std::string& s, size_t at) { return u16 (s, at) | (u16 (s, at + 2) << 16); };

    std::string tail, list;
    if (fileSize < 22) return false;
    const size_t tailSize = (size_t) std::min<int64_t> (fileSize, 65557);
    if (! read (fileSize - (int64_t) tailSize, tailSize, tail)) return false;
    size_t end = tailSize - 22;
    while (! (u32 (tail, end) == 0x06054b50u && end + 22 + u16 (tail, end + 20) == tailSize))
        if (end-- == 0) return false;
    const uint32_t count = u16 (tail, end + 10), listSize = u32 (tail, end + 12), listAt = u32 (tail, end + 16);
    const int64_t endAt = fileSize - (int64_t) tailSize + (int64_t) end;
    if (u16 (tail, end + 4) != 0 || u16 (tail, end + 6) != 0 || u16 (tail, end + 8) != count || count == 0 || count > 4000
        || listSize > (16u << 20) || (int64_t) listAt + listSize != endAt || ! read (listAt, listSize, list))
        return false;

    std::set<std::string> names;
    uint64_t total = 0;
    size_t at = 0;
    for (uint32_t i = 0; i < count; ++i)
    {
        if (at + 46 > list.size() || u32 (list, at) != 0x02014b50u) return false;
        const uint32_t flags = u16 (list, at + 8), method = u16 (list, at + 10), size = u32 (list, at + 24), attributes = u32 (list, at + 38), local = u32 (list, at + 42);
        const size_t nameLen = u16 (list, at + 28), more = (size_t) u16 (list, at + 30) + u16 (list, at + 32);
        if (at + 46 + nameLen + more > list.size() || nameLen == 0 || nameLen > 400) return false;
        const std::string raw = list.substr (at + 46, nameLen);
        at += 46 + nameLen + more;

        const uint32_t unixKind = (attributes >> 16) & 0xF000u;
        if ((flags & 1u) != 0 || (method != 0 && method != 8) || size == 0xFFFFFFFFu || local == 0xFFFFFFFFu
            || (unixKind != 0 && unixKind != 0x8000u && unixKind != 0x4000u) || (attributes & FILE_ATTRIBUTE_REPARSE_POINT) != 0)
            return false;
        total += size;

        std::string name = toLowerAscii (raw);
        for (char& c : name)
        {
            if ((unsigned char) c < 0x20 || c == 0x7F || std::strchr (":*?\"<>|", c) != nullptr) return false;
            if (c == '\\') c = '/';
        }
        if (! name.empty() && name.back() == '/') name.pop_back();
        if (name.empty() || name.front() == '/' || ! names.insert (name).second) return false;
        std::istringstream parts (name);
        for (std::string part; std::getline (parts, part, '/');)
            if (part.empty() || part.back() == '.' || part.back() == ' ') return false;      // "..", and what Windows makes that of

        std::string own;
        if ((int64_t) local + 30 + (int64_t) nameLen > (int64_t) listAt || ! read (local, 30 + nameLen, own) || u32 (own, 0) != 0x04034b50u
            || u16 (own, 26) != nameLen || own.compare (30, nameLen, raw) != 0 || u16 (own, 8) != method)
            return false;
    }
    return at == list.size() && total <= (800ull << 20);
}

// Offline-testable ZIP SHA-256 verification + extraction + bundle integrity verification.
inline bool verifyAndStageLocalZip (const std::filesystem::path& zipPath,
                                    const std::string& expectedSha256,
                                    const std::filesystem::path& stageDir,
                                    std::string& errorOut,
                                    const std::atomic<bool>* cancel = nullptr)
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

    if (! zipContentsAreSafe (zipPath))
    {
        errorOut = "업데이트 압축 파일에 안전하지 않은 이름이 들어 있어요.";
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
    bool extracted = runHiddenProcessWait (L"\"" + sysDir + L"\\tar.exe\" -xf \"" + wZip + L"\" -C \"" + wStage + L"\"", 60000, code, cancel);
    if (! extracted && ! (cancel != nullptr && cancel->load()))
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
        extracted = runHiddenProcessWait (psCmd, 90000, code, cancel);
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

inline std::filesystem::path defaultStageDirForVersion (const std::string& ver, const std::filesystem::path& updFolder)
{
    return updFolder / wideFromUtf8 ("LucidField-stage-v" + ver + "-" + std::to_string (GetCurrentProcessId()));
}

// Fetches a release into the updater's folder. On success st names what lies there and its number
inline bool downloadAndStageRelease (const ReleaseInfo& info,
                                     const std::filesystem::path& updFolder,
                                     UpdateState& st,
                                     const std::function<void (int pct)>& onProgress,
                                     const std::atomic<bool>* cancel,
                                     std::string& errorOut)
{
    if (! info.valid || info.normalizedVer.empty() || xtc::ver::normalize (info.normalizedVer) != info.normalizedVer)
    {
        errorOut = "업데이트 릴리스 정보가 올바르지 않아요.";
        return false;
    }
    if (! isHex64 (info.zipSha256))
    {
        errorOut = "릴리스 SHA-256 해시가 없어 안전을 위해 설치하지 않았어요.";
        return false;
    }
    if (! makeUpdaterFolder (updFolder))
    {
        errorOut = "업데이트 폴더를 만들지 못했어요.";
        return false;
    }
    dropStaged (st, updFolder);
    const auto stageDir = defaultStageDirForVersion (info.normalizedVer, updFolder);
    const auto zipPath  = updFolder / wideFromUtf8 ("LucidField-dl-v" + info.normalizedVer + "-" + std::to_string (GetCurrentProcessId()) + ".zip");
    std::error_code ec;
    std::filesystem::remove (zipPath, ec);

    bool ok = detail::winHttpDownload (info.zipUrl, "application/octet-stream", kMaxZipBytes, nullptr, &zipPath, onProgress, cancel, errorOut)
           && verifyAndStageLocalZip (zipPath, info.zipSha256, stageDir, errorOut, cancel);
    std::filesystem::remove (zipPath, ec);
    const std::string number = ok ? stagedTreeSha256 (stageDir) : std::string();
    if (ok && number.empty())
    {
        errorOut = "업데이트 임시 폴더를 읽지 못했어요.";
        std::filesystem::remove_all (stageDir, ec);
        ok = false;
    }
    if (ok)
    {
        st.stagedDir    = utf8FromWide (stageDir.wstring());
        st.stagedSha256 = number;
    }
    return ok;
}

// What a look at the releases has found goes into the state. true: there is a newer version than the one that runs. A release that
// lies staged already stays so and is not fetched a second time; another one's stage goes
inline bool takeOverRelease (UpdateState& st, const ReleaseInfo& info, bool hasUpdate, const std::filesystem::path& updFolder)
{
    // 43-6: Never overwrite staged stable updates or record stripped "-rc/-beta" prerelease/draft metadata into UpdateState
    if (! hasUpdate && (info.draft || info.prerelease))
    {
        if (! looksStaged (st))
        {
            st.latestVersion.clear();
            st.zipName.clear();
            st.zipUrl.clear();
            st.zipSha256.clear();
            st.status = "up_to_date";
        }
        st.errorMsg.clear();
        return false;
    }
    const bool same = hasUpdate && looksStaged (st) && st.latestVersion == info.normalizedVer
                   && toLowerAscii (st.zipSha256) == toLowerAscii (info.zipSha256);
    st.latestVersion = info.normalizedVer;
    st.zipName       = info.zipName;
    st.zipUrl        = info.zipUrl;
    st.zipSha256     = info.zipSha256;
    if (! same) dropStaged (st, updFolder);
    if (! (same && (st.status == "waiting_editor_close" || st.status == "ready_admin")))
        st.status = hasUpdate ? "available" : "up_to_date";
    st.errorMsg.clear();
    return hasUpdate;
}

// The release that the state speaks of, for fetching it without another look. Not valid: a look is needed
inline ReleaseInfo releaseInState (const UpdateState& st)
{
    ReleaseInfo info;
    info.normalizedVer = xtc::ver::normalize (st.latestVersion);
    info.tagName       = "v" + info.normalizedVer;
    info.zipName       = st.zipName;
    info.zipUrl        = st.zipUrl;
    info.zipSha256     = st.zipSha256;
    info.valid         = ! info.normalizedVer.empty() && ! st.zipName.empty() && isHex64 (st.zipSha256) && isOwnReleaseUrl (st.zipUrl);
    return info;
}

//------------------------------------------------------------------------------
// Runtime guards & Install topology detection
inline bool isMeasuringActive (const std::string& sigFolder)
{
    std::string raw;
    if (! xtc::ht::readTextFileResilient (pathFromUtf8Safe (joinPath (sigFolder, "LucidField-measuring.flag")), raw))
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

// Asks for the right to put a file there without putting one: Equalizer APO loads its whole configuration again, audibly, whenever a
// file comes or goes below its folder, and while an update waits this is asked every few seconds
inline bool canWriteDirectory (const std::filesystem::path& dir)
{
    const HANDLE h = CreateFileW (dir.c_str(), FILE_ADD_FILE | FILE_ADD_SUBDIRECTORY, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                  nullptr, OPEN_EXISTING, FILE_FLAG_BACKUP_SEMANTICS, nullptr);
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
    std::wstring localApp;
    {
        PWSTR kf = nullptr;
        if (SUCCEEDED (SHGetKnownFolderPath (FOLDERID_LocalAppData, 0, nullptr, &kf)) && kf != nullptr)
            localApp = kf;
        CoTaskMemFree (kf);
        if (localApp.empty() && GetEnvironmentVariableW (L"LOCALAPPDATA", envBuf, MAX_PATH) > 0)
            localApp = envBuf;
    }
    if (! localApp.empty())
    {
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
                if (! xtc::ht::readTextFileResilient (canon, txt)) return;
                const std::string low = toLowerAscii (txt);
                if (low.find ("lucidfield") != std::string::npos || low.find ("clearxtc") != std::string::npos)
                {
                    eqRefsLucid = true;
                    return;
                }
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
                        if (inc.size() >= 2 && inc.front() == '"' && inc.back() == '"') inc = inc.substr (1, inc.size() - 2);
                        if (! inc.empty())
                        {
                            std::filesystem::path incP = pathFromConfigToken (inc);
                            if (incP.empty()) continue;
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

// Is this a bad moment to swap the files? Not while something is being measured, and not while Equalizer APO's editor is open: it
// would write the config.txt it has read back over ours. Where nothing of Equalizer APO is touched its editor does not matter
inline bool mustWaitWithInstall (InstallKind kind, const std::string& sigFolder)
{
    return isMeasuringActive (sigFolder) || (kind != InstallKind::standaloneOnly && isEqualizerApoEditorRunning());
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

// What earlier updates have left: the program that swapped the files (it cannot delete itself; up to 1.18 it lay in %TEMP%), ZIPs
// of downloads that were cut off, stages that the state does not name, and in %TEMP% old versions whose plugin file was still open
// when deploy_eqapo.ps1 put them there. Only by those who hold the UpdaterLock
inline void purgeStaleTempUpdaters (const std::filesystem::path& updFolder) noexcept
{
    try
    {
        wchar_t tmp[MAX_PATH + 1] = {}, mod[MAX_PATH * 2] = {};
        const std::filesystem::path temp = GetTempPathW (MAX_PATH + 1, tmp) > 0 ? std::filesystem::path (tmp) : std::filesystem::path();
        GetModuleFileNameW (nullptr, mod, (DWORD) (sizeof (mod) / sizeof (mod[0])));
        const std::wstring self = toLowerWide (std::filesystem::path (mod).filename().wstring());
        const auto staged = std::filesystem::u8path (loadUpdateStateIn (updFolder).stagedDir).filename();
        for (const auto& home : { temp, updFolder })
        {
            std::error_code ec;
            if (home.empty() || ! std::filesystem::is_directory (home, ec)) continue;
            std::vector<std::filesystem::path> gone;
            for (std::filesystem::directory_iterator it (home, ec), end; ! ec && it != end; it.increment (ec))
            {
                const auto name = toLowerWide (it->path().filename().wstring());
                const auto ends = [&name] (const wchar_t* e) { const std::wstring s (e); return name.size() > s.size() && name.compare (name.size() - s.size(), s.size(), s) == 0; };
                std::error_code fe;
                if (it->is_regular_file (fe) ? name != self && ((name.rfind (L"lucidfieldupdater-", 0) == 0 && ends (L".exe"))
                                                                || (home == updFolder && name.rfind (L"lucidfield-dl-", 0) == 0 && ends (L".zip")))
                                             : (home == updFolder ? it->path().filename() != staged : name.rfind (L"lucidfield-stage-old-", 0) == 0)
                                               && isOurStageFolder (it->path(), updFolder))
                    gone.push_back (it->path());
            }
            for (const auto& p : gone) std::filesystem::remove_all (p, ec);
        }
    }
    catch (...) {}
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
    if (! isPlainFolder (srcDir)) return false;
    purgeStaleOldFiles (dstDir);
    std::filesystem::create_directories (dstDir, ec);
    for (const auto& entry : std::filesystem::recursive_directory_iterator (srcDir, ec))
    {
        const DWORD attrs = GetFileAttributesW (entry.path().c_str());
        if (attrs == INVALID_FILE_ATTRIBUTES || (attrs & FILE_ATTRIBUTE_REPARSE_POINT) != 0)
            return false;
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
    return ! ec;
}

// Starts a program with the rights of the desktop's own user, from a process that runs as administrator. false: it does not run at
// all. It is never started with the administrator's rights instead: a tracker would keep them for good
inline bool startAsDesktopUser (const std::filesystem::path& exe, const std::wstring& cmd)
{
    struct Handle { HANDLE h = nullptr; ~Handle() { if (h != nullptr) CloseHandle (h); } };
    // 37-5: Enable SeImpersonatePrivilege on our elevated token and call CreateProcessWithTokenW
    // without illegal DETACHED_PROCESS (which fails 100% with ERROR_INVALID_PARAMETER = 87).
    {
        Handle self;
        if (OpenProcessToken (GetCurrentProcess(), TOKEN_ADJUST_PRIVILEGES | TOKEN_QUERY, &self.h))
        {
            TOKEN_PRIVILEGES tp {};
            if (LookupPrivilegeValueW (nullptr, L"SeImpersonatePrivilege", &tp.Privileges[0].Luid))
            {
                tp.PrivilegeCount = 1;
                tp.Privileges[0].Attributes = SE_PRIVILEGE_ENABLED;
                AdjustTokenPrivileges (self.h, FALSE, &tp, sizeof (tp), nullptr, nullptr);
            }
        }
    }
    const HWND shellWnd = GetShellWindow();
    DWORD shellPid = 0;
    if (shellWnd == nullptr || GetWindowThreadProcessId (shellWnd, &shellPid) == 0 || shellPid == 0) return false;
    Handle shell, shellTok, tok;
    shell.h = OpenProcess (PROCESS_QUERY_LIMITED_INFORMATION, FALSE, shellPid);
    if (shell.h == nullptr || ! OpenProcessToken (shell.h, TOKEN_DUPLICATE, &shellTok.h)
        || ! DuplicateTokenEx (shellTok.h, TOKEN_QUERY | TOKEN_ASSIGN_PRIMARY | TOKEN_DUPLICATE | TOKEN_ADJUST_DEFAULT | TOKEN_ADJUST_SESSIONID,
                               nullptr, SecurityImpersonation, TokenPrimary, &tok.h))
        return false;
    // Build the desktop user's own environment block (prevents Over-the-Shoulder UAC admin LOCALAPPDATA/TEMP pollution)
    void* env = nullptr;
    if (! CreateEnvironmentBlock (&env, tok.h, FALSE) || env == nullptr) return false;
    struct EnvGuard { void* p = nullptr; ~EnvGuard() { if (p != nullptr) DestroyEnvironmentBlock (p); } } envGuard { env };
    STARTUPINFOW si {}; si.cb = sizeof (si);
    PROCESS_INFORMATION pi {};
    std::wstring cmdMut = cmd;
    const std::wstring workDir = exe.parent_path().wstring();
    if (! CreateProcessWithTokenW (tok.h, 0, exe.c_str(), cmdMut.data(),
                                   CREATE_NO_WINDOW | CREATE_UNICODE_ENVIRONMENT,
                                   env, workDir.empty() ? nullptr : workDir.c_str(), &si, &pi))
        return false;
    CloseHandle (pi.hThread);
    CloseHandle (pi.hProcess);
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
        return startAsDesktopUser (exe, cmd);

    STARTUPINFOW si {}; si.cb = sizeof (si);
    PROCESS_INFORMATION pi {};
    if (CreateProcessW (exe.c_str(), cmd.data(), nullptr, nullptr, FALSE,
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

// config.txt and the files below its folder that it includes (three levels). Others are not touched: C:\...\config-old is not below
// C:\...\config. allRead = false: one of them could not be read
inline std::vector<std::filesystem::path> equalizerConfigFiles (const std::filesystem::path& eqApoConfigDir, bool* allRead = nullptr)
{
    std::vector<std::filesystem::path> files;
    std::error_code ec;
    if (allRead != nullptr) *allRead = true;
    std::wstring root = toLowerWide (std::filesystem::weakly_canonical (eqApoConfigDir, ec).wstring());
    while (! root.empty() && (root.back() == L'\\' || root.back() == L'/')) root.pop_back();
    root.push_back (L'\\');
    auto collect = [&] (auto&& self, const std::filesystem::path& filePath, int depth) -> void
    {
        if (depth > 3) return;
        std::error_code fEc;
        if (! std::filesystem::is_regular_file (filePath, fEc) || fEc) return;
        const auto canon = std::filesystem::weakly_canonical (filePath, fEc);
        if (toLowerWide (canon.wstring()).rfind (root, 0) != 0) return;
        for (const auto& seen : files)
            if (toLowerWide (seen.wstring()) == toLowerWide (canon.wstring())) return;
        files.push_back (canon);
        std::string txt;
        if (! xtc::ht::readTextFileResilient (canon, txt))
        {
            if (allRead != nullptr && std::filesystem::file_size (canon, fEc) > 0) *allRead = false;
            return;
        }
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
                    std::filesystem::path incPath = pathFromConfigToken (inc);
                    if (incPath.empty()) continue;
                    if (incPath.is_relative()) incPath = canon.parent_path() / incPath;
                    self (self, incPath, depth + 1);
                }
            }
        }
    };
    collect (collect, eqApoConfigDir / L"config.txt", 0);
    return files;
}

// Does a configuration name that folder, as a whole part of a path? LucidField-a.vst3 is not LucidField-a.vst3.old or MyLucidField-a.vst3
inline bool configNamesBundle (const std::string& configLower, const std::string& nameLower)
{
    const auto edge = [&configLower] (size_t at) { return at >= configLower.size() || std::strchr ("\\/\" \t\r\n", configLower[at]) != nullptr; };
    for (size_t at = configLower.find (nameLower); ! nameLower.empty() && at != std::string::npos; at = configLower.find (nameLower, at + 1))
        if ((at == 0 || edge (at - 1)) && edge (at + nameLower.size()))
            return true;
    return false;
}

// "20270101-030405" of LucidField-20270101-030405.vst3 and LucidField-v1.19.0-20270101-030405.vst3; empty: a folder of another name
inline std::wstring bundleStamp (const std::wstring& folderName)
{
    const std::wstring n = toLowerWide (folderName);
    if (n.size() < 31 || n.rfind (L"lucidfield-", 0) != 0 || n.compare (n.size() - 5, 5, L".vst3") != 0 || n[n.size() - 21] != L'-') return {};
    const std::wstring s = n.substr (n.size() - 20, 15);
    for (size_t i = 0; i < s.size(); ++i)
        if (i == 8 ? s[i] != L'-' : (s[i] < L'0' || s[i] > L'9')) return {};
    return s;
}

// Clears bundles of earlier versions out of Equalizer APO-XT's VST3 folder. There stay: what the configuration names, `keep`, the
// newest of the others (to go back to), and what a program still has open. onlyStamped: no folder that somebody else may have put
// there. Returns how many went; none if the configuration could not be read.
// Each goes in one move to `bin`, on the same disk but outside Equalizer APO's folder, and is deleted there: every file that goes
// below that folder makes Equalizer APO load everything again. A bundle with a file that is still open cannot be moved
inline int removeOldBundles (const std::filesystem::path& eqApoConfigDir, const std::vector<std::filesystem::path>& keep, bool onlyStamped,
                             const std::filesystem::path& bin = {})
{
    bool allRead = true;
    const auto files = equalizerConfigFiles (eqApoConfigDir, &allRead);
    if (files.empty() || ! allRead) return 0;
    std::string cfg;
    for (const auto& f : files)
    {
        std::string part;
        xtc::ht::readTextFileResilient (f, part);
        cfg += toLowerAscii (part) + "\n";
    }
    const auto vstDir = eqApoConfigDir / L"VST3";
    std::error_code ec;
    std::vector<std::pair<std::wstring, std::filesystem::path>> old;
    for (std::filesystem::directory_iterator it (vstDir, ec), end; ! ec && it != end; it.increment (ec))
    {
        if (! isPlainFolder (it->path())) continue;
        const std::wstring name = toLowerWide (it->path().filename().wstring());
        if (! ((name.rfind (L"lucidfield", 0) == 0 || name.rfind (L"clearxtc", 0) == 0) && name.size() > 5 && name.compare (name.size() - 5, 5, L".vst3") == 0)) continue;
        std::wstring stamp = bundleStamp (name);
        if (stamp.empty())
        {
            WIN32_FILE_ATTRIBUTE_DATA d {};
            SYSTEMTIME utc {}, t {};
            wchar_t buf[24] = {};
            if (onlyStamped || ! GetFileAttributesExW (it->path().c_str(), GetFileExInfoStandard, &d)
                || ! FileTimeToSystemTime (&d.ftLastWriteTime, &utc) || ! SystemTimeToTzSpecificLocalTime (nullptr, &utc, &t)) continue;
            swprintf_s (buf, L"%04d%02d%02d-%02d%02d%02d", t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond);
            stamp = buf;
        }
        bool stays = configNamesBundle (cfg, toLowerAscii (utf8FromWide (name)));
        for (const auto& k : keep) stays = stays || toLowerWide (k.filename().wstring()) == name;
        if (! stays) old.push_back ({ stamp, it->path() });
    }
    std::sort (old.begin(), old.end(), [] (const auto& a, const auto& b) { return a.first > b.first; });
    int gone = 0;
    std::vector<std::filesystem::path> moved;
    for (size_t i = 1; i < old.size(); ++i)
    {
        const auto away = bin / (L"LucidField-stage-old-" + old[i].second.stem().wstring());
        if (! bin.empty() && MoveFileExW (old[i].second.c_str(), away.c_str(), 0)) { moved.push_back (away); ++gone; continue; }
        // The DLL first: while AUDIODG.EXE still has it open the whole bundle stays, never half of one
        std::error_code rm;
        const auto dll = old[i].second / L"Contents" / L"x86_64-win" / L"LucidField.vst3";
        if (std::filesystem::is_regular_file (dll, rm) && (! std::filesystem::remove (dll, rm) || rm)) continue;
        std::filesystem::remove_all (old[i].second, rm);
        if (! rm) ++gone;
    }
    for (const auto& m : moved) std::filesystem::remove_all (m, ec);
    return gone;
}

// By the tracker, a while after it has started: bundles that were still in use when the next version was put in. Only one that runs
// from the bundle in use does it, and not while somebody chooses or measures
inline int sweepOldBundles (const std::filesystem::path& ownExe, const std::string& sigFolder)
{
    const auto bundle = ownExe.parent_path().parent_path().parent_path(), vstDir = bundle.parent_path(), cfgDir = vstDir.parent_path();
    std::error_code ec;
    if (bundleStamp (bundle.filename().wstring()).empty() || toLowerWide (vstDir.filename().wstring()) != L"vst3"
        || ! std::filesystem::is_regular_file (cfgDir / L"config.txt", ec) || isMeasuringActive (sigFolder) || isEqualizerApoEditorRunning())
        return 0;
    std::string cfg;
    if (! xtc::ht::readTextFileResilient (cfgDir / L"config.txt", cfg)) return 0;
    for (const auto& f : equalizerConfigFiles (cfgDir)) { std::string part; if (xtc::ht::readTextFileResilient (f, part)) cfg += "\n" + part; }
    if (! configNamesBundle (toLowerAscii (cfg), toLowerAscii (utf8FromWide (bundle.filename().wstring())))) return 0;
    const auto bin = updaterFolder (sigFolder);
    return removeOldBundles (cfgDir, { bundle }, true, makeUpdaterFolder (bin) ? bin : std::filesystem::path());
}

// Offline-testable Equalizer APO-XT atomic hot-swap installer (zero UAC, zero Audiosrv restart!).
inline bool applyStagedUpdateToEqApoXt (const std::filesystem::path& stageDir,
                                        const std::string& versionStr,
                                        const std::filesystem::path& eqApoConfigDir,
                                        const std::filesystem::path& userVst3Dir,
                                        const std::filesystem::path& standaloneExePath,
                                        const std::string& stamp,
                                        std::filesystem::path& outNewBundleDir,
                                        std::string& errorOut,
                                        const std::filesystem::path& updFolder = {})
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

    // config.txt + any bounded same-directory Include: sub-files so Include:-based setups rewrite & stay protected
    const auto eqCfgFiles = equalizerConfigFiles (eqApoConfigDir);

    int totalRep = 0;
    const std::string bakStamp = stamp.empty() ? currentTimestampCompact() : stamp;
    for (const auto& fPath : eqCfgFiles)
    {
        std::string curCfg;
        if (! xtc::ht::readTextFileResilient (fPath, curCfg))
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
            const auto bakPath = fPath.parent_path() / (fPath.filename().wstring() + L".bak-" + wideFromUtf8 (bakStamp));
            xtc::ht::writeBytesResilient (bakPath, curCfg.data(), curCfg.size());
            if (! xtc::ht::writeBytesResilient (fPath, newCfg.data(), newCfg.size()))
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

    removeOldBundles (eqApoConfigDir, { outNewBundleDir }, false, updFolder);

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

// A service that was stopped for an update has to run again. While it is still stopping it refuses the start: it is asked again until
// it runs, for half a minute at most. `state` tells the service's state (0 if it cannot be told), `start` asks for its start
inline bool startUntilItRuns (const std::function<DWORD()>& state, const std::function<void()>& start, const std::function<void (DWORD ms)>& wait)
{
    for (int i = 0; i < 120; ++i)
    {
        const DWORD now = state();
        if (now == SERVICE_RUNNING) return true;
        if (now == SERVICE_STOPPED) start();
        wait (250);
    }
    return state() == SERVICE_RUNNING;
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
            startUntilItRuns ([svc] { SERVICE_STATUS now {}; return QueryServiceStatus (svc, &now) ? now.dwCurrentState : (DWORD) 0; },
                              [svc] { StartServiceW (svc, 0, nullptr); }, [] (DWORD ms) { Sleep (ms); });
        CloseServiceHandle (svc);
    }
    if (scm != nullptr)
        CloseServiceHandle (scm);
    return copyOk;
}

// Sees to it that the release the state speaks of lies staged and whole, and fetches it if it does not. The caller holds the lock.
// false: errorOut says why, or is empty if there is nothing newer or `cancel` was set
inline bool ensureStaged (UpdateState& st, const std::filesystem::path& updFolder, const std::string& runningVersion,
                          const std::function<void (int pct)>& onProgress, const std::atomic<bool>* cancel, std::string& errorOut)
{
    errorOut.clear();
    if (stagedIsWhole (st, updFolder)) return true;
    dropStaged (st, updFolder);
    const auto failed = [&]
    {
        const bool stopped = cancel != nullptr && cancel->load();
        if (stopped) errorOut.clear();
        st.status      = stopped ? "available" : "error";
        st.errorMsg    = errorOut;
        st.progressPct = 0;
        saveUpdateStateIn (updFolder, st);
        return false;
    };
    auto info = releaseInState (st);
    if (! info.valid)
    {
        bool hasUpdate = false;
        if (! checkLatestRelease (runningVersion, info, hasUpdate, errorOut, cancel)) return failed();
        st.lastCheckMs = xtc::ht::nowEpochMs();
        if (! takeOverRelease (st, info, hasUpdate, updFolder)) { saveUpdateStateIn (updFolder, st); return false; }
    }
    const auto progress = [&] (int pct)
    {
        st.progressPct = pct;
        saveUpdateStateIn (updFolder, st);
        if (onProgress) onProgress (pct);
    };
    st.status = "downloading";
    st.errorMsg.clear();
    progress (0);
    if (! downloadAndStageRelease (info, updFolder, st, progress, cancel, errorOut)) return failed();
    st.status      = "available";
    st.progressPct = 100;
    saveUpdateStateIn (updFolder, st);
    return true;
}

struct LaunchOrder
{
    std::string sigFolder;
    DWORD waitTrackerPid = 0;                       // the tracker that runs now; it is asked to end, and one is started afterwards
    DWORD waitUiPid = 0;                            // LucidField.exe, which ends by itself, and what to start again then
    std::string relaunchUiExe;
    std::string standaloneExe;                      // a LucidField.exe that is to be swapped too and that nobody has open here
    bool needAdmin = false;
    const std::atomic<bool>* cancel = nullptr;      // of waiting for the program that swaps the files; it carries on by itself
};

// Starts the program that swaps the files: a copy of the staged tracker, in the updater's folder. Everything that was staged is
// checked against its number once more before, and by that program again. The lock is given up as it starts. false: errorOut says
// why, st what holds now
inline bool launchDetachedUpdater (UpdaterLock& lock, UpdateState& st, const LaunchOrder& order, std::string& errorOut)
{
    const auto folder = updaterFolder (order.sigFolder);
    const std::string version = xtc::ver::normalize (st.latestVersion);
    if (version.empty() || ! stagedIsWhole (st, folder))
    {
        errorOut = "받아 둔 업데이트가 온전하지 않아 지웠어요. 다시 업데이트해 주세요.";
        dropStaged (st, folder);
        st.status = "available";
        saveUpdateStateIn (folder, st);
        return false;
    }
    std::error_code ec;
    const auto stageDir    = std::filesystem::u8path (st.stagedDir);
    const auto updaterCopy = folder / wideFromUtf8 ("LucidFieldUpdater-v" + version + "-" + std::to_string (GetCurrentProcessId()) + ".exe");
    const auto failed = [&] (const char* why)
    {
        std::filesystem::remove (updaterCopy, ec);
        errorOut = why;
        if (lock.take (2000))
        {
            st.status   = order.needAdmin ? "ready_admin" : "error";
            st.errorMsg = why;
            saveUpdateStateIn (folder, st);
        }
        return false;
    };
    std::filesystem::copy_file (stagedTrackerExe (stageDir), updaterCopy, std::filesystem::copy_options::overwrite_existing, ec);
    const std::string number = ec ? std::string() : computeFileSha256Hex (updaterCopy);
    if (number.empty() || number != computeFileSha256Hex (stagedTrackerExe (stageDir)))
        return failed ("업데이트 프로그램을 복사하지 못했어요.");

    const std::string oldTrk = resolveCurrentTrackerExeUtf8();
    const bool selfElevating = order.needAdmin && order.waitTrackerPid == GetCurrentProcessId();

    auto trimSlash = [] (std::wstring p)
    {
        while (p.size() > 3 && (p.back() == L'\\' || p.back() == L'/'))
            p.pop_back();
        return p;
    };
    const std::wstring cleanStage = trimSlash (stageDir.wstring());
    const std::wstring cleanUpd   = trimSlash (folder.wstring());
    const std::wstring cleanSig   = trimSlash (wideFromUtf8 (order.sigFolder));
    std::wstring args = L"--apply-update \"" + cleanStage + L"\" --version " + wideFromUtf8 (version)
                      + L" --tree-sha256 " + wideFromUtf8 (st.stagedSha256) + L" --upd-dir \"" + cleanUpd
                      + L"\" --sig-dir \"" + cleanSig + L"\"";
    if (order.waitTrackerPid != 0)     args += L" --wait-pid " + std::to_wstring (order.waitTrackerPid);
    if (order.waitUiPid != 0)          args += L" --wait-ui-pid " + std::to_wstring (order.waitUiPid);
    if (! order.relaunchUiExe.empty()) args += L" --relaunch-ui \"" + wideFromUtf8 (order.relaunchUiExe) + L"\"";
    if (! order.standaloneExe.empty()) args += L" --standalone \"" + wideFromUtf8 (order.standaloneExe) + L"\"";
    if (! oldTrk.empty())              args += L" --old-tracker \"" + wideFromUtf8 (oldTrk) + L"\"";
    if (order.needAdmin)               args += L" --admin --relaunch-tracker-non-elevated";      // so that no tracker is missing if we do not wait

    st.status          = "applying";
    st.applyingSinceMs = xtc::ht::nowEpochMs();
    st.errorMsg.clear();
    saveUpdateStateIn (folder, st);
    lock.release();
    const auto stopTracker = [&]
    {
        if (order.waitTrackerPid != 0 && order.waitTrackerPid != GetCurrentProcessId())
            requestGracefulTrackerStop (order.sigFolder);
    };

    if (! order.needAdmin)
    {
        std::wstring fullCmd = L"\"" + updaterCopy.wstring() + L"\" " + args;
        STARTUPINFOW si {};
        si.cb = sizeof (si);
        PROCESS_INFORMATION pi {};
        if (! CreateProcessW (updaterCopy.c_str(), fullCmd.data(), nullptr, nullptr, FALSE,
                              CREATE_NO_WINDOW | DETACHED_PROCESS, nullptr, nullptr, &si, &pi))
            return failed ("업데이트 프로그램을 실행하지 못했어요.");
        CloseHandle (pi.hThread);
        CloseHandle (pi.hProcess);
        stopTracker();
        return true;
    }

    SHELLEXECUTEINFOW sei {};
    sei.cbSize       = sizeof (sei);
    sei.fMask        = selfElevating ? 0u : SEE_MASK_NOCLOSEPROCESS;
    sei.lpVerb       = L"runas";
    sei.lpFile       = updaterCopy.c_str();
    sei.lpParameters = args.c_str();
    sei.nShow        = SW_HIDE;
    if (! ShellExecuteExW (&sei))
        return failed ("관리자 권한 승인이 취소됐어요.");
    stopTracker();
    if (sei.hProcess == nullptr) return true;           // the tracker itself: it ends now and does not wait for what waits for it

    const bool ended = waitUnlessCancelled (sei.hProcess, 90000, order.cancel);
    DWORD code = 1;
    if (ended) GetExitCodeProcess (sei.hProcess, &code);
    CloseHandle (sei.hProcess);
    if (! ended)
    {
        errorOut = "업데이트가 오래 걸리고 있어요. 잠시 뒤 다시 확인해 주세요.";
        return order.cancel != nullptr && order.cancel->load();
    }
    std::filesystem::remove (updaterCopy, ec);
    st = loadUpdateStateIn (folder);
    if (code != 0)
    {
        errorOut = code == 2 ? "Equalizer APO 편집기나 측정이 열려 있어 보류됐어요. 닫은 뒤 다시 설치해 주세요."
                             : "관리자 권한 업데이트 적용에 실패했어요.";
        return false;
    }
    // The entry that starts the tracker at login is this user's, not the administrator's
    const auto topo = detectInstallTopology (order.relaunchUiExe);
    const auto newTrk = stagedTrackerExe (std::filesystem::u8path (topo.commonVst3Dir));
    const bool wantDaemon = xtc::ht::loadPersistedConfig (order.sigFolder).enabled || isAutoUpdateEnabled (order.sigFolder);
    xtc::ht::syncTrackerAutostartRegistry (wantDaemon, newTrk.wstring());
    if (wantDaemon)
        spawnTrackerProcess (newTrk, order.waitTrackerPid);
    return true;
}

enum class InstallStep { started, waits, needsAdmin, failed };

// Puts the staged release in, if this is the moment for it. The caller holds the lock
inline InstallStep installStaged (UpdaterLock& lock, UpdateState& st, const InstallTopology& topo, LaunchOrder order,
                                  bool mayAskForAdmin, std::string& errorOut)
{
    const auto folder = updaterFolder (order.sigFolder);
    const auto now = [&] (const char* status, InstallStep step)
    {
        if (st.status != status)
        {
            st.status = status;
            saveUpdateStateIn (folder, st);
        }
        return step;
    };
    if (topo.kind == InstallKind::unknown)
    {
        errorOut = st.errorMsg = "설치된 LucidField를 찾지 못했어요. GitHub Releases에서 직접 설치해 주세요.";
        return now ("error", InstallStep::failed);
    }
    order.needAdmin = topo.kind == InstallKind::eqApoAdmin;
    if (order.needAdmin && ! mayAskForAdmin)         return now ("ready_admin", InstallStep::needsAdmin);
    if (mustWaitWithInstall (topo.kind, order.sigFolder)) return now ("waiting_editor_close", InstallStep::waits);
    return launchDetachedUpdater (lock, st, order, errorOut) ? InstallStep::started : InstallStep::failed;
}

// LucidFieldTracker.exe --apply-update: the program that swaps the files. 0 = done, 2 = put off, 1 = failed.
// Versions up to 1.18 start the one of the new version without --tree-sha256 and --upd-dir. A test gives it an installation of its own
inline int runApplyUpdateCli (int argc, const std::vector<std::wstring>& argv, const InstallTopology* given = nullptr)
{
    std::wstring stageDirW, versionW, sigDirW, updDirW, treeW, relaunchUiW, standaloneW, oldTrackerW;
    DWORD waitPid = 0, waitUiPid = 0;
    bool isAdminMode = false, relaunchNonElevated = false;

    for (int i = 1; i < argc; ++i)
    {
        if      (argv[(size_t) i] == L"--apply-update" && i + 1 < argc) stageDirW   = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--version"      && i + 1 < argc) versionW    = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--sig-dir"      && i + 1 < argc) sigDirW     = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--upd-dir"      && i + 1 < argc) updDirW     = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--tree-sha256"  && i + 1 < argc) treeW       = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--relaunch-ui"  && i + 1 < argc) relaunchUiW = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--standalone"   && i + 1 < argc) standaloneW = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--old-tracker"  && i + 1 < argc) oldTrackerW = argv[(size_t) ++i];
        else if (argv[(size_t) i] == L"--wait-pid"     && i + 1 < argc) waitPid     = (DWORD) std::wcstoul (argv[(size_t) ++i].c_str(), nullptr, 10);
        else if (argv[(size_t) i] == L"--wait-ui-pid"  && i + 1 < argc) waitUiPid   = (DWORD) std::wcstoul (argv[(size_t) ++i].c_str(), nullptr, 10);
        else if (argv[(size_t) i] == L"--admin")                        isAdminMode = true;
        else if (argv[(size_t) i] == L"--relaunch-tracker-non-elevated") relaunchNonElevated = true;
    }

    const std::string sigFolder  = sigDirW.empty() ? xtc::ht::defaultSignalFolderUtf8() : utf8FromWide (sigDirW);
    const std::string versionStr = xtc::ver::normalize (utf8FromWide (versionW));
    const std::filesystem::path stageDir (stageDirW);
    const std::filesystem::path folder = updDirW.empty() ? updaterFolder (sigFolder) : std::filesystem::path (updDirW);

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

    // The window that was closed for this comes back however it ends
    const auto relaunchUi = [&]
    {
        std::error_code ec;
        if (isAdminMode || relaunchUiW.empty() || ! std::filesystem::is_regular_file (relaunchUiW, ec)) return;
        std::wstring uiCmd = L"\"" + relaunchUiW + L"\"";
        STARTUPINFOW si {}; si.cb = sizeof (si);
        PROCESS_INFORMATION pi {};
        if (CreateProcessW (relaunchUiW.c_str(), uiCmd.data(), nullptr, nullptr, FALSE,
                            DETACHED_PROCESS, nullptr, nullptr, &si, &pi))
        {
            CloseHandle (pi.hThread);
            CloseHandle (pi.hProcess);
        }
    };
    const auto relaunchOld = [&]
    {
        if (! isAdminMode || relaunchNonElevated)
            spawnTrackerProcess (std::filesystem::path (! oldTrackerW.empty() ? oldTrackerW : xtc::ht::findTrackerExePath()), waitPid, isAdminMode);
        relaunchUi();
    };

    UpdaterLock lock (folder, 15000);
    if (! lock.ok())
    {
        relaunchOld();
        return 2;
    }
    auto st = loadUpdateStateIn (folder);
    if (! versionStr.empty()) st.latestVersion = versionStr;

    // What lies there must be what the caller has checked (up to 1.18: at least something without links in it)
    const std::string tree = versionStr.empty() ? std::string() : stagedTreeSha256 (stageDir);
    const bool whole = ! tree.empty() && (treeW.empty() || tree == toLowerAscii (utf8FromWide (treeW)));
    const auto topo  = given != nullptr ? *given : detectInstallTopology (utf8FromWide (relaunchUiW.empty() ? standaloneW : relaunchUiW));
    const auto kind  = isAdminMode ? InstallKind::eqApoAdmin : topo.kind;

    // Asked once more right before config.txt is touched
    if (whole && mustWaitWithInstall (kind, sigFolder))
    {
        st.status       = "waiting_editor_close";
        st.stagedDir    = utf8FromWide (stageDir.wstring());
        st.stagedSha256 = tree;
        saveUpdateStateIn (folder, st);
        lock.release();
        relaunchOld();
        return 2;   // distinct exit code: deferred, NOT applied
    }

    std::string err;
    std::filesystem::path newBundleDir;
    bool applied = false;

    if (! whole)
    {
        err = "받아 둔 업데이트가 온전하지 않아 설치하지 않았어요.";
    }
    else if (kind == InstallKind::eqApoAdmin)
    {
        applied = applyStagedUpdateAdmin (stageDir, std::filesystem::u8path (topo.commonVst3Dir), err);
        newBundleDir = std::filesystem::u8path (topo.commonVst3Dir) / L"LucidField.vst3";
    }
    else if (kind == InstallKind::eqApoXt)
    {
        applied = applyStagedUpdateToEqApoXt (stageDir, versionStr,
                                              std::filesystem::u8path (topo.eqApoConfigDir),
                                              std::filesystem::u8path (topo.userVst3Dir),
                                              std::filesystem::u8path (topo.standaloneExePath),
                                              currentTimestampCompact(), newBundleDir, err,
                                              makeUpdaterFolder (folder) ? folder : std::filesystem::path());
    }
    else if (kind == InstallKind::standaloneOnly)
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
            copyFileRenameAside (stagedTrackerExe (stageDir), dstExe.parent_path() / L"LucidFieldTracker.exe");
        }
        if (! applied) err = "설치된 LucidField 파일을 바꾸지 못했어요.";
    }
    else
    {
        err = "설치된 LucidField를 찾지 못했어요. GitHub Releases에서 직접 설치해 주세요.";
    }

    if (! applied)
    {
        if (! whole) dropStaged (st, folder);
        st.status   = whole ? "error" : "available";
        st.errorMsg = err;
        saveUpdateStateIn (folder, st);
        lock.release();
        relaunchOld();
        return 1;
    }

    std::error_code ec;
    removeStageFolder (utf8FromWide (stageDir.wstring()), folder);
    st.status        = "applied";
    st.justUpdatedTo = versionStr;
    st.stagedDir.clear();
    st.stagedSha256.clear();
    st.errorMsg.clear();
    st.progressPct   = 100;
    saveUpdateStateIn (folder, st);
    retireOldUpdateState (sigFolder, folder);
    for (const char* flag : { "LucidField-roomeq.flag", "LucidField-allpass.flag" })       // of features that are gone
        std::filesystem::remove (std::filesystem::u8path (joinPath (sigFolder, flag)), ec);
    lock.release();

    if (! isAdminMode || relaunchNonElevated)
    {
        auto newTrk = newBundleDir.empty() ? std::filesystem::path() : newBundleDir / L"Contents" / L"x86_64-win" / L"LucidFieldTracker.exe";
        if ((newTrk.empty() || ! std::filesystem::is_regular_file (newTrk, ec)) && topo.hasStandaloneExe)
            newTrk = std::filesystem::u8path (topo.standaloneExePath).parent_path() / L"LucidFieldTracker.exe";
        const bool wantDaemon = xtc::ht::loadPersistedConfig (sigFolder).enabled || isAutoUpdateEnabled (sigFolder);
        if (! newTrk.empty() && std::filesystem::is_regular_file (newTrk, ec))
        {
            if (! isAdminMode)
                xtc::ht::syncTrackerAutostartRegistry (wantDaemon, newTrk.wstring());
            if (wantDaemon)
                spawnTrackerProcess (newTrk, waitPid, isAdminMode);
        }
    }
    relaunchUi();
    return 0;
}
#endif // _WIN32
} // namespace xtc::updater
