// The updater without a network and without anything of this PC being touched: every folder is one of its own below %TEMP%.
// Included by processor_test.cpp
#pragma once
#include "AppUpdater.h"
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <random>
#include <thread>

namespace updatertest
{
namespace fs = std::filesystem;
using namespace xtc::updater;

struct Entry
{
    std::string name, text;
    uint32_t attributes = 0;            // external attributes of the central directory
    uint16_t flags = 0;
    std::string nameInFile;             // what the entry itself is called, if not the same
    uint16_t method = 0;
};

inline void le (std::string& s, uint32_t v, int bytes) { for (int i = 0; i < bytes; ++i) s.push_back ((char) ((v >> (8 * i)) & 255u)); }

inline uint32_t crc32 (const std::string& s)
{
    uint32_t c = 0xFFFFFFFFu;
    for (char ch : s)
    {
        c ^= (uint8_t) ch;
        for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

// A ZIP of stored (not compressed) entries, byte by byte, so that it can also be a bad one
inline std::string zipOf (const std::vector<Entry>& entries, const std::string& comment = {})
{
    std::string out, list;
    for (const auto& e : entries)
    {
        const uint32_t at = (uint32_t) out.size(), crc = crc32 (e.text), n = (uint32_t) e.text.size();
        const std::string inFile = e.nameInFile.empty() ? e.name : e.nameInFile;
        const auto common = [&] (std::string& s, const std::string& name)
        {
            le (s, 20, 2); le (s, e.flags, 2); le (s, e.method, 2); le (s, 0, 4); le (s, crc, 4); le (s, n, 4); le (s, n, 4); le (s, (uint32_t) name.size(), 2); le (s, 0, 2);
        };
        le (out, 0x04034b50u, 4); common (out, inFile); out += inFile + e.text;
        le (list, 0x02014b50u, 4); le (list, 20, 2); common (list, e.name);
        le (list, 0, 2); le (list, 0, 2); le (list, 0, 2); le (list, e.attributes, 4); le (list, at, 4);
        list += e.name;
    }
    const uint32_t listAt = (uint32_t) out.size();
    out += list;
    le (out, 0x06054b50u, 4); le (out, 0, 4); le (out, (uint32_t) entries.size(), 2); le (out, (uint32_t) entries.size(), 2);
    le (out, (uint32_t) list.size(), 4); le (out, listAt, 4); le (out, (uint32_t) comment.size(), 2);
    return out + comment;
}

inline void put (const fs::path& p, const std::string& text)
{
    std::error_code ec;
    fs::create_directories (p.parent_path(), ec);
    std::ofstream (p, std::ios::binary) << text;
}

inline std::string get (const fs::path& p)
{
    std::string s;
    xtc::ht::readTextFileResilient (p, s);
    return s;
}

// Who may do what with a file, as text
inline std::wstring rights (const fs::path& p)
{
    PSECURITY_DESCRIPTOR sd = nullptr;
    LPWSTR text = nullptr;
    std::wstring s;
    if (GetNamedSecurityInfoW (p.c_str(), SE_FILE_OBJECT, DACL_SECURITY_INFORMATION, nullptr, nullptr, nullptr, nullptr, &sd) == ERROR_SUCCESS
        && ConvertSecurityDescriptorToStringSecurityDescriptorW (sd, SDDL_REVISION_1, DACL_SECURITY_INFORMATION, &text, nullptr) && text != nullptr)
        s = text;
    LocalFree (text);
    LocalFree (sd);
    return s;
}

// As Equalizer APO's folder is: LOCAL SERVICE, as which the audio engine runs, may read what is made in it
inline void letAudioEngineRead (const fs::path& dir)
{
    PSECURITY_DESCRIPTOR sd = nullptr;
    BOOL present = FALSE, defaulted = FALSE;
    PACL acl = nullptr;
    if (ConvertStringSecurityDescriptorToSecurityDescriptorW ((rights (dir) + L"(A;OICI;FRFX;;;LS)").c_str(), SDDL_REVISION_1, &sd, nullptr)
        && GetSecurityDescriptorDacl (sd, &present, &acl, &defaulted) && present)
        SetNamedSecurityInfoW (const_cast<wchar_t*> (dir.c_str()), SE_FILE_OBJECT, DACL_SECURITY_INFORMATION, nullptr, nullptr, acl, nullptr);
    LocalFree (sd);
}

inline fs::path binOf (const fs::path& bundle) { return bundle / L"Contents" / L"x86_64-win"; }

inline bool junction (const fs::path& link, const fs::path& target)
{
    DWORD code = 1;
    return runHiddenProcessWait (L"\"C:\\Windows\\System32\\cmd.exe\" /c mklink /J \"" + link.wstring() + L"\" \"" + target.wstring() + L"\"", 10000, code) && code == 0;
}

template <typename Check>
void run (Check&& check)
{
    std::error_code ec;
    const auto root = fs::temp_directory_path() / (L"lucidfield_updater_test_" + std::to_wstring (GetCurrentProcessId()));
    fs::remove_all (root, ec);
    fs::create_directories (root, ec);
    const std::string sig = utf8FromWide ((root / L"sig").wstring());
    fs::create_directories (root / L"sig", ec);
    char envBefore[1024] = {};
    const bool hadEnv = GetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", envBefore, sizeof (envBefore)) > 0;
    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sig.c_str());        // so that this PC's autostart entry is not touched
    const auto folder = updaterFolder (sig);
    const std::string repo = "https://github.com/bearcatinthebush/LucidField/releases/download/";
    const std::string a64 (64, 'a'), b64 (64, 'b');

    // The folder: apart from the user's own for a test, for this user only, and never through a link
    {
        const bool apart = folder == root / L"sig" / L"updater" && makeUpdaterFolder (folder) && isPlainFolder (folder);
        const auto real  = toLowerWide (updaterFolder ("C:\\ProgramData\\LucidField").wstring());
        const std::wstring dacl = rights (folder);
        const auto grants = std::count (dacl.begin(), dacl.end(), L'(');
        const bool closed = dacl.rfind (L"D:P", 0) == 0 && grants == 3 && dacl.find (L";;;WD)") == std::wstring::npos && dacl.find (L";;;BU)") == std::wstring::npos
                         && dacl.find (L";;;AU)") == std::wstring::npos;
        const auto far1 = root / L"elsewhere", link1 = root / L"sig2" / L"updater";
        fs::create_directories (far1, ec);
        fs::create_directories (link1.parent_path(), ec);
        const bool linked = junction (link1, far1);
        const bool refused = linked && ! makeUpdaterFolder (link1) && ! saveUpdateStateIn (link1, UpdateState {}) && fs::is_empty (far1, ec);
        std::printf ("  [updater] folder %d, real one below %%LOCALAPPDATA%% %d, for this user only %d (%ls), a link is refused %d\n", apart ? 1 : 0,
                     real.size() > 19 && real.compare (real.size() - 19, 19, L"\\lucidfield\\updater") == 0 && real.find (L"programdata") == std::wstring::npos ? 1 : 0,
                     closed ? 1 : 0, dacl.c_str(), refused ? 1 : 0);
        check (apart && closed && refused, "updater: its folder is a real one that only this user can write to, not a link to elsewhere");
        check (real.size() > 19 && real.compare (real.size() - 19, 19, L"\\lucidfield\\updater") == 0 && real.find (L"programdata") == std::wstring::npos,
               "updater: nothing that is run lies in C:\\ProgramData, where every account can write");
        fs::remove (link1, ec);
    }

    // Addresses: the files of a release of ours, and GitHub's two file servers behind it
    {
        bool good = isOwnReleaseUrl (repo + "v1.19.0/LucidField-v1.19.0-win64.zip") && detail::isOwnStartUrl (detail::latestReleaseUrl())
                 && isOwnReleaseUrl ("https://GitHub.com/BearCatInTheBush/lucidfield/releases/download/v1.19.0/SHA256SUMS.txt");
        for (const auto& u : { std::string ("https://github.com/someone/LucidField/releases/download/v1.19.0/x.zip"), std::string ("https://github.com/bearcatinthebush/LucidField/raw/main/x.zip"),
                               "http" + repo.substr (5) + "v1/x.zip", std::string ("https://github.com.evil.example/bearcatinthebush/LucidField/releases/download/v1/x.zip"),
                               std::string ("https://objects.githubusercontent.com/x.zip"), repo + "v1/../../../../../someone/x/releases/download/v1/x.zip", repo + "v1/%2e%2e/x.zip",
                               repo + "v1/a/x.zip", repo + "v1/x.zip?to=1", repo + "v1/x zip", repo + "v1/", repo + "/x.zip", repo + "x.zip", repo + "v1/x.zip#a", std::string() })
            if (isOwnReleaseUrl (u)) { good = false; std::printf ("  [updater] let through: %s\n", u.c_str()); }
        const auto redirect = [] (const wchar_t* u) { return detail::validateRedirectTargetW (u, (DWORD) wcslen (u) + 1); };
        const bool hops = redirect (L"https://objects.githubusercontent.com/a?X=1") && redirect (L"https://release-assets.githubusercontent.com/a")
                       && ! redirect (L"https://raw.githubusercontent.com/a") && ! redirect (L"https://github.com/someone/x/releases/download/v1/x.zip")
                       && ! redirect (L"https://gist.githubusercontent.com/a") && ! redirect (L"http://objects.githubusercontent.com/a");
        std::string body, why;
        const bool notAsked = ! detail::winHttpDownload ("https://example.com/x.zip", "", 100, &body, nullptr, {}, nullptr, why) && ! why.empty();
        std::printf ("  [updater] addresses %d, where GitHub may send on to %d, another one is not even asked %d\n", good ? 1 : 0, hops ? 1 : 0, notAsked ? 1 : 0);
        check (good && hops && notAsked, "updater: only files of our own releases are fetched, and only GitHub's two file servers may hand them over");
    }

    // What GitHub says about the latest release
    {
        const auto json = [&] (const std::string& tag, const std::string& url)
        {
            return "{\"tag_name\":\"" + tag + "\",\"draft\":false,\"prerelease\":false,\"name\":\"\\uD55C\\uAE00 \\uD83C\\uDFA7 \\u00e9\\n\\\"x\\\"\",\"assets\":[{\"name\":\"LucidField-v1.19.0-win64.zip\","
                   "\"browser_download_url\":\"" + url + "\",\"digest\":\"sha256:" + a64 + "\"}]}";
        };
        ReleaseInfo r, bad, meta;
        const bool ok = parseLatestReleaseJson (json ("v1.19.0", repo + "v1.19.0/LucidField-v1.19.0-win64.zip"), r) && r.valid && r.normalizedVer == "1.19.0" && r.zipSha256 == a64;
        const bool foreign = parseLatestReleaseJson (json ("v1.19.0", "https://github.com/someone/x/releases/download/v1.19.0/LucidField-v1.19.0-win64.zip"), bad);
        const bool tag = parseLatestReleaseJson (json ("v1.19.0+a\\\" --admin", repo + "v1.19.0/LucidField-v1.19.0-win64.zip"), meta);
        const auto str = [] (const std::string& s) { size_t p = 0; std::string out; return detail::readJsonString (s, p, out) ? out : std::string ("(no)"); };
        const bool text = str ("\"\\uD55C\\uAE00 \\uD83C\\uDFA7 \\u00e9A\"") == "\xED\x95\x9C\xEA\xB8\x80 \xF0\x9F\x8E\xA7 \xC3\xA9" "A" && str ("\"\\u12\"") == "(no)"
                       && str ("\"\\uD83C!\"") == "\xEF\xBF\xBD!";
        const bool versions = xtc::ver::normalize ("v1.19.0+build.5") == "1.19.0" && xtc::ver::normalize ("1.19.0-rc.1") == "1.19.0" && xtc::ver::normalize ("1.19.0+a b").empty()
                           && xtc::ver::normalize ("1.19.0+a\"b").empty() && xtc::ver::normalize ("1.19.0+").empty() && xtc::ver::normalize ("1.19.0-/x").empty()
                           && xtc::ver::normalize ("1.19.0\" --admin").empty() && xtc::ver::compare (LUCIDFIELD_VERSION_STR, "1.18.0") >= 0;
        std::printf ("  [updater] release %d, another repository's file %d, a tag with a quote in it %d, \\u in texts %d, versions %d\n",
                     ok ? 1 : 0, foreign ? 1 : 0, tag ? 1 : 0, text ? 1 : 0, versions ? 1 : 0);

        // Cut off or damaged anywhere it is refused or read, but it always comes to an end
        std::atomic<bool> through { false };
        bool refused = true;
        const std::string whole = json ("v1.19.0", repo + "v1.19.0/LucidField-v1.19.0-win64.zip");
        std::thread reader ([&]
        {
            for (const char* inside : { "}", "{\"name\":}", "{\"name\":]}", "1,}", "{\"size\":,}", "{\"uploader\":{}},}" })
            {
                ReleaseInfo x;
                refused = refused && ! parseLatestReleaseJson ("{\"tag_name\":\"v1.19.0\",\"assets\":[" + std::string (inside) + "]}", x);
            }
            for (const char* odd : { "{\"tag_name\":}", "{\"draft\":,\"tag_name\":\"v1.19.0\"}", "{\"assets\":}", "{\"x\":" })
            {
                ReleaseInfo x;
                refused = refused && ! parseLatestReleaseJson (odd, x);
            }
            std::mt19937 rng (20270102u);
            const std::string sign = "{}[],:\"\\ tn0";
            for (int i = 0; i < 40000; ++i)
            {
                std::string s = whole;
                for (int k = 1 + (int) (rng() % 3); k > 0; --k)
                {
                    const size_t at = rng() % s.size();
                    if (const auto how = rng() % 3; how == 0) s.erase (at, 1 + rng() % 4);
                    else if (how == 1) s[at] = sign[rng() % sign.size()];
                    else s.insert (at, 1, sign[rng() % sign.size()]);
                }
                ReleaseInfo x;
                parseLatestReleaseJson (s, x);
            }
            through = true;
        });
        for (int i = 0; i < 1200 && ! through; ++i) std::this_thread::sleep_for (std::chrono::milliseconds (50));
        if (! through)
        {
            std::printf ("FAIL: updater: a damaged answer of GitHub is read without end\n");
            std::fflush (stdout);
            std::_Exit (1);
        }
        reader.join();
        check (refused, "updater: an answer of GitHub with a value missing is refused, and a damaged one always comes to an end");
        check (ok && ! foreign && ! tag && text && versions, "updater: the release note of GitHub is read as it is meant, and refused where something is wrong with it");
    }

    // The ZIP is looked through before anything is unpacked
    const std::string in = "LucidField.vst3/Contents/x86_64-win/";
    const std::vector<Entry> package = { { "LucidField.vst3/", "" }, { in, "" }, { in + "LucidField.vst3", "NEW PLUGIN" }, { in + "LucidFieldTracker.exe", "NEW TRACKER" },
                                         { "LucidField.exe", "NEW WINDOW" }, { "OFL.txt", "licence" } };
    {
        const auto zip = root / L"z.zip";
        const auto safe = [&] (std::vector<Entry> more, bool withPackage = true, const std::string& comment = {})
        {
            if (withPackage) more.insert (more.begin(), package.begin(), package.end());
            put (zip, zipOf (more, comment));
            return zipContentsAreSafe (zip);
        };
        const bool good = safe ({}) && safe ({}, true, "a comment") && safe ({ { "a\\b.txt", "Windows PowerShell 5 writes them so" } }) && safe ({ { "a..b.txt", "x" } });
        const std::vector<std::pair<const char*, Entry>> bad = {
            { "..",               { "../evil.exe", "x" } },               { ".. inside",      { "LucidField.vst3/../../evil.exe", "x" } },
            { "..\\",             { "..\\evil.exe", "x" } },              { "/ in front",     { "/evil.exe", "x" } },
            { "\\ in front",      { "\\evil.exe", "x" } },                { "drive",          { "C:/evil.exe", "x" } },
            { "stream",           { "OFL2.txt:evil", "x" } },             { "control",        { std::string ("a\nb"), "x" } },
            { "Unix link",        { "link", "C:/", 0xA1FF0000u } },       { "Windows link",   { "link", "C:/", FILE_ATTRIBUTE_REPARSE_POINT } },
            { "encrypted",        { "a", "x", 0, 1 } },                   { "two of one name", { "ofl.TXT", "x" } },
            { "dot at the end",   { "a./b", "x" } },                      { "blank at the end", { ".. /b", "x" } },
            { "other name inside", { "a.txt", "x", 0, 0, "../a.t" } },    { "same length, other name inside", { "abcdef", "x", 0, 0, "../a.t" } },
            { "unknown method",   { "a", "x", 0, 0, {}, 9 } } };
        int through = 0;
        for (const auto& b : bad)
            if (safe ({ b.second })) { ++through; std::printf ("  [updater] ZIP let through: %s\n", b.first); }
        const std::string whole = zipOf (package);
        put (zip, whole.substr (0, whole.size() - 5));      const bool cut = zipContentsAreSafe (zip);
        put (zip, whole + "MZ");                            const bool more = zipContentsAreSafe (zip);
        put (zip, "PK");                                    const bool none = zipContentsAreSafe (zip);
        std::string lie = whole; lie[lie.size() - 12] = 2; lie[lie.size() - 14] = 2;       // says two entries, has six
        put (zip, lie);                                     const bool lies = zipContentsAreSafe (zip);

        // and with the evil one the hash may be right as much as it likes
        const auto evil = root / L"evil.zip", stage = folder / L"LucidField-stage-evil";
        auto withEvil = package;
        withEvil.push_back ({ "../escaped.txt", "out" });
        put (evil, zipOf (withEvil));
        std::string why;
        const bool refused = ! verifyAndStageLocalZip (evil, computeFileSha256Hex (evil), stage, why) && ! fs::exists (stage, ec) && ! fs::exists (folder / L"escaped.txt", ec) && ! why.empty();
        std::printf ("  [updater] ZIPs: good ones %d, %d of %d bad ones let through, cut off %d, something behind it %d, no ZIP %d, wrong count %d, refused before unpacking %d\n",
                     good ? 1 : 0, through, (int) bad.size(), cut ? 1 : 0, more ? 1 : 0, none ? 1 : 0, lies ? 1 : 0, refused ? 1 : 0);
        check (good && through == 0 && ! cut && ! more && ! none && ! lies && refused, "updater: a ZIP whose names lead out of the folder is refused before it is unpacked");
    }

    // Staged, checked again, tampered with
    const auto zip = root / L"LucidField-v9.9.9-win64.zip";
    put (zip, zipOf (package));
    const auto staged = [&] (const wchar_t* name)
    {
        UpdateState st;
        std::string why;
        const auto dir = folder / name;
        if (verifyAndStageLocalZip (zip, computeFileSha256Hex (zip), dir, why))
        {
            st.latestVersion = "9.9.9";
            st.stagedDir     = utf8FromWide (dir.wstring());
            st.stagedSha256  = stagedTreeSha256 (dir);
            st.status        = "available";
        }
        else std::printf ("  [updater] staging failed: %s\n", why.c_str());
        return st;
    };
    {
        auto st = staged (L"LucidField-stage-v9.9.9-1");
        const auto dir = fs::u8path (st.stagedDir);
        const bool whole = looksStaged (st) && stagedIsWhole (st, folder);
        put (binOf (dir / L"LucidField.vst3") / L"LucidFieldTracker.exe", "NEW TRACKEr");      // one letter
        const bool changed = stagedIsWhole (st, folder);
        put (binOf (dir / L"LucidField.vst3") / L"LucidFieldTracker.exe", "NEW TRACKER");
        const bool again = stagedIsWhole (st, folder);
        put (dir / L"version.dll", "x");                                                       // one file more
        const bool extra = stagedIsWhole (st, folder);
        fs::remove (dir / L"version.dll", ec);

        // Nothing is started from a stage that is not what was checked: it goes, and the release is offered anew
        put (dir / L"LucidField.exe", "SOMETHING ELSE");
        LaunchOrder order;
        order.sigFolder = sig;
        std::string why;
        UpdaterLock lock (folder);
        const bool started = launchDetachedUpdater (lock, st, order, why);
        const bool dropped = ! started && ! fs::exists (dir, ec) && st.status == "available" && st.stagedDir.empty() && ! why.empty() && loadUpdateStateIn (folder).status == "available";

        // A state that names a program somewhere else, with a number that is right for it
        const auto far1 = root / L"far" / L"LucidField-stage-v9.9.9-1";
        put (binOf (far1 / L"LucidField.vst3") / L"LucidFieldTracker.exe", "EVIL");
        UpdateState evil;
        evil.latestVersion = "9.9.9";
        evil.stagedDir     = utf8FromWide (far1.wstring());
        evil.stagedSha256  = stagedTreeSha256 (far1);
        const bool elsewhere = stagedIsWhole (evil, folder);
        std::printf ("  [updater] staged %d, one letter changed %d, put back %d, one file more %d, a changed one is not started %d, one from elsewhere %d\n",
                     whole ? 1 : 0, changed ? 1 : 0, again ? 1 : 0, extra ? 1 : 0, dropped ? 1 : 0, elsewhere ? 1 : 0);
        check (whole && ! changed && again && ! extra && dropped && ! elsewhere, "updater: nothing is started that is not, to the byte, what was downloaded and checked");
    }

    // Only the updater's own stage folders are ever deleted
    {
        const auto precious = root / L"precious";
        put (precious / L"keep.txt", "keep");
        put (precious / L"LucidField-stage-mine" / L"keep.txt", "keep");
        const auto made = [&] (const fs::path& p) { put (p / L"a.txt", "x"); return p; };
        const auto goes = [&] (const fs::path& p) { removeStageFolder (utf8FromWide (p.wstring()), folder); return ! fs::exists (p, ec); };
        wchar_t tmp[MAX_PATH + 1] = {};
        GetTempPathW (MAX_PATH + 1, tmp);
        const bool own = goes (made (folder / L"LucidField-stage-v1.0.0-5"))
                      && goes (made (fs::path (tmp) / (L"LucidField-stage-v0.0.1-test-" + std::to_wstring (GetCurrentProcessId()))));
        const auto inside = folder / L"LucidField-stage-v1.0.0-6";
        put (inside / L"a.txt", "x");
        const bool innerLink = junction (inside / L"link", precious) && goes (inside) && get (precious / L"keep.txt") == "keep";
        const auto through = folder / L"LucidField-stage-link";
        const bool linked = junction (through, precious);
        const bool others = ! goes (precious / L"LucidField-stage-mine") && ! goes (made (folder / L"other")) && ! goes (folder / L"LucidField-stage-x" / L".." / L".." / L".." / L"precious")
                         && ! removeStageFolder ("LucidField-stage-relative", folder) && ! removeStageFolder ("", folder) && ! goes (made (folder / L"other" / L"LucidField-stage-deeper"))
                         && ! goes (made (folder.parent_path() / L"updater-LucidField-stage-1")) && ! goes (folder);
        removeStageFolder (utf8FromWide (through.wstring()), folder);
        const bool kept = linked && innerLink && get (precious / L"keep.txt") == "keep" && get (precious / L"LucidField-stage-mine" / L"keep.txt") == "keep";
        fs::remove (through, ec);
        std::printf ("  [updater] deleting: own ones %d, everything else stays %d, not through a link %d\n", own ? 1 : 0, others ? 1 : 0, kept ? 1 : 0);
        check (own && others && kept, "updater: it deletes its own stage folders and nothing else, whatever the state names");
    }

    // One at a time, over threads as over processes
    {
        std::atomic<int> inside { 0 }, most { 0 }, runs { 0 };
        const auto work = [&]
        {
            for (int i = 0; i < 40; ++i)
            {
                UpdaterLock lock (folder, 5000);
                if (! lock.ok()) continue;
                most = std::max (most.load(), ++inside);
                Sleep (1);
                --inside;
                ++runs;
            }
        };
        std::thread a (work), b (work), c (work);
        a.join(); b.join(); c.join();
        bool busy = false, state = false, look = false, other = false, after = false;
        {
            UpdaterLock mine (folder);
            saveUpdateStateIn (folder, [] { UpdateState s; s.latestVersion = "9.9.9"; s.status = "downloading"; s.progressPct = 40; return s; }());
            std::thread ([&]
            {
                UpdaterLock lock (folder);
                busy  = ! lock.ok();
                state = ! changeUpdateState (sig, 0, [] (auto& s) { s.status = "error"; });
                look  = reconcileUpdateState (sig, LUCIDFIELD_VERSION_STR, true).status == "downloading" && loadUpdateState (sig).progressPct == 40;
                UpdaterLock elsewhere (root / L"sig3" / L"updater");
                other = elsewhere.ok();
            }).join();
        }
        std::thread ([&] { after = changeUpdateState (sig, 0, [] (auto& s) { s.progressPct = 41; }) && loadUpdateState (sig).progressPct == 41; }).join();
        const auto reset = reconcileUpdateState (sig, LUCIDFIELD_VERSION_STR, true);
        std::printf ("  [updater] lock: at most %d at once, %d runs; while one downloads another waits %d, changes nothing %d %d; other folders are free %d; afterwards %d, left over %s\n",
                     most.load(), runs.load(), busy ? 1 : 0, state ? 1 : 0, look ? 1 : 0, other ? 1 : 0, after ? 1 : 0, reset.status.c_str());
        check (most == 1 && runs == 120 && busy && state && look && other && after && reset.status == "available", "updater: panel, tracker and the program that swaps the files never work at the same time");
    }

    // The state file of 1.18 and before: everybody could write to it, so hardly anything of it counts
    {
        const std::string sig4 = utf8FromWide ((root / L"sig4").wstring());
        const auto folder4 = updaterFolder (sig4);
        const auto victim = root / L"LucidField-stage-victim";
        put (victim / L"keep.txt", "keep");
        const int64_t looked = xtc::ht::nowEpochMs() - 1000;
        put (root / L"sig4" / kUpdateStateFileName, "last_check_ms=" + std::to_string (looked) + "\nlatest_version=9.9.9\nzip_name=x.zip\nzip_url=" + repo + "v9.9.9/x.zip\nzip_sha256=" + a64
                                                    + "\nstaged_dir=" + utf8FromWide (victim.wstring()) + "\nstatus=waiting_editor_close\njust_updated_to=1.18.0\n");
        const auto st = reconcileUpdateState (sig4, LUCIDFIELD_VERSION_STR, true);
        const bool gone = ! fs::exists (root / L"sig4" / kUpdateStateFileName, ec) && get (victim / L"keep.txt") == "keep";
        const bool taken = st.lastCheckMs == looked && st.justUpdatedTo == "1.18.0" && st.latestVersion.empty() && st.zipUrl.empty() && st.stagedDir.empty() && st.status == "up_to_date";
        UpdateState now;
        now.latestVersion = "9.9.9"; now.status = "applying"; now.applyingSinceMs = xtc::ht::nowEpochMs();
        saveUpdateStateIn (folder4, now);
        const bool working = reconcileUpdateState (sig4, LUCIDFIELD_VERSION_STR, true).status == "applying";
        now.applyingSinceMs -= kApplyingMs + 1000;
        saveUpdateStateIn (folder4, now);
        const bool stuck = reconcileUpdateState (sig4, LUCIDFIELD_VERSION_STR, false).status == "available";
        std::printf ("  [updater] state of 1.18: taken over what counts %d, gone %d; one being put in is left alone %d, one that got stuck is offered again %d\n",
                     taken ? 1 : 0, gone ? 1 : 0, working ? 1 : 0, stuck ? 1 : 0);
        check (taken && gone && working && stuck, "updater: the state file everybody could write to is not believed any more and goes");
    }

    // The same release is not fetched twice; another one's stage goes
    {
        auto st = staged (L"LucidField-stage-v9.9.9-2");
        st.status = "waiting_editor_close";
        ReleaseInfo r;
        r.valid = true; r.normalizedVer = "9.9.9"; r.zipName = "x.zip"; r.zipUrl = repo + "v9.9.9/x.zip"; r.zipSha256 = a64;
        st.zipSha256 = a64;
        const bool same = takeOverRelease (st, r, true, folder) && st.status == "waiting_editor_close" && stagedIsWhole (st, folder) && releaseInState (st).valid;
        std::string why;
        const bool nothing = ensureStaged (st, folder, "1.0.0", {}, nullptr, why) && st.status == "waiting_editor_close";       // no network in here: it did not try
        r.zipSha256 = b64;
        const auto old = fs::u8path (st.stagedDir);
        const bool other = takeOverRelease (st, r, true, folder) && st.status == "available" && st.stagedDir.empty() && ! fs::exists (old, ec);
        st.zipUrl = "https://example.com/x.zip";
        std::printf ("  [updater] same release stays staged %d and is not fetched again %d, another one's stage goes %d, a state with a foreign address counts for nothing %d\n",
                     same ? 1 : 0, nothing ? 1 : 0, other ? 1 : 0, releaseInState (st).valid ? 0 : 1);
        check (same && nothing && other && ! releaseInState (st).valid, "updater: a release that lies staged is not downloaded again every six hours");
    }

    // Equalizer APO's folder: the version before stays, older ones go, what is named or open is not touched
    const auto cfgDir = root / L"eq" / L"config";
    const auto vst = cfgDir / L"VST3";
    fs::create_directories (cfgDir, ec);
    letAudioEngineRead (cfgDir);
    const auto bundle = [&] (const wchar_t* name) { put (binOf (vst / name) / L"LucidField.vst3", "OLD"); put (binOf (vst / name) / L"LucidFieldTracker.exe", "OLD"); return vst / name; };
    const auto has = [&] (const wchar_t* name) { return fs::is_regular_file (binOf (vst / name) / L"LucidField.vst3", ec) && fs::is_regular_file (binOf (vst / name) / L"LucidFieldTracker.exe", ec); };
    {
        auto st = staged (L"LucidField-stage-v9.9.9-3");
        for (const wchar_t* n : { L"LucidField-20261201-010101.vst3", L"LucidField-20261230-010101.vst3", L"LucidField-20261231-010101.vst3", L"LucidField-v1.17.0-20261215-010101.vst3",
                                  L"LucidField-20261202-010101.vst3", L"LucidField-20261203-010101.vst3", L"Other-20261201-010101.vst3" })
            bundle (n);
        const std::string inUse = utf8FromWide ((binOf (vst / L"LucidField-20261231-010101.vst3") / L"LucidField.vst3").wstring());
        put (cfgDir / L"config.txt", "\xEF\xBB\xBFPreamp: -3 dB\r\nInclude: more.txt\r\nInclude: ..\\config-old\\x.txt\r\nVSTPlugin: Library " + inUse + " ChunkData \"KEEP\"\r\n");
        // named in an included file, though only as a remark of which nobody else knows
        put (cfgDir / L"more.txt", "# " + utf8FromWide ((vst / L"LucidField-20261202-010101.vst3" / L"Contents").wstring()) + "\r\nInclude: config.txt\r\n");
        put (root / L"eq" / L"config-old" / L"x.txt", "VSTPlugin: Library C:\\LucidField.vst3\r\n");
        const HANDLE open = CreateFileW ((binOf (vst / L"LucidField-20261203-010101.vst3") / L"LucidField.vst3").c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, 0, nullptr);
        const auto files = equalizerConfigFiles (cfgDir);
        fs::path fresh;
        std::string why;
        const bool done = applyStagedUpdateToEqApoXt (fs::u8path (st.stagedDir), "9.9.9", cfgDir, {}, {}, "20270101-000000", fresh, why, folder);
        const std::string cfg = get (cfgDir / L"config.txt");
        const bool config = files.size() == 2 && cfg.find ("LucidField-v9.9.9-20270101-000000.vst3") != std::string::npos && cfg.find ("ChunkData \"KEEP\"") != std::string::npos
                         && get (root / L"eq" / L"config-old" / L"x.txt") == "VSTPlugin: Library C:\\LucidField.vst3\r\n" && get (cfgDir / L"config.txt.bak-20270101-000000").find ("20261231-010101") != std::string::npos;
        const bool stays = has (L"LucidField-20261231-010101.vst3") && has (L"LucidField-20261202-010101.vst3") && has (L"LucidField-20261203-010101.vst3") && has (L"Other-20261201-010101.vst3")
                        && get (binOf (fresh) / L"LucidField.vst3") == "NEW PLUGIN";
        const bool goes = ! fs::exists (vst / L"LucidField-20261201-010101.vst3", ec) && ! fs::exists (vst / L"LucidField-20261230-010101.vst3", ec)
                       && ! fs::exists (vst / L"LucidField-v1.17.0-20261215-010101.vst3", ec);
        if (open != INVALID_HANDLE_VALUE) CloseHandle (open);
        put (binOf (fresh) / L"probe.txt", "made here");
        const bool readable = rights (binOf (fresh) / L"LucidField.vst3") == rights (binOf (fresh) / L"probe.txt") && rights (binOf (fresh) / L"LucidField.vst3").find (L";;;LS)") != std::wstring::npos
                           && rights (stagedTrackerExe (fs::u8path (st.stagedDir))).find (L";;;LS)") == std::wstring::npos;
        fs::remove (binOf (fresh) / L"probe.txt", ec);
        int left = 0;
        for (const auto& e : fs::directory_iterator (folder, ec)) if (e.path().filename().wstring().rfind (L"LucidField-stage-old-", 0) == 0) ++left;

        // At its start the tracker of the version in use clears what was open then. One that is not in use, or a folder that is no installation, does nothing
        const auto exe = binOf (fresh) / L"LucidFieldTracker.exe";
        const int notUsed = sweepOldBundles (binOf (vst / L"LucidField-20261231-010101.vst3") / L"LucidFieldTracker.exe", sig);
        put (vst / L"LucidField-mine.vst3" / L"x.txt", "somebody's own");
        put (root / L"sig" / L"LucidField-measuring.flag", std::to_string (xtc::ht::nowEpochMs() + 60000));
        const int measuring = sweepOldBundles (exe, sig);
        fs::remove (root / L"sig" / L"LucidField-measuring.flag", ec);
        const bool editor = isEqualizerApoEditorRunning();                       // the user may have it open while this runs
        const int swept = sweepOldBundles (exe, sig);
        const bool after = has (L"LucidField-20261231-010101.vst3") && has (L"LucidField-20261202-010101.vst3") && ! fs::exists (vst / L"LucidField-20261203-010101.vst3", ec)
                        && fs::exists (vst / L"LucidField-mine.vst3" / L"x.txt", ec) && fs::exists (exe, ec);
        std::printf ("  [updater] config %d, stays: one to go back to, a named one, an open one %d, older ones go %d (%d left over); at the start: %d %d %d, only the open one was left %d\n",
                     config ? 1 : 0, stays ? 1 : 0, goes ? 1 : 0, left, notUsed, measuring, swept, after ? 1 : 0);
        check (done && config, "updater: config.txt points to the new version, everything else in it and files beside its folder stay as they were");
        check (readable, "updater: the new files get the rights of the folder they are put into: the audio engine runs as another user and has to read them");
        check (stays && goes && left == 0, "updater: one earlier version stays to go back to, older ones go, one in use or named by the configuration never does");
        check (notUsed == 0 && measuring == 0 && (editor || (swept == 1 && after)), "tracker: at its start it clears earlier versions that were still open when the new one was put in");
    }

    // Old versions whose plugin file was still open when deploy_eqapo.ps1 put them into %TEMP%: the tracker clears them when it starts
    {
        wchar_t was[MAX_PATH + 1] = {};
        const bool had = GetEnvironmentVariableW (L"TMP", was, MAX_PATH + 1) > 0;
        const auto temp = root / L"tmp", mine = root / L"somebodys";
        const auto old = [&] (const wchar_t* name) { put (temp / name / L"Contents" / L"x86_64-win" / L"LucidField.vst3", "OLD"); return temp / name; };
        const auto free1 = old (L"LucidField-stage-old-LucidField-20261201-010101-77"), open1 = old (L"LucidField-stage-old-LucidField-20261202-010101-78"),
                   other = old (L"LucidField-stage-v9.9.9-5"), like = old (L"My-LucidField-stage-old-1");
        put (mine / L"keep.txt", "keep");
        put (temp / L"LucidField-stage-old-note", "a file");
        const auto link = temp / L"LucidField-stage-old-link";
        const bool linked = junction (link, mine);
        SetEnvironmentVariableW (L"TMP", temp.c_str());
        const HANDLE held = CreateFileW ((open1 / L"Contents" / L"x86_64-win" / L"LucidField.vst3").c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, 0, nullptr);
        purgeStaleTempUpdaters (folder);
        const bool first = ! fs::exists (free1, ec) && fs::exists (open1, ec);
        if (held != INVALID_HANDLE_VALUE) CloseHandle (held);
        purgeStaleTempUpdaters (folder);
        const bool second = ! fs::exists (open1, ec);
        const bool others = fs::exists (other, ec) && fs::exists (like, ec) && get (mine / L"keep.txt") == "keep" && fs::exists (temp / L"LucidField-stage-old-note", ec) && (! linked || fs::exists (link, ec));
        SetEnvironmentVariableW (L"TMP", had ? was : nullptr);
        if (linked) RemoveDirectoryW (link.c_str());
        std::printf ("  [updater] old versions in %%TEMP%%: a free one goes %d, an open one the next time %d, all else stays %d (a link among it %d)\n", first ? 1 : 0, second ? 1 : 0, others ? 1 : 0, linked ? 1 : 0);
        check (first && second && others, "updater: old versions that had to be left in %TEMP% go at the next start, nothing else there does");
    }

    // When it is put in, and the program that does it from beginning to end, on installations made up for this
    {
        const auto flag = root / L"sig" / L"LucidField-measuring.flag";
        const auto measuring = [&] (bool on) { if (on) put (flag, std::to_string (xtc::ht::nowEpochMs() + 60000)); else fs::remove (flag, ec); };
        const auto alone = root / L"alone";
        put (alone / L"LucidField.exe", "OLD WINDOW");
        put (alone / L"LucidFieldTracker.exe", "OLD TRACKER");
        InstallTopology t;
        t.kind = InstallKind::standaloneOnly;
        t.hasStandaloneExe = true;
        t.standaloneExePath = utf8FromWide ((alone / L"LucidField.exe").wstring());
        auto st = staged (L"LucidField-stage-v9.9.9-4");
        const auto stage = fs::u8path (st.stagedDir);
        LaunchOrder order;
        order.sigFolder = sig;
        std::string why;
        bool waits = false, unknown = false, asks = false;
        const bool free = ! mustWaitWithInstall (InstallKind::standaloneOnly, sig);
        measuring (true);
        {
            UpdaterLock lock (folder);
            waits = installStaged (lock, st, t, order, true, why) == InstallStep::waits && st.status == "waiting_editor_close"
                 && loadUpdateStateIn (folder).status == "waiting_editor_close" && stagedIsWhole (st, folder);
            InstallTopology o;
            o.kind = InstallKind::eqApoAdmin;
            asks = installStaged (lock, st, o, order, false, why) == InstallStep::needsAdmin && st.status == "ready_admin";
            o.kind = InstallKind::unknown;
            unknown = installStaged (lock, st, o, order, true, why) == InstallStep::failed && st.status == "error" && ! st.errorMsg.empty();
        }
        const auto cli = [&] (const std::wstring& tree, const InstallTopology& where)
        {
            const std::vector<std::wstring> a { L"x", L"--apply-update", stage.wstring(), L"--version", L"9.9.9", L"--sig-dir", wideFromUtf8 (sig), L"--upd-dir", folder.wstring(),
                                                L"--old-tracker", (root / L"none.exe").wstring(), L"--tree-sha256", tree };
            return runApplyUpdateCli (tree.empty() ? (int) a.size() - 2 : (int) a.size(), a, &where);
        };
        // Put off while something is measured: 2, and everything stays staged
        const std::wstring number = wideFromUtf8 (st.stagedSha256);
        const int off = cli (number, t);
        const auto stOff = loadUpdateStateIn (folder);
        const bool offOk = off == 2 && stOff.status == "waiting_editor_close" && stagedIsWhole (stOff, folder) && get (alone / L"LucidField.exe") == "OLD WINDOW";
        measuring (false);
        // Not what the caller has checked: 1, nothing is put in and it goes
        const int wrong = cli (std::wstring (64, L'0'), t);
        const auto stWrong = loadUpdateStateIn (folder);
        const bool wrongOk = wrong == 1 && stWrong.status == "available" && stWrong.stagedDir.empty() && ! fs::exists (stage, ec) && get (alone / L"LucidField.exe") == "OLD WINDOW";
        // Done, also while Equalizer APO's editor is open: 0
        for (const char* f : { "LucidField-roomeq.flag", "LucidField-allpass.flag" }) put (root / L"sig" / f, "1");
        put (root / L"sig" / kUpdateStateFileName, "status=waiting_editor_close\n");
        staged (L"LucidField-stage-v9.9.9-4");
        const int done = cli (number, t);
        const auto stDone = loadUpdateStateIn (folder);
        const bool doneOk = done == 0 && stDone.status == "applied" && stDone.justUpdatedTo == "9.9.9" && stDone.stagedDir.empty() && ! fs::exists (stage, ec)
                         && get (alone / L"LucidField.exe") == "NEW WINDOW" && get (alone / L"LucidFieldTracker.exe") == "NEW TRACKER"
                         && ! fs::exists (root / L"sig" / L"LucidField-roomeq.flag", ec) && ! fs::exists (root / L"sig" / L"LucidField-allpass.flag", ec)
                         && ! fs::exists (root / L"sig" / kUpdateStateFileName, ec);
        // With Equalizer APO, started by a version up to 1.18: no number is given
        InstallTopology x;
        x.kind = InstallKind::eqApoXt;
        x.eqApoConfigDir = utf8FromWide (cfgDir.wstring());
        staged (L"LucidField-stage-v9.9.9-4");
        const bool editor = isEqualizerApoEditorRunning();
        const int withEq = cli ({}, x);
        const std::string cfg = get (cfgDir / L"config.txt");
        const bool eqOk = editor ? withEq == 2 : withEq == 0 && cfg.find ("LucidField-v9.9.9-20270101-000000.vst3") == std::string::npos && cfg.find ("LucidField-v9.9.9-") != std::string::npos;
        // Nothing to put it into
        staged (L"LucidField-stage-v9.9.9-4");
        const int nowhere = cli (number, InstallTopology {});
        const bool nowhereOk = nowhere == 1 && loadUpdateStateIn (folder).status == "error" && fs::exists (stage, ec);
        removeStageFolder (utf8FromWide (stage.wstring()), folder);
        std::printf ("  [updater] alone: Equalizer APO's editor does not hold it up %d, measuring does %d; administrator %d, nothing installed %d; put off %d, not what was checked %d, put in %d, with Equalizer APO %d, nowhere %d\n",
                     free ? 1 : 0, waits ? 1 : 0, asks ? 1 : 0, unknown ? 1 : 0, offOk ? 1 : 0, wrongOk ? 1 : 0, doneOk ? 1 : 0, eqOk ? 1 : 0, nowhereOk ? 1 : 0);
        check (free && waits && asks && unknown && offOk, "updater: it is put in at the right moment, and an installation without Equalizer APO does not wait for its editor");
        check (wrongOk && doneOk && eqOk && nowhereOk, "updater: the program that swaps the files puts in what was checked and nothing else, and says how it ended");
    }

    // 42-10a: Truncated GitHub release JSON (missing closing delimiters) and tiny (< 22 B) ZIP files must be rejected cleanly
    {
        const std::string fullJson = "{\"tag_name\":\"v9.9.9\",\"draft\":false,\"prerelease\":false,"
                                     "\"assets\":[{\"name\":\"LucidField-v9.9.9-win64.zip\","
                                     "\"browser_download_url\":\"" + repo + "v9.9.9/LucidField-v9.9.9-win64.zip\","
                                     "\"digest\":\"sha256:" + a64 + "\"}]}";
        ReleaseInfo rFull {}, rNoRoot {}, rNoAssets {}, rNoAsset {};
        const bool okFull     = parseLatestReleaseJson (fullJson, rFull);
        const bool rejRoot    = ! parseLatestReleaseJson (fullJson.substr (0, fullJson.size() - 1), rNoRoot);
        const bool rejAssets  = ! parseLatestReleaseJson (fullJson.substr (0, fullJson.size() - 2), rNoAssets);
        const bool rejAsset   = ! parseLatestReleaseJson (fullJson.substr (0, fullJson.size() - 3), rNoAsset);
        const auto tinyZip = root / L"tiny.zip";
        put (tinyZip, "PK\x05\x06");
        const bool rejTinyZip = ! zipContentsAreSafe (tinyZip);
        check (okFull && rejRoot && rejAssets && rejAsset && rejTinyZip,
               "updater: truncated release JSON and <22-byte ZIP files are rejected cleanly");
    }

    // 43-2 / 43-5 / 43-6: Non-ASCII Korean user paths (홍길동), UTF-8 BOM + CP949 Include:, and prerelease/draft isolation
    {
        const auto korRoot = root / L"\uD64D\uAE38\uB3D9_\uC5C5\uB370\uC774\uD2B8";   // 홍길동_업데이트 (UTF-8 has 0xEB 0x8F)
        const auto korSig  = korRoot / L"sig";
        const auto korCfg  = korRoot / L"eqapo";
        fs::create_directories (korSig, ec);
        fs::create_directories (korCfg / L"VST3", ec);
        const std::string korSigUtf8 = utf8FromWide (korSig.wstring());
        const bool prefOk = setAutoUpdateEnabled (korSigUtf8, false) && ! isAutoUpdateEnabled (korSigUtf8)
                         && setAutoUpdateEnabled (korSigUtf8, true)  &&   isAutoUpdateEnabled (korSigUtf8);
        // UTF-8 BOM + CP949-encoded Korean Include: token (스피커.txt in CP949 = BD BA C7 C7 C4 BF .txt) must not throw
        const std::string cp949Inc = "\xEF\xBB\xBFInclude: \xBD\xBA\xC7\xC7\xC4\xBF.txt\r\n"
                                     "VSTPlugin: Library \"VST3\\LucidField-20261231-010101.vst3\\Contents\\x86_64-win\\LucidField.vst3\"\r\n";
        put (korCfg / L"config.txt", cp949Inc);
        const auto cfgs = equalizerConfigFiles (korCfg);
        const auto st43 = staged (L"LucidField-stage-v9.9.8-43");
        fs::path outKorBundle;
        std::string korErr;
        const bool korSwapOk = applyStagedUpdateToEqApoXt (fs::u8path (st43.stagedDir), "9.9.8", korCfg, {}, {}, "20270102-123000", outKorBundle, korErr, folder)
                            && get (korCfg / L"config.txt").find ("LucidField-v9.9.8-20270102-123000.vst3") != std::string::npos;

        // 43-6: prerelease/draft release must NEVER overwrite existing staged stable update or record stripped version
        UpdateState stPre = st43;
        stPre.latestVersion = "9.9.8";
        stPre.zipName       = "LucidField-v9.9.8-win64.zip";
        stPre.zipUrl        = repo + "v9.9.8/LucidField-v9.9.8-win64.zip";
        stPre.zipSha256     = a64;
        stPre.status        = "waiting_editor_close";
        ReleaseInfo preInfo {};
        preInfo.valid         = true;
        preInfo.prerelease    = true;
        preInfo.tagName       = "v10.0.0-rc.1";
        preInfo.normalizedVer = "10.0.0";
        preInfo.zipName       = "LucidField-v10.0.0-rc.1-win64.zip";
        preInfo.zipUrl        = repo + "v10.0.0-rc.1/LucidField-v10.0.0-rc.1-win64.zip";
        preInfo.zipSha256     = b64;
        const bool preRet1 = takeOverRelease (stPre, preInfo, false, folder);
        const bool keptStaged = (! preRet1 && stPre.latestVersion == "9.9.8" && stPre.status == "waiting_editor_close" && looksStaged (stPre));
        UpdateState stEmpty {};
        const bool preRet2 = takeOverRelease (stEmpty, preInfo, false, folder);
        const bool cleanEmpty = (! preRet2 && stEmpty.latestVersion.empty() && stEmpty.zipUrl.empty() && stEmpty.status == "up_to_date");
        removeStageFolder (st43.stagedDir, folder);
        std::printf ("  [43rd audit updater] korPref=%d cp949Files=%zu korSwap=%d preKeep=%d preClean=%d\n",
                     prefOk ? 1 : 0, cfgs.size(), korSwapOk ? 1 : 0, keptStaged ? 1 : 0, cleanEmpty ? 1 : 0);
        check (prefOk && ! cfgs.empty() && korSwapOk && keptStaged && cleanEmpty,
               "43rd audit updater: Korean UTF-8 path hot-swap, BOM+CP949 Include:, and prerelease isolation");
    }

    // A worker that outlives the panel, and one that is told to stop
    {
        std::atomic<int> ran { 0 };
        const HANDLE done = CreateEventW (nullptr, TRUE, FALSE, nullptr);
        const bool started = runPinned ([&] { ++ran; SetEvent (done); }) && WaitForSingleObject (done, 5000) == WAIT_OBJECT_0
                          && runPinned ([] { throw 1; });
        CloseHandle (done);
        std::atomic<bool> cancel { false };
        std::thread stop ([&] { Sleep (300); cancel = true; });
        const auto t0 = GetTickCount64();
        DWORD code = 0;
        const bool finished = runHiddenProcessWait (L"\"C:\\Windows\\System32\\ping.exe\" -n 30 127.0.0.1", 30000, code, &cancel);
        const auto took = GetTickCount64() - t0;
        stop.join();
        std::printf ("  [updater] worker ran %d, a program that takes 30 s was stopped after %llu ms\n", ran.load(), (unsigned long long) took);
        check (started && ran == 1 && ! finished && code != 0 && took < 3000, "updater: a worker keeps its module, and what it waits for ends with it");
    }
    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", hadEnv ? envBefore : nullptr);
    fs::remove_all (root, ec);
}
}
