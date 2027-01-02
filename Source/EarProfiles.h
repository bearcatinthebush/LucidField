#pragma once

// Multi-listener ear measurement & head-tracking zero profile manager.
// Stores each listener's own measurement bundle under <signalFolder>/profiles/<id>/:
//   - ears.xtch             (personal in-ear HRIR/XTC measurement)
//   - reftpl.bin            (frontal face reference template paired with zeroFaceW/zeroYawDeg)
//   - seat-reftpl.bin       (measured-seat face reference template)
//   - seat-zero.txt         (measured-seat zero coordinates)
//   - headtrack-profile.cfg (per-listener zero & optical scale; excludes global camera/mirror/enabled)
// Shared room map (LucidField-room.bin) and global hardware preferences (enabled, preferredCamera, mirrorX)
// remain shared across all profiles so switching listeners never loses room learning or camera settings.

#include "HeadTrackBridge.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #ifndef NOMINMAX
    #define NOMINMAX
  #endif
  #include <windows.h>
  #include <aclapi.h>
#endif

namespace xtc::profiles
{
struct ProfileInfo
{
    std::string id;
    std::string name;
    int64_t     createdMs = 0;
    int64_t     updatedMs = 0;
};

struct RoomTurnSnapshot
{
    bool        valid    = false;
    int32_t     roomW    = 0, roomH = 0;
    float       focal    = 1.0f / xtc::ht::kDefaultTanHalfHfov2;
    float       m[9]     = { 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f };
    std::string camera;
    uint64_t    originId = 0;   // 43-7: room-map coordinate-frame generation ID (v3 LucidField-room.bin)
};

struct ProfileHeadTrack
{
    bool             hasZero             = false;
    float            zeroCx              = 0.5f;
    float            zeroCy              = 0.5f;
    float            zeroFaceW           = 0.18f;
    float            zeroYawDeg          = 0.0f;
    float            cameraDistCm        = 90.0f;
    float            acousticScaleFactor = 1.0f;
    float            speakerHalfAngleDeg   = xtc::ht::kDefaultSpeakerHalfAngleDeg;
    float            speakerDistCm         = xtc::ht::kDefaultSpeakerDistCm;
    float            speakerDistWeight     = 0.0f;
    float            speakerDistLagUs      = 0.0f;
    bool             speakerGeometryManual = false;
    float            faceDepthScale        = 1.0f;
    float            lensTanHalfHfov2      = xtc::ht::kDefaultTanHalfHfov2;
    float            lensRadialK1          = 0.0f;
    bool             lensAcousticCalibrated = false;
    RoomTurnSnapshot roomTurn;
};

// The plugin's windows and the tray program change the same profiles: one at a time. Whoever could not have the lock
// (ok() is false) changes nothing.
#ifdef _WIN32
inline std::wstring profileLockName (const std::string& sigFolder)
{
    const uint32_t id = xtc::ht::HeadTrackSharedMap::lockIdOf (sigFolder + "\\profiles");       // 0: the real folder
    wchar_t text[64] = {};
    if (id == 0u) std::swprintf (text, 64, L"Local\\LucidField_Profiles_v1");
    else          std::swprintf (text, 64, L"Local\\LucidField_Profiles_v1_%08x", id);
    return text;
}
struct ProfileProcessLock
{
    xtc::ht::SessionLock lock;
    explicit ProfileProcessLock (const std::string& sigFolder) { lock.take (profileLockName (sigFolder).c_str(), 2000); }
    bool ok() const noexcept { return lock.held; }
};
#else
struct ProfileProcessLock
{
    explicit ProfileProcessLock (const std::string&) {}
    bool ok() const noexcept { return true; }
};
#endif

// Canonical ProfileHeadTrack -> PersistedConfig projection shared identically by PluginProcessor & TrayActions
inline void applyProfileHeadTrackToConfig (const ProfileHeadTrack& ht, xtc::ht::PersistedConfig& pcfg,
                                           float frameAspect = 9.0f / 16.0f) noexcept
{
    pcfg.hasZero                = ht.hasZero;
    pcfg.acousticScaleFactor    = std::clamp (ht.acousticScaleFactor, 0.35f, 2.8f);
    pcfg.speakerHalfAngleDeg    = xtc::ht::clampSpeakerHalfAngle (ht.speakerHalfAngleDeg);
    pcfg.speakerDistCm          = xtc::ht::clampSpeakerDistCm (ht.speakerDistCm);
    pcfg.speakerDistWeight      = xtc::ht::clampSpeakerDistWeight (ht.speakerDistWeight);
    pcfg.speakerDistLagUs       = xtc::ht::clampSpeakerDistLagUs (ht.speakerDistLagUs);
    pcfg.speakerGeometryManual  = ht.speakerGeometryManual;
    pcfg.faceDepthScale         = std::clamp (ht.faceDepthScale, 0.72f, 1.32f);
    // Preserve physical webcam's acoustic lens calibration when switching to a profile that hasn't calibrated its own yet
    if (ht.lensAcousticCalibrated)
    {
        pcfg.lensAcousticCalibrated = true;
        pcfg.lensTanHalfHfov2       = xtc::ht::clampTanHalfHfov2 (ht.lensTanHalfHfov2);
        pcfg.lensRadialK1           = xtc::ht::clampRadialK1 (ht.lensRadialK1);
    }
    else if (! pcfg.lensAcousticCalibrated)
    {
        pcfg.lensTanHalfHfov2       = xtc::ht::kDefaultTanHalfHfov2;
        pcfg.lensRadialK1           = 0.0f;
    }
    if (ht.hasZero)
    {
        pcfg.zeroCx       = std::clamp (ht.zeroCx, 0.05f, 0.95f);
        pcfg.zeroCy       = std::clamp (ht.zeroCy, 0.05f, 0.95f);
        pcfg.zeroFaceW    = std::clamp (ht.zeroFaceW, 0.02f, 0.85f);
        pcfg.zeroYawDeg   = std::clamp (ht.zeroYawDeg, -45.0f, 45.0f);
        pcfg.cameraDistCm = xtc::ht::calibratedDistanceCm (pcfg.zeroCx, pcfg.zeroCy, pcfg.zeroFaceW,
                                                           pcfg.lensTanHalfHfov2, pcfg.lensRadialK1, frameAspect);
    }
    else
    {
        pcfg.zeroCx       = 0.5f;
        pcfg.zeroCy       = 0.5f;
        pcfg.zeroFaceW    = 0.18f;
        pcfg.zeroYawDeg   = 0.0f;
        pcfg.cameraDistCm = 90.0f;
    }
}

inline bool readRoomTurnSnapshot (const std::string& sigFolder, RoomTurnSnapshot& out)
{
    out = RoomTurnSnapshot {};
    const auto roomPath = std::filesystem::u8path (sigFolder) / "LucidField-room.bin";
    constexpr size_t kHdrBytes = 4 + 4 + 4 + 4 + 4 + 36 + 24 + 128;
    char hdr[kHdrBytes] = {};
    uint64_t tailOrigin = 0;
    bool hasTailOrigin = false;
    bool readOk = false;
   #ifdef _WIN32
    for (int attempt = 0; attempt < 6; ++attempt)
    {
        HANDLE h = CreateFileW (roomPath.wstring().c_str(), GENERIC_READ,
                                FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (h == INVALID_HANDLE_VALUE)
        {
            const DWORD err = GetLastError();
            if (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND)
                return false;
            Sleep (3);
            continue;
        }
        DWORD got = 0;
        const BOOL ok = ReadFile (h, hdr, (DWORD) kHdrBytes, &got, nullptr);
        if (ok && got == kHdrBytes)
        {
            LARGE_INTEGER fsz {};
            if (GetFileSizeEx (h, &fsz) && fsz.QuadPart >= (LONGLONG) (kHdrBytes + 8))
            {
                LARGE_INTEGER back {};
                back.QuadPart = -8;
                DWORD gotTail = 0;
                if (SetFilePointerEx (h, back, nullptr, FILE_END)
                    && ReadFile (h, &tailOrigin, 8, &gotTail, nullptr) && gotTail == 8)
                    hasTailOrigin = true;
            }
            readOk = true;
        }
        CloseHandle (h);
        if (readOk) break;
        Sleep (3);
    }
   #else
    std::ifstream i (roomPath, std::ios::binary);
    readOk = (bool) i.read (hdr, (std::streamsize) kHdrBytes);
    if (readOk)
    {
        i.seekg (0, std::ios::end);
        if (i.tellg() >= (std::streampos) (kHdrBytes + 8))
        {
            i.seekg (-8, std::ios::end);
            hasTailOrigin = (bool) i.read ((char*) &tailOrigin, 8);
        }
    }
   #endif
    if (! readOk) return false;
    auto rd = [&] (size_t off, auto& v) { std::memcpy (&v, hdr + off, sizeof (v)); };
    uint32_t magic = 0, ver = 0;
    rd (0, magic); rd (4, ver);
    if (magic != 0x4D4F4F52u || ver < 1 || ver > 3) return false;
    rd (8, out.roomW); rd (12, out.roomH); rd (16, out.focal);
    if (out.roomW < 80 || out.roomH < 60 || out.roomW > 8000 || out.roomH > 8000
        || ! (out.focal > 0.3f && out.focal < 1.5f))
        return false;
    for (int k = 0; k < 9; ++k)
    {
        rd (20 + (size_t) k * 4, out.m[k]);
        if (! std::isfinite (out.m[k]) || std::abs (out.m[k]) > 1.01f)
            return false;
    }
    char camBuf[128] = {};
    std::memcpy (camBuf, hdr + 80, 128);
    camBuf[127] = '\0';
    out.camera   = camBuf;
    out.originId = (ver >= 3 && hasTailOrigin) ? tailOrigin : 0ull;
    out.valid    = true;
    return true;
}

inline void reprojectSpotBetweenTurns (const RoomTurnSnapshot& fromTurn, const RoomTurnSnapshot& toTurn,
                                       float& ioCx, float& ioCy, float& ioW) noexcept
{
    if (! fromTurn.valid || ! toTurn.valid || fromTurn.camera != toTurn.camera
        || fromTurn.roomW != toTurn.roomW || fromTurn.roomH != toTurn.roomH)
        return;
    const float high = (float) toTurn.roomH / (float) std::max (1, toTurn.roomW);
    auto applyMat = [high] (const float (&r)[9], float f, bool inv, float cx, float cy, float w, float& ox, float& oy, float& ow) -> bool
    {
        const float x = cx - 0.5f, y = (cy - 0.5f) * high;
        const float a = inv ? (r[0] * x + r[3] * y + r[6] * f) : (r[0] * x + r[1] * y + r[2] * f);
        const float b = inv ? (r[1] * x + r[4] * y + r[7] * f) : (r[3] * x + r[4] * y + r[5] * f);
        const float c = inv ? (r[2] * x + r[5] * y + r[8] * f) : (r[6] * x + r[7] * y + r[8] * f);
        if (c < 0.2f * f) return false;
        const float X = f * a / c, Y = f * b / c;
        ox = std::clamp (X + 0.5f, 0.05f, 0.95f);
        oy = std::clamp (Y / high + 0.5f, 0.05f, 0.95f);
        ow = std::clamp (w * std::sqrt ((X * X + Y * Y + f * f) / (x * x + y * y + f * f)), 0.02f, 0.85f);
        return true;
    };
    float rx = ioCx, ry = ioCy, rw = ioW;
    if (applyMat (fromTurn.m, fromTurn.focal, true, ioCx, ioCy, ioW, rx, ry, rw))
        applyMat (toTurn.m, toTurn.focal, false, rx, ry, rw, ioCx, ioCy, ioW);
}

struct ProfileStoreState
{
    std::string              activeId;
    std::vector<ProfileInfo> list;

    const ProfileInfo* find (const std::string& id) const noexcept
    {
        for (const auto& p : list)
            if (p.id == id) return &p;
        return nullptr;
    }

    const ProfileInfo* active() const noexcept
    {
        return find (activeId);
    }
};

inline bool isSafeId (const std::string& id) noexcept
{
    if (id.empty() || id.size() > 48) return false;
    for (unsigned char c : id)
        if (! (std::isalnum (c) || c == '-' || c == '_'))
            return false;
    return true;
}

inline std::string sanitizeName (const std::string& raw)
{
    std::string cleaned;
    cleaned.reserve (raw.size());
    bool prevSpace = true;
    for (size_t i = 0; i < raw.size(); ++i)
    {
        const unsigned char c = (unsigned char) raw[i];
        if (c == '\r' || c == '\n' || c == '\t' || c < 0x20u || c == 0x7Fu)
        {
            if (! prevSpace && ! cleaned.empty()) { cleaned.push_back (' '); prevSpace = true; }
            continue;
        }
        if (c == ' ')
        {
            if (! prevSpace) { cleaned.push_back (' '); prevSpace = true; }
            continue;
        }
        cleaned.push_back ((char) c);
        prevSpace = false;
    }
    while (! cleaned.empty() && cleaned.back() == ' ')
        cleaned.pop_back();

    // Limit to 32 UTF-8 code points without slicing a multi-byte sequence
    size_t cp = 0, byteLen = 0;
    while (byteLen < cleaned.size() && cp < 32)
    {
        const unsigned char b = (unsigned char) cleaned[byteLen];
        size_t step = 1;
        if      ((b & 0xE0u) == 0xC0u) step = 2;
        else if ((b & 0xF0u) == 0xE0u) step = 3;
        else if ((b & 0xF8u) == 0xF0u) step = 4;
        if (byteLen + step > cleaned.size()) break;
        byteLen += step;
        ++cp;
    }
    cleaned.resize (byteLen);
    while (! cleaned.empty() && cleaned.back() == ' ')
        cleaned.pop_back();
    return cleaned;
}

inline std::string defaultProfileNameUtf8()
{
    return "\xEA\xB8\xB0\xEB\xB3\xB8";   // "기본"
}

inline std::filesystem::path profilesRoot (const std::string& sigFolder)
{
    return std::filesystem::u8path (sigFolder) / "profiles";
}

inline std::filesystem::path indexFilePath (const std::string& sigFolder)
{
    return profilesRoot (sigFolder) / "index.txt";
}

inline std::filesystem::path profileDirPath (const std::string& sigFolder, const std::string& id)
{
    return profilesRoot (sigFolder) / id;
}

inline std::string generateProfileId()
{
    static std::atomic<uint32_t> sCounter { 1u };
    const int64_t ms = xtc::ht::nowEpochMs();
    const uint32_t seq = sCounter.fetch_add (1u, std::memory_order_relaxed);
    return "p-" + std::to_string (ms) + "-" + std::to_string (seq);
}

inline bool fileExistsNonEmpty (const std::filesystem::path& p)
{
    std::error_code ec;
    return std::filesystem::is_regular_file (p, ec) && ! ec && std::filesystem::file_size (p, ec) > 0 && ! ec;
}

inline bool atomicWriteText (const std::filesystem::path& target, const std::string& text)
{
    return xtc::ht::writeBytesResilient (target, text.data(), text.size());
}

inline bool readBinaryResilient (const std::filesystem::path& path, std::vector<char>& outBytes)
{
    outBytes.clear();
   #ifdef _WIN32
    const auto pw = path.wstring();
    for (int attempt = 0; attempt < 40; ++attempt)
    {
        HANDLE h = CreateFileW (pw.c_str(), GENERIC_READ,
                                FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (h != INVALID_HANDLE_VALUE)
        {
            LARGE_INTEGER sz {};
            if (GetFileSizeEx (h, &sz) && sz.QuadPart >= 0 && sz.QuadPart < (1LL << 27))
            {
                std::vector<char> buf ((size_t) sz.QuadPart);
                size_t done = 0;
                bool rdOk = true;
                while (done < buf.size())
                {
                    const DWORD chunk = (DWORD) std::min<size_t> (buf.size() - done, 1u << 20);
                    DWORD got = 0;
                    if (! ReadFile (h, buf.data() + done, chunk, &got, nullptr) || got == 0) { rdOk = false; break; }
                    done += (size_t) got;
                }
                CloseHandle (h);
                if (rdOk) { outBytes = std::move (buf); return true; }
            }
            else
            {
                CloseHandle (h);
                return false;
            }
        }
        else
        {
            const DWORD err = GetLastError();
            if (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND)
                return false;
        }
        Sleep (attempt < 15 ? 2 : 5);
    }
    return false;
   #else
    std::ifstream in (path, std::ios::binary);
    if (! in) return false;
    outBytes.assign ((std::istreambuf_iterator<char> (in)), std::istreambuf_iterator<char>());
    return true;
   #endif
}

// Ensure parent directory DACL inheritance so audiodg.exe (LOCAL SERVICE) never loses read access
inline void takeFolderRights (const std::filesystem::path& file)
{
   #ifdef _WIN32
    const auto dw = file.wstring();
    PACL dacl = nullptr;
    PSECURITY_DESCRIPTOR sd = nullptr;
    if (GetNamedSecurityInfoW (dw.c_str(), SE_FILE_OBJECT, DACL_SECURITY_INFORMATION,
                               nullptr, nullptr, &dacl, nullptr, &sd) == ERROR_SUCCESS)
    {
        SECURITY_DESCRIPTOR_CONTROL ctrl = 0;
        DWORD rev = 0;
        if (sd != nullptr && dacl != nullptr && GetSecurityDescriptorControl (sd, &ctrl, &rev) && (ctrl & SE_DACL_PROTECTED) != 0)
        {
            std::wstring mutPath = dw;
            SetNamedSecurityInfoW (mutPath.data(), SE_FILE_OBJECT,
                                   DACL_SECURITY_INFORMATION | UNPROTECTED_DACL_SECURITY_INFORMATION,
                                   nullptr, nullptr, dacl, nullptr);
        }
        if (sd != nullptr) LocalFree (sd);
    }
   #else
    (void) file;
   #endif
}

inline bool copyFileAtomic (const std::filesystem::path& src, const std::filesystem::path& dst, bool enforceAcl = false)
{
    std::vector<char> bytes;
    if (! readBinaryResilient (src, bytes) || bytes.empty())
        return false;

    // Skip redundant write when destination already has byte-identical contents (avoids AV scan churn!)
    {
        std::vector<char> existing;
        if (readBinaryResilient (dst, existing) && existing.size() == bytes.size()
            && std::memcmp (existing.data(), bytes.data(), bytes.size()) == 0)
            return true;
    }

    if (! xtc::ht::writeBytesResilient (dst, bytes.data(), bytes.size()))
        return false;

    if (enforceAcl)
        takeFolderRights (dst);
    return true;
}

inline bool saveIndex (const std::string& sigFolder, const ProfileStoreState& st)
{
    xtc::ht::TextOut o;
    o << "version=1\n"
      << "active=" << st.activeId << "\n";
    for (const auto& p : st.list)
    {
        if (! isSafeId (p.id) || p.name.empty()) continue;
        o << "profile=" << p.id << "\t" << p.createdMs << "\t" << p.updatedMs << "\t" << p.name << "\n";
    }
    const std::string text = o.str();
    return xtc::ht::writeBytesResilient (indexFilePath (sigFolder), text.data(), text.size(), true);
}

// How the list of profiles was found. unreadable: it is there, but another program holds it or a later version has written it.
// damaged: empty, nothing but zeros after a power cut, cut off
enum class IndexFile { none, whole, unreadable, damaged };

// The list, whole or nothing. left: what can still be read of a damaged one
inline ProfileStoreState loadIndex (const std::string& sigFolder, IndexFile* howOut = nullptr, ProfileStoreState* left = nullptr)
{
    IndexFile unused {};
    IndexFile& how = howOut != nullptr ? *howOut : unused;
    ProfileStoreState st;
    std::string content;
    const auto path = indexFilePath (sigFolder);
    if (! xtc::ht::readTextFileResilient (path, content))
    {
        std::error_code ec;
        const bool there = std::filesystem::exists (path, ec) || ec;
        how = ! there ? IndexFile::none : std::filesystem::file_size (path, ec) == 0 && ! ec ? IndexFile::damaged : IndexFile::unreadable;
        return st;
    }
    std::istringstream in (content);

    std::string line;
    int version = 0;
    while (std::getline (in, line))
    {
        if (! line.empty() && line.back() == '\r') line.pop_back();
        const auto eq = line.find ('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr (0, eq);
        const std::string v = line.substr (eq + 1);
        if (k == "version")
            version = std::atoi (v.c_str());
        else if (k == "active")
        {
            if (isSafeId (v)) st.activeId = v;
        }
        else if (k == "profile")
        {
            const auto t1 = v.find ('\t');
            const auto t2 = t1 != std::string::npos ? v.find ('\t', t1 + 1) : std::string::npos;
            const auto t3 = t2 != std::string::npos ? v.find ('\t', t2 + 1) : std::string::npos;
            if (t1 == std::string::npos || t2 == std::string::npos || t3 == std::string::npos) continue;
            ProfileInfo info;
            info.id        = v.substr (0, t1);
            info.createdMs = std::strtoll (v.substr (t1 + 1, t2 - t1 - 1).c_str(), nullptr, 10);
            info.updatedMs = std::strtoll (v.substr (t2 + 1, t3 - t2 - 1).c_str(), nullptr, 10);
            info.name      = sanitizeName (v.substr (t3 + 1));
            if (isSafeId (info.id) && ! info.name.empty() && st.find (info.id) == nullptr)
                st.list.push_back (std::move (info));
        }
    }
    // Every list this app writes names one of its own profiles as the one in use
    how = version > 1 ? IndexFile::unreadable : version == 1 && st.active() != nullptr ? IndexFile::whole : IndexFile::damaged;
    if (how == IndexFile::damaged && left != nullptr) *left = st;
    return how == IndexFile::whole ? st : ProfileStoreState {};
}

inline bool saveProfileHeadTrack (const std::filesystem::path& pDir, const ProfileHeadTrack& ht)
{
    xtc::ht::TextOut o;
    o << "version=1\n"
      << "has_zero=" << (ht.hasZero ? 1 : 0) << "\n"
      << "zero_cx=" << ht.zeroCx << "\n"
      << "zero_cy=" << ht.zeroCy << "\n"
      << "zero_face_w=" << ht.zeroFaceW << "\n"
      << "zero_yaw_deg=" << ht.zeroYawDeg << "\n"
      << "camera_dist_cm=" << ht.cameraDistCm << "\n"
      << "acoustic_scale=" << ht.acousticScaleFactor << "\n"
      << "speaker_half_angle_deg=" << xtc::ht::clampSpeakerHalfAngle (ht.speakerHalfAngleDeg) << "\n"
      << "speaker_dist_cm=" << xtc::ht::clampSpeakerDistCm (ht.speakerDistCm) << "\n"
      << "speaker_dist_weight=" << xtc::ht::clampSpeakerDistWeight (ht.speakerDistWeight) << "\n"
      << "speaker_dist_lag_us=" << xtc::ht::clampSpeakerDistLagUs (ht.speakerDistLagUs) << "\n"
      << "speaker_geom_manual=" << (ht.speakerGeometryManual ? 1 : 0) << "\n"
      << "face_depth_scale=" << std::clamp (ht.faceDepthScale, 0.72f, 1.32f) << "\n"
      << "lens_tan_hfov2=" << xtc::ht::clampTanHalfHfov2 (ht.lensTanHalfHfov2) << "\n"
      << "lens_k1=" << xtc::ht::clampRadialK1 (ht.lensRadialK1) << "\n"
      << "lens_acoustic=" << (ht.lensAcousticCalibrated ? 1 : 0) << "\n";
    if (ht.roomTurn.valid)
    {
        o << "room_valid=1\n"
          << "room_w=" << ht.roomTurn.roomW << "\n"
          << "room_h=" << ht.roomTurn.roomH << "\n"
          << "room_focal=" << ht.roomTurn.focal << "\n"
          << "room_cam=" << ht.roomTurn.camera << "\n"
          << "room_origin=" << ht.roomTurn.originId << "\n";
        for (int k = 0; k < 9; ++k)
            o << "room_m" << k << "=" << ht.roomTurn.m[k] << "\n";
    }
    return atomicWriteText (pDir / "headtrack-profile.cfg", o.str());
}

inline bool loadProfileHeadTrack (const std::filesystem::path& pDir, ProfileHeadTrack& out, bool* outHealed = nullptr)
{
    if (outHealed != nullptr) *outHealed = false;
    out = ProfileHeadTrack {};
    std::string content;
    if (! xtc::ht::readTextFileResilient (pDir / "headtrack-profile.cfg", content))
        return false;
    std::istringstream in (content);
    std::string line;
    int mCount = 0;
    bool sawGeomManual = false, sawDistWeight = false;
    float rawLensT = xtc::ht::kDefaultTanHalfHfov2, rawLensK1 = 0.0f;
    while (std::getline (in, line))
    {
        if (! line.empty() && line.back() == '\r') line.pop_back();
        const auto eq = line.find ('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr (0, eq);
        const std::string v = line.substr (eq + 1);
        if      (k == "has_zero")       out.hasZero             = (v == "1");
        else if (k == "zero_cx")        out.zeroCx              = std::clamp ((float) xtc::ht::numberIn (v), 0.05f, 0.95f);
        else if (k == "zero_cy")        out.zeroCy              = std::clamp ((float) xtc::ht::numberIn (v), 0.05f, 0.95f);
        else if (k == "zero_face_w")    out.zeroFaceW           = std::clamp ((float) xtc::ht::numberIn (v), 0.02f, 0.85f);
        else if (k == "zero_yaw_deg")   out.zeroYawDeg          = std::clamp ((float) xtc::ht::numberIn (v), -45.0f, 45.0f);
        else if (k == "camera_dist_cm")         out.cameraDistCm        = xtc::ht::asDistanceCm ((float) xtc::ht::numberIn (v));
        else if (k == "acoustic_scale")         out.acousticScaleFactor = std::clamp ((float) xtc::ht::numberIn (v), 0.35f, 2.8f);
        else if (k == "speaker_half_angle_deg") out.speakerHalfAngleDeg   = xtc::ht::clampSpeakerHalfAngle ((float) xtc::ht::numberIn (v));
        else if (k == "speaker_dist_cm")        out.speakerDistCm         = xtc::ht::clampSpeakerDistCm ((float) xtc::ht::numberIn (v));
        else if (k == "speaker_dist_weight")    { out.speakerDistWeight = xtc::ht::storedNumber (v, 1.0e4f); sawDistWeight = true; }
        else if (k == "speaker_dist_lag_us")    out.speakerDistLagUs      = xtc::ht::storedNumber (v, 950.0f);
        else if (k == "speaker_geom_manual")    { out.speakerGeometryManual = (v == "1" || v == "true"); sawGeomManual = true; }
        else if (k == "face_depth_scale")        out.faceDepthScale        = std::clamp ((float) xtc::ht::numberIn (v), 0.72f, 1.32f);
        else if (k == "lens_tan_hfov2")          rawLensT                  = xtc::ht::clampTanHalfHfov2 ((float) xtc::ht::numberIn (v));
        else if (k == "lens_k1")                 rawLensK1                 = xtc::ht::clampRadialK1 ((float) xtc::ht::numberIn (v));
        else if (k == "lens_acoustic")           out.lensAcousticCalibrated = (v == "1" || v == "true");
        else if (k == "room_valid")     out.roomTurn.valid      = (v == "1");
        else if (k == "room_w")         out.roomTurn.roomW      = std::atoi (v.c_str());
        else if (k == "room_h")         out.roomTurn.roomH      = std::atoi (v.c_str());
        else if (k == "room_focal")     out.roomTurn.focal      = (float) xtc::ht::numberIn (v);
        else if (k == "room_cam")       out.roomTurn.camera     = v;
        else if (k == "room_origin")    out.roomTurn.originId   = std::strtoull (v.c_str(), nullptr, 10);
        else if (k.size() == 7 && k.compare (0, 6, "room_m") == 0 && k[6] >= '0' && k[6] <= '8')
        {
            out.roomTurn.m[k[6] - '0'] = (float) xtc::ht::numberIn (v);
            ++mCount;
        }
    }
    if (! sawGeomManual && (std::abs (out.speakerHalfAngleDeg - xtc::ht::kDefaultSpeakerHalfAngleDeg) > 0.15f
                            || std::abs (out.speakerDistCm - xtc::ht::kDefaultSpeakerDistCm) > 1.0f))
        out.speakerGeometryManual = true;
    if (! sawDistWeight)
        out.speakerDistWeight = xtc::ht::usualDistWeight (out.speakerDistCm);
    if (out.lensAcousticCalibrated)
    {
        out.lensTanHalfHfov2 = rawLensT;
        out.lensRadialK1     = rawLensK1;
    }
    else
    {
        const float healedDist = out.hasZero ? xtc::ht::distanceByFaceCm (out.zeroFaceW, xtc::ht::kDefaultTanHalfHfov2) : out.cameraDistCm;
        const bool wasDrifted  = std::abs (rawLensT - xtc::ht::kDefaultTanHalfHfov2) > 1.0e-4f
                              || std::abs (rawLensK1) > 1.0e-5f
                              || (out.hasZero && std::abs (out.cameraDistCm - healedDist) > 1.0f);
        out.lensTanHalfHfov2 = xtc::ht::kDefaultTanHalfHfov2;
        out.lensRadialK1     = 0.0f;
        if (out.hasZero)
            out.cameraDistCm = healedDist;
        if (wasDrifted && outHealed != nullptr)
            *outHealed = true;
    }
    // 39-1: Auto-heal legacy 0.72 hard-clamp floor slam in profile snapshots
    if (out.faceDepthScale <= 0.725f)
    {
        out.faceDepthScale = 1.0f;
        if (outHealed != nullptr) *outHealed = true;
    }
    // 40-1: Auto-heal feedback-spiral-collapsed (acousticScale < 0.74 && rawLensT < 1.26) profile snapshots, but not what a
    // measurement has solved together with the loudspeakers' half-angle (as in xtc::ht::loadPersistedConfig)
    if (out.acousticScaleFactor > 0.1f && rawLensT < 1.26f
        && out.acousticScaleFactor < (out.lensAcousticCalibrated ? 0.65f : 0.74f))
    {
        out.lensTanHalfHfov2       = xtc::ht::kDefaultTanHalfHfov2;
        out.lensRadialK1           = 0.0f;
        out.lensAcousticCalibrated = false;
        out.acousticScaleFactor    = 0.85f;
        if (out.hasZero && out.zeroFaceW > 0.02f)
            out.cameraDistCm = xtc::ht::distanceByFaceCm (out.zeroFaceW, out.lensTanHalfHfov2);
        if (outHealed != nullptr) *outHealed = true;
    }
    // 43-1: Auto-heal recliner-bloat-diverged / positive-pincushion lens profile snapshots
    const bool reclinerLensDiverged = rawLensK1 > 0.005f
                                   || (out.faceDepthScale <= 0.805f && rawLensT > 1.85f && rawLensK1 >= 0.0f);
    if (reclinerLensDiverged)
    {
        out.lensTanHalfHfov2       = xtc::ht::kDefaultTanHalfHfov2;
        out.lensRadialK1           = 0.0f;
        out.lensAcousticCalibrated = false;
        if (out.faceDepthScale <= 0.805f)
            out.faceDepthScale = 1.0f;
        if (out.hasZero && out.zeroFaceW > 0.02f)
            out.cameraDistCm = xtc::ht::distanceByFaceCm (out.zeroFaceW, out.lensTanHalfHfov2);
        if (outHealed != nullptr) *outHealed = true;
    }
    if (! out.roomTurn.valid || mCount != 9 || out.roomTurn.roomW < 80 || out.roomTurn.roomH < 60
        || ! (out.roomTurn.focal > 0.3f && out.roomTurn.focal < 1.5f))
        out.roomTurn = RoomTurnSnapshot {};
    return true;
}

// One-pass self-heal for all stored profile headtrack-profile.cfg files on disk (prevents 39-1/40-1 re-infection on switch).
inline void healStoredProfiles (const std::string& sigFolder)
{
    ProfileProcessLock procLock (sigFolder);
    if (! procLock.ok()) return;
    const auto st = loadIndex (sigFolder);
    for (const auto& info : st.list)
    {
        const auto pDir = profileDirPath (sigFolder, info.id);
        ProfileHeadTrack ht;
        bool healed = false;
        if (loadProfileHeadTrack (pDir, ht, &healed) && healed)
            saveProfileHeadTrack (pDir, ht);
    }
}

inline std::string makeUniqueName (const ProfileStoreState& st, const std::string& desired, const std::string& ignoreId = {})
{
    std::string base = sanitizeName (desired);
    if (base.empty()) base = defaultProfileNameUtf8();
    auto taken = [&] (const std::string& cand)
    {
        for (const auto& p : st.list)
            if (p.id != ignoreId && p.name == cand)
                return true;
        return false;
    };
    if (! taken (base)) return base;
    for (int n = 2; n < 1000; ++n)
    {
        const std::string cand = base + " " + std::to_string (n);
        if (! taken (cand)) return cand;
    }
    return base + " " + std::to_string ((unsigned) (xtc::ht::nowEpochMs() % 100000));
}

// Captures the live active ear measurement and per-listener head-tracking zero into profiles/<id>/.
// Never modifies the active files on disk or the shared room map.
inline bool snapshotActiveIntoProfile (const std::string& sigFolder, const std::string& myEarsPathUtf8, const std::string& id)
{
    if (! isSafeId (id)) return false;
    const auto earsSrc = std::filesystem::u8path (myEarsPathUtf8);
    if (! fileExistsNonEmpty (earsSrc)) return false;

    const auto pDir = profileDirPath (sigFolder, id);
    std::error_code ec;
    std::filesystem::create_directories (pDir, ec);
    if (ec) return false;

    if (! copyFileAtomic (earsSrc, pDir / "ears.xtch", false))
        return false;

    bool allKept = true;
    auto syncOptional = [&] (const std::filesystem::path& src, const std::filesystem::path& dst)
    {
        std::error_code e2;
        if (fileExistsNonEmpty (src))
            allKept = copyFileAtomic (src, dst, false) && allKept;
        else
        {
            std::filesystem::remove (dst, e2);
            allKept = allKept && ! e2;
        }
    };
    syncOptional (std::filesystem::u8path (xtc::ht::refTemplateFilePathUtf8 (sigFolder)),  pDir / "reftpl.bin");
    syncOptional (std::filesystem::u8path (xtc::ht::seatTemplateFilePathUtf8 (sigFolder)), pDir / "seat-reftpl.bin");
    syncOptional (std::filesystem::u8path (xtc::ht::seatZeroFilePathUtf8 (sigFolder)),     pDir / "seat-zero.txt");
    syncOptional (std::filesystem::u8path (myEarsPathUtf8).parent_path() / "room-history.bin", pDir / "room-history.bin");

    const auto pcfg = xtc::ht::loadPersistedConfig (sigFolder);
    ProfileHeadTrack ht;
    ht.hasZero             = pcfg.hasZero;
    ht.zeroCx              = pcfg.zeroCx;
    ht.zeroCy              = pcfg.zeroCy;
    ht.zeroFaceW           = pcfg.zeroFaceW;
    ht.zeroYawDeg          = pcfg.zeroYawDeg;
    ht.cameraDistCm        = pcfg.cameraDistCm;
    ht.acousticScaleFactor = pcfg.acousticScaleFactor;
    ht.speakerHalfAngleDeg   = pcfg.speakerHalfAngleDeg;
    ht.speakerDistCm         = pcfg.speakerDistCm;
    ht.speakerDistWeight     = pcfg.speakerDistWeight;
    ht.speakerDistLagUs      = pcfg.speakerDistLagUs;
    ht.speakerGeometryManual  = pcfg.speakerGeometryManual;
    ht.faceDepthScale         = pcfg.faceDepthScale;
    ht.lensTanHalfHfov2       = pcfg.lensTanHalfHfov2;
    ht.lensRadialK1           = pcfg.lensRadialK1;
    ht.lensAcousticCalibrated = pcfg.lensAcousticCalibrated;
    readRoomTurnSnapshot (sigFolder, ht.roomTurn);
    return saveProfileHeadTrack (pDir, ht) && allKept;
}

// The list is gone or damaged, but each listener's files still lie in a folder of their own: the list made anew from these, with
// the names that are left of it. Nobody's files are touched. activeId stays empty when it is not certain whose measurement is in use.
// false: not everything could be read just now
inline bool listFromFolders (const std::string& sigFolder, const std::string& myEarsPathUtf8, const ProfileStoreState& left, ProfileStoreState& st)
{
    st = {};
    const auto root = profilesRoot (sigFolder);
    std::error_code ec;
    if (! std::filesystem::exists (root, ec)) return ! ec;
    std::vector<std::string> ids;
    for (std::filesystem::directory_iterator it (root, ec), end; ! ec && it != end; it.increment (ec))
        if (const auto id = it->path().filename().u8string(); isSafeId (id) && fileExistsNonEmpty (it->path() / "ears.xtch"))
            ids.push_back (id);
    if (ec) return false;

    for (const auto& p : left.list)
        if (std::find (ids.begin(), ids.end(), p.id) != ids.end()) st.list.push_back (p);
    const int64_t now = xtc::ht::nowEpochMs();
    for (const auto& id : ids)
        if (st.find (id) == nullptr)
            st.list.push_back ({ id, makeUniqueName (st, defaultProfileNameUtf8()), now, now });
    if (st.find (left.activeId) != nullptr)
    {
        st.activeId = left.activeId;
        return true;
    }

    // Whose measurement is in use? A profile and its copy may hold the same one: then nobody can tell
    std::vector<char> inUse, own;
    const auto live = std::filesystem::u8path (myEarsPathUtf8);
    if (! fileExistsNonEmpty (live)) return true;
    if (! readBinaryResilient (live, inUse)) return false;
    int same = 0;
    for (const auto& p : st.list)
    {
        if (! readBinaryResilient (profileDirPath (sigFolder, p.id) / "ears.xtch", own)) return false;
        if (own == inUse && ++same == 1) st.activeId = p.id;
    }
    if (same != 1) st.activeId.clear();
    return true;
}

// The list of profiles. The very first time the measurement in use becomes the profile "기본". A list that is there but cannot be
// read just now stays as it is, and so does every profile: nothing is made in its place. Empty: no profile yet, or not to be told now.
inline ProfileStoreState ensureInitialized (const std::string& sigFolder, const std::string& myEarsPathUtf8)
{
    ProfileProcessLock procLock (sigFolder);
    auto how = IndexFile::none;
    ProfileStoreState left, st = loadIndex (sigFolder, &how, &left);
    if (how == IndexFile::whole || how == IndexFile::unreadable || ! procLock.ok())
        return st;
    if (! listFromFolders (sigFolder, myEarsPathUtf8, left, st))
        return {};
    if (! st.activeId.empty())
    {
        saveIndex (sigFolder, st);
        return st;
    }
    if (! fileExistsNonEmpty (std::filesystem::u8path (myEarsPathUtf8)))
        return st;                                  // nobody's measurement is in use: to choose from, not stored yet

    // The first profile, or one more for a measurement in use that belongs to none of those found
    const int64_t now = xtc::ht::nowEpochMs();
    const std::string id = st.list.empty() ? std::string ("default") : generateProfileId();
    const auto dir = profileDirPath (sigFolder, id);
    std::error_code ec;
    const bool madeHere = ! std::filesystem::exists (dir, ec) && ! ec;
    st.list.push_back ({ id, makeUniqueName (st, defaultProfileNameUtf8()), now, now });
    st.activeId = id;
    if (snapshotActiveIntoProfile (sigFolder, myEarsPathUtf8, id) && saveIndex (sigFolder, st))
        return st;
    if (madeHere) std::filesystem::remove_all (dir, ec);        // the copies made just now; no list refers to them
    return {};
}

// Saves any updated active ear file or head-tracking zero adjustments back into the currently active profile.
inline bool syncActiveProfile (const std::string& sigFolder, const std::string& myEarsPathUtf8)
{
    ProfileProcessLock procLock (sigFolder);
    if (! procLock.ok()) return false;
    auto st = ensureInitialized (sigFolder, myEarsPathUtf8);
    if (st.activeId.empty() || st.active() == nullptr) return false;
    if (! snapshotActiveIntoProfile (sigFolder, myEarsPathUtf8, st.activeId)) return false;
    const int64_t now = xtc::ht::nowEpochMs();
    for (auto& p : st.list)
        if (p.id == st.activeId) { p.updatedMs = now; break; }
    return saveIndex (sigFolder, st);
}

// Creates a new profile from the currently active measurement/zero and makes it active.
// Synchronizes the previously active profile first so zero changes are never lost.
inline bool createProfileFromActive (const std::string& sigFolder, const std::string& myEarsPathUtf8,
                                     const std::string& desiredName, std::string& outNewId,
                                     bool syncPreviousFirst = true)
{
    ProfileProcessLock procLock (sigFolder);
    if (! procLock.ok()) return false;
    auto st = ensureInitialized (sigFolder, myEarsPathUtf8);
    if (st.list.empty()) return false;              // the list cannot be read just now: a new one would leave the other profiles out
    if (syncPreviousFirst && ! st.activeId.empty()
        && ! snapshotActiveIntoProfile (sigFolder, myEarsPathUtf8, st.activeId))
        return false;

    ProfileInfo info;
    info.id        = generateProfileId();
    info.name      = makeUniqueName (st, desiredName);
    info.createdMs = xtc::ht::nowEpochMs();
    info.updatedMs = info.createdMs;
    st.list.push_back (info);
    st.activeId = info.id;
    if (! snapshotActiveIntoProfile (sigFolder, myEarsPathUtf8, info.id) || ! saveIndex (sigFolder, st))
    {
        std::error_code ec;
        std::filesystem::remove_all (profileDirPath (sigFolder, info.id), ec);      // the copies made just now; no profile refers to them
        return false;
    }
    outNewId = info.id;
    return true;
}

// The listener's own files as the app reads them, kept until a switch has come to its end: if it does not, they are put
// back as they were, so that the list of profiles and what is in use never tell two different things.
struct LiveFiles
{
    struct One { std::filesystem::path path; bool folderRights = false, was = false; std::vector<char> bytes; };
    std::vector<One> files;

    // false: one is there and could not be read
    bool read (const std::string& sigFolder, const std::string& myEarsPathUtf8)
    {
        const auto ears = std::filesystem::u8path (myEarsPathUtf8);
        files.clear();
        files.push_back ({ ears, true });
        files.push_back ({ ears.parent_path() / "room-history.bin", true });
        for (const auto& s : { xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolder), xtc::ht::refTemplateFilePathUtf8 (sigFolder),
                               xtc::ht::seatTemplateFilePathUtf8 (sigFolder), xtc::ht::seatZeroFilePathUtf8 (sigFolder) })
            files.push_back ({ std::filesystem::u8path (s), false });
        for (auto& f : files)
        {
            f.was = fileExistsNonEmpty (f.path);
            if (f.was && (! readBinaryResilient (f.path, f.bytes) || f.bytes.empty()))
                return false;
        }
        return true;
    }

    void putBack() const
    {
        for (const auto& f : files)
        {
            std::vector<char> now;
            const bool there = readBinaryResilient (f.path, now) && ! now.empty();
            if (f.was ? there && now == f.bytes : ! there)
                continue;                                   // untouched: not written, so that nobody has to read it anew
            if (! f.was)
            {
                std::error_code ec;
                std::filesystem::remove (f.path, ec);       // came with the switch
            }
            else if (xtc::ht::writeBytesResilient (f.path, f.bytes.data(), f.bytes.size()) && f.folderRights)
                takeFolderRights (f.path);
        }
    }
};

// Switches the live active ear measurement & per-listener zero files to `targetId`.
// Snapshots the previously active profile first, verifies target ears exist, and replaces the active .xtch
// atomically with parent ACL inheritance so audiodg.exe (LOCAL SERVICE) never loses read access.
// Does NOT touch LucidField-room.bin or global camera/mirror/enabled preferences.
// keepCurrent = false: what is in use now is not that of the active profile (saving a new listener failed half-way) and is not
// stored in it; the active profile can then be brought back itself.
inline bool activateProfile (const std::string& sigFolder, const std::string& myEarsPathUtf8,
                             const std::string& targetId, ProfileHeadTrack& outHt, bool& outHasRefTpl, bool keepCurrent = true)
{
    ProfileProcessLock procLock (sigFolder);
    outHt = ProfileHeadTrack {};
    outHasRefTpl = false;
    if (! procLock.ok() || ! isSafeId (targetId)) return false;

    auto st = ensureInitialized (sigFolder, myEarsPathUtf8);
    if (st.find (targetId) == nullptr) return false;

    const auto targetDir  = profileDirPath (sigFolder, targetId);
    const auto targetEars = targetDir / "ears.xtch";
    if (! fileExistsNonEmpty (targetEars))
        return false;

    // The current listener's latest zero and measurement are kept first. If that does not work, nothing is changed.
    if (keepCurrent && ! st.activeId.empty() && fileExistsNonEmpty (std::filesystem::u8path (myEarsPathUtf8))
        && ! snapshotActiveIntoProfile (sigFolder, myEarsPathUtf8, st.activeId))
        return false;

    if (keepCurrent && st.activeId == targetId)
    {
        bool htHealed = false;
        loadProfileHeadTrack (targetDir, outHt, &htHealed);
        if (htHealed) saveProfileHeadTrack (targetDir, outHt);
        outHasRefTpl = fileExistsNonEmpty (targetDir / "reftpl.bin");
        return true;
    }

    // 1. What is in use now, to be put back when one of the steps below does not work
    LiveFiles before;
    if (! before.read (sigFolder, myEarsPathUtf8))
        return false;
    auto undone = [&]
    {
        before.putBack();
        outHt = ProfileHeadTrack {};
        outHasRefTpl = false;
        return false;
    };

    // 2. Atomically replace live ClearXTC-my-ears.xtch (preserving parent ACL inheritance!)
    if (! copyFileAtomic (targetEars, std::filesystem::u8path (myEarsPathUtf8), true))
        return undone();

    // 3. Swap per-listener seat zero, face templates & room-history archive (remove stale files from previous listener if target lacks them)
    bool allThere = true;
    auto restoreOptional = [&] (const std::filesystem::path& src, const std::filesystem::path& dst, bool inheritAcl = false) -> bool
    {
        std::error_code ec;
        if (fileExistsNonEmpty (src))
        {
            const bool copied = copyFileAtomic (src, dst, inheritAcl);
            allThere = allThere && copied;
            return copied;
        }
        std::filesystem::remove (dst, ec);
        allThere = allThere && ! ec;
        return false;
    };
    std::error_code ec;
    std::filesystem::remove (std::filesystem::u8path (xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolder)), ec);
    outHasRefTpl = restoreOptional (targetDir / "reftpl.bin", std::filesystem::u8path (xtc::ht::refTemplateFilePathUtf8 (sigFolder)));
    restoreOptional (targetDir / "seat-reftpl.bin", std::filesystem::u8path (xtc::ht::seatTemplateFilePathUtf8 (sigFolder)));
    restoreOptional (targetDir / "seat-zero.txt",   std::filesystem::u8path (xtc::ht::seatZeroFilePathUtf8 (sigFolder)));
    restoreOptional (targetDir / "room-history.bin", std::filesystem::u8path (myEarsPathUtf8).parent_path() / "room-history.bin", true);
    if (! allThere)
        return undone();

    bool htHealed = false;
    loadProfileHeadTrack (targetDir, outHt, &htHealed);
    if (htHealed)
        saveProfileHeadTrack (targetDir, outHt);

    // Reproject the loaded profile's zero and measured-seat coordinates into the webcam's current room orientation
    // so nudging/rotating the webcam while another profile was active never leaves a 10+ cm stale zero offset!
    RoomTurnSnapshot liveTurn;
    if (outHt.hasZero && outHt.roomTurn.valid && readRoomTurnSnapshot (sigFolder, liveTurn))
    {
        // 43-7: Only reproject between turns belonging to the exact same room-map origin generation (legacy v1/v2 both 0 remain compatible)
        const bool sameOrigin = (outHt.roomTurn.originId == liveTurn.originId);
        bool sameTurn = (outHt.roomTurn.camera == liveTurn.camera
                         && outHt.roomTurn.roomW == liveTurn.roomW
                         && outHt.roomTurn.roomH == liveTurn.roomH
                         && std::abs (outHt.roomTurn.focal - liveTurn.focal) < 1.0e-5f);
        for (int k = 0; sameTurn && k < 9; ++k)
            if (std::abs (outHt.roomTurn.m[k] - liveTurn.m[k]) > 1.0e-5f) sameTurn = false;
        if (sameOrigin && ! sameTurn)
        {
            // Keep cameraDistCm and seat.camDistCm consistent with applyProfileHeadTrackToConfig:
            // when the target profile has no lens calibration of its own, honor the active webcam's calibrated lens.
            float lensT  = outHt.lensAcousticCalibrated ? outHt.lensTanHalfHfov2 : xtc::ht::kDefaultTanHalfHfov2;
            float lensK1 = outHt.lensAcousticCalibrated ? outHt.lensRadialK1 : 0.0f;
            if (! outHt.lensAcousticCalibrated)
            {
                const auto activeCfg = xtc::ht::loadPersistedConfig (sigFolder);
                if (activeCfg.lensAcousticCalibrated)
                {
                    lensT  = activeCfg.lensTanHalfHfov2;
                    lensK1 = activeCfg.lensRadialK1;
                }
            }
            const float liveAsp = (liveTurn.roomW > 0 && liveTurn.roomH > 0)
                                ? std::clamp ((float) liveTurn.roomH / (float) liveTurn.roomW, 0.35f, 1.5f)
                                : (9.0f / 16.0f);
            reprojectSpotBetweenTurns (outHt.roomTurn, liveTurn, outHt.zeroCx, outHt.zeroCy, outHt.zeroFaceW);
            outHt.cameraDistCm = xtc::ht::calibratedDistanceCm (outHt.zeroCx, outHt.zeroCy, outHt.zeroFaceW, lensT, lensK1, liveAsp);
            auto seat = xtc::ht::loadSeatZero (sigFolder);
            if (seat.valid)
            {
                reprojectSpotBetweenTurns (outHt.roomTurn, liveTurn, seat.cx, seat.cy, seat.faceW);
                seat.camDistCm = xtc::ht::calibratedDistanceCm (seat.cx, seat.cy, seat.faceW, lensT, lensK1, liveAsp);
                xtc::ht::saveSeatZero (seat, sigFolder);
                copyFileAtomic (std::filesystem::u8path (xtc::ht::seatZeroFilePathUtf8 (sigFolder)), targetDir / "seat-zero.txt", false);
            }
            outHt.roomTurn = liveTurn;
            saveProfileHeadTrack (targetDir, outHt);
        }
    }

    if (st.activeId == targetId)
        return true;
    st.activeId = targetId;
    return saveIndex (sigFolder, st) || undone();
}

inline bool renameProfile (const std::string& sigFolder, const std::string& id, const std::string& desiredName)
{
    ProfileProcessLock procLock (sigFolder);
    if (! procLock.ok() || ! isSafeId (id)) return false;
    auto st = loadIndex (sigFolder);
    const std::string clean = sanitizeName (desiredName);
    if (clean.empty()) return false;
    bool found = false;
    const std::string unique = makeUniqueName (st, clean, id);
    for (auto& p : st.list)
    {
        if (p.id == id)
        {
            p.name = unique;
            p.updatedMs = xtc::ht::nowEpochMs();
            found = true;
            break;
        }
    }
    return found && saveIndex (sigFolder, st);
}

// Deletes an inactive profile (caller must switch to another profile first if deleting the active one).
// Always refuses to delete the last remaining profile.
inline bool deleteInactiveProfile (const std::string& sigFolder, const std::string& id)
{
    ProfileProcessLock procLock (sigFolder);
    if (! procLock.ok() || ! isSafeId (id)) return false;
    auto st = loadIndex (sigFolder);
    if (st.list.size() <= 1 || st.activeId == id) return false;
    const auto it = std::find_if (st.list.begin(), st.list.end(), [&] (const ProfileInfo& p) { return p.id == id; });
    if (it == st.list.end()) return false;

    st.list.erase (it);
    if (! saveIndex (sigFolder, st)) return false;
    std::error_code ec;
    std::filesystem::remove_all (profileDirPath (sigFolder, id), ec);
    return true;
}

// Removes active per-listener zero templates/seat-zero on disk (used when saving a fresh profile measured without webcam zero).
inline void clearActivePerListenerTemplates (const std::string& sigFolder)
{
    std::error_code ec;
    std::filesystem::remove (std::filesystem::u8path (xtc::ht::pendingRefTemplateFilePathUtf8 (sigFolder)), ec);
    std::filesystem::remove (std::filesystem::u8path (xtc::ht::refTemplateFilePathUtf8 (sigFolder)), ec);
    std::filesystem::remove (std::filesystem::u8path (xtc::ht::seatTemplateFilePathUtf8 (sigFolder)), ec);
    std::filesystem::remove (std::filesystem::u8path (xtc::ht::seatZeroFilePathUtf8 (sigFolder)), ec);
}
} // namespace xtc::profiles
