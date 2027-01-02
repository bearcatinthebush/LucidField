// The zero as a place in the room instead of a place in the picture.
//
// When a zero has been taken, the room behind the listener is noted (RoomAnchor.h). Every two seconds the present picture is
// held against it. If the webcam has been turned or tipped in the meantime, the zero and the remembered seat are moved in the
// picture by as much, in the files where the panel and the engine look for them. A zero then lasts as long as the webcam stays
// where it stands; how it is pointed no longer matters. Numbers for a head two metres away (2026-12-24, a real room):
// 0.01 cm of wobble while nothing moves, 0.03 cm of error after turns of up to 6 degrees (the picture turned in memory).
// Carried a hand's breadth to the side, a webcam sees near things shifted against far ones. That is noticed too, and the zero
// is then said not to fit.
#pragma once
#include "HeadTrackBridge.h"
#include "RoomAnchor.h"
#include <future>
#include <memory>

namespace xtc
{
namespace room
{
struct Spot { float cx = 0.5f, cy = 0.5f, w = 0.18f; };                 // a face in the picture: its middle and width (0..1)
struct Sitter { bool seen = false; float cx = 0.5f, cy = 0.5f, w = 0.0f, h = 0.0f; };

class RoomKeeper
{
public:
    bool here = false;                                      // the self test does without a second thread
    int  hour = -1;                                         // and without a clock: the hour of the day, 0..23

    void open (const std::string& signalFolder)
    {
        folder = signalFolder;
        if (! load()) forget();
    }

    // The first pictures of a camera are too dark or too bright until it has found its exposure
    void cameraOpened (int64_t nowUs) noexcept
    {
        count  = 0;
        doubt  = false;
        nextUs = std::max (nextUs, nowUs + 2000000);
    }

    // Eight pictures within half a second, every two seconds
    bool wantsPicture (int64_t nowUs) const noexcept { return (zeroReady || (holdZero && valid)) && nowUs >= nextUs && ! job.valid(); }

    // The picture in w x h points (0..255)
    void add (const std::vector<float>& points, int w, int h, const Sitter& who, int64_t nowUs)
    {
        if (count == 0 || w != sumW || h != sumH) { sum.assign (points.size(), 0.0f); count = 0; sumW = w; sumH = h; }
        for (size_t i = 0; i < sum.size(); ++i) sum[i] += points[i];
        nextUs = nowUs + 50000;
        if (++count < kPictures) return;
        count  = 0;
        nextUs = nowUs + (doubt ? 300000 : 2000000);
        if (valid && (w != roomW || h != roomH || camera != roomCamera))
            forget();                                       // another camera or format: the zero in the picture is all there is
        if (! valid && ! who.seen) return;                  // without the listener's place he would be noted as part of the room
        for (float& v : sum) v *= 1.0f / (float) kPictures;
        // The listener moves, and so does his chair. Where no face is seen he may sit at the zero and look away
        if (who.seen || seenUs == 0) seenUs = nowUs;
        const Sitter at = who.seen ? who : Sitter { false, shown.cx, shown.cy, shown.w, 1.25f * shown.w * (float) w / (float) h };
        const std::vector<Hide> hide { { at.cx - 1.7f * at.w, at.cy - 1.3f * at.h, at.cx + 1.7f * at.w, 1.0f },        // head and chest
                                       { at.cx - 3.2f * at.w, at.cy + 0.6f * at.h, at.cx + 3.2f * at.w, 1.0f } };      // shoulders and arms
        const bool learn = valid && ! holdZero && nowUs >= learnUs && (who.seen || nowUs - seenUs > 60000000);
        auto work = [this, hide, learn, hour = hourNow(), note = ! valid, known = valid ? marks : first, minuteAgo = this->minuteAgo, turn = this->turn, focal = this->focal]
        {
            Done d;
            d.note = note;
            d.learn = learn;
            const HANDLE me = GetCurrentThread();
            const int before = GetThreadPriority (me);
            SetThreadPriority (me, THREAD_PRIORITY_BELOW_NORMAL);
            d.hasVisFp = computeVisualFingerprint (sum.data(), sumW, sumH, hide, d.visFp);
            finder.find (sum.data(), sumW, sumH, note && known == nullptr ? 300 : 420, hide, d.marks);
            if (note && known != nullptr)   d.lasting = RoomComparer::lasting (*known, d.marks, 220);
            else if (known != nullptr)      d.found = comparer.compare (*known, d.marks, turn, focal);
            if (learn && d.found.ok && minuteAgo != nullptr)
                d.lasting = RoomComparer::learned (*known, RoomComparer::lasting (*minuteAgo, d.marks, 420), d.found.turn, d.found.focal, kKept, hour, d.fresh);
            SetThreadPriority (me, before);
            return d;
        };
        job = std::async (here ? std::launch::deferred : std::launch::async, std::move (work));
    }

    // Once per picture. zeroSettled: no zero is being taken. keepWatch: keep verifying the room (sureUs) while a measurement holds a pending zero.
    // true: zero has been moved with the room, the caller saves it
    bool step (xtc::ht::PersistedConfig& zero, const std::string& cameraName, bool zeroSettled, int64_t nowUs, bool keepWatch = false)
    {
        camera    = cameraName;
        zeroReady = zeroSettled && zero.hasZero;
        holdZero  = ! zeroReady && keepWatch && valid;
        const bool wasOpened = opened;
        if (wasOpened && zeroReady && same (spotOf (zero), shown))
            writeDown (zero);                               // read from the file, and nobody has taken another zero since
        if (zeroReady)
            opened = false;                                 // not before there was a zero to look at: the file is still news until then
        if (zeroReady && ! same (spotOf (zero), shown))
        {
            if (valid && ((sureUs != 0 && nowUs - sureUs < 5000000 && missed == 0 && ! doubt) || wasOpened))
            {
                // 43-7: On offline profile switch (wasOpened) or verified room, preserve the existing room map & originId
                adoptLoadedZero (zero);
            }
            else
            {
                shown = spotOf (zero);
                forget();
                nextUs = nowUs;
            }
        }
        if (! job.valid() || (! here && job.wait_for (std::chrono::seconds (0)) != std::future_status::ready))
            return false;
        const Done d = job.get();
        if (d.hasVisFp)
        {
            lastVisFp    = d.visFp;
            hasLastVisFp = true;
        }
        if ((! zeroReady && ! holdZero) || d.note == valid) // the zero changed while the picture was looked at
            return false;
        if (d.note) { noted (d, zero, nowUs); return false; }
        if (holdZero)
        {
            // Keep room confidence fresh during a multi-minute ear measurement without mutating temporary pcfg
            ++looks;
            last = d.found;
            if (! d.found.ok)
            {
                doubt = false;
                if (++missed == 5) say ("not recognised", d.found.agree, d.found.visible, 0.0f);
                if (d.found.moved && ++elsewhere == 4) say ("carried away", d.found.agree, d.found.visible, 0.0f);
            }
            else
            {
                if (elsewhere >= 4) say ("back at its place", d.found.agree, d.found.visible, 0.0f);
                elsewhere = 0;
                if (missed >= 5) say ("recognised again", d.found.agree, d.found.visible, 0.0f);
                missed = 0;
                share  = (float) d.found.agree / (float) std::max (1, d.found.visible);
                if (shift (d.found.turn, d.found.focal, turn, focal) < kMoves)
                {
                    doubt  = false;
                    sureUs = nowUs;
                }
                else
                {
                    doubt = true;   // webcam turned during measurement -> re-verify before preserving old room
                }
            }
            return false;
        }
        const bool moves = compared (d.found, zero, nowUs);
        if (d.learn) learn (d, moves, nowUs);
        return moves;
    }

    // The width of the zero is counted in another way now (countByTheBox); its place is the same
    void recounted (float before, float now)
    {
        if (! valid || std::abs (shown.w - before) > 3.0e-6f) return;
        place.w *= now / before;
        shown.w  = now;
        save();
    }

    // Adopts an already-reprojected zero loaded from another listener profile (or EarAim) without forgetting the shared room map
    // even in the dark or after spending >5 s in a zero-less profile.
    void adoptLoadedZero (const xtc::ht::PersistedConfig& zero)
    {
        if (! valid || ! zero.hasZero || carried()) return;
        shown = spotOf (zero);
        place = toRoom (shown);
        hasSeat = false;
        readSeat();
        writeDown (zero);
        save();
    }

    // The webcam has been carried to another place: no turn explains what it sees, and the zero fits nothing until there is a new one
    bool carried() const noexcept { return valid && elsewhere >= 4; }

    // The room has been seen where it was, not long ago, and nothing has spoken against it since: the zero fits, wherever the
    // listener sits. In the dark the room cannot be seen; a webcam is hardly ever carried about then
    bool stands (int64_t nowUs) const noexcept { return valid && sureUs != 0 && elsewhere == 0 && nowUs - sureUs < 1800000000; }
    // A room is known, but not looked at yet since the start
    bool asks() const noexcept { return valid && sureUs == 0 && elsewhere == 0 && missed < 3; }

    bool turned() const noexcept { return valid && ! still; }
    bool knows()  const noexcept { return valid; }
    bool hasCalibratedFocal() const noexcept { return false; }   // 37-1: RoomKeeper never overwrites acoustic lensTanHalfHfov2
    float calibratedTanHalfHfov2() const noexcept { return xtc::ht::clampTanHalfHfov2 (1.0f / focal); }
    void setInitialTanHalfHfov2 (float t) noexcept
    {
        initialFocal = 1.0f / xtc::ht::clampTanHalfHfov2 (t);
        if (! valid || (std::abs (turn.pan()) + std::abs (turn.tilt()) < 0.14f))
            focal = initialFocal;
    }

    // The face as the webcam would see it had it not been turned since the room was noted, and the zero seen like that
    Spot toRoom (const Spot& s) const noexcept { return through (turn.back(), s); }
    const xtc::ht::PersistedConfig& zeroInRoom (float yawDeg) noexcept { inRoom.zeroYawDeg = yawDeg; return inRoom; }

    // Illumination-invariant 4x4 spatial gradient room-state fingerprint (zero raw pixels, listener masked out).
    // Invariant to uniform lighting/exposure scale while sensitive to curtain/door/chair acoustic state changes.
    static bool computeVisualFingerprint (const float* g, int w, int h,
                                          const std::vector<Hide>& hide,
                                          std::array<uint8_t, 32>& outFp) noexcept
    {
        outFp.fill (0);
        if (g == nullptr || w < 40 || h < 30) return false;
        double acc[32] {};
        int    cnt[16] {};
        const float invW = 1.0f / (float) w, invH = 1.0f / (float) h;
        for (int y = 2; y < h - 2; ++y)
        {
            const float ny = (float) y * invH;
            const int   cy = std::clamp ((y * 4) / h, 0, 3);
            const float* rU = g + (size_t) (y - 1) * (size_t) w;
            const float* rM = g + (size_t) y * (size_t) w;
            const float* rD = g + (size_t) (y + 1) * (size_t) w;
            for (int x = 2; x < w - 2; ++x)
            {
                const float nx = (float) x * invW;
                bool masked = false;
                for (const auto& hb : hide)
                    if (nx >= hb.x0 && nx <= hb.x1 && ny >= hb.y0 && ny <= hb.y1) { masked = true; break; }
                if (masked) continue;
                const int cx   = std::clamp ((x * 4) / w, 0, 3);
                const int cell = cy * 4 + cx;
                acc[cell * 2 + 0] += std::abs ((double) rM[x + 1] - (double) rM[x - 1]);
                acc[cell * 2 + 1] += std::abs ((double) rD[x]     - (double) rU[x]);
                ++cnt[cell];
            }
        }
        double norm2 = 0.0;
        for (int c = 0; c < 16; ++c)
        {
            if (cnt[c] > 0)
            {
                acc[c * 2 + 0] /= (double) cnt[c];
                acc[c * 2 + 1] /= (double) cnt[c];
            }
            norm2 += acc[c * 2 + 0] * acc[c * 2 + 0] + acc[c * 2 + 1] * acc[c * 2 + 1];
        }
        if (norm2 < 1.0) return false;   // dark / covered lens
        const double invN = 255.0 / std::sqrt (norm2);
        for (int i = 0; i < 32; ++i)
            outFp[(size_t) i] = (uint8_t) std::clamp ((int) std::lround (acc[i] * invN), 0, 255);
        return true;
    }

    bool getVisualFingerprint (std::array<uint8_t, 32>& out) const noexcept
    {
        if (! hasLastVisFp) return false;
        out = lastVisFp;
        return true;
    }

    Compared last;                                          // for the self test and the log
    int looks = 0, missed = 0, followed = 0, learnt = 0;

private:
    static constexpr int   kPictures = 8;
    static constexpr size_t kKept    = 1000;                // corners of all lights together, evening and day; about 300 show at a time
    // A turn below this (picture widths; 6 mm at two metres) is left alone. With 0.0007 a webcam that stood still was taken for
    // turned 17 times in one week (by up to 0.09 deg, the zero moved 2 to 5 mm), and each time the filters started anew.
    static constexpr float kMoves = 0.0020f;

    struct Done { bool note = false, learn = false, hasVisFp = false; std::array<uint8_t, 32> visFp {}; std::vector<Mark> marks, lasting; Compared found; int fresh = 0; };

    std::string folder, camera, roomCamera;
    bool  valid = false, still = true, zeroReady = false, holdZero = false, doubt = false, hasSeat = false, opened = false, focalCalibrated = false;
    bool  hasLastVisFp = false;
    std::array<uint8_t, 32> lastVisFp {};
    int   roomW = 0, roomH = 0, sumW = 0, sumH = 0, count = 0, tries = 0, elsewhere = 0;
    std::shared_ptr<const std::vector<Mark>> marks, first;  // the noted room; what the first of two looks at a new one found
    std::shared_ptr<const std::vector<Mark>> minuteAgo;     // what a good look showed about a minute ago
    Turn  turn, maybe;                                      // from the noted room to the present picture; one that was seen once
    float initialFocal = 1.0f / xtc::ht::kDefaultTanHalfHfov2;
    float focal = 1.0f / xtc::ht::kDefaultTanHalfHfov2, maybeFocal = 0.0f, share = 0.0f;
    Spot  place, seatPlace;                                 // zero and measured seat in the noted room
    Spot  shown;                                            // the zero as it stands in the present picture
    xtc::ht::SeatZero seat;                                 // the seat's file as it was read or written last
    xtc::ht::PersistedConfig inRoom;
    int64_t nextUs = 0, sureUs = 0, learnUs = 0, seenUs = 0, loggedMs = 0;
    uint64_t originId = 0;                                  // 43-7: unique ID per noted room origin (persisted in v3 room.bin)
    std::vector<float> sum;
    MarkFinder   finder;
    RoomComparer comparer;
    std::future<Done> job;                                  // last: it ends before what it works on

    int hourNow() const noexcept
    {
        if (hour >= 0) return hour % 24;
        SYSTEMTIME t {};
        GetLocalTime (&t);
        return t.wHour;
    }

    static Spot spotOf (const xtc::ht::PersistedConfig& z) noexcept { return { z.zeroCx, z.zeroCy, z.zeroFaceW }; }
    static bool same (const Spot& a, const Spot& b) noexcept
    {
        return std::abs (a.cx - b.cx) < 3.0e-6f && std::abs (a.cy - b.cy) < 3.0e-6f && std::abs (a.w - b.w) < 3.0e-6f;
    }

    void forget()
    {
        valid = holdZero = doubt = focalCalibrated = false; still = true; sureUs = 0; missed = 0; share = 0.0f;
        focal = initialFocal;
        originId = 0;
        turn = Turn(); marks.reset(); first.reset(); minuteAgo.reset();
        tries = elsewhere = 0;
    }

    Spot through (const Turn& t, const Spot& s) const noexcept
    {
        const float high = (float) roomH / (float) std::max (1, roomW), x = s.cx - 0.5f, y = (s.cy - 0.5f) * high;
        Spot o = s;
        float X, Y;
        if (! t.move (x, y, focal, X, Y)) return o;
        o.cx = X + 0.5f;
        o.cy = Y / high + 0.5f;
        o.w  = s.w * std::sqrt ((X * X + Y * Y + focal * focal) / (x * x + y * y + focal * focal));   // as far away as before, less far along the axis
        return o;
    }

    void writeDown (const xtc::ht::PersistedConfig& zero)
    {
        inRoom = zero;
        inRoom.zeroCx = place.cx; inRoom.zeroCy = place.cy; inRoom.zeroFaceW = place.w;
    }

    // The plugin writes the seat's file too, in the present picture
    void readSeat()
    {
        const auto s = xtc::ht::loadSeatZero (folder);
        if (s.valid && hasSeat && s.savedMs == seat.savedMs && same ({ s.cx, s.cy, s.faceW }, { seat.cx, seat.cy, seat.faceW })) return;
        hasSeat   = s.valid;
        seat      = s;
        seatPlace = toRoom ({ s.cx, s.cy, s.faceW });
    }

    static int fieldsOf (const std::vector<Mark>& m)
    {
        bool seen[40] = {};
        for (const auto& k : m) seen[std::clamp ((int) ((k.y + 0.3f) * 5.0f / 0.6f), 0, 4) * 8 + std::clamp ((int) ((k.x + 0.5f) * 8.0f), 0, 7)] = true;
        return (int) std::count (std::begin (seen), std::end (seen), true);
    }

    void noted (const Done& d, const xtc::ht::PersistedConfig& zero, int64_t nowUs)
    {
        // Two looks a second apart: only what both show belongs to the room
        if (first == nullptr || d.lasting.size() < 40 || fieldsOf (d.lasting) < 8)
        {
            const bool bare = first != nullptr && ++tries >= 3;         // a bare wall, or no light: try again later
            first  = bare ? nullptr : std::make_shared<const std::vector<Mark>> (d.marks);
            nextUs = nowUs + (bare ? 20000000 : 1000000);
            return;
        }
        auto corners = d.lasting;
        for (auto& m : corners) m.hour = (uint8_t) hourNow();
        marks  = std::make_shared<const std::vector<Mark>> (std::move (corners));
        first.reset();
        tries  = 0;
        roomW  = sumW; roomH = sumH; roomCamera = camera;
        turn   = Turn();
        valid  = still = true;
        doubt  = false;
        missed = 0;
        sureUs = nowUs;
        share  = 1.0f;
        {
            static uint64_t sOriginSeq = 0;
            const uint64_t cand = (uint64_t) std::max<int64_t> (1, xtc::ht::nowEpochMs());
            originId = (cand > sOriginSeq) ? cand : (sOriginSeq + 1u);
            sOriginSeq = originId;
        }
        place  = shown = spotOf (zero);
        hasSeat = false;
        readSeat();
        writeDown (zero);
        save();
        say ("noted", (int) marks->size(), (int) marks->size(), 0.0f);
    }

    // The light changes in the course of a day, and with it what can be seen of the room. What has stayed at its place for a
    // minute and is not known yet is noted too, as long as the webcam stands still. Also in an empty room: otherwise the webcam
    // would not know in the morning what it has seen all night
    void learn (const Done& d, bool moves, int64_t nowUs)
    {
        if (! d.found.ok || moves || doubt) { minuteAgo.reset(); return; }
        learnUs = nowUs + 60000000;
        if (minuteAgo != nullptr && 8 * d.fresh > std::min ((int) marks->size(), 600))
        {
            marks = std::make_shared<const std::vector<Mark>> (d.lasting);
            learnt += d.fresh;
            save();
            say ("learnt", d.fresh, (int) marks->size(), 0.0f);
        }
        minuteAgo = std::make_shared<const std::vector<Mark>> (d.marks);
    }

    bool compared (const Compared& c, xtc::ht::PersistedConfig& zero, int64_t nowUs)
    {
        ++looks;
        last = c;
        readSeat();
        if (! c.ok)
        {
            doubt = false;
            if (++missed == 5) say ("not recognised", c.agree, c.visible, 0.0f);
            if (c.moved && ++elsewhere == 4) say ("carried away", c.agree, c.visible, 0.0f);
            return false;
        }
        if (elsewhere >= 4) say ("back at its place", c.agree, c.visible, 0.0f);
        elsewhere = 0;
        if (missed >= 5) say ("recognised again", c.agree, c.visible, 0.0f);
        missed = 0;
        share  = (float) c.agree / (float) std::max (1, c.visible);
        if (shift (c.turn, c.focal, turn, focal) < kMoves)
        {
            doubt  = false;
            sureUs = nowUs;
            if (xtc::ht::nowEpochMs() - loggedMs > 600000) say ("same", c.agree, c.visible, 0.0f);
            return false;
        }
        // Something else. Believed when the next look says the same: the webcam has come to rest
        if (! doubt || shift (c.turn, c.focal, maybe, maybeFocal) > kMoves)
        {
            doubt = true; maybe = c.turn; maybeFocal = c.focal;
            nextUs = nowUs;
            return false;
        }
        const float by = shift (c.turn, c.focal, turn, focal);
        doubt  = false;
        turn   = c.turn; focal = c.focal;
        still  = false;
        sureUs = nowUs;
        ++followed;
        const Spot z = through (turn, place);
        zero.zeroCx    = std::clamp (z.cx, 0.05f, 0.95f);
        zero.zeroCy    = std::clamp (z.cy, 0.05f, 0.95f);
        zero.zeroFaceW = std::clamp (z.w,  0.02f, 0.85f);
        ++zero.zeroFollowed;
        shown = spotOf (zero);
        writeDown (zero);
        if (hasSeat)
        {
            const Spot s = through (turn, seatPlace);
            seat.cx = std::clamp (s.cx, 0.05f, 0.95f); seat.cy = std::clamp (s.cy, 0.05f, 0.95f); seat.faceW = std::clamp (s.w, 0.02f, 0.85f);
            if (seat.camDistCm > 0.0f)                      // read at its new place, like the zero's own distance
                seat.camDistCm = xtc::ht::calibratedDistanceCm (seat.cx, seat.cy, seat.faceW, zero.lensTanHalfHfov2, zero.lensRadialK1,
                                                                roomW > 0 ? (float) roomH / (float) roomW : 9.0f / 16.0f);
            xtc::ht::saveSeatZero (seat, folder);
            seat = xtc::ht::loadSeatZero (folder);          // as it reads after rounding
        }
        save();
        say ("webcam turned", c.agree, c.visible, by * xtc::ht::asDistanceCm (zero.cameraDistCm) / focal);
        return true;
    }

    // How far the zero lies apart under two turns (picture widths)
    float shift (const Turn& p, float pf, const Turn& q, float qf) const noexcept
    {
        const float x = place.cx - 0.5f, y = (place.cy - 0.5f) * (float) roomH / (float) std::max (1, roomW);
        float a, b, c, d;
        if (! p.move (x, y, pf, a, b) || ! q.move (x, y, qf, c, d)) return 1.0f;
        return std::hypot (a - c, b - d);
    }

    //==============================================================================
    std::filesystem::path file (const char* name) const { return std::filesystem::u8path (folder) / name; }

    // What happened when, for whoever looks into a zero that is off. Numbers only, the last few hundred lines
    void say (const char* what, int agree, int visible, float cm)
    {
        if (folder.empty()) return;
        loggedMs = xtc::ht::nowEpochMs();
        std::error_code ec;
        const auto f = file ("LucidField-room-log.txt");
        const bool full = std::filesystem::file_size (f, ec) > 60000 && ! ec;
        std::ofstream o (f, full ? std::ios::trunc : std::ios::app);
        SYSTEMTIME t {};
        GetLocalTime (&t);
        char line[200];
        std::snprintf (line, sizeof (line), "%04d-%02d-%02d %02d:%02d:%02d  %-16s %3d of %3d  zero moved %.1f cm  pan %.2f tilt %.2f roll %.2f deg\n",
                       t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond, what, agree, visible, cm, turn.pan() * 57.2958f, turn.tilt() * 57.2958f, turn.roll() * 57.2958f);
        o << line;
    }

    template <typename T> static void put (std::string& buf, const T& v) { buf.append (reinterpret_cast<const char*> (&v), sizeof (T)); }
    template <typename T> static bool get (std::ifstream& i, T& v) { return (bool) i.read ((char*) &v, sizeof (T)); }
    static constexpr uint32_t kMagic = 0x4D4F4F52u;         // "ROOM"

    void save() const
    {
        if (folder.empty() || marks == nullptr) return;
        std::string buf;
        buf.reserve (264 + marks->size() * (12 + kLook));
        put (buf, kMagic); put (buf, (uint32_t) 3); put (buf, (int32_t) roomW); put (buf, (int32_t) roomH); put (buf, focal);
        for (float v : turn.m) put (buf, v);
        for (const Spot* s : { &place, &shown }) { put (buf, s->cx); put (buf, s->cy); put (buf, s->w); }
        char name[128] = {};
        std::snprintf (name, sizeof (name), "%s", roomCamera.c_str());
        buf.append (name, sizeof (name));
        put (buf, (uint32_t) marks->size());
        for (const auto& m : *marks)
        {
            put (buf, m.x); put (buf, m.y); put (buf, m.hour);
            buf.append (reinterpret_cast<const char*> (m.look.data()), kLook);
        }
        put (buf, originId);
        xtc::ht::writeBytesResilient (file ("LucidField-room.bin"), buf.data(), buf.size());
    }

    bool load()
    {
        std::ifstream i (file ("LucidField-room.bin"), std::ios::binary);
        uint32_t magic = 0, version = 0, n = 0;
        int32_t w = 0, h = 0;
        if (! i || ! get (i, magic) || ! get (i, version) || magic != kMagic || version < 1 || version > 3 || ! get (i, w) || ! get (i, h) || ! get (i, focal)
            || w < 80 || h < 60 || w > 8000 || h > 8000 || ! (focal > 0.3f && focal < 1.5f))
        {
            focal = 1.0f / xtc::ht::kDefaultTanHalfHfov2;
            return false;
        }
        roomW = w; roomH = h;
        bool fine = true;
        const auto validSpot = [] (const Spot& s) noexcept
        {
            return std::isfinite (s.cx) && std::isfinite (s.cy) && std::isfinite (s.w)
                && s.cx >= 0.01f && s.cx <= 0.99f && s.cy >= 0.01f && s.cy <= 0.99f
                && s.w >= 0.015f && s.w <= 0.95f;
        };
        for (float& v : turn.m) fine = fine && get (i, v) && std::isfinite (v) && std::abs (v) <= 1.01f;
        const float det = turn.m[0] * (turn.m[4] * turn.m[8] - turn.m[5] * turn.m[7])
                        - turn.m[1] * (turn.m[3] * turn.m[8] - turn.m[5] * turn.m[6])
                        + turn.m[2] * (turn.m[3] * turn.m[7] - turn.m[4] * turn.m[6]);
        fine = fine && std::isfinite (det) && std::abs (det - 1.0f) < 0.05f;
        for (Spot* s : { &place, &shown })
            fine = fine && get (i, s->cx) && get (i, s->cy) && get (i, s->w) && validSpot (*s);
        char name[128] = {};
        fine = fine && (bool) i.read (name, sizeof (name)) && get (i, n) && n >= 8 && n <= 1000;
        if (! fine) return false;
        name[127] = 0;
        roomCamera = name;
        auto m = std::make_shared<std::vector<Mark>> (n);
        for (auto& k : *m)
        {
            // Before 2026-12-25 the hour was not written
            if (! get (i, k.x) || ! get (i, k.y) || ! std::isfinite (k.x) || ! std::isfinite (k.y)
                || std::abs (k.x) > 2.0f || std::abs (k.y) > 2.0f
                || (version > 1 && ! get (i, k.hour)) || ! i.read ((char*) k.look.data(), kLook)) return false;
            k.hour = std::min (k.hour, kNoHour);
        }
        uint64_t loadedOrigin = 0;
        if (version >= 3 && ! get (i, loadedOrigin))
            return false;
        originId = loadedOrigin;
        marks  = std::move (m);
        valid  = true;
        still  = std::abs (turn.pan()) + std::abs (turn.tilt()) + std::abs (turn.roll()) < 1.0e-7f;
        // 37-1: Heal legacy unrotated focal drift (e.g. 0.902537 saved at pan = -0.06 deg) back to initialFocal
        if (std::abs (turn.pan()) + std::abs (turn.tilt()) < 0.14f && std::abs (focal - initialFocal) > 1.0e-4f)
        {
            focal = initialFocal;
            save();
        }
        focalCalibrated = false;
        inRoom = {};
        opened = true;
        return true;
    }
};
} // namespace room
} // namespace xtc
