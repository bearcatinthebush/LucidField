// The zero stays at its place in the room when the webcam is turned or tipped.
//
// The zero is a place in the picture. Whoever nudges the webcam moves the picture, and with it the seat: one degree is
// 3.5 cm for a head two metres away. The room behind the listener does not move, so it tells by how much the webcam was turned.
// When the zero is taken, corners of the still background are noted as numbers: where they are and which way the edges around
// them run (no picture is kept, and edges stay where they are when the light changes). Later pictures are held against them.
// Only a turn that many corners all over the picture agree on, and that the old position does not explain, is believed.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include <emmintrin.h>

namespace xtc
{
namespace room
{
constexpr int kLook = 128;                      // 4 x 4 fields with 8 directions each
constexpr uint8_t kNoHour = 24;

// Places are measured from the middle of the picture in picture widths, so they do not depend on the format of the camera
struct Mark
{
    float x = 0.0f, y = 0.0f;
    uint8_t hour = kNoHour;                     // of the day, when it was last seen as the room was learnt
    alignas (16) std::array<uint8_t, kLook> look {};
};

struct Hide { float x0, y0, x1, y1; };          // a part of the picture (0..1) in which nothing is noted: the listener

// A turn of the camera: takes the direction of a thing in the earlier picture to its direction in the present one
struct Turn
{
    float m[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };

    static Turn about (float x, float y, float z) noexcept      // radians, about the axes right, down, forward
    {
        Turn t;
        const float a = std::sqrt (x * x + y * y + z * z);
        const float s = a > 1.0e-6f ? std::sin (a) / a : 1.0f, c = a > 1.0e-6f ? (1.0f - std::cos (a)) / (a * a) : 0.5f, k = std::cos (a);
        t.m[0] = k + c * x * x;      t.m[1] = c * x * y - s * z;  t.m[2] = c * x * z + s * y;
        t.m[3] = c * x * y + s * z;  t.m[4] = k + c * y * y;      t.m[5] = c * y * z - s * x;
        t.m[6] = c * x * z - s * y;  t.m[7] = c * y * z + s * x;  t.m[8] = k + c * z * z;
        return t;
    }

    Turn after (const Turn& first) const noexcept               // first, then this
    {
        Turn t;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                t.m[i * 3 + j] = m[i * 3] * first.m[j] + m[i * 3 + 1] * first.m[3 + j] + m[i * 3 + 2] * first.m[6 + j];
        return t;
    }

    Turn back() const noexcept
    {
        Turn t;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) t.m[i * 3 + j] = m[j * 3 + i];
        return t;
    }

    // Tilt, pan, roll in radians (small angles)
    float tilt() const noexcept { return 0.5f * (m[7] - m[5]); }
    float pan()  const noexcept { return 0.5f * (m[2] - m[6]); }
    float roll() const noexcept { return 0.5f * (m[3] - m[1]); }

    // Where a place of the earlier picture lies in the present one. f: focal length in picture widths
    bool move (float x, float y, float f, float& ox, float& oy) const noexcept
    {
        const float a = m[0] * x + m[1] * y + m[2] * f, b = m[3] * x + m[4] * y + m[5] * f, c = m[6] * x + m[7] * y + m[8] * f;
        if (! (c >= 0.2f * f)) return false;
        ox = f * a / c;
        oy = f * b / c;
        return true;
    }
};

inline int farApart (const Mark& a, const Mark& b) noexcept
{
    __m128i sum = _mm_setzero_si128();
    const __m128i zero = _mm_setzero_si128();
    for (int i = 0; i < kLook; i += 16)
    {
        const __m128i p = _mm_load_si128 ((const __m128i*) (a.look.data() + i)), q = _mm_load_si128 ((const __m128i*) (b.look.data() + i));
        const __m128i d = _mm_or_si128 (_mm_subs_epu8 (p, q), _mm_subs_epu8 (q, p));
        const __m128i l = _mm_unpacklo_epi8 (d, zero), h = _mm_unpackhi_epi8 (d, zero);
        sum = _mm_add_epi32 (sum, _mm_add_epi32 (_mm_madd_epi16 (l, l), _mm_madd_epi16 (h, h)));
    }
    alignas (16) int32_t v[4];
    _mm_store_si128 ((__m128i*) v, sum);
    return v[0] + v[1] + v[2] + v[3];
}

// Finds corners in a grey picture and notes the edges around each
class MarkFinder
{
public:
    // g: w x h points (0..255). At most `most` marks, spread over the picture.
    void find (const float* g, int w, int h, int most, const std::vector<Hide>& hide, std::vector<Mark>& out)
    {
        out.clear();
        const size_t n = (size_t) w * (size_t) h;
        if (w < 80 || h < 60) return;
        s.resize (n); gx.assign (n, 0.0f); gy.assign (n, 0.0f); score.assign (n, 0.0f);
        smooth (g, w, h);
        for (int y = 1; y < h - 1; ++y)
        {
            const float* q = s.data() + (size_t) y * w;
            float* a = gx.data() + (size_t) y * w, * b = gy.data() + (size_t) y * w;
            for (int x = 1; x < w - 1; ++x) { a[x] = 0.5f * (q[x + 1] - q[x - 1]); b[x] = 0.5f * (q[x + w] - q[x - w]); }
        }
        corners (w, h);

        // The strongest corners, spread over fields of the picture
        const float grain = noise (w, h);
        struct Found { float v; int x, y; };
        std::vector<Found> all;
        const int edge = kHalf + 2;
        for (int y = edge; y < h - edge; ++y)
        {
            const float* q = score.data() + (size_t) y * w;
            for (int x = edge; x < w - edge; ++x)
            {
                const float v = q[x];
                if (v <= grain || v <= q[x - 1] || v < q[x + 1] || v <= q[x - w] || v < q[x + w]) continue;
                bool top = true;
                for (int j = -kApart; j <= kApart && top; ++j)
                    for (int i = -kApart; i <= kApart; ++i)
                        if (q[x + i + j * w] > v) { top = false; break; }
                if (! top || hidden (hide, (x + 0.5f) / (float) w, (y + 0.5f) / (float) h)) continue;
                all.push_back ({ v, x, y });
            }
        }
        std::sort (all.begin(), all.end(), [] (const Found& a, const Found& b) { return a.v > b.v; });
        const int cols = 12, rows = std::max (4, (12 * h + w / 2) / w), each = std::max (2, (most * 2 + cols * rows / 2) / (cols * rows));
        std::vector<int> taken ((size_t) (cols * rows), 0);
        for (const auto& c : all)
        {
            if ((int) out.size() >= most) break;
            int& t = taken[(size_t) (c.y * rows / h * cols + c.x * cols / w)];
            if (t >= each) continue;
            Mark m;
            if (! describe (c.x, c.y, w, m)) continue;
            ++t;
            const float* q = score.data() + (size_t) c.y * w + c.x;
            m.x = ((float) c.x + 0.5f + peak (q[-1], q[0], q[1]) - 0.5f * (float) w) / (float) w;
            m.y = ((float) c.y + 0.5f + peak (q[-w], q[0], q[w]) - 0.5f * (float) h) / (float) w;
            out.push_back (m);
        }
    }

private:
    static constexpr int kHalf = 12, kApart = 4;        // half of the described square, distance between two corners (points)
    std::vector<float> s, gx, gy, score, xx, xy, yy, t;

    static float peak (float a, float b, float c) noexcept
    {
        const float d = a - 2.0f * b + c;
        return d < -1.0e-9f ? std::clamp (0.5f * (a - c) / d, -0.5f, 0.5f) : 0.0f;
    }

    static bool hidden (const std::vector<Hide>& hide, float x, float y) noexcept
    {
        for (const auto& r : hide) if (x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1) return true;
        return false;
    }

    void smooth (const float* g, int w, int h)
    {
        t.resize ((size_t) w * h);
        for (int y = 0; y < h; ++y)
        {
            const float* q = g + (size_t) y * w;
            float* o = t.data() + (size_t) y * w;
            o[0] = q[0]; o[w - 1] = q[w - 1];
            for (int x = 1; x < w - 1; ++x) o[x] = 0.25f * (q[x - 1] + q[x + 1]) + 0.5f * q[x];
        }
        std::copy (t.begin(), t.begin() + w, s.begin());
        std::copy (t.end() - w, t.end(), s.end() - w);
        for (int y = 1; y < h - 1; ++y)
        {
            const float* q = t.data() + (size_t) y * w;
            float* o = s.data() + (size_t) y * w;
            for (int x = 0; x < w; ++x) o[x] = 0.25f * (q[x - w] + q[x + w]) + 0.5f * q[x];
        }
    }

    // Mean over 5 x 5 points with weights 1 4 6 4 1
    void blur (std::vector<float>& a, int w, int h)
    {
        t.resize ((size_t) w * h);
        for (int y = 0; y < h; ++y)
        {
            const float* q = a.data() + (size_t) y * w;
            float* o = t.data() + (size_t) y * w;
            for (int x = 0; x < 2; ++x) { o[x] = q[x]; o[w - 1 - x] = q[w - 1 - x]; }
            for (int x = 2; x < w - 2; ++x) o[x] = 0.0625f * (q[x - 2] + q[x + 2]) + 0.25f * (q[x - 1] + q[x + 1]) + 0.375f * q[x];
        }
        for (int y = 2; y < h - 2; ++y)
        {
            const float* q = t.data() + (size_t) y * w;
            float* o = a.data() + (size_t) y * w;
            for (int x = 0; x < w; ++x) o[x] = 0.0625f * (q[x - 2 * w] + q[x + 2 * w]) + 0.25f * (q[x - w] + q[x + w]) + 0.375f * q[x];
        }
    }

    void corners (int w, int h)
    {
        const size_t n = (size_t) w * h;
        xx.resize (n); xy.resize (n); yy.resize (n);
        for (size_t i = 0; i < n; ++i) { xx[i] = gx[i] * gx[i]; xy[i] = gx[i] * gy[i]; yy[i] = gy[i] * gy[i]; }
        blur (xx, w, h); blur (xy, w, h); blur (yy, w, h);
        for (size_t i = 0; i < n; ++i)
        {
            const float a = 0.5f * (xx[i] + yy[i]), d = 0.5f * (xx[i] - yy[i]);
            score[i] = a - std::sqrt (d * d + xy[i] * xy[i]);       // the weaker of the two directions
        }
    }

    // What the noise of the picture alone reaches: several times the median, which lies on plain walls
    float noise (int w, int h)
    {
        std::vector<float> v;
        v.reserve ((size_t) (w * h) / 23 + 1);
        for (size_t i = 0; i < score.size(); i += 23) v.push_back (score[i]);
        auto mid = v.begin() + (ptrdiff_t) (v.size() * 3 / 10);
        std::nth_element (v.begin(), mid, v.end());
        return std::max (0.02f, 6.0f * *mid);
    }

    bool describe (int cx, int cy, int w, Mark& m) const
    {
        float field[4][4][8] = {};
        for (int j = -kHalf; j < kHalf; ++j)
        {
            const float v = ((float) j + 0.5f + kHalf) * (4.0f / (2 * kHalf)) - 0.5f;
            const int v0 = (int) std::floor (v); const float vf = v - (float) v0;
            const float* a = gx.data() + (size_t) (cy + j) * w + cx, * b = gy.data() + (size_t) (cy + j) * w + cx;
            for (int i = -kHalf; i < kHalf; ++i)
            {
                const float p = a[i], q = b[i], r = std::sqrt (p * p + q * q);
                if (r < 1.0e-4f) continue;
                const float u = ((float) i + 0.5f + kHalf) * (4.0f / (2 * kHalf)) - 0.5f;
                const int u0 = (int) std::floor (u); const float uf = u - (float) u0;
                const float turn = direction (p, q);
                const int k0 = (int) turn; const float kf = turn - (float) k0;
                const float out = ((float) (i * i + j * j)) / (float) (2 * kHalf * kHalf), weight = r * (1.0f - 0.6f * out);
                for (int y = 0; y < 2; ++y)
                {
                    const int vy = v0 + y; if (vy < 0 || vy > 3) continue;
                    const float wy = weight * (y ? vf : 1.0f - vf);
                    for (int x = 0; x < 2; ++x)
                    {
                        const int ux = u0 + x; if (ux < 0 || ux > 3) continue;
                        const float wx = wy * (x ? uf : 1.0f - uf);
                        field[vy][ux][k0 & 7] += wx * (1.0f - kf);
                        field[vy][ux][(k0 + 1) & 7] += wx * kf;
                    }
                }
            }
        }
        const float* f = &field[0][0][0];
        float sum = 0.0f;
        for (int i = 0; i < kLook; ++i) sum += f[i];
        if (sum < 1.0e-3f) return false;
        for (int i = 0; i < kLook; ++i) m.look[(size_t) i] = (uint8_t) std::min (255.0f, 512.0f * std::sqrt (f[i] / sum) + 0.5f);
        return true;
    }

    // Direction of an edge, 0..8 for a full turn
    static float direction (float x, float y) noexcept
    {
        const float ax = std::abs (x), ay = std::abs (y), z = std::min (ax, ay) / std::max (ax, ay);
        float a = z * (1.3476f - 0.3476f * z);          // atan (z), 45 degrees = 1, within 0.3 degrees
        if (ay > ax) a = 2.0f - a;
        if (x < 0.0f) a = 4.0f - a;
        if (y < 0.0f) a = 8.0f - a;
        return a >= 8.0f ? a - 8.0f : a;
    }
};

struct Compared
{
    bool  ok     = false;       // the turn is believed
    Turn  turn;                 // from the noted room to the present picture
    float focal  = 0.0f;        // picture widths
    int   agree  = 0;           // noted corners found where the turn puts them
    int   fields = 0;           // fields of the picture (8 x 5) they lie in
    int   before = 0;           // noted corners found where the turn known so far puts them
    float rms    = 0.0f;        // how well they fit, in thousandths of the picture width
    int   pairs  = 0;
    int   tight  = 0;           // those that fit within a third of the allowed distance
    int   visible = 0;          // noted corners that the present picture shows after this turn
    int   votes  = 0;           // pairs of alike corners that this turn explains
    int   rival  = 0;           // the most pairs that any clearly different turn explains
    bool  moved  = false;       // it is the same room, but no turn explains it: the camera stands somewhere else
    int   loose  = 0;           // pairs that one turn explains roughly (near things have shifted against far ones)
};

// How far two turns put the same thing apart in the picture, at worst (picture widths)
inline float apart (const Turn& p, float pf, const Turn& q, float qf) noexcept
{
    float most = 0.0f;
    for (const auto& at : { std::array<float, 2> { 0.0f, 0.0f }, { -0.25f, 0.0f }, { 0.25f, 0.0f }, { 0.0f, -0.15f }, { 0.0f, 0.15f } })
    {
        float x, y, u, v;
        if (! p.move (at[0], at[1], pf, x, y) || ! q.move (at[0], at[1], qf, u, v)) return 1.0f;
        most = std::max (most, std::hypot (x - u, y - v));
    }
    return most;
}

// Holds the present picture against the noted one
class RoomComparer
{
public:
    // known, focal: the turn found last time and how wide the camera sees (focal length in picture widths)
    Compared compare (const std::vector<Mark>& noted, const std::vector<Mark>& now, const Turn& known, float focal)
    {
        Compared best;
        best.turn = known; best.focal = focal;
        if (noted.size() < 8 || now.size() < 8) return best;
        a = &noted; b = &now; was = known; wasF = focal;

        Compared stay = settle (known, focal);
        stay.before = stay.agree;

        // Every noted corner and the present corner that looks most like it, if no other comes near
        pairs.clear();
        std::vector<int> bestOf (now.size(), -1), bestFar (now.size(), 1 << 30);
        std::vector<int> first (noted.size(), -1), firstFar (noted.size(), 0);
        for (size_t i = 0; i < noted.size(); ++i)
        {
            int d1 = 1 << 30, d2 = 1 << 30, k = -1;
            for (size_t j = 0; j < now.size(); ++j)
            {
                const int d = farApart (noted[i], now[j]);
                if (d < bestFar[j]) { bestFar[j] = d; bestOf[j] = (int) i; }
                if (d < d1) { if (k < 0 || between (now[(size_t) k], now[j]) > 0.008f) d2 = d1; d1 = d; k = (int) j; }
                else if (d < d2 && between (now[(size_t) k], now[j]) > 0.008f) d2 = d;
            }
            if (k >= 0 && d1 < kLoose && (float) d1 < 0.72f * (float) d2) { first[i] = k; firstFar[i] = d1; }
        }
        for (size_t i = 0; i < noted.size(); ++i) if (first[i] >= 0 && bestOf[(size_t) first[i]] == (int) i) pairs.push_back ({ (int) i, first[i] });
        best = stay;
        best.pairs = (int) pairs.size();
        for (const auto& r : pairs) if (miss (r, best.turn, best.focal) < kNear * kNear * 2.25f) ++best.votes;

        const int asBefore = best.votes;
        best.ok = believed (best, false);
        if (best.ok) return best;
        const bool faint = unmoved (best);                  // little is seen, but that at its old place
        if (pairs.size() < 6) { best.ok = faint; return best; }

        // The camera is taken to see as wide as it is known to. Another width is tried only if that explains nothing, and
        // it needs much more agreement: with the width free, repeated patterns (blinds, rows of books) fit by chance
        Compared c = guessed (focal, stay);
        c.ok = believed (c, false);
        // 37-1: Focal length is unobservable at tiny turns (Fisher information I(f) = O(theta^2)).
        // Require a genuine >= 8 deg (0.14 rad) pan/tilt before searching alternative focal scales.
        if (! c.ok && ! faint)
            for (float s : { 0.80f, 0.89f, 1.12f, 1.25f })
            {
                Compared d = guessed (focal * s, stay);
                d.ok = (std::abs (d.turn.pan()) + std::abs (d.turn.tilt()) >= 0.14f) && believed (d, true);
                if (d.ok && (! c.ok || d.agree > c.agree)) c = d;
            }
        if (c.ok || (! faint && c.agree > best.agree)) best = c;
        else best.ok = faint;
        const bool same = best.ok && apart (best.turn, best.focal, known, focal) < 0.004f;
        if (same && ! faint) return best;
        // Something else than before. A turn explains nearly all that it explains roughly; after a step to the side it does not
        roughly (focal, asBefore, best);
        if (best.ok && (same ? best.moved : 10 * best.votes < 7 * best.loose)) best.ok = false;
        best.moved = best.moved && ! best.ok;
        return best;
    }

    // Those of the first picture's corners that a second one shows at the same place: what is left out is noise, or moves
    static std::vector<Mark> lasting (const std::vector<Mark>& first, const std::vector<Mark>& second, size_t most)
    {
        std::vector<Mark> o;
        for (const auto& m : first)
        {
            if (o.size() >= most) break;
            for (const auto& q : second)
                if (between (m, q) < 0.6f * kNear && farApart (m, q) < kLoose / 2) { o.push_back (m); break; }
        }
        return o;
    }

    // The noted room with what the present light shows of it: known corners that are seen now first, then those that lasting
    // brings and nobody knew, then what is not seen now. hour: of the day, 0..23. If there are too many, the three hours of the
    // day of which most is kept give up their oldest. The sun goes round the room all day and brings something new every few
    // minutes; with the oldest of all going first, the lamplight of the evening before was forgotten by noon
    static std::vector<Mark> learned (const std::vector<Mark>& noted, const std::vector<Mark>& lasting, const Turn& turn, float focal, size_t most, int hour, int& fresh)
    {
        std::vector<Mark> there;
        const Turn back = turn.back();
        for (Mark m : lasting)
            if (back.move (m.x, m.y, focal, m.x, m.y)) there.push_back (m);
        const auto knows = [] (const std::vector<Mark>& all, const Mark& m)
        {
            for (const auto& q : all) if (between (m, q) < kNear && farApart (m, q) < kLoose / 2) return true;
            return false;
        };
        std::vector<Mark> seen, asleep;
        for (const auto& m : noted) (knows (there, m) ? seen : asleep).push_back (m);
        fresh = 0;
        for (const auto& m : there) if (! knows (noted, m)) { seen.push_back (m); ++fresh; }
        for (auto& m : seen) m.hour = (uint8_t) hour;
        if (seen.size() > most) seen.resize (most);
        int kept[kNoHour / 3 + 1] = {};
        for (const auto& m : asleep) ++kept[m.hour / 3];
        while (seen.size() + asleep.size() > most)
        {
            const int full = (int) (std::max_element (std::begin (kept), std::end (kept)) - kept);
            size_t i = asleep.size() - 1;
            while (asleep[i].hour / 3 != full) --i;
            asleep.erase (asleep.begin() + (std::ptrdiff_t) i);
            --kept[full];
        }
        seen.insert (seen.end(), asleep.begin(), asleep.end());
        return seen;
    }

private:
    static constexpr float kNear = 1.6f / 640.0f;           // a corner is found again within this (picture widths)
    static constexpr int   kLoose = 90000;                  // looks that differ more than this are never the same corner
    struct Pair { int a, b; };
    const std::vector<Mark>* a = nullptr, * b = nullptr;
    Turn  was;
    float wasF = 0.0f;
    std::vector<Pair> pairs;

    // Two pairs give a turn; the one with which most other pairs agree is refined
    Compared guessed (float f, const Compared& stay)
    {
        uint32_t seed = 12345u;
        const auto dice = [&seed] (int n) { seed = seed * 1664525u + 1013904223u; return (int) ((seed >> 8) % (uint32_t) n); };
        struct Tried { int c; Turn t; };
        std::vector<Tried> tried;
        const int m = (int) pairs.size();
        int most = 0; Turn guess;
        for (int go = 0; go < 800; ++go)
        {
            const int p = dice (m), q = dice (m);
            Turn t;
            if (p == q || ! fromTwo (pairs[(size_t) p], pairs[(size_t) q], f, t)) continue;
            int c = 0;
            for (const auto& r : pairs) if (miss (r, t, f) < kNear * kNear * 2.25f) ++c;
            if (c >= 5) tried.push_back ({ c, t });
            if (c > most) { most = c; guess = t; }
        }
        Compared c;
        c.before = stay.agree; c.pairs = m; c.focal = f;
        if (most < 5) return c;
        c = settle (guess, f);
        if (std::abs (c.turn.pan()) + std::abs (c.turn.tilt()) >= 0.14f)         // focal length is only observable on genuine >= 8 deg turns
            for (float s : { 0.96f, 1.04f })
            {
                const Compared d = settle (c.turn, f * s);
                if (d.agree >= c.agree && d.rms < 0.9f * c.rms) c = d;
            }
        c.before = stay.agree; c.pairs = m;
        for (const auto& r : pairs) if (miss (r, c.turn, c.focal) < kNear * kNear * 2.25f) ++c.votes;
        for (const auto& r : tried) if (r.c > c.rival && apart (r.t, f, c.turn, c.focal) > 0.03f) c.rival = r.c;
        return c;
    }

    bool believed (const Compared& c, bool otherWidth) const
    {
        if (c.agree < 12 || c.fields < 5 || c.tight < (otherWidth ? 24 : 9) || (float) c.tight < (otherWidth ? 0.5f : 0.35f) * (float) c.agree
            || 5 * c.rival > 3 * std::max (c.votes, 1))
            return false;
        // A room that is known by night and by day has many corners, and one light shows few of them
        if ((float) c.agree < 0.08f * (float) c.visible && ! standsOut (c)) return false;
        // Repeated patterns agree by chance near any place; the pairs that were found without knowing the place do not
        if (c.pairs >= 20 && 4 * c.votes < c.pairs) return false;
        // When the camera has really been turned, hardly anything is left at its old place
        return apart (c.turn, c.focal, was, wasF) < 0.004f || c.agree >= 4 * stillThere();
    }

    // In another light little of the noted room shows, too little for the rules above. A camera that has not been touched still
    // finds it at its old place, and hardly anything beside it. By day a real room showed 38 to 80 of 575 corners noted by
    // night (2026-12-25), and 3 at wrong places, 7 at the worst
    bool unmoved (const Compared& c) const
    {
        return c.agree >= 12 && c.fields >= 5 && c.tight >= 6 && 4 * c.tight >= c.agree && apart (c.turn, c.focal, was, wasF) < 0.004f && standsOut (c);
    }

    bool standsOut (const Compared& c) const
    {
        const int chance = byChance (c);
        return c.agree > 2 * chance && c.agree >= chance + 8;
    }

    // How many corners agree a few centimetres beside the place, where none should: the most at 16 such places
    int byChance (const Compared& c) const
    {
        int most = 0;
        for (int i = 0; i < 16; ++i)
        {
            const float angle = 0.3927f * (float) i, away = (i & 1 ? 9.0f : 5.0f) * kNear;
            most = std::max (most, found (c.turn, c.focal, away * std::cos (angle), away * std::sin (angle), kNear));
        }
        return most;
    }

    // A camera that was carried elsewhere sees near things shifted against far ones: one turn explains most pairs, but none well
    // asBefore: pairs that still fit the turn known so far
    void roughly (float f, int asBefore, Compared& c) const
    {
        const int m = (int) pairs.size();
        if (m < 20) return;
        uint32_t seed = 777u;
        const auto dice = [&seed] (int n) { seed = seed * 1664525u + 1013904223u; return (int) ((seed >> 8) % (uint32_t) n); };
        constexpr float reach = 10.0f / 640.0f;
        Turn best;
        for (int go = 0; go < 500; ++go)
        {
            const int p = dice (m), q = dice (m);
            Turn t;
            if (p == q || ! fromTwo (pairs[(size_t) p], pairs[(size_t) q], f, t, 0.03f)) continue;
            int n = 0;
            for (const auto& r : pairs) if (miss (r, t, f) < reach * reach) ++n;
            if (n > c.loose) { c.loose = n; best = t; }
        }
        bool seen[40] = {};
        for (const auto& r : pairs)
            if (miss (r, best, f) < reach * reach)
            {
                const Mark& k = (*b)[(size_t) r.b];
                seen[std::clamp ((int) ((k.y + 0.3f) * 5.0f / 0.6f), 0, 4) * 8 + std::clamp ((int) ((k.x + 0.5f) * 8.0f), 0, 7)] = true;
            }
        c.moved = c.loose >= 25 && 2 * c.loose >= m && 10 * asBefore < 3 * c.loose && std::count (std::begin (seen), std::end (seen), true) >= 8;
    }

    static float between (const Mark& p, const Mark& q) noexcept { return std::max (std::abs (p.x - q.x), std::abs (p.y - q.y)); }

    // Noted corners that are still found where the turn known so far puts them
    int stillThere() const { return found (was, wasF, 0.0f, 0.0f, kNear); }

    // Corners of the present picture that are found where this turn, shifted by dx and dy, puts a noted one. A place that was
    // noted in several lights counts once
    int found (const Turn& t, float f, float dx, float dy, float within) const
    {
        std::vector<char> taken (b->size(), 0);
        int n = 0;
        for (const auto& m : *a)
        {
            float x, y;
            if (! t.move (m.x, m.y, f, x, y)) continue;
            x += dx; y += dy;
            for (size_t j = 0; j < b->size(); ++j)
            {
                const Mark& q = (*b)[j];
                if (! taken[j] && std::abs (q.x - x) < within && std::abs (q.y - y) < within && farApart (m, q) < kLoose) { taken[j] = 1; ++n; break; }
            }
        }
        return n;
    }

    float miss (const Pair& p, const Turn& t, float f) const noexcept
    {
        const Mark& u = (*a)[(size_t) p.a], & v = (*b)[(size_t) p.b];
        float x, y;
        if (! t.move (u.x, u.y, f, x, y)) return 1.0e9f;
        return (x - v.x) * (x - v.x) + (y - v.y) * (y - v.y);
    }

    static void unit (float x, float y, float f, float* o) noexcept
    {
        const float s = 1.0f / std::sqrt (x * x + y * y + f * f);
        o[0] = x * s; o[1] = y * s; o[2] = f * s;
    }

    static bool axes (const float* p, const float* q, float* m) noexcept       // rows: p, across both, the third
    {
        float n[3] = { p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0] };
        const float l = std::sqrt (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        if (l < 0.06f) return false;                       // too close together to tell a roll
        for (float& v : n) v /= l;
        const float e[3] = { p[1] * n[2] - p[2] * n[1], p[2] * n[0] - p[0] * n[2], p[0] * n[1] - p[1] * n[0] };
        for (int i = 0; i < 3; ++i) { m[i] = p[i]; m[3 + i] = n[i]; m[6 + i] = e[i]; }
        return true;
    }

    bool fromTwo (const Pair& p, const Pair& q, float f, Turn& t, float bent = 0.012f) const noexcept
    {
        float u[3], v[3], x[3], y[3], m[9], n[9];
        unit ((*a)[(size_t) p.a].x, (*a)[(size_t) p.a].y, f, u); unit ((*a)[(size_t) q.a].x, (*a)[(size_t) q.a].y, f, v);
        unit ((*b)[(size_t) p.b].x, (*b)[(size_t) p.b].y, f, x); unit ((*b)[(size_t) q.b].x, (*b)[(size_t) q.b].y, f, y);
        const float was = u[0] * v[0] + u[1] * v[1] + u[2] * v[2], is = x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
        if (std::abs (std::acos (std::clamp (was, -1.0f, 1.0f)) - std::acos (std::clamp (is, -1.0f, 1.0f))) > bent) return false;
        if (! axes (u, v, m) || ! axes (x, y, n)) return false;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) t.m[i * 3 + j] = n[i] * m[j] + n[3 + i] * m[3 + j] + n[6 + i] * m[6 + j];
        return std::abs (t.pan()) < 0.45f && std::abs (t.tilt()) < 0.45f && std::abs (t.roll()) < 0.20f;
    }

    // From a rough turn to the exact one: every noted corner is looked for near the place where the turn puts it
    Compared settle (Turn t, float f) const
    {
        static const float reach[6] = { 3.0f, 2.4f, 1.8f, 1.4f, 1.2f, 1.2f };
        Compared c; c.focal = f;
        struct Hit { float x, y, dx, dy; };
        std::vector<Hit> hit;
        for (int go = 0; go < 6; ++go)
        {
            const float r = reach[go] * kNear;
            hit.clear();
            for (const auto& m : *a)
            {
                float x, y;
                if (! t.move (m.x, m.y, f, x, y)) continue;
                int least = kLoose; const Mark* k = nullptr;
                for (const auto& q : *b)
                    if (std::abs (q.x - x) < r && std::abs (q.y - y) < r) { const int d = farApart (m, q); if (d < least) { least = d; k = &q; } }
                if (k != nullptr) hit.push_back ({ x, y, k->x - x, k->y - y });
            }
            if (hit.size() < 4) break;
            double A[6] = {}, B[3] = {};
            for (const auto& p : hit)
            {
                const float d = std::sqrt (p.dx * p.dx + p.dy * p.dy), w = 1.0f / (1.0f + (d / kNear) * (d / kNear) * 4.0f);
                const float jx[3] = { -p.x * p.y / f, f + p.x * p.x / f, -p.y }, jy[3] = { -(f + p.y * p.y / f), p.x * p.y / f, p.x };
                int k = 0;
                for (int i = 0; i < 3; ++i)
                {
                    for (int j = i; j < 3; ++j) A[k++] += w * (jx[i] * jx[j] + jy[i] * jy[j]);
                    B[i] += w * (jx[i] * p.dx + jy[i] * p.dy);
                }
            }
            A[0] += 1.0e-6; A[3] += 1.0e-6; A[5] += 1.0e-4;       // a roll that hardly shows stays small
            const double a00 = A[0], a01 = A[1], a02 = A[2], a11 = A[3], a12 = A[4], a22 = A[5];
            const double c0 = a11 * a22 - a12 * a12, c1 = a02 * a12 - a01 * a22, c2 = a01 * a12 - a02 * a11, det = a00 * c0 + a01 * c1 + a02 * c2;
            if (std::abs (det) < 1.0e-18) break;
            const double x = (c0 * B[0] + c1 * B[1] + c2 * B[2]) / det;
            const double y = (c1 * B[0] + (a00 * a22 - a02 * a02) * B[1] + (a01 * a02 - a00 * a12) * B[2]) / det;
            const double z = (c2 * B[0] + (a01 * a02 - a00 * a12) * B[1] + (a00 * a11 - a01 * a01) * B[2]) / det;
            t = Turn::about ((float) x, (float) y, (float) z).after (t);
        }
        c.turn = t;
        // What agrees in the end. A place that was noted in several lights counts once
        bool seen[40] = {};
        double sum = 0.0;
        std::vector<char> taken (b->size(), 0);
        for (const auto& m : *a)
        {
            float x, y;
            if (! t.move (m.x, m.y, f, x, y)) continue;
            if (std::abs (x) < 0.47f && std::abs (y) < 0.25f) ++c.visible;
            int least = kLoose; const Mark* k = nullptr;
            for (const auto& q : *b)
                if (std::abs (q.x - x) < kNear && std::abs (q.y - y) < kNear) { const int d = farApart (m, q); if (d < least) { least = d; k = &q; } }
            if (k == nullptr || taken[(size_t) (k - b->data())]) continue;
            taken[(size_t) (k - b->data())] = 1;
            ++c.agree;
            if ((k->x - x) * (k->x - x) + (k->y - y) * (k->y - y) < kNear * kNear / 9.0f) ++c.tight;
            sum += (k->x - x) * (k->x - x) + (k->y - y) * (k->y - y);
            const int i = std::clamp ((int) ((k->x + 0.5f) * 8.0f), 0, 7), j = std::clamp ((int) ((k->y + 0.3f) * 5.0f / 0.6f), 0, 4);
            seen[j * 8 + i] = true;
        }
        for (bool v : seen) c.fields += v ? 1 : 0;
        c.rms = c.agree > 0 ? 1000.0f * (float) std::sqrt (sum / c.agree) : 0.0f;
        return c;
    }
};
} // namespace room
} // namespace xtc
