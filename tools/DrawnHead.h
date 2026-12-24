#pragma once

// A head for the tests, drawn from where it is in the room and how it is turned, so that the right answer is known: skull,
// cheeks, lips, nose, hair and ears are ellipsoids (cm, about the middle between the ears; x to the right in the picture, y down,
// z towards the webcam) with eyes, brows and a mouth painted on. The sizes are those of a common man's head.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

struct DrawnHead
{
    float x = 0.0f, y = 0.0f, away = 60.0f;       // cm from the webcam: + = to the listener's right (left in the picture), + = down
    float yaw = 0.0f, nod = 0.0f, roll = 0.0f;    // deg: + = turned to the listener's right, looking down, tilted clockwise in the picture
    float deep = 1.0f;                            // not all faces are equally deep from the ears to the nose

    static constexpr float kView = 1.498f;        // width of the picture over the distance, as the tracker takes it

    struct Box { float x, y, w, h; };             // upper left corner and size, parts of the picture
    struct Vec { float x, y, z; };

    // What a face detector says: high boxes, or low ones with the same lower edge
    Box box (float width, float height, bool low = false) const
    {
        const Vec   m  = Turn (*this).toView ({ 0.0f, 1.05f, 5.0f });
        const float mx = 0.5f + (m.x - x) / ((away - m.z) * kView), my = 0.5f + (m.y + y) / ((away - m.z) * kView) * width / height;
        const float w  = 16.4f / (away * kView), whole = 1.28f * w * width / height, h = low ? 0.69f * whole : whole;
        return { mx - 0.5f * w, my + 0.5f * whole - h, w, h };
    }

    bool facesTheCamera() const { return std::abs (yaw) < 40.0f && std::abs (nod) < 25.0f; }

    void draw (std::vector<uint8_t>& img, int width, int height) const
    {
        static const Part parts[] = {
            { { 0.0f, 1.0f, 0.0f }, { 7.3f, 11.0f, 9.5f }, Skin }, { { -2.6f, 1.5f, 0.0f }, { 4.9f, 10.0f, 8.8f }, Skin }, { { 2.6f, 1.5f, 0.0f }, { 4.9f, 10.0f, 8.8f }, Skin },
            { { 0.0f, 6.0f, 4.6f }, { 3.0f, 2.6f, 5.2f }, Skin }, { { 0.0f, 1.5f, 9.1f }, { 1.45f, 2.7f, 2.3f }, Nose }, { { 0.0f, -2.0f, -0.8f }, { 8.4f, 10.8f, 10.0f }, Hair },
            { { -7.8f, 0.6f, -0.4f }, { 0.9f, 3.1f, 1.8f }, Ear }, { { 7.8f, 0.6f, -0.4f }, { 0.9f, 3.1f, 1.8f }, Ear } };
        const float f = (float) width / kView, cx = 0.5f * (float) width - x / away * f, cy = 0.5f * (float) height + y / away * f, r = 14.0f / away * f;
        const Turn  turn (*this);
        const Vec   eye = turn.toHead ({ x, -y, away }), front = turn.toHead ({ 0.15f, -0.10f, 0.98f }), top = turn.toHead ({ 0.0f, -0.94f, 0.33f });
        for (int py = std::max (0, (int) (cy - r)); py < std::min (height, (int) (cy + r) + 1); ++py)
            for (int px = std::max (0, (int) (cx - r)); px < std::min (width, (int) (cx + r) + 1); ++px)
            {
                const Vec d = turn.toHead ({ ((float) px + 0.5f - 0.5f * (float) width) / f, ((float) py + 0.5f - 0.5f * (float) height) / f, -1.0f });
                float nearest = 1.0e9f, shade = -1.0f;
                for (Part part : parts)
                {
                    part.at.z *= deep; part.size.z *= deep;
                    const Vec   q { (eye.x - part.at.x) / part.size.x, (eye.y - part.at.y) / part.size.y, (eye.z - part.at.z) / part.size.z };
                    const Vec   e { d.x / part.size.x, d.y / part.size.y, d.z / part.size.z };
                    const float a = dot (e, e), b = dot (q, e), inside = b * b - a * (dot (q, q) - 1.0f);
                    if (inside < 0.0f) continue;
                    const float t = (-b - std::sqrt (inside)) / a;
                    if (t <= 0.0f || t >= nearest) continue;
                    const Vec p { eye.x + t * d.x, eye.y + t * d.y, eye.z + t * d.z };
                    if (part.kind == Hair && p.y > -5.4f + 0.35f * std::sin (2.0f * p.x) && (p.z > 3.2f * deep || p.y > 2.0f) && p.z > -1.5f) continue;
                    nearest = t;
                    Vec n { (q.x + t * e.x) / part.size.x, (q.y + t * e.y) / part.size.y, (q.z + t * e.z) / part.size.z };
                    const float l = 1.0f / std::sqrt (dot (n, n));
                    const float colour = part.kind == Skin ? skin (p.x, p.y) : part.kind == Nose ? nose (p.x, p.y) : part.kind == Hair ? 0.045f : 0.44f;
                    shade = colour * (0.45f + 0.55f * l * std::max (0.0f, dot (n, front)) + 0.30f * l * std::max (0.0f, dot (n, top)));
                }
                if (shade >= 0.0f)
                    img[(size_t) py * (size_t) width + (size_t) px] = (uint8_t) std::clamp ((int) (16.5f + 219.0f * std::pow (0.9f * shade, 0.45f)), 0, 255);
            }
    }

private:
    enum Kind { Skin, Nose, Hair, Ear };
    struct Part { Vec at, size; Kind kind; };

    static float dot (const Vec& a, const Vec& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

    struct Turn
    {
        float cy, sy, cn, sn, cr, sr;
        explicit Turn (const DrawnHead& h)
        {
            constexpr float k = 0.01745329f;
            cy = std::cos (k * h.yaw);  sy = std::sin (k * h.yaw);
            cn = std::cos (k * h.nod);  sn = std::sin (k * h.nod);
            cr = std::cos (k * h.roll); sr = std::sin (k * h.roll);
        }
        // From directions as the webcam sees them (z towards it) to those of the head, and back
        Vec toHead (const Vec& v) const
        {
            const float x2 = v.x * cr + v.y * sr, y1 = v.y * cr - v.x * sr, z1 = v.z * cy - x2 * sy;
            return { x2 * cy + v.z * sy, y1 * cn - z1 * sn, y1 * sn + z1 * cn };
        }
        Vec toView (const Vec& v) const
        {
            const float y1 = v.y * cn + v.z * sn, z1 = v.z * cn - v.y * sn, x2 = v.x * cy - z1 * sy;
            return { x2 * cr - y1 * sr, x2 * sr + y1 * cr, v.x * sy + z1 * cy };
        }
    };

    static float spot (float x, float y, float x0, float y0, float a, float b)       // 1 in an ellipse, 0 outside, with a soft edge
    {
        return 1.0f / (1.0f + std::exp (9.0f * (std::hypot ((x - x0) / a, (y - y0) / b) - 1.0f)));
    }
    static float skin (float x, float y)
    {
        float c = 0.50f;
        for (const float s : { -1.0f, 1.0f })
        {
            c += (0.62f - c) * spot (x, y, 3.20f * s, -1.40f, 1.45f, 0.55f);          // white of the eye, iris, lashes, brow
            c += (0.05f - c) * spot (x, y, 3.15f * s, -1.40f, 0.62f, 0.60f);
            c += (0.10f - c) * spot (x, y, 3.20f * s, -1.95f, 1.50f, 0.22f);
            c += (0.08f - c) * spot (x, y, 3.40f * s, -3.70f, 2.20f, 0.38f) * 0.85f;
        }
        c += (0.24f - c) * spot (x, y, 0.0f, 6.0f, 2.5f, 0.62f) * 0.8f;               // lips
        c += (0.10f - c) * spot (x, y, 0.0f, 6.0f, 2.3f, 0.16f) * 0.8f;
        return c;
    }
    static float nose (float x, float y)
    {
        float c = 0.52f;
        for (const float s : { -1.0f, 1.0f }) c += (0.10f - c) * spot (x, y, 0.75f * s, 3.75f, 0.45f, 0.35f) * 0.8f;
        return c;
    }
};
