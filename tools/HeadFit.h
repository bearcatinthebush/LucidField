#pragma once

// Where a head is and how far it is turned, from the picture of its face that was taken at the zero point: the picture is put
// onto a common head, and that head is moved until it shows what the camera sees now. When a head turns, the nose moves more
// than the cheeks. That tells the turn from inside the face, whatever hair, ears, chairs or lamps are around it.

#include <emmintrin.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

// One way for the zero picture to lie in a picture of the camera
struct PictureFit
{
    float cx = 0.0f, cy = 0.0f, w = 0.0f;    // middle of the features (points) and width of the face
    float rollRad = 0.0f, shape = 1.0f;      // tilt, height to width of the face
    float like    = -1.0f;                   // likeness, -1 ... 1
    float turnRad = 0.0f, nodRad = 0.0f;     // turned to the listener's right (the features go to the left), nodded down
    float upperLike       = -1.0f;           // v1.13.2: rigid upper-face likeness bound directly to this fit
    float upperScaleRatio = 1.0f;            // v1.13.2: rigid upper-face scale / w bound directly to this fit
    bool  lowerOccluded   = false;           // v1.13.2: lower-face occlusion flag bound directly to this fit
};

class HeadFit
{
public:
    static constexpr int   kW = 48, kH = 36;       // the zero picture: -0.42 ... 0.42 face widths by -0.30 ... 0.28 face heights
    static constexpr float kFaceDepth = 0.54f;     // mean features-to-ear-axis depth (face widths)
    static constexpr float kBoxShape  = 1.28f;     // height to width of a detector's high box

    float faceDepth() const noexcept { return kFaceDepth * depthScale; }
    float getDepthScale() const noexcept { return depthScale; }
    bool  lastLowerOccluded() const noexcept { return lowerOccluded; }
    float lastUpperLikeness() const noexcept { return upperLike; }
    float lastUpperScaleRatio() const noexcept { return upperScaleRatio; }

    void setDepthScale (float s)
    {
        s = std::clamp (s, 0.70f, 1.35f);
        if (std::abs (s - depthScale) < 0.005f) return;
        depthScale = s;
        if (! zero.empty())
            makePoints (highOfZero > 0.0f ? highOfZero : 1.2f);
    }

    // Solves personal 3D face depth / ear-pivot scale from acoustic vs optical lateral offsets at rotated poses
    // (e.g. Yaw-L and Yaw-R during 8-pose measurement where acoustic ITD measures true interaural midpoint to ~0.15 cm).
    // Returns updated depthScale clamped to [0.72, 1.32]. Odd-symmetric in sin(yaw), so constant DC offsets cancel.
    static float calibrateDepthScaleFromTurns (float currentScale,
                                               const float* xOptCm, const float* xAcousticCm,
                                               const float* yawRad, int count,
                                               float faceWidthCm = 16.4f) noexcept
    {
        double sL = 0.0, sE = 0.0, sLL = 0.0, sLE = 0.0;
        int used = 0;
        bool hasPos = false, hasNeg = false;
        for (int i = 0; i < count; ++i)
        {
            if (std::abs (yawRad[i]) < 0.14f) continue;   // require >= 8 deg turn for strong lever arm
            const double lever = (double) kFaceDepth * std::sin ((double) yawRad[i]) * (double) faceWidthCm;
            const double err   = (double) xOptCm[i] - (double) xAcousticCm[i];
            sL  += lever;
            sE  += err;
            sLL += lever * lever;
            sLE += lever * err;
            ++used;
            if (yawRad[i] > 0.0f) hasPos = true; else hasNeg = true;
        }
        double num = sLE, den = sLL;
        if (used >= 2 && hasPos && hasNeg)
        {
            // Remove constant DC lateral bias so residual zero offset cancels cleanly
            const double mL = sL / (double) used, mE = sE / (double) used;
            num = sLE - (double) used * mL * mE;
            den = sLL - (double) used * mL * mL;
        }
        if (den < 1.5) return std::clamp (currentScale, 0.80f, 1.22f);
        // 39-1: Ridge regularization (+6.0 cm^2) + 15% anatomical prior shrinkage prevents 2-point floor/ceiling slams
        const double baseScale = (currentScale <= 0.725f || currentScale >= 1.315f) ? 1.0 : (double) currentScale;
        const double delta = std::clamp (num / (den + 6.0), -0.22, 0.22);
        return std::clamp ((float) (0.85 * (baseScale + delta) + 0.15 * 1.0), 0.80f, 1.22f);
    }

    // Place of the head (interaural midpoint between the ears) in window pixels when the head is only moved,
    // removing 3D facial-surface parallax across yaw (turnRad), pitch (nodRad), and tilt (rollRad).
    // Note: ux0 excludes `middle` so roll==0 stays bit-identical to `f.cx + (faceDepth()*(sin(turn+front)*cos(nod)-sin(front)) - middle)*f.w`.
    float headX (const PictureFit& f, float shapeOfPoint = 1.0f) const noexcept
    {
        const float fd  = faceDepth();
        const float c   = std::cos (f.rollRad), s = std::sin (f.rollRad);
        const float ux  = -fd * std::sin (f.turnRad + front) * std::cos (f.nodRad) + middle;
        const float uy  = +fd * std::sin (f.nodRad) / std::max (0.25f, shapeOfPoint);
        const float ux0 = -fd * std::sin (front);
        return f.cx - ((ux * c - uy * s) - ux0) * f.w;
    }

    float headY (const PictureFit& f, float shapeOfPoint = 1.0f) const noexcept
    {
        const float fd = faceDepth();
        const float c  = std::cos (f.rollRad), s = std::sin (f.rollRad);
        const float ux = -fd * std::sin (f.turnRad + front) * std::cos (f.nodRad) + middle;
        const float uy = +fd * std::sin (f.nodRad) / std::max (0.25f, shapeOfPoint);
        return f.cy - (ux * s + uy * c) * f.w;
    }

    // How far the face in the picture was turned from the webcam when it was taken (rad): it is laid onto a head turned like that.
    // Taken for a face seen from the front, one that was turned by 12 deg made every nod of 15 deg a turn of 8 (drawn head)
    void setFront (float turnRad)
    {
        turnRad = std::clamp (turnRad, -0.6f, 0.6f);
        if (zero.empty() || std::abs (turnRad - front) < 0.02f) return;
        front = turnRad;
        makePoints (highOfZero > 0.0f ? highOfZero : 1.2f);
    }

    float frontOfPicture() const noexcept { return front; }

    // Where the middle of the face lies in the zero picture (face widths from its centre, + = to the right)
    float middleInZero() const noexcept { return middle; }

    // The zero picture shows no face: what looked like its middle says nothing
    void forgetMiddle()
    {
        if (middle == 0.0f || zero.empty()) return;
        middle = 0.0f;
        makePoints (highOfZero > 0.0f ? highOfZero : 1.2f);
    }

    // high: height to width of the face the zero picture was taken from, 0: not known. true: it is another picture than before
    bool setZeroPicture (const float* picture, float high)
    {
        if (high == highOfZero && ! zero.empty() && std::memcmp (zero.data(), picture, zero.size() * sizeof (float)) == 0)
            return false;
        zero.assign (picture, picture + kW * kH);
        highOfZero = high;
        front      = 0.0f;
        middle     = findMiddle (zero);
        makePoints (high > 0.0f ? high : 1.2f);
        return true;
    }

    // Any other picture of a face, cut out around its middle by cut()
    void setPicture (const std::vector<float>& picture, float high, float turnRad = 0.0f)
    {
        zero       = picture;
        highOfZero = high;
        middle     = 0.0f;
        front      = std::clamp (turnRad, -0.6f, 0.6f);
        makePoints (high);
    }

    // Cuts a face out of a picture: f.cx, f.cy its middle, f.shape its height to width in points. false: nothing but a blank wall
    static bool cut (const uint8_t* img, int width, int height, const PictureFit& f, std::vector<float>& out)
    {
        const float c = std::cos (f.rollRad), s = std::sin (f.rollRad);
        double sum = 0.0, sum2 = 0.0;
        out.resize ((size_t) (kW * kH));
        for (int j = 0; j < kH; ++j)
            for (int i = 0; i < kW; ++i)
            {
                const float dx = f.w * (-0.42f + 0.84f * ((float) i / (float) (kW - 1))), dy = f.w * f.shape * (-0.30f + 0.58f * ((float) j / (float) (kH - 1)));
                const float x  = std::clamp (f.cx + dx * c - dy * s, 0.0f, (float) (width - 1) - 1.0e-3f);
                const float y  = std::clamp (f.cy + dx * s + dy * c, 0.0f, (float) (height - 1) - 1.0e-3f);
                const uint8_t* a = img + (int) y * width + (int) x;
                const float fx = x - std::floor (x), fy = y - std::floor (y);
                const float v  = (1.0f - fy) * ((1.0f - fx) * (float) a[0] + fx * (float) a[1]) + fy * ((1.0f - fx) * (float) a[width] + fx * (float) a[width + 1]);
                out[(size_t) (j * kW + i)] = v;
                sum  += v;
                sum2 += (double) v * v;
            }
        const double mean = sum / (kW * kH), var = sum2 / (kW * kH) - mean * mean;
        if (var < 12.0)
            return false;
        for (float& v : out) v = (float) ((v - mean) / std::sqrt (var));
        return true;
    }

    // How far a face is turned away from the camera, from its picture alone. In the mirror a face that is turned to one side is
    // turned to the other, so a face and its mirror image lie twice the turn apart, whatever the zero picture is like.
    // at: where the face is, as for cut(). Out come its upright middle and tilt, the turn (turnRad) and how like the two are.
    PictureFit againstMirror (const uint8_t* img, const uint8_t* mirrored, int width, int height, float shapeOfPoint, float nearnessOfFace, PictureFit at)
    {
        const float last = (float) (width - 1);
        std::vector<float> face;
        at.like = -1.0f;
        PictureFit laid;
        for (int pass = 0; pass < 2; ++pass)
        {
            if (! cut (img, width, height, at, face))
                return at;
            setPicture (face, at.shape * shapeOfPoint, pass == 0 ? 0.0f : -0.5f * laid.turnRad);
            setCameraPicture (mirrored, width, height, shapeOfPoint, nearnessOfFace);
            PictureFit best;
            if (pass == 0)
            {
                for (const float turn : { -0.4f, 0.0f, 0.4f })
                {
                    PictureFit first;
                    for (const float tilt : { -0.28f, 0.0f, 0.28f })
                        for (int d = -2; d <= 2; ++d)
                        {
                            PictureFit f { last - at.cx + 0.09f * (float) d * at.w, at.cy, at.w, tilt - at.rollRad, at.shape, -1.0f, turn };
                            f.like = read<1> (f);
                            if (f.like > first.like) first = f;
                        }
                    if (first.like > 0.05f)
                        first = refine (first, 14);
                    if (first.like - 0.1f * std::abs (first.turnRad) > best.like - 0.1f * std::abs (best.turnRad)) best = first;
                }
            }
            else
                best = refine ({ last - at.cx, at.cy, at.w, -at.rollRad, at.shape, -1.0f, laid.turnRad }, 14);
            if (best.like < 0.10f)
                return at;
            laid       = best;
            at.cx      = 0.5f * (at.cx + last - best.cx);
            at.cy      = 0.5f * (at.cy + best.cy);
            at.rollRad = 0.5f * (at.rollRad - best.rollRad);
        }
        at.turnRad = -0.5f * laid.turnRad;
        at.nodRad  = laid.nodRad;      // 0 for a face that was cut out well
        at.like    = laid.like;
        return at;
    }

    // shapeOfPoint: height to width of a point, in pixels of the camera. nearnessOfFace: width of the face over its distance
    void setCameraPicture (const uint8_t* picture, int width, int height, float shapeOfPoint, float nearnessOfFace) noexcept
    {
        img = picture; imgW = width; imgH = height; pointShape = shapeOfPoint; nearness = nearnessOfFace;
    }

    // Moves the head until it shows what the camera sees (Gauss-Newton; what does not fit, a hand or a reflection, counts less)
    PictureFit refine (PictureFit f, int steps) noexcept
    {
        const bool  known = highOfZero > 0.0f;
        const float shape = known ? highOfZero / pointShape : 1.05f;
        f.like = read<3> (f);
        PictureFit best = f;
        for (int step = 0; step < steps && f.like > 0.05f; ++step)
        {
            double move[U];
            // The height is held fast as long as the head does not nod, and set the freer the more it does. Somebody who leans back
            // presses the zero with the face raised. That picture is then not quite in its place on the common head, and with the
            // height held fast the error went into the turn and the distance: 9 deg and 12 cm when the listener sat up again
            // (2026-12-24). With the height always free it is the distance that suffers in every turn.
            solve (f, shape, known ? 0.03 + std::max (0.0, std::abs ((double) f.nodRad) - 0.08) : 0.30, move);
            const float most = 0.08f * f.w;
            auto by = [&] (int i, float limit) { return std::clamp ((float) move[i], -limit, limit); };
            const float x = by (X, most), y = by (Y, most), size = by (SIZE, most), tilt = by (TILT, 0.12f), high = by (SHAPE, 0.10f),
                        turn = by (TURN, 0.20f), nod = by (NOD, 0.15f);
            f.cx += x;
            f.cy += y;
            f.w       = std::clamp (f.w + size, 14.0f, 200.0f);
            f.rollRad = std::clamp (f.rollRad + tilt, -0.45f, 0.45f);
            f.shape   = std::clamp (f.shape + high, 0.60f, 1.60f);
            f.turnRad = std::clamp (f.turnRad + turn, -0.95f - front, 0.95f - front);
            f.nodRad  = std::clamp (f.nodRad + nod, -0.60f, 0.60f);
            f.like    = read<3> (f);
            if (f.like >= best.like - 0.002f)
                best = f;
            if (std::abs (x) + std::abs (y) + std::abs (size) + 0.5f * f.w * (std::abs (tilt) + std::abs (high) + std::abs (turn) + std::abs (nod)) < 0.03f)
                break;
        }
        // 37-4b: If the last step was rejected, restore read3[]/seen[]/upperLike/lowerOccluded to `best`
        if (best.cx != f.cx || best.cy != f.cy || best.w != f.w || best.shape != f.shape
            || best.turnRad != f.turnRad || best.nodRad != f.nodRad || best.rollRad != f.rollRad)
        {
            best.like = read<3> (best);
        }
        upperScaleRatio      = computeUpperScaleRatio (best);
        best.upperLike       = upperLike;
        best.lowerOccluded   = lowerOccluded;
        best.upperScaleRatio = upperScaleRatio;
        return best;
    }

    // The best way to lie around the place where a detector has found the face, for a head turned about this much.
    // reach: steps of 7 % of the width in all directions
    PictureFit aroundBox (float x, float y, float w, float high, float turn, int reach) noexcept
    {
        PictureFit best;
        for (const float size : { 0.95f, 1.05f })
            for (int a = -reach; a <= reach; ++a)
                for (int b = -reach; b <= reach; ++b)
                {
                    PictureFit f { x + w * (0.07f * (float) b - 0.2f * std::sin (turn + front)), y + 0.07f * w * (float) a, w * size, 0.0f, high, -1.0f, turn };
                    f.like = read<1> (f);
                    if (f.like > best.like) best = f;
                }
        return best.like > 0.15f ? refine (best, 12) : best;
    }

    // The common head: how far in front of the line between the ears its skin lies at a place in the face (all in face widths,
    // 17 cm; y + = down, the eyes 1.4 cm above 0 and the lips 6 cm below it). From the mean sizes of men's faces:
    // ears to brow 9.9 cm, to the tip of the nose 12, to the lips 10.3, to the outer corners of the eyes 7.4. Another face makes
    // the turn up to a third larger or smaller, never the other way round.
    static float depth (float x, float y) noexcept
    {
        x = 17.0f * std::abs (x);
        y *= 17.0f;
        auto bump = [] (float a, float b) { return std::exp (-a * a - b * b); };
        const float front = 10.0f * std::sqrt (std::max (0.05f, 1.0f - std::pow (x / 7.5f, 2.2f))) - 0.012f * (y - 1.0f) * (y - 1.0f);
        const float ridge = std::clamp ((y + 1.5f) / 4.5f, 0.0f, 1.0f) * std::clamp ((3.9f - y) / 0.9f, 0.0f, 1.0f);
        return (front + 2.2f * ridge * bump (x / 1.25f, 0.0f) - bump ((x - 2.6f) / 1.7f, (y + 1.4f) / 1.2f)
                + 0.5f * bump (x / 2.2f, (y - 6.0f) / 1.8f)) / 17.0f;
    }

private:
    static constexpr int kEdge = 2;                // columns left out on each side: there is hair as often as skin
    static constexpr int kRow  = kW - 2 * kEdge, kN = kRow * kH;
    static constexpr int kBlur = 5;                // points
    static constexpr int kAcross = 93;             // places across the head, a hundredth of its width apart
    enum { X, Y, SIZE, TILT, SHAPE, TURN, NOD, GAIN, U };

    struct Point { float u, v, z, was, nx, ny, nz, shade; };   // place, depth against kFaceDepth and towards the camera in the picture, direction of the skin, the picture
    std::vector<Point>  points;
    std::vector<__m128> read3, soft, half;         // per point {1, zero picture, camera, -} {x, y, size, tilt} {shape, turn, nod, -gain}
    std::vector<float>  seen, off, sorted;
    std::vector<float>  zero;
    float  highOfZero = 0.0f, middle = 0.0f, front = 0.0f;
    float  depthScale = 1.0f;
    float  upperLike  = -1.0f;
    float  upperScaleRatio = 1.0f;
    bool   lowerOccluded = false;
    double sumTT = 0.0, sumVT = 0.0, sumTTU = 0.0, sumVTU = 0.0, sumSeen = 0.0;

    const uint8_t* img = nullptr;
    int   imgW = 0, imgH = 0;
    float pointShape = 1.0f, nearness = 0.0f;

    // The upright line about which the picture is most like its mirror image. The pictures of older versions were centred on the
    // outline of the head, up to a tenth of a face beside its middle, and a nose looked for in the wrong place makes every turn a
    // wrong one: 20 deg were read as 32, with 13 cm of distance (drawn head, 2026-12-24). Only what changes from top to bottom is
    // compared, brows, eyes, the end of the nose, lips, and by its form, not its strength: light from one side changes neither.
    static float findMiddle (const std::vector<float>& picture)
    {
        std::vector<float> fine (picture.size()), strength;
        for (int j = 0; j < kH; ++j)
            for (int i = 0; i < kW; ++i)
                fine[(size_t) (j * kW + i)] = picture[(size_t) (std::min (kH - 1, j + 1) * kW + i)] - picture[(size_t) (std::max (0, j - 1) * kW + i)];
        for (const float v : fine) strength.push_back (v * v);
        std::vector<float> line;
        auto smooth = [&] (int count, int length, int step, int next)      // the mean of kBlur points on both sides
        {
            for (int a = 0; a < count; ++a)
            {
                line.clear();
                for (int i = 0; i < length; ++i) line.push_back (strength[(size_t) (a * next + i * step)]);
                for (int i = 0; i < length; ++i)
                {
                    const int from = std::max (0, i - kBlur), to = std::min (length - 1, i + kBlur);
                    float sum = 0.0f;
                    for (int q = from; q <= to; ++q) sum += line[(size_t) q];
                    strength[(size_t) (a * next + i * step)] = sum / (float) (to - from + 1);
                }
            }
        };
        for (int pass = 0; pass < 2; ++pass)
        {
            smooth (kH, kW, 1, kW);
            smooth (kW, kH, kW, 1);
        }
        for (size_t i = 0; i < fine.size(); ++i) fine[i] /= std::sqrt (strength[i] + 0.004f);

        constexpr int kSteps = 44;                 // a quarter of a column each, 0.2 face widths to both sides
        float like[2 * kSteps + 1] = {}, best = 0.0f, elsewhere = 0.0f;
        int   at = 0;
        for (int s = -kSteps; s <= kSteps; ++s)
        {
            float& l = like[s + kSteps];
            for (const float tilt : { -0.10f, -0.05f, 0.0f, 0.05f, 0.10f })
            {
                float ab = 0.0f, aa = 1.0e-9f, bb = 1.0e-9f;
                for (int j = 0; j < kH; ++j)
                {
                    const float* row   = &fine[(size_t) (j * kW)];
                    const float  twice = 2.0f * (0.5f * (float) (kW - 1) + 0.25f * (float) s + tilt * ((float) j - 0.5f * (float) (kH - 1)));
                    for (int i = kEdge; i < kW - kEdge; ++i)
                    {
                        const float m = twice - (float) i;
                        if (m < (float) kEdge || m > (float) (kW - kEdge - 1) - 0.001f) continue;
                        const int   q = (int) m;
                        const float b = row[q] + (m - (float) q) * (row[q + 1] - row[q]);
                        ab += row[i] * b;
                        aa += row[i] * row[i];
                        bb += b * b;
                    }
                }
                l = std::max (l, ab / std::sqrt (aa * bb));
            }
            if (l > best) { best = l; at = s; }
        }
        for (int s = -kSteps; s <= kSteps; ++s)
            if (std::abs (s - at) > 16) elsewhere = std::max (elsewhere, like[s + kSteps]);
        return best > 0.50f && best > elsewhere + 0.04f ? 0.25f * (float) at * 0.84f / (float) (kW - 1) : 0.0f;
    }

    void makePoints (float high)
    {
        points.clear();
        const float cf = std::cos (front), sf = std::sin (front);
        float skin[kAcross];
        for (int j = 0; j < kH; ++j)
        {
            // The low boxes have the same lower edge as the high ones. In the high ones the eyes are 2.5 cm above the middle and
            // the lips 4.7 cm below it (zero picture of the listener, 2026-12-24)
            const float v = -0.30f + 0.58f * ((float) j / (float) (kH - 1)), y = v * high + 0.5f * (kBoxShape - high) + 0.065f, e = 0.02f;
            const auto  place = [] (int n) { return 0.01f * (float) (n - kAcross / 2); };
            if (front != 0.0f)
                for (int n = 0; n < kAcross; ++n) skin[n] = (depth (place (n), y) - kFaceDepth) * depthScale;
            for (int i = kEdge; i < kW - kEdge; ++i)
            {
                const float seenAt = -0.42f + 0.84f * ((float) i / (float) (kW - 1)) - middle;
                float u = seenAt;
                bool  hit = true;
                if (front != 0.0f)
                {
                    // Of the places on the turned head that lie behind this point of the picture the nearest is the one that is seen
                    float nearest = -1.0e9f;
                    hit = false;
                    for (int n = 0; n + 1 < kAcross; ++n)
                    {
                        const float a = place (n) * cf - skin[n] * sf - seenAt, b = place (n + 1) * cf - skin[n + 1] * sf - seenAt;
                        if ((a > 0.0f) == (b > 0.0f)) continue;
                        const float s = a / (a - b), x = place (n) + 0.01f * s, closer = x * sf + (skin[n] + s * (skin[n + 1] - skin[n])) * cf;
                        if (closer > nearest) { nearest = closer; u = x; hit = true; }
                    }
                }
                const float z  = (depth (u, y) - kFaceDepth) * depthScale;
                const float dx = (depth (u + e, y) - depth (u - e, y)) / (2.0f * e) * depthScale;
                const float dy = (depth (u, y + e) - depth (u, y - e)) / (2.0f * e) * depthScale;
                const float l  = 1.0f / std::sqrt (1.0f + dx * dx + dy * dy);
                points.push_back ({ u, v, z, u * sf + z * cf, -dx * l, -dy * l, l, zero[(size_t) (j * kW + i)] });
                if (std::abs (u) > 0.40f || ! hit)
                    points.back().nx = points.back().ny = points.back().nz = 0.0f;     // hair, an ear or the wall: never counts
            }
        }
        read3.resize (3 * kN); soft.resize (3 * kN); half.resize (3 * kN);
        seen.resize (kN); off.resize (kN); sorted.resize (kN);
    }

    // Reads the camera's picture where the points of the head lie. R = 3: also how it changes along each way to move.
    // The light on a face stays where it is while the face turns under it, so the mean of the surroundings (some 3 cm) is taken
    // away from everything. Returns the likeness.
    template <int R> float read (const PictureFit& f) noexcept
    {
        const float c = std::cos (f.rollRad), s = std::sin (f.rollRad), ct = std::cos (f.turnRad + front), st = std::sin (f.turnRad + front),
                    cn = std::cos (f.nodRad), sn = std::sin (f.nodRad), perShape = 1.0f / pointShape;
        const float right = (float) (imgW - 3) - 1.0e-3f, bottom = (float) (imgH - 3) - 1.0e-3f;
        double n = 0.0;
        int nVisible = 0, nSpec = 0;
        uint8_t specMask[kN];
        for (int k = 0; k < kN; ++k)
        {
            const Point& q  = points[(size_t) k];
            const float  y0 = q.v * f.shape;
            const float  y1 = y0 * cn + q.z * sn * perShape, z1 = -y0 * pointShape * sn + q.z * cn;
            const float  x2 = q.u * ct - z1 * st, z2 = q.u * st + z1 * ct;
            const float  p  = std::max (0.25f * f.w, f.w * (1.0f + nearness * (z2 - q.was)));     // what comes closer to the camera grows
            const float  x  = p * (x2 * c - y1 * s), y = p * (x2 * s + y1 * c);
            const float  facing = q.nx * st + (q.nz * cn - q.ny * sn) * ct;    // 0 and less: turned away from the camera
            float wt = std::clamp ((facing - 0.08f) * 4.0f, 0.0f, 1.0f);

            const float    px = std::clamp (f.cx + x, 1.0f, right), py = std::clamp (f.cy + y, 1.0f, bottom);
            const int      ix = (int) px, iy = (int) py;
            const float    fx = px - (float) ix, fy = py - (float) iy, gx = 1.0f - fx, gy = 1.0f - fy;
            const uint8_t* a = img + iy * imgW + ix;
            const uint8_t* b = a + imgW;
            const uint8_t* up = a - imgW;
            const uint8_t* dn = b + imgW;
            const float    value = gy * (gx * (float) a[0] + fx * (float) a[1]) + fy * (gx * (float) b[0] + fx * (float) b[1]);

            // Specular eyeglass glare detection (monitor/lamp reflections saturate luma >= 246 and corrupt local blur/gradients).
            // Mask pixel + immediate 4-neighbor gradient ring whenever localized (< 45% of face); overexposed rooms fall back safely.
            const bool isSpec = (a[0] >= 246 || a[1] >= 246 || b[0] >= 246 || b[1] >= 246
                              || a[-1] >= 246 || a[2] >= 246 || b[-1] >= 246 || b[2] >= 246
                              || up[0] >= 246 || up[1] >= 246 || dn[0] >= 246 || dn[1] >= 246);
            specMask[k] = isSpec ? 1u : 0u;
            if (wt > 0.1f) { ++nVisible; if (isSpec) ++nSpec; }
            seen[(size_t) k] = wt;
            n += wt;

            __m128* out = &read3[(size_t) (R * k)];
            out[0] = _mm_setr_ps (1.0f, q.shade, value, 0.0f);
            if constexpr (R == 3)
            {
                const float dx = 0.5f * (gy * (gx * (float) (a[1] - a[-1]) + fx * (float) (a[2] - a[0])) + fy * (gx * (float) (b[1] - b[-1]) + fx * (float) (b[2] - b[0])));
                const float dy = 0.5f * (gy * (gx * (float) (b[0] - up[0]) + fx * (float) (b[1] - up[1])) + fy * (gx * (float) (dn[0] - a[0]) + fx * (float) (dn[1] - a[1])));
                const float alongX = p * (dx * c + dy * s), alongY = p * (dy * c - dx * s), grows = dx * x + dy * y;
                const float y1n = -y0 * sn + q.z * cn * perShape, z1n = -y0 * pointShape * cn - q.z * sn;
                out[1] = _mm_setr_ps (dx, dy, grows / f.w, dy * x - dx * y);
                out[2] = _mm_setr_ps (alongY * q.v * cn, -alongX * z2 + f.w * nearness * x2 / p * grows, -alongX * z1n * st + alongY * y1n, -q.shade);
            }
        }
        // Apply localized specular pre-mask BEFORE blur<R>() so monitor reflections on glasses never pollute local mean/gradients!
        if (nSpec > 0 && nVisible > 0 && nSpec * 100 < nVisible * 45)
        {
            n = 0.0;
            for (int k = 0; k < kN; ++k)
            {
                if (specMask[k]) seen[(size_t) k] = 0.0f;
                n += seen[(size_t) k];
            }
        }
        for (int k = 0; k < kN; ++k)
        {
            const __m128 weight = _mm_set1_ps (seen[(size_t) k]);
            for (int r = 0; r < R; ++r)
                soft[(size_t) (R * k + r)] = _mm_mul_ps (weight, read3[(size_t) (R * k + r)]);
        }
        sumSeen = n;
        if (n < 0.28 * kN)
        {
            upperLike = -1.0f;
            lowerOccluded = false;
            sumTT = sumVT = sumTTU = sumVTU = 0.0;
            return -1.0f;
        }
        blur<R>();
        double vv = 0.0, tt = 0.0, vt = 0.0;
        double vvU = 0.0, ttU = 0.0, vtU = 0.0, nU = 0.0;
        double vvL = 0.0, ttL = 0.0, vtL = 0.0, nL = 0.0;
        for (int k = 0; k < kN; ++k)
        {
            const __m128* around = &soft[(size_t) (R * k)];
            const float   mass   = _mm_cvtss_f32 (around[0]);
            const __m128  per    = _mm_set1_ps (mass > 1.0f ? 1.0f / mass : 0.0f);
            __m128* out = &read3[(size_t) (R * k)];
            for (int r = 0; r < R; ++r)
                out[r] = _mm_sub_ps (out[r], _mm_mul_ps (per, around[r]));
            alignas (16) float v[4];
            _mm_store_ps (v, out[0]);
            if (mass <= 1.0f) seen[(size_t) k] = 0.0f;                         // nothing around it to compare with
            const double wt = seen[(size_t) k];
            vv += wt * v[2] * v[2];
            tt += wt * v[1] * v[1];
            vt += wt * v[2] * v[1];
            if (points[(size_t) k].v < -0.02f)
            {
                vvU += wt * v[2] * v[2]; ttU += wt * v[1] * v[1]; vtU += wt * v[2] * v[1]; nU += wt;
            }
            else if (points[(size_t) k].v >= 0.04f)
            {
                vvL += wt * v[2] * v[2]; ttL += wt * v[1] * v[1]; vtL += wt * v[2] * v[1]; nL += wt;
            }
        }
        const float fullLike = (vv > 0.3 * n && tt > 1.0e-3) ? (float) (vt / std::sqrt (vv * tt)) : -1.0f;
        const float uLike    = (nU > 0.10 * kN && vvU > 0.3 * nU && ttU > 1.0e-3) ? (float) (vtU / std::sqrt (vvU * ttU)) : -1.0f;
        const float lLike    = (nL > 0.08 * kN && vvL > 0.3 * nL && ttL > 1.0e-3) ? (float) (vtL / std::sqrt (vvL * ttL)) : -1.0f;
        upperLike     = uLike;
        lowerOccluded = (uLike > 0.70f && lLike < uLike - 0.25f);
        sumTT  = tt;
        sumVT  = vt;
        sumTTU = ttU;
        sumVTU = vtU;
        if (lowerOccluded)
            return std::max (fullLike, 0.90f * uLike);
        return fullLike;
    }

    // Two running sums over 2 kBlur + 1 points in each direction
    template <int R> void blur() noexcept
    {
        constexpr int kLine = R * kRow;
        for (int pass = 0; pass < 2; ++pass)
        {
            for (int j = 0; j < kH; ++j)
            {
                const __m128* in = &soft[(size_t) (j * kLine)];
                __m128* out = &half[(size_t) (j * kLine)];
                for (int r = 0; r < R; ++r)
                {
                    __m128 sum = _mm_setzero_ps();
                    for (int i = 0; i < kBlur; ++i) sum = _mm_add_ps (sum, in[R * i + r]);
                    for (int i = 0; i < kRow; ++i)
                    {
                        if (i + kBlur < kRow)   sum = _mm_add_ps (sum, in[R * (i + kBlur) + r]);
                        if (i - kBlur - 1 >= 0) sum = _mm_sub_ps (sum, in[R * (i - kBlur - 1) + r]);
                        out[R * i + r] = sum;
                    }
                }
            }
            __m128 sum[kLine];
            for (auto& v : sum) v = _mm_setzero_ps();
            auto line = [&] (int j, bool plus)
            {
                const __m128* in = &half[(size_t) (j * kLine)];
                if (plus) for (int i = 0; i < kLine; ++i) sum[i] = _mm_add_ps (sum[i], in[i]);
                else      for (int i = 0; i < kLine; ++i) sum[i] = _mm_sub_ps (sum[i], in[i]);
            };
            for (int j = 0; j < kBlur; ++j) line (j, true);
            for (int j = 0; j < kH; ++j)
            {
                if (j + kBlur < kH)     line (j + kBlur, true);
                if (j - kBlur - 1 >= 0) line (j - kBlur - 1, false);
                std::memcpy (&soft[(size_t) (j * kLine)], sum, sizeof (sum));
            }
        }
    }

    // The step that makes the head read last by read<3> (f) look most like the camera's picture
    void solve (const PictureFit& f, float shape, double shapeMayVary, double* move) noexcept
    {
        const bool  useUpper = lowerOccluded && sumTTU > 1.0e-3;
        const float gain     = (float) (useUpper ? (sumVTU / sumTTU) : (sumVT / std::max (1.0e-3, sumTT)));
        size_t m = 0;
        for (int k = 0; k < kN; ++k)
        {
            alignas (16) float v[4];
            _mm_store_ps (v, read3[(size_t) (3 * k)]);
            off[(size_t) k] = gain * v[1] - v[2];
            if (seen[(size_t) k] > 0.3f && (! useUpper || points[(size_t) k].v < -0.02f))
                sorted[m++] = std::abs (off[(size_t) k]);
        }
        if (m < 8)
        {
            for (int i = 0; i < U; ++i) move[i] = 0.0;
            return;
        }
        std::nth_element (sorted.begin(), sorted.begin() + (ptrdiff_t) (m / 2), sorted.begin() + (ptrdiff_t) m);
        const float perScale = 1.0f / (4.5f * sorted[m / 2] + 1.0e-3f);

        __m128 a[U][2], b[2] = { _mm_setzero_ps(), _mm_setzero_ps() };
        for (auto& row : a) row[0] = row[1] = _mm_setzero_ps();
        double err = 0.0, sumEffSeen = 0.0;
        for (int k = 0; k < kN; ++k)
        {
            const float occW = (useUpper && points[(size_t) k].v >= 0.04f) ? 0.15f : 1.0f;
            const float effSeen = occW * seen[(size_t) k];
            sumEffSeen += (double) effSeen;
            const float r = off[(size_t) k], rel = r * perScale, wt = effSeen / (1.0f + rel * rel);
            const __m128 weight = _mm_set1_ps (wt), c0 = read3[(size_t) (3 * k + 1)], c1 = read3[(size_t) (3 * k + 2)];
            const __m128 w0 = _mm_mul_ps (weight, c0), w1 = _mm_mul_ps (weight, c1), by = _mm_set1_ps (r);
            auto row = [&] (int i, __m128 ci)
            {
                a[i][0] = _mm_add_ps (a[i][0], _mm_mul_ps (ci, c0));
                a[i][1] = _mm_add_ps (a[i][1], _mm_mul_ps (ci, c1));
            };
            row (0, _mm_shuffle_ps (w0, w0, 0x00)); row (1, _mm_shuffle_ps (w0, w0, 0x55)); row (2, _mm_shuffle_ps (w0, w0, 0xaa)); row (3, _mm_shuffle_ps (w0, w0, 0xff));
            row (4, _mm_shuffle_ps (w1, w1, 0x00)); row (5, _mm_shuffle_ps (w1, w1, 0x55)); row (6, _mm_shuffle_ps (w1, w1, 0xaa)); row (7, _mm_shuffle_ps (w1, w1, 0xff));
            b[0] = _mm_add_ps (b[0], _mm_mul_ps (w0, by));
            b[1] = _mm_add_ps (b[1], _mm_mul_ps (w1, by));
            err += (double) wt * r * r;
        }
        double q[U][U + 1];
        for (int i = 0; i < U; ++i)
        {
            alignas (16) float v[8];
            _mm_store_ps (v, a[i][0]);
            _mm_store_ps (v + 4, a[i][1]);
            for (int j = 0; j < U; ++j) q[i][j] = v[j];
        }
        {
            alignas (16) float v[8];
            _mm_store_ps (v, b[0]);
            _mm_store_ps (v + 4, b[1]);
            for (int i = 0; i < U; ++i) q[i][U] = v[i];
        }
        // What is known of heads beforehand. Neighbouring points are alike, so the picture counts for less than its points
        const double var = 12.0 * err / std::max (1.0, sumEffSeen);
        auto hold = [&] (int i, double sigma, double at) { q[i][i] += var / (sigma * sigma); q[i][U] -= var / (sigma * sigma) * at; };
        hold (TILT, 0.26, f.rollRad);
        hold (SHAPE, shapeMayVary, f.shape - shape);
        hold (TURN, 0.60, f.turnRad);
        hold (NOD, 0.25, f.nodRad);
        for (int i = 0; i < U; ++i) q[i][i] = q[i][i] * 1.001 + 1.0e-9;
        for (int i = 0; i < U; ++i)
        {
            const double pivot = q[i][i];
            if (! std::isfinite (pivot) || std::abs (pivot) <= 1.0e-15)
            {
                for (int k = 0; k < U; ++k) move[k] = 0.0;
                return;
            }
            for (int j = i; j <= U; ++j) q[i][j] /= pivot;
            for (int o = 0; o < U; ++o)
                if (o != i)
                {
                    const double g = q[o][i];
                    for (int j = i; j <= U; ++j) q[o][j] -= g * q[i][j];
                }
        }
        for (int i = 0; i < U; ++i) move[i] = std::isfinite (q[i][U]) ? q[i][U] : 0.0;
    }

    // 4-DOF (X, Y, SIZE, GAIN) Cauchy-IRLS rigid upper-face (brows/eyes/upper nose bridge, v < -0.02) scale probe.
    // Reuses the already-computed read3[] Jacobians from the converged refine() step (< 5 us, zero image reads).
    // Returns upperRigidW / f.w (~1.00 on genuine 3D rigid motion; diverges when jaw/mouth/hand warps lower face).
    float computeUpperScaleRatio (const PictureFit& f) noexcept
    {
        if (f.like < 0.45f || f.w < 12.0f || sumSeen < 0.25 * kN)
            return 1.0f;
        double ttU = 0.0, vtU = 0.0, nU = 0.0;
        for (int k = 0; k < kN; ++k)
        {
            if (points[(size_t) k].v >= -0.02f || seen[(size_t) k] <= 0.1f) continue;
            alignas (16) float v[4];
            _mm_store_ps (v, read3[(size_t) (3 * k)]);
            const double wt = seen[(size_t) k];
            ttU += wt * v[1] * v[1];
            vtU += wt * v[2] * v[1];
            nU  += wt;
        }
        if (nU < 0.10 * kN || ttU < 1.0e-3)
            return 1.0f;
        const float gainU = (float) (vtU / ttU);
        size_t m = 0;
        for (int k = 0; k < kN; ++k)
        {
            if (points[(size_t) k].v >= -0.02f || seen[(size_t) k] <= 0.3f) continue;
            alignas (16) float v[4];
            _mm_store_ps (v, read3[(size_t) (3 * k)]);
            const float r = gainU * v[1] - v[2];
            off[(size_t) k] = r;
            sorted[m++] = std::abs (r);
        }
        if (m < 40) return 1.0f;
        std::nth_element (sorted.begin(), sorted.begin() + (ptrdiff_t) (m / 2), sorted.begin() + (ptrdiff_t) m);
        const float perScale = 1.0f / (4.5f * sorted[m / 2] + 1.0e-3f);

        double q[4][5] = {};
        double err = 0.0;
        for (int k = 0; k < kN; ++k)
        {
            if (points[(size_t) k].v >= -0.02f || seen[(size_t) k] <= 0.1f) continue;
            alignas (16) float v[4], c0[4], c1[4];
            _mm_store_ps (v,  read3[(size_t) (3 * k)]);
            _mm_store_ps (c0, read3[(size_t) (3 * k + 1)]);
            _mm_store_ps (c1, read3[(size_t) (3 * k + 2)]);
            const float r   = gainU * v[1] - v[2];
            const float rel = r * perScale;
            const float wt  = seen[(size_t) k] / (1.0f + rel * rel);
            const double jv[4] = { c0[0], c0[1], c0[2], c1[3] };
            for (int i = 0; i < 4; ++i)
            {
                const double wi = (double) wt * jv[i];
                for (int j = 0; j < 4; ++j) q[i][j] += wi * jv[j];
                q[i][4] += wi * (double) r;
            }
            err += (double) wt * r * r;
        }
        const double var = 12.0 * err / nU;
        const double sigW = 0.12 * (double) f.w;
        q[2][2] += var / (sigW * sigW);
        for (int i = 0; i < 4; ++i) q[i][i] = q[i][i] * 1.001 + 1.0e-9;
        for (int i = 0; i < 4; ++i)
        {
            const double piv = q[i][i];
            if (std::abs (piv) < 1.0e-15) return 1.0f;
            for (int j = i; j <= 4; ++j) q[i][j] /= piv;
            for (int o = 0; o < 4; ++o)
                if (o != i)
                {
                    const double g = q[o][i];
                    for (int j = i; j <= 4; ++j) q[o][j] -= g * q[i][j];
                }
        }
        if (! std::isfinite (q[2][4]) || ! std::isfinite (f.w) || f.w <= 0.0f)
            return 1.0f;                                                        // a clamp lets something that is no number through
        const float dw = std::clamp ((float) q[2][4], -0.20f * f.w, 0.20f * f.w);
        return std::clamp ((f.w + dw) / f.w, 0.80f, 1.20f);
    }
};
