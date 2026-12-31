#pragma once
// The webcam picture as the tracker hands it over: the whole scene, or the part around the zero while the face is small.
// Fetched, turned like a mirror and drawn with the face and the zero point in it. For the right column and the measurement.

#include <juce_gui_basics/juce_gui_basics.h>
#include "HeadTrackBridge.h"
#include "Look.h"

#include <memory>

namespace ui
{
class CameraView
{
public:
    // fetch: bool (xtc::ht::PreviewBlock&, uint64_t& lastSeq), true when it has a new picture
    template <typename Fetch>
    bool update (Fetch&& fetch, bool likeAMirror)
    {
        if (! fetch (*block, lastSeq))
            return false;
        const int w = block->width, h = block->height;
        if (w <= 0 || h <= 0 || (size_t) w * (size_t) h > xtc::ht::kPreviewBytes)
            return false;
        if (picture.isNull() || picture.getWidth() != w || picture.getHeight() != h)
            picture = juce::Image (juce::Image::ARGB, w, h, true);
        mirrored = likeAMirror;
        for (int i = 0; i < 4; ++i)
            drawnRegion[i] = block->region[i];
        juce::Image::BitmapData bd (picture, juce::Image::BitmapData::writeOnly);
        for (int y = 0; y < h; ++y)
        {
            auto* dst = reinterpret_cast<juce::PixelARGB*> (bd.getLinePointer (y));
            const uint8_t* src = block->luma + (size_t) y * (size_t) w;
            for (int x = 0; x < w; ++x)
            {
                const uint8_t lum = src[mirrored ? w - 1 - x : x];
                dst[x].setARGB (255, lum, lum, (uint8_t) juce::jmin (255, (int) lum + 6));
            }
        }
        return shown = true;
    }

    bool hasPicture() const noexcept { return shown; }
    void clear() noexcept            { shown = false; lastSeq = 0; }
    bool isMagnified() const noexcept { return shown && drawnRegion[2] < 0.95f; }   // only a part of the camera's picture
    juce::Point<int> size() const noexcept { return { picture.getWidth(), picture.getHeight() }; }

    // Where the picture lies in the area it is given
    juce::Rectangle<float> frameIn (juce::Rectangle<float> area) const noexcept
    {
        const float w = (float) juce::jmax (1, picture.getWidth()), h = (float) juce::jmax (1, picture.getHeight());
        const float s = juce::jmin (area.getWidth() / w, area.getHeight() / h);
        return area.withSizeKeepingCentre (w * s, h * s);
    }

    // A point of the camera's picture (0..1) on the screen
    juce::Point<float> onScreen (juce::Rectangle<float> frame, float cx, float cy) const noexcept
    {
        const float u = (cx - drawnRegion[0]) / juce::jmax (0.01f, drawnRegion[2]);
        const float v = (cy - drawnRegion[1]) / juce::jmax (0.01f, drawnRegion[3]);
        return { frame.getX() + (mirrored ? 1.0f - u : u) * frame.getWidth(), frame.getY() + v * frame.getHeight() };
    }

    // The picture in its frame with slightly round corners, a grey field while there is none
    void paint (juce::Graphics& g, juce::Rectangle<float> area, const juce::Point<float>* zero, const float* face) const
    {
        juce::Graphics::ScopedSaveState state (g);
        juce::Path frame;
        frame.addRoundedRectangle (area, 3.0f);
        g.reduceClipRegion (frame);
        g.setColour (shown ? juce::Colours::black : fill());
        g.fillRect (area);
        if (shown)
            draw (g, area, zero, face);
    }

    // zero: the zero point in the camera's picture, nullptr without one. face: x, y, w, h, nullptr while none is followed
    void draw (juce::Graphics& g, juce::Rectangle<float> area, const juce::Point<float>* zero, const float* face) const
    {
        const auto frame = frameIn (area);
        juce::Graphics::ScopedSaveState state (g);
        g.reduceClipRegion (frame.getSmallestIntegerContainer().getIntersection (area.toNearestInt()));
        g.setImageResamplingQuality (juce::Graphics::highResamplingQuality);
        g.drawImage (picture, frame);
        if (zero != nullptr)
        {
            const auto p = onScreen (frame, zero->x, zero->y);
            g.setColour (juce::Colours::black.withAlpha (0.45f));
            g.fillRect (std::round (p.x - 1.5f), frame.getY(), 3.0f, frame.getHeight());
            g.fillRect (frame.getX(), std::round (p.y - 1.5f), frame.getWidth(), 3.0f);
            g.setColour (juce::Colours::white.withAlpha (0.50f));
            g.fillRect (std::round (p.x - 0.5f), frame.getY(), 1.0f, frame.getHeight());
            g.fillRect (frame.getX(), std::round (p.y - 0.5f), frame.getWidth(), 1.0f);
        }
        if (face != nullptr && face[2] > 0.0f && face[3] > 0.0f)
        {
            const auto a = onScreen (frame, face[0], face[1]), b = onScreen (frame, face[0] + face[2], face[1] + face[3]);
            const juce::Rectangle<float> box (a, b);
            g.setColour (juce::Colours::black.withAlpha (0.55f));
            g.drawRoundedRectangle (box, 3.0f, 3.2f);
            g.setColour (juce::Colours::white);
            g.drawRoundedRectangle (box, 3.0f, 1.5f);
        }
    }

private:
    std::unique_ptr<xtc::ht::PreviewBlock> block = std::make_unique<xtc::ht::PreviewBlock>();
    juce::Image picture;
    float       drawnRegion[4] = { 0.0f, 0.0f, 1.0f, 1.0f };      // of the picture above, not of a newer one in the block
    uint64_t    lastSeq  = 0;
    bool        mirrored = true, shown = false;
};
} // namespace ui
