#pragma once

#include <juce_gui_basics/juce_gui_basics.h>
#include <atomic>
#include <cmath>

// ClearXTC v4 Studio Dual Theme (Light & Dark):
//   - Studio Light: crisp alabaster canvas, elevated white cards, cobalt & teal telemetry
//   - Studio Dark:  deep obsidian slate canvas, elevated charcoal cards, luminous sky & mint telemetry
namespace ui
{
struct Palette
{
    juce::Colour bg;
    juce::Colour card;
    juce::Colour cardTint;
    juce::Colour line;
    juce::Colour grid;
    juce::Colour zeroLine;
    juce::Colour text;
    juce::Colour sub;
    juce::Colour muted;
    juce::Colour accent;
    juce::Colour accentSoft;
    juce::Colour teal;
    juce::Colour tealSoft;
    juce::Colour good;
    juce::Colour goodSoft;
    juce::Colour warn;
    juce::Colour warnSoft;
    juce::Colour bad;
    juce::Colour badSoft;
    juce::Colour offCurve;
    juce::Colour worstCurve;
    juce::Colour matchCurve;
    juce::Colour spkLCurve;
    juce::Colour spkRCurve;
    juce::Colour scrollThumb;
};

inline const Palette& lightPalette() noexcept
{
    static const Palette p {
        juce::Colour (0xfff3f5f8),   // bg
        juce::Colour (0xffffffff),   // card
        juce::Colour (0xfff8fafc),   // cardTint
        juce::Colour (0xffdce1e9),   // line
        juce::Colour (0xffedf0f5),   // grid
        juce::Colour (0xffb8c1cf),   // zeroLine
        juce::Colour (0xff111827),   // text
        juce::Colour (0xff525d6f),   // sub
        juce::Colour (0xff8490a3),   // muted
        juce::Colour (0xff1d4ed8),   // accent
        juce::Colour (0xffe8f0fe),   // accentSoft
        juce::Colour (0xff0d9488),   // teal
        juce::Colour (0xffe6f7f5),   // tealSoft
        juce::Colour (0xff059669),   // good
        juce::Colour (0xffe8faf2),   // goodSoft
        juce::Colour (0xffd97706),   // warn
        juce::Colour (0xfffef5e7),   // warnSoft
        juce::Colour (0xffdc2626),   // bad
        juce::Colour (0xfffdecec),   // badSoft
        juce::Colour (0xff94a0b2),   // offCurve
        juce::Colour (0xff7c3aed),   // worstCurve
        juce::Colour (0xff16a34a),   // matchCurve
        juce::Colour (0xff1d4ed8),   // spkLCurve
        juce::Colour (0xff0d9488),   // spkRCurve
        juce::Colour (0xffc3cad5)    // scrollThumb
    };
    return p;
}

inline const Palette& darkPalette() noexcept
{
    static const Palette p {
        juce::Colour (0xff0d1117),   // bg
        juce::Colour (0xff161c26),   // card
        juce::Colour (0xff1e2634),   // cardTint
        juce::Colour (0xff2c374b),   // line
        juce::Colour (0xff202938),   // grid
        juce::Colour (0xff3e4d66),   // zeroLine
        juce::Colour (0xfff1f5f9),   // text
        juce::Colour (0xff9fb0c7),   // sub
        juce::Colour (0xff6e7f96),   // muted
        juce::Colour (0xff3b82f6),   // accent
        juce::Colour (0xff172a4a),   // accentSoft
        juce::Colour (0xff2dd4bf),   // teal
        juce::Colour (0xff112e2d),   // tealSoft
        juce::Colour (0xff34d399),   // good
        juce::Colour (0xff112c24),   // goodSoft
        juce::Colour (0xfffbbf24),   // warn
        juce::Colour (0xff312511),   // warnSoft
        juce::Colour (0xfff87171),   // bad
        juce::Colour (0xff36181b),   // badSoft
        juce::Colour (0xff64748b),   // offCurve
        juce::Colour (0xffa78bfa),   // worstCurve
        juce::Colour (0xff4ade80),   // matchCurve
        juce::Colour (0xff60a5fa),   // spkLCurve
        juce::Colour (0xff2dd4bf),   // spkRCurve
        juce::Colour (0xff3b475c)    // scrollThumb
    };
    return p;
}

inline std::atomic<bool>& darkFlag() noexcept
{
    static std::atomic<bool> flag { false };
    return flag;
}

inline bool isDark() noexcept { return darkFlag().load (std::memory_order_relaxed); }
inline void setDark (bool d) noexcept { darkFlag().store (d, std::memory_order_relaxed); }
inline const Palette& pal() noexcept { return isDark() ? darkPalette() : lightPalette(); }

inline juce::Colour bg() noexcept         { return pal().bg; }
inline juce::Colour card() noexcept       { return pal().card; }
inline juce::Colour cardTint() noexcept   { return pal().cardTint; }
inline juce::Colour line() noexcept       { return pal().line; }
inline juce::Colour grid() noexcept       { return pal().grid; }
inline juce::Colour zeroLine() noexcept   { return pal().zeroLine; }
inline juce::Colour text() noexcept       { return pal().text; }
inline juce::Colour sub() noexcept        { return pal().sub; }
inline juce::Colour muted() noexcept      { return pal().muted; }
inline juce::Colour accent() noexcept     { return pal().accent; }
inline juce::Colour accentSoft() noexcept { return pal().accentSoft; }
inline juce::Colour teal() noexcept       { return pal().teal; }
inline juce::Colour tealSoft() noexcept   { return pal().tealSoft; }
inline juce::Colour good() noexcept       { return pal().good; }
inline juce::Colour goodSoft() noexcept   { return pal().goodSoft; }
inline juce::Colour warn() noexcept       { return pal().warn; }
inline juce::Colour warnSoft() noexcept   { return pal().warnSoft; }
inline juce::Colour bad() noexcept        { return pal().bad; }
inline juce::Colour badSoft() noexcept    { return pal().badSoft; }
inline juce::Colour offCurve() noexcept   { return pal().offCurve; }
inline juce::Colour worstCurve() noexcept { return pal().worstCurve; }
inline juce::Colour matchCurve() noexcept { return pal().matchCurve; }
inline juce::Colour spkLCurve() noexcept  { return pal().spkLCurve; }
inline juce::Colour spkRCurve() noexcept  { return pal().spkRCurve; }

enum class Tone { sub, accent, good, warn, bad };

inline juce::Colour fgOf (Tone t) noexcept
{
    const auto& p = pal();
    switch (t)
    {
        case Tone::accent: return p.accent;
        case Tone::good:   return p.good;
        case Tone::warn:   return p.warn;
        case Tone::bad:    return p.bad;
        case Tone::sub:
        default:           return p.sub;
    }
}

inline juce::Colour bgOf (Tone t) noexcept
{
    const auto& p = pal();
    switch (t)
    {
        case Tone::accent: return p.accentSoft;
        case Tone::good:   return p.goodSoft;
        case Tone::warn:   return p.warnSoft;
        case Tone::bad:    return p.badSoft;
        case Tone::sub:
        default:           return p.cardTint;
    }
}

inline juce::String K (const char* s) { return juce::String::fromUTF8 (s); }

inline juce::Font font (float size, bool bold = false)
{
    return juce::Font (juce::FontOptions (size, bold ? juce::Font::bold : juce::Font::plain));
}

inline void primary (juce::TextButton& b)
{
    const auto& p = pal();
    b.setColour (juce::TextButton::buttonColourId, p.accent);
    b.setColour (juce::TextButton::buttonOnColourId, p.accent);
    b.setColour (juce::TextButton::textColourOffId, juce::Colours::white);
    b.setColour (juce::TextButton::textColourOnId, juce::Colours::white);
}

inline void plain (juce::TextButton& b)
{
    const auto& p = pal();
    b.setColour (juce::TextButton::buttonColourId, isDark() ? p.cardTint : p.card);
    b.setColour (juce::TextButton::buttonOnColourId, p.accent);
    b.setColour (juce::TextButton::textColourOffId, p.text);
    b.setColour (juce::TextButton::textColourOnId, juce::Colours::white);
}

inline void tinted (juce::TextButton& b, juce::Colour fill, juce::Colour fg)
{
    b.setColour (juce::TextButton::buttonColourId, fill);
    b.setColour (juce::TextButton::buttonOnColourId, fill);
    b.setColour (juce::TextButton::textColourOffId, fg);
    b.setColour (juce::TextButton::textColourOnId, fg);
}

// Segmented Light / Dark mode button with crisp vector Sun or Crescent Moon icon + Korean label.
class ThemeSegButton : public juce::TextButton
{
public:
    explicit ThemeSegButton (bool darkSegment)
        : juce::TextButton (K (darkSegment ? "다크" : "라이트")), isDarkSeg (darkSegment) {}

    void paintButton (juce::Graphics& g, bool highlighted, bool down) override
    {
        auto& lf = getLookAndFeel();
        const auto base = findColour (getToggleState() ? juce::TextButton::buttonOnColourId
                                                       : juce::TextButton::buttonColourId);
        lf.drawButtonBackground (g, *this, base, highlighted, down);

        const auto fg = getToggleState() ? juce::Colours::white : (highlighted ? ui::text() : ui::sub());
        g.setColour (fg);

        const auto r = getLocalBounds().toFloat();
        const auto f = font (11.8f, getToggleState());
        const float tw = juce::GlyphArrangement::getStringWidth (f, getButtonText());
        const float iconSpan = 12.5f;
        const float gap = 4.5f;
        const float totalW = iconSpan + gap + tw;
        const float startX = r.getCentreX() - 0.5f * totalW;
        const float cx = startX + 0.5f * iconSpan;
        const float cy = r.getCentreY();

        if (! isDarkSeg)
        {
            // Vector Sun: crisp core + 8 radial rays
            g.fillEllipse (cx - 2.3f, cy - 2.3f, 4.6f, 4.6f);
            for (int i = 0; i < 8; ++i)
            {
                const float a = (float) i * juce::MathConstants<float>::pi * 0.25f;
                const float ca = std::cos (a), sa = std::sin (a);
                g.drawLine (cx + ca * 3.6f, cy + sa * 3.6f, cx + ca * 5.2f, cy + sa * 5.2f, 1.25f);
            }
        }
        else
        {
            // Vector Crescent Moon: exact 2-circle intersection path (R1=4.7 at (0,0), R2=4.1 at (+2.4,-1.8), d=3.0)
            constexpr float r1 = 4.65f, r2 = 4.05f, dx = 2.38f, dy = -1.78f;
            constexpr float th0 = -0.6435011f;   // atan2(-1.8, 2.4)
            constexpr float a1  = 1.0398f;
            constexpr float b1  = 1.7226f;       // pi - acos(...)
            juce::Path moon;
            constexpr int nOut = 24, nIn = 20;
            for (int i = 0; i <= nOut; ++i)
            {
                const float ang = (th0 + a1) + (2.0f * (juce::MathConstants<float>::pi - a1)) * ((float) i / (float) nOut);
                const float px = cx + r1 * std::cos (ang), py = cy + r1 * std::sin (ang);
                if (i == 0) moon.startNewSubPath (px, py); else moon.lineTo (px, py);
            }
            const float inStart = th0 + juce::MathConstants<float>::pi + b1;
            const float inEnd   = th0 + juce::MathConstants<float>::pi - b1;
            for (int i = 1; i < nIn; ++i)
            {
                const float ang = inStart + (inEnd - inStart) * ((float) i / (float) nIn);
                moon.lineTo (cx + dx + r2 * std::cos (ang), cy + dy + r2 * std::sin (ang));
            }
            moon.closeSubPath();
            g.fillPath (moon);
        }

        g.setFont (f);
        g.drawText (getButtonText(),
                    juce::Rectangle<float> (startX + iconSpan + gap, r.getY(), tw + 4.0f, r.getHeight()),
                    juce::Justification::centredLeft, false);
    }

private:
    bool isDarkSeg = false;
};

class StudioLook : public juce::LookAndFeel_V4
{
public:
    StudioLook() : juce::LookAndFeel_V4 (juce::LookAndFeel_V4::getLightColourScheme())
    {
        setDefaultSansSerifTypefaceName ("Malgun Gothic");
        syncTheme();
    }

    void syncTheme()
    {
        const auto& p = pal();
        setColourScheme (isDark() ? juce::LookAndFeel_V4::getDarkColourScheme()
                                  : juce::LookAndFeel_V4::getLightColourScheme());
        setColour (juce::ResizableWindow::backgroundColourId, p.bg);
        setColour (juce::TextButton::buttonColourId, isDark() ? p.cardTint : p.card);
        setColour (juce::TextButton::buttonOnColourId, p.accent);
        setColour (juce::TextButton::textColourOffId, p.text);
        setColour (juce::TextButton::textColourOnId, juce::Colours::white);
        setColour (juce::ComboBox::backgroundColourId, isDark() ? p.cardTint : p.card);
        setColour (juce::ComboBox::textColourId, p.text);
        setColour (juce::ComboBox::arrowColourId, p.sub);
        setColour (juce::ComboBox::outlineColourId, p.line);
        setColour (juce::Label::textColourId, p.text);
        setColour (juce::Label::backgroundWhenEditingColourId, p.card);
        setColour (juce::Label::outlineWhenEditingColourId, p.accent);
        setColour (juce::Label::textWhenEditingColourId, p.text);
        setColour (juce::TextEditor::backgroundColourId, p.cardTint);
        setColour (juce::TextEditor::textColourId, p.text);
        setColour (juce::TextEditor::outlineColourId, p.line);
        setColour (juce::TextEditor::focusedOutlineColourId, p.accent);
        setColour (juce::TextEditor::highlightColourId, p.accentSoft);
        setColour (juce::TextEditor::highlightedTextColourId, p.text);
        setColour (juce::CaretComponent::caretColourId, p.accent);
        setColour (juce::ScrollBar::thumbColourId, p.scrollThumb);
        setColour (juce::PopupMenu::backgroundColourId, p.card);
        setColour (juce::PopupMenu::textColourId, p.text);
        setColour (juce::PopupMenu::highlightedBackgroundColourId, p.accentSoft);
        setColour (juce::PopupMenu::highlightedTextColourId, p.text);
    }

    void drawButtonBackground (juce::Graphics& g, juce::Button& b, const juce::Colour& base,
                               bool highlighted, bool down) override
    {
        const auto& p = pal();
        auto r = b.getLocalBounds().toFloat().reduced (0.5f);
        const float cs = 8.0f;
        const bool fl = b.isConnectedOnLeft(), fr = b.isConnectedOnRight();
        const bool ft = b.isConnectedOnTop(),  fb = b.isConnectedOnBottom();
        juce::Path path;
        path.addRoundedRectangle (r.getX(), r.getY(), r.getWidth(), r.getHeight(), cs, cs,
                                  ! (fl || ft), ! (fr || ft), ! (fl || fb), ! (fr || fb));

        if (base.getAlpha() == 0)
        {
            if (b.isEnabled() && (highlighted || down))
            {
                g.setColour (down ? p.line : p.grid);
                g.fillPath (path);
            }
            return;
        }

        const bool plainSurface = (base == p.card || base == p.cardTint);
        const bool lightSurface = base.getPerceivedBrightness() > 0.72f;
        auto c = base;
        if (down)
            c = lightSurface ? c.darker (0.07f) : (isDark() && plainSurface ? c.brighter (0.14f) : c.darker (0.14f));
        else if (highlighted)
            c = lightSurface ? c.darker (0.03f) : c.brighter (0.09f);
        if (! b.isEnabled())
            c = c.withMultipliedAlpha (0.45f);

        g.setColour (c);
        g.fillPath (path);
        if (plainSurface || lightSurface)
        {
            g.setColour (p.line.withMultipliedAlpha (b.isEnabled() ? 1.0f : 0.6f));
            g.strokePath (path, juce::PathStrokeType (1.0f));
        }
        else if (isDark() && base != p.accent)
        {
            // Subtle outline for dark tinted buttons (e.g. warnSoft compare-off button)
            g.setColour (p.warn.withAlpha (0.32f));
            g.strokePath (path, juce::PathStrokeType (1.0f));
        }
    }

    juce::Font getTextButtonFont (juce::TextButton& b, int height) override
    {
        return font (juce::jmin (13.8f, (float) height * 0.44f), b.getToggleState());
    }

    void drawCornerResizer (juce::Graphics& g, int w, int h, bool, bool) override
    {
        g.setColour (muted().withAlpha (0.45f));
        for (float i = 0.3f; i < 1.0f; i += 0.3f)
            g.drawLine ((float) w * i, (float) h, (float) w, (float) h * i, 1.2f);
    }
};

using LightLook = StudioLook;
} // namespace ui
