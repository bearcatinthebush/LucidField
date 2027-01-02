#pragma once

#include <juce_gui_basics/juce_gui_basics.h>
#include "LucidFieldAssets.h"

#include <atomic>

// What everything in the window is drawn with.
//   No cards, boxes, pills or badges: white space and hairlines divide the window.
//   Ink, greys and one accent. The accent marks what moves with the listener (the head, the pose being taken) and the second
//   curve of a pair; a warning is a red dot in front of plain text. Whatever is as it should be stays black and grey.
//   Sizes are the em in pixels, as in a page's CSS.
namespace ui
{
struct Palette
{
    juce::Colour bg, fill, line, grid, ink, sub, mute, accent, warn, off;
};

inline const Palette& lightPalette() noexcept
{
    static const Palette p { juce::Colour (0xffffffff), juce::Colour (0xfff4f4f3), juce::Colour (0xffe3e3e1), juce::Colour (0xffefefed),
                             juce::Colour (0xff141414), juce::Colour (0xff6a6a67), juce::Colour (0xff93938f), juce::Colour (0xff007f8c),
                             juce::Colour (0xffcf2233), juce::Colour (0xffb9b9b5) };
    return p;
}

inline const Palette& darkPalette() noexcept
{
    static const Palette p { juce::Colour (0xff111112), juce::Colour (0xff1d1d1f), juce::Colour (0xff2e2e30), juce::Colour (0xff202022),
                             juce::Colour (0xfff3f3f1), juce::Colour (0xffa0a09d), juce::Colour (0xff747472), juce::Colour (0xff3fc3c6),
                             juce::Colour (0xffff646c), juce::Colour (0xff5d5d5b) };
    return p;
}

inline std::atomic<bool>& darkFlag() noexcept
{
    static std::atomic<bool> flag { false };
    return flag;
}

inline bool isDark() noexcept { return darkFlag().load (std::memory_order_relaxed); }
// All windows of a program share the colours: each looks at this number and draws itself anew when it has changed
inline std::atomic<int>& themeVersion() noexcept
{
    static std::atomic<int> version { 0 };
    return version;
}
inline void setDark (bool d) noexcept { if (darkFlag().exchange (d) != d) ++themeVersion(); }
inline const Palette& pal() noexcept { return isDark() ? darkPalette() : lightPalette(); }

inline juce::Colour bg() noexcept     { return pal().bg; }        // the window, and text on ink
inline juce::Colour fill() noexcept   { return pal().fill; }      // a quiet button
inline juce::Colour line() noexcept   { return pal().line; }      // hairlines, empty bars
inline juce::Colour grid() noexcept   { return pal().grid; }      // the lines behind a curve
inline juce::Colour ink() noexcept    { return pal().ink; }
inline juce::Colour sub() noexcept    { return pal().sub; }       // names of values, explanations
inline juce::Colour mute() noexcept   { return pal().mute; }      // axis numbers, tabs not chosen
inline juce::Colour accent() noexcept { return pal().accent; }
inline juce::Colour warn() noexcept   { return pal().warn; }
inline juce::Colour off() noexcept    { return pal().off; }       // the curve that is not playing, an empty switch
inline juce::Colour wash() noexcept   { return pal().ink.withAlpha (isDark() ? 0.07f : 0.055f); }

inline juce::String K (const char* s) { return juce::String::fromUTF8 (s); }

enum class Weight { light, regular, medium };

// Noto Sans KR in three fixed weights, made by tools/make_ui_fonts.py. Light has digits and Latin letters only. Characters none of
// them has (a camera's Japanese name) come from the system's fonts.
struct Typefaces
{
    juce::Typeface::Ptr light   = juce::Typeface::createSystemTypefaceFor (assets::LucidFieldSansLight_ttf,   (size_t) assets::LucidFieldSansLight_ttfSize);
    juce::Typeface::Ptr regular = juce::Typeface::createSystemTypefaceFor (assets::LucidFieldSansRegular_ttf, (size_t) assets::LucidFieldSansRegular_ttfSize);
    juce::Typeface::Ptr medium  = juce::Typeface::createSystemTypefaceFor (assets::LucidFieldSansMedium_ttf,  (size_t) assets::LucidFieldSansMedium_ttfSize);
};
using TypefacesInUse = juce::SharedResourcePointer<Typefaces>;    // whoever draws keeps one, or each font() loads them anew

// One more, from the first window on until the last plugin in this program is gone. JUCE holds on to the bytes of every font it has ever
// been handed: a window that loads them anew costs 0.9 MB. Where no window opens, in the audio engine, there is none
struct TypefacesKept final : private juce::DeletedAtShutdown
{
    ~TypefacesKept() override { clearSingletonInstance(); }
    TypefacesInUse typefaces;
    JUCE_DECLARE_SINGLETON_SINGLETHREADED_INLINE (TypefacesKept, false)
};

inline juce::Font font (float px, Weight w = Weight::regular)
{
    const TypefacesInUse t;
    const auto& face = w == Weight::light ? t->light : w == Weight::medium ? t->medium : t->regular;
    if (face == nullptr)
        return juce::Font (juce::FontOptions ("Malgun Gothic", 1.33f * px, w == Weight::medium ? juce::Font::bold : juce::Font::plain));
    return juce::Font (juce::FontOptions (face).withPointHeight (px));
}

inline float textWidth (const juce::Font& f, const juce::String& s) { return juce::GlyphArrangement::getStringWidth (f, s); }

// One line of text by its baseline, so that two sizes can stand side by side. anchor: 0 = x is the left end, 0.5 the middle, 1 the
// right end. Returns the width
inline float say (juce::Graphics& g, const juce::Font& f, juce::Colour c, const juce::String& s, float x, float baseline, float anchor = 0.0f)
{
    const float w = textWidth (f, s);
    juce::GlyphArrangement a;
    a.addLineOfText (f, s, x - anchor * w, baseline);
    g.setColour (c);
    a.draw (g);
    return w;
}

// The same, cut off with dots where it would be wider than maxWidth
inline float sayIn (juce::Graphics& g, const juce::Font& f, juce::Colour c, const juce::String& s, float x, float baseline, float maxWidth, float anchor = 0.0f)
{
    if (maxWidth <= 0.0f) return 0.0f;
    if (textWidth (f, s) <= maxWidth)
        return say (g, f, c, s, x, baseline, anchor);
    juce::GlyphArrangement a;
    a.addCurtailedLineOfText (f, s, x - anchor * maxWidth, baseline, maxWidth, true);
    g.setColour (c);
    a.draw (g);
    return maxWidth;
}

// Several lines, wrapped between words; between sentences where that takes no more lines
inline juce::TextLayout lines (const juce::Font& f, float px, juce::Colour c, const juce::String& s, float width, float lineHeight = 1.7f)
{
    auto wrapped = [&] (const juce::String& text)
    {
        juce::AttributedString t;
        t.setText (text);
        t.setFont (f);
        t.setColour (c);
        t.setJustification (juce::Justification::topLeft);
        t.setWordWrap (juce::AttributedString::byWord);
        t.setLineSpacing (juce::jmax (0.0f, (lineHeight - 1.24f) * px));
        juce::TextLayout l;
        l.createLayout (t, width);
        return l;
    };
    auto l = wrapped (s);
    if (l.getNumLines() > 1 && s.contains (". ") && ! s.containsChar ('\n'))
    {
        juce::StringArray rows;
        for (auto rest = s; rest.isNotEmpty();)
        {
            const int end = rest.indexOf (". ");
            const auto one = end < 0 ? rest : rest.substring (0, end + 1);
            if (const auto together = rows.isEmpty() ? one : rows[rows.size() - 1] + " " + one; rows.isEmpty() || textWidth (f, together) > width) rows.add (one);
            else rows.set (rows.size() - 1, together);
            rest = end < 0 ? juce::String() : rest.substring (end + 2);
        }
        if (auto whole = wrapped (rows.joinIntoString ("\n")); whole.getNumLines() <= l.getNumLines())
            return whole;
    }
    return l;
}

// The same, drawn from the top left corner of r. Returns the height
inline float sayBlock (juce::Graphics& g, float px, juce::Colour c, const juce::String& s, juce::Rectangle<float> r, float lineHeight = 1.7f)
{
    const auto l = lines (font (px), px, c, s, r.getWidth(), lineHeight);
    l.draw (g, r.withHeight (juce::jmax (r.getHeight(), l.getHeight())));
    return l.getHeight();
}

// "−16.2": a real minus sign, no "−0.0"
inline juce::String number (float v, int decimals, bool plusSign = false)
{
    if (! std::isfinite (v)) v = 0.0f;
    if (std::abs (v) < 0.5f * std::pow (0.1f, (float) decimals)) v = 0.0f;
    const auto s = decimals <= 0 ? juce::String ((int) std::lround (v)) : juce::String (v, decimals);
    return (plusSign && v > 0.0f ? "+" : "") + s.replace ("-", K ("−"));
}

//==============================================================================
enum class Kind { quiet, filled, text, tab };     // grey, ink (at most one on a screen), bare words, words of which one is chosen

inline void style (juce::Button& b, Kind k)
{
    if (b.getProperties().contains ("kind") && (int) b.getProperties()["kind"] == (int) k) return;
    b.getProperties().set ("kind", (int) k);
    b.repaint();
}

inline Kind kindOf (const juce::Button& b) { return (Kind) (int) b.getProperties().getWithDefault ("kind", (int) Kind::quiet); }

inline juce::Font buttonFont (const juce::Button& b)
{
    const auto k = kindOf (b);
    return font ((float) (double) b.getProperties().getWithDefault ("px", 12.5), k == Kind::filled || (k == Kind::tab && b.getToggleState()) ? Weight::medium : Weight::regular);
}

// Puts a button of bare words so that the words themselves end at x, with room around them to click. Returns the other end
constexpr int kReach = 9;
inline int placeWords (juce::Button& b, int x, int middleY, bool xIsRightEnd = false)
{
    const int w = (int) std::ceil (textWidth (font ((float) (double) b.getProperties().getWithDefault ("px", 12.5), kindOf (b) == Kind::tab ? Weight::medium : Weight::regular), b.getButtonText()));
    b.setBounds ((xIsRightEnd ? x - w : x) - kReach, middleY - 14, w + 2 * kReach, 28);
    return xIsRightEnd ? x - w : x + w;
}

// On or off, with its name beside it. The button's text also says which ("XTC 켜짐"): for screen readers
class Switch : public juce::TextButton
{
public:
    explicit Switch (juce::String nameToUse, bool showName = true) : name (std::move (nameToUse)), named (showName) { setOn (false); }

    void setOn (bool on)
    {
        setToggleState (on, juce::dontSendNotification);
        setButtonText (name + (on ? K (" 켜짐") : K (" 꺼짐")));
    }
    int idealWidth() const { return named ? 48 + (int) std::ceil (textWidth (font (13.5f, Weight::medium), name)) : 34; }

    void paintButton (juce::Graphics& g, bool over, bool) override
    {
        const auto r = getLocalBounds().toFloat();
        const float a = isEnabled() ? 1.0f : 0.4f;
        const float pillH = juce::jmin (20.0f, juce::jmax (14.0f, r.getHeight() - 2.0f));
        const float pillW = std::round (pillH * 1.7f);
        const float rad   = 0.5f * pillH;
        const juce::Rectangle<float> pill (named ? r.getX() : r.getRight() - pillW, r.getCentreY() - rad, pillW, pillH);
        if (getToggleState())
        {
            g.setColour (ink().withMultipliedAlpha (a * (over ? 0.86f : 1.0f)));
            g.fillRoundedRectangle (pill, rad);
            g.setColour (bg());
            const float kd = pillH - 6.0f;
            g.fillEllipse (pill.getRight() - kd - 3.0f, pill.getY() + 3.0f, kd, kd);
        }
        else
        {
            g.setColour ((over ? sub() : off()).withMultipliedAlpha (a));
            g.drawRoundedRectangle (pill.reduced (0.75f), rad - 0.75f, 1.5f);
            const float kd = pillH - 8.0f;
            g.fillEllipse (pill.getX() + 4.0f, pill.getY() + 4.0f, kd, kd);
        }
        if (named)
            say (g, font (13.5f, Weight::medium), ink().withMultipliedAlpha (a), name, pill.getRight() + 12.0f, r.getCentreY() + 0.38f * 13.5f);
    }

private:
    juce::String name;
    bool named;
};

// Light or dark: a circle, half of it filled
class ThemeButton : public juce::TextButton
{
public:
    void paintButton (juce::Graphics& g, bool over, bool) override
    {
        const auto c = getLocalBounds().toFloat().getCentre();
        const juce::Rectangle<float> r (c.x - 6.5f, c.y - 6.5f, 13.0f, 13.0f);
        g.setColour (over ? sub() : ink());
        g.drawEllipse (r, 1.3f);
        juce::Path half;
        half.addPieSegment (r, 0.0f, juce::MathConstants<float>::pi, 0.0f);
        g.fillPath (half);
    }
};

// A small cross that puts a message away
class CloseButton : public juce::TextButton
{
public:
    CloseButton() : juce::TextButton (K ("닫기")) {}
    void paintButton (juce::Graphics& g, bool over, bool) override
    {
        const auto c = getLocalBounds().toFloat().getCentre();
        g.setColour (over ? ink() : mute());
        g.drawLine (c.x - 4.0f, c.y - 4.0f, c.x + 4.0f, c.y + 4.0f, 1.3f);
        g.drawLine (c.x - 4.0f, c.y + 4.0f, c.x + 4.0f, c.y - 4.0f, 1.3f);
    }
};

// Listener profile selector in the header: bare words + crisp geometric chevron (100% font-subset safe)
class ProfileButton : public juce::TextButton
{
public:
    int idealWidth() const
    {
        const int tw = (int) std::ceil (textWidth (font (12.5f), getButtonText()));
        return juce::jlimit (44, 152, tw + 14 + 2 * kReach);
    }

    void paintButton (juce::Graphics& g, bool over, bool) override
    {
        const auto r = getLocalBounds().toFloat();
        const float a = isEnabled() ? 1.0f : 0.38f;
        const auto fg = (over && isEnabled() ? sub() : ink()).withMultipliedAlpha (a);
        const auto f = font (12.5f);
        const float maxTextW = juce::jmax (16.0f, r.getWidth() - (float) (2 * kReach + 14));
        const float drawnW = sayIn (g, f, fg, getButtonText(), r.getX() + (float) kReach, r.getCentreY() + 0.38f * 12.5f, maxTextW, 0.0f);

        juce::Path v;
        const float cx = r.getX() + (float) kReach + drawnW + 6.0f, cy = r.getCentreY();
        v.startNewSubPath (cx, cy - 1.8f);
        v.lineTo (cx + 3.2f, cy + 1.8f);
        v.lineTo (cx + 6.4f, cy - 1.8f);
        g.setColour ((over && isEnabled() ? ink() : mute()).withMultipliedAlpha (a));
        g.strokePath (v, juce::PathStrokeType (1.3f));
    }
};

// Text to be warned by: a red dot in front, the words themselves plain
inline void warnDot (juce::Graphics& g, float x, float baseline, float px)
{
    g.setColour (warn());
    g.fillEllipse (x, baseline - 0.36f * px - 3.0f, 6.0f, 6.0f);
}

//==============================================================================
class StudioLook : public juce::LookAndFeel_V4
{
public:
    StudioLook() { TypefacesKept::getInstance(); syncTheme(); }

    void syncTheme()
    {
        const auto& p = pal();
        setColourScheme (isDark() ? juce::LookAndFeel_V4::getDarkColourScheme() : juce::LookAndFeel_V4::getLightColourScheme());
        setColour (juce::ResizableWindow::backgroundColourId, p.bg);
        setColour (juce::ComboBox::textColourId, p.ink);
        setColour (juce::Label::textColourId, p.ink);
        setColour (juce::Label::textWhenEditingColourId, p.ink);
        setColour (juce::Label::backgroundWhenEditingColourId, p.bg);
        setColour (juce::Label::outlineWhenEditingColourId, juce::Colours::transparentBlack);
        setColour (juce::TextEditor::backgroundColourId, p.bg);
        setColour (juce::TextEditor::textColourId, p.ink);
        setColour (juce::TextEditor::outlineColourId, juce::Colours::transparentBlack);
        setColour (juce::TextEditor::focusedOutlineColourId, juce::Colours::transparentBlack);
        setColour (juce::TextEditor::highlightColourId, p.line);
        setColour (juce::TextEditor::highlightedTextColourId, p.ink);
        setColour (juce::CaretComponent::caretColourId, p.accent);
        setColour (juce::ScrollBar::thumbColourId, p.off);
        setColour (juce::PopupMenu::backgroundColourId, p.bg);
        setColour (juce::PopupMenu::textColourId, p.ink);
        setColour (juce::PopupMenu::highlightedBackgroundColourId, p.fill);
        setColour (juce::PopupMenu::highlightedTextColourId, p.ink);
        setColour (juce::TooltipWindow::textColourId, p.bg);
    }

    void drawButtonBackground (juce::Graphics& g, juce::Button& b, const juce::Colour&, bool over, bool down) override
    {
        const auto k = kindOf (b);
        if (k == Kind::text || k == Kind::tab) return;
        auto c = k == Kind::filled ? ink() : fill();
        if (b.isEnabled() && (over || down))
            c = k == Kind::filled ? c.interpolatedWith (bg(), down ? 0.26f : 0.14f) : c.interpolatedWith (ink(), down ? 0.11f : 0.05f);
        g.setColour (c.withMultipliedAlpha (b.isEnabled() ? 1.0f : k == Kind::filled ? 0.3f : 0.6f));
        g.fillRoundedRectangle (b.getLocalBounds().toFloat(), 4.0f);
    }

    void drawButtonText (juce::Graphics& g, juce::TextButton& b, bool over, bool) override
    {
        const auto k = kindOf (b);
        const auto f = buttonFont (b);
        const auto r = b.getLocalBounds().toFloat();
        auto c = k == Kind::filled ? bg() : k == Kind::tab && ! b.getToggleState() ? (over && b.isEnabled() ? sub() : mute())
               : (bool) b.getProperties().getWithDefault ("subdued", false) ? (over && b.isEnabled() ? ink() : sub()) : (k == Kind::text && over && b.isEnabled() ? sub() : ink());
        if (! b.isEnabled()) c = c.withMultipliedAlpha (k == Kind::filled ? 0.8f : 0.38f);
        sayIn (g, f, c, b.getButtonText(), r.getCentreX(), r.getCentreY() + 0.38f * f.getHeight() / 1.24f, r.getWidth() - 4.0f, 0.5f);
    }

    // A list to choose from: its words at the right end of the row, a small arrow behind them
    void drawComboBox (juce::Graphics& g, int w, int h, bool, int, int, int, int, juce::ComboBox& box) override
    {
        juce::Path v;
        const float x = (float) w - 8.0f, y = 0.5f * (float) h;
        v.startNewSubPath (x, y - 2.0f);
        v.lineTo (x + 3.5f, y + 1.7f);
        v.lineTo (x + 7.0f, y - 2.0f);
        g.setColour (box.isMouseOver (true) ? ink() : mute());
        g.strokePath (v, juce::PathStrokeType (1.3f));
    }
    juce::Font getComboBoxFont (juce::ComboBox&) override { return font (12.5f); }
    void positionComboBoxText (juce::ComboBox& box, juce::Label& label) override
    {
        label.setBounds (0, 0, box.getWidth() - 14, box.getHeight());
        label.setFont (font (12.5f));
        label.setBorderSize ({});
        label.setJustificationType (juce::Justification::centredRight);
        label.setMinimumHorizontalScale (1.0f);
    }

    juce::Font getPopupMenuFont() override { return font (12.5f); }
    int getPopupMenuBorderSizeWithOptions (const juce::PopupMenu::Options&) override { return 6; }
    void getIdealPopupMenuItemSizeWithOptions (const juce::String& text, bool isSeparator, int, int& w, int& h, const juce::PopupMenu::Options&) override
    {
        h = isSeparator ? 9 : 30;
        w = (int) std::ceil (textWidth (font (12.5f), text)) + 44;
    }
    void drawPopupMenuBackgroundWithOptions (juce::Graphics& g, int w, int h, const juce::PopupMenu::Options&) override
    {
        g.fillAll (bg());
        g.setColour (line());
        g.drawRect (0, 0, w, h);
    }
    void drawPopupMenuItemWithOptions (juce::Graphics& g, const juce::Rectangle<int>& area, bool over, const juce::PopupMenu::Item& item, const juce::PopupMenu::Options&) override
    {
        const auto r = area.toFloat();
        if (item.isSeparator)
        {
            g.setColour (line());
            g.fillRect (r.withSizeKeepingCentre (r.getWidth() - 24.0f, 1.0f));
            return;
        }
        if (over && item.isEnabled)
        {
            g.setColour (fill());
            g.fillRect (r);
        }
        if (item.isTicked)
        {
            g.setColour (ink());
            g.fillEllipse (r.getX() + 11.0f, r.getCentreY() - 2.5f, 5.0f, 5.0f);
        }
        const bool hasSub = (item.subMenu != nullptr);
        sayIn (g, font (12.5f, item.isTicked ? Weight::medium : Weight::regular), item.isEnabled ? ink() : mute(),
               item.text, r.getX() + 24.0f, r.getCentreY() + 0.38f * 12.5f, r.getWidth() - (hasSub ? 46.0f : 34.0f));
        if (hasSub)
        {
            const float cx = r.getRight() - 15.0f, cy = r.getCentreY();
            juce::Path chev;
            chev.startNewSubPath (cx - 2.5f, cy - 3.5f);
            chev.lineTo (cx + 1.5f, cy);
            chev.lineTo (cx - 2.5f, cy + 3.5f);
            g.setColour (item.isEnabled ? mute() : off());
            g.strokePath (chev, juce::PathStrokeType (1.35f, juce::PathStrokeType::mitered, juce::PathStrokeType::rounded));
        }
    }

    juce::Rectangle<int> getTooltipBounds (const juce::String& text, juce::Point<int> at, juce::Rectangle<int> parent) override
    {
        const auto l = tooltip (text, {});
        const int w = (int) std::ceil (l.getWidth()) + 20, h = (int) std::ceil (l.getHeight()) + 14;
        return juce::Rectangle<int> (at.x > parent.getCentreX() ? at.x - w - 8 : at.x + 14, at.y > parent.getCentreY() ? at.y - h - 8 : at.y + 18, w, h).constrainedWithin (parent);
    }
    void drawTooltip (juce::Graphics& g, const juce::String& text, int w, int h) override
    {
        g.fillAll (ink());
        tooltip (text, bg()).draw (g, juce::Rectangle<int> (w, h).toFloat().reduced (10.0f, 7.0f));
    }

    int getDefaultScrollbarWidth() override { return 7; }
    void drawScrollbar (juce::Graphics& g, juce::ScrollBar&, int x, int y, int w, int h, bool vertical, int at, int size, bool over, bool down) override
    {
        const auto r = vertical ? juce::Rectangle<int> (x + 2, at, w - 3, size) : juce::Rectangle<int> (at, y + 2, size, h - 3);
        g.setColour (over || down ? mute() : off());
        g.fillRoundedRectangle (r.toFloat(), 2.0f);
    }

    void drawCornerResizer (juce::Graphics& g, int w, int h, bool, bool) override
    {
        g.setColour (off());
        for (float i = 0.45f; i < 0.9f; i += 0.3f)
            g.drawLine ((float) w * i, (float) h - 2.0f, (float) w - 2.0f, (float) h * i, 1.0f);
    }

private:
    static juce::TextLayout tooltip (const juce::String& text, juce::Colour c)
    {
        juce::AttributedString t;
        t.append (text, font (11.5f), c);
        t.setWordWrap (juce::AttributedString::byWord);
        t.setLineSpacing (4.0f);
        juce::TextLayout l;
        l.createLayoutWithBalancedLineLengths (t, 270.0f);
        return l;
    }

    TypefacesInUse typefaces;
};
} // namespace ui
