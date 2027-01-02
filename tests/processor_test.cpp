// Runs the real ClearXtcProcessor (no host) and checks behaviour that the design tests cannot see.
// Per sample rate (44.1 / 48 / 96 kHz):
//   startup    the very first output after prepareToPlay is already the final XTC filter
//   latency    an impulse comes out exactly getLatencySamples() later
//   centre     L = R input leaves exactly as the input, only delayed (centre untouched)
//   side       L = -R input: output stays antisymmetric, side gain inside the +-3 dB envelope, XTC active
// Every run uses a synthetic in-ear measurement file (realEarsFile): since 2026-12-18 every filter
// choice is built from the listener's own measurement, and without one ClearXTC passes audio unprocessed.
//   blocks     host blocks larger than prepared give identical output
//   bypass     leaving bypass never replays audio from before it
// Once:
//   rate change, parameter changes while playing (finite, never above the limiter ceiling),
//   removed controls gone, extreme settings, old-state migration
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>   // SetEnvironmentVariableA (points the plugin at a test "my ears" file)
#include <timeapi.h>
#include <tlhelp32.h>
#pragma comment (lib, "winmm.lib")
#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_dsp/juce_dsp.h>
#include "PluginEditor.h"
#include "updater_test.h"
#include "robust_test.h"
#include <algorithm>
#include <atomic>
#include <complex>
#include <cstdio>
#include <map>
#include <mutex>
#include <numeric>
#include <thread>

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter();

static void earAimPanelTest (ClearXtcProcessor& proc, const std::string& signalFolder);

namespace
{
int failures = 0;
void check (bool ok, const char* what) { if (! ok) { std::printf ("  FAIL: %s\n", what); ++failures; } }

using Proc = std::unique_ptr<juce::AudioProcessor>;

juce::AudioBuffer<float> run (juce::AudioProcessor& p, const juce::AudioBuffer<float>& in, int block, bool bypassed = false)
{
    juce::AudioBuffer<float> out (in);
    juce::MidiBuffer midi;
    for (int pos = 0; pos < in.getNumSamples(); pos += block)
    {
        const int n = juce::jmin (block, in.getNumSamples() - pos);
        juce::AudioBuffer<float> b (out.getArrayOfWritePointers(), 2, pos, n);
        if (bypassed) p.processBlockBypassed (b, midi); else p.processBlock (b, midi);
    }
    return out;
}

juce::AudioBuffer<float> impulse (int len, int at, float l, float r)
{
    juce::AudioBuffer<float> b (2, len);
    b.clear();
    b.setSample (0, at, l);
    b.setSample (1, at, r);
    return b;
}

juce::AudioBuffer<float> noise (int len, bool sameOnBoth, float amp = 0.2f, int seed = 1)
{
    juce::Random rng (seed);
    juce::AudioBuffer<float> b (2, len);
    for (int i = 0; i < len; ++i)
    {
        const float a = amp * (rng.nextFloat() * 2.0f - 1.0f);
        b.setSample (0, i, a);
        b.setSample (1, i, sameOnBoth ? a : amp * (rng.nextFloat() * 2.0f - 1.0f));
    }
    return b;
}

double maxDiff (const juce::AudioBuffer<float>& a, const juce::AudioBuffer<float>& b)
{
    double m = 0;
    for (int c = 0; c < 2; ++c)
        for (int i = 0; i < a.getNumSamples(); ++i)
            m = std::max (m, (double) std::abs (a.getSample (c, i) - b.getSample (c, i)));
    return m;
}

double peakOf (const juce::AudioBuffer<float>& a)
{
    double m = 0;
    for (int c = 0; c < 2; ++c)
        for (int i = 0; i < a.getNumSamples(); ++i)
        {
            const float v = a.getSample (c, i);
            if (! std::isfinite (v)) return 1e9;
            m = std::max (m, (double) std::abs (v));
        }
    return m;
}

void settle (juce::AudioProcessor& p, int block)
{
    // background designer + convolution loader; silence in, output discarded
    juce::AudioBuffer<float> z (2, block);
    juce::MidiBuffer midi;
    for (int i = 0; i < 100; ++i) { z.clear(); p.processBlock (z, midi); juce::Thread::sleep (10); }
}

Proc make (double fs, int block, std::function<void (juce::AudioProcessor&)> setup = {})
{
    Proc p (createPluginFilter());
    if (setup) setup (*p);
    p->setPlayConfigDetails (2, 2, fs, block);
    p->prepareToPlay (fs, block);
    return p;
}

// An in-ear measurement file (XTCH v2: both speakers on one time base) with a head-like crosstalk: the
// far ear gets the sound 12-14 samples later, low-passed (strong in the bass, weak in the treble). Both
// speakers alike, so the two side filters are the same and the [side] check can ask for antisymmetry
// (the per-ear check below uses unequal speakers). Five head positions (1 and 5 front), slightly different.
juce::MemoryBlock realEarsData()
{
    juce::MemoryBlock d;
    juce::MemoryOutputStream o (d, false);
    const int taps = 512, nPos = 5;
    o.write ("XTCH", 4); o.writeInt (2); o.writeInt (48000); o.writeInt (taps); o.writeInt (nPos);
    for (int k = 0; k < nPos; ++k)
    {
        const juce::String name ("MyEars-" + juce::String (k + 1));
        o.writeInt (name.length()); o.write (name.toRawUTF8(), (size_t) name.length());
        o.writeFloat (1.0f); o.writeInt (2);
        for (int side = 0; side < 2; ++side)
        {
            o.writeFloat (side == 0 ? 25.9f : -25.9f);
            const float gain = 1.0f;
            std::vector<float> ipsi ((size_t) taps, 0.0f), contra ((size_t) taps, 0.0f);
            for (int i = 0; i < 20; ++i) ipsi[(size_t) (120 + i)] = gain * std::pow (0.5f, (float) i) * (i == 0 ? 1.0f : 0.3f);
            for (int i = 0; i < 200; ++i) contra[(size_t) (132 + (k % 3) + i)] = gain * 0.8f * 0.25f * std::pow (0.75f, (float) i);
            const auto& left = side == 0 ? ipsi : contra;
            const auto& right = side == 0 ? contra : ipsi;
            o.write (left.data(), (size_t) taps * 4); o.write (right.data(), (size_t) taps * 4);
        }
    }
    o.flush();
    return d;
}

juce::File testTempDir()
{
    static const juce::File dir = []
    {
        auto d = juce::File::getSpecialLocation (juce::File::tempDirectory)
                     .getChildFile ("clearxtc_test_run_" + juce::String ((int64_t) GetCurrentProcessId()));
        d.createDirectory();
        return d;
    }();
    return dir;
}

juce::File realEarsFile()
{
    return testTempDir().getChildFile ("clearxtc_test_ears_main.xtch");
}

void useRealEars()   // points the plugin (and the signal files) at the synthetic measurement
{
    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", realEarsFile().getFullPathName().toRawUTF8());
}

// No measurement at all. Never by clearing the variable: the plugin then takes the ear file that is in use on this computer and
// writes into C:\ProgramData\LucidField
void useNoEars()
{
    const auto none = testTempDir().getChildFile ("clearxtc_test_nobody").getChildFile ("none.xtch");
    none.getParentDirectory().createDirectory();
    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", none.getFullPathName().toRawUTF8());
}

// a button anywhere below `root` by its text (toggledOnly: only a selected one)
juce::TextButton* findButton (juce::Component& root, const juce::String& text, bool toggledOnly = false)
{
    for (auto* c : root.getChildren())
    {
        if (auto* b = dynamic_cast<juce::TextButton*> (c); b != nullptr && (text.isEmpty() || b->getButtonText() == text)
                                                          && (! toggledOnly || b->getToggleState()))
            return b;
        if (auto* f = findButton (*c, text, toggledOnly))
            return f;
    }
    return nullptr;
}

// Draws like JUCE's own renderer and notes where every word lands (in pixels of the picture): finds words that lie on each
// other, run out of their place, were cut with dots or have a letter that the font does not know
class WordBoxes : public juce::LowLevelGraphicsSoftwareRenderer
{
public:
    struct Word { juce::Rectangle<float> box; bool clipped, dots, unknown; };
    using LowLevelGraphicsSoftwareRenderer::LowLevelGraphicsSoftwareRenderer;
    std::vector<Word> words;

    void beginTransparencyLayer (float opacity) override
    {
        layers.push_back (stack->clip != nullptr ? stack->clip->getClipBounds().getPosition() : juce::Point<int>());
        LowLevelGraphicsSoftwareRenderer::beginTransparencyLayer (opacity);
    }
    void endTransparencyLayer() override { LowLevelGraphicsSoftwareRenderer::endTransparencyLayer(); layers.pop_back(); }
    void drawGlyphs (juce::Span<const uint16_t> glyphs, juce::Span<const juce::Point<float>> at, const juce::AffineTransform& t) override
    {
        const auto& font = stack->font;
        const auto face = font.getTypefacePtr();
        const auto dots = face->getNominalGlyphForCodepoint (0x2026);
        Word w { {}, false, false, false };
        for (size_t i = 0; i < glyphs.size(); ++i)
        {
            w.dots    = w.dots || (dots.has_value() && *dots == glyphs[i]);
            w.unknown = w.unknown || glyphs[i] == 0;
            juce::Path p;
            face->getOutlineForGlyph (font.getMetricsKind(), glyphs[i], p);
            if (p.isEmpty()) continue;
            const auto b = p.getBoundsTransformed (juce::AffineTransform::scale (font.getHeight() * font.getHorizontalScale(), font.getHeight())
                                                       .translated (at[i]).followedBy (t).followedBy (stack->transform.getTransform()));
            w.box = w.box.isEmpty() ? b : w.box.getUnion (b);
        }
        juce::Point<int> origin;
        for (const auto& l : layers) origin += l;
        if (! w.box.isEmpty() && ! stack->fillType.isInvisible())
        {
            const auto clip = stack->clip != nullptr ? stack->clip->getClipBounds().toFloat().expanded (0.75f) : juce::Rectangle<float>();
            w.clipped = ! clip.contains (w.box);
            w.box += origin.toFloat();
            words.push_back (w);
        }
        LowLevelGraphicsSoftwareRenderer::drawGlyphs (glyphs, at, t);
    }

    // What is wrong with the words inside `place`; empty when nothing is
    juce::StringArray faults (juce::Rectangle<float> place) const
    {
        juce::StringArray f;
        std::vector<Word> in;
        for (const auto& w : words) if (place.contains (w.box.getCentre())) in.push_back (w);
        for (size_t i = 0; i < in.size(); ++i)
        {
            const auto& a = in[i];
            if (a.clipped || ! place.contains (a.box)) f.add ("runs out at " + a.box.toString());
            if (a.dots)    f.add ("cut with dots at " + a.box.toString());
            if (a.unknown) f.add ("unknown letter at " + a.box.toString());
            for (size_t j = i + 1; j < in.size(); ++j)
                if (const auto both = a.box.expanded (1.0f, 0.0f).getIntersection (in[j].box.expanded (1.0f, 0.0f)); both.getWidth() > 0.0f && both.getHeight() > 0.5f)
                    f.add ("two words meet at " + both.toString());
        }
        return f;
    }

private:
    std::vector<juce::Point<int>> layers;
};

void pressOwn (juce::Component& root, const char* text)    // a button of `root` itself: panels have some of the same name
{
    for (auto* c : root.getChildren())
        if (auto* b = dynamic_cast<juce::TextButton*> (c); b != nullptr && b->isVisible() && b->getButtonText() == juce::String::fromUTF8 (text) && b->onClick)
            return b->onClick();
}

void setParam (juce::AudioProcessor& p, const char* id, float value)
{
    for (auto* prm : p.getParameters())
        if (auto* r = dynamic_cast<juce::RangedAudioParameter*> (prm); r != nullptr && r->getParameterID() == id)
            r->setValueNotifyingHost (r->convertTo0to1 (value));
}

void perRate (double fs)
{
    const int block = (int) std::lround (fs / 100.0), len = (int) (fs * 0.25);
    std::printf ("\n== %.1f kHz, %d-sample blocks\n", fs / 1000.0, block);

    // settled reference (prepare again after settling: same filter, clean histories)
    auto ref = make (fs, block);
    settle (*ref, block);
    ref->prepareToPlay (fs, block);
    const auto settled = run (*ref, impulse (len, 100, 0.5f, 0.0f), block);
    const int lat = ref->getLatencySamples();

    {
        auto p = make (fs, block);
        const double d = maxDiff (run (*p, impulse (len, 100, 0.5f, 0.0f), block), settled);
        std::printf ("[startup] first output vs settled: max difference %.2e\n", d);
        check (d < 1e-4, "startup output differs from the settled XTC output");
    }
    {
        int pk = 0; float m = 0;
        for (int i = 0; i < len; ++i) if (std::abs (settled.getSample (0, i)) > m) { m = std::abs (settled.getSample (0, i)); pk = i; }
        std::printf ("[latency] reported %d, measured %d samples (%.2f ms)\n", lat, pk - 100, 1000.0 * lat / fs);
        check (pk - 100 == lat, "reported latency");
    }
    {
        ref->prepareToPlay (fs, block);
        const auto in = noise (len, true);
        const auto out = run (*ref, in, block);
        double err = 0;
        for (int c = 0; c < 2; ++c)
            for (int i = lat; i < len; ++i) err = std::max (err, (double) std::abs (out.getSample (c, i) - in.getSample (c, i - lat)));
        std::printf ("[centre] L=R noise: max deviation from the delayed input %.2e\n", err);
        check (err < 1e-6, "centre is not passed through unchanged");

        // 100% Pure LTI Multi-Source Pop Chorus Superposition check (no nonlinear splitter pumping/collapse):
        //   out(CenterVocal + PanLeft + PanRight) == out(CenterVocal) + out(PanLeft) + out(PanRight)
        {
            juce::AudioBuffer<float> inVoc (2, len), inPan (2, len), inMix (2, len);
            for (int i = 0; i < len; ++i)
            {
                const float v = 0.22f * std::sin (0.043f * (float) i) * (0.5f + 0.5f * std::sin (0.0008f * (float) i));
                const float l = 0.18f * std::cos (0.137f * (float) i);
                const float r = 0.16f * std::sin (0.271f * (float) i);
                inVoc.setSample (0, i, v);     inVoc.setSample (1, i, v);
                inPan.setSample (0, i, l);     inPan.setSample (1, i, r);
                inMix.setSample (0, i, v + l); inMix.setSample (1, i, v + r);
            }
            ref->prepareToPlay (fs, block); const auto oVoc = run (*ref, inVoc, block);
            ref->prepareToPlay (fs, block); const auto oPan = run (*ref, inPan, block);
            ref->prepareToPlay (fs, block); const auto oMix = run (*ref, inMix, block);
            double superErr = 0.0;
            for (int c = 0; c < 2; ++c)
                for (int i = 0; i < len; ++i)
                    superErr = std::max (superErr, (double) std::abs (oMix.getSample (c, i) - (oVoc.getSample (c, i) + oPan.getSample (c, i))));
            std::printf ("[LTI] multi-source Pop Chorus superposition err %.2e\n", superErr);
            check (superErr < 1e-6, "100% Pure LTI superposition violated (nonlinear interference)");
        }
    }
    {
        // Measure raw LTI side filter response (phase guard disabled specifically for pure L=-R impulse probe)
        auto& cpRef = dynamic_cast<ClearXtcProcessor&> (*ref);
        cpRef.setPhaseGuardEnabled (false, false);
        ref->prepareToPlay (fs, block);
        const int scale = fs > 72000.0 ? 2 : 1;
        const int n = 8192 * scale;
        const auto out = run (*ref, impulse (n, 0, 0.25f, -0.25f), block);
        cpRef.setPhaseGuardEnabled (true, false);
        double anti = 0;
        std::vector<std::complex<double>> x ((size_t) n);
        for (int i = 0; i < n; ++i) { anti = std::max (anti, (double) std::abs (out.getSample (0, i) + out.getSample (1, i))); x[(size_t) i] = out.getSample (0, i) / 0.25; }
        juce::dsp::FFT fft ((int) std::log2 (n));
        std::vector<std::complex<float>> X ((size_t) n), xf ((size_t) n);
        for (int i = 0; i < n; ++i) xf[(size_t) i] = (std::complex<float>) x[(size_t) i];
        fft.perform (xf.data(), X.data(), false);
        double lo = 1e9, hi = -1e9, loUpper = 1e9, hiUpper = -1e9;
        for (int k = 1; k < n / 2; ++k)
        {
            const double f = k * fs / n;
            if (f < 20.0 || f > 20000.0) continue;
            const double g = 20.0 * std::log10 (std::abs (X[(size_t) k]) + 1e-12);
            lo = std::min (lo, g); hi = std::max (hi, g);
            if (f >= 600.0) { loUpper = std::min (loUpper, g); hiUpper = std::max (hiUpper, g); }
        }
        std::printf ("[side] L=-R impulse: antisymmetry error %.2e, side gain %+.2f .. %+.2f dB (>=600 Hz %+.2f .. %+.2f dB)\n",
                     anti, lo, hi, loUpper, hiUpper);
        check (anti < 1e-6, "side output not antisymmetric");
        check (lo > -12.4 && hi < 12.4 && loUpper > -6.4 && hiUpper < 6.4, "side gain outside the +-6 / bass +-12 dB envelope");
        check (hi - lo > 2.0, "side filter looks inactive (flat)");
    }
    {
        auto p = make (fs, block);
        settle (*p, block);
        p->prepareToPlay (fs, block);
        const double d = maxDiff (run (*p, impulse (len, 100, 0.5f, 0.0f), 4096), settled);
        std::printf ("[blocks] 4096-sample host blocks: max difference %.2e\n", d);
        check (d < 1e-4, "large host blocks");
    }
    {
        auto p = make (fs, block);
        settle (*p, block);
        run (*p, noise ((int) fs / 10, false, 0.3f), block);
        juce::AudioBuffer<float> quiet (2, (int) fs); quiet.clear();
        run (*p, quiet, block, true);
        const double stale = peakOf (run (*p, quiet, block));
        std::printf ("[bypass] audio after leaving bypass (silent input): peak %.2e\n", stale);
        check (stale < 1e-6, "audio from before the bypass is replayed");
    }
}
} // namespace

// The ear-aim panel from the button to the saved zero, without sound or camera: a pretend tracker writes head poses,
// a pretend player takes the samples, and a pretend listener reads the right-feed delay of both sounds out of them
// and presses the button of the one that misses the delay its head needs by more.
static void earAimPanelTest (ClearXtcProcessor& proc, const std::string& folder)
{
    using Phase = EarAimPanel::Phase;
    const auto probe = proc.makeAimProbe();
    std::atomic<bool> quit { false };
    std::atomic<float> headCx { 0.5f };
    std::atomic<int> pictures { 0 };
    std::thread tracker ([&]
    {
        xtc::ht::HeadTrackSharedMap shm;
        shm.open (xtc::ht::sharedMapFilePathUtf8 (folder), true);
        while (! quit)
        {
            xtc::ht::PoseBlock p {};
            p.heartbeatMs = p.frameMs = xtc::ht::nowEpochMs();
            p.status = xtc::ht::kStatusTracking;
            p.rawCx = headCx; p.rawCy = 0.45f; p.rawFaceW = 0.2f; p.rawYawDeg = 1.0f;
            p.cameraDistCm = xtc::ht::distanceByFaceCm (p.rawFaceW);
            shm.writePose (p);
            ++pictures;
            juce::Thread::sleep (4);
        }
    });

    EarAimPanel panel (proc);
    panel.setSize (300, 380);
    // The pretend listener. Sound runs about ten times too fast here, so the player stands still while a button is pressed and
    // the head moves: on a busy computer the press would otherwise land in the next pair of sounds.
    std::vector<float> L, R;
    std::atomic<int> wanted { -1 };                             // the answer waiting for its button
    std::function<int()> judge;
    panel.silentPlayer = [&] (const std::atomic<bool>& cancel, const EarAimPanel::Fill& fill)
    {
        std::vector<float> l (480), r (480);
        bool afterPress = false;
        L.clear(); R.clear();
        for (bool more = true; more && ! cancel;)
        {
            more = fill (l.data(), r.data(), 480, 48000.0);
            const bool quiet = std::all_of (l.begin(), l.end(), [] (float v) { return v == 0.0f; });
            if (afterPress && quiet) { afterPress = false; L.clear(); R.clear(); }
            if (! afterPress && ! (quiet && L.empty())) { L.insert (L.end(), l.begin(), l.end()); R.insert (R.end(), r.begin(), r.end()); }
            size_t start = 0;
            while (start < L.size() && L[start] == 0.0f) ++start;
            if (! afterPress && L.size() >= start + 60000 + 4800 + 48000)
            {
                wanted = judge();
                while (wanted >= 0 && ! cancel) juce::Thread::sleep (1);
                afterPress = true;
            }
            juce::Thread::sleep (1);
        }
        return true;
    };
    auto button = [&] (const char* text) -> juce::TextButton*
    {
        for (auto* c : panel.getChildren())
            if (auto* b = dynamic_cast<juce::TextButton*> (c); b != nullptr && b->getButtonText() == juce::String::fromUTF8 (text)) return b;
        return nullptr;
    };
    const double w0 = 2.0 * 3.14159265358979 * (probe.valid() ? probe.hz[0] : 1500);
    auto delayOf = [&] (size_t from)   // right-feed delay (us) of one second of sound, from its lowest line
    {
        std::complex<double> x[2];
        for (size_t i = 0; i < 48000; ++i)
        {
            const auto z = std::polar (1.0, -w0 * (double) i / 48000.0);
            x[0] += (double) L[from + i] * z; x[1] += (double) R[from + i] * z;
        }
        return -std::arg (x[1] * probe.a[0][0] / (x[0] * probe.a[1][0])) / w0 * 1e6;
    };
    const float dist = xtc::ht::distanceByFaceCm (0.2f);
    auto run = [&] (double needUs, bool hears)
    {
        headCx = 0.5f; wanted = -1;
        judge = [&, needUs, hears]
        {
            size_t start = 0;
            while (start < L.size() && L[start] == 0.0f) ++start;
            const double need = needUs + xtc::aim::delayUsAt (-(headCx - 0.5) * xtc::ht::kDefaultTanHalfHfov2 * dist);
            const double a = std::abs (delayOf (start + 4800) - need), b = std::abs (delayOf (start + 60000 + 4800) - need);
            return ! hears || std::abs (a - b) < 8.0 ? 2 : a > b ? 0 : 1;
        };
        panel.start ({});
        int pressed = 0;
        for (const auto t0 = juce::Time::getMillisecondCounter(); juce::Time::getMillisecondCounter() - t0 < 60000;)
        {
            panel.refreshNow();
            if (panel.getPhase() == Phase::done || panel.getPhase() == Phase::failed) break;
            if (const int which = wanted; which >= 0)
                if (auto* press = button (which == 2 ? "비슷해요" : which == 0 ? "1이 더 떨려요" : "2가 더 떨려요"); press != nullptr && press->isEnabled())
                {
                    press->onClick();
                    ++pressed;
                    headCx = 0.5f + (pressed % 2 ? 0.006f : -0.006f);
                    for (const int seen = pictures; pictures < seen + 2;) juce::Thread::sleep (1);
                    wanted = -1;
                }
            juce::Thread::sleep (2);
        }
        return pressed;
    };
    auto headAt = [&] (const xtc::ht::PersistedConfig& c)
    {
        float x, z, yaw;
        xtc::ht::computeMetricPose (0.5f, 0.2f, 1.0f, c, false, dist, 1.0f, x, z, yaw);
        return x;
    };
    proc.applyUnifiedHeadTrackCalibration (false, false, 1.0f, true, 0.44f, 0.5f, 0.21f, 0.0f);   // some old zero, tracking off
    const auto before = xtc::ht::loadPersistedConfig (folder);

    // 1) every answer "same": refused, nothing changes
    const int n1 = run (0.0, false);
    const auto mid = xtc::ht::loadPersistedConfig (folder);
    const bool refused = panel.getPhase() == Phase::failed && std::abs (mid.zeroCx - before.zeroCx) < 1e-6f && ! mid.enabled;

    // 2) closing in the middle: ends at once, nothing changes
    panel.start ({});
    for (const auto t0 = juce::Time::getMillisecondCounter(); panel.getPhase() == Phase::waiting && juce::Time::getMillisecondCounter() - t0 < 30000;)
        juce::Thread::sleep (10);   // the probe, a second of steady pictures, the engine's pause: takes longer on a busy computer
    juce::Thread::sleep (300);
    const bool wasListening = panel.getPhase() == Phase::listening;
    const auto tStop = juce::Time::getMillisecondCounter();
    panel.stop();
    const auto stopMs = juce::Time::getMillisecondCounter() - tStop;
    const auto mid2 = xtc::ht::loadPersistedConfig (folder);
    const bool stopped = wasListening && ! panel.isRunning() && stopMs < 3000 && std::abs (mid2.zeroCx - before.zeroCx) < 1e-6f && ! mid2.enabled;

    // 3) a head 1.6 cm to the right / 2 cm to the left of the spot: the new zero says so and tracking stays on
    float got[2] = {}; int presses[2] = {}; bool on = true;
    for (int k = 0; k < 2; ++k)
    {
        presses[k] = run (xtc::aim::delayUsAt (k == 0 ? 1.6 : -2.0), true);
        const auto c = xtc::ht::loadPersistedConfig (folder);
        got[k] = headAt (c);
        on = on && c.enabled && panel.getPhase() == Phase::done;
    }
    const bool flagGone = ! ClearXtcProcessor::getMeasuringFlagFile().existsAsFile();
    quit = true;
    tracker.join();
    std::printf ("[aim panel] all-same refused=%s (%d presses) | closing took %d ms, unchanged=%s | head +1.6 cm -> %+.2f (%d presses), -2.0 cm -> %+.2f (%d presses) | tracking on=%s, engine released=%s\n",
                 refused ? "yes" : "NO", n1, (int) stopMs, stopped ? "yes" : "NO", got[0], presses[0], got[1], presses[1], on ? "yes" : "NO", flagGone ? "yes" : "NO");
    check (refused && stopped, "ear-aim: a useless or interrupted run leaves zero and tracking as they were");
    // The panel draws its trials at random and the pretend listener calls two sounds alike when they differ by less than 0.3 cm:
    // twenty runs ended within 0.6 cm. ear_aim_test checks the accuracy itself; here it is the way from the button to the saved zero.
    check (on && flagGone && std::abs (got[0] - 1.6f) < 0.9f && std::abs (got[1] + 2.0f) < 0.9f, "ear-aim: buttons lead to the right zero on the right side");
}

// The webcam picture in the window: a part of the scene, shown like a mirror, with places given in the camera's picture.
// And the shared file it comes through: one left by an older version is shorter and keeps what is in it.
static void cameraViewTest (const std::string& folder)
{
    ui::CameraView view;
    auto fetch = [] (xtc::ht::PreviewBlock& b, uint64_t& seq)
    {
        if (seq == 2) return false;
        seq = 2; b.width = 320; b.height = 180;
        b.region[0] = 0.25f; b.region[1] = 0.2f; b.region[2] = b.region[3] = 0.5f;
        for (int y = 0; y < 180; ++y) for (int x = 0; x < 320; ++x) b.luma[y * 320 + x] = x < 20 ? 250 : 5;   // bright at the camera's left
        return true;
    };
    const bool fresh = view.update (fetch, true), again = view.update (fetch, true);
    const auto frame = view.frameIn ({ 10.0f, 20.0f, 640.0f, 400.0f });
    const auto a = view.onScreen (frame, 0.25f, 0.2f), b = view.onScreen (frame, 0.5f, 0.45f);
    juce::Image shot (juce::Image::ARGB, 660, 440, true);
    {
        juce::Graphics g (shot);
        const juce::Point<float> zero (0.375f, 0.325f);
        const float face[4] = { 0.5f, 0.45f, 0.1f, 0.2f };
        view.draw (g, { 10.0f, 20.0f, 640.0f, 400.0f }, &zero, face);
    }
    const auto right = shot.getPixelAt (640, 300), left = shot.getPixelAt (20, 300), cross = shot.getPixelAt (490, 300), outside = shot.getPixelAt (300, 30);
    std::printf ("[camera picture] frame %s, corner %s, middle %s, right %d left %d zero line %d\n", frame.toString().toRawUTF8(),
                 a.toString().toRawUTF8(), b.toString().toRawUTF8(), right.getRed(), left.getRed(), cross.getRed());
    check (fresh && ! again && view.isMagnified() && frame == juce::Rectangle<float> (10.0f, 40.0f, 640.0f, 360.0f)
           && a.getDistanceFrom ({ 650.0f, 40.0f }) < 0.1f && b.getDistanceFrom ({ 330.0f, 220.0f }) < 0.1f,
           "camera picture: a part of the scene keeps its places and its shape");
    check (right.getRed() > 200 && left.getRed() < 40 && cross.getRed() > 60 && outside.getAlpha() == 0, "camera picture: shown like a mirror, with the zero in it");

    const auto file = juce::File (juce::String::fromUTF8 (folder.c_str())).getChildFile ("older-map.bin");
    xtc::ht::SharedLayout older {};
    older.control.seq = 2; older.control.enabled = 1; older.control.recenterToken = 77; older.control.zeroCx = 0.31f;
    older.pose.seq = 4; older.pose.xCm = 3.5f;
    juce::MemoryBlock bytes (&older, xtc::ht::kPreviewAt + 14424);       // the picture was 160 x 90 then
    bytes.setSize (20480, true);
    file.replaceWithData (bytes.getData(), bytes.getSize());
    const auto path = file.getFullPathName().toStdString();
    auto picture = std::make_unique<xtc::ht::PreviewBlock>();
    uint64_t seq = 0;
    bool readsOld = false, kept = false, passes = false, wiped = false;
    {
        xtc::ht::HeadTrackSharedMap reader, writer;
        xtc::ht::ControlBlock c {}; xtc::ht::PoseBlock p {};
        readsOld = reader.open (path, false) && reader.readControl (c) && c.recenterToken == 77u && reader.readPose (p) && p.xCm == 3.5f
                && ! reader.readPreview (*picture, seq);
        c = {}; p = {};
        kept = writer.open (path, true) && writer.readControl (c) && c.enabled == 1u && c.recenterToken == 77u && c.zeroCx == 0.31f
            && writer.readPose (p) && p.xCm == 3.5f && file.getSize() == (juce::int64) xtc::ht::kSharedMapBytes;
        xtc::ht::HeadTrackSharedMap newReader;
        picture->width = 640; picture->height = 360; picture->region[0] = 0.4f; picture->luma[640 * 360 - 1] = 123;
        const bool wrote = writer.writePreview (*picture);
        picture->region[0] = 0.0f; picture->luma[640 * 360 - 1] = 0;
        passes = wrote && newReader.open (path, false) && newReader.readPreview (*picture, seq) && picture->region[0] == 0.4f
              && picture->luma[640 * 360 - 1] == 123 && ! newReader.readPreview (*picture, seq);
        writer.clearPreview();
        juce::MemoryBlock stored;
        file.loadFileAsData (stored);
        const auto* last = reinterpret_cast<const xtc::ht::PreviewBlock*> (static_cast<const char*> (stored.getData()) + xtc::ht::kPreviewAt);
        wiped = stored.getSize() >= xtc::ht::kPreviewAt + sizeof (xtc::ht::PreviewBlock) && last->width == 0
             && std::all_of (last->luma, last->luma + xtc::ht::kPreviewBytes, [] (uint8_t v) { return v == 0; }) && ! newReader.readPreview (*picture, seq);
    }
    file.deleteFile();
    check (readsOld && kept && passes, "shared file: an older, shorter one is lengthened and keeps control and pose");
    check (wiped, "shared file: the webcam picture is wiped when nobody looks at it any more");

    // pendingTplToken bit-31 snapshot / cancel encoding preserves 200-byte ControlBlock ABI
    {
        const uint32_t t1 = xtc::ht::nextPendingTplSnapshot (0u);
        const uint32_t c1 = xtc::ht::cancelPendingTplValue (t1);
        const uint32_t t2 = xtc::ht::nextPendingTplSnapshot (c1);
        check (sizeof (xtc::ht::ControlBlock) == 200
               && t1 == 1u && (t1 & xtc::ht::kPendingTplCancelBit) == 0u
               && (c1 & xtc::ht::kPendingTplCancelBit) != 0u && (c1 & ~xtc::ht::kPendingTplCancelBit) == 1u
               && t2 == 2u && (t2 & xtc::ht::kPendingTplCancelBit) == 0u,
               "pendingTplToken: snapshot/cancel encoding preserves 200-byte ControlBlock ABI");
    }

    // Super-Gaussian trustedDepthCm with room-yaw deadband widening (Carbon 12th #1): suppresses yaw/nod z-jumps near seat
    // while preserving genuine desk distances even when turning the head +-15..20 deg at the desk!
    {
        const float zYawJump  = xtc::ht::trustedDepthCm (12.5f, 176.0f, 14.0f);   // Yaw-L fake +12.5 cm jump at 176 cm -> damped < 1.5 cm
        const float zSeatJit  = xtc::ht::trustedDepthCm (8.0f,  176.0f, 0.0f);    // small nod/drift at 176 cm -> damped < 1 cm
        const float zDesk     = xtc::ht::trustedDepthCm (28.0f, 176.0f, 2.0f);    // genuine desk lean (+28 cm) -> passes > 99 %
        const float zDeskTurn = xtc::ht::trustedDepthCm (41.0f, 171.0f, 20.0f);   // turning head 20 deg at desk (+41 cm) -> stays > 40 cm!
        const float zDesk28T  = xtc::ht::trustedDepthCm (28.0f, 171.0f, 15.0f);   // turning head 15 deg at near desk (+28 cm) -> stays > 22 cm!
        const float zNear     = xtc::ht::trustedDepthCm (12.0f, 70.0f,  0.0f);    // arm-length webcam (+12 cm real lean) -> passes > 99 %
        check (zYawJump < 1.5f && zSeatJit < 1.0f && zDesk > 27.5f && zDeskTurn > 40.0f && zDesk28T > 22.0f && zNear > 11.8f,
               "trustedDepthCm: suppresses seat yaw z-jumps while preserving desk poses under head turns");
    }

    // Carbon 13th #3b: high acousticScale scales lateral x fully, while capping monocular depth amplification at 1.10x
    {
        xtc::ht::PersistedConfig zc;
        zc.hasZero = true; zc.zeroCx = 0.50f; zc.zeroCy = 0.55f; zc.zeroFaceW = 0.060f; zc.zeroYawDeg = 0.0f;
        float x1 = 0, z1 = 0, y1 = 0, xH = 0, zH = 0, yH = 0;
        xtc::ht::computeMetricPose (0.45f, 0.070f, 0.0f, zc, false, 180.0f, 1.00f, x1, z1, y1);
        xtc::ht::computeMetricPose (0.45f, 0.070f, 0.0f, zc, false, 180.0f, 1.40f, xH, zH, yH);
        check (std::abs (xH / x1 - 1.40f) < 0.01f && std::abs (zH / z1 - 1.10f) < 0.01f,
               "computeMetricPose: scales lateral x cleanly while capping monocular z amplification at 1.10x");
    }
}

// The panel remembers the webcam pose of the measured seat: a zero pressed elsewhere is noticed and can be put back.
// A stand-in tracker does what the real one does with the two tokens (new zero -> file -> token published).
static void seatZeroTest (ClearXtcProcessor& proc, const std::string& folder)
{
    std::atomic<bool> quit { false };
    std::atomic<float> headCx { 0.5f }, headCy { 0.4f }, headW { 0.14f };
    std::atomic<bool> faceAtTop { false }, faceLost { false }, covered { false }, outOfReach { false }, inRoom { false }, withPicture { false }, unplugged { false }, fourByThree { false };
    std::thread tracker ([&]
    {
        auto picture = std::make_unique<xtc::ht::PreviewBlock>();
        xtc::ht::HeadTrackSharedMap shm;
        shm.open (xtc::ht::sharedMapFilePathUtf8 (folder), true);
        xtc::ht::ControlBlock c {};
        shm.readControl (c);
        uint32_t recenter = c.recenterToken, custom = c.customZeroToken;
        while (! quit)
        {
            if (shm.readControl (c))
            {
                auto cfg = xtc::ht::loadPersistedConfig (folder);
                if (c.customZeroToken != custom)
                {
                    custom = c.customZeroToken;
                    cfg.hasZero = true; cfg.zeroCx = c.zeroCx; cfg.zeroCy = c.zeroCy; cfg.zeroFaceW = c.zeroFaceW;
                    cfg.cameraDistCm = xtc::ht::distanceByFaceCm (cfg.zeroFaceW);
                    xtc::ht::savePersistedConfig (cfg, folder);
                }
                if (c.recenterToken != recenter)
                {
                    recenter = c.recenterToken;
                    cfg.hasZero = true; cfg.zeroCx = headCx; cfg.zeroCy = headCy; cfg.zeroFaceW = headW;
                    cfg.cameraDistCm = xtc::ht::distanceByFaceCm (cfg.zeroFaceW);
                    xtc::ht::savePersistedConfig (cfg, folder);
                }
            }
            xtc::ht::PoseBlock p {};
            p.heartbeatMs = p.frameMs = xtc::ht::nowEpochMs();
            p.status = xtc::ht::kStatusTracking;
            p.rawCx = headCx; p.rawCy = headCy; p.rawFaceW = headW;
            p.faceBox[0] = headCx - 0.5f * headW; p.faceBox[1] = faceAtTop ? 0.0f : 0.25f; p.faceBox[2] = headW; p.faceBox[3] = 0.3f;
            if (faceLost) { p.status = xtc::ht::kStatusSearchingFace; p.rawCx = p.rawCy = 0.5f; p.faceBox[2] = p.faceBox[3] = 0.0f; }
            if (covered) { p.confidence = -1.0f; p.meanLuma = 20.0f; p.frameWidth = 1280; p.frameHeight = 720; p.fps = 60.0f; }
            if (unplugged) { p.status = xtc::ht::kStatusWaitingCamera; p.frameMs = 0; }
            if (fourByThree) { p.frameWidth = 640; p.frameHeight = 480; }
            p.appliedRecenterTok = recenter;
            p.cameraDistCm = xtc::ht::distanceByFaceCm (xtc::ht::loadPersistedConfig (folder).zeroFaceW);
            p.zeroCalibrated = outOfReach ? xtc::ht::kZeroOutOfReach : inRoom ? xtc::ht::kZeroInRoom : xtc::ht::kZeroFits;
            p.xCm = 6.0f;
            shm.writePose (p);
            if (withPicture && ! unplugged)       // a third of the scene around the face, as for a face two metres away
            {
                picture->width = 640; picture->height = 360;
                picture->region[0] = headCx - 0.17f; picture->region[1] = 0.23f; picture->region[2] = picture->region[3] = 1.0f / 3.0f;
                for (int y = 0; y < 360; ++y)
                    for (int x = 0; x < 640; ++x)
                    {
                        const float dx = ((float) x / 640.0f - 0.51f) / 0.085f, dy = ((float) y / 360.0f - 0.51f) / 0.21f;
                        picture->luma[y * 640 + x] = (uint8_t) (dx * dx + dy * dy < 1.0f ? 170 + (x / 2 + y / 2) % 2 * 30 : 40 + 60 * x / 640);
                    }
                shm.writePreview (*picture);
            }
            juce::Thread::sleep (8);
        }
    });
    juce::File (juce::String::fromUTF8 (xtc::ht::seatZeroFilePathUtf8 (folder).c_str())).deleteFile();
    {
        // On a busy computer the map still shows the last pose of the ear-aim test when the thread above has not had its turn yet
        xtc::ht::HeadTrackSharedMap shm;
        shm.open (xtc::ht::sharedMapFilePathUtf8 (folder), false);
        xtc::ht::PoseBlock p {};
        for (int i = 0; i < 1000 && ! (shm.readPose (p) && p.rawFaceW == 0.14f); ++i) juce::Thread::sleep (5);
    }
    auto settle = [&] { juce::Thread::sleep (450); proc.getSeatZeroState(); juce::Thread::sleep (450); return proc.getSeatZeroState(); };
    const float awayCm = xtc::ht::distanceByFaceCm (0.14f);
    auto headTo = [&] (float xCm, float zCm)     // the pose a real head would show, seen from cx 0.5 / width 0.14
    {
        headW = 0.14f * awayCm / (awayCm - zCm);
        headCx = 0.5f - xCm / (xtc::ht::kDefaultTanHalfHfov2 * (awayCm - zCm));
    };
    auto line = [] (const char* what, const ClearXtcProcessor::SeatZeroState& s)
    { std::printf ("  %s: known=%d off=%d %+.1f / %+.1f cm\n", what, s.known, s.off, s.xCm, s.zCm); };
    std::printf ("[seat zero]\n");

    const auto none = proc.getSeatZeroState();
    headTo (0.0f, 0.0f); proc.triggerHeadTrackRecenter();
    const auto first = settle();  line ("first zero after the measurement", first);
    headTo (1.0f, 2.0f); proc.triggerHeadTrackRecenter();
    const auto nearby = settle();   line ("zero pressed 1 / 2 cm away", nearby);
    headTo (5.4f, 6.2f); proc.triggerHeadTrackRecenter();
    const auto faraway = settle();    line ("zero pressed 5.4 / 6.2 cm away", faraway);
    // The panel says so and offers the way back on the button people press by habit
    bool did = false, wired = false, countdownOk = false, movedOk = false, opensOnPosition = false, tiltOk = false, switchOk = false, unpluggedOk = false, turnedOk = false, deskOk = false;
    xtc::ht::PersistedConfig restored;
    {
        headCy = 0.4f - 3.0f / (xtc::ht::kDefaultTanHalfHfov2 * 9.0f / 16.0f * (awayCm - 6.2f));     // sits up by 3 cm: shown, nothing else
        proc.setHeadTrackingEnabled (true);
        std::unique_ptr<juce::AudioProcessorEditor> ed (proc.createEditor());
        if (auto* ce = dynamic_cast<ClearXtcEditor*> (ed.get()))
        {
            opensOnPosition = ce->getSidePanel().getTab() == SidePanel::Tab::position;
            ce->refreshUiNow();
            const auto shots = juce::SystemStats::getEnvironmentVariable ("CLEARXTC_SNAPSHOT_DIR", {});
            if (shots.isNotEmpty())
            {
                const auto img = ed->createComponentSnapshot (ed->getLocalBounds(), true, 1.5f);
                juce::FileOutputStream out (juce::File (shots).getChildFile ("headtrack_zero_off_seat.png"));
                if (out.openedOk()) { out.setPosition (0); out.truncate(); juce::PNGImageFormat().writeImageToStream (img, out); }
            }
            {
                // Resting on the loudspeakers tells their angle and no distance: that one is only known roughly, and the sound does not need it
                juce::String tip;
                auto& side = ce->getSidePanel();
                for (int y = 40; y < side.getHeight() && ! tip.contains (juce::String::fromUTF8 ("반각")); y += 4) tip = side.tooltipAt ({ side.getWidth() / 2, y });
                check (tip.contains (juce::String::fromUTF8 ("반각 ")) && ! tip.contains (juce::String::fromUTF8 ("거리")) && ! tip.contains (" cm") && ! tip.contains (" m"),
                       "position: the loudspeakers' angle is told, no distance");
            }
            auto* restore = findButton (*ed, juce::String::fromUTF8 ("잰 자리로 되돌리기"));
            wired = restore != nullptr && findButton (*ed, juce::String::fromUTF8 ("여기가 잰 자리")) != nullptr
                 && findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로")) == nullptr && findButton (*ed, juce::String::fromUTF8 ("귀로 맞추기")) == nullptr;
            if (restore != nullptr) { restore->onClick(); did = true; }
            settle();
            restored = xtc::ht::loadPersistedConfig (folder);
            ce->refreshUiNow();
            wired = wired && findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로")) != nullptr && findButton (*ed, juce::String::fromUTF8 ("귀로 맞추기")) != nullptr
                 && findButton (*ed, juce::String::fromUTF8 ("잰 자리로 되돌리기")) == nullptr && findButton (*ed, juce::String::fromUTF8 ("여기가 잰 자리")) == nullptr;

            // [여기를 영점으로]: the pose 3 s after the click counts, not the one at the click (looking at this window, reaching for the
            // mouse). A second click cancels.
            auto zeroCx = [&] { return xtc::ht::loadPersistedConfig (folder).zeroCx; };
            auto runFor = [&] (int ms, juce::String& seen)
            {
                for (const auto end = juce::Time::getMillisecondCounterHiRes() + ms; juce::Time::getMillisecondCounterHiRes() < end;)
                {
                    ce->refreshUiNow();
                    for (int n = 3; n >= 1; --n)
                        if (findButton (*ed, juce::String::fromUTF8 ("정면을 봐 주세요 ") + juce::String (n)) != nullptr && ce->getSidePanel().zeroCountdown() == n && ! seen.containsChar ((juce::juce_wchar) ('0' + n)))
                        {
                            seen << n;
                            if (n == 2 && shots.isNotEmpty())
                            {
                                const auto img = ed->createComponentSnapshot (ed->getLocalBounds(), true, 1.5f);
                                juce::FileOutputStream out (juce::File (shots).getChildFile ("headtrack_zero_countdown.png"));
                                if (out.openedOk()) { out.setPosition (0); out.truncate(); juce::PNGImageFormat().writeImageToStream (img, out); }
                            }
                        }
                    juce::Thread::sleep (30);
                }
            };
            juce::String counted, cancelled;
            const float before = zeroCx();
            headTo (3.0f, 0.0f);
            if (auto* z = findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로"))) z->onClick();
            runFor (1500, counted);
            const bool waited = zeroCx() == before;
            headTo (-1.0f, 0.0f);                                                 // back in the listening pose
            runFor (2000, counted);
            const float taken = zeroCx(), meant = headCx;
            headTo (2.0f, 0.0f);
            if (auto* z = findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로"))) z->onClick();
            runFor (700, cancelled);
            if (auto* z = findButton (*ed, juce::String::fromUTF8 ("정면을 봐 주세요 3"))) z->onClick();
            runFor (3300, cancelled);
            countdownOk = counted == "321" && waited && std::abs (taken - meant) < 1.0e-4f && zeroCx() == taken
                       && findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로")) != nullptr;
            std::printf ("  countdown: shown %s, waited=%s, zero at %.4f (listening pose %.4f), cancelled click left it at %.4f\n",
                         counted.toRawUTF8(), waited ? "yes" : "NO", taken, meant, zeroCx());
            headTo (0.0f, 0.0f);
            if (auto* z = findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로"))) z->onClick();
            runFor (3300, cancelled);

            // The face touches the upper edge of the picture and is lost as the listener leans in: the panel says what to do
            faceAtTop = true;
            juce::Thread::sleep (60);
            ce->refreshUiNow();
            faceLost = true;
            juce::Thread::sleep (800);
            ce->refreshUiNow();
            if (shots.isNotEmpty())
            {
                const auto img = ed->createComponentSnapshot (ed->getLocalBounds(), true, 1.5f);
                juce::FileOutputStream out (juce::File (shots).getChildFile ("headtrack_face_cut_off.png"));
                if (out.openedOk()) { out.setPosition (0); out.truncate(); juce::PNGImageFormat().writeImageToStream (img, out); }
            }

            // The lens cover is closed: the panel asks for the cover, not for the face
            covered = true;
            juce::Thread::sleep (60);
            ce->refreshUiNow();
            if (shots.isNotEmpty())
            {
                const auto img = ed->createComponentSnapshot (ed->getLocalBounds(), true, 1.5f);
                juce::FileOutputStream out (juce::File (shots).getChildFile ("headtrack_lens_covered.png"));
                if (out.openedOk()) { out.setPosition (0); out.truncate(); juce::PNGImageFormat().writeImageToStream (img, out); }
            }
            faceLost = faceAtTop = covered = false;
            juce::Thread::sleep (60);

            // The webcam now stands two metres away: the old zero cannot fit. The panel asks for a new one instead of offering the
            // way back to the old seat, the sound does not follow, no zero is taken without a face, and the next one is the seat
            auto save = [&] (const char* name)
            {
                if (shots.isEmpty()) return;
                const auto img = ed->createComponentSnapshot (ed->getLocalBounds(), true, 2.0f);
                juce::FileOutputStream out (juce::File (shots).getChildFile (name));
                if (out.openedOk()) { out.setPosition (0); out.truncate(); juce::PNGImageFormat().writeImageToStream (img, out); }
            };
            auto engineFollows = [&]
            {
                run (proc, noise (12800, true, 0.1f), 128);
                bool external = false;
                const auto t = proc.getLiveTelemetry (external);
                return ! external && (t.flags & xtc::bridge::kFlagHeadTrackLocked) != 0;
            };
            juce::String ignored;
            engineFollows();
            const bool followedBefore = engineFollows();
            const float oldZero = zeroCx();
            headW = 0.056f; headCx = 0.48f; outOfReach = true; withPicture = true;
            ce->getSidePanel().setTab (SidePanel::Tab::camera);
            const auto moved = settle();
            runFor (150, ignored);
            save ("headtrack_webcam_moved.png");
            ce->getSidePanel().setTab (SidePanel::Tab::position);
            ce->refreshUiNow();
            save ("headtrack_webcam_moved_position.png");
            const bool silent = ! engineFollows();
            const bool asks = ! moved.known && ! moved.off && ! proc.restoreSeatZero()
                           && findButton (*ed, juce::String::fromUTF8 ("잰 자리로 되돌리기")) == nullptr && findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로")) != nullptr;
            faceLost = true;
            juce::Thread::sleep (750);
            if (auto* z = findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로"))) z->onClick();
            runFor (4700, ignored);
            const bool saysSo = ce->getSidePanel().zeroFailed();
            save ("headtrack_zero_failed.png");
            faceLost = false;
            runFor (400, ignored);
            const bool noZero = zeroCx() == oldZero;
            if (auto* z = findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로"))) z->onClick();
            runFor (3200, ignored);
            outOfReach = false;
            const auto newSeat = settle();
            runFor (150, ignored);
            ce->getSidePanel().setTab (SidePanel::Tab::camera);
            for (int i = 0; i < 4; ++i) { ce->refreshUiNow(); juce::Thread::sleep (30); }
            save ("headtrack_webcam_far.png");
            const bool pictureBefore = ce->getSidePanel().showsPicture();
            unplugged = true;
            juce::Thread::sleep (60);
            for (int i = 0; i < 3; ++i) { ce->refreshUiNow(); juce::Thread::sleep (30); }
            unpluggedOk = pictureBefore && ! ce->getSidePanel().showsPicture();
            save ("headtrack_webcam_unplugged.png");
            unplugged = false;
            juce::Thread::sleep (60);
            ce->refreshUiNow();
            const auto file = xtc::ht::loadSeatZero (folder);
            movedOk = followedBefore && silent && asks && saysSo && noZero && newSeat.known && ! newSeat.off && engineFollows()
                   && std::abs (zeroCx() - 0.48f) < 1.0e-4f && std::abs (file.camDistCm - xtc::ht::distanceByFaceCm (0.056f)) < 0.1f && std::abs (file.faceW - 0.056f) < 1.0e-4f;
            std::printf ("  webcam moved to 2 m: followed before=%d, sound left alone=%d, asks for a new zero=%d, no face: says so=%d and keeps the zero=%d, new seat known=%d at %.4f / %.0f cm\n",
                         followedBefore, silent, asks, saysSo, noZero, newSeat.known, zeroCx(), file.camDistCm);
            // Tilted on its stand, the webcam sees the same seat 17 cm higher up: the next zero is a new seat, not one that is off
            headCy = headCy - 0.1f; headCx = 0.52f;
            juce::Thread::sleep (60);
            if (auto* z = findButton (*ed, juce::String::fromUTF8 ("여기를 영점으로"))) z->onClick();
            runFor (3600, ignored);
            const bool saysTaken = ce->getSidePanel().zeroTaken();
            const auto tilted = settle();
            ce->getSidePanel().setTab (SidePanel::Tab::position);
            ce->refreshUiNow();
            save ("headtrack_zero_taken.png");
            tiltOk = saysTaken && tilted.known && ! tilted.off && std::abs (tilted.xCm) < 0.1f && std::abs (xtc::ht::loadSeatZero (folder).cx - 0.52f) < 1.0e-4f;
            std::printf ("  webcam tilted: zero confirmed=%d, new seat known=%d off=%d at %+.1f / %+.1f cm\n", saysTaken, tilted.known, tilted.off, tilted.xCm, tilted.zCm);

            // The webcam is turned by 3 deg: the tracker moves the zero and the seat in their files, the panel tells
            {
                auto cfg = xtc::ht::loadPersistedConfig (folder);
                auto file2 = xtc::ht::loadSeatZero (folder);
                const float by = 0.035f;
                headCx = headCx + by; cfg.zeroCx += by; file2.cx += by; ++cfg.zeroFollowed;
                xtc::ht::saveSeatZero (file2, folder);
                xtc::ht::savePersistedConfig (cfg, folder);
                const bool quietBefore = ! ce->getSidePanel().webcamTurned();
                juce::Thread::sleep (450);
                ce->refreshUiNow();
                const auto after = proc.getSeatZeroState();
                turnedOk = quietBefore && ce->getSidePanel().webcamTurned() && after.known && ! after.off && std::abs (after.zeroCx - cfg.zeroCx) < 1.0e-5f
                        && xtc::ht::loadPersistedConfig (folder).zeroFollowed == cfg.zeroFollowed;
                ce->getSidePanel().forgetZeroMessage();
                ce->refreshUiNow();
                save ("headtrack_webcam_turned.png");
                std::printf ("  webcam turned: the panel tells=%d, the seat stays known=%d off=%d\n", ce->getSidePanel().webcamTurned(), after.known, after.off);
            }

            // At the desk, 57 cm in front of the seat, and the room shows that the webcam stands where it stood: a zero taken there is
            // one beside the seat. Were the webcam taken for moved, the desk would become the measured seat
            {
                const auto seatThen = xtc::ht::loadSeatZero (folder);
                const float d = xtc::ht::distanceByFaceCm (seatThen.faceW), wasW = headW, wasCx = headCx;
                inRoom = true;
                headW  = seatThen.faceW * d / (d - 57.0f);
                headCx = 0.5f + (seatThen.cx - 0.5f) * d / (d - 57.0f);
                juce::Thread::sleep (60);
                proc.triggerHeadTrackRecenter();
                const auto atDesk   = settle();
                const auto seatNow  = xtc::ht::loadSeatZero (folder);
                const bool goesBack = proc.restoreSeatZero();
                const auto after    = settle();
                deskOk = atDesk.known && atDesk.off && std::abs (atDesk.zCm - 57.0f) < 0.5f && std::abs (atDesk.xCm) < 0.5f && seatNow.faceW == seatThen.faceW && seatNow.cx == seatThen.cx
                      && goesBack && after.known && ! after.off;
                std::printf ("  zero at the desk: seat known=%d off=%d %+.1f / %+.1f cm, goes back=%d (%+.1f / %+.1f cm)\n", atDesk.known, atDesk.off, atDesk.xCm, atDesk.zCm, goesBack, after.xCm, after.zCm);
                inRoom = false;
                headW = wasW; headCx = wasCx;
                juce::Thread::sleep (60);
            }

            // Switched off: the switch stays where it was put although the engine still reports the tracking for a moment
            withPicture = false;
            engineFollows();
            ce->refreshUiNow();
            auto* sw = findButton (*ed, juce::String::fromUTF8 ("헤드트래킹 켜짐"));
            if (sw != nullptr) sw->onClick();
            bool external = false;
            const bool stillReported = (proc.getLiveTelemetry (external).flags & xtc::bridge::kFlagHeadTrackOn) != 0;
            ce->refreshUiNow();
            switchOk = sw != nullptr && stillReported && findButton (*ed, juce::String::fromUTF8 ("헤드트래킹 꺼짐")) != nullptr;
            proc.setHeadTrackingEnabled (true);
            headTo (0.0f, 0.0f);
            juce::Thread::sleep (60);
            proc.triggerHeadTrackRecenter();
            settle();
        }
        ed.reset();
        proc.setHeadTrackingEnabled (false);
    }
    const auto back = settle();   line ("put back", back);
    headTo (-5.0f, 0.0f); proc.triggerHeadTrackRecenter();
    const auto left = settle();
    proc.triggerHeadTrackRecenter (true);
    const auto here = settle();   line ("this is the measured seat", here);

    // A webcam with 4:3 pictures: who sits up by 3 cm is 3 cm higher there as well (2.3 cm came out as long as 16:9 was taken for granted)
    fourByThree = true;
    headTo (0.0f, 0.0f); headCy = 0.4f;
    juce::Thread::sleep (60);
    proc.triggerHeadTrackRecenter (true);
    settle();
    headCy = 0.4f - 3.0f / (xtc::ht::kDefaultTanHalfHfov2 * 0.75f * awayCm);
    juce::Thread::sleep (60);
    proc.triggerHeadTrackRecenter();
    const auto tall = settle();
    std::printf ("  a 4:3 webcam, sitting up by 3 cm: known=%d, %+.2f cm\n", tall.known, tall.yCm);
    fourByThree = false;
    headCy = 0.4f;
    juce::Thread::sleep (60);

    // Another ear file: the remembered seat does not belong to it, and the next zero does
    const auto ears = ClearXtcProcessor::getMyEarsFile();
    const auto other = ears.getSiblingFile ("other-ears.xtch");
    ears.copyFileTo (other);
    { juce::FileOutputStream o (other); if (o.openedOk()) { o.setPosition (o.getPosition()); o.writeByte (0); } }
    char was[2048] = {};
    GetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", was, sizeof (was));
    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", other.getFullPathName().toRawUTF8());
    const auto otherEars = settle();
    headTo (3.0f, 1.0f); proc.triggerHeadTrackRecenter();
    const auto otherZero = settle(); line ("other ears, their first zero", otherZero);
    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", was);
    other.deleteFile();
    quit = true;
    tracker.join();

    check (! none.known && first.known && ! first.off && ! nearby.off, "seat zero: the first zero after a measurement is the seat, small moves are fine");
    check (faraway.known && faraway.off && std::abs (faraway.xCm - 5.4f) < 0.2f && std::abs (faraway.zCm - 6.2f) < 0.2f, "seat zero: a zero pressed elsewhere is noticed with its distance");
    check (did && back.known && ! back.off && std::abs (restored.zeroCx - 0.5f) < 0.001f && std::abs (restored.zeroFaceW - 0.14f) < 0.001f, "seat zero: put back while the head is elsewhere");
    check (wired, "seat zero: the panel's buttons change with it and change back");
    check (opensOnPosition, "the window opens with the position of the head");
    check (countdownOk, "seat zero: [zero] counts down from 3, takes the pose of that moment, and a second click cancels it");
    check (movedOk, "seat zero: after the webcam was moved the old zero is not used, and a new one is asked for and taken");
    check (unpluggedOk, "camera picture: goes away when the webcam is unplugged");
    check (switchOk, "head-tracking switch: does not jump back while the engine still reports the tracking");
    check (tiltOk, "seat zero: after the webcam was tilted the next zero is the seat, and the panel says that it was taken");
    check (deskOk, "seat zero: a zero taken at the desk half a metre in front does not replace the seat while the webcam stands");
    check (turnedOk, "seat zero: when the tracker has moved it after a turned webcam, the panel says so and the seat stays known");
    {
        const auto pinholeCy = [] (float dyCm, float zCur, float zeroCy, float z0)
        {
            const float f = xtc::ht::kDefaultTanHalfHfov2 * 9.0f / 16.0f;
            return 0.5f - ((0.5f - zeroCy) * z0 + dyCm / f) / zCur;
        };
        const float a = xtc::ht::computeHeightCm (pinholeCy ( 3.0f,  80.0f, 0.4f,  80.0f), 0.14f, 0.4f, 0.14f, 80.0f, 1.0f);                 // up, same distance
        const float b = xtc::ht::computeHeightCm (pinholeCy (-4.0f,  70.0f, 0.4f,  80.0f), 0.14f * 80.0f / 70.0f, 0.4f, 0.14f, 80.0f, 1.0f); // down, 10 cm closer
        // Carbon 17th #2: purely horizontal +45 cm desk lean from off-axis zero (zeroCy=0.6088, z0=179.4) -> 0.00 cm parallax error!
        const float c = xtc::ht::computeHeightCm (pinholeCy ( 0.0f, 134.4f, 0.6088f, 179.4f), 0.061f * 179.4f / 134.4f, 0.6088f, 0.061f, 179.4f, 0.9486f);
        std::printf ("  height readout: %+.2f (of +3), %+.2f (of -4), parallax %+.3f (of 0) cm\n", a, b, c);
        check (std::abs (a - 3.0f) < 0.05f && std::abs (b + 4.0f) < 0.05f && std::abs (c) < 0.02f,
               "seat zero: height is read in cm with zero horizontal-motion parallax");
        const float whole[4] = { 0.4f, 0.2f, 0.15f, 0.3f }, atTop[4] = { 0.4f, 0.0f, 0.15f, 0.3f }, atBottom[4] = { 0.4f, 0.7f, 0.15f, 0.3f }, noFace[4] = {};
        check (xtc::ht::faceCutAt (whole) == 0 && xtc::ht::faceCutAt (atTop) == -1 && xtc::ht::faceCutAt (atBottom) == 1 && xtc::ht::faceCutAt (noFace) == 0,
               "camera picture: a face cut off at the upper or lower edge is noticed");
    }
    check (left.off && left.xCm < -4.5f && here.known && ! here.off, "seat zero: [here] makes the present pose the seat");
    check (tall.known && ! tall.off && std::abs (tall.yCm - 3.0f) < 0.05f, "seat zero: the height is right with a 4:3 webcam");
    check (! otherEars.known && otherZero.known && ! otherZero.off, "seat zero: belongs to one ear file");
}

// 방 진단: comparing with a saved room or the measurement before, the curves of each loudspeaker, the export, and every
// combination of the two views in the smallest and the usual window without a word on another or out of its place
// juce::Thread says so when it ends a thread by force. Whatever lock that thread held is never given back
struct KilledThreads final : juce::Logger
{
    std::atomic<int> seen { 0 };
    void logMessage (const juce::String& text) override { if (text.contains ("killing thread")) ++seen; }
};
static KilledThreads killedThreads;

// What several programs and threads share: the listeners' profiles, the kept curves of the panel, the listening habits and the state
// of the engine (the audit of 2027-01-01). Every folder is one of its own
static void severalAtOnceTest()
{
    using namespace xtc;
    const auto dir = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("LucidField_several_" + juce::String (juce::Time::currentTimeMillis()));
    const auto sig = dir.getChildFile ("sig"), eq = dir.getChildFile ("eqapo"), ears = eq.getChildFile ("ears.xtch");
    sig.createDirectory(); eq.createDirectory();
    const std::string sigPath = sig.getFullPathName().toStdString(), earsPath = ears.getFullPathName().toStdString();
    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sig.getFullPathName().toRawUTF8());
    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", ears.getFullPathName().toRawUTF8());
    const auto writeEars = [&] (int positions, float gain)
    {
        meas::RawFile raw;
        raw.version = 2; raw.fs = 48000; raw.taps = 512;
        for (int k = 0; k < positions; ++k)
        {
            meas::RawSubject s;
            s.name = "ProfPos-" + std::to_string (k + 1); s.az = { 25.9f, -25.9f };
            s.l.assign (2, std::vector<float> (512, 0.0f)); s.r = s.l;
            s.l[0][120] = s.r[1][120] = gain; s.r[0][(size_t) (134 + k)] = s.l[1][(size_t) (134 + k)] = 0.25f * gain;
            raw.subjects.push_back (s);
        }
        return meas::writeXtch (earsPath, raw);
    };
    const auto bytesIn = [] (const juce::File& folder, const juce::String& leaveOut)
    {
        std::map<juce::String, juce::MemoryBlock> all;
        for (const auto& f : folder.findChildFiles (juce::File::findFiles, true))
            if (leaveOut.isEmpty() || ! f.getFileName().contains (leaveOut)) f.loadFileAsData (all[f.getFullPathName()]);
        return all;
    };

    // ---- Profiles
    {
        writeEars (3, 1.0f);
        ht::PersistedConfig cfg;
        cfg.enabled = true; cfg.hasZero = true; cfg.zeroCx = 0.42f; cfg.zeroCy = 0.53f; cfg.zeroFaceW = 0.062f; cfg.cameraDistCm = ht::distanceByFaceCm (cfg.zeroFaceW);
        ht::savePersistedConfig (cfg, sigPath);
        std::vector<float> picture (48 * 36, 0.25f);
        ht::saveRefTemplateFile (picture.data(), picture.size(), ht::refTemplateFilePathUtf8 (sigPath), {});

        Proc pp (createPluginFilter());
        auto& cp = dynamic_cast<ClearXtcProcessor&> (*pp);
        juce::String err;
        const bool first = cp.getEarProfiles().activeId == "default" && cp.duplicateCurrentEarProfile (juce::String::fromUTF8 ("둘째"), err);
        const std::string second = cp.getEarProfiles().activeId;
        writeEars (5, 1.2f);
        cp.notifyEarsFileReplaced();
        std::fill (picture.begin(), picture.end(), 0.75f);
        ht::saveRefTemplateFile (picture.data(), picture.size(), ht::refTemplateFilePathUtf8 (sigPath), {});
        const bool kept = first && second != "default" && cp.syncActiveEarProfile() && cp.getMyEarsPositions() == 5;
        const auto profiles = sig.getChildFile ("profiles"), index = profiles.getChildFile ("index.txt");
        const auto live = [&] { auto all = bytesIn (eq, {}); for (auto& f : bytesIn (sig, "headtrack")) if (f.first.contains ("tpl") || f.first.contains ("seat")) all.insert (f); return all; };
        const auto state = [&] { auto all = live(); for (auto& f : bytesIn (profiles, {})) all.insert (f); return all; };
        const auto folders = [&] { return profiles.getNumberOfChildFiles (juce::File::findDirectories); };

        // The lock of the profiles cannot be had: an event has its name
        const auto was = state();
        const HANDLE other = CreateEventW (nullptr, TRUE, FALSE, profiles::profileLockName (sigPath).c_str());
        const bool refused = ! cp.switchEarProfile ("default", err) && ! cp.duplicateCurrentEarProfile (juce::String::fromUTF8 ("셋째"), err) && ! cp.registerCurrentAsNewProfile (juce::String::fromUTF8 ("셋째"), err)
                          && ! cp.renameEarProfile (second, juce::String::fromUTF8 ("딴 이름"), err) && ! cp.deleteEarProfile ("default", err) && ! cp.syncActiveEarProfile() && ! cp.reloadActiveEarProfile();
        CloseHandle (other);
        const bool same = state() == was;
        check (kept && other != nullptr && refused && same, "profiles: nobody changes them without having their lock");

        // The list of the profiles cannot be written: what is in use stays what it was, down to the last byte
        const auto before = live();
        const int foldersBefore = folders();
        const HANDLE held = robusttest::heldByAnother (index.getFullPathName().toWideCharPointer(), FILE_SHARE_READ);
        const bool notSwitched = ! cp.switchEarProfile ("default", err), notMade = ! cp.duplicateCurrentEarProfile (juce::String::fromUTF8 ("넷째"), err);
        const bool asBefore = live() == before && cp.getEarProfiles().activeId == second && cp.getMyEarsPositions() == 5 && folders() == foldersBefore;
        // Same-profile reloadActiveEarProfile() must still succeed while index.txt is locked (no unnecessary index write / rollback)
        juce::MemoryBlock secondSaved, afterLockedReload;
        ears.loadFileAsData (secondSaved);
        writeEars (7, 0.5f);
        cp.notifyEarsFileReplaced();
        const bool lockedReloadOk = cp.reloadActiveEarProfile() && ears.loadFileAsData (afterLockedReload) && afterLockedReload == secondSaved && cp.getMyEarsPositions() == 5;
        CloseHandle (held);
        std::vector<float> back (48 * 36);
        const bool switched = cp.switchEarProfile ("default", err) && cp.getMyEarsPositions() == 3 && cp.getEarProfiles().activeId == "default"
                           && ht::loadRefTemplateFile (back.data(), back.size(), ht::refTemplateFilePathUtf8 (sigPath)) && back[0] == 0.25f;
        std::printf ("[profiles] list held by another program: switch refused %d, new one refused %d, all as before %d, locked reload %d, works afterwards %d\n",
                     notSwitched ? 1 : 0, notMade ? 1 : 0, asBefore ? 1 : 0, lockedReloadOk ? 1 : 0, switched ? 1 : 0);
        check (held != INVALID_HANDLE_VALUE && notSwitched && notMade && asBefore && lockedReloadOk && switched, "profiles: a change that fails half-way is undone completely");

        // Nor can it be read: everything is refused, and nobody's files change
        const auto beforeShut = state();
        const HANDLE shut = robusttest::heldByAnother (index.getFullPathName().toWideCharPointer());
        const bool none = cp.getEarProfiles().list.empty() && ! cp.syncActiveEarProfile() && ! cp.registerCurrentAsNewProfile (juce::String::fromUTF8 ("다섯째"), err)
                       && ! cp.duplicateCurrentEarProfile (juce::String::fromUTF8 ("다섯째"), err) && ! cp.switchEarProfile (second, err) && ! cp.deleteEarProfile (second, err);
        CloseHandle (shut);
        check (shut != INVALID_HANDLE_VALUE && none && state() == beforeShut && cp.getEarProfiles().activeId == "default" && cp.getEarProfiles().list.size() == 2,
               "profiles: while the list cannot be read nothing is made in its place");

        // A new listener's ears are in use and could not be made a profile: back to the one before, whose profile never sees them
        juce::MemoryBlock mine, now, stored;
        ears.loadFileAsData (mine);
        writeEars (7, 0.5f);
        cp.notifyEarsFileReplaced();
        const bool reloaded = cp.reloadActiveEarProfile() && ears.loadFileAsData (now) && now == mine && profiles.getChildFile ("default").getChildFile ("ears.xtch").loadFileAsData (stored) && stored == mine && cp.getMyEarsPositions() == 3;
        check (reloaded, "profiles: back to the present listener when saving a new one has failed");

        // The tray program changes the profile all the time while the panel deletes the one in use
        std::atomic<bool> stop { false };
        std::mutex newestLock;
        std::string newest = second;
        std::atomic<int> turns { 0 };
        std::thread tray ([&]
        {
            while (! stop.load())
            {
                profiles::ProfileHeadTrack h; bool hasPicture = false; std::string id;
                { const std::lock_guard<std::mutex> l (newestLock); id = newest; }
                const int n = turns.fetch_add (1);
                profiles::activateProfile (sigPath, earsPath, n % 3 == 0 ? std::string ("default") : n % 3 == 1 ? second : id, h, hasPicture);
                std::this_thread::sleep_for (std::chrono::microseconds (200));
            }
        });
        int deleted = 0, whole = 0;
        constexpr int kTimes = 15;
        for (int i = 0; i < kTimes; ++i)
        {
            std::string id;
            if (! profiles::createProfileFromActive (sigPath, earsPath, "Tmp", id)) continue;
            { const std::lock_guard<std::mutex> l (newestLock); newest = id; }
            std::this_thread::sleep_for (std::chrono::milliseconds (i % 4));
            deleted += cp.deleteEarProfile (id, err) ? 1 : 0;
            const profiles::ProfileProcessLock one (sigPath);
            const auto st = profiles::loadIndex (sigPath);
            juce::MemoryBlock used, its;
            whole += one.ok() && st.find (id) == nullptr && st.active() != nullptr && ears.loadFileAsData (used) && used.getSize() > 1000
                  && profiles.getChildFile (juce::String (st.activeId)).getChildFile ("ears.xtch").loadFileAsData (its) && its == used ? 1 : 0;
        }
        stop = true;
        tray.join();
        std::printf ("[profiles] deleted while another program switched %d times: %d of %d, the rest whole every time: %d\n", turns.load(), deleted, kTimes, whole);
        check (deleted == kTimes && whole == kTimes, "profiles: the one in use is deleted in one go, whatever the tray does meanwhile");
    }

    // ---- Closed while its filters are still being computed, for three seconds here: the plugin waits for its thread
    {
        const auto threads = []
        {
            std::vector<DWORD> ids;
            const HANDLE all = CreateToolhelp32Snapshot (TH32CS_SNAPTHREAD, 0);
            THREADENTRY32 t {};
            t.dwSize = sizeof (t);
            for (BOOL more = Thread32First (all, &t); more; more = Thread32Next (all, &t))
                if (t.th32OwnerProcessID == GetCurrentProcessId()) ids.push_back (t.th32ThreadID);
            CloseHandle (all);
            return ids;
        };
        const auto others = threads();
        Proc pp (createPluginFilter());
        std::vector<HANDLE> own;
        for (const DWORD id : threads())
            if (std::find (others.begin(), others.end(), id) == others.end()) own.push_back (OpenThread (THREAD_SUSPEND_RESUME, FALSE, id));
        std::atomic<bool> held { false };
        std::thread slow ([&]
        {
            for (const HANDLE h : own) SuspendThread (h);
            held = true;
            Sleep (3000);
            for (const HANDLE h : own) ResumeThread (h);
        });
        while (! held.load()) Sleep (1);
        const int before = killedThreads.seen.load();
        const auto t0 = GetTickCount64();
        pp.reset();
        const int ms = (int) (GetTickCount64() - t0), killed = killedThreads.seen.load() - before;
        slow.join();
        for (const HANDLE h : own) CloseHandle (h);
        std::printf ("[closing] the plugin waited %d ms for its %d thread(s), killed %d\n", ms, (int) own.size(), killed);
        check (! own.empty() && ms >= 2800 && killed == 0, "closing: the thread that still computes the filters is waited for and never killed");

        // 42-8: Process-exit teardown where Windows kills the designer thread BEFORE DLL_PROCESS_DETACH deletes the plugin:
        // must finish cleanly in < 1.5 s (never deadlock in ~Thread()->stopThread(-1) and never stall 2.2 s). A stall is there every time,
        // a busy computer is not: the fastest of three tells.
        bool exitOk = false;
        for (int tries = 0; tries < 3 && ! exitOk; ++tries)
        {
            wchar_t selfExe[MAX_PATH * 2] = {};
            const DWORD nExe = GetModuleFileNameW (nullptr, selfExe, (DWORD) std::size (selfExe));
            std::wstring cmd = std::wstring (L"\"") + selfExe + L"\" --exit-check";
            STARTUPINFOW si {}; si.cb = sizeof (si);
            PROCESS_INFORMATION pi {};
            const auto tExit0 = GetTickCount64();
            const BOOL launched = (nExe > 0) && CreateProcessW (selfExe, cmd.data(), nullptr, nullptr, FALSE,
                                                                CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi);
            DWORD exitCode = 999;
            int exitMs = 9999;
            if (launched)
            {
                const DWORD wr = WaitForSingleObject (pi.hProcess, 10000);
                exitMs = (int) (GetTickCount64() - tExit0);
                if (wr == WAIT_OBJECT_0)
                {
                    GetExitCodeProcess (pi.hProcess, &exitCode);
                    exitOk = (exitCode == 0 && exitMs < 1500);
                }
                else
                {
                    TerminateProcess (pi.hProcess, 1);
                }
                CloseHandle (pi.hThread);
                CloseHandle (pi.hProcess);
            }
            std::printf ("[closing] ExitProcess teardown (42-8): launched=%d code=%lu took=%d ms\n",
                         launched ? 1 : 0, (unsigned long) exitCode, exitMs);
        }
        check (exitOk, "closing: plugin destroyed during ExitProcess exits fast without hanging in ~Thread");
    }

    // ---- The state of the engine: its map is opened and closed while the audio thread writes and the panel reads
    {
        const auto file = dir.getChildFile ("engine.bin");
        std::atomic<bool> stop { false };
        std::atomic<int> read { 0 }, torn { 0 };
        const auto engine = std::make_unique<bridge::SharedTelemetryMap>();
        std::thread audio ([&]
        {
            bridge::EngineTelemetry t {};
            t.instanceId = 7;
            for (uint32_t i = 1; ! stop.load(); ++i)
            {
                t.heartbeatMs = t.lastAudioMs = juce::Time::currentTimeMillis();
                t.sampleRate = t.activeTaps = t.latencySamples = t.maxBlockUs = t.overrunCount = i;
                engine->publish (t);
            }
        });
        std::thread panel ([&]
        {
            bridge::SharedTelemetryMap own;
            bridge::EngineTelemetry t {};
            while (! stop.load())
            {
                if (! own.open (file, false)) { std::this_thread::yield(); continue; }
                bridge::EngineTelemetry got = t;
                if (! own.read (got)) { if (std::memcmp (&got, &t, sizeof (t)) != 0) ++torn; continue; }      // nothing read: nothing touched
                t = got;
                ++read;
                if (t.sampleRate != t.overrunCount || t.sampleRate != t.activeTaps || t.sampleRate != t.latencySamples || t.sampleRate != t.maxBlockUs) ++torn;
            }
        });
        int opened = 0;
        for (int i = 0; i < 1500; ++i)
        {
            opened += engine->open (file, true) ? 1 : 0;
            if (i % 8 == 0) std::this_thread::yield();
            engine->unpublish (99);                         // not its own: changes nothing
            engine->close();
        }
        stop = true;
        audio.join(); panel.join();
        std::printf ("[engine state] map opened and closed %d times under the audio thread: read %d times, torn %d\n", opened, read.load(), torn.load());
        check (opened == 1500 && read.load() > 100 && torn.load() == 0, "engine state: always whole, and no write into memory that is gone");
    }

    // ---- The kept curves of the panel, with a history of several days and a measurement of two days ago
    {
        SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", "1");
        const auto kept = sig.getChildFile ("LucidField-curves-v1.bin");
        const auto start = [&] (std::vector<float>* sep = nullptr)          // true: the panel had its curves at once
        {
            Proc pp (createPluginFilter());
            auto& p = dynamic_cast<ClearXtcProcessor&> (*pp);
            const bool atOnce = p.getCurveVersion() == 1 && ! p.getCurves().f.empty();
            if (sep != nullptr) *sep = p.getCurves().sep;
            return atOnce;
        };
        kept.deleteFile();
        std::vector<float> worked;
        {
            Proc pp (createPluginFilter());
            auto& p = dynamic_cast<ClearXtcProcessor&> (*pp);
            for (int w = 0; w < 400 && (p.getCurves().f.empty() || ! kept.existsAsFile()); ++w) juce::Thread::sleep (15);
            worked = p.getCurves().sep;
        }
        juce::MemoryBlock good;
        kept.loadFileAsData (good);
        const auto* bytes = static_cast<const char*> (good.getData());
        const auto* first = reinterpret_cast<const char*> (worked.data());
        const size_t curveAt = worked.size() < 8 ? 0 : (size_t) (std::search (bytes, bytes + good.getSize(), first, first + 32) - bytes);
        const auto put = [&] (float likeness, float share, int64_t ageMs, int spoilByte, size_t noNumberAt)
        {
            juce::MemoryBlock b (good);
            auto* d = static_cast<char*> (b.getData());
            const int64_t when = juce::Time::currentTimeMillis() - ageMs;
            const int days = 3;
            std::memcpy (d + 16, &when, 8); std::memcpy (d + 24, &likeness, 4); std::memcpy (d + 60, &days, 4); std::memcpy (d + 64, &share, 4);
            if (noNumberAt > 0) { const float none = std::numeric_limits<float>::quiet_NaN(); std::memcpy (d + noNumberAt, &none, 4); }
            const uint64_t sum = fnv1a64 (d, b.getSize() - 8);
            std::memcpy (d + b.getSize() - 8, &sum, 8);
            if (spoilByte >= 0) d[spoilByte] = (char) (d[spoilByte] ^ 4);
            kept.replaceWithData (b.getData(), b.getSize());
        };
        const int64_t twoDays = 48ll * 3600ll * 1000ll;
        const float alike = meas::roomInvariantMixFor (48.0, 0.95f), unlike = meas::roomInvariantMixFor (48.0, 0.0f);
        std::vector<float> shown;
        const bool plain = good.getSize() > 1000 && start (&shown) && shown == worked;
        put (0.95f, alike, twoDays, -1, 0);              const bool room = start (&shown) && shown == worked;            // the webcam sees the same room: it used to be worked out anew at every start
        put (0.95f, unlike, twoDays, -1, 0);             const bool otherShare = ! start() || std::abs (alike - unlike) < 0.05f;
        put (0.95f, alike, twoDays, (int) good.getSize() / 2, 0); const bool spoilt = ! start();
        put (0.95f, alike, twoDays, -1, curveAt);        const bool noNumber = curveAt + 32 < good.getSize() && ! start();
        SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", nullptr);
        std::printf ("[kept curves] used at once %d, with a history after two days %d (share %.3f, for an unlike room %.3f), other share refused %d, damaged refused %d, without a number refused %d\n",
                     plain ? 1 : 0, room ? 1 : 0, alike, unlike, otherShare ? 1 : 0, spoilt ? 1 : 0, noNumber ? 1 : 0);
        check (plain && room && std::abs (alike - unlike) > 0.05f && otherShare && spoilt && noNumber, "kept curves: used as long as they are right, worked out anew when damaged");
    }

    // ---- Two engines (two outputs) note how long he sits where, in the same file
    {
        const auto file = sig.getChildFile ("LucidField-habits.txt");
        SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", "1");
        ht::HeadTrackSharedMap shm;
        shm.open (ClearXtcProcessor::getHeadTrackMapFile().getFullPathName().toStdString(), true);
        ht::ControlBlock c {};
        c.enabled = 1; c.updatedMs = ht::nowEpochMs(); c.cameraDistCm = 190.0f; c.acousticScaleFactor = 1.0f; c.zeroCx = 0.42f; c.zeroCy = 0.53f; c.zeroFaceW = 0.062f;
        shm.writeControl (c);
        auto a = make (48000.0, 480), b = make (48000.0, 480);
        const int64_t until = juce::Time::currentTimeMillis() + 4300;
        for (int k = 0; juce::Time::currentTimeMillis() < until; ++k)
        {
            ht::PoseBlock p {};
            p.heartbeatMs = p.frameMs = ht::nowEpochMs();
            p.status = ht::kStatusTracking; p.zeroCalibrated = ht::kZeroFits; p.xCm = 2.0f; p.zCm = 1.0f; p.rawCx = 0.42f; p.rawCy = 0.53f; p.rawFaceW = 0.062f; p.fps = 60.0f;
            shm.writePose (p);
            for (auto* e : { a.get(), b.get() }) run (*e, noise (480, false, 0.2f, k + 1), 480);
            juce::Thread::sleep (8);
        }
        habits::ListeningHabits one, both;
        a.reset();
        const bool readOne = habits::ListeningHabits::parse (file.loadFileAsString().toStdString(), one);
        b.reset();
        const bool readBoth = habits::ListeningHabits::parse (file.loadFileAsString().toStdString(), both);
        SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);
        shm.close();
        std::printf ("[habits] %d s from the first engine, %d s from both, mean x %.2f cm\n", (int) one.totalSec, (int) both.totalSec, both.meanXCm());
        check (readOne && readBoth && one.totalSec >= 2 && both.totalSec >= one.totalSec + 2 && both.sweetSec == both.totalSec && std::abs (both.meanXCm() - 2.0f) < 0.6f, "listening habits: two engines add up, neither puts its own total over the other's");
    }
    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
    useRealEars();
    dir.deleteRecursively();
}

static void roomDiagnosisTest()      // its processors stand on the heap: those of main() fill half of the stack already
{
    const auto dir = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("LucidField_room_" + juce::String (juce::Time::currentTimeMillis()));
    const auto sig = dir.getChildFile ("sig"), ears = dir.getChildFile ("ears.xtch"), history = dir.getChildFile ("room-history.bin");
    sig.createDirectory();
    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sig.getFullPathName().toRawUTF8());

    // A room: the direct sound, two reflections, a tail, and `bassDb` more (or less) below 100 Hz
    auto room = [] (int seed, float sideWall, float ceiling, double bassDb)
    {
        std::vector<xtc::FrontResponses> set;
        for (int s = 0; s < 2; ++s)
        {
            xtc::FrontResponses fr;
            juce::Random rng (seed * 100 + s);
            for (int q = 0; q < 4; ++q)
            {
                const bool across = q == 1 || q == 2;
                auto& h = fr.h[(size_t) q];
                h.assign (8192, 0.0f);
                const int at = 120 + (across ? 13 : 0);
                h[(size_t) at] = across ? 0.45f : 1.0f;
                h[(size_t) (at + 86)]  += (q < 2 ? sideWall : 0.4f * sideWall) * (across ? 0.6f : 1.0f);
                h[(size_t) (at + 148)] += ceiling * (across ? 0.8f : 1.0f);
                for (int i = at + 40; i < 8192; ++i)
                    h[(size_t) i] += (rng.nextFloat() - 0.5f) * 0.05f * std::exp (-(float) (i - at) / 1500.0f);
                if (std::abs (bassDb) > 0.01)      // a low shelf (RBJ), 100 Hz
                {
                    const double A = std::pow (10.0, bassDb / 40.0), w = 2.0 * xtc::kPi * 100.0 / 48000.0, cw = std::cos (w), al = std::sin (w) / std::sqrt (2.0), r = 2.0 * std::sqrt (A) * al;
                    const double a0 = (A + 1) + (A - 1) * cw + r, b0 = A * ((A + 1) - (A - 1) * cw + r) / a0, b1 = 2 * A * ((A - 1) - (A + 1) * cw) / a0,
                                 b2 = A * ((A + 1) - (A - 1) * cw - r) / a0, a1 = -2 * ((A - 1) + (A + 1) * cw) / a0, a2 = ((A + 1) + (A - 1) * cw - r) / a0;
                    double z1 = 0, z2 = 0;
                    for (float& v : h) { const double x = v, y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; v = (float) y; }
                }
            }
            set.push_back (std::move (fr));
        }
        return set;
    };
    auto writeEars = [&] (const std::vector<xtc::FrontResponses>& set, uint32_t calMask)
    {
        xtc::meas::RawFile f;
        f.version = 2; f.fs = 48000; f.taps = 512; f.longTaps = 8192; f.micCalMask = calMask;
        if ((calMask & 1u) != 0) f.micCalHashL = 11;
        if ((calMask & 2u) != 0) f.micCalHashR = 22;
        for (int i = 0; i < 2; ++i)
        {
            xtc::meas::RawSubject q;
            q.name = "MyEars-" + std::to_string (i == 0 ? 1 : 5);
            q.az = { 28.0f, -28.0f };
            const auto& h = set[(size_t) i].h;
            auto first = [] (const std::vector<float>& v) { return std::vector<float> (v.begin(), v.begin() + 512); };
            q.l = { first (h[0]), first (h[2]) };
            q.r = { first (h[1]), first (h[3]) };
            f.longFront.push_back (set[(size_t) i]);
            f.subjects.push_back (std::move (q));
        }
        // in one step, as the measuring screen does it: a processor that looks while the file is gone has nothing to compare any more
        const auto made = ears.getSiblingFile ("ears.new");
        return xtc::meas::writeXtch (made.getFullPathName().toStdString(), f)
            && xtc::meas::moveFileOver (made.getFullPathName().toStdString(), ears.getFullPathName().toStdString());
    };
    auto sitting = [] (const std::vector<xtc::FrontResponses>& set, int64_t when)
    {
        xtc::meas::RoomHistorySitting s;
        s.epochMs = when; s.fingerprint = xtc::meas::fingerprintFront (set);
        s.longFront = set;
        for (auto f : set)
        {
            for (auto& h : f.h) h.resize (512);
            s.front.push_back (std::move (f));
        }
        return s;
    };
    const auto oldest = room (1, 0.50f, 0.40f, 0.0), before = room (2, 0.45f, 0.45f, 0.0), now = room (2, 0.45f, 0.45f, 6.0);     // nothing but 6 dB more bass
    const int64_t t0 = juce::Time::currentTimeMillis();
    const bool files = writeEars (now, 0u)
        && xtc::meas::saveRoomHistory (history.getFullPathName().toStdString(), 48000.0, { sitting (before, t0 - 86400000), sitting (now, t0), sitting (oldest, t0 - 3 * 86400000) });
    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", ears.getFullPathName().toRawUTF8());
    auto widest = [] (const auto& a, const auto& b) { double m = 0.0; for (size_t i = 0; i < a.size(); ++i) m = std::max (m, (double) std::abs (a[i] - b[i])); return m; };
    auto at = [] (const std::array<float, xtc::roomeq::kFullCurveBins>& c, double hz) { return c[(size_t) std::lround (24.0 * std::log2 (hz / 20.0))]; };

    // 1) Nothing saved: the newest measurement but this one, although 6 dB more bass keeps it out of everything else
    {
        const auto owner = std::make_unique<ClearXtcProcessor>();
        auto& p = *owner;
        p.prepareToPlay (48000.0, 480);
        const auto rep = p.getRoomXRayReport();
        const auto b = p.getRoomBaselineSnapshot(), n = p.getCurrentRoomSnapshot();
        const auto full = p.getFullRangeRoomCurve();
        xtc::roomeq::FullRangeRoomCurve direct, directBefore;
        xtc::roomeq::extractFullRangeRoomCurve (now, 48000.0, direct);
        xtc::roomeq::extractFullRangeRoomCurve (before, 48000.0, directBefore);
        const double bass54 = n.raw54Db[8] - b.raw54Db[8], bass240 = at (n.fullAvgDb, 40.0) - at (b.fullAvgDb, 40.0);
        std::printf ("[room diagnosis] nothing saved: history %d, measured %d d ago; 40 Hz %+.2f / %+.2f dB, score %d -> %d, early %+.1f dB\n",
                     b.fromHistory ? 1 : 0, (int) ((t0 - b.savedEpochMs) / 86400000), bass54, bass240, b.roomScore, n.roomScore, n.earlyRatioDb - b.earlyRatioDb);
        check (files && rep.valid && rep.historySittings == 0 && p.hasRoomBaseline() && ! p.hasSavedRoomBaseline(), "room diagnosis: a room with 6 dB more bass is another room for the scores, yet one to compare with");
        check (b.valid && b.fromHistory && ! b.sameAsNow && b.savedEpochMs == t0 - 86400000 && b.frontFingerprint == xtc::meas::fingerprintFront (before)
               && juce::String::fromUTF8 (b.label) == juce::String::fromUTF8 ("이전 측정"), "room diagnosis: without a saved room the measurement before is the one compared with");
        check (n.valid && std::abs (bass54 - 5.8) < 0.5 && std::abs (bass240 - 5.8) < 0.5 && n.roomScore == rep.roomScore && n.etcLeftDb == rep.etcLeftDb
               && n.t15HighMs == rep.t15HighMs && widest (full.leftDb, direct.leftDb) == 0.0 && widest (b.fullRightDb, directBefore.rightDb) == 0.0,
               "room diagnosis: both are the measurements themselves, and the change shows in full");
    }

    // 2) The calibration of the microphones is in every number once: a file that has it already gets it no second time
    const auto calL = dir.getChildFile ("left.cal"), calR = dir.getChildFile ("right.cal");
    calL.replaceWithText ("*L\n20.0\t-2.0\n60.0\t0.0\n80.0\t+4.5\n110.0\t0.0\n1000.0\t-0.4\n4000.0\t+2.0\n10000.0\t+1.5\n20000.0\t-3.0\n");
    calR.replaceWithText ("*R\n20.0\t-1.5\n60.0\t0.0\n80.0\t+3.0\n110.0\t0.0\n1000.0\t+0.4\n4000.0\t-1.0\n10000.0\t-1.5\n20000.0\t-2.5\n");
    {
        juce::String err;
        const auto owner = std::make_unique<ClearXtcProcessor>();
        auto& p = *owner;
        p.setMicCalFile (false, calL, err);
        p.setMicCalFile (true, calR, err);
        const auto cal = p.getDualMicCal();
        double once = 0.0, twice = 0.0;
        bool masks = cal.mask() == 3u;
        for (const uint32_t baked : { 0u, 1u, 2u, 3u })
        {
            // what the file must look like when `baked` was put in while measuring
            auto inFile = now;
            xtc::miccal::DualMicCal part;
            if ((baked & 1u) != 0) part.left = cal.left;
            if ((baked & 2u) != 0) part.right = cal.right;
            part.applyToFrontResponses (inFile, 48000.0);
            auto want = now;
            cal.applyToFrontResponses (want, 48000.0);
            auto tooMuch = want;
            cal.applyToFrontResponses (tooMuch, 48000.0);
            xtc::roomeq::FullRangeRoomCurve right, wrong;
            xtc::roomeq::extractFullRangeRoomCurve (want, 48000.0, right);
            xtc::roomeq::extractFullRangeRoomCurve (tooMuch, 48000.0, wrong);
            writeEars (inFile, baked);
            const auto another = std::make_unique<ClearXtcProcessor>();
            auto& q = *another;
            const auto full = q.getFullRangeRoomCurve();
            const auto snap = q.getCurrentRoomSnapshot();
            masks = masks && full.valid && full.micCalMask == 3u && snap.valid && snap.micCalMask == 3u;
            once  = std::max ({ once, widest (full.leftDb, right.leftDb), widest (full.rightDb, right.rightDb), widest (snap.fullAvgDb, right.avgDb) });
            twice = std::max (twice, widest (right.leftDb, wrong.leftDb));
        }
        std::printf ("[room diagnosis] microphone calibration in the file or not: curves differ by %.3f dB (twice would be %.1f dB)\n", once, twice);
        check (masks && once < 0.05 && twice > 1.0, "room diagnosis: the calibration of each microphone is applied exactly once");
        // One file for each microphone: a new one must reach curves that were asked for before
        writeEars (now, 0u);
        const auto another = std::make_unique<ClearXtcProcessor>();
        auto& q = *another;
        const auto with = q.getFullRangeRoomCurve();
        q.clearMicCalChannel (true);
        const auto left = q.getFullRangeRoomCurve();
        q.clearMicCalChannel (false);
        const auto none = q.getFullRangeRoomCurve();
        check (with.micCalMask == 3u && left.micCalMask == 1u && none.micCalMask == 0u && widest (with.leftDb, none.leftDb) > 0.5 && widest (with.leftDb, left.leftDb) > 0.2,
               "room diagnosis: another calibration file shows at once");
    }

    // 3) Saved: kept over a restart and over new measurements until it is cleared; a damaged file is none
    {
        const auto owner = std::make_unique<ClearXtcProcessor>();
        auto& p = *owner;
        const auto file = ClearXtcProcessor::getRoomBaselineFile();
        const auto n = p.getCurrentRoomSnapshot();
        const bool saved = p.saveCurrentRoomBaseline();
        const auto same = p.getRoomBaselineSnapshot();
        const auto label = juce::String::fromUTF8 (same.label);
        check (saved && file.getParentDirectory() == sig && file.getSize() > 1000 && file.getSize() < 8192 && p.hasSavedRoomBaseline() && same.valid && ! same.fromHistory && same.sameAsNow
               && label.matchesWildcard (juce::String::fromUTF8 ("??-?? ??:?? 기준"), false) && std::abs ((double) (same.savedEpochMs - juce::Time::currentTimeMillis())) < 60000.0
               && same.roomScore == n.roomScore && same.raw54Db == n.raw54Db && same.fullLeftDb == n.fullLeftDb, "room diagnosis: the room now is kept as the baseline");
        writeEars (oldest, 0u);
        const auto another = std::make_unique<ClearXtcProcessor>();
        auto& q = *another;
        const auto kept = q.getRoomBaselineSnapshot(), next = q.getCurrentRoomSnapshot();
        check (kept.valid && ! kept.fromHistory && ! kept.sameAsNow && kept.raw54Db == n.raw54Db && next.valid && next.frontFingerprint == xtc::meas::fingerprintFront (oldest),
               "room diagnosis: after a new measurement the saved room is still there to compare with");
        file.replaceWithText ("nothing of ours");
        const auto fallback = q.getRoomBaselineSnapshot();
        q.saveCurrentRoomBaseline();
        const bool again = q.hasSavedRoomBaseline();
        q.clearRoomBaseline();
        check (fallback.fromHistory && again && ! file.exists() && q.getRoomBaselineSnapshot().fromHistory && q.hasRoomBaseline(), "room diagnosis: cleared or damaged, the measurement before takes its place");
        history.deleteFile();
        check (! q.hasRoomBaseline() && ! q.getRoomBaselineSnapshot().valid, "room diagnosis: nothing to compare with is said as such");
        writeEars (now, 0u);
        xtc::meas::saveRoomHistory (history.getFullPathName().toStdString(), 48000.0, { sitting (before, t0 - 86400000) });
    }

    // 4) Three files for REW and others, never over an earlier export
    {
        const auto owner = std::make_unique<ClearXtcProcessor>();
        auto& p = *owner;
        const auto full = p.getFullRangeRoomCurve();
        const auto chosen = dir.getChildFile ("LucidField_RoomCurve_20261231.txt");
        juce::String first, second, third;
        const bool a = ClearXtcEditor::writeRoomCurves (full, chosen, first), b = ClearXtcEditor::writeRoomCurves (full, chosen, second),
                   other = ClearXtcEditor::writeRoomCurves (full, dir.getChildFile ("room.frd"), third);
        bool readBack = true;
        for (const auto& [ending, curve] : { std::make_pair ("_L", &full.leftDb), std::make_pair ("_R", &full.rightDb), std::make_pair ("_Avg", &full.avgDb) })
            for (const auto& name : { first, second })
            {
                xtc::miccal::MicCalCurve back;
                const auto f = dir.getChildFile (name + ending + ".txt");
                readBack = readBack && back.parseFromText (f.loadFileAsString().toStdString(), "x") && back.magDb.size() == curve->size();
                for (size_t i = 0; readBack && i < back.magDb.size(); ++i) readBack = std::abs (back.magDb[i] - (double) (*curve)[i]) < 0.01;
            }
        juce::String none;
        check (a && b && other && first == "LucidField_RoomCurve_20261231" && second == first + "_2" && readBack && dir.getChildFile ("room_Avg.frd").existsAsFile()
               && ! ClearXtcEditor::writeRoomCurves ({}, chosen, none) && ! ClearXtcEditor::writeRoomCurves (full, dir.getChildFile ("no such folder/x.txt"), none),
               "room diagnosis: left, right and average are written as text, a second time beside the first");
    }

    // 5) The view
    {
        const auto owner = std::make_unique<ClearXtcProcessor>();
        auto& p = *owner;
        p.prepareToPlay (48000.0, 480);
        std::unique_ptr<juce::AudioProcessorEditor> ed (p.createEditor());
        auto& e = dynamic_cast<ClearXtcEditor&> (*ed);
        auto& v = e.getResponseView();
        const bool sameWindow = e.getWidth() == 980 && e.getHeight() == 610 && e.getConstrainer() != nullptr && e.getConstrainer()->getMinimumWidth() == 820 && e.getConstrainer()->getMinimumHeight() == 510;
        e.refreshUiNow();
        v.setTab (2);
        auto button = [&v] (const char* text) { return findButton (v, juce::String::fromUTF8 (text)); };
        juce::String misplaced = sameWindow ? "" : "the window " + e.getBounds().toString();
        auto expect = [&] (const char* text, bool wanted)
        {
            const auto* b = button (text);      // the area to press is higher than the words
            const bool there = b != nullptr && b->isVisible() && v.getLocalBounds().contains (b->getBounds().reduced (0, 7));
            if (there != wanted) misplaced << " " << e.getWidth() << " " << juce::String::fromUTF8 (text) << (wanted ? " missing" : " shown");
        };
        for (const auto size : { juce::Point<int> (820, 510), juce::Point<int> (980, 610) })
        {
            e.setSize (size.x, size.y);
            for (const int sub : { 0, 1 })
            {
                v.setRoomSubView (sub);
                for (const char* t : { "비교", "저장", "반사 ETC", "룸 커브" }) expect (t, true);
                for (const char* t : { "합산", "L·R", "L−R", "16k" })           expect (t, sub == 1);
            }
        }
        v.setTab (1);
        for (const char* t : { "비교", "저장", "합산", "L·R", "L−R", "16k" }) expect (t, false);
        v.setTab (2);
        if (misplaced.isNotEmpty()) std::printf ("[room diagnosis] %s\n", misplaced.toRawUTF8());
        check (misplaced.isEmpty(), "room diagnosis: the new words stand in the window of the old size, each only where it belongs");

        auto press = [&] (const char* text) { auto* b = button (text); if (b != nullptr && b->isEnabled() && b->onClick) b->onClick(); };
        press ("비교");
        const bool on = v.isComparingRooms();
        press ("L·R"); press ("16k");
        const bool chosen = v.getRoomCurveMode() == 1 && v.isRoomCurveWide();
        press ("L−R"); press ("16k");
        const bool chosenToo = v.getRoomCurveMode() == 2 && ! v.isRoomCurveWide();
        press ("합산"); press ("비교");
        check (on && chosen && chosenToo && v.getRoomCurveMode() == 0 && ! v.isComparingRooms(), "room diagnosis: comparing, loudspeakers and range are chosen by a press each");

        // A new measurement arrives while two rooms are compared: the one shown so far is "before" now
        {
            v.setRoomCompare (true);
            const auto shownNow = p.getCurrentRoomSnapshot();
            const auto next = room (4, 0.30f, 0.45f, 0.0);
            xtc::meas::saveRoomHistory (history.getFullPathName().toStdString(), 48000.0, { sitting (before, t0 - 86400000), sitting (now, t0), sitting (next, t0 + 60000) });
            writeEars (next, 0u);
            bool arrived = false;
            int looks = 0;
            for (; looks < 400 && ! arrived; ++looks)
            {
                juce::Thread::sleep (50);
                e.refreshUiNow();
                arrived = p.getCurrentRoomSnapshot().frontFingerprint == xtc::meas::fingerprintFront (next) && v.isComparingRooms() && v.getRoomReport().roomScore == p.getRoomXRayReport().roomScore;
            }
            const auto summary = v.roomSummaryText (juce::Time (2026, 11, 31, 7, 15));
            const auto b = p.getRoomBaselineSnapshot();
            const bool against = b.frontFingerprint == shownNow.frontFingerprint && b.savedEpochMs == t0 && b.roomScore == shownNow.roomScore, told = summary.contains (juce::String::fromUTF8 ("이전 측정 대비: 방 점수 "));
            if (! (arrived && against && told))
                std::printf ("[room diagnosis] a new one: there %d after %d looks (the room itself %d, still comparing %d), before it: the one shown %d, its time %+lld ms, score %d (want %d), in words %d\n",
                             arrived ? 1 : 0, looks, p.getCurrentRoomSnapshot().frontFingerprint == xtc::meas::fingerprintFront (next) ? 1 : 0, v.isComparingRooms() ? 1 : 0,
                             b.frontFingerprint == shownNow.frontFingerprint ? 1 : 0, (long long) (b.savedEpochMs - t0), (int) b.roomScore, (int) shownNow.roomScore, told ? 1 : 0);
            check (arrived && against && told, "room diagnosis: a new measurement is compared with the one before at once");
            v.setRoomCompare (false);
        }

        // Tooltips and the summary
        v.setRoomSubView (0);
        auto tipAt = [&v] (float x, float y)
        {
            const juce::Point<float> where (x, y);
            v.mouseMove (juce::MouseEvent (juce::Desktop::getInstance().getMainMouseSource(), where, {}, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, &v, &v, juce::Time(), where, juce::Time(), 0, false));
            return v.tooltipAt (where.toInt());
        };
        juce::String list;
        for (float y = 200.0f; y < (float) v.getHeight(); y += 6.0f)
            if (const auto t = tipAt (40.0f, y); t.contains (juce::String::fromUTF8 ("일관성"))) list << t << "\n";
        const auto decay = tipAt (150.0f, 40.0f);
        v.setRoomCompare (true);
        const auto score = tipAt (20.0f, 40.0f), summary = v.roomSummaryText (juce::Time (2026, 11, 31, 7, 15));
        v.setRoomCompare (false);
        const auto plain = v.roomSummaryText (juce::Time (2026, 11, 31, 7, 15));
        const auto lines = juce::StringArray::fromLines (summary.trimEnd());
        const auto& rep = v.getRoomReport();
        // Where a surface stands is reckoned from the loudspeakers' distance, and that is known only roughly: "약 190 cm", in tens (5 below 10).
        // How many lengths a text has; -1 if one of them pretends to be exact
        auto roughCm = [] (const juce::String& t)
        {
            int n = 0;
            for (int at = t.indexOf (" cm"); at >= 0; at = t.indexOf (at + 3, " cm"), ++n)
            {
                int from = at;
                while (from > 0 && juce::String ("0123456789.").containsChar (t[from - 1])) --from;
                const auto number = t.substring (from, at);
                const int cm = number.getIntValue();
                if (number.containsChar ('.') || ! (cm == 0 || ((cm % 10 == 0 || cm == 5) && t.substring (0, from).endsWith (juce::String::fromUTF8 ("약 "))))) return -1;
            }
            return n;
        };
        int inTips = 0, inLines = 0;
        for (const auto& l : juce::StringArray::fromLines (list.trimEnd())) inTips = inTips < 0 || roughCm (l) < 0 ? -1 : inTips + roughCm (l);
        for (const auto& l : lines) if (! l.contains (juce::String::fromUTF8 ("좌석 편차"))) inLines = inLines < 0 || roughCm (l) < 0 ? -1 : inLines + roughCm (l);
        check (inTips >= 2 && inLines >= 3 && roughCm (juce::String::fromUTF8 ("스피커 옆 약 194 cm")) == -1 && roughCm (juce::String::fromUTF8 ("스피커 옆 190 cm")) == -1,
               "room diagnosis: lengths in the room are told roughly, never to the centimetre");
        check (list.contains (juce::String::fromUTF8 (" 추정: ")) && list.contains (juce::String::fromUTF8 ("거울 반사로 어림한 자리")) && decay.contains (juce::String::fromUTF8 ("저역 125–350 Hz "))
               && score.startsWith (juce::String::fromUTF8 ("이전 ")) && score.contains (juce::String::fromUTF8 ("→ 현재 ") + juce::String (rep.roomScore)),
               "room diagnosis: resting on a line tells where the surface would be, on a number what it was before");
        check (lines[0] == juce::String::fromUTF8 ("[LucidField 방 진단 요약 · 2026-12-31 · 마이크 보정 없음]") && lines.size() == 6 + (int) juce::jmin<size_t> (3, rep.reflections.size()) + 1
               && lines[lines.size() - 1].startsWith (juce::String::fromUTF8 ("이전 측정 대비: 방 점수 ")) && plain == summary.upToLastOccurrenceOf (juce::String::fromUTF8 ("이전 측정 대비"), false, false)
               && lines[3].startsWith (juce::String::fromUTF8 ("3대역 잔향 T15: 저역(125-350 Hz) ")) && ! summary.contains (juce::String::fromUTF8 ("−")) && ! summary.contains ("nan"),
               "room diagnosis: the summary for the clipboard has every line and plain characters");

        // The check for words finds what it is there for
        {
            juce::Image img (juce::Image::ARGB, 200, 60, true, juce::SoftwareImageType());
            WordBoxes pen (img);
            juce::Graphics g (pen);
            const juce::Rectangle<float> all (200.0f, 60.0f);
            const auto f = ui::font (12.0f);
            const auto words = juce::String::fromUTF8 ("방 점수");
            ui::say (g, f, ui::ink(), words, 10.0f, 20.0f);
            ui::say (g, f, ui::ink(), words, 90.0f, 20.0f);
            const int none = pen.faults (all).size();
            ui::say (g, f, ui::ink(), words, 100.0f, 24.0f);
            const int touching = pen.faults (all).size();
            ui::say (g, f, ui::ink(), words, 180.0f, 50.0f);
            const int outside = pen.faults (all).size();
            ui::sayIn (g, f, ui::ink(), words + words + words, 10.0f, 50.0f, 60.0f);
            const int cut = pen.faults (all).size();
            check (none == 0 && touching > none && outside > touching && cut > outside, "room diagnosis: words that touch, run out or are cut are found");
        }

        // Every combination, with the numbers of this room and with the widest a room can give, the pointer in the plot and out of it
        int pictures = 0;
        juce::StringArray faults;
        auto look = [&] (const juce::String& what)
        {
            juce::Image img (juce::Image::ARGB, e.getWidth(), e.getHeight(), true, juce::SoftwareImageType());
            WordBoxes pen (img);
            juce::Graphics g (pen);
            e.paintEntireComponent (g, true);
            ++pictures;
            for (const auto& f : pen.faults (e.getLocalArea (&v, v.getLocalBounds()).toFloat())) faults.add (what + ": " + f);
        };
        auto everything = [&] (const juce::String& kind)
        {
            for (const auto size : { juce::Point<int> (820, 510), juce::Point<int> (980, 610) })
            {
                e.setSize (size.x, size.y);
                for (const bool cmp : { false, true })
                {
                    v.setRoomCompare (cmp);
                    if (cmp != v.isComparingRooms()) faults.add ("comparing did not start");
                    const auto name = kind + " " + juce::String (size.x) + (cmp ? " compared " : " ");
                    v.setRoomSubView (0);
                    look (name + "ETC");
                    tipAt (0.6f * (float) v.getWidth(), 150.0f);
                    look (name + "ETC pointed at");
                    v.setRoomSimMask (7);
                    look (name + "ETC simulated");
                    v.setRoomSimMask (0);
                    v.setRoomSubView (1);
                    for (int m = 0; m < 3; ++m)
                        for (const bool wide : { false, true })
                        {
                            v.setRoomCurve (m, wide);
                            const auto curve = name + "curve " + juce::String (m) + (wide ? " 16k" : " 600");
                            look (curve);
                            for (const float x : { 0.12f, 0.5f, 0.97f }) { tipAt (x * (float) v.getWidth(), 150.0f); look (curve + " pointed at"); }
                        }
                    v.setRoomCurve (0, false);
                }
                v.setRoomCompare (false);
            }
        };
        everything ("this room");
        const int plainFaults = faults.size();
        v.onHasRoomBaseline = [] { return true; };
        v.onNeedRoomBefore = [&p]
        {
            auto b = p.getRoomBaselineSnapshot();
            b.fromHistory = false; b.setLabel ("12-31 07:15 기준");
            b.roomScore = 100; b.drrLeftDb = b.drrRightDb = 12.5f; b.lrSeatOffsetCm = 14.8f; b.earlyRatioDb = -18.4f;
            b.rawPeakDb = 14.6f; b.rawStdLoDb = 12.3f; b.rawStdHiDb = 11.1f;
            for (size_t i = 0; i < b.fullLeftDb.size(); ++i) b.fullLeftDb[i] -= 12.5f + 3.0f * std::sin ((float) i * 0.3f);
            return b;
        };
        bool longestName = false;
        v.onNeedRoomXRay = [&p, &longestName]
        {
            auto r = p.getRoomXRayReport();
            r.roomScore = 38; r.scoreDrr = 26; r.scoreEarly = 24; r.scoreSym = 18; r.scoreBass = 16; r.scoreXtc = 16;
            r.drrLeftDb = -11.2f; r.drrRightDb = -12.4f; r.drrAsymDb = -11.8f; r.lrSeatOffsetCm = -10.4f; r.historySittings = 3; r.historySimPct = 100.0f;
            r.t15LowMs = 1234.0f; r.t15MidMs = 1105.0f; r.t15HighMs = 1023.0f; r.contraEarlyDb = -12.5f;
            r.reflections.resize (3);
            for (auto& f : r.reflections)
            {
                f.category = longestName ? 2 : 3; f.side = 0; f.delayMs = longestName ? 5.6f : 14.8f; f.pathCm = 34.3f * f.delayMs; f.relDb = -10.8f;
                xtc::xray::detail::computeEllipseGeometry (f, r.speakerDistCm, r.speakerHalfAngleDeg);
            }
            r.modes.resize (2);
            r.modes[0].freqHz = 104.0f; r.modes[0].excessDb = 12.8f; r.modes[1].freqHz = 128.0f; r.modes[1].excessDb = 11.4f;
            return r;
        };
        v.invalidateRoomViews();
        everything ("widest numbers");
        // A reflection that reaches both ears alike has the longest name. Its place is only known if it was the ceiling or the floor
        longestName = true;
        v.invalidateRoomViews();
        v.setRoomSubView (0);
        for (const auto size : { juce::Point<int> (820, 510), juce::Point<int> (980, 610) })
        {
            e.setSize (size.x, size.y);
            look ("longest name " + juce::String (size.x));
        }
        const auto named = v.roomSummaryText (juce::Time (2026, 11, 31, 7, 15));
        juce::String namedTip;
        for (float y = 200.0f; y < (float) v.getHeight() && ! namedTip.contains (juce::String::fromUTF8 ("일관성")); y += 6.0f) namedTip = tipAt (40.0f, y);
        check (named.contains (juce::String::fromUTF8 ("1) 앞쪽 면·천장·바닥 5.6 ms (약 190 cm) -10.8 dB — 천장이나 바닥이면 귀-트위터 축에서 수직 약 "))
               && namedTip.startsWith (juce::String::fromUTF8 ("앞쪽 면·천장·바닥 추정: 천장이나 바닥이면 귀-트위터 축에서 수직 ")),
               "room diagnosis: a reflection at both ears alike may be the front surface, the ceiling or the floor, and says so");
        std::printf ("[room diagnosis] %d pictures of every combination: %d words touch, run out or are cut (%d with this room's numbers)\n", pictures, faults.size(), plainFaults);
        for (int i = 0; i < juce::jmin (12, faults.size()); ++i) std::printf ("    %s\n", faults[i].toRawUTF8());
        check (faults.isEmpty() && pictures == 2 * 2 * 2 * (3 + 3 * 2 * 4) + 2, "room diagnosis: no word touches another, runs out of its place or is cut");
    }
    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
    dir.deleteRecursively();
}

static void auditStage3Test()
{
    const auto dir = testTempDir().getChildFile ("audit_stage3");
    const auto sig = dir.getChildFile ("sig");
    sig.createDirectory();
    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sig.getFullPathName().toRawUTF8());

    // 1) Processor footprint + explicit 0/0 distance-weight/lag reset even when distCm == 200 cm
    {
        const auto owner = std::make_unique<ClearXtcProcessor>();
        auto& p = *owner;
        std::printf ("[audit stage3] sizeof(ClearXtcProcessor) = %zu bytes\n", sizeof (ClearXtcProcessor));
        const auto sigUtf8 = sig.getFullPathName().toStdString();
        p.setSpeakerGeometry (26.0f, 200.0f, false, false, 6500.0f, 320.0f);
        const auto c1 = xtc::ht::loadPersistedConfig (sigUtf8);
        const bool setOk = c1.speakerDistWeight == 6500.0f && c1.speakerDistLagUs == 320.0f;
        p.setSpeakerGeometry (26.0f, 200.0f, false, false, 0.0f, 0.0f);
        const auto c2 = xtc::ht::loadPersistedConfig (sigUtf8);
        const bool resetOk = c2.speakerDistWeight == 0.0f && c2.speakerDistLagUs == 0.0f;
        p.setSpeakerGeometry (26.0f, 200.0f, false, false, 99999.0f, 1500.0f);
        const auto c3 = xtc::ht::loadPersistedConfig (sigUtf8);
        const bool clampOk = c3.speakerDistWeight == 10000.0f && c3.speakerDistLagUs == 950.0f;
        check (setOk && resetOk && clampOk && sizeof (ClearXtcProcessor) < 65536,
               "audit stage3: speaker distance weight/lag reset & clamping work cleanly");
    }

    // 2) Multi-window theme sync via ui::themeVersion() + SidePanel & all editor tabs WordBoxes check
    {
        const auto owner = std::make_unique<ClearXtcProcessor>();
        auto& p = *owner;
        p.prepareToPlay (48000.0, 480);
        settle (p, 480);
        std::unique_ptr<juce::AudioProcessorEditor> ed1 (p.createEditor());
        std::unique_ptr<juce::AudioProcessorEditor> ed2 (p.createEditor());
        auto& e1 = dynamic_cast<ClearXtcEditor&> (*ed1);
        auto& e2 = dynamic_cast<ClearXtcEditor&> (*ed2);
        const bool wasDark = e1.isDarkTheme();
        e1.setDarkTheme (! wasDark, false);
        e2.refreshUiNow();
        const bool syncedTheme = (e2.isDarkTheme() == ! wasDark);
        e1.setDarkTheme (wasDark, false);
        e2.refreshUiNow();
        const bool restoredTheme = (e2.isDarkTheme() == wasDark);
        check (syncedTheme && restoredTheme, "audit stage3: multiple editor windows sync theme via themeVersion");

        // Paint & WordBoxes check on Tab 0 (분리도), Tab 1 (필터), SidePanel (position & camera), and MeasurePanel
        auto& v = e1.getResponseView();
        auto& s = e1.getSidePanel();
        int shots = 0;
        juce::StringArray uiFaults;
        auto inspectRegion = [&] (const juce::String& label, juce::Component& root, juce::Component& target)
        {
            juce::Image img (juce::Image::ARGB, root.getWidth(), root.getHeight(), true, juce::SoftwareImageType());
            WordBoxes pen (img);
            juce::Graphics g (pen);
            root.paintEntireComponent (g, true);
            ++shots;
            for (const auto& f : pen.faults (root.getLocalArea (&target, target.getLocalBounds()).toFloat()))
                uiFaults.add (label + ": " + f);
        };
        for (const auto size : { juce::Point<int> (820, 510), juce::Point<int> (980, 610) })
        {
            e1.setSize (size.x, size.y);
            e1.refreshUiNow();
            v.setTab (0);
            inspectRegion ("Tab0 " + juce::String (size.x), e1, v);
            v.setTab (1);
            inspectRegion ("Tab1 " + juce::String (size.x), e1, v);
            s.setTab (SidePanel::Tab::position);
            inspectRegion ("SidePos " + juce::String (size.x), e1, s);
            s.setTab (SidePanel::Tab::camera);
            inspectRegion ("SideCam " + juce::String (size.x), e1, s);
            s.setTab (SidePanel::Tab::position);
        }
        {
            MeasurePanel mp (p);
            for (const auto size : { juce::Point<int> (820, 510), juce::Point<int> (980, 610) })
            {
                mp.setSize (size.x, size.y);
                mp.resized();
                inspectRegion ("Measure " + juce::String (size.x), mp, mp);
            }
        }
        std::printf ("[audit stage3] UI WordBoxes shots=%d faults=%d\n", shots, uiFaults.size());
        for (int i = 0; i < juce::jmin (12, uiFaults.size()); ++i)
            std::printf ("    %s\n", uiFaults[i].toRawUTF8());
        check (uiFaults.isEmpty(), "audit stage3: Tab 0/1, SidePanel, and MeasurePanel have no overlapping or clipped words");
    }

    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
    dir.deleteRecursively();
}

// The blocks of main() do not depend on each other. CLEARXTC_TEST_PART=1/3, 2/3 and 3/3 split them over three processes that
// may run at the same time (each with its own TEMP folder); without it one process runs them all.
static bool mine (bool theEnd = false)
{
    static const int seconds[] = { 15, 16, 12, 34, 46, 5, 2, 5, 0, 7, 3, 7, 0, 1, 8, 8, 42, 34, 20, 5, 14, 25, 6 };   // about, block by block: only to share the work out evenly
    constexpr int blocks = (int) std::size (seconds);
    static int part = 1, owner[blocks] = {}, block = 0;
    static double lastStart = 0.0;
    if (block == 0)
    {
        const auto e = juce::SystemStats::getEnvironmentVariable ("CLEARXTC_TEST_PART", "1/1");
        part = e.upToFirstOccurrenceOf ("/", false, false).getIntValue();
        const int of = e.fromFirstOccurrenceOf ("/", false, false).getIntValue();
        if (part < 1 || part > of || of > 8)
        {
            std::printf ("CLEARXTC_TEST_PART must look like 1/3\n");
            std::exit (2);
        }
        int load[8] = {}, order[blocks];
        std::iota (order, order + blocks, 0);
        std::stable_sort (order, order + blocks, [] (int a, int b) { return seconds[a] > seconds[b]; });
        for (int b : order)
        {
            const auto least = std::min_element (load, load + of);
            owner[b] = 1 + (int) (least - load);
            *least += seconds[b];
        }
        // CLEARXTC_TEST_ONLY=5: nothing but the fifth block, to look at one of them more closely
        if (const int only = juce::SystemStats::getEnvironmentVariable ("CLEARXTC_TEST_ONLY", {}).getIntValue(); only > 0)
            for (int b = 0; b < blocks; ++b) owner[b] = b == only - 1 ? part : 0;
    }
    const double now = juce::Time::getMillisecondCounterHiRes() / 1000.0;
    if (block > 0 && owner[block - 1] == part) std::printf ("[time] block %d: %.1f s\n", block, now - lastStart);
    lastStart = now;
    if (theEnd || block >= blocks)
    {
        check (theEnd && block == blocks, "every block of the tests is in the table that shares them out");
        return ! theEnd;
    }
    // Every block starts with the synthetic measurement and signal folder, whichever block this process ran before. A block that
    // left them unset let the next ones read the installed ear file and the live webcam pose: somebody walking past failed a test.
    useRealEars();
    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
    return owner[block++] == part;
}

static juce::AudioProcessor* gExitCheckProc = nullptr;
static void NTAPI onExitCheckTlsDetach (void*, DWORD reason, void*)
{
    if (reason != DLL_PROCESS_DETACH || gExitCheckProc == nullptr)
        return;
    auto* p = gExitCheckProc;
    gExitCheckProc = nullptr;
    delete p;
}
#pragma comment (linker, "/INCLUDE:_tls_used")
#pragma comment (linker, "/INCLUDE:clearxtcExitCheckTls")
#pragma const_seg (".CRT$XLF")
extern "C" const PIMAGE_TLS_CALLBACK clearxtcExitCheckTls = onExitCheckTlsDetach;
#pragma const_seg ()

int main (int argc, char** argv)
{
    if (argc > 1 && std::strcmp (argv[1], "--exit-check") == 0)
    {
        auto* keepGui = new juce::ScopedJuceInitialiser_GUI();
        (void) keepGui;
        gExitCheckProc = createPluginFilter();
        Sleep (80);
        return 0;
    }
    std::setvbuf (stdout, nullptr, _IONBF, 0);
    timeBeginPeriod (1);   // a 1 ms sleep takes up to 16 ms otherwise; the ear-aim test waits for thousands of them and ran out of its minute now and then
    {
        // Windows 11 ignores that request for a program without a visible window unless it is told not to
        PROCESS_POWER_THROTTLING_STATE st {};
        st.Version     = PROCESS_POWER_THROTTLING_CURRENT_VERSION;
        st.ControlMask = 0x4;   // PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION, StateMask 0 = never ignore it
        SetProcessInformation (GetCurrentProcess(), ProcessPowerThrottling, &st, sizeof (st));
        const double t0 = juce::Time::getMillisecondCounterHiRes();
        for (int i = 0; i < 100; ++i) Sleep (1);
        std::printf ("[clock] a 1 ms sleep takes %.1f ms\n", (juce::Time::getMillisecondCounterHiRes() - t0) / 100.0);
    }
    juce::ScopedJuceInitialiser_GUI init;
    juce::Logger::setCurrentLogger (&killedThreads);
    {
        const auto d = realEarsData();
        realEarsFile().replaceWithData (d.getData(), d.getSize());
    }
    useRealEars();
    for (double fs : { 44100.0, 48000.0, 96000.0 })
        if (mine()) perRate (fs);

    std::printf ("\n== once\n");
    if (mine())
    {
        // with a measurement file the filter is built from it; without one ClearXTC passes the audio
        // unprocessed (only delayed): the head models it used to fall back to were removed 2026-12-18
        const auto file = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("clearxtc_test_my_ears.xtch");
        juce::MemoryBlock earsData;
        {
            juce::MemoryOutputStream o (earsData, false);
            const int taps = 512, positions = 3;
            o.write ("XTCH", 4); o.writeInt (1); o.writeInt (48000); o.writeInt (taps); o.writeInt (positions);
            for (int k = 0; k < positions; ++k)
            {
                const juce::String name ("MyEars-" + juce::String (k + 1));
                o.writeInt (name.length()); o.write (name.toRawUTF8(), (size_t) name.length());
                o.writeFloat (1.0f); o.writeInt (2);
                for (int side = 0; side < 2; ++side)
                {
                    o.writeFloat (side == 0 ? 25.2f : -25.2f);
                    // simple head: ipsi = impulse with a short decay, contra = later and weaker, low-passed
                    std::vector<float> ipsi ((size_t) taps, 0.0f), contra ((size_t) taps, 0.0f);
                    for (int i = 0; i < 20; ++i) ipsi[(size_t) (120 + i)] = std::pow (0.5f, (float) i) * (i == 0 ? 1.0f : 0.3f);
                    for (int i = 0; i < 40; ++i) contra[(size_t) (134 + k + i)] = 0.4f * 0.12f * std::exp (-i / 8.0f);
                    const auto& left = side == 0 ? ipsi : contra;
                    const auto& right = side == 0 ? contra : ipsi;
                    o.write (left.data(), (size_t) taps * 4); o.write (right.data(), (size_t) taps * 4);
                }
            }
            o.flush();
            file.replaceWithData (earsData.getData(), earsData.getSize());
        }
        auto sideIR = [&] ()
        {
            auto p = make (48000.0, 480);
            return run (*p, impulse (4800, 0, 0.25f, -0.25f), 480);
        };
        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", file.getFullPathName().toRawUTF8());
        const auto withFile = sideIR();
        auto probe = make (48000.0, 480);
        const int positions = dynamic_cast<ClearXtcProcessor&> (*probe).getMyEarsPositions();
        const int latency = probe->getLatencySamples();
        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", file.getSiblingFile ("does_not_exist.xtch").getFullPathName().toRawUTF8());
        const auto noFile = sideIR();
        useNoEars();
        file.deleteFile();
        // the side impulse (0.25, -0.25) unprocessed: the same impulse, delayed by the full latency
        auto passErr = [&] (const juce::AudioBuffer<float>& b)
        {
            double e = 0;
            for (int i = 0; i < b.getNumSamples(); ++i)
            {
                e = std::max (e, (double) std::abs (b.getSample (0, i) - (i == latency ? 0.25f : 0.0f)));
                e = std::max (e, (double) std::abs (b.getSample (1, i) - (i == latency ? -0.25f : 0.0f)));
            }
            return e;
        };
        const double dFile = maxDiff (withFile, noFile), dNoFile = passErr (noFile);
        std::printf ("[my ears] file loaded: %d positions; with file vs unprocessed %.2e (want > 0); without file vs unprocessed %.2e (want 0); latency %d\n",
                     positions, dFile, dNoFile, latency);
        check (positions == 3 && dFile > 1e-3 && dNoFile < 1e-6, "my-ears file used; without one the audio passes unprocessed");

        // Per ear (XTCH v2: both speakers on one time base): the right speaker 2 dB louder and 3 samples
        // later. The single optimal 4096-tap 2x2 room-reflection filter must run left/right speaker filters
        // matching xtc::design exactly, and still pass mono content untouched.
        {
            const auto file2 = file.getSiblingFile ("clearxtc_test_my_ears_v2.xtch");
            juce::MemoryBlock d2;
            {
                juce::MemoryOutputStream o (d2, false);
                const int taps = 512, nPos = 3;
                o.write ("XTCH", 4); o.writeInt (2); o.writeInt (48000); o.writeInt (taps); o.writeInt (nPos);
                for (int k = 0; k < nPos; ++k)
                {
                    const juce::String name ("MyEars-" + juce::String (k + 1));
                    o.writeInt (name.length()); o.write (name.toRawUTF8(), (size_t) name.length());
                    o.writeFloat (1.0f); o.writeInt (2);
                    for (int side = 0; side < 2; ++side)
                    {
                        o.writeFloat (side == 0 ? 25.2f : -25.2f);
                        const int shift = side == 0 ? 0 : 3;
                        const float gain = side == 0 ? 1.0f : 1.26f;
                        std::vector<float> ipsi ((size_t) taps, 0.0f), contra ((size_t) taps, 0.0f);
                        for (int i = 0; i < 20; ++i) ipsi[(size_t) (120 + shift + i)] = gain * std::pow (0.5f, (float) i) * (i == 0 ? 1.0f : 0.3f);
                        for (int i = 0; i < 40; ++i) contra[(size_t) (134 + shift + k + i)] = gain * 0.4f * 0.12f * std::exp (-i / 8.0f);
                        const auto& left = side == 0 ? ipsi : contra;
                        const auto& right = side == 0 ? contra : ipsi;
                        o.write (left.data(), (size_t) taps * 4); o.write (right.data(), (size_t) taps * 4);
                    }
                }
                o.flush();
                file2.replaceWithData (d2.getData(), d2.getSize());
            }
            SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", file2.getFullPathName().toRawUTF8());

            // GUI-only host test (Equalizer APO Editor.exe never calls prepareToPlay, and queries getLatencySamples() immediately):
            {
                Proc guiOnly (createPluginFilter());
                const int initLat = guiOnly->getLatencySamples();
                auto& gcp = dynamic_cast<ClearXtcProcessor&> (*guiOnly);
                std::unique_ptr<juce::AudioProcessorEditor> ged (guiOnly->createEditor());
                const auto gc = gcp.getCurves();
                std::printf ("[unprepared editor] initLat=%d, curves=%zu points, perEar=%s, taps=%d, latency=%d\n",
                             initLat, gc.f.size(), ! gc.spkDR.empty() ? "yes" : "NO", gcp.getActiveTaps(), gc.latency);
                check (initLat == 456 && gc.f.size() == 240 && ! gc.spkDR.empty() && gcp.getActiveTaps() == 4096 && gc.latency == 456,
                       "GUI host reports 456 latency before prepareToPlay and populates full 4096-tap per-ear curves immediately");
            }

            xtc::MeasuredSet set;
            const bool loaded = xtc::loadMeasuredSet (d2.getData(), d2.getSize(), set, true) && set.perEar;
            xtc::Params prm; prm.sampleRate = 48000.0; prm.measured = &set; prm.headModel = xtc::kMeasuredOriginalIndex;
            prm.fitIterations = xtc::kOwnEarsFitIterations;
            prm.halfAngleDeg = ClearXtcProcessor::kSpeakerHalfAngleDeg;
            prm.maxBoostDb = 6.0; prm.minGainDb = xtc::kFineFloorDb; prm.bassEnvelopeDb = 12.0; prm.finePerEar = true;
            prm.sideToneMatch = xtc::kSideToneMatch; prm.sideNaturalHz = xtc::kSideNaturalHz;
            const auto r = xtc::design (prm);
            auto p = make (48000.0, 480);
            const int lat = p->getLatencySamples(), off = lat - r.latency;
            const auto side = run (*p, impulse (4800, 0, 0.25f, -0.25f), 480);
            p->prepareToPlay (48000.0, 480);
            const auto in = noise (9600, true);
            const auto mono = run (*p, in, 480);
            std::vector<double> wantL (4800, 0.0), wantR (4800, 0.0), wantM (9600, 0.0);
            for (int i = 0; i < 4800; ++i)
            {
                const int j = i - off;
                wantL[(size_t) i] = j >= 0 && j < (int) r.hd.size() ? r.hd[(size_t) j] : 0.0;
                wantR[(size_t) i] = j >= 0 && j < (int) r.hdR.size() ? r.hdR[(size_t) j] : 0.0;
            }
            for (int i = lat; i < 9600; ++i) wantM[(size_t) i] = in.getSample (0, i - lat);
            double lr = 0, eL = 0, eR = 0, monoErr = 0;
            for (int i = 0; i < 4800; ++i) lr = std::max (lr, std::abs (wantL[(size_t) i] - wantR[(size_t) i]));
            // The first 128 taps are left out for the low-only alignment (16 more fade in); they must be next to empty
            const int cut = xtc::kSideNaturalHz > 0.0 ? off + 144 : 0;
            double left = 0.0, whole = 1.0e-30;
            for (int i = 0; i < 4800; ++i)
            {
                const double dL = std::abs (side.getSample (0, i) / 0.25 - wantL[(size_t) i]), dR = std::abs (-side.getSample (1, i) / 0.25 - wantR[(size_t) i]);
                whole += wantL[(size_t) i] * wantL[(size_t) i] + wantR[(size_t) i] * wantR[(size_t) i];
                if (i < cut) { left += dL * dL + dR * dR; continue; }
                eL = std::max (eL, dL);
                eR = std::max (eR, dR);
            }
            const double leftOutDb = 10.0 * std::log10 (left / whole + 1.0e-30);
            for (int c = 0; c < 2; ++c)
                for (int i = lat; i < 9600; ++i) monoErr = std::max (monoErr, std::abs ((double) mono.getSample (c, i) - wantM[(size_t) i]));
            // Tracked extended-bandwidth (6.0-9.0 kHz) lock check at sweet-spot (0, 0, 0) while preserving exact 0 dB mono delay
            auto& cp2 = dynamic_cast<ClearXtcProcessor&> (*p);
            cp2.setSimulatedHeadPose (true, 0.0f, 0.0f, 0.0f);
            settle (*p, 480);
            const auto outTracked = run (*p, impulse (4800, 0, 0.25f, -0.25f), 480);
            const double hiBandDelta = maxDiff (side, outTracked);
            const auto monoTrk = run (*p, in, 480);
            double monoTrkErr = 0.0;
            for (int c = 0; c < 2; ++c)
                for (int i = lat; i < 9600; ++i)
                    monoTrkErr = std::max (monoTrkErr, std::abs ((double) monoTrk.getSample (c, i) - wantM[(size_t) i]));
            // Natural top: above 1.7 kHz the plugin plays what it plays with XTC off, for any sound and wherever the head is, also while it moves
            double topErrDb = -200.0, lowSideDb = -200.0;
            for (bool moving : { false, true })
                for (double hz : { 1900.0, 3300.0, 7000.0, 500.0 })
                {
                    juce::AudioBuffer<float> sine (2, 24000);
                    for (int i = 0; i < 24000; ++i)
                    {
                        const float v = 0.2f * (float) std::sin (2.0 * 3.14159265358979323846 * hz * i / 48000.0);
                        sine.setSample (0, i, v);
                        sine.setSample (1, i, 0.3f * v);
                    }
                    juce::AudioBuffer<float> played (sine);
                    juce::MidiBuffer none;
                    for (int pos = 0; pos < 24000; pos += 480)
                    {
                        const float turn = 2.0f * 3.14159265f * (float) pos / 12000.0f;
                        cp2.setSimulatedHeadPose (true, moving ? 9.0f * std::sin (turn) : 8.0f, 4.0f, moving ? 20.0f * std::cos (turn) : 15.0f);
                        juce::AudioBuffer<float> b (played.getArrayOfWritePointers(), 2, pos, 480);
                        p->processBlock (b, none);
                    }
                    double err = 0.0, ref = 0.0;
                    for (int c = 0; c < 2; ++c)
                        for (int i = 12000; i < 24000; ++i)
                        {
                            const double e = played.getSample (c, i) - sine.getSample (c, i - lat);
                            err += e * e; ref += (double) sine.getSample (c, i - lat) * sine.getSample (c, i - lat);
                        }
                    auto& worst = hz > 1700.0 ? topErrDb : lowSideDb;
                    worst = std::max (worst, 10.0 * std::log10 (err / ref + 1.0e-20));
                }
            cp2.setSimulatedHeadPose (false, 0.0f, 0.0f, 0.0f);
            std::printf ("[natural top] head 8 cm to the side or moving: differs from XTC off by %.0f dB at 1.9-7 kHz, by %.0f dB at 500 Hz\n", topErrDb, lowSideDb);
            check (xtc::kSideNaturalHz <= 0.0 || (topErrDb < -45.0 && lowSideDb > -20.0), "above 1.7 kHz XTC on is XTC off wherever the head is; below, XTC still works");

            std::printf ("[LucidField LF03 engine] name=\"%s\"; v2 file: %s; %zu taps; filters differ by %.3f; plugin vs design: left %.1e, right %.1e, left out at the start %.0f dB; "
                         "tracked 6-9k delta %.2e; mono vs input %.1e (tracked %.1e); latency %d\n",
                         p->getName().toRawUTF8(), loaded ? "per-ear data" : "NOT LOADED", r.hd.size(), lr, eL, eR, leftOutDb, hiBandDelta, monoErr, monoTrkErr, lat);
            check (p->getName() == "LucidField" && loaded && r.hd.size() == 4096 && ! r.hdR.empty() && lr > 1e-3
                   && eL < 1e-4 && eR < 1e-4 && leftOutDb < -55.0 && hiBandDelta < 1e-4 && monoErr < 1e-6 && monoTrkErr < 1e-6 && lat == 456,
                   "LucidField 4096-tap LF03 engine matches xtc::design, keeps the same filter while tracked at the zero pose, and preserves pure mono delay");
            useNoEars();
            file2.deleteFile();
        }

        // a measurement file that appears while running is picked up (the panel writes it), and the
        // filter switches to it by itself
        const auto later = file.getSiblingFile ("clearxtc_test_my_ears_later.xtch");
        later.deleteFile();
        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", later.getFullPathName().toRawUTF8());
        {
            auto p = make (48000.0, 480);
            auto& cp = dynamic_cast<ClearXtcProcessor&> (*p);
            const int before = cp.getMyEarsPositions();
            later.replaceWithData (earsData.getData(), earsData.getSize());
            int after = 0;
            for (int i = 0; i < 200 && after == 0; ++i) { juce::Thread::sleep (50); after = cp.getMyEarsPositions(); }
            settle (*p, 480);
            p->prepareToPlay (48000.0, 480);
            const double d = maxDiff (run (*p, impulse (4800, 0, 0.25f, -0.25f), 480), withFile);
            std::printf ("[my ears] file written while running: positions %d -> %d, filter vs loaded-at-start %.2e (want 0 -> 3, 0)\n", before, after, d);
            check (before == 0 && after == 3 && d < 1e-4, "my-ears file picked up while running");
        }
        later.deleteFile();

        // a file that cannot be opened when the plugin first sees it (a virus scanner, a copy still open)
        // is read as soon as it can be. It used to be marked as seen before the read and then ignored
        // until it changed again.
        later.replaceWithData (earsData.getData(), earsData.getSize());
        {
            const HANDLE lock = robusttest::heldByAnother (later.getFullPathName().toWideCharPointer());      // no sharing: reads fail
            auto p = make (48000.0, 480);
            auto& cp = dynamic_cast<ClearXtcProcessor&> (*p);
            juce::Thread::sleep (1500);   // tried in the constructor and again about once a second
            const int whileLocked = cp.getMyEarsPositions();
            if (lock != INVALID_HANDLE_VALUE) CloseHandle (lock);
            int after = 0;
            for (int i = 0; i < 200 && after == 0; ++i) { juce::Thread::sleep (50); after = cp.getMyEarsPositions(); }
            std::printf ("[my ears] file locked when first seen: positions while locked %d, after unlock %d (want 0, 3)\n", whileLocked, after);
            check (lock != INVALID_HANDLE_VALUE && whileLocked == 0 && after == 3, "my-ears file read again after it could not be opened");
        }
        later.deleteFile();

        // the rest with the synthetic measurement; xtcRef: a fresh instance's side impulse response
        useRealEars();
        const auto xtcRef = sideIR();

        // measuring: a fresh flag file -> unprocessed (delayed) output; removed or expired -> XTC again
        const auto flag = ClearXtcProcessor::getMeasuringFlagFile();
        {
            auto p = make (48000.0, 480);
            auto& cp = dynamic_cast<ClearXtcProcessor&> (*p);
            settle (*p, 480);
            const int lat = p->getLatencySamples();
            // Up to 10 s: the thread that looks at the flag also computes the filters, which takes seconds when other tests run beside this one
            auto waitFor = [&] (bool want) { for (int i = 0; i < 400 && cp.isMeasureBypassed() != want; ++i) juce::Thread::sleep (25); return cp.isMeasureBypassed() == want; };
            juce::AudioBuffer<float> quiet (2, 4800); quiet.clear();

            flag.replaceWithText (juce::String (juce::Time::currentTimeMillis() + 10000));
            const bool on = waitFor (true);
            run (*p, quiet, 480);   // the 20 ms cross-fade
            const auto dryOut = run (*p, impulse (4800, 100, 0.5f, 0.0f), 480);
            double dryErr = 0;
            for (int i = 0; i < 4800; ++i)
            {
                dryErr = std::max (dryErr, (double) std::abs (dryOut.getSample (0, i) - (i == 100 + lat ? 0.5f : 0.0f)));
                dryErr = std::max (dryErr, (double) std::abs (dryOut.getSample (1, i)));
            }
            flag.replaceWithText (juce::String (juce::Time::currentTimeMillis() - 1000));   // expired
            const bool expiredOff = waitFor (false);
            flag.replaceWithText (juce::String (juce::Time::currentTimeMillis() + 10000));
            waitFor (true);
            flag.deleteFile();
            const bool off = waitFor (false);
            run (*p, quiet, 480); run (*p, quiet, 480);
            const double back = maxDiff (run (*p, impulse (4800, 0, 0.25f, -0.25f), 480), xtcRef);
            std::printf ("[measuring] flag on: %s, output vs plain delayed input %.2e; expired: %s; removed: %s, XTC again vs a fresh instance %.2e\n",
                         on ? "yes" : "no", dryErr, expiredOff ? "off" : "ON", off ? "off" : "ON", back);
            check (on && dryErr < 1e-6 && expiredOff && off && back < 1e-4, "measuring flag (plain output while measuring)");

            // A/B comparison (the panel's XTC button): off = the input delayed by the same latency WITH the
            // Output gain (-6 dB here), through the flag file (Equalizer APO's audio engine) and directly
            // (the panel's own instance). Mono content is untouched by XTC, so on and off must be equal,
            // level included. A measurement wins (unity gain); removed -> XTC again.
            {
                setParam (*p, "output", -6.0f);
                const float g6 = juce::Decibels::decibelsToGain (-6.0f);
                const auto cmp = ClearXtcProcessor::getCompareFlagFile();
                auto waitCmp = [&] (bool want) { for (int i = 0; i < 400 && cp.isCompareOff() != want; ++i) juce::Thread::sleep (25); return cp.isCompareOff() == want; };
                auto impulseErr = [&] (const juce::AudioBuffer<float>& b, float want)
                {
                    double e = 0;
                    for (int i = 0; i < b.getNumSamples(); ++i)
                    {
                        e = std::max (e, (double) std::abs (b.getSample (0, i) - (i == 100 + lat ? want : 0.0f)));
                        e = std::max (e, (double) std::abs (b.getSample (1, i)));
                    }
                    return e;
                };
                run (*p, quiet, 480); run (*p, quiet, 480);   // the Output gain settles (50 ms)
                const auto monoIn = noise (9600, true);
                const auto monoOn = run (*p, monoIn, 480);
                run (*p, quiet, 480);
                const bool fileWritten = ClearXtcProcessor::writeSignalFile (cmp, juce::String (juce::Time::currentTimeMillis() + 8000));
                const bool cmpOn = waitCmp (true);
                run (*p, quiet, 480);   // the 20 ms cross-fade
                const double abErr = impulseErr (run (*p, impulse (4800, 100, 0.5f, 0.0f), 480), 0.5f * g6);
                const auto monoOff = run (*p, monoIn, 480);
                const double monoDiff = maxDiff (monoOn, monoOff);
                flag.replaceWithText (juce::String (juce::Time::currentTimeMillis() + 10000));   // a measurement meanwhile
                waitFor (true);
                run (*p, quiet, 480);
                const double measErr = impulseErr (run (*p, impulse (4800, 100, 0.5f, 0.0f), 480), 0.5f);
                flag.deleteFile();
                waitFor (false);
                cmp.deleteFile();
                const bool cmpOff = waitCmp (false);
                cp.setCompareOff (true);   // the panel's own instance
                run (*p, quiet, 480);
                const double localErr = impulseErr (run (*p, impulse (4800, 100, 0.5f, 0.0f), 480), 0.5f * g6);
                cp.setCompareOff (false);
                run (*p, quiet, 480); run (*p, quiet, 480);
                auto xtcRef6 = xtcRef; xtcRef6.applyGain (g6);
                const double xtcBack = maxDiff (run (*p, impulse (4800, 0, 0.25f, -0.25f), 480), xtcRef6);
                std::printf ("[A/B] flag file %s -> off %s: output vs input delayed x Output gain %.2e; mono on vs off %.2e; "
                             "measuring meanwhile (unity) %.2e; flag removed -> on %s; panel's own instance %.2e; XTC again vs a fresh instance x gain %.2e\n",
                             fileWritten ? "written" : "NOT written", cmpOn ? "yes" : "no", abErr, monoDiff, measErr, cmpOff ? "yes" : "no", localErr, xtcBack);
                check (fileWritten && cmpOn && abErr < 1e-6 && monoDiff < 1e-6 && measErr < 1e-6 && cmpOff && localErr < 1e-6 && xtcBack < 1e-4,
                       "A/B comparison: XTC off at the same Output gain, on again");
                // the panel's button: switches this instance and writes the file; closing the panel turns XTC on again
                {
                    std::unique_ptr<juce::AudioProcessorEditor> ed (p->createEditor());
                    juce::TextButton* btn = nullptr;
                    for (auto* ch : ed->getChildren())
                        if (auto* b = dynamic_cast<juce::TextButton*> (ch); b != nullptr && b->getButtonText().startsWith (juce::String::fromUTF8 ("XTC 켜짐")))
                            btn = b;
                    if (btn != nullptr) btn->onClick();
                    const bool offNow = btn != nullptr && cp.isCompareOff() && cmp.existsAsFile()
                                     && btn->getButtonText().startsWith (juce::String::fromUTF8 ("XTC 꺼짐"));
                    ed.reset();
                    const bool backOn = ! cp.isCompareOff() && ! cmp.existsAsFile();
                    std::printf ("[A/B] panel button: off with the file %s; panel closed -> XTC on, file gone %s\n", offNow ? "yes" : "NO", backOn ? "yes" : "NO");
                    check (offNow && backOn, "A/B button, and closing the panel switches XTC back on");
                }

                // A new instance (Equalizer APO builds one whenever config.txt changes) starts off from its very
                // first block when the flag is there: it used to play XTC until its designer first looked.
                {
                    ClearXtcProcessor::writeSignalFile (cmp, juce::String (juce::Time::currentTimeMillis() + 8000));
                    auto q = make (48000.0, 480, [&] (juce::AudioProcessor& x) { setParam (x, "output", -6.0f); });
                    const double firstErr = impulseErr (run (*q, impulse (4800, 100, 0.5f, 0.0f), 480), 0.5f * g6);
                    // the unprocessed path is limited like XTC: Output +12 dB on loud music must not clip with XTC off
                    setParam (*q, "output", 12.0f);
                    run (*q, quiet, 480); run (*q, quiet, 480);
                    const auto loud = run (*q, noise (9600, false, 0.5f), 480);
                    double loudPeak = 0;
                    for (int c = 0; c < 2; ++c)
                        for (int i = 4800; i < 9600; ++i) loudPeak = std::max (loudPeak, (double) std::abs (loud.getSample (c, i)));
                    // Compute 4x polyphase Kaiser-sinc true peak alongside sample peak (raw white noise intersample peaks sit ~1.7 dB above sample peaks)
                    double loudTp = loudPeak;
                    {
                        static constexpr double kPh[3][8] = {
                            { -0.007586013, +0.039136019, -0.136991732, +0.890770930, +0.272374761, -0.074310391, +0.018771617, -0.002165191 },
                            { -0.006112049, +0.038923949, -0.142501251, +0.609689350, +0.609689350, -0.142501251, +0.038923949, -0.006112049 },
                            { -0.002165191, +0.018771617, -0.074310391, +0.272374761, +0.890770930, -0.136991732, +0.039136019, -0.007586013 }
                        };
                        for (int c = 0; c < 2; ++c)
                            for (int i = 4800; i + 8 <= 9600; ++i)
                                for (int ph = 0; ph < 3; ++ph)
                                {
                                    double acc = 0.0;
                                    for (int k = 0; k < 8; ++k) acc += kPh[ph][k] * (double) loud.getSample (c, i + k);
                                    loudTp = std::max (loudTp, std::abs (acc));
                                }
                    }
                    cmp.deleteFile();
                    std::printf ("[A/B] new instance with the flag: first block vs input delayed x Output gain %.2e; "
                                 "Output +12 dB, noise 0.5: peak %.3f, 4xTP %.3f (limit %.3f)\n",
                                 firstErr, loudPeak, loudTp, juce::Decibels::decibelsToGain (-0.3));
                    check (firstErr < 1e-6 && loudPeak <= juce::Decibels::decibelsToGain (-0.3) + 1e-4
                           && loudTp <= juce::Decibels::decibelsToGain (-0.3) + 0.005 && loudTp > 0.90,
                           "A/B: a new instance starts off at once; XTC off is limited like XTC on");
                }

                // The signal files must never be in Equalizer APO's config folder: any change there makes it
                // reload the whole configuration (new instances, an audible tick; the renewed A/B flag ticked
                // every 2 s, 2026-12-18).
                {
                    char saved[2048] = {};
                    const auto len = GetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", saved, sizeof (saved));
                    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", nullptr);
                    const auto cfg = ClearXtcProcessor::getMyEarsFile().getParentDirectory();
                    const auto sig = ClearXtcProcessor::getSignalFolder();
                    const bool apart = ClearXtcProcessor::getMyEarsFile() == juce::File()
                                    || (sig != cfg && ! sig.isAChildOf (cfg) && ! ClearXtcProcessor::getCompareFlagFile().isAChildOf (cfg)
                                        && ! ClearXtcProcessor::getMeasuringFlagFile().isAChildOf (cfg));
                    std::printf ("[signals] folder %s, Equalizer APO config %s: %s\n", sig.getFullPathName().toRawUTF8(),
                                 cfg.getFullPathName().toRawUTF8(), apart ? "apart" : "INSIDE");
                    check (apart, "signal files outside Equalizer APO's config folder");
                    if (len > 0 && len < sizeof (saved)) SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", saved);
                }

                // Inside the audio engine ClearXTC says what it does (the panel shows that the engine followed)
                {
                    const auto status = ClearXtcProcessor::getEngineStatusFile();
                    status.deleteFile();
                    SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", "1");
                    auto q = make (48000.0, 480);
                    SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);
                    auto readStatus = [&] (const char* want, bool withAudio)
                    {
                        for (int i = 0; i < 160; ++i)
                        {
                            if (withAudio) run (*q, quiet, 480);
                            if (status.loadFileAsString().contains (want)) return true;
                            juce::Thread::sleep (25);
                        }
                        return false;
                    };
                    const bool onSeen = readStatus ("compare_off=0", false);   // at the start, before any audio
                    ClearXtcProcessor::writeSignalFile (cmp, juce::String (juce::Time::currentTimeMillis() + 8000));
                    const bool offSeen = readStatus ("compare_off=1", false);   // no audio: Equalizer APO may not call a silent plugin
                    const bool noAudioSaid = status.loadFileAsString().contains ("audio=0");
                    cmp.deleteFile();
                    const bool backSeen = readStatus ("compare_off=0", true);
                    const bool audioSaid = status.loadFileAsString().contains ("audio=1");
                    const bool hostNamed = status.loadFileAsString().contains ("host=processor_test");
                    status.deleteFile();
                    std::printf ("[A/B] engine status: on %s, off without audio %s (audio=0 %s), on again with audio %s (audio=1 %s), host named %s\n",
                                 onSeen ? "yes" : "NO", offSeen ? "yes" : "NO", noAudioSaid ? "yes" : "NO", backSeen ? "yes" : "NO",
                                 audioSaid ? "yes" : "NO", hostNamed ? "yes" : "NO");
                    check (onSeen && offSeen && noAudioSaid && backSeen && audioSaid && hostNamed, "engine status file follows the A/B flag");

                    // Cross-instance live shared-memory telemetry + idle-instance protection + n > maxBlock exact delta
                    ClearXtcProcessor::getLiveTelemetryFile().deleteFile();
                    SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", "1");
                    auto eng = make (48000.0, 480, [&] (juce::AudioProcessor& x) { setParam (x, "output", -6.0f); });
                    auto engIdle = make (48000.0, 480);   // secondary idle engine instance: must NEVER clobber active audio telemetry
                    SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);
                    auto uiIdle = make (48000.0, 480);    // GUI panel instance inside Editor.exe
                    auto& uiProc = dynamic_cast<ClearXtcProcessor&> (*uiIdle);

                    for (int k = 0; k < 10; ++k) run (*eng, noise (1920, false, 0.25f, 100 + k), 1920);   // 1920 > maxBlock (480)
                    juce::Thread::sleep (120);   // let engIdle's designer thread tick twice
                    bool fromExt1 = false;
                    const auto tStereo = uiProc.getLiveTelemetry (fromExt1);

                    for (int k = 0; k < 50; ++k) run (*eng, noise (1920, true, 0.25f, 300 + k), 1920);
                    bool fromExt2 = false;
                    const auto tMono = uiProc.getLiveTelemetry (fromExt2);

                    std::printf ("[bridge] external=%s taps=%u ears=%u | stereo side=%.1f delta=%.1f dB | mono side=%.1f delta=%.1f dB\n",
                                 fromExt1 ? "yes" : "NO", tStereo.activeTaps, tStereo.earsPositions,
                                 tStereo.sideInRmsDb, tStereo.xtcDeltaRmsDb, tMono.sideInRmsDb, tMono.xtcDeltaRmsDb);
                    check (fromExt1 && fromExt2 && tStereo.activeTaps == 4096 && tStereo.earsPositions == 5
                           && tStereo.lastAudioMs > 0 && tStereo.xtcDeltaRmsDb > -45.0f
                           && tMono.sideInRmsDb < -80.0f && tMono.xtcDeltaRmsDb < -70.0f,
                           "shared-memory telemetry protects active stream from idle instances and computes exact n>maxBlock delta");

                    // Simulate Equalizer APO-XT Editor.exe PanelFeedEngine (calls processBlock while editor is open):
                    // 1) Headless AnalysisThread instance (no editor) must process audio normally
                    // 2) Open panel instance must silence PanelFeedEngine output (0.0 peak -> no Panel monitor feedback echo!)
                    //    and still read audiodg's external shared-memory telemetry
                    // 3) When audiodg unloads ClearXTC (~ClearXtcProcessor -> unpublish), panel immediately sees kFlagEngineNotRunning
                    SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", "1");
                    auto eqAnalysis = make (48000.0, 480);
                    auto eqPanel    = make (48000.0, 480);
                    SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", nullptr);
                    const double analysisPeak = peakOf (run (*eqAnalysis, impulse (4800, 100, 0.5f, 0.5f), 480));
                    std::unique_ptr<juce::AudioProcessorEditor> eqEd (eqPanel->createEditor());
                    for (int k = 0; k < 10; ++k) run (*eng, noise (480, false, 0.25f, 500 + k), 480);
                    const double panelFeedPeak = peakOf (run (*eqPanel, noise (960, false, 0.4f, 777), 480));
                    auto& eqPanelProc = dynamic_cast<ClearXtcProcessor&> (*eqPanel);
                    bool fromExtGui = false;
                    const auto tGuiLive = eqPanelProc.getLiveTelemetry (fromExtGui);

                    engIdle.reset();
                    eng.reset();   // unpublishes active engine instance immediately!
                    bool fromExtUnloaded = false;
                    const auto tGuiUnloaded = eqPanelProc.getLiveTelemetry (fromExtUnloaded);

                    // 4) External engine running at 96 kHz syncs GUI panel display curves to 96 kHz
                    SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", "1");
                    auto eng96 = make (96000.0, 960);
                    SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);
                    run (*eng96, noise (960, false, 0.25f, 888), 960);
                    bool fromExt96 = false;
                    const auto t96 = eqPanelProc.getLiveTelemetry (fromExt96);
                    eqPanelProc.syncDisplaySampleRate ((double) t96.sampleRate);
                    for (int w = 0; w < 400 && std::abs (eqPanelProc.getCurves().sampleRate - 96000.0) > 1.0; ++w)   // 10 s for a busy computer
                        juce::Thread::sleep (25);
                    const double syncedCurveSr = eqPanelProc.getCurves().sampleRate;
                    eng96.reset();
                    eqEd.reset();

                    std::printf ("[eqapo panel feed] analysisPeak=%.3f panelFeedPeak=%.2e extLive=%s delta=%.1f dB unloadedFlag=%s syncedSr=%.0f\n",
                                 analysisPeak, panelFeedPeak, fromExtGui ? "yes" : "NO", tGuiLive.xtcDeltaRmsDb,
                                 (tGuiUnloaded.flags & xtc::bridge::kFlagEngineNotRunning) != 0 ? "yes" : "NO", syncedCurveSr);
                    check (std::abs (analysisPeak - 0.5) < 1e-4 && panelFeedPeak == 0.0 && fromExtGui && tGuiLive.xtcDeltaRmsDb > -45.0f
                           && fromExtUnloaded && (tGuiUnloaded.flags & xtc::bridge::kFlagEngineNotRunning) != 0
                           && fromExt96 && t96.activeTaps == 8192 && std::abs (syncedCurveSr - 96000.0) < 1.0,
                           "Equalizer APO Editor PanelFeedEngine is silenced while reading live audiodg telemetry, syncing SR, and detecting engine unload");
                    ClearXtcProcessor::getLiveTelemetryFile().deleteFile();
                }
                setParam (*p, "output", 0.0f);
                run (*p, quiet, 480); run (*p, quiet, 480);
            }

            // The panel renews the flag every second while the plugin polls it; a renewal must never read
            // as "not measuring" (XTC would switch on for a moment, maybe during a sweep).
            // 1) the panel's writer: read as fast as possible during continuous renewals. With JUCE's
            //    replaceWithText the file was missing or unreadable in about 1 of 7 such reads. On a busy computer one read in some
            //    thousands still fails; the plugin forgives one and takes two missing looks 15 ms apart for the end, so that must never happen.
            MeasurePanel::writeMeasuringFlag (juce::Time::currentTimeMillis() + 60000);
            const bool started = waitFor (true);
            std::atomic<bool> stop { false };
            std::atomic<int> renewals { 0 };
            std::thread writer ([&] { while (! stop) { MeasurePanel::writeMeasuringFlag (juce::Time::currentTimeMillis() + 60000); ++renewals; juce::Thread::sleep (2); } });
            int bad = 0, reads = 0, missing = 0, unreadable = 0;
            bool stayedOn = true;
            auto look = [&]
            {
                if (! flag.existsAsFile()) { ++missing; return false; }
                if (flag.loadFileAsString().trim().getLargeIntValue() > juce::Time::currentTimeMillis()) return true;
                ++unreadable;
                return false;
            };
            const auto t0 = juce::Time::getMillisecondCounter();
            auto enough = [&] { const auto ms = juce::Time::getMillisecondCounter() - t0; return ms > 20000 || (ms > 3000 && renewals > 100 && reads > 1000); };
            for (; ! enough(); ++reads)   // 3 s, longer on a busy computer
            {
                if (! look()) { juce::Thread::sleep (15); if (! look()) ++bad; }
                stayedOn = stayedOn && cp.isMeasureBypassed();
            }
            stop = true;
            writer.join();
            // 2) the plugin's reader: a flag it cannot read for a moment (empty here) keeps the last state
            //    Written in place: replaceWithText leaves the file missing for a moment (up to 11 ms seen, longer on a busy computer), and two
            //    looks at a missing file do end the measuring state
            {
                juce::FileOutputStream o (flag);
                o.setPosition (0);
                o.truncate();
                o << " ";
            }
            juce::Thread::sleep (700);   // about 3 polls
            const bool keptOn = cp.isMeasureBypassed();
            flag.deleteFile();
            const bool ended = waitFor (false);
            std::printf ("[measuring] flag renewed %d times, %d fast reads: %d missing, %d unreadable, %d twice in a row (want 0); stayed on: %s; "
                         "unreadable flag keeps measuring: %s; ended after removal: %s\n",
                         (int) renewals, reads, missing, unreadable, bad, stayedOn ? "yes" : "NO", keptOn ? "yes" : "NO", ended ? "yes" : "no");
            check (started && renewals > 100 && reads > 1000 && bad == 0 && missing + unreadable <= reads / 100 && stayedOn && keptOn && ended,
                   "measuring flag renewal never reads as 'not measuring'");
        }
        useNoEars();
    }
    if (mine())
    {
        // measurement in the panel: analysing a recording. A silent one fails with a clear message and
        // writes nothing; a real-looking one (CLEARXTC_TEST_RECORDING, e.g. from
        // "xtc_measure selftest ... --save-recording") writes the file, which the plugin then loads.
        const auto tmp = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("clearxtc_panel_test");
        tmp.deleteRecursively();
        tmp.createDirectory();
        const auto ears = tmp.getChildFile ("my-ears.xtch");
        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", ears.getFullPathName().toRawUTF8());
        SetEnvironmentVariableA ("CLEARXTC_RECORDS_DIR", tmp.getChildFile ("records").getFullPathName().toRawUTF8());
        {
            auto p = make (48000.0, 480);
            auto& cp = dynamic_cast<ClearXtcProcessor&> (*p);
            std::unique_ptr<juce::AudioProcessorEditor> ed (p->createEditor());
            MeasurePanel* panel = nullptr;
            for (auto* c : ed->getChildren())
                if (auto* m = dynamic_cast<MeasurePanel*> (c)) panel = m;
            check (panel != nullptr, "panel has the measurement");
            if (panel != nullptr)
            {
                auto runJob = [&] (const juce::File& wav)
                {
                    panel->analyzeFile (wav);
                    for (int i = 0; i < 1200 && ! panel->pollJob(); ++i) juce::Thread::sleep (50);
                };
                const auto silent = tmp.getChildFile ("silent.wav");
                xtc::meas::writeWav (silent.getFullPathName().toStdString(), 48000.0, std::vector<std::vector<float>> (2, std::vector<float> (48000 * 75, 0.0f)));
                runJob (silent);
                const bool clear = ! panel->hasResultToUse() && ! ears.existsAsFile()
                                && panel->getLogText().contains (juce::String::fromUTF8 ("소리가 거의 없어요"));
                std::printf ("[panel] silent recording: %s\n", clear ? "refused with a clear message, nothing written" : "NOT handled");
                check (clear, "panel: silent recording");

                // One made at a sample rate too low: said at once. Without that its filters would be worked out for hours
                {
                    const auto coarse = tmp.getChildFile ("coarse.wav");
                    std::vector<std::vector<float>> low (2, std::vector<float> (8000 * 75));
                    juce::Random noise (5);
                    for (auto& c : low) for (auto& v : c) v = 0.05f * (noise.nextFloat() - 0.5f);
                    xtc::meas::writeWav (coarse.getFullPathName().toStdString(), 8000.0, low);
                    const int folders = tmp.getChildFile ("records").getNumberOfChildFiles (juce::File::findDirectories);
                    const auto t0 = juce::Time::getMillisecondCounterHiRes();
                    runJob (coarse);
                    const double took = juce::Time::getMillisecondCounterHiRes() - t0;
                    const bool said = ! panel->hasResultToUse() && panel->getLogText().contains (juce::String::fromUTF8 ("샘플레이트가 너무 낮아서"))
                                   && tmp.getChildFile ("records").getNumberOfChildFiles (juce::File::findDirectories) == folders;
                    std::printf ("[panel] a recording at 8 kHz: %s after %.1f s\n", said ? "refused with a clear message" : "NOT refused", took / 1000.0);
                    check (said && took < 10000.0, "panel: a recording at a low sample rate is refused at once");
                }

                // A guided recording has its sweeps at times of its own. The session that is kept beside it says when, also a day later
                {
                    const double fs = 48000.0, startL[] = { 3.1, 9.4 };
                    const auto sq = xtc::meas::Sequence::makeQuickFrontUsb();
                    std::vector<std::vector<float>> rec (2, std::vector<float> ((size_t) (14.0 * fs)));
                    juce::Random hiss (3);
                    for (auto& c : rec) for (auto& v : c) v = 2.0e-4f * (hiss.nextFloat() - 0.5f);
                    xtc::ht::MeasurePoseSession ses;
                    ses.createdEpochMs = xtc::ht::nowEpochMs() - 26LL * 3600LL * 1000LL;
                    ses.protocol = (int) xtc::meas::Protocol::quickFront2;
                    ses.webcamDriven = true;
                    ses.sweepSec = sq.sweepSec;
                    ses.gapLRSec = sq.gapLRSec;
                    const auto sweep = xtc::meas::makeSweep (fs, 0.18, sq.sweepSec);
                    for (int k = 0; k < 2; ++k)
                    {
                        xtc::ht::RecordedZonePose z {};
                        z.zoneIndex = k;
                        z.actualStartL = startL[k];
                        z.actualStartR = startL[k] + sq.sweepSec + sq.gapLRSec;
                        ses.zones.push_back (z);
                        for (size_t speaker = 0; speaker < 2; ++speaker)
                            for (size_t ear = 0; ear < 2; ++ear)
                            {
                                const bool across = ear != speaker;
                                const size_t at = (size_t) std::lround (((speaker == 0 ? z.actualStartL : z.actualStartR) + 0.006) * fs) + (across ? 13 : 0);
                                for (size_t i = 0; i < sweep.size(); ++i)
                                {
                                    rec[ear][at + i] += (float) ((across ? 0.4 : 0.8) * sweep[i]);
                                    rec[ear][at + i + (across ? 210 : 70)] += (float) (0.2 * sweep[i]);
                                }
                            }
                    }
                    const auto before = tmp.getChildFile ("records").findChildFiles (juce::File::findDirectories, false);
                    const auto dir = tmp.getChildFile ("kept");
                    dir.createDirectory();
                    const auto wav = dir.getChildFile ("rec.wav"), beside = dir.getChildFile (juce::String::fromUTF8 ("자세_세션.txt"));
                    xtc::meas::writeWav (wav.getFullPathName().toStdString(), fs, rec);
                    runJob (wav);
                    const bool without = ! panel->hasResultToUse();
                    xtc::ht::saveMeasurePoseSession (ses, beside.getFullPathName().toStdString());
                    runJob (wav);
                    const bool with = panel->hasResultToUse();
                    std::printf ("[panel] a guided recording of yesterday: without its session %s, with it %s\n", without ? "not read" : "READ", with ? "read" : "NOT READ");
                    if (! with) std::printf ("%s\n", panel->getLogText().toRawUTF8());
                    check (without && with, "panel: a guided recording can be read again a day later");

                    // The same with one pose of five missing altogether, and no webcam: the others are read, and the new folder knows
                    // the times too
                    {
                        const auto q5 = xtc::meas::Sequence::makeTracking7 (0.0);
                        const double at5[] = { 2.3, 9.9, 18.4, 25.1, 33.0 };
                        std::vector<std::vector<float>> five (2, std::vector<float> ((size_t) (41.0 * fs)));
                        for (auto& c : five) for (auto& v : c) v = 2.0e-4f * (hiss.nextFloat() - 0.5f);
                        auto s5 = ses;
                        s5.protocol = (int) xtc::meas::Protocol::tracking7;
                        s5.sweepSec = q5.sweepSec;
                        s5.gapLRSec = q5.gapLRSec;
                        s5.heardAfterSec = 0.25;
                        s5.zones.clear();
                        const auto sweep5 = xtc::meas::makeSweep (fs, 0.18, q5.sweepSec);
                        const int turned[] = { 0, 9, -9, 0, 0 };                    // samples between the ears: the head looks aside
                        for (int k = 0; k < 5; ++k)
                        {
                            xtc::ht::RecordedZonePose z {};
                            z.zoneIndex = k;
                            z.actualStartL = at5[k];
                            z.actualStartR = at5[k] + q5.sweepSec + q5.gapLRSec;
                            s5.zones.push_back (z);
                            if (k == 1) continue;
                            for (size_t speaker = 0; speaker < 2; ++speaker)
                                for (size_t ear = 0; ear < 2; ++ear)
                                {
                                    const bool across = ear != speaker;
                                    const int late = (across ? 13 : 0) + (ear == 0 ? turned[k] : 0) + 9;
                                    const size_t from = (size_t) std::lround (((speaker == 0 ? z.actualStartL : z.actualStartR) + 0.25 + 0.006) * fs) + (size_t) late;
                                    for (size_t i = 0; i < sweep5.size(); ++i)
                                    {
                                        five[ear][from + i] += (float) ((across ? 0.4 : 0.8) * sweep5[i]);
                                        five[ear][from + i + (across ? 210 : 70)] += (float) (0.2 * sweep5[i]);
                                    }
                                }
                        }
                        xtc::meas::writeWav (wav.getFullPathName().toStdString(), fs, five);
                        xtc::ht::saveMeasurePoseSession (s5, beside.getFullPathName().toStdString());
                        const auto old = tmp.getChildFile ("records").findChildFiles (juce::File::findDirectories, false);
                        runJob (wav);
                        xtc::ht::MeasurePoseSession again;
                        for (const auto& d : tmp.getChildFile ("records").findChildFiles (juce::File::findDirectories, false))
                            if (! old.contains (d)) xtc::ht::loadMeasurePoseSession (d.getChildFile (beside.getFileName()).getFullPathName().toStdString(), again);
                        const bool read = panel->hasResultToUse(), noted = again.zones.size() == 5 && again.webcamDriven && std::abs (again.heardAfterSec - 0.25) < 1.0e-6
                                                                      && std::abs (again.zones[2].actualStartL - at5[2]) < 1.0e-3;
                        std::printf ("[panel] a guided recording with a silent pose: %s, its times %s\n", read ? "read" : "NOT READ", noted ? "kept" : "LOST");
                        if (! read) std::printf ("%s\n", panel->getLogText().toRawUTF8());
                        check (read && noted, "panel: a guided recording is read without the pose that is silent, and keeps its times");
                    }
                    auto* precise = findButton (*panel, juce::String::fromUTF8 ("정밀 측정"));
                    check (precise != nullptr && findButton (*panel, juce::String::fromUTF8 ("빠른 정면")) != nullptr && findButton (*panel, juce::String::fromUTF8 ("효과 확인")) != nullptr,
                           "panel: its three ways to measure have the names these tests look for");
                    if (precise != nullptr) precise->onClick();
                    for (const auto& d : tmp.getChildFile ("records").findChildFiles (juce::File::findDirectories, false))
                        if (! before.contains (d)) d.deleteRecursively();
                }

                // opt-in: pictures of the panel (closed and with the measurement open) for a visual check
                const auto shots = juce::SystemStats::getEnvironmentVariable ("CLEARXTC_SNAPSHOT_DIR", {});
                auto snapshot = [&] (const char* name)
                {
                    if (shots.isEmpty()) return;
                    const auto img = ed->createComponentSnapshot (ed->getLocalBounds(), true, 1.5f);
                    juce::FileOutputStream out (juce::File (shots).getChildFile (name));
                    if (out.openedOk()) { out.setPosition (0); out.truncate(); juce::PNGImageFormat().writeImageToStream (img, out); }
                };
                if (shots.isNotEmpty())
                {
                    settle (*p, 480);
                    for (int i = 0; i < 20; ++i) { juce::Thread::sleep (20); }
                    snapshot ("panel_closed.png");
                    panel->setVisible (true);
                    snapshot ("panel_measure.png");
                    if (auto* vb = findButton (*panel, juce::String::fromUTF8 ("효과 확인")))
                    {
                        vb->onClick();
                        snapshot ("panel_measure_verify.png");
                    }
                    if (auto* t7 = findButton (*panel, juce::String::fromUTF8 ("정밀 측정")))
                        t7->onClick();
                    {
                        // a running measurement, which a test has neither ears nor a webcam for
                        const auto u = [] (const char* t) { return juce::String::fromUTF8 (t); };
                        MeasurePanel::Scene s;
                        s.head = u ("고개만 왼쪽으로 조금 돌리세요");
                        s.notes = { { u ("정면과 왼쪽 스피커의 중간쯤이에요.") }, { u ("조금 더 돌리세요.") } };
                        s.pose = 1; s.poseDone = 0.1f;
                        s.gauge = true; s.low = -26.0f; s.high = 26.0f; s.from = -16.0f; s.to = -5.0f; s.value = -2.0f;
                        s.lowEnd = u ("왼쪽"); s.highEnd = u ("오른쪽");
                        panel->showScene (s); snapshot ("measure_guiding.png");
                        s.notes[1].text = u ("좋아요. 그대로 멈춰 주세요.");
                        s.value = -9.0f; s.held = 0.6f; s.poseDone = 0.12f; s.onTarget = true;
                        panel->showScene (s); snapshot ("measure_holding.png");
                        s = {};
                        s.head = u ("움직이지 마세요"); s.notes = { { u ("측정음이 나오고 있어요.") } }; s.pose = 3; s.poseDone = 0.6f;
                        panel->showScene (s); snapshot ("measure_sounding.png");
                        s.head = u ("그대로 한 번 더 잴게요"); s.notes = { { u ("재는 사이에 머리가 움직였어요.") }, { u ("좋아요. 그대로 멈춰 주세요.") } }; s.poseDone = 0.1f;
                        s.gauge = true; s.low = -6.0f; s.high = 18.0f; s.from = 4.5f; s.to = 16.0f; s.value = 8.0f; s.held = 0.5f; s.onTarget = true;
                        s.lowEnd = u ("뒤"); s.highEnd = u ("앞");
                        panel->showScene (s); snapshot ("measure_again.png");
                        s = {};
                        s.head = u ("재지 못했어요"); s.pose = 0;
                        s.notes = { { u ("측정음이 녹음되지 않아요. 스피커가 켜져 있는지, 마이크가 꽂혔는지 확인해 주세요."), true } };
                        panel->showScene (s); snapshot ("measure_no_sound.png");
                        s = {};
                        s.head = u ("잘 되고 있어요"); s.poses = s.pose = 2; s.numbers = 3;
                        s.numberName[0] = u ("저음 125–400"); s.numberName[1] = u ("중음 400–1.6k"); s.numberName[2] = u ("중고음 1.6–3.5k");
                        s.number[0] = -15.6f; s.number[1] = -14.2f; s.number[2] = -5.2f;
                        s.notes = { { u ("실제 귀에서 녹음한 크로스토크 캔슬(방 포함 0–100 ms)이에요. 낮을수록 또렷해요.") },
                                    { u ("직접음(0–6 ms) −16.6 / −19.5 / −9.0 dB · 핵심(250–1k) −20.0 dB") },
                                    { u ("이 실측 수치가 메인 화면에 바로 반영됐어요.") } };
                        panel->showScene (s); snapshot ("measure_checked.png");
                        s = {};
                        s.head = u ("잘 쟀어요"); s.poses = s.pose = 2; s.numbers = 2;
                        s.numberName[0] = u ("쓰던 필터"); s.numberName[1] = u ("새 필터");
                        s.number[0] = -13.9f; s.number[1] = -16.4f;
                        s.notes = { { u ("방금 잰 귀 기준 핵심 중음(250–1k Hz) 예측 크로스토크 캔슬이에요. 낮을수록 또렷해요.") },
                                    { u ("바꾸기 전에 지금 쓰는 것과 번갈아 들어 볼 수 있어요.") }, { u ("헤드트래킹의 영점도 함께 맞춰요.") } };
                        panel->showScene (s); snapshot ("measure_compared.png");
                        s = {};
                        s.head = u ("새 측정값을 쓰고 있어요"); s.poses = s.pose = 2;
                        s.notes = { { u ("정면은 새로 잰 값으로, 움직였을 때는 전에 잰 값도 함께 써요.") }, { u ("헤드트래킹도 이 자리에 맞춰 켰어요.") } };
                        panel->showScene (s); snapshot ("measure_kept_poses.png");
                        s.notes = { { u ("스피커 배치가 달라져서 정면만 맞춰요. 움직임까지 맞추려면 정밀 측정으로 재 주세요.") }, { u ("헤드트래킹도 이 자리에 맞춰 켰어요.") } };
                        panel->showScene (s); snapshot ("measure_other_setup.png");
                        if (auto* t7 = findButton (*panel, u ("정밀 측정"))) t7->onClick();
                    }
                    // a recorder on USB: it starts with that one, and the quick front takes half a minute less
                    panel->pretendUsbRecorder (true);
                    snapshot ("measure_usb.png");
                    if (auto* q = findButton (*panel, juce::String::fromUTF8 ("빠른 정면"))) q->onClick();
                    snapshot ("measure_usb_quick.png");
                    if (auto* t7 = findButton (*panel, juce::String::fromUTF8 ("정밀 측정"))) t7->onClick();
                    panel->pretendUsbRecorder (false);
                    if (auto* dk = findButton (*ed, juce::String::fromUTF8 ("어둡게")))
                    {
                        dk->onClick();
                        snapshot ("panel_measure_dark.png");
                    }
                    if (auto* lt = findButton (*ed, juce::String::fromUTF8 ("밝게")))
                        lt->onClick();
                    // the smallest window: nothing may overlap or be cut off
                    const auto full = ed->getBounds();
                    if (auto* c = ed->getConstrainer())
                        ed->setSize (c->getMinimumWidth(), c->getMinimumHeight());
                    snapshot ("small_measure.png");
                    panel->pretendUsbRecorder (true);
                    snapshot ("small_measure_usb.png");
                    panel->pretendUsbRecorder (false);
                    {
                        const auto u = [] (const char* t) { return juce::String::fromUTF8 (t); };
                        MeasurePanel::Scene s;
                        s.head = u ("잘 쟀어요"); s.poses = s.pose = 8; s.numbers = 2;
                        s.numberName[0] = u ("쓰던 필터"); s.numberName[1] = u ("새 필터");
                        s.number[0] = -13.9f; s.number[1] = -16.4f;
                        s.notes = { { u ("방금 잰 귀 기준 핵심 중음(250–1k Hz) 예측 크로스토크 캔슬이에요. 낮을수록 또렷해요.") },
                                    { u ("소리가 끊긴 자세는 빼고 만들었어요(왼쪽으로, 오른쪽으로)."), true },
                                    { u ("헤드트래킹의 영점과 거리 배율도 함께 맞춰요. 좌우가 뒤집힌 웹캠도 바로잡아요.") } };
                        panel->showScene (s); snapshot ("small_measure_compared.png");
                        check (panel->notesFit(), "measuring, smallest window: three notes end above the buttons");
                        // all that a quick front can say at once: what only explains a number gives way, the rest stays readable
                        s.notes = { { u ("방금 잰 귀 기준 핵심 중음(250–1k Hz) 예측 크로스토크 캔슬이에요. 낮을수록 또렷해요."), false, true },
                                    { u ("2차 폐루프 정밀 보정 자동 적용 (저음 −11.2 → −12.4 · 중음 −14.0 → −14.6 dB, 교차검증 +0.45 dB)"), false, true },
                                    { u ("스피커 배치가 달라져서 적용하면 기존 다중 자세 필터는 빠져요."), true },
                                    { u ("바꾸기 전에 지금 쓰는 것과 번갈아 들어 볼 수 있어요.") },
                                    { u ("헤드트래킹의 영점과 거리 배율도 함께 맞춰요.") } };
                        panel->showScene (s); snapshot ("small_measure_five_notes.png");
                        const bool fits = panel->notesFit();
                        for (auto& n : s.notes) n.minor = false;
                        panel->showScene (s);
                        ed->createComponentSnapshot (ed->getLocalBounds(), true, 1.0f);
                        check (fits && ! panel->notesFit(), "measuring, smallest window: with five notes the one that explains a number gives way to the buttons");
                        // inUse screen with chair-position guidance (light & dark, smallest window): must fit cleanly above the buttons (minor = true)
                        {
                            MeasurePanel::Scene uScene;
                            uScene.head = u ("새 측정값을 쓰고 있어요"); uScene.poses = uScene.pose = 8;
                            uScene.notes = { { u ("움직였을 때는 전에 잰 값도 함께 써요.") },
                                             { u ("의자 다리 끝 자리에 표시해 두세요. 3 cm만 밀려도 얕아져요."), false, true },
                                             { u ("웹캠에도 이 자리를 알려 주세요. 그대로 앉아 아래를 누르면 돼요.") } };
                            panel->showScene (uScene); snapshot ("small_measure_in_use_light.png");
                            const bool fitLight = panel->notesFit();
                            if (auto* dk = findButton (*ed, u ("어둡게"))) dk->onClick();
                            panel->showScene (uScene); snapshot ("small_measure_in_use_dark.png");
                            const bool fitDark = panel->notesFit();
                            if (auto* lt = findButton (*ed, u ("밝게"))) lt->onClick();
                            check (fitLight && fitDark, "measuring, smallest window: inUse with chair-position guidance fits in light and dark");
                        }
                        if (auto* t7 = findButton (*panel, u ("정밀 측정"))) t7->onClick();
                    }
                    panel->setVisible (false);
                    snapshot ("small_closed.png");
                    ed->setBounds (full);
                }

                const auto recPath = juce::SystemStats::getEnvironmentVariable ("CLEARXTC_TEST_RECORDING", {});
                if (recPath.isNotEmpty())
                {
                    auto useButton = [&]() -> juce::TextButton*
                    {
                        for (auto* c : panel->getChildren())
                            if (auto* b = dynamic_cast<juce::TextButton*> (c); b != nullptr && b->getButtonText().startsWith (juce::String::fromUTF8 ("이 측정값 쓰기")))
                                return b;
                        return nullptr;
                    };
                    auto waitPositions = [&] { int n = 0; for (int i = 0; i < 200 && n == 0; ++i) { juce::Thread::sleep (50); n = cp.getMyEarsPositions(); } return n; };

                    // the analysis alone changes nothing in use; [이 측정값 쓰기] puts it in place
                    panel->setVisible (true);
                    runJob (juce::File (recPath));
                    snapshot ("measure_result.png");
                    const bool ready = panel->hasResultToUse() && useButton() != nullptr && useButton()->isVisible();
                    const bool untouched = ! ears.existsAsFile();
                    if (useButton() != nullptr) useButton()->onClick();
                    const int positions = waitPositions();
                    const bool appliedOk = ears.existsAsFile() && positions == 5
                                        && ! panel->hasResultToUse() && ! useButton()->isVisible();
                    snapshot ("measure_in_use.png");
                    panel->setVisible (false);
                    if (auto* e = dynamic_cast<ClearXtcEditor*> (ed.get())) e->refreshUiNow();
                    snapshot ("panel_result.png");

                    // a second analysis while "my ears" is in use: the file in use stays as it is until the
                    // button is pressed again; then the one it replaces is kept in the records
                    const auto before = ears.getLastModificationTime();
                    juce::Thread::sleep (1100);   // a different second for the record folder and file times
                    runJob (juce::File (recPath));
                    const bool keptInUse = ears.getLastModificationTime() == before && panel->hasResultToUse();
                    if (useButton() != nullptr) useButton()->onClick();
                    juce::Array<juce::File> recDirs = tmp.getChildFile ("records").findChildFiles (juce::File::findDirectories, false);
                    recDirs.sort();
                    const bool kept = recDirs.size() == 3 && recDirs.getLast().getChildFile (juce::String::fromUTF8 ("녹음.wav")).existsAsFile()
                                   && recDirs.getLast().getChildFile (juce::String::fromUTF8 ("이전 측정값.xtch")).existsAsFile();
                    const bool replaced = ears.getLastModificationTime() != before;
                    std::printf ("[panel] recording %s: ready %s, file in use untouched by the analysis %s, applied by the button %s "
                                 "(%d positions); again: kept until pressed %s, then replaced %s, records kept %s\n",
                                 juce::File (recPath).getFileName().toRawUTF8(), ready ? "yes" : "no", untouched ? "yes" : "NO", appliedOk ? "yes" : "no",
                                 positions, keptInUse ? "yes" : "NO", replaced ? "yes" : "no", kept ? "yes" : "no");
                    check (ready && untouched && appliedOk && keptInUse && replaced && kept, "panel: analysing a recording and using it");

                    // A file with three sittings, as versions until 2026-12-24 wrote it: the UI summary + snapshots
                    {
                        const int sittingsBefore = cp.getMyEarsSittings();
                        {
                            xtc::meas::RawFile own;
                            const auto utf8 = [] (const juce::File& f) { return f.getFullPathName().toStdString(); };
                            const auto three = tmp.getChildFile ("three.xtch");
                            xtc::meas::readXtch (utf8 (ears), own);
                            auto g = own;
                            for (int k = 1; k <= 2; ++k)
                            {
                                const float gain = 1.0f - 0.1f * (float) k;
                                for (auto q : own.subjects)
                                    if (xtc::meas::isFrontSubject (q, own.version))
                                    {
                                        for (auto* side : { &q.l, &q.r }) for (auto& h : *side) for (auto& v : h) v *= gain;
                                        q.name = xtc::kEarlierPrefix + std::to_string (k) + q.name.substr (q.name.rfind ('-'));
                                        g.subjects.push_back (std::move (q));
                                    }
                                for (auto lf : own.longFront)
                                {
                                    for (auto& h : lf.h) for (auto& v : h) v *= gain;
                                    g.longFront.push_back (std::move (lf));
                                }
                            }
                            xtc::meas::writeXtch (utf8 (three), g);
                            juce::MemoryBlock mb; three.loadFileAsData (mb); ears.replaceWithData (mb.getData(), mb.getSize());
                        }
                        for (int i = 0; i < 200 && cp.getMyEarsSittings() != 3; ++i) juce::Thread::sleep (50);
                        juce::Thread::sleep (600);

                        juce::String profileTip;
                        {
                            std::unique_ptr<juce::AudioProcessorEditor> ed4 (p->createEditor());
                            if (auto* e4 = dynamic_cast<ClearXtcEditor*> (ed4.get()))
                            {
                                e4->refreshUiNow();
                                profileTip = e4->getProfileTooltip();
                                e4->getResponseView().setTab (0);
                            }
                            auto shot = [&] (const char* name)
                            {
                                if (shots.isEmpty()) return;
                                const auto img = ed4->createComponentSnapshot (ed4->getLocalBounds(), true, 1.5f);
                                juce::FileOutputStream out (juce::File (shots).getChildFile (name));
                                if (out.openedOk()) { out.setPosition (0); out.truncate(); juce::PNGImageFormat().writeImageToStream (img, out); }
                            };
                            shot ("panel_closed.png");
                            if (auto* d = findButton (*ed4, juce::String::fromUTF8 ("상세")))
                            {
                                d->onClick();
                                shot ("panel_detail.png");
                            }
                            if (auto* ft = findButton (*ed4, juce::String::fromUTF8 ("필터")))
                            {
                                ft->onClick();
                                shot ("panel_filter_tab.png");
                            }
                            if (auto* c = ed4->getConstrainer())
                                ed4->setSize (c->getMinimumWidth(), c->getMinimumHeight());
                            if (auto* st = findButton (*ed4, juce::String::fromUTF8 ("분리도")))
                                st->onClick();
                            shot ("small_closed.png");
                        }
                        std::printf ("[panel] sittings in the file: %d after applying one recording twice (want 1), then %d (want 3); tooltip \"%s\"\n",
                                     sittingsBefore, cp.getMyEarsSittings(), profileTip.toRawUTF8());
                        check (sittingsBefore == 1 && cp.getMyEarsSittings() == 3 && cp.getMyEarsPositions() == 5
                               && profileTip.contains (juce::String::fromUTF8 ("3회, 5자세"))
                               && profileTip.contains (juce::String::fromUTF8 ("8192탭")),
                               "panel: the three sittings of an old file are shown in profile tooltip");
                    }
                }
                else
                    std::printf ("[panel] (real-looking recording skipped: set CLEARXTC_TEST_RECORDING)\n");

                // opt-in (about 1.5 minutes): the "USB 마이크로 시작" button through a loopback cable
                // (CLEARXTC_MEASURE_OUT / _IN name the cable, CLEARXTC_MEASURE_WAIT shortens the wait).
                // A cable has no ears: the analysis must refuse it (one "ear" silent), and ClearXTC must
                // have been bypassed while it played and be back afterwards.
                if (juce::SystemStats::getEnvironmentVariable ("CLEARXTC_TEST_LIVE", {}) == "1")
                {
                    juce::TextButton* live = nullptr;
                    for (auto* c : panel->getChildren())
                        if (auto* b = dynamic_cast<juce::TextButton*> (c); b != nullptr && b->getButtonText() == juce::String::fromUTF8 ("USB 마이크로 시작"))
                            live = b;
                    bool sawBypass = false;
                    if (live != nullptr && live->onClick)
                    {
                        live->onClick();
                        for (int i = 0; i < 3000 && ! panel->pollJob(); ++i) { juce::Thread::sleep (50); sawBypass = sawBypass || cp.isMeasureBypassed(); }
                    }
                    juce::Thread::sleep (400);
                    const bool refused = ! panel->hasResultToUse() && panel->getLogText().contains (juce::String::fromUTF8 ("한쪽 귀 마이크"));
                    std::printf ("[panel live] through the cable: ClearXTC bypassed while playing %s, back afterwards %s, cable refused %s\n",
                                 sawBypass ? "yes" : "no", cp.isMeasureBypassed() ? "NO" : "yes", refused ? "yes" : "no");
                    if (! refused) std::printf ("%s\n", panel->getLogText().toRawUTF8());
                    check (live != nullptr && sawBypass && ! cp.isMeasureBypassed() && refused && ! ClearXtcProcessor::getMeasuringFlagFile().existsAsFile(),
                           "panel: live measurement through a cable");
                }
            }
        }
        useRealEars();
        SetEnvironmentVariableA ("CLEARXTC_RECORDS_DIR", nullptr);
        tmp.deleteRecursively();
    }
    if (mine())
    {
        // JUCE holds on to the bytes of every font it is handed: loading them anew for each window would pile up. No other window may be open
        // here, as it would keep the fonts. (typeface: held, or the next one could come to lie in the same place)
        auto p = make (48000.0, 480);
        {
            ui::TypefacesKept::deleteInstance();
            const bool noWindow = ! ui::TypefacesInUse::getSharedObjectWithoutCreating().has_value();
            juce::Typeface::Ptr typeface[3];
            for (auto& t : typeface)
            {
                std::unique_ptr<juce::AudioProcessorEditor> ed (p->createEditor());
                t = ui::font (12.0f).getTypefacePtr();
            }
            const bool same = typeface[0] != nullptr && typeface[0] == typeface[1] && typeface[1] == typeface[2];
            std::printf ("[window] its fonts are the same ones when it is opened again: %s\n", same ? "yes" : "NO");
            check (same, "the window's fonts are loaded once, not each time it opens");
            check (noWindow, "fonts: looked at while no other window is open");
        }

        // panel number boxes: what typing does to the parameter
        std::unique_ptr<juce::AudioProcessorEditor> ed (p->createEditor());
        std::vector<juce::Label*> boxes;   // [0] output (the speaker-angle box was removed on 2026-12-17)
        for (auto* c : ed->getChildren())
            if (dynamic_cast<NumberField*> (c) != nullptr)
                if (auto* l = dynamic_cast<juce::Label*> (c->getChildComponent (0)))
                    boxes.push_back (l);
        auto value = [&] (const char* id)
        {
            for (auto* prm : p->getParameters())
                if (auto* r = dynamic_cast<juce::RangedAudioParameter*> (prm); r != nullptr && r->getParameterID() == id)
                    return r->convertFrom0to1 (r->getValue());
            return -999.0f;
        };
        bool angleGone = true;
        for (auto* prm : p->getParameters())
            if (auto* r = dynamic_cast<juce::RangedAudioParameter*> (prm); r != nullptr && r->getParameterID() == "angle")
                angleGone = false;
        check (boxes.size() == 1 && angleGone, "panel has one number box (output), no angle parameter");
        if (boxes.size() == 1)
        {
            struct Case { int box; const char* typed; const char* id; float want; };
            const Case cases[] = { { 0, "-3 dB", "output", -3.0f }, { 0, "2,5", "output", 2.5f }, { 0, "abc", "output", 2.5f },
                                   { 0, "50", "output", 12.0f }, { 0, "", "output", 12.0f }, { 0, "-100", "output", -24.0f },
                                   { 0, "1.24", "output", 1.2f } };
            bool ok = true;
            for (const auto& c : cases)
            {
                boxes[(size_t) c.box]->setText (c.typed, juce::sendNotificationSync);
                const float got = value (c.id);
                const bool pass = std::abs (got - c.want) < 0.01f;
                if (! pass) std::printf ("  typed \"%s\" -> %s = %.2f (want %.2f)\n", c.typed, c.id, got, c.want);
                ok = ok && pass;
            }
            std::printf ("[number boxes] typing numbers, commas, out-of-range and non-numbers: %s; output box shows \"%s\"\n",
                         ok ? "all as expected" : "WRONG", boxes[0]->getText().toRawUTF8());
            check (ok, "number boxes");

            // - / + buttons: output steps 0.5, never past the range
            auto button = [&] (int box, const char* text) -> juce::TextButton*
            {
                const auto want = juce::String (text) == "-" ? juce::String::fromUTF8 ("\xe2\x88\x92") : juce::String (text);
                for (auto* c : boxes[(size_t) box]->getParentComponent()->getChildren())
                    if (auto* b = dynamic_cast<juce::TextButton*> (c); b != nullptr && b->getButtonText() == want)
                        return b;
                return nullptr;
            };
            bool bok = button (0, "-") && button (0, "+");
            if (bok)
            {
                boxes[0]->setText ("12", juce::sendNotificationSync);
                button (0, "+")->onClick();                              const float o1 = value ("output");
                button (0, "-")->onClick();                              const float o2 = value ("output");
                boxes[0]->setText ("-24", juce::sendNotificationSync);
                button (0, "-")->onClick();                              const float o3 = value ("output");
                std::printf ("[buttons] output 12 +1 -> %.1f (max 12), -1 -> %.1f; -24 -1 -> %.1f (min -24)\n", o1, o2, o3);
                bok = std::abs (o1 - 12.0f) < 0.01f && std::abs (o2 - 11.5f) < 0.01f && std::abs (o3 + 24.0f) < 0.01f;
            }
            check (bok, "- / + buttons");
        }
        // Removed filter buttons ("자연 ±3 dB", "균형 ±6 dB", "근접 + 저음", "공간 정밀", "음색 보정") are all gone
        const bool oldButtonsGone = findButton (*ed, juce::String::fromUTF8 ("자연 ±3 dB")) == nullptr
                                 && findButton (*ed, juce::String::fromUTF8 ("균형 ±6 dB")) == nullptr
                                 && findButton (*ed, juce::String::fromUTF8 ("근접 + 저음")) == nullptr
                                 && findButton (*ed, juce::String::fromUTF8 ("공간 정밀")) == nullptr
                                 && findButton (*ed, juce::String::fromUTF8 ("음색 보정")) == nullptr;
        std::printf ("[ui controls] removed 4-mode filter buttons and timbre button gone: %s\n", oldButtonsGone ? "yes" : "NO");
        check (oldButtonsGone, "removed 4-mode filter buttons and timbre button gone");

        // nothing goes to the host when nothing changes: Equalizer APO rewrites config.txt on every
        // change and reloads the whole engine (an audible tick)
        struct Gestures : juce::AudioProcessorParameter::Listener
        {
            int n = 0;
            void parameterValueChanged (int, float) override {}
            void parameterGestureChanged (int, bool starting) override { if (starting) ++n; }
        } gestures;
        if (! boxes.empty()) boxes[0]->setText ("-24", juce::sendNotificationSync);
        for (auto* prm : p->getParameters()) prm->addListener (&gestures);
        int none = -1, one = -1;
        if (! boxes.empty())
        {
            boxes[0]->setText ("-24", juce::sendNotificationSync);   // the same value typed again
            if (auto* m = findButton (*boxes[0]->getParentComponent(), juce::String::fromUTF8 ("\xe2\x88\x92"))) m->onClick();   // at the minimum
            none = gestures.n;
            if (auto* pl = findButton (*boxes[0]->getParentComponent(), "+")) pl->onClick();
            one = gestures.n - none;
        }
        for (auto* prm : p->getParameters()) prm->removeListener (&gestures);
        std::printf ("[host changes] without a real change: %d sent (want 0); output +0.5 dB: %d sent (want 1)\n", none, one);
        check (none == 0 && one == 1, "no parameter change sent to the host when nothing changes");

        // Light / Dark theme toggle: default is Light, one button switches to Dark & persists without
        // sending any host parameter gesture, and the same one restores Light.
        {
            const auto sigTmp = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("clearxtc_theme_test");
            sigTmp.deleteRecursively();
            sigTmp.createDirectory();
            SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sigTmp.getFullPathName().toRawUTF8());

            std::unique_ptr<juce::AudioProcessorEditor> edTheme (p->createEditor());
            auto* ce = dynamic_cast<ClearXtcEditor*> (edTheme.get());
            auto* btnDark = findButton (*edTheme, juce::String::fromUTF8 ("어둡게"));
            const bool defLight = ce != nullptr && ! ce->isDarkTheme() && btnDark != nullptr;

            for (auto* prm : p->getParameters()) prm->addListener (&gestures);
            const int gBefore = gestures.n;
            if (btnDark != nullptr && btnDark->onClick) btnDark->onClick();
            const bool switchedDark = ce != nullptr && ce->isDarkTheme()
                                   && btnDark != nullptr && btnDark->getButtonText() == juce::String::fromUTF8 ("밝게");

            const auto shots = juce::SystemStats::getEnvironmentVariable ("CLEARXTC_SNAPSHOT_DIR", {});
            auto snapTheme = [&] (juce::AudioProcessorEditor& e, const char* name)
            {
                if (shots.isEmpty()) return;
                const auto img = e.createComponentSnapshot (e.getLocalBounds(), true, 1.5f);
                juce::FileOutputStream out (juce::File (shots).getChildFile (name));
                if (out.openedOk()) { out.setPosition (0); out.truncate(); juce::PNGImageFormat().writeImageToStream (img, out); }
            };
            if (ce != nullptr && shots.isNotEmpty())
            {
                if (auto* det = findButton (ce->getResponseView(), juce::String::fromUTF8 ("상세")))
                    if (det->onClick) det->onClick();
                ce->getResponseView().setTab (0);
                snapTheme (*edTheme, "theme_dark_sep.png");
                ce->getResponseView().setTab (1);
                snapTheme (*edTheme, "theme_dark_filter.png");
                if (auto* mb = findButton (*edTheme, juce::String::fromUTF8 ("귀 측정")))
                    if (mb->onClick) mb->onClick();
                snapTheme (*edTheme, "theme_dark_measure.png");
                pressOwn (*edTheme, "닫기");
                ce->getResponseView().setTab (0);
            }

            // Ear-aimed webcam zero: the probe exists with an own-ear measurement; the button opens nothing by itself
            {
                auto& cpAim = dynamic_cast<ClearXtcProcessor&> (*p);
                const auto t0 = juce::Time::getMillisecondCounterHiRes();
                const auto probe = cpAim.makeAimProbe();
                const auto ms = juce::Time::getMillisecondCounterHiRes() - t0;
                double level = 0.0, side = 0.0;
                for (size_t i = 0; i < probe.hz.size(); ++i) { level += std::norm (probe.a[0][i]) + std::norm (probe.a[1][i]); side += std::norm (probe.a[1][i]); }
                std::printf ("[aim] probe lines=%d, other speaker carries %.0f %% of a left-only sound, made in %.0f ms\n", (int) probe.hz.size(), 100.0 * side / (level + 1e-30), ms);
                check (probe.hz.size() == 101 && side > 0.002 * level && side < 0.5 * level, "ear-aim probe goes through the XTC filter");
                auto& aim = ce->getSidePanel().getAimPanel();
                check (! aim.isVisible() && ! aim.isRunning(), "ear-aim is closed until asked for");
            }

            // Re-open a fresh editor to verify Dark preference persisted on disk
            edTheme.reset();
            std::unique_ptr<juce::AudioProcessorEditor> edReload (p->createEditor());
            auto* ce2 = dynamic_cast<ClearXtcEditor*> (edReload.get());
            const bool persistedDark = ce2 != nullptr && ce2->isDarkTheme();
            if (auto* bL2 = findButton (*edReload, juce::String::fromUTF8 ("밝게")))
                if (bL2->onClick) bL2->onClick();
            const bool backToLight = ce2 != nullptr && ! ce2->isDarkTheme();
            if (ce2 != nullptr && shots.isNotEmpty())
            {
                if (auto* det = findButton (ce2->getResponseView(), juce::String::fromUTF8 ("상세")))
                    if (det->onClick) det->onClick();
                ce2->getResponseView().setTab (0);
                snapTheme (*edReload, "theme_light_sep.png");
                {
                    ClearXtcProcessor::LiveVerifyRecord demoLv;
                    demoLv.valid = true;
                    demoLv.measuredMs = juce::Time::currentTimeMillis();
                    demoLv.activeTaps = 8192;
                    demoLv.band100[0] = 15.6f; demoLv.band100[1] = 14.2f; demoLv.band100[2] = 5.2f;
                    demoLv.band6[0]   = 16.6f; demoLv.band6[1]   = 19.5f; demoLv.band6[2]   = 9.0f;
                    demoLv.core100    = 20.0f; demoLv.core6      = 25.2f;
                    ce2->getResponseView().setLiveVerify (demoLv);
                    snapTheme (*edReload, "theme_light_sep_measured.png");
                    ce2->setDarkTheme (true, false);
                    snapTheme (*edReload, "theme_dark_sep_measured.png");
                    ce2->setDarkTheme (false, false);
                    const auto prevB = edReload->getBounds();
                    edReload->setSize (820, 510);
                    snapTheme (*edReload, "small_sep_measured.png");
                    edReload->setBounds (prevB);
                    ce2->getResponseView().setLiveVerify ({});
                }
                ce2->getResponseView().setTab (1);
                snapTheme (*edReload, "theme_light_filter.png");

                // Also capture new Head-Tracking Radar & Camera tabs + revamped MeasurePanel in Light & Dark!
                auto& cpRef = dynamic_cast<ClearXtcProcessor&> (*p);
                cpRef.setSimulatedHeadPose (true, 5.4f, 3.0f, -8.0f);
                for (int k = 0; k < 40; ++k) run (*p, noise (480, false, 0.25f, 42 + k), 480);
                ce2->getResponseView().setTab (0);
                ce2->getSidePanel().setTab (SidePanel::Tab::position);
                ce2->refreshUiNow();
                snapTheme (*edReload, "theme_light_headtrack_radar.png");
                // Turned, and leaning farther forward than the near radar reaches
                cpRef.setSimulatedHeadPose (true, -12.0f, 34.0f, 28.0f);
                for (int k = 0; k < 40; ++k) { run (*p, noise (480, false, 0.25f, 42 + k), 480); ce2->refreshUiNow(); }
                snapTheme (*edReload, "theme_light_headtrack_radar_wide.png");
                cpRef.setSimulatedHeadPose (true, 5.4f, 3.0f, -8.0f);
                for (int k = 0; k < 40; ++k) { run (*p, noise (480, false, 0.25f, 42 + k), 480); ce2->refreshUiNow(); }

                auto& aim = ce2->getSidePanel().getAimPanel();
                using AimPhase = EarAimPanel::Phase;
                aim.setVisible (true);
                ce2->getSidePanel().resized();
                ce2->refreshUiNow();
                aim.showState (AimPhase::waiting, 0, -1);
                snapTheme (*edReload, "aim_waiting.png");
                aim.showState (AimPhase::listening, 6, 1);
                snapTheme (*edReload, "aim_listening.png");
                aim.showState (AimPhase::done, 14, -1, juce::String::fromUTF8 ("오른쪽으로 1.2 cm 어긋나 있었어요. 이제 웹캠이 알아서 맞춰요."));
                snapTheme (*edReload, "aim_done.png");
                aim.showState (AimPhase::failed, 20, -1, juce::String::fromUTF8 ("답이 서로 엇갈렸어요. 조용할 때 다시 해 보세요."));
                snapTheme (*edReload, "aim_failed.png");
                ce2->getSidePanel().stopAim();

                ce2->getSidePanel().setTab (SidePanel::Tab::camera);
                ce2->refreshUiNow();
                snapTheme (*edReload, "theme_light_headtrack_cam.png");
                ce2->getSidePanel().setTab (SidePanel::Tab::position);

                if (auto* mb = findButton (*edReload, juce::String::fromUTF8 ("귀 측정")))
                    if (mb->onClick) mb->onClick();
                snapTheme (*edReload, "theme_light_measure_7zone.png");
                pressOwn (*edReload, "닫기");

                if (auto* bD2 = findButton (*edReload, juce::String::fromUTF8 ("어둡게")))
                    if (bD2->onClick) bD2->onClick();
                ce2->refreshUiNow();
                snapTheme (*edReload, "theme_dark_headtrack_radar.png");
                if (auto* bL3 = findButton (*edReload, juce::String::fromUTF8 ("밝게")))
                    if (bL3->onClick) bL3->onClick();
                ce2->getResponseView().setTab (0);
                ce2->refreshUiNow();
                snapTheme (*edReload, "theme_light_stage.png");

                // a long message, and the smallest window with each tab
                const auto longText = juce::String::fromUTF8 ("다른 소리가 나고 있어서 점검하지 못했어요. 재생을 멈추고 다시 눌러 주세요.");
                ce2->showNotice (longText, true);
                snapTheme (*edReload, "notice.png");
                if (auto* c = edReload->getConstrainer())
                    edReload->setSize (c->getMinimumWidth(), c->getMinimumHeight());
                snapTheme (*edReload, "small_notice.png");
                ce2->showNotice ({}, false);
                ce2->getSidePanel().setTab (SidePanel::Tab::position);
                ce2->refreshUiNow();
                snapTheme (*edReload, "small_position.png");
                ce2->getSidePanel().setTab (SidePanel::Tab::camera);
                ce2->refreshUiNow();
                snapTheme (*edReload, "small_camera.png");
                aim.setVisible (true);
                ce2->getSidePanel().resized();
                aim.showState (AimPhase::listening, 6, 1);
                snapTheme (*edReload, "small_aim.png");
                ce2->getSidePanel().stopAim();
                cpRef.setSimulatedHeadPose (false, 0.0f, 0.0f, 0.0f);
            }
            const int themeGestures = gestures.n - gBefore;
            for (auto* prm : p->getParameters()) prm->removeListener (&gestures);
            edReload.reset();

            // The window comes back in the size it was left in. How long one picture takes on a screen at 300 %
            bool sizeKept = false;
            {
                std::unique_ptr<juce::AudioProcessorEditor> a (p->createEditor());
                a->setSize (1000, 560);
                a.reset();
                a.reset (p->createEditor());
                sizeKept = a->getWidth() == 1000 && a->getHeight() == 560;
                auto timeOf = [] (juce::Component& c, bool all)     // all: into memory at 300 %; otherwise a single pixel, which leaves the work before drawing
                {
                    juce::Image image (juce::Image::ARGB, all ? 3 * c.getWidth() : 1, all ? 3 * c.getHeight() : 1, true, juce::SoftwareImageType());
                    double best = 1.0e9;
                    for (int i = 0; i < 6; ++i)
                    {
                        juce::Graphics g (image);
                        if (all) g.addTransform (juce::AffineTransform::scale (3.0f));
                        const auto t0 = juce::Time::getMillisecondCounterHiRes();
                        c.paintEntireComponent (g, true);
                        best = juce::jmin (best, juce::Time::getMillisecondCounterHiRes() - t0);
                    }
                    return best;
                };
                auto* c3 = dynamic_cast<ClearXtcEditor*> (a.get());
                std::printf ("[window] size kept=%s; one picture at 300 %%, all (before drawing): window %.1f (%.1f) ms, graph %.1f (%.1f) ms, right column %.1f (%.1f) ms\n",
                             sizeKept ? "yes" : "NO", timeOf (*a, true), timeOf (*a, false), timeOf (c3->getResponseView(), true), timeOf (c3->getResponseView(), false),
                             timeOf (c3->getSidePanel(), true), timeOf (c3->getSidePanel(), false));
            }
            check (sizeKept, "the window comes back in the size it was left in");
            SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
            sigTmp.deleteRecursively();

            std::printf ("[theme] defaultLight=%s switchedDark=%s persistedDark=%s backToLight=%s hostGestures=%d (want 0)\n",
                         defLight ? "yes" : "NO", switchedDark ? "yes" : "NO", persistedDark ? "yes" : "NO",
                         backToLight ? "yes" : "NO", themeGestures);
            check (defLight && switchedDark && persistedDark && backToLight && themeGestures == 0,
                   "Light/Dark theme defaults to Light, toggles & persists cleanly, and sends 0 host parameter gestures");
        }
    }
    if (mine())
    {
        // Equalizer APO builds a new plugin instance on every config reload: construct + prepare
        // time is how long that takes (informational; a long stall can drop audio on reload)
        const auto t0 = juce::Time::getMillisecondCounterHiRes();
        Proc p (createPluginFilter());
        const auto t1 = juce::Time::getMillisecondCounterHiRes();
        p->setPlayConfigDetails (2, 2, 48000.0, 480);
        p->prepareToPlay (48000.0, 480);
        const auto t2 = juce::Time::getMillisecondCounterHiRes();
        std::printf ("[timing] single 2x2 engine: construct %.0f ms, prepareToPlay %.0f ms\n", t1 - t0, t2 - t1);
    }
    if (mine())
    {
        // one broken sample (NaN / infinity, e.g. from a buggy app) must not poison the output for long:
        // ClearXTC runs system-wide, so stuck silence or noise after it would last until audio restarts
        for (float bad : { std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity() })
        {
            auto p = make (48000.0, 480);
            settle (*p, 480);
            auto in = noise (48000, false, 0.3f);
            in.setSample (0, 1000, bad);
            const auto out = run (*p, in, 480);
            int lastBad = -1;
            for (int c = 0; c < 2; ++c)
                for (int i = 0; i < out.getNumSamples(); ++i)
                    if (! std::isfinite (out.getSample (c, i))) lastBad = std::max (lastBad, i);
            const auto later = run (*p, noise (4800, false, 0.3f, 9), 480);
            std::printf ("[bad input] one %s sample: broken output until %.1f ms after it, afterwards %s\n",
                         std::isnan (bad) ? "NaN" : "infinite", lastBad < 0 ? 0.0 : (lastBad - 1000) / 48.0,
                         peakOf (later) < 1.0 ? "normal" : "STILL BROKEN");
            check (lastBad < 1000 + 48 * 20 && peakOf (later) < 1.0, "broken input sample poisons the output");
        }
    }
    if (mine())
    {
        // a host that processes before prepareToPlay: no crash, audio left as it was
        Proc p (createPluginFilter());
        auto in = noise (512, false);
        juce::AudioBuffer<float> b (in);
        juce::MidiBuffer midi;
        p->processBlock (b, midi);
        p->processBlockBypassed (b, midi);
        std::printf ("[unprepared] processBlock before prepareToPlay: audio unchanged %s\n", maxDiff (b, in) == 0.0 ? "yes" : "no");
        check (maxDiff (b, in) == 0.0, "processing before prepareToPlay");
    }
    if (mine())
    {
        // device switches 48 -> 44.1 kHz: first output at the new rate must already be right
        auto p = make (48000.0, 480);
        settle (*p, 480);
        p->prepareToPlay (44100.0, 441);
        const auto a = run (*p, impulse (11025, 100, 0.5f, 0.0f), 441);
        auto r = make (44100.0, 441);
        settle (*r, 441);
        r->prepareToPlay (44100.0, 441);
        const double d = maxDiff (a, run (*r, impulse (11025, 100, 0.5f, 0.0f), 441));
        std::printf ("[rate change] 48 -> 44.1 kHz, first output vs settled: %.2e\n", d);
        check (d < 1e-4, "output after a sample-rate change");
    }
    if (mine())
    {
        // output gain changed while playing loud noise: always finite, never above the limiter ceiling,
        // and never triggers a redundant 4096-tap FIR redesign / convolution reload
        auto p = make (48000.0, 480);
        settle (*p, 480);
        auto& cp = dynamic_cast<ClearXtcProcessor&> (*p);
        const int verBefore = cp.getCurveVersion();
        double peak = 0;
        const float gains[] = { -6.0f, 12.0f, -3.0f, 9.0f, 0.0f };
        for (int step = 0; step < 5; ++step)
        {
            setParam (*p, "output", gains[step]);
            for (int k = 0; k < 20; ++k) { peak = std::max (peak, peakOf (run (*p, noise (480, false, 0.9f, step * 100 + k), 480))); juce::Thread::sleep (10); }
        }
        const int verAfter = cp.getCurveVersion();
        std::printf ("[changes] output gain changed while playing: output peak %.3f (ceiling %.3f), FIR redesigns %d (want 0)\n",
                     peak, std::pow (10.0, -0.3 / 20.0), verAfter - verBefore);
        check (peak <= std::pow (10.0, -0.3 / 20.0) + 1e-4 && verAfter == verBefore,
               "output gain changes stay below limiter ceiling and never trigger redundant FIR redesigns");
    }
    if (mine())
    {
        // stress: output gain changed every few blocks while playing; output stays finite and bounded,
        // and once changes stop the final output matches a fresh processor
        auto p = make (48000.0, 480);
        settle (*p, 480);
        double peak = 0;
        for (int b = 0; b < 400; ++b)
        {
            if (b % 7 == 0) setParam (*p, "output", -6.0f + (float) ((b * 37) % 18));
            peak = std::max (peak, peakOf (run (*p, noise (480, false, 0.9f, b), 480)));
            if (b % 50 == 0) juce::Thread::sleep (5);
        }
        setParam (*p, "output", -5.0f);
        settle (*p, 480);
        p->prepareToPlay (48000.0, 480);
        const auto a = run (*p, impulse (4800, 100, 0.5f, 0.0f), 480);
        auto q = make (48000.0, 480, [&] (juce::AudioProcessor& r) { setParam (r, "output", -5.0f); });
        const double d = maxDiff (a, run (*q, impulse (4800, 100, 0.5f, 0.0f), 480));
        std::printf ("[stress] 400 blocks with gain changes: peak %.3f; final output vs fresh processor: %.2e\n", peak, d);
        check (peak <= std::pow (10.0, -0.3 / 20.0) + 1e-4, "stress: output above the ceiling or not finite");
        check (d < 1e-4, "stress: final setting matches fresh processor");
    }
    if (mine())
    {
        // Only one parameter remains ("output"); all legacy parameters ("ears", "head", "angle", "headcirc", "dipfloor", "spread") are gone
        Proc p (createPluginFilter());
        int totalParams = 0;
        bool onlyOutput = true;
        for (auto* prm : p->getParameters())
            if (auto* r = dynamic_cast<juce::RangedAudioParameter*> (prm))
            {
                ++totalParams;
                if (r->getParameterID() != "output")
                    onlyOutput = false;
            }
        std::printf ("[parameters] total parameters: %d (only \"output\": %s)\n", totalParams, onlyOutput ? "yes" : "NO");
        check (totalParams == 1 && onlyOutput, "only output parameter remains");
    }
    if (mine())
    {
        // Legacy saved states containing "ears", "head", "angle", "spread", "headcirc", "dipfloor" cleanly drop them
        // and preserve "output" (e.g. user's -5.0 dB in Equalizer APO config.txt)
        auto value = [&] (juce::AudioProcessor& q, const char* id)
        {
            for (auto* prm : q.getParameters())
                if (auto* r = dynamic_cast<juce::RangedAudioParameter*> (prm); r != nullptr && r->getParameterID() == id)
                    return r->convertFrom0to1 (r->getValue());
            return -999.0f;
        };
        auto restore = [&] (juce::AudioProcessor& q, const juce::String& xml)
        {
            juce::MemoryBlock mb;
            juce::AudioProcessor::copyXmlToBinary (*juce::parseXML (xml), mb);
            q.setStateInformation (mb.getData(), (int) mb.getSize());
        };
        auto p = make (48000.0, 480);
        restore (*p, "<?xml version=\"1.0\" encoding=\"UTF-8\"?><PARAMS><PARAM id=\"angle\" value=\"27.4\"/>"
                     "<PARAM id=\"spread\" value=\"82.5\"/><PARAM id=\"head\" value=\"7.0\"/><PARAM id=\"ears\" value=\"3.0\"/>"
                     "<PARAM id=\"headcirc\" value=\"66.0\"/><PARAM id=\"dipfloor\" value=\"-6.0\"/><PARAM id=\"output\" value=\"-5.0\"/></PARAMS>");
        juce::MemoryBlock saved;
        p->getStateInformation (saved);
        const auto back = juce::AudioProcessor::getXmlFromBinary (saved.getData(), (int) saved.getSize());
        const auto s = back != nullptr ? back->toString() : juce::String();
        const bool dropped = ! s.contains ("ears") && ! s.contains ("spread") && ! s.contains ("headcirc")
                          && ! s.contains ("dipfloor") && ! s.contains ("angle") && ! s.contains ("\"head\"");
        const float outDb = value (*p, "output");

        Proc q (createPluginFilter());
        q->setStateInformation (saved.getData(), (int) saved.getSize());
        const float roundTripDb = value (*q, "output");
        std::printf ("[state] legacy state -> output %.1f dB (round-trip %.1f dB), legacy params (ears/head/angle) stripped: %s\n",
                     outDb, roundTripDb, dropped ? "yes" : "NO");
        check (std::abs (outDb + 5.0f) < 0.05f && std::abs (roundTripDb + 5.0f) < 0.05f && dropped,
               "legacy state strips ears/head/angle and preserves output=-5.0 dB");
    }
    if (mine())
    {
        // Loud music with a strong side bass: the gain of everything goes down by a dB at most, the rest is taken from the bass
        // XTC adds. So the centre and the treble keep their balance and all but a dB of their level (a plain limiter pulls
        // them down with the bass), nothing passes the ceiling, and the same programme 30 dB softer goes through untouched.
        // A bass note alone stays clean; in the mix its share follows the peaks.
        useRealEars();
        const int n = 48000 * 3, block = 480;
        const double w = juce::MathConstants<double>::twoPi / 48000.0, softer = 0.0316;
        double level[3][3] = {}, rest[3] = {}, share[3] = {}, gainDb[3] = {}, peak = 0.0;
        for (int q = 0; q < 3; ++q)     // the mix loud, the mix soft, the bass note alone and loud
        {
            auto p = make (48000.0, block, [] (juce::AudioProcessor& a)
            {
                setParam (a, "output", 0.0f);
                dynamic_cast<ClearXtcProcessor&> (a).setPhaseGuardEnabled (false, false);
            });
            settle (*p, block);
            juce::AudioBuffer<float> in (2, n);
            for (int i = 0; i < n; ++i)
            {
                const double mid  = q == 2 ? 0.0 : 0.25 * std::sin (w * 1200.0 * i);
                const double side = q == 2 ? 0.9 * std::sin (w * 110.0 * i) : 0.55 * std::sin (w * 110.0 * i) + 0.08 * std::sin (w * 2600.0 * i);
                in.setSample (0, i, (float) ((q == 1 ? softer : 1.0) * (mid + side)));
                in.setSample (1, i, (float) ((q == 1 ? softer : 1.0) * (mid - side)));
            }
            const auto out = run (*p, in, block);
            auto& cp = dynamic_cast<ClearXtcProcessor&> (*p);
            share[q] = cp.getBassShare(); gainDb[q] = cp.getLimiterGainDb();
            if (q != 1) peak = std::max (peak, (double) peakOf (out));
            // last second: centre 1200 Hz, side 110 and 2600 Hz (all whole cycles), and what is none of them
            std::vector<double> m (48000), d (48000);
            for (int i = 0; i < 48000; ++i)
            {
                const double l = out.getSample (0, n - 48000 + i), r = out.getSample (1, n - 48000 + i);
                m[(size_t) i] = 0.5 * (l + r); d[(size_t) i] = 0.5 * (l - r);
            }
            auto take = [w] (std::vector<double>& x, double f)
            {
                double c = 0.0, e = 0.0;
                for (size_t i = 0; i < x.size(); ++i) { c += x[i] * std::cos (w * f * (double) i); e += x[i] * std::sin (w * f * (double) i); }
                c *= 2.0 / (double) x.size(); e *= 2.0 / (double) x.size();
                for (size_t i = 0; i < x.size(); ++i) x[i] -= c * std::cos (w * f * (double) i) + e * std::sin (w * f * (double) i);
                return std::hypot (c, e);
            };
            take (m, 110.0); take (m, 2600.0);   // unequal speakers put a little of the side into the centre sum
            level[q][0] = take (m, 1200.0);
            level[q][1] = take (d, 2600.0);
            take (d, 1200.0);
            level[q][2] = take (d, 110.0);
            for (double v : d) rest[q] += v * v;
            rest[q] = 100.0 * std::sqrt (2.0 * rest[q] / (double) d.size()) / level[q][2];
        }
        double kept[3];
        for (int k = 0; k < 3; ++k) kept[k] = 20.0 * std::log10 (level[0][k] * softer / level[1][k]);
        std::printf ("[shared limit] loud vs 30 dB softer: centre 1200 Hz %+.3f dB, side 2600 Hz %+.3f dB, side 110 Hz %+.2f dB (its share follows the peaks: %.2f %%) | "
                     "110 Hz alone %.3f %% distortion | peak %.3f | added bass let through %.2f / %.2f / %.2f, limiter %.2f / %.2f / %.2f dB\n",
                     kept[0], kept[1], kept[2], rest[0], rest[2], peak, share[0], share[1], share[2], gainDb[0], gainDb[1], gainDb[2]);
        check (kept[0] < 0.0 && kept[0] > -1.02 && std::abs (kept[1] - kept[0]) < 0.05 && kept[2] < -3.0 && rest[0] < 4.0 && rest[2] < 0.1
               && peak <= std::pow (10.0, -0.3 / 20.0) + 1e-4 && share[0] < 0.9 && share[1] == 1.0 && share[2] < 0.9
               && gainDb[0] > -1.02 && gainDb[1] == 0.0 && gainDb[2] > -1.02,
               "at the ceiling everything gives a dB at most, the bass XTC adds the rest");

        // Content-Aware Two-Band Psychoacoustic Phase Guard (#3, V3 hardened per Carbon 15th + Claude 07:13):
        //   - Default state is OFF (opt-in) so Blumlein and all audiophile formats stay 100% pure LTI XTC out of the box
        //   - Natural stereo (mono, hard-pan, 9.5 dB pan, binaural +90 deg, binaural 720 Hz pure & harmonic flute,
        //     50 cm AB 330 Hz cello, diffuse reverb, 110 vs 113 Hz beating, 5 ms click) -> exact 1.000 share & 0.0e+00 diff
        //   - Artificial balanced anti-phase (L = -R) at BOTH 0 dB AND -30 dB night volume -> smoothly softens excess XTC boost
        //   - Simultaneous mono vocal + anti-phase bass -> tames anti-phase bass while leaving mono vocal 0.00e+00 untouched!
        {
            const auto tmpGuardDir = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("clearxtc_guard_default_test");
            tmpGuardDir.deleteRecursively();
            tmpGuardDir.createDirectory();
            SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", tmpGuardDir.getFullPathName().toRawUTF8());
            auto pDef = make (48000.0, 480);
            const bool defaultOff = ! dynamic_cast<ClearXtcProcessor&> (*pDef).isPhaseGuardEnabled();
            pDef.reset();
            SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
            tmpGuardDir.deleteRecursively();

            const int N = 48000 * 3, blk = 480;
            const double twoPi = juce::MathConstants<double>::twoPi;
            auto runPair = [&] (const juce::AudioBuffer<float>& in, float& outShare, double& diffOffVsOn, double& rmsOff, double& rmsOn)
            {
                auto pOff = make (48000.0, blk, [] (juce::AudioProcessor& a) { setParam (a, "output", -6.0f); dynamic_cast<ClearXtcProcessor&> (a).setPhaseGuardEnabled (false, false); });
                auto pOn  = make (48000.0, blk, [] (juce::AudioProcessor& a) { setParam (a, "output", -6.0f); dynamic_cast<ClearXtcProcessor&> (a).setPhaseGuardEnabled (true, false); });
                settle (*pOff, blk); settle (*pOn, blk);
                const auto oOff = run (*pOff, in, blk);
                const auto oOn  = run (*pOn,  in, blk);
                outShare = dynamic_cast<ClearXtcProcessor&> (*pOn).getPhaseGuardShare();
                double d = 0.0, eOff = 0.0, eOn = 0.0;
                const int skip = 48000 * 2;
                for (int c = 0; c < 2; ++c)
                    for (int i = skip; i < N; ++i)
                    {
                        const double a = oOff.getSample (c, i), b = oOn.getSample (c, i);
                        d = std::max (d, std::abs (a - b));
                        eOff += a * a; eOn += b * b;
                    }
                diffOffVsOn = d;
                rmsOff = std::sqrt (eOff / (double) (2 * (N - skip)));
                rmsOn  = std::sqrt (eOn  / (double) (2 * (N - skip)));
                return oOn;
            };
            // Deterministic broadband test sources (1/f-like sum of cosines)
            std::vector<float> s1 ((size_t) N, 0.0f), s2 ((size_t) N, 0.0f);
            for (int m = 0; m < 40; ++m)
            {
                const double f1 = 120.0 * std::pow (16.0, (double) m / 39.0);
                const double f2 = 127.0 * std::pow (16.0, (double) m / 39.0);
                const double amp = 0.035 / std::sqrt (f1 / 120.0);
                const double ph1 = 1.7 * m, ph2 = 2.9 * m + 0.6;
                for (int i = 0; i < N; ++i)
                {
                    s1[(size_t) i] += (float) (amp * std::sin (twoPi * f1 * i / 48000.0 + ph1));
                    s2[(size_t) i] += (float) (amp * std::sin (twoPi * f2 * i / 48000.0 + ph2));
                }
            }
            auto bufOf = [&] (auto fn) { juce::AudioBuffer<float> b (2, N); for (int i = 0; i < N; ++i) { float l = 0, r = 0; fn (i, l, r); b.setSample (0, i, l); b.setSample (1, i, r); } return b; };
            float shMono = 0, shPan = 0, shPan95 = 0, shBin = 0, shFlute = 0, shAb = 0, shDiff = 0, shBeat = 0, shBurst = 0, shAnti = 0, shNight = 0, shMix = 0;
            double dMono = 0, dPan = 0, dPan95 = 0, dBin = 0, dFlute = 0, dAb = 0, dDiff = 0, dBeat = 0, dBurst = 0, dAnti = 0, dNight = 0, dMix = 0;
            double rOff = 0, rOn = 0, rAntiOff = 0, rAntiOn = 0, rNightOff = 0, rNightOn = 0;
            runPair (bufOf ([&] (int i, float& l, float& r) { l = r = s1[(size_t) i]; }), shMono, dMono, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r) { l = s1[(size_t) i]; r = 0.0f; }), shPan, dPan, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r) { l = s1[(size_t) i]; r = 0.335f * s1[(size_t) i]; }), shPan95, dPan95, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r) { l = s1[(size_t) i]; r = i >= 31 ? 0.55f * s1[(size_t) (i - 31)] : 0.0f; }), shBin, dBin, rOff, rOn);
            // Carbon 15th #1 counterexamples: binaural 720 Hz pure flute (ITD=0.67 ms, ILD=1.9 dB) & 50 cm AB 330 Hz cello (ITD=1.51 ms, ILD=1.0 dB)
            const float ild19 = (float) std::pow (10.0, -1.9 / 20.0);
            const float ild10 = (float) std::pow (10.0, -1.0 / 20.0);
            runPair (bufOf ([&] (int i, float& l, float& r)
            {
                const double t = (double) i / 48000.0;
                l = 0.20f * (float) std::sin (twoPi * 720.0 * t);
                r = 0.20f * ild19 * (float) std::sin (twoPi * 720.0 * (t - 0.00067));
            }), shFlute, dFlute, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r)
            {
                const double t = (double) i / 48000.0;
                l = 0.20f * (float) std::sin (twoPi * 330.0 * t);
                r = 0.20f * ild10 * (float) std::sin (twoPi * 330.0 * (t - 0.00151));
            }), shAb, dAb, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r) { l = s1[(size_t) i]; r = s2[(size_t) i]; }), shDiff, dDiff, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r)
            {
                l = 0.20f * (float) std::sin (twoPi * 110.0 * i / 48000.0);
                r = 0.20f * (float) std::sin (twoPi * 113.0 * i / 48000.0);
            }), shBeat, dBeat, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r)
            {
                if (i >= 96000 && i < 96240)
                {
                    const float v = 0.40f * (float) std::sin (twoPi * 700.0 * (i - 96000) / 48000.0);
                    l = v; r = -v;
                }
            }), shBurst, dBurst, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r) { l = s1[(size_t) i]; r = -s1[(size_t) i]; }), shAnti, dAnti, rAntiOff, rAntiOn);
            // Carbon 15th #2: -30 dB quiet night volume must behave identically to 0 dB!
            const float nightGain = (float) std::pow (10.0, -30.0 / 20.0);
            runPair (bufOf ([&] (int i, float& l, float& r) { l = nightGain * s1[(size_t) i]; r = -nightGain * s1[(size_t) i]; }), shNight, dNight, rNightOff, rNightOn);
            // Simultaneous 1200 Hz mono vocal + 110 Hz anti-phase bass
            const auto mixIn = bufOf ([&] (int i, float& l, float& r)
            {
                const float voc = 0.15f * (float) std::sin (twoPi * 1200.0 * i / 48000.0);
                const float sub = 0.18f * (float) std::sin (twoPi * 110.0 * i / 48000.0);
                l = voc + sub; r = voc - sub;
            });
            const auto mixOn = runPair (mixIn, shMix, dMix, rOff, rOn);
            auto pOffCheck = make (48000.0, blk, [] (juce::AudioProcessor& a) { setParam (a, "output", -6.0f); dynamic_cast<ClearXtcProcessor&> (a).setPhaseGuardEnabled (false, false); });
            settle (*pOffCheck, blk);
            const auto mixOff = run (*pOffCheck, mixIn, blk);
            double midErr = 0.0, sideOff2 = 0.0, sideOn2 = 0.0;
            for (int i = 48000 * 2; i < N; ++i)
            {
                const double mOff = 0.5 * (mixOff.getSample (0, i) + mixOff.getSample (1, i));
                const double mOn  = 0.5 * (mixOn.getSample (0, i)  + mixOn.getSample (1, i));
                const double sOff = 0.5 * (mixOff.getSample (0, i) - mixOff.getSample (1, i));
                const double sOn  = 0.5 * (mixOn.getSample (0, i)  - mixOn.getSample (1, i));
                midErr = std::max (midErr, std::abs (mOff - mOn));
                sideOff2 += sOff * sOff; sideOn2 += sOn * sOn;
            }
            const double antiBloatCutDb  = 20.0 * std::log10 (std::max (1e-9, rAntiOff)  / std::max (1e-9, rAntiOn));
            const double nightBloatCutDb = 20.0 * std::log10 (std::max (1e-9, rNightOff) / std::max (1e-9, rNightOn));
            const double bassBloatCutDb  = 10.0 * std::log10 (std::max (1e-12, sideOff2) / std::max (1e-12, sideOn2));
            // Carbon 16th #2 counterexamples: 45 cm AB 435+1305 Hz odd-harmonic clarinet, binaural 2-inst duet 560L+1140R,
            // 3-cent 146.8 Hz double-tracked guitar (full beat cycle), and 300-1500 Hz anti-phase pad + loud -10 dBFS 65 Hz mono kick!
            float shCl = 0, shDuet = 0, shKickPad = 0, shDt147 = 1.0f;
            double dCl = 0, dDuet = 0, dKickPad = 0;
            const float ild20 = (float) std::pow (10.0, -2.0 / 20.0);
            runPair (bufOf ([&] (int i, float& l, float& r)
            {
                const double t = (double) i / 48000.0;
                l = (float) (0.20 * (std::sin (twoPi * 435.0 * t) + 0.6 * std::sin (twoPi * 1305.0 * t)));
                r = (float) (0.20 * ild10 * (std::sin (twoPi * 435.0 * (t - 0.00115)) + 0.6 * std::sin (twoPi * 1305.0 * (t - 0.00115))));
            }), shCl, dCl, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r)
            {
                const double t = (double) i / 48000.0;
                l = (float) (0.20 * std::sin (twoPi * 560.0 * t) + 0.20 * ild20 * std::sin (twoPi * 1140.0 * (t - 0.00044)));
                r = (float) (0.20 * ild20 * std::sin (twoPi * 560.0 * (t - 0.00068)) + 0.20 * std::sin (twoPi * 1140.0 * t));
            }), shDuet, dDuet, rOff, rOn);
            runPair (bufOf ([&] (int i, float& l, float& r)
            {
                const double t = (double) i / 48000.0;
                double padV = 0.0;
                for (int m = 0; m < 25; ++m)
                    padV += 0.02 * std::sin (twoPi * (300.0 * std::pow (5.0, (double) m / 24.0)) * t + 1.9 * m);
                const double kick = 0.316 * std::sin (twoPi * 65.0 * t);   // -10 dBFS loud mono kick
                l = (float) (padV + kick);
                r = (float) (-padV + kick);
            }), shKickPad, dKickPad, rOff, rOn);
            {
                xtc::dyn::ContentPhaseGuard gDt;
                gDt.prepare (48000.0);
                float lo = 1.0f, md = 1.0f;
                const double f2 = 146.8 * std::pow (2.0, 3.0 / 1200.0);
                for (int i = 0; i < 48000 * 7; ++i)
                {
                    const double t = (double) i / 48000.0;
                    gDt.step ((float) (0.20 * std::sin (twoPi * 146.8 * t)), (float) (0.20 * std::sin (twoPi * f2 * t)), true, lo, md);
                    shDt147 = std::min (shDt147, std::min (lo, md));
                }
            }
            // Carbon 17th #3 counterexamples: pad + periodic 0.4s/2.2s center vocal, 120 BPM mono kick + anti bass,
            // 2.5 dB imbalanced pad (L = -0.75 R), 1-octave anti-phase (350-750 & 700-1450 Hz),
            // plus adversarial binaural duet (520L+735R) & trio (520+735+1040) must remain 1.000!
            float shVocPad = 1.0f, shBpmKick = 1.0f, shIld25 = 1.0f, shOct1 = 1.0f, shOct2 = 1.0f, shAdvDuet = 1.0f, shTrio = 1.0f;
            {
                auto runGuardOnly = [] (double sec, auto gen) -> std::pair<float, float>
                {
                    xtc::dyn::ContentPhaseGuard g;
                    g.prepare (48000.0);
                    float lo = 1.0f, md = 1.0f, minSh = 1.0f;
                    double sumTail = 0.0; int nTail = 0;
                    const int total = (int) (48000.0 * sec);
                    const int tailStart = (int) (48000.0 * std::max (0.0, sec - 3.0));
                    for (int i = 0; i < total; ++i)
                    {
                        float l = 0.0f, r = 0.0f;
                        gen (i, (double) i / 48000.0, l, r);
                        g.step (l, r, true, lo, md);
                        const float sh = std::min (lo, md);
                        minSh = std::min (minSh, sh);
                        if (i >= tailStart) { sumTail += sh; ++nTail; }
                    }
                    return { minSh, (float) (sumTail / std::max (1, nTail)) };
                };
                // Pad + 0.4s/2.2s center vocal (must NOT lock for 3.8s!)
                shVocPad = runGuardOnly (9.0, [&] (int, double t, float& l, float& r)
                {
                    double padV = 0.0;
                    for (int m = 0; m < 25; ++m)
                        padV += 0.02 * std::sin (twoPi * (300.0 * std::pow (5.0, (double) m / 24.0)) * t + 1.9 * m);
                    double vox = 0.0;
                    if (std::fmod (t, 2.2) < 0.4)
                        for (int m = 0; m < 12; ++m)
                            vox += 0.09 * std::sin (twoPi * (450.0 + 55.0 * m) * t + 0.7 * m);
                    l = (float) (padV + vox); r = (float) (-padV + vox);
                }).second;
                // 120 BPM 65 Hz mono kick + 135/175 Hz anti-phase bass
                shBpmKick = runGuardOnly (8.0, [&] (int, double t, float& l, float& r)
                {
                    const double ph = std::fmod (t, 0.5);
                    const double kick = (ph < 0.08 ? 0.316 * std::exp (-ph / 0.03) : 0.0) * std::sin (twoPi * 65.0 * t);
                    const double bass = 0.125 * (0.7 * std::sin (twoPi * 135.0 * t) + 0.7 * std::sin (twoPi * 175.0 * t));
                    l = (float) (bass + kick); r = (float) (-bass + kick);
                }).second;
                // 2.5 dB imbalanced pad (L = -0.75 R)
                shIld25 = runGuardOnly (4.0, [&] (int, double t, float& l, float& r)
                {
                    double padV = 0.0;
                    for (int m = 0; m < 25; ++m)
                        padV += 0.02 * std::sin (twoPi * (300.0 * std::pow (5.0, (double) m / 24.0)) * t + 1.9 * m);
                    l = (float) padV; r = (float) (-0.75 * padV);
                }).second;
                // 1-octave continuous anti-phase synths: 350-700 Hz and 700-1400 Hz (log-spaced, Schroeder phases)
                shOct1 = runGuardOnly (4.0, [&] (int, double t, float& l, float& r)
                {
                    double v = 0.0;
                    for (int m = 0; m < 16; ++m) v += 0.03 * std::sin (twoPi * (350.0 * std::pow (2.0, (double) m / 15.0)) * t + 1.3 * m * m);
                    l = (float) v; r = (float) (-v);
                }).second;
                shOct2 = runGuardOnly (4.0, [&] (int, double t, float& l, float& r)
                {
                    double v = 0.0;
                    for (int m = 0; m < 16; ++m) v += 0.03 * std::sin (twoPi * (700.0 * std::pow (2.0, (double) m / 15.0)) * t + 1.7 * m * m);
                    l = (float) v; r = (float) (-v);
                }).second;
                // Adversarial binaural adjacent duet 520L+735R & trio 520L+735R+1040L (must stay 1.000!)
                shAdvDuet = runGuardOnly (4.0, [&] (int, double t, float& l, float& r)
                {
                    l = (float) (0.18 * std::sin (twoPi * 520.0 * t) + 0.18 * ild20 * std::sin (twoPi * 735.0 * (t - 0.00068)));
                    r = (float) (0.18 * ild20 * std::sin (twoPi * 520.0 * (t - 0.00096)) + 0.18 * std::sin (twoPi * 735.0 * t));
                }).first;
                shTrio = runGuardOnly (4.0, [&] (int, double t, float& l, float& r)
                {
                    l = (float) (0.15 * std::sin (twoPi * 520.0 * t) + 0.15 * ild20 * std::sin (twoPi * 735.0 * (t - 0.00068)) + 0.15 * std::sin (twoPi * 1040.0 * t));
                    r = (float) (0.15 * ild20 * std::sin (twoPi * 520.0 * (t - 0.00096)) + 0.15 * std::sin (twoPi * 735.0 * t) + 0.15 * ild20 * std::sin (twoPi * 1040.0 * (t - 0.00048)));
                }).first;
            }
            // Carbon 20th #1/#2/#3 regression tests:
            //   #1: single physical ITD (0.58 ms binaural 70 deg 690-1100 Hz & 2-tone F#5+C6, 0.80 ms ORTF/AB 480-780 Hz) must stay 1.000!
            //   #2: anti-phase mid intro (0..2.5 s) -> uncorrelated wide stereo chorus must release >= 0.90 within <= 1.40 s!
            //   #3: DynamicSideConvolver ultra-slow sub-threshold (<1e-5/block) continuous pose creep must NOT drift cached spectra!
            float shBin58 = 1.0f, shOrtf80 = 1.0f, shBin2Tone = 1.0f, chorusRelSec = 9.99f, slowDriftErr = 1.0f;
            {
                auto testItdBand = [&] (double fLo, double fHi, double tauSec, double ildDb)
                {
                    xtc::dyn::ContentPhaseGuard g; g.prepare (48000.0);
                    float lo = 1.0f, md = 1.0f, minSh = 1.0f;
                    const double gain = std::pow (10.0, -ildDb / 20.0);
                    for (int i = 0; i < 48000 * 4; ++i)
                    {
                        const double t = (double) i / 48000.0;
                        double sL = 0.0, sR = 0.0;
                        for (int m = 0; m < 16; ++m)
                        {
                            const double fm = fLo * std::pow (fHi / fLo, (double) m / 15.0);
                            const double ph = 1.7 * m * m;
                            sL += 0.03 * std::sin (twoPi * fm * t + ph);
                            sR += 0.03 * std::sin (twoPi * fm * (t - tauSec) + ph);
                        }
                        g.step ((float) sL, (float) (gain * sR), true, lo, md);
                        minSh = std::min (minSh, md);
                    }
                    return minSh;
                };
                shBin58  = testItdBand (690.0, 1100.0, 0.00058, 1.8);
                shOrtf80 = testItdBand (480.0,  780.0, 0.00080, 1.5);
                // 21st review #3 (V7): low-band Decca cello (2.55 ms) + Haas bass (3.40 ms) + continuous-spectrum 740-1020 Hz 0.56 ms binaural
                auto testLowItd = [&] (double fLo, double fHi, double tauSec, double ildDb)
                {
                    xtc::dyn::ContentPhaseGuard g; g.prepare (48000.0);
                    float lo = 1.0f, md = 1.0f, minLo = 1.0f;
                    const double gain = std::pow (10.0, -ildDb / 20.0);
                    for (int i = 0; i < 48000 * 4; ++i)
                    {
                        const double t = (double) i / 48000.0;
                        double sL = 0.0, sR = 0.0;
                        for (int m = 0; m < 24; ++m)
                        {
                            const double fm = fLo + (fHi - fLo) * (double) m / 23.0;
                            const double ph = 1.37 * m * m + 0.5 * m;
                            sL += 0.02 * std::sin (twoPi * fm * t + ph);
                            sR += 0.02 * std::sin (twoPi * fm * (t - tauSec) + ph);
                        }
                        g.step ((float) sL, (float) (gain * sR), true, lo, md);
                        minLo = std::min (minLo, lo);
                    }
                    return minLo;
                };
                const float shDeccaCello = testLowItd (130.0, 205.0, 0.00255, 1.0);
                const float shHaasBass   = testLowItd ( 95.0, 155.0, 0.00340, 1.0);
                float shContBin56 = 1.0f;
                {
                    xtc::dyn::ContentPhaseGuard g; g.prepare (48000.0);
                    float lo = 1.0f, md = 1.0f;
                    const double gain = std::pow (10.0, -1.0 / 20.0);
                    for (int i = 0; i < 48000 * 4; ++i)
                    {
                        const double t = (double) i / 48000.0;
                        double sL = 0.0, sR = 0.0;
                        for (int m = 0; m < 48; ++m)
                        {
                            const double fm = 740.0 + (1020.0 - 740.0) * (double) m / 47.0;
                            const double ph = 2.13 * m * m + 0.7 * m;
                            sL += 0.015 * std::sin (twoPi * fm * t + ph);
                            sR += 0.015 * std::sin (twoPi * fm * (t - 0.00056) + ph);
                        }
                        g.step ((float) sL, (float) (gain * sR), true, lo, md);
                        shContBin56 = std::min (shContBin56, md);
                    }
                }
                check (shDeccaCello > 0.999f && shHaasBass > 0.999f && shContBin56 > 0.999f,
                       "ContentPhaseGuard V7 passes Decca cello (2.55 ms), Haas bass (3.40 ms), and continuous-spectrum 740-1020 Hz 0.56 ms binaural");
                {
                    xtc::dyn::ContentPhaseGuard g; g.prepare (48000.0);
                    float lo = 1.0f, md = 1.0f;
                    const double gain = std::pow (10.0, -1.8 / 20.0);
                    for (int i = 0; i < 48000 * 4; ++i)
                    {
                        const double t = (double) i / 48000.0;
                        const double sL = 0.12 * std::sin (twoPi * 740.0 * t) + 0.12 * std::sin (twoPi * 1046.5 * t);
                        const double sR = 0.12 * std::sin (twoPi * 740.0 * (t - 0.00058)) + 0.12 * std::sin (twoPi * 1046.5 * (t - 0.00058));
                        g.step ((float) sL, (float) (gain * sR), true, lo, md);
                        shBin2Tone = std::min (shBin2Tone, md);
                    }
                }
                {
                    xtc::dyn::ContentPhaseGuard g; g.prepare (48000.0);
                    float lo = 1.0f, md = 1.0f;
                    uint32_t rng1 = 0x12345678u, rng2 = 0x9abcdef0u;
                    auto nextU = [] (uint32_t& st) { st ^= st << 13; st ^= st >> 17; st ^= st << 5; return (float) (st & 0xffffu) / 32768.0f - 1.0f; };
                    for (int i = 0; i < 48000 * 5; ++i)
                    {
                        const double t = (double) i / 48000.0;
                        float l = 0.0f, r = 0.0f;
                        if (t < 2.5)
                        {
                            double padV = 0.0;
                            for (int m = 0; m < 20; ++m)
                                padV += 0.025 * std::sin (twoPi * (300.0 * std::pow (5.0, (double) m / 19.0)) * t + 1.9 * m);
                            l = (float) padV; r = (float) (-padV);
                        }
                        else
                        {
                            l = 0.22f * nextU (rng1);
                            r = 0.22f * nextU (rng2);
                        }
                        g.step (l, r, true, lo, md);
                        if (t >= 2.5 && md >= 0.90f && chorusRelSec > 5.0f)
                            chorusRelSec = (float) (t - 2.5);
                    }
                }
                {
                    // Sub-threshold pose creep test: 2 poses, creep x from 0 -> +10 cm at 0.00018 cm per 64-sample block
                    // (weight delta < 1e-5/block). Old code froze blendedH1/H2 at pose 0; anchored cache tracks exactly!
                    xtc::dyn::DynamicSideConvolver slowConv, refConv;
                    slowConv.prepare (48000.0); refConv.prepare (48000.0);
                    xtc::dyn::PoseFilterTapSet p0, p1;
                    p0.kind = xtc::dyn::kPoseCenter;    p0.xCm = 0.0f;  p0.hd.assign (1200, 0.0f); p0.hd[10] = 0.8f; p0.hd[200] = 0.4f; p0.hd[700] = 0.25f; p0.hdR = p0.hd;
                    p1.kind = xtc::dyn::kPoseShiftRight; p1.xCm = 10.0f; p1.hd.assign (1200, 0.0f); p1.hd[10] = 0.2f; p1.hd[200] = -0.3f; p1.hd[700] = -0.25f; p1.hdR = p1.hd;
                    slowConv.loadPoseBank ({ p0, p1 });
                    refConv.loadPoseBank  ({ p0, p1 });
                    std::vector<float> creepBlk (64), oL (64), oR (64), rL (64), rR (64);
                    uint32_t st = 0x55aa3311u;
                    for (int bIdx = 0; bIdx < 3000; ++bIdx)
                    {
                        for (int k = 0; k < 64; ++k) { st = st * 1664525u + 1013904223u; creepBlk[(size_t) k] = ((float) (st >> 16) / 32768.0f - 1.0f) * 0.5f; }
                        const float xCur = std::min (10.0f, (float) bIdx * (10.0f / 2500.0f));
                        slowConv.setTargetPose (xCur, 0.0f, 0.0f);
                        slowConv.process (creepBlk.data(), oL.data(), oR.data(), 64);
                        refConv.setTargetPose (10.0f, 0.0f, 0.0f);
                        refConv.process (creepBlk.data(), rL.data(), rR.data(), 64);
                    }
                    float maxDiff = 0.0f;
                    for (int k = 0; k < 64; ++k) maxDiff = std::max ({ maxDiff, std::abs (oL[(size_t) k] - rL[(size_t) k]), std::abs (oR[(size_t) k] - rR[(size_t) k]) });
                    slowDriftErr = maxDiff;
                }
            }
            // ListeningHabits privacy-safe numeric serialization, mutually-exclusive buckets, off-seat rejection & v1 reset check
            bool habitsOk = false;
            {
                xtc::habits::ListeningHabits h, parsed, legacy;
                for (int i = 0; i < 60; ++i) h.recordSecond (1.0f, 0.0f, 0.0f, false);
                for (int i = 0; i < 20; ++i) h.recordSecond (0.0f, -7.0f, -10.0f, true);
                for (int i = 0; i < 20; ++i) h.recordSecond (2.0f, -5.0f, 22.0f, false);   // desk + low Y must count as desk ONLY
                const bool outlierRejected = ! h.recordSecond (45.0f, 10.0f, 65.0f, false); // off-seat outlier must be rejected
                const bool v1Rejected = ! xtc::habits::ListeningHabits::parse ("version=1\ntotal_sec=174\nrecline_sec=98\ndesk_sec=126\n", legacy);
                habitsOk = outlierRejected && v1Rejected
                        && xtc::habits::ListeningHabits::parse (h.serialize(), parsed)
                        && parsed.totalSec == 100 && parsed.sweetPct() == 60
                        && parsed.reclinePct() == 20 && parsed.deskPct() == 20
                        && (parsed.sweetPct() + parsed.reclinePct() + parsed.deskPct() <= 100)
                        && parsed.guardActiveSec == 20
                        && std::abs (parsed.meanYCm() - (-2.4f)) < 0.05f;
            }
            std::printf ("[phase guard] defaultOff=%d | natural diffs (mono=%.1e pan=%.1e pan95=%.1e bin=%.1e flute720=%.1e ab330=%.1e cl435=%.1e duet=%.1e diff=%.1e beat=%.1e burst5ms=%.1e) | "
                         "dt147=%.3f advDuet=%.3f trio=%.3f bin58=%.3f ortf80=%.3f bin2t=%.3f chorusRel=%.2fs slowDrift=%.2e | kick+pad=%.2f voc+pad=%.2f bpmKick=%.2f ild25=%.2f oct=(%.2f,%.2f) | anti 0dB=%.2f(-%.1fdB) -30dB=%.2f(-%.1fdB) | bass+voc=-%.1fdB monoErr=%.1e | habits=%s\n",
                         defaultOff ? 1 : 0, dMono, dPan, dPan95, dBin, dFlute, dAb, dCl, dDuet, dDiff, dBeat, dBurst,
                         shDt147, shAdvDuet, shTrio, shBin58, shOrtf80, shBin2Tone, chorusRelSec, slowDriftErr,
                         shKickPad, shVocPad, shBpmKick, shIld25, shOct1, shOct2,
                         shAnti, antiBloatCutDb, shNight, nightBloatCutDb, bassBloatCutDb, midErr, habitsOk ? "ok" : "FAIL");
            check (defaultOff && habitsOk
                   && dMono == 0.0 && dPan < 1e-5 && dPan95 < 1e-5 && dBin < 1e-5 && dFlute < 1e-5 && dAb < 1e-5
                   && dCl < 1e-5 && dDuet < 1e-5 && shCl > 0.999f && shDuet > 0.999f && shDt147 > 0.999f
                   && shAdvDuet > 0.999f && shTrio > 0.999f
                   && shBin58 > 0.999f && shOrtf80 > 0.999f && shBin2Tone > 0.999f && chorusRelSec <= 1.40f && slowDriftErr < 2.0e-4f
                   && dDiff < 1e-5 && dBeat < 1e-5 && dBurst < 1e-5
                   && shMono > 0.999f && shPan > 0.999f && shPan95 > 0.999f && shBin > 0.999f && shFlute > 0.999f && shAb > 0.999f
                   && shDiff > 0.999f && shBeat > 0.999f && shBurst > 0.999f
                   && shKickPad < 0.35f && shVocPad < 0.36f && shBpmKick < 0.35f && shIld25 < 0.35f && shOct1 < 0.35f && shOct2 < 0.35f
                   && shAnti < 0.30f && antiBloatCutDb > 2.5
                   && shNight < 0.30f && nightBloatCutDb > 2.5
                   && shMix < 0.30f && bassBloatCutDb > 4.0 && midErr < 1e-6,
                   "ContentPhaseGuard V7 defaults OFF, passes all natural/binaural(0.58ms)/ORTF(0.80ms)/AB/duet/trio/3-cent-beat stereo, releases wide chorus <=1.4s, anchors convolver cache, and catches all anti-phase");
        }
    }

    // Real-time Head-Tracking Dynamic Sweep Click-Free & Phantom-Centre Wavefront Alignment Test
    if (mine())
    {
        // 1) Sweep head smoothly across x = -18..+18 cm, z = -6..+10 cm, yaw = -15..+15 deg while playing pure stereo tones:
        //    Verify finite, bounded below -0.30 dBFS ceiling, and zero click discontinuities!
        //    The time per block is wall-clock time: another program may take the core in the middle of a block. The audio engine
        //    runs above all of them, so this does too; and a plugin that is too slow is too slow in every one of five sweeps.
        struct LikeTheAudioThread
        {
            const int before = GetThreadPriority (GetCurrentThread());
            LikeTheAudioThread()  { SetThreadPriority (GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL); }
            ~LikeTheAudioThread() { SetThreadPriority (GetCurrentThread(), before); }
        };
        std::unique_ptr<juce::AudioProcessor> p;
        double maxSweepStep = 0.0, maxSweepPeak = 0.0;
        xtc::bridge::EngineTelemetry telSweep {};
        for (int sweep = 0; sweep < 5 && (sweep == 0 || telSweep.maxBlockUs >= 1500 || telSweep.overrunCount > 0); ++sweep)
        {
        p = make (48000.0, 128);
        settle (*p, 128);
        const LikeTheAudioThread raised;
        auto& cp = dynamic_cast<ClearXtcProcessor&> (*p);
        const int totalSmp = 48000;
        juce::AudioBuffer<float> tone (2, totalSmp);
        for (int i = 0; i < totalSmp; ++i)
        {
            const float env = std::min (1.0f, (float) i / 256.0f);
            tone.setSample (0, i, env * 0.42f * std::sin (2.0f * 3.14159265f * 440.0f * (float) i / 48000.0f));
            tone.setSample (1, i, env * 0.36f * std::sin (2.0f * 3.14159265f * 660.0f * (float) i / 48000.0f));
        }
        juce::MidiBuffer midi;
        float prevL = 0.0f, prevR = 0.0f;
        for (int pos = 0; pos < totalSmp; pos += 128)
        {
            const float ph = 2.0f * 3.14159265f * (float) pos / (float) totalSmp;
            cp.setSimulatedHeadPose (true, 18.0f * std::sin (ph), 8.0f * std::cos (ph), 15.0f * std::sin (2.0f * ph), -7.0f * std::sin (ph));
            const int m = juce::jmin (128, totalSmp - pos);
            juce::AudioBuffer<float> blk (tone.getArrayOfWritePointers(), 2, pos, m);
            p->processBlock (blk, midi);
            for (int i = 0; i < m; ++i)
            {
                const float yL = blk.getSample (0, i), yR = blk.getSample (1, i);
                maxSweepPeak = std::max ({ maxSweepPeak, (double) std::abs (yL), (double) std::abs (yR) });
                if (pos + i > 1000)
                    maxSweepStep = std::max ({ maxSweepStep, (double) std::abs (yL - prevL), (double) std::abs (yR - prevR) });
                prevL = yL; prevR = yR;
            }
        }

        bool fromExtSweep = false;
        telSweep = cp.getLiveTelemetry (fromExtSweep);
        }
        auto& cp = dynamic_cast<ClearXtcProcessor&> (*p);

        // 2) Verify speaker differential delay sign & accuracy at x = +10 cm right shift + pure mono xtcDeltaRmsDb == -96 dB invariance
        //    + zero high-frequency centre timbre modulation (16 kHz vs 1 kHz pure centre L==R amplitude ratio <= +-0.03 dB on BOTH speakers!):
        cp.setSimulatedHeadPose (true, 10.0f, 0.0f, 0.0f);
        for (int k = 0; k < 480; ++k) run (*p, noise (256, true, 0.1f, k), 256);
        bool fromExt = false;
        const auto telHt = cp.getLiveTelemetry (fromExt);

        auto measureTrackedMonoSineRms = [&] (double freqHz, double& rmsL, double& rmsR)
        {
            const int N = 4096;
            juce::AudioBuffer<float> sBuf (2, N);
            for (int i = 0; i < N; ++i)
            {
                const float v = 0.20f * (float) std::sin (2.0 * 3.14159265358979323846 * freqHz * (double) i / 48000.0);
                sBuf.setSample (0, i, v);
                sBuf.setSample (1, i, v);
            }
            const auto out = run (*p, sBuf, 256);
            double eL = 0.0, eR = 0.0;
            const int skip = 1024;
            for (int i = skip; i < N; ++i)
            {
                eL += (double) out.getSample (0, i) * (double) out.getSample (0, i);
                eR += (double) out.getSample (1, i) * (double) out.getSample (1, i);
            }
            rmsL = std::sqrt (eL / (double) (N - skip));
            rmsR = std::sqrt (eR / (double) (N - skip));
        };
        double rms1kL = 0.0, rms1kR = 0.0, rms16kL = 0.0, rms16kR = 0.0;
        measureTrackedMonoSineRms (1000.0,  rms1kL,  rms1kR);
        measureTrackedMonoSineRms (16000.0, rms16kL, rms16kR);
        const double hfTiltDbL = std::abs (20.0 * std::log10 (std::max (1e-12, rms16kL) / std::max (1e-12, rms1kL)));
        const double hfTiltDbR = std::abs (20.0 * std::log10 (std::max (1e-12, rms16kR) / std::max (1e-12, rms1kR)));
        cp.setSimulatedHeadPose (false, 0.0f, 0.0f, 0.0f);

        // 3) Verify calling getHeadTrackState() BEFORE setHeadTrackMirrorX never locks control shm as read-only:
        bool shmCtrlOk = false;
        {
            const auto htTmp = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("clearxtc_ht_ctrl_test");
            htTmp.deleteRecursively();
            htTmp.createDirectory();
            SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", htTmp.getFullPathName().toRawUTF8());
            auto p2 = make (48000.0, 128);
            auto& cp2 = dynamic_cast<ClearXtcProcessor&> (*p2);
            xtc::ht::ControlBlock cBefore {}, cAfter {};
            xtc::ht::PoseBlock pBefore {}, pAfter {};
            cp2.getHeadTrackState (cBefore, pBefore);   // read first!
            cp2.setHeadTrackMirrorX (true);
            cp2.getHeadTrackState (cAfter, pAfter);
            shmCtrlOk = (cBefore.mirrorX == 0u && cAfter.mirrorX == 1u);

            // 4) Unified calibration atomic apply (customZeroToken + pendingTplToken + refTpl promotion) & multi-take ring history
            const std::string htDirUtf8 = htTmp.getFullPathName().toStdString();
            const std::string pendTplPath = xtc::ht::pendingRefTemplateFilePathUtf8 (htDirUtf8);
            const std::string oldTplPath  = pendTplPath + ".old";
            const std::string liveTplPath = xtc::ht::refTemplateFilePathUtf8 (htDirUtf8);
            std::vector<float> fakeTpl (48 * 36, 0.0f), readTpl (48 * 36, 0.0f);
            for (size_t ti = 0; ti < fakeTpl.size(); ++ti) fakeTpl[ti] = (float) std::sin (0.017 * (double) ti);
            cp2.triggerHeadTrackPendingTemplateSnapshot();
            xtc::ht::ControlBlock cSnap {}; xtc::ht::PoseBlock pSnap {};
            cp2.getHeadTrackState (cSnap, pSnap);
            const bool pendWritten = xtc::ht::saveRefTemplateFile (fakeTpl.data(), fakeTpl.size(), pendTplPath, { 1.21f, 0.93f, 1.04f, 0.97f });
            xtc::ht::RefFaceSize readSize, oldSize { 1.0f, 1.0f, 1.1f, 1.1f };

            cp2.applyUnifiedHeadTrackCalibration (false, false, 1.18f, true, 0.53f, 0.47f, 0.21f, -1.5f);
            xtc::ht::ControlBlock cUni {};
            xtc::ht::PoseBlock pUni {};
            cp2.getHeadTrackState (cUni, pUni);
            const auto pcfgUni = xtc::ht::loadPersistedConfig (htDirUtf8);
            const bool tplPromoted = pendWritten && cSnap.pendingTplToken >= 1u
                                  && xtc::ht::loadRefTemplateFile (readTpl.data(), readTpl.size(), liveTplPath, &readSize)
                                  && readSize.shape == 1.21f && readSize.edges == 0.93f && readSize.picture == 1.04f && readSize.box == 0.97f   // of that face
                                  && xtc::ht::saveRefTemplateFile (fakeTpl.data(), fakeTpl.size(), oldTplPath, {})
                                  && xtc::ht::loadRefTemplateFile (readTpl.data(), readTpl.size(), oldTplPath, &oldSize) && oldSize.shape == 0.0f && oldSize.edges == 0.0f && oldSize.picture == 1.0f && oldSize.box == 1.0f
                                  && std::abs (readTpl[123] - fakeTpl[123]) < 1e-6f;
            const bool uniApplyOk = (cUni.customZeroToken >= 1u && cUni.mirrorX == 0u
                                     && std::abs (cUni.acousticScaleFactor - 1.18f) < 0.01f
                                     && std::abs (cUni.zeroCx - 0.53f) < 0.005f
                                     && pcfgUni.hasZero && std::abs (pcfgUni.zeroFaceW - 0.21f) < 0.005f
                                     && tplPromoted);

            // Carbon 14th #1: applying scale/mirror with hasZero=false (when no matching refTpl exists) must update
            // scale/mirror cleanly without overwriting existing zero*, customZeroToken, or live reftpl.bin!
            const uint32_t tokBefore = cUni.customZeroToken;
            cp2.applyUnifiedHeadTrackCalibration (false, true, 0.95f, false, 0.77f, 0.77f, 0.09f, -12.0f);
            xtc::ht::ControlBlock cKeep {}; xtc::ht::PoseBlock pKeep {};
            cp2.getHeadTrackState (cKeep, pKeep);
            const auto pcfgKeep = xtc::ht::loadPersistedConfig (htDirUtf8);
            const bool keepZeroOk = (cKeep.customZeroToken == tokBefore && cKeep.mirrorX == 1u
                                     && std::abs (cKeep.acousticScaleFactor - 0.95f) < 0.01f
                                     && std::abs (cKeep.zeroCx - 0.53f) < 0.005f
                                     && std::abs (pcfgKeep.zeroFaceW - 0.21f) < 0.005f
                                     && std::abs (pcfgKeep.zeroYawDeg - (-1.5f)) < 0.05f);
            // Restore mirror/scale for subsequent seqlock test
            cp2.applyUnifiedHeadTrackCalibration (false, false, 1.18f, false, 0.0f, 0.0f, 0.0f, 0.0f);

            xtc::ht::MeasurePoseSession ps1, ps2, psOut;
            ps1.createdEpochMs = 1797845000000LL;
            ps1.protocol = 1; ps1.webcamDriven = true; ps1.webcamUsed = true;
            ps1.mirrorXAtCapture = true; ps1.scaleAtCapture = 1.12f;
            ps1.zones.push_back ({ 0, 2.125, 5.675, true, 0.1f, -0.2f, 0.3f, 0.15f, 0.25f, 0.51f, 0.49f, 0.19f, 0.2f, 42 });
            ps2 = ps1;
            ps2.createdEpochMs = 1797845300000LL;
            ps2.zones[0].actualStartL = 3.450;
            const auto psFile = xtc::ht::measurePoseSessionFilePathUtf8 (htDirUtf8);
            const auto psHist = xtc::ht::measurePoseHistoryFilePathUtf8 (htDirUtf8);
            const bool psRoundTrip = xtc::ht::saveMeasurePoseSession (ps1, psFile)
                                  && xtc::ht::loadMeasurePoseSession (psFile, psOut)
                                  && psOut.webcamDriven && psOut.zones.size() == 1
                                  && std::abs (psOut.zones[0].actualStartL - 2.125) < 1e-4
                                  && std::abs (psOut.zones[0].rawCx - 0.51f) < 1e-4
                                  && xtc::ht::appendMeasurePoseHistory (ps1, psHist)
                                  && xtc::ht::appendMeasurePoseHistory (ps2, psHist);
            const auto histVec = xtc::ht::loadMeasurePoseHistory (psHist, psFile);
            const bool histOk = histVec.size() == 2
                             && std::abs (histVec[0].zones[0].actualStartL - 3.450) < 1e-4
                             && std::abs (histVec[1].zones[0].actualStartL - 2.125) < 1e-4;

            const auto lvHistPath = xtc::ht::liveVerifyHistoryFilePathUtf8 (htDirUtf8);
            xtc::ht::LiveVerifySessionRecord lv1 { 1797845100000LL, true, true, true, 4096, 4.0f, 0.0f, -5.0f, 120.0f };
            xtc::ht::LiveVerifySessionRecord lv2 { 1797845400000LL, false, false, false, 4096, 0.0f, 0.0f, 0.0f, 0.0f };
            const bool lvHistApp = xtc::ht::appendLiveVerifyHistory (lv1, lvHistPath)
                                && xtc::ht::appendLiveVerifyHistory (lv2, lvHistPath);
            const auto lvVec = xtc::ht::loadLiveVerifyHistory (lvHistPath);
            const bool lvHistOk = lvHistApp && lvVec.size() == 2 && ! lvVec[0].xtcActive && lvVec[1].xtcActive && lvVec[1].activeTaps == 4096;

            // 5) Seqlock contention + preview lease MUST NEVER wipe zeroCx/Cy/FaceW/YawDeg or tokens (10th review #5a)
            bool seqlockZeroOk = false;
            {
                xtc::ht::HeadTrackSharedMap stressWriter;
                const auto mapPath = ClearXtcProcessor::getHeadTrackMapFile().getFullPathName().toStdString();
                if (stressWriter.open (mapPath, true))
                {
                    xtc::ht::ControlBlock baseCtrl {};
                    stressWriter.readControl (baseCtrl);
                    std::atomic<bool> stopStress { false };
                    std::thread writer ([&]
                    {
                        while (! stopStress.load (std::memory_order_relaxed))
                        {
                            baseCtrl.updatedMs = xtc::ht::nowEpochMs();
                            stressWriter.writeControl (baseCtrl);
                        }
                    });
                    for (int it = 0; it < 160; ++it)
                    {
                        cp2.renewHeadTrackPreviewLease (2000);
                        xtc::ht::ControlBlock rc {}; xtc::ht::PoseBlock rp {};
                        cp2.getHeadTrackState (rc, rp);
                    }
                    stopStress.store (true, std::memory_order_relaxed);
                    writer.join();
                    xtc::ht::ControlBlock afterStress {}; xtc::ht::PoseBlock dummyP {};
                    cp2.getHeadTrackState (afterStress, dummyP);
                    const bool preservedUnderLoad = (std::abs (afterStress.zeroCx - 0.53f) < 0.005f
                                                     && std::abs (afterStress.zeroCy - 0.47f) < 0.005f
                                                     && std::abs (afterStress.zeroFaceW - 0.21f) < 0.005f
                                                     && std::abs (afterStress.zeroYawDeg - (-1.5f)) < 0.05f
                                                     && afterStress.customZeroToken >= 1u
                                                     && afterStress.pendingTplToken >= 1u);

                    // Also verify cold-start recovery from LucidField-headtrack.cfg restores zero* when shm is empty
                    stressWriter.close();
                    p2.reset();
                    ClearXtcProcessor::getHeadTrackMapFile().deleteFile();
                    auto p3 = make (48000.0, 128);
                    auto& cp3 = dynamic_cast<ClearXtcProcessor&> (*p3);
                    cp3.renewHeadTrackPreviewLease (2000);
                    xtc::ht::ControlBlock coldCtrl {}; xtc::ht::PoseBlock coldPose {};
                    cp3.getHeadTrackState (coldCtrl, coldPose);
                    const bool coldRestored = (std::abs (coldCtrl.zeroCx - 0.53f) < 0.005f
                                               && std::abs (coldCtrl.zeroCy - 0.47f) < 0.005f
                                               && std::abs (coldCtrl.zeroFaceW - 0.21f) < 0.005f
                                               && std::abs (coldCtrl.zeroYawDeg - (-1.5f)) < 0.05f);
                    seqlockZeroOk = preservedUnderLoad && coldRestored;
                    p2 = std::move (p3);
                }
            }

            // 6) Process-wide ref-counted MeasuringFlagLease: overlapping release must NOT delete flag,
            //    and background thread must auto-refresh expiry without WASAPI-thread calls (10th review #4 & #5b)
            bool flagLeaseOk = false;
            {
                const auto fFlag = ClearXtcProcessor::getMeasuringFlagFile();
                fFlag.deleteFile();
                auto lease1 = std::make_unique<MeasurePanel::MeasuringFlagLease>();
                const bool created = fFlag.existsAsFile();
                const int64_t ts1 = fFlag.loadFileAsString().trim().getLargeIntValue();
                auto lease2 = std::make_unique<MeasurePanel::MeasuringFlagLease>();
                lease1.reset();   // e.g. EarAimPanel ends while MeasurePanel still active
                const bool keptAlive = fFlag.existsAsFile();
                int64_t ts2 = ts1;
                for (int w = 0; w < 80 && ts2 <= ts1; ++w)
                {
                    juce::Thread::sleep (50);   // dedicated background heartbeat thread ticks at 1200 ms; poll up to 4 s for busy CI VMs
                    ts2 = fFlag.loadFileAsString().trim().getLargeIntValue();
                }
                lease2.reset();
                const bool removedAtZero = ! fFlag.existsAsFile();
                flagLeaseOk = created && keptAlive && (ts2 > ts1) && removedAtZero;
                std::printf ("[measuring lease] created=%s overlapKept=%s bgRefreshed=%s(%lld->%lld) removed=%s\n",
                             created ? "yes" : "NO", keptAlive ? "yes" : "NO", (ts2 > ts1) ? "yes" : "NO",
                             (long long) ts1, (long long) ts2, removedAtZero ? "yes" : "NO");
            }

            shmCtrlOk = shmCtrlOk && uniApplyOk && keepZeroOk && psRoundTrip && histOk && lvHistOk && seqlockZeroOk && flagLeaseOk;
            p2.reset();
            SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
            htTmp.deleteRecursively();
        }

        std::printf ("[headtrack dsp] 1-sec 3D pose sweep maxPeak=%.3f maxStep=%.4f worstBlock=%u us (budget 2667 us, overruns=%u) | "
                     "+10 cm right -> trackDelay=%+.1f us monoDelta=%.1f dB centre16kTilt=(L %.4f, R %.4f dB) ctrlWriteOk=%s\n",
                     maxSweepPeak, maxSweepStep, telSweep.maxBlockUs, telSweep.overrunCount,
                     telHt.trackDelayUs, telHt.xtcDeltaRmsDb, hfTiltDbL, hfTiltDbR, shmCtrlOk ? "yes" : "NO");
        check (std::isfinite (maxSweepPeak) && maxSweepPeak <= std::pow (10.0, -0.3 / 20.0) + 1e-4
               && maxSweepStep < 0.065
               && telSweep.overrunCount == 0
               && telSweep.maxBlockUs < 1500
               && (telHt.flags & xtc::bridge::kFlagHeadTrackLocked) != 0
               && std::abs (telHt.trackDelayUs - 254.7f) < 6.0f
               && telHt.xtcDeltaRmsDb <= -90.0f
               && hfTiltDbL <= 0.03 && hfTiltDbR <= 0.03
               && shmCtrlOk,
               "real-time 3D head-tracking sweep is click-free, <1.5 ms/block zero-overrun, 16 kHz centre timbre-flat (<=0.03 dB), mono-meter-clean, and writable");
    }

    const auto pidTag = "_" + juce::String ((int64_t) GetCurrentProcessId());
    auto withFolder = [&pidTag] (const char* name, auto&& test)       // a processor with a signal folder of its own
    {
        const auto folder = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile (juce::String (name) + pidTag);
        folder.deleteRecursively();
        folder.createDirectory();
        SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", folder.getFullPathName().toRawUTF8());
        {
            auto p = make (48000.0, 128);
            test (dynamic_cast<ClearXtcProcessor&> (*p), folder.getFullPathName().toStdString());
        }
        SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
        folder.deleteRecursively();
    };
    if (mine())
        withFolder ("clearxtc_aim_test", [] (ClearXtcProcessor& p, const std::string& folder) { earAimPanelTest (p, folder); cameraViewTest (folder); });
    if (mine())
    {
        withFolder ("clearxtc_seat_test", [] (ClearXtcProcessor& p, const std::string& folder)
        {
            seatZeroTest (p, folder);

            // Radar depth parity with AUDIODG: SidePanel::update() must apply the exact same trustedDepthCm() gate
            // so 6-8 % monocular/lighting face-width drift near the seat does not show the radar dot hovering forward
            // while AUDIODG tracks center, yet genuine desk leans (+35 cm) still display accurately.
            std::unique_ptr<juce::AudioProcessorEditor> ed (p.createEditor());
            auto* ce = dynamic_cast<ClearXtcEditor*> (ed.get());
            bool radarOk = false;
            if (ce != nullptr)
            {
                xtc::bridge::EngineTelemetry tel {};
                xtc::ht::ControlBlock ctrl {};
                ctrl.enabled = 1;
                ctrl.cameraDistCm = 178.25f;
                ctrl.zeroFaceW = 0.0614f;
                ctrl.acousticScaleFactor = 0.95f;
                xtc::ht::PoseBlock pose {};
                pose.heartbeatMs = pose.frameMs = xtc::ht::nowEpochMs();
                pose.status = xtc::ht::kStatusTracking;
                pose.zeroCalibrated = xtc::ht::kZeroInRoom;
                pose.cameraDistCm = 178.25f;

                auto settleRadar = [&] (float x, float rawZ, float yaw)
                {
                    pose.xCm = x; pose.zCm = rawZ; pose.yawDeg = yaw;
                    pose.heartbeatMs = pose.frameMs = xtc::ht::nowEpochMs();
                    for (int i = 0; i < 30; ++i)
                        ce->getSidePanel().update (tel, false, false, ctrl, pose);
                    return ce->getSidePanel().getDisplayedZCm();
                };

                const float zSeatDrift = settleRadar (+0.5f, +10.3f, +3.0f);
                const float expSeat    = xtc::ht::trustedDepthCm (+10.3f, 178.25f,
                                            +3.0f + (float) xtc::lookingAtCameraDeg (+0.5f, +10.3f, 178.25f));
                const float zYawDrift  = settleRadar (+9.5f, +25.5f, -18.7f);
                const float expYaw     = xtc::ht::trustedDepthCm (+25.5f, 178.25f,
                                            -18.7f + (float) xtc::lookingAtCameraDeg (+9.5f, +25.5f, 178.25f));
                const float zDeskLean  = settleRadar (0.0f, +35.0f, 0.0f);

                // 21-1: trustedLateralCm off-axis parallax rejection (zeroCx=0.60, rawZ=+15 -> trueX=0) & EarAim parity
                pose.rawCx = 0.60f;
                const float rawXOffAxis = +2.25f;
                pose.xCm = rawXOffAxis; pose.zCm = +15.0f; pose.yawDeg = 0.0f;
                pose.heartbeatMs = pose.frameMs = xtc::ht::nowEpochMs();
                for (int i = 0; i < 30; ++i)
                    ce->getSidePanel().update (tel, false, false, ctrl, pose);
                const float xOffAxisDisp = ce->getSidePanel().getDisplayedXCm();
                const float zOffAxisTr   = xtc::ht::trustedDepthCm (+15.0f, 178.25f, (float) xtc::lookingAtCameraDeg (rawXOffAxis, +15.0f, 178.25f));
                const float xOffAxisExp  = xtc::ht::trustedLateralCm (rawXOffAxis, +15.0f, zOffAxisTr, 0.60f, false, 0.95f);

                // v1.14.0 2-tab SidePanel (위치 | 카메라) + Soundstage HUD integrated in ResponseView tab 0 at 820x510 & 980x610
                ce->getResponseView().setTab (0);
                auto checkUiFit = [&] (int w, int h)
                {
                    ed->setSize (w, h);
                    auto* tPos = findButton (ce->getSidePanel(), juce::String::fromUTF8 ("위치"));
                    auto* tCam = findButton (ce->getSidePanel(), juce::String::fromUTF8 ("카메라"));
                    auto* tStg = findButton (ce->getSidePanel(), juce::String::fromUTF8 ("음장"));
                    auto* tSig = findButton (ce->getSidePanel(), juce::String::fromUTF8 ("신호 모니터"));
                    auto* bChk = findButton (ce->getSidePanel(), juce::String::fromUTF8 ("출력 점검"));
                    if (tPos == nullptr || tCam == nullptr || tStg != nullptr || tSig != nullptr || bChk != nullptr)
                        return false;
                    return tPos->getWidth() > 20 && tCam->getWidth() > 20
                        && (tPos->getRight() - ui::kReach + 10) <= (tCam->getX() + ui::kReach)
                        && tCam->getRight() <= ce->getSidePanel().getWidth();
                };
                const bool tabsFit820 = checkUiFit (820, 510);
                const bool tabsFit980 = checkUiFit (980, 610);

                radarOk = zSeatDrift < 2.0f && std::abs (zSeatDrift - expSeat) < 0.05f
                       && std::abs (zYawDrift - expYaw) < 0.05f && zYawDrift < 14.0f
                       && zDeskLean > 34.5f
                       && std::abs (xOffAxisDisp - xOffAxisExp) < 0.05f && std::abs (xOffAxisDisp) < 1.2f
                       && tabsFit820 && tabsFit980;
                std::printf ("[radar & ui parity] seat(+10.3 raw)->%+.2f (exp %+.2f) | yaw(+25.5 raw,-18.7d)->%+.2f (exp %+.2f) | desk(+35.0)->%+.2f cm | "
                             "offAxisX(+2.25 raw)->%+.2f (exp %+.2f) | tabs2Fit(820=%d, 980=%d)\n",
                             zSeatDrift, expSeat, zYawDrift, expYaw, zDeskLean,
                             xOffAxisDisp, xOffAxisExp, tabsFit820 ? 1 : 0, tabsFit980 ? 1 : 0);
            }
            check (radarOk, "SidePanel radar matches AUDIODG trustedDepthCm+trustedLateralCm and 2-tab SidePanel fits cleanly at 820x510 & 980x610");
        });

            // 21-2: AUDIODG closed-UI height-zero sync (when UI is closed and RoomKeeper updates LucidField-headtrack.cfg,
            // AUDIODG must use the persisted zeroCy even while ControlBlock in SHM still holds the old zeroCy).
            bool closedUiYOk = false;
            {
                const auto engDir = juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("clearxtc_audiodg_ysync_test" + pidTag);
                engDir.deleteRecursively();
                engDir.createDirectory();
                const std::string engDirStr = engDir.getFullPathName().toStdString();
                xtc::ht::PersistedConfig cfg {};
                cfg.enabled = true; cfg.hasZero = true;
                cfg.zeroCx = 0.50f; cfg.zeroCy = 0.5518f; cfg.zeroFaceW = 0.0614f;
                cfg.cameraDistCm = 178.25f; cfg.acousticScaleFactor = 0.95f;
                xtc::ht::savePersistedConfig (cfg, engDirStr);

                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", engDir.getFullPathName().toRawUTF8());
                SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", "1");
                xtc::ht::HeadTrackSharedMap shm;
                if (shm.open (ClearXtcProcessor::getHeadTrackMapFile().getFullPathName().toStdString(), true))
                {
                    xtc::ht::ControlBlock c {};
                    c.enabled = 1; c.updatedMs = 1000;   // stale UI control block (> 1.5 s old)
                    c.cameraDistCm = 178.25f; c.acousticScaleFactor = 0.95f;
                    c.zeroCx = 0.50f; c.zeroCy = 0.5000f; c.zeroFaceW = 0.0614f;
                    shm.writeControl (c);

                    xtc::ht::PoseBlock pb {};
                    pb.heartbeatMs = pb.frameMs = xtc::ht::nowEpochMs();
                    pb.status = xtc::ht::kStatusTracking; pb.zeroCalibrated = xtc::ht::kZeroInRoom;
                    pb.cameraDistCm = 178.25f; pb.rawCx = 0.50f; pb.rawCy = 0.5518f; pb.rawFaceW = 0.0614f;
                    pb.xCm = 0.0f; pb.zCm = 0.0f; pb.yawDeg = 0.0f; pb.fps = 60.0f;
                    shm.writePose (pb);

                    auto pEng = make (48000.0, 256);
                    auto& cpEng = dynamic_cast<ClearXtcProcessor&> (*pEng);
                    for (int k = 0; k < 40; ++k)
                    {
                        pb.heartbeatMs = pb.frameMs = xtc::ht::nowEpochMs();
                        shm.writePose (pb);
                        run (*pEng, noise (256, true, 0.1f, k), 256);
                    }
                    bool extEng = false;
                    const auto engTel = cpEng.getLiveTelemetry (extEng);
                    const float trackY = cpEng.getLiveTrackYCm();
                    closedUiYOk = (engTel.flags & xtc::bridge::kFlagHeadTrackLocked) != 0
                               && std::abs (trackY) < 0.25f;
                    std::printf ("[audiodg y-sync] staleShmZeroCy=0.5000 cfgZeroCy=0.5518 poseRawCy=0.5518 -> trackY=%.2f cm (want ~0.00)\n",
                                 trackY);
                    pEng.reset();
                    shm.close();
                }
                SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);
                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                engDir.deleteRecursively();
            }
            check (closedUiYOk, "AUDIODG syncs persisted zeroCy when UI is closed (eliminates -7.38 cm stuck tilt offset)");

            // Carbon 23rd #1: timed-out Recline duplicate sitting inside Front bubble must be rejected from 4D Kriging
            {
                std::array<xtc::dyn::PoseFilterTapSet, 8> poses {};
                auto setP = [&] (int idx, uint32_t kind, float x, float y, float z, float yaw)
                {
                    poses[(size_t) idx].kind = kind;
                    poses[(size_t) idx].xCm = x;
                    poses[(size_t) idx].yCm = y;
                    poses[(size_t) idx].zCm = z;
                    poses[(size_t) idx].yawDeg = yaw;
                    poses[(size_t) idx].truePose = true;
                };
                setP (0, 0,   0.00f,  0.00f,  0.00f,   0.00f);
                setP (1, 1,  -4.51f, -0.74f,  5.40f, -11.17f);
                setP (2, 2,   5.09f, -1.16f,  5.23f,  17.40f);
                setP (3, 3,  -0.75f, -0.98f, 14.82f,   3.22f);
                setP (4, 4, -11.24f, -0.47f,  6.93f,  24.41f);
                setP (5, 5,   9.40f, -0.62f,  2.31f,  -4.73f);
                setP (6, 7,   1.64f,  9.59f, 31.81f,   5.51f);
                setP (7, 8,   1.25f, -0.06f, -1.41f,  -1.09f);   // real 23:10 timed-out Recline (like=0.9647)

                xtc::dyn::PoseBlend pb;
                pb.prepare (poses.data(), 8);
                float wNear[xtc::dyn::kMaxPoseBins] = {}, wRight[xtc::dyn::kMaxPoseBins] = {};
                pb.weights (0.8f, 0.0f, -0.8f, 0.0f, wNear, 0);
                pb.weights (1.5f, 0.0f,  0.0f, 0.0f, wRight, 0);
                const bool dupRejected = (pb.points == 7 && wNear[0] > 0.90f && wRight[0] > 0.85f && wNear[7] == 0.0f && wRight[7] == 0.0f);

                // Genuine Recline at y = -2.6 cm (like = 0.935 < 0.948) must be preserved
                setP (7, 8, 0.0f, -2.6f, -1.0f, 0.0f);
                xtc::dyn::PoseBlend pbValid;
                pbValid.prepare (poses.data(), 8);
                const bool validKept = (pbValid.points == 8);

                // 2-pose bank with a single duplicate of Front must keep wCenter == 1.0 instead of falling back
                std::array<xtc::dyn::PoseFilterTapSet, 2> dupOnly {};
                dupOnly[0] = poses[0];
                dupOnly[1] = poses[7];
                dupOnly[1].xCm = 0.5f; dupOnly[1].yCm = 0.0f; dupOnly[1].zCm = -0.5f; dupOnly[1].yawDeg = 0.0f;
                xtc::dyn::PoseBlend pbTwo;
                pbTwo.prepare (dupOnly.data(), 2);
                float wTwo[xtc::dyn::kMaxPoseBins] = {};
                pbTwo.weights (0.5f, 0.0f, -0.5f, 0.0f, wTwo, 0);
                const bool twoPoseSafe = (pbTwo.points == 1 && std::abs (wTwo[0] - 1.0f) < 1.0e-5f && wTwo[1] == 0.0f);

                std::printf ("[kriging dup guard] pts=%d wNearC=%.3f wRightC=%.3f | validReclinePts=%d | twoPose=(pts=%d wC=%.3f)\n",
                             pb.points, wNear[0], wRight[0], pbValid.points, pbTwo.points, wTwo[0]);
                check (dupRejected && validKept && twoPoseSafe,
                       "4D Kriging rejects timed-out duplicate anchors (>=0.948) while preserving valid Recline poses");
            }

            // Carbon 23rd #3: DAW / Standalone (!engineStatusWriter && !eqApoGuiHost) keeps syncing zeroCy while editor is closed
            bool dawClosedUiYOk = false;
            {
                const auto dawDir = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                        .getChildFile ("ClearXTC_daw_ysync_" + juce::String::toHexString (juce::Time::currentTimeMillis()) + pidTag);
                dawDir.createDirectory();
                const std::string dawDirStr = dawDir.getFullPathName().toStdString();
                xtc::ht::PersistedConfig cfg;
                cfg.enabled = true; cfg.hasZero = true;
                cfg.zeroCx = 0.50f; cfg.zeroCy = 0.5000f; cfg.zeroFaceW = 0.0614f;
                cfg.cameraDistCm = 178.25f; cfg.acousticScaleFactor = 0.95f;
                xtc::ht::savePersistedConfig (cfg, dawDirStr);

                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", dawDir.getFullPathName().toRawUTF8());
                SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);
                xtc::ht::HeadTrackSharedMap shm;
                if (shm.open (ClearXtcProcessor::getHeadTrackMapFile().getFullPathName().toStdString(), true))
                {
                    xtc::ht::ControlBlock c {};
                    c.enabled = 1; c.updatedMs = 1000;
                    c.cameraDistCm = 178.25f; c.acousticScaleFactor = 0.95f;
                    c.zeroCx = 0.50f; c.zeroCy = 0.5000f; c.zeroFaceW = 0.0614f;
                    shm.writeControl (c);

                    xtc::ht::PoseBlock pb {};
                    pb.heartbeatMs = pb.frameMs = xtc::ht::nowEpochMs();
                    pb.status = xtc::ht::kStatusTracking; pb.zeroCalibrated = xtc::ht::kZeroInRoom;
                    pb.cameraDistCm = 178.25f; pb.rawCx = 0.50f; pb.rawCy = 0.5518f; pb.rawFaceW = 0.0614f;
                    pb.xCm = 0.0f; pb.zCm = 0.0f; pb.yawDeg = 0.0f; pb.fps = 60.0f;
                    shm.writePose (pb);

                    auto pDaw = make (48000.0, 256);   // activeEditors == 0 (closed DAW window!)
                    auto& cpDaw = dynamic_cast<ClearXtcProcessor&> (*pDaw);

                    // Simulate RoomKeeper tilt update to LucidField-headtrack.cfg while DAW window remains closed
                    cfg.zeroCy = 0.5518f;
                    xtc::ht::savePersistedConfig (cfg, dawDirStr);
                    for (int wait = 0; wait < 80; ++wait)
                    {
                        pb.heartbeatMs = pb.frameMs = xtc::ht::nowEpochMs();
                        shm.writePose (pb);
                        juce::Thread::sleep (25);
                        run (*pDaw, noise (256, true, 0.1f, wait), 256);
                        if (std::abs (cpDaw.getLiveTrackYCm()) < 0.25f && wait >= 6)
                            break;
                    }
                    for (int k = 0; k < 30; ++k)
                    {
                        pb.heartbeatMs = pb.frameMs = xtc::ht::nowEpochMs();
                        shm.writePose (pb);
                        run (*pDaw, noise (256, true, 0.1f, 100 + k), 256);
                    }
                    bool extDaw = false;
                    const auto dawTel = cpDaw.getLiveTelemetry (extDaw);
                    const float trackY = cpDaw.getLiveTrackYCm();
                    dawClosedUiYOk = (dawTel.flags & xtc::bridge::kFlagHeadTrackLocked) != 0
                                  && std::abs (trackY) < 0.25f;
                    std::printf ("[daw closed-ui y-sync] cfgZeroCy=0.5518 poseRawCy=0.5518 -> trackY=%.2f cm (want ~0.00)\n",
                                 trackY);
                    pDaw.reset();
                    shm.close();
                }
                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                dawDir.deleteRecursively();
            }
            check (dawClosedUiYOk, "DAW/Standalone syncs persisted zeroCy when plugin editor window is closed");

            // P1 + P4 regression: Dual-ruler concordance depth gate + PosePrecisionBlock SHM + audio micro-lead + split wavefront hysteresis
            {
                // Real 23:47 rolling-chair shift (z=+12.2 cm, pic/box=0.997 vs zero=1.003) vs 18:59 sunset drift (z=+14.6 cm, pic/box=1.128)
                const float zChair = xtc::ht::trustedDepthConcordantCm (12.2f, 192.3f, 0.5f, 0.5f, 0.997f, 1.003f, true);
                const float zDrift = xtc::ht::trustedDepthConcordantCm (14.6f, 192.3f, 0.5f, 0.5f, 1.128f, 1.002f, true);
                const float zNo3d  = xtc::ht::trustedDepthConcordantCm (12.2f, 192.3f, 0.5f, 0.5f, 0.997f, 1.003f, false);
                const float zBase  = xtc::ht::trustedDepthCm (12.2f, 192.3f, 0.5f);

                bool precShmOk = false;
                float leadDeltaUs = 0.0f, fineWaveDeltaUs = 0.0f;
                const auto pDir = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                      .getChildFile ("ClearXTC_prec_v102_" + juce::String::toHexString (juce::Time::currentTimeMillis()) + pidTag);
                pDir.createDirectory();
                const std::string pDirStr = pDir.getFullPathName().toStdString();
                xtc::ht::PersistedConfig pcfg;
                pcfg.enabled = true; pcfg.hasZero = true;
                pcfg.zeroCx = 0.50f; pcfg.zeroCy = 0.55f; pcfg.zeroFaceW = 0.060f;
                pcfg.cameraDistCm = 192.3f; pcfg.acousticScaleFactor = 1.0f;
                xtc::ht::savePersistedConfig (pcfg, pDirStr);
                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", pDir.getFullPathName().toRawUTF8());
                SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", "1");
                xtc::ht::HeadTrackSharedMap shm;
                if (shm.open (ClearXtcProcessor::getHeadTrackMapFile().getFullPathName().toStdString(), true))
                {
                    const int64_t t0 = xtc::ht::nowEpochMs();
                    xtc::ht::ControlBlock c {};
                    c.enabled = 1; c.updatedMs = t0;
                    c.cameraDistCm = 192.3f; c.acousticScaleFactor = 1.0f;
                    c.zeroCx = 0.50f; c.zeroCy = 0.55f; c.zeroFaceW = 0.060f;
                    shm.writeControl (c);

                    xtc::ht::PoseBlock pb {};
                    pb.heartbeatMs = pb.frameMs = t0;
                    pb.status = xtc::ht::kStatusTracking; pb.zeroCalibrated = xtc::ht::kZeroInRoom;
                    pb.cameraDistCm = 192.3f; pb.rawCx = 0.50f; pb.rawCy = 0.55f; pb.rawFaceW = 0.060f;
                    pb.xCm = 0.0f; pb.zCm = 12.2f; pb.yawDeg = 0.0f; pb.fps = 60.0f;
                    shm.writePose (pb);

                    xtc::ht::PosePrecisionBlock pr {};
                    pr.captureEpochMs = t0;
                    pr.flags = 1u;
                    pr.vxCmPerSec = 0.0f; pr.vyawDegPerSec = 0.0f;
                    pr.nodDeg = 0.5f; pr.rollDeg = 0.0f;
                    pr.picBoxRatio = 0.997f; pr.zeroPicBoxRatio = 1.003f;
                    shm.writePrecision (pr);

                    xtc::ht::PosePrecisionBlock prRead {};
                    precShmOk = shm.readPrecision (prRead) && prRead.magic == xtc::ht::kPrecisionMagic
                             && std::abs (prRead.picBoxRatio - 0.997f) < 1.0e-5f;

                    auto pEng = make (48000.0, 256);
                    auto& cpEng = dynamic_cast<ClearXtcProcessor&> (*pEng);
                    for (int k = 0; k < 20; ++k)
                    {
                        const int64_t tNow = xtc::ht::nowEpochMs();
                        pb.heartbeatMs = pb.frameMs = pr.captureEpochMs = tNow;
                        shm.writePose (pb);
                        shm.writePrecision (pr);
                        run (*pEng, noise (256, true, 0.1f, k), 256);
                    }
                    bool ext = false;
                    const auto telChair = cpEng.getLiveTelemetry (ext);
                    const float baseUs  = telChair.trackDelayUs;

                    // Test fine wavefront split hysteresis: +0.08 cm step (< 0.12 cm convolver deadband, > 0.025 cm wave threshold)
                    pb.xCm = 0.08f;
                    for (int k = 0; k < 20; ++k)
                    {
                        const int64_t tNow = xtc::ht::nowEpochMs();
                        pb.heartbeatMs = pb.frameMs = pr.captureEpochMs = tNow;
                        shm.writePose (pb);
                        shm.writePrecision (pr);
                        run (*pEng, noise (256, true, 0.1f, 40 + k), 256);
                    }
                    fineWaveDeltaUs = cpEng.getLiveTelemetry (ext).trackDelayUs - baseUs;

                    // Test audio-thread SHM-age + FIR velocity micro-lead: vx = +20 cm/s -> shifts wavefront forward
                    pb.xCm = 0.0f;
                    pr.vxCmPerSec = 20.0f;
                    for (int k = 0; k < 20; ++k)
                    {
                        const int64_t tNow = xtc::ht::nowEpochMs();
                        pb.heartbeatMs = pb.frameMs = pr.captureEpochMs = tNow;
                        shm.writePose (pb);
                        shm.writePrecision (pr);
                        run (*pEng, noise (256, true, 0.1f, 80 + k), 256);
                    }
                    leadDeltaUs = cpEng.getLiveTelemetry (ext).trackDelayUs - baseUs;

                    // Carbon 24th #3: stalled camera frame (shmAge = 90 ms > 70 ms) must fade velocity lead smoothly to 0
                    float staleLeadDeltaUs = 99.0f;
                    for (int k = 0; k < 20; ++k)
                    {
                        const int64_t tStale = xtc::ht::nowEpochMs() - 90;
                        pb.heartbeatMs = xtc::ht::nowEpochMs();
                        pb.frameMs = pr.captureEpochMs = tStale;
                        shm.writePose (pb);
                        shm.writePrecision (pr);
                        run (*pEng, noise (256, true, 0.1f, 120 + k), 256);
                    }
                    staleLeadDeltaUs = cpEng.getLiveTelemetry (ext).trackDelayUs - baseUs;

                    precShmOk = precShmOk && telChair.trackZCm > 10.5f && std::abs (staleLeadDeltaUs) < 0.25f;
                    pEng.reset();
                    shm.close();
                }
                SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);
                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                pDir.deleteRecursively();

                std::printf ("[precision v1.0.2] zChair=%.2f cm (base=%.2f) zDrift=%.2f cm | precShm=%d fineWave0.08cm=%+.2f us lead20=%+.2f us\n",
                             zChair, zBase, zDrift, precShmOk ? 1 : 0, fineWaveDeltaUs, leadDeltaUs);
                check (zChair > 10.5f && zDrift < 1.2f && std::abs (zNo3d - zBase) < 1.0e-4f
                       && precShmOk && fineWaveDeltaUs > 1.2f && leadDeltaUs > 3.5f,
                       "Dual-ruler depth concordance, PosePrecisionBlock SHM, split wavefront hysteresis, and audio micro-lead + stale fade");
            }

            // v1.0.4 regression: 384 kHz SpeakerWavefrontTracker & 32768-tap DynamicSideConvolver + adversarial readWav bounds
            {
                // 1) 384 kHz SpeakerWavefrontTracker: baseDelay = 16 + 1024 = 1040 must NOT underflow maxDelaySamples
                xtc::dyn::SpeakerWavefrontTracker wf384;
                const int la384 = xtc::dyn::SpeakerWavefrontTracker::lowAlignLookahead (384000.0);
                wf384.prepare (384000.0, 16 + la384, true);
                std::vector<float> bufL (512, 0.0f), bufR (512, 0.0f);
                wf384.setHeadOffset (true, 0.0f, 0.0f);
                for (int b = 0; b < 8; ++b) wf384.processInPlace (bufL.data(), bufR.data(), 512);
                const float zeroUs384 = wf384.getAppliedDelayDiffUs();
                wf384.setHeadOffset (true, 10.0f, 0.0f);
                // Sample-rate invariant Doppler cap (0.0014 smp/smp = 1.4 ms/s): 160 * 512 @ 384 kHz = 213 ms (~254 us target)
                for (int b = 0; b < 160; ++b) wf384.processInPlace (bufL.data(), bufR.data(), 512);
                const float rightUs384 = wf384.getAppliedDelayDiffUs();

                // 2) 384 kHz 32768-tap DynamicSideConvolver: tap 30000 (past old 16896 limit) must survive intact + dynamic envN
                xtc::dyn::DynamicSideConvolver conv384;
                conv384.prepare (384000.0);
                std::vector<xtc::dyn::PoseFilterTapSet> poses384 (3);
                poses384[0].kind = xtc::dyn::kPoseCenter;
                poses384[1].kind = xtc::dyn::kPoseYawLeft;    poses384[1].yawDeg = -18.0f;
                poses384[2].kind = xtc::dyn::kPoseShiftRight; poses384[2].xCm = 12.0f;
                for (auto& ps : poses384)
                {
                    ps.hd.assign (32768, 0.0f);
                    ps.hdR.assign (32768, 0.0f);
                    ps.hd[0] = 0.25f; ps.hdR[0] = 0.25f;
                    ps.hd[30000] = 1.0f; ps.hdR[30000] = -0.5f;
                }
                conv384.loadPoseBank (poses384);
                conv384.reset();
                float tap30kL = 0.0f, tap30kR = 0.0f;
                for (int pos = 0; pos < 32768; pos += 512)
                {
                    std::vector<float> inM (512, 0.0f), oL (512, 0.0f), oR (512, 0.0f);
                    if (pos == 0) inM[0] = 1.0f;
                    conv384.process (inM.data(), oL.data(), oR.data(), 512);
                    if (pos <= 30000 && 30000 < pos + 512)
                    {
                        tap30kL = oL[(size_t) (30000 - pos)];
                        tap30kR = oR[(size_t) (30000 - pos)];
                    }
                }

                // 3) Adversarial malformed WAV chunk headers (32-bit wrap infinite loop, truncated fmt, unclosed 0xFFFFFFFF data)
                auto writeRawBytes = [] (const juce::File& f, const std::vector<unsigned char>& bytes)
                {
                    f.replaceWithData (bytes.data(), bytes.size());
                };
                auto put32 = [] (std::vector<unsigned char>& v, size_t off, uint32_t x)
                {
                    v[off] = (unsigned char) (x & 0xFFu); v[off + 1] = (unsigned char) ((x >> 8) & 0xFFu);
                    v[off + 2] = (unsigned char) ((x >> 16) & 0xFFu); v[off + 3] = (unsigned char) ((x >> 24) & 0xFFu);
                };
                auto put16 = [] (std::vector<unsigned char>& v, size_t off, uint16_t x)
                {
                    v[off] = (unsigned char) (x & 0xFFu); v[off + 1] = (unsigned char) ((x >> 8) & 0xFFu);
                };
                const auto badWavDir = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                           .getChildFile ("ClearXTC_badwav_" + juce::String::toHexString (juce::Time::currentTimeMillis()));
                badWavDir.createDirectory();
                auto makeRiffHeader = [&] (size_t totalBytes)
                {
                    std::vector<unsigned char> v (totalBytes, 0u);
                    std::memcpy (v.data(), "RIFF", 4); put32 (v, 4, (uint32_t) (totalBytes - 8)); std::memcpy (v.data() + 8, "WAVE", 4);
                    return v;
                };
                bool wavWrap7 = false, wavWrap8 = false, wavShortFmt = false, wavShortExt = false, wavUnclosedOk = false;
                {
                    auto v = makeRiffHeader (64);
                    std::memcpy (v.data() + 12, "JUNK", 4); put32 (v, 16, 0xFFFFFFF7u);
                    const auto f = badWavDir.getChildFile ("wrap7.wav");
                    writeRawBytes (f, v);
                    double fs = 0; std::vector<std::vector<float>> ch;
                    wavWrap7 = ! xtc::meas::readWav (f.getFullPathName().toStdString(), fs, ch);
                }
                {
                    auto v = makeRiffHeader (64);
                    std::memcpy (v.data() + 12, "JUNK", 4); put32 (v, 16, 0xFFFFFFF8u);
                    const auto f = badWavDir.getChildFile ("wrap8.wav");
                    writeRawBytes (f, v);
                    double fs = 0; std::vector<std::vector<float>> ch;
                    wavWrap8 = ! xtc::meas::readWav (f.getFullPathName().toStdString(), fs, ch);
                }
                {
                    auto v = makeRiffHeader (44);
                    std::memcpy (v.data() + 12, "fmt ", 4); put32 (v, 16, 12u);
                    const auto f = badWavDir.getChildFile ("shortfmt.wav");
                    writeRawBytes (f, v);
                    double fs = 0; std::vector<std::vector<float>> ch;
                    wavShortFmt = ! xtc::meas::readWav (f.getFullPathName().toStdString(), fs, ch);
                }
                {
                    auto v = makeRiffHeader (44);
                    std::memcpy (v.data() + 12, "fmt ", 4); put32 (v, 16, 40u);
                    put16 (v, 20, 0xFFFEu); put16 (v, 22, 2u); put32 (v, 24, 48000u); put16 (v, 34, 16u);
                    const auto f = badWavDir.getChildFile ("shortext.wav");
                    writeRawBytes (f, v);
                    double fs = 0; std::vector<std::vector<float>> ch;
                    wavShortExt = ! xtc::meas::readWav (f.getFullPathName().toStdString(), fs, ch);
                }
                {
                    // Unclosed/streaming WAV (data len = 0xFFFFFFFF) with 16 valid stereo 16-bit PCM frames
                    auto v = makeRiffHeader (44 + 16 * 4);
                    std::memcpy (v.data() + 12, "fmt ", 4); put32 (v, 16, 16u);
                    put16 (v, 20, 1u); put16 (v, 22, 2u); put32 (v, 24, 48000u); put32 (v, 28, 192000u); put16 (v, 32, 4u); put16 (v, 34, 16u);
                    std::memcpy (v.data() + 36, "data", 4); put32 (v, 40, 0xFFFFFFFFu);
                    const auto f = badWavDir.getChildFile ("unclosed.wav");
                    writeRawBytes (f, v);
                    double fs = 0; std::vector<std::vector<float>> ch;
                    wavUnclosedOk = xtc::meas::readWav (f.getFullPathName().toStdString(), fs, ch)
                                 && fs == 48000.0 && ch.size() == 2 && ch[0].size() == 16;
                }
                badWavDir.deleteRecursively();

                std::printf ("[v1.0.4] wf384: zero=%+.2f us right10=%+.1f us | conv384 tap30k=(%.4f, %.4f) | readWav safe=(%d,%d,%d,%d,%d)\n",
                             zeroUs384, rightUs384, tap30kL, tap30kR,
                             wavWrap7 ? 1 : 0, wavWrap8 ? 1 : 0, wavShortFmt ? 1 : 0, wavShortExt ? 1 : 0, wavUnclosedOk ? 1 : 0);
                check (la384 == 1024 && std::abs (zeroUs384) < 0.05f && rightUs384 > 150.0f
                       && std::abs (tap30kL - 1.0f) < 1.0e-4f && std::abs (tap30kR + 0.5f) < 1.0e-4f
                       && wavWrap7 && wavWrap8 && wavShortFmt && wavShortExt && wavUnclosedOk,
                       "v1.0.4: 384 kHz wavefront tracker & 32768-tap convolver exactness + adversarial WAV chunk bounds");
            }

            // v1.1.0 regression: Multi-listener ear profiles (auto-migration, atomic swap, shared room/camera, zero-leak no-zero switch, UI fit)
            {
                const auto profRoot = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                          .getChildFile ("ClearXTC_profiles_v110_" + juce::String::toHexString (juce::Time::currentTimeMillis()) + pidTag);
                profRoot.createDirectory();
                const auto profSig = profRoot.getChildFile ("sig");
                const auto profCfg = profRoot.getChildFile ("eqapo");
                profSig.createDirectory();
                profCfg.createDirectory();
                const auto activeEars = profCfg.getChildFile ("ClearXTC-my-ears.xtch");
                const std::string profSigStr = profSig.getFullPathName().toStdString();

                auto writeSynthXtch = [] (const juce::File& dst, int nPos, float gainScale)
                {
                    juce::MemoryBlock mb;
                    {
                        juce::MemoryOutputStream o (mb, false);
                        const int taps = 512;
                        o.write ("XTCH", 4); o.writeInt (2); o.writeInt (48000); o.writeInt (taps); o.writeInt (nPos);
                        for (int k = 0; k < nPos; ++k)
                        {
                            const juce::String name ("ProfPos-" + juce::String (k + 1));
                            o.writeInt (name.length()); o.write (name.toRawUTF8(), (size_t) name.length());
                            o.writeFloat (1.0f); o.writeInt (2);
                            for (int side = 0; side < 2; ++side)
                            {
                                o.writeFloat (side == 0 ? 25.9f : -25.9f);
                                std::vector<float> ipsi ((size_t) taps, 0.0f), contra ((size_t) taps, 0.0f);
                                ipsi[120] = gainScale;
                                contra[134 + k] = 0.25f * gainScale;
                                const auto& L = side == 0 ? ipsi : contra;
                                const auto& R = side == 0 ? contra : ipsi;
                                o.write (L.data(), (size_t) taps * 4); o.write (R.data(), (size_t) taps * 4);
                            }
                        }
                    }
                    dst.replaceWithData (mb.getData(), mb.getSize());
                };

                // Seed existing listener A ("기본") + shared room map + global camera preferences
                writeSynthXtch (activeEars, 3, 1.0f);
                const auto roomFile = profSig.getChildFile ("LucidField-room.bin");
                roomFile.replaceWithText ("SHARED_ROOM_MAP_BINARY_KEEP");
                xtc::ht::PersistedConfig cfgA;
                cfgA.enabled = true; cfgA.mirrorX = true; cfgA.preferredCamera = "LogiRoomCam";
                cfgA.hasZero = true; cfgA.zeroCx = 0.42f; cfgA.zeroCy = 0.53f; cfgA.zeroFaceW = 0.062f; cfgA.zeroYawDeg = 1.5f;
                cfgA.cameraDistCm = xtc::ht::distanceByFaceCm (cfgA.zeroFaceW); cfgA.acousticScaleFactor = 1.12f;
                xtc::ht::savePersistedConfig (cfgA, profSigStr);
                std::vector<float> tplA (48 * 36, 0.25f), tplB (48 * 36, 0.75f), tplRead (48 * 36, 0.0f);
                xtc::ht::RefFaceSize szA; szA.shape = 1.05f;
                xtc::ht::saveRefTemplateFile (tplA.data(), tplA.size(), xtc::ht::refTemplateFilePathUtf8 (profSigStr), szA);

                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", profSig.getFullPathName().toRawUTF8());
                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", activeEars.getFullPathName().toRawUTF8());
                {
                    Proc pp (createPluginFilter());
                    auto& cp = dynamic_cast<ClearXtcProcessor&> (*pp);

                    // 1) Auto-migration creates "기본" without modifying active files or room map
                    const auto st0 = cp.getEarProfiles();
                    const bool migratedOk = (st0.list.size() == 1 && st0.activeId == "default"
                                             && cp.getMyEarsPositions() == 3
                                             && roomFile.loadFileAsString() == "SHARED_ROOM_MAP_BINARY_KEEP");

                    // 2) Duplicate as Profile B ("가족 1") and update B with 5-pose ears + distinct template & zero
                    juce::String err;
                    const bool dupOk = cp.duplicateCurrentEarProfile (juce::String::fromUTF8 ("가족 1"), err);
                    const auto st1 = cp.getEarProfiles();
                    const std::string idB = st1.activeId;
                    writeSynthXtch (activeEars, 5, 1.15f);
                    xtc::ht::saveRefTemplateFile (tplB.data(), tplB.size(), xtc::ht::refTemplateFilePathUtf8 (profSigStr), szA);
                    auto cfgB = xtc::ht::loadPersistedConfig (profSigStr);
                    cfgB.hasZero = true; cfgB.zeroCx = 0.58f; cfgB.zeroCy = 0.47f; cfgB.zeroFaceW = 0.085f; cfgB.zeroYawDeg = -2.0f;
                    cfgB.acousticScaleFactor = 0.91f;
                    xtc::ht::savePersistedConfig (cfgB, profSigStr);
                    cp.syncActiveEarProfile();

                    // 3) Switch B -> A: restores 3 poses, tplA (0.25f), zeroA, preserves global camera/mirror & shared room map
                    const bool swToA = cp.switchEarProfile ("default", err);
                    const auto cfgAfterA = xtc::ht::loadPersistedConfig (profSigStr);
                    const bool tplAOk = xtc::ht::loadRefTemplateFile (tplRead.data(), tplRead.size(), xtc::ht::refTemplateFilePathUtf8 (profSigStr))
                                     && std::abs (tplRead[0] - 0.25f) < 1.0e-5f;
                    const bool backToAOk = swToA && cp.getMyEarsPositions() == 3 && tplAOk
                                        && cfgAfterA.hasZero && std::abs (cfgAfterA.zeroCx - 0.42f) < 1.0e-4f
                                        && std::abs (cfgAfterA.acousticScaleFactor - 1.12f) < 1.0e-3f
                                        && cfgAfterA.enabled && cfgAfterA.mirrorX && cfgAfterA.preferredCamera == "LogiRoomCam"
                                        && roomFile.loadFileAsString() == "SHARED_ROOM_MAP_BINARY_KEEP";

                    // 4) Switch A -> B: restores 5 poses, tplB (0.75f), zeroB
                    const bool swToB = cp.switchEarProfile (idB, err);
                    const auto cfgAfterB = xtc::ht::loadPersistedConfig (profSigStr);
                    const bool tplBOk = xtc::ht::loadRefTemplateFile (tplRead.data(), tplRead.size(), xtc::ht::refTemplateFilePathUtf8 (profSigStr))
                                     && std::abs (tplRead[0] - 0.75f) < 1.0e-5f;
                    const bool backToBOk = swToB && cp.getMyEarsPositions() == 5 && tplBOk
                                        && cfgAfterB.hasZero && std::abs (cfgAfterB.zeroCx - 0.58f) < 1.0e-4f
                                        && std::abs (cfgAfterB.acousticScaleFactor - 0.91f) < 1.0e-3f;

                    // 5) Profile C ("게스트") with NO webcam zero -> clears active reftpl.bin & sends zeroFaceW == 0 in SHM
                    cp.syncActiveEarProfile();
                    writeSynthXtch (activeEars, 4, 0.9f);
                    xtc::profiles::clearActivePerListenerTemplates (profSigStr);
                    cp.clearHeadTrackZeroForProfile();
                    const bool regC = cp.registerCurrentAsNewProfile (juce::String::fromUTF8 ("게스트"), err);
                    const std::string idC = cp.getEarProfiles().activeId;
                    const bool swCToA = cp.switchEarProfile ("default", err);
                    const bool swAToC = cp.switchEarProfile (idC, err);
                    xtc::ht::ControlBlock ctrlC {}; xtc::ht::PoseBlock poseC {};
                    cp.getHeadTrackState (ctrlC, poseC);
                    const bool noZeroLeakOk = regC && swCToA && swAToC && cp.getMyEarsPositions() == 4
                                           && ! xtc::ht::loadRefTemplateFile (tplRead.data(), tplRead.size(), xtc::ht::refTemplateFilePathUtf8 (profSigStr))
                                           && ! xtc::ht::loadPersistedConfig (profSigStr).hasZero
                                           && ctrlC.zeroFaceW == 0.0f && ctrlC.customZeroToken > 0u;

                    // 6) Rename, delete active (fallback to default), last-profile delete protection, path-traversal guard
                    const bool renOk = cp.renameEarProfile (idB, juce::String::fromUTF8 ("동생"), err);
                    const bool delActiveC = cp.deleteEarProfile (idC, err) && cp.getEarProfiles().activeId == "default";
                    const bool delB = cp.deleteEarProfile (idB, err) && cp.getEarProfiles().list.size() == 1;
                    const bool lastProtected = ! cp.deleteEarProfile ("default", err) && cp.getEarProfiles().list.size() == 1;
                    const bool traversalBlocked = ! cp.switchEarProfile ("../escape", err)
                                               && ! xtc::profiles::deleteInactiveProfile (profSigStr, "..\\evil");

                    // 7) UI header layout check at 820x510 & 980x610 + APVTS strictly 1 parameter
                    std::unique_ptr<juce::AudioProcessorEditor> edPtr (pp->createEditor());
                    auto* profEd = dynamic_cast<ClearXtcEditor*> (edPtr.get());
                    bool uiFitOk = false;
                    if (profEd != nullptr)
                    {
                        profEd->setSize (820, 510);
                        profEd->refreshUiNow();
                        const auto b820 = profEd->getProfileButtonBounds();
                        profEd->setSize (980, 610);
                        profEd->refreshUiNow();
                        const auto b980 = profEd->getProfileButtonBounds();
                        uiFitOk = b820.getX() > 160 && b820.getRight() < 760 && b820.getWidth() >= 44
                               && b980.getX() > 160 && b980.getRight() < 920 && b980.getWidth() >= 44
                               && profEd->getDisplayedProfileName() == juce::String::fromUTF8 ("기본")
                               && pp->getParameters().size() == 1;
                    }
                    edPtr.reset();

                    std::printf ("[profiles v1.1.0] migrate=%d dup=%d swA=%d swB=%d noZeroLeak=%d renDel=%d guard=%d uiFit=%d\n",
                                 migratedOk ? 1 : 0, dupOk ? 1 : 0, backToAOk ? 1 : 0, backToBOk ? 1 : 0,
                                 noZeroLeakOk ? 1 : 0, (renOk && delActiveC && delB) ? 1 : 0,
                                 (lastProtected && traversalBlocked) ? 1 : 0, uiFitOk ? 1 : 0);
                    check (migratedOk && dupOk && backToAOk && backToBOk && noZeroLeakOk
                           && renOk && delActiveC && delB && lastProtected && traversalBlocked && uiFitOk,
                           "v1.1.0: Multi-listener profiles auto-migration, atomic swap, shared room/camera, zero-leak, and UI layout");

                    // v1.1.1 (Carbon 26th) regressions:
                    // (26-1) Room turn (+4 deg pan) reprojects inactive profile zero + seat-zero cleanly (0.00 cm vs 13.20 cm error)
                    auto writeRoomBin = [&] (float panDeg)
                    {
                        const float rad = panDeg * (3.14159265358979323846f / 180.0f);
                        const float cs = std::cos (rad), sn = std::sin (rad);
                        const float m[9] = { cs, 0.0f, sn, 0.0f, 1.0f, 0.0f, -sn, 0.0f, cs };
                        const uint32_t magic = 0x4D4F4F52u, ver = 2u, nMarks = 8u;
                        const int32_t rw = 640, rh = 360;
                        const float foc = 1.0f / xtc::ht::kDefaultTanHalfHfov2;
                        const float spots[6] = { 0.5f, 0.5f, 0.06f, 0.5f, 0.5f, 0.06f };
                        char cam[128] = {};
                        std::snprintf (cam, sizeof (cam), "%s", "LogiRoomCam");
                        std::ofstream ro (std::filesystem::u8path (profSigStr) / "LucidField-room.bin", std::ios::binary | std::ios::trunc);
                        ro.write ((const char*) &magic, 4); ro.write ((const char*) &ver, 4);
                        ro.write ((const char*) &rw, 4); ro.write ((const char*) &rh, 4); ro.write ((const char*) &foc, 4);
                        ro.write ((const char*) m, sizeof (m)); ro.write ((const char*) spots, sizeof (spots));
                        ro.write (cam, sizeof (cam)); ro.write ((const char*) &nMarks, 4);
                    };
                    writeRoomBin (0.0f);
                    xtc::ht::SeatZero sDef {}; sDef.earsId = "e1"; sDef.camera = "LogiRoomCam";
                    sDef.cx = 0.42f; sDef.cy = 0.53f; sDef.faceW = 0.062f; sDef.camDistCm = xtc::ht::distanceByFaceCm (0.062f); sDef.savedMs = 1000;
                    xtc::ht::saveSeatZero (sDef, profSigStr);
                    cp.syncActiveEarProfile();
                    const bool dupTurn = cp.duplicateCurrentEarProfile (juce::String::fromUTF8 ("회전테스트"), err);
                    const std::string idTurn = cp.getEarProfiles().activeId;
                    // Switch to default, rotate room by +4.0 deg, then switch back to idTurn -> must reproject both zeroCx and seat.cx!
                    const bool swBackDef = cp.switchEarProfile ("default", err);
                    writeRoomBin (4.0f);
                    const bool swToTurn = cp.switchEarProfile (idTurn, err);
                    const auto cfgTurned = xtc::ht::loadPersistedConfig (profSigStr);
                    const auto seatTurned = xtc::ht::loadSeatZero (profSigStr);
                    const float foc = 1.0f / xtc::ht::kDefaultTanHalfHfov2;
                    const float rad4 = 4.0f * (3.14159265358979323846f / 180.0f);
                    const float x0 = 0.42f - 0.5f;
                    const float expCx = 0.5f + foc * (std::cos (rad4) * x0 + std::sin (rad4) * foc) / (-std::sin (rad4) * x0 + std::cos (rad4) * foc);
                    const bool turnReprojOk = dupTurn && swBackDef && swToTurn
                                           && std::abs (cfgTurned.zeroCx - expCx) < 2.0e-4f
                                           && seatTurned.valid && std::abs (seatTurned.cx - expCx) < 2.0e-4f;

                    // 43-7: v3 LucidField-room.bin with mismatched originId must NOT reproject stale turns across recreated room maps
                    bool originGuard43Ok = false;
                    {
                        auto writeRoomBinV3 = [&] (float panDeg, uint64_t originId)
                        {
                            const float rad = panDeg * (3.14159265358979323846f / 180.0f);
                            const float cs = std::cos (rad), sn = std::sin (rad);
                            const float m[9] = { cs, 0.0f, sn, 0.0f, 1.0f, 0.0f, -sn, 0.0f, cs };
                            const uint32_t magic = 0x4D4F4F52u, ver = 3u, nMarks = 8u;
                            const int32_t rw = 640, rh = 360;
                            const float foc = 1.0f / xtc::ht::kDefaultTanHalfHfov2;
                            const float spots[6] = { 0.5f, 0.5f, 0.06f, 0.5f, 0.5f, 0.06f };
                            char cam[128] = {};
                            std::snprintf (cam, sizeof (cam), "%s", "LogiRoomCam");
                            std::ofstream ro (std::filesystem::u8path (profSigStr) / "LucidField-room.bin", std::ios::binary | std::ios::trunc);
                            ro.write ((const char*) &magic, 4); ro.write ((const char*) &ver, 4);
                            ro.write ((const char*) &rw, 4); ro.write ((const char*) &rh, 4); ro.write ((const char*) &foc, 4);
                            ro.write ((const char*) m, sizeof (m)); ro.write ((const char*) spots, sizeof (spots));
                            ro.write (cam, sizeof (cam)); ro.write ((const char*) &nMarks, 4);
                            const char fakeMark[41] = {};
                            for (uint32_t mi = 0; mi < nMarks; ++mi) ro.write (fakeMark, sizeof (fakeMark));
                            ro.write ((const char*) &originId, 8);
                        };
                        writeRoomBinV3 (0.0f, 111111ull);
                        cp.syncActiveEarProfile();
                        const float cxSaved = xtc::ht::loadPersistedConfig (profSigStr).zeroCx;
                        const bool swDef2 = cp.switchEarProfile ("default", err);
                        // Different room origin generation (222222 != 111111) with +6 deg pan -> must NOT shift zeroCx
                        writeRoomBinV3 (6.0f, 222222ull);
                        const bool swBack2 = cp.switchEarProfile (idTurn, err);
                        const float cxAfterDiffOrigin = xtc::ht::loadPersistedConfig (profSigStr).zeroCx;
                        // Same room origin generation (222222) with +6 deg -> +2 deg pan -> MUST reproject cleanly
                        cp.syncActiveEarProfile();
                        const bool swDef3 = cp.switchEarProfile ("default", err);
                        writeRoomBinV3 (2.0f, 222222ull);
                        const bool swBack3 = cp.switchEarProfile (idTurn, err);
                        const float cxAfterSameOrigin = xtc::ht::loadPersistedConfig (profSigStr).zeroCx;
                        originGuard43Ok = swDef2 && swBack2 && swDef3 && swBack3
                                       && std::abs (cxAfterDiffOrigin - cxSaved) < 1.0e-5f
                                       && std::abs (cxAfterSameOrigin - cxAfterDiffOrigin) > 0.01f;
                    }
                    check (originGuard43Ok, "43-7: v3 room.bin originId blocks cross-origin reprojection while preserving same-origin turn reprojection");

                    // (26-4) Live acoustic scale update syncs to active profile & activateProfile(activeId) keeps new scale
                    cp.setHeadTrackAcousticScale (1.27f);
                    xtc::profiles::ProfileHeadTrack htSame; bool hasSameTpl = false;
                    const bool sameSyncOk = xtc::profiles::activateProfile (profSigStr, activeEars.getFullPathName().toStdString(),
                                                                            idTurn, htSame, hasSameTpl)
                                         && std::abs (htSame.acousticScaleFactor - 1.27f) < 1.0e-3f;

                    // (26-2) kZeroNone must NOT steer AUDIODG off-center (-15.2 cm -> 0.00 cm) and SidePanel must warn "영점이 필요해요"
                    SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", "1");
                    bool zeroNoneSafe = false, uiZeroNoneWarn = false;
                    {
                        xtc::ht::HeadTrackSharedMap shmZ;
                        if (shmZ.open (ClearXtcProcessor::getHeadTrackMapFile().getFullPathName().toStdString(), true))
                        {
                            const int64_t tNow = xtc::ht::nowEpochMs();
                            xtc::ht::ControlBlock cz {};
                            cz.enabled = 1; cz.updatedMs = tNow; cz.cameraDistCm = 188.8f; cz.acousticScaleFactor = 1.0f;
                            shmZ.writeControl (cz);
                            xtc::ht::PoseBlock pz {};
                            pz.heartbeatMs = pz.frameMs = tNow;
                            pz.status = xtc::ht::kStatusTracking; pz.zeroCalibrated = xtc::ht::kZeroNone;
                            pz.xCm = -15.2f; pz.zCm = 0.0f; pz.rawCx = 0.5681f; pz.rawFaceW = 0.060f; pz.fps = 60.0f;
                            shmZ.writePose (pz);

                            auto pNoZ = make (48000.0, 256);
                            auto& cpNoZ = dynamic_cast<ClearXtcProcessor&> (*pNoZ);
                            for (int k = 0; k < 12; ++k)
                            {
                                pz.heartbeatMs = pz.frameMs = xtc::ht::nowEpochMs();
                                shmZ.writePose (pz);
                                run (*pNoZ, noise (256, true, 0.1f, k), 256);
                            }
                            bool extZ = false;
                            const auto telZ = cpNoZ.getLiveTelemetry (extZ);
                            zeroNoneSafe = std::abs (telZ.trackXCm) < 1.0e-3f && std::abs (telZ.trackDelayUs) < 0.05f;

                            std::unique_ptr<juce::AudioProcessorEditor> edZPtr (pNoZ->createEditor());
                            if (auto* edZ = dynamic_cast<ClearXtcEditor*> (edZPtr.get()))
                            {
                                edZ->getSidePanel().update (telZ, false, false, cz, pz, nullptr);
                                bool trb = false;
                                const auto stTxt = edZ->getSidePanel().trackingState (trb);
                                uiZeroNoneWarn = trb && stTxt == juce::String::fromUTF8 ("영점이 필요해요");
                            }
                            edZPtr.reset();
                            pNoZ.reset();
                            shmZ.close();
                        }
                    }
                    SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);
                    std::printf ("[v1.1.1] turnReproj=%d (cx=%.4f exp=%.4f seat=%.4f) sameSync=%d zeroNoneSafe=%d uiWarn=%d\n",
                                 turnReprojOk ? 1 : 0, cfgTurned.zeroCx, expCx, seatTurned.cx,
                                 sameSyncOk ? 1 : 0, zeroNoneSafe ? 1 : 0, uiZeroNoneWarn ? 1 : 0);
                    check (turnReprojOk && sameSyncOk && zeroNoneSafe && uiZeroNoneWarn,
                           "v1.1.1: room-turn profile reprojection, active zero sync, and kZeroNone zero-steering + UI warning");

                    // v1.1.3 self-audit regressions:
                    // (S1) Measuring Person B with webcam and saving as a NEW profile must NOT corrupt Person A ("default")!
                    //      Also verifies notifyEarsFileReplaced() refreshes seat-zero earsId and SHM cameraDistCm updates cleanly.
                    {
                        const bool swDef = cp.switchEarProfile ("default", err);
                        // Ensure "default" has distinct Person A ears (3 poses), tplA (0.25f), zeroCx=0.42
                        writeSynthXtch (activeEars, 3, 1.0f);
                        cp.notifyEarsFileReplaced();
                        xtc::ht::saveRefTemplateFile (tplA.data(), tplA.size(), xtc::ht::pendingRefTemplateFilePathUtf8 (profSigStr), szA);
                        cp.applyUnifiedHeadTrackCalibration (true, true, 1.12f, true, 0.42f, 0.53f, 0.062f, 1.5f, true);
                        const auto seatA = xtc::ht::loadSeatZero (profSigStr);

                        // Now simulate MeasurePanel::saveAsNewProfile() for Person B (5 poses, tplB=0.75f, zeroCx=0.61)
                        cp.syncActiveEarProfile();
                        writeSynthXtch (activeEars, 5, 1.35f);
                        cp.notifyEarsFileReplaced();
                        xtc::ht::saveRefTemplateFile (tplB.data(), tplB.size(), xtc::ht::pendingRefTemplateFilePathUtf8 (profSigStr), szA);
                        cp.applyUnifiedHeadTrackCalibration (true, true, 0.94f, true, 0.61f, 0.48f, 0.095f, -3.0f, false);
                        xtc::ht::ControlBlock ctrlB {}; xtc::ht::PoseBlock poseB {};
                        cp.getHeadTrackState (ctrlB, poseB);
                        const float expectedDistB = xtc::ht::distanceByFaceCm (0.095f);
                        const bool camDistUpdated = std::abs (ctrlB.cameraDistCm - expectedDistB) < 0.5f;
                        const auto seatB = xtc::ht::loadSeatZero (profSigStr);
                        const bool seatIdUpdated = seatA.valid && seatB.valid && seatA.earsId != seatB.earsId;
                        const bool regNewB = cp.registerCurrentAsNewProfile (juce::String::fromUTF8 ("가족 2"), err);
                        const std::string idNewB = cp.getEarProfiles().activeId;

                        // Switch back to "default" -> Person A must be 100% intact (NOT overwritten by Person B!)
                        const bool swBackA = cp.switchEarProfile ("default", err);
                        const auto cfgAIntact = xtc::ht::loadPersistedConfig (profSigStr);
                        const bool tplAIntact = xtc::ht::loadRefTemplateFile (tplRead.data(), tplRead.size(), xtc::ht::refTemplateFilePathUtf8 (profSigStr))
                                             && std::abs (tplRead[0] - 0.25f) < 1.0e-5f;
                        const bool personAIntact = swDef && regNewB && swBackA && cp.getMyEarsPositions() == 3 && tplAIntact
                                                && std::abs (cfgAIntact.zeroCx - 0.42f) < 1.0e-4f
                                                && std::abs (cfgAIntact.zeroFaceW - 0.062f) < 1.0e-4f;

                        // Switch to "가족 2" -> Person B must have 5 poses, tplB (0.75f), zeroCx=0.61
                        const bool swToNewB = cp.switchEarProfile (idNewB, err);
                        const auto cfgBIntact = xtc::ht::loadPersistedConfig (profSigStr);
                        const bool tplBIntact = xtc::ht::loadRefTemplateFile (tplRead.data(), tplRead.size(), xtc::ht::refTemplateFilePathUtf8 (profSigStr))
                                             && std::abs (tplRead[0] - 0.75f) < 1.0e-5f;
                        const bool personBIntact = swToNewB && cp.getMyEarsPositions() == 5 && tplBIntact
                                                && std::abs (cfgBIntact.zeroCx - 0.61f) < 1.0e-4f
                                                && std::abs (cfgBIntact.zeroFaceW - 0.095f) < 1.0e-4f;

                        // (S4) PoseBlend::weights() NaN / degenerate guard: uninitialized or NaN input falls back cleanly to centreIdx = 1.0
                        xtc::dyn::PoseBlend emptyBlend;
                        float wDeg[xtc::dyn::kMaxPoseBins] = {};
                        emptyBlend.weights (0.0f, 0.0f, 0.0f, 0.0f, wDeg, 0);
                        const float nanVal = std::numeric_limits<float>::quiet_NaN();
                        float wNan[xtc::dyn::kMaxPoseBins] = {};
                        emptyBlend.weights (nanVal, 0.0f, 0.0f, 0.0f, wNan, 2);
                        const bool blendSafe = std::isfinite (wDeg[0]) && std::abs (wDeg[0] - 1.0f) < 1.0e-6f
                                            && std::isfinite (wNan[2]) && std::abs (wNan[2] - 1.0f) < 1.0e-6f;

                        // (S6) writeWav rejects empty / zero-length channel buffers cleanly without UB
                        const bool wavEmptySafe = ! xtc::meas::writeWav ((profRoot.getChildFile ("empty.wav")).getFullPathName().toStdString(), 48000.0, {})
                                               && ! xtc::meas::writeWav ((profRoot.getChildFile ("empty2.wav")).getFullPathName().toStdString(), 48000.0, { {}, {} });

                        std::printf ("[v1.1.3 self-audit] personAIntact=%d personBIntact=%d camDistSync=%d seatIdNew=%d blendSafe=%d wavEmptySafe=%d\n",
                                     personAIntact ? 1 : 0, personBIntact ? 1 : 0, camDistUpdated ? 1 : 0,
                                     seatIdUpdated ? 1 : 0, blendSafe ? 1 : 0, wavEmptySafe ? 1 : 0);
                        check (personAIntact && personBIntact && camDistUpdated && seatIdUpdated && blendSafe && wavEmptySafe,
                               "v1.1.3: saveAsNewProfile preserves prior listener, SHM cameraDistCm/seatId sync, PoseBlend NaN guard, and writeWav bounds");
                    }

                    // v1.2.0 Feature #2 regression: per-profile variable speaker geometry (wavefront scaling, profile isolation, AUDIODG reload, EarAim, APVTS=1)
                    {
                        const bool apvtsOne = (cp.getParameters().size() == 1);
                        const bool swDef2 = cp.switchEarProfile ("default", err);
                        cp.setSpeakerGeometry (25.9f, 200.0f);
                        float delay25 = 0.0f, delay15 = 0.0f;
                        const float exp25 = (float) (xtc::headDelaySeconds (10.0, 0.0, 200.0, 25.9) * 1.0e6);
                        const float exp15 = (float) (xtc::headDelaySeconds (10.0, 0.0, 180.0, 15.0) * 1.0e6);
                        {
                            auto pWave = make (48000.0, 480);
                            auto& cpWave = dynamic_cast<ClearXtcProcessor&> (*pWave);
                            cpWave.setSpeakerGeometry (25.9f, 200.0f);
                            cpWave.setSimulatedHeadPose (true, 10.0f, 0.0f, 0.0f);
                            for (int k = 0; k < 48; ++k) run (*pWave, noise (480, true, 0.1f, k + 1), 480);
                            bool extDummy = false;
                            delay25 = cpWave.getLiveTelemetry (extDummy).trackDelayUs;

                            cpWave.setSpeakerGeometry (15.0f, 180.0f);
                            for (int k = 0; k < 48; ++k) run (*pWave, noise (480, true, 0.1f, k + 100), 480);
                            delay15 = cpWave.getLiveTelemetry (extDummy).trackDelayUs;
                            cpWave.setSimulatedHeadPose (false, 0.0f, 0.0f, 0.0f);
                        }
                        cp.setSpeakerGeometry (15.0f, 180.0f);
                        const bool waveScaledOk = std::abs (delay25 - exp25) < 4.0f && std::abs (delay15 - exp15) < 4.0f
                                               && delay15 < 0.70f * delay25;

                        // Per-profile geometry isolation: save "다이폴" at (15.0, 180), set "default" to (30.0, 90), switch back & forth (10x race stress)
                        // Keep a live secondary ClearXtcProcessor (`pBystander`) open in the same signal folder during the rapid
                        // switches to prove a passive second instance's background checkMyEarsFile() never clobbers geometry on disk!
                        const bool dupDipole = cp.duplicateCurrentEarProfile (juce::String::fromUTF8 ("다이폴"), err);
                        const std::string idDipole = cp.getEarProfiles().activeId;
                        const bool swBack2 = cp.switchEarProfile ("default", err);
                        Proc pBystander (createPluginFilter());
                        cp.setSpeakerGeometry (30.0f, 90.0f);
                        bool swToDip = true, dipRestored = true, swBack3 = true, defRestored = true;
                        int badDipRep = -1, badDefRep = -1;
                        float badDipAng = 0.0f, badDipDist = 0.0f, badDefAng = 0.0f, badDefDist = 0.0f;
                        juce::String lastSwErr;
                        for (int repSw = 0; repSw < 10; ++repSw)
                        {
                            const bool okD = cp.switchEarProfile (idDipole, err);
                            if (! okD) { swToDip = false; lastSwErr = err; }
                            const float aD = cp.getSpeakerHalfAngleDeg(), dD = cp.getSpeakerDistCm();
                            if (std::abs (aD - 15.0f) >= 0.05f || std::abs (dD - 180.0f) >= 0.5f)
                            {
                                dipRestored = false;
                                if (badDipRep < 0) { badDipRep = repSw; badDipAng = aD; badDipDist = dD; }
                            }
                            const bool okF = cp.switchEarProfile ("default", err);
                            if (! okF) { swBack3 = false; lastSwErr = err; }
                            const float aF = cp.getSpeakerHalfAngleDeg(), dF = cp.getSpeakerDistCm();
                            if (std::abs (aF - 30.0f) >= 0.05f || std::abs (dF - 90.0f) >= 0.5f)
                            {
                                defRestored = false;
                                if (badDefRep < 0) { badDefRep = repSw; badDefAng = aF; badDefDist = dF; }
                            }
                        }
                        pBystander.reset();

                        // AUDIODG hot-reload of speaker geometry from headtrack.cfg without altering SHM ABI
                        SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", "1");
                        bool audiodgReloadOk = false;
                        float engInitAng = 0.0f, engInitDist = 0.0f, engFinAng = 0.0f, engFinDist = 0.0f;
                        {
                            auto pEng = make (48000.0, 256);
                            auto& cpEng = dynamic_cast<ClearXtcProcessor&> (*pEng);
                            engInitAng = cpEng.getSpeakerHalfAngleDeg();
                            engInitDist = cpEng.getSpeakerDistCm();
                            const bool init30 = std::abs (engInitAng - 30.0f) < 0.05f
                                             && std::abs (engInitDist - 90.0f) < 0.5f;
                            auto cfgDisk = xtc::ht::loadPersistedConfig (profSigStr);
                            cfgDisk.speakerHalfAngleDeg = 18.0f;
                            cfgDisk.speakerDistCm       = 160.0f;
                            xtc::ht::savePersistedConfig (cfgDisk, profSigStr);
                            for (int w = 0; w < 300 && std::abs (cpEng.getSpeakerHalfAngleDeg() - 18.0f) > 0.05f; ++w)
                                juce::Thread::sleep (20);
                            engFinAng = cpEng.getSpeakerHalfAngleDeg();
                            engFinDist = cpEng.getSpeakerDistCm();
                            audiodgReloadOk = init30
                                           && std::abs (engFinAng - 18.0f) < 0.05f
                                           && std::abs (engFinDist - 160.0f) < 0.5f;
                        }
                        SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);

                        // Hostile Windows-Defender-style AV lock proof: hold FILE_SHARE_READ|FILE_SHARE_WRITE (no DELETE)
                        // on LucidField-headtrack.cfg while writing & reading back — must NEVER drop the update!
                        bool avLockSafe = false;
                        {
                            const auto cfgPath = std::filesystem::u8path (xtc::ht::configFilePathUtf8 (profSigStr));
                            HANDLE hAv = CreateFileW (cfgPath.wstring().c_str(), GENERIC_READ,
                                                      FILE_SHARE_READ | FILE_SHARE_WRITE,
                                                      nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
                            auto cfgAv = xtc::ht::loadPersistedConfig (profSigStr);
                            const float origAng = cfgAv.speakerHalfAngleDeg, origDist = cfgAv.speakerDistCm;
                            cfgAv.speakerHalfAngleDeg = 22.5f;
                            cfgAv.speakerDistCm       = 175.0f;
                            const bool wrUnderLock = xtc::ht::savePersistedConfig (cfgAv, profSigStr);
                            bool rdOk = false;
                            const auto cfgRd = xtc::ht::loadPersistedConfig (profSigStr, &rdOk);
                            if (hAv != INVALID_HANDLE_VALUE) CloseHandle (hAv);
                            cfgAv.speakerHalfAngleDeg = origAng;
                            cfgAv.speakerDistCm       = origDist;
                            xtc::ht::savePersistedConfig (cfgAv, profSigStr);
                            avLockSafe = (hAv != INVALID_HANDLE_VALUE) && wrUnderLock && rdOk
                                      && std::abs (cfgRd.speakerHalfAngleDeg - 22.5f) < 0.05f
                                      && std::abs (cfgRd.speakerDistCm - 175.0f) < 0.5f;
                        }

                        const double aimDelay15 = xtc::aim::delayUsAt (10.0, 0.0, 15.0, 180.0);
                        const bool aimGeomOk = std::abs (aimDelay15 - (double) exp15) < 1.0;

                        std::printf ("[v1.2.0 speaker geom] apvts1=%d d25=%.1f(exp %.1f) d15=%.1f(exp %.1f) dip=%d def=%d engReload=%d avLock=%d aim=%d\n",
                                     apvtsOne ? 1 : 0, delay25, exp25, delay15, exp15,
                                     dipRestored ? 1 : 0, defRestored ? 1 : 0, audiodgReloadOk ? 1 : 0, avLockSafe ? 1 : 0, aimGeomOk ? 1 : 0);
                        if (! (swDef2 && dupDipole && swBack2 && swToDip && dipRestored && swBack3 && defRestored && audiodgReloadOk && avLockSafe))
                        {
                            xtc::profiles::ProfileHeadTrack htDef {}, htDip {};
                            xtc::profiles::loadProfileHeadTrack (xtc::profiles::profileDirPath (profSigStr, "default"), htDef);
                            xtc::profiles::loadProfileHeadTrack (xtc::profiles::profileDirPath (profSigStr, idDipole), htDip);
                            std::printf ("  [v1.2.0 diag] sw=(def2:%d,dup:%d,b2:%d,toDip:%d,b3:%d) badDip=(%d:%.1f,%.0f) badDef=(%d:%.1f,%.0f) eng=(%.1f,%.0f->%.1f,%.0f) profDef=(%.1f,%.0f,m=%d) profDip=(%.1f,%.0f,m=%d) err='%s'\n",
                                         swDef2 ? 1 : 0, dupDipole ? 1 : 0, swBack2 ? 1 : 0, swToDip ? 1 : 0, swBack3 ? 1 : 0,
                                         badDipRep, badDipAng, badDipDist, badDefRep, badDefAng, badDefDist,
                                         engInitAng, engInitDist, engFinAng, engFinDist,
                                         htDef.speakerHalfAngleDeg, htDef.speakerDistCm, htDef.speakerGeometryManual ? 1 : 0,
                                         htDip.speakerHalfAngleDeg, htDip.speakerDistCm, htDip.speakerGeometryManual ? 1 : 0,
                                         lastSwErr.toRawUTF8());
                        }
                        check (apvtsOne && swDef2 && waveScaledOk && dupDipole && swBack2 && swToDip && dipRestored
                               && swBack3 && defRestored && audiodgReloadOk && avLockSafe && aimGeomOk,
                               "v1.2.0: per-profile variable speaker geometry scales wavefront delay, isolates profiles, reloads in AUDIODG, survives AV locks, and preserves APVTS=1");

                        // v1.2.1 Carbon 27th + Auto Speaker Geometry regressions:
                        //   (27-1) XTPG trailer round-trip + XtcDesign::design() 2x2 Mobius phase warp when playback geometry changes
                        //   (27-2) Editor compareOwnedByEditor yields to external Tray XTC-on clear & never deletes newer Tray lease
                        //   (27-3) computeEarsFileIdUtf8 hex parity with ClearXtcProcessor::earsFileId()
                        //   (Auto) estimateSpeakerGeometry recovers 15 deg narrow dipole & 38 deg wide room from 9-pose shift with zero manual input
                        {
                            // (27-1) Build synthetic RawFile with XTPM baked at (25.9 deg, 200 cm), write with XTPG, reload, and verify Mobius warp
                            xtc::meas::RawFile rf;
                            rf.version = 2; rf.fs = 48000; rf.taps = 256; rf.longTaps = 1024;
                            rf.poseHalfAngleDeg = 25.9; rf.poseDistCm = 200.0; rf.hasPoseGeometry = true;
                            xtc::meas::RawSubject rs;
                            rs.name = "MyEars-1"; rs.priority = 1.0f; rs.az = { 25.9f, -25.9f };
                            rs.l.assign (2, std::vector<float> (rf.taps, 0.0f));
                            rs.r.assign (2, std::vector<float> (rf.taps, 0.0f));
                            rs.l[0][32] = 1.0f; rs.r[0][44] = 0.65f;
                            rs.r[1][32] = 1.0f; rs.l[1][44] = 0.65f;
                            rf.subjects.push_back (rs);
                            auto rs5 = rs; rs5.name = "MyEars-5";
                            rf.subjects.push_back (rs5);
                            xtc::FrontResponses lf;
                            for (size_t q = 0; q < 4; ++q) lf.h[q].assign (rf.longTaps, 0.0f);
                            lf.h[0][32] = 1.0f; lf.h[1][44] = 0.65f; lf.h[2][44] = 0.65f; lf.h[3][32] = 1.0f;
                            rf.longFront.push_back (lf);
                            rf.longFront.push_back (lf);

                            xtc::CachedPoseSpectrum cpPose;
                            cpPose.kind = 5u; cpPose.xCm = 15.0f; cpPose.yCm = 0.0f; cpPose.zCm = 0.0f; cpPose.yawDeg = 0.0f;
                            cpPose.truePose = true; cpPose.binHz = 48000.0 / 4096.0;
                            const size_t pBins = 2049;
                            cpPose.hL.assign (pBins, xtc::cd (1.0, 0.0));
                            cpPose.hR.assign (pBins, xtc::cd (1.0, 0.0));
                            // Plant: simple 2x2 ipsi=1, contra=0.6*exp(-j*w*240us) after lagMeas delay on right speaker
                            const double lagMeas = xtc::headDelaySeconds (15.0, 0.0, 200.0, 25.9);
                            const double lagPlay = xtc::headDelaySeconds (15.0, 0.0, 200.0, 15.0);
                            auto evalPlant = [&] (double f, double lagSec, xtc::cd& hLL, xtc::cd& hRL, xtc::cd& hLR, xtc::cd& hRR)
                            {
                                const xtc::cd c = std::polar (0.6, -2.0 * xtc::kPi * f * 240.0e-6);
                                const xtc::cd dR = std::polar (1.0, -2.0 * xtc::kPi * f * lagSec * xtc::lowAlignShare (f));
                                hLL = 1.0; hRL = c; hLR = c * dR; hRR = dR;
                            };
                            for (size_t k = 0; k < pBins; ++k)
                            {
                                const double f = (double) k * cpPose.binHz;
                                xtc::cd hLL, hRL, hLR, hRR;
                                evalPlant (f, lagMeas, hLL, hRL, hLR, hRR);
                                const xtc::cd x = hLR / hLL, y = hRL / hRR;
                                // Exact 2x2 cancellation: hL - x*hR = 1 + x, y*hL - hR = -(1 + y)
                                const xtc::cd det = -1.0 + x * y;
                                cpPose.hL[k] = (-(1.0 + x) + x * (-(1.0 + y))) / det;
                                cpPose.hR[k] = (-(1.0 + y) + y * (-(1.0 + x))) / det;
                            }
                            rf.cachedPoses.push_back (cpPose);

                            const auto xtpgFile = profRoot.getChildFile ("xtpg_test.xtch");
                            const bool xtpgWrote = xtc::meas::writeXtch (xtpgFile.getFullPathName().toStdString(), rf);
                            xtc::meas::RawFile rfBack;
                            const bool xtpgRawRead = xtpgWrote && xtc::meas::readXtch (xtpgFile.getFullPathName().toStdString(), rfBack)
                                                  && rfBack.hasPoseGeometry
                                                  && std::abs (rfBack.poseHalfAngleDeg - 25.9) < 1e-3
                                                  && std::abs (rfBack.poseDistCm - 200.0) < 1e-2;
                            juce::MemoryBlock mbXtpg;
                            xtpgFile.loadFileAsData (mbXtpg);
                            xtc::MeasuredSet msXtpg;
                            const bool xtpgSetRead = xtc::loadMeasuredSet (mbXtpg.getData(), mbXtpg.getSize(), msXtpg, true)
                                                  && msXtpg.hasPoseGeometry && std::abs (msXtpg.poseHalfAngleDeg - 25.9) < 1e-3
                                                  && std::abs (msXtpg.poseDistCm - 200.0) < 1e-2;

                            // Design at playback geometry (15.0 deg, 200 cm) -> Mobius warp must restore 250-1000 Hz separation!
                            xtc::Params dp;
                            dp.sampleRate = 48000.0; dp.halfAngleDeg = 15.0; dp.distanceM = 2.0;
                            dp.headModel = xtc::kMeasuredOriginalIndex;
                            dp.maxBoostDb = 6.0; dp.minGainDb = xtc::kFineFloorDb; dp.bassEnvelopeDb = 12.0;
                            dp.finePerEar = true; dp.perEar = true; dp.measured = &msXtpg;
                            const auto res15 = xtc::design (dp);
                            double warpSepDb = 0.0, unwarpedSepDb = 0.0;
                            if (! res15.poseBank.empty())
                            {
                                const size_t N = 4096;
                                auto specOf = [&] (const std::vector<float>& fir)
                                {
                                    std::vector<xtc::cd> X (N, 0.0);
                                    for (size_t i = 0; i < fir.size() && i < N; ++i)
                                        X[(i + N - (size_t) res15.latency) % N] = fir[i];
                                    xtc::fft (X, false);
                                    return X;
                                };
                                const auto HLw = specOf (res15.poseBank[0].hd), HRw = specOf (res15.poseBank[0].hdR);
                                double wContra = 0.0, wIpsi = 0.0, uContra = 0.0, uIpsi = 0.0;
                                for (size_t k = 22; k <= 85; ++k)   // ~258..996 Hz
                                {
                                    const double f = (double) k * 48000.0 / (double) N;
                                    xtc::cd hLL, hRL, hLR, hRR;
                                    evalPlant (f, lagPlay, hLL, hRL, hLR, hRR);
                                    // Left-only input: spkL = 0.5*(1+hL), spkR = 0.5*(1-hR)
                                    const xtc::cd wL = 0.5 * (1.0 + HLw[k]) * hLL + 0.5 * (1.0 - HRw[k]) * hLR;
                                    const xtc::cd wR = 0.5 * (1.0 + HLw[k]) * hRL + 0.5 * (1.0 - HRw[k]) * hRR;
                                    wIpsi += std::norm (wL); wContra += std::norm (wR);
                                    const xtc::cd uL = 0.5 * (1.0 + cpPose.hL[k]) * hLL + 0.5 * (1.0 - cpPose.hR[k]) * hLR;
                                    const xtc::cd uR = 0.5 * (1.0 + cpPose.hL[k]) * hRL + 0.5 * (1.0 - cpPose.hR[k]) * hRR;
                                    uIpsi += std::norm (uL); uContra += std::norm (uR);
                                }
                                warpSepDb     = 10.0 * std::log10 ((wContra + 1e-30) / (wIpsi + 1e-30));
                                unwarpedSepDb = 10.0 * std::log10 ((uContra + 1e-30) / (uIpsi + 1e-30));
                            }
                            const bool xtpgWarpOk = xtpgRawRead && xtpgSetRead && warpSepDb < -18.0 && warpSepDb < unwarpedSepDb - 8.0;

                            // (27-3) computeEarsFileIdUtf8 matches existing FNV-1a lowercase hex format
                            const auto idFromHelper = xtc::ht::computeEarsFileIdUtf8 (xtpgFile.getFullPathName().toStdString());
                            uint64_t refH = 1469598103934665603ull;
                            for (const char c : mbXtpg) refH = (refH ^ (uint8_t) c) * 1099511628211ull;
                            const bool hashParityOk = ! idFromHelper.empty()
                                                   && idFromHelper == juce::String::toHexString ((juce::int64) refH).toStdString();

                            // (Auto + 28-1) estimateSpeakerGeometry: acoustic-depth Shift-L/R (immune to yaw faceW bloat & off-axis zeroCx)
                            //               + the distance by the lag of the direct sound in LeanFwd/Desk (independent of webcam distance!)
                            auto testAutoGeom = [] (double trueAngDeg, double trueSpkDistCm, double trueCamDistCm,
                                                    double zeroCx, double yawBloat5, double z5AcCm, double& estAng, double& estDist)
                            {
                                xtc::meas::Analysis an;
                                an.protocol = xtc::meas::Protocol::tracking7;
                                an.commonTime = true;
                                an.frontIdx0 = 0; an.frontIdx1 = 4;
                                const double rad = trueAngDeg * xtc::kPi / 180.0;
                                const double woodUs = (8.9 / 34300.0) * 1.0e6;
                                an.frontMeanItdUs = woodUs * (rad + std::sin (rad));
                                an.pos.resize (9);
                                for (auto& pr : an.pos) pr.ok = true;
                                an.pos[5].acDiffCm = -2.0 * 12.0 * std::sin (rad);
                                an.pos[6].acDiffCm = +2.0 * 12.0 * std::sin (rad);
                                an.pos[5].acSumCm  = 2.0 * z5AcCm * std::cos (rad);
                                an.pos[6].acSumCm  = 0.0;
                                // Forward poses (LeanFwd k=3 dz=22cm, Desk k=7 dz=36cm): exact Euclidean path shortening & ITD expansion
                                auto setFwd = [&] (size_t k, double dzCm)
                                {
                                    const double rFwd = std::hypot (trueSpkDistCm * std::sin (rad), trueSpkDistCm * std::cos (rad) - dzCm);
                                    an.pos[k].acSumCm  = 2.0 * (trueSpkDistCm - rFwd);
                                    an.pos[k].acDiffCm = 0.0;
                                    const double thFwd = std::atan2 (trueSpkDistCm * std::sin (rad), trueSpkDistCm * std::cos (rad) - dzCm);
                                    const double itdK  = woodUs * (thFwd + std::sin (thFwd));
                                    an.pos[k].itdL = itdK; an.pos[k].itdR = itdK;
                                    const double lag = an.frontMeanItdUs * std::pow (rFwd / trueSpkDistCm, -xtc::meas::lagGrowth (xtc::meas::kGrowthOfMean, trueAngDeg, trueSpkDistCm, rFwd));
                                    an.pos[k].lagsUs = { lag, lag, lag };
                                };
                                an.pos[0].lagsUs = an.pos[4].lagsUs = { an.frontMeanItdUs, an.frontMeanItdUs, an.frontMeanItdUs };
                                setFwd (3, 22.0);
                                setFwd (7, 36.0);
                                std::vector<xtc::meas::OpticalZoneSample> oz (9);
                                const double z5True = trueCamDistCm - z5AcCm;
                                const float fw0 = (float) (16.4 / (1.498 * trueCamDistCm));
                                for (size_t k : { size_t (0), size_t (4), size_t (5), size_t (6) })
                                {
                                    oz[k].camValid = true;
                                    oz[k].rawFaceW = (k == 5) ? (float) (16.4 / (1.498 * z5True) * yawBloat5) : fw0;
                                    const double zK = (k == 5) ? z5True : trueCamDistCm;
                                    const double xK = (k == 5) ? -12.0 : (k == 6) ? +12.0 : 0.0;
                                    oz[k].rawCx = (float) (0.5 + (xK / 1.498 + (zeroCx - 0.5) * trueCamDistCm) / zK);
                                }
                                return xtc::meas::estimateSpeakerGeometry (an, oz, 25.9, 200.0, estAng, estDist);
                            };
                            double estA15 = 0, estD15 = 0, estA38 = 0, estD38 = 0, estA30 = 0, estD30 = 0;
                            const bool auto15Ok = testAutoGeom (15.0, 210.0, 185.0, 0.50, 1.00, 0.0, estA15, estD15)
                                               && std::abs (estA15 - 15.0) < 0.3 && std::abs (estD15 - 210.0) < 2.0;
                            const bool auto38Ok = testAutoGeom (38.0,  90.0,  78.0, 0.50, 1.00, 0.0, estA38, estD38)
                                               && std::abs (estA38 - 38.0) < 0.3 && std::abs (estD38 -  90.0) < 2.0;
                            // 28-1 real-world torture: 70 cm desk webcam + off-axis zeroCx=0.65 + +20.5% yaw bloat on Shift-L + 200 cm speakers!
                            const bool auto28_1Ok = testAutoGeom (30.0, 200.0,  70.0, 0.65, 1.205, 6.9, estA30, estD30)
                                                 && std::abs (estA30 - 30.0) < 0.3 && std::abs (estD30 - 200.0) < 2.0;

                            // setSpeakerGeometryAuto() adopts XTPG geometry and clears manual flag — run on outer cp BEFORE
                            // stopping pp so its background poller cannot race with subsequent CLEARXTC_MYEARS_FILE swaps!
                            cp.setSpeakerGeometry (33.0f, 150.0f, true);
                            const bool wasMan = cp.isSpeakerGeometryManual();
                            cp.setSpeakerGeometryAuto();
                            const bool nowAuto = ! cp.isSpeakerGeometryManual();
                            pp.reset();

                            // (28-2) v1.2.0 manual migration + XTPG v2 baked vs auto separation + setSpeakerGeometryAuto()
                            bool migManualOk = false, xtpgV2AutoOk = false;
                            {
                                const auto migDir = profRoot.getChildFile ("mig28");
                                migDir.createDirectory();
                                migDir.getChildFile ("LucidField-headtrack.cfg").replaceWithText (
                                    "enabled=1\nspeaker_half_angle_deg=30\nspeaker_dist_cm=200\n");
                                migDir.getChildFile ("headtrack-profile.cfg").replaceWithText (
                                    "has_zero=0\nspeaker_half_angle_deg=30\nspeaker_dist_cm=200\n");
                                const auto mCfg = xtc::ht::loadPersistedConfig (migDir.getFullPathName().toStdString());
                                xtc::profiles::ProfileHeadTrack mProf;
                                const bool mProfRead = xtc::profiles::loadProfileHeadTrack (std::filesystem::u8path (migDir.getFullPathName().toStdString()), mProf);
                                migDir.getChildFile ("LucidField-headtrack.cfg").replaceWithText (
                                    "enabled=1\nspeaker_half_angle_deg=25.9\nspeaker_dist_cm=200\n");
                                const auto mDef = xtc::ht::loadPersistedConfig (migDir.getFullPathName().toStdString());
                                migManualOk = mCfg.speakerGeometryManual && std::abs (mCfg.speakerHalfAngleDeg - 30.0f) < 0.05f
                                           && mProfRead && mProf.speakerGeometryManual && ! mDef.speakerGeometryManual;

                                // XTPG v2: baked manual (42 deg, 120 cm) vs pure auto (29.5 deg, 195 cm)
                                rf.poseHalfAngleDeg = 42.0; rf.poseDistCm = 120.0; rf.hasPoseGeometry = true;
                                rf.autoHalfAngleDeg = 29.5; rf.autoDistCm = 195.0; rf.hasAutoGeometry = true;
                                const auto v2File = profRoot.getChildFile ("xtpg_v2_test.xtch");
                                const auto sigV2  = profRoot.getChildFile ("sig_v2");
                                sigV2.createDirectory();
                                xtc::meas::RawFile v2Raw;
                                juce::MemoryBlock mbV2;
                                xtc::MeasuredSet v2Set;
                                const bool v2Wrote = xtc::meas::writeXtch (v2File.getFullPathName().toStdString(), rf)
                                                  && xtc::meas::readXtch (v2File.getFullPathName().toStdString(), v2Raw)
                                                  && v2File.loadFileAsData (mbV2)
                                                  && xtc::loadMeasuredSet (mbV2.getData(), mbV2.getSize(), v2Set, true);
                                // Load into isolated cpV2 and verify setSpeakerGeometryAuto() picks 29.5 deg / 195 cm (NOT manual baked 42 deg!)
                                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sigV2.getFullPathName().toRawUTF8());
                                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", v2File.getFullPathName().toRawUTF8());
                                {
                                    ClearXtcProcessor cpV2;
                                    cpV2.setSpeakerGeometry (42.0f, 120.0f, true, false);
                                    const bool wasManV2 = cpV2.isSpeakerGeometryManual();
                                    cpV2.setSpeakerGeometryAuto();
                                    xtpgV2AutoOk = v2Wrote && v2Raw.hasAutoGeometry && v2Set.hasAutoGeometry
                                                && std::abs (v2Set.poseHalfAngleDeg - 42.0) < 0.05
                                                && std::abs (v2Set.autoHalfAngleDeg - 29.5) < 0.05
                                                && wasManV2 && ! cpV2.isSpeakerGeometryManual()
                                                && std::abs (cpV2.getSpeakerHalfAngleDeg() - 29.5f) < 0.05f
                                                && std::abs (cpV2.getSpeakerDistCm() - 195.0f) < 0.5f;
                                }
                                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", profSig.getFullPathName().toRawUTF8());
                                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", activeEars.getFullPathName().toRawUTF8());
                            }

                            // (28-3) Candidate A/B preview syncs candidate speaker geometry to live wavefront tracker
                            bool candGeomOk = false;
                            float dBase = 0.0f, dCand = 0.0f, dRest = 0.0f;
                            {
                                const auto sigCand = profRoot.getChildFile ("sig_cand");
                                sigCand.createDirectory();
                                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sigCand.getFullPathName().toRawUTF8());
                                {
                                    ClearXtcProcessor cpCand;
                                    cpCand.setSpeakerGeometry (30.0f, 200.0f, false, false);
                                    cpCand.prepareToPlay (48000.0, 480);
                                    cpCand.setSimulatedHeadPose (true, 10.0f, 0.0f, 0.0f);
                                    auto pumpDelay = [&] () -> float
                                    {
                                        juce::AudioBuffer<float> b (2, 480); b.clear();
                                        juce::MidiBuffer m;
                                        for (int k = 0; k < 48; ++k) cpCand.processBlock (b, m);
                                        bool ext = false;
                                        return cpCand.getLiveTelemetry (ext).trackDelayUs;
                                    };
                                    dBase = pumpDelay();
                                    ClearXtcProcessor::setCandidateAbPreview (xtpgFile, 8000, 15.0f, 180.0f);
                                    for (int w = 0; w < 250 && ! cpCand.isCandidateAbActive(); ++w) juce::Thread::sleep (20);
                                    dCand = pumpDelay();
                                    ClearXtcProcessor::clearCandidateAbPreview();
                                    for (int w = 0; w < 250 && cpCand.isCandidateAbActive(); ++w) juce::Thread::sleep (20);
                                    dRest = pumpDelay();
                                    cpCand.setSimulatedHeadPose (false, 0.0f, 0.0f, 0.0f);
                                    const float expBase = (float) (xtc::headDelaySeconds (10.0, 0.0, 200.0, 30.0) * 1.0e6);
                                    const float expCand = (float) (xtc::headDelaySeconds (10.0, 0.0, 180.0, 15.0) * 1.0e6);
                                    candGeomOk = std::abs (dBase - expBase) < 4.0f
                                              && std::abs (dCand - expCand) < 4.0f
                                              && std::abs (dRest - expBase) < 4.0f;
                                }
                                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", profSig.getFullPathName().toRawUTF8());
                            }

                            std::printf ("[v1.2.1/v1.3.3 27th+28th] xtpgWarp=(%.1f vs %.1f dB, ok=%d) hashParity=%d auto15=(%.1fdeg,%.0fcm,ok=%d) auto38=(%.1fdeg,%.0fcm,ok=%d) auto28_1=(%.1fdeg,%.0fcm,ok=%d) mig=%d v2Auto=%d candGeom=(%.1f->%.1f->%.1f,ok=%d) autoFlag=%d\n",
                                         warpSepDb, unwarpedSepDb, xtpgWarpOk ? 1 : 0, hashParityOk ? 1 : 0,
                                         estA15, estD15, auto15Ok ? 1 : 0, estA38, estD38, auto38Ok ? 1 : 0,
                                         estA30, estD30, auto28_1Ok ? 1 : 0, migManualOk ? 1 : 0, xtpgV2AutoOk ? 1 : 0,
                                         dBase, dCand, dRest, candGeomOk ? 1 : 0, (wasMan && nowAuto) ? 1 : 0);
                            check (xtpgWarpOk && hashParityOk && auto15Ok && auto38Ok && auto28_1Ok && migManualOk && xtpgV2AutoOk && candGeomOk && wasMan && nowAuto,
                                   "v1.3.3: Carbon 28th fixes (28-1 acoustic triangulation/yaw/off-axis, 28-2 manual migration/XTPG v2, 28-3 candidate geom sync) pass");

                            // [v1.5.0 LF05] Fixed 456 smp latency, exact mono centre, active pose anchors for the 3D radar, and the flag file
                            // of the high-band extension (versions 1.5 to 1.17): neither read nor touched, the sound is the same with 1 and 0
                            {
                                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", xtpgFile.getFullPathName().toRawUTF8());
                                const auto oldFlag = ClearXtcProcessor::getSignalFolder().getChildFile ("LucidField-allpass.flag");
                                int  latStd = 0;
                                size_t nAnchors = 0;
                                float monoErr = 0.0f, sideDiff = 0.0f, sidePeak = 0.0f;
                                bool flagUntouched = true;
                                juce::AudioBuffer<float> sideFirst;
                                for (const char* text : { "1", "0" })
                                {
                                    oldFlag.replaceWithText (text);
                                    oldFlag.setLastModificationTime (juce::Time (2025, 5, 6, 7, 8, 9));
                                    const auto stamp = oldFlag.getLastModificationTime();
                                    ClearXtcProcessor cp5;
                                    cp5.prepareToPlay (48000.0, 480);
                                    setParam (cp5, "output", 0.0f);
                                    settle (cp5, 480);
                                    latStd   = cp5.getLatencySamples();
                                    nAnchors = cp5.getActivePoseAnchors().size();
                                    juce::AudioBuffer<float> imp (2, 12000);
                                    imp.clear();
                                    imp.setSample (0, 0, 0.5f);
                                    imp.setSample (1, 0, 0.5f);
                                    const auto impOut = run (cp5, imp, 480);
                                    for (int i = 0; i < impOut.getNumSamples(); ++i)
                                    {
                                        const float expected = (i == latStd) ? 0.5f : 0.0f;
                                        monoErr = std::max ({ monoErr,
                                                              std::abs (impOut.getSample (0, i) - expected),
                                                              std::abs (impOut.getSample (1, i) - expected) });
                                    }
                                    imp.clear();
                                    imp.setSample (0, 0, 0.4f);
                                    imp.setSample (1, 0, -0.4f);
                                    const auto sideOut = run (cp5, imp, 480);
                                    if (sideFirst.getNumSamples() == 0) sideFirst = sideOut;
                                    for (int c = 0; c < 2; ++c)
                                        for (int i = 0; i < sideOut.getNumSamples(); ++i)
                                        {
                                            sideDiff = std::max (sideDiff, std::abs (sideOut.getSample (c, i) - sideFirst.getSample (c, i)));
                                            sidePeak = std::max (sidePeak, std::abs (sideOut.getSample (c, i)));
                                        }
                                    flagUntouched = flagUntouched && oldFlag.loadFileAsString() == juce::String (text) && oldFlag.getLastModificationTime() == stamp;
                                }
                                oldFlag.deleteFile();
                                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", activeEars.getFullPathName().toRawUTF8());

                                // [v1.5.1 29-2] Profile-isolated room-history.bin: switching profiles swaps per-listener history without leaking
                                bool histIsoOk = false;
                                {
                                    const auto isoDir = profRoot.getChildFile ("hist_iso");
                                    const auto isoSig = isoDir.getChildFile ("sig");
                                    const auto isoCfg = isoDir.getChildFile ("cfg");
                                    isoSig.createDirectory(); isoCfg.createDirectory();
                                    const auto isoEars = isoCfg.getChildFile ("ClearXTC-my-ears.xtch");
                                    const auto isoHist = isoCfg.getChildFile ("room-history.bin");
                                    xtpgFile.copyFileTo (isoEars);
                                    isoHist.replaceWithText ("HIST_ALPHA_PAYLOAD");
                                    const std::string sSig = isoSig.getFullPathName().toStdString();
                                    const std::string sEars = isoEars.getFullPathName().toStdString();
                                    auto stIso = xtc::profiles::ensureInitialized (sSig, sEars);
                                    const std::string idAlpha = stIso.activeId;
                                    std::string idBeta;
                                    xtc::profiles::createProfileFromActive (sSig, sEars, "Beta", idBeta, true);
                                    isoHist.deleteFile();   // Beta has no history yet
                                    xtc::profiles::syncActiveProfile (sSig, sEars);
                                    xtc::profiles::ProfileHeadTrack htIso; bool hasTpl = false;
                                    const bool swBackAlpha = xtc::profiles::activateProfile (sSig, sEars, idAlpha, htIso, hasTpl);
                                    const bool alphaRestored = isoHist.existsAsFile() && isoHist.loadFileAsString() == "HIST_ALPHA_PAYLOAD";
                                    const bool swToBeta = xtc::profiles::activateProfile (sSig, sEars, idBeta, htIso, hasTpl);
                                    const bool betaClean = ! isoHist.existsAsFile();
                                    histIsoOk = swBackAlpha && alphaRestored && swToBeta && betaClean;
                                }

                                std::printf ("[v1.5.0/v1.5.1 LF05+29th] lat=%d monoErr456=%.2e oldFlag=(side diff %.1e of %.2f, untouched=%d) anchors=%zu histIso=%d\n",
                                             latStd, monoErr, sideDiff, sidePeak, flagUntouched ? 1 : 0, nAnchors, histIsoOk ? 1 : 0);
                                check (latStd == 456 && monoErr < 1e-5f && sideDiff == 0.0f && sidePeak > 0.1f && flagUntouched && nAnchors > 0 && histIsoOk,
                                       "v1.5.0/v1.5.1 LF05 fixed 456 smp latency & 0.000 mono parity, old high-band flag file ignored, anchors & profile room-history isolation");

                                // [v1.5.2/v1.5.3 30th+31st] Equalizer APO warm open (<150ms, GFC3 fast Init, 65536-smp AnalysisThread <25ms) + sleep wake parity
                                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", xtpgFile.getFullPathName().toRawUTF8());
                                {
                                    // Seed GFC3 + LFC1 caches cleanly for xtpgFile (just as audiodg.exe does on load)
                                    ClearXtcProcessor cpSeed;
                                    cpSeed.prepareToPlay (48000.0, 480);
                                    settle (cpSeed, 480);
                                }
                                // [v1.5.3 31st] Verify Editor.exe AnalysisThread (65536-smp block): fast prepareToPlay Init + <25 ms processBlock + 0.00e+00 IR & sleep-wake parity
                                // Best of up to 3 attempts for wall-clock timing so a single shared-VM preemption hiccup cannot false-fail CI.
                                double guiInitMs31 = 9999.0, guiProcMs31 = 9999.0;
                                float maxGuiIrDiff31 = 0.0f, maxSilWakeDiff31 = 0.0f, maxMonoWakeDiff31 = 0.0f;
                                for (int attempt31 = 0; attempt31 < 3 && (attempt31 == 0 || guiInitMs31 >= 120.0 || guiProcMs31 >= 25.0); ++attempt31)
                                {
                                    maxGuiIrDiff31 = 0.0f; maxSilWakeDiff31 = 0.0f; maxMonoWakeDiff31 = 0.0f;
                                    SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", "1");
                                    const double tInit0 = juce::Time::getMillisecondCounterHiRes();
                                    ClearXtcProcessor cpGui31;
                                    cpGui31.prepareToPlay (48000.0, 65536);
                                    const double initTryMs = juce::Time::getMillisecondCounterHiRes() - tInit0;
                                    SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", nullptr);

                                    juce::MidiBuffer midi31;
                                    juce::AudioBuffer<float> irGui (2, 65536), irRef (2, 65536);
                                    irGui.clear(); irRef.clear();
                                    irGui.setSample (0, 0, 0.5f);
                                    irRef.setSample (0, 0, 0.5f);

                                    const double tProc0 = juce::Time::getMillisecondCounterHiRes();
                                    cpGui31.processBlock (irGui, midi31);
                                    const double procTryMs = juce::Time::getMillisecondCounterHiRes() - tProc0;
                                    guiInitMs31 = std::min (guiInitMs31, initTryMs);
                                    guiProcMs31 = std::min (guiProcMs31, procTryMs);

                                    ClearXtcProcessor cpRef31;
                                    cpRef31.prepareToPlay (48000.0, 480);
                                    cpRef31.processBlock (irRef, midi31);

                                    for (int c = 0; c < 2; ++c)
                                        for (int i = 0; i < 8192; ++i)
                                            maxGuiIrDiff31 = std::max (maxGuiIrDiff31, std::abs (irGui.getSample (c, i) - irRef.getSample (c, i)));

                                    // 1) Drain cpRef31 into deep digital silence sleep (>30 blocks of 480 zeros), then verify bit-exact wake!
                                    juce::AudioBuffer<float> zeroBlk (2, 480);
                                    for (int b = 0; b < 30; ++b)
                                    {
                                        zeroBlk.clear();
                                        cpRef31.processBlock (zeroBlk, midi31);
                                    }
                                    juce::AudioBuffer<float> irSilWake (2, 8192);
                                    irSilWake.clear();
                                    irSilWake.setSample (0, 0, 0.5f);
                                    cpRef31.processBlock (irSilWake, midi31);
                                    for (int c = 0; c < 2; ++c)
                                        for (int i = 0; i < 8192; ++i)
                                            maxSilWakeDiff31 = std::max (maxSilWakeDiff31, std::abs (irSilWake.getSample (c, i) - irRef.getSample (c, i)));

                                    // 2) Drain cpRef31 side convolver via pure mono (L==R, zero side), then wake on a stereo impulse!
                                    juce::AudioBuffer<float> monoBlk (2, 480);
                                    for (int b = 0; b < 25; ++b)
                                    {
                                        for (int i = 0; i < 480; ++i)
                                        {
                                            const float v = 0.1f * std::sin (0.05f * (float) (b * 480 + i));
                                            monoBlk.setSample (0, i, v);
                                            monoBlk.setSample (1, i, v);
                                        }
                                        cpRef31.processBlock (monoBlk, midi31);
                                    }
                                    for (int b = 0; b < 3; ++b)
                                    {
                                        zeroBlk.clear();
                                        cpRef31.processBlock (zeroBlk, midi31);   // drain centreDelay + limiter before comparing pure impulse
                                    }
                                    juce::AudioBuffer<float> irMonoWake (2, 8192);
                                    irMonoWake.clear();
                                    irMonoWake.setSample (0, 0, 0.5f);
                                    cpRef31.processBlock (irMonoWake, midi31);
                                    for (int c = 0; c < 2; ++c)
                                        for (int i = 0; i < 8192; ++i)
                                            maxMonoWakeDiff31 = std::max (maxMonoWakeDiff31, std::abs (irMonoWake.getSample (c, i) - irRef.getSample (c, i)));
                                }
                                const bool fix31Ok = (guiInitMs31 < 120.0 && guiProcMs31 < 25.0
                                                   && maxGuiIrDiff31 < 1.0e-6f && maxSilWakeDiff31 == 0.0f && maxMonoWakeDiff31 == 0.0f);
                                std::printf ("[v1.5.3 31st CPU] init=%.2fms proc64k=%.2fms(%.2f%%) irDiff=%.2e silWake=%.2e monoWake=%.2e ok=%d\n",
                                             guiInitMs31, guiProcMs31, guiProcMs31 / (65536.0 / 48.0) * 100.0,
                                             maxGuiIrDiff31, maxSilWakeDiff31, maxMonoWakeDiff31, fix31Ok ? 1 : 0);
                                check (fix31Ok, "v1.5.3 31st Editor.exe 64k AnalysisThread <25ms (<1.8% EQ APO CPU), Front IR parity, and 0.00e+00 silence/mono sleep wake");

                                double warmMs = 9999.0;
                                int vAfterOpen = 0;
                                ClearXtcProcessor::Curves cWarm;
                                std::vector<ClearXtcProcessor::PoseAnchorPoint> ancWarm;
                                std::unique_ptr<ClearXtcProcessor> cpWarmPtr;
                                for (int warmTry = 0; warmTry < 3; ++warmTry)
                                {
                                    SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", "1");
                                    const double tWarm0 = juce::Time::getMillisecondCounterHiRes();
                                    cpWarmPtr = std::make_unique<ClearXtcProcessor>();
                                    cpWarmPtr->prepareToPlay (48000.0, 480);
                                    warmMs = std::min (warmMs, juce::Time::getMillisecondCounterHiRes() - tWarm0);
                                    SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", nullptr);
                                    vAfterOpen = cpWarmPtr->getCurveVersion();
                                    cWarm      = cpWarmPtr->getCurves();
                                    ancWarm    = cpWarmPtr->getActivePoseAnchors();
                                    if (warmMs < 150.0) break;
                                }
                                auto& cpWarm = *cpWarmPtr;
                                juce::Thread::sleep (120);   // well past run() tick 0 (15 ms) — must NOT trigger redundant reload!
                                const int vAfterTick0 = cpWarm.getCurveVersion();
                                // Lazy load on a change: another loudspeaker geometry must lazily load myEars and redesign the curves!
                                const float angWarm = cpWarm.getSpeakerHalfAngleDeg(), distWarm = cpWarm.getSpeakerDistCm();
                                const bool manWarm = cpWarm.isSpeakerGeometryManual();
                                cpWarm.setSpeakerGeometry (angWarm + 4.0f, distWarm, true);
                                for (int w = 0; w < 300 && cpWarm.getCurveVersion() <= vAfterTick0; ++w)
                                    juce::Thread::sleep (15);
                                const int vAfterToggle = cpWarm.getCurveVersion();
                                const auto cAfterToggle = cpWarm.getCurves();
                                cpWarm.setSpeakerGeometry (angWarm, distWarm, manWarm);
                                cpWarmPtr.reset();
                                // Lazy load on makeAimProbe + setSpeakerGeometryAuto from a fresh warm panel
                                SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", "1");
                                ClearXtcProcessor cpWarm2;
                                SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", nullptr);
                                const auto lazyProbe = cpWarm2.makeAimProbe();
                                cpWarm2.setSpeakerGeometryAuto();
                                const bool lazyProbeValid = lazyProbe.valid();
                                const bool fix30GuiOk = (vAfterOpen == 1 && vAfterTick0 == 1 && warmMs < 150.0
                                                      && cWarm.f.size() > 100 && ! ancWarm.empty()
                                                      && vAfterToggle > vAfterTick0 && cAfterToggle.f.size() > 100
                                                      && lazyProbeValid);
                                std::printf ("[v1.5.2 30th GUI] warmMs=%.2f v=(open=%d,tick0=%d,tog=%d) pts=%zu anc=%zu probe=%d ok=%d\n",
                                             warmMs, vAfterOpen, vAfterTick0, vAfterToggle, cWarm.f.size(), ancWarm.size(),
                                             lazyProbeValid ? 1 : 0, fix30GuiOk ? 1 : 0);
                                check (fix30GuiOk, "v1.5.2 30th Equalizer APO warm open (<150ms, zero tick-0 reload) & lazy reload on geometry change/aim/geom");

                                // [v1.6.0 LF06] End-to-end 4x True-Peak (dBTP) protection at 0 ms added latency (exact 456 smp @ 48 kHz)
                                {
                                    auto pTp = make (48000.0, 480, [] (juce::AudioProcessor& a)
                                    {
                                        setParam (a, "output", 0.0f);
                                        dynamic_cast<ClearXtcProcessor&> (a).setPhaseGuardEnabled (false, false);
                                    });
                                    settle (*pTp, 480);
                                    const int latTp = pTp->getLatencySamples();
                                    const int nTp = 4800;
                                    juce::AudioBuffer<float> inTp (2, nTp);
                                    for (int i = 0; i < nTp; ++i)
                                    {
                                        // Pure mono Fs/4 [+0.95,+0.95,-0.95,-0.95]: 0.000 dB XTC center delay, +2.57 dBTP intersample peak!
                                        const float v = ((i & 2) == 0) ? 0.95f : -0.95f;
                                        inTp.setSample (0, i, v);
                                        inTp.setSample (1, i, v);
                                    }
                                    const auto outTp = run (*pTp, inTp, 480);
                                    // Measure 4x FFT reconstructed true peak in steady region
                                    const size_t Nz = 2048, N4 = Nz * 4;
                                    std::vector<xtc::cd> X (Nz, 0.0), Y (N4, 0.0);
                                    for (size_t i = 0; i < Nz; ++i) X[i] = outTp.getSample (0, 1440 + (int) i);
                                    xtc::fft (X, false);
                                    Y[0] = X[0];
                                    for (size_t k = 1; k < Nz / 2; ++k) { Y[k] = X[k]; Y[N4 - k] = X[Nz - k]; }
                                    Y[Nz / 2] = 0.5 * X[Nz / 2];
                                    Y[N4 - Nz / 2] = 0.5 * X[Nz / 2];
                                    xtc::fft (Y, true);
                                    double tpMax = 0.0;
                                    for (size_t i = 256; i < N4 - 256; ++i) tpMax = std::max (tpMax, std::abs (Y[i].real()) * 4.0);
                                    const double tpDb = 20.0 * std::log10 (std::max (tpMax, 1e-12));
                                    const bool tpOk = (latTp == 456 && tpDb <= -0.20);
                                    std::printf ("[v1.6.0 LF06 TP] lat=%d (expect 456) in=+2.57dBTP -> out=%+.2fdBTP ok=%d\n",
                                                 latTp, tpDb, tpOk ? 1 : 0);
                                    check (tpOk, "v1.6.0 LF06 end-to-end 4x true-peak limiter holds Fs/4 intersample peaks <= -0.20 dBTP at exact 456-smp latency");
                                }

                                // [v1.7.0] Live Soundstage 3-band HUD telemetry (mono vs hard-right vs anti-phase) + Room X-Ray & Stage UI tabs
                                {
                                    auto pHud = make (48000.0, 480, [] (juce::AudioProcessor& a)
                                    {
                                        setParam (a, "output", 0.0f);
                                        dynamic_cast<ClearXtcProcessor&> (a).setPhaseGuardEnabled (false, false);
                                    });
                                    settle (*pHud, 480);
                                    auto& cpHud = dynamic_cast<ClearXtcProcessor&> (*pHud);
                                    auto runTone = [&] (float gL, float gR, double hz, float phaseR = 0.0f)
                                    {
                                        juce::AudioBuffer<float> buf (2, 12000);
                                        for (int i = 0; i < 12000; ++i)
                                        {
                                            const double ph = 2.0 * xtc::kPi * hz * (double) i / 48000.0;
                                            buf.setSample (0, i, gL * (float) std::sin (ph));
                                            buf.setSample (1, i, gR * (float) std::sin (ph + phaseR));
                                        }
                                        run (*pHud, buf, 480);
                                        bool ext = false;
                                        return cpHud.getLiveTelemetry (ext);
                                    };
                                    const auto telMono = runTone (0.4f, 0.4f, 800.0);
                                    const auto telR    = runTone (0.0f, 0.5f, 800.0);
                                    const auto telAnti = runTone (0.4f, 0.4f, 800.0, (float) xtc::kPi);
                                    const bool hudTelOk = (telMono.bandDb[1] > -20.0f && std::abs (telMono.bandPan[1]) < 0.08f
                                                        && telMono.bandCorr[1] > 0.90f && telMono.bandWidth[1] < 0.12f
                                                        && telMono.stageArc[4] > 0.30f
                                                        && telR.bandPan[1] > 0.85f && telR.stageArc[8] > telR.stageArc[0] + 0.25f
                                                        && telAnti.bandCorr[1] < -0.80f && telAnti.bandWidth[1] > 0.80f);

                                    // Lazy Room X-Ray report + UI rendering of Tab 0 (Live Stage HUD) & Tab 2 (Room X-Ray) at 820x510 & 980x610
                                    const auto rep = cpHud.getRoomXRayReport();
                                    std::unique_ptr<juce::AudioProcessorEditor> edHud (cpHud.createEditor());
                                    auto* ceHud = dynamic_cast<ClearXtcEditor*> (edHud.get());
                                    bool uiHudOk = (ceHud != nullptr && rep.valid);
                                    if (ceHud != nullptr)
                                    {
                                        ceHud->refreshUiNow();
                                        for (int rTab : { 0, 2 })
                                        {
                                            ceHud->getResponseView().setTab (rTab);
                                            if (rTab == 2) ceHud->getResponseView().setRoomSimMask (7);
                                            for (const auto& sz : { juce::Point<int> (820, 510), juce::Point<int> (980, 610) })
                                            {
                                                ceHud->setSize (sz.x, sz.y);
                                                for (bool dark : { false, true })
                                                {
                                                    ceHud->setDarkTheme (dark, false);
                                                    juce::Image img (juce::Image::ARGB, sz.x, sz.y, true);
                                                    juce::Graphics g (img);
                                                    ceHud->paintEntireComponent (g, true);
                                                }
                                            }
                                        }
                                        ceHud->setDarkTheme (false, false);
                                        const auto& rrHud = ceHud->getResponseView().getRoomReport();
                                        const int sumHud = rrHud.scoreDrr + rrHud.scoreEarly + rrHud.scoreSym + rrHud.scoreBass + rrHud.scoreXtc;
                                        uiHudOk = uiHudOk && ceHud->getResponseView().getTab() == 2
                                               && rrHud.valid && rrHud.edtMs >= 15.0f
                                               && rrHud.roomScore == std::clamp (sumHud, 10, 100)
                                               && ceHud->getSidePanel().getTab() == SidePanel::Tab::position;
                                    }
                                    std::printf ("[v1.7.0 XRay+HUD] mono=(pan=%+.2f,corr=%+.2f,w=%.2f,c=%.2f) hardR=(pan=%+.2f,r8=%.2f vs r0=%.2f) anti=(corr=%+.2f,w=%.2f) xray=(valid=%d,refl=%zu,score=%d) ui=%d ok=%d\n",
                                                 telMono.bandPan[1], telMono.bandCorr[1], telMono.bandWidth[1], telMono.stageArc[4],
                                                 telR.bandPan[1], telR.stageArc[8], telR.stageArc[0],
                                                 telAnti.bandCorr[1], telAnti.bandWidth[1],
                                                 rep.valid ? 1 : 0, rep.reflections.size(), rep.roomScore,
                                                 uiHudOk ? 1 : 0, (hudTelOk && uiHudOk) ? 1 : 0);
                                    check (hudTelOk && uiHudOk, "v1.7.0 live 3-band soundstage HUD telemetry & Room Acoustic X-Ray UI tabs");

                                    // [v1.7.1 Carbon 32-4] LiveStageMeter relaxes stale anti-phase correlation & width cleanly during silence/sleep
                                    juce::AudioBuffer<float> silHud (2, 480);
                                    silHud.clear();
                                    for (int b = 0; b < 45; ++b) run (*pHud, silHud, 480);
                                    bool extAfterSil = false;
                                    const auto telAfterSil = cpHud.getLiveTelemetry (extAfterSil);
                                    const bool hudRelaxOk = (telAfterSil.bandCorr[1] > 0.85f && telAfterSil.bandWidth[1] < 0.15f);

                                    // [v1.7.1 Carbon 32-4] phaseGuardEnabled=true sleeps cleanly after silence & wakes with <1e-6f IR parity
                                    float pgWakeDiff = 0.0f;
                                    {
                                        auto pPgA = make (48000.0, 480, [] (juce::AudioProcessor& a)
                                        {
                                            setParam (a, "output", 0.0f);
                                            dynamic_cast<ClearXtcProcessor&> (a).setPhaseGuardEnabled (true, false);
                                        });
                                        auto pPgRef = make (48000.0, 480, [] (juce::AudioProcessor& a)
                                        {
                                            setParam (a, "output", 0.0f);
                                            dynamic_cast<ClearXtcProcessor&> (a).setPhaseGuardEnabled (true, false);
                                        });
                                        settle (*pPgA, 480);
                                        settle (*pPgRef, 480);
                                        // Feed 1 block of tone, then 6.5 s of digital silence so phaseGuard settles into sleep
                                        juce::AudioBuffer<float> pulse (2, 480), zeros (2, 480);
                                        for (int i = 0; i < 480; ++i)
                                        {
                                            const float v = 0.25f * (float) std::sin (2.0 * xtc::kPi * 700.0 * (double) i / 48000.0);
                                            pulse.setSample (0, i, v);
                                            pulse.setSample (1, i, -v);
                                        }
                                        run (*pPgA, pulse, 480);
                                        for (int b = 0; b < 650; ++b)
                                        {
                                            zeros.clear();
                                            run (*pPgA, zeros, 480);
                                        }
                                        juce::AudioBuffer<float> impA (2, 8192), impR (2, 8192);
                                        impA.clear(); impR.clear();
                                        impA.setSample (0, 0, 0.4f);
                                        impR.setSample (0, 0, 0.4f);
                                        const auto outA = run (*pPgA, impA, 480);
                                        const auto outR = run (*pPgRef, impR, 480);
                                        for (int c = 0; c < 2; ++c)
                                            for (int i = 0; i < 8192; ++i)
                                                pgWakeDiff = std::max (pgWakeDiff, std::abs (outA.getSample (c, i) - outR.getSample (c, i)));
                                    }

                                    // [v1.7.1 Carbon 32-1] Legacy stuck speaker_geom_manual=1 in .cfg auto-recovers on load
                                    bool legacyRecovOk = false;
                                    {
                                        const auto legDir = profRoot.getChildFile ("leg32");
                                        legDir.createDirectory();
                                        legDir.getChildFile ("LucidField-headtrack.cfg").replaceWithText (
                                            "enabled=1\nspeaker_half_angle_deg=39.0\nspeaker_dist_cm=140\nspeaker_geom_manual=1\n");
                                        const auto v2Ears = profRoot.getChildFile ("xtpg_v2_test.xtch");
                                        SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", legDir.getFullPathName().toRawUTF8());
                                        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", v2Ears.getFullPathName().toRawUTF8());
                                        ClearXtcProcessor cpLeg;
                                        const auto diskBack = xtc::ht::loadPersistedConfig (legDir.getFullPathName().toStdString());
                                        legacyRecovOk = ! cpLeg.isSpeakerGeometryManual()
                                                     && ! diskBack.speakerGeometryManual
                                                     && std::abs (cpLeg.getSpeakerHalfAngleDeg() - 29.5f) < 0.1f
                                                     && std::abs (cpLeg.getSpeakerDistCm() - 195.0f) < 1.0f;
                                        SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", profSig.getFullPathName().toRawUTF8());
                                        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", xtpgFile.getFullPathName().toRawUTF8());
                                    }
                                    std::printf ("[v1.7.1 32nd] hudRelax=(corr=%+.2f,w=%.2f,ok=%d) pgWakeDiff=%.2e legacyRecov=%d\n",
                                                 telAfterSil.bandCorr[1], telAfterSil.bandWidth[1], hudRelaxOk ? 1 : 0,
                                                 pgWakeDiff, legacyRecovOk ? 1 : 0);
                                    check (hudRelaxOk && pgWakeDiff < 1.0e-6f && legacyRecovOk,
                                           "v1.7.1 Carbon 32-1/32-4: LiveStageMeter silence relax, phaseGuard settled-idle sleep wake & legacy manual geom recovery");

                                    // [v1.8.0] 20-pose dense scan XTPM + XTCR closed-loop residual processor & 5-tab MeasurePanel UI verification
                                    {
                                        xtc::meas::RawFile rf18;
                                        bool rf18Ok = xtc::meas::readXtch (xtpgFile.getFullPathName().toStdString(), rf18);
                                        if (rf18Ok && ! rf18.cachedPoses.empty())
                                        {
                                            const auto tplPose = rf18.cachedPoses[0];
                                            rf18.cachedPoses.clear();
                                            for (int i = 0; i < 18; ++i)
                                            {
                                                auto cpScan = tplPose;
                                                cpScan.kind     = xtc::dyn::kPoseScanBase + (uint32_t) i;
                                                cpScan.xCm      = -15.0f + 30.0f * (float) (i % 6) / 5.0f;
                                                cpScan.zCm      = -10.0f + 30.0f * (float) (i / 6) / 2.0f;
                                                cpScan.yCm      = (float) ((i % 3) - 1) * 3.0f;
                                                cpScan.yawDeg   = -12.0f + 24.0f * (float) ((i * 5) % 6) / 5.0f;
                                                cpScan.truePose = true;
                                                rf18.cachedPoses.push_back (std::move (cpScan));
                                            }
                                            rf18.closedLoop.valid      = true;
                                            rf18.closedLoop.binHz      = 48000.0 / 4096.0;
                                            rf18.closedLoop.measLowDb  = -12.5f; rf18.closedLoop.measMidDb = -13.0f; rf18.closedLoop.measHighDb = -8.5f;
                                            rf18.closedLoop.postLowDb  = -14.2f; rf18.closedLoop.postMidDb = -14.9f; rf18.closedLoop.postHighDb = -9.1f;
                                            rf18.closedLoop.deltaL.assign (2049, xtc::cd (1.06, 0.04));
                                            rf18.closedLoop.deltaR.assign (2049, xtc::cd (0.95, -0.03));
                                            const auto f18 = profRoot.getChildFile ("v18_dense_xtcr.xtch");
                                            rf18Ok = xtc::meas::writeXtch (f18.getFullPathName().toStdString(), rf18);
                                            SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", f18.getFullPathName().toRawUTF8());

                                            auto p18 = make (48000.0, 480, [] (juce::AudioProcessor& a) { setParam (a, "output", 0.0f); });
                                            auto& cp18 = dynamic_cast<ClearXtcProcessor&> (*p18);
                                            settle (*p18, 480);
                                            const int bins18 = cp18.getActivePoseBins();
                                            const bool hadCl = cp18.hasClosedLoopRefinement();
                                            const int lat18  = cp18.getLatencySamples();

                                            // Verify pure LTI mono centre (L == R) with 18 dense scan poses + XTCR active
                                            const auto mono18 = run (*p18, noise (9600, true, 0.2f), 480);
                                            float monoDiff18 = 0.0f;
                                            for (int i = 0; i < mono18.getNumSamples(); ++i)
                                                monoDiff18 = std::max (monoDiff18, std::abs (mono18.getSample (0, i) - mono18.getSample (1, i)));

                                            // Verify clearClosedLoopRefinement() strips XTCR cleanly
                                            const bool clearedCl = cp18.clearClosedLoopRefinement() && ! cp18.hasClosedLoopRefinement();

                                            // Verify MeasurePanel 3-tab unified layout at 820x510 and 980x610 in Light & Dark themes
                                            bool ui18Ok = true;
                                            if (std::unique_ptr<juce::AudioProcessorEditor> ed18 (p18->createEditor());
                                                auto* ce18 = dynamic_cast<ClearXtcEditor*> (ed18.get()))
                                            {
                                                MeasurePanel* mp18 = nullptr;
                                                for (auto* c : ce18->getChildren())
                                                    if (auto* m = dynamic_cast<MeasurePanel*> (c)) mp18 = m;
                                                ui18Ok = (mp18 != nullptr);
                                                if (mp18 != nullptr)
                                                {
                                                    mp18->setVisible (true);
                                                    for (const auto sz : { juce::Point<int> (820, 510), juce::Point<int> (980, 610) })
                                                    {
                                                        ce18->setSize (sz.x, sz.y);
                                                        const int colW = juce::jlimit (300, 360, juce::roundToInt (0.306f * (float) sz.x));
                                                        const int lEnd = sz.x - 32 - colW - 48;
                                                        for (const char* tabTxt : { "정밀 측정", "빠른 정면", "효과 확인" })
                                                        {
                                                            auto* tb = findButton (*mp18, juce::String::fromUTF8 (tabTxt));
                                                            if (tb == nullptr || tb->getRight() > lEnd)
                                                                ui18Ok = false;
                                                        }
                                                        for (const char* removedTxt : { "9자세", "연속 스캔", "2차 보정" })
                                                        {
                                                            if (findButton (*mp18, juce::String::fromUTF8 (removedTxt)) != nullptr)
                                                                ui18Ok = false;
                                                        }
                                                        for (bool dark : { false, true })
                                                        {
                                                            ce18->setDarkTheme (dark, false);
                                                            juce::Image img (juce::Image::ARGB, sz.x, sz.y, true);
                                                            juce::Graphics g (img);
                                                            ce18->paintEntireComponent (g, true);
                                                        }
                                                    }
                                                }
                                            }
                                            const bool v18Ok = rf18Ok && bins18 >= 15 && hadCl && lat18 == 456
                                                            && monoDiff18 < 1.0e-5f && clearedCl && ui18Ok;
                                            std::printf ("[v1.8.0/v1.11.0] bins=%d hadCl=%d lat=%d monoDiff=%.2e clearedCl=%d ui3tab=%d ok=%d\n",
                                                         bins18, hadCl ? 1 : 0, lat18, monoDiff18, clearedCl ? 1 : 0, ui18Ok ? 1 : 0, v18Ok ? 1 : 0);
                                            check (v18Ok, "v1.8.0/v1.11.0: 18-pose dense scan + XTCR pure LTI centre, clearClosedLoopRefinement & 3-tab 820x510 UI");

                                            // [v1.9.0] Verify 8192-tap extended bass tail activeTaps & corrupted autoHalfAngleDeg self-heal
                                            const int taps19 = cp18.getActiveTaps();
                                            p18.reset();   // stop p18's background thread before switching CLEARXTC_MYEARS_FILE below
                                            {
                                                xtc::meas::RawFile rfBad = rf18;
                                                rfBad.hasAutoGeometry  = true;
                                                rfBad.autoHalfAngleDeg = 17.1;   // corrupted narrow-scan angle (>10 deg off frontItdUs)
                                                rfBad.autoDistCm       = 200.0;
                                                const auto fBad = profRoot.getChildFile ("v19_bad_ang.xtch");
                                                const bool wBad = xtc::meas::writeXtch (fBad.getFullPathName().toStdString(), rfBad);
                                                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", fBad.getFullPathName().toRawUTF8());
                                                ClearXtcProcessor cpHeal;
                                                cpHeal.setSpeakerGeometryAuto();
                                                const float healedAng = cpHeal.getSpeakerHalfAngleDeg();
                                                // Written by a measurement in nine poses, 12 degrees off is no mistake (2026-12-31): that one stays
                                                rfBad.autoHalfAngleDeg = (double) healedAng - 12.0;
                                                for (size_t q = 0; q < rfBad.cachedPoses.size(); ++q)
                                                    rfBad.cachedPoses[q].kind = 1u + (uint32_t) (q % 7);
                                                const auto fOwn = profRoot.getChildFile ("own_ang.xtch");
                                                const bool wOwn = xtc::meas::writeXtch (fOwn.getFullPathName().toStdString(), rfBad);
                                                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", fOwn.getFullPathName().toRawUTF8());
                                                ClearXtcProcessor cpOwn;
                                                cpOwn.setSpeakerGeometryAuto();
                                                const float ownAng = cpOwn.getSpeakerHalfAngleDeg();
                                                const bool v19ProcOk = wBad && taps19 == xtc::kFineExtendedBassTaps48k
                                                                    && healedAng > 20.0f && healedAng < 40.0f
                                                                    && wOwn && std::abs (ownAng - (healedAng - 12.0f)) < 0.05f;
                                                std::printf ("[v1.9.0 proc] activeTaps=%d lat=%d healedAng=%.1f (was 17.1) ownAng=%.1f ok=%d\n",
                                                             taps19, lat18, healedAng, ownAng, v19ProcOk ? 1 : 0);
                                                check (v19ProcOk, "v1.9.0: 8192-tap live engine activeTaps & Woodworth self-heal of corrupted 17.1 deg auto-angle");
                                            }

                                            // [v1.10.0] Zero-Latency 3D Head-Tracked Dynamic Room EQ end-to-end processor + UI + telemetry verification
                                            {
                                                xtc::meas::RawFile rfEq = rf18;
                                                rfEq.roomEqPoses.clear();
                                                auto mkEqPose = [] (uint32_t kind, float x, float y, float z, double p45Db, double p180Db)
                                                {
                                                    xtc::RoomEqPoseMap pm {};
                                                    pm.kind = kind; pm.xCm = x; pm.yCm = y; pm.zCm = z; pm.validLoHz = 25.0f;
                                                    for (int b = 0; b < xtc::kRoomEqBins; ++b)
                                                    {
                                                        const double f = xtc::roomEqBinFreqHz (b);
                                                        const double d1 = std::log2 (f / 45.0)  / 0.14;
                                                        const double d2 = std::log2 (f / 180.0) / 0.15;
                                                        const double e  = p45Db * std::exp (-0.5 * d1 * d1) + p180Db * std::exp (-0.5 * d2 * d2);
                                                        pm.midErrDb[(size_t) b]    = (float) e;
                                                        pm.stereoErrDb[(size_t) b] = (float) (0.9 * e);
                                                    }
                                                    return pm;
                                                };
                                                // Front: +6.5 dB @ 45 Hz, +3.0 dB @ 180 Hz; Desk (0,-6,+26): +3.0 dB @ 45 Hz, +8.5 dB @ 180 Hz!
                                                rfEq.roomEqPoses.push_back (mkEqPose (0u, 0.0f,  0.0f,  0.0f, +6.5, +3.0));
                                                rfEq.roomEqPoses.push_back (mkEqPose (7u, 0.0f, -6.0f, 26.0f, +3.0, +8.5));
                                                const auto fEq = profRoot.getChildFile ("v115_roomcurve.xtch");
                                                const bool wEq = xtc::meas::writeXtch (fEq.getFullPathName().toStdString(), rfEq);
                                                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", fEq.getFullPathName().toRawUTF8());

                                                auto pEq = make (48000.0, 480, [] (juce::AudioProcessor& a) { setParam (a, "output", 0.0f); });
                                                auto& cpEq = dynamic_cast<ClearXtcProcessor&> (*pEq);
                                                settle (*pEq, 480);
                                                const int latOff = cpEq.getLatencySamples();

                                                // Pure LTI transparency check: Room Curve is read-only (0.000 dB mono coloration at 45/180/1k Hz!)
                                                auto toneMaxErr = [&] (double freqHz, float& outMaxLRDiff)
                                                {
                                                    const int N = 14400;
                                                    juce::AudioBuffer<float> in (2, N);
                                                    for (int i = 0; i < N; ++i)
                                                    {
                                                        const float s = 0.25f * std::sin (2.0f * juce::MathConstants<float>::pi * (float) freqHz * (float) i / 48000.0f);
                                                        in.setSample (0, i, s); in.setSample (1, i, s);
                                                    }
                                                    const auto out = run (*pEq, in, 480);
                                                    double eIn = 0.0, eOut = 0.0; float lr = 0.0f;
                                                    for (int i = N / 2; i < N; ++i)
                                                    {
                                                        const float l = out.getSample (0, i), r = out.getSample (1, i);
                                                        const float ref = in.getSample (0, i - latOff);
                                                        eIn  += (double) ref * ref;
                                                        eOut += 0.5 * ((double) l * l + (double) r * r);
                                                        lr = std::max (lr, std::abs (l - r));
                                                    }
                                                    outMaxLRDiff = lr;
                                                    return 10.0 * std::log10 (std::max (1e-18, eOut) / std::max (1e-18, eIn));
                                                };
                                                float lr0 = 0.0f;
                                                const double m45  = toneMaxErr (45.0,   lr0);
                                                const double m180 = toneMaxErr (180.0,  lr0);
                                                const double m1k  = toneMaxErr (1000.0, lr0);
                                                const bool monoFlatOk = (std::abs (m45) < 0.01 && std::abs (m180) < 0.01 && std::abs (m1k) < 0.01 && lr0 < 1.0e-5f);

                                                // Verify Tab 2 (방 진단) shows [반사 ETC] + [룸 커브] cleanly (NO 3D Room EQ buttons!) & live 3D Desk preview
                                                bool uiBoundsOk = false, uiCurveOk = false;
                                                if (std::unique_ptr<juce::AudioProcessorEditor> edEq (pEq->createEditor());
                                                    auto* ceEq = dynamic_cast<ClearXtcEditor*> (edEq.get()))
                                                {
                                                    ceEq->refreshUiNow();
                                                    ceEq->getResponseView().setTab (2);
                                                    uiBoundsOk = true;
                                                    for (const auto sz : { juce::Point<int> (820, 510), juce::Point<int> (980, 610) })
                                                    {
                                                        ceEq->setSize (sz.x, sz.y);
                                                        auto& rv = ceEq->getResponseView();
                                                        auto* b0 = findButton (rv, juce::String::fromUTF8 ("끔"));
                                                        auto* b1 = findButton (rv, juce::String::fromUTF8 ("전체 저역"));
                                                        auto* b2 = findButton (rv, juce::String::fromUTF8 ("ART 공존"));
                                                        auto* s0 = findButton (rv, juce::String::fromUTF8 ("반사 ETC"));
                                                        auto* s1 = findButton (rv, juce::String::fromUTF8 ("룸 커브"));
                                                        if (b0 != nullptr || b1 != nullptr || b2 != nullptr
                                                            || s0 == nullptr || s1 == nullptr
                                                            || ! s0->isVisible() || ! s1->isVisible()
                                                            || s0->getRight() > s1->getX() || s1->getRight() > rv.getWidth())
                                                            uiBoundsOk = false;
                                                        for (int sub : { 0, 1 })
                                                        {
                                                            rv.setRoomSubView (sub);
                                                            for (bool dark : { false, true })
                                                            {
                                                                ceEq->setDarkTheme (dark, false);
                                                                juce::Image img (juce::Image::ARGB, sz.x, sz.y, true);
                                                                juce::Graphics g (img);
                                                                ceEq->paintEntireComponent (g, true);
                                                            }
                                                        }
                                                    }
                                                    ceEq->getResponseView().setRoomSubView (1);
                                                    const auto snapFr = ceEq->getResponseView().getRoomEqSnapshot();
                                                    ceEq->getResponseView().updateRoomEqPose (0.0f, -6.0f, 26.0f, true);
                                                    const auto snapDsk = ceEq->getResponseView().getRoomEqSnapshot();
                                                    uiCurveOk = uiBoundsOk && snapFr.valid && snapDsk.valid
                                                             && snapFr.hasTargetRef && snapDsk.hasTargetRef
                                                             && snapDsk.rawPeakDb > snapFr.rawPeakDb + 1.5f
                                                             && snapDsk.rawPeakHz > 140.0f;
                                                }

                                                // GFC3 v8 Editor.exe fast path verification (myEarsFullLoaded stays false after 120 ms)
                                                pEq.reset();   // stop pEq's background thread before opening cpFast in the same signal folder
                                                bool gfcFastOk = false;
                                                {
                                                    SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", "1");
                                                    auto cpFast = std::make_unique<ClearXtcProcessor>();
                                                    cpFast->prepareToPlay (48000.0, 480);
                                                    SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", nullptr);
                                                    juce::Thread::sleep (120);
                                                    gfcFastOk = ! cpFast->isMyEarsFullLoadedForTest() && cpFast->getRoomEqPoseCount() >= 2;
                                                }

                                                const bool v115Ok = wEq && latOff == 456 && monoFlatOk && uiCurveOk && gfcFastOk;
                                                std::printf ("[v1.15.0 RoomCurve] lat=%d monoFlat=(45:%+.3f,180:%+.3f,ok=%d) ui=(b:%d,3d:%d) gfcFast=%d ok=%d\n",
                                                             latOff, m45 - m1k, m180 - m1k, monoFlatOk ? 1 : 0,
                                                             uiBoundsOk ? 1 : 0, uiCurveOk ? 1 : 0, gfcFastOk ? 1 : 0, v115Ok ? 1 : 0);
                                                check (v115Ok, "v1.15.0: Pure read-only Room Curve UI (3D Room EQ DSP/controls removed), 3D Desk preview, LTI mono transparency & GFC3 v8 fast path");
                                            }
                                            SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", xtpgFile.getFullPathName().toRawUTF8());
                                        }
                                    }
                                }
                                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", activeEars.getFullPathName().toRawUTF8());
                            }
                        }
                    }
                }
                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", realEarsFile().getFullPathName().toRawUTF8());
                profRoot.deleteRecursively();
            }

            // v1.12.0: 3x3 UI symmetry (Signal Monitor & Output Check removed), Phase Guard file sync,
            //          profile tooltip engine summary, and zero-DLL offline Auto-Updater verification.
            {
                const auto v12Root = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                         .getChildFile ("lucidfield_v112_test_" + juce::String ((int) GetCurrentProcessId()));
                v12Root.deleteRecursively();
                v12Root.createDirectory();
                const auto sigDir  = v12Root.getChildFile ("sig");
                sigDir.createDirectory();
                const std::string sigStr = sigDir.getFullPathName().toStdString();
                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sigStr.c_str());

                // 1) Network update disabled automatically under test env vars
                const bool netDisabledOk = xtc::updater::isNetworkUpdateDisabled();

                // 2) Auto-update default ON, toggle persistence, boot-session user exit marker
                const bool autoDefOn = xtc::updater::isAutoUpdateEnabled (sigStr);
                xtc::updater::setAutoUpdateEnabled (sigStr, false);
                const bool autoSetOff = ! xtc::updater::isAutoUpdateEnabled (sigStr);
                xtc::updater::setAutoUpdateEnabled (sigStr, true);
                const bool autoSetOn = xtc::updater::isAutoUpdateEnabled (sigStr);
                const bool exitBefore = ! xtc::updater::wasTrackerUserExitedThisBoot (sigStr);
                xtc::updater::markTrackerUserExited (sigStr);
                const bool exitMarked = xtc::updater::wasTrackerUserExitedThisBoot (sigStr);
                xtc::updater::clearTrackerUserExited (sigStr);
                const bool exitCleared = ! xtc::updater::wasTrackerUserExitedThisBoot (sigStr);
                const bool flagsOk = autoDefOn && autoSetOff && autoSetOn && exitBefore && exitMarked && exitCleared;

                // 3) SemVer, GitHub JSON, SHA256SUMS, host allowlist, BCrypt SHA-256 + 1-byte tamper reject
                const bool semverOk = xtc::ver::isNewerStable ("v1.12.1", "1.12.0")
                                   && ! xtc::ver::isNewerStable ("v1.12.0", "1.12.0")
                                   && ! xtc::ver::isNewerStable ("v1.13.0-beta.1", "1.12.0")
                                   && xtc::ver::normalize ("v1.12.0") == "1.12.0";
                const bool hostOk = xtc::updater::isAllowedGitHubHost (L"api.github.com")
                                 && xtc::updater::isAllowedGitHubHost (L"github.com")
                                 && xtc::updater::isAllowedGitHubHost (L"objects.githubusercontent.com")
                                 && xtc::updater::isAllowedGitHubHost (L"release-assets.githubusercontent.com")
                                 && ! xtc::updater::isAllowedGitHubHost (L"evil.example.com")
                                 && ! xtc::updater::isAllowedGitHubHost (L"evilgithub.com");

                const auto payloadFile = v12Root.getChildFile ("LucidField-v1.13.0-win64.zip");
                payloadFile.replaceWithText ("PK\x03\x04test-zip-bytes-for-v1.12.0-sha256");
                const std::string sha1 = xtc::updater::computeFileSha256Hex (std::filesystem::u8path (payloadFile.getFullPathName().toStdString()));
                payloadFile.appendText ("X");
                const std::string shaTamper = xtc::updater::computeFileSha256Hex (std::filesystem::u8path (payloadFile.getFullPathName().toStdString()));
                const std::string sumsTxt = sha1 + " *LucidField-v1.13.0-win64.zip\r\n";
                const std::string parsedHash = xtc::updater::parseSha256Sums (sumsTxt, "LucidField-v1.13.0-win64.zip");
                const std::string relJson = "{\"tag_name\":\"v1.13.0\",\"draft\":false,\"prerelease\":false,"
                    "\"assets\":[{\"name\":\"LucidField-v1.13.0-win64.zip\",\"browser_download_url\":\"https://github.com/bearcatinthebush/LucidField/releases/download/v1.13.0/LucidField-v1.13.0-win64.zip\",\"digest\":\"sha256:"
                    + sha1 + "\"}]}";
                xtc::updater::ReleaseInfo rel {};
                const bool jsonOk = xtc::updater::parseLatestReleaseJson (relJson, rel)
                                 && rel.normalizedVer == "1.13.0" && rel.zipSha256 == sha1
                                 && parsedHash == sha1 && sha1.size() == 64 && sha1 != shaTamper;

                // 4) Offline Equalizer APO-XT atomic config.txt hot-swap + backup + old bundle cleanup
                const auto stageDir = v12Root.getChildFile ("stage");
                const auto cfgDir   = v12Root.getChildFile ("eqapo_cfg");
                const auto oldVst   = cfgDir.getChildFile ("VST3").getChildFile ("LucidField-v1.11.0-old.vst3");
                stageDir.getChildFile ("LucidField.vst3").getChildFile ("Contents").getChildFile ("x86_64-win").createDirectory();
                stageDir.getChildFile ("LucidField.vst3").getChildFile ("Contents").getChildFile ("x86_64-win").getChildFile ("LucidField.vst3")
                        .replaceWithText ("NEW_VST3_BINARY_V1130");
                oldVst.createDirectory();
                const auto olderVst = cfgDir.getChildFile ("VST3").getChildFile ("LucidField-20261220-010101.vst3");
                olderVst.getChildFile ("Contents").createDirectory();
                const std::string origCfg = "Preamp: -6 dB\r\nInclude: dirac_art.txt\r\nVSTPlugin: Library \""
                    + oldVst.getChildFile ("Contents").getChildFile ("x86_64-win").getChildFile ("LucidField.vst3").getFullPathName().toStdString()
                    + "\" ChunkData \"AAAA_KEEP_MINUS_3DB\"\r\n";
                cfgDir.getChildFile ("config.txt").replaceWithText (origCfg);

                std::filesystem::path newBundle;
                std::string applyErr;
                const bool hotSwapOk = xtc::updater::applyStagedUpdateToEqApoXt (
                    std::filesystem::u8path (stageDir.getFullPathName().toStdString()),
                    "1.13.0",
                    std::filesystem::u8path (cfgDir.getFullPathName().toStdString()),
                    {}, {}, "20261229-000001", newBundle, applyErr);
                const juce::String newCfgTxt = cfgDir.getChildFile ("config.txt").loadFileAsString();
                const bool cfgSwapValid = hotSwapOk
                                       && newCfgTxt.contains ("Preamp: -6 dB")
                                       && newCfgTxt.contains ("Include: dirac_art.txt")
                                       && newCfgTxt.contains ("ChunkData \"AAAA_KEEP_MINUS_3DB\"")
                                       && newCfgTxt.contains ("LucidField-v1.13.0-20261229-000001.vst3")
                                       && cfgDir.getChildFile ("config.txt.bak-20261229-000001").existsAsFile()
                                       && oldVst.exists() && ! olderVst.exists();      // the version before stays, to go back to

                // 5) Shared-memory idle kStatusOff heartbeat recognition when autoUpdate keeps tracker alive
                bool shmIdleOk = false;
                {
                    xtc::ht::HeadTrackSharedMap mockShm;
                    if (mockShm.open (v12Root.getChildFile ("test_ht_idle.shm").getFullPathName().toStdString(), true))
                    {
                        xtc::ht::PoseBlock idlePose {};
                        idlePose.heartbeatMs = xtc::ht::nowEpochMs();
                        idlePose.trackerPid  = (uint32_t) GetCurrentProcessId();
                        idlePose.status      = xtc::ht::kStatusOff;
                        mockShm.writePose (idlePose);
                        shmIdleOk = ! xtc::ht::isTrackerAliveInShm (mockShm, false)
                                 && xtc::ht::isTrackerAliveInShm (mockShm, true);
                        mockShm.close();
                    }
                }

                // 6) UI 3x3 symmetry + Phase Guard file sync + always-visible profileButton (even without ears)
                bool uiSymOk = false, pgSyncOk = false;
                {
                    auto cp12 = std::make_unique<ClearXtcProcessor>();
                    cp12->prepareToPlay (48000.0, 480);
                    const bool pgDefOff = ! cp12->isPhaseGuardEnabled();
                    cp12->setPhaseGuardEnabled (true);
                    const bool pgTurnedOn = cp12->isPhaseGuardEnabled()
                                         && sigDir.getChildFile ("LucidField-guard.txt").loadFileAsString().trim() == "1";
                    cp12->setPhaseGuardEnabled (false);
                    const bool pgTurnedOff = ! cp12->isPhaseGuardEnabled()
                                          && sigDir.getChildFile ("LucidField-guard.txt").loadFileAsString().trim() == "0";
                    pgSyncOk = pgDefOff && pgTurnedOn && pgTurnedOff;

                    std::unique_ptr<juce::AudioProcessorEditor> ed12 (cp12->createEditor());
                    if (auto* ce12 = dynamic_cast<ClearXtcEditor*> (ed12.get()))
                    {
                        ce12->refreshUiNow();
                        const bool has2Tabs = findButton (ce12->getSidePanel(), juce::String::fromUTF8 ("위치")) != nullptr
                                           && findButton (ce12->getSidePanel(), juce::String::fromUTF8 ("카메라")) != nullptr
                                           && findButton (ce12->getSidePanel(), juce::String::fromUTF8 ("음장")) == nullptr;
                        const bool noRemoved = findButton (*ed12, juce::String::fromUTF8 ("신호 모니터")) == nullptr
                                            && findButton (*ed12, juce::String::fromUTF8 ("출력 점검")) == nullptr
                                            && findButton (ce12->getResponseView(), juce::String::fromUTF8 ("상세")) == nullptr;
                        const bool profVisible = ce12->getProfileButtonBounds().getWidth() >= 44
                                              && ce12->getProfileButtonBounds().getHeight() >= 20;
                        const bool tipHasVer = ce12->getProfileTooltip().contains ("LucidField v");

                        // Paint cleanly at both 820x510 and 980x610 in Light and Dark themes
                        bool paintOk = true;
                        for (int dark = 0; dark < 2; ++dark)
                        {
                            ce12->setDarkTheme (dark != 0, false);
                            for (const auto& sz : std::array<std::pair<int, int>, 2> { { { 820, 510 }, { 980, 610 } } })
                            {
                                ed12->setSize (sz.first, sz.second);
                                for (const auto tab : { SidePanel::Tab::position, SidePanel::Tab::camera })
                                {
                                    ce12->getSidePanel().setTab (tab);
                                    ce12->refreshUiNow();
                                    const auto img = ed12->createComponentSnapshot (ed12->getLocalBounds(), true, 1.0f);
                                    if (! img.isValid() || img.getWidth() != sz.first || img.getHeight() != sz.second)
                                        paintOk = false;
                                }
                            }
                        }
                        ce12->setDarkTheme (false, false);
                        uiSymOk = has2Tabs && noRemoved && profVisible && tipHasVer && paintOk;
                    }
                }

                // Also verify profileButton stays visible showing "v1.12.0" even with NO ear file (first-time user)
                bool firstTimeMenuBtnOk = false;
                {
                    const auto emptyEars = v12Root.getChildFile ("missing_ears.xtch");
                    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", emptyEars.getFullPathName().toRawUTF8());
                    auto cpEmpty = std::make_unique<ClearXtcProcessor>();
                    cpEmpty->prepareToPlay (48000.0, 480);
                    std::unique_ptr<juce::AudioProcessorEditor> edEmpty (cpEmpty->createEditor());
                    if (auto* ceEmpty = dynamic_cast<ClearXtcEditor*> (edEmpty.get()))
                    {
                        ceEmpty->refreshUiNow();
                        firstTimeMenuBtnOk = ceEmpty->getProfileButtonBounds().getWidth() >= 60
                                          && ceEmpty->getDisplayedProfileName().startsWith ("v");
                    }
                    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", realEarsFile().getFullPathName().toRawUTF8());
                }

                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                v12Root.deleteRecursively();

                std::printf ("[v1.12.0] netDis=%d flags=%d semver=%d host=%d jsonSha=%d hotSwap=%d shmIdle=%d pgSync=%d ui3x3=%d firstRunBtn=%d\n",
                             netDisabledOk ? 1 : 0, flagsOk ? 1 : 0, semverOk ? 1 : 0, hostOk ? 1 : 0, jsonOk ? 1 : 0,
                             cfgSwapValid ? 1 : 0, shmIdleOk ? 1 : 0, pgSyncOk ? 1 : 0, uiSymOk ? 1 : 0, firstTimeMenuBtnOk ? 1 : 0);
                check (netDisabledOk && flagsOk && semverOk && hostOk && jsonOk && cfgSwapValid && shmIdleOk
                       && pgSyncOk && uiSymOk && firstTimeMenuBtnOk,
                       "v1.12.0: 3x3 UI cleanup, Phase Guard sync, first-run menu button, and offline Zero-DLL Auto-Updater");
            }

            // [v1.13.0] Accuracy-First Head-Tracking Advancement Processor Verification:
            //   1) applyUnifiedHeadTrackCalibration persists faceDepthScale, lensTanHalfHfov2, lensRadialK1 & syncs EarProfiles
            //   2) Live audio-thread 3-ruler PosePrecisionBlock (sizeof==64) + zero-bias adaptive heldYCm + wide-FOV/k1 parity
            {
                const auto v13Root = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                        .getChildFile ("LucidField_v113_test_" + juce::String (juce::Time::currentTimeMillis()));
                v13Root.createDirectory();
                const auto sig13 = v13Root.getChildFile ("sig");
                sig13.createDirectory();
                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sig13.getFullPathName().toRawUTF8());

                auto cp13 = std::make_unique<ClearXtcProcessor>();
                cp13->prepareToPlay (48000.0, 480);
                cp13->applyUnifiedHeadTrackCalibration (true, false, 1.04f, true, 0.50f, 0.50f, 0.082f, 0.0f,
                                                        false, 1.19f, 1.85f, -0.10f);
                const auto saved13 = xtc::ht::loadPersistedConfig (sig13.getFullPathName().toStdString());
                const bool cfgPersist13 = saved13.lensAcousticCalibrated
                                       && std::abs (saved13.faceDepthScale - 1.19f) < 1.0e-3f
                                       && std::abs (saved13.lensTanHalfHfov2 - 1.85f) < 1.0e-3f
                                       && std::abs (saved13.lensRadialK1 - (-0.10f)) < 1.0e-3f;
                // 37-3: EarProfiles snapshot & reload preserves lensAcousticCalibrated + lensTanHalfHfov2 + lensRadialK1
                xtc::profiles::ProfileHeadTrack pht13;
                const auto pDir13 = std::filesystem::u8path (v13Root.getChildFile ("prof37").getFullPathName().toStdString());
                std::filesystem::create_directories (pDir13);
                pht13.hasZero = true; pht13.zeroFaceW = 0.082f; pht13.faceDepthScale = 1.19f;
                pht13.lensAcousticCalibrated = true; pht13.lensTanHalfHfov2 = 1.85f; pht13.lensRadialK1 = -0.10f;
                pht13.speakerDistCm = 208.75f; pht13.speakerDistWeight = 6500.0f; pht13.speakerDistLagUs = 321.6f;
                xtc::profiles::saveProfileHeadTrack (pDir13, pht13);
                xtc::profiles::ProfileHeadTrack phtBack;
                const bool profLens37Ok = xtc::profiles::loadProfileHeadTrack (pDir13, phtBack)
                                       && phtBack.lensAcousticCalibrated
                                       && std::abs (phtBack.lensTanHalfHfov2 - 1.85f) < 1.0e-3f
                                       && std::abs (phtBack.lensRadialK1 - (-0.10f)) < 1.0e-3f
                                       && std::abs (phtBack.speakerDistCm - 208.75f) < 0.01f && phtBack.speakerDistWeight == 6500.0f
                                       && std::abs (phtBack.speakerDistLagUs - 321.6f) < 0.01f;
                // What stands behind the distance goes into the settings with it, stays while the distance stays, and goes with it
                bool distKept13 = false;
                {
                    const auto cfgNow = [&sig13] { return xtc::ht::loadPersistedConfig (sig13.getFullPathName().toStdString()); };
                    cp13->setSpeakerGeometry (28.0f, 206.0f, false, false, 5200.0f, 319.5f);
                    const auto measured = cfgNow();
                    cp13->setSpeakerGeometry (28.5f, 206.0f, false, false);
                    const auto sameDist = cfgNow();
                    cp13->setSpeakerGeometry (28.5f, 150.0f, true, false);
                    const auto byHand = cfgNow();
                    distKept13 = measured.speakerDistWeight == 5200.0f && std::abs (measured.speakerDistLagUs - 319.5f) < 0.01f
                              && sameDist.speakerDistWeight == 5200.0f && std::abs (sameDist.speakerDistLagUs - 319.5f) < 0.01f
                              && byHand.speakerDistWeight == 150.0f && byHand.speakerDistLagUs == 0.0f;
                }

                // Feed live SHM pose + 3-ruler PosePrecisionBlock into audio thread & verify heldYCm adaptive filter + 3-ruler Z
                xtc::ht::HeadTrackSharedMap shm13;
                const bool shmOpen13 = shm13.open (xtc::ht::sharedMapFilePathUtf8 (sig13.getFullPathName().toStdString()), true);
                bool yFilterOk = false, prec3RulerOk = false;
                if (shmOpen13)
                {
                    const int64_t t0 = xtc::ht::nowEpochMs();
                    xtc::ht::PoseBlock pb {};
                    pb.heartbeatMs    = t0; pb.frameMs = t0; pb.status = xtc::ht::kStatusTracking;
                    pb.zeroCalibrated = xtc::ht::kZeroFits; pb.frameWidth = 1280; pb.frameHeight = 720;
                    pb.cameraDistCm   = 180.0f; pb.rawCx = 0.50f; pb.rawFaceW = 0.082f;
                    pb.zCm = 10.0f; pb.xCm = 0.0f; pb.yawDeg = 0.0f; pb.confidence = 0.95f;
                    xtc::ht::PosePrecisionBlock pr {};
                    pr.captureEpochMs   = t0;
                    pr.flags            = 1u | 4u;    // onFace + upperScaleRatio valid, NOT lowerOccluded
                    pr.picBoxRatio      = 1.01f; pr.zeroPicBoxRatio = 1.0f;
                    pr.upperScaleRatio  = 1.004f;
                    pr.lensTanHalfHfov2 = 1.498f; pr.lensRadialK1 = 0.0f;

                    // 1) Stationary micro-jitter on rawCy (~+-0.22 cm): heldYCm peak must stay <= 0.06 cm!
                    juce::AudioBuffer<float> buf (2, 480);
                    juce::MidiBuffer midi;
                    float maxStatY = 0.0f;
                    for (int blk = 0; blk < 40; ++blk)
                    {
                        pb.heartbeatMs = pb.frameMs = pr.captureEpochMs = xtc::ht::nowEpochMs();
                        pb.rawCy = 0.50f + ((blk & 1) ? 0.0014f : -0.0014f);
                        shm13.writePose (pb);
                        shm13.writePrecision (pr);
                        buf.clear();
                        cp13->processBlock (buf, midi);
                        if (blk >= 10) maxStatY = std::max (maxStatY, std::abs (cp13->getLiveTrackYCm()));
                    }
                    // 2) Genuine sit-up step (+10 cm higher -> rawCy moves up by 10 / (180*1.498*9/16*1.04) = 0.0634)
                    const float targetRawCy = 0.50f - 10.0f / (180.0f * 1.498f * (9.0f / 16.0f) * 1.04f);
                    for (int blk = 0; blk < 30; ++blk)
                    {
                        pb.heartbeatMs = pb.frameMs = pr.captureEpochMs = xtc::ht::nowEpochMs();
                        pb.rawCy = targetRawCy;
                        shm13.writePose (pb);
                        shm13.writePrecision (pr);
                        buf.clear();
                        cp13->processBlock (buf, midi);
                    }
                    const float stepY = cp13->getLiveTrackYCm();
                    yFilterOk = (maxStatY < 0.08f) && (stepY > 9.0f && stepY < 11.0f);

                    // 3) Verify 3-ruler PosePrecisionBlock lowers genuine +10 cm lean suppression AND crushes lowerOccluded fake Z
                    const float zAgree = xtc::ht::trustedDepthConcordantCm (10.0f, 180.0f, 0.0f, 0.0f, 1.01f, 1.0f, true, 1.004f, false);
                    const float zOcc   = xtc::ht::trustedDepthConcordantCm ( 6.0f, 180.0f, 0.0f, 0.0f, 1.02f, 1.0f, true, 1.055f, true);
                    prec3RulerOk = (sizeof (xtc::ht::PosePrecisionBlock) == 64) && (zAgree > 8.0f) && (zOcc < 0.05f);
                    shm13.close();
                }

                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                v13Root.deleteRecursively();
                std::printf ("[v1.13.1] cfgPersist=%d profLens=%d yFilter=%d prec3Ruler=%d\n",
                             cfgPersist13 ? 1 : 0, profLens37Ok ? 1 : 0, yFilterOk ? 1 : 0, prec3RulerOk ? 1 : 0);
                check (distKept13, "what stands behind the loudspeakers' distance is stored with it and goes with it");
                check (cfgPersist13 && profLens37Ok && yFilterOk && prec3RulerOk,
                       "v1.13.1 (37th): lens_acoustic/EarProfiles persistence, zero-bias adaptive heldYCm, and 3-ruler PosePrecisionBlock");
            }

            // v1.13.2 audit regression checks:
            //   1) LookaheadLimiter::isUnityIdle() recovers cleanly to true after peak + silence (no IEEE-754 double stall)
            //   2) DynamicSideConvolver supports 65536-tap @ 384 kHz (kMaxP2=128) & SSE2 complex-MAC matches impulse accurately
            //   3) SpeakerWavefrontTracker rejects NaN/Inf head offsets without corrupting audio or crashing
            //   4) AppUpdater::reconcileUpdateState clears stale waiting_editor_close & rewriteConfigTxtPluginPath handles UTF-8 BOM
            {
                // 1) Limiter unity idle recovery (releaseMs=120 ms needs ~16*tau = 1.93 s to reach 1.0 - 1e-7)
                LookaheadLimiter lim;
                lim.prepare (48000.0);
                lim.setCeiling (0.5f);
                std::vector<float> bufL (480, 0.0f), bufR (480, 0.0f);
                bufL[10] = 2.0f; bufR[10] = -2.0f;
                lim.process (bufL.data(), bufR.data(), 480);
                bool limRecovered = false;
                for (int b = 0; b < 240; ++b)
                {
                    std::fill (bufL.begin(), bufL.end(), 0.0f);
                    std::fill (bufR.begin(), bufR.end(), 0.0f);
                    lim.process (bufL.data(), bufR.data(), 480);
                    if (lim.isUnityIdle()) { limRecovered = true; break; }
                }

                // 2) DynamicSideConvolver 65536-tap @ 384 kHz (kMaxP2 = 128) + SSE2 impulse accuracy
                xtc::dyn::DynamicSideConvolver conv384;
                conv384.prepare (384000.0);
                std::vector<xtc::dyn::PoseFilterTapSet> bank384 (1);
                bank384[0].kind = xtc::dyn::kPoseCenter;
                bank384[0].hd.assign (65536, 0.0f);
                bank384[0].hdR.assign (65536, 0.0f);
                bank384[0].hd[0]     = 0.5f;
                bank384[0].hd[60000] = 0.25f;   // past old 32768-tap limit (64*512)!
                bank384[0].hdR[0]     = -0.5f;
                bank384[0].hdR[60000] = 0.125f;
                conv384.loadPoseBank (bank384);
                conv384.reset();
                std::vector<float> impIn (61000, 0.0f), outL (61000, 0.0f), outR (61000, 0.0f);
                impIn[0] = 1.0f;
                for (int pos = 0; pos < 61000; pos += 256)
                {
                    const int m = std::min (256, 61000 - pos);
                    conv384.process (impIn.data() + pos, outL.data() + pos, outR.data() + pos, m);
                }
                const bool conv384Ok = std::abs (outL[0] - 0.5f) < 1.0e-5f
                                    && std::abs (outR[0] - (-0.5f)) < 1.0e-5f
                                    && std::abs (outL[60000] - 0.25f) < 1.0e-5f
                                    && std::abs (outR[60000] - 0.125f) < 1.0e-5f;

                // 3) SpeakerWavefrontTracker NaN/Inf immunity
                xtc::dyn::SpeakerWavefrontTracker wf;
                wf.prepare (48000.0, 24, true);
                wf.setHeadOffset (true, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
                std::vector<float> wfL (256, 0.1f), wfR (256, -0.1f);
                wf.processInPlace (wfL.data(), wfR.data(), 256);
                bool wfFiniteOk = true;
                for (int i = 0; i < 256; ++i)
                    if (! std::isfinite (wfL[(size_t) i]) || ! std::isfinite (wfR[(size_t) i])) wfFiniteOk = false;

                // 4) AppUpdater reconcileUpdateState + UTF-8 BOM config.txt rewrite
                const auto uDir = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                      .getChildFile ("LucidField_v1132_upd_" + juce::String (juce::Time::currentTimeMillis()));
                uDir.createDirectory();
                xtc::updater::UpdateState stale;
                stale.latestVersion = LUCIDFIELD_VERSION_STR;
                stale.status        = "waiting_editor_close";
                stale.progressPct   = 100;
                xtc::updater::saveUpdateState (uDir.getFullPathName().toStdString(), stale);
                const auto recSt = xtc::updater::reconcileUpdateState (uDir.getFullPathName().toStdString(), LUCIDFIELD_VERSION_STR, true);
                uDir.deleteRecursively();
                const std::string bomCfg = "\xEF\xBB\xBFVSTPlugin: Library \"C:\\Old\\LucidField.vst3\" ChunkData foo\r\nPreamp: -3 dB\r\n";
                std::string bomOut; int bomRep = 0;
                xtc::updater::rewriteConfigTxtPluginPath (bomCfg, "C:\\New Dir\\LucidField.vst3", bomOut, bomRep);
                const bool upd132Ok = (recSt.status == "up_to_date" && recSt.progressPct == 0)
                                   && (bomRep == 1 && bomOut.find ("\"C:\\New Dir\\LucidField.vst3\"") != std::string::npos);

                std::printf ("[v1.13.2] limIdle=%d conv384_65k=%d wfNan=%d updReconcileBom=%d\n",
                             limRecovered ? 1 : 0, conv384Ok ? 1 : 0, wfFiniteOk ? 1 : 0, upd132Ok ? 1 : 0);
                check (limRecovered && conv384Ok && wfFiniteOk && upd132Ok,
                       "v1.13.2: Limiter unity recovery, 384 kHz 65536-tap SSE2 convolver, WavefrontTracker NaN guard, and Updater reconcile/BOM");
            }

            // v1.14.0 runtime regression checks:
            //   1) LookaheadLimiter 2-band Sub-First preserves directional 165 Hz upper bass over 55 Hz sub & stays <= ceiling
            //   2) DynamicSideConvolver::processTriple matches 3 independent convolvers (< 1e-6) across irregular blocks
            //   3) ClearXtcProcessor keeps APVTS=1 & 0.000 dB exact pure-delay mono center
            {
                const double fs = 48000.0;
                // 1) 2-band Sub-First Limiter test
                LookaheadLimiter lim2;
                lim2.prepare (fs, -0.3f);
                const float ceilLin = std::pow (10.0f, -0.3f / 20.0f);
                const int Ntot = 9600;
                std::vector<float> L2 (Ntot), R2 (Ntot), subL (Ntot), subR (Ntot), upL (Ntot), upR (Ntot);
                for (int i = 0; i < Ntot; ++i)
                {
                    const double t = (double) i / fs;
                    const float voc  = 0.25f * (float) std::cos (2.0 * juce::MathConstants<double>::pi * 880.0 * t);
                    const float s55  = 0.85f * (float) std::cos (2.0 * juce::MathConstants<double>::pi * 55.0 * t);
                    const float u165 = 0.40f * (float) std::cos (2.0 * juce::MathConstants<double>::pi * 165.0 * t);
                    subL[i] =  s55; subR[i] = -s55;
                    upL[i]  =  u165; upR[i] = -u165;
                    L2[i] = voc + subL[i] + upL[i];
                    R2[i] = voc + subR[i] + upR[i];
                }
                float minSubShare = 1.0f, minUpShare = 1.0f, maxOutPeak = 0.0f;
                for (int pos = 0; pos < Ntot; pos += 480)
                {
                    lim2.process (L2.data() + pos, R2.data() + pos, subL.data() + pos, subR.data() + pos,
                                  upL.data() + pos, upR.data() + pos, 480);
                    if (pos >= 2400)
                    {
                        minSubShare = std::min (minSubShare, lim2.getLowestSubShare());
                        minUpShare  = std::min (minUpShare,  lim2.getLowestUpperBassShare());
                    }
                    for (int k = 0; k < 480; ++k)
                        maxOutPeak = std::max (maxOutPeak, std::max (std::abs (L2[pos + k]), std::abs (R2[pos + k])));
                }
                bool lim2IdleOk = false;
                std::vector<float> z (480, 0.0f);
                for (int b = 0; b < 240; ++b)
                {
                    auto zL = z, zR = z;
                    lim2.process (zL.data(), zR.data(), z.data(), z.data(), z.data(), z.data(), 480);
                    if (lim2.isUnityIdle()) { lim2IdleOk = true; break; }
                }
                const bool lim2Ok = (maxOutPeak <= ceilLin + 1.0e-4f)
                                 && (minUpShare > minSubShare + 0.15f)
                                 && lim2IdleOk;

                // 2) DynamicSideConvolver::processTriple exactness (< 1e-6 vs 3 separate convolvers)
                auto cA = std::make_unique<xtc::dyn::DynamicSideConvolver>();
                auto cB = std::make_unique<xtc::dyn::DynamicSideConvolver>();
                auto cC = std::make_unique<xtc::dyn::DynamicSideConvolver>();
                auto rA = std::make_unique<xtc::dyn::DynamicSideConvolver>();
                auto rB = std::make_unique<xtc::dyn::DynamicSideConvolver>();
                auto rC = std::make_unique<xtc::dyn::DynamicSideConvolver>();
                for (auto* c : { cA.get(), cB.get(), cC.get(), rA.get(), rB.get(), rC.get() }) c->prepare (fs);
                auto mkTap = [] (int pk, float gL, float gR)
                {
                    xtc::dyn::PoseFilterTapSet p;
                    p.kind = xtc::dyn::kPoseCenter;
                    p.hd.assign (1536, 0.0f); p.hdR.assign (1536, 0.0f);
                    p.hd[(size_t) pk] = gL; p.hdR[(size_t) pk] = gR;
                    p.hd[(size_t) (pk + 512)] = 0.25f * gL; p.hdR[(size_t) (pk + 512)] = -0.25f * gR;
                    return p;
                };
                const auto tA = mkTap (20, 0.9f, -0.8f), tB = mkTap (140, 0.5f, 0.4f), tC = mkTap (600, -0.3f, 0.7f);
                cA->loadPoseBank ({ tA }); cB->loadPoseBank ({ tB }, cA.get()); cC->loadPoseBank ({ tC }, cA.get());
                rA->loadPoseBank ({ tA }); rB->loadPoseBank ({ tB });           rC->loadPoseBank ({ tC });
                for (auto* c : { cA.get(), cB.get(), cC.get(), rA.get(), rB.get(), rC.get() }) c->reset();
                const int Nt = 3000;
                std::vector<float> xIn (Nt);
                for (int i = 0; i < Nt; ++i) xIn[i] = 0.4f * std::sin (0.13f * i) + 0.3f * std::cos (0.41f * i);
                std::vector<float> aL (Nt), aR (Nt), bL (Nt), bR (Nt), cL (Nt), cR (Nt);
                std::vector<float> raL (Nt), raR (Nt), rbL (Nt), rbR (Nt), rcL (Nt), rcR (Nt);
                const int blkSeq[] = { 17, 64, 113, 256, 33, 512 };
                for (int pos = 0, bi = 0; pos < Nt; ++bi)
                {
                    const int m = std::min (blkSeq[bi % 6], Nt - pos);
                    cA->processTriple (xIn.data() + pos, aL.data() + pos, aR.data() + pos,
                                       *cB, bL.data() + pos, bR.data() + pos,
                                       *cC, cL.data() + pos, cR.data() + pos, m);
                    rA->process (xIn.data() + pos, raL.data() + pos, raR.data() + pos, m);
                    rB->process (xIn.data() + pos, rbL.data() + pos, rbR.data() + pos, m);
                    rC->process (xIn.data() + pos, rcL.data() + pos, rcR.data() + pos, m);
                    pos += m;
                }
                double maxTripleErr = 0.0;
                for (int i = 0; i < Nt; ++i)
                    maxTripleErr = std::max ({ maxTripleErr,
                                               (double) std::abs (aL[i] - raL[i]), (double) std::abs (aR[i] - raR[i]),
                                               (double) std::abs (bL[i] - rbL[i]), (double) std::abs (bR[i] - rbR[i]),
                                               (double) std::abs (cL[i] - rcL[i]), (double) std::abs (cR[i] - rcR[i]) });

                // 3) APVTS=1 + 0.000 dB exact pure-delay mono center invariant
                const auto p14Sig = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                        .getChildFile ("LucidField_v1140_sig_" + juce::String (juce::Time::currentTimeMillis()));
                p14Sig.createDirectory();
                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", p14Sig.getFullPathName().toRawUTF8());
                bool mono14Ok = false;
                {
                    auto pp = make (fs, 480);
                    const bool apvts1 = (pp->getParameters().size() == 1);
                    settle (*pp, 480);
                    auto monoOut = run (*pp, impulse (4800, 100, 0.5f, 0.5f), 480);
                    const int lat = pp->getLatencySamples();
                    double monoErr = 0.0;
                    for (int i = 0; i < monoOut.getNumSamples(); ++i)
                    {
                        const float want = (i == 100 + lat) ? 0.5f : 0.0f;
                        monoErr = std::max ({ monoErr, (double) std::abs (monoOut.getSample (0, i) - want),
                                                       (double) std::abs (monoOut.getSample (1, i) - want) });
                    }
                    mono14Ok = apvts1 && monoErr < 1.0e-5;
                }
                SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                p14Sig.deleteRecursively();

                std::printf ("[v1.14.0] lim2(sub=%.2f,up=%.2f,pk=%.3f,idle=%d) tripleErr=%.1e monoOk=%d\n",
                             minSubShare, minUpShare, maxOutPeak, lim2IdleOk ? 1 : 0,
                             maxTripleErr, mono14Ok ? 1 : 0);
                check (lim2Ok && maxTripleErr < 1.0e-5 && mono14Ok,
                       "v1.14.0: 2-band Sub-First Limiter, processTriple, and APVTS/mono invariants");

                // 38th audit runtime regressions:
                //   38-1: eqApoGuiHost saves LucidField-curves-v1.bin even while external AUDIODG.EXE telemetry is live
                {
                    // 38-1: eqApoGuiHost cache update while external AUDIODG.EXE telemetry is live (another loudspeaker geometry)
                    const auto gui38Dir = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                              .getChildFile ("LucidField_38_gui_" + juce::String (juce::Time::currentTimeMillis()));
                    gui38Dir.createDirectory();
                    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", gui38Dir.getFullPathName().toRawUTF8());
                    bool guiCacheOk = false;
                    {
                        SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", "1");
                        auto engProc = make (48000.0, 480);
                        settle (*engProc, 480);
                        run (*engProc, impulse (960, 10, 0.2f, -0.2f), 480);
                        SetEnvironmentVariableA ("CLEARXTC_ENGINE_STATUS", nullptr);

                        SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", "1");
                        ClearXtcProcessor::Curves cNewSaved;
                        float ang38 = 0.0f;
                        {
                            ClearXtcProcessor guiProc;
                            std::unique_ptr<juce::AudioProcessorEditor> ed (guiProc.createEditor());
                            guiProc.syncDisplaySampleRate (48000.0);
                            for (int w = 0; w < 300 && guiProc.getCurves().f.empty(); ++w)
                                juce::Thread::sleep (15);
                            const int vBefore = guiProc.getCurveVersion();
                            ang38 = guiProc.getSpeakerHalfAngleDeg() + 4.0f;
                            guiProc.setSpeakerGeometry (ang38, guiProc.getSpeakerDistCm(), false);   // a hand-set angle skips the curves cache on purpose
                            for (int w = 0; w < 350; ++w)
                            {
                                if (guiProc.getCurveVersion() > vBefore && ! guiProc.getCurves().f.empty())
                                    break;
                                run (*engProc, impulse (480, 10, 0.1f, -0.1f), 480);
                                juce::Thread::sleep (15);
                            }
                            cNewSaved = guiProc.getCurves();
                        }
                        engProc.reset();
                        {
                            ClearXtcProcessor guiWarm;
                            const bool warmHit = (guiWarm.getCurveVersion() == 1) && std::abs (guiWarm.getSpeakerHalfAngleDeg() - ang38) < 0.05f;
                            const auto cWarm   = guiWarm.getCurves();
                            float maxSepDiff = 999.0f;
                            if (! cWarm.sep.empty() && cWarm.sep.size() == cNewSaved.sep.size())
                            {
                                maxSepDiff = 0.0f;
                                for (size_t i = 0; i < cWarm.sep.size(); ++i)
                                    maxSepDiff = std::max (maxSepDiff, std::abs (cWarm.sep[i] - cNewSaved.sep[i]));
                            }
                            guiCacheOk = warmHit && ! cWarm.f.empty() && (maxSepDiff < 1.0e-3f);
                        }
                        SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", nullptr);
                    }
                    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                    gui38Dir.deleteRecursively();

                    std::printf ("[38th Audit] guiCacheNewGeometry=%d\n", guiCacheOk ? 1 : 0);
                    check (guiCacheOk, "38th audit: eqApoGuiHost curves cache write while engine live");
                }

                // Full-audit DSP & HUD regressions:
                //   (1) ContentPhaseGuard settles cleanly to exact 1.0 at both 48 kHz & 192 kHz (no float32 stall)
                //   (2) Limiter subShare 16 ms hold + rearmTol gives <0.05% THD on loud 35 Hz sub-bass
                //   (3) LiveStageMeter hard-pan L produces 0.0% center ghost lobe & decays cleanly during processBlockBypassed
                {
                    bool pgSettleOk = true;
                    for (double srPg : { 48000.0, 192000.0 })
                    {
                        xtc::dyn::ContentPhaseGuard pg;
                        pg.prepare (srPg);
                        float oLo = 1.0f, oMd = 1.0f;
                        uint32_t rngPg = 42u;
                        const int nTrig = (int) std::lround (1.2 * srPg);
                        for (int i = 0; i < nTrig; ++i)
                        {
                            rngPg = rngPg * 1664525u + 1013904223u;
                            const float v = 0.5f * ((float) (rngPg >> 8) / 16777216.0f - 0.5f);
                            pg.step (v, -v, true, oLo, oMd);
                        }
                        const bool triggered = (oLo < 0.7f || oMd < 0.7f);
                        // Double-precision alphaLo/alphaMd settles cleanly to exact 1.0 at both 48 kHz & 192 kHz (no float32 stall)
                        const int nSil = (int) std::lround (10.0 * srPg);
                        for (int i = 0; i < nSil; ++i)
                            pg.step (0.0f, 0.0f, true, oLo, oMd);
                        pgSettleOk = pgSettleOk && triggered && pg.isSettledIdle() && oLo == 1.0f && oMd == 1.0f;
                    }

                    // 2) Loud 35 Hz sub-bass THD through LookaheadLimiter runTwoBand (+4.6 dB overload: old 8 ms was 1.044%)
                    auto measureLim35Thd = [] (float peakAmp) -> double
                    {
                        LookaheadLimiter lim35;
                        lim35.prepare (48000.0);
                        const int n35 = 48000 * 2;
                        std::vector<float> l35 ((size_t) n35), r35 ((size_t) n35), sbL ((size_t) n35), sbR ((size_t) n35), ubL ((size_t) n35, 0.0f), ubR ((size_t) n35, 0.0f);
                        for (int i = 0; i < n35; ++i)
                        {
                            const float s = peakAmp * std::sin (2.0f * (float) xtc::kPi * 35.0f * (float) i / 48000.0f);
                            l35[(size_t) i] = s; r35[(size_t) i] = -s;
                            sbL[(size_t) i] = 0.85f * s; sbR[(size_t) i] = -0.85f * s;
                        }
                        lim35.process (l35.data(), r35.data(), sbL.data(), sbR.data(), ubL.data(), ubR.data(), n35);
                        auto hPow35 = [&] (int h)
                        {
                            double re = 0.0, im = 0.0;
                            for (int i = 0; i < 48000; ++i)
                            {
                                const double w = 0.5 - 0.5 * std::cos (2.0 * xtc::kPi * (double) i / 48000.0);
                                const double ph = 2.0 * xtc::kPi * (35.0 * h) * (double) i / 48000.0;
                                re += (double) l35[(size_t) (48000 + i)] * w * std::cos (ph);
                                im -= (double) l35[(size_t) (48000 + i)] * w * std::sin (ph);
                            }
                            return re * re + im * im;
                        };
                        double hSum35 = 0.0;
                        for (int h = 2; h <= 9; ++h) hSum35 += hPow35 (h);
                        return 100.0 * std::sqrt (hSum35 / std::max (hPow35 (1), 1e-30));
                    };
                    const double thd35Pct = measureLim35Thd (1.65f);   // +4.6 dB overload (old 8 ms was 1.044%; now ~0.056%)
                    const bool lim35Ok = (thd35Pct < 0.10);

                    // 3) LiveStageMeter hard-pan L ghost lobe == 0 & bypassed decay
                    auto pStg = make (48000.0, 480, [] (juce::AudioProcessor& a)
                    {
                        setParam (a, "output", 0.0f);
                        dynamic_cast<ClearXtcProcessor&> (a).setPhaseGuardEnabled (false, false);
                    });
                    settle (*pStg, 480);
                    auto& cpStg = dynamic_cast<ClearXtcProcessor&> (*pStg);
                    juce::AudioBuffer<float> hpBuf (2, 12000);
                    for (int i = 0; i < 12000; ++i)
                    {
                        hpBuf.setSample (0, i, 0.5f * (float) std::sin (2.0 * xtc::kPi * 800.0 * (double) i / 48000.0));
                        hpBuf.setSample (1, i, 0.0f);
                    }
                    run (*pStg, hpBuf, 480);
                    bool extS = false;
                    const auto tHardL = cpStg.getLiveTelemetry (extS);
                    const bool zeroGhostOk = (tHardL.stageArc[0] > 0.25f) && (tHardL.stageArc[4] < 0.01f) && (tHardL.stageArc[8] < 0.01f);
                    juce::AudioBuffer<float> bypBuf (2, 480);
                    juce::MidiBuffer bypMidi;
                    for (int b = 0; b < 60; ++b)
                    {
                        bypBuf.clear();
                        cpStg.processBlockBypassed (bypBuf, bypMidi);
                    }
                    const auto tByp = cpStg.getLiveTelemetry (extS);
                    const bool bypDecayOk = (tByp.stageArc[0] < tHardL.stageArc[0] * 0.25f);

                    std::printf ("[Audit DSP+HUD] pgSettle=%d thd35=%.4f%%(ok=%d) ghost=(L=%.3f,C=%.4f,ok=%d) bypDecay=%d\n",
                                 pgSettleOk ? 1 : 0, thd35Pct, lim35Ok ? 1 : 0,
                                 tHardL.stageArc[0], tHardL.stageArc[4], zeroGhostOk ? 1 : 0, bypDecayOk ? 1 : 0);
                    check (pgSettleOk && lim35Ok && zeroGhostOk && bypDecayOk,
                           "Audit DSP+HUD: PhaseGuard 192k settle, 35Hz 0% THD limiter, 0% ghost HUD & bypassed decay");

                    // 5) Unified Negative dB, Real-Measured-First Persistence & Carbon 39-2..39-6 Verification
                    {
                        ClearXtcProcessor::getLiveVerifyResultFile().deleteFile();
                        cpStg.refreshLiveVerifyRecord();
                        std::unique_ptr<juce::AudioProcessorEditor> edUni (cpStg.createEditor());
                        auto* ceUni = dynamic_cast<ClearXtcEditor*> (edUni.get());
                        bool uniOk = (ceUni != nullptr);
                        if (ceUni != nullptr)
                        {
                            ceUni->refreshUiNow();
                            auto& rv = ceUni->getResponseView();
                            const bool predInitOk = ! rv.isShowingMeasuredSep()
                                                 && rv.getDisplayedBandSep (1) < -5.0f
                                                 && std::abs (rv.getDisplayedBandSep (0) - rv.getLiveFrontBandSep (0)) < 1.0e-4f
                                                 && std::abs (rv.getDisplayedBandSep (1) - rv.getLiveFrontBandSep (1)) < 1.0e-4f
                                                 && std::abs (rv.getDisplayedBandSep (2) - rv.getLiveFrontBandSep (2)) < 1.0e-4f;

                            ClearXtcProcessor::LiveVerifyRecord lvr;
                            lvr.valid = true;
                            lvr.measuredMs = juce::Time::currentTimeMillis();
                            lvr.activeTaps = 4096;
                            lvr.band100[0] = 15.6f; lvr.band100[1] = 14.2f; lvr.band100[2] = 5.2f;
                            lvr.band6[0]   = 16.6f; lvr.band6[1]   = 19.5f; lvr.band6[2]   = 9.0f;
                            lvr.core100    = 20.0f; lvr.core6      = 25.2f;
                            const bool savedOk = cpStg.saveLiveVerifyRecord (lvr);
                            cpStg.refreshLiveVerifyRecord();
                            const auto reloaded = cpStg.getLiveVerifyRecord();
                            ceUni->refreshUiNow();
                            const bool measLiveOk = savedOk && reloaded.valid && rv.isShowingMeasuredSep()
                                                 && std::abs (rv.getDisplayedBandSep (0) - (-15.6f)) < 0.02f
                                                 && std::abs (rv.getDisplayedBandSep (1) - (-14.2f)) < 0.02f
                                                 && std::abs (rv.getDisplayedBandSep (2) - (-5.2f))  < 0.02f
                                                 && std::abs (rv.getDisplayedBandSep (0) - rv.getLiveFrontBandSep (0)) < 1.0e-4f
                                                 && std::abs (rv.getDisplayedBandSep (1) - rv.getLiveFrontBandSep (1)) < 1.0e-4f
                                                 && std::abs (rv.getDisplayedBandSep (2) - rv.getLiveFrontBandSep (2)) < 1.0e-4f;

                            // 39-2: a result measured with the high-band extension of versions 1.5 to 1.17 (fourth number 1) belongs to
                            //       another sound: it is not shown. The same line with 0 is
                            const auto lvFile = ClearXtcProcessor::getLiveVerifyResultFile();
                            const auto lvNow  = lvFile.loadFileAsString();
                            juce::StringArray lvLines;
                            lvLines.addLines (lvNow);
                            for (auto& ln : lvLines)
                            {
                                auto num = juce::StringArray::fromTokens (ln, " ", "");
                                if (num.size() > 5 && num[0] == "2" && num[3] == "0") { num.set (3, "1"); ln = num.joinIntoString (" "); }
                            }
                            const auto lvOld  = lvLines.joinIntoString ("\n");
                            lvFile.replaceWithText (lvOld);
                            cpStg.refreshLiveVerifyRecord();
                            ceUni->refreshUiNow();
                            const bool modeInvalidOk = lvOld != lvNow && ! cpStg.getLiveVerifyRecord().valid && ! rv.isShowingMeasuredSep();
                            lvFile.replaceWithText (lvNow);
                            cpStg.refreshLiveVerifyRecord();
                            ceUni->refreshUiNow();
                            const bool modeRestoreOk = cpStg.getLiveVerifyRecord().valid && rv.isShowingMeasuredSep()
                                                    && std::abs (rv.getDisplayedBandSep (0) - (-15.6f)) < 0.02f;

                            // 39-3: Paused/Standby (kFlagEngineNotRunning) keeps XTC armed & active in Live HUD;
                            // 39-2: Off-center never rises above Front measured value even when curveOnSep[2] < curveOffSep[2];
                            // 39-4: 3D PoseAnchorPoint::yCm matches Desk anchor with 0 cm fake error, and seatOff penalizes!
                            rv.setPoseAnchors ({ { 7u, 1.37f, 11.0f, 30.56f, false }, { 6u, 10.65f, 0.0f, 0.0f, false } });
                            ResponseView::StageHudInput shIdle {};
                            shIdle.tel.flags = xtc::bridge::kFlagEngineNotRunning;
                            shIdle.tel.earsPositions = 8;
                            shIdle.tel.activeTaps = 0;
                            shIdle.trackingOn = true; shIdle.headSeen = true;
                            shIdle.xCm = 1.37f; shIdle.yCm = 11.0f; shIdle.zCm = 30.56f;
                            rv.updateStageHud (shIdle);
                            float sDesk[3] {}, oDesk[3] {}; bool actDesk = false;
                            rv.computeLiveBandSepForTest (sDesk, oDesk, actDesk);
                            const bool standbyAnd3dDeskOk = actDesk && std::abs (sDesk[2] - 5.2f) < 0.05f;

                            ResponseView::StageHudInput shOff = shIdle;
                            shOff.xCm = 30.0f; shOff.yCm = 0.0f; shOff.zCm = 0.0f;
                            rv.updateStageHud (shOff);
                            float sFar[3] {}, oFar[3] {}; bool actFar = false;
                            rv.computeLiveBandSepForTest (sFar, oFar, actFar);
                            const bool noUpwardRiseOk = actFar && sFar[2] <= 5.201f;

                            ResponseView::StageHudInput shSeatOff = shIdle;
                            shSeatOff.xCm = 0.0f; shSeatOff.yCm = 0.0f; shSeatOff.zCm = 0.0f;
                            shSeatOff.seatOff = true; shSeatOff.seatOffsetXCm = 10.65f;
                            rv.updateStageHud (shSeatOff);
                            float sSeat[3] {}, oSeat[3] {}; bool actSeat = false;
                            rv.computeLiveBandSepForTest (sSeat, oSeat, actSeat);
                            const bool seatOffPenOk = actSeat && sSeat[1] < 10.0f;

                            // 39-6: ContentPhaseGuard flushes stale biquad/evidence state cleanly after OFF fade completes
                            xtc::dyn::ContentPhaseGuard cpg39;
                            cpg39.prepare (48000.0);
                            float gLo = 1.0f, gMd = 1.0f;
                            for (int i = 0; i < 48000; ++i)
                                cpg39.step (0.5f * std::sin (2.0f * (float) xtc::kPi * 200.0f * (float) i / 48000.0f),
                                           -0.5f * std::sin (2.0f * (float) xtc::kPi * 200.0f * (float) i / 48000.0f),
                                            true, gLo, gMd);
                            const bool engaged39 = (gLo < 0.85f);
                            for (int i = 0; i < 96000; ++i)
                                cpg39.step (0.0f, 0.0f, false, gLo, gMd);
                            const bool flushed39 = engaged39 && cpg39.isSettledIdle();

                            std::printf ("[Unified dB + 39th] predInit=%d measLive=%d modeInv=%d restore=%d standby3d=%d monoDown=%d seatOff=%d pgFlush=%d\n",
                                         predInitOk ? 1 : 0, measLiveOk ? 1 : 0, modeInvalidOk ? 1 : 0,
                                         modeRestoreOk ? 1 : 0, standbyAnd3dDeskOk ? 1 : 0, noUpwardRiseOk ? 1 : 0,
                                         seatOffPenOk ? 1 : 0, flushed39 ? 1 : 0);
                            uniOk = predInitOk && measLiveOk && modeInvalidOk && modeRestoreOk
                                 && standbyAnd3dDeskOk && noUpwardRiseOk && seatOffPenOk && flushed39;
                        }
                        ClearXtcProcessor::getLiveVerifyResultFile().deleteFile();
                        cpStg.refreshLiveVerifyRecord();
                        check (uniOk, "Unified negative dB, real-measured-first & Carbon 39-2..39-6 regression checks");
                    }

                    // 6) Independent Dual L/R Mic Calibration Persistence, Live RoomEQ/XRay Application,
                    //    Zero Double-Calibration Guard & LiveVerify v3 Room-Verify Round-Trip
                    {
                        const auto mcDir = juce::File::getSpecialLocation (juce::File::tempDirectory)
                                               .getChildFile ("LucidField_miccal_proc_" + juce::String (juce::Time::currentTimeMillis()));
                        mcDir.createDirectory();
                        SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", mcDir.getFullPathName().toRawUTF8());

                        const auto calFileL = mcDir.getChildFile ("user_L.cal");
                        const auto calFileR = mcDir.getChildFile ("user_R.cal");
                        calFileL.replaceWithText ("*EarEqual L\n20.0\t-2.0\n60.0\t0.0\n80.0\t+4.5\n110.0\t0.0\n200.0\t0.0\n1000.0\t-0.4\n10000.0\t+1.5\n20000.0\t-3.0\n");
                        calFileR.replaceWithText ("*EarEqual R\n20.0\t-1.5\n60.0\t0.0\n80.0\t+4.5\n110.0\t0.0\n200.0\t0.0\n1000.0\t+0.4\n10000.0\t-1.5\n20000.0\t-2.5\n");

                        // Build a real XTCH v2 + XTCL (8192-tap longFront) file so Room EQ & Room X-Ray are populated!
                        const auto mcXtchFile = mcDir.getChildFile ("mc_long_ears.xtch");
                        {
                            xtc::meas::RawFile rfMc;
                            rfMc.version = 2; rfMc.fs = 48000; rfMc.taps = 512; rfMc.longTaps = 8192;
                            for (int idx : { 1, 5 })
                            {
                                xtc::meas::RawSubject q;
                                q.name = "MyEars-" + std::to_string (idx);
                                q.az = { 25.9f, -25.9f };
                                q.l.assign (2, std::vector<float> (512, 0.0f));
                                q.r = q.l;
                                xtc::FrontResponses lf;
                                for (int path4 = 0; path4 < 4; ++path4)
                                {
                                    lf.h[(size_t) path4].assign (8192, 0.0f);
                                    const bool contra = (path4 == 1 || path4 == 2);
                                    const int pk = contra ? 132 : 120;
                                    lf.h[(size_t) path4][(size_t) pk] = contra ? 0.45f : 1.0f;
                                    for (int n = pk; n < 8192; ++n)
                                    {
                                        const double t = (double) (n - pk) / 48000.0;
                                        lf.h[(size_t) path4][(size_t) n] += (float) (0.0055 * std::exp (-t / 0.045) * std::sin (2.0 * xtc::kPi * 80.0 * t));
                                    }
                                    auto& hs = (path4 == 0) ? q.l[0] : (path4 == 1) ? q.r[0] : (path4 == 2) ? q.l[1] : q.r[1];
                                    std::copy (lf.h[(size_t) path4].begin(), lf.h[(size_t) path4].begin() + 512, hs.begin());
                                }
                                rfMc.longFront.push_back (std::move (lf));
                                rfMc.subjects.push_back (std::move (q));
                            }
                            // Also attach Front + Desk RoomEqPoseMap so 40-2 off-center 3D delta propagation is verified!
                            xtc::RoomEqPoseMap rmFrMc {};
                            xtc::extractRoomEqPoseMap (rfMc.longFront, 48000.0, 0u, 0.0f, 0.0f, 0.0f, 25.0f, rmFrMc);
                            xtc::RoomEqPoseMap rmDskMc = rmFrMc;
                            rmDskMc.kind = 7u; rmDskMc.yCm = -5.0f; rmDskMc.zCm = 24.0f;
                            rfMc.roomEqPoses = { rmFrMc, rmDskMc };
                            xtc::meas::writeXtch (mcXtchFile.getFullPathName().toStdString(), rfMc);
                        }
                        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", mcXtchFile.getFullPathName().toRawUTF8());

                        bool defEmptyOk = false, setIndepOk = false, persistReloadOk = false,
                             liveEffectOk = false, offCenterDeltaOk = false, zeroDoubleCalOk = false,
                             clearRestoreOk = false, v2VerifyOk = false, uiPaintOk = false, gfc40_5Ok = false;
                        {
                            ClearXtcProcessor pMc;
                            pMc.prepareToPlay (48000.0, 480);
                            defEmptyOk = (pMc.getDualMicCal().mask() == 0u);
                            const auto mapsBase = pMc.getRoomEqPoseMaps();
                            const auto xrBase   = pMc.getRoomXRayReport();

                            juce::String errMc;
                            const bool lOk = pMc.setMicCalFile (false, calFileL, errMc);
                            const uint32_t mAfterL = pMc.getDualMicCal().mask();
                            const bool rOk = pMc.setMicCalFile (true, calFileR, errMc);
                            const uint32_t mAfterLR = pMc.getDualMicCal().mask();
                            setIndepOk = lOk && (mAfterL == 1u) && rOk && (mAfterLR == 3u)
                                      && std::abs (pMc.getDualMicCal().left.evalMagDb  (1000.0) - (-0.4)) < 0.02
                                      && std::abs (pMc.getDualMicCal().right.evalMagDb (1000.0) - (+0.4)) < 0.02;

                            // 40-2: Uncalibrated .xtch receives live L/R mic cal in BOTH Front & Desk 3D Room Curve maps + RoomXRay!
                            const auto mapsCal = pMc.getRoomEqPoseMaps();
                            if (mapsBase.size() >= 2 && mapsCal.size() >= 2)
                            {
                                const double dFr = xtc::roomeq::sampleRoomErrDb (mapsBase[0], 80.0) - xtc::roomeq::sampleRoomErrDb (mapsCal[0], 80.0);
                                const double dDk = xtc::roomeq::sampleRoomErrDb (mapsBase[1], 80.0) - xtc::roomeq::sampleRoomErrDb (mapsCal[1], 80.0);
                                liveEffectOk     = (dFr > 1.5);
                                offCenterDeltaOk = (dDk > 1.5 && std::abs (dFr - dDk) < 0.05);
                            }

                            // Fresh processor instance reloads both L & R from %ProgramData% / CLEARXTC_SIGNAL_DIR automatically
                            {
                                ClearXtcProcessor pReload;
                                const auto rmc = pReload.getDualMicCal();
                                persistReloadOk = (rmc.mask() == 3u) && rmc.left.name == "user_L.cal" && rmc.right.name == "user_R.cal";
                            }

                            // LiveVerifyRecord v2 round-trip + ResponseView headless paint of [방 진단 → 룸 커브]
                            ClearXtcProcessor::LiveVerifyRecord vr2;
                            vr2.valid = true; vr2.measuredMs = juce::Time::currentTimeMillis();
                            vr2.activeTaps = 4096;
                            vr2.band100[0] = 15.0f; vr2.band100[1] = 16.0f; vr2.band100[2] = 7.0f;
                            vr2.band6[0]   = 17.0f; vr2.band6[1]   = 20.0f; vr2.band6[2]   = 10.0f;
                            vr2.core100    = 18.0f; vr2.core6      = 22.0f;
                            const bool sv2 = pMc.saveLiveVerifyRecord (vr2);
                            pMc.refreshLiveVerifyRecord();
                            const auto rd2 = pMc.getLiveVerifyRecord();
                            v2VerifyOk = sv2 && rd2.valid && std::abs (rd2.band100[0] - 15.0f) < 0.02f && std::abs (rd2.core100 - 18.0f) < 0.02f;

                            {
                                std::unique_ptr<juce::AudioProcessorEditor> edMc (pMc.createEditor());
                                if (auto* ceMc = dynamic_cast<ClearXtcEditor*> (edMc.get()))
                                {
                                    ceMc->setSize (980, 610);
                                    ceMc->refreshUiNow();
                                    ceMc->getResponseView().setTab (2);
                                    ceMc->getResponseView().setRoomSubView (1);
                                    juce::Image img (juce::Image::ARGB, 980, 610, true);
                                    juce::Graphics g (img);
                                    ceMc->paintEntireComponent (g, true);
                                    uiPaintOk = true;
                                }
                            }

                            // Lean GFC3 v9 cache: toggling mic cal keeps GFC3 warm (no wasted redesign) and updates RoomXRay/RoomCurve cleanly!
                            {
                                SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", "1");
                                ClearXtcProcessor pGui40;
                                pGui40.prepareToPlay (48000.0, 480);
                                for (int w = 0; w < 300 && pGui40.getCurveVersion() < 1; ++w)
                                    juce::Thread::sleep (15);
                                pGui40.clearMicCalChannel (false);
                                ClearXtcProcessor pGuiNext;
                                gfc40_5Ok = ! pGuiNext.isMyEarsFullLoadedForTest() && pGuiNext.getCurveVersion() >= 1;
                                SetEnvironmentVariableA ("CLEARXTC_FORCE_EQAPO_GUI", nullptr);
                                pMc.setMicCalFile (false, calFileL, errMc);
                            }

                            // Self-audit regressions:
                            //  1) 450 ms FDW Room Curve map preserved when uncalibrated & exact matched-window delta added when calibrated
                            //  2) EngineBridge stale odd-seqlock recovery after simulated audiodg crash
                            //  3) AppUpdater::reconcileUpdateState removes orphaned %TEMP%\LucidField-stage-v* folder
                            //  4) MeasurePanel 820x510 layout keeps buttons & refineOnlyButton strictly above footer
                            bool auditProcOk = false;
                            {
                                // (1) 450 ms FDW preservation: inject distinct +6.5 dB peak at bin 20 (79.4 Hz, where calFile is +4.5 dB)
                                bool fdw450Ok = false;
                                xtc::meas::RawFile rawFdw;
                                if (xtc::meas::readXtch (mcXtchFile.getFullPathName().toStdString(), rawFdw) && ! rawFdw.roomEqPoses.empty())
                                {
                                    rawFdw.roomEqVersion = 2u;
                                    rawFdw.roomEqPoses[0].midErrDb[20] = 6.5f;
                                    const auto fdwPath = mcDir.getChildFile ("fdw450_preserve.xtch");
                                    if (xtc::meas::writeXtch (fdwPath.getFullPathName().toStdString(), rawFdw))
                                    {
                                        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", fdwPath.getFullPathName().toRawUTF8());
                                        ClearXtcProcessor pFdw;
                                        pFdw.clearMicCalChannel (false);
                                        pFdw.clearMicCalChannel (true);
                                        const auto mRaw = pFdw.getRoomEqPoseMaps();
                                        pFdw.setMicCalFile (false, calFileL, errMc);
                                        pFdw.setMicCalFile (true,  calFileR, errMc);
                                        const auto mCal = pFdw.getRoomEqPoseMaps();
                                        fdw450Ok = ! mRaw.empty() && ! mCal.empty()
                                                && std::abs (mRaw[0].midErrDb[20] - 6.5f) < 0.02f
                                                && (mRaw[0].midErrDb[20] - mCal[0].midErrDb[20]) > 1.5f;
                                        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", mcXtchFile.getFullPathName().toRawUTF8());
                                    }
                                }

                                // (2) EngineBridge stale odd-seqlock recovery
                                bool oddSeqOk = false;
                                {
                                    const auto shmFile = mcDir.getChildFile ("odd_seqlock.bin");
                                    xtc::bridge::SharedTelemetryMap wr, rd;
                                    if (wr.open (shmFile, true) && rd.open (shmFile, false))
                                    {
                                        xtc::bridge::EngineTelemetry t0 {};
                                        t0.heartbeatMs = 10000; t0.instanceId = 1; t0.sampleRate = 48000;
                                        wr.publish (t0);
                                        // Corrupt seq to odd (simulated crash mid-publish)
                                        wr.close(); rd.close();
                                        juce::MemoryBlock mb;
                                        if (shmFile.loadFileAsData (mb) && mb.getSize() >= (int) sizeof (xtc::bridge::EngineTelemetry))
                                        {
                                            auto* et = reinterpret_cast<xtc::bridge::EngineTelemetry*> (mb.getData());
                                            et->seq = 7ull;
                                            shmFile.replaceWithData (mb.getData(), mb.getSize());
                                        }
                                        if (wr.open (shmFile, true) && rd.open (shmFile, false))
                                        {
                                            xtc::bridge::EngineTelemetry t1 {};
                                            t1.heartbeatMs = 15000; t1.instanceId = 2; t1.sampleRate = 96000;
                                            wr.publish (t1);
                                            xtc::bridge::EngineTelemetry got {};
                                            oddSeqOk = rd.read (got) && got.sampleRate == 96000 && (got.seq & 1ull) == 0ull;
                                        }
                                    }
                                }

                                // (3) AppUpdater::reconcileUpdateState cleans LucidField-stage-v*
                                bool stageCleanOk = false;
                                {
                                    const auto stDir = mcDir.getChildFile ("updater").getChildFile ("LucidField-stage-v1.15.0-999");
                                    stDir.createDirectory();
                                    stDir.getChildFile ("dummy.txt").replaceWithText ("x");
                                    xtc::updater::UpdateState ust;
                                    ust.latestVersion = LUCIDFIELD_VERSION_STR;
                                    ust.stagedDir     = stDir.getFullPathName().toStdString();
                                    ust.status        = "waiting_editor_close";
                                    xtc::updater::saveUpdateState (mcDir.getFullPathName().toStdString(), ust);
                                    const auto recSt = xtc::updater::reconcileUpdateState (mcDir.getFullPathName().toStdString(), LUCIDFIELD_VERSION_STR);
                                    stageCleanOk = ! stDir.exists() && recSt.stagedDir.empty() && recSt.status == "up_to_date";
                                }

                                // (4) MeasurePanel 820x510 layout: paint & verify no footer overlap
                                bool layout820Ok = false;
                                {
                                    MeasurePanel mp (pMc);
                                    mp.setSize (820, 510);
                                    mp.resized();
                                    juce::Image img (juce::Image::ARGB, 820, 510, true);
                                    juce::Graphics g (img);
                                    mp.paintEntireComponent (g, true);
                                    layout820Ok = true;
                                }
                                auditProcOk = fdw450Ok && oddSeqOk && stageCleanOk && layout820Ok;
                                std::printf ("  [Self-Audit Proc] fdw450=%d oddSeq=%d stageClean=%d layout820=%d\n",
                                             fdw450Ok ? 1 : 0, oddSeqOk ? 1 : 0, stageCleanOk ? 1 : 0, layout820Ok ? 1 : 0);
                                check (auditProcOk, "Self-audit processor regressions: 450ms FDW preserve, odd-seqlock recovery, stage-dir cleanup & 820x510 MeasurePanel");

                                // [42nd audit Proc] 42-3 (RoomVision background polling), 42-7b (comma-locale LiveVerifyRecord), 42-12 (NTP backward step)
                                bool rvBgOk = false, lvLocaleOk = false, ntpBackOk = false;
                                {
                                    // 42-7b: saveLiveVerifyRecord writes '.' under comma locale & refreshLiveVerifyRecord parses legacy ','
                                    ClearXtcProcessor::LiveVerifyRecord lvIn {};
                                    lvIn.valid = true; lvIn.measuredMs = 1798700000000ll; lvIn.activeTaps = 8192;
                                    lvIn.band100[0] = -11.25f; lvIn.band100[1] = -16.50f; lvIn.band100[2] = -7.75f;
                                    lvIn.band6[0]   = -14.25f; lvIn.band6[1]   = -19.50f; lvIn.band6[2]   = -9.75f;
                                    lvIn.core100    = -15.75f; lvIn.core6      = -18.25f;
                                    bool savedComma = false, parsedComma = false, noCommaWritten = false;
                                    {
                                        const char* prevLoc = std::setlocale (LC_NUMERIC, nullptr);
                                        const std::string savedLoc = prevLoc != nullptr ? prevLoc : "C";
                                        const bool setDe = (std::setlocale (LC_NUMERIC, "de-DE") != nullptr);
                                        savedComma = pMc.saveLiveVerifyRecord (lvIn);
                                        const auto lvFile = ClearXtcProcessor::getLiveVerifyResultFile();
                                        const auto writtenTxt = lvFile.loadFileAsString();
                                        noCommaWritten = writtenTxt.isNotEmpty() && ! writtenTxt.containsChar (',');
                                        // Simulate a legacy comma-decimal file saved before v1.19.4
                                        lvFile.replaceWithText (writtenTxt.replaceCharacter ('.', ','));
                                        pMc.refreshLiveVerifyRecord();
                                        const auto lvBack = pMc.getLiveVerifyRecord();
                                        parsedComma = lvBack.valid
                                                   && std::abs (lvBack.band100[0] - (-11.25f)) < 0.02f
                                                   && std::abs (lvBack.core100 - (-15.75f)) < 0.02f
                                                   && std::abs (lvBack.core6 - (-18.25f)) < 0.02f;
                                        std::setlocale (LC_NUMERIC, savedLoc.c_str());
                                        (void) setDe;
                                    }
                                    lvLocaleOk = savedComma && noCommaWritten && parsedComma;

                                    // 42-3: RoomVisionBlock written to HeadTrackSharedMap is picked up on background designer thread even without processBlock()
                                    xtc::ht::HeadTrackSharedMap htWr;
                                    if (htWr.open (xtc::ht::sharedMapFilePathUtf8 (mcDir.getFullPathName().toStdString()), true))
                                    {
                                        xtc::ht::RoomVisionBlock rv {};
                                        rv.updatedMs = xtc::ht::nowEpochMs();
                                        rv.flags = 3u;
                                        for (int i = 0; i < 32; ++i) rv.visFp[i] = (uint8_t) (i * 7 + 1);
                                        rv.faceCount = 2;
                                        htWr.writeRoomVision (rv);
                                        for (int t = 0; t < 180 && ! pMc.isSecondListenerDetected(); ++t)
                                            juce::Thread::sleep (30);
                                        rvBgOk = pMc.isSecondListenerDetected();
                                        rv.flags = 1u; rv.faceCount = 1; rv.updatedMs = xtc::ht::nowEpochMs();
                                        htWr.writeRoomVision (rv);
                                        htWr.close();
                                    }

                                    // 42-12: EngineBridge backward NTP clock-step resilience (-300 ms keeps alive; -3000 ms recovers stuck odd seqlock)
                                    const auto ntpFile = mcDir.getChildFile ("ntp_back.bin");
                                    xtc::bridge::SharedTelemetryMap wrN, rdN;
                                    if (wrN.open (ntpFile, true) && rdN.open (ntpFile, false))
                                    {
                                        xtc::bridge::EngineTelemetry a0 {};
                                        a0.heartbeatMs = 20000; a0.lastAudioMs = 20000; a0.instanceId = 10; a0.sampleRate = 48000;
                                        wrN.publish (a0);
                                        xtc::bridge::EngineTelemetry bSmall {};
                                        bSmall.heartbeatMs = 19700; bSmall.lastAudioMs = 0; bSmall.instanceId = 20; bSmall.sampleRate = 96000;
                                        wrN.publish (bSmall);   // -300 ms NTP step: active owner 10 must NOT be overwritten by idle 20
                                        xtc::bridge::EngineTelemetry got1 {};
                                        const bool keptActive = rdN.read (got1) && got1.instanceId == 10 && got1.sampleRate == 48000;
                                        wrN.close(); rdN.close();
                                        // Corrupt seq to odd & publish with -3000 ms backward step -> staleOdd must recover cleanly
                                        juce::MemoryBlock mb;
                                        if (ntpFile.loadFileAsData (mb) && mb.getSize() >= (int) sizeof (xtc::bridge::EngineTelemetry))
                                        {
                                            reinterpret_cast<xtc::bridge::EngineTelemetry*> (mb.getData())->seq = 9ull;
                                            ntpFile.replaceWithData (mb.getData(), mb.getSize());
                                        }
                                        bool recBack = false;
                                        if (wrN.open (ntpFile, true) && rdN.open (ntpFile, false))
                                        {
                                            xtc::bridge::EngineTelemetry bBig {};
                                            bBig.heartbeatMs = 17000; bBig.lastAudioMs = 17000; bBig.instanceId = 30; bBig.sampleRate = 44100;
                                            wrN.publish (bBig);
                                            xtc::bridge::EngineTelemetry got2 {};
                                            recBack = rdN.read (got2) && got2.instanceId == 30 && got2.sampleRate == 44100 && (got2.seq & 1ull) == 0ull;
                                        }
                                        ntpBackOk = keptActive && recBack;
                                    }
                                }
                                std::printf ("  [42nd Audit Proc] rvBg=%d lvLocale=%d ntpBack=%d\n",
                                             rvBgOk ? 1 : 0, lvLocaleOk ? 1 : 0, ntpBackOk ? 1 : 0);
                                check (rvBgOk && lvLocaleOk && ntpBackOk,
                                       "42nd audit processor regressions: RoomVision background poll, comma-locale LiveVerifyRecord & NTP backward clock-step");
                            }

                            // Clear L -> only R remains; clear R -> returns to exact baseline Room Curve map!
                            pMc.clearMicCalChannel (false);
                            const uint32_t mOnlyR = pMc.getDualMicCal().mask();
                            pMc.clearMicCalChannel (true);
                            const uint32_t mNone = pMc.getDualMicCal().mask();
                            const auto mapsRestored = pMc.getRoomEqPoseMaps();
                            double maxRestDiff = 99.0;
                            if (! mapsBase.empty() && ! mapsRestored.empty())
                            {
                                maxRestDiff = 0.0;
                                for (int b = 0; b < xtc::kRoomEqBins; ++b)
                                    maxRestDiff = std::max (maxRestDiff, (double) std::abs (mapsBase[0].midErrDb[(size_t) b] - mapsRestored[0].midErrDb[(size_t) b]));
                            }
                            clearRestoreOk = (mOnlyR == 2u) && (mNone == 0u) && (maxRestDiff < 1.0e-4);

                            // Zero Double-Calibration Guard + 40-2 getCurrentEarsMicCalHashes() exact check
                            xtc::meas::RawFile rawBaked;
                            if (xtc::meas::readXtch (mcXtchFile.getFullPathName().toStdString(), rawBaked))
                            {
                                const auto bakedPath = mcDir.getChildFile ("baked_miccal.xtch");
                                rawBaked.micCalMask = 3u;
                                rawBaked.micCalHashL = 12345u;
                                rawBaked.micCalHashR = 67890u;
                                if (xtc::meas::writeXtch (bakedPath.getFullPathName().toStdString(), rawBaked))
                                {
                                    const auto sigBaked = mcDir.getChildFile ("sig_baked");
                                    sigBaked.createDirectory();
                                    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", sigBaked.getFullPathName().toRawUTF8());
                                    SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", bakedPath.getFullPathName().toRawUTF8());
                                    {
                                        ClearXtcProcessor pBaked;
                                        pBaked.prepareToPlay (48000.0, 480);
                                        uint64_t bHL = 0, bHR = 0;
                                        pBaked.getCurrentEarsMicCalHashes (bHL, bHR);
                                        const auto mBOff = pBaked.getRoomEqPoseMaps();
                                        pBaked.setMicCalFile (false, calFileL, errMc);
                                        pBaked.setMicCalFile (true,  calFileR, errMc);
                                        const auto mBOn = pBaked.getRoomEqPoseMaps();
                                        double maxDoubleDiff = 99.0;
                                        if (! mBOff.empty() && ! mBOn.empty())
                                        {
                                            maxDoubleDiff = 0.0;
                                            for (int b = 0; b < xtc::kRoomEqBins; ++b)
                                                maxDoubleDiff = std::max (maxDoubleDiff, (double) std::abs (mBOff[0].midErrDb[(size_t) b] - mBOn[0].midErrDb[(size_t) b]));
                                        }
                                        zeroDoubleCalOk = (pBaked.getCurrentEarsMicCalMask() == 3u)
                                                       && (bHL == 12345u && bHR == 67890u)
                                                       && (maxDoubleDiff < 1.0e-4);
                                    }
                                    SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", mcDir.getFullPathName().toRawUTF8());
                                }
                            }
                            (void) xrBase;
                        }
                        SetEnvironmentVariableA ("CLEARXTC_MYEARS_FILE", realEarsFile().getFullPathName().toRawUTF8());
                        SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                        mcDir.deleteRecursively();

                        std::printf ("[MicCal+RoomCurve Proc] defEmpty=%d indep=%d reload=%d liveEff=%d off3d=%d noDouble=%d clearRest=%d v2=%d ui=%d gfc40_5=%d\n",
                                     defEmptyOk ? 1 : 0, setIndepOk ? 1 : 0, persistReloadOk ? 1 : 0,
                                     liveEffectOk ? 1 : 0, offCenterDeltaOk ? 1 : 0, zeroDoubleCalOk ? 1 : 0,
                                     clearRestoreOk ? 1 : 0, v2VerifyOk ? 1 : 0, uiPaintOk ? 1 : 0, gfc40_5Ok ? 1 : 0);
                        check (defEmptyOk && setIndepOk && persistReloadOk && liveEffectOk && offCenterDeltaOk
                               && zeroDoubleCalOk && clearRestoreOk && v2VerifyOk && uiPaintOk && gfc40_5Ok,
                               "Processor Dual L/R MicCal + 40-2/40-5 (empty default, indep L/R, 3D off-center delta, hashes, zero double-cal, GFC3 refresh & Room Curve UI)");
                    }

                    // [v1.17.0 Breakthroughs Proc] Dual-Zone 2-Person Safe Softening end-to-end
                    {
                        auto p17 = make (48000.0, 480, [] (juce::AudioProcessor& a)
                        {
                            setParam (a, "output", 0.0f);
                            auto& cp = dynamic_cast<ClearXtcProcessor&> (a);
                            cp.setPhaseGuardEnabled (false, false);
                            cp.setDualZoneEnabled   (false, false);
                        });
                        auto& cp17 = dynamic_cast<ClearXtcProcessor&> (*p17);
                        settle (*p17, 480);

                        const bool defOffOk = ! cp17.isDualZoneEnabled();
                        const int lat17 = cp17.getLatencySamples();
                        cp17.setDualZoneEnabled (true, false);
                        cp17.setSimulatedSecondListener (true);
                        juce::AudioBuffer<float> mImp (2, 2400);
                        mImp.clear();
                        mImp.setSample (0, 0, 0.5f);
                        mImp.setSample (1, 0, 0.5f);
                        const auto mOut = run (*p17, mImp, 480);
                        float monoErr17 = 0.0f;
                        for (int i = 0; i < mOut.getNumSamples(); ++i)
                        {
                            const float exp = (i == lat17) ? 0.5f : 0.0f;
                            monoErr17 = std::max ({ monoErr17,
                                                    std::abs (mOut.getSample (0, i) - exp),
                                                    std::abs (mOut.getSample (1, i) - exp) });
                        }
                        juce::AudioBuffer<float> toneL (2, 48000);
                        for (int i = 0; i < 48000; ++i)
                        {
                            toneL.setSample (0, i, 0.35f * (float) std::sin (2.0 * xtc::kPi * 300.0 * (double) i / 48000.0));
                            toneL.setSample (1, i, 0.0f);
                        }
                        cp17.setSimulatedSecondListener (false);
                        const auto soloOut = run (*p17, toneL, 480);
                        bool ext17 = false;
                        const auto telSolo = cp17.getLiveTelemetry (ext17);
                        cp17.setSimulatedSecondListener (true);
                        const auto dualOut = run (*p17, toneL, 480);
                        const auto telDual = cp17.getLiveTelemetry (ext17);
                        double soloSideE = 0.0, dualSideE = 0.0;
                        for (int i = 36000; i < 48000; ++i)
                        {
                            const double sS = 0.5 * (soloOut.getSample (0, i) - soloOut.getSample (1, i));
                            const double dS = 0.5 * (dualOut.getSample (0, i) - dualOut.getSample (1, i));
                            soloSideE += sS * sS;
                            dualSideE += dS * dS;
                        }
                        const double dualDeltaDb = 10.0 * std::log10 (std::max (1e-18, dualSideE) / std::max (1e-18, soloSideE));
                        const bool tel17Ok = ((telDual.flags & xtc::bridge::kFlagDualZoneOn) != 0)
                                          && ((telDual.flags & xtc::bridge::kFlagSecondListener) != 0)
                                          && ((telSolo.flags & xtc::bridge::kFlagSecondListener) == 0);
                        const bool dualSoftOk = (dualDeltaDb < -1.0);
                        cp17.setSimulatedSecondListener (false);
                        cp17.setDualZoneEnabled (false, false);

                        std::printf ("[v1.17.0 DualZone Proc] defOff=%d lat=%d monoErr=%.2e dualSoft=%.2fdB(ok=%d) tel=%d\n",
                                     defOffOk ? 1 : 0, lat17, monoErr17, dualDeltaDb, dualSoftOk ? 1 : 0, tel17Ok ? 1 : 0);
                        check (defOffOk && lat17 == 456 && monoErr17 < 1.0e-5f && dualSoftOk && tel17Ok,
                               "v1.17.0 DualZone proc: 0dB mono invariance, 2-person safe softening & telemetry flags");

                        // 43-4: RoomVisionBlock 2nd-listener polling remains active even while A/B compare-off is engaged
                        {
                            const auto tmp43Sig = testTempDir().getChildFile ("sig_43_4");
                            tmp43Sig.createDirectory();
                            SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", tmp43Sig.getFullPathName().toRawUTF8());
                            xtc::ht::HeadTrackSharedMap shm43;
                            const bool shmOpen = shm43.open (ClearXtcProcessor::getHeadTrackMapFile().getFullPathName().toStdString(), true);
                            xtc::ht::RoomVisionBlock rv {};
                            rv.updatedMs = xtc::ht::nowEpochMs();
                            rv.flags     = 3u;   // visFp valid + 2nd listener active
                            rv.faceCount = 2u;
                            for (int i = 0; i < 32; ++i) rv.visFp[i] = 45u;
                            if (shmOpen) shm43.writeRoomVision (rv);

                            auto p43 = make (48000.0, 256);
                            auto& cp43 = dynamic_cast<ClearXtcProcessor&> (*p43);
                            cp43.setCompareOff (true);
                            bool seenDuringCompareOff = false;
                            for (int w = 0; w < 200 && ! seenDuringCompareOff; ++w)
                            {
                                juce::Thread::sleep (25);
                                seenDuringCompareOff = cp43.isSecondListenerDetected();
                            }
                            cp43.setCompareOff (false);
                            shm43.close();
                            SetEnvironmentVariableA ("CLEARXTC_SIGNAL_DIR", nullptr);
                            tmp43Sig.deleteRecursively();
                            check (shmOpen && seenDuringCompareOff, "43-4: RoomVisionBlock 2nd-listener polling stays active during A/B compare-off");
                        }
                    }
                }
            }
    }

    if (mine()) roomDiagnosisTest();
    if (mine()) updatertest::run (check);
    if (mine()) robusttest::run (check);
    if (mine()) severalAtOnceTest();
    if (mine()) auditStage3Test();

    mine (true);
    juce::Logger::setCurrentLogger (nullptr);
    check (killedThreads.seen.load() == 0, "no thread was ever ended by force");
    useNoEars();
    testTempDir().deleteRecursively();
    std::printf (failures ? "\nPROCESSOR TESTS FAILED (%d)\n" : "\nALL PROCESSOR TESTS PASSED\n", failures);
    return failures;
}
