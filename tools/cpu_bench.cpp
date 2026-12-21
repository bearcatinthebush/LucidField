// CPU benchmark of the XTC filtering path (what processBlock spends its time on):
//   old: stereo juce::dsp::Convolution, IR = [centre delta, side FIR], 4096 taps each
//   new: centre = delay line, side = mono Convolution with the current design's FIR
// 60 s of stereo noise at 48 kHz in 480-sample blocks (Equalizer APO's usual 10 ms).
#include <juce_dsp/juce_dsp.h>
#include "XtcDesign.h"
#include "Limiter.h"
#include <chrono>
#include <cstdio>

// The limiter as it was before 2026-11-25 (scanned the whole lookahead window every sample)
struct OldLimiter
{
    void prepare (double sr)
    {
        la = std::max (1, (int) std::round (1.5e-3 * sr)); ceiling = std::pow (10.0f, -0.3f / 20.0f);
        release = 1.0 - std::exp (-1.0 / (0.12 * sr));
        dl.assign ((size_t) la, 0.0f); dr.assign ((size_t) la, 0.0f); tg.assign ((size_t) la + 1, 1.0f); av.assign ((size_t) la, 1.0f);
        sum = la; held = 1.0;
    }
    void process (float* L, float* R, int n)
    {
        for (int i = 0; i < n; ++i)
        {
            const float pk = std::max (std::abs (L[i]), std::abs (R[i]));
            tg[(size_t) tp] = pk > ceiling ? ceiling / pk : 1.0f; tp = (tp + 1) % (la + 1);
            float h = 1.0f; for (float t : tg) h = std::min (h, t);
            held = std::min ((double) h, held + (1.0 - held) * release);
            sum += held - av[(size_t) ap]; av[(size_t) ap] = (float) held; ap = (ap + 1) % la;
            const float g = (float) std::min (1.0, sum / la);
            const float yl = dl[(size_t) dp], yr = dr[(size_t) dp]; dl[(size_t) dp] = L[i]; dr[(size_t) dp] = R[i]; dp = (dp + 1) % la;
            L[i] = yl * g; R[i] = yr * g;
        }
        double t = 0; for (float a : av) t += a; sum = t;
    }
    int la = 1, dp = 0, tp = 0, ap = 0; float ceiling = 1; double release = 0, sum = 1, held = 1;
    std::vector<float> dl, dr, tg, av;
};

int main()
{
    const double fs = 48000.0;
    const int block = 480, seconds = 60, blocks = (int) (seconds * fs / block);
    xtc::Params p; p.sampleRate = fs;   // sphere fallback is fine: only the FIR length matters for speed
    const auto r = xtc::design (p);
    const int D = r.latency;

    juce::Random rng (1);
    juce::AudioBuffer<float> noise (2, block * 50);
    for (int c = 0; c < 2; ++c) for (int i = 0; i < noise.getNumSamples(); ++i) noise.setSample (c, i, rng.nextFloat() * 0.2f - 0.1f);

    // The IR is built on Convolution's own background thread and swapped in during process()
    auto waitLoaded = [&] (juce::dsp::Convolution& c, int expectLen, int channels)
    {
        juce::AudioBuffer<float> z (channels, block);
        for (int i = 0; i < 400 && c.getCurrentIRSize() != expectLen; ++i)
        {
            z.clear();
            juce::dsp::AudioBlock<float> blk (z);
            c.process (juce::dsp::ProcessContextReplacing<float> (blk));
            juce::Thread::sleep (10);
        }
        if (c.getCurrentIRSize() != expectLen) std::printf ("IR not loaded (%d)\n", c.getCurrentIRSize());
    };

    auto time = [&] (const char* name, auto&& process)
    {
        juce::AudioBuffer<float> buf (2, block);
        process (buf, true);   // warm-up
        const auto t0 = std::chrono::steady_clock::now();
        for (int b = 0; b < blocks; ++b)
        {
            const int off = (b % 50) * block;
            for (int c = 0; c < 2; ++c) buf.copyFrom (c, 0, noise, c, off, block);
            process (buf, false);
        }
        const double sec = std::chrono::duration<double> (std::chrono::steady_clock::now() - t0).count();
        std::printf ("%-48s %7.1f ms for %d s of audio = %5.2f %% of one core\n", name, sec * 1000, seconds, 100.0 * sec / seconds);
        return sec;
    };

    // ---- old: stereo convolution, 4096 taps
    const int oldLen = 4096;
    juce::dsp::Convolution convOld;
    convOld.prepare ({ fs, (juce::uint32) block, 2 });
    {
        juce::AudioBuffer<float> ir (2, oldLen);
        ir.clear();
        ir.setSample (0, D, 1.0f);
        for (int i = 0; i < (int) r.hd.size() && i < oldLen; ++i) ir.setSample (1, i, r.hd[(size_t) i]);
        convOld.loadImpulseResponse (std::move (ir), fs, juce::dsp::Convolution::Stereo::yes, juce::dsp::Convolution::Trim::no, juce::dsp::Convolution::Normalise::no);
    }
    waitLoaded (convOld, oldLen, 2);
    const double tOld = time ("old: stereo convolution, 2 x 4096 taps", [&] (juce::AudioBuffer<float>& b, bool)
    {
        juce::dsp::AudioBlock<float> blk (b);
        convOld.process (juce::dsp::ProcessContextReplacing<float> (blk));
    });

    // ---- new: delay line + mono convolution with the design's FIR
    juce::dsp::Convolution convNew;
    convNew.prepare ({ fs, (juce::uint32) block, 1 });
    {
        juce::AudioBuffer<float> ir (1, (int) r.hd.size());
        for (int i = 0; i < (int) r.hd.size(); ++i) ir.setSample (0, i, r.hd[(size_t) i]);
        convNew.loadImpulseResponse (std::move (ir), fs, juce::dsp::Convolution::Stereo::no, juce::dsp::Convolution::Trim::no, juce::dsp::Convolution::Normalise::no);
    }
    waitLoaded (convNew, (int) r.hd.size(), 1);
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::None> centre (D + 1);
    centre.prepare ({ fs, (juce::uint32) block, 1 });
    centre.setDelay ((float) D);
    char label[96]; std::snprintf (label, sizeof label, "new: delay line + mono convolution, %d taps", (int) r.hd.size());
    const double tNew = time (label, [&] (juce::AudioBuffer<float>& b, bool)
    {
        auto* s = b.getWritePointer (0);
        for (int i = 0; i < block; ++i) { centre.pushSample (0, s[i]); s[i] = centre.popSample (0); }
        float* side[] = { b.getWritePointer (1) };
        juce::dsp::AudioBlock<float> blk (side, 1, (size_t) block);
        convNew.process (juce::dsp::ProcessContextReplacing<float> (blk));
    });
    std::printf ("filtering speed-up: %.1fx\n", tOld / tNew);

    OldLimiter lo; lo.prepare (fs);
    LookaheadLimiter ln; ln.prepare (fs);
    const double lOld = time ("old limiter (scan every sample)", [&] (juce::AudioBuffer<float>& b, bool) { lo.process (b.getWritePointer (0), b.getWritePointer (1), block); });
    const double lNew = time ("new limiter (scan only while limiting)", [&] (juce::AudioBuffer<float>& b, bool) { ln.process (b.getWritePointer (0), b.getWritePointer (1), block); });
    std::printf ("limiter speed-up: %.1fx\n", lOld / lNew);
    std::printf ("total: old %.2f %% -> new %.2f %% of one core (%.1fx)\n", 100.0 * (tOld + lOld) / seconds, 100.0 * (tNew + lNew) / seconds, (tOld + lOld) / (tNew + lNew));
    return 0;
}
