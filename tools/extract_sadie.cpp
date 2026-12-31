// Builds data/sadie_hrir.xtch from SADIE II subject zips (University of York, Apache-2.0).
// Usage: sadie_extract <folder with D1.zip, H3.zip ...> <output.xtch>
// Takes the horizontal-plane (elevation 0) 48 kHz HRIRs for azimuths within ±90°,
// truncated/faded to 256 taps, and writes the compact "XTCH" v1 blob read by XtcDesign.h.
#include <juce_audio_formats/juce_audio_formats.h>
#include <cstdio>
#include <map>
#if JUCE_WINDOWS
 #include <windows.h>
 #include <shellapi.h>
#endif

int main (int argc, char** argv)
{
    juce::StringArray args;
   #if JUCE_WINDOWS
    // argv has lost whatever is not in the code page of the system
    int n = 0;
    if (LPWSTR* w = CommandLineToArgvW (GetCommandLineW(), &n))
    {
        for (int i = 0; i < n; ++i) args.add (juce::String (w[i]));
        LocalFree (w);
    }
    juce::ignoreUnused (argc, argv);
   #else
    for (int i = 0; i < argc; ++i) args.add (juce::String::fromUTF8 (argv[i]));
   #endif
    if (args.size() < 3) { std::printf ("usage: sadie_extract <zipdir> <out.xtch>\n"); return 1; }
    const auto here = juce::File::getCurrentWorkingDirectory();
    const auto dir = here.getChildFile (args[1]), outFile = here.getChildFile (args[2]);      // a full path stays one
    constexpr int taps = 256;

    juce::AudioFormatManager fm;
    fm.registerBasicFormats();

    struct Subject { juce::String name; float priority; std::map<int, std::pair<std::vector<float>, std::vector<float>>> az; };
    std::vector<Subject> subjects;

    auto zips = dir.findChildFiles (juce::File::findFiles, false, "*.zip");
    zips.sort();
    for (auto& zf : zips)
    {
        juce::ZipFile zip (zf);
        Subject s;
        s.name = "SADIE II " + zf.getFileNameWithoutExtension();
        s.priority = zf.getFileNameWithoutExtension().startsWith ("D") ? 0.6f : 0.8f;   // dummy heads lower
        for (int i = 0; i < zip.getNumEntries(); ++i)
        {
            const auto* e = zip.getEntry (i);
            const auto& fn = e->filename;
            if (! fn.contains ("_HRIR_WAV/48K_24bit/") || ! fn.endsWith ("_ele_0,0.wav")) continue;
            const auto azStr = fn.fromLastOccurrenceOf ("azi_", false, false).upToFirstOccurrenceOf ("_ele", false, false);
            if (! azStr.endsWith (",0")) continue;                       // integer azimuths only
            const int azSofa = azStr.upToFirstOccurrenceOf (",", false, false).getIntValue();
            int az;                                                       // + = left (SOFA: counter-clockwise)
            if (azSofa <= 90) az = azSofa; else if (azSofa >= 270) az = azSofa - 360; else continue;

            std::unique_ptr<juce::InputStream> in (zip.createStreamForEntry (i));
            if (in == nullptr) continue;
            std::unique_ptr<juce::AudioFormatReader> reader (fm.createReaderFor (std::move (in)));
            if (reader == nullptr || reader->numChannels < 2 || std::abs (reader->sampleRate - 48000.0) > 1) continue;

            juce::AudioBuffer<float> buf (2, taps);
            buf.clear();
            reader->read (&buf, 0, (int) std::min<juce::int64> (taps, reader->lengthInSamples), 0, true, true);
            for (int n = taps * 3 / 4; n < taps; ++n)                    // fade tail
            {
                const float w = std::cos (0.5f * juce::MathConstants<float>::pi * (n - taps * 3 / 4) / (taps / 4.0f));
                buf.applyGain (n, 1, w * w);
            }
            s.az[az] = { std::vector<float> (buf.getReadPointer (0), buf.getReadPointer (0) + taps),
                         std::vector<float> (buf.getReadPointer (1), buf.getReadPointer (1) + taps) };
        }
        if (s.az.size() < 3) { std::printf ("%s: no usable HRIRs, skipped\n", zf.getFileName().toRawUTF8()); continue; }

        // Verify azimuth convention: a source at +90 must be louder in the LEFT ear.
        if (s.az.count (90))
        {
            double el = 0, er = 0;
            for (float v : s.az[90].first) el += v * v;
            for (float v : s.az[90].second) er += v * v;
            if (er > el)
            {
                std::map<int, std::pair<std::vector<float>, std::vector<float>>> f;
                for (auto& [a, lr] : s.az) f[-a] = lr;
                s.az = std::move (f);
                std::printf ("%s: azimuth convention flipped\n", s.name.toRawUTF8());
            }
        }
        juce::String azs; for (auto& [a, lr] : s.az) azs << a << " ";
        std::printf ("%s: %d azimuths [%s]\n", s.name.toRawUTF8(), (int) s.az.size(), azs.toRawUTF8());
        subjects.push_back (std::move (s));
    }
    if (subjects.empty()) { std::printf ("no subjects\n"); return 2; }

    // Written beside the file and put in its place when it is whole
    juce::TemporaryFile temp (outFile);
    bool ok = false;
    juce::int64 bytes = 0;
    {
        juce::FileOutputStream o (temp.getFile());
        ok = o.openedOk();
        auto put = [&] (const void* p, size_t size) { ok = ok && o.write (p, size); };
        auto u32 = [&] (uint32_t v) { put (&v, 4); };
        auto f32 = [&] (float v)    { put (&v, 4); };
        put ("XTCH", 4);
        u32 (1); u32 (48000); u32 (taps); u32 ((uint32_t) subjects.size());
        for (auto& s : subjects)
        {
            const auto nm = s.name.toStdString();
            u32 ((uint32_t) nm.size()); put (nm.data(), nm.size());
            f32 (s.priority);
            u32 ((uint32_t) s.az.size());
            for (auto& [a, lr] : s.az)
            {
                f32 ((float) a);
                put (lr.first.data(), taps * 4);
                put (lr.second.data(), taps * 4);
            }
        }
        o.flush();
        ok = ok && o.getStatus().wasOk();
        bytes = o.getPosition();
    }
    if (! ok || ! temp.overwriteTargetFileWithTemporary()) { std::printf ("cannot write %s\n", outFile.getFullPathName().toRawUTF8()); return 3; }
    std::printf ("wrote %s (%lld bytes, %d subjects)\n", outFile.getFullPathName().toRawUTF8(), (long long) bytes, (int) subjects.size());
    return 0;
}
