#pragma once

#include <juce_gui_basics/juce_gui_basics.h>
#include "PluginProcessor.h"
#include "Look.h"

#include <atomic>
#include <mutex>
#include <thread>

// "귀로 맞추기": the listener sits as usual and answers which of two sounds wobbles more. That tells how far the head is from
// the spot the filter was measured at, and the webcam zero moves there (see EarAim.h). Covers the right column while open.
// Sound only ever starts from start(); the old zero stays until a result is good.
class EarAimPanel : public juce::Component, private juce::Timer
{
public:
    enum class Phase { idle, waiting, listening, done, failed };

    explicit EarAimPanel (ClearXtcProcessor&);
    ~EarAimPanel() override;

    void start (const juce::String& outputDevice);
    void stop();
    bool isRunning() const { return worker.joinable(); }
    void paint (juce::Graphics&) override;
    void resized() override;
    bool keyPressed (const juce::KeyPress& key) override;
    std::function<void()> onClose, onAgain;

    // tests: what plays instead of the output device, and the timer's work on demand
    using Fill = std::function<bool (float*, float*, int, double)>;
    std::function<bool (const std::atomic<bool>&, const Fill&)> silentPlayer;
    void refreshNow() { timerCallback(); }
    Phase getPhase() const { return (Phase) phase.load(); }

    // the look of one state without sound or camera (pictures in the tests)
    void showState (Phase p, int answersSoFar, int playing, const juce::String& text = {});

private:
    void work (std::string device);
    void finish (Phase p, const juce::String& text);
    void timerCallback() override;
    void pollRun();
    void updateButtons();
    void answer (int which);

    // The two sounds are the two answers: a circle, filled while its sound plays, with what pressing it says below
    struct Answer : juce::TextButton
    {
        explicit Answer (int n) : juce::TextButton (juce::String (n) + juce::String::fromUTF8 (n == 1 ? "이 더 떨려요" : "가 더 떨려요")), number (n) {}
        void paintButton (juce::Graphics&, bool over, bool down) override;
        const int number;
        bool sounding = false;
    };

    ClearXtcProcessor& proc;
    Answer firstButton { 1 }, secondButton { 2 };
    juce::TextButton sameButton, closeButton, againButton;
    int left = 0, right = 0;

    std::thread worker;
    std::atomic<bool> cancel { false }, finished { false }, faceLost { false };
    std::atomic<int>  phase { 0 };
    std::mutex runLock;
    xtc::aim::Run* run = nullptr;          // the worker's, while the sounds play
    int  playing = -1, answers = 0;        // copied from it for the picture
    bool ask = false;
    std::mutex resultLock;
    juce::String resultText;
    xtc::ht::PersistedConfig newZero;      // valid when the worker ended with Phase::done
    bool  mirror = false, trackingWasOn = false;
    float scale = 1.0f;
    juce::String shownText;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (EarAimPanel)
};
