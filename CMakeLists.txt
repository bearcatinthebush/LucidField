cmake_minimum_required(VERSION 3.22)
project(ClearXTC VERSION 1.19.7 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_definitions(LUCIDFIELD_VERSION_STR="${PROJECT_VERSION}")
if(MSVC)
    add_compile_options(/utf-8)
    # The C++ runtime goes into every program and the plugin: with an older MSVCP140.dll than the one it was built for, each std::mutex
    # crashes, and a computer without the Visual C++ redistributable has none at all. The C runtime stays the one of Windows
    # (ucrtbase.dll): the mathematical functions, and with them the sound, are the same as before
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
    add_link_options("/NODEFAULTLIB:libucrt$<$<CONFIG:Debug>:d>.lib" "/DEFAULTLIB:ucrt$<$<CONFIG:Debug>:d>.lib")
endif()

include(FetchContent)
# JUCE 8.0.4 by its commit: the files behind a commit never change, a tag can be moved. (No URL_HASH: GitHub packs these archives
# itself and may pack them differently one day, with the same files in them.)
FetchContent_Declare(JUCE
    URL https://github.com/juce-framework/JUCE/archive/51d11a2be6d5c97ccf12b4e5e827006e19f0555a.zip
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(JUCE)
# What JUCE has put right since: a program that reads the window aloud can still ask a part of it that has just been deleted for its
# options, and JUCE 8.0.4 then read the deleted part. Written only if it is not in there yet
set(uiaFile "${juce_SOURCE_DIR}/modules/juce_gui_basics/native/accessibility/juce_AccessibilityElement_windows.cpp")
file(READ "${uiaFile}" uiaText)
string(REPLACE "    if (AccessibilityHandler::getNativeChildForComponent (accessibilityHandler.getComponent()) != nullptr)"
               "    if (isElementValid() && AccessibilityHandler::getNativeChildForComponent (accessibilityHandler.getComponent()) != nullptr)"
               uiaRight "${uiaText}")
if(NOT uiaRight STREQUAL uiaText)
    file(WRITE "${uiaFile}" "${uiaRight}")
endif()
# 43-12: During Windows ExitProcess, worker threads are already terminated by the kernel without clearing JUCE's threadHandle.
# Reaping an already-signaled handle cleanly in stopThread() avoids Debug jassertfalse, TerminateThread, and CloseHandle leaks.
set(thrFile "${juce_SOURCE_DIR}/modules/juce_core/threads/juce_Thread.cpp")
file(READ "${thrFile}" thrText)
string(FIND "${thrText}" "WaitForSingleObject (threadHandle" thrHasFix)
if(thrHasFix EQUAL -1)
    string(REPLACE "        if (isThreadRunning())\n        {\n            // very bad karma if this point is reached"
                   "        if (isThreadRunning())\n        {\n           #if JUCE_WINDOWS\n            if (auto* h = threadHandle.load(); h != nullptr && WaitForSingleObject (h, 0) == WAIT_OBJECT_0)\n            {\n                closeThreadHandle();\n                return true;\n            }\n           #endif\n            // very bad karma if this point is reached"
                   thrRight "${thrText}")
    if(NOT thrRight STREQUAL thrText)
        file(WRITE "${thrFile}" "${thrRight}")
    endif()
endif()

juce_add_plugin(ClearXTC
    COMPANY_NAME "LucidField"
    VERSION ${PROJECT_VERSION}
    PLUGIN_MANUFACTURER_CODE Clxt
    PLUGIN_CODE Cxtc
    FORMATS VST3 Standalone
    PRODUCT_NAME "LucidField"
    IS_SYNTH FALSE
    NEEDS_MIDI_INPUT FALSE
    NEEDS_MIDI_OUTPUT FALSE
    IS_MIDI_EFFECT FALSE
    VST3_CATEGORIES Fx Spatial
    COPY_PLUGIN_AFTER_BUILD FALSE)

# The window's typeface (tools/make_ui_fonts.py, SIL Open Font License: assets/OFL.txt)
juce_add_binary_data(LucidFieldAssets HEADER_NAME "LucidFieldAssets.h" NAMESPACE assets SOURCES
    assets/LucidFieldSans-Light.ttf
    assets/LucidFieldSans-Regular.ttf
    assets/LucidFieldSans-Medium.ttf)
set_target_properties(LucidFieldAssets PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_sources(ClearXTC PRIVATE
    Source/PluginProcessor.cpp
    Source/PluginEditor.cpp
    Source/MeasurePanel.cpp
    Source/EarAimPanel.cpp
    Source/MeasureAudio.cpp)
# in-ear measurement in the panel: WASAPI (COM), Windows voice (SAPI), native updater (WinHTTP + BCrypt)
target_link_libraries(ClearXTC PRIVATE ole32 sapi advapi32 winhttp bcrypt userenv)

target_compile_definitions(ClearXTC PUBLIC
    LUCIDFIELD_VERSION_STR="${PROJECT_VERSION}"
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
    JUCE_VST3_CAN_REPLACE_VST2=0
    JUCE_DISPLAY_SPLASH_SCREEN=0)

target_link_libraries(ClearXTC
    PRIVATE juce::juce_audio_utils juce::juce_dsp LucidFieldAssets
    PUBLIC juce::juce_recommended_config_flags
           juce::juce_recommended_lto_flags
           juce::juce_recommended_warning_flags)

# Measured HRTFs (SADIE II, University of York, Apache-2.0, built by sadie_extract) are no longer
# embedded in the plugin: since 2026-12-18 it uses only the listener's own in-ear measurement. The
# file data/sadie_hrir.xtch stays for the design tests and the tools.

# Tool: extract horizontal-plane HRIRs from SADIE II zips
juce_add_console_app(sadie_extract PRODUCT_NAME "sadie_extract")
target_sources(sadie_extract PRIVATE tools/extract_sadie.cpp)
target_compile_definitions(sadie_extract PRIVATE JUCE_WEB_BROWSER=0 JUCE_USE_CURL=0)
target_link_libraries(sadie_extract PRIVATE juce::juce_audio_formats PUBLIC juce::juce_recommended_config_flags)

# Developer tool: plays test noise, records the real output (loopback) and checks that XTC is applied
add_executable(loopback_check tools/loopback_check.cpp)
target_include_directories(loopback_check PRIVATE Source)
target_link_libraries(loopback_check PRIVATE ole32)

# Stand-alone numerical test of the filter design (no JUCE needed)
add_executable(head_size_study tools/head_size_study.cpp)
target_include_directories(head_size_study PRIVATE Source)

add_executable(tuning_study tools/tuning_study.cpp)
target_include_directories(tuning_study PRIVATE Source)

add_executable(xtc_design_test tests/design_test.cpp)
target_include_directories(xtc_design_test PRIVATE Source)
target_compile_definitions(xtc_design_test PRIVATE CLEARXTC_HRTF_FILE="data/sadie_hrir.xtch")

# Ear-aimed webcam zero: arithmetic, signs, simulated listeners (no JUCE, no sound, no camera)
add_executable(ear_aim_test tests/ear_aim_test.cpp)
target_include_directories(ear_aim_test PRIVATE Source)

# A guided ear measurement in a simulated room, from the first word to the poses in the file (no JUCE, no sound device)
add_executable(guided_take_test tests/guided_take_test.cpp)
target_include_directories(guided_take_test PRIVATE Source)

# Developer tool: CPU cost of the filtering path (old stereo 4096-tap convolution vs delay + mono FIR)
juce_add_console_app(cpu_bench PRODUCT_NAME "cpu_bench")
target_sources(cpu_bench PRIVATE tools/cpu_bench.cpp)
target_include_directories(cpu_bench PRIVATE Source)
target_compile_definitions(cpu_bench PRIVATE JUCE_WEB_BROWSER=0 JUCE_USE_CURL=0)
target_link_libraries(cpu_bench PRIVATE juce::juce_dsp juce::juce_events
    PUBLIC juce::juce_recommended_config_flags juce::juce_recommended_lto_flags)

# Test: runs the real processor (startup, latency, large blocks, bypass, state) without a host.
# Links the plugin's shared code, so it reuses its JUCE build and configuration.
juce_add_console_app(processor_test PRODUCT_NAME "processor_test")
target_sources(processor_test PRIVATE tests/processor_test.cpp)
target_link_libraries(processor_test PRIVATE ClearXTC)
target_include_directories(processor_test PRIVATE Source $<TARGET_PROPERTY:ClearXTC,INCLUDE_DIRECTORIES>)
target_compile_definitions(processor_test PRIVATE $<TARGET_PROPERTY:ClearXTC,COMPILE_DEFINITIONS>)

# The measuring panel from its start button to the result. The test brings its own MeasureAudio.cpp: a pretend room and recorder
juce_add_console_app(panel_take_test PRODUCT_NAME "panel_take_test")
target_sources(panel_take_test PRIVATE tests/panel_take_test.cpp)
target_link_libraries(panel_take_test PRIVATE ClearXTC)
target_include_directories(panel_take_test PRIVATE Source $<TARGET_PROPERTY:ClearXTC,INCLUDE_DIRECTORIES>)
target_compile_definitions(panel_take_test PRIVATE $<TARGET_PROPERTY:ClearXTC,COMPILE_DEFINITIONS>)

# Personal measurement, command line (the panel does the same): plays sweeps, records in-ear mics
# (or reads a recorder's WAV), writes the "my ears" HRTF file; selftest for CI. Windows only; no JUCE.
add_executable(xtc_measure tools/xtc_measure.cpp Source/MeasureAudio.cpp)
target_include_directories(xtc_measure PRIVATE Source)
target_link_libraries(xtc_measure PRIVATE ole32 shell32 sapi advapi32)

# Native 120 Hz optical head-tracking companion daemon (Media Foundation + Windows.Media.FaceAnalysis,
# zero external DLLs; runs windowless in Session 1 and streams lock-free pose to audiodg.exe via shared memory).
configure_file(tools/LucidFieldTracker.rc.in "${CMAKE_CURRENT_BINARY_DIR}/LucidFieldTracker.rc" @ONLY)
add_executable(ClearXtcTracker WIN32 tools/xtc_tracker.cpp "${CMAKE_CURRENT_BINARY_DIR}/LucidFieldTracker.rc")
set_target_properties(ClearXtcTracker PROPERTIES OUTPUT_NAME "LucidFieldTracker")
# C++/WinRT needs coroutines. In C++17 it falls back to <experimental/coroutine>, which newer MSVC (Visual Studio 2026) refuses
target_compile_options(ClearXtcTracker PRIVATE /await:strict)
target_include_directories(ClearXtcTracker PRIVATE Source)
target_link_libraries(ClearXtcTracker PRIVATE mf mfplat mfreadwrite mfuuid ole32 advapi32 shell32 user32 gdi32 windowsapp winhttp bcrypt userenv)

if(TARGET ClearXTC_VST3)
    add_dependencies(ClearXTC_VST3 ClearXtcTracker)
    add_custom_command(TARGET ClearXTC_VST3 POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:ClearXtcTracker>"
            "$<TARGET_FILE_DIR:ClearXTC_VST3>/LucidFieldTracker.exe"
        COMMENT "Bundling LucidFieldTracker.exe alongside LucidField.vst3")
endif()

if(TARGET ClearXTC_Standalone)
    add_dependencies(ClearXTC_Standalone ClearXtcTracker)
    add_custom_command(TARGET ClearXTC_Standalone POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:ClearXtcTracker>"
            "$<TARGET_FILE_DIR:ClearXTC_Standalone>/LucidFieldTracker.exe"
        COMMENT "Bundling LucidFieldTracker.exe alongside LucidField.exe")
endif()
