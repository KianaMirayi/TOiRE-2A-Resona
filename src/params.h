// params.h: the parameters of TOiRE-2A.
//
// The hardware's front panel is two dials and a meter switch, and that is what is exposed
// here, plus an input trim. The meter ballistics are fixed at the values that were found by
// playing the unit, not offered as controls: this is a pedal, not a channel strip.
//
// PEAK and GAIN are the plugin's own ranges and defaults wherever the plugin's defaults
// still make sense. They do not, quite: its factory state is PEAK 30 / GAIN 30, which is
// silent compression at instrument level. The defaults here are the ones that sound right on
// the Box out of the box.
#ifndef PARAMS_H
#define PARAMS_H

#include <stdint.h>

#include <resona/module.h>

// One name per parameter, in the order of kParams. Keep P_COUNT last.
enum Param : uint32_t {
    P_PEAK,      // Peak Reduction dial, 0..100 (the hardware scale)
    P_GAIN,      // Gain dial, 0..100, mapped to makeup dB by a measured table
    P_IN_TRIM,   // input gain into the compressor and its sidechain, dB
    P_MTR_MODE,  // 0 = GR, 1 = Output +10, 2 = Output +4
    P_BYPASS,
    P_COUNT,
};

// name (12 characters at most), minimum, maximum, default, unit
const resona_param kParams[P_COUNT] = {
    {"PEAK", 0.0f, 100.0f, 66.0f, ""},
    {"GAIN", 0.0f, 100.0f, 36.0f, ""},
    {"IN TRIM", -12.0f, 24.0f, 0.0f, "dB"},
    {"MTR MODE", 0.0f, 2.0f, 0.0f, ""},
    {"BYPASS", 0.0f, 1.0f, 0.0f, ""},
};

// The plugin's meter switch: "Gain Reduction", "Output +10", "Output +4", shortened to the
// 12 characters the device can show.
const char *const kMeterModeNames[] = {"GAIN RED", "LEVEL +10", "LEVEL +4"};

// How each control moves and how it is shown. Without this table the host gives every
// parameter a continuous linear control, which is wrong for a switch.
//   PEAK / GAIN            continuous, like the pots they model
//                          (the plugin steps them at 0.1)
//   IN TRIM                half a dB: fine enough to trim, coarse enough to move
//   MTR MODE               three named choices
//   BYPASS                 off or on
const resona_param_ext kParamExt[P_COUNT] = {
    {0u, 0.0f, 0u, nullptr},
    {0u, 0.0f, 0u, nullptr},
    {RESONA_PARAM_STEPPED, 0.5f, 0u, nullptr},
    {RESONA_PARAM_CHOICE, 0.0f, 3u, kMeterModeNames},
    {RESONA_PARAM_TOGGLE, 0.0f, 0u, nullptr},
};

#endif
