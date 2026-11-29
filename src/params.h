// params.h: the parameters of TOiRE-2A.
//
// Four controls. The hardware has two dials and a meter switch; this is a pedal for a guitar
// or a bass, so the meter always reads gain reduction and the switch is gone. The meter's
// ballistics are fixed at the values found by playing the unit — they are the movement's own
// inertia, not a control.
//
// PEAK and GAIN keep the plugin's ranges. Their defaults do not: the plugin's factory state
// is PEAK 30 / GAIN 30, which is silent compression at instrument level, so these are the
// ones that work on the Box out of the box.
#ifndef PARAMS_H
#define PARAMS_H

#include <stdint.h>

#include <resona/module.h>

// One name per parameter, in the order of kParams. Keep P_COUNT last.
enum Param : uint32_t {
    P_PEAK,      // Peak Reduction dial, 0..100 (the hardware scale)
    P_GAIN,      // Gain dial, 0..100, mapped to makeup dB by a measured table
    P_IN_TRIM,   // input gain into the compressor and its sidechain, dB
    P_BYPASS,
    P_COUNT,
};

// name (12 characters at most), minimum, maximum, default, unit
const resona_param kParams[P_COUNT] = {
    {"PEAK", 0.0f, 100.0f, 66.0f, ""},
    {"GAIN", 0.0f, 100.0f, 36.0f, ""},
    {"IN TRIM", -12.0f, 24.0f, 0.0f, "dB"},
    {"BYPASS", 0.0f, 1.0f, 0.0f, ""},
};

// How each control moves and how it is shown. Without this table the host gives every
// parameter a continuous linear control, which is wrong for a switch.
//   PEAK / GAIN  continuous, like the pots they model (the plugin steps them at 0.1)
//   IN TRIM      half a dB: fine enough to trim, coarse enough to move
//   BYPASS       off or on
const resona_param_ext kParamExt[P_COUNT] = {
    {0u, 0.0f, 0u, nullptr},
    {0u, 0.0f, 0u, nullptr},
    {RESONA_PARAM_STEPPED, 0.5f, 0u, nullptr},
    {RESONA_PARAM_TOGGLE, 0.0f, 0u, nullptr},
};

#endif
