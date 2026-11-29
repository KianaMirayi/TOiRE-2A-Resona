// dsp.h: what the algorithm remembers, and the entry points main.cpp calls.
//
// The whole LA-2A state is about fifty floats: three sidechain biquads, a handful of
// detector states and the meter ballistics. There is no delay line and no buffer, which is
// why this algorithm fits the Box's memory without asking for PSRAM.
#ifndef DSP_H
#define DSP_H

#include <stdint.h>

#include "params.h"

struct Dsp {
    // ---- Sidechain: three cascaded biquads (measured UAD H(f) fit, RMS 0.22 dB) ----
    float scB0[3], scB1[3], scB2[3], scA1[3], scA2[3];
    float scZ1[3], scZ2[3];

    // ---- Control-rate coefficients: computed in dsp_init / dsp_param, never per sample ----
    float cAtkFast;
    float cAtkSlow;
    float cMemRise;
    float cMemFall;
    // ---- Gains: dsp_param writes the target, process() ramps to it over one block ----
    // A step in a gain is a full-scale discontinuity, and it clicks. The plugin ramps within
    // the block for exactly this reason; the Box re-sends parameters often enough that the
    // unsmoothed version clicked continuously.
    float inputGain;        // preamp trim, linear: feeds both the divider and the sidechain
    float targetInputGain;
    float peakDrive;        // sidechain drive, linear
    float targetPeakDrive;
    float makeupGain;       // output make-up, linear
    float targetMakeupGain;

    // ---- Signal state ----
    float brightFast;   // EL panel, fast segment
    float brightSlow;   // CdS, slow segment
    float r1;           // light memory: how much light has accumulated
    float currentGain;
    float lastGrDb;
    float dcState;
    float dcPrev;
    // The sidechain reads the previous sample's gain-reduced signal. This lives in the
    // state, not in process(): the Box changes block size between calls, and a per-block
    // reset would make the sound depend on the block size.
    float feedback;

    // ---- Meter (the VU ballistic lives here because ui_draw must only read) ----
    float meterS1;
    float meterS2;
    float vuDb;        // what the screen shows
    uint32_t bypass;
    float bypassAmount;  // 0 = fully processed, 1 = fully dry; faded, never switched
};

void dsp_init(Dsp &d);                                  // once, when the module loads
void dsp_reset(Dsp &d);                                 // clear the signal history, keep the settings
void dsp_param(Dsp &d, uint32_t index, float value);    // a parameter changed (also once at start)
void dsp_process(Dsp &d, const float *in, float *out, uint32_t frames);

#endif
