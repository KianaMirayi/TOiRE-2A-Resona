// ui.h: the face of the unit, and the two encoders.
//
// Screen holds only plain values: every parameter mirrored, plus which one the encoders are
// editing. The VU reading is not copied here — the screen reads it from the Dsp, so there is
// one source of truth and ui_draw still only reads.
#ifndef UI_H
#define UI_H

#include <resona/module.h>
#include <resona/ui.h>

#include "dsp.h"
#include "params.h"

struct Screen {
    float value[P_COUNT];  // every parameter, mirrored so the face can draw it
    uint32_t sel;          // which parameter CUSTOMIZE edits
    uint32_t ticks;        // heartbeat, raised from process()
};

void screen_init(Screen &s, const char *title);
void screen_set(Screen &s, uint32_t index, float value);   // a parameter changed from outside
void screen_tick(Screen &s);
void screen_draw(const Screen &s, const Dsp &d, const resona_ui *ui);
int screen_event(Screen &s, const resona_event &e);        // the index of the parameter changed, or -1
float screen_value(const Screen &s, uint32_t index);

#endif
