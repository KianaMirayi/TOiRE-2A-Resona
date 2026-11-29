// ui.cpp: the face of the unit.
//
// The LA-2A's identity is the big VU meter, so that is what the 320 x 172 screen is spent
// on. The scale is a ring of dots along an elliptical arc (resona_ui_dots is made for
// exactly this), the pointer is a line from the pivot, and the two dials read out underneath
// in the hardware's own words: PEAK and GAIN.
//
//   SELECTOR  turn: choose which control CUSTOMIZE edits
//   CUSTOMIZE turn: move it      click: flip a switch      long press: back to default
//
// ui_draw reads the Dsp for the meter and never writes it; the ballistics run in process().
#include "ui.h"

#include <resona/math.h>

namespace {

const uint16_t kPanel = RESONA_RGB(26, 24, 22);
const uint16_t kCream = RESONA_RGB(232, 220, 190);
const uint16_t kDim   = RESONA_RGB(120, 110, 94);
const uint16_t kMark  = RESONA_RGB(166, 152, 126);
const uint16_t kAmber = RESONA_RGB(255, 186, 74);

constexpr float kPi = 3.14159265f;

// The meter arc: pivot below the visible scale, 112 degrees wide, symmetric about vertical.
constexpr int32_t kCx = 160;
constexpr int32_t kCy = 132;
constexpr int32_t kRx = 134;
constexpr int32_t kRy = 80;
constexpr int32_t kArcStart = 304;  // degrees clockwise from 12 o'clock: -56
constexpr int32_t kArcSweep = 112;

float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

void text_at(const resona_ui *ui, int32_t x, int32_t y, uint32_t scale, uint16_t color,
             const char *s)
{
    ui->text(ui->ctx, x, y, scale, color, s);
}

void text_centred(const resona_ui *ui, int32_t cx, int32_t y, uint32_t scale, uint16_t color,
                  const char *s)
{
    text_at(ui, cx - resona_ui_text_width(scale, s) / 2, y, scale, color, s);
}

void text_right(const resona_ui *ui, int32_t xr, int32_t y, uint32_t scale, uint16_t color,
                const char *s)
{
    text_at(ui, xr - resona_ui_text_width(scale, s), y, scale, color, s);
}

int put(char *dst, int at, const char *s)
{
    while (*s != 0 && at < 28) {
        dst[at++] = *s++;
    }
    dst[at] = 0;
    return at;
}

int put_num(char *dst, int at, float v, int decimals)
{
    at += resona_fmt_value(dst + at, 12, v, decimals);
    dst[at] = 0;
    return at;
}

// Where a reading sits on the scale: 0 is the left end, 1 is the right end.
//
// The two modes read in opposite directions, and that is not a mistake: a gain-reduction
// meter rests at the right and deflects left as it compresses, while a level meter rests at
// the left and deflects right as it gets louder.
float normForDb(const Dsp &d, float db)
{
    if (d.meterMode == 0u) {
        return 1.0f - clampf(-db / 20.0f, 0.0f, 1.0f);
    }
    return clampf((db + 20.0f) / 23.0f, 0.0f, 1.0f);  // 0 VU sits at -18 dBFS
}

void needlePoint(float norm, float reach, int32_t &x, int32_t &y)
{
    const float deg = -56.0f + norm * 112.0f;
    const float r = deg * (kPi / 180.0f);
    x = kCx + (int32_t)(reach * (float)kRx * resona_sinf(r));
    y = kCy - (int32_t)(reach * (float)kRy * resona_cosf(r));
}

// One detent of CUSTOMIZE for a parameter: switches step by one, IN TRIM by half a dB (the
// same step the parameter declares), and the rest by a fiftieth of their range.
float stepFor(uint32_t i)
{
    if (i == P_MTR_MODE || i == P_BYPASS) {
        return 1.0f;
    }
    if (i == P_IN_TRIM) {
        return 0.5f;
    }
    return (kParams[i].max - kParams[i].min) / 50.0f;
}

int nudge(Screen &s, int32_t detents)
{
    if (s.sel >= (uint32_t)P_COUNT) {
        return -1;
    }
    const uint32_t i = s.sel;
    float v = s.value[i] + (float)detents * stepFor(i);
    if (v < kParams[i].min) {
        v = kParams[i].min;
    }
    if (v > kParams[i].max) {
        v = kParams[i].max;
    }
    // Land on the step grid rather than accumulating float residue: a trim that reads
    // 15.300001 is just noise on the screen.
    const float step = stepFor(i);
    if (step > 0.0f) {
        v = kParams[i].min + (float)(int)((v - kParams[i].min) / step + 0.5f) * step;
    }
    s.value[i] = v;
    return (int)i;
}

int toggle(Screen &s)
{
    if (s.sel >= (uint32_t)P_COUNT) {
        return -1;
    }
    const uint32_t i = s.sel;
    if (i == P_BYPASS) {
        s.value[i] = s.value[i] >= 0.5f ? 0.0f : 1.0f;
        return (int)i;
    }
    if (i == P_MTR_MODE) {
        s.value[i] = s.value[i] >= 1.5f ? 0.0f : s.value[i] + 1.0f;
        return (int)i;
    }
    return -1;  // a click does nothing on a continuous control
}

int restore(Screen &s)
{
    if (s.sel >= (uint32_t)P_COUNT) {
        return -1;
    }
    s.value[s.sel] = kParams[s.sel].def;
    return (int)s.sel;
}

}  // namespace

void screen_init(Screen &s, const char *title)
{
    (void)title;  // the face carries its own name
    for (uint32_t i = 0; i < (uint32_t)P_COUNT; ++i) {
        s.value[i] = kParams[i].def;
    }
    s.sel = 0u;
    s.ticks = 0u;
}

void screen_set(Screen &s, uint32_t index, float value)
{
    if (index < (uint32_t)P_COUNT) {
        s.value[index] = value;
    }
}

void screen_tick(Screen &s)
{
    ++s.ticks;
}

float screen_value(const Screen &s, uint32_t index)
{
    return index < (uint32_t)P_COUNT ? s.value[index] : 0.0f;
}

int screen_event(Screen &s, const resona_event &e)
{
    if (e.input == RESONA_INPUT_SELECTOR) {
        if (e.kind == RESONA_EVENT_TURN) {
            int32_t v = (int32_t)s.sel + e.value;
            while (v < 0) {
                v += (int32_t)P_COUNT;
            }
            s.sel = (uint32_t)(v % (int32_t)P_COUNT);
        }
        return -1;  // SELECTOR only chooses; it publishes nothing
    }

    if (e.input == RESONA_INPUT_CUSTOMIZE) {
        if (e.kind == RESONA_EVENT_TURN) {
            return nudge(s, e.value);
        }
        if (e.kind == RESONA_EVENT_CLICK) {
            return toggle(s);
        }
        if (e.kind == RESONA_EVENT_LONG) {
            return restore(s);
        }
    }
    return -1;
}

void screen_draw(const Screen &s, const Dsp &d, const resona_ui *ui)
{
    const int32_t w = (int32_t)ui->width;
    char buf[24];

    ui->clear(ui->ctx, kPanel);

    // ---- name plate ---------------------------------------------------------
    ui->rect(ui->ctx, 0, 0, w, 1, kCream);
    text_at(ui, 10, 6, 2, kCream, "TOIRE-2A");
    text_right(ui, w - 10, 9, 1, kDim, "OPTICAL LEVELING");
    resona_ui_dotline(ui, 10, 26, w - 11, 26, 3, kDim);

    // ---- the meter ----------------------------------------------------------
    resona_ui_dots(ui, kCx, kCy, kRx, kRy, kArcStart, kArcSweep, 41, 41, 1, kDim);
    resona_ui_dots(ui, kCx, kCy, kRx, kRy, kArcStart, kArcSweep, 9, 9, 2, kCream);

    // Scale numbers, placed at the reading they name rather than at even angles.
    // In GR mode the readings are negative (0 down to -20), so the marks are too.
    if (d.meterMode == 0u) {
        static const float kDb[4] = {0.0f, -5.0f, -10.0f, -20.0f};
        static const char *const kLabel[4] = {"0", "5", "10", "20"};
        for (uint32_t i = 0; i < 4u; ++i) {
            int32_t x = 0;
            int32_t y = 0;
            needlePoint(normForDb(d, kDb[i]), 1.20f, x, y);
            text_centred(ui, x, y - 3, 1, kMark, kLabel[i]);
        }
    } else {
        static const float kDb[4] = {-20.0f, -12.0f, 0.0f, 3.0f};
        static const char *const kLabel[4] = {"-20", "-12", "0", "+3"};
        for (uint32_t i = 0; i < 4u; ++i) {
            int32_t x = 0;
            int32_t y = 0;
            needlePoint(normForDb(d, kDb[i]), 1.20f, x, y);
            text_centred(ui, x, y - 3, 1, kMark, kLabel[i]);
        }
    }

    {
        int32_t nx = kCx;
        int32_t ny = kCy;
        needlePoint(normForDb(d, d.vuDb), 0.94f, nx, ny);
        resona_ui_line(ui, kCx, kCy, nx, ny, kAmber);
        resona_ui_line(ui, kCx + 1, kCy, nx + 1, ny, kAmber);  // reads as a pointer, not a hair
        resona_ui_ellipse_fill(ui, kCx, kCy, 3, 3, kCream);
    }

    // ---- the dials and the needle reading -----------------------------------
    const int32_t lx[4] = {10, 78, 146, 214};
    text_at(ui, lx[0], 136, 1, s.sel == (uint32_t)P_PEAK ? kAmber : kDim, "PEAK");
    text_at(ui, lx[1], 136, 1, s.sel == (uint32_t)P_GAIN ? kAmber : kDim, "GAIN");
    text_at(ui, lx[2], 136, 1, s.sel == (uint32_t)P_IN_TRIM ? kAmber : kDim, "TRIM");
    text_at(ui, lx[3], 136, 1, kDim, d.meterMode == 0u ? "GR" : "LEVEL");

    resona_fmt_value(buf, 10, s.value[P_PEAK], 0);
    text_at(ui, lx[0], 145, 2, kCream, buf);
    resona_fmt_value(buf, 10, s.value[P_GAIN], 0);
    text_at(ui, lx[1], 145, 2, kCream, buf);

    // A trim carries its sign, and a decimal: the step is half a dB, so rounding to whole
    // numbers would make 4.5 and 5.0 read the same.
    {
        char num[12];
        int n = 0;
        resona_fmt_value(num, 12, s.value[P_IN_TRIM], 1);
        if (num[0] != '-' && s.value[P_IN_TRIM] > 0.0f) {
            buf[n++] = '+';  // a positive trim reads best with its sign; zero does not
        }
        for (int k = 0; num[k] != 0 && n < 10; ++k) {
            buf[n++] = num[k];
        }
        buf[n] = 0;
        text_at(ui, lx[2], 145, 2, kCream, buf);
    }

    // The reading is shown clamped to what the scale can express: with no signal the level
    // ballistics sit far below the left end, and "-84.0" would only look like a fault.
    {
        const float shown = d.meterMode == 0u ? clampf(d.vuDb, -20.0f, 0.0f)
                                              : clampf(d.vuDb, -20.0f, 60.0f);
        resona_fmt_value(buf, 10, shown, 1);
        text_at(ui, lx[3], 145, 2, kAmber, buf);
    }


    // ---- what CUSTOMIZE is editing -----------------------------------------
    {
        const uint32_t i = s.sel < (uint32_t)P_COUNT ? s.sel : 0u;
        const float span = kParams[i].max - kParams[i].min;
        const float frac = span > 0.0f ? (s.value[i] - kParams[i].min) / span : 0.0f;
        resona_ui_bar(ui, 10, 161, w - 20, 2, frac, kAmber, kDim);
    }

    {
        const uint32_t i = s.sel < (uint32_t)P_COUNT ? s.sel : 0u;
        int n = put(buf, 0, "EDIT ");
        n = put(buf, n, kParams[i].name);
        n = put(buf, n, " ");
        put_num(buf, n, s.value[i], i == P_PEAK || i == P_GAIN || i == P_BYPASS ? 0 : 1);
        text_at(ui, 10, 164, 1, kCream, buf);
    }

    {
        const char *mode = d.meterMode == 0u ? "GR" : (d.meterMode == 1u ? "LEVEL +10" : "LEVEL +4");
        text_right(ui, w - 10, 164, 1, d.bypass != 0u ? kDim : kAmber, mode);
        if (d.bypass != 0u) {
            text_right(ui, w - 78, 164, 1, kDim, "BYPASS");
        }
    }
}
