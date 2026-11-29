// face_film.cpp: run the real screen over a recording and write one frame per slice.
//
// The Simulator draws the effect's screen in a process that never sees audio, and Listen
// plays audio in a process that has no screen. This tool closes that gap offline: it feeds
// a WAV (or a synthesised phrase) through dsp_process() and calls the module's own
// screen_draw() every 66 ms, into an RGB565-ish rasteriser, so the needle you would see on
// a Box can be inspected on a computer.
//
// The drawing code is not reimplemented: screen_draw() is the same function the device runs.
// Only the host side of resona_ui is written here, from the contracts in module.h and the
// glyph table in the SDK's font/font5x7.inc.
//
// Not part of the pack.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "ui.h"

namespace {

// ---- the canvas -----------------------------------------------------------------------

struct Canvas {
    int w;
    int h;
    std::vector<unsigned char> px;  // RGB888
};

Canvas g_canvas;

void unpack(uint16_t c, unsigned char &r, unsigned char &g, unsigned char &b)
{
    r = (unsigned char)((((c >> 11) & 0x1Fu) * 255u) / 31u);
    g = (unsigned char)((((c >> 5) & 0x3Fu) * 255u) / 63u);
    b = (unsigned char)(((c & 0x1Fu) * 255u) / 31u);
}

void put(int32_t x, int32_t y, uint16_t color)
{
    if (x < 0 || y < 0 || x >= g_canvas.w || y >= g_canvas.h) {
        return;
    }
    unsigned char r, g, b;
    unpack(color, r, g, b);
    const size_t i = ((size_t)y * (size_t)g_canvas.w + (size_t)x) * 3u;
    g_canvas.px[i] = r;
    g_canvas.px[i + 1] = g;
    g_canvas.px[i + 2] = b;
}

// ---- the 5x7 face ---------------------------------------------------------------------

struct Glyph {
    char cp;
    unsigned char rows[7];
};

const Glyph kFont[] = {
#include "font5x7.inc"
};

const Glyph *glyphFor(char c)
{
    if (c >= 'a' && c <= 'z') {
        c = (char)(c - 'a' + 'A');
    }
    const int n = (int)(sizeof kFont / sizeof kFont[0]);
    for (int i = 0; i < n; ++i) {
        if (kFont[i].cp == c) {
            return &kFont[i];
        }
    }
    for (int i = 0; i < n; ++i) {
        if (kFont[i].cp == '?') {
            return &kFont[i];
        }
    }
    return nullptr;
}

// ---- resona_ui callbacks --------------------------------------------------------------

void cb_clear(void *, uint16_t color)
{
    for (int y = 0; y < g_canvas.h; ++y) {
        for (int x = 0; x < g_canvas.w; ++x) {
            put(x, y, color);
        }
    }
}

void cb_rect(void *, int32_t x, int32_t y, int32_t w, int32_t h, uint16_t color)
{
    for (int32_t j = 0; j < h; ++j) {
        for (int32_t i = 0; i < w; ++i) {
            put(x + i, y + j, color);
        }
    }
}

void cb_text(void *, int32_t x, int32_t y, uint32_t scale, uint16_t color, const char *s)
{
    if (scale < 1u) {
        scale = 1u;
    }
    int32_t pen = x;
    for (const char *p = s; *p != 0; ++p) {
        const Glyph *gl = glyphFor(*p);
        if (gl != nullptr) {
            for (int row = 0; row < 7; ++row) {
                const unsigned char bits = gl->rows[row];
                for (int col = 0; col < 5; ++col) {
                    if ((bits & (0x10u >> col)) != 0u) {
                        for (uint32_t sy = 0; sy < scale; ++sy) {
                            for (uint32_t sx = 0; sx < scale; ++sx) {
                                put(pen + col * (int32_t)scale + (int32_t)sx,
                                    y + row * (int32_t)scale + (int32_t)sy, color);
                            }
                        }
                    }
                }
            }
        }
        pen += 6 * (int32_t)scale;  // the host advances 6 * scale per character
    }
}

void cb_line(void *, int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint16_t color)
{
    const int32_t dx = labs(x1 - x0);
    const int32_t dy = -labs(y1 - y0);
    const int32_t sx = x0 < x1 ? 1 : -1;
    const int32_t sy = y0 < y1 ? 1 : -1;
    int32_t err = dx + dy;
    int32_t x = x0;
    int32_t y = y0;
    for (;;) {
        put(x, y, color);
        if (x == x1 && y == y1) {
            break;
        }
        const int32_t e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y += sy;
        }
    }
}

void cb_ellipse(void *, int32_t cx, int32_t cy, int32_t rx, int32_t ry, uint16_t color)
{
    if (rx <= 0 || ry <= 0) {
        cb_line(nullptr, cx - rx, cy - ry, cx + rx, cy + ry, color);
        return;
    }
    const int32_t steps = 2 * (rx > ry ? rx : ry) + 4;
    for (int32_t i = 0; i < steps; ++i) {
        const double a = 6.283185307179586 * (double)i / (double)steps;
        put(cx + (int32_t)lround((double)rx * cos(a)), cy + (int32_t)lround((double)ry * sin(a)),
            color);
    }
}

void cb_ellipse_fill(void *, int32_t cx, int32_t cy, int32_t rx, int32_t ry, uint16_t color)
{
    for (int32_t y = -ry; y <= ry; ++y) {
        const double t = 1.0 - ((double)y * (double)y) / ((double)ry * (double)ry);
        if (t < 0.0) {
            continue;
        }
        const int32_t half = (int32_t)lround((double)rx * std::sqrt(t));
        for (int32_t x = -half; x <= half; ++x) {
            put(cx + x, cy + y, color);
        }
    }
}

void cb_dots(void *, int32_t cx, int32_t cy, int32_t rx, int32_t ry, int32_t start_deg,
             int32_t sweep_deg, uint32_t count, uint32_t show, uint32_t size, uint16_t color)
{
    if (count == 0u || size == 0u) {
        return;
    }
    const bool full = (sweep_deg == 360 || sweep_deg == -360);
    const double div = full ? (double)count : (double)(count - 1u);
    if (div <= 0.0) {
        return;
    }
    const int32_t half = (int32_t)size / 2;
    for (uint32_t i = 0; i < count && i < show; ++i) {
        const double deg = (double)start_deg + (double)sweep_deg * (double)i / div;
        const double rad = deg * 3.141592653589793 / 180.0;
        const int32_t x = cx + (int32_t)lround((double)rx * std::sin(rad));
        const int32_t y = cy - (int32_t)lround((double)ry * std::cos(rad));
        for (int32_t dy = -half; dy < (int32_t)size - half; ++dy) {
            for (int32_t dx = -half; dx < (int32_t)size - half; ++dx) {
                put(x + dx, y + dy, color);
            }
        }
    }
}

void cb_poly(void *, const int16_t *xy, uint32_t n, uint16_t color)
{
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t j = (i + 1u) % n;
        cb_line(nullptr, xy[2 * i], xy[2 * i + 1], xy[2 * j], xy[2 * j + 1], color);
    }
}

// Convex fill by scanline. The face does not use it yet; kept so a later screen can.
void cb_poly_fill(void *, const int16_t *xy, uint32_t n, uint16_t color)
{
    int32_t y0 = xy[1], y1 = xy[1];
    for (uint32_t i = 0; i < n; ++i) {
        if (xy[2 * i + 1] < y0) y0 = xy[2 * i + 1];
        if (xy[2 * i + 1] > y1) y1 = xy[2 * i + 1];
    }
    for (int32_t y = y0; y <= y1; ++y) {
        int32_t lo = 320, hi = -1;
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t j = (i + 1u) % n;
            const int32_t ya = xy[2 * i + 1], yb = xy[2 * j + 1];
            const int32_t xa = xy[2 * i], xb = xy[2 * j];
            if ((y >= ya && y <= yb) || (y >= yb && y <= ya)) {
                if (ya == yb) {
                    if (xa < lo) lo = xa;
                    if (xb > hi) hi = xb;
                } else {
                    const int32_t x = xa + (int32_t)((double)(y - ya) * (double)(xb - xa) /
                                                     (double)(yb - ya));
                    if (x < lo) lo = x;
                    if (x > hi) hi = x;
                }
            }
        }
        for (int32_t x = lo; x <= hi; ++x) {
            put(x, y, color);
        }
    }
}

void cb_dotline(void *, int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t step,
                uint16_t color)
{
    if (step == 0u) {
        step = 1u;
    }
    const int32_t dx = labs(x1 - x0);
    const int32_t dy = -labs(y1 - y0);
    const int32_t sx = x0 < x1 ? 1 : -1;
    const int32_t sy = y0 < y1 ? 1 : -1;
    int32_t err = dx + dy;
    int32_t x = x0;
    int32_t y = y0;
    uint32_t i = 0u;
    for (;;) {
        if (i % step == 0u) {
            put(x, y, color);
        }
        ++i;
        if (x == x1 && y == y1) {
            break;
        }
        const int32_t e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y += sy;
        }
    }
}

resona_ui makeUi()
{
    resona_ui ui;
    std::memset(&ui, 0, sizeof ui);
    ui.width = (uint16_t)g_canvas.w;
    ui.height = (uint16_t)g_canvas.h;
    ui.ext = RESONA_UI_EXT_MAGIC;
    ui.clear = cb_clear;
    ui.rect = cb_rect;
    ui.text = cb_text;
    ui.line = cb_line;
    ui.ellipse = cb_ellipse;
    ui.ellipse_fill = cb_ellipse_fill;
    ui.dots = cb_dots;
    ui.poly = cb_poly;
    ui.poly_fill = cb_poly_fill;
    ui.dotline = cb_dotline;
    return ui;
}

// ---- files ----------------------------------------------------------------------------

void writeBmp(const char *path)
{
    const int w = g_canvas.w;
    const int h = g_canvas.h;
    const int rowBytes = (w * 3 + 3) & ~3;
    const int dataBytes = rowBytes * h;
    const int fileBytes = 54 + dataBytes;

    unsigned char header[54] = {0};
    header[0] = 'B';
    header[1] = 'M';
    header[2] = (unsigned char)(fileBytes & 0xFF);
    header[3] = (unsigned char)((fileBytes >> 8) & 0xFF);
    header[4] = (unsigned char)((fileBytes >> 16) & 0xFF);
    header[5] = (unsigned char)((fileBytes >> 24) & 0xFF);
    header[10] = 54;
    header[14] = 40;
    header[18] = (unsigned char)(w & 0xFF);
    header[19] = (unsigned char)((w >> 8) & 0xFF);
    header[22] = (unsigned char)(h & 0xFF);
    header[23] = (unsigned char)((h >> 8) & 0xFF);
    header[26] = 1;
    header[28] = 24;

    FILE *f = std::fopen(path, "wb");
    if (f == nullptr) {
        return;
    }
    std::fwrite(header, 1, 54, f);
    std::vector<unsigned char> row((size_t)rowBytes, 0);
    for (int y = h - 1; y >= 0; --y) {  // BMP rows are bottom-up
        for (int x = 0; x < w; ++x) {
            const size_t i = ((size_t)y * (size_t)w + (size_t)x) * 3u;
            row[(size_t)x * 3u + 0u] = g_canvas.px[i + 2u];  // B
            row[(size_t)x * 3u + 1u] = g_canvas.px[i + 1u];  // G
            row[(size_t)x * 3u + 2u] = g_canvas.px[i + 0u];  // R
        }
        std::fwrite(row.data(), 1, (size_t)rowBytes, f);
    }
    std::fclose(f);
}

uint32_t rd32(const unsigned char *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
uint16_t rd16(const unsigned char *p) { return (uint16_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8)); }

// Reads a WAV into mono float at 48 kHz. Linear resampling; good enough for a picture.
bool loadWav(const char *path, std::vector<float> &out, std::string &note)
{
    FILE *f = std::fopen(path, "rb");
    if (f == nullptr) {
        note = "cannot open";
        return false;
    }
    std::vector<unsigned char> buf;
    std::fseek(f, 0, SEEK_END);
    const long size = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    buf.resize((size_t)size);
    std::fread(buf.data(), 1, (size_t)size, f);
    std::fclose(f);

    if (buf.size() < 44 || std::memcmp(buf.data(), "RIFF", 4) != 0 ||
        std::memcmp(buf.data() + 8, "WAVE", 4) != 0) {
        note = "not a RIFF/WAVE file";
        return false;
    }

    uint16_t format = 0, channels = 0, bits = 0;
    uint32_t rate = 0;
    size_t dataAt = 0, dataLen = 0;

    size_t at = 12;
    while (at + 8 <= buf.size()) {
        const uint32_t len = rd32(&buf[at + 4]);
        const char *id = (const char *)&buf[at];
        if (std::memcmp(id, "fmt ", 4) == 0) {
            format = rd16(&buf[at + 8]);
            channels = rd16(&buf[at + 10]);
            rate = rd32(&buf[at + 12]);
            bits = rd16(&buf[at + 22]);
        } else if (std::memcmp(id, "data", 4) == 0) {
            dataAt = at + 8;
            dataLen = len;
        }
        at += 8 + len + (len & 1u);
    }
    if (dataAt == 0 || channels == 0 || rate == 0) {
        note = "no fmt/data chunk";
        return false;
    }
    if (dataAt + dataLen > buf.size()) {
        dataLen = buf.size() - dataAt;
    }

    const size_t bytesPer = (size_t)(bits / 8u);
    const size_t frames = dataLen / (bytesPer * (size_t)channels);
    std::vector<float> mono(frames, 0.0f);
    for (size_t i = 0; i < frames; ++i) {
        float sum = 0.0f;
        for (uint16_t c = 0; c < channels; ++c) {
            const unsigned char *p = &buf[dataAt + (i * (size_t)channels + c) * bytesPer];
            if (format == 3u && bits == 32u) {
                float v;
                std::memcpy(&v, p, 4);
                sum += v;
            } else if (bits == 16u) {
                sum += (float)(int16_t)rd16(p) / 32768.0f;
            } else if (bits == 24u) {
                int32_t v = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16));
                if ((v & 0x800000) != 0) v -= 0x1000000;
                sum += (float)v / 8388608.0f;
            } else if (bits == 32u) {
                sum += (float)(int32_t)rd32(p) / 2147483648.0f;
            }
        }
        mono[i] = sum / (float)channels;
    }

    if (rate == 48000u) {
        out = mono;
    } else {
        const double step = (double)rate / 48000.0;
        const size_t n = (size_t)((double)frames / step);
        out.assign(n, 0.0f);
        for (size_t i = 0; i < n; ++i) {
            const double src = (double)i * step;
            const size_t i0 = (size_t)src;
            const size_t i1 = i0 + 1 < frames ? i0 + 1 : i0;
            const double t = src - (double)i0;
            out[i] = (float)((1.0 - t) * (double)mono[i0] + t * (double)mono[i1]);
        }
    }

    char tmp[96];
    std::snprintf(tmp, sizeof tmp, "%u Hz, %u ch, %u bit", (unsigned)rate, (unsigned)channels,
                  (unsigned)bits);
    note = tmp;
    return true;
}

// A guitar-ish phrase, used when no WAV is given: six plucked notes with gaps, so the
// needle has something to attach to and something to let go of.
std::vector<float> makePhrase(double seconds)
{
    const int rate = 48000;
    std::vector<float> s((size_t)(seconds * rate), 0.0f);
    const double freq[6] = {82.41, 110.00, 146.83, 196.00, 246.94, 329.63};
    const double amp[6] = {0.55, 0.35, 0.42, 0.22, 0.30, 0.16};
    for (int n = 0; n < 6; ++n) {
        const double start = 0.30 + n * 1.10;
        const double len = (n == 5) ? 1.6 : 0.85;
        for (int i = 0; i < (int)(len * rate); ++i) {
            const size_t at = (size_t)(start * rate) + (size_t)i;
            if (at >= s.size()) break;
            const double t = (double)i / rate;
            const double env = (1.0 - std::exp(-t * 900.0)) * std::exp(-t * 2.4);
            double v = 0.0;
            for (int h = 1; h <= 6; ++h) {
                v += std::sin(6.283185307179586 * freq[n] * h * t) / (double)(h * h);
            }
            s[at] += (float)(amp[n] * env * v);
        }
    }
    return s;
}

}  // namespace

int main(int argc, char **argv)
{
    const char *outDir = (argc > 1) ? argv[1] : ".";
    const char *wavPath = (argc > 2) ? argv[2] : nullptr;
    const double everyMs = (argc > 3) ? std::atof(argv[3]) : 66.0;

    std::vector<float> signal;
    std::string note;
    if (wavPath != nullptr) {
        if (!loadWav(wavPath, signal, note)) {
            std::printf("cannot read %s: %s\n", wavPath, note.c_str());
            return 1;
        }
        std::printf("input : %s (%s, %.2f s)\n", wavPath, note.c_str(),
                    (double)signal.size() / 48000.0);
    } else {
        signal = makePhrase(7.5);
        std::printf("input : synthesised phrase, %.2f s\n", (double)signal.size() / 48000.0);
    }

    g_canvas.w = 320;
    g_canvas.h = 172;
    g_canvas.px.assign((size_t)g_canvas.w * (size_t)g_canvas.h * 3u, 0);
    const resona_ui ui = makeUi();

    Dsp d;
    std::memset(&d, 0, sizeof d);
    dsp_init(d);
    dsp_param(d, P_PEAK, 50.0f);
    dsp_param(d, P_GAIN, 40.0f);

    Screen screen;
    screen_init(screen, "TOIRE-2A");

    const uint32_t block = 64u;
    const size_t frameSamples = (size_t)(everyMs * 0.001 * 48000.0);
    size_t nextFrame = 0;
    int frames = 0;
    float deepest = 0.0f;

    std::vector<float> in(block, 0.0f);
    std::vector<float> out(block, 0.0f);

    for (size_t at = 0; at < signal.size(); at += block) {
        for (uint32_t i = 0; i < block; ++i) {
            const size_t k = at + i;
            in[i] = (k < signal.size()) ? signal[k] : 0.0f;
        }
        dsp_process(d, in.data(), out.data(), block);

        if (d.vuDb < deepest) {
            deepest = d.vuDb;
        }

        if (at >= nextFrame) {
            screen_draw(screen, d, &ui);
            char path[512];
            std::snprintf(path, sizeof path, "%s\\frame-%03d.bmp", outDir, frames);
            writeBmp(path);
            std::printf("  frame %3d  t=%6.3f s  GR %6.2f dB\n", frames,
                        (double)at / 48000.0, (double)d.vuDb);
            ++frames;
            nextFrame += frameSamples;
        }
    }

    std::printf("\n%d frames, deepest gain reduction %.2f dB\n", frames, (double)deepest);
    return 0;
}
