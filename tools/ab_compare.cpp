// ab_compare.cpp: run the desktop LA2ACompressor and the Resona port side by side.
//
// This file is not part of the pack. It exists to answer one question before anything is
// installed on a Box: does the port compute the same numbers as the plugin it came from?
// It also measures the one deliberate difference (the sidechain feedback now survives a
// block boundary), by running each build at two block sizes.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include <resona/math.h>

#include "LA2ACompressor.h"
#include "dsp.h"

namespace {

// Copied verbatim from PluginProcessor.cpp so the two sides get the same dial mapping.
constexpr int kGainPts = 14;
const float kGainDial[kGainPts] = {0, 5, 10, 15, 20, 25, 30, 40, 50, 60, 70, 80, 90, 100};
const float kGainDb[kGainPts] = {-100.0f, -59.59f, -10.55f, -4.46f, -0.32f, 2.57f,
                                 5.49f, 11.06f, 14.50f, 18.43f, 24.95f, 31.46f,
                                 36.29f, 37.70f};

float dialToGainDb(float dial)
{
    dial = dial < 0.0f ? 0.0f : (dial > 100.0f ? 100.0f : dial);
    for (int i = 1; i < kGainPts; ++i) {
        if (dial <= kGainDial[i]) {
            const float t = (dial - kGainDial[i - 1]) / (kGainDial[i] - kGainDial[i - 1]);
            return kGainDb[i - 1] + t * (kGainDb[i] - kGainDb[i - 1]);
        }
    }
    return kGainDb[kGainPts - 1];
}

constexpr int kRate = 48000;
constexpr int kTotal = kRate * 2;  // two seconds

// Silence, a loud tone, a quiet tone, silence: exercises attack and both release segments.
std::vector<float> makeSignal()
{
    std::vector<float> s(kTotal, 0.0f);
    for (int n = 0; n < kTotal; ++n) {
        const double t = (double)n / kRate;
        double a = 0.0;
        if (t >= 0.25 && t < 0.75) {
            a = 0.50;
        } else if (t >= 0.75 && t < 1.25) {
            a = 0.30;
        }
        s[n] = (float)(a * std::sin(2.0 * 3.14159265358979 * 1000.0 * t));
    }
    return s;
}

std::vector<float> runDesktop(const std::vector<float> &in, int block, float peakDial,
                              float gainDial)
{
    toreia2a::LA2ACompressor c;
    c.prepare(48000.0);
    c.setPeakReduction(peakDial * 0.01f);
    c.setMakeupGainDb(dialToGainDb(gainDial));

    std::vector<float> buf = in;
    for (int off = 0; off < kTotal; off += block) {
        const int n = (off + block <= kTotal) ? block : (kTotal - off);
        float *ch[1] = {buf.data() + off};
        c.process(ch, 1, n);
    }
    return buf;
}

std::vector<float> runPort(const std::vector<float> &in, int block, float peakDial,
                           float gainDial)
{
    Dsp d;
    std::memset(&d, 0, sizeof(d));
    dsp_init(d);
    dsp_param(d, P_PEAK, peakDial);
    dsp_param(d, P_GAIN, gainDial);
    dsp_param(d, P_IN_TRIM, 0.0f);  // the plugin has no input trim: compare at unity

    std::vector<float> out(kTotal, 0.0f);
    for (int off = 0; off < kTotal; off += block) {
        const int n = (off + block <= kTotal) ? block : (kTotal - off);
        dsp_process(d, in.data() + off, out.data() + off, (uint32_t)n);
    }
    return out;
}

void compare(const char *label, const std::vector<float> &a, const std::vector<float> &b)
{
    double sum = 0.0;
    float peak = 0.0f;
    int firstDiff = -1;
    for (int n = 0; n < kTotal; ++n) {
        const float e = a[n] - b[n];
        sum += (double)e * e;
        const float ae = std::fabs(e);
        if (ae > peak) {
            peak = ae;
        }
        if (firstDiff < 0 && ae > 1.0e-6f) {
            firstDiff = n;
        }
    }
    const double rms = std::sqrt(sum / kTotal);
    std::printf("%-42s rms %.3e  peak %.3e  first>1e-6 @ %d\n", label, rms, (double)peak,
                firstDiff);
}


// ---- how sensitive is PEAK, really? ---------------------------------------------------
// The same question asked on the box: at what input level does a given PEAK setting start
// to compress? Both builds, same signal, so a difference is the port's fault.

std::vector<float> scaledTo(const std::vector<float> &s, float peakDbfs)
{
    float m = 0.0f;
    for (float v : s) {
        if (std::fabs(v) > m) m = std::fabs(v);
    }
    const float target = std::pow(10.0f, peakDbfs / 20.0f);
    const float g = (m > 1e-9f) ? target / m : 0.0f;
    std::vector<float> o(s.size());
    for (size_t i = 0; i < s.size(); ++i) o[i] = s[i] * g;
    return o;
}

float desktopMaxGr(const std::vector<float> &in, float peakDial, float gainDial)
{
    toreia2a::LA2ACompressor c;
    c.prepare(48000.0);
    c.setPeakReduction(peakDial * 0.01f);
    c.setMakeupGainDb(dialToGainDb(gainDial));
    std::vector<float> buf = in;
    float worst = 0.0f;
    for (int off = 0; off < (int)buf.size(); off += 64) {
        const int n = ((int)buf.size() - off < 64) ? (int)buf.size() - off : 64;
        float *ch[1] = {buf.data() + off};
        const float g = c.process(ch, 1, n);
        if (g < worst) worst = g;
    }
    return worst;
}

float portMaxGr(const std::vector<float> &in, float peakDial, float gainDial)
{
    Dsp d;
    std::memset(&d, 0, sizeof(d));
    dsp_init(d);
    dsp_param(d, P_PEAK, peakDial);
    dsp_param(d, P_GAIN, gainDial);
    dsp_param(d, P_IN_TRIM, 0.0f);  // the plugin has no input trim: compare at unity
    std::vector<float> out(in.size(), 0.0f);
    float worst = 0.0f;
    for (int off = 0; off < (int)in.size(); off += 64) {
        const int n = ((int)in.size() - off < 64) ? (int)in.size() - off : 64;
        dsp_process(d, in.data() + off, out.data() + off, (uint32_t)n);
        if (d.lastGrDb < worst) worst = d.lastGrDb;
    }
    return worst;
}

void sweepPeak()
{    const std::vector<float> base = makeSignal();
    const float levels[4] = {-30.0f, -20.0f, -12.0f, -6.0f};
    const float dials[9] = {10.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 100.0f};

    std::printf("\nPEAK sensitivity: deepest gain reduction, 1 kHz tone, Gain 30\n");
    for (int li = 0; li < 4; ++li) {
        const std::vector<float> sig = scaledTo(base, levels[li]);
        std::printf("\n  input peak %.0f dBFS\n", (double)levels[li]);
        std::printf("    dial ");
        for (int i = 0; i < 9; ++i) std::printf("%6.0f", (double)dials[i]);
        std::printf("\n    desk ");
        for (int i = 0; i < 9; ++i) {
            std::printf("%6.1f", (double)desktopMaxGr(sig, dials[i], 30.0f));
        }
        std::printf("\n    port ");
        for (int i = 0; i < 9; ++i) {
            std::printf("%6.1f", (double)portMaxGr(sig, dials[i], 30.0f));
        }
        std::printf("\n");
    }

    // The input trim is our addition, so only the port has it. This is where the PEAK dial
    // starts to bite at the quiet level measured above.
    const std::vector<float> quiet = scaledTo(base, -12.0f);
    const float trims[3] = {0.0f, 12.0f, 24.0f};
    std::printf("\nIN TRIM at a -12 dBFS input, deepest gain reduction\n");
    std::printf("    dial ");
    for (int i = 0; i < 9; ++i) {
        std::printf("%6.0f", (double)dials[i]);
    }
    std::printf("\n");
    for (int ti = 0; ti < 3; ++ti) {
        std::printf("  %+5.0f ", (double)trims[ti]);
        for (int i = 0; i < 9; ++i) {
            Dsp d;
            std::memset(&d, 0, sizeof(d));
            dsp_init(d);
            dsp_param(d, P_PEAK, dials[i]);
            dsp_param(d, P_GAIN, 30.0f);
            dsp_param(d, P_IN_TRIM, trims[ti]);
            std::vector<float> out(quiet.size(), 0.0f);
            float worst = 0.0f;
            for (int off = 0; off < (int)quiet.size(); off += 64) {
                const int n = ((int)quiet.size() - off < 64) ? (int)quiet.size() - off : 64;
                dsp_process(d, quiet.data() + off, out.data() + off, (uint32_t)n);
                if (d.lastGrDb < worst) worst = d.lastGrDb;
            }
            std::printf("%6.1f", (double)worst);
        }
        std::printf("\n");
    }
}

// ---- does the output click? -----------------------------------------------------------
// A steady tone driven hard. Clicks show up as a sample-to-sample jump far larger than the
// tone itself. The desktop build is fed the same effective level, so a result that differs
// between the two is the port's fault.

struct Clicks {
    double maxJump;
    int spikes;
    int firstAt;
    int spacing;
};

Clicks scanClicks(const std::vector<float> &y)
{
    Clicks c = {0.0, 0, -1, 0};
    std::vector<double> d1(y.size() > 1 ? y.size() - 1 : 0, 0.0);
    for (size_t i = 1; i < y.size(); ++i) {
        d1[i - 1] = std::fabs((double)y[i] - (double)y[i - 1]);
    }
    std::vector<double> sorted = d1;
    std::sort(sorted.begin(), sorted.end());
    const double typical = sorted.empty() ? 0.0 : sorted[(size_t)(sorted.size() * 0.99)];
    const double limit = (typical * 8.0) + 1e-3;
    int previous = -1;
    for (size_t i = 0; i < d1.size(); ++i) {
        if (d1[i] > limit) {
            ++c.spikes;
            if (c.firstAt < 0) {
                c.firstAt = (int)i;
            } else if (c.spacing == 0 && previous >= 0) {
                c.spacing = (int)i - previous;
            }
            previous = (int)i;
            if (d1[i] > c.maxJump) {
                c.maxJump = d1[i];
            }
        }
    }
    return c;
}

void clickScan()
{    std::printf("\nclicks / instability vs input level, 1 kHz tone, PEAK 30, GAIN 30, trim 0\n");
    std::printf("  input    build   max jump   spikes    alt%%   first\n");

    const std::vector<float> base = makeSignal();
    const float levels[5] = {0.0f, 6.0f, 12.0f, 20.0f, 30.0f};

    for (int li = 0; li < 5; ++li) {
        const std::vector<float> sig = scaledTo(base, levels[li]);

        // port
        {
            Dsp d;
            std::memset(&d, 0, sizeof(d));
            dsp_init(d);
            dsp_param(d, P_PEAK, 30.0f);
            dsp_param(d, P_GAIN, 30.0f);
            dsp_param(d, P_IN_TRIM, 0.0f);
            std::vector<float> out(sig.size(), 0.0f);
            for (int off = 0; off < (int)sig.size(); off += 64) {
                const int n = ((int)sig.size() - off < 64) ? (int)sig.size() - off : 64;
                dsp_process(d, sig.data() + off, out.data() + off, (uint32_t)n);
            }
            const Clicks c = scanClicks(out);
            int alt = 0;
            for (size_t i = 1; i < out.size(); ++i) {
                if (out[i] * out[i - 1] < 0.0f) ++alt;
            }
            std::printf("  %+5.0f   port   %9.4f %8d %6.1f %7d\n", (double)levels[li], c.maxJump,
                        c.spikes, 100.0 * (double)alt / (double)out.size(), c.firstAt);
        }
        // desktop, same level in front of it
        {
            toreia2a::LA2ACompressor c;
            c.prepare(48000.0);
            c.setPeakReduction(0.30f);
            c.setMakeupGainDb(dialToGainDb(30.0f));
            std::vector<float> buf = sig;
            for (int off = 0; off < (int)buf.size(); off += 64) {
                const int n = ((int)buf.size() - off < 64) ? (int)buf.size() - off : 64;
                float *ch[1] = {buf.data() + off};
                c.process(ch, 1, n);
            }
            const Clicks k = scanClicks(buf);
            int alt = 0;
            for (size_t i = 1; i < buf.size(); ++i) {
                if (buf[i] * buf[i - 1] < 0.0f) ++alt;
            }
            std::printf("           desk   %9.4f %8d %6.1f %7d\n", k.maxJump, k.spikes,
                        100.0 * (double)alt / (double)buf.size(), k.firstAt);
        }
    }
}

// ---- aliasing and transfer-curve glitches ---------------------------------------------
// Two ways a non-linear stage can sound wrong: the curve itself can have a step in it (a
// click each time the signal crosses that level), or its harmonics can fold back below
// Nyquist (aliasing). They are separate, so they get separate measurements.

float satCurvePort(float u)
{
    const float kSatT = 2.052441f;
    const float n = 30.0f;
    const float inv = 1.0f / n;
    const float au = std::fabs(u);
    const float denom = (au <= 1.0f)
                            ? resona_powf(1.0f + resona_powf(au, n), inv)
                            : au * resona_powf(1.0f + resona_powf(1.0f / au, n), inv);
    return denom > 0.0f ? kSatT * u / denom : 0.0f;
}

float satCurveDesk(float u)
{
    const float kSatT = 2.052441f;
    const float n = 30.0f;
    const float inv = 1.0f / n;
    const float au = std::fabs(u);
    const float denom = (au <= 1.0f)
                            ? std::pow(1.0f + std::pow(au, n), inv)
                            : au * std::pow(1.0f + std::pow(1.0f / au, n), inv);
    return denom > 0.0f ? kSatT * u / denom : 0.0f;
}

void curveScan()
{
    std::printf("\nsaturation curve: smoothness and agreement\n");
    const double du = 1e-4;
    double worstSlopePort = 0.0, worstSlopeU = 0.0;
    double worstDiff = 0.0, worstDiffU = 0.0;
    float prevPort = satCurvePort(-60.0f);
    for (double ud = -60.0; ud <= 60.0; ud += du) {
        const float u = (float)ud;
        const float p = satCurvePort(u);
        const float dk = satCurveDesk(u);
        const double slope = std::fabs((double)p - (double)prevPort) / du;
        if (slope > worstSlopePort) {
            worstSlopePort = slope;
            worstSlopeU = ud;
        }
        const double diff = std::fabs((double)p - (double)dk);
        if (diff > worstDiff) {
            worstDiff = diff;
            worstDiffU = ud;
        }
        prevPort = p;
    }
    std::printf("  largest |ds/du| in the port curve : %8.3f at u=%+.4f\n", worstSlopePort,
                worstSlopeU);
    std::printf("  largest |port - desktop| difference: %.3e at u=%+.4f\n", worstDiff,
                worstDiffU);
    std::printf("  (the curve is a limiter, so a slope near 2.05 at u~1 is expected)\n");
}

// A plain DFT is enough at these sizes, and there is no FFT library here.
void aliasScan()
{
    std::printf("\naliasing: energy that is not a harmonic of the input\n");
    std::printf("  input     PEAK   output\n");

    const int n = 3072;  // 64-sample blocks * 48, and 1/6/10 kHz all land on a bin
    const int rate = 48000;
    const float freqs[3] = {1000.0f, 6000.0f, 10000.0f};
    const float peaks[3] = {0.0f, 30.0f, 80.0f};

    for (int fi = 0; fi < 3; ++fi) {
        for (int pi = 0; pi < 2; ++pi) {
            std::vector<float> in(n);
            for (int i = 0; i < n; ++i) {
                in[i] = 0.5f * (float)std::sin(2.0 * 3.141592653589793 * (double)freqs[fi] *
                                               (double)i / (double)rate);
            }
            Dsp d;
            std::memset(&d, 0, sizeof(d));
            dsp_init(d);
            dsp_param(d, P_PEAK, peaks[pi]);
            dsp_param(d, P_GAIN, 30.0f);
            dsp_param(d, P_IN_TRIM, 0.0f);
            std::vector<float> out(n, 0.0f);
            // prime so the parameter ramps are settled and the state is periodic
            for (int off = 0; off < n; off += 64) {
                const int k = (n - off < 64) ? n - off : 64;
                dsp_process(d, in.data() + off, out.data() + off, (uint32_t)k);
            }
            for (int off = 0; off < n; off += 64) {
                const int k = (n - off < 64) ? n - off : 64;
                dsp_process(d, in.data() + off, out.data() + off, (uint32_t)k);
            }

            // Hann window, then look for the strongest bin that is not a harmonic of fin.
            std::vector<double> mag((size_t)(n / 2));
            double carrier = 0.0;
            double worst = 0.0;
            int worstBin = 0;
            for (int b = 1; b < n / 2; ++b) {
                double re = 0.0, im = 0.0;
                for (int i = 0; i < n; ++i) {
                    const double w = 0.5 - 0.5 * std::cos(2.0 * 3.141592653589793 * i / n);
                    const double a = 2.0 * 3.141592653589793 * b * i / n;
                    re += (double)out[i] * w * std::cos(a);
                    im -= (double)out[i] * w * std::sin(a);
                }
                const double m = std::sqrt(re * re + im * im);
                mag[(size_t)b] = m;
                const double f = (double)b * (double)rate / (double)n;
                const double ratio = f / (double)freqs[fi];
                const bool harmonic = std::fabs(ratio - std::floor(ratio + 0.5)) < 0.02;
                if (harmonic && std::fabs(ratio - 1.0) < 0.02) {
                    carrier = m;
                }
            }
            for (int b = 1; b < n / 2; ++b) {
                const double f = (double)b * (double)rate / (double)n;
                const double ratio = f / (double)freqs[fi];
                if (std::fabs(ratio - std::floor(ratio + 0.5)) < 0.02) {
                    continue;  // a harmonic: expected
                }
                if (mag[(size_t)b] > worst) {
                    worst = mag[(size_t)b];
                    worstBin = b;
                }
            }
            const double db = 20.0 * std::log10(worst / (carrier + 1e-30) + 1e-30);
            // A Hann-windowed single bin peaks at amplitude * n / 4.
            const double aliasAmp = 4.0 * worst / (double)n;
            double sum = 0.0;
            for (int i = 0; i < n; ++i) sum += (double)out[i] * (double)out[i];
            const double rms = std::sqrt(sum / (double)n);

            // Where is the energy actually going? The five loudest bins say it plainly.
            std::vector<std::pair<double, int>> top;
            for (int b = 1; b < n / 2; ++b) {
                top.emplace_back(mag[(size_t)b], b);
            }
            std::sort(top.begin(), top.end(), [](const std::pair<double, int> &a,
                                                 const std::pair<double, int> &b) {
                return a.first > b.first;
            });
            std::printf("  %5.0f Hz  %5.0f   rms %.3f   top bins:", (double)freqs[fi],
                        (double)peaks[pi], rms);
            for (int t = 0; t < 5 && t < (int)top.size(); ++t) {
                std::printf(" %5.0f Hz(%.1f)", (double)top[(size_t)t].second * rate / (double)n,
                            20.0 * std::log10(4.0 * top[(size_t)t].first / (double)n + 1e-30));
            }
            std::printf("\n         worst non-harmonic: %.0f Hz at %.1f dBFS, %.1f dB below the loudest bin\n",
                        (double)worstBin * rate / (double)n,
                        20.0 * std::log10(aliasAmp + 1e-30),
                        20.0 * std::log10(worst / (top[0].first + 1e-30) + 1e-30));
        }
    }
}
// The Box's input is not digitally silent: there is a noise floor and often a DC offset.
// With the trim up, anything that steps the gain steps that too, which is a click. The
// host also re-sends parameters, so this runs the trim with a one-step jitter every block.
// ---- what the sidechain emphasis (R37) actually does -----------------------------------
// Same input level, different frequencies: the difference in gain reduction is the
// emphasis, heard. The desktop build has the on/off switch; the port runs it always on.
void r37Scan()
{
    std::printf("\nsidechain emphasis: gain reduction by frequency, PEAK 60, same level\n");
    std::printf("   freq      with R37    without     change\n");

    const float fs[5] = {100.0f, 300.0f, 1000.0f, 3000.0f, 8000.0f};
    const int n = 48000;

    for (int fi = 0; fi < 5; ++fi) {
        std::vector<float> in(n);
        for (int i = 0; i < n; ++i) {
            in[i] = 0.3f * (float)std::sin(2.0 * 3.141592653589793 * (double)fs[fi] *
                                           (double)i / 48000.0);
        }

        auto run = [&](bool scOn) {
            toreia2a::LA2ACompressor c;
            c.prepare(48000.0);
            c.setSidechainEqEnabled(scOn);
            c.setPeakReduction(0.60f);
            c.setMakeupGainDb(dialToGainDb(30.0f));
            std::vector<float> buf = in;
            float worst = 0.0f;
            for (int off = 0; off < n; off += 64) {
                const int k = (n - off < 64) ? n - off : 64;
                float *ch[1] = {buf.data() + off};
                const float g = c.process(ch, 1, k);
                if (g < worst) worst = g;
            }
            return worst;
        };

        const float with = run(true);
        const float without = run(false);
        std::printf("  %5.0f Hz   %7.2f dB   %7.2f dB   %+6.2f dB\n", (double)fs[fi],
                    (double)with, (double)without, (double)(with - without));
    }
}
// ---- does throwing BYPASS click? ------------------------------------------------------
// Throw the switch twice on a steady tone and look at the largest sample-to-sample jump,
// against the same run that never toggles. A hard switch would show as a jump far above
// the tone's own slope.
void bypassTest()
{
    std::printf("\nbypass: largest sample-to-sample jump, 1 kHz tone, PEAK 66 GAIN 36\n");

    const int n = 48000 * 2;
    std::vector<float> in(n);
    for (int i = 0; i < n; ++i) {
        in[i] = 0.5f * (float)std::sin(2.0 * 3.141592653589793 * (double)i * 1000.0 / 48000.0);
    }

    auto run = [&](bool toggle, const char *label) {
        Dsp d;
        std::memset(&d, 0, sizeof(d));
        dsp_init(d);
        dsp_param(d, P_PEAK, 66.0f);
        dsp_param(d, P_GAIN, 36.0f);
        dsp_param(d, P_IN_TRIM, 0.0f);

        std::vector<float> out(n, 0.0f);
        for (int off = 0; off < n; off += 64) {
            if (toggle && off == 48000) dsp_param(d, P_BYPASS, 1.0f);
            if (toggle && off == 72000) dsp_param(d, P_BYPASS, 0.0f);
            const int k = (n - off < 64) ? n - off : 64;
            dsp_process(d, in.data() + off, out.data() + off, (uint32_t)k);
        }

        double worst = 0.0;
        int at = 0;
        for (int i = 4800; i < n; ++i) {  // skip the first 0.1 s: the unit's own settling
            const double j = std::fabs((double)out[i] - (double)out[i - 1]);
            if (j > worst) { worst = j; at = i; }
        }
        std::printf("  %-22s max jump %.5f at %.3f s\n", label, worst, (double)at / 48000.0);
    };

    double drySlope = 0.0;
    for (int i = 1; i < n; ++i) {
        const double j = std::fabs((double)in[i] - (double)in[i - 1]);
        if (j > drySlope) drySlope = j;
    }
    std::printf("  the dry tone's own steepest step is %.5f; a number at or below that is smooth\n",
                drySlope);

    run(false, "no switch (baseline)");
    run(true, "bypass on, then off");
}

void silenceTest()
{
    std::printf("\noutput with nothing played: trim 15 dB, PEAK 30, GAIN 30, 1 s\n");
    std::printf("  input            peak out     max jump    spikes\n");

    const size_t n = 48000;
    for (int c = 0; c < 3; ++c) {
        std::vector<float> in(n, 0.0f);
        const char *label = "exact silence";
        if (c == 1) {
            std::fill(in.begin(), in.end(), 1.0e-3f);  // a 1 mV DC offset
            label = "DC offset 1e-3";
        } else if (c == 2) {
            for (size_t i = 0; i < n; ++i) {  // a -90 dBFS dither floor
                in[i] = ((float)((i * 2654435761u) >> 8) / 8388608.0f - 1.0f) * 3.2e-5f;
            }
            label = "noise floor -90 dB";
        }

        Dsp d;
        std::memset(&d, 0, sizeof(d));
        dsp_init(d);
        dsp_param(d, P_PEAK, 30.0f);
        dsp_param(d, P_GAIN, 30.0f);
        dsp_param(d, P_IN_TRIM, 15.0f);

        std::vector<float> out(n, 0.0f);
        int flip = 0;
        for (int off = 0; off + 64 <= (int)n; off += 64) {
            // the host re-sends the parameter every block, one step off half the time
            dsp_param(d, P_IN_TRIM, (flip++ & 1) ? 15.4f : 15.0f);
            dsp_process(d, in.data() + off, out.data() + off, 64);
        }

        float peak = 0.0f;
        for (float v : out) {
            if (std::fabs(v) > peak) peak = std::fabs(v);
        }
        const Clicks k = scanClicks(out);
        std::printf("  %-16s %9.6f %11.6f %8d\n", label, (double)peak, k.maxJump, k.spikes);
    }
}
}  // namespace

int main()
{
    const std::vector<float> sig = makeSignal();
    const float peakDial = 50.0f;
    const float gainDial = 40.0f;

    std::printf("signal: 2 s, 1 kHz, 0.5 then 0.3 amplitude; Peak %.0f, Gain %.0f\n\n",
                (double)peakDial, (double)gainDial);

    const std::vector<float> desktop64 = runDesktop(sig, 64, peakDial, gainDial);
    const std::vector<float> desktop256 = runDesktop(sig, 256, peakDial, gainDial);
    const std::vector<float> port64 = runPort(sig, 64, peakDial, gainDial);
    const std::vector<float> port256 = runPort(sig, 256, peakDial, gainDial);

    compare("desktop(64)  vs desktop(256)", desktop64, desktop256);
    compare("port(64)     vs port(256)", port64, port256);
    compare("desktop(64)  vs port(64)", desktop64, port64);
    compare("desktop(256) vs port(256)", desktop256, port256);

    // One block for the whole file: exactly one block boundary, so what is left is the
    // difference between std::* and resona_* alone. Both builds are primed with a silent
    // block first, because the parameter ramp spans one block by design: without the prime
    // the result would depend on the block length rather than on the maths.
    std::vector<float> desktop1(kTotal, 0.0f);
    std::vector<float> port1(kTotal, 0.0f);
    {
        toreia2a::LA2ACompressor c;
        c.prepare(48000.0);
        c.setPeakReduction(peakDial * 0.01f);
        c.setMakeupGainDb(dialToGainDb(gainDial));
        std::vector<float> warm(kTotal, 0.0f);
        float *warmCh[1] = {warm.data()};
        c.process(warmCh, 1, kTotal);  // the ramp lands here
        desktop1 = sig;
        float *ch[1] = {desktop1.data()};
        c.process(ch, 1, kTotal);
    }
    {
        Dsp d;
        std::memset(&d, 0, sizeof(d));
        dsp_init(d);
        dsp_param(d, P_PEAK, peakDial);
        dsp_param(d, P_GAIN, gainDial);
        dsp_param(d, P_IN_TRIM, 0.0f);
        std::vector<float> warm(kTotal, 0.0f);
        dsp_process(d, warm.data(), warm.data(), (uint32_t)kTotal);  // the ramp lands here
        dsp_process(d, sig.data(), port1.data(), (uint32_t)kTotal);
    }
    compare("desktop(primed) vs port(primed)", desktop1, port1);

    double ds = 0.0, ps = 0.0;
    for (int n = 0; n < kTotal; ++n) {
        ds += (double)desktop64[n] * desktop64[n];
        ps += (double)port64[n] * port64[n];
    }
    std::printf("\ndesktop rms %.4f dBFS   port rms %.4f dBFS\n",
                10.0 * std::log10(ds / kTotal + 1e-30),
                10.0 * std::log10(ps / kTotal + 1e-30));

    // Meter trace: the needle is only useful if it actually deflects while the tone is on.
    {
        Dsp d;
        std::memset(&d, 0, sizeof(d));
        dsp_init(d);
        dsp_param(d, P_PEAK, peakDial);
        dsp_param(d, P_GAIN, gainDial);
        std::vector<float> block64(64, 0.0f);
        std::printf("\nmeter trace (Peak %.0f), every 250 ms:\n", (double)peakDial);
        for (int off = 0; off < kTotal; off += 64) {
            dsp_process(d, sig.data() + off, block64.data(), 64u);
            if ((off % (kRate / 4)) < 64) {
                float g = -d.vuDb / 20.0f;
                g = g < 0.0f ? 0.0f : (g > 1.0f ? 1.0f : g);
                std::printf("  t=%.2f s   GR %7.2f dB   needle %4.0f%% of travel\n",
                            (double)off / kRate, (double)d.vuDb, (double)(g * 100.0f));
            }
        }
    }
    sweepPeak();
    clickScan();
    silenceTest();
    curveScan();
    aliasScan();
    r37Scan();
    bypassTest();
    return 0;
}


