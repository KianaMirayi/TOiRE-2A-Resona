// dsp.cpp: the sound -- a feedback optical compressor, ported from TOiRE-2A's desktop build.
//
// The structure is the LA-2A's, not a generic compressor's:
//
//   in --+--> divider --> make-up --> saturation --> DC block --> out
//        |                 ^
//        |        T4 photoresistor (currentGain)
//        |                 ^
//        +--> sidechain <--+ previous sample after gain reduction, before make-up (feed-back)
//
// Porting rules that were kept on purpose:
//   * every constant is the measured one; none was re-fitted for the Box;
//   * the sample rate is the Box's 48 kHz, which is what the constants were fitted at;
//   * resona_* replaces std::* one for one, so the desktop and the Box compute the same
//     numbers.
//
// Two things differ from the desktop build, both on purpose:
//   1. `feedback` lives in Dsp instead of being a local of process(). It was re-zeroed at
//      every block boundary, which made the detector depend on the host's block size; the
//      Box changes block size (64/128/256) between calls.
//   2. the `atkSpeed` acceleration is dropped: it was clamped to 1.0 in the desktop build,
//      so the two fast attack coefficients are constants.
#include "dsp.h"

#include <resona/math.h>

namespace {

constexpr float kRate = 48000.0f;
constexpr float kHalfLn2 = 0.6931472f;

// ---- Measured constants (UAD / hardware), unchanged from the desktop build ----
constexpr float kAttackFastMs = 3.0f;
constexpr float kAttackSlowMs = 45.0f;
constexpr float kAttackMix    = 0.60f;

constexpr float kRelQuadA      = 11000.0f;
constexpr float kRelQuadAMin   = 0.40f;
constexpr float kRelTauMaxMs   = 4000.0f;
constexpr float kRelTauMinMs   = 30.0f;
constexpr float kRelTauFloorMs = 45.0f;
constexpr float kRelTauExp     = 1.80f;

constexpr float kMemRiseMs = 600.0f;
constexpr float kMemFallMs = 4000.0f;

constexpr float kSatT  = 2.052441f;
constexpr float kSatN  = 30.0f;
constexpr float kSatA2 = 0.012340f;
constexpr float kSatA3 = 0.003979f;
constexpr float kSatA4 = -0.008347f;
constexpr float kSatA5 = -0.017387f;
constexpr float kInvSatN = 1.0f / kSatN;

constexpr float kKneeDb  = -7.37f;
constexpr float kSlope   = 3.75f;
constexpr float kSlope2  = 2.0f;
constexpr float kKnee2Db = 10.0f;
constexpr float kSoft2Db = 4.0f;
constexpr float kSoftDb  = 2.0f;

// Meter ballistics, fixed. These are the values that were found by playing the unit: the
// needle rises in 29 ms and falls in 69 ms. On the hardware they are the movement's own
// inertia, not a control.
constexpr float kMeterAtkSec = 0.029f;
constexpr float kMeterRelSec = 0.069f;

// Bypass is a fade, not a switch. Cutting straight to dry steps the output by the whole net
// gain of the unit, which is a pop; at high GAIN that is a dozen dB or more. The time is
// fixed in seconds rather than in blocks, so the fade does not change with the Box's block
// size. Steady state is exact: at either end the mix is a multiply by one and zero.
constexpr float kFadeSec = 0.020f;

// Gain dial 0..100 -> make-up dB: 14 measured points from the UAD LA-2A.
constexpr int kGainPts = 14;
const float kGainDial[kGainPts] = {0.0f, 5.0f, 10.0f, 15.0f, 20.0f, 25.0f, 30.0f,
                                   40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 100.0f};
const float kGainDb[kGainPts] = {-100.0f, -59.59f, -10.55f, -4.46f, -0.32f, 2.57f, 5.49f,
                                 11.06f, 14.50f, 18.43f, 24.95f, 31.46f, 36.29f, 37.70f};

// Peak Reduction dial 0..100 -> sidechain drive dB, 9 points; the curve accelerates.
constexpr int kPeakPts = 9;
const float kPeakDial[kPeakPts] = {0.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 100.0f};
const float kPeakDb[kPeakPts]   = {-3.9f, -2.7f, 2.7f, 10.0f, 14.7f, 19.5f, 27.8f, 34.2f, 39.5f};

inline float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

inline float maxf(float a, float b) { return a > b ? a : b; }

// No <cmath> here, so the guard the plugin writes with std::isfinite is spelled out.
// The DC blocker multiplies its own state back in, so one Inf or NaN locks it for good:
// on the Box that is permanent digital noise until the effect is reloaded.
inline bool finitef(float x) { return x == x && x < 3.0e38f && x > -3.0e38f; }

// 1 - exp(-1/n) for a time constant of `ms`. Control rate only: this is the one function
// that must never be called from the inner loop.
float coefficientFor(float ms)
{
    if (ms <= 0.0f) {
        return 1.0f;
    }
    const float n = ms * 0.001f * kRate;
    return 1.0f - resona_expf(-1.0f / maxf(n, 1.0f));
}

// soft * ln(1 + e^(x/soft)): the knee of the gain curve.
float softPlus(float x, float soft)
{
    if (x > 30.0f * soft) {
        return x;
    }
    if (x < -30.0f * soft) {
        return 0.0f;
    }
    return soft * resona_logf(1.0f + resona_expf(x / soft));
}

float dialToGainDb(float dial)
{
    dial = clampf(dial, 0.0f, 100.0f);
    for (int i = 1; i < kGainPts; ++i) {
        if (dial <= kGainDial[i]) {
            const float t = (dial - kGainDial[i - 1]) / (kGainDial[i] - kGainDial[i - 1]);
            return kGainDb[i - 1] + t * (kGainDb[i] - kGainDb[i - 1]);
        }
    }
    return kGainDb[kGainPts - 1];
}

float dialToPeakDb(float dial)
{
    dial = clampf(dial, 0.0f, 100.0f);
    for (int i = 1; i < kPeakPts; ++i) {
        if (dial <= kPeakDial[i]) {
            const float t = (dial - kPeakDial[i - 1]) / (kPeakDial[i] - kPeakDial[i - 1]);
            return kPeakDb[i - 1] + t * (kPeakDb[i] - kPeakDb[i - 1]);
        }
    }
    return kPeakDb[kPeakPts - 1];
}

// One sidechain step: filter, detect, and turn light into gain.
void updateSidechain(Dsp &d, float sample)
{
    // Three cascaded biquads on the *signed* signal, then rectify. Rectifying first turns
    // the low shelf into a broadband +3.5 dB lift.
    for (uint32_t k = 0; k < 3u; ++k) {
        const float y = d.scB0[k] * sample + d.scZ1[k];
        d.scZ1[k] = d.scB1[k] * sample - d.scA1[k] * y + d.scZ2[k];
        d.scZ2[k] = d.scB2[k] * sample - d.scA2[k] * y;
        sample = y;
    }

    const float det = resona_fabsf(sample);
    const float x = det * d.peakDrive;
    const float pDet = x * x;  // instantaneous power; averaging here costs 3 dB of level

    const float brightPrev = kAttackMix * d.brightFast + (1.0f - kAttackMix) * d.brightSlow;

    // How much light is already stored: the deeper the cell, the slower it lets go.
    const float memRatio = brightPrev > 1.0e-9f ? d.r1 / brightPrev : 0.0f;
    const float memN = clampf(memRatio * 2.5f, 0.0f, 1.0f);

    // Release is hyperbolic, GR(t) = A/(t+t0), i.e. tau = A/GR: the deeper the cell, the
    // faster it starts to recover, and it slows down as it approaches rest. A single
    // exponential cannot make that shape (t80/t50 would be 3.2 instead of 5.3).
    const float grDepth =
        maxf(0.0f, -6.0205999f * resona_log2f(maxf(d.currentGain, 1.0e-6f)));
    const float aMs = kRelQuadA * (kRelQuadAMin + (1.0f - kRelQuadAMin) * memN);
    const float tauMs =
        grDepth > 0.2f
            ? clampf(aMs / resona_powf(grDepth, kRelTauExp) + kRelTauFloorMs, kRelTauMinMs,
                     kRelTauMaxMs)
            : kRelTauMaxMs;
    const float cRelNow = coefficientFor(tauMs);

    const float cbF = pDet > d.brightFast ? d.cAtkFast : cRelNow;
    d.brightFast += (pDet - d.brightFast) * cbF;
    const float cbS = pDet > d.brightSlow ? d.cAtkSlow : cRelNow;
    d.brightSlow += (pDet - d.brightSlow) * cbS;

    const float bright = kAttackMix * d.brightFast + (1.0f - kAttackMix) * d.brightSlow;

    // Light memory: charges slowly, lets go very slowly.
    d.r1 += (bright - d.r1) * (bright > d.r1 ? d.cMemRise : d.cMemFall);

    const float lvlDb = 3.0103f * resona_log2f(bright + 1.0e-12f);
    const float over = lvlDb - kKneeDb;

    // Two slopes: one linear slope cannot fit a curve that is deep at low level and
    // shallow at high level.
    float grDb = kSlope * (softPlus(over, kSoftDb) - kSoftDb * kHalfLn2);
    grDb += kSlope2 * softPlus(over - kKnee2Db, kSoft2Db);
    grDb = maxf(0.0f, grDb);

    d.currentGain = resona_db_to_lin(-grDb);
    d.lastGrDb = -grDb;
}

// The needle is a second-order low-pass, not a peak follower: a peak follower jumps twice
// on two fast kick drums.
void updateMeter(Dsp &d, float blockGr, uint32_t frames)
{
    const float blockSec = (float)frames / kRate;
    const float tau = blockGr < d.meterS2 ? kMeterAtkSec : kMeterRelSec;
    const float a = 1.0f - resona_expf(-blockSec / tau);
    d.meterS1 += (blockGr - d.meterS1) * a;
    d.meterS2 += (d.meterS1 - d.meterS2) * a;
    d.vuDb = d.meterS2;
}

}  // namespace

void dsp_init(Dsp &d)
{
    d.cAtkFast = coefficientFor(kAttackFastMs);
    d.cAtkSlow = coefficientFor(kAttackSlowMs);
    d.cMemRise = coefficientFor(kMemRiseMs);
    d.cMemFall = coefficientFor(kMemFallMs);

    // Sidechain H(f): least squares over the measured UAD response, RMS error 0.22 dB.
    // low shelf 349 Hz +4.35 dB, peaking 4820 Hz Q0.71 +1.07 dB, high shelf 7405 Hz -1.12 dB.
    d.scB0[0] = 1.008141441f; d.scB1[0] = -1.942478642f; d.scB2[0] = 0.936944970f;
    d.scA1[0] = -1.942992269f; d.scA2[0] = 0.944572784f;
    d.scB0[1] = 1.036887715f; d.scB1[1] = -1.161711399f; d.scB2[1] = 0.401853006f;
    d.scA1[1] = -1.161711399f; d.scA2[1] = 0.438740721f;
    d.scB0[2] = 0.916537735f; d.scB1[2] = -0.625363503f; d.scB2[2] = 0.233812766f;
    d.scA1[2] = -0.747016138f; d.scA2[2] = 0.272003136f;

    d.bypass = 0u;
    d.targetPeakDrive = resona_db_to_lin(dialToPeakDb(kParams[P_PEAK].def));
    d.targetMakeupGain = resona_db_to_lin(dialToGainDb(kParams[P_GAIN].def));
    d.targetInputGain = resona_db_to_lin(kParams[P_IN_TRIM].def);
    d.peakDrive = d.targetPeakDrive;
    d.makeupGain = d.targetMakeupGain;
    d.inputGain = d.targetInputGain;

    dsp_reset(d);
}

void dsp_reset(Dsp &d)
{
    for (uint32_t k = 0; k < 3u; ++k) {
        d.scZ1[k] = 0.0f;
        d.scZ2[k] = 0.0f;
    }
    d.brightFast = 0.0f;
    d.brightSlow = 0.0f;
    d.r1 = 0.0f;
    d.currentGain = 1.0f;
    d.lastGrDb = 0.0f;
    d.dcState = 0.0f;
    d.dcPrev = 0.0f;
    d.feedback = 0.0f;
    d.meterS1 = 0.0f;
    d.meterS2 = 0.0f;
    d.vuDb = 0.0f;
    // Snap the fade to where the switch already is: a reset must not itself be a transition.
    d.bypassAmount = d.bypass != 0u ? 1.0f : 0.0f;
}

void dsp_param(Dsp &d, uint32_t index, float value)
{
    switch (index) {
    case P_PEAK:
        d.targetPeakDrive = resona_db_to_lin(dialToPeakDb(value));
        break;
    case P_GAIN:
        d.targetMakeupGain = resona_db_to_lin(dialToGainDb(value));
        break;
    case P_IN_TRIM:
        d.targetInputGain = resona_db_to_lin(value);
        break;
    case P_BYPASS:
        d.bypass = value >= 0.5f ? 1u : 0u;
        break;
    default:
        break;
    }
}

void dsp_process(Dsp &d, const float *in, float *out, uint32_t frames)
{
    if (frames == 0u) {
        return;
    }

    // Bypass: keep processing while the fade runs, so the detector and the DC blocker are
    // fresh when the fade ends. Cutting the work out entirely would leave stale state and
    // the release from bypass would click instead of the entry into it.
    const float target = d.bypass != 0u ? 1.0f : 0.0f;
    const bool crossfading = (d.bypassAmount > 0.0f) || (target > 0.0f);
    const float stepBypass = crossfading ? (1.0f / (kFadeSec * kRate)) : 0.0f;

    float blockGr = 0.0f;

    // Gain changes are ramped across the block, not stepped. A step in a gain is a
    // full-scale discontinuity and it clicks; the Box re-sends parameters often enough that
    // the unsmoothed build clicked continuously. At steady state the step is exactly zero,
    // so the output stays sample-identical to an unsmoothed one.
    const float n = (float)frames;
    const float stepInput = (d.targetInputGain - d.inputGain) / n;
    const float stepPeak = (d.targetPeakDrive - d.peakDrive) / n;
    const float stepMakeup = (d.targetMakeupGain - d.makeupGain) / n;

    for (uint32_t i = 0; i < frames; ++i) {
        // The DC blocker multiplies its own state back in, so one Inf or NaN locks it for
        // good: the effect turns into digital noise until it is reloaded. Clear and carry on.
        if (!finitef(d.feedback)) {
            d.feedback = 0.0f;
            d.brightFast = 0.0f;
            d.brightSlow = 0.0f;
            d.r1 = 0.0f;
            d.dcState = 0.0f;
            d.dcPrev = 0.0f;
            d.currentGain = 1.0f;
        }

        d.inputGain += stepInput;
        d.peakDrive += stepPeak;
        d.makeupGain += stepMakeup;

        // The sidechain reads the previous sample, after gain reduction and before make-up:
        // on the hardware the side-chain sits before the Gain dial, so Gain does not change
        // how much the unit compresses.
        updateSidechain(d, d.feedback);

        // Read the dry sample first: in[] and out[] may be the same buffer.
        const float dry = in[i];

        const float gain = dry * d.inputGain * d.currentGain;
        float y = gain * d.makeupGain;

        if (!finitef(y)) {
            y = 0.0f;
            d.dcState = 0.0f;
            d.dcPrev = 0.0f;
        }

        // Output stage: a soft limiter with a fitted harmonic series on top. The odd
        // exponents above the first are what give it "less compression, more distortion"
        // rather than a smooth tanh.
        //
        // The obvious form, pow(1 + au^n, 1/n), overflows in float once au passes about
        // 19.3. On the desktop that becomes Inf and flattens half a cycle; the inline pow
        // here clamps instead, which loses the limiting altogether. Factoring au out above
        // one keeps the inner power at or below one, so neither can happen.
        const float u = y / kSatT;
        const float au = resona_fabsf(u);
        const float denom =
            (au <= 1.0f)
                ? resona_powf(1.0f + resona_powf(au, kSatN), kInvSatN)
                : au * resona_powf(1.0f + resona_powf(1.0f / au, kSatN), kInvSatN);
        const float s = denom > 0.0f ? y / denom : 0.0f;

        const float s2 = s * s;
        const float s3 = s2 * s;
        const float s4 = s2 * s2;
        const float s5 = s4 * s;
        const float sat = s + kSatA2 * s2 + kSatA3 * s3 + kSatA4 * s4 + kSatA5 * s5;

        // Asymmetric terms put DC in; one pole at 38 Hz takes it out.
        d.dcState = sat - d.dcPrev + 0.995f * d.dcState;
        d.dcPrev = sat;
        y = d.dcState;

        // Crossfade to dry, or hand the processed sample straight through. At either end of
        // the fade this is an exact multiply by one, so steady state is unchanged.
        if (crossfading) {
            const float dir = d.bypass != 0u ? stepBypass : -stepBypass;
            d.bypassAmount = clampf(d.bypassAmount + dir, 0.0f, 1.0f);
            out[i] = y * (1.0f - d.bypassAmount) + dry * d.bypassAmount;
        } else {
            out[i] = y;
        }
        d.feedback = gain;

        if (d.lastGrDb < blockGr) {
            blockGr = d.lastGrDb;
        }
    }

    // Land exactly on the targets: the ramp's floating-point residue would otherwise leave a
    // small constant offset, and "the parameter did not change" would no longer mean
    // "the output is identical".
    d.inputGain = d.targetInputGain;
    d.peakDrive = d.targetPeakDrive;
    d.makeupGain = d.targetMakeupGain;

    // The needle follows the fade out, so pressing BYPASS reads as the unit letting go
    // rather than as a meter that keeps twitching behind a dry signal.
    if (crossfading) {
        blockGr *= (1.0f - d.bypassAmount);
    }

    updateMeter(d, blockGr, frames);
}
