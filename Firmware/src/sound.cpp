#include "sound.h"

#include <Arduino.h>
#include <SimpleFOC.h>

#include "motor_control.h"
#include "cogging.h"
#include "board_settings.h"
#include "motor_config.h"

namespace Sound {

#if SOUND

bool active_ = false;
bool qAxis_ = false;
static uint32_t startUs = 0, lengthUs = 0, lastUs = 0;
static uint32_t phase = 0;         // 2^32 = one cycle, so it wraps by itself
static uint32_t phaseStep = 0;     // per microsecond
static float scale = 0;            // V per sine-table count at full envelope
static uint8_t waveform = WAVE_SINE;

// One sine cycle in 256 steps (+1 for the interpolation), int16. Filled on
// the first note from SimpleFOC's _sin(), so no sinf() is linked in.
static int16_t sineTable[257];
static bool tableReady = false;

static void fillTable() {
    for (int i = 0; i <= 256; i++) {
        const float v = 32767.0f * _sin((i & 255) * (_2PI / 256.0f));
        sineTable[i] = (int16_t)(v + (v >= 0 ? 0.5f : -0.5f));
    }
    tableReady = true;
}

// ---- RGB LEDs following the notes (WAVE_LIGHTS) ----

// 12 colours round the colour wheel, one per pitch class from C (30 deg each).
static const uint8_t WHEEL[12][3] = {
    { 255,   0,   0 }, { 255, 128,   0 }, { 255, 255,   0 }, { 128, 255,   0 },   // C  C# D  D#
    {   0, 255,   0 }, {   0, 255, 128 }, {   0, 255, 255 }, {   0, 128, 255 },   // E  F  F# G
    {   0,   0, 255 }, { 128,   0, 255 }, { 255,   0, 255 }, { 255,   0, 128 },   // G# A  A# B
};
// Upper edges of each pitch class in the octave from C4 (261.63 Hz): C4 x 2^((k + 0.5) / 12).
static const float PC_EDGE[12] = {
    269.29f, 285.30f, 302.27f, 320.24f, 339.29f, 359.46f,
    380.84f, 403.48f, 427.47f, 452.89f, 479.82f, 508.36f,
};

static uint8_t pitchClass(float hz) {
    while (hz < 261.6256f) hz *= 2.0f;     // into the octave C4..C5 (at most 4 steps from 20 Hz)
    while (hz >= 523.2511f) hz *= 0.5f;    // (at most 4 steps from 5 kHz)
    for (uint8_t k = 0; k < 12; k++)
        if (hz < PC_EDGE[k]) return k;
    return 0;                               // just below C5: C
}

static bool lightsOn = false;      // the LEDs follow the notes
static bool lightLit = false;      // the last note is a note (not a rest)
static uint8_t lightPc = 0;
static uint32_t lightStartMs = 0, lightLenMs = 0, lightHoldUntilMs = 0, lightSerial_ = 0;

// Brightness 0-255 of the note `t` ms after it started: a flash that dims to
// about a third over RGB_LED_MUSIC_DECAY_MS while it sounds, then a fade to
// dark over RGB_LED_MUSIC_FADE_MS once it ends.
static uint8_t lightLevel(uint32_t t) {
    const uint32_t sounding = t < lightLenMs ? t : lightLenMs;
    const uint32_t decay = sounding < RGB_LED_MUSIC_DECAY_MS ? sounding : RGB_LED_MUSIC_DECAY_MS;
    const uint32_t level = 255u - decay * 165u / RGB_LED_MUSIC_DECAY_MS;
    if (t < lightLenMs) return (uint8_t)level;
    const uint32_t after = t - lightLenMs;
    if (after >= RGB_LED_MUSIC_FADE_MS) return 0;
    return (uint8_t)(level * (RGB_LED_MUSIC_FADE_MS - after) / RGB_LED_MUSIC_FADE_MS);
}

static void startLights(float freqHz, uint16_t durationMs, uint8_t volumePct, uint8_t wave) {
    const uint32_t now = millis();
    if (!(wave & WAVE_LIGHTS)) { lightsOn = false; return; }
    const bool lit = freqHz != 0.0f && durationMs > 0;
    if (lit) {
        lightLit = true;
        lightPc = pitchClass(freqHz);
        lightStartMs = now;
        lightLenMs = durationMs;
    } else if (lightsOn && lightLit && now - lightStartMs < lightLenMs) {
        lightLenMs = now - lightStartMs;   // a rest ends the note before: it fades from here
    }
    (void)volumePct;                       // a silent note still lights (lights only)
    lightHoldUntilMs = now + durationMs + RGB_LED_MUSIC_HOLD_MS;
    lightsOn = true;
    lightSerial_++;
}

bool lights(uint32_t nowMs, uint8_t &r, uint8_t &g, uint8_t &b) {
    if (!lightsOn) return false;
    if ((int32_t)(nowMs - lightHoldUntilMs) >= 0) { lightsOn = false; return false; }
    const uint8_t level = lightLit ? lightLevel(nowMs - lightStartMs) : 0;
    r = (uint8_t)(WHEEL[lightPc][0] * level / 255);
    g = (uint8_t)(WHEEL[lightPc][1] * level / 255);
    b = (uint8_t)(WHEEL[lightPc][2] * level / 255);
    return true;
}

uint32_t lightSerial() { return lightSerial_; }

Result play(float freqHz, uint16_t durationMs, uint8_t volumePct, uint8_t wave) {
    const uint8_t shape = wave & 0x0F;
    if (volumePct > 100 || shape > WAVE_SQUARE || (wave & ~(0x0F | WAVE_Q_AXIS | WAVE_LIGHTS))
        || (freqHz != 0.0f && !(freqHz >= SOUND_FREQ_MIN_HZ && freqHz <= SOUND_FREQ_MAX_HZ)))
        return Result::BadValue;
    if (Cogging::calibrating()) return Result::Busy;
    // A silent note (a rest, or volume 0: lights only) ends the note playing
    // and needs neither FOC nor the FOC loop's sound path.
    const bool silent = freqHz == 0.0f || volumePct == 0;
    if (!silent && !focRunning()) return Result::NotRunning;
    startLights(freqHz, durationMs, volumePct, wave);
    active_ = false;                // the loop sees a complete note or none
    if (silent) return Result::Ok;
    if (!tableReady) fillTable();
    const BoardSettings &m = pendingSettings();
    const float maxVolts = fminf(SOUND_MAX_VOLTS, m.currentLimit * m.phaseResistance);
    const float amplitude = maxVolts * volumePct * 0.01f;
    scale = amplitude * (1.0f / 32767.0f);
    phaseStep = (uint32_t)(freqHz * 4294.967296f + 0.5f);   // cycles per us * 2^32
    waveform = shape;
    qAxis_ = (wave & WAVE_Q_AXIS) != 0;
    startUs = lastUs = _micros();
    lengthUs = (uint32_t)durationMs * 1000u;
    active_ = durationMs > 0;
    return Result::Ok;
}

void stop() { active_ = false; lightsOn = false; }

bool playing() { return active_ && scale > 0.0f; }

float voltage(uint32_t now) {
    const uint32_t t = now - startUs;
    if (t >= lengthUs && (int32_t)t >= 0) { active_ = false; return 0.0f; }
    if ((int32_t)t < 0) return 0.0f;           // timestamp from before the note started
    // Integer phase: the product wraps modulo 2^32, which is exactly one cycle.
    phase += phaseStep * (now - lastUs);
    lastUs = now;

    int32_t s;
    if (waveform == WAVE_SQUARE) {
        s = (phase & 0x80000000u) ? -32767 : 32767;
    } else {
        const uint32_t i = phase >> 24, frac = (phase >> 16) & 0xFF;
        s = sineTable[i] + (((sineTable[i + 1] - sineTable[i]) * (int32_t)frac) >> 8);
    }
    // Attack and release ramps, in 1/256 steps.
    const uint32_t left = lengthUs - t;
    if (t < SOUND_ATTACK_US)   s = s * (int32_t)(t * 256u / SOUND_ATTACK_US) >> 8;
    if (left < SOUND_RELEASE_US) s = s * (int32_t)(left * 256u / SOUND_RELEASE_US) >> 8;
    return scale * (float)s;
}

#else // SOUND == 0: stubs (see sound.h)

Result play(float, uint16_t, uint8_t, uint8_t) { return Result::BadValue; }
void stop() {}
bool playing() { return false; }
float voltage(uint32_t) { return 0.0f; }
bool lights(uint32_t, uint8_t &, uint8_t &, uint8_t &) { return false; }
uint32_t lightSerial() { return 0; }

#endif

} // namespace Sound
