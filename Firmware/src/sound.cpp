#include "sound.h"

#include <Arduino.h>
#include <SimpleFOC.h>

#include "motor_control.h"
#include "cogging.h"
#include "board_settings.h"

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

Result play(float freqHz, uint16_t durationMs, uint8_t volumePct, uint8_t wave) {
    const uint8_t shape = wave & 0x0F;
    if (volumePct > 100 || shape > WAVE_SQUARE || (wave & ~(0x0F | WAVE_Q_AXIS))
        || (freqHz != 0.0f && !(freqHz >= SOUND_FREQ_MIN_HZ && freqHz <= SOUND_FREQ_MAX_HZ)))
        return Result::BadValue;
    if (!focRunning()) return Result::NotRunning;
    if (Cogging::calibrating()) return Result::Busy;
    if (!tableReady) fillTable();
    active_ = false;                // the loop sees a complete note or none
    // A rest is a note at 0 V: it still ends the one before.
    const BoardSettings &m = pendingSettings();
    const float maxVolts = fminf(SOUND_MAX_VOLTS, m.currentLimit * m.phaseResistance);
    const float amplitude = freqHz == 0.0f ? 0.0f : maxVolts * volumePct * 0.01f;
    scale = amplitude * (1.0f / 32767.0f);
    phaseStep = (uint32_t)(freqHz * 4294.967296f + 0.5f);   // cycles per us * 2^32
    waveform = shape;
    qAxis_ = (wave & WAVE_Q_AXIS) != 0;
    startUs = lastUs = _micros();
    lengthUs = (uint32_t)durationMs * 1000u;
    active_ = durationMs > 0;
    return Result::Ok;
}

void stop() { active_ = false; }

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

#endif

} // namespace Sound
