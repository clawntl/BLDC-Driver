#include "rgb_status.h"

#include <Arduino.h>

#include "board_config.h"

#if defined(RGB_LED)

#include "battery.h"
#include "can_protocol.h"
#include "cogging.h"
#include "motor_id.h"
#include "hw/rgb_led.h"
#include "motor_config.h"
#include "motor_control.h"
#include "sound.h"

namespace {

struct Rgb { uint8_t r, g, b; };

constexpr Rgb OFF     = {   0,   0,   0 };
constexpr Rgb RED     = { 255,   0,   0 };
constexpr Rgb GREEN   = {   0, 255,   0 };
constexpr Rgb BLUE    = {   0,   0, 255 };
constexpr Rgb AMBER   = { 255,  90,   0 };
constexpr Rgb MAGENTA = { 255,   0, 200 };
constexpr Rgb WHITE   = { 255, 255, 255 };

Rgb dim(Rgb c, uint8_t level) {   // level 0-255
    return { (uint8_t)(c.r * level / 255), (uint8_t)(c.g * level / 255), (uint8_t)(c.b * level / 255) };
}

// Slow rise and fall between ~15 % and 100 %, one cycle per `period` ms.
Rgb breathe(Rgb c, uint32_t t, uint32_t period) {
    const uint32_t p = t % period;
    const uint32_t half = period / 2;
    const uint32_t ramp = p < half ? p : period - p;          // 0..half
    return dim(c, (uint8_t)(40 + 215 * ramp / half));
}

bool blink(uint32_t t, uint32_t period, uint32_t on) { return t % period < on; }

// One colour for both LEDs: the driver state, with battery problems first
// (most urgent first).
Rgb statusColour(uint32_t t) {
    const uint8_t flags = statusFlags();
    if (flags & STATUS_FLAG_DRIVER_FAULT) return RED;                       // DRV8316 fault
    switch (Battery::state()) {
        case Battery::State::Critical: return blink(t, 500, 250) ? RED : OFF;     // CRITICAL: fast red blink
        case Battery::State::Low:      return blink(t, 1000, 500) ? AMBER : OFF;  // LOW: slow amber blink
        case Battery::State::Mismatch: return blink(t, 1000, 500) ? MAGENTA : OFF; // above full charge
        default: break;
    }
    if (Cogging::calibrating() || MotorId::running()) return breathe(MAGENTA, t, 1000); // anti-cogging calibration / motor ID
    Rgb music;
    if (Sound::lights(t, music.r, music.g, music.b)) return music;          // following the notes (SOUND_LIGHTS)
    switch (driverState()) {
        case DRIVER_STATE_RUNNING:
            // amber: running, but the host has stopped sending currents (0 A applied)
            return (flags & STATUS_FLAG_COMMAND_TIMEOUT) ? AMBER : GREEN;
        case DRIVER_STATE_IDLE:
            return breathe(GREEN, t, 2000);                                 // waiting for START_FOC
        case DRIVER_STATE_FAULT: {                                          // start failed: double blink
            const uint32_t p = t % 1000;
            return (p < 100 || (p >= 200 && p < 300)) ? RED : OFF;
        }
        default:
            return blink(t, 200, 100) ? BLUE : OFF;                         // unconfigured
    }
}

uint32_t lastUpdate = 0;
uint32_t lastNote = 0;       // Sound::lightSerial() at the last update
uint32_t testStart = 0;
bool testing = false;
bool holding = false;
Rgb held = OFF;

// `led test`: 4 steps of 1 s; LED i shows colour (step + i) % 4.
constexpr Rgb TEST[4] = { RED, GREEN, BLUE, WHITE };
constexpr const char *TEST_NAMES[4] = { "red", "green", "blue", "white" };
constexpr uint32_t TEST_STEP_MS = 1000;

} // namespace

namespace RgbStatus {

void update() {
    if (!RgbLed::available()) return;
    const uint32_t t = millis();
    // A new note updates at once, so the LEDs light with the sound.
    const uint32_t note = Sound::lightSerial();
    if (t - lastUpdate >= RGB_LED_UPDATE_MS || note != lastNote) {
        lastUpdate = t;
        lastNote = note;
        if (testing) {
            const uint32_t step = (t - testStart) / TEST_STEP_MS;
            if (step >= 4) {
                testing = false;
            } else {
                for (uint8_t i = 0; i < RgbLed::count(); i++) {
                    const Rgb c = TEST[(step + i) % 4];
                    RgbLed::set(i, c.r, c.g, c.b);
                }
            }
        }
        if (!testing) {
            const Rgb c = holding ? held : statusColour(t);
            for (uint8_t i = 0; i < RgbLed::count(); i++) RgbLed::set(i, c.r, c.g, c.b);
        }
    }
    RgbLed::show();
}

void startTest(Print &out) {
    if (!RgbLed::available()) {
        out.println("This board has no RGB LEDs.");
        return;
    }
    out.println("RGB LED test, 1 s per step:");
    for (uint8_t step = 0; step < 4; step++) {
        out.print("  ");
        for (uint8_t i = 0; i < RgbLed::count(); i++) {
            if (i) out.print(", ");
            out.print("LED ");
            out.print(i + 1);
            out.print(' ');
            out.print(TEST_NAMES[(step + i) % 4]);
        }
        out.println();
    }
    testStart = millis();
    lastUpdate = testStart - RGB_LED_UPDATE_MS;
    testing = true;
}

void hold(bool on, uint8_t r, uint8_t g, uint8_t b, Print &out) {
    if (!RgbLed::available()) {
        out.println("This board has no RGB LEDs.");
        return;
    }
    holding = on;
    held = { r, g, b };
    if (on) {
        out.print("RGB LEDs held at ");
        out.print(r); out.print(' '); out.print(g); out.print(' '); out.print(b);
        out.println(" until `led auto`");
    } else {
        out.println("RGB LEDs show the status");
    }
}

} // namespace RgbStatus

#else // no RGB LEDs on this board

namespace RgbStatus {
void update() {}
void startTest(Print &out) { out.println("This board has no RGB LEDs."); }
void hold(bool, uint8_t, uint8_t, uint8_t, Print &out) { out.println("This board has no RGB LEDs."); }
} // namespace RgbStatus

#endif
