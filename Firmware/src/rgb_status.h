#pragma once

#include <Print.h>

// What the RGB LEDs show (boards with RGB_LED; see docs/firmware.md#rgb-leds):
// all LEDs show the same: the driver state, or a battery problem first.
// Colours are worked out every RGB_LED_UPDATE_MS and only sent when they change.
namespace RgbStatus {

// Call once per loop(). Does nothing between updates, or on boards without RGB LEDs.
void update();

// `led test`: each LED red, green, blue and white in turn (about 4 s), so the
// chain order and colour order can be checked by eye. Prints what to expect.
void startTest(Print &out);

// `led <r> <g> <b>` / `led auto`: hold one colour on all LEDs (0-255, before
// RGB_LED_BRIGHTNESS) until `led auto`; not saved.
void hold(bool on, uint8_t r, uint8_t g, uint8_t b, Print &out);

} // namespace RgbStatus
