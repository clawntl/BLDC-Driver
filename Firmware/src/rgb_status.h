#pragma once

#include <Print.h>

// What the RGB LEDs show (boards with RGB_LED; see docs/firmware.md#rgb-leds):
// LED 1 = driver state, LED 2 = battery. Colours are worked out every
// RGB_LED_UPDATE_MS and only sent when they change.
namespace RgbStatus {

// Call once per loop(). Does nothing between updates, or on boards without RGB LEDs.
void update();

// `led test`: each LED red, green, blue and white in turn (about 4 s), so the
// chain order and colour order can be checked by eye. Prints what to expect.
void startTest(Print &out);

} // namespace RgbStatus
