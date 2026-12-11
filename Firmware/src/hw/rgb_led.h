#pragma once

#include <cstdint>

// Addressable RGB LEDs (WS2812B and compatible) on one data pin. The bits go
// out by DMA into a timer's compare register, so sending takes no CPU time and
// no interrupts: the FOC loop isn't held up. Boards without RGB_LED in their
// board header get versions that do nothing (available() is false).
//
// Implemented in src/parts/rgb_ws2812.cpp.
namespace RgbLed {

// True if the board has the LEDs and begin() succeeded.
bool available();

// LEDs in the chain (0 on boards without them).
uint8_t count();

// Sets up the timer, DMA and pin, and switches all LEDs off. Call once from setup().
void begin();

// Colour of LED i (0 = first in the chain), 0-255 per channel at full
// brightness; RGB_LED_BRIGHTNESS (motor_config.h) scales it when sent.
void set(uint8_t i, uint8_t r, uint8_t g, uint8_t b);

// Sends the colours if any changed and the previous frame (plus the LEDs'
// reset time) is over. A few microseconds when it sends, nothing otherwise.
void show();

} // namespace RgbLed
