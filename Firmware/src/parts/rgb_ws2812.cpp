// WS2812B RGB LEDs on a TIM2 channel 4 pin (MiniFOC Mk2: PA3, AF1), sent by
// DMA. Board header: RGB_LED (pin), RGB_LED_COUNT.
//
// TIM2 runs freely with a period of one bit (1.40 us). Each update event
// requests a DMA transfer of the next compare value (high time of that bit)
// into CCR4; with the compare preload on, the value written at one update is
// used for the following bit. The frame ends with zeros, so the line stays
// low afterwards (the LEDs latch after >280 us low). No interrupt is used: a
// new frame is started from show() once the DMA count has reached 0.
//
// The data line is 3.3 V into LEDs powered from 5 V (VIH 0.7 VDD = 3.5 V), so
// now and then a frame is read wrongly. The frame is therefore sent again
// every REFRESH_US even when nothing changed: a bad frame is shown for at most
// that long (invisible) instead of until the next change (a visible flash).
//
// Uses TIM2, DMA1 channel 6 and DMAMUX1 channel 5, none of which anything
// else in the firmware uses (the motor PWM is TIM1; nothing else uses DMA).

#include "board_config.h"
#include "hw/rgb_led.h"

#if defined(RGB_LED)

#include <Arduino.h>
#include <PeripheralPins.h>
#include <pinmap.h>

#include "motor_config.h"

#ifndef RGB_LED_COUNT
#error "RGB_LED needs RGB_LED_COUNT in the board header"
#endif

namespace {

constexpr uint8_t N = RGB_LED_COUNT;
constexpr int BITS = N * 24;
constexpr int TAIL = 2;                 // zero compare values: line low after the last bit
// Bit timing [ns]. WS2812B-2020: T0H 220-380, T1H 580-1000, T0L/T1L 580-1000.
// T1H sits well above its minimum: the data line is 3.3 V into a 5 V LED, so
// the LED sees each high pulse a little shorter than it is sent, and a short
// '1' read as a '0' made the LEDs flicker (T1H 650 ns, 1.25 us bits).
constexpr uint32_t BIT_NS = 1400;
constexpr uint32_t T0H_NS = 300;
constexpr uint32_t T1H_NS = 800;
constexpr uint32_t FRAME_US = (BITS + TAIL) * BIT_NS / 1000 + 1;
constexpr uint32_t LATCH_US = 300;      // WS2812B-2020: reset (latch) > 280 us low
constexpr uint32_t REFRESH_US = 2000;   // resend an unchanged frame this often

DMA_Channel_TypeDef *const DMA_CH = DMA1_Channel6;
DMAMUX_Channel_TypeDef *const DMA_MUX = DMAMUX1_Channel5; // DMA1 channel 6 = DMAMUX channel 5
constexpr uint32_t DMA_DONE_CLEAR = DMA_IFCR_CGIF6;

uint32_t frame[BITS + TAIL];            // compare values, one per bit
uint32_t t0h = 0, t1h = 0;              // high times of a 0 and a 1 bit [timer ticks]
uint8_t want[N][3];                     // r, g, b
uint8_t shown[N][3];
bool dirty = true;
bool ready = false;
uint32_t lastStartUs = 0;

// TIM2's kernel clock: PCLK1, doubled when APB1 is divided (RM0440 6.2.12).
uint32_t timerClock() {
    uint32_t clk = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) >= RCC_CFGR_PPRE1_2) clk *= 2;
    return clk;
}

inline uint8_t scale(uint8_t v) {
    return (uint8_t)(((uint16_t)v * RGB_LED_BRIGHTNESS + 127) / 255);
}

void build();

} // namespace

namespace RgbLed {

bool available() { return ready; }
uint8_t count() { return ready ? N : 0; }

void begin() {
    const PinName pin = digitalPinToPinName(RGB_LED);
    if (pinmap_peripheral(pin, PinMap_TIM) != (void *)TIM2
        || STM_PIN_CHANNEL(pinmap_function(pin, PinMap_TIM)) != 4) {
        Serial.println("RGB LEDs: RGB_LED must be a TIM2_CH4 pin; LEDs not used");
        return;
    }

    const uint32_t clk = timerClock();
    const uint32_t mhz = clk / 1000000;
    const uint32_t period = mhz * BIT_NS / 1000;
    t0h = mhz * T0H_NS / 1000;
    t1h = mhz * T1H_NS / 1000;

    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    TIM2->CR1 = 0;
    TIM2->PSC = 0;
    TIM2->ARR = period - 1;
    TIM2->CCR4 = 0;
    TIM2->CCMR2 = (TIM2->CCMR2 & ~(TIM_CCMR2_CC4S | TIM_CCMR2_OC4M))
                | TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1      // PWM mode 1
                | TIM_CCMR2_OC4PE;                         // compare preload
    TIM2->CCER |= TIM_CCER_CC4E;
    TIM2->DIER = TIM_DIER_UDE;                             // DMA request on update
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    DMA_CH->CCR = 0;
    DMA_MUX->CCR = DMA_REQUEST_TIM2_UP;
    DMA_CH->CPAR = (uint32_t)&TIM2->CCR4;

    // Low until the first frame, then the timer drives it. Slowest edges
    // (still a few ns against 300 ns pulses): less ringing at the LED input.
    pinmap_pinout(pin, PinMap_TIM);
    LL_GPIO_SetPinSpeed(get_GPIO_Port(STM_PORT(pin)), STM_LL_GPIO_PIN(pin), LL_GPIO_SPEED_FREQ_LOW);

    memset(want, 0, sizeof(want));
    memset(shown, 0xFF, sizeof(shown));
    dirty = true;
    ready = true;
    lastStartUs = micros() - FRAME_US - LATCH_US;
    show();
}

void set(uint8_t i, uint8_t r, uint8_t g, uint8_t b) {
    if (i >= N) return;
    if (want[i][0] == r && want[i][1] == g && want[i][2] == b) return;
    want[i][0] = r;
    want[i][1] = g;
    want[i][2] = b;
    dirty = true;
}

void show() {
    if (!ready) return;
    const uint32_t since = micros() - lastStartUs;
    if (!dirty && since < REFRESH_US) return;
    if ((DMA_CH->CCR & DMA_CCR_EN) && DMA_CH->CNDTR != 0) return; // frame still going out
    if (since < FRAME_US + LATCH_US) return;                     // let the LEDs latch it
    if (dirty && memcmp(want, shown, sizeof(want)) != 0) build();
    dirty = false;

    DMA_CH->CCR = 0;
    DMA1->IFCR = DMA_DONE_CLEAR;
    DMA_CH->CMAR = (uint32_t)frame;
    DMA_CH->CNDTR = BITS + TAIL;
    DMA_CH->CCR = DMA_CCR_DIR | DMA_CCR_MINC
                | DMA_CCR_MSIZE_1 | DMA_CCR_PSIZE_1   // 32-bit both sides
                | DMA_CCR_EN;
    lastStartUs = micros();
}

} // namespace RgbLed

namespace {

// Compare values for `want`. WS2812 order: green, red, blue; MSB first.
void build() {
    uint32_t *p = frame;
    for (uint8_t i = 0; i < N; i++) {
        const uint8_t grb[3] = { scale(want[i][1]), scale(want[i][0]), scale(want[i][2]) };
        for (uint8_t c = 0; c < 3; c++) {
            for (int8_t bit = 7; bit >= 0; bit--) *p++ = (grb[c] >> bit) & 1 ? t1h : t0h;
        }
    }
    for (int i = 0; i < TAIL; i++) *p++ = 0;
    memcpy(shown, want, sizeof(want));
}

} // namespace

#else // no RGB LEDs on this board

namespace RgbLed {
bool available() { return false; }
uint8_t count() { return 0; }
void begin() {}
void set(uint8_t, uint8_t, uint8_t, uint8_t) {}
void show() {}
} // namespace RgbLed

#endif
