// Phase current through inline shunts and external amplifiers (MiniFOC:
// INA241A3). Board header: CURRENT_SENSE_SHUNT_OHMS, CURRENT_SENSE_GAIN,
// CURRENT_SENSE_OFFSET_HINT, SO_A/B/C.

#include "board_config.h"

#if defined(CURRENT_SENSE_INLINE)

#include "hw/current_sense.h"

static InlineCurrentSense current_sense(CURRENT_SENSE_SHUNT_OHMS, CURRENT_SENSE_GAIN, SO_A, SO_B, SO_C);

CurrentSense &boardCurrentSense() { return current_sense; }
const char *currentSenseName() { return "inline shunts"; }
// Amplifier output centred on 3V3 / 2.
float currentSenseRangeA() { return 1.65f / (CURRENT_SENSE_SHUNT_OHMS * CURRENT_SENSE_GAIN); }
// Inline sensing reads at any time; offsets are calibrated at zero current
// with the power stage off.
bool currentSenseCalibratesWithPwm() { return false; }
const char *currentSenseOffsetHint() { return CURRENT_SENSE_OFFSET_HINT; }
// No offset check in init() here, so keep SimpleFOC's driverAlign().
bool currentSenseCanSkipAlign() { return false; }

void currentSensePrepareDriver(DRV8316Driver &) { }

// ---------------------------------------------------------------------------
// Fast phase-current reads.
//
// SimpleFOC reads inline shunts with analogRead(), which on STM32duino sets
// up and calibrates the ADC on every call: ~150 us each, 3 per loopFOC(), so
// the FOC loop ran at ~2 kHz with 97 % of it waiting for the ADC. This
// replaces SimpleFOC's (weak) read: the ADC is set up once and a read is one
// software-started conversion, ~1.5 us. 12 bits instead of analogRead's 10.
//
// Only for boards with inline sensing; nothing else on them may use
// analogRead() on the same ADC (it would switch the ADC off and change its
// settings; a read here then sets it up again, slowly, once).

#include <Arduino.h>
#include <PeripheralPins.h>
#include <pinmap.h>

namespace {

constexpr float VOLTS_PER_COUNT = 3.3f / 4096.0f;
constexpr uint32_t SAMPLE_TIME = 0b100;   // 47.5 ADC clocks (1.2 us at 40 MHz)

struct FastPin {
    int pin = -1;
    ADC_TypeDef *adc = nullptr;
    uint32_t channel = 0;
};
FastPin fastPins[3];

// Bounded wait: a stuck ADC returns a wrong reading, not a hang (the
// watchdog would reset the board in the middle of FOC).
template <typename F> bool waitFor(F done) {
    for (uint32_t i = 0; i < 100000; i++) if (done()) return true;
    return false;
}

void enableAdc(ADC_TypeDef *adc) {
    __HAL_RCC_ADC12_CLK_ENABLE();
    if (adc->CR & ADC_CR_ADEN) {
        if (adc->CR & ADC_CR_ADSTART) {
            adc->CR |= ADC_CR_ADSTP;
            waitFor([&] { return !(adc->CR & ADC_CR_ADSTART); });
        }
    } else {
        // Synchronous clock HCLK/4 = 40 MHz (only settable with both ADCs off).
        if (!(ADC1->CR & ADC_CR_ADEN) && !(ADC2->CR & ADC_CR_ADEN)) {
            ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~ADC_CCR_CKMODE) | ADC_CCR_CKMODE_0 | ADC_CCR_CKMODE_1;
        }
        adc->CR = 0;                          // leave deep power-down
        adc->CR = ADC_CR_ADVREGEN;            // regulator on
        delayMicroseconds(25);                // tADCVREG_STUP 20 us
        adc->CR = ADC_CR_ADVREGEN | ADC_CR_ADCAL; // single-ended calibration
        waitFor([&] { return !(adc->CR & ADC_CR_ADCAL); });
        delayMicroseconds(1);
        adc->ISR = ADC_ISR_ADRDY;
        adc->CR = ADC_CR_ADVREGEN | ADC_CR_ADEN;
        waitFor([&] { return (adc->ISR & ADC_ISR_ADRDY) != 0; });
    }
    // 12-bit, right-aligned, single conversion, software start, no DMA.
    adc->CFGR = ADC_CFGR_OVRMOD | ADC_CFGR_JQDIS;
    adc->CFGR2 = 0;
}

const FastPin *fastPin(int pin) {
    for (FastPin &p : fastPins) if (p.pin == pin) return &p;
    for (FastPin &p : fastPins) {
        if (p.pin != -1) continue;
        const PinName name = digitalPinToPinName(pin);
        ADC_TypeDef *adc = (ADC_TypeDef *)pinmap_peripheral(name, PinMap_ADC);
        if (adc == nullptr) return nullptr;
        pinmap_pinout(name, PinMap_ADC);      // analog mode
        p.adc = adc;
        p.channel = STM_PIN_CHANNEL(pinmap_function(name, PinMap_ADC));
        p.pin = pin;
        return &p;
    }
    return nullptr;
}

} // namespace

float _readADCVoltageInline(const int pin, const void *) {
    const FastPin *p = fastPin(pin);
    if (p == nullptr) return 0.0f;
    ADC_TypeDef *adc = p->adc;
    if ((adc->CR & (ADC_CR_ADEN | ADC_CR_ADDIS)) != ADC_CR_ADEN || (adc->CFGR & ADC_CFGR_RES)) enableAdc(adc);

    const uint32_t ch = p->channel;
    if (ch < 10) adc->SMPR1 = (adc->SMPR1 & ~(7u << (3 * ch))) | (SAMPLE_TIME << (3 * ch));
    else         adc->SMPR2 = (adc->SMPR2 & ~(7u << (3 * (ch - 10)))) | (SAMPLE_TIME << (3 * (ch - 10)));
    adc->SQR1 = ch << ADC_SQR1_SQ1_Pos;       // one conversion: this channel
    adc->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    adc->CR |= ADC_CR_ADSTART;
    waitFor([&] { return (adc->ISR & ADC_ISR_EOC) != 0; });
    return adc->DR * VOLTS_PER_COUNT;
}

#endif // CURRENT_SENSE_INLINE
