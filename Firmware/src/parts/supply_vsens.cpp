// Supply sensing through a resistor divider on an ADC1 pin (BLDC-Driver):
//   VIN -> R17 100k -> PA3 (V_SENS) -> R16 10k -> GND   =>  V_PA3 = VIN / 11
//
// V_SENS is on ADC1 together with the SOA/SOB/SOC current-sense pins, so it is
// read in two different ways:
//  - before the current sense has been initialised: a burst of conversions
//    through ADC1's registers (readBurst(): power up, calibrate, convert,
//    then reset ADC1/2 and stop its clock, which leaves the ADC as the
//    current sense expects to find it). Not analogRead(): that pulls in ~2.7
//    KB of ADC HAL code nothing else needs, and calibrates on every call;
//  - afterwards: a software-triggered REGULAR conversion on ADC1. The current
//    sense uses INJECTED conversions triggered by the PWM timer, which have
//    priority and simply interrupt a regular conversion, so the two coexist.
//    readBurst() must never be used again from that point: it would reset
//    ADC1 and silently break current sensing. That is why
//    readSupplyVoltage() returns false once supplyCurrentSenseStarted() has
//    been called.
//
// The regular conversion is started in one call and collected in a later one
// (no busy-waiting in the FOC loop).

#include "board_config.h"

#if defined(SUPPLY_SENSE_ADC_DIVIDER)

#include "hw/supply.h"
#include "can_protocol.h"

#include <Arduino.h>
#include <PeripheralPins.h>
#include <stm32yyxx_ll_adc.h>

namespace {

// Each live sample is one ADC conversion (~7 us), so sampling often costs
// nothing noticeable in the FOC loop; a first-order low-pass smooths it.
constexpr uint32_t SAMPLE_INTERVAL_MS = 10;
constexpr uint32_t FILTER_TAU_MS      = 200;

float filtered = 0;
bool haveValue = false;
uint32_t lastSampleMs = 0;

// Regular-conversion mode (after the current sense owns ADC1).
bool useRegular = false;
bool regularReady = false;   // channel configured
bool converting = false;
uint32_t channel = 0;
uint32_t conversionStartMs = 0;

float rawToVolts(float raw) {
    return raw * (VSENS_ADC_REF_V / 4095.0f) * VSENS_DIVIDER_RATIO * VSENS_CALIBRATION;
}

// ADC1 channel of V_SENS (0 = not an ADC1 pin). Also puts the pin in analog mode.
uint32_t vsensChannel() {
    const PinName pin = digitalPinToPinName(V_SENS);
    const uint32_t function = pinmap_function(pin, PinMap_ADC);
    if (function == (uint32_t)NC || pinmap_peripheral(pin, PinMap_ADC) != (void *)ADC1) return 0;
    pinmap_pinout(pin, PinMap_ADC);
    return STM_PIN_CHANNEL(function);
}

// Busy-waits for `bit` in `reg` to read `set`, for at most ~1 ms.
bool waitBit(volatile uint32_t &reg, uint32_t bit, bool set) {
    const uint32_t t0 = micros();
    while (((reg & bit) != 0) != set) {
        if (micros() - t0 > 1000) return false;
    }
    return true;
}

// Average of `samples` conversions of V_SENS through ADC1's registers. Only
// valid before the current sense starts: ADC1/2 are reset afterwards.
float readBurst(uint16_t samples) {
    static uint32_t channel = vsensChannel();
    if (channel == 0) return 0.0f;
    if (samples == 0) samples = 1;

    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN;
    (void)RCC->AHB2ENR;
    ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~ADC_CCR_CKMODE) | ADC_CCR_CKMODE; // HCLK / 4 = 40 MHz
    ADC1->CR = ADC_CR_ADVREGEN;            // out of deep power-down, regulator on
    delayMicroseconds(25);                 // regulator start-up (20 us)
    ADC1->CR = ADC_CR_ADVREGEN | ADC_CR_ADCAL; // single-ended calibration
    uint32_t sum = 0;
    bool ok = waitBit(ADC1->CR, ADC_CR_ADCAL, false);
    if (ok) {
        delayMicroseconds(1);              // >= 4 ADC clocks before ADEN
        ADC1->ISR = ADC_ISR_ADRDY;
        ADC1->CR = ADC_CR_ADVREGEN | ADC_CR_ADEN;
        ok = waitBit(ADC1->ISR, ADC_ISR_ADRDY, true);
    }
    if (ok) {
        // 247.5-cycle sample time (the ~9 kohm divider has no capacitor),
        // one conversion per start, software-triggered (CFGR reset value).
        volatile uint32_t &smpr = channel < 10 ? ADC1->SMPR1 : ADC1->SMPR2;
        const uint32_t shift = 3 * (channel % 10);
        smpr = (smpr & ~(7u << shift)) | (7u << shift);
        ADC1->SQR1 = channel << ADC_SQR1_SQ1_Pos;
        for (int32_t i = -1; i < (int32_t)samples && ok; i++) { // the first one is discarded
            ADC1->ISR = ADC_ISR_EOC;
            ADC1->CR = ADC_CR_ADVREGEN | ADC_CR_ADEN | ADC_CR_ADSTART;
            ok = waitBit(ADC1->ISR, ADC_ISR_EOC, true);
            const uint32_t raw = ADC1->DR;
            if (i >= 0) sum += raw;
        }
    }
    // Back to the reset state, as analogRead()'s HAL_ADC_DeInit left it.
    RCC->AHB2RSTR |= RCC_AHB2RSTR_ADC12RST;
    RCC->AHB2RSTR &= ~RCC_AHB2RSTR_ADC12RST;
    RCC->AHB2ENR &= ~RCC_AHB2ENR_ADC12EN;
    return ok ? rawToVolts(sum / (float)samples) : 0.0f;
}

void addSample(float v) {
    if (!haveValue) {
        filtered = v;
        haveValue = true;
        return;
    }
    // First-order low-pass: alpha = dt / tau.
    constexpr float alpha = (float)SAMPLE_INTERVAL_MS / (float)FILTER_TAU_MS;
    filtered += alpha * (v - filtered);
}

// Points the ADC1 regular sequence at V_SENS with a long sample time (the
// ~9 kohm divider has no filter capacitor, so the default 2.5-cycle sample
// time would read low). SMPRx and SQRx may only be written while no
// conversion is ongoing (ADSTART = 0 and JADSTART = 0, RM0440 21.4.12), so the
// injected (current sense) conversions are stopped for the few microseconds
// this takes and then re-armed. They are hardware-triggered by the PWM timer,
// so re-setting JADSTART simply resumes them on the next trigger.
bool configureRegularChannel() {
    const PinName pin = digitalPinToPinName(V_SENS);
    const uint32_t function = pinmap_function(pin, PinMap_ADC);
    if (function == (uint32_t)NC) {
        Serial.println("Supply monitor: V_SENS is not an ADC pin");
        return false;
    }
    if (pinmap_peripheral(pin, PinMap_ADC) != (void *)ADC1) {
        Serial.println("Supply monitor: V_SENS is not on ADC1");
        return false;
    }
    if (!LL_ADC_IsEnabled(ADC1)) {
        Serial.println("Supply monitor: ADC1 not enabled (current sense not running?)");
        return false;
    }
    channel = __LL_ADC_DECIMAL_NB_TO_CHANNEL(STM_PIN_CHANNEL(function));
    pinmap_pinout(pin, PinMap_ADC); // GPIO to analog mode

    const bool injectedRunning = LL_ADC_INJ_IsConversionOngoing(ADC1);
    if (injectedRunning) {
        LL_ADC_INJ_StopConversion(ADC1);
        const uint32_t t0 = micros();
        while (LL_ADC_INJ_IsStopConversionOngoing(ADC1)) {
            if (micros() - t0 > 100) break; // a conversion takes < 1 us here
        }
    }
    // A stray regular conversion (shouldn't be one) would block the writes too.
    if (LL_ADC_REG_IsConversionOngoing(ADC1)) {
        LL_ADC_REG_StopConversion(ADC1);
        while (LL_ADC_REG_IsStopConversionOngoing(ADC1)) { }
    }

    LL_ADC_SetChannelSamplingTime(ADC1, channel, LL_ADC_SAMPLINGTIME_247CYCLES_5);
    LL_ADC_SetChannelSingleDiff(ADC1, channel, LL_ADC_SINGLE_ENDED);
    LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_DISABLE);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, channel);
    LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_SOFTWARE);
    LL_ADC_REG_SetContinuousMode(ADC1, LL_ADC_REG_CONV_SINGLE);

    if (injectedRunning) LL_ADC_INJ_StartConversion(ADC1);

    LL_ADC_ClearFlag_EOC(ADC1);
    LL_ADC_ClearFlag_OVR(ADC1);
    return true;
}

void sampleRegular(uint32_t now) {
    if (!regularReady) return;
    if (!converting) {
        LL_ADC_ClearFlag_EOC(ADC1);
        LL_ADC_REG_StartConversion(ADC1);
        converting = true;
        conversionStartMs = now;
        return;
    }
    if (LL_ADC_IsActiveFlag_EOC(ADC1)) {
        const uint32_t raw = LL_ADC_REG_ReadConversionData12(ADC1); // also clears EOC
        converting = false;
        lastSampleMs = now;
        addSample(rawToVolts(raw));
    } else if (now - conversionStartMs > 10) {
        // ~7 us expected; give up on this one and start again.
        converting = false;
    }
}

} // namespace

const char *supplySensorName() { return "V_SENS"; }

uint32_t supplyCapabilities() { return CAP_MEASURES_SUPPLY_VOLTAGE; }

void supplyBegin() {
    // The first sample (one interval from now) seeds the filter. Not seeded
    // from measuredSupplyVoltageOrDefault(): that returns the 12 V fallback
    // when VIN is out of range (e.g. USB power only), which would be
    // reported to the host as a real reading.
    lastSampleMs = millis();
}

bool readSupplyVoltage(float &volts) {
    if (useRegular) return false; // readBurst() would break the current sense
    volts = readBurst(64);
    return true;
}

bool readSupplyCurrent(float &) { return false; }

void supplyCurrentSenseStarted() {
    useRegular = true;
    converting = false;
    regularReady = configureRegularChannel();
    if (regularReady) Serial.println("Supply monitor: live VIN via ADC1 regular conversions");
}

void updateSupplyMonitor() {
    const uint32_t now = millis();
    if (useRegular) {
        // Start a conversion once the interval has passed; collect it on a
        // later call.
        if (converting || now - lastSampleMs >= SAMPLE_INTERVAL_MS) sampleRegular(now);
        return;
    }
    if (now - lastSampleMs < SAMPLE_INTERVAL_MS) return;
    lastSampleMs = now;
    // Short burst: ~6.5 us per conversion, ~40 us of power-up and calibration.
    addSample(readBurst(4));
}

float supplyVoltageNow() { return haveValue ? filtered : 0.0f; }

bool supplyCurrentNow(float &) { return false; }

#endif // SUPPLY_SENSE_ADC_DIVIDER
