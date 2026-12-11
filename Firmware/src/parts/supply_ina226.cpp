// Supply sensing with an INA226 power monitor on I2C1 (MiniFOC):
//   V_IN -> shunt (INA226_SHUNT_OHMS) -> V_M (DRV8316 + 5 V buck)
// Bus voltage is measured on the V_IN side. Current is positive when the
// board draws from the supply and negative when the motor regenerates.
//
// I2C1 is driven at register level here, not with the Wire library: ~9.8 KB
// less flash (Wire and the library code using it are left out, see
// custom_no_i2c in board.ini), and the readings for the heartbeat are taken
// without blocking the FOC loop (updateSupplyMonitor() checks a flag and
// moves one step on per call; a register read takes ~150 us of bus time).

#include "board_config.h"

#if defined(SUPPLY_SENSE_INA226)

#include "hw/supply.h"
#include "can_protocol.h"

#include <Arduino.h>
#include <pinmap.h>

namespace {

// How often the live voltage and current for the heartbeat are read. No
// software filter: the INA226 already averages (CONFIG_VALUE).
constexpr uint32_t SAMPLE_INTERVAL_MS = 100;

constexpr uint8_t REG_CONFIG   = 0x00;
constexpr uint8_t REG_SHUNT_V  = 0x01; // signed, 2.5 uV/LSB
constexpr uint8_t REG_BUS_V    = 0x02; // 1.25 mV/LSB
constexpr uint8_t REG_MANUF_ID = 0xFE; // 0x5449 ("TI")
constexpr uint8_t REG_DIE_ID   = 0xFF; // 0x2260

// RESET=0, AVG=16 (010), VBUSCT=1.1 ms (100), VSHCT=1.1 ms (100),
// MODE=shunt+bus continuous (111). One averaged result every ~35 ms.
constexpr uint16_t CONFIG_VALUE = 0x4527;

constexpr float SHUNT_LSB_V = 2.5e-6f;
constexpr float BUS_LSB_V   = 1.25e-3f;

// ---- I2C1 master ----------------------------------------------------------------
// 400 kHz from PCLK1 (160 MHz) / 10 = 16 MHz: the RM0440 example timing for a
// 16 MHz I2C clock (PRESC 9, SCLDEL 3, SDADEL 2, SCLH 3, SCLL 9).
constexpr uint32_t I2C_TIMING = 0x90320309;
constexpr uint32_t I2C_TIMEOUT_US = 2000;
constexpr uint32_t I2C_ERRORS = I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR;
constexpr uint32_t SADD = (uint32_t)INA226_I2C_ADDR << 1;

void i2cBegin() {
    pin_function(digitalPinToPinName(I2C1_SDA), STM_PIN_DATA(STM_MODE_AF_OD, GPIO_NOPULL, GPIO_AF4_I2C1));
    pin_function(digitalPinToPinName(I2C1_SCL), STM_PIN_DATA(STM_MODE_AF_OD, GPIO_NOPULL, GPIO_AF4_I2C1));
    RCC->CCIPR &= ~RCC_CCIPR_I2C1SEL; // kernel clock = PCLK1
    __HAL_RCC_I2C1_CLK_ENABLE();
    I2C1->CR1 = 0;
    I2C1->TIMINGR = I2C_TIMING;
    I2C1->CR1 = I2C_CR1_PE;
}

// After a NACK, bus error or timeout: clear the flags and reset the
// peripheral (PE off and on) so the next transfer starts clean.
void i2cRecover() {
    I2C1->CR1 &= ~I2C_CR1_PE;
    while (I2C1->CR1 & I2C_CR1_PE) { }
    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    I2C1->CR1 = I2C_CR1_PE;
}

// One 16-bit register read (pointer write, repeated start, 2 bytes), moved
// on one step per poll() so the caller never waits for the bus.
class RegisterRead {
public:
    enum Result : uint8_t { Busy, Done, Failed };

    void start(uint8_t reg) {
        reg_ = reg;
        startUs_ = micros();
        I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF;
        I2C1->CR2 = SADD | (1u << I2C_CR2_NBYTES_Pos) | I2C_CR2_START; // write the pointer, no stop
        step_ = Step::Pointer;
    }

    bool active() const { return step_ != Step::Idle; }

    void abort() {
        if (active()) i2cRecover();
        step_ = Step::Idle;
    }

    Result poll(uint16_t &value) {
        if (step_ == Step::Idle) return Failed;
        const uint32_t isr = I2C1->ISR;
        if ((isr & I2C_ERRORS) || micros() - startUs_ > I2C_TIMEOUT_US) {
            abort();
            return Failed;
        }
        switch (step_) {
            case Step::Pointer:
                if (isr & I2C_ISR_TXIS) { I2C1->TXDR = reg_; step_ = Step::PointerSent; }
                break;
            case Step::PointerSent:
                if (isr & I2C_ISR_TC) {
                    I2C1->CR2 = SADD | I2C_CR2_RD_WRN | (2u << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
                    step_ = Step::High;
                }
                break;
            case Step::High:
                if (isr & I2C_ISR_RXNE) { high_ = (uint8_t)I2C1->RXDR; step_ = Step::Low; }
                break;
            case Step::Low:
                if (isr & I2C_ISR_RXNE) { low_ = (uint8_t)I2C1->RXDR; step_ = Step::Stop; }
                break;
            case Step::Stop:
                if (isr & I2C_ISR_STOPF) {
                    I2C1->ICR = I2C_ICR_STOPCF;
                    step_ = Step::Idle;
                    value = (uint16_t)(high_ << 8 | low_);
                    return Done;
                }
                break;
            default:
                break;
        }
        return Busy;
    }

private:
    enum class Step : uint8_t { Idle, Pointer, PointerSent, High, Low, Stop };
    Step step_ = Step::Idle;
    uint8_t reg_ = 0, high_ = 0, low_ = 0;
    uint32_t startUs_ = 0;
};

RegisterRead reader;

// Blocking read, for set-up and the bench-test firmware (cancels a
// background read in progress).
bool readReg(uint8_t reg, uint16_t &value) {
    reader.abort();
    reader.start(reg);
    for (;;) {
        const RegisterRead::Result r = reader.poll(value);
        if (r != RegisterRead::Busy) return r == RegisterRead::Done;
    }
}

bool writeReg(uint8_t reg, uint16_t value) {
    reader.abort();
    const uint32_t t0 = micros();
    I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF;
    I2C1->CR2 = SADD | (3u << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
    const uint8_t bytes[3] = { reg, (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
    for (uint8_t i = 0; i < 4;) {
        const uint32_t isr = I2C1->ISR;
        if ((isr & I2C_ERRORS) || micros() - t0 > I2C_TIMEOUT_US) {
            i2cRecover();
            return false;
        }
        if (i < 3 && (isr & I2C_ISR_TXIS)) {
            I2C1->TXDR = bytes[i++];
        } else if (i == 3 && (isr & I2C_ISR_STOPF)) {
            I2C1->ICR = I2C_ICR_STOPCF;
            i++;
        }
    }
    return true;
}

bool present = false;

float liveVolts = 0;
float liveAmps = 0;
bool haveAmps = false;
uint32_t lastSampleMs = 0;
uint8_t failedReads = 0;

enum class Sample : uint8_t { Wait, Voltage, Current };
Sample sample = Sample::Wait;
float sampleVolts = 0;

void sampleFailed() {
    sample = Sample::Wait;
    if (++failedReads >= 3) {
        liveVolts = 0;  // stop reporting stale values
        haveAmps = false;
    }
}

} // namespace

const char *supplySensorName() { return "INA226"; }

uint32_t supplyCapabilities() { return CAP_MEASURES_SUPPLY_VOLTAGE | CAP_MEASURES_INPUT_CURRENT; }

void supplyBegin() {
    i2cBegin();

    uint16_t manuf = 0, die = 0;
    present = readReg(REG_MANUF_ID, manuf) && readReg(REG_DIE_ID, die)
           && manuf == 0x5449 && die == 0x2260
           && writeReg(REG_CONFIG, CONFIG_VALUE);
    if (!present) {
        Serial.print("WARNING: INA226 power monitor not found at 0x");
        Serial.println(INA226_I2C_ADDR, HEX);
        return;
    }
    // Let the first averaged conversion finish before anyone reads it.
    delay(40);
}

bool readSupplyVoltage(float &volts) {
    sample = Sample::Wait; // readReg() cancels a background read
    uint16_t raw;
    if (!present || !readReg(REG_BUS_V, raw)) return false;
    volts = raw * BUS_LSB_V;
    return true;
}

bool readSupplyCurrent(float &amps) {
    sample = Sample::Wait;
    uint16_t raw;
    if (!present || !readReg(REG_SHUNT_V, raw)) return false;
    amps = static_cast<int16_t>(raw) * SHUNT_LSB_V / INA226_SHUNT_OHMS;
    return true;
}

void supplyCurrentSenseStarted() { }

// One step of the background reading per call (see RegisterRead): never waits.
void updateSupplyMonitor() {
    if (!present) return;
    uint16_t raw;
    switch (sample) {
        case Sample::Wait: {
            const uint32_t now = millis();
            if (lastSampleMs != 0 && now - lastSampleMs < SAMPLE_INTERVAL_MS) return;
            lastSampleMs = now ? now : 1;
            reader.start(REG_BUS_V);
            sample = Sample::Voltage;
            return;
        }
        case Sample::Voltage:
            switch (reader.poll(raw)) {
                case RegisterRead::Busy: return;
                case RegisterRead::Failed: sampleFailed(); return;
                case RegisterRead::Done: break;
            }
            sampleVolts = raw * BUS_LSB_V;
            reader.start(REG_SHUNT_V);
            sample = Sample::Current;
            return;
        case Sample::Current:
            switch (reader.poll(raw)) {
                case RegisterRead::Busy: return;
                case RegisterRead::Failed: sampleFailed(); return;
                case RegisterRead::Done: break;
            }
            liveVolts = sampleVolts;
            liveAmps = static_cast<int16_t>(raw) * SHUNT_LSB_V / INA226_SHUNT_OHMS;
            haveAmps = true;
            failedReads = 0;
            sample = Sample::Wait;
            return;
    }
}

float supplyVoltageNow() { return liveVolts; }

bool supplyCurrentNow(float &amps) {
    if (!haveAmps) return false;
    amps = liveAmps;
    return true;
}

#endif // SUPPLY_SENSE_INA226
