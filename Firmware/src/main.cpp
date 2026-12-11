#include <Arduino.h>

#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include <IWatchdog.h>

#include "utilities/stm32math/STM32G4CORDICTrigFunctions.h"

#include "board_config.h"
#include "motor_config.h"
#include "board_settings.h"
#include "can_bus.h"
#include "can_protocol.h"
#include "motor_control.h"
#include "hw/supply.h"
#include "serial_console.h"
#include "dfu.h"
#include "cogging.h"
#include "battery.h"
#include "rgb_status.h"
#include "hw/rgb_led.h"

// LED patterns: unconfigured = fast blink (5 Hz), idle = short blip every
// second, running = solid on, FOC start failed = double blink. Off on boards
// with RGB LEDs, which show the state instead (rgb_status.cpp).
static void updateStatusLed() {
    if (RgbLed::available()) return;
    const uint32_t t = millis();
    bool on;
    switch (driverState()) {
        case DRIVER_STATE_RUNNING: on = true;                                 break;
        case DRIVER_STATE_IDLE:    on = (t % 1000) < 50;                      break;
        case DRIVER_STATE_FAULT:   { const uint32_t p = t % 1000;
                                     on = p < 100 || (p >= 200 && p < 300); } break;
        default:                   on = (t % 200) < 100;                      break;
    }
    digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
}

static void printUnconfiguredHelp() {
    Serial.println("*** Board not configured: CAN is disabled. ***");
    Serial.println("    Type `set node 1-15` (or `set side left|right` for node 1/2), then `save`. `help` lists all commands.");
}

void setup() {
    // Must come first: finishes a DFU request made just before a reset.
    checkDfuRequestAtBoot();

    Serial.begin(115200);

    // Give a serial terminal a moment to connect so the boot messages can be
    // seen; carries on as soon as one does (or after the timeout, e.g. when
    // running on the robot with no USB host).
    const uint32_t waitStart = millis();
    while (!Serial && millis() - waitStart < BOOT_SERIAL_WAIT_MS) { }
    Serial.println("begin");
    Serial.print("Board: ");
    Serial.println(BOARD_MODEL);

    // Both devices share SPI1: drive both CS lines high (deselected) before
    // any SPI traffic, otherwise pinMode(OUTPUT) leaves them low and the
    // DRV8316 and the encoder both drive MISO during sensor.init().
    pinMode(DRV_CS, OUTPUT);
    digitalWrite(DRV_CS, HIGH);
    pinMode(ENC_CS, OUTPUT);
    digitalWrite(ENC_CS, HIGH);

    pinMode(SO_A, INPUT);
    pinMode(SO_B, INPUT);
    pinMode(SO_C, INPUT);

    pinMode(LED_BUILTIN, OUTPUT);
    RgbLed::begin();

    // CAN transceiver on (HIGH = on on every board so far).
    pinMode(CAN_EN, OUTPUT);
    digitalWrite(CAN_EN, HIGH);

    initDfuButton();

    SimpleFOCDebug::enable(&Serial);

    SimpleFOC_CORDIC_Config();

    if (!RgbLed::available()) digitalWrite(LED_BUILTIN, HIGH); // on while booting

    if (IWatchdog.isReset(true)) {
        Serial.println("WARNING: the last reset was caused by the watchdog (firmware stalled)");
    }

    if (firmwareOverlapsSettings()) {
        Serial.println("ERROR: firmware image overlaps the settings flash page (>122 KB) - settings can't be saved!");
    }
    if (!loadBoardSettings()) {
        Serial.println("No valid board settings in flash.");
    }
    Cogging::begin(); // the anti-cogging table, stored after the settings
    printConfig();

    if (boardConfigured()) {
        configureAndStartCAN();
    } else {
        printUnconfiguredHelp();
    }

    // Before setupFOC(), which measures the supply voltage.
    supplyBegin();

    setupFOC();

    digitalWrite(LED_BUILTIN, LOW);
}

void loop() {
    // Only running once FOC has started (see motor_control.cpp).
    if (IWatchdog.isEnabled()) IWatchdog.reload();

    checkDfuButton();
    pollSerialConsole();

    motorControlLoop();

    updateSupplyMonitor();
    Battery::update();

    pollCAN();

    updateStatusLed();
    RgbStatus::update();

    // Periodic reminder, since the boot message is easy to miss.
    static uint32_t lastReminderMs = 0;
    if (!boardConfigured() && millis() - lastReminderMs > 10'000) {
        lastReminderMs = millis();
        printUnconfiguredHelp();
    }
}
