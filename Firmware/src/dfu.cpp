#include "dfu.h"

#include <Arduino.h>
#include <cstring>

#include "stm32g4xx_hal.h" // needed for HAL_DeInit / rebootToDFU
#include <IWatchdog.h>

#include "board_config.h"
#include "firmware_layout.h"

// DFU_REQUEST_MAGIC (firmware_layout.h) is left in a TAMP backup register to
// ask the next boot to go straight to the ST bootloader. Backup registers
// keep their contents across a system reset. With the CAN bootloader
// installed, it sees the request first and does the jump itself.

// The firmware must be linked where the CAN bootloader starts it.
static_assert(VECT_TAB_OFFSET == APP_OFFSET, "board_build.flash_offset (board.ini) must be APP_OFFSET (firmware_layout.h)");

static void enableBackupRegisterAccess() {
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_RTCAPB_CLK_ENABLE();
}

// Direct jump into the STM32 system-memory (USB DFU) bootloader from the
// running firmware. Only safe while the independent watchdog is NOT running:
// the bootloader never reloads it, so the IWDG would reset the chip out of
// DFU mode within one timeout period.
static void jumpToBootloader() {
    __disable_irq();

    // Stop SysTick
    SysTick->CTRL = 0;

    // Deinit HAL (shuts down peripherals & interrupts)
    HAL_RCC_DeInit();
    HAL_DeInit();

    // ---- Disable USB (STM32G431 version) ----

    // Disable USB clock
    RCC->APB1ENR1 &= ~RCC_APB1ENR1_USBEN;

    // Reset USB peripheral
    RCC->APB1RSTR1 |=  RCC_APB1RSTR1_USBRST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_USBRST;

    // Reset USB pins PA11/PA12 to analog
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // Remap system memory to 0x00000000
    SYSCFG->MEMRMP = SYSCFG_MEMRMP_MEM_MODE_0;

    // System memory bootloader start
    uint32_t bootAddr = 0x1FFF0000;

    // Its interrupts must use its own vector table. The ST bootloader takes
    // VTOR as it finds it, and the firmware (linked after the CAN bootloader)
    // set it to APP_BASE: USB DFU then never enumerates. VTOR 0 = the
    // remapped system memory, as after a reset.
    SCB->VTOR = 0;
    __DSB();
    __ISB();

    // Load stack pointer and reset vector
    uint32_t sp = *(__IO uint32_t*)(bootAddr);
    uint32_t rv = *(__IO uint32_t*)(bootAddr + 4);

    // Set main stack pointer
    __set_MSP(sp);

    // Jump to bootloader
    ((void (*)(void))rv)();
}

void rebootToDFU() {
    if (bootloaderVersion()) {
        // The CAN bootloader enters the ST bootloader right after the reset,
        // from (almost) the reset state, as BOOT0 would. A direct jump from
        // the running firmware no longer brought up USB DFU once the firmware
        // moved after the CAN bootloader. The reset also stops the watchdog
        // and puts the PWM outputs back into their reset (Hi-Z) state.
        enableBackupRegisterAccess();
        TAMP->BKP0R = DFU_REQUEST_MAGIC;
        softwareReset();
    }
    if (IWatchdog.isEnabled()) {
        // The IWDG can't be stopped, but a system reset does stop it (it is
        // software-started). Reset, and let checkDfuRequestAtBoot() do the
        // jump before anything restarts the watchdog. The reset also puts all
        // the PWM outputs back into their reset (Hi-Z) state.
        enableBackupRegisterAccess();
        TAMP->BKP0R = DFU_REQUEST_MAGIC;
        NVIC_SystemReset();
    }
    jumpToBootloader();
}

void softwareReset() {
    // Disable the CAN transceiver so it stops driving RX (= BOOT0) high, and
    // take PB8 away from FDCAN so we can read what the pin is actually doing.
    pinMode(CAN_EN, OUTPUT);
    digitalWrite(CAN_EN, LOW);
    pinMode(CAN_RX_BOOT0, INPUT);

    const uint32_t start = millis();
    while (digitalRead(CAN_RX_BOOT0) == HIGH && (millis() - start) < 100) {
        // The watchdog may be running (FOC was started); don't let it fire mid-wait.
        if (IWatchdog.isEnabled()) IWatchdog.reload();
    }

    if (digitalRead(CAN_RX_BOOT0) == HIGH) {
        // Either the transceiver keeps RX driven when disabled, or the BOOT
        // button is being held. Reset anyway; the bootloader will start.
        Serial.println("WARNING: BOOT0 (PB8) still high with the CAN transceiver disabled - "
                       "the board will probably start the DFU bootloader. Press reset to recover.");
    } else {
        Serial.print("BOOT0 low after ");
        Serial.print(millis() - start);
        Serial.println(" ms - resetting");
    }
    if (IWatchdog.isEnabled()) IWatchdog.reload();
    Serial.flush();
    delay(20);

    NVIC_SystemReset();
}

void checkDfuRequestAtBoot() {
    enableBackupRegisterAccess();
    if (TAMP->BKP0R == DFU_REQUEST_MAGIC) {
        TAMP->BKP0R = 0; // one-shot, so the next reset boots normally
        jumpToBootloader();
    }
}

#if defined(HAS_DFU_BUTTON)
void initDfuButton() {
    // Idle high, pressed = low. Internal pull-up so the pin can't float (and
    // randomly reboot into DFU) if there's no external pull-up fitted.
    pinMode(DFU_BUTTON, INPUT_PULLUP);
}

void checkDfuButton() {
    static bool dfuButtonPrevState = HIGH;

    const bool dfuButtonState = digitalRead(DFU_BUTTON);
    if (dfuButtonState == LOW && dfuButtonPrevState == HIGH) {
        Serial.println("Entering DFU mode...");
        rebootToDFU();
    }
    dfuButtonPrevState = dfuButtonState;
}
#else
void initDfuButton() { }
void checkDfuButton() { }
#endif

uint8_t bootloaderVersion() {
    const volatile uint32_t *v = reinterpret_cast<const volatile uint32_t *>(FLASH_START_ADDR);
    if (v[7] != BOOTLOADER_MAGIC || v[9] != BOARD_ID) return 0;
    const uint32_t version = v[8];
    return version > 255 ? 255 : (uint8_t)version;
}

void rebootToCanBootloader() {
    enableBackupRegisterAccess();
    TAMP->BKP1R = BL_REQUEST_STAY;
    softwareReset();
}
