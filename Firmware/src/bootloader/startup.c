// CAN bootloader start-up: vector table and reset handler. No interrupts are
// used (everything is polled), so the table stops after the core's 16 entries.
// Words 7-9 identify the bootloader to the firmware (firmware_layout.h).

#include <stdint.h>

#include "firmware_layout.h"
#include "bootloader_config.h"

#define BOOTLOADER_VERSION 1

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern int bootloaderMain(void);

void Reset_Handler(void);
void Fault_Handler(void);

__attribute__((section(".isr_vector"), used))
void *const vectorTable[16] = {
    &_estack,
    (void *)Reset_Handler,
    (void *)Fault_Handler,  // NMI
    (void *)Fault_Handler,  // HardFault
    (void *)Fault_Handler,  // MemManage
    (void *)Fault_Handler,  // BusFault
    (void *)Fault_Handler,  // UsageFault
    (void *)BOOTLOADER_MAGIC,
    (void *)BOOTLOADER_VERSION,
    (void *)BOARD_ID,
    0, 0, 0, 0, 0, 0,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    for (uint32_t *dst = &_sdata; dst < &_edata;) *dst++ = *src++;
    for (uint32_t *dst = &_sbss; dst < &_ebss;) *dst++ = 0;
    bootloaderMain();
    for (;;) { }
}

// A fault in the bootloader: stop. (A reset could land in the ST DFU
// bootloader while the CAN transceiver holds BOOT0 high, see dfu.h.)
void Fault_Handler(void) {
    for (;;) { }
}
