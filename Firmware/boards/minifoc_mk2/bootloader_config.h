#pragma once

// MiniFOC Mk2: what the CAN bootloader (src/bootloader/) needs to know.
// Plain port/pin numbers: the bootloader has no Arduino core. Also included
// by board_config.h for BOARD_ID. Keep the pins in step with board_config.h.

// Identifies the board an update image is built for (image header, CAN
// CMD_GET_BOARD_INFO). One number per board design; never reuse one.
#define BOARD_ID 2

#define BL_CAN_EN_PORT GPIOC   // CAN transceiver logic supply (VIO), HIGH = on (CAN_EN, PC13)
#define BL_CAN_EN_PIN  13
#define BL_LED_PORT    GPIOB   // USER LED D7, HIGH = on (LED_BUILTIN, PB2)
#define BL_LED_PIN     2

// 5 V comes from its own buck: nothing to set up.
#define BL_DRV8316_BUCK_5V 0
