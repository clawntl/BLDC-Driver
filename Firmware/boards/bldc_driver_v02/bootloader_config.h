#pragma once

// BLDC-Driver v0.2: what the CAN bootloader (src/bootloader/) needs to know.
// Plain port/pin numbers: the bootloader has no Arduino core. Also included
// by board_config.h for BOARD_ID. Keep the pins in step with board_config.h.

// Identifies the board an update image is built for (image header, CAN
// CMD_GET_BOARD_INFO). One number per board design; never reuse one.
#define BOARD_ID 1

#define BL_CAN_EN_PORT GPIOC   // CAN transceiver enable, HIGH = on (CAN_EN, PC10)
#define BL_CAN_EN_PIN  10
#define BL_LED_PORT    GPIOC   // status LED, HIGH = on (LED_BUILTIN, PC6)
#define BL_LED_PIN     6

// The DRV8316's buck converter makes the 5 V for the CAN transceiver and
// powers up at 3.3 V: the bootloader sets it to 5 V over SPI1 (bit-banged).
#define BL_DRV8316_BUCK_5V 1
#define BL_SPI_PORT    GPIOA   // SCK PA5, MISO PA6, MOSI PA7, DRV8316 CS PA4
#define BL_SPI_SCK     5
#define BL_SPI_MISO    6
#define BL_SPI_MOSI    7
#define BL_DRV_CS      4
#define BL_ENC_CS_PORT GPIOC   // encoder CS PC4: held high (deselected)
#define BL_ENC_CS_PIN  4
