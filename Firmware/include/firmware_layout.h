#pragma once

// Flash layout of the STM32G431CB (128 KB, 2 KB pages, one bank), shared by
// the CAN bootloader (src/bootloader/) and the firmware. See
// docs/firmware-update.md.
//
//   0x08000000  CAN bootloader      BOOTLOADER_SIZE (4 KB)
//   0x08001000  firmware            up to APP_MAX_SIZE (122 KB)
//   0x0801F800  settings page       2 KB: node ID, alignment, anti-cogging table
//
// The firmware is linked at APP_BASE (board_build.flash_offset in
// boards/*/board.ini, which must match APP_OFFSET).

#include <stdint.h>

#define FLASH_START_ADDR   0x08000000u
#define FLASH_PAGE_BYTES   2048u
#define BOOTLOADER_SIZE    0x1000u
#define APP_OFFSET         BOOTLOADER_SIZE
#define APP_BASE           (FLASH_START_ADDR + APP_OFFSET)
#define SETTINGS_PAGE_ADDR 0x0801F800u
#define APP_MAX_SIZE       (SETTINGS_PAGE_ADDR - APP_BASE)

#define RAM_START_ADDR     0x20000000u
#define RAM_END_ADDR       0x20008000u   // 32 KB (SRAM1 + SRAM2, contiguous)

// ---- Image header ------------------------------------------------------------
// Words 7-10 of a Cortex-M4 vector table are reserved (the core never reads
// them). The build (scripts/firmware_image.py) writes the image header there,
// in the .bin, so every image says what it is:
//   word 7  (0x1C)  APP_HEADER_MAGIC
//   word 8  (0x20)  image size in bytes
//   word 9  (0x24)  CRC-32 (IEEE, as zlib) of the image with this word read as 0
//   word 10 (0x28)  board ID | fw major << 8 | minor << 16 | patch << 24
// The bootloader checks it before starting the firmware and before taking
// an update. (An image flashed without it, e.g. the .elf from a debugger,
// still starts if its vector table looks right, but can't be checked.)
#define APP_HEADER_MAGIC      0x50414253u   // "SBAP"
#define APP_HEADER_MAGIC_OFS  0x1Cu
#define APP_HEADER_SIZE_OFS   0x20u
#define APP_HEADER_CRC_OFS    0x24u
#define APP_HEADER_INFO_OFS   0x28u

// The bootloader's own vector table has the same reserved words:
//   word 7 (0x1C) BOOTLOADER_MAGIC, word 8 (0x20) bootloader version,
//   word 9 (0x24) board ID. The firmware reads them to report the bootloader.
#define BOOTLOADER_MAGIC      0x4C424253u   // "SBBL"

// ---- Settings page (board_settings.cpp) ----------------------------------------
// The bootloader reads the node ID from it: a record starting with
// SETTINGS_RECORD_MAGIC (uint32), version (uint16), size (uint16, the whole
// record) and ending in a CRC-32 of the bytes before it. The node ID is
// byte SETTINGS_NODE_ID_OFS in every layout.
#define SETTINGS_RECORD_MAGIC 0x53425244u   // "SBRD"
#define SETTINGS_NODE_ID_OFS  8u

// ---- Reset requests ------------------------------------------------------------
// TAMP backup registers keep their value across a reset (not a power cycle).
// BKP0R: DFU request (dfu.cpp), BKP1R: bootloader requests below.
#define BL_REQUEST_STAY       0xB007CA11u   // firmware -> bootloader: stay (CMD_FW_UPDATE)
#define BL_REQUEST_RUN_APP    0xB007A445u   // bootloader -> itself: start the firmware straight away
#define DFU_REQUEST_MAGIC     0xDF00B007u   // -> start the ST USB DFU bootloader
