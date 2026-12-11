// CAN bootloader for the STM32G431 boards: takes a new firmware image over
// CAN or CAN FD. Protocol: BL_* in include/can_protocol.h; flash layout:
// include/firmware_layout.h; overview: docs/firmware-update.md.
//
// Bare metal (registers only, no HAL or Arduino core) and polled, to fit in
// 4 KB. Runs at 80 MHz from the PLL (HSE 16 MHz, or HSI 16 MHz if the
// crystal doesn't start). The motor power stage is never touched: the PWM
// pins stay inputs (the DRV8316 pulls them low).
//
// At every reset:
//   1. A request left in a backup register by the previous run:
//      DFU_REQUEST_MAGIC -> the ST USB DFU bootloader; BL_REQUEST_RUN_APP ->
//      the firmware, straight away (the window below already ran).
//   2. Otherwise the firmware is checked (header, CRC). Valid and not asked
//      to stay (BL_REQUEST_STAY, from CMD_FW_UPDATE): listen BL_WINDOW_MS for
//      a BL_* command, then start the firmware. Any BL_* command, or no
//      valid firmware: stay and take an update.
// The firmware is started through a reset (BL_REQUEST_RUN_APP), so it starts
// from the reset state just as without a bootloader.

#include <cstdint>
#include <cstring>

#include "stm32g4xx.h"

#include "can_protocol.h"
#include "firmware_layout.h"
#include "bootloader_config.h"

namespace {

constexpr uint32_t HEARTBEAT_MS = 100; // as CAN_STATUS_INTERVAL_MS
constexpr uint32_t BLOCK_COUNT_MAX = APP_MAX_SIZE / BL_BLOCK_SIZE;
static_assert(APP_MAX_SIZE % BL_BLOCK_SIZE == 0 && BL_BLOCK_SIZE == FLASH_PAGE_BYTES, "a block is one flash page");
static_assert(BLOCK_COUNT_MAX <= 64, "block bitmap is 64 bits");

// ---- Time: SysTick counts 1 ms periods, polled ------------------------------

uint32_t ms = 0;

void tick() {
    if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) ms++;
}

[[maybe_unused]] void waitMs(uint32_t n) {
    const uint32_t start = ms;
    while (ms - start < n) tick();
}

// ---- GPIO ----------------------------------------------------------------------

void pinMode(GPIO_TypeDef *g, uint32_t pin, uint32_t mode) { // 0 in, 1 out, 2 AF
    g->MODER = (g->MODER & ~(3u << (pin * 2))) | (mode << (pin * 2));
}

void pinWrite(GPIO_TypeDef *g, uint32_t pin, bool high) {
    g->BSRR = high ? (1u << pin) : (1u << (pin + 16));
}

void pinOutput(GPIO_TypeDef *g, uint32_t pin, bool high) {
    pinWrite(g, pin, high);
    pinMode(g, pin, 1);
}

void pinAF9(GPIO_TypeDef *g, uint32_t pin) {
    g->AFR[pin >> 3] = (g->AFR[pin >> 3] & ~(15u << ((pin & 7) * 4))) | (9u << ((pin & 7) * 4));
    pinMode(g, pin, 2);
}

// ---- Clock: 80 MHz from the PLL ----------------------------------------------------

void clockInit() {
    RCC->CR |= RCC_CR_HSEON;
    uint32_t n = 0;
    while (!(RCC->CR & RCC_CR_HSERDY) && ++n < 400000) { }
    const bool hse = RCC->CR & RCC_CR_HSERDY;
    if (!hse) RCC->CR &= ~RCC_CR_HSEON;
    // 16 MHz / 4 * 40 = 160 MHz VCO, / 2 = 80 MHz (PLLR).
    RCC->PLLCFGR = (hse ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI)
                 | (3u << RCC_PLLCFGR_PLLM_Pos) | (40u << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) { }
    // Range 1 normal mode (the reset state): 2 wait states up to 90 MHz.
    FLASH->ACR = (2u << FLASH_ACR_LATENCY_Pos) | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != (2u << FLASH_ACR_LATENCY_Pos)) { }
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }

    SysTick->LOAD = 80000 - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

// ---- CRC-32 (IEEE, as zlib) with the CRC unit ---------------------------------------

void crcStart() {
    CRC->INIT = 0xFFFFFFFFu;
    CRC->POL = 0x04C11DB7u;
    CRC->CR = CRC_CR_REV_IN_0 | CRC_CR_REV_OUT | CRC_CR_RESET; // bytes bit-reversed in, result reversed
}

void crcAdd(const uint8_t *p, uint32_t n) {
    volatile uint8_t *dr = reinterpret_cast<volatile uint8_t *>(&CRC->DR);
    while (n--) *dr = *p++;
}

uint32_t crcEnd() { return ~CRC->DR; }

uint32_t crc32(const uint8_t *p, uint32_t n) {
    crcStart();
    crcAdd(p, n);
    return crcEnd();
}

uint32_t word(const uint8_t *p) {
    uint32_t w;
    memcpy(&w, p, 4);
    return w;
}

// ---- Flash ----------------------------------------------------------------------------

constexpr uint32_t FLASH_ERRORS = FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR
                                | FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR
                                | FLASH_SR_RDERR | FLASH_SR_OPTVERR;

bool flashWait() {
    while (FLASH->SR & FLASH_SR_BSY) { }
    const uint32_t err = FLASH->SR & FLASH_ERRORS;
    FLASH->SR = err | FLASH_SR_EOP;
    return err == 0;
}

void flashUnlock() {
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xCDEF89ABu;
    }
    FLASH->SR = FLASH_ERRORS | FLASH_SR_EOP;
}

void flashDone() {
    FLASH->CR = FLASH_CR_LOCK;
    // Drop what the caches hold of the old contents.
    FLASH->ACR &= ~(FLASH_ACR_DCEN | FLASH_ACR_ICEN);
    FLASH->ACR |= FLASH_ACR_DCRST | FLASH_ACR_ICRST;
    FLASH->ACR &= ~(FLASH_ACR_DCRST | FLASH_ACR_ICRST);
    FLASH->ACR |= FLASH_ACR_DCEN | FLASH_ACR_ICEN;
}

// Erases the page at addr and writes n bytes (n = 0: erase only). Only ever
// inside the firmware area: never the bootloader or the settings page.
// src must have 0xFF padding up to the next 8 bytes.
bool flashPage(uint32_t addr, const uint8_t *src, uint32_t n) {
    if (addr < APP_BASE || addr >= SETTINGS_PAGE_ADDR || (addr & (FLASH_PAGE_BYTES - 1)) || n > FLASH_PAGE_BYTES)
        return false;
    flashUnlock();
    FLASH->CR = FLASH_CR_PER | (((addr - FLASH_START_ADDR) / FLASH_PAGE_BYTES) << FLASH_CR_PNB_Pos);
    FLASH->CR |= FLASH_CR_STRT;
    bool ok = flashWait();
    FLASH->CR = 0;
    if (ok && n) {
        FLASH->CR = FLASH_CR_PG;
        for (uint32_t i = 0; ok && i < n; i += 8) {
            volatile uint32_t *dst = reinterpret_cast<volatile uint32_t *>(addr + i);
            dst[0] = word(src + i);
            dst[1] = word(src + i + 4);
            ok = flashWait();
        }
    }
    flashDone();
    return ok && memcmp(reinterpret_cast<const void *>(addr), src, n) == 0;
}

// ---- The firmware ----------------------------------------------------------------------

const uint8_t *const app = reinterpret_cast<const uint8_t *>(APP_BASE);

bool vectorsOk(const uint8_t *image) {
    const uint32_t sp = word(image), pc = word(image + 4);
    return sp > RAM_START_ADDR && sp <= RAM_END_ADDR && (sp & 3) == 0
        && pc > APP_BASE && pc < APP_BASE + APP_MAX_SIZE && (pc & 1);
}

// Block 0 of an image: vector table, and a header for this board.
bool headerOk(const uint8_t *image) {
    const uint32_t size = word(image + APP_HEADER_SIZE_OFS);
    return vectorsOk(image) && word(image + APP_HEADER_MAGIC_OFS) == APP_HEADER_MAGIC
        && size >= 256 && size <= APP_MAX_SIZE && (word(image + APP_HEADER_INFO_OFS) & 0xFF) == BOARD_ID;
}

// CRC of the image whose block 0 is at block0 (RAM during an update), the
// rest in flash; the header's CRC word counts as 0.
uint32_t imageCrc(const uint8_t *block0, uint32_t size) {
    static const uint8_t zero[4] = {};
    const uint32_t n0 = size < BL_BLOCK_SIZE ? size : BL_BLOCK_SIZE;
    crcStart();
    crcAdd(block0, APP_HEADER_CRC_OFS);
    crcAdd(zero, 4);
    crcAdd(block0 + APP_HEADER_CRC_OFS + 4, n0 - APP_HEADER_CRC_OFS - 4);
    if (size > BL_BLOCK_SIZE) crcAdd(app + BL_BLOCK_SIZE, size - BL_BLOCK_SIZE);
    return crcEnd();
}

bool appValid() {
    if (!vectorsOk(app)) return false;
    // No header: flashed from the .elf (debugger). Start it, unchecked.
    if (word(app + APP_HEADER_MAGIC_OFS) != APP_HEADER_MAGIC) return true;
    return headerOk(app) && imageCrc(app, word(app + APP_HEADER_SIZE_OFS)) == word(app + APP_HEADER_CRC_OFS);
}

[[noreturn]] void jump(uint32_t vectors) {
    const uint32_t sp = reinterpret_cast<const uint32_t *>(vectors)[0];
    const uint32_t pc = reinterpret_cast<const uint32_t *>(vectors)[1];
    __asm volatile("msr msp, %0\n bx %1" : : "r"(sp), "r"(pc));
    __builtin_unreachable();
}

// ---- CAN (FDCAN1 on PB8 RX / PB9 TX, polled) --------------------------------------------

// Fixed message RAM layout of the G4 (RM0440): standard filters at 0x000,
// RX FIFO 0 at 0x0B0, RX FIFO 1 at 0x188, TX buffers at 0x278; elements of
// 18 words.
volatile uint32_t *const canRam = reinterpret_cast<volatile uint32_t *>(SRAMCAN_BASE);
constexpr uint32_t RX0_WORD = 0x0B0 / 4, RX1_WORD = 0x188 / 4, TX_WORD = 0x278 / 4, ELEMENT_WORDS = 18;

uint8_t nodeId = 0;
uint32_t txFlags = 0; // FDF / BRS of the host's last frame: replies go out in its format

uint32_t commandId()   { return COMMAND_ID_BASE + nodeId; }
uint32_t telemetryId() { return TELEMETRY_ID_BASE + nodeId; }
uint32_t dataId()      { return BL_DATA_ID_BASE + nodeId; }

// The node ID from the settings page, if it holds a valid record (0 = none).
uint8_t readNodeId() {
    const uint8_t *s = reinterpret_cast<const uint8_t *>(SETTINGS_PAGE_ADDR);
    uint16_t size;
    memcpy(&size, s + 6, 2);
    if (word(s) != SETTINGS_RECORD_MAGIC || size < 16 || size > 256 || crc32(s, size - 4u) != word(s + size - 4))
        return 0;
    const uint8_t id = s[SETTINGS_NODE_ID_OFS];
    return id <= NODE_ID_MAX ? id : 0;
}

void canInit() {
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL) | RCC_CCIPR_FDCANSEL_1; // kernel clock = PCLK1, 80 MHz
    RCC->APB1ENR1 |= RCC_APB1ENR1_FDCANEN;
    pinAF9(GPIOB, 8);
    pinAF9(GPIOB, 9);

    FDCAN1->CCCR = FDCAN_CCCR_INIT;
    while (!(FDCAN1->CCCR & FDCAN_CCCR_INIT)) { }
    FDCAN1->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE;
    FDCAN1->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE | FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE | FDCAN_CCCR_PXHD;
    // 1 Mbit/s: 80 tq, sample point (1 + 69) / 80 = 87.5 %, SJW 10.
    FDCAN1->NBTP = (9u << FDCAN_NBTP_NSJW_Pos) | (68u << FDCAN_NBTP_NTSEG1_Pos) | (9u << FDCAN_NBTP_NTSEG2_Pos);
    // 5 Mbit/s data: 16 tq, sample point (1 + 11) / 16 = 75 %, SJW 4, and
    // transmitter delay compensation at half a bit (as ACANFD_STM32).
    FDCAN1->DBTP = (10u << FDCAN_DBTP_DTSEG1_Pos) | (3u << FDCAN_DBTP_DTSEG2_Pos) | (3u << FDCAN_DBTP_DSJW_Pos)
                 | FDCAN_DBTP_TDC;
    FDCAN1->TDCR = 8u << FDCAN_TDCR_TDCO_Pos;

    for (uint32_t i = 0; i < 0x350 / 4; i++) canRam[i] = 0;
    // Dual-ID filters: commands -> FIFO 0, image data -> FIFO 1; nothing else.
    canRam[0] = (1u << 30) | (1u << 27) | (commandId() << 16) | commandId();
    canRam[1] = (1u << 30) | (2u << 27) | (dataId() << 16) | dataId();
    FDCAN1->RXGFC = (2u << FDCAN_RXGFC_LSS_Pos) | (2u << FDCAN_RXGFC_ANFS_Pos) | (2u << FDCAN_RXGFC_ANFE_Pos)
                  | FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;

    FDCAN1->CCCR = FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE | FDCAN_CCCR_PXHD;
    while (FDCAN1->CCCR & FDCAN_CCCR_INIT) { }
}

void send(const uint8_t *data, uint32_t len) { // len <= 8
    const uint32_t start = ms;
    while (FDCAN1->TXFQS & FDCAN_TXFQS_TFQF) {
        tick();
        if (ms - start > 5) return; // bus down: drop it
    }
    const uint32_t idx = (FDCAN1->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    volatile uint32_t *e = canRam + TX_WORD + idx * ELEMENT_WORDS;
    uint8_t buf[8] = {};
    memcpy(buf, data, len);
    e[0] = telemetryId() << 18;
    e[1] = (len << 16) | txFlags;
    e[2] = word(buf);
    e[3] = word(buf + 4);
    FDCAN1->TXBAR = 1u << idx;
}

struct Frame {
    uint32_t id;
    uint32_t len;
    uint8_t data[64];
};

bool receive(bool fifo1, Frame &f) {
    volatile uint32_t &status = fifo1 ? FDCAN1->RXF1S : FDCAN1->RXF0S;
    const uint32_t s = status;
    if ((s & 0xF) == 0) return false;
    const uint32_t gi = (s >> 8) & 3;
    const volatile uint32_t *e = canRam + (fifo1 ? RX1_WORD : RX0_WORD) + gi * ELEMENT_WORDS;
    const uint32_t w0 = e[0], w1 = e[1];
    static const uint8_t fdLen[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
    const uint32_t dlc = (w1 >> 16) & 15;
    const bool fd = w1 & (1u << 21);
    f.id = (w0 & (1u << 30)) ? 0xFFFFFFFFu : (w0 >> 18) & 0x7FF; // extended: not ours
    f.len = fd ? fdLen[dlc] : (dlc > 8 ? 8 : dlc);
    for (uint32_t i = 0; i < (f.len + 3) / 4; i++) {
        const uint32_t w = e[2 + i];
        memcpy(f.data + i * 4, &w, 4);
    }
    txFlags = w1 & (3u << 20); // FDF and BRS
    (fifo1 ? FDCAN1->RXF1A : FDCAN1->RXF0A) = gi;
    return true;
}

// Starts the firmware (or the request given) through a reset. PB8 is CAN RX
// and BOOT0: switch the transceiver off so it stops driving the pin high,
// as softwareReset() in dfu.cpp does.
[[noreturn]] void resetWith(uint32_t request) {
    const uint32_t start = ms;
    while (FDCAN1->TXBRP && ms - start < 10) tick(); // let the reply go out
    pinWrite(BL_CAN_EN_PORT, BL_CAN_EN_PIN, false);
    pinMode(GPIOB, 8, 0);
    const uint32_t t = ms;
    while ((GPIOB->IDR & (1u << 8)) && ms - t < 100) tick();
    TAMP->BKP1R = request;
    NVIC_SystemReset();
    for (;;) { }
}

// ---- DRV8316 buck (BLDC-Driver v0.2) ---------------------------------------------------

#if BL_DRV8316_BUCK_5V
void spiDelay() {
    for (volatile int i = 0; i < 20; i++) { }
}

// One 16-bit SPI mode 1 transfer, MSB first: [R/W][addr:6][parity][data:8].
uint16_t drvTransfer(bool read, uint8_t addr, uint8_t data) {
    uint16_t out = (read ? 0x8000u : 0) | (uint16_t)(addr << 9) | data;
    if (__builtin_parity(out)) out |= 0x100; // even parity over the frame
    uint16_t in = 0;
    pinWrite(BL_SPI_PORT, BL_DRV_CS, false);
    spiDelay();
    for (int i = 15; i >= 0; i--) {
        pinWrite(BL_SPI_PORT, BL_SPI_SCK, true);
        pinWrite(BL_SPI_PORT, BL_SPI_MOSI, (out >> i) & 1);
        spiDelay();
        pinWrite(BL_SPI_PORT, BL_SPI_SCK, false);
        in = (uint16_t)(in << 1) | ((BL_SPI_PORT->IDR >> BL_SPI_MISO) & 1);
        spiDelay();
    }
    pinWrite(BL_SPI_PORT, BL_DRV_CS, true);
    spiDelay();
    return in;
}

// Control register 6 (0x08): BUCK_DIS bit 0, BUCK_SEL bits 1-2 (01 = 5 V).
void buckTo5V() {
    pinOutput(BL_ENC_CS_PORT, BL_ENC_CS_PIN, true);
    pinOutput(BL_SPI_PORT, BL_DRV_CS, true);
    pinOutput(BL_SPI_PORT, BL_SPI_SCK, false);
    pinOutput(BL_SPI_PORT, BL_SPI_MOSI, false);
    pinMode(BL_SPI_PORT, BL_SPI_MISO, 0);
    waitMs(1);
    const uint8_t ctrl6 = (uint8_t)drvTransfer(true, 0x08, 0);
    const uint8_t want = (uint8_t)((ctrl6 & ~0x07u) | (1u << 1));
    if (ctrl6 != want) {
        drvTransfer(false, 0x08, want);
        waitMs(10); // DRV8316_BUCK_SETTLE_MS
    }
}
#endif

// ---- Update protocol ---------------------------------------------------------------------------

alignas(8) uint8_t rxBuf[BL_BLOCK_SIZE + 64];
alignas(8) uint8_t block0[BL_BLOCK_SIZE + 8];
uint32_t rxLen = 0;
int32_t rxBlock = -1;
uint32_t imageSize = 0;
uint64_t blocksDone = 0;
uint8_t state = BL_STATE_IDLE;
bool validApp = false;
bool stay = false; // false while in the window after a reset

uint32_t blockCount() { return (imageSize + BL_BLOCK_SIZE - 1) / BL_BLOCK_SIZE; }
uint32_t blockBytes(uint32_t b) {
    const uint32_t left = imageSize - b * BL_BLOCK_SIZE;
    return left < BL_BLOCK_SIZE ? left : BL_BLOCK_SIZE;
}

void reply(uint8_t cmd, uint8_t status) {
    const uint8_t f[2] = { cmd, status };
    send(f, 2);
}

void replyBlock(uint8_t cmd, uint8_t block, uint8_t status) {
    const uint8_t f[3] = { cmd, block, status };
    send(f, 3);
}

void heartbeat() {
    const uint8_t f[5] = { CMD_DRIVER_STATUS, DRIVER_STATE_BOOTLOADER, 0, 0, 0 };
    send(f, 5);
}

uint8_t endBlock(const Frame &f) {
    const uint32_t b = f.data[1];
    if (state != BL_STATE_RECEIVING || (int32_t)b != rxBlock || f.len < 8) return BL_ERR_STATE;
    rxBlock = -1;
    const uint32_t n = blockBytes(b);
    if (rxLen != n || ((uint32_t)f.data[6] << 8 | f.data[7]) != n) return BL_ERR_LENGTH;
    const uint32_t crc = (uint32_t)f.data[2] << 24 | (uint32_t)f.data[3] << 16 | (uint32_t)f.data[4] << 8 | f.data[5];
    if (crc32(rxBuf, n) != crc) return BL_ERR_CRC;
    memset(rxBuf + n, 0xFF, 8);
    const uint32_t padded = (n + 7) & ~7u;
    if (b == 0) {
        // Kept in RAM and written last, by BL_FINISH.
        if (!headerOk(rxBuf) || word(rxBuf + APP_HEADER_SIZE_OFS) != imageSize) return BL_ERR_IMAGE;
        memcpy(block0, rxBuf, padded);
    } else if (!flashPage(APP_BASE + b * BL_BLOCK_SIZE, rxBuf, padded)) {
        return BL_ERR_FLASH;
    }
    blocksDone |= 1ull << b;
    return BL_OK;
}

uint8_t finish() {
    if (state != BL_STATE_RECEIVING) return BL_ERR_STATE;
    const uint64_t all = blockCount() == 64 ? ~0ull : (1ull << blockCount()) - 1;
    if (blocksDone != all || imageCrc(block0, imageSize) != word(block0 + APP_HEADER_CRC_OFS))
        return BL_ERR_INCOMPLETE;
    if (!flashPage(APP_BASE, block0, (blockBytes(0) + 7) & ~7u)) return BL_ERR_FLASH;
    validApp = appValid();
    if (!validApp) return BL_ERR_INCOMPLETE;
    state = BL_STATE_DONE;
    return BL_OK;
}

// Returns true for a bootloader command (keeps the bootloader running).
bool handleCommand(const Frame &f) {
    if (f.len < 1) return false;
    const uint8_t cmd = f.data[0];
    switch (cmd) {
        case BL_STATUS: {
            const uint32_t info = validApp ? word(app + APP_HEADER_INFO_OFS) : 0;
            const uint8_t r[8] = { BL_STATUS, (uint8_t)word(reinterpret_cast<const uint8_t *>(FLASH_START_ADDR) + 0x20),
                                   state, BOARD_ID, validApp,
                                   (uint8_t)(info >> 8), (uint8_t)(info >> 16), (uint8_t)(info >> 24) };
            send(r, 8);
            return true;
        }
        case BL_BEGIN: {
            const uint32_t size = f.len < 4 ? 0 : (uint32_t)f.data[1] << 16 | (uint32_t)f.data[2] << 8 | f.data[3];
            if (size < 256 || size > APP_MAX_SIZE) { reply(cmd, BL_ERR_SIZE); return true; }
            // The firmware is no longer valid from here: erase its first page.
            validApp = false;
            state = BL_STATE_IDLE;
            if (!flashPage(APP_BASE, nullptr, 0)) { reply(cmd, BL_ERR_FLASH); return true; }
            imageSize = size;
            blocksDone = 0;
            rxBlock = -1;
            state = BL_STATE_RECEIVING;
            reply(cmd, BL_OK);
            return true;
        }
        case BL_BLOCK: {
            const uint8_t b = f.len < 2 ? 0xFF : f.data[1];
            if (state != BL_STATE_RECEIVING || b >= blockCount()) { replyBlock(cmd, b, BL_ERR_STATE); return true; }
            rxBlock = b;
            rxLen = 0;
            replyBlock(cmd, b, BL_OK);
            return true;
        }
        case BL_BLOCK_END:
            replyBlock(cmd, f.len < 2 ? 0 : f.data[1], endBlock(f));
            return true;
        case BL_FINISH:
            reply(cmd, finish());
            return true;
        case BL_START_APP:
        case CMD_REBOOT:
            if (!validApp) { reply(cmd, cmd == CMD_REBOOT ? (uint8_t)CONFIG_OK : (uint8_t)BL_ERR_NO_APP); return true; }
            reply(cmd, BL_OK);
            resetWith(BL_REQUEST_RUN_APP);
        case CMD_FW_UPDATE: // already here
            reply(cmd, CONFIG_OK);
            return true;
        default: {
            // A firmware command. In the window the firmware is about to
            // start: say nothing, the host will get its answer from it.
            if (stay) {
                const uint8_t r[3] = { CMD_NACK, cmd, CONFIG_ERR_UNKNOWN };
                send(r, 3);
            }
            return false;
        }
    }
}

void handleData(const Frame &f) {
    if (rxBlock < 0) return;
    if (rxLen + f.len > BL_BLOCK_SIZE) {
        rxLen = BL_BLOCK_SIZE + 1; // too much: BL_BLOCK_END reports BL_ERR_LENGTH
        return;
    }
    memcpy(rxBuf + rxLen, f.data, f.len);
    rxLen += f.len;
}

} // namespace

extern "C" int bootloaderMain() {
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_RTCAPBEN;
    PWR->CR1 |= PWR_CR1_DBP;
    const uint32_t request = TAMP->BKP1R;
    TAMP->BKP1R = 0;

    if (TAMP->BKP0R == DFU_REQUEST_MAGIC) {
        TAMP->BKP0R = 0;
        RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
        SYSCFG->MEMRMP = SYSCFG_MEMRMP_MEM_MODE_0; // system memory at 0
        jump(0x1FFF0000u);
    }
    if (request == BL_REQUEST_RUN_APP && vectorsOk(app)) {
        SCB->VTOR = APP_BASE;
        jump(APP_BASE);
    }

    clockInit();
    RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN;
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;

    validApp = appValid();
    stay = request == BL_REQUEST_STAY || !validApp;

    pinOutput(BL_LED_PORT, BL_LED_PIN, true);
#if BL_DRV8316_BUCK_5V
    buckTo5V();
#endif
    pinOutput(BL_CAN_EN_PORT, BL_CAN_EN_PIN, true);
    // Let the transceiver (and on the v0.2 its supply, the buck just set to
    // 5 V) settle before the first frame: sent at once, it failed ~18 times
    // (error frames on the bus, the bootloader error passive) at every reset.
    waitMs(5);
    nodeId = readNodeId();
    canInit();
    heartbeat();

    const uint32_t start = ms;
    uint32_t lastBeat = ms;
    Frame f;
    for (;;) {
        tick();
        while (receive(false, f)) {
            if (f.id == commandId() && handleCommand(f)) stay = true;
        }
        while (receive(true, f)) {
            if (f.id == dataId()) handleData(f);
        }
        if (!stay) {
            if (ms - start >= BL_WINDOW_MS) resetWith(BL_REQUEST_RUN_APP);
            continue;
        }
        if (ms - lastBeat >= HEARTBEAT_MS) {
            lastBeat = ms;
            heartbeat();
        }
        if (FDCAN1->CCCR & FDCAN_CCCR_INIT) FDCAN1->CCCR &= ~FDCAN_CCCR_INIT; // bus-off recovery
        // LED: slow blink waiting, fast while an update runs.
        pinWrite(BL_LED_PORT, BL_LED_PIN, (ms >> (state == BL_STATE_RECEIVING ? 6 : 8)) & 1);
    }
}
