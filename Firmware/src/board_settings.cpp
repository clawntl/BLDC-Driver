#include "board_settings.h"

#include <Arduino.h>
#include <stm32g4xx_ll_utils.h> // LL_GetFlashSize()
#include <EEPROM.h> // brings in the buffered eeprom_* API from stm32_eeprom.h
#include <cmath>
#include <cstring>

#include "can_protocol.h"
#include "cogging.h"
#include "battery.h"
#include "hw/current_sense.h"
#include "firmware_layout.h"

namespace {

// Layout written to flash. Bump SETTINGS_VERSION whenever BoardSettings
// changes shape: an old page then fails validation and the board reports
// itself unconfigured, instead of misreading stale bytes.
constexpr uint32_t SETTINGS_MAGIC   = SETTINGS_RECORD_MAGIC; // "SBRD"
constexpr uint16_t SETTINGS_VERSION = 5;

struct StoredSettings {
    uint32_t      magic;
    uint16_t      version;
    uint16_t      size;      // sizeof(StoredSettings), extra layout check
    BoardSettings settings;
    uint32_t      crc;       // CRC-32 of every byte before this field
};

// Older layouts, still read so that updating the firmware keeps a board's
// settings. Each layout's settings are the start of the next one's, at the
// same offsets (new fields were only ever added at the end, or in padding),
// so a page from an older firmware is read by copying its settings bytes
// over the defaults. The stored size is the whole record, CRC included.
struct OldLayout { uint16_t version, storedSize, settingsBytes; };
constexpr OldLayout OLD_LAYOUTS[] = {
    { 4, 36, 23 }, // firmware 1.8-1.10: up to the battery type
    { 3, 36, 21 }, // 1.7: up to anti-cogging on/off
    { 2, 32, 20 }, // 1.4-1.6: up to the current loop
    { 1, 20,  8 }, // 1.0-1.3: node ID, invert, alignment
};
static_assert(offsetof(BoardSettings, zeroElectricAngle) == 4 && offsetof(BoardSettings, currentTf) == 16
              && offsetof(BoardSettings, cogComp) == 20 && offsetof(BoardSettings, batteryType) == 22
              && offsetof(BoardSettings, polePairs) == 23,
              "BoardSettings must keep the fields of the old layouts at their offsets");

BoardSettings active;
BoardSettings pending;

// Plain bitwise CRC-32 (IEEE 802.3, reflected). Tiny and only run at boot/save.
uint32_t crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

template <typename T>
void readStored(T &out) {
    eeprom_buffer_fill(); // copy the whole flash page into the RAM buffer
    uint8_t *dst = reinterpret_cast<uint8_t *>(&out);
    for (size_t i = 0; i < sizeof(out); i++) {
        dst[i] = eeprom_buffered_read_byte(i);
    }
}

bool settingsAreSane(const BoardSettings &s) {
    if (s.nodeId != 0 && !validNodeId(s.nodeId)) return false;
    if (s.calibrationValid) {
        if (s.sensorDirection != 1 && s.sensorDirection != -1) return false;
        if (!std::isfinite(s.zeroElectricAngle)) return false;
        if (s.zeroElectricAngle < 0.0f || s.zeroElectricAngle > 6.2832f) return false;
    }
    if (s.cogComp > 2) return false;
    if (!Battery::validCells(s.batteryCells) || !Battery::validType(s.batteryType)) return false;
    if (!validPolePairs(s.polePairs) || !validResistance(s.phaseResistance) || !validInductance(s.phaseInductance)
        || !validKv(s.kv) || !validCurrentLimit(s.currentLimit)) return false;
    return validCurrentP(s.currentP) && validCurrentI(s.currentI) && validCurrentTf(s.currentTf);
}

// Header and CRC of a record of `size` bytes at the start of `raw`.
bool recordIsValid(const uint8_t *raw, uint16_t version, uint16_t size) {
    uint32_t magic, crc;
    uint16_t v, sz;
    memcpy(&magic, raw, 4);
    memcpy(&v, raw + 4, 2);
    memcpy(&sz, raw + 6, 2);
    memcpy(&crc, raw + size - 4, 4);
    return magic == SETTINGS_MAGIC && v == version && sz == size && crc32(raw, size - 4) == crc;
}

} // namespace

static_assert(sizeof(StoredSettings) <= COG_TABLE_OFFSET, "settings would overlap the anti-cogging table");
// The CAN bootloader reads the node ID from the page (firmware_layout.h).
static_assert(offsetof(StoredSettings, settings) + offsetof(BoardSettings, nodeId) == SETTINGS_NODE_ID_OFS
              && offsetof(StoredSettings, size) == 6, "the bootloader reads the node ID and record size here");

const BoardSettings &activeSettings() { return active; }
BoardSettings &pendingSettings() { return pending; }

bool loadBoardSettings() {
    uint8_t raw[sizeof(StoredSettings)];
    readStored(raw);
    BoardSettings s{};
    bool found = false;
    if (recordIsValid(raw, SETTINGS_VERSION, sizeof(StoredSettings))) {
        memcpy(static_cast<void *>(&s), raw + offsetof(StoredSettings, settings), sizeof(s));
        found = true;
    } else {
        // Saved by older firmware? Keep it, with the newer fields at their
        // defaults. (Rewritten in the new layout at the next save.)
        for (const OldLayout &o : OLD_LAYOUTS) {
            if (!recordIsValid(raw, o.version, o.storedSize)) continue;
            memcpy(static_cast<void *>(&s), raw + offsetof(StoredSettings, settings), o.settingsBytes);
            // Up to 1.10 the type was LiPo unless changed, also with no cells
            // set: that is "not set" now.
            if (s.batteryCells == 0) s.batteryType = BATTERY_NOT_SET;
            found = true;
            break;
        }
    }
    const bool ok = found && settingsAreSane(s);
    if (!ok) s = BoardSettings{};
    active  = s;
    pending = s;
    return ok;
}

// End of the firmware image in flash (initialised data is stored after .text).
// The firmware starts after the CAN bootloader (APP_BASE).
extern "C" uint32_t _sidata, _sdata, _edata;

uint32_t firmwareImageBytes() {
    const uint32_t imageEnd = reinterpret_cast<uint32_t>(&_sidata)
                            + (reinterpret_cast<uint32_t>(&_edata) - reinterpret_cast<uint32_t>(&_sdata));
    return imageEnd - APP_BASE;
}

bool firmwareOverlapsSettings() {
    return APP_BASE + firmwareImageBytes() > settingsFlashAddress();
}

bool settingsUnsaved() {
    return active.nodeId != pending.nodeId
        || active.invertDirection != pending.invertDirection
        || active.calibrationValid != pending.calibrationValid
        || active.sensorDirection != pending.sensorDirection
        || active.zeroElectricAngle != pending.zeroElectricAngle
        || active.currentP != pending.currentP
        || active.currentI != pending.currentI
        || active.currentTf != pending.currentTf
        || active.cogComp != pending.cogComp
        || active.batteryCells != pending.batteryCells
        || active.batteryType != pending.batteryType
        || active.polePairs != pending.polePairs
        || active.phaseResistance != pending.phaseResistance
        || active.phaseInductance != pending.phaseInductance
        || active.kv != pending.kv
        || active.currentLimit != pending.currentLimit
        || Cogging::tableUnsaved();
}

bool saveBoardSettings() {
    // Never erase a page that holds our own code.
    if (firmwareOverlapsSettings()) return false;

    StoredSettings st;
    memset(static_cast<void *>(&st), 0, sizeof(st)); // deterministic padding bytes -> deterministic CRC
    st.magic    = SETTINGS_MAGIC;
    st.version  = SETTINGS_VERSION;
    st.size     = sizeof(StoredSettings);
    st.settings = pending;
    st.crc      = crc32(reinterpret_cast<const uint8_t *>(&st), offsetof(StoredSettings, crc));

    // Buffered API: one page erase + program for the whole struct. (The
    // per-byte EEPROM.write()/put() API erases and rewrites the page for
    // EVERY byte, which is slow and burns flash endurance.)
    eeprom_buffer_fill();
    const uint8_t *src = reinterpret_cast<const uint8_t *>(&st);
    for (size_t i = 0; i < sizeof(st); i++) {
        eeprom_buffered_write_byte(i, src[i]);
    }
    // The anti-cogging table goes in the same page, after the settings.
    Cogging::writeToEepromBuffer();
    eeprom_buffer_flush();

    // Verify by reading the flash back (readStored() refills the buffer).
    StoredSettings check;
    readStored(check);
    const bool tableOk = Cogging::verifyEepromBuffer();
    return memcmp(&check, &st, sizeof(st)) == 0 && tableOk;
}

bool boardConfigured() {
    return validNodeId(active.nodeId);
}

bool validNodeId(int id) {
    return id >= NODE_ID_MIN && id <= NODE_ID_MAX;
}

bool validCurrentP(float v)  { return std::isfinite(v) && v >= 0.0f && v <= CURRENT_LOOP_P_MAX; }
bool validCurrentI(float v)  { return std::isfinite(v) && v >= 0.0f && v <= CURRENT_LOOP_I_MAX; }
bool validCurrentTf(float v) { return std::isfinite(v) && v >= 0.0f && v <= CURRENT_LOOP_TF_MAX; }
bool setPolePairs(BoardSettings &s, uint8_t polePairs) {
    if (s.polePairs == polePairs) return false;
    s.polePairs = polePairs;
    s.calibrationValid = false;
    s.sensorDirection = 0;
    s.zeroElectricAngle = 0;
    if (Cogging::tableValid()) Cogging::clear();
    return true;
}

bool autoCurrentLoop(const BoardSettings &s, float &P, float &I) {
    if (!(s.phaseInductance > 0)) return false;
    const float p = s.phaseInductance / CURRENT_LOOP_AUTO_TAU, i = s.phaseResistance / CURRENT_LOOP_AUTO_TAU;
    if (!validCurrentP(p) || !validCurrentI(i)) return false;
    P = p;
    I = i;
    return true;
}

bool validPolePairs(int v)    { return v >= 1 && v <= MOTOR_POLE_PAIRS_MAX; }
bool validResistance(float v) { return std::isfinite(v) && v >= 0.01f && v <= 100.0f; }
bool validInductance(float v) { return std::isfinite(v) && v >= 0.0f && v <= 0.1f; }
bool validKv(float v)         { return std::isfinite(v) && v >= 0.0f && v <= 10000.0f; }
float currentLimitMax()       { return min(MOTOR_CURRENT_LIMIT_MAX, 0.9f * currentSenseRangeA()); }
bool validCurrentLimit(float v) { return std::isfinite(v) && v >= 0.05f && v <= currentLimitMax(); }

uint32_t commandCanId()      { return COMMAND_ID_BASE + active.nodeId; }
uint32_t telemetryCanId()    { return TELEMETRY_ID_BASE + active.nodeId; }
uint32_t currentFrameCanId() { return CURRENT_FRAME_BASE + (active.nodeId - 1) / 2; }
uint8_t  currentFloatOffset() { return (active.nodeId % 2) ? 0 : 4; } // odd: bytes 0-3, even: 4-7

uint32_t settingsFlashAddress() {
    // Same calculation as stm32_eeprom.c's default FLASH_BASE_ADDRESS (last page).
    return FLASH_BASE + LL_GetFlashSize() * 1024 - FLASH_PAGE_SIZE;
}
