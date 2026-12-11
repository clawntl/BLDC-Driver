#pragma once

#include <Arduino.h>
#include <cstdint>

// Battery monitoring: the board settings say which battery feeds the board
// (type and cells in series, `set battery` / `set cells` over USB,
// PARAM_BATTERY_* over CAN); this compares the supply voltage with that
// battery's thresholds. It only REPORTS (heartbeat STATUS_FLAG_BATTERY_*, USB
// messages) and refuses CMD_START_FOC on a low battery: it never stops a
// running motor, so the host can bring a balancing robot to rest first.
// Thresholds and filtering: battery.cpp and BATTERY_* in motor_config.h.

namespace Battery {

// Per-cell voltages of one battery type (BatteryType in can_protocol.h).
struct Chemistry {
    const char *key;    // console name: "lipo"
    const char *name;   // shown: "LiPo"
    float absoluteMin;  // V per cell: below = damaged cells (CRITICAL)
    float cutoff;       // V per cell: normal safe cutoff (LOW)
    float storage;      // V per cell: storage charge (shown for reference)
    float full;         // V per cell: full charge
};

enum class State : uint8_t {
    NotSet,     // no battery type, or no cell count: no checks
    DcSupply,   // powered by a DC supply: no checks
    NoBattery,  // no reading, or far below an empty pack (USB power only)
    Ok,
    Low,        // below the safe cutoff
    Critical,   // below the absolute minimum
    Mismatch,   // above full charge: cell count or type wrong?
};

// The battery type's thresholds. Not a chemistry (DC, not set): LiPo's.
const Chemistry &chemistry(uint8_t type);
bool isChemistry(uint8_t type);
// "LiPo", ..., "DC supply", "not set".
const char *typeLabel(uint8_t type);
// Finds a type by its console name ("lipo", "lihv", "liion", "dc", "off");
// false if none.
bool typeFromKey(const char *key, uint8_t &type);

bool validCells(int cells); // 0 (not set) or BATTERY_CELLS_MIN..MAX
bool validType(int type);

// Samples the supply voltage (every BATTERY_SAMPLE_INTERVAL_MS) and updates
// the state (on every call, so a changed setting applies at once). Call once
// per loop(); prints a line on USB serial when the state changes.
void update();

State state();
const char *stateName(State s);
// Filtered pack voltage the state comes from (0 = no reading).
float volts();

// False while the battery is LOW or CRITICAL: FOC must not start.
bool startAllowed();

// STATUS_FLAG_BATTERY_* bits for the heartbeat.
uint8_t statusFlags();

// One line: "3S LiPo, 11.42 V (3.81 V/cell), OK" (no newline).
void printSummary(Print &out);
// The `battery` command: settings, every threshold as a pack voltage, state.
void printStatus(Print &out);

} // namespace Battery
