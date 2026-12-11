#include "battery.h"

#include <strings.h>

#include "board_settings.h"
#include "can_protocol.h"
#include "motor_config.h"
#include "hw/supply.h"

namespace Battery {
namespace {

// Indexed by BatteryType (can_protocol.h).
constexpr Chemistry kChemistries[BATTERY_CHEMISTRY_COUNT] = {
    // key      name      abs min  cutoff  storage  full
    { "lipo",  "LiPo",   3.0f,    3.3f,   3.8f,    4.2f  },
    { "lihv",  "LiHV",   3.0f,    3.3f,   3.85f,   4.35f },
    { "liion", "Li-Ion", 2.5f,    3.0f,   3.7f,    4.2f  },
};

// State for a per-cell voltage. `prev` adds the hysteresis: a state is only
// left once the voltage is BATTERY_HYSTERESIS_V_PER_CELL past its threshold.
constexpr State classify(float vCell, State prev, const Chemistry &c) {
    if (vCell < BATTERY_ABSENT_V_PER_CELL) return State::NoBattery;
    const float h = BATTERY_HYSTERESIS_V_PER_CELL;
    const float critical = c.absoluteMin + (prev == State::Critical ? h : 0.0f);
    const float low      = c.cutoff + ((prev == State::Low || prev == State::Critical) ? h : 0.0f);
    const float mismatch = c.full * (1.0f + BATTERY_MISMATCH_MARGIN) - (prev == State::Mismatch ? h : 0.0f);
    if (vCell < critical) return State::Critical;
    if (vCell < low)      return State::Low;
    if (vCell > mismatch) return State::Mismatch;
    return State::Ok;
}

// Checked by the compiler, so a change to the thresholds or the hysteresis
// that breaks them fails the build.
constexpr const Chemistry &kLipo  = kChemistries[BATTERY_LIPO];
constexpr const Chemistry &kLihv  = kChemistries[BATTERY_LIHV];
constexpr const Chemistry &kLiion = kChemistries[BATTERY_LIION];
static_assert(classify(3.80f, State::Ok, kLipo) == State::Ok, "storage voltage is OK");
static_assert(classify(4.20f, State::Ok, kLipo) == State::Ok, "full is OK");
static_assert(classify(3.29f, State::Ok, kLipo) == State::Low, "below the cutoff is LOW");
static_assert(classify(3.32f, State::Low, kLipo) == State::Low, "LOW kept within the hysteresis");
static_assert(classify(3.36f, State::Low, kLipo) == State::Ok, "LOW left past the hysteresis");
static_assert(classify(2.99f, State::Low, kLipo) == State::Critical, "below the minimum is CRITICAL");
static_assert(classify(3.04f, State::Critical, kLipo) == State::Critical, "CRITICAL kept within the hysteresis");
static_assert(classify(3.06f, State::Critical, kLipo) == State::Low, "CRITICAL left to LOW");
static_assert(classify(3.40f, State::Critical, kLipo) == State::Ok, "CRITICAL left to OK");
static_assert(classify(4.33f, State::Ok, kLipo) == State::Mismatch, "over full + 3 % is MISMATCH");
static_assert(classify(4.30f, State::Mismatch, kLipo) == State::Mismatch, "MISMATCH kept within the hysteresis");
static_assert(classify(4.25f, State::Mismatch, kLipo) == State::Ok, "MISMATCH left past the hysteresis");
static_assert(classify(4.35f, State::Ok, kLihv) == State::Ok, "a full LiHV pack is OK as LiHV...");
static_assert(classify(4.35f, State::Ok, kLipo) == State::Mismatch, "...and a MISMATCH as LiPo");
static_assert(classify(3.10f, State::Ok, kLiion) == State::Ok, "Li-Ion runs lower");
static_assert(classify(2.90f, State::Ok, kLiion) == State::Low, "Li-Ion cutoff");
static_assert(classify(2.40f, State::Ok, kLiion) == State::Critical, "Li-Ion minimum");
static_assert(classify(1.00f, State::Ok, kLipo) == State::NoBattery, "USB power only");

float filtered = 0;          // pack voltage, filtered over BATTERY_FILTER_S
bool haveReading = false;
uint32_t lastSampleMs = 0;
State current = State::NotSet;
uint8_t lastCells = 0xFF;    // settings the state was worked out with
uint8_t lastType = 0xFF;


void printPackVolts(Print &out, float v) {
    out.print(v, 2);
    out.print(" V");
}

} // namespace

const Chemistry &chemistry(uint8_t type) {
    return kChemistries[isChemistry(type) ? type : BATTERY_LIPO];
}

bool isChemistry(uint8_t type) { return type < BATTERY_CHEMISTRY_COUNT; }

const char *typeLabel(uint8_t type) {
    if (isChemistry(type)) return kChemistries[type].name;
    return type == BATTERY_DC ? "DC supply" : "not set";
}

bool typeFromKey(const char *key, uint8_t &type) {
    for (uint8_t t = 0; t < BATTERY_CHEMISTRY_COUNT; t++) {
        if (!strcasecmp(key, kChemistries[t].key) || !strcasecmp(key, kChemistries[t].name)) {
            type = t;
            return true;
        }
    }
    if (!strcasecmp(key, "dc")) { type = BATTERY_DC; return true; }
    if (!strcasecmp(key, "off") || !strcasecmp(key, "none")) { type = BATTERY_NOT_SET; return true; }
    return false;
}

bool validCells(int cells) {
    return cells == 0 || (cells >= BATTERY_CELLS_MIN && cells <= BATTERY_CELLS_MAX);
}

bool validType(int type) { return type >= 0 && type < BATTERY_TYPE_COUNT; }

void update() {
    const uint32_t now = millis();
    if (lastSampleMs == 0 || now - lastSampleMs >= BATTERY_SAMPLE_INTERVAL_MS) {
        const float dt = (now - lastSampleMs) / 1000.0f;
        lastSampleMs = now;
        const float v = supplyVoltageNow();
        if (!(v > 0.0f)) {
            haveReading = false;
            filtered = 0;
        } else if (!haveReading) {
            haveReading = true;
            filtered = v; // start from the first reading, not from 0
        } else {
            filtered += (v - filtered) * min(1.0f, dt / BATTERY_FILTER_S);
        }
    }

    // Worked out on every call (cheap), so a changed setting shows at once.
    // Settings apply at once (pending, like the current loop).
    const BoardSettings &s = pendingSettings();
    State next;
    if (s.batteryType == BATTERY_DC) {
        next = State::DcSupply;
    } else if (!isChemistry(s.batteryType) || s.batteryCells == 0 || !validCells(s.batteryCells)) {
        next = State::NotSet;
    } else if (!haveReading) {
        next = State::NoBattery;
    } else {
        // Changed settings start afresh, without the old state's hysteresis.
        const bool sameSettings = s.batteryCells == lastCells && s.batteryType == lastType;
        next = classify(filtered / s.batteryCells, sameSettings ? current : State::NotSet,
                        chemistry(s.batteryType));
    }
    lastCells = s.batteryCells;
    lastType  = s.batteryType;

    if (next != current) {
        current = next;
        Serial.print("Battery: ");
        printSummary(Serial);
        Serial.println();
    }
}

State state() { return current; }

const char *stateName(State s) {
    switch (s) {
        case State::NoBattery: return "no battery connected";
        case State::DcSupply:  return "DC supply (no battery checks)";
        case State::Ok:        return "OK";
        case State::Low:       return "LOW (below the safe cutoff; FOC won't start)";
        case State::Critical:  return "CRITICAL (below the absolute minimum: stop now)";
        case State::Mismatch:  return "MISMATCH (above full charge: check the cell count and type)";
        default:               return "not set";
    }
}

float volts() { return haveReading ? filtered : 0.0f; }

bool startAllowed() { return current != State::Low && current != State::Critical; }

uint8_t statusFlags() {
    switch (current) {
        case State::Low:      return STATUS_FLAG_BATTERY_LOW;
        case State::Critical: return STATUS_FLAG_BATTERY_LOW | STATUS_FLAG_BATTERY_CRITICAL;
        case State::Mismatch: return STATUS_FLAG_BATTERY_MISMATCH;
        default:              return 0;
    }
}

void printSummary(Print &out) {
    const BoardSettings &s = pendingSettings();
    const uint8_t cells = s.batteryCells;
    if (current == State::DcSupply || current == State::NotSet) {
        out.print(stateName(current));
        if (current == State::NotSet && isChemistry(s.batteryType)) out.print(" (no cell count)");
        if (current == State::NotSet && cells && !isChemistry(s.batteryType)) out.print(" (no battery type)");
        return;
    }
    out.print(cells);
    out.print("S ");
    out.print(typeLabel(s.batteryType));
    out.print(", ");
    if (haveReading && current != State::NoBattery) {
        printPackVolts(out, filtered);
        out.print(" (");
        out.print(filtered / cells, 2);
        out.print(" V/cell), ");
    }
    out.print(stateName(current));
}

void printStatus(Print &out) {
    out.print("Battery: ");
    printSummary(out);
    out.println();
    const uint8_t cells = pendingSettings().batteryCells;
    if (cells && isChemistry(pendingSettings().batteryType)) {
        const Chemistry &c = chemistry(pendingSettings().batteryType);
        out.print("         ");
        out.print(cells);
        out.print("S ");
        out.print(c.name);
        out.print(": critical below ");
        printPackVolts(out, c.absoluteMin * cells);
        out.print(", low below ");
        printPackVolts(out, c.cutoff * cells);
        out.print(", storage ");
        printPackVolts(out, c.storage * cells);
        out.print(", full ");
        printPackVolts(out, c.full * cells);
        out.println();
    }
    out.print("         `set cells ");
    out.print(BATTERY_CELLS_MIN);
    out.print("-");
    out.print(BATTERY_CELLS_MAX);
    out.print("|off`, `set battery ");
    for (uint8_t t = 0; t < BATTERY_CHEMISTRY_COUNT; t++) {
        out.print(kChemistries[t].key);
        out.print("|");
    }
    out.println("dc|off` (apply at once; `save` keeps them)");
}

} // namespace Battery
