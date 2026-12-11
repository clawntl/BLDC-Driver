#pragma once

#include <cstdint>

#include "motor_config.h" // CURRENT_LOOP_*_DEFAULT, MOTOR_*
#include "can_protocol.h" // BatteryType

// Per-board settings kept in flash, so a single firmware image can be flashed
// to both motor drivers and then configured over USB serial (see
// serial_console.h for the commands).
//
// Storage: STM32duino's EEPROM emulation, which uses the LAST 2 KB flash page
// of the STM32G431CB (0x0801F800). The firmware image (from 0x08001000, after
// the CAN bootloader) must end below it: 122 KB. A DFU upload or a CAN update
// only erases the pages it writes, so the settings survive reflashing; a
// full-chip erase (STM32CubeProgrammer / ST-Link) wipes them and the board
// comes back up unconfigured.

struct BoardSettings {
    // CAN node ID, NODE_ID_MIN..NODE_ID_MAX; 0 = not set (CAN stays off).
    // Stored in the byte that held left (1) / right (2) in firmware 1.0/1.1,
    // so a board set to left comes up as node 1 and right as node 2.
    uint8_t nodeId = 0;

    // Flip the sign of the commanded current and of the reported velocity, so
    // the host can use the same sign convention for both (mirrored) wheels.
    // NOTE: only do this here OR in the host code, not both.
    bool invertDirection = false;

    // Encoder/motor alignment found by SimpleFOC's initFOC(). When valid,
    // initFOC() skips the sensor alignment (no wheel jolt, faster start).
    // Must be cleared (`cal clear`) if the motor, magnet or encoder is
    // remounted, otherwise FOC will run with a wrong electrical angle.
    bool    calibrationValid  = false;
    int8_t  sensorDirection   = 0;     // SimpleFOC Direction: CW = 1, CCW = -1
    float   zeroElectricAngle = 0.0f;  // rad, [0, 2*pi)

    // Current loop tuning (settings layout 2, firmware 1.4). Unlike the
    // fields above these also apply at once when changed (see
    // applyCurrentLoopSettings() in motor_control.h); saving keeps them.
    float currentP  = CURRENT_LOOP_P_DEFAULT;   // V/A
    float currentI  = CURRENT_LOOP_I_DEFAULT;   // V/(A s)
    float currentTf = CURRENT_LOOP_TF_DEFAULT;  // s

    // Anti-cogging compensation (settings layout 3, firmware 1.7): 0 off,
    // 1 on, 2 slots only (COG_MODE_* in cogging.h). Like the current loop:
    // applies at once, saving keeps it. The table itself is stored after
    // these settings, see cogging.h.
    uint8_t cogComp = 0;

    // Battery (settings layout 4, firmware 1.8): cells in series (0 = not
    // set) and BatteryType, the power source (a chemistry, a DC supply, or
    // not set; checks only for a chemistry with the cells set). Apply at
    // once like the current loop; see battery.h.
    uint8_t batteryCells = 0;
    uint8_t batteryType  = BATTERY_NOT_SET;

    // The motor (settings layout 5, firmware 1.11), measured by `motor id`
    // (motor_id.h) or set by hand. Pole pairs are used from the next FOC
    // start (changing them forgets the alignment and the anti-cogging
    // table); the current limit applies at once; the others are only used
    // to work out other values (alignment voltage, current loop, anti-cogging
    // lead). Saving keeps them.
    uint8_t polePairs       = MOTOR_POLE_PAIRS;
    float   phaseResistance = MOTOR_PHASE_RESISTANCE; // ohm per phase
    float   phaseInductance = MOTOR_PHASE_INDUCTANCE; // H per phase, 0 = not measured
    float   kv              = MOTOR_KV;               // rpm/V, 0 = not measured
    float   currentLimit    = MOTOR_CURRENT_LIMIT;    // A
};

// Range checks for the current loop values (see CURRENT_LOOP_*_MAX).
bool validCurrentP(float v);
bool validCurrentI(float v);
bool validCurrentTf(float v);
bool validPolePairs(int v);
bool validResistance(float v);
bool validInductance(float v);
bool validKv(float v);
bool validCurrentLimit(float v); // up to currentLimitMax()
float currentLimitMax();

// Sets the pole pairs; a change (another motor) also forgets the alignment
// and the anti-cogging table, both pending until saved. True if it did.
bool setPolePairs(BoardSettings &s, uint8_t polePairs);

// Current loop gains for the motor in s, P = L / tau and I = R / tau
// (CURRENT_LOOP_AUTO_TAU): the PI zero cancels the motor's L/R pole, so the
// loop follows a step with time constant tau. False (P, I unchanged) if the
// inductance isn't known or the gains would be out of range.
bool autoCurrentLoop(const BoardSettings &s, float &P, float &I);

// Settings the firmware is running with (loaded once at boot, never changed
// at runtime - CAN filters etc. are configured from these).
const BoardSettings &activeSettings();

// Working copy edited by the serial console. Written to flash by
// saveBoardSettings(); takes effect after the reboot that follows a save.
BoardSettings &pendingSettings();

// Reads flash into both copies. Returns false (and leaves defaults, i.e.
// "unconfigured") if the page is blank, corrupt or from an incompatible
// layout version. Settings saved by older firmware are read too, with the
// fields they didn't have at their defaults: 1.0-1.3 (layout 1), 1.4-1.6
// (2), 1.7 (3), 1.8-1.10 (4).
bool loadBoardSettings();

// Writes pendingSettings() and the anti-cogging table to flash and reads
// them back to verify. Stalls the
// CPU for tens of ms while the page is erased, so the motor must NOT be
// running when this is called. Returns true on a verified write; refuses (and
// returns false) if the firmware image has grown into the settings page.
bool saveBoardSettings();

// True if the firmware image extends into the settings flash page, i.e. the
// firmware (from 0x08001000, after the CAN bootloader) is over 122 KB.
// Checked at boot and before every save.
bool firmwareOverlapsSettings();

// True once a node ID has been saved; CAN is only started when true.
bool boardConfigured();

// CAN identifiers derived from activeSettings().nodeId (see can_protocol.h).
// Only meaningful when boardConfigured() is true.
uint32_t commandCanId();
uint32_t telemetryCanId();
uint32_t currentFrameCanId();
// Byte offset of this board's float in its current frame (0 or 4).
uint8_t  currentFloatOffset();

bool validNodeId(int id);

// True if the pending settings differ from the active ones, or the
// anti-cogging table has been calibrated / cleared since the last save.
bool settingsUnsaved();

// Size of the firmware image in flash, in bytes (without the bootloader).
uint32_t firmwareImageBytes();

// Address of the flash page used for storage (for diagnostics).
uint32_t settingsFlashAddress();
