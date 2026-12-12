#include "serial_console.h"

#include <Arduino.h>
#include <IWatchdog.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <strings.h>

#include "board_config.h"
#include "board_settings.h"
#include "hw/supply.h"
#include "hw/board_info.h"
#include "can_bus.h"
#include "can_protocol.h"
#include "dfu.h"
#include "motor_control.h"
#include "cogging.h"
#include "sound.h"
#include "battery.h"
#include "rgb_status.h"
#include "motor_id.h"
#include "parse_float.h"

static bool settingsEqual(const BoardSettings &a, const BoardSettings &b) {
    return a.nodeId == b.nodeId
        && a.invertDirection == b.invertDirection
        && a.calibrationValid == b.calibrationValid
        && (!a.calibrationValid
            || (a.sensorDirection == b.sensorDirection && a.zeroElectricAngle == b.zeroElectricAngle))
        && a.currentP == b.currentP && a.currentI == b.currentI && a.currentTf == b.currentTf
        && a.cogComp == b.cogComp
        && a.batteryCells == b.batteryCells && a.batteryType == b.batteryType
        && a.polePairs == b.polePairs && a.phaseResistance == b.phaseResistance
        && a.phaseInductance == b.phaseInductance && a.kv == b.kv && a.currentLimit == b.currentLimit;
}

static void printSettings(const char *label, const BoardSettings &s) {
    Serial.print(label);
    Serial.print("node=");
    if (s.nodeId) Serial.print(s.nodeId); else Serial.print("not set");
    Serial.print(" invert=");
    Serial.print(s.invertDirection ? "on" : "off");
    Serial.print(" calibration=");
    if (s.calibrationValid) {
        Serial.print("dir ");
        Serial.print(s.sensorDirection);
        Serial.print(", zero angle ");
        Serial.println(s.zeroElectricAngle, 4);
    } else {
        Serial.println("none");
    }
    Serial.print("         current loop P ");
    Serial.print(s.currentP, 3);
    Serial.print(" V/A, I ");
    Serial.print(s.currentI, 1);
    Serial.print(" V/(A s), filter ");
    Serial.print(s.currentTf * 1000.0f, 3);
    Serial.print(" ms, anti-cogging ");
    Serial.println(s.cogComp == 2 ? "slots only" : s.cogComp ? "on" : "off");
    Serial.print("         battery ");
    if (s.batteryCells && Battery::isChemistry(s.batteryType)) {
        Serial.print(s.batteryCells);
        Serial.print("S ");
    }
    Serial.println(Battery::typeLabel(s.batteryType));
    Serial.print("         motor ");
    Serial.print(s.polePairs);
    Serial.print(" pole pairs, ");
    Serial.print(s.phaseResistance, 3);
    Serial.print(" ohm, ");
    if (s.phaseInductance > 0) { Serial.print(s.phaseInductance * 1e3f, 3); Serial.print(" mH, "); }
    else Serial.print("L not measured, ");
    if (s.kv > 0) { Serial.print(s.kv, 1); Serial.print(" rpm/V, "); }
    else Serial.print("Kv not measured, ");
    Serial.print("current limit ");
    Serial.print(s.currentLimit, 2);
    Serial.println(" A");
}

static void printCurrentLoop() {
    Serial.print("Current loop in use: P ");
    Serial.print(currentLoopP(), 3);
    Serial.print(" V/A, I ");
    Serial.print(currentLoopI(), 1);
    Serial.print(" V/(A s), filter ");
    Serial.print(currentLoopTf() * 1000.0f, 3);
    Serial.print(" ms; FOC loop ");
    const float hz = focLoopHz();
    if (hz > 0) { Serial.print(hz, 0); Serial.println(" Hz"); }
    else Serial.println("not running");
    Serial.print("Defaults: P ");
    Serial.print(CURRENT_LOOP_P_DEFAULT, 1);
    Serial.print(", I ");
    Serial.print(CURRENT_LOOP_I_DEFAULT, 0);
    Serial.print(", filter ");
    Serial.print(CURRENT_LOOP_TF_DEFAULT * 1000.0f, 2);
    Serial.println(" ms  (`set curp|curi|curtf <value>`, `cur defaults`)");
}

static const char *stateName(uint8_t state) {
    switch (state) {
        case DRIVER_STATE_IDLE:    return "idle (waiting for START_FOC)";
        case DRIVER_STATE_RUNNING: return "running";
        case DRIVER_STATE_FAULT:   return "fault (FOC start failed)";
        default:                   return "unconfigured";
    }
}

void printConfig() {
    Serial.print("Firmware: ");
    Serial.print(FIRMWARE_VERSION_MAJOR); Serial.print('.');
    Serial.print(FIRMWARE_VERSION_MINOR); Serial.print('.');
    Serial.print(FIRMWARE_VERSION_PATCH);
    Serial.print(" (CAN protocol ");
    Serial.print(CAN_PROTOCOL_VERSION);
    Serial.print("), image ");
    Serial.print(firmwareImageBytes());
    Serial.print(" bytes; ");
    if (bootloaderVersion()) {
        Serial.print("CAN bootloader v");
        Serial.println(bootloaderVersion());
    } else {
        Serial.println("no CAN bootloader");
    }
    Serial.print("Board:   ");
    Serial.print(BOARD_MODEL);
    Serial.print(" (hardware rev ");
    Serial.print(BOARD_HW_REV);
    Serial.print(", capabilities 0x");
    Serial.print(boardCapabilities(), HEX);
    Serial.println(")");
    char serial[25];
    boardSerialText(serial);
    Serial.print("Serial:  ");
    Serial.println(serial);
    const BoardSettings &active  = activeSettings();
    const BoardSettings &pending = pendingSettings();

    printSettings("Active:  ", active);
    if (!settingsEqual(active, pending)) {
        printSettings("Pending: ", pending);
        Serial.println("         (unsaved - type `save` to write and reboot, `revert` to discard)");
    }

    Serial.print("State:   ");
    Serial.println(stateName(driverState()));

    if (boardConfigured()) {
        Serial.print("CAN:     current frame 0x");
        Serial.print(currentFrameCanId(), HEX);
        Serial.print(" bytes ");
        Serial.print(currentFloatOffset());
        Serial.print("-");
        Serial.print(currentFloatOffset() + 3);
        Serial.print(", commands 0x");
        Serial.print(commandCanId(), HEX);
        Serial.print(", telemetry 0x");
        Serial.print(telemetryCanId(), HEX);
        if (!canStarted())    Serial.print("  [NOT STARTED]");
        else if (canBusOff()) Serial.print("  [BUS-OFF]");
        Serial.println();
        Serial.print("         1 Mbit/s (CAN FD data 5 Mbit/s); sending ");
        Serial.print(canTxFormat());
        Serial.println(" (the host's format)");
    } else {
        Serial.println("CAN:     off (board not configured - `set node 1-15`, then `save`)");
    }

    const uint8_t flags = statusFlags();
    Serial.print("Supply:  ");
    Serial.print(supplyVoltageNow(), 2);
    Serial.print(" V now");
    float iin;
    if (supplyCurrentNow(iin)) {
        Serial.print(", ");
        Serial.print(iin, 3);
        Serial.print(" A drawn");
    }
    Serial.print(", ");
    Serial.print(measuredSupplyVoltage(), 2);
    Serial.print(" V at boot, ");
    Serial.print(trackedSupplyVoltage(), 2);
    Serial.print(" V used for PWM scaling (");
    Serial.print(supplySensorName());
    Serial.println(")");
    Serial.print("Battery: ");
    Battery::printSummary(Serial);
    Serial.println();
    Serial.print("Motor voltage: phases 0-");
    Serial.print(phaseVoltageLimit(), 2);
    Serial.print(" V, up to ");
    Serial.print(phaseVoltageLimit() * _1_SQRT3, 2);
    Serial.println(" V on the q axis (Space Vector PWM)");
    Serial.print("Current: ");
    Serial.print(commandedCurrent(), 3);
    Serial.print(" A commanded");
    if (flags & STATUS_FLAG_COMMAND_TIMEOUT) Serial.print("  [COMMAND TIMEOUT]");
    if (flags & STATUS_FLAG_DRIVER_FAULT)    Serial.print("  [DRV8316 FAULT]");
    Serial.println();
    if (focRunning()) {
        Serial.print("Measured: q ");
        Serial.print(measuredCurrentQ(), 3);
        Serial.print(" A, d ");
        Serial.print(measuredCurrentD(), 3);
        Serial.print(" A; applied q ");
        Serial.print(appliedVoltageQ(), 2);
        Serial.print(" V, d ");
        Serial.print(appliedVoltageD(), 2);
        Serial.print(" V; shaft ");
        Serial.print(motor.shaft_velocity, 1);
        Serial.println(" rad/s");
    }
    if (flags & STATUS_FLAG_CALIBRATION_USED) Serial.println("Align:   stored alignment used (sensor alignment skipped)");

    printCurrentLoop();
    Cogging::printStatus(Serial);

    Serial.print("Flash:   settings page at 0x");
    Serial.println(settingsFlashAddress(), HEX);
}

static void printHelp() {
    Serial.println("Commands:");
    Serial.println("  config                  show settings and state");
    Serial.println("  set node 1-15           this board's CAN node ID (sets its CAN IDs)");
    Serial.println("  set side left|right     shorthand for node 1 / node 2 (a robot's wheels)");
    Serial.println("  set invert on|off       flip command/telemetry sign");
    Serial.println("  set curp <V/A>          current loop P (default 3)");
    Serial.println("  set curi <V/(A s)>      current loop I (default 300)");
    Serial.println("  set curtf <ms>          current filter time constant (default 0.53 ms)");
    Serial.println("                          (the current loop applies at once; `save` keeps it)");
    Serial.println("  set cells 2-5|off       battery cells in series (off = no battery checks)");
    Serial.println("  set battery lipo|lihv|liion|dc|off  power source: a battery type, a DC supply or not set");
    Serial.println("                          (no battery checks for dc / off; cells and type apply at once)");
    Serial.println("  battery                 battery state and its thresholds");
    Serial.println("  set pp <n>              motor pole pairs (a change forgets the alignment and anti-cogging)");
    Serial.println("  set r <ohm> | l <mH> | kv <rpm/V>  motor phase resistance / inductance / Kv");
    Serial.println("  set ilimit <A>          current limit (applies at once)");
    Serial.println("  motor [id|abort]        motor identification: R, L, pole pairs, Kv (FOC not started, wheel free, ~20 s)");
    Serial.println("  led test                RGB LEDs: each colour in turn (boards with RGB LEDs)");
    Serial.println("  led <r> <g> <b> | auto  RGB LEDs: hold a colour (0-255) / show the status again");
    Serial.println("  cur                     show the current loop in use and the FOC loop rate");
    Serial.println("  cur defaults            current loop back to the defaults (applies at once)");
    Serial.println("  cur auto                current loop from the motor's R and L (applies at once)");
    Serial.println("  cal store               keep this boot's FOC alignment (FOC must be running)");
    Serial.println("  cal clear               forget the stored alignment");
    Serial.println("  cog [on|slots|off]      anti-cogging status / compensation (applies at once)");
    Serial.println("  cog cal|refine [kp kd speed]  measure it (FOC running, wheel free, ~55 s)");
    Serial.println("  cog abort|clear|dump    stop a calibration / forget the table / CSV");
    Serial.println("  tone <Hz> [ms] [vol%] [square] [q] [lights]  a note through the motor (FOC running; q: louder; lights: RGB LEDs) | tone stop");
    Serial.println("  save                    write settings to flash and reboot (stops the motor)");
    Serial.println("  revert                  discard unsaved changes");
    Serial.println("  start                   start FOC (bench use; normally sent over CAN)");
    Serial.println("  reboot                  reset the board");
    Serial.println("  dfu                     reboot into the USB DFU bootloader");
    Serial.println("Changes are pending until `save` (the current loop, anti-cogging on/off and the battery also apply at once).");
}

static bool parseOnOff(const char *arg, bool &out) {
    if (!strcasecmp(arg, "on") || !strcmp(arg, "1") || !strcasecmp(arg, "true"))   { out = true;  return true; }
    if (!strcasecmp(arg, "off") || !strcmp(arg, "0") || !strcasecmp(arg, "false")) { out = false; return true; }
    return false;
}

// strtok() replacement. newlib's strtok() keeps its state in the reentrancy
// struct and asserts on it, and assert() prints with fprintf(stderr): that
// pulled newlib's stdio and, through the core's _write(), the whole UART HAL
// into the image (~8 KB). strtok_r() has neither. Same use: pass the string
// to start, nullptr to continue.
static char *tokenState = nullptr;
static char *nextToken(char *s, const char *delims) {
    return strtok_r(s, delims, &tokenState);
}

static void cmdSet(char *args) {
    char *key = nextToken(args, " ");
    char *val = nextToken(nullptr, " ");
    if (!key || !val) {
        Serial.println("usage: set node|side|invert|curp|curi|curtf|cells|battery|pp|r|l|kv|ilimit <value> (see `help`)");
        return;
    }
    BoardSettings &p = pendingSettings();
    // Current loop: applied at once as well as pending.
    if (!strcasecmp(key, "curp") || !strcasecmp(key, "curi") || !strcasecmp(key, "curtf")) {
        char *end = nullptr;
        const float v = parseFloat(val, &end);
        if (end == val || *end) { Serial.println("not a number"); return; }
        if (!strcasecmp(key, "curp")) {
            if (!validCurrentP(v)) { Serial.print("curp must be 0-"); Serial.println(CURRENT_LOOP_P_MAX, 0); return; }
            p.currentP = v;
        } else if (!strcasecmp(key, "curi")) {
            if (!validCurrentI(v)) { Serial.print("curi must be 0-"); Serial.println(CURRENT_LOOP_I_MAX, 0); return; }
            p.currentI = v;
        } else {
            const float s = v / 1000.0f; // typed in ms
            if (!validCurrentTf(s)) { Serial.print("curtf must be 0-"); Serial.print(CURRENT_LOOP_TF_MAX * 1000.0f, 0); Serial.println(" ms"); return; }
            p.currentTf = s;
        }
        applyCurrentLoopSettings(p);
        printCurrentLoop();
        Serial.println("Applied now; type `save` to keep it (or `revert`).");
        return;
    }
    // Battery: applied at once as well as pending.
    if (!strcasecmp(key, "cells") || !strcasecmp(key, "battery")) {
        if (!strcasecmp(key, "cells")) {
            const int n = !strcasecmp(val, "off") ? 0 : atoi(val);
            if (n == 0 && strcasecmp(val, "off") && strcmp(val, "0")) { Serial.println("cells must be 2-5 or off"); return; }
            if (!Battery::validCells(n)) { Serial.println("cells must be 2-5 or off"); return; }
            p.batteryCells = (uint8_t)n;
        } else {
            uint8_t t;
            if (!Battery::typeFromKey(val, t)) { Serial.println("battery must be lipo, lihv, liion, dc (a DC supply: no battery checks) or off"); return; }
            p.batteryType = t;
        }
        Battery::update(); // so the state below already uses the new setting
        Battery::printStatus(Serial);
        Serial.println("Applied now; type `save` to keep it (or `revert`).");
        return;
    }
    // The motor (pending; the current limit also applies at once, R at once for anti-cogging).
    if (!strcasecmp(key, "r") || !strcasecmp(key, "l") || !strcasecmp(key, "kv") || !strcasecmp(key, "ilimit")) {
        char *end = nullptr;
        const float v = parseFloat(val, &end);
        if (end == val || *end) { Serial.println("not a number"); return; }
        bool ok;
        if (!strcasecmp(key, "r"))       { ok = validResistance(v);        if (ok) p.phaseResistance = v; }
        else if (!strcasecmp(key, "l"))  { ok = validInductance(v / 1e3f); if (ok) p.phaseInductance = v / 1e3f; }
        else if (!strcasecmp(key, "kv")) { ok = validKv(v);                if (ok) p.kv = v; }
        else {
            ok = validCurrentLimit(v);
            if (ok) p.currentLimit = v;
            else { Serial.print("ilimit must be 0.05-"); Serial.print(currentLimitMax(), 2); Serial.println(" A on this board"); return; }
        }
        if (!ok) { Serial.println("out of range: r 0.01-100 ohm, l 0-100 mH, kv 0-10000 rpm/V"); return; }
        printSettings("Pending: ", p);
        Serial.println("Type `save` to keep it (or `revert`).");
        return;
    }
    if (!strcasecmp(key, "node")) {
        const int id = atoi(val);
        if (!validNodeId(id)) { Serial.println("node must be 1-15"); return; }
        p.nodeId = (uint8_t)id;
    } else if (!strcasecmp(key, "side")) {
        if (!strcasecmp(val, "left"))       p.nodeId = 1;
        else if (!strcasecmp(val, "right")) p.nodeId = 2;
        else { Serial.println("side must be left or right"); return; }
    } else if (!strcasecmp(key, "invert")) {
        if (!parseOnOff(val, p.invertDirection)) { Serial.println("invert must be on or off"); return; }
    } else if (!strcasecmp(key, "pp")) {
        const int n = atoi(val);
        if (!validPolePairs(n)) { Serial.print("pp must be 1-"); Serial.println(MOTOR_POLE_PAIRS_MAX); return; }
        if (setPolePairs(p, (uint8_t)n)) Serial.println("Pole pairs changed: alignment and anti-cogging table cleared.");
    } else {
        Serial.print("unknown setting: ");
        Serial.println(key);
        return;
    }
    printSettings("Pending: ", p);
    Serial.println("Type `save` to write and reboot.");
}

static void cmdCal(char *args) {
    char *sub = nextToken(args, " ");
    BoardSettings &p = pendingSettings();
    if (sub && !strcasecmp(sub, "store")) {
        if (!motorCalibrated()) {
            Serial.println("No valid alignment yet - start FOC first (`start`, or CMD_START_FOC over CAN).");
            return;
        }
        p.calibrationValid  = true;
        p.sensorDirection   = static_cast<int8_t>(motor.sensor_direction);
        p.zeroElectricAngle = motor.zero_electric_angle;
    } else if (sub && !strcasecmp(sub, "clear")) {
        p.calibrationValid  = false;
        p.sensorDirection   = 0;
        p.zeroElectricAngle = 0;
    } else {
        Serial.println("usage: cal store | cal clear");
        return;
    }
    printSettings("Pending: ", p);
    Serial.println("Type `save` to write and reboot.");
}

static void cmdCog(char *args) {
    if (!Cogging::kBuilt) { Cogging::printStatus(Serial); return; } // "not in this build"
    char *sub = nextToken(args, " ");
    if (!sub) { Cogging::printStatus(Serial); return; }
    if (!strcasecmp(sub, "on") || !strcasecmp(sub, "off") || !strcasecmp(sub, "slots")) {
        pendingSettings().cogComp = !strcasecmp(sub, "on") ? COG_MODE_FULL
                                  : !strcasecmp(sub, "slots") ? COG_MODE_SLOTS : COG_MODE_OFF;
        Cogging::printStatus(Serial);
        Serial.println("Applied now; type `save` to keep it (or `revert`).");
    } else if (!strcasecmp(sub, "cal") || !strcasecmp(sub, "refine")) {
        float v[3] = { 0, 0, 0 };
        for (int i = 0; i < 3; i++) {
            char *a = nextToken(nullptr, " ");
            if (!a) break;
            char *end = nullptr;
            v[i] = parseFloat(a, &end);
            if (end == a || *end || v[i] < 0) { Serial.println("not a number"); return; }
        }
        if (v[2] > 2.0f) { Serial.println("speed must be at most 2 rad/s"); return; }
        if (!Cogging::startCalibration(!strcasecmp(sub, "refine"), v[0], v[1], v[2])) Cogging::printStatus(Serial);
    } else if (!strcasecmp(sub, "abort")) {
        Cogging::abort();
    } else if (!strcasecmp(sub, "clear")) {
        Cogging::clear();
        Serial.println("Table cleared; type `save` to keep that (or `revert`).");
    } else if (!strcasecmp(sub, "dump")) {
        Cogging::startDump();
    } else {
        Serial.println("see `help`");
    }
}

// tone <Hz> [ms] [vol%] [sine|square] [q] [lights] | tone stop
static void cmdTone(char *args) {
    if (!Sound::kBuilt) { Serial.println("Sound: not in this build (built with -D SOUND=0)"); return; }
    char *a = nextToken(args, " ");
    if (!a) { Serial.println("usage: tone <Hz> [ms] [vol%] [sine|square] [q] [lights] | tone stop"); return; }
    if (!strcasecmp(a, "stop")) { Sound::stop(); return; }
    float v[3] = { 0, 500, 50 };  // Hz, ms, %
    uint8_t wave = SOUND_WAVE_SINE;
    for (int n = 0; a; a = nextToken(nullptr, " ")) {
        if (!strcasecmp(a, "square")) { wave |= SOUND_WAVE_SQUARE; continue; }
        if (!strcasecmp(a, "sine")) continue;
        if (!strcasecmp(a, "q")) { wave |= Sound::WAVE_Q_AXIS; continue; }
        if (!strcasecmp(a, "lights")) { wave |= Sound::WAVE_LIGHTS; continue; }
        char *end = nullptr;
        const float x = parseFloat(a, &end);
        if (end == a || *end || n > 2 || x < 0) { Serial.println("usage: tone <Hz> [ms] [vol%] [sine|square] [q] [lights] | tone stop"); return; }
        v[n++] = x;
    }
    const Sound::Result r = Sound::play(v[0], v[1] > 65535 ? 65535 : (uint16_t)v[1], v[2] > 255 ? 255 : (uint8_t)v[2], wave);
    if (r == Sound::Result::NotRunning) Serial.println("Start FOC first (`start`).");
    else if (r == Sound::Result::Busy) Serial.println("Not during an anti-cogging calibration.");
    else if (r != Sound::Result::Ok) Serial.println("20-5000 Hz (0 = rest), volume 0-100 %");
}

static void cmdSave() {
    if (focRunning()) {
        Serial.println("Stopping motor for the flash write...");
        stopMotor();
    }
    // Erase + program takes tens of ms; make sure the watchdog (if running)
    // has a full period available.
    if (IWatchdog.isEnabled()) IWatchdog.reload();

    const bool ok = saveBoardSettings();
    Serial.println(ok ? "Settings saved and verified. Rebooting..." : "ERROR: flash verify failed! Rebooting...");
    softwareReset();
}

static void handleLine(char *line) {
    // Split off the command word; the rest is passed on as arguments.
    char *args = strchr(line, ' ');
    if (args) {
        *args++ = '\0';
        while (*args == ' ') args++;
    } else {
        args = line + strlen(line); // empty string
    }

    if (!strcasecmp(line, "help") || !strcmp(line, "?")) printHelp();
    else if (!strcasecmp(line, "config") || !strcasecmp(line, "status")) printConfig();
    else if (!strcasecmp(line, "set"))    cmdSet(args);
    else if (!strcasecmp(line, "cal"))    cmdCal(args);
    else if (!strcasecmp(line, "cog"))    cmdCog(args);
    else if (!strcasecmp(line, "battery")) Battery::printStatus(Serial);
    else if (!strcasecmp(line, "motor")) {
        if (!*args) MotorId::printStatus(Serial);
        else if (!strcasecmp(args, "abort")) MotorId::abort();
        else if (!strcasecmp(args, "id")) {
            if (!MotorId::kBuilt) MotorId::printStatus(Serial); // "not in this build"
            else if (!MotorId::start()) Serial.println("Can't start: FOC has been started since boot (`reboot` first), or it is already running.");
        }
        else Serial.println("usage: motor | motor id | motor abort");
    }
    else if (!strcasecmp(line, "led")) {
        // No sscanf(): it pulls in newlib's stdio (~3 KB), see nextToken().
        long c[3] = { -1, -1, -1 };
        bool ok = true;
        for (int i = 0; i < 3 && ok; i++) {
            char *a = nextToken(i == 0 ? args : nullptr, " ");
            char *end = nullptr;
            c[i] = a ? strtol(a, &end, 10) : -1;
            ok = a && end != a && !*end && c[i] >= 0 && c[i] <= 255;
        }
        if (!strcasecmp(args, "test")) RgbStatus::startTest(Serial);
        else if (!strcasecmp(args, "auto")) RgbStatus::hold(false, 0, 0, 0, Serial);
        else if (ok && !nextToken(nullptr, " ")) RgbStatus::hold(true, c[0], c[1], c[2], Serial);
        else Serial.println("usage: led test | led <r> <g> <b> (0-255) | led auto");
    }
    else if (!strcasecmp(line, "tone"))   cmdTone(args);
    else if (!strcasecmp(line, "save"))   cmdSave();
    else if (!strcasecmp(line, "revert")) {
        pendingSettings() = activeSettings();
        applyCurrentLoopSettings(activeSettings());
        Cogging::revert();
        Serial.println("Pending changes discarded.");
    }
    else if (!strcasecmp(line, "cur")) {
        if (!strcasecmp(args, "defaults")) {
            BoardSettings &p = pendingSettings();
            p.currentP  = CURRENT_LOOP_P_DEFAULT;
            p.currentI  = CURRENT_LOOP_I_DEFAULT;
            p.currentTf = CURRENT_LOOP_TF_DEFAULT;
            applyCurrentLoopSettings(p);
            Serial.println("Current loop back to the defaults (applied; `save` to keep).");
        } else if (!strcasecmp(args, "auto")) {
            BoardSettings &p = pendingSettings();
            if (!autoCurrentLoop(p, p.currentP, p.currentI)) {
                Serial.println("Needs the motor's inductance: `motor id` or `set l <mH>`.");
                return;
            }
            applyCurrentLoopSettings(p);
            Serial.println("Current loop from R and L (applied; `save` to keep).");
        } else if (*args) {
            Serial.println("usage: cur  |  cur defaults  |  cur auto");
            return;
        }
        printCurrentLoop();
    }
    else if (!strcasecmp(line, "start"))  requestStartFOC();
    else if (!strcasecmp(line, "reboot")) { Serial.println("Rebooting..."); softwareReset(); }
    else if (!strcasecmp(line, "dfu"))    { Serial.println("Entering DFU mode..."); Serial.flush(); rebootToDFU(); }
    else {
        Serial.print("Unknown command: ");
        Serial.print(line);
        Serial.println("  (type `help`)");
    }
}

// Bytes are accumulated one at a time (Serial.readStringUntil() would stall
// the FOC loop for up to its timeout on a partial line).
void pollSerialConsole() {
    Cogging::serviceDump(Serial);

    static char buf[48];
    static uint8_t len = 0;
    static bool overflow = false;

    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (overflow) {
                Serial.println("Line too long - ignored");
            } else if (len > 0) {
                buf[len] = '\0';
                // trim trailing spaces
                while (len > 0 && buf[len - 1] == ' ') buf[--len] = '\0';
                char *start = buf;
                while (*start == ' ') start++;
                if (*start) handleLine(start);
            }
            len = 0;
            overflow = false;
        } else if (len < sizeof(buf) - 1) {
            buf[len++] = c;
        } else {
            overflow = true;
        }
    }
}
