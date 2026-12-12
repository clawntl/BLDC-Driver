#pragma once

#include <cstdint>

// Each board has a NODE ID, 1-15, saved in its board settings (`set node N`
// over USB serial, or PARAM_NODE_ID over CAN; see board_settings.h), so the
// same firmware image runs on every board and a bus can carry up to 15.
// Its identifiers follow from the node ID n:
//
//   Current command   CURRENT_FRAME_BASE + (n-1)/2   host -> boards, 8 bytes =
//                     two big-endian floats [A]: odd n reads bytes 0-3, even n
//                     bytes 4-7. NaN = no command for that node (ignored).
//                     The lowest IDs, so they win arbitration over everything.
//   Commands          COMMAND_ID_BASE + n            host -> board: [CAN_CMD][payload...]
//   Telemetry/status  TELEMETRY_ID_BASE + n          board -> host: [CAN_CMD][payload...]
//
// Nodes 1 and 2 (e.g. a robot's left and right wheels) share current frame
// 0x010, use commands 0x021 / 0x022 and telemetry 0x101 / 0x102.
#define CURRENT_FRAME_BASE  0x010
#define COMMAND_ID_BASE     0x020
#define TELEMETRY_ID_BASE   0x100
#define NODE_ID_MIN         1
#define NODE_ID_MAX         15

// Version of this protocol (reported by CMD_GET_INFO). 1 = start/telemetry/
// status only (no CMD_GET_INFO reply); 2 = adds the configuration commands;
// 3 = node IDs instead of left/right (new current frame and telemetry IDs);
// 4 = CMD_GET_BOARD_INFO (model name + capabilities) and input current in
//     the heartbeat (CAP_MEASURES_INPUT_CURRENT);
// 5 = CMD_GET_PARAM, current loop parameters (PARAM_CURRENT_*) and the FOC
//     loop rate (PARAM_FOC_LOOP_HZ);
// 6 = the measured motor current (q and d axis) in CMD_SHAFT_VELOCITY;
// 7 = anti-cogging (CMD_COGGING, PARAM_COG_COMP) and the MCU serial number
//     (CMD_GET_BOARD_INFO pages 6-7);
// 8 = battery type and cell count (PARAM_BATTERY_*), the STATUS_FLAG_BATTERY_*
//     heartbeat flags and ERR_BATTERY_LOW;
// 9 = CAN FD: the driver answers in the format the host uses (CAP_CAN_FD);
// 10 = the motor: identification (CMD_MOTOR_ID) and its parameters
//     (PARAM_POLE_PAIRS .. PARAM_CURRENT_LIMIT); battery type DC supply and
//     not set (the new default).
// 11 = firmware update over CAN: CMD_FW_UPDATE, the CAN bootloader (BL_*,
//     DRIVER_STATE_BOOTLOADER), CAP_CAN_UPDATE, the bootloader version in
//     CMD_GET_INFO and the board ID in CMD_GET_BOARD_INFO page 0.
// 12 = notes played through the motor: CMD_SOUND, CAP_SOUND.
#define CAN_PROTOCOL_VERSION 12

// Firmware version, reported by CMD_GET_INFO and the serial `config` command.
#define FIRMWARE_VERSION_MAJOR 1
#define FIRMWARE_VERSION_MINOR 13
#define FIRMWARE_VERSION_PATCH 0

// Scale of the d current in CMD_SHAFT_VELOCITY: 16 mA per count, +-2.03 A.
#define D_CURRENT_LSB_MA 16

// Arbitration phase: 1 Mbit/s, 87.5 %. Classic CAN 2.0B frames use only this.
// CAN FD frames with bit-rate switch send their data at CAN_FD_DATA_FACTOR x
// that (5 Mbit/s, sample point CAN_FD_DATA_SAMPLE_POINT). The driver starts in
// classic CAN and sends in the format of the host's last frame to it
// (classic, FD, FD with bit-rate switch); after CAN_FD_FALLBACK_MS without
// one it goes back to classic. Same IDs and payloads in every format.
#define CAN_BIT_RATE              1'000'000
#define CAN_SAMPLE_POINT_PERMILLE 875
#define CAN_FD_DATA_FACTOR        DataBitRateFactor::x5
#define CAN_FD_DATA_SAMPLE_POINT  75   // %
#define CAN_FD_FALLBACK_MS        1000

enum CAN_CMD : uint8_t {
    // Driver -> host, every SHAFT_VELOCITY_TELEMETRY_INTERVAL_US while FOC runs.
    // [0x02][float rad/s, big-endian][q current, int16 mA big-endian]
    //      [d current, int8, units of D_CURRENT_LSB_MA]
    // The currents are the MEASURED ones the current loop works with
    // (filtered, as SimpleFOC uses them); protocol 6, firmware 1.6+. The
    // velocity and q current follow the invert setting (the same sign as
    // the current commands); d is as measured. Older firmware sends only
    // the first 5 bytes, so check the length.
    CMD_SHAFT_VELOCITY = 0x02,

    // Driver -> host, every CAN_STATUS_INTERVAL_MS (also while FOC is not running).
    // [0x03][DriverState][status flags (STATUS_FLAG_*)][supply mV, uint16 big-endian]
    //      [input current mA, int16 big-endian]   <- only with CAP_MEASURES_INPUT_CURRENT
    // The host can wait for DRIVER_STATE_IDLE before sending CMD_START_FOC.
    // Supply mV = 0 means no reading yet (firmware before this field also sent 0).
    // Input current: positive = drawn from the supply; INT16_MIN (0x8000) = no
    // reading. Boards without CAP_MEASURES_INPUT_CURRENT send 5 bytes.
    CMD_DRIVER_STATUS = 0x03,

    // Host -> driver: start FOC (motor init + alignment, blocks ~1-3 s).
    // Driver -> host reply when finished: [0x10][float 1.0 = ok, 0.0 = failed]
    CMD_START_FOC = 0x10,

    // ---- Configuration (protocol 2) --------------------------------------
    // Host -> driver on the board's command ID; the reply comes back on its
    // telemetry ID with the same command byte. Status bytes are CONFIG_*.

    // [0x20] -> [0x20][protocol version][fw major][fw minor][fw patch]
    //           [image size, KB][bootloader version, 0 = none][0]
    // (The bootloader version is protocol 11; earlier firmware sends 0.)
    CMD_GET_INFO = 0x20,

    // [0x21][0 = active, 1 = pending] ->
    // [0x21][which][node ID (0 = not set)][CONFIG_FLAG_* bits][zero electric angle, float]
    CMD_GET_CONFIG = 0x21,

    // [0x22][PARAM_*][float value] -> [0x22][param][status][float value now]
    // Saved parameters (node ID, invert) change the PENDING settings: they take
    // effect after CMD_SAVE (which reboots). Runtime parameters apply at once
    // and are back to their defaults after a reset. Tuning parameters (the
    // current loop) do both: they apply at once AND change the pending
    // settings, so CMD_SAVE keeps them and CMD_REVERT goes back to the saved
    // values.
    CMD_SET_PARAM = 0x22,

    // [0x23][CAL_STORE | CAL_CLEAR] -> [0x23][op][status]
    // STORE keeps this boot's FOC alignment (FOC must be running; if the start
    // used the stored alignment this just stores the same values again).
    // CLEAR forgets it, so the next start aligns. Both pending until saved.
    CMD_CALIBRATION = 0x23,

    // [0x24] -> [0x24][status], then (if OK) the board stops the motor,
    // writes the pending settings to flash and reboots.
    CMD_SAVE = 0x24,

    // [0x25] -> [0x25][status]: discard unsaved changes.
    CMD_REVERT = 0x25,

    // [0x26] -> [0x26][status], then the board resets (motor stops).
    CMD_REBOOT = 0x26,

    // Board description (protocol 4), so a host needs no table of boards:
    // [0x27][page] ->
    //   page 0:    [0x27][0][capabilities, uint32 big-endian (CAP_*)][hw rev][board ID]
    //              (board ID: BOARD_ID in the board's board_config.h, the
    //              board an update image is built for; protocol 11, before
    //              that 0)
    //   page 1-5:  [0x27][page][6 characters of the model name, e.g. "MiniFO"]
    //              (pages 1-5 = characters 0-29; NUL-padded after the end, so
    //              stop at the first page containing a NUL)
    //   page 6-7:  [0x27][page][6 bytes of the MCU's 96-bit unique ID]: the
    //              board's serial number (protocol 7). Page 6 = bytes 0-5,
    //              page 7 = bytes 6-11: the three 32-bit ID words, each
    //              big-endian. Shown as 24 hex digits. Older firmware answers
    //              as for "other".
    //   other:     [0xFE][0x27][CONFIG_ERR_BAD_VALUE]
    // Firmware before protocol 4 NACKs it ([0xFE][0x27][CONFIG_ERR_UNKNOWN]).
    CMD_GET_BOARD_INFO = 0x27,

    // Read one parameter (protocol 5): [0x28][PARAM_*] ->
    // [0x28][param][status][float value]. Saved parameters read the PENDING
    // value; runtime and tuning parameters the value in use.
    CMD_GET_PARAM = 0x28,

    // Anti-cogging (protocol 7): [0x29][COG_*] ->
    //   COG_STATUS, COG_CALIBRATE, COG_REFINE, COG_ABORT, COG_CLEAR:
    //     [0x29][op][status][CogState][progress % (during / after a
    //      calibration) or CogFailure (state COG_STATE_FAILED)]
    //     [COG_FLAG_* bits][table peak-to-peak, 4 mA units][friction, 2 mA units]
    //   COG_RESULT:
    //     [0x29][op][status][coverage %][forward/backward agreement %]
    //     [largest position error in the last calibration, 0.1 mrad units, 255 = more]
    //     [noise left out of the table, 0.5 mA units (0 = none since boot)][0]
    //   COG_READ: [0x29][6][bin hi][bin lo] ->
    //     [0x29][6][bin hi][bin lo][table counts of bins bin..bin+3, int8]
    //     (bin hi 0xFF in the reply = no table / bad bin). COG_INFO gives the scale.
    //   COG_INFO: [0x29][7] ->
    //     [0x29][7][status][A per table count, float big-endian][bins / 16][0]
    //     (status CONFIG_ERR_BAD_VALUE without a table)
    // CALIBRATE turns the rotor slowly one turn each way (~55 s) with the
    // board's own position loop and records the current it needs at each
    // angle: FOC must be running (else CONFIG_ERR_NOT_RUNNING) and the wheel
    // free to turn. REFINE does the same with the existing table applied and
    // adds what is left (CONFIG_ERR_BAD_VALUE without a table for this
    // motor). A current command above 50 mA aborts either. Poll COG_STATUS
    // for progress; the reply to CALIBRATE / REFINE comes straight away.
    // A new table, or CLEAR, is pending until CMD_SAVE (CMD_REVERT brings
    // back the stored one); CONFIG_FLAG_UNSAVED includes it. Compensation
    // is switched by PARAM_COG_COMP.
    CMD_COGGING = 0x29,

    // Motor identification (protocol 10): [0x2A][MID_*] ->
    //   [0x2A][op][status][MotorIdStep][progress % (while running / done)
    //    or MotorIdFailure (step MID_STEP_FAILED)]
    // MID_START measures the motor's resistance, inductance, pole pairs and
    // Kv (~20 s; the motor must be free to turn, it spins up to 25 rad/s).
    // FOC must not have been started since boot (else CONFIG_ERR_BUSY:
    // reboot first). Poll MID_STATUS; the results are then in the pending
    // settings (PARAM_POLE_PAIRS .. PARAM_MOTOR_KV) with the current loop
    // worked out from R and L (PARAM_CURRENT_P / _I), and CMD_SAVE keeps
    // them. A changed motor also clears the stored alignment and the
    // anti-cogging table (pending). CMD_START_FOC is refused while it runs.
    CMD_MOTOR_ID = 0x2A,

    // Firmware update (protocol 11): [0x2B][0xB0][0x07] -> [0x2B][status],
    // then the board stops the motor and restarts in its CAN bootloader
    // (heartbeat state DRIVER_STATE_BOOTLOADER), which takes the new image:
    // see the BL_* commands below and docs/firmware-update.md. The two key
    // bytes guard against a stray frame; without them: CONFIG_ERR_BAD_VALUE.
    // CONFIG_ERR_UNKNOWN if the board has no CAN bootloader (installed over
    // USB, see CAP_CAN_UPDATE).
    CMD_FW_UPDATE = 0x2B,

    // Sound (protocol 12, CAP_SOUND): notes played through the motor, as an
    // audio-frequency voltage on the d axis (no torque), or with SOUND_Q_AXIS
    // on the q axis (a small torque that averages out: louder, the whole
    // wheel shakes). See src/sound.h.
    //   SOUND_NOTE: [0x2C][1][frequency, 0.1 Hz units, uint16 BE][duration ms, uint16 BE]
    //               [volume %, 0-100][SoundWave | SOUND_Q_AXIS | SOUND_LIGHTS]
    //     Plays the note now, replacing the one playing; it ends by itself
    //     after its duration. Frequency 0 = a rest (silence, ends the note
    //     playing); otherwise 20-5000 Hz. One voice per board: the host times
    //     the notes, so several boards play together. With SOUND_LIGHTS the
    //     RGB LEDs show the note (colour = pitch class); a silent note (volume
    //     0, or a rest) then also works without FOC: lights only.
    //   SOUND_STOP: [0x2C][0] -> silence at once; the LEDs show the status.
    // Reply: [0x2C][op][status]: CONFIG_ERR_BAD_VALUE (frequency, volume or
    // wave out of range, or a short frame), CONFIG_ERR_NOT_RUNNING (FOC not
    // running, for a note with sound), CONFIG_ERR_BUSY (anti-cogging calibration running). A build
    // without sound (-D SOUND=0) NACKs it.
    CMD_SOUND = 0x2C,

    // ---- CAN bootloader (protocol 11) --------------------------------------
    // Answered only by the bootloader (the firmware NACKs them), on the same
    // command / telemetry IDs as the firmware, in the format of the host's
    // last frame. Each reply is [command][...][BlStatus] as shown.
    //
    // The bootloader runs at every reset for BL_WINDOW_MS before it starts
    // the firmware: any BL_* command in that time keeps it in the bootloader
    // (a host can rescue a board whose firmware no longer answers by sending
    // BL_STATUS repeatedly while the board restarts). It stays without one
    // after CMD_FW_UPDATE, and when there is no valid firmware.
    //
    // [0x50] -> [0x50][bootloader version][BlState][board ID]
    //           [1 = valid firmware][its version major][minor][patch]
    BL_STATUS = 0x50,
    // [0x51][image size, uint24 big-endian] -> [0x51][BlStatus]
    // Starts an update: invalidates the firmware at once (the board stays in
    // the bootloader until a complete image is written).
    BL_BEGIN = 0x51,
    // [0x52][block] -> [0x52][block][BlStatus]
    // Then the block's bytes (BL_BLOCK_SIZE, less for the last block) as data
    // frames on BL_DATA_ID_BASE + node, in order: every byte of a frame is
    // image data, so no padding (classic: up to 8 per frame; CAN FD: up to 64,
    // e.g. 64-byte frames and the rest split into valid FD lengths such as
    // 8 + 2). Block n is image bytes n * BL_BLOCK_SIZE onwards.
    BL_BLOCK = 0x52,
    // [0x53][block][CRC-32 of the block, big-endian][block bytes, uint16 big-endian]
    //   -> [0x53][block][BlStatus]
    // Checks the block and writes it to flash (~50 ms). Any block can be sent
    // again. Block 0 holds the image header (vector table): it is checked
    // here and written by BL_FINISH, last.
    BL_BLOCK_END = 0x53,
    // [0x54] -> [0x54][BlStatus]: checks the whole image (every block sent,
    // CRC from the header) and writes block 0. The firmware is then valid.
    BL_FINISH = 0x54,
    // [0x55] -> [0x55][BlStatus], then starts the firmware (BL_ERR_NO_APP
    // without a valid one).
    BL_START_APP = 0x55,

    // Driver -> host: [0xFE][command byte][CONFIG_ERR_UNKNOWN]: command not
    // understood (e.g. a newer host talking to this firmware).
    CMD_NACK = 0xFE,

    // Driver -> host: [0xFF][float error code (CAN_ERROR)].
    CMD_ERROR = 0xFF,
};

// CMD_SET_PARAM parameter IDs.
enum ConfigParam : uint8_t {
    PARAM_NODE_ID = 1,   // saved: 1-15 (the board's CAN IDs change after the reboot!)
    PARAM_INVERT = 2,    // saved: 0 / 1
    PARAM_VELOCITY_INTERVAL_MS = 0x10, // runtime: CMD_SHAFT_VELOCITY period, 1-100 ms (default 10)
    // Tuning (protocol 5): apply at once and are kept by CMD_SAVE.
    PARAM_CURRENT_P  = 0x20, // current loop P, V/A, 0-50 (default 3)
    PARAM_CURRENT_I  = 0x21, // current loop I, V/(A s), 0-100000 (default 300)
    PARAM_CURRENT_TF = 0x22, // current measurement filter time constant, s, 0-0.01 (default 0.00053)
    PARAM_COG_COMP   = 0x23, // anti-cogging compensation: 0 off (default), 1 on, 2 slots only (protocol 7)
    // Battery (protocol 8): apply at once and are kept by CMD_SAVE, like tuning.
    PARAM_BATTERY_CELLS = 0x24, // cells in series: 0 = not set (no battery checks), BATTERY_CELLS_MIN..MAX
    PARAM_BATTERY_TYPE  = 0x25, // BatteryType (DC supply and not set: protocol 10)
    // The motor (protocol 10): kept by CMD_SAVE, read and set as pending
    // values. Pole pairs are used from the next CMD_START_FOC (a change
    // clears the stored alignment and the anti-cogging table); the current
    // limit applies at once; R, L and Kv set nothing by themselves (they
    // feed the alignment voltage and anti-cogging, and the current loop
    // that MID_START works out).
    PARAM_POLE_PAIRS       = 0x26, // 1-60
    PARAM_PHASE_RESISTANCE = 0x27, // ohm per phase, 0.01-100
    PARAM_PHASE_INDUCTANCE = 0x28, // H per phase, 0-0.1 (0 = not measured)
    PARAM_MOTOR_KV         = 0x29, // rpm/V (SimpleFOC's convention), 0-10000 (0 = not measured)
    PARAM_CURRENT_LIMIT    = 0x2A, // A, 0.05 up to 90 % of the board's current sense range (max 8)
    // Read-only (CMD_GET_PARAM; CMD_SET_PARAM answers CONFIG_ERR_UNKNOWN).
    PARAM_FOC_LOOP_HZ = 0x30, // FOC loop rate while running, Hz (0 = not running)
};

// PARAM_BATTERY_CELLS range (0 = not set is also accepted). Both boards
// take 5-35 V; the DRV8316 needs at least 4.5 V, so 1S is not possible.
#define BATTERY_CELLS_MIN 2
#define BATTERY_CELLS_MAX 5

// PARAM_BATTERY_TYPE values: the board's power source. Battery checks run
// only for a chemistry with the cell count set. Per-cell voltages (absolute
// minimum / safe cutoff / storage / full) are in src/battery.cpp and
// docs/firmware.md. DC and NOT_SET (protocol 10; before that the default
// was LIPO, with the cell count not set) never have battery flags.
enum BatteryType : uint8_t {
    BATTERY_LIPO    = 0, // 3.0 / 3.3 / 3.8  / 4.2 V
    BATTERY_LIHV    = 1, // 3.0 / 3.3 / 3.85 / 4.35 V
    BATTERY_LIION   = 2, // 2.5 / 3.0 / 3.7  / 4.2 V
    BATTERY_CHEMISTRY_COUNT,
    BATTERY_DC      = 3, // a DC power supply: no battery checks
    BATTERY_NOT_SET = 4, // default: no battery checks
    BATTERY_TYPE_COUNT
};

enum CalibrationOp : uint8_t {
    CAL_STORE = 1,
    CAL_CLEAR = 2,
};

// CMD_SOUND operations and waveforms (Sound:: in src/sound.h).
enum SoundOp : uint8_t {
    SOUND_STOP = 0,
    SOUND_NOTE = 1,
};
enum SoundWave : uint8_t {
    SOUND_WAVE_SINE   = 0, // soft
    SOUND_WAVE_SQUARE = 1, // louder, buzzy (chiptune)
};
#define SOUND_Q_AXIS 0x10      // added to the wave byte: play on the q axis
#define SOUND_LIGHTS 0x20      // added to the wave byte: the RGB LEDs show the note

// Status byte in configuration replies.
enum ConfigStatus : uint8_t {
    CONFIG_OK               = 0,
    CONFIG_ERR_UNKNOWN      = 1, // unknown command / parameter / operation
    CONFIG_ERR_BAD_VALUE    = 2, // value out of range
    CONFIG_ERR_NOT_ALIGNED  = 3, // CAL_STORE without a fresh alignment this boot
    CONFIG_ERR_FLASH        = 4, // the firmware image overlaps the settings page
    CONFIG_ERR_NOT_RUNNING  = 5, // needs FOC running (CMD_COGGING calibrate / refine, CMD_SOUND)
    CONFIG_ERR_BUSY         = 6, // MID_START: FOC started since boot, or identification running;
                                 // CMD_SOUND: anti-cogging calibration running
};

// CMD_MOTOR_ID operations, steps and failures (MotorId:: in motor_id.h).
enum MotorIdOp : uint8_t {
    MID_STATUS = 0,
    MID_START  = 1,
    MID_ABORT  = 2,
};

enum MotorIdStep : uint8_t {
    MID_STEP_IDLE        = 0, // not run since boot
    MID_STEP_RESISTANCE  = 1,
    MID_STEP_INDUCTANCE  = 2,
    MID_STEP_POLE_PAIRS  = 3,
    MID_STEP_KV          = 4,
    MID_STEP_DONE        = 5, // results in the pending settings
    MID_STEP_FAILED      = 6, // MotorIdFailure in byte 4
};

enum MotorIdFailure : uint8_t {
    MID_FAIL_NONE         = 0,
    MID_FAIL_BUSY         = 1, // FOC started since boot
    MID_FAIL_START        = 2, // power stage / current sense start failed, or battery low
    MID_FAIL_NO_CURRENT   = 3, // motor not connected?
    MID_FAIL_BAD_READING  = 4, // inconsistent currents: current sense?
    MID_FAIL_NO_MOVEMENT  = 5, // rotor blocked, or encoder fault
    MID_FAIL_SLIPPED      = 6, // rotor didn't follow the field (load?)
    MID_FAIL_NO_SPEED     = 7, // test speed not reached within the voltage limit
    MID_FAIL_OVERCURRENT  = 8, // over 1.5 x the current limit
    MID_FAIL_ABORTED      = 9, // MID_ABORT, `motor abort`
};

// CMD_COGGING operations.
enum CogOp : uint8_t {
    COG_STATUS    = 0,
    COG_CALIBRATE = 1,
    COG_REFINE    = 2,
    COG_ABORT     = 3,
    COG_CLEAR     = 4,
    COG_RESULT    = 5,
    COG_READ      = 6,
    COG_INFO      = 7,
};

// CMD_COGGING calibration state (Cogging::State).
enum CogState : uint8_t {
    COG_STATE_IDLE     = 0, // no calibration since boot
    COG_STATE_SETTLING = 1,
    COG_STATE_FORWARD  = 2,
    COG_STATE_BACKWARD = 3,
    COG_STATE_DONE     = 4, // last calibration succeeded
    COG_STATE_FAILED   = 5, // last calibration failed (CogFailure in byte 4)
};

enum CogFailure : uint8_t {
    COG_FAIL_NONE         = 0,
    COG_FAIL_NOT_RUNNING  = 1, // FOC stopped
    COG_FAIL_HOST_COMMAND = 2, // a current command arrived
    COG_FAIL_STALLED      = 3, // the rotor didn't follow (wheel blocked?)
    COG_FAIL_ABORTED      = 4, // COG_ABORT, `cog abort`
    COG_FAIL_COVERAGE     = 5, // angles missed in a pass
    COG_FAIL_NO_TABLE     = 6, // refine without a table
};

enum CogFlag : uint8_t {
    COG_FLAG_TABLE     = 1 << 0, // a table is loaded (or newly calibrated)
    COG_FLAG_ENABLED   = 1 << 1, // compensation switched on (PARAM_COG_COMP)
    COG_FLAG_UNSAVED   = 1 << 2, // table calibrated / cleared since the last save
    COG_FLAG_MISMATCH  = 1 << 3, // table measured with the other sensor direction: not applied
    COG_FLAG_APPLIED   = 1 << 4, // compensation is being applied now (enabled, table matches, FOC running)
    COG_FLAG_REFINED   = 1 << 5, // the table's last calibration was a refine
    COG_FLAG_SLOTS_ONLY = 1 << 6, // compensation mode 2: harmonics 1..COG_LOW_HARMONICS per turn left out
};

// CMD_GET_CONFIG flags.
enum ConfigFlag : uint8_t {
    CONFIG_FLAG_INVERT          = 1 << 0,
    CONFIG_FLAG_CALIBRATION     = 1 << 1, // an alignment is stored
    CONFIG_FLAG_SENSOR_DIR_CCW  = 1 << 2, // stored sensor direction is CCW (-1)
    CONFIG_FLAG_UNSAVED         = 1 << 3, // pending differs from active (needs CMD_SAVE)
};

// CMD_GET_BOARD_INFO capability bits: features a host can use, independent
// of which board it is. Add a bit when a board gains something the host can
// see; never reuse one.
enum BoardCapability : uint32_t {
    CAP_MEASURES_SUPPLY_VOLTAGE = 1u << 0, // heartbeat supply mV is a measurement
    CAP_MEASURES_INPUT_CURRENT  = 1u << 1, // heartbeat bytes 5-6: input current in mA
    CAP_CAN_FD                  = 1u << 2, // answers CAN FD (+ bit-rate switch, 5 Mbit/s data) in kind
    CAP_CAN_UPDATE              = 1u << 3, // has the CAN bootloader: CMD_FW_UPDATE works (protocol 11)
    CAP_SOUND                   = 1u << 4, // plays notes through the motor: CMD_SOUND (protocol 12)
};

enum DriverState : uint8_t {
    DRIVER_STATE_UNCONFIGURED = 0, // never sent (CAN is off until configured)
    DRIVER_STATE_IDLE         = 1, // waiting for CMD_START_FOC
    DRIVER_STATE_RUNNING      = 2, // FOC running, accepting current commands
    DRIVER_STATE_FAULT        = 3, // FOC start failed; CMD_START_FOC retries
    DRIVER_STATE_BOOTLOADER   = 4, // in the CAN bootloader (protocol 11): heartbeat [0x03][4][0][0][0]
};

// ---- CAN bootloader (protocol 11) -------------------------------------------

// Image data frames: host -> bootloader on BL_DATA_ID_BASE + node ID.
#define BL_DATA_ID_BASE   0x300
#define BL_BLOCK_SIZE     2048   // bytes per block = one flash page
#define BL_WINDOW_MS      100    // listens this long after a reset before starting the firmware
// A board without a node ID uses node 0 in the bootloader: commands on
// 0x020, replies and heartbeat on 0x100, data on 0x300.

// Key bytes of CMD_FW_UPDATE.
#define FW_UPDATE_KEY0 0xB0
#define FW_UPDATE_KEY1 0x07

enum BlState : uint8_t {
    BL_STATE_IDLE      = 0, // waiting (BL_BEGIN starts an update)
    BL_STATE_RECEIVING = 1, // between BL_BEGIN and BL_FINISH
    BL_STATE_DONE      = 2, // image written and checked
};

enum BlStatus : uint8_t {
    BL_OK            = 0,
    BL_ERR_STATE     = 1, // not now: BL_BEGIN first, or block number out of range
    BL_ERR_SIZE      = 2, // image larger than the firmware area (or 0)
    BL_ERR_LENGTH    = 3, // wrong number of bytes received for the block
    BL_ERR_CRC       = 4, // block CRC does not match: send the block again
    BL_ERR_FLASH     = 5, // flash erase / write / read-back failed
    BL_ERR_IMAGE     = 6, // block 0 is not an image for this board (header, board ID, size)
    BL_ERR_INCOMPLETE = 7, // BL_FINISH: blocks missing, or the image CRC does not match
    BL_ERR_NO_APP    = 8, // BL_START_APP without valid firmware
};

enum StatusFlag : uint8_t {
    STATUS_FLAG_COMMAND_TIMEOUT  = 1 << 0, // no current command for COMMAND_TIMEOUT_MS -> 0 A applied
    STATUS_FLAG_CALIBRATION_USED = 1 << 1, // stored alignment used, initFOC alignment skipped
    STATUS_FLAG_INVERTED         = 1 << 2, // direction invert setting is on
    STATUS_FLAG_DRIVER_FAULT     = 1 << 3, // DRV8316 reported a fault at the last poll
    // Battery (protocol 8; never set while the battery is not set or not
    // connected). From the supply voltage filtered over BATTERY_FILTER_S.
    // The board only reports these: it keeps driving the motor, so the host
    // decides how to stop (a balancing robot would fall over). CMD_START_FOC
    // is refused while LOW is set.
    STATUS_FLAG_BATTERY_LOW      = 1 << 4, // below the safe cutoff (also set while CRITICAL)
    STATUS_FLAG_BATTERY_CRITICAL = 1 << 5, // below the absolute minimum: stop now
    STATUS_FLAG_BATTERY_MISMATCH = 1 << 6, // above full charge: cell count or type set wrong?
};

enum CAN_ERROR : uint8_t {
    ERR_MOTOR_INIT        = 1, // SimpleFOC motor.init() failed (driver not initialised)
    ERR_CURRENT_SENSE     = 2, // current sense init failed
    ERR_FOC_INIT          = 3, // initFOC() failed (sensor/current-sense alignment)
    ERR_DRIVER_FAULT      = 4, // DRV8316 fault flag set
    ERR_BATTERY_LOW       = 5, // CMD_START_FOC refused: battery below the safe cutoff (protocol 8)
};
