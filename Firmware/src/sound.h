#pragma once

#include <cstdint>

// Notes played through the motor (firmware 1.13, protocol 12).
//
// While FOC runs, a note adds an audio-frequency voltage on the d axis
// (SimpleFOC's feed_forward_voltage.d, added after the current loop's PI).
// The d axis makes no torque, so the windings vibrate and sound without
// turning the wheel, also while the robot drives. The current loop's
// bandwidth (~80 Hz) is far below audio, so it hardly works against the note.
//
// One voice per board: a new note replaces the one playing, and each note
// ends by itself after its duration. The host does the timing (CMD_SOUND
// frames sent when each note starts), so several boards play together in
// step. Short attack and release ramps keep notes from clicking.
//
// Cost per FOC step: silent, one flag test; playing, a phase update, a table
// sine and an envelope in integer maths, timed by the timestamp loopFOC()
// already took (no extra clock read).
//
// Build switch: -D SOUND=0 (build_flags) leaves it out (~1 KB of flash). The
// CAN command (CMD_SOUND) and the USB `tone` command then say it isn't built.
#ifndef SOUND
#define SOUND 1
#endif

// Loudest note: the voltage amplitude at 100 % volume [V], and never more
// than the motor's current limit x its phase resistance. On a GM3506
// (2.8 ohm per phase) 4 V is up to ~1.4 A peak at low notes, less at high
// ones (the inductance); a long loud tune warms the motor.
#define SOUND_MAX_VOLTS     4.0f
#define SOUND_FREQ_MIN_HZ   20.0f
#define SOUND_FREQ_MAX_HZ   5000.0f   // the FOC loop (~15 kHz) gives 3+ steps per cycle
#define SOUND_ATTACK_US     2000u
#define SOUND_RELEASE_US    6000u

namespace Sound {

constexpr bool kBuilt = SOUND != 0;

enum Wave : uint8_t { WAVE_SINE = 0, WAVE_SQUARE = 1 };
// Added to the wave: play on the q axis. A small audio-frequency torque
// shakes the whole wheel (louder) instead of only the windings; it averages
// out, so the wheel doesn't turn.
constexpr uint8_t WAVE_Q_AXIS = 0x10;

enum class Result : uint8_t { Ok, BadValue, NotRunning, Busy };

// Starts a note now, replacing the one playing. freqHz 0 = silence for the
// duration (a rest); otherwise SOUND_FREQ_MIN_HZ..SOUND_FREQ_MAX_HZ.
// volumePct 0-100, wave WAVE_* (| WAVE_Q_AXIS). Needs FOC running (NotRunning), and not
// during an anti-cogging calibration (Busy): it would disturb the measurement.
Result play(float freqHz, uint16_t durationMs, uint8_t volumePct, uint8_t wave);

// Silence at once (also when FOC stops).
void stop();

bool playing();

#if SOUND
extern bool active_;
// A note (or a rest) is under way: voltage() has to be called.
inline bool active() { return active_; }
extern bool qAxis_;
// The note is on the q axis (WAVE_Q_AXIS), else on d.
inline bool onQAxis() { return qAxis_; }
#else
constexpr bool active() { return false; }
constexpr bool onQAxis() { return false; }
#endif

// The d-axis voltage for this FOC step [V]; 0 when the note has ended (and
// active() is false from then on). nowUs: the FOC loop's timestamp.
float voltage(uint32_t nowUs);

} // namespace Sound
