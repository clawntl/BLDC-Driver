#pragma once

#include <cstdint>

class Stream;

// Motor identification: measures the motor's phase resistance, phase
// inductance, pole pairs and Kv, so a board can drive a motor whose
// datasheet isn't known (`motor id` over USB, CMD_MOTOR_ID over CAN).
//
// The motor must be connected and free to turn (it is turned a few times,
// up to MOTOR_ID_SPEED_HIGH), and FOC must not have been started since boot
// (FOC can't be stopped without a reboot). It takes about 20 s:
//
//   Resistance   the voltage on the d axis at electrical angle 0 (the rotor
//                lines up with it) is raised until MOTOR_ID_CURRENT (at most
//                half the current limit) flows, or the voltage limit is
//                reached; held, then halved and held: R = dV / dI between the
//                two (so the driver's dead time and voltage drops cancel).
//   Inductance   a 2 kHz sine on top of the lower voltage (the current stays
//                one way, so the dead time doesn't distort it); its current
//                gives the impedance |Z| = sqrt(R^2 + (wL)^2).
//   Pole pairs   the voltage's angle is turned by 3 electrical turns forwards
//                and back, the rotor follows: pole pairs = 3 turns / the
//                encoder's turns. Also gives the sensor direction and the
//                electrical zero angle (the alignment initFOC() finds).
//   Kv           with that alignment, a q-axis voltage spins the rotor up to
//                MOTOR_ID_SPEED_LOW, then MOTOR_ID_SPEED_HIGH: the back-EMF
//                is the voltage not taken up by R and L; its slope with speed
//                is the flux linkage, from which Kv and the torque constant.
//
// The results go into the pending settings (BoardSettings polePairs,
// phaseResistance, phaseInductance, kv), with the current loop worked out
// from R and L (`cur auto`). If the pole pairs changed, or the alignment
// differs from the stored one (another motor, or the magnet moved), the
// stored alignment and the anti-cogging table are cleared. `save` keeps it
// all. The current limit is not changed, only reported against what the
// supply can drive through the motor.
//
// Build switch: -D MOTOR_ID=0 (build_flags) leaves it out; the API stays
// as stubs, and the CAN and USB commands say it isn't built. The motor
// settings themselves (`set pp|r|l|kv|ilimit`) are always there.
#ifndef MOTOR_ID
#define MOTOR_ID 1
#endif

namespace MotorId {

constexpr bool kBuilt = MOTOR_ID != 0;

enum class Step : uint8_t {
    Idle       = 0, // not run since boot
    Resistance = 1,
    Inductance = 2,
    PolePairs  = 3,
    Kv         = 4,
    Done       = 5, // the last run succeeded (results pending until `save`)
    Failed     = 6, // the last run failed, see failure()
};

enum class Failure : uint8_t {
    None        = 0,
    Busy        = 1, // FOC has been started (reboot first), or already running
    StartFailed = 2, // power stage / current sense init failed, or battery low
    NoCurrent   = 3, // hardly any current at the highest voltage: motor not connected?
    BadReading  = 4, // currents inconsistent (wrong sign, noise): check the current sense
    NoMovement  = 5, // the encoder didn't see the rotor turn: blocked, or encoder fault
    Slipped     = 6, // the rotor didn't follow the field evenly (load, or too little current)
    NoSpeed     = 7, // couldn't reach the Kv test speeds within the voltage limit
    Overcurrent = 8, // over 1.5 x the current limit
    Aborted     = 9, // stopped by command
};

// Starts an identification. Returns false (and sets failure()) if it can't
// start: not built, FOC started since boot, or already running.
bool start();
void abort();
bool running();

// Runs one step; called by motorControlLoop() while running() (in place of
// FOC). The first call switches the power stage on (blocks ~0.3 s, like a
// FOC start).
void update();

Step step();
Failure failure();
uint8_t progress(); // 0-100 while running, 100 when done

void printStatus(Stream &out);

} // namespace MotorId
