#include "motor_id.h"

#include <Arduino.h>
#include <cmath>

#include "battery.h"
#include "board_settings.h"
#include "cogging.h"
#include "motor_config.h"
#include "motor_control.h"

#if MOTOR_ID

namespace {

// Timing (seconds) and rates. See motor_id.h for what each step does.
constexpr float R_RAMP_V_PER_S   = 2.0f;   // resistance: voltage ramp
constexpr float HOLD_SETTLE_S    = 0.2f;   // then wait, then average
constexpr float HOLD_MEASURE_S   = 0.3f;
// Inductance: high enough that wL isn't small next to R (L comes from
// sqrt(|Z|^2 - R^2), which magnifies errors in |Z| when wL << R), low
// enough for ~10 samples a period. A GM3506 (0.25 mH, 2.8 ohm) gave the
// same L at 1, 2 and 4 kHz within 10 %.
constexpr float INJECT_HZ        = 2000.0f;
constexpr float INJECT_SETTLE_S  = 0.05f;
constexpr float INJECT_MEASURE_S = 0.5f;
constexpr float PP_TURNS         = 3.0f;   // electrical turns each way
constexpr float PP_TURNS_PER_S   = 1.0f;
constexpr float PP_SETTLE_S      = 0.4f;
constexpr float KV_RAMP_V_PER_S  = 1.0f;
constexpr float KV_SETTLE_S      = 1.0f;
constexpr float KV_MEASURE_S     = 0.5f;
constexpr float KV_SPEED_WINDOW_S = 0.02f;
constexpr float KV_GIVE_UP_S     = 2.0f;   // at the voltage limit without reaching the speed
// The stored alignment is kept if the one measured here is within this
// (electrical rad; runs on one motor agree within ~0.05).
constexpr float SAME_ALIGNMENT_RAD = 0.2f;

enum class Seg : uint8_t {
    PowerOn, RampR, HoldHigh, HoldLow, Inject,
    PpSettle, PpForward, PpSettle2, PpBack, PpSettle3,
    KvRamp, KvSettle, KvMeasure, Count
};

MotorId::Step step_ = MotorId::Step::Idle;
MotorId::Failure failure_ = MotorId::Failure::None;
bool active = false;
Seg seg = Seg::PowerOn;
uint32_t segStartUs = 0, lastUs = 0;

float vMax = 0;       // largest d/q voltage used
float iTarget = 0;    // current the resistance step aims for
float iTrip = 0;      // over this: Overcurrent
float ud = 0, uq = 0; // voltages applied
float elAngle = 0;    // electrical angle applied (resistance .. pole pairs)
float filtI = 0;

// Accumulators of the segment running.
uint32_t n = 0;
float sumA = 0, sumB = 0, sumC = 0, sumD = 0;
float speedRefAngle = 0; uint32_t speedRefUs = 0; float speed = 0; // ramp: over KV_SPEED_WINDOW_S
float measAngle = 0; uint32_t measUs = 0;                         // measuring: from its start
uint8_t kvPass = 0;   // 0: low speed, 1: high speed
float kvBemf[2], kvOmega[2]; // per pass: back-EMF voltage, electrical speed

// Results of the last run.
float vHigh = 0, iHigh = 0, vLow = 0, iLow = 0;
float resR = 0, resZ = 0, resL = 0;
float m0 = 0, m1 = 0, ppEstimate = 0;
int pp = 0;
int8_t dir = 0;
float zeroAngle = 0;
float lambda = 0, resKv = 0;
bool alignmentCleared = false, gainsSet = false;

float elapsed(uint32_t now) { return (now - segStartUs) * 1e-6f; }

void next(Seg s) {
    seg = s;
    segStartUs = lastUs = micros();
    n = 0;
    sumA = sumB = sumC = sumD = 0;
}

void stopHardware() {
    motor.setPhaseVoltage(0, 0, 0);
    stopMotorHardware();
    active = false;
}

void fail(MotorId::Failure why) {
    stopHardware();
    failure_ = why;
    step_ = MotorId::Step::Failed;
    MotorId::printStatus(Serial);
}

// Puts the results in the pending settings and reports them.
void finish() {
    stopHardware();
    BoardSettings &p = pendingSettings();
    // Another motor (pole pairs), or the same one with its magnet / encoder
    // moved (another alignment)? Then the stored alignment and the
    // anti-cogging table belong to something else.
    float dz = fabsf(p.zeroElectricAngle - zeroAngle);
    if (dz > _PI) dz = _2PI - dz;
    alignmentCleared = (p.calibrationValid || Cogging::tableValid())
                    && (setPolePairs(p, (uint8_t)pp) || p.sensorDirection != dir || dz > SAME_ALIGNMENT_RAD);
    if (alignmentCleared) {
        p.calibrationValid = false;
        p.sensorDirection = 0;
        p.zeroElectricAngle = 0;
        if (Cogging::tableValid()) Cogging::clear();
    }
    p.polePairs = (uint8_t)pp;
    p.phaseResistance = resR;
    p.phaseInductance = resL;
    p.kv = resKv;
    gainsSet = autoCurrentLoop(p, p.currentP, p.currentI);
    if (gainsSet) applyCurrentLoopSettings(p);
    step_ = MotorId::Step::Done;
    MotorId::printStatus(Serial);
    Serial.println(F("Type `save` to keep it (or `revert`)."));
}

// Average shaft speed (rad/s, in the direction driven) over a short window.
void trackSpeed(uint32_t now) {
    const float dt = (now - speedRefUs) * 1e-6f;
    if (dt < KV_SPEED_WINDOW_S) return;
    const float a = motor.sensor->getAngle();
    speed = dir * (a - speedRefAngle) / dt;
    speedRefAngle = a;
    speedRefUs = now;
}

// One iteration of the segment running; returns the d voltage to apply now
// (ud plus, while measuring the inductance, the injected sine).
float runSegment(uint32_t now, float dt, const DQCurrent_s &c) {
    const float t = elapsed(now);
    switch (seg) {
    case Seg::RampR: {
        filtI += (sqrtf(c.d * c.d + c.q * c.q) - filtI) * min(1.0f, dt / 0.002f);
        if (filtI >= iTarget || ud >= vMax) {
            vHigh = ud;
            next(Seg::HoldHigh);
        } else {
            ud = min(vMax, ud + R_RAMP_V_PER_S * dt);
        }
        break;
    }
    case Seg::HoldHigh:
    case Seg::HoldLow: {
        if (t < HOLD_SETTLE_S) break;
        sumD += c.d;
        n++;
        if (t < HOLD_SETTLE_S + HOLD_MEASURE_S) break;
        const float i = sumD / n;
        if (seg == Seg::HoldHigh) {
            iHigh = i;
            if (fabsf(iHigh) < 0.05f) { fail(MotorId::Failure::NoCurrent); break; }
            if (iHigh < 0) { fail(MotorId::Failure::BadReading); break; }
            vLow = ud = 0.5f * vHigh;
            next(Seg::HoldLow);
            break;
        }
        iLow = i;
        const float di = iHigh - iLow;
        resR = di > 0.02f ? (vHigh - vLow) / di : 0;
        if (!validResistance(resR) || iLow <= 0) { fail(MotorId::Failure::BadReading); break; }
        step_ = MotorId::Step::Inductance;
        next(Seg::Inject);
        break;
    }
    case Seg::Inject: {
        // Both the voltage and the current are summed against sin and cos at
        // the sample times, so the ratio of their amplitudes doesn't depend
        // on how evenly the loop samples. The voltage reaches the motor
        // ~60 us after the command (measured), which shifts the phase but
        // not the amplitude.
        float s, co;
        _sincos(_normalizeAngle(_2PI * INJECT_HZ * t), &s, &co);
        const float va = 0.5f * vLow; // current swing <= va / R = iLow / 2: stays one way
        if (t >= INJECT_SETTLE_S) {
            const float vac = va * s, iac = c.d - iLow;
            sumA += vac * s; sumB += vac * co;
            sumC += iac * s; sumD += iac * co;
            n++;
        }
        if (t < INJECT_SETTLE_S + INJECT_MEASURE_S) return ud + va * s;
        // The PWM holds each command for one sample: the motor gets the
        // sine's amplitude x sinc(pi f / sample rate).
        const float x = _PI * INJECT_HZ * INJECT_MEASURE_S / n;
        const float vAmp = sqrtf(sumA * sumA + sumB * sumB) * _sin(x) / x;
        const float iAmp = sqrtf(sumC * sumC + sumD * sumD);
        if (!(iAmp > 0)) { fail(MotorId::Failure::BadReading); break; }
        resZ = vAmp / iAmp;
        resL = sqrtf(max(0.0f, resZ * resZ - resR * resR)) / (_2PI * INJECT_HZ);
        ud = vHigh; // the pole-pair step drags the rotor with the higher current
        elAngle = 0;
        step_ = MotorId::Step::PolePairs;
        next(Seg::PpSettle);
        break;
    }
    case Seg::PpSettle:
    case Seg::PpSettle2:
    case Seg::PpSettle3: {
        if (t < PP_SETTLE_S) break;
        const float a = motor.sensor->getAngle();
        if (seg == Seg::PpSettle)  { m0 = a; next(Seg::PpForward); break; }
        if (seg == Seg::PpSettle2) { m1 = a; next(Seg::PpBack); break; }
        const float fwd = m1 - m0, back = m1 - a, d = 0.5f * (fwd + back);
        if (fabsf(d) < 0.02f) { fail(MotorId::Failure::NoMovement); break; }
        dir = d > 0 ? 1 : -1;
        ppEstimate = PP_TURNS * _2PI / fabsf(d);
        pp = (int)lroundf(ppEstimate);
        if (!validPolePairs(pp) || fabsf(ppEstimate - pp) > 0.2f || fabsf(fwd - back) > 0.1f * fabsf(d)) {
            fail(MotorId::Failure::Slipped);
            break;
        }
        // As initFOC()'s alignment: the rotor's d axis is at electrical angle 0 now.
        zeroAngle = _normalizeAngle((float)(dir * pp) * motor.sensor->getMechanicalAngle());
        uq = ud = 0;
        kvPass = 0;
        speed = 0;
        speedRefAngle = a;
        speedRefUs = now;
        step_ = MotorId::Step::Kv;
        next(Seg::KvRamp);
        break;
    }
    case Seg::PpForward:
    case Seg::PpBack: {
        const bool fwd = seg == Seg::PpForward;
        const float end = fwd ? PP_TURNS * _2PI : 0.0f;
        elAngle += (fwd ? 1.0f : -1.0f) * _2PI * PP_TURNS_PER_S * dt;
        if (fwd == (elAngle >= end)) {
            elAngle = end;
            next(fwd ? Seg::PpSettle2 : Seg::PpSettle3);
        }
        break;
    }
    case Seg::KvRamp:
        trackSpeed(now);
        if (speed >= (kvPass ? MOTOR_ID_SPEED_HIGH : MOTOR_ID_SPEED_LOW)) next(Seg::KvSettle);
        else if (uq < vMax) uq = min(vMax, uq + KV_RAMP_V_PER_S * dt);
        else if (t > vMax / KV_RAMP_V_PER_S + KV_GIVE_UP_S) fail(MotorId::Failure::NoSpeed);
        break;
    case Seg::KvSettle:
        if (t < KV_SETTLE_S) break;
        next(Seg::KvMeasure);
        measAngle = motor.sensor->getAngle(); // average speed over the whole window
        measUs = now;
        break;
    case Seg::KvMeasure: {
        sumC += c.q;
        sumD += c.d;
        n++;
        if (t < KV_MEASURE_S) break;
        const float a = motor.sensor->getAngle();
        const float we = pp * dir * (a - measAngle) / ((now - measUs) * 1e-6f); // electrical rad/s
        // v_q = R i_q + we L i_d + we lambda (with v_d = 0)
        kvBemf[kvPass] = uq - resR * sumC / n - we * resL * sumD / n;
        kvOmega[kvPass] = we;
        if (kvPass == 0) {
            kvPass = 1;
            speedRefAngle = a;
            speedRefUs = now;
            next(Seg::KvRamp);
            break;
        }
        const float dw = kvOmega[1] - kvOmega[0];
        lambda = dw > 1.0f ? (kvBemf[1] - kvBemf[0]) / dw : 0;
        if (!(lambda > 0)) { fail(MotorId::Failure::BadReading); break; }
        resKv = 1.0f / (_SQRT3 * lambda * pp * _RPM_TO_RADS); // SimpleFOC's KV_rating convention
        if (!validKv(resKv)) resKv = 0;
        finish();
        break;
    }
    default:
        break;
    }
    return ud;
}

} // namespace

namespace MotorId {

bool start() {
    if (active || focRunning()) {
        failure_ = Failure::Busy;
        return false;
    }
    active = true;
    failure_ = Failure::None;
    step_ = Step::Resistance;
    next(Seg::PowerOn);
    Serial.println(F("Motor ID: starting (motor must be free to turn; ~20 s)"));
    return true;
}

void abort() {
    if (active) fail(Failure::Aborted);
}

bool running() { return active; }
Step step() { return step_; }
Failure failure() { return failure_; }

uint8_t progress() {
    if (step_ == Step::Done) return 100;
    if (!active) return 0;
    return (uint8_t)((uint8_t)seg * 100 / (uint8_t)Seg::Count);
}

void update() {
    if (!active) return;
    if (seg == Seg::PowerOn) {
        if (!Battery::startAllowed() || !startMotorHardware()) { fail(Failure::StartFailed); return; }
        const BoardSettings &p = pendingSettings();
        vMax = 0.9f * phaseVoltageLimit() * _1_SQRT3;
        iTarget = min(MOTOR_ID_CURRENT, 0.5f * p.currentLimit);
        iTrip = 1.5f * p.currentLimit;
        ud = uq = elAngle = filtI = 0;
        next(Seg::RampR);
        return;
    }

    const uint32_t now = micros();
    const float dt = (now - lastUs) * 1e-6f;
    lastUs = now;
    motor.sensor->update();

    // Up to the pole pairs the field is turned by elAngle; after that it
    // follows the rotor (encoder + the alignment found), 90 degrees ahead.
    const float el = seg >= Seg::KvRamp
        ? _normalizeAngle((float)(dir * pp) * motor.sensor->getMechanicalAngle() - zeroAngle)
        : _normalizeAngle(elAngle);
    CurrentSense *cs = motor.current_sense;
    const DQCurrent_s c = cs->getDQCurrents(cs->getABCurrents(cs->getPhaseCurrents()), el);
    if (sqrtf(c.d * c.d + c.q * c.q) > iTrip) { fail(Failure::Overcurrent); return; }

    const Step before = step_;
    const float d = runSegment(now, dt, c);
    if (!active) return; // failed or finished
    if (step_ != before) {
        Serial.print(F("Motor ID: step "));
        Serial.println((uint8_t)step_);
    }
    motor.setPhaseVoltage(uq, d, el);
}

void printStatus(Stream &out) {
    out.print(F("Motor ID: "));
    switch (step_) {
        case Step::Idle:   out.println(F("not run since boot (`motor id`)")); return;
        case Step::Failed:
            out.print(F("failed: "));
            switch (failure_) {
                case Failure::Busy:        out.println(F("FOC was started since boot (`reboot` first)")); break;
                case Failure::StartFailed: out.println(F("power stage / current sense start failed, or battery low")); break;
                case Failure::NoCurrent:   out.println(F("no current: motor connected?")); break;
                case Failure::BadReading:  out.println(F("inconsistent readings: current sense?")); break;
                case Failure::NoMovement:  out.println(F("the encoder saw no movement: rotor blocked / encoder?")); break;
                case Failure::Slipped:     out.println(F("the rotor didn't follow the field: load on it?")); break;
                case Failure::NoSpeed:     out.println(F("test speed not reached")); break;
                case Failure::Overcurrent: out.println(F("over 1.5 x the current limit")); break;
                default:                   out.println(F("aborted")); break;
            }
            return;
        case Step::Done:   out.println(F("done")); break;
        default:
            out.print(F("running, step "));
            out.print((uint8_t)step_);
            out.print(F(", "));
            out.print(progress());
            out.println(F(" % (1 R, 2 L, 3 pole pairs, 4 Kv)"));
            return;
    }
    out.print(F("  R ")); out.print(resR, 3);
    out.print(F(" ohm per phase (")); out.print(vLow, 2); out.print(F(" V ")); out.print(iLow, 3);
    out.print(F(" A, ")); out.print(vHigh, 2); out.print(F(" V ")); out.print(iHigh, 3); out.println(F(" A)"));
    out.print(F("  L ")); out.print(resL * 1e3f, 3);
    out.print(F(" mH per phase (|Z| ")); out.print(resZ, 2); out.println(F(" ohm at 2 kHz)"));
    out.print(F("  Pole pairs ")); out.print(pp);
    out.print(F(" (")); out.print(ppEstimate, 2); out.print(F("), sensor direction ")); out.print(dir);
    out.print(F(", zero electric angle ")); out.println(zeroAngle, 4);
    out.print(F("  Kv ")); out.print(resKv, 1);
    out.print(F(" rpm/V, flux linkage ")); out.print(lambda * 1e3f, 3);
    out.print(F(" mWb, torque constant ")); out.print(1.5f * pp * lambda, 4); out.println(F(" N m/A"));
    out.print(F("  Current limit ")); out.print(pendingSettings().currentLimit, 2);
    out.print(F(" A (`set ilimit`); this supply drives at most "));
    out.print(phaseVoltageLimit() * _1_SQRT3 / resR, 2);
    out.println(F(" A through it at standstill"));
    if (gainsSet) {
        out.print(F("  Current loop from R and L: P ")); out.print(pendingSettings().currentP, 3);
        out.print(F(", I ")); out.println(pendingSettings().currentI, 1);
    }
    if (alignmentCleared) out.println(F("  Another motor / alignment: stored alignment and anti-cogging table cleared"));
}

} // namespace MotorId

#else // MOTOR_ID == 0: stubs

namespace MotorId {
bool start() { return false; }
void abort() {}
bool running() { return false; }
void update() {}
Step step() { return Step::Idle; }
Failure failure() { return Failure::None; }
uint8_t progress() { return 0; }
void printStatus(Stream &out) { out.println(F("Motor ID: not in this build (MOTOR_ID=0)")); }
} // namespace MotorId

#endif
