// The things telemetry watches for that shouldn't happen.  Each one alerts once when it starts (terminal, controller,
// SD card) and logs a line to the SD card when it's over.  The thresholds are in telemetry.hpp (telemetry.limits).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "pros/error.h"
#include "pros/misc.hpp"
#include "rw-config.h"
#include "subsystem/telemetry.hpp"
#include "subsystem/telemetry_checks.hpp"

namespace {

using telemetry_internal::alert;
using telemetry_internal::note;

constexpr int CLEAR_MS = 300;      // a problem has to be gone this long to count as over...
constexpr int COOLDOWN_MS = 3000;  // ...and the same check won't alert again sooner than this

// A condition that has to hold for needMs before it counts, and be gone for CLEAR_MS before it's over.
// Short gaps (under CLEAR_MS) don't reset it, so noisy readings still add up.
struct Watch {
  enum Result { NONE, STARTED, ENDED };
  int onMs = 0;
  int offMs = 0;
  bool firing = false;
  bool everFired = false;
  uint32_t firedMs = 0;
  uint32_t startMs = 0;  // when it started being true

  Result update(bool cond, int needMs, int dt, uint32_t now) {
    if (cond) {
      if (onMs == 0) startMs = now;
      onMs += dt;
      offMs = 0;
      if (!firing && onMs >= needMs && (!everFired || now - firedMs >= COOLDOWN_MS)) {
        firing = true;
        everFired = true;
        firedMs = now;
        return STARTED;
      }
      return NONE;
    }
    offMs += dt;
    if (offMs < CLEAR_MS) return NONE;
    onMs = 0;
    if (!firing) return NONE;
    firing = false;
    return ENDED;
  }
  double seconds(uint32_t now) const { return (now - startMs) / 1000.0; }
};

// How long a reading has stayed within tol of where it was - "hasn't moved for X ms"
struct Anchor {
  double ref = NAN;
  int heldMs = 0;
  int held(double v, double tol, int dt) {
    if (!std::isfinite(v)) {
      ref = NAN;
      heldMs = 0;
    } else if (!std::isfinite(ref) || std::abs(v - ref) > tol) {
      ref = v;
      heldMs = 0;
    } else {
      heldMs += dt;
    }
    return heldMs;
  }
  void reset() {
    ref = NAN;
    heldMs = 0;
  }
};

const Telemetry::Limits& lim() { return telemetry.limits; }

#ifdef RW_SIM_PROS
constexpr bool REAL_SENSORS = false;  // the simulator's lift and arm "sensors" follow their motors - nothing to check
#else
constexpr bool REAL_SENSORS = true;
#endif

bool ok(double v) { return std::isfinite(v) && std::abs(v) < 1e6; }  // PROS_ERR_F is infinity, PROS_ERR is 2^31

double rotationDeg(pros::Rotation& sensor) {
  int32_t raw = sensor.get_position();
  return raw == PROS_ERR ? NAN : raw / 100.0;
}

double median(std::vector<double> v) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  size_t n = v.size();
  return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
}

// ---------------------------------------------------------------------------
// Drive - every motor on a side is geared together and gets the same power, so they should all read about the same
// ---------------------------------------------------------------------------

struct DriveMotor {
  char name[16];
  int port;
  Watch slip, weak, strain;
};
struct Side {
  pros::MotorGroup& motors;
  char letter;
  std::vector<DriveMotor> info;
};
Side driveL{left_chassis, 'L', {}}, driveR{right_chassis, 'R', {}};
Watch driveStalled, vTrackStillWatch, vTrackRevWatch;
Anchor vTrackStill;
double vTrackLastDeg = NAN;

void checkSide(Side& side, int dt, uint32_t now) {
  if (side.info.empty()) {  // first run - the ports come from the motor group
    std::vector<std::int8_t> ports = side.motors.get_port_all();
    for (size_t i = 0; i < ports.size(); i++) {
      DriveMotor m{};
      snprintf(m.name, sizeof(m.name), "drive %c%d", side.letter, static_cast<int>(i) + 1);
      m.port = std::abs(ports[i]);
      side.info.push_back(m);
    }
  }
  size_t n = side.info.size();
  if (n < 2) return;
  std::vector<double> vel(n), amps(n);
  for (size_t i = 0; i < n; i++) {
    vel[i] = side.motors.get_actual_velocity(i);
    double ma = side.motors.get_current_draw(i);
    amps[i] = ok(ma) ? std::abs(ma) : NAN;
    if (!ok(vel[i])) vel[i] = NAN;
  }
  std::vector<double> good;
  for (double v : vel)
    if (std::isfinite(v)) good.push_back(v);
  double med = median(good);

  for (size_t i = 0; i < n; i++) {
    DriveMotor& m = side.info[i];
    // Others' least and most current - so one bad motor doesn't make the good ones look bad too
    double othersMin = INFINITY, othersMax = 0;
    for (size_t j = 0; j < n; j++) {
      if (j == i || !std::isfinite(amps[j])) continue;
      othersMin = std::min(othersMin, amps[j]);
      othersMax = std::max(othersMax, amps[j]);
    }
    bool haveOthers = othersMax > 0 && std::isfinite(othersMin);

    // Spinning at a different speed than motors it's geared to: its shaft or pinion is slipping
    bool slipping = std::isfinite(vel[i]) && std::isfinite(med) && std::abs(med) > 50 &&
                    std::abs(vel[i] - med) > lim().slipRpm;
    if (m.slip.update(slipping, 300, dt, now) == Watch::STARTED)
      alert(true, "%s slipping: %.0f rpm, rest of its side %.0f - loose shaft or pinion? (port %d)", m.name, vel[i],
            med, m.port);

    // Barely any current while the others work hard: it's not helping - overheated, or broken inside
    bool weak = std::isfinite(amps[i]) && haveOthers && othersMin > 1200 && amps[i] < othersMin * 0.25;
    if (m.weak.update(weak, 500, dt, now) == Watch::STARTED)
      alert(true, "%s not pulling: %.0f mA, rest of its side %.0f+ - overheated or broken? (port %d)", m.name,
            amps[i], othersMin, m.port);

    // Much more current than the others for a while: something's rubbing on it
    bool strain = std::isfinite(amps[i]) && haveOthers && amps[i] > 1500 && amps[i] > othersMax * 1.8;
    if (m.strain.update(strain, 1000, dt, now) == Watch::STARTED)
      alert(false, "%s working harder than its side: %.0f mA vs %.0f - something rubbing? (port %d)", m.name,
            amps[i], othersMax, m.port);
  }
}

double sideVoltage(pros::MotorGroup& motors) {
  double mv = motors.get_voltage(0);
  return ok(mv) ? std::abs(mv) : NAN;
}

double sideSpeed(pros::MotorGroup& motors) {
  double fastest = 0;
  for (int i = 0; i < motors.size(); i++) {
    double v = motors.get_actual_velocity(i);
    if (ok(v)) fastest = std::max(fastest, std::abs(v));
  }
  return fastest;
}

void checkDrive(int dt, uint32_t now, char mode) {
  checkSide(driveL, dt, now);
  checkSide(driveR, dt, now);

  // Pushing hard and not going anywhere.  Normal for a moment against a wall, not for long
  double l = sideVoltage(left_chassis), r = sideVoltage(right_chassis);
  double push = std::isfinite(l) && std::isfinite(r) ? (l + r) / 2 : NAN;
  double speed = std::max(sideSpeed(left_chassis), sideSpeed(right_chassis));
  bool stalled = std::isfinite(push) && push > lim().driveStallMv && speed < 15;
  switch (driveStalled.update(stalled, mode == 'A' ? 750 : 2000, dt, now)) {
    case Watch::STARTED:
      alert(false, "drive pushing %.1f V but not moving - stuck on something?", push / 1000.0);
      break;
    case Watch::ENDED:
      telemetry.log("DRIVE", "drive moving again after %.1f s", driveStalled.seconds(now));
      break;
    case Watch::NONE:
      break;
  }

  // Vertical tracking wheel sanity checks while driving straight
  if (REAL_SENSORS && using_vertical_tracker) {
    double vl = left_chassis.get_actual_velocity(0), vr = right_chassis.get_actual_velocity(0);
    double vDeg = rotationDeg(vertical_tracker);
    bool drivingStraight = ok(vl) && ok(vr) && std::abs(vl) > 50 && std::abs(vr) > 50 && (vl > 0) == (vr > 0);
    if (!drivingStraight) vTrackStill.reset();
    bool blind = drivingStraight && vTrackStill.held(vDeg, 2, dt) >= 400;
    if (vTrackStillWatch.update(blind, 0, dt, now) == Watch::STARTED)
      alert(true, "vertical tracker not moving while driving - sensor loose or wheel lifted?");

    double dDeg = std::isfinite(vDeg) && std::isfinite(vTrackLastDeg) ? (vDeg - vTrackLastDeg) : 0;
    bool reversed = drivingStraight && std::abs(dDeg) > 1.0 && ((vl > 0) != (dDeg > 0));
    if (vTrackRevWatch.update(reversed, 300, dt, now) == Watch::STARTED)
      alert(true, "vertical tracker moving opposite to drive - flip its sign in rw-config.cpp");
    vTrackLastDeg = vDeg;
  }
}

// ---------------------------------------------------------------------------
// Lift and arm
// ---------------------------------------------------------------------------

Anchor liftStill, liftSensorStill, armStill;
Watch liftStuck, liftSensor, liftFight, armStuck, armFight;
double liftLastTarget = NAN, armLastTarget = NAN;

// How long the reading has sat still while cond holds.  Starts over when cond drops or the target changes,
// so a lift that sat at one height for a minute doesn't count as stuck the moment it gets a new one
int stillFor(Anchor& a, bool cond, double pos, double tol, double target, double& lastTarget, int dt) {
  if (!(std::abs(target - lastTarget) <= 1)) {
    lastTarget = target;
    a.reset();
  }
  if (!cond) {
    a.reset();
    return 0;
  }
  return a.held(pos, tol, dt);
}

bool hasTarget(Lift::LiftState s) { return s <= Lift::LEVEL_6 || s == Lift::CUSTOM_HEIGHT; }

void checkLift(int dt, uint32_t now) {
  Lift::LiftState s = lift.state();
  double pos = lift.height();
  double sensorPos = rotationDeg(liftRotation);  // the sensor itself - NAN while it's out
  double target = lift.targetHeight();
  double rpm = liftMotors.get_actual_velocity();

  // Far from its height and hasn't moved in liftStuckMs
  bool far = hasTarget(s) && std::isfinite(pos) && std::abs(pos - target) > 2 * lift.waitTolerance;
  bool stuck = stillFor(liftStill, far, pos, 5, target, liftLastTarget, dt) >= lim().liftStuckMs;
  switch (liftStuck.update(stuck, 0, dt, now)) {
    case Watch::STARTED:
      alert(false, "lift stuck at %.0f, %s wants %.0f - %ld mA", pos, Lift::stateName(s), target,
            static_cast<long>(liftMotors.get_current_draw()));
      break;
    case Watch::ENDED:
      telemetry.log("LIFT", "lift unstuck after %.1f s", liftStuck.seconds(now));
      break;
    case Watch::NONE:
      break;
  }

  // The motor turns but the sensor doesn't - everything the lift does goes off the sensor, so this is bad
  bool turning = REAL_SENSORS && s != Lift::HOMING && ok(rpm) && std::abs(rpm) > 30;
  if (!turning) liftSensorStill.reset();
  bool blind = turning && liftSensorStill.held(sensorPos, 3, dt) >= 300;
  if (liftSensor.update(blind, 0, dt, now) == Watch::STARTED)
    alert(true, "lift motor turning (%.0f rpm) but lift rot isn't moving - sensor loose?", rpm);

  // With the second lift motor plugged in, the two should turn the same way
  if (liftMotors.size() >= 2) {
    double v0 = liftMotors.get_actual_velocity(0), v1 = liftMotors.get_actual_velocity(1);
    bool fight = ok(v0) && ok(v1) && std::abs(v0) > 15 && std::abs(v1) > 15 && (v0 > 0) != (v1 > 0);
    if (liftFight.update(fight, 200, dt, now) == Watch::STARTED)
      alert(true, "lift motors turning opposite ways (%.0f, %.0f rpm) - flip the second one's sign in rw-config.cpp",
            v0, v1);
  }
}

void checkArm(int dt, uint32_t now) {
  double pos = lift.armAngle();
  double target = lift.armTarget();

  bool far = std::isfinite(pos) && std::abs(pos - target) > lim().armStuckDeg;
  bool stuck = stillFor(armStill, far, pos, 2, target, armLastTarget, dt) >= lim().liftStuckMs;
  switch (armStuck.update(stuck, 0, dt, now)) {
    case Watch::STARTED:
      alert(false, "arm stuck at %.0f, wants %.0f - %ld mA", pos, target,
            static_cast<long>(pivotMotors.get_current_draw()));
      break;
    case Watch::ENDED:
      telemetry.log("LIFT", "arm unstuck after %.1f s", armStuck.seconds(now));
      break;
    case Watch::NONE:
      break;
  }

  // Both arm motors should turn the same way
  if (pivotMotors.size() >= 2) {
    double v0 = pivotMotors.get_actual_velocity(0), v1 = pivotMotors.get_actual_velocity(1);
    bool fight = ok(v0) && ok(v1) && std::abs(v0) > 15 && std::abs(v1) > 15 && (v0 > 0) != (v1 > 0);
    if (armFight.update(fight, 200, dt, now) == Watch::STARTED)
      alert(true, "arm motors turning opposite ways (%.0f, %.0f rpm) - flip the second one's sign in rw-config.cpp",
            v0, v1);
  }
}

// ---------------------------------------------------------------------------
// Claw - assumes the claw distance sensor rides on the claw, so a held pin stays right in front of it
// ---------------------------------------------------------------------------

bool clawHolding = false;
Watch clawLost;

void checkClaw(int dt, uint32_t now) {
  if (lim().clawLostMm <= 0) return;
  bool closed = !clawPiston.get();
  int32_t raw = clawDistance.get();
  if (!closed || raw == PROS_ERR) {
    clawHolding = false;
    clawLost.update(false, 150, dt, now);
    return;
  }
  if (raw < lim().clawHoldMm) clawHolding = true;
  bool gone = clawHolding && raw > lim().clawLostMm;
  if (clawLost.update(gone, 150, dt, now) == Watch::STARTED) {
    alert(false, "claw dropped its pin - claw dist reads %ld mm with the claw closed", static_cast<long>(raw));
    clawHolding = false;
  }
}

// ---------------------------------------------------------------------------
// Everything else
// ---------------------------------------------------------------------------

Watch battSag, imuCal, controllerLost, compLost;
bool imuSettled = false;  // seen done calibrating since the program started - runPreAutonomous() calibrates it
int imuSettledMs = 0;
bool controllerSeen = false;
bool compSeen = false;

void checkOther(int dt, uint32_t now) {
  double mv = pros::battery::get_voltage();
  bool sag = ok(mv) && mv > 0 && mv < lim().battSagMv;
  switch (battSag.update(sag, 300, dt, now)) {
    case Watch::STARTED:
      alert(false, "battery sagging to %.0f mV (%.0f%%)", mv, static_cast<double>(pros::battery::get_capacity()));
      break;
    case Watch::ENDED:
      telemetry.log("BATT", "battery back over %d mV after %.1f s", lim().battSagMv, battSag.seconds(now));
      break;
    case Watch::NONE:
      break;
  }

  // The IMU recalibrates itself after it loses power or gets a hard hit, and the heading is off after
  bool installed = inertial_sensor.is_installed();
  bool calibrating = installed && inertial_sensor.is_calibrating();
  if (!imuSettled) {
    imuSettledMs = installed && !calibrating ? imuSettledMs + dt : 0;
    imuSettled = imuSettledMs >= 500;
  } else {
    switch (imuCal.update(calibrating, 50, dt, now)) {
      case Watch::STARTED:
        alert(true, "IMU recalibrating - it lost power or got hit, heading is wrong after this");
        break;
      case Watch::ENDED:
        note("DEV", "IMU done recalibrating after %.1f s", imuCal.seconds(now));
        break;
      case Watch::NONE:
        break;
    }
  }

  // Only once it's been connected - running an auton with no controller is fine
  bool connected = controller_1.is_connected() == 1;
  if (connected) controllerSeen = true;
  if (controllerSeen) {
    switch (controllerLost.update(!connected, 250, dt, now)) {
      case Watch::STARTED:
        alert(false, "controller disconnected");
        break;
      case Watch::ENDED:
        note("DEV", "controller back after %.1f s", controllerLost.seconds(now));
        break;
      case Watch::NONE:
        break;
    }
  }

  bool comp = pros::competition::is_connected();
  if (comp) compSeen = true;
  if (compSeen) {
    switch (compLost.update(!comp, 100, dt, now)) {
      case Watch::STARTED:
        alert(false, "competition switch / field cable unplugged");
        break;
      case Watch::ENDED:
        note("DEV", "competition switch back after %.1f s", compLost.seconds(now));
        break;
      case Watch::NONE:
        break;
    }
  }
}

}  // namespace

void telemetry_internal::checksRun(uint32_t now, int dtMs, char mode) {
  static char lastMode = 0;
  if (mode != lastMode) {  // nothing moved while disabled - start the "hasn't moved" timers over
    lastMode = mode;
    for (Anchor* a : {&liftStill, &liftSensorStill, &armStill, &vTrackStill}) a->reset();
  }
  // Disabled, nothing moves no matter what the code asks for - the mechanism checks would all go off
  if (mode != 'X') {
    checkDrive(dtMs, now, mode);
    checkLift(dtMs, now);
    checkArm(dtMs, now);
    checkClaw(dtMs, now);
  }
  checkOther(dtMs, now);
}
