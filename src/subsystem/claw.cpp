#include "subsystem/claw.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

#include "rw/motor-control.h"
#include "subsystem/lift.hpp"
#include "subsystem/telemetry.hpp"

Claw::Claw(Piston& piston, pros::Distance& sensor, Lift& lift) : piston(piston), sensor(sensor), lift(lift) {}

void Claw::clawControl() {
  while (true) {
    pros::delay(10);
    update();
  }
}

void Claw::update() {
  std::lock_guard<pros::Mutex> lock(mtx);
  if (mode == IDLE) return;
  uint32_t now = pros::millis();

  if (mode == GRIPPING) {
    if (static_cast<int32_t>(now - gripUntil) < 0) return;
    mode = IDLE;
    // Only if nothing has moved the lift since - a set() or a button press while it waited wins
    if (moveLift && lift.state() == liftWaiting) {
      if (toHeight)
        lift.setHeight(heightAfter);
      else
        lift.set(liftAfter);
    }
    // Up a little after grabbing a matchload
    if (raiseArm && lift.state() == Lift::MATCHLOADING) lift.setHeight(lift.MATCHLOADING_HEIGHT + lift.MATCHLOAD_GRAB_RISE);
    return;
  }

  uint32_t waited = now - startMs;
  bool timedOut = waited >= static_cast<uint32_t>(timeoutMs);
  bool sees = seesPin(now);
  bool reached = atPoint && std::hypot(x_pos - pointX, y_pos - pointY) <= pointTolerance;
  if (sees || reached || (timedOut && closeOnTimeout)) {
    piston.set(false);
    if (sees)
      telemetry.log("CLAW", "autoclose grabbed after %lu ms - %.0f in/s, under %d mm",
                    static_cast<unsigned long>(waited), speedIps, grabAt);
    else if (reached)
      telemetry.log("CLAW", "autoclose closed at (%.1f, %.1f)", pointX, pointY);
    else if (telemetry.autonRunning())
      telemetry.alert("claw autoclose timed out after %d ms - closed anyway", timeoutMs);
    else
      telemetry.log("CLAW", "autoclose timed out after %d ms - closed", timeoutMs);
    // A sees-pin grab in driver raises the arm; autocloseThenLift() / autocloseThenHeight() move the lift either way
    raiseArm = raiseArm && sees;
    if (moveLift || raiseArm) {
      mode = GRIPPING;
      gripUntil = now + gripMs;
    } else {
      mode = IDLE;
    }
  } else if (timedOut) {
    // In an auton that means it missed its pin.  In driver it just means nothing got fed in
    if (telemetry.autonRunning())
      telemetry.alert("claw autoclose timed out after %d ms - left open", timeoutMs);
    else
      telemetry.log("CLAW", "autoclose timed out after %d ms - left open", timeoutMs);
    mode = IDLE;
  }
}

bool Claw::seesPin(uint32_t now) {
  double drive = (getLeftRotationDegree() + getRightRotationDegree()) / 2.0 * wheel_distance_in / 360.0;
  driveIn[samples % SAMPLES] = drive;
  sampleMs[samples % SAMPLES] = now;
  samples++;
  int oldest = samples < SAMPLES ? 0 : samples % SAMPLES;
  double dt = (now - sampleMs[oldest]) / 1000.0;
  speedIps = dt > 0 ? (drive - driveIn[oldest]) / dt : 0;
  if (!std::isfinite(speedIps) || speedIps > maxSpeedIps) speedIps = 0;
  grabAt = speedBased ? std::min(maxGrabMm, grabMm + static_cast<int>(std::max(0.0, speedIps) * 25.4 * leadS))
                      : autoGrabMm;
  return sensor.get() < grabAt;  // PROS_ERR (unplugged) never counts
}

void Claw::start(int timeoutMs, bool closeOnTimeout) {
  piston.set(true);  // open, ready for the pin
  mode = WAITING;
  startMs = pros::millis();
  this->timeoutMs = timeoutMs;
  this->closeOnTimeout = closeOnTimeout;
  speedBased = false;
  raiseArm = false;
  moveLift = false;
  toHeight = false;
  atPoint = false;
  samples = 0;
  speedIps = 0;
}

void Claw::autoclose(int timeoutMs, bool closeOnTimeout) {
  std::lock_guard<pros::Mutex> lock(mtx);
  start(timeoutMs, closeOnTimeout);
}

void Claw::autocloseThenLift(int timeoutMs, Lift::LiftState liftAfter, bool closeOnTimeout) {
  std::lock_guard<pros::Mutex> lock(mtx);
  start(timeoutMs, closeOnTimeout);
  moveLift = true;
  this->liftAfter = liftAfter;
  liftWaiting = lift.state();
}

void Claw::autocloseThenHeight(int timeoutMs, double height, bool closeOnTimeout) {
  std::lock_guard<pros::Mutex> lock(mtx);
  start(timeoutMs, closeOnTimeout);
  moveLift = true;
  toHeight = true;
  heightAfter = height;
  liftWaiting = lift.state();
}

void Claw::autocloseAt(double x, double y, int timeoutMs, double toleranceIn) {
  std::lock_guard<pros::Mutex> lock(mtx);
  start(timeoutMs, true);
  atPoint = true;
  pointX = x;
  pointY = y;
  pointTolerance = toleranceIn;
}

void Claw::driverAutoclose(int timeoutMs) {
  std::lock_guard<pros::Mutex> lock(mtx);
  start(timeoutMs, false);
  speedBased = true;
  raiseArm = true;
}

void Claw::open() {
  std::lock_guard<pros::Mutex> lock(mtx);
  mode = IDLE;
  piston.set(true);
}

void Claw::close() {
  std::lock_guard<pros::Mutex> lock(mtx);
  mode = IDLE;
  piston.set(false);
}

void Claw::toggle() {
  std::lock_guard<pros::Mutex> lock(mtx);
  mode = IDLE;
  piston.set(!piston.get());
}

bool Claw::waiting() {
  std::lock_guard<pros::Mutex> lock(mtx);
  return mode != IDLE;
}
