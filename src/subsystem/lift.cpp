#include "subsystem/lift.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mutex>

#include "pros/error.h"
#include "pros/motors.h"
#include "subsystem/telemetry.hpp"

namespace {
constexpr int FRAME_MS = 10;

bool isPosition(Lift::LiftState s) { return s <= Lift::LEVEL_6; }
bool isLevel(Lift::LiftState s) { return s >= Lift::LEVEL_1 && s <= Lift::LEVEL_6; }
}  // namespace

// ---------------------------------------------------------------------------
// RotationWithBackup
// ---------------------------------------------------------------------------

RotationWithBackup::RotationWithBackup(pros::Rotation& sensor, const char* name, double keepTolerance, double maxJump)
    : sensor(sensor), name(name), keepTolerance(keepTolerance), maxJump(maxJump) {}

void RotationWithBackup::zero(double motorDeg) {
  // Zeroes off the reading instead of reset_position(), which can still read the old count for a frame
  int32_t raw = sensor.get_position();  // centidegrees
  value = 0;
  anchorValue = 0;
  anchorMotor = motorDeg;
  lastMotor = motorDeg;
  steadyFrames = 0;
  out = false;
  if (raw == PROS_ERR) {
    // Nothing to zero against - out from 0, and whatever it reads once it's back carries on from there
    offset = 0;
    lastReading = 0;
    goOut("unplugged at zero");
    return;
  }
  lastReading = raw / 100.0;  // centidegrees -> degrees
  offset = -lastReading;
  isKnown = true;
}

void RotationWithBackup::goOut(const char* why) {
  out = true;
  lostValue = value;
  lostMotor = lastMotor;  // from the last good frame - PROS_ERR_F if the motor was out then too
  outMs = 0;
  steadyFrames = 0;
  isKnown = std::isfinite(lostMotor) && std::isfinite(ratio);
  telemetry.alert("%s %s at %.0f - %s", name, why, lostValue,
                  isKnown ? "going off its motor" : "stopped, it hasn't moved enough to learn its motor");
}

void RotationWithBackup::update(double motorDeg) {
  bool motorOk = std::isfinite(motorDeg);  // PROS_ERR_F is infinity
  int32_t raw = sensor.get_position();     // centidegrees
  bool readingOk = raw != PROS_ERR;
  double reading = raw / 100.0;

  if (!out) {
    if (readingOk && std::abs(reading - lastReading) <= maxJump) {
      lastReading = reading;
      lastMotor = motorDeg;
      value = reading + offset;
      // A motor that read PROS_ERR may have lost its count too, so the ratio starts again from a new anchor
      if (!motorOk) {
        anchorMotor = PROS_ERR_F;
      } else if (!std::isfinite(anchorMotor)) {
        anchorMotor = motorDeg;
        anchorValue = value;
      } else if (std::abs(motorDeg - anchorMotor) >= learnMotorDeg) {
        ratio = (value - anchorValue) / (motorDeg - anchorMotor);
      }
      return;
    }
    goOut(readingOk ? "jumped" : "dropped out");
  }

  // Out - the motor stands in.  A motor that drops out too may come back with a different count, so once it reads
  // PROS_ERR it can't stand in again until the sensor's back
  outMs += FRAME_MS;
  if (!motorOk) {
    lostMotor = PROS_ERR_F;
    anchorMotor = PROS_ERR_F;
  }
  bool estimating = std::isfinite(lostMotor) && std::isfinite(ratio);
  if (estimating) value = lostValue + ratio * (motorDeg - lostMotor);
  isKnown = estimating;

  if (!readingOk) {
    steadyFrames = 0;
    return;
  }
  steadyFrames = steadyFrames > 0 && std::abs(reading - lastReading) <= maxJump ? steadyFrames + 1 : 1;
  lastReading = reading;
  if (steadyFrames < restoreFrames) return;

  // Back.  Within keepTolerance of value, it kept its count and the old offset still fits.  Otherwise it carries on
  // from value: the motor's estimate, or with nothing to go off, the last value it had
  bool keptCount = std::abs(reading + offset - value) <= keepTolerance;
  if (!keptCount) offset = value - reading;
  value = reading + offset;
  if (!estimating) {
    // value didn't follow the motor while it was out, so the old anchor no longer lines up with it
    anchorMotor = motorOk ? motorDeg : PROS_ERR_F;
    anchorValue = value;
  }
  lastMotor = motorDeg;
  isKnown = true;
  out = false;
  const char* how = keptCount    ? "kept its count, at"
                    : estimating ? "restored from its motor to"
                                 : "carried on from its last value,";
  telemetry.event("%s back after %d ms - %s %.0f", name, outMs, how, value.load());
}

// ---------------------------------------------------------------------------
// MotorGroupAngle
// ---------------------------------------------------------------------------

MotorGroupAngle::MotorGroupAngle(pros::MotorGroup& motors, const char* name)
    : motors(motors), name(name) {}

void MotorGroupAngle::zero(double degPerMotorDeg) {
  int n = motors.size();
  offsets.assign(n, 0.0);
  present.assign(n, false);
  value = 0;
  int good = 0;
  for (int i = 0; i < n; i++) {
    double raw = motors.get_position(i);
    if (std::isfinite(raw)) {
      offsets[i] = -raw * degPerMotorDeg;
      present[i] = true;
      good++;
    }
  }
  isKnown = good > 0;
  if (!isKnown) telemetry.alert("%s unplugged at zero - arm stopped", name);
}

void MotorGroupAngle::update(double degPerMotorDeg) {
  int n = motors.size();
  if (static_cast<int>(offsets.size()) != n) {
    zero(degPerMotorDeg);
    return;
  }
  double cur = value.load();
  double sum = 0;
  int good = 0;
  for (int i = 0; i < n; i++) {
    double raw = motors.get_position(i);
    if (std::isfinite(raw)) {
      double scaled = raw * degPerMotorDeg;
      if (!present[i]) {
        // Re-anchor a motor that came back so it continues smoothly from the current angle
        offsets[i] = cur - scaled;
        present[i] = true;
      }
      sum += scaled + offsets[i];
      good++;
    } else {
      present[i] = false;
    }
  }
  if (good > 0) {
    value = sum / good;
    isKnown = true;
  } else {
    if (isKnown) telemetry.alert("%s encoders all dropped out at %.0f - arm stopped", name, cur);
    isKnown = false;
  }
}

// ---------------------------------------------------------------------------
// Lift - the lift task
// ---------------------------------------------------------------------------

Lift::Lift(pros::MotorGroup& liftMotors, pros::Rotation& liftRotation, pros::MotorGroup& pivotMotors, Piston& claw,
           Piston& clawPivot)
    : liftMotors(liftMotors),
      pivotMotors(pivotMotors),
      claw(claw),
      clawPivot(clawPivot),
      // The lift moves well under 200 degrees in 10 ms - it peaks ~3400 deg/s
      liftSensor(liftRotation, "lift rot", 15, 200),
      armSensor(pivotMotors, "arm") {}

void Lift::liftControl() {
  {
    std::lock_guard<pros::Mutex> lock(mtx);
    liftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);  // _all - set_brake_mode() only sets the first motor
    pivotMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    pivotMotors.set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES);
    liftSensor.zero(liftMotors.get_position());  // the lift starts at ZERO_HEIGHT
    armSensor.zero(armDegPerMotorDeg);           // the arm's angles count from where it starts
  }
  while (true) {
    pros::delay(FRAME_MS);
    update();
  }
}

void Lift::update() {
  std::lock_guard<pros::Mutex> lock(mtx);
  frame++;
  liftSensor.update(liftMotors.get_position());
  armSensor.update(armDegPerMotorDeg);

  // A motor unplugged when the brake mode is set never gets it - keep setting it, so a motor plugged in after
  // startup holds too (and keeps degree encoder units)
  if (frame % 50 == 0) {
    setBrakes(liftState == COAST);
    pivotMotors.set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES);
  }

  // Raw only lasts while raw() keeps getting called - the driver task stopping mid-press lets go
  if ((liftState == RAW_UP || liftState == RAW_DOWN) && pros::millis() - rawMs > static_cast<uint32_t>(rawTimeoutMs))
    transition(RAW_HOLD);
  if (liftState == SCORE) advanceScore(liftSensor.get());
  if (liftState == HOMING) advanceHoming();
  if (armHomingActive) advanceArmHoming();  // before reading the arm - it may have zeroed it

  const double position = liftSensor.get();  // after advanceHoming(), which may have zeroed it
  const double arm = armSensor.get();
  const LiftState state = liftState;

  // Where the lift and arm aim.  pivotTarget is kept between frames: states that don't set it hold the last angle
  double target = position;  // raw states and HOMING get no P power
  bool matchloadPush = false;
  switch (state) {
    case ZERO:
      target = ZERO_HEIGHT;
      break;
    case MATCHLOADING:
      target = MATCHLOADING_HEIGHT + matchloadAbove;
      if (driverSwing || position < MATCHLOADING_PIVOT_HEIGHT) {
        pivotTarget = FRONT_ANGLE;
      }
      if (armPushDown) {
        if (armPushPhase == ARM_PART_DOWN && arm <= armPartAngle + pivotWaitTolerance) armPushPhase = ARM_WAIT_LIFT;
        if (armPushPhase == ARM_WAIT_LIFT && std::abs(position - target) <= waitTolerance) armPushPhase = ARM_PUSHING;
        if (armPushPhase != ARM_PUSHING) pivotTarget = armPartAngle;
      }
      break;
    case FLOORPIN:
      target = FLOORPIN_HEIGHT;
      pivotTarget = FLOORPIN_ANGLE;
      break;
    case LOADING: {
      const LevelPose& p = levelPose(back ? LEVEL_2 : LEVEL_1, back);
      target = p.height;
      pivotTarget = p.armAngle;
      break;
    }
    case LEVEL_1:
    case LEVEL_2:
    case LEVEL_3:
    case LEVEL_4:
    case LEVEL_5:
    case LEVEL_6: {
      const LevelPose& p = levelPose(state, back);
      target = p.height;
      pivotTarget = p.armAngle;
      break;
    }
    case SCORE:
      target = scorePhase == RAISING ? scoreBottom + scoreRise : scoreLow();
      break;
    case CUSTOM_HEIGHT:
      target = customHeight;
      break;
    case RAW_UP:
    case RAW_DOWN:
    case RAW_HOLD:
    case HOMING:
    case COAST:
      break;
  }
  scoringAngleHold = false;
  if (pivotManual) pivotTarget = pivotManualTarget;
  matchloadPush = matchloadPush && !pivotManual;

  // Lift power
  int power = target > position ? std::clamp(static_cast<int>(kP * (target - position)), -speed, speed)
                                : std::clamp(static_cast<int>(kP * (target - position)), -lowerSpeed, lowerSpeed);
  if (state == SCORE) {
    power = std::max(power, -scoreDropSpeed);
    // From the back, the lift keeps going down while the claw lets go instead of stopping at scoreLow
    if (scorePhase == RELEASING && backScoring()) power = -scoreDropSpeed;
  }
  if (state == RAW_UP) power = rawSpeed;
  if (state == RAW_DOWN) power = -rawSpeed;
  if (state == RAW_HOLD) power = 0;  // the HOLD brake keeps it where it stopped
  if (position >= MAX_POSITION && power > 0) power = 0;
  if (position <= MIN_POSITION && power < 0) power = 0;
  if (!liftSensor.known()) power = 0;       // every number above is a guess - stop and let the brake hold
  if (state == HOMING) power = -homeSpeed;  // goes off current, not height - past MIN_POSITION and with no sensor

  // Arm power.  Back scoring uses pivotLoadedKP - the arm's carrying the pin over to the back
  double armKP = backScoring() ? pivotLoadedKP : pivotKP;
  int pivotPower = std::clamp(static_cast<int>(armKP * (pivotTarget - arm)), -pivotSpeed, pivotSpeed);
  if (arm >= PIVOT_MAX_ANGLE && pivotPower > 0) pivotPower = 0;
  if (arm <= PIVOT_MIN_ANGLE && pivotPower < 0) pivotPower = 0;

  // MATCHLOADING: raw power to FRONT_ANGLE, a push into the hardstop once it lands, then P holds.  After the limit
  // check so PIVOT_MAX_ANGLE can't cut the push off
  if (matchloadPush) {
    double pushTolerance = matchloadPushTolerance;
    if (driverSwing) {
      pushTolerance = driverPushTightLeft > 0 ? driverPushTightTolerance : driverPushLooseTolerance;
      if (driverPushTightLeft > 0) driverPushTightLeft -= FRAME_MS;
    }
    bool landed = arm > FRONT_ANGLE - pushTolerance;  // past it counts too - that's the hardstop
    if (!landed) {
      matchloadHolding = false;  // not there yet, or knocked off - push it in
      matchloadPushLeft = matchloadPushTime;
    } else if (!matchloadHolding) {
      matchloadPushLeft -= FRAME_MS;
      if (matchloadPushLeft <= 0) matchloadHolding = true;
    }
    if (!matchloadHolding) pivotPower = driverSwing && !landed ? matchloadSwingPower : matchloadPushPower;
  } else {
    matchloadHolding = false;  // the next swing pushes from the start
    matchloadPushLeft = matchloadPushTime;
  }
  // matchloadDriver(above, true), once the lift's down: the arm keeps pushing down - past FRONT_ANGLE, until
  // PIVOT_MIN_ANGLE
  if (state == MATCHLOADING && armPushDown && armPushPhase == ARM_PUSHING && !pivotManual)
    pivotPower = arm > PIVOT_MIN_ANGLE ? -matchloadArmPushPower : 0;
  // After the limits - homing starts outside them, counting from wherever the arm was at startup
  if (armHomingActive) pivotPower = -armHomePower;
  if (armStopped) pivotPower = 0;
  if (!armSensor.known()) pivotPower = 0;
  if (state == COAST) power = pivotPower = 0;  // the COAST brake lets both fall

  liftMotors.move(power);
  pivotMotors.move(pivotPower);

  if (frame % 10 == 0)
    printf("Lift %s %c%c  height %.0f / %.0f  arm %.1f / %.1f\n", stateName(state), back ? 'B' : 'F',
           isTop() ? 'U' : 'D', position, target, arm, armTargetLocked());
}

void Lift::advanceScore(double position) {
  scoreTime += FRAME_MS;
  switch (scorePhase) {
    case DROPPING:
      if (position <= scoreLow() + scoreTolerance || scoreTime >= scoreMoveTimeout) {
        scoreTime = 0;
        scoreBottom = position;
        if (claw.get()) {
          scorePhase = RAISING;  // already open - nothing to wait for
        } else {
          claw.set(true);
          scorePhase = RELEASING;
        }
      }
      break;
    case RELEASING:
      // Give the claw time to let go before pulling away
      if (scoreTime >= scoreReleaseTime) {
        scorePhase = RAISING;
        scoreBottom = position;  // the rise starts from where it let go
        scoreTime = 0;
      }
      break;
    case RAISING:
      // Done - hold right there, since going back to a level would just drop it to that height again
      if (position >= scoreBottom + scoreRise - scoreTolerance || scoreTime >= scoreMoveTimeout) transition(RAW_HOLD);
      break;
  }
  // driverScore(): it's let go, so all the way down instead of up
  if (liftState == SCORE && scoreToZero && scorePhase == RAISING) transition(ZERO);
}

void Lift::advanceHoming() {
  homeTime += FRAME_MS;
  int current = std::abs(liftMotors.get_current_draw());  // mA - the first motor only
  // The current reads 0 before the motor starts and spikes while it speeds up - don't look at it until that's over
  if (homeTime > homeIgnoreTime) {
    if (current < homeLooseCurrent) homeLoose = true;  // the string's loose - a jump from here means it's lifting
    loadedTime = homeLoose && current > homeLoadedCurrent ? loadedTime + FRAME_MS : 0;
  }
  if (homeTime % 50 == 0) printf("homing current %d mA  loose %d  loaded %d ms\n", current, homeLoose, loadedTime);

  if (loadedTime >= homeLoadedTime) {
    telemetry.log("LIFT", "homed after %d ms", homeTime);
    liftSensor.zero(liftMotors.get_position());
    transition(ZERO);
  } else if (homeTime >= homeTimeout) {
    telemetry.alert("lift homing gave up after %d ms - never felt the bottom, not zeroed", homeTime);
    transition(RAW_HOLD);
  }
}

void Lift::advanceArmHoming() {
  armHomeTime += FRAME_MS;
  if (!armSensor.known()) {
    telemetry.alert("arm homing stopped - the arm motors dropped out, not zeroed");
    armHomingActive = false;
    armStopped = true;
    return;
  }
  double arm = armSensor.get();
  double speed = std::abs(arm - armHomeLast) * 1000.0 / FRAME_MS;  // degrees/s
  armHomeLast = arm;
  armStillTime = armHomeTime > armHomeIgnoreTime && speed < armHomeStallSpeed ? armStillTime + FRAME_MS : 0;

  if (armStillTime >= armHomeStallTime) {
    armSensor.zero(armDegPerMotorDeg);
    pivotTarget = 0;  // hold at the stop until a state picks an angle
    telemetry.log("LIFT", "arm homed after %d ms", armHomeTime);
    armHomingActive = false;
  } else if (armHomeTime >= armHomeTimeout) {
    // Its angles still count from wherever it started, so no angle means anything yet - stop it there
    telemetry.alert("arm homing gave up after %d ms - never stalled, not zeroed", armHomeTime);
    armHomingActive = false;
    armStopped = true;
  }
}

// ---------------------------------------------------------------------------
// Lift - commands
// ---------------------------------------------------------------------------

void Lift::setBrakes(bool coasting) {
  pros::motor_brake_mode_e_t mode = coasting ? pros::E_MOTOR_BRAKE_COAST : pros::E_MOTOR_BRAKE_HOLD;
  liftMotors.set_brake_mode_all(mode);
  pivotMotors.set_brake_mode_all(mode);
}

void Lift::transition(LiftState next) {
  if ((liftState == COAST) != (next == COAST)) setBrakes(next == COAST);
  armStopped = false;  // a new command - the arm moves again
  if (isPosition(next)) {
    lastLevel = next;
    if (next == ZERO || next == MATCHLOADING) {
      back = false;
      top = false;
    } else if (next == LOADING) {
      clawPivot.set(levelPose(back ? LEVEL_2 : LEVEL_1, back).clawPivot);
    } else if (isLevel(next)) {
      if (back && next < LEVEL_2) next = LEVEL_2;  // back has no LEVEL_1; LEVEL_2 is lowest
      lastLevel = next;
      top = next >= LEVEL_3;
      clawPivot.set(levelPose(next, back).clawPivot);
    }
  }
  pivotManual = false;       // the new state picks the arm angle again
  matchloadHolding = false;  // MATCHLOADING again pushes the arm in again, even if it's already there
  matchloadPushLeft = matchloadPushTime;
  driverSwing = false;
  armPushDown = false;
  matchloadAbove = 0;
  liftState = next;
}

void Lift::set(LiftState state) {
  std::lock_guard<pros::Mutex> lock(mtx);
  transition(state);
}

void Lift::setLevel(LiftState level, bool back, bool top) {
  (void)top;
  std::lock_guard<pros::Mutex> lock(mtx);
  this->back = back;
  transition(level);
}

void Lift::setHeight(double height) {
  std::lock_guard<pros::Mutex> lock(mtx);
  transition(CUSTOM_HEIGHT);
  customHeight = std::clamp(height, MIN_POSITION, MAX_POSITION);
}

void Lift::setPivot(double angle) {
  std::lock_guard<pros::Mutex> lock(mtx);
  if (liftState == COAST) transition(RAW_HOLD);  // the lift holds where it fell, the arm goes to angle
  armStopped = false;
  pivotManualTarget = angle;
  pivotManual = true;
}

void Lift::raw(int direction) {
  std::lock_guard<pros::Mutex> lock(mtx);
  if (direction == 0) {
    if (liftState == RAW_UP || liftState == RAW_DOWN) transition(RAW_HOLD);
    return;
  }
  rawMs = pros::millis();
  LiftState want = direction > 0 ? RAW_UP : RAW_DOWN;
  if (liftState != want) transition(want);
}

void Lift::levelUp() {
  std::lock_guard<pros::Mutex> lock(mtx);
  // ZERO / LOADING are already at LEVEL_1 (bottom), so first L1 press steps directly to LEVEL_2.
  bool atBottom = (liftState == RAW_HOLD || liftState == RAW_DOWN || liftState == RAW_UP) &&
                  liftSensor.get() <= MATCHLOADING_HEIGHT + 50;
  LiftState current = atBottom ? ZERO : lastLevel.load();
  if (!isLevel(current)) {
    transition(LEVEL_2);
    return;
  }
  if (current >= LEVEL_6) return;
  transition(static_cast<LiftState>(current + 1));
}

void Lift::levelDown() {
  std::lock_guard<pros::Mutex> lock(mtx);
  LiftState minLevel = back ? LEVEL_2 : LEVEL_1;
  LiftState current = lastLevel.load();
  if (!isLevel(current)) {
    transition(minLevel);
    return;
  }
  if (current <= minLevel) return;
  transition(static_cast<LiftState>(current - 1));
}

void Lift::toggleFrontBack() {
  std::lock_guard<pros::Mutex> lock(mtx);
  if (liftState == HOMING || liftState == SCORE) return;  // don't cut either one short
  back = !back;
  LiftState minLevel = back ? LEVEL_2 : LEVEL_1;
  if (isLevel(liftState)) {
    LiftState target = lastLevel.load();
    transition(target < minLevel ? minLevel : target);
  } else if (liftState == ZERO || liftState == LOADING) {
    // At bottom: Front L1 -> Back L2, Back L2 -> Front L1
    transition(minLevel);
  } else {
    clawPivot.set(levelPose(minLevel, back).clawPivot);
  }
}

void Lift::toggleTopBottom() {
  std::lock_guard<pros::Mutex> lock(mtx);
  if (liftState == HOMING || liftState == SCORE) return;
  transition(isTop() ? LEVEL_1 : LEVEL_3);
}

void Lift::coast() {
  std::lock_guard<pros::Mutex> lock(mtx);
  armHomingActive = false;  // an unpowered arm would look stalled anywhere
  transition(COAST);
}

void Lift::homeArm() {
  std::lock_guard<pros::Mutex> lock(mtx);
  if (armHomingActive) return;  // calling it again shouldn't restart it
  armHomeTime = 0;
  armStillTime = 0;
  armHomeLast = armSensor.get();
  armStopped = false;
  armHomingActive = true;
}

void Lift::home() {
  std::lock_guard<pros::Mutex> lock(mtx);
  if (liftState == HOMING) return;  // holding the button shouldn't restart it
  homeTime = 0;
  homeLoose = false;
  loadedTime = 0;
  transition(HOMING);
}

void Lift::score() { startScore(false); }

void Lift::driverScore() { startScore(true); }

void Lift::startScore(bool toZero) {
  std::lock_guard<pros::Mutex> lock(mtx);
  if (liftState == SCORE || liftState == HOMING) return;  // don't stack drops or cut homing short
  // At zero there's no room to drop - just open the claw
  if (targetHeightLocked() <= ZERO_HEIGHT + scoreTolerance) {
    claw.set(true);
    return;
  }
  scoreStart = liftSensor.get();
  scorePhase = DROPPING;
  scoreTime = 0;
  scoreToZero = toZero;
  transition(SCORE);
}

void Lift::matchloadDriver(double above, bool pushArm) {
  std::lock_guard<pros::Mutex> lock(mtx);
  transition(MATCHLOADING);
  matchloadAbove = above;
  driverSwing = true;
  armPushDown = pushArm;
  if (pushArm) {
    // Already at or past FRONT_ANGLE (B pressed again): it waits for the lift where it is - never back up
    double from = armSensor.get();
    bool above = from > FRONT_ANGLE;
    armPartAngle = above ? FRONT_ANGLE + (1 - matchloadArmPartDown) * (from - FRONT_ANGLE) : from;
    armPushPhase = above ? ARM_PART_DOWN : ARM_WAIT_LIFT;
  }
  driverPushTightLeft = driverPushTightTime;  // every press gets the tight tolerance again
}

bool Lift::atMatchload(double above) {
  std::lock_guard<pros::Mutex> lock(mtx);
  return liftState == MATCHLOADING && matchloadAbove == above;
}

bool Lift::waitUntilCompletion(int timeout, bool waitForArm) {
  // Two frames, so the lift task has run since the last command and the arm's target is the new state's
  pros::delay(2 * FRAME_MS);
  for (int waited = 2 * FRAME_MS;; waited += FRAME_MS) {
    {
      std::lock_guard<pros::Mutex> lock(mtx);
      double position = liftSensor.get();
      double arm = armSensor.get();
      double armAim = armTargetLocked();
      bool running = liftState == SCORE || liftState == HOMING || (waitForArm && (scoringAngleHold || armHomingActive));
      bool liftThere = std::abs(position - targetHeightLocked()) <= waitTolerance;
      bool armThere = !waitForArm || std::abs(arm - armAim) <= pivotWaitTolerance;
      if (!running && liftThere && armThere) return true;
      if (waited >= timeout) {
        telemetry.alert("lift wait timed out after %d ms - lift %.0f (wants %.0f)  arm %.0f (wants %.0f)  %s", waited,
                        position, targetHeightLocked(), arm, armAim, stateName(liftState));
        return false;
      }
    }
    pros::delay(FRAME_MS);
  }
}

// ---------------------------------------------------------------------------
// Lift - reads
// ---------------------------------------------------------------------------

double Lift::targetHeight() {
  std::lock_guard<pros::Mutex> lock(mtx);
  return targetHeightLocked();
}

double Lift::armTarget() {
  std::lock_guard<pros::Mutex> lock(mtx);
  return armTargetLocked();
}

const Lift::LevelPose& Lift::levelPose(LiftState level, bool isBack) const {
  int idx = std::clamp(static_cast<int>(level) - static_cast<int>(LEVEL_1), 0, 5);
  return isBack ? backLevels[idx] : frontLevels[idx];
}

double Lift::targetHeightLocked() const {
  LiftState state = liftState;
  if (state == MATCHLOADING) return MATCHLOADING_HEIGHT + matchloadAbove;
  if (isPosition(state)) return levelHeight(state, back);
  if (state == CUSTOM_HEIGHT) return customHeight;
  return liftSensor.get();
}

double Lift::armTargetLocked() const {
  return std::clamp(pivotManual ? pivotManualTarget : pivotTarget, PIVOT_MIN_ANGLE, PIVOT_MAX_ANGLE);
}

double Lift::scoreLow() const {
  // Never under ZERO_HEIGHT - lower than the lift can go, DROPPING would sit out scoreMoveTimeout before letting go
  return std::max(scoreStart - (scoreToZero ? driverScoreDrop : scoreDrop), ZERO_HEIGHT);
}

bool Lift::backScoring() const {
  return back.load();
}

double Lift::levelHeight(LiftState level, bool isBack) const {
  if (isLevel(level)) return levelPose(level, isBack).height;
  switch (level) {
    case MATCHLOADING:
      return MATCHLOADING_HEIGHT;
    case FLOORPIN:
      return FLOORPIN_HEIGHT;
    case LOADING:
      return levelPose(isBack ? LEVEL_2 : LEVEL_1, isBack).height;
    default:
      return ZERO_HEIGHT;
  }
}

// No default - the compiler warns here if a state gets added without a name
const char* Lift::stateName(LiftState state) {
  switch (state) {
    case ZERO:
      return "ZERO";
    case MATCHLOADING:
      return "MATCHLOADING";
    case FLOORPIN:
      return "FLOORPIN";
    case LOADING:
      return "LOADING";
    case LEVEL_1:
      return "LEVEL_1";
    case LEVEL_2:
      return "LEVEL_2";
    case LEVEL_3:
      return "LEVEL_3";
    case LEVEL_4:
      return "LEVEL_4";
    case LEVEL_5:
      return "LEVEL_5";
    case LEVEL_6:
      return "LEVEL_6";
    case RAW_UP:
      return "RAW_UP";
    case RAW_DOWN:
      return "RAW_DOWN";
    case RAW_HOLD:
      return "RAW_HOLD";
    case HOMING:
      return "HOMING";
    case SCORE:
      return "SCORE";
    case CUSTOM_HEIGHT:
      return "CUSTOM_HEIGHT";
    case COAST:
      return "COAST";
  }
  return "?";
}
