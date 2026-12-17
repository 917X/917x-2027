#pragma once
#include <cstdint>

#include "pros/distance.hpp"
#include "pros/rtos.hpp"
#include "subsystem/lift.hpp"
#include "subsystem/piston.hpp"

// The claw and its autoclose.  An autoclose opens the claw, then the claw task closes it as soon as the distance
// sensor reads under the grab distance - or on the fallback (a timeout, or reaching a point).  Every command returns
// right away, so drive motions and the lift keep running while it waits.  Any command cancels the wait before it.
//
//   claw.autoclose(800);                          close on a pin, or after 800 ms
//   claw.autoclose(800, false);                   same, but a timeout leaves it open
//   claw.autocloseThenLift(5000, Lift::LEVEL_1);  then the lift goes to LEVEL_1, if it hasn't been moved meanwhile
//   claw.autocloseThenHeight(4000, 1400);         then the lift goes to height 1400 like lift.setHeight(), same rule
//   claw.autocloseAt(24, -24, 15000);             close on a pin, within 1 in of (24, -24), or after 15 s
//   claw.driverAutoclose(5000);                   driver: speed-based grab distance, raises the arm out of the loader
//
// Grab distance.  Autons close under autoGrabMm whatever the speed.  The driver's autoclose closes further out the
// faster the robot drives in, since the pin keeps coming while the sensor catches up and the piston shuts:
// grabMm + (how far the robot drives in leadS).  Measured with claw_speed_test() (runs 338-345, 19 trials at
// 8-46 in/s): a pin either reaches the back of the claw (16-18 mm) before the jaws clamp - a good hold - or gets
// clamped by the tips (40+ mm) and often knocked over.  The close distance where good turns into early is a straight
// line, 55 mm + 2.54 mm per in/s.  This sits 15 mm under it, since the sensor only sends a new reading every 20-40 ms:
//   stopped -> 40 mm   10 in/s -> 65 mm   20 in/s -> 90 mm   30 in/s -> 116 mm   40 in/s -> 141 mm
// Pins pushed over before the claw shuts: too late, raise grabMm.  Clamped by the tips: too early, lower it (or lower
// leadS if that only happens at speed).
class Claw {
 public:
  Claw(Piston& piston, pros::Distance& sensor, Lift& lift);

  void clawControl();  // the claw task - never returns

  void open();
  void close();
  void toggle();
  bool isOpen() const { return piston.get(); }

  void autoclose(int timeoutMs, bool closeOnTimeout = true);
  void autocloseThenLift(int timeoutMs, Lift::LiftState liftAfter, bool closeOnTimeout = true);
  void autocloseThenHeight(int timeoutMs, double height, bool closeOnTimeout = true);
  void autocloseAt(double x, double y, int timeoutMs, double toleranceIn = 1.0);
  void driverAutoclose(int timeoutMs);
  bool waiting();

  int autoGrabMm = 60;  // autons
  int grabMm = 40;      // driver, stopped
  double leadS = 0.100;
  int maxGrabMm = 280;  // with nothing close the sensor reads 330-400 mm at MATCHLOADING height (the floor)
  int gripMs = 100;     // after closing, before the lift or arm moves
  double maxSpeedIps = 70;  // faster than the drive can go (65 in/s) is a bad read from an unplugged motor

 private:
  enum Mode { IDLE, WAITING, GRIPPING };
  void update();  // one 10 ms frame of the claw task
  void start(int timeoutMs, bool closeOnTimeout);  // opens the claw and starts a wait - lock held
  bool seesPin(uint32_t now);

  Piston& piston;
  pros::Distance& sensor;
  Lift& lift;
  pros::Mutex mtx;

  Mode mode = IDLE;
  uint32_t startMs = 0;
  int timeoutMs = 0;
  bool closeOnTimeout = true;
  bool speedBased = false;   // driverAutoclose()
  bool raiseArm = false;     // driverAutoclose(): after a grab at MATCHLOADING, the arm goes to AUTOSCORE_LIFT
  bool moveLift = false;     // autocloseThenLift() / autocloseThenHeight()
  bool toHeight = false;     // autocloseThenHeight(): the lift goes to heightAfter instead of liftAfter
  double heightAfter = 0;
  Lift::LiftState liftAfter = Lift::ZERO;
  Lift::LiftState liftWaiting = Lift::ZERO;  // the lift's state when it started - it only moves if it's still there
  bool atPoint = false;      // autocloseAt()
  double pointX = 0, pointY = 0, pointTolerance = 0;
  uint32_t gripUntil = 0;

  // Drive speed over the last 50 ms, from the drive encoders (the average of both sides, so turning in place counts
  // as stopped).  Backing up counts as stopped too
  static constexpr int SAMPLES = 6;
  double driveIn[SAMPLES] = {};
  uint32_t sampleMs[SAMPLES] = {};
  int samples = 0;
  double speedIps = 0;
  int grabAt = 0;  // the grab distance this frame
};
