#pragma once

// Run logger - records everything while you test autons or practice driving, and only speaks up when something's
// wrong.
//
// telemetry.start() at the end of runPreAutonomous() starts a task that:
//  - every rowMs writes a row to /usd/run_NNNN.csv on the SD card: pose, drive speed, lift / arm position, target
//    and speed, claw, currents, joysticks, battery, motor temps, IMU jolts and tilt, and how many motors were at
//    their current or heat limit
//  - writes an event line whenever something happens - auton start / end, steps, the robot coming to rest in auton,
//    lift changes, scores, claw, and when the code was built
//  - watches for things that shouldn't happen (telemetry_checks.cpp): a drive motor slipping or not pulling, the
//    drive stalled, the lift or arm stuck or its sensor not following the motor, the two lift motors fighting, the
//    claw dropping its pin, a device unplugging, a hot motor, battery sag, the IMU recalibrating, the controller
//    dropping out, code stalling
//
// Who sees what:
//   SD card      everything
//   terminal     alerts (marked !!), plus auton / driver start and end and your own event() lines.
//                printAll = true prints everything, like the SD card gets
//   controller   line 1: the run number and battery - while disabled, the auton picked in the selector instead
//                line 2: the lift state
//                line 3: an alert for a few seconds (15 characters at a time), then anything still wrong
//                (unplugged, hot), then "ok".  Hardware problems rumble it.
//
// One file per program start, and the number goes up every time.  Write it down next to what happened
// ("run 14: missed the first pin") and look at that file after.
//
// In an auton, label what's about to happen.  The log records where the robot was and how long the last step took:
//     telemetry.step("swing to first goal");
// From anywhere:
//     telemetry.event("tried %d times", tries);   // a line in the terminal and the file
//     telemetry.alert("pin not seen");            // a problem - also goes on the controller
//
// No SD card: the terminal and controller still work, and the controller shows NO SD.
class Telemetry {
 public:
  void start();                       // once, at the end of runPreAutonomous()
  void autonStart(const char* name);  // runAutonomous() brackets the auton with these
  void autonEnd();
  void step(const char* name);
  void event(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
  void alert(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
  void log(const char* kind, const char* fmt, ...) __attribute__((format(printf, 3, 4)));  // file only
  bool autonRunning();  // between autonStart() and autonEnd() (or the field cutting it off)

  int run = -1;            // this program's file number, -1 when there's no SD card
  int rowMs = 50;          // ms between rows in the file
  int flushMs = 1000;      // ms between SD card writes - stopping the program loses at most this much
  bool printAll = false;   // print every event to the terminal, not just alerts and start / end
  bool printRows = false;  // also print a short row to the terminal every printRowsMs, for watching numbers live
  int printRowsMs = 250;
  bool controllerScreen = true;  // false leaves the controller screen alone

  // What counts as abnormal.  These are starting guesses - check what's normal in the log for this robot and set
  // each one just past that, e.g. telemetry.limits.slipRpm = 60; in runPreAutonomous()
  struct Limits {
    double hotTemp = 55;       // °C, any motor
    double battLowPct = 70;    // % at auton start
    int battSagMv = 11000;     // battery under this for 300 ms
    double slipRpm = 40;       // a drive motor this far from the rest of its side for 300 ms
    int driveStallMv = 6000;   // drive pushing this hard without moving - 750 ms in auton, 2 s in driver
    int liftStuckMs = 1000;    // lift or arm this long far from its target without moving
    double armStuckDeg = 15;   // the arm this far from its angle counts as far.  The lift uses 2 x lift.waitTolerance
    int clawHoldMm = 100;      // claw distance under this with the claw closed means it's holding a pin...
    int clawLostMm = 200;      // ...and over this for 150 ms, still closed, means it dropped it.  0 turns this off
    int stallMs = 150;         // robot code that stops this long (a task that never delays, or blocking code)
  } limits;
};

extern Telemetry telemetry;
