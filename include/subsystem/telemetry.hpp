#pragma once

// Run logger - records everything while you test autons or practice driving, and only speaks up when
// something's wrong.
//
// telemetry.start() in initialize() starts a task that:
//  - every rowMs writes a row to /usd/run_NNNN.csv on the SD card: pose, drive speed and PID error,
//    lift / arm position, target and speed, claw, currents, joysticks, battery, motor temps, IMU jolts and tilt,
//    and how many motors were at their current or heat limit (pushing as hard as they're allowed to)
//  - writes an event line whenever something happens - steps, every auton motion and where it was headed, stops,
//    lift changes, scores, claw, distance resets, and when the code was built (file only - tools/runviewer.py
//    lines them up with the other runs of the same auton, and keeps runs of different code apart)
//  - watches for things that shouldn't happen (telemetry_checks.cpp): a drive motor slipping or not pulling,
//    the drive stalled, the lift or arm stuck or its sensor not following the motor, the two lift motors
//    fighting, the claw dropping its pin, an auton motion stopping far from its target, a device unplugging,
//    a hot motor, battery sag, the IMU recalibrating, the controller dropping out, code stalling
//
// Who sees what:
//   SD card      everything
//   terminal     alerts (marked !!), plus auton / driver start and end and your own event() lines.
//                printAll = true prints everything, like the SD card gets
//   controller   alerts for a few seconds (15 characters at a time), then anything still wrong
//                (unplugged, hot), then "ok".  Line 1 is the run number and battery (or the skills timer -
//                timerStart()), line 2 the lift state.
//                Hardware problems rumble it.
//
// One file per program start, and the number goes up every time.  Write it down next to what happened
// ("run 14: missed the first pin") and look at that file after - tools/runlog.py prints and plots it, and
// lines up the same steps across several auton runs.
//
// Run autons through RUN_AUTON(skillz) in main.cpp so the log has the auton's name.
// In an auton, label what's about to happen.  The log records where the robot was and how long the last step took:
//     telemetry.step("swing to first goal");
// From anywhere:
//     telemetry.event("tried %d times", tries);   // a line in the terminal and the file
//     telemetry.alert("pin not seen");            // a problem - also goes on the controller
//
// No SD card: the terminal and controller still work, and the controller shows NO SD.
class Telemetry {
 public:
  void start();       // once, at the end of initialize()
  void autonStart();  // autonomous() calls these, after it sets the starting pose
  void autonEnd();
  void autonName(const char* name);  // RUN_AUTON() in main.cpp calls this - which auton is running
  void step(const char* name);
  void event(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
  void alert(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
  void log(const char* kind, const char* fmt, ...) __attribute__((format(printf, 3, 4)));  // file only, your own type column
  bool autonRunning();  // between autonStart() and autonEnd() (or the field cutting it off)
  // Stopwatch on controller line 1, in place of the run number and battery: "SKILLS 23.4s" counting up,
  // then "DONE 41.2s" after timerStop() until timerClear().  opcontrol runs it for skills started with DOWN
  void timerStart();
  void timerStop();
  void timerClear();

  int run = -1;            // this program's file number, -1 when there's no SD card
  int rowMs = 50;          // ms between rows in the file
  int flushMs = 1000;      // ms between SD card writes - stopping the program loses at most this much
  bool printAll = false;   // print every event to the terminal, not just alerts and start / end
  bool printRows = false;  // also print a short row to the terminal every printRowsMs, for watching numbers live
  int printRowsMs = 250;
  bool controllerScreen = true;  // false leaves the controller screen alone

  // What counts as abnormal.  These are starting guesses - check what's normal in the log for this robot
  // and set each one just past that.  Change them here or in initialize(), e.g. telemetry.limits.slipRpm = 60;
  struct Limits {
    double hotTemp = 55;       // °C, any motor
    double battLowPct = 70;    // % at auton start
    int battSagMv = 11000;     // battery under this for 300 ms
    double stopErrIn = 2.0;    // auton: a drive / odom motion that comes to rest this far from its target
    double stopErrDeg = 3.0;   // auton: a turn / swing that comes to rest this far off
    double slipRpm = 40;       // a drive motor this far from the rest of its side for 300 ms
    int driveStallMv = 6000;   // drive pushing this hard without moving - 500 ms in auton, 2 s in driver
    int liftStuckMs = 1000;    // lift or arm this long far from its target without moving
    double armStuckDeg = 15;   // the arm this far from its angle counts as far.  The lift uses 2 x lift.waitTolerance
    int clawHoldMm = 100;      // claw distance under this with the claw closed means it's holding a pin...
    int clawLostMm = 200;      // ...and over this for 150 ms, still closed, means it dropped it.  0 turns this check off
    int stallMs = 150;         // robot code that stops this long (a task that never delays, or blocking code)
  } limits;
};

extern Telemetry telemetry;
