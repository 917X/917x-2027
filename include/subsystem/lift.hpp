#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>

#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "subsystem/piston.hpp"

// A rotation sensor with its motor's encoder as a backup.  A sensor that loses power for a moment (a loose cable,
// static) reads PROS_ERR while it's gone and comes back counting from somewhere else.  While the sensor works, this
// learns how far it turns per motor degree.  While it's out (PROS_ERR, or a jump further in one frame than the
// mechanism can move), the motor stands in.  Once it has read steadily for restoreFrames, an offset puts it back on
// the value the motor tracked - or, with no ratio learned yet or the motor out too, on the last value it had.
class RotationWithBackup {
 public:
  // keepTolerance: back from a dropout within this of the motor's value means it kept its count - the offset stays.
  // maxJump: a reading that moves more than this in one frame is the sensor resetting, not the mechanism moving.
  // simScale: simulator only, which has no mechanism sensors - sensor degrees per motor degree there
  RotationWithBackup(pros::Rotation& sensor, const char* name, double keepTolerance, double maxJump, double simScale);
  void zero(double motorDeg);             // where the sensor reads now becomes 0.  motorDeg: the motor's position now
  void update(double motorDeg);           // once per frame.  motorDeg is PROS_ERR_F when the motor's unplugged
  double get() const { return value; }    // degrees from where zero() was called
  bool known() const { return isKnown; }  // false: the sensor's out and the motor can't stand in - don't drive off get()

 private:
  void goOut(const char* why);
  int32_t read(double motorDeg);  // the sensor, in centidegrees.  PROS_ERR when it's out

  static constexpr double learnMotorDeg = 180;  // the motor turns this far from the anchor before the ratio is used
  static constexpr int restoreFrames = 5;       // 50 ms of steady readings before a sensor back from a dropout is used

  pros::Rotation& sensor;
  const char* name;
  double keepTolerance;
  double maxJump;
  double simScale;
  std::atomic<double> value{0};  // read from other tasks - the rest only from the lift task
  std::atomic<bool> isKnown{true};
  double offset = 0;  // value = reading + offset while the sensor's working
  double lastReading = 0;
  double lastMotor = 0;
  double ratio = NAN;  // value degrees per motor degree - NAN until the motor has turned learnMotorDeg
  double anchorValue = 0;
  double anchorMotor = 0;  // the ratio is measured from here.  PROS_ERR_F: pick a new anchor on the next good frame
  bool out = false;
  double lostValue = 0;  // value and motor when it went out - the motor's estimate counts from here
  double lostMotor = 0;
  int outMs = 0;
  int steadyFrames = 0;
};

// Lift and pivoting arm state machine.  set(LEVEL_3) moves the lift to that height, holds it, and swings the arm to
// the angle that goes with it.  LEVEL_2 and LEVEL_3 have a front and a back height (isBack()); LEVEL_1 is front only
// and LEVEL_4-5 back only.  The arm holds its last angle through the raw states, HOMING, ZERO, SCORE and CUSTOM_HEIGHT.
//
// Every command can be called from any task: a mutex keeps a command and the lift task's frame from running
// halfway through each other.  liftControl() is the lift task - start it once.
class Lift {
 public:
  // ZERO..LEVEL_5 are positions - set() records the last one in level(), which levelUp / levelDown step from.
  // The order matters: the code compares states with < and >
  enum LiftState { ZERO,
                   MATCHLOADING,
                   FLOORPIN,  // picking a pin up off the floor
                   LOADING,
                   LEVEL_1,
                   LEVEL_2,
                   LEVEL_3,
                   LEVEL_4,
                   LEVEL_5,
                   RAW_UP,         // raw() - only while it keeps getting called
                   RAW_DOWN,
                   RAW_HOLD,       // stopped where raw let go - the HOLD brake keeps it there
                   HOMING,         // home() - drives down until it stalls, then zeroes
                   SCORE,          // score() / driverScore()
                   CUSTOM_HEIGHT };  // setHeight()
  enum ScorePhase { DROPPING,
                    RELEASING,
                    RAISING };

  Lift(pros::MotorGroup& liftMotors, pros::Rotation& liftRotation, pros::Motor& pivotMotor,
       pros::Rotation& pivotRotation, Piston& claw);

  void liftControl();  // the lift task - never returns.  Zeroes the lift and arm where they sit when it starts

  void set(LiftState state);
  void setLevel(LiftState level, bool back);  // set() with the side picked - back only matters for LEVEL_2-3
  void setHeight(double height);  // goes to and holds height, kept between MIN_POSITION and MAX_POSITION
  void setPivot(double angle);    // swings the arm to angle and keeps it there until the next command
  // Raw lift: call every frame with +1 (up), -1 (down) or 0 (let go - holds there).  If the calls stop for
  // rawTimeoutMs (driver disabled mid-press), it lets go by itself
  void raw(int direction);
  void levelUp();          // next level up - LEVEL_1 is on the front, LEVEL_2-5 always go to the back
  void levelDown();        // next level down - same rule, LEVEL_1 goes down to LOADING
  void toggleFrontBack();  // same level on the other side - zero or LEVEL_1 go to back LEVEL_2
  void home();
  void score();        // drop scoreDrop, open the claw if it's closed, then up scoreRise from where it let go.
                       // From the back, it keeps going down at scoreDropSpeed while the claw lets go.  At zero it
                       // only opens the claw
  void driverScore();  // same up to the release (but drops driverScoreDrop), then all the way down to ZERO
  // MATCHLOADING with the arm swinging at matchloadSwingPower while the lift goes down, instead of waiting for
  // MATCHLOADING_PIVOT_HEIGHT like set(MATCHLOADING).  above: how far over MATCHLOADING_HEIGHT
  void matchloadDriver(double above = 0);
  bool atMatchload(double above);  // at MATCHLOADING, above MATCHLOADING_HEIGHT by this much
  // Blocks until the lift is within waitTolerance of its height (and with waitForArm, the arm within
  // pivotWaitTolerance of its angle), or timeout ms.  Waits for SCORE / HOMING to finish.  false if it timed out
  bool waitUntilCompletion(int timeout = 2000, bool waitForArm = false);

  LiftState state() const { return liftState; }
  LiftState level() const { return lastLevel; }  // last ZERO..LEVEL_5 picked
  bool isBack() const { return back; }
  double height() const { return liftSensor.get(); }   // lift height in rotation sensor degrees
  double armAngle() const { return armSensor.get(); }  // arm angle in rotation sensor degrees
  double targetHeight();  // the height the lift is aiming for - where it is now in the raw states, SCORE and HOMING
  double armTarget();     // the angle the arm is aiming for, kept between PIVOT_MIN_ANGLE and PIVOT_MAX_ANGLE
  static const char* stateName(LiftState state);

  // Lift
  int speed = 127;       // max power moving up
  int lowerSpeed = 80;   // max power moving down
  int rawSpeed = 127;    // RAW_UP / RAW_DOWN power
  double kP = 1.0;       // power per degree of error  (PLACEHOLDER)
  int rawTimeoutMs = 100;

  // Arm
  int pivotSpeed = 127;           // max power moving to an angle
  double pivotKP = 0.4;           // power per degree of error  (PLACEHOLDER)
  double pivotLoadedKP = 0.6;     // back scoring (back LEVEL_2-5) - the arm carries the pin over  (PLACEHOLDER)

  // MATCHLOADING swings the arm to FRONT_ANGLE on raw power (P is too weak near the end), keeps pushing into the
  // hardstop for matchloadPushTime ms once it lands, then P holds FRONT_ANGLE.  Knocked off, it pushes again
  int matchloadPushPower = 40;          // (PLACEHOLDER)
  int matchloadSwingPower = 127;        // matchloadDriver() swings at this until it lands
  double matchloadPushTolerance = 2;    // degrees short of FRONT_ANGLE (or past it) that counts as landed  (PLACEHOLDER)
  double driverPushTightTolerance = 1;  // matchloadDriver(): landed tolerance for driverPushTightTime ms...
  double driverPushLooseTolerance = 7;  // ...then this, until the next press
  int driverPushTightTime = 5000;
  int matchloadPushTime = 300;          // (PLACEHOLDER)

  // waitUntilCompletion
  double waitTolerance = 25;      // degrees of lift  (PLACEHOLDER)
  double pivotWaitTolerance = 5;  // degrees of arm  (PLACEHOLDER)

  // From MATCHLOADING to a front level, the arm waits at FRONT_SCORING_ANGLE until the lift is this close to the
  // level, then goes to FRONT_LEVEL_ANGLE
  double levelAngleTolerance = 25;  // (PLACEHOLDER)

  // Homing - stalled means the current rose over homeLoadedCurrent for homeLoadedTime after dropping under
  // homeLooseCurrent (the string went loose, then the lift started lifting itself)
  int homeSpeed = 45;
  int homeLooseCurrent = 130;   // mA
  int homeLoadedCurrent = 160;  // mA
  int homeLoadedTime = 50;      // ms
  int homeIgnoreTime = 100;     // ms of start-up current spike to ignore
  int homeTimeout = 5000;       // ms - gives up (not zeroed) and holds where it is  (PLACEHOLDER)

  // Score
  double scoreDrop = 650;        // degrees, same units as the heights below
  double driverScoreDrop = 300;  // driverScore()'s drop
  int scoreDropSpeed = 50;       // max power going down during SCORE  (PLACEHOLDER)
  double scoreRise = 0;          // degrees back up after letting go - 0 holds where it let go
  int scoreReleaseTime = 200;    // ms  (PLACEHOLDER)
  double scoreTolerance = 30;    // degrees  (PLACEHOLDER)
  int scoreMoveTimeout = 1000;   // ms

  // Heights in rotation sensor degrees.  PLACEHOLDERS - tune on the robot
  double ZERO_HEIGHT = 0;
  double MATCHLOADING_HEIGHT = -10;
  double MATCHLOADING_UP = 700.8;            // driver's UP matchloads this far above MATCHLOADING_HEIGHT
  double MATCHLOADING_PIVOT_HEIGHT = 192.8;  // set(MATCHLOADING) doesn't swing the arm until the lift is below this
  double LOADING_HEIGHT = 0;
  double FLOORPIN_HEIGHT = 628.9;
  double LEVEL_1_HEIGHT = 1516.8;  // front
  double LEVEL_2_HEIGHT = 3088.8;
  double LEVEL_3_HEIGHT = 3830.8;
  double BACK_LEVEL_2_HEIGHT = 0;  // back
  double BACK_LEVEL_3_HEIGHT = 1390.8;
  double BACK_LEVEL_4_HEIGHT = 2493.8;
  double BACK_LEVEL_5_HEIGHT = 3494.8;

  // The lift never drives past these.  HOMING ignores them - it has to go below the old zero
  double MIN_POSITION = -10;    // just under ZERO_HEIGHT, so raw down stops before the string re-winds
  double MAX_POSITION = 18000;  // CHECK - far over the highest level (LEVEL_3), so raw up isn't really limited

  // Arm angles in rotation sensor degrees, 0 is where the arm is when the program starts.  PLACEHOLDERS
  double FRONT_ANGLE = 297.5;          // MATCHLOADING - against the hardstop
  double FLOORPIN_ANGLE = 280;
  double AUTOSCORE_LIFT = 270;         // the claw autoclose raises the arm here after it grabs a matchload
  double FRONT_SCORING_ANGLE = 260;    // leaving MATCHLOADING for a front level, until the lift is there
  double FRONT_LEVEL_ANGLE = 262;      // front LEVEL_1-3
  double BACK_ANGLE = 128;
  double LOADING_ANGLE = -5;
  double PIVOT_MIN_ANGLE = -10;  // the arm never drives past these
  double PIVOT_MAX_ANGLE = 300;  // just past FRONT_ANGLE - below it the arm can't reach matchloading

 private:
  void update();                    // one 10 ms frame of the lift task
  void transition(LiftState next);  // set() without the lock - for code that already holds it
  void startScore(bool toZero);
  void advanceScore(double position);
  void advanceHoming();
  double scoreLow() const;  // where SCORE drops to before opening the claw
  double levelHeight(LiftState level, bool back) const;
  double targetHeightLocked() const;
  double armTargetLocked() const;
  bool backScoring() const;

  pros::MotorGroup& liftMotors;  // 1 or 2 motors - the second one is only plugged in sometimes
  pros::Motor& pivotMotor;
  Piston& claw;  // true is open
  // Read the lift and arm through these, not the rotation sensors - they ride through a sensor dropping out
  RotationWithBackup liftSensor;
  RotationWithBackup armSensor;
  pros::Mutex mtx;  // held by every command and by each frame of the lift task

  std::atomic<LiftState> liftState{ZERO};
  std::atomic<LiftState> lastLevel{ZERO};
  std::atomic<bool> back{false};  // LEVEL_2-3 aim for the back heights at BACK_ANGLE
  uint32_t frame = 0;
  uint32_t rawMs = 0;          // when raw() last asked to move
  double customHeight = 0;     // CUSTOM_HEIGHT aims here
  double pivotTarget = 0;      // the state's arm angle - starts at 0 so the arm stays put until a state gives it one
  bool pivotManual = false;    // setPivot() - pivotManualTarget wins over the state's angle until the next command
  double pivotManualTarget = 0;
  bool scoringAngleHold = false;  // from MATCHLOADING to a front level: the arm waits at FRONT_SCORING_ANGLE

  bool driverSwing = false;     // this MATCHLOADING came from matchloadDriver()
  double matchloadAbove = 0;    // MATCHLOADING aims this far over MATCHLOADING_HEIGHT
  int driverPushTightLeft = 0;  // ms of driverPushTightTolerance left
  int matchloadPushLeft = 0;    // ms of pushing left since the arm landed
  bool matchloadHolding = false;  // done pushing - P is holding FRONT_ANGLE

  ScorePhase scorePhase = DROPPING;
  bool scoreToZero = false;  // driverScore() - after the release it goes down to ZERO
  double scoreStart = 0;     // where it was when the score started
  double scoreBottom = 0;    // where it let go - RAISING goes up scoreRise from here
  int scoreTime = 0;         // ms in the current phase

  int homeTime = 0;
  bool homeLoose = false;
  int loadedTime = 0;
};
