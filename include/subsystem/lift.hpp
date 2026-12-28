#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <vector>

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
  RotationWithBackup(pros::Rotation& sensor, const char* name, double keepTolerance, double maxJump);
  void zero(double motorDeg);             // where the sensor reads now becomes 0.  motorDeg: the motor's position now
  void update(double motorDeg);           // once per frame.  motorDeg is PROS_ERR_F when the motor's unplugged
  double get() const { return value; }    // degrees from where zero() was called
  bool known() const { return isKnown; }  // false: the sensor's out and the motor can't stand in - don't drive off get()

 private:
  void goOut(const char* why);

  static constexpr double learnMotorDeg = 180;  // the motor turns this far from the anchor before the ratio is used
  static constexpr int restoreFrames = 5;       // 50 ms of steady readings before a sensor back from a dropout is used

  pros::Rotation& sensor;
  const char* name;
  double keepTolerance;
  double maxJump;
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

// Reads arm angle from a motor group's internal encoders (no external rotation sensor).  Zeroes off where the motors
// sit at startup and averages every connected motor; if one motor drops out, the other keeps tracking seamlessly and
// the dropped motor re-anchors to the current angle when it comes back.
class MotorGroupAngle {
 public:
  MotorGroupAngle(pros::MotorGroup& motors, const char* name);
  void zero(double degPerMotorDeg);
  void update(double degPerMotorDeg);
  double get() const { return value; }
  bool known() const { return isKnown; }

 private:
  pros::MotorGroup& motors;
  const char* name;
  std::atomic<double> value{0};
  std::atomic<bool> isKnown{true};
  std::vector<double> offsets;
  std::vector<bool> present;
};

// Lift and pivoting arm state machine.  Each side (Front / Back) has 6 levels (LEVEL_1..LEVEL_6):
//   L1 = bottom, L2 = bottom raised, L3..L6 = top 1..4.
// Each level owns its lift height, arm angle, and port 'H' claw piston state (frontLevels / backLevels).
// The arm holds its last angle through the raw states, HOMING, ZERO, SCORE and CUSTOM_HEIGHT.
//
// Every command can be called from any task: a mutex keeps a command and the lift task's frame from running
// halfway through each other.  liftControl() is the lift task - start it once.
class Lift {
 public:
  // ZERO..LEVEL_6 are positions - set() records the last one in level(), which levelUp / levelDown step from.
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
                   LEVEL_6,
                   RAW_UP,  // raw() - only while it keeps getting called
                   RAW_DOWN,
                   RAW_HOLD,       // stopped where raw let go - the HOLD brake keeps it there
                   HOMING,         // home() - drives down until it stalls, then zeroes
                   SCORE,          // score() / driverScore()
                   CUSTOM_HEIGHT,  // setHeight()
                   COAST };        // coast() - lift and arm unpowered on the COAST brake
  enum ScorePhase { DROPPING,
                    RELEASING,
                    RAISING };

  // Per-level target pose: lift height, arm angle, and ADI port 'H' claw piston state
  struct LevelPose {
    double height;
    double armAngle;
    bool clawPivot;
  };

  Lift(pros::MotorGroup& liftMotors, pros::Rotation& liftRotation, pros::MotorGroup& pivotMotors, Piston& claw,
       Piston& clawPivot);

  void liftControl();  // the lift task - never returns.  Zeroes the lift and arm where they sit when it starts

  void set(LiftState state);
  void setLevel(LiftState level, bool back, bool top = false);  // sets side + top/bottom mode and moves to clamped level
  void setHeight(double height);                                // goes to and holds height, kept between MIN_POSITION and MAX_POSITION
  void setPivot(double angle);                                  // swings the arm to angle and keeps it there until the next command
  // Raw lift: call every frame with +1 (up), -1 (down) or 0 (let go - holds there).  If the calls stop for
  // rawTimeoutMs (driver disabled mid-press), it lets go by itself
  void raw(int direction);
  void levelUp();          // step up within active mode (from ZERO/MATCHLOADING/LOADING goes to mode's minLevel)
  void levelDown();        // step down within active mode (below minLevel goes to LOADING)
  void toggleFrontBack();  // R1: flip Front <-> Back (pre-selects when not at a level, switches side when at one)
  void toggleTopBottom();  // R2: flip Down <-> Up (updates port 'H' immediately; clamps level if at one)
  void home();
  // Arm homing: drives the arm down until it stalls against its stop, then makes that angle 0 - the down position
  // every arm angle here counts from.  For starting with the arm anywhere else (at the back).  Runs alongside the
  // lift; waitUntilCompletion(timeout, true) waits for it.  Gives up after armHomeTimeout without zeroing
  void homeArm();
  bool armHoming() const { return armHomingActive; }
  // Lets the lift and arm go: no power and the COAST brake on both, so they fall under their own weight.  The next
  // command (setPivot too) puts the HOLD brake back
  void coast();
  void score();        // drop mode's scoreDrop, open the claw if it's closed, then up scoreRise from where it let go.
                       // From the back, it keeps going down at scoreDropSpeed while the claw lets go.  At zero it
                       // only opens the claw
  void driverScore();  // same up to the release (uses mode's driverScoreDrop), then all the way down to ZERO
  // MATCHLOADING with the arm swinging at matchloadSwingPower while the lift goes down, instead of waiting for
  // MATCHLOADING_PIVOT_HEIGHT like set(MATCHLOADING).  above: how far over MATCHLOADING_HEIGHT.  pushArm: instead,
  // the arm goes matchloadArmPartDown of the way down and waits there for the lift to get to matchload height, then
  // keeps pushing down at matchloadArmPushPower - past FRONT_ANGLE, down to PIVOT_MIN_ANGLE
  void matchloadDriver(double above = 0, bool pushArm = false);
  bool atMatchload(double above);  // at MATCHLOADING, above MATCHLOADING_HEIGHT by this much
  // Blocks until the lift is within waitTolerance of its height (and with waitForArm, the arm within
  // pivotWaitTolerance of its angle), or timeout ms.  Waits for SCORE / HOMING to finish.  false if it timed out
  bool waitUntilCompletion(int timeout = 2000, bool waitForArm = false);

  LiftState state() const { return liftState; }
  LiftState level() const { return lastLevel; }  // last ZERO..LEVEL_6 picked
  bool isBack() const { return back; }
  bool isTop() const { return lastLevel >= LEVEL_3 && lastLevel <= LEVEL_6; }
  double height() const { return liftSensor.get(); }   // lift height in rotation sensor degrees
  double armAngle() const { return armSensor.get(); }  // arm angle in degrees (from pivotMotors encoders)
  double targetHeight();                               // the height the lift is aiming for - where it is now in the raw states, SCORE and HOMING
  double armTarget();                                  // the angle the arm is aiming for, kept between PIVOT_MIN_ANGLE and PIVOT_MAX_ANGLE
  static const char* stateName(LiftState state);

  // Lift
  int speed = 127;      // max power moving up
  int lowerSpeed = 80;  // max power moving down
  int rawSpeed = 127;   // RAW_UP / RAW_DOWN power
  double kP = 1.0;      // power per degree of error  (PLACEHOLDER)
  int rawTimeoutMs = 100;

  // Arm
  int pivotSpeed = 127;            // max power moving to an angle
  double pivotKP = 1.0;            // power per degree of error
  double pivotLoadedKP = 0.6;      // back scoring (back LEVEL_2-5) - the arm carries the pin over  (PLACEHOLDER)
  double armDegPerMotorDeg = 1.0;  // arm degrees per motor encoder degree (1:1 direct drive)

  // MATCHLOADING swings the arm to FRONT_ANGLE on raw power (P is too weak near the end), keeps pushing into the
  // hardstop for matchloadPushTime ms once it lands, then P holds FRONT_ANGLE.  Knocked off, it pushes again
  int matchloadPushPower = 40;          // (PLACEHOLDER)
  int matchloadSwingPower = 127;        // matchloadDriver() swings at this until it lands
  // matchloadDriver(above, true): the arm goes this fraction of the way down to FRONT_ANGLE (where it starts), from
  // where it was at the press, and waits there for the lift.  Then it pushes down the rest of the way and past
  // FRONT_ANGLE at matchloadArmPushPower
  double matchloadArmPartDown = 0.85;
  int matchloadArmPushPower = 10;       // out of 127
  double matchloadPushTolerance = 2;    // degrees short of FRONT_ANGLE (or past it) that counts as landed  (PLACEHOLDER)
  double driverPushTightTolerance = 1;  // matchloadDriver(): landed tolerance for driverPushTightTime ms...
  double driverPushLooseTolerance = 7;  // ...then this, until the next press
  int driverPushTightTime = 5000;
  int matchloadPushTime = 300;  // (PLACEHOLDER)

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

  // Arm homing - stalled means the arm moved slower than armHomeStallSpeed for armHomeStallTime
  int armHomePower = 50;          // driving down  (PLACEHOLDER)
  double armHomeStallSpeed = 20;  // degrees/s
  int armHomeStallTime = 100;     // ms
  int armHomeIgnoreTime = 250;    // ms of speeding up at the start before it can count as stalled
  int armHomeTimeout = 4000;      // ms - gives up (not zeroed) and stops the arm until the next command  (PLACEHOLDER)

  // Score
  double scoreDrop = 650;        // degrees, same units as the heights below
  double driverScoreDrop = 300;  // driverScore()'s drop
  int scoreDropSpeed = 50;       // max power going down during SCORE  (PLACEHOLDER)
  double scoreRise = 0;          // degrees back up after letting go - 0 holds where it let go
  int scoreReleaseTime = 200;    // ms  (PLACEHOLDER)
  double scoreTolerance = 30;    // degrees  (PLACEHOLDER)
  int scoreMoveTimeout = 1000;   // ms

  // Non-scoring heights in rotation sensor degrees
  double ZERO_HEIGHT = 0;
  double MATCHLOADING_HEIGHT = 100;
  double MATCHLOAD_GRAB_RISE = 100;  // the driver autoclose grabs a matchload -> the lift goes up this much
  double MATCHLOADING_UP = 230.8;          // unused when UP uses clawPivotPiston; kept for compatibility
  double MATCHLOADING_PIVOT_HEIGHT = 220;  // set(MATCHLOADING) doesn't swing the arm until the lift is below this
  double LOADING_HEIGHT = 0;
  double FLOORPIN_HEIGHT = 628.9;

  // Six levels on each side: {liftHeight, armAngle, clawPivot (port 'H')}.
  // Index 0 = LEVEL_1 .. Index 5 = LEVEL_6.
  //   Front: L1 = front bottom, L2 = front bottom (+700 lift), L3..L6 = front top 1..4
  //   Back:  L1 = back bottom,  L2 = back bottom (+100 lift, +150 arm), L3..L6 = back top 1..4
  LevelPose frontLevels[6] = {
      {0.0, 50.0, true},       // LEVEL_1: front bottom (arm out 50)
      {925.0, 50.0, true},     // LEVEL_2: front bottom (+75 -> 925, arm out 50)
      {250.0, 320.0, false},   // LEVEL_3: front top 1 (+20 arm)
      {1215.8, 320.0, false},  // LEVEL_4: front top 2 (-200 lift)
      {1943.8, 320.0, false},  // LEVEL_5: front top 3 (-200 lift)
      {2944.8, 320.0, false},  // LEVEL_6: front top 4 (-200 lift)
  };
  LevelPose backLevels[6] = {
      {200.0, 637.0, false},  // LEVEL_1 (unused - back starts at LEVEL_2)
      {200.0, 637.0, false},  // LEVEL_2: back lowest (arm up 75 -> 637)
      {250.0, 512.0, true},   // LEVEL_3: back top 1 (arm up 50 -> 512)
      {1240.8, 512.0, true},  // LEVEL_4: back top 2 (-200 lift)
      {2343.8, 512.0, true},  // LEVEL_5: back top 3 (-200 lift)
      {3344.8, 512.0, true},  // LEVEL_6: back top 4 (-200 lift)
  };

  // The lift never drives past these.  HOMING ignores them - it has to go below the old zero
  double MIN_POSITION = -10;    // just under ZERO_HEIGHT, so raw down stops before the string re-winds
  double MAX_POSITION = 18000;  // CHECK - far over the highest level, so raw up isn't really limited

  // Non-scoring arm angles in degrees, 0 is where the arm is when the program starts
  double FRONT_ANGLE = 0;  // MATCHLOADING - 50 less than front LEVEL_1 (50)
  double FLOORPIN_ANGLE = 280;
  double AUTOSCORE_LIFT = 270;    // the claw autoclose raises the arm here after it grabs a matchload
  double LOADING_ANGLE = 0;       // front bottom arm angle
  double PIVOT_MIN_ANGLE = -100;  // below FRONT_ANGLE (-50) so the soft limit doesn't clamp matchloading
  double PIVOT_MAX_ANGLE = 800;   // above back LEVEL_2 (712) so the soft limit doesn't clamp it

 private:
  void update();                    // one 10 ms frame of the lift task
  void transition(LiftState next);  // set() without the lock - for code that already holds it
  void setBrakes(bool coasting);    // COAST or HOLD on the lift and arm motors
  void startScore(bool toZero);
  void advanceScore(double position);
  void advanceHoming();
  void advanceArmHoming();
  const LevelPose& levelPose(LiftState level, bool isBack) const;
  double scoreLow() const;  // where SCORE drops to before opening the claw
  double levelHeight(LiftState level, bool isBack) const;
  double targetHeightLocked() const;
  double armTargetLocked() const;
  bool backScoring() const;

  pros::MotorGroup& liftMotors;   // 1 or 2 motors - the second one is only plugged in sometimes
  pros::MotorGroup& pivotMotors;  // two 5.5W arm motors
  Piston& claw;                   // ADI port 'G' (true is open)
  Piston& clawPivot;              // ADI port 'H' (claw-angle piston)
  // Read the lift and arm through these - they ride through a sensor or motor dropping out
  RotationWithBackup liftSensor;
  MotorGroupAngle armSensor;
  pros::Mutex mtx;  // held by every command and by each frame of the lift task

  std::atomic<LiftState> liftState{ZERO};
  std::atomic<LiftState> lastLevel{ZERO};
  std::atomic<bool> back{false};  // false = front, true = back
  std::atomic<bool> top{false};   // false = down (LEVEL_1..4), true = up (LEVEL_3..6)
  uint32_t frame = 0;
  uint32_t rawMs = 0;        // when raw() last asked to move
  double customHeight = 0;   // CUSTOM_HEIGHT aims here
  double pivotTarget = 0;    // the state's arm angle - starts at 0 so the arm stays put until a state gives it one
  bool pivotManual = false;  // setPivot() - pivotManualTarget wins over the state's angle until the next command
  double pivotManualTarget = 0;
  bool scoringAngleHold = false;  // from MATCHLOADING to a front level: the arm waits at FRONT_SCORING_ANGLE

  bool driverSwing = false;       // this MATCHLOADING came from matchloadDriver()
  bool armPushDown = false;       // ...with pushArm - see matchloadDriver()
  enum ArmPushPhase { ARM_PART_DOWN,   // going to armPartAngle
                      ARM_WAIT_LIFT,   // holding armPartAngle until the lift's at matchload height
                      ARM_PUSHING };   // pushing down at matchloadArmPushPower
  ArmPushPhase armPushPhase = ARM_PART_DOWN;
  double armPartAngle = 0;        // matchloadArmPartDown of the way down from where the arm was at the press
  double matchloadAbove = 0;      // MATCHLOADING aims this far over MATCHLOADING_HEIGHT
  int driverPushTightLeft = 0;    // ms of driverPushTightTolerance left
  int matchloadPushLeft = 0;      // ms of pushing left since the arm landed
  bool matchloadHolding = false;  // done pushing - P is holding FRONT_ANGLE

  ScorePhase scorePhase = DROPPING;
  bool scoreToZero = false;  // driverScore() - after the release it goes down to ZERO
  double scoreStart = 0;     // where it was when the score started
  double scoreBottom = 0;    // where it let go - RAISING goes up scoreRise from here
  int scoreTime = 0;         // ms in the current phase

  int homeTime = 0;
  bool homeLoose = false;
  int loadedTime = 0;

  std::atomic<bool> armHomingActive{false};  // homeArm() - read from other tasks
  int armHomeTime = 0;
  int armStillTime = 0;   // ms the arm's been under armHomeStallSpeed
  double armHomeLast = 0;  // the arm's angle last frame
  bool armStopped = false;  // homing failed - no arm power (HOLD brake) until the next command
};
