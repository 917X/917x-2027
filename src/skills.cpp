// Skills - the EZ-Template skillz() route on RW's motions.  Where the old route stopped, turned in place and stopped
// again, this one curves (boomerang) at CURVE_V and only stops where it has to: the spinner, grabbing a pin, scoring,
// and where the robot has to change direction.  The lift moves while the robot drives.
//
// Positions are field-centered with the walls at ±70.25 (RW).  EZ's distance resets put the walls at ±72, so numbers
// measured off a wall moved 1.75 in toward the center from the old code's (in the comments) - re-check these on the
// field before trusting them
//
// Levels are the lift's six per side (subsystem/lift.hpp): LEVEL_1 / LEVEL_2 the bottom ones, LEVEL_3-6 top 1-4.  The
// old code numbered the same six places on a goal 0-5 - its level n is LEVEL_n+1 here
#include <cmath>
#include <cstdint>

#include "rw-config.h"

namespace {

struct Pose {
  double x, y, heading;
};

// ---------------------------------------------------------------------------
// Field positions
// ---------------------------------------------------------------------------
constexpr Pose START{-0.5, -63.25, 180};          // against the wall at the spinner.  Old (-0.5, -65)
constexpr Pose PRELOAD{25.2, -45.45, 90};         // setting the preload on goal 1 from the front.  Old (18.2, -49.2)
constexpr Pose PIN1{27.25, -26.75, 0};            // ground pin 1, robot center at the grab.  Old (26, -31.5)
constexpr Pose PIN1_SCORE_AIM{28.95, -46.25, 0};  // turn toward this, then drive into goal 1.  Old (28.7, -48)
constexpr double PIN1_SCORE_IN = 12;
constexpr double PIN1_SLOW_IN = 5;   // slowing down before goal 1 - meets it at ~30 in/s in the simulator (old: 32-35)
constexpr Pose PIN2_TURN{47.25, -47.25, 0};       // turn toward this, then to the pin.  Old (49, -49)
constexpr Pose PIN2{48.55, -50.55, 0};            // ground pin 2.  Old (50.3, -52.3), then 2 in on
constexpr Pose PIN2_SCORE_AIM{29.25, -53.95, 0};  // old (31, -55.7)
constexpr double PIN2_SCORE_IN = 24;
constexpr double PIN2_SLOW_IN = 12;  // ~27 in/s (old: one 7 V drive, ~15 in/s but 260 ms later).  Longer is gentler

constexpr double LANE_X = 59.25;             // the loader lane.  Old 61
constexpr double LANE_TOP_Y = -42;           // curves into the loader hand off to the straight here
constexpr double LOADER_CONTACT_Y = -56.85;  // odom y pressed against the loader with a pin.  Old -58.6
constexpr double LOADER_PAST_IN = 2;         // the drive into the loader aims this far past contact

// Backed against a goal - where run 329's robot stopped against it, not the old code's targets
constexpr Pose G1_BACK{23.45, -45.35, 95};    // old ~(25.2, -47.1)
constexpr Pose G2_BACK{47.85, -22.75, 161};   // old (49.6, -24.5)
constexpr Pose G2_FRONT{49.75, -29.25, 330};  // setting a pin on goal 2 from the front.  Old (51.5, -31)
constexpr double GOAL_PAST_IN = 2;            // back-ins aim this far past contact and stop on it
constexpr double FRONT_PAST_IN = 0.75;        // driveIntoGoal() aims this far past - meets the goal nearly slowed down
constexpr double STRAIGHT_IN = 10;            // straight run at the end of each curve into a goal
constexpr double FRONT_STRAIGHT_IN = 8;       // goal 2 front: the curve lines up this far out, then the slow straight.
                                              // Closer and the straight's inside moveToPoint's 8 in no-steer zone - the
                                              // pin lands ~2 in off.  The curve still hands off at speed
constexpr double FRONT_BACK_OFF_IN = 6;       // back off goal 2's front before turning toward the loader
constexpr double REVERSE_CURVE_ROOM_IN = 15;  // backing round to face down the lane takes this much room across
constexpr double FRONT_HANDOFF_DOWN_IN = 6;   // ...and from there hands off to the straight this far below LANE_TOP_Y

constexpr Pose PARK_CLEAR{52.25, -32.15, 0};    // off goal 2 before curving up the side.  Old: 13 in forward
constexpr Pose PARK_WALL_APPROACH{61.5, 8, 0};  // old (68.4, 10) - stays off the wall, it jammed at old x 67
constexpr double PARK_SPINNER_PUSH_IN = 8;
constexpr double PARK_BACK_IN = 52;

// ---------------------------------------------------------------------------
// Speeds (volts) and timing
// ---------------------------------------------------------------------------
constexpr double CURVE_V = 10;  // curves between the goals and the loader, and the fast part of the straights after
constexpr double DRIVE_V = 12;  // straight runs and in-place turns in the opening
// Contact speeds - the last SLOW_IN before the loader, a goal or a pin.  The rest of each straight is at CURVE_V or
// DRIVE_V, so the robot hits things exactly as hard as before and only gets there sooner
constexpr double LOADER_V = 4.5;   // into the loader.  Old code: 40 of 127 (3.8 V)
constexpr double BACK_IN_V = 5.5;  // back into a goal.  Old code: 50 of 127 (4.7 V) for the last 12 in
constexpr double FRONT_V = 4.5;    // setting a pin from the front.  Old code: 40 of 127 (3.8 V) for the last 8 in
constexpr double PIN_V = 6.5;      // onto a ground pin - the claw autoclose was tuned at the old 70 of 127 (6.6 V)
constexpr double LEVEL2_V = 8;     // the last PIN1_SLOW_IN into goal 1 for LEVEL_2.  Old code: 85 of 127 (8 V)
constexpr double LEVEL3_V = 7;     // the last PIN2_SLOW_IN into goal 1 for LEVEL_3.  Old code: 7 V the whole way
constexpr double SLOW_IN = 3;      // slows from 10-12 V in under 2 in.  The loader's ~3 in longer: the curve onto the
                                   // lane hands off ~3 in early
constexpr double DLEAD = 0.55;
constexpr double SKILLS_MIN_OUTPUT = 5;  // chained motions hand off at this - the template's 10 overshoots the slow straights

constexpr int SPINNER_MS = 550;
constexpr int GRIP_MS = 150;             // claw closed -> pull the pin out.  The drive keeps pushing in meanwhile
constexpr int LOADER_TIMEOUT_MS = 1800;  // no pin by then -> close and pull out anyway
constexpr int PIN_TIMEOUT_MS = 1500;
constexpr double PULL_OUT_IN = 4;            // the pin's clear of the loader -> start the lift
constexpr double ARM_CLEAR_IN = 3;           // off a goal this far -> swing the arm for the loader without dragging the pin
constexpr double BACK_OFF_STRAIGHT_IN = 3;   // straight off a goal's front before reverse-arcing round to the next pin
constexpr double PRELOAD_ARM_TURN_DEG = 40;  // swinging off the start wall: the front's clear of it -> swing the arm out
constexpr int SETTLE_BEFORE_SCORE_MS = 100;
constexpr int AFTER_SCORE_MS = 50;              // claw open RELEASE_MS + this before driving off, so it doesn't drag the pin
constexpr int PRELOAD_SETTLE_MS = 200;          // at goal 1 with the preload, before letting go
constexpr int GOAL1_PIN3_AFTER_SCORE_MS = 450;  // goal 1's LEVEL_3 ground pin, before backing off.  Old code: was 200
constexpr int RELEASE_MS = 120;                 // lift.scoreReleaseTime during skills
constexpr int SCORE_DROP_SPEED = 90;
constexpr int STOPPED_MS = 60;  // back-in: under STOPPED_IPS this long counts as against the goal
constexpr double STOPPED_IPS = 1.5;
constexpr double GRAB_TOLERANCE_IN = 2.0;  // closes this close to loader contact if the sensor hasn't already
constexpr double ARM_DOWN_TOLERANCE = 5;   // arm degrees from FRONT_ANGLE that count as down for the loader
constexpr double ARM_HOME_AFTER_IN = 2;    // backing off the toggle, this far before the arm starts homing

// ---------------------------------------------------------------------------
// Motion helpers
// ---------------------------------------------------------------------------

double heading() { return getInertialHeading(); }

// The point `inches` along p's heading from p (negative: behind it)
Pose along(Pose p, double inches) {
  double r = p.heading * M_PI / 180;
  return {p.x + inches * std::sin(r), p.y + inches * std::cos(r), p.heading};
}

double bearingTo(double x, double y) { return std::atan2(x - x_pos, y - y_pos) * 180 / M_PI; }

// Turns in place stay settled (turnToPoint): a chained turn (turnToAngle with exit false) crosses its target still
// turning and overshoots 20-50 deg - a boomerang after it then swings back the other way, and a straight after it
// bends and ends inches off.  RW's chained turn and swing also pick their direction from correct_angle, which the
// curves don't keep up to date - set it from the heading before one

// Off a goal's front in a reverse arc that ends pointed at (x, y), instead of backing off, stopping and turning.
// A short straight first so the front clears the goal before it swings round
void backOffToward(double x, double y) {
  correct_angle = heading();  // driveTo holds this
  driveTo(-BACK_OFF_STRAIGHT_IN, 800, false, DRIVE_V);
  correct_angle = heading();
  swing(bearingTo(x, y), -1, 1200, false, DRIVE_V);
}

// runAsync() takes a plain function, so the running motion's numbers go through here.  Only changed after
// waitForMotion(), so the motion has read them by then
struct Move {
  enum Kind { BOOMERANG,
              DRIVE,
              SWING } kind;
  double x, y;
  int dir;
  double a, time, volts;
  bool exit;
} pending;

void runPending() {
  Move m = pending;
  if (m.kind == Move::BOOMERANG)
    boomerang(m.x, m.y, m.dir, m.a, DLEAD, m.time, m.exit, m.volts);
  else if (m.kind == Move::DRIVE)
    driveTo(m.x, m.time, m.exit, m.volts);
  else
    swing(m.a, m.dir, m.time, m.exit, m.volts);
}

void startMove(Move m) {
  waitForMotion();
  pending = m;
  runAsync(runPending);
}

// Drive straight (holding correct_angle) until it's stopped against something or the drive ends.  true if it stopped
// against something
bool driveUntilStopped(double inches, double volts, bool exit) {
  startMove({Move::DRIVE, inches, 0, 0, 0, 3000, volts, exit});
  double startTraveled = odom_traveled_in;
  int stillMs = 0;
  while (isMotionRunning()) {
    bool moving = odom_speed_ips >= STOPPED_IPS || odom_traveled_in - startTraveled < 2;
    stillMs = moving ? 0 : stillMs + 10;
    if (stillMs >= STOPPED_MS) {
      cancelMotion();
      waitForMotion();
      return true;
    }
    pros::delay(10);
  }
  return false;
}

// Straight back into a goal along its heading - CURVE_V, then BACK_IN_V for the last SLOW_IN - and stop once it's
// stopped against it.  The goal's in the way of the GOAL_PAST_IN past contact it aims for
void backIntoGoal(Pose goal) {
  Pose aim = along(goal, -GOAL_PAST_IN);
  correct_angle = goal.heading;  // driveTo holds this heading
  double fastIn = std::hypot(aim.x - x_pos, aim.y - y_pos) - GOAL_PAST_IN - SLOW_IN;
  if (fastIn > 0 && driveUntilStopped(-fastIn, CURVE_V, false)) {
    stopChassis(pros::MotorBrake::hold);  // met the goal early - a chained drive keeps its voltage when it's cancelled
    return;
  }
  driveUntilStopped(-std::hypot(aim.x - x_pos, aim.y - y_pos), BACK_IN_V, true);
}

// Straight ahead (holding correct_angle) into a goal contactIn away, like backIntoGoal() backs into one: DRIVE_V to
// slowIn short of it, then a drive that slows down onto FRONT_PAST_IN past contact at up to slowVolts, stopping once
// it's stopped against the goal.  The goal's in the way of where that drive settles, so it never drives back off the
// goal the way one that settles on contactIn does when it coasts past.  slowIn sets how hard it meets the goal
void driveIntoGoal(double contactIn, double slowIn, double slowVolts) {
  double fastIn = contactIn - slowIn;
  if (fastIn > 0 && driveUntilStopped(fastIn, DRIVE_V, false)) {
    stopChassis(pros::MotorBrake::hold);  // met the goal early - a chained drive keeps its voltage when it's cancelled
    return;
  }
  driveUntilStopped(std::min(contactIn, slowIn) + FRONT_PAST_IN, slowVolts, true);
}

// Into the loader from wherever the curve handed off, in three chained stages: a boomerang onto the lane square to
// the loader at CURVE_V to SLOW_IN out, the same at LOADER_V to just past contact (it keeps steering onto the lane -
// the fast stage can be only a few inches), then straight in holding 180 for what's left (RW's boomerang hands off
// ~3 in before its target, and moveToPoint stops steering 8 in out, so neither gets there square on its own).  The
// claw closes on the pin, or near contact, and the drive keeps pushing in for GRIP_MS before it pulls out.  Returns
// true if it got a pin
bool loaderGrab() {
  claw.autocloseAt(LANE_X, LOADER_CONTACT_Y, LOADER_TIMEOUT_MS, GRAB_TOLERANCE_IN);
  resetPositionLeft();  // the left sensor faces the side wall along the lane - skipped if it isn't square yet
  const double pastY = LOADER_CONTACT_Y - LOADER_PAST_IN;
  uint32_t start = pros::millis();
  uint32_t closedAt = 0;
  int stage = 0;
  startMove({Move::BOOMERANG, LANE_X, LOADER_CONTACT_Y + SLOW_IN, 1, 180, LOADER_TIMEOUT_MS, CURVE_V, false});
  while (pros::millis() - start < LOADER_TIMEOUT_MS + GRIP_MS + 100) {
    if (stage == 0 && !isMotionRunning()) {
      resetPositionLeft();  // square to the wall by now
      startMove({Move::BOOMERANG, LANE_X, pastY, 1, 180, LOADER_TIMEOUT_MS, LOADER_V, false});
      stage = 1;
    } else if (stage == 1 && !isMotionRunning()) {
      correct_angle = 180;  // driveTo holds this heading
      startMove({Move::DRIVE, y_pos - pastY, 0, 0, 0, 2000, LOADER_V, true});
      stage = 2;
    }
    if (!closedAt && !claw.waiting()) closedAt = pros::millis();
    if (closedAt && pros::millis() - closedAt >= GRIP_MS) break;
    pros::delay(10);
  }
  bool grabbed = closedAt && closedAt - start < LOADER_TIMEOUT_MS;
  bool against = odom_speed_ips < STOPPED_IPS;  // still pushing - stopped means the loader's stopping it
  cancelMotion();
  waitForMotion();
  if (grabbed && against) {
    telemetry.log("DIST", "loader contact: y %.2f -> %.2f", y_pos, LOADER_CONTACT_Y);
    y_pos = LOADER_CONTACT_Y;  // pressed against the loader - only the drive encoders measure forward travel
  }
  if (!grabbed) telemetry.alert("no matchload after %d ms - pulling out", LOADER_TIMEOUT_MS);
  return grabbed;
}

// Waiting on the lift, logged with how long - the waits that cost time show up in the run log.  (After a chained
// motion the drive's still rolling through it, so not all of it is time standing still)
void logLiftWait(const char* what, uint32_t start) {
  telemetry.log("LIFT", "%s: waited %lu ms", what, static_cast<unsigned long>(pros::millis() - start));
}

bool liftWait(const char* what, int timeoutMs, bool waitForArm = false) {
  uint32_t start = pros::millis();
  bool done = lift.waitUntilCompletion(timeoutMs, waitForArm);
  logLiftWait(what, start);
  return done;
}

// The arm's swung down for the loader.  (Not lift.waitUntilCompletion - that waits for the lift's height too, and the
// loader only needs the arm)
void waitArmDown(int timeoutMs) {
  uint32_t start = pros::millis();
  while (std::abs(lift.armAngle() - lift.FRONT_ANGLE) > ARM_DOWN_TOLERANCE && pros::millis() - start < timeoutMs)
    pros::delay(10);
  logLiftWait("arm down for the loader", start);
}

// Matchload pose, like the driver's B: claw angled (port 'H' on), lift to MATCHLOADING_HEIGHT and the arm swung to
// FRONT_ANGLE at once.  MATCHLOADING doesn't set the claw angle itself - it stays at the last level's
void matchload() {
  clawPivotPiston.set(true);
  lift.matchloadDriver();
}

// From wherever the robot is to the loader lane, facing the loader.  Facing toward the lane it curves there forward.
// Facing away with room it backs round, ending pointed down the lane (one change of direction, no turn in place).
// The only place without room is goal 2's front: back off it, turn, and curve in forward - handing off further down
// the lane, since it ends up only a few inches above LANE_TOP_Y, too close to line up with the lane
void toLoaderLane() {
  double r = heading() * M_PI / 180;
  double ahead = (LANE_X - x_pos) * std::sin(r) + (LANE_TOP_Y - y_pos) * std::cos(r);
  if (ahead >= 0) {
    boomerang(LANE_X, LANE_TOP_Y, 1, 180, DLEAD, 3000, false, CURVE_V);
  } else if (LANE_X - x_pos >= REVERSE_CURVE_ROOM_IN) {
    boomerang(LANE_X, LANE_TOP_Y, -1, 180, DLEAD, 3000, false, CURVE_V);
  } else {
    double handoffY = LANE_TOP_Y - FRONT_HANDOFF_DOWN_IN;
    driveTo(-FRONT_BACK_OFF_IN, 1000, false, CURVE_V);
    turnToPoint(LANE_X, handoffY, 1, 1200);
    boomerang(LANE_X, handoffY, 1, 180, DLEAD, 3000, false, CURVE_V);
  }
}

// To the loader lane, lowering the lift and swinging the arm on the way.  The lift starts down at once.  The arm waits
// until the robot's ARM_CLEAR_IN off the goal, so it doesn't drag the pin it just let go of, then swings straight
// away with matchload().  (set(MATCHLOADING) would wait for the lift to get under MATCHLOADING_PIVOT_HEIGHT first -
// from a top level that's longer than the drive)
void toLoader() {
  lift.setHeight(lift.MATCHLOADING_HEIGHT);
  claw.open();
  runAsync(toLoaderLane);
  waitUntilTraveled(ARM_CLEAR_IN);
  matchload();
  waitForMotion();
  waitArmDown(800);  // normally long done
}

// Drop and let go.  A level at the bottom (front LEVEL_1, height 0) has no room to drop - score() only opens the claw
// there, so this gives it RELEASE_MS to let go before driving off, like the drop does
void scorePin() {
  pros::delay(SETTLE_BEFORE_SCORE_MS);
  bool onlyOpens = lift.targetHeight() <= lift.ZERO_HEIGHT + lift.scoreTolerance;
  lift.score();
  if (onlyOpens) pros::delay(RELEASE_MS);
  liftWait("score", 1000);
  pros::delay(AFTER_SCORE_MS);
}

// ---------------------------------------------------------------------------
// Matchload cycles
// ---------------------------------------------------------------------------

enum Goal { GOAL1_BACK,
            GOAL2_BACK,
            GOAL2_FRONT };

void matchloadCycle(Goal goal, Lift::LiftState level) {
  char name[48];
  snprintf(name, sizeof(name), "matchload %s %s",
           goal == GOAL1_BACK ? "goal 1 back" : goal == GOAL2_BACK ? "goal 2 back"
                                                                   : "goal 2 front",
           Lift::stateName(level));
  telemetry.step(name);

  toLoader();
  loaderGrab();

  if (goal == GOAL2_FRONT) {
    // Facing the loader, goal 2's front is behind and to the left - back out, turn, and drive at it
    startMove({Move::DRIVE, -12, 0, 0, 0, 1500, CURVE_V, false});
    waitUntilTraveled(PULL_OUT_IN);
    lift.setLevel(level, false);
    waitForMotion();
    Pose approach = along(G2_FRONT, -FRONT_STRAIGHT_IN);
    turnToPoint(approach.x, approach.y, 1, 1200);
    boomerang(approach.x, approach.y, 1, G2_FRONT.heading, DLEAD, 2000, false, CURVE_V);
    liftWait("lift to goal 2 front level", 2000, true);
    moveToPoint(G2_FRONT.x, G2_FRONT.y, 1, 2000, true, FRONT_V);
    scorePin();
  } else {
    // Back out and round into the goal in one curve.  The lift starts once the pin's clear of the loader
    Pose target = goal == GOAL1_BACK ? G1_BACK : G2_BACK;
    Pose approach = along(target, STRAIGHT_IN);
    startMove({Move::BOOMERANG, approach.x, approach.y, -1, target.heading, 3000, CURVE_V, false});
    waitUntilTraveled(PULL_OUT_IN);
    lift.setLevel(level, true);
    waitForMotion();
    liftWait("lift to back level", 3000, true);  // usually there already - the curve takes longer than the lift
    backIntoGoal(target);
    scorePin();
  }
}

// ---------------------------------------------------------------------------
// Opening: preload on goal 1 at LEVEL_1, then the two ground pins onto goal 1 at LEVEL_2 and LEVEL_3, all from the
// front
// ---------------------------------------------------------------------------

void opening() {
  setPose(START.x, START.y, START.heading);
  telemetry.step("spinner");
  toggleMotor.move(127);
  pros::delay(SPINNER_MS);
  toggleMotor.move(0);

  // Off the wall turning to face up the field (old: back 15.8 in, stop, turn 87, stop), then curve onto goal 1
  telemetry.step("preload to goal 1");
  startMove({Move::SWING, 0, 0, -1, 127, 800, DRIVE_V, false});
  waitUntilTurned(PRELOAD_ARM_TURN_DEG);
  lift.setLevel(Lift::LEVEL_1, false);
  waitForMotion();
  boomerang(PRELOAD.x, PRELOAD.y, 1, PRELOAD.heading, DLEAD, 2750, true, DRIVE_V);
  liftWait("preload LEVEL_1", 750, true);
  pros::delay(PRELOAD_SETTLE_MS);
  claw.open();
  pros::delay(200);  // let it go before backing off
  resetPositionFront();

  telemetry.step("ground pin 1 -> goal 1 LEVEL_2");
  matchload();
  backOffToward(PIN1.x, PIN1.y);
  claw.autocloseAt(PIN1.x, PIN1.y, PIN_TIMEOUT_MS, 1.5);
  moveToPointSlowdown(PIN1.x, PIN1.y, 1, 2000, SLOW_IN, DRIVE_V, PIN_V);
  while (claw.waiting()) pros::delay(10);
  pros::delay(GRIP_MS);
  lift.setLevel(Lift::LEVEL_2, false);
  turnToPoint(PIN1_SCORE_AIM.x, PIN1_SCORE_AIM.y, 1, 1200);  // the lift's still going up - the turn covers it
  driveIntoGoal(PIN1_SCORE_IN, PIN1_SLOW_IN, LEVEL2_V);
  lift.score();
  liftWait("score LEVEL_2", 1000);

  telemetry.step("ground pin 2 -> goal 1 LEVEL_3");
  // Straight back and a settled turn - a reverse arc here (backOffToward) swings ~35 deg past and is no faster
  driveTo(-8, 1000, false, DRIVE_V);
  matchload();
  claw.open();
  turnToPoint(PIN2_TURN.x, PIN2_TURN.y, 1, 1000);
  claw.autocloseAt(PIN2.x, PIN2.y, PIN_TIMEOUT_MS, 1.5);
  moveToPointSlowdown(PIN2.x, PIN2.y, 1, 5500, SLOW_IN, DRIVE_V, PIN_V);
  while (claw.waiting()) pros::delay(10);
  pros::delay(GRIP_MS);
  lift.setLevel(Lift::LEVEL_3, false);
  turnToPoint(PIN2_SCORE_AIM.x, PIN2_SCORE_AIM.y, 1, 1200);
  driveIntoGoal(PIN2_SCORE_IN, PIN2_SLOW_IN, LEVEL3_V);
  liftWait("lift to LEVEL_3", 1000, true);
  lift.score();
  liftWait("score LEVEL_3", 1200);
  pros::delay(GOAL1_PIN3_AFTER_SCORE_MS);
}

// ---------------------------------------------------------------------------
// Park: up the side, press the spinner, back into the park zone
// ---------------------------------------------------------------------------

void park() {
  telemetry.step("park");
  // Off goal 2 forward first - straight back would run into it - then back up the side wall
  lift.setHeight(lift.MATCHLOADING_HEIGHT);
  moveToPoint(PARK_CLEAR.x, PARK_CLEAR.y, 1, 1200, false, CURVE_V);
  boomerang(PARK_WALL_APPROACH.x, PARK_WALL_APPROACH.y, -1, 200, DLEAD, 3000, false, CURVE_V);
  // Chained into the push - the wall squares it up.  correct_angle from the heading: see backOffToward()
  correct_angle = heading();
  turnToAngle(90, 1200, false, DRIVE_V);
  toggleMotor.move(127);
  correct_angle = 90;
  startMove({Move::DRIVE, PARK_SPINNER_PUSH_IN, 0, 0, 0, 1000, DRIVE_V, true});
  // Stopped against the spinner wall -> hold there SPINNER_MS while it flips, still pushing
  double startTraveled = odom_traveled_in;
  int stillMs = 0;
  while (isMotionRunning() && stillMs < STOPPED_MS) {
    bool moving = odom_speed_ips >= STOPPED_IPS || odom_traveled_in - startTraveled < 2;
    stillMs = moving ? 0 : stillMs + 10;
    pros::delay(10);
  }
  pros::delay(SPINNER_MS - 100);
  cancelMotion();
  waitForMotion();
  toggleMotor.move(0);
  driveTo(-PARK_BACK_IN, 2500, true, 12);
}

}  // namespace

void old_skills() {
  // Skills lift and drive settings - put back at the end, for driver
  const int normalDropSpeed = lift.scoreDropSpeed;
  const int normalReleaseMs = lift.scoreReleaseTime;
  const double normalMinOutput = min_output;
  lift.scoreDropSpeed = SCORE_DROP_SPEED;
  lift.scoreReleaseTime = RELEASE_MS;
  lift.pivotSpeed = 127;
  min_output = SKILLS_MIN_OUTPUT;

  opening();
  resetPositionLeft();
  resetPositionBack();
  matchloadCycle(GOAL1_BACK, Lift::LEVEL_4);
  matchloadCycle(GOAL1_BACK, Lift::LEVEL_5);
  matchloadCycle(GOAL1_BACK, Lift::LEVEL_6);
  matchloadCycle(GOAL2_FRONT, Lift::LEVEL_1);
  matchloadCycle(GOAL2_FRONT, Lift::LEVEL_2);
  matchloadCycle(GOAL2_BACK, Lift::LEVEL_3);
  matchloadCycle(GOAL2_BACK, Lift::LEVEL_4);
  park();

  lift.scoreDropSpeed = normalDropSpeed;
  lift.scoreReleaseTime = normalReleaseMs;
  min_output = normalMinOutput;
}

void skillz() {
  // Skills lift and drive settings - put back at the end, for driver
  const int normalDropSpeed = lift.scoreDropSpeed;
  const int normalReleaseMs = lift.scoreReleaseTime;
  const double normalMinOutput = min_output;
  lift.scoreDropSpeed = SCORE_DROP_SPEED;
  lift.scoreReleaseTime = RELEASE_MS;
  lift.pivotSpeed = 127;
  min_output = SKILLS_MIN_OUTPUT;

  // Start against the south wall facing 180 deg
  setPose(0, -64, 180);

  // Spin the toggle first: gently press forward into the wall while dropping the toggle, then back off
  telemetry.step("toggle");
  togglePiston.set(false);
  driveChassis(6.0, 6.0);  // 50% power (6 V of 12 V max) forward into the wall while the toggle drops
  pros::delay(300);
  // Back off -> (0, -57, 180).  The arm starts at the back: once it's clear of the wall it homes against its down stop,
  // through the backup and the turn below
  startMove({Move::DRIVE, -6, 0, 0, 0, 700, 7, true});
  waitUntilTraveled(ARM_HOME_AFTER_IN);
  lift.homeArm();
  waitForMotion();
  togglePiston.set(true);

  // Lift up a little first so the arm/claw clears, bring the arm out, then lower back to preload height (520)
  telemetry.step("preload to goal 1");
  lift.setHeight(650);
  lift.waitUntilCompletion(500);
  clawPivotPiston.set(true);
  lift.setPivot(65);  // goes there once the arm's homed - nothing waits for it
  pros::delay(200);
  lift.setHeight(520);  // raised higher to clear peg cleanly before dropping (was 400)
  moveToPoint(0, -48, -1, 1000, true, 8);  // drive backwards to (0, -48)
  turnToAngle(90, 750, true, 8);           // face +x straight toward Goal 1 peg

  // Approach to 6.5 in off the peg pose (19.0, -48), then seat gently at 4 V like sawp()
  moveToPoint(12.5, -48, 1, 1200, false, 8);
  driveTo(6.5, 600, true, 4);  // -> (19.0, -48, 90)

  // Drop & release preload (same sequence as sawp.cpp)
  lift.setHeight(50);
  pros::delay(400);
  clawPiston.set(true);
  pros::delay(200);
  lift.setHeight(520);
  lift.waitUntilCompletion(500);

  // Rest of skills using the old skills points & matchload cycles
  resetPositionFront();

  telemetry.step("ground pin 1 -> goal 1 LEVEL_2");
  matchload();
  backOffToward(PIN1.x, PIN1.y);
  claw.autocloseAt(PIN1.x, PIN1.y, PIN_TIMEOUT_MS, 1.5);
  moveToPointSlowdown(PIN1.x, PIN1.y, 1, 2000, SLOW_IN, DRIVE_V, PIN_V);
  while (claw.waiting()) pros::delay(10);
  pros::delay(GRIP_MS);
  lift.setLevel(Lift::LEVEL_2, false);
  turnToPoint(PIN1_SCORE_AIM.x, PIN1_SCORE_AIM.y, 1, 1200);
  driveIntoGoal(PIN1_SCORE_IN, PIN1_SLOW_IN, LEVEL2_V);
  lift.score();
  liftWait("score LEVEL_2", 1000);

  telemetry.step("ground pin 2 -> goal 1 LEVEL_3");
  driveTo(-8, 1000, false, DRIVE_V);
  matchload();
  claw.open();
  turnToPoint(PIN2_TURN.x, PIN2_TURN.y, 1, 1000);
  claw.autocloseAt(PIN2.x, PIN2.y, PIN_TIMEOUT_MS, 1.5);
  moveToPointSlowdown(PIN2.x, PIN2.y, 1, 5500, SLOW_IN, DRIVE_V, PIN_V);
  while (claw.waiting()) pros::delay(10);
  pros::delay(GRIP_MS);
  lift.setLevel(Lift::LEVEL_3, false);
  turnToPoint(PIN2_SCORE_AIM.x, PIN2_SCORE_AIM.y, 1, 1200);
  driveIntoGoal(PIN2_SCORE_IN, PIN2_SLOW_IN, LEVEL3_V);
  liftWait("lift to LEVEL_3", 1000, true);
  lift.score();
  liftWait("score LEVEL_3", 1200);
  pros::delay(GOAL1_PIN3_AFTER_SCORE_MS);

  resetPositionLeft();
  resetPositionBack();
  matchloadCycle(GOAL1_BACK, Lift::LEVEL_4);
  matchloadCycle(GOAL1_BACK, Lift::LEVEL_5);
  matchloadCycle(GOAL1_BACK, Lift::LEVEL_6);
  matchloadCycle(GOAL2_FRONT, Lift::LEVEL_1);
  matchloadCycle(GOAL2_FRONT, Lift::LEVEL_2);
  matchloadCycle(GOAL2_BACK, Lift::LEVEL_3);
  matchloadCycle(GOAL2_BACK, Lift::LEVEL_4);
  park();

  lift.scoreDropSpeed = normalDropSpeed;
  lift.scoreReleaseTime = normalReleaseMs;
  min_output = normalMinOutput;
}
