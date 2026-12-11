// Skills - the EZ-Template skillz() route on RW's motions.  Where the old route stopped, turned in place and stopped
// again, this one curves (boomerang) at CURVE_V and only stops where it has to: the spinner, grabbing a pin, scoring,
// and where the robot has to change direction.  The lift moves while the robot drives.
//
// Positions are field-centered with the walls at ±70.25 (RW).  EZ's distance resets put the walls at ±72, so numbers
// measured off a wall moved 1.75 in toward the center from the old code's (in the comments) - re-check these on the
// field before trusting them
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
constexpr Pose START{-0.5, -63.25, 180};      // against the wall at the spinner.  Old (-0.5, -65)
constexpr Pose PRELOAD{18.2, -47.45, 90};     // setting the preload on goal 1 from the front.  Old (18.2, -49.2)
constexpr Pose PIN1{24.25, -29.75, 0};        // ground pin 1, robot center at the grab.  Old (26, -31.5)
constexpr Pose PIN1_SCORE_AIM{26.95, -46.25, 0};  // turn toward this, then drive into goal 1.  Old (28.7, -48)
constexpr double PIN1_SCORE_IN = 20;
constexpr Pose PIN2_TURN{47.25, -47.25, 0};   // turn toward this, then to the pin.  Old (49, -49)
constexpr Pose PIN2{48.55, -50.55, 0};        // ground pin 2.  Old (50.3, -52.3), then 2 in on
constexpr Pose PIN2_SCORE_AIM{29.25, -53.95, 0};  // old (31, -55.7)
constexpr double PIN2_SCORE_IN = 24;

constexpr double LANE_X = 59.25;              // the loader lane.  Old 61
constexpr double LANE_TOP_Y = -42;            // curves into the loader hand off to the straight here
constexpr double LOADER_CONTACT_Y = -56.85;   // odom y pressed against the loader with a pin.  Old -58.6
constexpr double LOADER_PAST_IN = 2;          // the drive into the loader aims this far past contact

// Backed against a goal - where run 329's robot stopped against it, not the old code's targets
constexpr Pose G1_BACK{23.45, -45.35, 95};    // old ~(25.2, -47.1)
constexpr Pose G2_BACK{47.85, -22.75, 161};   // old (49.6, -24.5)
constexpr Pose G2_FRONT{49.75, -29.25, 330};  // setting a pin on goal 2 from the front.  Old (51.5, -31)
constexpr double GOAL_PAST_IN = 2;            // back-ins aim this far past contact and stop on it
constexpr double STRAIGHT_IN = 10;            // straight run at the end of each curve into a goal
constexpr double FRONT_STRAIGHT_IN = 8;       // goal 2 front: the curve lines up this far out, then the slow straight.
                                              // Closer and the straight's inside moveToPoint's 8 in no-steer zone - the
                                              // pin lands ~2 in off.  The curve still hands off at speed
constexpr double FRONT_BACK_OFF_IN = 6;       // back off goal 2's front before turning toward the loader
constexpr double REVERSE_CURVE_ROOM_IN = 15;  // backing round to face down the lane takes this much room across
constexpr double FRONT_HANDOFF_DOWN_IN = 6;   // ...and from there hands off to the straight this far below LANE_TOP_Y

constexpr Pose PARK_CLEAR{52.25, -32.15, 0};  // off goal 2 before curving up the side.  Old: 13 in forward
constexpr Pose PARK_WALL_APPROACH{61.5, 8, 0};  // old (68.4, 10) - stays off the wall, it jammed at old x 67
constexpr double PARK_SPINNER_PUSH_IN = 8;
constexpr double PARK_BACK_IN = 52;

// ---------------------------------------------------------------------------
// Speeds (volts) and timing
// ---------------------------------------------------------------------------
constexpr double CURVE_V = 10;      // curves between the goals and the loader, and the fast part of the straights after
constexpr double DRIVE_V = 12;      // straight runs and in-place turns in the opening
// Contact speeds - the last SLOW_IN before the loader, a goal or a pin.  The rest of each straight is at CURVE_V or
// DRIVE_V, so the robot hits things exactly as hard as before and only gets there sooner
constexpr double LOADER_V = 4.5;    // into the loader.  Old code: 40 of 127 (3.8 V)
constexpr double BACK_IN_V = 5.5;   // back into a goal.  Old code: 50 of 127 (4.7 V) for the last 12 in
constexpr double FRONT_V = 4.5;     // setting a pin from the front.  Old code: 40 of 127 (3.8 V) for the last 8 in
constexpr double PIN_V = 6.5;       // onto a ground pin - the claw autoclose was tuned at the old 70 of 127 (6.6 V)
constexpr double LEVEL1_V = 8;      // into goal 1's front scoring LEVEL_1.  Old code: 85 of 127 (8 V) the whole way
constexpr double SLOW_IN = 3;       // slows from 10-12 V in under 2 in.  The loader's ~3 in longer: the curve onto the
                                    // lane hands off ~3 in early
constexpr double DLEAD = 0.55;
constexpr double SKILLS_MIN_OUTPUT = 5;  // chained motions hand off at this - the template's 10 overshoots the slow straights

constexpr int SPINNER_MS = 550;
constexpr int GRIP_MS = 150;            // claw closed -> pull the pin out.  The drive keeps pushing in meanwhile
constexpr int LOADER_TIMEOUT_MS = 1800; // no pin by then -> close and pull out anyway
constexpr int PIN_TIMEOUT_MS = 1500;
constexpr double PULL_OUT_IN = 4;       // the pin's clear of the loader -> start the lift
constexpr double ARM_CLEAR_IN = 3;     // off a goal this far -> swing the arm for the loader without dragging the pin
constexpr double BACK_OFF_STRAIGHT_IN = 3;  // straight off a goal's front before reverse-arcing round to the next pin
constexpr double PRELOAD_ARM_TURN_DEG = 40;  // swinging off the start wall: the front's clear of it -> swing the arm out
constexpr int SETTLE_BEFORE_SCORE_MS = 100;
constexpr int AFTER_SCORE_MS = 50;     // claw open RELEASE_MS + this before driving off, so it doesn't drag the pin
constexpr int PRELOAD_SETTLE_MS = 200; // at goal 1 with the preload, before letting go
constexpr int GOAL1_PIN3_AFTER_SCORE_MS = 450;  // goal 1's LEVEL_2 ground pin, before backing off.  Old code: was 200
constexpr int RELEASE_MS = 120;         // lift.scoreReleaseTime during skills
constexpr int SCORE_DROP_SPEED = 90;
constexpr int STOPPED_MS = 60;          // back-in: under STOPPED_IPS this long counts as against the goal
constexpr double STOPPED_IPS = 1.5;
constexpr double GRAB_TOLERANCE_IN = 2.0;  // closes this close to loader contact if the sensor hasn't already

constexpr double GOAL2_PIN2_PICKUP_UP = 60;  // goal 2's front LEVEL_1 pin: lift higher picking it up...
constexpr double GOAL2_PIN2_ARM_DOWN = 8;    // ...arm under where it held at the last grab...
constexpr double GOAL2_PIN2_SCORE_UP = 50;   // ...and higher scoring it
constexpr double GOAL2_PIN2_ARM_UP = 4;      // arm at FRONT_LEVEL_ANGLE + this setting it
constexpr double GOAL1_PIN5_HEIGHT_UP = 100; // goal 1's LEVEL_5 pin: higher, with the arm flatter
constexpr double GOAL1_PIN5_ARM_DOWN = 5;

double matchloadArmDeg = 0;  // where the arm held at the last loader grab (it's pushed into the hardstop there)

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
  enum Kind { BOOMERANG, DRIVE, SWING } kind;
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
  if (fastIn > 0 && driveUntilStopped(-fastIn, CURVE_V, false)) return;  // met the goal early
  driveUntilStopped(-std::hypot(aim.x - x_pos, aim.y - y_pos), BACK_IN_V, true);
}

// Forward to (x, y) steering at it: fastVolts, then slowVolts for the last SLOW_IN.  For short legs with no heading
// to finish on (the ground pins) - moveToPoint stops steering 8 in out, so a fast leg that ends close loses the
// steering for the rest.  Where the heading at the end matters, curve to SLOW_IN out instead
void moveFastThenSlow(double x, double y, double fastVolts, double slowVolts) {
  double d = std::hypot(x - x_pos, y - y_pos);
  if (d > SLOW_IN + 1) {
    double k = (d - SLOW_IN) / d;
    moveToPoint(x_pos + (x - x_pos) * k, y_pos + (y - y_pos) * k, 1, 2000, false, fastVolts);
  }
  moveToPoint(x, y, 1, 2000, true, slowVolts);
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
  if (grabbed)
    matchloadArmDeg = lift.armAngle();
  else
    telemetry.alert("no matchload after %d ms - pulling out", LOADER_TIMEOUT_MS);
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

// The arm's swung down for the loader: within 5 deg of FRONT_ANGLE, or past it pushing into the hardstop.  (Not
// lift.waitUntilCompletion - that wants the arm within 5 deg, and it can sit further into the hardstop than that)
void waitArmDown(int timeoutMs) {
  uint32_t start = pros::millis();
  while (lift.armAngle() < lift.FRONT_ANGLE - 5 && pros::millis() - start < timeoutMs) pros::delay(10);
  logLiftWait("arm down for the loader", start);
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
// until the robot's ARM_CLEAR_IN off the goal, so it doesn't drag the pin it just let go of, then swings at full power
// with matchloadDriver().  (set(MATCHLOADING) waits for the lift to get under MATCHLOADING_PIVOT_HEIGHT, then swings
// at matchloadPushPower - from a back level that's ~2.7 s, longer than the drive.)  fullSwing false: set()'s gentle
// swing, for a pickup angle with no hardstop to stop a full-power one
void toLoader(bool fullSwing) {
  lift.setHeight(lift.MATCHLOADING_HEIGHT);
  claw.open();
  runAsync(toLoaderLane);
  waitUntilTraveled(ARM_CLEAR_IN);
  if (fullSwing)
    lift.matchloadDriver();
  else
    lift.set(Lift::MATCHLOADING);
  waitForMotion();
  waitArmDown(800);  // normally long done
}

void setLevel(int level, bool back) {
  if (level == 0) return;  // set by the caller
  static const Lift::LiftState levels[] = {Lift::ZERO, Lift::LEVEL_1, Lift::LEVEL_2, Lift::LEVEL_3, Lift::LEVEL_4,
                                           Lift::LEVEL_5};
  lift.setLevel(levels[level], back);
}

void scorePin() {
  pros::delay(SETTLE_BEFORE_SCORE_MS);
  lift.score();
  liftWait("score", 1000);
  pros::delay(AFTER_SCORE_MS);
}

// ---------------------------------------------------------------------------
// Matchload cycles
// ---------------------------------------------------------------------------

enum Goal { GOAL1_BACK, GOAL2_BACK, GOAL2_FRONT };

void matchloadCycle(Goal goal, int level) {
  char name[48];
  snprintf(name, sizeof(name), "matchload %s level %d",
           goal == GOAL1_BACK ? "goal 1 back" : goal == GOAL2_BACK ? "goal 2 back" : "goal 2 front", level);
  telemetry.step(name);

  // Goal 2's front LEVEL_1 pin picks up and scores higher, and goal 1's LEVEL_5 higher with the arm flatter.
  // Put back at the end
  const double matchloadHeight = lift.MATCHLOADING_HEIGHT, level1Height = lift.LEVEL_1_HEIGHT;
  const double frontAngle = lift.FRONT_ANGLE, backLevel5 = lift.BACK_LEVEL_5_HEIGHT, backAngle = lift.BACK_ANGLE;
  const int pushTime = lift.matchloadPushTime;
  bool goal2Pin2 = goal == GOAL2_FRONT && level == 1;
  bool goal1Pin5 = goal == GOAL1_BACK && level == 5;
  if (goal2Pin2) {
    lift.MATCHLOADING_HEIGHT += GOAL2_PIN2_PICKUP_UP;
    // From where the arm really held at the last grab.  More than 6 deg off FRONT_ANGLE isn't the hardstop
    double held = std::abs(matchloadArmDeg - frontAngle) <= 6 ? matchloadArmDeg : frontAngle;
    lift.FRONT_ANGLE = held - GOAL2_PIN2_ARM_DOWN;
    lift.matchloadPushTime = 0;  // no hardstop at this angle - don't push past it
    lift.LEVEL_1_HEIGHT += GOAL2_PIN2_SCORE_UP;
  }
  if (goal1Pin5) {
    lift.BACK_LEVEL_5_HEIGHT += GOAL1_PIN5_HEIGHT_UP;
    lift.BACK_ANGLE -= GOAL1_PIN5_ARM_DOWN;
  }

  toLoader(!goal2Pin2);  // goal 2's front LEVEL_1 pickup angle has no hardstop to stop a full-power swing
  loaderGrab();

  if (goal == GOAL2_FRONT) {
    // Facing the loader, goal 2's front is behind and to the left - back out, turn, and drive at it
    startMove({Move::DRIVE, -12, 0, 0, 0, 1500, CURVE_V, false});
    waitUntilTraveled(PULL_OUT_IN);
    setLevel(level, false);
    waitForMotion();
    Pose approach = along(G2_FRONT, -FRONT_STRAIGHT_IN);
    turnToPoint(approach.x, approach.y, 1, 1200);
    boomerang(approach.x, approach.y, 1, G2_FRONT.heading, DLEAD, 2000, false, CURVE_V);
    liftWait("lift to goal 2 front level", 2000);
    if (level == 1) lift.setPivot(lift.FRONT_LEVEL_ANGLE + GOAL2_PIN2_ARM_UP);
    moveToPoint(G2_FRONT.x, G2_FRONT.y, 1, 2000, true, FRONT_V);
    scorePin();
  } else {
    // Back out and round into the goal in one curve.  The lift starts once the pin's clear of the loader
    Pose target = goal == GOAL1_BACK ? G1_BACK : G2_BACK;
    Pose approach = along(target, STRAIGHT_IN);
    startMove({Move::BOOMERANG, approach.x, approach.y, -1, target.heading, 3000, CURVE_V, false});
    waitUntilTraveled(PULL_OUT_IN);
    setLevel(level, true);
    waitForMotion();
    liftWait("lift to back level", 3000);  // usually there already - the curve takes longer than the lift
    backIntoGoal(target);
    scorePin();
  }

  if (goal2Pin2) {
    lift.MATCHLOADING_HEIGHT = matchloadHeight;
    lift.LEVEL_1_HEIGHT = level1Height;
    lift.FRONT_ANGLE = frontAngle;
    lift.matchloadPushTime = pushTime;
  }
  if (goal1Pin5) {
    lift.BACK_LEVEL_5_HEIGHT = backLevel5;
    lift.BACK_ANGLE = backAngle;
  }
}

// Goal 2's first front pin goes on with the lift partway up (level 0 in the old code) and is let go, not scored
void goal2FirstPin() {
  telemetry.step("matchload goal 2 front level 0");
  toLoader(true);
  loaderGrab();

  startMove({Move::DRIVE, -12, 0, 0, 0, 1500, CURVE_V, false});
  waitUntilTraveled(PULL_OUT_IN);
  lift.setHeight(750);
  lift.setPivot(268);
  waitForMotion();
  Pose approach = along(G2_FRONT, -FRONT_STRAIGHT_IN);
  turnToPoint(approach.x, approach.y, 1, 1200);
  boomerang(approach.x, approach.y, 1, G2_FRONT.heading, DLEAD, 2000, false, CURVE_V);
  moveToPoint(G2_FRONT.x, G2_FRONT.y, 1, 2000, true, FRONT_V);
  lift.setHeight(500);
  pros::delay(250);
  claw.open();
  pros::delay(200);
}

// ---------------------------------------------------------------------------
// Opening: preload on goal 1, then the two ground pins onto goal 1 at LEVEL_1 and LEVEL_2
// ---------------------------------------------------------------------------

void opening() {
  setPose(START.x, START.y, START.heading);
  telemetry.step("spinner");
  toggleMotor.move(127);
  pros::delay(SPINNER_MS);
  toggleMotor.move(0);

  // Off the wall turning to face up the field (old: back 15.8 in, stop, turn 87, stop), then curve onto goal 1
  telemetry.step("preload to goal 1");
  startMove({Move::SWING, 0, 0, -1, 90, 1200, DRIVE_V, false});
  lift.setHeight(320);
  waitUntilTurned(PRELOAD_ARM_TURN_DEG);
  lift.setPivot(295);
  waitForMotion();
  boomerang(PRELOAD.x, PRELOAD.y, 1, PRELOAD.heading, DLEAD, 2500, true, DRIVE_V);
  liftWait("preload height", 750, true);
  pros::delay(PRELOAD_SETTLE_MS);
  claw.open();
  pros::delay(200);  // let it go before backing off
  resetPositionFront();

  telemetry.step("ground pin 1 -> goal 1 LEVEL_1");
  lift.matchloadDriver();
  backOffToward(PIN1.x, PIN1.y);
  claw.autocloseAt(PIN1.x, PIN1.y, PIN_TIMEOUT_MS, 1.5);
  moveFastThenSlow(PIN1.x, PIN1.y, DRIVE_V, PIN_V);
  while (claw.waiting()) pros::delay(10);
  pros::delay(GRIP_MS);
  lift.set(Lift::LEVEL_1);
  turnToPoint(PIN1_SCORE_AIM.x, PIN1_SCORE_AIM.y, 1, 1200);  // the lift's still going up - the turn covers it
  driveTo(PIN1_SCORE_IN - SLOW_IN, 2000, false, DRIVE_V);
  driveTo(SLOW_IN, 1000, true, LEVEL1_V);
  lift.score();
  liftWait("score LEVEL_1", 1000);

  telemetry.step("ground pin 2 -> goal 1 LEVEL_2");
  // Straight back and a settled turn - a reverse arc here (backOffToward) swings ~35 deg past and is no faster
  driveTo(-8, 1000, false, DRIVE_V);
  lift.matchloadDriver();
  claw.open();
  turnToPoint(PIN2_TURN.x, PIN2_TURN.y, 1, 1000);
  claw.autocloseAt(PIN2.x, PIN2.y, PIN_TIMEOUT_MS, 1.5);
  moveFastThenSlow(PIN2.x, PIN2.y, DRIVE_V, PIN_V);
  while (claw.waiting()) pros::delay(10);
  pros::delay(GRIP_MS);
  lift.set(Lift::LEVEL_2);
  turnToPoint(PIN2_SCORE_AIM.x, PIN2_SCORE_AIM.y, 1, 1200);
  driveTo(PIN2_SCORE_IN, 2500, true, 7);
  liftWait("lift to LEVEL_2", 1000);
  lift.score();
  liftWait("score LEVEL_2", 1200);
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

void skills() {
  // Skills lift and drive settings - put back at the end, for driver
  const double normalPushTolerance = lift.matchloadPushTolerance;
  const int normalDropSpeed = lift.scoreDropSpeed;
  const int normalReleaseMs = lift.scoreReleaseTime;
  const double normalMinOutput = min_output;
  lift.matchloadPushTolerance = 1;
  lift.scoreDropSpeed = SCORE_DROP_SPEED;
  lift.scoreReleaseTime = RELEASE_MS;
  lift.pivotSpeed = 127;
  min_output = SKILLS_MIN_OUTPUT;

  opening();
  resetPositionLeft();
  resetPositionBack();
  matchloadCycle(GOAL1_BACK, 3);
  matchloadCycle(GOAL1_BACK, 4);
  matchloadCycle(GOAL1_BACK, 5);
  goal2FirstPin();
  matchloadCycle(GOAL2_FRONT, 1);
  matchloadCycle(GOAL2_BACK, 2);
  matchloadCycle(GOAL2_BACK, 3);
  park();

  lift.matchloadPushTolerance = normalPushTolerance;
  lift.scoreDropSpeed = normalDropSpeed;
  lift.scoreReleaseTime = normalReleaseMs;
  min_output = normalMinOutput;
}
