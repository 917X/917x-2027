// Skills V2 - a six-high stack on red goal 1, for the robot as the simulator builds it from its CAD (sim/robot.glb).
//
// Override counts a Pin as Placed when it's nested in a Goal, or in a Cup nested on a Placed Pin (SC2), so a stack
// starts with a bare Pin in the Goal and grows a Pin-and-Cup combo at a time.  The preload is the bare Pin.  Then the
// two combos standing on the field in our quadrant, each grabbed and carried straight onto the stack, then the east
// loader's.
//
// Everything goes on from the front: the arm on its front stop (swung up for the top level), the Goal's base in the
// gap between the drive rails at the claw end, the claw over the stack.  The lift sets the height.
//
// The drive is one controller (lineDrive): along a line, steering back onto it, turning in place first when it's
// pointed well away from it.  Moves that don't end at a goal or a pin hand off to the next without stopping.
//
// Positions are field-centered with the walls at ±70.25 (RW)
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "rw-config.h"

namespace {

// ---------------------------------------------------------------------------
// The field
// ---------------------------------------------------------------------------
constexpr double START_X = -0.5, START_Y = -63.25, START_HEADING = 180;  // against the south wall at the toggle
constexpr double START_PRESSED_Y = -63.6;  // pressed into the wall (simulator: -63.56 to -63.67)
constexpr double GOAL_X = 23.5, GOAL_Y = -47.1;                         // red goal 1
constexpr double GOAL_TOP = 3.23;
// The (yellow) combos standing in our quadrant: south of goal 1 (its level 2), on the diagonal between the red goals
// (its level 3), north of goal 1 (goal 2's level 2).  The blue/red ones at (0, -23.5) and (23.5, 0) aren't ours
constexpr double NORTH_COMBO_X = 23.5, NORTH_COMBO_Y = -23.5;
constexpr double SOUTH_COMBO_X = 23.55, SOUTH_COMBO_Y = -68.6;
constexpr double DIAGONAL_COMBO_X = 47.1, DIAGONAL_COMBO_Y = -50.1;
// The south combo stands 1.6 in off the south wall between two bare Cups, 21.5 in south of goal 1: turning in place
// near it, a corner (9.9 in out) sweeps goal 1's base, the wall or a Cup.  So it's grabbed from the north-north-west
// (steeper, a front corner meets the wall), backed straight out onto goal 1's row west of it (SOUTH_CARRY), turning a
// little on the way, and carried on from the west
constexpr double SOUTH_GRAB_HEADING = 154;
// Grabbing a combo between two bare Cups, the claw's this far up: with the lift down the jaws (5-8 in up) closing
// swept the Cup beside it (its top 6.46 in up) onto the robot's side, and the robot carried it on to the goal (and
// the combo tipped over there, or the next grab missed).  At 1.5 in a jaw still caught a Cup's rim backing out, 1 s
constexpr double CUPPED_GRIP_UP_IN = 2.0;
// Grabbing a combo on the field (grabSensed): the field puts it up to 1 in from its drawing, and the jaws take its Pin
// 6.0-9.8 in out; stopping 9.4 out (grabCombo), a combo further than drawn was past the jaws.  So it creeps on until
// the claw's sensor sees the Pin, at most GRAB_SEEK_MAX_IN - pushing the combo on, upright, when it's nearer than drawn
// (simulator, 20 seeds: Pins 7.2-8.6 in out when the claw closed)
constexpr double GRAB_SEEK_IN = 1.5, GRAB_SEEK_MAX_IN = 3.5, GRAB_CREEP_V = 3, GRAB_CREEP_V_PER_DEG = 0.1;
constexpr int32_t GRAB_SEE_MM = 45;
// The ground pin (the diagonal combo): this much further in than the sensor or GRAB_SEEK_MAX_IN would stop it
constexpr double DIAGONAL_GRAB_MORE_IN = 1;
constexpr double DIAGONAL_GRAB_LOWER = 40;  // and the lift this much lower than the other pickups (sensor degrees)
// Slower than GRAB_BLOCKED_IPS for GRAB_BLOCKED_MS, it's against the wall and as close as it gets: it closes.  At the
// south wall it stopped with the Pin 78-86 mm off, never under GRAB_SEE_MM, and pushed there (runs 35-36, Dec 30).  The
// diagonal combo, closed on at 86 mm, was held (run 34)
constexpr double GRAB_BLOCKED_IPS = 1;
constexpr int GRAB_BLOCKED_MS = 150;
constexpr uint32_t GRAB_CREEP_MAX_MS = 1000;  // creeping this long, it closes anyway: blocked at the wall, it pushed there until
                                              // the end of auton (run 32, Dec 30)
// (Backing out to (8, -47), the real robot got stuck on goal 1.  Much further west than this it's over 20 deg off the way
// it grabbed, and turns by the wall instead of backing)
constexpr double SOUTH_CARRY_X = 7, SOUTH_CARRY_Y = -50;
// The diagonal combo's grabbed from the west-north-west, from the west of goal 1 round its north side (DIAGONAL_VIA,
// handed off DIAGONAL_VIA_CHAIN_IN out still at speed - 1 V/in slows it only in the last 12 in).  South of goal 1,
// between it and the south combo's Cups, it'd have 1.7 in either side.  Along the diagonal (135) the line runs over the north combo; under ~120 it comes
// within the robot's half-width of goal 1.  Clear of goal 1's base by 1.4 in, of the north combo by 2 in
// (125 with the combo at y -47.1; 2 in further south, 130 clears goal 1's base by the same)
constexpr double DIAGONAL_GRAB_HEADING = 132;
constexpr double DIAGONAL_GRAB_V = 9;  // driving in to it, instead of TRAVEL_V (12)
constexpr double DIAGONAL_VIA_X = 18, DIAGONAL_VIA_Y = -36;
constexpr double DIAGONAL_VIA_V_PER_IN = 1, DIAGONAL_VIA_CHAIN_IN = 4;
// Through a waypoint (passThrough) it needn't slow onto the hand-off: 1.5 V/in, full speed until 8 in out
constexpr double WAYPOINT_V_PER_IN = 1.5;

constexpr double LANE_X = 58.76;         // the east loader's chute - the lane down to it
constexpr double LOADER_PIN_Y = -68.34;  // its match load
// Into the loader without stopping: straight (backwards, from goal 1) to the lane's entry, handing off still moving,
// turned on the spot to within LANE_TURN_DONE_DEG of 180 still turning, then in along the lane - LOADER_V_PER_IN of
// what's left, between LOADER_V and LOADER_MAX_V - until it stops against the loader.  Rolling in, it climbs the
// loader's floor lip (from rest 3 in out at 5 V it couldn't).  Off the throttle LOADER_EASE_MS before closing (pressed,
// the claw rode up the lip and closed over the Pin), and a bare Pin lifted LOADER_LIFT_OUT_IN before pulling out
// (dragged out over the lip, its bottom caught).  The entry: the robot turns there with its corners 4 in off the east
// wall and 8 in off the loader
constexpr double LANE_ENTRY_Y = -51;
constexpr double LANE_ENTRY_CHAIN_IN = 2;
constexpr double LANE_TURN_DONE_DEG = 15;
// To the lane and the turn there, gentler than TRAVEL_V: at 12 V it jerked (run 56, Dec 30)
constexpr double TO_LANE_V = 9, LANE_TURN_V = 8;
constexpr int LOADER_EASE_MS = 60;
constexpr double LOADER_LIFT_OUT_IN = 0.75;
constexpr int LOADER_LIFT_OUT_MS = 300;
// Backing out, loaded: at 12 V the wheels slipped and y came out 0.5 in off; at 8 V the Cup caught the loader's lip
// and came off the Pin
constexpr double LOADER_PULL_OUT_V = 6;
// The claw down (lift under LOADER_CLAW_DOWN_DEG, arm within LOADER_ARM_DOWN_DEG of its front stop) before it's
// LOADER_CLAW_WAIT_IN out: lowering from a high level takes longer than the trip
constexpr double LOADER_CLAW_WAIT_IN = 4, LOADER_CLAW_DOWN_DEG = 60, LOADER_ARM_DOWN_DEG = 30;

// Stacking (the CAD's Pins and Cups): a Pin's half sinks into a Cup's half to its collar, so each piece's middle is
// NEST_IN over the one under it, and a level (Pin + Cup) is twice that.  A Pin in the Goal has its collar on the rim
constexpr double NEST_IN = 3.346;
constexpr double PIN_IN_GOAL = 0.1;  // the bottom Pin's middle over the Goal's top
constexpr int TOP_LEVEL = 6;
// From this level the arm swings up (ARM_UP): level 5's hover is at the top of the lift's travel (~28.8 in, less in
// practice) - the lift took 1.4 s to get there and the robot stopped short waiting for it.  With the arm, it needs
// 10.5 in less
// (From 3, as the driver's front levels: on the robot, arm down, the lift crawled over ~1300 and jammed at 1712 on its
// way to level 3's 2175, and the robot stopped short of goal 1 waiting for it.  Arm up, level 3 hovers under 900)
constexpr int ARM_UP_LEVEL = 3;
bool armUpFor(int level) { return level >= ARM_UP_LEVEL; }

// ---------------------------------------------------------------------------
// The claw (arm on its front stop, lift at 0)
// ---------------------------------------------------------------------------
// The jaws pull a Pin to the same place every time: its middle line this far in front of the robot's center
constexpr double REACH = 7.9;
constexpr int HOLDING_MM = 60;            // the claw's sensor reads under this with a Pin in the jaws
constexpr double PRELOAD_MIDDLE = 7.3;    // the preload's middle over the floor.  Simulator run: 0.8 in over the CAD's
// The arm swung up holds it this much further out: simulator runs, claw level, 7.8-8.35 in out at level 6 against
// 7.8-8.2 at the others.  (1.2 was measured with the claw tilted - level 6 stopped ~1 in short every time)
// Realism-on Monte Carlo (20 seeds, where the piece was against where the robot believed it put it): levels 5-6 with
// the arm up went on 0.21-0.34 in further out than ARM_UP_REACH 0.3 had them
constexpr double ARM_UP_REACH = 0.55;
// Gripped higher up its Pin (gripUpIn), a combo hangs further out: the south combo, gripped 2 in up, went on 0.62 in
// further out than REACH (same Monte Carlo)
constexpr double REACH_PER_GRIP_UP_IN = 0.31;
constexpr double COMBO_CUP_MIDDLE = 3.3;  // a gripped combo's Cup's middle over the floor, as it stood
constexpr double LIFT_PER_IN = 133.3;     // lift sensor degrees per inch of lift
// Added to every lift height in this route, the pickups' 0 too (liftTo) - on the real robot they were all about this
// much too low.  Lift sensor degrees
constexpr double LIFT_OFFSET = 100;
// The arm at the front: this far up off its front stop, the driver's front levels 1-2 angle.  On the stop (0) the claw
// tilted down too much on the real robot
constexpr double ARM_FRONT = 50;
constexpr double ARM_PRELOAD = 42;  // the same for the first pin, a little lower
constexpr double ARM_WALL_PIN = 107;  // the same scoring the wall pin (level 2), a little higher
// The opening's swing from the back stop to the front, out of 127 (Lift's own is 50).  Too low, the arm stops on the way
// over and homing takes that for the front stop: every arm angle after it is off
constexpr int ARM_SWING_POWER = 35;
constexpr int ARM_SWING_WAIT_MS = 2000;  // the preload waits this long short of the goal for it to finish
constexpr double ARM_UP = 328;            // the front top levels' arm angle...
constexpr double ARM_UP_CLAW_DEG = 190;   // ...past this on its way up, the claw's tilt piston goes over (halfway).  As the arm
                                          // set off, it flicked the combo's Cup off
constexpr double ARM_UP_NEAR_DEG = 40;    // ...within this under it, high enough to drive in
constexpr double ARM_UP_RAISE = 10.5;     // ...raises the claw this much.  CAD: 11.5, the simulator's arm sags 1 in
constexpr double DROP_CLEARANCE = 0.5;    // let go with the piece this far over where it nests - it drops on
constexpr double HOVER_IN = 5;            // a combo comes in this much higher, its Cup 1.85 in over the stack's top Pin (the
                                          // Cup's bottom sinks 3.15 over it), and lowers on once it's over it.  At 0.45 in over
                                          // (3.6), a high level's Cup caught the Pin on the way in and tipped the claw
constexpr int LIFT_WAIT_MAX_MS = 400;     // stopped short of a goal waiting for the lift this long, it goes in anyway
constexpr double LIFT_CLEAR_DEG = 130;    // within this under a goal's hover it's high enough to drive in (HOVER_IN clears by 1.85 in)
constexpr double LIFT_READY_DEG = 60;     // the lift within this of its target counts as there
// Driving at speed the lift stays under this - backing up the lane at 12 V with it at 24 in and the arm up, the robot
// went over backwards.  The rest of the way once it's RAISE_AT_IN from letting go
constexpr double CARRY_MAX_IN = 12;
constexpr double RAISE_AT_IN = 40;  // (20: from the loader it stopped 0.3 s short of the stack waiting for the lift)

// ---------------------------------------------------------------------------
// Driving (volts)
// ---------------------------------------------------------------------------
constexpr double TRAVEL_V = 12;
// Along the line: P on what's left, with a floor - the robot doesn't move for less (a plain drive asks for under a
// volt in its last half inch, and stops short).  4.5 V at 9 in out: faster meets a goal hard enough to bounce off
constexpr double LINE_V_PER_IN = 0.5, LINE_MIN_V = 1.5;
// Steers back onto the line over about this far: LOOKAHEAD_PER_IN of what's left, between these (never under the
// reach, so at the end it aims at the point itself).  Short and it overshoots the line at speed
constexpr double LOOKAHEAD_MIN_IN = 4, LOOKAHEAD_MAX_IN = 12, LOOKAHEAD_PER_IN = 0.6;
// Turning: P on the heading error, damped by how fast it's turning.  The floor only kicks in when it's nearly stopped
// turning.  Pointed more than TURN_FIRST_DEG off, it turns in place; under that it drives, full speed from AIM_FULL_DEG
// in.  (At 45 deg it drove off at full speed pointed 34 deg off, left the line by 4.6 in and came back onto it 28 deg
// past - the wiggle.)  Steering while driving is capped at STEER_MAX_V: harder and it swings past the line and back
constexpr double AIM_V_PER_DEG = 0.15, AIM_V_PER_DPS = 0.02, AIM_MAX_V = 12, STEER_MAX_V = 2.5, AIM_MIN_V = 1.0;
constexpr double AIM_FLOOR_BELOW_DPS = 15;
constexpr double TURN_FIRST_DEG = 25, AIM_FULL_DEG = 5;
// Turning in place (aimVolts): toward the rate it can still stop from at TURN_DECEL_DPS2, at most TURN_MAX_DPS -
// feed-forward TURN_V_PER_DPS of it, plus TURN_KP of the rate it's short (or braking, past it).  The PD alone eased
// into every turn: 35 deg took 0.6 s at 3-5 V.  Simulator: ~270 deg/s at 12 V after 0.1 s
// (TURN_KP 0.04 couldn't brake: a 100 deg turn went 30 deg past.)  A turn hands off under TURN_HANDOFF_DPS: handed off
// at 300 deg/s, the drive into the loader couldn't stop it and it went in 3 in off the lane
constexpr double TURN_MAX_DPS = 450, TURN_DECEL_DPS2 = 900, TURN_V_PER_DPS = 0.024, TURN_KP = 0.1;
constexpr double TURN_HANDOFF_DPS = 60;
constexpr double CARRY_TURN_V = 10;  // turning in place with a piece in the claw
// On the end within LINE_DONE_IN it stops driving along (the floor would push it back and forth past), unless
// something pushes it LINE_REDO_IN off.  1.5 deg off at the claw is 0.2 in
// (PLACE_AIM_DONE_DEG placing: 1.5 deg off is 0.2 in at the claw - goal 1's loader levels went on 0.25-0.31 in to the
// right on average, with 0.5 in of spread)
constexpr double LINE_DONE_IN = 0.1, LINE_REDO_IN = 0.25, AIM_DONE_DEG = 1.5, PLACE_AIM_DONE_DEG = 0.5;
constexpr double SETTLED_DPS = 5;  // done: on the end, aimed, turning slower than this...
constexpr int SETTLED_MS = 60;     // ...for this long
constexpr double CHAIN_IN = 2;     // a move that hands off to the next is done this close, still moving
constexpr double LIFT_WAIT_IN = 6;  // a line drive onto a stack waits this far out for the lift
// Onto a stack the first time: toward the speed it can still stop from at PLACE_DECEL_IPS2 (feed-forward
// PLACE_V_PER_IPS of it, plus PLACE_KP of what it's short - braking, past it).  Linear (LINE_V_PER_IN) crawls: its
// last 5 in took 0.8 s.  Volts on a sqrt of what's left didn't brake: off a long carry at 30 in/s it went 1.3 in past
constexpr double PLACE_DECEL_IPS2 = 60, PLACE_V_PER_IPS = 0.28, PLACE_KP = 0.5;
// With the arm up, gentler: at 12 V and 60 the drive onto goal 1's level 3 was jerky and tipped the robot as it stopped
// (8 V and 35 still hit it at 18-25 in/s, run 50, Dec 30)
constexpr double ARM_UP_PLACE_V = 6, ARM_UP_PLACE_DECEL_IPS2 = 18;
// The wall pin (level 2) the same: at 12 V and 60 it was still doing 14 in/s at the goal (run 45, Dec 30) and
// shook the arm down
constexpr double WALL_PIN_PLACE_V = 7, WALL_PIN_PLACE_DECEL_IPS2 = 25;
// The bare Pin onto goal 2 (level 1) too: it hit goal 2 at about 40 in/s (run 50)
constexpr double BARE_PIN_PLACE_V = 7, BARE_PIN_PLACE_DECEL_IPS2 = 25;
// Stopping this short of reach on a combo: the front plate (0.7 in up, 7.7 in out) meets its Cup with the Pin 9.2 in
// out - pushed further, the Cup slides out from under the Pin.  Still in the jaws (6-9.8 in out), which pull it in
constexpr double GRAB_SHORT_IN = 1.5;
// In along the lane, holding 180: full speed while it can still slow to LOADER_CONTACT_IPS at contact braking at
// LOADER_DECEL_IPS2, LOADER_KP on what it's off that; LOADER_V at most once LOADER_V_FROM_IN out.  Into the
// loader at 30 ips (dropping the volts didn't slow it) the claw shoved 0.5-0.9 in past contact and once took the Pin
// without its Cup; ~18 ips (5 V) stops at contact
// (Slowed Dec 30: at 12 V, 18 and 80 the real robot came down the lane at 40+ ips and shoved on past the Pin, runs 49-51)
constexpr double LOADER_V = 5, LOADER_V_FROM_IN = 2, LOADER_MAX_V = 6;
// (At 150 in/s/s and 1 V/ips it didn't brake: in at 31-42 ips)
constexpr double LOADER_CONTACT_IPS = 10, LOADER_DECEL_IPS2 = 40, LOADER_V_PER_IPS = 0.28, LOADER_KP = 0.25;
constexpr double LOADER_SLEW_V = 0.4;  // the volts change at most this much every 10 ms
// Steering onto the lane's line, LOADER_LOOKAHEAD_IN out, never more than LOADER_MAX_LEAN_DEG off 180, damped by the
// turn rate.  (At 0.15 V/deg and 6 in, still drifting east from the turn it got in 0.3-0.6 in off the lane: the jaws
// then pulled the combo sideways into the chute's wall.  At 0.3 V/deg and 4 in, undamped, it swung to 8 deg and met the
// chute with its corner 1.3 in short)
constexpr double LOADER_V_PER_DEG = 0.25, LOADER_V_PER_DPS = 0.02;
constexpr double LOADER_LOOKAHEAD_IN = 5, LOADER_MAX_LEAN_DEG = 4;
constexpr double LOADER_STILL_IPS = 2.5;  // ...until it's slower than this for LOADER_STILL_MS (the wheels slip against
constexpr int LOADER_STILL_MS = 60;     // it; pressed, the odometry jitters ~0.1 in)
constexpr double BACK_OFF_IN = 6;
constexpr double BACK_OFF_V_PER_IN = 1.5;
constexpr double BACK_OFF_CHAIN_IN = 0.5;  // handing off this close to the end
constexpr double BACK_OFF_READY_IN = 3;    // off the stack this far before the lift goes down
// Placing: on the end (within LOWER_WITHIN_IN, the claw within LOWER_LAT_IN of the stack's line - not the line drive's
// aim, which points back at the line: 2.3 in off it, it lowered and let go) the lift starts down onto the stack while
// the robot settles
// (LOWER_WITHIN_IN 0.4: 4.5 pins a run over 40 realistic seeds, against 5.0 at 1.0)
constexpr double LOWER_WITHIN_IN = 1.0, LOWER_LAT_IN = 0.25;
constexpr uint32_t LOWER_MAX_MS = 600;  // 5 in down takes ~0.35 s
constexpr double RELEASE_IPS = 2;       // lowered on, it lets go once slower than this...
constexpr uint32_t ARM_UP_SETTLE_MS = 300;  // ...and with the arm up, once it's held still this long
// The preload comes in this much over the height it lets go at, then lowers into the goal once it's over it
constexpr double PRELOAD_HOVER_IN = 3;
// The preload scores this far north of goal 1's drawn middle (toward y = 0) - on the real robot it went on too far south
constexpr double PRELOAD_NORTH_IN = 1;
constexpr double PRELOAD_BACK_OFF_IN = 8;  // off the preload: turning, its corners (9.9 in out) clear goal 1's base
constexpr double PULL_OUT_IN = 8;  // clear of the loader before the lift goes up - 4 in, the combo jammed under its top
constexpr double PULL_OUT_V_PER_IN = 2;  // chained, it needn't slow: at 0.5 V/in its 6 in took 0.7 s
constexpr double LEAVE_STACK_IN = 3;     // straight off a stack before turning: the open jaws are round its Pin...
constexpr double LEAVE_STACK_V_PER_IN = 2;  // (4 V/in shot off at 35 ips, then slowed to 12 to line up on the lane, run 56)

// Into a goal, the aligner on the front stops the robot: it drives PRESS_IN further in than the drawing says, and once
// it's pressed against the goal - within PRESS_NEAR_IN of the end, slower than PRESS_IPS for PRESS_MS - it lowers and
// lets go.  It never backs off to try again
constexpr double PRESS_IN = 2;
// The first match load, onto goal 1's level 4: this much further into the goal, and to the robot's left
constexpr double FIRST_LOAD_FORWARD_IN = 1, FIRST_LOAD_LEFT_IN = 0.5;
constexpr double SECOND_PIN_NORTH_IN = 1.2;     // goal 1's level 2 goes on this far toward y = 0, like the preload...
// ...and it stops this far in, on top of PRESS_IN: at -2.3 that's 0.3 in short of where the drawing says.  Pushing until
// it was pressed went too far, -2.7 not far enough
constexpr double SECOND_PIN_FORWARD_IN = -2.3;
constexpr double THIRD_PIN_NORTH_IN = -3.8;       // goal 1's level 3: this far toward y = 0 (minus: toward the wall)
// ...and it stops this far in, on top of PRESS_IN: 1.1 in past where the drawing says.  At 1.5 it hit the goal,
// which holds it 0.85 in past, and pushed on it for 0.7 s (run 43, Dec 30)
constexpr double THIRD_PIN_FORWARD_IN = -0.9;
constexpr double PRESS_NEAR_IN = 1;  // (counted from where the drawing says, not PRESS_IN further in)
constexpr double PRESS_IPS = 1;
constexpr int PRESS_MS = 200;
// Stopped by the goal further out than that (slower than GOAL_BLOCKED_IPS for GOAL_BLOCKED_MS, within
// GOAL_BLOCKED_NEAR_IN): lets go there.  It pushed on the goal until the 4 s timeout instead (runs 45-50, Dec 30).
// Not the preload
constexpr double GOAL_BLOCKED_NEAR_IN = 9, GOAL_BLOCKED_IPS = 1.5;
constexpr int GOAL_BLOCKED_MS = 300;

constexpr int RESET_READINGS = 6;
constexpr int SETTLE_MS = 100;  // on the stack, before letting go
constexpr int RELEASE_MS = 120;  // the old route's lift.scoreReleaseTime
constexpr int GRIP_MS = 150;    // claw closed on a combo, before pulling away
constexpr int LOADER_TIMEOUT_MS = 2000;
// Stopped this close to contact (or closer) counts as against the loader; y is set from it within LOADER_SET_Y_IN.
// At 1 in, stopped short on a dropped piece, y was set 0.9 in wrong and the next piece missed
constexpr double LOADER_NEAR_IN = 1.5, LOADER_SET_Y_IN = 1.0;
// Past the loader, which it can't be: wheels slipping against it ran y up to 7.7 in on (runs 45-50, Dec 30), and it then
// hit goal 2 at speed.  Set from it this far past too
constexpr double LOADER_PAST_Y_IN = 10;
// Going into the loader it closes the claw and stops as soon as the claw's sensor reads under LOADER_SEE_MM for LOADER_SEE_MS: driving on
// until the loader stopped it, it went ~2 in past that and lost the Pin (85 mm once closed, runs 49 and 51, Dec 30).  (At 50 it missed one that only got to 56, run 56.)
// Stopped there, the Pin's about LOADER_SEE_OUT_IN out.  Never seen, it still stops on the loader
constexpr int LOADER_SEE_MM = 65, LOADER_SEE_MS = 20;
constexpr double LOADER_SEE_OUT_IN = 9.7;
constexpr double LOADER_SEE_WITHIN_IN = 6;  // only this close to contact
constexpr int OFF_WALL_MS = 150;  // backing off the wall: at 12 V before the toggler comes up
constexpr int OPENING_PRESS_MS = 300;  // pressing the wall at the start, the toggler down
constexpr double OPENING_V_PER_IN = 0.7, OPENING_SLIDE_IN = 1.5;  // back onto goal 1's row, slowing from 17 in out
constexpr double PRELOAD_TURN_DONE_DEG = 15;
constexpr double PRELOAD_IN_SHORT_IN = 4, PRELOAD_IN_V_PER_IN = 1;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

double rad(double deg) { return deg * M_PI / 180; }

double bearingTo(double x, double y) { return std::atan2(x - x_pos, y - y_pos) * 180 / M_PI; }

bool holding() { return clawDistance.get() < HOLDING_MM; }

// Every lift move in this route goes through here
void liftTo(double height) { lift.setHeight(height + LIFT_OFFSET); }

bool liftThere() { return std::fabs(lift.height() - lift.targetHeight()) < LIFT_READY_DEG; }

enum ResetSensors { FRONT = 1, BACK = 2, LEFT = 4 };

// Position resets off the given distance sensors together, each off the average of `readings` readings: one
// reading's noise is about 1% of the distance plus 0.15 in (0.3 in at 16 in), too much for placing - the goal's base
// fits between the drive rails with ~0.4 in to spare.  Stand still for it
void averagedReset(int sensors, int readings = RESET_READINGS) {
  struct Side {
    int flag;
    pros::Distance& sensor;
    double offsetX, offsetY, angle;
    double sum = 0;
    int count = 0;
  } sides[] = {{FRONT, front_sensor, front_sensor_offsetX, front_sensor_offsetY, 0.0},
               {BACK, back_sensor, back_sensor_offsetX, back_sensor_offsetY, 180.0},
               {LEFT, left_sensor, left_sensor_offsetX, left_sensor_offsetY, 270.0}};
  for (int i = 0; i < readings; i++) {
    for (Side& s : sides) {
      if (!(sensors & s.flag)) continue;
      int32_t mm = s.sensor.get();
      if (mm > 0 && mm < 2000) { s.sum += mm; s.count++; }
    }
    pros::delay(35);  // a new reading every ~33 ms
  }
  for (Side& s : sides)
    if ((sensors & s.flag) && s.count > readings / 2)
      resetPositionWithReading(s.sum / s.count / 25.4, s.offsetX, s.offsetY, s.angle, field_half_size);
}

// Where the piece going on as `level` nests: the middle of its lowest piece (the Pin for level 1, the Cup after)
double nestMiddle(int level) { return GOAL_TOP + PIN_IN_GOAL + (level == 1 ? 0 : (2 * level - 3) * NEST_IN); }

// The lift height (sensor degrees) a held combo lets go at, going on as `level`
double comboPlaceHeight(int level) {
  bool armUp = armUpFor(level);
  return (nestMiddle(level) + DROP_CLEARANCE - COMBO_CUP_MIDDLE - (armUp ? ARM_UP_RAISE : 0)) * LIFT_PER_IN;
}

double comboHoverHeight(int level) { return comboPlaceHeight(level) + HOVER_IN * LIFT_PER_IN; }

// Volts toward `error` scaled by perUnit, between floor and cap
double towards(double error, double perUnit, double floor, double cap) {
  return std::copysign(std::clamp(std::fabs(error) * perUnit, floor, cap), error);
}

// Volts driving onto an end `left` in away so it can still stop braking at `decel` in/s/s.  See PLACE_DECEL_IPS2
double brakeVolts(double left, double decel) {
  double want = std::sqrt(2 * decel * left);
  return PLACE_V_PER_IPS * want + PLACE_KP * (want - odom_speed_ips);
}

// Volts turning in place, `aim` deg to go turning at `rate` deg/s.  See TURN_DECEL_DPS2
double aimVolts(double aim, double rate, double maxV) {
  double want = std::copysign(std::min(TURN_MAX_DPS, std::sqrt(2 * TURN_DECEL_DPS2 * std::fabs(aim))), aim);
  double v = TURN_V_PER_DPS * want + TURN_KP * (want - rate);
  if (std::fabs(rate) < AIM_FLOOR_BELOW_DPS && std::fabs(v) < AIM_MIN_V) v = std::copysign(AIM_MIN_V, aim);
  return std::clamp(v, -maxV, maxV);
}

struct LineOptions {
  double maxV = TRAVEL_V;
  double vPerIn = LINE_V_PER_IN;  // how hard it slows onto the end
  double turnMaxV = AIM_MAX_V;    // turning in place
  double brakeDecel = 0;          // set (in/s/s): slows onto the end braking to this profile instead
  int timeoutMs = 3000;
  double pressIn = 0;        // onto a goal: the end's this much further in than it should get.  The press is noticed from
                             // PRESS_NEAR_IN short of where it should get
  bool stopThere = false;    // onto a goal: stops at the end (pressIn and all), not once it's pressed
  bool waitForLift = false;  // stops LIFT_WAIT_IN short until the lift's there (and stalls count)
  bool chain = false;        // done chainIn out, still moving - the next move takes over
  double chainIn = CHAIN_IN;
  int raiseLevel = 0;        // RAISE_AT_IN out, the lift (and arm) up to this level's hover...
  double raiseExtra = 0;     // ...plus this (lift sensor degrees)
  double readyAfterIn = -1;  // this far from where it started, the lift down and the claw open (readyToGrab)
  double lowerTo = -1;       // on the end and aimed, the lift down to this before it's done (it settles meanwhile)
};

void readyToGrab();

// Along the line through (tx, ty) at `heading` (the way the robot faces), steering back onto it, until (tx, ty) is
// `reach` in front of the robot - backwards if it's past.  Pointed well away from the line, it turns in place first.
// Up to maxV far out, slowing onto the end.  Done when it's there, pressed into the goal (waitForLift) or out of time
void lineDrive(double tx, double ty, double heading, double reach, LineOptions o = {}) {
  double ux = std::sin(rad(heading)), uy = std::cos(rad(heading));
  uint32_t start = pros::millis();
  double lastHeading = getInertialHeading();
  int settledMs = 0, pressedMs = 0, blockedMs = 0, liftWaitMs = 0;
  const char* ended = "out of time";
  bool clawToTilt = false;  // the arm's going up, the claw's piston still to go over
  bool onEnd = false, raised = false, readied = false, lowered = false, frozen = false;
  uint32_t loweredAt = 0, frozenAt = 0;
  double aim = 0;
  double startX = x_pos, startY = y_pos;
  while (pros::millis() - start < static_cast<uint32_t>(o.timeoutMs)) {
    double dx = tx - x_pos, dy = ty - y_pos;
    double left = dx * ux + dy * uy - reach;  // along the line
    // Stopping at a set point in a goal: straight to it.  4.7 in off the line, along it stopped the claw 1.2 in short
    if (o.stopThere) left = std::hypot(dx, dy) - reach;
    double off = dx * uy - dy * ux;           // the line is this far to the robot's right
    if (o.raiseLevel && !raised && left < RAISE_AT_IN) {
      liftTo(comboHoverHeight(o.raiseLevel) + o.raiseExtra);
      if (armUpFor(o.raiseLevel)) {
        lift.setPivot(ARM_UP);
        clawToTilt = true;
      } else if (o.raiseLevel == 2) {
        // After liftTo(): it drops an arm angle set just before it.  readyToGrab() puts it back to ARM_FRONT
        lift.setPivot(ARM_WALL_PIN);
      }
      raised = true;
    }
    if (clawToTilt && lift.armAngle() > ARM_UP_CLAW_DEG) {
      clawPivotPiston.set(false);  // flat with the arm up, as Lift's front levels 3-6 have it
      clawToTilt = false;
    }
    if (o.readyAfterIn >= 0 && !readied && std::hypot(x_pos - startX, y_pos - startY) > o.readyAfterIn) {
      readyToGrab();
      readied = true;
    }
    if (o.chain && std::fabs(left) < o.chainIn) return;
    double going = left;  // what it drives on: short of the stack until the lift's up
    // (Not once it's lowering: the lift's on its way down then, and it stopped where it was, 0.8 in short)
    bool waitOver = liftWaitMs >= LIFT_WAIT_MAX_MS;
    bool liftClear = liftThere() || (o.lowerTo < 0 && lift.height() > lift.targetHeight() - LIFT_CLEAR_DEG);
    // The arm's still on its way up: the piece is under where it should be
    if (raised && !lowered && armUpFor(o.raiseLevel) && lift.armAngle() < ARM_UP - ARM_UP_NEAR_DEG) liftClear = false;
    if (o.waitForLift && !lowered && !waitOver && !liftClear) going = std::min(left, std::max(0.0, left - std::max(LIFT_WAIT_IN, o.pressIn + 0.5)));
    // Stopping at a set point in the goal, not pressed: turning onto the target there would fight the aligner
    if (o.waitForLift && (o.stopThere || o.pressIn < 0) && going == left && left < LINE_DONE_IN) {
      ended = "stopped there";
      break;
    }
    // Never shorter than the reach: at the end it aims at (tx, ty) itself, so what it holds is over it even if the
    // robot's still a little off the line.  Backing up, the robot gets onto the line turning the other way
    double lookahead = std::clamp(std::fabs(left) * LOOKAHEAD_PER_IN, std::max(LOOKAHEAD_MIN_IN, reach),
                                  std::max(LOOKAHEAD_MAX_IN, reach));
    // (Only when it's really backing - a hair past the end, it still aims at the point)
    double want = heading + (left >= -LINE_REDO_IN ? 1 : -1) * std::atan2(off, lookahead) * 180 / M_PI;
    double now = getInertialHeading();
    double rate = std::remainder(now - lastHeading, 360) / 0.01;  // deg/s
    lastHeading = now;
    aim = std::remainder(want - now, 360);
    double clawOff = dx * std::cos(rad(now)) - dy * std::sin(rad(now));  // the target's this far right of the claw
    if (o.lowerTo >= 0 && !lowered && liftThere() && std::fabs(left) < LOWER_WITHIN_IN && std::fabs(clawOff) < LOWER_LAT_IN) {
      liftTo(o.lowerTo);  // waitForLift: done once it's down
      lowered = true;
      loweredAt = pros::millis();
    }

    // Slows for where it should get, not for the extra pressIn past it - then on at a crawl until it's pressed
    double brakeLeft = std::fabs(going);
    if (o.pressIn > PRESS_IN && going > 0) brakeLeft = std::min(going, std::max(going - (o.pressIn - PRESS_IN), 1.0));
    if (going != left && std::fabs(going) < 1 && odom_speed_ips < PRESS_IPS) liftWaitMs += 10;  // stopped, waiting
    onEnd = !o.chain && std::fabs(going) < (onEnd ? LINE_REDO_IN : LINE_DONE_IN);
    double forward = onEnd                ? 0
                     : o.brakeDecel > 0 ? std::copysign(1.0, going) * std::clamp(brakeVolts(brakeLeft, o.brakeDecel), -o.maxV, o.maxV)
                                        : towards(going, o.vPerIn, LINE_MIN_V, o.maxV);
    // Pointed away: turn first, then drive slower the further off it's pointed
    double drive = std::clamp((TURN_FIRST_DEG - std::fabs(aim)) / (TURN_FIRST_DEG - AIM_FULL_DEG), 0.0, 1.0);
    forward *= drive;
    // (The floor again after the aim factor: 8 deg off near a chained end, 1.3 V stopped it 2.6 in short until the
    // timeout)
    if (forward != 0) forward = std::copysign(std::max(std::fabs(forward), LINE_MIN_V), forward);
    double turn = 0;
    if (std::fabs(aim) >= (o.lowerTo >= 0 ? PLACE_AIM_DONE_DEG : AIM_DONE_DEG)) {
      double cap = forward == 0 ? o.turnMaxV : STEER_MAX_V + (o.turnMaxV - STEER_MAX_V) * (1 - drive);
      // Turning in place: the profile.  Driving, even a little: the PD - the profile steered 3+ V backing out of the
      // loader and jammed the combo in it for a second
      if (drive == 0) {
        turn = aimVolts(aim, rate, cap);
      } else {
        turn = AIM_V_PER_DEG * aim - AIM_V_PER_DPS * rate;  // steering along the line
        if (std::fabs(rate) < AIM_FLOOR_BELOW_DPS && std::fabs(turn) < AIM_MIN_V) turn = std::copysign(AIM_MIN_V, aim);
        turn = std::clamp(turn, -cap, cap);
      }
    }

    // The wall pin's last inch: the aligner has the goal, steering against it jiggled the robot
    if (o.stopThere && o.raiseLevel == 2 && going == left && left < PRESS_NEAR_IN) turn = 0;

    // Lowering onto the stack, the jaws are round its Pin: turning now only drags it (aiming 2 deg off, it pushed the
    // floor volts against the stack for 1.8 s).  Once it's on the end it holds still, brakes on: the stack it's lowering
    // onto turned it 5 deg (0.8 in at the claw), and pushed it back off the end into the floor volts
    if (lowered) turn = 0;
    // (Only once it's stopped there: frozen while still rolling onto the end, it stopped 0.26 in past on average)
    if (lowered && onEnd && odom_speed_ips < RELEASE_IPS && !frozen) {
      frozen = true;
      frozenAt = pros::millis();
    }
    if (frozen) forward = turn = 0;
    // (Lowered onto something - a piece that missed sits on the stack - the lift never gets there: let go anyway)
    bool liftDone = liftThere() || waitOver || (lowered && pros::millis() - loweredAt > LOWER_MAX_MS);
    bool done = onEnd && turn == 0 && std::fabs(rate) < SETTLED_DPS && (!o.waitForLift || liftDone);
    // Lowered on: the stack holds the robot - don't wait for it to settle (nudged by the stack it turned at 5-10 deg/s
    // and waited a second)
    // (On the end and nearly stopped, though: the preload lowers no further, so it let go the moment it was 1 in out,
    // 0.6 in short - and then on the end still doing 13 in/s)
    // (With the arm up the combo hangs 30-40 in up and swings as the robot stops: it went on 1.3 in off still swinging)
    bool swung = !armUpFor(o.raiseLevel) || pros::millis() - frozenAt >= ARM_UP_SETTLE_MS;
    if (frozen && liftDone && swung && odom_speed_ips < RELEASE_IPS) done = true;
    settledMs = done ? settledMs + 10 : 0;
    if (settledMs >= SETTLED_MS) {
      ended = "there";
      break;
    }
    // Pressed into the goal (waitForLift: only going onto one)
    bool pressed = o.waitForLift && !lowered && going == left && left < PRESS_NEAR_IN + std::max(0.0, o.pressIn) &&
                   std::fabs(aim) < TURN_FIRST_DEG && odom_speed_ips < PRESS_IPS && std::fabs(rate) < SETTLED_DPS;
    pressedMs = pressed ? pressedMs + 10 : 0;
    if (pressedMs >= PRESS_MS) {
      ended = "pressed";
      break;
    }
    bool blocked = o.waitForLift && o.raiseLevel > 0 && !lowered && going == left && left < GOAL_BLOCKED_NEAR_IN &&
                   std::fabs(aim) < TURN_FIRST_DEG && odom_speed_ips < GOAL_BLOCKED_IPS;
    blockedMs = blocked ? blockedMs + 10 : 0;
    if (blockedMs >= GOAL_BLOCKED_MS) {
      ended = "blocked";
      break;
    }
    if (frozen)
      stopChassis(pros::MotorBrake::hold);
    else
      driveChassis(forward + turn, forward - turn);
    pros::delay(10);
  }
  stopChassis(pros::MotorBrake::hold);
  if (clawToTilt) clawPivotPiston.set(false);  // the arm never got that far
  if (o.waitForLift) {
    // How each drive into a goal ended.  left: to where it should get, without the extra pressIn
    char note[140];
    snprintf(note, sizeof(note), "%s: %.1f in left, lift wait %d ms, x %.1f y %.1f h %.0f, lift %.0f of %.0f, %d ms", ended,
             (o.stopThere ? std::hypot(tx - x_pos, ty - y_pos) : (tx - x_pos) * ux + (ty - y_pos) * uy) - reach - o.pressIn,
             liftWaitMs, x_pos, y_pos, getInertialHeading(),
             lift.height(), lift.targetHeight(), static_cast<int>(pros::millis() - start));
    telemetry.log("GOAL", note);
    printf("GOAL %s\n", note);
  }
}

// Straight back off what's in front, handing off near the end still rolling - a chained 12 V driveTo went 13 in for
// 8, and the next move started off wedged against goal 1.  BACK_OFF_V_PER_IN: off the goal quickly, not at 0.5 V/in
// The lift goes down and the claw opens once it's BACK_OFF_READY_IN off
void backOff(double inches, double vPerIn = BACK_OFF_V_PER_IN) {
  double h = getInertialHeading();
  LineOptions o;
  o.timeoutMs = 1000;
  o.vPerIn = vPerIn;
  o.chain = true;
  o.chainIn = BACK_OFF_CHAIN_IN;
  o.readyAfterIn = BACK_OFF_READY_IN;
  lineDrive(x_pos - inches * std::sin(rad(h)), y_pos - inches * std::cos(rad(h)), h, 0, o);
}

// Lift down, arm on its front stop, claw open - for picking a combo up
void readyToGrab() {
  liftTo(0);
  lift.setPivot(ARM_FRONT);
  clawPivotPiston.set(true);  // flat with the arm at the front
  claw.open();
}

// The held piece onto the goal at (goalX, goalY) along `heading`: in at its hover height (waiting short of the goal for
// the lift) until the aligner's pressed against the goal, then the lift down to placeHeight, let go.  raiseLevel: lift
// the held combo to that level's hover on the way
void placeOnGoal(double goalX, double goalY, double heading, double reach, double placeHeight, int raiseLevel = 0,
                 double raiseExtra = 0, double forwardIn = 0) {
  LineOptions o;
  o.pressIn = PRESS_IN + forwardIn;
  o.stopThere = forwardIn < 0;
  o.maxV = TRAVEL_V;
  // (Not the preload - raiseLevel 0: held low, it rode up goal 1's base arriving quicker and let go 5.4 in over)
  if (raiseLevel > 0) o.brakeDecel = PLACE_DECEL_IPS2;
  if (armUpFor(raiseLevel)) {
    o.maxV = ARM_UP_PLACE_V;
    o.brakeDecel = ARM_UP_PLACE_DECEL_IPS2;
  } else if (raiseLevel == 2) {
    o.maxV = WALL_PIN_PLACE_V;
    o.brakeDecel = WALL_PIN_PLACE_DECEL_IPS2;
  } else if (raiseLevel == 1) {
    o.maxV = BARE_PIN_PLACE_V;
    o.brakeDecel = BARE_PIN_PLACE_DECEL_IPS2;
  }
  o.timeoutMs = 4000;
  o.waitForLift = true;
  o.raiseLevel = raiseLevel;
  o.raiseExtra = raiseExtra;
  o.turnMaxV = CARRY_TURN_V;
  lineDrive(goalX, goalY, heading, reach - o.pressIn, o);
  if (armUpFor(raiseLevel)) pros::delay(ARM_UP_SETTLE_MS);  // it swings as the robot stops
  liftTo(placeHeight);
  lift.waitUntilCompletion(LOWER_MAX_MS);
  claw.open();
  pros::delay(RELEASE_MS);
}

// A combo standing on the field: in along `heading` (claw open, lift down) and close on it.  true if it's in the claw
bool grabCombo(double x, double y, double heading) {
  LineOptions o;
  o.timeoutMs = 3000;
  lineDrive(x, y, heading, REACH + GRAB_SHORT_IN, o);
  claw.close();
  pros::delay(GRIP_MS);
  return holding();
}

// A held combo onto the goal at (goalX, goalY) as `level`, straight from where the robot is.  A bare match load's Pin
// is held where a combo's Cup is, so it goes on as level 1 the same way
// gripUpIn: it was gripped this much higher up the lift than standing on the floor (so it hangs that much lower)
// forwardIn: this much further in than usual
void carryOnto(double goalX, double goalY, int level, double gripUpIn = 0, double forwardIn = 0) {
  char name[32];
  snprintf(name, sizeof(name), "combo -> level %d", level);
  telemetry.step(name);
  double extra = gripUpIn * LIFT_PER_IN;
  liftTo(std::fmin(comboHoverHeight(level) + extra, CARRY_MAX_IN * LIFT_PER_IN));
  double reach = REACH + (armUpFor(level) ? ARM_UP_REACH : 0) + gripUpIn * REACH_PER_GRIP_UP_IN;
  placeOnGoal(goalX, goalY, bearingTo(goalX, goalY), reach, comboPlaceHeight(level) + extra, level, extra,
              forwardIn);
}

// ---------------------------------------------------------------------------
// The route
// ---------------------------------------------------------------------------

void turnTo(double heading, double doneDeg, double maxV);

// Flip the south toggle (drop it while pressing the wall) with the arm already homing - from its back stop it swings
// over the top and only comes down in front 1.2 s later, the robot well off the wall by then (homed once off the wall,
// it was down at 2.0 s and held up the preload) - then straight back off the wall onto goal 1's row
void opening() {
  setPose(START_X, START_Y, START_HEADING);
  telemetry.step("toggle");
  togglePiston.set(false);
  lift.armHomePower = ARM_SWING_POWER;
  lift.homeArm();
  driveChassis(6.0, 6.0);
  pros::delay(OPENING_PRESS_MS);
  // Pressed square against the wall: heading and y are known (set down by hand, up to 1.3 deg and 0.4 in off)
  setPose(x_pos, START_PRESSED_Y, START_HEADING);
  driveChassis(-TRAVEL_V, -TRAVEL_V);
  pros::delay(OFF_WALL_MS);
  togglePiston.set(true);
  LineOptions o;
  o.chain = true;
  o.vPerIn = OPENING_V_PER_IN;
  // Backwards, handing off OPENING_SLIDE_IN short of the row: it slides that far on turning onto it
  lineDrive(START_X, GOAL_Y + PRELOAD_NORTH_IN - OPENING_SLIDE_IN, START_HEADING, 0, o);
}

// Level 1: the preload into goal 1 from the west, along its row: square to the goal's base (along its row) the base
// fits between the drive rails; 20-30 deg off, a rail met a corner of the base and the robot stalled short.  Turned on
// the spot, in quickly to PRELOAD_IN_SHORT_IN short, still moving, and the rest as placeOnGoal goes (slowly: faster,
// the robot rode up the base).  The arm's homed by then (1.5 s); if not, it waits for it short of the goal
void preload() {
  telemetry.step("preload -> level 1");
  double height = std::fmax(0, nestMiddle(1) + DROP_CLEARANCE - PRELOAD_MIDDLE) * LIFT_PER_IN;
  liftTo(height + PRELOAD_HOVER_IN * LIFT_PER_IN);  // placeOnGoal() lowers it to height
  lift.setPivot(ARM_PRELOAD);  // goes there once the arm's homed
  turnTo(90, PRELOAD_TURN_DONE_DEG, TRAVEL_V);
  LineOptions in;
  in.chain = true;
  in.vPerIn = PRELOAD_IN_V_PER_IN;
  lineDrive(GOAL_X, GOAL_Y + PRELOAD_NORTH_IN, 90, REACH + PRELOAD_IN_SHORT_IN, in);
  for (uint32_t start = pros::millis(); lift.armHoming() && pros::millis() - start < ARM_SWING_WAIT_MS;) {
    stopChassis(pros::MotorBrake::hold);
    pros::delay(10);
  }
  placeOnGoal(GOAL_X, GOAL_Y + PRELOAD_NORTH_IN, 90, REACH, height);
}

// On the spot toward `heading` until within doneDeg - still turning, the next move takes over
void turnTo(double heading, double doneDeg, double maxV) {
  uint32_t start = pros::millis();
  double last = getInertialHeading();
  while (pros::millis() - start < 1000) {
    double now = getInertialHeading();
    double rate = std::remainder(now - last, 360) / 0.01;
    last = now;
    double aim = std::remainder(heading - now, 360);
    if (std::fabs(aim) < doneDeg && std::fabs(rate) < TURN_HANDOFF_DPS) return;
    double turn = aimVolts(aim, rate, maxV);
    driveChassis(turn, -turn);
    pros::delay(10);
  }
}

// From wherever the robot is onto the lane's entry (backing, if it's facing away), the lift going down once it's off
// the stack, and turned toward the loader - handing off to pressIntoLoader still moving
void toLoaderLane() {
  claw.open();
  LineOptions across;
  across.chain = true;
  across.maxV = TO_LANE_V;
  across.chainIn = LANE_ENTRY_CHAIN_IN;
  across.readyAfterIn = BACK_OFF_READY_IN;
  double toLane = bearingTo(LANE_X, LANE_ENTRY_Y);
  if (std::fabs(std::remainder(toLane - getInertialHeading(), 360)) > 90) toLane += 180;
  lineDrive(LANE_X, LANE_ENTRY_Y, toLane, 0, across);
  readyToGrab();
  turnTo(180, LANE_TURN_DONE_DEG, LANE_TURN_V);
}

// Facing about 180 on the lane: in along it until it stops near stopY (y is then stopY), off the throttle, close on
// the match load, an averaged reset off the east wall (~8 in) while it grips, and lift it liftOutIn off the loader's
// floor.  See LANE_ENTRY_Y
void pressIntoLoader(double stopY, double liftOutIn) {
  uint32_t start = pros::millis();
  int stillMs = 0, seenMs = 0;
  double lastV = 0;
  bool against = false;
  double lastHeading = getInertialHeading();
  while (pros::millis() - start < LOADER_TIMEOUT_MS) {
    double left = y_pos - stopY;  // facing 180, short of the loader is +y
    // Facing 180, the lane's to the robot's right by x_pos - LANE_X
    double lean = std::atan2(x_pos - LANE_X, LOADER_LOOKAHEAD_IN) * 180 / M_PI;
    double want = 180 + std::clamp(lean, -LOADER_MAX_LEAN_DEG, LOADER_MAX_LEAN_DEG);
    double now = getInertialHeading();
    double rate = std::remainder(now - lastHeading, 360) / 0.01;
    lastHeading = now;
    double hold = std::remainder(want - now, 360) * LOADER_V_PER_DEG - rate * LOADER_V_PER_DPS;
    double canStop = std::sqrt(LOADER_CONTACT_IPS * LOADER_CONTACT_IPS + 2 * LOADER_DECEL_IPS2 * std::max(0.0, left));
    // Smoothly toward canStop.  (Full volts under it and 2 V/ips of braking over it switched back and forth on the
    // speed's noise, and jerked: run 56)
    double v = LOADER_V_PER_IPS * canStop + LOADER_KP * (canStop - odom_speed_ips);
    v = std::clamp(v, -LOADER_MAX_V, left < LOADER_V_FROM_IN ? LOADER_V : LOADER_MAX_V);
    v = std::clamp(v, lastV - LOADER_SLEW_V, lastV + LOADER_SLEW_V);
    bool clawDown = lift.height() < LOADER_CLAW_DOWN_DEG + LIFT_OFFSET &&
                    std::fabs(lift.armAngle() - ARM_FRONT) < LOADER_ARM_DOWN_DEG;
    if (!clawDown && left < LOADER_CLAW_WAIT_IN) v = 0;
    lastV = v;
    driveChassis(v + hold, v - hold);
    pros::delay(10);
    // Stopped only counts near the loader (and moving in): turned toward it, it starts from nearly still
    stillMs = clawDown && left < LOADER_NEAR_IN && odom_speed_ips < LOADER_STILL_IPS ? stillMs + 10 : 0;
    int32_t mm = clawDistance.get();
    if (stillMs >= LOADER_STILL_MS) {
      against = true;
      break;
    }
    seenMs = clawDown && left < LOADER_SEE_WITHIN_IN && mm > 0 && mm < LOADER_SEE_MM ? seenMs + 10 : 0;
    if (seenMs >= LOADER_SEE_MS) {
      claw.close();
      telemetry.log("CLAW", "loader: pin seen at %d mm - closing", static_cast<int>(mm));
      stopY = LOADER_PIN_Y + LOADER_SEE_OUT_IN;  // y is set from there, not from contact
      against = true;
      break;
    }
  }
  if (against && y_pos - stopY < LOADER_SET_Y_IN && stopY - y_pos < LOADER_PAST_Y_IN) {
    char note[64];
    snprintf(note, sizeof(note), "loader: y %.1f set to %.1f", y_pos, stopY);
    telemetry.log("POSE", note);
    y_pos = stopY;
  }
  stopChassis(pros::MotorBrake::hold);
  pros::delay(LOADER_EASE_MS);
  claw.close();
  averagedReset(LEFT, 4);
  if (liftOutIn > 0) {
    liftTo(liftOutIn * LIFT_PER_IN);
    lift.waitUntilCompletion(LOADER_LIFT_OUT_MS);
  }
}

// A combo from the east loader, from wherever the robot is.  true if the claw has it
bool grabMatchLoad() {
  telemetry.step("east loader");
  double contactY = LOADER_PIN_Y + REACH;
  toLoaderLane();
  pressIntoLoader(contactY, 0);  // a combo comes out on the floor: lifted, its Cup hit the loader's lip backing out
  return holding();              // and the simulator flung the robot (3 seeds in 8)
}

// Back out of the loader gently, handing off still rolling, and on - turning toward the goal - straight onto the
// stack on the goal at (goalX, goalY) as `level`
// forwardIn, leftIn: this much further into the goal, and to the robot's left as it drives in
void stackMatchLoad(double goalX, double goalY, int level, double forwardIn = 0, double leftIn = 0) {
  LineOptions out;
  out.maxV = LOADER_PULL_OUT_V;
  out.vPerIn = PULL_OUT_V_PER_IN;
  out.chain = true;
  out.timeoutMs = 1000;
  lineDrive(x_pos, y_pos + PULL_OUT_IN, 180, 0, out);  // straight back out, not steering onto the lane
  double h = rad(bearingTo(goalX, goalY));
  carryOnto(goalX - leftIn * std::cos(h), goalY + leftIn * std::sin(h), level, 0, forwardIn);
}

// ---------------------------------------------------------------------------
// After goal 1: red goal 2, the east toggle, the Midfield
// ---------------------------------------------------------------------------
// Goal 2 is goal 1 mirrored across y = -x.  Its stack starts with a bare Pin the drive team drops into the east loader
// (its fourth match load - sim/robot-body.txt's loads.east), carried on from the south-south-east.  Then, each while
// there's time: the east loader's last two combos (from the south-south-east, while the heading's still good), the
// combo north of goal 1 (west of goal 2, on its row) from the south-west, and the two combos by the east wall from the
// north, the toggle between them right there.  (Not the west loader's setup combo, 106 in away, or the Midfield goal)
constexpr double GOAL2_X = 47.1, GOAL2_Y = -23.5;
// Down goal 2's east side to the lane, between it and the east wall's Cups (or the wall combo): onto the lane's line
// from G2_EAST_NORTH, handing off 2 in short of it and straight on to the lane's entry - 1.6-1.8 in clear either side.
// Up it to the toggle from G2_EAST_SOUTH (clear of goal 2 coming off its south-south-east), onto the toggle's line
constexpr double G2_EAST_NORTH_X = 60.5, G2_EAST_NORTH_Y = -10;
constexpr double G2_EAST_SOUTH_X = 58.5, G2_EAST_SOUTH_Y = -32;
constexpr double G2_EAST_TOP_X = 58.5, TOGGLE_TOP_CHAIN_IN = 1;
constexpr double TOGGLE_TURN_DONE_DEG = 10;
// The east loader's loads after the bare Pin.  All 7 match loads go through the east loader (RSC4: they start off the
// field; sim/robot-body.txt loads.west = none): goal 1's three, the bare Pin and these
constexpr int GOAL2_MATCH_LOADS = 3;
// From the north combo's spot (west of goal 2's south side) onto the lane at its top, straight down it: cut across
// to the lane's entry, the robot came onto it 1.5 in off the lane and stopped on the loader's side, short
constexpr double G2_LANE_TOP_Y = -40;
// The combos by the east wall: south of the toggle (pin 31) is the south combo mirrored across y = -x (two bare Cups
// beside it, 1.6 in off the wall, goal 2 21.5 in west), grabbed from the west-north-west, backed out north of goal 2
// and carried on from the north.  North of the toggle (pin 28) is that one mirrored across y = 0: in by way of
// WALL_N_VIA (on its grab line, out of the turn north of goal 2), grabbed from the west-south-west, backed out the
// same way and carried down onto goal 2 from the north
constexpr double WALL_S_COMBO_X = 68.6, WALL_S_COMBO_Y = -23.5;
constexpr double WALL_S_GRAB_HEADING = 116;
constexpr double WALL_S_CARRY_X = 47, WALL_S_CARRY_Y = -8;
constexpr double WALL_S_LINE_IN = 30;  // its grab line this far out from it: (41.6, -10.4)
constexpr double WALL_N_COMBO_X = 68.6, WALL_N_COMBO_Y = 23.5;
constexpr double WALL_N_GRAB_HEADING = 64;
constexpr double WALL_N_VIA_X = 50.6, WALL_N_VIA_Y = 14.7;
constexpr double WALL_N_CARRY_X = 47, WALL_N_CARRY_Y = 8;
// The north combo's grabbed from the south-east, off goal 2 backwards: the line clears goal 2's base by 5 in, goal 1's
// stack by 6, and it's carried on from the south-west, turned 115 deg 18 in from either goal.  (300 was 0.2 s faster,
// 1.3 in off goal 2's base)
constexpr double G2_COMBO_HEADING = 315;
// Round goal 2's west side: between the red goals, then out on goal 2's north-west diagonal, 15.7 in out - room to
// turn.  Each leg clears goal 2's base by 1-2 in
constexpr double G2_SW_X = 35, G2_SW_Y = -33;
constexpr double G2_NW_X = 36, G2_NW_Y = -12.4;
constexpr double G2_BACK_OFF_IN = 8;
// The bare Pin lets go with its bottom BARE_PIN_DROP_IN over the goal's rim and drops in.  Lowered into the hole
// (0.015 in round it) it caught the rim 0.2 in off center, and the simulator flung the claw.  Gripped, its middle's
// BARE_PIN_MIDDLE over the floor with the lift down: 3.27 as it stood, less the claw riding up the loader's floor lip
// as it closes (0.2-0.8 in, simulator)
constexpr double BARE_PIN_MIDDLE = 2.8;
constexpr double PIN_HALF_IN = 3.25;
constexpr double BARE_PIN_DROP_IN = 0.6;
// The bare Pin: only its top inch is in the jaws' reach with the lift down - rolling in, the claw rode up the loader's
// floor lip and closed over it (3 seeds in 5).  With the settle-and-press (pressIntoLoader), it had it 8 seeds in 8.
// Nothing stops the front plate (no Cup): the robot stops on the loader itself, BARE_PIN_STOP_IN further in than a
// combo's stop
constexpr double BARE_PIN_STOP_IN = 0.35;
// The east toggle: the start mirrored across y = -x, the front against the wall with the arm on its back stop (as it
// starts) - on its front stop the claw would meet the wall 3 in short
constexpr double TOGGLE_X = 63.25, TOGGLE_Y = 0.5, TOGGLE_HEADING = 90;
constexpr double ARM_BACK = 700;      // the arm's back stop (187 arm degrees)
constexpr int ARM_BACK_WAIT_MS = 1000;
// Straight onto the toggle's line and in, handing off TOGGLE_CHAIN_IN short of the wall still moving (TOGGLE_V_PER_IN
// slows it only in the last few inches), then in to the wall at TOGGLE_V
constexpr double TOGGLE_V_PER_IN = 1.5, TOGGLE_CHAIN_IN = 3;
constexpr double TOGGLE_V = 8;
constexpr double TOGGLE_STILL_IPS = 2;  // against the wall: slower than this for TOGGLE_STILL_MS (after it's had
constexpr int TOGGLE_STILL_MS = 50, TOGGLE_STILL_AFTER_MS = 150, TOGGLE_IN_TIMEOUT_MS = 1000;  // time to get going)
constexpr int TOGGLE_PRESS_MS = 100;
constexpr double TOGGLE_PRESSED_X = 63.6;  // the robot's middle, its front against the wall (simulator: 63.56-63.65)
constexpr double TOGGLE_SQUARE_DEG = 5, TOGGLE_SET_X_IN = 3;
// The Midfield (Override manual, definition of Midfield; Appendix A's tape drawing puts the square's corners on the
// tile corners one tile out from the center): inside the inner edges of the white tape square around the center
// goal, |x| + |y| < 21.6.  A robot partly in it at the end counts (SC6).  The blue/red combo on its east corner
// (23.5, 0) stays there: off the toggle, backwards along y = 10, its side 2 in clear of the combo, the back corner
// 2-4 in in.  From goal 2 (no time for the toggle), round goal 2's north side and onto the Midfield's east edge, 1.7 in
// clear of the combo, the front 9 in in
constexpr double PARK_NORTH_X = 18, PARK_NORTH_Y = 10;
constexpr double PARK_EAST_X = 14, PARK_EAST_Y = -9;
constexpr int PARK_TIMEOUT_MS = 2500;
// Parking needn't slow: PARK_V_PER_IN, handed off PARK_CHAIN_IN out and braked
constexpr double PARK_V_PER_IN = 2, PARK_CHAIN_IN = 1;
constexpr double PARK_OFF_WALL_IN = 4;  // straight off the wall before steering: its front corners swing out
// Time (ms): Skills is 60 s.  What each part takes in the simulator, with some to spare.  (LOADER_LEVEL_MS 6000 let a
// second loader trip start at 46.7 s: the park finished at 58.5 s, or not at all)
constexpr uint32_t SKILLS_MS = 60000, END_MARGIN_MS = 1000;
// (Simulator: the bare Pin 4.0-4.5 s, the north combo 4.0, the wall combo 5.2-6.3, a loader trip 4.5-6.1, the toggle off
// goal 2 3.4-3.7, the park off the toggle 1.7-2.0)
constexpr uint32_t PARK_MS = 2000, TOGGLE_MS = 4000, BARE_PIN_MS = 5500, NORTH_COMBO_MS = 4500, LOADER_LEVEL_MS = 6500,
                   WALL_COMBO_MS = 6300;
// From letting go on goal 2 to parked, toggle and all: 4.3-5.5 s over 7 realistic seeds.  (TOGGLE_MS + PARK_MS left the
// sixth level's wall combo out even with 13 s to go)
constexpr uint32_t TOGGLE_PARK_MS = 5500;

// Through (x, y) at speed (WAYPOINT_V_PER_IN), handing off still moving: forwards, or backwards facing away from it
void passThrough(double x, double y, bool backwards = false) {
  LineOptions o;
  o.chain = true;
  o.vPerIn = WAYPOINT_V_PER_IN;
  double heading = bearingTo(x, y);
  lineDrive(x, y, backwards ? std::remainder(heading + 180, 360) : heading, 0, o);
}

// A combo standing on the field: in along `heading` at speed to GRAB_SEEK_IN short of the usual stop, then on at
// GRAB_CREEP_V holding the heading until the claw's sensor sees its Pin (GRAB_SEE_MM) or it's GRAB_SEEK_MAX_IN on, and
// close.  true if it's in the claw
// moreIn: on this much further than that before closing
bool grabSensed(double x, double y, double heading, double maxV = TRAVEL_V, double moreIn = 0) {
  LineOptions o;
  o.maxV = maxV;
  o.chain = true;
  lineDrive(x, y, heading, REACH + GRAB_SHORT_IN + GRAB_SEEK_IN, o);
  double hold = bearingTo(x, y), startX = x_pos, startY = y_pos;
  uint32_t creepStart = pros::millis();
  int blockedMs = 0;
  double stopAt = GRAB_SEEK_MAX_IN + moreIn;  // creeps this far, less once the sensor sees the Pin
  bool seen = false;
  while (pros::millis() - creepStart < GRAB_CREEP_MAX_MS && blockedMs < GRAB_BLOCKED_MS) {
    double gone = std::hypot(x_pos - startX, y_pos - startY);
    int32_t mm = clawDistance.get();
    if (!seen && mm > 0 && mm <= GRAB_SEE_MM) {
      seen = true;
      stopAt = std::min(stopAt, gone + moreIn);
    }
    if (gone >= stopAt) break;
    double turn = std::remainder(hold - getInertialHeading(), 360) * GRAB_CREEP_V_PER_DEG;
    driveChassis(GRAB_CREEP_V + turn, GRAB_CREEP_V - turn);
    blockedMs = odom_speed_ips < GRAB_BLOCKED_IPS ? blockedMs + 10 : 0;
    pros::delay(10);
  }
  stopChassis(pros::MotorBrake::hold);
  if (blockedMs >= GRAB_BLOCKED_MS)
    telemetry.log("CLAW", "pickup blocked - closing");
  else if (pros::millis() - creepStart >= GRAB_CREEP_MAX_MS)
    telemetry.log("CLAW", "pickup timed out - closing anyway");
  claw.close();
  pros::delay(GRIP_MS);
  return holding();
}

// A combo standing between two bare Cups by a wall (the south combo, the wall combo) onto the goal at (goalX, goalY)
// as `level`: grabbed along `heading` with the claw CUPPED_GRIP_UP_IN up its Pin, the lift going up as it backs out
// to (outX, outY) facing away from it, carried on from there.  false if the claw's sensor didn't see it in the jaws - it
// still backs out the same way (the next move from beside the wall ran into the goal), and with scoreAnyway goes on and
// scores as if it had it
bool cuppedComboOnto(double x, double y, double heading, double outX, double outY, double goalX, double goalY,
                     int level, bool scoreAnyway = false, double forwardIn = 0) {
  readyToGrab();
  liftTo(CUPPED_GRIP_UP_IN * LIFT_PER_IN);
  bool held = grabSensed(x, y, heading);
  if (!held) telemetry.log("CLAW", "wall combo not seen in the claw after closing");
  liftTo(std::fmin(comboHoverHeight(level) + CUPPED_GRIP_UP_IN * LIFT_PER_IN, CARRY_MAX_IN * LIFT_PER_IN));
  passThrough(outX, outY, true);
  if (held || scoreAnyway) carryOnto(goalX, goalY, level, CUPPED_GRIP_UP_IN, forwardIn);
  return held;
}

uint32_t routeStartMs = 0;

bool timeFor(uint32_t ms) { return pros::millis() - routeStartMs + ms + END_MARGIN_MS <= SKILLS_MS; }

// Into the east loader for the bare Pin from wherever the robot is: onto the lane, settled square on it, pressed in
// until it stops, close on it - an averaged reset off the east wall while it grips.  Stopped against the loader, y is
// known.  (The claw's sensor can't say: the Pin's tip is under its beam)
void grabBarePin() {
  telemetry.step("east loader: bare pin");
  backOff(LEAVE_STACK_IN, LEAVE_STACK_V_PER_IN);
  double stopY = LOADER_PIN_Y + REACH - BARE_PIN_STOP_IN;
  toLoaderLane();
  pressIntoLoader(stopY, LOADER_LIFT_OUT_IN);
}

// From the east loader, the bare Pin in the claw, onto goal 2 as level 1: backwards up the lane, gently, then
// straight at it (from the south-south-east), x and y as the loader left them
void bareOntoGoal2() {
  LineOptions out;
  out.maxV = LOADER_PULL_OUT_V;
  out.vPerIn = PULL_OUT_V_PER_IN;
  out.chain = true;
  out.timeoutMs = 1000;
  lineDrive(x_pos, y_pos + PULL_OUT_IN, 180, 0, out);
  telemetry.step("bare pin -> level 1");
  liftTo(comboHoverHeight(1));
  double height = (GOAL_TOP + BARE_PIN_DROP_IN + PIN_HALF_IN - BARE_PIN_MIDDLE) * LIFT_PER_IN;
  placeOnGoal(GOAL2_X, GOAL2_Y, bearingTo(GOAL2_X, GOAL2_Y), REACH, height, 1);
}

// Off goal 2 to the north of it, still moving: from the south, round its west side to its north-west diagonal (G2_NW)
// - from the south-east by way of G2_SW, from the south-west (the north combo went on from there) straight up
void toGoal2North() {
  backOff(G2_BACK_OFF_IN);
  if (y_pos > GOAL2_Y) return;
  if (x_pos > G2_SW_X) passThrough(G2_SW_X, G2_SW_Y);
  passThrough(G2_NW_X, G2_NW_Y);
}

// An east loader match load onto goal 2 as `level`, from goal 2's south side.  false if the claw didn't get it
bool goal2MatchLoad(int level) {
  backOff(G2_BACK_OFF_IN);
  if (y_pos > GOAL2_Y) {
    passThrough(G2_EAST_NORTH_X, G2_EAST_NORTH_Y);  // north of it (the wall combo): down its east side
  } else if (x_pos < G2_SW_X) {
    passThrough(LANE_X, G2_LANE_TOP_Y);  // south-west of it (the north combo)
  }
  if (!grabMatchLoad()) return false;
  stackMatchLoad(GOAL2_X, GOAL2_Y, level);
  return true;
}

// The combo by the east wall south of the toggle onto goal 2 as `level`, from goal 2's south side round its west side.
// false if it missed it
bool goal2WallSouthCombo(int level) {
  telemetry.step("goal 2: wall combo south");
  toGoal2North();
  // Onto its grab line far out first, square on it: turning onto it from G2_NW (or through a point on it at speed),
  // the robot came at it 15 deg steep and the lift's right tower caught a 5-high stack (pushed against it for 2 s,
  // closed on nothing).  Along the line, the tower clears it by 6 in
  LineOptions onto;
  onto.timeoutMs = 1500;
  lineDrive(WALL_S_COMBO_X, WALL_S_COMBO_Y, WALL_S_GRAB_HEADING, WALL_S_LINE_IN, onto);
  return cuppedComboOnto(WALL_S_COMBO_X, WALL_S_COMBO_Y, WALL_S_GRAB_HEADING, WALL_S_CARRY_X, WALL_S_CARRY_Y, GOAL2_X,
                         GOAL2_Y, level);
}

// The combo by the east wall north of the toggle onto goal 2 as `level`, from by goal 2 (north of it after the south
// wall combo).  false if it missed it
bool goal2WallNorthCombo(int level) {
  telemetry.step("goal 2: wall combo north");
  toGoal2North();
  passThrough(WALL_N_VIA_X, WALL_N_VIA_Y);
  return cuppedComboOnto(WALL_N_COMBO_X, WALL_N_COMBO_Y, WALL_N_GRAB_HEADING, WALL_N_CARRY_X, WALL_N_CARRY_Y, GOAL2_X,
                         GOAL2_Y, level);
}

// The combo north of goal 1 onto goal 2 as `level`, from goal 2's south side.  false if it missed it
bool goal2NorthCombo(int level) {
  telemetry.step("goal 2: north combo");
  backOff(G2_BACK_OFF_IN);
  if (!grabSensed(NORTH_COMBO_X, NORTH_COMBO_Y, G2_COMBO_HEADING)) return false;
  carryOnto(GOAL2_X, GOAL2_Y, level);
  return true;
}

// The east toggle from by goal 2: onto its line, in to the wall, drop the toggler pressing the wall, off the wall
void eastToggle() {
  telemetry.step("east toggle");
  backOff(G2_BACK_OFF_IN);
  liftTo(0);
  lift.setPivot(ARM_BACK);  // after backOff(): it puts the arm on its front stop
  clawPivotPiston.set(false);
  if (y_pos < GOAL2_Y && x_pos > G2_SW_X) {  // south-south-east of it (a loader trip): up its east side
    passThrough(G2_EAST_SOUTH_X, G2_EAST_SOUTH_Y);
    // Slowing onto the toggle's line (at full speed it slid 4 in past) and squared to the wall there, 4.5 in from it:
    // steering onto the line instead, it met the wall 20-35 deg crooked
    LineOptions up;
    up.chain = true;
    up.chainIn = TOGGLE_TOP_CHAIN_IN;
    lineDrive(G2_EAST_TOP_X, TOGGLE_Y, 0, 0, up);
    turnTo(TOGGLE_HEADING, TOGGLE_TURN_DONE_DEG, TRAVEL_V);
  } else if (y_pos < GOAL2_Y) {  // south-west of it (the north combo): round its west side
    passThrough(G2_NW_X, G2_NW_Y);
  }
  LineOptions in;
  in.chain = true;
  in.chainIn = TOGGLE_CHAIN_IN;
  in.vPerIn = TOGGLE_V_PER_IN;
  in.timeoutMs = 2000;
  lineDrive(TOGGLE_X, TOGGLE_Y, TOGGLE_HEADING, 0, in);
  // The claw clear of the wall before the front gets there
  for (uint32_t start = pros::millis();
       std::fabs(lift.armAngle() - ARM_BACK) > 30 && pros::millis() - start < ARM_BACK_WAIT_MS;)
    pros::delay(10);
  togglePiston.set(false);
  // In until it stops against the wall, pressing TOGGLE_PRESS_MS more; stopped there, x is known.  (Driving in by
  // odometry 2 in off, the chained drive pushed on against the wall until it timed out)
  uint32_t start = pros::millis();
  for (int stillMs = 0; stillMs < TOGGLE_STILL_MS && pros::millis() - start < TOGGLE_IN_TIMEOUT_MS;) {
    driveChassis(TOGGLE_V, TOGGLE_V);
    pros::delay(10);
    stillMs = pros::millis() - start > TOGGLE_STILL_AFTER_MS && odom_speed_ips < TOGGLE_STILL_IPS ? stillMs + 10 : 0;
  }
  pros::delay(TOGGLE_PRESS_MS);
  // (Not when it's stopped crooked or well short - on a piece lying there, say)
  if (std::fabs(std::remainder(getInertialHeading() - TOGGLE_HEADING, 360)) < TOGGLE_SQUARE_DEG &&
      std::fabs(x_pos - TOGGLE_PRESSED_X) < TOGGLE_SET_X_IN)
    x_pos = TOGGLE_PRESSED_X;
  driveChassis(-TRAVEL_V, -TRAVEL_V);
  pros::delay(OFF_WALL_MS);
  togglePiston.set(true);
}

// Into the Midfield, round the blue/red combo on its east corner (it stays there): from the toggle, backwards along
// y = 10 north of it; from goal 2 (no time for the toggle), round goal 2's north side and onto the Midfield's east
// edge south of it
void park(bool fromToggle) {
  telemetry.step("park");
  liftTo(0);
  LineOptions o;
  o.timeoutMs = PARK_TIMEOUT_MS;
  o.chain = true;
  o.vPerIn = PARK_V_PER_IN;
  o.chainIn = PARK_CHAIN_IN;
  if (fromToggle) {
    backOff(PARK_OFF_WALL_IN, PARK_V_PER_IN);
    lineDrive(PARK_NORTH_X, PARK_NORTH_Y, TOGGLE_HEADING, 0, o);
  } else {
    toGoal2North();
    lineDrive(PARK_EAST_X, PARK_EAST_Y, bearingTo(PARK_EAST_X, PARK_EAST_Y), 0, o);
  }
  stopChassis(pros::MotorBrake::hold);
}

// Goal 2, the toggle, the park - each level only if there's time for it and the rest, the park always.  From goal 1,
// claw empty
void goal2TogglePark() {
  int level = 0;
  if (timeFor(BARE_PIN_MS + TOGGLE_MS + PARK_MS)) {
    telemetry.step("goal 2: bare pin");
    grabBarePin();  // straight off goal 1 backwards, as goal 1's loader trips do
    bareOntoGoal2();
    level = 1;
  }
  // Without the bare Pin under them, combos don't count (SC2)
  for (int load = 0; level >= 1 && load < GOAL2_MATCH_LOADS && timeFor(LOADER_LEVEL_MS + TOGGLE_MS + PARK_MS); load++) {
    if (!goal2MatchLoad(level + 1)) break;
    level++;
  }
  if (level >= 1 && level < TOP_LEVEL && timeFor(NORTH_COMBO_MS + TOGGLE_PARK_MS) && goal2NorthCombo(level + 1))
    level++;
  if (level >= 1 && level < TOP_LEVEL && timeFor(WALL_COMBO_MS + TOGGLE_PARK_MS) && goal2WallSouthCombo(level + 1))
    level++;
  if (level >= 1 && level < TOP_LEVEL && timeFor(WALL_COMBO_MS + TOGGLE_PARK_MS) && goal2WallNorthCombo(level + 1))
    level++;
  // The toggle before the park: with it set, goal 2's yellow Pin halves count (10 points each), the park 8
  bool toggled = level >= 1 ? timeFor(TOGGLE_MS) : timeFor(TOGGLE_MS + PARK_MS);
  if (toggled) eastToggle();
  park(toggled);
  char note[96];
  snprintf(note, sizeof(note), "goal 2: %d levels, toggle %s, parked at %.1f s", level, toggled ? "done" : "skipped",
           (pros::millis() - routeStartMs) / 1000.0);
  telemetry.log("SKILLS", note);
  printf("%s\n", note);
}

}  // namespace

void skillsV2() {
  // Claw flat: on the real robot that's the tilt piston on with the arm at the front (off, it tilts down), as sawp() and
  // the driver's front levels have it.  Every piece goes on straight up, and one gripped with the claw tilted stays
  // tilted, its Cup off to the side under its Pin.  (The simulator has it the other way round: off is level)
  routeStartMs = pros::millis();
  clawPivotPiston.set(true);
  opening();
  preload();

  // Level 2: the combo south of goal 1, from the preload; backed out onto goal 1's row and carried on from the west
  backOff(PRELOAD_BACK_OFF_IN);
  cuppedComboOnto(SOUTH_COMBO_X, SOUTH_COMBO_Y, SOUTH_GRAB_HEADING, SOUTH_CARRY_X, SOUTH_CARRY_Y, GOAL_X,
                  GOAL_Y + SECOND_PIN_NORTH_IN, 2, true, SECOND_PIN_FORWARD_IN);

  // Level 3: the combo on the diagonal, round goal 1's north side
  backOff(BACK_OFF_IN);
  readyToGrab();
  liftTo(-DIAGONAL_GRAB_LOWER);
  lift.setPivot(ARM_FRONT);  // again: liftTo() drops an arm angle set just before it
  LineOptions via;
  via.chain = true;
  via.vPerIn = DIAGONAL_VIA_V_PER_IN;
  via.chainIn = DIAGONAL_VIA_CHAIN_IN;
  lineDrive(DIAGONAL_VIA_X, DIAGONAL_VIA_Y, bearingTo(DIAGONAL_VIA_X, DIAGONAL_VIA_Y), 0, via);
  if (grabSensed(DIAGONAL_COMBO_X, DIAGONAL_COMBO_Y, DIAGONAL_GRAB_HEADING, DIAGONAL_GRAB_V, DIAGONAL_GRAB_MORE_IN)) carryOnto(GOAL_X, GOAL_Y + THIRD_PIN_NORTH_IN, 3, 0, THIRD_PIN_FORWARD_IN);

  // Levels 4-6: match loads - between the lane point and the stack, straight back and forth
  for (int level = 4; level <= TOP_LEVEL; level++) {
    backOff(LEAVE_STACK_IN, LEAVE_STACK_V_PER_IN);
    if (!grabMatchLoad()) break;
    bool first = level == 4;
    stackMatchLoad(GOAL_X, GOAL_Y, level, first ? FIRST_LOAD_FORWARD_IN : 0, first ? FIRST_LOAD_LEFT_IN : 0);
  }
  goal2TogglePark();
}

