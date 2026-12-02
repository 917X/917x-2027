#include <atomic>
#include <cmath>
#include <functional>

#include "EZ-Template/util.hpp"
#include "config.hpp"
#include "main.h"  // must come first - defines PROS_USE_SIMPLE_NAMES before api.h
#include "subsystem/telemetry.hpp"
#include "subsystems.hpp"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 110;
const int TURN_SPEED = 90;
const int SWING_SPEED = 110;

///
// Constants
///
void default_constants() {
  chassis.drive_width_set(10.5);
  // P, I, D, and Start I
  chassis.pid_drive_constants_forward_set(9.4, 0, 27);  // 52
  chassis.pid_drive_constants_backward_set(9.4, 0, 35);
  chassis.pid_heading_constants_set(5.6, 0, 24);             // Holds the robot straight while going forward without odom. 11 40
  chassis.pid_turn_constants_set(1.2, 0.1, 3, 15);           // Turn in place constants
  chassis.pid_swing_constants_set(4, 0.0, 35);               // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 60.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions
  // Exit conditions - (small exit time, small error, big exit time, big error, velocity exit time, mA timeout)
  // Taken from 2026 (917x-2026 devices.cpp) wherever 2026 was quicker; the rest is kept from this year
  chassis.pid_turn_exit_condition_set(90_ms, 1.75_deg, 150_ms, 5_deg, 250_ms, 250_ms);     // was 500, 500
  chassis.pid_swing_exit_condition_set(90_ms, 2_deg, 250_ms, 7_deg, 500_ms, 500_ms);       // unchanged - 2026 was the same or slower
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 150_ms, 3_in, 200_ms, 250_ms);         // was 500, 500
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 250_ms, 250_ms);   // was 500, 750
  chassis.pid_odom_drive_exit_condition_set(50_ms, 1.5_in, 100_ms, 5_in, 250_ms, 500_ms);  // was 90, 1, 250, -, 500, 750
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);
  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_forward_set(3.5_in, 40);
  chassis.slew_drive_constants_backward_set(0.5_in, 110);
  chassis.slew_swing_constants_set(3_in, 80);
  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);
  chassis.odom_look_ahead_set(7_in);             // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);    // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);       // This handles how aggressive the end of boomerang motions are
  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  // chassis.pid_drive_set(24_in, DRIVE_SPEED, false);
  // chassis.pid_wait();

  // chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  // chassis.pid_wait();

  // chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  // chassis.pid_wait();
  /*
  chassis.pid_turn_set(120,100,false);
  chassis.pid_wait();
  chassis.pid_turn_set(0,100,false);
  chassis.pid_wait();
  */
  // Swings the left side of the drivetrain until the robot hits 90 degrees
  // chassis.pid_swing_set(ez::LEFT_SWING, 90_deg, 110);
  // chassis.pid_wait();
  chassis.pid_drive_set(24_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick();
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick();
  chassis.pid_drive_set(24_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick();
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, false);
  chassis.pid_wait_quick();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait_quick();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait_quick();

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait_quick();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait_quick();

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait_quick();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

///
// Motion Chaining
///
void motion_chaining() {
  // Motion chaining is where motions all try to blend together instead of individual movements.
  // This works by exiting while the robot is still moving a little bit.
  // To use this, replace pid_wait with pid_wait_quick_chain.
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // Your final motion should still be a normal pid_wait
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Auto that tests everything
///
void combining_movements() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();

  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    // chassis.drive_sensor_reset();
    // chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}
///
// Auto-close claw
///
// All versions return right away and wait in a background task, so drive motions,
// the lift and anything else in the auton keep running while the claw waits.
// The claw closes as soon as clawDistance reads under CLAW_GRAB_MM.  If that never
// happens, the fallback closes it anyway:
//   claw_autoclose(800);                   -> after 800 ms
//   claw_autoclose({24, -24}, 15000);      -> once the robot is within 1 in of (24, -24), or after 15 s
//   claw_autoclose({24, -24}, 15000, 2);   -> same, but within 2 in
//   claw_autoclose(5000, Lift::LEVEL_1);   -> after 5 s, and the lift goes to LEVEL_1 once it's closed
// Every version opens the claw first, so it's ready to take the next pin.
// Calling any of them again cancels whatever close was still waiting.
const int CLAW_GRAB_MM = 60;
static std::atomic<int> claw_close_id{0};  // bumped every call so an older wait gives up

static bool claw_sees_object() { return clawDistance.get() < CLAW_GRAB_MM; }

// Fallback is a timeout in milliseconds (in driver mode, lift_pivot_after is true and timeout leaves the claw open)
void claw_autoclose(int timeout_ms, bool lift_pivot_after) {
  int id = ++claw_close_id;
  claw.set(true);  // true is open
  pros::Task([id, timeout_ms, lift_pivot_after]() {
    uint32_t start = pros::millis();
    while (id == claw_close_id) {
      if (claw_sees_object()) {
        claw.set(false);  // false is closed
        telemetry.log("CLAW", "autoclose grabbed after %lu ms", (unsigned long)(pros::millis() - start));
        if (lift_pivot_after) {
          pros::delay(100);  // give the claw a moment to grip before raising the arm
          if (id == claw_close_id && lift.state == Lift::MATCHLOADING) {
            lift.setPivot(lift.FRONT_SCORING_ANGLE);  // lift it just out of the loader - L1 then goes straight up from here
          }
        }
        return;
      }
      if (pros::millis() - start >= (uint32_t)timeout_ms) {
        // In an auton that means it missed its pin.  In driver it just means nothing got fed in
        if (telemetry.autonRunning())
          telemetry.alert("claw autoclose timed out after %d ms - %s", timeout_ms, lift_pivot_after ? "left open" : "closing");
        else
          telemetry.log("CLAW", "autoclose timed out after %d ms - %s", timeout_ms, lift_pivot_after ? "left open" : "closing");
        if (!lift_pivot_after) claw.set(false);  // auton fallback closes; driver mode leaves it open
        return;
      }
      pros::delay(10);
      std::cout << "Claw distance: " << clawDistance.get() << std::endl;
    }
  },
             "claw close");
}
// Same wait, then the lift goes to lift_state_after once the claw has closed:
//   claw_autoclose(5000, Lift::LEVEL_1);         -> grab, then up to front LEVEL_1
//   claw_autoclose(5000, Lift::LEVEL_1, false);  -> same, but a timeout leaves the claw open and the lift where it is
// The lift only moves if it's still in the state it was in when this was called, so put it where it
// should wait (e.g. MATCHLOADING) first.  A lift.set() or button press while it waits wins - a late
// timeout can't drag the lift back down in the middle of the auton.
// From MATCHLOADING the lift goes up right away - it doesn't wait for the arm to swing.
void claw_autoclose(int timeout_ms, Lift::LiftState lift_state_after, bool close_on_timeout) {
  int id = ++claw_close_id;
  claw.set(true);  // true is open
  Lift::LiftState waiting_state = lift.state;
  pros::Task([id, timeout_ms, lift_state_after, close_on_timeout, waiting_state]() {
    uint32_t start = pros::millis();
    while (id == claw_close_id) {
      bool timed_out = pros::millis() - start >= (uint32_t)timeout_ms;
      bool sees = claw_sees_object();
      if (sees || (timed_out && close_on_timeout)) {
        claw.set(false);  // false is closed
        if (sees)
          telemetry.log("CLAW", "autoclose grabbed after %lu ms - lift to %s", (unsigned long)(pros::millis() - start),
                        Lift::stateName(lift_state_after));
        else if (telemetry.autonRunning())
          telemetry.alert("claw autoclose timed out after %d ms - closed anyway, lift to %s", timeout_ms,
                          Lift::stateName(lift_state_after));
        else
          telemetry.log("CLAW", "autoclose timed out after %d ms - closed, lift to %s", timeout_ms,
                        Lift::stateName(lift_state_after));
        pros::delay(100);  // give the claw a moment to grip before lifting
        if (id == claw_close_id && lift.state == waiting_state) lift.set(lift_state_after);
        return;
      }
      if (timed_out) {  // close_on_timeout is false - leave the claw open
        if (telemetry.autonRunning())
          telemetry.alert("claw autoclose timed out after %d ms - left open", timeout_ms);
        else
          telemetry.log("CLAW", "autoclose timed out after %d ms - left open", timeout_ms);
        return;
      }
      pros::delay(10);
      std::cout << "Claw distance: " << clawDistance.get() << std::endl;
    }
  },
             "claw close then lift");
}

// Fallback is reaching a point on the field (inches), or timeout_ms if the point is never reached
void claw_autoclose(ez::pose target, int timeout_ms, double tolerance_in) {
  int id = ++claw_close_id;
  claw.set(true);  // true is open
  pros::Task([id, target, tolerance_in, timeout_ms]() {
    uint32_t start = pros::millis();
    while (id == claw_close_id) {
      if (claw_sees_object() ||
          util::distance_to_point(target, chassis.odom_pose_get()) <= tolerance_in ||
          pros::millis() - start >= (uint32_t)timeout_ms) {
        claw.set(false);  // false is closed
        return;
      }
      pros::delay(10);
    }
  },
             "claw close at point");
}

void claw_autoclose_matchloading(int timeout_ms, bool lift_pivot_after) {
  const int CLAW_GRAB_MM = 120;
  int id = ++claw_close_id;
  claw.set(true);  // true is open
  pros::Task([id, timeout_ms, lift_pivot_after]() {
    uint32_t start = pros::millis();
    while (id == claw_close_id) {
      if (claw_sees_object()) {
        claw.set(false);  // false is closed
        telemetry.log("CLAW", "autoclose grabbed after %lu ms", (unsigned long)(pros::millis() - start));
        if (lift_pivot_after) {
          pros::delay(100);  // give the claw a moment to grip before raising the arm
          if (id == claw_close_id && lift.state == Lift::MATCHLOADING) {
            lift.setPivot(lift.FRONT_SCORING_ANGLE);  // lift it just out of the loader - L1 then goes straight up from here
          }
        }
        return;
      }
      if (pros::millis() - start >= (uint32_t)timeout_ms) {
        // In an auton that means it missed its pin.  In driver it just means nothing got fed in
        if (telemetry.autonRunning())
          telemetry.alert("claw autoclose timed out after %d ms - %s", timeout_ms, lift_pivot_after ? "left open" : "closing");
        else
          telemetry.log("CLAW", "autoclose timed out after %d ms - %s", timeout_ms, lift_pivot_after ? "left open" : "closing");
        if (!lift_pivot_after) claw.set(false);  // auton fallback closes; driver mode leaves it open
        return;
      }
      pros::delay(10);
      std::cout << "Claw distance: " << clawDistance.get() << std::endl;
    }
  },
             "claw close");
}

/*
void driver_side_three_pin() {
  chassis.odom_xyt_set(-61, 0, 90);
  chassis.pid_odom_ptp_set({{-51, 0}, fwd, 90}, false);
  lift.set(Lift::LEVEL_2);
  clawPivot.set(true);
  chassis.pid_wait_quick();
  pros::delay(1000);
  chassis.pid_odom_ptp_set({{-65, 0}, rev, 60}, false);
  chassis.pid_wait_quick();
  lift.set(Lift::ROLLERS);
  pros::delay(1000);
  clawIntake.move(0);
  chassis.pid_odom_ptp_set({{-42, 0}, fwd, 90}, false);
  pros::delay(750);
  clawPivot.set(false);
  lift.set(Lift::LOADING);
  pros::delay(500);
  intake.set(Intake::INTAKE);
  clawIntake.move(-127);
  chassis.pid_wait_quick();
  chassis.pid_turn_set(0, 0);
  chassis.pid_wait_quick();
  pros::delay(750);
  chassis.pid_odom_ptp_set({{-42, -18}, rev, 90}, false);
  pros::delay(300);
  clawPivot.set(true);
  chassis.pid_wait_quick();
  pros::delay(200);
  lift.set(Lift::ZERO);
  clawIntake.move(50);
  pros::delay(500);
  lift.set(Lift::LEVEL_1);
  pros::delay(500);

  // pick up second pin
  chassis.pid_odom_ptp_set({{-44, 2}, fwd, 90}, false);
  lift.set(Lift::LEVEL_1);
  chassis.pid_wait_quick();
  chassis.pid_turn_set(-90, 90);
  chassis.pid_wait_quick();
  chassis.pid_odom_ptp_set({{-21, 2}, rev, 40}, false);
  clawPivot.set(true);
  clawIntake.move(100);
  chassis.pid_wait();
  lift.set(Lift::ZERO);
  double target = lift.ZERO_HEIGHT;
  double tolerance = 25.0;  // degrees

  while (std::abs(lift.height() - target) > tolerance) {
    pros::delay(10);
  }

  clawIntake.move(127);
  pros::delay(150);
  // chassis.pid_odom_ptp_set({{-41, 2}, fwd, 90}, false);
  // lift.set(Lift::LEVEL_1);
  // chassis.pid_wait_quick();
  // chassis.pid_turn_set(0, 90);
  // chassis.pid_wait_quick();
  // chassis.pid_odom_ptp_set({{-42, -19}, rev, 90}, false);
  // chassis.pid_wait_quick();
  // clawIntake.move(50);
  // pros::delay(30000);

  // // score second pin
  // clawIntake.move(0);
  // lift.set(Lift::LEVEL_3);
  // chassis.pid_turn_set({-41, -13}, rev, 90);
  // chassis.pid_wait_quick();
  // chassis.pid_odom_ptp_set({{-41, -13}, rev, 90}, false);
  // chassis.pid_wait_quick();
  // clawIntake.move(-127);
  // pros::delay(300);

  // // pick up third pin
  // chassis.pid_odom_ptp_set({{-29, -8}, fwd, 90}, false);
  // chassis.pid_wait_quick();
  // chassis.pid_turn_set({-27, -16}, rev, 90);
  // lift.set(Lift::LEVEL_2);
  // clawIntake.move(127);
  // chassis.pid_wait_quick();
  // chassis.pid_odom_ptp_set({{-27, -16}, rev, 90}, false);
  // chassis.pid_wait_quick();
  // lift.set(Lift::LEVEL_1);

  // // score third pin
  // chassis.pid_turn_set({-36, -20}, rev, 90);
  // lift.set(Lift::LEVEL_4);
  // clawIntake.move(0);
  // chassis.pid_wait_quick();
  // chassis.pid_odom_ptp_set({{-36, -20}, rev, 90}, false);
  // chassis.pid_wait_quick();
  // clawIntake.move(-127);
}
  */

void test_autoclose() {
  claw.set(true);
  chassis.pid_drive_set(26, 50);
  claw_autoclose(3000);
  chassis.pid_wait();
}

// ---------------------------------------------------------------------------
// Skills speed knobs.  Each one replaces a fixed wait or a slow drive that the run logs (runs 70-113) showed
// the robot sitting through.  If something gets less consistent, put that one knob back toward the old
// value in its comment - they're independent.
// ---------------------------------------------------------------------------
const int SKILLS_GRIP_MS = 150;                      // claw closed on a matchload -> start pulling it out.  Old: waited for the drive
                                                     // into the loader to finish, then 500 ms - ~0.9 s after the claw had closed
const int SKILLS_GRAB_TIMEOUT_MS = 1400;             // no pin by then (1.8 s into the drive, same as the old wait) -> pull out anyway
const double SKILLS_PULL_OUT_IN = 4;                 // inches it backs out of the loader at the old 40 before speeding up
const int SKILLS_BACKOUT_SPEED = 90;                 // the rest of the back-out.  Old: 40 the whole way
const int SKILLS_GOAL_FAST_SPEED = 90;               // backing into a goal...  Old: 50 the whole way
const double SKILLS_GOAL_SLOW_IN = 12;               // ...then 50 for the last this-many inches of the drive, so it hits the goal like before
const int SKILLS_GOAL1_FAST_SPEED = 60;              // goal 1 backs in slower than SKILLS_GOAL_FAST_SPEED.  Was 90, then 70
const int SKILLS_GOAL1_PIN3_AFTER_SCORE_MS = 200;    // goal 1's LEVEL_2 ground pin: after it scores, before backing off.  Was 0
const double SKILLS_GOAL2_BACK_IN = 24;              // goal 2's back pins: inches it backs into the goal before scoring.  Was 22
const double SKILLS_GOAL2_PIN2_ARM_UP = 4;           // goal 2's front LEVEL_1 pin: arm at FRONT_LEVEL_ANGLE + this.  Was 0
const double SKILLS_GOAL2_PIN2_PICKUP_UP = 60;       // ...lift this much over MATCHLOADING_HEIGHT picking it up.  Was 0, then 30
const double SKILLS_GOAL2_PIN2_SCORE_UP = 50;        // ...and this much over LEVEL_1_HEIGHT scoring it.  Was 0
const int SKILLS_GOAL2_PIN2_BACKOUT_SPEED = 60;      // ...backs out of the loader with it at this instead of SKILLS_BACKOUT_SPEED
const int SKILLS_GOAL2_PIN2_AFTER_BACKOUT_MS = 200;  // ...and waits this long after backing out, before turning to goal 2.  Was 0
const int SKILLS_LOADER_FAST_SPEED = 70;             // into the matchloader...  Old: 40 the whole way
const double SKILLS_LOADER_FAST_IN = 5;              // ...for this many inches, then 40 for the rest
const double SKILLS_LOADER_CONTACT_Y = -58.6;        // odom y once the claw has a pin, pressed against the matchloader.  Median
                                                     // of the first cycle in runs 70-121 (-57.3 to -59.4) - odom y was reset just
                                                     // before it.  If the back-out ends short of / past its spot every cycle, move this
const int SKILLS_STOPPED_RPM = 5;                    // backing into a goal: both drive sides under this...
const int SKILLS_STOPPED_MS = 60;                    // ...for this long counts as stopped against it.  Old: EZ's exit conditions
const int SKILLS_SCORE_DROP_SPEED = 90;              // lift.scoreDropSpeed during skills (sawpKinda uses 90 too).  Old: 50
const int SKILLS_FRONT_FAST_SPEED = 70;              // driving at the front of goal 2...  Old: 40 the whole way
const double SKILLS_FRONT_SLOW_IN = 8;               // ...then 40 once it's this close to where it sets the pin
const int SKILLS_SETTLE_BEFORE_SCORE_MS = 100;       // at a goal, before lift.score().  skills_back_into_goal already waited
                                                     // SKILLS_STOPPED_MS for it to stop.  Was 500, then 200
const int SKILLS_RELEASE_MS = 120;                   // lift.scoreReleaseTime during skills: claw opens -> score is done.  Old: 200
const int SKILLS_AFTER_SCORE_MS = 50;                // after scoring, before driving off.  Was 250, then 100.  With SKILLS_RELEASE_MS
                                                     // the claw has been open 170 ms when it drives off (was 300) - if it drags a
                                                     // pin off the goal, put this one back first

// Blocks until cond() is true or timeout_ms passes.  false if it timed out
static bool wait_for(const std::function<bool()>& cond, int timeout_ms) {
  uint32_t start = pros::millis();
  while (!cond()) {
    if (pros::millis() - start >= (uint32_t)timeout_ms) return false;
    pros::delay(10);
  }
  return true;
}

static bool claw_closed() { return !claw.get(); }  // claw true is open

static double dist_from(double x, double y) { return std::hypot(chassis.odom_x_get() - x, chassis.odom_y_get() - y); }

// Drives into the matchloader at 40 and takes the pin as soon as the claw has it, then backs out to `out`:
// the first SKILLS_PULL_OUT_IN at 40 (pulling the pin out of the loader, like before), the rest at
// backout_speed.  once_clear() runs as it speeds up - start the lift there so it's up by the end of the turn.
// No sensor faces the loader wall and nothing measures forward travel but the drive encoders, so odom y drifted
// ~1 in per cycle and the back-out (a point in odom) landed further up-field each time.  With a pin in the claw the
// robot is pressed against the loader, so odom y is set to SKILLS_LOADER_CONTACT_Y there before backing out.
static void skills_grab_matchload(double loader_x, ez::pose out, const std::function<void()>& once_clear,
                                  int backout_speed = SKILLS_BACKOUT_SPEED) {
  claw_autoclose(7000);
  // SKILLS_LOADER_FAST_SPEED for the first SKILLS_LOADER_FAST_IN, then the old 40 for the rest, so it meets the loader like before
  uint32_t entry_ms = pros::millis();
  ez::pose entry = chassis.odom_pose_get();
  chassis.pid_odom_ptp_set({{loader_x, -63}, fwd, SKILLS_LOADER_FAST_SPEED}, false);
  wait_for([&] { return dist_from(entry.x, entry.y) >= SKILLS_LOADER_FAST_IN; }, 400);
  chassis.pid_speed_max_set(40);
  int until_reset = 400 - static_cast<int>(pros::millis() - entry_ms);  // distance reset 400 ms in, like before
  if (until_reset > 0) pros::delay(until_reset);
  chassis.odom_x_set(distReset.left(chassis.odom_x_get()));
  if (wait_for(claw_closed, SKILLS_GRAB_TIMEOUT_MS)) {
    pros::delay(SKILLS_GRIP_MS);
    // Only here: on a timeout the robot may not be touching the loader
    double drifted_y = chassis.odom_y_get();
    telemetry.log("DIST", "loader contact: y %.2f -> %.2f (%+.2f)", drifted_y, SKILLS_LOADER_CONTACT_Y,
                  SKILLS_LOADER_CONTACT_Y - drifted_y);
    chassis.odom_y_set(SKILLS_LOADER_CONTACT_Y);
  } else {
    telemetry.alert("no matchload after %d ms - pulling out", 400 + SKILLS_GRAB_TIMEOUT_MS);
    chassis.pid_wait();
  }

  ez::pose start = chassis.odom_pose_get();
  chassis.pid_odom_ptp_set({{out.x, out.y}, rev, 40}, false);
  wait_for([&] { return dist_from(start.x, start.y) >= SKILLS_PULL_OUT_IN; }, 1000);
  chassis.pid_speed_max_set(backout_speed);
  once_clear();
  chassis.pid_wait();
}

// Backs into a goal: SKILLS_GOAL_FAST_SPEED most of the way, then 50 for the last SKILLS_GOAL_SLOW_IN.  inches is negative.
// Returns once the robot has stopped against the goal (both sides under SKILLS_STOPPED_RPM for SKILLS_STOPPED_MS).
// EZ's exit conditions took another ~0.2-0.4 s to notice - the drive PID keeps pushing into the goal either way
static void skills_back_into_goal(double inches, int fast_speed = SKILLS_GOAL_FAST_SPEED) {
  chassis.pid_drive_set(inches, fast_speed, false);
  chassis.pid_wait_until(inches + SKILLS_GOAL_SLOW_IN);
  chassis.pid_speed_max_set(50);
  int still_ms = 0;
  wait_for([&] {
    bool stopped = std::abs(chassis.drive_velocity_left()) < SKILLS_STOPPED_RPM &&
                   std::abs(chassis.drive_velocity_right()) < SKILLS_STOPPED_RPM;
    still_ms = stopped ? still_ms + 10 : 0;
    return still_ms >= SKILLS_STOPPED_MS;
  },
           500);  // never longer than EZ's old exit - pushing into a goal can jitter over SKILLS_STOPPED_RPM
}

// Straight pid_drive_set forward to (x, y), in place of a point-to-point: the distance and heading come from odom
// right now, and the drive holds that heading the whole way.  Returns the distance it set
static double skills_drive_to(double x, double y, int speed, int min_speed = 0) {
  double dx = x - chassis.odom_x_get();
  double dy = y - chassis.odom_y_get();
  double inches = std::hypot(dx, dy);
  double heading = util::to_deg(std::atan2(dx, dy));  // EZ: 0 is +y, 90 is +x
  double now = chassis.odom_theta_get();
  heading += std::round((now - heading) / 360.0) * 360.0;  // same full turn as the robot, so it doesn't spin around
  chassis.pid_drive_set(inches, speed, min_speed, false, true, heading);
  return inches;
}

// Drive forward to (x, y) at SKILLS_FRONT_FAST_SPEED, slowing to 40 for the last SKILLS_FRONT_SLOW_IN - for
// setting a pin on goal 2 from the front.  The last few inches are the same speed as before
static void skills_front_place(double x, double y) {
  double inches = skills_drive_to(x, y, SKILLS_FRONT_FAST_SPEED);
  chassis.pid_wait_until(inches - SKILLS_FRONT_SLOW_IN);
  chassis.pid_speed_max_set(40);
  chassis.pid_wait();
}

// Repeatable matchloading + scoring routine for skills.
//   back:  true = score on back, false = score on front
//   goal:  1 = 1st goal (back only; front defaults to back), 2 = 2nd goal (front or back)
//   level: 0 = front initial-pin / matchload placement (height 290, pivot 295, open claw)
//          1-5 = Lift::LEVEL_1..LEVEL_5 (uses `back` for LEVEL_2-3)
void matchload_skillz(bool back, int goal, int level) {
  char stepName[48];
  snprintf(stepName, sizeof(stepName), "matchload goal %d %s level %d", goal, back ? "back" : "front", level);
  telemetry.step(stepName);
  // For dA DEBUG
  if (goal == 1 && back) {
    printf("[matchload_skillz] Case: 1st goal - BACK | Level: %d\n", level);
  } else if (goal == 1 && !back) {
    printf("[matchload_skillz] Case: 1st goal - FRONT does not exist, defaulting to 1st goal - BACK | Level: %d\n", level);
    back = true;
  } else if (goal == 2 && back) {
    printf("[matchload_skillz] Case: 2nd goal - BACK | Level: %d\n", level);
  } else if (goal == 2 && !back) {
    printf("[matchload_skillz] Case: 2nd goal - FRONT | Level: %d\n", level);
  } else {
    printf("[matchload_skillz] Case: Unknown goal (%d), defaulting to 1st goal - BACK | Level: %d\n", goal, level);
    goal = 1;
    back = true;
  }
  if (level == 0) {
    printf("[matchload_skillz] Level 0: front initial-pin / matchload height\n");
  }
  fflush(stdout);

  // Goal 2's front LEVEL_1 pin picks up and scores a little higher.  Put back after it scores, at the end of this function
  bool goal2_pin2 = goal == 2 && !back && level == 1;
  const double matchload_height = lift.MATCHLOADING_HEIGHT;
  const double level1_height = lift.LEVEL_1_HEIGHT;
  if (goal2_pin2) {
    lift.MATCHLOADING_HEIGHT += SKILLS_GOAL2_PIN2_PICKUP_UP;
    lift.LEVEL_1_HEIGHT += SKILLS_GOAL2_PIN2_SCORE_UP;
  }

  // Pick fwd or rev to {61, -48} based on which way the robot is currently facing so this can be repeated
  double cur_x = chassis.odom_x_get();
  double cur_y = chassis.odom_y_get();
  double theta_rad = util::to_rad(chassis.odom_theta_get());
  double dx = 60.0 - cur_x;
  double dy = -48.0 - cur_y;
  ez::drive_directions approach_dir = (dx * sin(theta_rad) + dy * cos(theta_rad)) >= 0 ? fwd : rev;

  // Coming out of goal 2 (front or back), pull out half the distance and go the rest of the way straight into the loader
  double exit_x = (goal == 2) ? (cur_x + 61.0) / 2.0 : 61.0;
  double exit_y = (goal == 2) ? (cur_y + -48.0) / 2.0 : -48.0;
  chassis.pid_odom_ptp_set({{exit_x, exit_y}, approach_dir, 110}, false);
  lift.set(Lift::MATCHLOADING);  // start lowering + swinging arm from BACK_ANGLE during the drive so it's ready in time
  claw.set(true);
  chassis.pid_wait_quick_chain();  // straight into the turn - it settles fully, so the distance reset after it is the same

  chassis.pid_turn_set(180, 127);
  chassis.pid_wait();
  lift.waitUntilCompletion(800, true);  // ensure arm finished swinging to MATCHLOADING before entering loader
  chassis.odom_x_set(distReset.left(chassis.odom_x_get()));
  std::cout << chassis.odom_x_get() << ", " << chassis.odom_y_get() << ", " << chassis.odom_theta_get() << std::endl;

  // Move lift to requested level
  auto set_target_level = [&](bool use_back) {
    switch (level) {
      case 0:
        lift.pivotSpeed = 60;
        lift.setHeight(400);
        lift.setPivot(278);
        break;
      case 1:
        lift.setLevel(Lift::LEVEL_1, use_back);
        break;
      case 2:
        lift.setLevel(Lift::LEVEL_2, use_back);
        break;
      case 3:
        lift.setLevel(Lift::LEVEL_3, use_back);
        break;
      case 4:
        lift.setLevel(Lift::LEVEL_4, use_back);
        break;
      case 5:
        lift.setLevel(Lift::LEVEL_5, use_back);
        break;
      default:
        printf("[matchload_skillz] Unknown level (%d), defaulting to LEVEL_3\n", level);
        fflush(stdout);
        lift.setLevel(Lift::LEVEL_3, use_back);
        break;
    }
  };

  auto release_pin = [&]() {
    if (level == 0) {
      claw.set(true);
      pros::delay(200);
      lift.pivotSpeed = 127;
    } else {
      pros::delay(SKILLS_SETTLE_BEFORE_SCORE_MS);
      lift.score();
      lift.waitUntilCompletion(1000);
    }
  };

  // Grab, pull out to (57, -42), and start the lift for this level on the way - it used to start at the turn below,
  // and LEVEL_4 / LEVEL_5 then made the robot sit 0.3-0.85 s after the turn waiting for it
  skills_grab_matchload(61, {57, -46}, [&] { set_target_level(back); }, goal2_pin2 ? SKILLS_GOAL2_PIN2_BACKOUT_SPEED : SKILLS_BACKOUT_SPEED);
  if (goal2_pin2) pros::delay(SKILLS_GOAL2_PIN2_AFTER_BACKOUT_MS);

  // The back goals: lift.waitUntilCompletion() sits between starting the turn and pid_wait_quick_chain(), so the lift
  // finishes during the turn.  The chain goes straight into the drive, which holds the heading the turn ends on
  if (goal == 1) {
    // 1st goal - BACK (front defaults here)
    chassis.pid_turn_set({32, -44}, rev, 127);  // was -43, then -41.5, then -40.5
    if (level != 0) lift.waitUntilCompletion(4000);
    // pid_wait, not quick_chain: the drive holds the heading the turn ends on, so let the turn settle exactly
    chassis.pid_wait();
    skills_back_into_goal(-30, SKILLS_GOAL1_FAST_SPEED);
    release_pin();
    lift.setHeight(-10);
    pros::delay(SKILLS_AFTER_SCORE_MS);
  } else if (back) {
    // 2nd goal - BACK
    chassis.pid_turn_set({50.5, -30}, rev, 127);
    if (level != 0) lift.waitUntilCompletion(4000);
    chassis.pid_wait_quick_chain();
    skills_back_into_goal(-SKILLS_GOAL2_BACK_IN);
    release_pin();
    lift.setHeight(-10);
    pros::delay(SKILLS_AFTER_SCORE_MS);
  } else {
    // 2nd goal - FRONT
    chassis.pid_turn_set({51.5, -31}, fwd, 90);
    chassis.pid_wait();
    if (level != 0) lift.waitUntilCompletion(4000);
    // After the lift's there, so the arm doesn't leave FRONT_SCORING_ANGLE early.  score() keeps this angle
    if (level == 1) lift.setPivot(lift.FRONT_LEVEL_ANGLE + SKILLS_GOAL2_PIN2_ARM_UP);
    skills_front_place(51.5, -31);
    release_pin();
  }

  if (goal2_pin2) {
    lift.MATCHLOADING_HEIGHT = matchload_height;
    lift.LEVEL_1_HEIGHT = level1_height;
  }
}

// The start of skills, from the starting spot: places the preload on goal 1, picks up the ground pin at (24, -31.5)
// and scores it on goal 1 at LEVEL_1, then picks up the pin at (48.1, -48) and scores it on goal 1 at LEVEL_2.
// Sets the skills lift and turn settings first.  skillz() starts with it and goes on to the matchloads, and
// skills_first_three_pins_driver() runs it alone for driver (UP + X)
static void skills_first_three_pins() {
  lift.matchloadPushTolerance = 1;
  lift.scoreDropSpeed = SKILLS_SCORE_DROP_SPEED;
  lift.scoreReleaseTime = SKILLS_RELEASE_MS;
  lift.pivotSpeed = 127;
  // default_constants() ends a turn after 250 ms at the motor current limit.  A ~90 deg turn at 127 from a stop sits at
  // the limit about that long just speeding up, so the turn to 180 at the matchloader sometimes quit ~0.3 s in, 45-50 deg
  // short (run 113 twice) - then the distance reset read the wall at that angle, set x 6 in off, and the robot missed
  // the matchload.  500 ms only changes anything when a turn is really stuck.
  chassis.pid_turn_exit_condition_set(90_ms, 1.75_deg, 150_ms, 5_deg, 250_ms, 500_ms);
  chassis.odom_pose_set({-0.5, -62.5, 180});
  telemetry.step("toggle");
  toggleMotor.move(127);
  pros::delay(650);
  toggleMotor.move(0);

  telemetry.step("swing");
  chassis.pid_swing_exit_condition_set(90_ms, 2_deg, 150_ms, 7_deg, 100_ms, 100_ms);
  chassis.pid_swing_set(ez::LEFT_SWING, 80, 110);
  chassis.pid_wait();
  chassis.odom_y_set(distReset.right(chassis.odom_y_get()));
  // chassis.pid_odom_ptp_set({{-0.5, -48.5}, rev, 90}, false);
  // chassis.pid_wait_quick();
  // chassis.pid_turn_set(90, 127);
  // chassis.pid_wait();
  lift.pivotSpeed = 60;
  // lift.set(Lift::FLOORPIN);
  lift.setHeight(290);
  lift.setPivot(272);
  // chassis.pid_odom_ptp_set({{14.9, -48.5}, fwd, 90}, false);
  // chassis.pid_wait_quick();
  telemetry.step("drive to first goal");
  skills_drive_to(0, -51.3, 100, 70);  // was a point-to-point to (0, -50.8)
  chassis.pid_wait_quick_chain(5);
  chassis.pid_drive_set(13.5, 127, false, true, 90);
  chassis.pid_wait();
  telemetry.step("release at first goal");
  lift.waitUntilCompletion(750);
  pros::delay(200);
  // lift.score();
  claw.set(true);
  pros::delay(200);
  lift.pivotSpeed = 127;

  chassis.odom_x_set(distReset.front(chassis.odom_x_get()));

  telemetry.step("back off first goal");
  chassis.pid_drive_set(-8, 90, false);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait();

  telemetry.step("get pin (23, -34)");
  chassis.pid_turn_set({24, -31.5}, fwd, 127);  // 18.5
  // quick_chain, not pid_wait: the point-to-point below steers to the pin anyway.  The robot slides ~4 in during
  // this turn, so the turn's target moves and it used to sit ~8 deg off waiting on the exit (runs 117-121)
  chassis.pid_wait_quick_chain();
  claw_autoclose(7000, Lift::LEVEL_1);
  chassis.pid_odom_ptp_set({{24, -31.5}, fwd, 70}, false, 13, 30);
  chassis.pid_wait();
  // Was a flat 750 ms.  The claw has almost always closed before the drive ends (autoclose sends the lift up), so turn
  // once it's had a moment to grip.  No pin yet: waits up to the old 750 ms for it
  if (wait_for(claw_closed, 750)) pros::delay(SKILLS_GRIP_MS);
  lift.set(Lift::LEVEL_1);
  telemetry.step("score LEVEL_1 (27.2, -48)");
  chassis.pid_turn_set({27.7, -48}, fwd, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(17, 85, false);  // was 70
  chassis.pid_wait();
  lift.score();
  // claw.set(true);
  lift.waitUntilCompletion(1000);

  chassis.pid_drive_set(-8, 90, false);
  chassis.pid_wait();
  lift.set(Lift::MATCHLOADING);
  claw.set(true);

  telemetry.step("get pin (47.8, -46)");
  chassis.pid_turn_set({48.1, -48.0}, fwd, 127);
  chassis.pid_wait_quick_chain();  // same as the turn to the first pin
  claw_autoclose(7000, Lift::LEVEL_2);
  chassis.pid_odom_ptp_set({{48.1, -48.0}, fwd, 70}, false, 14, 30);
  chassis.pid_wait();
  bool had_pin2 = claw_closed();  // autoclose usually closed it during the drive - then there's nothing to wait for
  claw.set(false);
  if (!had_pin2) pros::delay(200);
  lift.set(Lift::LEVEL_2);

  telemetry.step("score LEVEL_2 (31, -49)");
  chassis.pid_turn_set({31, -51}, fwd, 127);
  chassis.pid_wait();
  // chassis.pid_odom_ptp_set({{31, -49}, fwd, 70}, false);
  // chassis.pid_wait();
  chassis.pid_drive_set(24, 75, false);  // was 60
  chassis.pid_wait();
  lift.waitUntilCompletion(1000);
  lift.score();
  // claw.set(true);
  lift.waitUntilCompletion(1200);
  pros::delay(SKILLS_GOAL1_PIN3_AFTER_SCORE_MS);
}

void skills_first_three_pins_driver() {
  const double normal_push_tolerance = lift.matchloadPushTolerance;  // all put back at the end, for driver
  const int normal_drop_speed = lift.scoreDropSpeed;
  const int normal_release_ms = lift.scoreReleaseTime;
  const pros::motor_brake_mode_e_t normal_brake = chassis.drive_brake_get();

  // What autonomous() does before an auton, minus telemetry.autonStart(): on a comp switch telemetry calls an
  // auton during driver cut off right away, so this logs as part of driver instead
  lift.pivotManual = false;
  if (lift.state == Lift::RAW_UP || lift.state == Lift::RAW_DOWN)
    lift.set(Lift::ZERO);
  chassis.pid_targets_reset();
  chassis.drive_imu_reset();
  chassis.drive_sensor_reset();
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  telemetry.event("UP + X: skills first three pins");

  skills_first_three_pins();
  // An autoclose that never saw its pin is still waiting - cancel it, or it could shut the claw on the driver later
  ++claw_close_id;

  lift.matchloadPushTolerance = normal_push_tolerance;
  lift.scoreDropSpeed = normal_drop_speed;
  lift.scoreReleaseTime = normal_release_ms;
  chassis.drive_brake_set(normal_brake);
}

void skillz() {
  const int normal_drop_speed = lift.scoreDropSpeed;  // put back at the end, for driver
  const int normal_release_ms = lift.scoreReleaseTime;
  skills_first_three_pins();

  // MATCHLOAD START
  chassis.odom_y_set(-distReset.left(-chassis.odom_y_get()));
  chassis.odom_x_set(distReset.back(chassis.odom_x_get()));
  std::cout << chassis.odom_x_get() << ", " << chassis.odom_y_get() << ", " << chassis.odom_theta_get() << std::endl;
  matchload_skillz(true, 1, 3);
  matchload_skillz(true, 1, 4);
  matchload_skillz(true, 1, 5);

  // Matchload -> 2nd goal FRONT (hardcoded, lifts up ~300 to initial score height right after grabbing)
  telemetry.step("matchload goal 2 front level 0");
  chassis.pid_odom_ptp_set({{60.4, -50}, fwd, 90}, false);
  lift.setHeight(-10);
  claw.set(true);
  chassis.pid_wait_quick_chain();  // into the turn, same as matchload_skillz

  lift.set(Lift::MATCHLOADING);
  chassis.pid_turn_set(180, 127);
  chassis.pid_wait();
  chassis.odom_x_set(distReset.left(chassis.odom_x_get()));
  std::cout << chassis.odom_x_get() << ", " << chassis.odom_y_get() << ", " << chassis.odom_theta_get() << std::endl;

  // Lift up ~300 higher initially (same height/pivot as initial score) - starts once the pin's out of the loader
  skills_grab_matchload(60.2, {58, -42}, [] {
    lift.pivotSpeed = 60;
    lift.setHeight(750);
    lift.setPivot(268);  // was 270 - lower is tilted further up
  });

  chassis.pid_turn_set({51.5, -31}, fwd, 127);
  chassis.pid_wait();
  skills_front_place(51.5, -31);
  lift.setHeight(500);
  pros::delay(250);
  claw.set(true);
  pros::delay(200);
  lift.pivotSpeed = 127;
  matchload_skillz(false, 2, 1);
  matchload_skillz(true, 2, 2);
  matchload_skillz(true, 2, 3);

  // Park.  Stay wide enough in x ({64.5, 0}) to clear goal 2 on the way up while avoiding jamming at x=67,
  // then press into the spinner and hold on it before backing up to park.
  telemetry.step("park");
  chassis.pid_drive_set(13, 127, false);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_ptp_set({{68, 0}, rev, 127}, false);  // high x to swing wide past goal 2 on the way to the roller
  chassis.pid_wait_quick_chain();
  // Start the spinner right as we turn in and keep it running through the dwell
  pros::Task([] {
    toggleMotor.move(127);
    pros::delay(2200);
    toggleMotor.move(0);
  });
  chassis.pid_turn_set(90, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(6, 127, false);  // press firmly into the spinner wall
  chassis.pid_wait_quick();
  pros::delay(500);  // stay on the spinner longer before backing off to park
  chassis.pid_drive_set(-52, 127, false);
  chassis.pid_wait_quick();
  lift.scoreDropSpeed = normal_drop_speed;
  lift.scoreReleaseTime = normal_release_ms;
}

/*
lift.matchloadPushTolerance=1;
lift.pivotSpeed = 127;
chassis.odom_pose_set({-0.5, -62.5, 180});
toggleMotor.move(127);
pros::delay(650);
toggleMotor.move(0);

chassis.pid_swing_exit_condition_set(90_ms, 2_deg, 150_ms, 7_deg, 100_ms, 100_ms);
chassis.pid_swing_set(ez::LEFT_SWING, 80, 100);
chassis.pid_wait();
// chassis.pid_odom_ptp_set({{-0.5, -48.5}, rev, 90}, false);
// chassis.pid_wait_quick();
// chassis.pid_turn_set(90, 127);
// chassis.pid_wait();
lift.pivotSpeed = 60;
// lift.set(Lift::FLOORPIN);
lift.setHeight(290);
lift.setPivot(295);
// chassis.pid_odom_ptp_set({{14.9, -48.5}, fwd, 90}, false);
// chassis.pid_wait_quick();
chassis.pid_odom_ptp_set({{0, -51.3}, fwd, 100, 70}, false);
chassis.pid_wait_quick_chain(5);
chassis.pid_drive_set(12.8, 127, false, true, 90);
chassis.pid_wait();
lift.waitUntilCompletion(750);
pros::delay(200);
// lift.score();
claw.set(true);
pros::delay(500);
lift.pivotSpeed = 127;

chassis.odom_x_set(distReset.front(chassis.odom_x_get()));

chassis.pid_drive_set(-8, 90, false);
lift.set(Lift::MATCHLOADING);
chassis.pid_wait();

chassis.pid_turn_set({22.9, -33}, fwd, 127); //18.5
chassis.pid_wait();
claw_autoclose(7000, Lift::LEVEL_1);
chassis.pid_odom_ptp_set({{22.9, -33}, fwd, 40}, false);
chassis.pid_wait();
pros::delay(750);
lift.set(Lift::LEVEL_1);
chassis.pid_turn_set({27.2, -48}, fwd, 127);
chassis.pid_wait();

chassis.pid_drive_set(14.5, 70, false);
chassis.pid_wait();
lift.score();
// claw.set(true);
lift.waitUntilCompletion(1000);
chassis.odom_y_set(-distReset.front(-chassis.odom_y_get()));
chassis.pid_drive_set(-8, 90, false);
chassis.pid_wait();
lift.set(Lift::MATCHLOADING);
claw.set(true);

chassis.pid_turn_set({49, -49.8}, fwd, 127);
chassis.pid_wait();
claw_autoclose(7000, Lift::LEVEL_2);
chassis.pid_odom_ptp_set({{49, -49.8}, fwd, 40}, false);
chassis.pid_wait();
claw.set(false);
pros::delay(200);
lift.set(Lift::LEVEL_2);

chassis.pid_turn_set({31, -52}, fwd, 100);
chassis.pid_wait();
// chassis.pid_odom_ptp_set({{31, -49}, fwd, 70}, false);
// chassis.pid_wait();
chassis.pid_drive_set(20, 60, false);
chassis.pid_wait();
lift.waitUntilCompletion(1000);
lift.score();
// claw.set(true);
lift.waitUntilCompletion(1000);
*/
void sawpKinda() {
  chassis.pid_turn_exit_condition_set(90_ms, 1.75_deg, 150_ms, 5_deg, 150_ms, 150_ms);
  lift.scoreDropSpeed = 90;
  lift.matchloadPushTolerance = 1;
  lift.pivotSpeed = 127;
  chassis.odom_pose_set({-0.5, -62.5, 180});
  telemetry.step("toggle");
  toggleMotor.move(127);
  pros::delay(650);
  toggleMotor.move(0);

  telemetry.step("swing");
  chassis.pid_swing_exit_condition_set(90_ms, 2_deg, 150_ms, 7_deg, 100_ms, 100_ms);
  chassis.pid_swing_set(ez::LEFT_SWING, 80, 110);
  chassis.pid_wait_quick_chain();
  chassis.odom_y_set(distReset.right(chassis.odom_y_get()));
  // chassis.pid_odom_ptp_set({{-0.5, -48.5}, rev, 90}, false);
  // chassis.pid_wait_quick();
  // chassis.pid_turn_set(90, 127);
  // chassis.pid_wait();
  lift.pivotSpeed = 60;
  // lift.set(Lift::FLOORPIN);
  lift.setHeight(310);
  lift.setPivot(295);
  // chassis.pid_odom_ptp_set({{14.9, -48.5}, fwd, 90}, false);
  // chassis.pid_wait_quick();
  telemetry.step("drive to first goal");
  chassis.pid_odom_ptp_set({{0, -51.7}, fwd, 100, 70}, false);
  chassis.pid_wait_quick_chain(5);
  chassis.pid_drive_set(13.5, 127, false, true, 90);
  chassis.pid_wait();
  telemetry.step("release at first goal");
  lift.waitUntilCompletion(500);
  pros::delay(200);
  // lift.score();
  claw.set(true);
  pros::delay(200);
  lift.pivotSpeed = 127;

  chassis.odom_x_set(distReset.front(chassis.odom_x_get()));

  telemetry.step("back off first goal");
  chassis.pid_odom_ptp_set({{-2, -48}, rev, 90}, false);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait_quick_chain();

  telemetry.step("get pin (1, -33)");
  chassis.pid_turn_set({0, -28}, fwd, 127);
  chassis.pid_wait_quick_chain();
  claw_autoclose(7000, Lift::LEVEL_1);
  chassis.pid_odom_ptp_set({{1, -33}, fwd, 60}, false, 10, 40);
  chassis.pid_wait();
  telemetry.step("score LEVEL_1 (24, -48)");
  chassis.pid_turn_set({24, -48}, fwd, 127);
  chassis.pid_wait();
  chassis.pid_drive_set(30, 70, false);
  chassis.pid_wait();
  lift.score();
  lift.waitUntilCompletion(500);
  chassis.pid_drive_set(-12, 90, false);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait();

  telemetry.step("get pin (24.5, -27)");
  chassis.pid_turn_set({24.5, -27}, fwd, 127);  // 18.5
  chassis.pid_wait_quick_chain();
  claw_autoclose(7000, Lift::LEVEL_2);
  chassis.pid_odom_ptp_set({{24.5, -27}, fwd, 60}, false);
  chassis.pid_wait();
  // pros::delay(750);
  lift.set(Lift::LEVEL_2);
  telemetry.step("score LEVEL_2 (30, -48.2)");
  chassis.pid_turn_set({30, -48.2}, fwd, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(20, 70, false);
  chassis.pid_wait();
  lift.score();
  // claw.set(true);
  lift.waitUntilCompletion(500);

  chassis.pid_drive_set(-8, 90, false);
  chassis.pid_wait();
  lift.set(Lift::MATCHLOADING);
  claw.set(true);

  telemetry.step("get pin (48.5, -49.8)");
  chassis.pid_turn_set({48.5, -49.8}, fwd, 127);
  chassis.pid_wait();
  claw_autoclose(7000, Lift::LEVEL_3);
  chassis.pid_odom_ptp_set({{48.5, -49.8}, fwd, 70}, false, 10, 40);
  chassis.pid_wait();
  claw.set(false);
  lift.set(Lift::LEVEL_3);

  telemetry.step("score LEVEL_3 (31, -53)");
  chassis.pid_turn_set({31, -53}, fwd, 100);
  chassis.pid_wait();
  // chassis.pid_odom_ptp_set({{31, -49}, fwd, 70}, false);
  // chassis.pid_wait();
  chassis.pid_drive_set(24, 60, false);
  chassis.pid_wait();
  lift.waitUntilCompletion(500);
  lift.score();
  // claw.set(true);
  lift.waitUntilCompletion(500);

  // chassis.pid_drive_set(-12, 90, false);
  // lift.set(Lift::MATCHLOADING);
  // chassis.pid_wait();
  // chassis.pid_turn_set({32,-63}, fwd, 127);
  // chassis.pid_wait();
  // chassis.pid_odom_ptp_set({{32,-63}, fwd, 70}, false);
  // chassis.pid_wait_quick_chain();
  // chassis.pid_swing_set(ez::RIGHT_SWING,-140,90,-10);
  // chassis.pid_wait();
  // claw.set(false);
  // pros::delay(500);
  // chassis.pid_swing_set(ez::RIGHT_SWING,-45,90);
  // chassis.pid_wait();

  lift.scoreDropSpeed = 50;
}

void wall_auto() {
  lift.matchloadPushTolerance = 1;
  lift.pivotSpeed = 127;
  chassis.odom_pose_set({-0.5, -62.5, 180});
  telemetry.step("toggle");
  toggleMotor.move(127);
  pros::delay(650);
  toggleMotor.move(0);

  telemetry.step("swing");
  chassis.pid_swing_exit_condition_set(90_ms, 2_deg, 150_ms, 7_deg, 100_ms, 100_ms);
  chassis.pid_swing_set(ez::LEFT_SWING, 80, 110);
  chassis.pid_wait_quick_chain();
  chassis.odom_y_set(distReset.right(chassis.odom_y_get()));
  // chassis.pid_odom_ptp_set({{-0.5, -48.5}, rev, 90}, false);
  // chassis.pid_wait_quick();
  // chassis.pid_turn_set(90, 127);
  // chassis.pid_wait();
  lift.pivotSpeed = 60;
  // lift.set(Lift::FLOORPIN);
  lift.setHeight(290);
  lift.setPivot(295);
  // chassis.pid_odom_ptp_set({{14.9, -48.5}, fwd, 90}, false);
  // chassis.pid_wait_quick();
  telemetry.step("drive to first goal");
  chassis.pid_odom_ptp_set({{0, -51.3}, fwd, 100, 70}, false);
  chassis.pid_wait_quick_chain(5);
  chassis.pid_drive_set(13.5, 95, false, true, 90);
  chassis.pid_wait();
  telemetry.step("release at first goal");
  lift.waitUntilCompletion(750);
  pros::delay(200);
  // lift.score();
  claw.set(true);
  lift.pivotSpeed = 127;

  // first wall pin
  telemetry.step("get first wall pin (22.1, -63)");
  chassis.pid_odom_ptp_set({{2, -51}, rev, 100}, false);
  lift.setHeight(0);
  lift.setPivot(276);
  chassis.pid_wait();
  chassis.pid_turn_set(130, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_ptp_set({{22.1, -63}, fwd, 50}, false, 15, 30);
  chassis.pid_wait();
  chassis.pid_drive_set(-2, 50);
  chassis.pid_wait_quick_chain();
  chassis.pid_swing_exit_condition_set(90_ms, 2_deg, 90_ms, 7_deg, 90_ms, 90_ms);
  chassis.pid_swing_set(ez::LEFT_SWING, 180, 100, 0);
  chassis.pid_wait();
  claw.set(false);

  // pros::delay(300);
  telemetry.step("score first wall pin (24, -49)");
  chassis.pid_odom_ptp_set({{10, -63.5}, rev, 80}, false);
  lift.set(Lift::LEVEL_1);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set({29, -49.6}, fwd, 127);
  chassis.pid_wait_quick_chain(8);
  chassis.pid_drive_set(12, 60, false, true, 50);
  chassis.pid_wait();
  // lift.score();
  lift.setHeight(1000);
  claw.set(true);
  pros::delay(200);
  chassis.pid_drive_set(-2, 90, 60, true);
  lift.setHeight(1100);
  chassis.pid_wait_quick_chain(3);

  // second pin
  telemetry.step("get second wall pin (-15, -63)");
  chassis.pid_odom_ptp_set({{-1.4, -51}, rev, 80}, false);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-130, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_ptp_set({{-19.9, -65.4}, fwd, 60}, false, 15, 30);
  chassis.pid_wait();
  chassis.pid_drive_set(-2, 40);
  chassis.pid_wait_quick_chain();
  chassis.pid_swing_set(ez::RIGHT_SWING, 183, 100, 0);
  chassis.pid_wait();
  claw.set(false);
  telemetry.step("score second wall pin (-24, -48)");
  chassis.pid_odom_ptp_set({{-16, -61.5}, rev, 80}, false);
  lift.set(Lift::LEVEL_1);
  chassis.pid_wait_quick_chain();

  lift.setPivot(260);
  chassis.pid_turn_set({-32, -51}, fwd, 127);
  chassis.pid_wait_quick_chain(8);
  chassis.pid_drive_set(4, 60, false);
  chassis.pid_wait_quick_chain(5);
  // claw.set(true);
  lift.score();
}

void wall_to_ground_auto() {
  lift.matchloadPushTolerance = 1;
  lift.pivotSpeed = 127;
  chassis.odom_pose_set({-0.5, -62.5, 180});
  telemetry.step("toggle");
  toggleMotor.move(127);
  pros::delay(650);
  toggleMotor.move(0);

  telemetry.step("swing");
  chassis.pid_swing_exit_condition_set(90_ms, 2_deg, 150_ms, 7_deg, 100_ms, 100_ms);
  chassis.pid_swing_set(ez::LEFT_SWING, 80, 110);
  chassis.pid_wait_quick_chain();
  // chassis.pid_odom_ptp_set({{-0.5, -48.5}, rev, 90}, false);
  // chassis.pid_wait_quick();
  // chassis.pid_turn_set(90, 127);
  // chassis.pid_wait();
  lift.pivotSpeed = 60;
  // lift.set(Lift::FLOORPIN);
  lift.setHeight(290);
  lift.setPivot(295);
  // chassis.pid_odom_ptp_set({{14.9, -48.5}, fwd, 90}, false);
  // chassis.pid_wait_quick();
  telemetry.step("drive to first goal");
  chassis.pid_odom_ptp_set({{0, -51.5}, fwd, 100, 70}, false);
  chassis.pid_wait_quick_chain(5);
  chassis.pid_drive_set(13.5, 127, false, true, 90);
  chassis.pid_wait();
  telemetry.step("release at first goal");
  lift.waitUntilCompletion(500);
  pros::delay(200);
  // lift.score();
  claw.set(true);
  lift.pivotSpeed = 127;

  // first wall pin
  telemetry.step("get wall pin (22.1, -63)");
  chassis.pid_odom_ptp_set({{2, -51}, rev, 100}, false);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait();
  chassis.pid_turn_set(100, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_ptp_set({{22.1, -63}, fwd, 50}, false, 15, 30);  // 21.3
  chassis.pid_wait();
  chassis.pid_drive_set(-2, 50);
  chassis.pid_wait_quick_chain();
  chassis.pid_swing_exit_condition_set(90_ms, 2_deg, 90_ms, 7_deg, 90_ms, 90_ms);
  chassis.pid_swing_set(ez::LEFT_SWING, 180, 100, 0);
  chassis.pid_wait();
  claw.set(false);

  pros::delay(300);

  // score wallpin
  telemetry.step("score wall pin LEVEL_1");
  chassis.pid_swing_set(ez::LEFT_SWING, -45, 100, -90);
  lift.set(Lift::LEVEL_1);
  chassis.pid_wait();
  chassis.pid_drive_set(10, 80);
  chassis.pid_wait_quick_chain();
  lift.score();
  pros::delay(500);
  telemetry.step("get ground pin (44, -54)");
  chassis.pid_drive_set(-10, 80);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait_quick_chain();
  claw_autoclose(4000, Lift::LEVEL_2);
  chassis.pid_odom_ptp_set({{44, -54}, fwd, 70}, false, 10, 30);
  chassis.pid_wait();

  telemetry.step("score LEVEL_2 (24, -50)");
  chassis.pid_turn_set({24, -50}, fwd, 80, false);
  chassis.pid_wait();

  chassis.pid_drive_set(14, 60, false);
  chassis.pid_wait();
  lift.score();
  pros::delay(500);
  telemetry.step("get ground pin (24, -24)");
  chassis.pid_drive_set(-10, 60, false);
  chassis.pid_wait();

  claw_autoclose(4000, Lift::LEVEL_3);
  chassis.pid_odom_ptp_set({{24, -24}, fwd, 80}, false, 10, 40);
  chassis.pid_wait();

  telemetry.step("score LEVEL_3 (24, -48)");
  chassis.pid_turn_set({24, -48}, fwd, 80, false);
  chassis.pid_wait();
  chassis.pid_drive_set(14, 60, false);
  chassis.pid_wait();
  lift.score();
}
