#include <atomic>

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

  while (std::abs((lift.liftRotation.get_position() / 100.0) - target) > tolerance) {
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

  // Pick fwd or rev to {60, -48} based on which way the robot is currently facing so this can be repeated
  double theta_rad = util::to_rad(chassis.odom_theta_get());
  double dx = 60.0 - chassis.odom_x_get();
  double dy = -48.0 - chassis.odom_y_get();
  ez::drive_directions approach_dir = (dx * sin(theta_rad) + dy * cos(theta_rad)) >= 0 ? fwd : rev;

  chassis.pid_odom_ptp_set({{61, -48}, approach_dir, 110}, false);
  lift.setHeight(-10);
  claw.set(true);
  chassis.pid_wait();

  lift.set(Lift::MATCHLOADING);
  chassis.pid_turn_set(180, 127);
  chassis.pid_wait();
  chassis.odom_x_set(distReset.left(chassis.odom_x_get()));
  std::cout << chassis.odom_x_get() << ", " << chassis.odom_y_get() << ", " << chassis.odom_theta_get() << std::endl;

  claw_autoclose(7000);
  chassis.pid_odom_ptp_set({{61, -62}, fwd, 40}, false);
  pros::delay(400);
  chassis.odom_x_set(distReset.left(chassis.odom_x_get()));
  chassis.pid_wait();
  pros::delay(500);
  chassis.pid_odom_ptp_set({{57, -42}, rev, 40}, false);  // 60
  chassis.pid_wait();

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
      pros::delay(500);
      lift.score();
      lift.waitUntilCompletion(1000);
    }
  };

  if (goal == 1) {
    // 1st goal - BACK (front defaults here)
    set_target_level(true);
    chassis.pid_turn_set({32, -40}, rev, 127);
    chassis.pid_wait();
    if (level != 0) lift.waitUntilCompletion(4000);
    chassis.pid_drive_set(-30, 50);
    chassis.pid_wait();
    release_pin();
    lift.setHeight(-10);
    pros::delay(250);
  } else if (back) {
    // 2nd goal - BACK
    set_target_level(true);
    chassis.pid_turn_set({49.5, -30}, rev, 127);
    chassis.pid_wait();
    if (level != 0) lift.waitUntilCompletion(4000);
    chassis.pid_drive_set(-22, 50);
    chassis.pid_wait();
    release_pin();
    lift.setHeight(-10);
    pros::delay(250);
  } else {
    // 2nd goal - FRONT
    set_target_level(false);
    chassis.pid_turn_set({50.5, -31}, fwd, 90);
    chassis.pid_wait();
    if (level != 0) lift.waitUntilCompletion(4000);
    chassis.pid_odom_ptp_set({{50.5, -31}, fwd, 40}, true);
    chassis.pid_wait();
    release_pin();
  }
}

void skillz() {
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
  chassis.pid_wait();
  chassis.odom_y_set(distReset.right(chassis.odom_y_get()));
  // chassis.pid_odom_ptp_set({{-0.5, -48.5}, rev, 90}, false);
  // chassis.pid_wait_quick();
  // chassis.pid_turn_set(90, 127);
  // chassis.pid_wait();
  lift.pivotSpeed = 60;
  // lift.set(Lift::FLOORPIN);
  lift.setHeight(290);
  lift.setPivot(268);
  // chassis.pid_odom_ptp_set({{14.9, -48.5}, fwd, 90}, false);
  // chassis.pid_wait_quick();
  telemetry.step("drive to first goal");
  chassis.pid_odom_ptp_set({{0, -51.8}, fwd, 100, 70}, false);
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
  chassis.pid_wait();
  claw_autoclose(7000, Lift::LEVEL_1);
  chassis.pid_odom_ptp_set({{24, -31.5}, fwd, 70}, false, 13, 30);
  chassis.pid_wait();
  pros::delay(750);
  lift.set(Lift::LEVEL_1);
  telemetry.step("score LEVEL_1 (27.2, -48)");
  chassis.pid_turn_set({27.7, -48}, fwd, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(17, 70, false);
  chassis.pid_wait();
  lift.score();
  // claw.set(true);
  lift.waitUntilCompletion(1000);

  chassis.pid_drive_set(-8, 90, false);
  chassis.pid_wait();
  lift.set(Lift::MATCHLOADING);
  claw.set(true);

  telemetry.step("get pin (47.8, -46)");
  chassis.pid_turn_set({48.5, -48.5}, fwd, 127);
  chassis.pid_wait();
  claw_autoclose(7000, Lift::LEVEL_2);
  chassis.pid_odom_ptp_set({{48.5, -48.5}, fwd, 70}, false, 14, 30);
  chassis.pid_wait();
  claw.set(false);
  pros::delay(200);
  lift.set(Lift::LEVEL_2);

  telemetry.step("score LEVEL_2 (31, -49)");
  chassis.pid_turn_set({31, -51}, fwd, 127);
  chassis.pid_wait();
  // chassis.pid_odom_ptp_set({{31, -49}, fwd, 70}, false);
  // chassis.pid_wait();
  chassis.pid_drive_set(24, 60, false);
  chassis.pid_wait();
  lift.waitUntilCompletion(1000);
  lift.score();
  // claw.set(true);
  lift.waitUntilCompletion(1000);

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
  chassis.pid_wait();

  lift.set(Lift::MATCHLOADING);
  chassis.pid_turn_set(180, 127);
  chassis.pid_wait();
  chassis.odom_x_set(distReset.left(chassis.odom_x_get()));
  std::cout << chassis.odom_x_get() << ", " << chassis.odom_y_get() << ", " << chassis.odom_theta_get() << std::endl;

  claw_autoclose(7000);
  chassis.pid_odom_ptp_set({{60.2, -62}, fwd, 40}, false);
  pros::delay(400);
  chassis.odom_x_set(distReset.left(chassis.odom_x_get()));
  chassis.pid_wait();
  pros::delay(500);

  // Lift up ~300 higher initially (same height/pivot as initial score)
  lift.pivotSpeed = 60;

  chassis.pid_odom_ptp_set({{58, -42}, rev, 40}, false);
  chassis.pid_wait();
  lift.setHeight(750);
  lift.setPivot(268);  // was 270 - lower is tilted further up

  chassis.pid_turn_set({50.5, -31}, fwd, 127);
  chassis.pid_wait();
  chassis.pid_odom_ptp_set({{50.5, -31}, fwd, 40}, true);
  chassis.pid_wait();
  lift.setHeight(500);
  pros::delay(250);
  claw.set(true);
  pros::delay(200);
  lift.pivotSpeed = 127;
  matchload_skillz(false, 2, 1);
  matchload_skillz(true, 2, 2);
  matchload_skillz(true, 2, 3);

  chassis.pid_drive_set(13, 110, false);
  chassis.pid_wait();
  chassis.pid_turn_set({67, 0}, rev, 127);
  chassis.pid_wait();
  chassis.pid_odom_ptp_set({{67, 0}, rev, 110}, false);
  chassis.pid_wait();
  chassis.pid_turn_set(90, 127);
  chassis.pid_wait();
  chassis.pid_drive_set(5, 110, false);
  chassis.pid_wait();
  toggleMotor.move(127);
  pros::delay(650);
  toggleMotor.move(0);
  chassis.pid_drive_set(-52, 127, false);
  chassis.pid_wait();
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

  chassis.pid_turn_set({0, -28}, fwd, 127);
  chassis.pid_wait_quick_chain();
  claw_autoclose(7000, Lift::LEVEL_1);
  chassis.pid_odom_ptp_set({{1, -33}, fwd, 60}, false, 10, 40);
  chassis.pid_wait();
  chassis.pid_turn_set({24, -48}, fwd, 127);
  chassis.pid_wait();
  chassis.pid_drive_set(30, 70, false);
  chassis.pid_wait();
  lift.score();
  lift.waitUntilCompletion(500);
  chassis.pid_drive_set(-12, 90, false);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait();

  telemetry.step("get pin (23, -34)");
  chassis.pid_turn_set({24.5, -27}, fwd, 127);  // 18.5
  chassis.pid_wait_quick_chain();
  claw_autoclose(7000, Lift::LEVEL_2);
  chassis.pid_odom_ptp_set({{24.5, -27}, fwd, 60}, false);
  chassis.pid_wait();
  // pros::delay(750);
  lift.set(Lift::LEVEL_2);
  telemetry.step("score LEVEL_1 (27.2, -48)");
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

  telemetry.step("get pin (47.8, -46)");
  chassis.pid_turn_set({48.5, -49.8}, fwd, 127);
  chassis.pid_wait();
  claw_autoclose(7000, Lift::LEVEL_3);
  chassis.pid_odom_ptp_set({{48.5, -49.8}, fwd, 70}, false, 10, 40);
  chassis.pid_wait();
  claw.set(false);
  lift.set(Lift::LEVEL_3);

  telemetry.step("score LEVEL_2 (31, -49)");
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
  chassis.pid_odom_ptp_set({{0, -51.5}, fwd, 100, 70}, false);
  chassis.pid_wait_quick_chain(5);
  chassis.pid_drive_set(13.5, 127, false, true, 90);
  chassis.pid_wait();
  telemetry.step("release at first goal");
  lift.waitUntilCompletion(750);
  pros::delay(200);
  // lift.score();
  claw.set(true);
  lift.pivotSpeed = 127;

  // first wall pin
  chassis.pid_odom_ptp_set({{2, -51}, rev, 100}, false);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait();
  chassis.pid_turn_set(100, 127);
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
  chassis.pid_odom_ptp_set({{10, -63.5}, rev, 80}, false);
  lift.set(Lift::LEVEL_1);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set({24, -49}, fwd, 127);
  chassis.pid_wait_quick_chain(4);
  chassis.pid_drive_set(12, 60, false);
  chassis.pid_wait();
  lift.score();
  pros::delay(700);
  chassis.pid_drive_set(-2, 90, 60, true);
  chassis.pid_wait_quick_chain(3);

  // second pin
  chassis.pid_odom_ptp_set({{-1.4, -51}, rev, 80}, false);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-130, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_ptp_set({{-15, -63}, fwd, 60}, false, 15, 30);
  chassis.pid_wait();
  chassis.pid_drive_set(-2, 50);
  chassis.pid_wait_quick_chain();
  chassis.pid_swing_set(ez::RIGHT_SWING, 180, 100, 0);
  chassis.pid_wait();
  claw.set(false);
  chassis.pid_odom_ptp_set({{-16, -61.5}, rev, 80}, false);
  lift.set(Lift::LEVEL_1);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set({-24, -48}, fwd, 127);
  chassis.pid_wait();
  chassis.pid_drive_set(14, 60, false);
  chassis.pid_wait();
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
  chassis.pid_swing_set(ez::LEFT_SWING, -45, 100, -90);
  lift.set(Lift::LEVEL_1);
  chassis.pid_wait();
  chassis.pid_drive_set(10, 80);
  chassis.pid_wait_quick_chain();
  lift.score();
  pros::delay(500);
  chassis.pid_drive_set(-10, 80);
  lift.set(Lift::MATCHLOADING);
  chassis.pid_wait_quick_chain();
  claw_autoclose(4000, Lift::LEVEL_2);
  chassis.pid_odom_ptp_set({{44, -54}, fwd, 70}, false, 10, 30);
  chassis.pid_wait();

  chassis.pid_turn_set({24, -50}, fwd, 80, false);
  chassis.pid_wait();

  chassis.pid_drive_set(14, 60, false);
  chassis.pid_wait();
  lift.score();
  pros::delay(500);
  chassis.pid_drive_set(-10, 60, false);
  chassis.pid_wait();

  claw_autoclose(4000, Lift::LEVEL_3);
  chassis.pid_odom_ptp_set({{24, -24}, fwd, 80}, false, 10, 40);
  chassis.pid_wait();

  chassis.pid_turn_set({24, -48}, fwd, 80, false);
  chassis.pid_wait();
  chassis.pid_drive_set(14, 60, false);
  chassis.pid_wait();
  lift.score();
}
