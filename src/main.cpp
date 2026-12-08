#include "main.h"

#include "autons.hpp"
#include "config.hpp"
#include "subsystem/lift.hpp"
#include "subsystem/telemetry.hpp"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

void ez_screen_task();
pros::Task* ezScreenTask = nullptr;
pros::Task* liftTask = nullptr;
pros::Task* intakeTask = nullptr;

// ===========================================================================
// Last season (Push Back) helpers - reference only, nothing calls these.
// They drive the PB_ devices in config.cpp, several of which sit on ports the
// 2026-27 robot uses.  Check the ports before wiring any of it back up.
// ===========================================================================

// runtime variables
double forwards;
double turning;
float up;
float down;
bool clamped = false;
bool lifted = false;
int autoSelector = 0;
int separation_state = 0;

void arcadeCurve(pros::controller_analog_e_t power, pros::controller_analog_e_t turn, pros::Controller mast, float f) {
  up = mast.get_analog(power);
  down = mast.get_analog(turn);
  forwards = (exp(-f / 10) + exp((fabs(up) - 127) / 10) * (1 - exp(-f / 10))) * up;
  turning = -1 * down;

  leftMotors.move(forwards * 0.95 - turning);
  rightMotors.move(forwards * 0.95 + turning);
}

void printTelemetry() {
  while (true) {
    // DISABLED: Color sorting telemetry
    // switch (intake.ball) {
    //   case Intake::Ball::BLUE: controller.print(1, 1, "%s", "SEPARATING BLUE"); break;
    //   case Intake::Ball::RED: controller.print(1, 1, "%s", "SEPARATING RED"); break;
    //   case Intake::Ball::NONE: controller.print(1, 1, "%s", "SEPARATING NONE"); break;
    //   default: break;
    // }
    pros::delay(100);
  }
}

// DISABLED: Color sorting button control
// void switchSeparation() {
//     if (controller.get_digital(DIGITAL_UP)) {
//         separation_state++;
//         if (separation_state > 2) { separation_state = 0; }
//         switch (separation_state) {
//             case 0: intake.setSeparation(Intake::Ball::RED); break;
//             case 1: intake.setSeparation(Intake::Ball::BLUE); break;
//             case 2: intake.setSeparation(Intake::Ball::NONE); break;
//         }
//         pros::delay(500);
//     }
// }

static bool piston_state = false;
void intake_piston_toggle() {
  while (true) {
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
      piston_state = !piston_state;
      intakePiston.set_value(piston_state);
      pros::delay(300);
    }
  }
}

static bool flapper_state = false;
void flapper_piston_toggle() {
  while (true) {
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
      flapper_state = !flapper_state;
      flapperPiston.set_value(flapper_state);
      pros::delay(300);
    }
  }
}

// ===========================================================================
// End of last season's helpers
// ===========================================================================

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
  // Print our branding over your terminal :D
  ez::ez_template_print();

  pros::delay(500);  // Stop the user from doing anything while legacy ports configure

  // Look at your horizontal tracking wheel and decide if it's in front of the midline of your robot or behind it
  //  - change `back` to `front` if the tracking wheel is in front of the midline
  //  - ignore this if you aren't using a horizontal tracker
  chassis.odom_tracker_back_set(&horiz_tracker);
  // Look at your vertical tracking wheel and decide if it's to the left or right of the center of the robot
  //  - change `left` to `right` if the tracking wheel is to the right of the centerline
  //  - ignore this if you aren't using a vertical tracker
  // chassis.odom_tracker_left_set(&vert_tracker);

  // Configure your chassis controls
  // Curve buttons are OFF: EZ's defaults for them are LEFT/RIGHT and Y/A, and A sends
  // the lift to MATCHLOADING.  With this enabled, every press of A would also nudge the turn
  // curve.  Tune the curve here instead and reflash.
  chassis.opcontrol_curve_buttons_toggle(false);
  chassis.opcontrol_drive_activebrake_set(0.0);   // Sets the active brake kP. We recommend ~2.  0 will disable.
  chassis.opcontrol_curve_default_set(0.0, 0.0);  // Throttle curve, turn curve.  0.0 is linear. (Comment this line out if you have an SD card!)

  // Set the drive to your own constants from autons.cpp!
  default_constants();

  // If you ever free up four buttons and want live curve tuning back, re-enable
  // opcontrol_curve_buttons_toggle above and remap them onto the free buttons here:
  // chassis.opcontrol_curve_buttons_left_set(pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT);  // If using tank, only the left side is used.
  // chassis.opcontrol_curve_buttons_right_set(pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_A);

  // Autonomous Selector using LLEMU
  // ez::as::auton_selector.autons_add({
  //     {"Drive\n\nDrive forward and come back", drive_example},
  //     {"Turn\n\nTurn 3 times.", turn_example},
  //     {"Drive and Turn\n\nDrive forward, turn, come back", drive_and_turn},
  //     {"Drive and Turn\n\nSlow down during drive", wait_until_change_speed},
  //     {"Swing Turn\n\nSwing in an 'S' curve", swing_example},
  //     {"Motion Chaining\n\nDrive forward, turn, and come back, but blend everything together :D", motion_chaining},
  //     {"Combine all 3 movements", combining_movements},
  //     {"Interference\n\nAfter driving forward, robot performs differently if interfered or not", interfered_example},
  //     {"Simple Odom\n\nThis is the same as the drive example, but it uses odom instead!", odom_drive_example},
  //     {"Pure Pursuit\n\nGo to (0, 30) and pass through (6, 10) on the way.  Come back to (0, 0)", odom_pure_pursuit_example},
  //     {"Pure Pursuit Wait Until\n\nGo to (24, 24) but start running an intake once the robot passes (12, 24)", odom_pure_pursuit_wait_until_example},
  //     {"Boomerang\n\nGo to (0, 24, 45) then come back to (0, 0, 0)", odom_boomerang_example},
  //     {"Boomerang Pure Pursuit\n\nGo to (0, 24, 45) on the way to (24, 24) then come back to (0, 0, 0)", odom_boomerang_injected_pure_pursuit_example},
  //     {"Measure Offsets\n\nThis will turn the robot a bunch of times and calculate your offsets for your tracking wheels.", measure_offsets},
  // });

  // Initialize chassis and auton selector
  chassis.initialize();
  ez::as::initialize();

  liftMotors.tare_position_all();
  liftRotation.reset_position();
  pivotRotation.reset_position();
  lift.state = Lift::ZERO;
  // Started here rather than at static init - chassis, lift and intake live in
  // config.cpp now, and a file scope task could run before their constructors do.
  ezScreenTask = new pros::Task(ez_screen_task);
  liftTask = new pros::Task([] { lift.liftControl(); });
  intakeTask = new pros::Task([] { intake.intakeControl(); });
  // Logs every run to the SD card (/usd/run_NNNN.csv) and prints events to the terminal - see telemetry.hpp
  telemetry.start();

  controller.rumble(chassis.drive_imu_calibrated() ? "." : "---");
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
  // Only after wall_to_ground_auto(), which sets the flag: open the claw 400 ms after the robot is disabled.  Cleared
  // first so it fires once.  If driver starts inside the 400 ms this task is stopped and the claw stays shut
  if (open_claw_on_disable) {
    open_claw_on_disable = false;
    pros::delay(400);
    claw.set(true);  // true is open
    telemetry.log("CLAW", "opened 400 ms after disable (wall_to_ground_auto)");
  }
  claw.set(true);
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {
  // . . .
}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
// Runs an auton and writes its name in the log, so tools/runviewer.py can tell your autons apart
#define RUN_AUTON(fn) (telemetry.autonName(#fn), fn())

void autonomous() {
  lift.pivotManual = false;
  if (lift.state == Lift::RAW_UP || lift.state == Lift::RAW_DOWN)
    lift.set(Lift::ZERO);
  chassis.pid_targets_reset();                        // Resets PID targets to 0
  chassis.drive_imu_reset();                          // Reset gyro position to 0
  chassis.drive_sensor_reset();                       // Reset drive sensors to 0
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);            // Set the current position, you can start at a specific position with this
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);  // Set motors to hold.  This helps autonomous consistency
  telemetry.autonStart();                             // marks the auton in the log - autonEnd() below

  // ez::as::auton_selector.selected_auton_call();  // Calls selected auton from autonomous selector
  // RUN_AUTON(driver_side_three_pin);
  // RUN_AUTON(drive_example);
  // RUN_AUTON(skillz);
  // RUN_AUTON(turn_example);
  // RUN_AUTON(test_autoclose);
  // RUN_AUTON(claw_speed_test);  // claw close distance vs speed - setup in autons.cpp, then tools/claw_fit.py
  // RUN_AUTON(sawpKinda);
  // sawpKinda();
  RUN_AUTON(skillz); 
  // wall_auto();
  // RUN_AUTON(wall_to_ground_auto);
  // RUN_AUTON(five_pin_four_stack);
  // RUN_AUTON(four_pin_three_stack);
  // RUN_AUTON(farside_one_pin);
  // RUN_AUTON(farside_wallpin);
  // RUN_AUTON(three_pin_on_two_goal);

  telemetry.autonEnd();  // the field cuts the auton off before this in a match - the log notices that too
}

/**
 * Simplifies printing tracker values to the brain screen
 */
void screen_print_tracker(ez::tracking_wheel* tracker, std::string name, int line) {
  std::string tracker_value = "", tracker_width = "";
  // Check if the tracker exists
  if (tracker != nullptr) {
    tracker_value = name + " tracker: " + util::to_string_with_precision(tracker->get());             // Make text for the tracker value
    tracker_width = "  width: " + util::to_string_with_precision(tracker->distance_to_center_get());  // Make text for the distance to center
  }
  ez::screen_print(tracker_value + tracker_width, line);  // Print final tracker text
}

/**
 * Ez screen task
 * Adding new pages here will let you view them during user control or autonomous
 * and will help you debug problems you're having
 */
void ez_screen_task() {
  std::string liftRpm = "0";
  double liftRpmSum = 0;  // the readings since the last time the screen's number changed, added up
  int liftRpmCount = 0;   // how many readings that is
  while (true) {
    // Only run this when not connected to a competition switch
    if (!pros::competition::is_connected()) {
      // Lift RPM from the rotation sensor, averaged over every 20 readings so the number holds still enough to read.
      // get_velocity() / 6 is RPM - the header calls it centidegrees per second, but on the robot / 600 read 100
      // times too low.  PROS_ERR while the sensor's unplugged
      int liftVelocity = lift.liftRotation.get_velocity();
      if (liftVelocity == PROS_ERR) {
        liftRpm = "no sensor";
        liftRpmSum = 0;
        liftRpmCount = 0;
      } else {
        liftRpmSum += liftVelocity / 6.0;
        if (++liftRpmCount >= 20) {
          liftRpm = util::to_string_with_precision(liftRpmSum / liftRpmCount);
          liftRpmSum = 0;
          liftRpmCount = 0;
        }
      }
      ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
                           "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                           "\na: " + util::to_string_with_precision(chassis.odom_theta_get()) +
                           "\nlift: " + util::to_string_with_precision(lift.height()) +
                           "\nlift rpm: " + liftRpm +
                           "\narm: " + util::to_string_with_precision(lift.armAngle()),
                       1);
    }

    // Remove all blank pages when connected to a comp switch
    else {
      if (ez::as::page_blank_amount() > 0)
        ez::as::page_blank_remove_all();
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}

/**
 * Gives you some extras to run in your opcontrol:
 * - gives you a GUI to change your PID values live by pressing X
 *   - only when you're not connected to competition control.
 */
void ez_template_extras() {
  // Only run this when not connected to a competition switch
  if (!pros::competition::is_connected()) {
    // Disabled so pressing X for raw lift up doesn't turn on the PID tuner
    // if (controller.get_digital_new_press(DIGITAL_X))
    //   chassis.pid_tuner_toggle();

    // Allow PID Tuner to iterate
    chassis.pid_tuner_iterate();
  }

  // Disable PID Tuner when connected to a comp switch
  else {
    if (chassis.pid_tuner_enabled())
      chassis.pid_tuner_disable();
  }
}

/**
 * Driver layout:
 *   R1            toggle motor (hold)
 *   DOWN          driver score - drop driverScoreDrop, open claw, then all the way down to zero (at zero: only opens the claw)
 *   R2            score - drop, open claw, then up scoreRise from where it let go (at zero: only opens the claw)
 *   L1 / L2       lift up / down a level - LEVEL_1 is on the front, every other level goes to the back.
 *                 From MATCHLOADING: lift up with the arm at FRONT_SCORING_ANGLE, then arm to FRONT_LEVEL_ANGLE
 *   L1 + L2       toggle Front / Back - keeps the same level (zero or LEVEL_1 go to back LEVEL_2).
 *                 The only way to the front LEVEL_2 / LEVEL_3.
 *                 Press both within chordWindow (100ms) of each other.
 *   RIGHT         lift to LOADING_HEIGHT, arm to LOADING_ANGLE (all the way back)
 *   B             lift to MATCHLOADING_HEIGHT and arm to FRONT_ANGLE at full power, both at once
 *   X / A         raw lift up / down (hold)
 *   Y             open / close claw
 *   UP            same as B, but the lift goes MATCHLOADING_UP above MATCHLOADING_HEIGHT.  Waits chordWindow for
 *                 X first, so UP + X never moves the lift
 *   UP + X        start of skills, from the skills starting spot: places the preload, then picks up and scores the
 *                 ground pin (LEVEL_1) and the next pin (LEVEL_2) on goal 1.  Stops at the goal with the claw open.
 *                 The sticks do nothing until it's done
 */
void opcontrol() {
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_COAST);
  open_claw_on_disable = false;  // only the disable right after wall_to_ground_auto() opens the claw
  lift.pivotSpeed = 127;         // autons drop it to 60 for some moves - an auton cut off there would leave driver's arm slow

  // Don't reset lift.isBackMode here - opcontrol restarts after every disable / enable, and the
  // lift would drive itself from back LEVEL_2-3 to the front.  The level buttons set the side.

  const int chordWindow = 100;  // ms a tap waits for the other button of its pair (L1 + L2)

  // L1 / L2 tap tracking - see "Lift Levels" below
  bool l1Last = false;
  bool l2Last = false;
  bool toggled = false;  // L1 + L2 already toggled - let go of both before the next toggle or tap
  int pendingTap = 0;    // 1 = L1 waiting to go up a level, -1 = L2 waiting to go down, 0 = none
  int tapTime = 0;       // ms the pending tap has waited

  bool skillsMacroRan = false;  // UP + X ran - driver waits for both to be let go, so a held X doesn't raise the lift
  bool upLast = false;
  bool upPending = false;  // UP tapped, waiting chordWindow for X before it moves the lift
  int upTapTime = 0;       // ms the UP tap has waited

  // B (above 0) and UP (above MATCHLOADING_UP): open the claw and swing the arm to FRONT_ANGLE at full power while the
  // lift goes to MATCHLOADING_HEIGHT + above - auton's MATCHLOADING waits for the lift.  Pressed again at the same
  // height, the claw closes by itself once it sees a pin and lifts the arm out of the loader
  auto matchload = [](double above) {
    claw.set(true);
    if (lift.state == Lift::MATCHLOADING && lift.matchloadAbove == above) claw_autoclose(5000, true);
    lift.matchloadDriver(above);
  };

  while (true) {
    // Skills first three pins (UP + X).  Put the robot on the skills starting spot first.  Driver gets the robot
    // back once it's done.  Checked before everything else so X doesn't also move the lift while held
    bool up = controller.get_digital(DIGITAL_UP);
    bool x = controller.get_digital(DIGITAL_X);
    if (up && x && !skillsMacroRan) {
      skills_first_three_pins_driver();
      skillsMacroRan = true;
      upPending = false;
    }
    if (skillsMacroRan) {
      if (up || x) {
        pros::delay(ez::util::DELAY_TIME);
        continue;
      }
      skillsMacroRan = false;
    }

    // UP alone - B's matchload, MATCHLOADING_UP higher.  Like the L1 / L2 taps, it waits until it's let go, or
    // chordWindow ms.  X down in that time runs the skills macro above instead
    if (up && !upLast) {
      upPending = true;
      upTapTime = 0;
    } else if (upPending) {
      upTapTime += ez::util::DELAY_TIME;
      if (!up || upTapTime >= chordWindow) {
        matchload(lift.MATCHLOADING_UP);
        upPending = false;
      }
    }
    upLast = up;

    ez_template_extras();

    chassis.opcontrol_arcade_standard(ez::SPLIT);

    if (controller.get_digital_new_press(DIGITAL_DOWN))
      lift.driverScore();  // down driverScoreDrop, open the claw, then all the way down
    if (controller.get_digital_new_press(DIGITAL_R2))
      lift.score();

    // Toggle motor
    if (controller.get_digital(DIGITAL_R1)) {
      // intake.set(Intake::OUTTAKE);
      toggleMotor.move(60);
    } else {
      // intake.set(Intake::STOP);
      toggleMotor.move(0);
    }

    // Lift Levels & Front/Back Toggle (L1 + L2)
    // A tap waits until it's let go, or chordWindow ms, before moving a level.  If the other
    // button comes down in that time it's a toggle instead, so the toggle never moves a level first.
    bool l1 = controller.get_digital(DIGITAL_L1);
    bool l2 = controller.get_digital(DIGITAL_L2);
    if (l1 && l2) {
      if (!toggled) lift.toggleFrontBack();
      toggled = true;
      pendingTap = 0;
    } else if (!l1 && !l2) {
      toggled = false;
    }
    if (!toggled) {
      if (pendingTap != 0) {
        tapTime += ez::util::DELAY_TIME;
        bool held = pendingTap > 0 ? l1 : l2;
        if (!held || tapTime >= chordWindow) {
          if (pendingTap > 0) {
            lift.levelUp();
          } else {
            lift.levelDown();
          }
          pendingTap = 0;
        }
      }
      if (l1 && !l1Last) {
        pendingTap = 1;
        tapTime = 0;
      } else if (l2 && !l2Last) {
        pendingTap = -1;
        tapTime = 0;
      }
    }
    l1Last = l1;
    l2Last = l2;

    if (controller.get_digital_new_press(DIGITAL_RIGHT))
      lift.set(Lift::LOADING);

    // Matchload (B)
    if (controller.get_digital_new_press(DIGITAL_B)) matchload(0);

    // Raw Lift (X up / A down).  Only set() on the change, so the lift isn't re-targeted every frame while held
    if (controller.get_digital(DIGITAL_X)) {
      if (lift.state != Lift::RAW_UP) lift.set(Lift::RAW_UP);
    } else if (controller.get_digital(DIGITAL_A)) {
      if (lift.state != Lift::RAW_DOWN) lift.set(Lift::RAW_DOWN);
    } else if (lift.state == Lift::RAW_UP || lift.state == Lift::RAW_DOWN) {
      lift.set(Lift::RAW_HOLD);
    }

    // Claw Toggle (Y)
    if (controller.get_digital_new_press(DIGITAL_Y)) {
      claw.set(!claw.get());
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
