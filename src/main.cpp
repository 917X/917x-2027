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
  lift.pivotRawPower = 0;  // Clear manual pivot override if triggered via DOWN + B in opcontrol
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
  // RUN_AUTON(sawpKinda);
  // sawpKinda();
  // RUN_AUTON(skillz);
  // wall_auto();
  RUN_AUTON(wall_to_ground_auto);
  // RUN_AUTON(five_pin_four_stack);
  // RUN_AUTON(four_pin_three_stack);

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
  while (true) {
    // Only run this when not connected to a competition switch
    if (!pros::competition::is_connected()) {
      ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
                           "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                           "\na: " + util::to_string_with_precision(chassis.odom_theta_get()) +
                           "\nlift: " + util::to_string_with_precision(liftRotation.get_position() / 100.0) +
                           "\narm: " + util::to_string_with_precision(pivotRotation.get_position() / 100.0),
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
 * - run your autonomous routine in opcontrol by pressing DOWN and B
 *   - to prevent this from accidentally happening at a competition, this
 *     is only enabled when you're not connected to competition control.
 * - gives you a GUI to change your PID values live by pressing X
 */
void ez_template_extras() {
  // Only run this when not connected to a competition switch
  if (!pros::competition::is_connected()) {
    // Disabled so pressing X for raw lift up doesn't turn on the PID tuner
    // if (controller.get_digital_new_press(DIGITAL_X))
    //   chassis.pid_tuner_toggle();

    // Trigger the selected autonomous routine
    if (controller.get_digital(DIGITAL_B) && controller.get_digital(DIGITAL_DOWN)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }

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
 *   Y + A         toggle driver control on / off.  Off: nothing works except DOWN, which runs the skills auton.
 *                 On every time opcontrol starts.  Rumbles ".." when it turns on, "-" when it turns off.
 *                 While skills runs, controller line 1 shows "SKILLS 23.4s", then "DONE 41.2s" until Y + A again.
 *                 Press both within chordWindow (100ms) of each other.
 *   R1            toggle motor (hold)
 *   LEFT          driver score - drop driverScoreDrop, open claw, then all the way down to zero (at zero: only opens the claw)
 *   R2            score - drop, open claw, then up scoreRise from where it let go (at zero: only opens the claw)
 *   L1 / L2       lift up / down a level - LEVEL_1 is on the front, every other level goes to the back.
 *                 From MATCHLOADING: lift up with the arm at FRONT_SCORING_ANGLE, then arm to FRONT_LEVEL_ANGLE
 *   L1 + L2       toggle Front / Back - keeps the same level (zero or LEVEL_1 go to back LEVEL_2).
 *                 The only way to the front LEVEL_2 / LEVEL_3.
 *                 Press both within chordWindow (100ms) of each other.
 *   UP            lift to LOADING_HEIGHT, arm to LOADING_ANGLE
 *   A             lift to MATCHLOADING_HEIGHT and arm to FRONT_ANGLE at full power, both at once
 *   X / B         raw lift up / down (hold)
 *   RIGHT / DOWN  raw pivot arm control (hold to move, release to hold angle)
 *   Y             open / close claw
 *   B + DOWN      run the auton (only off a comp switch - see ez_template_extras)
 */
void opcontrol() {
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_COAST);
  open_claw_on_disable = false;  // only the disable right after wall_to_ground_auto() opens the claw
  telemetry.timerClear();  // a disable mid-skills kills this task before timerStop(), so the timer would keep counting
  lift.pivotSpeed = 127;   // autons drop it to 60 for some moves - an auton cut off there would leave driver's arm slow

  // Don't reset lift.isBackMode here - opcontrol restarts after every disable / enable, and the
  // lift would drive itself from back LEVEL_2-3 to the front.  The level buttons set the side.

  const int chordWindow = 100;  // ms a tap waits for the other button of its pair (L1 + L2, Y + A)

  // L1 / L2 tap tracking - see "Lift Levels" below
  bool l1Last = false;
  bool l2Last = false;
  bool toggled = false;  // L1 + L2 already toggled - let go of both before the next toggle or tap
  int pendingTap = 0;    // 1 = L1 waiting to go up a level, -1 = L2 waiting to go down, 0 = none
  int tapTime = 0;       // ms the pending tap has waited

  // Y + A tap tracking - see "Driver Control Toggle" below.  Starts on, so a disable / enable on
  // the field always gives the driver the robot.
  bool driverEnabled = true;
  bool yLast = false;
  bool aLast = false;
  bool faceToggled = false;  // Y + A already toggled - let go of both before the next toggle or tap
  int pendingFace = 0;       // 1 = Y waiting to toggle the claw, 2 = A waiting to matchload, 0 = none
  int faceTime = 0;          // ms the pending Y / A tap has waited
  bool downLast = false;     // DOWN's edge is tracked here, every frame, so holding DOWN (pivot) while
                             // turning driver control off doesn't start the auton

  while (true) {
    // Driver Control Toggle (Y + A)
    // Same as L1 + L2: a Y or A tap waits until it's let go, or chordWindow ms, before it goes through.
    // If the other button comes down in that time it's a toggle instead, so the toggle never moves the claw first.
    bool y = controller.get_digital(DIGITAL_Y);
    bool a = controller.get_digital(DIGITAL_A);
    int faceTap = 0;  // the tap that goes through this frame: 1 = Y, 2 = A, 0 = none
    if (y && a) {
      if (!faceToggled) {
        driverEnabled = !driverEnabled;
        if (!driverEnabled) {
          // Nothing below runs while driver control is off, so stop whatever the driver was holding
          chassis.drive_set(0, 0);
          toggleMotor.move(0);
          lift.pivotRawPower = 0;
          if (lift.state == Lift::RAW_UP || lift.state == Lift::RAW_DOWN) lift.set(Lift::RAW_HOLD);
          pendingTap = 0;
        } else {
          telemetry.timerClear();  // back to the run number and battery
        }
        controller.rumble(driverEnabled ? ".." : "-");
        telemetry.event("driver control %s", driverEnabled ? "ON" : "OFF - DOWN runs skills");
      }
      faceToggled = true;
      pendingFace = 0;
    } else if (!y && !a) {
      faceToggled = false;
    }
    if (!faceToggled) {
      if (pendingFace != 0) {
        faceTime += ez::util::DELAY_TIME;
        bool held = pendingFace == 1 ? y : a;
        if (!held || faceTime >= chordWindow) {
          faceTap = pendingFace;
          pendingFace = 0;
        }
      }
      if (y && !yLast) {
        pendingFace = 1;
        faceTime = 0;
      } else if (a && !aLast) {
        pendingFace = 2;
        faceTime = 0;
      }
    }
    yLast = y;
    aLast = a;

    bool down = controller.get_digital(DIGITAL_DOWN);
    bool downPressed = down && !downLast;
    downLast = down;

    // Driver control off: DOWN runs the skills auton (autonomous() calls skillz).  Works on a comp switch too.
    if (!driverEnabled) {
      if (downPressed) {
        pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
        telemetry.timerStart();  // controller line 1 counts up, then holds the final time
        autonomous();
        telemetry.timerStop();
        chassis.drive_brake_set(preference);
      }
      pros::delay(ez::util::DELAY_TIME);
      continue;
    }

    ez_template_extras();

    chassis.opcontrol_arcade_standard(ez::SPLIT);

    if (controller.get_digital_new_press(DIGITAL_LEFT))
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

    if (controller.get_digital_new_press(DIGITAL_UP))
      lift.set(Lift::LOADING);

    // Matchload (A) - goes through from the Y + A tap tracking above
    if (faceTap == 2) {
      claw.set(true);
      if (lift.state == Lift::MATCHLOADING) {
        claw_autoclose(5000, true);
      }
      lift.matchloadDriver();  // arm swings at full power while the lift goes down - auton's MATCHLOADING waits for the lift
    }

    // Raw Lift (X up / B down)
    // Only set() on the change - set() drops the manual arm hold, so calling it every frame
    // would make the arm spring back after RIGHT / DOWN while X or B is held
    if (controller.get_digital(DIGITAL_X)) {
      if (lift.state != Lift::RAW_UP) lift.set(Lift::RAW_UP);
    } else if (controller.get_digital(DIGITAL_B) && !down) {
      if (lift.state != Lift::RAW_DOWN) lift.set(Lift::RAW_DOWN);
    } else if (lift.state == Lift::RAW_UP || lift.state == Lift::RAW_DOWN) {
      lift.set(Lift::RAW_HOLD);
    }

    // Manual Pivot (Hold to move, release to lock angle)
    if (controller.get_digital(DIGITAL_RIGHT)) {
      lift.pivotRawPower = -90;
    } else if (down && !controller.get_digital(DIGITAL_B)) {
      lift.pivotRawPower = 90;
    } else {
      lift.pivotRawPower = 0;
    }

    // Claw Toggle (Y) - goes through from the Y + A tap tracking above
    if (faceTap == 1) {
      claw.set(!claw.get());
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
