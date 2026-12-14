#include "rw-config.h"

// Modify autonomous, driver, or pre-auton code below. src/main.cpp calls these.

// Every auton's name in selector order, so telemetry can log which one ran. RW's selector holds 12
static const char* autonNames[12];
static int autonCount = 0;

static void addRoutine(const char* name, void (*routine)()) {
  addAuton(name, routine);
  if (autonCount < 12) autonNames[autonCount++] = name;
}

const char* selectedAutonName() {
  int i = getSelectedAuton();
  return i >= 0 && i < autonCount ? autonNames[i] : "no auton";
}

void runAutonomous() {
  // Runs the routine picked on the Brain screen (or with the controller arrows while disabled).
  // Add routines to the list in runPreAutonomous() below.
  telemetry.autonStart(selectedAutonName());
  runSelectedAuton();
  telemetry.autonEnd();
}

// Controller sticks read -127 to 127; RW's driver functions take -100 to 100
double stick(pros::controller_analog_e_t axis) {
  return controller_1.get_analog(axis) * 100.0 / 127.0;
}

// Lift & arm buttons (4 scoring modes: Front Down 1-4, Front Up 3-6, Back Down 1-4, Back Up 3-6)
//   L1 / L2   level up / down within the active scoring mode (instant, no chord delay).
//             From ZERO / MATCHLOADING / LOADING: starts at the active mode's minLevel (Front Down LEVEL_1 by default)
//   R1        toggle Front <-> Back (pre-selects when not at a level; switches side at current level when at one)
//   DOWN      driver score - drop active mode's driverScoreDrop, open the claw, then all the way down to ZERO
//   RIGHT     LOADING - lift to LOADING_HEIGHT, arm all the way back
//   B         matchload - open the claw, flip claw angle piston (port H) on, lift to MATCHLOADING_HEIGHT (180), and
//             swing arm to FRONT_ANGLE. Again in the same mode: auto-close on the next pin and lift out
//   UP        same as B, with claw angle piston (port H) off
//   X / A     raw lift up / down (hold)
//   Y         open / close the claw
void runDriver() {
  stopChassis(pros::MotorBrake::coast);
  heading_correction = false;
  lift.pivotSpeed = 127;  // autons drop it for some moves - one cut off there would leave the arm slow

  auto pressed = [](pros::controller_digital_e_t button) { return controller_1.get_digital_new_press(button); };
  auto held = [](pros::controller_digital_e_t button) { return controller_1.get_digital(button); };
  auto matchload = [](bool angled) {
    bool again = lift.atMatchload(0) && clawPivotPiston.get() == angled;
    claw.open();
    clawPivotPiston.set(angled);
    lift.matchloadDriver(0);
    if (again) claw.driverAutoclose(5000);
  };

  while (true) {
    // Split arcade: left stick forward/back, right stick turns
    driverArcade(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y), stick(pros::E_CONTROLLER_ANALOG_RIGHT_X));

    if (pressed(pros::E_CONTROLLER_DIGITAL_L1)) lift.levelUp();
    if (pressed(pros::E_CONTROLLER_DIGITAL_L2)) lift.levelDown();
    if (pressed(pros::E_CONTROLLER_DIGITAL_R1)) lift.toggleFrontBack();
    if (pressed(pros::E_CONTROLLER_DIGITAL_DOWN)) lift.driverScore();
    if (pressed(pros::E_CONTROLLER_DIGITAL_RIGHT)) lift.set(Lift::LOADING);
    if (pressed(pros::E_CONTROLLER_DIGITAL_B)) matchload(true);
    if (pressed(pros::E_CONTROLLER_DIGITAL_UP)) matchload(false);
    if (pressed(pros::E_CONTROLLER_DIGITAL_Y)) claw.toggle();

    // Raw lift - raw() needs calling every frame while held, and 0 lets go
    lift.raw(held(pros::E_CONTROLLER_DIGITAL_X) ? 1 : held(pros::E_CONTROLLER_DIGITAL_A) ? -1 : 0);

    pros::delay(10);
  }
}

void runPreAutonomous() {
  // Set claw angle piston (port 'H') to true at startup (matches Bottom Front / matchload)
  clawPivotPiston.set(true);

  // Calibrate the inertial sensor and wait for it (about 2 seconds)
  inertial_sensor.reset(true);

  // Holds the lift at ZERO and runs its states from here on. Zeroes the lift and arm where they sit now
  pros::Task([] { lift.liftControl(); }, "lift");
  pros::Task([] { claw.clawControl(); }, "claw");  // autoclose waits

  // Zero tracking wheels before odometry starts so readings begin cleanly at 0
  if (using_horizontal_tracker) horizontal_tracker.reset_position();
  if (using_vertical_tracker) vertical_tracker.reset_position();

  // odom tracking (picks the setup from using_horizontal_tracker / using_vertical_tracker)
  startOdometry();

  // Optional: MCL uses the distance sensors to keep odometry from drifting while driving.
  // Needs field-centered coordinates, so start each auton with setPose() at the real field position.
  // startMcl();

  // Autonomous routines for the selector, in the order they appear on the Brain screen
  addRoutine("Skills", skills);
  addRoutine("Tuning Test", exampleAuton);
  addRoutine("Odom Test", exampleAuton2);
  addRoutine("Path Example", pathExample);
  addRoutine("Profiled Example", profiledExample);
  addRoutine("Drive Calibration", calibrateDrive);  // For the simulator (see the docs: Simulator > Calibrating)
  startAutonSelector();

  telemetry.start();  // last - it reads the devices and subsystems above
}
