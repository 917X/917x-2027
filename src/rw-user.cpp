#include <algorithm>
#include <atomic>
#include <cmath>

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
  // sawp();
  // skillz();
  // sawp_alliance_onepin();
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
//   B         matchload - open the claw, flip claw angle piston (port H) on, lift to MATCHLOADING_HEIGHT. The arm goes
//             85% of the way down, waits for the lift to get there, then keeps pushing down slowly
//             (matchloadArmPushPower), past where it starts. Again in the same mode: auto-close on the next pin and
//             lift out
//   UP        same as B, with claw angle piston (port H) off, and the arm goes to FRONT_ANGLE and holds there
//   X / A     raw lift up / down (hold)
//   Y         open / close the claw
// Other buttons
//   LEFT      toggle motor (hold)
//   R2        togglePiston (port E) - on while held, off when let go
void runDriver() {
  stopChassis(pros::MotorBrake::coast);
  heading_correction = false;
  lift.pivotSpeed = 127;  // autons drop it for some moves - one cut off there would leave the arm slow

  auto pressed = [](pros::controller_digital_e_t button) { return controller_1.get_digital_new_press(button); };
  auto held = [](pros::controller_digital_e_t button) { return controller_1.get_digital(button); };
  auto matchload = [](bool angled, bool pushArm) {
    bool again = lift.atMatchload(0) && clawPivotPiston.get() == angled;
    claw.open();
    clawPivotPiston.set(angled);
    lift.matchloadDriver(0, pushArm);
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
    if (pressed(pros::E_CONTROLLER_DIGITAL_B)) matchload(true, true);
    if (pressed(pros::E_CONTROLLER_DIGITAL_UP)) matchload(false, false);
    if (pressed(pros::E_CONTROLLER_DIGITAL_Y)) claw.toggle();

    // Toggle motor - runs while LEFT is held
    toggleMotor.move(held(pros::E_CONTROLLER_DIGITAL_LEFT) ? 60 : 0);

    // Toggle piston (port 'E') - on while R2 is held, off when it's let go
    togglePiston.set(held(pros::E_CONTROLLER_DIGITAL_R2));

    // Raw lift - raw() needs calling every frame while held, and 0 lets go
    lift.raw(held(pros::E_CONTROLLER_DIGITAL_X) ? 1 : held(pros::E_CONTROLLER_DIGITAL_A) ? -1
                                                                                         : 0);

    pros::delay(10);
  }
}

// Lift speed for the Brain screen, in RPM of the lift's rotation sensor: the average of every 20 readings, so the
// number holds still enough to read. NAN while the sensor's unplugged
static std::atomic<double> liftRpm{0};

static void liftRpmTask() {
  double sum = 0;  // the readings since the number last changed, added up
  int count = 0;   // how many readings that is
  while (true) {
    // get_velocity() / 6 is RPM - the header calls it centidegrees per second, but on the robot / 600 read 100
    // times too low. PROS_ERR while the sensor's unplugged
    int velocity = liftRotation.get_velocity();
    if (velocity == PROS_ERR) {
      liftRpm = NAN;
      sum = 0;
      count = 0;
    } else {
      sum += velocity / 6.0;
      if (++count >= 20) {
        liftRpm = sum / count;
        sum = 0;
        count = 0;
      }
    }
    pros::delay(10);
  }
}

// The line under RW's position line on the Brain screen: lift height in rotation sensor degrees and arm angle in
// degrees (the numbers the heights and angles in lift.hpp are in), and the lift's speed
static void liftInfo(char* text, int size) {
  char rpm[16];
  double rpmNow = liftRpm;
  if (std::isnan(rpmNow))
    snprintf(rpm, sizeof(rpm), "no sensor");
  else
    snprintf(rpm, sizeof(rpm), "%.1f", rpmNow);
  snprintf(text, size, "lift %7.1f   lift rpm %9s   arm %6.1f", lift.height(), rpm, lift.armAngle());
}

// Power of each drive motor for the Brain screen, in watts: the average of every 20 readings, like the lift's speed.
// driveWatts[side][motor] - side 0 is left_chassis and 1 right_chassis, and the motors are in the order
// src/rw-config.cpp lists them (front, middle, back). NAN while that motor's unplugged
static const int DRIVE_MOTORS_SHOWN = 4;  // per side - a fifth wouldn't fit on the line
static std::atomic<double> driveWatts[2][DRIVE_MOTORS_SHOWN];

static int driveMotorsShown(const pros::MotorGroup& side) {
  return std::min(static_cast<int>(side.size()), DRIVE_MOTORS_SHOWN);
}

static void driveWattsTask() {
  pros::MotorGroup* sides[2] = {&left_chassis, &right_chassis};
  double sum[2][DRIVE_MOTORS_SHOWN] = {};  // each motor's readings since its number last changed, added up
  int count[2][DRIVE_MOTORS_SHOWN] = {};   // how many readings that is
  while (true) {
    for (int s = 0; s < 2; s++) {
      for (int m = 0; m < driveMotorsShown(*sides[s]); m++) {
        double watts = sides[s]->get_power(m);  // PROS_ERR_F (infinity) while the motor's unplugged
        if (!std::isfinite(watts)) {
          driveWatts[s][m] = NAN;
          sum[s][m] = 0;
          count[s][m] = 0;
        } else {
          sum[s][m] += watts;
          if (++count[s][m] >= 20) {
            driveWatts[s][m] = sum[s][m] / count[s][m];
            sum[s][m] = 0;
            count[s][m] = 0;
          }
        }
      }
    }
    pros::delay(10);
  }
}

// The line under the lift's on the Brain screen: the watts each drive motor is drawing, left side then right, each
// side front to back. "--" is a motor that's unplugged
static void driveWattsInfo(char* text, int size) {
  pros::MotorGroup* sides[2] = {&left_chassis, &right_chassis};
  int length = snprintf(text, size, "drive W");
  for (int s = 0; s < 2; s++) {
    if (length < size) length += snprintf(text + length, size - length, "   %c", s == 0 ? 'L' : 'R');
    for (int m = 0; m < driveMotorsShown(*sides[s]); m++) {
      if (length >= size) return;  // full
      double watts = driveWatts[s][m];
      if (std::isnan(watts))
        length += snprintf(text + length, size - length, "   --");
      else
        length += snprintf(text + length, size - length, "%5.1f", watts);
    }
  }
}

// The line under the drive watts on the Brain screen: each motor's temperature in degrees C, read as the line is
// written (5 times a second; the motors report it in steps of 5). Drive left then right, each side front to back,
// then the lift's motors and the arm's, in the order src/rw-config.cpp lists them. "--" is a motor that's unplugged
static void motorTempInfo(char* text, int size) {
  struct {
    const char* name;
    pros::MotorGroup* motors;
  } groups[] = {{"L", &left_chassis}, {"R", &right_chassis}, {"lift", &liftMotors}, {"arm", &pivotMotors}};
  int length = snprintf(text, size, "temp C");
  for (auto& group : groups) {
    if (length < size) length += snprintf(text + length, size - length, "  %s", group.name);
    for (int m = 0; m < static_cast<int>(group.motors->size()); m++) {
      if (length >= size) return;                      // full
      double temp = group.motors->get_temperature(m);  // PROS_ERR_F (infinity) while the motor's unplugged
      if (!std::isfinite(temp))
        length += snprintf(text + length, size - length, " --");
      else
        length += snprintf(text + length, size - length, " %2.0f", temp);
    }
  }
}

// One short buzz: the IMU calibrated. Three long ones: it didn't (unplugged, or on the wrong port) - the robot
// can't hold a heading, so don't run an auton. The controller takes one message per 50 ms and drops anything sent
// sooner (the selector prints the auton's name at about the same time), so this tries until one gets through
static void rumbleImuResult(bool calibrated) {
  for (int tries = 0; tries < 10; tries++) {
    if (controller_1.rumble(calibrated ? "." : "---") == 1) return;
    pros::delay(50);
  }
}

void runPreAutonomous() {
  // Claw angle piston (port 'H') on at startup, the same as Bottom Front / the B matchload
  clawPivotPiston.set(true);

  // Calibrate the inertial sensor and wait for it (about 2 seconds). reset() gives 1 only when the sensor is there
  // and finished calibrating
  bool imuCalibrated = inertial_sensor.reset(true) == 1;

  // Holds the lift at ZERO and runs its states from here on. Zeroes the lift and arm where they sit now
  pros::Task([] { lift.liftControl(); }, "lift");
  pros::Task([] { claw.clawControl(); }, "claw");       // autoclose waits
  pros::Task([] { liftRpmTask(); }, "lift rpm");        // for the Brain screen
  pros::Task([] { driveWattsTask(); }, "drive watts");  // for the Brain screen

  // Zero tracking wheels before odometry starts so readings begin cleanly at 0
  if (using_horizontal_tracker) horizontal_tracker.reset_position();
  if (using_vertical_tracker) vertical_tracker.reset_position();

  // odom tracking (picks the setup from using_horizontal_tracker / using_vertical_tracker)
  startOdometry();

  // Optional: MCL uses the distance sensors to keep odometry from drifting while driving.
  // Needs field-centered coordinates, so start each auton with setPose() at the real field position.
  // startMcl();

  // Autonomous routines for the selector, in the order they appear on the Brain screen
  addRoutine("Skills V2", skillsV2);
  addRoutine("Skills", skillz);
  addRoutine("SAWP", sawp);
  addRoutine("Tuning Test", exampleAuton);
  addRoutine("Odom Test", exampleAuton2);
  addRoutine("Path Example", pathExample);
  addRoutine("Profiled Example", profiledExample);
  addRoutine("Drive Calibration", calibrateDrive);  // For the simulator (see the docs: Simulator > Calibrating)
  setSelectorInfo(liftInfo);                        // lift height, lift rpm and arm angle on the selector screen
  setSelectorInfo(driveWattsInfo, 2);               // under it, the watts of each drive motor
  setSelectorInfo(motorTempInfo, 3);                // under that, the temperature of every drive, lift and arm motor
  startAutonSelector();
  // The default: every boot starts on Skills V2, whatever was picked last time. Tap another routine to run that one
  selectAuton("Skills V2");

  telemetry.start();  // after everything it reads: the devices and subsystems above

  rumbleImuResult(imuCalibrated);
}
