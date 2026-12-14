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
  telemetry.autonEnd();
}

// Controller sticks read -127 to 127; RW's driver functions take -100 to 100
double stick(pros::controller_analog_e_t axis) {
  return controller_1.get_analog(axis) * 100.0 / 127.0;
}

// Lift buttons
//   L1 / L2   lift up / down a level - LEVEL_1 is on the front, every other level goes to the back.
//             From MATCHLOADING: lift up with the arm at FRONT_SCORING_ANGLE, then arm to FRONT_LEVEL_ANGLE
//   L1 + L2   toggle front / back, keeping the level (zero or LEVEL_1 go to back LEVEL_2). The only way to
//             the front LEVEL_2 / LEVEL_3. Press both within chordWindow of each other
//   R2        score - drop, open the claw, then up scoreRise from where it let go (at zero: only opens the claw)
//   DOWN      driver score - drop driverScoreDrop, open the claw, then all the way down (at zero: only opens the claw)
//   RIGHT     LOADING - lift to LOADING_HEIGHT, arm all the way back
//   B         matchload - open the claw, lift to MATCHLOADING_HEIGHT and swing the arm to FRONT_ANGLE at once.
//             Again at the same height: the claw closes by itself on the next pin and lifts the arm out of the loader
//   UP        same as B, MATCHLOADING_UP higher
//   X / A     raw lift up / down (hold)
//   Y         open / close the claw
// Other buttons
//   R1        toggle motor (hold)
void runDriver() {
  stopChassis(pros::MotorBrake::coast);
  heading_correction = false;
  lift.pivotSpeed = 127;  // autons drop it for some moves - one cut off there would leave the arm slow

  // Don't reset lift.isBackMode here - runDriver restarts after every disable / enable, and the lift would
  // drive itself from back LEVEL_2-3 to the front. The level buttons set the side.

  const int chordWindow = 100;  // ms a tap waits for the other button of its pair (L1 + L2)
  bool l1Last = false;
  bool l2Last = false;
  bool toggled = false;  // L1 + L2 already toggled - let go of both before the next toggle or tap
  int pendingTap = 0;    // 1 = L1 waiting to go up a level, -1 = L2 waiting to go down, 0 = none
  int tapTime = 0;       // ms the pending tap has waited

  auto pressed = [](pros::controller_digital_e_t button) { return controller_1.get_digital_new_press(button); };
  auto held = [](pros::controller_digital_e_t button) { return controller_1.get_digital(button); };
  auto matchload = [](double above) {
    bool again = lift.atMatchload(above);
    claw.open();
    lift.matchloadDriver(above);
    if (again) claw.driverAutoclose(5000);
  };

  while (true) {
    // Split arcade: left stick forward/back, right stick turns
    driverArcade(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y), stick(pros::E_CONTROLLER_ANALOG_RIGHT_X));

    if (pressed(pros::E_CONTROLLER_DIGITAL_R2)) lift.score();
    if (pressed(pros::E_CONTROLLER_DIGITAL_DOWN)) lift.driverScore();
    if (pressed(pros::E_CONTROLLER_DIGITAL_RIGHT)) lift.set(Lift::LOADING);
    if (pressed(pros::E_CONTROLLER_DIGITAL_B)) matchload(0);
    if (pressed(pros::E_CONTROLLER_DIGITAL_UP)) matchload(lift.MATCHLOADING_UP);
    if (pressed(pros::E_CONTROLLER_DIGITAL_Y)) claw.toggle();

    // Toggle motor - runs while R1 is held
    toggleMotor.move(held(pros::E_CONTROLLER_DIGITAL_R1) ? 60 : 0);

    // Levels and front / back. A tap waits until it's let go, or chordWindow ms, before moving a level.
    // If the other button comes down in that time it's a toggle instead, so the toggle never moves a level first
    bool l1 = held(pros::E_CONTROLLER_DIGITAL_L1);
    bool l2 = held(pros::E_CONTROLLER_DIGITAL_L2);
    if (l1 && l2) {
      if (!toggled) lift.toggleFrontBack();
      toggled = true;
      pendingTap = 0;
    } else if (!l1 && !l2) {
      toggled = false;
    }
    if (!toggled) {
      if (pendingTap != 0) {
        tapTime += 10;
        bool stillHeld = pendingTap > 0 ? l1 : l2;
        if (!stillHeld || tapTime >= chordWindow) {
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

    // Raw lift - raw() needs calling every frame while held, and 0 lets go
    lift.raw(held(pros::E_CONTROLLER_DIGITAL_X) ? 1 : held(pros::E_CONTROLLER_DIGITAL_A) ? -1 : 0);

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

// The line under RW's position line on the Brain screen: lift height and arm angle in rotation sensor degrees
// (the numbers the heights and angles in lift.hpp are in), and the lift's speed
static void liftInfo(char* text, int size) {
  char rpm[16];
  double rpmNow = liftRpm;
  if (std::isnan(rpmNow))
    snprintf(rpm, sizeof(rpm), "no sensor");
  else
    snprintf(rpm, sizeof(rpm), "%.1f", rpmNow);
  snprintf(text, size, "lift %7.1f   lift rpm %9s   arm %6.1f", lift.height(), rpm, lift.armAngle());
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
  // Calibrate the inertial sensor and wait for it (about 2 seconds). reset() gives 1 only when the sensor is there
  // and finished calibrating
  bool imuCalibrated = inertial_sensor.reset(true) == 1;

  // Holds the lift at ZERO and runs its states from here on. Zeroes the lift and arm where they sit now
  pros::Task([] { lift.liftControl(); }, "lift");
  pros::Task([] { claw.clawControl(); }, "claw");  // autoclose waits
  pros::Task([] { liftRpmTask(); }, "lift rpm");   // for the Brain screen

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
  setSelectorInfo(liftInfo);  // lift height, lift rpm and arm angle on the selector screen
  startAutonSelector();

  telemetry.start();  // after everything it reads: the devices and subsystems above

  rumbleImuResult(imuCalibrated);
}
