// Robot Test (robot-realism branch): the robot alone on an empty field (run with --walls), going through every way it
// moves, for judging how real the simulator's robot looks and drives.  Start it in the middle: --start 0,0,0
#include "main.h"
#include "rw-config.h"

namespace {

void drive(double left, double right, int ms) {
  driveChassis(left, right);
  pros::delay(ms);
}

void stop(int ms) {
  stopChassis(pros::MotorBrake::hold);
  pros::delay(ms);
}

}  // namespace

void robotTest() {
  setPose(0, 0, 0);
  lift.homeArm();
  pros::delay(800);

  // Straight: full speed forward and back, then slow
  drive(12, 12, 900);
  stop(400);
  drive(-12, -12, 900);
  stop(400);
  drive(4, 4, 1200);
  stop(400);

  // Turning in place both ways, then a sweeping arc each way
  drive(10, -10, 700);
  stop(300);
  drive(-10, 10, 700);
  stop(300);
  drive(12, 5, 1200);
  stop(300);
  drive(5, 12, 1200);
  stop(400);

  // Mechanisms: lift to the top and down, the arm over to the back and home, the claw, the claw's tilt
  lift.setHeight(3600);
  pros::delay(1800);
  lift.setPivot(320);
  pros::delay(900);
  lift.setPivot(lift.FRONT_ANGLE);
  pros::delay(900);
  lift.setHeight(0);
  pros::delay(1800);
  claw.close();
  pros::delay(400);
  claw.open();
  pros::delay(400);
  clawPivotPiston.set(true);
  pros::delay(500);
  clawPivotPiston.set(false);
  pros::delay(500);

  // Driving with the lift up (top-heavy): forward, a hard stop, a turn
  lift.setHeight(2400);
  pros::delay(1200);
  drive(12, 12, 700);
  stop(600);
  drive(10, -10, 600);
  stop(600);
  lift.setHeight(0);
  pros::delay(1500);
}
