#include "main.h"

#include "rw-config.h"

void initialize() {
  togglePiston.set(true);
  runPreAutonomous();
}
void disabled() {
  // pros::delay(400);
  // claw.open();
}  // also cancels an autoclose that's waiting
void competition_initialize() {}
void autonomous() {
  runAutonomous();  // runs sawp() - see src/rw-user.cpp
  // togglePiston.set(true);
  // pros::delay(500);
  // driveTo(10, 700, true, 8);
  // togglePiston.set(false);
  // pros::delay(600);
  // driveTo(-8, 700, false, 8);
}
void opcontrol() { runDriver(); }
