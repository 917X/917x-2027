#include "main.h"
#include "rw-config.h"

void initialize() { runPreAutonomous(); }
void disabled() { claw.open(); }  // also cancels an autoclose that's waiting
void competition_initialize() {}
void autonomous() { runAutonomous(); }
void opcontrol() { runDriver(); }
