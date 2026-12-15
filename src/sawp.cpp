// SAWP - the solo autonomous win point route, on RW's motions like skills (src/skills.cpp).
// The route isn't written yet: sawp() does nothing, so the robot stays where it is if it's picked in the selector.
//
// Positions are field-centered with the walls at ±70.25 (RW), the same as skills - start the route with setPose()
// at where the robot's set down
#include "rw-config.h"

void sawp() {
  // clawPiston.set(true);
  // clawPivotPiston.set(true);
  // pros::delay(200);
  lift.setPivot(814);
  lift.waitUntilCompletion(2000, true);

  pros::delay(750);
  clawPivotPiston.set(true);
  runAsync([](){
    driveTo(-6,1000,true,7);
  });
  pros::delay(400);
  clawPiston.set(true);
  pros::delay(300);
  clawPiston.set(false);
  lift.setHeight(2000);
  lift.waitUntilCompletion(2000);
  waitForMotion();
  turnToAngle(-90,1000,true,7);

  
}
