// SAWP - the solo autonomous win point route, on RW's motions like skills (src/skills.cpp).
// The route isn't written yet: sawp() does nothing, so the robot stays where it is if it's picked in the selector.
//
// Positions are field-centered with the walls at ±70.25 (RW), the same as skills - start the route with setPose()
// at where the robot's set down
#include <cstdio>

#include "rw-config.h"

void sawp() {
  setPose(24.5,-57.5,0);
  clawPivotPiston.set(true);
  lift.setHeight(400); //400
  pros::delay(300);
  lift.setPivot(-15);
  driveTo(6.5,600,true,4);
  pros::delay(200);
  lift.setHeight(150);
  pros::delay(300);
  clawPiston.set(true);
  pros::delay(400);

  // return;
  lift.setHeight(0);
  lift.setPivot(813);
  clawPivotPiston.set(false);
  pros::delay(300);
  clawPiston.set(false);
  lift.waitUntilCompletion(2000, true);
  pros::delay(300);

  runAsync([](){
    driveTo(-5.5,800,true,7);
  });
  pros::delay(80);
  clawPiston.set(true);
  pros::delay(300);
  clawPiston.set(false);
  lift.setHeight(1500);
  waitForMotion();
  driveTo(4,700,false,6);
  turnToAngle(100,500,false,8);
  // swing(90,-1,1000,true,8);
  // driveTo(-7,750,true,7);
  moveToPoint(-17,-48,-1,1700,true,8);
  // lift.score();
  lift.setHeight(1400);
  clawPiston.set(true);
  pros::delay(400);
  // boomerang(0,-66,1,180,0.55,2000,true,8);
  driveTo(6,700,false,6);
  turnToAngle(180,500,true,8);
  driveTo(18,700,true,8);
  lift.setHeight(0);
  lift.setPivot(813);
  driveTo(-6,700,true,6);
  claw.autocloseThenHeight(4000, 1400);  // closes on the pin (or after 4 s), then the lift goes to 1400
  moveToPoint(20,-28,-1,2000,true,7);
  turnToAngle(0,750,true,8);
  moveToPoint(18,-47,-1,2000,true,8);
  

  



  // moveToPoint(24,-23,1,2000,true,8);


  
}
