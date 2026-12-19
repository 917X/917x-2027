// SAWP variant for when the alliance partner scores just one pin. Not in the selector - call
// sawp_alliance_onepin() yourself (declared in include/rw-config.h).
#include "rw-config.h"

void sawp_alliance_onepin() {
    setPose(24.5,-57.5,0);
  clawPivotPiston.set(true);
  lift.setHeight(400); //400
  lift.setPivot(-10);
  pros::delay(300);
  lift.setPivot(-10);
  driveTo(6.5,500,true,4);
  lift.setHeight(50);
  pros::delay(400);
  clawPiston.set(true);
  pros::delay(200);
  lift.setHeight(500);
  pros::delay(500);

  // return;
  lift.setHeight(0);
  lift.setPivot(806);
  clawPivotPiston.set(false);
  pros::delay(300);
  clawPiston.set(false);
  lift.waitUntilCompletion(2000, true);
  pros::delay(300);

  runAsync([](){
    driveTo(-5.5,750,true,7);
  });
  pros::delay(80);
  clawPiston.set(true);
  pros::delay(300);
  clawPiston.set(false);
  lift.setHeight(1700); //1500
  waitForMotion();
  driveTo(4,700,false,4);
  turnToAngle(100,500,false,7);
  // swing(90,-1,1000,true,8);
  // driveTo(-7,750,true,7);
  moveToPoint(-15.7,-45.2,-1,1800,true,8);  //1800
  // lift.score();
  lift.setHeight(1300);
  lift.setPivot(790);
  pros::delay(300);
  clawPiston.set(true);
  pros::delay(400);
  // boomerang(0,-66,1,180,0.55,2000,true,8);
  driveTo(6,700,false,5);
  turnToAngle(180,500,true,8);
  lift.setHeight(100);
  lift.setPivot(790);
  stall_exit_msec=100;
  togglePiston.set(true);
  driveTo(20,600,true,8);
  stall_exit_msec=0;
  togglePiston.set(false);
  
  driveTo(-6,700,true,6);
  turnToPoint(22,-23.8,-1,750);
  claw.autocloseThenHeight(4000, 1400,false);  // closes on the pin (or after 4 s), then the lift goes to 1400
  moveToPoint(13,-35,-1,2000,false,8) ;  //15,-35
  moveToPoint(22,-23.8,-1,2000,true,6);
  turnToPoint(24.4,-35,-1,750);
  lift.setPivot(790);
  moveToPoint(24.4,-35,-1,1000,true,8);
  lift.setHeight(1000);
  pros::delay(700);
  clawPiston.set(true);
  pros::delay(100);
  driveTo(14,800,false,5);
  lift.setHeight(0);
  lift.setPivot(811);
  claw.autocloseThenHeight(4000,1700,false);
  turnToPoint(51,-46,-1,750);
  moveToPoint(51,-46,-1,2000,true,8);
  turnToPoint(28,-44,-1,750);
  moveToPoint(28,-44,-1,1000,true,8);setPose(24.5,-57.5,0);
  clawPivotPiston.set(true);
  lift.setHeight(400); //400
  lift.setPivot(-10);
  pros::delay(300);
  lift.setPivot(-10);
  driveTo(6.5,500,true,4);
  lift.setHeight(50);
  pros::delay(400);
  clawPiston.set(true);
  pros::delay(200);
  lift.setHeight(500);
  pros::delay(500);

  // return;
  lift.setHeight(0);
  lift.setPivot(806);
  clawPivotPiston.set(false);
  pros::delay(300);
  clawPiston.set(false);
  lift.waitUntilCompletion(2000, true);
  pros::delay(300);

  runAsync([](){
    driveTo(-5.5,750,true,7);
  });
  pros::delay(80);
  clawPiston.set(true);
  pros::delay(300);
  clawPiston.set(false);
  lift.setHeight(1700); //1500
  waitForMotion();
  driveTo(4,700,false,4);
  turnToAngle(100,500,false,7);
  lift.setPivot(800);
  // swing(90,-1,1000,true,8);
  // driveTo(-7,750,true,7);
  moveToPoint(-15.7,-45.2,-1,1800,true,8);  //1800
  // lift.score();
  lift.setHeight(1300);
  lift.setPivot(806);
  pros::delay(300);
  clawPiston.set(true);
  pros::delay(400);
  // boomerang(0,-66,1,180,0.55,2000,true,8);
  driveTo(6,700,false,5);
  turnToAngle(180,500,true,8);
  lift.setHeight(100);
  lift.setPivot(800 );
  stall_exit_msec=100;
  driveTo(20,700,true,8);
  stall_exit_msec=0;
  
  driveTo(-6,700,true,6);
  turnToPoint(22,-23.8,-1,750);
  claw.autocloseThenHeight(4000, 1400,false);  // closes on the pin (or after 4 s), then the lift goes to 1400
  moveToPoint(13,-35,-1,2000,false,8) ;  //15,-35
  moveToPoint(22,-23.8,-1,2000,true,6);
  turnToPoint(24.4,-35.5,-1,750);
  lift.setPivot(798);
  moveToPoint(24.4,-35.5,-1,1000,true,8);
  lift.setHeight(1000);
  pros::delay(700);
  clawPiston.set(true);
  pros::delay(100);
  driveTo(14,800,false,5);
  lift.setHeight(0);
  lift.setPivot(811);
  claw.autocloseThenHeight(4000,1700,false);
  turnToPoint(51,-46,-1,750);
  moveToPoint(51,-46,-1,2000,true,8);
  turnToPoint(28,-44,-1,750);
  moveToPoint(28,-44,-1,1000,true,8);
}