// SAWP - the solo autonomous win point route, on RW's motions like skills (src/skills.cpp).
// The route isn't written yet: sawp() does nothing, so the robot stays where it is if it's picked in the selector.
//
// Positions are field-centered with the walls at ±70.25 (RW), the same as skills - start the route with setPose()
// at where the robot's set down
#include <cstdio>

#include "rw-config.h"

void sawp() {
  // scoring preload
  setPose(24.5, -57.5, 0);
  clawPivotPiston.set(true);
  lift.setHeight(400);  // 400
  lift.setPivot(-10);
  pros::delay(300);
  lift.setPivot(-10);
  driveTo(6.5, 500, true, 4);
  lift.setHeight(50);
  pros::delay(300);
  clawPiston.set(true);
  pros::delay(200);
  lift.setHeight(520);
  // pros::delay(500);
  lift.waitUntilCompletion(500);

  // getting ready to pick wallpin
  lift.setHeight(0);
  lift.setPivot(805);
  clawPivotPiston.set(false);
  pros::delay(300);
  clawPiston.set(false);
  lift.waitUntilCompletion(2000, true);
  pros::delay(300);

  // goofy ahh wallpin pickup
  runAsync([]() {
    driveTo(-5.5, 750, true, 7);
  });
  pros::delay(80);
  clawPiston.set(true);
  pros::delay(400);
  clawPiston.set(false);
  lift.setHeight(1780);  // 1500
  waitForMotion();
  driveTo(4, 700, false, 4);
  turnToAngle(100, 500, false, 7);
  lift.setPivot(809);
  // swing(90,-1,1000,true,8);
  // driveTo(-7,750,true,7);

  // moving to score wallpin
  togglePiston.set(true);
  moveToPoint(-15.4, -45.8, -1, 1800, true, 9);  // 1800
  // lift.score();
  lift.setHeight(1100);
  lift.setPivot(805);
  pros::delay(300);
  clawPiston.set(true);
  // pros::delay(400);
  lift.waitUntilCompletion(400);
  pros::delay(100);
  // boomerang(0,-66,1,180,0.55,2000,true,8);

  // going to toggle
  driveTo(6, 500, false, 7);
  turnToAngle(180, 500, true, 8);
  lift.setHeight(500);
  lift.setPivot(800);
  stall_exit_msec = 100;
  driveTo(20, 300, true, 9);
  stall_exit_msec = 0;
  togglePiston.set(false);
  pros::delay(300);

  // toggling and going to first groundpin
  driveTo(-6, 700, true, 6);
  lift.setHeight(0);
  turnToPoint(22, -23.8, -1, 400);              // 750
  claw.autocloseThenHeight(2000, 1400, false);  // closes on the pin (or after 4 s), then the lift goes to 1400
  // first coordinate in chain
  moveToPoint(12.1, -35, -1, 2000, false, 8);  // 15,-35
  // final coordinate
  moveToPoint(22, -23.8, -1, 2000, true, 6);

  // score groundpin
  turnToPoint(24.7, -36, -1, 500);
  lift.setPivot(805);
  moveToPoint(25, -36, -1, 1000, true, 9);
  lift.setHeight(1000);
  lift.setPivot(804);
  // pros::delay(500);
  lift.waitUntilCompletion(500);
  clawPiston.set(true);
  pros::delay(100);

  // moving to second groundpin
  driveTo(11, 800, false, 7);  // 14
  lift.setHeight(0);
  lift.setPivot(811);
  claw.autocloseThenHeight(2000, 2000, false);
  turnToPoint(44, -38.9, -1, 750);  // 45,-40
  lift.setHeight(2000);
  moveToPoint(44, -38.9, -1, 2000, true, 6);  // 45,-40 - run 29 grabbed at (42.0,-36.5) and stopped 3.9 in past it

  // scoring second groundpin
  turnToPoint(30.5, -42.2, -1, 500);
  lift.setPivot(770);
  moveToPoint(29.5, -42.2, -1, 1000, true, 6);
  lift.coast();  // lift and arm go limp and fall onto the goal
  pros::delay(300);
  // clawPiston.set(true);

  // moveToPoint(24,-23,1,2000,true,8);
}
