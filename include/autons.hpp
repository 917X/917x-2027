#pragma once
#include "EZ-Template/util.hpp"
#include "subsystem/lift.hpp"

void default_constants();

void claw_autoclose(int timeout_ms, bool lift_pivot_after = false);
void claw_autoclose(int timeout_ms, Lift::LiftState lift_state_after, bool close_on_timeout = true);
void claw_autoclose(ez::pose target, int timeout_ms, double tolerance_in = 1.0);

void drive_example();
void turn_example();
void drive_and_turn();
void wait_until_change_speed();
void swing_example();
void motion_chaining();
void combining_movements();
void interfered_example();
void odom_drive_example();
void odom_pure_pursuit_example();
void odom_pure_pursuit_wait_until_example();
void odom_boomerang_example();
void odom_boomerang_injected_pure_pursuit_example();
void measure_offsets();
void test_autoclose();
void claw_speed_test();  // drives at a pin at different speeds, closing at the real close distance and later - see autons.cpp
void matchload_skillz(bool back = true, int goal = 1, int level = 3);
void skillz();
void skills_first_three_pins_driver();  // driver's UP + X: skillz() from the start through scoring the third pin, before the matchloads
void sawpKinda();
void wall_to_ground_auto();
// Set by wall_to_ground_auto() only.  disabled() in main.cpp opens the claw 400 ms after the robot is disabled when
// this is set, then clears it.  opcontrol() clears it too
extern bool open_claw_on_disable;
void wall_auto();
void five_pin_four_stack();
void four_pin_three_stack();
void farside_one_pin();
void farside_wallpin();
void three_pin_on_two_goal();

// void driver_side_three_pin();