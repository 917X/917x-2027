#pragma once
#include "rw/api.h"
#include "subsystem/claw.hpp"
#include "subsystem/dist_reset.hpp"
#include "subsystem/lift.hpp"
#include "subsystem/piston.hpp"
#include "subsystem/telemetry.hpp"

// Your own devices (besides the ones RW uses, which are in rw/devices.h), defined in src/rw-config.cpp
extern pros::MotorGroup liftMotors;
extern pros::Rotation liftRotation;
extern pros::MotorGroup pivotMotors;
extern pros::Motor toggleMotor;
extern Piston clawPiston;       // use claw (below) - the lift's score opens it directly
extern Piston clawPivotPiston;  // ADI port 'H' - pivots the claw angle
extern Piston togglePiston;     // ADI port 'E' - on while R2 is held
extern pros::Distance clawDistance;

// Subsystems
extern Lift lift;
extern Claw claw;
extern DistReset distReset;  // distance resets that log - not called anywhere yet (see subsystem/dist_reset.hpp)

// Your autonomous routines (src/rw-autons.cpp, src/skills.cpp, src/sawp.cpp). Add each one to the selector in
// src/rw-user.cpp
void skillz();
void skillsV2();  // src/skills_v2.cpp
void robotTest();  // src/robot_test.cpp
void old_skills();
void sawp();
void sawp_alliance_onepin();  // src/sawp_alliance_onepin.cpp - not in the selector
void exampleAuton();
void exampleAuton2();
void pathExample();
void profiledExample();

// Called from src/main.cpp (src/rw-user.cpp)
void runPreAutonomous();
void runAutonomous();
void runDriver();
const char* selectedAutonName();  // the auton picked in the selector
