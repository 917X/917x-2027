#include "rw-config.h"

// ============================================================================
// DEVICES
// RW uses the drive and sensor devices by name (rw/devices.h): keep the names, change the ports.
// A negative port reverses the device.
// ============================================================================

pros::Controller controller_1(pros::E_CONTROLLER_MASTER);

// Drive: front, middle, back. RW reads the encoder of the first motor in each group
pros::MotorGroup left_chassis({7, 6, -5}, pros::MotorGearset::blue);
pros::MotorGroup right_chassis({-8, -9, 20}, pros::MotorGearset::blue);

pros::Imu inertial_sensor(1);

pros::Rotation horizontal_tracker(21);
pros::Rotation vertical_tracker(10);  // forward = positive degrees

pros::Distance front_sensor(4);
pros::Distance left_sensor(13);
pros::Distance right_sensor(16);  // not on the robot, free port
pros::Distance back_sensor(14);

// Mechanisms
pros::MotorGroup liftMotors({18, -2});  // 2 is only plugged in sometimes; make it 2 if it fights 18
pros::Rotation liftRotation(-17);       // reversed to match reversed liftMotors (bottom = 0, up = positive)
pros::MotorGroup pivotMotors({11, -15});  // two 5.5W arm motors; port -15 is flipped relative to 11
pros::Motor toggleMotor(3);        // PLACEHOLDER
Piston clawPiston('G');       // true = open
Piston clawPivotPiston('H', false);  // pivots the claw angle.  Reversed: the piston's plumbed the other way round
// Reversed, so on is the solenoid unpowered - where the piston sits when the Brain's on with no program running.
// Starting the program moves it to off. On while R2 is held (runDriver)
Piston togglePiston('E', true);
pros::Distance clawDistance(12);

// Subsystems - after the devices they use
Lift lift(liftMotors, liftRotation, pivotMotors, clawPiston, clawPivotPiston);
Claw claw(clawPiston, clawDistance, lift);

// ============================================================================
// ROBOT
// ============================================================================

double distance_between_wheels = 10.5;                   // track width (in)
double wheel_distance_in = (36.0 / 48.0) * 2.75 * M_PI;  // gear ratio * wheel diameter * pi
double drive_motor_rpm = 600;                            // blue cartridge

// Tracking wheels
bool using_horizontal_tracker = true;
bool using_vertical_tracker = true;
double horizontal_tracker_dist_from_center = 2.0;  // in, + = behind center
double horizontal_tracker_diameter = 2.0;
double vertical_tracker_dist_from_center = -0.1875;  // in, + = right of center. Measured 5 1/8 from left side, 5 4/8 from right
double vertical_tracker_diameter = 2.0;

// Distance sensor face positions from the robot's center (in): X + = right, Y + = forward.
// Sideways offsets are 0 until measured
double front_sensor_offsetX = 0.0;
double front_sensor_offsetY = 4.75;
double left_sensor_offsetX = -5.5;
double left_sensor_offsetY = 0.0;
double right_sensor_offsetX = 0.0;
double right_sensor_offsetY = 0.0;
double back_sensor_offsetX = 0.0;
double back_sensor_offsetY = -4.25;

// The EZ-Template code's distance resets (subsystem/dist_reset.hpp), on RW's sensors and offsets above. Each one
// takes how far its sensor sits from the center along the way it points. right() gives its fallback until
// right_sensor is on the robot
DistReset distReset(&left_sensor, -left_sensor_offsetX,
                    &right_sensor, right_sensor_offsetX,
                    &front_sensor, front_sensor_offsetY,
                    &back_sensor, -back_sensor_offsetY);

// ============================================================================
// PID
// ============================================================================

double distance_kp = 1.1, distance_ki = 0.1, distance_kd = 7;
// turn_ki: kp alone is under a volt in the last few degrees - not enough to turn the drive, so a turn can stop short and
// sit out its settle time or time limit.  The integral builds inside turn_integral_range and clears inside 1 deg or
// past the target.  The range has to reach past where kp alone stalls (volts to start turning / turn_kp)
double turn_kp = 0.3, turn_ki = 0.05, turn_kd = 2.5;
double turn_integral_range = 6;
double heading_correction_kp = 0.6, heading_correction_ki = 0, heading_correction_kd = 4;
// Boomerang steering - lower than heading_correction_*: its heading target moves every frame, and kd turns odom noise
// in where it aims into steering jitter.  0.35 / 2.5 halved the jitter in the simulator with the same accuracy
double boomerang_heading_kp = 0.35, boomerang_heading_ki = 0, boomerang_heading_kd = 2.5;

bool heading_correction = true;  // hold heading while stationary
bool dir_change_start = true;    // true = smoother, false = faster
bool dir_change_end = true;
double min_output = 10;          // min volts while chaining motions

// Max voltage change per 10 ms
double max_slew_accel_fwd = 24;
double max_slew_decel_fwd = 24;
double max_slew_accel_rev = 24;
double max_slew_decel_rev = 24;

double chase_power = 2;  // boomerang: lower = less drift, higher = faster

// ============================================================================
// OPTIONAL
// ============================================================================

double imu_scale = 1.0;       // heading multiplier, find with measureImuScale()
double stall_exit_msec = 0;   // end a stuck motion after this long, 0 = off

// Distance resets
double distance_reset_max_angle = 30;     // deg
double distance_reset_max_jump = 0;       // in, 0 = off
double distance_reset_corner_margin = 0;  // in, 0 = off
double distance_sensor_scale = 1.0;       // reading multiplier

// MCL
int mcl_particles = 200;
double mcl_max_range = 60;               // in
double distance_sensor_delay_msec = 40;

// Motion profiles and path following. kV and kA at 0 = estimated, or measure with measureDriveFeedforward()
double drive_kS = 0.5;                  // V
double drive_kV = 0;                    // V per in/s
double drive_kA = 0;                    // V per in/s^2
double profile_max_speed = 0;           // in/s, 0 = 80% of top speed
double profile_max_accel = 100;         // in/s^2
double profile_turn_speed = 360;        // deg/s
double profile_turn_accel = 1200;       // deg/s^2
double path_lookahead = 12;             // in
double path_max_lateral_accel = 120;    // in/s^2

// Driver
double driver_curve = 0;     // 0 = linear
double driver_deadband = 3;  // percent
