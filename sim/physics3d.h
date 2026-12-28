// The 3D world (Jolt Physics): the Override field and its game objects, and the robot as connected rigid bodies -
// chassis, lift carriage on a slider, arm on a hinge, claw on the arm's end turned by its tilt cylinders, gripping real pins.
// The engine (sim-engine.cpp) keeps the motors, drive tires and sensors; this file owns bodies, contacts and queries.
// Units at this interface: inches, seconds, radians (headings clockwise from +y, like the rest of the simulator),
// newtons. Robot-frame points: x = right, y = forward, z = up, origin = robot center on the floor.
#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "body-model.h"

namespace rwsim {
namespace p3 {

struct Vec { double x = 0, y = 0, z = 0; };

struct WorldOptions {
  double field_half_in = 70.2;
  bool game_objects = true;     // Goals, loaders, pins and cups (false: an empty field)
  double field_turn_deg = 0;    // The code's field frame, turned from the official drawing's
  double start_x = 0, start_y = 0, start_heading = 0;
  unsigned seed = 1;
  RealismModel realism;         // How the field's set up off nominal, game pieces, match loads (realism.h)
  // Detail 1+: tracking wheels on sprung pods - where each wheel touches the floor (robot frame, in), which way it
  // measures (forward or sideways), its diameter. Their order is podTravelIn()'s
  struct Pod { double x, y; bool forward; double diameter; };
  std::vector<Pod> pods;
  std::string field_file;       // field-override.bin (import-field.py); missing: a simple field from the drawings
};

// Builds the world. shapes_path: robot-shapes.txt from import-cad.py (missing: a plain box robot).
// Returns false with a message if it can't.
bool setup(const BodyModel& body, const WorldOptions& options, const std::string& shapes_path, std::string& error);
void step(double dt);

// Chassis
void chassisPose(double& x, double& y, double& heading, double& tilt_deg);  // heading continuous (unwrapped)
double turnRate();                          // rad/s, clockwise
Vec pointVelocity(Vec robot_point);         // in/s at a robot-frame point, in the robot's frame (x right, y forward)
Vec pointPosition(Vec robot_point);         // Where a robot-frame point is on the field (inches)
void placeRobot(double x, double y, double heading);  // The whole robot (and what it holds) moved onto this pose, at rest
double wallShift(int wall);  // How far a wall is out from where it should be (+y, +x, -y, -x walls), inches
Vec intoRobotFrame(Vec field_vector);       // A field-frame vector in the robot's frame
double robotMassKg();
double inverseMassAt(Vec robot_point, Vec robot_dir);  // 1/kg: how a force there along dir speeds that point up
void addForce(Vec robot_point, Vec robot_force_n);     // a force on the chassis, in the robot's frame
bool touchingWall();

// Detail 1+: the drive wheels and tracking wheels are bodies. Side 0 = left, 1 = right
bool hasWheels();
double sideWheelAngle(int side);  // Its wheels turned on their axles (rad, + = rolling forward), averaged
double sideWheelRate(int side);   // rad/s
// That side's motors' torque on its wheels through the gears (N m at the wheels, + = forward), and the drag in its gears
void driveSide(int side, double wheel_torque_nm, double drag_nm);
// How hard the tires grip the tiles: a friction coefficient, times grip(x, y) for the tile there (field inches)
void setTireGrip(double mu, std::function<double(double, double)> grip);
double podTravelIn(int pod);      // How far that tracking wheel has rolled since it was last asked (in, its way)
// Detail 0: the drive model's wheels as drawn - how far that side's wheels, or that tracking wheel (podTravelIn's order),
// rolled this step (in)
void rollDrawnWheels(int side, double inches);
void rollDrawnTracker(int pod, double inches);

// Lift carriage (inches along its slider, + up) and the arm (degrees from the front stop)
bool hasLift();
double carriageHeight();
double carriageSpeed();
void addLiftForce(double newtons);  // on the carriage, the reaction on the chassis
bool hasArm();
double armAngleDeg();
double armRateDps();
void addArmTorque(double newton_meters);
void setArmFriction(double newton_meters);
// The toggler: the toggle flaps' rotors on their hinge across the intake end (degrees turned since the start, + = their
// front sweeping down)
bool hasToggler();
double togglerAngleDeg();
double togglerRateDps();
void addTogglerTorque(double newton_meters);
void setTogglerFriction(double newton_meters);
// The field's toggles (SC4): each one's color as it's set now - "red", "blue", "yellow", or "" (not seated, or a robot
// touching it) - by the wall it's on in the code's field frame: north, east, south, west
std::vector<std::pair<std::string, std::string>> toggleStates();

// Claw: closing grips a pin between the jaws (taking slow times as long as at full air pressure to shut); tilt turns
// it against the arm
void setClawClosed(bool closed, double slow = 1);
void setClawTilt(double degrees);
double clawRangeIn(double max_in);  // what the claw's distance sensor sees, inches (max_in = nothing)

// Distance sensor on the chassis: robot-frame point and direction (degrees, 0 = forward, 90 = right), at height z
double rayFromRobot(Vec robot_point, double angle_deg, double max_in);

// Replay: call every frame interval; json() is SIM.world3d
void recordFrame(double t);
std::string livePoses();  // Live driving: every body a frame can list, posed now ([id, x, y, z, qx, qy, qz, qw],...)
std::string liveEvents(); // Live driving: the events since it was last asked, as JSON strings ("claw open",...)
void event(double t, const std::string& text);
std::string json(const std::string& glb_base64);
std::string scoreSummary();  // Placed pins per goal, for the run summary

}  // namespace p3
}  // namespace rwsim
