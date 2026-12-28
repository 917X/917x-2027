// RW-Template simulator: runs your autonomous routines on a simulated robot and field and
// writes an HTML replay. Run it with: sh sim/run-sim.sh "Auton Name"   (see the docs)
#ifdef RW_SIM_PROS
// A PROS project (sim/run-sim.sh builds it with the stand-in PROS API in sim/pros/pros-sim.h)
#include "main.h"
#include "rw/api.h"
#else
#include "vex.h"
#include "motor-control.h"
#include "../custom/include/user.h"
#endif
#include "sim-engine.h"
#include "live.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#ifndef RW_SIM_PROS
// Normally defined in src/vexcode/main.cpp, which the simulator replaces
vex::competition Competition;
#endif

// Auton selector internals (src/auton-selector.cpp)
extern const char* auton_names[];
extern int auton_count;
extern int selected_auton;

// The motors from useHolonomicDrive() and useHDrive() (src/vexcode/hardware.cpp, or rw/hardware.cpp on PROS), or nullptr
#ifdef RW_SIM_PROS
pros::Motor* holonomicMotor(int index);
pros::Motor* hDriveMotor();
#else
vex::motor* holonomicMotor(int index);
vex::motor* hDriveMotor();
#endif

namespace {

// How the robot's code starts. PROS runs initialize() and autonomous() in src/main.cpp; on VEXcode,
// src/vexcode/main.cpp calls runPreAutonomous() and runAutonomous() in custom/src/user.cpp
#ifdef RW_SIM_PROS
const char* auton_function = "autonomous";
void startRobot() { initialize(); }
void runAuton() { autonomous(); }
void runDriverControl() { opcontrol(); }
void waitMsec(int msec) { pros::delay(msec); }
#else
const char* auton_function = "runAutonomous";
void startRobot() { runPreAutonomous(); }
void runAuton() { runAutonomous(); }
void runDriverControl() { runDriver(); }
void waitMsec(int msec) { vex::wait(msec, vex::msec); }
#endif

struct Options {
  std::string auton;
  std::string profile = "sim/robot-profile.txt";
  bool use_profile = true;
  std::string body = "sim/robot-body.txt";
  bool use_body = true;
  bool flat = false;
  std::string viewer = "sim/viewer.html";
  std::string output;
  rwsim::WorldSetup world;
  double realism = -1;  // --realism / --ideal (-1: robot-body.txt's realism.level, or 1)
  int detail = -1;      // --detail (-1: robot-body.txt's detail)
  double robot_size = 15;
  bool list = false;
  bool live = false;
};

void usage() {
  std::printf(
    "Usage: sh sim/run-sim.sh [auton name] [options]\n"
    "       sh sim/run-sim.sh --serve [auton name] [options] [--port 8765] [--no-open]\n"
    "                         Live tuning in the browser: rerun from the page, or when you save code\n"
    "  --list                 List the autons added with addAuton()\n"
    "  --start X,Y,HEADING    Where the robot starts (field-centered inches, compass degrees)\n"
    "  --time SECONDS         Stop after this long (default 15, use 60 for skills)\n"
    "  --realism LEVEL        Run-to-run variation (sim/realism.h): 0 = none, 1 = realistic (default), 2 = twice as bad\n"
    "  --ideal                The ideal robot: --realism 0 (no slip, sensor error, noise or delays; a perfect field)\n"
    "  --walls                Empty field (no Override goals, loaders, or stacks)\n"
    "  --size INCHES          Robot size for wall collisions without a body file (default 15)\n"
    "  --body FILE            Robot footprint and mechanisms (default sim/robot-body.txt if it exists)\n"
    "  --no-body              Ignore the body file: a --size square robot, mechanism motors spin freely\n"
    "  --flat                 The old flat model instead of the 3D world (no game objects, no claw)\n"
    "  --detail N             3D robot: 0 = one chassis on a tire model, 1 = wheels, tracking pods and lift stages as\n"
    "                         their own bodies, 2 = 1 plus every omni roller (default: robot-body.txt's detail)\n"
    "  --seed N               Random seed: which run (field setup, sensor errors, noise...). Same seed, same run\n"
    "  --profile FILE         Robot profile from fit-profile (default sim/robot-profile.txt if it exists)\n"
    "  --no-profile           Ignore the robot profile and use the default robot\n"
    "  --out FILE             Where to write the replay\n"
    "  --live                 Driver control in real time, driven from the browser: sim/serve.py's driver page runs\n"
    "                         this (http://localhost:8765/drive). No replay and no time limit\n");
}

bool parseStart(const char* text, rwsim::WorldSetup& world) {
  return std::sscanf(text, "%lf,%lf,%lf", &world.start_x, &world.start_y, &world.start_heading_deg) == 3;
}

Options parse(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; i++) {
    std::string arg = argv[i];
    auto next = [&](const char* name) -> const char* {
      if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", name); std::exit(1); }
      return argv[++i];
    };
    if (arg == "--list") opt.list = true;
    else if (arg == "--live") opt.live = true;
    else if (arg == "--start") { if (!parseStart(next("--start"), opt.world)) { std::fprintf(stderr, "--start needs X,Y,HEADING\n"); std::exit(1); } }
    else if (arg == "--time") opt.world.time_limit_s = std::atof(next("--time"));
    else if (arg == "--ideal") opt.realism = 0;
    else if (arg == "--realism") opt.realism = std::max(0.0, std::atof(next("--realism")));
    else if (arg == "--walls") opt.world.override_field = false;
    else if (arg == "--size") opt.robot_size = std::atof(next("--size"));
    else if (arg == "--seed") opt.world.seed = (unsigned)std::atoi(next("--seed"));
    else if (arg == "--out") opt.output = next("--out");
    else if (arg == "--profile") opt.profile = next("--profile");
    else if (arg == "--no-profile") opt.use_profile = false;
    else if (arg == "--body") opt.body = next("--body");
    else if (arg == "--no-body") opt.use_body = false;
    else if (arg == "--flat") opt.flat = true;
    else if (arg == "--detail") opt.detail = std::atoi(next("--detail"));
    else if (arg == "--viewer") opt.viewer = next("--viewer");
    else if (arg == "--help" || arg == "-h") { usage(); std::exit(0); }
    else if (!arg.empty() && arg[0] == '-') { std::fprintf(stderr, "Unknown option %s\n", arg.c_str()); usage(); std::exit(1); }
    else opt.auton = arg;
  }
  return opt;
}

std::string fileName(const std::string& name) {
  std::string out;
  for (char c : name) out += (std::isalnum((unsigned char)c) ? c : '-');
  return out.empty() ? "auton" : out;
}

}  // namespace

int main(int argc, char** argv) {
  Options opt = parse(argc, argv);
  rwsim::adoptMainThread();

  // The simulated robot comes from custom/src/robot-config.cpp
  rwsim::RobotSetup robot;
  robot.left_ports = left_chassis.simPorts();
  robot.right_ports = right_chassis.simPorts();
  robot.track_width_in = distance_between_wheels;
  robot.inches_per_motor_rev = wheel_distance_in;
  robot.robot_size_in = opt.robot_size;
  if (using_horizontal_tracker) {
    robot.horizontal_tracker_port = horizontal_tracker.index();
    robot.horizontal_offset_in = horizontal_tracker_dist_from_center;
    robot.horizontal_diameter_in = horizontal_tracker_diameter;
  }
  if (using_vertical_tracker) {
    robot.vertical_tracker_port = vertical_tracker.index();
    robot.vertical_offset_in = vertical_tracker_dist_from_center;
    robot.vertical_diameter_in = vertical_tracker_diameter;
  }
  robot.distance_sensors = {
    {front_sensor.index(), front_sensor_offsetX, front_sensor_offsetY, 0},
    {right_sensor.index(), right_sensor_offsetX, right_sensor_offsetY, 90},
    {back_sensor.index(), back_sensor_offsetX, back_sensor_offsetY, 180},
    {left_sensor.index(), left_sensor_offsetX, left_sensor_offsetY, 270},
  };

  // A fitted robot profile, if there is one (otherwise a typical drive for these motors and wheels)
  bool from_profile = opt.use_profile && rwsim::loadDriveModel(opt.profile.c_str(), robot.drive);
  robot.drive_from_profile = from_profile;
  // The robot's footprint and mechanisms, if there's a body file
  robot.has_body = opt.use_body && rwsim::loadBodyModel(opt.body.c_str(), robot.body);
  robot.use_3d = robot.has_body && !opt.flat;
  if (robot.has_body) opt.world.realism = robot.body.realism;
  if (opt.detail >= 0) robot.body.detail = opt.detail;
  if (opt.realism >= 0) opt.world.realism.level = opt.realism;
  // Driver control starts the way autonomous leaves the robot: the arm homed onto its front stop (the code zeroes
  // it where it sits), the claw in front
  if (opt.live && robot.body.has_arm) robot.body.arm.start_angle = 0;
  opt.world.realistic = opt.world.realism.on();
  {
    size_t slash = opt.viewer.find_last_of('/');
    robot.sim_dir = slash == std::string::npos ? "." : opt.viewer.substr(0, slash);
  }

  rwsim::BeliefSource belief;
  belief.x = &x_pos;
  belief.y = &y_pos;
  belief.heading = getInertialHeading;
  belief.motion_running = &motion_running;
  belief.mcl_running = &mcl_running;
  belief.mcl_x = &mcl_x;
  belief.mcl_y = &mcl_y;
  rwsim::setup(robot, opt.world, belief);

  // Pre-autonomous: runPreAutonomous() calibrates the IMU and starts odometry and the selector
  startRobot();

  // A holonomic drive or H-drive, if runPreAutonomous() set one up
  std::string drive_type = "tank drive";
  double strafe_ratio = (strafe_distance_in > 0 ? strafe_distance_in : wheel_distance_in) / wheel_distance_in;
  if (robot.use_3d && (holonomicMotor(0) || hDriveMotor())) {
    std::fprintf(stderr, "The 3D world only drives tank drives so far - run with --flat for this robot.\n");
    std::_Exit(1);
  }
  if (holonomicMotor(0)) {
    std::vector<int32_t> corners;
    for (int i = 0; i < 4; i++) corners.push_back(holonomicMotor(i)->index());
    rwsim::useHolonomicDrive(corners, strafe_ratio);
    drive_type = "holonomic drive";
  }
  if (hDriveMotor()) {
    rwsim::useStrafeWheel(hDriveMotor()->index(), strafe_ratio);
    drive_type = "H-drive";
  }

  if (opt.list || (auton_count == 0 && !opt.auton.empty())) {
    if (auton_count == 0) std::printf("No autons were added with addAuton(), so %s() decides what runs.\n", auton_function);
    for (int i = 0; i < auton_count; i++) std::printf("  %s\n", auton_names[i]);
    std::fflush(stdout);
    std::_Exit(opt.list ? 0 : 1);
  }

  if (opt.live) {
    std::printf("Driving live from x %.1f, y %.1f, heading %.1f (%s, %s field)\n", opt.world.start_x, opt.world.start_y,
                opt.world.start_heading_deg, opt.world.realistic ? "realistic" : "ideal", opt.world.override_field ? "Override" : "empty");
    rwsim::startRecording("Driver control", opt.viewer, opt.output.empty() ? "sim/out/drive.html" : opt.output);
    rwsim::setCompetition(true, false);
    rwsim::startLive();
    runDriverControl();
    rwsim::finishRun("driver control ended");
  }

  // Pick the routine like tapping it on the selector
  std::string name = opt.auton;
  if (auton_count > 0) {
    if (!name.empty()) {
      int found = -1;
      for (int i = 0; i < auton_count; i++) if (name == auton_names[i]) found = i;
      if (found < 0) {
        std::fprintf(stderr, "No auton named \"%s\". Added autons:\n", name.c_str());
        for (int i = 0; i < auton_count; i++) std::fprintf(stderr, "  %s\n", auton_names[i]);
        std::_Exit(1);
      }
      selected_auton = found;
    }
    name = auton_names[selected_auton];
  } else if (name.empty()) {
    name = auton_function;
  }

  std::string output = opt.output.empty() ? "sim/out/" + fileName(name) + ".html" : opt.output;
  char realism[48];
  if (opt.world.realistic) std::snprintf(realism, sizeof(realism), "realism %g, seed %u", opt.world.realism.level, opt.world.seed);
  else std::snprintf(realism, sizeof(realism), "ideal");
  std::printf("Simulating \"%s\" from x %.1f, y %.1f, heading %.1f (%s, %s field, %.0f s limit)\n", name.c_str(),
              opt.world.start_x, opt.world.start_y, opt.world.start_heading_deg, realism,
              opt.world.override_field ? "Override" : "empty", opt.world.time_limit_s);
  std::printf("Robot: %s, %s\n", drive_type.c_str(), from_profile ? ("fitted profile " + opt.profile).c_str() : "default drive (no robot profile)");
  if (robot.has_body) {
    const rwsim::BodyModel& b = robot.body;
    std::printf("Body: %s - %.1f x %.1f in, %.1f lb%s%s, %s\n", opt.body.c_str(), b.width_in, b.length_in, b.mass_lb,
                b.has_lift ? ", winch lift" : "", b.has_arm ? ", geared arm" : "",
                robot.use_3d ? (b.cad_file.empty() ? "3D world, plain robot (no CAD)" : ("3D world, CAD " + b.cad_file).c_str()) : "flat model");
  } else {
    std::printf("Body: %.1f in square, mechanism motors spin freely (no body file)\n", opt.robot_size);
  }
  std::fflush(stdout);

  rwsim::startRecording(name, opt.viewer, output);
  rwsim::setCompetition(true, true);
  runAuton();
  // Keep watching a moment so the replay shows the robot settle
  waitMsec(1000);
  rwsim::finishRun("auton finished");
}
