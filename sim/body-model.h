// The robot's body for the simulator: its footprint and weight, and the mechanisms its motors drive (a string-winch
// lift, a geared arm, a free-turning rotor). Read from sim/robot-body.txt; without that file the robot is a square of
// --size inches and every non-drive motor just spins freely.
#pragma once
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "realism.h"

namespace rwsim {

// A motor-driven mechanism. Positions are in motor degrees, loads are fractions of ONE motor's stall torque.
struct MechanismModel {
  enum Kind { WINCH, ARM, ROTOR } kind = WINCH;  // ROTOR: turns on and on, no stops, no gravity (the toggler)
  std::vector<int32_t> ports;   // Motor ports as written in the robot code (sign ignored)
  double motor_watts = 11;      // 11 W or 5.5 W motors
  int32_t sensor_port = 0;      // Rotation sensor on it (0 = none)
  double sensor_per_motor = 1;  // Sensor degrees per motor degree
  double load = 0.1;            // Gravity: WINCH - on the spool while the string's taut; ARM - with the arm level
  double friction = 0.03;       // Dry friction
  double time_constant_s = 0.08;  // How quickly it spins up: inertia, as a free-spinning motor's time constant
  // 3D ROTOR: motors geared to it that the code doesn't drive (they coast, dragging), and each motor's own inertia at
  // its output shaft (kg m2: its rotor through its cartridge's gears)
  int idle_motors = 0;
  double motor_inertia = 0;
  // 3D ROTOR: its flaps (CAD parts named "...flap...") made this much longer at their outer ends, shorter if negative
  // (import-cad.py makes their collision boxes so; the viewer draws them so)
  double flap_extend_in = 0;
  // WINCH: the string goes loose for slack_deg below the bottom, then winds the other way and lifts again.
  // top_deg: the top of travel, above the bottom (0 = no top stop)
  double slack_deg = 60, top_deg = 0;
  // ARM: degrees of motor per degree of arm, its stops (arm degrees, 0 = the front stop), where it's level and
  // pointing forward, and where it starts. ROTOR: degrees of motor per degree of rotor
  double ratio = 1, back_stop = 180, level_angle = 0, start_angle = 180;
  double cad_angle = 0;  // ARM: where the CAD has it (arm degrees from the front stop)
  // 3D WINCH: inches the carriage rises per sensor degree
  double in_per_sensor_deg = 0.0075;
};

// The claw (3D): which three-wire ports drive it, and where it grips and senses, in the robot frame at the CAD's pose
struct ClawModel {
  char grip_port = 0;         // 'A'-'H', 0 = none
  bool open_value = true;     // The port's value that opens it
  char tilt_port = 0;
  // How far its tilt cylinders turn it from level (degrees, + = its jaws down), with the tilt port off and on
  double tilt_off_deg = 0, tilt_on_deg = 0;
  double yaw_deg = 0;  // Level, it's turned this far about the vertical through its pivot from the CAD's facing
  int32_t sensor_port = 0;    // Its distance sensor
  bool preload = false;       // A pin starts in the jaws
  bool has_grip_box = false, has_sensor_pos = false;
  double grip_box[6] = {0};   // x min, x max, y min, y max, z min, z max: a pin through here can be grabbed
  double sensor_pos[3] = {0};
  double sensor_dir[3] = {0, 1, 0};  // the way the sensor looks (robot frame at the CAD's pose)
};

struct BodyModel {
  double width_in = 15, length_in = 15;  // Side to side, front to back
  double mass_lb = 12;
  // 3D: each body's weight and center of mass (robot frame at the CAD's pose, lift down, in) and turning inertia about
  // the vertical through it (kg m2, 0 = from its shapes). lb < 0: what's left of mass_lb. Bodies without one share what's
  // left by their shapes' volume
  struct Mass { double lb = -1; double cg[3] = {0, 0, 0}; double izz = 0; };
  std::vector<std::pair<std::string, Mass>> masses;
  // How easily contacts push the robot sideways and turn it, compared with pushing it forward or back
  // (the wheels' grip resists sideways sliding)
  double side_push = 0.3, turn_push = 0.6;
  bool has_lift = false, has_arm = false, has_toggler = false;
  MechanismModel lift, arm, toggler;  // toggler (3D): the toggle flaps' rotor, its own body (cad.body.toggler)
  ClawModel claw;
  double field_turn_deg = 0;  // The code's field frame, turned from the official field drawing's (degrees)
  double sensor_height_in = 3;  // 3D: how high the field distance sensors look
  // CAD (import-cad.py): the file, which CAD node each body is, nodes to leave out
  std::string cad_file;
  std::vector<std::pair<std::string, std::string>> cad_nodes;  // body, node
  std::vector<std::string> cad_hide;
  // Skills match loads through the red loaders, east and west in the code's field frame: what the drive team drops into
  // each, in order, the first standing in it at the start.  true = a bare pin, false = a pin standing in a cup (a
  // combo).  Past the list, combos.  "none": the drive team doesn't use that loader (RSC4: the 7 match loads start off
  // the field, so they can all go through the other one)
  std::vector<bool> loads_east, loads_west;
  bool no_loads_east = false, no_loads_west = false;
  RealismModel realism;  // realism.* (realism.h)

  // 3D: how much of the robot is its own bodies. 0 = the chassis on a tire force model (the drive's fitted numbers),
  // 1 = each drive wheel and tracking wheel its own body on its own axle, gripping the tiles through real contacts
  // (omni wheels' rollers as a contact that doesn't resist rolling sideways), the tracking wheels on sprung pods,
  // the lift's stages on their own slides. 2 = 1 plus every omni roller its own free-spinning body
  int detail = 0;
  // Drive wheels (detail 1+): center in the robot frame (in), diameter, width, side (0 left, 1 right), rollers each
  struct Wheel { double x, y, z, diameter, width; int side; int rollers; };
  std::vector<Wheel> wheels;
  double wheel_lb = 0.25;       // Each: wheel, its gear and axle
  double drive_ratio = 0;       // Motor turns per wheel turn (0: from the robot code, as the force model does)
  double ground_clearance_in = 0.25;  // Chassis bottom over the wheels' bottoms (the CAD's loose boxes reached the floor)
  double roller_drag = 0.1;     // An omni wheel rolling sideways: its rollers' drag, as a fraction of the weight on it
  double gear_efficiency = 0.95;     // Of the motors' torque the gear train passes to the wheels
  double rolling_resistance = 0.02;  // The tires rolling on the tiles: drag as a fraction of the weight on them
  double bearing_drag = 0.016;       // The drive's shafts turning in their bearings: drag at the tread, of the weight
  // Tracking wheel pods (positions from the robot code): wheel, spring, arm
  double pod_spring_lbf = 1.5;  // How hard the spring holds the wheel down
  double pod_arm_in = 2.0;      // From its hinge to its wheel's axle
  double pod_lb = 0.08;         // Pod and wheel
};

inline std::vector<int32_t> parsePorts(const char* text) {
  std::vector<int32_t> ports;
  char* end = nullptr;
  for (long p = std::strtol(text, &end, 10); end != text; p = std::strtol(text, &end, 10)) {
    ports.push_back((int32_t)p);
    text = end;
  }
  return ports;
}

// Reads "name = value" lines (mechanisms as "lift.load = 0.1", "arm.ratio = 3.75"). Returns false if the file
// can't be opened; prints and skips lines it doesn't know.
inline bool loadBodyModel(const char* path, BodyModel& b) {
  FILE* file = std::fopen(path, "r");
  if (!file) return false;
  b.lift.kind = MechanismModel::WINCH;
  b.arm.kind = MechanismModel::ARM;
  b.toggler.kind = MechanismModel::ROTOR;
  char line[256];
  int number = 0;
  while (std::fgets(line, sizeof(line), file)) {
    number++;
    char name[64], value[128];
    if (line[0] == '#' || std::sscanf(line, " %63[A-Za-z_.] = %127[^#\n]", name, value) != 2) continue;
    double v = std::atof(value);
    std::string key = name;
    MechanismModel* m = nullptr;
    if (key.rfind("lift.", 0) == 0) { m = &b.lift; b.has_lift = true; key = key.substr(5); }
    else if (key.rfind("arm.", 0) == 0) { m = &b.arm; b.has_arm = true; key = key.substr(4); }
    else if (key.rfind("toggler.", 0) == 0) { m = &b.toggler; b.has_toggler = true; key = key.substr(8); }
    bool known = true;
    std::string text = value;
    while (!text.empty() && (text.back() == ' ' || text.back() == '\t' || text.back() == '\r')) text.pop_back();
    auto port = [&]() { return text.empty() ? '\0' : (char)std::toupper((unsigned char)text[0]); };
    auto numbers = [&](double* out, int n) {
      const char* p = text.c_str();
      for (int i = 0; i < n; i++) { char* end = nullptr; out[i] = std::strtod(p, &end); if (end == p) return false; p = end; }
      return true;
    };
    if (key.rfind("cad.", 0) == 0) {
      if (key == "cad.file") b.cad_file = text;
      else if (key.rfind("cad.body.", 0) == 0) b.cad_nodes.push_back({key.substr(9), text});
      else if (key == "cad.hide") {
        std::string word;
        for (char c : text + " ") { if (c == ' ') { if (!word.empty()) b.cad_hide.push_back(word); word.clear(); } else word += c; }
      }
      // The other cad.* settings are import-cad.py's
      continue;
    }
    if (key.rfind("realism.", 0) == 0) {
      if (!b.realism.set(key.substr(8), v)) std::fprintf(stderr, "%s:%d: unknown setting \"%s\" (skipped)\n", path, number, name);
      continue;
    }
    if (key == "loads.east" || key == "loads.west") {
      std::vector<bool>& loads = key == "loads.east" ? b.loads_east : b.loads_west;
      bool& none = key == "loads.east" ? b.no_loads_east : b.no_loads_west;
      loads.clear();
      none = false;
      std::string word;
      for (char c : text + " ") {
        if (c != ' ' && c != '\t') { word += c; continue; }
        if (word == "none") none = true;
        else if (word == "bare" || word == "combo") loads.push_back(word == "bare");
        else if (!word.empty()) std::fprintf(stderr, "%s:%d: \"%s\" isn't a match load (combo or bare) - skipped\n", path, number, word.c_str());
        word.clear();
      }
      continue;
    }
    if (key.rfind("mass.", 0) == 0) {
      BodyModel::Mass mass;
      const char* p = text.c_str();
      char* end = nullptr;
      if (text.rfind("rest", 0) == 0) p += 4;
      else mass.lb = std::strtod(p, &end), p = end;
      bool ok = true;
      for (int i = 0; i < 3 && ok; i++) { mass.cg[i] = std::strtod(p, &end); ok = end != p; p = end; }
      mass.izz = std::strtod(p, &end);
      if (!ok) std::fprintf(stderr, "%s:%d: %s needs lb (or rest) x y z [izz] (skipped)\n", path, number, name);
      else b.masses.push_back({key.substr(5), mass});
      continue;
    }
    if (key.rfind("claw.", 0) == 0) {
      std::string k = key.substr(5);
      if (k == "grip_port") b.claw.grip_port = port();
      else if (k == "open_value") b.claw.open_value = v != 0;
      else if (k == "tilt_port") b.claw.tilt_port = port();
      else if (k == "tilt_off_deg") b.claw.tilt_off_deg = v;
      else if (k == "tilt_on_deg") b.claw.tilt_on_deg = v;
      else if (k == "yaw") b.claw.yaw_deg = v;
      else if (k == "preload") b.claw.preload = v != 0;
      else if (k == "sensor") b.claw.sensor_port = (int32_t)v;
      else if (k == "grip_box") b.claw.has_grip_box = numbers(b.claw.grip_box, 6);
      else if (k == "sensor_pos") b.claw.has_sensor_pos = numbers(b.claw.sensor_pos, 3);
      else if (k == "sensor_dir") numbers(b.claw.sensor_dir, 3);
      else known = false;
      if (!known) std::fprintf(stderr, "%s:%d: unknown setting \"%s\" (skipped)\n", path, number, name);
      continue;
    }
    if (!m) {
      if (key == "width_in") b.width_in = v;
      else if (key == "field_turn_deg") b.field_turn_deg = v;
      else if (key == "sensor_height_in") b.sensor_height_in = v;
      else if (key == "length_in") b.length_in = v;
      else if (key == "mass_lb") b.mass_lb = v;
      else if (key == "side_push") b.side_push = v;
      else if (key == "turn_push") b.turn_push = v;
      else if (key == "detail") b.detail = (int)v;
      else if (key == "drive.wheel") {
        double n[5];
        char side[16] = "";
        int rollers = 0;
        if (std::sscanf(value, "%lf %lf %lf %lf %lf %15s %d", &n[0], &n[1], &n[2], &n[3], &n[4], side, &rollers) < 6 ||
            (std::strcmp(side, "left") && std::strcmp(side, "right"))) {
          std::fprintf(stderr, "%s:%d: drive.wheel needs x y z diameter width left|right [rollers] (skipped)\n", path, number);
        } else {
          b.wheels.push_back({n[0], n[1], n[2], n[3], n[4], std::strcmp(side, "left") ? 1 : 0, rollers});
        }
      }
      else if (key == "drive.wheel_lb") b.wheel_lb = v;
      else if (key == "drive.ratio") b.drive_ratio = v;
      else if (key == "drive.clearance_in") b.ground_clearance_in = v;
      else if (key == "drive.roller_drag") b.roller_drag = v;
      else if (key == "drive.gear_efficiency") b.gear_efficiency = v;
      else if (key == "drive.rolling_resistance") b.rolling_resistance = v;
      else if (key == "drive.bearing_drag") b.bearing_drag = v;
      else if (key == "pod.spring_lbf") b.pod_spring_lbf = v;
      else if (key == "pod.arm_in") b.pod_arm_in = v;
      else if (key == "pod.lb") b.pod_lb = v;
      else known = false;
    } else if (key == "motors") m->ports = parsePorts(value);
    else if (key == "motor_watts") m->motor_watts = v;
    else if (key == "sensor") m->sensor_port = (int32_t)v;
    else if (key == "sensor_per_motor") m->sensor_per_motor = v;
    else if (key == "load") m->load = v;
    else if (key == "friction") m->friction = v;
    else if (key == "time_constant_s") m->time_constant_s = v;
    else if (key == "idle_motors") m->idle_motors = (int)v;
    else if (key == "motor_inertia") m->motor_inertia = v;
    else if (key == "flap_extend_in") m->flap_extend_in = v;
    else if (key == "slack_deg") m->slack_deg = v;
    else if (key == "top_deg") m->top_deg = v;
    else if (key == "ratio") m->ratio = v;
    else if (key == "back_stop") m->back_stop = v;
    else if (key == "level_angle") m->level_angle = v;
    else if (key == "start_angle") m->start_angle = v;
    else if (key == "cad_angle") m->cad_angle = v;
    else if (key == "in_per_sensor_deg") m->in_per_sensor_deg = v;
    else known = false;
    if (!known) std::fprintf(stderr, "%s:%d: unknown setting \"%s\" (skipped)\n", path, number, name);
  }
  std::fclose(file);
  return true;
}

}  // namespace rwsim
