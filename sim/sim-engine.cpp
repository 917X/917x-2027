// RW-Template simulator engine: a cooperative scheduler on a simulated clock, drive physics (tank,
// holonomic and H-drives), and simulated sensors. The stand-in VEX and PROS classes (vex/v5_vcs.h,
// pros/pros-sim.h) call into this.
//
// Threads: every VEX thread is a real OS thread, but only one runs at a time, and it hands
// off whenever it calls wait() (like VEXos's cooperative scheduler). When every thread is
// waiting, the clock jumps to the earliest wake-up and the physics catches up in 1 msec steps.
#include "sim-hooks.h"
#include "sim-engine.h"
#include "physics3d.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <mutex>
#include <random>
#include <sstream>
#include <thread>
#include <utility>

namespace rwsim {
namespace {

const double PI = 3.14159265358979323846;

// ============================================================================
// SCHEDULER STATE
// ============================================================================
struct SimThread {
  int32_t id = 0;
  double wake = 0;
  long ticket = 0;
  bool finished = false, interrupted = false;
  std::condition_variable cv;
  std::function<void()> body;
};
struct Interrupted {};

std::mutex sched_lock;
std::vector<SimThread*>& threadList() { static std::vector<SimThread*> list; return list; }
SimThread* current = nullptr;
double now_ms = 0;
long next_ticket = 0;
int32_t next_thread_id = 1;
std::atomic<long> progress{0};

// ============================================================================
// ROBOT AND WORLD STATE
// ============================================================================
struct MotorState {
  double free_rpm = 200;
  int mode = 0;               // 0 = stopped, 1 = voltage, 2 = percent velocity
  double command = 0;         // Volts or percent
  double velocity_setting = 50;
  int stopping = 0;           // Default brake mode for stop(): 0 coast, 1 brake, 2 hold
  int stop_mode = 0;          // Brake mode of the last stop
  double rpm = 0;
  double raw_deg = 0, zero_deg = 0;
  bool drive = false;
  int mech = -1;              // Index into mechs if it drives a mechanism
  bool holding = false;       // Stopped with hold: its own position control keeps it at hold_deg
  double hold_deg = 0;
  double applied_v = 0, current_a = 0, torque_nm = 0;  // What it reports
  double seen_deg = 0, seen_rpm = 0, next_data = -1;  // Encoder data as the code last got it (realism data_period_ms)
};
std::map<int32_t, MotorState>& motors() { static std::map<int32_t, MotorState> m; return m; }

// Stops a motor with a brake mode. Hold latches where it is when it starts holding, like the real motor
void enterStop(MotorState& m, int brake_mode) {
  if (brake_mode == 2 && !(m.mode == 0 && m.holding)) m.hold_deg = m.raw_deg;
  m.mode = 0;
  m.command = 0;
  m.stop_mode = brake_mode;
  m.holding = brake_mode == 2;
}

// V5 Smart Motor (11 W), from VEX's published numbers (kb.vex.com, "Understanding V5 Smart Motor (11W) Performance";
// per 100 rpm cartridge, the 200 / 600 rpm cartridges divide torque by 2 / 6 and multiply speed by 2 / 6):
//   - stall torque 2.1 Nm: the current limit (2.5 A per motor with 8 or fewer motors) - a flat cap at low speed
//   - the firmware holds rated speed (100 rpm) "until it reaches about 60% of peak power (12.75 W) or 35% of stall
//     torque": 0.735 Nm at 100 rpm = 7.7 W = 60% of 12.75 W
//   - underneath, a DC motor: torque falls straight from T0 at stall to 0 at W0, peak power T0 W0 / 4 = 12.75 W. The
//     line through (100 rpm, 0.735 Nm): T0 = 3.97 Nm (1.89 x the 2.1 Nm cap), W0 = 122.7 rpm (1.227 x rated), its peak
//     power at 61 rpm (the forum's measured "peak power around 60-65% of rated velocity"). Under the 2.1 Nm cap below
//     57.8 rpm (58% of rated)
// The brain's voltage command (+-12000 mV) is the PWM: the line moves with it, T0 (V/12 - w/W0), and the firmware's
// speed cap with it, rated x V/12 - as long as the motor has the torque to hold it. A 5.5 W motor: half the torque
const double CURRENT_LIMIT_A = 2.5;
const double V5_T0 = 3.97 / 2.1;     // The motor line's stall torque, in current-limited stalls
const double V5_W0 = 122.7 / 100.0;  // The motor line's free speed, in rated speeds
const double V5_GOVERNOR = 20;       // The speed cap's stiffness: stalls of torque per rated speed of error
double stallNm(double watts, double free_rpm) { return (watts >= 8 ? 2.1 : 1.05) * 100.0 / free_rpm; }

// The drive train drags with speed: DRIVE_DRAG of brake's shorted-winding drag at each motor's output, 0.0021 Nm per
// rad/s for a blue motor. Measured on this robot (cad-measurements.md 1): its driver logs' 90 coast-downs slow at
// 20 in/s2 + 3.0/s x speed (0.20-0.28 of the brake slope), six times what VEX's free current (0.14 A) gives the motor
// alone - so it's the train's (gears, bearings, wheels), there whether the motors are powered or not: with it on the
// powered motors too, full-power turns in place come out as the logs' (~510 deg/s 0.45 s in: 513; 560-600 without, at
// any roller drag up to 0.7). The published motor curves are what's left at the motor's output, its own
// losses in them already
const double DRIVE_DRAG = 0.24;
// A motor's dry friction at its output (fraction of stall): its breakaway, with the drive's bearings and rolling
// making the coast-downs' 20 in/s2 (robot-body.txt)
const double MOTOR_DRAG_DRY = 0.012;

// Torque (fraction of the current-limited stall) for this PWM (volts) at speed (fraction of rated)
double v5Torque(double volts, double speed) {
  double line = V5_T0 * (volts / 12.0 - speed / V5_W0);  // The windings at this PWM against back-EMF
  double cap = volts / 12.0;                             // The firmware's speed cap
  if (volts > 0) line = std::min(line, V5_GOVERNOR * (cap - speed));
  else if (volts < 0) line = std::max(line, V5_GOVERNOR * (cap - speed));
  return clampValue(line, -1, 1);
}

// The torque a motor makes, as a fraction of its stall torque, at this position and speed (motor degrees,
// degrees/s). Also sets what it reports: applied voltage, current, torque
double motorTorqueFraction(MotorState& m, double pos, double vel, double stall) {
  double speed = vel / (m.free_rpm * 6.0);  // Fraction of rated speed
  double volts = 0, fraction = 0;
  if (m.mode == 1) {
    volts = m.command;
    fraction = v5Torque(volts, speed);
  } else if (m.mode == 2) {
    // Velocity control (the motor's own PID): feed forward plus a correction
    double target = m.command / 100.0;
    volts = clampValue(12.0 * target + 48.0 * (target - speed), -12, 12);
    fraction = v5Torque(volts, speed);
  } else if (m.stop_mode == 1) {
    fraction = clampValue(-V5_T0 * speed / V5_W0, -1, 1);  // Brake: the windings shorted
  } else if (m.stop_mode == 2) {
    // Hold: full power at 15 degrees off, damped
    volts = clampValue(12.0 * (m.hold_deg - pos) / 15.0 - 36.0 * speed, -12, 12);
    fraction = v5Torque(volts, speed);
  }
  // Coast: the windings open, nothing (VEX: "no other force applied"; the logs read 0 A at 0 V at every speed)
  m.applied_v = volts;
  m.current_a = std::fabs(fraction) * CURRENT_LIMIT_A;
  m.torque_nm = fraction * stall;
  return fraction;
}

// A mechanism the body model gives physics to: a string-winch lift or a geared arm (body-model.h).
// pos is in motor degrees - WINCH: the spool, 0 = the middle of the loose string; ARM: from the front stop
struct Mech {
  MechanismModel model;
  std::vector<int32_t> ports;  // Simulator ports
  int32_t sensor = -1;         // Simulator port of its rotation sensor
  double pos = 0, vel = 0, start = 0;
  double free_dps = 1200, stall = 1.05;
  bool taut = true;
  double height() const { return model.kind == MechanismModel::WINCH ? std::max(0.0, std::fabs(pos) - model.slack_deg / 2) : pos / model.ratio; }
};
std::vector<Mech> mechs;

struct ImuState {
  double zero_true_deg = 0, offset = 0, drift = 0, calibrate_until = -1;
  double seen_deg = 0, seen_rate = 0, next_data = -1;  // The true heading (deg) and turn rate as the code last got them
};
std::map<int32_t, ImuState>& imus() { static std::map<int32_t, ImuState> m; return m; }
ImuState& imuAt(int32_t port);

struct TrackerState { double deg = 0, rpm = 0, seen_deg = 0, seen_rpm = 0, next_data = -1; };
std::map<int32_t, TrackerState>& trackers() { static std::map<int32_t, TrackerState> m; return m; }

struct DistanceState {
  DistanceMount mount{};
  bool mounted = false;
  double mm = 9999;
  uint32_t stamp = 0;
  double next_sample = 0;
  double scale = 1, offset_in = 0;                  // This sensor's error this run
  std::deque<std::pair<double, double>> pending;    // Readings taken, not out yet: (when they come out, mm)
};
std::map<int32_t, DistanceState>& distances() { static std::map<int32_t, DistanceState> m; return m; }

RobotSetup robot;
WorldSetup world;
BeliefSource belief;
bool configured = false;

double true_x = 0, true_y = 0, true_heading = 0; // Inches, radians (clockwise from +Y)

// An IMU that hasn't been calibrated reads 0 where the robot started
ImuState& imuAt(int32_t port) {
  auto it = imus().find(port);
  if (it == imus().end()) {
    ImuState state;
    state.zero_true_deg = true_heading * 180.0 / 3.14159265358979323846;
    state.seen_deg = state.zero_true_deg;
    it = imus().emplace(port, state).first;
  }
  return it->second;
}
DriveModel drive_model;                          // Drivetrain physics (see drive-model.h)
DriveSide sides[2];                              // Left/right wheel and ground speeds (in/s)
DriveSide side_before[2];                        // This step: each side before it moved, and its command
int side_mode[2] = {DRIVE_BRAKE, DRIVE_BRAKE};
double side_volts[2] = {0, 0};
std::vector<int32_t> corner_ports;               // Holonomic drive: left front, right front, left back, right back
DriveSide corner_sides[4];
int32_t strafe_port = -1;                        // H-drive strafe wheel
DriveSide strafe_side;
double strafe_ratio = 1;                         // Sideways travel per wheel travel
double turn_rate = 0;                            // rad/s
double imu_scale_error = 1.0, imu_drift_dps = 0;
p3::Vec tracker_last[2];          // 3D: where each tracking wheel's spot was last step (vertical, horizontal)
bool tracker_primed[2] = {false, false};

bool comp_enabled = false, comp_auton = false;
double contact_ms = 0;  // Time the robot spent touching a wall
bool touching = false;
bool world3d = false;           // The 3D world (physics3d.cpp) runs the robot, instead of the flat model below
bool adi_out[9] = {};           // Three-wire outputs, 1-8 = A-H
bool claw_closed = false;
double next_frame = 0;          // Next 3D replay frame (msec)
const double M_PER_IN = 0.0254;
const double ROPE_K = 20000, ROPE_C = 200;  // The lift's string: N/m and N/(m/s) - stiff and damped

// Field obstacles for distance sensor rays
struct Circle { double x, y, r; };
struct Box { double x0, y0, x1, y1; };
std::vector<Circle> circles;
std::vector<Box> boxes;

// Recording
struct Sample { double t, tx, ty, th, bx, by, bh, raw_x, raw_y, raw_h; bool moving, mcl; double mx, my, lv, rv, lift, arm; bool touch; };
std::vector<Sample> samples;
bool recording = false;

// How RW's coordinates line up with the field: field = rotate(RW position, frame_turn) + frame_origin.
// It starts out relative to where the robot started; setPose() can switch it (see resolveFrame).
double frame_turn_deg = 0, frame_x = 0, frame_y = 0;
bool frame_pending = false;
double record_start = 0, next_record = 0;
std::string run_name, viewer_path, output_path;
void (*live_step)() = nullptr;  // Live driving (goLive): runs after every physics step, instead of recording

// Run-to-run variation (realism.h): the settings, the errors drawn for this run, and the streams drawn from as it runs
RealismModel real;
RandomStream noise_rng(1, "noise"), tracker_rng(1, "tracker slip"), device_rng(1, "device timing"), piston_rng(1, "pistons");
double gauss(double sigma) { return noise_rng.gauss(sigma); }
DriveModel side_model[2];                 // Each drive side: the drive model with its own friction
double side_gain[2] = {1, 1};             // Each drive side's power
double tile_grip[6][6];                   // Tire grip on each tile, from the -x, -y corner
double tracker_gain[2] = {1, 1}, tracker_slip[2] = {0, 0};  // Vertical, horizontal: size error, wandering slip
double next_command[2] = {0, 0};          // When each drive side's motors next take a command (msec)
double start_dx = 0, start_dy = 0, start_dh = 0;  // Where the drive team really set the robot down (in, rad)
double air_psi = 100;
bool adi_valve[9] = {}, adi_acted[9] = {};  // Each three-wire port: the last value sent, and where its piston is
double adi_due[9] = {-1, -1, -1, -1, -1, -1, -1, -1, -1};  // When its piston gets there (msec), -1 = it's there
double tipped_at = -1;                    // When the robot tipped over (replay seconds), -1 = it didn't

// The code gets the robot's device data every data_period_ms (each device on its own phase): sample-and-hold.
// held(): whether a device's readings are the held ones (not before its first sample)
bool dataDue(double& next_data) {
  double period = real.timing(real.data_period_ms);
  if (period <= 0) return true;
  if (next_data < 0) { next_data = now_ms + device_rng.uniform(0, period); return true; }
  if (now_ms < next_data) return false;
  while (next_data <= now_ms) next_data += period;
  return true;
}
bool held(double next_data) { return next_data >= 0 && real.timing(real.data_period_ms) > 0; }

void sampleDevices() {
  for (auto& entry : motors()) {
    MotorState& m = entry.second;
    if (dataDue(m.next_data)) { m.seen_deg = m.raw_deg; m.seen_rpm = m.rpm; }
  }
  for (auto& entry : trackers()) {
    TrackerState& t = entry.second;
    if (dataDue(t.next_data)) { t.seen_deg = t.deg; t.seen_rpm = t.rpm; }
  }
  for (auto& entry : imus()) {
    ImuState& imu = entry.second;
    if (dataDue(imu.next_data)) { imu.seen_deg = true_heading * 180.0 / PI; imu.seen_rate = turn_rate * 180.0 / PI; }
  }
}

// Tire grip on the tile under a field point
double tileGrip(double x, double y) {
  int i = std::clamp((int)std::floor((x + 72) / 24), 0, 5), j = std::clamp((int)std::floor((y + 72) / 24), 0, 5);
  return tile_grip[i][j];
}

void sideCommand(const std::vector<int32_t>& ports, int& mode, double& volts);

// Drive motors take a new command every command_period_ms (each side on its own phase); until then they keep the last
std::map<int32_t, MotorState> drive_taken;  // Each drive motor's command as it last took it (detail 1+)
void takeDriveCommands() {
  double period = real.timing(real.command_period_ms);
  for (int s = 0; s < 2; s++) {
    if (period > 0 && now_ms < next_command[s]) continue;
    const std::vector<int32_t>& ports = s == 0 ? robot.left_ports : robot.right_ports;
    sideCommand(ports, side_mode[s], side_volts[s]);
    side_volts[s] *= side_gain[s];
    for (int32_t p : ports) drive_taken[p] = motors()[p];
    if (period > 0) while (next_command[s] <= now_ms) next_command[s] += period;
  }
}

// Detail 1+: each side's motors turn its wheels through the gears (the wheels are bodies, gripping the tiles
// themselves). Every motor on its own command, the V5 motor model (v5Torque); the gear train passes
// drive.gear_efficiency of it, and a braking motor, back-driven, takes its drag through the same gears; the train drags
// with speed (DRIVE_DRAG). Dry drag on the axles: each motor's breakaway (MOTOR_DRAG_DRY), the shafts in their bearings
// (drive.bearing_drag) and the tires rolling (drive.rolling_resistance), of the weight on them. Motor degrees per wheel
// radian
double drive_ratio = 1;
void wheelDrive3d() {
  takeDriveCommands();
  double efficiency = robot.body.gear_efficiency;
  for (int s = 0; s < 2; s++) {
    const std::vector<int32_t>& ports = s == 0 ? robot.left_ports : robot.right_ports;
    if (ports.empty()) continue;
    double pos = p3::sideWheelAngle(s) * 180 / PI * drive_ratio, vel = p3::sideWheelRate(s) * 180 / PI * drive_ratio;
    double free_rpm = motors()[ports[0]].free_rpm, stall = stallNm(11, free_rpm), driving = 0, dragging = 0;
    for (int32_t p : ports) {
      MotorState taken = drive_taken.count(p) ? drive_taken[p] : motors()[p];
      double torque = motorTorqueFraction(taken, pos, vel, stall) * stall * drive_ratio;
      // Back-driven (it takes power from the wheels): what it takes, over the efficiency
      if (torque * vel < 0) dragging += torque / efficiency;
      else driving += torque;
      MotorState& m = motors()[p];
      m.applied_v = taken.applied_v;
      m.current_a = taken.current_a;
      m.torque_nm = taken.torque_nm;
    }
    double speed = vel / (free_rpm * 6.0);  // The motors' speed, of rated
    double train = -(double)ports.size() * DRIVE_DRAG * V5_T0 / V5_W0 * speed * stall * drive_ratio;
    double torque = driving * efficiency * side_gain[s] * (1 + gauss(real.error(real.accel_noise))) + dragging + train;
    double weight = p3::robotMassKg() / 2 * 9.81, radius = robot.body.wheels[0].diameter / 2 * M_PER_IN;
    double drag = ports.size() * MOTOR_DRAG_DRY * stall * drive_ratio / efficiency +
                  (robot.body.bearing_drag + robot.body.rolling_resistance) * weight * radius;
    p3::driveSide(s, torque, drag);
  }
}

// A tracking wheel's travel as it reads it: its size error and the slip wandering about (a scale error with a 0.5 s
// time constant)
double trackerTravel(int k, double travel, double dt) {
  double sigma = real.error(real.tracker_slip), tau = 0.5;
  if (sigma > 0) tracker_slip[k] += -tracker_slip[k] * dt / tau + tracker_rng.gauss(sigma * std::sqrt(2 * dt / tau));
  return travel * tracker_gain[k] * (1 + tracker_slip[k]);
}

// A distance sensor's reading of what's really inches away: this sensor's error and noise. Out after the delay
void takeDistanceReading(DistanceState& d, double inches) {
  // Nothing in range reads 9999.  Under the sensor's rated 20 mm it still reads (a pin at the back of the claw:
  // 16-18 mm on the robot)
  double millimeters = 9999;
  if (inches * 25.4 <= 2000) {
    inches = inches * d.scale + d.offset_in + gauss(real.error(real.distance_noise) * (0.15 + 0.01 * inches));
    millimeters = std::clamp(inches * 25.4, 0.0, 2000.0);
  }
  d.pending.push_back({now_ms + real.timing(real.distance_delay_ms), millimeters});
}
void releaseDistanceReadings() {
  for (auto& entry : distances()) {
    DistanceState& d = entry.second;
    while (!d.pending.empty() && d.pending.front().first <= now_ms + 1e-9) {
      d.mm = d.pending.front().second;
      d.stamp = (uint32_t)d.pending.front().first;
      d.pending.pop_front();
    }
  }
}

// ============================================================================
// PHYSICS
// ============================================================================
double castRay(double sx, double sy, double bx, double by) {
  double half = world.field_half_in;
  double best = 1e9;
  if (std::fabs(bx) > 1e-9) best = std::min(best, ((bx > 0 ? half : -half) - sx) / bx);
  if (std::fabs(by) > 1e-9) best = std::min(best, ((by > 0 ? half : -half) - sy) / by);
  for (const Circle& c : circles) {
    double fx = sx - c.x, fy = sy - c.y;
    double b = fx * bx + fy * by, cc = fx * fx + fy * fy - c.r * c.r;
    double disc = b * b - cc;
    if (disc < 0) continue;
    double t = -b - std::sqrt(disc);
    if (t > 0 && t < best) best = t;
  }
  for (const Box& b : boxes) {
    double tmin = -1e9, tmax = 1e9;
    if (std::fabs(bx) < 1e-12) { if (sx < b.x0 || sx > b.x1) continue; }
    else { double t1 = (b.x0 - sx) / bx, t2 = (b.x1 - sx) / bx; tmin = std::max(tmin, std::min(t1, t2)); tmax = std::min(tmax, std::max(t1, t2)); }
    if (std::fabs(by) < 1e-12) { if (sy < b.y0 || sy > b.y1) continue; }
    else { double t1 = (b.y0 - sy) / by, t2 = (b.y1 - sy) / by; tmin = std::max(tmin, std::min(t1, t2)); tmax = std::min(tmax, std::max(t1, t2)); }
    if (tmax >= tmin && tmin > 0 && tmin < best) best = tmin;
  }
  return best;
}

// What a drive side is being told to do: volts, brake, or coast
void sideCommand(const std::vector<int32_t>& ports, int& mode, double& volts) {
  double total = 0;
  int driving = 0;
  bool any_coast = false;
  for (int32_t p : ports) {
    MotorState& m = motors()[p];
    if (m.mode == 1) {
      total += m.command;
      driving++;
    } else if (m.mode == 2) {
      // Velocity mode: the motor applies whatever voltage holds that speed
      double target = m.command / 100.0 * m.free_rpm / 60.0 * robot.inches_per_motor_rev;
      total += clampValue(drive_model.kS * (target > 0 ? 1 : (target < 0 ? -1 : 0)) + drive_model.kV * target, -12, 12);
      driving++;
    } else if (m.stop_mode == 0) {
      any_coast = true;
    }
  }
  if (driving > 0) { mode = DRIVE_VOLTS; volts = total / driving; }
  else { mode = any_coast ? DRIVE_COAST : DRIVE_BRAKE; volts = 0; }
}

// One mechanism: its motors against gravity, friction and its stops
void stepMech(Mech& k, double dt) {
  const MechanismModel& model = k.model;
  double drive = 0;
  for (int32_t p : k.ports) drive += motorTorqueFraction(motors()[p], k.pos, k.vel, k.stall);

  // Gravity, in units of one motor's stall torque. WINCH: pulls the spool toward unwinding while the string's
  // taut (either way round); nothing while it's loose and the lift sits on the bottom
  double gravity = 0;
  bool taut = true;
  if (model.kind == MechanismModel::WINCH) {
    taut = std::fabs(k.pos) > model.slack_deg / 2;
    gravity = taut ? (k.pos > 0 ? -model.load : model.load) : 0;
  } else if (model.kind == MechanismModel::ARM) {
    gravity = -model.load * std::cos((k.pos / model.ratio - model.level_angle) * PI / 180.0);
  }
  // Inertia from the time constant: an unloaded mechanism reaches 63% of free speed in time_constant_s.
  // The spool alone (string loose) is lighter
  double motors_n = (double)k.ports.size();
  double inertia = motors_n * model.time_constant_s / k.free_dps * (taut ? 1.0 : 0.3);
  if (taut && !k.taut) k.vel *= 0.3;  // The string snaps taut and jerks the lift up to the spool's speed
  k.taut = taut;

  // Dry friction holds it still against up to `friction` of torque
  double net = drive + gravity;
  double friction = model.friction * motors_n;
  if (std::fabs(k.vel) < 1) {
    if (std::fabs(net) <= friction) { net = 0; k.vel = 0; }
    else net -= net > 0 ? friction : -friction;
  } else {
    net -= k.vel > 0 ? friction : -friction;
  }
  double old_pos = k.pos;
  k.vel += net / inertia * dt;
  k.pos += k.vel * dt;

  // Stops
  if (model.kind == MechanismModel::WINCH) {
    double limit = model.slack_deg / 2 + model.top_deg;
    if (model.top_deg > 0 && std::fabs(k.pos) > limit) { k.pos = k.pos > 0 ? limit : -limit; k.vel = 0; }
  } else if (model.kind == MechanismModel::ARM) {
    double back = model.back_stop * model.ratio;
    if (k.pos < 0) { k.pos = 0; k.vel = std::max(k.vel, 0.0); }
    if (k.pos > back) { k.pos = back; k.vel = std::min(k.vel, 0.0); }
  }

  for (int32_t p : k.ports) {
    MotorState& m = motors()[p];
    m.raw_deg = k.pos;
    m.rpm = k.vel / 6.0;
  }
  if (k.sensor >= 0) {
    TrackerState& t = trackers()[k.sensor];
    t.deg += (k.pos - old_pos) * model.sensor_per_motor;
    t.rpm = k.vel / 6.0 * model.sensor_per_motor;
  }
}

// Pushes the robot's footprint back inside the walls. Each corner that's through a wall is pushed out along the
// wall's normal, the push shared between sliding forward, sliding sideways (harder - the wheels grip) and turning.
// Returns true if it touched a wall
bool resolveWalls(double& x, double& y, double& heading) {
  double hw = robot.has_body ? robot.body.width_in / 2 : robot.robot_size_in / 2;
  double hl = robot.has_body ? robot.body.length_in / 2 : robot.robot_size_in / 2;
  double side = robot.has_body ? robot.body.side_push : 1, turn = robot.has_body ? robot.body.turn_push : 1;
  double inertia = (4 * hw * hw + 4 * hl * hl) / 12.0;  // Per unit mass (in^2)
  double half = world.field_half_in;
  bool touched = false;
  for (int pass = 0; pass < 4; pass++) {
    bool any = false;
    for (int i = -1; i <= 1; i += 2) {
      for (int j = -1; j <= 1; j += 2) {
        double s = std::sin(heading), c = std::cos(heading);
        double rx = i * hw * c + j * hl * s, ry = -i * hw * s + j * hl * c;  // Corner from the center
        double cx = x + rx, cy = y + ry;
        const double walls[4][3] = {{cx - half, -1, 0}, {-half - cx, 1, 0}, {cy - half, 0, -1}, {-half - cy, 0, 1}};
        for (const auto& w : walls) {
          if (w[0] <= 0) continue;
          double nx = w[1], ny = w[2];
          double along = nx * s + ny * c, across = nx * c - ny * s;  // Normal in the robot's frame
          double twist = nx * ry - ny * rx;                           // How turning moves the corner along it
          double push = w[0] / (along * along + across * across * side + twist * twist * turn / inertia);
          double forward = along * push, sideways = across * side * push;
          x += forward * s + sideways * c;
          y += forward * c - sideways * s;
          heading += twist * turn / inertia * push;
          any = true;
        }
      }
    }
    if (!any) break;
    touched = true;
  }
  return touched;
}

// A drive side whose robot didn't go where its wheels pushed (it's against something): the tires grip and the
// motors stall, or - pushed harder than the tires can grip - slip and keep spinning
void coupleToGround(DriveSide& side, const DriveSide& before, int mode, double volts, double ground, double dt) {
  double ground_accel = (ground - before.ground) / dt;
  side.ground = ground;
  if (mode != DRIVE_VOLTS) return;
  const DriveModel& m = drive_model;
  double w = before.wheel;
  double friction = w > 0.05 ? m.kS : (w < -0.05 ? -m.kS : clampValue(volts, -m.kS, m.kS));
  double motor = clampValue((volts - friction - m.kV * w) / m.kA, -m.max_accel, m.max_accel);
  double grip = m.traction_accel;
  double slip = w - ground;
  if (std::fabs(slip) < 0.5) {
    double need = motor - ground_accel;
    if (std::fabs(need) <= grip) { side.wheel = ground; return; }
    side.wheel = w + (motor - (need > 0 ? grip : -grip)) * dt;
    return;
  }
  double next = w + (motor - (slip > 0 ? grip : -grip)) * dt;
  side.wheel = ((next - ground) > 0) != (slip > 0) ? ground : next;  // Grips again once it's back to the ground's speed
}

// What a drive motor reports, from its side's wheel speed
void driveMotorReport(MotorState& m, double wheel_ips) {
  double free_ips = m.free_rpm / 60.0 * robot.inches_per_motor_rev;
  double speed = wheel_ips / free_ips;
  double volts = 0, fraction = 0;
  if (m.mode == 1) volts = m.command;
  else if (m.mode == 2) volts = clampValue(drive_model.kS * (m.command > 0 ? 1 : (m.command < 0 ? -1 : 0)) + drive_model.kV * m.command / 100.0 * free_ips, -12, 12);
  if (m.mode != 0) fraction = volts / 12.0 - speed;
  else if (m.stop_mode != 0) fraction = -speed;
  fraction = clampValue(fraction, -1, 1);
  m.applied_v = volts;
  m.current_a = std::fabs(fraction) * CURRENT_LIMIT_A;
  m.torque_nm = fraction * stallNm(11, m.free_rpm);
}

// ============================================================================
// 3D PHYSICS: the chassis on its tires, the lift's spool and string, the arm, the claw (bodies: physics3d.cpp)
// ============================================================================
// How much grip each side's tires have: its share of the robot's weight on the floor (1 = half the robot, 2 = all of
// it with the other side's wheels in the air; none once it's tipping over) times the tile's grip
void tireGrip(double grip[2]) {
  double x, y, heading, tilt;
  p3::chassisPose(x, y, heading, tilt);
  double upright = clampValue((45.0 - tilt) / 15.0, 0, 1);  // Wheels square on the floor up to 30 degrees, none past 45
  double down[2];
  p3::Vec spot[2];
  for (int s = 0; s < 2; s++) {
    spot[s] = p3::pointPosition({(s == 0 ? -0.5 : 0.5) * robot.track_width_in, 0, 0});
    down[s] = clampValue(1 - spot[s].z / 0.5, 0, 1);  // Off the floor by half an inch: no weight on it
  }
  double total = down[0] + down[1];
  for (int s = 0; s < 2; s++) grip[s] = (total > 0 ? 2 * down[s] / total : 0) * upright * tileGrip(spot[s].x, spot[s].y);
}

// One side's wheels: the motors turn them and the tires push the robot - gripping up to traction_accel of its
// weight (the drive model's best launch) times its share of the grip, then slipping. Sideways, the tires hold the
// robot until they slip too
void driveSide3d(int s, double grip_share, double dt) {
  const DriveModel& m = side_model[s];
  p3::Vec at{(s == 0 ? -0.5 : 0.5) * robot.track_width_in, 0, 0};
  p3::Vec v = p3::pointVelocity(at);
  double half = p3::robotMassKg() / 2, wheel_mass = 0.05 * half;
  double w = sides[s].wheel;
  double accel;  // in/s^2 the motors would turn the wheels by, on their own
  if (side_mode[s] == DRIVE_VOLTS) {
    double friction = w > 0.05 ? m.kS : (w < -0.05 ? -m.kS : clampValue(side_volts[s], -m.kS, m.kS));
    accel = clampValue((side_volts[s] - friction - m.kV * w) / m.kA, -m.max_accel, m.max_accel);
  } else {
    double decel = side_mode[s] == DRIVE_BRAKE ? m.brake_decel : m.coast_decel;
    accel = clampValue(-w / dt, -decel, decel);
  }
  accel *= 1 + gauss(real.error(real.accel_noise));
  double motor_n = half * accel * M_PER_IN;
  double wheel = w * M_PER_IN, ground = v.y * M_PER_IN, sideways = v.x * M_PER_IN, slip = m.tread_slip;
  // The tire force that would make the wheel and the ground move together this step
  double forward_n = ((wheel + dt * motor_n / wheel_mass) * slip - ground) / (dt * (slip / wheel_mass + p3::inverseMassAt(at, {0, 1, 0})));
  double side_n = -sideways / (dt * p3::inverseMassAt(at, {1, 0, 0})) / 2;  // Both sides share stopping a slide
  double grip = half * m.traction_accel * M_PER_IN * grip_share;
  double total = std::hypot(forward_n, side_n);
  if (total > grip) {
    forward_n *= grip / total;
    side_n *= grip / total;
  }
  wheel += dt * (motor_n - forward_n) / wheel_mass;
  sides[s].wheel = wheel / M_PER_IN;
  sides[s].ground = v.y;
  p3::addForce(at, {side_n, forward_n, 0});
}

// The lift's spool: its motors against the string, which holds the carriage up while it's wound tighter than the
// carriage is high (pos past the loose stretch, either way round)
void lift3d(Mech& k, double dt) {
  const MechanismModel& model = k.model;
  double drive = 0;
  for (int32_t p : k.ports) drive += motorTorqueFraction(motors()[p], k.pos, k.vel, k.stall);
  double per_deg = model.sensor_per_motor * model.in_per_sensor_deg;  // Inches of string per motor degree
  bool taut = std::fabs(k.pos) > model.slack_deg / 2;
  double wound = taut ? (std::fabs(k.pos) - model.slack_deg / 2) * per_deg : 0;
  double wound_rate = taut ? (k.pos > 0 ? k.vel : -k.vel) * per_deg : 0;
  double stretch = wound - p3::carriageHeight();
  double tension = stretch > 0 ? std::max(0.0, (ROPE_K * stretch + ROPE_C * (wound_rate - p3::carriageSpeed())) * M_PER_IN) : 0;
  p3::addLiftForce(tension);
  double rope = tension * per_deg * M_PER_IN * 180 / PI / k.stall;  // In one motor's stall torques
  double n = (double)k.ports.size();
  double net = drive - (k.pos > 0 ? rope : -rope);
  double friction = model.friction * n;
  if (std::fabs(k.vel) < 1) {
    if (std::fabs(net) <= friction) { net = 0; k.vel = 0; }
    else net -= net > 0 ? friction : -friction;
  } else {
    net -= k.vel > 0 ? friction : -friction;
  }
  double old_pos = k.pos;
  k.vel += net / (n * 0.02 / k.free_dps) * dt;  // The spool and gears alone: quick
  k.pos += k.vel * dt;
  for (int32_t p : k.ports) { motors()[p].raw_deg = k.pos; motors()[p].rpm = k.vel / 6.0; }
  if (k.sensor >= 0) {
    TrackerState& t = trackers()[k.sensor];
    t.deg += (k.pos - old_pos) * model.sensor_per_motor;
    t.rpm = k.vel / 6.0 * model.sensor_per_motor;
  }
}

// The arm: its motors' torque through the gears onto the hinge (the bodies do gravity, inertia and the stops)
void arm3d(Mech& k) {
  k.pos = p3::armAngleDeg() * k.model.ratio;
  k.vel = p3::armRateDps() * k.model.ratio;
  double drive = 0;
  for (int32_t p : k.ports) drive += motorTorqueFraction(motors()[p], k.pos, k.vel, k.stall);
  double n = (double)k.ports.size();
  p3::addArmTorque(drive * k.stall * k.model.ratio);
  p3::setArmFriction(k.model.friction * n * k.stall * k.model.ratio);
  for (int32_t p : k.ports) { motors()[p].raw_deg = k.pos; motors()[p].rpm = k.vel / 6.0; }
}

// The toggler: its motor's torque through the chains onto the rotors' hinge (the bodies do their inertia and whatever
// the flaps hit - a field toggle). Turned on and on, its motor's position counts every turn
void toggler3d(Mech& k) {
  k.pos = p3::togglerAngleDeg() * k.model.ratio;
  k.vel = p3::togglerRateDps() * k.model.ratio;
  double drive = 0;
  for (int32_t p : k.ports) drive += motorTorqueFraction(motors()[p], k.pos, k.vel, k.stall);
  double n = (double)k.ports.size();
  p3::addTogglerTorque(drive * k.stall * k.model.ratio);
  // Its train's drag, and the coasting motors' own breakaway (their windings open: no other drag)
  p3::setTogglerFriction((k.model.friction * n + MOTOR_DRAG_DRY * k.model.idle_motors) * k.stall * k.model.ratio);
  for (int32_t p : k.ports) { motors()[p].raw_deg = k.pos; motors()[p].rpm = k.vel / 6.0; }
}

void physicsStep3d(double dt) {
  for (auto& entry : motors()) {
    MotorState& m = entry.second;
    if (m.drive || m.mech >= 0) continue;
    double target = m.mode == 1 ? m.command / 12.0 * m.free_rpm : (m.mode == 2 ? m.command / 100.0 * m.free_rpm : 0);
    double tau = (m.mode == 0 && m.stop_mode == 0) ? 0.4 : 0.05;
    m.rpm += (target - m.rpm) * (1 - std::exp(-dt / tau));
    m.raw_deg += m.rpm * 6.0 * dt;
    m.applied_v = m.mode == 1 ? m.command : (m.mode == 2 ? m.command * 0.12 : 0);
    m.current_a = std::fabs(m.applied_v / 12.0 - m.rpm / m.free_rpm) * CURRENT_LIMIT_A;
  }
  for (Mech& k : mechs) {
    if (k.model.kind == MechanismModel::WINCH && p3::hasLift()) lift3d(k, dt);
    else if (k.model.kind == MechanismModel::ARM && p3::hasArm()) arm3d(k);
    else if (k.model.kind == MechanismModel::ROTOR && p3::hasToggler()) toggler3d(k);
    else stepMech(k, dt);
  }
  // Pistons: each valve change takes the valve and cylinder a moment, longer as the air runs down, and uses some air
  for (int p = 1; p <= 8; p++) {
    if (adi_out[p] != adi_valve[p]) {
      adi_valve[p] = adi_out[p];
      air_psi = std::max(20.0, air_psi - real.timing(real.air_drop_psi));
      double delay = real.timing(real.piston_ms) * std::sqrt(100 / air_psi) + piston_rng.gauss(real.error(real.piston_spread_ms));
      adi_due[p] = now_ms + std::max(0.0, delay);
    }
    if (adi_due[p] >= 0 && now_ms >= adi_due[p]) {
      adi_acted[p] = adi_valve[p];
      adi_due[p] = -1;
    }
  }
  // The claw grabs when it closes, lets go when it opens
  const ClawModel& claw = robot.body.claw;
  if (claw.grip_port) {
    bool closed = adi_acted[claw.grip_port - 'A' + 1] != claw.open_value;
    if (closed != claw_closed) p3::setClawClosed(closed, std::sqrt(100 / air_psi));
    claw_closed = closed;
  }
  if (claw.tilt_port) p3::setClawTilt(adi_acted[claw.tilt_port - 'A' + 1] ? claw.tilt_on_deg : claw.tilt_off_deg);
  bool wheels = p3::hasWheels();
  if (wheels) {
    wheelDrive3d();
  } else {
    takeDriveCommands();
    double grip[2];
    tireGrip(grip);
    driveSide3d(0, grip[0], dt);
    driveSide3d(1, grip[1], dt);
  }

  p3::step(dt);

  double x, y, heading, tilt;
  p3::chassisPose(x, y, heading, tilt);
  true_x = x;
  true_y = y;
  true_heading = heading;
  turn_rate = p3::turnRate();
  touching = p3::touchingWall();
  if (touching) contact_ms += dt * 1000.0;
  if (tilt > 45 && tipped_at < 0 && recording) tipped_at = (now_ms - record_start) / 1000.0;

  // Drive encoders measure the wheels
  for (int s = 0; s < 2; s++) {
    for (int32_t p : (s == 0 ? robot.left_ports : robot.right_ports)) {
      MotorState& m = motors()[p];
      if (wheels) {
        m.raw_deg = p3::sideWheelAngle(s) * 180 / PI * drive_ratio;
        m.rpm = p3::sideWheelRate(s) * 30 / PI * drive_ratio;
        continue;
      }
      m.rpm = sides[s].wheel / robot.inches_per_motor_rev * 60.0;
      m.raw_deg += m.rpm * 6.0 * dt;
      driveMotorReport(m, sides[s].wheel);
    }
    if (!wheels) p3::rollDrawnWheels(s, sides[s].wheel * dt);
  }
  if (wheels) {
    // Tracking wheels on their pods: what they really rolled (slipping, scrubbing, bouncing as it happens), read
    // through the code's idea of their size
    int pod = 0;
    auto track = [&](int32_t port, int k, double diameter) {
      if (port < 0) return;
      double travel = p3::podTravelIn(pod++) * tracker_gain[k];
      TrackerState& t = trackers()[port];
      t.deg += travel / (PI * diameter) * 360.0;
      t.rpm = travel / dt / (PI * diameter) * 60.0;
    };
    track(robot.vertical_tracker_port, 0, robot.vertical_diameter_in);
    track(robot.horizontal_tracker_port, 1, robot.horizontal_diameter_in);
  }
  // Tracking wheels measure how far the robot really moved where they're mounted: from where that spot is, not
  // its velocity (pushing into a wall leaves velocity into it that the contacts then undo)
  int drawn_pod = 0;
  auto track = [&](int32_t port, p3::Vec spot, bool forward, double diameter, p3::Vec& last, bool& primed) {
    if (port < 0 || wheels) return;
    p3::Vec now = p3::pointPosition(spot);
    p3::Vec moved = p3::intoRobotFrame({now.x - last.x, now.y - last.y, now.z - last.z});
    p3::rollDrawnTracker(drawn_pod++, primed ? (forward ? moved.y : moved.x) : 0);
    double travel = trackerTravel(forward ? 0 : 1, primed ? (forward ? moved.y : moved.x) : 0, dt);
    last = now;
    primed = true;
    TrackerState& t = trackers()[port];
    t.deg += travel / (PI * diameter) * 360.0;
    t.rpm = travel / dt / (PI * diameter) * 60.0;
  };
  track(robot.vertical_tracker_port, {robot.vertical_offset_in, 0, 0}, true, robot.vertical_diameter_in, tracker_last[0], tracker_primed[0]);
  track(robot.horizontal_tracker_port, {0, -robot.horizontal_offset_in, 0}, false, robot.horizontal_diameter_in, tracker_last[1],
        tracker_primed[1]);
  for (auto& entry : imus()) entry.second.drift += imu_drift_dps * dt;

  // Distance sensors: a new reading about every 33 msec, off whatever's really there (walls, goals, pins...)
  for (auto& entry : distances()) {
    DistanceState& d = entry.second;
    if (!d.mounted || now_ms < d.next_sample) continue;
    d.next_sample = now_ms + 33;
    double inches = entry.first == claw.sensor_port - 1 ? p3::clawRangeIn(80)
                                                        : p3::rayFromRobot({d.mount.x, d.mount.y, robot.body.sensor_height_in}, d.mount.angle_deg, 80);
    takeDistanceReading(d, inches);
  }
  releaseDistanceReadings();
}

void physicsStep(double dt) {
  if (world3d) {
    physicsStep3d(dt);
    return;
  }
  // Mechanisms with a body model; other mechanism motors: speed follows the command quickly, position integrates
  for (Mech& k : mechs) stepMech(k, dt);
  for (auto& entry : motors()) {
    MotorState& m = entry.second;
    if (m.drive || m.mech >= 0) continue;
    double target = m.mode == 1 ? m.command / 12.0 * m.free_rpm : (m.mode == 2 ? m.command / 100.0 * m.free_rpm : 0);
    double tau = (m.mode == 0 && m.stop_mode == 0) ? 0.4 : 0.05;
    m.rpm += (target - m.rpm) * (1 - std::exp(-dt / tau));
    m.raw_deg += m.rpm * 6.0 * dt;
    m.applied_v = m.mode == 1 ? m.command : (m.mode == 2 ? m.command * 0.12 : 0);
    m.current_a = std::fabs(m.applied_v / 12.0 - m.rpm / m.free_rpm) * CURRENT_LIMIT_A;
  }

  // Drive: friction, motor lag and current limit, wheel slip, scrub and skid (drive-model.h)
  double v = 0, w = 0, lateral = 0;
  if (corner_ports.size() == 4) {
    // Holonomic drive: each corner wheel follows its motor, and together they move the robot
    // forward, sideways and around (driveHolonomic()'s mix, run backward)
    for (int c = 0; c < 4; c++) {
      int mode = DRIVE_BRAKE;
      double volts = 0;
      sideCommand({corner_ports[c]}, mode, volts);
      stepDriveSide(drive_model, corner_sides[c], mode, volts, dt);
    }
    const DriveSide* s = corner_sides;
    v = (s[0].ground + s[1].ground + s[2].ground + s[3].ground) / 4.0 * drive_model.tread_slip;
    lateral = (s[0].ground - s[1].ground - s[2].ground + s[3].ground) / 4.0 * strafe_ratio * drive_model.tread_slip;
    w = (s[0].ground - s[1].ground + s[2].ground - s[3].ground) / 2.0 / robot.track_width_in * drive_model.turn_scrub;
  } else {
    takeDriveCommands();
    for (int s = 0; s < 2; s++) {
      side_before[s] = sides[s];
      stepDriveSide(side_model[s], sides[s], side_mode[s], side_volts[s], dt);
    }
    driveMotion(drive_model, sides[0], sides[1], robot.track_width_in, v, w, lateral);
  }
  v *= 1 + gauss(real.error(real.accel_noise));
  w *= 1 + gauss(real.error(real.accel_noise));
  if (strafe_port >= 0) {
    // H-drive: the strafe wheel pushes the robot sideways
    int mode = DRIVE_BRAKE;
    double volts = 0;
    sideCommand({strafe_port}, mode, volts);
    stepDriveSide(drive_model, strafe_side, mode, volts, dt);
    lateral += strafe_side.ground * strafe_ratio * drive_model.tread_slip;
  }
  if (corner_ports.size() == 4 || strafe_port >= 0) lateral *= 1 + gauss(real.error(real.accel_noise));
  double avg = true_heading + w * dt / 2.0;
  double dx = (v * std::sin(avg) + lateral * std::cos(avg)) * dt;
  double dy = (v * std::cos(avg) - lateral * std::sin(avg)) * dt;

  // Walls: the footprint can't go through them. Wheels pushing into one stall, or slip if pushed hard enough
  double new_x = true_x + dx, new_y = true_y + dy, new_heading = true_heading + w * dt;
  touching = resolveWalls(new_x, new_y, new_heading);
  if (touching) contact_ms += dt * 1000.0;
  dx = new_x - true_x;
  dy = new_y - true_y;
  double delta_heading = new_heading - true_heading;
  true_x = new_x;
  true_y = new_y;
  true_heading = new_heading;
  turn_rate = delta_heading / dt;
  if (touching && corner_ports.size() != 4 && strafe_port < 0) {
    // What each side's ground speed really was (driveMotion() run backward)
    double mid = true_heading - delta_heading / 2;
    double forward = (dx * std::sin(mid) + dy * std::cos(mid)) / dt / drive_model.tread_slip;
    double spin = turn_rate * robot.track_width_in / 2 / drive_model.turn_scrub;
    coupleToGround(sides[0], side_before[0], side_mode[0], side_volts[0], forward + spin, dt);
    coupleToGround(sides[1], side_before[1], side_mode[1], side_volts[1], forward - spin, dt);
  }

  // Drive encoders measure the wheels, not the robot
  if (corner_ports.size() == 4) {
    for (int c = 0; c < 4; c++) {
      MotorState& m = motors()[corner_ports[c]];
      m.rpm = corner_sides[c].wheel / robot.inches_per_motor_rev * 60.0;
      m.raw_deg += m.rpm * 6.0 * dt;
    }
  } else {
    for (int s = 0; s < 2; s++) {
      for (int32_t p : (s == 0 ? robot.left_ports : robot.right_ports)) {
        MotorState& m = motors()[p];
        m.rpm = sides[s].wheel / robot.inches_per_motor_rev * 60.0;
        m.raw_deg += m.rpm * 6.0 * dt;
        driveMotorReport(m, sides[s].wheel);
      }
    }
  }
  if (strafe_port >= 0) {
    MotorState& m = motors()[strafe_port];
    m.rpm = strafe_side.wheel / robot.inches_per_motor_rev * 60.0;
    m.raw_deg += m.rpm * 6.0 * dt;
  }

  // Tracking wheels measure the robot's real motion at their mounting spots
  double forward_moved = dx * std::sin(avg) + dy * std::cos(avg);
  double sideways_moved = dx * std::cos(avg) - dy * std::sin(avg);
  if (robot.vertical_tracker_port >= 0) {
    TrackerState& t = trackers()[robot.vertical_tracker_port];
    double travel = trackerTravel(0, forward_moved - robot.vertical_offset_in * delta_heading, dt);
    t.deg += travel / (PI * robot.vertical_diameter_in) * 360.0;
    t.rpm = travel / dt / (PI * robot.vertical_diameter_in) * 60.0;
  }
  if (robot.horizontal_tracker_port >= 0) {
    TrackerState& t = trackers()[robot.horizontal_tracker_port];
    double travel = trackerTravel(1, sideways_moved - robot.horizontal_offset_in * delta_heading, dt);
    t.deg += travel / (PI * robot.horizontal_diameter_in) * 360.0;
    t.rpm = travel / dt / (PI * robot.horizontal_diameter_in) * 60.0;
  }

  // IMU drift
  for (auto& entry : imus()) entry.second.drift += imu_drift_dps * dt;

  // Distance sensors: a new reading about every 33 msec, out distance_delay_ms later
  for (auto& entry : distances()) {
    DistanceState& d = entry.second;
    if (!d.mounted || now_ms < d.next_sample) continue;
    d.next_sample = now_ms + 33;
    double ox = d.mount.x * std::cos(true_heading) + d.mount.y * std::sin(true_heading);
    double oy = -d.mount.x * std::sin(true_heading) + d.mount.y * std::cos(true_heading);
    double beam = true_heading + d.mount.angle_deg * PI / 180.0;
    takeDistanceReading(d, castRay(true_x + ox, true_y + oy, std::sin(beam), std::cos(beam)));
  }
  releaseDistanceReadings();
}

// ============================================================================
// RECORDING AND OUTPUT
// ============================================================================
double sideVolts(const std::vector<int32_t>& ports) {
  double total = 0;
  for (int32_t p : ports) {
    MotorState& m = motors()[p];
    total += m.mode == 1 ? m.command : (m.mode == 2 ? m.command * 0.12 : 0);
  }
  return ports.empty() ? 0 : total / ports.size();
}

// After the code sets its pose (setPose), decide what its coordinates mean: if the new pose
// matches where the robot really is, it's using field coordinates; otherwise it just made
// the robot's current spot its new origin.
void resolveFrame(double raw_x, double raw_y, double raw_h) {
  double true_h = true_heading * 180.0 / PI;
  if (std::hypot(raw_x - true_x, raw_y - true_y) < 6 && std::fabs(std::remainder(raw_h - true_h, 360.0)) < 10) {
    frame_turn_deg = 0;
    frame_x = 0;
    frame_y = 0;
  } else {
    frame_turn_deg = true_h - raw_h;
    double turn = frame_turn_deg * PI / 180.0;
    frame_x = true_x - (raw_x * std::cos(turn) + raw_y * std::sin(turn));
    frame_y = true_y - (-raw_x * std::sin(turn) + raw_y * std::cos(turn));
  }
  frame_pending = false;
}

Sample takeSample() {
  Sample s{};
  s.t = (now_ms - record_start) / 1000.0;
  s.tx = true_x;
  s.ty = true_y;
  s.th = true_heading * 180.0 / PI;
  s.raw_x = belief.x ? *belief.x : 0;
  s.raw_y = belief.y ? *belief.y : 0;
  s.raw_h = belief.heading ? belief.heading() : 0;
  if (frame_pending) resolveFrame(s.raw_x, s.raw_y, s.raw_h);
  double turn = frame_turn_deg * PI / 180.0;
  s.bx = frame_x + s.raw_x * std::cos(turn) + s.raw_y * std::sin(turn);
  s.by = frame_y - s.raw_x * std::sin(turn) + s.raw_y * std::cos(turn);
  s.bh = s.raw_h + frame_turn_deg;
  s.moving = belief.motion_running ? *belief.motion_running : false;
  s.mcl = belief.mcl_running ? *belief.mcl_running : false;
  double mcl_raw_x = belief.mcl_x ? *belief.mcl_x : 0, mcl_raw_y = belief.mcl_y ? *belief.mcl_y : 0;
  s.mx = frame_x + mcl_raw_x * std::cos(turn) + mcl_raw_y * std::sin(turn);
  s.my = frame_y - mcl_raw_x * std::sin(turn) + mcl_raw_y * std::cos(turn);
  s.lv = sideVolts(robot.left_ports);
  s.rv = sideVolts(robot.right_ports);
  s.lift = -1;
  s.arm = -1;
  for (const Mech& k : mechs)
    if (k.model.kind != MechanismModel::ROTOR) (k.model.kind == MechanismModel::WINCH ? s.lift : s.arm) = k.height();
  if (world3d && p3::hasLift()) s.lift = p3::carriageHeight() / (robot.body.lift.sensor_per_motor * robot.body.lift.in_per_sensor_deg);
  if (world3d && p3::hasArm()) s.arm = p3::armAngleDeg();
  s.touch = touching;
  return s;
}

void recordSample() { samples.push_back(takeSample()); }

std::string fmt(double value) { char buf[32]; std::snprintf(buf, sizeof(buf), "%.2f", value); return buf; }

std::string readFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return "";
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

std::string base64(const std::string& data) {
  static const char* table = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve((data.size() + 2) / 3 * 4);
  for (size_t i = 0; i < data.size(); i += 3) {
    uint32_t n = (uint8_t)data[i] << 16;
    if (i + 1 < data.size()) n |= (uint8_t)data[i + 1] << 8;
    if (i + 2 < data.size()) n |= (uint8_t)data[i + 2];
    out += table[(n >> 18) & 63];
    out += table[(n >> 12) & 63];
    out += i + 1 < data.size() ? table[(n >> 6) & 63] : '=';
    out += i + 2 < data.size() ? table[n & 63] : '=';
  }
  return out;
}

void replaceOnce(std::string& text, const std::string& marker, const std::string& with) {
  size_t at = text.find(marker);
  if (at != std::string::npos) text.replace(at, marker.size(), with);
}

void advanceTo(double target_ms) {
  while (now_ms < target_ms - 1e-9) {
    double step = std::min(1.0, target_ms - now_ms);
    physicsStep(step / 1000.0);
    now_ms += step;
    sampleDevices();
    progress++;
    if (live_step) { live_step(); continue; }
    if (recording && now_ms >= next_record) {
      recordSample();
      next_record += 10;
    }
    if (recording && world3d && now_ms >= next_frame) {
      p3::recordFrame((now_ms - record_start) / 1000.0);
      next_frame += 1000.0 / 30;
    }
    if (recording && now_ms - record_start >= world.time_limit_s * 1000.0) finishRun("time limit");
  }
}

// ============================================================================
// SCHEDULER
// ============================================================================
SimThread* pickNext() {
  SimThread* best = nullptr;
  for (SimThread* t : threadList()) {
    if (t->finished) continue;
    if (!best || t->wake < best->wake || (t->wake == best->wake && t->ticket < best->ticket)) best = t;
  }
  return best;
}

// Hand control to the next thread. Called with the lock held by the thread giving up control.
void switchFrom(std::unique_lock<std::mutex>& lk, SimThread* me) {
  SimThread* next = pickNext();
  if (!next) finishRun("every thread ended");
  if (next->wake > now_ms) advanceTo(next->wake);
  current = next;
  progress++;
  if (next == me) return;
  next->cv.notify_one();
  if (me->finished) return;
  me->cv.wait(lk, [me] { return current == me; });
}

void watchdog() {
  long last = progress.load();
  int stuck_seconds = 0;
  while (true) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    long now_progress = progress.load();
    stuck_seconds = now_progress == last ? stuck_seconds + 1 : 0;
    last = now_progress;
    if (stuck_seconds >= 8) {
      std::fprintf(stderr, "\nThe simulation is stuck at %.2f s: some code is looping without calling wait().\n"
                           "On the real robot this would freeze other tasks too. Add a wait(10, msec) inside the loop.\n",
                   now_ms / 1000.0);
      std::_Exit(2);
    }
  }
}

}  // namespace

// ============================================================================
// ENGINE HOOKS USED BY THE FAKE VEX CLASSES
// ============================================================================
double nowMs() { return now_ms; }

int32_t currentThreadId() { return current ? current->id : 0; }

void sleepMs(double ms) {
  if (!current) return;
  std::unique_lock<std::mutex> lk(sched_lock);
  SimThread* me = current;
  me->wake = now_ms + std::max(ms, 0.0);
  me->ticket = next_ticket++;
  switchFrom(lk, me);
  if (me->interrupted) throw Interrupted();
}

int32_t spawnThread(std::function<void()> body) {
  std::unique_lock<std::mutex> lk(sched_lock);
  SimThread* t = new SimThread();
  t->id = next_thread_id++;
  t->wake = now_ms;
  t->ticket = next_ticket++;
  t->body = std::move(body);
  threadList().push_back(t);
  std::thread([t] {
    {
      std::unique_lock<std::mutex> start(sched_lock);
      t->cv.wait(start, [t] { return current == t; });
    }
    try {
      if (!t->interrupted) t->body();
    } catch (Interrupted&) {
    }
    std::unique_lock<std::mutex> end(sched_lock);
    t->finished = true;
    switchFrom(end, t);
  }).detach();
  return t->id;
}

void interruptThread(int32_t id) {
  for (SimThread* t : threadList()) {
    if (t->id == id && !t->finished) {
      t->interrupted = true;
      t->wake = now_ms;  // Run it soon so it can stop
      t->ticket = next_ticket++;
    }
  }
}

bool threadRunning(int32_t id) {
  for (SimThread* t : threadList()) if (t->id == id) return !t->finished;
  return false;
}

void motorRegister(int32_t port, double free_rpm) { if (free_rpm > 0) motors()[port].free_rpm = free_rpm; }
// A 0 V command stops the motor with its brake mode, like the real motor (move(0) holds with HOLD)
void motorVoltage(int32_t port, double volts) {
  MotorState& m = motors()[port];
  if (volts == 0) { enterStop(m, m.stopping); return; }
  m.mode = 1;
  m.holding = false;
  m.command = std::max(-12.0, std::min(12.0, volts));
}
void motorPercent(int32_t port, double percent) { MotorState& m = motors()[port]; m.mode = 2; m.holding = false; m.command = std::max(-100.0, std::min(100.0, percent)); }
void motorStop(int32_t port, int brake_mode) { MotorState& m = motors()[port]; enterStop(m, brake_mode < 0 ? m.stopping : brake_mode); }
void motorSetStopping(int32_t port, int brake_mode) {
  MotorState& m = motors()[port];
  m.stopping = brake_mode;
  if (m.mode == 0) enterStop(m, brake_mode);  // A stopped motor switches to the new brake mode
}
void motorSetVelocity(int32_t port, double percent) { motors()[port].velocity_setting = percent; }
double motorVelocitySetting(int32_t port) { return motors()[port].velocity_setting; }
double motorPositionDeg(int32_t port) { MotorState& m = motors()[port]; return (held(m.next_data) ? m.seen_deg : m.raw_deg) - m.zero_deg; }
void motorSetPositionDeg(int32_t port, double deg) { MotorState& m = motors()[port]; m.zero_deg = (held(m.next_data) ? m.seen_deg : m.raw_deg) - deg; }
double motorRpm(int32_t port) { MotorState& m = motors()[port]; return held(m.next_data) ? m.seen_rpm : m.rpm; }
double motorFreeRpm(int32_t port) { return motors()[port].free_rpm; }
double motorCurrentMa(int32_t port) { return motors()[port].current_a * 1000.0; }
double motorAppliedMv(int32_t port) { return motors()[port].applied_v * 1000.0; }
double motorTorqueNm(int32_t port) { return motors()[port].torque_nm; }

double imuRotationDeg(int32_t port) {
  ImuState& imu = imuAt(port);
  if (imu.calibrate_until > now_ms) return 0;
  double heading = held(imu.next_data) ? imu.seen_deg : true_heading * 180.0 / PI;
  return (heading - imu.zero_true_deg) * imu_scale_error + imu.drift + imu.offset;
}
void imuSetRotationDeg(int32_t port, double deg) {
  ImuState& imu = imuAt(port);
  imu.offset += deg - imuRotationDeg(port);
  frame_pending = true;  // The code set its own heading (e.g. setPose); check what its coordinates mean
}
void imuCalibrate(int32_t port) {
  ImuState& imu = imuAt(port);
  imu.zero_true_deg = true_heading * 180.0 / PI;
  imu.offset = 0;
  imu.drift = 0;
  imu.calibrate_until = now_ms + 1000;
}
bool imuCalibrating(int32_t port) { return imuAt(port).calibrate_until > now_ms; }
double imuRateDps(int32_t port) { ImuState& imu = imuAt(port); return held(imu.next_data) ? imu.seen_rate : turn_rate * 180.0 / PI; }

double rotationSensorDeg(int32_t port) { TrackerState& t = trackers()[port]; return held(t.next_data) ? t.seen_deg : t.deg; }
void rotationSensorSetDeg(int32_t port, double deg) {
  TrackerState& t = trackers()[port];
  double change = deg - rotationSensorDeg(port);
  t.deg += change;
  t.seen_deg += change;
}
double rotationSensorRpm(int32_t port) { TrackerState& t = trackers()[port]; return held(t.next_data) ? t.seen_rpm : t.rpm; }

void adiWrite(int32_t port, bool value) { if (port >= 1 && port <= 8) adi_out[port] = value; }
double distanceMm(int32_t port) { auto it = distances().find(port); return it == distances().end() ? 9999 : it->second.mm; }
uint32_t distanceTimestamp(int32_t port) { auto it = distances().find(port); return it == distances().end() ? 0 : it->second.stamp; }

bool competitionEnabled() { return comp_enabled; }
bool competitionAutonomous() { return comp_auton; }

// ============================================================================
// RUNNER SIDE
// ============================================================================
void adoptMainThread() {
  SimThread* t = new SimThread();
  t->id = 0;
  threadList().push_back(t);
  current = t;
  std::thread(watchdog).detach();
}

void setup(const RobotSetup& robot_setup, const WorldSetup& world_setup, const BeliefSource& belief_source) {
  robot = robot_setup;
  world = world_setup;
  belief = belief_source;
  real = world.realism;
  world.realistic = real.on();
  unsigned seed = world.seed;
  noise_rng = RandomStream(seed, "noise");
  tracker_rng = RandomStream(seed, "tracker slip");
  device_rng = RandomStream(seed, "device timing");
  piston_rng = RandomStream(seed, "pistons");
  // Where the drive team really sets the robot down as the match starts (startRecording); RW believes the planned pose
  {
    RandomStream r(seed, "start");
    start_dx = r.gauss(real.error(real.start_in));
    start_dy = r.gauss(real.error(real.start_in));
    start_dh = r.gauss(real.error(real.start_deg)) * PI / 180.0;
  }
  true_x = world.start_x;
  true_y = world.start_y;
  true_heading = world.start_heading_deg * PI / 180.0;
  // Until the code sets its own pose, RW's numbers are relative to where the robot started
  frame_turn_deg = world.start_heading_deg;
  frame_x = world.start_x;
  frame_y = world.start_y;
  for (int32_t p : robot.left_ports) motors()[p].drive = true;
  for (int32_t p : robot.right_ports) motors()[p].drive = true;
  drive_model = robot.drive;
  if (!robot.drive_from_profile) {
    // Default drive from the motor cartridge and wheels: about 92% of free speed at 12 V
    double free_rpm = robot.left_ports.empty() ? 600 : motors()[robot.left_ports[0]].free_rpm;
    double free_ips = free_rpm / 60.0 * robot.inches_per_motor_rev;
    drive_model.kV = (12 - drive_model.kS) / (0.92 * free_ips);
    drive_model.kA = drive_model.kV * 0.13;
  }
  if (!world.realistic) {
    // Ideal robot: no slip, scrub or skid. The 3D world keeps the tires' grip limit: it's what stops the robot (no
    // limit pushed it with any force it took to grip - a robot that brushed a wall got flung)
    drive_model.tread_slip = 1;
    drive_model.turn_scrub = 1;
    drive_model.lateral_skid = 0;
    if (!robot.use_3d) drive_model.traction_accel = 1e9;
  }
  // This run's drive: each side's power and friction, this field's grip and each tile's
  {
    RandomStream r(seed, "drive");
    drive_model.traction_accel *= std::max(0.5, 1 + r.gauss(real.error(real.traction)));
    for (int s = 0; s < 2; s++) {
      side_model[s] = drive_model;
      side_gain[s] = 1 + r.gauss(real.error(real.drive_gain));
      side_model[s].kS *= std::max(0.0, 1 + r.gauss(real.error(real.drive_friction)));
      next_command[s] = r.uniform(0, real.timing(real.command_period_ms));
    }
    for (auto& column : tile_grip)
      for (double& grip : column) grip = std::max(0.5, 1 + r.gauss(real.error(real.tile_friction)));
  }
  {
    RandomStream r(seed, "tracking wheels");
    for (double& gain : tracker_gain) gain = 1 + r.gauss(real.error(real.tracker_scale));
  }
  {
    RandomStream r(seed, "imu");
    imu_scale_error = 1 + real.error(real.imu_scale) + r.gauss(real.error(real.imu_scale_spread));
    imu_drift_dps = r.gauss(real.error(real.imu_drift)) / 60.0;
  }
  {
    RandomStream r(seed, "air");
    air_psi = 100 - r.uniform(0, real.error(real.air_start_psi));
  }
  if (robot.has_body) {
    // Mechanisms: their motors and sensor read 0 where they start, like at power-on
    auto addMech = [](const MechanismModel& model) {
      Mech k;
      k.model = model;
      for (int32_t p : model.ports) k.ports.push_back(std::abs(p) - 1);
      if (model.sensor_port != 0) k.sensor = std::abs(model.sensor_port) - 1;
      if (k.ports.empty()) return;
      double free_rpm = motors()[k.ports[0]].free_rpm;
      k.free_dps = free_rpm * 6.0;
      k.stall = stallNm(model.motor_watts, free_rpm);
      // WINCH: on the bottom with the string just taut. ARM: start_angle from the front stop. ROTOR: where it is
      k.pos = model.kind == MechanismModel::WINCH ? model.slack_deg / 2 + 1e-6
            : model.kind == MechanismModel::ARM ? model.start_angle * model.ratio : 0;
      k.start = k.pos;
      for (int32_t p : k.ports) {
        MotorState& m = motors()[p];
        m.mech = (int)mechs.size();
        m.raw_deg = k.pos;
        m.zero_deg = k.pos;
      }
      mechs.push_back(k);
    };
    if (robot.body.has_lift) addMech(robot.body.lift);
    if (robot.body.has_arm) addMech(robot.body.arm);
    if (robot.body.has_toggler) addMech(robot.body.toggler);
  }
  // Distance sensors, each with its own error this run
  RandomStream distance_rng(seed, "distance sensors");
  auto sensorError = [&](DistanceState& d) {
    d.scale = 1 + real.error(real.distance_scale) + distance_rng.gauss(real.error(real.distance_spread));
    d.offset_in = distance_rng.gauss(real.error(real.distance_offset_mm)) / 25.4;
  };
  for (const DistanceMount& mount : robot.distance_sensors) {
    DistanceState& d = distances()[mount.port];
    d.mount = mount;
    d.mounted = true;
    d.next_sample = (mount.port % 4) * 8;  // Sensors don't all update on the same msec
    sensorError(d);
  }
  if (robot.use_3d) {
    p3::WorldOptions options;
    options.field_half_in = world.field_half_in;
    options.game_objects = world.override_field;
    options.field_turn_deg = robot.body.field_turn_deg;
    options.start_x = world.start_x;
    options.start_y = world.start_y;
    options.start_heading = world.start_heading_deg * PI / 180.0;
    options.seed = world.seed;
    options.realism = real;
    if (robot.vertical_tracker_port >= 0) options.pods.push_back({robot.vertical_offset_in, 0, true, robot.vertical_diameter_in});
    if (robot.horizontal_tracker_port >= 0) options.pods.push_back({0, -robot.horizontal_offset_in, false, robot.horizontal_diameter_in});
    options.field_file = robot.sim_dir + "/field-override.bin";
    std::string error;
    if (!p3::setup(robot.body, options, robot.sim_dir + "/robot-shapes.txt", error)) {
      std::fprintf(stderr, "3D world: %s\n", error.c_str());
      std::exit(1);
    }
    world3d = true;
    // The arm starts where the 3D world put it (its claw may rest on the robot above the front stop): its motors read 0
    // there, like at power-on
    for (Mech& k : mechs) {
      if (k.model.kind != MechanismModel::ARM || !p3::hasArm()) continue;
      k.pos = k.start = p3::armAngleDeg() * k.model.ratio;
      for (int32_t p : k.ports) motors()[p].raw_deg = motors()[p].zero_deg = k.pos;
    }
    if (p3::hasWheels()) {
      // The wheels grip the tiles as hard as the drive model's best launch (traction_accel of the robot's weight)
      p3::setTireGrip(drive_model.traction_accel / 386.09, tileGrip);
      const BodyModel& b = robot.body;
      drive_ratio = b.drive_ratio > 0 ? b.drive_ratio : PI * b.wheels[0].diameter / robot.inches_per_motor_rev;
    }
    if (robot.body.claw.sensor_port > 0) {
      DistanceState& d = distances()[robot.body.claw.sensor_port - 1];
      d.mounted = true;
      d.next_sample = 4;
      sensorError(d);
    }
  }
  if (world.override_field) {
    // Override (2026-27): 9 goals, corner loaders on the red (left) and blue (right) walls,
    // and Cup+Pin stacks along every wall
    circles.push_back({0, 0, 2.8});
    for (int sx = -1; sx <= 1; sx += 2) {
      for (int sy = -1; sy <= 1; sy += 2) {
        circles.push_back({sx * 47.09, sy * 23.55, 2.8});
        circles.push_back({sx * 23.55, sy * 47.09, 2.8});
        boxes.push_back({sx * 68.5 - 2, sy * 58.7 - 2.5, sx * 68.5 + 2, sy * 58.7 + 2.5});
        boxes.push_back({sx * 23.6 - 1.6, sy * 68.7 - 1.6, sx * 23.6 + 1.6, sy * 68.7 + 1.6});
        boxes.push_back({sx * 68.7 - 1.6, sy * 23.6 - 1.6, sx * 68.7 + 1.6, sy * 23.6 + 1.6});
      }
    }
  }
  configured = true;
}

void useHolonomicDrive(const std::vector<int32_t>& ports, double ratio) {
  corner_ports = ports;
  strafe_ratio = ratio;
  for (int32_t p : corner_ports) motors()[p].drive = true;
}

void useStrafeWheel(int32_t port, double ratio) {
  strafe_port = port;
  strafe_ratio = ratio;
  motors()[port].drive = true;
}

void setCompetition(bool enabled, bool autonomous) {
  comp_enabled = enabled;
  comp_auton = autonomous;
}

// The robot meant for the planned start pose, set down at (x, y, heading) instead: kept out of the walls where they
// really are, and against any wall it's planned against (the drive team pushes it up to the wall)
void fitAgainstWalls(double plan_x, double plan_y, double plan_heading, double& x, double& y, double heading) {
  double hw = robot.has_body ? robot.body.width_in / 2 : robot.robot_size_in / 2;
  double hl = robot.has_body ? robot.body.length_in / 2 : robot.robot_size_in / 2;
  // How far the footprint reaches toward each wall (+y, +x, -y, -x): its furthest corner
  auto reach = [&](double cx, double cy, double h, double out[4]) {
    double c = std::cos(h), s = std::sin(h);
    for (int k = 0; k < 4; k++) out[k] = -1e9;
    for (int i = -1; i <= 1; i += 2)
      for (int j = -1; j <= 1; j += 2) {
        double wx = cx + i * hw * c + j * hl * s, wy = cy - i * hw * s + j * hl * c;
        out[0] = std::max(out[0], wy);
        out[1] = std::max(out[1], wx);
        out[2] = std::max(out[2], -wy);
        out[3] = std::max(out[3], -wx);
      }
  };
  double plan[4], now[4];
  reach(plan_x, plan_y, plan_heading, plan);
  reach(x, y, heading, now);
  const double out[4][2] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}};
  for (int k = 0; k < 4; k++) {
    double plan_gap = world.field_half_in - plan[k];                                     // Planned: room to the wall
    double gap = world.field_half_in + (world3d ? p3::wallShift(k) : 0) - now[k];       // Set down: room to where it is
    double push = plan_gap < 0.25 ? gap - plan_gap : std::min(0.0, gap);  // Against it: just as close; else not into it
    x += out[k][0] * push;
    y += out[k][1] * push;
  }
}

void startRecording(const std::string& name, const std::string& viewer, const std::string& output) {
  // The drive team sets the robot on its start pose as the match starts, wherever it got nudged before - give or take
  // how well they line it up
  double plan_heading = world.start_heading_deg * PI / 180.0;
  double x = world.start_x + start_dx, y = world.start_y + start_dy, heading = plan_heading + start_dh;
  fitAgainstWalls(world.start_x, world.start_y, plan_heading, x, y, heading);
  if (world3d) {
    p3::placeRobot(x, y, heading);
    tracker_primed[0] = tracker_primed[1] = false;  // Not a move the tracking wheels see
    double tilt;
    p3::chassisPose(true_x, true_y, true_heading, tilt);  // The IMU reads it from here on
  } else {
    true_x = x;
    true_y = y;
    true_heading = heading;
    for (DriveSide& side : sides) side = DriveSide();
    turn_rate = 0;
  }
  for (auto& entry : imus()) entry.second.seen_deg = true_heading * 180.0 / PI;  // Its held reading is from before the move
  run_name = name;
  viewer_path = viewer;
  output_path = output;
  record_start = now_ms;
  next_record = now_ms;
  recording = true;
  recordSample();
  next_record += 10;
}

// The replay's field and robot (SIM.half to SIM.start) and the 3D world (SIM.world3d), after a comma
void writeSetup(std::ostream& data) {
  data << ",\"half\":" << fmt(world.field_half_in) << ",\"size\":" << fmt(robot.robot_size_in)
       << ",\"width\":" << fmt(robot.has_body ? robot.body.width_in : robot.robot_size_in)
       << ",\"length\":" << fmt(robot.has_body ? robot.body.length_in : robot.robot_size_in)
       << ",\"liftTop\":" << fmt(robot.has_body && robot.body.has_lift ? robot.body.lift.top_deg : 0)
       << ",\"armBack\":" << fmt(robot.has_body && robot.body.has_arm ? robot.body.arm.back_stop : 0)
       << ",\"armLevel\":" << fmt(robot.has_body && robot.body.has_arm ? robot.body.arm.level_angle : 0)
       << ",\"override\":" << (world.override_field ? "true" : "false")
       << ",\"realistic\":" << (world.realistic ? "true" : "false")
       << ",\"start\":[" << fmt(world.start_x) << "," << fmt(world.start_y) << "," << fmt(world.start_heading_deg) << "]";
  if (world3d) {
    std::string glb = robot.body.cad_file.empty() ? "" : readFile(robot.sim_dir + "/" + robot.body.cad_file);
    data << ",\"world3d\":" << p3::json(glb.empty() ? "" : base64(glb));
  }
}

void goLive(void (*after_step)()) { live_step = after_step; }

std::string liveHeader() {
  std::ostringstream data;
  data << "{\"name\":\"Driver control\",\"live\":true";
  writeSetup(data);
  data << ",\"samples\":[]}";
  return data.str();
}

std::string liveState() {
  Sample s = takeSample();
  std::ostringstream data;
  data << "{\"truth\":[" << fmt(s.tx) << "," << fmt(s.ty) << "," << fmt(s.th) << "],\"belief\":[" << fmt(s.bx) << ","
       << fmt(s.by) << "," << fmt(s.bh) << "],\"odom\":[" << fmt(s.raw_x) << "," << fmt(s.raw_y) << "," << fmt(s.raw_h)
       << "],\"volts\":[" << fmt(s.lv) << "," << fmt(s.rv) << "],\"lift\":" << fmt(s.lift) << ",\"arm\":" << fmt(s.arm)
       << ",\"touch\":" << (s.touch ? 1 : 0);
  // Every motor and sensor as the code reads it (ports as on the Brain: the simulator's port + 1)
  data << ",\"motors\":[";
  bool first = true;
  for (auto& entry : motors()) {
    const MotorState& m = entry.second;
    int32_t p = entry.first;
    bool left = std::count(robot.left_ports.begin(), robot.left_ports.end(), p) > 0;
    bool right = std::count(robot.right_ports.begin(), robot.right_ports.end(), p) > 0;
    const char* role = left ? "left drive" : right ? "right drive" : m.mech < 0 ? ""
                     : mechs[m.mech].model.kind == MechanismModel::WINCH ? "lift"
                     : mechs[m.mech].model.kind == MechanismModel::ARM ? "arm" : "toggler";
    data << (first ? "" : ",") << "[" << p + 1 << ",\"" << role << "\"," << fmt(motorAppliedMv(p) / 1000) << ","
         << fmt(motorRpm(p)) << "," << fmt(motorPositionDeg(p)) << "," << fmt(motorCurrentMa(p) / 1000) << "]";
    first = false;
  }
  data << "],\"imu\":[";
  first = true;
  for (auto& entry : imus()) {
    data << (first ? "" : ",") << "[" << entry.first + 1 << "," << fmt(imuRotationDeg(entry.first)) << ","
         << fmt(imuRateDps(entry.first)) << "]";
    first = false;
  }
  data << "],\"rotation\":[";
  first = true;
  for (auto& entry : trackers()) {
    data << (first ? "" : ",") << "[" << entry.first + 1 << "," << fmt(rotationSensorDeg(entry.first)) << ","
         << fmt(rotationSensorRpm(entry.first)) << "]";
    first = false;
  }
  data << "],\"distance\":[";
  first = true;
  for (auto& entry : distances()) {
    if (!entry.second.mounted) continue;
    data << (first ? "" : ",") << "[" << entry.first + 1 << "," << fmt(entry.second.mm) << "]";
    first = false;
  }
  data << "],\"adi\":\"";
  for (int p = 1; p <= 8; p++) data << (adi_out[p] ? '1' : '0');
  data << "\"";
  if (world3d) {
    data << ",\"poses\":[" << p3::livePoses() << "],\"events\":[" << p3::liveEvents() << "],\"toggles\":{";
    first = true;
    for (const auto& toggle : p3::toggleStates()) {
      data << (first ? "" : ",") << "\"" << toggle.first << "\":\"" << toggle.second << "\"";  // "": not set (SC4)
      first = false;
    }
    data << "}";
  }
  data << "}";
  return data.str();
}

[[noreturn]] void finishRun(const std::string& reason) {
  recordSample();
  double duration = samples.empty() ? 0 : samples.back().t;

  // Error between what RW believed and where the robot really was
  double max_error = 0, max_error_t = 0, end_error = 0, end_heading_error = 0;
  for (const Sample& s : samples) {
    double e = std::hypot(s.bx - s.tx, s.by - s.ty);
    if (e > max_error) { max_error = e; max_error_t = s.t; }
  }
  if (!samples.empty()) {
    const Sample& last = samples.back();
    end_error = std::hypot(last.bx - last.tx, last.by - last.ty);
    end_heading_error = std::remainder(last.bh - last.th, 360.0);
  }

  // Replay page: the viewer with this run's data filled in
  std::ostringstream data;
  data << "{\"name\":\"";
  for (char c : run_name) { if (c == '"' || c == '\\') data << '\\'; data << c; }
  data << "\",\"reason\":\"" << reason << "\",\"limit\":" << fmt(world.time_limit_s)
       << ",\"maxError\":" << fmt(max_error) << ",\"maxErrorT\":" << fmt(max_error_t)
       << ",\"endError\":" << fmt(end_error) << ",\"endHeadingError\":" << fmt(end_heading_error);
  writeSetup(data);
  data << ",\"samples\":[";
  for (size_t i = 0; i < samples.size(); i++) {
    const Sample& s = samples[i];
    data << (i ? "," : "") << "[" << fmt(s.t) << "," << fmt(s.tx) << "," << fmt(s.ty) << "," << fmt(s.th) << ","
         << fmt(s.bx) << "," << fmt(s.by) << "," << fmt(s.bh) << "," << (s.moving ? 1 : 0) << ","
         << (s.mcl ? 1 : 0) << "," << fmt(s.mx) << "," << fmt(s.my) << "," << fmt(s.lv) << "," << fmt(s.rv) << ","
         << fmt(s.lift) << "," << fmt(s.arm) << "," << (s.touch ? 1 : 0) << "]";
  }
  data << "]}";

  bool wrote = false;
  std::ifstream in(viewer_path);
  if (in) {
    std::stringstream page;
    page << in.rdbuf();
    std::string html = page.str();
    std::string marker = "/*SIM_DATA*/null";
    size_t at = html.find(marker);
    if (at != std::string::npos) html.replace(at, marker.size(), data.str());
    // three.js, inlined so the replay works offline from a file (browsers won't load modules from file://)
    const std::pair<const char*, const char*> libraries[] = {
        {"__THREE_URL__", "three.module.min.js"}, {"__ORBIT_URL__", "OrbitControls.js"}, {"__GLTF_URL__", "GLTFLoader.js"}};
    for (auto& library : libraries) {
      std::string code = readFile(robot.sim_dir + "/vendor/" + library.second);
      if (!code.empty()) replaceOnce(html, library.first, "data:text/javascript;base64," + base64(code));
    }
    std::ofstream out(output_path);
    if (out) { out << html; wrote = true; }
  }

  std::printf("\n%s after %.2f s (%s)\n", run_name.c_str(), duration, reason.c_str());
  if (!samples.empty()) {
    const Sample& last = samples.back();
    std::printf("  Robot ended at     x %7.2f  y %7.2f  heading %7.2f  (field coordinates)\n", last.tx, last.ty, last.th);
    std::printf("  RW thought it was  x %7.2f  y %7.2f  heading %7.2f  (off by %.2f in, %.2f deg)\n", last.bx, last.by, last.bh, end_error, end_heading_error);
    std::printf("  RW's own numbers   x_pos %.2f  y_pos %.2f  heading %.2f\n", last.raw_x, last.raw_y, last.raw_h);
    std::printf("  Largest position error during the run: %.2f in at %.2f s\n", max_error, max_error_t);
    std::printf("  Touching a wall for %.2f s\n", contact_ms / 1000.0);
    if (tipped_at >= 0) std::printf("  Robot tipped over at %.2f s\n", tipped_at);
    if (world3d) std::printf("  Field: %s\n", p3::scoreSummary().c_str());
  }
  if (wrote) std::printf("  Replay: %s\n", output_path.c_str());
  else std::printf("  Could not write the replay (viewer %s, output %s)\n", viewer_path.c_str(), output_path.c_str());
  std::fflush(stdout);
  std::_Exit(0);
}

}  // namespace rwsim
