#include "subsystem/telemetry.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#include "config.hpp"
#include "pros/device.hpp"
#include "pros/error.h"
#include "pros/misc.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "subsystem/telemetry_checks.hpp"

Telemetry telemetry;

// When the code was built - PROS links this in fresh every time the code changes (common.mk, _pros_ld_timestamp).
// Has to stay outside the anonymous namespace below - in there it gets internal linkage and the link fails
extern "C" const int _PROS_COMPILE_TIMESTAMP_INT;
extern "C" char const* const _PROS_COMPILE_TIMESTAMP;

namespace {

constexpr int LOOP_MS = 10;
constexpr int DEVICE_CHECK_MS = 500;
constexpr int CONTROLLER_MS = 60;          // the controller takes one message per 50ms and drops anything sent faster
constexpr int CONTROLLER_DELAY_MS = 500;   // leave the controller alone this long after start(), so initialize()'s IMU rumble gets through
constexpr int ALERT_SHOW_MS = 6000;        // a new alert stays on the controller this long...
constexpr int ALERT_PAGE_MS = 1500;        // ...15 characters at a time, this long each
constexpr double MOVING_RPM = 8;           // a drive motor faster than this counts as moving - for the STOP events in auton
constexpr int STOPPED_MS = 60;             // slower than MOVING_RPM for this long counts as stopped
constexpr size_t MAX_BUFFER = 256 * 1024;  // if the SD card stops taking writes, stop holding lines past this

const char* HEADER =
    "type,t,mode,msg,x,y,theta,track,vl,vr,dmode,err1,err2,"
    "lift_state,side,lift,lift_tgt,arm,arm_tgt,claw,claw_mm,lift_ma,arm_ma,drive_ma_l,drive_ma_r,"
    "joy_ly,joy_rx,batt,batt_mv,t_drive,t_lift,t_arm,batt_ma,lift_rpm,arm_rpm,ctrl,jolt,pitch,roll,"
    "drive_lim,lift_lim,arm_lim,temp_lim\n";

// INFO: the file only.  NOTE: the file and the terminal.  ALERT: the file, the terminal and the controller
enum Level { INFO, NOTE, ALERT };

// ---------------------------------------------------------------------------
// Shared with other tasks - step(), log() and alerts get called from the auton, the lift task and claw_autoclose
// ---------------------------------------------------------------------------
pros::Mutex* mtx = nullptr;  // made in start().  Guards buffer, stepName, stepStartMs and lastAlert
std::string buffer;          // lines waiting for the next SD card write
char stepName[48] = "";
uint32_t stepStartMs = 0;
char lastAlert[200] = "";    // the newest alert, for the controller
uint32_t lastAlertMs = 0;
char path[24] = "";
std::atomic<bool> started{false};
std::atomic<bool> inAuton{false};
std::atomic<char> mode{'D'};  // A auton, D driver, X disabled
std::atomic<uint32_t> autonStartMs{0};
std::atomic<uint32_t> driverStartMs{0};
std::atomic<int> stepCount{0};
std::atomic<int> scoreCount{0};
std::atomic<bool> flushNow{false};  // write to the SD card on the next loop instead of waiting for flushMs
std::atomic<bool> rumblePending{false};
// Skills timer on controller line 1 - see timerStart().  Its own clock, not autonStartMs: on a comp switch
// updateMode() calls an auton started from driver cut off right away
enum TimerState { TIMER_OFF, TIMER_RUNNING, TIMER_STOPPED };
std::atomic<int> timerState{TIMER_OFF};
std::atomic<uint32_t> timerStartMs{0};
std::atomic<uint32_t> timerStopMs{0};

// ---------------------------------------------------------------------------
// Only the telemetry task touches these
// ---------------------------------------------------------------------------
enum Group { DRIVE_GROUP, LIFT_GROUP, ARM_GROUP, OTHER_GROUP };
struct Device {
  std::string name;
  int port;
  pros::DeviceType type;
  Group group;
  bool optional;  // unplugging it is a note, not an alert - LIFT_2 is only plugged in sometimes
  bool present = false;
  bool hot = false;
  double temp = NAN;
};
std::vector<Device> devices;
double maxTemp[4] = {NAN, NAN, NAN, NAN};  // hottest motor in each Group, from the last device check
bool sdFailed = false;

char lastMode = 0;  // 0 so the first loop logs which mode it started in
Lift::LiftState lastLift = Lift::ZERO;
bool lastBack = false;
bool liftArrived = true;
uint32_t liftSetMs = 0;
uint32_t lastScoreMs = 0;
bool lastClaw = false;
bool moving = false;
uint32_t moveStartMs = 0;
int stillMs = 0;
int stopCount = 0;
double accelAvg[3] = {NAN, NAN, NAN};  // the IMU's acceleration, followed slowly - gravity and steady speeding up
double joltPeak = NAN;                 // the biggest sudden change from that since the last row, in g
int limPeak[4] = {0, 0, 0, 0};         // most motors at their current limit since the last row: drive, lift, arm,
                                       // and [3] any motor at its heat limit
int lastMotionCount = 0;

uint32_t lastRowMs = 0, lastFlushMs = 0, lastDeviceMs = 0, lastPrintMs = 0;
uint32_t lastControllerMs = 0, controllerReadyMs = 0;
char sent[3][16] = {"", "", ""};
uint32_t sentMs[3] = {0, 0, 0};
int nextLine = 0;

double clean(double v) { return std::isfinite(v) ? v : NAN; }
double clean(int32_t v) { return v == PROS_ERR ? NAN : static_cast<double>(v); }  // PROS_ERR - unplugged

// Rotation sensor in degrees, NAN if it's unplugged
double rotationDeg(pros::Rotation& sensor) {
  int32_t raw = sensor.get_position();
  return raw == PROS_ERR ? NAN : raw / 100.0;
}

bool sided(Lift::LiftState s) { return s == Lift::LEVEL_2 || s == Lift::LEVEL_3; }
const char* sideText(Lift::LiftState s, bool back) { return sided(s) ? (back ? " back" : " front") : ""; }
bool hasTarget(Lift::LiftState s) { return s <= Lift::LEVEL_5 || s == Lift::CUSTOM_HEIGHT; }

const char* modeName(ez::e_mode m) {
  switch (m) {
    case ez::DRIVE: return "DRIVE";
    case ez::TURN: return "TURN";
    case ez::TURN_TO_POINT: return "TURN_PT";
    case ez::SWING: return "SWING";
    case ez::POINT_TO_POINT: return "PTP";
    case ez::PURE_PURSUIT: return "PP";
    case ez::DISABLE: return "OFF";
  }
  return "?";
}

// The PID error(s) the drive's current motion is working off - NAN for the ones that motion doesn't use
void modeErrors(ez::e_mode m, double& e1, double& e2) {
  e1 = e2 = NAN;
  switch (m) {
    case ez::DRIVE:
      e1 = chassis.leftPID.error;
      e2 = chassis.rightPID.error;
      break;
    case ez::TURN:
    case ez::TURN_TO_POINT:
      e1 = chassis.turnPID.error;
      break;
    case ez::SWING:
      e1 = chassis.swingPID.error;
      break;
    case ez::POINT_TO_POINT:
    case ez::PURE_PURSUIT:
      e1 = chassis.xyPID.error;
      e2 = chassis.current_a_odomPID.error;
      break;
    case ez::DISABLE:
      break;
  }
}

void append(const char* line) {
  if (!started || telemetry.run < 0) return;
  std::lock_guard<pros::Mutex> lock(*mtx);
  if (buffer.size() < MAX_BUFFER) buffer += line;
}

// An event line: into the file with the pose at that moment, and to the terminal / controller by level
void writeEvent(const char* kind, const char* msg, Level level) {
  uint32_t now = pros::millis();
  char m = mode.load();
  if (level == ALERT)
    printf("[%7.2f %c] !! %s\n", now / 1000.0, m, msg);
  else if (level == NOTE || telemetry.printAll)
    printf("[%7.2f %c] %-5s %s\n", now / 1000.0, m, kind, msg);
  if (!started) return;

  if (level == ALERT) {
    std::lock_guard<pros::Mutex> lock(*mtx);
    snprintf(lastAlert, sizeof(lastAlert), "%s", msg);
    lastAlertMs = now;
  }
  if (telemetry.run < 0) return;

  char quoted[200];  // msg goes in quotes in the csv, so it can't have its own
  size_t i = 0;
  for (; msg[i] != '\0' && i < sizeof(quoted) - 1; i++) quoted[i] = (msg[i] == '"' || msg[i] == '\n') ? '\'' : msg[i];
  quoted[i] = '\0';

  char line[320];
  snprintf(line, sizeof(line), "%s,%lu,%c,\"%s\",%.2f,%.2f,%.2f\n", kind, (unsigned long)now, m, quoted,
           clean(chassis.odom_x_get()), clean(chassis.odom_y_get()), clean(chassis.odom_theta_get()));
  append(line);
}

void vlog(const char* kind, Level level, const char* fmt, va_list args) {
  char msg[200];
  vsnprintf(msg, sizeof(msg), fmt, args);
  writeEvent(kind, msg, level);
}

using telemetry_internal::alert;
using telemetry_internal::note;

// ---------------------------------------------------------------------------
// SD card
// ---------------------------------------------------------------------------

// Picks the next run number and starts its file.  runs.txt holds the last number used.
void openFile() {
  int n = 0;
  if (FILE* f = fopen("/usd/runs.txt", "r")) {
    if (fscanf(f, "%d", &n) != 1) n = 0;
    fclose(f);
  }
  // Skip any number that already has a file, in case runs.txt got deleted
  for (int tries = 0; tries < 200; tries++) {
    n = n % 9999 + 1;
    snprintf(path, sizeof(path), "/usd/run_%04d.csv", n);
    FILE* existing = fopen(path, "r");
    if (existing == nullptr) break;
    fclose(existing);
  }
  if (FILE* f = fopen("/usd/runs.txt", "w")) {
    fprintf(f, "%d\n", n);
    fclose(f);
  }

  FILE* f = fopen(path, "w");
  if (f == nullptr) {
    printf("[telemetry] couldn't make %s - nothing gets saved\n", path);
    return;
  }
  fputs(HEADER, f);
  fclose(f);
  telemetry.run = n;
  printf("[telemetry] logging to %s\n", path);
}

// Opens, writes and closes every time - a file left open loses what's in it when the program is stopped
void flush() {
  if (telemetry.run < 0) return;
  std::string out;
  {
    std::lock_guard<pros::Mutex> lock(*mtx);
    out.swap(buffer);
  }
  if (out.empty()) return;

  FILE* f = fopen(path, "a");
  if (f == nullptr) {
    if (!sdFailed) printf("[telemetry] SD card write failed - is the card still in?\n");
    sdFailed = true;
    return;
  }
  fwrite(out.data(), 1, out.size(), f);
  fclose(f);
  sdFailed = false;
}

// ---------------------------------------------------------------------------
// Devices
// ---------------------------------------------------------------------------

void addDevice(const char* name, int port, pros::DeviceType type, Group group = OTHER_GROUP, bool optional = false) {
  port = std::abs(port);
  if (port < 1 || port > 21) return;
  devices.push_back({name, port, type, group, optional});
}

// Every device in config.cpp, ports read from the objects so they never go out of date
void buildDevices() {
  char name[24];
  for (size_t i = 0; i < chassis.left_motors.size(); i++) {
    snprintf(name, sizeof(name), "drive L%d", static_cast<int>(i) + 1);
    addDevice(name, chassis.left_motors[i].get_port(), pros::DeviceType::motor, DRIVE_GROUP);
  }
  for (size_t i = 0; i < chassis.right_motors.size(); i++) {
    snprintf(name, sizeof(name), "drive R%d", static_cast<int>(i) + 1);
    addDevice(name, chassis.right_motors[i].get_port(), pros::DeviceType::motor, DRIVE_GROUP);
  }
  addDevice("IMU", chassis.imu.get_port(), pros::DeviceType::imu);

  std::vector<std::int8_t> liftPorts = liftMotors.get_port_all();
  for (size_t i = 0; i < liftPorts.size(); i++) {
    snprintf(name, sizeof(name), i == 0 ? "lift" : "lift %d", static_cast<int>(i) + 1);
    addDevice(name, liftPorts[i], pros::DeviceType::motor, LIFT_GROUP, i > 0);  // LIFT_2 is only plugged in sometimes
  }
  addDevice("lift rot", liftRotation.get_port(), pros::DeviceType::rotation);
  addDevice("arm", pivotMotor.get_port(), pros::DeviceType::motor, ARM_GROUP);
  addDevice("arm rot", pivotRotation.get_port(), pros::DeviceType::rotation);
  addDevice("toggle", toggleMotor.get_port(), pros::DeviceType::motor);
  addDevice("intake", intakeMotor.get_port(), pros::DeviceType::motor, OTHER_GROUP, true);  // nothing runs it this year
  addDevice("tracker", horiz_tracker.smart_encoder.get_port(), pros::DeviceType::rotation);
  addDevice("dist L", leftDist.get_port(), pros::DeviceType::distance);
  addDevice("dist F", frontDist.get_port(), pros::DeviceType::distance);
  addDevice("dist B", backDist.get_port(), pros::DeviceType::distance);
  addDevice("claw dist", clawDistance.get_port(), pros::DeviceType::distance);
}

// Anything that unplugs or plugs back in, and motor temps.  first: just record what's there
void checkDevices(bool first) {
  std::string missing, missingOptional;
  for (Device& d : devices) {
    bool present = pros::Device::get_plugged_type(d.port) == d.type;
    if (first) {
      d.present = present;
      if (!present) {
        std::string& list = d.optional ? missingOptional : missing;
        char item[32];
        snprintf(item, sizeof(item), "%s%s (%d)", list.empty() ? "" : ", ", d.name.c_str(), d.port);
        list += item;
      }
    } else if (present != d.present) {
      d.present = present;
      if (present)
        note("DEV", "%s plugged back in (port %d)", d.name.c_str(), d.port);
      else if (d.optional)
        note("DEV", "%s unplugged (port %d)", d.name.c_str(), d.port);
      else
        alert(true, "%s unplugged (port %d)", d.name.c_str(), d.port);
    }

    d.temp = NAN;
    if (!d.present || d.type != pros::DeviceType::motor) continue;
    double temp = pros::c::motor_get_temperature(d.port);
    if (!std::isfinite(temp) || temp > 150) continue;  // PROS_ERR_F - it just unplugged
    d.temp = temp;
    if (!d.hot && temp >= telemetry.limits.hotTemp) {
      d.hot = true;
      alert(!d.optional, "%s hot: %.0fC (port %d)", d.name.c_str(), temp, d.port);
    } else if (d.hot && temp < telemetry.limits.hotTemp - 5) {
      d.hot = false;
      note("DEV", "%s cooled to %.0fC", d.name.c_str(), temp);
    }
  }

  for (double& t : maxTemp) t = NAN;
  for (const Device& d : devices) {
    if (std::isfinite(d.temp) && !(d.temp <= maxTemp[d.group])) maxTemp[d.group] = d.temp;  // !(<=) so NAN gets replaced
  }

  if (!missing.empty()) alert(false, "missing at start: %s", missing.c_str());
  if (!missingOptional.empty()) telemetry.log("DEV", "not plugged in (fine): %s", missingOptional.c_str());
}

// ---------------------------------------------------------------------------
// Things the task watches for - these are the normal events.  The abnormal ones are in telemetry_checks.cpp
// ---------------------------------------------------------------------------

void updateMode(uint32_t now) {
  bool comp = pros::competition::is_connected();
  // The field ends auton by killing the auton task, so autonEnd() never runs
  if (comp && !pros::competition::is_autonomous() && inAuton) {
    inAuton = false;
    note("AUTON", "AUTON CUT OFF after %.2f s  %d scores", (now - autonStartMs) / 1000.0, scoreCount.load());
  }

  char m;
  if (comp && pros::competition::is_disabled())
    m = 'X';
  else if (inAuton || (comp && pros::competition::is_autonomous()))
    m = 'A';
  else
    m = 'D';
  if (m == lastMode) return;

  // Skipped when autonStart() already switched mode - it logged the driver's end itself (B + DOWN mid-practice)
  if (lastMode == 'D' && mode == 'D')
    note("MODE", "DRIVER END after %.1f s  %d scores", (now - driverStartMs) / 1000.0, scoreCount.load());
  char prev = lastMode;
  lastMode = m;
  mode = m;
  scoreCount = 0;  // counts and cycle times start over each auton / driver
  lastScoreMs = 0;
  flushNow = prev != 0;

  if (m == 'D') {
    driverStartMs = now;
    note("MODE", "DRIVER START  battery %.0f%%", pros::battery::get_capacity());
  } else if (m == 'X') {
    note("MODE", "DISABLED");
  } else {
    moving = false;  // auton - autonStart() already logged it
    stillMs = 0;
    stopCount = 0;
  }
}

void watchLift(uint32_t now) {
  Lift::LiftState s = lift.state;
  bool back = lift.isBackMode;
  if (s != lastLift || (sided(s) && back != lastBack)) {
    if (s == Lift::SCORE) {
      char cycle[24] = "";
      if (lastScoreMs != 0) snprintf(cycle, sizeof(cycle), "  cycle %.1f s", (now - lastScoreMs) / 1000.0);
      telemetry.log("SCORE", "score #%d from %s%s  lift %.0f%s", ++scoreCount, Lift::stateName(lift.level),
                    sideText(lift.level, back), rotationDeg(liftRotation), cycle);
      lastScoreMs = now;
    } else {
      telemetry.log("LIFT", "%s%s -> %s%s", Lift::stateName(lastLift), sideText(lastLift, lastBack),
                    Lift::stateName(s), sideText(s, back));
    }
    lastLift = s;
    lastBack = back;
    liftSetMs = now;
    liftArrived = !hasTarget(s);
  }

  if (!liftArrived) {
    double pos = rotationDeg(liftRotation);
    if (std::isfinite(pos) && std::abs(pos - lift.targetHeight()) <= lift.waitTolerance) {
      liftArrived = true;
      telemetry.log("LIFT", "at %s%s in %lu ms", Lift::stateName(s), sideText(s, back), (unsigned long)(now - liftSetMs));
    }
  }
}

void watchClaw() {
  bool open = claw.get();
  if (open == lastClaw) return;
  lastClaw = open;
  int32_t mm = clawDistance.get();
  if (mm == PROS_ERR)
    telemetry.log("CLAW", "claw %s  (claw dist unplugged)", open ? "OPEN" : "CLOSED");
  else
    telemetry.log("CLAW", "claw %s  (sees %ld mm)", open ? "OPEN" : "CLOSED", static_cast<long>(mm));
}

// How hard the robot gets jolted - hitting something, getting hit, a pin knocked loose.  Every loop, so a hit that
// lasts 20 ms still shows in the next row.  Taking out the slowly-followed average leaves only sudden changes, which
// also takes out gravity, so it reads the same however the IMU is mounted.  Speeding up and braking read under
// about 0.5 g; hits read over 1
void watchImu() {
  pros::imu_accel_s_t a = chassis.imu.get_accel();
  if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z) || std::abs(a.x) > 50) {
    accelAvg[0] = NAN;  // unplugged or calibrating - start over when it's back
    return;
  }
  double v[3] = {a.x, a.y, a.z};
  if (!std::isfinite(accelAvg[0]))
    for (int k = 0; k < 3; k++) accelAvg[k] = v[k];
  double sq = 0;
  for (int k = 0; k < 3; k++) {
    double d = v[k] - accelAvg[k];
    sq += d * d;
    accelAvg[k] += 0.05 * d;  // follows over about 0.2 s
  }
  double jolt = std::sqrt(sq);
  if (!(jolt <= joltPeak)) joltPeak = jolt;  // !(<=) so NAN gets replaced
}

// How many motors are pushing as hard as they're allowed to.  A V5 motor caps its current (2.5 A, less with lots of
// motors) and cuts it further when it's hot, without saying anything - a move that comes up short or slow while the
// drive sits at its limit was asking for more than the motors had.  Every loop, so a short one still shows in the row
int overCurrent(pros::Motor& m) { return m.is_over_current() == 1 ? 1 : 0; }  // PROS_ERR when unplugged
int overTemp(pros::Motor& m) { return m.is_over_temp() == 1 ? 1 : 0; }

void watchLimits() {
  int n[4] = {0, 0, 0, 0};
  for (std::vector<pros::Motor>* side : {&chassis.left_motors, &chassis.right_motors}) {
    for (pros::Motor& m : *side) {
      n[DRIVE_GROUP] += overCurrent(m);
      n[3] += overTemp(m);
    }
  }
  for (int i = 0; i < liftMotors.size(); i++) {
    n[LIFT_GROUP] += liftMotors.is_over_current(i) == 1 ? 1 : 0;
    n[3] += liftMotors.is_over_temp(i) == 1 ? 1 : 0;
  }
  n[ARM_GROUP] += overCurrent(pivotMotor);
  n[3] += overTemp(pivotMotor);
  for (int k = 0; k < 4; k++) limPeak[k] = std::max(limPeak[k], n[k]);
}

// A MOVE line every time an auton motion starts: where to, from the pose in the line.  STOP lines say where it ended
void watchMoves() {
  int count = chassis.motion_count_get();
  if (count == lastMotionCount) return;
  lastMotionCount = count;
  ez::e_mode m = chassis.motion_mode_get();
  ez::pose from = chassis.motion_start_get(), goal = chassis.motion_goal_get();
  char to[24] = "-,-", hdg[12] = "-", extra[40] = "";
  if (std::isfinite(goal.x) && std::isfinite(goal.y)) snprintf(to, sizeof(to), "%.2f,%.2f", goal.x, goal.y);
  if (goal.theta != ez::ANGLE_NOT_SET && std::isfinite(goal.theta)) snprintf(hdg, sizeof(hdg), "%.1f", goal.theta);
  if (m == ez::DRIVE) {
    double th = from.theta * M_PI / 180;  // theta 0 is +y, clockwise
    snprintf(extra, sizeof(extra), "  (%.1f in)", (goal.x - from.x) * std::sin(th) + (goal.y - from.y) * std::cos(th));
  } else if (m == ez::TURN || m == ez::SWING || m == ez::TURN_TO_POINT)
    snprintf(extra, sizeof(extra), "  (turn %.1f)", goal.theta - from.theta);
  telemetry.log("MOVE", "%s to %s hdg %s  from %.2f,%.2f,%.1f%s", modeName(m), to, hdg, from.x, from.y, from.theta, extra);
}

double driveSpeed() {
  double fastest = 0;
  for (std::vector<pros::Motor>* side : {&chassis.left_motors, &chassis.right_motors}) {
    if (side->empty()) continue;
    double v = (*side)[0].get_actual_velocity();
    if (std::isfinite(v)) fastest = std::max(fastest, std::abs(v));
  }
  return fastest;
}

// In auton, a STOP line every time the robot comes to rest - where it ended up and how far off the PID still was.
// An alert too if that's farther than limits.stopErrIn / stopErrDeg.
void watchMotion(uint32_t now) {
  if (mode != 'A') {
    moving = false;
    return;
  }
  if (driveSpeed() > MOVING_RPM) {
    if (!moving) moveStartMs = now;
    moving = true;
    stillMs = 0;
    return;
  }
  if (!moving) return;
  stillMs += LOOP_MS;
  if (stillMs < STOPPED_MS) return;
  moving = false;

  ez::e_mode dm = chassis.drive_mode_get();
  double e1, e2;
  modeErrors(dm, e1, e2);
  char errs[40];
  if (std::isfinite(e2))
    snprintf(errs, sizeof(errs), "err %.2f / %.2f", e1, e2);
  else if (std::isfinite(e1))
    snprintf(errs, sizeof(errs), "err %.2f", e1);
  else
    errs[0] = '\0';
  uint32_t stoppedAt = now - stillMs;
  double atS = (stoppedAt - autonStartMs) / 1000.0;
  int n = ++stopCount;
  telemetry.log("STOP", "stop %d  %s %s  moved %.2f s  (%.2f s in)", n, modeName(dm), errs,
                (stoppedAt - moveStartMs) / 1000.0, atS);

  // Odom motions: e1 is distance to the point.  Drive: the worse side
  bool inches = dm == ez::DRIVE || dm == ez::POINT_TO_POINT || dm == ez::PURE_PURSUIT;
  double off = dm == ez::DRIVE ? std::max(std::abs(e1), std::abs(e2)) : std::abs(e1);
  if (std::isfinite(off) && off > (inches ? telemetry.limits.stopErrIn : telemetry.limits.stopErrDeg))
    alert(false, "stop %d far off: %s ended %.1f %s from target (%.2f s in)", n, modeName(dm), off,
          inches ? "in" : "deg", atS);
}

// ---------------------------------------------------------------------------
// Rows
// ---------------------------------------------------------------------------

void writeRow(uint32_t now) {
  if (telemetry.run < 0 && !telemetry.printRows) return;

  double x = clean(chassis.odom_x_get()), y = clean(chassis.odom_y_get()), theta = clean(chassis.odom_theta_get());
  double vl = chassis.left_motors.empty() ? NAN : clean(chassis.left_motors[0].get_actual_velocity());
  double vr = chassis.right_motors.empty() ? NAN : clean(chassis.right_motors[0].get_actual_velocity());
  ez::e_mode dm = chassis.drive_mode_get();
  double e1, e2;
  modeErrors(dm, e1, e2);
  Lift::LiftState s = lift.state;
  double liftPos = rotationDeg(liftRotation);
  double armPos = rotationDeg(pivotRotation);
  double liftTgt = clean(lift.targetHeight());
  double armTgt = clean(lift.armTarget());
  double batt = pros::battery::get_capacity();

  char m = mode.load();
  char step[48] = "";
  if (m == 'A') {
    std::lock_guard<pros::Mutex> lock(*mtx);
    snprintf(step, sizeof(step), "%s", stepName);
  }

  if (telemetry.run >= 0) {
    char line[520];
    snprintf(line, sizeof(line),
             "S,%lu,%c,\"%s\",%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%s,%.2f,%.2f,"
             "%s,%c,%.1f,%.1f,%.1f,%.1f,%d,%.0f,%.0f,%.0f,%.0f,%.0f,"
             "%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%d,%.2f,%.1f,%.1f,%d,%d,%d,%d\n",
             (unsigned long)now, m, step, x, y, theta, clean(horiz_tracker.get()), vl, vr, modeName(dm), e1, e2,
             Lift::stateName(s), lift.isBackMode ? 'B' : 'F', liftPos, liftTgt, armPos, armTgt, claw.get() ? 1 : 0,
             clean(clawDistance.get()), clean(liftMotors.get_current_draw()), clean(pivotMotor.get_current_draw()),
             clean(chassis.drive_mA_left()), clean(chassis.drive_mA_right()),
             clean(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)),
             clean(controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)),
             batt, clean(pros::battery::get_voltage()),
             maxTemp[DRIVE_GROUP], maxTemp[LIFT_GROUP], maxTemp[ARM_GROUP],
             clean(pros::battery::get_current()), clean(liftMotors.get_actual_velocity()),
             clean(pivotMotor.get_actual_velocity()), controller.is_connected() == 1 ? 1 : 0, clean(joltPeak),
             clean(chassis.imu.get_pitch()), clean(chassis.imu.get_roll()), limPeak[DRIVE_GROUP], limPeak[LIFT_GROUP],
             limPeak[ARM_GROUP], limPeak[3]);
    append(line);
  }
  joltPeak = NAN;
  for (int& k : limPeak) k = 0;

  if (telemetry.printRows && now - lastPrintMs >= static_cast<uint32_t>(telemetry.printRowsMs)) {
    lastPrintMs = now;
    printf("  x %6.1f  y %6.1f  a %6.1f | %s %.2f | lift %5.0f / %5.0f  arm %5.1f / %5.1f | %.0f%%  drive %.0fC\n",
           x, y, theta, modeName(dm), e1, liftPos, liftTgt, armPos, armTgt, batt, maxTemp[DRIVE_GROUP]);
  }
}

// ---------------------------------------------------------------------------
// Controller screen - 3 lines, 15 characters each
//   RUN 12  87%       run number (or NO SD) and battery
//   LEVEL_2 B         lift state, F / B for front / back
//   lift stuck at     the newest alert for ALERT_SHOW_MS, a page at a time.  Then anything still wrong
//                     (unplugged, hot) taking turns, then "ok  max 48C"
// ---------------------------------------------------------------------------

// The page-th line of msg, broken at spaces into lines of 15 characters - pages loop around
void pageOf(const char* msg, uint32_t page, char out[16]) {
  std::vector<std::string> lines;
  std::string cur;
  for (const char* p = msg; *p != '\0';) {
    while (*p == ' ') p++;
    const char* start = p;
    while (*p != '\0' && *p != ' ') p++;
    std::string word(start, p - start);
    if (word.empty()) break;
    while (word.size() > 15) {  // a word that's too long on its own gets cut
      if (!cur.empty()) lines.push_back(cur);
      cur.clear();
      lines.push_back(word.substr(0, 15));
      word = word.substr(15);
    }
    if (cur.empty())
      cur = word;
    else if (cur.size() + 1 + word.size() <= 15)
      cur += " " + word;
    else {
      lines.push_back(cur);
      cur = word;
    }
  }
  if (!cur.empty()) lines.push_back(cur);
  snprintf(out, 16, "%s", lines.empty() ? "" : lines[page % lines.size()].c_str());
}

void controllerTick(uint32_t now) {
  if (!telemetry.controllerScreen || now < controllerReadyMs || now - lastControllerMs < CONTROLLER_MS) return;
  lastControllerMs = now;
  if (rumblePending.exchange(false)) {
    controller.rumble("-.-.");
    return;
  }

  char text[3][16];
  double batt = pros::battery::get_capacity();
  int timer = timerState;
  if (timer != TIMER_OFF) {
    uint32_t end = timer == TIMER_RUNNING ? now : timerStopMs.load();
    double secs = (end - timerStartMs) / 1000.0;
    snprintf(text[0], sizeof(text[0]), timer == TIMER_RUNNING ? "SKILLS %.1fs" : "DONE %.1fs", secs);
  } else if (telemetry.run >= 0)
    snprintf(text[0], sizeof(text[0]), "RUN %d  %.0f%%", telemetry.run, batt);
  else
    snprintf(text[0], sizeof(text[0]), "NO SD  %.0f%%", batt);
  snprintf(text[1], sizeof(text[1]), "%s %c", Lift::stateName(lift.state), lift.isBackMode ? 'B' : 'F');

  char recent[200];
  uint32_t recentMs;
  {
    std::lock_guard<pros::Mutex> lock(*mtx);
    snprintf(recent, sizeof(recent), "%s", lastAlert);
    recentMs = lastAlertMs;
  }
  std::vector<std::string> ongoing;
  char item[32];
  for (const Device& d : devices) {
    if (d.optional) continue;
    if (!d.present) {
      snprintf(item, sizeof(item), "NO %s %d", d.name.c_str(), d.port);
      ongoing.push_back(item);
    } else if (d.hot) {
      snprintf(item, sizeof(item), "HOT %s %.0fC", d.name.c_str(), d.temp);
      ongoing.push_back(item);
    }
  }
  if (sdFailed) ongoing.push_back("SD WRITE FAIL");

  if (recent[0] != '\0' && now - recentMs < ALERT_SHOW_MS) {
    pageOf(recent, (now - recentMs) / ALERT_PAGE_MS, text[2]);
  } else if (!ongoing.empty()) {
    snprintf(text[2], sizeof(text[2]), "%s", ongoing[(now / ALERT_PAGE_MS) % ongoing.size()].c_str());
  } else {
    double hottest = NAN;
    for (double t : maxTemp)
      if (std::isfinite(t) && !(t <= hottest)) hottest = t;
    if (std::isfinite(hottest))
      snprintf(text[2], sizeof(text[2]), "ok  max %.0fC", hottest);
    else
      snprintf(text[2], sizeof(text[2]), "ok");
  }

  // One line per message - whichever changed, or the oldest after 2 s in case a message got dropped
  for (int k = 0; k < 3; k++) {
    int i = (nextLine + k) % 3;
    if (std::strcmp(text[i], sent[i]) != 0 || now - sentMs[i] >= 2000) {
      controller.print(i, 0, "%-15s", text[i]);
      std::strcpy(sent[i], text[i]);
      sentMs[i] = now;
      nextLine = i + 1;
      return;
    }
  }
}

void loop() {
  uint32_t wake = pros::millis();
  uint32_t prevStart = wake;
  uint32_t prevWork = 0;
  while (true) {
    uint32_t now = pros::millis();
    // This task runs below everything else, so a long gap means something else hogged the brain
    int stalled = static_cast<int>(now - prevStart) - static_cast<int>(prevWork) - LOOP_MS;
    if (stalled > telemetry.limits.stallMs)
      alert(false, "code stalled %d ms - a task that never delays, or code that blocks", stalled);
    int dt = std::clamp(static_cast<int>(now - prevStart), 1, 100);
    prevStart = now;

    updateMode(now);
    watchLift(now);
    watchClaw();
    watchImu();
    watchLimits();
    watchMoves();
    watchMotion(now);
    telemetry_internal::checksRun(now, dt, mode.load());
    if (now - lastDeviceMs >= DEVICE_CHECK_MS) {
      lastDeviceMs = now;
      checkDevices(false);
    }
    if (now - lastRowMs >= static_cast<uint32_t>(telemetry.rowMs)) {
      lastRowMs = now;
      writeRow(now);
    }
    if (flushNow.exchange(false) || now - lastFlushMs >= static_cast<uint32_t>(telemetry.flushMs)) {
      lastFlushMs = now;
      flush();
    }
    controllerTick(now);
    prevWork = pros::millis() - now;
    pros::Task::delay_until(&wake, LOOP_MS);
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// Shared with telemetry_checks.cpp
// ---------------------------------------------------------------------------

void telemetry_internal::alert(bool rumble, const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  vlog("ALERT", ALERT, fmt, args);
  va_end(args);
  if (rumble) rumblePending = true;
}

void telemetry_internal::note(const char* kind, const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  vlog(kind, NOTE, fmt, args);
  va_end(args);
}

// ---------------------------------------------------------------------------
// Public
// ---------------------------------------------------------------------------

void Telemetry::start() {
  if (started) return;
  mtx = new pros::Mutex();
  if (pros::usd::is_installed())
    openFile();
  else
    printf("[telemetry] no SD card - only alerts on the terminal and controller\n");

  lastLift = lift.state;
  lastBack = lift.isBackMode;
  lastClaw = claw.get();
  started = true;

  note("MODE", "program start  run %d  battery %.0f%%  %ld mV", run, pros::battery::get_capacity(),
       static_cast<long>(pros::battery::get_voltage()));
  // The viewer keeps runs of different code apart.  The number is the build time in seconds, the laptop's local time
  log("BUILD", "built %s  %d", _PROS_COMPILE_TIMESTAMP, _PROS_COMPILE_TIMESTAMP_INT);
  lastMotionCount = chassis.motion_count_get();
  buildDevices();
  checkDevices(true);
  telemetry_internal::checksStart();

  controllerReadyMs = pros::millis() + CONTROLLER_DELAY_MS;
  // Below the default priority, so the drive, lift and auton always go first
  new pros::Task([] { loop(); }, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "telemetry");
}

void Telemetry::autonStart() {
  if (!started) return;
  uint32_t now = pros::millis();
  autonStartMs = now;
  stepCount = 0;
  {
    std::lock_guard<pros::Mutex> lock(*mtx);
    snprintf(stepName, sizeof(stepName), "start");
    stepStartMs = now;
  }
  // Started from driver (B + DOWN) - close the driver part first, so its line and score count land in it
  if (mode == 'D' && driverStartMs != 0)
    note("MODE", "DRIVER END after %.1f s  %d scores", (now - driverStartMs) / 1000.0, scoreCount.load());
  inAuton = true;
  mode = 'A';
  double batt = pros::battery::get_capacity();
  note("AUTON", "AUTON START  battery %.0f%%", batt);
  if (batt < limits.battLowPct) telemetry_internal::alert(false, "battery low: %.0f%% at auton start", batt);
}

void Telemetry::autonName(const char* name) {
  if (!started) return;
  log("NAME", "%s", name);
}

void Telemetry::autonEnd() {
  if (!started || !inAuton) return;
  note("AUTON", "AUTON END after %.2f s  %d scores  %d steps", (pros::millis() - autonStartMs) / 1000.0,
       scoreCount.load(), stepCount.load());
  inAuton = false;  // the task switches the mode back on its next loop
  flushNow = true;
}

void Telemetry::step(const char* name) {
  uint32_t now = pros::millis();
  if (!started) return;
  uint32_t prevStart;
  {
    std::lock_guard<pros::Mutex> lock(*mtx);
    prevStart = stepStartMs;
    snprintf(stepName, sizeof(stepName), "%s", name);
    stepStartMs = now;
  }
  uint32_t base = inAuton ? autonStartMs.load() : 0;
  log("STEP", "step %d: %s | %.2f s in, last step took %.2f s", ++stepCount, name, (now - base) / 1000.0,
      (now - prevStart) / 1000.0);
}

void Telemetry::event(const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  vlog("E", NOTE, fmt, args);
  va_end(args);
}

void Telemetry::alert(const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  vlog("ALERT", ALERT, fmt, args);
  va_end(args);
}

bool Telemetry::autonRunning() { return inAuton; }

void Telemetry::timerStart() {
  timerStartMs = pros::millis();
  timerState = TIMER_RUNNING;
}

void Telemetry::timerStop() {
  if (timerState != TIMER_RUNNING) return;
  timerStopMs = pros::millis();
  timerState = TIMER_STOPPED;
}

void Telemetry::timerClear() { timerState = TIMER_OFF; }

void Telemetry::log(const char* kind, const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  vlog(kind, INFO, fmt, args);
  va_end(args);
}
