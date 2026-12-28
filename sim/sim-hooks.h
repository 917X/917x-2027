// The simulator engine's hooks (implemented in sim/sim-engine.cpp). The stand-in VEX and PROS APIs
// (sim/vex/v5_vcs.h, sim/pros/pros-sim.h) talk to the simulated robot through these.
#pragma once
#include <cstdint>
#include <functional>

namespace rwsim {
  double nowMs();
  void sleepMs(double ms);
  int32_t spawnThread(std::function<void()> body);
  void interruptThread(int32_t id);
  bool threadRunning(int32_t id);
  int32_t currentThreadId();

  // Motors: one state per port, so two motor objects on the same port share it
  void motorRegister(int32_t port, double free_rpm);
  void motorVoltage(int32_t port, double volts);
  void motorPercent(int32_t port, double percent);
  void motorStop(int32_t port, int brake_mode);
  void motorSetStopping(int32_t port, int brake_mode);
  void motorSetVelocity(int32_t port, double percent);
  double motorVelocitySetting(int32_t port);
  double motorPositionDeg(int32_t port);
  void motorSetPositionDeg(int32_t port, double deg);
  double motorRpm(int32_t port);
  double motorFreeRpm(int32_t port);
  double motorCurrentMa(int32_t port);  // What the motor's drawing, its applied voltage, and its output torque
  double motorAppliedMv(int32_t port);
  double motorTorqueNm(int32_t port);

  // Sensors
  double imuRotationDeg(int32_t port);
  void imuSetRotationDeg(int32_t port, double deg);
  void imuCalibrate(int32_t port);
  bool imuCalibrating(int32_t port);
  double imuRateDps(int32_t port);
  double rotationSensorDeg(int32_t port);
  void rotationSensorSetDeg(int32_t port, double deg);
  double rotationSensorRpm(int32_t port);
  double distanceMm(int32_t port);
  uint32_t distanceTimestamp(int32_t port);

  // Three-wire outputs (pistons): port 1-8 (A-H)
  void adiWrite(int32_t port, bool value);

  // The master controller (sim/live.cpp): what the driver page holds, or centered sticks and no buttons.
  // button: pros::controller_digital_e_t (L1 = 6 ... A = 17). New press / release: since that button was last asked
  int32_t controllerAnalog(int32_t channel);
  bool controllerDigital(int32_t button);
  bool controllerNewPress(int32_t button);
  bool controllerNewRelease(int32_t button);

  // Competition
  bool competitionEnabled();
  bool competitionAutonomous();
}
