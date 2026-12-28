// Run-to-run variation: what makes the same autonomous land differently each time on a real field. The simulator
// draws every error below from the run's seed (--seed N), so the same seed replays the same run.
//
// Settings: robot-body.txt lines "realism.<name> = value" (the defaults below are realistic), and --realism LEVEL on
// the command line (--ideal = --realism 0). The errors are multiplied by the level: 0 = the ideal robot (no errors, no
// delays), 1 = realistic, 2 = twice as bad. Timing (marked TIMING) is how the hardware works, not an error: it's on
// whenever the level is over 0. Any one set to 0 is off.
// Random magnitudes are one standard deviation of a normal distribution, clipped at 3 (and at the tolerance where one
// is given). Sources: VEX = VEX Library / product pages, FORUM = measurements posted on the VEX Forum, MANUAL = the
// Override game manual; ESTIMATE = no published number, a judgment.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <random>
#include <string>

namespace rwsim {

struct RealismModel {
  double level = 1;

  // Drive team: how far from the planned start pose the robot gets set down (ESTIMATE: lined up by eye on a tile
  // seam or against the wall)
  double start_in = 0.25, start_deg = 0.5;

  // Field. MANUAL <T5>: "Field Element tolerances may vary from nominal by up to ±1.0”", "Scoring Object placement at
  // the beginning of the Match may vary from nominal by up to ±1”", "The rotation of Scoring Objects is not
  // specified". Most fields are set up closer than the limit (ESTIMATE): walls (each moves in or out; what's against
  // it moves with it), goals and loaders, and groups of scoring objects (a stack, a cross) moved and turned together
  double wall_in = 0.2, element_in = 0.35, object_in = 0.35, object_deg = 5;
  // Each pin and cup's weight and friction, as fractions (ESTIMATE: molded parts, worn or dusty)
  double piece_mass = 0.05, piece_friction = 0.10;
  // Match loads: how much longer than the quickest (0.3 s) the drive team takes to drop the next one in, uniform
  // 0..this (s), and where it stands in the chute (in) (ESTIMATE)
  double load_delay_s = 0.5, load_in = 0.1;

  // Drive. Each side's power (VEX: motor power "accurately controlled to +/-1%", plus the side's gear train) and its
  // friction (FORUM: one side with more friction is the usual reason a drive pulls to one side; ESTIMATE of size)
  double drive_gain = 0.015, drive_friction = 0.10;
  // Tire grip on this field's tiles, and tile to tile (new vs worn foam, dust) (ESTIMATE)
  double traction = 0.06, tile_friction = 0.04;
  // Wheel force noise, each msec (the simulator's original 1%)
  double accel_noise = 0.01;

  // Tracking wheels: the wheel's true size against the one in the code (ESTIMATE: 2" omni wheels vary by about
  // 0.01"; FORUM "an error of around a half inch every time you drive" with imperfect 2" wheels), and slip that
  // wanders (a scale error that drifts with a 0.5 s time constant: bounces, tile seams, roller gaps)
  double tracker_scale = 0.005, tracker_slip = 0.005;

  // V5 Inertial Sensor. FORUM: sensors read 356.5-359.8 per real turn, each its own (0.05-1% low) and repeatable, and
  // the code scales that out (RW's imu_scale, from measureImuScale()'s turns). imu_scale: what's left uncorrected
  // (-0.004 = reads 0.4% low: a sensor nobody calibrated); imu_scale_spread: the scale error each run, either way -
  // what a 10-turn calibration leaves (ESTIMATE: +/-0.5 deg over 3600 is 0.015%) plus how much one sensor's scale
  // moves run to run (FORUM: 0.6-0.8% low on one sensor over repeated turns, about 0.1%); drift after calibrating
  // 0.2-0.6 deg/min
  double imu_scale = 0, imu_scale_spread = 0.001, imu_drift = 0.4;

  // V5 Distance Sensor. VEX: "Below 200 mm the accuracy is approximately +/-15 mm, above 200 mm ... approximately
  // 5%". This sensor's scale error (fixed, the simulator's original 1.2%), its run-to-run spread in scale and offset
  // (mm), and the reading noise (a multiplier on 0.15 in + 1% of the distance, the simulator's original)
  double distance_scale = 0.012, distance_spread = 0.01, distance_offset_mm = 4, distance_noise = 1;

  // Pneumatics. FORUM: "you might expect 25 actuations and your pressure will have dropped to about 50 psi" (2 psi a
  // cycle, 1 per valve change); the tanks start up to this far under 100 psi (ESTIMATE: leaks, how well they were
  // pumped); valve and cylinder time, slower as the pressure drops (ESTIMATE: 30 ms at 100 psi), and its spread (ms)
  double air_start_psi = 5, piston_spread_ms = 8;
  double air_drop_psi = 1, piston_ms = 30;  // TIMING

  // TIMING. Distance sensor: how old a reading is (the simulator's original 40 ms; RW's distance_sensor_delay_msec).
  // FORUM (jpearman): "data from the motor (encoder position, etc.) is only received every 10ms", "Commands to the
  // motor are sent at 5ms intervals" - and the IMU's and rotation sensors' data reach the code every 10 ms too
  double distance_delay_ms = 40, data_period_ms = 10, command_period_ms = 5;

  bool on() const { return level > 0; }
  double error(double magnitude) const { return magnitude * level; }  // A random or bias magnitude at this level
  double timing(double value) const { return level > 0 ? value : 0; }

  // Sets realism.<name>; false if there's no such setting
  bool set(const std::string& name, double v) {
    struct Entry { const char* name; double RealismModel::*field; };
    static const Entry entries[] = {
        {"level", &RealismModel::level}, {"start_in", &RealismModel::start_in}, {"start_deg", &RealismModel::start_deg},
        {"wall_in", &RealismModel::wall_in}, {"element_in", &RealismModel::element_in}, {"object_in", &RealismModel::object_in},
        {"object_deg", &RealismModel::object_deg}, {"piece_mass", &RealismModel::piece_mass},
        {"piece_friction", &RealismModel::piece_friction}, {"load_delay_s", &RealismModel::load_delay_s},
        {"load_in", &RealismModel::load_in}, {"drive_gain", &RealismModel::drive_gain},
        {"drive_friction", &RealismModel::drive_friction}, {"traction", &RealismModel::traction},
        {"tile_friction", &RealismModel::tile_friction}, {"accel_noise", &RealismModel::accel_noise},
        {"tracker_scale", &RealismModel::tracker_scale}, {"tracker_slip", &RealismModel::tracker_slip},
        {"imu_scale", &RealismModel::imu_scale}, {"imu_scale_spread", &RealismModel::imu_scale_spread},
        {"imu_drift", &RealismModel::imu_drift}, {"distance_scale", &RealismModel::distance_scale},
        {"distance_spread", &RealismModel::distance_spread}, {"distance_offset_mm", &RealismModel::distance_offset_mm},
        {"distance_noise", &RealismModel::distance_noise}, {"air_start_psi", &RealismModel::air_start_psi},
        {"piston_spread_ms", &RealismModel::piston_spread_ms}, {"air_drop_psi", &RealismModel::air_drop_psi},
        {"piston_ms", &RealismModel::piston_ms}, {"distance_delay_ms", &RealismModel::distance_delay_ms},
        {"data_period_ms", &RealismModel::data_period_ms}, {"command_period_ms", &RealismModel::command_period_ms},
    };
    for (const Entry& e : entries)
      if (name == e.name) { this->*e.field = v; return true; }
    return false;
  }
};

// One random stream per effect, from the run's seed and the effect's name: turning one effect up, down or off leaves
// every other effect's draws the same
class RandomStream {
 public:
  RandomStream(unsigned seed, const char* name) {
    uint32_t h = 2166136261u;  // FNV-1a of the name
    for (const char* c = name; *c; c++) h = (h ^ (uint8_t)*c) * 16777619u;
    std::seed_seq seq{seed, h};
    gen_.seed(seq);
  }
  // Normal, sd sigma, clipped at 3 sigma and at +/-limit (0 = no limit)
  double gauss(double sigma, double limit = 0) {
    if (!(sigma > 0)) return 0;
    double v = std::clamp(normal_(gen_), -3.0, 3.0) * sigma;
    return limit > 0 ? std::clamp(v, -limit, limit) : v;
  }
  double uniform(double low, double high) { return low + (high - low) * std::uniform_real_distribution<double>(0, 1)(gen_); }

 private:
  std::mt19937 gen_;
  std::normal_distribution<double> normal_{0, 1};
};

}  // namespace rwsim
