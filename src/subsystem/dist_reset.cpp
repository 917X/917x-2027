#include "subsystem/dist_reset.hpp"

#include <cmath>
#include <cstdint>

#include "pros/error.h"
#include "rw/motor-control.h"
#include "subsystem/telemetry.hpp"

namespace {
constexpr double MM_PER_IN = 25.4;
constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;
constexpr std::int32_t NO_OBJECT = 9999;  // what get() gives when it can't see anything
}  // namespace

DistReset::DistReset(pros::Distance* leftSensor, double leftOffset,
                     pros::Distance* rightSensor, double rightOffset,
                     pros::Distance* frontSensor, double frontOffset,
                     pros::Distance* backSensor, double backOffset)
    : leftSensor(leftSensor),
      rightSensor(rightSensor),
      frontSensor(frontSensor),
      backSensor(backSensor),
      leftOffset(leftOffset),
      rightOffset(rightOffset),
      frontOffset(frontOffset),
      backOffset(backOffset) {}

double DistReset::left(double fallback) { return read("left", leftSensor, leftOffset, fallback); }
double DistReset::right(double fallback) { return read("right", rightSensor, rightOffset, fallback); }
double DistReset::front(double fallback) { return read("front", frontSensor, frontOffset, fallback); }
double DistReset::back(double fallback) { return read("back", backSensor, backOffset, fallback); }

// The SD log shows how far each reset moved the number - a big jump means odom had drifted that much (or the
// sensor saw something that isn't the wall).  The line goes to the file only; a missing reading is an alert.
double DistReset::read(const char* name, pros::Distance* sensor, double offset, double fallback) {
  double dist;
  if (!toWall(sensor, offset, dist)) {
    telemetry.alert("dist %s: no reading, kept %.2f", name, fallback);
    return fallback;
  }
  double value = field_half_size - dist;
  telemetry.log("DIST", "%s: %.2f -> %.2f (%+.2f)  wall %.1f in away", name, fallback, value, value - fallback, dist);
  return value;
}

bool DistReset::toWall(pros::Distance* sensor, double offset, double& out) {
  if (sensor == nullptr || !sensor->is_installed()) return false;

  std::int32_t mm = sensor->get();
  if (mm == PROS_ERR || mm <= 0 || mm >= NO_OBJECT) return false;

  // How far the robot is turned off square with the walls, between -45 and 45.
  // The sensors all point 0 / 90 / 180 / 270 off the front, so this is the same tilt
  // for every one of them.
  double tilt = std::remainder(getInertialHeading(), 90.0);

  out = (mm / MM_PER_IN * distance_sensor_scale + offset) * std::cos(tilt * DEG_TO_RAD);
  return true;
}
