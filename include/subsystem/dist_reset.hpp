#pragma once
#include "pros/distance.hpp"

// Distance sensor position reset, the way the EZ-Template autons used it.  left() / right() / front() / back() each
// give the wall's position minus how far the center of the robot is from the wall that sensor points at:
//
//     wall - (reading + offset) * cos(tilt)
//
// wall is RW's field_half_size (70.25 - the EZ-Template code had 72), reading is the sensor in inches (times RW's
// distance_sensor_scale), offset is how far the sensor sits from the center of rotation, and tilt is how far the
// robot is turned off the wall (the heading, folded to between -45 and 45).  At 0 / 90 / 180 / 270 the cos is 1 and
// it's just wall - (reading + offset).
//
// The number is always the size, never the sign.  Which axis it goes in (x or y) and whether it's + or - depends on
// which wall the sensor is facing, so you pick that.
//
// If a sensor is nullptr, isn't plugged in, or can't see a wall, you get back `fallback` instead, and an alert.
// Pass in what the value already is and it stays as is:
//
//     // facing 0, front toward the far wall, left side toward the left wall
//     y_pos = distReset.front(y_pos);
//     x_pos = -distReset.left(-x_pos);
//
// Every reset writes a DIST line in the log with how far it moved the number.  RW's own resetPositionFront() /
// Back() / Left() / Right() pick the wall and the sign by themselves, but log nothing.
class DistReset {
 public:
  DistReset(pros::Distance* leftSensor, double leftOffset,
            pros::Distance* rightSensor, double rightOffset,
            pros::Distance* frontSensor, double frontOffset,
            pros::Distance* backSensor, double backOffset);

  double left(double fallback);
  double right(double fallback);
  double front(double fallback);
  double back(double fallback);

  pros::Distance* leftSensor;  // nullptr if there isn't one
  pros::Distance* rightSensor;
  pros::Distance* frontSensor;
  pros::Distance* backSensor;

  double leftOffset;  // inches from the center of rotation to the sensor
  double rightOffset;
  double frontOffset;
  double backOffset;

 private:
  double read(const char* name, pros::Distance* sensor, double offset, double fallback);  // name is for the log
  // Center of the robot to the wall the sensor sees, in inches.  false if there's no good reading.
  bool toWall(pros::Distance* sensor, double offset, double& out);
};
