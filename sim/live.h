// Live driving (sim-main.cpp --live): the simulator runs on the wall clock, driven from sim/serve.py's driver page.
#pragma once

namespace rwsim {
  // From now on: the simulated clock keeps pace with the wall clock (slower when the physics can't keep up), the
  // controller reads the page's input from stdin, and stdout carries the stream (see sim/live.cpp). Call it with
  // the robot on its start pose (after startRecording); the robot code's own printing goes to stderr after it
  void startLive();
}
