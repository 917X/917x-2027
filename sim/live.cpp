// Live driving: the simulator paced to the wall clock, driven from the browser (sim/serve.py's /drive page).
//   stdin:  the controller, one line per change: "C seq lx ly rx ry buttons" - sticks -127 to 127 (+ = up, right),
//           buttons a bit mask, bit (button - E_CONTROLLER_DIGITAL_L1): L1 L2 R1 R2 UP DOWN LEFT RIGHT X B Y A.
//           When stdin closes (the server reset the robot or stopped), the simulator exits.
//   stdout: "H {...}" once (liveHeader: the field, the robot and its 3D world), then "S {...}" about 60 times a
//           second of wall clock: {"t": sim seconds, "rtf": sim seconds per wall second, "seq": the last controller
//           line taken, "state": liveState()}
#include "live.h"
#include "sim-engine.h"
#include "sim-hooks.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>

namespace rwsim {
namespace {

using Clock = std::chrono::steady_clock;
using Ms = std::chrono::duration<double, std::milli>;
const double MAX_LAG_MS = 25;     // Further behind the wall clock than this, the simulated clock slows instead of rushing
const double SEND_MS = 1000.0 / 60;

// The controller as the page last sent it, and the button edges the code hasn't asked about yet
std::mutex pad_lock;
int pad_axes[4] = {};
uint32_t pad_held = 0, pad_pressed = 0, pad_released = 0;
long pad_seq = 0;

FILE* stream = nullptr;
Clock::time_point anchor_wall, next_send;  // The simulated clock at anchor_sim was the wall clock at anchor_wall
double anchor_sim = 0, start_sim = 0;
std::deque<std::pair<Clock::time_point, double>> sent;  // (wall, simulated msec) of the last second's updates
double rtf = 1;

void readController() {
  char line[256];
  while (std::fgets(line, sizeof(line), stdin)) {
    long seq;
    int a[4];
    unsigned buttons;
    if (std::sscanf(line, "C %ld %d %d %d %d %u", &seq, &a[0], &a[1], &a[2], &a[3], &buttons) != 6) continue;
    std::lock_guard<std::mutex> lk(pad_lock);
    for (int k = 0; k < 4; k++) pad_axes[k] = std::clamp(a[k], -127, 127);
    pad_pressed |= buttons & ~pad_held;
    pad_released |= pad_held & ~buttons;
    pad_held = buttons;
    pad_seq = seq;
  }
  std::_Exit(0);
}

void afterStep() {
  double sim = nowMs();
  Clock::time_point wall = Clock::now(), due = anchor_wall + std::chrono::duration_cast<Clock::duration>(Ms(sim - anchor_sim));
  if (due > wall) {
    std::this_thread::sleep_until(due);
    wall = Clock::now();
  } else if (Ms(wall - due).count() > MAX_LAG_MS) {
    anchor_wall += std::chrono::duration_cast<Clock::duration>(Ms(Ms(wall - due).count() - MAX_LAG_MS));
  }
  if (wall < next_send) return;
  next_send += std::chrono::duration_cast<Clock::duration>(Ms(SEND_MS));
  if (next_send < wall) next_send = wall;
  sent.push_back({wall, sim});
  while (sent.size() > 2 && Ms(wall - sent.front().first).count() > 1000) sent.pop_front();
  double span = Ms(wall - sent.front().first).count();
  if (span > 200) rtf = (sim - sent.front().second) / span;
  long seq;
  {
    std::lock_guard<std::mutex> lk(pad_lock);
    seq = pad_seq;
  }
  std::string state = liveState();
  std::fprintf(stream, "S {\"t\":%.3f,\"rtf\":%.3f,\"seq\":%ld,\"state\":%s}\n", (sim - start_sim) / 1000.0, rtf, seq, state.c_str());
  std::fflush(stream);
}

int bit(int32_t button) { return button - 6; }  // E_CONTROLLER_DIGITAL_L1 = 6

}  // namespace

void startLive() {
  std::fflush(stdout);
  stream = fdopen(dup(1), "w");
  dup2(2, 1);
  std::string header = liveHeader();
  std::fprintf(stream, "H %s\n", header.c_str());
  std::fflush(stream);
  std::thread(readController).detach();
  anchor_wall = next_send = Clock::now();
  anchor_sim = start_sim = nowMs();
  goLive(afterStep);
}

int32_t controllerAnalog(int32_t channel) {
  std::lock_guard<std::mutex> lk(pad_lock);
  return channel >= 0 && channel < 4 ? pad_axes[channel] : 0;
}

bool controllerDigital(int32_t button) {
  int b = bit(button);
  std::lock_guard<std::mutex> lk(pad_lock);
  return b >= 0 && b < 12 && (pad_held >> b & 1);
}

bool controllerNewPress(int32_t button) {
  int b = bit(button);
  if (b < 0 || b >= 12) return false;
  std::lock_guard<std::mutex> lk(pad_lock);
  bool pressed = pad_pressed >> b & 1;
  pad_pressed &= ~(1u << b);
  return pressed;
}

bool controllerNewRelease(int32_t button) {
  int b = bit(button);
  if (b < 0 || b >= 12) return false;
  std::lock_guard<std::mutex> lk(pad_lock);
  bool released = pad_released >> b & 1;
  pad_released &= ~(1u << b);
  return released;
}

}  // namespace rwsim
