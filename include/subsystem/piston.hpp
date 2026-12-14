#pragma once
#include <atomic>

#include "pros/adi.hpp"

// A three-wire piston that remembers what it was last set to - pros::adi::DigitalOut can't be read back.
// reversed flips the output, for a piston plumbed the other way round.
class Piston {
 public:
  explicit Piston(char port, bool reversed = false) : out(port, reversed), reversed(reversed) {}

  void set(bool on) {
    out.set_value(reversed ? !on : on);
    state = on;
  }
  void toggle() { set(!get()); }
  bool get() const { return state; }

 private:
  pros::adi::DigitalOut out;
  bool reversed;
  std::atomic<bool> state{false};
};
