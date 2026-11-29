#pragma once
#include <cstdint>

// Only for telemetry.cpp and telemetry_checks.cpp - everything else uses telemetry.hpp
namespace telemetry_internal {

// telemetry.cpp
void alert(bool rumble, const char* fmt, ...) __attribute__((format(printf, 2, 3)));  // a problem, everywhere
void note(const char* kind, const char* fmt, ...) __attribute__((format(printf, 2, 3)));  // file + terminal

// telemetry_checks.cpp
void checksStart();                               // once, from Telemetry::start()
void checksRun(uint32_t now, int dtMs, char mode);  // every telemetry loop.  mode is A / D / X

}  // namespace telemetry_internal
