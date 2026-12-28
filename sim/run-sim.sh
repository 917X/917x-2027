#!/bin/sh
# Builds the simulator from your RW-Template code and runs an autonomous routine on a
# simulated robot and field. Writes an HTML replay to sim/out/.
# Usage: sh sim/run-sim.sh "Auton Name" [options]     (sh sim/run-sim.sh --help for options)
#        sh sim/run-sim.sh --serve ["Auton Name"] [options]   live tuning in the browser (sim/serve.py)
#        sh sim/run-sim.sh "Auton Name" --seeds 1-20 [--need PINS] [--jobs N] [options]
#                         Many runs, one per seed (field setup, sensor errors, noise: sim/realism.h), side by side:
#                         each seed's placed pins, and how often it placed at least PINS (default: the most any
#                         seed placed). Replays and logs in sim/out/seeds/
set -e
cd "$(dirname "$0")/.."
if [ "$1" = "--serve" ]; then
  shift
  exec python3 sim/serve.py "$@"
fi
# --seeds, --need and --jobs are this script's; the rest go to the simulator
SEEDS="" NEED="" JOBS="" take=""
for arg do
  shift
  case "$take" in
    --seeds) SEEDS=$arg; take=""; continue ;;
    --need) NEED=$arg; take=""; continue ;;
    --jobs) JOBS=$arg; take=""; continue ;;
  esac
  case "$arg" in
    --seeds|--need|--jobs) take=$arg; continue ;;
  esac
  set -- "$@" "$arg"
done
. sim/find-compiler.sh
mkdir -p sim/build sim/out/sdcard

# Jolt Physics, for the 3D world: downloaded and built once into sim/deps (about a minute)
JOLT_VERSION=5.7.0
JOLT_DIR="sim/deps/JoltPhysics-$JOLT_VERSION"
JOLT_BUILD=sim/deps/jolt-build
if [ ! -f "$JOLT_BUILD/libJolt.a" ]; then
  echo "Building Jolt Physics $JOLT_VERSION (only the first time)..."
  mkdir -p sim/deps
  [ -d "$JOLT_DIR" ] || curl -sfL "https://github.com/jrouwe/JoltPhysics/archive/refs/tags/v$JOLT_VERSION.tar.gz" | tar xz -C sim/deps
  cmake -S "$JOLT_DIR/Build" -B "$JOLT_BUILD" -DCMAKE_CXX_COMPILER="$(command -v "$CXX")" -DCMAKE_BUILD_TYPE=Distribution \
    -DCROSS_PLATFORM_DETERMINISTIC=ON -DINTERPROCEDURAL_OPTIMIZATION=OFF -DENABLE_OBJECT_STREAM=OFF \
    -DFLOATING_POINT_EXCEPTIONS_ENABLED=OFF -DGENERATE_DEBUG_SYMBOLS=OFF -DENABLE_ALL_WARNINGS=OFF -DCPP_EXCEPTIONS_ENABLED=ON \
    -DCPP_RTTI_ENABLED=ON -DUSE_ASSERTS=OFF -DJPH_USE_MTL=OFF -DJPH_USE_VK=OFF -DJPH_USE_DX12=OFF -DENABLE_INSTALL=OFF \
    -DTARGET_UNIT_TESTS=OFF -DTARGET_HELLO_WORLD=OFF -DTARGET_PERFORMANCE_TEST=OFF -DTARGET_SAMPLES=OFF -DTARGET_VIEWER=OFF \
    > sim/deps/jolt-cmake.log 2>&1
  cmake --build "$JOLT_BUILD" --target Jolt -j 8 > sim/deps/jolt-build.log 2>&1
fi
# The simulator must see Jolt's headers exactly as Jolt was built
JOLT_FLAGS="$(sed -n 's/^CXX_DEFINES = //p' "$JOLT_BUILD/CMakeFiles/Jolt.dir/flags.make") -ffp-contract=off -I $JOLT_DIR"

# The robot's CAD -> collision shapes, again whenever the CAD or robot-body.txt is newer
CAD=$(sed -n 's/^cad\.file *= *\([^ #]*\).*/\1/p' sim/robot-body.txt 2>/dev/null)
if [ -n "$CAD" ] && [ -f "sim/$CAD" ]; then
  if [ ! -f sim/robot-shapes.txt ] || [ "sim/$CAD" -nt sim/robot-shapes.txt ] || [ sim/robot-body.txt -nt sim/robot-shapes.txt ]; then
    python3 sim/import-cad.py
  fi
fi

# One build at a time: the live server (--serve) may be rebuilding. A lock left by a killed build is broken after 5 min
waited=0
while ! mkdir sim/build/.lock 2>/dev/null; do
  [ $waited -eq 0 ] && echo "Waiting for another simulator build to finish..."
  waited=$((waited + 1))
  if [ $waited -gt 600 ]; then rmdir sim/build/.lock; waited=0; fi
  sleep 0.5
done
trap 'rmdir sim/build/.lock 2>/dev/null' EXIT INT TERM
# Rebuild only when a source file changed since the last build started (settings like robot-body.txt are read when it
# runs).  sim/build/built-from is touched as a build starts, so a file saved while it compiles still counts
STALE=yes
if [ -x sim/build/rw-sim ] && [ -f sim/build/built-from ]; then
  STALE=$(find src include custom sim \( -path sim/build -o -path sim/deps -o -path sim/out \) -prune -o \
    \( -name '*.cpp' -o -name '*.c' -o -name '*.h' -o -name '*.hpp' -o -name run-sim.sh \) -newer sim/build/built-from -print 2>/dev/null | head -1)
fi
[ -n "$STALE" ] && touch sim/build/built-from.next
if [ -z "$STALE" ]; then
  :
elif [ -f project.pros ]; then
  # A PROS project: your src/ files and RW's code (src/rw/, the same files the robot build compiles).
  # Your include/ folder is copied to sim/build/include without PROS's own headers, and each
  # of those is replaced with one that includes the simulator's stand-in, sim/pros/pros-sim.h
  rm -rf sim/build/include sim/build/pros
  mkdir -p sim/build/include sim/build/pros/pros
  for entry in include/*; do
    case "$entry" in
      include/api.h|include/pros) ;;
      *) cp -R "$entry" sim/build/include/ ;;
    esac
  done
  for header in include/api.h include/pros/*; do
    case "$header" in
      # Just names and numbers, so the stand-in uses the real ones
      include/pros/error.h|include/pros/colors.h|include/pros/colors.hpp) cp "$header" sim/build/pros/pros/ ;;
      *) echo '#include "pros-sim.h"' > "sim/build/pros/${header#include/}" ;;
    esac
  done
  SOURCES=$(find src -name '*.cpp' ! -path 'src/rw/*' | sort)
  "$CXX" -std=gnu++20 -O2 -w $CXXFLAGS $JOLT_FLAGS -DRW_SIM_PROS -I sim/build/include -I sim/build/include/rw -I sim/build/pros -I sim/pros -I sim \
    $SOURCES src/rw/*.cpp sim/sim-engine.cpp sim/physics3d.cpp sim/sim-main.cpp sim/live.cpp "$JOLT_BUILD/libJolt.a" -o sim/build/rw-sim.new -pthread
else
  # Everything the robot runs, except src/vexcode/main.cpp (the simulator has its own main)
  SOURCES=""
  for file in src/*.cpp src/vexcode/*.cpp custom/src/*.cpp; do
    [ "$file" = "src/vexcode/main.cpp" ] || SOURCES="$SOURCES $file"
  done
  "$CXX" -std=c++17 -O2 -w $CXXFLAGS $JOLT_FLAGS -I include -I sim/vex -I sim $SOURCES sim/sim-engine.cpp sim/physics3d.cpp sim/sim-main.cpp sim/live.cpp \
    "$JOLT_BUILD/libJolt.a" -o sim/build/rw-sim.new -pthread
fi
# Renamed into place, not written over: a simulator already running from the old one keeps it
[ -n "$STALE" ] && mv -f sim/build/rw-sim.new sim/build/rw-sim && mv sim/build/built-from.next sim/build/built-from
rmdir sim/build/.lock 2>/dev/null || true
trap - EXIT INT TERM
[ -z "$SEEDS" ] && exec sim/build/rw-sim "$@"

# Many seeds: run them a few at a time, then line them up
OUT=sim/out/seeds
mkdir -p "$OUT"
JOBS=${JOBS:-$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)}
LIST=""
for part in $(echo "$SEEDS" | tr ',' ' '); do
  case "$part" in
    *-*) LIST="$LIST $(seq "${part%-*}" "${part#*-}")" ;;
    *) LIST="$LIST $part" ;;
  esac
done
running=0
for seed in $LIST; do
  sim/build/rw-sim "$@" --seed "$seed" --out "$OUT/seed-$seed.html" > "$OUT/seed-$seed.txt" 2>&1 &
  running=$((running + 1))
  if [ "$running" -ge "$JOBS" ]; then wait; running=0; fi
done
wait
for seed in $LIST; do
  echo "$seed"
  cat "$OUT/seed-$seed.txt"
  echo "END"
done | awk -v need="$NEED" -v out="$OUT" '
  /^[0-9]+$/ && !inrun { inrun = 1; seed = $1; pins = 0; cups = 0; ended = "?"; tipped = ""; err = ""; next }
  / after [0-9.]+ s \(/ { match($0, /after [0-9.]+ s \([^)]*\)/); ended = substr($0, RSTART + 6, RLENGTH - 6) }
  /Largest position error/ { err = $(NF - 4) }
  /Robot tipped over at/ { tipped = $(NF - 1) " s" }
  /Field: / { if ($0 !~ /nothing placed/) { pins = $2 + 0; cups = $5 + 0 } }
  /^END$/ {
    n++; S[n] = seed; P[n] = pins; C[n] = cups; E[n] = ended; T[n] = tipped; R[n] = err
    if (pins > best) best = pins
    total += pins; inrun = 0; next
  }
  END {
    if (n == 0) exit 1
    if (need == "") need = best
    printf "\n%6s %5s %5s  %-26s %9s  %s\n", "seed", "pins", "cups", "ended", "max error", "tipped over"
    for (i = 1; i <= n; i++) {
      printf "%6s %5d %5d  %-26s %6s in  %s\n", S[i], P[i], C[i], E[i], R[i], T[i]
      if (P[i] >= need) ok++
      if (T[i] != "") tips++
    }
    printf "\n%d seeds: %.1f pins placed on average (%d to %d). At least %d pins: %d of %d (%.0f%%). Tipped over: %d\n",
           n, total / n, min(P, n), best, need, ok, n, 100 * ok / n, tips
    printf "Replays and logs: %s/seed-N.html, seed-N.txt\n", out
  }
  function min(a, n,   i, m) { m = a[1]; for (i = 2; i <= n; i++) if (a[i] < m) m = a[i]; return m }'
