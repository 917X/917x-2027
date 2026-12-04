#!/usr/bin/env python3
"""Finds the claw's close distance for each speed from claw_speed_test() trials (see autons.cpp).

  python3 tools/claw_fit.py                      logs/claw_speed.csv and logs/claw_profile.csv, whichever are there:
                                                 which trials closed early or late, the line between early and good,
                                                 how the real close distance did, and the constants for autons.cpp
  python3 tools/claw_fit.py --margin-mm 20       sit further under that line
  python3 tools/claw_fit.py a.csv b.csv          other files

The two files: claw_speed.csv is the first version of the test, which closed on a curve of its own to find where closes
turn early (runs 338-345).  claw_profile.csv is the version after, which closes on the real close distance (ClawTrigger)
moved by an offset - 0 checks it as it is, negatives close later to find how late is too late.

How it works: a pin doesn't end up just anywhere in the claw.  Either it reaches the back (16-18 mm on the sensor) and
the jaws clamp it there - a good hold - or the jaws shut while it's still out front and clamp it by the tips (40+ mm,
and it often gets knocked over).  Runs 338-345 had nothing in between.  So each trial is good, early or late:
  early  held at --early-mm or further out (the tips), or knocked over without ever reaching the back
  late   knocked over after reaching the back - the claw shut too late to stop it.  Needs the trace file: without it a
         knocked pin counts as early
The trials are grouped by speed; in each group the early boundary sits between the furthest-out close that was still
good and the closest-in one that was early.  A straight line through those, minus --margin-mm, is the close distance to
use - the sensor only sends a new reading every 20-40 ms, so a close at speed can land up to ~40 mm off where it was
aimed.  Late trials only show where not to go below.

The trace file sits next to each file: claw_trace.csv for claw_speed.csv, claw_profile_trace.csv for claw_profile.csv.
"""

import argparse
import csv
import sys
from pathlib import Path

# Groups of measured speed (in/s).  The test's EZ speeds 20, 35, 50, 60, 75 reach ~9, 18, 29, 36, 46
SPEED_GROUPS = [(0, 14), (14, 24), (24, 33), (33, 41), (41, 70)]
# A reading this close after the close means the pin got to the claw's back (16-18 mm).  Early closes in runs 338-345
# never got under 40 mm, good ones always got to 15-19
BACK_MM = 25
DEFAULT_PATHS = ["logs/claw_speed.csv", "logs/claw_profile.csv"]


def trace_path(path):
    path = Path(path)
    if "claw_speed" in path.name:
        return path.with_name(path.name.replace("claw_speed", "claw_trace"))
    return path.with_name(path.stem + "_trace.csv")


def find_grip(samples, v_in_s):
    """The first fresh reading after the close where the pin stopped coming in at the robot's speed.
    samples: (ms after the close, reading).  The sensor repeats a reading until it has a new one, so only changes
    count.  Returns (reading, ms), or None if it never stopped while the robot was moving."""
    fresh = []
    for ms, mm in samples:
        if ms >= 0 and (not fresh or mm != fresh[-1][1]):
            fresh.append((ms, mm))
    for (ms0, mm0), (ms1, mm1) in zip(fresh, fresh[1:]):
        expected = v_in_s * 25.4 * (ms1 - ms0) / 1000.0
        if ms0 >= 40 and expected > 3 and (mm0 - mm1) < 0.3 * expected:
            return mm0, ms0
    return None


def load_trace(path):
    """{(run, trial): [(ms, reading), ...]} - empty if there's no trace file"""
    by_trial = {}
    if not Path(path).exists():
        return by_trial
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            try:
                by_trial.setdefault((int(r["run"]), int(r["trial"])), []).append((int(r["ms"]), int(r["claw_mm"])))
            except (KeyError, ValueError):
                continue
    return by_trial


def load(path):
    trials = []
    traces = load_trace(trace_path(path))
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            try:
                t = {
                    "file": Path(path).name,
                    "run": int(r["run"]),
                    "trial": int(r["trial"]),
                    "offset_mm": int(r["offset_mm"]),
                    "closed_at_mm": int(r["closed_at_mm"]),
                    "v": float(r["robot_in_s"]),
                    "held_mm": int(r["held_mm"]),
                    "result": r["result"],
                }
            except (KeyError, ValueError):
                print(f"skipping a line that doesn't read: {r}", file=sys.stderr)
                continue
            t["trace"] = traces.get((t["run"], t["trial"]))
            trials.append(t)
    return trials


def classify(t, early_mm):
    """'good', 'early' or 'late' - see the top of the file"""
    if t["result"] != "held":
        after = [mm for ms, mm in t["trace"] or [] if 0 <= ms <= 400]
        return "late" if after and min(after) <= BACK_MM else "early"
    return "early" if t["held_mm"] >= early_mm else "good"


def line_fit(points):
    """Least squares a + b*v through (v, mm).  None without 2 different speeds"""
    n = len(points)
    mv = sum(v for v, _ in points) / n
    md = sum(d for _, d in points) / n
    sxx = sum((v - mv) ** 2 for v, _ in points)
    if sxx == 0:
        return None
    b = sum((v - mv) * (d - md) for v, d in points) / sxx
    return md - b * mv, b


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="*", help="default: " + " and ".join(DEFAULT_PATHS) + ", whichever are there")
    ap.add_argument("--early-mm", type=int, default=30,
                    help="held at or over this counts as clamped by the tips (default 30 - the back reads 16-18)")
    ap.add_argument("--margin-mm", type=float, default=15, help="how far under the early/good line to close (default 15)")
    args = ap.parse_args()

    paths = args.paths or [p for p in DEFAULT_PATHS if Path(p).exists()]
    missing = [p for p in paths if not Path(p).exists()]
    if not paths or missing:
        sys.exit(f"{', '.join(missing or DEFAULT_PATHS)} not found - copy /usd/claw_profile.csv and "
                 "/usd/claw_profile_trace.csv off the SD card into logs/")
    trials = [t for p in paths for t in load(p) if t["result"] != "no_pin"]
    if not trials:
        sys.exit(f"no trials that saw a pin in {', '.join(paths)}")
    for t in trials:
        t["kind"] = classify(t, args.early_mm)

    print(f"{len(trials)} trials that saw a pin, from {', '.join(paths)}\n")
    print("  in/s  closed at  gripped          held")
    for t in sorted(trials, key=lambda t: (t["v"], t["closed_at_mm"])):
        grip = find_grip(t["trace"], t["v"]) if t["trace"] else None
        grip_text = f"{grip[0]:3d} mm at {grip[1]:3d} ms" if grip else " " * 16
        held = "knocked" if t["result"] != "held" else f"{t['held_mm']} mm"
        kind = t["kind"].upper() if t["kind"] != "good" else "good"
        print(f"  {t['v']:4.0f}  {t['closed_at_mm']:6d} mm  {grip_text}  {held:8s} {kind}")

    print("\nBy speed - the furthest-out good close and the closest-in early one, and the furthest-out late one:")
    boundary = []
    for lo, hi in SPEED_GROUPS:
        group = [t for t in trials if lo <= t["v"] < hi]
        if not group:
            continue
        good = [t["closed_at_mm"] for t in group if t["kind"] == "good"]
        early = [t["closed_at_mm"] for t in group if t["kind"] == "early"]
        late = [t["closed_at_mm"] for t in group if t["kind"] == "late"]
        v = sum(t["v"] for t in group) / len(group)
        text = (f"  {lo:2d}-{hi:<2d} in/s ({len(group)} trials, ~{v:.0f} in/s):  "
                f"good {min(good) if good else '-'}-{max(good) if good else '-'}, early from {min(early) if early else '-'}")
        if late:
            text += f", late up to {max(late)}"
        if good and early:
            if max(good) < min(early):
                boundary.append((v, (max(good) + min(early)) / 2))
                text += f"  -> line at {boundary[-1][1]:.0f}"
            else:
                text += "  -> overlap, left out (the sensor's 20-40 ms readings blur it at speed)"
        else:
            text += "  -> needs both a good and an early trial for the line"
        print(text)

    profile = [t for t in trials if t["file"] != "claw_speed.csv"]
    if profile:
        print("\nThe real close distance, by offset (0 = as it is, negative = later):")
        for offset in sorted({t["offset_mm"] for t in profile}, reverse=True):
            at = [t for t in profile if t["offset_mm"] == offset]
            counts = ", ".join(f"{sum(t['kind'] == k for t in at)} {k}" for k in ("good", "early", "late"))
            bad = [f"{t['kind']} at {t['v']:.0f} in/s" for t in sorted(at, key=lambda t: t["v"]) if t["kind"] != "good"]
            print(f"  {offset:+4d} mm: {counts}" + (f"  ({', '.join(bad)})" if bad else ""))

    fit = line_fit(boundary) if len(boundary) >= 2 else None
    if fit is None:
        sys.exit("\nNeed a good and an early trial in at least 2 speed groups for a line - run claw_speed_test() more")
    a, b = fit
    print(f"\nEarly/good line: {a:.0f} mm + {b:.2f} mm per in/s  (from {len(boundary)} speed groups)")
    for v, d in boundary:
        print(f"  ~{v:.0f} in/s: {d:.0f} measured, line says {a + b * v:.0f}")

    grab_mm = round(a - args.margin_mm)
    lead_s = b / 25.4
    print(f"\nClose distance, {args.margin_mm:g} mm under the line:")
    for v in (0, 10, 20, 30, 40, 46):
        print(f"  {v:2d} in/s -> {grab_mm + v * 25.4 * lead_s:4.0f} mm")
    close_at = lambda t: grab_mm + t["v"] * 25.4 * lead_s
    wrong_early = [t for t in trials if t["kind"] == "early" and t["closed_at_mm"] <= close_at(t)]
    if wrong_early:
        print(f"\n{len(wrong_early)} early trials closed under that already: " +
              ", ".join(f"{t['closed_at_mm']} mm at {t['v']:.0f} in/s" for t in wrong_early))
    wrong_late = [t for t in trials if t["kind"] == "late" and t["closed_at_mm"] >= close_at(t)]
    if wrong_late:
        print(f"\n{len(wrong_late)} late trials closed at or over that - too late with this margin, try a smaller one: " +
              ", ".join(f"{t['closed_at_mm']} mm at {t['v']:.0f} in/s" for t in wrong_late))
    print("\nautons.cpp (CLAW_GRAB_MM + how far the robot drives in CLAW_LEAD_S):")
    print(f"  CLAW_GRAB_MM = {grab_mm}")
    print(f"  CLAW_LEAD_S = {lead_s:.3f}")


if __name__ == "__main__":
    main()
