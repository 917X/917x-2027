#!/usr/bin/env python3
"""Strat parser and telemetry correlator.

Parses autonomous strategies directly from src/autons.cpp (functions, steps, programmed
points/angles/drives, expected grabs, scores, lift levels, and distance resets) and
correlates them with a recorded telemetry CSV to detect:
  - which strat ran and whether it completed or stopped early (listing unreached steps)
  - where the strat first failed (step name + exact src/autons.cpp line numbers)
  - whether any programmed point / heading / drive distance was off (actual vs target)
  - missed pin grabs (claw closed with claw_mm >= 100 or autoclose timeout)
  - empty scores (claw opened with no pin in claw, traced back to the missed grab or drop)
  - dropped pins, lift/arm timeouts, distance reset jumps, jolts, skids, stalls, and low battery
  - ranked possible causes and concrete fixes for each failure

Can also be run standalone from the terminal:
  python tools/strat_analyzer.py logs/run_0122.csv
"""

import bisect
import csv
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
AUTONS_PATH = ROOT / "src" / "autons.cpp"

# Thresholds aligned with telemetry.hpp / runviewer/app.js
CLAW_HOLD_MM = 100.0
CLAW_LOST_MM = 200.0
POINT_WARN_IN = 1.5
POINT_FAIL_IN = 5.0
GRAB_POINT_WARN_IN = 1.5
ANGLE_WARN_DEG = 3.0
ANGLE_FAIL_DEG = 15.0
DRIVE_ASYM_IN = 2.5
DIST_JUMP_WARN_IN = 2.5
DIST_JUMP_FAIL_IN = 5.0
JOLT_G = 0.8
SLIDE_IN = 1.0
TILT_DEG = 4.0
PUSH_MA = 1500.0
PUSH_RPM = 15.0
PUSH_S = 0.3
BATT_LOW_PCT = 70.0
BATT_SAG_MV = 11000.0
HOT_C = 55.0

STEP_RE = re.compile(r"^step (\d+): (.*?) \|")
MOVE_RE = re.compile(r"^(\w+) to (\S+),(\S+) hdg (\S+)\s+from ([-\d.]+),([-\d.]+),([-\d.]+)(?:\s+\((?:turn )?([-\d.]+))?")
STOP_RE = re.compile(r"^stop (\d+)\s+(\S+)\s+err ([-\d.]+)(?: / ([-\d.]+))?")
CLAW_SEES_RE = re.compile(r"claw (OPEN|CLOSED)\s+\(sees (\d+) mm\)")
DIST_MOVE_RE = re.compile(r"^(\w+):\s+[-\d.]+\s+->\s+[-\d.]+\s+\(([+-]?\d+(?:\.\d+)?)\)")
WALL_RESET_RE = re.compile(r"wall reset(?::| snapped) theta ([-\d.]+) -> ([-\d.]+)")
SCORE_RE = re.compile(r"^score #(\d+) from (\S+)(?:\s+(front|back))?\s+lift ([-\d.]+)")

NUM = r"[-+]?(?:\d+\.?\d*|\.\d+)"


def num(v):
    try:
        f = float(v)
        return f if math.isfinite(f) else math.nan
    except (TypeError, ValueError):
        return math.nan


def fin(v):
    return v is not None and isinstance(v, (int, float)) and math.isfinite(v)


def r2(v):
    return round(v, 2) if fin(v) else None


def r1(v):
    return round(v, 1) if fin(v) else None


def ang_diff(a, b):
    return (a - b + 540.0) % 360.0 - 180.0


def norm_step_name(name):
    return re.sub(r"-?\d+(?:\.\d+)?", "#", name or "").strip().lower()


# ---------------------------------------------------------------------------
# Parse src/autons.cpp -> structured Strat Specs
# ---------------------------------------------------------------------------

def strip_cpp_comments_keep_lines(src):
    """Remove /* ... */ and // ... comments while keeping exact line numbers intact."""
    out = []
    i = 0
    n = len(src)
    in_block = False
    in_line = False
    in_str = False
    while i < n:
        ch = src[i]
        nxt = src[i + 1] if i + 1 < n else ""
        if in_block:
            if ch == "*" and nxt == "/":
                out.append("  ")
                i += 2
                in_block = False
            else:
                out.append("\n" if ch == "\n" else " ")
                i += 1
        elif in_line:
            if ch == "\n":
                out.append("\n")
                in_line = False
            else:
                out.append(" ")
            i += 1
        elif in_str:
            out.append(ch)
            if ch == "\\" and i + 1 < n:
                out.append(nxt)
                i += 2
            elif ch == '"':
                in_str = False
                i += 1
            else:
                i += 1
        else:
            if ch == '"':
                in_str = True
                out.append(ch)
                i += 1
            elif ch == "/" and nxt == "*":
                in_block = True
                out.append("  ")
                i += 2
            elif ch == "/" and nxt == "/":
                in_line = True
                out.append("  ")
                i += 2
            else:
                out.append(ch)
                i += 1
    return "".join(out)


def _extract_step_commands(lines, line_offset):
    """Extract programmed targets, grabs, scores, lift levels, and resets from a step's C++ lines."""
    targets = []
    expects_grab = False
    expects_score = False
    expects_reset = False
    expected_lift = None

    for rel_idx, raw in enumerate(lines):
        ln = line_offset + rel_idx
        s = raw.strip()
        if not s:
            continue

        # Point-to-point odom moves: pid_odom_ptp_set({{x, y}, fwd/rev, ...}) or pid_odom_set({{x, y}, ...})
        m = re.search(rf"pid_odom(?:_ptp)?_set\(\s*\{{\s*\{{\s*({NUM})\s*,\s*({NUM})(?:\s*,\s*({NUM}))?\s*\}}\s*,\s*(fwd|rev)", s)
        if m:
            targets.append({
                "kind": "PTP", "x": float(m.group(1)), "y": float(m.group(2)),
                "dir": m.group(4), "line": ln,
                "label": f"PTP {m.group(4)} to ({float(m.group(1)):.1f}, {float(m.group(2)):.1f})",
            })

        # skills_drive_to(x, y, ...) / skills_front_place(x, y)
        m = re.search(rf"(skills_drive_to|skills_front_place)\(\s*({NUM})\s*,\s*({NUM})", s)
        if m:
            targets.append({
                "kind": "DRIVE", "x": float(m.group(2)), "y": float(m.group(3)),
                "dir": "fwd", "line": ln,
                "label": f"{m.group(1)}({float(m.group(2)):.1f}, {float(m.group(3)):.1f})",
            })

        # pid_turn_set({x, y}, fwd/rev, ...)
        m = re.search(rf"pid_turn_set\(\s*\{{\s*({NUM})\s*,\s*({NUM})\s*\}}\s*,\s*(fwd|rev)", s)
        if m:
            targets.append({
                "kind": "TURN_PT", "x": float(m.group(1)), "y": float(m.group(2)),
                "dir": m.group(3), "line": ln,
                "label": f"Turn {m.group(3)} toward ({float(m.group(1)):.1f}, {float(m.group(2)):.1f})",
            })
        else:
            # pid_turn_set(angle, ...)
            m = re.search(rf"pid_turn_set\(\s*({NUM})\s*(?:_deg)?\s*,", s)
            if m:
                targets.append({
                    "kind": "TURN", "theta": float(m.group(1)), "line": ln,
                    "label": f"Turn to {float(m.group(1)):.1f}°",
                })

        # pid_swing_set(ez::LEFT_SWING/RIGHT_SWING, angle, ...)
        m = re.search(rf"pid_swing_set\(\s*(?:ez::)?(LEFT_SWING|RIGHT_SWING)\s*,\s*({NUM})", s)
        if m:
            targets.append({
                "kind": "SWING", "theta": float(m.group(2)), "line": ln,
                "label": f"{m.group(1).replace('_', ' ').title()} to {float(m.group(2)):.1f}°",
            })

        # pid_drive_set(dist, ...) or skills_back_into_goal(dist, ...)
        m = re.search(rf"(?:pid_drive_set|skills_back_into_goal)\(\s*({NUM})\s*(?:_in)?\s*[,\)]", s)
        if m:
            d = float(m.group(1))
            targets.append({
                "kind": "DRIVE", "dist": d, "line": ln,
                "label": f"Drive {d:+.1f} in",
            })

        # skills_grab_matchload(x, {bx, by}, ...)
        m = re.search(rf"skills_grab_matchload\(\s*({NUM})\s*,\s*\{{\s*({NUM})\s*,\s*({NUM})\s*\}}", s)
        if m:
            expects_grab = True
            targets.append({
                "kind": "GRAB", "x": float(m.group(1)), "y": -62.0, "line": ln,
                "label": f"Grab matchload at x={float(m.group(1)):.1f}, pull to ({float(m.group(2)):.1f}, {float(m.group(3)):.1f})",
            })

        if "claw_autoclose(" in s or re.search(r"\bclaw\.set\(\s*false\s*\)", s):
            expects_grab = True
        if "lift.score(" in s or "release_pin(" in s:
            expects_score = True
        if "distReset." in s:
            expects_reset = True

        m = re.search(r"Lift::(LEVEL_[1-5]|MATCHLOADING|FLOORPIN|LOADING|ZERO)", s)
        if m:
            expected_lift = m.group(1)

    return {
        "targets": targets,
        "expectsGrab": expects_grab,
        "expectsScore": expects_score,
        "expectsReset": expects_reset,
        "expectedLift": expected_lift,
    }


def _parse_matchload_helper(clean_lines):
    """Find matchload_skillz() line range and goal coordinates from src/autons.cpp."""
    start = end = None
    goal1_pt = (32.0, -44.25)
    goal1_drive = -30.0
    goal2_back_pt = (49.5, -30.0)
    goal2_back_drive = -22.0
    goal2_front_pt = (50.5, -31.0)
    approach_pt = (61.0, -48.0)

    for idx, line in enumerate(clean_lines):
        if re.match(r"^\s*void\s+matchload_skillz\s*\(", line):
            start = idx + 1
            depth = 0
            opened = False
            for j in range(idx, len(clean_lines)):
                depth += clean_lines[j].count("{") - clean_lines[j].count("}")
                if "{" in clean_lines[j]:
                    opened = True
                if opened and depth == 0:
                    end = j + 1
                    break
            break

    if start and end:
        body = "\n".join(clean_lines[start - 1:end])
        m = re.search(rf"pid_odom_ptp_set\(\{{\{{\s*({NUM})\s*,\s*({NUM})\s*\}},\s*approach_dir", body)
        if m:
            approach_pt = (float(m.group(1)), float(m.group(2)))
        m = re.search(rf"if\s*\(\s*goal\s*==\s*1\s*\).*?pid_turn_set\(\{{\s*({NUM})\s*,\s*({NUM})\s*\}}", body, re.S)
        if m:
            goal1_pt = (float(m.group(1)), float(m.group(2)))
        m = re.search(rf"if\s*\(\s*goal\s*==\s*1\s*\).*?(?:skills_back_into_goal|pid_drive_set)\(\s*({NUM})", body, re.S)
        if m:
            goal1_drive = float(m.group(1))
        m = re.search(rf"else\s+if\s*\(\s*back\s*\).*?pid_turn_set\(\{{\s*({NUM})\s*,\s*({NUM})\s*\}}", body, re.S)
        if m:
            goal2_back_pt = (float(m.group(1)), float(m.group(2)))
        m = re.search(rf"else\s+if\s*\(\s*back\s*\).*?(?:skills_back_into_goal|pid_drive_set)\(\s*({NUM})", body, re.S)
        if m:
            goal2_back_drive = float(m.group(1))
        m = re.search(rf"else\s*\{{[^}}]*pid_turn_set\(\{{\s*({NUM})\s*,\s*({NUM})\s*\}}", body, re.S)
        if m:
            goal2_front_pt = (float(m.group(1)), float(m.group(2)))

    return {
        "lineStart": start, "lineEnd": end, "approach": approach_pt,
        "goal1Pt": goal1_pt, "goal1Drive": goal1_drive,
        "goal2BackPt": goal2_back_pt, "goal2BackDrive": goal2_back_drive,
        "goal2FrontPt": goal2_front_pt,
    }


class StratCatalog:
    """Live-cached parser for src/autons.cpp."""

    def __init__(self, path=AUTONS_PATH):
        self.path = Path(path)
        self._mtime = None
        self._strats = {}

    def get(self):
        try:
            st = self.path.stat()
        except OSError:
            return {}
        if self._mtime == st.st_mtime and self._strats:
            return self._strats
        self._strats = parse_autons_cpp(self.path)
        self._mtime = st.st_mtime
        return self._strats


def parse_autons_cpp(path=AUTONS_PATH):
    """Parse every auton strat function in src/autons.cpp into a dict keyed by function name."""
    raw = Path(path).read_text(encoding="utf-8", errors="replace")
    clean = strip_cpp_comments_keep_lines(raw)
    clean_lines = clean.splitlines()
    ml_info = _parse_matchload_helper(clean_lines)

    strats = {}
    fn_re = re.compile(r"^\s*void\s+(\w+)\s*\(\s*\)\s*\{")
    i = 0
    n = len(clean_lines)
    while i < n:
        m = fn_re.match(clean_lines[i])
        if not m:
            i += 1
            continue
        fn_name = m.group(1)
        start_ln = i + 1
        depth = 0
        opened = False
        end_idx = i
        for j in range(i, n):
            depth += clean_lines[j].count("{") - clean_lines[j].count("}")
            if "{" in clean_lines[j]:
                opened = True
            if opened and depth == 0:
                end_idx = j
                break
        end_ln = end_idx + 1
        body_lines = clean_lines[i:end_idx + 1]
        body_text = "\n".join(body_lines)
        i = end_idx + 1

        # Skip non-auton helpers / constants
        if fn_name in ("default_constants", "measure_offsets") or ("chassis." not in body_text and "telemetry.step" not in body_text):
            continue

        start_pose = None
        mp = re.search(rf"odom_pose_set\(\s*\{{\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\}}\s*\)", body_text)
        if mp:
            start_pose = [float(mp.group(1)), float(mp.group(2)), float(mp.group(3))]
        else:
            mp = re.search(rf"odom_xyt_set\(\s*({NUM})(?:_in)?\s*,\s*({NUM})(?:_in)?\s*,\s*({NUM})(?:_deg)?\s*\)", body_text)
            if mp:
                start_pose = [float(mp.group(1)), float(mp.group(2)), float(mp.group(3))]

        # Split function body into ordered expected steps
        steps = []
        cur_step = None

        def flush_step():
            nonlocal cur_step
            if cur_step is None:
                return
            info = _extract_step_commands(cur_step["lines"], cur_step["lineStart"])
            name_low = cur_step["name"].lower()
            # Heuristic: steps named "release ..." or "matchload ... level 0" open the claw to score without lift.score()
            if ("release" in name_low or "goal" in name_low) and any("claw.set(true)" in ln for ln in cur_step["lines"]):
                info["expectsScore"] = True
            steps.append({
                "index": len(steps),
                "name": cur_step["name"],
                "norm": norm_step_name(cur_step["name"]),
                "lineStart": cur_step["lineStart"],
                "lineEnd": cur_step["lineEnd"],
                **info,
            })
            cur_step = None

        for rel, line in enumerate(body_lines):
            ln = start_ln + rel
            ms = re.search(r'telemetry\.step\(\s*"([^"]+)"\s*\)', line)
            mml = re.search(r"matchload_skillz\(\s*(true|false)\s*,\s*(\d+)\s*(?:,\s*(\d+))?\s*\)", line)
            if ms:
                flush_step()
                cur_step = {"name": ms.group(1), "lineStart": ln, "lineEnd": ln, "lines": [line]}
            elif mml:
                flush_step()
                back = mml.group(1) == "true"
                goal = int(mml.group(2))
                level = int(mml.group(3)) if mml.group(3) else 3
                eff_back = True if goal == 1 else back
                sname = f"matchload goal {goal} {'back' if eff_back else 'front'} level {level}"
                targets = [
                    {"kind": "PTP", "x": ml_info["approach"][0], "y": ml_info["approach"][1], "line": ln,
                     "label": f"Approach matchloader ({ml_info['approach'][0]:.1f}, {ml_info['approach'][1]:.1f})"},
                    {"kind": "TURN", "theta": 180.0, "line": ln, "label": "Turn to 180.0°"},
                ]
                if goal == 1:
                    targets.append({"kind": "TURN_PT", "x": ml_info["goal1Pt"][0], "y": ml_info["goal1Pt"][1], "dir": "rev", "line": ln,
                                    "label": f"Turn rev toward goal 1 ({ml_info['goal1Pt'][0]:.1f}, {ml_info['goal1Pt'][1]:.1f})"})
                    targets.append({"kind": "DRIVE", "dist": ml_info["goal1Drive"], "line": ln,
                                    "label": f"Back into goal 1 ({ml_info['goal1Drive']:.1f} in)"})
                elif eff_back:
                    targets.append({"kind": "TURN_PT", "x": ml_info["goal2BackPt"][0], "y": ml_info["goal2BackPt"][1], "dir": "rev", "line": ln,
                                    "label": f"Turn rev toward goal 2 ({ml_info['goal2BackPt'][0]:.1f}, {ml_info['goal2BackPt'][1]:.1f})"})
                    targets.append({"kind": "DRIVE", "dist": ml_info["goal2BackDrive"], "line": ln,
                                    "label": f"Back into goal 2 ({ml_info['goal2BackDrive']:.1f} in)"})
                else:
                    targets.append({"kind": "TURN_PT", "x": ml_info["goal2FrontPt"][0], "y": ml_info["goal2FrontPt"][1], "dir": "fwd", "line": ln,
                                    "label": f"Turn fwd toward goal 2 ({ml_info['goal2FrontPt'][0]:.1f}, {ml_info['goal2FrontPt'][1]:.1f})"})
                    targets.append({"kind": "DRIVE", "x": ml_info["goal2FrontPt"][0], "y": ml_info["goal2FrontPt"][1], "dir": "fwd", "line": ln,
                                    "label": f"Front place at goal 2 ({ml_info['goal2FrontPt'][0]:.1f}, {ml_info['goal2FrontPt'][1]:.1f})"})
                steps.append({
                    "index": len(steps),
                    "name": sname,
                    "norm": norm_step_name(sname),
                    "lineStart": ln,
                    "lineEnd": ln,
                    "helperLines": [ml_info["lineStart"], ml_info["lineEnd"]] if ml_info["lineStart"] else None,
                    "targets": targets,
                    "expectsGrab": True,
                    "expectsScore": True,
                    "expectsReset": True,
                    "expectedLift": f"LEVEL_{level}" if level >= 1 else "CUSTOM_HEIGHT",
                    "goal": goal,
                    "side": "back" if eff_back else "front",
                    "level": level,
                })
            elif cur_step is not None:
                cur_step["lineEnd"] = ln
                cur_step["lines"].append(line)
        flush_step()

        if steps:
            strats[fn_name] = {
                "name": fn_name,
                "file": "src/autons.cpp",
                "lineStart": start_ln,
                "lineEnd": end_ln,
                "startPose": start_pose,
                "expectedScores": sum(1 for s in steps if s["expectsScore"]),
                "expectedGrabs": sum(1 for s in steps if s["expectsGrab"]),
                "steps": steps,
            }
    return strats


# ---------------------------------------------------------------------------
# Correlate a telemetry CSV's auton part(s) with its Strat Spec
# ---------------------------------------------------------------------------

def _load_csv_parts(csv_path):
    """Read a telemetry CSV and split into parts (A / D / X) with samples and events."""
    rows = []
    with open(csv_path, newline="", encoding="utf-8", errors="replace") as f:
        reader = csv.reader(f)
        header = next(reader, [])
        col = {h.strip(): i for i, h in enumerate(header)}
        for r in reader:
            if not r or not r[0]:
                continue
            t = num(r[col.get("t", 1)]) if len(r) > col.get("t", 1) else math.nan
            if not fin(t):
                continue
            kind = r[0]
            mode = (r[col.get("mode", 2)] if len(r) > col.get("mode", 2) else "") or "D"
            msg = r[col.get("msg", 3)] if len(r) > col.get("msg", 3) else ""

            def g(k):
                idx = col.get(k)
                return num(r[idx]) if idx is not None and len(r) > idx else math.nan

            def gs(k):
                idx = col.get(k)
                return r[idx] if idx is not None and len(r) > idx else ""

            entry = {
                "type": kind, "t": t / 1000.0, "mode": mode, "msg": msg,
                "x": g("x"), "y": g("y"), "theta": g("theta"),
            }
            if kind == "S":
                entry.update({
                    "vl": g("vl"), "vr": g("vr"), "err1": g("err1"), "err2": g("err2"),
                    "lift_state": gs("lift_state"), "side": gs("side"),
                    "lift": g("lift"), "lift_tgt": g("lift_tgt"),
                    "arm": g("arm"), "arm_tgt": g("arm_tgt"),
                    "claw": g("claw"), "claw_mm": g("claw_mm"),
                    "drive_ma_l": g("drive_ma_l"), "drive_ma_r": g("drive_ma_r"),
                    "batt": g("batt"), "batt_mv": g("batt_mv"),
                    "t_drive": g("t_drive"), "t_lift": g("t_lift"), "t_arm": g("t_arm"),
                    "jolt": g("jolt"), "pitch": g("pitch"), "roll": g("roll"),
                    "drive_lim": g("drive_lim"), "temp_lim": g("temp_lim"),
                })
            rows.append(entry)
    rows.sort(key=lambda r: r["t"])

    parts = []
    counts = {}
    for r in rows:
        if not parts or parts[-1]["mode"] != r["mode"]:
            counts[r["mode"]] = counts.get(r["mode"], 0) + 1
            parts.append({
                "i": len(parts), "mode": r["mode"], "n": counts[r["mode"]],
                "t0": r["t"], "t1": r["t"], "name": None,
                "samples": [], "events": [],
            })
        p = parts[-1]
        p["t1"] = r["t"]
        if r["type"] == "S":
            p["samples"].append(r)
        else:
            p["events"].append(r)
            if r["type"] == "NAME" and r["msg"].strip():
                p["name"] = p["name"] or r["msg"].strip()
    return parts


def _extract_part_moves(part):
    """Parse MOVE + STOP pairs in an auton part and compute exact target misses."""
    evs = part["events"]
    moves = []
    for k, e in enumerate(evs):
        if e["type"] != "MOVE":
            continue
        m = MOVE_RE.match(e["msg"])
        if not m:
            continue
        mv = {
            "k": k, "t": e["t"], "mode": m.group(1),
            "tx": num(m.group(2)), "ty": num(m.group(3)), "th": num(m.group(4)),
            "fx": num(m.group(5)), "fy": num(m.group(6)), "fth": num(m.group(7)),
            "amount": num(m.group(8)) if m.group(8) else math.nan,
        }
        if mv["mode"] == "DRIVE":
            mv["th"] = math.nan
        moves.append(mv)

    last_s = part["samples"][-1] if part["samples"] else {"t": part["t1"], "x": math.nan, "y": math.nan, "theta": math.nan}
    for j, mv in enumerate(moves):
        nxt = moves[j + 1] if j + 1 < len(moves) else None
        stop = None
        for k in range(mv["k"] + 1, nxt["k"] if nxt else len(evs)):
            if evs[k]["type"] == "STOP":
                stop = evs[k]
                break
        if stop:
            end = {"t": stop["t"], "x": stop["x"], "y": stop["y"], "theta": stop["theta"]}
            sm = STOP_RE.match(stop["msg"])
            err1 = num(sm.group(3)) if sm else math.nan
            err2 = num(sm.group(4)) if (sm and sm.group(4)) else math.nan
        elif nxt:
            end = {"t": nxt["t"], "x": nxt["fx"], "y": nxt["fy"], "theta": nxt["fth"]}
            err1 = err2 = math.nan
        else:
            end = {"t": last_s["t"], "x": last_s["x"], "y": last_s["y"], "theta": last_s["theta"]}
            err1 = err2 = math.nan

        dist = along = side = deg = math.nan
        if fin(mv["tx"]) and fin(mv["ty"]) and fin(end["x"]) and fin(end["y"]):
            dx, dy = end["x"] - mv["tx"], end["y"] - mv["ty"]
            lx, ly = mv["tx"] - mv["fx"], mv["ty"] - mv["fy"]
            length = math.hypot(lx, ly)
            dist = math.hypot(dx, dy)
            if length >= 1.0:
                along = (dx * lx + dy * ly) / length
                side = (dx * ly - dy * lx) / length
        if fin(mv["th"]) and fin(end["theta"]):
            off = ang_diff(end["theta"], mv["th"])
            direction = (1.0 if mv["amount"] >= 0 else -1.0) if (fin(mv["amount"]) and mv["amount"] != 0) else (1.0 if ang_diff(mv["th"], mv["fth"]) >= 0 else -1.0)
            deg = off * direction

        mv.update({
            "t1": end["t"], "ex": end["x"], "ey": end["y"], "eth": end["theta"],
            "stopped": stop is not None, "err1": err1, "err2": err2,
            "dist": dist, "along": along, "side": side, "deg": deg,
        })
    return moves


def _match_strat(part, logged_steps, strats):
    """Match an auton part to a parsed strat from src/autons.cpp."""
    if part["name"] and part["name"] in strats:
        return strats[part["name"]]
    if not logged_steps or not strats:
        return None
    logged_norms = [norm_step_name(s["name"]) for s in logged_steps]
    best = None
    best_score = 0.0
    for strat in strats.values():
        spec_norms = [s["norm"] for s in strat["steps"]]
        if not spec_norms:
            continue
        # Prefix / overlap score
        matches = sum(1 for n in logged_norms if n in spec_norms)
        prefix = 0
        for a, b in zip(logged_norms, spec_norms):
            if a == b:
                prefix += 1
            else:
                break
        score = (matches / max(len(logged_norms), 1)) + 0.5 * (prefix / max(len(logged_norms), 1))
        if score > best_score and matches >= max(2, len(logged_norms) // 2):
            best_score = score
            best = strat
    return best


def _align_steps(spec_steps, logged_steps):
    """Align executed telemetry steps to expected strat steps in order."""
    mapping = {}  # spec_idx -> logged_idx
    if not spec_steps or not logged_steps:
        return mapping
    si = 0
    for li, ls in enumerate(logged_steps):
        lnorm = norm_step_name(ls["name"])
        # Exact match at current position or lookahead
        found = None
        for cand in range(si, len(spec_steps)):
            if spec_steps[cand]["norm"] == lnorm:
                found = cand
                break
        if found is not None:
            mapping[found] = li
            si = found + 1
    return mapping


def _step_sensor_stats(samples, events, t0, t1, rest_tilt):
    """Compute physical measurements inside a step window."""
    times = [s["t"] for s in samples]
    ss = samples[bisect.bisect_left(times, t0):bisect.bisect_right(times, t1)]
    jolt = max((s["jolt"] for s in ss if fin(s["jolt"])), default=math.nan)
    tilt = math.nan
    if rest_tilt:
        tilt = max((math.hypot(s["pitch"] - rest_tilt[0], s["roll"] - rest_tilt[1])
                    for s in ss if fin(s["pitch"]) and fin(s["roll"])), default=math.nan)
    slide = push = lim_s = heat_s = 0.0
    resets = [e["t"] for e in events if e["type"] == "DIST"]
    for i in range(1, len(ss)):
        a, b = ss[i - 1], ss[i]
        dt = b["t"] - a["t"]
        if not 0 < dt <= 0.25:
            continue
        if fin(b["drive_lim"]) and b["drive_lim"] > 0:
            lim_s += dt
        if fin(b["temp_lim"]) and b["temp_lim"] > 0:
            heat_s += dt
        amps = [v for v in (b["drive_ma_l"], b["drive_ma_r"]) if fin(v)]
        rpms = [abs(v) for v in (b["vl"], b["vr"]) if fin(v)]
        if amps and rpms and (sum(amps) / len(amps)) > PUSH_MA and max(rpms) < PUSH_RPM:
            push += dt
        if not all(fin(v) for v in (a["x"], a["y"], a["theta"], b["x"], b["y"], b["theta"])):
            continue
        j = bisect.bisect_right(resets, a["t"])
        if j < len(resets) and resets[j] <= b["t"]:
            continue
        dx, dy = b["x"] - a["x"], b["y"] - a["y"]
        if math.hypot(dx, dy) > 6.0:
            continue
        th = math.radians(a["theta"] + ang_diff(b["theta"], a["theta"]) / 2.0)
        lat = dx * math.cos(th) - dy * math.sin(th)
        if abs(lat) >= 0.05:
            slide += abs(lat)

    batt_start = next((s["batt"] for s in ss if fin(s["batt"])), math.nan)
    min_mv = min((s["batt_mv"] for s in ss if fin(s["batt_mv"])), default=math.nan)
    max_temp = max((max(v for v in (s["t_drive"], s["t_lift"], s["t_arm"]) if fin(v))
                    for s in ss if any(fin(v) for v in (s["t_drive"], s["t_lift"], s["t_arm"]))), default=math.nan)
    return {
        "jolt": jolt, "tilt": tilt, "slide": slide, "push": push,
        "lim_s": lim_s, "heat_s": heat_s, "batt": batt_start,
        "min_mv": min_mv, "max_temp": max_temp, "samples": ss,
    }


def _fmt_miss(mv):
    bits = []
    if fin(mv["along"]) and abs(mv["along"]) >= 0.3:
        bits.append(f"{abs(mv['along']):.1f} in {'past' if mv['along'] > 0 else 'short'}")
    if fin(mv["side"]) and abs(mv["side"]) >= 0.3:
        bits.append(f"{abs(mv['side']):.1f} in {'right' if mv['side'] > 0 else 'left'}")
    if not bits and fin(mv["dist"]) and mv["dist"] >= 0.3:
        bits.append(f"{mv['dist']:.1f} in off")
    if fin(mv["deg"]) and abs(mv["deg"]) >= 0.5:
        bits.append(f"{abs(mv['deg']):.1f}° {'past' if mv['deg'] > 0 else 'short'}")
    return ", ".join(bits)


def analyze_auton_part(part, strats):
    """Correlate one auton part with its Strat Spec and return a full failure diagnosis."""
    evs = part["events"]
    samples = part["samples"]

    # Extract logged steps
    logged_steps = []
    for k, e in enumerate(evs):
        if e["type"] == "STEP":
            m = STEP_RE.match(e["msg"])
            if m:
                logged_steps.append({
                    "n": int(m.group(1)), "name": m.group(2), "t": e["t"],
                    "x": e["x"], "y": e["y"], "theta": e["theta"], "evIdx": k,
                })
    for idx, ls in enumerate(logged_steps):
        ls["t1"] = logged_steps[idx + 1]["t"] if idx + 1 < len(logged_steps) else part["t1"]
        ls["evEnd"] = logged_steps[idx + 1]["evIdx"] if idx + 1 < len(logged_steps) else len(evs)

    moves = _extract_part_moves(part)
    strat = _match_strat(part, logged_steps, strats)

    # Resting tilt baseline
    pitches = sorted(s["pitch"] for s in samples if fin(s["pitch"]))
    rolls = sorted(s["roll"] for s in samples if fin(s["roll"]))
    rest_tilt = (pitches[len(pitches) // 2], rolls[len(rolls) // 2]) if pitches and rolls else None

    # Build step list to evaluate (either aligned to strat spec, or logged steps if unknown strat)
    if strat:
        spec_steps = strat["steps"]
        alignment = _align_steps(spec_steps, logged_steps)
    else:
        spec_steps = [{
            "index": idx, "name": ls["name"], "norm": norm_step_name(ls["name"]),
            "lineStart": None, "lineEnd": None, "targets": [],
            "expectsGrab": any(w in ls["name"].lower() for w in ("get ", "pin", "matchload")),
            "expectsScore": any(w in ls["name"].lower() for w in ("score", "release", "matchload")),
            "expectsReset": False, "expectedLift": None,
        } for idx, ls in enumerate(logged_steps)]
        alignment = {idx: idx for idx in range(len(logged_steps))}

    # Track carrying state across steps so an empty score can point back to the earlier failed grab / drop
    last_pin_issue = None  # {"stepN", "stepName", "reason", "t"}
    step_reports = []
    grabs_expected = grabs_ok = grabs_failed = 0
    scores_expected = scores_confirmed = scores_empty = scores_missed = 0
    points_off_count = 0
    executed_count = 0
    unreached_steps = []
    recent_reset_jump = None  # {"stepN", "delta", "sensor"}

    for si, sp in enumerate(spec_steps):
        li = alignment.get(si)
        if li is None:
            unreached_steps.append({"n": si + 1, "name": sp["name"], "lineStart": sp["lineStart"], "lineEnd": sp["lineEnd"]})
            step_reports.append({
                "n": si + 1, "name": sp["name"], "status": "skipped",
                "lineStart": sp["lineStart"], "lineEnd": sp["lineEnd"],
                "t0": None, "t1": None, "dur": None,
                "targets": sp["targets"], "moves": [],
                "grab": None, "score": None,
                "issues": [], "causes": [],
            })
            if sp["expectsGrab"]:
                grabs_expected += 1
            if sp["expectsScore"]:
                scores_expected += 1
                scores_missed += 1
            continue

        executed_count += 1
        ls = logged_steps[li]
        t0, t1 = ls["t"], ls["t1"]
        step_evs = evs[ls["evIdx"]:ls["evEnd"]]
        # Match moves strictly by event index so boundary moves never get double-counted in two steps
        step_moves = [mv for mv in moves if ls["evIdx"] <= mv["k"] < ls["evEnd"]]
        stats = _step_sensor_stats(samples, step_evs, t0, t1, rest_tilt)
        issues = []
        causes = []

        def add_cause(priority, brief, detail, fix, look):
            if not any(c["brief"] == brief for c in causes):
                causes.append({"priority": priority, "brief": brief, "detail": detail, "fix": fix, "look": look})

        # 1) Distance reset checks
        step_resets = []
        for e in step_evs:
            if e["type"] == "DIST":
                dm = DIST_MOVE_RE.match(e["msg"])
                if dm:
                    sensor, delta = dm.group(1), float(dm.group(2))
                    step_resets.append({"sensor": sensor, "delta": delta, "t": e["t"], "msg": e["msg"]})
                    if abs(delta) >= DIST_JUMP_WARN_IN:
                        sev = "fail" if abs(delta) >= DIST_JUMP_FAIL_IN else "warn"
                        issues.append({
                            "kind": "dist_jump", "sev": sev, "t": e["t"],
                            "title": f"Distance reset ({sensor}) jumped {delta:+.1f} in",
                            "detail": e["msg"],
                        })
                        add_cause(
                            3.0 if sev == "fail" else 2.0,
                            f"{sensor} distance reset jumped {delta:+.1f} in",
                            f"The {sensor} distance sensor shifted odometry by {delta:+.1f} in ({e['msg']}). Either odometry drifted before this step, or the sensor saw a goal/pin instead of the perimeter wall.",
                            f"Verify the {sensor} sensor has a clear view of the wall at ({r1(e['x'])}, {r1(e['y'])}) facing {r1(e['theta'])}°, or check earlier turns/drives for wheel slip.",
                            ["pos", "jolt"],
                        )
                        recent_reset_jump = {"stepN": si + 1, "sensor": sensor, "delta": delta}
            elif e["type"] == "ALERT" and e["msg"].startswith("dist ") and "no reading" in e["msg"]:
                issues.append({
                    "kind": "dist_missing", "sev": "warn", "t": e["t"],
                    "title": f"Distance sensor had no reading ({e['msg']})",
                    "detail": e["msg"],
                })
                add_cause(
                    1.2, "distance sensor returned no reading",
                    f"Distance reset failed ({e['msg']}). Note: rightDist is currently nullptr in config.cpp if this was dist right.",
                    "Remove unused distReset.right() calls or check sensor cable/port.",
                    ["pos"],
                )

        # 2) Move / Point accuracy checks (programmed target vs actual end pose)
        move_summaries = []
        prior_turn_miss = None
        step_point_missed = False
        max_move_miss_in = 0.0
        for mv in step_moves:
            miss_str = _fmt_miss(mv)
            mv_flag = "ok"
            # Position miss (only mark hard fail if the move actually stopped far off, not quick-chained)
            if mv["mode"] in ("PTP", "PP", "DRIVE") and fin(mv["dist"]):
                max_move_miss_in = max(max_move_miss_in, mv["dist"])
                if mv["dist"] >= POINT_FAIL_IN and mv["stopped"]:
                    mv_flag = "fail"
                    step_point_missed = True
                    points_off_count += 1
                    issues.append({
                        "kind": "point_off", "sev": "fail", "t": mv["t1"],
                        "title": f"Point off: {mv['mode']} to ({mv['tx']:.1f}, {mv['ty']:.1f}) missed by {mv['dist']:.1f} in ({miss_str})",
                        "detail": f"Started at ({mv['fx']:.1f}, {mv['fy']:.1f}), aimed for ({mv['tx']:.1f}, {mv['ty']:.1f}), ended at ({mv['ex']:.1f}, {mv['ey']:.1f}).",
                    })
                elif mv["dist"] >= POINT_WARN_IN and (mv["stopped"] or mv["dist"] < 15.0):
                    mv_flag = "warn"
                    step_point_missed = True
                    points_off_count += 1
                    issues.append({
                        "kind": "point_off", "sev": "warn", "t": mv["t1"],
                        "title": f"Point off: {mv['mode']} to ({mv['tx']:.1f}, {mv['ty']:.1f}) ended {mv['dist']:.1f} in off ({miss_str})",
                        "detail": f"Aimed for ({mv['tx']:.1f}, {mv['ty']:.1f}), ended at ({mv['ex']:.1f}, {mv['ey']:.1f}).",
                    })

                # Asymmetric left/right drive error
                if mv["mode"] == "DRIVE" and fin(mv["err1"]) and fin(mv["err2"]) and abs(mv["err1"] - mv["err2"]) >= DRIVE_ASYM_IN:
                    issues.append({
                        "kind": "drive_asym", "sev": "warn", "t": mv["t1"],
                        "title": f"Asymmetric drive stop (L err {mv['err1']:+.1f} in vs R err {mv['err2']:+.1f} in)",
                        "detail": "One side of the drivetrain stopped much shorter than the other — likely snagged on a goal/pin or uneven traction.",
                    })
                    add_cause(
                        2.8, f"one-sided snag/skew (L {mv['err1']:+.1f} vs R {mv['err2']:+.1f} in)",
                        f"During DRIVE, left error was {mv['err1']:+.1f} in while right error was {mv['err2']:+.1f} in — one side caught on a goal/pin or slipped.",
                        "Check alignment going into the goal/pin and inspect both drivetrain sides for friction or a weak motor.",
                        ["drive", "err", "amps"],
                    )

                # If a prior turn in this step was off, compute how much lateral error it injected into this drive
                if prior_turn_miss and mv["mode"] == "DRIVE" and fin(mv["amount"]) and abs(mv["amount"]) >= 4.0:
                    lat_err = abs(mv["amount"]) * math.sin(math.radians(abs(prior_turn_miss["deg"])))
                    if lat_err >= 1.0:
                        add_cause(
                            3.2, f"prior turn {abs(prior_turn_miss['deg']):.1f}° off -> {lat_err:.1f} in sideways",
                            f"The turn before this drive ended {abs(prior_turn_miss['deg']):.1f}° {'past' if prior_turn_miss['deg'] > 0 else 'short'} of target. Over a {abs(mv['amount']):.1f} in drive, that heading error shifts the robot {lat_err:.1f} in sideways.",
                            "Let the turn settle (use pid_wait() instead of quick_chain) or raise turn kP / turn velocity exit time.",
                            ["theta", "err"],
                        )

            # Heading miss
            if mv["mode"] in ("TURN", "TURN_PT", "SWING") and fin(mv["deg"]):
                if abs(mv["deg"]) >= ANGLE_FAIL_DEG:
                    mv_flag = "fail"
                    prior_turn_miss = mv
                    points_off_count += 1
                    issues.append({
                        "kind": "angle_off", "sev": "fail", "t": mv["t1"],
                        "title": f"Heading way off: {mv['mode']} to {mv['th']:.1f}° ended {abs(mv['deg']):.1f}° {'past' if mv['deg'] > 0 else 'short'}",
                        "detail": f"Aimed for {mv['th']:.1f}°, ended at {mv['eth']:.1f}°.",
                    })
                    add_cause(
                        3.4, f"{mv['mode']} ended {abs(mv['deg']):.1f}° {'past' if mv['deg'] > 0 else 'short'}",
                        f"The robot's {mv['mode']} to {mv['th']:.1f}° exited at {mv['eth']:.1f}° ({abs(mv['deg']):.1f}° off) — robot was blocked or turn PID quit early.",
                        "Check for obstacles blocking the turn, or increase turn kP / velocity_exit_time in default_constants().",
                        ["theta", "err"],
                    )
                elif abs(mv["deg"]) >= ANGLE_WARN_DEG:
                    mv_flag = "warn"
                    prior_turn_miss = mv
                    points_off_count += 1
                    issues.append({
                        "kind": "angle_off", "sev": "warn", "t": mv["t1"],
                        "title": f"Heading off: {mv['mode']} to {mv['th']:.1f}° ended {abs(mv['deg']):.1f}° {'past' if mv['deg'] > 0 else 'short'}",
                        "detail": f"Aimed for {mv['th']:.1f}°, ended at {mv['eth']:.1f}°.",
                    })
                    add_cause(
                        2.3, f"{mv['mode']} ended {abs(mv['deg']):.1f}° {'past' if mv['deg'] > 0 else 'short'}",
                        f"The robot's {mv['mode']} to {mv['th']:.1f}° exited at {mv['eth']:.1f}° ({abs(mv['deg']):.1f}° off).",
                        "Let the turn settle fully or tune turn kP / velocity exit time.",
                        ["theta", "err"],
                    )

            move_summaries.append({
                "mode": mv["mode"], "t": r2(mv["t"] - part["t0"]), "t1": r2(mv["t1"] - part["t0"]),
                "tx": r1(mv["tx"]), "ty": r1(mv["ty"]), "th": r1(mv["th"]),
                "ex": r1(mv["ex"]), "ey": r1(mv["ey"]), "eth": r1(mv["eth"]),
                "amount": r1(mv["amount"]), "dist": r2(mv["dist"]), "deg": r1(mv["deg"]),
                "miss": miss_str, "status": mv_flag,
            })

        # Also check if a programmed PTP coordinate in current src/autons.cpp differs from the log's MOVE target
        for sp_t in sp["targets"]:
            if sp_t["kind"] == "PTP" and fin(sp_t.get("x")) and fin(sp_t.get("y")):
                ptps = [mv for mv in step_moves if mv["mode"] == "PTP" and fin(mv["tx"])]
                if ptps:
                    nearest = min(ptps, key=lambda mv: math.hypot(mv["tx"] - sp_t["x"], mv["ty"] - sp_t["y"]))
                    cdiff = math.hypot(nearest["tx"] - sp_t["x"], nearest["ty"] - sp_t["y"])
                    if cdiff >= 1.5:
                        issues.append({
                            "kind": "code_changed", "sev": "warn", "t": nearest["t"],
                            "title": f"Code updated since this run: logged PTP ({nearest['tx']:.1f}, {nearest['ty']:.1f}) vs current autons.cpp ({sp_t['x']:.1f}, {sp_t['y']:.1f})",
                            "detail": f"src/autons.cpp:{sp_t['line']} now targets ({sp_t['x']:.1f}, {sp_t['y']:.1f}), {cdiff:.1f} in from what this run used.",
                        })

        # 3) Physical/mechanism anomalies inside this step
        if fin(stats["jolt"]) and stats["jolt"] >= JOLT_G:
            add_cause(
                2.6, f"hit/jolt ({stats['jolt']:.1f} g)",
                f"IMU recorded a {stats['jolt']:.1f} g jolt during this step — the robot collided with a goal, wall, or pin.",
                "Check the field map at this step's path for obstacles or slow the approach speed.",
                ["jolt", "motion"],
            )
        if stats["push"] >= PUSH_S:
            add_cause(
                3.1, f"blocked/pushing ({stats['push']:.1f} s)",
                f"Drive motors pushed >{PUSH_MA:.0f} mA for {stats['push']:.1f} s while barely turning (<{PUSH_RPM:.0f} rpm) — robot was blocked.",
                "Look at where the robot stopped on the field map; adjust target coordinates or approach angle.",
                ["amps", "drive"],
            )
        if stats["slide"] >= SLIDE_IN:
            add_cause(
                2.2, f"sideways skid ({stats['slide']:.1f} in)",
                f"Robot slid {stats['slide']:.1f} in sideways during this step, causing odometry drift or misaligned grabs.",
                "Lower turn/drive speed or enable slew on this motion to reduce wheel slip.",
                ["motion", "turn"],
            )
        if fin(stats["tilt"]) and stats["tilt"] >= TILT_DEG:
            add_cause(
                2.5, f"tipped {stats['tilt']:.0f}° (drove onto object)",
                f"Robot tipped {stats['tilt']:.1f}° off level — it likely ran up onto a pin or field structure.",
                "Check path clearance near pins/goals on the field map.",
                ["tilt"],
            )
        if fin(stats["batt"]) and stats["batt"] < BATT_LOW_PCT:
            add_cause(
                1.0, f"low battery ({stats['batt']:.0f}%)",
                f"Battery was {stats['batt']:.0f}% (<{BATT_LOW_PCT:.0f}%), reducing motor torque and causing shorter settles.",
                "Swap to a charged battery (>80%) before tuning points.",
                ["battv"],
            )
        if fin(stats["max_temp"]) and stats["max_temp"] >= HOT_C:
            add_cause(
                2.0, f"hot motor ({stats['max_temp']:.0f}°C)",
                f"A motor hit {stats['max_temp']:.0f}°C (thermal power throttling), making moves weaker and slower.",
                "Let motors cool down and check for drivetrain/lift friction.",
                ["temps"],
            )

        # Alerts logged by robot in this step
        dropped_in_step = False
        for e in step_evs:
            if e["type"] != "ALERT":
                continue
            msg = e["msg"]
            if msg.startswith("claw dropped its pin"):
                dropped_in_step = True
                issues.append({"kind": "dropped_pin", "sev": "fail", "t": e["t"], "title": "Dropped pin in transit", "detail": msg})
                last_pin_issue = {"stepN": si + 1, "stepName": sp["name"], "reason": "dropped pin", "t": e["t"]}
                add_cause(
                    4.0, "claw dropped pin",
                    f"Robot alerted '{msg}' during this step.",
                    "Check air pressure, claw pads, and reduce turn/arm speed while holding a pin.",
                    ["claw", "jolt", "turn"],
                )
            elif "lift wait timed out" in msg or "lift stuck" in msg or "arm stuck" in msg:
                issues.append({"kind": "mech_stuck", "sev": "fail", "t": e["t"], "title": f"Lift/Arm issue: {msg}", "detail": msg})
                add_cause(
                    3.5, "lift/arm stuck or timed out",
                    f"Mechanism alert: {msg}.",
                    "Check lift string tension, arm hardstops, and waitUntilCompletion timeout.",
                    ["lift", "arm", "amps"],
                )
            elif "slipping" in msg or "not pulling" in msg or "unplugged" in msg or "IMU recalibrating" in msg:
                issues.append({"kind": "hw_fault", "sev": "fail", "t": e["t"], "title": f"Hardware fault: {msg}", "detail": msg})
                add_cause(
                    4.5, f"hardware fault ({msg})",
                    f"Hardware check failed: {msg}.",
                    "Inspect the motor/sensor port and cable immediately.",
                    ["drive", "amps"],
                )
            elif "autoclose timed out" in msg:
                issues.append({"kind": "autoclose_timeout", "sev": "fail", "t": e["t"], "title": "Claw autoclose timed out (never saw pin)", "detail": msg})

        # 4) Grab verification
        grab_result = None
        if sp["expectsGrab"]:
            grabs_expected += 1
            claw_closes = []
            autoclose_grabbed = False
            for e in step_evs:
                if e["type"] == "CLAW":
                    if "autoclose grabbed" in e["msg"]:
                        autoclose_grabbed = True
                    cm = CLAW_SEES_RE.search(e["msg"])
                    if cm and cm.group(1) == "CLOSED":
                        claw_closes.append({"t": e["t"], "mm": float(cm.group(2)), "msg": e["msg"]})
            # Also inspect claw_mm samples right after closing (or end of step if claw closed)
            closed_mm_after = [s["claw_mm"] for s in stats["samples"] if s["claw"] == 0 and fin(s["claw_mm"])]
            min_closed_mm = min(closed_mm_after) if closed_mm_after else math.nan

            if claw_closes:
                last_close = claw_closes[-1]
                # Check if pin was actually seen within 0.3s of closing
                near_mm = [s["claw_mm"] for s in stats["samples"] if last_close["t"] - 0.1 <= s["t"] <= last_close["t"] + 0.35 and fin(s["claw_mm"])]
                best_mm = min([last_close["mm"]] + near_mm)
                if autoclose_grabbed or best_mm < CLAW_HOLD_MM:
                    grabs_ok += 1
                    grab_result = {"ok": True, "mm": r1(best_mm), "text": f"Grabbed ({best_mm:.0f} mm)"}
                    if not dropped_in_step:
                        last_pin_issue = None
                else:
                    grabs_failed += 1
                    grab_result = {"ok": False, "mm": r1(best_mm), "text": f"MISSED PIN (claw closed at {best_mm:.0f} mm)"}
                    issues.append({
                        "kind": "missed_grab", "sev": "fail", "t": last_close["t"],
                        "title": f"Missed pin grab — claw closed on empty air ({best_mm:.0f} mm)",
                        "detail": f"Expected a pin (<{CLAW_HOLD_MM:.0f} mm) when closing in step {si + 1} '{sp['name']}', but claw distance sensor read {best_mm:.0f} mm.",
                    })
                    last_pin_issue = {"stepN": si + 1, "stepName": sp["name"], "reason": f"missed grab ({best_mm:.0f} mm)", "t": last_close["t"]}

                    # Attribute WHY the grab missed!
                    if not step_point_missed and not prior_turn_miss and not causes:
                        pt_str = ""
                        ptp_t = next((t for t in sp["targets"] if t["kind"] in ("PTP", "GRAB") and fin(t.get("x"))), None)
                        if ptp_t:
                            pt_str = f" ({ptp_t['x']:.1f}, {ptp_t['y']:.1f}) at src/autons.cpp:{ptp_t['line']}"
                        add_cause(
                            3.8, f"programmed point{pt_str} likely off from physical pin",
                            f"The robot reached its target cleanly (within {max_move_miss_in:.1f} in, no collision/skid), yet the claw closed at {best_mm:.0f} mm. Either the programmed coordinate{pt_str} is off, starting placement drifted, or the pin wasn't there.",
                            f"Check robot alignment at the pin and retune the coordinate{pt_str} (or check starting jig).",
                            ["pos", "claw"],
                        )
                    elif recent_reset_jump and recent_reset_jump["stepN"] >= si:
                        add_cause(
                            2.7, f"preceding {recent_reset_jump['sensor']} reset jumped {recent_reset_jump['delta']:+.1f} in",
                            f"A {recent_reset_jump['sensor']} distance reset shifted odom by {recent_reset_jump['delta']:+.1f} in right before this grab.",
                            "Verify the distance sensor wasn't seeing a pin/goal instead of the wall.",
                            ["pos", "claw"],
                        )
            elif fin(min_closed_mm) and min_closed_mm < CLAW_HOLD_MM:
                grabs_ok += 1
                grab_result = {"ok": True, "mm": r1(min_closed_mm), "text": f"Held pin ({min_closed_mm:.0f} mm)"}
                if not dropped_in_step:
                    last_pin_issue = None
            else:
                # Did it finish this step without ever closing the claw?
                grabs_failed += 1
                grab_result = {"ok": False, "mm": None, "text": "Never closed claw on pin"}
                issues.append({
                    "kind": "missed_grab", "sev": "fail", "t": t1,
                    "title": "Grab never happened (claw did not close in this step)",
                    "detail": f"Step {si + 1} '{sp['name']}' expects a pin grab, but no claw close occurred before the step ended.",
                })
                last_pin_issue = {"stepN": si + 1, "stepName": sp["name"], "reason": "claw never closed", "t": t1}

        # 5) Score verification
        score_result = None
        if sp["expectsScore"]:
            scores_expected += 1
            score_evs = [e for e in step_evs if e["type"] == "SCORE"]
            open_evs = []
            for e in step_evs:
                if e["type"] == "CLAW":
                    cm = CLAW_SEES_RE.search(e["msg"])
                    if cm and cm.group(1) == "OPEN":
                        open_evs.append({"t": e["t"], "mm": float(cm.group(2)), "msg": e["msg"]})
            if score_evs or open_evs:
                ref_t = open_evs[-1]["t"] if open_evs else score_evs[-1]["t"]
                # Check claw_mm right BEFORE opening (last 0.35 s while closed)
                pre_open = [s["claw_mm"] for s in stats["samples"] if ref_t - 0.35 <= s["t"] <= ref_t + 0.05 and fin(s["claw_mm"])]
                open_mm = open_evs[-1]["mm"] if open_evs else math.nan
                min_pre_mm = min(pre_open + ([open_mm] if fin(open_mm) else []), default=math.nan)

                if fin(min_pre_mm) and min_pre_mm >= CLAW_HOLD_MM:
                    scores_empty += 1
                    score_result = {"ok": False, "empty": True, "mm": r1(min_pre_mm), "text": f"EMPTY SCORE (claw saw {min_pre_mm:.0f} mm)"}
                    linked = ""
                    if last_pin_issue:
                        linked = f" Downstream consequence of Step {last_pin_issue['stepN']} '{last_pin_issue['stepName']}' ({last_pin_issue['reason']})."
                    issues.append({
                        "kind": "empty_score", "sev": "fail", "t": ref_t,
                        "title": f"Empty score — claw opened with no pin ({min_pre_mm:.0f} mm)",
                        "detail": f"Lift scored/released at ({r1(step_evs[-1]['x'])}, {r1(step_evs[-1]['y'])}), but claw distance sensor saw {min_pre_mm:.0f} mm right before opening.{linked}",
                    })
                    if last_pin_issue:
                        add_cause(
                            4.2, f"arrived empty from Step {last_pin_issue['stepN']} ({last_pin_issue['reason']})",
                            f"The robot scored air because it lost/missed the pin in Step {last_pin_issue['stepN']} '{last_pin_issue['stepName']}' ({last_pin_issue['reason']}).",
                            f"Fix Step {last_pin_issue['stepN']} '{last_pin_issue['stepName']}' first — this step failed only because no pin was in the claw.",
                            ["claw", "pos"],
                        )
                else:
                    scores_confirmed += 1
                    score_result = {"ok": True, "empty": False, "mm": r1(min_pre_mm), "text": f"Scored ({min_pre_mm:.0f} mm)" if fin(min_pre_mm) else "Scored"}
                # Check if lift reached target height at score time
                if score_evs:
                    sm = SCORE_RE.match(score_evs[-1]["msg"])
                    if sm and stats["samples"]:
                        st_at = min(stats["samples"], key=lambda s: abs(s["t"] - score_evs[-1]["t"]))
                        if fin(st_at["lift"]) and fin(st_at["lift_tgt"]) and abs(st_at["lift"] - st_at["lift_tgt"]) > 120:
                            issues.append({
                                "kind": "lift_height_off", "sev": "warn", "t": score_evs[-1]["t"],
                                "title": f"Lift was {abs(st_at['lift'] - st_at['lift_tgt']):.0f}° off target when scoring",
                                "detail": f"Lift at {st_at['lift']:.0f}° vs target {st_at['lift_tgt']:.0f}°.",
                            })
            else:
                scores_missed += 1
                score_result = {"ok": False, "empty": False, "mm": None, "text": "NEVER SCORED"}
                issues.append({
                    "kind": "no_score", "sev": "fail", "t": t1,
                    "title": "Expected score never happened in this step",
                    "detail": f"Step {si + 1} '{sp['name']}' expects a score/release, but the step ended (or strat stopped) before scoring.",
                })

        # Step status: if a step had grab/score goals and achieved all of them without hardware/mech faults,
        # treat move stop-distance misses (e.g. intentional goal pushes or early-chained PTPs) as warnings.
        functional_fail_kinds = {"missed_grab", "empty_score", "no_score", "dropped_pin", "mech_stuck", "hw_fault"}
        has_functional_fail = any(x["kind"] in functional_fail_kinds for x in issues)
        step_achieved_goal = (
            (sp["expectsGrab"] or sp["expectsScore"])
            and (not sp["expectsGrab"] or (grab_result and grab_result["ok"]))
            and (not sp["expectsScore"] or (score_result and score_result["ok"]))
            and not has_functional_fail
        )
        if step_achieved_goal:
            for x in issues:
                if x["kind"] == "point_off" and x["sev"] == "fail":
                    x["sev"] = "warn"
            for mvs in move_summaries:
                if mvs["status"] == "fail":
                    mvs["status"] = "warn"

        causes.sort(key=lambda c: c["priority"], reverse=True)
        has_fail = any(x["sev"] == "fail" for x in issues)
        has_warn = any(x["sev"] == "warn" for x in issues)
        status = "fail" if has_fail else ("warn" if has_warn else "ok")

        step_reports.append({
            "n": si + 1, "name": sp["name"], "status": status,
            "lineStart": sp["lineStart"], "lineEnd": sp["lineEnd"],
            "t0": r2(t0 - part["t0"]), "t1": r2(t1 - part["t0"]), "dur": r2(t1 - t0),
            "absT0": r2(t0), "absT1": r2(t1),
            "startPose": [r1(ls["x"]), r1(ls["y"]), r1(ls["theta"])],
            "targets": sp["targets"], "moves": move_summaries,
            "resets": step_resets, "grab": grab_result, "score": score_result,
            "metrics": {
                "jolt": r2(stats["jolt"]), "slide": r2(stats["slide"]),
                "push": r2(stats["push"]), "tilt": r1(stats["tilt"]),
                "batt": r1(stats["batt"]), "maxTemp": r1(stats["max_temp"]),
            },
            "issues": issues, "causes": causes,
        })

    # Determine overall verdict and root-cause first failure
    aborted_early = bool(strat and unreached_steps)
    fatal_kinds = {"missed_grab", "empty_score", "no_score", "dropped_pin", "mech_stuck", "hw_fault"}
    first_fatal = next((s for s in step_reports if any(x["kind"] in fatal_kinds for x in s["issues"])), None)
    first_fail = first_fatal or next((s for s in step_reports if s["status"] == "fail"), None)
    first_warn = next((s for s in step_reports if s["status"] == "warn"), None)

    if first_fail or aborted_early:
        verdict = "failed"
    elif first_warn:
        verdict = "degraded"
    else:
        verdict = "passed"

    root_cause = None
    target_step = first_fail or first_warn
    if target_step:
        loc = f"src/autons.cpp:{target_step['lineStart']}" + (f"-{target_step['lineEnd']}" if target_step["lineEnd"] and target_step["lineEnd"] != target_step["lineStart"] else "") if target_step["lineStart"] else None
        primary_issue = (
            next((x for x in target_step["issues"] if x["kind"] in fatal_kinds), None)
            or next((x for x in target_step["issues"] if x["sev"] == "fail"), None)
            or target_step["issues"][0]
        )
        root_cause = {
            "stepN": target_step["n"],
            "stepName": target_step["name"],
            "codeLoc": loc,
            "t0": target_step["absT0"],
            "t1": target_step["absT1"],
            "relT": target_step["t0"],
            "what": primary_issue["title"],
            "detail": primary_issue["detail"],
            "causes": target_step["causes"][:4],
            "look": list(dict.fromkeys([lk for c in target_step["causes"] for lk in c["look"]] or ["pos", "drive", "err", "claw"])),
        }
    elif aborted_early:
        last_ran = next((s for s in reversed(step_reports) if s["status"] != "skipped"), None)
        root_cause = {
            "stepN": last_ran["n"] if last_ran else 1,
            "stepName": last_ran["name"] if last_ran else unreached_steps[0]["name"],
            "codeLoc": f"src/autons.cpp:{last_ran['lineStart']}" if (last_ran and last_ran["lineStart"]) else None,
            "t0": last_ran["absT0"] if last_ran else part["t0"],
            "t1": last_ran["absT1"] if last_ran else part["t1"],
            "relT": last_ran["t0"] if last_ran else 0.0,
            "what": f"Strat stopped early after step {executed_count} of {len(spec_steps)}",
            "detail": f"Never reached {len(unreached_steps)} remaining step(s): {', '.join(u['name'] for u in unreached_steps[:4])}{'...' if len(unreached_steps) > 4 else ''}.",
            "causes": [],
            "look": ["pos", "drive", "err"],
        }

    return {
        "part": part["i"],
        "stratName": strat["name"] if strat else (part["name"] or "unknown"),
        "matchedCode": strat is not None,
        "file": strat["file"] if strat else None,
        "lineStart": strat["lineStart"] if strat else None,
        "lineEnd": strat["lineEnd"] if strat else None,
        "verdict": verdict,
        "stepsExecuted": executed_count,
        "stepsExpected": len(spec_steps),
        "abortedEarly": aborted_early,
        "unreached": unreached_steps,
        "grabs": {"expected": grabs_expected, "ok": grabs_ok, "failed": grabs_failed},
        "scores": {"expected": scores_expected, "confirmed": scores_confirmed, "empty": scores_empty, "missed": scores_missed},
        "pointsOff": points_off_count,
        "rootCause": root_cause,
        "steps": step_reports,
    }


def analyze_csv(csv_path, catalog=None):
    """Analyze every auton part in a telemetry CSV file."""
    strats = (catalog or StratCatalog()).get()
    parts = _load_csv_parts(csv_path)
    out = {}
    for p in parts:
        if p["mode"] == "A":
            out[str(p["i"])] = analyze_auton_part(p, strats)
    return out


def _print_cli_report(csv_path, reports):
    print(f"=== Strat Telemetry Correlation: {Path(csv_path).name} ===")
    if not reports:
        print("No autonomous parts found in this log.")
        return
    for pid, rep in reports.items():
        loc = f" ({rep['file']}:{rep['lineStart']}-{rep['lineEnd']})" if rep["matchedCode"] else ""
        print(f"\n[Part {pid}] Strat: {rep['stratName']}{loc}  |  Verdict: {rep['verdict'].upper()}")
        print(f"  Steps: {rep['stepsExecuted']}/{rep['stepsExpected']}  |  Grabs: {rep['grabs']['ok']} ok, {rep['grabs']['failed']} failed  |  Scores: {rep['scores']['confirmed']} confirmed, {rep['scores']['empty']} empty, {rep['scores']['missed']} missed  |  Points/Angles off: {rep['pointsOff']}")
        if rep["rootCause"]:
            rc = rep["rootCause"]
            print(f"  FIRST FAILURE -> Step {rc['stepN']} '{rc['stepName']}' ({rc['codeLoc'] or '?'}, at {rc['relT']}s):")
            print(f"    What: {rc['what']}")
            for c in rc["causes"][:3]:
                print(f"    Possible cause: {c['brief']} — {c['detail']}")
                print(f"    Try: {c['fix']}")
        if rep["abortedEarly"]:
            print(f"  UNREACHED STEPS ({len(rep['unreached'])}): " + ", ".join(f"{u['n']}:{u['name']}" for u in rep["unreached"]))
        print("  Step-by-step:")
        for s in rep["steps"]:
            tag = {"ok": "OK  ", "warn": "WARN", "fail": "FAIL", "skipped": "SKIP"}[s["status"]]
            line_ref = f"L{s['lineStart']}" if s["lineStart"] else ""
            extra = []
            if s["grab"]:
                extra.append(s["grab"]["text"])
            if s["score"]:
                extra.append(s["score"]["text"])
            for iss in s["issues"]:
                if iss["kind"] not in ("missed_grab", "empty_score", "no_score"):
                    extra.append(iss["title"])
            print(f"    [{tag}] {s['n']:2d}. {s['name']:30s} {line_ref:6s}  {' | '.join(extra)}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python tools/strat_analyzer.py <logs/run_NNNN.csv> [--json]")
        sys.exit(1)
    res = analyze_csv(sys.argv[1])
    if "--json" in sys.argv:
        print(json.dumps(res, indent=2))
    else:
        _print_cli_report(sys.argv[1], res)
