#!/usr/bin/env python3
"""Reads the run logs the robot writes to its SD card (run_NNNN.csv - see include/subsystem/telemetry.hpp).

  python3 tools/runlog.py logs/run_0012.csv            what happened, part by part, then plots it
  python3 tools/runlog.py logs/run_0012.csv --part 2   just the second part (each auton / driver stretch is a part)
  python3 tools/runlog.py logs/run_0012.csv --events   every event line - without it, just alerts, steps and start / end
  python3 tools/runlog.py compare logs/run_00*.csv     lines up every auton in those files step by step -
                                                       where the robot was at each step and how much that moved
  --no-plot  text only
  --save run12.png  save the plots to a picture instead of opening a window

Plots need matplotlib (pip3 install matplotlib).  Everything else is plain Python.
"""

import argparse
import csv
import math
import re
import statistics
import sys
from pathlib import Path

NUMERIC = {
    "t", "x", "y", "theta", "track", "vl", "vr", "err1", "err2", "lift", "lift_tgt", "arm", "arm_tgt", "claw",
    "claw_mm", "lift_ma", "arm_ma", "drive_ma_l", "drive_ma_r", "joy_ly", "joy_rx", "batt", "batt_mv",
    "t_drive", "t_lift", "t_arm", "batt_ma", "lift_rpm", "arm_rpm", "ctrl",
}
MODE_NAMES = {"A": "AUTON", "D": "DRIVER", "X": "DISABLED"}
# Event types shown without --events, besides the alerts - the ones the robot prints to the terminal too
NOTE_KINDS = {"MODE", "AUTON", "DEV", "E"}
POSE_KINDS = {"STEP", "STOP", "SCORE", "DIST", "ALERT"}


def num(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return math.nan
    return f


def ok(v):
    return isinstance(v, float) and math.isfinite(v)


def load(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if not r.get("type"):
                continue
            row = {k: (num(v) if k in NUMERIC else (v or "")) for k, v in r.items() if k is not None}
            row["t"] = row["t"] / 1000.0 if ok(row["t"]) else math.nan
            rows.append(row)
    rows.sort(key=lambda r: r["t"])  # events from other tasks can land a few ms out of order
    return rows


class Part:
    def __init__(self, name, mode):
        self.name = name  # e.g. run_0012#2
        self.mode = mode
        self.samples = []
        self.events = []

    @property
    def start(self):
        return (self.samples or self.events)[0]["t"]

    @property
    def end(self):
        return max(r["t"] for r in self.samples + self.events)

    def kind(self, *kinds):
        return [e for e in self.events if e["type"] in kinds]

    def alerts(self, containing=""):
        return [e for e in self.kind("ALERT") if containing in e["msg"]]

    def lift_timeouts(self):
        return self.alerts("lift wait timed out") + [e for e in self.kind("LIFT") if "timed out" in e["msg"]]

    def steps(self):
        out = []
        for e in self.kind("STEP"):
            m = re.match(r"step (\d+): (.*?) \| ([\d.]+) s in", e["msg"])
            if m:
                out.append({"n": int(m.group(1)), "name": m.group(2), "at": float(m.group(3)),
                            "x": e["x"], "y": e["y"], "theta": e["theta"]})
        return out


def split_parts(rows, label):
    """Each stretch of the same mode (auton / driver / disabled) is one part."""
    parts = []
    for r in rows:
        mode = r["mode"] or "D"
        if not parts or parts[-1].mode != mode:
            parts.append(Part(f"{label}#{len(parts) + 1}", mode))
        (parts[-1].samples if r["type"] == "S" else parts[-1].events).append(r)
    return parts


def fmt_pose(x, y, theta):
    if not ok(x):
        return "-"
    return f"({x:6.1f}, {y:6.1f}, {theta:6.1f})"


def column(samples, key):
    return [s[key] for s in samples if ok(s.get(key))]


# ---------------------------------------------------------------------------
# show
# ---------------------------------------------------------------------------

def print_part(p, all_events):
    dur = p.end - p.start
    print(f"\n== {p.name}  {MODE_NAMES.get(p.mode, p.mode)}  {p.start:.1f}s -> {p.end:.1f}s  ({dur:.1f} s) ==")

    if p.mode == "A":
        steps = p.steps()
        if steps:
            print("  steps                                  start pose               took")
            for i, s in enumerate(steps):
                nxt = steps[i + 1]["at"] if i + 1 < len(steps) else dur
                print(f"  {s['n']:3d}  {s['name'][:32]:32s}  {fmt_pose(s['x'], s['y'], s['theta'])}  {nxt - s['at']:5.2f} s")
        end = p.kind("AUTON")
        if end:
            last = end[-1]
            print(f"  end pose {fmt_pose(last['x'], last['y'], last['theta'])}   {last['msg']}")

    scores = p.kind("SCORE")
    cycles = [float(m.group(1)) for e in scores if (m := re.search(r"cycle ([\d.]+) s", e["msg"]))]
    line = f"  scores: {len(scores)}"
    if cycles:
        line += f"   cycle avg {statistics.mean(cycles):.1f} s  best {min(cycles):.1f}  worst {max(cycles):.1f}"
    print(line)

    closes = [e for e in p.kind("CLAW") if "autoclose" in e["msg"]] + p.alerts("claw autoclose")
    closes.sort(key=lambda e: e["t"])
    if p.mode == "A":
        print(f"  stops: {len(p.kind('STOP'))}   lift wait timeouts: {len(p.lift_timeouts())}   autoclose: "
              + (", ".join(re.sub(r"^(claw )?autoclose ", "", e["msg"]) for e in closes) or "none"))

    batt = column(p.samples, "batt")
    mv = column(p.samples, "batt_mv")
    if batt:
        print(f"  battery {batt[0]:.0f}% -> {batt[-1]:.0f}%   lowest {min(mv) / 1000:.2f} V")
    temps = []
    for key, name in (("t_drive", "drive"), ("t_lift", "lift"), ("t_arm", "arm")):
        vals = column(p.samples, key)
        if vals:
            temps.append(f"{name} {max(vals):.0f}C")
    if temps:
        print("  hottest: " + "  ".join(temps))
    amps = column(p.samples, "batt_ma")
    if amps:
        print(f"  battery current avg {statistics.mean(amps) / 1000:.1f} A  peak {max(amps) / 1000:.1f} A")

    alerts = p.alerts()
    if alerts and not all_events:
        print(f"  !! alerts: {len(alerts)}")
        for e in alerts:
            print(f"    {e['t'] - p.start:7.2f}  {e['msg']}  {fmt_pose(e['x'], e['y'], e['theta'])}")
    elif not all_events:
        print("  no alerts")

    shown = p.events if all_events else [e for e in p.events if e["type"] in NOTE_KINDS]
    if shown:
        print("  events:")
        for e in shown:
            at = e["t"] - p.start
            pose = fmt_pose(e["x"], e["y"], e["theta"]) if e["type"] in POSE_KINDS else ""
            mark = "!!" if e["type"] == "ALERT" else e["type"]
            print(f"    {at:7.2f}  {mark:5s}  {e['msg']}  {pose}")


def draw_field(ax):
    ax.set_xlim(-72, 72)
    ax.set_ylim(-72, 72)
    ax.set_aspect("equal")
    ax.set_xticks(range(-72, 73, 24))
    ax.set_yticks(range(-72, 73, 24))
    ax.grid(True, alpha=0.4)
    ax.set_xlabel("x (in)")
    ax.set_ylabel("y (in)")


def plot_file(path, parts):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle(Path(path).name)
    field, liftax, driveax, healthax = axes[0][0], axes[0][1], axes[1][0], axes[1][1]
    draw_field(field)
    field.set_title("path (autons in color, driver in grey, x = alert)")

    autons = [p for p in parts if p.mode == "A"]
    colors = plt.cm.tab10.colors
    for p in parts:
        xs, ys = column(p.samples, "x"), column(p.samples, "y")
        if p.mode == "A":
            c = colors[autons.index(p) % len(colors)]
            field.plot(xs, ys, color=c, lw=1.8, label=p.name)
            for s in p.steps():
                field.plot(s["x"], s["y"], "o", color=c, ms=4)
                field.annotate(str(s["n"]), (s["x"], s["y"]), fontsize=7, xytext=(3, 3), textcoords="offset points")
            for e in p.kind("SCORE"):
                field.plot(e["x"], e["y"], "*", color=c, ms=12)
        elif p.mode == "D":
            field.plot(xs, ys, color="0.6", lw=0.8)
        for e in p.alerts():
            if ok(e["x"]) and not e["msg"].startswith("missing at start"):  # that one's before the robot moved
                field.plot(e["x"], e["y"], "x", color="magenta", ms=9, mew=2)
    if autons:
        field.legend(fontsize=8)

    samples = [s for p in parts for s in p.samples]
    t = [s["t"] for s in samples]

    def series(ax, key, label, **kw):
        ax.plot(t, [s[key] for s in samples], label=label, **kw)

    series(liftax, "lift", "lift")
    series(liftax, "lift_tgt", "lift target", ls="--")
    liftax.set_ylabel("lift (deg)")
    arm = liftax.twinx()
    arm.plot(t, [s["arm"] for s in samples], color="tab:red", label="arm", lw=0.9)
    arm.plot(t, [s["arm_tgt"] for s in samples], color="tab:red", ls="--", label="arm target", lw=0.9)
    arm.set_ylabel("arm (deg)")
    liftax.set_title("lift / arm")
    liftax.legend(loc="upper left", fontsize=8)
    arm.legend(loc="upper right", fontsize=8)

    series(driveax, "vl", "left rpm")
    series(driveax, "vr", "right rpm")
    driveax.set_ylabel("drive rpm")
    driveax.set_title("drive")
    driveax.legend(fontsize=8)

    series(healthax, "t_drive", "drive C")
    series(healthax, "t_lift", "lift C")
    series(healthax, "t_arm", "arm C")
    healthax.set_ylabel("hottest motor (C)")
    bat = healthax.twinx()
    bat.plot(t, [s["batt"] for s in samples], color="k", lw=0.8, label="battery %")
    bat.set_ylabel("battery %")
    healthax.set_title("temps / battery")
    healthax.legend(loc="upper left", fontsize=8)

    alerts = [e for p in parts for e in p.alerts()]
    for ax in (liftax, driveax, healthax):
        ax.set_xlabel("time since program start (s)  -  magenta lines are alerts")
        for p in autons:
            ax.axvspan(p.start, p.end, color="tab:blue", alpha=0.07)
            for s in p.kind("STEP"):
                ax.axvline(s["t"], color="0.5", lw=0.4, alpha=0.6)
        for e in alerts:
            ax.axvline(e["t"], color="magenta", lw=1.0, ls=":", alpha=0.9)
    fig.tight_layout()


def show(args):
    rows = load(args.file)
    label = Path(args.file).stem
    parts = split_parts(rows, label)
    events = [r for r in rows if r["type"] != "S"]
    start = next((e for e in events if e["msg"].startswith("program start")), None)
    print(f"{args.file}: {len(rows)} lines, {len(parts)} parts")
    if start:
        print(f"  {start['msg']}")
    for e in events:
        if e["msg"].startswith("missing at start"):
            print(f"  {e['msg']}")

    chosen = parts if args.part is None else [parts[args.part - 1]]
    for p in chosen:
        if p.mode == "X" and not p.kind("DEV", "ALERT") and not args.events:
            continue
        print_part(p, args.events)

    if not args.no_plot:
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            print("\n(no plots - pip3 install matplotlib)")
            return
        plot_file(args.file, chosen)
        finish(plt, args.save)


# ---------------------------------------------------------------------------
# compare
# ---------------------------------------------------------------------------

def compare(args):
    runs = []
    for f in args.files:
        label = Path(f).stem
        for p in split_parts(load(f), label):
            if p.mode == "A" and p.steps():
                runs.append(p)
    if not runs:
        print("no autons with steps in those files")
        return
    print(f"{len(runs)} auton runs: " + ", ".join(p.name for p in runs))

    # Line steps up by name (and which time that name came up, if a name repeats)
    def keyed(p):
        seen = {}
        out = {}
        for s in p.steps():
            k = (s["name"], seen.get(s["name"], 0))
            seen[s["name"]] = k[1] + 1
            out[k] = s
        return out

    per_run = [keyed(p) for p in runs]
    order = list(per_run[0].keys())
    for k in (k for r in per_run for k in r):
        if k not in order:
            order.append(k)

    print("\nwhere each step started - spread is the farthest any two runs were apart")
    print(f"  {'step':30s}  {'xy spread':>9s}  {'θ spread':>8s}  {'starts at':>12s}   per run (x, y, θ)")
    for k in order:
        hits = [r[k] for r in per_run if k in r]
        xy = max((math.dist((a["x"], a["y"]), (b["x"], b["y"])) for a in hits for b in hits), default=0)
        th = max(h["theta"] for h in hits) - min(h["theta"] for h in hits)
        times = [h["at"] for h in hits]
        tm = f"{statistics.mean(times):5.2f}±{(max(times) - min(times)) / 2:4.2f}"
        flag = "  <--" if xy > args.flag or th > args.flag_deg else ""
        poses = "  ".join(fmt_pose(h["x"], h["y"], h["theta"]) for h in hits)
        print(f"  {k[0][:30]:30s}  {xy:7.2f}in  {th:7.2f}°  {tm:>12s}   {poses}{flag}")

    print("\nper run")
    for p in runs:
        end = p.kind("AUTON")
        last = end[-1] if end else None
        print(f"  {p.name:16s} {p.end - p.start:6.2f} s   scores {len(p.kind('SCORE'))}   "
              f"lift timeouts {len(p.lift_timeouts())}   alerts {len(p.alerts())}   "
              f"end {fmt_pose(last['x'], last['y'], last['theta']) if last else '-'}")
        for e in p.alerts():
            print(f"      !! {e['t'] - p.start:6.2f}  {e['msg']}")

    if args.no_plot:
        return
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("\n(no plots - pip3 install matplotlib)")
        return
    fig, ax = plt.subplots(figsize=(9, 9))
    draw_field(ax)
    ax.set_title("auton paths - dots are step starts")
    for i, p in enumerate(runs):
        c = plt.cm.tab10.colors[i % 10]
        ax.plot(column(p.samples, "x"), column(p.samples, "y"), color=c, lw=1.4, label=p.name)
        for s in p.steps():
            ax.plot(s["x"], s["y"], "o", color=c, ms=4)
    ax.legend(fontsize=8)
    fig.tight_layout()
    finish(plt, args.save)


def finish(plt, save):
    if save:
        plt.savefig(save, dpi=120)
        print(f"\nsaved {save}")
    else:
        plt.show()


def main():
    argv = sys.argv[1:]
    if argv and argv[0] == "compare":
        ap = argparse.ArgumentParser(prog="runlog.py compare")
        ap.add_argument("files", nargs="+")
        ap.add_argument("--flag", type=float, default=2.0, help="mark steps whose xy spread is more than this (in)")
        ap.add_argument("--flag-deg", type=float, default=3.0, help="or whose heading spread is more than this (deg)")
        ap.add_argument("--no-plot", action="store_true")
        ap.add_argument("--save", help="save the plot to this picture instead of opening a window")
        compare(ap.parse_args(argv[1:]))
    else:
        ap = argparse.ArgumentParser(prog="runlog.py", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
        ap.add_argument("file")
        ap.add_argument("--part", type=int, help="only this part (1 = first)")
        ap.add_argument("--events", action="store_true", help="every event line")
        ap.add_argument("--no-plot", action="store_true")
        ap.add_argument("--save", help="save the plots to this picture instead of opening a window")
        show(ap.parse_args(argv))


if __name__ == "__main__":
    main()
