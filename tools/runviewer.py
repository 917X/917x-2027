#!/usr/bin/env python3
"""Run viewer - charts for the run logs the robot writes to its SD card (see include/subsystem/telemetry.hpp).

  python3 tools/runviewer.py

Plug the robot's SD card into the laptop and run that.  It copies any new run_NNNN.csv off the card into logs/
(so the card can be wiped and nothing's lost), then opens the viewer in your browser.  Leave it running - a card
plugged in later gets picked up too.  Ctrl+C stops it.

  --logs DIR     keep the copies here instead of logs/ at the top of the repo
  --card PATH    where the SD card is, if it isn't found on its own
  --no-copy      read straight off the card instead of copying
  --port N       default 8917
  --no-browser   don't open a browser tab
  --model ID     the OpenRouter model "Ask AI" uses (default anthropic/claude-haiku-5.5)

Plain Python 3 - nothing to install, and nothing it serves comes from the internet, so it works at competitions.
It only listens on this laptop (127.0.0.1).

"Ask AI" (in the "Everything at this moment" view) is the one part that needs the internet.  It sends that moment's
readings to OpenRouter with your key, from OPENROUTER_API_KEY or pasted into the page once (saved in
~/.config/runviewer/openrouter_key - outside the repo, so it can't get committed).  The key never goes to the page.
"""

import argparse
import bisect
import csv
import filecmp
import getpass
import glob
import hashlib
import json
import math
import os
import re
import shutil
import string
import sys
import threading
import time
import urllib.error
import urllib.request
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import strat_analyzer

PAGE_DIR = HERE / "runviewer"
PAGE_FILES = {"/": "index.html", "/index.html": "index.html", "/app.js": "app.js", "/charts.js": "charts.js",
              "/style.css": "style.css"}
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                 ".css": "text/css; charset=utf-8"}
RUN_NAME = re.compile(r"^run_\d{4}(_[\w-]+)?\.csv$")
RUN_NUM_RE = re.compile(r"^run_(\d+)")
# VEX V5 Brain has no real-time clock, so VEXos stamps every SD card file as 2010-01-01 00:00:00.
# Anything before 2015-01-01 UTC is treated as that placeholder rather than a real timestamp.
BOGUS_MTIME = 1420070400  # 2015-01-01 00:00:00 UTC


def run_number(name):
    m = RUN_NUM_RE.match(name)
    return int(m.group(1)) if m else 0


def parse_build_time(build):
    """Parse a BUILD event's local timestamp ('Nov 30 2026 19:13:14') into local Unix epoch seconds."""
    if not build or not build.get("at"):
        return None
    try:
        at = " ".join(build["at"].split())
        return time.mktime(time.strptime(at, "%b %d %Y %H:%M:%S"))
    except ValueError:
        return None


def read_build_time_from_file(path):
    """Scan the top of a CSV for its BUILD event and return local epoch seconds, or None."""
    try:
        with open(path, newline="", encoding="utf-8", errors="replace") as f:
            reader = csv.reader(f)
            next(reader, None)
            for idx, r in enumerate(reader):
                if idx > 20:
                    break
                if len(r) > 3 and r[0] == "BUILD":
                    m = BUILD_RE.match(r[3])
                    if m:
                        return parse_build_time({"at": m.group(1)})
    except (OSError, csv.Error):
        pass
    return None


# ---------------------------------------------------------------------------
# Finding the card and copying runs off it
# ---------------------------------------------------------------------------

def mount_points():
    """Everywhere a plugged-in SD card might show up on this OS."""
    if sys.platform == "darwin":
        return glob.glob("/Volumes/*")
    if os.name == "nt":
        return [f"{d}:\\" for d in string.ascii_uppercase[3:] if os.path.exists(f"{d}:\\")]
    user = getpass.getuser()
    return glob.glob(f"/media/{user}/*") + glob.glob(f"/run/media/{user}/*") + glob.glob("/media/*") + glob.glob("/mnt/*")


def is_card(path):
    try:
        return os.path.isfile(os.path.join(path, "runs.txt")) or bool(glob.glob(os.path.join(path, "run_[0-9]*.csv")))
    except OSError:
        return False


def find_cards(forced):
    if forced:
        return [Path(forced)] if os.path.isdir(forced) else []
    return [Path(p) for p in mount_points() if is_card(p)]


class Syncer:
    """Copies runs off the card into the logs folder.  A file already there with the same name but different contents
    is a different run (runs.txt got reset, or it's another card) - that one gets the card file's date added."""

    def __init__(self, logs):
        self.logs = logs
        self.done = set()  # (path, size, mtime) already handled, so polling doesn't re-check every file

    def sync(self, card):
        copied = []
        try:
            files = sorted(card.glob("run_*.csv"))
        except OSError:
            return copied
        for src in files:
            try:
                st = src.stat()
                key = (str(src), st.st_size, st.st_mtime)
                if key in self.done:
                    continue
                dest = self.logs / src.name
                has_real_mtime = st.st_mtime >= BOGUS_MTIME
                if dest.exists() and not filecmp.cmp(src, dest, shallow=True):
                    stamp_ts = st.st_mtime if has_real_mtime else (read_build_time_from_file(src) or time.time())
                    stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(stamp_ts))
                    dest = self.logs / f"{src.stem}_{stamp}.csv"
                if not dest.exists():
                    if has_real_mtime:
                        shutil.copy2(src, dest)
                    else:
                        # Don't copy the V5 Brain's bogus 2010-01-01 mtime; stamp with the actual laptop time
                        shutil.copy(src, dest)
                    copied.append(dest.name)
                self.done.add(key)
            except OSError as e:  # card pulled out mid-copy - try again next time
                print(f"  couldn't copy {src.name}: {e}")
        return copied


# ---------------------------------------------------------------------------
# Run summaries for the list - parts are worked out the same way the page does it
# ---------------------------------------------------------------------------

def num(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return math.nan
    return f


STEP_RE = re.compile(r"step \d+: (.*?) \|")
STOP_RE = re.compile(r"stop \d+\s+(\S+)\s+err ([-\d.]+)(?: / ([-\d.]+))?")
FIX_RE = re.compile(r"\(([+-]?\d+(?:\.\d+)?)\)")  # a distance reset's "(+1.80)" - how far it moved odom
# Distance resets from before they went file-only were alerts
OLD_FIX_RE = re.compile(r"dist (?:reset )?\S+ moved (?:odom|[xy]) ([+-]?\d+(?:\.\d+)?) in")
WALL_RE = re.compile(r"wall reset(?::| snapped) theta ([-\d.]+) -> ([-\d.]+)")
# "DRIVE to 12.30,-48.00 hdg 90.0  from 1.00,2.00,90.0  (24.0 in)" - every auton motion and where it was headed.
# "-" is a target that motion doesn't have (a turn has no x, y)
MOVE_RE = re.compile(r"(\w+) to (\S+),(\S+) hdg (\S+)\s+from ([-\d.]+),([-\d.]+),([-\d.]+)(?:\s+\((?:turn )?([-\d.]+))?")
BUILD_RE = re.compile(r"built (.*?)\s+(\d+)\s*$")

# The sample columns step_metrics uses besides the pose.  Logs from before a column existed read NaN there
EXT = ("vl", "vr", "drive_ma_l", "drive_ma_r", "t_drive", "jolt", "pitch", "roll", "batt", "drive_lim", "temp_lim")
VL, VR, MA_L, MA_R, T_DRIVE, JOLT, PITCH, ROLL, BATT, DRIVE_LIM, TEMP_LIM = range(len(EXT))
PUSH_MA = 1500  # a drive motor pulling more than this...
PUSH_RPM = 15   # ...while turning slower than this is pushing against something (telemetry_checks.cpp's stall check)


def fin(v):
    return v is not None and math.isfinite(v)


def ang_diff(a, b):
    return (a - b + 540) % 360 - 180


def step_metrics(samples, events, steps, t0, t1):
    """What each auton step did, so the page can say why a step ended somewhere other than usual.  Adds a dict to
    each step:
      stop    [motion, error] - where the last move came to rest: inches for DRIVE / PTP / PP, degrees for turns
      fix     the most a distance reset moved odom, inches.  wall: how far a wall reset turned the heading, degrees
      jolt    the hardest jolt, g.  tilt: the most it tipped off flat, degrees
      slide   how far it moved sideways, inches - a tank drive can't drive sideways, so it got pushed or skidded
      push    seconds the drive pushed hard without the wheels turning
      top     fastest drive motor, rpm.  batt: battery % at the start.  hot: hottest drive motor, C
      lim     seconds a drive motor was at its current limit - pushing as hard as it's allowed to
      heat    seconds a motor was cutting its own power because it was hot
      aim     [motion, x, y, inches] - the last move in the step headed for a spot, that spot, and for a straight
              drive how far it was told to go
      alerts  the robot's alerts during the step
    samples [(t, (x, y, theta), ext)] and events [(t, kind, msg)] are in time order."""
    # Resting tilt - what pitch and roll read sitting flat, so a crooked IMU mount doesn't read as tipping
    pitch = sorted(s[2][PITCH] for s in samples if fin(s[2][PITCH]))
    roll = sorted(s[2][ROLL] for s in samples if fin(s[2][ROLL]))
    base = (pitch[len(pitch) // 2], roll[len(roll) // 2]) if pitch and roll else None
    times = [s[0] for s in samples]
    # Where odom jumped because a reset set it - those jumps aren't the robot sliding
    resets = [t for t, kind, msg in events if kind == "DIST" or (kind == "ALERT" and (OLD_FIX_RE.match(msg) or WALL_RE.match(msg)))]
    edges = [t0 + st[1] for st in steps] + [t1 + 1e-6]
    # Events go to the step whose STEP line they follow in the file - a STOP can share its millisecond with the
    # next step's STEP line, and still belongs to the step before
    per_step = [[] for _ in steps]
    k = -1
    for e in events:
        if e[1] == "STEP" and STEP_RE.match(e[2]):
            k += 1
        elif 0 <= k < len(steps):
            per_step[k].append(e)

    def r2(v):
        return round(v, 2) if fin(v) else None

    for k, st in enumerate(steps):
        a, b = edges[k], edges[k + 1]
        ss = samples[bisect.bisect_left(times, a):bisect.bisect_left(times, b)]
        stop = fix = wall = aim = None
        alerts = []
        for _, kind, msg in per_step[k]:
            if kind == "MOVE":
                m = MOVE_RE.match(msg)
                if m and fin(num(m.group(2))) and fin(num(m.group(3))):
                    amount = num(m.group(8)) if m.group(1) == "DRIVE" and m.group(8) else math.nan
                    aim = [m.group(1), r2(num(m.group(2))), r2(num(m.group(3))), r2(amount)]
            elif kind == "STOP":
                m = STOP_RE.match(msg)
                if m:
                    e1 = abs(num(m.group(2)))
                    e2 = abs(num(m.group(3))) if m.group(3) else math.nan
                    stop = [m.group(1), r2(max(e1, e2) if m.group(1) == "DRIVE" and fin(e2) else e1)]
            elif kind in ("DIST", "ALERT"):
                m = WALL_RE.search(msg)
                if m:
                    wall = max(wall or 0, abs(ang_diff(num(m.group(2)), num(m.group(1)))))
                else:
                    m = FIX_RE.search(msg) if kind == "DIST" else OLD_FIX_RE.match(msg)
                    if m:
                        fix = max(fix or 0, abs(num(m.group(1))))
            if kind == "ALERT" and len(alerts) < 5:
                alerts.append(msg)

        slide = push = lim = heat = 0.0
        for i in range(1, len(ss)):
            (ta, pa, xa), (tb, pb, xb) = ss[i - 1], ss[i]
            dt = tb - ta
            if not 0 < dt <= 0.25:
                continue
            if fin(xb[DRIVE_LIM]) and xb[DRIVE_LIM] > 0:
                lim += dt
            if fin(xb[TEMP_LIM]) and xb[TEMP_LIM] > 0:
                heat += dt
            amps = [v for v in (xb[MA_L], xb[MA_R]) if fin(v)]
            rpm = [abs(v) for v in (xb[VL], xb[VR]) if fin(v)]
            if amps and rpm and sum(amps) / len(amps) > PUSH_MA and max(rpm) < PUSH_RPM:
                push += dt
            if not all(fin(v) for v in pa + pb):
                continue
            j = bisect.bisect_right(resets, ta)
            if j < len(resets) and resets[j] <= tb:
                continue
            dx, dy = pb[0] - pa[0], pb[1] - pa[1]
            if math.hypot(dx, dy) > 6:  # faster than any robot - odom got set
                continue
            # theta 0 faces +y and turns clockwise, so the robot's right is (cos, -sin)
            th = math.radians(pa[2] + ang_diff(pb[2], pa[2]) / 2)
            lat = dx * math.cos(th) - dy * math.sin(th)
            if abs(lat) >= 0.05:  # under that is odom noise
                slide += abs(lat)

        def most(idx):
            return max((s[2][idx] for s in ss if fin(s[2][idx])), default=None)

        tilt = None
        if base:
            tilt = max((math.hypot(s[2][PITCH] - base[0], s[2][ROLL] - base[1]) for s in ss
                        if fin(s[2][PITCH]) and fin(s[2][ROLL])), default=None)
        top = max((max(abs(s[2][VL]), abs(s[2][VR])) for s in ss if fin(s[2][VL]) and fin(s[2][VR])), default=None)
        many = len(ss) > 1
        has_lim = any(fin(s[2][DRIVE_LIM]) for s in ss)  # logs from before the limit columns existed
        st.append({
            "stop": stop, "fix": r2(fix), "wall": r2(wall), "jolt": r2(most(JOLT)), "tilt": r2(tilt),
            "slide": r2(slide) if many else None, "push": r2(push) if many else None, "top": r2(top),
            "batt": r2(next((s[2][BATT] for s in ss if fin(s[2][BATT])), None)), "hot": r2(most(T_DRIVE)),
            "lim": r2(lim) if many and has_lim else None, "heat": r2(heat) if many and has_lim else None,
            "aim": aim, "alerts": alerts,
        })


def summarize(path):
    rows = []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        reader = csv.reader(f)
        header = next(reader, [])
        col = {h.strip(): i for i, h in enumerate(header)}
        ti, mi, msgi = col.get("t", 1), col.get("mode", 2), col.get("msg", 3)
        bi = col.get("batt")
        # Every line - samples and events - has the pose in the x, y, theta columns
        xi, yi, hi = col.get("x", 4), col.get("y", 5), col.get("theta", 6)
        ext_i = [col.get(k) for k in EXT]
        for r in reader:
            if not r or not r[0]:
                continue
            t = num(r[ti]) if len(r) > ti else math.nan
            if not math.isfinite(t):
                continue
            mode = (r[mi] if len(r) > mi else "") or "D"
            msg = r[msgi] if len(r) > msgi else ""
            sample = r[0] == "S"
            batt = num(r[bi]) if sample and bi is not None and len(r) > bi else math.nan
            pose = tuple(num(r[i]) if len(r) > i else math.nan for i in (xi, yi, hi))
            ext = tuple(num(r[i]) if i is not None and len(r) > i else math.nan for i in ext_i) if sample else None
            rows.append((t / 1000.0, mode, r[0], msg, batt, pose, ext))
    rows.sort(key=lambda r: r[0])

    def clean(v):
        return round(v, 2) if math.isfinite(v) else None

    parts = []
    counts = {}
    for t, mode, kind, msg, batt, pose, ext in rows:
        if not parts or parts[-1]["mode"] != mode:
            counts[mode] = counts.get(mode, 0) + 1
            parts.append({"mode": mode, "n": counts[mode], "t0": t, "t1": t, "alerts": 0, "alertMsgs": [],
                          "scores": 0, "steps": [], "end": None, "name": None, "_s": [], "_e": []})
        p = parts[-1]
        p["t1"] = t
        if mode == "A":  # kept for step_metrics
            if kind == "S":
                p["_s"].append((t, pose, ext))
            else:
                p["_e"].append((t, kind, msg))
        if kind == "S":
            p["end"] = [clean(v) for v in pose]
        elif kind == "ALERT":
            p["alerts"] += 1
            if len(p["alertMsgs"]) < 100:  # the page explains them in the run list
                p["alertMsgs"].append(msg)
        elif kind == "SCORE":
            p["scores"] += 1
        elif kind == "NAME":  # RUN_AUTON(skillz) in main.cpp - which auton this is
            p["name"] = p["name"] or msg.strip() or None
        elif kind == "STEP":
            # "step 3: drive to first goal | 1.45 s in, ..." - the page lines steps up across runs of the same auton
            m = STEP_RE.match(msg)
            if m:
                p["steps"].append([m.group(1), round(t - p["t0"], 3)] + [clean(v) for v in pose])

    for p in parts:
        samples, events = p.pop("_s"), p.pop("_e")
        if p["steps"]:
            step_metrics(samples, events, p["steps"], p["t0"], p["t1"])

    start = next((r[3] for r in rows if r[2] in ("MODE", "E") and r[3].startswith("program start")), "")
    # "built Nov 28 2026 14:03:12  1764338592" - the robot code's link time, the same for every run of the same code
    build = None
    for r in rows:
        m = BUILD_RE.match(r[3]) if r[2] == "BUILD" else None
        if m:
            build = {"at": m.group(1), "id": int(m.group(2))}
            break
    batts = [r[4] for r in rows if math.isfinite(r[4])]
    return {
        "lines": len(rows),
        "t0": rows[0][0] if rows else 0,
        "t1": rows[-1][0] if rows else 0,
        "start": start,
        "build": build,
        "battery": [batts[0], batts[-1]] if batts else None,
        "alerts": sum(p["alerts"] for p in parts),
        "parts": parts,
    }


class Library:
    def __init__(self, logs, card, copy):
        self.logs = logs
        self.card_arg = card
        self.copy = copy
        self.syncer = Syncer(logs)
        self.cache = {}  # path -> (size, mtime, summary)
        self.lock = threading.Lock()
        self.notes_path = logs / "notes.json"
        self.last_copied = []
        self.last_copied_at = 0
        self.strats = strat_analyzer.StratCatalog()
        self.strat_cache = {}  # (path, size, mtime, autons_mtime) -> analysis dict

    def analyze_strat(self, path):
        try:
            st = path.stat()
            ast = self.strats.path.stat().st_mtime if self.strats.path.exists() else 0
        except OSError:
            return {}
        key = (str(path), st.st_size, st.st_mtime, ast)
        hit = self.strat_cache.get(key)
        if hit is not None:
            return hit
        res = strat_analyzer.analyze_csv(path, self.strats)
        self.strat_cache[key] = res
        return res

    def notes(self):
        try:
            return json.loads(self.notes_path.read_text())
        except (OSError, ValueError):
            return {}

    def save_note(self, name, note):
        with self.lock:
            notes = self.notes()
            if note.strip():
                notes[name] = note
            else:
                notes.pop(name, None)
            tmp = self.notes_path.with_suffix(".tmp")
            tmp.write_text(json.dumps(notes, indent=1, sort_keys=True))
            os.replace(tmp, self.notes_path)

    def files(self, cards):
        """name -> path.  The logs folder wins over the card when both have it."""
        out = {}
        sources = ([] if self.copy else cards) + [self.logs]
        for d in sources:
            try:
                for p in d.glob("run_*.csv"):
                    if RUN_NAME.match(p.name):
                        out[p.name] = p
            except OSError:
                pass
        return out

    def scan(self):
        with self.lock:
            cards = find_cards(self.card_arg)
            if self.copy:
                for card in cards:
                    copied = self.syncer.sync(card)
                    if copied:
                        print(f"  copied {len(copied)} new run(s) off {card}: {', '.join(copied)}")
                        self.last_copied = copied
                        self.last_copied_at = time.time()
            files = self.files(cards)
            notes = self.notes()
            runs = []
            for name, path in files.items():
                try:
                    st = path.stat()
                except OSError:
                    continue
                cached = self.cache.get(str(path))
                if not cached or cached[0] != st.st_size or cached[1] != st.st_mtime:
                    try:
                        cached = (st.st_size, st.st_mtime, summarize(path))
                    except (OSError, csv.Error) as e:
                        print(f"  couldn't read {name}: {e}")
                        continue
                    self.cache[str(path)] = cached
                summary = cached[2]
                mtime = st.st_mtime
                if mtime < BOGUS_MTIME:
                    mtime = parse_build_time(summary.get("build")) or 0
                runs.append({"name": name, "size": st.st_size, "mtime": mtime,
                             "where": "card" if path.parent != self.logs else "laptop",
                             "note": notes.get(name, ""), **summary})
            runs.sort(key=lambda r: (r["mtime"], run_number(r["name"]), r["name"]), reverse=True)
            recent = self.last_copied if time.time() - self.last_copied_at < 60 else []
            body = {"cards": [str(c) for c in cards], "logs": str(self.logs), "copy": self.copy,
                    "copied": recent, "runs": runs}
            body["version"] = hashlib.sha1(json.dumps(body, sort_keys=True).encode()).hexdigest()[:12]
            return body, files


# ---------------------------------------------------------------------------
# Server
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# Ask AI - an OpenRouter model's read of one moment.  The page sends what it measured there; this adds the
# instructions, asks the model, and keeps the answer in logs/ai_answers.json so opening the same moment again
# costs nothing.  The key stays here: it's never sent to the page.
# ---------------------------------------------------------------------------

OPENROUTER_URL = "https://openrouter.ai/api/v1/chat/completions"
DEFAULT_MODEL = "anthropic/claude-haiku-5.5"  # about $0.002 a question with the other runs (Nov 2026 prices)
# Haiku 5.5 always thinks first, and the thinking counts against max_tokens - a thinking budget doesn't cap it
# (it's adaptive), so keep the effort low and leave plenty of room.  A typical answer: ~1800 thinking + ~700 answer
AI_MAX_TOKENS = 8000
AI_EFFORT = "low"
KEY_FILE = Path.home() / ".config" / "runviewer" / "openrouter_key"
AI_MAX_CONTEXT = 120_000  # characters - one moment with the other runs is about 20000

AI_SYSTEM = """You help a high-school VEX V5 robotics team work out what their robot did at one moment, from the \
robot's own sensor log.

The robot: a tank drive with odometry (EZ-Template: x and y in inches from the field center, heading in degrees, \
0 = facing +y, turning clockwise), an IMU, a lift and an arm (each with a target the code sets), and a pneumatic \
claw with a distance sensor that sees the pin it carries - under 100 mm with the claw closed means it is holding \
a pin.  In autonomous, distance sensors reset odometry against the field walls.  Rows are logged every 50 ms.

You get: what the viewer flagged and its own rule-based diagnosis, what the robot was doing, every reading 0.5 s \
before and at the moment next to its normal range, the readings every 0.1 s around the moment, and the events the \
robot logged.  Times are seconds from the moment (negative = before).  Then the other runs: one line per run, and \
when it applies the same auton step in every other run of that auton (at the same point into the step) and the \
claw drops in other runs with the viewer's diagnosis of each.

Rules:
- Use only this data.  Quote the numbers that matter, with their times.
- Say whether the data backs up the viewer's diagnosis or points somewhere else.
- Compare with the other runs: what is different in this run where it went wrong, and does the same problem happen
  in other runs too (a pattern) or only here (a one-off)?
- If the data can't tell, say so and say what test or extra logging would.
- Plain words a student understands.  Under 220 words.
- If the team asks a question, answer it first.

Format exactly:
**What happened** 1-3 sentences.
**Evidence**
- 2-4 bullets with numbers
**Other runs**
- 1-3 bullets: what is different here, and whether it happens in other runs
**Try**
- 1-3 concrete things to check or change (mechanical, code or driving)
**Confidence** high, medium or low, and why in one sentence."""


class AI:
    def __init__(self, logs, model):
        self.model = model
        self.cache_path = logs / "ai_answers.json"
        self.lock = threading.Lock()

    @staticmethod
    def key():
        k = os.environ.get("OPENROUTER_API_KEY", "").strip()
        if k:
            return k, "env"
        try:
            k = KEY_FILE.read_text().strip()
        except OSError:
            k = ""
        return (k, "file") if k else ("", None)

    def status(self):
        k, source = self.key()
        return {"ready": bool(k), "model": self.model, "source": source}

    @staticmethod
    def save_key(key):
        KEY_FILE.parent.mkdir(parents=True, exist_ok=True)
        tmp = KEY_FILE.with_suffix(".tmp")
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)  # only you can read it
        with os.fdopen(fd, "w") as f:
            f.write(key + "\n")
        os.replace(tmp, KEY_FILE)

    @staticmethod
    def forget_key():
        try:
            KEY_FILE.unlink()
        except OSError:
            pass

    def cached(self):
        try:
            return json.loads(self.cache_path.read_text())
        except (OSError, ValueError):
            return {}

    def ask(self, context, question, fresh):
        """(status, body) - body is {text, model, tokens, cost, cached} or {error}"""
        key, _ = self.key()
        if not key:
            return HTTPStatus.BAD_REQUEST, {"error": "No OpenRouter key yet - paste one in first."}
        user = context if not question else f"{context}\n\nThe team asks: {question}"
        ck = hashlib.sha256(json.dumps([self.model, AI_SYSTEM, user]).encode()).hexdigest()
        if not fresh:
            hit = self.cached().get(ck)
            if hit:
                return HTTPStatus.OK, {**hit, "cached": True}
        body = {
            "model": self.model, "max_tokens": AI_MAX_TOKENS, "temperature": 0.2,
            "reasoning": {"effort": AI_EFFORT, "exclude": True},
            "messages": [{"role": "system", "content": AI_SYSTEM}, {"role": "user", "content": user}],
        }
        req = urllib.request.Request(OPENROUTER_URL, data=json.dumps(body).encode(), method="POST",
                                     headers={"Authorization": f"Bearer {key}", "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=90) as r:
                data = json.load(r)
        except urllib.error.HTTPError as e:
            try:
                msg = json.load(e).get("error", {}).get("message", "")
            except (ValueError, AttributeError):
                msg = ""
            why = {401: "OpenRouter didn't accept the key - check it, or paste a new one.",
                   402: "The OpenRouter account is out of credit.",
                   429: "OpenRouter says too many requests - wait a moment and try again."}.get(e.code)
            return HTTPStatus.BAD_GATEWAY, {"error": why or f"OpenRouter said {e.code}: {msg or e.reason}"}
        except (urllib.error.URLError, TimeoutError, OSError) as e:
            return HTTPStatus.BAD_GATEWAY, {"error": f"Couldn't reach OpenRouter - is this laptop online? ({e})"}
        except ValueError:
            return HTTPStatus.BAD_GATEWAY, {"error": "OpenRouter sent back something that isn't JSON."}
        if data.get("error"):
            return HTTPStatus.BAD_GATEWAY, {"error": f"OpenRouter: {data['error'].get('message', data['error'])}"}
        try:
            choice = data["choices"][0]
            content = choice["message"].get("content") or ""
        except (KeyError, IndexError, TypeError, AttributeError):
            choice, content = {}, ""
        cut = choice.get("finish_reason") == "length"
        if isinstance(content, list):  # some providers send parts
            content = "".join(p.get("text", "") for p in content if isinstance(p, dict))
        if not content.strip():
            why = " - it ran out of room while thinking" if cut else ""
            return HTTPStatus.BAD_GATEWAY, {"error": f"{self.model} sent back an empty answer{why}.  Try again, or "
                                                     f"start the viewer with a different --model."}
        if cut:
            content = content.rstrip() + "\n\n(The answer was cut off - it hit the length limit.)"
        usage = data.get("usage") or {}
        out = {"text": content.strip(), "model": data.get("model") or self.model,
               "tokens": usage.get("total_tokens"), "cost": usage.get("cost"), "at": time.time()}
        with self.lock:
            cache = self.cached()
            cache[ck] = out
            tmp = self.cache_path.with_suffix(".tmp")
            tmp.write_text(json.dumps(cache, indent=1))
            os.replace(tmp, self.cache_path)
        return HTTPStatus.OK, {**out, "cached": False}


def make_handler(lib, ai):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):  # quiet - the terminal is for copy messages
            pass

        def send(self, status, body, ctype="application/json", extra=None):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        # Only this laptop's own viewer page may use the AI routes: another website open in the browser can't
        # send the custom header without the CORS preflight this server never answers, and the Host check stops
        # a DNS-rebinding page.  Without this any page could spend the OpenRouter credit
        def from_viewer(self):
            host = (self.headers.get("Host") or "").rsplit(":", 1)[0]
            return host in ("127.0.0.1", "localhost") and self.headers.get("X-Runviewer") == "1"

        def read_json(self, limit=200_000):
            length = min(int(self.headers.get("Content-Length", 0) or 0), limit)
            data = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(data, dict):
                raise ValueError("not an object")
            return data

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/api/ai/status":
                if not self.from_viewer():
                    self.send(HTTPStatus.FORBIDDEN, json.dumps({"error": "only the viewer page can use this"}))
                    return
                self.send(HTTPStatus.OK, json.dumps(ai.status()))
                return
            if url.path in PAGE_FILES:
                f = PAGE_DIR / PAGE_FILES[url.path]
                try:
                    self.send(HTTPStatus.OK, f.read_bytes(), CONTENT_TYPES[f.suffix])
                except OSError:
                    self.send(HTTPStatus.NOT_FOUND, "missing " + f.name, "text/plain")
                return
            if url.path == "/api/runs":
                body, _ = lib.scan()
                self.send(HTTPStatus.OK, json.dumps(body))
                return
            if url.path == "/api/run":
                name = parse_qs(url.query).get("name", [""])[0]
                _, files = lib.scan()
                path = files.get(name) if RUN_NAME.match(name) else None
                if path is None:
                    self.send(HTTPStatus.NOT_FOUND, json.dumps({"error": f"no run called {name}"}))
                    return
                try:
                    self.send(HTTPStatus.OK, path.read_bytes(), "text/csv; charset=utf-8")
                except OSError as e:
                    self.send(HTTPStatus.INTERNAL_SERVER_ERROR, json.dumps({"error": str(e)}))
                return
            if url.path == "/api/strat":
                name = parse_qs(url.query).get("name", [""])[0]
                _, files = lib.scan()
                path = files.get(name) if RUN_NAME.match(name) else None
                if path is None:
                    self.send(HTTPStatus.NOT_FOUND, json.dumps({"error": f"no run called {name}"}))
                    return
                try:
                    self.send(HTTPStatus.OK, json.dumps(lib.analyze_strat(path)))
                except (OSError, csv.Error) as e:
                    self.send(HTTPStatus.INTERNAL_SERVER_ERROR, json.dumps({"error": str(e)}))
                return
            if url.path == "/api/strats":
                self.send(HTTPStatus.OK, json.dumps(lib.strats.get()))
                return
            self.send(HTTPStatus.NOT_FOUND, json.dumps({"error": "not found"}))

        def do_POST(self):
            path = urlparse(self.path).path
            if path.startswith("/api/ai/"):
                self.post_ai(path)
                return
            if path != "/api/note":
                self.send(HTTPStatus.NOT_FOUND, json.dumps({"error": "not found"}))
                return
            try:
                length = min(int(self.headers.get("Content-Length", 0)), 100_000)
                data = json.loads(self.rfile.read(length) or b"{}")
                name, note = str(data.get("name", "")), str(data.get("note", ""))[:5000]
            except (ValueError, TypeError):
                self.send(HTTPStatus.BAD_REQUEST, json.dumps({"error": "bad note"}))
                return
            if not RUN_NAME.match(name):
                self.send(HTTPStatus.BAD_REQUEST, json.dumps({"error": "bad run name"}))
                return
            lib.save_note(name, note)
            self.send(HTTPStatus.OK, json.dumps({"ok": True}))

        def post_ai(self, path):
            if not self.from_viewer():
                self.send(HTTPStatus.FORBIDDEN, json.dumps({"error": "only the viewer page can use this"}))
                return
            try:
                data = self.read_json()
            except (ValueError, TypeError):
                self.send(HTTPStatus.BAD_REQUEST, json.dumps({"error": "bad request"}))
                return
            if path == "/api/ai/key":
                key = str(data.get("key", "")).strip()
                if data.get("forget"):
                    ai.forget_key()
                elif not re.fullmatch(r"[\w-]{20,200}", key):
                    self.send(HTTPStatus.BAD_REQUEST, json.dumps({"error": "That doesn't look like an OpenRouter key "
                                                                           "(they start sk-or-)."}))
                    return
                else:
                    ai.save_key(key)
                self.send(HTTPStatus.OK, json.dumps(ai.status()))
                return
            if path == "/api/ai/ask":
                context = str(data.get("context", ""))[:AI_MAX_CONTEXT]
                question = str(data.get("question", "")).strip()[:1000]
                if not context.strip():
                    self.send(HTTPStatus.BAD_REQUEST, json.dumps({"error": "nothing to ask about"}))
                    return
                status, body = ai.ask(context, question, bool(data.get("fresh")))
                self.send(status, json.dumps(body))
                return
            self.send(HTTPStatus.NOT_FOUND, json.dumps({"error": "not found"}))

    return Handler


def main():
    ap = argparse.ArgumentParser(prog="runviewer.py", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--logs", default=str(HERE.parent / "logs"))
    ap.add_argument("--card")
    ap.add_argument("--no-copy", action="store_true")
    ap.add_argument("--port", type=int, default=8917)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--model", default=os.environ.get("RUNVIEWER_MODEL", DEFAULT_MODEL))
    args = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)  # copy messages show up right away even when piped

    logs = Path(args.logs).expanduser().resolve()
    logs.mkdir(parents=True, exist_ok=True)
    lib = Library(logs, args.card, not args.no_copy)
    body, _ = lib.scan()
    if body["cards"]:
        print(f"SD card: {', '.join(body['cards'])}")
    else:
        print("No SD card found yet - plug it in any time (or use --card PATH)")
    print(f"Runs kept in {logs}  ({len(body['runs'])} so far)")

    try:
        server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(lib, AI(logs, args.model)))
    except OSError as e:
        print(f"Can't use port {args.port} ({e}) - is the viewer already running?  Try --port {args.port + 1}")
        sys.exit(1)
    url = f"http://127.0.0.1:{args.port}/"
    print(f"Viewer: {url}   (Ctrl+C to stop)")
    if not args.no_browser:
        threading.Timer(0.3, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
