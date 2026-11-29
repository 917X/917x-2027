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

Plain Python 3 - nothing to install, and nothing it serves comes from the internet, so it works at competitions.
It only listens on this laptop (127.0.0.1).
"""

import argparse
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
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
PAGE_DIR = HERE / "runviewer"
PAGE_FILES = {"/": "index.html", "/index.html": "index.html", "/app.js": "app.js", "/charts.js": "charts.js",
              "/style.css": "style.css"}
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                 ".css": "text/css; charset=utf-8"}
RUN_NAME = re.compile(r"^run_\d{4}(_[\w-]+)?\.csv$")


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
                if dest.exists() and not filecmp.cmp(src, dest, shallow=True):
                    stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(st.st_mtime))
                    dest = self.logs / f"{src.stem}_{stamp}.csv"
                if not dest.exists():
                    shutil.copy2(src, dest)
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


def summarize(path):
    rows = []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        reader = csv.reader(f)
        header = next(reader, [])
        col = {h.strip(): i for i, h in enumerate(header)}
        ti, mi, msgi = col.get("t", 1), col.get("mode", 2), col.get("msg", 3)
        bi = col.get("batt")
        for r in reader:
            if not r or not r[0]:
                continue
            t = num(r[ti]) if len(r) > ti else math.nan
            if not math.isfinite(t):
                continue
            mode = (r[mi] if len(r) > mi else "") or "D"
            msg = r[msgi] if len(r) > msgi else ""
            batt = num(r[bi]) if r[0] == "S" and bi is not None and len(r) > bi else math.nan
            rows.append((t / 1000.0, mode, r[0], msg, batt))
    rows.sort(key=lambda r: r[0])

    parts = []
    counts = {}
    for t, mode, kind, msg, batt in rows:
        if not parts or parts[-1]["mode"] != mode:
            counts[mode] = counts.get(mode, 0) + 1
            parts.append({"mode": mode, "n": counts[mode], "t0": t, "t1": t, "alerts": 0, "scores": 0, "steps": 0})
        p = parts[-1]
        p["t1"] = t
        if kind == "ALERT":
            p["alerts"] += 1
        elif kind == "SCORE":
            p["scores"] += 1
        elif kind == "STEP":
            p["steps"] += 1

    start = next((r[3] for r in rows if r[2] in ("MODE", "E") and r[3].startswith("program start")), "")
    batts = [r[4] for r in rows if math.isfinite(r[4])]
    return {
        "lines": len(rows),
        "t0": rows[0][0] if rows else 0,
        "t1": rows[-1][0] if rows else 0,
        "start": start,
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
                runs.append({"name": name, "size": st.st_size, "mtime": st.st_mtime,
                             "where": "card" if path.parent != self.logs else "laptop",
                             "note": notes.get(name, ""), **cached[2]})
            runs.sort(key=lambda r: (r["mtime"], r["name"]), reverse=True)
            recent = self.last_copied if time.time() - self.last_copied_at < 60 else []
            body = {"cards": [str(c) for c in cards], "logs": str(self.logs), "copy": self.copy,
                    "copied": recent, "runs": runs}
            body["version"] = hashlib.sha1(json.dumps(body, sort_keys=True).encode()).hexdigest()[:12]
            return body, files


# ---------------------------------------------------------------------------
# Server
# ---------------------------------------------------------------------------

def make_handler(lib):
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

        def do_GET(self):
            url = urlparse(self.path)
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
            self.send(HTTPStatus.NOT_FOUND, json.dumps({"error": "not found"}))

        def do_POST(self):
            if urlparse(self.path).path != "/api/note":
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

    return Handler


def main():
    ap = argparse.ArgumentParser(prog="runviewer.py", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--logs", default=str(HERE.parent / "logs"))
    ap.add_argument("--card")
    ap.add_argument("--no-copy", action="store_true")
    ap.add_argument("--port", type=int, default=8917)
    ap.add_argument("--no-browser", action="store_true")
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
        server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(lib))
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
