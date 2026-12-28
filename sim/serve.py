#!/usr/bin/env python3
"""Live tuning: runs the simulator and serves the newest replay at http://localhost:8765. The page reruns it with
other settings, and it reruns by itself when you save code or sim/robot-body.txt.

Start it with:  sh sim/run-sim.sh --serve ["Auton Name"] [--port 8765] [--no-open] [run-sim options]
(from the robot project; run-sim.sh starts this from the project's folder). API: see the docs at the end.
"""
import http.server
import json
import os
import re
import subprocess
import sys
import threading
import time
import urllib.parse
import webbrowser

SETTINGS = "sim/robot-body.txt"
WATCH_DIRS = ["src", "include", "custom", "sim"]
WATCH_SKIP = ("sim/build", "sim/deps", "sim/out", "sim/vendor")
WATCH_EXT = (".cpp", ".c", ".h", ".hpp", ".txt")

lock = threading.Lock()
wake = threading.Condition(lock)
state = {"run": 0, "state": "idle", "message": "", "log": [], "watch": True, "changed": [], "autons": []}
options = {"auton": "", "start": "", "time": 60, "seed": 1, "ideal": False, "walls": False}
extra_args = []
pending = None          # Files that changed (or [] for a manual run) when a run is wanted; None = nothing to do
replays = {}            # run -> replay path
paths = {}              # run -> (options, [[t, x, y, heading], ...])


def log(line):
    state["log"].append(line.rstrip("\n"))
    del state["log"][:-200]


def read_settings():
    """robot-body.txt as the page shows it: section comments and settings, in file order."""
    out, section = [], []
    try:
        lines = open(SETTINGS).read().splitlines()
    except OSError:
        return []
    for line in lines:
        stripped = line.strip()
        if stripped.startswith("#"):
            section.append(stripped.lstrip("# ").rstrip())
            continue
        m = re.match(r"\s*([A-Za-z_.]+)\s*=\s*([^#]*?)\s*(?:#\s*(.*))?$", line)
        if not m:
            section = []
            continue
        if section:
            out.append({"section": " ".join(section)})
            section = []
        comment = m.group(3) or ""
        out.append({"key": m.group(1), "value": m.group(2), "comment": comment, "guess": "GUESS" in comment})
    return out


def write_settings(changes):
    lines = open(SETTINGS).read().splitlines()
    known = set()
    for i, line in enumerate(lines):
        m = re.match(r"(\s*([A-Za-z_.]+)\s*=\s*)([^#]*?)(\s*#.*)?$", line)
        if not m or m.group(2) not in changes:
            continue
        key = m.group(2)
        known.add(key)
        old_value, comment = m.group(3), m.group(4) or ""
        value = str(changes[key]).strip()
        # Keep the comment where it was when the value fits
        pad = comment[: len(comment) - len(comment.lstrip())]
        if comment:
            pad = " " * max(1, len(old_value) + len(pad) - len(value))
        lines[i] = m.group(1) + value + (pad + comment.lstrip() if comment else "")
    unknown = [k for k in changes if k not in known]
    if unknown:
        raise ValueError("not in robot-body.txt: " + ", ".join(unknown))
    with open(SETTINGS, "w") as f:
        f.write("\n".join(lines) + "\n")


def snapshot():
    files = {}
    for top in WATCH_DIRS:
        for root, dirs, names in os.walk(top):
            if root.startswith(WATCH_SKIP):
                dirs[:] = []
                continue
            for name in names:
                if name.endswith(WATCH_EXT) and name != "robot-shapes.txt":
                    path = os.path.join(root, name)
                    try:
                        files[path] = os.stat(path).st_mtime
                    except OSError:
                        pass
    return files


def request_run(changed):
    global pending
    with wake:
        pending = (pending or []) + [c for c in changed if c not in (pending or [])]
        wake.notify()


def extract_path(replay):
    """The robot's true path from a replay, 20 times a second."""
    with open(replay) as f:
        html = f.read()
    start = html.find("{", html.find("var SIM = "))
    sim, _ = json.JSONDecoder().raw_decode(html, start)
    out, next_t = [], 0.0
    for s in sim.get("samples", []):
        if s[0] >= next_t:
            out.append([s[0], s[1], s[2], s[3]])
            next_t = s[0] + 0.05
    return out


def run_once(changed):
    n = state["run"] + 1
    out = f"sim/out/live-{n}.html"
    args = ["sh", "sim/run-sim.sh"]
    if options["auton"]:
        args.append(options["auton"])
    if options["start"]:
        args += ["--start", str(options["start"])]
    if options["time"]:
        args += ["--time", str(options["time"])]
    if options["seed"]:
        args += ["--seed", str(options["seed"])]
    if options["ideal"]:
        args.append("--ideal")
    if options["walls"]:
        args.append("--walls")
    args += extra_args + ["--out", out]
    with lock:
        state.update(state="building", changed=changed, message="Building..." if changed else "Starting...")
        state["log"] = []
        log("$ " + " ".join(args))
    proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    summary = ""
    for line in proc.stdout:
        with lock:
            log(line)
            if line.startswith("Simulating"):
                state.update(state="running", message=line.strip())
            if re.match(r"\S.* after [0-9.]+ s \(", line):
                summary = line.strip()
    code = proc.wait()
    if code == 0 and os.path.exists(out):
        path = extract_path(out)
        with lock:
            replays[n] = out
            paths[n] = (dict(options), path)
            for old in [r for r in replays if r < n - 2]:  # Keep the last few replays on disk
                try:
                    os.remove(replays.pop(old))
                except OSError:
                    pass
            state.update(run=n, state="idle", message=summary or "Done")
    else:
        with lock:
            errors = [l for l in state["log"] if "error" in l.lower()]
            state.update(state="failed", message=(errors[0] if errors else (state["log"][-1] if state["log"] else "Failed")).strip())


def worker():
    global pending
    while True:
        with wake:
            while pending is None:
                wake.wait()
            changed, pending = pending, None
        run_once(changed)


def watcher():
    last = snapshot()
    while True:
        time.sleep(1)
        now = snapshot()
        changed = sorted(p for p in set(now) | set(last) if now.get(p) != last.get(p))
        last = now
        if changed and state["watch"]:
            time.sleep(0.5)  # Let the editor finish saving
            last = snapshot()
            request_run(changed)


WAITING = b"""<!doctype html><meta charset=utf-8><meta http-equiv=refresh content=2><title>RW Sim</title>
<body style="font:16px system-ui;margin:40px">Building and running the first simulation... this page reloads itself.</body>"""


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send(self, code, body, kind="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def body(self):
        length = int(self.headers.get("Content-Length") or 0)
        try:
            return json.loads(self.rfile.read(length) or b"{}")
        except ValueError:
            return None

    def do_GET(self):
        url = urllib.parse.urlparse(self.path)
        if url.path == "/":
            with lock:
                n = state["run"]
                replay = replays.get(n)
            if not replay:
                return self.send(200, WAITING, "text/html; charset=utf-8")
            with open(replay, "rb") as f:
                page = f.read().replace(b"var SIM = ", b"window.SIM_RUN = %d; var SIM = " % n, 1)
            return self.send(200, page, "text/html; charset=utf-8")
        if url.path == "/api/status":
            with lock:
                status = dict(state, options=options, settings=read_settings())
            return self.send(200, status)
        if url.path == "/api/samples":
            which = urllib.parse.parse_qs(url.query).get("run", ["previous"])[0]
            with lock:
                n = state["run"] - 1 if which == "previous" else int(which) if which.isdigit() else -1
                if n not in paths:
                    return self.send(404, {"error": "no such run"})
                opts, path = paths[n]
            return self.send(200, {"run": n, "options": opts, "samples": path})
        self.send(404, {"error": "not found"})

    def do_POST(self):
        url = urllib.parse.urlparse(self.path)
        data = self.body()
        if data is None:
            return self.send(400, {"error": "body isn't JSON"})
        if url.path == "/api/run":
            unknown = [k for k in data if k not in options]
            if unknown:
                return self.send(400, {"error": "unknown options: " + ", ".join(unknown)})
            with lock:
                options.update(data)
            request_run([])
            return self.send(202, {"ok": True})
        if url.path == "/api/settings":
            try:
                write_settings(data)
            except (ValueError, OSError) as e:
                return self.send(400, {"error": str(e)})
            return self.send(200, {"ok": True})  # The watcher sees robot-body.txt change and reruns
        if url.path == "/api/watch":
            state["watch"] = bool(data.get("on", True))
            return self.send(200, {"ok": True})
        self.send(404, {"error": "not found"})


def main():
    port, open_browser = 8765, True
    args = sys.argv[1:]
    i = 0
    while i < len(args):
        a = args[i]
        value = args[i + 1] if i + 1 < len(args) else None
        if a == "--port":
            port, i = int(value), i + 2
        elif a == "--no-open":
            open_browser, i = False, i + 1
        elif a in ("--start", "--time", "--seed"):
            options[a[2:]] = value if a == "--start" else float(value) if a == "--time" else int(value)
            i += 2
        elif a in ("--ideal", "--walls"):
            options[a[2:]], i = True, i + 1
        elif a.startswith("-"):
            takes_value = a in ("--size", "--body", "--profile", "--viewer")
            extra_args.extend(args[i:i + 2] if takes_value else [a])
            i += 2 if takes_value else 1
        else:
            options["auton"], i = a, i + 1
    listing = subprocess.run(["sh", "sim/run-sim.sh", "--list"], capture_output=True, text=True)
    state["autons"] = [l.strip() for l in listing.stdout.splitlines() if l.startswith("  ")]
    if listing.returncode != 0 and not state["autons"]:
        print(listing.stdout + listing.stderr)
        sys.exit("The simulator didn't build - fix the errors above")
    threading.Thread(target=worker, daemon=True).start()
    threading.Thread(target=watcher, daemon=True).start()
    request_run([])
    server = http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler)
    url = f"http://localhost:{port}/"
    print(f"Live replay at {url}  (Ctrl-C to stop). Reruns when you save code or {SETTINGS}.", flush=True)
    if open_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
