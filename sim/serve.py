#!/usr/bin/env python3
"""Live tuning: runs the simulator and serves the newest replay at http://localhost:8765. The page reruns it with
other settings, and it reruns by itself when you save code or sim/robot-body.txt.

Start it with:  sh sim/run-sim.sh --serve ["Auton Name"] [--port 8765] [--no-open] [run-sim options]
(from the robot project; run-sim.sh starts this from the project's folder). API: see the docs at the end.

Driving: http://localhost:8765/drive runs the robot's driver control live (run-sim.sh --live, sim/live.cpp) on the
empty field and drives it from the browser (sim/drive.html, sharing viewer.html's 3D view).
"""
import http.server
import json
import os
import re
import socket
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

# Live driving: one simulator at a time (started by the driver page, stopped a while after the last page closes)
DRIVE_PAGE = "sim/drive.html"
VIEWER = "sim/viewer.html"
DRIVE_IDLE_S = 30       # No driver page this long: stop the simulator
DEADMAN_S = 0.6         # No input from the page this long: let go of the controller
NO_INPUT = "0 0 0 0 0"
# The full field's start: the Skills start spot, facing into the field (driver mode starts with the claw out in front,
# which at the Skills heading would be in the wall). The empty field starts at --start
FIELD_START = "-0.5,-63.25,0"
drive_cv = threading.Condition()
drive = {"proc": None, "gen": 0, "status": "off", "message": "", "log": [], "header": None, "version": 0,
         "msg": None, "n": 0, "clients": 0, "idle_since": time.time(), "seq": 0, "pages": {}, "input": NO_INPUT,
         "input_at": 0.0, "events": [], "field": "full"}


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


def drive_log(line):
    drive["log"].append(line.rstrip("\n"))
    del drive["log"][:-200]


def drive_start():
    """Starts the live simulator unless it's running (or starting)."""
    with drive_cv:
        if drive["proc"] is not None or drive["status"] == "starting":
            return
        drive["gen"] += 1
        drive.update(status="starting", message="Building and starting...", log=[], input=NO_INPUT, events=[])
        drive_cv.notify_all()
        gen = drive["gen"]
    threading.Thread(target=drive_run, args=(gen,), daemon=True).start()


def drive_stop(status="off", message=""):
    with drive_cv:
        proc = drive["proc"]
        drive["gen"] += 1  # The old run's reader won't touch the state any more
        drive.update(proc=None, status=status, message=message)
        drive_cv.notify_all()
    if proc:
        proc.terminate()  # SIGTERM: run-sim.sh drops its build lock if it's still building


def drive_run(gen):
    args = ["sh", "sim/run-sim.sh", "--live"]
    with lock:
        if drive["field"] == "full":
            args += ["--start", FIELD_START]
        else:
            args.append("--walls")
            if options["start"]:
                args += ["--start", str(options["start"])]
        if options["seed"]:
            args += ["--seed", str(options["seed"])]
        if options["ideal"]:
            args.append("--ideal")
    args += extra_args
    proc = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    with drive_cv:
        if drive["gen"] != gen:
            proc.terminate()
            return
        drive["proc"] = proc
        drive_log("$ " + " ".join(args))

    def read_stderr():  # The build's errors, and the robot code's printing
        for line in proc.stderr:
            with drive_cv:
                if drive["gen"] == gen:
                    drive_log(line.decode(errors="replace"))
    threading.Thread(target=read_stderr, daemon=True).start()

    for line in proc.stdout:
        if line.startswith(b"S "):
            msg = line[2:].rstrip(b"\n")
            events = []
            if b'"events":["' in msg:  # Claw opened, closed, gripped...: kept for pages that join later
                m = json.loads(msg)
                events = [[m["t"], text] for text in m["state"]["events"]]
            with drive_cv:
                if drive["gen"] != gen:
                    break
                drive["msg"] = msg
                drive["n"] += 1
                drive["events"] += events
                drive_cv.notify_all()
        elif line.startswith(b"H "):
            header = line[2:].rstrip(b"\n").replace(b"</", b"<\\/")
            with drive_cv:
                if drive["gen"] != gen:
                    break
                if header != drive["header"]:
                    drive["header"] = header
                    drive["version"] += 1
                drive.update(status="running", message="")
                drive_cv.notify_all()
        else:
            with drive_cv:
                if drive["gen"] == gen:
                    drive_log(line.decode(errors="replace"))
    code = proc.wait()
    with drive_cv:
        if drive["gen"] != gen:
            return
        errors = [l for l in drive["log"] if "error" in l.lower()]
        drive.update(proc=None, status="failed",
                     message=(errors[0] if errors else drive["log"][-1] if drive["log"] else f"exit {code}").strip())
        drive_cv.notify_all()


def drive_input(page, seq, axes, buttons):
    """A page's controller -> the simulator's stdin. A page's older input that arrives late is dropped."""
    with drive_cv:
        proc = drive["proc"]
        if seq < drive["pages"].get(page, -1):
            return
        drive["pages"][page] = seq
        drive.update(seq=seq, input=" ".join(str(int(max(-127, min(127, a)))) for a in axes) + f" {int(buttons)}",
                     input_at=time.time())
        line = f"C {seq} {drive['input']}\n".encode()
    if proc:
        try:
            proc.stdin.write(line)
            proc.stdin.flush()
        except (BrokenPipeError, OSError, ValueError):
            pass


def drive_monitor():
    while True:
        time.sleep(0.1)
        with drive_cv:
            proc, quiet = drive["proc"], time.time() - drive["input_at"]
            idle = drive["clients"] == 0 and time.time() - drive["idle_since"] > DRIVE_IDLE_S
            held = drive["input"] != NO_INPUT
        if proc and idle:
            drive_stop()
        elif proc and held and quiet > DEADMAN_S:
            drive_input(None, drive["seq"], [0, 0, 0, 0], 0)


def drive_status():
    return {"status": drive["status"], "message": drive["message"], "version": drive["version"],
            "field": drive["field"], "log": drive["log"][-40:]}


DRIVE_WAITING = """<!doctype html><meta charset=utf-8><meta http-equiv=refresh content=1><title>RW Sim Drive</title>
<body style="font:16px system-ui;margin:40px"><p>Starting the live simulator ({status})... this page reloads itself.</p>
<p>{message}</p><pre style="font-size:12px">{log}</pre></body>"""


def drive_page():
    with drive_cv:
        header, version = drive["header"], drive["version"]
        status = drive_status()
    if header is None:
        esc = lambda s: s.replace("&", "&amp;").replace("<", "&lt;")
        return DRIVE_WAITING.format(status=status["status"], message=esc(status["message"]),
                                    log=esc("\n".join(status["log"][-20:]))).encode()
    with open(VIEWER) as f:
        viewer = f.read()
    with open(DRIVE_PAGE) as f:
        page = f.read()
    style = re.search(r"<style>.*?</style>", viewer, re.S).group(0)
    module = re.search(r'<script type="module">.*?</script>', viewer, re.S).group(0)
    page = page.replace("<!--VIEWER_STYLE-->", style, 1).replace("<!--VIEWER_3D-->", module, 1)
    page = page.replace("/*LIVE_VERSION*/0", str(version), 1)
    before, after = page.encode().split(b"/*LIVE_SIM*/null", 1)
    return before + header + after


WAITING = b"""<!doctype html><meta charset=utf-8><meta http-equiv=refresh content=2><title>RW Sim</title>
<body style="font:16px system-ui;margin:40px">Building and running the first simulation... this page reloads itself.
<p><a href="/drive">Drive the robot</a></p></body>"""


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
            page = page.replace(b"</header>", b'<a class="live" href="/drive" style="margin-left:auto">Drive the robot</a></header>', 1)
            return self.send(200, page, "text/html; charset=utf-8")
        if url.path == "/drive":
            drive_start()
            return self.send(200, drive_page(), "text/html; charset=utf-8")
        if url.path == "/api/drive/stream":
            return self.drive_stream()
        if url.path.startswith("/vendor/"):
            name = os.path.basename(url.path)
            try:
                with open(os.path.join("sim/vendor", name), "rb") as f:
                    return self.send(200, f.read(), "text/javascript; charset=utf-8")
            except OSError:
                return self.send(404, {"error": "not found"})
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

    def drive_stream(self):
        """Server-sent events: each update from the live simulator (data), and its status when that changes (status)."""
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        drive_start()
        with drive_cv:
            drive["clients"] += 1
            # The events so far (the page adds each update's own after these)
            history = json.dumps(drive["events"]).encode()
            seen_n = drive["n"]
        seen_status = None
        try:
            self.wfile.write(b"event: history\ndata: " + history + b"\n\n")
        except OSError:
            pass
        try:
            while True:
                with drive_cv:
                    drive_cv.wait_for(lambda: drive["n"] != seen_n or json.dumps(drive_status()) != seen_status, timeout=2)
                    n, msg, status = drive["n"], drive["msg"], json.dumps(drive_status())
                out = b""
                if status != seen_status:
                    out += b"event: status\ndata: " + status.encode() + b"\n\n"
                    seen_status = status
                if n != seen_n and msg:
                    out += b"data: " + msg + b"\n\n"
                seen_n = n
                self.wfile.write(out or b": ping\n\n")
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            with drive_cv:
                drive["clients"] -= 1
                drive["idle_since"] = time.time()

    def do_POST(self):
        url = urllib.parse.urlparse(self.path)
        data = self.body()
        if data is None:
            return self.send(400, {"error": "body isn't JSON"})
        if url.path == "/api/drive/input":
            drive_input(str(data.get("page", "")), int(data.get("seq", 0)), list(data.get("axes", [0, 0, 0, 0]))[:4],
                        int(data.get("buttons", 0)))
            return self.send(200, {"ok": True})
        if url.path == "/api/drive/reset":
            if data.get("field") in ("full", "empty"):
                with drive_cv:
                    drive["field"] = data["field"]
            drive_stop()
            drive_start()
            return self.send(202, {"ok": True})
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
    threading.Thread(target=drive_monitor, daemon=True).start()
    request_run([])
    server = http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler)
    url = f"http://localhost:{port}/"
    print(f"Live replay at {url}  (Ctrl-C to stop). Reruns when you save code or {SETTINGS}.", flush=True)
    print(f"Drive the robot at {url}drive", flush=True)
    if open_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        drive_stop()


if __name__ == "__main__":
    main()
