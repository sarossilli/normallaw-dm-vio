#!/usr/bin/env python3
"""Run DM-VIO on the camera and show it in a browser. Use run.sh.

One thread runs DM-VIO (or the calibration) and reads its messages, which
StreamWrapper.h describes. Every open page gets them passed on over plain HTTP.
"""
import argparse
import json
import os
import queue
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

import calibrate
import calibrate_imu
import imu

HERE = Path(__file__).resolve().parent
KEEP_KEYFRAMES = 3000  # About 10 minutes of moving. Older parts of the map go.
KEEP_PATH = 36000  # 30 minutes at 20 fps

# DM-VIO's settings, as in bench/bench.py: "flight" is the light version meant
# for the drone, "full" is DM-VIO's own default.
LIGHT = ["setting_desiredImmatureDensity=600", "setting_desiredPointDensity=800",
         "setting_minFrames=4", "setting_maxFrames=6", "setting_maxOptIterations=4"]


# How far the IMU is trusted. These are DM-VIO's values for the EuRoC drone, which are far above the sensor's own noise
# on purpose, because vibration and small errors in time and mounting add to it. Not tuned for this drone yet.
IMU_NOISE = ["accelerometer_noise_density=0.2", "gyroscope_noise_density=0.016968",
             "accelerometer_random_walk=0.003", "gyroscope_random_walk=0.000019393", "integration_sigma=0.316227"]


def message(kind, payload=b""):
    return kind + struct.pack("<I", len(payload)) + payload


class Hub:
    """What the pages are sent, and what a page that opens later needs first."""

    def __init__(self):
        self.lock = threading.Lock()
        self.pages = set()
        self.state = {}
        self.clear()

    def clear(self):
        self.keyframes, self.path, self.obstacles = {}, [], None

    def open(self):
        page = Page()
        with self.lock:
            page.maps = 1
            page.put(message(b"R"))
            page.put(message(b"S", json.dumps(self.state).encode()))
            for m in self.keyframes.values():
                page.put(m)
            if self.path:
                page.put(message(b"T", b"".join(self.path)))
            if self.obstacles:
                page.put(self.obstacles)
            self.pages.add(page)
        return page

    def close(self, page):
        with self.lock:
            self.pages.discard(page)

    def send(self, kind, payload=b"", picture=False):
        with self.lock:
            if kind == b"R":
                self.clear()
            elif kind == b"K":
                self.keyframes[payload[:4]] = message(kind, payload)
                if len(self.keyframes) > KEEP_KEYFRAMES:
                    self.keyframes.pop(next(iter(self.keyframes)))
            elif kind == b"F":
                if struct.unpack_from("<I", payload, 4)[0]:
                    pose = struct.unpack_from("<12f", payload, 8)
                    self.path.append(struct.pack("<3f", pose[3], pose[7], pose[11]))
                    del self.path[:-KEEP_PATH]
            m = message(kind, payload)
            for page in list(self.pages):
                page.maps += kind == b"R"
                page.put(m, picture)

    def from_depth(self, page, kind, payload):
        """What depth/depth.py found, for the open pages."""
        if kind == b"S":
            return self.update(depth=json.loads(payload))
        with self.lock:
            m = message(kind, payload)
            if kind == b"O":
                # DM-VIO may have started a new map while this was worked out.
                if struct.unpack_from("<I", payload)[0] != page.maps:
                    return
                self.obstacles = m
            for other in self.pages:
                if other is not page and (kind == b"O" or other.waiting < 200_000):
                    other.put(m)

    def update(self, **values):
        with self.lock:
            self.state.update(values)
            m = message(b"S", json.dumps(self.state).encode())
            for page in self.pages:
                page.put(m)


class Page:
    """One open page. On a slow link it loses pictures first, never the map."""

    def __init__(self):
        self.queue, self.waiting, self.dead = queue.SimpleQueue(), 0, False
        self.maps = 0  # how often it was told to start a new one
        self.lock = threading.Lock()

    def put(self, m, picture=False):
        with self.lock:
            if self.waiting > 32 << 20:
                self.dead = True  # Hopelessly behind. It reconnects and starts fresh.
            if self.dead:
                return
            if picture and self.waiting > 200_000:
                m = message(m[:1], m[5:5 + 72])  # the pose without the picture
            self.waiting += len(m)
        self.queue.put(m)

    def get(self):
        m = self.queue.get(timeout=10)
        with self.lock:
            self.waiting -= len(m)
        return m


class Runner(threading.Thread):
    """Keeps DM-VIO running, and switches between it and calibrating.

    It uses the flight controller's IMU when there is one that has been
    calibrated, and only the camera when not."""

    def __init__(self, args, hub):
        super().__init__(daemon=True)
        self.args, self.hub = args, hub
        self.folder = args.data / "camera"
        self.lens, self.mount = self.folder / "lens.json", self.folder / "imu.json"
        self.results = args.data / "live"
        for d in (self.folder, self.results):
            d.mkdir(parents=True, exist_ok=True)
        self.mode, self.child, self.finish = args.mode, None, False
        self.switched = threading.Event()
        self.inertial = False
        self.imu = (imu.Recording(args.replay_imu) if args.replay_imu else
                    imu.FlightController(args.imu, self.imu_changed) if args.imu else None)

    def imu_changed(self):
        self.hub.update(imu=self.imu.state)
        if self.imu.ready and self.mode == "track" and not self.inertial and self.mount.exists() and self.child:
            self.child.terminate()  # It starts again, with the IMU.

    def request(self, action):
        """Called from the pages."""
        if action == "restart" and self.mode == "track" and self.child:
            self.child.send_signal(signal.SIGUSR1)
        elif action == "finish" and self.mode == "calibrate":
            self.finish = True
        elif action in ("track", "calibrate", "calibrate-imu"):
            self.mode = action
            self.switched.set()
            if self.child:
                self.child.terminate()

    def run(self):
        if self.imu:
            self.hub.update(imu=self.imu.state)
            self.imu.start()
        while True:
            self.switched.clear()
            mode = self.mode
            self.hub.send(b"R")
            self.hub.update(mode=mode, error=None, calibration=None, fps=None)
            try:
                error = {"track": self.track, "calibrate": self.calibrate, "calibrate-imu": self.calibrate_imu}[mode]()
            except Exception as e:
                error = f"{type(e).__name__}: {e}"
            if self.switched.is_set() or self.mode != mode:
                continue
            if error:
                print(error, flush=True)
                self.hub.update(error=error)
            self.switched.wait(2)  # The camera may come back.

    def start_child(self, extra, inertial=False):
        read, write = os.pipe()
        passed = [write]
        if inertial:
            motion, feed = os.pipe()
            passed.append(motion)
            extra = [*extra, f"imuFd={motion}"]
        a = self.args
        cmd = ["dmvio_live", "quiet=1", f"outFd={write}", f"cameraWidth={a.width}",
               f"cameraHeight={a.height}", f"cameraFps={a.camera_fps}", f"exposureMs={a.exposure_ms}",
               f"resultsPrefix={self.results}/"]
        cmd += ([f"files={a.replay}", f"start={a.replay_start}"] if a.replay else [f"camera={a.camera}"])
        if a.replay_times:
            cmd.append(f"tsFile={a.replay_times}")
        cores = a.cores or fast_cores()
        with open(self.results / "log.txt", "w") as log:
            self.child = subprocess.Popen(
                ["taskset", "-c", ",".join(map(str, cores)), *cmd, *extra],
                stdout=log, stderr=subprocess.STDOUT, pass_fds=passed, cwd=self.results)
        for fd in passed:
            os.close(fd)
        if inertial:
            self.imu.feed(feed)
        return os.fdopen(read, "rb", buffering=1 << 20)

    def messages(self, extra, inertial=False):
        with self.start_child(extra, inertial) as stream:
            try:
                while not self.switched.is_set():
                    head = stream.read(5)
                    if len(head) < 5:
                        break
                    size = struct.unpack("<I", head[1:])[0]
                    payload = stream.read(size)
                    if len(payload) < size:
                        break
                    yield head[:1], payload
            finally:
                self.child.terminate()
                try:
                    self.child.wait(5)
                except subprocess.TimeoutExpired:
                    self.child.kill()
                    self.child.wait()

    def why(self):
        """What to tell the page once DM-VIO has ended by itself."""
        code = self.child.returncode
        if code in (0, -signal.SIGTERM):  # SIGTERM is this program stopping it.
            return None
        lines = (self.results / "log.txt").read_text(errors="replace").splitlines()
        errors = [x[7:] for x in lines if x.startswith("ERROR: ")]
        if errors:
            return errors[-1].capitalize()
        # The next start overwrites log.txt, so keep the end of this one.
        with open(self.results / "crashes.txt", "a") as crashes:
            print(time.strftime("== %Y-%m-%d %H:%M:%S"), f"code {code}", *lines[-40:], sep="\n", file=crashes)
        return f"DM-VIO stopped (code {code}). See live/crashes.txt"

    def track(self):
        a = self.args
        if a.calib:
            calib, known = a.calib, True
        else:
            size, half = (a.width, a.height), a.width >= 1000
            known = self.lens.exists()
            if known:
                lens = json.loads(self.lens.read_text())
                known = tuple(lens["size"]) == size
            k, d = (lens["k"], lens["d"]) if known else calibrate.rough_guess(size)
            calib = self.folder / "camera.txt"
            calib.write_text(calibrate.calibration_file(k, d, size, half))
        extra = ["preset=1", *([] if a.full else LIGHT), "mode=1", f"fps={a.fps}", f"calib={calib}"]
        # A replay is of the EuRoC drone, whose mounting DM-VIO knows by itself.
        mounted = bool(a.replay_imu) or self.mount.exists()
        self.inertial = bool(self.imu and self.imu.ready and mounted and known)
        if self.inertial:
            extra += ["useimu=1", *IMU_NOISE]
            if not a.replay_imu:
                mount = json.loads(self.mount.read_text())
                chain = self.folder / "imu.yaml"
                chain.write_text(calibrate_imu.camchain(mount["rotation"], a.imu_at))
                extra += [f"imuCalib={chain}", f"imuTimeShift={mount['timeShift']:.6f}"]
        else:
            extra.append("useimu=0")
        self.hub.update(calibrated=known, imuCalibrated=mounted, inertial=self.inertial, metresPerUnit=None)
        for kind, payload in self.messages(extra, self.inertial):
            if kind == b"S":
                self.hub.update(error=None, **json.loads(payload))
            else:
                self.hub.send(kind, payload, picture=kind == b"F")
        return self.why()

    def calibrate(self):
        self.finish = False
        work, done = Newest(), False
        solver = calibrate.Calibrator()

        def read():
            for kind, payload in self.messages(["rawOnly=1", "fps=10"]):
                if kind == b"J":
                    work.put(payload[8:])
            work.put(None)

        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        while (jpeg := work.get()) is not None:
            gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                continue
            corners = solver.add(gray)
            view = cv2.cvtColor(cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA),
                                cv2.COLOR_GRAY2BGR)
            if corners is not None:
                for x, y in corners / 2:
                    cv2.circle(view, (int(x), int(y)), 3, (80, 220, 80), -1)
            self.hub.update(error=None, calibration=dict(solver.progress(), found=corners is not None))
            self.hub.send(b"J", cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes(), picture=True)
            if solver.ready() or (self.finish and len(solver.views) >= 10):
                done = True
                break
            self.finish = False
        if not done:
            reader.join()
            return self.why()
        self.hub.update(calibration=dict(solver.progress(), solving=True))
        result = solver.solve()
        # Keep a poor result out of the way of a good one.
        name = self.lens if result["good"] else self.folder / "lens-rejected.json"
        if self.lens.exists() and result["good"]:
            self.lens.replace(self.folder / "lens-previous.json")
        name.write_text(json.dumps(result, indent=1))
        print(f"lens: {result}", flush=True)
        self.hub.update(calibration=dict(solver.progress(), result=result))
        self.child.terminate()
        reader.join()
        self.switched.wait()  # The page has the button that goes on from here.
        return None

    def calibrate_imu(self):
        if not self.lens.exists():
            return "Calibrate the lens first"
        lens = json.loads(self.lens.read_text())
        if tuple(lens["size"]) != (self.args.width, self.args.height):
            return "Calibrate the lens again first: it was for another picture size"
        if not (self.imu and self.imu.ready):
            return "No motion data from the flight controller"
        work, began, done = Newest(), time.monotonic(), False
        solver = calibrate_imu.ImuCalibrator(lens["k"], lens["d"])

        def read():
            for kind, payload in self.messages(["rawOnly=1", "fps=20"]):
                if kind == b"J":
                    work.put(payload)
            work.put(None)

        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        while (payload := work.get()) is not None:
            taken, = struct.unpack_from("<d", payload)
            gray = cv2.imdecode(np.frombuffer(payload, np.uint8, offset=8), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                continue
            corners = solver.find(gray)
            used = solver.add(taken, corners)
            view = cv2.cvtColor(cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA),
                                cv2.COLOR_GRAY2BGR)
            if used:
                for x, y in corners / 2:
                    cv2.circle(view, (int(x), int(y)), 3, (80, 220, 80), -1)
            self.hub.update(error=None, calibration=dict(solver.progress(), found=used))
            self.hub.send(b"J", cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes(), picture=True)
            if not self.imu.ready:
                self.child.terminate()
                reader.join()
                return "The flight controller stopped sending motion data"
            if solver.ready():
                done = True
                break
            if time.monotonic() - began > imu.KEEP_SECONDS - 5:
                # Motion data is only kept this long. Start again rather than solve with too little movement.
                began, solver = time.monotonic(), calibrate_imu.ImuCalibrator(lens["k"], lens["d"])
        if not done:
            reader.join()
            return self.why()
        self.hub.update(calibration=dict(solver.progress(), solving=True))
        time.sleep(0.5)  # for the samples just after the last picture
        result = solver.solve(self.imu.between(began - 1, time.monotonic()))
        name = self.mount if result["good"] else self.folder / "imu-rejected.json"
        if self.mount.exists() and result["good"]:
            self.mount.replace(self.folder / "imu-previous.json")
        name.write_text(json.dumps(result, indent=1))
        print(f"imu mounting: {result}", flush=True)
        self.hub.update(calibration=dict(solver.progress(), result=result))
        self.child.terminate()
        reader.join()
        self.switched.wait()
        return None


class Newest:
    """Holds one picture. Looking for the board is slower than the camera."""

    def __init__(self):
        self.ready, self.item = threading.Condition(), ()

    def put(self, item):
        with self.ready:
            self.item = (item,)
            self.ready.notify()

    def get(self):
        with self.ready:
            self.ready.wait_for(lambda: self.item)
            item, self.item = self.item[0], ()
            return item


def fast_cores():
    """The fast cores: the four A76 on an RK3588. Two of them can rate slightly below the others."""
    caps = {}
    for cpu in sorted(os.sched_getaffinity(0)):
        try:
            caps[cpu] = int(Path(f"/sys/devices/system/cpu/cpu{cpu}/cpu_capacity").read_text())
        except OSError:
            return sorted(os.sched_getaffinity(0))
    return [c for c, v in caps.items() if v >= 0.8 * max(caps.values())]


class DepthSocket(threading.Thread):
    """Where depth/depth.py connects, if it runs. It is sent what a page is sent.
    A file in the data folder, so that nothing on the network can reach it."""

    def __init__(self, hub, path):
        super().__init__(daemon=True)
        self.hub = hub
        path.unlink(missing_ok=True)
        self.server = socket.socket(socket.AF_UNIX)
        self.server.bind(str(path))
        self.server.listen(1)

    def run(self):
        while True:
            connection, _ = self.server.accept()
            page = self.hub.open()
            threading.Thread(target=self.write, args=(connection, page), daemon=True).start()
            try:
                with connection, connection.makefile("rb") as stream:
                    while len(head := stream.read(5)) == 5:
                        self.hub.from_depth(page, head[:1], stream.read(struct.unpack("<I", head[1:])[0]))
            except (OSError, ValueError, struct.error) as e:
                print(f"depth: {e}", flush=True)
            page.dead = True
            self.hub.close(page)
            self.hub.update(depth=None)

    @staticmethod
    def write(connection, page):
        try:
            while not page.dead:
                try:
                    connection.sendall(page.get())
                except queue.Empty:
                    pass
        except OSError:
            pass
        try:
            connection.shutdown(socket.SHUT_RDWR)  # Ends the reading side too.
        except OSError:
            pass


ACTIONS = ("restart", "track", "calibrate", "calibrate-imu", "finish")


def handler(hub, runner):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                body = (HERE / "index.html").read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/stream":
                self.stream()
            else:
                self.send_error(404)

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.connection.settimeout(15)
            page = hub.open()
            try:
                while not page.dead:
                    try:
                        self.wfile.write(page.get())
                    except queue.Empty:
                        self.wfile.write(message(b"N"))  # Finds out if the page has gone.
            except OSError:
                pass
            finally:
                hub.close(page)

        def do_POST(self):
            # Another web site cannot send this header, so it cannot press the buttons.
            if self.headers.get("X-Live") != "1" or self.path[1:] not in ACTIONS:
                return self.send_error(403)
            runner.request(self.path[1:])
            self.send_response(204)
            self.end_headers()

        def log_message(self, *args):
            pass

    return Handler


def main():
    ap = argparse.ArgumentParser(description="Live DM-VIO, shown in a browser", prog="live/run.sh")
    ap.add_argument("--camera", default="/dev/video0")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=800)
    ap.add_argument("--camera-fps", type=float, default=100, help="the camera's own rate")
    ap.add_argument("--fps", type=float, default=20, help="how many of those DM-VIO gets")
    ap.add_argument("--exposure-ms", type=float, default=0, help="0 chooses it from the picture")
    ap.add_argument("--full", action="store_true", help="2000 points instead of 800")
    ap.add_argument("--calibrate", dest="mode", action="store_const", const="calibrate", default="track",
                    help="start with measuring the lens (also a button on the page)")
    ap.add_argument("--imu", default="", help="the flight controller's USB serial device")
    ap.add_argument("--imu-at", type=lambda s: [float(x) for x in s.split(",")], default=[0, 0, 0],
                    help="where the flight controller is, seen from the lens, in metres: right,down,ahead")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--data", type=Path, default=Path("/data"))
    ap.add_argument("--calib", type=Path, help="use this DM-VIO camera file")
    ap.add_argument("--cores", type=lambda s: [int(x) for x in s.split(",")], help="default: the fastest ones")
    ap.add_argument("--replay", type=Path, help="play a folder of images instead of the camera")
    ap.add_argument("--replay-times", type=Path)
    ap.add_argument("--replay-imu", type=Path, help="and its motion data, in the EuRoC layout")
    ap.add_argument("--replay-start", type=int, default=0)
    args = ap.parse_args()
    if len(args.imu_at) != 3:
        ap.error("--imu-at needs three numbers")

    hub = Hub()
    runner = Runner(args, hub)
    server = ThreadingHTTPServer(("0.0.0.0", args.port), handler(hub, runner))
    server.daemon_threads = True
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    runner.start()
    DepthSocket(hub, runner.results / "depth.sock").start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if runner.child:
            runner.child.terminate()


if __name__ == "__main__":
    main()
