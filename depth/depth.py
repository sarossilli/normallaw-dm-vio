#!/usr/bin/env python3
"""Guess the depth of every pixel, next to DM-VIO, and mark obstacles in its map.

live/run.sh starts this in its own container. It never opens the camera: it gets
DM-VIO's pictures, poses and points from live/server.py over a socket in the
data folder, and sends back what the page shows. src/live/StreamWrapper.h has
the messages it gets. It sends:

  'D' depth picture   float32 metres to the nearest thing ahead, uint32 1 if it
                      is scaled to the map, then a JPEG
  'O' obstacles       uint32 which map this belongs to (the number of 'R's so
                      far), uint32 length of the JSON, JSON, then int16[3] cubes.
                      Replaces the last one.
  'S' status          JSON text
  'G' guess           uint32 which map, then what src/live/DepthFeed.h describes.
                      For DM-VIO itself, which may use it.

Nothing steers by the obstacles. They are only shown.
"""
import argparse
import json
import os
import socket
import struct
import threading
import time
from pathlib import Path

import cv2
import numpy as np

import obstacles


def message(kind, payload=b""):
    return kind + struct.pack("<I", len(payload)) + payload


class Model:
    """log depth in metres from a grey picture, on the Pi's NPU (.rknn) or, for
    testing, on any CPU (.onnx)."""

    def __init__(self, path):
        self.width, self.height = map(int, path.stem.split("-")[1].split("x"))
        if path.suffix == ".rknn":
            from rknnlite.api import RKNNLite
            self.npu = RKNNLite()
            if self.npu.load_rknn(str(path)) or self.npu.init_runtime():
                raise SystemExit("The NPU did not start. Is this an RK3588 with Rockchip's kernel?")
            self.run = lambda x: self.npu.inference(inputs=[x], data_format=["nhwc"])[0]
        else:
            import onnxruntime
            cpu = onnxruntime.InferenceSession(str(path), providers=["CPUExecutionProvider"])
            self.run = lambda x: cpu.run(None, {"image": x.transpose(0, 3, 1, 2).astype(np.float32) / 255})[0]

    def __call__(self, gray):
        small = cv2.resize(gray, (self.width, self.height), interpolation=cv2.INTER_AREA)
        out = self.run(np.repeat(small[None, :, :, None], 3, axis=3))
        return np.asarray(out, np.float32).reshape(self.height // 4, self.width // 4)


class Feed(threading.Thread):
    """What DM-VIO said last. Pictures that come while one is worked on are skipped."""

    def __init__(self, stream):
        super().__init__(daemon=True)
        self.stream, self.ready = stream, threading.Condition()
        self.maps, self.keyframes, self.frame, self.ended = 0, {}, None, False

    def run(self):
        try:
            while len(head := self.stream.read(5)) == 5:
                size = struct.unpack("<I", head[1:])[0]
                payload = self.stream.read(size)
                if len(payload) < size:
                    break
                with self.ready:
                    self.take(head[:1], payload)
        except OSError:
            pass
        with self.ready:
            self.ended = True
            self.ready.notify()

    def take(self, kind, payload):
        if kind == b"R":
            self.maps += 1
            self.keyframes, self.frame = {}, None
        elif kind == b"K":
            number, final = struct.unpack_from("<iI", payload)
            # Finished keyframes are behind the camera or out of date.
            if final:
                self.keyframes.pop(number, None)
            else:
                self.keyframes[number] = payload
        elif kind == b"F" and len(payload) > 72:
            self.frame = payload
            self.ready.notify()

    def next(self):
        with self.ready:
            self.ready.wait_for(lambda: self.frame or self.ended)
            if self.ended:
                return None
            frame, self.frame = self.frame, None
            return self.maps, frame, list(self.keyframes.values())


POINT = np.dtype([("u", "<u2"), ("v", "<u2"), ("inverse", "<f4"), ("rest", "<u4")])


def world_points(keyframes):
    out = [np.zeros((0, 3))]
    for payload in keyframes:
        rotation, position = obstacles.pose(struct.unpack_from("<12f", payload, 8))
        fx, fy, cx, cy = struct.unpack_from("<4f", payload, 56)
        p = np.frombuffer(payload, POINT, offset=72)
        p = p[p["inverse"] > 1e-6]
        z = 1 / p["inverse"].astype(np.float64)
        out.append(np.stack([(p["u"] / 64 - cx) / fx * z, (p["v"] / 64 - cy) / fy * z, z], 1) @ rotation.T + position)
    return np.concatenate(out)


COLORS = cv2.applyColorMap(np.arange(256, dtype=np.uint8), cv2.COLORMAP_TURBO)


def picture(depth, size):
    """Near is red, far is blue, from 0.5 to 20 metres."""
    t = 1 - np.log(np.clip(depth, 0.5, 20) / 0.5) / np.log(40)
    t = cv2.resize((t * 255).astype(np.uint8), size, interpolation=cv2.INTER_LINEAR)
    return cv2.imencode(".jpg", COLORS[:, 0][t], [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()


def work(model, connection, args):
    feed = Feed(connection.makefile("rb", buffering=1 << 20))
    feed.start()
    found = obstacles.Obstacles(args.reach, args.cube)
    which, sent, told, times = None, 0.0, 0.0, []
    while (item := feed.next()) is not None:
        maps, frame, keyframes = item
        if maps != which:
            found.reset()
            which = maps
        gray = cv2.imdecode(np.frombuffer(frame, np.uint8, offset=72), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        start = time.monotonic()
        log_depth = model(gray)
        times.append(time.monotonic() - start)
        # First, because DM-VIO may be waiting for it.
        rows, columns = log_depth.shape
        connection.sendall(message(b"G", struct.pack("<I", maps) + frame[:4] + struct.pack("<HH", columns, rows)
                                   + log_depth.astype("<f2").tobytes()))
        size = gray.shape[1], gray.shape[0]
        state, at = struct.unpack_from("<I", frame, 4)[0], struct.unpack_from("<12f", frame, 8)
        k = struct.unpack_from("<4f", frame, 56)
        placed = False
        if state == 1:
            depth, placed = found.add(log_depth, world_points(keyframes), at, k, size)
        else:
            depth = np.exp(log_depth)
        near = obstacles.ahead(depth)
        connection.sendall(message(b"D", struct.pack("<fI", near, placed) + picture(depth, (size[0] // 2, size[1] // 2))))
        now = time.monotonic()
        if placed and now - sent > 0.4:
            position = obstacles.pose(at)[1]
            about = {"cube": found.size, "metre": found.metre, "things": found.things(position)}
            text = json.dumps(about).encode()
            cubes = np.array(found.confirmed(), np.int64).reshape(-1, 3)
            cubes = cubes[(np.abs(cubes) < 32768).all(1)].astype("<i2")
            connection.sendall(message(b"O", struct.pack("<II", maps, len(text)) + text + cubes.tobytes()))
            sent = now
        if now - told > 2:
            status = {"fps": round(len(times) / (now - told), 1) if told else None,
                      "ms": round(1000 * float(np.median(times)), 1), "placed": placed}
            connection.sendall(message(b"S", json.dumps(status).encode()))
            told, times = now, []


def main():
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(description="Depth and obstacles from one camera, next to DM-VIO")
    ap.add_argument("--socket", default="/data/live/depth.sock")
    ap.add_argument("--model", type=Path, default=next(iter(sorted(here.glob("*.rknn"))), None))
    ap.add_argument("--reach", type=float, default=4, help="mark obstacles nearer than this, in metres")
    ap.add_argument("--cube", type=float, default=0.2, help="size of the marks, in metres")
    ap.add_argument("--cores", type=lambda s: [int(x) for x in s.split(",")], help="default: any")
    ap.add_argument("--wait", type=float, default=60, help="end after this many seconds without the live view")
    args = ap.parse_args()
    if args.cores:
        os.sched_setaffinity(0, args.cores)
    cv2.setNumThreads(1)
    model = Model(args.model)
    print(f"{args.model.name} is ready", flush=True)
    last = time.monotonic()
    while time.monotonic() - last < args.wait:
        try:
            with socket.socket(socket.AF_UNIX) as connection:
                connection.connect(args.socket)
                print("connected", flush=True)
                try:
                    work(model, connection, args)
                finally:
                    last = time.monotonic()
        except OSError:
            pass
        time.sleep(1)  # The live view is starting, or has stopped.


if __name__ == "__main__":
    main()
