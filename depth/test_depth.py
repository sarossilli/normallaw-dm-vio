"""The whole program with the real model on the CPU, against a stand-in for
live/server.py: python3 -m unittest test_depth"""
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

import depth

HERE = Path(__file__).resolve().parent
MODEL = Path(os.environ.get("DEPTH_MODEL") or next(iter(HERE.glob("*.onnx")), "none"))


@unittest.skipUnless(MODEL.exists(), "needs an .onnx model")
class WholeProgram(unittest.TestCase):
    def test_answers_each_picture_and_never_mixes_maps(self):
        k, pose = (460.0, 460.0, 320.0, 200.0), np.eye(4, dtype=np.float32)[:3].ravel()
        shade = np.linspace(40, 220, 400, dtype=np.float32)[:, None].repeat(640, 1).astype(np.uint8)
        cv2.rectangle(shade, (220, 100), (420, 330), 250, -1)

        # Points that agree with the model, in a unit 3 times as long as its metre.
        guess = np.exp(depth.Model(MODEL)(shade)) / 3
        points = np.zeros(400, depth.POINT)
        at = np.random.default_rng(0).integers(0, guess.size, 400)
        v, u = np.unravel_index(at, guess.shape)
        points["u"], points["v"] = (u + 0.5) * 4 * 64, (v + 0.5) * 400 / guess.shape[0] * 64
        points["inverse"] = 1 / guess.ravel()[at]
        keyframe = struct.pack("<iI12f4f", 1, 0, *pose, *k) + points.tobytes()
        frame = struct.pack("<II12f4f", 1, 1, *pose, *k) + cv2.imencode(".jpg", shade)[1].tobytes()

        with tempfile.TemporaryDirectory() as folder, socket.socket(socket.AF_UNIX) as server:
            path = f"{folder}/depth.sock"
            server.bind(path)
            server.listen()
            server.settimeout(60)
            program = subprocess.Popen([sys.executable, HERE / "depth.py", "--socket", path,
                                        "--model", MODEL, "--reach", "20", "--wait", "1"])
            try:
                connection, _ = server.accept()
                connection.settimeout(60)
                stream = connection.makefile("rb")
                got = []

                def answer():
                    while True:
                        kind, size = struct.unpack("<cI", stream.read(5))
                        got.append((kind, stream.read(size)))
                        if kind == b"D":
                            return got[-1][1]

                for m in (b"R", b"K", b"F"):
                    connection.sendall(depth.message(m, {b"R": b"", b"K": keyframe, b"F": frame}[m]))
                self.assertEqual(struct.unpack_from("<fI", answer())[1], 0)  # not sure of the scale yet
                for _ in range(20):
                    connection.sendall(depth.message(b"F", frame))
                    last = answer()
                near, placed = struct.unpack_from("<fI", last)
                self.assertEqual(placed, 1)
                self.assertTrue(0 < near < 100)
                self.assertIsNotNone(cv2.imdecode(np.frombuffer(last, np.uint8, offset=8), 1))
                # What DM-VIO itself gets: which map, which frame, the size, then what the model said.
                raw = [p for kind, p in got if kind == b"G"][-1]
                self.assertEqual(struct.unpack_from("<IIHH", raw), (1, 1, guess.shape[1], guess.shape[0]))
                np.testing.assert_allclose(np.exp(np.frombuffer(raw, "<f2", offset=12)) / 3, guess.ravel(), rtol=0.1)
                marks = [p for kind, p in got if kind == b"O"]
                self.assertTrue(marks)
                which, length = struct.unpack_from("<II", marks[-1])
                self.assertEqual(which, 1)
                self.assertAlmostEqual(json.loads(marks[-1][8:8 + length])["metre"], 1 / 3, delta=0.03)

                # A new map: no points yet, so nothing may be marked in it.
                del got[:]
                connection.sendall(depth.message(b"R"))
                for _ in range(5):
                    connection.sendall(depth.message(b"F", frame))
                    self.assertEqual(struct.unpack_from("<fI", answer())[1], 0)
                self.assertFalse([p for kind, p in got if kind == b"O"])
                connection.shutdown(socket.SHUT_RDWR)
                self.assertEqual(program.wait(20), 0)
            finally:
                program.kill()


if __name__ == "__main__":
    unittest.main()
