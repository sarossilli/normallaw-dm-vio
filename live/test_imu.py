"""Tests for imu.py and calibrate_imu.py, without a flight controller or camera.

Run in this folder: python3 -m unittest test_imu
"""
import os
import pty
import struct
import threading
import time
import unittest

import cv2
import numpy as np

import calibrate_imu
import imu
from calibrate_imu import exp, log


class FakeFlightController(threading.Thread):
    """The other end of a serial line: answers like ArduPilot, with its own clock."""

    def __init__(self, ahead, fine=True, rate=200):
        super().__init__(daemon=True)
        self.ahead, self.fine, self.rate = ahead, fine, rate
        self.end, other = pty.openpty()
        self.path = os.ttyname(other)
        self.other, self.asked, self.kinds, self.stop = other, None, set(), False
        os.set_blocking(self.end, False)

    def clock(self):
        return time.monotonic() + self.ahead

    def send(self, kind, payload):
        os.write(self.end, imu.pack(0, 1, 1, kind, payload))

    def run(self):
        parser, beat, due = imu.Parser(), 0, 0
        while not self.stop:
            now = time.monotonic()
            if now > beat:
                beat = now + 0.3
                self.send(imu.HEARTBEAT, struct.pack("<IBBBBB", 0, 2, 3, 0, 3, 3))
            try:
                data = os.read(self.end, 4096)
            except BlockingIOError:
                data = b""
            for kind, _, _, payload in parser.feed(data):
                self.kinds.add(kind)
                if kind == imu.TIMESYNC:
                    self.send(kind, struct.pack("<qq", int(self.clock() * 1e9), imu.unpack("<qq", payload)[1]))
                elif kind == imu.COMMAND_LONG:
                    values = imu.unpack("<7fHBBB", payload)
                    known = values[0] == imu.RAW_IMU or self.fine
                    if known:
                        self.asked = (int(values[0]), values[1], values[7])
                    self.send(imu.COMMAND_ACK, struct.pack("<HB", values[7], 0 if known else 3))
            if self.asked and now >= due:
                due = max(due + 1 / self.rate, now - 0.05)
                stamp = int(self.clock() * 1e6)
                if self.asked[0] == imu.HIGHRES_IMU:
                    self.send(imu.HIGHRES_IMU, struct.pack("<Q13fH", stamp, 1, 2, -9.8, .1, .2, .3, *[0] * 7, 63))
                else:
                    self.send(imu.RAW_IMU, struct.pack("<Q9h", stamp, 102, 204, -999, 100, 200, 300, 0, 0, 0))
            time.sleep(0.0005)


def wait(condition, seconds=8):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not condition():
        time.sleep(0.02)
    return condition()


class Link(unittest.TestCase):
    def connect(self, **options):
        board = FakeFlightController(1234.5, **options)
        board.start()
        reader = imu.FlightController(board.path)
        reader.start()
        self.addCleanup(setattr, board, "stop", True)
        return board, reader

    def check(self, fine):
        board, reader = self.connect(fine=fine)
        self.assertTrue(wait(lambda: reader.ready), reader.state)
        self.assertEqual(board.asked[0], imu.HIGHRES_IMU if fine else imu.RAW_IMU)
        self.assertAlmostEqual(board.asked[1], 5000)
        ours, theirs = os.pipe()
        reader.feed(theirs)
        time.sleep(0.5)
        data = os.read(ours, 1 << 16)
        self.assertEqual(len(data) % imu.RECORD.size, 0)
        rows = np.array(list(imu.RECORD.iter_unpack(data)))
        self.assertTrue((np.diff(rows[:, 0]) > 0).all())
        self.assertLess(abs(rows[-1, 0] - time.monotonic()), 0.05)  # on our clock
        np.testing.assert_allclose(rows[-1, 1:], [1, 2, -9.8, .1, .2, .3], atol=0.01)
        os.close(ours)
        self.assertTrue(wait(lambda: not reader.sinks))
        # Nothing but these may ever go to the flight controller.
        self.assertEqual(board.kinds, {imu.HEARTBEAT, imu.TIMESYNC, imu.COMMAND_LONG})
        self.assertEqual(board.asked[2], imu.SET_MESSAGE_INTERVAL)

    def test_fine(self):
        self.check(True)

    def test_firmware_without_highres_imu(self):
        self.check(False)

    def test_slow(self):
        _, reader = self.connect(rate=50)
        self.assertTrue(wait(lambda: reader.state["state"] == "slow"))
        self.assertFalse(reader.ready)

    def test_known_bytes(self):
        # Made with pymavlink: a RAW_IMU in MAVLink 1, and a HIGHRES_IMU in MAVLink 2.
        one = bytes.fromhex(RAW_IMU_1)
        two = bytes.fromhex(HIGHRES_IMU_2)
        parser, found = imu.Parser(), []
        # Junk that looks like the start of a long message, and a damaged message. What follows must get through.
        for b in b"\xfd\xfe junk" + two[:-1] + b"\0" + one * 10 + two + one:
            found += parser.feed(bytes([b]))
        self.assertEqual([f[0] for f in found[-3:]], [imu.RAW_IMU, imu.HIGHRES_IMU, imu.RAW_IMU])
        self.assertEqual(imu.unpack("<Q6h", found[-1][3]), (123456789, 1, -2, 3, -4, 5, -6))
        self.assertEqual(imu.unpack("<Q6f", found[-2][3]), (123456789, 0.5, -1.5, 2.5, -3.5, 4.5, -5.5))


RAW_IMU_1 = "fe1a0001011b15cd5b07000000000100feff0300fcff0500faff0700080009009091"
HIGHRES_IMU_2 = ("fd3d000000010169000015cd5b07000000000000003f0000c0bf00002040000060c0000090400000"
                 "b0c0000000000000000000000000000000000000000000000000000000003f135a")


class Mounting(unittest.TestCase):
    K, D = [915.2, 915.4, 658.5, 400.4], [0.033, -0.0498, -0.0001, 0.0007]

    def record(self, wobble=0.0, seconds=45, axes=(1, 1, 1)):
        """A drone waved in front of the board, with corners and gyroscope as they would be measured."""
        random = np.random.default_rng(1)
        true = exp([0.2, 0, 0]) @ np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0.0]])  # looking ahead, tilted up
        shift, bias = -0.023, np.array([0.01, -0.02, 0.005])
        amount, speed = np.array([0.3, 0.35, 0.4]) * axes, np.array([2.1, 1.7, 2.6])
        turn = lambda t: exp(amount * np.sin(speed * np.asarray(t)[..., None] + [0, 1, 2]))  # camera to board
        t = np.arange(-1, seconds + 1, 1 / 200)
        h = 1e-4
        rate = log(np.swapaxes(turn(t - h), -1, -2) @ turn(t + h)) / (2 * h) @ true  # in the IMU's axes
        gyro = rate + bias + random.normal(0, 0.01, rate.shape)
        samples = np.column_stack([t + shift, np.zeros((len(t), 3)), gyro])

        solver = calibrate_imu.ImuCalibrator(self.K, self.D)
        middle = np.array([4, 2.5, 0])
        for at in np.arange(0, seconds, 0.05) + random.uniform(0, 0.01, int(seconds * 20)):
            r = turn(at).T @ exp(random.normal(0, wobble, 3))
            corners = cv2.projectPoints(calibrate_imu.OBJECT, cv2.Rodrigues(r)[0], np.array([0, 0, 13.0]) - r @ middle,
                                        solver.k, solver.d)[0].reshape(-1, 2) + random.normal(0, 0.15, (54, 2))
            solver.add(at, corners[::-1] if random.random() < 0.1 else corners)
        return solver, samples, true, shift, bias

    def test_finds_mounting_and_delay(self):
        solver, samples, true, shift, bias = self.record()
        self.assertTrue(solver.ready(), solver.progress())
        result = solver.solve(samples)
        self.assertTrue(result["good"], result)
        off = np.degrees(np.linalg.norm(log(np.array(result["rotation"]).T @ true)))
        self.assertLess(off, 0.2)
        self.assertLess(abs(result["timeShift"] - shift), 0.001)
        np.testing.assert_allclose(result["gyroBias"], bias, atol=0.003)

    def test_loose_camera_is_refused(self):
        solver, samples, *_ = self.record(wobble=0.03)
        self.assertFalse(solver.solve(samples)["good"])

    def test_wants_every_axis(self):
        solver, *_ = self.record(axes=(1, 1, 0))
        self.assertFalse(solver.ready())


if __name__ == "__main__":
    unittest.main()
