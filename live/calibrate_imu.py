"""Measure how the camera is turned relative to the flight controller, and how
far apart their clocks are, from pictures of the checkerboard and the gyroscope.

Between two pictures the board tells how far the camera turned, and the
gyroscope tells how far the flight controller turned. For a camera that is fixed
to the airframe those are the same turn, seen from two sides.

Where the IMU sits relative to the camera (a few centimetres) is not measured.
"""
import cv2
import numpy as np

from calibrate import BOARD, OBJECT

WANTED_TURN = 250.0  # degrees about each of the camera's axes, back and forth added up
WANTED_PAIRS = 150
LONGEST_PAIR = 0.4  # seconds between two pictures
STEPS = 40  # pieces that the gyroscope is added up in, for one pair


def skew(v):
    x, y, z = np.moveaxis(np.asarray(v), -1, 0)
    o = np.zeros_like(x)
    return np.stack([np.stack([o, -z, y], -1), np.stack([z, o, -x], -1), np.stack([-y, x, o], -1)], -2)


def exp(v):
    """Rotation matrices from rotation vectors."""
    v = np.asarray(v, float)
    angle = np.linalg.norm(v, axis=-1)[..., None, None]
    k = skew(v)
    safe = np.where(angle < 1e-8, 1, angle)
    a = np.where(angle < 1e-8, 1 - angle**2 / 6, np.sin(safe) / safe)
    b = np.where(angle < 1e-8, 0.5, (1 - np.cos(safe)) / safe**2)
    return np.eye(3) + a * k + b * (k @ k)


def log(m):
    """Rotation vectors from rotation matrices, for turns well under 180 degrees."""
    v = np.stack([m[..., 2, 1] - m[..., 1, 2], m[..., 0, 2] - m[..., 2, 0], m[..., 1, 0] - m[..., 0, 1]], -1) / 2
    sine = np.linalg.norm(v, axis=-1, keepdims=True)
    angle = np.arctan2(sine, (np.trace(m, axis1=-2, axis2=-1)[..., None] - 1) / 2)
    return v * np.where(sine < 1e-8, 1, angle / np.where(sine < 1e-8, 1, sine))


class ImuCalibrator:
    def __init__(self, k, d):
        self.k = np.array([[k[0], 0, k[2]], [0, k[1], k[3]], [0, 0, 1.0]])
        self.d = np.array(d, float)
        self.times, self.turns = [], []  # when, and board to camera
        self.last = None  # corners
        self.turned = np.zeros(3)
        self.pairs = 0

    def find(self, gray):
        small = cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        found, corners = cv2.findChessboardCornersSB(small, BOARD, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        # Halving also shifts by a quarter, see calibrate.calibration_file.
        return (corners.reshape(-1, 2) + 0.5) * 2 - 0.5 if found else None

    def add(self, time, corners):
        """Corners of the board in the full-size picture, or None. Returns whether they were used."""
        if corners is None:
            return False
        near = self.times and time - self.times[-1] < LONGEST_PAIR
        # The board looks the same upside down, so keep to the way it was a moment ago. Which way that is does not
        # matter, because only the turn from picture to picture is used.
        if near and self.last is not None:
            if np.abs(corners[::-1] - self.last).mean() < np.abs(corners - self.last).mean():
                corners = corners[::-1].copy()
        ok, r, t = cv2.solvePnP(OBJECT, corners, self.k, self.d, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return False
        r, t = cv2.solvePnPRefineLM(OBJECT, corners, self.k, self.d, r, t)
        away = cv2.projectPoints(OBJECT, r, t, self.k, self.d)[0].reshape(-1, 2) - corners
        if np.sqrt((away**2).sum(1).mean()) > 1.5:
            return False
        turn = cv2.Rodrigues(r)[0]
        if near:
            self.turned += np.degrees(np.abs(log(turn @ self.turns[-1].T)))
            self.pairs += 1
        self.times.append(time)
        self.turns.append(turn)
        self.last = corners
        return True

    def ready(self):
        return self.pairs >= WANTED_PAIRS and (self.turned >= WANTED_TURN).all()

    def progress(self):
        return {"turned": [round(float(x)) for x in self.turned], "turnedWanted": WANTED_TURN}

    def solve(self, imu):
        """imu: rows of time, accelerometer, gyroscope. Returns the result and how sure of it we are."""
        t, turns = np.array(self.times), np.array(self.turns)
        first = np.flatnonzero(np.diff(t) < LONGEST_PAIR)
        start, end = t[first], t[first + 1]
        inside = (start > imu[0, 0] + 0.3) & (end < imu[-1, 0] - 0.3)
        first, start, end = first[inside], start[inside], end[inside]
        if len(first) < 50:
            return {"good": False, "why": "too few pictures with motion data"}
        camera = turns[first + 1] @ np.swapaxes(turns[first], -1, -2)
        gyro_time, gyro = imu[:, 0], imu[:, 4:7]

        def body(shift, bias):
            """The flight controller's turns between the pictures."""
            length = (end - start) / STEPS
            at = start[:, None] + shift + (np.arange(STEPS) + 0.5) * length[:, None]
            rate = np.stack([np.interp(at, gyro_time, gyro[:, i]) for i in range(3)], -1) - bias
            steps = exp(-rate * length[:, None, None])
            total = steps[:, 0]
            for i in range(1, STEPS):
                total = steps[:, i] @ total
            return total

        def fit(shift):
            """The rotation that matches best for one time shift, and how badly it does."""
            a, b = log(camera), log(body(shift, np.zeros(3)))
            keep = np.ones(len(a), bool)
            for _ in range(4):
                u, _, vt = np.linalg.svd(a[keep].T @ b[keep])
                r = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
                miss = np.linalg.norm(a - b @ r.T, axis=1)
                keep = miss <= max(3 * np.median(miss), 1e-6)
            return np.median(miss), r

        shifts = np.arange(-0.1, 0.1001, 0.004)
        misses = [fit(s)[0] for s in shifts]
        best = int(np.argmin(misses))
        shift, bias = shifts[best], np.zeros(3)
        rotation = fit(shift)[1]

        def residual(x):
            r = rotation @ exp(x[:3])
            return log(np.swapaxes(camera, -1, -2) @ r @ body(shift + x[3], bias + x[4:]) @ r.T)

        for _ in range(12):
            now = residual(np.zeros(7))
            step = np.array([1e-4, 1e-4, 1e-4, 5e-4, 1e-4, 1e-4, 1e-4])
            jacobian = np.stack([(residual(e) - residual(-e)) / (2 * e.sum()) for e in np.diag(step)], -1)
            size = np.linalg.norm(now, axis=1)
            limit = max(1.5 * np.median(size), 1e-6)
            weight = np.where(size > 4 * limit, 0, np.minimum(1, limit / np.maximum(size, 1e-12)))
            j, w = jacobian.reshape(-1, 7), np.repeat(weight, 3)
            hessian = j.T @ (j * w[:, None])
            x = -np.linalg.solve(hessian, j.T @ (now.ravel() * w))
            rotation = rotation @ exp(x[:3])
            shift += x[3]
            bias = bias + x[4:]
            if np.abs(x).max() < 1e-7:
                break
        left = residual(np.zeros(7))[weight > 0]
        spread = np.sqrt(np.diag(np.linalg.inv(hessian)) * (left**2).mean())
        turn_error = float(np.degrees(spread[:3].max()))
        result = {"rotation": rotation.tolist(), "timeShift": float(shift),
                  "gyroBias": bias.tolist(), "typicalErrorDeg": float(np.degrees(np.sqrt((left**2).sum(1).mean()))),
                  "rotationErrorDeg": turn_error, "timeErrorMs": float(spread[3] * 1000),
                  "pairs": int(len(first)), "used": float((weight > 0).mean())}
        edge = best in (0, len(shifts) - 1)
        result["good"] = bool(result["typicalErrorDeg"] < 1.0 and turn_error < 0.3 and spread[3] < 0.002
                              and result["used"] > 0.7 and not edge)
        return result


def camchain(rotation, position):
    """DM-VIO's file. rotation takes the IMU's axes to the camera's, position is where the IMU is seen from the
    camera, in metres: right, down, ahead."""
    rows = [f"  - [{', '.join(f'{x:.9g}' for x in (*r, p))}]" for r, p in zip(rotation, position)]
    return "\n".join(["cam0:", "  T_cam_imu:", *rows, "  - [0, 0, 0, 1]"]) + "\n"
