"""Measure the lens from pictures of a checkerboard.

The board is shown on the laptop's screen, so there is nothing to print. Its
real size does not matter: it only affects distances, which are not used.
"""
import cv2
import numpy as np

# Inner corners of the board that index.html draws. Keep the two in step.
BOARD = (9, 6)
GRID = (6, 4)  # The picture is split into this many areas, and all should be visited.
ENOUGH_VIEWS = 25
ENOUGH_TILTED = 8
OBJECT = np.zeros((BOARD[0] * BOARD[1], 3), np.float32)
OBJECT[:, :2] = np.mgrid[0:BOARD[0], 0:BOARD[1]].T.reshape(-1, 2)


class Calibrator:
    def __init__(self):
        self.views, self.tilted = [], 0
        self.seen = np.zeros(GRID[::-1], int)
        self.size = self.previous = None

    def add(self, gray):
        """Look at one picture. Returns the corners if the board is in it."""
        self.size = gray.shape[::-1]
        # First on a small copy, because looking for a board that is not there
        # is the slowest case.
        small = cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        if not cv2.findChessboardCornersSB(small, BOARD, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)[0]:
            self.previous = None
            return None
        found, corners = cv2.findChessboardCornersSB(gray, BOARD, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            self.previous = None
            return None
        corners = corners.reshape(-1, 2)
        # The board looks the same upside down, so always count from the top.
        if corners[0, 1] > corners[-1, 1]:
            corners = corners[::-1].copy()
        # Only when held still, because a moving picture is blurred.
        still = self.previous is not None and np.abs(corners - self.previous).mean() < 0.006 * self.size[0]
        self.previous = corners
        if still and all(np.abs(corners - v).mean() > 0.03 * self.size[0] for v in self.views):
            self.views.append(corners)
            self.tilted += int(self.tilt(corners) > 0.12)
            cells = (corners / self.size * GRID).astype(int)
            for x, y in {tuple(c) for c in np.clip(cells, 0, np.array(GRID) - 1)}:
                self.seen[y, x] += 1
        return corners

    @staticmethod
    def tilt(corners):
        """How much longer one side of the board looks than the opposite one."""
        c = corners.reshape(BOARD[1], BOARD[0], 2)
        side = lambda a, b: np.linalg.norm(a - b)
        pairs = [(side(c[0, 0], c[-1, 0]), side(c[0, -1], c[-1, -1])),
                 (side(c[0, 0], c[0, -1]), side(c[-1, 0], c[-1, -1]))]
        return max(max(a, b) / min(a, b) - 1 for a, b in pairs)

    def ready(self):
        return (len(self.views) >= ENOUGH_VIEWS and self.tilted >= ENOUGH_TILTED
                and (self.seen > 0).mean() >= 0.95)

    def progress(self):
        return {"views": len(self.views), "viewsWanted": ENOUGH_VIEWS, "tilted": self.tilted,
                "tiltedWanted": ENOUGH_TILTED, "seen": (self.seen > 0).tolist()}

    def solve(self):
        """Returns the lens and how sure of it we are. Leaves out bad pictures."""
        views = list(self.views)
        while True:
            rms, k, d, _, _, spread, _, errors = cv2.calibrateCameraExtended(
                [OBJECT] * len(views), views, self.size, None, None, flags=cv2.CALIB_FIX_K3)
            errors = errors.ravel()
            worst = int(errors.argmax())
            if errors[worst] < max(0.5, 2.5 * np.median(errors)) or len(views) <= 0.7 * len(self.views):
                break
            del views[worst]
        focal_uncertainty = float(spread.ravel()[:2].max() / k[0, 0] * 100)
        return {"rms": float(rms), "used": len(views), "focalUncertaintyPct": focal_uncertainty,
                "good": bool(rms < 0.6 and focal_uncertainty < 0.5),
                "fov": float(np.degrees(2 * np.arctan(self.size[0] / 2 / k[0, 0]))),
                "k": [k[0, 0], k[1, 1], k[0, 2], k[1, 2]], "d": d.ravel()[:4].tolist(), "size": self.size}


def calibration_file(k, d, size, half):
    """DM-VIO's camera file, for the full picture or one decoded at half size."""
    (fx, fy, cx, cy), (w, h) = k, size
    if half:
        # Pixel centres are at whole numbers, so halving also shifts by a quarter.
        fx, fy, cx, cy, w, h = fx / 2, fy / 2, (cx + 0.5) / 2 - 0.5, (cy + 0.5) / 2 - 0.5, w // 2, h // 2
    if w % 16 or h % 16:
        raise ValueError(f"{w}x{h} does not divide by 16, which DM-VIO needs")
    numbers = " ".join(f"{x:.8g}" for x in (fx, fy, cx, cy, *d))
    return f"{numbers}\n{w} {h}\ncrop\n{w} {h}\n"


def rough_guess(size, fov=70.0):
    """Good enough for a first look: a perfect lens with the view Arducam states."""
    f = size[0] / 2 / np.tan(np.radians(fov / 2))
    return [f, f, (size[0] - 1) / 2, (size[1] - 1) / 2], [0.0, 0.0, 0.0, 0.0]
