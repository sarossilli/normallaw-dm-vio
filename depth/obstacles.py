"""Turns depth pictures into obstacles in DM-VIO's map. No model and no camera
here, so all of it can be tested anywhere.

Two sources of distance are combined. The model guesses a depth for every pixel,
in metres, but its guess grows and shrinks from one picture to the next. DM-VIO
knows the depth of a few hundred points well, but without an IMU its unit is
arbitrary. So each depth picture is scaled to fit DM-VIO's points, which puts it
in the map, and the average of those scales over many pictures says how long a
metre is there. That length is an estimate, so every distance is "about".
"""
import collections

import numpy as np

MIN_POINTS = 40  # DM-VIO points needed in the picture to trust a fit
NEARBY = 8  # of the depth picture's pixels, which are 4 of the model's
MAX_SPREAD = 0.35  # and how well they must agree, in log depth (0.35 is about 40%)
CONFIRM = 3  # pictures that must show an obstacle before it counts


def pose(values):
    """float[12] camToWorld as a rotation and a position."""
    m = np.asarray(values, np.float64).reshape(3, 4)
    return m[:, :3], m[:, 3]


def fit(log_depth, points, rotation, position, k, size):
    """How much to add to log_depth so that it matches DM-VIO's points: one number
    for the scale, how well the points agree with it, and what is left to add in
    each part of the picture. None if too few points are in view."""
    seen = (points - position) @ rotation
    seen = seen[seen[:, 2] > 1e-3]
    u = (seen[:, 0] / seen[:, 2] * k[0] + k[2]) / size[0] * log_depth.shape[1]
    v = (seen[:, 1] / seen[:, 2] * k[1] + k[3]) / size[1] * log_depth.shape[0]
    inside = (u >= 0) & (v >= 0) & (u < log_depth.shape[1]) & (v < log_depth.shape[0])
    if inside.sum() < MIN_POINTS:
        return None
    u, v = u[inside], v[inside]
    off = np.log(seen[inside, 2]) - log_depth[v.astype(int), u.astype(int)]
    middle = np.median(off)
    # Each part of the picture follows the points around it, within NEARBY pixels,
    # and less so where there are few. Points far off the rest pull only a little.
    left = np.clip(off - middle, -0.7, 0.7)
    rows, columns = (np.arange(0, n + 7, 8) for n in log_depth.shape)
    weight = np.exp(-((rows[:, None, None] - v) ** 2 + (columns[None, :, None] - u) ** 2) / (2 * NEARBY ** 2))
    coarse = weight @ left / (weight.sum(-1) + 2)
    return middle, 1.48 * np.median(np.abs(off - middle)), spread_out(coarse, log_depth.shape)


def spread_out(coarse, shape, step=8):
    """Every pixel of a grid that has one value for each 8 pixels."""
    for axis in (0, 1):
        at = np.arange(shape[axis]) / step
        low = at.astype(int)
        part = (at - low).reshape((-1, 1) if axis == 0 else (1, -1))
        coarse = np.take(coarse, low, axis) * (1 - part) + np.take(coarse, low + 1, axis) * part
    return coarse


def rays(shape, k, size):
    """For each depth pixel, the direction with a depth of 1."""
    v, u = np.mgrid[:shape[0], :shape[1]] + 0.5
    x = (u / shape[1] * size[0] - k[2]) / k[0]
    y = (v / shape[0] * size[1] - k[3]) / k[1]
    return np.stack([x, y, np.ones_like(x)], -1)


def edges(log_depth, step=0.12):
    """Pixels between a near and a far thing. Their depth is neither's."""
    out = np.zeros(log_depth.shape, bool)
    for axis in (0, 1):
        jump = np.abs(np.diff(log_depth, axis=axis)) > step
        out |= np.pad(jump, [(0, 1) if a == axis else (0, 0) for a in (0, 1)])
        out |= np.pad(jump, [(1, 0) if a == axis else (0, 0) for a in (0, 1)])
    return out


def surface(points, up, random, tries=60):
    """The floor (up=-1, because y points down) or the ceiling (up=1): a big flat
    surface, about level if the camera is, with almost nothing behind it. Returns
    which points belong to it. A table is not one, as the floor shows below it."""
    none = np.zeros(len(points), bool)
    some = np.flatnonzero(points[:, 1] * -up > 0.15)
    if len(some) < 50:
        return none
    sample = points[random.choice(some, min(len(some), 600), replace=False)]
    three = sample[random.integers(len(sample), size=(tries, 3))]
    normal = np.cross(three[:, 1] - three[:, 0], three[:, 2] - three[:, 0])
    length = np.linalg.norm(normal, axis=1)
    normal, three = normal[length > 1e-6] / length[length > 1e-6, None], three[length > 1e-6]
    normal *= np.sign(normal[:, 1:2]) * up  # towards the camera's side
    level = np.abs(normal[:, 1]) > np.cos(np.radians(35))
    normal, three = normal[level], three[level]
    if not len(normal):
        return none
    offset = np.einsum("ij,ij->i", normal, three[:, 0])
    slack = 0.06 + 0.04 * sample[:, 2]
    height = sample @ normal.T - offset
    good = (np.abs(height) < slack[:, None]).sum(0)
    good[(height < -2 * slack[:, None]).mean(0) > 0.05] = 0
    best = good.argmax()
    if good[best] < 0.35 * len(sample):
        return none
    return points @ normal[best] - offset[best] < 0.1 + 0.05 * points[:, 2]


class Obstacles:
    """The part of the map that is in the way, as cubes that keep their place."""

    def __init__(self, reach=4.0, cube=0.2, most=4000):
        self.reach, self.cube, self.most = reach, cube, most  # metres, metres, cubes
        self.reset()

    def reset(self):
        """DM-VIO started again, so its unit and its map are new."""
        self.scales = collections.deque(maxlen=1000)  # Long, because single guesses are off by up to 2 times.
        self.size = None  # of a cube, in DM-VIO's unit
        self.hits = {}
        self.random = np.random.default_rng(0)

    @property
    def metre(self):
        """How long a metre is in the map, once enough pictures agree."""
        return float(np.exp(np.median(self.scales))) if len(self.scales) >= 10 else None

    def add(self, log_depth, points, at, k, size):
        """One depth picture, taken at a pose. Returns its depth in metres, and
        whether it could be put in the map."""
        rotation, position = pose(at)
        match = fit(log_depth, points, rotation, position, k, size)
        if match is None or match[1] > MAX_SPREAD:
            return np.exp(log_depth), False
        self.scales.append(match[0])
        metre = self.metre
        if metre is None:
            return np.exp(log_depth), False
        if self.size is None:
            self.size = self.cube * metre
        depth = np.exp(log_depth + match[0] + match[2]) / metre

        seen = rays(depth.shape, k, size) * depth[..., None]
        flat = seen[::2, ::2].reshape(-1, 3)
        near = (depth < self.reach) & ~edges(log_depth)
        here = seen[near]
        for up in (-1, 1):
            both = np.concatenate([flat, here])
            here = here[~surface(both, up, self.random)[len(flat):]]
        self.clear(depth, rotation, position, k, size, metre)
        cubes, count = np.unique(np.floor((here * metre @ rotation.T + position) / self.size).astype(int),
                                 axis=0, return_counts=True)
        for cube in map(tuple, cubes[count >= 2].tolist()):
            self.hits[cube] = min(self.hits.get(cube, 0) + 1, 10)
        if len(self.hits) > self.most:  # The oldest go first.
            for cube in list(self.hits)[:len(self.hits) - self.most]:
                del self.hits[cube]
        return depth, True

    def clear(self, depth, rotation, position, k, size, metre):
        """Take away what this picture sees straight through."""
        if not self.hits:
            return
        cubes = np.array(list(self.hits))
        seen = ((cubes + 0.5) * self.size - position) @ rotation / metre
        z = np.maximum(seen[:, 2], 1e-3)
        u = (seen[:, 0] / z * k[0] + k[2]) / size[0] * depth.shape[1]
        v = (seen[:, 1] / z * k[1] + k[3]) / size[1] * depth.shape[0]
        inside = (seen[:, 2] > 0.3) & (u >= 0) & (v >= 0) & (u < depth.shape[1]) & (v < depth.shape[0])
        through = np.zeros(len(cubes), bool)
        through[inside] = depth[v[inside].astype(int), u[inside].astype(int)] > z[inside] * 1.25 + self.cube
        for cube in map(tuple, cubes[through].tolist()):
            self.hits[cube] -= 1
            if self.hits[cube] <= 0:
                del self.hits[cube]

    def confirmed(self):
        return [cube for cube, n in self.hits.items() if n >= CONFIRM]

    def things(self, position, most=8, least=3):
        """The confirmed cubes in touching groups: where each is, its size and
        how far its nearest cube is from the camera, in metres. Nearest first."""
        left, out, metre = set(self.confirmed()), [], self.metre
        around = [(x, y, z) for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1) if x or y or z]
        while left:
            group = [left.pop()]
            for a in group:
                for d in around:
                    b = (a[0] + d[0], a[1] + d[1], a[2] + d[2])
                    if b in left:
                        left.remove(b)
                        group.append(b)
            if len(group) < least:
                continue
            g = (np.array(group) + 0.5) * self.size
            far = np.linalg.norm(g - position, axis=1)
            out.append({"at": [round(float(x), 4) for x in g[far.argmin()]],
                        "metres": round(float(far.min()) / metre, 2),
                        "size": [round(float(x) / metre + self.cube, 2) for x in np.ptp(g, axis=0)]})
        return sorted(out, key=lambda t: t["metres"])[:most]


def ahead(depth, share=0.4):
    """The distance to the nearest thing straight ahead, in metres: the middle of
    the picture, ignoring the nearest 2% as noise."""
    h, w = depth.shape
    a, b = int(h * (1 - share) / 2), int(w * (1 - share) / 2)
    return float(np.percentile(depth[a:h - a, b:w - b], 2))
