"""A made-up room with known distances: python3 -m unittest discover depth"""
import unittest

import numpy as np

import obstacles

K, SIZE = (460.0, 460.0, 320.0, 200.0), (640, 400)
SHAPE = (64, 104)
METRE = 0.37  # DM-VIO's unit, unknown to the code under test


def room(x, box=True):
    """Depth in metres from x metres to the right: a wall 8 m away, a floor 1.2 m
    below, and a box 0.6 m wide, 2 m away."""
    ray = obstacles.rays(SHAPE, K, SIZE)
    depth = np.full(SHAPE, 8.0)
    down = ray[..., 1] > 1e-6
    depth[down] = np.minimum(depth[down], 1.2 / ray[..., 1][down])
    if box:
        hit = np.abs(ray[..., 0] * 2 + x) < 0.3
        hit &= np.abs(ray[..., 1] * 2) < 0.3
        depth[hit] = np.minimum(depth[hit], 2.0)
    return depth


def at(x):
    p = np.eye(4)[:3]
    p[0, 3] = x * METRE
    return p.ravel()


def points(x, count=300, seed=1):
    """What DM-VIO would know: some of those depths, in its own unit."""
    pick = np.random.default_rng(seed).choice(SHAPE[0] * SHAPE[1], count, replace=False)
    seen = (obstacles.rays(SHAPE, K, SIZE) * room(x)[..., None]).reshape(-1, 3)[pick]
    return (seen + [x, 0, 0]) * METRE


def fly(found, frames=40, box=True, noise=0.05, start=0):
    random = np.random.default_rng(2)
    for i in range(frames):
        x = 0.01 * (start + i)
        guess = np.log(room(x, box)) + random.normal(0, noise)  # wrong by a new factor each time
        depth, placed = found.add(guess, points(x), at(x), K, SIZE)
    return depth, placed


class Room(unittest.TestCase):
    def test_box_is_marked_where_it_is(self):
        found = obstacles.Obstacles()
        depth, placed = fly(found)
        self.assertTrue(placed)
        self.assertAlmostEqual(found.metre, METRE, delta=0.05 * METRE)
        things = found.things(np.array([0.39 * METRE, 0, 0]))
        self.assertEqual(len(things), 1)
        self.assertAlmostEqual(things[0]["metres"], 2.0, delta=0.3)
        self.assertAlmostEqual(obstacles.ahead(depth), 2.0, delta=0.2)

    def test_floor_is_not_an_obstacle(self):
        found = obstacles.Obstacles()
        fly(found)
        lowest = max(c[1] for c in found.confirmed()) * found.size / found.metre
        self.assertLess(lowest, 0.6)

    def test_mark_goes_when_the_box_does(self):
        found = obstacles.Obstacles()
        fly(found)
        self.assertTrue(found.confirmed())
        fly(found, 30, box=False, start=40)
        self.assertFalse(found.confirmed())

    def test_nothing_is_marked_without_a_fit(self):
        for known in (np.zeros((0, 3)), points(0, 20), np.random.default_rng(0).uniform(0.1, 9, (300, 3))):
            found = obstacles.Obstacles()
            for _ in range(20):
                _, placed = found.add(np.log(room(0)), known, at(0), K, SIZE)
                self.assertFalse(placed)
            self.assertFalse(found.hits)

    def test_new_map_forgets(self):
        found = obstacles.Obstacles()
        fly(found)
        found.reset()
        self.assertIsNone(found.metre)
        self.assertFalse(found.confirmed())


if __name__ == "__main__":
    unittest.main()
