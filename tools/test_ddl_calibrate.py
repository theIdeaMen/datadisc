"""Tests for ddl_calibrate.py. Run with: python3 -m unittest discover tools"""

import json
import math
import random
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import ddl_calibrate as cal  # noqa: E402
import ddl_decode as ddl  # noqa: E402

G = cal.G
INCLINATION = 65.0
FIELD = 50.0
# World frame: x north, y east, z down
B_WORLD = [FIELD * math.cos(math.radians(INCLINATION)), 0.0, FIELD * math.sin(math.radians(INCLINATION))]
UP_READING = [0.0, 0.0, -G]  # what a still accelerometer reads, in the world frame

ALPHA = {"bias": [0.12, -0.31, 0.45], "scale": [1.02, 0.97, 0.95]}
BETA = {"bias": [-0.2, 0.05, 0.3], "scale": [0.99, 1.03, 1.01]}
BETA_MOUNT_DEG = 3.0  # beta also sits a few degrees off, as a real part does
BETA_FROM_ALPHA = cal.matmul(  # beta axes, in alpha's axes: rotated 90 deg about z, then tilted
    cal.rodrigues([math.radians(BETA_MOUNT_DEG) * c for c in (0.6, 0.8, 0.0)]),
    [[0, 1, 0], [-1, 0, 0], [0, 0, 1]],
)
MAGN_FROM_ALPHA = [[1, 0, 0], [0, -1, 0], [0, 0, -1]]  # flipped over x
MAGN_OFFSET = [12.0, -7.5, 30.0]
MAGN_SOFT = [[1.08, 0.03, -0.02], [0.03, 0.94, 0.01], [-0.02, 0.01, 1.0]]  # raw = SOFT @ b + offset


def rot(axis, deg):
    return cal.rodrigues([a * math.radians(deg) for a in axis])


def body(r_world_from_body, v_world):
    return cal.matvec(cal.transpose(r_world_from_body), v_world)


def accel_raw(p, a_true):
    return [a / s + b for a, s, b in zip(a_true, p["scale"], p["bias"])]


def synthetic_log(poses, spin_s=25.0, seed=1):
    rng = random.Random(seed)
    out = []
    t = 0.0

    def emit(t, r, still):
        a_alpha = body(r, UP_READING)
        if not still:
            a_alpha = [x + rng.gauss(0, 3.0) for x in a_alpha]
        noise = lambda: rng.gauss(0, 0.15)  # noqa: E731
        ra = accel_raw(ALPHA, [x + noise() for x in a_alpha])
        rb = accel_raw(BETA, [x + noise() for x in cal.matvec(BETA_FROM_ALPHA, a_alpha)])
        out.append(struct.pack("<BBI3f", 18, 0x1A, int(t * 1e6), *ra))
        out.append(struct.pack("<BBI3f", 18, 0x2B, int(t * 1e6) + 50, *rb))

    def emit_magn(t, r):
        b = cal.matvec(MAGN_FROM_ALPHA, body(r, B_WORLD))
        raw = [x + o + rng.gauss(0, 0.15) for x, o in zip(cal.matvec(MAGN_SOFT, b), MAGN_OFFSET)]
        out.append(struct.pack("<BBI3f", 18, 0x3C, int(t * 1e6) + 100, *raw))

    for r in poses:
        for k in range(int(1.0 * 400)):  # 1 s of handling between poses
            emit(t, r, False)
            if k % 4 == 0:
                emit_magn(t, r)
            t += 1 / 400
        for k in range(int(3.0 * 400)):  # 3 s still
            emit(t, r, True)
            if k % 4 == 0:
                emit_magn(t, r)
            t += 1 / 400

    # Turn through every direction for the magnetometer
    axis = [0.3, 0.8, 0.5]
    for k in range(int(spin_s * 100)):
        tt = k / 100
        r = cal.matmul(rot([0, 0, 1], 37 * tt), cal.matmul(rot([1, 0, 0], 23 * tt), rot(axis, 11 * tt)))
        emit(t, r, False)
        emit_magn(t, r)
        t += 1 / 100
    return ddl.HEADER + b"".join(out) + ddl.FOOTER


SIX_FACES = [
    rot([1, 0, 0], 0), rot([1, 0, 0], 180), rot([1, 0, 0], 90),
    rot([1, 0, 0], -90), rot([0, 1, 0], 90), rot([0, 1, 0], -90),
    rot([1, 1, 0], 45), rot([0, 1, 1], -60),
]


class CalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.log = ddl.parse(synthetic_log(SIX_FACES))
        cls.cal, cls.report = cal.calibrate([cls.log], ["synthetic.ddl"])

    def test_finds_poses(self):
        self.assertEqual(len(cal.still_poses(self.log)), len(SIX_FACES))

    def test_accelerometers(self):
        for name, truth in (("accel_alpha", ALPHA), ("accel_beta", BETA)):
            got = self.cal[name]
            self.assertEqual(got["model"], "bias+scale")
            for a, b in zip(got["bias"], truth["bias"]):
                self.assertAlmostEqual(a, b, delta=0.03)
            for a, b in zip(got["scale"], truth["scale"]):
                self.assertAlmostEqual(a, b, delta=0.004)
            self.assertLess(got["rms_error_after"], 0.02)

    def test_beta_alignment(self):
        # beta = BETA_FROM_ALPHA @ alpha, so beta -> alpha is its transpose
        self.assertEqual(self.cal["beta_to_alpha"]["axes"], cal.axis_mapping(cal.transpose(BETA_FROM_ALPHA)))
        self.assertAlmostEqual(self.cal["beta_to_alpha"]["off_axis_deg"], BETA_MOUNT_DEG, delta=0.3)
        self.assertLess(self.cal["beta_to_alpha"]["rms_deg"], 0.3)

    def test_magnetometer(self):
        m = self.cal["magn"]
        self.assertEqual(m["model"], "ellipsoid")
        for a, b in zip(m["offset"], MAGN_OFFSET):
            self.assertAlmostEqual(a, b, delta=0.3)
        self.assertLess(m["spread_after"], 0.01)
        self.assertGreater(m["spread_before"], 0.03)
        self.assertAlmostEqual(m["inclination_deg"], INCLINATION, delta=0.5)
        self.assertEqual(self.cal["magn_to_alpha"]["axes"], cal.axis_mapping(cal.transpose(MAGN_FROM_ALPHA)))

    def test_decoder_applies_calibration(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "cal.json"
            path.write_text(json.dumps(self.cal))
            log = ddl.parse(synthetic_log(SIX_FACES[:1], spin_s=0.0))
            ddl.apply_calibration(log, json.loads(path.read_text()))
        still = [r for r in log.records if r.sensor == "accel_alpha"][-400:]
        mean = [sum(r.values[i] for r in still) / len(still) for i in range(3)]
        self.assertAlmostEqual(cal.norm(mean), G, delta=0.03)
        magn = [r for r in log.records if r.sensor == "magn"][-100:]
        mean_b = [sum(r.values[i] for r in magn) / len(magn) for i in range(3)]
        self.assertAlmostEqual(cal.norm(mean_b), FIELD, delta=0.5)

    def test_too_few_poses(self):
        log = ddl.parse(synthetic_log(SIX_FACES[:2], spin_s=1.0))
        with self.assertRaises(cal.CalibrationError):
            cal.calibrate([log], ["two.ddl"])


class MathTests(unittest.TestCase):
    def test_eig_and_sqrtm(self):
        a = [[4.0, 1.0, 0.5], [1.0, 3.0, 0.2], [0.5, 0.2, 2.0]]
        r = cal.sqrtm_sym3(a)
        back = cal.matmul(r, r)
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(back[i][j], a[i][j], places=9)

    def test_axis_rotations(self):
        self.assertEqual(len(cal.axis_rotations()), 24)


if __name__ == "__main__":
    unittest.main()
