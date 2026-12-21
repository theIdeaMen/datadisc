#!/usr/bin/env python3
"""Calibrate a DataDisc's accelerometers and magnetometer from a log.

Record a calibration log (see "Recording" below), then:

    python3 ddl_calibrate.py latest.ddl -o datadisc-cal.json
    python3 ddl_decode.py some-throw.ddl --calibration datadisc-cal.json -o throw.csv

More than one log can be given; their still poses and magnetometer samples are
pooled.

Recording
---------
Before recording, copy any logs you want to keep off the drive and delete
latest.ddl and oldest.ddl. The log chip holds 4 MB and the previous log stays
on it as oldest.ddl; a calibration takes about 3 MB (2 minutes), and if the
drive fills, the log stops early. Double-tap to start a log, then:

1. Accelerometers: hold the disc still in at least 7 different orientations,
   about 3-5 s each: flat face up, face down, on its edge four ways (a quarter
   turn between each, so every part of the rim takes a turn at the bottom),
   and one or two tilted. Gravity must point both ways along every axis, or
   the scales can't be fitted and only the biases are. Holding by hand is
   fine; keep the disc's angle steady. Move to the next orientation between
   holds. Don't stay still longer than about 7 s: the log ends after about
   9 s without motion.
2. Magnetometer: slowly turn the disc through every direction for 20-30 s
   (figure-eights, rolls, flips), away from metal: desks with steel frames,
   laptops and phones distort the field.
3. Put it down and let the log end by itself.
4. Copy latest.ddl off the drive and delete it there. Otherwise it becomes
   oldest.ddl and leaves the next log only about 1 MB (about 40 s).

Models
------
Accelerometers (each of the two KX134s), from the averages of the still poses:

    a = scale * (raw - bias)          per axis, m/s^2; |a| = g at rest

6 parameters each, fitted by least squares so every still pose reads g. With
4 or 5 distinct poses only the bias is fitted (scale 1).

Magnetometer (BM1422, readings in uT), from all its samples:

    b = matrix @ (raw - offset)       uT

offset is the hard-iron offset (fields from magnetised parts on the board,
such as the battery and USB connector) and matrix the soft-iron correction,
from a least-squares ellipsoid fit. matrix is symmetric and scaled so |b| is
the local field strength. If the samples don't cover enough directions, only
the offset is fitted (sphere fit) and matrix is the identity.

Checks
------
- Each still pose: |a| before and after, for both accelerometers.
- The angle between the two accelerometers' gravity at each pose (their
  relative misalignment).
- Magnetometer: spread of |b| before and after, and the angle between the
  field and gravity at each still pose. That angle is fixed at a given place
  (90 degrees minus the magnetic inclination), so its spread across poses
  shows how well the two sensors are calibrated together.

Only the Python standard library is needed.
"""

from __future__ import annotations

import argparse
import bisect
import datetime as dt
import json
import math
import statistics as st
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import ddl_decode as ddl  # noqa: E402

G = 9.80665  # standard gravity, m/s^2 (local gravity differs by up to 0.3%)

WINDOW_S = 0.5  # stillness is judged over windows this long
STILL_STD = 1.2  # max per-axis std within a window, m/s^2 (rest noise is ~0.2,
#                  hand tremor while holding a pose up to ~1.1)
STEP_MAX = 0.4  # a window whose mean moves more than this from the last starts a new pose
DRIFT_MAX = 0.5  # max difference between a pose's two halves, m/s^2 (~3 degrees)
MIN_SCALE_POSES = 7  # orientations needed to fit scale as well as bias (6 unknowns)
MIN_POSE_S = 1.5  # shortest still stretch used as a pose
EDGE_S = 0.25  # trimmed from each end of a still stretch
SAME_POSE_DEG = 15.0  # still stretches closer than this are one orientation
MAGN_MAX_POINTS = 6000  # magnetometer samples used in the fit (evenly thinned)
MAGN_MIN_SPREAD = 0.35  # min ratio of smallest to largest spread for an ellipsoid fit

ACCELS = ("accel_alpha", "accel_beta")


class CalibrationError(Exception):
    """The logs can't give a calibration; report holds what was found."""

    def __init__(self, message: str, report: list[str]):
        super().__init__(message)
        self.report = report


# ---------------------------------------------------------------- linear algebra


def solve(a: list[list[float]], b: list[float]) -> list[float]:
    """Solve a x = b by Gaussian elimination with partial pivoting."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            raise ValueError("singular matrix")
        m[col], m[piv] = m[piv], m[col]
        for r in range(col + 1, n):
            f = m[r][col] / m[col][col]
            for c in range(col, n + 1):
                m[r][c] -= f * m[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][c] * x[c] for c in range(r + 1, n))) / m[r][r]
    return x


def lstsq(rows: list[list[float]], rhs: list[float]) -> list[float]:
    """Least squares through the normal equations (small, well-scaled problems)."""
    n = len(rows[0])
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(n)] for i in range(n)]
    atb = [sum(r[i] * y for r, y in zip(rows, rhs)) for i in range(n)]
    return solve(ata, atb)


def matvec(m, v):
    return [sum(m[i][j] * v[j] for j in range(len(v))) for i in range(len(m))]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def transpose(m):
    return [list(r) for r in zip(*m)]


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def angle_deg(u, v):
    c = sum(a * b for a, b in zip(u, v)) / (norm(u) * norm(v))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def eig_sym3(a: list[list[float]]) -> tuple[list[float], list[list[float]]]:
    """Eigenvalues and eigenvectors (columns) of a symmetric 3x3, by Jacobi rotations."""
    a = [row[:] for row in a]
    v = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    for _ in range(100):
        p, q = max(((0, 1), (0, 2), (1, 2)), key=lambda pq: abs(a[pq[0]][pq[1]]))
        if abs(a[p][q]) < 1e-15 * (abs(a[p][p]) + abs(a[q][q]) + 1e-300):
            break
        theta = (a[q][q] - a[p][p]) / (2 * a[p][q])
        t = math.copysign(1.0, theta) / (abs(theta) + math.sqrt(theta * theta + 1))
        c = 1 / math.sqrt(t * t + 1)
        s = t * c
        for k in range(3):
            akp, akq = a[k][p], a[k][q]
            a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
        for k in range(3):
            apk, aqk = a[p][k], a[q][k]
            a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
        for k in range(3):
            vkp, vkq = v[k][p], v[k][q]
            v[k][p], v[k][q] = c * vkp - s * vkq, s * vkp + c * vkq
    return [a[i][i] for i in range(3)], v


def sqrtm_sym3(a):
    w, v = eig_sym3(a)
    if min(w) <= 0:
        raise ValueError("matrix is not positive definite")
    d = [[math.sqrt(w[i]) if i == j else 0.0 for j in range(3)] for i in range(3)]
    return matmul(matmul(v, d), transpose(v))


# ---------------------------------------------------------------- still poses


@dataclass
class Pose:
    start_s: float
    end_s: float
    mean: dict[str, list[float]] = field(default_factory=dict)  # sensor -> mean xyz
    count: dict[str, int] = field(default_factory=dict)


def series(log: ddl.DDLLog, name: str) -> list[tuple[float, tuple[float, ...]]]:
    return sorted(
        ((r.time_s, r.values) for r in log.records if r.sensor == name and len(r.values) == 3),
        key=lambda tv: tv[0],
    )


def still_poses(log: ddl.DDLLog) -> list[Pose]:
    """Stretches where both accelerometers are still, with each sensor's mean."""
    data = {name: series(log, name) for name in (*ACCELS, "magn")}
    if not all(data[a] for a in ACCELS):
        return []
    t0 = max(data[a][0][0] for a in ACCELS)
    t1 = min(data[a][-1][0] for a in ACCELS)

    times = {name: [t for t, _ in data[name]] for name in data}

    def in_range(name, a, b):
        lo, hi = bisect.bisect_left(times[name], a), bisect.bisect_left(times[name], b)
        return [v for _, v in data[name][lo:hi]]

    # Mark each window still or not. A disc held by hand trembles, so a window
    # counts as still when its noise is modest; what must not change is the mean.
    windows = []  # (start, still, {accel: mean})
    t = t0
    while t + WINDOW_S <= t1:
        ok, means = True, {}
        for a in ACCELS:
            vals = in_range(a, t, t + WINDOW_S)
            if len(vals) < 10 or max(st.pstdev(v[i] for v in vals) for i in range(3)) > STILL_STD:
                ok = False
                break
            means[a] = [st.fmean(v[i] for v in vals) for i in range(3)]
        windows.append((t, ok, means))
        t += WINDOW_S

    # Group still windows into runs; a jump in the mean ends one run and starts another
    runs = []  # (start, end)
    run_start, prev = None, None
    for (t, ok, means) in windows + [(t1, False, {})]:
        jumped = ok and prev is not None and any(
            norm([x - y for x, y in zip(means[a], prev[a])]) > STEP_MAX for a in ACCELS)
        if run_start is not None and (not ok or jumped):
            runs.append((run_start, t))
            run_start = None
        if ok and run_start is None:
            run_start = t
        prev = means if ok else None

    # Trim the edges of each run and keep the long, steady ones
    poses = []
    for (run_a, run_b) in runs:
        a, b = run_a + EDGE_S, run_b - EDGE_S
        if b - a >= MIN_POSE_S:
            pose = Pose(a, b)
            for name in data:
                vals = in_range(name, a, b)
                if vals:
                    pose.mean[name] = [st.fmean(v[i] for v in vals) for i in range(3)]
                    pose.count[name] = len(vals)
            # Reject stretches where the two halves differ (slow drift, not still)
            mid = (a + b) / 2
            drift = max(
                norm([x - y for x, y in zip(
                    [st.fmean(v[i] for v in in_range(s, a, mid)) for i in range(3)],
                    [st.fmean(v[i] for v in in_range(s, mid, b)) for i in range(3)])])
                for s in ACCELS
            )
            if drift < DRIFT_MAX:
                poses.append(pose)
    return poses


def distinct_orientations(poses: list[Pose], sensor: str = "accel_alpha") -> int:
    dirs = []
    for p in poses:
        g = p.mean[sensor]
        if all(angle_deg(g, d) > SAME_POSE_DEG for d in dirs):
            dirs.append(g)
    return len(dirs)


def coverage(vectors: list[list[float]]) -> list[tuple[float, float]]:
    """Per axis: the lowest and highest component of the unit vectors."""
    units = [[x / norm(v) for x in v] for v in vectors]
    return [(min(u[i] for u in units), max(u[i] for u in units)) for i in range(3)]


# ---------------------------------------------------------------- accelerometer fit


def apply_accel(p: dict, v):
    return [s * (x - b) for x, s, b in zip(v, p["scale"], p["bias"])]


def fit_accel(means: list[list[float]], full: bool) -> dict:
    """Gauss-Newton fit so every still pose reads G: bias and scale when full, else bias only."""
    params = [0.0, 0.0, 0.0] + ([1.0, 1.0, 1.0] if full else [])

    def unpack(x):
        return {"bias": x[:3], "scale": x[3:6] if full else [1.0, 1.0, 1.0]}

    def residuals(x):
        p = unpack(x)
        return [norm(apply_accel(p, m)) - G for m in means]

    for _ in range(50):
        r = residuals(params)
        jac = []
        for j in range(len(params)):
            h = 1e-6
            xp = params[:]
            xp[j] += h
            rp = residuals(xp)
            jac.append([(a - b) / h for a, b in zip(rp, r)])
        jt = jac  # jac[j][i] = d r_i / d x_j
        rows = transpose(jt)
        step = lstsq(rows, [-x for x in r])
        params = [x + s for x, s in zip(params, step)]
        if max(abs(s) for s in step) < 1e-10:
            break

    p = unpack(params)
    after = [norm(apply_accel(p, m)) - G for m in means]
    return {
        "model": "bias+scale" if full else "bias",
        "bias": [round(x, 6) for x in p["bias"]],
        "scale": [round(x, 6) for x in p["scale"]],
        "rms_error_before": round(math.sqrt(st.fmean((norm(m) - G) ** 2 for m in means)), 4),
        "rms_error_after": round(math.sqrt(st.fmean(e * e for e in after)), 4),
    }


# ---------------------------------------------------------------- magnetometer fit


def apply_magn(p: dict, v):
    return matvec(p["matrix"], [x - o for x, o in zip(v, p["offset"])])


def spread_ratio(points):
    """Smallest over largest standard deviation along the principal axes."""
    c = [st.fmean(p[i] for p in points) for i in range(3)]
    cov = [[st.fmean((p[i] - c[i]) * (p[j] - c[j]) for p in points) for j in range(3)] for i in range(3)]
    w, _ = eig_sym3(cov)
    w = [max(x, 0.0) for x in w]
    return math.sqrt(min(w) / max(w)) if max(w) > 0 else 0.0


def fit_sphere(points):
    rows = [[2 * x, 2 * y, 2 * z, 1.0] for x, y, z in points]
    rhs = [x * x + y * y + z * z for x, y, z in points]
    a, b, c, d = lstsq(rows, rhs)
    radius = math.sqrt(d + a * a + b * b + c * c)
    return [a, b, c], [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]], radius


def fit_ellipsoid(points):
    # Centre the data first: the normal equations are badly scaled otherwise
    c0 = [st.fmean(p[i] for p in points) for i in range(3)]
    s0 = st.fmean(norm([p[i] - c0[i] for i in range(3)]) for p in points)
    pts = [[(p[i] - c0[i]) / s0 for i in range(3)] for p in points]
    rows = [[x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z] for x, y, z in pts]
    a, b, c, d, e, f, g, h, i = lstsq(rows, [1.0] * len(rows))
    m = [[a, d, e], [d, b, f], [e, f, c]]
    centre = [-x for x in solve(m, [g, h, i])]
    k = 1 + sum(centre[r] * sum(m[r][s] * centre[s] for s in range(3)) for r in range(3))
    mn = [[x / k for x in row] for row in m]
    w = sqrtm_sym3(mn)  # maps the ellipsoid to the unit sphere
    radius = s0 * math.prod(eig_sym3(mn)[0]) ** (-1 / 6)  # keep the volume: field strength
    matrix = [[x * radius / s0 for x in row] for row in w]
    offset = [c0[r] + s0 * centre[r] for r in range(3)]
    return offset, matrix, radius


def fit_magn(samples: list[list[float]]) -> dict:
    step = max(1, len(samples) // MAGN_MAX_POINTS)
    pts = samples[::step]
    ratio = spread_ratio(pts)
    model = "ellipsoid" if ratio >= MAGN_MIN_SPREAD else "sphere"
    try:
        offset, matrix, radius = fit_ellipsoid(pts) if model == "ellipsoid" else fit_sphere(pts)
    except ValueError:
        model = "sphere"
        offset, matrix, radius = fit_sphere(pts)
    p = {"offset": offset, "matrix": matrix}
    before = [norm(v) for v in pts]
    after = [norm(apply_magn(p, v)) for v in pts]
    return {
        "model": model,
        "offset": [round(x, 4) for x in offset],
        "matrix": [[round(x, 6) for x in row] for row in matrix],
        "field_uT": round(radius, 3),
        "direction_spread": round(ratio, 3),
        "samples": len(pts),
        "spread_before": round(st.pstdev(before) / st.fmean(before), 4),
        "spread_after": round(st.pstdev(after) / st.fmean(after), 4),
    }


# ---------------------------------------------------------------- sensor alignment


def rodrigues(w):
    th = norm(w)
    if th < 1e-12:
        return [[1.0, -w[2], w[1]], [w[2], 1.0, -w[0]], [-w[1], w[0], 1.0]]
    k = [x / th for x in w]
    c, s_, v = math.cos(th), math.sin(th), 1 - math.cos(th)
    kx, ky, kz = k
    return [
        [c + kx * kx * v, kx * ky * v - kz * s_, kx * kz * v + ky * s_],
        [ky * kx * v + kz * s_, c + ky * ky * v, ky * kz * v - kx * s_],
        [kz * kx * v - ky * s_, kz * ky * v + kx * s_, c + kz * kz * v],
    ]


def axis_rotations():
    """The 24 rotations that map axes onto axes (how chips can sit on a board)."""
    import itertools

    out = []
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            m = [[0.0] * 3 for _ in range(3)]
            for i in range(3):
                m[i][perm[i]] = float(signs[i])
            det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                   - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                   + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
            if det > 0:
                out.append(m)
    return out


def gauss_newton(residuals, x0, iters=50):
    x = x0[:]
    for _ in range(iters):
        r = residuals(x)
        cols = []
        for j in range(len(x)):
            xp = x[:]
            xp[j] += 1e-6
            cols.append([(a - b) / 1e-6 for a, b in zip(residuals(xp), r)])
        try:
            step = lstsq(transpose(cols), [-v for v in r])
        except ValueError:
            break
        x = [a + b for a, b in zip(x, step)]
        if max(abs(v) for v in step) < 1e-10:
            break
    return x, residuals(x)


def fit_rotation(residual_for, n_extra=0):
    """Best rotation R (and extra parameters) from each of the 24 axis-aligned starts.

    residual_for(R, extra) -> residual list; extra holds n_extra further parameters.
    Every parameter must affect the residuals, or the least-squares step is singular.
    """
    best = None
    for r0 in axis_rotations():
        def res(x, r0=r0):
            return residual_for(matmul(r0, rodrigues(x[:3])), x[3:])
        x, r = gauss_newton(res, [0.0] * (3 + n_extra))
        cost = sum(v * v for v in r)
        if best is None or cost < best[0]:
            best = (cost, matmul(r0, rodrigues(x[:3])), x[3:], r)
    return best


def axis_mapping(r):
    """Describe a near axis-aligned rotation, e.g. 'x=-y, y=x, z=z' (target axis = source axis)."""
    parts = []
    for i in range(3):
        j = max(range(3), key=lambda k: abs(r[i][k]))
        parts.append(f"{'xyz'[i]}={'-' if r[i][j] < 0 else ''}{'xyz'[j]}")
    return ", ".join(parts)


def rotation_from_axis_aligned_deg(r):
    """How far r is from the nearest axis-aligned rotation (mounting error), degrees."""
    best = min(axis_rotations(), key=lambda a: -sum(a[i][j] * r[i][j] for i in range(3) for j in range(3)))
    tr = sum(best[i][j] * r[i][j] for i in range(3) for j in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))


def fit_beta_to_alpha(pairs):
    """R with R @ g_beta ~= g_alpha over the still poses (unit vectors)."""
    def res(r, extra):
        out = []
        for gb, ga in pairs:
            v = matvec(r, gb)
            out += [v[i] - ga[i] for i in range(3)]
        return out
    cost, r, _, resid = fit_rotation(res)
    return r, math.degrees(math.sqrt(cost / max(1, len(pairs))))


def fit_magn_to_alpha(pairs):
    """R and inclination with R @ b . down = sin(inclination) over the still poses."""
    def res(r, extra):
        s_inc = extra[0]
        return [sum(x * y for x, y in zip(matvec(r, b), d)) - s_inc for b, d in pairs]
    cost, r, extra, resid = fit_rotation(res, n_extra=1)
    inc = math.degrees(math.asin(max(-1.0, min(1.0, extra[0]))))
    spread = [math.degrees(math.asin(max(-1.0, min(1.0, v + extra[0])))) - inc for v in resid]
    return r, inc, math.sqrt(st.fmean(x * x for x in spread))


# ---------------------------------------------------------------- report


def calibrate(logs: list[ddl.DDLLog], names: list[str]) -> tuple[dict, list[str]]:
    report: list[str] = []
    poses = [p for log in logs for p in still_poses(log)]
    cal: dict = {
        "version": 1,
        "created": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
        "logs": names,
        "gravity": G,
        "units": {"accel": "m/s^2", "magn": "uT"},
    }

    report.append(f"Still poses: {len(poses)}")
    for i, p in enumerate(poses):
        report.append(
            f"  {i + 1:2d}. {p.start_s:7.2f}-{p.end_s:7.2f} s  "
            + "  ".join(f"{a} |a| {norm(p.mean[a]):6.3f}" for a in ACCELS)
        )

    n_orient = min(distinct_orientations(poses, a) for a in ACCELS) if poses else 0
    report.append(f"Distinct orientations: {n_orient}")
    if n_orient < 4:
        raise CalibrationError(
            f"need at least 4 distinct still orientations (7 or more for scale); found {n_orient}. "
            "Hold the disc still for 3-5 s in each of 7 orientations.",
            report,
        )
    for a in ACCELS:
        means = [p.mean[a] for p in poses]
        cov = coverage(means)
        weak = [f"{'xyz'[i]}{'-' if lo > -0.7 else ''}{'+' if hi < 0.7 else ''}" for i, (lo, hi) in enumerate(cov) if lo > -0.7 or hi < 0.7]
        # Scale and bias on an axis can only be told apart when gravity has pointed both
        # ways along it, and the fit needs more poses than its 6 unknowns to be checked.
        full = n_orient >= MIN_SCALE_POSES and not weak
        res = fit_accel(means, full)
        cal[a] = res
        report.append(
            f"{a}: bias {fmt(res['bias'])} m/s^2, scale {fmt(res['scale'], 4)}; "
            f"|a| error {res['rms_error_before']:.3f} -> {res['rms_error_after']:.3f} m/s^2 rms"
        )
        if not full:
            why = (f"gravity never pointed well along {', '.join(weak)}" if weak
                   else f"only {n_orient} orientations, {MIN_SCALE_POSES} needed")
            report.append(f"  warning: {why}; fitted the bias only (scale held at 1)")

    def unit(v):
        n = norm(v)
        return [x / n for x in v]

    down = [unit([-x for x in apply_accel(cal["accel_alpha"], p.mean["accel_alpha"])]) for p in poses]
    if n_orient >= 3:
        pairs = [(unit(apply_accel(cal["accel_beta"], p.mean["accel_beta"])), [-x for x in d])
                 for p, d in zip(poses, down)]
        r, rms = fit_beta_to_alpha(pairs)
        cal["beta_to_alpha"] = {
            "matrix": [[round(x, 6) for x in row] for row in r],
            "axes": axis_mapping(r),
            "off_axis_deg": round(rotation_from_axis_aligned_deg(r), 2),
            "rms_deg": round(rms, 3),
        }
        report.append(
            f"accel_beta -> accel_alpha frame: {axis_mapping(r)} "
            f"(plus {rotation_from_axis_aligned_deg(r):.2f} deg mounting error), fit {rms:.2f} deg rms"
        )

    magn = [list(r.values) for log in logs for r in log.records if r.sensor == "magn" and len(r.values) == 3]
    if len(magn) < 200:
        report.append("warning: too few magnetometer samples; magnetometer not calibrated")
    else:
        res = fit_magn(magn)
        cal["magn"] = res
        report.append(
            f"magn: {res['model']} fit, offset {fmt(res['offset'], 2)} uT, field {res['field_uT']:.1f} uT; "
            f"|B| spread {100 * res['spread_before']:.1f}% -> {100 * res['spread_after']:.1f}%"
        )
        if res["model"] == "sphere":
            report.append(
                f"  warning: samples cover too few directions (spread {res['direction_spread']:.2f}) "
                "for a soft-iron fit; turn the disc through every direction"
            )
        if not 20 <= res["field_uT"] <= 70:
            report.append("  warning: field strength is outside the Earth's 25-65 uT; metal nearby?")
        pairs = [(unit(apply_magn(res, p.mean["magn"])), d) for p, d in zip(poses, down) if "magn" in p.mean]
        if n_orient >= 4 and len(pairs) >= 4:
            r, inc, rms = fit_magn_to_alpha(pairs)
            cal["magn_to_alpha"] = {
                "matrix": [[round(x, 6) for x in row] for row in r],
                "axes": axis_mapping(r),
                "off_axis_deg": round(rotation_from_axis_aligned_deg(r), 2),
            }
            cal["magn"]["inclination_deg"] = round(inc, 2)
            cal["magn"]["inclination_rms_deg"] = round(rms, 3)
            report.append(
                f"magn -> accel_alpha frame: {axis_mapping(r)} "
                f"(plus {rotation_from_axis_aligned_deg(r):.2f} deg mounting error)"
            )
            report.append(
                f"  field inclination {inc:.1f} deg, consistent to {rms:.2f} deg rms over the still poses "
                "(smaller is better)"
            )
    return cal, report


def fmt(v, nd=3):
    return "[" + ", ".join(f"{x:.{nd}f}" for x in v) + "]"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Calibrate DataDisc sensors from calibration logs.")
    ap.add_argument("files", nargs="+", type=Path, help=".ddl calibration logs")
    ap.add_argument("-o", "--output", type=Path, help="calibration JSON to write")
    args = ap.parse_args(argv)

    logs = []
    for f in args.files:
        try:
            logs.append(ddl.read(f))
        except (OSError, ddl.DDLError) as e:
            print(f"error: {f}: {e}", file=sys.stderr)
            return 1

    try:
        cal, report = calibrate(logs, [f.name for f in args.files])
    except CalibrationError as e:
        print("\n".join(e.report))
        print(f"error: {e}", file=sys.stderr)
        return 1
    print("\n".join(report))
    if args.output:
        args.output.write_text(json.dumps(cal, indent=2) + "\n")
        print(f"wrote {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
