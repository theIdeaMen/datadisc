#!/usr/bin/env python3
"""Decode DataDisc log files (*.ddl) into CSV.

File layout (written by spi_flash_thread() in src/main.c, little-endian):

    b"DDL\\n"                      4-byte header
    record, record, ...           see below
    b"EOF\\n"                      4-byte footer, only if logging ended cleanly

Each record:

    offset  size  field
    0       1     length       total record length in bytes, including this byte
    1       1     sensor id    0x1A accel alpha, 0x2B accel beta, 0x3C magnetometer,
                               0x4D range (CH201, facing down)
    2       4     timestamp    uint32, microseconds since boot (wraps every ~71.6 min)
    6       4*n   values       n = (length - 6) / 4 float32 values (x, y, z)

Sensor records are 18 bytes (3 floats). Accelerometer values are in m/s^2 and
magnetometer values in microtesla (the BM1422 driver reports uT, not the
Zephyr API's usual gauss; the Earth's field is 25-65 uT).

Range records hold x = one-way distance to the nearest echo in mm (NaN when
nothing crossed the threshold), y = echo amplitude and z = the raw time of
flight. The distance is SonicLib's conversion, not corrected. A bench check
of a bare sensor against a tape measure (210 to 1416 mm) gave
true_mm ~= 1.032 * x - 67, with readings in steps of about 17.5 mm; treat it
as a starting point, not a calibration. The timestamp is the end of the
chip's listening window, up to about 30 ms after the ping.

A file without the footer was cut off (for example by a power loss); everything
up to the last complete record is still decoded.

Usage:
    python3 ddl_decode.py latest.ddl                 # CSV to stdout
    python3 ddl_decode.py latest.ddl -o latest.csv   # CSV to a file
    python3 ddl_decode.py latest.ddl --split         # one CSV per sensor
    python3 ddl_decode.py latest.ddl --summary       # counts, duration, rates
    python3 ddl_decode.py latest.ddl --calibration cal.json -o latest.csv

--calibration applies a calibration from ddl_calibrate.py to the
accelerometer and magnetometer values (each in its own sensor's frame).

Only the Python standard library is needed.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, TextIO

HEADER = b"DDL\n"
FOOTER = b"EOF\n"
RECORD_PREFIX = struct.Struct("<BBI")  # length, id, timestamp_us
TIMESTAMP_WRAP = 1 << 32

SENSORS = {
    0x1A: ("accel_alpha", "m/s^2"),
    0x2B: ("accel_beta", "m/s^2"),
    0x3C: ("magn", "uT"),
    0x4D: ("range", "mm"),
}

RANGE_ID = 0x4D

AXES = ("x", "y", "z")


class DDLError(Exception):
    """The file is not a DataDisc log or is corrupt beyond recovery."""


@dataclass
class Record:
    sensor_id: int
    timestamp_us: int  # raw 32-bit value from the device
    time_s: float  # seconds since the first record, with wrap-around undone
    values: tuple[float, ...]

    @property
    def sensor(self) -> str:
        return SENSORS.get(self.sensor_id, (f"unknown_0x{self.sensor_id:02X}", ""))[0]


@dataclass
class DDLLog:
    records: list[Record] = field(default_factory=list)
    complete: bool = False  # True if the EOF footer was found
    trailing_bytes: int = 0  # bytes left over after the last complete record
    warnings: list[str] = field(default_factory=list)


def parse(data: bytes) -> DDLLog:
    """Parse the raw contents of a .ddl file."""
    if not data.startswith(HEADER):
        raise DDLError(f"missing {HEADER!r} header; not a DataDisc log?")

    log = DDLLog()
    pos = len(HEADER)
    end = len(data)
    first_ts = None
    prev_ts = None
    wraps = 0

    while pos < end:
        if data.startswith(FOOTER, pos):
            log.complete = True
            pos += len(FOOTER)
            if pos < end:
                log.warnings.append(f"{end - pos} bytes after EOF footer ignored")
            return log

        length = data[pos]
        if length < RECORD_PREFIX.size or (length - RECORD_PREFIX.size) % 4:
            # Not a valid record length. Unwritten flash or a torn write.
            log.trailing_bytes = end - pos
            log.warnings.append(
                f"invalid record length {length} at byte {pos}; "
                f"stopped with {end - pos} bytes left"
            )
            return log
        if pos + length > end:
            log.trailing_bytes = end - pos
            log.warnings.append(
                f"last record at byte {pos} is truncated "
                f"({end - pos} of {length} bytes); file was cut off"
            )
            return log

        _, sensor_id, ts = RECORD_PREFIX.unpack_from(data, pos)
        count = (length - RECORD_PREFIX.size) // 4
        values = struct.unpack_from(f"<{count}f", data, pos + RECORD_PREFIX.size)

        # The device clock is a 32-bit microsecond counter. Records from the
        # sensors can arrive slightly out of order, so only treat a large
        # backwards jump as a wrap.
        if prev_ts is not None and ts < prev_ts and prev_ts - ts > TIMESTAMP_WRAP // 2:
            wraps += 1
        prev_ts = ts
        full_ts = ts + wraps * TIMESTAMP_WRAP
        if first_ts is None:
            first_ts = full_ts

        if sensor_id not in SENSORS:
            log.warnings.append(f"unknown sensor id 0x{sensor_id:02X} at byte {pos}")

        log.records.append(
            Record(sensor_id, ts, (full_ts - first_ts) / 1e6, tuple(values))
        )
        pos += length

    return log


def read(path: str | Path) -> DDLLog:
    """Read and parse a .ddl file."""
    return parse(Path(path).read_bytes())


def apply_calibration(log: DDLLog, cal: dict) -> None:
    """Correct accelerometer and magnetometer values in place (see ddl_calibrate.py).

    Accelerometers: scale * (raw - bias), per axis. Magnetometer:
    matrix @ (raw - offset). Values stay in each sensor's own axes.
    """
    for r in log.records:
        p = cal.get(r.sensor)
        if not p or len(r.values) != 3:
            continue
        if r.sensor == "magn":
            d = [v - o for v, o in zip(r.values, p["offset"])]
            r.values = tuple(sum(m * x for m, x in zip(row, d)) for row in p["matrix"])
        else:
            r.values = tuple(s * (v - b) for v, s, b in zip(r.values, p["scale"], p["bias"]))


def write_csv(records: Iterable[Record], out: TextIO) -> None:
    """Write records as CSV: time_s, timestamp_us, sensor, x, y, z."""
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(["time_s", "timestamp_us", "sensor", *AXES])
    for r in records:
        values = list(r.values) + [""] * (len(AXES) - len(r.values))
        writer.writerow(
            [f"{r.time_s:.6f}", r.timestamp_us, r.sensor, *(_fmt(v) for v in values)]
        )


def _fmt(v: float | str) -> str:
    return v if isinstance(v, str) else f"{v:.6g}"


def summary(log: DDLLog) -> str:
    lines = []
    if log.records:
        duration = log.records[-1].time_s - log.records[0].time_s
        lines.append(f"records:  {len(log.records)}")
        lines.append(f"duration: {duration:.3f} s")
    else:
        lines.append("records:  0")
        duration = 0.0
    lines.append(f"complete: {'yes' if log.complete else 'no (no EOF footer)'}")

    by_sensor: dict[str, list[Record]] = {}
    for r in log.records:
        by_sensor.setdefault(r.sensor, []).append(r)
    for name, recs in by_sensor.items():
        span = recs[-1].time_s - recs[0].time_s
        rate = f"{(len(recs) - 1) / span:.1f} Hz" if span > 0 else "n/a"
        unit = SENSORS.get(recs[0].sensor_id, ("", ""))[1]
        if recs[0].sensor_id == RANGE_ID:
            hits = [r.values[0] for r in recs if r.values and not math.isnan(r.values[0])]
            detail = f"targets {100 * len(hits) / len(recs):.0f}%"
            if hits:
                detail += f", {min(hits):.0f} to {max(hits):.0f} {unit}"
        else:
            peak = max(sum(v * v for v in r.values) ** 0.5 for r in recs)
            detail = f"peak magnitude {peak:.3g} {unit}"
        lines.append(f"  {name:<12} {len(recs):>8} samples  avg rate {rate:>10}  {detail}")
    for w in log.warnings:
        lines.append(f"warning: {w}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Decode DataDisc .ddl log files to CSV.")
    ap.add_argument("file", type=Path, help="a .ddl log file")
    ap.add_argument("-o", "--output", type=Path, help="CSV file to write (default: stdout)")
    ap.add_argument(
        "--split",
        action="store_true",
        help="write one CSV per sensor next to the input (or the -o path)",
    )
    ap.add_argument("--summary", action="store_true", help="print a summary instead of CSV")
    ap.add_argument(
        "--calibration", type=Path, help="calibration JSON from ddl_calibrate.py to apply"
    )
    args = ap.parse_args(argv)

    try:
        log = read(args.file)
    except (OSError, DDLError) as e:
        print(f"error: {args.file}: {e}", file=sys.stderr)
        return 1
    if args.calibration:
        try:
            apply_calibration(log, json.loads(args.calibration.read_text()))
        except (OSError, ValueError, KeyError) as e:
            print(f"error: {args.calibration}: {e}", file=sys.stderr)
            return 1

    if args.summary:
        print(summary(log))
        return 0

    for w in log.warnings:
        print(f"warning: {w}", file=sys.stderr)

    if args.split:
        base = args.output or args.file
        groups: dict[str, list[Record]] = {}
        for r in log.records:
            groups.setdefault(r.sensor, []).append(r)
        for name, recs in groups.items():
            path = base.with_name(f"{base.stem}_{name}.csv")
            with path.open("w", newline="") as f:
                write_csv(recs, f)
            print(f"wrote {path} ({len(recs)} records)", file=sys.stderr)
    elif args.output:
        with args.output.open("w", newline="") as f:
            write_csv(log.records, f)
        print(f"wrote {args.output} ({len(log.records)} records)", file=sys.stderr)
    else:
        write_csv(log.records, sys.stdout)

    return 0


if __name__ == "__main__":
    sys.exit(main())
