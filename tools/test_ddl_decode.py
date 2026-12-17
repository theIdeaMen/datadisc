"""Tests for ddl_decode.py. Run with: python3 -m unittest discover tools"""

import io
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import ddl_decode as ddl  # noqa: E402


def record(sensor_id, ts, *values):
    """Encode one record the way spi_flash_thread() in src/main.c does."""
    length = 6 + 4 * len(values)
    return struct.pack(f"<BBI{len(values)}f", length, sensor_id, ts, *values)


def log_bytes(*records, footer=True):
    return ddl.HEADER + b"".join(records) + (ddl.FOOTER if footer else b"")


class ParseTests(unittest.TestCase):
    def test_complete_log(self):
        data = log_bytes(
            record(0x1A, 1_000_000, 1.0, 2.0, 9.81),
            record(0x2B, 1_000_500, -1.5, 0.0, 9.5),
            record(0x3C, 1_010_000, 0.25, -0.5, 0.125),
        )
        log = ddl.parse(data)
        self.assertTrue(log.complete)
        self.assertEqual(log.warnings, [])
        self.assertEqual([r.sensor for r in log.records], ["accel_alpha", "accel_beta", "magn"])
        self.assertEqual(log.records[0].values, (1.0, 2.0, struct.unpack("<f", struct.pack("<f", 9.81))[0]))
        self.assertEqual(log.records[2].values, (0.25, -0.5, 0.125))
        self.assertAlmostEqual(log.records[1].time_s, 0.0005)
        self.assertAlmostEqual(log.records[2].time_s, 0.01)

    def test_range_records(self):
        nan = float("nan")
        data = log_bytes(
            record(0x4D, 1_000_000, 594.625, 8915.0, 4352.0),
            record(0x4D, 1_050_000, nan, 312.0, 65535.0),
        )
        log = ddl.parse(data)
        self.assertEqual(log.warnings, [])
        self.assertEqual([r.sensor for r in log.records], ["range", "range"])
        self.assertEqual(log.records[0].values, (594.625, 8915.0, 4352.0))
        self.assertTrue(ddl.math.isnan(log.records[1].values[0]))
        text = ddl.summary(log)
        self.assertIn("targets 50%, 595 to 595 mm", text)

    def test_empty_log(self):
        log = ddl.parse(log_bytes())
        self.assertTrue(log.complete)
        self.assertEqual(log.records, [])

    def test_bad_header(self):
        with self.assertRaises(ddl.DDLError):
            ddl.parse(b"XYZ\n" + record(0x1A, 0, 0.0, 0.0, 0.0))

    def test_missing_footer(self):
        log = ddl.parse(log_bytes(record(0x1A, 5, 1.0, 1.0, 1.0), footer=False))
        self.assertFalse(log.complete)
        self.assertEqual(len(log.records), 1)
        self.assertEqual(log.warnings, [])

    def test_truncated_last_record(self):
        data = log_bytes(record(0x1A, 5, 1.0, 1.0, 1.0), record(0x2B, 9, 2.0, 2.0, 2.0), footer=False)
        log = ddl.parse(data[:-7])
        self.assertFalse(log.complete)
        self.assertEqual(len(log.records), 1)
        self.assertEqual(log.trailing_bytes, 11)
        self.assertIn("truncated", log.warnings[0])

    def test_unwritten_flash_after_records(self):
        # FAT may leave erased (0xFF) or zeroed bytes after the last write.
        for filler in (b"\xff" * 32, b"\x00" * 32):
            log = ddl.parse(log_bytes(record(0x3C, 1, 0.1, 0.2, 0.3), footer=False) + filler)
            self.assertEqual(len(log.records), 1)
            self.assertIn("invalid record length", log.warnings[0])

    def test_record_starting_with_footer_byte_is_not_footer(self):
        # A length byte of 0x45 ('E') is invalid for this format anyway, but the
        # footer check must need all four bytes, not just the first.
        data = log_bytes(record(0x1A, 1, 0.0, 0.0, 0.0), footer=False) + b"EO"
        log = ddl.parse(data)
        self.assertFalse(log.complete)
        self.assertEqual(len(log.records), 1)

    def test_timestamp_wrap(self):
        near_end = 2**32 - 1_000
        log = ddl.parse(log_bytes(
            record(0x1A, near_end, 0.0, 0.0, 0.0),
            record(0x1A, 500, 0.0, 0.0, 0.0),  # counter wrapped
        ))
        self.assertAlmostEqual(log.records[1].time_s, 0.0015)

    def test_small_out_of_order_timestamps_are_not_a_wrap(self):
        log = ddl.parse(log_bytes(
            record(0x1A, 2_000, 0.0, 0.0, 0.0),
            record(0x2B, 1_900, 0.0, 0.0, 0.0),
        ))
        self.assertAlmostEqual(log.records[1].time_s, -0.0001)

    def test_unknown_sensor_and_short_record(self):
        # main.c's runtime_compute_thread writes 10-byte records (one float)
        # for unrecognised ids.
        log = ddl.parse(log_bytes(record(0x77, 3, 9.0)))
        self.assertEqual(log.records[0].sensor, "unknown_0x77")
        self.assertEqual(log.records[0].values, (9.0,))
        self.assertIn("unknown sensor id", log.warnings[0])

    def test_data_after_footer(self):
        log = ddl.parse(log_bytes(record(0x1A, 1, 0.0, 0.0, 0.0)) + b"junk")
        self.assertTrue(log.complete)
        self.assertIn("after EOF", log.warnings[0])


class OutputTests(unittest.TestCase):
    def setUp(self):
        self.data = log_bytes(
            record(0x1A, 0, 1.0, 2.0, 3.0),
            record(0x3C, 10_000, 0.5, 0.25, 0.125),
            record(0x1A, 20_000, 4.0, 5.0, 6.0),
            record(0x77, 30_000, 9.0),
        )

    def test_csv(self):
        out = io.StringIO()
        ddl.write_csv(ddl.parse(self.data).records, out)
        lines = out.getvalue().splitlines()
        self.assertEqual(lines[0], "time_s,timestamp_us,sensor,x,y,z")
        self.assertEqual(lines[1], "0.000000,0,accel_alpha,1,2,3")
        self.assertEqual(lines[2], "0.010000,10000,magn,0.5,0.25,0.125")
        self.assertEqual(lines[4], "0.030000,30000,unknown_0x77,9,,")

    def test_summary(self):
        text = ddl.summary(ddl.parse(self.data))
        self.assertIn("records:  4", text)
        self.assertIn("complete: yes", text)
        self.assertIn("accel_alpha", text)
        self.assertIn("50.0 Hz", text)

    def test_cli_split(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "latest.ddl"
            path.write_bytes(self.data)
            self.assertEqual(ddl.main([str(path), "--split"]), 0)
            alpha = (Path(d) / "latest_accel_alpha.csv").read_text().splitlines()
            magn = (Path(d) / "latest_magn.csv").read_text().splitlines()
            self.assertEqual(len(alpha), 3)
            self.assertEqual(len(magn), 2)

    def test_cli_bad_file(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "bad.ddl"
            path.write_bytes(b"nope")
            self.assertEqual(ddl.main([str(path)]), 1)


if __name__ == "__main__":
    unittest.main()
