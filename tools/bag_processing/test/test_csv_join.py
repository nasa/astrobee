#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Regression tests for timestamp joins of exported bag data."""

import csv
import importlib.util
import pathlib
import subprocess
import sys
import tempfile
import unittest


SCRIPT = pathlib.Path(__file__).resolve().parents[1] / "scripts" / "csv_join.py"
EPOCH = 1_700_000_000_000_000_000


@unittest.skipUnless(importlib.util.find_spec("pandas"), "csv_join requires pandas")
class CsvJoinTest(unittest.TestCase):
    def join(self, sensor, pose):
        with tempfile.TemporaryDirectory() as directory:
            directory = pathlib.Path(directory)
            inputs = [directory / "sensor.csv", directory / "pose.csv"]
            output = directory / "joined.csv"
            for path, rows in zip(inputs, [sensor, pose]):
                with path.open("w", newline="") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(["%time", "field.header.stamp", "field.value"])
                    for row_number, (stamp, value) in enumerate(rows):
                        writer.writerow([row_number, stamp, value])
            subprocess.run([sys.executable, SCRIPT, *inputs, output], check=True)
            with output.open(newline="") as stream:
                return list(csv.DictReader(stream))

    def test_joins_unsorted_rows_by_header_stamp(self):
        sensor = [
            (EPOCH + 6_000_000_001, "unmatched"),
            (EPOCH + 9_000_000_007, "late"),
            (EPOCH + 2_000_000_003, "early"),
        ]
        pose = [
            (EPOCH + 9_000_000_006, "late pose"),
            (EPOCH + 40_000_000_001, "unmatched pose"),
            (EPOCH + 2_000_000_007, "early pose"),
        ]

        rows = self.join(sensor, pose)

        self.assertEqual(
            [
                (
                    int(row["%time"]),
                    row["sensor__value"],
                    int(row["pose__header_stamp"]),
                    row["pose__value"],
                )
                for row in rows
            ],
            [
                (EPOCH + 2_000_000_003, "early", EPOCH + 2_000_000_007, "early pose"),
                (EPOCH + 9_000_000_007, "late", EPOCH + 9_000_000_006, "late pose"),
            ],
        )

    def test_one_second_tolerance_is_inclusive(self):
        pose_stamp = EPOCH + 7
        rows = self.join(
            [
                (pose_stamp + 1_000_000_000, "at tolerance"),
                (pose_stamp + 1_000_000_001, "outside tolerance"),
            ],
            [(pose_stamp, "pose")],
        )

        self.assertEqual([row["sensor__value"] for row in rows], ["at tolerance"])
        self.assertEqual(int(rows[0]["pose__header_stamp"]), pose_stamp)
