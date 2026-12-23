# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check phase accounting using collector captures without a simulation runtime."""

import json
import tempfile
import unittest
from pathlib import Path

from matrix import SEAL, SENSOR, STEP, _untimed, result_path, tabulate
from phases import FRAME_REGION, frame_samples, split_frames


class ReportingTests(unittest.TestCase):
    """Exercise measured-frame selection and stage-seal accounting."""

    def test_gap_breakdown(self) -> None:
        """Clip and union seal spans, and compute residuals before taking medians."""
        with tempfile.TemporaryDirectory() as directory:
            path = result_path(Path(directory), "imu", "physx")
            series = {}

            def record(name: str, start_ms: float, end_ms: float) -> None:
                """Append one synthetic duration sample to its collector series."""
                entry = series.setdefault(name, {"name": f"scope.{name}.duration_ms", "t": [], "v": []})
                entry["t"].append(end_ms / 1000)
                entry["v"].append(end_ms - start_ms)

            # The warmup has very different timing and must not affect the report.
            for i, (gap, seal) in enumerate(((50, 40), (2, 1), (10, 9), (10, 1))):
                base = i * 100
                record(FRAME_REGION, base, base + gap + 10)
                record(STEP, base, base + gap + 9)
                record("OvPhysxAdapter._doSimulate", base + gap, base + gap + 2)
                record("OvPhysxAdapter._doFetchResults", base + gap + 2, base + gap + 3)
                record("OvPhysxAdapter._doPublishTransformsAt.publish", base + gap + 3, base + gap + 4)
                record(SENSOR, base + gap + 6, base + gap + 7)
                record(SEAL, base, base + seal)
                # Overlap must not double-count the first seal.
                record(SEAL, base, base + seal / 2)
                # These spans cross the physics/sensor gap boundaries: only one ms belongs to that gap.
                record(SEAL, base + gap + 3.5, base + gap + 4.5)
                record(SEAL, base + gap + 5.5, base + gap + 6.5)
                record(SEAL, base + gap + 7, base + gap + 8)
            capture = path.with_name("collector.json")
            capture.write_text(json.dumps({"run": {"series": list(series.values())}}), encoding="utf-8")
            path.write_text(
                json.dumps(
                    {
                        "environment": {"collector": {"artifact": capture.name}},
                        "metrics": {"duration_ms": {"samples": [1, 1, 1]}},
                    }
                ),
                encoding="utf-8",
            )
            frames, _ = frame_samples(path, FRAME_REGION)
            self.assertEqual(len(frames), 3)
            self.assertAlmostEqual(frames[0][0], 0.1)
            values = _untimed(path, "physx")
            for actual, expected in zip(values, [10, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1], strict=True):
                self.assertAlmostEqual(actual, expected)
            # Median(gap - seals) is 1, not median(gap) - median(seals) = 9.
            self.assertAlmostEqual(values[6], 1)
            phases = path.with_name(f"{path.stem}.phases.json")
            phases.write_text(json.dumps(split_frames(path, FRAME_REGION)), encoding="utf-8")
            table = tabulate(path.parent, ("imu",), ("physx",))
            self.assertEqual(table.count("| - stage seals | 1.00 |"), 3)
            self.assertEqual(table.count("| - remaining overhead | 1.00 |"), 3)
            # Old captures without the new marker must not claim zero sealing time.
            del series[SEAL]
            capture.write_text(json.dumps({"run": {"series": list(series.values())}}), encoding="utf-8")
            self.assertEqual(_untimed(path, "physx")[5:], [None] * 6)
            table = tabulate(path.parent, ("imu",), ("physx",))
            self.assertEqual(table.count("| - stage seals | n/a |"), 3)


if __name__ == "__main__":
    unittest.main()
