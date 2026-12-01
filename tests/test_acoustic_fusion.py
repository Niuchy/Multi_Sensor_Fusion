from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "dds_swarm_fusion"))

from company_input_node import (  # noqa: E402
    acoustic_azimuth_to_enu,
    acoustic_class_for,
)
from fusion import FusedTrack, Fusion  # noqa: E402
from tracking import AcousticBearingTracker, BearingTracker  # noqa: E402


def make_fusion():
    sensors = {
        "radar_1": SimpleNamespace(
            pos=[0.0, 0.0, 0.0],
            kind="radar",
            sig_az=np.deg2rad(0.3),
            station_known=True,
        ),
        "acoustic_1": SimpleNamespace(
            pos=[0.0, 0.0, 2.0],
            kind="acoustic",
            sig_az=np.deg2rad(3.0),
            station_known=True,
        ),
    }
    return Fusion(sensors, 0.5)


class AcousticInputTests(unittest.TestCase):
    def test_north_clockwise_to_enu(self):
        self.assertAlmostEqual(acoustic_azimuth_to_enu(0.0), math.pi / 2)
        self.assertAlmostEqual(acoustic_azimuth_to_enu(90.0), 0.0)
        self.assertAlmostEqual(acoustic_azimuth_to_enu(180.0), -math.pi / 2)
        self.assertAlmostEqual(
            acoustic_azimuth_to_enu(80.0, offset_deg=10.0),
            0.0,
        )

    def test_acoustic_class_mapping_matches_protocol(self):
        expected = [
            "bird",
            "drone",
            "large_target",
            "unknown",
            "vehicle",
            "person",
            "other",
        ]
        self.assertEqual(
            [acoustic_class_for(value) for value in range(7)],
            expected,
        )


class AcousticTrackerTests(unittest.TestCase):
    @staticmethod
    def measurement(
        timestamp_ms,
        confidence=0.8,
        az_deg=10.0,
        raw_id=1,
    ):
        return {
            "az": np.deg2rad(az_deg),
            "el": 0.0,
            "sig_az": np.deg2rad(3.0),
            "confidence": confidence,
            "cls_conf": confidence,
            "point_count": 1,
            "raw_track_id": raw_id,
            "timestamp_ms": timestamp_ms,
        }

    def test_three_hits_in_four_seconds_confirm(self):
        tracker = AcousticBearingTracker(0.5)
        for timestamp_ms in (1000, 2500):
            tracker.process([self.measurement(timestamp_ms)])
            self.assertFalse(tracker.tracks[0].confirmed)
        tracker.process([self.measurement(4000)])
        self.assertTrue(tracker.tracks[0].confirmed)

    def test_low_confidence_requires_extra_hit(self):
        tracker = AcousticBearingTracker(0.5)
        for timestamp_ms in (1000, 2000, 3000):
            tracker.process(
                [self.measurement(timestamp_ms, confidence=0.2)]
            )
        self.assertFalse(tracker.tracks[0].confirmed)
        tracker.process([self.measurement(4000, confidence=0.2)])
        self.assertTrue(tracker.tracks[0].confirmed)

    def test_raw_id_change_does_not_split_smooth_track(self):
        tracker = AcousticBearingTracker(0.5)
        tracker.process([self.measurement(1000, raw_id=10)])
        tracker.process(
            [self.measurement(2000, az_deg=10.2, raw_id=11)]
        )
        self.assertEqual(len(tracker.tracks), 1)
        self.assertEqual(tracker.tracks[0].extra["raw_track_id"], 11)
        self.assertEqual(tracker.tracks[0].raw_track_ids, [10, 11])

    def test_invalid_point_count_is_rejected(self):
        tracker = AcousticBearingTracker(0.5)
        row = self.measurement(1000)
        row["point_count"] = 0
        tracker.process([row])
        self.assertFalse(tracker.tracks)
        self.assertEqual(tracker.rejected["invalid_point_count"], 1)

    def test_generic_bearing_confirmation_is_unchanged(self):
        tracker = BearingTracker(0.5)
        for timestamp_ms in (1000, 2000, 3000):
            tracker.process([self.measurement(timestamp_ms)])
        self.assertTrue(tracker.tracks[0].confirmed)


class AcousticFusionTests(unittest.TestCase):
    def test_acoustic_residual_cap_accepts_six_degrees(self):
        fusion = make_fusion()
        track = FusedTrack(
            [1000.0, 0.0, 0.0, 0.0],
            np.diag([1.0, 1.0, 4.0, 4.0]),
            0.5,
            "radar",
            alt=80.0,
        )
        fusion.tracks = [track]
        fusion.tick = 10.0
        fusion._bearing_step(
            {
                "acoustic_1": [
                    {
                        "id": 1,
                        "az": np.deg2rad(6.0),
                        "sig_az": np.deg2rad(3.0),
                        "fresh": True,
                        "acoustic_quality_score": 0.8,
                    }
                ]
            }
        )
        self.assertIn("acoustic_1", track.assoc)

    def test_acoustic_residual_cap_rejects_nine_degrees(self):
        fusion = make_fusion()
        track = FusedTrack(
            [1000.0, 0.0, 0.0, 0.0],
            np.diag([1.0, 1.0, 4.0, 4.0]),
            0.5,
            "radar",
            alt=80.0,
        )
        fusion.tracks = [track]
        fusion.tick = 10.0
        fusion._bearing_step(
            {
                "acoustic_1": [
                    {
                        "id": 1,
                        "az": np.deg2rad(9.0),
                        "sig_az": np.deg2rad(3.0),
                        "fresh": True,
                    }
                ]
            }
        )
        self.assertNotIn("acoustic_1", track.assoc)


if __name__ == "__main__":
    unittest.main(verbosity=2)
