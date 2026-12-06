"""Acoustic input, continuity, elapsed-time lifecycle and fusion admission.

All tests use synthetic observations and an in-memory bus; no native DDS.
"""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "dds_swarm_fusion"))
sys.path.insert(0, str(ROOT / "tools"))
from acoustic_tracking import AcousticBearingTracker, AcousticPolicy
from company_input_node import CompanyInputNode
from company_dds import Topics
from dds_tracking_node import TrackingDdsNode
from dds_frame import SensorStub, build_sensors_dyn
from fusion import Fusion, FusedTrack
from replay_radar_log import MemoryBus
from tracking import BearingTracker


def measurement(stamp, az=0, ident=7, confidence=.8, **kw):
    return dict(timestamp_ms=stamp, az=math.radians(az), raw_track_id=ident,
                confidence=confidence, cls="drone", cls_conf=confidence, **kw)


class TrackerTests(unittest.TestCase):
    def setUp(self):
        self.t = AcousticBearingTracker()

    def establish(self, **kw):
        for stamp in (1000, 1500, 2000):
            self.t.process([measurement(stamp, **kw)], stamp)
        return self.t.export()[0]

    def test_id_jump_retains_internal_id_with_geometry(self):
        row = self.establish()
        self.t.process([measurement(2500, az=2, ident=99)], 2500)
        new = self.t.export()[0]
        self.assertEqual(new["id"], row["id"])
        self.assertEqual(new["source_track_id"], row["id"])
        self.assertEqual(new["raw_track_id"], 99)
        self.assertTrue(new["fusion_eligible"])

    def test_same_raw_id_does_not_override_absolute_gate(self):
        old = self.establish()
        self.t.process([measurement(2500, az=40, sig_az=math.radians(30))], 2500)
        self.assertEqual(len(self.t.tracks), 2)
        self.assertFalse(self.t.export()[0]["fresh"])
        self.assertNotEqual(self.t.tracks[-1].id, old["id"])

    def test_adaptive_gate_accepts_noise_beyond_legacy_fixed_gate(self):
        self.establish()
        self.t.process([measurement(2500, az=5)], 2500)
        self.assertEqual(len(self.t.tracks), 1)
        self.assertTrue(self.t.export()[0]["fresh"])
        self.assertGreater(self.t.export()[0]["sig_az"], math.radians(3))

    def test_wrapped_azimuth_is_continuous(self):
        for stamp, az in ((1000, 179), (1500, -179), (2000, 180)):
            self.t.process([measurement(stamp, az)], stamp)
        self.assertEqual(len(self.t.export()), 1)

    def test_heartbeats_age_without_creating_hits_or_frame_based_deletion(self):
        row = self.establish()
        for stamp in range(2010, 6011, 10):
            self.t.process([], stamp)
        coast = self.t.export()[0]
        self.assertEqual(coast["id"], row["id"])
        self.assertEqual(coast["hits"], 3)
        self.assertEqual(coast["state"], "coasting")
        self.assertEqual(coast["acoustic_quality"]["recent_hits"], 0)
        self.assertFalse(coast["fresh"])
        self.assertFalse(coast["fusion_eligible"])
        self.t.process([], 7000)
        self.assertEqual(self.t.tracks, [])

    def test_long_gap_restarts_confirmation_and_id(self):
        old = self.establish()
        self.t.process([measurement(10000)], 10000)
        self.assertEqual(self.t.export(), [])
        self.assertNotEqual(self.t.tracks[0].id, old["id"])
        self.assertEqual(self.t.tracks[0].hits, 1)

    def test_duplicate_late_and_future_reports_do_not_refresh(self):
        self.establish()
        for now, stamp in ((2500, 2000), (2600, 1500), (2700, 2800), (2800, 1000)):
            self.t.process([measurement(stamp)], now)
        row = self.t.export()[0]
        self.assertEqual(row["hits"], 3)
        self.assertEqual(row["timestamp_ms"], 2000)
        self.assertFalse(row["fresh"])

    def test_same_timestamp_changed_id_does_not_duplicate_track(self):
        self.establish()
        self.t.process([measurement(2000, ident=99)], 2000)
        self.assertEqual(len(self.t.tracks), 1)
        self.assertEqual(self.t.tracks[0].hits, 3)

    def test_explained_losing_report_cannot_birth_a_duplicate(self):
        self.establish()
        self.t.process([measurement(2500, 0, 7), measurement(2500, 4, 99)], 2500)
        self.assertEqual(len(self.t.tracks), 1)
        self.assertEqual(self.t.tracks[0].raw_id, 7)

    def test_too_sparse_or_burst_reports_cannot_confirm(self):
        for stamps in ((1000, 4000, 7000, 10000), (1000, 1010, 1020, 1030)):
            self.setUp()
            for stamp in stamps:
                self.t.process([measurement(stamp)], stamp)
            self.assertEqual(self.t.export(), [])

    def test_low_score_maintains_direction_but_never_supports_fusion(self):
        for stamp in range(1000, 11000, 500):
            self.t.process([measurement(stamp, confidence=.2)], stamp)
        row = self.t.export()[0]
        self.assertEqual(row["state"], "degraded")
        self.assertFalse(row["fusion_eligible"])
        self.assertFalse(row["class_eligible"])
        self.assertIn("low_detection_confidence", row["acoustic_quality"]["reasons"])

    def test_detection_admission_is_not_class_evidence(self):
        row = self.establish(confidence=.4)
        self.assertTrue(row["fusion_eligible"])
        self.assertFalse(row["class_eligible"])
        for stamp in (2500, 3000):
            self.t.process([measurement(stamp)], stamp)
            self.assertFalse(self.t.export()[0]["class_eligible"])
        self.t.process([measurement(3500)], 3500)
        self.assertTrue(self.t.export()[0]["class_eligible"])
        self.t.process([measurement(4000, confidence=.1)], 4000)
        self.assertFalse(self.t.export()[0]["fusion_eligible"])

    def test_missing_score_is_not_confident(self):
        for stamp in (1000, 1500, 2000, 2500):
            self.t.process([dict(az=0, timestamp_ms=stamp)], stamp)
        self.assertFalse(self.t.export()[0]["fusion_eligible"])

    def test_ambiguous_two_tracks_one_report_does_not_steal_or_birth(self):
        for stamp in (1000, 1500, 2000):
            self.t.process([measurement(stamp, -5, 1), measurement(stamp, 5, 2)], stamp)
        self.assertEqual(len(self.t.export()), 2)
        self.t.process([measurement(2500, 0, 3)], 2500)
        self.assertEqual(len(self.t.tracks), 2)
        self.assertTrue(all(not r["fresh"] for r in self.t.export()))
        self.assertEqual(self.t.counters["ambiguous"], 1)

    def test_one_track_two_similar_reports_does_not_duplicate_birth(self):
        self.establish()
        self.t.process([measurement(2500, -1, 8), measurement(2500, 1, 9)], 2500)
        self.assertEqual(len(self.t.tracks), 1)
        self.assertFalse(self.t.export()[0]["fresh"])

    def test_bad_elevation_degrades_to_azimuth_not_stale_elevation(self):
        self.establish(el=math.radians(-10))
        self.t.process([measurement(2500, el=math.radians(120))], 2500)
        self.assertIsNone(self.t.export()[0]["el"])
        self.assertTrue(self.t.export()[0]["fusion_eligible"])

    def test_invalid_azimuth_empty_point_and_faulted_angle_cannot_birth(self):
        for m in (measurement(1000, az=math.nan), measurement(1000, point_count=0),
                  measurement(1000, angle_valid=False), measurement(math.nan)):
            self.t.process([m], 1000)
        self.assertEqual(self.t.tracks, [])

    def test_prediction_independent_of_other_sensor_packet_rate(self):
        other = AcousticBearingTracker()
        for stamp, angle in ((1000, 0), (2000, 2), (3000, 4), (4500, 7)):
            if other.now:
                for heartbeat in range(round(other.now*1000)+100, stamp, 100):
                    other.process([], heartbeat)
            for tracker in (self.t, other):
                tracker.process([measurement(stamp, az=angle)], stamp)
        self.assertAlmostEqual(self.t.tracks[0].az, other.tracks[0].az)
        self.assertAlmostEqual(self.t.tracks[0].rate, other.tracks[0].rate)

    def test_policy_validation(self):
        for kw in (dict(coast_seconds=0), dict(confirm_hits=1), dict(confirm_hits=3.5),
                   dict(min_gate_deg=10), dict(max_gate_deg=math.nan),
                   dict(min_detection_confidence=1.5), dict(coast_seconds="5")):
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                AcousticPolicy(**kw)


class InputTests(unittest.TestCase):
    def setUp(self):
        self.bus = MemoryBus()
        self.node = CompanyInputNode(ROOT / "anti-drone-pkg/config/scenarios/multi_target.yaml", bus=self.bus)
        self.log = patch("company_input_node.LOG")
        self.log.start()
        self.addCleanup(self.log.stop)

    def obj(self, **kw):
        values = dict(device_id=4201, target_id=9, point_count=1, timestamp_ms=1000,
                      target_yaw_deg=0., target_pitch_deg=120., target_type=1, confidence=80,
                      device_lng_deg=0., device_lat_deg=0., device_alt_m=0.)
        values.update(kw)
        return SimpleNamespace(**values)

    def test_protocol_class_and_north_clockwise_conversion(self):
        for raw, enu in ((0, 90), (90, 0), (180, -90), (270, -180)):
            _, m = self.node._acoustic(self.obj(target_yaw_deg=raw))
            self.assertAlmostEqual(math.degrees(m["az"]), enu)
            self.assertEqual(m["cls"], "drone")
            self.assertEqual(m["confidence"], .8)
            self.assertIsNone(m["el"])
            self.assertEqual(m["raw_track_id"], 9)
        _, m = self.node._acoustic(self.obj(target_type=0))
        self.assertEqual(m["cls"], "bird")

    def test_device_calibration_is_explicit_and_independent(self):
        self.node.config.acoustic.devices = SimpleNamespace(**{"4201": SimpleNamespace(
            processing=SimpleNamespace(calibration=SimpleNamespace(
                azimuth_offset_deg=10., elevation_enabled=True)))})
        _, a = self.node._acoustic(self.obj(target_pitch_deg=-10))
        _, b = self.node._acoustic(self.obj(device_id=4202, target_pitch_deg=-10))
        self.assertAlmostEqual(math.degrees(a["az"]), 80)
        self.assertAlmostEqual(math.degrees(a["el"]), -10)
        self.assertAlmostEqual(math.degrees(b["az"]), 90)
        self.assertIsNone(b["el"])

    def test_acoustic_heartbeat_enabled_without_radar_device_mode(self):
        self.node.ingest(0x1D01, 1000, self.obj())
        self.node.flush_due(force=True)
        now = self.node._last_source_monotonic + 6
        with patch("company_input_node.time.monotonic", return_value=now):
            self.node.emit_idle_frame()
        frame = self.bus.messages[Topics.RAW_MEASUREMENTS.name]
        self.assertTrue(frame["heartbeat"])
        self.assertEqual(frame["updated_sensors"], [])

    def test_invalid_direction_remains_diagnostic_and_does_not_crash_display(self):
        for az in (math.nan, math.inf, -1, 655.35):
            sid, m = self.node._acoustic(self.obj(target_yaw_deg=az))
            display = build_sensors_dyn(self.node.sensors_info, {sid: dict(meas=[m])})
            self.assertFalse(m["angle_valid"])
            self.assertEqual(display[sid]["meas"], [])

    def test_simulator_single_and_batch_use_same_wire_convention(self):
        spec = importlib.util.spec_from_file_location("acoustic_test_bridge", ROOT / "anti-drone-pkg/src/bus/proto_bridge.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        bridge = object.__new__(module.ProtoBridge)
        bridge._pack_enu = lambda *args: (0, 0, 0)
        bridge._lib = Mock()
        bridge._lib.ad_proto_send_acoustic.return_value = 0
        bridge._lib.ad_proto_send_acoustic_batch.return_value = 0
        det = dict(track_id=1, azimuth=-30., elevation=10., confidence=0.)
        bridge.send_acoustic(104, 1., det, [0, 0, 0])
        args = bridge._lib.ad_proto_send_acoustic.call_args.args
        self.assertEqual(args[9:12], (12000, 1, 0))
        bridge.send_acoustic_batch(104, 1., [det], [0, 0, 0])
        row = bridge._lib.ad_proto_send_acoustic_batch.call_args.args[2][0]
        self.assertEqual((row.target_yaw, row.target_type, row.confidence), (12000, 1, 0))


class PipelineTests(unittest.TestCase):
    def test_acoustic_ages_on_other_sensor_frames_without_affecting_rf_tracker(self):
        bus = MemoryBus()
        node = TrackingDdsNode(bus)
        sensors = {"acoustic_1": dict(kind="acoustic", pos=[0, 0, 0]),
                   "rf_df_1": dict(kind="rf_df", pos=[0, 0, 0])}
        frames = []
        for tick, stamp in enumerate((1000, 1500, 2000, 2500, 8000), 1):
            is_acoustic = stamp <= 2000
            node.process_raw(dict(tick=tick, source_timestamp_ms=stamp, sensors=sensors,
                updated_sensors=["acoustic_1"] if is_acoustic else ["rf_df_1"],
                measurements={"acoustic_1": dict(meas=[measurement(stamp)])}))
            frames.append(bus.messages[Topics.SENSOR_TRACKS.name])
        self.assertIsInstance(node.bearing_trks["acoustic_1"], AcousticBearingTracker)
        self.assertIsInstance(node.bearing_trks["rf_df_1"], BearingTracker)
        self.assertEqual(node.bearing_trks["acoustic_1"].tracks, [])
        self.assertEqual(frames[3]["bearing_tracks"]["acoustic_1"][0]["hits"], 3)
        self.assertFalse(frames[3]["bearing_tracks"]["acoustic_1"][0]["fresh"])

    def test_station_gps_jitter_does_not_restart_direction_confirmation(self):
        node = TrackingDdsNode(MemoryBus())
        for tick in (1, 2, 3):
            stamp = tick * 500
            node.process_raw(dict(tick=tick, source_timestamp_ms=stamp,
                sensors={"acoustic_1": dict(kind="acoustic", pos=[tick*.1, 0, 0])},
                measurements={"acoustic_1": dict(meas=[measurement(stamp)])}))
        self.assertEqual(len(node.bearing_trks["acoustic_1"].export()), 1)

    def test_policy_update_resets_tracker_even_when_input_dict_is_reused(self):
        node = TrackingDdsNode(MemoryBus())
        info = {"acoustic_1": dict(kind="acoustic", pos=[0, 0, 0])}
        node.sync_trackers(info)
        old = node.bearing_trks["acoustic_1"]
        info["acoustic_1"]["acoustic_tracker"] = dict(confirm_hits=4)
        node.sync_trackers(info)
        self.assertIsNot(node.bearing_trks["acoustic_1"], old)
        self.assertEqual(node.bearing_trks["acoustic_1"].policy.confirm_hits, 4)


class FusionAdmissionTests(unittest.TestCase):
    def setUp(self):
        self.sid = "acoustic_1"
        self.f = Fusion({self.sid: SensorStub(self.sid, "acoustic", np.zeros(3),
                                             sig_az=math.radians(3))}, .5)
        self.f.tracks = [self.target(0)]

    def target(self, angle):
        a = math.radians(angle)
        return FusedTrack([1000*math.cos(a), 1000*math.sin(a), 0., 0.], np.eye(4), .5, "radar")

    def row(self, **kw):
        values = dict(id=7, source_track_id=7, raw_track_id=90, az=0., sig_az=math.radians(3),
                      cls="drone", cls_conf=.8, fresh=True, timestamp_ms=1000,
                      fusion_eligible=True, class_eligible=True)
        values.update(kw)
        return values

    def test_low_quality_does_not_touch_class_or_triangulation_pool(self):
        remaining = self.f._bearing_step({self.sid: [self.row(fusion_eligible=False)]})
        target = self.f.tracks[0]
        self.assertNotIn(self.sid, target.sources_seen)
        self.assertEqual(target.class_updates, 0)
        self.assertEqual(remaining[self.sid], [])

    def test_direction_can_support_geometry_without_classifying(self):
        self.f._bearing_step({self.sid: [self.row(class_eligible=False)]})
        target = self.f.tracks[0]
        self.assertEqual(target.source_bindings[self.sid], 7)
        self.assertEqual(target.class_updates, 0)

    def test_same_bearing_multiple_targets_no_arbitrary_match_or_birth(self):
        self.f.tracks.append(self.target(5))
        remaining = self.f._bearing_step({self.sid: [self.row()]})
        self.assertEqual(remaining[self.sid], [])
        self.assertTrue(all(not t.source_bindings and not t.class_updates for t in self.f.tracks))
        self.assertEqual(self.f.geometry_events[-1]["reason"], "acoustic_association_ambiguous")

    def test_internal_track_cannot_steal_a_second_fused_target(self):
        self.f._bearing_step({self.sid: [self.row()]})
        original = self.f.tracks[0]
        self.f.tracks.append(self.target(15))
        remaining = self.f._bearing_step({self.sid: [self.row(az=math.radians(15), timestamp_ms=1500)]})
        self.assertEqual(original.source_bindings[self.sid], 7)
        self.assertNotIn(self.sid, self.f.tracks[1].source_bindings)
        self.assertEqual(self.f.tracks[1].class_updates, 0)
        self.assertEqual(remaining[self.sid], [])
        self.assertEqual(self.f.geometry_events[-1]["reason"], "acoustic_owner_conflict")

    def test_two_acoustic_reports_one_fused_target_is_ambiguous(self):
        remaining = self.f._bearing_step({self.sid: [self.row(), self.row(id=8, source_track_id=8)]})
        self.assertEqual(remaining[self.sid], [])
        self.assertEqual(self.f.tracks[0].class_updates, 0)

    def test_scatter_increases_triangulation_uncertainty_without_adding_class(self):
        second = "acoustic_2"
        self.f.add_sensor(second, [1000., 0., 0.], "acoustic")
        self.f.tracks = []
        bearings = {self.sid: [self.row(az=math.pi/4, class_eligible=False)],
                    second: [self.row(id=8, source_track_id=8, az=3*math.pi/4, class_eligible=False)]}
        self.f._triangulate_birth(bearings)
        before = np.trace(self.f._pending[0]["cov"])
        self.assertIsNone(self.f._pending[0]["cls"])
        self.f._pending = []
        for rows in bearings.values():
            rows[0]["sig_az"] = math.radians(6)
        self.f._triangulate_birth(bearings)
        self.assertGreater(np.trace(self.f._pending[0]["cov"]), before)

    def test_large_sigma_does_not_bypass_fusion_absolute_cap(self):
        self.f._bearing_step({self.sid: [self.row(az=math.radians(20), sig_az=math.radians(30))]})
        self.assertNotIn(self.sid, self.f.tracks[0].source_bindings)


if __name__ == "__main__":
    unittest.main()
