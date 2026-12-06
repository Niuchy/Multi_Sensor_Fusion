"""Stable EO identity, cross-ID quality and fusion regressions. No native DDS."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "dds_swarm_fusion"))
sys.path.insert(0, str(ROOT / "tools"))
from eo_tracking import EOTracker, EOTrackingPolicy
from eo_observations import EOObservations
from company_protocol import Wgs84Enu
from company_input_node import CompanyInputNode
from company_dds import Topics
from dds_tracking_node import TrackingDdsNode
from dds_fusion_node import FusionDdsNode
from dds_frame import SensorStub
from fusion import Fusion, FusedTrack
from replay_radar_log import MemoryBus
from test_eo_fusion import obj


def report(stamp, raw=7, mode="position", xy=(500., 500.), **kw):
    x, y = xy
    m = dict(timestamp_ms=stamp, track_id=raw, raw_track_id=raw, source_track_id=raw,
             mode=mode, fresh=True, position_valid=mode == "position", range_valid=mode == "ranged",
             angle_valid=True, az=math.atan2(y, x), el=0., elevation_valid=True,
             sig_az=math.radians(1), sig_el=math.radians(1), sig_r=5., position_sigma_m=5.,
             station_enu=[0., 0., 0.], station_known=True, cls="drone", cls_conf=.9,
             quality_reasons=[], eo_quality_policy=dict(max_unchanged_s=3.5,
                 min_update_interval_ms=100, max_position_speed_mps=120.))
    if mode == "position":
        m.update(x=x, y=y, z=None)
    elif mode == "ranged":
        m.update(r=math.hypot(x, y), raw_range_m=math.hypot(x, y))
    m.update(kw)
    return m


class ContinuityTests(unittest.TestCase):
    def setUp(self):
        self.t = EOTracker()

    def send(self, stamp, **kw):
        self.t.process([report(stamp, **kw)], stamp)
        return self.t.export()

    def establish(self, **kw):
        for stamp in (1000, 1200, 1400):
            rows = self.send(stamp, **kw)
        self.assertEqual(len(rows), 1)
        return rows[0]

    def test_position_id_change_requires_two_reports_and_keeps_identity(self):
        old = self.establish()
        rows = self.send(1600, raw=92, xy=(501, 500))
        self.assertEqual(len(self.t.entries), 1)
        self.assertFalse(rows[0]["fresh"])
        self.assertEqual(rows[0]["hits"], 3)
        row = self.send(1800, raw=92, xy=(502, 500))[0]
        self.assertEqual(row["id"], old["id"])
        self.assertEqual(row["source_track_id"], old["id"])
        self.assertEqual(row["raw_track_id"], 92)
        self.assertEqual(row["x"], 502)  # no second filtering of the device coordinate
        self.assertEqual(row["timestamp_ms"], 1800)
        self.assertEqual(row["hits"], 4)  # pending report never became class/position evidence

    def test_bearing_id_change_needs_three_reports(self):
        old = self.establish(mode="bearing")
        for stamp in (1600, 1800):
            self.assertFalse(self.send(stamp, raw=92, mode="bearing")[0]["fresh"])
        row = self.send(2000, raw=92, mode="bearing")[0]
        self.assertTrue(row["fresh"])
        self.assertEqual(row["id"], old["id"])
        self.assertNotIn("r", row)
        self.assertNotIn("x", row)

    def test_range_id_change_uses_range_and_direction(self):
        old = self.establish(mode="ranged")
        self.send(1600, raw=92, mode="ranged", xy=(501, 500))
        row = self.send(1800, raw=92, mode="ranged", xy=(502, 500))[0]
        self.assertEqual(row["id"], old["id"])
        self.assertAlmostEqual(row["r"], math.hypot(502, 500))

    def test_same_raw_id_cannot_override_geometry_and_can_be_reused(self):
        old = self.establish(angle_valid=False)
        for stamp in (1600, 1800, 2000):
            rows = self.send(stamp, xy=(2000, 2000), angle_valid=False)
        fresh = [r for r in rows if r["fresh"]]
        self.assertEqual(len(fresh), 1)
        self.assertNotEqual(fresh[0]["id"], old["id"])
        self.assertTrue(any(r["id"] == old["id"] and not r["fresh"] for r in rows))

    def test_long_gap_starts_new_confirmation_even_if_raw_id_same(self):
        old = self.establish()
        for stamp in (6000, 6200, 6400):
            rows = self.send(stamp)
        fresh = [r for r in rows if r["fresh"]]
        self.assertEqual(len(fresh), 1)
        self.assertNotEqual(fresh[0]["id"], old["id"])

    def test_expiration_uses_seconds_and_heartbeats_never_add_hits(self):
        old = self.establish()
        for stamp in range(1500, 13400, 100):
            self.t.process([], stamp)
        row = self.t.export()[0]
        self.assertEqual(row["hits"], old["hits"])
        self.assertFalse(row["fresh"])
        self.t.process([], 13400)
        self.assertEqual(self.t.export(), [])
        self.assertEqual(self.t.entries, {})

    def test_duplicate_late_future_and_invalid_state_do_not_refresh(self):
        self.establish()
        for m in (report(1400), report(1000), report(3000), report(1600, fault_status=1),
                  report(1600, track_status=2), report(1600, fresh=False)):
            self.t.process([m], 1600)
        row = self.t.export()[0]
        self.assertFalse(row["fresh"])
        self.assertEqual(row["hits"], 3)
        self.assertEqual(row["timestamp_ms"], 1400)

    def test_same_time_different_raw_id_is_not_second_measurement_or_birth(self):
        self.establish()
        self.send(1400, raw=92)
        self.assertEqual(len(self.t.entries), 1)
        self.assertFalse(self.t.export()[0]["fresh"])
        self.assertEqual(self.t.export()[0]["hits"], 3)

    def test_nonfinite_geometry_never_enters_fusion(self):
        for bad in (dict(x=math.nan, angle_valid=False), dict(az=math.inf, position_valid=False),
                    dict(mode="ranged", r=math.nan, angle_valid=False)):
            self.t.process([report(1000, **bad)], 1000)
        self.assertEqual(self.t.entries, {})

    def test_valid_altitude_separates_same_horizontal_position(self):
        old = self.establish(z=10., altitude_sigma_m=1.)
        for stamp in (1600, 1800, 2000):
            rows = self.send(stamp, raw=92, z=150., altitude_sigma_m=1.)
        fresh = [r for r in rows if r["fresh"]]
        self.assertEqual(len(fresh), 1)
        self.assertNotEqual(fresh[0]["id"], old["id"])

    def test_same_timestamp_distinct_altitudes_are_not_duplicate_packets(self):
        self.send(1000, z=10., altitude_sigma_m=1.)
        self.send(1000, raw=92, z=150., altitude_sigma_m=1.)
        self.assertEqual(len(self.t.entries), 2)

    def test_retired_id_reappearance_does_not_undo_handover(self):
        old = self.establish()
        self.send(1600, raw=92)
        self.send(1800, raw=92)
        row = self.send(2000, raw=7)[0]
        self.assertEqual(row["id"], old["id"])
        self.assertEqual(row["raw_track_id"], 92)
        self.assertFalse(row["fresh"])
        self.assertEqual(len(self.t.entries), 1)

    def test_crossing_near_tie_does_not_borrow_identity_or_spawn_ghost(self):
        for stamp in (1000, 1200, 1400):
            self.t.process([report(stamp, 1, xy=(500, -5)), report(stamp, 2, xy=(500, 5))], stamp)
        ids = {r["id"] for r in self.t.export()}
        self.assertEqual(len(ids), 2)
        self.t.process([report(1600, 99, xy=(500, 0))], 1600)
        self.assertEqual({r["id"] for r in self.t.export()}, ids)
        self.assertTrue(all(not r["fresh"] for r in self.t.export()))
        self.assertEqual(len(self.t.entries), 2)

    def test_two_nearby_new_ids_one_track_does_not_merge_or_duplicate(self):
        self.establish()
        self.t.process([report(1600, 90, xy=(501, 500)), report(1600, 91, xy=(499, 500))], 1600)
        self.assertEqual(len(self.t.entries), 1)
        self.assertFalse(self.t.export()[0]["fresh"])

    def test_old_id_updates_cancel_competing_pending_relink(self):
        self.establish()
        self.send(1600, raw=92)
        self.send(1800, raw=7)
        row = self.send(2000, raw=92)[0]
        self.assertFalse(row["fresh"])
        self.assertEqual(row["raw_track_id"], 7)
        self.assertEqual(self.t.pending[92]["hits"], 1)

    def test_position_bearing_position_with_id_change_keeps_track(self):
        old = self.establish()
        for stamp in (1600, 1800, 2000):
            row = self.send(stamp, raw=92, mode="bearing")[0]
        self.assertEqual(row["id"], old["id"])
        self.assertEqual(row["mode"], "bearing")
        self.assertNotIn("x", row)
        self.assertEqual(row["last_position_ms"], 1400)
        row = self.send(2200, raw=92, xy=(501, 500))[0]
        self.assertEqual(row["id"], old["id"])
        self.assertEqual(row["mode"], "position")

    def test_recent_direction_and_position_uncertainty_survive_range_loss(self):
        old = self.establish(xy=(514, 408), az=math.radians(37.7), position_sigma_m=15.,
                             sig_az=math.radians(.3))
        for stamp in (1600, 1800, 2000, 2200):
            row = self.send(stamp, mode="bearing", az=math.radians(37.64),
                            sig_az=math.radians(.3))[0]
            self.assertTrue(row["fresh"])
            self.assertEqual(row["id"], old["id"])
        row = self.send(2400, xy=(512, 406), az=math.radians(37.64), position_sigma_m=15.,
                        sig_az=math.radians(.3))[0]
        self.assertEqual(row["id"], old["id"])
        self.assertEqual(len(self.t.entries), 1)

    def test_new_raw_id_cannot_reset_coordinate_freeze_history(self):
        old = self.establish()
        for stamp in (2000, 3000, 4000):
            self.send(stamp)
        self.send(4500, raw=92)
        row = self.send(4700, raw=92)[0]
        self.assertEqual(row["id"], old["id"])
        self.assertEqual(row["mode"], "bearing")
        self.assertFalse(row["position_valid"])
        self.assertEqual(row["last_position_ms"], 4000)
        self.assertIn("stable_position_unchanged_unverified", row["quality_reasons"])

    def test_new_raw_id_cannot_refresh_frozen_laser_distance(self):
        old = self.establish(mode="ranged")
        for stamp in (2000, 3000, 4000):
            self.send(stamp, mode="ranged")
        self.send(4500, raw=92, mode="ranged")
        row = self.send(4700, raw=92, mode="ranged")[0]
        self.assertEqual(row["id"], old["id"])
        self.assertEqual(row["mode"], "bearing")
        self.assertNotIn("r", row)
        self.assertEqual(row["last_range_ms"], 4000)

    def test_bad_new_coordinate_with_consistent_angle_falls_back_to_direction(self):
        old = self.establish()
        for stamp in (1600, 1800, 2000):
            row = self.send(stamp, raw=92, xy=(2000, 2000))[0]
        self.assertEqual(row["id"], old["id"])
        self.assertEqual(row["mode"], "bearing")
        self.assertEqual(row["last_position_ms"], 1400)
        self.assertIn("stable_position_jump", row["quality_reasons"])
        self.assertFalse(row["class_eligible"])

    def test_projection_uses_current_device_site_without_resetting_identity(self):
        old = self.establish()
        row = self.send(1600, mode="bearing", station_enu=[5, 0, 0], az=math.atan2(500, 495))[0]
        self.assertEqual(row["id"], old["id"])
        self.assertTrue(row["fresh"])

    def test_angular_wrap_does_not_break_track(self):
        for stamp, angle in ((1000, 179), (1200, -179.5), (1400, -179)):
            self.send(stamp, mode="bearing", az=math.radians(angle))
        self.assertEqual(len(self.t.export()), 1)

    def test_rate_limiting_is_shared_across_raw_ids(self):
        self.establish()
        self.send(1410, raw=92)
        self.send(1420, raw=92)
        self.assertFalse(self.t.export()[0]["fresh"])
        self.assertEqual(self.t.export()[0]["hits"], 3)


class ConfigurationTests(unittest.TestCase):
    def test_policy_rejects_invalid_settings(self):
        for settings in (dict(timeout_s=0), dict(relink_hits=1), dict(bearing_relink_hits=1),
                         dict(max_angle_gate_deg=math.nan), dict(relink_window_s=20),
                         dict(ambiguity_margin=.01), dict(confirm_hits=2.5)):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                EOTrackingPolicy(**settings)

    def test_partial_device_override_keeps_default_tracker_policy(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"eo.yaml"
            path.write_text(yaml.safe_dump(dict(defaults=dict(tracker=dict(relink_hits=3)),
                devices={"201": dict(tracker=dict(max_angle_gate_deg=2))})))
            q = EOObservations(Wgs84Enu([120, 30, 0]), ROOT, path)
            self.assertEqual(q.profile(201)["tracker"], dict(relink_hits=3, max_angle_gate_deg=2))
            self.assertEqual(q.profile(202)["tracker"], dict(relink_hits=3))


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.bus = MemoryBus()
        self.input = CompanyInputNode(ROOT/"anti-drone-pkg/config/scenarios/multi_target.yaml",
                                      bus=self.bus, radar_input_mode="device_tracks")
        self.input.eo_observations.defaults.update(station_enu=[0, 0, 0], angles_calibrated=True)
        self.tracker = TrackingDdsNode(self.bus)
        self.fuser = FusionDdsNode(self.bus)
        self.log = patch("company_input_node.LOG")
        self.log.start()
        self.addCleanup(self.log.stop)

    def send(self, stamp, raw=7, mode="position", device=201):
        x, y = 500+(stamp-1000)*.002, 500
        lng = self.input.origin[0]+x/self.input.converter.meters_per_deg_lng
        lat = self.input.origin[1]+y/self.input.converter.METERS_PER_DEG_LAT
        coords = dict(target_lng_deg=lng, target_lat_deg=lat) if mode == "position" else {}
        self.input.ingest(0x1C01, stamp, obj(stamp, target_id=raw, device_id=device,
            target_azimuth_deg=90-math.degrees(math.atan2(y, x)), **coords))
        self.input.flush_due(force=True)
        self.tracker.process_raw(self.bus.messages[Topics.RAW_MEASUREMENTS.name])
        self.fuser.process_tracks(self.bus.messages[Topics.SENSOR_TRACKS.name])
        return self.bus.messages[Topics.FUSED_TRACKS.name]["external_tracks"]

    def test_raw_id_jump_keeps_fused_id_and_does_not_double_count_pending(self):
        for stamp in (1000, 1200, 1400):
            rows = self.send(stamp)
        original = rows[0]
        class_updates = self.fuser.fusion.tracks[0].class_updates
        pending = self.send(1600, 92)
        self.assertEqual(pending[0]["position_update_count"], original["position_update_count"])
        self.assertEqual(self.fuser.fusion.tracks[0].class_updates, class_updates)
        after = self.send(1800, 92)
        self.assertEqual(len(after), 1)
        self.assertEqual(after[0]["id"], original["id"])
        self.assertEqual(after[0]["source_bindings"], original["source_bindings"])
        self.assertEqual(after[0]["position_update_count"], original["position_update_count"]+1)
        local = self.bus.messages[Topics.SENSOR_TRACKS.name]["bearing_tracks"]["eo_201"][0]
        self.assertEqual(local["raw_track_id"], 92)

    def test_same_raw_ids_from_two_devices_have_separate_local_identity(self):
        for stamp in (1000, 1200, 1400):
            self.send(stamp, device=201)
            self.send(stamp, device=202)
        rows = self.bus.messages[Topics.SENSOR_TRACKS.name]["bearing_tracks"]
        self.assertNotEqual(rows["eo_201"][0]["id"], rows["eo_202"][0]["id"])
        self.assertEqual(rows["eo_201"][0]["raw_track_id"], rows["eo_202"][0]["raw_track_id"])

    def test_only_eo_input_still_emits_expiration_heartbeat(self):
        self.input.radar_input_mode = "measurements"
        self.send(1000)
        now = self.input._last_source_monotonic+14
        with patch("company_input_node.time.monotonic", return_value=now):
            self.input.emit_idle_frame()
        frame = self.bus.messages[Topics.RAW_MEASUREMENTS.name]
        self.assertTrue(frame["heartbeat"])
        self.tracker.process_raw(frame)
        self.assertEqual(self.tracker.bearing_trks["eo_201"].entries, {})

    def test_stream_reset_discards_aliases_and_requires_new_confirmation(self):
        for stamp in (1000, 1200, 1400):
            self.send(stamp)
        old = self.tracker.bearing_trks["eo_201"].export()[0]["id"]
        frame = dict(self.bus.messages[Topics.RAW_MEASUREMENTS.name], stream_id="new-session", tick=1)
        self.tracker.process_raw(frame)
        track = self.tracker.bearing_trks["eo_201"]
        self.assertEqual(track.export(), [])
        self.assertNotIn(old, track.entries)
        self.assertEqual(track.pending, {})


class FusionOwnershipTests(unittest.TestCase):
    def setUp(self):
        self.sid = "eo_201"
        self.f = Fusion({self.sid: SensorStub(self.sid, "eo", np.zeros(3), sig_az=math.radians(1))}, .1)
        self.f.tracks = [FusedTrack([500., 500., 0, 0], np.eye(4), .1, "radar")]

    def source(self, stamp=1000, mode="position", **kw):
        return dict(report(stamp, mode=mode, **kw), id=70, source_track_id=70, identity_managed=True)

    def test_position_track_cannot_bind_to_second_fused_target(self):
        self.f._ranged_step({self.sid: [self.source()]})
        self.f.tracks.append(FusedTrack([2000., 2000., 0, 0], np.eye(4), .1, "radar"))
        self.f._ranged_step({self.sid: [self.source(1200, xy=(2000, 2000))]})
        self.assertEqual(len(self.f.tracks), 2)
        self.assertEqual(self.f.tracks[0].source_bindings[self.sid], 70)
        self.assertNotIn(self.sid, self.f.tracks[1].source_bindings)

    def test_ambiguous_direction_does_not_classify_or_enter_birth_pool(self):
        self.f.tracks.append(FusedTrack([1000., 1000., 0, 0], np.eye(4), .1, "radar"))
        left = self.f._bearing_step({self.sid: [self.source(mode="bearing")]})
        self.assertEqual(left[self.sid], [])
        self.assertTrue(all(t.class_updates == 0 for t in self.f.tracks))
        self.assertEqual(self.f.geometry_events[-1]["reason"], "eo_association_ambiguous")

    def test_coordinate_jump_fallback_does_not_supply_class_evidence(self):
        self.f._bearing_step({self.sid: [self.source(mode="bearing", class_eligible=False)]})
        self.assertEqual(self.f.tracks[0].source_bindings[self.sid], 70)
        self.assertEqual(self.f.tracks[0].class_updates, 0)

    def test_dual_eo_cache_keys_survive_device_id_change(self):
        stations = {"eo_201": [0., 0., 0.], "eo_202": [1000., 0., 0.]}
        f = Fusion({sid: SensorStub(sid, "eo", np.array(pos), sig_az=math.radians(1))
                    for sid, pos in stations.items()}, .1)
        trackers = {sid: EOTracker() for sid in stations}
        previous_keys = None
        for i in range(18):
            stamp = 1000+i*100
            bts = {}
            for sid, site in stations.items():
                raw = 7 if i < 12 else 92
                m = report(stamp, raw, mode="bearing", station_enu=site,
                           az=math.atan2(500, 500-site[0]))
                trackers[sid].process([m], stamp)
                bts[sid] = trackers[sid].export()
            f.time_s = stamp/1000
            f.step([], bts, {})
            if i == 11:
                self.assertEqual(len(f.tracks), 1)
                original = f.tracks[0].id
                previous_keys = set(f.bearing_cache)
        self.assertEqual(len(f.tracks), 1)
        self.assertEqual(f.tracks[0].id, original)
        self.assertEqual(set(f.bearing_cache), previous_keys)


class NoisyReplayTests(unittest.TestCase):
    def test_device_id_changes_during_and_after_short_range_loss(self):
        import company_protocol
        import field_simulator as sim
        from evaluate_field_sim import process_run, summarize

        settings = sim.load_settings(duration_s=15)
        parse = company_protocol.parse_company_packet

        def changed_ids(packet):
            units = parse(packet)
            for tag, _, observation in units:
                if tag == 0x1C01:
                    t = (observation.timestamp_ms-settings["epoch_ms"])/1000
                    observation.target_id = 7 if t < 4.7 else 92 if t < 8 else 120 if t < 11 else 7
            return units

        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)/"run"
            sim.generate_run(run, settings, "recovery")
            with patch.object(company_protocol, "parse_company_packet", changed_ids):
                metadata, _, frames, diagnostics = process_run(run)
            result = summarize(run, metadata, frames, diagnostics)
        self.assertTrue(result["all_checks_pass"], result["checks"])
        self.assertEqual(result["nearest_output_id_count"], 1)
        self.assertEqual(result["nearest_output_id_changes"], 0)
        self.assertEqual(result["frames_with_multiple_formal_tracks"], 0)


if __name__ == "__main__":
    unittest.main()
