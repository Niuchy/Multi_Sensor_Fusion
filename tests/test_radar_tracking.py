"""Radar ID changes, evidence integrity, ambiguity and fusion continuity."""
import copy
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'dds_swarm_fusion'))
sys.path.insert(0, str(ROOT / 'tools'))
from device_radar import DeviceRadarTracker, RadarTrackingPolicy
from company_input_node import CompanyInputNode
from company_dds import Topics
from dds_tracking_node import TrackingDdsNode
from dds_fusion_node import FusionDdsNode
from replay_radar_log import MemoryBus
from fusion import FusedTrack
from test_live_radar_pipeline import report as wire_report


def report(stamp, raw=89, x=None, y=0., **overrides):
    m = dict(track_id=raw, timestamp_ms=stamp, x=1000.+stamp*.005 if x is None else x,
             y=y, z=80., r=1000., fresh=True, cls='drone', cls_conf=.8)
    m.update(overrides)
    return m


class ContinuityTests(unittest.TestCase):
    def setUp(self):
        self.t = DeviceRadarTracker()

    def send(self, stamp, raw=89, **kwargs):
        self.t.process({'meas': [report(stamp, raw, **kwargs)]}, stamp)
        return self.t.export()

    def establish(self):
        for stamp in (1000, 4000, 7000):
            row = self.send(stamp)[0]
        return row

    def test_two_real_reports_relink_without_refiltering_or_recounting_pending(self):
        old = self.establish()
        pending = self.send(10000, 90)[0]
        self.assertEqual(len(self.t.entries), 1)
        self.assertFalse(pending['new_report'])
        self.assertEqual(pending['hits'], 3)
        new = self.send(13000, 90)[0]
        self.assertEqual(new['id'], old['id'])
        self.assertEqual(new['raw_track_id'], 90)
        self.assertEqual(new['source_track_id'], 90)  # preserve radar API convention
        self.assertEqual(new['hits'], 4)
        self.assertEqual(new['reports'], 4)
        self.assertEqual(new['x'], 1065.)
        self.assertEqual(new['vx'], 5.)
        self.assertEqual(new['last_measurement_ms'], 13000)

    def test_repeated_changes_keep_one_identity(self):
        old = self.establish()
        for stamp, raw in ((10000, 90), (13000, 90), (16000, 92), (19000, 92),
                           (22000, 89), (25000, 89)):
            rows = self.send(stamp, raw)
            self.assertEqual([r['id'] for r in rows], [old['id']])
        self.assertEqual(rows[0]['raw_track_id'], 89)
        self.assertEqual(self.t.counters['id_relinked'], 3)

    def test_jittered_three_second_scans_relink(self):
        for stamp in (1000, 3980, 6999):
            old = self.send(stamp)[0]
        self.send(10001, 90)
        new = self.send(12997, 90)[0]
        self.assertEqual(new['id'], old['id'])
        self.assertEqual(new['raw_track_id'], 90)

    def test_first_missing_scan_still_allows_two_report_handover(self):
        old = self.establish()
        self.send(13000, 90)
        row = self.send(16000, 90)[0]
        self.assertEqual(row['id'], old['id'])
        self.assertEqual(row['raw_track_id'], 90)

    def test_long_gap_cannot_reuse_old_identity(self):
        old = self.establish()
        rows = self.send(17000, 90)
        self.assertEqual(len(rows), 2)
        self.assertNotEqual([r for r in rows if r['fresh']][0]['id'], old['id'])

    def test_same_id_must_pass_geometry_and_latest_generation_owns_id(self):
        old = self.establish()
        rows = self.send(10000, x=2000.)
        self.assertEqual(len(rows), 1)
        self.assertFalse(rows[0]['fresh'])
        self.assertEqual(rows[0]['hits'], 3)
        rows = self.send(13000, x=2010.)
        newer = [r for r in rows if r['fresh']][0]
        self.assertNotEqual(newer['id'], old['id'])
        self.assertEqual(newer['hits'], 1)
        rows = self.send(16000, x=2020.)
        self.assertEqual([r['id'] for r in rows if r['fresh']], [newer['id']])
        self.assertEqual(len(rows), 2)

    def test_retired_id_does_not_flip_identity_back(self):
        old = self.establish()
        self.send(10000, 90)
        self.send(13000, 90)
        row = self.send(16000, 89)[0]
        self.assertEqual(row['id'], old['id'])
        self.assertEqual(row['raw_track_id'], 90)
        self.assertFalse(row['new_report'])
        self.assertEqual(len(self.t.entries), 1)

    def test_retired_id_reused_far_away_can_form_new_target(self):
        self.establish()
        self.send(10000, 90)
        self.send(13000, 90)
        rows = self.send(16000, 89, x=2000.)
        self.assertEqual(len(rows), 2)
        self.assertEqual([r['raw_track_id'] for r in rows if r['fresh']], [89])

    def test_old_id_return_cancels_pending_takeover(self):
        self.establish()
        self.send(10000, 90)
        self.send(13000, 89)
        self.assertEqual(self.t.pending, {})
        row = self.send(16000, 90)[0]
        self.assertEqual(row['raw_track_id'], 89)
        self.assertFalse(row['new_report'])
        self.assertEqual(self.t.pending[row['id']]['hits'], 1)

    def test_known_old_and_new_id_together_remain_distinct(self):
        self.establish()
        self.t.process({'meas': [report(10000, 89), report(10000, 90)]}, 10000)
        self.assertEqual(len(self.t.entries), 2)
        self.assertEqual({r['raw_track_id'] for r in self.t.export()}, {89, 90})

    def test_same_timestamp_two_new_ids_are_not_merged(self):
        self.t.process({'meas': [report(1000, 89), report(1000, 90)]}, 1000)
        self.assertEqual(len(self.t.entries), 2)

    def test_near_equal_two_candidates_do_not_relink_or_birth(self):
        for stamp in (1000, 4000, 7000):
            self.t.process({'meas': [report(stamp, 89, y=-5.), report(stamp, 90, y=5.)]}, stamp)
        ids = {r['id'] for r in self.t.export()}
        rows = self.send(10000, 99)
        self.assertEqual({r['id'] for r in rows}, ids)
        self.assertTrue(all(not r['new_report'] for r in rows))
        self.assertTrue(self.t.counters['association_ambiguous'])

    def test_two_contenders_in_one_packet_cannot_both_take_same_track(self):
        self.establish()
        self.t.process({'meas': [report(10000, 90, y=-1.), report(10000, 91, y=1.)]}, 10000)
        self.assertEqual(len(self.t.entries), 1)
        self.assertEqual(self.t.pending, {})
        self.assertFalse(self.t.export()[0]['new_report'])

    def test_contenders_in_separate_packets_cannot_win_by_arrival_order(self):
        self.establish()
        for stamp, raw in ((10000, 90), (10100, 91), (13000, 90), (13100, 91)):
            rows = self.send(stamp, raw)
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]['raw_track_id'], 89)
            self.assertFalse(rows[0]['new_report'])

    def test_valid_height_separates_targets(self):
        self.establish()
        rows = self.send(10000, 90, z=300.)
        self.assertEqual(len(rows), 2)

    def test_motion_direction_rejects_other_target(self):
        # A 30 m/s track predicts x=1270 at t=10s; reversed motion is outside its gate.
        for stamp in (1000, 4000, 7000):
            old = self.send(stamp, x=1000+(stamp-1000)*.03)[0]
            self.assertEqual(len(self.t.entries), 1)
        rows = self.send(10000, 90, x=1100.)
        self.assertNotEqual([r for r in rows if r['fresh']][0]['id'], old['id'])

    def test_first_report_does_not_imply_zero_target_speed(self):
        ids = set()
        for stamp in (1000, 4000, 7000):
            rows = self.send(stamp, x=1000+(stamp-1000)*.1)
            self.assertEqual(len(rows), 1)
            ids.add(rows[0]['id'])
        self.assertEqual(len(ids), 1)
        self.assertEqual(rows[0]['vx'], 100.)
        self.send(10000, 90, x=1900.)
        row = self.send(13000, 90, x=2200.)[0]
        self.assertEqual(row['id'], next(iter(ids)))
        self.assertEqual(row['raw_track_id'], 90)

    def test_retired_alias_at_handover_timestamp_does_not_birth_duplicate(self):
        self.establish()
        self.send(10000, 90)
        self.send(13000, 90)
        rows = self.send(13000, 89)
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]['raw_track_id'], 90)
        self.assertFalse(rows[0]['new_report'])

    def test_extrapolation_cannot_confirm_handover_or_add_evidence(self):
        old = self.establish()
        for stamp in (10000, 13000):
            row = self.send(stamp, 90, fresh=False)[0]
            self.assertEqual(row['id'], old['id'])
            self.assertFalse(row['new_report'])
            self.assertEqual(row['hits'], 3)
            self.assertEqual(row['last_measurement_ms'], 7000)
        self.assertEqual(self.t.pending, {})

    def test_extrapolation_does_not_pollute_real_motion_or_measurement_time(self):
        old = self.establish()
        row = self.send(10000, x=1080., fresh=False)[0]
        self.assertEqual(row['id'], old['id'])
        self.assertFalse(row['fresh'])
        self.assertTrue(row['new_report'])
        self.assertEqual(row['hits'], 3)
        self.assertEqual(row['last_measurement_ms'], 7000)
        new = self.send(13000)[0]
        self.assertEqual(new['vx'], 5.)
        self.assertEqual(new['hits'], 4)

    def test_only_extrapolated_history_cannot_claim_another_raw_id(self):
        for stamp in (1000, 4000, 7000):
            self.send(stamp, fresh=False)
        rows = self.send(10000, 90)
        self.assertEqual(len(rows), 2)
        self.assertEqual([r['raw_track_id'] for r in rows if r['fresh']], [90])

    def test_expiry_uses_elapsed_time_and_no_heartbeat_evidence(self):
        old = self.establish()
        for stamp in range(7100, 19000, 100):
            self.t.process({}, stamp)
        self.assertEqual(self.t.export()[0]['hits'], old['hits'])
        self.assertFalse(self.t.export()[0]['new_report'])
        self.t.process({}, 19000)
        self.assertEqual(self.t.export(), [])

    def test_duplicate_late_future_and_invalid_reports_never_refresh(self):
        self.establish()
        for m in (report(7000), report(6900), report(9000), report(8000, x=math.nan),
                  report(8000, y=math.inf), report(8000, raw=True), report(8000, fresh='yes')):
            self.t.process({'meas': [m]}, 8000)
        row = self.t.export()[0]
        self.assertEqual(row['hits'], 3)
        self.assertEqual(row['report_timestamp_ms'], 7000)
        self.assertFalse(row['new_report'])

    def test_backward_clock_does_not_refresh_or_rewind(self):
        self.establish()
        self.t.process({'meas': [report(4000)]}, 4000)
        row = self.t.export()[0]
        self.assertEqual(row['timestamp_ms'], 7000)
        self.assertFalse(row['new_report'])
        self.assertEqual(row['hits'], 3)

    def test_burst_reports_cannot_replace_required_time_span(self):
        self.establish()
        for stamp in (10000, 10001, 10002):
            self.send(stamp, 90)
        self.assertEqual(self.t.export()[0]['raw_track_id'], 89)
        row = self.send(13000, 90)[0]
        self.assertEqual(row['raw_track_id'], 90)

    def test_duplicate_pending_report_does_not_count_twice(self):
        old = self.establish()
        self.send(10000, 90)
        self.send(10000, 90)
        self.assertEqual(self.t.pending[old['id']]['hits'], 1)
        self.assertEqual(self.t.export()[0]['hits'], 3)

    def test_noisy_moving_target_with_repeated_relinks(self):
        rng = np.random.default_rng(17)
        ids = set()
        for index in range(30):
            stamp = 1000+index*3000
            raw = 89 if index < 6 else 90 if index < 16 else 92
            rows = self.send(stamp, raw, x=1000+index*15+rng.normal(0, 2), y=rng.normal(0, 2))
            self.assertEqual(len(rows), 1)
            ids.update(r['id'] for r in rows)
        self.assertEqual(len(ids), 1)
        self.assertEqual(self.t.counters['id_relinked'], 2)


class ScanContinuityTests(unittest.TestCase):
    setUp = ContinuityTests.setUp
    send = ContinuityTests.send
    establish = ContinuityTests.establish

    def test_every_scan_changes_raw_id_after_established_track(self):
        old = self.establish()
        for i, stamp in enumerate(range(10000, 40000, 3000)):
            rows = self.send(stamp, 100+i)
            self.assertEqual([r['id'] for r in rows], [old['id']])
            self.assertEqual(rows[0]['fresh'], i > 0)
            if i > 0:
                self.assertEqual(rows[0]['raw_track_id'], 100+i)
                self.assertEqual(rows[0]['x'], report(stamp)['x'])
        self.assertEqual(rows[0]['hits'], 12)  # one provisional report, no backfill

    def test_changing_ids_from_first_scan_bootstraps_one_track(self):
        ids = set()
        for i in range(12):
            rows = self.send(1000+i*3000, 100+i)
            self.assertEqual(len(rows), 1)
            ids.add(rows[0]['id'])
            if i >= 2:
                self.assertTrue(rows[0]['fresh'])
                self.assertEqual(rows[0]['raw_track_id'], 100+i)
        self.assertEqual(len(ids), 1)
        self.assertEqual(rows[0]['hits'], 11)

    def test_fast_changing_ids_from_start_learn_provisional_velocity(self):
        ids = set()
        for i in range(8):
            rows = self.send(1000+i*3000, 100+i, x=1000+i*300)
            self.assertEqual(len(rows), 1)
            ids.add(rows[0]['id'])
        self.assertEqual(len(ids), 1)
        self.assertEqual(rows[0]['vx'], 100.)
        self.assertEqual(rows[0]['raw_track_id'], 107)

    def test_configured_three_scan_confirmation_can_span_three_raw_ids(self):
        self.t = DeviceRadarTracker(settings={'relink_hits': 3})
        old = self.establish()
        self.send(10000, 90)
        row = self.send(13000, 91)[0]
        self.assertFalse(row['fresh'])
        row = self.send(16000, 92)[0]
        self.assertEqual(row['id'], old['id'])
        self.assertEqual(row['raw_track_id'], 92)
        self.assertEqual(row['hits'], 4)

    def test_same_scan_different_ids_do_not_count_as_confirmation(self):
        old = self.establish()
        for stamp, raw in ((10000, 90), (10001, 91), (10002, 92), (13000, 93)):
            row = self.send(stamp, raw)[0]
            self.assertEqual(row['id'], old['id'])
            self.assertEqual(row['hits'], 3)
            self.assertFalse(row['fresh'])

    def test_many_same_id_packets_in_one_scan_count_once(self):
        old = self.establish()
        for stamp in (10000, 10500, 11000):
            self.send(stamp, 90)
        self.assertEqual(self.t.pending[old['id']]['hits'], 1)
        row = self.send(13000, 90)[0]
        self.assertEqual(row['raw_track_id'], 90)
        self.assertEqual(row['hits'], 4)

    def test_late_competing_packet_after_handover_is_not_parallel_birth(self):
        old = self.establish()
        self.send(10000, 90)
        self.send(13000, 91)
        rows = self.send(13000, 99)
        self.assertEqual([r['id'] for r in rows], [old['id']])
        self.assertFalse(rows[0]['fresh'])
        self.assertEqual(rows[0]['hits'], 4)
        self.assertTrue(self.t.counters['association_ambiguous'])

    def test_alias_of_provisional_id_cannot_add_handover_evidence(self):
        self.establish()
        self.send(10000, 90)
        self.send(13000, 91)
        rows = self.send(13000, 90)
        self.assertEqual(len(rows), 1)
        self.assertFalse(rows[0]['new_report'])
        self.assertEqual(rows[0]['hits'], 4)

    def test_conflict_can_recover_after_other_candidate_disappears(self):
        old = self.establish()
        self.send(10000, 90)
        self.send(10100, 91)
        self.send(13000, 92)
        row = self.send(16000, 93)[0]
        self.assertTrue(row['fresh'])
        self.assertEqual(row['id'], old['id'])
        self.assertEqual(row['hits'], 4)
        self.assertEqual(row['raw_track_id'], 93)

    def test_id_reuse_cycle_does_not_create_parallel_tracks(self):
        old = self.establish()
        for i in range(20):
            rows = self.send(10000+3000*i, [90, 91, 92][i % 3])
            self.assertEqual([r['id'] for r in rows], [old['id']])

    def test_changing_ids_on_two_separated_targets_keep_two_identities(self):
        originals = None
        for i in range(10):
            stamp = 1000+i*3000
            self.t.process({'meas': [report(stamp, 100+i, y=-1000.),
                                    report(stamp, 200+i, y=1000.)]}, stamp)
            rows = self.t.export()
            self.assertEqual(len(rows), 2)
            identities = {r['id'] for r in rows}
            originals = identities if originals is None else originals
            self.assertEqual(identities, originals)
        self.assertEqual({r['raw_track_id'] for r in rows}, {109, 209})

    def test_swapping_ids_between_two_targets_cannot_transfer_history(self):
        for stamp in (1000, 4000, 7000):
            self.t.process({'meas': [report(stamp, 89, y=-500.), report(stamp, 90, y=500.)]}, stamp)
        old = {r['id']: r['hits'] for r in self.t.export()}
        self.t.process({'meas': [report(10000, 89, y=500.), report(10000, 90, y=-500.)]}, 10000)
        self.assertEqual({r['id']: r['hits'] for r in self.t.export()}, old)
        self.assertTrue(all(not r['fresh'] for r in self.t.export()))
        self.t.process({'meas': [report(13000, 89, y=500.), report(13000, 90, y=-500.)]}, 13000)
        fresh = [r for r in self.t.export() if r['fresh']]
        self.assertEqual(len(fresh), 2)
        self.assertTrue(all(r['id'] not in old and r['hits'] == 1 for r in fresh))

    def test_isolated_position_jump_then_return_keeps_original_identity(self):
        old = self.establish()
        row = self.send(10000, x=2000., cls='bird')[0]
        self.assertEqual(row['id'], old['id'])
        self.assertFalse(row['new_report'])
        self.assertEqual(row['cls'], 'drone')
        self.assertEqual(row['last_measurement_ms'], 7000)
        row = self.send(13000)[0]
        self.assertEqual(row['id'], old['id'])
        self.assertEqual(row['hits'], 4)
        self.assertEqual(row['vx'], 5.)
        self.assertEqual(self.t.suspects, {})

    def test_isolated_altitude_jump_does_not_split_track(self):
        old = self.establish()
        row = self.send(10000, z=1000.)[0]
        self.assertEqual(row['id'], old['id'])
        self.assertFalse(row['new_report'])
        row = self.send(13000)[0]
        self.assertEqual(row['id'], old['id'])
        self.assertEqual(row['z'], 80.)
        self.assertEqual(len(self.t.entries), 1)

    def test_inconsistent_bad_points_do_not_confirm_new_identity(self):
        old = self.establish()
        for stamp, x in ((10000, 2000.), (13000, -2000.), (16000, 3000.)):
            rows = self.send(stamp, x=x)
            self.assertEqual([r['id'] for r in rows], [old['id']])
            self.assertFalse(rows[0]['fresh'])
            self.assertEqual(rows[0]['hits'], 3)

    def test_extrapolated_outliers_never_confirm_reuse(self):
        old = self.establish()
        for stamp in (10000, 13000, 16000):
            rows = self.send(stamp, x=2000., fresh=False)
            self.assertEqual([r['id'] for r in rows], [old['id']])
            self.assertEqual(rows[0]['last_measurement_ms'], 7000)
        self.assertEqual(self.t.suspects, {})

    def test_duplicate_and_burst_outliers_cannot_confirm_reuse(self):
        old = self.establish()
        for stamp in (10000, 10000, 10001, 10100, 11000):
            rows = self.send(stamp, x=2000.)
            self.assertEqual([r['id'] for r in rows], [old['id']])
            self.assertFalse(rows[0]['new_report'])
        self.assertEqual(self.t.suspects[old['id']]['hits'], 1)

    def test_sustained_reuse_needs_configured_independent_scans(self):
        self.t = DeviceRadarTracker(settings={'jump_confirm_hits': 3})
        old = self.establish()
        self.send(10000, x=2000.)
        rows = self.send(13000, x=2015.)
        self.assertEqual([r['id'] for r in rows], [old['id']])
        rows = self.send(16000, x=2030., cls='bird')
        new = [r for r in rows if r['fresh']][0]
        self.assertNotEqual(new['id'], old['id'])
        self.assertEqual(new['hits'], 1)
        self.assertEqual(new['cls'], 'bird')
        self.assertEqual(new['last_measurement_ms'], 16000)

    def test_suspect_without_followup_expires_and_does_not_keep_old_alive(self):
        self.establish()
        self.send(10000, x=2000.)
        self.t.process({}, 14501)
        self.assertEqual(self.t.suspects, {})
        self.t.process({}, 19000)
        self.assertEqual(self.t.export(), [])

    def test_extrapolation_during_rotating_ids_never_becomes_real_evidence(self):
        old = self.establish()
        self.send(10000, 90)
        rows = self.send(11500, 91, fresh=False)
        self.assertEqual([r['id'] for r in rows], [old['id']])
        self.assertEqual(rows[0]['hits'], 3)
        row = self.send(13000, 92)[0]
        self.assertEqual(row['id'], old['id'])
        self.assertEqual(row['hits'], 4)
        self.assertEqual(row['raw_track_id'], 92)

    def test_pending_trajectory_cannot_override_established_real_motion(self):
        old = self.establish()
        self.send(10000, 90)
        rows = self.send(13000, 91, x=2000.)
        self.assertEqual(len(rows), 2)
        self.assertEqual(next(r for r in rows if r['id'] == old['id'])['hits'], 3)
        self.assertNotEqual(next(r for r in rows if r['fresh'])['id'], old['id'])

    def test_robust_prediction_ignores_one_noisy_velocity_sample_without_smoothing_output(self):
        for i, x in enumerate((1000., 1015., 1030., 1045., 1100.)):
            row = self.send(1000+3000*i, x=x)[0]
        ident = row['id']
        self.assertEqual(row['x'], 1100.)
        self.send(16000, 90, x=1075.)
        rows = self.send(19000, 91, x=1090.)
        self.assertEqual([r['id'] for r in rows], [ident])
        self.assertEqual(rows[0]['raw_track_id'], 91)
        self.assertEqual(rows[0]['x'], 1090.)

    def test_low_speed_stationary_target_keeps_identity_with_changing_ids(self):
        for i in range(12):
            rows = self.send(1000+3000*i, 100+i, x=1000.+(i % 2), y=float(i % 3))
            self.assertEqual(len(rows), 1)
            if i == 0:
                ident = rows[0]['id']
            self.assertEqual(rows[0]['id'], ident)
        self.assertEqual(rows[0]['raw_track_id'], 111)

    def test_tracker_debug_is_json_serializable_with_candidates_and_suspects(self):
        import json
        self.establish()
        self.send(10000, 90)
        json.dumps(self.t.debug(), allow_nan=False)
        self.send(13000, x=2000.)
        debug = self.t.debug()
        self.assertEqual(len(debug['suspects']), 1)
        json.dumps(debug, allow_nan=False)


class ConfigurationTests(unittest.TestCase):
    def test_invalid_policy_rejected(self):
        for bad in ({'relink_hits': 1}, {'relink_hits': 2.5}, {'timeout_s': 8},
                    {'scan_period_s': 0}, {'max_speed_mps': math.nan}, {'ambiguity_margin': 1},
                    {'max_position_gate_m': 10}, {'relink_window_s': True},
                    {'motion_window': 1}, {'jump_confirm_hits': 1}, {'motion_window': 3.5}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                RadarTrackingPolicy(**bad)

    def test_settings_flow_to_tracker_and_station_jitter_preserves_identity(self):
        bus = MemoryBus()
        node = CompanyInputNode(ROOT/'configs/equipment.yaml', bus=bus, radar_input_mode='device_tracks')
        sid, _ = node._radar(wire_report(fresh=True))
        self.assertEqual(node.sensors_info[sid]['radar_tracker']['relink_hits'], 2)
        tracker = TrackingDdsNode(bus=bus)
        tracker.sync_trackers(node.sensors_info)
        old = tracker.radar_trks[sid]
        updated = copy.deepcopy(node.sensors_info)
        updated[sid]['pos'][0] += .01
        tracker.sync_trackers(updated)
        self.assertIs(tracker.radar_trks[sid], old)
        updated[sid]['radar_tracker']['relink_hits'] = 3
        tracker.sync_trackers(updated)
        self.assertIsNot(tracker.radar_trks[sid], old)

    def test_per_device_override_does_not_change_other_device(self):
        node = CompanyInputNode(ROOT/'configs/equipment.yaml', bus=MemoryBus(), radar_input_mode='device_tracks')
        node.config.radar.devices = SimpleNamespace(**{'3152': SimpleNamespace(
            processing=SimpleNamespace(tracker=SimpleNamespace(relink_hits=3)))})
        sid, _ = node._radar(wire_report())
        other, _ = node._radar(wire_report(device_id=3153))
        self.assertEqual(node.sensors_info[sid]['radar_tracker']['relink_hits'], 3)
        self.assertEqual(node.sensors_info[other]['radar_tracker']['relink_hits'], 2)


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.bus = MemoryBus()
        self.input = CompanyInputNode(ROOT/'anti-drone-pkg/config/scenarios/multi_target.yaml',
            bus=self.bus, radar_input_mode='device_tracks', azimuth_convention='north_cw')
        self.tracking = TrackingDdsNode(bus=self.bus)
        self.fusion = FusionDdsNode(bus=self.bus)

    def send(self, index, raw=89, **overrides):
        stamp = 48265852+index*3000
        obj = wire_report(stamp, fresh=True, track_id=raw, target_type=2, **overrides)
        self.input.ingest(0x1A01, stamp, obj)
        self.input.flush_due(force=True)
        self.tracking.process_raw(self.bus.messages[Topics.RAW_MEASUREMENTS.name])
        self.fusion.process_tracks(self.bus.messages[Topics.SENSOR_TRACKS.name])
        return self.bus.messages[Topics.FUSED_TRACKS.name]

    def test_fusion_id_age_position_class_and_filter_history_survive_relink(self):
        for index in range(4):
            msg = self.send(index)
        old = msg['external_tracks'][0]
        target = self.fusion.fusion.tracks[0]
        target.source_bindings['eo_102'] = 123  # attached sensor identity must survive
        updates = target.class_updates
        old_rf_points = self.fusion.rf_output_filter.position_counts[old['id']]
        pending = self.send(4, 90)['external_tracks']
        self.assertEqual(len(pending), 1)
        self.assertEqual(pending[0]['position_update_count'], 4)
        self.assertEqual(target.class_updates, updates)
        new = self.send(5, 90)['external_tracks']
        self.assertEqual(len(new), 1)
        self.assertEqual(new[0]['id'], old['id'])
        self.assertEqual(new[0]['radar_track_id'], old['radar_track_id'])
        self.assertEqual(new[0]['raw_track_id'], 90)
        self.assertEqual(new[0]['position_update_count'], 5)
        self.assertEqual(new[0]['track_age_s'], 15)
        self.assertEqual(target.source_bindings['eo_102'], 123)
        self.assertEqual(target.class_updates, updates+1)
        self.assertEqual(self.fusion.rf_output_filter.position_counts[old['id']], old_rf_points+1)
        decision = next(d for d in self.fusion.output_filter.last_decisions if d['id'] == old['id'])
        self.assertFalse(decision['initial_filter_active'])

    def test_raw_id_changes_every_scan_preserve_fusion_and_evidence_counts(self):
        fused_ids, radar_ids = set(), set()
        for index in range(10):
            rows = self.send(index, raw=100+index)['external_tracks']
            self.assertEqual(len(rows), 1)
            row = rows[0]
            fused_ids.add(row['id'])
            radar_ids.add(row['radar_track_id'])
            expected_points = 1 if index == 0 else index  # scan 1 is provisional
            self.assertEqual(row['position_update_count'], expected_points)
            self.assertEqual(row['track_age_s'], index*3)
            self.assertEqual(self.fusion.fusion.tracks[0].class_updates, expected_points)
        self.assertEqual(len(fused_ids), 1)
        self.assertEqual(len(radar_ids), 1)
        self.assertEqual(row['raw_track_id'], 109)

    def test_isolated_jump_does_not_change_fusion_class_or_filter_history(self):
        for index in range(4):
            row = self.send(index)['external_tracks'][0]
        ident = row['id']
        target = self.fusion.fusion.tracks[0]
        original_xy = target.position_observation.copy()
        points = self.fusion.rf_output_filter.position_counts[ident]
        rows = self.send(4, lng_deg=120.16)['external_tracks']
        self.assertEqual([r['id'] for r in rows], [ident])
        self.assertEqual(rows[0]['position_update_count'], 4)
        self.assertEqual(target.class_updates, 4)
        self.assertEqual(target.position_observation, original_xy)
        self.assertEqual(self.fusion.rf_output_filter.position_counts[ident], points)
        row = self.send(5)['external_tracks'][0]
        self.assertEqual(row['id'], ident)
        self.assertEqual(row['position_update_count'], 5)
        self.assertEqual(row['track_age_s'], 15)

    def test_sustained_same_id_reuse_gets_new_fusion_without_old_evidence(self):
        for index in range(4):
            old = self.send(index)['external_tracks'][0]
        self.send(4, lng_deg=120.16)
        rows = self.send(5, lng_deg=120.16001)['external_tracks']
        new = next(r for r in rows if r['id'] != old['id'])
        self.assertEqual(new['position_update_count'], 1)
        self.assertEqual(new['track_age_s'], 0)
        self.assertNotEqual(new['radar_track_id'], old['radar_track_id'])
        self.assertEqual(new['raw_track_id'], old['raw_track_id'])

    def test_radar_ownership_cannot_be_stolen_by_an_unbound_fused_track(self):
        self.send(0)
        owner = self.fusion.fusion.tracks[0]
        unrelated = FusedTrack(owner.x.copy(), owner.P.copy(), .5, origin='radar')
        # Put the equally close unbound target first to exercise assignment ties.
        self.fusion.fusion.tracks.insert(0, unrelated)
        rows = self.tracking.radar_trks['radar_3152'].export()
        for r in rows:
            r.update(sensor_id='radar_3152', source_fresh=True, new_report=True)
        self.fusion.fusion._radar_step(rows)
        self.assertIsNone(unrelated.radar_binding)
        self.assertEqual(owner.radar_binding, ('radar_3152', rows[0]['id']))
        self.assertEqual(len(self.fusion.fusion.tracks), 2)

    def test_same_native_id_in_two_devices_is_not_one_local_track(self):
        self.send(0)
        self.send(1, device_id=3153)
        a = self.tracking.radar_trks['radar_3152'].export()[0]
        b = self.tracking.radar_trks['radar_3153'].export()[0]
        self.assertNotEqual(a['id'], b['id'])

    def test_stream_restart_replaces_local_and_fused_history(self):
        self.send(0)
        old = self.tracking.radar_trks['radar_3152'].export()[0]['id']
        self.input.stream_id = 'restarted-radar-input'
        msg = self.send(1)
        new = self.tracking.radar_trks['radar_3152'].export()[0]['id']
        self.assertNotEqual(new, old)
        self.assertEqual(len(msg['external_tracks']), 1)
        self.assertEqual(msg['external_tracks'][0]['position_update_count'], 1)


class NoisyReplayTests(unittest.TestCase):
    def test_radar_changes_with_noisy_position_eo_and_rf_keep_fused_identity(self):
        self.check_replay()

    def test_every_radar_scan_changes_id_in_noisy_multisensor_replay(self):
        self.check_replay(every_scan=True)

    def check_replay(self, every_scan=False):
        import company_protocol
        import field_simulator as sim
        from evaluate_field_sim import process_run, summarize

        settings = sim.load_settings(duration_s=30, radar_pd=1.)
        parse = company_protocol.parse_company_packet
        changing_ids = {}

        def changed_ids(packet):
            units = parse(packet)
            for tag, _, observation in units:
                if tag == 0x1A01:
                    t = (observation.timestamp_ms-settings['epoch_ms'])/1000
                    observation.track_id = (changing_ids.setdefault(observation.timestamp_ms,
                        100+len(changing_ids)) if every_scan else 89 if t < 10 else 90 if t < 20 else 92)
            return units

        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)/'run'
            sim.generate_run(run, settings, 'baseline')
            with patch.object(company_protocol, 'parse_company_packet', changed_ids):
                metadata, _, frames, diagnostics = process_run(run)
            result = summarize(run, metadata, frames, diagnostics)
        self.assertTrue(result['all_checks_pass'], result['checks'])
        self.assertEqual(result['nearest_output_id_count'], 1)
        self.assertEqual(result['nearest_output_id_changes'], 0)
        self.assertEqual(result['frames_with_multiple_formal_tracks'], 0)
        radar_ids = {r['radar_track_id'] for f in frames for r in f['external']
                     if r.get('radar_track_id') is not None}
        raw_ids = {r['raw_track_id'] for f in frames for r in f['external']
                   if r.get('radar_track_id') is not None}
        self.assertEqual(len(radar_ids), 1)
        self.assertEqual(raw_ids, set(changing_ids.values())-{101} if every_scan else {89, 90, 92})


if __name__ == '__main__':
    unittest.main()
