"""JSON output retention tests. No native DDS or service startup."""
from datetime import datetime, timedelta, timezone
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch, Mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "dds_swarm_fusion"))
from fusion_output_recorder import FusionOutputRecorder
import test_output_filter as fixtures
from company_dds import Topics, CompanyDdsBus, CompanyFusionTargetData

STAMP = datetime(2026, 12, 10, 15, 30, 25, 123456, tzinfo=timezone(timedelta(hours=8)))
TRACK = dict(id=300, x=10., y=20., z=30., vx=1., vy=2., cls="drone", conf=.8)


class NativeStub:
    """Capture C-API arguments without loading DDS or creating a writer."""
    def __init__(self, rc=0):
        self.rc, self.calls = rc, []

    def company_dds_publish_fusion(self, topic, source, stamp, targets, count):
        self.calls.append(dict(topic=topic.decode(), source=source, stamp=stamp, target_count=count,
            targets=[{name: int(getattr(targets[i], name))
                      for name, _ in CompanyFusionTargetData._fields_} for i in range(count)]))
        return self.rc


def receipt(tracks=None, native=None):
    return CompanyDdsBus(native=native or NativeStub()).publish_official_fusion(
        [TRACK] if tracks is None else tracks, origin=[120,30,22],
        sensors_info={}, timestamp_ms=1000)


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.directory = Path(self.tmp.name) / "output"

    def recorder(self, **kw):
        r = FusionOutputRecorder(self.directory, flush_interval_s=.02, **kw)
        self.addCleanup(r.close)
        return r

    def submit(self, recorder, stamp=STAMP, tracks=None, elapsed_s=None, **kw):
        args = dict(tick=1, stream_id="old-replay", source_timestamp_ms=1000,
                    recorded_at=stamp, **kw)
        publication = receipt(tracks)
        if elapsed_s is None:
            return recorder.submit(publication, **args)
        put = recorder._queue.put_nowait
        # Simulate capture elapsed time without sleeping an hour or changing the
        # writer's flush/retry clock. Source/replay timestamps remain unrelated.
        with patch.object(recorder._queue, "put_nowait", side_effect=lambda item: put((item[0], elapsed_s))):
            return recorder.submit(publication, **args)

    def documents(self):
        return [(p, json.loads(p.read_text(encoding="utf-8"))) for p in sorted(self.directory.glob("*.json"))]

    def wait_for(self, condition):
        deadline = time.monotonic() + 4
        while not condition() and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertTrue(condition())

    def test_standard_json_filename_timestamp_and_frozen_tracks(self):
        r = self.recorder()
        tracks = [dict(id=300, x=10., y=20., z=30., vx=1., vy=2., cls="drone", conf=.8)]
        self.assertTrue(self.submit(r, tracks=tracks))
        tracks[0]["x"] = 9999
        r.close()
        path, document = self.documents()[0]
        self.assertTrue(path.name.startswith("fusion_20261210_153025_123456_"))
        self.assertEqual(document["record_count"], 1)
        self.assertEqual(document["topic"], "FusionMultiTarget")
        row = document["records"][0]
        self.assertEqual(row["recorded_at"], STAMP.isoformat(timespec="microseconds"))
        self.assertEqual(row["source_timestamp_ms"], 1000)
        self.assertEqual(row["dds_publish_status"], "submitted")
        self.assertEqual(document["format"], "sb-fusion-output-v2")
        self.assertEqual(document["scope"], "successful_official_dds_targets")
        self.assertEqual(row["targets"][0]["global_id"], 45)  # protocol ID, not internal 300
        self.assertEqual(row["targets"][0]["alt_dm"], 520)
        self.assertEqual(row["targets"][0]["alt_m"], 52.)
        self.assertNotIn("tracks", row)
        self.assertNotIn("sensors", row)
        self.assertNotIn("coordinates", row)
        self.assertEqual(r.snapshot()["written_frames"], 1)

    def test_empty_publications_do_not_create_files(self):
        r = self.recorder()
        self.assertFalse(self.directory.exists())
        self.assertFalse(self.submit(r, tracks=[]))
        r.close()
        self.assertEqual(self.documents(), [])
        self.assertEqual(r.snapshot()["accepted_frames"], 0)
        self.assertEqual(r.snapshot()["skipped_empty_packets"], 1)

    def test_one_elapsed_hour_per_file_exact_boundary(self):
        r = self.recorder()
        for offset in (0, 60, 1800, 3599.999, 3600, 3601, 7200):
            self.assertTrue(self.submit(r, STAMP + timedelta(seconds=offset), elapsed_s=offset))
        r.close()
        self.assertEqual([d["record_count"] for _,d in self.documents()], [4,2,1])
        self.assertEqual(r.snapshot()["written_frames"], 7)
        self.assertEqual(r.snapshot()["file_duration_s"], 3600)
        self.assertEqual([row["seq"] for _,d in self.documents() for row in d["records"]], list(range(1,8)))

    def test_no_frame_count_or_file_size_rotation(self):
        r = self.recorder(queue_size=512)
        for i in range(401):
            self.assertTrue(self.submit(r, STAMP + timedelta(seconds=i), elapsed_s=i,
                                       tracks=[TRACK]*32))
        r.close()
        self.assertEqual(len(self.documents()), 1)
        path, document = self.documents()[0]
        self.assertEqual(document["record_count"], 401)
        self.assertGreater(path.stat().st_size, 4*1024*1024)
        self.assertEqual(r.snapshot()["written_frames"], 401)
        self.assertEqual(r.snapshot()["dropped_frames"], 0)
        self.assertEqual(r._pending, [])  # no hour-long copy retained in memory

    def test_receipt_and_saved_targets_match_native_array_including_255_limit(self):
        r = self.recorder()
        native = NativeStub()
        rows = [dict(TRACK, id=i+256, z=-100, x=1.23456, y=-2.34567, conf=1.5,
                     vx=-5.1234, vy=.0001, sources=["radar"], cls="unknown") for i in range(300)]
        publication = receipt(rows, native)
        self.assertEqual(publication["target_count"], 255)
        self.assertEqual(publication["targets"], native.calls[0]["targets"])
        self.assertTrue(r.submit(publication, tick=1, stream_id="test", source_timestamp_ms=1000,
                                 recorded_at=STAMP))
        publication["targets"][0]["global_id"] = 0
        r.close()
        saved = self.documents()[0][1]["records"][0]
        self.assertEqual(saved["target_count"], 255)
        for target, sent in zip(saved["targets"], native.calls[0]["targets"]):
            self.assertEqual({key:target[key] for key in sent}, sent)
            self.assertEqual(target["lng_deg"], sent["lng_e7"]/1e7)
            self.assertEqual(target["alt_m"], 0)
            self.assertEqual(target["confidence"], 100)
            self.assertEqual(target["fusion_type"], 255)
        self.assertEqual(r.snapshot()["dropped_frames"], 0)

    def test_wall_clock_changes_and_replay_time_do_not_rotate(self):
        r = self.recorder()
        for i, offset in enumerate((0, 3600, -3600, 86400)):
            self.submit(r, STAMP + timedelta(seconds=offset), elapsed_s=i)
        r.close()
        self.assertEqual([d["record_count"] for _,d in self.documents()], [4])

    def test_midnight_does_not_shorten_hour_and_idle_gap_has_no_empty_files(self):
        r = self.recorder()
        stamp = STAMP.replace(hour=23, minute=45)
        for offset in (0, 1800, 4*3600):
            self.submit(r, stamp + timedelta(seconds=offset), elapsed_s=offset)
        r.close()
        self.assertEqual([d["record_count"] for _,d in self.documents()], [2,1])
        self.assertTrue(self.documents()[1][0].name.startswith("fusion_20261211_034525_"))

    def test_sessions_never_overwrite_same_timestamp(self):
        a, b = self.recorder(), self.recorder()
        self.submit(a); self.submit(b)
        a.close(); b.close()
        self.assertEqual(len(self.documents()), 2)

    def test_partial_append_failure_preserves_old_json_then_recovers(self):
        r = self.recorder()
        self.submit(r)
        self.wait_for(lambda: r.snapshot()["written_frames"] == 1)
        path, _ = self.documents()[0]
        saved = path.read_bytes()
        write = r._write_all
        def broken_write(stream, data):
            if data.startswith(b",\n"):
                stream.write(data[:24])  # overwrite the trailer, then fail
                raise OSError("disk full")
            return write(stream, data)
        with patch.object(r, "_write_all", side_effect=broken_write):
            self.submit(r)
            self.wait_for(lambda: r.snapshot()["write_errors"] > 0)
            self.assertEqual(path.read_bytes(), saved)
            self.assertIn("disk full", r.snapshot()["last_error"])
        self.wait_for(lambda: r.snapshot()["written_frames"] == 2)
        r.close()
        self.assertEqual(json.loads(path.read_text())["record_count"], 2)
        self.assertEqual([row["seq"] for row in json.loads(path.read_text())["records"]], [1,2])
        self.assertFalse(list(self.directory.glob("*.tmp")))

    def test_first_file_atomic_creation_failure_recovers(self):
        r = self.recorder()
        with patch("fusion_output_recorder.os.replace", side_effect=OSError("disk full")):
            self.submit(r)
            self.wait_for(lambda: r.snapshot()["write_errors"] > 0)
            self.assertEqual(self.documents(), [])
        self.wait_for(lambda: r.snapshot()["written_frames"] == 1)
        r.close()
        self.assertEqual(self.documents()[0][1]["record_count"], 1)
        self.assertFalse(list(self.directory.glob("*.tmp")))

    def test_incremental_write_does_not_rewrite_existing_records(self):
        r = self.recorder()
        self.submit(r, tracks=[TRACK]*255)
        self.wait_for(lambda: r.snapshot()["written_frames"] == 1)
        path, _ = self.documents()[0]
        prefix = path.read_bytes()[:r._end_offset]
        with patch.object(r, "_write_all", wraps=r._write_all) as write:
            self.submit(r)
            self.wait_for(lambda: r.snapshot()["written_frames"] == 2)
            self.assertLess(sum(len(call.args[1]) for call in write.call_args_list), 2048)
        r.close()
        self.assertTrue(path.read_bytes().startswith(prefix))
        self.assertEqual(json.loads(path.read_text())["record_count"], 2)

    def test_failed_hour_rotation_keeps_old_frames_and_reports_drops(self):
        r = self.recorder()
        self.submit(r, elapsed_s=0)
        self.wait_for(lambda: r.snapshot()["written_frames"] == 1)
        # Keep the previous hour's pending batch until writing is possible.
        with patch.object(r, "_flush", return_value=False):
            self.submit(r, elapsed_s=3599)
            self.submit(r, elapsed_s=3600)
            self.wait_for(lambda: r.snapshot()["dropped_frames"] == 1)
        self.submit(r, STAMP + timedelta(seconds=3601), elapsed_s=3601)
        r.close()
        self.assertEqual([d["record_count"] for _,d in self.documents()], [2,1])
        self.assertEqual([row["seq"] for _,d in self.documents() for row in d["records"]], [1,2,4])

    def test_bad_directory_does_not_raise_into_publisher(self):
        self.directory.write_text("not a directory")
        r = self.recorder()
        self.assertTrue(self.submit(r))
        r.close()
        self.assertGreater(r.snapshot()["write_errors"], 0)
        self.assertEqual(r.snapshot()["written_frames"], 0)

    def test_queue_full_is_counted_without_blocking(self):
        gate = threading.Event()
        with patch.object(FusionOutputRecorder, "_run", lambda self: gate.wait(4)):
            r = self.recorder(queue_size=1)
            try:
                self.assertTrue(self.submit(r))
                self.assertFalse(self.submit(r))
                self.assertEqual(r.snapshot()["dropped_frames"], 1)
            finally:
                gate.set()
                r.close()

    def test_failed_wrong_topic_or_missing_receipts_are_not_saved(self):
        r = self.recorder()
        good = receipt()
        for publication in (None, dict(good, dds_publish_status="failed"),
                            dict(good, topic="SwarmFusion.FusedTracks")):
            self.assertFalse(r.submit(publication, tick=1, stream_id="test", source_timestamp_ms=1000))
        r.close()
        self.assertEqual(self.documents(), [])
        self.assertEqual(r.snapshot()["skipped_unconfirmed_packets"], 3)

    def test_native_failure_returns_no_success_receipt(self):
        native = NativeStub(rc=-7)
        with self.assertRaisesRegex(RuntimeError, "publish failed: -7"):
            receipt(native=native)
        self.assertEqual(len(native.calls), 1)

    def test_closed_recorder_rejects_and_default_path_is_project_relative(self):
        with patch.dict(os.environ, {}, clear=True):
            r = FusionOutputRecorder()
        r.close()
        self.assertEqual(r.directory, ROOT / "output_recordings")
        self.assertFalse(self.submit(r))


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.fixture = fixtures.PipelineTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.directory = Path(self.fixture.temp.name) / "json"
        self.recorder = FusionOutputRecorder(self.directory, flush_interval_s=.02)
        self.addCleanup(self.recorder.close)
        self.fixture.node.output_recorder = self.recorder
        self.native = NativeStub()
        bus = CompanyDdsBus(native=self.native)
        remember = self.fixture.bus.publish_official_fusion
        def publish(rows, **kwargs):
            remember(rows, **kwargs)
            return bus.publish_official_fusion(rows, **kwargs)
        self.fixture.bus.publish_official_fusion = publish

    def records(self):
        self.recorder.close()
        return [r for p in self.directory.glob("*.json") for r in json.loads(p.read_text())["records"]]

    def test_records_only_post_filter_rows_and_does_not_change_dds(self):
        first = self.fixture.send(1, fixtures.radar(103000))
        self.assertEqual(len(first["fused"]), 1)
        self.fixture.send(2, fixtures.radar(106000, x=512))
        rows = self.records()
        self.assertEqual([r["target_count"] for r in rows], [1])
        self.assertEqual(len(self.native.calls), 2)  # empty DDS publication still sent
        self.assertEqual(rows[0]["targets"][0]["global_id"], self.native.calls[1]["targets"][0]["global_id"])
        self.assertNotIn("position_lla", self.fixture.bus.official[1][0][0])
        self.fixture.node.process_controls()
        self.assertEqual(self.fixture.node.diagnostics.values["output_recording"]["written_frames"], 1)
        self.assertEqual(self.fixture.node.diagnostics.values["output_recording"]["skipped_empty_packets"], 1)

    def test_dds_exception_still_propagates_but_is_not_saved(self):
        with patch.object(self.fixture.bus, "publish_official_fusion", side_effect=RuntimeError("DDS failed")):
            with self.assertRaisesRegex(RuntimeError, "DDS failed"):
                self.fixture.send(1, fixtures.radar(103000))
        self.assertEqual(self.records(), [])
        self.assertEqual(self.recorder.snapshot()["accepted_frames"], 0)

    def test_success_followed_by_native_failure_does_not_save_failed_targets(self):
        self.fixture.send(1, fixtures.radar(103000))
        self.fixture.send(2, fixtures.radar(106000, x=512))
        self.native.rc = -9
        with self.assertRaisesRegex(RuntimeError, "publish failed: -9"):
            self.fixture.send(3, fixtures.radar(109000, x=524))
        self.assertEqual([r["tick"] for r in self.records()], [2])

    def test_disk_failure_does_not_stop_official_output(self):
        self.directory.write_text("blocked")
        self.fixture.send(1, fixtures.radar(103000))
        self.fixture.send(2, fixtures.radar(106000, x=512))
        self.recorder.close()
        self.assertEqual(len(self.fixture.bus.official), 2)
        self.assertEqual(len(self.fixture.bus.official[1][0]), 1)
        self.assertGreater(self.recorder.snapshot()["write_errors"], 0)

    def test_cli_enables_recording_and_drains_on_interrupt(self):
        import dds_fusion_node as module
        with patch.object(module, "FusionOutputRecorder") as factory, \
             patch.object(module, "FusionDdsNode") as node, \
             patch.dict(os.environ, {"SB_FUSION_OUTPUT_RECORDING":"1"}), \
             patch.object(sys, "argv", ["dds_fusion_node.py"]):
            node.return_value.run.side_effect = KeyboardInterrupt
            module.main()
        factory.assert_called_once_with(None)
        node.assert_called_once_with(output_recorder=factory.return_value)
        factory.return_value.close.assert_called_once()

    def test_cli_handles_sigterm_and_optional_disable(self):
        import dds_fusion_node as module
        import signal
        for setting in ("1", "0"):
            with patch.object(module, "FusionOutputRecorder") as factory, \
                 patch.object(module, "FusionDdsNode") as node, \
                 patch.dict(os.environ, {"SB_FUSION_OUTPUT_RECORDING": setting}), \
                 patch.object(sys, "argv", ["dds_fusion_node.py"]):
                node.return_value.run.side_effect = lambda: signal.getsignal(signal.SIGTERM)(signal.SIGTERM, None)
                module.main()
                if setting == "1":
                    factory.return_value.close.assert_called_once()
                else:
                    factory.assert_not_called()
                    node.assert_called_once_with(output_recorder=None)


if __name__ == "__main__":
    unittest.main()
