"""Hourly JSON archive of successfully submitted official DDS target results.

This is not a DDS wire capture or a delivery acknowledgement. No DDS APIs are
called here. After each flush .json is complete. Updates append in place, so a
concurrent reader must retry if it catches a write. Memory holds only a batch,
not an entire hour. Normal shutdown closes the JSON; abrupt power loss may
require repair of the last file's tail.
"""
from __future__ import annotations

import copy
from datetime import datetime
import json
import logging
import math
import os
from pathlib import Path
import queue
import tempfile
import threading
import time
import uuid

from json_utils import clean
from official_fusion_monitor import TYPE_NAMES, SOURCE_NAMES

LOG = logging.getLogger("fusion_output_recorder")


def _finite_json(value):
    if isinstance(value, dict):
        return {str(k): _finite_json(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_finite_json(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


class FusionOutputRecorder:
    def __init__(self, directory=None, *, flush_interval_s=1.0, queue_size=256):
        self.directory = Path(directory or os.environ.get("SB_FUSION_OUTPUT_DIR") or
                              Path(__file__).resolve().parents[1] / "output_recordings").resolve()
        if flush_interval_s <= 0 or queue_size < 1:
            raise ValueError("Recorder limits must be positive")
        self.flush_interval_s = float(flush_interval_s)
        self.file_duration_s = 3600.0
        # Only the pending batch is bounded. Neither frame count nor byte size
        # rotates a file or rejects an otherwise valid frame.
        self._batch_size = int(queue_size)
        self.session_id = uuid.uuid4().hex
        self._queue = queue.Queue(maxsize=queue_size)
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._state = dict(enabled=True, directory=str(self.directory), session_id=self.session_id,
                           accepted_frames=0, written_frames=0, dropped_frames=0,
                           skipped_empty_packets=0, skipped_unconfirmed_packets=0,
                           write_errors=0, last_error=None, current_file=None, last_saved_at=None)
        self._sequence = 0
        self._pending, self._committed = [], 0
        self._segment_started, self._path, self._created_at = None, None, None
        self._end_offset = None
        self._segment = 0
        self._dirty = False
        self._retry_at = 0.0
        self._last_log_at = -1e30
        self._thread = threading.Thread(target=self._run, name="fusion-json-writer", daemon=True)
        self._thread.start()

    def _error(self, exc, *, dropped=0, write=False):
        message = f"{type(exc).__name__}: {exc}"
        with self._lock:
            self._state["last_error"] = message
            self._state["dropped_frames"] += dropped
            self._state["write_errors"] += int(write)
        now = time.monotonic()
        if now - self._last_log_at >= 5:
            LOG.error("[融合结果保存] %s；DDS发送不受此保存错误影响", message)
            self._last_log_at = now

    def submit(self, publication, *, tick, stream_id, source_timestamp_ms, recorded_at=None):
        """Accept only a successful, nonempty publisher receipt, never raw tracks.

        'submitted' means the local native DDS publish API returned success. It
        is not a subscriber acknowledgement or a network/wire capture.
        """
        try:
            if (not isinstance(publication, dict) or
                    publication.get("topic") != "FusionMultiTarget" or
                    publication.get("dds_publish_status") != "submitted"):
                with self._lock:
                    self._state["skipped_unconfirmed_packets"] += 1
                return False
            targets = publication["targets"]
            count = publication["target_count"]
            if not isinstance(targets, list) or count != len(targets) or not 0 <= count <= 255:
                raise ValueError("invalid official DDS publication receipt")
            if not targets:
                with self._lock:
                    self._state["skipped_empty_packets"] += 1
                return False
            stamp = recorded_at or datetime.now().astimezone()
            if stamp.tzinfo is None:
                raise ValueError("recorded_at must include timezone")
            with self._lock:
                self._sequence += 1
                sequence = self._sequence
            record = _finite_json(copy.deepcopy(clean(dict(
                seq=sequence, recorded_at=stamp.isoformat(timespec="microseconds"),
                tick=tick, stream_id=stream_id, source_timestamp_ms=source_timestamp_ms,
                topic="FusionMultiTarget", dds_publish_status="submitted",
                target_count=count, targets=targets))))
            # Human-readable values derive ONLY from the encoded target fields.
            # Do not recompute GPS from internal ENU, or restore truncated rows.
            for target in record["targets"]:
                target.update(lng_deg=target["lng_e7"] / 1e7, lat_deg=target["lat_e7"] / 1e7,
                              alt_m=target["alt_dm"] / 10, speed_ms=target["speed_cms"] / 100,
                              yaw_deg=target["yaw_cdeg"] / 100,
                              pitch_deg=target["pitch_cdeg"] / 100, roll_deg=target["roll_cdeg"] / 100)
                kind, source = target["fusion_type"], target["source_mask"]
                target["type_name"] = TYPE_NAMES[kind] if 0 <= kind < len(TYPE_NAMES) else "未知"
                target["source_name"] = SOURCE_NAMES[source] if 0 <= source < len(SOURCE_NAMES) else "未知"
            with self._lock:
                if self._stop.is_set():
                    raise RuntimeError("recorder already closing")
                self._queue.put_nowait((record, time.monotonic()))
                self._state["accepted_frames"] += 1
            return True
        except Exception as exc:
            self._error(exc, dropped=1)
            return False

    def snapshot(self):
        with self._lock:
            result = dict(self._state)
        result.update(queue_frames=self._queue.qsize(), worker_alive=self._thread.is_alive(),
                      closing=self._stop.is_set(), flush_interval_s=self.flush_interval_s,
                      file_duration_s=self.file_duration_s, rotation_policy="elapsed_hour")
        return result

    def _new_segment(self, record, queued_at):
        self._segment += 1
        stamp = datetime.fromisoformat(record["recorded_at"])
        self._segment_started = queued_at
        self._created_at = record["recorded_at"]
        self._path = self.directory / (
            f"fusion_{stamp:%Y%m%d_%H%M%S_%f}_{self.session_id}_{self._segment:04d}.json")
        self._pending, self._committed = [], 0
        self._end_offset = None
        self._dirty = False

    def _append(self, record, queued_at):
        encoded = json.dumps(record, ensure_ascii=False, separators=(",", ":"),
                             allow_nan=False).encode("utf-8")
        # Elapsed capture time, not replay timestamps, calendar minutes or NTP
        # clock corrections. The first frame after an hour opens the next file.
        rotate = (self._segment_started is None or
                  queued_at - self._segment_started >= self.file_duration_s)
        if rotate:
            if self._dirty and not self._flush():
                self._error(OSError("previous hour not saved; cannot rotate JSON"), dropped=1)
                return
            self._new_segment(record, queued_at)
        if len(self._pending) >= self._batch_size and not self._flush():
            self._error(OSError("pending JSON batch full; disk unavailable"), dropped=1)
            return
        self._pending.append(encoded)
        self._dirty = True

    @staticmethod
    def _footer(count):
        return ('\n],"record_count":' + str(count) + '}\n').encode("ascii")

    @staticmethod
    def _write_all(stream, data):
        remaining = memoryview(data)
        while remaining:
            written = stream.write(remaining)
            if not written:
                raise OSError("short write while saving fusion JSON")
            remaining = remaining[written:]

    def _flush(self, *, force=False):
        if not self._dirty:
            return True
        if not force and time.monotonic() < self._retry_at:
            return False
        temporary = None
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            count = self._committed + len(self._pending)
            body = (b",\n" if self._committed else b"") + b",\n".join(self._pending)
            footer = self._footer(count)
            if self._end_offset is None:
                header = dict(format="sb-fusion-output-v2", topic="FusionMultiTarget",
                              scope="successful_official_dds_targets", session_id=self.session_id,
                              created_at=self._created_at, file_duration_s=self.file_duration_s,
                              rotation_policy="elapsed_hour",
                              notes="submitted=publisher API returned successfully, not receiver ACK; "
                                    "targets use the encoded IDs and quantized native publisher values; "
                                    "empty/failed publications omitted; not a binary DDS capture")
                prefix = (json.dumps(header, ensure_ascii=False, allow_nan=False)[:-1] +
                          ',"records":[\n').encode("utf-8")
                fd, temporary = tempfile.mkstemp(prefix=".fusion-", suffix=".tmp", dir=self.directory)
                with os.fdopen(fd, "wb", buffering=0) as stream:
                    self._write_all(stream, prefix)
                    self._write_all(stream, body)
                    self._write_all(stream, footer)
                    os.fsync(stream.fileno())
                os.replace(temporary, self._path)
                temporary = None
                end_offset = len(prefix) + len(body)
            else:
                # Replace only the short closing trailer, then append this batch
                # and a new trailer. No read/rewrite of previously saved frames.
                with self._path.open("r+b", buffering=0) as stream:
                    stream.seek(self._end_offset)
                    try:
                        self._write_all(stream, body)
                        self._write_all(stream, footer)
                        stream.truncate()
                        os.fsync(stream.fileno())
                    except Exception:
                        # Best-effort rollback to the last complete JSON. Keep
                        # the pending batch for retry without duplicating frames.
                        stream.seek(self._end_offset)
                        self._write_all(stream, self._footer(self._committed))
                        stream.truncate()
                        os.fsync(stream.fileno())
                        raise
                end_offset = self._end_offset + len(body)
            with self._lock:
                self._state["written_frames"] += len(self._pending)
                self._state["current_file"] = str(self._path)
                self._state["last_saved_at"] = datetime.now().astimezone().isoformat()
                self._state["last_error"] = None
            self._end_offset, self._committed = end_offset, count
            self._pending.clear()
            self._dirty = False
            self._retry_at = 0.0
            return True
        except Exception as exc:
            self._retry_at = time.monotonic() + self.flush_interval_s
            self._error(exc, write=True)
            return False
        finally:
            if temporary is not None:
                try:
                    os.unlink(temporary)
                except OSError:
                    pass

    def _run(self):
        deadline = 0.0
        while not self._stop.is_set() or not self._queue.empty():
            try:
                record = self._queue.get(timeout=min(.1, self.flush_interval_s))
            except queue.Empty:
                record = None
            if record is not None:
                try:
                    self._append(*record)
                except Exception as exc:
                    self._error(exc, dropped=1)
                finally:
                    self._queue.task_done()
            if time.monotonic() >= deadline:
                self._flush()
                deadline = time.monotonic() + self.flush_interval_s
        self._flush(force=True)

    def close(self, timeout=2.0):
        with self._lock:
            self._stop.set()
        self._thread.join(timeout)
        if self._thread.is_alive() or self._dirty:
            self._error(RuntimeError("shutdown before all queued frames reached disk"))
