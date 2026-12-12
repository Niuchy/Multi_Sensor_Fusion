"""RF evidence at the output boundary. No DDS I/O and no Kalman feedback.

Only independent, unambiguous reports support a radar track. RF availability is
derived from real incoming measurements, NEVER the sticky sensor `received` flag.
"""
from collections import defaultdict, deque
import copy
import math
import os
from pathlib import Path

from output_filter import ConfigStore, OutputFilter, finite

DEFAULTS = dict(enabled=True, block_unmatched=False, min_position_updates=3,
                min_hits=2, angle_gate_deg=6.5, time_tolerance_ms=1200,
                history_s=12., max_position_gap_s=4., offline_s=5.,
                azimuth_convention="east_ccw", azimuth_offset_deg=0., time_offset_ms=0.,
                min_model_confidence=.5, drone_models_by_device={})
HEADER = """# 射频辅助输出判定：只补充雷达未知类别；默认不拦截未命中航迹。
# enabled=true 开启辅助；block_unmatched=false 仅优化类别，不额外拦截 DDS。
# 独立于原有前9秒点数/速度/高度过滤；本模块按滚动时间窗重新判定、可恢复。
# 两次命中须来自同一射频目标、不同报文时刻和不同定位时刻；歧义不认定。
# angle_gate_deg 为辅助判定门限，不修改 BearingTracker 的 2.5° 单源门限。
# 方位约定仅用于没有 ENU 标记的旧原始量测；新输入以 azimuth_frame=enu 为准，不重复转换。
# 实装输入转换由 equipment.yaml 的 sensors.esm.processing.calibration.azimuth_convention 控制。
# corrected_time = reported_time + time_offset_ms；角偏置加在原始设备角上。
# 站址未知/无有效射频/离线时旁路，不以无证据判非无人机。0°占位和遥控端排除。
# 型号只按设备号下完整名称精确匹配；不是飞行器身份确认或分类准确率承诺。
"""


def validate(settings):
    if not isinstance(settings, dict) or set(settings) != set(DEFAULTS):
        raise ValueError("射频过滤配置字段不完整或含未知字段")
    s = copy.deepcopy(settings)
    for key in ("enabled", "block_unmatched"):
        if type(s[key]) is not bool:
            raise ValueError(f"{key} 必须为 true/false")
    for key, low, high in (("min_position_updates", 3, 20), ("min_hits", 2, 10)):
        if type(s[key]) is not int or not low <= s[key] <= high:
            raise ValueError(f"{key} 必须为 {low}～{high} 的整数")
    for key, low, high in (("angle_gate_deg", .1, 30), ("time_tolerance_ms", 0, 3000),
            ("history_s", 3, 60), ("max_position_gap_s", .1, 10), ("offline_s", .5, 30),
            ("azimuth_offset_deg", -180, 180), ("time_offset_ms", -10000, 10000),
            ("min_model_confidence", .01, 1)):
        if not isinstance(s[key], (int, float)) or finite(s[key]) is None or not low <= s[key] <= high:
            raise ValueError(f"{key} 必须为 {low}～{high} 的有限数值")
        s[key] = float(s[key])
    if s["offline_s"] > s["history_s"] or s["max_position_gap_s"] > s["history_s"]:
        raise ValueError("离线时间和最大插值间隔不能大于证据窗口")
    if s["azimuth_convention"] not in {"east_ccw", "north_cw"}:
        raise ValueError("方位约定必须为 east_ccw 或 north_cw")
    models = s["drone_models_by_device"]
    if not isinstance(models, dict) or len(models) > 32:
        raise ValueError("无人机型号须按设备号配置")
    for device, names in models.items():
        if not isinstance(device, str) or not device.isdigit() or not isinstance(names, list) or len(names) > 40:
            raise ValueError("型号配置须为设备号字符串到完整型号列表")
        for name in names:
            if (not isinstance(name, str) or not name.strip() or len(name.encode()) >= 32
                    or "*" in name or "control" in name.casefold() or "遥控" in name):
                raise ValueError("只接受未截断的完整飞行器型号，禁止通配符和遥控端")
    return s


def angle_error(a, b):
    return abs((a - b + 180) % 360 - 180)


class RFOutputFilter(OutputFilter):
    command_name = "rf_output_filter_apply"

    def __init__(self, path=None):
        path = path or os.environ.get("SB_RF_OUTPUT_FILTER_CONFIG") or Path(__file__).resolve().parents[1] / "configs/rf_output_filter.yaml"
        super().__init__(store=ConfigStore(path, defaults=DEFAULTS, validator=validate, header=HEADER))
        self.reset()

    def reset(self):
        self.positions = {}
        self.position_counts = {}
        self.last_position_stamp = {}
        self.reports = {}  # (device, native target ID, serial) -> bounded deque
        self.last_ingested = {}
        self.last_time = None
        self.last_decisions = []
        self.last_batch = None

    def command(self, cmd):
        revision = self.revision
        handled = super().command(cmd)
        if self.revision != revision:
            # Do not reuse evidence evaluated under a different angle/time policy.
            self.reset()
        return handled

    def snapshot(self):
        result = super().snapshot()
        result.pop("filter_window_s", None)
        result["filter_window_policy"] = "rolling_rf_evidence"
        return result

    def _ingest(self, measurements, sensors, now):
        s = self.settings
        cutoff = now - s["history_s"] * 1000
        for sid, bundle in measurements.items():
            info = sensors.get(sid, {})
            if info.get("kind") != "rf_df" or info.get("enabled") is False:
                continue
            pos = info.get("pos", [])
            if info.get("station_known") is not True or not isinstance(pos, (list, tuple)) or len(pos) < 2:
                continue
            sx, sy = finite(pos[0]), finite(pos[1])
            if sx is None or sy is None:
                continue
            for m in bundle.get("meas", []):
                if m.get("fresh") is False:
                    continue
                stamp, native = finite(m.get("timestamp_ms")), m.get("track_id")
                if stamp is None or type(native) is not int or native <= 0:
                    continue
                serial = str(m.get("sn_id") or "").strip()
                key = (sid, native, serial)
                native_key = (sid, native)
                # Native timestamp dedup remains active when a report is invalid.
                if stamp <= self.last_ingested.get(native_key, -math.inf):
                    continue
                if stamp > now + 1 or stamp < cutoff:
                    continue
                self.last_ingested[native_key] = stamp
                # A native ID reassigned to a different serial is not continuity
                # of the old aircraft's model evidence.
                for previous in list(self.reports):
                    if previous[:2] == native_key and previous != key:
                        del self.reports[previous]
                model = str(m.get("model") or "").strip(" \t\r\n\0")
                model_key = model.casefold()
                invalid_model = ("control" in model_key or "遥控" in model_key or
                                 model_key in {"12345", "fanshuang-freqdetect"})
                raw = finite(m.get("raw_azimuth_deg"))
                if raw is None:
                    az = finite(m.get("az"))
                    raw = math.degrees(az) if az is not None else None
                if (raw is None or raw == 0 or abs(raw) > 360 or m.get("angle_valid") is False
                        or invalid_model):
                    self.reports.pop(key, None)
                    continue
                if m.get("azimuth_frame") == "enu":
                    normalized = finite(m.get("az"))
                    convention = m.get("raw_azimuth_convention")
                    if normalized is None or convention not in {"north_cw", "east_ccw"}:
                        self.reports.pop(key, None)
                        continue
                    # The tracker/UI already use this ENU angle. A legacy UI
                    # convention setting must not convert or reinterpret it.
                    sign = -1 if convention == "north_cw" else 1
                    angle = math.degrees(normalized) + sign*s["azimuth_offset_deg"]
                else:
                    angle = raw + s["azimuth_offset_deg"]
                    if s["azimuth_convention"] == "north_cw":
                        angle = 90 - angle
                confidence = finite(m.get("confidence"))
                device = str(info.get("device_id") or sid.rsplit("_", 1)[-1])
                allowed = {v.casefold() for v in s["drone_models_by_device"].get(device, [])}
                drone = (model_key in allowed and len(model.encode()) < 32 and
                         confidence is not None and s["min_model_confidence"] <= confidence <= 1)
                if "rf_classification" in m:
                    # Current input-node admission (rf_devices.yaml) is
                    # authoritative. A denied device/model MUST NOT fall back
                    # to the output panel's legacy raw-message allowlist.
                    admitted = m["rf_classification"]
                    drone = (isinstance(admitted, dict) and admitted.get("valid") is True
                             and admitted.get("cls") == "drone"
                             and str(admitted.get("device_id")) == device
                             and admitted.get("source_track_id") == native
                             and admitted.get("timestamp_ms") == stamp
                             and str(admitted.get("model") or "").strip(" \t\r\n\0").casefold() == model_key
                             and len(model.encode()) < 32 and confidence is not None
                             and s["min_model_confidence"] <= confidence <= 1
                             and finite(admitted.get("confidence")) == confidence)
                report = dict(timestamp_ms=stamp+s["time_offset_ms"], received_ms=now,
                              source_timestamp_ms=stamp, angle=angle, pos=(sx, sy), model=model,
                              drone=drone, confidence=confidence, sensor_id=sid, native_id=native)
                self.reports.setdefault(key, deque(maxlen=100)).append(report)
        for key in list(self.reports):
            q = self.reports[key]
            while q and (q[0]["received_ms"] < cutoff or q[0]["timestamp_ms"] < cutoff):
                q.popleft()
            if not q:
                del self.reports[key]
        self.last_ingested = {key: t for key, t in self.last_ingested.items() if t >= cutoff}
        # Bound memory for noisy/hostile device IDs; oldest entries are discarded.
        while len(self.reports) > 128:
            del self.reports[next(iter(self.reports))]
        while len(self.last_ingested) > 10000:
            del self.last_ingested[next(iter(self.last_ingested))]

    def _position_at(self, points, stamp):
        if not points:
            return None
        s = self.settings
        nearest = min(points, key=lambda p: abs(p["timestamp_ms"]-stamp))
        slot = nearest["timestamp_ms"]
        for a, b in zip(points, list(points)[1:]):
            dt = b["timestamp_ms"] - a["timestamp_ms"]
            if a["timestamp_ms"] <= stamp <= b["timestamp_ms"] and 0 < dt <= s["max_position_gap_s"]*1000:
                w = (stamp-a["timestamp_ms"])/dt
                return (a["x"]+w*(b["x"]-a["x"]), a["y"]+w*(b["y"]-a["y"]), slot)
        if abs(slot-stamp) <= s["time_tolerance_ms"]:
            return nearest["x"], nearest["y"], slot
        return None  # No long-gap interpolation or unconstrained extrapolation.

    def evaluate(self, rows, measurements, sensors, timestamp_ms):
        now = finite(timestamp_ms)
        if now is None:
            now = 0.
        if self.last_time is not None and now < self.last_time:
            self.reset()
        self.last_time = now
        s = self.settings
        cutoff = now-s["history_s"]*1000
        active = {row["id"] for row in rows}
        self.positions = {key: value for key, value in self.positions.items() if key in active}
        self.position_counts = {key: value for key, value in self.position_counts.items() if key in active}
        self.last_position_stamp = {key: value for key, value in self.last_position_stamp.items() if key in active}
        for row in rows:
            q = self.positions.setdefault(row["id"], deque(maxlen=256))
            p = row.get("position_observation") or {}
            stamp, x, y = (finite(p.get(k)) for k in ("timestamp_ms", "x", "y"))
            if (stamp is not None and x is not None and y is not None and cutoff <= stamp <= now+1
                    and stamp > self.last_position_stamp.get(row["id"], -math.inf)):
                q.append(dict(timestamp_ms=stamp, x=x, y=y))
                self.last_position_stamp[row["id"]] = stamp
                self.position_counts[row["id"]] = self.position_counts.get(row["id"], 0) + 1
            while q and q[0]["timestamp_ms"] < cutoff:
                q.popleft()
        self._ingest(measurements, sensors, now)
        # Only live, configured devices with usable measurements enable hard filtering.
        usable = {key: q for key, q in self.reports.items()
                  if q and now-q[-1]["received_ms"] <= s["offline_s"]*1000
                  and sensors.get(key[0], {}).get("station_known") is True
                  and sensors.get(key[0], {}).get("enabled") is not False}
        matches = defaultdict(lambda: defaultdict(list))
        ambiguous = set()
        if s["enabled"]:
            for key, reports in usable.items():
                linked_tracks = set()
                for r in reports:
                    if not cutoff <= r["timestamp_ms"] <= now:
                        continue
                    candidates = []
                    for row in rows:
                        points = self.positions[row["id"]]
                        xy = self._position_at(points, r["timestamp_ms"])
                        if xy is None:
                            continue
                        dx, dy = xy[0]-r["pos"][0], xy[1]-r["pos"][1]
                        if math.hypot(dx, dy) < 1:
                            continue
                        delta = angle_error(math.degrees(math.atan2(dy, dx)), r["angle"])
                        if delta <= s["angle_gate_deg"]:
                            candidates.append((row["id"], delta, xy[2]))
                    if len(candidates) == 1:
                        tid, delta, slot = candidates[0]
                        linked_tracks.add(tid)
                        matches[tid][key].append(dict(r, residual_deg=delta, position_slot=slot))
                    elif len(candidates) > 1:
                        ambiguous.update(c[0] for c in candidates)
                if len(linked_tracks) > 1:
                    # A drifting identity must not sequentially confirm several
                    # radar targets within the same evidence window either.
                    ambiguous.update(linked_tracks)
                    for tid in linked_tracks:
                        matches[tid].pop(key, None)
        reasons, decisions = {}, []
        for row in rows:
            tid = row["id"]
            # Core RF fallback is evidence, not an independently known class.
            # It cannot exempt a radar track from the new 3-position/2-hit
            # policy or bypass the UI switch. Keep it explicitly as diagnostics.
            if row.get("class_basis") == "rf_model":
                row["rf_core_classification"] = row.pop("rf_classification", None)
                row.update(cls="unknown", class_evidence=False, class_basis="none")
            radar = "radar" in row.get("sources", []) or any(str(v).startswith("radar") for v in row.get("sensor_ids", []))
            target = radar and row.get("cls") == "unknown"
            points = self.position_counts.get(tid, 0)
            identity_hits = matches.get(tid, {})
            # Several plausible RF identities cannot provide a unique class attribution.
            identity_ambiguous = len(identity_hits) > 1
            evidence = next(iter(identity_hits.values())) if len(identity_hits) == 1 else []
            unique = {}
            for r in evidence:
                unique[r["position_slot"]] = r
            evidence = sorted(unique.values(), key=lambda r: r["timestamp_ms"])
            hits = len(evidence)
            confirmed = points >= s["min_position_updates"] and hits >= s["min_hits"]
            if not s["enabled"]:
                state = "disabled"
            elif not target:
                state = "exempt_known_or_nonradar"
            elif not usable:
                state = "bypass_no_usable_rf"
            elif points < s["min_position_updates"]:
                state = "pending_positions"
            elif identity_ambiguous or (tid in ambiguous and not confirmed):
                state = "ambiguous"
            elif confirmed:
                state = "confirmed"
            else:
                state = "pending_rf"
            blocked = bool(s["enabled"] and s["block_unmatched"] and target and usable and state != "confirmed")
            class_changed = False
            if target and state == "confirmed":
                tail = evidence[-s["min_hits"]:]
                identity = next(iter(identity_hits))
                latest_report = usable[identity][-1]
                if (tail[-1]["source_timestamp_ms"] == latest_report["source_timestamp_ms"]
                        and all(r["drone"] for r in tail) and len({r["model"].casefold() for r in tail}) == 1):
                    row.update(cls="drone", class_basis="rf_output_evidence", original_cls="unknown",
                               rf_model_evidence=tail[-1]["model"], class_evidence=True,
                               rf_classification=dict(cls="drone", model=tail[-1]["model"],
                                   sensor_id=tail[-1]["sensor_id"], source_track_id=tail[-1]["native_id"],
                                   timestamp_ms=tail[-1]["source_timestamp_ms"], confidence=tail[-1]["confidence"],
                                   confirmation_reports=len(tail), expires_at_ms=tail[-1]["timestamp_ms"]+s["history_s"]*1000))
                    class_changed = True
            decision = dict(id=tid, state=state, blocked=blocked, points=points, hits=hits,
                            window_points=len(self.positions[tid]),
                            class_changed=class_changed, rf_model=evidence[-1]["model"] if evidence else None,
                            rf_sensor=evidence[-1]["sensor_id"] if evidence else None,
                            rf_target_id=evidence[-1]["native_id"] if evidence else None,
                            residual_deg=evidence[-1]["residual_deg"] if evidence else None)
            row["rf_output"] = decision
            decisions.append(decision)
            if blocked:
                reasons[tid] = ["rf_output_unconfirmed"]
        self.last_decisions = decisions
        self.last_batch = dict(timestamp_ms=now, usable_rf_targets=len(usable), total=len(rows),
            confirmed=sum(d["state"] == "confirmed" for d in decisions),
            class_changed=sum(d["class_changed"] for d in decisions), blocked=len(reasons),
            mode="block_unmatched" if s["enabled"] and s["block_unmatched"] else "class_only" if s["enabled"] else "disabled")
        return reasons
