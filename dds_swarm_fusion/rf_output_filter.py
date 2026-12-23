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
from rf_classification import stable_rf_target_id, valid_rid_sn

DEFAULTS = dict(enabled=True, block_unmatched=True, min_position_updates=3,
                min_hits=2, angle_gate_deg=6.5, time_tolerance_ms=1200,
                history_s=12., max_position_gap_s=4., offline_s=5.,
                azimuth_convention="east_ccw", azimuth_offset_deg=0., time_offset_ms=0.,
                min_model_confidence=.5, drone_models_by_device={},
                rid_position_enabled=False, rid_position_gate_m=75., provisional_eo_large_sources=[])
HEADER = """# 射频辅助输出判定。未命中拦截由 block_unmatched 单独控制。
# enabled 和 block_unmatched 默认均为 true。将 block_unmatched 设为 false 可仅优化类别。
# 独立于原有前9秒点数/速度/高度过滤；本模块按滚动时间窗重新判定、可恢复。
# 两次命中须来自同一射频目标、不同报文时刻和不同定位时刻；歧义不认定。
# angle_gate_deg 为辅助判定门限，不修改 BearingTracker 的 2.5° 单源门限。
# 方位约定仅用于没有 ENU 标记的旧原始量测；新输入以 azimuth_frame=enu 为准，不重复转换。
# 实装输入转换由 equipment.yaml 的 sensors.esm.processing.calibration.azimuth_convention 控制。
# corrected_time = reported_time + time_offset_ms；角偏置加在原始设备角上。
# 站址未知/无有效射频/离线时旁路，不以无证据判非无人机。0°占位和遥控端排除。
# 型号只按设备号下完整名称精确匹配；不是飞行器身份确认或分类准确率承诺。
# rid_position_enabled 使用已获准 RID 的目标经纬度核对水平位置，门限单位为米。
# provisional_eo_large_sources 仅允许指定光电独自给出的大型目标由多次唯一 RID 位置匹配复核。留空关闭。
"""


def validate(settings):
    if not isinstance(settings, dict) or set(settings) != set(DEFAULTS):
        raise ValueError("射频过滤配置字段不完整或含未知字段")
    s = copy.deepcopy(settings)
    for key in ("enabled", "block_unmatched", "rid_position_enabled"):
        if type(s[key]) is not bool:
            raise ValueError(f"{key} 必须为 true/false")
    for key, low, high in (("min_position_updates", 3, 20), ("min_hits", 2, 10)):
        if type(s[key]) is not int or not low <= s[key] <= high:
            raise ValueError(f"{key} 必须为 {low}～{high} 的整数")
    for key, low, high in (("angle_gate_deg", .1, 30), ("time_tolerance_ms", 0, 3000),
            ("history_s", 3, 60), ("max_position_gap_s", .1, 10), ("offline_s", .5, 30),
            ("azimuth_offset_deg", -180, 180), ("time_offset_ms", -10000, 10000),
            ("min_model_confidence", .01, 1), ("rid_position_gate_m", 5, 500)):
        if not isinstance(s[key], (int, float)) or finite(s[key]) is None or not low <= s[key] <= high:
            raise ValueError(f"{key} 必须为 {low}～{high} 的有限数值")
        s[key] = float(s[key])
    if s["offline_s"] > s["history_s"] or s["max_position_gap_s"] > s["history_s"]:
        raise ValueError("离线时间和最大插值间隔不能大于证据窗口")
    if s["azimuth_convention"] not in {"east_ccw", "north_cw"}:
        raise ValueError("方位约定必须为 east_ccw 或 north_cw")
    provisional = s["provisional_eo_large_sources"]
    if not isinstance(provisional, list) or any(
            not isinstance(sid, str) or not sid.startswith("eo_") or not sid[3:].isdigit()
            for sid in provisional):
        raise ValueError("provisional_eo_large_sources 仅接受具体光电设备 ID 列表")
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
        self.rid_links = {}  # Fused ID -> previously confirmed, expiring RID position link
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

    def _model_admission(self, m, device, raw_id, native, stamp, model):
        """The current input policy takes precedence over the legacy allowlist."""
        s = self.settings
        confidence = finite(m.get("confidence"))
        key = model.casefold()
        scored = confidence is not None and s["min_model_confidence"] <= confidence <= 1
        if not key or len(model.encode()) >= 32:
            return False, False, confidence
        if "rf_classification" not in m:
            allowed = {v.casefold() for v in s["drone_models_by_device"].get(device, [])}
            return scored and key in allowed, False, confidence
        e = m["rf_classification"]
        if (not isinstance(e, dict) or e.get("valid") is not True or e.get("cls") != "drone"
                or str(e.get("device_id")) != device or e.get("source_track_id") != native
                or e.get("raw_track_id", raw_id) != raw_id or e.get("timestamp_ms") != stamp
                or str(e.get("model") or "").strip(" \t\r\n\0").casefold() != key
                or finite(e.get("confidence")) != confidence):
            return False, False, confidence
        unscored = (raw_id == 0 and confidence == 0 and e.get("raw_track_id") == 0
                    and e.get("reason") == "unscored_rid_model")
        return scored or unscored, unscored, confidence

    def _ingest(self, measurements, sensors, now):
        s = self.settings
        cutoff = now - s["history_s"] * 1000
        stations = {}
        for sid, info in sensors.items():
            if (info.get("kind") != "rf_df" or info.get("enabled") is False
                    or info.get("online") is False):
                continue
            pos = info.get("pos", [])
            if info.get("station_known") is not True or not isinstance(pos, (list, tuple)) or len(pos) < 2:
                continue
            sx, sy = finite(pos[0]), finite(pos[1])
            if sx is not None and sy is not None:
                stations[sid] = (sx, sy)
        # Explicitly disabling a receiver or losing its station invalidates
        # everything. During silence alone keep its identity for a bounded
        # consistency check, but do not reuse old hits on a reconnect.
        for key in list(self.reports):
            if key[0] not in stations:
                del self.reports[key]
        for sid, bundle in measurements.items():
            if sid not in stations:
                continue
            info = sensors[sid]
            sx, sy = stations[sid]
            for m in bundle.get("meas", []):
                if m.get("fresh") is False:
                    continue
                stamp, native = finite(m.get("timestamp_ms")), m.get("track_id")
                if stamp is None or type(native) is not int or native < 0:
                    continue
                serial = str(m.get("sn_id") or "").strip()
                raw_id = m.get("raw_track_id", native)
                if type(raw_id) is not int or not 0 <= raw_id <= 0xffffffff:
                    continue
                if raw_id == 0:
                    serial = valid_rid_sn(serial)
                    rid_id = stable_rf_target_id(0, serial)
                    if not serial or native not in (0, rid_id):
                        continue
                    native = rid_id
                elif native <= 0 or raw_id != native:
                    continue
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
                device = str(info.get("device_id") or sid.rsplit("_", 1)[-1])
                drone, unscored, confidence = self._model_admission(m, device, raw_id, native, stamp, model)
                if raw_id == 0 and not drone:
                    # An arbitrary SN must not turn a status packet into live
                    # evidence capable of blocking all unrelated radar tracks.
                    self.reports.pop(key, None)
                    continue
                fix = None
                if s["rid_position_enabled"] and raw_id == 0 and m.get("rid_target_xy") is not None:
                    fix = self._rid_fix(m["rid_target_xy"], (sx, sy), angle)
                    if fix is None:
                        self.reports.pop(key, None)
                        continue
                report = dict(timestamp_ms=stamp+s["time_offset_ms"], received_ms=now,
                              source_timestamp_ms=stamp, angle=angle, pos=(sx, sy), model=model,
                              drone=drone, confidence=confidence, sensor_id=sid, native_id=native,
                              raw_id=raw_id, unscored=unscored, fix=fix)
                q = self.reports.setdefault(key, deque(maxlen=100))
                if q and (now - q[-1]["received_ms"] > s["offline_s"] * 1000
                          or stamp - q[-1]["source_timestamp_ms"] > s["offline_s"] * 1000):
                    q.clear()
                q.append(report)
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

    def _usable_reports(self, now):
        """Expose only reports whose corrected time has arrived."""
        usable = {}
        offline_ms = self.settings["offline_s"] * 1000
        for key, reports in self.reports.items():
            ready = reports if reports[-1]["timestamp_ms"] <= now else [
                r for r in reports if r["timestamp_ms"] <= now]
            if (ready and 0 <= now - ready[-1]["received_ms"] <= offline_ms
                    and now - ready[-1]["timestamp_ms"] <= offline_ms):
                usable[key] = ready
        return usable

    def _rid_fix(self, xy, station, angle):
        """Reject impossible GPS/bearing pairs, including a station fix."""
        if not isinstance(xy, (list, tuple)) or len(xy) != 2:
            return None
        x, y = map(finite, xy)
        if x is None or y is None:
            return None
        dx, dy = x-station[0], y-station[1]
        distance = math.hypot(dx, dy)
        error = angle_error(math.degrees(math.atan2(dy, dx)), angle)
        # Allow small cross-track installation offsets near the receiver.
        if distance < 10 or error > 45 or (error > self.settings["angle_gate_deg"]
                and distance * math.sin(math.radians(error)) > 15):
            return None
        return x, y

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

    def _rid_check(self, row, usable, now, identity, tail, ambiguous, last_match):
        """Check an already associated RID against current geometry without feedback.

        Only distinct observed position slots can create a link. The predicted
        state can veto an unsafe output, never supply a hit or advance a timer.
        """
        tid = row["id"]
        s = self.settings
        link = self.rid_links.get(tid)
        if ambiguous or not s["enabled"] or not s["rid_position_enabled"]:
            self.rid_links.pop(tid, None)
            return False, None
        if link:
            window_ms = 1000 * s["history_s"]
            # A fresh, isolated match can keep the previous identity under
            # review across a dropped packet. It cannot confirm a class.
            # Do not release a still-diverging coast just because its earlier
            # class confirmation expired. Live contradictions can add at most
            # one window from the most recent independent position match.
            checking = (link["disagreements"] and now-link["sampled_ms"] <= 1000*s["offline_s"])
            if (now-link["observed_ms"] > window_ms * (2 if checking else 1)
                    or (identity is not None and identity != link["identity"])):
                self.rid_links.pop(tid)
                link = None
        if tail and all(r["fix"] is not None and r["drone"] for r in tail):
            last = tail[-1]
            # The same identity must remain physically plausible across fixes.
            if (self._consistent_fixes(tail)
                    and (not link or last["timestamp_ms"] > link["confirmed_ms"])):
                link = self.rid_links[tid] = dict(identity=identity, model=last["model"].casefold(),
                    confirmed_ms=last["timestamp_ms"], sampled_ms=last["timestamp_ms"],
                    observed_ms=last["timestamp_ms"], disagreements=0)
        if not link:
            return False, None
        if link["identity"] not in usable:
            link["disagreements"] = 0
            return False, None
        current = usable[link["identity"]][-1]
        stamp = current["timestamp_ms"]
        if (not current["drone"] or current["fix"] is None or current["model"].casefold() != link["model"]):
            self.rid_links.pop(tid)
            return False, None
        if not 0 <= now-stamp <= 1000*s["offline_s"]:
            return False, None
        if (last_match and last_match["timestamp_ms"] == stamp
                and last_match["fix"] is not None and stamp > link["observed_ms"]
                and stamp-link["confirmed_ms"] <= 1000*s["history_s"]):
            # A sequence of isolated fixes can never renew the link forever.
            link["observed_ms"] = stamp
        x, y = finite(row.get("x")), finite(row.get("y"))
        if x is None or y is None:
            return False, None
        distance = math.dist(current["fix"], (x,y))
        if stamp > link["sampled_ms"]:
            if stamp-link["sampled_ms"] > 1000*s["offline_s"]:
                link["disagreements"] = 0
            link["sampled_ms"] = stamp
            if distance > s["rid_position_gate_m"]:
                link["disagreements"] += 1
            else:
                link["disagreements"] = 0
        return link["disagreements"] >= 2, distance

    def _match_reports(self, rows, usable, now, cutoff):
        s = self.settings
        matches = defaultdict(lambda: defaultdict(list))
        ambiguous = set()
        ambiguous_fixes = set()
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
                        separation = math.dist(xy[:2], r["fix"]) if r["fix"] is not None else None
                        if (delta <= s["angle_gate_deg"]
                                and (separation is None or separation <= s["rid_position_gate_m"])):
                            candidates.append((row["id"], delta, xy[2], separation))
                    if len(candidates) == 1:
                        tid, delta, slot, separation = candidates[0]
                        linked_tracks.add(tid)
                        matches[tid][key].append(dict(r, residual_deg=delta, position_slot=slot,
                                                       separation_m=separation))
                    elif len(candidates) > 1:
                        ambiguous.update(c[0] for c in candidates)
                        if r["fix"] is not None:
                            ambiguous_fixes.update(c[0] for c in candidates)
                if len(linked_tracks) > 1:
                    # A drifting identity must not sequentially confirm several
                    # radar targets within the same evidence window either.
                    ambiguous.update(linked_tracks)
                    if any(r["fix"] is not None for r in reports):
                        ambiguous_fixes.update(linked_tracks)
                    for tid in linked_tracks:
                        matches[tid].pop(key, None)
        return matches, ambiguous, ambiguous_fixes

    @staticmethod
    def _distinct_hits(group):
        unique = {r["position_slot"]: r for r in group}
        return sorted(unique.values(), key=lambda r: r["timestamp_ms"])

    def _evidence(self, groups, usable, ambiguous, ambiguous_fixes):
        # A unique confirmed position can resolve several same-bearing emitters.
        # Never rank two possible RID fixes by their distance or input order.
        positioned = {}
        for key, reports in groups.items():
            fixes = self._distinct_hits(r for r in reports if r["fix"] is not None)
            if fixes:
                positioned[key] = fixes
        if len(positioned) == 1 and not ambiguous_fixes:
            key, fixes = next(iter(positioned.items()))
            if (len(fixes) >= self.settings["min_hits"] and usable[key][-1]["fix"] is not None
                    and self._consistent_fixes(fixes[-self.settings["min_hits"]:])):
                return key, fixes, False
        if len(groups) != 1:
            return None, [], bool(groups) or ambiguous
        key, reports = next(iter(groups.items()))
        hits = self._distinct_hits(reports)
        if len(hits) >= self.settings["min_hits"] and all(r["fix"] is not None for r in hits):
            ambiguous |= not self._consistent_fixes(hits[-self.settings["min_hits"]:])
        return key, hits, ambiguous

    @staticmethod
    def _consistent_fixes(reports):
        # Conservative continuity check for an admitted aircraft: allow 20 m
        # of position jitter plus 40 m/s of motion. Never use truth in this gate.
        return (len({r["model"].casefold() for r in reports}) == 1
                and all(math.dist(a["fix"], b["fix"]) <= 20 + .04*(b["timestamp_ms"]-a["timestamp_ms"])
                        for a, b in zip(reports, reports[1:])))

    def _apply_class(self, row, tail, latest_report, anchored):
        s = self.settings
        tid = row["id"]
        # Do not lose a confirmed model between successive radar scans.
        # Only a fresh, position-consistent RID can bridge the wait.
        latest_match = tail[-1]["source_timestamp_ms"] == latest_report["source_timestamp_ms"]
        awaiting_scan = (anchored and latest_report["drone"]
            and latest_report["model"].casefold() == tail[-1]["model"].casefold()
            and 0 < latest_report["timestamp_ms"]-tail[-1]["timestamp_ms"] <= s["max_position_gap_s"]*1000
            and self.positions[tid] and latest_report["timestamp_ms"] > self.positions[tid][-1]["timestamp_ms"])
        if awaiting_scan:
            dx = float(row["x"]) - latest_report["pos"][0]
            dy = float(row["y"]) - latest_report["pos"][1]
            awaiting_scan = (math.hypot(dx, dy) >= 1
                             and angle_error(math.degrees(math.atan2(dy, dx)), latest_report["angle"])
                             <= s["angle_gate_deg"])
        if ((latest_match or awaiting_scan)
                and all(r["drone"] for r in tail) and len({r["model"].casefold() for r in tail}) == 1):
            row.update(original_cls=row["cls"], cls="drone", class_basis="rf_output_evidence",
                       rf_model_evidence=tail[-1]["model"], class_evidence=True,
                       rf_classification=dict(cls="drone", model=tail[-1]["model"],
                           sensor_id=tail[-1]["sensor_id"], source_track_id=tail[-1]["native_id"],
                           raw_track_id=tail[-1]["raw_id"], unscored=tail[-1]["unscored"],
                           timestamp_ms=tail[-1]["source_timestamp_ms"], confidence=tail[-1]["confidence"],
                           confirmation_reports=len(tail), expires_at_ms=min(
                               tail[0]["timestamp_ms"]+s["history_s"]*1000,
                               latest_report["timestamp_ms"]+s["offline_s"]*1000)))
            return True
        return False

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
        usable = self._usable_reports(now)
        self.rid_links = {tid: link for tid, link in self.rid_links.items()
                          if tid in active and link["identity"] in self.reports}
        matches, ambiguous, ambiguous_fixes = self._match_reports(rows, usable, now, cutoff)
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
            provisional = (radar and row.get("cls") == "large_target" and s["rid_position_enabled"]
                           and row.get("sole_class_source") in s["provisional_eo_large_sources"])
            points = self.position_counts.get(tid, 0)
            identity, evidence, identity_ambiguous = self._evidence(
                matches.get(tid, {}), usable, tid in ambiguous, tid in ambiguous_fixes)
            hits = len(evidence)
            confirmed = (not identity_ambiguous and points >= s["min_position_updates"]
                         and hits >= s["min_hits"])
            tail = evidence[-s["min_hits"]:] if confirmed else []
            conflict, separation = self._rid_check(row, usable, now, identity, tail,
                identity_ambiguous or not (target or provisional), evidence[-1] if evidence else None)
            anchored = separation is not None and separation <= s["rid_position_gate_m"]
            verify_large = provisional and anchored and confirmed and all(r["fix"] is not None for r in tail)
            if not s["enabled"]:
                state = "disabled"
            elif conflict:
                state = "position_conflict"
            elif not target and not verify_large:
                state = "exempt_known_or_nonradar"
            elif not usable:
                state = "bypass_no_usable_rf"
            elif points < s["min_position_updates"]:
                state = "pending_positions"
            elif identity_ambiguous:
                state = "ambiguous"
            elif confirmed:
                state = "confirmed"
            else:
                state = "pending_rf"
            blocked = bool(s["enabled"] and s["block_unmatched"] and usable
                           and (conflict or (target and state != "confirmed")))
            class_changed = False
            if (target or verify_large) and state == "confirmed":
                class_changed = self._apply_class(row, tail, usable[identity][-1], anchored)
            decision = dict(id=tid, state=state, blocked=blocked, points=points, hits=hits,
                            window_points=len(self.positions[tid]),
                            rid_separation_m=separation, position_conflict=conflict,
                            original_cls=row.get("original_cls"), unscored=evidence[-1]["unscored"] if evidence else False,
                            class_changed=class_changed, rf_model=evidence[-1]["model"] if evidence else None,
                            rf_sensor=evidence[-1]["sensor_id"] if evidence else None,
                            rf_target_id=evidence[-1]["native_id"] if evidence else None,
                            residual_deg=evidence[-1]["residual_deg"] if evidence else None)
            row["rf_output"] = decision
            decisions.append(decision)
            if blocked:
                reasons[tid] = ["rf_position_conflict" if conflict else "rf_output_unconfirmed"]
        self.last_decisions = decisions
        self.last_batch = dict(timestamp_ms=now, usable_rf_targets=len(usable), total=len(rows),
            usable_rid_positions=sum(q[-1]["fix"] is not None for q in usable.values()),
            position_conflicts=sum(d["position_conflict"] for d in decisions),
            confirmed=sum(d["state"] == "confirmed" for d in decisions),
            class_changed=sum(d["class_changed"] for d in decisions), blocked=len(reasons),
            mode="block_unmatched" if s["enabled"] and s["block_unmatched"] else "class_only" if s["enabled"] else "disabled")
        return reasons
