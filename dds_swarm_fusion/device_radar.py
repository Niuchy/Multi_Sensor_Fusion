"""Radar L2 identity continuity without refiltering device positions.

``id`` is stable locally; source_track_id/raw_track_id retain the device ID.
Only real reports can confirm a handover. Extrapolation is never real evidence.
"""
from collections import Counter, deque
from dataclasses import dataclass, fields
from itertools import groupby
import math

import numpy as np
from scipy.optimize import linear_sum_assignment
from tracking import CVTrack


def finite(value, default=None):
    try:
        value = float(value)
        return value if math.isfinite(value) else default
    except (TypeError, ValueError, OverflowError):
        return default


@dataclass(frozen=True)
class RadarTrackingPolicy:
    scan_period_s: float = 3.0
    timeout_s: float = 12.0
    max_gap_s: float = 9.0
    relink_window_s: float = 9.0
    relink_hits: int = 2
    relink_min_span_s: float = 1.5
    min_position_gate_m: float = 30.0
    max_position_gate_m: float = 120.0
    gate_sigma: float = 3.0
    position_growth_mps: float = 8.0
    max_speed_mps: float = 150.0
    max_velocity_delta_mps: float = 35.0
    ambiguity_margin: float = 0.15
    max_report_age_s: float = 1.0
    retired_id_grace_s: float = 6.0
    motion_window: int = 5
    jump_confirm_hits: int = 2

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or finite(value) is None or value < 0):
                raise ValueError(f"Invalid radar tracker {field.name}")
        if (any(not isinstance(getattr(self, name), int) or not 2 <= getattr(self, name) <= 16
                for name in ("relink_hits", "motion_window", "jump_confirm_hits"))
                or not 0 < self.scan_period_s <= self.max_gap_s
                or not 0 < self.relink_min_span_s < self.relink_window_s
                or not 0 < self.relink_window_s <= self.max_gap_s < self.timeout_s
                or not 0 < self.min_position_gate_m <= self.max_position_gate_m
                or self.gate_sigma <= 0 or self.max_speed_mps <= 0
                or self.max_velocity_delta_mps <= 0 or self.max_report_age_s <= 0
                or not 0 < self.ambiguity_margin < 1):
            raise ValueError("Inconsistent radar tracker settings")


class DeviceRadarTracker:
    def __init__(self, dt=0.5, timeout_s=None, sig_r=15.0, *, settings=None,
                 sig_az=math.radians(0.3), sig_el=math.radians(0.85)):
        options = dict(settings or {})
        if timeout_s is not None:
            options["timeout_s"] = timeout_s
        self.policy = RadarTrackingPolicy(**options)
        self.dt = dt
        self.timeout_s = self.policy.timeout_s
        self.sig_r, self.sig_az, self.sig_el = sig_r, sig_az, sig_el
        if any(finite(v) is None or v <= 0 for v in (sig_r, sig_az, sig_el)):
            raise ValueError("Radar measurement sigmas must be positive")
        self.entries = {}  # Stable local ID -> state, never device ID -> state.
        self.pending = {}  # Stable local ID -> candidate trajectory, not raw ID.
        self.suspects = {}  # Same-ID outliers; never exported before confirmation.
        self.seen = {}
        self.retired = {}
        self.now_ms = 0
        self.counters = Counter()
        self.events = deque(maxlen=50)

    def _event(self, reason, raw=None, ident=None):
        self.counters[reason] += 1
        self.events.append(dict(reason=reason, raw_track_id=raw, id=ident,
                                timestamp_ms=self.now_ms))

    def _normalize(self, source):
        raw = source.get("track_id")
        stamp = finite(source.get("timestamp_ms", self.now_ms))
        x, y = finite(source.get("x")), finite(source.get("y"))
        if (isinstance(raw, bool) or not isinstance(raw, int) or not 0 <= raw <= 0xFFFFFFFF
                or stamp is None or x is None or y is None
                or source.get("fresh", True) not in (True, False, 0, 1)):
            self._event("invalid")
            return None
        if not 0 <= self.now_ms - stamp <= self.policy.max_report_age_s * 1000:
            self._event("stale", raw)
            return None
        if stamp <= self.seen.get(raw, -math.inf):
            self._event("duplicate", raw)
            return None
        self.seen[raw] = stamp
        m = dict(source, track_id=raw, timestamp_ms=stamp, x=x, y=y,
                 z=finite(source.get("z")), fresh=bool(source.get("fresh", True)))
        m["r"] = max(0., finite(source.get("r"), 0.))
        confidence = finite(source.get("cls_conf"), 0.)
        m["cls_conf"] = confidence if 0 <= confidence <= 1 else 0.
        return m

    def _sigma(self, m):
        return max(self.sig_r, m["r"] * self.sig_az)

    def _z_sigma(self, m):
        return max(15., m["r"] * self.sig_el)

    @property
    def scan_interval_ms(self):
        # No scan number is supplied by this protocol. Allow scan-time jitter,
        # but do not treat sub-scan packets as independent confirmations.
        return self.policy.scan_period_s * 750

    def _motion(self, history):
        """Robust private prediction; exported L2 coordinates stay untouched."""
        history = list(history)[-self.policy.motion_window:]
        slopes, vertical = [], []
        for i, a in enumerate(history):
            for b in history[i+1:]:
                dt_ms = b["timestamp_ms"] - a["timestamp_ms"]
                if dt_ms < self.scan_interval_ms:
                    continue
                slopes.append([(b[k]-a[k])*1000/dt_ms for k in ("x", "y")])
                if a["z"] is not None and b["z"] is not None:
                    vertical.append((b["z"]-a["z"])*1000/dt_ms)
        velocity = np.median(slopes, axis=0) if slopes else np.zeros(2)
        vz = float(np.median(vertical)) if vertical else 0.
        latest = history[-1]
        projected = [np.array([h["x"], h["y"]]) + velocity *
                     ((latest["timestamp_ms"]-h["timestamp_ms"])/1000) for h in history]
        z_projected = [h["z"] + vz*((latest["timestamp_ms"]-h["timestamp_ms"])/1000)
                       for h in history if h["z"] is not None]
        return (np.median(projected, axis=0), velocity,
                float(np.median(z_projected)) if z_projected else None, vz, bool(slopes))

    def _candidate(self, e, m, cross=False):
        p = self.policy
        # Real reports are compared to real history, not a drifting extrapolator.
        anchor = e["real_measurement"] if m["fresh"] and e["hits"] else e["measurement"]
        elapsed = (m["timestamp_ms"] - anchor["timestamp_ms"]) / 1000
        if not 0 < elapsed <= (p.relink_window_s if cross else p.max_gap_s):
            return None
        xy = np.array([m["x"], m["y"]])
        previous = np.array([anchor["x"], anchor["y"]])
        if np.linalg.norm(xy - previous) / elapsed > p.max_speed_mps:
            return None
        sigma = math.hypot(self._sigma(anchor), self._sigma(m))
        gate = min(p.max_position_gate_m, max(p.min_position_gate_m,
                   p.gate_sigma * sigma + p.position_growth_mps * elapsed))
        if m["fresh"] and e["hits"]:
            prediction, velocity, predicted_z, vz, known_velocity = e["motion"]
        else:
            prediction, velocity = previous, e["velocity"]
            predicted_z, vz, known_velocity = anchor.get("z"), 0., e["reports"] >= 2
        if not known_velocity:
            # A single position gives a reachable region, not zero velocity.
            # Cross-ID bootstrap is still provisional until later scans agree.
            gate = max(gate, p.max_speed_mps * elapsed)
        residual = np.linalg.norm(xy - prediction - velocity * elapsed)
        if residual > gate:
            return None
        if cross and known_velocity:
            delta = np.linalg.norm((xy - previous) / elapsed - velocity)
            if delta > p.max_velocity_delta_mps + sigma / elapsed:
                return None
        score = float(residual / gate)
        if anchor.get("z") is not None and m.get("z") is not None:
            zg = min(p.max_position_gate_m, max(p.min_position_gate_m,
                     p.gate_sigma * math.hypot(self._z_sigma(anchor), self._z_sigma(m))
                     + p.position_growth_mps * elapsed))
            dz = abs(m["z"] - predicted_z - vz * elapsed)
            if dz > zg:
                return None
            score = max(score, dz / zg)
        return score

    def _accept(self, e, m):
        previous = e["measurement"]
        elapsed = (m["timestamp_ms"] - previous["timestamp_ms"]) / 1000
        xy = np.array([m["x"], m["y"]])
        display_velocity = (xy - e["xy"]) / elapsed if elapsed > 0 else np.zeros(2)
        if m["fresh"]:
            previous_real = e["real_measurement"]
            if previous_real is not None:
                dt = (m["timestamp_ms"] - previous_real["timestamp_ms"]) / 1000
                e["real_velocity"] = (xy - np.array([previous_real["x"], previous_real["y"]])) / dt
                e["real_vz"] = ((m["z"] - previous_real["z"]) / dt
                                  if m["z"] is not None and previous_real["z"] is not None else 0.)
            e["real_measurement"] = m
            # Do not let a burst fill the motion window with one scan's points.
            if e["history"] and m["timestamp_ms"]-e["history"][-1]["timestamp_ms"] < self.scan_interval_ms:
                e["history"][-1] = m
            else:
                e["history"].append(m)
            e["motion"] = self._motion(e["history"])
            e["hits"] += 1
            e["last_measurement_ms"] = m["timestamp_ms"]
            display_velocity = e["real_velocity"]
        e.update(measurement=m, xy=xy, velocity=display_velocity,
                 timestamp_ms=m["timestamp_ms"], source_track_id=m["track_id"],
                 new_report=True, source_fresh=m["fresh"], reports=e["reports"] + 1)

    def _birth(self, m):
        ident = CVTrack._next
        CVTrack._next += 1
        e = dict(id=ident, measurement=m, xy=np.array([m["x"], m["y"]]),
                 velocity=np.zeros(2), real_velocity=np.zeros(2), real_vz=0.,
                 history=deque(maxlen=self.policy.motion_window), motion=None,
                 real_measurement=None, hits=0, reports=0, last_measurement_ms=None)
        self._accept(e, m)
        self.entries[ident] = e
        self._event("births", m["track_id"], ident)

    def _provisional(self, e, q):
        return dict(e, measurement=q["measurement"], real_measurement=q["measurement"],
                    history=q["history"], motion=q["motion"], hits=len(q["history"]))

    def _link_cost(self, e, m):
        cost = self._candidate(e, m, cross=True)
        q = self.pending.get(e["id"])
        elapsed = (m["timestamp_ms"]-e["timestamp_ms"])/1000
        if cost is None and q and 0 <= elapsed*1000 < self.scan_interval_ms:
            # A late competing packet in the accepted scan is not another birth
            # or confirmation. Let the candidate state record the conflict.
            delta = np.linalg.norm(np.array([m["x"], m["y"]])-e["xy"]-e["velocity"]*elapsed)
            z = e["measurement"]["z"]
            if (delta <= self.policy.min_position_gate_m and (z is None or m["z"] is None
                    or abs(z-m["z"]) <= self.policy.min_position_gate_m)):
                cost = float(delta/self.policy.min_position_gate_m)
        # Bootstrap a trajectory even if every scan uses a different raw ID.
        # A provisional velocity cannot override established real motion or
        # extend the handover window from the last accepted real measurement.
        if (cost is None and q and not e["motion"][-1]
                and m["timestamp_ms"] >= q["blocked_until_ms"]
                and 0 < m["timestamp_ms"]-e["last_measurement_ms"] <= self.policy.relink_window_s*1000):
            cost = self._candidate(self._provisional(e, q), m, cross=True)
        return cost

    def _new_candidate(self, e, m, *, seed=True):
        history = deque(e["history"] if seed else [], maxlen=self.policy.motion_window)
        history.append(m)
        return dict(id=e["id"], first_ms=m["timestamp_ms"], last_ms=m["timestamp_ms"],
                    last_seen_ms=m["timestamp_ms"], last_raw=m["track_id"], hits=1,
                    measurement=m, history=history, motion=self._motion(history),
                    blocked_until_ms=0., confirmed=False)

    def _advance_candidate(self, e, q, m, *, seed=True):
        """Count distinct scans, preserve trajectory identity across raw IDs."""
        stamp, raw = m["timestamp_ms"], m["track_id"]
        if q is None or stamp-q["last_seen_ms"] > self.policy.scan_period_s*1500:
            return self._new_candidate(e, m, seed=seed), False
        if raw != q["last_raw"] and stamp-q["last_seen_ms"] < self.scan_interval_ms:
            q["blocked_until_ms"] = stamp+self.scan_interval_ms
            q["confirmed"], q["hits"] = False, 0
            self._event("association_ambiguous", raw, e["id"])
        q["last_seen_ms"], q["last_raw"] = stamp, raw
        if stamp < q["blocked_until_ms"]:
            return q, False
        if q["hits"] == 0:
            return self._new_candidate(e, m, seed=seed), False
        if stamp-q["last_ms"] < self.scan_interval_ms:
            return q, False  # Burst/alias reports are not independent scans.
        if (stamp-q["last_ms"] > self.policy.scan_period_s*1500
                or self._candidate(self._provisional(e, q), m, cross=True) is None):
            return self._new_candidate(e, m, seed=seed), False
        q.update(last_ms=stamp, measurement=m, hits=min(16, q["hits"]+1))
        q["history"].append(m)
        q["motion"] = self._motion(q["history"])
        return q, True

    def _handover(self, e, m):
        raw, stamp = m["track_id"], m["timestamp_ms"]
        if not m["fresh"]:
            self._event("extrapolated_relink", raw, e["id"])
            return
        q, advanced = self._advance_candidate(e, self.pending.get(e["id"]), m)
        self.pending[e["id"]] = q
        if (not advanced or q["hits"] < self.policy.relink_hits
                or stamp-q["first_ms"] < self.policy.relink_min_span_s*1000):
            self._event("relink_pending", raw, e["id"])
            return
        aliases = {h["track_id"] for h in q["history"]} | {e["source_track_id"]}
        for previous_raw in aliases - {raw}:
            self.retired[previous_raw] = (e["id"], stamp+self.policy.retired_id_grace_s*1000)
        self._accept(e, m)
        self.suspects.pop(e["id"], None)
        # Keep this trajectory: another raw ID next scan need not start again.
        q["confirmed"] = True
        self._event("id_relinked", raw, e["id"])

    def _quarantine(self, e, m):
        """A single same-ID outlier neither splits nor updates a live track."""
        self.pending.pop(e["id"], None)
        if not m["fresh"]:
            self._event("extrapolated_jump", m["track_id"], e["id"])
            return
        q, advanced = self._advance_candidate(e, self.suspects.get(e["id"]), m, seed=False)
        self.suspects[e["id"]] = q
        if (advanced and q["hits"] >= self.policy.jump_confirm_hits
                and m["timestamp_ms"]-q["first_ms"] >= self.policy.relink_min_span_s*1000):
            self.suspects.pop(e["id"], None)
            self._event("id_reused_or_jump", m["track_id"], e["id"])
            self._birth(m)  # Only the current report supplies new-target evidence.
        else:
            self._event("jump_pending", m["track_id"], e["id"])

    def _process_group(self, measurements):
        # Snapshot first: distinct new IDs reported together must remain distinct.
        entries = list(self.entries.values())
        present = {m["track_id"] for m in measurements}
        owners = {e["source_track_id"]: e for e in entries}
        costs = np.full((len(entries), len(measurements)), 1e6)
        suppressed = set()
        for j, m in enumerate(measurements):
            raw = m["track_id"]
            retired = self.retired.get(raw)
            if retired and retired[0] in self.entries:
                retired_entry = self.entries[retired[0]]
                same_time = m["timestamp_ms"] == retired_entry["timestamp_ms"]
                alias = (same_time and np.linalg.norm(
                    np.array([m["x"], m["y"]]) - retired_entry["xy"]) <= self.policy.min_position_gate_m
                    and (m["z"] is None or retired_entry["measurement"]["z"] is None
                         or abs(m["z"] - retired_entry["measurement"]["z"]) <= self.policy.min_position_gate_m))
                if alias or self._candidate(retired_entry, m, cross=True) is not None:
                    suppressed.add(j)
                    self._event("retired_raw_id", raw, retired[0])
                    continue
            for i, e in enumerate(entries):
                if raw in owners and owners[raw] is not e:
                    continue  # A reused raw ID belongs only to its latest generation.
                cross = raw != e["source_track_id"]
                if cross and (raw in owners or e["source_track_id"] in present
                        or e["hits"] < 1
                        or (m["timestamp_ms"]-e["timestamp_ms"] < self.scan_interval_ms
                            and e["id"] not in self.pending)):
                    continue
                cost = self._link_cost(e, m) if cross else self._candidate(e, m)
                if cost is not None:
                    costs[i, j] = cost
        # Near ties precede assignment. Explained losers cannot birth ghosts.
        explained = {j for j in range(len(measurements)) if np.any(costs[:, j] < 1e6)}
        blocked_rows, blocked_cols = set(), set()
        for i in range(len(entries)):
            valid = sorted(costs[i][costs[i] < 1e6])
            if len(valid) > 1 and valid[1] - valid[0] < self.policy.ambiguity_margin:
                blocked_rows.add(i)
        for j in range(len(measurements)):
            valid = sorted(costs[:, j][costs[:, j] < 1e6])
            if len(valid) > 1 and valid[1] - valid[0] < self.policy.ambiguity_margin:
                blocked_cols.add(j)
        ambiguous = blocked_cols | {j for i in blocked_rows
                                    for j in range(len(measurements)) if costs[i, j] < 1e6}
        for i, e in enumerate(entries):
            if any(costs[i, j] < 1e6 for j in ambiguous):
                self.pending.pop(e["id"], None)
        for j in ambiguous:
            self._event("association_ambiguous", measurements[j]["track_id"])
        for i in blocked_rows:
            costs[i, :] = 1e6
        for j in ambiguous:
            costs[:, j] = 1e6
        used = set()
        if entries and measurements:
            ii, jj = linear_sum_assignment(costs)
            for i, j in zip(ii, jj):
                if costs[i, j] >= 1e6:
                    continue
                e, m = entries[i], measurements[j]
                used.add(j)
                if e["source_track_id"] == m["track_id"]:
                    # Old-ID activity cancels a pending takeover, even extrapolation.
                    self.pending.pop(e["id"], None)
                    if m["fresh"]:
                        self.suspects.pop(e["id"], None)
                    self._accept(e, m)
                else:
                    self._handover(e, m)
        for j, m in enumerate(measurements):
            if j not in used and j not in explained and j not in suppressed:
                owner = owners.get(m["track_id"])
                anchor = None if owner is None else owner["last_measurement_ms"]
                if anchor is not None and m["timestamp_ms"]-anchor <= self.policy.max_gap_s*1000:
                    self._quarantine(owner, m)
                    continue
                if owner:
                    self.pending.pop(owner["id"], None)
                    self.suspects.pop(owner["id"], None)
                    self._event("id_reused_or_jump", m["track_id"], owner["id"])
                self._birth(m)

    def process(self, radar_meas, timestamp_ms):
        for e in self.entries.values():
            e["new_report"] = False
        now = finite(timestamp_ms)
        if now is None or now < self.now_ms:
            self._event("invalid_clock")
            return
        self.now_ms = now
        alive = {i: e for i, e in self.entries.items()
                 if now - e["timestamp_ms"] < self.timeout_s * 1000}
        self.counters["expired"] += len(self.entries) - len(alive)
        self.entries = alive
        self.seen = {r: t for r, t in self.seen.items() if now - t <= self.timeout_s * 2000}
        self.retired = {r: v for r, v in self.retired.items() if v[0] in alive and now < v[1]}
        self.pending = {r: q for r, q in self.pending.items() if q["id"] in alive
                        and now - q["last_seen_ms"] <= self.policy.scan_period_s * 1500}
        self.suspects = {i: q for i, q in self.suspects.items() if i in alive
                         and now-q["last_seen_ms"] <= self.policy.scan_period_s*1500}
        records = []
        for source in sorted(radar_meas.get("meas", []),
                             key=lambda m: finite(m.get("timestamp_ms"), now)):
            m = self._normalize(source)
            if m is not None:
                records.append(m)
        for _, group in groupby(records, key=lambda m: m["timestamp_ms"]):
            self._process_group(list(group))

    def export(self):
        rows = []
        for e in self.entries.values():
            m = e["measurement"]
            age = max(0., (self.now_ms - e["timestamp_ms"]) / 1000)
            xy = e["xy"] + e["velocity"] * age
            variance = self._sigma(m) ** 2 * (1 if e["source_fresh"] else 4) + (6 * age ** 2 / 2) ** 2
            row = dict(
                id=e["id"], source_track_id=e["source_track_id"], raw_track_id=e["source_track_id"],
                identity_managed=True, x=float(xy[0]), y=float(xy[1]),
                vx=float(e["velocity"][0]), vy=float(e["velocity"][1]),
                cov=[[variance, 0.0], [0.0, variance]], hits=e["hits"], reports=e["reports"],
                misses=int(age // self.policy.scan_period_s), fresh=e["new_report"] and e["source_fresh"],
                new_report=e["new_report"], source_fresh=e["source_fresh"],
                input_mode="device_tracks", timestamp_ms=self.now_ms,
                report_timestamp_ms=e["timestamp_ms"], last_measurement_ms=e["last_measurement_ms"],
                is_coasting=not e["source_fresh"] or age > 0,
                cls=m.get("cls"), cls_conf=m["cls_conf"],
            )
            if m["z"] is not None:
                row.update(z=m["z"], z_sigma=max(self._z_sigma(m), math.sqrt(variance)))
            rows.append(row)
        return rows

    def debug(self):
        return dict(mode="device_tracks", total=len(self.entries),
                    tentative=sum(not q["confirmed"] for q in self.pending.values())+len(self.suspects),
                    confirmed=sum(e["source_fresh"] for e in self.entries.values()),
                    coasting=sum(not e["source_fresh"] or self.now_ms > e["timestamp_ms"]
                                 for e in self.entries.values()),
                    rejected=sum(self.counters[k] for k in ("invalid", "stale", "duplicate", "invalid_clock")),
                    deleted=self.counters["expired"], counters=dict(self.counters),
                    pending=[dict(raw_track_id=q["last_raw"], id=q["id"], hits=q["hits"],
                                  first_ms=q["first_ms"], last_ms=q["last_ms"],
                                  confirmed=q["confirmed"], blocked_until_ms=q["blocked_until_ms"])
                             for q in list(self.pending.values())[-100:]],
                    suspects=[dict(raw_track_id=q["last_raw"], id=q["id"], hits=q["hits"],
                                   first_ms=q["first_ms"], last_ms=q["last_ms"])
                              for q in list(self.suspects.values())[-100:]],
                    events=list(self.events),
                    reason="真实位置与运动一致且无歧义时确认跨 ID 续接；外推不增加真实证据")
