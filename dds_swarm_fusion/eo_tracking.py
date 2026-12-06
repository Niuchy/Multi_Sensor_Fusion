"""EO identity continuity across device ID changes, without refiltering L2 output.

Private motion estimates are used only for association. Exported coordinates,
angles and timestamps always come from a new, accepted observation.
"""
from collections import deque
from dataclasses import dataclass, fields
from itertools import count
import math

import numpy as np
from scipy.optimize import linear_sum_assignment

from runtime_config import wrap


def number(value, default=None):
    try:
        value = float(value)
        return value if math.isfinite(value) else default
    except (TypeError, ValueError, OverflowError):
        return default


@dataclass(frozen=True)
class EOTrackingPolicy:
    timeout_s: float = 12.0
    max_gap_s: float = 3.0
    relink_window_s: float = 2.0
    bearing_relink_window_s: float = 1.0
    relink_hits: int = 2
    bearing_relink_hits: int = 3
    relink_min_span_s: float = 0.1
    confirm_hits: int = 3
    confirm_window_s: float = 3.0
    min_position_gate_m: float = 20.0
    max_position_gate_m: float = 100.0
    position_growth_mps: float = 10.0
    min_angle_gate_deg: float = 1.0
    max_angle_gate_deg: float = 4.0
    angle_growth_deg_s: float = 0.5
    max_angle_rate_deg_s: float = 45.0
    ambiguity_margin: float = 0.15
    raw_id_preference: float = 0.05
    max_report_age_s: float = 1.0

    def __post_init__(self):
        for field in fields(self):
            v = getattr(self, field.name)
            if isinstance(v, bool) or not isinstance(v, (int, float)) or number(v) is None or v < 0:
                raise ValueError(f"Invalid EO tracker {field.name}")
        for name in ("confirm_hits", "relink_hits", "bearing_relink_hits"):
            if not isinstance(getattr(self, name), int) or not 2 <= getattr(self, name) <= 64:
                raise ValueError(f"Invalid EO tracker {name}")
        if (not 0 < self.bearing_relink_window_s <= self.relink_window_s <= self.max_gap_s < self.timeout_s
                or not 0 < self.relink_min_span_s < self.bearing_relink_window_s
                or not 0 < self.confirm_window_s <= self.timeout_s
                or not 0 < self.min_position_gate_m <= self.max_position_gate_m
                or not 0 < self.min_angle_gate_deg <= self.max_angle_gate_deg < 90
                or self.max_angle_rate_deg_s <= 0 or self.max_report_age_s <= 0
                or not self.raw_id_preference < self.ambiguity_margin < 1
                or self.bearing_relink_hits < self.relink_hits):
            raise ValueError("Inconsistent EO tracker settings")


def station(m):
    value = m.get("station_enu")
    if not m.get("station_known", True) or not isinstance(value, (list, tuple)) or len(value) != 3:
        return None
    return np.array(value, float) if all(number(x) is not None for x in value) else None


def position(m):
    """Only verified position/range fields may create a local position state."""
    if m.get("mode") == "position" and m.get("position_valid"):
        if number(m.get("x")) is not None and number(m.get("y")) is not None:
            return np.array([m["x"], m["y"]], float), max(number(m.get("position_sigma_m"), 30.), .001)
    if m.get("mode") == "ranged" and m.get("range_valid") and m.get("angle_valid"):
        site, r, az, el = station(m), number(m.get("r")), number(m.get("az")), number(m.get("el"))
        if site is not None and r is not None and r > 0 and az is not None and el is not None:
            horizontal = r if m.get("range_is_horizontal") else r * math.cos(el)
            sigma = math.hypot(number(m.get("sig_r"), 30.), r * number(m.get("sig_az"), math.radians(1)))
            return site[:2] + horizontal * np.array([math.cos(az), math.sin(az)]), max(sigma, .001)
    return None


def altitude(m):
    if m.get("mode") == "position" and m.get("position_valid"):
        z = number(m.get("z"))
        return None if z is None else (z, max(number(m.get("altitude_sigma_m"), 20.), .001))
    if m.get("mode") == "ranged" and not m.get("range_is_horizontal") and position(m) is not None:
        site, r, el = station(m), float(m["r"]), float(m["el"])
        sigma = math.hypot(math.sin(el)*number(m.get("sig_r"), 30.),
                           r*math.cos(el)*number(m.get("sig_el"), math.radians(1)))
        return site[2]+r*math.sin(el), max(sigma, .001)
    return None


class EOTracker:
    _ids = count(1)

    def __init__(self, dt=0.5, timeout_s=None, *, settings=None):
        options = dict(settings or {})
        if timeout_s is not None:
            options["timeout_s"] = timeout_s
        self.policy = EOTrackingPolicy(**options)
        self.dt, self.timeout_s = dt, self.policy.timeout_s
        self.entries = {}  # stable internal ID -> accepted report and private state
        self.tracks = []   # compatibility with node dt propagation
        self.pending = {}  # new raw ID -> uncommitted relink evidence
        self.retired = {}  # recently replaced raw ID -> (stable ID, expiry)
        self.seen = {}
        self.now = None
        self.events = deque(maxlen=50)
        self.counters = dict(births=0, relinks=0, expired=0, rejected=0, ambiguous=0)

    def _event(self, reason, m, ident=None):
        self.events.append(dict(reason=reason, raw_track_id=m.get("raw_track_id"),
                                id=ident, timestamp_ms=m.get("timestamp_ms")))

    def _prepare(self, source, now):
        stamp = number(source.get("timestamp_ms"))
        raw = source.get("raw_track_id", source.get("track_id"))
        if (not source.get("fresh") or source.get("mode") == "invalid" or stamp is None
                or not 0 <= now-stamp/1000 <= self.policy.max_report_age_s
                or not isinstance(raw, int) or isinstance(raw, bool) or raw < 0
                or source.get("fault_status", 0) != 0 or source.get("track_status", 1) != 1):
            return None
        # ID 0 is unspecified; geometry still supplies identity, packet times still deduplicate.
        key = raw if raw else (raw, source.get("az"), source.get("x"), source.get("y"))
        if stamp <= self.seen.get(key, -math.inf):
            return None
        self.seen[key] = stamp
        m = dict(source, raw_track_id=raw, quality_reasons=list(source.get("quality_reasons", [])))
        if number(m.get("az")) is None:
            m["angle_valid"] = False
        else:
            m["az"] = wrap(m["az"])
        el = number(m.get("el"))
        if el is None or abs(el) >= math.pi/2:
            m["el"] = None
            m["elevation_valid"] = False
        if position(m) is None:
            m["position_valid"], m["range_valid"] = False, False
            m["mode"] = "bearing" if m.get("angle_valid") else "invalid"
            for field in ("x", "y", "z", "r"):
                m.pop(field, None)
        if m["mode"] == "invalid":
            return None
        return m

    @staticmethod
    def _downgrade(m, reason):
        m = dict(m, position_valid=False, range_valid=False, class_eligible=False,
                 quality_reasons=[*m["quality_reasons"], reason])
        for key in ("x", "y", "z", "r"):
            m.pop(key, None)
        m["mode"] = "bearing" if m.get("angle_valid") else "invalid"
        return m

    def _candidate(self, entry, incoming):
        m = incoming
        p = self.policy
        stamp = m["timestamp_ms"] / 1000
        elapsed = stamp - entry["timestamp_ms"] / 1000
        changed = m["raw_track_id"] != entry["raw_track_id"]
        if elapsed <= 0 or elapsed > (p.relink_window_s if changed else p.max_gap_s):
            return None
        state = entry["_state"]
        observed = position(m)
        old_pos = state.get("position")
        pos_age = stamp - state.get("position_time", -math.inf)
        if observed is not None and old_pos is not None and pos_age <= p.max_gap_s:
            xy, sigma = observed
            speed = np.linalg.norm(xy-old_pos) / max(pos_age, .001)
            limit = m.get("eo_quality_policy", {}).get("max_position_speed_mps", 120.)
            if speed > limit and m.get("angle_valid"):
                m = self._downgrade(m, "stable_position_jump")
            else:
                predicted = old_pos + state["velocity"] * pos_age
                gate = min(p.max_position_gate_m, max(p.min_position_gate_m,
                    3*math.hypot(sigma, state["position_sigma"]) + p.position_growth_mps*pos_age))
                distance = float(np.linalg.norm(xy-predicted))
                if speed > limit or distance >= gate:
                    return None
                measured_z = altitude(m)
                if measured_z is not None and state.get("altitude") is not None:
                    old_z, old_sigma = state["altitude"]
                    z, z_sigma = measured_z
                    if abs(z-old_z) >= min(p.max_position_gate_m,
                                          max(p.min_position_gate_m, 3*math.hypot(z_sigma, old_sigma))):
                        return None
                return distance/gate, m, "position"
        # Cross-mode association projects a recent real position into the current
        # station's view. Pure bearings never synthesize range or position.
        site = station(m)
        angle_age = stamp-state.get("angle_time", -math.inf)
        if "az" in state and angle_age <= p.max_gap_s and angle_age < pos_age:
            predicted_az = wrap(state["az"] + state["rate"]*angle_age)
            predicted_sigma = state["angle_sigma"]
        elif site is not None and old_pos is not None and pos_age <= p.max_gap_s:
            delta = old_pos + state["velocity"]*pos_age - site[:2]
            predicted_az = math.atan2(delta[1], delta[0])
            predicted_sigma = math.atan2(state["position_sigma"], max(float(np.linalg.norm(delta)), 1.))
        elif "az" in state and angle_age <= p.max_gap_s:
            predicted_az = wrap(state["az"] + state["rate"]*angle_age)
            predicted_sigma = state["angle_sigma"]
        else:
            return None
        sigma = max(number(m.get("sig_az"), math.radians(1)), 1e-6)
        if m.get("angle_valid"):
            measured_az = m["az"]
        elif observed is not None and site is not None:
            delta = observed[0]-site[:2]
            measured_az = math.atan2(delta[1], delta[0])
            sigma = math.atan2(observed[1], max(float(np.linalg.norm(delta)), 1.))
        else:
            return None
        if changed and elapsed > p.bearing_relink_window_s:
            return None
        gate = math.radians(min(p.max_angle_gate_deg, max(p.min_angle_gate_deg,
                              math.degrees(3*math.hypot(sigma, predicted_sigma)) + p.angle_growth_deg_s*elapsed)))
        residual = abs(wrap(measured_az-predicted_az))
        if residual >= gate:
            return None
        cost = residual/gate
        if m.get("el") is not None and state.get("el") is not None:
            el_gate = min(math.radians(8), max(math.radians(1),
                          3*math.hypot(number(m.get("sig_el"), math.radians(1)), state["el_sigma"])))
            de = abs(m["el"]-state["el"])
            if de >= el_gate:
                return None
            cost += .2*de/el_gate
        return cost, m, "bearing"

    def _quality(self, entry, incoming):
        """Repeat temporal checks against stable history, including across raw IDs."""
        m = dict(incoming, quality_reasons=list(incoming["quality_reasons"]))
        q = m.get("eo_quality_policy", {})
        h = entry["_state"]["fields"]
        stamp = m["timestamp_ms"]
        if stamp-entry.get("timestamp_ms", -math.inf) < q.get("min_update_interval_ms", 100):
            return None
        for field, valid, value in (
                ("position", m.get("position_valid"), (m.get("x"), m.get("y"), m.get("z"))),
                ("range", m.get("range_valid"), m.get("r", m.get("raw_range_m")))):
            if not valid:
                continue
            if h.get(field+"_value") != value:
                h[field+"_value"], h[field+"_changed"] = value, stamp
            if stamp-h[field+"_changed"] > 1000*q.get("max_unchanged_s", 3.5):
                m[field+"_valid"] = False
                m["quality_reasons"].append("stable_"+field+"_unchanged_unverified")
        if not m.get("position_valid"):
            for key in ("x", "y", "z"):
                m.pop(key, None)
        if not m.get("range_valid"):
            m.pop("r", None)
        elif "r" not in m and number(m.get("raw_range_m")) is not None:
            m["r"] = m["raw_range_m"]
        m["mode"] = ("position" if m.get("position_valid") else "ranged"
                     if m.get("range_valid") and "r" in m else "bearing" if m.get("angle_valid") else "invalid")
        if m["mode"] == "invalid":
            self._event("stable_quality_rejected", m, entry.get("id"))
            return None
        return m

    def _accept(self, entry, m):
        state = entry["_state"]
        stamp = m["timestamp_ms"] / 1000
        measured = position(m)
        if measured is not None:
            xy, sigma = measured
            if "position" in state:
                dt = stamp-state["position_time"]
                if dt > 0:
                    velocity = (xy-state["position"])/dt
                    if np.linalg.norm(velocity) <= m.get("eo_quality_policy", {}).get("max_position_speed_mps", 120.):
                        state["velocity"] = .5*state["velocity"] + .5*velocity
            state.update(position=xy, position_time=stamp, position_sigma=sigma)
            state["altitude"] = altitude(m)
        if m.get("angle_valid"):
            if "az" in state and stamp > state["angle_time"]:
                rate = wrap(m["az"]-state["az"])/(stamp-state["angle_time"])
                limit = math.radians(self.policy.max_angle_rate_deg_s)
                state["rate"] = float(np.clip(.5*state.get("rate", 0.)+.5*rate, -limit, limit))
            state.update(az=m["az"], el=m.get("el"), angle_time=stamp,
                         angle_sigma=max(number(m.get("sig_az"), math.radians(1)), 1e-6),
                         el_sigma=max(number(m.get("sig_el"), math.radians(1)), 1e-6))
        for field, valid in (("position", m.get("position_valid")), ("angle", m.get("angle_valid")),
                             ("range", m.get("range_valid"))):
            if valid:
                state["last_"+field+"_ms"] = m["timestamp_ms"]
            m["last_"+field+"_ms"] = state.get("last_"+field+"_ms")
        history = entry["_hits"]
        history.append(stamp)
        recent = sum(stamp-t <= self.policy.confirm_window_s for t in history)
        confirmed = entry.get("_confirmed", False) or recent >= self.policy.confirm_hits
        ident, hits = entry["id"], entry.get("hits", 0)+1
        entry.clear()
        entry.update(m, id=ident, source_track_id=ident, identity_managed=True, hits=hits,
                     fresh=True, misses=0, _state=state, _hits=history, _confirmed=confirmed)

    def process(self, measurements, timestamp_ms):
        clock = number(timestamp_ms)
        now = clock/1000 if clock is not None and clock > 0 else (self.now or 0.)+self.dt
        for entry in self.entries.values():
            entry["fresh"] = False
        if self.now is not None and now < self.now:
            return
        self.now = now
        keep = {k: e for k, e in self.entries.items() if now-e["timestamp_ms"]/1000 < self.timeout_s}
        self.counters["expired"] += len(self.entries)-len(keep)
        self.entries = keep
        self.pending = {k: v for k, v in self.pending.items()
                        if now-v["last"] <= self.policy.relink_window_s and v["id"] in keep}
        self.retired = {k: v for k, v in self.retired.items() if now < v[1] and v[0] in keep}
        self.seen = {k: v for k, v in self.seen.items() if now-v/1000 <= self.timeout_s}
        rows = []
        for source in measurements:
            m = self._prepare(source, now)
            if m is not None:
                rows.append(m)
            else:
                self.counters["rejected"] += 1
        entries = list(self.entries.values())
        C = np.full((len(entries), len(rows)), 1e6)
        candidates, explained = {}, set()
        for i, e in enumerate(entries):
            for j, m in enumerate(rows):
                candidate = self._candidate(e, m)
                if candidate is not None:
                    candidates[i, j] = candidate
                    C[i, j] = candidate[0]
                    explained.add(j)
                elif m["timestamp_ms"] <= e["timestamp_ms"] and m["raw_track_id"] == e["raw_track_id"]:
                    explained.add(j)
                elif m["timestamp_ms"] == e["timestamp_ms"]:
                    a, b = position(m), position(e)
                    identical = (a is not None and b is not None and np.linalg.norm(a[0]-b[0]) < 1e-6)
                    za, zb = altitude(m), altitude(e)
                    if za is not None and zb is not None and abs(za[0]-zb[0]) >= 1e-6:
                        identical = False
                    if a is None and b is None and m.get("angle_valid") and e.get("angle_valid"):
                        identical = abs(wrap(m["az"]-e["az"])) < 1e-9
                    if identical:
                        explained.add(j)
                        self._event("same_time_alias", m, e["id"])
        ambiguous = set()
        # Check geometry before giving raw IDs a preference. Close crossings
        # remain ambiguous even when the camera has exchanged its own IDs.
        for matrix, transpose in ((C, False), (C.T, True)):
            for index, costs in enumerate(matrix):
                ordered = sorted(v for v in costs if v < 1e6)
                if len(ordered) > 1 and ordered[1]-ordered[0] <= self.policy.ambiguity_margin:
                    ambiguous.update([index] if transpose else np.flatnonzero(costs < 1e6).tolist())
        blocked = set(ambiguous)
        visible_ids = {m["raw_track_id"] for m in rows if m["raw_track_id"]}
        for (i, j), candidate in candidates.items():
            e, m = entries[i], rows[j]
            retired = self.retired.get(m["raw_track_id"])
            if retired and retired[0] == e["id"]:
                blocked.add(j)
                self._event("retired_raw_id", m, e["id"])
            if e["raw_track_id"] != m["raw_track_id"] and e["raw_track_id"] in visible_ids:
                C[i, j] = 1e6
            elif e["raw_track_id"] == m["raw_track_id"]:
                C[i, j] -= self.policy.raw_id_preference
        for j in blocked:
            C[:, j] = 1e6
            self.pending.pop(rows[j]["raw_track_id"], None)
            if j in ambiguous:
                self._event("association_ambiguous", rows[j])
        self.counters["ambiguous"] += len(ambiguous)
        if entries and rows:
            ii, jj = linear_sum_assignment(C)
            for i, j in zip(ii, jj):
                if C[i, j] >= 1e6:
                    continue
                e = entries[i]
                _, m, basis = candidates[i, j]
                raw = m["raw_track_id"]
                stamp = m["timestamp_ms"]/1000
                changed = raw != e["raw_track_id"]
                if changed:
                    pending = self.pending.get(raw)
                    if pending is None or pending["id"] != e["id"] or pending["basis"] != basis:
                        pending = dict(id=e["id"], first=stamp, last=stamp, hits=0, basis=basis)
                    pending.update(last=stamp, hits=pending["hits"]+1)
                    self.pending[raw] = pending
                    needed = self.policy.bearing_relink_hits if basis == "bearing" else self.policy.relink_hits
                    if pending["hits"] < needed or stamp-pending["first"]+1e-9 < self.policy.relink_min_span_s:
                        self._event("relink_pending", m, e["id"])
                        continue
                checked = self._quality(e, m)
                if checked is None:
                    self.pending.pop(raw, None)
                    continue
                if changed:
                    self.retired[e["raw_track_id"]] = (e["id"], now+self.policy.relink_window_s)
                    self.counters["relinks"] += 1
                    self._event("id_relinked", m, e["id"])
                self.pending = {k: v for k, v in self.pending.items() if v["id"] != e["id"]}
                self._accept(e, checked)
        # Plausible old-track matches, including pending or ambiguous matches,
        # must not create a parallel tentative track under the new raw ID.
        for j, m in enumerate(rows):
            if j in explained or j in blocked:
                continue
            e = dict(id=next(self._ids), _state=dict(fields={}, velocity=np.zeros(2), rate=0.),
                     _hits=deque(maxlen=128))
            checked = self._quality(e, m)
            if checked is not None:
                self._accept(e, checked)
                self.entries[e["id"]] = e
                self.counters["births"] += 1

    def export(self):
        return [dict({k: v for k, v in e.items() if not k.startswith("_")},
                     age_s=self.now-e["timestamp_ms"]/1000,
                     state="confirmed" if e["fresh"] else "coasting")
                for e in self.entries.values() if e["_confirmed"]]

    def debug(self):
        return dict(total=len(self.entries), confirmed=sum(e["_confirmed"] for e in self.entries.values()),
                    counters=dict(self.counters),
                    pending=[dict(raw_track_id=k, **v) for k, v in list(self.pending.items())[-100:]],
                    events=list(self.events))
