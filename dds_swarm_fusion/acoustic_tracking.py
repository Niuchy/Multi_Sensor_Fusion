"""Timestamped acoustic direction tracks. Device IDs are hints, never identities.

Angles here are ENU radians; normalization of the wire protocol belongs to the
input node. Detection confidence, direction continuity and class evidence are
kept separate. A weak detection may maintain a local track without supporting
the existence or class of a fused target.
"""

from collections import deque
from dataclasses import dataclass, fields
from itertools import count
import math

import numpy as np
from scipy.optimize import linear_sum_assignment

from runtime_config import wrap


def finite(value, default=None):
    try:
        value = float(value)
        return value if math.isfinite(value) else default
    except (TypeError, ValueError, OverflowError):
        return default


@dataclass(frozen=True)
class AcousticPolicy:
    min_gate_deg: float = 3.0
    max_gate_deg: float = 8.0
    gate_sigma: float = 2.5
    gate_growth_deg_s: float = 0.5
    raw_id_penalty: float = 0.15
    ambiguity_margin: float = 0.10
    confirm_hits: int = 3
    confirm_window_s: float = 4.0
    min_confirm_span_s: float = 0.5
    coast_seconds: float = 5.0
    max_report_age_s: float = 1.0
    max_residual_rms_deg: float = 6.0
    min_detection_confidence: float = 0.30
    min_class_confidence: float = 0.60
    max_rate_deg_s: float = 30.0

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or finite(value) is None or value < 0:
                raise ValueError(f"Invalid acoustic tracker setting: {field.name}")
        if (not isinstance(self.confirm_hits, int) or not 2 <= self.confirm_hits <= 64
                or not 0 < self.min_gate_deg <= self.max_gate_deg < 90
                or self.gate_sigma <= 0 or self.max_rate_deg_s <= 0
                or self.max_residual_rms_deg <= 0 or self.max_report_age_s <= 0
                or not 0 < self.min_confirm_span_s < self.confirm_window_s <= self.coast_seconds
                or not 0 <= self.min_detection_confidence <= self.min_class_confidence <= 1
                or self.ambiguity_margin >= 1 or self.raw_id_penalty >= 1):
            raise ValueError("Inconsistent acoustic tracker settings")


class AcousticTrack:
    _ids = count(1)

    def __init__(self, measurement, stamp):
        self.id = next(self._ids)
        self.az = measurement["az"]
        self.rate = 0.0
        self.last_hit = stamp
        self.hits = 0
        self.misses = 0
        self.confirmed = False
        self.fresh = False
        self.ambiguous = False
        self.history = deque(maxlen=128)
        self.capture(measurement, stamp, None)

    def capture(self, measurement, stamp, residual):
        self.measurement = measurement
        self.last_hit = stamp
        self.raw_id = measurement.get("raw_track_id")
        self.hits += 1
        self.misses = 0
        self.fresh = True
        self.history.append((stamp, residual, measurement["confidence"],
                             measurement.get("cls"), measurement["cls_conf"]))

    def predicted(self, stamp):
        return wrap(self.az + self.rate * max(0.0, stamp - self.last_hit))


class AcousticBearingTracker:
    def __init__(self, dt=0.5, *, settings=None, sig_az=None, sig_el=None):
        self.dt = dt
        self.policy = AcousticPolicy(**(settings or {}))
        self.sig_az = finite(sig_az, math.radians(3))
        self.sig_el = finite(sig_el, math.radians(8))
        if self.sig_az <= 0 or self.sig_el <= 0:
            raise ValueError("Acoustic angular sigma must be positive")
        self.tracks = []
        self.now = None
        self.seen = {}
        self.counters = dict(invalid=0, stale=0, duplicate=0, ambiguous=0, expired=0, births=0)

    def _normalize(self, source, now):
        az = finite(source.get("az"))
        stamp_ms = finite(source.get("timestamp_ms", now * 1000))
        if stamp_ms is None:
            self.counters["invalid"] += 1
            return None
        stamp = stamp_ms / 1000
        if (az is None or not source.get("angle_valid", True)
                or not source.get("fresh", True)
                or finite(source.get("point_count", 1), 0) <= 0):
            self.counters["invalid"] += 1
            return None
        if not 0 <= now - stamp <= self.policy.max_report_age_s:
            self.counters["stale"] += 1
            return None
        m = dict(source, az=wrap(az), timestamp_ms=round(stamp * 1000))
        m["raw_track_id"] = source.get("raw_track_id", source.get("track_id"))
        # Protocol ID 0 means unavailable, not one shared target for all reports.
        if m["raw_track_id"] == 0:
            m["raw_track_id"] = None
        el = finite(m.get("el"))
        m["el"] = el if el is not None and abs(el) <= math.pi / 2 else None
        for key, default in (("sig_az", self.sig_az), ("sig_el", self.sig_el)):
            sigma = finite(m.get(key), default)
            m[key] = sigma if sigma > 0 else default
        for key in ("confidence", "cls_conf"):
            value = finite(m.get(key), 0.0)
            m[key] = value if 0 <= value <= 1 else 0.0
        key = m["raw_track_id"] if m["raw_track_id"] is not None else ("angle", m["az"])
        if stamp <= self.seen.get(key, -math.inf):
            self.counters["duplicate"] += 1
            return None
        self.seen[key] = stamp
        return m

    def _quality(self, track):
        p = self.policy
        recent = [h for h in track.history if self.now - h[0] <= p.confirm_window_s]
        residuals = [h[1] for h in recent if h[1] is not None]
        rms = math.sqrt(sum(x*x for x in residuals) / len(residuals)) if residuals else 0.0
        confidence = track.measurement["confidence"]
        needed = p.confirm_hits + int(confidence < p.min_detection_confidence)
        span = recent[-1][0] - recent[0][0] if recent else 0.0
        ready = (len(recent) >= needed and span >= p.min_confirm_span_s
                 and rms <= math.radians(p.max_residual_rms_deg))
        reasons = []
        if len(recent) < needed or span < p.min_confirm_span_s:
            reasons.append("insufficient_recent_hits")
        if rms > math.radians(p.max_residual_rms_deg):
            reasons.append("unstable_direction")
        if confidence < p.min_detection_confidence:
            reasons.append("low_detection_confidence")
        if not track.fresh:
            reasons.append("coasting")
        if track.ambiguous:
            reasons.append("association_ambiguous")
        eligible = ready and not reasons
        cls = track.measurement.get("cls")
        class_tail = recent[-p.confirm_hits:]
        class_ready = (eligible and cls not in (None, "unknown")
                       and len(class_tail) == p.confirm_hits
                       and all(h[3] == cls and h[4] >= p.min_class_confidence for h in class_tail))
        return dict(recent_hits=len(recent), required_hits=needed, residual_rms_deg=math.degrees(rms),
                    direction_ready=ready, fusion_eligible=eligible, class_eligible=class_ready,
                    confidence=confidence, reasons=reasons)

    def process(self, meas_list, timestamp_ms=None):
        p = self.policy
        supplied = finite(timestamp_ms)
        now = supplied / 1000 if supplied is not None and supplied > 0 else (
            (self.now or 0.0) + max(float(self.dt), 0.001))
        for t in self.tracks:
            t.fresh = False
            t.ambiguous = False
        if self.now is not None and now < self.now:
            self.counters["stale"] += len(meas_list)
            return
        self.now = now
        live = [t for t in self.tracks if now - t.last_hit < p.coast_seconds]
        self.counters["expired"] += len(self.tracks) - len(live)
        self.tracks = live
        self.seen = {k: v for k, v in self.seen.items() if now - v <= p.coast_seconds}
        rows = [m for source in meas_list if (m := self._normalize(source, now)) is not None]
        C = np.full((len(self.tracks), len(rows)), 1e6)
        same_time = set()
        for ti, t in enumerate(self.tracks):
            for mi, m in enumerate(rows):
                stamp = m["timestamp_ms"] / 1000
                elapsed = stamp - t.last_hit
                if elapsed <= 0:
                    if abs(wrap(m["az"] - t.az)) < math.radians(p.min_gate_deg):
                        same_time.add(mi)
                    continue
                gate = math.radians(min(p.max_gate_deg, max(p.min_gate_deg,
                    p.gate_sigma * math.degrees(m["sig_az"]) + p.gate_growth_deg_s * elapsed)))
                da = abs(wrap(m["az"] - t.predicted(stamp)))
                if da >= gate:
                    continue
                cost = da / gate
                old_el = t.measurement.get("el")
                if old_el is not None and m["el"] is not None:
                    el_gate = max(math.radians(10), 3 * m["sig_el"])
                    de = abs(old_el - m["el"])
                    if de >= el_gate:
                        continue
                    cost += 0.2 * de / el_gate
                if t.raw_id is not None and m["raw_track_id"] is not None and t.raw_id != m["raw_track_id"]:
                    cost += p.raw_id_penalty
                C[ti, mi] = cost
        # Reject near-ties before assignment, and suppress births from those
        # measurements. Hungarian assignment alone cannot resolve acoustic ambiguity.
        ambiguous_rows, ambiguous_cols = set(), set()
        for matrix, ambiguous in ((C, ambiguous_rows), (C.T, ambiguous_cols)):
            for index, costs in enumerate(matrix):
                candidates = sorted(c for c in costs if c < 1e6)
                if len(candidates) > 1 and candidates[1] - candidates[0] <= p.ambiguity_margin:
                    ambiguous.add(index)
        blocked_births = set(ambiguous_cols)
        for ti in ambiguous_rows:
            blocked_births.update(np.flatnonzero(C[ti] < 1e6).tolist())
        for ti, t in enumerate(self.tracks):
            t.ambiguous = ti in ambiguous_rows or any(C[ti, mi] < 1e6 for mi in ambiguous_cols)
        self.counters["ambiguous"] += len(blocked_births)
        # A losing but geometrically explained report is not a new target.
        explained = set(np.flatnonzero(np.any(C < 1e6, axis=0)).tolist()) | same_time
        for ti in ambiguous_rows:
            C[ti, :] = 1e6
        for mi in blocked_births:
            C[:, mi] = 1e6
        used = set()
        if self.tracks and rows:
            ti_list, mi_list = linear_sum_assignment(C)
            for ti, mi in zip(ti_list, mi_list):
                if C[ti, mi] >= 1e6:
                    continue
                t, m = self.tracks[ti], rows[mi]
                stamp = m["timestamp_ms"] / 1000
                elapsed = stamp - t.last_hit
                prediction = t.predicted(stamp)
                residual = wrap(m["az"] - prediction)
                t.az = wrap(prediction + 0.5 * residual)
                limit = math.radians(p.max_rate_deg_s)
                t.rate = float(np.clip(t.rate + 0.1 * residual / max(elapsed, 0.05), -limit, limit))
                t.capture(m, stamp, residual)
                used.add(mi)
        for t in self.tracks:
            if not t.fresh:
                t.misses += 1  # diagnostics only; lifecycle uses seconds.
        for mi, m in enumerate(rows):
            if mi not in used and mi not in blocked_births and mi not in explained:
                self.tracks.append(AcousticTrack(m, m["timestamp_ms"] / 1000))
                self.counters["births"] += 1
        for t in self.tracks:
            if self._quality(t)["direction_ready"]:
                t.confirmed = True

    def export(self):
        out = []
        for t in self.tracks:
            if not t.confirmed:
                continue
            q = self._quality(t)
            m = t.measurement
            # Scatter increases measurement uncertainty without widening the
            # fusion absolute gate. This is not a calibrated existence probability.
            sigma = math.hypot(m["sig_az"], math.radians(q["residual_rms_deg"]))
            out.append(dict(id=t.id, source_track_id=t.id, raw_track_id=t.raw_id,
                az=t.az if t.fresh else t.predicted(self.now), rate=t.rate, el=m["el"],
                sig_az=sigma, sig_el=m["sig_el"], cls=m.get("cls"), cls_conf=m["cls_conf"],
                confidence=m["confidence"], fresh=t.fresh, angle_valid=True,
                hits=t.hits, misses=t.misses, timestamp_ms=round(t.last_hit * 1000),
                age_s=self.now-t.last_hit, state=("coasting" if not t.fresh else
                    "confirmed" if q["fusion_eligible"] else "degraded"),
                acoustic_quality=q, fusion_eligible=q["fusion_eligible"],
                class_eligible=q["class_eligible"], association_cap_deg=self.policy.max_gate_deg))
        return out

    def debug(self):
        return dict(total=len(self.tracks), confirmed=sum(t.confirmed for t in self.tracks),
                    tentative=sum(not t.confirmed for t in self.tracks), counters=dict(self.counters),
                    tracks=[dict(id=t.id, raw_track_id=t.raw_id, age_s=self.now-t.last_hit,
                                 **self._quality(t)) for t in self.tracks[:100]])
