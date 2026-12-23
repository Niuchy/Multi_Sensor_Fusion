"""Per-device RF model admission and stable internal identities."""
import hashlib
import math
import os
from pathlib import Path
import re

import yaml


DEFAULTS = dict(enabled=True, drone_models=[], unscored_rid_models=[], min_confidence=.5,
                confirm_reports=3, max_gap_ms=5000, max_age_ms=12000)


def model_key(value):
    return str(value or "").strip(" \t\r\n\0").casefold()


def valid_rid_sn(value):
    """Return the normalized serial or ''. Format alone never establishes class."""
    if not isinstance(value, str):
        return ""
    sn = value.strip(" \t\r\n\0")
    if (not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{7,15}", sn)
            or not any(c.isalpha() for c in sn) or not any(c.isdigit() for c in sn)
            or sn.upper().startswith(("UNKNOWN", "DEFAULT", "UNDEFINED", "INVALID"))):
        return ""
    return sn.upper()


def stable_rf_target_id(target_id, sn=None):
    """Keep wire uint32 IDs. SN-based internal keys fit exactly in JS numbers."""
    tid = int(target_id)
    serial = valid_rid_sn(sn) if tid == 0 else ""
    if not serial:
        return tid
    digest = hashlib.blake2s(serial.encode("ascii"), digest_size=6).digest()
    return (1 << 48) | int.from_bytes(digest, "big")


class RFClassification:
    def __init__(self, root, config_path=None):
        self.path = Path(config_path or os.environ.get(
            "SB_RF_CONFIG", str(Path(root) / "configs/rf_devices.yaml"))).resolve()
        # An absent default is safe (empty allowlist); explicit bad paths fail fast.
        explicit = config_path is not None or "SB_RF_CONFIG" in os.environ
        if explicit and not self.path.is_file():
            raise ValueError(f"RF classification config missing: {self.path}")
        data = yaml.safe_load(self.path.read_text(encoding="utf-8")) if self.path.is_file() else {}
        data = data or {}
        if not isinstance(data, dict):
            raise ValueError("RF configuration must be a YAML mapping")
        self.defaults = {**DEFAULTS, **data.get("defaults", {})}
        self.devices = {str(k): v for k, v in data.get("devices", {}).items()}
        for device in [None, *self.devices]:
            p = self.profile(device)
            if not isinstance(p["enabled"], bool):
                raise ValueError("RF enabled must be YAML true/false")
            models = p["drone_models"]
            if not isinstance(models, list) or any(
                    not isinstance(m, str) or not model_key(m) or "*" in m for m in models):
                raise ValueError("RF drone_models must be an explicit list of full model names")
            unscored = p["unscored_rid_models"]
            if (not isinstance(unscored, list) or (device is None and unscored)
                    or any(not isinstance(m, str) or model_key(m) not in {model_key(k) for k in models}
                           for m in unscored)):
                raise ValueError("RF unscored_rid_models must be a device-specific subset of drone_models")
            confidence = p["min_confidence"]
            if (isinstance(confidence, bool) or not isinstance(confidence, (int, float))
                    or not math.isfinite(confidence) or not 0 < confidence <= 1):
                raise ValueError("RF min_confidence must be within (0, 1]")
            for key, low, high in (("confirm_reports", 2, 20), ("max_gap_ms", 100, 60000),
                                   ("max_age_ms", 100, 60000)):
                if type(p[key]) is not int or not low <= p[key] <= high:
                    raise ValueError(f"Invalid RF {key}")
            if p["max_age_ms"] < p["max_gap_ms"]:
                raise ValueError("RF max_age_ms must be >= max_gap_ms")

    def profile(self, device_id):
        return {**self.defaults, **self.devices.get(str(device_id), {})}

    def classify(self, obj):
        p = self.profile(obj.device_id)
        model = str(obj.brand_model or "").strip(" \t\r\n\0")
        key = model_key(model)
        raw_id = int(obj.target_id)
        identity = stable_rf_target_id(raw_id, getattr(obj, "sn", ""))
        try:
            confidence = float(obj.confidence) / 100.0
        except (TypeError, ValueError, AttributeError):
            confidence = None
        if confidence is not None and (not math.isfinite(confidence) or not 0 <= confidence <= 1):
            confidence = None
        if not p["enabled"]:
            reason = "disabled"
        elif identity <= 0:
            reason = "missing_identity"
        elif not key:
            reason = "missing_model"
        elif "control" in key or "遥控" in key:
            reason = "controller_not_aircraft"
        elif len(model.encode("utf-8")) >= 32:
            reason = "model_may_be_truncated"
        elif key not in {model_key(m) for m in p["drone_models"]}:
            reason = "model_not_allowlisted"
        elif raw_id == 0 and confidence == 0 and key in {model_key(m) for m in p["unscored_rid_models"]}:
            # Explicit site exception. The raw zero stays zero throughout the pipeline.
            reason = "unscored_rid_model"
        elif confidence is None or confidence < p["min_confidence"]:
            reason = "invalid_or_low_confidence"
        else:
            reason = "explicit_aircraft_model"
        valid = reason in ("explicit_aircraft_model", "unscored_rid_model")
        return dict(valid=valid, cls="drone" if valid else "unknown", reason=reason,
                    model=model, confidence=confidence, device_id=int(obj.device_id),
                    source_track_id=identity, raw_track_id=raw_id,
                    timestamp_ms=getattr(obj, "timestamp_ms", None),
                    confirm_reports=p["confirm_reports"], max_gap_ms=p["max_gap_ms"],
                    max_age_ms=p["max_age_ms"])
