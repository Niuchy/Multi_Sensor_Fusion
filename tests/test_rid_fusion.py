"""Offline regressions for zero-ID Remote ID and the field output policy."""
import copy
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
from company_dds import Topics, _fusion_target_type
from company_input_node import CompanyInputNode
from fusion import FusedTrack, Fusion
from output_filter import OutputFilter
from rf_classification import RFClassification, stable_rf_target_id, valid_rid_sn
from rf_output_filter import RFOutputFilter, validate
from test_output_filter import MemoryBus
from test_rf_preprocessing import report


class RIDTests(unittest.TestCase):
    def setUp(self):
        self.bus = MemoryBus()
        logger = patch("company_input_node.LOG")
        logger.start()
        self.addCleanup(logger.stop)
        self.node = CompanyInputNode(ROOT/"configs/equipment.yaml", bus=self.bus,
                                     radar_input_mode="device_tracks", azimuth_convention="north_cw")
        self.policy = RFOutputFilter(ROOT/"configs/rf_output_filter.yaml")
        self.policy.settings.update(block_unmatched=True, rid_position_enabled=True,
                                    provisional_eo_large_sources=["eo_1112"])
        self.sid = "rf_df_4001"
        self.info = {self.sid: dict(kind="rf_df", device_id=4001, station_known=True, pos=[0,0,0])}

    def device(self, stamp, x=300, y=0, **kwargs):
        c = self.node.converter
        params = dict(sn="A00001XYZ3456789", brand_model="Matrice 4T", target_id=0, confidence=0,
                      angle=90, lng_deg=c.lng+x/c.meters_per_deg_lng, lat_deg=c.lat+y/c.METERS_PER_DEG_LAT)
        params.update(kwargs)
        return report(stamp, **params)

    def measure(self, stamp, **kwargs):
        obj = self.device(stamp, **kwargs)
        _, m = self.node._esm(obj)
        m["timestamp_ms"] = stamp
        return m

    @staticmethod
    def row(stamp, tid=1, x=300, y=0, cls="unknown", source=None):
        return dict(id=tid, x=x, y=y, cls=cls, sources=["radar"], sole_class_source=source,
                    position_observation=dict(x=x,y=y,timestamp_ms=stamp))

    def step(self, stamp, *, rows=None, reports=None):
        if rows is None:
            rows = [self.row(stamp)]
        if reports is None:
            reports = [self.measure(stamp)]
        reasons = self.policy.evaluate(rows, {self.sid:dict(meas=reports)}, self.info, stamp)
        return rows, reasons

    def establish(self, **kw):
        for stamp in (1000,4000,7000):
            rows, reasons = self.step(stamp, rows=[self.row(stamp, **kw)])
        return rows[0], reasons

    def test_stable_serial_ids_are_internal_and_do_not_collide_with_wire_range(self):
        self.assertEqual(stable_rf_target_id(55, "ABC12345"),55)
        self.assertEqual(stable_rf_target_id(0, "abc12345 \0"),stable_rf_target_id(0,"ABC12345"))
        self.assertTrue(2**32 <= stable_rf_target_id(0,"ABC12345") < 2**53)
        for bad in ("",None,"12345","0123456789","UNKNOWN00","AB01234!","ABCDEFGHI","⚡ABC12345","X1"*9):
            self.assertFalse(valid_rid_sn(bad),bad)
            self.assertEqual(stable_rf_target_id(0,bad),0)

    def test_same_time_distinct_serials_and_actual_duplicates(self):
        for sn in ("ABCD1234","XY987654","ABCD1234"):
            self.node.ingest(0x1B01, 1000, self.device(1000, sn=sn))
        self.node.flush_due(force=True)
        ms = self.bus.messages[Topics.RAW_MEASUREMENTS.name]["measurements"][self.sid]["meas"]
        self.assertEqual(len({m["track_id"] for m in ms}),2)
        self.assertEqual(self.node.duplicates,1)
        for m in ms:
            self.assertEqual(m["track_id"],m["rf_classification"]["source_track_id"])
            self.assertEqual(m["raw_track_id"],0)
            self.assertEqual(m["confidence"],0)
            self.assertEqual(m["rf_classification"]["confidence"],0)
            self.assertTrue(m["rf_classification"]["valid"])
            self.assertEqual(m["az"],0)  # valid wire 90° converted once
            np.testing.assert_allclose(m["rid_target_xy"],[300,0],atol=1e-6)

    def test_zero_exception_is_explicit_and_narrow(self):
        policy = self.node.rf_classification
        for changes in (dict(target_id=43),dict(brand_model="Dji_Air3_L"),dict(sn="12345"),
                        dict(brand_model="Matrice 4T control"),dict(brand_model="Matrice"),
                        dict(confidence=1),dict(confidence=None),dict(device_id=4002)):
            self.assertFalse(policy.classify(self.device(1000,**changes))["valid"],changes)
        self.assertTrue(policy.classify(self.device(1000,brand_model="Matrice 4E"))["valid"])
        policy.devices["4001"]["enabled"]=False
        self.assertFalse(policy.classify(self.device(1000))["valid"])
        rows,reasons = self.step(1000)
        self.assertEqual(rows[0]["rf_output"]["state"],"bypass_no_usable_rf")
        self.assertFalse(reasons)

    def test_bad_configuration_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            f=Path(d)/"config.yaml"
            for params in (dict(defaults=dict(unscored_rid_models=["AB"],drone_models=["AB"])),
                           dict(devices={"1":dict(drone_models=["AB"],unscored_rid_models=["Other"])})):
                f.write_text(yaml.safe_dump(params))
                with self.assertRaises(ValueError):
                    RFClassification(ROOT,f)
        for changes in (dict(rid_position_gate_m=0),dict(rid_position_gate_m=math.inf),
                        dict(rid_position_enabled="false"),dict(provisional_eo_large_sources=["radar_3152"])):
            with self.assertRaises(ValueError):
                validate({**self.policy.settings,**changes})

    def test_rid_classification_needs_independent_points_and_retains_zero(self):
        for stamp in (1000,4000):
            rows,reasons=self.step(stamp)
            self.assertEqual(rows[0]["cls"],"unknown")
            self.assertIn(1,reasons)
        rows,reasons=self.step(7000)
        r=rows[0]
        self.assertFalse(reasons)
        self.assertEqual(_fusion_target_type(r["cls"]),0)
        self.assertTrue(r["rf_classification"]["unscored"])
        self.assertEqual(r["rf_classification"]["confidence"],0)
        self.assertEqual(r["rf_output"]["points"],3)
        before=copy.deepcopy(r["position_observation"])
        rows,_=self.step(8100,rows=[self.row(7000)],reports=[])
        self.assertEqual(rows[0]["position_observation"],before)
        self.assertEqual(rows[0]["rf_output"]["points"],3)

    def test_legacy_zero_and_mismatched_identity_not_trusted(self):
        for bad in ("no_admission","wrong_id","wrong_stamp","wrong_serial","disabled"):
            self.policy.reset()
            for stamp in (1000,4000,7000):
                m = self.measure(stamp)
                if bad=="no_admission":
                    del m["rf_classification"]
                elif bad=="wrong_id":
                    m["rf_classification"]["source_track_id"]=1
                elif bad=="wrong_stamp":
                    m["rf_classification"]["timestamp_ms"]=stamp-1
                elif bad=="wrong_serial":
                    m["sn_id"]="ABCD98765"
                else:
                    m["rf_classification"]["valid"]=False
                rows,reasons=self.step(stamp,reports=[m])
                self.assertFalse(reasons)
                self.assertEqual(rows[0]["cls"],"unknown")

    def test_distance_disambiguates_same_bearing_only_when_available(self):
        for x in (950,320):
            self.policy.reset()
            for stamp in (1000,4000,7000):
                rows,blocked=self.step(stamp,rows=[self.row(stamp),self.row(stamp,tid=2,x=x)])
            self.assertEqual([r["cls"] for r in rows],["drone" if x==950 else "unknown","unknown"])
            self.assertEqual(set(blocked),{2} if x==950 else {1,2})
        self.policy.reset()
        for stamp in (1000,4000,7000):
            rows,_=self.step(stamp,rows=[self.row(stamp),self.row(stamp,tid=2,x=900)],
                             reports=[self.measure(stamp,lng_deg=0,lat_deg=0)])
        self.assertTrue(all(r["cls"]=="unknown" for r in rows))

    def test_two_position_candidates_never_pick_by_order(self):
        for stamp in (1000,4000,7000):
            rows,reasons=self.step(stamp,reports=[self.measure(stamp),self.measure(stamp,x=310,sn="B987654321")])
        self.assertIn(1,reasons)
        self.assertEqual(rows[0]["rf_output"]["state"],"ambiguous")
        self.assertEqual(rows[0]["cls"],"unknown")

    def test_unique_positional_evidence_over_angle_only_emitter(self):
        for stamp in (1000,4000,7000):
            nuisance = self.measure(stamp,target_id=172,brand_model="Unknown protocol",confidence=89,sn="")
            rows,blocked=self.step(stamp,reports=[nuisance,self.measure(stamp)])
        self.assertFalse(blocked)
        self.assertEqual(rows[0]["cls"],"drone")

    def test_only_designated_sole_eo_can_be_reviewed(self):
        for cls,source in [("vehicle","eo_1112"),("bird","eo_1112"),("large_target","eo_1113"),
                           ("large_target",None),("large_target","radar_3152")]:
            self.policy.reset()
            out,blocked=self.establish(cls=cls,source=source)
            self.assertFalse(blocked)
            self.assertEqual(out["cls"],cls)
        self.policy.reset()
        out,_=self.establish(cls="large_target",source="eo_1112")
        self.assertEqual((out["original_cls"],out["cls"]),("large_target","drone"))
        rows,_=self.step(13000,rows=[self.row(13000,cls="large_target",source="eo_1112")],reports=[])
        self.assertEqual(rows[0]["cls"],"large_target")
        self.policy.reset()
        self.policy.settings["rid_position_enabled"]=False
        out,_=self.establish(cls="large_target",source="eo_1112")
        self.assertEqual(out["cls"],"large_target")

    def test_invalid_position_cannot_review_an_eo_label(self):
        for change in (dict(lng_deg=0,lat_deg=0),dict(x=0,y=0),dict(x=-300,y=200)):
            self.policy.reset()
            for t in (1000,4000,7000):
                rows,_=self.step(t,rows=[self.row(t,cls="large_target",source="eo_1112")],
                                 reports=[self.measure(t,**change)])
            self.assertEqual(rows[0]["cls"],"large_target")
        o=self.device(1000)
        o.rctrl_lng_deg,o.rctrl_lat_deg=o.lng_deg,o.lat_deg
        self.assertIsNone(self.node._esm(o)[1]["rid_target_xy"])

    def test_known_vote_provenance_survives_only_same_sensor_and_class(self):
        f=Fusion({},.5)
        t=FusedTrack([300,0,0,0],np.eye(4),.5,"radar")
        f.tracks=[t]
        for _ in range(3):
            t.add_class("large_target",.8,source="eo_1112")
        t.add_class("unknown",.9)
        self.assertEqual(f.export(include_coasting=True)[0]["sole_class_source"],"eo_1112")
        t.add_class("large_target",.8,source="eo_2112")
        t.add_class("large_target",.8,source="eo_1112")
        self.assertNotIn("sole_class_source",f.export(include_coasting=True)[0])

    def test_conflict_requires_two_new_fixes_then_recovers(self):
        def segment(t,x=500,reports=None):
            return self.step(t,rows=[self.row(t,x=x,cls="large_target",source="eo_1112")],reports=reports)
        self.establish(cls="large_target",source="eo_1112")
        self.assertFalse(segment(10000)[1])
        self.assertFalse(segment(11000,reports=[self.measure(10000)])[1])
        self.assertEqual(segment(13000)[1],{1:["rf_position_conflict"]})
        self.assertEqual(segment(16000)[1],{1:["rf_position_conflict"]})
        self.assertEqual(segment(19001)[1],{1:["rf_position_conflict"]})
        self.assertFalse(segment(21000,x=300)[1])
        self.assertFalse(segment(30000,reports=[])[1])
        self.policy.reset()
        self.assertFalse(self.policy.rid_links)

    def test_class_only_mode_never_blocks_a_position_conflict(self):
        self.policy.settings["block_unmatched"]=False
        self.establish()
        for t in (9000,11000,13000):
            rows,blocked=self.step(t,rows=[self.row(t,x=500)])
            self.assertFalse(blocked)
        self.assertEqual(rows[0]["rf_output"]["state"],"position_conflict")
        self.assertEqual(rows[0]["cls"],"unknown")
        self.step(1000,rows=[],reports=[])
        self.assertFalse(self.policy.rid_links)

    def test_reconnect_requires_new_independent_evidence(self):
        for field, value in (("enabled", False), ("online", False),
                             ("station_known", False), ("pos", [None, 0])):
            with self.subTest(field=field):
                self.policy.reset()
                self.assertEqual(self.establish()[0]["cls"], "drone")
                with patch.dict(self.info[self.sid], {field: value}):
                    rows, blocked = self.step(8000)
                    self.assertFalse(blocked)
                    self.assertEqual(rows[0]["rf_output"]["state"], "bypass_no_usable_rf")
                    self.assertFalse(self.policy.rid_links)
                rows, _ = self.step(9000)
                self.assertEqual(rows[0]["cls"], "unknown")
                self.assertEqual(rows[0]["rf_output"]["hits"], 1)
                self.assertEqual(self.step(12000)[0][0]["cls"], "drone")
        # No heartbeat in between. A gap alone also expires the previous link.
        self.policy.reset()
        self.establish()
        rows, _ = self.step(13000)
        self.assertEqual(rows[0]["cls"], "unknown")
        self.assertEqual(rows[0]["rf_output"]["hits"], 1)

    def test_positive_correction_waits_without_masking_an_older_report(self):
        self.policy.settings["time_offset_ms"] = 1000
        self.step(1000)
        self.assertEqual(self.policy.last_batch["usable_rf_targets"], 0)
        self.step(4000)
        self.assertEqual(self.policy.last_batch["usable_rid_positions"], 1)
        rows, blocked = self.step(7000)
        self.assertFalse(blocked)
        self.assertEqual(rows[0]["rf_output"]["hits"], 2)
        self.assertEqual(rows[0]["rf_classification"]["timestamp_ms"], 4000)
        rows, _ = self.step(8000, rows=[self.row(7000)], reports=[])
        self.assertEqual(rows[0]["rf_classification"]["timestamp_ms"], 7000)
        self.assertEqual(rows[0]["rf_output"]["points"], 3)

    def test_silence_bypasses_then_two_new_conflicts_can_veto_a_diverging_coast(self):
        def segment(stamp, x, reports=None):
            row = self.row(stamp, x=x, cls="large_target", source="eo_1112")
            return self.step(stamp, rows=[row], reports=reports)
        self.establish(cls="large_target", source="eo_1112")
        # A short dropout, an isolated geometric match, then a longer gap.
        for stamp, reports in ((12500, []), (13000, None), (20000, [])):
            rows, blocked = segment(stamp, 300, reports)
            self.assertFalse(blocked)
            self.assertEqual(rows[0]["cls"], "large_target")
        self.assertFalse(segment(21500, 500)[1])
        self.assertFalse(segment(22000, 500, [self.measure(21500)])[1])
        self.assertEqual(segment(25000, 600)[1], {1: ["rf_position_conflict"]})
        # The earlier class expires. Ongoing divergence is measured from the
        # last independent positional match, never from a prediction.
        for t in (28000, 31001, 34000, 37000):
            row = self.row(25000, x=600, cls="large_target", source="eo_1112")
            self.assertEqual(self.step(t, rows=[row])[1], {1: ["rf_position_conflict"]})
        self.assertFalse(segment(37001, 650)[1])
        self.assertFalse(self.policy.rid_links)

    def test_interscan_update_cannot_keep_class_if_bearing_contradicts_it(self):
        self.establish()
        # The new RID is within the 75 m distance gate but off by 11.3°.
        rows, _ = self.step(8600, rows=[self.row(7000)],
                            reports=[self.measure(8600, y=60, angle=78.69)])
        self.assertEqual(rows[0]["cls"], "unknown")
        self.assertEqual(rows[0]["rf_output"]["points"], 3)
        self.assertLess(rows[0]["rf_output"]["rid_separation_m"], 75)

    def test_invalid_and_placeholder_bearings_are_counted_separately(self):
        for i, angle in enumerate((0, 400, 90)):
            self.node.ingest(0x1B01, 1000 + i, self.device(1000 + i, angle=angle))
        self.assertEqual(self.node.rf_invalid_azimuth_filtered, 1)
        self.assertEqual(self.node.rf_zero_azimuth_filtered, 1)

    def test_coast_guard_is_independent_of_speed_and_height(self):
        p=OutputFilter(ROOT/"configs/output_filter.yaml")
        p.settings.update(min_points=3,block_unconfirmed_coasting=True)
        row=dict(id=1,track_age_s=9.,position_update_count=2,vx=0,vy=0,z=0,
                 input_mode="device_tracks",is_coasting=True,last_position_update_ms=4000)
        def decide():
            p.select([row],[row],{},10000)
            return p.last_decisions[0]["reasons"]
        self.assertEqual(decide(),["coasting_unconfirmed"])
        row["is_coasting"]=False  # only a bearing arrived
        self.assertEqual(decide(),["coasting_unconfirmed"])
        row["position_update_count"]=3
        self.assertFalse(decide())
        row["position_update_count"]=2
        for key in ("block_unconfirmed_coasting","points_enabled","enabled"):
            p.settings[key]=False
            self.assertFalse(decide())
            p.settings[key]=True


if __name__ == "__main__":
    unittest.main()
