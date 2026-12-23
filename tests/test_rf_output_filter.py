"""Offline RF publication policy regressions. Native DDS is never constructed."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
import uuid

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "dds_swarm_fusion"))
from rf_output_filter import DEFAULTS, RFOutputFilter, validate, angle_error
from output_filter import OutputFilter, DEFAULTS as OUTPUT_DEFAULTS
from test_output_filter import MemoryBus, radar
from dds_fusion_node import FusionDdsNode
from company_dds import Topics

SENSORS = {"radar_3152": dict(kind="radar", pos=[0,0,0], station_known=True),
           "rf_df_4001": dict(kind="rf_df", pos=[10,10,0], station_known=True, received=True)}


def row(stamp, tid=1, x=110, y=110, cls="unknown", point=True):
    return dict(id=tid, cls=cls, sources=["radar"], sensor_ids=["radar_3152"],
        position_observation=dict(timestamp_ms=stamp, x=x, y=y) if point else None,
        position_update_count=3, track_age_s=100, x=x, y=y, vx=0, vy=0, z=0, conf=.8)


def rf(stamp, angle=45, native=7, model="Dji_Air3_L", **extra):
    return dict(timestamp_ms=stamp, track_id=native, model=model, confidence=.8,
                raw_azimuth_deg=angle, az=math.radians(angle), angle_valid=True, fresh=True, **extra)


class RFPolicyTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name)/"rf.yaml"
        settings = copy.deepcopy(DEFAULTS)
        settings["drone_models_by_device"] = {"4001": ["Dji_Air3_L"]}
        self.path.write_text(yaml.safe_dump(settings))
        self.policy = RFOutputFilter(self.path)

    def step(self, stamp, rows=None, reports=None, sensors=None):
        rows = [row(stamp)] if rows is None else rows
        measurements = {"rf_df_4001": {"meas": [rf(stamp)] if reports is None else reports}}
        blocked = self.policy.evaluate(rows, measurements, sensors or SENSORS, stamp)
        return rows, blocked

    def three(self, **kw):
        for t in (1000, 4000, 7000):
            rows, blocked = self.step(t, **kw)
        return rows, blocked

    def command(self, **settings):
        return dict(cmd="rf_output_filter_apply",request_id=uuid.uuid4().hex,
            expires_at=time.time()+5, instance_id=self.policy.instance_id,
            expected_revision=self.policy.revision, expected_saved_hash=self.policy.saved_hash,
            settings={**self.policy.settings, **settings},save=False)

    def test_missing_block_setting_defaults_to_enabled(self):
        self.path.write_text("enabled: true\n")
        policy = RFOutputFilter(self.path)
        self.assertTrue(policy.settings["block_unmatched"])

    def test_defaults_block_until_three_real_positions(self):
        for t in (1000,4000):
            rows, blocked = self.step(t)
            self.assertEqual(blocked, {1: ["rf_output_unconfirmed"]})
            self.assertEqual(rows[0]["cls"],"unknown")
        rows, blocked = self.step(7000)
        self.assertEqual(rows[0]["cls"],"drone")
        self.assertEqual(rows[0]["rf_output"]["hits"],3)
        self.assertFalse(blocked)

    def test_explicit_class_only_no_match_does_not_block(self):
        self.policy.settings["block_unmatched"] = False
        self.three(reports=[])
        rows, blocked=self.step(8000,reports=[rf(8000,angle=130)])
        self.assertEqual(rows[0]["cls"],"unknown")
        self.assertEqual(blocked,{})

    def test_default_block_and_recovery_after_nine_seconds(self):
        self.three(reports=[])
        rows, blocked=self.step(8000,reports=[rf(8000,angle=130)])
        self.assertIn(1,blocked)  # age=100: independent of original nine-second policy
        rows, blocked=self.step(9000,reports=[rf(9000)])
        self.assertIn(1,blocked)
        rows, blocked=self.step(10000,reports=[rf(10000)])
        self.assertNotIn(1,blocked)
        self.assertEqual(rows[0]["cls"],"drone")

    def test_no_rf_and_offline_bypass_not_sticky_received_flag(self):
        rows, blocked=self.three(reports=[])
        self.assertEqual(rows[0]["rf_output"]["state"],"bypass_no_usable_rf")
        self.assertFalse(blocked)
        self.step(8000,reports=[rf(8000,angle=130)])
        rows,blocked=self.step(14001,reports=[])
        self.assertFalse(blocked)
        self.assertEqual(rows[0]["rf_output"]["state"],"bypass_no_usable_rf")

    def test_duplicate_rf_reports_do_not_count_twice_or_refresh_liveness(self):
        self.three(reports=[])
        self.step(7100,reports=[rf(7100),rf(7100)])
        rows,_=self.step(7200,reports=[rf(7100)])
        self.assertEqual(rows[0]["rf_output"]["hits"],1)
        rows,_=self.step(13000,reports=[rf(7100)])
        self.assertEqual(rows[0]["rf_output"]["state"],"bypass_no_usable_rf")

    def test_many_rf_reports_near_one_position_are_only_one_hit(self):
        self.three(reports=[])
        for t in (7100,7200,7300):
            rows,_=self.step(t,rows=[row(7000)],reports=[rf(t)])
        self.assertEqual(rows[0]["rf_output"]["hits"],1)
        self.assertEqual(rows[0]["cls"],"unknown")

    def test_predictions_do_not_count_as_position_updates(self):
        self.step(1000)
        for t in (4000,7000):
            rows,_=self.step(t,rows=[row(1000)])
        self.assertEqual(rows[0]["rf_output"]["points"],1)
        self.assertEqual(rows[0]["cls"],"unknown")

    def test_zero_controller_placeholder_invalid_and_station_unknown_excluded(self):
        for report in (rf(1000,angle=0),rf(1000,model="Dji_control"),rf(1000,model="12345"),
                       rf(1000,native=0),rf(1000,angle=float('nan'))):
            self.policy.reset();rows,_=self.step(1000,reports=[report])
            self.assertEqual(rows[0]["rf_output"]["state"],"bypass_no_usable_rf")
        sensors=copy.deepcopy(SENSORS);sensors['rf_df_4001']['station_known']=False
        self.policy.reset();rows,_=self.step(1000,sensors=sensors)
        self.assertEqual(rows[0]["rf_output"]["state"],"bypass_no_usable_rf")

    def test_known_classes_not_overridden_or_blocked(self):
        self.policy.settings['block_unmatched']=True
        for cls in ('drone','vehicle','bird'):
            rows,_=self.three(rows=[row(1000,cls=cls)])
            self.assertEqual(rows[0]['cls'],cls)
            self.assertFalse(rows[0]['rf_output']['blocked'])

    def test_matching_nonallowlisted_model_passes_without_class_promotion(self):
        self.policy.settings['block_unmatched']=True
        for t in (1000,4000,7000):
            rows, blocked=self.step(t,reports=[rf(t,model='UnverifiedModel')])
        self.assertFalse(blocked)
        self.assertEqual(rows[0]['rf_output']['state'],'confirmed')
        self.assertEqual(rows[0]['cls'],'unknown')

    def test_low_model_confidence_and_model_changes_do_not_promote(self):
        for t in (1000,4000,7000):
            report=rf(t);report['confidence']=.1
            rows,_=self.step(t,reports=[report])
        self.assertEqual(rows[0]['cls'],'unknown')
        self.policy.reset()
        for t,model in ((1000,'Dji_Air3_L'),(4000,'Other'),(7000,'Dji_Air3_L')):
            rows,_=self.step(t,reports=[rf(t,model=model)])
        self.assertEqual(rows[0]['cls'],'unknown')

    def test_same_bearing_multiple_radar_tracks_not_both_confirmed(self):
        for t in (1000,4000,7000):
            rows,_=self.step(t,rows=[row(t),row(t,tid=2,x=210,y=210)])
        self.assertEqual({r['rf_output']['state'] for r in rows},{'ambiguous'})
        self.assertTrue(all(r['cls']=='unknown' for r in rows))

    def test_two_rf_identities_do_not_mix_hits(self):
        self.three(reports=[])
        self.step(8000,reports=[rf(8000,native=7)])
        rows,_=self.step(9000,reports=[rf(9000,native=8)])
        self.assertEqual(rows[0]['rf_output']['state'],'ambiguous')
        self.assertEqual(rows[0]['cls'],'unknown')

    def test_two_targets_separate_bearings_confirm_independently(self):
        for t in (1000,4000,7000):
            rows,_=self.step(t,rows=[row(t),row(t,tid=2,x=110,y=-90)],
                reports=[rf(t),rf(t,angle=-45,native=8)])
        self.assertTrue(all(r['cls']=='drone' for r in rows))

    def test_clock_reset_and_evidence_expiry(self):
        self.three()
        rows,_=self.step(21000,reports=[])
        self.assertEqual(rows[0]['cls'],'unknown')
        self.assertEqual(rows[0]['rf_output']['points'],4)
        self.assertEqual(rows[0]['rf_output']['window_points'],1)
        rows,_=self.step(1000)
        self.assertEqual(rows[0]['rf_output']['points'],1)

    def test_stale_position_does_not_count_again_after_window_expiry(self):
        self.step(1000)
        self.step(15000,rows=[row(1000)],reports=[])
        self.step(16000,rows=[row(1000)],reports=[])
        self.assertEqual(self.policy.position_counts[1],1)

    def test_parameter_ack_invalidates_old_final_dds_badges(self):
        node=FusionDdsNode(MemoryBus(),rf_output_filter_path=self.path)
        node.output_filter.last_batch={'publish_ok':True}
        p=node.rf_output_filter
        cmd=dict(cmd=p.command_name,request_id=uuid.uuid4().hex,expires_at=time.time()+5,
                 instance_id=p.instance_id,expected_revision=0,save=False,settings=dict(p.settings))
        node.bus.commands.append(cmd);node.process_controls()
        self.assertIsNone(node.output_filter.last_batch)
        self.assertTrue(node.rf_output_filter.last_command['ok'])

    def test_short_interpolation_and_no_long_gap(self):
        p=self.policy
        points=[dict(timestamp_ms=1000,x=0,y=0),dict(timestamp_ms=4000,x=30,y=0)]
        self.assertEqual(p._position_at(points,2500)[:2],(15,0))
        points[-1]['timestamp_ms']=10000
        self.assertIsNone(p._position_at(points,5500))
        self.assertIsNone(p._position_at(points,12000))
        self.assertEqual(angle_error(359,1),2)

    def test_north_clockwise_conversion_and_offset(self):
        self.policy.settings.update(azimuth_convention='north_cw',azimuth_offset_deg=5)
        for t in (1000,4000,7000):
            rows,_=self.step(t,rows=[row(t,x=110,y=10)],reports=[rf(t,angle=85)])
        self.assertEqual(rows[0]['cls'],'drone')

    def test_normalized_enu_is_not_converted_twice_by_panel_convention(self):
        for convention in ('north_cw', 'east_ccw'):
            self.policy.reset()
            self.policy.settings['azimuth_convention'] = convention
            for t in (1000,4000,7000):
                m=rf(t,angle=30,azimuth_frame='enu',raw_azimuth_convention='north_cw')
                m['az']=math.radians(60)
                rows,_=self.step(t,rows=[row(t,x=110,y=10+100*math.sqrt(3))],reports=[m])
            self.assertEqual(rows[0]['cls'],'drone')
            self.assertAlmostEqual(rows[0]['rf_output']['residual_deg'],0)

    def test_normalized_east_zero_is_valid_when_wire_angle_was_ninety(self):
        for t in (1000,4000,7000):
            m=rf(t,angle=90,azimuth_frame='enu',raw_azimuth_convention='north_cw')
            m['az']=0.
            rows,_=self.step(t,rows=[row(t,x=110,y=10)],reports=[m])
        self.assertEqual(rows[0]['cls'],'drone')

    def test_normalized_enu_offset_preserves_raw_clockwise_sign(self):
        self.policy.settings.update(azimuth_convention='east_ccw',azimuth_offset_deg=5)
        for t in (1000,4000,7000):
            m=rf(t,angle=85,azimuth_frame='enu',raw_azimuth_convention='north_cw')
            m['az']=math.radians(5)
            rows,_=self.step(t,rows=[row(t,x=110,y=10)],reports=[m])
        self.assertEqual(rows[0]['cls'],'drone')
        self.assertAlmostEqual(rows[0]['rf_output']['residual_deg'],0)

    def test_normalized_demo_ignores_legacy_north_cw_setting(self):
        self.policy.settings['azimuth_convention']='north_cw'
        for t in (1000,4000,7000):
            m=rf(t,angle=30,azimuth_frame='enu',raw_azimuth_convention='east_ccw')
            rows,_=self.step(t,rows=[row(t,x=10+100*math.sqrt(3),y=110)],reports=[m])
        self.assertEqual(rows[0]['cls'],'drone')

    def test_invalid_normalized_angle_cannot_fall_back_to_wire_angle(self):
        for value in (None, float('nan')):
            m=rf(1000,azimuth_frame='enu',raw_azimuth_convention='north_cw')
            m['az']=value
            self.policy.reset()
            rows,_=self.step(1000,reports=[m])
            self.assertEqual(self.policy.reports,{})

    def test_time_offset_is_applied_once(self):
        self.policy.settings['time_offset_ms']=-1000
        self.three(reports=[])
        self.step(8000,reports=[rf(8000)])
        last=list(self.policy.reports.values())[0][-1]
        self.assertEqual(last['timestamp_ms'],7000)

    def test_schema_validation(self):
        for change in ({'min_position_updates':2},{'min_hits':1},{'block_unmatched':1},
                       {'angle_gate_deg':float('nan')},{'offline_s':20},
                       {'drone_models_by_device':{'4001':['*DJI*']}},
                       {'drone_models_by_device':{'4001':['Dji_control']}}):
            with self.subTest(change=change),self.assertRaises(ValueError):
                validate({**DEFAULTS,**change})

    def test_apply_save_cas_backup_and_reload(self):
        self.three()
        cmd=self.command(block_unmatched=False);cmd['save']=True
        self.policy.command(cmd)
        self.assertTrue(self.policy.last_command['ok'])
        self.assertEqual(len(self.policy.positions),0)
        self.assertFalse(RFOutputFilter(self.path).settings['block_unmatched'])
        self.assertTrue(Path(self.policy.last_command['backup_path']).exists())
        stale={**cmd,'request_id':uuid.uuid4().hex}
        self.policy.command(stale)
        self.assertFalse(self.policy.last_command['ok'])

    def test_write_error_leaves_runtime_unchanged(self):
        cmd=self.command(block_unmatched=False);cmd['save']=True
        with patch.object(self.policy.store,'save',side_effect=PermissionError('readonly')):
            self.policy.command(cmd)
        self.assertFalse(self.policy.last_command['ok'])
        self.assertTrue(self.policy.settings['block_unmatched'])

    def test_combines_original_gate_without_changing_track_lists(self):
        path=Path(self.tmp.name)/'output.yaml'
        path.write_text(yaml.safe_dump(OUTPUT_DEFAULTS))
        original=OutputFilter(path)
        self.policy.settings['block_unmatched']=True
        rows, blocked=self.three(reports=[rf(1000,angle=130)])
        rows, blocked=self.step(8000,reports=[rf(8000,angle=130)])
        self.assertEqual(original.select(rows,rows,SENSORS,8000,additional_reasons=blocked),[])
        self.assertIn('rf_output_unconfirmed',original.last_decisions[0]['reasons'])
        self.assertEqual(len(rows),1)
        self.assertEqual(original.last_decisions[0]['filter_phase'],'complete')

    def test_node_class_consistency_and_stream_restart(self):
        path=Path(self.tmp.name)/'output.yaml';path.write_text(yaml.safe_dump({**OUTPUT_DEFAULTS,'enabled':False}))
        bus=MemoryBus();node=FusionDdsNode(bus,output_filter_path=path,rf_output_filter_path=self.path)
        with patch('dds_fusion_node.CompanyDdsBus',side_effect=AssertionError('must not create native DDS')):
            for tick,t in enumerate((1000,4000,7000),1):
                rt=radar(t,x=110);rt.update(y=110,vx=0.,vy=0.)
                msg=dict(tick=tick,dt=3.,sensors=SENSORS,stream_id='test',radar_tracks=[rt],
                    bearing_tracks={},measurements={'rf_df_4001':{'meas':[rf(t)]}},
                    source_timestamp_ms=t,live_timing=True,truth=[])
                node.process_tracks(msg)
        self.assertEqual(bus.official[-1][0][0]['cls'],'drone')
        self.assertEqual(bus.messages[Topics.FUSED_TRACKS.name]['fused'][0]['cls'],'drone')
        self.assertEqual(bus.messages[Topics.FUSED_FRAME.name]['fused'][0]['cls'],'drone')
        self.assertEqual(node.fusion.export()[0]['cls'],'unknown')  # no class-vote feedback
        msg.update(stream_id='restart',tick=1)
        node.process_tracks(msg)
        self.assertEqual(node.rf_output_filter.last_decisions[0]['points'],1)

    def test_rf_api_secure_save_and_independent_state(self):
        from test_alignment_debug import AsgiClient
        from fastapi import FastAPI
        from types import SimpleNamespace
        from output_filter_api import install_output_filter_api
        bus=MemoryBus();gateway=SimpleNamespace(bus=bus,nodes={},node_received_at={},latest_frame=None)
        def update():
            gateway.nodes['fusion']={'rf_output_filter':self.policy.snapshot()}
            gateway.node_received_at['fusion']=time.time()
        def dispatch(topic,payload):
            self.policy.command(payload);update()
        update();bus.on_write=dispatch
        app=FastAPI();install_output_filter_api(app,gateway,name='rf_output_filter',route='/api/rf-output-filter',validator=validate)
        client=AsgiClient(app);state=client.get('/api/rf-output-filter').json()
        payload=self.command(block_unmatched=True, rid_position_enabled=True,
                             rid_position_gate_m=68., provisional_eo_large_sources=["eo_1112"])
        payload['save']=True
        self.assertEqual(client.post('/api/rf-output-filter/apply',json=payload).status_code,403)
        response=client.post('/api/rf-output-filter/apply',json=payload,headers={'X-Output-Filter-Token':state['token']})
        self.assertEqual(response.status_code,200)
        self.assertTrue(response.json()['result']['saved'])
        self.assertEqual(RFOutputFilter(self.path).settings, payload['settings'])
        self.assertEqual(response.json()['state']['settings'], payload['settings'])


if __name__=='__main__':
    unittest.main()
