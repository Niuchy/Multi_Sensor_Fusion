"""Mac/RK3588 RF evidence + DGX output-policy integration. Memory buses only."""
import copy
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'dds_swarm_fusion'))
from rf_classification import RFClassification
from test_rf_output_filter import row, rf
import test_rf_output_filter as rf_fixtures
import test_class_fusion as class_fixtures
from test_rf_preprocessing import report
from company_dds import Topics


class CompatibilityTests(unittest.TestCase):
    def setUp(self):
        self.fixture = rf_fixtures.RFPolicyTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.policy = self.fixture.policy
        self.admission = RFClassification(ROOT)

    def measurement(self, stamp, **kw):
        m = rf(stamp, **kw)
        m['rf_classification'] = self.admission.classify(SimpleNamespace(
            device_id=4001, target_id=m['track_id'], timestamp_ms=stamp,
            brand_model=m['model'], confidence=m['confidence']*100))
        return m

    def establish(self):
        for stamp in (1000,4000,7000):
            rows,_ = self.fixture.step(stamp, reports=[self.measurement(stamp)])
        self.assertEqual(rows[0]['cls'], 'drone')

    def test_device_disabled_cannot_be_overridden_by_output_allowlist(self):
        self.admission.devices['4001']['enabled'] = False
        for stamp in (1000,4000,7000):
            rows,_ = self.fixture.step(stamp, reports=[self.measurement(stamp)])
        self.assertEqual(rows[0]['rf_output']['state'], 'confirmed')
        self.assertEqual(rows[0]['cls'], 'unknown')

    def test_current_input_allowlist_is_authoritative_for_new_models(self):
        self.admission.devices['4001']['drone_models'] = ['VERIFIED_NEW_MODEL']
        for stamp in (1000,4000,7000):
            rows,_ = self.fixture.step(stamp, reports=[self.measurement(stamp, model='VERIFIED_NEW_MODEL')])
        self.assertEqual(rows[0]['cls'], 'drone')
        self.assertEqual(rows[0]['rf_classification']['model'], 'VERIFIED_NEW_MODEL')
        self.assertTrue(rows[0]['class_evidence'])

    def test_wrong_identity_or_stale_admission_cannot_label(self):
        for bad in ({'source_track_id':999}, {'timestamp_ms':0}, {'device_id':4002}, {'confidence':.9}):
            self.policy.reset()
            for stamp in (1000,4000,7000):
                m=self.measurement(stamp);m['rf_classification'].update(bad)
                rows,_=self.fixture.step(stamp,reports=[m])
            self.assertEqual(rows[0]['cls'],'unknown',bad)

    def test_core_rf_label_cannot_exempt_itself_from_hard_gate(self):
        self.policy.settings['block_unmatched']=True
        r=row(1000,cls='drone')
        r.update(class_basis='rf_model',class_evidence=True,rf_classification={'model':'OLD_CORE_MODEL'})
        rows,blocked=self.fixture.step(1000,rows=[r],reports=[self.measurement(1000,angle=130)])
        self.assertIn(1,blocked)
        self.assertEqual(rows[0]['cls'],'unknown')
        self.assertEqual(rows[0]['rf_core_classification']['model'],'OLD_CORE_MODEL')
        self.assertFalse(rows[0]['class_evidence'])

    def test_ui_off_suppresses_rf_fallback_but_preserves_sensor_class(self):
        self.policy.settings['enabled']=False
        for basis,expected in (('rf_model','unknown'),('sensor_class','drone')):
            r=row(1000,cls='drone');r.update(class_basis=basis,class_evidence=True)
            rows,blocked=self.fixture.step(1000,rows=[r],reports=[])
            self.assertEqual(rows[0]['cls'],expected)
            self.assertFalse(blocked)

    def test_controller_retracts_previous_output_class_immediately(self):
        self.establish()
        rows,_=self.fixture.step(8000,reports=[self.measurement(8000,model='Dji_control')])
        self.assertEqual(rows[0]['cls'],'unknown')
        self.assertEqual(self.policy.reports,{})

    def test_latest_nonmatching_report_cannot_refresh_old_class(self):
        self.establish()
        rows,_=self.fixture.step(8000,reports=[self.measurement(8000,angle=130)])
        self.assertEqual(rows[0]['cls'],'unknown')
        self.assertFalse(rows[0]['rf_output']['class_changed'])

    def test_serial_reassignment_restarts_evidence_not_identity_borrowing(self):
        for stamp in (1000,4000,7000):
            self.fixture.step(stamp,reports=[self.measurement(stamp,sn_id='A')])
        rows,_=self.fixture.step(8000,reports=[self.measurement(8000,sn_id='B')])
        self.assertEqual(rows[0]['cls'],'unknown')
        self.assertEqual(rows[0]['rf_output']['hits'],1)
        self.assertEqual(set(self.policy.reports),{('rf_df_4001',7,'B')})


class JoinedPipelineTests(unittest.TestCase):
    def setUp(self):
        self.p=class_fixtures.ClassPipelineTests();self.p.setUp()
        # Official-output geometry thresholds are a separate tested policy.
        self.p.fusion.output_filter.settings['enabled']=False

    def send_rf(self, stamp, **kw):
        return self.p.send(0x1B01, report(stamp,angle=45.,target_id=231,
            brand_model='Dji_Mavic3_T/Dji_Air3',confidence=89,**kw))

    def test_full_input_core_and_output_agree_with_three_real_positions(self):
        for stamp in (1000,4000,7000):
            self.p.radar(stamp)
            rows=self.send_rf(stamp+100)
        self.assertEqual(rows[0]['cls'],'drone')
        self.assertEqual(rows[0]['class_basis'],'rf_output_evidence')
        self.assertTrue(rows[0]['class_evidence'])
        self.assertEqual(rows[0]['rf_classification']['confirmation_reports'],2)
        self.assertEqual(rows[0]['rf_output']['points'],3)
        self.assertEqual(rows[0]['rf_output']['hits'],3)
        for stamp in (7600,8100):rows=self.send_rf(stamp)
        core=self.p.fusion.fusion.export()[0]
        self.assertEqual(core['class_basis'],'rf_model')
        self.assertEqual(rows[0]['class_basis'],'rf_output_evidence')
        self.assertIn('rf_core_classification',rows[0])
        for stamp in (8200,8300,8400):rows=self.p.eo(stamp,target_type=0)
        self.assertEqual(rows[0]['cls'],'bird')
        self.assertEqual(rows[0]['class_basis'],'sensor_class')
        self.assertEqual(self.send_rf(8500)[0]['cls'],'bird')

    def test_historical_core_label_alone_cannot_pass_new_output_rule(self):
        self.p.fusion.rf_output_filter.settings['block_unmatched']=True
        self.p.radar(1000)
        for stamp in (1100,1600,2100,2600,3100):rows=self.send_rf(stamp)
        self.assertEqual(self.p.fusion.fusion.export()[0]['cls'],'drone')
        self.assertEqual(rows[0]['cls'],'unknown')
        self.assertEqual(rows[0]['rf_output']['points'],1)
        self.assertTrue(rows[0]['rf_output']['blocked'])
        self.assertIn('rf_output_unconfirmed',self.p.fusion.output_filter.last_decisions[0]['reasons'])
        frame=self.p.bus.messages[Topics.FUSED_FRAME.name]
        self.assertEqual(len(frame['fused']),1)  # Still visible; no fake track deletion.

    def test_old_device_classification_switch_disables_both_paths(self):
        self.p.input.rf_classification.devices['4001']['enabled']=False
        for stamp in (1000,4000,7000):
            self.p.radar(stamp);rows=self.send_rf(stamp+100)
        for stamp in (7600,8100):rows=self.send_rf(stamp)
        self.assertEqual(rows[0]['cls'],'unknown')
        self.assertEqual(rows[0]['rf_output']['state'],'confirmed')
        self.assertEqual(self.p.fusion.fusion.export()[0]['cls'],'unknown')


if __name__=='__main__':unittest.main()
