import copy
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from phase5_vision_lifecycle import Phase5VisionLifecycle

def observation(boot=3, session=7, age=0.1, executed=1, transition=1):
    return {'received_monotonic_sec':10., 'operator_messages': {
      'PHASE5_OPERATOR_ROLLOUT': {'present':True, 'age_sec':age, 'sample': {
          'protocol_version':1, 'timestamp':100, 'session_active':1,
          'px4_boot_nonce':3, 'armed_session_id':7}},
      'PHASE5_OPERATOR_DISARM': {'present':True, 'age_sec':age, 'sample': {
          'protocol_version':1, 'timestamp':150, 'px4_boot_nonce':boot,
          'armed_session_id':session, 'disarm_executed':executed,
          'disarm_transition':transition, 'disarm_timestamp':123}},
      'PHASE5_OPERATOR_ORIGIN': {'present':True, 'age_sec':age, 'sample': {
          'protocol_version':1, 'timestamp':160, 'px4_boot_nonce':3,
          'armed_session_id':7, 'vehicle_armed':0, 'vehicle_status_valid':1, 'vehicle_status_timestamp':150}}}}

class LifecycleTest(unittest.TestCase):
    def test_confirmed_disarm_releases_once(self):
        gate=Phase5VisionLifecycle()
        self.assertTrue(gate.observe(observation(),10.1))
        self.assertFalse(gate.observe(observation(),10.1))

    def test_approval_alone_cannot_release(self):
        self.assertFalse(Phase5VisionLifecycle().observe(observation(executed=0),10.1))

    def test_cross_flight_cannot_release(self):
        for boot,session in [(9,7),(3,9)]:
            self.assertFalse(Phase5VisionLifecycle().observe(observation(boot,session),10.1))

    def test_stale_or_replayed_envelope_cannot_release(self):
        self.assertFalse(Phase5VisionLifecycle().observe(observation(age=1),10.1))
        self.assertFalse(Phase5VisionLifecycle().observe(observation(),11))

    def test_summed_sample_and_delivery_age_is_bounded(self):
        self.assertFalse(Phase5VisionLifecycle().observe(observation(age=.3),10.3))
        self.assertTrue(Phase5VisionLifecycle().observe(observation(age=.2),10.2))

    def test_transition_and_actual_timestamp_required(self):
        self.assertFalse(Phase5VisionLifecycle().observe(observation(transition=0),10.1))
        for value in (0,99,151):
            p=observation()
            p['operator_messages']['PHASE5_OPERATOR_DISARM']['sample']['disarm_timestamp']=value
            self.assertFalse(Phase5VisionLifecycle().observe(p,10.1))

    def test_native_disarm_with_cleared_commander_binding(self):
        self.assertTrue(Phase5VisionLifecycle().observe(
            observation(boot=0,session=0,transition=2),10.1))

    def test_native_disarm_does_not_require_phase5_only_execution_flag(self):
        self.assertTrue(Phase5VisionLifecycle().observe(
            observation(boot=0,session=0,transition=2,executed=0),10.1))

    def test_native_disarm_without_independent_state_cannot_release(self):
        for field,value in [('vehicle_armed',1),('vehicle_status_valid',0),('vehicle_status_timestamp',0),
                            ('vehicle_status_timestamp',122),('timestamp',122),
                            ('px4_boot_nonce',9),('armed_session_id',9)]:
            p=observation(boot=0,session=0,transition=2)
            p['operator_messages']['PHASE5_OPERATOR_ORIGIN']['sample'][field]=value
            self.assertFalse(Phase5VisionLifecycle().observe(p,10.1))
        p=observation(boot=0,session=0,transition=2)
        del p['operator_messages']['PHASE5_OPERATOR_ORIGIN']
        self.assertFalse(Phase5VisionLifecycle().observe(p,10.1))

    def test_native_disarm_otherflight_stale_origin_or_partial_binding_cannot_release(self):
        for boot,session in [(9,7),(3,9),(0,7),(3,0)]:
            self.assertFalse(Phase5VisionLifecycle().observe(
                observation(boot=boot,session=session,transition=2),10.1))
        p=observation(boot=0,session=0,transition=2)
        p['operator_messages']['PHASE5_OPERATOR_ORIGIN']['age_sec']=.45
        self.assertFalse(Phase5VisionLifecycle().observe(p,10.1))

    def test_no_observed_active_flight_cannot_release(self):
        p=observation()
        p['operator_messages']['PHASE5_OPERATOR_ROLLOUT']['sample']['session_active']=0
        self.assertFalse(Phase5VisionLifecycle().observe(p,10.1))

    def test_mode_exit_preserves_identity_until_actual_native_disarm(self):
        gate=Phase5VisionLifecycle()
        self.assertFalse(gate.observe(observation(executed=0),10.1))
        p=observation(boot=0,session=0,transition=2)
        p['operator_messages']['PHASE5_OPERATOR_ROLLOUT']['sample']['session_active']=0
        self.assertTrue(gate.observe(p,10.1))

    def test_late_cached_active_frame_does_not_hide_confirmed_native_disarm(self):
        gate=Phase5VisionLifecycle()
        self.assertFalse(gate.observe(observation(executed=0),10.1))
        p=observation(boot=0,session=0,transition=2)
        p['operator_messages']['PHASE5_OPERATOR_ROLLOUT']['sample']['timestamp']=140
        self.assertTrue(gate.observe(p,10.1))

    def test_origin_vehicle_state_time_must_be_coherent(self):
        for record_time,status_time in [(160,161),(600200,150)]:
            p=observation(boot=0,session=0,transition=2)
            p['operator_messages']['PHASE5_OPERATOR_ORIGIN']['sample'].update(
                timestamp=record_time,vehicle_status_timestamp=status_time)
            self.assertFalse(Phase5VisionLifecycle().observe(p,10.1))

    def test_rearm_invalidates_prior_disarm(self):
        gate=Phase5VisionLifecycle()
        self.assertFalse(gate.observe(observation(executed=0),10.1))
        p=observation()
        p['operator_messages']['PHASE5_OPERATOR_ROLLOUT']['sample'].update(
            armed_session_id=8,timestamp=140)
        self.assertFalse(gate.observe(p,10.1))

    def test_unknown_protocol_or_malformed_messages_cannot_release(self):
        for name in ('PHASE5_OPERATOR_ROLLOUT','PHASE5_OPERATOR_DISARM'):
            p=observation()
            p['operator_messages'][name]['sample']['protocol_version']=2
            self.assertFalse(Phase5VisionLifecycle().observe(p,10.1))
        self.assertFalse(Phase5VisionLifecycle().observe(
            {'received_monotonic_sec':10.,'operator_messages':None},10.1))

if __name__=='__main__':
    unittest.main()
