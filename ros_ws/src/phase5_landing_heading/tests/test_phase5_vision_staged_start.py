"""Check real wrapper defers inference; mocks do not run ROS or vision models."""
import importlib.util
import json
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import MagicMock, patch

SCRIPT = Path(__file__).resolve().parents[1]/"scripts/phase5_runway_vision_launcher.py"
rospy = MagicMock()
packages = types.ModuleType("roslib.packages")
packages.find_node = MagicMock(return_value=["/tmp/preserved/scripts/runway_vision_node.py"])
roslib = types.ModuleType("roslib"); roslib.packages=packages
msg = types.ModuleType("std_msgs.msg"); msg.String=type("String",(),{})
std = types.ModuleType("std_msgs"); std.msg=msg
with patch.dict(sys.modules, {"rospy":rospy,"roslib":roslib,"roslib.packages":packages,
                              "std_msgs":std,"std_msgs.msg":msg}):
    spec=importlib.util.spec_from_file_location("p5_staged_wrapper",SCRIPT)
    wrapper=importlib.util.module_from_spec(spec);spec.loader.exec_module(wrapper)

class StagedVisionTest(unittest.TestCase):
    def setUp(self):
        rospy.reset_mock();rospy.Subscriber.side_effect=None
        rospy.get_param.return_value=False;rospy.is_shutdown.return_value=False
        self.valid={"gate_open":True,"handoff_observed":True,"latched_boot_nonce":123,
                    "status_age_sec":0.1,"px4_status_age_sec":0.1}

    def test_fresh_handoff_and_invalid_input_matrix(self):
        self.assertTrue(wrapper.handoff_start_allowed(self.valid))
        for name,value in [("gate_open",False),("gate_open",1),("handoff_observed",False),
                           ("latched_boot_nonce",0),("latched_boot_nonce",True),
                           ("latched_boot_nonce",2**64),("status_age_sec",0.501),
                           ("status_age_sec",-0.1),("status_age_sec",float("nan")),
                           ("px4_status_age_sec",None),("px4_status_age_sec",float("inf"))]:
            with self.subTest(name=name,value=value):
                payload=dict(self.valid);payload[name]=value
                self.assertFalse(wrapper.handoff_start_allowed(payload))
        self.assertFalse(wrapper.handoff_start_allowed(None))

    def test_shutdown_before_handoff_never_loads_preserved_model(self):
        rospy.is_shutdown.return_value=True
        with patch.object(wrapper.runpy,"run_path") as load:
            wrapper.main()
            load.assert_not_called()
        rospy.Subscriber.return_value.unregister.assert_called_once()

    def test_valid_gate_releases_wait_and_subscription(self):
        subscriber=MagicMock()
        def subscribe(topic, kind, callback, **kwargs):
            self.assertEqual(topic,"/phase5/phase5_landing_heading_gate/status")
            callback(types.SimpleNamespace(data=json.dumps(self.valid)))
            return subscriber
        rospy.Subscriber.side_effect=subscribe
        self.assertTrue(wrapper.wait_for_handoff())
        subscriber.unregister.assert_called_once()

    def test_handoff_loads_original_implementation_once(self):
        constructor=MagicMock()
        with patch.object(wrapper,"configure_inference_threads") as configure, \
             patch.object(wrapper,"wait_for_handoff",return_value=True), \
             patch.object(wrapper.runpy,"run_path",return_value={"RunwayVisionNode":constructor}) as load:
            wrapper.main()
            load.assert_called_once_with("/tmp/preserved/scripts/runway_vision_node.py",run_name="phase5_preserved_vision")
            constructor.assert_called_once()
            configure.assert_called_once()
            rospy.spin.assert_called_once()

if __name__=="__main__":unittest.main()
