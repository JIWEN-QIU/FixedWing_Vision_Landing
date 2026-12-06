"""Phase5 callback clock/cache serialization and preserved-model thread policy."""
import importlib.util
from pathlib import Path
import sys
import threading
import time
import types
import unittest
from unittest.mock import MagicMock, patch

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"

def load(name, filename):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / filename)
    module = importlib.util.module_from_spec(spec)
    packages = types.ModuleType("roslib.packages")
    roslib = types.ModuleType("roslib"); roslib.packages = packages
    msg = types.ModuleType("std_msgs.msg"); msg.String = lambda value: value
    with patch.dict(sys.modules, {"rospy":MagicMock(), "std_msgs":types.ModuleType("std_msgs"),
                                "std_msgs.msg":msg, "roslib":roslib, "roslib.packages":packages}):
        spec.loader.exec_module(module)
    return module

class TimingTest(unittest.TestCase):
    def test_clock_sampled_inside_lock_and_callback_cache_access_serialized(self):
        module = load("p5_timing_bridge", "phase5_landing_heading_bridge.py")
        node = module.Phase5LandingHeadingBridgeNode.__new__(module.Phase5LandingHeadingBridgeNode)
        node._bridge_lock = threading.Lock()
        observed = []; busy = [0]; overlap = []
        def operation(*args):
            now = args[-1]
            busy[0] += 1
            if busy[0] != 1: overlap.append(True)
            observed.append(now)
            time.sleep(0.002)
            busy[0] -= 1
            return {"px4_status_age_sec":0.0}
        node._bridge = types.SimpleNamespace(consume_guidance=operation, status_observation=operation,
                                            operator_observation=lambda now:{})
        node._status_pub = MagicMock(); node._operator_status_pub = MagicMock()
        real_clock = module.time.monotonic
        def clock():
            self.assertTrue(node._bridge_lock.locked())
            return real_clock()
        with patch.object(module.time,"monotonic",side_effect=clock):
            threads = [threading.Thread(target=node._guidance_callback,
                       args=(types.SimpleNamespace(data="{}"),)) if n%2 else
                       threading.Thread(target=node._publish_status,args=(None,)) for n in range(20)]
            for thread in threads: thread.start()
            for thread in threads: thread.join()
        self.assertEqual(20,len(observed)); self.assertFalse(overlap)
        self.assertEqual(sorted(observed),observed)

    def test_thread_argument_is_a_real_launch_declaration(self):
        import xml.etree.ElementTree as ET
        root = ET.parse(SCRIPTS.parent / "launch/phase5_landing_heading.launch").getroot()
        declarations = root.findall("arg[@name='phase5_torch_num_threads']")
        self.assertEqual(1, len(declarations))
        self.assertEqual("3", declarations[0].get("default"))

    def test_phase5_thread_counts_and_bad_input_fail_closed(self):
        module = load("p5_cpu_wrapper", "phase5_runway_vision_launcher.py")
        torch = MagicMock()
        with patch.dict(sys.modules,{"torch":torch}), patch.dict(module.os.environ,
                {"PHASE5_TORCH_NUM_THREADS":"3", "PHASE5_TORCH_INTEROP_THREADS":"1"}):
            module.configure_inference_threads()
            torch.set_num_threads.assert_called_once_with(3)
            torch.set_num_interop_threads.assert_called_once_with(1)
            for value in ("0","-1","bad"):
                with patch.dict(module.os.environ,{"PHASE5_TORCH_NUM_THREADS":value}):
                    with self.assertRaises(RuntimeError): module.configure_inference_threads()

if __name__ == "__main__": unittest.main()
