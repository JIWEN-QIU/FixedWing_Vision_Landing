#!/usr/bin/env python3
"""Reuse the preserved vision implementation; add only Phase5 lifetime ownership."""
import json
import math
import os
import threading
from pathlib import Path
import runpy
import sys
import time
import roslib.packages
import rospy
from std_msgs.msg import String
# Catkin devel relays are executable wrappers, not importable modules.
# __file__ points to this source script through the generated relay.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from phase5_vision_lifecycle import Phase5VisionLifecycle

def handoff_start_allowed(payload):
    """Model preparation only; PX4 still owns all landing and wheel authority."""
    if not isinstance(payload, dict):
        return False
    boot = payload.get('latched_boot_nonce')
    if (payload.get('gate_open') is not True or payload.get('handoff_observed') is not True
            or type(boot) is not int or not 0 < boot < 2**64):
        return False
    for name in ('status_age_sec', 'px4_status_age_sec'):
        age = payload.get(name)
        if type(age) not in (int, float) or not math.isfinite(age) or not 0 <= age <= 0.5:
            return False
    return True


def wait_for_handoff():
    ready = threading.Event()
    def observe_gate(message):
        try:
            payload = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if handoff_start_allowed(payload):
            ready.set()
    subscriber = rospy.Subscriber('/phase5/phase5_landing_heading_gate/status',
                                  String, observe_gate, queue_size=1)
    rospy.loginfo('Phase5 vision waiting for verified takeoff handoff before loading model')
    try:
        while not rospy.is_shutdown():
            if ready.wait(0.1):
                return True
        return False
    finally:
        subscriber.unregister()


def configure_inference_threads():
    """Same CPU thread counts as Phase3; configure before importing its inference code."""
    values = []
    for name, default in (("PHASE5_TORCH_NUM_THREADS", "3"),
                          ("PHASE5_TORCH_INTEROP_THREADS", "1")):
        value = os.environ.get(name, default)
        if not value.isdecimal() or int(value) < 1:
            raise RuntimeError(f"{name} must be a positive integer")
        values.append(int(value))
    import torch
    torch.set_num_threads(values[0])
    torch.set_num_interop_threads(values[1])


def main():
    rospy.init_node('runway_vision')
    if rospy.get_param('~disable_after_handoff', True) is not False:
        raise RuntimeError('Phase5 vision must survive the takeoff handoff')
    if not wait_for_handoff():
        return
    configure_inference_threads()
    candidates = [Path(p).resolve() for p in roslib.packages.find_node('runway_vision','runway_vision_node.py')]
    source = [p for p in candidates if p.parent.name=='scripts']
    installed = [p for p in candidates if p.parent.name=='runway_vision']
    selected = source or installed
    if len(selected)!=1:
        raise RuntimeError('ambiguous preserved runway vision entry')
    sys.path.insert(0,str(selected[0].parent))
    module = runpy.run_path(str(selected[0]),run_name='phase5_preserved_vision')
    node = module['RunwayVisionNode']()
    lifecycle = Phase5VisionLifecycle()
    def observe(message):
        try:
            complete = lifecycle.observe(json.loads(message.data),time.monotonic())
        except (ValueError,TypeError,AttributeError):
            return
        if complete:
            node._pause_phase3_inference('Phase5 PX4-confirmed disarm')
            rospy.signal_shutdown('Phase5 flight completed: inference released')
    subscription = rospy.Subscriber('/phase5/phase5_landing_heading_bridge/operator_status',String,observe,queue_size=1)
    rospy.spin()

if __name__=='__main__':
    main()
