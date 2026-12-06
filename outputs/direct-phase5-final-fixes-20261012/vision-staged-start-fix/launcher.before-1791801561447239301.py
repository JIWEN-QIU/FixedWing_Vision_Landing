#!/usr/bin/env python3
"""Reuse the preserved vision implementation; add only Phase5 lifetime ownership."""
import json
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

def main():
    rospy.init_node('runway_vision')
    if rospy.get_param('~disable_after_handoff', True) is not False:
        raise RuntimeError('Phase5 vision must survive the takeoff handoff')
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
