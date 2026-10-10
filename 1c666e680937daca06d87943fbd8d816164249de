#!/usr/bin/env python3
"""Apply the recorded Phase 1 pose once Gazebo exposes the plane model."""

import math

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, SetModelState
from std_srvs.srv import Empty


def assert_close(name: str, actual: float, expected: float, tolerance: float) -> None:
    if not math.isfinite(actual) or abs(actual - expected) > tolerance:
        raise rospy.ROSException(f"{name}: actual={actual:.9f}, expected={expected:.9f}, tolerance={tolerance}")


def main() -> None:
    rospy.init_node("set_phase1_baseline_pose")
    rospy.wait_for_service("/gazebo/set_model_state", timeout=30.0)
    rospy.wait_for_service("/gazebo/get_model_state", timeout=30.0)
    pause_physics = rospy.ServiceProxy("/gazebo/pause_physics", Empty)
    unpause_physics = rospy.ServiceProxy("/gazebo/unpause_physics", Empty)
    rospy.wait_for_service("/gazebo/pause_physics", timeout=30.0)
    rospy.wait_for_service("/gazebo/unpause_physics", timeout=30.0)
    pause_physics()
    state = ModelState()
    state.model_name = "plane"
    state.reference_frame = "world"
    state.pose.position.x = 0.0
    state.pose.position.y = 1.0
    state.pose.position.z = 0.2
    state.pose.orientation.x = 0.0
    state.pose.orientation.y = 0.0
    state.pose.orientation.z = -0.382683
    state.pose.orientation.w = 0.923880
    state.twist.linear.x = 0.0
    state.twist.linear.y = 0.0
    state.twist.linear.z = 0.0
    state.twist.angular.x = 0.0
    state.twist.angular.y = 0.0
    state.twist.angular.z = 0.0
    primary_error = None
    try:
        result = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)(state)
        if not result.success:
            raise rospy.ROSException(result.status_message)
        observed = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)(
            state.model_name,
            state.reference_frame,
        )
        if not observed.success:
            raise rospy.ROSException(observed.status_message)
        checks = (
            ("position.x", observed.pose.position.x, 0.0, 0.02),
            ("position.y", observed.pose.position.y, 1.0, 0.02),
            ("position.z", observed.pose.position.z, 0.2, 0.02),
            ("orientation.x", observed.pose.orientation.x, 0.0, 0.001),
            ("orientation.y", observed.pose.orientation.y, 0.0, 0.001),
            ("orientation.z", observed.pose.orientation.z, -0.382683, 0.001),
            ("orientation.w", observed.pose.orientation.w, 0.923880, 0.001),
            ("twist.linear.x", observed.twist.linear.x, 0.0, 0.001),
            ("twist.linear.y", observed.twist.linear.y, 0.0, 0.001),
            ("twist.linear.z", observed.twist.linear.z, 0.0, 0.001),
            ("twist.angular.x", observed.twist.angular.x, 0.0, 0.001),
            ("twist.angular.y", observed.twist.angular.y, 0.0, 0.001),
            ("twist.angular.z", observed.twist.angular.z, 0.0, 0.001),
        )
        for name, actual, expected, tolerance in checks:
            assert_close(name, actual, expected, tolerance)
    except Exception as exc:
        primary_error = exc
        raise
    finally:
        try:
            unpause_physics()
        except Exception as unpause_exc:
            if primary_error is None:
                raise
            rospy.logerr("Could not resume Gazebo physics after pose setup failure: %s", unpause_exc)
    rospy.loginfo("Applied and verified Phase 1 baseline pose for %s", state.model_name)


if __name__ == "__main__":
    main()
