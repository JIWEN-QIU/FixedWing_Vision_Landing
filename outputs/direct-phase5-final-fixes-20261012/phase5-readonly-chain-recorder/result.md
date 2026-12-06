# Phase5 passive chain recorder

Enabled automatically by the existing Phase5 launch. Fourteen read-only subscriptions record raw vision validity/heading/lateral/confidence/latencies/source, RunwayState, GuidanceCommand, gated GuidanceCommand, gate status, bridge transmit/status and PX4 operator telemetry. Each record has local monotonic receive time and ROS simulation time. No Publisher, service request or control operation is used. Records are flushed asynchronously and normal shutdown writes counts.

Next user-run simulation writes /home/raychill/.ros/phase5_chain_evidence/<run-id>/phase5_chain_evidence.jsonl and summary.json. Existing Phase3 recorder and visual source remain unchanged. Actual PX4 receiver state continues to be corroborated with ULog.

Verification: isolated mock messages for all 14 subscriptions, raw-value/timestamp/count/shutdown checks passed; launch XML passed; catkin package build exit 0; executable relay present; git diff --check passed. No simulation started.

Phase3 and Phase5 use the same RunwayVisionNode, RunwayInferenceEngine and best.pt path. Sixteen common inference parameters agree, including CPU device, 384x168 input, smoothing and mask geometry. Model SHA256 is recorded in verification.json. They are separate instances with different lifecycle, namespace and process scheduling.
