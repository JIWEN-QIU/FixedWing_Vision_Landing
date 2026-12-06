#!/bin/bash
# The post-change battery, run over exactly the suites the pre-change battery ran
# (outputs/phase5_g005_implementation/pre_change/battery.log), in the same order, with each
# command's real cwd, argv and exit code recorded next to its result. The Phase 3 state test is
# expected to keep its exact three-failure G001 waiver; every other suite is expected to stay at
# its baseline. `phase5_landing_full_chain_test.py` is the one suite that is not run here: its 27
# tests take minutes, so it is run on its own and its record is kept beside this file.
set -u

OUT=/home/raychill/FixedWing_Vision_Landing/outputs/phase5_g005_implementation/post_change/battery.log
: > "$OUT"

run() {
	local name="$1" dir="$2"
	shift 2
	local body
	body=$(mktemp)
	local argv
	argv=$(printf '%s,' "$@")
	argv="[${argv%,}]"

	(
		cd "$dir" || exit 111
		"$@" > "$body" 2>&1
		echo $? > "$body.rc"
	)

	local rc
	rc=$(cat "$body.rc")

	{
		echo "### $name"
		echo "exit=$rc cwd=$dir argv=$argv"
		cat "$body"
	} >> "$OUT"

	rm -f "$body" "$body.rc"
}

run phase5_rollout_snapshot_test          /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase5_rollout_snapshot_test.py
run phase5_neutral_reset_composition_test /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase5_neutral_reset_composition_test.py
run phase5_navigator_landing_binding_test /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase5_navigator_landing_binding_test.py
run phase3_ground_alignment_state_test    /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase3_ground_alignment_state_test.py
run phase3_ground_alignment_protocol_test /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase3_ground_alignment_protocol_test.py
run phase5_evidence_admission_test        /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase5_evidence_admission_test.py
run phase5_evidence_validity_state_test   /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase5_evidence_validity_state_test.py
run phase5_landing_geometry_snapshot_test /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase5_landing_geometry_snapshot_test.py
run phase5_landing_fault_snapshot_test    /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase5_landing_fault_snapshot_test.py
run phase5_session_record_snapshot_test   /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase5_session_record_snapshot_test.py
run phase5_mission_overlay_snapshot_test  /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot /usr/bin/python3 test/phase5_mission_overlay_snapshot_test.py

echo "BATTERY_DONE" >> "$OUT"
