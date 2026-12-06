#!/usr/bin/env bash
# Plan step 12: run the full command set for THIS revision, each with its real cwd, argv, exit
# status and raw log. Nothing here writes to the production tree.
#
# Resource caps from the plan, enforced by `timeout` where a command can exceed them:
#   * one test build (functional-Phase5G005Lifecycle / px4_sitl_test)   : 2400 s
#   * one lifecycle scenario process                                    :  120 s
#   * temp space used by the suites                                     :   ~2 GB
set -u
ROOT=/home/raychill/FixedWing_Vision_Landing
OUT=$ROOT/outputs/phase5_g005_construction/step12
LOGS=$OUT/logs
mkdir -p "$LOGS"

# The PX4 build needs a CMake newer than the system 3.16.3; the local 3.25.3 is the one the earlier
# rounds built with, so it is put first on PATH for every command below.
CMAKE_BIN=/home/raychill/.local/cmake-3.25.3/bin

rc_all=0
run() { # name cwd timeout argv...
  local name=$1 cwd=$2 tmo=$3; shift 3
  echo "=== $name ==="
  echo "cwd=$cwd"
  echo "argv=$*"
  {
    echo "cwd=$cwd"
    echo "argv=$*"
    echo "timeout_s=$tmo"
    echo "PATH=$CMAKE_BIN:$PATH"
    echo "PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages"
    echo "start=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  } > "$LOGS/$name.log"
  local t0=$SECONDS
  ( cd "$cwd" && PATH="$CMAKE_BIN:$PATH" timeout "$tmo" \
      env PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages "$@" ) \
      >> "$LOGS/$name.log" 2>&1
  local rc=$?
  echo "end=$(date -u +%Y-%m-%dT%H:%M:%SZ) elapsed_s=$((SECONDS - t0)) exit=$rc" >> "$LOGS/$name.log"
  echo "exit=$rc elapsed_s=$((SECONDS - t0)) log=$LOGS/$name.log"
  [ "$rc" -ne 0 ] && rc_all=1
  return 0
}

echo "### start $(date -u +%Y-%m-%dT%H:%M:%SZ)"

# --- 0. pins: the five frozen files, before anything else touches a build tree -----
run pins "$ROOT" 60 bash -c '
  cd PX4-Autopilot/test
  sha256sum phase5_navigator_landing_binding_harness.cpp \
            phase5_landing_full_chain_test.py \
            phase5_evidence_validity_state_test.py \
            phase5_neutral_reset_composition_test.py \
            phase5_rollout_snapshot_test.py
'

# --- 1. the pinned pre-existing suites (the five) ----------------------------------
run pinned_binding_suite "$ROOT" 1200 python3 PX4-Autopilot/test/phase5_navigator_landing_binding_test.py
run pinned_evidence_validity "$ROOT" 600 python3 PX4-Autopilot/test/phase5_evidence_validity_state_test.py
run pinned_neutral_reset    "$ROOT" 600 python3 PX4-Autopilot/test/phase5_neutral_reset_composition_test.py
run pinned_rollout_snapshot "$ROOT" 600 python3 PX4-Autopilot/test/phase5_rollout_snapshot_test.py
run pinned_full_chain       "$ROOT" 900 python3 PX4-Autopilot/test/phase5_landing_full_chain_test.py

# --- 2. the rest of the Phase 5 PX4 suites ----------------------------------------
run reserved_vision_production "$ROOT" 900 python3 PX4-Autopilot/test/phase5_reserved_vision_production_test.py
run consumer_rebuild_proof     "$ROOT" 900 python3 PX4-Autopilot/test/phase5_consumer_rebuild_proof_test.py
run phase3_differential        "$ROOT" 1200 python3 PX4-Autopilot/test/phase5_phase3_differential_test.py
run fulltree_class             "$ROOT/PX4-Autopilot" 1200 env PYTHONPATH=test python3 -m unittest -v phase5_phase3_differential_test.Phase5Phase3FullTreeDifferentialTest
run evidence_admission         "$ROOT" 600 python3 PX4-Autopilot/test/phase5_evidence_admission_test.py
run session_record_snapshot    "$ROOT" 600 python3 PX4-Autopilot/test/phase5_session_record_snapshot_test.py
run landing_geometry_snapshot  "$ROOT" 600 python3 PX4-Autopilot/test/phase5_landing_geometry_snapshot_test.py
run landing_geometry_native    "$ROOT" 600 python3 PX4-Autopilot/test/phase5_landing_geometry_native_conformance_test.py
run mission_overlay_snapshot   "$ROOT" 600 python3 PX4-Autopilot/test/phase5_mission_overlay_snapshot_test.py
run landing_fault_snapshot     "$ROOT" 600 python3 PX4-Autopilot/test/phase5_landing_fault_snapshot_test.py

# --- 3. the Phase 5 ROS suites, including the step-8 matrix ------------------------
run ros_phase5_all "$ROOT" 900 python3 -m unittest discover -s ros_ws/src/phase5_landing_heading/tests -p 'test_*.py' -v
run ros_matrix    "$ROOT/ros_ws/src/phase5_landing_heading/tests" 300 python3 -m unittest -v test_phase5_quality_edge_transport_matrix

# --- 4. the BUILD_TESTING-only functional target, built then run one to a process ---
run lifecycle_build "$ROOT/PX4-Autopilot" 2400 bash -c 'make px4_sitl_test && ninja -C build/px4_sitl_test functional-Phase5G005Lifecycle'
run lifecycle_gate  "$ROOT/PX4-Autopilot" 1200 python3 test/phase5_g005_production_test.py

# --- 5. the executed production differential (already recorded; re-run for the log) -
run production_driver "$ROOT" 2400 python3 outputs/phase5_g005_construction/run_production_driver.py

# --- 6. the acceptance gate, into a fresh evidence dir -----------------------------
run acceptance_gate "$ROOT" 1800 python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_construction/step12/gate

# --- 7. the Phase 3 baseline, which must not have moved ----------------------------
run phase3_state_test "$ROOT/PX4-Autopilot" 600 python3 test/phase3_ground_alignment_state_test.py -v
run triad_hash "$ROOT/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane" 60 python3 -c "
import hashlib
h=[hashlib.sha256(open(f,'rb').read()).hexdigest() for f in ('phase3_steerable_plane.sdf.jinja','phase3_steerable_plane.sdf','phase3_steerable_plane.sdf.last_generated')]
print(hashlib.sha256(('\n'.join(h)+'\n').encode()).hexdigest())
"

# --- 8. the firmware build ---------------------------------------------------------
run firmware_build "$ROOT/PX4-Autopilot" 2400 make px4_sitl_default

echo "### end $(date -u +%Y-%m-%dT%H:%M:%SZ)"
echo "### overall_rc=$rc_all"
exit "$rc_all"
