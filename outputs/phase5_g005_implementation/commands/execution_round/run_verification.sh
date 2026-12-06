#!/usr/bin/env bash
# Plan step 10: the minimal verification commands, each with its real cwd and argv.
set -u
ROOT=/home/raychill/FixedWing_Vision_Landing
OUT=$ROOT/outputs/phase5_g005_implementation/post_change/execution_round
mkdir -p "$OUT"

run() { # name cwd argv...
  local name=$1 cwd=$2; shift 2
  echo "=== $name ==="
  echo "cwd=$cwd"
  echo "argv=$*"
  ( cd "$cwd" && env PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages "$@" ) \
      > "$OUT/$name.log" 2>&1
  echo "exit=$? log=$OUT/$name.log"
}

run full_chain "$ROOT" python3 PX4-Autopilot/test/phase5_landing_full_chain_test.py
run navbind    "$ROOT" python3 PX4-Autopilot/test/phase5_navigator_landing_binding_test.py
run differential "$ROOT" python3 PX4-Autopilot/test/phase5_phase3_differential_test.py
run ros_phase5 "$ROOT" python3 -m unittest discover -s ros_ws/src/phase5_landing_heading/tests -p 'test_*.py'
run fulltree_class "$ROOT/PX4-Autopilot" env PYTHONPATH=test python3 -m unittest -v phase5_phase3_differential_test.Phase5Phase3FullTreeDifferentialTest
run acceptance_gate "$ROOT" python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_implementation/execution_round_gate
run firmware_build "$ROOT/PX4-Autopilot" make px4_sitl_default
echo "ALL DONE"
