#!/bin/bash
# Headless Astrobee/AstroLoc demo: (1) localization unit tests, (2) simulator run with motion
# commands, comparing the graph-based localizer with Gazebo ground truth.
# Prints "[demo] RESULT: PASS|FAIL" and exits 0|1.
set -u
WS=/src/astrobee
DEMO_SKIP_TESTS=${DEMO_SKIP_TESTS:-0}
DEMO_SKIP_SIM=${DEMO_SKIP_SIM:-0}
DEMO_TOL_POS=${DEMO_TOL_POS:-0.30}     # m, allowed final distance to each move target (truth)
DEMO_TOL_LOC=${DEMO_TOL_LOC:-0.20}     # m, allowed localization RMSE vs ground truth
DEMO_SPEED=${DEMO_SPEED:-1}
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11742}
export ROS_HOSTNAME=localhost
source /opt/ros/noetic/setup.bash
source $WS/devel/setup.bash
export ASTROBEE_RESOURCE_DIR=/opt/astrobee/share/astrobee/resources
OUT=/tmp/demo; mkdir -p $OUT
ok=1

log() { echo "[demo] $*"; }

if [ "$DEMO_SKIP_TESTS" != 1 ]; then
  log "=== Part 1: unit tests of the AstroLoc localization packages ==="
  pkgs=$(cat /opt/demo_test_pkgs.txt)
  cd $WS
  # run the tests (built at image build time), 1 job, quiet; then summarize
  catkin build --no-status --no-deps -j1 -p1 $pkgs --make-args test -j1 > $OUT/tests.log 2>&1 || true
  catkin_test_results build > $OUT/test_results.txt 2>&1; trc=$?
  grep -E "^Summary|tests, " $OUT/test_results.txt | tail -3
  for p in $pkgs; do
    s=$(catkin_test_results build/$p 2>/dev/null | grep '^Summary' | sed 's/Summary: //')
    log "  $p: ${s:-no results}"
  done
  if [ $trc -ne 0 ]; then log "unit tests: FAILURES"; grep -E "FAILURE|failed" $OUT/test_results.txt | head -20; ok=0; else log "unit tests: all passed"; fi
fi

if [ "$DEMO_SKIP_SIM" != 1 ]; then
  log "=== Part 2: headless simulation (Gazebo server, ISS world, graph localizer) ==="
  roscore -p ${ROS_MASTER_URI##*:} > $OUT/roscore.log 2>&1 &
  sleep 3
  xvfb-run -a -s "-screen 0 1024x768x24" roslaunch astrobee sim.launch dds:=false robot:=sim_pub rviz:=false sviz:=false \
      speed:=$DEMO_SPEED output:=log > $OUT/sim.log 2>&1 &
  SIMPID=$!
  # wait for the localizer to publish
  for i in $(seq 1 180); do
    if timeout 2 rostopic echo -n1 /gnc/ekf/confidence >/dev/null 2>&1; then break; fi; sleep 1
  done
  timeout 2 rostopic echo -n1 /gnc/ekf/header >/dev/null 2>&1 && log "localizer up after ~${i}s" || { log "localizer never published /gnc/ekf"; ok=0; }
  # wait for the executive to accept commands
  for i in $(seq 1 120); do
    timeout 10 rosrun executive teleop_tool -get_state > $OUT/state.txt 2>&1 && grep -qi "ready\|docked" $OUT/state.txt && break; sleep 2
  done
  cat $OUT/state.txt | head -3
  python3 /opt/demo/loc_monitor.py $OUT/loc_stats.txt > $OUT/monitor.log 2>&1 &
  MONPID=$!
  sleep 2
  run_cmd() { log "teleop_tool $*"; timeout 300 rosrun executive teleop_tool "$@" 2>&1 | tr "\r" "\n" | grep -v "^ *pos:" | tail -3 | sed 's/^/    /'; return ${PIPESTATUS[0]}; }
  truth_pos() { timeout 5 rostopic echo -n1 /loc/truth/pose/pose/position 2>/dev/null | awk '/x:|y:|z:/{printf "%s ", $2}'; }
  check_target() {  # x y z
    p=($(truth_pos)); d=$(python3 -c "import math;print('%.3f'%math.dist([$1,$2,$3],[${p[0]},${p[1]},${p[2]}]))")
    log "  truth position: ${p[*]} target: $1 $2 $3 error: $d m"
    python3 -c "import sys;sys.exit(0 if $d < $DEMO_TOL_POS else 1)" || { log "  target error above ${DEMO_TOL_POS} m"; ok=0; }
  }
  for t in /graph_loc/state /loc/ml/features /hw/imu /gnc/ekf; do
    r=$(timeout 8 rostopic hz -w 50 $t 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
    log "  topic $t rate: ${r:-none} Hz"
  done
  run_cmd -undock || { log "undock failed"; ok=0; }
  log "  truth position after undock: $(truth_pos)"
  run_cmd -move -pos "10.9 -8.5 4.6" || { log "move 1 failed"; ok=0; }
  check_target 10.9 -8.5 4.6
  run_cmd -move -pos "11.0 -7.0 4.6" -att "1.5708 0 0 1" || { log "move 2 failed"; ok=0; }
  check_target 11.0 -7.0 4.6
  kill -INT $MONPID; wait $MONPID
  log "Localization (/gnc/ekf vs /loc/truth/pose) over the whole run:"
  sed 's/^/[demo]   /' $OUT/loc_stats.txt
  rmse=$(awk '/pos_rmse_m/{print $2}' $OUT/loc_stats.txt)
  if [ -z "$rmse" ] || ! python3 -c "import sys;sys.exit(0 if $rmse < $DEMO_TOL_LOC else 1)"; then log "localization RMSE missing or above ${DEMO_TOL_LOC} m"; ok=0; fi
  kill -INT $SIMPID 2>/dev/null; sleep 5; pkill -INT -f roslaunch; sleep 3; pkill -f gzserver; pkill -f rosmaster; pkill -f roscore
fi

if [ $ok = 1 ]; then log "RESULT: PASS"; exit 0; else log "RESULT: FAIL"; exit 1; fi
