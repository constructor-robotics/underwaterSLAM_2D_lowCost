#!/bin/bash
# Headless demo: bag -> ekfNode + rosSlamTest -> recorder -> /out + PASS/FAIL line.
# Env: DEMO_DURATION (s of bag to play, 0 = whole 53-min bag), DEMO_RATE (playback rate),
#      BAG (default /data/ValentinBunkerKellerNew), OUT_DIR (default /out).
set -u
BAG=${BAG:-/data/ValentinBunkerKellerNew}
export OUT_DIR=${OUT_DIR:-/out}
DUR=${DEMO_DURATION:-600}; RATE=${DEMO_RATE:-1.0}
D=/ws/src/low_cost_underwater_slam/docker
mkdir -p "$OUT_DIR"; rm -f "$OUT_DIR/.idle"
echo "[demo] bag=$BAG duration=${DUR}s rate=$RATE ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"

ros2 launch $D/slam_headless.launch.py > "$OUT_DIR/slam_nodes.log" 2>&1 &
LAUNCH=$!
python3 $D/slam_recorder.py &
REC=$!
sleep 5

PLAY=(ros2 bag play "$BAG" --rate "$RATE" --topics /imu/data /velocity_estimate /sonar/intensity)
# Humble's "ros2 bag play" has no --playback-duration: stop it after DUR/RATE wall seconds
if [ "$DUR" != "0" ]; then PLAY=(timeout -s INT "$(python3 -c "print($DUR/$RATE)")" "${PLAY[@]}"); fi
echo "[demo] ${PLAY[*]}"
T0=$(date +%s)
"${PLAY[@]}" > "$OUT_DIR/bag_play.log" 2>&1
echo "[demo] bag playback finished after $(( $(date +%s) - T0 )) s"

# let the SLAM node finish queued scans (no new vertex for 30 s, at most 15 min)
for i in $(seq 1 900); do
    sleep 1
    read idle n < "$OUT_DIR/.idle" 2>/dev/null || { idle=0; n=0; }
    if [ "${idle:-0}" -ge 30 ]; then break; fi
done
sleep 6   # one more occupancy-map publication (5 s wall timer)
kill -INT $REC; wait $REC
# ekfNode does not always exit on SIGINT, which keeps "ros2 launch" waiting: stop everything hard
kill -INT $LAUNCH 2>/dev/null; sleep 5
pkill -KILL -f 'low_cost_underwater_slam/(ekfNode|rosSlamTest)' 2>/dev/null; kill -KILL $LAUNCH 2>/dev/null
wait $LAUNCH 2>/dev/null
rm -f "$OUT_DIR/.idle"

echo "[demo] SLAM node stats: $(grep -c 'direct matching consecutive' $OUT_DIR/slam_nodes.log) consecutive scan registrations," \
     "$(grep -c 'loopClosure: ' $OUT_DIR/slam_nodes.log) loop-closure searches," \
     "$(grep -c 'skipped that registration' $OUT_DIR/slam_nodes.log) registrations rejected"
grep -m3 -E "Loop closure computation time" $OUT_DIR/slam_nodes.log | sed 's/^/[demo]   /'
python3 - "$OUT_DIR/summary.json" "$(grep -c 'direct matching consecutive' $OUT_DIR/slam_nodes.log)" <<'PY'
import json, sys
s = json.load(open(sys.argv[1]))
regs = int(sys.argv[2])
ok = regs >= 1 and s['vertices'] >= 10 and s['map_nonzero_cells'] > 1000 and s['ekf_path_length_m'] > 1.0
print('[demo] vertices=%(vertices)d loop_closure_edges=%(loop_closure_edges)d dead_reckoning_path=%(ekf_path_length_m)s m slam_path=%(slam_path_length_m)s m '
      'slam_vs_ekf first/mean/max/final=%(slam_vs_ekf_first_m)s/%(slam_vs_ekf_mean_m)s/%(slam_vs_ekf_max_m)s/%(slam_vs_ekf_final_m)s m map_cells=%(map_nonzero_cells)d' % s)
print('[demo] outputs: map.png trajectory.png slam_path.csv ekf_path.csv summary.json slam_nodes.log')
print('[demo] RESULT: ' + ('PASS' if ok else 'FAIL'))
PY
