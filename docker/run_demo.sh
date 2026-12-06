#!/bin/bash
# Headless closed-loop demo: generate field -> gzserver + AgriBot + agribot_vs_node -> evaluate.
# Env: ROWS (4), LENGTH (8 m), DELTA (0.5 m), SEED (1), TIME_LIMIT (150 sim s), RESULTS (/results)
set -u
ROWS=${ROWS:-4}; LENGTH=${LENGTH:-8}; DELTA=${DELTA:-0.5}; SEED=${SEED:-1}
TIME_LIMIT=${TIME_LIMIT:-150}; RESULTS=${RESULTS:-/results}
PKG=/ws/src/visual_crop_row_navigation
mkdir -p "$RESULTS"
python $PKG/docker/make_field.py --rows "$ROWS" --length "$LENGTH" --delta "$DELTA" --seed "$SEED" --out /tmp/field
export ROS_LOG_DIR=$RESULTS/roslog
roslaunch -p "$ROS_MASTER_PORT" visual_crop_row_navigation sim_demo.launch \
    time_limit:="$TIME_LIMIT" results:="$RESULTS" 2>&1 | tee "$RESULTS/launch.log" \
    | grep --line-buffered -E '\[demo\]|\[eval\]|ERROR|Error|died'
VSLOG=$(ls -t "$ROS_LOG_DIR"/*/agribot_vs-*stdout.log 2>/dev/null | head -1)
if [ -n "$VSLOG" ]; then
  echo "[demo] agribot_vs state-machine events: $(grep -c 'SWITCHING CAMERAS' "$VSLOG") camera switches, $(grep -c 'TURNING' "$VSLOG") row entries (TURNING)"
fi
grep -q '\[demo\] RESULT: PASS' "$RESULTS/launch.log"
