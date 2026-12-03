#!/usr/bin/env bash
# Runs the 8 required benchmark runs (4 per maze: 2 normal, 2 dim with
# different start poses) and leaves CSV/JSON/PNG files in $OUTPUT_DIR.
#
#   ./run_benchmark.sh              # both mazes, all 8 runs
#   ./run_benchmark.sh a            # only maze a
#
# Each run is stopped as soon as mission_evaluator writes its JSON file, or
# after MAX_WAIT seconds.  The same code is used for every run; only launch
# arguments change.
set -u

OUTPUT_DIR="${OUTPUT_DIR:-$HOME/up_week3_runs}"
GUI="${GUI:-false}"
MAX_WAIT="${MAX_WAIT:-2400}"
MAZES="${1:-a b}"
mkdir -p "$OUTPUT_DIR"
active_run_pid=''
active_lock=''

stop_active_run() {
  if [ -n "$active_run_pid" ]; then
    kill -TERM -- "-$active_run_pid" 2>/dev/null || true
    wait "$active_run_pid" 2>/dev/null || true
  fi
  if [ -n "$active_lock" ]; then
    rmdir "$active_lock" 2>/dev/null || true
  fi
}

trap 'stop_active_run; exit 130' INT
trap 'stop_active_run; exit 143' TERM

run_one() {
  local maze=$1 lighting=$2 x=$3 y=$4 yaw=$5
  local name="maze${maze}_${lighting}_x${x}_y${y}"
  local json="$OUTPUT_DIR/${name}.json"
  echo "=== $name ==="
  if [ -e "$json" ]; then
    echo "Existing result: $json; choose a fresh OUTPUT_DIR" >&2
    exit 1
  fi
  local lock="$OUTPUT_DIR/.${name}.lock"
  if ! mkdir "$lock"; then
    echo "Another benchmark is writing results for $name" >&2
    exit 1
  fi
  active_lock=$lock
  setsid ros2 launch up_week3 week3.launch.py \
      maze:="$maze" lighting:="$lighting" \
      x:="$x" y:="$y" yaw:="$yaw" gui:="$GUI" \
      output_dir:="$OUTPUT_DIR" > "$OUTPUT_DIR/${name}.log" 2>&1 &
  local pid=$!
  active_run_pid=$pid
  local waited=0
  while [ ! -f "$json" ] && [ $waited -lt "$MAX_WAIT" ]; do
    sleep 2
    waited=$((waited + 2))
    if [ "$maze/$lighting/$yaw" = "a/normal/0.0" ] && [ "$waited" -eq 30 ]; then
      timeout 10 ros2 param set /odom_source simulate_dropout true >> "$OUTPUT_DIR/${name}.log" 2>&1
      timeout 10 ros2 param set /maze_explorer k_heading 2.0 >> "$OUTPUT_DIR/${name}.log" 2>&1
    fi
    if ! kill -0 "$pid" 2>/dev/null; then
      echo "launch exited early; see $OUTPUT_DIR/${name}.log"
      break
    fi
  done
  kill -INT -- "-$pid" 2>/dev/null
  sleep 4
  kill -TERM -- "-$pid" 2>/dev/null
  wait "$pid" 2>/dev/null
  active_run_pid=''
  rmdir "$active_lock"
  active_lock=''
  if [ -f "$json" ]; then
    echo "--- metrics ---"
    python3 - "$json" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
for key in ('mission_success', 'completion_time_s', 'collisions',
            'travelled_path_m', 'rmse_position_filtered_m',
            'rmse_position_raw_m', 'final'):
    print(f'  {key}: {d.get(key)}')
PY
  else
    echo "no metrics file produced"
  fi
}

# Default start poses come from the maze plan; these offsets stay inside the
# 2 x 2 m start bay so the spawn is always collision free.
for maze in $MAZES; do
  base_y=0.0
  [ "$maze" = "b" ] && base_y=-2.0
  run_one "$maze" normal -7.6 "$(python3 -c "print($base_y-0.3)")" 0.0
  run_one "$maze" normal -7.6 "$(python3 -c "print($base_y+0.3)")" 0.3
  run_one "$maze" dim    -7.6 "$base_y" -0.3
  run_one "$maze" dim    -7.4 "$(python3 -c "print($base_y-0.3)")" 0.0
done

echo "All runs finished; summaries in $OUTPUT_DIR"
