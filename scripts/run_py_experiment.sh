#!/usr/bin/env bash
# =============================================================================
# Python Pipeline Experiment: fp32 × speed × 3 trials
# Measures: lap time (wall), average speed, collisions, distance
# Uses the Python (rclpy) pipeline instead of C++ nodes.
# =============================================================================
set -euo pipefail

REPO_DIR="/home/jeffreyma/AuNa"
URDF="$REPO_DIR/packages/src/auna_gazebo/models/race_car/model.urdf"
RESULTS_DIR="$REPO_DIR/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
CSV="$RESULTS_DIR/py_experiment_${TIMESTAMP}.csv"

# Experiment parameters
MODES=("fp32" "int16")  # fp32, int16, int8 — controls URDF quantize_pointcloud
SPEEDS=(3.0 3.5 4.0 4.5 5.0)
TRIALS=10
STARTUP_WAIT=15    # seconds wall for gazebo + spawn + pipeline
LAP_TIMEOUT=80     # seconds wall for lap measurement timeout

# Python FTG node reads speed from its constants — we patch the script
FTG_SCRIPT="$REPO_DIR/scripts/follow_the_gap_node.py"

cd "$REPO_DIR"
mkdir -p "$RESULTS_DIR"

# Back up FTG script
cp "$FTG_SCRIPT" "${FTG_SCRIPT}.experiment_bak"

# =============================================================================
# Helpers
# =============================================================================

configure() {
  local mode=$1 speed=$2
  # Set quantization in URDF (Gazebo sensor plugin handles it)
  if [ "$mode" = "fp32" ]; then
    sed -i 's|<quantize_pointcloud>[^<]*</quantize_pointcloud>|<quantize_pointcloud>false</quantize_pointcloud>|' "$URDF"
  else
    sed -i "s|<quantize_pointcloud>[^<]*</quantize_pointcloud>|<quantize_pointcloud>${mode}</quantize_pointcloud>|" "$URDF"
  fi
  # Set speed in FTG script
  sed -i "s/^MAX_SPEED = .*/MAX_SPEED = ${speed}/" "$FTG_SCRIPT"
}

# Services that form the non-pipeline infrastructure (no nav2/cacc needed for FTG)
INFRA_SERVICES="gazebo ground_truth_static_transform global_tf spawn_robot_robot1 ground_truth_robot1 localization_pose_robot1 ekf_localization_sim_robot1"

# Python pipeline services
PY_SERVICES="pointcloud_to_laserscan_py_robot1 laser_filter_py_robot1 follow_the_gap_py_robot1 cmd_multiplexer_py_robot1"

run_trial() {
  local mode=$1 speed=$2 trial=$3

  echo -n "  [py ${mode} ${speed}m/s trial=${trial}/${TRIALS}] "

  # Configure mode + speed
  configure "$mode" "$speed"

  # Stop everything and force-remove all containers
  docker compose down --remove-orphans --timeout 10 &>/dev/null || true
  docker rm -f $(docker ps -aq) &>/dev/null || true
  sleep 3

  # Start infrastructure (sim + support services) then Python pipeline
  docker compose up -d --no-build $INFRA_SERVICES $PY_SERVICES 2>&1 | tail -3
  echo -n "starting... "

  # Wait for Gazebo to initialize, robot to spawn, and pipeline to connect
  sleep $STARTUP_WAIT
  echo -n "ready... "

  # Run lap measurement inside gazebo container
  echo -n "measuring lap... "
  local RESULT
  RESULT=$(docker exec gazebo bash -c \
    "source /opt/ros/humble/setup.bash && \
     source /home/ubuntu/workspace/packages/install/setup.bash 2>/dev/null; \
     timeout $((LAP_TIMEOUT + 10)) python3 /home/ubuntu/workspace/scripts/measure_lap.py \
     --timeout ${LAP_TIMEOUT}" 2>&1 | tail -1) || true
  RESULT="${RESULT:-{\}}"

  # Parse JSON result
  local lap_completed lap_time collisions distance avg_speed status
  lap_completed=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_completed', False))" 2>/dev/null || echo "False")
  lap_time=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_time_s', ''))" 2>/dev/null || echo "")
  collisions=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('collisions', ''))" 2>/dev/null || echo "")
  distance=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('total_distance_m', ''))" 2>/dev/null || echo "")

  # Compute average speed (distance / lap_time)
  if [ "$lap_completed" = "True" ] && [ -n "$lap_time" ] && [ -n "$distance" ]; then
    avg_speed=$(echo "scale=3; $distance / $lap_time" | bc -l 2>/dev/null || echo "")
    status="PASS"
  else
    avg_speed=""
    status="DNF"
  fi

  echo "lap=${lap_completed} time=${lap_time:-N/A}s avg_speed=${avg_speed:-N/A}m/s collisions=${collisions:-N/A} → ${status}"
  echo "py_${mode},${speed},${trial},${lap_completed},${lap_time},${distance},${avg_speed},${collisions},${status}" >> "$CSV"

  # Collect profiling logs
  PROFILE_LOG="$RESULTS_DIR/profile_${mode}_${speed}_t${trial}_${TIMESTAMP}.log"
  {
    echo "=== gazebo (sensor plugin) ==="
    docker compose logs gazebo 2>&1 | grep "\[PROFILE\]" | tail -20
    for svc in pointcloud_to_laserscan_py_robot1 laser_filter_py_robot1 follow_the_gap_py_robot1 cmd_multiplexer_py_robot1; do
      echo "=== $svc ==="
      docker compose logs "$svc" 2>&1 | grep "\[PROFILE\]" | tail -20
    done
  } > "$PROFILE_LOG" 2>/dev/null

  # Stop
  docker compose down --remove-orphans --timeout 10 &>/dev/null || true
  docker rm -f $(docker ps -aq) &>/dev/null || true
  sleep 2
}

# =============================================================================
# Main
# =============================================================================

{
  echo "============================================================"
  echo "Python Pipeline Experiment — $(date)"
  echo "  Modes: ${MODES[*]}"
  echo "  Speeds: ${SPEEDS[*]} m/s"
  echo "  Trials per setting: ${TRIALS}"
  echo "  Lap timeout: ${LAP_TIMEOUT}s wall"
  echo "============================================================"
} | tee "$CSV"
echo "pipeline,max_speed,trial,lap_completed,lap_time_s,distance_m,avg_speed_ms,collisions,status" >> "$CSV"

for mode in "${MODES[@]}"; do
  echo ""
  echo "══════════════════════════════════════"
  echo "  Mode: ${mode}"
  echo "══════════════════════════════════════"

  for speed in "${SPEEDS[@]}"; do
    for trial in $(seq 1 $TRIALS); do
      run_trial "$mode" "$speed" "$trial"
    done
  done
done

# Restore FTG script
if [ -f "${FTG_SCRIPT}.experiment_bak" ]; then
  cp "${FTG_SCRIPT}.experiment_bak" "$FTG_SCRIPT"
  rm -f "${FTG_SCRIPT}.experiment_bak"
fi

# =============================================================================
# Summary
# =============================================================================

{
  echo ""
  echo "============================================================"
  echo "  EXPERIMENT SUMMARY (averages over ${TRIALS} trials)"
  echo "============================================================"
  printf "%-12s  %-10s  %-14s  %-14s  %-10s  %-8s\n" \
    "Pipeline" "MaxSpeed" "AvgLapTime(s)" "AvgSpeed(m/s)" "AvgCollis" "Pass/Tot"
  printf "%-12s  %-10s  %-14s  %-14s  %-10s  %-8s\n" \
    "----------" "--------" "------------" "------------" "--------" "-------"

  for speed in "${SPEEDS[@]}"; do
    pass_count=0
    total_lap_time=0
    total_avg_speed=0
    total_collisions=0
    n=0

    while IFS=, read -r p s t lc lt dist aspd col st; do
      if [ "$s" = "$speed" ]; then
        if [ "$st" = "PASS" ]; then
          pass_count=$((pass_count + 1))
          total_lap_time=$(echo "$total_lap_time + $lt" | bc -l 2>/dev/null || echo "$total_lap_time")
          total_avg_speed=$(echo "$total_avg_speed + $aspd" | bc -l 2>/dev/null || echo "$total_avg_speed")
          total_collisions=$(echo "$total_collisions + $col" | bc -l 2>/dev/null || echo "$total_collisions")
        fi
        n=$((n + 1))
      fi
    done < <(grep "^py_fp32,${speed}," "$CSV" || true)

    if [ "$pass_count" -gt 0 ]; then
      avg_lt=$(echo "scale=2; $total_lap_time / $pass_count" | bc -l)
      avg_as=$(echo "scale=3; $total_avg_speed / $pass_count" | bc -l)
      avg_col=$(echo "scale=1; $total_collisions / $pass_count" | bc -l)
    else
      avg_lt="N/A"
      avg_as="N/A"
      avg_col="N/A"
    fi

    printf "%-12s  %-10s  %-14s  %-14s  %-10s  %-8s\n" \
      "py_fp32" "${speed}m/s" "$avg_lt" "$avg_as" "$avg_col" "${pass_count}/${n}"
  done

  echo ""
  echo "Results: $CSV"
  echo "============================================================"
} | tee -a "$CSV"
