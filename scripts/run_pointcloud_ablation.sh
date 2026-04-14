#!/usr/bin/env bash
# =============================================================================
# PointCloud2 Quantization Ablation: fp32 vs int16 × speed
# Measures: lap completion, average velocity, collisions (velocity drops)
# =============================================================================
set -euo pipefail

REPO_DIR="/home/jeffreyma/AuNa"
URDF="$REPO_DIR/packages/src/auna_gazebo/models/race_car/model.urdf"
YAML="$REPO_DIR/auna_common/config/wallfollowing/follow_the_gap.yaml"
RESULTS_DIR="$REPO_DIR/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
CSV="$RESULTS_DIR/pointcloud_ablation_${TIMESTAMP}.csv"

# Experiment parameters
MODES=("fp32" "int16")
SPEEDS=(6.0 6.5 7.0)
STARTUP_WAIT=40    # seconds for gazebo + spawn + nav2
TEST_DURATION=60   # seconds of driving
VEL_SAMPLES=10     # velocity samples at end of test
VEL_THRESHOLD=0.5  # m/s — below this = crashed/stuck

cd "$REPO_DIR"
mkdir -p "$RESULTS_DIR"

# =============================================================================
# Helpers
# =============================================================================

configure() {
  local mode=$1 speed=$2
  if [ "$mode" = "int16" ]; then
    sed -i 's|<quantize_pointcloud>[^<]*</quantize_pointcloud>|<quantize_pointcloud>true</quantize_pointcloud>|' "$URDF"
  else
    sed -i 's|<quantize_pointcloud>[^<]*</quantize_pointcloud>|<quantize_pointcloud>false</quantize_pointcloud>|' "$URDF"
  fi
  sed -i "s|^\(\s*\)max_speed:.*|\1max_speed: ${speed}|" "$YAML"
}

get_velocity() {
  # Get linear.x velocity from odom
  timeout 8 docker exec gazebo bash -c "
    source /opt/ros/humble/setup.bash && \
    ros2 topic echo --once --no-arr /robot1/odom 2>/dev/null" 2>/dev/null \
  | awk '/linear:/{found=1} found && /x:/{print $2; exit}' || echo "0.0"
}

measure_trial() {
  # Sample velocity VEL_SAMPLES times over ~VEL_SAMPLES seconds
  # Returns: avg_velocity, stall_count (velocity < threshold)
  local total_vel=0
  local stall_count=0
  local sample_count=0

  for _ in $(seq 1 $VEL_SAMPLES); do
    local vel
    vel=$(get_velocity)
    vel="${vel:-0.0}"
    local abs_vel="${vel#-}"
    total_vel=$(echo "$total_vel + $abs_vel" | bc -l 2>/dev/null || echo "$total_vel")
    sample_count=$((sample_count + 1))
    if (( $(echo "$abs_vel < $VEL_THRESHOLD" | bc -l 2>/dev/null || echo 0) )); then
      stall_count=$((stall_count + 1))
    fi
    sleep 1
  done

  local avg_vel
  avg_vel=$(echo "scale=3; $total_vel / $sample_count" | bc -l 2>/dev/null || echo "0.0")
  echo "$avg_vel $stall_count"
}

run_trial() {
  local mode=$1 speed=$2
  local wire_mb
  if [ "$mode" = "int16" ]; then
    wire_mb="1.0"
  else
    wire_mb="2.0"
  fi

  echo -n "  [${mode} ${speed}m/s wire=${wire_mb}MB] "

  # Configure
  configure "$mode" "$speed"

  # Restart
  docker compose --profile racing down --timeout 5 &>/dev/null || true
  sleep 3
  docker compose --profile racing up -d --no-build &>/dev/null
  sleep $STARTUP_WAIT

  # Let the car drive for TEST_DURATION
  echo -n "driving ${TEST_DURATION}s... "
  sleep $TEST_DURATION

  # Measure
  local result
  result=$(measure_trial)
  local avg_vel stall_count
  avg_vel=$(echo "$result" | awk '{print $1}')
  stall_count=$(echo "$result" | awk '{print $2}')

  # Determine if crashed: stalled in majority of samples
  local status="PASS"
  if (( stall_count > VEL_SAMPLES / 2 )); then
    status="CRASH"
  fi

  echo "avg_vel=${avg_vel} stalls=${stall_count}/${VEL_SAMPLES} → ${status}"
  echo "${mode},${speed},${wire_mb},${avg_vel},${stall_count},${VEL_SAMPLES},${status}" >> "$CSV"

  # Stop
  docker compose --profile racing down --timeout 5 &>/dev/null || true
  sleep 2
}

# =============================================================================
# Main
# =============================================================================

# Append to existing file if APPEND_CSV is set, otherwise create new
if [ -n "${APPEND_CSV:-}" ] && [ -f "$APPEND_CSV" ]; then
  CSV="$APPEND_CSV"
  echo "" | tee -a "$CSV"
  echo "# Continuing — $(date), speeds: ${SPEEDS[*]} m/s" | tee -a "$CSV"
else
  echo "============================================================" | tee "$CSV"
  echo "PointCloud2 Ablation — $(date)"                              | tee -a "$CSV"
  echo "  Modes: ${MODES[*]}"                                         | tee -a "$CSV"
  echo "  Speeds: ${SPEEDS[*]} m/s"                                   | tee -a "$CSV"
  echo "  Test duration: ${TEST_DURATION}s per trial"                 | tee -a "$CSV"
  echo "============================================================" | tee -a "$CSV"
  echo "mode,max_speed,wire_mb,avg_velocity,stall_count,total_samples,status" >> "$CSV"
fi

for mode in "${MODES[@]}"; do
  echo ""
  echo "══════════════════════════════════════"
  echo "  Mode: ${mode}"
  echo "══════════════════════════════════════"

  for speed in "${SPEEDS[@]}"; do
    run_trial "$mode" "$speed"
  done
done

# =============================================================================
# Summary
# =============================================================================

{
  echo ""
  echo "============================================================"
  echo "  ABLATION SUMMARY"
  echo "============================================================"
  printf "%-8s  %-10s  %-10s  %-12s  %-8s\n" "Mode" "Speed" "Wire(MB)" "Avg Vel" "Status"
  printf "%-8s  %-10s  %-10s  %-12s  %-8s\n" "------" "--------" "--------" "----------" "------"

  # Skip header lines
  tail -n +7 "$CSV" | while IFS=, read -r mode speed wire avg stalls total status; do
    printf "%-8s  %-10s  %-10s  %-12s  %-8s\n" "$mode" "${speed}m/s" "${wire}" "${avg}m/s" "$status"
  done

  echo ""
  echo "Results: $CSV"
  echo "============================================================"
} | tee -a "$CSV"
