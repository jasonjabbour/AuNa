#!/usr/bin/env bash
# =============================================================================
# PointCloud2 Quantization Experiment: fp32 vs int16 × speed × 3 trials
# Measures: lap time (wall), average speed, collisions, distance
# =============================================================================
set -euo pipefail

REPO_DIR="/home/jeffreyma/AuNa"
URDF="$REPO_DIR/packages/src/auna_gazebo/models/race_car/model.urdf"
YAML="$REPO_DIR/auna_common/config/wallfollowing/follow_the_gap.yaml"
RESULTS_DIR="$REPO_DIR/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
CSV="$RESULTS_DIR/quant_experiment_${TIMESTAMP}.csv"

# Experiment parameters
MODES=("int8")
SPEEDS=(3.0 4.0 5.0)
TRIALS=3
STARTUP_WAIT=40    # seconds wall for gazebo + spawn + nav2
LAP_TIMEOUT=200    # seconds wall for lap measurement timeout

cd "$REPO_DIR"
mkdir -p "$RESULTS_DIR"

# Back up configs
cp "$URDF" "${URDF}.experiment_bak"
cp "$YAML" "${YAML}.experiment_bak"

# =============================================================================
# Helpers
# =============================================================================

configure() {
  local mode=$1 speed=$2
  if [ "$mode" = "int16" ]; then
    sed -i 's|<quantize_pointcloud>[^<]*</quantize_pointcloud>|<quantize_pointcloud>int16</quantize_pointcloud>|' "$URDF"
  elif [ "$mode" = "int8" ]; then
    sed -i 's|<quantize_pointcloud>[^<]*</quantize_pointcloud>|<quantize_pointcloud>int8</quantize_pointcloud>|' "$URDF"
  else
    sed -i 's|<quantize_pointcloud>[^<]*</quantize_pointcloud>|<quantize_pointcloud>false</quantize_pointcloud>|' "$URDF"
  fi
  sed -i "s|^\(\s*\)max_speed:.*|\1max_speed: ${speed}|" "$YAML"
}

run_trial() {
  local mode=$1 speed=$2 trial=$3
  # Compute wire size from URDF samples
  local h_samples v_samples n_points wire_mb
  h_samples=$(grep -A1 '<horizontal>' "$URDF" | grep -oP '<samples>\K[0-9]+' | head -1)
  v_samples=$(grep -A1 '<vertical>' "$URDF" | grep -oP '<samples>\K[0-9]+' | head -1)
  n_points=$(( h_samples * v_samples ))
  if [ "$mode" = "int16" ]; then
    wire_mb=$(echo "scale=1; $n_points * 8 / 1048576" | bc)
  elif [ "$mode" = "int8" ]; then
    wire_mb=$(echo "scale=1; $n_points * 4 / 1048576" | bc)
  else
    wire_mb=$(echo "scale=1; $n_points * 16 / 1048576" | bc)
  fi

  echo -n "  [${mode} ${speed}m/s trial=${trial}/3 wire=${wire_mb}MB] "

  # Configure
  configure "$mode" "$speed"

  # Restart stack
  docker compose --profile racing down --timeout 5 &>/dev/null || true
  sleep 3
  docker compose --profile racing up -d --no-build &>/dev/null
  echo -n "starting... "
  sleep $STARTUP_WAIT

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
  echo "${mode},${speed},${wire_mb},${trial},${lap_completed},${lap_time},${distance},${avg_speed},${collisions},${status}" >> "$CSV"

  # Stop
  docker compose --profile racing down --timeout 5 &>/dev/null || true
  sleep 2
}

# =============================================================================
# Main
# =============================================================================

{
  echo "============================================================"
  echo "PointCloud2 Quantization Experiment — $(date)"
  echo "  Modes: ${MODES[*]}"
  echo "  Speeds: ${SPEEDS[*]} m/s"
  echo "  Trials per setting: ${TRIALS}"
  echo "  Lap timeout: ${LAP_TIMEOUT}s wall"
  echo "============================================================"
} | tee "$CSV"
echo "mode,max_speed,wire_mb,trial,lap_completed,lap_time_s,distance_m,avg_speed_ms,collisions,status" >> "$CSV"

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

# Restore configs
cp "${URDF}.experiment_bak" "$URDF"
cp "${YAML}.experiment_bak" "$YAML"
rm -f "${URDF}.experiment_bak" "${YAML}.experiment_bak"

# =============================================================================
# Summary
# =============================================================================

{
  echo ""
  echo "============================================================"
  echo "  EXPERIMENT SUMMARY (averages over ${TRIALS} trials)"
  echo "============================================================"
  printf "%-8s  %-10s  %-10s  %-14s  %-14s  %-10s  %-8s\n" \
    "Mode" "MaxSpeed" "Wire(MB)" "AvgLapTime(s)" "AvgSpeed(m/s)" "AvgCollis" "Pass/Tot"
  printf "%-8s  %-10s  %-10s  %-14s  %-14s  %-10s  %-8s\n" \
    "------" "--------" "--------" "------------" "------------" "--------" "-------"

  # Group by mode+speed, compute averages
  for mode in "${MODES[@]}"; do
    for speed in "${SPEEDS[@]}"; do
      pass_count=0
      total_lap_time=0
      total_avg_speed=0
      total_collisions=0
      n=0

      while IFS=, read -r m s w t lc lt dist aspd col st; do
        if [ "$m" = "$mode" ] && [ "$s" = "$speed" ]; then
          if [ "$st" = "PASS" ]; then
            pass_count=$((pass_count + 1))
            total_lap_time=$(echo "$total_lap_time + $lt" | bc -l 2>/dev/null || echo "$total_lap_time")
            total_avg_speed=$(echo "$total_avg_speed + $aspd" | bc -l 2>/dev/null || echo "$total_avg_speed")
            total_collisions=$(echo "$total_collisions + $col" | bc -l 2>/dev/null || echo "$total_collisions")
          fi
          n=$((n + 1))
        fi
      done < <(grep "^${mode},${speed}," "$CSV" || true)

      if [ "$pass_count" -gt 0 ]; then
        avg_lt=$(echo "scale=2; $total_lap_time / $pass_count" | bc -l)
        avg_as=$(echo "scale=3; $total_avg_speed / $pass_count" | bc -l)
        avg_col=$(echo "scale=1; $total_collisions / $pass_count" | bc -l)
      else
        avg_lt="N/A"
        avg_as="N/A"
        avg_col="N/A"
      fi

      wire_mb="2.0"
      [ "$mode" = "int16" ] && wire_mb="1.0"

      printf "%-8s  %-10s  %-10s  %-14s  %-14s  %-10s  %-8s\n" \
        "$mode" "${speed}m/s" "$wire_mb" "$avg_lt" "$avg_as" "$avg_col" "${pass_count}/${n}"
    done
  done

  echo ""
  echo "Results: $CSV"
  echo "============================================================"
} | tee -a "$CSV"
