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
SPEEDS=(6.5)
STARTUP_WAIT=40    # seconds for gazebo + spawn + nav2
TEST_DURATION=60   # seconds of driving
VEL_SAMPLES=10     # velocity samples at end of test
VEL_THRESHOLD=0.5  # m/s — below this = crashed/stuck
PROFILE_DURATION=30 # seconds of LTTng tracing during drive
PROFILE_DIR="$RESULTS_DIR/latency_profile_${TIMESTAMP}"

cd "$REPO_DIR"
mkdir -p "$RESULTS_DIR"
mkdir -p "$PROFILE_DIR"

# Rebuild Docker images with chrono profiling instrumentation
echo "Rebuilding Docker images with profiling instrumentation..."
docker compose build gazebo pointcloud_to_laserscan 2>&1 | tail -5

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

  # Restart: gazebo first, then LTTng, then remaining containers
  # (captures init events needed for topic→handle mapping)
  docker compose --profile racing down --timeout 5 &>/dev/null || true
  sleep 3
  docker compose --profile racing up -d --no-build gazebo &>/dev/null
  sleep 3

  # Fix LTTng permissions + start sessiond + start trace BEFORE other nodes
  docker exec gazebo bash -c "
    sudo chown -R ubuntu:tracing /var/run/lttng 2>/dev/null
    sudo chmod 775 /var/run/lttng 2>/dev/null
    lttng-sessiond --daemonize 2>/dev/null
    sleep 1
    lttng create profile_${mode} --output=/home/ubuntu/workspace/traces/profile_${mode} 2>&1
    lttng enable-event -u 'ros2:*' 2>&1
    lttng add-context -u -t vpid -t vtid -t procname 2>&1
    lttng start 2>&1
  " 2>&1 | sed 's/^/    /'

  # Now start remaining containers — their init events will be captured
  docker compose --profile racing up -d --no-build &>/dev/null
  echo -n "startup (${STARTUP_WAIT}s)... "
  sleep $STARTUP_WAIT

  # Drive for TEST_DURATION with LTTng running
  echo -n "driving ${TEST_DURATION}s... "

  sleep $TEST_DURATION

  # Stop LTTng trace
  docker exec gazebo bash -c "
    lttng stop 2>/dev/null
    lttng destroy profile_${mode} 2>/dev/null
  " 2>&1 | sed 's/^/    /'

  # Collect chrono profiling logs
  docker logs gazebo 2>&1 \
    | grep '\[PROFILE\]' > "$PROFILE_DIR/chrono_convert_${mode}.log" || true
  docker logs pointcloud_to_laserscan_robot1 2>&1 \
    | grep '\[PROFILE\]' > "$PROFILE_DIR/chrono_dequant_${mode}.log" || true

  # Analyze LTTng trace
  echo -n "analyzing trace... "
  docker exec gazebo bash -c "
    source /opt/ros/humble/setup.bash
    source /home/ubuntu/tracing/install/setup.bash 2>/dev/null
    python3 /home/ubuntu/workspace/scripts/analyze_trace.py \
      --trace-dir /home/ubuntu/workspace/traces/profile_${mode} \
      --output /home/ubuntu/workspace/measurements/latency_profile_${TIMESTAMP}/lttng_${mode}.csv
  " 2>&1 | tail -3 | sed 's/^/    /' || echo "    (LTTng analysis failed)"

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

# =============================================================================
# Latency profiling summary
# =============================================================================
python3 - "$PROFILE_DIR" <<'PYEOF'
import sys, os, re, csv

output_dir = sys.argv[1]

def parse_kv_log(filepath):
    records = []
    try:
        with open(filepath) as f:
            for line in f:
                m = re.search(r'\[PROFILE\]\s*(.*)', line)
                if m:
                    pairs = {}
                    for token in m.group(1).split():
                        if '=' in token:
                            k, v = token.split('=', 1)
                            pairs[k] = v
                    records.append(pairs)
    except FileNotFoundError:
        pass
    return records

def pct(values, p):
    if not values:
        return float('nan')
    s = sorted(values)
    return s[min(int(len(s) * p / 100), len(s) - 1)]

def fmt(v):
    if isinstance(v, float):
        return 'N/A' if v != v else f'{v:.1f}'
    return str(v)

print()
print('=' * 72)
print('  LATENCY PROFILE (all times in us wall)')
print('=' * 72)

summary = {}
for mode in ['fp32', 'int16']:
    conv_recs = parse_kv_log(os.path.join(output_dir, f'chrono_convert_{mode}.log'))
    dq_recs = parse_kv_log(os.path.join(output_dir, f'chrono_dequant_{mode}.log'))

    conv_us = [float(r['convert_us']) for r in conv_recs if 'convert_us' in r]
    dq_us = [float(r['dequantize_us']) for r in dq_recs if 'dequantize_us' in r]
    payload = int(conv_recs[0].get('payload_bytes', 0)) if conv_recs else 0

    lttng_transport = None
    lttng_compute = None
    lttng_csv = os.path.join(output_dir, f'lttng_{mode}.csv')
    if os.path.exists(lttng_csv):
        with open(lttng_csv) as f:
            for row in csv.DictReader(f):
                if 'points' in row.get('topic', ''):
                    lttng_transport = float(row['mean_transport_time_us'])
                    lttng_compute = float(row['mean_computation_time_us'])

    dds_us = (lttng_transport - lttng_compute) if (
        lttng_transport is not None and lttng_compute is not None) else None

    conv_mean = sum(conv_us) / len(conv_us) if conv_us else float('nan')
    dq_mean = sum(dq_us) / len(dq_us) if dq_us else float('nan')

    summary[mode] = dict(
        payload=payload, conv_mean=conv_mean, dq_mean=dq_mean,
        dds=dds_us, lttng_total=lttng_transport, lttng_compute=lttng_compute,
        conv_p50=pct(conv_us, 50), conv_p95=pct(conv_us, 95), conv_n=len(conv_us),
        dq_p50=pct(dq_us, 50), dq_p95=pct(dq_us, 95), dq_n=len(dq_us),
    )

    print(f'\n  Mode: {mode}  (payload = {payload:,} bytes)')
    print(f'    Convert CPU:    mean={fmt(conv_mean)}  p50={fmt(pct(conv_us, 50))}  '
          f'p95={fmt(pct(conv_us, 95))}  (n={len(conv_us)})')
    print(f'    Dequant CPU:    mean={fmt(dq_mean)}  p50={fmt(pct(dq_us, 50))}  '
          f'p95={fmt(pct(dq_us, 95))}  (n={len(dq_us)})')
    if dds_us is not None:
        print(f'    DDS transport:  mean={fmt(dds_us)}  (LTTng: pub -> cb_start)')

fp = summary.get('fp32', {})
i16 = summary.get('int16', {})
if fp and i16:
    print()
    print('-' * 72)
    print(f'  {"Component":<25} {"fp32":>12} {"int16":>12} {"delta":>12}')
    print(f'  {"=" * 25} {"=" * 12} {"=" * 12} {"=" * 12}')

    def row(label, v1, v2, is_bytes=False):
        if is_bytes:
            d = v2 - v1
            print(f'  {label:<25} {v1:>10,} B {v2:>10,} B {d:>+10,} B')
        elif v1 != v1 or v2 != v2:
            print(f'  {label:<25} {"N/A":>12} {"N/A":>12} {"N/A":>12}')
        else:
            d = v2 - v1
            print(f'  {label:<25} {v1:>10.1f}us {v2:>10.1f}us {d:>+10.1f}us')

    row('Payload', fp['payload'], i16['payload'], is_bytes=True)
    row('Convert CPU', fp['conv_mean'], i16['conv_mean'])
    row('Dequantize CPU', fp['dq_mean'], i16['dq_mean'])
    if fp.get('dds') is not None and i16.get('dds') is not None:
        row('DDS transport', fp['dds'], i16['dds'])
        fp_e2e = fp['conv_mean'] + fp['dds'] + fp['dq_mean']
        i16_e2e = i16['conv_mean'] + i16['dds'] + i16['dq_mean']
        print(f'  {"-" * 25} {"-" * 12} {"-" * 12} {"-" * 12}')
        row('Net E2E', fp_e2e, i16_e2e)
        savings = fp_e2e - i16_e2e
        if savings > 0:
            print(f'\n  >>> int16 saves {savings:.1f} us wall end-to-end per frame')
        else:
            print(f'\n  >>> int16 adds {-savings:.1f} us wall overhead')

print()
print(f'  Latency data: {output_dir}')
print('=' * 72)
PYEOF
