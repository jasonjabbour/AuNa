#!/usr/bin/env bash
# =============================================================================
# Profile PointCloud2 quantization latency breakdown
#
# Measures three components of the PointCloud2 pipeline:
#   1. Quantize/convert CPU time  (chrono in async_ray_sensor_plugin)
#   2. DDS UDP transport time     (LTTng: rcl_publish → callback_start)
#   3. Dequantize CPU time        (chrono in pointcloud_to_laserscan)
#
# Prerequisites:
#   C++ instrumentation must be compiled into Docker images:
#     docker compose build gazebo pointcloud_to_laserscan
# =============================================================================
set -euo pipefail

REPO_DIR="/home/jeffreyma/AuNa"
URDF="$REPO_DIR/packages/src/auna_gazebo/models/race_car/model.urdf"
RESULTS_DIR="$REPO_DIR/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
OUTPUT_DIR="$RESULTS_DIR/latency_profile_${TIMESTAMP}"

MODES=("fp32" "int16")
WARMUP=40           # seconds wall — gazebo + nav2 startup
PROFILE_DURATION=30 # seconds wall — LTTng trace + chrono collection

cd "$REPO_DIR"
mkdir -p "$OUTPUT_DIR"

# Back up URDF
cp "$URDF" "${URDF}.profile_bak"

# =============================================================================
# Step 0: Rebuild images with profiling instrumentation
# =============================================================================
echo "Rebuilding Docker images with profiling instrumentation..."
docker compose build gazebo pointcloud_to_laserscan 2>&1 | tail -5
echo ""

# =============================================================================
# Profile each mode
# =============================================================================
for mode in "${MODES[@]}"; do
    echo "══════════════════════════════════════"
    echo "  Profiling: ${mode}"
    echo "══════════════════════════════════════"

    # Configure URDF quantization
    if [ "$mode" = "int16" ]; then
        sed -i 's|<quantize_pointcloud>[^<]*</quantize_pointcloud>|<quantize_pointcloud>true</quantize_pointcloud>|' "$URDF"
    else
        sed -i 's|<quantize_pointcloud>[^<]*</quantize_pointcloud>|<quantize_pointcloud>false</quantize_pointcloud>|' "$URDF"
    fi

    # Fresh containers (clean docker logs)
    docker compose --profile racing down --timeout 5 &>/dev/null || true
    sleep 3
    docker compose --profile racing up -d --no-build &>/dev/null
    echo "  Waiting ${WARMUP}s wall for startup..."
    sleep $WARMUP

    # ---- LTTng trace (blocks for PROFILE_DURATION) ----
    echo "  Recording LTTng trace (${PROFILE_DURATION}s wall)..."
    docker exec gazebo bash -c "
        source /opt/ros/humble/setup.bash
        source /home/ubuntu/tracing/install/setup.bash 2>/dev/null
        python3 /home/ubuntu/workspace/scripts/trace_middleware.py \
            --duration ${PROFILE_DURATION} \
            --session-name profile_${mode} \
            --path /home/ubuntu/workspace/traces
    " 2>&1 | sed 's/^/    /'

    # ---- Collect chrono logs ----
    echo "  Collecting chrono logs..."
    docker logs gazebo 2>&1 \
        | grep '\[PROFILE\]' > "$OUTPUT_DIR/chrono_convert_${mode}.log" || true
    docker logs pointcloud_to_laserscan_robot1 2>&1 \
        | grep '\[PROFILE\]' > "$OUTPUT_DIR/chrono_dequant_${mode}.log" || true

    N_CONV=$(wc -l < "$OUTPUT_DIR/chrono_convert_${mode}.log" 2>/dev/null || echo 0)
    N_DQ=$(wc -l < "$OUTPUT_DIR/chrono_dequant_${mode}.log" 2>/dev/null || echo 0)
    echo "  Chrono samples: convert=${N_CONV}, dequantize=${N_DQ}"

    # ---- Analyze LTTng trace ----
    echo "  Analyzing LTTng trace..."
    docker exec gazebo bash -c "
        source /opt/ros/humble/setup.bash
        source /home/ubuntu/tracing/install/setup.bash 2>/dev/null
        python3 /home/ubuntu/workspace/scripts/analyze_trace.py \
            --trace-dir /home/ubuntu/workspace/traces/profile_${mode} \
            --output /home/ubuntu/workspace/measurements/latency_profile_${TIMESTAMP}/lttng_${mode}.csv
    " 2>&1 | sed 's/^/    /' || echo "    (LTTng analysis failed)"

    # Stop
    docker compose --profile racing down --timeout 5 &>/dev/null || true
    sleep 2
    echo ""
done

# Restore URDF
cp "${URDF}.profile_bak" "$URDF"
rm -f "${URDF}.profile_bak"

# =============================================================================
# Summary: parse chrono logs + LTTng CSV → comparison table
# =============================================================================
python3 - "$OUTPUT_DIR" <<'PYEOF'
import sys, os, re, csv

output_dir = sys.argv[1]


def parse_kv_log(filepath):
    """Parse [PROFILE] key=value lines."""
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
print('  QUANTIZATION LATENCY PROFILE (all times in us wall)')
print('=' * 72)

summary = {}

for mode in ['fp32', 'int16']:
    conv_recs = parse_kv_log(os.path.join(output_dir, f'chrono_convert_{mode}.log'))
    dq_recs = parse_kv_log(os.path.join(output_dir, f'chrono_dequant_{mode}.log'))

    conv_us = [float(r['convert_us']) for r in conv_recs if 'convert_us' in r]
    dq_us = [float(r['dequantize_us']) for r in dq_recs if 'dequantize_us' in r]
    payload = int(conv_recs[0].get('payload_bytes', 0)) if conv_recs else 0

    # LTTng: find /points topic
    lttng_transport = None  # pub -> cb_end
    lttng_compute = None    # cb_start -> cb_end
    lttng_csv = os.path.join(output_dir, f'lttng_{mode}.csv')
    if os.path.exists(lttng_csv):
        with open(lttng_csv) as f:
            for row in csv.DictReader(f):
                if 'points' in row.get('topic', ''):
                    lttng_transport = float(row['mean_transport_time_us'])
                    lttng_compute = float(row['mean_computation_time_us'])

    # Pure DDS transport = (pub->cb_end) - (cb_start->cb_end) = pub->cb_start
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
        print(f'    LTTng total:    mean={fmt(lttng_transport)}  '
              f'(pub -> cb_end, includes subscriber compute)')

# ---- Side-by-side comparison ----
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
        elif v1 != v1 or v2 != v2:  # nan
            print(f'  {label:<25} {"N/A":>12} {"N/A":>12} {"N/A":>12}')
        else:
            d = v2 - v1
            print(f'  {label:<25} {v1:>10.1f}us {v2:>10.1f}us {d:>+10.1f}us')

    row('Payload', fp['payload'], i16['payload'], is_bytes=True)
    row('Convert CPU', fp['conv_mean'], i16['conv_mean'])
    row('Dequantize CPU', fp['dq_mean'], i16['dq_mean'])
    if fp.get('dds') is not None and i16.get('dds') is not None:
        row('DDS transport', fp['dds'], i16['dds'])

    # Net E2E
    if fp.get('dds') is not None and i16.get('dds') is not None:
        fp_e2e = fp['conv_mean'] + fp['dds'] + fp['dq_mean']
        i16_e2e = i16['conv_mean'] + i16['dds'] + i16['dq_mean']
        print(f'  {"-" * 25} {"-" * 12} {"-" * 12} {"-" * 12}')
        row('Net E2E', fp_e2e, i16_e2e)
        savings = fp_e2e - i16_e2e
        if savings > 0:
            print(f'\n  >>> int16 saves {savings:.1f} us wall end-to-end per frame')
        else:
            print(f'\n  >>> int16 adds {-savings:.1f} us wall overhead '
                  f'(quantize+dequant cost > transport savings)')

print()
print(f'  Results: {output_dir}')
print('=' * 72)
PYEOF

echo ""
echo "Done. Results in: $OUTPUT_DIR"
