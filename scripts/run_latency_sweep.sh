#!/bin/bash
# Latency sweep: measure pipeline latency across different laser sample counts
# Uses gpu_ray sensor, LTTng tracing, and analyze_trace.py

set -e

URDF="/home/jeffreyma/AuNa/packages/src/auna_gazebo/models/race_car/model.urdf"
RESULTS_DIR="/home/jeffreyma/AuNa/measurements"
TRACES_BASE="/home/jeffreyma/AuNa/traces"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
RESULTS_CSV="${RESULTS_DIR}/latency_sweep_${TIMESTAMP}.csv"

SAMPLE_COUNTS=(1080 16000)

echo "samples,msg_size_bytes,scan_transport_us,scan_compute_us,cmd_transport_us,cmd_compute_us,twist_transport_us,twist_compute_us" > "$RESULTS_CSV"

for SAMPLES in "${SAMPLE_COUNTS[@]}"; do
    echo ""
    echo "============================================"
    echo "  Testing $SAMPLES samples"
    echo "============================================"

    # 1. Update URDF sample count
    sed -i "s/<samples>[0-9]*<\/samples>/<samples>${SAMPLES}<\/samples>/" "$URDF"
    echo "[1/8] URDF updated to $SAMPLES samples"

    # 2. Stop any running containers
    docker compose --profile racing down 2>/dev/null || true
    sleep 3
    echo "[2/8] Containers stopped"

    # 3. Start gazebo + zenohd first
    docker compose --profile racing up -d gazebo zenohd 2>/dev/null
    sleep 12
    echo "[3/8] Gazebo + Zenohd started"

    # 4. Start LTTng tracing
    TRACE_DIR="sweep_${SAMPLES}_${TIMESTAMP}"
    docker exec -u root gazebo bash -c "
        lttng-sessiond --daemonize 2>/dev/null || true
        sleep 1
        lttng create sweep_${SAMPLES} --output=/home/ubuntu/workspace/traces/${TRACE_DIR}
        lttng enable-event -u 'ros2:*'
        lttng add-context -u -t vpid -t vtid
        lttng start
    " 2>/dev/null
    echo "[4/8] LTTng tracing started"

    # 5. Start remaining services (init events captured)
    docker compose --profile racing up -d 2>/dev/null
    echo "[5/8] All services starting..."
    sleep 65
    echo "[5/8] Waited for robot spawn"

    # 6. Activate wallfollowing
    docker exec cmd_multiplexer_robot1 bash -c \
        'source /home/ubuntu/workspace/packages/install/setup.bash && \
         ros2 service call /robot1/toggle_cmd_vel_source auna_msgs/srv/SetString "{data: \"wallfollowing\"}"' \
        2>/dev/null | grep -q "success=True" && echo "[6/8] Wallfollowing activated" || echo "[6/8] WARNING: wallfollowing activation failed"

    # 7. Collect trace data for 20 seconds
    echo "[7/8] Collecting trace data for 20s..."
    sleep 20

    # 8. Stop tracing and analyze
    docker exec -u root gazebo bash -c "
        lttng stop && lttng destroy
        chown -R 1000:1000 /home/ubuntu/workspace/traces/${TRACE_DIR}
    " 2>/dev/null
    echo "[8/8] Tracing stopped"

    # Analyze
    OUTPUT_CSV="${TRACES_BASE}/${TRACE_DIR}.csv"
    docker exec gazebo bash -c "
        source /home/ubuntu/tracing/install/setup.bash 2>/dev/null
        python3 /home/ubuntu/workspace/scripts/analyze_trace.py \
            --trace-dir /home/ubuntu/workspace/traces/${TRACE_DIR} \
            --scan-samples ${SAMPLES} \
            --output /home/ubuntu/workspace/traces/${TRACE_DIR}.csv
    " 2>/dev/null

    # Extract results for key topics
    if [ -f "$OUTPUT_CSV" ]; then
        SCAN_T=$(grep "/robot1/scan" "$OUTPUT_CSV" | cut -d',' -f2)
        SCAN_C=$(grep "/robot1/scan" "$OUTPUT_CSV" | cut -d',' -f3)
        CMD_T=$(grep "/robot1/cmd_vel/wallfollowing" "$OUTPUT_CSV" | cut -d',' -f2)
        CMD_C=$(grep "/robot1/cmd_vel/wallfollowing" "$OUTPUT_CSV" | cut -d',' -f3)
        TWIST_T=$(grep "/robot1/cmd_vel_twist," "$OUTPUT_CSV" | cut -d',' -f2)
        TWIST_C=$(grep "/robot1/cmd_vel_twist," "$OUTPUT_CSV" | cut -d',' -f3)
        MSG_SIZE=$(grep "/robot1/scan" "$OUTPUT_CSV" | cut -d',' -f4)

        echo "${SAMPLES},${MSG_SIZE},${SCAN_T},${SCAN_C},${CMD_T},${CMD_C},${TWIST_T},${TWIST_C}" >> "$RESULTS_CSV"

        PURE_SCAN=$(echo "$SCAN_T - $SCAN_C" | bc 2>/dev/null || echo "?")
        echo "  scan: transport=${SCAN_T}us compute=${SCAN_C}us pure=${PURE_SCAN}us msg=${MSG_SIZE}B"
        echo "  cmd:  transport=${CMD_T}us compute=${CMD_C}us"
        echo "  twist: transport=${TWIST_T}us compute=${TWIST_C}us"
    else
        echo "  WARNING: analysis failed for $SAMPLES samples"
        echo "${SAMPLES},,,,,,," >> "$RESULTS_CSV"
    fi
done

# Cleanup: stop containers
docker compose --profile racing down 2>/dev/null || true

echo ""
echo "============================================"
echo "  Sweep complete. Results: $RESULTS_CSV"
echo "============================================"
cat "$RESULTS_CSV"
