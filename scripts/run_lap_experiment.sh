#!/bin/bash
# Lap experiment with latency profiling

URDF="/home/jeffreyma/AuNa/packages/src/auna_gazebo/models/race_car/model.urdf"
WF_YAML="/home/jeffreyma/AuNa/auna_common/config/wallfollowing/wallfollowing.yaml"
RESULTS_DIR="/home/jeffreyma/AuNa/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
CSV="${RESULTS_DIR}/lap_experiment_${TIMESTAMP}.csv"
LAP_TIMEOUT=150
TRIALS=1

echo "output_samples,msg_size_kb,max_velocity,trial,lap_completed,lap_time_s,collisions,total_distance_m,scan_transport_us,scan_compute_us,path_file" > "$CSV"

cp "$WF_YAML" "${WF_YAML}.experiment_bak"

run_config() {
    local SAMPLES=$1
    local MAX_VEL=$2
    local TRIAL=$3
    local MIN_VEL=$(echo "$MAX_VEL * 0.33" | bc -l | xargs printf "%.1f")
    local MSG_KB=$(( (48 + SAMPLES * 4 * 2) / 1024 ))
    local PATH_CSV="path_${SAMPLES}_${MAX_VEL}ms_t${TRIAL}_${TIMESTAMP}.csv"
    local TRACE_DIR="lap_${SAMPLES}_${MAX_VEL}ms_t${TRIAL}_${TIMESTAMP}"

    echo ""
    echo "=== ${MSG_KB}KB (~$(( MSG_KB / 1024 ))MB) @ ${MAX_VEL}m/s trial ${TRIAL}/${TRIALS} ==="

    sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>${SAMPLES}<\/output_samples>/" "$URDF"
    sed -i "s/^    velocity: .*/    velocity: ${MAX_VEL}/" "$WF_YAML"
    sed -i "s/^    max_velocity: .*/    max_velocity: ${MAX_VEL}/" "$WF_YAML"
    sed -i "s/^    min_velocity: .*/    min_velocity: ${MIN_VEL}/" "$WF_YAML"

    docker compose --profile racing down 2>/dev/null || true
    sleep 2

    if [ "$SAMPLES" != "$LAST_SAMPLES" ]; then
        docker compose build gazebo 2>&1 | tail -1
        LAST_SAMPLES=$SAMPLES
    fi

    # Start gazebo first, then tracing, then rest
    docker compose --profile racing up -d gazebo zenohd 2>/dev/null
    sleep 10

    # Start LTTng tracing before other nodes
    docker exec -u root gazebo bash -c "
        lttng-sessiond --daemonize 2>/dev/null || true
        sleep 1
        lttng create ${TRACE_DIR} --output=/home/ubuntu/workspace/traces/${TRACE_DIR}
        lttng enable-event -u 'ros2:*'
        lttng add-context -u -t vpid -t vtid
        lttng start
    " 2>/dev/null
    echo "  Tracing started"

    # Start remaining services (init events captured)
    docker compose --profile racing up -d 2>/dev/null

    echo -n "  Spawning"
    for i in $(seq 1 40); do
        if docker logs gazebo 2>&1 | grep -q "ackermann_drive"; then
            echo " done (${i}s)"
            break
        fi
        sleep 2
        echo -n "."
    done

    sleep 2

    docker exec cmd_multiplexer_robot1 bash -c \
        'source /home/ubuntu/workspace/packages/install/setup.bash && \
         ros2 service call /robot1/toggle_cmd_vel_source auna_msgs/srv/SetString "{data: \"wallfollowing\"}"' \
        2>/dev/null | grep -q "success=True" && echo "  GO" || echo "  WARN: activation failed"

    sleep 2
    RESULT=$(docker exec gazebo bash -c \
        "source /opt/ros/humble/setup.bash && \
         source /home/ubuntu/workspace/packages/install/setup.bash && \
         timeout $((LAP_TIMEOUT + 10)) python3 /home/ubuntu/workspace/scripts/measure_lap.py \
         --timeout ${LAP_TIMEOUT} \
         --path-file /home/ubuntu/workspace/traces/${PATH_CSV}" 2>&1 | tail -1)

    echo "  $RESULT"

    # Stop tracing
    docker exec -u root gazebo bash -c "
        lttng stop && lttng destroy
        chown -R 1000:1000 /home/ubuntu/workspace/traces/${TRACE_DIR}
    " 2>/dev/null
    echo "  Trace captured"

    # Analyze trace for scan transport latency
    TRACE_CSV="/home/jeffreyma/AuNa/traces/${TRACE_DIR}.csv"
    docker exec gazebo bash -c \
        "source /home/ubuntu/tracing/install/setup.bash 2>/dev/null && \
         python3 /home/ubuntu/workspace/scripts/analyze_trace.py \
         --trace-dir /home/ubuntu/workspace/traces/${TRACE_DIR} \
         --scan-samples ${SAMPLES} \
         --output /home/ubuntu/workspace/traces/${TRACE_DIR}.csv" 2>/dev/null

    SCAN_T=$(grep "/robot1/scan" "$TRACE_CSV" 2>/dev/null | cut -d',' -f2 || echo "")
    SCAN_C=$(grep "/robot1/scan" "$TRACE_CSV" 2>/dev/null | cut -d',' -f3 || echo "")
    echo "  Scan transport: ${SCAN_T} µs, compute: ${SCAN_C} µs"

    cp "/home/jeffreyma/AuNa/traces/${PATH_CSV}" "${RESULTS_DIR}/${PATH_CSV}" 2>/dev/null || true

    LAP_DONE=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_completed',''))" 2>/dev/null || echo "")
    LAP_TIME=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_time_s',''))" 2>/dev/null || echo "")
    COLLISIONS=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('collisions',''))" 2>/dev/null || echo "")
    DISTANCE=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('total_distance_m',''))" 2>/dev/null || echo "")

    echo "${SAMPLES},${MSG_KB},${MAX_VEL},${TRIAL},${LAP_DONE},${LAP_TIME},${COLLISIONS},${DISTANCE},${SCAN_T},${SCAN_C},${PATH_CSV}" >> "$CSV"
}

LAST_SAMPLES=""
for SAMPLES in 1310714 2621434 6553594; do  # 10, 20, 50 MB
    for SPEED in 1.0 2.0 3.0; do
        for TRIAL in $(seq 1 $TRIALS); do
            run_config $SAMPLES $SPEED $TRIAL
        done
    done
done

# Restore config
cp "${WF_YAML}.experiment_bak" "$WF_YAML"
rm -f "${WF_YAML}.experiment_bak"
docker compose --profile racing down 2>/dev/null || true

echo ""
echo "============================================"
echo "  Done: $CSV"
echo "============================================"
cat "$CSV"

echo ""
echo "Generating plots..."
python3 /home/jeffreyma/AuNa/scripts/plot_lap_paths.py "$CSV" 2>&1 || echo "Plot failed"
