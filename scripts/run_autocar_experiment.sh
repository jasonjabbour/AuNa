#!/bin/bash
# AutoCar vs Race Car latency sensitivity experiment
# Tests whether data transport latency causes crashes with the heavier autocar model
#
# Experiment matrix:
#   Car models: autocar (25kg), race_car (3.5kg)
#   Message sizes: 1080 (8.7KB), 50000 (400KB), 131071 (1MB), 524288 (4MB)
#   Speeds: 2.0, 3.0, 4.0, 5.0 m/s
#
# Each config: bring up sim → wallfollowing → measure 1 lap → record result

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
ENV_FILE="${PROJECT_DIR}/.env"
RESULTS_DIR="${PROJECT_DIR}/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
CSV="${RESULTS_DIR}/autocar_experiment_${TIMESTAMP}.csv"
LAP_TIMEOUT=180

mkdir -p "$RESULTS_DIR"

echo "car_model,output_samples,msg_size_kb,max_velocity,lap_completed,lap_time_s,collisions,total_distance_m,scan_transport_us,path_file" > "$CSV"

# Helper: set CAR_MODEL in .env
set_car_model() {
    sed -i "s/^CAR_MODEL=.*/CAR_MODEL=$1/" "$ENV_FILE"
}

# Helper: get URDF path for current car model
get_urdf() {
    local model=$1
    echo "${PROJECT_DIR}/packages/src/auna_gazebo/models/${model}/model.urdf"
}

# Helper: get wallfollowing config path for current car model
get_wf_yaml() {
    local model=$1
    if [ "$model" = "autocar" ]; then
        echo "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing_autocar.yaml"
    else
        echo "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing.yaml"
    fi
}

# Run a single experiment configuration
run_config() {
    local CAR=$1
    local SAMPLES=$2
    local MAX_VEL=$3
    local URDF=$(get_urdf "$CAR")
    local WF_YAML=$(get_wf_yaml "$CAR")
    local MIN_VEL=$(echo "$MAX_VEL * 0.33" | bc -l | xargs printf "%.1f")
    local MSG_KB=$(( (48 + SAMPLES * 4 * 2) / 1024 ))
    local PATH_CSV="path_${CAR}_${SAMPLES}_${MAX_VEL}ms_${TIMESTAMP}.csv"
    local TRACE_DIR="lap_${CAR}_${SAMPLES}_${MAX_VEL}ms_${TIMESTAMP}"

    echo ""
    echo "=== ${CAR} | ${MSG_KB}KB | ${MAX_VEL}m/s ==="

    # Update output_samples in URDF
    sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>${SAMPLES}<\/output_samples>/" "$URDF"

    # Update velocities in wallfollowing config
    sed -i "s/^    velocity: .*/    velocity: ${MAX_VEL}/" "$WF_YAML"
    sed -i "s/^    max_velocity: .*/    max_velocity: ${MAX_VEL}/" "$WF_YAML"
    sed -i "s/^    min_velocity: .*/    min_velocity: ${MIN_VEL}/" "$WF_YAML"

    # Set car model
    set_car_model "$CAR"

    # Bring down previous
    docker compose --profile racing down 2>/dev/null || true
    sleep 2

    # Rebuild if samples changed (gazebo image has the sensor plugin baked in)
    if [ "$SAMPLES" != "$LAST_SAMPLES" ] || [ "$CAR" != "$LAST_CAR" ]; then
        echo "  Rebuilding..."
        docker compose build gazebo 2>&1 | tail -1
        LAST_SAMPLES=$SAMPLES
        LAST_CAR=$CAR
    fi

    # Start gazebo
    docker compose --profile racing up -d gazebo zenohd 2>/dev/null
    sleep 10

    # Install autocar model in all containers that need it
    for cname in spawn_robot_robot1 gazebo; do
        docker exec "$cname" bash -c \
            "cp -r /home/ubuntu/workspace/packages/src/auna_gazebo/models/autocar \
             /home/ubuntu/workspace/packages/install/auna_gazebo/share/auna_gazebo/models/autocar 2>/dev/null" \
            2>/dev/null || true
    done

    # Start LTTng tracing
    docker exec -u root gazebo bash -c "
        lttng-sessiond --daemonize 2>/dev/null || true
        sleep 1
        lttng create ${TRACE_DIR} --output=/home/ubuntu/workspace/traces/${TRACE_DIR}
        lttng enable-event -u 'ros2:*'
        lttng add-context -u -t vpid -t vtid
        lttng start
    " 2>/dev/null
    echo "  Tracing started"

    # Start remaining services
    docker compose --profile racing up -d 2>/dev/null

    # Wait for spawn
    echo -n "  Spawning"
    for i in $(seq 1 60); do
        if docker logs gazebo 2>&1 | grep -q "ackermann_drive"; then
            echo " done (${i}s)"
            break
        fi
        sleep 2
        echo -n "."
    done

    sleep 3

    # Activate wallfollowing
    docker exec cmd_multiplexer_robot1 bash -c \
        'source /home/ubuntu/workspace/packages/install/setup.bash && \
         ros2 service call /robot1/toggle_cmd_vel_source auna_msgs/srv/SetString "{data: \"wallfollowing\"}"' \
        2>/dev/null | grep -q "success=True" && echo "  GO wallfollowing" || echo "  WARN: activation failed"

    sleep 2

    # Measure lap
    RESULT=$(docker exec gazebo bash -c \
        "source /opt/ros/humble/setup.bash && \
         source /home/ubuntu/workspace/packages/install/setup.bash && \
         timeout $((LAP_TIMEOUT + 10)) python3 /home/ubuntu/workspace/scripts/measure_lap.py \
         --timeout ${LAP_TIMEOUT} \
         --path-file /home/ubuntu/workspace/traces/${PATH_CSV}" 2>&1 | tail -1)

    echo "  Result: $RESULT"

    # Stop tracing
    docker exec -u root gazebo bash -c "
        lttng stop && lttng destroy
        chown -R 1000:1000 /home/ubuntu/workspace/traces/${TRACE_DIR}
    " 2>/dev/null

    # Analyze trace
    TRACE_CSV="${PROJECT_DIR}/traces/${TRACE_DIR}.csv"
    docker exec gazebo bash -c \
        "source /home/ubuntu/tracing/install/setup.bash 2>/dev/null && \
         python3 /home/ubuntu/workspace/scripts/analyze_trace.py \
         --trace-dir /home/ubuntu/workspace/traces/${TRACE_DIR} \
         --scan-samples ${SAMPLES} \
         --output /home/ubuntu/workspace/traces/${TRACE_DIR}.csv" 2>/dev/null

    SCAN_T=$(grep "/robot1/scan" "$TRACE_CSV" 2>/dev/null | cut -d',' -f2 || echo "")
    echo "  Scan transport: ${SCAN_T:-N/A} us"

    # Copy path file
    cp "${PROJECT_DIR}/traces/${PATH_CSV}" "${RESULTS_DIR}/${PATH_CSV}" 2>/dev/null || true

    # Parse result JSON
    LAP_DONE=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_completed',''))" 2>/dev/null || echo "")
    LAP_TIME=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_time_s',''))" 2>/dev/null || echo "")
    COLLISIONS=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('collisions',''))" 2>/dev/null || echo "")
    DISTANCE=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('total_distance_m',''))" 2>/dev/null || echo "")

    echo "${CAR},${SAMPLES},${MSG_KB},${MAX_VEL},${LAP_DONE},${LAP_TIME},${COLLISIONS},${DISTANCE},${SCAN_T},${PATH_CSV}" >> "$CSV"

    echo "  Logged → $CSV"
}

# ============================================================================
# EXPERIMENT MATRIX
# ============================================================================

# Backup configs
cp "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing.yaml" \
   "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing.yaml.exp_bak"
cp "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing_autocar.yaml" \
   "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing_autocar.yaml.exp_bak"

LAST_SAMPLES=""
LAST_CAR=""

echo "============================================"
echo "  AutoCar vs Race Car Latency Experiment"
echo "  Started: $(date)"
echo "  Output: $CSV"
echo "============================================"

# --- Phase 1: AutoCar experiments ---
echo ""
echo "===== PHASE 1: AutoCar (15kg, 0.380m wheelbase) ====="

for SAMPLES in 1080 131071 524288 1310714; do
    for SPEED in 2.0 3.0 4.0; do
        run_config autocar $SAMPLES $SPEED
    done
done

# --- Phase 2: Race Car comparison (same configs) ---
echo ""
echo "===== PHASE 2: Race Car (3.5kg, 0.32m wheelbase) ====="

for SAMPLES in 1080 131071 524288 1310714; do
    for SPEED in 2.0 3.0 4.0; do
        run_config race_car $SAMPLES $SPEED
    done
done

# ============================================================================
# CLEANUP
# ============================================================================

# Restore configs
cp "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing.yaml.exp_bak" \
   "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing.yaml"
cp "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing_autocar.yaml.exp_bak" \
   "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing_autocar.yaml"
rm -f "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing.yaml.exp_bak"
rm -f "${PROJECT_DIR}/auna_common/config/wallfollowing/wallfollowing_autocar.yaml.exp_bak"

# Restore default car model
set_car_model "race_car"

docker compose --profile racing down 2>/dev/null || true

echo ""
echo "============================================"
echo "  Experiment Complete: $(date)"
echo "  Results: $CSV"
echo "============================================"
echo ""
cat "$CSV"
echo ""
echo "Generating plots..."
python3 "${SCRIPT_DIR}/plot_lap_paths.py" "$CSV" 2>&1 || echo "Plot generation skipped"
