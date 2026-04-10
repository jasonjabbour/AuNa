#!/bin/bash
# Follow the Gap: scan size vs speed experiment
# Compares 200K samples (~1.6MB) vs 50K samples (~400KB) at 6, 8, 10 m/s

set -euo pipefail

PROJECT_DIR="/home/jeffreyma/AuNa"
URDF="${PROJECT_DIR}/packages/src/auna_gazebo/models/race_car/model.urdf"
FTG_YAML="${PROJECT_DIR}/auna_common/config/wallfollowing/follow_the_gap.yaml"
RESULTS_DIR="${PROJECT_DIR}/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
CSV="${RESULTS_DIR}/ftg_experiment_${TIMESTAMP}.csv"
LAP_TIMEOUT=180

mkdir -p "$RESULTS_DIR"
echo "output_samples,msg_size_kb,max_speed,lap_completed,lap_time_s,collisions,total_distance_m,path_file" > "$CSV"

# Backup configs
cp "$FTG_YAML" "${FTG_YAML}.exp_bak"

run_config() {
    local SAMPLES=$1
    local MAX_SPEED=$2
    local MSG_KB=$(( (48 + SAMPLES * 4 * 2) / 1024 ))
    local PATH_CSV="path_ftg_${SAMPLES}_${MAX_SPEED}ms_${TIMESTAMP}.csv"

    echo ""
    echo "=== ${SAMPLES} samples (~${MSG_KB}KB) @ ${MAX_SPEED} m/s ==="

    # Update URDF output_samples
    sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>${SAMPLES}<\/output_samples>/" "$URDF"

    # Update speed in follow_the_gap config
    sed -i "s/^    max_speed: .*/    max_speed: ${MAX_SPEED}/" "$FTG_YAML"

    # Restart simulation
    docker compose --profile racing down 2>/dev/null || true
    sleep 2
    docker compose --profile racing up -d 2>/dev/null

    # Wait for spawn
    echo -n "  Spawning"
    for i in $(seq 1 60); do
        if docker logs spawn_robot_robot1 2>&1 | grep -q "Successfully spawned"; then
            echo " done (${i}s)"
            break
        fi
        sleep 2
        echo -n "."
    done
    sleep 3

    # Activate follow_the_gap
    docker exec cmd_multiplexer_robot1 bash -c \
        'source /home/ubuntu/workspace/packages/install/setup.bash && \
         ros2 service call /robot1/toggle_cmd_vel_source auna_msgs/srv/SetString "{data: \"wallfollowing\"}"' \
        2>/dev/null | grep -q "success=True" && echo "  GO" || echo "  WARN: activation failed"

    sleep 2

    # Measure lap
    RESULT=$(docker exec gazebo bash -c \
        "source /opt/ros/humble/setup.bash && \
         source /home/ubuntu/workspace/packages/install/setup.bash && \
         timeout $((LAP_TIMEOUT + 10)) python3 /home/ubuntu/workspace/scripts/measure_lap.py \
         --timeout ${LAP_TIMEOUT} \
         --path-file /home/ubuntu/workspace/traces/${PATH_CSV}" 2>&1 | tail -1)

    echo "  Result: $RESULT"

    # Copy path file
    cp "${PROJECT_DIR}/traces/${PATH_CSV}" "${RESULTS_DIR}/${PATH_CSV}" 2>/dev/null || true

    # Parse JSON
    LAP_DONE=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_completed',''))" 2>/dev/null || echo "")
    LAP_TIME=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_time_s',''))" 2>/dev/null || echo "")
    COLLISIONS=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('collisions',''))" 2>/dev/null || echo "")
    DISTANCE=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('total_distance_m',''))" 2>/dev/null || echo "")

    echo "${SAMPLES},${MSG_KB},${MAX_SPEED},${LAP_DONE},${LAP_TIME},${COLLISIONS},${DISTANCE},${PATH_CSV}" >> "$CSV"
    echo "  Logged"
}

echo "============================================"
echo "  Follow the Gap: Scan Size vs Speed"
echo "  Started: $(date)"
echo "  Output: $CSV"
echo "============================================"

for SAMPLES in 50000 200000; do
    for SPEED in 6.0 8.0 10.0; do
        run_config $SAMPLES $SPEED
    done
done

# Restore
cp "${FTG_YAML}.exp_bak" "$FTG_YAML"
rm -f "${FTG_YAML}.exp_bak"
sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>1080<\/output_samples>/" "$URDF"
docker compose --profile racing down 2>/dev/null || true

echo ""
echo "============================================"
echo "  Done: $(date)"
echo "============================================"
cat "$CSV"
