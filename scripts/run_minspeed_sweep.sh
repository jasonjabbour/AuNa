#!/bin/bash
# Find min_speed sweet spot: where low latency survives but high latency crashes
# Test 2.5MB vs 20MB at 6 m/s across min_speed values

set -euo pipefail

PROJECT_DIR="/home/jeffreyma/AuNa"
URDF="${PROJECT_DIR}/packages/src/auna_gazebo/models/race_car/model.urdf"
FTG_YAML="${PROJECT_DIR}/auna_common/config/wallfollowing/follow_the_gap.yaml"
RESULTS_DIR="${PROJECT_DIR}/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
CSV="${RESULTS_DIR}/minspeed_sweep_${TIMESTAMP}.csv"
LAP_TIMEOUT=120
MAX_SPEED=6.0

mkdir -p "$RESULTS_DIR"
echo "min_speed,msg_size_mb,output_samples,lap_completed,lap_time_s,collisions,total_distance_m" > "$CSV"

cp "$FTG_YAML" "${FTG_YAML}.ms_bak"

SAMPLES_SMALL=327674   # 2.5MB
SAMPLES_LARGE=2621434  # 20MB

run_config() {
    local MIN_SPEED=$1
    local SIZE_MB=$2
    local SAMPLES=$3

    echo ""
    echo "=== min_speed=${MIN_SPEED}, ${SIZE_MB}MB @ ${MAX_SPEED} m/s ==="

    sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>${SAMPLES}<\/output_samples>/" "$URDF"
    sed -i "s/^    max_speed: .*/    max_speed: ${MAX_SPEED}/" "$FTG_YAML"
    sed -i "s/^    min_speed: .*/    min_speed: ${MIN_SPEED}/" "$FTG_YAML"

    docker compose --profile racing down 2>/dev/null || true
    sleep 2
    docker compose --profile racing up -d 2>/dev/null

    echo -n "  Spawning"
    for i in $(seq 1 60); do
        if docker logs spawn_robot_robot1 2>&1 | grep -q "Successfully spawned"; then
            echo " done"
            break
        fi
        sleep 2
        echo -n "."
    done
    sleep 3

    docker exec cmd_multiplexer_robot1 bash -c \
        'source /home/ubuntu/workspace/packages/install/setup.bash && \
         ros2 service call /robot1/toggle_cmd_vel_source auna_msgs/srv/SetString "{data: \"wallfollowing\"}"' \
        2>/dev/null | grep -q "success=True" && echo "  GO" || echo "  WARN"

    sleep 2

    RESULT=$(docker exec gazebo bash -c \
        "source /opt/ros/humble/setup.bash && \
         source /home/ubuntu/workspace/packages/install/setup.bash && \
         timeout $((LAP_TIMEOUT + 10)) python3 /home/ubuntu/workspace/scripts/measure_lap.py \
         --timeout ${LAP_TIMEOUT}" 2>&1 | tail -1)

    echo "  $RESULT"

    LAP_DONE=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_completed',''))" 2>/dev/null || echo "")
    LAP_TIME=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('lap_time_s',''))" 2>/dev/null || echo "")
    COLLISIONS=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('collisions',''))" 2>/dev/null || echo "")
    DISTANCE=$(echo "$RESULT" | python3 -c "import sys,json; print(json.load(sys.stdin).get('total_distance_m',''))" 2>/dev/null || echo "")

    echo "${MIN_SPEED},${SIZE_MB},${SAMPLES},${LAP_DONE},${LAP_TIME},${COLLISIONS},${DISTANCE}" >> "$CSV"
}

echo "============================================"
echo "  Min-speed sweep: 2.5MB vs 20MB @ ${MAX_SPEED} m/s"
echo "  Started: $(date)"
echo "============================================"

for MIN_SPEED in 2.2 2.5 2.8 3.0 3.5 4.0; do
    run_config $MIN_SPEED 2.5 $SAMPLES_SMALL
    run_config $MIN_SPEED 20 $SAMPLES_LARGE
done

# Restore
cp "${FTG_YAML}.ms_bak" "$FTG_YAML"
rm -f "${FTG_YAML}.ms_bak"
sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>1080<\/output_samples>/" "$URDF"
docker compose --profile racing down 2>/dev/null || true

echo ""
echo "============================================"
echo "  Done: $(date)"
echo "============================================"
cat "$CSV"
