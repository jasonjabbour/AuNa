#!/bin/bash
# Final FTG experiment: min_speed=2.2, max_speed=6.0, sweep scan sizes
set -euo pipefail

PROJECT_DIR="/home/jeffreyma/AuNa"
URDF="${PROJECT_DIR}/packages/src/auna_gazebo/models/race_car/model.urdf"
FTG_YAML="${PROJECT_DIR}/auna_common/config/wallfollowing/follow_the_gap.yaml"
RESULTS_DIR="${PROJECT_DIR}/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
CSV="${RESULTS_DIR}/ftg_final_${TIMESTAMP}.csv"
LAP_TIMEOUT=120

mkdir -p "$RESULTS_DIR"
echo "msg_size_mb,output_samples,max_speed,min_speed,lap_completed,lap_time_s,collisions,total_distance_m" > "$CSV"

cp "$FTG_YAML" "${FTG_YAML}.final_bak"

# Set fixed params
sed -i "s/^    max_speed: .*/    max_speed: 6.0/" "$FTG_YAML"
sed -i "s/^    min_speed: .*/    min_speed: 2.2/" "$FTG_YAML"

run_config() {
    local SIZE_MB=$1
    local SAMPLES=$(python3 -c "print(int(($SIZE_MB * 1024 * 1024 - 48) / 8))")
    local MSG_KB=$(( (48 + SAMPLES * 4 * 2) / 1024 ))

    echo ""
    echo "=== ${SIZE_MB}MB (~${MSG_KB}KB) @ 6.0 m/s, min=2.2 ==="

    sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>${SAMPLES}<\/output_samples>/" "$URDF"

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

    echo "${SIZE_MB},${SAMPLES},6.0,2.2,${LAP_DONE},${LAP_TIME},${COLLISIONS},${DISTANCE}" >> "$CSV"
}

echo "============================================"
echo "  FTG Final: min_speed=2.2, max_speed=6.0"
echo "  Started: $(date)"
echo "============================================"

for SIZE_MB in 2.5 5 10 15 20 25 30 35 40; do
    run_config $SIZE_MB
done

# Restore
cp "${FTG_YAML}.final_bak" "$FTG_YAML"
rm -f "${FTG_YAML}.final_bak"
sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>1080<\/output_samples>/" "$URDF"
docker compose --profile racing down 2>/dev/null || true

echo ""
echo "============================================"
echo "  Done: $(date)"
echo "============================================"
cat "$CSV"
