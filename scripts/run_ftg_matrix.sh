#!/bin/bash
# FTG experiment: 5MB vs 20MB × 4/5/6/7 m/s × 3 trials each
# min_speed=2.2 fixed throughout

set -euo pipefail

PROJECT_DIR="/home/jeffreyma/AuNa"
URDF="${PROJECT_DIR}/packages/src/auna_gazebo/models/race_car/model.urdf"
FTG_YAML="${PROJECT_DIR}/auna_common/config/wallfollowing/follow_the_gap.yaml"
RESULTS_DIR="${PROJECT_DIR}/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
CSV="${RESULTS_DIR}/ftg_matrix_${TIMESTAMP}.csv"
LAP_TIMEOUT=120
TRIALS=3

mkdir -p "$RESULTS_DIR"
echo "msg_size_mb,output_samples,max_speed,min_speed,trial,lap_completed,lap_time_s,collisions,total_distance_m" > "$CSV"

cp "$FTG_YAML" "${FTG_YAML}.matrix_bak"

# Fixed min_speed
sed -i "s/^    min_speed: .*/    min_speed: 2.2/" "$FTG_YAML"

SAMPLES_5MB=655354
SAMPLES_20MB=2621434

run_config() {
    local SIZE_MB=$1
    local SAMPLES=$2
    local MAX_SPEED=$3
    local TRIAL=$4

    echo ""
    echo "=== ${SIZE_MB}MB @ ${MAX_SPEED}m/s trial ${TRIAL}/${TRIALS} ==="

    sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>${SAMPLES}<\/output_samples>/" "$URDF"
    sed -i "s/^    max_speed: .*/    max_speed: ${MAX_SPEED}/" "$FTG_YAML"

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

    echo "${SIZE_MB},${SAMPLES},${MAX_SPEED},2.2,${TRIAL},${LAP_DONE},${LAP_TIME},${COLLISIONS},${DISTANCE}" >> "$CSV"
}

echo "============================================"
echo "  FTG Matrix: 5MB vs 20MB × 4-7 m/s × 3 trials"
echo "  Started: $(date)"
echo "  Output: $CSV"
echo "============================================"

for SPEED in 4.0 5.0 6.0 7.0; do
    for SIZE_MB in 5 20; do
        if [ "$SIZE_MB" = "5" ]; then
            SAMPLES=$SAMPLES_5MB
        else
            SAMPLES=$SAMPLES_20MB
        fi
        for TRIAL in $(seq 1 $TRIALS); do
            run_config $SIZE_MB $SAMPLES $SPEED $TRIAL
        done
    done
done

# Restore
cp "${FTG_YAML}.matrix_bak" "$FTG_YAML"
rm -f "${FTG_YAML}.matrix_bak"
sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>1080<\/output_samples>/" "$URDF"
docker compose --profile racing down 2>/dev/null || true

echo ""
echo "============================================"
echo "  Done: $(date)"
echo "============================================"
cat "$CSV"
