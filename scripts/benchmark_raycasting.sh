#!/bin/bash
# Benchmark ray-casting collection overhead across different ray counts.
# Outputs CSV to stdout.
#
# Usage: bash scripts/benchmark_raycasting.sh

set -e

URDF="packages/src/auna_gazebo/models/race_car/model.urdf"
MEASURE_DURATION=15  # seconds per measurement
SETTLE_TIME=30       # seconds to wait after starting containers
RAY_COUNTS="5000 10000 20000 50000 100000"

echo "rays,num_stalls,mean_stall_ms,min_stall_ms,max_stall_ms,total_stall_ms,stall_pct,physics_running_ms,total_wall_ms"

for RAYS in $RAY_COUNTS; do
    echo "--- Testing $RAYS rays ---" >&2

    # Update URDF samples
    sed -i "s|<samples>[0-9]*</samples>|<samples>${RAYS}</samples>|" "$URDF"
    echo "  Set samples=$RAYS in URDF" >&2

    # Rebuild gazebo and spawn_robot
    docker compose build gazebo spawn_robot >/dev/null 2>&1
    echo "  Rebuilt containers" >&2

    # Stop any running containers
    docker compose --profile racing down >/dev/null 2>&1

    # Start racing profile
    docker compose --profile racing up -d >/dev/null 2>&1
    echo "  Started racing profile, waiting ${SETTLE_TIME}s..." >&2
    sleep "$SETTLE_TIME"

    # Activate wallfollowing
    docker exec gazebo bash -c "source /opt/ros/humble/setup.bash && \
        source /home/ubuntu/workspace/packages/install/setup.bash && \
        export RMW_IMPLEMENTATION=rmw_zenoh_cpp && \
        ros2 service call /robot1/toggle_cmd_vel_source auna_msgs/srv/SetString '{data: wallfollowing}'" \
        >/dev/null 2>&1
    echo "  Activated wallfollowing, measuring for ${MEASURE_DURATION}s..." >&2

    sleep 5  # let wallfollowing stabilize

    # Run measurement
    OUTPUT=$(docker exec gazebo python3 /home/ubuntu/workspace/scripts/measure_stall.py \
        --duration "$MEASURE_DURATION" --world racetrack 2>&1)

    # Parse output
    NUM_STALLS=$(echo "$OUTPUT" | grep '^num_stalls=' | cut -d= -f2)
    MEAN_STALL=$(echo "$OUTPUT" | grep '^mean_stall_ms=' | cut -d= -f2)
    MIN_STALL=$(echo "$OUTPUT" | grep '^min_stall_ms=' | cut -d= -f2)
    MAX_STALL=$(echo "$OUTPUT" | grep '^max_stall_ms=' | cut -d= -f2)
    TOTAL_STALL=$(echo "$OUTPUT" | grep '^total_stall_ms=' | cut -d= -f2)
    STALL_PCT=$(echo "$OUTPUT" | grep '^stall_pct=' | cut -d= -f2)
    PHYSICS_MS=$(echo "$OUTPUT" | grep '^physics_running_ms=' | cut -d= -f2)
    TOTAL_WALL=$(echo "$OUTPUT" | grep '^total_wall_ms=' | cut -d= -f2)

    echo "${RAYS},${NUM_STALLS},${MEAN_STALL},${MIN_STALL},${MAX_STALL},${TOTAL_STALL},${STALL_PCT},${PHYSICS_MS},${TOTAL_WALL}"
    echo "  Done: mean_stall=${MEAN_STALL}ms, stall_pct=${STALL_PCT}%" >&2

    # Stop containers
    docker compose --profile racing down >/dev/null 2>&1
done

# Restore URDF to original
sed -i "s|<samples>[0-9]*</samples>|<samples>1080</samples>|" "$URDF"
echo "--- Restored URDF to 1080 samples ---" >&2
