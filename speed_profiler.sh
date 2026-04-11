#!/bin/bash
# Speed profiler for wallfollowing robot
# Tests speeds from 0.5 to 2.0 m/s (step 0.1) and records
# lap time and collision-free distance for each speed.
#
# Prerequisites:
#   docker compose --profile racing up -d
#
# Usage:
#   bash speed_profiler.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
CONFIG_FILE="${SCRIPT_DIR}/auna_common/config/wallfollowing/wallfollowing.yaml"
RESULTS_FILE="${SCRIPT_DIR}/speed_profile_results.csv"
MONITOR_SCRIPT="/home/ubuntu/workspace/scripts/speed_monitor.py"

# Save original config
cp "$CONFIG_FILE" "${CONFIG_FILE}.bak"

# Write CSV header
echo "speed,elapsed_time,collision_free_distance" > "$RESULTS_FILE"

# Function to update wallfollowing speed in YAML config
update_speed() {
    local speed=$1
    python3 -c "
import yaml

config_path = '${CONFIG_FILE}'
with open(config_path, 'r') as f:
    config = yaml.safe_load(f)

params = config['/**/wallfollowing_node']['ros__parameters']
params['min_velocity'] = float(${speed})
params['max_velocity'] = float(${speed})
params['velocity'] = float(${speed})

with open(config_path, 'w') as f:
    yaml.dump(config, f, default_flow_style=False)
"
}

# Function to call a ROS2 service via docker exec
ros2_service_call() {
    local container=$1
    local service=$2
    local type=$3
    local data=$4
    docker exec "$container" bash -c \
        "source /opt/ros/humble/setup.bash && \
         source /home/ubuntu/workspace/packages/install/setup.bash 2>/dev/null; \
         ros2 service call $service $type \"$data\"" 2>/dev/null || true
}

# Function to reset robot pose via Gazebo
reset_robot() {
    echo "  Resetting robot pose..."
    ros2_service_call gazebo \
        "/gazebo/set_entity_state" \
        "gazebo_msgs/srv/SetEntityState" \
        "{state: {name: robot1, pose: {position: {x: -1.0, y: 0.0, z: 0.01}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, twist: {linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}}}"
}

# Function to toggle cmd_vel source
toggle_source() {
    local source=$1
    echo "  Setting cmd_vel source to: $source"
    ros2_service_call cmd_multiplexer_robot1 \
        "/robot1/toggle_cmd_vel_source" \
        "auna_msgs/srv/SetString" \
        "{data: $source}"
}

# Check that racing profile is running
echo "Checking if racing profile is running..."
if ! docker ps --format '{{.Names}}' | grep -q "gazebo"; then
    echo "ERROR: Gazebo container not running. Start with:"
    echo "  docker compose --profile racing up -d"
    exit 1
fi

echo "============================================"
echo "  Speed Profiler - Wallfollowing Robot"
echo "  Speeds: 0.5 to 2.0 m/s (step 0.1)"
echo "  Max distance: 100m"
echo "============================================"
echo ""

SPEEDS=(0.5 0.6 0.7 0.8 0.9 1.0 1.1 1.2 1.3 1.4 1.5 1.6 1.7 1.8 1.9 2.0)

for speed in "${SPEEDS[@]}"; do
    echo "=== Testing speed: ${speed} m/s ==="

    # 1. Update config
    echo "  Updating wallfollowing config..."
    update_speed "$speed"

    # 2. Turn off wallfollowing
    toggle_source "OFF"
    sleep 2

    # 3. Reset robot pose
    reset_robot
    sleep 2

    # 4. Restart wallfollowing container to pick up new config
    echo "  Restarting wallfollowing container..."
    docker compose restart wallfollowing_robot1 2>/dev/null
    sleep 8  # Wait for node to fully initialize and connect to Zenoh

    # 5. Activate wallfollowing source
    toggle_source "wallfollowing"
    sleep 1

    # 6. Run monitor and capture result
    echo "  Monitoring (max 100m or collision)..."
    result=$(docker exec wallfollowing_robot1 bash -c \
        "source /opt/ros/humble/setup.bash && \
         source /home/ubuntu/workspace/packages/install/setup.bash 2>/dev/null; \
         python3 ${MONITOR_SCRIPT} \
            --max-distance 100.0 \
            --collision-threshold 0.21 \
            --timeout 300" 2>/dev/null | tail -1)

    if [ -z "$result" ]; then
        result="0,0"
        echo "  WARNING: No result captured, recording as 0,0"
    fi

    echo "${speed},${result}" >> "$RESULTS_FILE"
    echo "  Result: elapsed=${result%%,*}s, collision_dist=${result##*,}m"

    # 7. Turn off wallfollowing
    toggle_source "OFF"
    sleep 2

    echo ""
done

# Restore original config
echo "Restoring original wallfollowing config..."
mv "${CONFIG_FILE}.bak" "$CONFIG_FILE"

# Print results table
echo ""
echo "============================================"
echo "  RESULTS"
echo "============================================"
echo ""
printf "%-8s %-15s %-25s\n" "Speed" "Elapsed Time" "Collision-Free Distance"
printf "%-8s %-15s %-25s\n" "(m/s)" "(s)" "(m, 0=no collision)"
printf "%-8s %-15s %-25s\n" "------" "------------" "----------------------"

tail -n +2 "$RESULTS_FILE" | while IFS=',' read -r spd elapsed dist; do
    printf "%-8s %-15s %-25s\n" "$spd" "$elapsed" "$dist"
done

echo ""
echo "Results saved to: ${RESULTS_FILE}"
