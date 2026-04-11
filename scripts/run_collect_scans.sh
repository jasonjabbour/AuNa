#!/bin/bash
# Collect LaserScan data for autoencoder training.
#
# Configures the simulation for the target message size and speed,
# launches the racing profile, activates Follow the Gap, collects
# N scans, then saves the numpy archive to measurements/.
#
# Usage:
#   ./scripts/run_collect_scans.sh                        # defaults: 20MB, 5.0 m/s, 200 scans
#   ./scripts/run_collect_scans.sh --size-mb 5 --speed 4.0 --scans 500
#   ./scripts/run_collect_scans.sh --size-mb 20 --speed 3.0 --scans 1000 --timeout 180

set -euo pipefail

# ── Defaults ──────────────────────────────────────────────────────
SIZE_MB=20
MAX_SPEED=5.0
MIN_SPEED=2.2
MAX_SCANS=200
TIMEOUT=300       # wall-time seconds for the collector
COLLECT_DELAY=5   # seconds to let the car start moving before collecting

# ── Parse arguments ───────────────────────────────────────────────
while [[ $# -gt 0 ]]; do
    case $1 in
        --size-mb)   SIZE_MB="$2";   shift 2 ;;
        --speed)     MAX_SPEED="$2"; shift 2 ;;
        --min-speed) MIN_SPEED="$2"; shift 2 ;;
        --scans)     MAX_SCANS="$2"; shift 2 ;;
        --timeout)   TIMEOUT="$2";   shift 2 ;;
        *) echo "Unknown arg: $1"; exit 1 ;;
    esac
done

# ── Derived values ────────────────────────────────────────────────
# output_samples = (SIZE_MB * 2^20 - 48) / 8  (ranges + intensities, 4 bytes each)
# Uses binary MiB (1,048,576) to match the experiment scripts (ftg_matrix.sh etc.)
OUTPUT_SAMPLES=$(python3 -c "print(int(($SIZE_MB * 1048576 - 48) / 8))")

PROJECT_DIR="/home/jeffreyma/AuNa"
URDF="${PROJECT_DIR}/packages/src/auna_gazebo/models/race_car/model.urdf"
FTG_YAML="${PROJECT_DIR}/auna_common/config/wallfollowing/follow_the_gap.yaml"
RESULTS_DIR="${PROJECT_DIR}/measurements"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
BASE_NAME="scan_data_${SIZE_MB}MB_${MAX_SPEED}ms_${TIMESTAMP}"
NPZ_NAME="${BASE_NAME}.npz"
CONTAINER_OUTPUT="/home/ubuntu/workspace/traces/${NPZ_NAME}"
HOST_OUTPUT="${RESULTS_DIR}/${NPZ_NAME}"

mkdir -p "$RESULTS_DIR"

echo "============================================"
echo "  LaserScan Data Collection"
echo "  Started: $(date)"
echo "  Config: ${SIZE_MB}MB (${OUTPUT_SAMPLES} samples), ${MAX_SPEED} m/s"
echo "  Collecting: ${MAX_SCANS} scans, timeout ${TIMEOUT}s wall"
echo "  Output: ${HOST_OUTPUT}"
echo "============================================"

# ── Save backups of config files ──────────────────────────────────
cp "$FTG_YAML" "${FTG_YAML}.collect_bak"
ORIG_SAMPLES=$(grep -oP '<output_samples>\K[0-9]+' "$URDF")

cleanup() {
    echo ""
    echo "Restoring config..."
    cp "${FTG_YAML}.collect_bak" "$FTG_YAML" 2>/dev/null || true
    rm -f "${FTG_YAML}.collect_bak"
    sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>${ORIG_SAMPLES}<\/output_samples>/" "$URDF"
    echo "Stopping containers..."
    docker compose --profile racing down 2>/dev/null || true
}
trap cleanup EXIT

# ── Configure simulation ──────────────────────────────────────────
echo "Configuring: output_samples=${OUTPUT_SAMPLES}, max_speed=${MAX_SPEED}, min_speed=${MIN_SPEED}"
sed -i "s/<output_samples>[0-9]*<\/output_samples>/<output_samples>${OUTPUT_SAMPLES}<\/output_samples>/" "$URDF"
sed -i "s/^    max_speed: .*/    max_speed: ${MAX_SPEED}/" "$FTG_YAML"
sed -i "s/^    min_speed: .*/    min_speed: ${MIN_SPEED}/" "$FTG_YAML"

# ── Launch simulation ─────────────────────────────────────────────
docker compose --profile racing down 2>/dev/null || true
sleep 2
echo "Starting simulation..."
docker compose --profile racing up -d 2>/dev/null

echo -n "Waiting for robot spawn"
for i in $(seq 1 60); do
    if docker logs spawn_robot_robot1 2>&1 | grep -q "Successfully spawned"; then
        echo " done"
        break
    fi
    sleep 2
    echo -n "."
done
sleep 3

# ── Activate wallfollowing ────────────────────────────────────────
echo "Activating Follow the Gap controller..."
docker exec cmd_multiplexer_robot1 bash -c \
    'source /home/ubuntu/workspace/packages/install/setup.bash && \
     ros2 service call /robot1/toggle_cmd_vel_source auna_msgs/srv/SetString "{data: \"wallfollowing\"}"' \
    2>/dev/null | grep -q "success=True" && echo "  Controller active" || echo "  WARN: activation may have failed"

echo "Waiting ${COLLECT_DELAY}s wall for car to start moving..."
sleep "$COLLECT_DELAY"

# ── Stop rviz to free CPU and one subscriber slot ─────────────────
echo "Stopping rviz to reduce system load during collection..."
docker stop rviz 2>/dev/null && echo "  rviz stopped" || echo "  rviz not running (OK)"

# ── Collect scan data (BEST_EFFORT QoS, in gazebo container) ──────
echo "Collecting ${MAX_SCANS} scans..."
RESULT=$(docker exec gazebo bash -c \
    "source /opt/ros/humble/setup.bash && \
     source /home/ubuntu/workspace/packages/install/setup.bash && \
     python3 /home/ubuntu/workspace/scripts/collect_scan_data.py \
         --max-scans ${MAX_SCANS} \
         --timeout ${TIMEOUT} \
         --output ${CONTAINER_OUTPUT}" 2>&1 | tail -1)

echo "Collector result: $RESULT"

# ── Restart rviz ──────────────────────────────────────────────────
docker start rviz 2>/dev/null && echo "  rviz restarted" || true

# ── Copy output to measurements/ ─────────────────────────────────
# Collector now saves separate .npy files to avoid CRC corruption
TRACES_BASE="${PROJECT_DIR}/traces/${BASE_NAME}"
FOUND=0
for ext in _ranges.npy _intensities.npy _meta.npz; do
    SRC="${TRACES_BASE}${ext}"
    DST="${RESULTS_DIR}/${BASE_NAME}${ext}"
    if [ -f "$SRC" ]; then
        mv "$SRC" "$DST"
        FOUND=1
    fi
done

if [ "$FOUND" = "1" ]; then
    TOTAL_SIZE=$(du -ch "${RESULTS_DIR}/${BASE_NAME}"_* 2>/dev/null | tail -1 | cut -f1)
    echo ""
    echo "============================================"
    echo "  Data saved: ${RESULTS_DIR}/${BASE_NAME}_*.npy"
    echo "  Total size: ${TOTAL_SIZE}"
    echo "  Done: $(date)"
    echo "============================================"
else
    echo "ERROR: Output files not found at ${TRACES_BASE}_*"
    echo "Check container logs: docker logs gazebo"
    exit 1
fi
