#!/bin/bash
# LaserScan latency sweep across different sample counts

CSV="/home/ubuntu/workspace/measurements/laserscan_latency.csv"
echo "num_samples,msg_size_bytes,mean_latency_ms,median_latency_ms,p95_latency_ms,n" > "$CSV"

source /opt/ros/humble/setup.bash
source /home/ubuntu/workspace/packages/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/workspace/auna_common/config/fastrtps/no_shm.xml

for SAMPLES in 100 1080 5000 16000 50000 100000; do
    pkill -9 -f latency_pub 2>/dev/null || true
    pkill -9 -f latency_sub 2>/dev/null || true
    sleep 3

    ros2 run latency_test latency_pub -- $SAMPLES 10 &
    PUB=$!
    sleep 5

    echo -n "$SAMPLES samples: "
    timeout 180 ros2 run latency_test latency_sub -- 1100 "$CSV" || echo "TIMEOUT"

    kill -9 $PUB 2>/dev/null || true
    wait $PUB 2>/dev/null || true
    sleep 2
done

echo ""
echo "=== Results ==="
cat "$CSV"
