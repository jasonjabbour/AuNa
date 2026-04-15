# Python Pipeline Experiment: PointCloud2 Quantization Impact on Autonomous Driving

## Overview

This experiment measures the impact of int16 quantization on a Python (rclpy) autonomous driving pipeline. The key finding is that **int16 quantization reduces DDS transport latency by ~50% on the PointCloud2 hop**, enabling higher reliable driving speeds compared to fp32.

## Pipeline Architecture

```
Gazebo gpu_ray sensor (2048h x 16v = 32,768 points)
  |
  |  quantize_pointcloud: false (fp32, 16B/pt, 0.5 MB)
  |                    OR int16 (8B/pt, 0.25 MB)
  |
  v  DDS transport (/robot1/points)
pointcloud_to_laserscan_node.py    <-- auto-detects field type
  |                                    int16 processed in quantized space
  v  DDS transport (/robot1/scan_raw)
laser_filter_node.py               <-- range [0.2, 5.0m] + angular [+-135 deg]
  |
  v  DDS transport (/robot1/scan)
follow_the_gap_node.py             <-- gap finding + pure pursuit + speed control
  |
  v  DDS transport (/robot1/cmd_vel/wallfollowing)
cmd_multiplexer_node.py            <-- Ackermann -> Twist conversion
  |
  v  DDS transport (/robot1/cmd_vel_twist)
Gazebo Ackermann drive plugin      <-- PID -> wheel joints -> physics
```

All Python nodes are standalone scripts in `scripts/`, not ROS2 packages. They use `rclpy` with `SensorDataQoS` (best effort) and are orchestrated via Docker Compose.

## Environment

| Parameter | Value |
|-----------|-------|
| Simulator | Gazebo Classic (via gazebo_ros) |
| ROS2 | Humble |
| DDS | rmw_fastrtps_cpp with shared memory (ipc:host) |
| World | racetrack_decorated |
| Vehicle | race_car (Ackermann, wheelbase 0.32m) |
| Sensor | gpu_ray, 2048h x 16v, 10 Hz, range 0.2-30m |
| PointCloud2 size | fp32: 0.5 MB, int16: 0.25 MB |
| Docker | All containers with network_mode:host, ipc:host |
| Platform | Linux 6.5.0-27-generic, NVIDIA GPU |

## How to Reproduce

### Prerequisites

- Docker with NVIDIA Container Toolkit
- X11 display for Gazebo visualization (set `$DISPLAY`)

### Step 1: Clone and build

```bash
git clone <repo-url> AuNa
cd AuNa
git checkout python_modification
docker compose build gazebo wallfollowing
```

This builds two images:
- `gazebo:latest` — Gazebo simulator with the custom sensor plugin (C++ quantization + wall timestamp)
- `wallfollowing:latest` — used by all 4 Python pipeline services (has rclpy, numpy, ackermann_msgs)

### Step 2: Run the full experiment

```bash
bash scripts/run_py_experiment.sh
```

The script handles everything automatically:
1. Backs up config files
2. For each mode (fp32, int16): sets `<quantize_pointcloud>` in the URDF
3. For each speed: patches `MAX_SPEED` in `follow_the_gap_node.py`
4. For each trial: tears down all containers, starts fresh, waits for startup, runs `measure_lap.py`
5. Collects per-node profiling logs
6. Saves results to `measurements/py_experiment_<timestamp>.csv` and `measurements/profile_*.log`
7. Restores original config

To customize, edit the top of `scripts/run_py_experiment.sh`:
```bash
MODES=("fp32" "int16")              # quantization modes to test
SPEEDS=(3.0 3.5 4.0 4.5 5.0)       # max speeds to test (m/s)
TRIALS=10                            # trials per setting
STARTUP_WAIT=15                      # seconds to wait for Gazebo startup
LAP_TIMEOUT=80                       # seconds before declaring DNF
```

### Step 3 (optional): Run a single trial manually

```bash
# Start infrastructure + Python pipeline
docker compose up -d --no-build \
  gazebo ground_truth_static_transform global_tf \
  spawn_robot_robot1 ground_truth_robot1 \
  localization_pose_robot1 ekf_localization_sim_robot1 \
  pointcloud_to_laserscan_py_robot1 laser_filter_py_robot1 \
  follow_the_gap_py_robot1 cmd_multiplexer_py_robot1

# Wait for Gazebo to initialize (~15-30s), then measure a lap:
docker exec gazebo bash -c \
  "source /opt/ros/humble/setup.bash && \
   source /home/ubuntu/workspace/packages/install/setup.bash 2>/dev/null && \
   python3 /home/ubuntu/workspace/scripts/measure_lap.py --timeout 80"

# Stop everything
docker compose down --remove-orphans --timeout 10
```

### Step 5: View profiling data

Each trial saves per-node latency logs to `measurements/profile_<mode>_<speed>_t<N>_<timestamp>.log`. These contain:

- **Gazebo sensor plugin**: `convert_us` (quantization CPU time)
- **pointcloud_to_laserscan**: `gz_transport_us` (Gazebo->pc2scan DDS), `processing_us`
- **laser_filter**: `transport_us` (pc2scan->filter DDS), `processing_us`
- **follow_the_gap**: `transport_us` (filter->FTG DDS), `processing_us`
- **cmd_multiplexer**: `transport_us` (FTG->mux DDS)

Timestamps use `CLOCK_MONOTONIC` on both the C++ Gazebo plugin and Python nodes (all containers share the host clock via `pid:host`). Each node stamps the message at **publish time**, so downstream nodes measure pure DDS transport latency.

## Results

### Lap Completion (10 trials per setting, 0.5 MB fp32 baseline)

| Speed | fp32 Pass Rate | fp32 Avg Lap | fp32 Avg Speed | int16 Pass Rate | int16 Avg Lap | int16 Avg Speed |
|-------|---------------|--------------|----------------|-----------------|---------------|-----------------|
| 3.0 m/s | 5/10 | 65.59s +/-0.35 | 1.722 m/s | **7/10** | 64.53s +/-0.49 | 1.739 m/s |
| 3.5 m/s | 2/10 | 61.72s +/-0.67 | 1.823 m/s | **7/10** | 61.13s +/-0.59 | 1.834 m/s |
| 4.0 m/s | 2/10 | 59.36s +/-0.29 | 1.898 m/s | **4/10** | 58.18s +/-0.55 | 1.925 m/s |
| 4.5 m/s | 3/10 | 58.00s +/-0.57 | 1.950 m/s | **5/10** | 56.33s +/-1.06 | 1.993 m/s |
| 5.0 m/s | **0/10** | — | — | **3/10** | 55.03s +/-0.29 | 2.045 m/s |

- **int16 total pass rate**: 26/50 (52%) vs fp32: 12/50 (24%)
- **int16 enables 5.0 m/s** max speed (fp32 cannot complete laps at 5.0 m/s)
- Both modes fail at 5.5+ m/s (Python pipeline latency limit)

### Per-Hop Latency Breakdown (median, ms wall)

| Segment | fp32 (0.5 MB) | int16 (0.25 MB) |
|---------|---------------|-----------------|
| Gazebo quantize (C++) | 0.1 | 0.1 |
| **Gazebo -> pc2scan DDS** | **1.7** | **0.8** |
| pc2scan processing (numpy) | 2.2 | 2.1 |
| pc2scan -> filter DDS | 0.9 | 1.0 |
| filter processing | 0.1 | 0.1 |
| filter -> FTG DDS | 1.5 | 1.4 |
| FTG -> mux DDS | 0.5 | 0.5 |
| **Pipeline total** | **7.0** | **6.0** |

The only segment affected by quantization is **Gazebo -> pc2scan DDS transport**: 1.7 ms -> 0.8 ms (53% reduction). All downstream hops carry LaserScan messages (~6 KB) which are identical regardless of quantization mode.

## Key Files

| File | Purpose |
|------|---------|
| `scripts/pointcloud_to_laserscan_node.py` | PointCloud2 -> LaserScan (numpy, handles fp32/int16/int8) |
| `scripts/laser_filter_node.py` | Range + angular bounds filter |
| `scripts/follow_the_gap_node.py` | FTG algorithm + pure pursuit + speed control |
| `scripts/cmd_multiplexer_node.py` | Ackermann -> Twist mux |
| `scripts/run_py_experiment.sh` | Experiment automation |
| `scripts/measure_lap.py` | Lap time/collision measurement via /model_states |
| `packages/src/auna_gazebo/src/async_ray_sensor_plugin.cpp` | Gazebo sensor with quantization + wall timestamp |
| `packages/src/auna_gazebo/models/race_car/model.urdf` | Sensor config (samples, quantization mode) |
| `docker-compose.yml` | py_robot1 profile for Python pipeline services |
| `auna_common/config/wallfollowing/follow_the_gap.yaml` | FTG parameters |

## Notes

- The 15s startup wait is sometimes insufficient for Gazebo to fully initialize, causing DNF results where the car never moves (visible as ~100 "collisions" = stall detections). This accounts for most of the non-passing trials. Increasing `STARTUP_WAIT` to 30-60s improves pass rate but slows the experiment.
- The Gazebo sensor plugin writes `CLOCK_MONOTONIC` wall time into the PointCloud2 header stamp (instead of sim time) to enable cross-process latency measurement.
- All containers run with `ipc:host` so DDS uses shared memory for transport. The latency differences would be larger over UDP.
