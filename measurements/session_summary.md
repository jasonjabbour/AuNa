# Session Summary: Async Sensor & Latency Experiments

## Goal
Decouple the simulation's decision-making loop from physics so that communication overhead (message size → transport latency) directly affects vehicle control performance. Ultimate aim: show that compressing LaserScan messages improves driving quality.

---

## Key Changes Made

### 1. gpu_ray Sensor (decouples physics from sensing)
- **File**: `packages/src/auna_gazebo/models/race_car/model.urdf`
- Changed `<sensor type="ray">` → `<sensor type="gpu_ray">`
- **Why**: `ray` uses ODE collision engine (holds physics mutex, freezes physics). `gpu_ray` uses GPU/OGRE rendering (no mutex, physics runs continuously at RTF≈0.99).
- **Limit**: GPU framebuffer caps at ~16K samples. Beyond that → SIGSEGV.

### 2. Async Ray Sensor Plugin with Upsampling
- **File**: `packages/src/auna_gazebo/src/async_ray_sensor_plugin.cpp` (new)
- Supports both `ray` and `gpu_ray` sensor types.
- `<output_samples>N</output_samples>` in URDF: linearly interpolates native 16K rays to any target count, producing arbitrarily large LaserScan messages (e.g., 100K samples = 800KB, 1M samples = 8MB).
- Publishes on background thread; uses `ConnectNewLaserFrame` for gpu_ray.
- **Build**: Added to `CMakeLists.txt` and `package.xml` of `auna_gazebo`.

### 3. Fixed-Rate Control Loop (wallfollowing)
- **Files**: `wallfollowing.hpp`, `wallfollowing.cpp`, `wallfollowing_main.cpp`
- Changed from event-driven (compute on scan arrival) to **fixed-rate 100Hz timer**.
- Scan callback just stores latest scan pointer; timer reads it every 10ms.
- Uses `MultiThreadedExecutor` with separate callback groups so scan deserialization doesn't block the control timer.
- New parameter: `control_rate: 100.0` in `wallfollowing.yaml`.
- **Why**: Event-driven loop hides latency (controller is idle between scans). Fixed-rate loop continuously outputs commands using whatever scan is available — stale data from delayed transport directly degrades control.

### 4. Event-Driven Multiplexer
- **File**: `packages/src/auna_control/src/cmd_vel_multiplexer/cmd_vel_multiplexer_node.cpp`
- Added `publishTimerCallback()` call inside all input callbacks (ackermann, twist, twist_regular).
- Eliminates 0-10ms polling delay. Timer remains as safety net.

### 5. Wallfollowing PD Tuning
- **File**: `auna_common/config/wallfollowing/wallfollowing.yaml`
- Kp: 0.25 → 0.6, Kd: 0 → 0.1 (compensates for gpu_ray visual/collision mesh mismatch + real transport latency).
- `control_rate: 100.0` added.
- `lookahead_distance`: 1.0 → 2.0 (for higher speed stability, last change).

### 6. World File Fix
- **File**: `auna_common/worlds/racetrack_decorated.world`
- Added `<visual>` with `walls.dae` to `walls-collision-link` so gpu_ray can see the collision walls (gpu_ray renders visual meshes, not collision meshes).

### 7. DDS Configuration (FastRTPS, UDP-only)
- **File**: `.env` — `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `FASTRTPS_DEFAULT_PROFILES_FILE=...no_shm.xml`
- **File**: `auna_common/config/fastrtps/no_shm.xml` — disables SHM transport, enables UDP only with 4MB buffers. Also disables Data Sharing (`<data_sharing><kind>OFF</kind>`).
- **Note**: FastDDS Data Sharing still creates `/dev/shm/fastrtps_*` segments for discovery. Verified via loopback throughput measurement (629 MB/s) that scan data actually goes through UDP.
- Zenoh config also created (`auna_common/config/zenoh/session_no_shm.json5`) but currently unused.

### 8. Multiplexer Rate
- **File**: `auna_common/config/control/params.yaml` — `publish_rate: 100 → 1000`

### 9. Latency Test Package
- **Files**: `packages/src/latency_test/` — C++ pub/sub nodes that embed `steady_clock` timestamps in LaserScan messages and measure one-way latency.

### 10. Experiment Scripts
- `scripts/measure_lap.py` — Measures lap time, collisions, XY path using `/model_states`.
- `scripts/run_lap_experiment.sh` — Automated sweep: varies message size + speed, records CSV + path files.
- `scripts/plot_lap_paths.py` — Generates grid plot of XY paths from experiment CSV.
- `scripts/run_latency_sweep.sh` — LTTng-based latency sweep across sample counts.
- `scripts/run_laserscan_sweep.sh` — C++ latency bench across sample counts.

---

## Key Measurements

### Pipeline Latency (LTTng, gpu_ray, FastRTPS UDP)
```
Msg Size    Scan Transport (publish → callback_end)
128 KB         5,664 µs
400 KB         5,919 µs
800 KB         8,215 µs
4,000 KB      14,088 µs
10 MB         16,046 µs
20 MB         30,000 µs
50 MB         37,000 µs
100 MB        75,000 µs
```

### C++ LaserScan Latency (two-process bench, FastRTPS UDP)
```
Msg Size    Mean Latency
0.8 KB       0.638 ms
8.7 KB       0.650 ms
40 KB        0.686 ms
128 KB       0.754 ms
400 KB       0.986 ms
800 KB       6.776 ms
```

### Lap Experiments (100Hz fixed-rate controller, Kp=0.6, Kd=0.1)
- **1-3 m/s**: All message sizes (400KB–8MB) complete laps with 0 collisions. Lap times identical across sizes.
- **3.5+ m/s**: Car crashes regardless of message size. Cause: PD controller tuning limit, not latency.
- **50MB+**: Car can't move at any speed. System throughput overload.

---

## Current State of URDF/Config
- Sensor: `gpu_ray`, 1080 native samples
- Plugin: `libasync_ray_sensor_plugin.so` with `<output_samples>1080</output_samples>`
- Speed: `max_velocity: 4.0`, `min_velocity: 1.3`
- Controller: Kp=0.6, Kd=0.1, Ki=0, control_rate=100, lookahead=2.0
- DDS: FastRTPS, UDP-only (no_shm.xml), `ipc: host` enabled

---

## Open Issues / Next Steps

1. **Latency doesn't visibly affect driving at 1-3 m/s** — the ~2-16ms transport difference between small and large messages is negligible for the 100Hz controller at these speeds.

2. **Controller crashes at 3.5+ m/s regardless of message size** — PD gains and lookahead need tuning for higher speeds. Just increased `lookahead_distance` to 2.0; not yet validated.

3. **Proposed next experiment**: Vary sensor `<update_rate>` (20→10→5→2→1 Hz) to find the maximum blind-driving period the car tolerates at a given speed. This directly quantifies the latency budget without needing enormous messages.

4. **Alternative**: Use `tc netem` to add artificial network delay proportional to message size, simulating a bandwidth-limited link where 800KB genuinely takes 10x longer than 80KB.

5. **Compression experiment**: Once a scenario exists where message size measurably degrades performance, compress LaserScan (e.g., delta encoding, LZ4) and show the improvement.

---

## File Inventory (all changes)

### Modified
- `.env`
- `docker-compose.yml`
- `packages/src/auna_gazebo/CMakeLists.txt`
- `packages/src/auna_gazebo/package.xml`
- `packages/src/auna_gazebo/models/race_car/model.urdf`
- `packages/src/auna_wallfollowing/include/auna_wallfollowing/wallfollowing.hpp`
- `packages/src/auna_wallfollowing/src/wallfollowing.cpp`
- `packages/src/auna_wallfollowing/src/wallfollowing_main.cpp`
- `packages/src/auna_control/src/cmd_vel_multiplexer/cmd_vel_multiplexer_node.cpp`
- `auna_common/config/wallfollowing/wallfollowing.yaml`
- `auna_common/config/control/params.yaml`
- `auna_common/worlds/racetrack_decorated.world`

### New
- `packages/src/auna_gazebo/src/async_ray_sensor_plugin.cpp`
- `packages/src/latency_test/` (CMakeLists, package.xml, latency_pub.cpp, latency_sub.cpp)
- `auna_common/config/fastrtps/no_shm.xml`
- `auna_common/config/zenoh/session_no_shm.json5`
- `scripts/measure_lap.py`
- `scripts/run_lap_experiment.sh`
- `scripts/plot_lap_paths.py`
- `scripts/run_latency_sweep.sh`
- `scripts/run_laserscan_sweep.sh`
- `scripts/latency_pub.py`, `scripts/latency_sub.py`, `scripts/latency_test.py`
- `measurements/lap_experiment_*.csv`, `measurements/laserscan_latency*.csv`, `measurements/latency_sweep_*.csv`
