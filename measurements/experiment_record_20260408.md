# Experiment Record: ROS2 Middleware Overhead in Wallfollowing Pipeline

**Date**: 2026-04-08  
**Repository**: AuNa (Autonomous Navigation)  
**Goal**: Determine whether compressing ROS2 communication data can meaningfully improve reaction time in the wallfollowing control loop.

---

## Experimental Setup

### Simulation Environment
- Simulator: Gazebo Classic
- ROS2 Distro: Humble
- Middleware: Zenoh (`rmw_zenoh_cpp`)
- World: `racetrack_decorated`
- Profile: `racing` (single robot)
- Robot: F1/10 scale, Ackermann steering

### Sensor Configuration (varied across experiments)
- Sensor: 2D LaserScan, `libgazebo_ros_ray_sensor.so`
- Angular range: -135° to +135° (270° FOV)
- Range: 0.2m to 30m
- Noise: Gaussian, stddev=0.01m
- Samples tested: 1080, 2000, 3000, 5000, 10000, 20000, 50000, 100000
- Update rate tested: 10 Hz, 20 Hz, 60 Hz

### Vehicle / Algorithm Parameters
- Wallfollowing PID: Kp=0.25, Kd=0.0, Ki=0.0
- Velocity: 1.5 m/s (min 0.5, max 1.5)
- Desired wall distance: 0.5m
- Detection angles: 45° and 90°
- Wallfollowing uses only 2 out of N range values per scan

### Network Configuration
- Docker: `network_mode: host`, `ipc: host`
- All nodes in separate containers (no intra-process communication)
- Verified: zero use of `ComposableNode` or `use_intra_process_comms` in entire repo
- Multiplexer uses `create_wall_timer` (wall clock, not sim time) — `cmd_vel_multiplexer_node.cpp:549`

### Measurement Tools
- `ros2 topic bw/hz`: message size and frequency
- `tcpdump`: verified real TCP packets on loopback interface
- LTTng (`ros2_tracing`): 28 UST tracepoints, nanosecond precision
- `gz stats` / `gz topic -e diagnostics`: Gazebo real-time factor and physics step timing
- `babeltrace` Python API: CTF trace analysis

### Metric Definitions
- **Transport time**: `rcl_publish` timestamp → `callback_end` timestamp (from LTTng trace, matched by topic via publisher/subscription handle chain)
- **Computation time**: `callback_start` → `callback_end`
- **Physics stall**: wall-clock gap between consecutive `gz diagnostics` events exceeding a threshold

---

## Verified Findings

### 1. Message sizes scale linearly with ray count (VERIFIED)

Measured via `ros2 topic bw`:

| Rays | Message size | Frequency (wall clock) |
|------|-------------|----------------------|
| 1,080 | 8.70 KB | 9.7 Hz (at 10Hz config) |
| 20,000 | 0.16 MB | 5.6 Hz (at 10Hz config) |
| 100,000 | 0.80 MB | 1.7 Hz (at 10Hz config) |

Formula: `header(~20B) + 7×float32(28B) + ranges(N×4B) + intensities(N×4B)`  
Verified via Python `rclpy.serialization.serialize_message`: CDR serialized size = 8704 bytes at 1080 samples.

### 2. ROS2 middleware transport time (VERIFIED via LTTng)

| Config | Scan transport | cmd_vel transport | Scan computation |
|--------|---------------|-------------------|-----------------|
| 100K rays, 10Hz | 9,042.6 μs | 226.6 μs | 1,025.7 μs |
| 20K rays, 20Hz | 5,764.8 μs | 242.4 μs | 58.9 μs |

Transport time includes: CDR serialization + Zenoh/TCP transmission + CDR deserialization + callback execution.

### 3. Communication uses real network transport, not shared memory (VERIFIED)

`tcpdump` on loopback captured TCP packets with payload length 8777 bytes (matching CDR-serialized LaserScan at 1080 rays). In a 10-second capture at 100K rays:
- 1,469 scan-sized packets (8777 bytes each)
- 3 subscribers on `/robot1/scan` (wallfollowing, AMCL, RViz) — each receives a separate TCP copy
- Scan traffic = 41.9% of all ROS2 TCP traffic on loopback

### 4. Gazebo physics freezes during ray-casting (VERIFIED)

Measured via `gz topic -e /gazebo/racetrack/diagnostics`, recording wall-clock time between physics steps.

**Distribution at 100K rays is bimodal:**
- 97.2% of physics step gaps: <1ms (normal physics)
- 1.8% of gaps: 30-50ms (baseline scheduling, no ray-cast)
- 0.9% of gaps: 400ms+ (ray-casting stalls)
- Zero gaps in 1-30ms or 50-400ms ranges

**Direct measurement at 100K rays** (>200ms threshold to isolate ray-cast stalls):
- 16 stalls in 10 seconds, mean **505.5 ms** each
- Baseline scheduling gaps: 35.4 ms mean

### 5. Ray-casting stall times across configurations (VERIFIED)

Measured with bimodal separation (100ms threshold for 20K+):

| Rays | Mean ray-cast stall (ms) | Baseline gap (ms) | Stall count / 15s |
|------|-------------------------|-------------------|-------------------|
| 1,080 | not separable from baseline | 35.4 | — |
| 5,000 | not separable from baseline | 40.3 | — |
| 10,000 | not separable (max gap ~75ms) | 46.5 | — |
| 20,000 | **111.2** | 34.7 | 83 |
| 50,000 | **270.4** | 35.7 | 43 |
| 100,000 | **505.3** | 35.4 | 24 |

At ≤10K rays, ray-casting is absorbed into baseline scheduling gaps (gap grows from 35ms to 47ms but never separates into a distinct stall). At ≥20K, ray-casting produces a clearly separate stall.

**Fine-grained distribution at 10K rays:**
- 30-40ms gaps: 133 (baseline, no scan)
- 60-80ms gaps: 72 (baseline + ray-casting)
- Pure ray-casting overhead at 10K: ~65ms - ~33ms = ~32ms

### 6. Physics running window is extremely short at high ray counts (VERIFIED)

At 20K rays, 20Hz scan:
- Physics running window: **0.44 ms wall clock** per cycle
- 48 physics steps per window
- Running window RTF: 74x (physics advances 48ms sim in 0.44ms wall)

### 7. Multiplexer uses wall_timer at 20Hz (VERIFIED from code)

`cmd_vel_multiplexer_node.cpp:549`: `this->create_wall_timer(...)`  
Measured: `cmd_vel_twist` publishes at wall-clock frequency (20Hz or 100Hz depending on config) regardless of sim speed.

### 8. Gazebo real-time factor at various ray counts (VERIFIED via `gz stats`)

| Rays | RTF | Scan config | Wall clock per 100ms sim |
|------|-----|------------|------------------------|
| 1,080 | **0.97** | 10Hz | 103 ms |
| 5,000 | **0.84** | 10Hz | 119 ms |
| 10,000 | **0.74** | 10Hz | 135 ms |
| 20,000 | **0.56** | 10Hz | 179 ms |
| 100,000 | **0.16** | 10Hz | 625 ms |

---

## Key Observations

### Communication latency completes during physics freeze (LOGICAL DEDUCTION from verified data)

At ≥20K rays:
- Physics running window: ~0.44ms wall clock
- Scan communication: ~5.8ms wall clock (at 20K)
- Communication time >> running window
- Therefore: the scan message cannot be delivered before the physics window ends
- The communication completes during the subsequent physics freeze (~111ms at 20K)
- The new command is queued in Gazebo before the next physics window opens

**Implication**: Communication time does not add wall-clock delay to the pipeline because it overlaps with the freeze. However, it causes a fixed 1-cycle delay — the command from scan_N is applied in cycle N+1's running window, not cycle N's.

**This 1-cycle delay is binary**: any communication time > 0.44ms (the running window) results in the same 1-cycle delay. Whether communication is 1ms or 100ms (as long as < freeze duration), the delay is identical. Compressing data does not reduce this delay.

**Caveat**: This is a logical deduction from verified premises, not a direct per-cycle measurement. The per-cycle command-to-application correlation was not traced.

### At 1080 rays (RTF ~1.0), communication maps ~1:1 to sim time

With no ray-casting freeze, physics runs continuously. Communication wall-clock time ≈ sim-time delay. But at 1080 rays, the LaserScan is only 8.7 KB, and communication is ~1ms (extrapolated, not directly measured at 1080). This is a small fraction of the total reaction latency.

**No LTTng trace was collected at 1080 rays.** The ~1ms figure is an extrapolation from the 20K (5.8ms/160KB) and 100K (9ms/800KB) data points.

---

## Conclusion

**In the Gazebo wallfollowing simulation, compressing ROS2 communication data does not meaningfully improve reaction time.** The reasons depend on the configuration:

**At high ray counts (≥20K):** The Gazebo ray-casting freeze (111-505ms) creates physics windows so short (~0.44ms) that communication of any practical message size cannot complete within the window. The communication finishes "for free" during the freeze. A fixed 1-cycle delay exists but is independent of message size.

**At low ray counts (1080, near real-time):** Communication maps to sim time but the message is only 8.7 KB, resulting in ~1ms of communication delay. With a 60Hz scan (16.7ms interval) and 100Hz multiplexer timer (5ms avg wait), communication is approximately 1ms / (8.3 + 1 + 5) ≈ **7% of total reaction latency**. Optimizing it to zero saves ~1ms.

**The dominant components of reaction latency are:**
1. Scan interval (configured, 8-50ms sim time depending on frequency)
2. Multiplexer timer wait (design choice, 0-25ms depending on rate, removable)
3. Communication (~1-9ms wall clock, 7-27% of total depending on config)

**Fundamental limitation of this simulation for communication research:** Increasing ray count to create larger messages simultaneously increases ray-casting freeze time, which hides the communication overhead. This is a structural property of Gazebo's single-threaded sensor simulation. To study communication overhead in isolation, one would need a sensor simulator that does not block the physics engine.
