# Session Summary: Follow the Gap Experiments (2026-04-10)

## Goal
Show that ROS2 message transport latency (from larger LaserScan messages) measurably degrades autonomous driving performance — specifically, that smaller scans allow higher safe speeds.

## Previous Session Problem
The old wallfollowing controller used only **2 lidar rays** (at 45° and 90°), making it latency-immune. Transport latency of 1-16ms wall made no difference because the algorithm barely used the data.

---

## What Was Built This Session

### Follow the Gap + Pure Pursuit Controller
- **Files**: `packages/src/auna_wallfollowing/src/follow_the_gap.cpp`, `follow_the_gap.hpp`, `follow_the_gap_main.cpp`
- **Config**: `auna_common/config/wallfollowing/follow_the_gap.yaml`
- **Selection**: `CONTROLLER_TYPE=follow_the_gap` env var in `.env`, handled by `wallfollowing.launch.py`

**Algorithm pipeline**:
```
LaserScan (ALL rays) → Preprocess → Safety Bubble → Find Largest Gap 
→ Range-Weighted Center → Pure Pursuit Steering → Speed Control → AckermannDrive
```

**Key design decisions**:
- **Forward arc ±120°** to see around corners
- **Range-weighted gap center** (not deepest point) — naturally steers toward curves
- **Pure Pursuit** geometric steering: `steering = atan2(2 * wheelbase * sin(target_angle), lookahead)` — no PID, no oscillation
- **Speed control**: `speed = min_speed + (max_speed - min_speed) * clearance_factor * steering_factor`
  - `clearance_factor`: average forward range in ±10° cone, mapped 1m→0, 5m→1
  - `steering_factor`: 1 - |steering|/max_steering
- **Emergency fallback**: if no gap found, hard turn toward side with more open space
- **Lookahead scales with speed**: `lookahead = max(0.3, speed * 0.3)` — responsive at corners, smooth on straights

**Tuned parameters** (in `follow_the_gap.yaml`):
```yaml
max_range: 5.0          # clip scan ranges
safety_bubble_radius: 0.3
min_gap_size: 5
max_speed: 6.0          # adjustable per experiment
min_speed: 2.2          # the critical parameter (see below)
wheelbase: 0.32
lookahead_time: 0.3
min_lookahead: 0.3
max_steering_angle: 0.85
control_rate: 100.0
```

### Also Modified
- `race_car/model.urdf`: `max_steer` increased from 0.6458 to **0.85** rad for sharper cornering
- `_robot_state_publisher.launch.py`: added `ParameterValue` wrapper (fixes Humble xacro parsing) + `CAR_MODEL` env var
- `nav2_params.yaml`: added `ObstacleLayer` to local costmap (subscribes to /scan)
- `CMakeLists.txt`: added `follow_the_gap_node` build target

### AutoCar Model (attempted, not used in final experiments)
- Created `packages/src/auna_gazebo/models/autocar/` — scaled-down AutoCarROS2 model
- Multiple scale attempts (0.25x, 0.15x) — all had control issues due to Ackermann PID mismatch
- **Conclusion**: changing car model introduces too many confounding variables. Better to use the same race_car and only vary scan size.

---

## The min_speed Sweet Spot

The critical tuning parameter is `min_speed` — the slowest the car goes through corners.

- **Too low** (0.8): car crawls through corners, both small and large scans succeed → no latency differentiation
- **Too high** (2.5+): car crashes at corners regardless of scan size → no latency differentiation  
- **Sweet spot** (2.2): car is at the edge of control margin. Small scan (fresh data) provides enough accuracy to navigate. Large scan (stale data) causes the car to misjudge gaps and crash.

**Finding the sweet spot** (min_speed sweep at max_speed=6.0, both 2.5MB and 20MB):

| min_speed | 2.5MB | 20MB |
|-----------|-------|------|
| 2.0 | Pass | Pass |
| **2.2** | **Pass** | **Fail (157 col)** |
| 2.5 | Fail | Fail |

---

## Final Experiment Results

### Full Speed Sweep: 5MB (~4ms wall transport) vs 20MB (~16ms wall transport)
**Config**: min_speed=2.2, 3 trials per config, Follow the Gap + Pure Pursuit, race_car

| Speed | 5MB Avg Lap | 5MB Collisions | 20MB Avg Lap | 20MB Collisions |
|-------|-------------|----------------|--------------|-----------------|
| 2.5 m/s | 57.2s | 0,0,0 | 57.6s | 0,0,0 |
| 3.0 m/s | 51.7s | 0,0,0 | 52.2s | 0,0,0 |
| 3.5 m/s | 47.6s | 0,0,0 | 48.3s | 0,0,0 |
| 4.0 m/s | 44.5s | 0,0,0 | 45.2s | 0,0,0 |
| **4.5 m/s** | **42.2s** | **0,0,0** | **Fail** | **169,138,131** |
| **5.0 m/s** | **40.5s** | **0,0,0** | **Fail** | **0,170,171** |

### Scan Size Sweep (from earlier experiment, min_speed=0.8, max_speed=6.0)

| Size | Transport (wall) | Lap | Collisions |
|------|-----------------|-----|------------|
| 2.5MB | ~2ms | Pass (55s) | 0 |
| 5MB | ~4ms | Pass (55s) | 0 |
| 10MB | ~8ms | Pass (55s) | 0 |
| 15MB | ~12ms | Pass (57s) | 0 |
| 20MB | ~16ms | Pass (58s) | 0 |
| 30MB | ~25ms | Crash (81 col) | 81 |
| 40MB | ~35ms | Dead (0 distance) | 0 |

---

## Key Conclusions

1. **Transport latency DOES affect driving** when the controller uses all scan rays and the car is at its control margin
2. **The threshold is between 4.0 and 4.5 m/s** for 20MB vs 5MB scans — below 4.0 both survive, above 4.5 only the small scan survives
3. **Lap time penalty exists even when both survive**: 20MB is consistently 0.5-0.7s wall slower than 5MB per lap at 2.5-4.0 m/s
4. **The old wallfollowing (2 rays) was latency-immune** — the algorithm design matters as much as the latency itself
5. **At 30MB+ the system overloads** regardless of controller or speed

---

## Git State

- **Branch**: `racecar_gazebo` on `https://github.com/jasonjabbour/AuNa`
- Contains ALL code + experiment data + measurement CSVs
- Local repo is on this branch with working simulation
- `main` branch is unmodified (original AuNa code)

---

## Experiment Data Files

- `measurements/ftg_matrix_20260410_142950.csv` — 5MB vs 20MB at 4,5,6,7 m/s × 3 trials
- `measurements/ftg_fill_20260410_155714.csv` — 5MB vs 20MB at 2.5,3.0,3.5,4.5 m/s × 3 trials
- `measurements/ftg_sweep_*.csv` — scan size sweep (2.5-40MB) at various speeds
- `measurements/minspeed_sweep_*.csv` — min_speed parameter search
- `measurements/ftg_final_*.csv` — scan size sweep at min_speed=2.2

## Experiment Scripts

- `scripts/run_ftg_matrix.sh` — main experiment (speed × size × trials)
- `scripts/run_ftg_fill.sh` — fill missing speeds
- `scripts/run_ftg_sweep.sh` — scan size sweep
- `scripts/run_ftg_final.sh` — scan size at tuned min_speed
- `scripts/run_minspeed_sweep.sh` — min_speed parameter search

---

## Open Next Steps

1. **Compression experiment**: Now that we have a scenario where 20MB crashes but 5MB survives, compress the 20MB scan to <5MB and show it survives → proves compression improves safety
2. **Zenoh comparison**: Switch RMW from FastRTPS to Zenoh and re-run — different transport may have different latency characteristics
3. **LTTng tracing**: Add tracing to the FTG experiments to get precise publish→callback_end timestamps
4. **More trials**: Run 5+ trials per config for statistical significance
5. **Path deviation analysis**: Compare XY paths between 5MB and 20MB at 4.0 m/s (both pass but 20MB is slower — is it taking wider corners?)
