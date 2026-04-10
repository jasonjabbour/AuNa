# CLAUDE.md

## Global Rules

- Claude 的所有输出应使用中文。
- When discussing time values, always explicitly specify whether it is **wall time** (real/monotonic clock) or **sim time** (simulation clock). Never state a time value without this qualifier. Example: "5.8 ms wall" or "33 ms sim", never just "5.8 ms".

## Experiment Recording Requirements

Every experiment run must save a detailed record of all experimental parameters. The record should include, at minimum:

### Simulation Environment
- Simulator name and version
- ROS2 distro and middleware (DDS implementation)
- World/scene name
- Scenario profile used
- Robot model description

### Sensor Configuration
- Sensor type, samples/resolution, angular range, min/max range
- Noise model and parameters
- Update rate (configured vs actual achieved)
- Output message type and serialized message size

### Vehicle / Algorithm Parameters
- All controller parameters (PID gains, velocity settings, thresholds)
- Algorithm-specific settings (e.g., desired wall distance, detection angles, lookahead)
- Actuator limits (max speed, max steering angle, wheelbase)

### Network / Communication Configuration
- Docker network mode (host, bridge, etc.)
- IPC mode
- Transport protocol (DDS, Zenoh, etc.) and whether it uses TCP/UDP/shared memory
- Whether intra-process communication is enabled or disabled
- Command multiplexer publish rate

### Tracing / Measurement Configuration
- Trace duration
- Tracing tool and version
- Events/tracepoints captured
- Warmup period before data collection
- Total events or samples captured
- Definition of each metric being measured (e.g., "transport time = rclcpp_publish → callback_end")

### Output
- Save all experiment parameters to `measurements/experiment_record_<YYYYMMDD_HHMMSS>.md` (Markdown format with tables)
- Save experiment data/results (CSV, traces, etc.) in the same `measurements/` directory
- Include the timestamp of when the experiment was run at the top of the record file
- Each experiment run creates a new record file — never overwrite previous records
