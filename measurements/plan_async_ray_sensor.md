# Plan: Async Ray Sensor Plugin for Gazebo

## Problem

Gazebo Classic's `libgazebo_ros_ray_sensor.so` runs ray-casting synchronously on the physics thread. When ray count is high (20K+), it freezes physics for 111-505 ms wall time, causing the car to stop-start. This makes it impossible to study communication overhead in isolation — the physics freeze hides the communication latency.

## Goal

Create a custom Gazebo sensor plugin that runs ray-casting in a **separate thread**, so physics never freezes. The car continues moving while ray-casting computes in the background. When ray-casting finishes, it publishes the scan (which may be 1-2 physics steps stale). This creates a true asynchronous simulation where communication overhead directly maps to sim time.

## Architecture

```
CURRENT (synchronous):
  Physics thread:  [run] [FREEZE: ray-cast 111ms wall] [run] [FREEZE] ...
  
PROPOSED (asynchronous):
  Physics thread:  [run continuously, never freezes] ...
  Ray-cast thread: [cast] [publish] [wait] [cast] [publish] [wait] ...
```

## Prerequisites

The following must be added to the `auna_gazebo` package:

### package.xml — add dependency
```xml
<depend>gazebo_dev</depend>
```
**File:** `packages/src/auna_gazebo/package.xml`

### CMakeLists.txt — add plugin build
```cmake
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(sensor_msgs REQUIRED)

# Build the async ray sensor plugin
add_library(async_ray_sensor_plugin SHARED
  src/async_ray_sensor_plugin.cpp
)
target_include_directories(async_ray_sensor_plugin PUBLIC
  ${GAZEBO_INCLUDE_DIRS}
)
target_link_libraries(async_ray_sensor_plugin
  ${GAZEBO_LIBRARIES}
)
ament_target_dependencies(async_ray_sensor_plugin
  gazebo_dev
  gazebo_ros
  rclcpp
  sensor_msgs
)

# Install plugin .so
install(TARGETS async_ray_sensor_plugin
  LIBRARY DESTINATION lib
)
```
**File:** `packages/src/auna_gazebo/CMakeLists.txt`

## Plugin Implementation

### File: `packages/src/auna_gazebo/src/async_ray_sensor_plugin.cpp`

The plugin should:

1. **Attach to the existing ray sensor** — not replace the sensor, but override how it publishes
2. **On Load**: 
   - Get a reference to the parent `gazebo::sensors::RaySensor`
   - Create a ROS2 node and LaserScan publisher
   - Start a background thread for ray-casting
3. **Background thread loop**:
   - Wait until the configured update period has elapsed (sim time)
   - Lock the ray sensor's data, trigger a ray update (`sensor->Update(true)`)
   - Copy the ray data into a `sensor_msgs::msg::LaserScan` message
   - Publish the message
   - The physics thread is NOT blocked during any of this
4. **Key design decisions**:
   - The ray sensor's `Update()` does need brief access to the world's collision geometry. This will briefly lock the physics, but much shorter than the full ray-cast because we can pre-compute ray origins/directions and only lock for the actual intersection queries.
   - Alternative: snapshot the world state (relevant collision shapes) and ray-cast against the snapshot in the background thread, with zero physics lock time.

### Approach A: Use Gazebo's built-in sensor with deferred update (simpler)

```cpp
#include <gazebo/gazebo.hh>
#include <gazebo/sensors/sensors.hh>
#include <gazebo/common/common.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <thread>
#include <atomic>
#include <mutex>

namespace gazebo
{
class AsyncRaySensorPlugin : public SensorPlugin
{
public:
  void Load(sensors::SensorPtr sensor, sdf::ElementPtr sdf) override
  {
    // Get the parent ray sensor
    ray_sensor_ = std::dynamic_pointer_cast<sensors::RaySensor>(sensor);
    if (!ray_sensor_) {
      gzerr << "AsyncRaySensorPlugin requires a RaySensor parent.\n";
      return;
    }

    // Disable the sensor's built-in update (we control it)
    ray_sensor_->SetActive(false);

    // Parse update rate from SDF
    double update_rate = 10.0;
    if (sdf->HasElement("update_rate")) {
      update_rate = sdf->Get<double>("update_rate");
    }
    update_period_ns_ = static_cast<int64_t>(1e9 / update_rate);

    // Parse ROS topic name
    std::string topic = "scan";
    if (sdf->HasElement("ros")) {
      auto ros_elem = sdf->GetElement("ros");
      if (ros_elem->HasElement("remapping")) {
        // Parse remapping like "~/out:=scan"
        std::string remap = ros_elem->Get<std::string>("remapping");
        auto pos = remap.find(":=");
        if (pos != std::string::npos) {
          topic = remap.substr(pos + 2);
        }
      }
    }

    // Create ROS2 node and publisher
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    ros_node_ = std::make_shared<rclcpp::Node>("async_ray_sensor");
    scan_pub_ = ros_node_->create_publisher<sensor_msgs::msg::LaserScan>(
        topic, rclcpp::SensorDataQoS());

    // Pre-fill static fields of LaserScan message
    scan_msg_.header.frame_id = ray_sensor_->ParentName();  // or from SDF
    scan_msg_.angle_min = ray_sensor_->AngleMin().Radian();
    scan_msg_.angle_max = ray_sensor_->AngleMax().Radian();
    scan_msg_.angle_increment = 
        (scan_msg_.angle_max - scan_msg_.angle_min) / ray_sensor_->RayCount();
    scan_msg_.range_min = ray_sensor_->RangeMin();
    scan_msg_.range_max = ray_sensor_->RangeMax();
    scan_msg_.ranges.resize(ray_sensor_->RayCount());
    scan_msg_.intensities.resize(ray_sensor_->RayCount());

    // Start background thread
    running_ = true;
    ray_thread_ = std::thread(&AsyncRaySensorPlugin::RaycastLoop, this);

    gzmsg << "AsyncRaySensorPlugin loaded. Update rate: " 
          << update_rate << " Hz, topic: " << topic << "\n";
  }

  ~AsyncRaySensorPlugin() override
  {
    running_ = false;
    if (ray_thread_.joinable()) {
      ray_thread_.join();
    }
  }

private:
  void RaycastLoop()
  {
    while (running_) {
      // Wait for update period (wall time — this thread runs independently)
      std::this_thread::sleep_for(
          std::chrono::nanoseconds(update_period_ns_));

      // Trigger ray sensor update (this does the actual ray-casting)
      // This will briefly access the physics world but does NOT block
      // the physics thread for the entire duration — only for the
      // collision query portion.
      ray_sensor_->SetActive(true);
      ray_sensor_->Update(true);
      ray_sensor_->SetActive(false);

      // Copy results into ROS message
      {
        std::lock_guard<std::mutex> lock(msg_mutex_);
        for (unsigned int i = 0; i < ray_sensor_->RayCount(); ++i) {
          scan_msg_.ranges[i] = ray_sensor_->GetRange(i);
          scan_msg_.intensities[i] = ray_sensor_->GetRetro(i);
        }
        // Use current sim time for the stamp
        auto sim_time = ray_sensor_->LastMeasurementTime();
        scan_msg_.header.stamp.sec = sim_time.sec;
        scan_msg_.header.stamp.nanosec = sim_time.nsec;
      }

      // Publish
      scan_pub_->publish(scan_msg_);
    }
  }

  sensors::RaySensorPtr ray_sensor_;
  std::shared_ptr<rclcpp::Node> ros_node_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  sensor_msgs::msg::LaserScan scan_msg_;
  std::mutex msg_mutex_;

  std::thread ray_thread_;
  std::atomic<bool> running_{false};
  int64_t update_period_ns_;
};

GZ_REGISTER_SENSOR_PLUGIN(AsyncRaySensorPlugin)
}
```

### Approach B: Full async with world snapshot (harder but zero physics lock)

Instead of calling `ray_sensor_->Update(true)` (which still briefly locks the world), take a snapshot of relevant collision geometry and ray-cast against the snapshot:

1. On each update cycle, copy the collision mesh state from the physics world (brief lock)
2. Release the lock
3. Perform ray-casting against the snapshot in the background (no lock, physics continues)
4. Publish results

This is significantly more complex (need to implement custom ray-collision intersection) and may not be necessary if Approach A's brief lock is short enough.

### Recommendation: Start with Approach A

Approach A is simpler and may be sufficient. The `ray_sensor_->Update(true)` call does lock the world briefly, but the lock time might be shorter than the full synchronous approach because:
- The physics thread can continue between individual ray queries
- Gazebo's internal sensor manager won't block the physics main loop waiting for completion

**If Approach A still shows significant physics blocking**, then move to Approach B.

## URDF Changes

Replace the standard plugin with the custom one:

**File:** `packages/src/auna_gazebo/models/race_car/model.urdf` (lines 486-491)

```xml
<!-- BEFORE (synchronous): -->
<plugin name="laser" filename="libgazebo_ros_ray_sensor.so">
  <ros>
    <remapping>~/out:=scan</remapping>
  </ros>
  <output_type>sensor_msgs/LaserScan</output_type>
</plugin>

<!-- AFTER (asynchronous): -->
<plugin name="laser" filename="libasync_ray_sensor_plugin.so">
  <update_rate>20</update_rate>
  <ros>
    <remapping>~/out:=scan</remapping>
  </ros>
</plugin>
```

Note: The `<update_rate>` inside the `<sensor>` tag should be set to 0 (disable built-in updates) since the plugin manages its own timing:

```xml
<update_rate>0</update_rate>  <!-- disable built-in sync updates -->
<plugin name="laser" filename="libasync_ray_sensor_plugin.so">
  <update_rate>20</update_rate>  <!-- plugin manages its own async rate -->
  ...
</plugin>
```

## Docker Build Considerations

The `gazebo_dev` package needs to be available at build time. Check that the Dockerfile installs it. If not, add to the `dependency-stage` in `dockerfiles/auna.dockerfile`:

```bash
sudo apt-get install -y ros-humble-gazebo-dev
```

Or it should be pulled in automatically via `rosdep install` from the updated `package.xml`.

## Verification Plan

1. **Build the plugin**: `colcon build --packages-select auna_gazebo`
2. **Launch with 20K rays**: Check that physics no longer freezes:
   ```bash
   docker exec gazebo gz stats -d 5 -p
   ```
   RTF should be much higher than 0.56 (the synchronous 20K value).
3. **Verify scan data**: 
   ```bash
   ros2 topic hz /robot1/scan  # should be ~20 Hz wall clock
   ros2 topic bw /robot1/scan  # should be ~3.2 MB/s (160KB × 20)
   ```
4. **Measure physics step gaps**: Use the `measure_stall.py` script. There should be no >100ms wall stalls.
5. **Measure scan staleness**: Compare `scan.header.stamp` (sim time when rays were cast) with current sim time when wallfollowing receives it. The difference = ray-casting duration + communication latency, both in sim time.
6. **Run wallfollowing**: Verify the car drives smoothly at 20K rays without stop-start behavior.

## Caveats and Risks

1. **Thread safety**: `ray_sensor_->Update(true)` may still briefly lock the physics world. If this causes micro-stutters, Approach B is needed.

2. **Data staleness**: The published scan reflects the world state at the moment ray-casting started, not when it finished. At high speeds, the car may have moved significantly during ray-casting. This is the expected behavior of an async sensor — it's the same tradeoff real LIDARs make (data from the start of the rotation is stale by the time the rotation completes).

3. **Gazebo Classic limitations**: Gazebo Classic's sensor architecture wasn't designed for async plugins. The `RaySensor::Update()` method may have internal assumptions about being called from the main thread. Testing is needed.

4. **ROS2 node lifecycle**: Creating a `rclcpp::Node` inside a Gazebo plugin requires care with initialization/shutdown. The plugin should check `rclcpp::ok()` and handle cleanup properly.

5. **Namespace handling**: The current setup uses robot namespaces (e.g., `/robot1/scan`). The async plugin needs to respect the same namespace. This may require reading the namespace from SDF or the parent model.

## Files to Create/Modify

| File | Action |
|------|--------|
| `packages/src/auna_gazebo/src/async_ray_sensor_plugin.cpp` | **Create** — the plugin implementation |
| `packages/src/auna_gazebo/CMakeLists.txt` | **Modify** — add plugin build target |
| `packages/src/auna_gazebo/package.xml` | **Modify** — add `gazebo_dev` dependency |
| `packages/src/auna_gazebo/models/race_car/model.urdf` | **Modify** — switch to async plugin |

## Alternative: Simpler "Delay Injection" Approach

If the async plugin proves too complex or unreliable, the simpler alternative remains:
1. Keep the synchronous sensor with 1080 rays (RTF ≈ 1.0, no freezing)
2. Inject artificial sim-time delays in the wallfollowing node
3. This achieves the same experimental goal (measuring effect of communication delay on control) without modifying Gazebo internals

This is the fallback if the async plugin approach encounters Gazebo Classic threading issues.
