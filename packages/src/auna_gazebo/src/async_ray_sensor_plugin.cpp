// Copyright 2025 Harun Teper
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <gazebo/gazebo.hh>
#include <gazebo/sensors/sensors.hh>
#include <gazebo/common/common.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <cmath>
#include <functional>

namespace gazebo
{
/// \brief Gazebo sensor plugin that publishes LaserScan with optional
/// upsampling.  Supports both ray and gpu_ray sensor types.
/// When <output_samples> exceeds the native ray count, the plugin
/// linearly interpolates the range/intensity arrays to produce a
/// bigger message — useful for studying transport latency vs size.
class AsyncRaySensorPlugin : public SensorPlugin
{
public:
  void Load(sensors::SensorPtr sensor, sdf::ElementPtr sdf) override
  {
    // Try GpuRaySensor first, then RaySensor
    gpu_sensor_ = std::dynamic_pointer_cast<sensors::GpuRaySensor>(sensor);
    if (!gpu_sensor_) {
      ray_sensor_ = std::dynamic_pointer_cast<sensors::RaySensor>(sensor);
    }
    if (!gpu_sensor_ && !ray_sensor_) {
      gzerr << "AsyncRaySensorPlugin requires a RaySensor or "
            << "GpuRaySensor parent.\n";
      return;
    }

    sdf_ = sdf;
    output_samples_ = 0;
    if (sdf->HasElement("output_samples")) {
      output_samples_ = sdf->Get<int>("output_samples");
    }

    // Connect to the appropriate update event
    if (gpu_sensor_) {
      gpu_update_connection_ = gpu_sensor_->ConnectNewLaserFrame(
          std::bind(&AsyncRaySensorPlugin::OnGpuFrame, this,
                    std::placeholders::_1, std::placeholders::_2,
                    std::placeholders::_3, std::placeholders::_4,
                    std::placeholders::_5));
      gpu_sensor_->SetActive(true);
      gzmsg << "AsyncRaySensorPlugin: attached to GpuRaySensor.\n";
    } else {
      ray_update_connection_ = ray_sensor_->ConnectUpdated(
          std::bind(&AsyncRaySensorPlugin::OnRayUpdate, this));
      ray_sensor_->SetActive(true);
      gzmsg << "AsyncRaySensorPlugin: attached to RaySensor.\n";
    }
  }

  ~AsyncRaySensorPlugin() override
  {
    publish_running_ = false;
    publish_cv_.notify_all();
    if (publish_thread_.joinable()) {
      publish_thread_.join();
    }
  }

private:
  // ---- linear interpolation: resample src (N) to dst (M) ----------------
  static void Interpolate(
    const std::vector<float> & src, std::vector<float> & dst)
  {
    int N = static_cast<int>(src.size());
    int M = static_cast<int>(dst.size());
    if (N == 0 || M == 0) {return;}
    if (N == M) { dst = src; return; }
    for (int j = 0; j < M; ++j) {
      float t = static_cast<float>(j) * (N - 1) / (M - 1);
      int lo = static_cast<int>(t);
      int hi = std::min(lo + 1, N - 1);
      float frac = t - lo;
      dst[j] = src[lo] * (1.0f - frac) + src[hi] * frac;
    }
  }

  // ---- get sensor properties (works for both types) ---------------------
  int GetRayCount() const
  {
    return gpu_sensor_ ? gpu_sensor_->RayCount() : ray_sensor_->RayCount();
  }
  double GetAngleMin() const
  {
    return gpu_sensor_ ? gpu_sensor_->AngleMin().Radian()
                       : ray_sensor_->AngleMin().Radian();
  }
  double GetAngleMax() const
  {
    return gpu_sensor_ ? gpu_sensor_->AngleMax().Radian()
                       : ray_sensor_->AngleMax().Radian();
  }
  double GetRangeMin() const
  {
    return gpu_sensor_ ? gpu_sensor_->RangeMin() : ray_sensor_->RangeMin();
  }
  double GetRangeMax() const
  {
    return gpu_sensor_ ? gpu_sensor_->RangeMax() : ray_sensor_->RangeMax();
  }
  double GetUpdateRate() const
  {
    return gpu_sensor_ ? gpu_sensor_->UpdateRate()
                       : ray_sensor_->UpdateRate();
  }
  common::Time GetLastMeasurementTime() const
  {
    return gpu_sensor_ ? gpu_sensor_->LastMeasurementTime()
                       : ray_sensor_->LastMeasurementTime();
  }

  // ---- one-time deferred init -------------------------------------------
  void InitRos()
  {
    std::string frame_id = "laser";
    if (sdf_->HasElement("frame_name")) {
      frame_id = sdf_->Get<std::string>("frame_name");
    }

    std::string topic = "scan";
    if (sdf_->HasElement("ros")) {
      auto ros_elem = sdf_->GetElement("ros");
      if (ros_elem->HasElement("remapping")) {
        std::string remap = ros_elem->Get<std::string>("remapping");
        auto pos = remap.find(":=");
        if (pos != std::string::npos) {
          topic = remap.substr(pos + 2);
        }
      }
    }

    ros_node_ = gazebo_ros::Node::Get(sdf_);
    scan_pub_ = ros_node_->create_publisher<sensor_msgs::msg::LaserScan>(
        topic, rclcpp::QoS(10).reliable());

    native_ray_count_ = GetRayCount();
    int out_count = (output_samples_ > 0) ? output_samples_ : native_ray_count_;

    scan_msg_.header.frame_id = frame_id;
    scan_msg_.angle_min = static_cast<float>(GetAngleMin());
    scan_msg_.angle_max = static_cast<float>(GetAngleMax());
    scan_msg_.angle_increment =
        (out_count > 0)
            ? static_cast<float>(
                  (scan_msg_.angle_max - scan_msg_.angle_min) / out_count)
            : 0.0f;
    scan_msg_.range_min = static_cast<float>(GetRangeMin());
    scan_msg_.range_max = static_cast<float>(GetRangeMax());
    scan_msg_.time_increment = 0.0f;
    double rate = GetUpdateRate();
    scan_msg_.scan_time = (rate > 0.0) ? static_cast<float>(1.0 / rate) : 0.0f;
    scan_msg_.ranges.resize(out_count);
    scan_msg_.intensities.resize(out_count);

    native_ranges_.resize(native_ray_count_);
    native_intensities_.resize(native_ray_count_);

    publish_running_ = true;
    publish_thread_ = std::thread(&AsyncRaySensorPlugin::PublishLoop, this);

    int msg_kb = (48 + out_count * 4 * 2) / 1024;
    gzmsg << "AsyncRaySensorPlugin: native=" << native_ray_count_
          << " output=" << out_count << " (~" << msg_kb << " KB)"
          << " rate=" << rate << " Hz"
          << " topic=" << ros_node_->get_namespace() << "/" << topic
          << "\n";
  }

  // ---- GpuRaySensor frame callback --------------------------------------
  void OnGpuFrame(const float * _data, unsigned int _width,
                  unsigned int _height, unsigned int /*_depth*/,
                  const std::string & /*_format*/)
  {
    if (!ros_node_) { InitRos(); }

    // gpu_ray packs [range, intensity, ...] per pixel, 3 floats each
    int count = std::min(static_cast<int>(_width * _height), native_ray_count_);
    for (int i = 0; i < count; ++i) {
      native_ranges_[i] = _data[i * 3];
      native_intensities_[i] = _data[i * 3 + 1];
      // Clamp inf/nan
      if (std::isinf(native_ranges_[i]) || std::isnan(native_ranges_[i])) {
        native_ranges_[i] = scan_msg_.range_max;
      }
    }

    FillAndNotify();
  }

  // ---- RaySensor update callback ----------------------------------------
  void OnRayUpdate()
  {
    if (!ros_node_) { InitRos(); }

    for (int i = 0; i < native_ray_count_; ++i) {
      native_ranges_[i] = static_cast<float>(ray_sensor_->Range(i));
      native_intensities_[i] = static_cast<float>(ray_sensor_->Retro(i));
    }

    FillAndNotify();
  }

  // ---- common: interpolate + notify publish thread ----------------------
  void FillAndNotify()
  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (output_samples_ > 0 && output_samples_ != native_ray_count_) {
      Interpolate(native_ranges_, scan_msg_.ranges);
      Interpolate(native_intensities_, scan_msg_.intensities);
    } else {
      for (int i = 0; i < native_ray_count_; ++i) {
        scan_msg_.ranges[i] = native_ranges_[i];
        scan_msg_.intensities[i] = native_intensities_[i];
      }
    }

    auto sim_time = GetLastMeasurementTime();
    scan_msg_.header.stamp.sec = sim_time.sec;
    scan_msg_.header.stamp.nanosec = sim_time.nsec;
    new_data_ready_ = true;
    publish_cv_.notify_one();
  }

  // ---- background publish thread ----------------------------------------
  void PublishLoop()
  {
    sensor_msgs::msg::LaserScan local_msg;
    while (publish_running_) {
      {
        std::unique_lock<std::mutex> lock(data_mutex_);
        publish_cv_.wait(lock, [this] {
          return new_data_ready_ || !publish_running_;
        });
        if (!publish_running_) { break; }
        local_msg = scan_msg_;
        new_data_ready_ = false;
      }
      scan_pub_->publish(local_msg);
    }
  }

  // ---- members ----------------------------------------------------------
  sensors::GpuRaySensorPtr gpu_sensor_;
  sensors::RaySensorPtr ray_sensor_;
  sdf::ElementPtr sdf_;
  event::ConnectionPtr gpu_update_connection_;
  event::ConnectionPtr ray_update_connection_;

  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;

  sensor_msgs::msg::LaserScan scan_msg_;
  std::mutex data_mutex_;
  std::condition_variable publish_cv_;
  std::atomic<bool> new_data_ready_{false};

  std::thread publish_thread_;
  std::atomic<bool> publish_running_{false};

  int output_samples_ = 0;
  int native_ray_count_ = 0;
  std::vector<float> native_ranges_;
  std::vector<float> native_intensities_;
};

GZ_REGISTER_SENSOR_PLUGIN(AsyncRaySensorPlugin)
}  // namespace gazebo
