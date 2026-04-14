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
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <functional>
#include <algorithm>
#include <chrono>

namespace gazebo
{
/// \brief Gazebo sensor plugin that publishes PointCloud2 from a 3D gpu_ray
/// sensor.  Converts spherical (range, h_angle, v_angle) to Cartesian (x,y,z).
/// Supports optional int16 quantization (2× compression) controlled via SDF:
///   <quantize_pointcloud>true</quantize_pointcloud>
///
/// int16 quantization: xyz scaled by 1000 (1mm resolution, ±32.767m range).
class AsyncRaySensorPlugin : public SensorPlugin
{
public:
  void Load(sensors::SensorPtr sensor, sdf::ElementPtr sdf) override
  {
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
    if (sdf->HasElement("quantize_pointcloud")) {
      quantize_ = sdf->Get<bool>("quantize_pointcloud");
    }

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
  // ---- sensor property accessors (both types) ----------------------------
  int GetHRayCount() const {
    return gpu_sensor_ ? gpu_sensor_->RayCount() : ray_sensor_->RayCount();
  }
  int GetVRayCount() const {
    return gpu_sensor_ ? gpu_sensor_->VerticalRayCount()
                       : ray_sensor_->VerticalRayCount();
  }
  double GetHAngleMin() const {
    return gpu_sensor_ ? gpu_sensor_->AngleMin().Radian()
                       : ray_sensor_->AngleMin().Radian();
  }
  double GetHAngleMax() const {
    return gpu_sensor_ ? gpu_sensor_->AngleMax().Radian()
                       : ray_sensor_->AngleMax().Radian();
  }
  double GetVAngleMin() const {
    return gpu_sensor_ ? gpu_sensor_->VerticalAngleMin().Radian()
                       : ray_sensor_->VerticalAngleMin().Radian();
  }
  double GetVAngleMax() const {
    return gpu_sensor_ ? gpu_sensor_->VerticalAngleMax().Radian()
                       : ray_sensor_->VerticalAngleMax().Radian();
  }
  double GetRangeMax() const {
    return gpu_sensor_ ? gpu_sensor_->RangeMax() : ray_sensor_->RangeMax();
  }
  double GetUpdateRate() const {
    return gpu_sensor_ ? gpu_sensor_->UpdateRate() : ray_sensor_->UpdateRate();
  }
  common::Time GetLastMeasurementTime() const {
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
    std::string topic = "points";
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
    cloud_pub_ = ros_node_->create_publisher<sensor_msgs::msg::PointCloud2>(
        topic, rclcpp::SensorDataQoS());

    h_samples_ = GetHRayCount();
    v_samples_ = GetVRayCount();
    if (v_samples_ < 1) v_samples_ = 1;
    range_max_ = static_cast<float>(GetRangeMax());
    int total_points = h_samples_ * v_samples_;

    // Pre-compute sin/cos LUTs for horizontal and vertical angles
    double h_min = GetHAngleMin(), h_max = GetHAngleMax();
    double v_min = GetVAngleMin(), v_max = GetVAngleMax();
    cos_h_.resize(h_samples_);
    sin_h_.resize(h_samples_);
    cos_v_.resize(v_samples_);
    sin_v_.resize(v_samples_);
    constexpr float SCALE = 1000.0f;
    if (quantize_) {
      cos_h_scaled_.resize(h_samples_);
      sin_h_scaled_.resize(h_samples_);
      sin_v_scaled_.resize(v_samples_);
    }
    for (int h = 0; h < h_samples_; ++h) {
      double a = (h_samples_ > 1)
          ? h_min + h * (h_max - h_min) / (h_samples_ - 1) : h_min;
      cos_h_[h] = static_cast<float>(std::cos(a));
      sin_h_[h] = static_cast<float>(std::sin(a));
      if (quantize_) {
        cos_h_scaled_[h] = cos_h_[h] * SCALE;
        sin_h_scaled_[h] = sin_h_[h] * SCALE;
      }
    }
    for (int v = 0; v < v_samples_; ++v) {
      double a = (v_samples_ > 1)
          ? v_min + v * (v_max - v_min) / (v_samples_ - 1) : v_min;
      cos_v_[v] = static_cast<float>(std::cos(a));
      sin_v_[v] = static_cast<float>(std::sin(a));
      if (quantize_) {
        sin_v_scaled_[v] = sin_v_[v] * SCALE;
      }
    }

    // Set up PointCloud2 message template
    cloud_msg_.header.frame_id = frame_id;
    cloud_msg_.height = 1;
    cloud_msg_.width = total_points;
    cloud_msg_.is_bigendian = false;
    cloud_msg_.is_dense = true;

    using PF = sensor_msgs::msg::PointField;
    if (quantize_) {
      // int16: x(2) y(2) z(2) intensity(2) = 8 bytes/point
      cloud_msg_.point_step = 8;
      cloud_msg_.fields = {
        make_field("x",         0, PF::INT16, 1),
        make_field("y",         2, PF::INT16, 1),
        make_field("z",         4, PF::INT16, 1),
        make_field("intensity", 6, PF::INT16, 1),
      };
    } else {
      // float32: x(4) y(4) z(4) intensity(4) = 16 bytes/point
      cloud_msg_.point_step = 16;
      cloud_msg_.fields = {
        make_field("x",         0,  PF::FLOAT32, 1),
        make_field("y",         4,  PF::FLOAT32, 1),
        make_field("z",         8,  PF::FLOAT32, 1),
        make_field("intensity", 12, PF::FLOAT32, 1),
      };
    }
    cloud_msg_.row_step = cloud_msg_.point_step * cloud_msg_.width;
    cloud_msg_.data.resize(cloud_msg_.row_step);

    publish_running_ = true;
    publish_thread_ = std::thread(&AsyncRaySensorPlugin::PublishLoop, this);

    int msg_kb = static_cast<int>(cloud_msg_.data.size()) / 1024;
    gzmsg << "AsyncRaySensorPlugin: " << h_samples_ << "x" << v_samples_
          << " = " << total_points << " points"
          << (quantize_ ? " [int16 quantized]" : " [float32]")
          << " (~" << msg_kb << " KB)"
          << " rate=" << GetUpdateRate() << " Hz"
          << " topic=" << ros_node_->get_namespace() << "/" << topic
          << "\n";
  }

  static sensor_msgs::msg::PointField make_field(
      const std::string & name, uint32_t offset, uint8_t datatype, uint32_t count)
  {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = datatype;
    f.count = count;
    return f;
  }

  // ---- GpuRaySensor frame callback --------------------------------------
  void OnGpuFrame(const float * _data, unsigned int _width,
                  unsigned int _height, unsigned int /*_depth*/,
                  const std::string & /*_format*/)
  {
    if (!ros_node_) { InitRos(); }

    std::lock_guard<std::mutex> lock(data_mutex_);
    uint8_t * out = cloud_msg_.data.data();
    int total = static_cast<int>(_width * _height);

    // gpu_ray packs [range, intensity, unused] per pixel, 3 floats each
    // pixel layout: row-major, pixel(v, h) = _data[(v * _width + h) * 3]
    auto t_conv_start = std::chrono::high_resolution_clock::now();
    if (quantize_) {
      // int16 quantization: scale=1000 → 1mm resolution, ±32.767m
      // SCALE is pre-multiplied into cos_h_scaled_/sin_h_scaled_/sin_v_scaled_
      // clamp removed: max |x*1000| = 30m*1000 = 30000 < 32767
      constexpr float SCALE = 1000.0f;
      for (int v = 0; v < v_samples_; ++v) {
        float cv = cos_v_[v], sv_s = sin_v_scaled_[v];
        for (int h = 0; h < h_samples_; ++h) {
          int idx = v * h_samples_ + h;
          if (idx >= total) break;
          float range = _data[idx * 3];
          float intensity = _data[idx * 3 + 1];
          if (std::isinf(range) || std::isnan(range)) range = range_max_;

          float rcv = range * cv;
          int16_t qx = static_cast<int16_t>(rcv * cos_h_scaled_[h]);
          int16_t qy = static_cast<int16_t>(rcv * sin_h_scaled_[h]);
          int16_t qz = static_cast<int16_t>(range * sv_s);
          int16_t qi = static_cast<int16_t>(intensity * SCALE);

          int off = idx * 8;
          std::memcpy(out + off,     &qx, 2);
          std::memcpy(out + off + 2, &qy, 2);
          std::memcpy(out + off + 4, &qz, 2);
          std::memcpy(out + off + 6, &qi, 2);
        }
      }
    } else {
      // float32: 16 bytes/point
      for (int v = 0; v < v_samples_; ++v) {
        float cv = cos_v_[v], sv = sin_v_[v];
        for (int h = 0; h < h_samples_; ++h) {
          int idx = v * h_samples_ + h;
          if (idx >= total) break;
          float range = _data[idx * 3];
          float intensity = _data[idx * 3 + 1];
          if (std::isinf(range) || std::isnan(range)) range = range_max_;

          float x = range * cv * cos_h_[h];
          float y = range * cv * sin_h_[h];
          float z = range * sv;

          int off = idx * 16;
          std::memcpy(out + off,      &x, 4);
          std::memcpy(out + off + 4,  &y, 4);
          std::memcpy(out + off + 8,  &z, 4);
          std::memcpy(out + off + 12, &intensity, 4);
        }
      }
    }

    auto t_conv_end = std::chrono::high_resolution_clock::now();
    auto convert_us = std::chrono::duration_cast<std::chrono::microseconds>(
        t_conv_end - t_conv_start).count();

    auto sim_time = GetLastMeasurementTime();
    cloud_msg_.header.stamp.sec = sim_time.sec;
    cloud_msg_.header.stamp.nanosec = sim_time.nsec;
    new_data_ready_ = true;
    publish_cv_.notify_one();

    RCLCPP_INFO(ros_node_->get_logger(),
        "[PROFILE] mode=%s convert_us=%ld payload_bytes=%zu",
        quantize_ ? "int16" : "fp32", convert_us, cloud_msg_.data.size());
  }

  // ---- RaySensor update callback (2D fallback) --------------------------
  void OnRayUpdate()
  {
    if (!ros_node_) { InitRos(); }
    // Not implemented for 3D — use gpu_ray sensor
    gzwarn << "AsyncRaySensorPlugin: OnRayUpdate not supported for "
           << "PointCloud2 output. Use gpu_ray sensor type.\n";
  }

  // ---- background publish thread ----------------------------------------
  void PublishLoop()
  {
    sensor_msgs::msg::PointCloud2 local_msg;
    while (publish_running_) {
      {
        std::unique_lock<std::mutex> lock(data_mutex_);
        publish_cv_.wait(lock, [this] {
          return new_data_ready_ || !publish_running_;
        });
        if (!publish_running_) { break; }
        local_msg = cloud_msg_;
        new_data_ready_ = false;
      }
      cloud_pub_->publish(local_msg);
    }
  }

  // ---- members ----------------------------------------------------------
  sensors::GpuRaySensorPtr gpu_sensor_;
  sensors::RaySensorPtr ray_sensor_;
  sdf::ElementPtr sdf_;
  event::ConnectionPtr gpu_update_connection_;
  event::ConnectionPtr ray_update_connection_;

  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

  sensor_msgs::msg::PointCloud2 cloud_msg_;
  std::mutex data_mutex_;
  std::condition_variable publish_cv_;
  std::atomic<bool> new_data_ready_{false};

  std::thread publish_thread_;
  std::atomic<bool> publish_running_{false};

  bool quantize_ = false;
  int h_samples_ = 0;
  int v_samples_ = 0;
  float range_max_ = 30.0f;

  // Pre-computed trig LUTs
  std::vector<float> cos_h_, sin_h_, cos_v_, sin_v_;
  // Pre-scaled LUTs for int16 quantization (trig * 1000)
  std::vector<float> cos_h_scaled_, sin_h_scaled_, sin_v_scaled_;
};

GZ_REGISTER_SENSOR_PLUGIN(AsyncRaySensorPlugin)
}  // namespace gazebo
