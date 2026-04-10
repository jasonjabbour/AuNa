#include <chrono>
#include <cstdlib>
#include <cstring>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class LatencyPub : public rclcpp::Node
{
public:
  LatencyPub(int num_samples, int rate_hz)
  : Node("latency_pub"), num_samples_(num_samples)
  {
    auto qos = rclcpp::QoS(10).reliable();
    pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/latency_test", qos);
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000 / rate_hz),
      std::bind(&LatencyPub::tick, this));

    // Pre-fill static fields
    msg_.header.frame_id = "laser";
    msg_.angle_min = -2.35619f;
    msg_.angle_max = 2.35619f;
    msg_.angle_increment = (msg_.angle_max - msg_.angle_min) / num_samples_;
    msg_.time_increment = 0.0f;
    msg_.scan_time = 1.0f / rate_hz;
    msg_.range_min = 0.2f;
    msg_.range_max = 30.0f;
    msg_.ranges.resize(num_samples_, 1.5f);
    msg_.intensities.resize(num_samples_, 0.0f);

    int size_bytes = 48 + num_samples_ * 4 * 2;  // approx CDR size
    RCLCPP_INFO(this->get_logger(),
      "Publishing LaserScan: %d samples (~%d KB) at %d Hz",
      num_samples_, size_bytes / 1024, rate_hz);
  }

private:
  void tick()
  {
    // Embed steady_clock timestamp in the first 2 floats of ranges (8 bytes)
    auto now = std::chrono::steady_clock::now();
    int64_t ts = std::chrono::duration_cast<std::chrono::nanoseconds>(
      now.time_since_epoch()).count();
    std::memcpy(&msg_.ranges[0], &ts, sizeof(ts));

    msg_.header.stamp = this->now();
    pub_->publish(msg_);
  }

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  sensor_msgs::msg::LaserScan msg_;
  int num_samples_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int num_samples = (argc > 1) ? std::atoi(argv[1]) : 1080;
  int rate_hz = (argc > 2) ? std::atoi(argv[2]) : 10;
  rclcpp::spin(std::make_shared<LatencyPub>(num_samples, rate_hz));
  rclcpp::shutdown();
  return 0;
}
