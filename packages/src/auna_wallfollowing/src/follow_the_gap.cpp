#include "auna_wallfollowing/follow_the_gap.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>

FollowTheGap::FollowTheGap()
: Node("follow_the_gap")
{
  // Declare and get parameters
  this->declare_parameter("max_range", 10.0);
  this->declare_parameter("safety_bubble_radius", 0.3);
  this->declare_parameter("min_gap_size", 5);
  this->declare_parameter("max_speed", 4.0);
  this->declare_parameter("min_speed", 1.0);
  this->declare_parameter("wheelbase", 0.32);
  this->declare_parameter("lookahead_time", 0.8);
  this->declare_parameter("min_lookahead", 0.5);
  this->declare_parameter("max_steering_angle", 0.6);
  this->declare_parameter("control_rate", 100.0);
  this->declare_parameter("lidarscan_topic", std::string("scan"));
  this->declare_parameter("drive_topic", std::string("cmd_vel/wallfollowing"));

  max_range_ = this->get_parameter("max_range").as_double();
  safety_bubble_radius_ = this->get_parameter("safety_bubble_radius").as_double();
  min_gap_size_ = this->get_parameter("min_gap_size").as_int();
  max_speed_ = this->get_parameter("max_speed").as_double();
  min_speed_ = this->get_parameter("min_speed").as_double();
  wheelbase_ = this->get_parameter("wheelbase").as_double();
  lookahead_time_ = this->get_parameter("lookahead_time").as_double();
  min_lookahead_ = this->get_parameter("min_lookahead").as_double();
  max_steering_angle_ = this->get_parameter("max_steering_angle").as_double();
  control_rate_ = this->get_parameter("control_rate").as_double();
  scan_topic_ = this->get_parameter("lidarscan_topic").as_string();
  drive_topic_ = this->get_parameter("drive_topic").as_string();

  // Separate callback groups so scan deserialization doesn't block control
  scan_cb_group_ = this->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  timer_cb_group_ = this->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions scan_opts;
  scan_opts.callback_group = scan_cb_group_;

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    std::bind(&FollowTheGap::scan_callback, this, std::placeholders::_1),
    scan_opts);

  drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
    drive_topic_, 10);

  int period_ms = static_cast<int>(1000.0 / control_rate_);
  control_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(period_ms),
    std::bind(&FollowTheGap::control_loop, this),
    timer_cb_group_);

  RCLCPP_INFO(this->get_logger(),
    "FollowTheGap initialized. Rate: %.0f Hz, max_speed: %.1f m/s", control_rate_, max_speed_);
}

void FollowTheGap::scan_callback(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg)
{
  RCLCPP_INFO_ONCE(this->get_logger(), "scan_callback: first scan received, ranges=%zu", scan_msg->ranges.size());
  std::lock_guard<std::mutex> lock(scan_mutex_);
  latest_scan_ = scan_msg;
}

void FollowTheGap::control_loop()
{
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan = latest_scan_;
  }
  if (!scan) {
    return;
  }

  double target_angle = find_target_angle(scan);
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
    "control_loop: target_angle=%.3f, ranges=%zu", target_angle, scan->ranges.size());

  // Pure Pursuit steering
  double steering = pure_pursuit_steering(target_angle, max_speed_);

  // Clamp steering
  steering = std::clamp(steering, -max_steering_angle_, max_steering_angle_);

  // Speed control: slow down based on BOTH steering magnitude AND forward clearance
  // Forward clearance: average range in a narrow cone ahead (±10°)
  double fwd_clearance = max_range_;
  {
    int fwd_start = static_cast<int>((-0.17 - scan->angle_min) / scan->angle_increment);
    int fwd_end = static_cast<int>((0.17 - scan->angle_min) / scan->angle_increment);
    fwd_start = std::max(0, fwd_start);
    fwd_end = std::min(static_cast<int>(scan->ranges.size()) - 1, fwd_end);
    double sum = 0.0;
    int count = 0;
    for (int i = fwd_start; i <= fwd_end; i++) {
      double r = scan->ranges[i];
      if (!std::isnan(r) && !std::isinf(r) && r > scan->range_min) {
        sum += std::min(static_cast<double>(r), max_range_);
        count++;
      }
    }
    if (count > 0) fwd_clearance = sum / count;
  }

  // Aggressive braking when wall is close — full speed only at 5m+, hard brake below 2m
  double clearance_factor = std::clamp((fwd_clearance - 1.0) / 4.0, 0.0, 1.0);
  double steering_ratio = std::abs(steering) / max_steering_angle_;
  double steering_factor = 1.0 - steering_ratio;
  double speed = min_speed_ + (max_speed_ - min_speed_) * clearance_factor * steering_factor;

  auto msg = ackermann_msgs::msg::AckermannDriveStamped();
  msg.header.stamp = this->now();
  msg.drive.speed = speed;
  msg.drive.steering_angle = steering;
  drive_pub_->publish(msg);
}

double FollowTheGap::find_target_angle(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan)
{
  const int n = static_cast<int>(scan->ranges.size());
  if (n == 0) {
    return 0.0;
  }

  // Process a wide forward arc (-120° to +120°) to see around corners
  int idx_min = std::max(0, static_cast<int>((-2.094 - scan->angle_min) / scan->angle_increment));
  int idx_max = std::min(n - 1, static_cast<int>((2.094 - scan->angle_min) / scan->angle_increment));

  // Step 1: Preprocess — clip ranges, replace invalid with 0
  std::vector<double> ranges(n, 0.0);
  for (int i = idx_min; i <= idx_max; i++) {
    double r = scan->ranges[i];
    if (std::isnan(r) || std::isinf(r) || r < scan->range_min) {
      ranges[i] = 0.0;
    } else {
      ranges[i] = std::min(static_cast<double>(r), max_range_);
    }
  }

  // Step 2: Find the nearest obstacle in forward arc
  int nearest_idx = idx_min;
  double nearest_dist = max_range_ + 1.0;
  for (int i = idx_min; i <= idx_max; i++) {
    if (ranges[i] > 0.0 && ranges[i] < nearest_dist) {
      nearest_dist = ranges[i];
      nearest_idx = i;
    }
  }

  // Step 3: Safety bubble — zero out rays within bubble_radius of nearest point
  if (nearest_dist < max_range_) {
    double bubble_angle = std::atan2(safety_bubble_radius_, nearest_dist);
    int bubble_indices = static_cast<int>(bubble_angle / scan->angle_increment);
    int start = std::max(idx_min, nearest_idx - bubble_indices);
    int end = std::min(idx_max, nearest_idx + bubble_indices);
    for (int i = start; i <= end; i++) {
      ranges[i] = 0.0;
    }
  }

  // Step 4: Find the largest contiguous gap in the forward arc
  int best_gap_start = idx_min;
  int best_gap_size = 0;
  int current_gap_start = -1;
  int current_gap_size = 0;

  for (int i = idx_min; i <= idx_max; i++) {
    if (ranges[i] > 0.0) {
      if (current_gap_size == 0) {
        current_gap_start = i;
      }
      current_gap_size++;
    } else {
      if (current_gap_size > best_gap_size) {
        best_gap_start = current_gap_start;
        best_gap_size = current_gap_size;
      }
      current_gap_size = 0;
    }
  }
  if (current_gap_size > best_gap_size) {
    best_gap_start = current_gap_start;
    best_gap_size = current_gap_size;
  }

  // Step 5: Select target angle
  // If no valid gap, use emergency steering toward most open side
  if (best_gap_size < min_gap_size_) {
    // Emergency: steer toward whichever side has more open space
    double left_sum = 0.0, right_sum = 0.0;
    int mid = (idx_min + idx_max) / 2;
    for (int i = idx_min; i <= idx_max; i++) {
      if (i < mid) right_sum += ranges[i];
      else left_sum += ranges[i];
    }
    return (left_sum > right_sum) ? 1.0 : -1.0;  // hard turn toward open side
  }

  // Range-weighted center of the gap — naturally steers toward curves
  double weighted_sum = 0.0;
  double weight_total = 0.0;
  for (int i = best_gap_start; i < best_gap_start + best_gap_size; i++) {
    double angle = scan->angle_min + i * scan->angle_increment;
    double w = ranges[i] * ranges[i];  // square weighting favors deeper parts
    weighted_sum += angle * w;
    weight_total += w;
  }

  if (weight_total < 1e-6) {
    return 0.0;
  }

  return weighted_sum / weight_total;
}

double FollowTheGap::pure_pursuit_steering(double target_angle, double speed)
{
  double lookahead = std::max(min_lookahead_, speed * lookahead_time_);
  double steering = std::atan2(2.0 * wheelbase_ * std::sin(target_angle), lookahead);
  return steering;
}
