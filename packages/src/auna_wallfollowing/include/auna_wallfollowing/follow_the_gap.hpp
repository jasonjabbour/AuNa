#ifndef FOLLOW_THE_GAP_HPP
#define FOLLOW_THE_GAP_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <mutex>
#include <vector>

class FollowTheGap : public rclcpp::Node
{
public:
  FollowTheGap();

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg);
  void control_loop();

  // Algorithm
  double find_target_angle(const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan);
  double pure_pursuit_steering(double target_angle, double current_speed);

  // Parameters
  double max_range_;
  double safety_bubble_radius_;
  int min_gap_size_;
  double max_speed_;
  double min_speed_;
  double wheelbase_;
  double lookahead_time_;
  double min_lookahead_;
  double max_steering_angle_;
  double control_rate_;

  // State
  sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;
  std::mutex scan_mutex_;

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::CallbackGroup::SharedPtr scan_cb_group_;
  rclcpp::CallbackGroup::SharedPtr timer_cb_group_;

  std::string scan_topic_;
  std::string drive_topic_;
};

#endif
