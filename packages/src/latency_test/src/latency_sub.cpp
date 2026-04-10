#include <chrono>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <numeric>
#include <vector>
#include <fstream>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class LatencySub : public rclcpp::Node
{
public:
  explicit LatencySub(int total_msgs, const std::string & csv_path)
  : Node("latency_sub"), total_msgs_(total_msgs), csv_path_(csv_path)
  {
    auto qos = rclcpp::QoS(10).reliable();
    sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/latency_test", qos,
      std::bind(&LatencySub::cb, this, std::placeholders::_1));
  }

  bool done() const {return count_ >= total_msgs_;}

  void report() const
  {
    constexpr int WARMUP = 100;
    if (static_cast<int>(delays_.size()) <= WARMUP) {
      printf("Not enough data: %zu samples\n", delays_.size());
      return;
    }

    std::vector<double> d(delays_.begin() + WARMUP, delays_.end());
    std::sort(d.begin(), d.end());

    double sum = std::accumulate(d.begin(), d.end(), 0.0);
    double mean_us = sum / d.size();
    double median_us = d[d.size() / 2];
    double p95_us = d[static_cast<size_t>(d.size() * 0.95)];
    double mean_ms = mean_us / 1000.0;

    printf("%d samples, %d ranges | mean=%.3f ms | median=%.1f µs | p95=%.1f µs | n=%zu\n",
      num_samples_, num_samples_, mean_ms, median_us, p95_us, d.size());

    // Append to CSV
    std::ofstream csv(csv_path_, std::ios::app);
    if (csv.is_open()) {
      int msg_bytes = 48 + num_samples_ * 4 * 2;
      csv << num_samples_ << "," << msg_bytes << "," << mean_ms << ","
          << median_us / 1000.0 << "," << p95_us / 1000.0 << "," << d.size() << "\n";
    }
  }

private:
  void cb(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    auto now = std::chrono::steady_clock::now();
    int64_t recv_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      now.time_since_epoch()).count();

    int64_t send_ns = 0;
    std::memcpy(&send_ns, &msg->ranges[0], sizeof(send_ns));

    double delay_us = static_cast<double>(recv_ns - send_ns) / 1000.0;
    if (delay_us > 0) {
      delays_.push_back(delay_us);
      num_samples_ = static_cast<int>(msg->ranges.size());
    }
    count_++;
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  std::vector<double> delays_;
  int total_msgs_;
  int count_ = 0;
  int num_samples_ = 0;
  std::string csv_path_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int total = (argc > 1) ? std::atoi(argv[1]) : 1100;
  std::string csv = (argc > 2) ? argv[2] : "/home/ubuntu/workspace/measurements/laserscan_latency.csv";
  auto node = std::make_shared<LatencySub>(total, csv);

  while (rclcpp::ok() && !node->done()) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  node->report();
  rclcpp::shutdown();
  return 0;
}
