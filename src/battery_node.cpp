#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class BatteryNode : public rclcpp::Node
{
public:
  BatteryNode() : Node("battery_node")
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    qos.reliable();
    qos.deadline(1000ms);
    qos.liveliness(RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC);
    qos.liveliness_lease_duration(2000ms);

    percentage_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      "/battery_percentage", qos);
    status_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/battery_status", qos);
    heartbeat_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/node13/heartbeat", qos);

    battery_path_ = find_battery_path();

    timer_ = this->create_wall_timer(
      1000ms,
      std::bind(&BatteryNode::timer_callback, this));

    RCLCPP_INFO(
      this->get_logger(),
      "Battery node started using %s",
      battery_path_.empty() ? "no laptop battery" : battery_path_.c_str());
  }

private:
  std::string find_battery_path() const
  {
    const std::filesystem::path power_supply_path{"/sys/class/power_supply"};

    if (!std::filesystem::exists(power_supply_path)) {
      return "";
    }

    for (const auto & entry : std::filesystem::directory_iterator(power_supply_path)) {
      const std::filesystem::path type_path = entry.path() / "type";
      if (read_text(type_path) == "Battery") {
        return entry.path().string();
      }
    }

    return "";
  }

  static std::string read_text(const std::filesystem::path & path)
  {
    std::ifstream file(path);
    std::string value;

    if (!file.is_open()) {
      return "";
    }

    std::getline(file, value);
    return value;
  }

  float read_percentage() const
  {
    if (battery_path_.empty()) {
      return -1.0f;
    }

    const std::string value = read_text(std::filesystem::path(battery_path_) / "capacity");
    if (value.empty()) {
      return -1.0f;
    }

    try {
      return std::clamp(std::stof(value), 0.0f, 100.0f);
    } catch (const std::exception &) {
      return -1.0f;
    }
  }

  std::string battery_status(const float percentage) const
  {
    if (percentage < 0.0f) {
      return "BATTERY_UNKNOWN";
    }

    if (percentage < 5.0f) {
      return "EMERGENCY_BATTERY";
    }

    if (percentage < 10.0f) {
      return "CRITICAL_BATTERY";
    }

    if (percentage < 20.0f) {
      return "LOW_BATTERY";
    }

    return "BATTERY_NORMAL";
  }

  void timer_callback()
  {
    const float percentage = read_percentage();
    const std::string status = battery_status(percentage);

    std_msgs::msg::Float32 percentage_msg;
    percentage_msg.data = percentage < 0.0f ? 0.0f : percentage;

    std_msgs::msg::String status_msg;
    status_msg.data = status;

    std_msgs::msg::String heartbeat_msg;
    heartbeat_msg.data = "battery_node alive";

    percentage_pub_->publish(percentage_msg);
    status_pub_->publish(status_msg);
    heartbeat_pub_->publish(heartbeat_msg);

    if (!percentage_pub_->assert_liveliness() ||
        !status_pub_->assert_liveliness() ||
        !heartbeat_pub_->assert_liveliness()) {
      RCLCPP_WARN(this->get_logger(), "Failed to assert battery node liveliness");
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Battery=%.1f%% | Status=%s",
      percentage_msg.data,
      status.c_str());
  }

  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr percentage_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr heartbeat_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string battery_path_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BatteryNode>());
  rclcpp::shutdown();
  return 0;
}
