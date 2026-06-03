#include <array>
#include <chrono>
#include <cstdio>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class NetworkMonitorNode : public rclcpp::Node
{
public:
  NetworkMonitorNode() : Node("network_monitor_node")
  {
    network_status_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network_status", 10);

    network_reason_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network_reason", 10);

    auto heartbeat_qos = rclcpp::QoS(rclcpp::KeepLast(10));
    heartbeat_qos.reliable();
    heartbeat_qos.deadline(5000ms);
    heartbeat_qos.liveliness(RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC);
    heartbeat_qos.liveliness_lease_duration(10000ms);

    heartbeat_pub_ =
      this->create_publisher<std_msgs::msg::String>("/node8/heartbeat", heartbeat_qos);

    timer_ = this->create_wall_timer(
      1000ms,
      std::bind(&NetworkMonitorNode::timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "Network Monitor node started");
  }

private:
  struct NetworkDevice
  {
    std::string device;
    std::string type;
    std::string state;
    std::string connection;
  };

  struct NetworkState
  {
    std::string wifi;
    std::string lte;
    std::string active;
    std::string status;
  };

  void timer_callback()
  {
    NetworkState state = get_real_network_state();

    std_msgs::msg::String status_msg;
    std_msgs::msg::String reason_msg;
    std_msgs::msg::String heartbeat_msg;

    status_msg.data = state.status;

    reason_msg.data =
      "WIFI=" + state.wifi +
      ",LTE=" + state.lte +
      ",ACTIVE_CONNECTION=" + state.active;

    heartbeat_msg.data = "network_monitor_node alive";

    network_status_pub_->publish(status_msg);
    network_reason_pub_->publish(reason_msg);
    heartbeat_pub_->publish(heartbeat_msg);

    if (!heartbeat_pub_->assert_liveliness()) {
      RCLCPP_WARN(this->get_logger(), "Failed to assert network monitor liveliness");
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Network=%s | %s",
      status_msg.data.c_str(),
      reason_msg.data.c_str());
  }

  NetworkState get_real_network_state()
  {
    const std::vector<NetworkDevice> devices = read_network_devices();
    const NetworkDevice wifi = find_device(devices, wifi_interface_);
    const NetworkDevice lte = find_device(devices, lte_interface_);

    const bool wifi_connected = is_connected(wifi);
    const bool lte_connected = is_connected(lte);

    NetworkState state;
    state.wifi = describe_link(wifi, "Wi-Fi");
    state.lte = describe_link(lte, "LTE");

    if (wifi_connected) {
      state.active = "WIFI";
      state.status = "NETWORK_HEALTHY";
      return state;
    }

    if (lte_connected) {
      state.active = "LTE";
      state.status = "NETWORK_BACKUP";
      return state;
    }

    state.active = "NONE";
    state.status = "NETWORK_UNHEALTHY";
    return state;
  }

  std::vector<NetworkDevice> read_network_devices()
  {
    const std::string output = run_command(
      "nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device status");

    std::vector<NetworkDevice> devices;
    std::stringstream stream(output);
    std::string line;

    while (std::getline(stream, line)) {
      if (line.empty()) {
        continue;
      }

      NetworkDevice device;
      std::stringstream line_stream(line);

      std::getline(line_stream, device.device, ':');
      std::getline(line_stream, device.type, ':');
      std::getline(line_stream, device.state, ':');
      std::getline(line_stream, device.connection);

      devices.push_back(device);
    }

    return devices;
  }

  NetworkDevice find_device(
    const std::vector<NetworkDevice> & devices,
    const std::string & interface_name)
  {
    for (const auto & device : devices) {
      if (device.device == interface_name) {
        return device;
      }
    }

    return {interface_name, "unknown", "missing", "--"};
  }

  bool is_connected(const NetworkDevice & device)
  {
    return device.state == "connected" || device.state.rfind("connected ", 0) == 0;
  }

  std::string describe_link(const NetworkDevice & device, const std::string & label)
  {
    if (!is_connected(device)) {
      return "DISCONNECTED";
    }

    if (device.connection.empty() || device.connection == "--") {
      return "CONNECTED:" + label;
    }

    return "CONNECTED:" + device.connection;
  }

  std::string run_command(const std::string & command)
  {
    std::array<char, 256> buffer{};
    std::string result;

    FILE * pipe = popen(command.c_str(), "r");
    if (pipe == nullptr) {
      RCLCPP_WARN(this->get_logger(), "Failed to run command: %s", command.c_str());
      return result;
    }

    while (fgets(buffer.data(), static_cast<int>(buffer.size()), pipe) != nullptr) {
      result += buffer.data();
    }

    const int exit_code = pclose(pipe);
    if (exit_code != 0) {
      RCLCPP_WARN(
        this->get_logger(),
        "Command failed with code %d: %s",
        exit_code,
        command.c_str());
    }

    return result;
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr network_status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr network_reason_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr heartbeat_pub_;

  rclcpp::TimerBase::SharedPtr timer_;

  const std::string wifi_interface_ = "wlo1";
  const std::string lte_interface_ = "enx001e101f0000";
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NetworkMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
