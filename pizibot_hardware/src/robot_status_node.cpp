#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <action_msgs/msg/goal_status_array.hpp>

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

// Aggregates robot status (battery, speed, navigation, IP) from several
// topics and republishes a 2-line summary on a fixed timer. Currently
// only feeds the LCD (/lcd/text), but is meant to be the single place
// that derives "what's the robot doing" text, reused later by other
// consumers such as the remote web UI.
//
// Navigation status is read from the action server's own status topic
// (<action>/_action/status, action_msgs/msg/GoalStatusArray) rather than
// through an rclcpp_action client: an action client only observes goals
// it sent itself, whereas this node needs to observe whichever goal any
// other node (e.g. pizibot_voice) sent to Nav2.
class RobotStatusNode : public rclcpp::Node
{
public:
  RobotStatusNode()
  : Node("robot_status_node")
  {
    declare_parameter<std::string>("battery_topic", "/battery_state");
    declare_parameter<std::string>("odom_topic", "/odom");
    declare_parameter<std::string>("nav_status_topic", "/navigate_to_pose/_action/status");
    declare_parameter<double>("update_rate", 1.0);
    declare_parameter<std::string>("network_interface", "");
    declare_parameter<double>("linear_velocity_threshold", 0.02);
    declare_parameter<double>("angular_velocity_threshold", 0.05);

    const auto battery_topic = get_parameter("battery_topic").as_string();
    const auto odom_topic = get_parameter("odom_topic").as_string();
    const auto nav_status_topic = get_parameter("nav_status_topic").as_string();
    const double update_rate = get_parameter("update_rate").as_double();
    linear_velocity_threshold_ = get_parameter("linear_velocity_threshold").as_double();
    angular_velocity_threshold_ = get_parameter("angular_velocity_threshold").as_double();
    network_interface_ = get_parameter("network_interface").as_string();

    text_pub_ = create_publisher<std_msgs::msg::String>("lcd/text", 10);

    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      battery_topic, 10,
      std::bind(&RobotStatusNode::onBattery, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10,
      std::bind(&RobotStatusNode::onOdom, this, std::placeholders::_1));

    nav_status_sub_ = create_subscription<action_msgs::msg::GoalStatusArray>(
      nav_status_topic, 10,
      std::bind(&RobotStatusNode::onNavStatus, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / update_rate);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&RobotStatusNode::publishStatus, this));
  }

private:
  void onBattery(const sensor_msgs::msg::BatteryState::SharedPtr msg)
  {
    battery_percent_ = msg->percentage * 100.0;
    battery_voltage_ = msg->voltage;
    has_battery_ = true;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    linear_velocity_ = msg->twist.twist.linear.x;
    angular_velocity_ = msg->twist.twist.angular.z;
    has_odom_ = true;
  }

  void onNavStatus(const action_msgs::msg::GoalStatusArray::SharedPtr msg)
  {
    // status_list is append-only and ordered by goal acceptance time, so
    // the last entry is the most recently tracked goal.
    if (!msg->status_list.empty()) {
      nav_status_code_ = msg->status_list.back().status;
      has_nav_status_ = true;
    }
  }

  bool isMoving() const
  {
    return has_odom_ &&
           (std::abs(linear_velocity_) > linear_velocity_threshold_ ||
            std::abs(angular_velocity_) > angular_velocity_threshold_);
  }

  std::string speedLine() const
  {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "V %.2f W %.2f", linear_velocity_, angular_velocity_);
    return buf;
  }

  std::string batteryLine() const
  {
    if (!has_battery_) {
      return "Batt --";
    }
    char buf[32];
    std::snprintf(buf, sizeof(buf), "Batt %.0f%% %.1fV", battery_percent_, battery_voltage_);
    return buf;
  }

  // Line 0 shows the current speed while the robot is moving, and falls
  // back to the battery status while it's stationary.
  std::string firstLine() const
  {
    return isMoving() ? speedLine() : batteryLine();
  }

  std::string navLine() const
  {
    if (!has_nav_status_) {
      return "Nav: Idle";
    }
    switch (nav_status_code_) {
      case action_msgs::msg::GoalStatus::STATUS_ACCEPTED:  return "Nav: Accepted";
      case action_msgs::msg::GoalStatus::STATUS_EXECUTING: return "Nav: Moving";
      case action_msgs::msg::GoalStatus::STATUS_CANCELING: return "Nav: Canceling";
      case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED: return "Nav: Reached";
      case action_msgs::msg::GoalStatus::STATUS_CANCELED:  return "Nav: Canceled";
      case action_msgs::msg::GoalStatus::STATUS_ABORTED:   return "Nav: Failed";
      default: return "Nav: Idle";
    }
  }

  // IPv4 address of network_interface_, or of the first active non-loopback
  // interface (Wi-Fi/Ethernet preferred) when that parameter is empty. Read on
  // every call, so a DHCP change or a late Wi-Fi connection shows up.
  std::string ipAddress() const
  {
    ifaddrs * list = nullptr;
    if (getifaddrs(&list) != 0) {
      return "";
    }
    std::string best;
    for (const ifaddrs * it = list; it != nullptr; it = it->ifa_next) {
      if (!it->ifa_addr || it->ifa_addr->sa_family != AF_INET ||
        !(it->ifa_flags & IFF_RUNNING) || (it->ifa_flags & IFF_LOOPBACK))
      {
        continue;
      }
      const std::string name = it->ifa_name;
      if (!network_interface_.empty() && name != network_interface_) {
        continue;
      }
      char buf[INET_ADDRSTRLEN];
      const auto * addr = reinterpret_cast<const sockaddr_in *>(it->ifa_addr);
      if (!inet_ntop(AF_INET, &addr->sin_addr, buf, sizeof(buf))) {
        continue;
      }
      const bool physical = name.rfind("wl", 0) == 0 || name.rfind("e", 0) == 0;
      if (best.empty() || physical) {
        best = buf;
      }
      if (physical) {
        break;
      }
    }
    freeifaddrs(list);
    return best;
  }

  // Line 1: the IP while there is no goal, the navigation status while a goal
  // is active, and both in turn (3 s each) once a goal has finished.
  std::string secondLine()
  {
    const bool active = has_nav_status_ &&
      (nav_status_code_ == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
      nav_status_code_ == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
      nav_status_code_ == action_msgs::msg::GoalStatus::STATUS_CANCELING);
    const bool show_nav_turn = (ticks_++ / 3) % 2 == 0;
    if (active || (has_nav_status_ && show_nav_turn)) {
      return navLine();
    }
    const auto ip = ipAddress();
    return ip.empty() ? "IP --" : ip;  // an IPv4 address fits in 16 chars
  }

  void publishStatus()
  {
    std_msgs::msg::String msg;
    msg.data = firstLine() + "\n" + secondLine();
    text_pub_->publish(msg);
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr text_pub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool has_battery_ = false;
  double battery_percent_ = 0.0;
  double battery_voltage_ = 0.0;

  bool has_odom_ = false;
  double linear_velocity_ = 0.0;
  double angular_velocity_ = 0.0;
  double linear_velocity_threshold_ = 0.002;
  double angular_velocity_threshold_ = 0.005;

  bool has_nav_status_ = false;
  int8_t nav_status_code_ = 0;

  std::string network_interface_;
  unsigned int ticks_ = 0;  // one per publish, paces the line 1 alternation
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotStatusNode>());
  rclcpp::shutdown();
  return 0;
}
