#include "pizibot_hardware/lcd_i2c.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <memory>
#include <string>

namespace
{
constexpr size_t kLcdWidth = 16;

std::string padOrTruncate(const std::string & s)
{
  if (s.size() >= kLcdWidth) {
    return s.substr(0, kLcdWidth);
  }
  return s + std::string(kLcdWidth - s.size(), ' ');
}

// CLI tools like `ros2 topic pub` send single-quoted YAML strings as-is,
// so a user-typed "\n" arrives as the literal two characters '\' 'n'
// rather than a real newline. Normalize both forms before splitting.
std::string normalizeNewlines(std::string s)
{
  size_t pos = 0;
  while ((pos = s.find("\\n", pos)) != std::string::npos) {
    s.replace(pos, 2, "\n");
    pos += 1;
  }
  return s;
}

// "0:" / "1:" prefix targets a single row without touching the other one,
// e.g. "1:Hello" writes only row 1. Returns -1 if there is no such prefix.
int parseLinePrefix(const std::string & s, std::string & text_out)
{
  if (s.size() >= 2 && (s[0] == '0' || s[0] == '1') && s[1] == ':') {
    text_out = s.substr(2);
    return s[0] - '0';
  }
  return -1;
}
}  // namespace

class LcdDisplayNode : public rclcpp::Node
{
public:
  LcdDisplayNode()
  : Node("lcd_display_node")
  {
    declare_parameter<std::string>("i2c_bus", "/dev/i2c-1");
    declare_parameter<int>("i2c_address", 0x27);
    declare_parameter<bool>("backlight", false);  // initial backlight state

    const auto bus = get_parameter("i2c_bus").as_string();
    const auto address = static_cast<int>(get_parameter("i2c_address").as_int());

    lcd_ = std::make_unique<Pcf8574Lcd>(bus, address);
    if (!lcd_->open()) {
      RCLCPP_ERROR(get_logger(),
        "Failed to open I2C bus %s at address 0x%02X. Node will not display anything.",
        bus.c_str(), address);
      lcd_.reset();
    } else {
      lcd_->backlight(get_parameter("backlight").as_bool());
      lcd_->init();
      RCLCPP_INFO(get_logger(), "LCD ready on %s @ 0x%02X", bus.c_str(), address);
    }

    text_sub_ = create_subscription<std_msgs::msg::String>(
      "lcd/text", 10, std::bind(&LcdDisplayNode::onText, this, std::placeholders::_1));

    clear_srv_ = create_service<std_srvs::srv::Empty>(
      "lcd/clear",
      std::bind(&LcdDisplayNode::onClear, this, std::placeholders::_1, std::placeholders::_2));

    backlight_srv_ = create_service<std_srvs::srv::SetBool>(
      "lcd/backlight",
      std::bind(&LcdDisplayNode::onBacklight, this, std::placeholders::_1, std::placeholders::_2));
  }

  ~LcdDisplayNode() override
  {
    if (lcd_) {
      lcd_->clear();
      lcd_->backlight(false);
    }
  }

private:
  // Two message formats are accepted on this topic:
  //  - "N:text" (N = 0 or 1) writes only that row, the other row is
  //    left untouched, e.g. "1:Battery low".
  //  - "line1\nline2" rewrites both rows at once, e.g. "Hello\nWorld".
  // Each line is padded/truncated to 16 chars so it always overwrites the
  // full row (no leftover chars from a previous, longer message).
  void onText(const std_msgs::msg::String::SharedPtr msg)
  {
    if (!lcd_) {
      return;
    }

    const std::string normalized = normalizeNewlines(msg->data);

    std::string single_line_text;
    const int targeted_row = parseLinePrefix(normalized, single_line_text);
    if (targeted_row >= 0) {
      lcd_->setCursor(0, targeted_row);
      lcd_->print(padOrTruncate(single_line_text));
      return;
    }

    const auto newline_pos = normalized.find('\n');
    const std::string line1 = normalized.substr(0, newline_pos);
    const std::string line2 =
      newline_pos == std::string::npos ? "" : normalized.substr(newline_pos + 1);

    lcd_->setCursor(0, 0);
    lcd_->print(padOrTruncate(line1));
    lcd_->setCursor(0, 1);
    lcd_->print(padOrTruncate(line2));
  }

  void onClear(
    const std::shared_ptr<std_srvs::srv::Empty::Request>/*request*/,
    std::shared_ptr<std_srvs::srv::Empty::Response>/*response*/)
  {
    if (lcd_) {
      lcd_->clear();
    }
  }

  void onBacklight(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
  {
    if (!lcd_) {
      response->success = false;
      response->message = "LCD not initialized";
      return;
    }
    lcd_->backlight(request->data);
    response->success = true;
  }

  std::unique_ptr<Pcf8574Lcd> lcd_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr text_sub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr clear_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr backlight_srv_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LcdDisplayNode>());
  rclcpp::shutdown();
  return 0;
}
