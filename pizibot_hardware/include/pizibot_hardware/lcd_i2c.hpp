#ifndef PIZIBOT_HARDWARE__LCD_I2C_HPP_
#define PIZIBOT_HARDWARE__LCD_I2C_HPP_

#include <cstdint>
#include <string>

// Driver for a 16x2 HD44780 character LCD wired through a PCF8574 I2C
// expander (the common "LCD I2C backpack" board). Talks to /dev/i2c-N
// directly via ioctl, no ROS dependency.
class Pcf8574Lcd
{
public:
  Pcf8574Lcd(std::string bus, int address);
  ~Pcf8574Lcd();

  // Opens the I2C device and binds the slave address. Must succeed before
  // calling init() or any other method.
  bool open();

  // Runs the HD44780 4-bit init sequence and leaves the display blank,
  // 2-line, cursor off.
  void init();

  void clear();
  void home();
  void setCursor(int col, int row);
  void print(const std::string & text);
  void backlight(bool on);

private:
  void expanderWrite(uint8_t data);
  void pulseEnable(uint8_t data);
  void writeNibble(uint8_t nibble, uint8_t rs);
  void writeByte(uint8_t value, uint8_t rs);
  void command(uint8_t value);

  std::string bus_;
  int address_;
  int fd_ = -1;
  // Tracks backlight bit so every expander write preserves its state
  // (the PCF8574 has no separate backlight line, it's just bit 3).
  uint8_t backlight_state_;
};

#endif  // PIZIBOT_HARDWARE__LCD_I2C_HPP_
