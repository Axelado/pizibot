#include "pizibot_hardware/lcd_i2c.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <thread>

namespace
{
// PCF8574 -> HD44780 wiring used by the common "LCD I2C backpack" boards:
// P0=RS, P1=RW (unused, always write), P2=EN, P3=Backlight, P4-P7=D4-D7.
constexpr uint8_t kRs = 0x01;
constexpr uint8_t kEn = 0x04;
constexpr uint8_t kBacklightBit = 0x08;

constexpr uint8_t kCmdClearDisplay = 0x01;
constexpr uint8_t kCmdReturnHome = 0x02;
constexpr uint8_t kCmdEntryModeSet = 0x04;
constexpr uint8_t kCmdDisplayControl = 0x08;
constexpr uint8_t kCmdFunctionSet = 0x20;
constexpr uint8_t kCmdSetDdramAddr = 0x80;

constexpr uint8_t kEntryLeft = 0x02;
constexpr uint8_t kDisplayOn = 0x04;
constexpr uint8_t kFunction2Line = 0x08;

// DDRAM row start addresses for a 16x2 display.
constexpr uint8_t kRowOffsets[2] = {0x00, 0x40};

void sleepUs(int us)
{
  std::this_thread::sleep_for(std::chrono::microseconds(us));
}
}  // namespace

Pcf8574Lcd::Pcf8574Lcd(std::string bus, int address)
: bus_(std::move(bus)), address_(address), backlight_state_(kBacklightBit)
{
}

Pcf8574Lcd::~Pcf8574Lcd()
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

bool Pcf8574Lcd::open()
{
  fd_ = ::open(bus_.c_str(), O_RDWR);
  if (fd_ < 0) {
    return false;
  }
  if (ioctl(fd_, I2C_SLAVE, address_) < 0) {
    ::close(fd_);
    fd_ = -1;
    return false;
  }
  return true;
}

void Pcf8574Lcd::expanderWrite(uint8_t data)
{
  if (fd_ < 0) {
    return;
  }
  ::write(fd_, &data, 1);
}

void Pcf8574Lcd::pulseEnable(uint8_t data)
{
  expanderWrite(data | kEn);
  sleepUs(1);
  expanderWrite(data & static_cast<uint8_t>(~kEn));
  sleepUs(50);
}

void Pcf8574Lcd::writeNibble(uint8_t nibble, uint8_t rs)
{
  const uint8_t data = static_cast<uint8_t>((nibble << 4) | rs | backlight_state_);
  expanderWrite(data);
  pulseEnable(data);
}

void Pcf8574Lcd::writeByte(uint8_t value, uint8_t rs)
{
  writeNibble(static_cast<uint8_t>(value >> 4), rs);
  writeNibble(static_cast<uint8_t>(value & 0x0F), rs);
}

void Pcf8574Lcd::command(uint8_t value)
{
  writeByte(value, 0);
}

void Pcf8574Lcd::init()
{
  // Power-on wait (datasheet requires >40ms after Vcc rises to 2.7V).
  sleepUs(50000);

  // Force the controller into 4-bit mode (HD44780 datasheet fig. 24):
  // three blind 0x03 nibbles, then 0x02 to actually select 4-bit interface.
  writeNibble(0x03, 0);
  sleepUs(4500);
  writeNibble(0x03, 0);
  sleepUs(4500);
  writeNibble(0x03, 0);
  sleepUs(150);
  writeNibble(0x02, 0);

  command(kCmdFunctionSet | kFunction2Line);
  command(kCmdDisplayControl | kDisplayOn);
  clear();
  command(kCmdEntryModeSet | kEntryLeft);
  home();
}

void Pcf8574Lcd::clear()
{
  command(kCmdClearDisplay);
  sleepUs(2000);
}

void Pcf8574Lcd::home()
{
  command(kCmdReturnHome);
  sleepUs(2000);
}

void Pcf8574Lcd::setCursor(int col, int row)
{
  if (row < 0 || row > 1) {
    row = 0;
  }
  command(static_cast<uint8_t>(kCmdSetDdramAddr | (col + kRowOffsets[row])));
}

void Pcf8574Lcd::print(const std::string & text)
{
  for (const char c : text) {
    writeByte(static_cast<uint8_t>(c), kRs);
  }
}

void Pcf8574Lcd::backlight(bool on)
{
  backlight_state_ = on ? kBacklightBit : 0x00;
  expanderWrite(backlight_state_);
}
