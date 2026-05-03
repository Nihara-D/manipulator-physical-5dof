#include "gem_cutter_hardware/pca9685_interface.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <cmath>
#include <cstring>
#include <thread>
#include <chrono>

namespace gem_cutter_hardware
{

PCA9685Interface::PCA9685Interface(int i2c_bus, int i2c_address, double pwm_frequency)
: i2c_bus_(i2c_bus),
  i2c_address_(i2c_address),
  pwm_frequency_(pwm_frequency),
  i2c_fd_(-1),
  initialized_(false),
  period_us_(1000000.0 / pwm_frequency),     // e.g. 20000us for 50Hz
  tick_duration_us_(period_us_ / PCA9685_RESOLUTION)  // ~4.88us per tick at 50Hz
{
}

PCA9685Interface::~PCA9685Interface()
{
  shutdown();
}

bool PCA9685Interface::initialize()
{
  auto logger = rclcpp::get_logger("PCA9685Interface");

  // Build the I2C device path from the bus number
  std::string i2c_device_path = "/dev/i2c-" + std::to_string(i2c_bus_);

  i2c_fd_ = open(i2c_device_path.c_str(), O_RDWR);
  if (i2c_fd_ < 0) {
    RCLCPP_ERROR(logger, "Failed to open I2C device: %s (errno: %s)",
                 i2c_device_path.c_str(), strerror(errno));
    RCLCPP_ERROR(logger,
                 "Ensure I2C is enabled and user has permission to access %s",
                 i2c_device_path.c_str());
    return false;
  }

  // Set the I2C slave address
  if (ioctl(i2c_fd_, I2C_SLAVE, i2c_address_) < 0) {
    RCLCPP_ERROR(logger, "Failed to set I2C slave address 0x%02X (errno: %s)",
                 i2c_address_, strerror(errno));
    close(i2c_fd_);
    i2c_fd_ = -1;
    return false;
  }

  RCLCPP_INFO(logger, "Opened I2C bus %s, address 0x%02X",
              i2c_device_path.c_str(), i2c_address_);

  // --- PCA9685 initialisation sequence ---

  // 1. Put the chip to sleep so we can change the prescaler
  if (!writeRegister(PCA9685_MODE1, PCA9685_MODE1_SLEEP)) {
    RCLCPP_ERROR(logger, "Failed to put PCA9685 into sleep mode");
    close(i2c_fd_);
    i2c_fd_ = -1;
    return false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(5));

  // 2. Set the PWM frequency via the prescaler register
  //    prescale = round(osc_clock / (resolution * frequency)) - 1
  int prescale_value = static_cast<int>(
    std::round(PCA9685_OSC_CLOCK_HZ / (PCA9685_RESOLUTION * pwm_frequency_)) - 1);
  // Clamp to valid range (3-255)
  prescale_value = std::max(3, std::min(255, prescale_value));

  if (!writeRegister(PCA9685_PRESCALE, static_cast<uint8_t>(prescale_value))) {
    RCLCPP_ERROR(logger, "Failed to set PCA9685 prescaler to %d", prescale_value);
    close(i2c_fd_);
    i2c_fd_ = -1;
    return false;
  }
  RCLCPP_INFO(logger, "PCA9685 prescaler set to %d for %.1f Hz PWM",
              prescale_value, pwm_frequency_);
  std::this_thread::sleep_for(std::chrono::milliseconds(5));

  // 3. Wake up with RESTART and auto-increment enabled
  if (!writeRegister(PCA9685_MODE1,
                     PCA9685_MODE1_RESTART | PCA9685_MODE1_AI)) {
    RCLCPP_ERROR(logger, "Failed to restart PCA9685");
    close(i2c_fd_);
    i2c_fd_ = -1;
    return false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(5));

  // Recalculate actual tick duration based on the prescaler we wrote
  // actual_freq = osc_clock / (resolution * (prescale + 1))
  double actual_frequency =
    PCA9685_OSC_CLOCK_HZ / (PCA9685_RESOLUTION * (prescale_value + 1));
  period_us_ = 1000000.0 / actual_frequency;
  tick_duration_us_ = period_us_ / PCA9685_RESOLUTION;

  RCLCPP_INFO(logger,
              "PCA9685 initialised: actual PWM freq %.2f Hz, period %.1f us, tick %.3f us",
              actual_frequency, period_us_, tick_duration_us_);

  initialized_ = true;
  return true;
}

void PCA9685Interface::shutdown()
{
  if (initialized_) {
    disableAllOutputs();
  }
  initialized_ = false;

  if (i2c_fd_ >= 0) {
    close(i2c_fd_);
    i2c_fd_ = -1;
    RCLCPP_INFO(rclcpp::get_logger("PCA9685Interface"), "I2C interface closed");
  }
}

bool PCA9685Interface::isInitialized() const
{
  return initialized_;
}

bool PCA9685Interface::writeRegister(uint8_t reg, uint8_t value)
{
  if (i2c_fd_ < 0) {
    return false;
  }
  uint8_t buffer[2] = {reg, value};

  // Retry on transient errors (EAGAIN / EBUSY) that can occur on shared or
  // slow I2C buses, especially during PCA9685 sleep ↔ wake transitions.
  for (int attempt = 0; attempt < I2C_MAX_RETRIES; ++attempt) {
    ssize_t written = write(i2c_fd_, buffer, 2);
    if (written == 2) {
      return true;
    }
    if (errno == EAGAIN || errno == EBUSY) {
      RCLCPP_DEBUG(rclcpp::get_logger("PCA9685Interface"),
                   "I2C write retry %d/%d: reg=0x%02X val=0x%02X (errno: %s)",
                   attempt + 1, I2C_MAX_RETRIES, reg, value, strerror(errno));
      std::this_thread::sleep_for(std::chrono::milliseconds(I2C_RETRY_DELAY_MS));
      continue;
    }
    break;  // Non-retryable error
  }

  RCLCPP_WARN(rclcpp::get_logger("PCA9685Interface"),
              "I2C write failed: reg=0x%02X val=0x%02X (errno: %s)",
              reg, value, strerror(errno));
  return false;
}

bool PCA9685Interface::readRegister(uint8_t reg, uint8_t * value)
{
  if (i2c_fd_ < 0 || value == nullptr) {
    return false;
  }

  for (int attempt = 0; attempt < I2C_MAX_RETRIES; ++attempt) {
    // Write the register address, then read one byte back
    ssize_t written = write(i2c_fd_, &reg, 1);
    if (written != 1) {
      if (errno == EAGAIN || errno == EBUSY) {
        std::this_thread::sleep_for(std::chrono::milliseconds(I2C_RETRY_DELAY_MS));
        continue;
      }
      return false;
    }
    ssize_t bytes_read = read(i2c_fd_, value, 1);
    if (bytes_read == 1) {
      return true;
    }
    if (errno == EAGAIN || errno == EBUSY) {
      std::this_thread::sleep_for(std::chrono::milliseconds(I2C_RETRY_DELAY_MS));
      continue;
    }
    return false;
  }
  return false;
}

bool PCA9685Interface::setChannelPWM(int channel, uint16_t on_ticks, uint16_t off_ticks)
{
  if (i2c_fd_ < 0 || channel < 0 || channel >= PCA9685_MAX_CHANNELS) {
    return false;
  }

  // Each channel occupies 4 consecutive registers starting at LED0_ON_L
  uint8_t base_reg = PCA9685_LED0_ON_L + 4 * channel;

  // Write all 4 bytes in a single I2C transaction (auto-increment is enabled)
  uint8_t buffer[5] = {
    base_reg,
    static_cast<uint8_t>(on_ticks & 0xFF),          // ON_L
    static_cast<uint8_t>((on_ticks >> 8) & 0x0F),   // ON_H
    static_cast<uint8_t>(off_ticks & 0xFF),          // OFF_L
    static_cast<uint8_t>((off_ticks >> 8) & 0x0F)   // OFF_H
  };

  ssize_t written = write(i2c_fd_, buffer, 5);
  if (written != 5) {
    RCLCPP_WARN(rclcpp::get_logger("PCA9685Interface"),
                "Failed to set PWM for channel %d (errno: %s)", channel, strerror(errno));
    return false;
  }
  return true;
}

uint16_t PCA9685Interface::pulseUsToTicks(double pulse_us) const
{
  // Convert pulse width in microseconds to PCA9685 tick count
  // ticks = pulse_us / tick_duration_us
  int ticks = static_cast<int>(std::round(pulse_us / tick_duration_us_));
  // Clamp to valid 12-bit range
  return static_cast<uint16_t>(std::max(0, std::min(4095, ticks)));
}

bool PCA9685Interface::setPulseWidth(int channel, double pulse_us)
{
  if (!initialized_) {
    return false;
  }

  // Clamp pulse width to be within one PWM period
  pulse_us = std::max(0.0, std::min(period_us_, pulse_us));

  uint16_t off_ticks = pulseUsToTicks(pulse_us);

  // Turn on at tick 0, turn off after the desired pulse width
  return setChannelPWM(channel, 0, off_ticks);
}

uint16_t PCA9685Interface::angleToTicks(
  double angle_deg, const ServoCalibration & calib)
{
  // Clamp angle to the valid servo range
  angle_deg = std::max(-100.0, std::min(100.0, angle_deg));

  // Linear mapping from angle to PCA9685 ticks, matching the proven ESP32 formula:
  //   ticks = map(angle, -100, 100, SERVO_MIN, SERVO_MAX)
  // Piecewise interpolation through mid_ticks handles potential asymmetry.
  uint16_t ticks;
  if (angle_deg >= 0.0) {
    // 0° → mid_ticks, +100° → max_ticks
    double ratio = angle_deg / 100.0;
    ticks = static_cast<uint16_t>(std::round(
      calib.mid_ticks + ratio * (calib.max_ticks - calib.mid_ticks)));
  } else {
    // -100° → min_ticks, 0° → mid_ticks
    double ratio = (angle_deg + 100.0) / 100.0;
    ticks = static_cast<uint16_t>(std::round(
      calib.min_ticks + ratio * (calib.mid_ticks - calib.min_ticks)));
  }

  // Clamp to 12-bit range for safety
  return std::min(ticks, static_cast<uint16_t>(4095));
}

bool PCA9685Interface::setServoAngle(
  int channel, double angle_deg, const ServoCalibration & calib)
{
  if (!initialized_) {
    return false;
  }
  uint16_t ticks = angleToTicks(angle_deg, calib);
  // Turn on at tick 0, turn off at the computed tick
  return setChannelPWM(channel, 0, ticks);
}

bool PCA9685Interface::setBatchChannelPWM(
  int start_channel, const std::vector<uint16_t> & off_ticks_vec)
{
  if (i2c_fd_ < 0 || start_channel < 0) {
    return false;
  }

  int channel_count = static_cast<int>(off_ticks_vec.size());
  if (channel_count == 0 || start_channel + channel_count > PCA9685_MAX_CHANNELS) {
    return false;
  }

  // Auto-increment is enabled, so we can write all channels in one I2C transaction.
  // Buffer: [start_register, ON_L0, ON_H0, OFF_L0, OFF_H0, ON_L1, ...]
  // This replaces N separate write() syscalls with a single one.
  size_t data_bytes = static_cast<size_t>(4 * channel_count);
  std::vector<uint8_t> buffer(1 + data_bytes);
  buffer[0] = PCA9685_LED0_ON_L + static_cast<uint8_t>(4 * start_channel);

  for (int i = 0; i < channel_count; ++i) {
    uint16_t off = off_ticks_vec[static_cast<size_t>(i)];
    size_t base_idx = 1 + static_cast<size_t>(4 * i);
    buffer[base_idx + 0] = 0x00;                              // ON_L  (turn on at cycle start)
    buffer[base_idx + 1] = 0x00;                              // ON_H
    buffer[base_idx + 2] = static_cast<uint8_t>(off & 0xFF);  // OFF_L
    buffer[base_idx + 3] = static_cast<uint8_t>((off >> 8) & 0x0F);  // OFF_H
  }

  ssize_t written = ::write(i2c_fd_, buffer.data(), buffer.size());
  if (written != static_cast<ssize_t>(buffer.size())) {
    RCLCPP_WARN(rclcpp::get_logger("PCA9685Interface"),
                "Batch I2C write failed: expected %zu bytes, wrote %zd (errno: %s)",
                buffer.size(), written, strerror(errno));
    return false;
  }
  return true;
}

bool PCA9685Interface::disableAllOutputs()
{
  if (i2c_fd_ < 0) {
    return false;
  }

  // Set all channels to fully OFF (bit 4 of OFF_H = full OFF)
  bool success = true;
  for (int channel = 0; channel < PCA9685_MAX_CHANNELS; ++channel) {
    // Setting ON to 0 and OFF to 4096 turns the output fully off
    if (!setChannelPWM(channel, 0, 4096)) {
      success = false;
    }
  }

  RCLCPP_INFO(rclcpp::get_logger("PCA9685Interface"), "All PWM outputs disabled");
  return success;
}

}  // namespace gem_cutter_hardware
