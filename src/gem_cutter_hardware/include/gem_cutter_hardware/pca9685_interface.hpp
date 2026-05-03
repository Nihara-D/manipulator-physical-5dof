#ifndef GEM_CUTTER_HARDWARE__PCA9685_INTERFACE_HPP_
#define GEM_CUTTER_HARDWARE__PCA9685_INTERFACE_HPP_

#include <string>
#include <vector>
#include <mutex>
#include <atomic>
#include <cstdint>
#include <rclcpp/rclcpp.hpp>

namespace gem_cutter_hardware
{

// PCA9685 register addresses
constexpr uint8_t PCA9685_MODE1        = 0x00;
constexpr uint8_t PCA9685_MODE2        = 0x01;
constexpr uint8_t PCA9685_LED0_ON_L    = 0x06;
constexpr uint8_t PCA9685_LED0_ON_H    = 0x07;
constexpr uint8_t PCA9685_LED0_OFF_L   = 0x08;
constexpr uint8_t PCA9685_LED0_OFF_H   = 0x09;
constexpr uint8_t PCA9685_ALL_LED_ON_L = 0xFA;
constexpr uint8_t PCA9685_PRESCALE     = 0xFE;

// MODE1 register bits
constexpr uint8_t PCA9685_MODE1_RESTART = 0x80;
constexpr uint8_t PCA9685_MODE1_SLEEP   = 0x10;
constexpr uint8_t PCA9685_MODE1_AI      = 0x20;  // Auto-increment

// PCA9685 constants
constexpr double PCA9685_OSC_CLOCK_HZ = 25000000.0;  // 25 MHz internal oscillator
constexpr int PCA9685_RESOLUTION = 4096;              // 12-bit PWM resolution
constexpr int PCA9685_MAX_CHANNELS = 16;

// I2C retry parameters for transient bus errors (EAGAIN / EBUSY)
constexpr int I2C_MAX_RETRIES = 5;
constexpr int I2C_RETRY_DELAY_MS = 10;

// Servo PWM calibration data for a single channel.
// Values are in raw PCA9685 ticks (0–4095), NOT microseconds.
// Using ticks directly avoids rounding errors from µs conversion and matches
// the values typically obtained during hands-on servo calibration.
struct ServoCalibration
{
  int channel = -1;
  uint16_t min_ticks = 70;    // PCA9685 ticks at -100 degrees
  uint16_t mid_ticks = 280;   // PCA9685 ticks at 0 degrees (neutral)
  uint16_t max_ticks = 490;   // PCA9685 ticks at +100 degrees
};

class PCA9685Interface
{
public:
  // i2c_bus: I2C bus number (e.g. 1 for /dev/i2c-1)
  // i2c_address: PCA9685 I2C address (default 0x40)
  // pwm_frequency: PWM output frequency in Hz (50Hz for servos)
  PCA9685Interface(int i2c_bus = 1, int i2c_address = 0x40, double pwm_frequency = 50.0);
  ~PCA9685Interface();

  // Initialize the PCA9685: open I2C bus, configure prescaler, enable outputs
  bool initialize();

  // Cleanly shut down: disable all outputs and close I2C file descriptor
  void shutdown();

  bool isInitialized() const;

  // Set raw PWM pulse width in microseconds for a given channel (0-15)
  bool setPulseWidth(int channel, double pulse_us);

  // Set servo position by angle in degrees within the calibrated range
  // angle_deg: servo angle in degrees (-100 to +100)
  // calib: per-channel calibration (min/max/center pulse widths)
  bool setServoAngle(int channel, double angle_deg, const ServoCalibration & calib);

  // Batch-write multiple contiguous channels in a single I2C transaction.
  // Uses PCA9685 auto-increment to write all channel registers at once,
  // reducing per-cycle I2C overhead from N system calls to 1.
  // off_ticks_vec[0] applies to start_channel, [1] to start_channel+1, etc.
  bool setBatchChannelPWM(int start_channel, const std::vector<uint16_t> & off_ticks_vec);

  // Pure computation: convert angle (-100..+100 deg) to PCA9685 ticks using calibration.
  // No I2C involved; safe to call from any thread.
  static uint16_t angleToTicks(double angle_deg, const ServoCalibration & calib);

  // Turn off all PWM outputs (all channels to 0)
  bool disableAllOutputs();

  // Get the PWM period in microseconds (20000 for 50Hz)
  double getPeriodUs() const { return period_us_; }

private:
  // Low-level I2C register read/write via Linux i2c-dev
  bool writeRegister(uint8_t reg, uint8_t value);
  bool readRegister(uint8_t reg, uint8_t * value);

  // Set the ON/OFF tick values for a given channel
  bool setChannelPWM(int channel, uint16_t on_ticks, uint16_t off_ticks);

  // Convert a pulse width in microseconds to PCA9685 tick count
  uint16_t pulseUsToTicks(double pulse_us) const;

  int i2c_bus_;
  int i2c_address_;
  double pwm_frequency_;
  int i2c_fd_;
  bool initialized_;
  double period_us_;       // PWM period in microseconds (e.g. 20000 for 50Hz)
  double tick_duration_us_; // Duration of one tick in microseconds
};

}  // namespace gem_cutter_hardware

#endif  // GEM_CUTTER_HARDWARE__PCA9685_INTERFACE_HPP_
