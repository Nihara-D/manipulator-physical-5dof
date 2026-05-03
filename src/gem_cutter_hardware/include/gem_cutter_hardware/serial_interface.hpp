#ifndef GEM_CUTTER_HARDWARE__SERIAL_INTERFACE_HPP_
#define GEM_CUTTER_HARDWARE__SERIAL_INTERFACE_HPP_

#include <string>
#include <vector>
#include <memory>
#include <mutex>
#include <thread>
#include <atomic>
#include <rclcpp/rclcpp.hpp>

namespace gem_cutter_hardware
{

struct ServoStatus
{
  int id;
  double angle;  // degrees (0-180)
  int us;        // microseconds
  int min_us;
  int max_us;
  int center_us;
};

class SerialInterface
{
public:
  SerialInterface(const std::string & port, int baud_rate = 115200);
  ~SerialInterface();

  bool initialize();
  void shutdown();

  // Send commands to ESP32
  bool setServoAngle(int servo_id, double angle);
  bool setServoUs(int servo_id, int us);
  bool enableOutputs(bool enable);
  bool requestStatus();

  // Get current status
  std::vector<ServoStatus> getServoStatus() const;
  bool isEnabled() const;
  bool isConnected() const;

private:
  void readThread();
  void processIncomingData(const std::string & line);
  bool sendCommand(const std::string & command);

  std::string port_;
  int baud_rate_;
  int serial_fd_;
  std::atomic<bool> running_;
  std::thread read_thread_;

  mutable std::mutex status_mutex_;
  std::vector<ServoStatus> servo_status_;
  bool enabled_;
  bool connected_;
};

}  // namespace gem_cutter_hardware

#endif  // GEM_CUTTER_HARDWARE__SERIAL_INTERFACE_HPP_

