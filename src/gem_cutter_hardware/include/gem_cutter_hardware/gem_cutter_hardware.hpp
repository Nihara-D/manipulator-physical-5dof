#ifndef GEM_CUTTER_HARDWARE__GEM_CUTTER_HARDWARE_HPP_
#define GEM_CUTTER_HARDWARE__GEM_CUTTER_HARDWARE_HPP_

#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
#include <cmath>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "gem_cutter_hardware/serial_interface.hpp"

namespace gem_cutter_hardware
{

class GemCutterHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Serial interface
  std::unique_ptr<SerialInterface> serial_interface_;

  // Joint mapping: ROS joint name -> servo ID
  std::unordered_map<std::string, int> joint_to_servo_map_;

  // Joint calibration: servo offset and direction reversal per joint
  struct JointCalibration {
    double servo_offset = 90.0;      // ESP32 servo angle offset (degrees)
    bool reverse_direction = false;   // Reverse positive direction
  };
  std::unordered_map<std::string, JointCalibration> joint_calibration_;

  // Joint state storage
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_commands_;
  std::vector<double> last_sent_commands_;  // Track last sent commands to avoid redundant writes

  // Joint names
  std::vector<std::string> joint_names_;

  // Configuration
  std::string serial_port_;
  int baud_rate_;
  std::string joint_mapping_file_;
  std::string joint_calibration_file_;

  // Rate limiting for serial commands (to prevent ESP32 overload)
  rclcpp::Time last_command_time_;
  double min_command_interval_ = 0.010;  // Minimum 10ms between command batches (100Hz max, but we send batches)

  // Joint angle conversion: radians <-> degrees
  double radToDeg(double rad) const { return rad * 180.0 / M_PI; }
  double degToRad(double deg) const { return deg * M_PI / 180.0; }

  // Convert joint angle (radians) to servo angle (degrees) with calibration
  double jointToServoAngle(const std::string & joint_name, double joint_angle_rad) const;
  
  // Convert servo angle (degrees) to joint angle (radians) with calibration
  double servoToJointAngle(const std::string & joint_name, double servo_angle_deg) const;

  // Load joint mapping from YAML file
  bool loadJointMapping(const std::string & file_path);
  
  // Load joint calibration from YAML file
  bool loadJointCalibration(const std::string & file_path);
};

}  // namespace gem_cutter_hardware

#endif  // GEM_CUTTER_HARDWARE__GEM_CUTTER_HARDWARE_HPP_

