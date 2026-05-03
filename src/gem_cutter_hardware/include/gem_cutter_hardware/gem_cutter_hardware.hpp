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
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "gem_cutter_hardware/pca9685_interface.hpp"

namespace gem_cutter_hardware
{

class GemCutterHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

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
  // PCA9685 I2C driver (replaces the old ESP32 serial interface)
  std::unique_ptr<PCA9685Interface> pca9685_;

  // Joint mapping: ROS joint name -> PCA9685 channel (0-15)
  std::unordered_map<std::string, int> joint_to_channel_map_;

  // Per-channel servo PWM calibration (raw PCA9685 ticks: min=70, mid=280, max=490)
  std::unordered_map<int, ServoCalibration> servo_calibrations_;

  // Per-joint mechanical calibration (offset and direction)
  struct JointCalibration {
    double offset_deg = 0.0;       // Offset added to joint angle in degrees before sending to servo
    bool reverse_direction = false; // If true, negate the joint angle before sending
  };
  std::unordered_map<std::string, JointCalibration> joint_calibration_;

  // Joint state storage
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_commands_;
  std::vector<double> prev_hw_commands_;  // Track previous commands to skip redundant I2C writes

  // Joint names (ordered as declared in URDF ros2_control tag)
  std::vector<std::string> joint_names_;

  // PCA9685 / I2C configuration parameters (from ros2_control xacro)
  int i2c_bus_;
  int i2c_address_;
  double pwm_frequency_;
  std::string servo_calibration_file_;
  std::string joint_mapping_file_;
  std::string joint_calibration_file_;

  // Write-skipping threshold: minimum change in degrees to trigger an I2C write
  static constexpr double COMMAND_THRESHOLD_DEG = 0.05;

  // Smoothing: simple exponential filter factor for position feedback.
  // 1.0 = no smoothing (immediate), lower = slower tracking.
  // At 50Hz update rate, 0.5 gives ~29ms time constant (matches 0.3 @ 100Hz).
  static constexpr double POSITION_SMOOTHING_FACTOR = 0.8;

  // Previous positions for velocity calculation
  std::vector<double> prev_positions_;

  // Convert joint angle (radians from ros2_control) to servo angle (degrees for PCA9685)
  double jointRadToServoDeg(const std::string & joint_name, double joint_angle_rad) const;

  // Load joint-name-to-PCA9685-channel mapping from YAML
  bool loadJointMapping(const std::string & file_path);

  // Load per-channel servo PWM calibration from YAML
  bool loadServoCalibration(const std::string & file_path);

  // Load per-joint offset / direction calibration from YAML
  bool loadJointCalibration(const std::string & file_path);
};

}  // namespace gem_cutter_hardware

#endif  // GEM_CUTTER_HARDWARE__GEM_CUTTER_HARDWARE_HPP_
