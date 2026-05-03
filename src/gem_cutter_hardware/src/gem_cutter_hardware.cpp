#include "gem_cutter_hardware/gem_cutter_hardware.hpp"
#include <cmath>
#include <fstream>
#include <thread>
#include <chrono>
#include <limits>
#include <yaml-cpp/yaml.h>

namespace gem_cutter_hardware
{

hardware_interface::CallbackReturn GemCutterHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // --- Read hardware parameters from the ros2_control xacro tag ---
  i2c_bus_ = std::stoi(info_.hardware_parameters.at("i2c_bus"));
  i2c_address_ = std::stoi(info_.hardware_parameters.at("i2c_address"), nullptr, 0);
  pwm_frequency_ = std::stod(info_.hardware_parameters.at("pwm_frequency"));

  auto param_or_default = [&](const std::string & key, const std::string & fallback) {
    auto it = info_.hardware_parameters.find(key);
    return (it != info_.hardware_parameters.end()) ? it->second : fallback;
  };
  servo_calibration_file_ = param_or_default("servo_calibration_file", "");
  joint_mapping_file_     = param_or_default("joint_mapping_file", "");
  joint_calibration_file_ = param_or_default("joint_calibration_file", "");

  // --- Build joint name list from URDF ros2_control declaration ---
  joint_names_.clear();
  for (const hardware_interface::ComponentInfo & joint : info_.joints) {
    joint_names_.push_back(joint.name);
  }

  hw_positions_.resize(joint_names_.size(), 0.0);
  hw_velocities_.resize(joint_names_.size(), 0.0);
  hw_commands_.resize(joint_names_.size(), 0.0);
  prev_hw_commands_.resize(joint_names_.size(), std::numeric_limits<double>::quiet_NaN());
  prev_positions_.resize(joint_names_.size(), 0.0);

  // --- Load joint → PCA9685 channel mapping ---
  if (!joint_mapping_file_.empty()) {
    if (!loadJointMapping(joint_mapping_file_)) {
      RCLCPP_WARN(rclcpp::get_logger("GemCutterHardware"),
                  "Failed to load joint mapping file, using defaults");
    }
  }
  if (joint_to_channel_map_.empty()) {
    // Fallback default: channels 0-4, bottom joint to top (EE)
    joint_to_channel_map_["joint1_base_yaw"]        = 0;
    joint_to_channel_map_["joint2_shoulder_pitch"]   = 1;
    joint_to_channel_map_["joint3_elbow_pitch"]      = 2;
    joint_to_channel_map_["joint4_wrist_pitch"]      = 3;
    joint_to_channel_map_["joint5_wrist_roll"]       = 4;
  }

  // --- Load per-channel servo PWM calibration ---
  if (!servo_calibration_file_.empty()) {
    if (!loadServoCalibration(servo_calibration_file_)) {
      RCLCPP_WARN(rclcpp::get_logger("GemCutterHardware"),
                  "Failed to load servo calibration file, using defaults");
    }
  }
  // Ensure default calibration exists for every mapped channel
  // Defaults match the tested values: SERVO_MIN=70, SERVO_MID=280, SERVO_MAX=490
  for (const auto & [joint_name, channel] : joint_to_channel_map_) {
    if (servo_calibrations_.find(channel) == servo_calibrations_.end()) {
      servo_calibrations_[channel] = ServoCalibration{channel, 70, 280, 490};
      RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"),
                  "Using default tick calibration for channel %d (min=70, mid=280, max=490)",
                  channel);
    }
  }

  // --- Load per-joint offset / direction calibration ---
  if (!joint_calibration_file_.empty()) {
    if (!loadJointCalibration(joint_calibration_file_)) {
      RCLCPP_WARN(rclcpp::get_logger("GemCutterHardware"),
                  "Failed to load joint calibration file, using defaults");
    }
  }
  for (const auto & joint_name : joint_names_) {
    if (joint_calibration_.find(joint_name) == joint_calibration_.end()) {
      joint_calibration_[joint_name] = JointCalibration{0.0, false};
    }
  }

  RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"),
              "Initialised with %zu joints, I2C bus %d, address 0x%02X, PWM %.0f Hz",
              joint_names_.size(), i2c_bus_, i2c_address_, pwm_frequency_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn GemCutterHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Create the PCA9685 I2C driver instance (does not open I2C yet)
  pca9685_ = std::make_unique<PCA9685Interface>(i2c_bus_, i2c_address_, pwm_frequency_);

  RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"),
              "Configured PCA9685 interface: /dev/i2c-%d @ 0x%02X, %.0f Hz",
              i2c_bus_, i2c_address_, pwm_frequency_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> GemCutterHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        joint_names_[i], hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> GemCutterHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_commands_[i]));
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn GemCutterHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Open the I2C bus and initialise PCA9685 (sets prescaler, enables auto-increment)
  if (!pca9685_->initialize()) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"),
                 "Failed to initialise PCA9685 on /dev/i2c-%d", i2c_bus_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Read initial joint positions from ros2_control config (initial_value parameters)
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    double initial_value = 0.0;
    for (const hardware_interface::ComponentInfo & joint : info_.joints) {
      if (joint.name == joint_names_[i]) {
        for (const hardware_interface::InterfaceInfo & state_if : joint.state_interfaces) {
          if (state_if.name == hardware_interface::HW_IF_POSITION &&
              !state_if.initial_value.empty())
          {
            try {
              initial_value = std::stod(state_if.initial_value);
            } catch (const std::exception & e) {
              RCLCPP_WARN(rclcpp::get_logger("GemCutterHardware"),
                          "Failed to parse initial_value for %s: %s",
                          joint_names_[i].c_str(), state_if.initial_value.c_str());
            }
          }
        }
        break;
      }
    }

    hw_positions_[i]  = initial_value;
    hw_commands_[i]   = initial_value;
    hw_velocities_[i] = 0.0;
    prev_positions_[i] = initial_value;

    // Send the initial (home) position to the servo if this joint is mapped
    auto channel_it = joint_to_channel_map_.find(joint_names_[i]);
    if (channel_it != joint_to_channel_map_.end()) {
      int channel = channel_it->second;
      double servo_deg = jointRadToServoDeg(joint_names_[i], initial_value);
      const auto & calib = servo_calibrations_[channel];
      pca9685_->setServoAngle(channel, servo_deg, calib);
      prev_hw_commands_[i] = initial_value;

      RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"),
                  "Joint '%s' → channel %d homed to %.2f rad (%.1f deg)",
                  joint_names_[i].c_str(), channel, initial_value, servo_deg);
    }
  }

  // Small delay to let servos reach their home positions
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"),
              "Hardware activated – PCA9685 driving %zu servo channels",
              joint_to_channel_map_.size());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn GemCutterHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (pca9685_) {
    pca9685_->shutdown();
  }
  RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"), "Hardware deactivated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type GemCutterHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  // PCA9685 is a PWM generator — it has no position-feedback capability.
  // We track positions by smoothly moving the reported state toward the last
  // commanded position.  This gives the trajectory controller a realistic
  // (if approximate) view of the robot state.

  double dt = period.seconds() > 0.0 ? period.seconds() : 0.01;

  for (size_t i = 0; i < joint_names_.size(); ++i) {
    double target = hw_commands_[i];

    // Exponential smoothing toward the commanded position
    double smoothed = hw_positions_[i] +
                      POSITION_SMOOTHING_FACTOR * (target - hw_positions_[i]);

    // Calculate velocity from the position change
    if (dt > 0.0) {
      hw_velocities_[i] = (smoothed - prev_positions_[i]) / dt;
    } else {
      hw_velocities_[i] = 0.0;
    }

    prev_positions_[i] = hw_positions_[i];
    hw_positions_[i] = smoothed;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type GemCutterHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!pca9685_ || !pca9685_->isInitialized()) {
    return hardware_interface::return_type::ERROR;
  }

  // Check whether any command has changed enough to warrant an I2C write.
  // This avoids sending identical tick values every cycle when the arm is idle.
  bool any_changed = false;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    auto channel_it = joint_to_channel_map_.find(joint_names_[i]);
    if (channel_it == joint_to_channel_map_.end()) {
      continue;
    }

    double servo_deg = jointRadToServoDeg(joint_names_[i], hw_commands_[i]);
    double prev_deg = std::isnan(prev_hw_commands_[i])
                        ? std::numeric_limits<double>::max()
                        : jointRadToServoDeg(joint_names_[i], prev_hw_commands_[i]);
    if (std::abs(servo_deg - prev_deg) >= COMMAND_THRESHOLD_DEG) {
      any_changed = true;
      break;
    }
  }

  if (!any_changed) {
    return hardware_interface::return_type::OK;
  }

  // Determine the contiguous channel range spanned by the mapped joints
  int min_channel = PCA9685_MAX_CHANNELS;
  int max_channel = -1;
  for (const auto & [joint_name, channel] : joint_to_channel_map_) {
    min_channel = std::min(min_channel, channel);
    max_channel = std::max(max_channel, channel);
  }
  if (min_channel > max_channel) {
    return hardware_interface::return_type::OK;
  }

  // Build a contiguous tick buffer covering channels min_channel..max_channel.
  // Any unmapped channel in the span gets mid_ticks (neutral) as a safe default.
  int channel_span = max_channel - min_channel + 1;
  std::vector<uint16_t> batch_ticks(static_cast<size_t>(channel_span), 280);

  for (size_t i = 0; i < joint_names_.size(); ++i) {
    auto channel_it = joint_to_channel_map_.find(joint_names_[i]);
    if (channel_it == joint_to_channel_map_.end()) {
      continue;
    }

    int channel = channel_it->second;
    double servo_deg = jointRadToServoDeg(joint_names_[i], hw_commands_[i]);
    const auto & calib = servo_calibrations_[channel];

    batch_ticks[static_cast<size_t>(channel - min_channel)] =
      PCA9685Interface::angleToTicks(servo_deg, calib);
    prev_hw_commands_[i] = hw_commands_[i];
  }

  // Single I2C transaction for all channels (replaces 5 separate writes)
  if (!pca9685_->setBatchChannelPWM(min_channel, batch_ticks)) {
    RCLCPP_WARN(rclcpp::get_logger("GemCutterHardware"),
                "Batch I2C write failed for channels %d–%d", min_channel, max_channel);
  }

  return hardware_interface::return_type::OK;
}

// ─── Angle conversion ──────────────────────────────────────────────────────────

double GemCutterHardware::jointRadToServoDeg(
  const std::string & joint_name, double joint_angle_rad) const
{
  // 1. Convert radians to degrees
  double angle_deg = joint_angle_rad * 180.0 / M_PI;

  // 2. Apply per-joint calibration offset
  auto calib_it = joint_calibration_.find(joint_name);
  if (calib_it != joint_calibration_.end()) {
    if (calib_it->second.reverse_direction) {
      angle_deg = -angle_deg;
    }
    angle_deg += calib_it->second.offset_deg;
  }

  // 3. Clamp to the physical servo range (-100 to +100 degrees)
  angle_deg = std::max(-100.0, std::min(100.0, angle_deg));

  return angle_deg;
}

// ─── YAML loaders ──────────────────────────────────────────────────────────────

bool GemCutterHardware::loadJointMapping(const std::string & file_path)
{
  try {
    YAML::Node config = YAML::LoadFile(file_path);
    if (config["joint_mapping"]) {
      for (const auto & item : config["joint_mapping"]) {
        std::string joint_name = item.first.as<std::string>();
        int channel = item.second.as<int>();
        joint_to_channel_map_[joint_name] = channel;
        RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"),
                    "Mapped joint '%s' → PCA9685 channel %d", joint_name.c_str(), channel);
      }
      return true;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"),
                 "Failed to load joint mapping: %s", e.what());
  }
  return false;
}

bool GemCutterHardware::loadServoCalibration(const std::string & file_path)
{
  try {
    YAML::Node config = YAML::LoadFile(file_path);
    if (config["servos"]) {
      for (const auto & servo_node : config["servos"]) {
        ServoCalibration calib;
        calib.channel   = servo_node["channel"].as<int>();
        calib.min_ticks = servo_node["min_ticks"].as<uint16_t>();
        calib.mid_ticks = servo_node["mid_ticks"].as<uint16_t>();
        calib.max_ticks = servo_node["max_ticks"].as<uint16_t>();
        servo_calibrations_[calib.channel] = calib;
        RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"),
                    "Servo calibration ch %d: min=%d ticks, mid=%d ticks, max=%d ticks",
                    calib.channel, calib.min_ticks, calib.mid_ticks, calib.max_ticks);
      }
      return true;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"),
                 "Failed to load servo calibration: %s", e.what());
  }
  return false;
}

bool GemCutterHardware::loadJointCalibration(const std::string & file_path)
{
  try {
    YAML::Node config = YAML::LoadFile(file_path);
    if (config["joint_calibration"]) {
      for (const auto & item : config["joint_calibration"]) {
        std::string joint_name = item.first.as<std::string>();
        JointCalibration calib;
        if (item.second["offset_deg"]) {
          calib.offset_deg = item.second["offset_deg"].as<double>();
        }
        if (item.second["reverse_direction"]) {
          calib.reverse_direction = item.second["reverse_direction"].as<bool>();
        }
        joint_calibration_[joint_name] = calib;
        RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"),
                    "Joint calibration '%s': offset=%.1f°, reverse=%s",
                    joint_name.c_str(), calib.offset_deg,
                    calib.reverse_direction ? "true" : "false");
      }
      return true;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"),
                 "Failed to load joint calibration: %s", e.what());
  }
  return false;
}

}  // namespace gem_cutter_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  gem_cutter_hardware::GemCutterHardware, hardware_interface::SystemInterface)
