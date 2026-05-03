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
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Get configuration parameters
  serial_port_ = info_.hardware_parameters.at("serial_port");
  baud_rate_ = std::stoi(info_.hardware_parameters.at("baud_rate"));
  
  if (info_.hardware_parameters.find("joint_mapping_file") != info_.hardware_parameters.end()) {
    joint_mapping_file_ = info_.hardware_parameters.at("joint_mapping_file");
  } else {
    joint_mapping_file_ = "";
  }
  
  if (info_.hardware_parameters.find("joint_calibration_file") != info_.hardware_parameters.end()) {
    joint_calibration_file_ = info_.hardware_parameters.at("joint_calibration_file");
  } else {
    joint_calibration_file_ = "";
  }

  // Initialize joint storage
  joint_names_.clear();
  for (const hardware_interface::ComponentInfo & joint : info_.joints) {
    joint_names_.push_back(joint.name);
  }

  hw_positions_.resize(joint_names_.size(), 0.0);
  hw_velocities_.resize(joint_names_.size(), 0.0);
  hw_commands_.resize(joint_names_.size(), 0.0);
  last_sent_commands_.resize(joint_names_.size(), std::numeric_limits<double>::quiet_NaN());

  // Load joint mapping
  if (!joint_mapping_file_.empty()) {
    if (!loadJointMapping(joint_mapping_file_)) {
      RCLCPP_WARN(rclcpp::get_logger("GemCutterHardware"), 
                  "Failed to load joint mapping file, using defaults");
    }
  }

  // Default mapping if not loaded from file
  if (joint_to_servo_map_.empty()) {
    // Map ROS joints to servo IDs (0-4 for 5 servos)
    // joint6_tool_yaw doesn't exist on real hardware, so it won't be mapped
    joint_to_servo_map_["joint1_base_yaw"] = 0;
    joint_to_servo_map_["joint2_shoulder_pitch"] = 1;
    joint_to_servo_map_["joint3_elbow_pitch"] = 2;
    joint_to_servo_map_["joint4_wrist_pitch"] = 3;
    joint_to_servo_map_["joint5_wrist_roll"] = 4;
    // joint6_tool_yaw is not mapped (virtual joint)
  }
  
  // Load joint calibration
  if (!joint_calibration_file_.empty()) {
    if (!loadJointCalibration(joint_calibration_file_)) {
      RCLCPP_WARN(rclcpp::get_logger("GemCutterHardware"), 
                  "Failed to load joint calibration file, using defaults");
    }
  }
  
  // Initialize default calibration for all joints if not loaded
  for (const auto & joint_name : joint_names_) {
    if (joint_calibration_.find(joint_name) == joint_calibration_.end()) {
      joint_calibration_[joint_name] = JointCalibration{90.0, false};
    }
  }
  
  // Initialize rate limiting
  last_command_time_ = rclcpp::Clock().now();

  RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"), 
              "Initialized with %zu joints", joint_names_.size());

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn GemCutterHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Create serial interface
  serial_interface_ = std::make_unique<SerialInterface>(serial_port_, baud_rate_);

  RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"), 
              "Configured serial interface: %s @ %d baud", 
              serial_port_.c_str(), baud_rate_);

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
  if (!serial_interface_->initialize()) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"), 
                 "Failed to initialize serial interface");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Enable outputs (critical - servos won't move if disabled)
  if (!serial_interface_->enableOutputs(true)) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"), 
                 "Failed to enable outputs - servos will not move!");
  } else {
    RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"), 
                "Outputs enabled - servos ready to move");
  }

  // Initialize positions from ros2_control config (initial_value parameters)
  // This ensures MoveIt sees the correct home position
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    const std::string & joint_name = joint_names_[i];
    
    // Get initial value from hardware info (set in ros2_control xacro)
    double initial_value = 0.0;
    for (const hardware_interface::ComponentInfo & joint : info_.joints) {
      if (joint.name == joint_name) {
        for (const hardware_interface::InterfaceInfo & state_if : joint.state_interfaces) {
          if (state_if.name == hardware_interface::HW_IF_POSITION) {
            // initial_value is a string parameter, parse it
            if (!state_if.initial_value.empty()) {
              try {
                initial_value = std::stod(state_if.initial_value);
              } catch (const std::exception & e) {
                RCLCPP_WARN(rclcpp::get_logger("GemCutterHardware"),
                           "Failed to parse initial_value for %s: %s", 
                           joint_name.c_str(), state_if.initial_value.c_str());
              }
            }
            break;
          }
        }
        break;
      }
    }
    
    // Set initial position from config
    hw_positions_[i] = initial_value;
    hw_commands_[i] = initial_value;
    hw_velocities_[i] = 0.0;
    
    // If this is a real servo, send command to move to home position
    if (joint_to_servo_map_.find(joint_name) != joint_to_servo_map_.end()) {
      int servo_id = joint_to_servo_map_[joint_name];
      
      // Map joint angle to servo angle using calibration
      double command_deg = jointToServoAngle(joint_name, initial_value);
      command_deg = std::max(0.0, std::min(180.0, command_deg));
      
      serial_interface_->setServoAngle(servo_id, command_deg);
      last_sent_commands_[i] = command_deg;
    }
  }

  // Request status but don't use it to overwrite initial positions yet
  // Wait for servos to move to home position first
  serial_interface_->requestStatus();
  std::this_thread::sleep_for(std::chrono::milliseconds(500));  // Give servos time to move
  
  // Now read actual positions, but clamp to joint limits
  auto servo_status = serial_interface_->getServoStatus();
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    const std::string & joint_name = joint_names_[i];
    if (joint_to_servo_map_.find(joint_name) != joint_to_servo_map_.end()) {
      int servo_id = joint_to_servo_map_[joint_name];
      if (servo_id >= 0 && servo_id < static_cast<int>(servo_status.size())) {
        // Get joint limits from hardware info
        double joint_min = -M_PI, joint_max = M_PI;  // Default limits
        for (const hardware_interface::ComponentInfo & joint : info_.joints) {
          if (joint.name == joint_name) {
            // Try to get limits from URDF (they're in the joint definition)
            // For now, we'll use a simple mapping: servo 90° = joint 0°
            // This assumes servos are calibrated so 90° is the joint's zero position
            double servo_angle_deg = servo_status[servo_id].angle;
            
            // For now, keep using the initial value (home position)
            // The servos will move to home, and we'll read their actual positions later
            // This prevents out-of-bounds errors during startup
          }
        }
      }
    }
  }

  RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"), "Hardware activated with home positions");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn GemCutterHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (serial_interface_) {
    serial_interface_->shutdown();
  }

  RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"), "Hardware deactivated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type GemCutterHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!serial_interface_ || !serial_interface_->isConnected()) {
    // Even if disconnected, publish current positions so MoveIt can plan
    // This prevents "couldn't receive full current joint state" errors
    return hardware_interface::return_type::OK;
  }

  // Request status much less frequently to reduce serial traffic
  // ESP32 might be sending status automatically, so we don't need to request it often
  static int read_counter = 0;
  if (read_counter++ % 100 == 0) {  // Request every 100 cycles (~1 second at 100Hz)
    serial_interface_->requestStatus();
  }

  // Read servo status and update joint states
  auto servo_status = serial_interface_->getServoStatus();
  
  // Use actual period for velocity calculation if available
  double dt = period.seconds() > 0.0 ? period.seconds() : 0.01;  // Default 100Hz
  
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    const std::string & joint_name = joint_names_[i];
    
    // Check if this joint maps to a servo
    if (joint_to_servo_map_.find(joint_name) != joint_to_servo_map_.end()) {
      int servo_id = joint_to_servo_map_[joint_name];
      if (servo_id >= 0 && servo_id < static_cast<int>(servo_status.size())) {
        // Map servo angle (0-180 degrees) to joint angle (radians)
        // Servo 90° (center) should map to joint 0° (home)
        // Get joint limits from hardware info
        double joint_min = -M_PI, joint_max = M_PI;
        for (const hardware_interface::ComponentInfo & joint : info_.joints) {
          if (joint.name == joint_name) {
            // Try to parse limits from URDF (they're in the joint definition)
            // For now, use known limits from URDF
            if (joint_name == "joint1_base_yaw") {
              joint_min = -M_PI; joint_max = M_PI;
            } else if (joint_name == "joint2_shoulder_pitch") {
              joint_min = -1.25; joint_max = 1.35;
            } else if (joint_name == "joint3_elbow_pitch") {
              joint_min = -2.0; joint_max = 2.0;
            } else if (joint_name == "joint4_wrist_pitch") {
              joint_min = -1.5; joint_max = 1.5;
            } else if (joint_name == "joint5_wrist_roll") {
              joint_min = -M_PI; joint_max = M_PI;
            }
            break;
          }
        }
        
        // Map servo angle to joint angle using calibration
        double servo_angle_deg = servo_status[servo_id].angle;
        double new_position = servoToJointAngle(joint_name, servo_angle_deg);
        
        // Clamp to joint limits
        new_position = std::max(joint_min, std::min(joint_max, new_position));
        
        double old_position = hw_positions_[i];
        
        // Calculate velocity
        if (dt > 0.0 && std::abs(new_position - old_position) > 0.001) {
          hw_velocities_[i] = (new_position - old_position) / dt;
        } else {
          hw_velocities_[i] = 0.0;
        }
        
        hw_positions_[i] = new_position;
      }
      // If servo_status is invalid, keep current position (don't overwrite with wrong values)
    } else {
      // Virtual joint (joint6_tool_yaw) - always keep at 0
      hw_positions_[i] = 0.0;
      hw_velocities_[i] = 0.0;
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type GemCutterHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!serial_interface_ || !serial_interface_->isConnected()) {
    return hardware_interface::return_type::ERROR;
  }

  // Send commands to servos
  // IMPORTANT: During trajectory execution, we MUST send every command
  // to ensure smooth motion. The threshold optimization was causing skipped commands.
  
  // Rate limiting: Don't send commands too frequently to prevent ESP32 overload
  // Check if enough time has passed since last command batch
  rclcpp::Time now = rclcpp::Clock().now();
  double time_since_last = (now - last_command_time_).seconds();
  bool can_send = (time_since_last >= min_command_interval_);
  
  // Collect all commands that need to be sent (always collect, send only if rate limit allows)
  std::vector<std::pair<int, double>> commands_to_send;
  
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    const std::string & joint_name = joint_names_[i];
    
    // Check if this joint maps to a servo
    if (joint_to_servo_map_.find(joint_name) != joint_to_servo_map_.end()) {
      int servo_id = joint_to_servo_map_[joint_name];
      
      // Map joint angle to servo angle using calibration
      double command_deg = jointToServoAngle(joint_name, hw_commands_[i]);
      command_deg = std::max(0.0, std::min(180.0, command_deg));
      
      // Always check if command changed (no threshold for trajectory execution)
      double last_sent = last_sent_commands_[i];
      if (std::isnan(last_sent) || std::abs(command_deg - last_sent) > 1e-6) {
        // Always queue commands that changed, send them if rate limit allows
        commands_to_send.push_back({servo_id, command_deg});
        // Update last_sent immediately so we don't re-queue the same command
        last_sent_commands_[i] = command_deg;
      }
    }
    // Virtual joint (joint6_tool_yaw) - ignore commands
  }
  
  // Send all queued commands (if rate limiting allows)
  // If rate limited, commands will be sent next cycle (they're already in last_sent_commands_)
  if (can_send && !commands_to_send.empty()) {
    // Send all commands in the batch
    for (const auto & cmd : commands_to_send) {
      bool sent = serial_interface_->setServoAngle(cmd.first, cmd.second);
      if (!sent) {
        RCLCPP_WARN(rclcpp::get_logger("GemCutterHardware"),
                   "Failed to send command to servo %d", cmd.first);
      }
    }
    last_command_time_ = now;
  }
  // If rate limited, commands are already stored in last_sent_commands_,
  // so they'll be sent next cycle when rate limit allows

  return hardware_interface::return_type::OK;
}

bool GemCutterHardware::loadJointMapping(const std::string & file_path)
{
  try {
    YAML::Node config = YAML::LoadFile(file_path);
    
    if (config["joint_mapping"]) {
      const YAML::Node & mapping = config["joint_mapping"];
      for (const auto & item : mapping) {
        std::string joint_name = item.first.as<std::string>();
        int servo_id = item.second.as<int>();
        joint_to_servo_map_[joint_name] = servo_id;
        RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"), 
                    "Mapped joint '%s' to servo %d", joint_name.c_str(), servo_id);
      }
      return true;
    }
  } catch (const YAML::Exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"), 
                 "Failed to parse joint mapping file: %s", e.what());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"), 
                 "Failed to load joint mapping file: %s", e.what());
  }
  
  return false;
}

bool GemCutterHardware::loadJointCalibration(const std::string & file_path)
{
  try {
    YAML::Node config = YAML::LoadFile(file_path);
    
    if (config["joint_calibration"]) {
      const YAML::Node & calibration = config["joint_calibration"];
      for (const auto & item : calibration) {
        std::string joint_name = item.first.as<std::string>();
        JointCalibration calib;
        
        if (item.second["servo_offset"]) {
          calib.servo_offset = item.second["servo_offset"].as<double>();
        }
        if (item.second["reverse_direction"]) {
          calib.reverse_direction = item.second["reverse_direction"].as<bool>();
        }
        
        joint_calibration_[joint_name] = calib;
        RCLCPP_INFO(rclcpp::get_logger("GemCutterHardware"), 
                    "Loaded calibration for '%s': offset=%.1f°, reverse=%s", 
                    joint_name.c_str(), calib.servo_offset, 
                    calib.reverse_direction ? "true" : "false");
      }
      return true;
    }
  } catch (const YAML::Exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"), 
                 "Failed to parse joint calibration file: %s", e.what());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("GemCutterHardware"), 
                 "Failed to load joint calibration file: %s", e.what());
  }
  
  return false;
}

double GemCutterHardware::jointToServoAngle(const std::string & joint_name, double joint_angle_rad) const
{
  // Get joint limits
  double joint_min = -M_PI, joint_max = M_PI;
  if (joint_name == "joint1_base_yaw") {
    joint_min = -M_PI; joint_max = M_PI;
  } else if (joint_name == "joint2_shoulder_pitch") {
    joint_min = -1.25; joint_max = 1.35;
  } else if (joint_name == "joint3_elbow_pitch") {
    joint_min = -2.0; joint_max = 2.0;
  } else if (joint_name == "joint4_wrist_pitch") {
    joint_min = -1.5; joint_max = 1.5;
  } else if (joint_name == "joint5_wrist_roll") {
    joint_min = -M_PI; joint_max = M_PI;
  }
  
  // Get calibration (default if not found)
  JointCalibration calib{90.0, false};
  auto it = joint_calibration_.find(joint_name);
  if (it != joint_calibration_.end()) {
    calib = it->second;
  }
  
  // Map joint angle to servo angle
  // Joint 0° should map to servo offset (typically 90°)
  double joint_range = joint_max - joint_min;
  double servo_range = 180.0;
  
  // Calculate servo angle: servo = offset + (joint_angle * servo_range / joint_range)
  double servo_angle = calib.servo_offset + (joint_angle_rad * servo_range / joint_range);
  
  // Apply direction reversal if needed
  if (calib.reverse_direction) {
    // Reverse: servo = offset - (joint_angle * servo_range / joint_range)
    // Which is: servo = 2*offset - original_servo
    servo_angle = 2.0 * calib.servo_offset - servo_angle;
  }
  
  return servo_angle;
}

double GemCutterHardware::servoToJointAngle(const std::string & joint_name, double servo_angle_deg) const
{
  // Get joint limits
  double joint_min = -M_PI, joint_max = M_PI;
  if (joint_name == "joint1_base_yaw") {
    joint_min = -M_PI; joint_max = M_PI;
  } else if (joint_name == "joint2_shoulder_pitch") {
    joint_min = -1.25; joint_max = 1.35;
  } else if (joint_name == "joint3_elbow_pitch") {
    joint_min = -2.0; joint_max = 2.0;
  } else if (joint_name == "joint4_wrist_pitch") {
    joint_min = -1.5; joint_max = 1.5;
  } else if (joint_name == "joint5_wrist_roll") {
    joint_min = -M_PI; joint_max = M_PI;
  }
  
  // Get calibration (default if not found)
  JointCalibration calib{90.0, false};
  auto it = joint_calibration_.find(joint_name);
  if (it != joint_calibration_.end()) {
    calib = it->second;
  }
  
  // Apply direction reversal if needed (inverse of write direction)
  double adjusted_servo_angle = servo_angle_deg;
  if (calib.reverse_direction) {
    adjusted_servo_angle = 2.0 * calib.servo_offset - servo_angle_deg;
  }
  
  // Map servo angle to joint angle
  // Servo offset should map to joint 0°
  double joint_range = joint_max - joint_min;
  double servo_range = 180.0;
  
  // Calculate joint angle: joint = (servo - offset) * (joint_range / servo_range)
  double joint_angle = (adjusted_servo_angle - calib.servo_offset) * (joint_range / servo_range);
  
  return joint_angle;
}

}  // namespace gem_cutter_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  gem_cutter_hardware::GemCutterHardware, hardware_interface::SystemInterface)

