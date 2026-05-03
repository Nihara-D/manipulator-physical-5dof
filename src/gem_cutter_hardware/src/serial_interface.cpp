#include "gem_cutter_hardware/serial_interface.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <cstring>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <cctype>
#include <errno.h>
#include <rclcpp/rclcpp.hpp>

namespace gem_cutter_hardware
{

SerialInterface::SerialInterface(const std::string & port, int baud_rate)
: port_(port), baud_rate_(baud_rate), serial_fd_(-1), running_(false),
  enabled_(true), connected_(false)
{
  servo_status_.resize(5);
  for (int i = 0; i < 5; i++) {
    servo_status_[i].id = i;
    servo_status_[i].angle = 90.0;
    servo_status_[i].us = 1500;
    servo_status_[i].min_us = 500;
    servo_status_[i].max_us = 2500;
    servo_status_[i].center_us = 1500;
  }
}

SerialInterface::~SerialInterface()
{
  shutdown();
}

bool SerialInterface::initialize()
{
  auto logger = rclcpp::get_logger("SerialInterface");
  
  // Open serial port
  serial_fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (serial_fd_ < 0) {
    RCLCPP_ERROR(logger, "Failed to open serial port: %s", port_.c_str());
    return false;
  }

  // Configure serial port
  struct termios tty;
  if (tcgetattr(serial_fd_, &tty) != 0) {
    RCLCPP_ERROR(logger, "Failed to get serial port attributes");
    close(serial_fd_);
    serial_fd_ = -1;
    return false;
  }

  // Set baud rate
  speed_t speed;
  switch (baud_rate_) {
    case 9600: speed = B9600; break;
    case 19200: speed = B19200; break;
    case 38400: speed = B38400; break;
    case 57600: speed = B57600; break;
    case 115200: speed = B115200; break;
    default: speed = B115200; break;
  }
  cfsetospeed(&tty, speed);
  cfsetispeed(&tty, speed);

  // 8N1 configuration
  tty.c_cflag &= ~PARENB;  // No parity
  tty.c_cflag &= ~CSTOPB;  // 1 stop bit
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;      // 8 bits
  tty.c_cflag &= ~CRTSCTS; // No hardware flow control
  tty.c_cflag |= CREAD | CLOCAL; // Enable receiver, ignore modem control

  // Input flags
  tty.c_iflag &= ~(IXON | IXOFF | IXANY); // No software flow control
  tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

  // Output flags
  tty.c_oflag &= ~OPOST;

  // Local flags
  tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);

  // Set read timeout
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 10; // 1 second timeout
  
  if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(logger, "Failed to set serial port attributes");
    close(serial_fd_);
    serial_fd_ = -1;
    return false;
  }

  // Flush buffers to clear any stale data
  tcflush(serial_fd_, TCIOFLUSH);
  
  // Wait a bit for ESP32 to initialize and send any startup messages
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  
  // Flush again after ESP32 has had time to send startup data
  tcflush(serial_fd_, TCIOFLUSH);

  // Start read thread
  running_ = true;
  connected_ = true;
  read_thread_ = std::thread(&SerialInterface::readThread, this);

  RCLCPP_INFO(logger, "Serial interface initialized on %s at %d baud", port_.c_str(), baud_rate_);
  return true;
}

void SerialInterface::shutdown()
{
  running_ = false;
  connected_ = false;

  if (read_thread_.joinable()) {
    read_thread_.join();
  }

  if (serial_fd_ >= 0) {
    close(serial_fd_);
    serial_fd_ = -1;
  }
}

bool SerialInterface::sendCommand(const std::string & command)
{
  if (serial_fd_ < 0 || !connected_) {
    return false;
  }

  std::string cmd_with_newline = command + "\n";
  ssize_t written = write(serial_fd_, cmd_with_newline.c_str(), cmd_with_newline.length());
  
  if (written < 0) {
    RCLCPP_WARN(rclcpp::get_logger("SerialInterface"), "Failed to write to serial port");
    connected_ = false;
    return false;
  }
  
  if (written != static_cast<ssize_t>(cmd_with_newline.length())) {
    RCLCPP_WARN(rclcpp::get_logger("SerialInterface"), 
                "Partial write: wrote %zd of %zu bytes", written, cmd_with_newline.length());
  }

  // Flush output to ensure command is sent immediately
  // Use tcdrain() to wait for transmission to complete (important for reliable communication)
  // This ensures ESP32 receives the command before we send the next one
  tcdrain(serial_fd_);
  
  return true;
}

bool SerialInterface::setServoAngle(int servo_id, double angle)
{
  if (servo_id < 0 || servo_id >= 5) {
    RCLCPP_WARN(rclcpp::get_logger("SerialInterface"), 
                "Invalid servo_id: %d (must be 0-4)", servo_id);
    return false;
  }

  // Clamp angle to 0-180
  angle = std::max(0.0, std::min(180.0, angle));

  std::ostringstream cmd;
  cmd << "{\"cmd\":\"set\",\"servo\":" << servo_id << ",\"angle\":" << static_cast<int>(angle) << "}";
  
  // Log command being sent (with rate limiting for trajectory execution)
  static int cmd_count = 0;
  cmd_count++;
  
  if (cmd_count <= 10 || cmd_count % 50 == 0) {  // Log first 10, then every 50th
    RCLCPP_INFO(rclcpp::get_logger("SerialInterface"), 
                "→ Sending: servo %d → %.1f° (cmd #%d)", 
                servo_id, angle, cmd_count);
  }
  
  // Warn if we've sent many commands but received no ACKs
  // Use simple counter-based throttling instead of time-based to avoid time source issues
  static int last_warning_cmd = 0;
  if (cmd_count > 20 && (cmd_count - last_warning_cmd) >= 500) {
    RCLCPP_WARN(rclcpp::get_logger("SerialInterface"), 
                "⚠️  WARNING: Sent %d commands. Check ESP32 is responding! "
                "If no ACKs received, check: 1) ESP32 powered, 2) Serial connection, 3) Firmware running", 
                cmd_count);
    last_warning_cmd = cmd_count;
  }
  
  bool result = sendCommand(cmd.str());
  if (!result) {
    RCLCPP_WARN(rclcpp::get_logger("SerialInterface"), 
                "✗ Failed to send command to servo %d", servo_id);
  }
  
  return result;
}

bool SerialInterface::setServoUs(int servo_id, int us)
{
  if (servo_id < 0 || servo_id >= 5) {
    return false;
  }

  std::ostringstream cmd;
  cmd << "{\"cmd\":\"set_us\",\"servo\":" << servo_id << ",\"us\":" << us << "}";
  
  return sendCommand(cmd.str());
}

bool SerialInterface::enableOutputs(bool enable)
{
  std::ostringstream cmd;
  cmd << "{\"cmd\":\"enable\",\"state\":" << (enable ? "true" : "false") << "}";
  
  bool result = sendCommand(cmd.str());
  if (result) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    enabled_ = enable;
  }
  return result;
}

bool SerialInterface::requestStatus()
{
  return sendCommand("{\"cmd\":\"status\"}");
}

std::vector<ServoStatus> SerialInterface::getServoStatus() const
{
  std::lock_guard<std::mutex> lock(status_mutex_);
  return servo_status_;
}

bool SerialInterface::isEnabled() const
{
  std::lock_guard<std::mutex> lock(status_mutex_);
  return enabled_;
}

bool SerialInterface::isConnected() const
{
  return connected_;
}

void SerialInterface::readThread()
{
  std::string buffer;
  char read_buf[256];
  int consecutive_non_printable = 0;

  while (running_) {
    if (serial_fd_ < 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }

    ssize_t n = read(serial_fd_, read_buf, sizeof(read_buf) - 1);
    
    if (n > 0) {
      read_buf[n] = '\0';
      
      // Check if data is printable (likely JSON)
      bool is_printable = true;
      int printable_count = 0;
      for (int i = 0; i < n; i++) {
        if (std::isprint(read_buf[i]) || read_buf[i] == '\n' || read_buf[i] == '\r' || read_buf[i] == '\t') {
          printable_count++;
        }
      }
      
      // Only process if at least 50% of data is printable (likely valid JSON)
      if (printable_count * 2 >= n) {
        buffer += std::string(read_buf, n);
        consecutive_non_printable = 0;
      } else {
        consecutive_non_printable++;
        // If we get too many non-printable chunks, clear buffer and warn
        if (consecutive_non_printable > 10) {
          static rclcpp::Clock clock;
          RCLCPP_WARN_THROTTLE(rclcpp::get_logger("SerialInterface"), 
                              clock, 5000,
                              "Receiving non-printable data - possible ESP32 issue or baud rate mismatch");
          buffer.clear();
          consecutive_non_printable = 0;
        }
        continue;
      }

      // Process complete lines
      size_t pos;
      int lines_processed = 0;
      while ((pos = buffer.find('\n')) != std::string::npos && lines_processed < 100) {
        std::string line = buffer.substr(0, pos);
        buffer.erase(0, pos + 1);
        
        // Also check for \r\n or just \r
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
          line.pop_back();
        }
        
        if (!line.empty()) {
          // Debug: log parsed lines (first few times, then every 100th)
          static int parsed_line_count = 0;
          parsed_line_count++;
          if (parsed_line_count <= 10 || parsed_line_count % 100 == 0) {
            RCLCPP_INFO(rclcpp::get_logger("SerialInterface"), 
                        "Parsed line #%d: %s", parsed_line_count, line.c_str());
          }
          processIncomingData(line);
          lines_processed++;
        }
      }
      
      // Prevent buffer from growing too large (indicates parsing issue)
      // Clear buffer if it gets too large - ESP32 might be sending garbage
      if (buffer.length() > 2048) {
        static rclcpp::Clock clock;
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("SerialInterface"), 
                            clock, 2000,
                            "Serial buffer large (%zu bytes), clearing. ESP32 might be sending too much data.", 
                            buffer.length());
        // Try to find last complete line before clearing
        size_t last_newline = buffer.rfind('\n');
        if (last_newline != std::string::npos) {
          buffer = buffer.substr(last_newline + 1);
        } else {
          buffer.clear();
        }
      }
    } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
      RCLCPP_WARN(rclcpp::get_logger("SerialInterface"), "Serial read error: %s", strerror(errno));
      connected_ = false;
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
}

void SerialInterface::processIncomingData(const std::string & line)
{
  // Simple JSON parsing for status messages
  // Expected format: {"type":"status","servos":[...],"enabled":true}
  
  if (line.find("\"type\":\"status\"") != std::string::npos) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    
    // Extract enabled state
    size_t enabled_pos = line.find("\"enabled\":");
    if (enabled_pos != std::string::npos) {
      size_t true_pos = line.find("true", enabled_pos);
      enabled_ = (true_pos != std::string::npos && true_pos < enabled_pos + 20);
    }

    // Parse servo data (simplified - in production use proper JSON parser)
    for (int i = 0; i < 5; i++) {
      std::ostringstream search_id;
      search_id << "\"id\":" << i;
      size_t id_pos = line.find(search_id.str());
      
      if (id_pos != std::string::npos) {
        // Extract angle
        std::ostringstream search_angle;
        search_angle << "\"angle\":";
        size_t angle_pos = line.find(search_angle.str(), id_pos);
        if (angle_pos != std::string::npos) {
          size_t angle_start = angle_pos + 8;
          size_t angle_end = line.find_first_of(",}", angle_start);
          if (angle_end != std::string::npos) {
            servo_status_[i].angle = std::stod(line.substr(angle_start, angle_end - angle_start));
          }
        }

        // Extract us
        size_t us_pos = line.find("\"us\":", id_pos);
        if (us_pos != std::string::npos) {
          size_t us_start = us_pos + 5;
          size_t us_end = line.find_first_of(",}", us_start);
          if (us_end != std::string::npos) {
            servo_status_[i].us = std::stoi(line.substr(us_start, us_end - us_start));
          }
        }
      }
    }
  } else if (line.find("\"type\":\"log\"") != std::string::npos) {
    // Extract log message
    size_t msg_pos = line.find("\"msg\":\"");
    if (msg_pos != std::string::npos) {
      size_t msg_start = msg_pos + 7;
      size_t msg_end = line.find("\"", msg_start);
      if (msg_end != std::string::npos) {
        std::string msg = line.substr(msg_start, msg_end - msg_start);
        RCLCPP_INFO(rclcpp::get_logger("SerialInterface"), "ESP32: %s", msg.c_str());
      }
    }
  } else if (line.find("\"type\":\"ack\"") != std::string::npos) {
    // Parse ACK message: {"type":"ack","cmd":"set","servo":0,"angle":90}
    std::string cmd_type = "unknown";
    int servo_id = -1;
    double angle = -1;
    
    // Extract command type
    size_t cmd_pos = line.find("\"cmd\":\"");
    if (cmd_pos != std::string::npos) {
      size_t cmd_start = cmd_pos + 7;
      size_t cmd_end = line.find("\"", cmd_start);
      if (cmd_end != std::string::npos) {
        cmd_type = line.substr(cmd_start, cmd_end - cmd_start);
      }
    }
    
    // Extract servo ID
    size_t servo_pos = line.find("\"servo\":");
    if (servo_pos != std::string::npos) {
      size_t servo_start = servo_pos + 8;
      size_t servo_end = line.find_first_of(",}", servo_start);
      if (servo_end != std::string::npos) {
        servo_id = std::stoi(line.substr(servo_start, servo_end - servo_start));
      }
    }
    
    // Extract angle if present
    size_t angle_pos = line.find("\"angle\":");
    if (angle_pos != std::string::npos) {
      size_t angle_start = angle_pos + 8;
      size_t angle_end = line.find_first_of(",}", angle_start);
      if (angle_end != std::string::npos) {
        angle = std::stod(line.substr(angle_start, angle_end - angle_start));
      }
    }
    
    // Increment ACK counter (used in setServoAngle warning)
    static int ack_count = 0;
    ack_count++;
    
    // Log ACK with details
    if (cmd_type == "set" && servo_id >= 0) {
      RCLCPP_INFO(rclcpp::get_logger("SerialInterface"), 
                  "✓ ACK #%d: Command '%s' acknowledged for servo %d (angle: %.1f°)", 
                  ack_count, cmd_type.c_str(), servo_id, angle);
    } else if (cmd_type == "enable") {
      RCLCPP_INFO(rclcpp::get_logger("SerialInterface"), 
                  "✓ ACK #%d: Outputs enable command acknowledged", ack_count);
    } else {
      RCLCPP_INFO(rclcpp::get_logger("SerialInterface"), 
                  "✓ ACK #%d: Command '%s' acknowledged", ack_count, cmd_type.c_str());
    }
  } else if (line.find("\"type\":\"error\"") != std::string::npos) {
    size_t msg_pos = line.find("\"msg\":\"");
    if (msg_pos != std::string::npos) {
      size_t msg_start = msg_pos + 7;
      size_t msg_end = line.find("\"", msg_start);
      if (msg_end != std::string::npos) {
        std::string msg = line.substr(msg_start, msg_end - msg_start);
        RCLCPP_ERROR(rclcpp::get_logger("SerialInterface"), "ESP32 error: %s", msg.c_str());
      }
    }
  } else {
    // Log any unhandled messages for debugging
    static int unhandled_count = 0;
    if (unhandled_count++ < 5) {
      RCLCPP_DEBUG(rclcpp::get_logger("SerialInterface"), 
                   "Unhandled message from ESP32: %s", line.c_str());
    }
  }
}

}  // namespace gem_cutter_hardware

