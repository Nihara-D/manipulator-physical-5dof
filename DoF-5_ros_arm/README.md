# Robot Arm Calibration GUI

A 3-piece system:
1. **ESP32 firmware** — JSON over Serial
2. **Python bridge** — Serial ↔ WebSocket relay
3. **HTML GUI** — runs in any browser, no server needed

---

## Setup

### 1. Firmware (PlatformIO)

Add `ArduinoJson` to your `platformio.ini`:

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
lib_deps =
    adafruit/Adafruit PWM Servo Driver Library
    bblanchon/ArduinoJson @ ^6
```

Flash `firmware/main.cpp` to your ESP32.

### 2. Python bridge

```bash
pip install -r requirements.txt

# List available serial ports
python bridge.py --list

# Start bridge (replace COM3 / /dev/ttyUSB0 with your port)
python bridge.py --port COM3
# or on Linux/Mac:
python bridge.py --port /dev/ttyUSB0
```

### 3. Open the GUI

Open `gui.html` directly in Chrome/Firefox (no web server needed).

Click **CONNECT** (default: localhost:8765).

---

## How to calibrate each servo

1. Use the **TEST** button to watch a servo move — identify which joint it is.
2. Type a label (e.g. "Shoulder") in the name field.
3. Select its **DOF / JOINT** from the dropdown.
4. Use the **RAW PULSE** field + **SEND** to find the physical 0° and 180° positions:
   - Drag the slider to minimum mechanical stop → note the pulse → enter it in MIN PULSE → **SET MIN**
   - Drag to maximum mechanical stop → **SET MAX**
5. Repeat for all 5 servos.
6. Click **EXPORT ROS YAML** to get your config for ROS integration.

---

## Serial JSON Protocol

### PC → ESP32

| Command | Example |
|---------|---------|
| Move by angle | `{"cmd":"set","servo":0,"angle":90}` |
| Move smooth | `{"cmd":"smooth","servo":0,"angle":45,"speed":10}` |
| Raw pulse | `{"cmd":"set_raw","servo":0,"pulse":375}` |
| Set min pulse | `{"cmd":"set_min","servo":0,"pulse":150}` |
| Set max pulse | `{"cmd":"set_max","servo":0,"pulse":600}` |
| Center all | `{"cmd":"center"}` |
| Status | `{"cmd":"status"}` |
| Test servo | `{"cmd":"test","servo":0}` |
| E-stop | `{"cmd":"enable","state":false}` |

### ESP32 → PC

```json
{"type":"status","servos":[{"id":0,"angle":90,"pulse":375,"min":150,"max":600},...]}
{"type":"log","msg":"Moving to center..."}
{"type":"ack","cmd":"set","servo":0,"angle":90}
{"type":"error","msg":"Invalid servo index"}
```

---

## ROS Integration (next step)

After calibrating, export the YAML and use it with a ROS node that:
- Subscribes to `joint_states` or `JointTrajectory`
- Maps joint names → servo IDs using the exported config
- Sends JSON commands to the ESP32 over serial or via this bridge's WebSocket
