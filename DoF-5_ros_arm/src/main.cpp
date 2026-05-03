/*
  ESP32 + PCA9685 5-DOF Robot Arm
  Modified for GUI control via JSON Serial protocol

  ── PULSE WIDTH REFERENCE (MG996R @ 50 Hz) ───────────────────────────────────
  The MG996R datasheet specifies:
    Pulse range : 500 µs – 2500 µs
    Neutral     : 1500 µs  → 90°
    Full CW     :  500 µs  → 0°
    Full CCW    : 2500 µs  → 180°

  PCA9685 @ 50 Hz → 20 000 µs period / 4096 counts = 4.8828 µs per count
    500 µs  →  102 counts   (0°   hard limit)
    1500 µs →  307 counts   (90°  center)
    2500 µs →  512 counts   (180° hard limit)

  WHY OLD CODE (150–600 counts) GAVE "EXTRA" RANGE:
    150 counts × 4.88 µs =  732 µs  (should be 500 µs for true 0°)
    600 counts × 4.88 µs = 2930 µs  (past 180°, near mechanical stop)
    The old range was ~2200 µs wide instead of 2000 µs, explaining the
    apparent >180° motion before hitting the physical limit.

  This firmware stores ALL pulse values in MICROSECONDS internally.
  µs ↔ PCA9685 counts conversion is done in one place: US_TO_COUNTS().

  ── SERIAL PROTOCOL (115200 baud, newline-terminated JSON) ────────────────────
  INCOMING:
    {"cmd":"set",        "servo":0, "angle":90}
    {"cmd":"set_us",     "servo":0, "us":1500}       <- direct µs control
    {"cmd":"set_min",    "servo":0, "us":500}         <- set min in µs
    {"cmd":"set_max",    "servo":0, "us":2500}        <- set max in µs
    {"cmd":"set_center", "servo":0, "us":1500}        <- set center in µs
    {"cmd":"smooth",     "servo":0, "angle":90, "speed":10}
    {"cmd":"center"}
    {"cmd":"status"}
    {"cmd":"test",       "servo":0}
    {"cmd":"test_all"}
    {"cmd":"enable",     "state":true}

  OUTGOING:
    {"type":"status","servos":[
      {"id":0,"angle":90,"us":1500,"min_us":500,"max_us":2500,"center_us":1500}
    ],"enabled":true}
    {"type":"log",   "msg":"..."}
    {"type":"ack",   "cmd":"set","servo":0}
    {"type":"error", "msg":"..."}
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <ArduinoJson.h>

// ── PCA9685 ──────────────────────────────────────────────────────────────────
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

#define I2C_SDA      21
#define I2C_SCL      22
#define USE_OE_PIN    0
#define OE_PIN       18
#define SERVO_FREQ   50

// ── Pulse math ────────────────────────────────────────────────────────────────
// At 50 Hz: period = 20 000 µs, PCA9685 has 4096 counts
// 1 count = 20 000 / 4096 ≈ 4.8828 µs per count
// counts = µs * 4096 / 20000
#define US_TO_COUNTS(us)  ((int)((uint32_t)(us) * 4096UL / 20000UL))

// Hard absolute limits — never exceed regardless of calibration
#define ABS_MIN_US   400    // slightly below 500 µs as safety margin
#define ABS_MAX_US  2600    // slightly above 2500 µs as safety margin

// ── Robot config ─────────────────────────────────────────────────────────────
const uint8_t NUM_SERVOS = 5;
const uint8_t servoChannel[NUM_SERVOS] = {13, 15, 14, 12, 11};

// All limits in MICROSECONDS.
// Defaults: standard MG996R spec. Tune center_us per servo in the GUI
// since physical neutral depends on how each horn is mounted.
int servoMinUs[NUM_SERVOS]    = { 500,  500,  500,  500,  500};
int servoMaxUs[NUM_SERVOS]    = {2500, 2500, 2500, 2500, 2500};
int servoCenterUs[NUM_SERVOS] = {1500, 1500, 1500, 1500, 1500};

// Current state
int currentAngle[NUM_SERVOS] = {90, 90, 90, 90, 90};
int currentUs[NUM_SERVOS]    = {1500, 1500, 1500, 1500, 1500};

bool outputsEnabled = true;

// ── Pulse ↔ angle conversion ──────────────────────────────────────────────────
// Two-segment linear map: 0°→minUs, 90°→centerUs, 180°→maxUs
// This correctly handles asymmetric center (horn mounted off-neutral).
int angleToUs(uint8_t idx, int angle) {
  angle = constrain(angle, 0, 180);
  if (angle <= 90) {
    return (int)map(angle, 0, 90, servoMinUs[idx], servoCenterUs[idx]);
  } else {
    return (int)map(angle, 90, 180, servoCenterUs[idx], servoMaxUs[idx]);
  }
}

int usToAngle(uint8_t idx, int us) {
  us = constrain(us, servoMinUs[idx], servoMaxUs[idx]);
  if (us <= servoCenterUs[idx]) {
    return (int)map(us, servoMinUs[idx], servoCenterUs[idx], 0, 90);
  } else {
    return (int)map(us, servoCenterUs[idx], servoMaxUs[idx], 90, 180);
  }
}

// ── Output enable ─────────────────────────────────────────────────────────────
void outputsEnable(bool en) {
  outputsEnabled = en;
#if USE_OE_PIN
  digitalWrite(OE_PIN, en ? LOW : HIGH);
#endif
}

// ── JSON helpers ──────────────────────────────────────────────────────────────
void sendLog(const char* msg) {
  StaticJsonDocument<256> doc;
  doc["type"] = "log";
  doc["msg"]  = msg;
  serializeJson(doc, Serial);
  Serial.println();
}

void sendStatus() {
  StaticJsonDocument<768> doc;
  doc["type"]    = "status";
  doc["enabled"] = outputsEnabled;

  JsonArray arr = doc.createNestedArray("servos");
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    JsonObject s = arr.createNestedObject();
    s["id"]        = i;
    s["angle"]     = currentAngle[i];
    s["us"]        = currentUs[i];
    s["min_us"]    = servoMinUs[i];
    s["max_us"]    = servoMaxUs[i];
    s["center_us"] = servoCenterUs[i];
  }
  serializeJson(doc, Serial);
  Serial.println();
}

void sendAck(JsonDocument& req) {
  StaticJsonDocument<256> ack;
  ack["type"] = "ack";
  if (req.containsKey("cmd"))   ack["cmd"]   = req["cmd"];
  if (req.containsKey("servo")) ack["servo"] = req["servo"];
  if (req.containsKey("angle")) ack["angle"] = req["angle"];
  if (req.containsKey("us"))    ack["us"]    = req["us"];
  serializeJson(ack, Serial);
  Serial.println();
}

void sendError(const char* msg) {
  StaticJsonDocument<128> doc;
  doc["type"] = "error";
  doc["msg"]  = msg;
  serializeJson(doc, Serial);
  Serial.println();
}

// ── Servo control ─────────────────────────────────────────────────────────────
void setServoUs(uint8_t idx, int us) {
  // Clamp to calibrated range, then hard-clamp for safety
  us = constrain(us, servoMinUs[idx], servoMaxUs[idx]);
  us = constrain(us, ABS_MIN_US, ABS_MAX_US);

  int counts = US_TO_COUNTS(us);
  pca.setPWM(servoChannel[idx], 0, counts);
  currentUs[idx]    = us;
  currentAngle[idx] = usToAngle(idx, us);
}

void setServoAngle(uint8_t idx, int angle) {
  setServoUs(idx, angleToUs(idx, angle));
}

void moveServoSmooth(uint8_t idx, int targetAngle, int stepDelayMs = 15) {
  targetAngle = constrain(targetAngle, 0, 180);
  int startAngle = currentAngle[idx];
  int step = (startAngle < targetAngle) ? 1 : -1;

  for (int a = startAngle; a != targetAngle + step; a += step) {
    setServoAngle(idx, a);
    delay(stepDelayMs);
    if (abs(a - startAngle) % 5 == 0) sendStatus();
  }
}

void moveAllToCenter() {
  sendLog("Moving all servos to center (90 deg = center_us each)...");
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    setServoAngle(i, 90);
    delay(80);
  }
  sendStatus();
}

void testServo(uint8_t idx) {
  char buf[80];
  snprintf(buf, sizeof(buf),
    "Testing S%d | min:%dus max:%dus center:%dus",
    idx, servoMinUs[idx], servoMaxUs[idx], servoCenterUs[idx]);
  sendLog(buf);

  moveServoSmooth(idx, 90,  12); delay(300);
  moveServoSmooth(idx, 30,  12); delay(500);
  moveServoSmooth(idx, 90,  12); delay(300);
  moveServoSmooth(idx, 150, 12); delay(500);
  moveServoSmooth(idx, 90,  12); delay(300);

  sendLog("Test done.");
  sendStatus();
}

// ── Command processor ─────────────────────────────────────────────────────────
void processJsonCommand(String& raw) {
  raw.trim();
  if (raw.length() == 0) return;

  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, raw)) { sendError("JSON parse error"); return; }

  const char* cmd = doc["cmd"];
  if (!cmd) { sendError("Missing 'cmd'"); return; }

  // ── Move by angle ──
  if (strcmp(cmd, "set") == 0) {
    int idx   = doc["servo"] | -1;
    int angle = doc["angle"] | -1;
    if (idx < 0 || idx >= NUM_SERVOS) { sendError("Bad servo index"); return; }
    if (angle < 0 || angle > 180)     { sendError("Angle must be 0-180"); return; }
    setServoAngle(idx, angle);
    sendAck(doc);
    // Don't send status after every command - only send ACK to reduce serial traffic
    // Status will be sent when explicitly requested via "status" command
    return;
  }

  // ── Move by µs ──
  if (strcmp(cmd, "set_us") == 0) {
    int idx = doc["servo"] | -1;
    int us  = doc["us"]    | -1;
    if (idx < 0 || idx >= NUM_SERVOS)     { sendError("Bad servo index"); return; }
    if (us < ABS_MIN_US || us > ABS_MAX_US) { sendError("us out of range 400-2600"); return; }
    setServoUs(idx, us);
    sendAck(doc);
    // Don't send status after every command
    return;
  }

  // ── Smooth move ──
  if (strcmp(cmd, "smooth") == 0) {
    int idx   = doc["servo"] | -1;
    int angle = doc["angle"] | 90;
    int speed = doc["speed"] | 15;
    if (idx < 0 || idx >= NUM_SERVOS) { sendError("Bad servo index"); return; }
    moveServoSmooth(idx, angle, speed);
    sendAck(doc);
    return;
  }

  // ── Set min ──
  if (strcmp(cmd, "set_min") == 0) {
    int idx = doc["servo"] | -1;
    int us  = doc["us"]    | -1;
    if (idx < 0 || idx >= NUM_SERVOS) { sendError("Bad servo index"); return; }
    servoMinUs[idx] = constrain(us, ABS_MIN_US, ABS_MAX_US);
    setServoUs(idx, servoMinUs[idx]);   // show new min position
    sendLog("Min updated. Servo moved to new min.");
    sendAck(doc); sendStatus();  // Send status for calibration commands
    return;
  }

  // ── Set max ──
  if (strcmp(cmd, "set_max") == 0) {
    int idx = doc["servo"] | -1;
    int us  = doc["us"]    | -1;
    if (idx < 0 || idx >= NUM_SERVOS) { sendError("Bad servo index"); return; }
    servoMaxUs[idx] = constrain(us, ABS_MIN_US, ABS_MAX_US);
    setServoUs(idx, servoMaxUs[idx]);   // show new max position
    sendLog("Max updated. Servo moved to new max.");
    sendAck(doc); sendStatus();  // Send status for calibration commands
    return;
  }

  // ── Set center ──
  if (strcmp(cmd, "set_center") == 0) {
    int idx = doc["servo"] | -1;
    int us  = doc["us"]    | -1;
    if (idx < 0 || idx >= NUM_SERVOS) { sendError("Bad servo index"); return; }
    servoCenterUs[idx] = constrain(us, ABS_MIN_US, ABS_MAX_US);
    setServoUs(idx, servoCenterUs[idx]); // show new center position
    sendLog("Center updated. Servo moved to new center.");
    sendAck(doc); sendStatus();  // Send status for calibration commands
    return;
  }

  // ── Center all ──
  if (strcmp(cmd, "center") == 0) {
    moveAllToCenter(); sendAck(doc);
    return;
  }

  // ── Status ──
  if (strcmp(cmd, "status") == 0) {
    sendStatus();
    return;
  }

  // ── Test single ──
  if (strcmp(cmd, "test") == 0) {
    int idx = doc["servo"] | -1;
    if (idx < 0 || idx >= NUM_SERVOS) { sendError("Bad servo index"); return; }
    testServo(idx); sendAck(doc);
    return;
  }

  // ── Test all ──
  if (strcmp(cmd, "test_all") == 0) {
    for (uint8_t i = 0; i < NUM_SERVOS; i++) testServo(i);
    sendAck(doc);
    return;
  }

  // ── Enable/disable ──
  if (strcmp(cmd, "enable") == 0) {
    outputsEnable(doc["state"] | true);
    sendAck(doc); sendStatus();  // Send status for enable/disable commands
    return;
  }

  sendError("Unknown command");
}

// ── Setup / Loop ──────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(800);

#if USE_OE_PIN
  pinMode(OE_PIN, OUTPUT);
  outputsEnable(true);
#endif

  Wire.begin(I2C_SDA, I2C_SCL);
  pca.begin();
  // Set oscillator to measured value for timing accuracy.
  // If servos buzz at rest, adjust between 25 000 000 – 27 000 000.
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(SERVO_FREQ);
  delay(500);

  sendLog("ESP32 Robot Arm ready. All pulses in MICROSECONDS. MG996R: 500-2500us.");
  moveAllToCenter();
  sendStatus();
}

void loop() {
  // Read serial data more robustly to handle rapid commands
  static String buffer = "";
  
  while (Serial.available()) {
    char c = Serial.read();
    
    if (c == '\n' || c == '\r') {
      if (buffer.length() > 0) {
        processJsonCommand(buffer);
        buffer = "";
      }
    } else if (c >= 32) {  // Only add printable characters (skip control chars)
      buffer += c;
      // Prevent buffer overflow
      if (buffer.length() > 256) {
        sendError("Command too long");
        buffer = "";
      }
    }
    
    // Small delay to allow serial buffer to fill
    delayMicroseconds(100);
  }
}