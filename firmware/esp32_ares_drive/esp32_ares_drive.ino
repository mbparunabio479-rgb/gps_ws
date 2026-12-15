#include <Arduino.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

// Set to 0 to force-disable direct ESP32 Bluetooth PS5 (e.g. when PS5 is on Laptop/AGX).
// When 1, automatically enables PS5 Bluetooth if <ps5Controller.h> is installed in Arduino.
#define ENABLE_ESP32_BT_PS5 1

#if ENABLE_ESP32_BT_PS5 && defined(__has_include)
  #if __has_include(<ps5Controller.h>)
    #include <ps5Controller.h>
    #define HAS_PS5_LIB 1
  #else
    #define HAS_PS5_LIB 0
  #endif
#else
  #define HAS_PS5_LIB 0
#endif

// ================= CONTROLLER & DRIVE SETTINGS =============
#define PS5_MAC             "E8:47:3A:0F:65:EE" // Replace with your PS5 controller MAC
#define DEADZONE_STICK      10   // Hair-trigger deadzone (7% stick travel)
#define PWM_MAX             3000 // Mode 2: register 4 speed cap (hardware max 4800)
#define MIN_START_PWM       480  // ~10% of 4800 hardware scale: overcomes gearbox stiction
#define PWM_DEADBAND        16   // Minimum change before sending a frame
#define BUS_OCCUPIED_MS     13   // 8.3ms TX + 4.7ms silent gap at 9600 baud
#define FRAME_GAP_MS        4    // Modbus silent interval
#define REFRESH_MS          250  // Heartbeat refresh
#define BRAKE_ON_DEADZONE   1    // 1 = Active dynamic brake on neutral stick

// ================= AUTONOMOUS SERIAL INTERFACE =============
#define ROS_SERIAL_BAUD     115200
#define ROS_CMD_TIMEOUT_MS  500   // Watchdog: brake if no valid ROS frame for 500 ms
#define STAT_TX_INTERVAL_MS 100   // 10 Hz $QSTAT telemetry to AGX / laptop
#define RX_BUF_SIZE         128

// Independent autonomous drive scaling (do NOT blindly reuse PS5 stick feel)
#define AUTO_MAX_PWM        2000  // Capped at PWM_MAX (2000) for safe testing (hardware max 4800)
#define AUTO_MIN_START_PWM  480   // Stiction boost for autonomous commands (10% of 4800 scale)
#define AUTO_LINEAR_SCALE   1.0f  // Tune independently during Phase 4/5 testing
#define AUTO_ANGULAR_SCALE  1.0f  // Tune independently during Phase 4/5 testing

// Set to 1 if PS5 Bluetooth disconnect should also halt AUTONOMOUS mode (tethered deadman).
// Set to 0 to allow AGX autonomous driving without PS5 controller powered on.
#define PS5_DROP_STOPS_AUTO 0

enum OperatingMode : uint8_t {
  MODE_MANUAL     = 0,
  MODE_AUTONOMOUS = 1
};

#define FLAG_ESTOP          0x01
#define FLAG_CLEAR_ESTOP    0x02

// Mode 2 Control Words (Rhino RMCS-3001)
#define CTL_RUN_CW          0x0201
#define CTL_RUN_CCW         0x0209
#define CTL_BRAKE           0x0203

// ================= CYTRON MDD20A ACTUATOR PINS =============
#define ACT1_PWM            27
#define ACT1_DIR            14
#define ACT2_PWM            32
#define ACT2_DIR            33
#define PWM_FREQ            20000
#define PWM_RES             8
#define CH_ACT1             2
#define CH_ACT2             3

#if ESP_IDF_VERSION_MAJOR >= 5
  #define ACT1_ID  ACT1_PWM
  #define ACT2_ID  ACT2_PWM
#else
  #define ACT1_ID  CH_ACT1
  #define ACT2_ID  CH_ACT2
#endif

const int  ACT1_SPEED       = 255;
const int  ACT2_SPEED       = 250;
const bool ACT1_INVERT      = false;
const bool ACT2_INVERT      = false;

uint8_t LEFT_TRIM  = 100; // Percentage trim (100 = full speed)
uint8_t RIGHT_TRIM = 100;

// ================= TRACK STATE STRUCTURE ===================
struct Track {
  HardwareSerial &port;
  uint16_t targetPwm;
  uint16_t sentPwm;
  uint16_t targetDir;
  uint16_t sentDir;
  uint32_t freeAt;
  uint32_t lastTx;
  bool invert;
};

// Bus 1 (Serial2) = Left Track:  FL (ID 3), RL (ID 4)
// Bus 2 (Serial1) = Right Track: FR (ID 1), RR (ID 2)
Track leftTrack  = { Serial2, 0, 0, CTL_RUN_CW,  0xFFFF, 0, 0, false };
Track rightTrack = { Serial1, 0, 0, CTL_RUN_CCW, 0xFFFF, 0, 0, true  };

// ================= AUTONOMOUS PROTOCOL STATE ===============
OperatingMode operatingMode = MODE_MANUAL;
bool     estopLatched       = false;
bool     rosEstopAsserted   = false;
bool     ps5WasConnected    = false;
uint32_t lastRosRxMs        = 0;
uint32_t lastStatTxMs       = 0;
uint16_t lastRosSeq         = 0;
uint16_t statSeq            = 0;
int16_t  rosLinMilli        = 0;
int16_t  rosAngMilli        = 0;
uint8_t  rosModeReq         = MODE_MANUAL;
char     rxBuf[RX_BUF_SIZE];
size_t   rxIdx              = 0;

// ================= MODBUS RTU BROADCAST HELPERS ============
uint16_t crc16(const uint8_t* p, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= *p++;
    for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
  }
  return c;
}

void buildReq(uint8_t* req, uint8_t slaveId, uint8_t fn, uint16_t reg, uint16_t val) {
  req[0] = slaveId;
  req[1] = fn;
  req[2] = reg >> 8;
  req[3] = reg & 0xFF;
  req[4] = val >> 8;
  req[5] = val & 0xFF;
  uint16_t c = crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;
}

// Non-blocking broadcast write (Address 0 = All drives on bus execute simultaneously)
void sendBroadcast(Track &track, uint16_t reg, uint16_t val) {
  uint8_t req[8];
  buildReq(req, 0, 6, reg, val);
  track.port.write(req, 8);
  track.freeAt = millis() + BUS_OCCUPIED_MS;
  track.lastTx = millis();
}

// Synchronous broadcast write with flush (used during instant launch sequence)
void sendBroadcastFlush(Track &track, uint16_t reg, uint16_t val) {
  uint8_t req[8];
  buildReq(req, 0, 6, reg, val);
  track.port.write(req, 8);
  track.port.flush();
  track.freeAt = millis() + BUS_OCCUPIED_MS;
  track.lastTx = millis();
}

// Unicast setup check during boot
bool writeWait(HardwareSerial &port, uint8_t id, uint16_t reg, uint16_t val) {
  uint8_t req[8];
  buildReq(req, id, 6, reg, val);

  while (port.available()) port.read();
  port.write(req, 8);
  port.flush();

  uint8_t rx[32];
  uint8_t count = 0;
  uint32_t start = millis();

  while (millis() - start < 80) {
    while (port.available() && count < sizeof(rx)) rx[count++] = port.read();
    for (uint8_t i = 0; i + 8 <= count; i++) {
      if (memcmp(rx + i, req, 8) == 0) {
        delay(4);
        return true;
      }
    }
    delay(1);
  }
  delay(4);
  return false;
}

void applyBrake(Track &tr) {
  tr.targetPwm = 0;
#if BRAKE_ON_DEADZONE
  tr.targetDir = CTL_BRAKE;
#endif
}

void initDrivers() {
  Serial.println("# --- Initializing Dual-Bus Rhino Drivers ---");

  uint8_t leftIDs[2] = {3, 4};
  for (int i = 0; i < 2; i++) {
    writeWait(Serial2, leftIDs[i], 4, 0);
    writeWait(Serial2, leftIDs[i], 12, 32767);
    bool ok = writeWait(Serial2, leftIDs[i], 2, CTL_RUN_CW);
    Serial.printf("# [BUS 1 - LEFT] ID %u Init: %s\n", leftIDs[i], ok ? "OK" : "NO REPLY");
  }
  leftTrack.sentDir = CTL_RUN_CW;

  uint8_t rightIDs[2] = {1, 2};
  for (int i = 0; i < 2; i++) {
    writeWait(Serial1, rightIDs[i], 4, 0);
    writeWait(Serial1, rightIDs[i], 12, 32767);
    bool ok = writeWait(Serial1, rightIDs[i], 2, CTL_RUN_CCW);
    Serial.printf("# [BUS 2 - RIGHT] ID %u Init: %s\n", rightIDs[i], ok ? "OK" : "NO REPLY");
  }
  rightTrack.sentDir = CTL_RUN_CCW;

  leftTrack.lastTx  = millis();
  rightTrack.lastTx = millis();
}

// ================= DUAL-BUS STATE MACHINE ==================
void serviceTrack(Track &tr) {
  // If bus is currently busy transmitting, do not collide
  if (static_cast<int32_t>(millis() - tr.freeAt) < 0) return;

  if (tr.sentDir == 0xFFFF) {
    sendBroadcast(tr, 2, tr.targetDir);
    tr.sentDir = tr.targetDir;
    return;
  }

  // 1. STATE CHANGE (Direction change or Launching from Brake)
  if (tr.targetDir != tr.sentDir) {
    // If flipping direction while moving, drop PWM to 0 first
    if (tr.sentPwm != 0 && tr.sentDir != CTL_BRAKE) {
      sendBroadcast(tr, 4, 0);
      tr.sentPwm = 0;
      return;
    }

    // INSTANT LAUNCH: Direction + Target PWM delivered back-to-back in 20ms
    if (tr.sentPwm == 0 && tr.targetPwm > 0) {
      sendBroadcastFlush(tr, 2, tr.targetDir); // 8.3ms
      delay(FRAME_GAP_MS);                     // 4ms Modbus silence
      sendBroadcast(tr, 4, tr.targetPwm);      // 8.3ms Target PWM applied!
      tr.sentDir = tr.targetDir;
      tr.sentPwm = tr.targetPwm;
      return;
    }

    sendBroadcast(tr, 2, tr.targetDir);
    tr.sentDir = tr.targetDir;
    return;
  }

  // 2. ACTIVE DYNAMIC BRAKE
  if (tr.targetDir == CTL_BRAKE) {
    if (millis() - tr.lastTx >= REFRESH_MS) {
      sendBroadcast(tr, 2, CTL_BRAKE);
      tr.sentPwm = 0;
    }
    return;
  }

  // 3. DIRECT RAW THROTTLE (Snappy 1:1 Stick Response)
  if (abs(static_cast<int>(tr.sentPwm) - static_cast<int>(tr.targetPwm)) >= PWM_DEADBAND) {
    sendBroadcast(tr, 4, tr.targetPwm);
    tr.sentPwm = tr.targetPwm;
    return;
  }

  // 4. PERIODIC HEARTBEAT REFRESH
  if (millis() - tr.lastTx >= REFRESH_MS) {
    sendBroadcast(tr, 4, tr.targetPwm);
    tr.sentPwm = tr.targetPwm;
  }
}

int mapDirectStick(int raw, int deadzone) {
  if (abs(raw) <= deadzone) return 0;
  if (raw > 0) return map(raw, deadzone, 127, 0, 255);
  else         return map(raw, -deadzone, -128, 0, -255);
}

// STICTION BOOST: Immediate jump to MIN_START_PWM to cut through gearbox friction
void setTrackTarget(Track &tr, int speed, uint8_t trim) {
  speed = constrain(speed, -255, 255);
  if (tr.invert) speed = -speed;

  if (speed == 0) {
    tr.targetPwm = 0;
    return;
  }

  tr.targetDir = (speed > 0) ? CTL_RUN_CW : CTL_RUN_CCW;

  uint32_t pwm = map(abs(speed), 1, 255, MIN_START_PWM, PWM_MAX);
  pwm = (pwm * trim) / 100;
  if (pwm > PWM_MAX) pwm = PWM_MAX;

  tr.targetPwm = static_cast<uint16_t>(pwm);
}

// Autonomous track target using independent AUTO_MAX_PWM & active dynamic brake at 0
void setTrackTargetAuto(Track &tr, float normCmd, uint8_t trim) {
  normCmd = constrain(normCmd, -1.0f, 1.0f);
  if (fabsf(normCmd) < 0.005f) {
    applyBrake(tr);
    return;
  }

  float dirSign = tr.invert ? -normCmd : normCmd;
  tr.targetDir = (dirSign > 0.0f) ? CTL_RUN_CW : CTL_RUN_CCW;

  float mag = fabsf(dirSign);
  uint32_t pwm = AUTO_MIN_START_PWM + static_cast<uint32_t>(
      mag * static_cast<float>(AUTO_MAX_PWM - AUTO_MIN_START_PWM));
  pwm = (pwm * trim) / 100;
  if (pwm > AUTO_MAX_PWM) pwm = AUTO_MAX_PWM;
  if (pwm > PWM_MAX) pwm = PWM_MAX;

  tr.targetPwm = static_cast<uint16_t>(pwm);
}

// ================= CYTRON MDD20A ACTUATOR DRIVER ============
void controlActuator(int actId, int pinDir, bool extend, bool retract, bool invert, int spd) {
  if (extend == retract) {
    ledcWrite(actId, 0);
    return;
  }
  bool ext = invert ? !extend : extend;
  digitalWrite(pinDir, ext ? HIGH : LOW);
  ledcWrite(actId, constrain(spd, 0, 255));
}

void stopActuators() {
  ledcWrite(ACT1_ID, 0);
  ledcWrite(ACT2_ID, 0);
}

// ================= FRAMED ROS SERIAL PROTOCOL ==============
// Packet format: $QCMD,<seq>,<mode>,<lin_milli>,<ang_milli>,<flags>*<XXXX>\n
bool parseCommandLine(const char* line) {
  if (line[0] != '$') return false;
  const char* star = strchr(line, '*');
  if (!star || strlen(star + 1) != 4) return false;

  const char* body = line + 1;
  size_t bodyLen = static_cast<size_t>(star - body);
  if (bodyLen == 0 || bodyLen >= RX_BUF_SIZE) return false;

  // Verify hex CRC16
  char* endPtr = nullptr;
  long rxCrc = strtol(star + 1, &endPtr, 16);
  if (endPtr == star + 1 || *endPtr != '\0') return false;

  uint16_t calcCrc = crc16(reinterpret_cast<const uint8_t*>(body), bodyLen);
  if (static_cast<uint16_t>(rxCrc) != calcCrc) return false;

  // Parse CSV fields from a mutable copy
  char copy[RX_BUF_SIZE];
  memcpy(copy, body, bodyLen);
  copy[bodyLen] = '\0';

  char* tokens[6];
  int count = 0;
  char* tok = strtok(copy, ",");
  while (tok != nullptr && count < 6) {
    tokens[count++] = tok;
    tok = strtok(nullptr, ",");
  }
  if (count != 6 || strcmp(tokens[0], "QCMD") != 0) return false;

  auto parseStrictLong = [](const char* s, long& out) -> bool {
    if (!s || *s == '\0') return false;
    char* end = nullptr;
    out = strtol(s, &end, 10);
    return end != s && *end == '\0';
  };

  long seq = 0, mode = 0, lin = 0, ang = 0, flags = 0;
  if (!parseStrictLong(tokens[1], seq) || !parseStrictLong(tokens[2], mode) ||
      !parseStrictLong(tokens[3], lin) || !parseStrictLong(tokens[4], ang) ||
      !parseStrictLong(tokens[5], flags)) {
    return false;
  }

  if (lin < -1000 || lin > 1000 || ang < -1000 || ang > 1000) return false;

  lastRosSeq  = static_cast<uint16_t>(seq & 0xFFFF);
  rosModeReq  = (mode == MODE_AUTONOMOUS) ? MODE_AUTONOMOUS : MODE_MANUAL;
  rosLinMilli = static_cast<int16_t>(lin);
  rosAngMilli = static_cast<int16_t>(ang);
  lastRosRxMs = millis();

  rosEstopAsserted = (flags & FLAG_ESTOP) != 0;
  if (rosEstopAsserted) {
    estopLatched = true;
    rosLinMilli = 0;
    rosAngMilli = 0;
  } else if ((flags & FLAG_CLEAR_ESTOP) != 0) {
#if HAS_PS5_LIB
    if (!ps5.isConnected() || !ps5.Cross()) {
      estopLatched = false;
    }
#else
    estopLatched = false;
#endif
  }
  return true;
}

void pollRosSerial() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      rxBuf[rxIdx] = '\0';
      if (rxIdx > 0) {
        parseCommandLine(rxBuf);
      }
      rxIdx = 0;
    } else if (rxIdx < RX_BUF_SIZE - 1) {
      rxBuf[rxIdx++] = c;
    } else {
      // Buffer overflow protection: discard corrupted line
      rxIdx = 0;
    }
  }
}

void sendTelemetryStatus(bool rosAlive, bool ps5Connected) {
  int32_t lSigned = (leftTrack.targetDir == CTL_BRAKE)
                        ? 0
                        : ((leftTrack.targetDir == CTL_RUN_CW ? 1 : -1) *
                           static_cast<int32_t>(leftTrack.sentPwm));
  int32_t rSigned = (rightTrack.targetDir == CTL_BRAKE)
                        ? 0
                        : ((rightTrack.targetDir == CTL_RUN_CW ? 1 : -1) *
                           static_cast<int32_t>(rightTrack.sentPwm));
  if (leftTrack.invert)  lSigned = -lSigned;
  if (rightTrack.invert) rSigned = -rSigned;

  char body[96];
  int n = snprintf(
      body, sizeof(body),
      "QSTAT,%u,%u,%u,%u,%u,%ld,%ld",
      statSeq++,
      static_cast<unsigned>(operatingMode),
      estopLatched ? 1U : 0U,
      rosAlive ? 1U : 0U,
      ps5Connected ? 1U : 0U,
      static_cast<long>(lSigned),
      static_cast<long>(rSigned));
  if (n > 0 && static_cast<size_t>(n) < sizeof(body)) {
    uint16_t c = crc16(reinterpret_cast<const uint8_t*>(body), static_cast<size_t>(n));
    Serial.printf("$%s*%04X\n", body, c);
  }
}

// ================= ARDUINO SETUP ===========================
void setup() {
  Serial.begin(ROS_SERIAL_BAUD);

  // Bus 1 (Left Track: GPIO 16 RX, GPIO 17 TX)
  Serial2.setRxBufferSize(256);
  Serial2.begin(9600, SERIAL_8N1, 16, 17);

  // Bus 2 (Right Track: GPIO 19 RX, GPIO 18 TX)
  Serial1.setRxBufferSize(256);
  Serial1.begin(9600, SERIAL_8N1, 19, 18);

  // Actuator Direction Pins
  pinMode(ACT1_DIR, OUTPUT);
  pinMode(ACT2_DIR, OUTPUT);
  digitalWrite(ACT1_DIR, LOW);
  digitalWrite(ACT2_DIR, LOW);

  // Actuator PWM Setup (Core 2.x & 3.x compatible)
#if ESP_IDF_VERSION_MAJOR >= 5
  ledcAttach(ACT1_PWM, PWM_FREQ, PWM_RES);
  ledcAttach(ACT2_PWM, PWM_FREQ, PWM_RES);
#else
  ledcSetup(CH_ACT1, PWM_FREQ, PWM_RES);
  ledcAttachPin(ACT1_PWM, CH_ACT1);
  ledcSetup(CH_ACT2, PWM_FREQ, PWM_RES);
  ledcAttachPin(ACT2_PWM, CH_ACT2);
#endif
  stopActuators();

  delay(400);
  initDrivers();

  // Initialize PS5 Controller Bluetooth
#if HAS_PS5_LIB
  ps5.begin(PS5_MAC);
  Serial.println("# System Ready. Mode=MANUAL (ESP32 BT PS5 + ROS Serial Autonomous ready).");
#else
  Serial.println("# System Ready. Mode=MANUAL (ROS/Laptop Serial mode; ps5Controller.h not installed).");
#endif
}

// ================= MAIN LOOP ===============================
void loop() {
  pollRosSerial();

  uint32_t now = millis();
#if HAS_PS5_LIB
  bool ps5Connected = ps5.isConnected();
#else
  bool ps5Connected = false;
#endif
  if (ps5Connected) ps5WasConnected = true;

  bool rosAlive = (lastRosRxMs != 0) && ((now - lastRosRxMs) <= ROS_CMD_TIMEOUT_MS);

  // 1. Highest-priority PS5 Hardware/Operator Safety Checks
  bool ps5ManualOverride = false;
  int ps5Forward = 0;
  int ps5Turn    = 0;

#if HAS_PS5_LIB
  if (ps5Connected) {
    if (ps5.Cross()) {
      estopLatched = true;
      operatingMode = MODE_MANUAL;
    } else if (ps5.Circle() && !rosEstopAsserted) {
      estopLatched = false;
    }

    int rawX = ps5.RStickX();
    int rawY = ps5.LStickY();
    ps5Forward = -mapDirectStick(rawY, DEADZONE_STICK);
    ps5Turn    =  mapDirectStick(rawX, DEADZONE_STICK);

    if (ps5Forward != 0 || ps5Turn != 0 || ps5.R1() || ps5.R2()) {
      ps5ManualOverride = true;
    }
  }
#endif

  // 2. Determine Operating Mode (PS5 Manual Override ALWAYS wins)
  if (estopLatched || ps5ManualOverride) {
    operatingMode = MODE_MANUAL;
  } else if (rosAlive && rosModeReq == MODE_AUTONOMOUS) {
#if PS5_DROP_STOPS_AUTO
    if (ps5WasConnected && !ps5Connected) {
      operatingMode = MODE_MANUAL;
    } else {
      operatingMode = MODE_AUTONOMOUS;
    }
#else
    operatingMode = MODE_AUTONOMOUS;
#endif
  } else {
    operatingMode = MODE_MANUAL;
  }

  // 3. Apply Motor & Actuator Outputs by Mode
  if (estopLatched) {
    applyBrake(leftTrack);
    applyBrake(rightTrack);
    stopActuators();
  } else if (operatingMode == MODE_AUTONOMOUS) {
    stopActuators(); // Never move actuators autonomously in Stage 1
    if (!rosAlive) {
      applyBrake(leftTrack);
      applyBrake(rightTrack);
    } else {
      float lin = (static_cast<float>(rosLinMilli) / 1000.0f) * AUTO_LINEAR_SCALE;
      float ang = (static_cast<float>(rosAngMilli) / 1000.0f) * AUTO_ANGULAR_SCALE;

      // Differential mixing with proportional saturation preservation
      float leftF  = lin - ang;
      float rightF = lin + ang;
      float maxMag = max(fabsf(leftF), fabsf(rightF));
      if (maxMag > 1.0f) {
        leftF  /= maxMag;
        rightF /= maxMag;
      }

      if (fabsf(leftF) < 0.005f && fabsf(rightF) < 0.005f) {
        applyBrake(leftTrack);
        applyBrake(rightTrack);
      } else {
        setTrackTargetAuto(leftTrack,  leftF,  LEFT_TRIM);
        setTrackTargetAuto(rightTrack, rightF, RIGHT_TRIM);
      }
    }
  } else {
    // MODE_MANUAL (Original PS5 behavior preserved)
    if (!ps5Connected) {
      applyBrake(leftTrack);
      applyBrake(rightTrack);
      stopActuators();
    } else {
      if (ps5Forward == 0 && ps5Turn == 0) {
        applyBrake(leftTrack);
        applyBrake(rightTrack);
      } else {
        int left  = constrain(ps5Forward - ps5Turn, -255, 255);
        int right = constrain(ps5Forward + ps5Turn, -255, 255);

        setTrackTarget(leftTrack,  left,  LEFT_TRIM);
        setTrackTarget(rightTrack, right, RIGHT_TRIM);
      }

#if HAS_PS5_LIB
      // Actuator Controls (R1 = Extend, R2 = Retract)
      controlActuator(ACT1_ID, ACT1_DIR, ps5.R1(), ps5.R2(), ACT1_INVERT, ACT1_SPEED);
      controlActuator(ACT2_ID, ACT2_DIR, ps5.R1(), ps5.R2(), ACT2_INVERT, ACT2_SPEED);
#endif
    }
  }

  // Service both buses in parallel
  serviceTrack(leftTrack);
  serviceTrack(rightTrack);

  // Periodic framed telemetry back to AGX / laptop
  if (now - lastStatTxMs >= STAT_TX_INTERVAL_MS) {
    lastStatTxMs = now;
    sendTelemetryStatus(rosAlive, ps5Connected);
  }

  delay(1);
}
