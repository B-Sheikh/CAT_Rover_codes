#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_arduino_version.h>
#include <esp_task_wdt.h>
#if !defined(CONFIG_IDF_TARGET_ESP32) || ESP_ARDUINO_VERSION_MAJOR < 3
#error Use classic ESP32 Dev Module and Espressif Arduino core 3.x
#endif
#include "DualConfig.h"
#include <Wire.h>
#include <math.h>
// Explicit declarations: shared header is compiled by both sketch wrappers.
float stick(uint16_t us);
void stopMotors();

portMUX_TYPE tickMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t ticks[4] = {};
volatile uint32_t encoderLastEdgeUs[4] = {};
bool outputsReady = false;
bool receiverReady = false;
uint16_t channels[6] = {};
uint32_t channelSeen[6] = {};
uint8_t mode = 0; // 0 STOP, 1 MANUAL radio, 2 AUTO, 3 KEYBOARD (open-loop PWM)
uint16_t fault = 0; // 1 estop, 2 receiver/arm, 4 setup, 8 timeout, 16 encoder
uint32_t epoch = 1, lastCommand = 0, lastSeq = 0, lastControl = 0,
         lastTelemetry = 0;
bool armed = false, stopObserved = false, autoZeroSeen = false,
     haveCommand = false;
uint8_t dashboardRequest = 2; // 0 hold STOP, 1 latch RC manual, 2 release to
                              // radio mode, 3 USB keyboard
uint32_t modeSeq = 0, modeStamp = 0;
bool haveModeSeq = false;
float target[2] = {}, integral[4] = {}, speed[4] = {};
uint32_t previousTicks[4] = {}, stalledSince[4] = {}, reverseUntil[4] = {};
int applied[4] = {}, lastDriveSign[4] = {};
char rx[100], tx[180];
uint8_t rxLen = 0;
bool rxOverflow = false;
uint16_t txLen = 0, txPos = 0;
bool imuValid = false;
float imuYawRateRadps = 0;
uint32_t imuLastRead = 0, imuSampleAt = 0;
uint32_t lastPanSeq=0;
bool havePanSeq=false;
uint16_t panServoPulseUs=0;

uint32_t panPulseToDuty(uint16_t pulseUs){
  if(!pulseUs)return 0;
  constexpr uint32_t periodUs=1000000UL/PAN_SERVO_FREQ_HZ;
  constexpr uint32_t maxDuty=(1UL<<PAN_SERVO_RES_BITS)-1;
  return (uint32_t)(((uint64_t)pulseUs*maxDuty+(periodUs/2))/periodUs);
}
void stopPanServo(){
  if(PAN_SERVO_ENABLED)ledcWrite(PAN_SERVO_PIN,0);
  panServoPulseUs=0;
}
void applyPanServo(uint16_t pulseUs){
  if(!PAN_SERVO_ENABLED)return;
  if(!pulseUs){stopPanServo();return;}
  uint16_t clamped=constrain(pulseUs,PAN_SERVO_MIN_US,PAN_SERVO_MAX_US);
  ledcWrite(PAN_SERVO_PIN,panPulseToDuty(clamped));
  panServoPulseUs=clamped;
}

bool readMpuRegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom((uint8_t)0x68, (uint8_t)1) != 1)
    return false;
  value = Wire.read();
  return true;
}
bool writeMpuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
// Reading an absent MPU can crash the ESP32 I2C driver interrupt and reboot
// this board. Check for its address first (no receive phase), and never retry a
// failed sensor outside STOP.
void connectImu() {
  imuLastRead = millis();
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() != 0) {
    imuValid = false;
    return;
  }
  uint8_t identity = 0;
  imuValid = readMpuRegister(0x75, identity) && identity == 0x70 &&
             writeMpuRegister(0x6B, 0x00) && writeMpuRegister(0x1A, 0x03) &&
             writeMpuRegister(0x1B, 0x00) && writeMpuRegister(0x19, 0x04);
}
void initializeSensors() {
  // The MPU-6500 is wired to role 2 on GPIO21/22 alongside its encoder inputs.
  if (CONTROLLER_ROLE != 2)
    return;
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(5);
  connectImu();
}
void readWheelImu(uint32_t now) {
  if (CONTROLLER_ROLE != 2)
    return;
  if (!imuValid) {
    if (mode == 0 && now - imuLastRead >= 1000)
      connectImu();
    return;
  }
  if (now - imuLastRead < 5)
    return;
  imuLastRead = now;
  Wire.beginTransmission(0x68);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom((uint8_t)0x68, (uint8_t)2) != 2) {
    imuValid = false;
    return;
  }
  int16_t raw = (int16_t)(((uint16_t)Wire.read() << 8) | Wire.read());
  imuYawRateRadps = (raw / 131.0f) * (3.14159265358979323846f / 180.0f);
  imuSampleAt = now;
  imuValid = true;
}

void ARDUINO_ISR_ATTR countWheel(uint8_t i) {
  uint32_t now = micros();
  if ((uint32_t)(now - encoderLastEdgeUs[i]) < ENCODER_MIN_EDGE_US)
    return;
  encoderLastEdgeUs[i] = now;
  int8_t d = (gpio_get_level((gpio_num_t)ENC_A[i]) ==
              gpio_get_level((gpio_num_t)ENC_B[i]))
                 ? 1
                 : -1;
  portENTER_CRITICAL_ISR(&tickMux);
  ticks[i] += (uint32_t)(int32_t)(d * ENC_SIGN[i]);
  portEXIT_CRITICAL_ISR(&tickMux);
}
void ARDUINO_ISR_ATTR enc0() { countWheel(0); }
void ARDUINO_ISR_ATTR enc1() { countWheel(1); }
void ARDUINO_ISR_ATTR enc2() { countWheel(2); }
void ARDUINO_ISR_ATTR enc3() { countWheel(3); }
void snapshot(uint32_t *out) {
  portENTER_CRITICAL(&tickMux);
  for (uint8_t i = 0; i < 4; i++)
    out[i] = ticks[i];
  portEXIT_CRITICAL(&tickMux);
}
uint16_t crc16(const char *s) {
  uint16_t crc = 0xFFFF;
  while (*s) {
    crc ^= (uint16_t)(uint8_t)*s++ << 8;
    for (uint8_t i = 0; i < 8; i++)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}
void rawMotor(uint8_t i, int value) {
  if (!DRIVE_ENABLED)
    return;
  static constexpr uint8_t pwmPin[4] = {FL_PWM, RL_PWM, FR_PWM, RR_PWM};
  static constexpr uint8_t dirPin[4] = {FL_DIR, RL_DIR, FR_DIR, RR_DIR};
  value = constrain(value, -MAX_PWM, MAX_PWM) * MOTOR_SIGN[i];
  // DIR rests LOW, so a DIR line that reaches a PWM input cannot run a stopped
  // wheel.
  int direction = value > 0 ? HIGH : LOW;
  // Cytron sign-magnitude: clear PWM before every direction change.
  if (gpio_get_level((gpio_num_t)dirPin[i]) != direction) {
    ledcWrite(pwmPin[i], 0);
    digitalWrite(dirPin[i], direction);
  }
  ledcWrite(pwmPin[i], abs(value));
}
// One BTS7960 moves both bucket actuators. Only one leg may carry PWM at a
// time.
bool writeBucket(int value) {
  if (!value) {
    digitalWrite(BUCKET_EN, LOW);
    bool right = ledcWrite(BUCKET_RPWM, 0), left = ledcWrite(BUCKET_LPWM, 0);
    return right && left;
  }
  uint8_t active = value > 0 ? BUCKET_RPWM : BUCKET_LPWM,
          inactive = value > 0 ? BUCKET_LPWM : BUCKET_RPWM;
  if (ledcRead(inactive)) {
    digitalWrite(BUCKET_EN, LOW);
    if (!ledcWrite(inactive, 0))
      return false;
  }
  if (!ledcWrite(active, abs(value)))
    return false;
  digitalWrite(BUCKET_EN, HIGH);
  return true;
}
uint32_t auxStarted[2] = {}, auxReverse[2] = {};
bool auxRunning[2] = {}, auxBlocked[2] = {};
int auxSign[2] = {}, auxApplied[2] = {}, keyboardAux[2] = {};
bool keyboardAuxArmed = false;
void stopImplements() {
  if (EXCAVATION_ENABLED) {
    ledcWrite(BOOM_PWM, 0);
    writeBucket(0);
    digitalWrite(BOOM_DIR, LOW);
  }
  auxApplied[0] = auxApplied[1] = 0;
}
void implements(uint32_t now) {
  bool radioAllowed = mode == 1 && channels[2] >= 1250 && channels[2] <= 1750;
  bool keyboardAllowed = mode == 3 && keyboardAuxArmed && haveCommand;
  if (!EXCAVATION_ENABLED || !outputsReady ||
      (!radioAllowed && !keyboardAllowed)) {
    stopImplements();
    return;
  }
  for (uint8_t i = 0; i < 2; i++) {
    int value = (keyboardAllowed ? keyboardAux[i]
                                 : stick(channels[4 + i]) *
                                       (i ? BUCKET_MAX_PWM : BOOM_MAX_PWM)) *
                (i ? BUCKET_SIGN : BOOM_SIGN);
    if (!value) {
      auxRunning[i] = false;
      auxBlocked[i] = false;
    } else if (!auxRunning[i]) {
      auxRunning[i] = true;
      auxStarted[i] = now;
    }
    if (radioAllowed && auxRunning[i] &&
        now - auxStarted[i] >= EXCAVATION_MAX_RUN_MS)
      auxBlocked[i] = true;
    if (auxBlocked[i])
      value = 0;
    int sign = (value > 0) - (value < 0);
    if (sign && auxSign[i] && sign != auxSign[i])
      auxReverse[i] = now + REVERSAL_PAUSE_MS;
    if (sign)
      auxSign[i] = sign;
    if ((int32_t)(auxReverse[i] - now) > 0)
      value = 0;
    if (value > 0)
      value = min(value, max(0, auxApplied[i]) + EXCAVATION_PWM_STEP);
    if (value < 0)
      value = max(value, min(0, auxApplied[i]) - EXCAVATION_PWM_STEP);
    auxApplied[i] = value;
    if (i == 0) {
      // SHIELD-MD10 sign-magnitude: stop PWM before setting digital direction.
      int direction = value > 0 ? HIGH : LOW;
      if (gpio_get_level((gpio_num_t)BOOM_DIR) != direction) {
        ledcWrite(BOOM_PWM, 0);
        digitalWrite(BOOM_DIR, direction);
      }
      ledcWrite(BOOM_PWM, abs(value));
    } else if (!writeBucket(value)) {
      outputsReady = false;
      stopMotors();
      return;
    }
  }
}
void stopMotors() {
  keyboardAuxArmed = false;
  keyboardAux[0] = keyboardAux[1] = 0;
  stopImplements();
  stopPanServo();
  for (uint8_t i = 0; i < 2; i++) {
    auxRunning[i] = false;
    auxBlocked[i] = false;
    auxStarted[i] = 0;
  }
  for (uint8_t i = 0; i < 4; i++) {
    rawMotor(i, 0);
    applied[i] = 0;
    integral[i] = 0;
    stalledSince[i] = 0;
  }
}
void changeMode(uint8_t next) {
  if(mode==next) return;
  stopMotors(); mode=next;epoch++;autoZeroSeen=false;haveCommand=false;haveModeSeq=false;havePanSeq=false;
  target[0]=target[1]=0;
}
void readReceiver() {
  if (!receiverReady)
    return;
  static uint8_t b[32], n = 0;
  static uint32_t lastByte = 0;
  for (uint8_t budget = 0; budget < 64; budget++) {
    uint8_t c;
    if (uart_read_bytes(UART_NUM_2, &c, 1, 0) != 1)
      break;
    uint32_t now = micros();
    if (now - lastByte > 3000)
      n = 0;
    lastByte = now;
    if (n == 0 && c != 0x20)
      continue;
    if (n == 1 && c != 0x40) {
      n = 0;
      continue;
    }
    b[n++] = c;
    if (n == 32) {
      n = 0;
      uint16_t sum = 0xFFFF;
      for (uint8_t j = 0; j < 30; j++)
        sum -= b[j];
      if (sum != (uint16_t)(b[30] | ((uint16_t)b[31] << 8)))
        continue;
      bool valid = true;
      uint16_t values[6];
      for (uint8_t j = 0; j < 6; j++) {
        uint8_t p = 2 + 2 * IBUS_CHANNELS[j];
        values[j] = b[p] | ((uint16_t)b[p + 1] << 8);
        if (values[j] < 900 || values[j] > 2100)
          valid = false;
      }
      if (valid)
        for (uint8_t j = 0; j < 6; j++) {
          channels[j] = values[j];
          channelSeen[j] = now;
        }
    }
  }
}
float stick(uint16_t us) {
  float x = (int)us - 1500;
  if (fabs(x) < 50)
    return 0;
  return constrain((x > 0 ? x - 50 : x + 50) / 450.0f, -1.0f, 1.0f);
}
void arbitrate(uint32_t now) {
  bool valid = true;
  uint32_t micro = micros();
  for (uint8_t i = 0; i < 6; i++)
    if (channelSeen[i] == 0 || micro - channelSeen[i] > RC_TIMEOUT_MS * 1000UL)
      valid = false;
  // No software E-stop input; independent motor power cutoff required.
  // USB keyboard works without a receiver. A live radio STOP/disarm dominates.
  if (dashboardRequest == 3) {
    if (!KEYBOARD_ENABLED || !HARDWARE_CONFIRMED || !outputsReady) {
      fault = 4;
      changeMode(0);
      stopMotors();
      return;
    }
    if (valid && (channels[3] < 1700 || channels[2] < 1250)) {
      dashboardRequest = 0;
      fault = 2;
      changeMode(0);
      stopMotors();
      return;
    }
    if (valid && channels[2] <= 1750) {
      dashboardRequest =
          2; // physical MANUAL takes over via normal neutral interlock
    } else {
      changeMode(3);
      if (now - lastCommand > COMMAND_TIMEOUT_MS) {
        fault = 8;
        dashboardRequest = 0;
        changeMode(0);
        stopMotors();
      }
      return;
    }
  }
  bool neutral = valid && stick(channels[0]) == 0 && stick(channels[1]) == 0 &&
                 stick(channels[4]) == 0 && stick(channels[5]) == 0;
  if (!valid || channels[3] < 1700 || !HARDWARE_CONFIRMED || !outputsReady) {
    armed = false;
    stopObserved = false;
    changeMode(0);
    stopMotors();
    fault = (!HARDWARE_CONFIRMED || !outputsReady) ? 4 : 2;
    return;
  }
  // Three-position CH5: low STOP; middle MANUAL; high AUTO.
  uint8_t requested = channels[2] < 1250 ? 0 : (channels[2] > 1750 ? 2 : 1);
  if (requested == 0) {
    stopObserved = true;
    armed = false;
    fault = 0;
    changeMode(0);
    stopMotors();
    return;
  }
  // Physical MANUAL always permits recovery. Dashboard requests apply only
  // when CH5 is high (AUTO/dashboard permission). Radio STOP/disarm stay
  // dominant.
  if (requested == 2 && dashboardRequest == 0) {
    changeMode(0);
    stopMotors();
    return;
  }
  if (requested == 2 && dashboardRequest == 1)
    requested = 1;
  if (!armed) {
    if (!stopObserved || !neutral)
      return;
    armed = true;
  }
  // Enter manual only with centered sticks, including transfer from AUTO.
  if (requested == 1 && mode != 1 && !neutral) {
    changeMode(0);
    return;
  }
  // With the commissioned open-loop profile, CH5 high grants dashboard USB
  // permission. Waiting for its explicit request is not a hardware setup fault.
  if (requested == 2 && MANUAL_ONLY) {
    fault = 0;
    changeMode(0);
    return;
  }
  if (requested == 2 && (!ENCODERS_ENABLED || !CALIBRATION_CONFIRMED)) {
    fault = 4;
    changeMode(0);
    return;
  }
  // Auto faults latch until STOP. MANUAL remains available with neutral sticks.
  if (requested == 2 && (fault & 24)) {
    changeMode(0);
    return;
  }
  if (requested == 1)
    fault = 0;
  changeMode(requested);
  if (mode == 2 && haveCommand && now - lastCommand > COMMAND_TIMEOUT_MS) {
    fault = 8;
    changeMode(0);
  }
}
bool parseUnsigned(char *s, uint32_t &v) {
  if (!s || !*s)
    return false;
  v = 0;
  while (*s) {
    if (*s < '0' || *s > '9')
      return false;
    uint8_t d = *s++ - '0';
    if (v > 429496729UL || (v == 429496729UL && d > 5))
      return false;
    v = v * 10 + d;
  }
  return true;
}
bool parseSpeed(char *s, int &v) {
  if (!s)
    return false;
  bool neg = *s == '-';
  if (neg)
    s++;
  uint32_t n;
  if (!parseUnsigned(s, n) || n > 300)
    return false;
  v = neg ? -(int)n : (int)n;
  return true;
}
void handleLine(char *line) {
  char *star = strchr(line, '*');
  if (!star || strlen(star + 1) != 4)
    return;
  for (uint8_t i = 1; i <= 4; i++)
    if (!isxdigit(star[i]))
      return;
  uint16_t expected = strtoul(star + 1, nullptr, 16);
  *star = 0;
  if (crc16(line) != expected)
    return;
  if (strncmp(line, "R,", 2) == 0) {
    uint8_t commas = 0;
    for (char *p = line; *p; p++)
      if (*p == ',')
        commas++;
    if (commas != 4 || strstr(line, ",,"))
      return;
    char *save;
    strtok_r(line, ",", &save);
    uint32_t ep, seq, stamp, request;
    if (!parseUnsigned(strtok_r(nullptr, ",", &save), ep) ||
        !parseUnsigned(strtok_r(nullptr, ",", &save), seq) ||
        !parseUnsigned(strtok_r(nullptr, ",", &save), stamp) ||
        !parseUnsigned(strtok_r(nullptr, ",", &save), request) || request > 3 ||
        strtok_r(nullptr, ",", &save))
      return;
    if (ep != epoch || millis() - stamp > 250 ||
        (haveModeSeq &&
         ((int32_t)(stamp - modeStamp) < 0 ||
          (stamp == modeStamp && (int32_t)(seq - modeSeq) <= 0))))
      return;
    // Manual can be requested immediately; arbitration stops until sticks
    // neutral. Returning to AUTO also requires neutral sticks and fresh zero
    // handshake.
    if (request == 2 && (stick(channels[0]) != 0 || stick(channels[1]) != 0))
      return;
    if (request == 3 && !KEYBOARD_ENABLED)
      return;
    modeSeq = seq;
    modeStamp = stamp;
    haveModeSeq = true;
    if (dashboardRequest != request) {
      dashboardRequest = request;
      target[0] = target[1] = 0;
      stopMotors();
      if (request == 3) {
        lastCommand = millis();
        fault = 0;
      }
    }
    return;
  }
  if(strncmp(line,"P,",2)==0) {
    uint8_t commas=0;for(char* p=line;*p;p++)if(*p==',')commas++;
    if(commas!=4 || strstr(line,",,"))return;
    char* save;strtok_r(line,",",&save);uint32_t ep,seq,stamp,pulse;
    if(!parseUnsigned(strtok_r(nullptr,",",&save),ep) ||
       !parseUnsigned(strtok_r(nullptr,",",&save),seq) ||
       !parseUnsigned(strtok_r(nullptr,",",&save),stamp) ||
       !parseUnsigned(strtok_r(nullptr,",",&save),pulse) || strtok_r(nullptr,",",&save))return;
    if(!PAN_SERVO_ENABLED || !outputsReady)return;
    if(pulse!=0 && (pulse<PAN_SERVO_MIN_US || pulse>PAN_SERVO_MAX_US))return;
    uint32_t now=millis();
    if((mode!=2 && mode!=3) || ep!=epoch || now-stamp>250 || (havePanSeq && (int32_t)(seq-lastPanSeq)<=0))return;
    // Deliberately does NOT refresh lastCommand so the 300 ms drive watchdog stays strict.
    lastPanSeq=seq;havePanSeq=true;
    applyPanServo((uint16_t)pulse);
    return;
  }
  uint8_t commas = 0;
  for (char *p = line; *p; p++)
    if (*p == ',')
      commas++;
  if ((commas != 5 && commas != 8) || strstr(line, ",,"))
    return;
  char *save;
  char *part = strtok_r(line, ",", &save);
  bool keyboard = part && !strcmp(part, "K");
  if (!part || (!keyboard && strcmp(part, "C")))
    return;
  if (commas == 8 && !keyboard)
    return;
  uint32_t ep, seq, stamp, auxArm = 0;
  int l, r, boom = 0, bucket = 0;
  if (!parseUnsigned(strtok_r(nullptr, ",", &save), ep) ||
      !parseUnsigned(strtok_r(nullptr, ",", &save), seq) ||
      !parseUnsigned(strtok_r(nullptr, ",", &save), stamp) ||
      !parseSpeed(strtok_r(nullptr, ",", &save), l) ||
      !parseSpeed(strtok_r(nullptr, ",", &save), r))
    return;
  if (commas == 8 &&
      (!parseSpeed(strtok_r(nullptr, ",", &save), boom) ||
       !parseSpeed(strtok_r(nullptr, ",", &save), bucket) ||
       !parseUnsigned(strtok_r(nullptr, ",", &save), auxArm) || auxArm > 1))
    return;
  if (strtok_r(nullptr, ",", &save))
    return;
  if (abs(boom) > BOOM_MAX_PWM || abs(bucket) > BUCKET_MAX_PWM)
    return;
  if ((boom || bucket) && !auxArm)
    return;
  // Reject commands routed to the wrong board, rather than ignoring motion
  // fields.
  if (!DRIVE_ENABLED && (l || r))
    return;
  if (!EXCAVATION_ENABLED && (boom || bucket || auxArm))
    return;
  if (auxArm && !EXCAVATION_ENABLED)
    return;
  uint32_t now = millis();
  if ((keyboard ? mode != 3 : mode != 2) || ep != epoch || now - stamp > 250 ||
      (haveCommand && (int32_t)(seq - lastSeq) <= 0))
    return;
  if (!autoZeroSeen && (l || r || boom || bucket || auxArm))
    return;
  // Each excavator arm transition must arrive with all motion neutral.
  if (auxArm && !keyboardAuxArmed && (l || r || boom || bucket))
    return;
  if (keyboard && (abs(l) > MANUAL_MAX_PWM || abs(r) > MANUAL_MAX_PWM))
    return;
  autoZeroSeen = true;
  if (keyboard) {
    keyboardAuxArmed = auxArm;
    keyboardAux[0] = boom;
    keyboardAux[1] = bucket;
    if (!keyboardAuxArmed)
      stopImplements();
  }
  lastSeq = seq;
  lastCommand = now;
  haveCommand = true;
  // Apply observed steering polarity, then the operator front/rear orientation.
  // Side swaps reverse yaw without changing forward/reverse translation.
  if (keyboard && STEERING_SIGN < 0) {
    int oldLeft = l;
    l = r;
    r = oldLeft;
  }
  if (keyboard && MANUAL_FORWARD_SIGN < 0) {
    int oldLeft = l;
    l = -r;
    r = -oldLeft;
  }
  target[0] = keyboard ? l : l / 1000.0f;
  target[1] = keyboard ? r : r / 1000.0f;
}
void pollUSB() {
  for (uint8_t budget = 0; budget < 64 && Serial.available(); budget++) {
    char c = Serial.read();
    if (c == '\n') {
      if (!rxOverflow) {
        rx[rxLen] = 0;
        handleLine(rx);
      }
      rxLen = 0;
      rxOverflow = false;
    } else if (c != '\r') {
      if (rxLen < sizeof(rx) - 1 && !rxOverflow)
        rx[rxLen++] = c;
      else
        rxOverflow = true;
    }
  }
}
void control(uint32_t now) {
  uint32_t elapsed = now - lastControl;
  if (elapsed < 20)
    return;
  lastControl = now;
  float dt = elapsed / 1000.0f;
  uint32_t counts[4];
  snapshot(counts);
  for (uint8_t i = 0; i < 4; i++) {
    int32_t delta = (int32_t)(counts[i] - previousTicks[i]);
    previousTicks[i] = counts[i];
    speed[i] = delta * (PI * WHEEL_DIAMETER_M[i] / COUNTS_PER_REV[i]) / dt;
  }
  if (mode == 0 || elapsed > 100) {
    stopMotors();
    return;
  }
  implements(now);
  if (!outputsReady) {
    fault = 4;
    changeMode(0);
    stopMotors();
    return;
  }
  if (!DRIVE_ENABLED)
    return;
  float throttle = stick(channels[1]) * THROTTLE_SIGN * MANUAL_FORWARD_SIGN;
  float turn = stick(channels[0]) * STEERING_SIGN;
  float left = throttle + turn,
        right = throttle - turn; // stick right -> clockwise
  float scale = max(1.0f, max(fabs(left), fabs(right)));
  left /= scale;
  right /= scale;
  for (uint8_t i = 0; i < 4; i++) {
    int output = 0;
    float desired = target[i < 2 ? 0 : 1];
    if (mode == 1) {
      output = (i < 2 ? left : right) * RADIO_MAX_PWM;
      integral[i] = 0;
    } else if (mode == 3) {
      output = haveCommand ? (int)desired : 0;
      integral[i] = 0;
    } else if (mode == 2 && ENCODER_ROLE != CONTROLLER_ROLE && haveCommand &&
               fabs(desired) > 0.005f) {
      // Role 2 owns the wheel encoders. Role 1 uses measured feed-forward only;
      // the Pi fuses role-2 counts/gyro with AprilTags and stops on excess
      // slip.
      desired = constrain(desired, -MAX_WHEEL_MPS, MAX_WHEEL_MPS);
      output = constrain(KF[i] * desired, -(float)MAX_PWM, (float)MAX_PWM);
      integral[i] = 0;
      stalledSince[i] = 0;
    } else if (haveCommand && fabs(desired) > 0.005f) {
      desired = constrain(desired, -MAX_WHEEL_MPS, MAX_WHEEL_MPS);
      float err = desired - speed[i];
      integral[i] = constrain(integral[i] + err * dt, -0.5f, 0.5f);
      float effort = KF[i] * desired + KP[i] * err + KI[i] * integral[i];
      // Never command active reverse torque for simple PI overspeed correction.
      output = desired > 0 ? constrain(effort, 0.0f, (float)MAX_PWM)
                           : constrain(effort, -(float)MAX_PWM, 0.0f);
      if (fabs(speed[i]) > 1.0f || speed[i] * desired < -0.005f) {
        fault = 16;
        changeMode(0);
        return;
      }
      if (abs(output) > 65 && fabs(speed[i]) < 0.005f) {
        if (!stalledSince[i])
          stalledSince[i] = now;
        if (now - stalledSince[i] > 1000) {
          fault = 16;
          changeMode(0);
          return;
        }
      } else
        stalledSince[i] = 0;
    } else {
      integral[i] = 0;
      stalledSince[i] = 0;
    }
    int sign = (output > 0) - (output < 0);
    if (sign && lastDriveSign[i] && sign != lastDriveSign[i]) {
      reverseUntil[i] = now + REVERSAL_PAUSE_MS;
      lastDriveSign[i] = sign;
      integral[i] = 0;
    } else if (sign)
      lastDriveSign[i] = sign;
    if ((int32_t)(reverseUntil[i] - now) > 0)
      output = 0;
    // Each wheel has its own output history. Shape both increases and decreases
    // during keyboard turns so the inside wheels do not brake abruptly.
    // Explicit zero, faults and reversal pauses still bypass the ramp.
    if ((mode == 1 || mode == 3) && output && applied[i] * output > 0) {
      int step = max(1, (int)(400 * dt));
      output = constrain(output, applied[i] - step, applied[i] + step);
    } else {
      if (output > 0)
        output = min(output, max(0, applied[i]) + 8);
      if (output < 0)
        output = max(output, min(0, applied[i]) - 8);
    }
    applied[i] = output;
    rawMotor(i, output);
  }
}
// The last wheel field held the front BTS7960 enables, which could only read 0,
// 3, 12 or 15. 5 tells the Pi that this firmware drives the fronts through a
// Cytron PWM/DIR board.
constexpr unsigned FRONT_DRIVER_MARK = 5;
void telemetry(uint32_t now) {
  if (txPos < txLen) {
    int n = min((int)(txLen - txPos), Serial.availableForWrite());
    if (n > 0) {
      Serial.write((uint8_t *)tx + txPos, n);
      txPos += n;
    }
    return;
  }
  if (now - lastTelemetry < 100)
    return;
  lastTelemetry = now;
  uint32_t c[4];
  snapshot(c);
  // Read programmed PWM duty back from the peripheral; this is not voltage
  // feedback.
  int boomRead = EXCAVATION_ENABLED ? min((int)ledcRead(BOOM_PWM), 255) : 0;
  int bucketRead =
      EXCAVATION_ENABLED
          ? min((int)max(ledcRead(BUCKET_RPWM), ledcRead(BUCKET_LPWM)), 255)
          : 0;
  if (auxApplied[0] < 0)
    boomRead = -boomRead;
  if (auxApplied[1] < 0)
    bucketRead = -bucketRead;
  snprintf(tx, sizeof(tx),
           "T,%lu,%lu,%u,%u,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%d,%d,%u",
           (unsigned long)now, (unsigned long)epoch, mode, fault,
           (unsigned long)c[0], (unsigned long)c[1], (unsigned long)c[2],
           (unsigned long)c[3], channels[0], channels[1], channels[2],
           channels[3], EXCAVATION_ENABLED && outputsReady,
           EXCAVATION_ENABLED && outputsReady &&
               (mode == 3 ? keyboardAuxArmed : mode == 1),
           (auxBlocked[0] ? 1 : 0) | (auxBlocked[1] ? 2 : 0), boomRead,
           bucketRead, CONTROLLER_ROLE);
  if (DRIVE_ENABLED) {
    auto signedDuty = [](uint8_t pwm, uint8_t dir) {
      return min((int)ledcRead(pwm), 255) *
             (gpio_get_level((gpio_num_t)dir) ? 1 : -1);
    };
    int fl = signedDuty(FL_PWM, FL_DIR), rl = signedDuty(RL_PWM, RL_DIR);
    int fr = signedDuty(FR_PWM, FR_DIR), rr = signedDuty(RR_PWM, RR_DIR);
    uint16_t used = strlen(tx);
    snprintf(tx + used, sizeof(tx) - used, ",%d,%d,%d,%d,%u", fl, rl, fr, rr,
             FRONT_DRIVER_MARK);
  }
  if(CONTROLLER_ROLE==2){
    uint16_t used=strlen(tx);
    uint32_t age=imuSampleAt?min((uint32_t)65535,now-imuSampleAt):65535;
    snprintf(tx+used,sizeof(tx)-used,",%ld,%u,%u,%u",(long)lroundf(imuYawRateRadps*1000.0f),imuValid?1:0,(unsigned)age,(unsigned)panServoPulseUs);
  }
  uint16_t crc = crc16(tx);
  uint16_t n = strlen(tx);
  snprintf(tx + n, sizeof(tx) - n, "*%04X\n", crc);
  txLen = strlen(tx);
  txPos = 0;
}
void setup() {
  for (uint8_t p : OUTPUT_PINS) {
    digitalWrite(p, LOW);
    pinMode(p, OUTPUT);
  }
  outputsReady = true;
  if (DRIVE_ENABLED) {
    const uint8_t pwmPins[] = {FL_PWM, FR_PWM, RL_PWM, RR_PWM};
    for (uint8_t p : pwmPins)
      if (!ledcAttach(p, 1000, 8))
        outputsReady = false;
  }
  if(PAN_SERVO_ENABLED){
    if(!ledcAttach(PAN_SERVO_PIN,PAN_SERVO_FREQ_HZ,PAN_SERVO_RES_BITS))outputsReady=false;
  }
  if (EXCAVATION_ENABLED) {
    if (!ledcAttach(BOOM_PWM, 1000, 8) || !ledcAttach(BUCKET_RPWM, 1000, 8) ||
        !ledcAttach(BUCKET_LPWM, 1000, 8))
      outputsReady = false;
  }
  stopMotors();
  if (ENCODER_CAPTURE_ENABLED) {
    // GPIO34-39 cannot enable internal pulls; A-side encoder/buffer inputs need
    // external bias when the encoder output is open-collector or disconnected.
    // B-side pullups give a defined idle level if the level-shifter is
    // disabled.
    for (uint8_t i = 0; i < 4; i++) {
      pinMode(ENC_A[i], INPUT);
      pinMode(ENC_B[i], INPUT_PULLUP);
    }
    attachInterrupt(ENC_A[0], enc0, CHANGE);
    attachInterrupt(ENC_A[1], enc1, CHANGE);
    attachInterrupt(ENC_A[2], enc2, CHANGE);
    attachInterrupt(ENC_A[3], enc3, CHANGE);
  }
  // RX-only iBUS on GPIO23. UART0 GPIO1/3 stays with the USB-UART bridge.
  uart_config_t receiverConfig = {};
  receiverConfig.baud_rate = 115200;
  receiverConfig.data_bits = UART_DATA_8_BITS;
  receiverConfig.parity = UART_PARITY_DISABLE;
  receiverConfig.stop_bits = UART_STOP_BITS_1;
  receiverConfig.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  receiverConfig.source_clk = UART_SCLK_DEFAULT;
  receiverReady =
      uart_param_config(UART_NUM_2, &receiverConfig) == ESP_OK &&
      uart_set_pin(UART_NUM_2, UART_PIN_NO_CHANGE, IBUS_RX, UART_PIN_NO_CHANGE,
                   UART_PIN_NO_CHANGE) == ESP_OK &&
      uart_driver_install(UART_NUM_2, 256, 0, 0, nullptr, 0) == ESP_OK;
  Serial.begin(115200);
  lastControl = millis();
  initializeSensors();
  esp_task_wdt_config_t config = {};
  config.timeout_ms = 300;
  config.idle_core_mask = 0;
  config.trigger_panic = true;
  esp_err_t result = esp_task_wdt_init(&config);
  if (result == ESP_ERR_INVALID_STATE)
    result = esp_task_wdt_reconfigure(&config);
  if (result != ESP_OK || esp_task_wdt_add(nullptr) != ESP_OK) {
    outputsReady = false;
    stopMotors();
  }
}
void loop() {
  esp_task_wdt_reset();
  readReceiver();
  pollUSB();
  readWheelImu(millis());
  // Command processing can advance millis(): sample after lastCommand is
  // updated.
  uint32_t now = millis();
  arbitrate(now);
  control(now);
  telemetry(now);
  delay(1);
}
