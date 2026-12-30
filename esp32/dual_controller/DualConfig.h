#pragma once
// Two classic ESP32-WROOM-32 DevKits. GPIO numbers, not header positions.
// Read docs/DUAL_ESP32_WIRING.md. Keep UART0 GPIO1/3 for USB-UART.
#ifndef ROVER_ROLE
#error Select the wheel_controller or excavator_controller sketch
#endif
constexpr bool DRIVE_ENABLED = ROVER_ROLE == 1;
constexpr uint8_t CONTROLLER_ROLE = ROVER_ROLE;
static_assert(ROVER_ROLE == 1 || ROVER_ROLE == 2, "Invalid controller role");
constexpr bool HARDWARE_CONFIRMED = true;
constexpr bool CALIBRATION_CONFIRMED = false;
// Boom/bucket outputs exist only on role 2 and still need a separate explicit
// arm. Test the motor power cutoff, end limits and reset behaviour before
// relying on them.
constexpr bool EXCAVATION_ENABLED = ROVER_ROLE == 2;
// Keep AUTO disabled while encoder calibration is incomplete. Radio MANUAL and
// USB keyboard teleop remain available for wheel-only bench testing.
constexpr bool MANUAL_ONLY = true;
constexpr bool KEYBOARD_ENABLED = true;
constexpr bool ENCODERS_ENABLED = true;
constexpr uint8_t ENCODER_ROLE = 2;
constexpr bool ENCODER_CAPTURE_ENABLED =
    ENCODERS_ENABLED && CONTROLLER_ROLE == ENCODER_ROLE;
static_assert(MANUAL_ONLY || ENCODERS_ENABLED,
              "AUTO requires encoder feedback");
// Role 2 owns all wheel encoders; signals MUST be converted to 3.3 V.
constexpr uint8_t ENC_A[4] = {34, 35, 36, 39};
constexpr uint8_t ENC_B[4] = {4, 16, 17, 33};
// 500 us rejects floating-input chatter while keeping >4x headroom above
// maximum AUTO pulse rate (600 counts/rev at 0.30 m/s is about 478 counts/s).
constexpr uint32_t ENCODER_MIN_EDGE_US = 500;
constexpr int8_t ENC_SIGN[4] = {1, 1, 1, 1}, MOTOR_SIGN[4] = {1, 1, 1, 1};
// Wheel board only: PWM/DIR for every wheel. Front wheels share one two-channel
// Cytron MDD10A Rev2 (FL = PWM1/DIR1, FR = PWM2/DIR2); each rear wheel has a
// SHIELD-MD10.
constexpr uint8_t FL_PWM = 13, FL_DIR = 14, FR_PWM = 26, FR_DIR = 27;
constexpr uint8_t RL_PWM = 18, RL_DIR = 19, RR_PWM = 21, RR_DIR = 22;
// Both boards receive the same buffered iBUS signal, independently.
constexpr uint8_t IBUS_RX = 23;
// Excavator board only: boom SHIELD-MD10, and one BTS7960 for both bucket
// actuators.
constexpr uint8_t BOOM_PWM = 18, BOOM_DIR = 19;
// Through the 5 V buffer U4 to the BTS7960. BUCKET_EN drives both R_EN and
// L_EN.
constexpr uint8_t BUCKET_RPWM = 25, BUCKET_LPWM = 27, BUCKET_EN = 26;
// MPU-6500 I2C on role 2; also the encoder-capture controller.
constexpr uint8_t IMU_SDA = 21, IMU_SCL = 22;
// Camera pan servo on role 2 (positional PWM servo, external 5-6 V supply).
// GPIO13 is free on role 2; GPIO14 and GPIO32 remain spare.
constexpr bool PAN_SERVO_ENABLED = ROVER_ROLE == 2;
constexpr uint8_t PAN_SERVO_PIN = 13;
constexpr uint32_t PAN_SERVO_FREQ_HZ = 50;
constexpr uint8_t PAN_SERVO_RES_BITS = 14;
constexpr uint16_t PAN_SERVO_MIN_US = 500, PAN_SERVO_MAX_US = 2500;
static_assert(!ENCODERS_ENABLED || ENCODER_ROLE == 2,
              "Wheel encoders are assigned to role 2");
// No software E-stop input. Independent motor-power cutoff remains required.
// Wiring document: steering CH1, drive CH2, mode CH5, arm CH6, boom CH3, bucket
// CH4.
constexpr uint8_t IBUS_CHANNELS[6] = {0, 1, 4, 5, 2, 3};
constexpr int8_t BOOM_SIGN = 1, BUCKET_SIGN = 1;
constexpr uint8_t BOOM_MAX_PWM = 255, BUCKET_MAX_PWM = 255;
constexpr uint16_t EXCAVATION_MAX_RUN_MS = 10000;
// Radio command cap; USB hold-to-run is supervised by COMMAND_TIMEOUT_MS.
constexpr uint8_t EXCAVATION_PWM_STEP = 16; // 0 -> 255 in 320 ms at 50 Hz
// Correct observed steering: A left, D right, for both USB and radio manual.
constexpr int8_t STEERING_SIGN = -1, THROTTLE_SIGN = 1;
// Operator front is the former rear: reverse manual translation, preserve
// turning.
constexpr int8_t MANUAL_FORWARD_SIGN = -1;
static_assert(MANUAL_FORWARD_SIGN == 1 || MANUAL_FORWARD_SIGN == -1,
              "Manual forward sign must be +/-1");
constexpr float WHEEL_DIAMETER_M[4] = {0.12f, 0.12f, 0.12f, 0.12f};
// x2 A-edge counts per complete OUTPUT wheel turn; MEASURE THESE.
constexpr float COUNTS_PER_REV[4] = {600, 600, 600, 600};
constexpr float MAX_WHEEL_MPS = 0.30f;
constexpr uint8_t MAX_PWM = 255, MANUAL_MAX_PWM = 255;
constexpr uint8_t RADIO_MAX_PWM = 200;
constexpr float KP[4] = {160, 160, 160, 160}, KI[4] = {80, 80, 80, 80};
constexpr float KF[4] = {350, 350, 350, 350};
constexpr uint16_t COMMAND_TIMEOUT_MS = 300, RC_TIMEOUT_MS = 120,
                   REVERSAL_PAUSE_MS = 120;
// Validate each board's actual GPIO ownership, including reserved encoders.
#if ROVER_ROLE == 1
constexpr uint8_t ALL_SIGNAL_PINS[] = {FL_PWM, FL_DIR, FR_PWM, FR_DIR, RL_PWM,
                                       RL_DIR, RR_PWM, RR_DIR, IBUS_RX};
constexpr uint8_t OUTPUT_PINS[] = {FL_PWM, FL_DIR, FR_PWM, FR_DIR,
                                   RL_PWM, RL_DIR, RR_PWM, RR_DIR};
#else
constexpr uint8_t ALL_SIGNAL_PINS[] = {
    BOOM_PWM, BOOM_DIR, BUCKET_RPWM, BUCKET_LPWM, BUCKET_EN, PAN_SERVO_PIN,
    IBUS_RX,  IMU_SDA,  IMU_SCL,     ENC_A[0],    ENC_A[1],  ENC_A[2],
    ENC_A[3], ENC_B[0], ENC_B[1],    ENC_B[2],    ENC_B[3]};
constexpr uint8_t OUTPUT_PINS[] = {BOOM_PWM,    BOOM_DIR,  BUCKET_RPWM,
                                   BUCKET_LPWM, BUCKET_EN, PAN_SERVO_PIN};
#endif
constexpr bool uniqueSignalPins() {
  for (unsigned i = 0; i < sizeof(ALL_SIGNAL_PINS); i++)
    for (unsigned j = i + 1; j < sizeof(ALL_SIGNAL_PINS); j++)
      if (ALL_SIGNAL_PINS[i] == ALL_SIGNAL_PINS[j])
        return false;
  return true;
}
constexpr bool validSignalPins() {
  for (uint8_t p : ALL_SIGNAL_PINS)
    if (!((p >= 13 && p <= 19) || (p >= 21 && p <= 23) ||
          (p >= 25 && p <= 27) || (p >= 32 && p <= 36) || p == 39 || p == 4))
      return false;
  for (uint8_t p : OUTPUT_PINS)
    if (p >= 34)
      return false;
  return true;
}
static_assert(uniqueSignalPins(),
              "Two signals on the same controller share a GPIO");
static_assert(validSignalPins(),
              "Unavailable, strap, flash or input-only output GPIO");
static_assert(IBUS_CHANNELS[0] < 14 && IBUS_CHANNELS[1] < 14 &&
                  IBUS_CHANNELS[2] < 14 && IBUS_CHANNELS[3] < 14 &&
                  IBUS_CHANNELS[4] < 14 && IBUS_CHANNELS[5] < 14,
              "iBUS channel out of range");
static_assert(BOOM_MAX_PWM > 0 && BUCKET_MAX_PWM > 0,
              "Actuator PWM must be 1..255");
