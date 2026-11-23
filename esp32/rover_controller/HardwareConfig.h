#pragma once
// ESP32-S3-WROOM-1 N16R8, DevKit-style headers. GPIO numbers, not header positions.
// Read docs/ESP32_WIRING.md; do not reuse classic ESP32 wiring.
constexpr bool HARDWARE_CONFIRMED=true;
constexpr bool CALIBRATION_CONFIRMED=false;
// Enable only after boom/bucket power-cut, end limits and reset tests.
constexpr bool EXCAVATION_ENABLED=true;
// Manual profile: radio and USB keyboard; AUTO requires calibrated encoders.
constexpr bool MANUAL_ONLY=true;
constexpr bool KEYBOARD_ENABLED=true;
constexpr bool ENCODERS_ENABLED=false;
static_assert(MANUAL_ONLY || ENCODERS_ENABLED,"AUTO requires encoder feedback");
// FL, RL, FR, RR; encoder signals MUST be converted to 3.3 V.
constexpr uint8_t ENC_A[4]={4,5,6,7};
constexpr uint8_t ENC_B[4]={8,9,10,11};
constexpr int8_t ENC_SIGN[4]={1,1,1,1}, MOTOR_SIGN[4]={1,1,1,1};
constexpr uint8_t FL_RPWM=12,FL_LPWM=13,FR_RPWM=14,FR_LPWM=15;
constexpr uint8_t RL_PWM=16,RL_DIR=17,RR_PWM=18,RR_DIR=21;
// Four independent buffered enables; external pulldowns still required at reset.
constexpr uint8_t FL_REN=1,FL_LEN=2,FR_REN=39,FR_LEN=40;
constexpr uint8_t IBUS_RX=41; // FS-iA6B SERVO iBUS through 3.3 V receiver buffer
// Boom SHIELD-MD10: selector PWM D9, DIR D12. Read GPIO3/38 notes.
// Bucket SHIELD-MDD10: independent PWM1/PWM2, shared DIR1/DIR2.
// One actuator per output pair; never join motor outputs. See wiring guide.
constexpr uint8_t BOOM_DIR=42,BUCKET_PWM=47,BUCKET_DIR=38;
// GPIO48 was free in the rover map; do not run onboard RGB/NeoPixel code.
constexpr uint8_t BUCKET2_PWM=48;
constexpr uint8_t BUCKET2_PWM_PERCENT=100; // both bucket channels full duty at user request
static_assert(BUCKET2_PWM_PERCENT>0 && BUCKET2_PWM_PERCENT<=100,"Bucket 2 scale must be 1..100");
constexpr uint8_t BOOM_PWM=3; // U4 A8->B8->shield D9 PWM; DIR GPIO42->U4 A5/B5->D12; 10k pulldowns
// No software E-stop input. Independent motor-power cutoff remains required.
// Wiring document: steering CH1, drive CH2, mode CH5, arm CH6, boom CH3, bucket CH4.
constexpr uint8_t IBUS_CHANNELS[6]={0,1,4,5,2,3};
constexpr int8_t BOOM_SIGN=1,BUCKET_SIGN=1;
constexpr uint8_t BOOM_MAX_PWM=255,BUCKET_MAX_PWM=255;
constexpr uint16_t EXCAVATION_MAX_RUN_MS=2000;
// Radio command cap; USB hold-to-run is supervised by COMMAND_TIMEOUT_MS.
constexpr uint8_t EXCAVATION_PWM_STEP=16; // 0 -> 255 in 320 ms at 50 Hz
// Correct observed steering: A left, D right, for both USB and radio manual.
constexpr int8_t STEERING_SIGN=-1,THROTTLE_SIGN=1;
// Operator front is the former rear: reverse manual translation, preserve turning.
constexpr int8_t MANUAL_FORWARD_SIGN=-1;
static_assert(MANUAL_FORWARD_SIGN==1 || MANUAL_FORWARD_SIGN==-1,"Manual forward sign must be +/-1");
constexpr float WHEEL_DIAMETER_M[4]={0.12f,0.12f,0.12f,0.12f};
// x2 A-edge counts per complete OUTPUT wheel turn; MEASURE THESE.
constexpr float COUNTS_PER_REV[4]={600,600,600,600};
constexpr float MAX_WHEEL_MPS=0.30f;
constexpr uint8_t MAX_PWM=255,MANUAL_MAX_PWM=255;
constexpr float KP[4]={160,160,160,160},KI[4]={80,80,80,80};
constexpr float KF[4]={350,350,350,350};
constexpr uint16_t COMMAND_TIMEOUT_MS=300,RC_TIMEOUT_MS=120,REVERSAL_PAUSE_MS=120;
// Compile-time checks for accidental pin edits before connecting hardware.
constexpr uint8_t ALL_SIGNAL_PINS[]={ENC_A[0],ENC_A[1],ENC_A[2],ENC_A[3],
  ENC_B[0],ENC_B[1],ENC_B[2],ENC_B[3],
  FL_RPWM,FL_LPWM,FR_RPWM,FR_LPWM,RL_PWM,RL_DIR,RR_PWM,RR_DIR,
  FL_REN,FL_LEN,FR_REN,FR_LEN,IBUS_RX,
  BOOM_DIR,BUCKET_PWM,BUCKET_DIR,BOOM_PWM,BUCKET2_PWM};
constexpr bool uniqueSignalPins(){
  for(unsigned i=0;i<sizeof(ALL_SIGNAL_PINS);i++)
    for(unsigned j=i+1;j<sizeof(ALL_SIGNAL_PINS);j++)
      if(ALL_SIGNAL_PINS[i]==ALL_SIGNAL_PINS[j])return false;
  return true;
}
static_assert(uniqueSignalPins(),"Two rover signals share a GPIO");
constexpr bool s3RoverPin(uint8_t p){
  // GPIO3 is intentionally LOW at reset (JTAG-source strap only).
  // GPIO38 shares RGB LED DIN on some carriers: no RGB code; verify board.
  // GPIO48 is bucket PWM2; some carriers also connect RGB LED DIN.
  return (p>=1 && p<=18) || p==21 || (p>=38 && p<=42) || p==47 || p==48;
}
constexpr bool validSignalPins(){
  for(uint8_t p:ALL_SIGNAL_PINS)if(!s3RoverPin(p))return false;
  return true;
}
static_assert(validSignalPins(),"GPIO unavailable/reserved on ESP32-S3 N16R8");
static_assert(IBUS_CHANNELS[0]<14 && IBUS_CHANNELS[1]<14 &&
              IBUS_CHANNELS[2]<14 && IBUS_CHANNELS[3]<14 &&
              IBUS_CHANNELS[4]<14 && IBUS_CHANNELS[5]<14,"iBUS channel out of range");
static_assert(BOOM_MAX_PWM>0 && BUCKET_MAX_PWM>0,"Actuator PWM must be 1..255");
