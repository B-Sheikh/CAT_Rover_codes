#pragma once
// Two classic ESP32-WROOM-32 DevKits. GPIO numbers, not header positions.
// Read docs/DUAL_ESP32_WIRING.md. Keep UART0 GPIO1/3 for USB-UART.
#ifndef ROVER_ROLE
#error Select the wheel_controller or excavator_controller sketch
#endif
constexpr bool DRIVE_ENABLED=ROVER_ROLE==1;
constexpr uint8_t CONTROLLER_ROLE=ROVER_ROLE;
static_assert(ROVER_ROLE==1 || ROVER_ROLE==2,"Invalid controller role");
constexpr bool HARDWARE_CONFIRMED=true;
constexpr bool CALIBRATION_CONFIRMED=false;
// Enable only after boom/bucket power-cut, end limits and reset tests.
constexpr bool EXCAVATION_ENABLED=ROVER_ROLE==2;
// Manual profile: radio and USB keyboard; AUTO requires calibrated encoders.
constexpr bool MANUAL_ONLY=true;
constexpr bool KEYBOARD_ENABLED=true;
// Encoders now terminate on the excavator-role board; counts are merged into
// the Pi's dual-link rover packet. Wheel AUTO remains deliberately gated.
constexpr bool ENCODERS_ENABLED=ROVER_ROLE==2;
static_assert(MANUAL_ONLY || ENCODERS_ENABLED,"AUTO requires encoder feedback");
// FL, RL, FR, RR; encoder signals MUST be converted to 3.3 V.
constexpr uint8_t ENC_A[4]={34,35,36,39};
constexpr uint8_t ENC_B[4]={4,16,17,33};
constexpr int8_t ENC_SIGN[4]={1,1,1,1}, MOTOR_SIGN[4]={1,1,1,1};
constexpr uint16_t MOTOR_PWM_GAIN_MILLI[4]={1000,1000,1000,1000};
// Wheel board only: one signal drives both enables on each BTS7960.
constexpr uint8_t FL_RPWM=13,FL_LPWM=14,FR_RPWM=26,FR_LPWM=27;
constexpr uint8_t RL_PWM=18,RL_DIR=19,RR_PWM=21,RR_DIR=22;
constexpr uint8_t FL_REN=25,FL_LEN=25,FR_REN=32,FR_LEN=32;
// Both boards receive the same buffered iBUS signal, independently.
constexpr uint8_t IBUS_RX=23;
// Wheel-board MPU-6050; compass/magnetometer data is not used.
constexpr uint8_t IMU_SDA=5,IMU_SCL=15;
// Excavator board only: independent PWM/DIR per actuator.
constexpr uint8_t BOOM_PWM=18,BOOM_DIR=19;
constexpr uint8_t BUCKET_PWM=25,BUCKET_DIR=26,BUCKET2_PWM=27,BUCKET2_DIR=32;
// Excavator-board HX711 half-bridge load cell.
// GPIO 33/4 are reserved for role-2 encoder B signals after encoder migration.
constexpr uint8_t HX711_DOUT=21,HX711_SCK=22;
constexpr uint8_t BUCKET2_PWM_PERCENT=100;
constexpr int8_t BUCKET2_SIGN=1; // change to -1 if channel 2 needs opposite electrical polarity
static_assert(BUCKET2_SIGN==1 || BUCKET2_SIGN==-1,"Bucket 2 sign must be +/-1");
static_assert(BUCKET2_PWM_PERCENT>0 && BUCKET2_PWM_PERCENT<=100,"Bucket 2 scale must be 1..100");
static_assert(!ENCODERS_ENABLED || ROVER_ROLE==2,"Encoder inputs belong to the role-2 board");
// No software E-stop input. Independent motor-power cutoff remains required.
// Wiring document: steering CH1, drive CH2, mode CH5, arm CH6, boom CH3, bucket CH4.
constexpr uint8_t IBUS_CHANNELS[6]={0,1,4,5,2,3};
constexpr int8_t BOOM_SIGN=1,BUCKET_SIGN=1;
constexpr uint8_t BOOM_MAX_PWM=255,BUCKET_MAX_PWM=255;
constexpr uint16_t EXCAVATION_MAX_RUN_MS=10000;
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
constexpr uint8_t RADIO_MAX_PWM=200;
constexpr float KP[4]={160,160,160,160},KI[4]={80,80,80,80};
constexpr float KF[4]={350,350,350,350};
constexpr uint16_t COMMAND_TIMEOUT_MS=300,RC_TIMEOUT_MS=120,REVERSAL_PAUSE_MS=120;
// Validate each board's actual GPIO ownership, including reserved encoders.
#if ROVER_ROLE==1
constexpr uint8_t ALL_SIGNAL_PINS[]={FL_RPWM,FL_LPWM,FR_RPWM,FR_LPWM,RL_PWM,RL_DIR,RR_PWM,RR_DIR,
  FL_REN,FR_REN,IBUS_RX};
constexpr uint8_t OUTPUT_PINS[]={FL_RPWM,FL_LPWM,FR_RPWM,FR_LPWM,
  RL_PWM,RL_DIR,RR_PWM,RR_DIR,FL_REN,FR_REN};
#else
constexpr uint8_t ALL_SIGNAL_PINS[]={34,35,36,39,4,16,17,33,
  BOOM_PWM,BOOM_DIR,BUCKET_PWM,BUCKET_DIR,BUCKET2_PWM,BUCKET2_DIR,
  IBUS_RX,HX711_DOUT,HX711_SCK};
constexpr uint8_t OUTPUT_PINS[]={BOOM_PWM,BOOM_DIR,BUCKET_PWM,BUCKET_DIR,BUCKET2_PWM,BUCKET2_DIR,HX711_SCK};
#endif
constexpr bool uniqueSignalPins(){
  for(unsigned i=0;i<sizeof(ALL_SIGNAL_PINS);i++)
    for(unsigned j=i+1;j<sizeof(ALL_SIGNAL_PINS);j++)
      if(ALL_SIGNAL_PINS[i]==ALL_SIGNAL_PINS[j])return false;
  return true;
}
constexpr bool validSignalPins(){
  for(uint8_t p:ALL_SIGNAL_PINS)
    if(!((p>=13 && p<=19)|| (p>=21 && p<=23)|| (p>=25 && p<=27)||
         (p>=32 && p<=36)||p==39||p==4))return false;
  for(uint8_t p:OUTPUT_PINS)if(p>=34)return false;
  return true;
}
static_assert(uniqueSignalPins(),"Two signals on the same controller share a GPIO");
static_assert(validSignalPins(),"Unavailable, strap, flash or input-only output GPIO");
static_assert(IBUS_CHANNELS[0]<14 && IBUS_CHANNELS[1]<14 &&
              IBUS_CHANNELS[2]<14 && IBUS_CHANNELS[3]<14 &&
              IBUS_CHANNELS[4]<14 && IBUS_CHANNELS[5]<14,"iBUS channel out of range");
static_assert(BOOM_MAX_PWM>0 && BUCKET_MAX_PWM>0,"Actuator PWM must be 1..255");
