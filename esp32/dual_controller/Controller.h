#include <Arduino.h>
#include <esp_task_wdt.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_arduino_version.h>
#if !defined(CONFIG_IDF_TARGET_ESP32) || ESP_ARDUINO_VERSION_MAJOR < 3
#error Use classic ESP32 Dev Module and Espressif Arduino core 3.x
#endif
#include <math.h>
#include <Wire.h>
#include "DualConfig.h"
// Explicit declarations: shared header is compiled by both sketch wrappers.
float stick(uint16_t us);
void stopMotors();

portMUX_TYPE tickMux=portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t ticks[4]={};
bool outputsReady=false;
bool receiverReady=false;
uint16_t channels[6]={};
uint32_t channelSeen[6]={};
uint8_t mode=0; // 0 STOP, 1 MANUAL radio, 2 AUTO, 3 KEYBOARD (open-loop PWM)
uint16_t fault=0; // 1 estop, 2 receiver/arm, 4 setup, 8 timeout, 16 encoder
uint32_t epoch=1, lastCommand=0, lastSeq=0, lastControl=0, lastTelemetry=0;
bool armed=false, stopObserved=false, autoZeroSeen=false, haveCommand=false;
uint8_t dashboardRequest=2; // 0 hold STOP, 1 latch RC manual, 2 release to radio mode, 3 USB keyboard
uint32_t modeSeq=0, modeStamp=0; bool haveModeSeq=false;
float target[2]={}, integral[4]={}, speed[4]={};
uint32_t previousTicks[4]={}, stalledSince[4]={}, reverseUntil[4]={};
int applied[4]={}, lastDriveSign[4]={};
char rx[100], tx[180]; uint8_t rxLen=0; bool rxOverflow=false;
uint16_t txLen=0, txPos=0;
// Sensor values are invalid until a fresh successful read.
bool imuValid=false,hx711Valid=false;
float imuYawRateRadps=0;
uint32_t imuLastRead=0,imuSampleAt=0,hx711LastRead=0;
int32_t hx711Raw=0,hx711Window[5]={},hx711NoiseRaw=0;
uint16_t hx711Samples=0;uint8_t hx711WindowCount=0,hx711WindowPos=0;

bool writeMpuRegister(uint8_t reg,uint8_t value){
  Wire.beginTransmission(0x68);Wire.write(reg);Wire.write(value);
  return Wire.endTransmission()==0;
}
void initializeSensors(){
  if(DRIVE_ENABLED){
    Wire.begin(IMU_SDA,IMU_SCL);Wire.setClock(400000);Wire.setTimeOut(5);
    imuValid=writeMpuRegister(0x6B,0x00) && writeMpuRegister(0x1A,0x03)
      && writeMpuRegister(0x1B,0x00) && writeMpuRegister(0x19,0x04);
    imuLastRead=millis();
  } else {
    pinMode(HX711_DOUT,INPUT);digitalWrite(HX711_SCK,LOW);pinMode(HX711_SCK,OUTPUT);
    hx711Valid=false;hx711LastRead=millis();
  }
}
void readWheelImu(uint32_t now){
  if(!DRIVE_ENABLED || now-imuLastRead<5)return;
  imuLastRead=now;Wire.beginTransmission(0x68);Wire.write(0x47);
  if(Wire.endTransmission(false)!=0 || Wire.requestFrom((uint8_t)0x68,(uint8_t)2)!=2){imuValid=false;return;}
  int16_t raw=(int16_t)(((uint16_t)Wire.read()<<8)|Wire.read());
  imuYawRateRadps=(raw/131.0f)*(3.14159265358979323846f/180.0f);imuSampleAt=now;imuValid=true;
}
void readExcavatorScale(uint32_t now){
  if(DRIVE_ENABLED || digitalRead(HX711_DOUT)!=LOW)return;
  uint32_t raw=0;
  for(uint8_t i=0;i<24;i++){
    digitalWrite(HX711_SCK,HIGH);delayMicroseconds(1);
    raw=(raw<<1)|(digitalRead(HX711_DOUT)?1U:0U);
    digitalWrite(HX711_SCK,LOW);delayMicroseconds(1);
  }
  // 25th pulse selects channel A, gain 128 for the next conversion.
  digitalWrite(HX711_SCK,HIGH);delayMicroseconds(1);digitalWrite(HX711_SCK,LOW);
  int32_t signedRaw=(raw&0x800000U)?(int32_t)(raw|0xFF000000U):(int32_t)raw;
  hx711Raw=signedRaw;hx711Window[hx711WindowPos]=signedRaw;
  hx711WindowPos=(hx711WindowPos+1)%5;if(hx711WindowCount<5)hx711WindowCount++;
  int32_t lo=hx711Window[0],hi=hx711Window[0];
  for(uint8_t i=1;i<hx711WindowCount;i++){lo=min(lo,hx711Window[i]);hi=max(hi,hx711Window[i]);}
  hx711NoiseRaw=hi-lo;if(hx711Samples<65535)hx711Samples++;
  hx711LastRead=now;hx711Valid=true;
}

void ARDUINO_ISR_ATTR countWheel(uint8_t i) {
  int8_t d=(gpio_get_level((gpio_num_t)ENC_A[i])==gpio_get_level((gpio_num_t)ENC_B[i]))?1:-1;
  portENTER_CRITICAL_ISR(&tickMux);
  ticks[i]+=(uint32_t)(int32_t)(d*ENC_SIGN[i]);
  portEXIT_CRITICAL_ISR(&tickMux);
}
void ARDUINO_ISR_ATTR enc0(){countWheel(0);} void ARDUINO_ISR_ATTR enc1(){countWheel(1);}
void ARDUINO_ISR_ATTR enc2(){countWheel(2);} void ARDUINO_ISR_ATTR enc3(){countWheel(3);}
void snapshot(uint32_t* out){
  portENTER_CRITICAL(&tickMux);
  for(uint8_t i=0;i<4;i++)out[i]=ticks[i];
  portEXIT_CRITICAL(&tickMux);
}
uint16_t crc16(const char* s) {
  uint16_t crc=0xFFFF;
  while(*s) {crc^=(uint16_t)(uint8_t)*s++<<8;
    for(uint8_t i=0;i<8;i++) crc=(crc&0x8000)?(crc<<1)^0x1021:crc<<1;}
  return crc;
}
void rawMotor(uint8_t i, int value) {
  if(!DRIVE_ENABLED)return;
  int magnitude=(abs(value)*MOTOR_PWM_GAIN_MILLI[i]+500)/1000;
  value=value<0?-magnitude:magnitude;
  value=constrain(value,-MAX_PWM,MAX_PWM)*MOTOR_SIGN[i];
  if(i==0 || i==2) {
    uint8_t rp=i==0?FL_RPWM:FR_RPWM, lp=i==0?FL_LPWM:FR_LPWM;
    uint8_t ren=i==0?FL_REN:FR_REN, len=i==0?FL_LEN:FR_LEN;
    if(!value) {
      digitalWrite(ren,LOW);digitalWrite(len,LOW);
      ledcWrite(rp,0);ledcWrite(lp,0);
    } else {
      // Keep enables and active PWM steady for same-direction updates.
      // Clear the opposite leg before enabling a new direction.
      uint8_t active=value>0?rp:lp, inactive=value>0?lp:rp;
      if(ledcRead(inactive)) {
        digitalWrite(ren,LOW);digitalWrite(len,LOW);ledcWrite(inactive,0);
      }
      ledcWrite(active,abs(value));
      digitalWrite(ren,HIGH);digitalWrite(len,HIGH);
    }
  } else {
    uint8_t pwm=i==1?RL_PWM:RR_PWM, dir=i==1?RL_DIR:RR_DIR;
    int direction=value>=0?HIGH:LOW;
    if(gpio_get_level((gpio_num_t)dir)!=direction){ledcWrite(pwm,0);digitalWrite(dir,direction);}
    ledcWrite(pwm,abs(value));
  }
}
// Classic ESP32 has enough LEDC channels; excavator uses three PWM channels.
bool initBucket2Pwm(){return ledcAttach(BUCKET2_PWM,1000,8);}
bool writeBucket2Pwm(int duty){return ledcWrite(BUCKET2_PWM,duty);}
uint32_t auxStarted[2]={},auxReverse[2]={};
bool auxRunning[2]={},auxBlocked[2]={};
int auxSign[2]={},auxApplied[2]={},keyboardAux[2]={};
bool keyboardAuxArmed=false;
void stopImplements() {
  if(EXCAVATION_ENABLED){
    ledcWrite(BOOM_PWM,0);ledcWrite(BUCKET_PWM,0);writeBucket2Pwm(0);
    digitalWrite(BOOM_DIR,LOW);digitalWrite(BUCKET_DIR,LOW);digitalWrite(BUCKET2_DIR,LOW);
  }
  auxApplied[0]=auxApplied[1]=0;
}
void implements(uint32_t now) {
  bool radioAllowed=mode==1 && channels[2]>=1250 && channels[2]<=1750;
  bool keyboardAllowed=mode==3 && keyboardAuxArmed && haveCommand;
  if(!EXCAVATION_ENABLED || !outputsReady || (!radioAllowed && !keyboardAllowed)) {
    stopImplements();return;
  }
  for(uint8_t i=0;i<2;i++) {
    int value=(keyboardAllowed?keyboardAux[i]:stick(channels[4+i])*(i?BUCKET_MAX_PWM:BOOM_MAX_PWM))*(i?BUCKET_SIGN:BOOM_SIGN);
    if(!value){auxRunning[i]=false;auxBlocked[i]=false;}
    else if(!auxRunning[i]){auxRunning[i]=true;auxStarted[i]=now;}
    if(radioAllowed && auxRunning[i] && now-auxStarted[i]>=EXCAVATION_MAX_RUN_MS)auxBlocked[i]=true;
    if(auxBlocked[i])value=0;
    int sign=(value>0)-(value<0);
    if(sign && auxSign[i] && sign!=auxSign[i])auxReverse[i]=now+REVERSAL_PAUSE_MS;
    if(sign)auxSign[i]=sign;
    if((int32_t)(auxReverse[i]-now)>0)value=0;
    if(value>0)value=min(value,max(0,auxApplied[i])+EXCAVATION_PWM_STEP);
    if(value<0)value=max(value,min(0,auxApplied[i])-EXCAVATION_PWM_STEP);
    auxApplied[i]=value;
    if(i==0){
      // SHIELD-MD10 sign-magnitude: stop PWM before setting digital direction.
      int direction=value>0?HIGH:LOW;
      if(gpio_get_level((gpio_num_t)BOOM_DIR)!=direction){
        ledcWrite(BOOM_PWM,0);digitalWrite(BOOM_DIR,direction);
      }
      ledcWrite(BOOM_PWM,abs(value));
    }
    else {
      // SHIELD-MDD10: independent PWM and DIR; motor outputs stay separate.
      // PWM LOW brakes both channels. Clear duty before every direction change.
      int direction=value>0?LOW:HIGH;
      int direction2=(value*BUCKET2_SIGN)>0?LOW:HIGH;
      if(gpio_get_level((gpio_num_t)BUCKET_DIR)!=direction ||
         gpio_get_level((gpio_num_t)BUCKET2_DIR)!=direction2){
        ledcWrite(BUCKET_PWM,0);
        if(!writeBucket2Pwm(0)){outputsReady=false;stopMotors();return;}
        digitalWrite(BUCKET_DIR,direction);digitalWrite(BUCKET2_DIR,direction2);
      }
      ledcWrite(BUCKET_PWM,abs(value));
      int secondDuty=(abs(value)*BUCKET2_PWM_PERCENT+50)/100;
      if(!writeBucket2Pwm(secondDuty)){outputsReady=false;stopMotors();return;}
    }
  }
}
void stopMotors() {
  keyboardAuxArmed=false;keyboardAux[0]=keyboardAux[1]=0;
  stopImplements();
  for(uint8_t i=0;i<2;i++){auxRunning[i]=false;auxBlocked[i]=false;auxStarted[i]=0;}
  if(DRIVE_ENABLED){
    digitalWrite(FL_REN,LOW);digitalWrite(FL_LEN,LOW);
    digitalWrite(FR_REN,LOW);digitalWrite(FR_LEN,LOW);
  }
  for(uint8_t i=0;i<4;i++){ rawMotor(i,0);applied[i]=0;integral[i]=0;stalledSince[i]=0; }
}
void changeMode(uint8_t next) {
  if(mode==next) return;
  stopMotors(); mode=next;epoch++;autoZeroSeen=false;haveCommand=false;haveModeSeq=false;
  target[0]=target[1]=0;
}
void readReceiver() {
    if(!receiverReady)return;
    static uint8_t b[32], n=0; static uint32_t lastByte=0;
    for(uint8_t budget=0;budget<64;budget++) {
      uint8_t c;
      if(uart_read_bytes(UART_NUM_2,&c,1,0)!=1)break;
      uint32_t now=micros(); if(now-lastByte>3000) n=0;lastByte=now;
      if(n==0 && c!=0x20) continue;
      if(n==1 && c!=0x40){n=0;continue;}
      b[n++]=c;
      if(n==32) {
        n=0;uint16_t sum=0xFFFF;
        for(uint8_t j=0;j<30;j++) sum-=b[j];
        if(sum != (uint16_t)(b[30]|((uint16_t)b[31]<<8))) continue;
        bool valid=true;uint16_t values[6];
        for(uint8_t j=0;j<6;j++) {
          uint8_t p=2+2*IBUS_CHANNELS[j]; values[j]=b[p]|((uint16_t)b[p+1]<<8);
          if(values[j]<900 || values[j]>2100) valid=false;
        }
        if(valid) for(uint8_t j=0;j<6;j++){channels[j]=values[j];channelSeen[j]=now;}
      }
    }
}
float stick(uint16_t us) {
  float x=(int)us-1500;
  if(fabs(x)<50) return 0;
  return constrain((x>0?x-50:x+50)/450.0f,-1.0f,1.0f);
}
void arbitrate(uint32_t now) {
  bool valid=true;uint32_t micro=micros();
  for(uint8_t i=0;i<6;i++) if(channelSeen[i]==0 || micro-channelSeen[i]>RC_TIMEOUT_MS*1000UL) valid=false;
  // No software E-stop input; independent motor power cutoff required.
  // USB keyboard works without a receiver. A live radio STOP/disarm dominates.
  if(dashboardRequest==3) {
    if(!KEYBOARD_ENABLED || !HARDWARE_CONFIRMED || !outputsReady) {
      fault=4;changeMode(0);stopMotors();return;
    }
    if(valid && (channels[3]<1700 || channels[2]<1250)) {
      dashboardRequest=0;fault=2;changeMode(0);stopMotors();return;
    }
    if(valid && channels[2]<=1750) {
      dashboardRequest=2; // physical MANUAL takes over via normal neutral interlock
    } else {
      changeMode(3);
      if(now-lastCommand>COMMAND_TIMEOUT_MS) {
        fault=8;dashboardRequest=0;changeMode(0);stopMotors();
      }
      return;
    }
  }
  bool neutral=valid && stick(channels[0])==0 && stick(channels[1])==0 &&
    stick(channels[4])==0 && stick(channels[5])==0;
  if(!valid || channels[3]<1700 || !HARDWARE_CONFIRMED || !outputsReady) {
    armed=false;stopObserved=false;changeMode(0);stopMotors();
    fault=(!HARDWARE_CONFIRMED || !outputsReady)?4:2;return;
  }
  // Three-position CH5: low STOP; middle MANUAL; high AUTO.
  uint8_t requested=channels[2]<1250?0:(channels[2]>1750?2:1);
  if(requested==0){stopObserved=true;armed=false;fault=0;changeMode(0);stopMotors();return;}
  // Physical MANUAL always permits recovery. Dashboard requests apply only
  // when CH5 is high (AUTO/dashboard permission). Radio STOP/disarm stay dominant.
  if(requested==2 && dashboardRequest==0){changeMode(0);stopMotors();return;}
  if(requested==2 && dashboardRequest==1)requested=1;
  if(!armed){if(!stopObserved || !neutral)return;armed=true;}
  // Enter manual only with centered sticks, including transfer from AUTO.
  if(requested==1 && mode!=1 && !neutral){changeMode(0);return;}
  // With the commissioned open-loop profile, CH5 high grants dashboard USB
  // permission. Waiting for its explicit request is not a hardware setup fault.
  if(requested==2 && MANUAL_ONLY){fault=0;changeMode(0);return;}
  if(requested==2 && (!ENCODERS_ENABLED || !CALIBRATION_CONFIRMED)){fault=4;changeMode(0);return;}
  // Auto faults latch until STOP. MANUAL remains available with neutral sticks.
  if(requested==2 && (fault&24)){changeMode(0);return;}
  if(requested==1) fault=0;
  changeMode(requested);
  if(mode==2 && haveCommand && now-lastCommand>COMMAND_TIMEOUT_MS){fault=8;changeMode(0);}
}
bool parseUnsigned(char* s, uint32_t& v) {
  if(!s || !*s)return false;v=0;
  while(*s){if(*s<'0'||*s>'9')return false;uint8_t d=*s++-'0';
    if(v>429496729UL || (v==429496729UL && d>5))return false;v=v*10+d;}
  return true;
}
bool parseSpeed(char* s, int& v) {
  if(!s)return false;bool neg=*s=='-';if(neg)s++;
  uint32_t n;if(!parseUnsigned(s,n)||n>300)return false;v=neg?-(int)n:(int)n;return true;
}
void handleLine(char* line) {
  char* star=strchr(line,'*');if(!star || strlen(star+1)!=4)return;
  for(uint8_t i=1;i<=4;i++)if(!isxdigit(star[i]))return;
  uint16_t expected=strtoul(star+1,nullptr,16);*star=0;
  if(crc16(line)!=expected)return;
  if(strncmp(line,"R,",2)==0) {
    uint8_t commas=0;for(char* p=line;*p;p++)if(*p==',')commas++;
    if(commas!=4 || strstr(line,",,"))return;
    char* save;strtok_r(line,",",&save);uint32_t ep,seq,stamp,request;
    if(!parseUnsigned(strtok_r(nullptr,",",&save),ep) ||
       !parseUnsigned(strtok_r(nullptr,",",&save),seq) ||
       !parseUnsigned(strtok_r(nullptr,",",&save),stamp) ||
       !parseUnsigned(strtok_r(nullptr,",",&save),request) || request>3 || strtok_r(nullptr,",",&save))return;
    if(ep!=epoch || millis()-stamp>250 || (haveModeSeq && ((int32_t)(stamp-modeStamp)<0 || (stamp==modeStamp && (int32_t)(seq-modeSeq)<=0))))return;
    // Manual can be requested immediately; arbitration stops until sticks neutral.
    // Returning to AUTO also requires neutral sticks and fresh zero handshake.
    if(request==2 && (stick(channels[0])!=0 || stick(channels[1])!=0))return;
    if(request==3 && !KEYBOARD_ENABLED)return;
    modeSeq=seq;modeStamp=stamp;haveModeSeq=true;
    if(dashboardRequest!=request){
      dashboardRequest=request;target[0]=target[1]=0;stopMotors();
      if(request==3){lastCommand=millis();fault=0;}
    }
    return;
  }
  uint8_t commas=0;for(char* p=line;*p;p++)if(*p==',')commas++;
  if((commas!=5 && commas!=8) || strstr(line,",,"))return;
  char* save;char* part=strtok_r(line,",",&save);
  bool keyboard=part && !strcmp(part,"K");
  if(!part || (!keyboard && strcmp(part,"C")))return;
  if(commas==8 && !keyboard)return;
  uint32_t ep,seq,stamp,auxArm=0;int l,r,boom=0,bucket=0;
  if(!parseUnsigned(strtok_r(nullptr,",",&save),ep) ||
     !parseUnsigned(strtok_r(nullptr,",",&save),seq) ||
     !parseUnsigned(strtok_r(nullptr,",",&save),stamp) ||
     !parseSpeed(strtok_r(nullptr,",",&save),l) ||
     !parseSpeed(strtok_r(nullptr,",",&save),r))return;
  if(commas==8 && (!parseSpeed(strtok_r(nullptr,",",&save),boom) ||
     !parseSpeed(strtok_r(nullptr,",",&save),bucket) ||
     !parseUnsigned(strtok_r(nullptr,",",&save),auxArm) || auxArm>1))return;
  if(strtok_r(nullptr,",",&save))return;
  if(abs(boom)>BOOM_MAX_PWM || abs(bucket)>BUCKET_MAX_PWM)return;
  if((boom || bucket) && !auxArm)return;
  // Reject commands routed to the wrong board, rather than ignoring motion fields.
  if(!DRIVE_ENABLED && (l || r))return;
  if(!EXCAVATION_ENABLED && (boom || bucket || auxArm))return;
  if(auxArm && !EXCAVATION_ENABLED)return;
  uint32_t now=millis();
  if((keyboard?mode!=3:mode!=2) || ep!=epoch || now-stamp>250 || (haveCommand && (int32_t)(seq-lastSeq)<=0))return;
  if(!autoZeroSeen && (l || r || boom || bucket || auxArm))return;
  // Each excavator arm transition must arrive with all motion neutral.
  if(auxArm && !keyboardAuxArmed && (l || r || boom || bucket))return;
  if(keyboard && (abs(l)>MANUAL_MAX_PWM || abs(r)>MANUAL_MAX_PWM))return;
  autoZeroSeen=true;
  if(keyboard){
    keyboardAuxArmed=auxArm;keyboardAux[0]=boom;keyboardAux[1]=bucket;
    if(!keyboardAuxArmed)stopImplements();
  }
  lastSeq=seq;lastCommand=now;haveCommand=true;
  // Apply observed steering polarity, then the operator front/rear orientation.
  // Side swaps reverse yaw without changing forward/reverse translation.
  if(keyboard && STEERING_SIGN<0){int oldLeft=l;l=r;r=oldLeft;}
  if(keyboard && MANUAL_FORWARD_SIGN<0){int oldLeft=l;l=-r;r=-oldLeft;}
  target[0]=keyboard?l:l/1000.0f;target[1]=keyboard?r:r/1000.0f;
}
void pollUSB() {
  for(uint8_t budget=0;budget<64 && Serial.available();budget++) {
    char c=Serial.read();
    if(c=='\n'){if(!rxOverflow){rx[rxLen]=0;handleLine(rx);}rxLen=0;rxOverflow=false;}
    else if(c!='\r'){if(rxLen<sizeof(rx)-1 && !rxOverflow)rx[rxLen++]=c;else rxOverflow=true;}
  }
}
void control(uint32_t now) {
  uint32_t elapsed=now-lastControl;if(elapsed<20)return;lastControl=now;
  float dt=elapsed/1000.0f;uint32_t counts[4];
  snapshot(counts);
  for(uint8_t i=0;i<4;i++) {
    int32_t delta=(int32_t)(counts[i]-previousTicks[i]);previousTicks[i]=counts[i];
    speed[i]=delta*(PI*WHEEL_DIAMETER_M[i]/COUNTS_PER_REV[i])/dt;
  }
  if(mode==0 || elapsed>100){stopMotors();return;}
  implements(now);
  if(!outputsReady){fault=4;changeMode(0);stopMotors();return;}
  if(!DRIVE_ENABLED)return;
  float throttle=stick(channels[1])*THROTTLE_SIGN*MANUAL_FORWARD_SIGN;
  float turn=stick(channels[0])*STEERING_SIGN;
  float left=throttle+turn,right=throttle-turn; // stick right -> clockwise
  float scale=max(1.0f,max(fabs(left),fabs(right)));left/=scale;right/=scale;
  for(uint8_t i=0;i<4;i++) {
    int output=0;float desired=target[i<2?0:1];
    if(mode==1){output=(i<2?left:right)*RADIO_MAX_PWM;integral[i]=0;}
    else if(mode==3){output=haveCommand?(int)desired:0;integral[i]=0;}
    else if(haveCommand && fabs(desired)>0.005f) {
      desired=constrain(desired,-MAX_WHEEL_MPS,MAX_WHEEL_MPS);
      float err=desired-speed[i];
      integral[i]=constrain(integral[i]+err*dt,-0.5f,0.5f);
      float effort=KF[i]*desired+KP[i]*err+KI[i]*integral[i];
      // Never command active reverse torque for simple PI overspeed correction.
      output=desired>0?constrain(effort,0.0f,(float)MAX_PWM):constrain(effort,-(float)MAX_PWM,0.0f);
      if(fabs(speed[i])>1.0f || speed[i]*desired < -0.005f){fault=16;changeMode(0);return;}
      if(abs(output)>65 && fabs(speed[i])<0.005f){
        if(!stalledSince[i])stalledSince[i]=now;
        if(now-stalledSince[i]>1000){fault=16;changeMode(0);return;}
      } else stalledSince[i]=0;
    } else {integral[i]=0;stalledSince[i]=0;}
    int sign=(output>0)-(output<0);
    if(sign && lastDriveSign[i] && sign!=lastDriveSign[i]) {
      reverseUntil[i]=now+REVERSAL_PAUSE_MS;lastDriveSign[i]=sign;integral[i]=0;
    } else if(sign)lastDriveSign[i]=sign;
    if((int32_t)(reverseUntil[i]-now)>0)output=0;
    // Each wheel has its own output history. Shape both increases and decreases
    // during keyboard turns so the inside wheels do not brake abruptly.
    // Explicit zero, faults and reversal pauses still bypass the ramp.
    if((mode==1 || mode==3) && output && applied[i]*output>0){
      int step=max(1,(int)(400*dt));
      output=constrain(output,applied[i]-step,applied[i]+step);
    }else{
      if(output>0)output=min(output,max(0,applied[i])+8);
      if(output<0)output=max(output,min(0,applied[i])-8);
    }
    applied[i]=output;rawMotor(i,output);
  }
}
void telemetry(uint32_t now) {
  if(txPos<txLen){int n=min((int)(txLen-txPos),Serial.availableForWrite());
    if(n>0){Serial.write((uint8_t*)tx+txPos,n);txPos+=n;}return;}
  if(now-lastTelemetry<100)return;lastTelemetry=now;uint32_t c[4];
  snapshot(c);
  // Read programmed PWM duty back from the peripheral; this is not voltage feedback.
  int boomRead=EXCAVATION_ENABLED?min((int)ledcRead(BOOM_PWM),255):0;
  int bucketRead=EXCAVATION_ENABLED?min((int)ledcRead(BUCKET_PWM),255):0;
  if(auxApplied[0]<0)boomRead=-boomRead;
  if(auxApplied[1]<0)bucketRead=-bucketRead;
  snprintf(tx,sizeof(tx),"T,%lu,%lu,%u,%u,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%d,%d,%u",
    (unsigned long)now,(unsigned long)epoch,mode,fault,
    (unsigned long)c[0],(unsigned long)c[1],(unsigned long)c[2],(unsigned long)c[3],
    channels[0],channels[1],channels[2],channels[3],
    EXCAVATION_ENABLED && outputsReady,
    EXCAVATION_ENABLED && outputsReady && (mode==3?keyboardAuxArmed:mode==1),
    (auxBlocked[0]?1:0)|(auxBlocked[1]?2:0),boomRead,bucketRead,CONTROLLER_ROLE);
  if(DRIVE_ENABLED){
    int fl=min((int)ledcRead(FL_RPWM),255)-min((int)ledcRead(FL_LPWM),255);
    int fr=min((int)ledcRead(FR_RPWM),255)-min((int)ledcRead(FR_LPWM),255);
    int rl=min((int)ledcRead(RL_PWM),255)*(gpio_get_level((gpio_num_t)RL_DIR)?1:-1);
    int rr=min((int)ledcRead(RR_PWM),255)*(gpio_get_level((gpio_num_t)RR_DIR)?1:-1);
    unsigned enables=gpio_get_level((gpio_num_t)FL_REN) | (gpio_get_level((gpio_num_t)FL_LEN)<<1)
      | (gpio_get_level((gpio_num_t)FR_REN)<<2) | (gpio_get_level((gpio_num_t)FR_LEN)<<3);
    uint16_t used=strlen(tx);
    snprintf(tx+used,sizeof(tx)-used,",%d,%d,%d,%d,%u",fl,rl,fr,rr,enables);
    used=strlen(tx);
    uint32_t age=imuSampleAt?min((uint32_t)65535,now-imuSampleAt):65535;
    snprintf(tx+used,sizeof(tx)-used,",%ld,%u,%u",(long)lroundf(imuYawRateRadps*1000.0f),imuValid?1:0,(unsigned)age);
  } else {
    uint16_t used=strlen(tx);
    uint32_t age=hx711Valid?min((uint32_t)65535,now-hx711LastRead):65535;
    snprintf(tx+used,sizeof(tx)-used,",%ld,%u,%ld,%u,%u",(long)hx711Raw,(unsigned)hx711Samples,
      (long)hx711NoiseRaw,(unsigned)age,hx711Valid?1:0);
  }
  uint16_t crc=crc16(tx);uint16_t n=strlen(tx);
  snprintf(tx+n,sizeof(tx)-n,"*%04X\n",crc);txLen=strlen(tx);txPos=0;
}
void setup() {
  for(uint8_t p:OUTPUT_PINS){digitalWrite(p,LOW);pinMode(p,OUTPUT);}
  outputsReady=true;
  if(DRIVE_ENABLED){
    const uint8_t pwmPins[]={FL_RPWM,FL_LPWM,FR_RPWM,FR_LPWM,RL_PWM,RR_PWM};
    for(uint8_t p:pwmPins)if(!ledcAttach(p,1000,8))outputsReady=false;
  }
  if(EXCAVATION_ENABLED){
    if(!ledcAttach(BOOM_PWM,1000,8) || !ledcAttach(BUCKET_PWM,1000,8) || !initBucket2Pwm())outputsReady=false;
  }
  stopMotors();
  if(ENCODERS_ENABLED) {
  for(uint8_t i=0;i<4;i++){pinMode(ENC_A[i],INPUT);pinMode(ENC_B[i],INPUT);}
  attachInterrupt(ENC_A[0],enc0,CHANGE);attachInterrupt(ENC_A[1],enc1,CHANGE);
  attachInterrupt(ENC_A[2],enc2,CHANGE);attachInterrupt(ENC_A[3],enc3,CHANGE);
  }
  // RX-only iBUS on GPIO23. UART0 GPIO1/3 stays with the USB-UART bridge.
  uart_config_t receiverConfig={};
  receiverConfig.baud_rate=115200;receiverConfig.data_bits=UART_DATA_8_BITS;
  receiverConfig.parity=UART_PARITY_DISABLE;receiverConfig.stop_bits=UART_STOP_BITS_1;
  receiverConfig.flow_ctrl=UART_HW_FLOWCTRL_DISABLE;receiverConfig.source_clk=UART_SCLK_DEFAULT;
  receiverReady=uart_param_config(UART_NUM_2,&receiverConfig)==ESP_OK &&
    uart_set_pin(UART_NUM_2,UART_PIN_NO_CHANGE,IBUS_RX,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)==ESP_OK &&
    uart_driver_install(UART_NUM_2,256,0,0,nullptr,0)==ESP_OK;
  Serial.begin(115200);lastControl=millis();
  initializeSensors();
  esp_task_wdt_config_t config={};config.timeout_ms=300;
  config.idle_core_mask=0;config.trigger_panic=true;
  esp_err_t result=esp_task_wdt_init(&config);
  if(result==ESP_ERR_INVALID_STATE)result=esp_task_wdt_reconfigure(&config);
  if(result!=ESP_OK || esp_task_wdt_add(nullptr)!=ESP_OK){outputsReady=false;stopMotors();}
}
void loop(){
  esp_task_wdt_reset();readReceiver();pollUSB();
  uint32_t sensorNow=millis();readWheelImu(sensorNow);readExcavatorScale(sensorNow);
  // Command processing can advance millis(): sample after lastCommand is updated.
  uint32_t now=millis();
  arbitrate(now);control(now);telemetry(now);delay(1);
}
