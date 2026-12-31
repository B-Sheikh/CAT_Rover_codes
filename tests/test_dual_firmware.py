"""Compile and execute both real classic ESP32 roles; no physical hardware."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from test_firmware import STUB

ROOT=Path(__file__).resolve().parents[1]
STUB=STUB.replace('#define CONFIG_IDF_TARGET_ESP32S3 1','#define CONFIG_IDF_TARGET_ESP32 1')
STUB=STUB.replace('#define INPUT 0','#define INPUT 0\n#define INPUT_PULLUP 2')
STUB=STUB.replace('#pragma once','#pragma once\n#include <initializer_list>\n#include <utility>',1) if '#pragma once' in STUB else '#include <initializer_list>\n#include <utility>\n'+STUB
# Track pin ownership and enforce zero PWM before any wheel or boom DIR changes.
STUB=STUB.replace('int levels[64]={}', 'bool touched[64]={};int levels[64]={}')
a=STUB.index('void digitalWrite(');b=STUB.index('void attachInterrupt',a)
STUB=STUB[:a]+'''void digitalWrite(int p,int v){touched[p]=true;
 for(auto& pair:{std::pair<int,int>{14,13},{19,18},{22,21},{27,26},{27,25}})
  if(p==pair.first && levels[p]!=v && attached[pair.second])assert(duties[pair.second]==0);
 levels[p]=v;if(!v)lowWrites[p]++;}
void pinMode(int p,int){touched[p]=true;}
'''+STUB[b:]
# Advance time while the final command byte arrives, reproducing UART processing
# crossing a millisecond boundary before watchdog arbitration.
STUB=STUB.replace('struct FakeSerial {', 'const char* fakeUsbInput=nullptr;int fakeUsbIndex=0;\nstruct FakeSerial {')
STUB=STUB.replace('int available(){return 0;}int read(){return 0;}',
 'int available(){return fakeUsbInput && fakeUsbInput[fakeUsbIndex];}int read(){char c=fakeUsbInput[fakeUsbIndex++];if(c==10)fakeNow++;return c;}')
STUB=STUB.replace('int uart_read_bytes(int,uint8_t*,int,int){return 0;}',
 'uint8_t fakeIbus[32]={};int fakeIbusPos=32;int uart_read_bytes(int,uint8_t* out,int,int){if(fakeIbusPos>=32)return 0;*out=fakeIbus[fakeIbusPos++];return 1;}')
# A gyro on the bus that answers, unless `wireBroken` (motor noise) or absent.
WIRE=r'''#pragma once
#include <stdint.h>
static bool wirePresent=false,wireBroken=false;static int wireReg=0,wireLeft=0,wireSetups=0;
class TwoWire { public: void begin(int,int){} void setClock(int){} void setTimeOut(int){}
 bool first=true;void beginTransmission(uint8_t){first=true;}
 void write(uint8_t v){if(first)wireReg=v;else if(wireReg==0x6B)wireSetups++;first=false;}
 int endTransmission(bool=true){return wirePresent && !wireBroken?0:1;}
 int requestFrom(uint8_t,uint8_t n){assert(wirePresent);if(wireBroken)return 0;wireLeft=n;return n;}
 int read(){if(wireReg==0x75)return 0x70;return wireLeft--==2?0x01:0x00;} };
static TwoWire Wire;
'''
HARNESS=r'''
#include "Controller.h"
void frame(const char* body){char line[120];snprintf(line,sizeof(line),"%s*%04X",body,crc16(body));handleLine(line);}
uint32_t sequence=0;
void drive(int l=0,int r=0,int boom=0,int bucket=0,bool aux=false){
 char body[120];snprintf(body,sizeof(body),"K,%lu,%lu,%lu,%d,%d,%d,%d,%d",
 (unsigned long)epoch,(unsigned long)++sequence,(unsigned long)millis(),l,r,boom,bucket,aux);frame(body);
}
void enter(){char body[120];snprintf(body,sizeof(body),"R,%lu,%lu,%lu,3",(unsigned long)epoch,(unsigned long)++sequence,(unsigned long)millis());char line[130];snprintf(line,sizeof(line),"%s*%04X\n",body,crc16(body));fakeUsbInput=line;fakeUsbIndex=0;loop();fakeUsbInput=nullptr;assert(mode==3);drive();}
void advance(){
 fakeNow+=20;control(fakeNow);
#if ROVER_ROLE==2
 if(!auxApplied[0])assert(!duties[BOOM_PWM] && !levels[BOOM_DIR]);     // both wires LOW at rest
 if(!auxApplied[1])assert(!duties[BUCKET_PWM] && !levels[BUCKET_DIR]);
#endif
}
#if ROVER_ROLE==2
int bucket(){return levels[BUCKET_DIR]?duties[BUCKET_PWM]:-duties[BUCKET_PWM];}
#else
int bucket(){return 0;}
#endif
void zeros(){for(int p=0;p<64;p++)assert(duties[p]==0);}
int main(){
 setup();assert(outputsReady);zeros();assert(interrupts==(ENCODER_CAPTURE_ENABLED?4:0));
 for(int p=0;p<64;p++)if(touched[p]){
  bool allowed=p==IBUS_RX;for(uint8_t q:OUTPUT_PINS)allowed|=p==q;
  if(ENCODER_CAPTURE_ENABLED)for(uint8_t i=0;i<4;i++)allowed|=p==ENC_A[i] || p==ENC_B[i];
  assert(allowed); // catches wheel pins accidentally driven by excavator stop/setup
 }
 if(ENCODER_CAPTURE_ENABLED){
  for(uint8_t i=0;i<4;i++){levels[ENC_A[i]]=1;levels[ENC_B[i]]=1;countWheel(i);assert(ticks[i]==1);}
 }
 enter();
 if(DRIVE_ENABLED){
  assert(!EXCAVATION_ENABLED);
  drive(0,0,10,10,true);assert(!keyboardAuxArmed && !keyboardAux[0]);
  for(int i=0;i<45;i++){drive(255,255);advance();}
  for(int p:{FL_PWM,FR_PWM,RL_PWM,RR_PWM})assert(duties[p]==255);
  for(int p:{FL_DIR,FR_DIR,RL_DIR,RR_DIR})assert(levels[p]==LOW); // W
  drive(-255,-255);advance();zeros();
  for(int i=0;i<45;i++){drive(-255,-255);advance();}
  for(int p:{FL_PWM,FR_PWM,RL_PWM,RR_PWM})assert(duties[p]==255);
  for(int p:{FL_DIR,FR_DIR,RL_DIR,RR_DIR})assert(levels[p]==HIGH); // S
  // Hold every direction well past the ramp and reversal interval.
  for(int turn=-1;turn<=1;turn+=2){
   for(int i=0;i<150;i++){drive(turn*255,-turn*255);advance();arbitrate(fakeNow);}
   assert(mode==3 && fault==0);
   for(int p:{FL_PWM,FR_PWM,RL_PWM,RR_PWM})assert(duties[p]==255);
   assert(levels[FL_DIR]==(turn<0) && levels[RL_DIR]==(turn<0));
   assert(levels[FR_DIR]==(turn>0) && levels[RR_DIR]==(turn>0));
  }
  for(int i=0;i<60;i++){drive(200,200);advance();}
  for(int turn=0;turn<2;turn++){
   for(int n=0;n<60;n++){
    int old[4];for(int j=0;j<4;j++)old[j]=applied[j];
    drive(turn?60:200,turn?200:60);advance();
    for(int j=0;j<4;j++)assert(abs(applied[j]-old[j])<=8);
   }
   assert(abs(applied[0])==(turn?60:200));
   assert(abs(applied[2])==(turn?200:60));
  }
  drive();advance();zeros();
 }else if(!EXCAVATION_ENABLED){
  assert(!DRIVE_ENABLED);
  auto old=lastSeq;drive(10,10);assert(lastSeq==old);
  drive(0,0,255,255,true);assert(!keyboardAuxArmed);
  drive(0,0,0,0,true);assert(!keyboardAuxArmed);
  for(int i=0;i<25;i++){drive(0,0,255,255,true);advance();}
  zeros();
 }else{
  assert(EXCAVATION_ENABLED);
  auto old=lastSeq;drive(10,10);assert(lastSeq==old);
  drive(0,0,255,255,true);assert(!keyboardAuxArmed); // nonneutral arm rejected
  drive(0,0,0,0,true);assert(keyboardAuxArmed);
  for(int i=0;i<25;i++){drive(0,0,255,255,true);advance();}
  assert(duties[BOOM_PWM]==255 && bucket()==255*BUCKET_SIGN);
  drive(0,0,-255,-255,true);advance();zeros();
  for(int i=0;i<30;i++){drive(0,0,-255,-255,true);advance();}
  assert(duties[BOOM_PWM]==255 && bucket()==-255*BUCKET_SIGN);
  drive();advance();zeros();assert(!keyboardAuxArmed);
 }
 fakeNow+=301;arbitrate(fakeNow);assert(mode==0);zeros();
 telemetry(fakeNow);
 if(DRIVE_ENABLED)assert(strstr(tx,",1,0,0,0,0,5*")); // role, four stopped wheels, Cytron front marker
 char suffix[12];snprintf(suffix,sizeof(suffix),",%u,",CONTROLLER_ROLE);if(!DRIVE_ENABLED)assert(strstr(tx,suffix));
 // Decode an actual checksum-protected six-channel iBUS frame.
 fakeIbus[0]=0x20;fakeIbus[1]=0x40;
 uint16_t transmitted[14];for(int i=0;i<14;i++)transmitted[i]=1500;
 transmitted[0]=1600;transmitted[1]=1400;transmitted[2]=1550;transmitted[3]=1450;transmitted[4]=1000;transmitted[5]=2000;
 uint16_t checksum=0xffff;
 for(int i=0;i<14;i++){fakeIbus[2+2*i]=transmitted[i]&255;fakeIbus[3+2*i]=transmitted[i]>>8;}
 for(int i=0;i<30;i++)checksum-=fakeIbus[i];fakeIbus[30]=checksum&255;fakeIbus[31]=checksum>>8;
 fakeIbusPos=0;readReceiver();for(int i=0;i<6;i++)assert(channels[i]==transmitted[IBUS_CHANNELS[i]]);
 // Valid radio STOP takes priority, followed by neutral MANUAL entry.
 for(int i=0;i<6;i++){channels[i]=1500;channelSeen[i]=micros();}
 channels[2]=1000;channels[3]=2000;arbitrate(fakeNow);assert(mode==0);
 channels[2]=1500;arbitrate(fakeNow);assert(mode==1);
 if(DRIVE_ENABLED)channels[1]=2000;else channels[4]=channels[5]=2000;
 for(int i=0;i<40;i++){for(int j=0;j<6;j++)channelSeen[j]=micros();arbitrate(fakeNow);advance();}
 if(DRIVE_ENABLED)assert(duties[RL_PWM]==RADIO_MAX_PWM);
 else if(EXCAVATION_ENABLED)assert(abs(bucket())==255);
 else zeros();
 if(EXCAVATION_ENABLED){
  // Radio permits a full 3.3-second bucket movement with fresh frames.
  for(int i=0;i<170;i++){for(int j=0;j<6;j++)channelSeen[j]=micros();arbitrate(fakeNow);advance();}
  assert(duties[BOOM_PWM]==255 && abs(bucket())==255 && !auxBlocked[1]);
  for(int i=0;i<EXCAVATION_MAX_RUN_MS/20+1;i++){for(int j=0;j<6;j++)channelSeen[j]=micros();arbitrate(fakeNow);advance();}
  assert(auxBlocked[0] && auxBlocked[1]);zeros();
  channels[4]=channels[5]=1500;advance();assert(!auxBlocked[0] && !auxBlocked[1]);
 }
 channels[3]=1000;arbitrate(fakeNow);assert(mode==0);zeros();
 // All six channels must remain fresh; CH5 high waits for USB without fault4.
 for(int i=0;i<6;i++){channels[i]=1500;channelSeen[i]=micros();}
 channels[2]=1000;channels[3]=2000;arbitrate(fakeNow);assert(mode==0);
 channels[2]=2000;arbitrate(fakeNow);assert(mode==0 && fault==0);
 enter(); // USB keyboard is permitted with the live radio switches high.
 for(int i=0;i<6;i++)channelSeen[i]=micros();
 channels[2]=1000;arbitrate(fakeNow);assert(mode==0);zeros();
 channels[2]=1500;arbitrate(fakeNow);assert(mode==1);
 channelSeen[5]=micros()-RC_TIMEOUT_MS*1000-1;
 arbitrate(fakeNow);assert(mode==0 && fault==2);zeros();
 if(CONTROLLER_ROLE==2){
  // Motor noise breaks single readings: the gyro stays valid, and comes back while driving.
  wirePresent=true;connectImu();assert(imuValid);
  auto run=[](int ms){for(int i=0;i<ms;i++){fakeNow++;readWheelImu(fakeNow);}};
  mode=3;run(20);assert(imuValid && imuYawRateRadps>0);
  wireBroken=true;run(12);assert(imuValid);wireBroken=false;run(20);assert(imuValid && !imuMisses);
  wireBroken=true;run(100);assert(!imuValid);
  int before=wireSetups;wireBroken=false;run(250);assert(imuValid && wireSetups==before+1);
  mode=0;
 }
 return 0;
}
'''

@unittest.skipUnless(shutil.which('g++'),'g++ required')
class DualFirmwareTests(unittest.TestCase):
 def test_both_roles_pin_ownership_routing_and_stops(self):
  for role,sign,enc in ((1,1,False),(1,1,True),(2,1,False),(2,1,True),(2,-1,True)):
   with self.subTest(role=role,sign=sign,encoders=enc),tempfile.TemporaryDirectory() as tmp:
    folder=Path(tmp);(folder/'driver').mkdir();(folder/'Arduino.h').write_text(STUB)
    (folder/'Wire.h').write_text(WIRE)
    for name in ('esp_task_wdt.h','esp_arduino_version.h','driver/gpio.h','driver/uart.h'):
     (folder/name).write_text('#include <Arduino.h>\n')
    for name in ('Controller.h','DualConfig.h'):
     content=(ROOT/'esp32/dual_controller'/name).read_text().replace('BUCKET_SIGN=1;',f'BUCKET_SIGN={sign};')
     content=content.replace('ENCODERS_ENABLED=true',f'ENCODERS_ENABLED={str(enc).lower()}')
     if not enc:content=content.replace('MANUAL_ONLY=false','MANUAL_ONLY=true')
     (folder/name).write_text(content)
    (folder/'test.cpp').write_text(f'#define ROVER_ROLE {role}\n'+HARNESS)
    result=subprocess.run(['g++','-std=c++17','-I',tmp,str(folder/'test.cpp'),'-o',str(folder/'check')],capture_output=True,text=True)
    self.assertEqual(result.returncode,0,result.stderr)
    result=subprocess.run([str(folder/'check')],capture_output=True,text=True)
    self.assertEqual(result.returncode,0,result.stderr)
