"""Compile and execute both real classic ESP32 roles; no physical hardware."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from test_firmware import STUB

ROOT=Path(__file__).resolve().parents[1]
STUB=STUB.replace('#define CONFIG_IDF_TARGET_ESP32S3 1','#define CONFIG_IDF_TARGET_ESP32 1')
# Track pin ownership and enforce zero PWM before either bucket DIR changes.
STUB=STUB.replace('int levels[64]={}', 'bool touched[64]={};int levels[64]={}')
a=STUB.index('void digitalWrite(');b=STUB.index('void attachInterrupt',a)
STUB=STUB[:a]+'''void digitalWrite(int p,int v){touched[p]=true;
 if((p==26 || p==32) && levels[p]!=v && attached[25])assert(duties[25]==0 && duties[27]==0);
 levels[p]=v;if(!v)lowWrites[p]++;}
void pinMode(int p,int){touched[p]=true;}
'''+STUB[b:]
# Advance time while the final command byte arrives, reproducing UART processing
# crossing a millisecond boundary before watchdog arbitration.
STUB=STUB.replace('struct FakeSerial {', 'const char* fakeUsbInput=nullptr;int fakeUsbIndex=0;\nstruct FakeSerial {')
STUB=STUB.replace('int available(){return 0;}int read(){return 0;}',
 'int available(){return fakeUsbInput && fakeUsbInput[fakeUsbIndex];}int read(){char c=fakeUsbInput[fakeUsbIndex++];if(c==10)fakeNow++;return c;}')
HARNESS=r'''
#include "Controller.h"
void frame(const char* body){char line[120];snprintf(line,sizeof(line),"%s*%04X",body,crc16(body));handleLine(line);}
uint32_t sequence=0;
void drive(int l=0,int r=0,int boom=0,int bucket=0,bool aux=false){
 char body[120];snprintf(body,sizeof(body),"K,%lu,%lu,%lu,%d,%d,%d,%d,%d",
 (unsigned long)epoch,(unsigned long)++sequence,(unsigned long)millis(),l,r,boom,bucket,aux);frame(body);
}
void enter(){char body[120];snprintf(body,sizeof(body),"R,%lu,%lu,%lu,3",(unsigned long)epoch,(unsigned long)++sequence,(unsigned long)millis());char line[130];snprintf(line,sizeof(line),"%s*%04X\n",body,crc16(body));fakeUsbInput=line;fakeUsbIndex=0;loop();fakeUsbInput=nullptr;assert(mode==3);drive();}
void advance(){fakeNow+=20;control(fakeNow);}
void zeros(){for(int p=0;p<64;p++)assert(duties[p]==0);}
int main(){
 setup();assert(outputsReady);zeros();assert(interrupts==(ENCODERS_ENABLED?4:0));
 for(int p=0;p<64;p++)if(touched[p]){
  bool allowed=p==IBUS_RX;for(uint8_t q:OUTPUT_PINS)allowed|=p==q;
  if(ENCODERS_ENABLED)for(uint8_t i=0;i<4;i++)allowed|=p==ENC_A[i] || p==ENC_B[i];
  assert(allowed); // catches wheel pins accidentally driven by excavator stop/setup
 }
 if(ENCODERS_ENABLED){
  for(uint8_t i=0;i<4;i++){levels[ENC_A[i]]=1;levels[ENC_B[i]]=1;countWheel(i);assert(ticks[i]==1);}
 }
 enter();
 if(DRIVE_ENABLED){
  assert(!EXCAVATION_ENABLED && FL_REN==FL_LEN && FR_REN==FR_LEN);
  drive(0,0,10,10,true);assert(!keyboardAuxArmed && !keyboardAux[0]);
  for(int i=0;i<45;i++){drive(255,255);advance();}
  assert(duties[FL_LPWM]==255 && duties[FR_LPWM]==255 && duties[RL_PWM]==255 && duties[RR_PWM]==255);
  assert(levels[FL_REN] && levels[FR_REN]);
  drive(-255,-255);advance();zeros();
  for(int i=0;i<45;i++){drive(-255,-255);advance();}
  assert(duties[FL_RPWM]==255 && duties[FR_RPWM]==255);
  // Hold every direction well past the ramp and reversal interval.
  for(int turn=-1;turn<=1;turn+=2){
   for(int i=0;i<150;i++){drive(turn*255,-turn*255);advance();arbitrate(fakeNow);}
   assert(mode==3 && fault==0);
   assert(duties[FL_RPWM]==(turn<0?255:0));
   assert(duties[FL_LPWM]==(turn<0?0:255));
   assert(duties[FR_RPWM]==(turn>0?255:0));
   assert(duties[FR_LPWM]==(turn>0?0:255));
   assert(levels[FL_REN] && levels[FR_REN]);
  }
 }else{
  assert(EXCAVATION_ENABLED);
  auto old=lastSeq;drive(10,10);assert(lastSeq==old);
  drive(0,0,255,255,true);assert(!keyboardAuxArmed); // nonneutral arm rejected
  drive(0,0,0,0,true);assert(keyboardAuxArmed);
  for(int i=0;i<25;i++){drive(0,0,255,255,true);advance();}
  assert(duties[BOOM_PWM]==255 && duties[BUCKET_PWM]==255 && duties[BUCKET2_PWM]==255);
  assert(levels[BUCKET_DIR]==LOW && levels[BUCKET2_DIR]==(BUCKET2_SIGN<0));
  drive(0,0,-255,-255,true);advance();zeros();
  for(int i=0;i<30;i++){drive(0,0,-255,-255,true);advance();}
  assert(duties[BOOM_PWM]==255 && duties[BUCKET2_PWM]==255);
  assert(levels[BUCKET_DIR]==HIGH && levels[BUCKET2_DIR]==(BUCKET2_SIGN>0));
  drive();advance();zeros();assert(!keyboardAuxArmed);
 }
 fakeNow+=301;arbitrate(fakeNow);assert(mode==0);zeros();
 telemetry(fakeNow);char suffix[12];snprintf(suffix,sizeof(suffix),",%u*",CONTROLLER_ROLE);if(!DRIVE_ENABLED)assert(strstr(tx,suffix));
 // Valid radio STOP takes priority, followed by neutral MANUAL entry.
 for(int i=0;i<6;i++){channels[i]=1500;channelSeen[i]=micros();}
 channels[2]=1000;channels[3]=2000;arbitrate(fakeNow);assert(mode==0);
 channels[2]=1500;arbitrate(fakeNow);assert(mode==1);
 if(DRIVE_ENABLED)channels[1]=2000;else channels[4]=channels[5]=2000;
 for(int i=0;i<40;i++){for(int j=0;j<6;j++)channelSeen[j]=micros();arbitrate(fakeNow);advance();}
 if(DRIVE_ENABLED)assert(duties[RL_PWM]==255);else assert(duties[BUCKET2_PWM]==255);
 if(EXCAVATION_ENABLED){fakeNow+=2001;control(fakeNow);zeros();channels[4]=channels[5]=1500;advance();}
 channels[3]=1000;arbitrate(fakeNow);assert(mode==0);zeros();
 return 0;
}
'''

@unittest.skipUnless(shutil.which('g++'),'g++ required')
class DualFirmwareTests(unittest.TestCase):
 def test_both_roles_pin_ownership_routing_and_stops(self):
  for role,sign,enc in ((1,1,False),(1,1,True),(2,1,False),(2,-1,False)):
   with self.subTest(role=role,sign=sign,encoders=enc),tempfile.TemporaryDirectory() as tmp:
    folder=Path(tmp);(folder/'driver').mkdir();(folder/'Arduino.h').write_text(STUB)
    for name in ('esp_task_wdt.h','esp_arduino_version.h','driver/gpio.h','driver/uart.h'):
     (folder/name).write_text('#include <Arduino.h>\n')
    for name in ('Controller.h','DualConfig.h'):
     content=(ROOT/'esp32/dual_controller'/name).read_text().replace('BUCKET2_SIGN=1;',f'BUCKET2_SIGN={sign};')
     if enc:content=content.replace('ENCODERS_ENABLED=false','ENCODERS_ENABLED=true')
     (folder/name).write_text(content)
    (folder/'test.cpp').write_text(f'#define ROVER_ROLE {role}\n'+HARNESS)
    result=subprocess.run(['g++','-std=c++17','-I',tmp,str(folder/'test.cpp'),'-o',str(folder/'check')],capture_output=True,text=True)
    self.assertEqual(result.returncode,0,result.stderr)
    result=subprocess.run([str(folder/'check')],capture_output=True,text=True)
    self.assertEqual(result.returncode,0,result.stderr)
