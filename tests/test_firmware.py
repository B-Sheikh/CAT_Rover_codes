"""Execute the real sketch with GPIO/UART/time fakes; no physical motor access."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
STUB = r'''
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <cmath>
#include <cassert>
#define ESP_ARDUINO_VERSION_MAJOR 3
#define CONFIG_IDF_TARGET_ESP32S3 1
#define ARDUINO_ISR_ATTR
#define PI 3.14159265358979323846
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define CHANGE 2
#define min(a,b) ((a)<(b)?(a):(b))
#define max(a,b) ((a)>(b)?(a):(b))
#define constrain(x,a,b) ((x)<(a)?(a):((x)>(b)?(b):(x)))
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL_ISR(x)
#define portEXIT_CRITICAL_ISR(x)
#define portENTER_CRITICAL(x)
#define portEXIT_CRITICAL(x)
uint32_t fakeNow=1000;
int fakeMcpForce=0, fakeMcpCompare=0;bool fakeMcpFailCompare=false;
int levels[64]={}, duties[64]={}, zeroWrites[64]={}, lowWrites[64]={};bool attached[64]={};int interrupts=0;
uint32_t millis(){return fakeNow;}
uint32_t micros(){return fakeNow*1000;}
void delay(int n){fakeNow+=n;}
void digitalWrite(int p,int v){if(p==38 && levels[p]!=v)assert(duties[47]==0 && fakeMcpForce==0);levels[p]=v;if(!v)lowWrites[p]++;}
void pinMode(int,int){}
void attachInterrupt(int,void(*)(),int){interrupts++;}
bool ledcAttach(int p,int,int){int n=0;for(bool v:attached)if(v)n++;if(n>=8)return false;attached[p]=true;return true;}
uint32_t ledcRead(int p){return attached[p]?(duties[p]==255?256:duties[p]):0;}
bool ledcDetach(int p){attached[p]=false;duties[p]=0;return true;}
bool ledcWrite(int p,int v){duties[p]=v;if(!v)zeroWrites[p]++;return attached[p];}
using gpio_num_t=int;
int gpio_get_level(int p){return levels[p];}
struct FakeSerial {void begin(int){} int available(){return 0;}int read(){return 0;}
int availableForWrite(){return 200;}size_t write(const uint8_t*,size_t n){return n;}} Serial;
using esp_err_t=int;
#define ESP_OK 0
#define ESP_ERR_INVALID_STATE 1
struct esp_task_wdt_config_t {int timeout_ms,idle_core_mask;bool trigger_panic;};
int esp_task_wdt_init(esp_task_wdt_config_t*){return 0;}
int esp_task_wdt_reconfigure(esp_task_wdt_config_t*){return 0;}
int esp_task_wdt_add(void*){return 0;}
void esp_task_wdt_reset(){}
#define UART_NUM_2 2
#define UART_DATA_8_BITS 8
#define UART_PARITY_DISABLE 0
#define UART_STOP_BITS_1 1
#define UART_HW_FLOWCTRL_DISABLE 0
#define UART_SCLK_DEFAULT 0
#define UART_PIN_NO_CHANGE -1
struct uart_config_t {int baud_rate,data_bits,parity,stop_bits,flow_ctrl,source_clk;};
int uart_param_config(int,uart_config_t*){return 0;}
int uart_set_pin(int,int,int,int,int){return 0;}
int uart_driver_install(int,int,int,int,void*,int){return 0;}
int uart_read_bytes(int,uint8_t*,int,int){return 0;}
float stick(uint16_t);
void stopMotors();
void stopImplements();
'''
STUB += r'''
using mcpwm_timer_handle_t=int*;using mcpwm_oper_handle_t=int*;
using mcpwm_cmpr_handle_t=int*;using mcpwm_gen_handle_t=int*;
int fakeMcpHandle=1;
#define MCPWM_TIMER_CLK_SRC_DEFAULT 0
#define MCPWM_TIMER_COUNT_MODE_UP 0
#define MCPWM_TIMER_DIRECTION_UP 0
#define MCPWM_TIMER_EVENT_EMPTY 0
#define MCPWM_GEN_ACTION_HIGH 1
#define MCPWM_GEN_ACTION_LOW 0
#define MCPWM_TIMER_START_NO_STOP 0
struct mcpwm_timer_config_t{int group_id,clk_src,resolution_hz,period_ticks,count_mode;};
struct mcpwm_operator_config_t{int group_id;};
struct mcpwm_comparator_config_t{struct{bool update_cmp_on_tez;}flags;};
struct mcpwm_generator_config_t{int gen_gpio_num;};
struct mcpwm_gen_timer_event_action_t{int direction,event,action;};
struct mcpwm_gen_compare_event_action_t{int direction;int* comparator;int action;};
int mcpwm_new_timer(mcpwm_timer_config_t* c,int** h){assert(c->period_ticks==1000 && c->resolution_hz==1000000);*h=&fakeMcpHandle;return 0;}
int mcpwm_new_operator(mcpwm_operator_config_t*,int** h){*h=&fakeMcpHandle;return 0;}
int mcpwm_operator_connect_timer(int*,int*){return 0;}
int mcpwm_new_comparator(int*,mcpwm_comparator_config_t*,int** h){*h=&fakeMcpHandle;return 0;}
int mcpwm_new_generator(int*,mcpwm_generator_config_t* c,int** h){assert(c->gen_gpio_num==48);*h=&fakeMcpHandle;return 0;}
int mcpwm_generator_set_force_level(int*,int level,bool){fakeMcpForce=level;return 0;}
int mcpwm_comparator_set_compare_value(int*,int value){if(fakeMcpFailCompare){fakeMcpFailCompare=false;return 1;}fakeMcpCompare=value;return 0;}
int mcpwm_generator_set_action_on_timer_event(int*,mcpwm_gen_timer_event_action_t){return 0;}
int mcpwm_generator_set_action_on_compare_event(int*,mcpwm_gen_compare_event_action_t){return 0;}
int mcpwm_timer_enable(int*){return 0;}
int mcpwm_timer_start_stop(int*,int){return 0;}
'''
HARNESS = r'''
#include "rover_controller.ino"
void frame(const char* body){char line[120];snprintf(line,sizeof(line),"%s*%04X",body,crc16(body));handleLine(line);}
void request(unsigned value){char body[100];snprintf(body,sizeof(body),"R,%lu,100,%lu,%u",(unsigned long)epoch,(unsigned long)millis(),value);frame(body);arbitrate(millis());}
void drive(int l,int r,uint32_t seq=1){char body[100];snprintf(body,sizeof(body),"K,%lu,%lu,%lu,%d,%d",(unsigned long)epoch,(unsigned long)seq,(unsigned long)millis(),l,r);frame(body);}
void auxdrive(int left,int right,int boom,int bucket,int arm,uint32_t seq){
 char body[120];snprintf(body,sizeof(body),"K,%lu,%lu,%lu,%d,%d,%d,%d,%d",(unsigned long)epoch,(unsigned long)seq,(unsigned long)millis(),left,right,boom,bucket,arm);frame(body);
}
void stopped(){assert(levels[FL_REN]==0 && levels[FL_LEN]==0 && levels[FR_REN]==0 && levels[FR_LEN]==0);assert(duties[RL_PWM]==0 && duties[RR_PWM]==0);assert(duties[BOOM_PWM]==0 && duties[BUCKET_PWM]==0 && fakeMcpForce==0);}
void advance(){fakeNow+=20;control(fakeNow);
 if(EXCAVATION_ENABLED){int d=(duties[BUCKET_PWM]*BUCKET2_PWM_PERCENT+50)/100;
   if(!d)assert(fakeMcpForce==0);
   else if(d==255)assert(fakeMcpForce==1);
   else assert(fakeMcpForce==-1 && fakeMcpCompare==(d*1000+127)/255);
 }
}
void assertSideDrive(int left,int right){
 assert(duties[FL_RPWM]-duties[FL_LPWM]==left);
 assert(duties[FR_RPWM]-duties[FR_LPWM]==right);
 assert(duties[RL_PWM]*(levels[RL_DIR]?1:-1)==left);
 assert(duties[RR_PWM]*(levels[RR_DIR]?1:-1)==right);
}
int main(){
 setup();assert(outputsReady);stopped();assert(interrupts==0);
 assert(!attached[BOOM_DIR] && !attached[BUCKET_DIR]);if(EXCAVATION_ENABLED)assert(attached[BOOM_PWM] && attached[BUCKET_PWM]);
 const int forwardFL=MANUAL_FORWARD_SIGN>0?FL_RPWM:FL_LPWM;
 const int forwardFR=MANUAL_FORWARD_SIGN>0?FR_RPWM:FR_LPWM;
 const int reverseFL=MANUAL_FORWARD_SIGN>0?FL_LPWM:FL_RPWM;
 const int reverseFR=MANUAL_FORWARD_SIGN>0?FR_LPWM:FR_RPWM;
 // All implemented pins must leave USB, flash, PSRAM and UART0 untouched.
 assert(!attached[19] && !attached[20] && !attached[35] && !attached[43]);
 if(!HARDWARE_CONFIRMED){request(3);assert(mode==0 && (fault&4));stopped();return 0;}
 // Radio absent: explicit USB arm works, but first command must be neutral.
 request(3);assert(mode==3);drive(64,64);assert(!haveCommand);advance();stopped();
 drive(0,0);assert(haveCommand);drive(64,64,2);advance();assert(duties[forwardFL]>0 && duties[RR_PWM]>0);
 // Duplicates, stale epochs, out-of-range PWM and AUTO frames cannot refresh drive.
 drive(-64,-64,2);assert(target[0]==64*MANUAL_FORWARD_SIGN);
 drive(256,0,3);assert(target[0]==64*MANUAL_FORWARD_SIGN && lastSeq==2);
 char body[100];snprintf(body,sizeof(body),"K,%lu,3,%lu,0,0",(unsigned long)(epoch-1),(unsigned long)millis());frame(body);assert(target[0]==64*MANUAL_FORWARD_SIGN);
 snprintf(body,sizeof(body),"C,%lu,3,%lu,0,0",(unsigned long)epoch,(unsigned long)millis());frame(body);assert(target[0]==64*MANUAL_FORWARD_SIGN);
 snprintf(body,sizeof(body),"K,%lu,3,%lu,0,0",(unsigned long)epoch,(unsigned long)(millis()-251));frame(body);assert(target[0]==64*MANUAL_FORWARD_SIGN);
 // Release stops every wheel and disables all front enable lines.
 drive(0,0,3);advance();stopped();
 // Reversal inserts a real zero interval, then ramps the new direction.
 drive(64,64,4);advance();drive(-64,-64,5);advance();stopped();
 for(int i=0;i<7;i++){drive(-64,-64,6+i);advance();}
 assert(duties[reverseFL]>0 && duties[forwardFL]==0);
 // Accepted commands stop after 300ms and stale nonzero frames cannot re-arm.
 fakeNow+=301;arbitrate(fakeNow);assert(mode==0);stopped();drive(64,64,20);advance();stopped();
 request(3);assert(mode==3);assert(!haveCommand);drive(0,0);drive(64,64,2);advance();
 // Physical receiver STOP/disarm always terminates keyboard mode.
 for(int i=0;i<6;i++){channelSeen[i]=micros();channels[i]=1500;}
 channels[2]=1000;channels[3]=2000;arbitrate(fakeNow);assert(mode==0);stopped();
 // Radio manual still works after the normal STOP + neutral handshake.
 arbitrate(fakeNow);channels[2]=1500;arbitrate(fakeNow);assert(mode==1);
 channels[1]=1800;for(int i=0;i<7;i++)advance();assert(duties[forwardFL]>0);
 // A missing radio cannot leave radio MANUAL running.
 fakeNow+=121;arbitrate(fakeNow);assert(mode==0);stopped();
 // AUTO remains locked out without feedback/calibration.
 for(int i=0;i<6;i++){channelSeen[i]=micros();channels[i]=1500;}
 channels[2]=1000;channels[3]=2000;arbitrate(fakeNow);
 channels[2]=2000;dashboardRequest=2;arbitrate(fakeNow);assert(mode==0 && (fault&4));stopped();
 if(EXCAVATION_ENABLED){
   channels[2]=1500;arbitrate(fakeNow);assert(mode==1);
   channels[4]=2000;channels[5]=2000;advance();advance();assert(duties[BOOM_PWM]>0 && duties[BUCKET_PWM]>0 && levels[BUCKET_DIR]==LOW);
   // A continuous command latches at two seconds; neutral is required to recover.
   fakeNow+=2001;lastControl=fakeNow-20;control(fakeNow);assert(auxBlocked[0] && auxBlocked[1]);stopped();
   advance();assert(duties[BOOM_PWM]==0);
   channels[4]=channels[5]=1500;advance();assert(!auxBlocked[0] && !auxBlocked[1]);
   channels[4]=channels[5]=1000;advance();assert(duties[BOOM_PWM]==0); // reversal pause
   for(int i=0;i<7;i++)advance();assert(duties[BOOM_PWM]>0 && duties[BUCKET_PWM]>0 && levels[BUCKET_DIR]==HIGH && attached[BUCKET_PWM] && !attached[BUCKET_DIR]);
   changeMode(0);stopped();
 }
 // Full-scale PWM must make it through parsing, slew/reversal limiting and all four drivers.
 for(int i=0;i<6;i++)channelSeen[i]=0;
 request(3);assert(mode==3);drive(0,0);
 for(int i=0;i<45;i++){drive(255,255,2+i);advance();}
 assert(duties[forwardFL]==255 && duties[forwardFR]==255 && duties[RL_PWM]==255 && duties[RR_PWM]==255);
 for(int i=0;i<45;i++){drive(-255,-255,47+i);advance();}
 assert(duties[reverseFL]==255 && duties[reverseFR]==255 && duties[RL_PWM]==255 && duties[RR_PWM]==255);
 assert(levels[RL_DIR]==(MANUAL_FORWARD_SIGN<0) && levels[RR_DIR]==(MANUAL_FORWARD_SIGN<0));
 // Steady wheel updates must not pulse active PWM or front enables off.
 int pwmBefore[4]={zeroWrites[FL_RPWM],zeroWrites[RL_PWM],zeroWrites[FR_RPWM],zeroWrites[RR_PWM]};
 rawMotor(0,255);rawMotor(1,255);rawMotor(2,255);rawMotor(3,255);
 int frontLow=lowWrites[FL_REN]+lowWrites[FL_LEN]+lowWrites[FR_REN]+lowWrites[FR_LEN];
 for(int i=0;i<4;i++)rawMotor(i,255);
 assert(lowWrites[FL_REN]+lowWrites[FL_LEN]+lowWrites[FR_REN]+lowWrites[FR_LEN]==frontLow);
 assert(zeroWrites[FL_RPWM]==pwmBefore[0] && zeroWrites[RL_PWM]<=pwmBefore[1]+1 && zeroWrites[FR_RPWM]==pwmBefore[2] && zeroWrites[RR_PWM]<=pwmBefore[3]+1);
 // Correct observed pivots: A now uses the old D output, D the old A output.
 for(int i=0;i<45;i++){drive(-255,255,92+i);advance();}
 assertSideDrive(255,-255);
 for(int i=0;i<45;i++){drive(255,-255,137+i);advance();}
 assertSideDrive(-255,255);
 // W+A and W+D retain the corrected forward direction with opposite yaw.
 for(int i=0;i<45;i++){drive(0,255,182+i);advance();}
 assertSideDrive(0,-255);
 for(int i=0;i<45;i++){drive(255,0,227+i);advance();}
 assertSideDrive(-255,0);
 drive(0,0,272);advance();stopped();
 // Full radio throttle reaches the same limit, and disarm still stops it.
 changeMode(0);dashboardRequest=2;
 for(int i=0;i<6;i++){channelSeen[i]=micros();channels[i]=1500;}
 channels[2]=1000;channels[3]=2000;arbitrate(fakeNow);
 channels[2]=1500;arbitrate(fakeNow);assert(mode==1);channels[1]=2000;
 for(int i=0;i<45;i++){for(int j=0;j<6;j++)channelSeen[j]=micros();arbitrate(fakeNow);advance();}
 assert(duties[forwardFL]==255 && duties[forwardFR]==255 && duties[RL_PWM]==255 && duties[RR_PWM]==255);
 // Radio right/left steering must agree with the corrected keyboard directions.
 channels[1]=1500;channels[0]=2000;
 for(int i=0;i<45;i++){for(int j=0;j<6;j++)channelSeen[j]=micros();arbitrate(fakeNow);advance();}
 assertSideDrive(-255,255);
 channels[0]=1000;
 for(int i=0;i<45;i++){for(int j=0;j<6;j++)channelSeen[j]=micros();arbitrate(fakeNow);advance();}
 assertSideDrive(255,-255);
 channels[3]=1000;arbitrate(fakeNow);stopped();
 // Keyboard excavator: separate neutral arm, limits, reversal, legacy disarm and USB loss.
 for(int i=0;i<6;i++)channelSeen[i]=0;
 request(3);drive(0,0);
 auxdrive(0,0,32,70,1,2);assert(!keyboardAuxArmed);stopped();
 if(EXCAVATION_ENABLED){
   auxdrive(0,0,0,0,1,2);assert(keyboardAuxArmed);advance();
   auxdrive(0,0,256,70,1,3);assert(lastSeq==2);
   auxdrive(0,0,0,256,1,3);assert(lastSeq==2);
   auxdrive(0,0,32,70,0,3);assert(lastSeq==2);
   for(int i=0;i<20;i++){auxdrive(64,64,32,70,1,3+i);advance();}
   assert(duties[BOOM_PWM]>0 && levels[BOOM_DIR]==1 && duties[BOOM_PWM]==32 && duties[BUCKET_PWM]==70 && levels[BUCKET_DIR]==LOW);
   assertSideDrive(-64,-64);
   // Firmware feedback announces enabled/armed state to the Pi.
   txLen=txPos=0;lastTelemetry=0;telemetry(fakeNow);assert(strstr(tx,",1,1,0,32,70*")!=nullptr);
   for(int i=0;i<110;i++){auxdrive(64,64,32,70,1,23+i);advance();}
   // Holding fresh USB commands continues beyond the radio's two-second cap.
   assert(!auxBlocked[0] && !auxBlocked[1]);assert(duties[BOOM_PWM]==32 && duties[BUCKET_PWM]==70);
   assertSideDrive(-64,-64); // implement limits do not disable the wheels
   auxdrive(0,0,-32,-70,1,133);advance();assert(duties[BOOM_PWM]==0 && duties[BUCKET_PWM]==0);
   auxdrive(0,0,0,0,1,134);advance();assert(!auxBlocked[0] && !auxBlocked[1]);
   auxdrive(0,0,-32,-70,1,135);advance();assert(duties[BOOM_PWM]==0 && duties[BUCKET_PWM]==0);
   for(int i=0;i<20;i++){auxdrive(0,0,-32,-70,1,136+i);advance();}
   assert(duties[BOOM_PWM]>0 && levels[BOOM_DIR]==0 && duties[BOOM_PWM]==32 && duties[BUCKET_PWM]==70 && levels[BUCKET_DIR]==HIGH);
   // Legacy wheel-only zero requests immediately disarm/inhibit both implements.
   drive(0,0,156);assert(!keyboardAuxArmed);stopped();
   auxdrive(0,0,0,0,1,157);advance();
   // Full effort reaches both drivers; release and reversal protections still apply.
   // Six reversal-pause ticks followed by sixteen ramp ticks reach full PWM.
   for(int i=0;i<22;i++){auxdrive(0,0,255,255,1,158+i);advance();}
   assert(duties[BOOM_PWM]==255 && levels[BOOM_DIR]==1 && duties[BUCKET_PWM]==255 && levels[BUCKET_DIR]==LOW);
   int boomZeros=zeroWrites[BOOM_PWM],bucketZeros=zeroWrites[BUCKET_PWM];
   for(int i=22;i<45;i++){auxdrive(0,0,255,255,1,158+i);advance();}
   assert(zeroWrites[BOOM_PWM]==boomZeros && zeroWrites[BUCKET_PWM]==bucketZeros);
   txLen=txPos=0;lastTelemetry=0;telemetry(fakeNow);assert(strstr(tx,",1,1,0,255,255*")!=nullptr);
   auxdrive(0,0,-255,-255,1,203);advance();assert(duties[BOOM_PWM]==0 && duties[BUCKET_PWM]==0);
   for(int i=0;i<45;i++){auxdrive(0,0,-255,-255,1,204+i);advance();}
   assert(duties[BOOM_PWM]==255 && levels[BOOM_DIR]==0 && duties[BUCKET_PWM]==255 && levels[BUCKET_DIR]==HIGH);
   txLen=txPos=0;lastTelemetry=0;telemetry(fakeNow);assert(strstr(tx,",1,1,0,-255,-255*")!=nullptr);
   fakeNow+=301;arbitrate(fakeNow);assert(mode==0 && !keyboardAuxArmed);stopped();
   auxdrive(0,0,255,255,1,250);assert(!keyboardAuxArmed);stopped();
   // A PWM peripheral failure inhibits every output, including the paired actuator.
   mode=3;keyboardAuxArmed=true;haveCommand=true;keyboardAux[1]=70;
   auxSign[1]=0;auxReverse[1]=0;fakeMcpFailCompare=true;
   implements(fakeNow);assert(!outputsReady);stopped();
 } else {auxdrive(0,0,0,0,1,2);assert(!keyboardAuxArmed);stopped();}
 return 0;
}
'''


@unittest.skipUnless(shutil.which('g++'), 'g++ required for firmware host checks')
class FirmwareTests(unittest.TestCase):
    def test_real_firmware_interlocks(self):
        for commissioned, aux, scale in ((False, False, 50), (True, False, 50), (True, True, 50), (True, True, 100)):
            with self.subTest(commissioned=commissioned, excavation=aux, second_percent=scale), tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp)
                (folder / 'driver').mkdir()
                (folder / 'Arduino.h').write_text(STUB)
                for name in ('esp_task_wdt.h', 'esp_arduino_version.h', 'driver/gpio.h', 'driver/uart.h', 'driver/mcpwm_prelude.h'):
                    (folder / name).write_text('#include <Arduino.h>\n')
                sketch = ROOT / 'esp32/rover_controller'
                shutil.copy(sketch / 'rover_controller.ino', folder)
                header = (sketch / 'HardwareConfig.h').read_text()
                header = header.replace('BUCKET2_PWM_PERCENT=100', f'BUCKET2_PWM_PERCENT={scale}')
                header = header.replace('HARDWARE_CONFIRMED=true', 'HARDWARE_CONFIRMED=false')
                header = header.replace('EXCAVATION_ENABLED=true', 'EXCAVATION_ENABLED=false')
                if commissioned:
                    header = header.replace('HARDWARE_CONFIRMED=false', 'HARDWARE_CONFIRMED=true')
                if aux:
                    header = header.replace('EXCAVATION_ENABLED=false', 'EXCAVATION_ENABLED=true')
                (folder / 'HardwareConfig.h').write_text(header)
                (folder / 'test.cpp').write_text(HARNESS)
                result = subprocess.run(['g++', '-std=c++17', '-I', tmp, str(folder / 'test.cpp'),
                                         '-o', str(folder / 'check')], capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                result = subprocess.run([str(folder / 'check')], capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
