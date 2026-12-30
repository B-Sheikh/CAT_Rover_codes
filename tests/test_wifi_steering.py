"""Runs the Wi-Fi steering sketch's real code against simulated pins."""
from pathlib import Path
import subprocess
import tempfile
import unittest

SKETCH = Path(__file__).resolve().parents[1] / 'esp32/wifi_steering_test/wifi_steering_test.ino'
STUB = r'''
#pragma once
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <functional>
#include <algorithm>
using std::min;using std::max;
#define PROGMEM
#define HIGH 1
#define LOW 0
#define OUTPUT 3
#define constrain(x,a,b) ((x)<(a)?(a):(x)>(b)?(b):(x))
struct String:std::string{String(){}String(const char*s):std::string(s){}String(const std::string&s):std::string(s){}
 String(int v):std::string(std::to_string(v)){}String(uint32_t v):std::string(std::to_string(v)){}String(uint8_t v):std::string(std::to_string(v)){}};
inline String operator+(const String&a,const String&b){return String(static_cast<const std::string&>(a)+static_cast<const std::string&>(b));}
inline String operator+(const String&a,const char*b){return a+String(b);}
inline String operator+(const char*a,const String&b){return String(a)+b;}
extern uint32_t now;extern std::map<int,int> level,duty;extern std::map<int,bool> attached;
inline uint32_t millis(){return now;}inline void delay(int){}inline uint32_t esp_random(){return 77;}
inline int digitalRead(int p){return level[p];}
inline void pinMode(int,int){}
inline void digitalWrite(int p,int v){assert(!attached[p]);
 // Real drivers must see zero power whenever a direction line changes.
 static const int pairs[4][2]={{13,14},{18,19},{26,27},{21,22}};
 if(level[p]!=v)for(auto&q:pairs)for(int k:{0,1})if(q[k]==p&&attached[q[1-k]])assert(duty[q[1-k]]==0);
 level[p]=v;}
inline bool ledcAttach(int p,int,int){attached[p]=true;duty[p]=0;return true;}
inline bool ledcDetach(int p){attached[p]=false;duty[p]=0;level[p]=0;return true;}
inline bool ledcWrite(int p,int v){assert(attached[p]&&v>=0&&v<=255);duty[p]=v;return true;}
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x)
#define portEXIT_CRITICAL(x)
#define pdMS_TO_TICKS(x) x
inline void vTaskDelay(int){}
inline void xTaskCreatePinnedToCore(void(*)(void*),const char*,int,void*,int,void*,int){}
struct SerialT{void begin(int){}void printf(const char*,...){}};extern SerialT Serial;
'''
WIFI = r'''#pragma once
#include "Arduino.h"
#define WIFI_AP 1
struct IP{String toString(){return "";}};
struct WiFiT{void mode(int){}void setSleep(bool){}bool softAP(const char*,const char*p,int,int,int){return std::string(p).size()>=8;}IP softAPIP(){return {};}};extern WiFiT WiFi;'''
SERVER = r'''#pragma once
#include "Arduino.h"
#define HTTP_GET 1
#define HTTP_POST 2
struct WebServer{std::map<std::string,std::string> args;int code=0;std::string body;WebServer(int){}
 void sendHeader(const char*,const char*){}void send(int c,const char*,const String&b){code=c;body=b;}
 void send_P(int c,const char*,const char*b){code=c;body=b;}String arg(const char*n){return args[n];}
 void on(const char*,int,std::function<void()>){}void begin(){}void handleClient(){}};'''
TEST = r'''
uint32_t now=1000;std::map<int,int> level,duty;std::map<int,bool> attached;SerialT Serial;WiFiT WiFi;
int seq_=0;std::string tok;
void run(int ms){for(int i=0;i<ms;i+=20){now+=20;motorStep(now);}}
int send(const char*w,std::string t=""){server.args={{"token",t.empty()?tok:t},{"seq",std::to_string(++seq_)},{"w",w}};handleDrive();return server.code;}
void hold(const char*w,int ms){for(int i=0;i<ms;i+=100){assert(send(w)==200);run(100);}}
void arm(){handleArm();assert(server.code==200);tok=server.body.substr(9,server.body.size()-10);seq_=0;}
void quiet(){for(int p:{13,18,26,21,14,19,27,22})assert(duty[p]==0&&level[p]==0);}
int config(const char*i,const char*s){server.args={{"invert",i},{"swap",s}};handleConfig();return server.code;}
int main(){
 setup();quiet();
 assert(send("100,100,100,100","1")==409);run(100);quiet();                    // not armed
 arm();handleArm();assert(server.code==409);                                   // one driver only
 hold("140,140,140,140",600);for(int p:{13,18,26,21})assert(duty[p]==140);for(int p:{14,19,27,22})assert(level[p]==0);
 assert(send("9,9,9,9","5")==409);
 hold("0,0,140,140",300);assert(!duty[13]&&!duty[18]&&duty[26]==140&&duty[21]==140);  // swing left
 assert(send("0,0,-140,-140")==200);run(20);assert(duty[26]==0);run(100);assert(duty[26]==0);     // pause first
 hold("0,0,-140,-140",700);assert(duty[26]==140&&level[27]==1&&level[22]==1);
 assert(send("999,-999,0,0")==200);run(360);assert(duty[13]>0&&duty[13]<=255);
 run(80);quiet();                                                              // Wi-Fi lost: 0.4 s
 run(3000);assert(!armed&&send("50,50,50,50")==409);quiet();
 arm();hold("100,100,100,100",400);assert(config("0000","0010")==409);         // locked while armed
 handleStop();run(20);quiet();assert(send("100,100,100,100")==409);run(100);quiet();
 assert(config("1000","0010")==200);run(40);quiet();assert(attached[27]&&!attached[26]);
 arm();hold("100,0,100,0",500);assert(level[14]==1&&duty[13]==100);            // reversed wheel
 assert(duty[27]==100&&level[26]==0);                                          // crossed wires
 hold("0,0,-100,0",800);assert(duty[27]==100&&level[26]==1);
 handleStop();run(20);quiet();assert(config("0000","0000")==200);run(40);assert(attached[26]&&!attached[27]);quiet();
 for(const char*bad:{"","1,2,3","1,2,3,4,5","a,b,c,d"}){assert(send(bad)==400);}
 arm();now=0xffffff00u;lastCommand=now;hold("100,100,100,100",1000);assert(duty[13]==100); // clock wrap
 sendStatus();assert(server.body.find("\"armed\":true")!=std::string::npos);
 puts("ok");
}
'''


class WifiSteeringTests(unittest.TestCase):
    def test_sketch_logic(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            for name, text in (('Arduino.h', STUB), ('WiFi.h', WIFI), ('WebServer.h', SERVER)):
                (folder / name).write_text(text)
            (folder / 'test.cpp').write_text('#include "Arduino.h"\n' + SKETCH.read_text() + TEST)
            done = subprocess.run(['g++', '-std=c++17', '-I', folder, folder / 'test.cpp', '-o', folder / 'test'],
                                  capture_output=True, text=True)
            self.assertEqual(done.returncode, 0, done.stderr[-3000:])
            done = subprocess.run([folder / 'test'], capture_output=True, text=True)
            self.assertEqual(done.stdout.strip(), 'ok', done.stderr)


if __name__ == '__main__':
    unittest.main()
