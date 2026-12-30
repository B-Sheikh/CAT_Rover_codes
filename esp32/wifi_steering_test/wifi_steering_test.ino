// Wi-Fi steering test for the role 1 (wheel) ESP32. Not the rover's normal firmware.
//
// 1. Upload with motor power OFF. Board: "ESP32 Dev Module", Arduino core 3.x.
// 2. Join the Wi-Fi network below from the laptop and open http://192.168.4.1
// 3. Lift the wheels, switch motor power on, press Arm and hold a key.
//
// The wheels stop when the key is released, the page loses focus, or no command
// arrives for 0.4 s. Keep the motor power cutoff within reach: it is the only stop
// that works if a wheel runs because of wiring.
// To drive from the Pi again, upload the normal wheel_controller firmware.
#include <WiFi.h>
#include <WebServer.h>

const char* WIFI_NAME = "CAT-Rover-Test";
const char* WIFI_PASSWORD = "rover-steer-1";  // at least 8 characters

// Order everywhere: front-left, rear-left, front-right, rear-right.
constexpr uint8_t PWM_PIN[4] = {13, 18, 26, 21};
constexpr uint8_t DIR_PIN[4] = {14, 19, 27, 22};
constexpr int MAX_POWER = 255;
constexpr uint32_t COMMAND_TIMEOUT_MS = 400;  // stop the wheels
constexpr uint32_t DISARM_MS = 3000;          // then require Arm again
constexpr uint32_t REVERSE_PAUSE_MS = 200;    // zero power before changing direction
constexpr int RAMP_STEP = 10;                 // per 20 ms

struct Wheel {
  int target = 0, output = 0, lastSign = 0;
  uint32_t poweredAt = 0;
  bool invert = false, swapped = false;  // swapped: PWM and DIR wires are crossed
};
Wheel wheels[4];
bool wantInvert[4] = {}, wantSwapped[4] = {};
bool armed = false, ready = true;
uint32_t token = 0, lastCommand = 0;
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
WebServer server(80);

uint8_t pwmPin(int i) { return wheels[i].swapped ? DIR_PIN[i] : PWM_PIN[i]; }
uint8_t dirPin(int i) { return wheels[i].swapped ? PWM_PIN[i] : DIR_PIN[i]; }

void drive(int i, int value) {
  Wheel& w = wheels[i];
  // Forward is DIR LOW. A stopped wheel also rests LOW, so crossed wires cannot run it.
  int level = value != 0 && ((value < 0) != w.invert) ? HIGH : LOW;
  if (digitalRead(dirPin(i)) != level) {
    ledcWrite(pwmPin(i), 0);
    digitalWrite(dirPin(i), level);
  }
  ledcWrite(pwmPin(i), abs(value));
  w.output = value;
}

// Only the motor task touches the pins.
void applySettings(int i) {
  Wheel& w = wheels[i];
  portENTER_CRITICAL(&lock);
  bool invert = wantInvert[i], swapped = wantSwapped[i];
  portEXIT_CRITICAL(&lock);
  if (w.output != 0) return;
  w.invert = invert;
  if (w.swapped == swapped) return;
  ledcWrite(pwmPin(i), 0);
  ledcDetach(pwmPin(i));
  w.swapped = swapped;
  digitalWrite(dirPin(i), LOW);
  pinMode(dirPin(i), OUTPUT);
  if (!ledcAttach(pwmPin(i), 1000, 8)) ready = false;
  ledcWrite(pwmPin(i), 0);
}

void motorStep(uint32_t now) {
  int target[4];
  portENTER_CRITICAL(&lock);
  uint32_t age = now - lastCommand;
  if (armed && age > DISARM_MS) armed = false;
  bool live = armed && ready && age <= COMMAND_TIMEOUT_MS;
  for (int i = 0; i < 4; i++) {
    if (!live) wheels[i].target = 0;
    target[i] = wheels[i].target;
  }
  portEXIT_CRITICAL(&lock);
  for (int i = 0; i < 4; i++) {
    Wheel& w = wheels[i];
    applySettings(i);
    int goal = target[i], sign = (goal > 0) - (goal < 0);
    if (w.output != 0) w.poweredAt = now;
    if (sign && w.lastSign && sign != w.lastSign && now - w.poweredAt < REVERSE_PAUSE_MS) goal = sign = 0;
    if (sign) {
      w.lastSign = sign;
      int size = abs(goal), before = w.output * sign > 0 ? abs(w.output) : 0;
      goal = sign * min(size, before + RAMP_STEP);
    }
    drive(i, goal);
  }
}

// Separate task: a slow browser can block the web server, but never this.
void motorTask(void*) {
  for (;;) {
    motorStep(millis());
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Steering test</title><style>
body{font:16px system-ui,sans-serif;max-width:760px;margin:auto;padding:16px;background:#f5f6f8;color:#17202a}
h1{font-size:22px}h2{font-size:17px;margin:0 0 10px}section{background:#fff;border:1px solid #d5dae0;border-radius:10px;padding:14px;margin:12px 0}
button,select{font:inherit;padding:10px 14px;border:1px solid #9aa5b1;border-radius:8px;background:#fff;color:inherit}
button{touch-action:none;user-select:none}button.on{background:#1f6feb;color:#fff}#stop{background:#c62828;color:#fff}
#arm.on{background:#2e7d32}.pad{display:grid;grid-template-columns:repeat(3,84px);gap:8px;margin-top:12px}
label{display:block;margin:10px 0}label.inline{display:inline-block;margin:0}input[type=range]{width:220px;vertical-align:middle}
table{border-collapse:collapse;width:100%}td,th{padding:6px;text-align:left;border-bottom:1px solid #e3e7eb}
.wrap{overflow-x:auto}#msg{font-weight:600;min-height:1.4em}</style></head><body>
<h1>Steering test</h1><p id="msg" role="status">Lift the wheels, then press Arm.</p>
<button id="arm">Arm</button> <button id="stop">STOP (Space)</button>
<section><h2>Drive</h2>
<label>Steering style for A / D <select id="style">
<option value="swing">Swing: inner side stopped</option>
<option value="curve">Curve: inner side slower</option>
<option value="spin">Spin: sides opposite (needs reverse)</option></select></label>
<label>Driven wheels <select id="which"><option value="all">All four</option><option value="front">Front only</option><option value="rear">Rear only</option></select></label>
<label>Power <input id="power" type="range" min="40" max="255" value="140"> <span id="powerText"></span></label>
<label>Inner side in a curve <input id="inner" type="range" min="0" max="90" value="40"> <span id="innerText"></span></label>
<div class="pad"><span></span><button data-key="w">W</button><span></span>
<button data-key="a">A</button><button data-key="s">S</button><button data-key="d">D</button></div>
<p>Hold a key or button. W forward, S backward, A left, D right. Combine W or S with A or D.</p></section>
<section><h2>One wheel at a time</h2><div class="wrap"><table><thead><tr><th>Wheel</th><th>Hold to run</th><th>Fix</th><th>Output</th><th>PWM / DIR pin</th></tr></thead><tbody id="wheels"></tbody></table></div>
<p><b>Reversed</b>: the wheel turns the wrong way. <b>Wires crossed</b>: its PWM and DIR wires are swapped, for example it runs without a command. Change these only while disarmed. They reset when the ESP32 restarts.</p></section>
<script>
const $=id=>document.getElementById(id),names=['Front-left','Rear-left','Front-right','Rear-right'];
const keys=new Set();let token=null,single=null,busy=false,epoch=0,seq=0;
$('wheels').innerHTML=names.map((n,i)=>`<tr><td>${n}</td><td><button data-wheel="${i}" data-sign="1">Forward</button> <button data-wheel="${i}" data-sign="-1">Back</button></td>
<td><label class="inline"><input type="checkbox" data-invert="${i}"> Reversed</label><br><label class="inline"><input type="checkbox" data-swap="${i}"> Wires crossed</label></td><td id="out${i}">0</td><td id="pin${i}"></td></tr>`).join('');
function labels(){$('powerText').textContent=$('power').value+' / 255';$('innerText').textContent=$('inner').value+'%'}
$('power').oninput=$('inner').oninput=labels;labels();
function targets(){
  const p=+$('power').value;
  if(single){const t=[0,0,0,0];t[single.wheel]=single.sign*p;return t}
  const go=keys.has('w')-keys.has('s'),turn=keys.has('d')-keys.has('a'),style=$('style').value;
  let l=go,r=go;
  if(turn){const way=go||1;
    if(style==='spin'){l=turn;r=-turn}
    else{const inner=style==='curve'?$('inner').value/100:0;l=r=way;if(turn>0)r=way*inner;else l=way*inner}}
  const f=$('which').value!=='rear',b=$('which').value!=='front';
  return [f?l:0,b?l:0,f?r:0,b?r:0].map(v=>Math.round(v*p));
}
function show(s){
  s.out.forEach((v,i)=>{$('out'+i).textContent=v;$('pin'+i).textContent=s.pwm[i]+' / '+s.dir[i]+(s.level[i]?' HIGH':' LOW');
    document.querySelector(`[data-invert="${i}"]`).checked=s.invert[i];document.querySelector(`[data-swap="${i}"]`).checked=s.swap[i]});
  if(token&&!s.armed)disarm('Disarmed. Press Arm to continue.');
  if(!s.ready)$('msg').textContent='PWM setup failed. Restart the ESP32.';
}
async function post(path,ms=350){
  const c=new AbortController(),t=setTimeout(()=>c.abort(),ms);
  try{const r=await fetch(path,{method:'POST',signal:c.signal,cache:'no-store'});const b=await r.json();if(!r.ok)throw Error(b.error);return b}finally{clearTimeout(t)}
}
function marks(){document.querySelectorAll('[data-key]').forEach(b=>b.classList.toggle('on',keys.has(b.dataset.key)))}
function release(){keys.clear();single=null;marks()}
function disarm(text){token=null;epoch++;release();$('arm').classList.remove('on');$('arm').textContent='Arm';$('msg').textContent=text}
async function stop(text='Stopped. Press Arm to continue.'){
  disarm(text);
  for(let i=0;i<3;i++)try{await post('/stop',500);return}catch(e){}
  $('msg').textContent='No answer to STOP. The wheels stop by themselves in 0.4 s; use the power cutoff if one still turns.';
}
$('arm').onclick=async()=>{$('arm').blur();if(token)return;release();const e=++epoch;
  try{const b=await post('/arm',1500);if(e!==epoch){post('/stop',500).catch(()=>{});return}token=b.token;seq=0;$('arm').classList.add('on');$('arm').textContent='Armed';$('msg').textContent='Armed. Hold a key.'}
  catch(x){$('msg').textContent='Could not arm: '+x.message}};
$('stop').onclick=()=>stop();
document.querySelectorAll('[data-key]').forEach(b=>{b.onpointerdown=()=>{if(token){single=null;keys.add(b.dataset.key);marks()}};b.onpointerup=b.onpointerleave=b.onpointercancel=()=>{keys.delete(b.dataset.key);marks()}});
document.querySelectorAll('[data-wheel]').forEach(b=>{b.onpointerdown=()=>{if(token){release();single={wheel:+b.dataset.wheel,sign:+b.dataset.sign}}};b.onpointerup=b.onpointerleave=b.onpointercancel=()=>{single=null}});
document.querySelectorAll('[data-invert],[data-swap]').forEach(b=>b.onchange=async()=>{
  const q=k=>[0,1,2,3].map(i=>+document.querySelector(`[data-${k}="${i}"]`).checked).join('');
  try{await post(`/config?invert=${q('invert')}&swap=${q('swap')}`,1000);$('msg').textContent='Wheel setting changed.'}catch(x){$('msg').textContent=x.message}});
addEventListener('keydown',e=>{if(e.code==='Space'){e.preventDefault();stop();return}
  if(e.ctrlKey||e.metaKey||e.altKey||e.target.matches('select'))return;const k=e.key.toLowerCase();if(token&&'wasd'.includes(k)&&k.length===1){single=null;keys.add(k);marks()}});
addEventListener('keyup',e=>{keys.delete(e.key.toLowerCase());marks()});
addEventListener('blur',()=>{if(token)stop('Page lost focus. Press Arm to continue.')});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&token)stop('Page was hidden. Press Arm to continue.')});
let misses=0;
setInterval(async()=>{if(busy)return;busy=true;const e=epoch;
  try{const s=await post(token?`/drive?token=${token}&seq=${++seq}&w=${targets().join(',')}`:'/status');misses=0;if(e===epoch)show(s)}
  catch(x){if(e===epoch&&++misses>=3){if(token)disarm('Connection problem: '+x.message+'. Press Arm when it returns.');else $('msg').textContent='No connection to the ESP32.'}}
  busy=false},100);
</script></body></html>)HTML";

void reply(int code, const String& body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}
void refuse(int code, const char* why) { reply(code, String("{\"error\":\"") + why + "\"}"); }

void sendStatus() {
  String out, pwm, dir, level, invert, swap;
  for (int i = 0; i < 4; i++) {
    const char* comma = i ? "," : "";
    out += comma + String(wheels[i].output);
    pwm += comma + String(pwmPin(i));
    dir += comma + String(dirPin(i));
    level += comma + String(digitalRead(dirPin(i)));
    invert += comma + String(wantInvert[i] ? "true" : "false");
    swap += comma + String(wantSwapped[i] ? "true" : "false");
  }
  reply(200, String("{\"armed\":") + (armed ? "true" : "false") + ",\"ready\":" + (ready ? "true" : "false") +
    ",\"out\":[" + out + "],\"pwm\":[" + pwm + "],\"dir\":[" + dir + "],\"level\":[" + level +
    "],\"invert\":[" + invert + "],\"swap\":[" + swap + "]}");
}

uint32_t lastSequence = 0;
void handleArm() {
  if (!ready) return refuse(500, "PWM setup failed");
  portENTER_CRITICAL(&lock);
  bool taken = armed;
  if (!taken) {
    token = (esp_random() & 0x7fffffff) | 1;
    lastSequence = 0;
    lastCommand = millis();
    for (auto& w : wheels) w.target = 0;
    armed = true;
  }
  portEXIT_CRITICAL(&lock);
  if (taken) return refuse(409, "already armed; press STOP first");
  reply(200, String("{\"token\":") + String(token) + "}");
}

void handleDrive() {
  int value[4];
  char extra;
  String text = server.arg("w");
  if (sscanf(text.c_str(), "%d,%d,%d,%d%c", &value[0], &value[1], &value[2], &value[3], &extra) != 4)
    return refuse(400, "bad wheel values");
  uint32_t sender = strtoul(server.arg("token").c_str(), nullptr, 10);
  uint32_t sequence = strtoul(server.arg("seq").c_str(), nullptr, 10);
  portENTER_CRITICAL(&lock);
  bool accepted = armed && sender == token && sequence > lastSequence;
  if (accepted) {
    lastSequence = sequence;
    lastCommand = millis();
    for (int i = 0; i < 4; i++) wheels[i].target = constrain(value[i], -MAX_POWER, MAX_POWER);
  }
  portEXIT_CRITICAL(&lock);
  if (!accepted) return refuse(409, "not armed from this page");
  sendStatus();
}

void handleStop() {  // anyone may stop
  portENTER_CRITICAL(&lock);
  armed = false;
  for (auto& w : wheels) w.target = 0;
  portEXIT_CRITICAL(&lock);
  reply(200, "{}");
}

void handleConfig() {
  String invert = server.arg("invert"), swap = server.arg("swap");
  if (invert.length() != 4 || swap.length() != 4) return refuse(400, "bad settings");
  portENTER_CRITICAL(&lock);
  bool allowed = !armed;
  if (allowed)
    for (int i = 0; i < 4; i++) {
      wantInvert[i] = invert[i] == '1';
      wantSwapped[i] = swap[i] == '1';
    }
  portEXIT_CRITICAL(&lock);
  if (!allowed) return refuse(409, "Press STOP before changing wheel settings");
  reply(200, "{}");
}

void setup() {
  for (int i = 0; i < 4; i++)
    for (uint8_t pin : {PWM_PIN[i], DIR_PIN[i]}) {
      digitalWrite(pin, LOW);
      pinMode(pin, OUTPUT);
    }
  for (int i = 0; i < 4; i++) {
    if (!ledcAttach(PWM_PIN[i], 1000, 8)) ready = false;
    drive(i, 0);
  }
  Serial.begin(115200);
  xTaskCreatePinnedToCore(motorTask, "motors", 4096, nullptr, 5, nullptr, 1);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  bool started = WiFi.softAP(WIFI_NAME, WIFI_PASSWORD, 6, 0, 2);
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/arm", HTTP_POST, handleArm);
  server.on("/drive", HTTP_POST, handleDrive);
  server.on("/status", HTTP_POST, sendStatus);
  server.on("/stop", HTTP_POST, handleStop);
  server.on("/config", HTTP_POST, handleConfig);
  server.begin();
  Serial.printf("%s Wi-Fi \"%s\", open http://%s\n", started ? "Ready:" : "FAILED:", WIFI_NAME,
                WiFi.softAPIP().toString().c_str());
}

void loop() {
  server.handleClient();
  delay(1);
}
