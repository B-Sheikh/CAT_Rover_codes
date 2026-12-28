"""Optional browser check: install websocket-client, run with Chromium available.
Uses fake telemetry and opens no USB device. Run this script directly.
Local-network prompt suppression applies only to the temporary browser profile.
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from dataclasses import replace
import json, subprocess, tempfile, threading, time
from urllib.request import urlopen, Request
import websocket
from keyboard_drive import KeyboardControl
from dashboard import Dashboard
from protocol import Telemetry
from autonomy_web import RoverControl
from test_autonomy_web import FakeWorker

class Link:
    mode=0
    epoch=1
    events=[]
    aux_events=[]
    aux_armed=False
    limits=0
    def request_mode(self,pkt,value):
        if self.mode!=value:
            self.mode=value
            self.epoch+=1
            self.aux_armed=False
    def send_keyboard(self,pkt,left=0,right=0,boom=0,bucket=0,implements=False):
        self.events.append((left,right))
        self.aux_events.append((boom,bucket,implements))
        self.aux_armed=implements

control=KeyboardControl(effort=64, boom_effort=32, bucket_effort=70,
                        turn_effort=32, arc_steering=True);link=Link();done=threading.Event()
class BrowserWorker(FakeWorker):
    def get(self):
        result=super().get()
        result.update(computed=time.monotonic(),scan_received=time.monotonic())
        return result
show_wheel_diagnostics=[True]
config_folder=tempfile.TemporaryDirectory()
config_path=Path(config_folder.name)/'config.json'
cfg=json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
cfg['hardware_confirmed']=True
config_path.write_text(json.dumps(cfg))
supervisor=RoverControl(control,config_path,BrowserWorker)
server=Dashboard(0,page_name='keyboard.html',input_handler=supervisor.accept)
base=f'http://127.0.0.1:{server.server.server_port}'
def loop():
    while not done.is_set():
        now=time.monotonic()
        wheel_readback=(10,-20,30,-40) if show_wheel_diagnostics[0] else (0,0,0,0)
        enables=15 if show_wheel_diagnostics[0] else 0
        pkt=replace(Telemetry(int(now*1000)&0xffffffff,link.epoch,link.mode,0,(0,)*4,(0,)*4,now,True,link.aux_armed,link.limits),
                    wheel_output_pwm=wheel_readback,front_enable_bits=enables)
        server.publish(supervisor.tick(link,pkt,now))
        done.wait(.02)
thread=threading.Thread(target=loop);thread.start()
with tempfile.TemporaryDirectory() as profile:
    browser=subprocess.Popen(['chromium','--headless=new','--no-first-run','--disable-gpu','--no-proxy-server',
        '--disable-extensions','--password-store=basic','--disable-features=LocalNetworkAccessChecks,LocalNetworkAccessPermissionCheck',
        '--remote-debugging-port=0','--remote-allow-origins=*','--user-data-dir='+profile,base],
        stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    try:
        path=Path(profile)/'DevToolsActivePort'
        for _ in range(100):
            if path.exists():break
            time.sleep(.05)
        port=path.read_text().splitlines()[0]
        for _ in range(400):
            with urlopen(f'http://127.0.0.1:{port}/json/list') as res:
                tab=next((t for t in json.load(res) if t['type']=='page' and t['title'].startswith('CAT Rover')),None)
            if tab:break
            time.sleep(.05)
        else:raise AssertionError('Chromium never opened the dashboard')
        ws=websocket.create_connection(tab['webSocketDebuggerUrl'],timeout=15)
        serial=0
        def call(method,**params):
            global serial
            serial+=1
            ws.send(json.dumps(dict(id=serial,method=method,params=params)))
            while True:
                data=json.loads(ws.recv())
                if data.get('id')==serial:
                    if 'error' in data:raise RuntimeError(data)
                    return data.get('result',{})
        def js(expr):
            result=call('Runtime.evaluate',expression=expr,returnByValue=True)
            if 'exceptionDetails' in result:raise RuntimeError(result)
            return result['result'].get('value')
        call('Page.enable')
        call('Target.activateTarget',targetId=tab['id'])
        call('Emulation.setFocusEmulationEnabled',enabled=True)
        def wait(test,desc,timeout=8):
            start=time.monotonic()
            while time.monotonic()-start<timeout:
                if test():return
                time.sleep(.025)
            raise AssertionError(desc+' | URL='+str(js('location.href'))+' | '+str(server.status)+' | '+str(js('document.body.innerText')))
        wait(lambda:call('Page.getFrameTree')['frameTree']['frame'].get('url','').startswith(base),'Navigation ready',timeout=30)
        wait(lambda:js('typeof stamp!=="undefined"&&stamp!==null'),'Page JS initialized',timeout=30)
        wait(lambda:js('document.getElementById("wheel-output-status").textContent.includes("10 / -20 / 30 / -40") && document.getElementById("wheel-output-status").textContent.includes("FL on, FR on")'),'Front wheel diagnostics')
        show_wheel_diagnostics[0]=False
        js('document.getElementById("arm").click()')
        wait(lambda:control.ready,'Armed')
        def key(k,down):
            call('Input.dispatchKeyEvent',type='keyDown' if down else 'keyUp',key=k,code='Key'+k.upper(),windowsVirtualKeyCode=ord(k.upper()))
        key('w',True)
        wait(lambda:link.events[-1]==(64,64),'W forward')
        time.sleep(.65)
        assert link.events[-1]==(64,64), 'Held W must not depend on key repeat'
        key('d',True)
        wait(lambda:link.events[-1]==(64,32),'W+D')
        key('d',False)
        wait(lambda:link.events[-1]==(64,64),'Release D')
        key('w',False)
        wait(lambda:link.events[-1]==(0,0),'Release W')
        key('s',True)
        wait(lambda:link.events[-1]==(-64,-64),'S reverse')
        key('s',False)
        wait(lambda:link.events[-1]==(0,0),'Release S')
        key('a',True)
        wait(lambda:link.events[-1]==(32,64),'A arc')
        key('a',False)
        wait(lambda:link.events[-1]==(0,0),'Release A')
        key('d',True)
        wait(lambda:link.events[-1]==(64,32),'D arc')
        call('Input.dispatchKeyEvent',type='keyDown',key=' ',code='Space',windowsVirtualKeyCode=32)
        wait(lambda:not control.armed,'Space stop')
        key('d',False)
        js('document.getElementById("arm").click()')
        wait(lambda:control.ready,'Re-arm')
        key('i',True)
        time.sleep(.1)
        assert not link.aux_armed and link.aux_events[-1][:2]==(0,0), 'Implements must require separate arm'
        key('i',False)
        wait(lambda:not js('document.getElementById("aux").disabled'),'Excavator button available')
        key('r',True);key('r',False)
        wait(lambda:control.implements_ready,'Excavator acknowledged')
        key('i',True)
        wait(lambda:link.aux_events[-1]==(32,0,True),'I boom')
        key('j',True)
        wait(lambda:link.aux_events[-1]==(32,70,True),'Boom and bucket together')
        key('i',False)
        wait(lambda:link.aux_events[-1]==(0,70,True),'Release boom only')
        key('j',False)
        wait(lambda:link.aux_events[-1]==(0,0,True),'Release bucket')
        key('k',True);key('l',True)
        wait(lambda:link.aux_events[-1]==(-32,-70,True),'Reverse both implements')
        key('k',False);key('l',False)
        wait(lambda:link.aux_events[-1]==(0,0,True),'Neutral implements')
        key('w',True)
        wait(lambda:link.events[-1]==(64,64),'Drive again')
        key('i',True)
        wait(lambda:link.aux_events[-1]==(32,0,True),'Drive and boom together')
        js('window.dispatchEvent(new Event("blur"))')
        wait(lambda:not control.armed,'Blur disarms')
        assert not js('localArmed')
        wait(lambda:not link.aux_armed and link.aux_events[-1]==(0,0,False),'Blur stops excavator')
        js('document.getElementById("autonomous-tab").click()')
        wait(lambda:js('!document.getElementById("autonomous-panel").hidden'),'Autonomous tab visible')
        js('document.getElementById("auto-map").click()')
        wait(lambda:supervisor.worker is not None,'LiDAR connect action')
        wait(lambda:js('status.autonomy?.ready'),'Map published')
        js('document.getElementById("goal-forward").value="1";document.getElementById("goal-left").value="0.5";document.getElementById("auto-relative").click()')
        wait(lambda:supervisor.goal is not None,'Relative goal selected')
        assert abs(supervisor.goal[0]-.5)<1e-6 and abs(supervisor.goal[1]-3)<1e-6, supervisor.goal
        wait(lambda:js('!document.getElementById("auto-start").disabled'),'Safe route permits start')
        js('document.getElementById("auto-start").click()')
        wait(lambda:supervisor.active and link.events[-1]==(32,32),'Autonomous wheel command')
        key('w',True);key('w',False)
        assert not control.armed, 'Keyboard must remain disarmed during autonomy'
        supervisor.worker.snapshot['complete']=True
        wait(lambda:not supervisor.active and supervisor.auto_error=='Destination reached','Automatic arrival stop')
        wait(lambda:link.mode==0 and link.events[-1]==(0,0),'Arrival disarms motor controller')
        wait(lambda:js('status.autonomy && !status.autonomy.active'),'Browser acknowledges arrival')
        # Canvas click coordinates must use its CSS dimensions and flip the Y axis.
        js('(()=>{const c=document.getElementById("lidar-map"),r=c.getBoundingClientRect();c.dispatchEvent(new MouseEvent("click",{clientX:r.left+r.width*.65,clientY:r.top+r.height*.45,bubbles:true}))})()')
        wait(lambda:supervisor.goal is not None and abs(supervisor.goal[0]-1.5)<.02 and abs(supervisor.goal[1]-.5)<.02,'Map click destination transform')
        wait(lambda:js('!document.getElementById("auto-start").disabled'),'Second destination ready')
        js('document.getElementById("auto-start").click()')
        wait(lambda:supervisor.active and link.events[-1]==(32,32),'Second autonomous start')
        js('document.getElementById("keyboard-tab").click()')
        wait(lambda:not supervisor.active and link.mode==0 and link.events[-1]==(0,0),'Control tab change stops autonomy')
        supervisor.worker.snapshot.update(state='WAIT_SCAN',ready=False,map=None,map_version='map1:2',scan_preview=[(2.,0.),(1.,1.)],preview_range_m=6.,scan_points=170,scan_age_s=.15,scan_max_gap_deg=126.,required_points=120,maximum_age_s=.35,maximum_gap_deg=12.,lidar_port='/dev/test-lidar',error='Tracking geometry unavailable')
        js('document.getElementById("autonomous-tab").click()')
        wait(lambda:js('document.getElementById("lidar-status").textContent.includes("126.0")'),'Incomplete scan diagnostic visible above canvas')
        assert js('(()=>{const c=document.getElementById("lidar-map");return [...c.getContext("2d").getImageData(360,360,1,1).data].slice(0,3).join(",")})()')=='238,142,64', 'Live scanner preview draws rover marker without a navigation map'
        supervisor.worker.snapshot.update(state='WAIT_FEATURES',ready=False,localized=False,map={'n':20,'origin':-5.,'resolution':.5,'cells':[0]*400,'allowed':[0]*400},map_version='map1:3',pose=(0.,0.,0.),scan_preview=[],error='Waiting for positioning features')
        wait(lambda:js('status.autonomy?.state==="WAIT_FEATURES" && !document.getElementById("auto-relative").disabled'),'Blank planning map allows relative waypoint entry')
        js('document.getElementById("goal-forward").value="2";document.getElementById("goal-left").value="0";document.getElementById("auto-relative").click()')
        wait(lambda:supervisor.goal==(2.,0.),'Open-ground waypoint saved without landmarks')
        wait(lambda:js('document.getElementById("auto-goal").textContent.includes("waiting for positioning")'),'Pending destination label visible')
        assert js('document.getElementById("auto-start").disabled'), 'Featureless ground must not fabricate localization'
        print('PASS: Open-ground planning map, saved relative waypoint and positioning-pending state.')
        print('PASS: Incomplete LiDAR scan preview and coverage diagnostics.')
        print('PASS: Autonomous tab, relative destination transform, map click, route preview, start, arrival stop and tab-switch stop.')
        print('PASS: Chromium WASD, key releases, Space, re-arm, separate excavator arming, I/K boom, J/L bucket, simultaneous controls and blur stop ALL.')
        ws.close()
    finally:
        browser.terminate();browser.wait(timeout=5)
        done.set();thread.join();server.close();supervisor.close();config_folder.cleanup()
