"""Live Gazebo dashboard acceptance runner. Requires a fresh world at origin."""
import argparse
import json
from pathlib import Path
import re
import time
from urllib.request import Request,urlopen

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=8080)
    parser.add_argument('--timeout',type=float,default=900)
    args=parser.parse_args();base=f'http://127.0.0.1:{args.port}'
    def status():
        with urlopen(base+'/status',timeout=3) as r:return json.load(r)
    initial=status()
    if not initial.get('backend','').startswith('GAZEBO'):
        raise SystemExit('Refusing to operate a physical or unknown backend')
    with urlopen(base,timeout=3) as r:page=r.read().decode()
    token=re.search("const token='([^']+)'",page)[1]
    def send(action):
        if not status().get('backend','').startswith('GAZEBO'):raise RuntimeError('Backend changed')
        req=Request(base+'/command',data=json.dumps({'action':action}).encode(),
                    headers={'Content-Type':'application/json','X-Rover-Token':token})
        with urlopen(req,timeout=3) as r:
            if r.status!=202:raise RuntimeError('Command rejected')
    report={'passed':False,'backend':'Gazebo Harmonic','checkpoints':0};start=time.monotonic()
    try:
        deadline=start+20
        while True:
            s=status();h=s.get('health',{})
            if s.get('telemetry_fresh') and h.get('scan_points',0)>=120 and s.get('fault')==0:break
            if time.monotonic()>deadline:raise RuntimeError('Sensors/radio not ready: '+json.dumps(s))
            time.sleep(.5)
        send('auto');confirmed=set()
        while time.monotonic()-start<args.timeout:
            s=status();report['last_state']=s.get('state');report['error']=s.get('error','')
            checkpoint=s.get('checkpoint') or {}
            report['checkpoints']=max(report['checkpoints'],checkpoint.get('checkpoint',0))
            if s.get('autonomous_state')=='FAULT':raise RuntimeError(s.get('error','AUTO fault'))
            if s.get('state')=='STATION' and s.get('station') not in confirmed:
                send('continue');confirmed.add(s['station'])
            if s.get('state')=='COMPLETE':
                if report['checkpoints']<2:raise RuntimeError('Insufficient map checkpoints')
                report.update(passed=True,stations_confirmed=sorted(confirmed),wall_seconds=time.monotonic()-start)
                break
            time.sleep(.5)
        else:raise RuntimeError('Mission timed out')
    except Exception as exc:report['error']=str(exc)
    finally:
        try:send('stop')
        except Exception:pass
        Path('gazebo_acceptance.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2));raise SystemExit(0 if report['passed'] else 1)

if __name__=='__main__':main()
