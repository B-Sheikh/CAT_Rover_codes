"""Explicitly calibrated timed actions; no actuator position or load sensing."""
import math


def validate_recipe(recipe):
    if not isinstance(recipe, dict) or recipe.get('verified') is not True:
        raise ValueError('Verify actuator directions and travel times before starting excavation')
    result=[]
    for name, keys in (('lower', ('i','k')), ('close', ('j','l')), ('raise', ('i','k'))):
        step=recipe.get(name, {})
        if not isinstance(step, dict):
            raise ValueError(f'{name}: expected a direction and duration')
        key, seconds=step.get('key'),step.get('seconds')
        if key not in keys or type(seconds) not in (int,float) or not math.isfinite(seconds) or not .1<=seconds<=15:
            raise ValueError(f'{name}: choose a direction and duration between 0.1 and 15 seconds')
        result.append((name,key,float(seconds)))
    if result[0][1]==result[2][1]:
        raise ValueError('Boom lower and raise must use opposite keys')
    return result


def validate_drop_recipe(recipe):
    """Older clients may omit unloading; new missions explicitly configure it."""
    if 'open' not in recipe:return None
    step=recipe['open']
    if not isinstance(step,dict):raise ValueError('Open bucket needs a direction and duration')
    key,seconds=step.get('key'),step.get('seconds')
    if (key not in ('j','l') or key==recipe['close']['key']
            or type(seconds) not in (int,float) or not math.isfinite(seconds) or not .1<=seconds<=15):
        raise ValueError('Open bucket must oppose close, with duration between 0.1 and 15 seconds')
    return [('open',key,float(seconds))]


class ExcavationCycle:
    def __init__(self, recipe):
        self.steps=[('SETTLE',None,.5)]
        for name,key,seconds in recipe:
            self.steps.extend([(name.upper(),key,seconds),('PAUSE',None,.25)])
        self.index=0
        self.since=None
        self.state='ARM_EXCAVATOR'
        self.armed_since=None
        self.acknowledged=False

    def tick(self, packet, now):
        if packet is None or not 0 <= now-packet.received <= .25:
            raise RuntimeError('Excavator telemetry missing/stale')
        if not packet.implements_enabled:
            raise RuntimeError('Excavator controller is unavailable')
        if self.armed_since is None:self.armed_since=now
        if not packet.implements_armed:
            if self.acknowledged:raise RuntimeError('Excavator disarmed during sequence')
            if now-self.armed_since>.8:raise RuntimeError('Excavator arming timed out')
            return (0,0),False
        self.acknowledged=True
        if packet.implement_limits:raise RuntimeError('Excavator limit interrupted sequence')
        if self.since is None:self.since=now
        if now-self.since>=self.steps[self.index][2]:
            self.index+=1
            self.since=now
        if self.index==len(self.steps):
            self.state='COMPLETE'
            return (0,0),True
        self.state,key,_=self.steps[self.index]
        # The caller refreshes these commands only while the mission is healthy.
        return ({'i':(255,0),'k':(-255,0),'j':(0,255),'l':(0,-255)}.get(key,(0,0))),False
