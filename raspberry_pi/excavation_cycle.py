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


class ExcavatorTrouble(RuntimeError):
    """The boom and bucket did not follow; the drive itself is not affected."""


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
        self.done_s=0.              # part of the present step finished before an interruption

    def interrupted(self,now):
        """The boards stopped for a moment. Arm again, then finish the step where it was."""
        if self.since is not None:self.done_s=max(0.,now-self.since-.3)
        self.since=self.armed_since=None
        self.acknowledged=False

    def tick(self, packet, now):
        if packet is None or not 0 <= now-packet.received <= .25:
            raise RuntimeError('Excavator telemetry missing/stale')
        if not packet.implements_enabled:
            raise ExcavatorTrouble('the excavator board does not accept commands')
        if self.armed_since is None:self.armed_since=now
        if not packet.implements_armed:
            if self.acknowledged:raise ExcavatorTrouble('the excavator board disarmed during the sequence')
            if now-self.armed_since>.8:raise ExcavatorTrouble('the excavator board did not arm')
            return (0,0),False
        self.acknowledged=True
        if self.since is None:self.since=now-self.done_s
        # An end switch means this movement has gone as far as it can: go on with the next.
        limit=bool(packet.implement_limits) and self.steps[self.index][1] and now-self.since>.3
        if now-self.since>=self.steps[self.index][2] or limit:
            self.index+=1
            self.since=now;self.done_s=0.
        if self.index==len(self.steps):
            self.state='COMPLETE'
            return (0,0),True
        self.state,key,_=self.steps[self.index]
        # The caller refreshes these commands only while the mission is healthy.
        return ({'i':(255,0),'k':(-255,0),'j':(0,255),'l':(0,-255)}.get(key,(0,0))),False
