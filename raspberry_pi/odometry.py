"""Signed quadrature counts including reverse/manual motion and uint32 wrap."""
import math
from protocol import delta32


class Odometry:
    def __init__(self, cfg):
        self.cfg = cfg
        self.scale = [math.pi*d/n for d,n in zip(cfg['wheel_diameter_m'], cfg['counts_per_rev'])]
        self.pose = (0.0, 0.0, 0.0)
        self.previous = None
        self.v = self.w = 0.0

    def update(self, p):
        if self.previous is None:
            self.previous = p
            return False
        elapsed = delta32(p.ms, self.previous.ms)
        if elapsed == 0:
            return False
        if elapsed < 0 or elapsed > 1000:
            raise RuntimeError('ESP32 reset or telemetry discontinuity; restart from known origin')
        ds = [delta32(a,b)*s for a,b,s in zip(p.counts,self.previous.counts,self.scale)]
        dt = elapsed/1000
        if max(map(abs, ds)) > 1.0*dt + max(self.scale)*4:
            raise RuntimeError('Implausible encoder change; check counts and wiring')
        self.previous = p
        l, r = (ds[0]+ds[1])/2, (ds[2]+ds[3])/2
        d, da = (l+r)/2, (r-l)/self.cfg['track_width_m']
        x,y,a = self.pose
        self.pose = (x+d*math.cos(a+da/2), y+d*math.sin(a+da/2),
                     math.atan2(math.sin(a+da), math.cos(a+da)))
        self.v, self.w = d/dt, da/dt
        return True
