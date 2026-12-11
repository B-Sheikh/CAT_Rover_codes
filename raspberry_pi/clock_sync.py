"""Estimate ESP32/Pi clock offset from low-round-trip timestamp exchanges."""
from collections import deque


class ClockOffset:
    def __init__(self, window=32, max_rtt_s=.050):
        self.samples=deque(maxlen=window);self.max_rtt=max_rtt_s

    def observe(self, pi_send_s, esp_ms, pi_receive_s):
        rtt=pi_receive_s-pi_send_s
        if rtt<0 or rtt>self.max_rtt: return False
        midpoint=(pi_send_s+pi_receive_s)/2
        self.samples.append((rtt,midpoint-esp_ms/1000.))
        return True

    def observe_arrival(self,esp_ms,pi_receive_s):
        """Fallback offset estimate from lowest-delay telemetry arrivals."""
        return self.observe(pi_receive_s,esp_ms,pi_receive_s)

    @property
    def ready(self): return len(self.samples)>=5

    @property
    def offset_s(self):
        if not self.samples: raise RuntimeError('ESP32 clock offset is not estimated')
        best=sorted(self.samples)[:max(1,(len(self.samples)+1)//2)]
        return sorted(x[1] for x in best)[len(best)//2]

    def to_pi_time(self, esp_ms): return esp_ms/1000.+self.offset_s
