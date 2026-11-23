"""Read-only A1M8 direction, coverage and freshness check; no ESP32 connection."""
import argparse
import math
import time
from config import load_config
from lidar import Lidar,scan_usable


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',default='config.json')
    c=load_config(p.parse_args().config);sensor=Lidar(c)
    try:
        while True:
            now=time.monotonic();scan=sensor.get()
            if scan:
                sectors={name:[] for name in ('front','left','back','right')}
                for x,y in scan.points:
                    angle=math.degrees(math.atan2(y,x))
                    index=int(((angle+45)%360)//90)
                    sectors[('front','left','back','right')[index]].append(math.hypot(x,y))
                nearest={name:round(min(values),3) if values else None for name,values in sectors.items()}
                print(f'usable={scan_usable(scan,c,now)} age={now-scan.received:.3f}s points={len(scan.points)} gap={scan.max_gap_deg:.1f}deg nearest_m={nearest}')
            time.sleep(.25)
    except KeyboardInterrupt:pass
    finally:sensor.close()


if __name__=='__main__':main()
