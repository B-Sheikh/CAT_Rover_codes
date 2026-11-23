"""Simulated radio only. Run beside Gazebo; never opens USB hardware."""
import argparse
import time
from gz.transport13 import Node
from gz.msgs10.int32_v_pb2 import Int32_V

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--steer',type=int,default=1500)
    p.add_argument('--throttle',type=int,default=1500)
    p.add_argument('--mode',choices=('stop','manual','dashboard'),default='dashboard')
    args=p.parse_args()
    if not all(1000<=x<=2000 for x in (args.steer,args.throttle)):p.error('Use 1000..2000 channel values')
    node=Node();pub=node.advertise('/cat/rc',Int32_V)
    if not pub:raise RuntimeError('No simulated radio publisher')
    print('SIMULATION ONLY. Ctrl+C sends disarm. Default is centred sticks with dashboard permission.')
    def send(ch):
        m=Int32_V();m.data.extend(ch);pub.publish(m)
    try:
        # Establish neutral STOP before switching mode, like physical commissioning.
        for _ in range(20):send((1500,1500,1000,2000));time.sleep(.05)
        mode={'stop':1000,'manual':1500,'dashboard':2000}[args.mode]
        for _ in range(20):send((1500,1500,mode,2000));time.sleep(.05)
        while True:send((args.steer,args.throttle,mode,2000));time.sleep(.05)
    except KeyboardInterrupt:pass
    finally:
        for _ in range(5):send((1500,1500,1000,1000));time.sleep(.05)

if __name__=='__main__':main()
