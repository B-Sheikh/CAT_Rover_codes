"""Read ESP32 encoder/RC telemetry without starting LiDAR or commanding motion."""
import argparse
import time
from serial_link import SerialLink


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',required=True)
    args=p.parse_args();link=SerialLink(args.port)
    try:
        while True:
            packet=link.get()
            if packet:
                print(f'role={packet.controller_role} mode={packet.mode} fault={packet.fault} rc={packet.rc} counts={packet.counts} age={time.monotonic()-packet.received:.2f}s')
            time.sleep(0.2)
    except KeyboardInterrupt:pass
    finally:link.close()


if __name__=='__main__':main()
