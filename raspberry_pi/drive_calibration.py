"""Compute wheel diameter and output counts/rev from measured calibration CSV."""
import argparse,csv,json,math
from pathlib import Path


def calibrate(rows):
    result=[]
    for wheel in ('FL','RL','FR','RR'):
        samples=[r for r in rows if r['wheel']==wheel]
        if len(samples)<2:raise ValueError(f'Need at least two measurements for {wheel}')
        circ=[];counts=[]
        for r in samples:
            turns=float(r['wheel_turns']);distance=float(r['distance_m']);ticks=abs(float(r['encoder_delta']))
            if turns<=0 or distance<=0 or ticks<=0:raise ValueError('Calibration values must be positive')
            circ.append(distance/turns);counts.append(ticks/turns)
        circumference=sum(circ)/len(circ);result.append({'wheel':wheel,'diameter_m':circumference/math.pi,
                         'counts_per_output_rev':sum(counts)/len(counts)})
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('csv');a=p.parse_args()
    rows=list(csv.DictReader(Path(a.csv).open(newline='')));print(json.dumps(calibrate(rows),indent=2))

if __name__=='__main__':main()
