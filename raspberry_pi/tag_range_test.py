"""Report AprilTag detection and pose error grouped by measured range/angle."""
import argparse,csv,json,math
from collections import defaultdict
from pathlib import Path


def summarize(rows):
    groups=defaultdict(list)
    for r in rows:
        key=(int(float(r['range_m'])),int(float(r['view_angle_deg'])//15*15))
        groups[key].append(r)
    result=[]
    for (distance,angle),items in sorted(groups.items()):
        hits=[r for r in items if r.get('detected','').lower() in ('1','true','yes')]
        errs=[math.hypot(float(r['x_est_m'])-float(r['x_true_m']),float(r['y_est_m'])-float(r['y_true_m'])) for r in hits]
        result.append({'range_m':distance,'angle_bin_deg':angle,'trials':len(items),'detections':len(hits),
                       'detection_rate':len(hits)/len(items),'mean_position_error_m':sum(errs)/len(errs) if errs else None})
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('csv');p.add_argument('--output');a=p.parse_args()
    data=summarize(list(csv.DictReader(Path(a.csv).open(newline=''))));raw=json.dumps(data,indent=2)
    if a.output:Path(a.output).write_text(raw)
    print(raw)

if __name__=='__main__':main()
