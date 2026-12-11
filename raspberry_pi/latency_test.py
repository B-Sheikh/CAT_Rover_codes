"""Summarize measured ESP32 LED-edge to captured-frame latency samples."""
import argparse,csv,json,statistics
from pathlib import Path


def summarize(rows):
    delays=[float(r['frame_edge_s'])-float(r['esp32_edge_s']) for r in rows]
    if not delays:raise ValueError('No LED transition samples')
    if any(d<0 or d>2 for d in delays):raise ValueError('Latency sample outside plausible 0..2 s')
    ordered=sorted(delays)
    return {'samples':len(delays),'mean_s':statistics.mean(delays),'worst_s':max(delays),
            'p95_s':ordered[min(len(ordered)-1,int(.95*(len(ordered)-1)))],
            'method':'ESP32 LED transition timestamp compared with first camera frame showing transition'}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('csv');p.add_argument('--output');a=p.parse_args()
    result=summarize(list(csv.DictReader(Path(a.csv).open(newline=''))));raw=json.dumps(result,indent=2)
    if a.output:Path(a.output).write_text(raw)
    print(raw)

if __name__=='__main__':main()
