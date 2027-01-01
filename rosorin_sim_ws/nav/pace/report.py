"""Physics step timing on exactly the simulated interval used for coverage."""
import csv
import json
from xml.etree import ElementTree as ET


def summarize(folder, run):
    start, end = run['start_ns'], run['end_ns']
    with (folder/'pace.csv').open() as f:
        rows = [row for row in csv.DictReader(f) if start <= int(row['sim_ns']) <= end]
    times = [int(r['steady_ns']) for r in rows]
    if (not rows or int(rows[0]['sim_ns']) != start or int(rows[-1]['sim_ns']) != end or
            any(int(r['sim_ns']) != start+i*10_000_000 or int(r['steps'])!=10 or times[i]<=times[i-1]
                for i,r in enumerate(rows[1:], 1))):
        raise ValueError('Missing, out-of-order or incomplete physics timing blocks')
    target = float(ET.parse(folder/'scene.world').findtext('world/physics/real_time_factor'))
    seconds = [1e9/(times[i]-times[i-100]) for i in range(100,len(times),100)]
    # Each record contains the ten steps ending at its indicated time.
    blocks = rows[1:]
    result = dict(requested=target, start_ns=start, end_ns=end,
                  physics_steps=len(blocks)*10, actual_rtf=(end-start)/(times[-1]-times[0]),
                  observer_rtf=(end-start)/1e9/run['wall_s'],
                  full_seconds=len(seconds), min_1s_rtf=min(seconds, default=None),
                  max_1s_rtf=max(seconds, default=None),
                  work_overruns=sum(int(r['work_overruns']) for r in blocks),
                  phase_resets=sum(int(r['phase_resets']) for r in blocks),
                  max_step_gap_ms=max(int(r['max_gap_ns']) for r in blocks)/1e6,
                  max_step_work_ms=max(int(r['max_work_ns']) for r in blocks)/1e6,
                  max_wake_late_ms=max(int(r['max_wake_late_ns']) for r in blocks)/1e6)
    (folder/'pace.json').write_text(json.dumps(result,indent=2)+'\n')
    return result
