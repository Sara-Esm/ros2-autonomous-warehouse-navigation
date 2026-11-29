"""Phase 7 documentation evidence. Within-leg /local_plan header-stamp intervals from an existing rosbag2 sqlite file (read-only).

Legs: navigate_to_pose goal acceptance stamp to its terminal status (received time mapped to sim time via
/clock). Intervals: differences of consecutive /local_plan header stamps inside a leg. In-leg RTF: sim/wall
elapsed over /clock samples inside the leg. Usage: python3 leg_intervals.py <bag_0.db3>
"""
import sqlite3, sys, bisect
import numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Path
from rosgraph_msgs.msg import Clock
from action_msgs.msg import GoalStatusArray

db = sys.argv[1]
c = sqlite3.connect('file:' + db + '?mode=ro', uri=True)
tid = {n: i for n, i in ((n, i) for i, n in c.execute('select id,name from topics'))}
def rows(name):
    return c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tid[name],)).fetchall()

# bag receive time (wall) -> sim time via /clock
ck = [(t, (lambda m: m.clock.sec + m.clock.nanosec * 1e-9)(deserialize_message(d, Clock))) for t, d in rows('/clock')]
ct = [t for t, _ in ck]
def sim(t):
    i = max(0, min(len(ck) - 1, bisect.bisect_left(ct, t)))
    return ck[i][1]

# legs: per goal id, from its acceptance stamp to its first terminal status (4/5/6), from navigate_to_pose status
legs = {}
for t, d in rows('/navigate_to_pose/_action/status'):
    for s in deserialize_message(d, GoalStatusArray).status_list:
        g = bytes(s.goal_info.goal_id.uuid)
        st = s.goal_info.stamp.sec + s.goal_info.stamp.nanosec * 1e-9
        L = legs.setdefault(g, {'acc': st})
        if s.status in (4, 5, 6) and 'end' not in L:
            L['end'] = sim(t); L['res'] = s.status
legs = sorted((L['acc'], L['end'], L['res']) for L in legs.values() if 'end' in L)

stamps = np.array(sorted(
    (lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)(deserialize_message(d, Path))
    for _, d in rows('/local_plan')))
allg = []; rt = []
cv = np.array([v for _, v in ck]); cw = np.array(ct) * 1e-9
for a, e, r in legs:
    s = stamps[(stamps >= a) & (stamps <= e)]
    allg.extend(np.diff(s) * 1000)
    m = (cv >= a) & (cv <= e)
    rt.append((cv[m][-1] - cv[m][0]) / (cw[m][-1] - cw[m][0]))
g = np.array(allg)
q = np.diff(np.unique(stamps)).min() * 1000
print(f'stamp quantum {q:.0f} ms sim | in-leg RTF {min(rt):.3f}-{max(rt):.3f} (mean {np.mean(rt):.3f}) -> 100 ms x RTF = {100*np.mean(rt):.1f} ms')
print(f'legs {len(legs)} (results {[r for *_, r in legs]}) | intervals {len(g)} | '
      f'median {np.median(g):.1f} ms | p5 {np.percentile(g,5):.1f} | p95 {np.percentile(g,95):.1f} | '
      f'max {g.max():.1f} | >150 ms: {int((g>150).sum())} | mean {g.mean():.1f}')
