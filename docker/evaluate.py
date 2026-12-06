#!/usr/bin/env python
"""Ground-truth evaluation of the visual-servoing crop-row navigation (paper Table I metrics).

Records the true robot pose from /gazebo/model_states (no noise) and, at the end, computes:
  * average / std. dev. distance of the robot from the crop row it is traversing,
  * missed crops per row (crops farther than 10 cm from the robot trajectory),
  * percentage of visited rows (row visited if fewer than 5 crops missed),
  * row transitions and the maneuvering length beyond the row ends.
Stops when the robot has traversed the last row and stands still (or at --time_limit sim s).
Prints "[demo] RESULT: PASS|FAIL" and writes trajectory/summary/plot to --out.
"""
from __future__ import print_function, division
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist

ap = argparse.ArgumentParser()
ap.add_argument('--field', default='/tmp/field')
ap.add_argument('--time_limit', type=float, default=900.0, help='sim seconds')
ap.add_argument('--still_time', type=float, default=25.0, help='sim s without motion that ends the run')
ap.add_argument('--out', default='/results')
ap.add_argument('--model', default='agribot')
args = ap.parse_args(rospy.myargv()[1:])

rows = np.genfromtxt(args.field + '_rows.csv', delimiter=',', names=True)
rows = np.atleast_1d(rows)
crops = np.genfromtxt(args.field + '_crops.csv', delimiter=',', names=True)
n_rows = len(rows)
row_y = rows['y']
x_lo, x_hi = rows['x_start'].min(), rows['x_end'].max()
half = 0.5 * np.min(np.abs(np.diff(row_y))) if n_rows > 1 else 0.25

traj = []            # t, x, y, yaw
cmds = []            # t, v, w
state = {'last_t': -1.0, 'row_seq': [], 'cur_row': None}


def on_states(msg):
    try:
        i = msg.name.index(args.model)
    except ValueError:
        return
    t = rospy.get_time()
    if t - state['last_t'] < 0.05:
        return
    state['last_t'] = t
    p = msg.pose[i].position
    q = msg.pose[i].orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    traj.append((t, p.x, p.y, yaw))
    # which row is the robot in?
    if x_lo + 0.3 < p.x < x_hi - 0.3:
        k = int(np.argmin(np.abs(row_y - p.y)))
        if abs(row_y[k] - p.y) < half and k != state['cur_row']:
            state['cur_row'] = k
            state['row_seq'].append(k)
            rospy.loginfo('[eval] t=%.1f s: robot entered row %d (y=%.3f)', t, k, row_y[k])


def on_cmd(msg):
    cmds.append((rospy.get_time(), msg.linear.x, msg.angular.z))


rospy.init_node('vs_evaluator')
rospy.Subscriber('/gazebo/model_states', ModelStates, on_states, queue_size=1)
rospy.Subscriber('/cmd_vel', Twist, on_cmd, queue_size=10)

wall0 = time.time()
while not rospy.is_shutdown() and rospy.get_time() == 0:
    time.sleep(0.1)
sim0 = rospy.get_time()
rospy.loginfo('[eval] field: %d rows, x in [%.2f, %.2f]; time limit %.0f sim s', n_rows, x_lo, x_hi, args.time_limit)
reason = 'time limit'
last_report = sim0
while not rospy.is_shutdown():
    time.sleep(0.5)
    t = rospy.get_time()
    if t - sim0 > args.time_limit:
        break
    if t - last_report > 30:
        last_report = t
        if traj:
            rospy.loginfo('[eval] sim t=%.0f s (RTF %.2f): robot at x=%.2f y=%.2f, rows entered %s',
                          t - sim0, (t - sim0) / (time.time() - wall0), traj[-1][1], traj[-1][2], state['row_seq'])
    if len(traj) > 10:
        tr = np.array(traj)
        recent = tr[tr[:, 0] > t - args.still_time]
        moved = np.hypot(recent[:, 1] - recent[0, 1], recent[:, 2] - recent[0, 2]).max() if len(recent) else 1
        if t - sim0 > args.still_time + 5 and moved < 0.02:
            done_all = n_rows - 1 in state['row_seq']
            reason = 'robot stopped after the last row' if done_all else 'robot stopped (stuck)'
            break
if rospy.is_shutdown() and reason == 'time limit':
    reason = 'interrupted (roslaunch shutdown)'
sim_dur = rospy.get_time() - sim0
wall_dur = time.time() - wall0

tr = np.array(traj) if traj else np.zeros((0, 4))
if not os.path.isdir(args.out):
    os.makedirs(args.out)
np.savetxt(os.path.join(args.out, 'trajectory.csv'), tr, delimiter=',', header='t,x,y,yaw', comments='')

# --- metrics -------------------------------------------------------------------------------------
dist, per_row_dist = [], {}
for t, x, y, yaw in tr:
    if not (x_lo + 0.3 < x < x_hi - 0.3):
        continue
    k = int(np.argmin(np.abs(row_y - y)))
    d = abs(row_y[k] - y)
    if d < half:
        dist.append(d)
        per_row_dist.setdefault(k, []).append(d)
dist = np.array(dist)

missed = []
for k in range(n_rows):
    c = crops[crops['row'] == k]
    if len(tr):
        dmin = np.array([np.min(np.hypot(tr[:, 1] - cx, tr[:, 2] - cy)) for cx, cy in zip(c['x'], c['y'])])
    else:
        dmin = np.full(len(c), np.inf)
    missed.append(int(np.sum(dmin > 0.10)))
visited = [m < 5 for m in missed]

# maneuvering length beyond the row ends (per end-of-row excursion)
excursions = []
if len(tr):
    outside = (tr[:, 1] > x_hi) | (tr[:, 1] < x_lo)
    i = 0
    while i < len(tr):
        if outside[i]:
            j = i
            while j < len(tr) and outside[j]:
                j += 1
            seg = tr[i:j]
            end = x_hi if seg[0, 1] > x_hi else x_lo
            if i > 0:   # ignore the start (robot is spawned before the field)
                excursions.append(float(np.max(np.abs(seg[:, 1] - end))))
            i = j
        else:
            i += 1

summary = {
    'rows': n_rows, 'row_y': [round(float(v), 3) for v in row_y], 'row_length_m': round(float(x_hi - x_lo), 2),
    'crops': int(len(crops)), 'row_sequence': state['row_seq'],
    'dist_mean_cm': round(100 * float(dist.mean()), 3) if len(dist) else None,
    'dist_std_cm': round(100 * float(dist.std()), 3) if len(dist) else None,
    'dist_max_cm': round(100 * float(dist.max()), 3) if len(dist) else None,
    'per_row_dist_mean_cm': {str(k): round(100 * float(np.mean(v)), 3) for k, v in sorted(per_row_dist.items())},
    'missed_crops_per_row': missed, 'missed_crops_avg': round(float(np.mean(missed)), 2),
    'visited_rows_pct': round(100.0 * sum(visited) / n_rows, 1),
    'end_of_row_excursions_m': [round(e, 2) for e in excursions],
    'sim_time_s': round(sim_dur, 1), 'wall_time_s': round(wall_dur, 1),
    'rtf': round(sim_dur / wall_dur, 3) if wall_dur > 0 else None, 'stop_reason': reason,
}
with open(os.path.join(args.out, 'summary.json'), 'w') as f:
    json.dump(summary, f, indent=2)

try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(crops['x'], crops['y'], 'g.', ms=4, label='crops')
    if len(tr):
        ax.plot(tr[:, 1], tr[:, 2], 'b-', lw=1, label='robot (ground truth)')
    ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.legend(loc='best')
    ax.set_title('visual-servoing crop-row navigation: %d/%d rows visited' % (sum(visited), n_rows))
    fig.tight_layout(); fig.savefig(os.path.join(args.out, 'trajectory.png'), dpi=120)
except Exception as e:  # plotting is optional
    print('[eval] plot failed: %s' % e)

print('[demo] ---------------------------------------------------------------')
print('[demo] field: %d straight rows, %.1f m long, row distance %s m, %d crops'
      % (n_rows, x_hi - x_lo, np.round(np.abs(np.diff(row_y)), 3).tolist(), len(crops)))
print('[demo] run: %.0f sim s in %.0f wall s (RTF %.2f), stop: %s' % (sim_dur, wall_dur, summary['rtf'] or 0, reason))
print('[demo] row sequence entered: %s' % state['row_seq'])
print('[demo] distance to crop row: %s +- %s cm (max %s cm)   [paper Table I: 0.65-0.87 +- 0.83-1.53 cm]'
      % (summary['dist_mean_cm'], summary['dist_std_cm'], summary['dist_max_cm']))
print('[demo] missed crops per row: %s (avg %.2f)   [paper: 2.17-4.38]' % (missed, summary['missed_crops_avg']))
print('[demo] visited rows: %d/%d = %.0f%%   [paper: 100%%]' % (sum(visited), n_rows, summary['visited_rows_pct']))
print('[demo] end-of-row maneuvering length beyond row end [m]: %s   [paper: ~1.3 m]' % summary['end_of_row_excursions_m'])
ok = all(visited)
print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
sys.stdout.flush()
