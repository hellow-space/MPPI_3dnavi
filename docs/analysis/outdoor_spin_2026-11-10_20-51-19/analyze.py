#!/usr/bin/env python3
"""Offline evidence analysis. No ROS node, playback, or command publication."""
import csv
import json
import pickle
import re
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

OUT = Path(__file__).resolve().parent
D = pickle.load(open('/tmp/mppi_outdoor_spin_20261110_data.pkl', 'rb'))
NAV = Path('/home/nvidia/.ros/log/component_container_isolated_46866_1794314960317.log')
T0 = D['t0'] / 1e9
DURATION = (D['t1'] - D['t0']) / 1e9


def stats(v):
    v = np.asarray(v, dtype=float)
    v = v[np.isfinite(v)]
    if not len(v):
        return {}
    return dict(zip(['min', 'p50', 'p95', 'max'], map(float, np.percentile(v, [0, 50, 95, 100]))))


def csvout(name, columns, rows):
    with (OUT / name).open('w') as f:
        w = csv.writer(f)
        w.writerow(columns)
        w.writerows(rows)


def index_at(a, t):
    return np.clip(np.searchsorted(a[:, 0], t, side='right') - 1, 0, len(a) - 1)


A = D['tf'][('camera_init', 'aft_mapped')]
B = D['tf'][('map', 'camera_init')]
C = D['static'][('aft_mapped', 'base_link')]
bi = index_at(B, A[:, 0])
ra, rb, rc = Rotation.from_quat(A[:, 6:10]), Rotation.from_quat(B[bi, 6:10]), Rotation.from_quat(C[4:8])
xyz = rb.apply(ra.apply(C[:3]) + A[:, 2:5]) + B[bi, 2:5]
rot = rb * ra * rc
euler = rot.as_euler('ZYX')
yaw = np.unwrap(euler[:, 0])
pose = np.c_[A[:, 0], A[:, 1], xyz, yaw, euler[:, 1], euler[:, 2]]
raw, final = D['cmd']['/command/cmd_twist'], D['cmd']['/cmd_vel']
plans = D['paths']['/plan']
plan_times = np.array([p['t'] for p in plans])
assert all(p['frame'] == 'map' for p in plans)


def distance_to_segments(point, xy):
    if len(xy) < 2:
        return float(np.linalg.norm(point - xy[0]))
    a, ab = xy[:-1], np.diff(xy, axis=0)
    f = np.clip(np.sum((point-a)*ab, axis=1) / np.maximum(np.sum(ab*ab, axis=1), 1e-15), 0, 1)
    return float(np.min(np.linalg.norm(point - a - f[:, None]*ab, axis=1)))


path_error = np.full(len(pose), np.nan)
heading_error = np.full(len(pose), np.nan)
for i, row in enumerate(pose):
    j = np.searchsorted(plan_times, row[0], side='right') - 1
    if j < 0:
        continue
    xy = plans[j]['pts'][:, :2]
    path_error[i] = distance_to_segments(row[2:4], xy)
    nearest = np.argmin(np.linalg.norm(xy-row[2:4], axis=1))
    tangent = xy[min(nearest+8, len(xy)-1)] - xy[max(0, nearest-2)]
    heading_error[i] = np.arctan2(np.sin(np.arctan2(tangent[1], tangent[0])-row[5]),
                                 np.cos(np.arctan2(tangent[1], tangent[0])-row[5]))

timeline, counts = [], Counter()
for n, line in enumerate(NAV.open(), 1):
    m = re.search(r'\[(179\d+\.\d+)\]', line)
    if not m:
        continue
    t = float(m[1]) - T0
    if not 0 <= t <= DURATION:
        continue
    for s in ['Failed to make progress', 'Running spin', 'Running wait', 'Optimizer fail',
              'HeightJump unavailable', 'HeightJump TF', 'Control loop missed', 'Behavior Tree tick rate']:
        if s in line:
            counts[s] += 1
    if any(s in line for s in ['Received a goal', 'Begin navigating', 'Failed to make progress',
                               'Running spin', 'Turning ', 'Running wait', 'wait completed',
                               'Exceeded time allowance', 'Optimizer fail', 'HeightJump unavailable']):
        timeline.append(dict(t=t, line=n, text=line.strip()))

windows = [(0, 33.703, 'before_navigation'), (33.748, 53.749, 'follow_1'),
           (53.766, 73.767, 'follow_2'), (74.741, 94.742, 'follow_3'),
           (94.759, 114.810, 'follow_4'), (114.828, 124.848, 'spin_recovery'),
           (124.848, 129.918, 'wait_recovery'), (129.918, 160, 'follow_5a'),
           (160, 200, 'follow_5b'), (200, DURATION, 'follow_5c')]
segments = []
for start, end, name in windows:
    p = pose[(pose[:, 0] >= start) & (pose[:, 0] < end)]
    u = raw[(raw[:, 0] >= start) & (raw[:, 0] < end)]
    er = path_error[(pose[:, 0] >= start) & (pose[:, 0] < end)]
    segments.append(dict(name=name, start_s=start, end_s=end, pose_count=len(p),
        xy_span_m=np.ptp(p[:, 2:4], axis=0).tolist(),
        net_displacement_m=float(np.linalg.norm(p[-1, 2:4]-p[0, 2:4])),
        xy_path_length_m=float(np.linalg.norm(np.diff(p[:, 2:4], axis=0), axis=1).sum()),
        yaw_net_deg=float(np.rad2deg(p[-1, 5]-p[0, 5])),
        yaw_abs_deg=float(np.rad2deg(np.abs(np.diff(p[:, 5])).sum())),
        command_count=len(u), mean_vx_wz=u[:, [1,3]].mean(axis=0).tolist() if len(u) else None,
        command_interval_s=stats(np.diff(u[:, 0])) if len(u) else {},
        path_error_m=stats(er)))

# Explicitly compute pointwise 3x3 sampling used by HeightJumpCritic.
# GridMap column-major buffers: logical x/y indices run from +half length down.
offsets = np.array([(x, y) for x in [-.1, 0, .1] for y in [-.1, 0, .1]])


def neighborhood(g, points):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    samples = points[:, None, :] + offsets
    center = np.array(g['center'][:2])
    length = np.array(g['length'])
    size = np.rint(length/g['resolution']).astype(int)
    inside = np.all((-(samples-center-length/2) >= 0) & (-(samples-center-length/2) < length), axis=2)
    ix = (-((samples-length/2-center)/g['resolution'])).astype(int)
    if g['outer'] or g['inner']:
        ix = (ix + [g['outer'], g['inner']]) % size
    inside &= np.all((ix >= 0) & (ix < size), axis=2)
    ix = np.clip(ix, 0, size-1)
    layer = g['layers']['elevation'].reshape(tuple(size), order='F')
    z = layer[ix[:, :, 0], ix[:, :, 1]].copy()
    z[~inside] = np.nan
    known = np.isfinite(z)
    lo = np.min(np.where(known, z, np.inf), axis=1)
    hi = np.max(np.where(known, z, -np.inf), axis=1)
    jump = np.where(known.any(axis=1), hi-lo, 0)
    decisions = np.where(jump >= .3, 1, np.where(~inside.all(axis=1), 3, 0))
    # unknown_is_traversable=true was explicitly logged during this run.
    return decisions, jump, known.sum(axis=1)


terrain_rows = []
for g in D['terrain']:
    pi = index_at(pose, g['t'])
    p = pose[pi]
    z = g['layers']['elevation']
    dec, jump, known = neighborhood(g, p[None, 2:4])
    dist = np.arange(0, 2.51, .05)
    straight = p[None, 2:4] + dist[:, None]*np.array([np.cos(p[5]), np.sin(p[5])])
    sd, sj, sk = neighborhood(g, straight)
    j = np.searchsorted(plan_times, g['t'], side='right') - 1
    route_height_bad = route_outside = np.nan
    if j >= 0:
        xy = plans[j]['pts'][:, :2]
        near = np.argmin(np.linalg.norm(xy-p[2:4], axis=1))
        cum = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy[near:], axis=0), axis=1))]
        points = xy[near:][cum <= 2.5]
        pd, pj, pk = neighborhood(g, points)
        route_height_bad = np.mean(pd == 1)
        route_outside = np.mean(pd == 3)
    terrain_rows.append([g['t'],g['t']-g['stamp'],np.isfinite(z).mean(),dec[0],jump[0],known[0],
                         np.mean(sd==1),np.mean(sd==3),route_height_bad,route_outside])
terrain = np.array(terrain_rows)

# Derivatives describe LIO output, not independently measured chassis motion.
grid = np.arange(pose[0,0],pose[-1,0],.05)
pyaw = np.interp(grid,pose[:,0],pose[:,5])
observed_w = gaussian_filter1d(np.gradient(pyaw,.05),2)
observed_v = np.gradient(np.interp(grid,pose[:,0],pose[:,2]),.05)*np.cos(pyaw) + np.gradient(np.interp(grid,pose[:,0],pose[:,3]),.05)*np.sin(pyaw)
observed_v = gaussian_filter1d(observed_v,2)

lio = np.load(OUT/'lio_timing.npz')
lio_summary = {}
for k in lio.files:
    a = lio[k]
    lio_summary[k] = dict(n=len(a), values=stats(a[:,-1]))
    if k in ['imu','lidar']:
        lio_summary[k].update(first=a[0].tolist(),last=a[-1].tolist(),
            source_wall_slope=float(np.polyfit(a[:,0],a[:,1],1)[0]),
            callback_rate_hz=float((len(a)-1)/np.ptp(a[:,0])),
            source_interval_s=stats(np.diff(a[:,1])))

metrics = dict(duration_s=DURATION, nav_log=str(NAV), nav_counts=dict(counts),events=timeline,segments=segments,
    tf_map_camera_changes=np.ptp(B[:,2:],axis=0).tolist(),
    static_tf={str(k):v for k,v in D['static'].items()},
    total_xy_length_m=float(np.linalg.norm(np.diff(xyz[:,:2],axis=0),axis=1).sum()),
    total_xy_displacement_m=float(np.linalg.norm(xyz[-1,:2]-xyz[0,:2])),
    total_abs_yaw_deg=float(np.rad2deg(np.abs(np.diff(yaw)).sum())),
    pose_xyz_range=np.ptp(xyz,axis=0).tolist(),roll_pitch_deg=stats(np.rad2deg(np.abs(euler[:,1:])).ravel()),
    pose_step_m=stats(np.linalg.norm(np.diff(xyz,axis=0),axis=1)),
    odom_twist_all_zero=bool(np.all(D['odom'][:,6:]==0)),
    lio=lio_summary, terrain_age_s=stats(terrain[:,1]),terrain_known_fraction=stats(terrain[:,2]),
    robot_neighborhood_height_rejection_fraction=float(np.mean(terrain[:,3]==1)),
    robot_neighborhood_jump_m=stats(terrain[:,4]),
    route_height_rejection_fraction=stats(terrain[:,8]),
    direct_heading_height_rejection_fraction=stats(terrain[:,6]),
    path_error_m=stats(path_error),heading_error_deg=stats(np.rad2deg(np.abs(heading_error))),
    local_costmap_unique_values=sorted(set(int(v) for m in D['maps']['/local_costmap/costmap'] for v in np.unique(m['data']))),
    plan_count=len(plans),first_plan_start_end=plans[0]['pts'][[0,-1]].tolist(),
    last_plan_start_end=plans[-1]['pts'][[0,-1]].tolist(),
    plan_lengths_m=stats([np.linalg.norm(np.diff(p['pts'][:,:2],axis=0),axis=1).sum() for p in plans]))
(OUT/'metrics.json').write_text(json.dumps(metrics,indent=2))
csvout('pose.csv',['receipt_s','header_s','x_m','y_m','z_m','yaw_rad','pitch_rad','roll_rad','active_plan_error_m','heading_error_rad'],np.c_[pose,path_error,heading_error])
csvout('terrain.csv',['t_s','age_s','known_fraction','robot_decision','robot_jump_m','robot_known_9','forward_height_reject_fraction','forward_outside_fraction','route_height_reject_fraction','route_outside_fraction'],terrain)
csvout('phase_metrics.csv',list(segments[0]),[[s[k] for k in segments[0]] for s in segments])

fig,axs=plt.subplots(5,1,figsize=(14,15),sharex=True)
axs[0].plot(raw[:,0],raw[:,1],label='Nav command vx',lw=.7)
axs[0].plot(final[:,0],final[:,1],label='Final cmd_vel vx',lw=.7,alpha=.6)
axs[0].plot(grid,observed_v,label='LIO pose-derived vx',lw=1)
axs[0].set_ylabel('m/s');axs[0].legend(loc='upper left',ncol=3)
axs[1].plot(raw[:,0],raw[:,3],label='Nav command wz',lw=.7)
axs[1].plot(final[:,0],final[:,3],label='Final cmd_vel wz',lw=.7,alpha=.6)
axs[1].plot(grid,observed_w,label='LIO pose-derived wz',lw=1)
axs[1].set_ylabel('rad/s');axs[1].legend(loc='upper left',ncol=3)
axs[2].plot(pose[:,0],xyz[:,0]-xyz[0,0],label='x relative')
axs[2].plot(pose[:,0],xyz[:,1]-xyz[0,1],label='y relative')
axs[2].plot(pose[:,0],path_error,label='active plan distance')
axs[2].set_ylabel('m');axs[2].legend(loc='upper left',ncol=3)
axs[3].plot(lio['imu'][:,0],lio['imu'][:,2],label='IMU callback minus raw stamp')
axs[3].plot(lio['lidar'][:,0],lio['lidar'][:,2],label='LiDAR callback minus raw stamp')
axs[3].set_ylabel('s');axs[3].legend(loc='upper left')
axs[4].plot(terrain[:,0],terrain[:,2],label='Elevation finite fraction')
axs[4].plot(terrain[:,0],terrain[:,8],label='Next 2.5m route height rejection fraction')
axs[4].set_ylabel('fraction');axs[4].set_xlabel('Seconds from first bag message');axs[4].legend(loc='upper left')
for ax in axs:
    ax.axvline(33.703,color='k',ls='--',lw=.8)
    ax.axvspan(114.828,124.848,color='orange',alpha=.2)
    ax.grid(alpha=.25)
fig.suptitle('Outdoor navigation: commands, LIO output, sensor timing, terrain\nDashed: goal accepted; orange: explicit spin recovery')
fig.tight_layout();fig.savefig(OUT/'timing_and_motion.png',dpi=160);plt.close(fig)

fig,ax=plt.subplots(figsize=(10,10))
for i in np.linspace(0,len(plans)-1,8,dtype=int):
    xy=plans[i]['pts'][:,:2];ax.plot(xy[:,0],xy[:,1],color='gray',alpha=.35,lw=.8)
xy=plans[0]['pts'][:,:2];ax.plot(xy[:,0],xy[:,1],'r--',label='First global plan')
s=ax.scatter(xyz[:,0],xyz[:,1],c=pose[:,0],s=4,cmap='viridis',label='LIO / TF trajectory')
fig.colorbar(s,ax=ax,label='Bag time (s)')
for t in [0,34,74,115,130,160,200,250]:
    i=index_at(pose,t);ax.annotate(f'{t}s',xyz[i,:2],xytext=(5,5),textcoords='offset points')
ax.plot(xyz[0,0],xyz[0,1],'ko',label='Start');ax.plot(xy[-1,0],xy[-1,1],'r*',ms=14,label='Goal')
ax.set_aspect('equal');ax.grid(alpha=.3);ax.legend();ax.set_xlabel('map x (m)');ax.set_ylabel('map y (m)')
ax.set_title('Full 3D TF composition projected into map XY')
fig.tight_layout();fig.savefig(OUT/'trajectory.png',dpi=160);plt.close(fig)
print(json.dumps(metrics,indent=2))
