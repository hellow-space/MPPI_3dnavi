#!/usr/bin/env python3
"""Parse original process logs and compare timings without any ROS node."""
import csv
import json
import pickle
import re
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import gaussian_filter1d

OUT = Path(__file__).resolve().parent
D = pickle.load(open('/tmp/mppi_outdoor_spin_20261110_data.pkl', 'rb'))
T0 = D['t0']/1e9
DURATION = (D['t1']-D['t0'])/1e9
LIO = Path('/home/nvidia/.ros/log/fastlivo_mapping_46350_1794314945517.log')
data = {key: [] for key in ['imu','lidar','mismatch','hard']}
corrections = []
latest_lidar = latest_imu = None
for line in LIO.open():
    m = re.search(r'\[(179\d+\.\d+)\]',line)
    if not m:
        continue
    wall = float(m[1])
    for key,name in [('get imu at time:','imu'),('Get LiDAR, its header time:','lidar'),
                     ('delta time:','mismatch'),('lag is','hard')]:
        if key not in line:
            continue
        value = float(line.split(key)[1].split()[0])
        if name=='lidar':latest_lidar=value
        if name=='imu':latest_imu=value
        if not T0 <= wall <= T0+DURATION:
            continue
        data[name].append([wall-T0,value-T0,wall-value] if name in ['imu','lidar'] else [wall-T0,value])
        if name=='mismatch' and latest_lidar is not None and latest_imu is not None:
            corrections.append(latest_lidar-value-latest_imu)
data={key:np.asarray(a) for key,a in data.items()}
np.savez_compressed(OUT/'lio_timing.npz',**data)
for key,a in data.items():
    with (OUT/f'{key}_log_timing.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['callback_s','raw_stamp_relative_s','callback_minus_raw_stamp_s'] if key in ['imu','lidar'] else ['callback_s','value_s']);w.writerows(a)
if not (OUT/'pose.csv').exists():
    print('Parsed logs; run analyze.py, then rerun timing_probe.py for alignment plots.')
    raise SystemExit(0)

p=np.loadtxt(OUT/'pose.csv',delimiter=',',skiprows=1)
raw,final=D['cmd']['/command/cmd_twist'],D['cmd']['/cmd_vel']
q=D['paths']['/plan'][0]['pts'][:,:2]


def dist(pt):
    a=q[:-1];ab=np.diff(q,axis=0)
    f=np.clip(((pt-a)*ab).sum(axis=1)/(ab*ab).sum(axis=1),0,1)
    return np.linalg.norm(pt-a-f[:,None]*ab,axis=1).min()


er=np.array([dist(r[2:4]) for r in p])
u=raw[(raw[:,0]>33.748)&~((raw[:,0]>114.8)&(raw[:,0]<129.92))]
dt=np.diff(u[:,0]);dt=dt[dt<.2]
initial=p[p[:,0]<144];moving=p[p[:,0]>=145]
additional=dict(
    initial_pose_span_xyz_m=np.ptp(initial[:,2:5],axis=0).tolist(),
    initial_yaw_span_deg=float(np.rad2deg(np.ptp(initial[:,5]))),
    first_xy_departure_over_5cm_s=float(p[np.linalg.norm(p[:,2:4]-p[0,2:4],axis=1)>.05][0,0]),
    moving_net_displacement_m=float(np.linalg.norm(moving[-1,2:4]-moving[0,2:4])),
    moving_xy_length_m=float(np.linalg.norm(np.diff(moving[:,2:4],axis=0),axis=1).sum()),
    goal_start_end_distance_m=np.linalg.norm(p[[0,-1],2:4]-q[-1],axis=1).tolist(),
    frozen_first_plan_error_m=dict(zip(['p50','p95','max'],np.percentile(er[p[:,0]>=33.7],[50,95,100]).tolist())),
    follow_command_active_rate_hz=float(1/dt.mean()),
    follow_command_interval_s=dict(zip(['p50','p95','max'],np.percentile(dt,[50,95,100]).tolist())),
    follow_gap_over_100ms_count=int(np.sum(dt>.1)),
    final_command_zero_before_navigation=bool(np.all(final[final[:,0]<33.69,1:]==0)),
    final_nonzero_before_navigation_count=int(np.sum(np.any(final[final[:,0]<33.69,1:]!=0,axis=1))),
    imu_raw_to_warning_corrected_stamp_difference_s_max=float(np.abs(corrections).max()),
    approximate_scan_backlog_growth_s=float(DURATION-(len(D['odom'])-1)*.1))
(OUT/'additional_metrics.json').write_text(json.dumps(additional,indent=2))

t=np.arange(145,256,.05)
w=gaussian_filter1d(np.gradient(np.interp(t,p[:,0],p[:,5]),.05),3)
imu=data['imu'];ii=np.maximum(np.searchsorted(imu[:,0],t,side='right')-1,0)
measurement_proxy=imu[ii,1]


def zoh(at):
    return final[np.clip(np.searchsorted(final[:,0],at,side='right')-1,0,len(final)-1),3]


current,warped=zoh(t),zoh(measurement_proxy)
alignment=dict(current_time_correlation=float(np.corrcoef(w,current)[0,1]),
    source_time_proxy_correlation=float(np.corrcoef(w,warped)[0,1]),
    caveat='Latest received IMU timestamp is a proxy, not the logged processed-scan stamp. Missing chassis mode and ground truth prevent a calibrated delay or unique causal attribution.',
    landmarks=[])
for source in [94,114.828,124.848,129.918,145,160]:
    i=np.argmin(np.abs(imu[:,1]-source))
    alignment['landmarks'].append(dict(source_s=source,callback_s=float(imu[i,0]),age_s=float(imu[i,2])))
for start,end in [(114.828,124.848),(174.5951,189.2088)]:
    alignment.setdefault('yaw_windows',[]).append(dict(start_s=start,end_s=end,
        delta_deg=float(np.rad2deg(np.diff(np.interp([start,end],p[:,0],p[:,5])))[0])))
(OUT/'alignment_metrics.json').write_text(json.dumps(alignment,indent=2))
np.savetxt(OUT/'time_alignment_exploratory.csv',np.c_[t,measurement_proxy,w,current,warped],delimiter=',',
           header='receipt_s,latest_imu_raw_source_s,lio_wz_wall_rad_s,cmd_wz_current,cmd_wz_at_imu_source',comments='')
fig,axs=plt.subplots(2,1,figsize=(12,7),sharex=True)
axs[0].plot(t,w,label='LIO output yaw rate (receipt time)')
axs[0].plot(t,current,label='Command at current receipt time',alpha=.7,lw=.8)
axs[0].set_title('Same receipt time: correlation -0.55')
axs[1].plot(t,w,label='LIO output yaw rate (receipt time)')
axs[1].plot(t,warped,label='Command selected by latest IMU raw timestamp',alpha=.7,lw=.8)
axs[1].axvspan(174.5951,189.2088,color='orange',alpha=.2)
axs[1].set_title('Exploratory source-time alignment: correlation +0.46; not a calibrated chassis delay')
for ax in axs:
    ax.grid(alpha=.3);ax.legend();ax.set_ylabel('rad/s')
axs[1].set_xlabel('Seconds from first bag message')
fig.tight_layout();fig.savefig(OUT/'time_alignment_exploratory.png',dpi=160);plt.close(fig)
print(json.dumps({'additional':additional,'alignment':alignment},indent=2))
