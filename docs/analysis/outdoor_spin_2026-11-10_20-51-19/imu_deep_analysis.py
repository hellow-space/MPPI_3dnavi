#!/usr/bin/env python3
"""Read-only reconstruction of scan age and IMU callback starvation.

No ROS initialization or replay. Copies volatile estimator logs once so a later
hardware startup cannot silently replace the evidence used in this analysis.
"""
import csv
import hashlib
import json
import pickle
import re
import shutil
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

OUT = Path(__file__).resolve().parent
SNAPSHOT = OUT/'imu_source_snapshot'
SNAPSHOT.mkdir(exist_ok=True)
LIO = Path('/home/nvidia/.ros/log/fastlivo_mapping_46350_1794314945517.log')
LOGDIR = Path('/home/nvidia/wsnew/ws_livox/src/FAST-LIVO2-master/Log')
sources = [LOGDIR/'mat_out.txt', LOGDIR/'imu.txt', LIO]
manifest = []
for src in sources:
    target = SNAPSHOT/src.name
    if not target.exists():
        shutil.copy2(src,target)
    manifest.append(dict(original=str(src),snapshot=str(target.relative_to(OUT)),
                         sha256=hashlib.sha256(target.read_bytes()).hexdigest(),bytes=target.stat().st_size))
(OUT/'imu_source_manifest.json').write_text(json.dumps(manifest,indent=2))

D = pickle.load(open('/tmp/mppi_outdoor_spin_20261110_data.pkl','rb'))
T0 = D['t0']/1e9
DURATION = (D['t1']-D['t0'])/1e9
odom = D['odom']
mat = np.loadtxt(SNAPSHOT/'mat_out.txt')
inertial = np.loadtxt(SNAPSHOT/'imu.txt')
full = {'imu':[],'lidar':[]}
counts = {s:0 for s in ['imu loop back','imu time stamp Jumps','lidar loop back','Received an empty point cloud']}
for line in (SNAPSHOT/LIO.name).open():
    m=re.search(r'\[(179\d+\.\d+)\]',line)
    if not m:
        continue
    wall=float(m[1])
    for key in counts:
        counts[key]+=key in line
    for key,name in [('get imu at time:','imu'),('Get LiDAR, its header time:','lidar')]:
        if key in line:
            full[name].append([wall,float(line.split(key)[1].split()[0])])
full={key:np.asarray(rows) for key,rows in full.items()}
origin=full['lidar'][0,1]


def stats(values):
    a=np.asarray(values);a=a[np.isfinite(a)]
    return dict(zip(['min','p50','p95','max'],map(float,np.percentile(a,[0,50,95,100])))) if len(a) else {}


def csvout(name,header,rows):
    with (OUT/name).open('w') as f:
        w=csv.writer(f);w.writerow(header);w.writerows(rows)


# Every recorded odom has a unique, consecutive state-log match. The full
# sequence match is stronger than choosing a convenient single stationary pose.
distance,indices=cKDTree(mat[:,4:7]).query(odom[:,2:5])
assert np.max(distance)<1e-5, 'Estimator log does not match this recording'
assert np.all(np.diff(indices)==1), 'State-log matches must be consecutive'
source_stamp=origin+mat[indices,0]
publish_stamp=T0+odom[:,1]
scan_age=publish_stamp-source_stamp

# Validate the relative-time origin with the first 1000 IMU integration stamps.
# mat_out/imu.txt share first_lidar_time in the estimator implementation.
targets=origin+inertial[:1000,0]
ri=np.searchsorted(full['imu'][:,1],targets)
ri=np.clip(ri,1,len(full['imu'])-1)
residual=np.minimum(np.abs(full['imu'][ri,1]-targets),np.abs(full['imu'][ri-1,1]-targets))
assert np.max(residual)<1e-5, 'Relative log origin is not supported by raw input timestamps'
csvout('processed_scan_age.csv',
       ['odom_receipt_s','odom_header_s','state_log_row_0_based','scan_source_s','publication_minus_scan_s','position_match_residual_m'],
       np.c_[odom[:,:2],indices,source_stamp-T0,scan_age,distance])

imu=full['imu'][(full['imu'][:,0]>=T0)&(full['imu'][:,0]<=T0+DURATION)].copy()
imu-=T0
gaps=np.diff(imu[:,0]);a,b=imu[:-1,0],imu[1:,0]
long=gaps>.03
# Use publication stamps (not recorder timestamps) to avoid attributing DDS
# recorder scheduling differences to the estimator's callback order.
idx=np.searchsorted(imu[:,0],odom[:,1])-1
valid=(idx>=0)&(idx<len(imu)-1)
oi=idx[valid]
csvout('imu_callback_gaps.csv',['previous_callback_s','next_callback_s','gap_s'],np.c_[a[long],b[long],gaps[long]])
cycle_rows=[]
for start,end in [(0,33.7),(33.7,130),(130,160),(160,200),(200,DURATION)]:
    sel=long&(a>=start)&(a<end)
    cycle_rows.append(dict(start_s=start,end_s=end,count=int(sel.sum()),
                           gap_s=stats(gaps[sel]),time_fraction=float(gaps[sel].sum()/(end-start))))

run_start=1794314945.1907365
run_rows=[]
for start,end in [(0,30),(30,60),(60,90),(90,120),(120,150),(150,180),
                  (180,240),(240,300),(300,390),(390,600),(600,800)]:
    x=full['imu'][(full['imu'][:,0]>=run_start+start)&(full['imu'][:,0]<run_start+end)]
    y=full['lidar'][(full['lidar'][:,0]>=run_start+start)&(full['lidar'][:,0]<run_start+end)]
    if len(x)<2:
        continue
    run_rows.append(dict(start_s=start,end_s=end,imu_callback_hz=float((len(x)-1)/np.ptp(x[:,0])),
                          imu_age_first_s=float(x[0,0]-x[0,1]),imu_age_last_s=float(x[-1,0]-x[-1,1]),
                          lidar_callback_hz=float(len(y)/(end-start))))
csvout('imu_full_run_windows.csv',list(run_rows[0]),[[r[k] for k in run_rows[0]] for r in run_rows])

inertial_summary=[]
for start,end,name in [(115,231,'stationary_source_interval'),(232,308,'moving_source_interval')]:
    x=inertial[(inertial[:,0]>=start)&(inertial[:,0]<end)]
    inertial_summary.append(dict(name=name,source_relative_to_first_lidar_s=[start,end],count=len(x),
        acceleration_norm_in_driver_units=stats(np.linalg.norm(x[:,4:7],axis=1)),
        angular_rate_norm_rad_s=stats(np.linalg.norm(x[:,1:4],axis=1))))

metrics=dict(
    matched_odom_count=len(odom),unique_consecutive_state_rows=[int(indices[0]),int(indices[-1])],
    position_match_residual_m=stats(distance),
    relative_time_origin_raw_imu_match_residual_s=stats(residual),
    processed_scan_age_s=stats(scan_age),processed_scan_age_first_last_s=scan_age[[0,-1]].tolist(),
    processed_scan_source_advance_s=float(source_stamp[-1]-source_stamp[0]),
    odom_header_advance_s=float(publish_stamp[-1]-publish_stamp[0]),
    callback_long_gap_count=int(long.sum()),callback_long_gap_s=stats(gaps[long]),
    fraction_of_imu_callback_window_inside_long_gaps=float(gaps[long].sum()/np.ptp(imu[:,0])),
    fraction_odom_publications_inside_long_callback_gaps=float(np.mean(gaps[oi]>.03)),
    previous_imu_callback_to_odom_publication_s=stats(odom[valid,1]-imu[oi,0]),
    odom_publication_to_next_imu_callback_s=stats(imu[oi+1,0]-odom[valid,1]),
    raw_imu_source_intervals_s=stats(np.diff(imu[:,1])),raw_source_backward_steps=int(np.sum(np.diff(imu[:,1])<0)),
    imu_messages_per_odom=float(len(imu)/len(odom)),
    full_run_warning_counts=counts,full_run_windows=run_rows,bag_window_gap_phases=cycle_rows,
    inertial_values=inertial_summary,
    caveats=[
      'Source scan timestamps are reconstructed from matching estimator logs and a verified shared time origin; logged text precision limits resolution to about 0.5 ms.',
      'Callback gaps are not a CPU profile: propagation, estimation, map update, publication, I/O, and OS scheduling cannot be separated from these gaps alone.',
      'No original driver publication times, DDS reader queue lengths, or Ethernet time_type were recorded; the upstream contribution is not uniquely isolated.',
      'imu.txt stores adjacent-sample averages used for propagation, not original raw IMU packets; nonzero acceleration/gyro is not a hardware calibration test.'
    ])
(OUT/'imu_deep_metrics.json').write_text(json.dumps(metrics,indent=2))

fig,axs=plt.subplots(3,1,figsize=(13,11))
x=full['imu']
axs[0].plot(x[:,0]-run_start,x[:,0]-x[:,1],lw=.8,label='IMU callback minus raw timestamp')
axs[0].axvspan(T0-run_start,T0+DURATION-run_start,color='green',alpha=.1,label='Recorded bag window')
axs[0].axvline(1794314995.651-run_start,color='purple',ls='--',lw=.8,label='Nav2 active')
axs[0].set_xlabel('Seconds from estimator process startup');axs[0].set_ylabel('Age (s)');axs[0].legend()
axs[0].set_title('The delay begins during startup and continues growing throughout the run')
axs[1].plot(imu[:,0],imu[:,0]-imu[:,1],label='IMU callback age',lw=.8)
axs[1].plot(odom[:,1],scan_age,label='Processed scan age reconstructed from matched state logs',lw=.8)
axs[1].set_xlabel('Seconds from first bag message');axs[1].set_ylabel('Age (s)');axs[1].legend()
axs[1].set_title('Fresh odometry publication stamps wrap old processed scans')
start,end=200,201.5
for aa,bb in zip(a[long],b[long]):
    if aa<end and bb>start:
        axs[2].axvspan(max(aa,start),min(bb,end),color='orange',alpha=.2)
k=(imu[:,0]>=start)&(imu[:,0]<end)
axs[2].vlines(imu[k,0],.8,1.2,color='blue',lw=.6,label='IMU callback entry')
k=(odom[:,1]>=start)&(odom[:,1]<end)
axs[2].plot(odom[k,1],np.zeros(k.sum()),'r|',ms=18,label='Odometry publication')
axs[2].set_yticks([0,1],['Odometry','IMU']);axs[2].set_xlim(start,end)
axs[2].set_xlabel('Seconds from first bag message');axs[2].legend(loc='upper center')
axs[2].set_title('IMU arrives at callbacks in bursts; shaded gaps exceed 30 ms (median 123 ms)')
for ax in axs:
    ax.grid(alpha=.25)
fig.tight_layout();fig.savefig(OUT/'imu_pipeline_evidence.png',dpi=160);plt.close(fig)
print(json.dumps(metrics,indent=2))
