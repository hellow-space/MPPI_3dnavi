#!/usr/bin/env python3
"""Read-only bag/diagnostic analysis. No rclpy node, replay, or publishers."""
from pathlib import Path
from collections import Counter, defaultdict
import csv
import json
import math
import sqlite3
import struct

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

OUT = Path(__file__).resolve().parent
SNAPSHOTS = Path('/home/nvidia/fastlivo_timing/analysis_20261112_210002/input_snapshots')
BAG = Path('/home/nvidia/fastlivo_timing/imu_debug_20261112_210002/imu_debug_20261112_210002_0.db3')


def stats(values):
    a = np.asarray(values, dtype=float)
    a = np.sort(a[np.isfinite(a)])
    if not len(a):
        return dict(count=0)
    return dict(count=len(a), mean=float(a.mean()), min=float(a[0]),
                p50=float(a[math.ceil(.5*len(a))-1]),
                p95=float(a[math.ceil(.95*len(a))-1]),
                p99=float(a[math.ceil(.99*len(a))-1]), max=float(a[-1]))


def stamp(t):
    return t.sec + t.nanosec * 1e-9


def custom(raw):
    assert raw[:2] in (b'\x00\x01', b'\x00\x00')
    endian = '<' if raw[1] & 1 else '>'
    sec, ns, n = struct.unpack_from(endian+'iII', raw, 4)
    pos = 16+n
    off = 4+((pos-4+7)//8)*8
    base, num = struct.unpack_from(endian+'QI', raw, off)
    seq = struct.unpack_from(endian+'I', raw, off+16)[0]
    assert num == seq and 0 < num < 1000000
    # Some Fast-CDR builds retain final structure-alignment padding.
    assert 0 <= len(raw)-(off+20+(num-1)*20+19) <= 3
    offsets = np.ndarray((num,), dtype=endian+'u4', buffer=raw, offset=off+20, strides=(20,))
    return dict(header=sec+ns*1e-9, timebase=base*1e-9, points=num,
                span=float(offsets.max())*1e-9, last_offset=float(offsets[-1])*1e-9,
                offsets_backwards=int(np.sum(np.diff(offsets.astype(np.int64)) < 0)))


def timing(path):
    events = defaultdict(list)
    with path.open() as f:
        for r in csv.DictReader(f):
            assert None not in r and all(v is not None for v in r.values())
            row = {k: (v if k == 'event' else float(v)) for k, v in r.items()}
            events[r['event']].append(row)
    return events


def event_summary(events, frames=None):
    out = {}
    for name, rows in events.items():
        if frames is not None:
            rows = [r for r in rows if r['frame_id'] in frames]
        if not rows:
            continue
        out[name] = dict(duration_ms=stats([r['duration_ms'] for r in rows]),
                         statuses=dict(Counter(str(int(r['status'])) for r in rows)))
        for field in ['age_s', 'header_age_s', 'callback_gap_ms', 'imu_q', 'lidar_q', 'input_points', 'down_points', 'iterations']:
            vals = [r[field] for r in rows if math.isfinite(r[field]) and (r[field] >= 0 or field.endswith('age_s'))]
            if vals:
                out[name][field] = stats(vals)
    return out


def stream_summary(rows):
    h = np.array([r['header'] for r in rows]); a = np.array([r['arrival'] for r in rows])
    dh = np.diff(h); da = np.diff(a)
    return dict(count=len(rows), header_hz=float((len(h)-1)/(h[-1]-h[0])),
                recorder_hz=float((len(a)-1)/(a[-1]-a[0])),
                header_dt_ms=stats(dh*1000), recorder_dt_ms=stats(da*1000),
                recorder_header_age_ms=stats((a-h)*1000),
                header_nonincreasing=int(np.sum(dh<=0)),
                header_gaps_over_10ms=int(np.sum(dh>.010)), header_gaps_over_30ms=int(np.sum(dh>.030)))


def main():
    streams = defaultdict(list); logrows = []; transforms = defaultdict(list)
    con = sqlite3.connect('file:'+str(BAG)+'?mode=ro', uri=True)
    topics = {i: (n,t) for i,n,t in con.execute('SELECT id,name,type FROM topics')}
    types = {name:get_message(typ) for name,typ in topics.values()}
    validations = 0
    for tid, recv_ns, raw in con.execute('SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id'):
        name, typ = topics[tid]; recv = recv_ns*1e-9
        if name == '/livox/lidar':
            r = custom(raw); r['arrival'] = recv
            if validations < 3:
                m = deserialize_message(raw, types[name])
                assert m.point_num == r['points'] == len(m.points)
                assert abs(stamp(m.header.stamp)-r['header']) < 1e-6
                assert abs(max(p.offset_time for p in m.points)*1e-9-r['span']) < 1e-12
                assert m.points[-1].offset_time*1e-9 == r['last_offset']
                validations += 1
            streams[name].append(r)
            continue
        m = deserialize_message(raw, types[name])
        if name == '/livox/imu':
            streams[name].append(dict(arrival=recv, header=stamp(m.header.stamp),
                gyro=[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z],
                acc=[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z],
                orientation=[m.orientation.x,m.orientation.y,m.orientation.z,m.orientation.w]))
        elif name == '/aft_mapped_to_init':
            p=m.pose.pose
            streams[name].append(dict(arrival=recv,header=stamp(m.header.stamp),
                pos=[p.position.x,p.position.y,p.position.z],
                quat=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]))
        elif name in ['/tf','/tf_static']:
            for t in m.transforms:
                p=t.transform
                transforms[(t.header.frame_id,t.child_frame_id)].append(dict(
                    arrival=recv,header=stamp(t.header.stamp),
                    pos=[p.translation.x,p.translation.y,p.translation.z],
                    quat=[p.rotation.x,p.rotation.y,p.rotation.z,p.rotation.w]))
        elif name == '/rosout':
            logrows.append(dict(arrival=recv,stamp=stamp(m.stamp),level=m.level,node=m.name,
                                msg=m.msg,file=m.file,function=m.function,line=m.line))
    lo,hi=con.execute('SELECT min(timestamp)*1e-9,max(timestamp)*1e-9 FROM messages').fetchone()
    con.close()
    imu=streams['/livox/imu']; lidar=streams['/livox/lidar']; odom=streams['/aft_mapped_to_init']
    events=timing(SNAPSHOTS/'timing_with_bag.csv'); first=timing(SNAPSHOTS/'timing_first.csv')
    frames={r['frame_id'] for r in events['full_cycle'] if lo<=r['ros_s']<=hi and r['status']==1}
    result=dict(bag=str(BAG),bag_start_s=lo,bag_end_s=hi,bag_duration_s=hi-lo,
                parser_validated_against_ros_messages=validations,
                streams={n:stream_summary(rows) for n,rows in streams.items()},
                overlap_frames=len(frames),overlap_stages=event_summary(events,frames),
                first_run_stages=event_summary(first),second_run_stages=event_summary(events))
    for label,ev in [('first',first),('second',events)]:
        cycles=ev['full_cycle']; finite_ros=[r['ros_s'] for rs in ev.values() for r in rs if math.isfinite(r['ros_s'])]
        result[label+'_range']=dict(ros_min=min(finite_ros),ros_max=max(finite_ros),
            frames=len(cycles),duration_ms=stats([r['duration_ms'] for r in cycles]),
            success_frames=sum(r['status']==1 for r in cycles))
        slow=sorted(cycles,key=lambda r:r['duration_ms'],reverse=True)[:12]
        result[label+'_slowest_frames']=[dict(frame_id=int(r['frame_id']),ros_s=r['ros_s'],
            duration_ms=r['duration_ms'],age_s=r['age_s'],
            stages={k:next((s['duration_ms'] for s in rows if s['frame_id']==r['frame_id']),None)
                    for k,rows in ev.items() if k in ['process_imu','state_estimation','voxel_map_update',
                        'tf_broadcaster_create','tf_send','odom_send','odom_publish','lio_tail_console_and_file_io','post_map_publications']}) for r in slow]
    # Match identical sensor timestamps, independently of recorder arrival order.
    match_info={}; match_rows={}
    for topic,event in [('/livox/imu','imu_callback'),('/livox/lidar','lidar_callback'),('/aft_mapped_to_init','odom_publish')]:
        callbacks=sorted(events[event],key=lambda r:r['raw_stamp_s'])
        stamps=np.array([r['raw_stamp_s'] for r in callbacks])
        pairs=[]
        for r in streams[topic]:
            idx=int(np.searchsorted(stamps,r['header']))
            opts=[j for j in [idx-1,idx] if 0<=j<len(callbacks)]
            j=min(opts,key=lambda j:abs(stamps[j]-r['header']))
            if abs(stamps[j]-r['header'])<=2e-6:
                pairs.append((r,callbacks[j]))
        match_rows[topic]=pairs
        match_info[topic]=dict(matched=len(pairs),bag_messages=len(streams[topic]),
            max_stamp_error_us=max(abs(a['header']-b['raw_stamp_s'])*1e6 for a,b in pairs),
            callback_header_age_ms=stats([b['header_age_s']*1000 for a,b in pairs]),
            callback_minus_recorder_ms=stats([(b['ros_s']-a['arrival'])*1000 for a,b in pairs]),
            callback_duration_ms=stats([b['duration_ms'] for a,b in pairs]),
            callback_gap_ms=stats([b['callback_gap_ms'] for a,b in pairs]),
            statuses=dict(Counter(str(int(b['status'])) for a,b in pairs)))
    result['matched_inputs_outputs']=match_info
    result['lidar']=dict(points=stats([r['points'] for r in lidar]),
        scan_span_ms=stats([r['span']*1000 for r in lidar]),
        recorder_scan_end_age_ms=stats([(r['arrival']-r['header']-r['span'])*1000 for r in lidar]),
        callback_scan_end_age_ms=stats([(b['ros_s']-a['header']-a['span'])*1000 for a,b in match_rows['/livox/lidar']]),
        header_minus_timebase_abs_us=stats([abs(r['header']-r['timebase'])*1e6 for r in lidar]),
        raw_offsets_backwards=sum(r['offsets_backwards'] for r in lidar))
    gyro=np.array([r['gyro'] for r in imu]);acc=np.array([r['acc'] for r in imu])
    result['imu_values']=dict(nonfinite=int(np.sum(~np.isfinite(gyro))+np.sum(~np.isfinite(acc))),
        gyro_norm_rad_s=stats(np.linalg.norm(gyro,axis=1)),acc_norm_driver_units=stats(np.linalg.norm(acc,axis=1)),
        gyro_axis_max_abs=np.max(abs(gyro),axis=0).tolist(),acc_axis_max_abs=np.max(abs(acc),axis=0).tolist(),
        zero_orientation_count=int(sum(np.linalg.norm(r['orientation'])==0 for r in imu)))
    od_pairs=match_rows['/aft_mapped_to_init'];frame_ids={b['frame_id'] for a,b in od_pairs}
    odrows=[b for a,b in od_pairs]
    result['odometry_state_age_ms']=stats([r['age_s']*1000 for r in odrows])
    result['odometry_state_age_start_end_ms']=[odrows[0]['age_s']*1000,odrows[-1]['age_s']*1000]
    result['overlap_scan_end_dt_ms']=stats(np.diff([r['scan_end_s'] for r in odrows])*1000)
    result['matched_stages']=event_summary(events,frame_ids)
    wall_offset=np.median([r['ros_s']-r['start_steady_s'] for r in events['imu_callback'] if lo<=r['ros_s']<=hi])
    flushes=[r['duration_ms'] for r in events['diagnostic_flush'] if lo<=r['start_steady_s']+wall_offset<=hi]
    result['overlap_diagnostic_flush_ms']=stats(flushes)
    result['overlap_diagnostic_flush_total_ms']=sum(flushes)
    result['overlap_callback_gap_over_30ms']=sum(b['callback_gap_ms']>30 for a,b in match_rows['/livox/imu'])
    result['tf_chains']={f'{a}->{b}':dict(count=len(rows),header_dt_ms=stats(np.diff([r['header'] for r in rows])*1000)) for (a,b),rows in transforms.items()}
    tfmap={round(r['header']*1e6):r for r in transforms.get(('camera_init','aft_mapped'),[])}
    deltas=[]
    for o in odom:
        tf=tfmap.get(round(o['header']*1e6))
        if tf: deltas.append(float(np.linalg.norm(np.array(tf['pos'])-o['pos'])))
    result['tf_odom_position_difference_m']=stats(deltas)
    result['log_levels']=dict(Counter(str(r['level']) for r in logrows))
    result['warning_error_logs']=[r for r in logrows if r['level']>=30]
    result['log_nodes']=dict(Counter(r['node'] for r in logrows))
    result['laserMapping_log_templates']=dict(Counter(r['msg'].split(':')[0] for r in logrows if r['node']=='laserMapping'))
    # Serial callback stall: identify the immediately preceding successful frame
    # and check whether a full processing cycle fits in the callback gap.
    ordered=sorted(events['imu_callback'],key=lambda r:r['start_steady_s'])
    longgaps=[]
    cycles=events['full_cycle']
    for a,b in zip(ordered,ordered[1:]):
        if not lo<=b['ros_s']<=hi or b['callback_gap_ms']<=30: continue
        covered=[c for c in cycles if c['start_steady_s']<b['start_steady_s'] and
                 c['start_steady_s']+c['duration_ms']/1000>a['start_steady_s'] and
                 c['start_steady_s']+c['duration_ms']/1000<=b['start_steady_s']+.001]
        longgaps.append(dict(ros_s=b['ros_s'],gap_ms=b['callback_gap_ms'],
            cycles=[int(c['frame_id']) for c in covered],cycle_ms=sum(c['duration_ms'] for c in covered),
            overlap_ms=sum(max(0,min(b['start_steady_s'],c['start_steady_s']+c['duration_ms']/1000)-
                max(a['start_steady_s'],c['start_steady_s']))*1000 for c in covered)))
    result['long_callback_gaps']=longgaps
    # LIO attitude increments versus gyro integration on actual state timestamps.
    from scipy.spatial.transform import Rotation
    h=np.array([r['header'] for r in imu]);residuals=[]
    for (a,ca),(b,cb) in zip(od_pairs,od_pairs[1:]):
        t0,t1=ca['scan_end_s'],cb['scan_end_s']
        if not h[0]<=t0<t1<=h[-1]:continue
        ts=np.r_[t0,h[(h>t0)&(h<t1)],t1]
        gs=np.stack([np.interp(ts,h,gyro[:,i]) for i in range(3)],axis=1)
        dr=Rotation.identity()
        for g,dt in zip((gs[1:]+gs[:-1])/2,np.diff(ts)):
            dr=dr*Rotation.from_rotvec(g*dt)
        od=Rotation.from_quat(a['quat']).inv()*Rotation.from_quat(b['quat'])
        residuals.append(float((dr.inv()*od).magnitude()*180/math.pi))
    result['gyro_vs_lio_increment_residual_deg']=stats(residuals)
    (OUT/'metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    # Plots use only the common bag interval; no implication of a ground-truth path.
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(4,1,figsize=(12,11),sharex=True)
    ax[0].plot(h-lo,np.linalg.norm(gyro,axis=1),label='IMU gyro norm (rad/s)',lw=.8)
    ax[0].legend();ax[0].grid(alpha=.25)
    for topic,c in [('/livox/imu','C0'),('/livox/lidar','C1')]:
        pairs=match_rows[topic]
        ax[1].plot([a['header']-lo for a,b in pairs],[b['header_age_s']*1000 for a,b in pairs],'.',ms=2,label=topic+' callback header age',color=c)
    ax[1].set_ylabel('ms');ax[1].legend();ax[1].grid(alpha=.25)
    for name in ['full_cycle','process_imu','state_estimation','tf_broadcaster_create']:
        rows=[r for r in events[name] if r['frame_id'] in frames]
        wall_by_id={r['frame_id']:r['ros_s'] for r in events['full_cycle']}
        ax[2].plot([wall_by_id[r['frame_id']]-lo for r in rows],[r['duration_ms'] for r in rows],label=name,lw=.8)
    ax[2].set_ylabel('ms');ax[2].legend();ax[2].grid(alpha=.25)
    ax[3].plot([r['ros_s']-lo for r in odrows],[r['age_s']*1000 for r in odrows],label='state scan age at odom publish')
    ax[3].set_ylabel('ms');ax[3].set_xlabel('seconds from bag start');ax[3].legend();ax[3].grid(alpha=.25)
    fig.suptitle('Indoor handheld baseline: raw inputs and matched FAST-LIVO2 timings')
    fig.tight_layout();fig.savefig(OUT/'indoor_timing.png',dpi=150);plt.close(fig)
    # Store compact, verifiable matches without copying point clouds.
    with (OUT/'matched_odom.csv').open('w') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(['recorder_s','odom_header_s','frame_id','scan_end_s','state_age_ms'])
        for a,b in od_pairs:w.writerow([a['arrival'],a['header'],int(b['frame_id']),b['scan_end_s'],b['age_s']*1000])
    print('Wrote metrics.json, indoor_timing.png, matched_odom.csv')
    for k in ['streams','matched_inputs_outputs','overlap_stages','lidar','imu_values','odometry_state_age_ms','gyro_vs_lio_increment_residual_deg','warning_error_logs']:
        v=result[k]
        if k=='overlap_stages':v={n:s for n,s in v.items() if n in ['full_cycle','process_imu','state_estimation','tf_broadcaster_create','voxel_map_update','diagnostic_flush']}
        print(k,json.dumps(v,ensure_ascii=False))


if __name__ == '__main__':
    main()
