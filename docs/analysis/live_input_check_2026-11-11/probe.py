#!/usr/bin/env python3
"""Read-only live timing probe: decode CDR headers without Python point objects.

Run in the same ROS environment/domain as the sensors. No publishers or services.
CustomPoint CDR layout is checked against point_num and serialized length.
"""
import argparse
import json
import struct
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--seconds',type=float,default=16)
parser.add_argument('--output',type=Path)
args=parser.parse_args()
assert args.seconds>0
rclpy.init()
node=rclpy.create_node('read_only_livox_timestamp_probe')
rows={};scans=[];decode_errors=[]


def receive(topic,raw):
    now_ns=time.time_ns()
    if raw[:2] not in [b'\x00\x01',b'\x00\x00']:
        decode_errors.append('Unsupported CDR encapsulation: '+raw[:4].hex())
        return
    endian='<' if raw[1]&1 else '>'
    sec,ns=struct.unpack_from(endian+'iI',raw,4)
    stamp_ns=sec*1_000_000_000+ns
    rows[topic].append([now_ns*1e-9,stamp_ns*1e-9,(now_ns-stamp_ns)*1e-9])
    if topic!='/livox/lidar':
        return
    try:
        fl=struct.unpack_from(endian+'I',raw,12)[0]
        pos=16+fl
        off=4+((pos-4+7)//8)*8
        base,num=struct.unpack_from(endian+'QI',raw,off)
        seq=struct.unpack_from(endian+'I',raw,off+16)[0]
        assert seq==num and 0<num<1_000_000
        assert off+20+(num-1)*20+19<=len(raw)
        offsets=np.ndarray((num,),dtype=endian+'u4',buffer=raw,offset=off+20,strides=(20,))
        span_ns=int(offsets.max())
        scans.append([num,span_ns*1e-9,(now_ns-base-span_ns)*1e-9,(base-stamp_ns)*1e-9])
    except (AssertionError,ValueError,struct.error) as e:
        decode_errors.append(type(e).__name__+': '+str(e))


def summary():
    result={}
    for topic,vals in rows.items():
        if not vals:
            continue
        a=np.asarray(vals)
        result[topic]=dict(count=len(a),receiving_hz=float((len(a)-1)/np.ptp(a[:,0])) if len(a)>1 else None,
            header_age_s=dict(zip(['min','p50','p95','max'],map(float,np.percentile(a[:,2],[0,50,95,100])))))
    if scans:
        a=np.asarray(scans)
        result['lidar_scan']=dict(points_p50=float(np.median(a[:,0])),span_s_p50=float(np.median(a[:,1])),
            end_age_s=dict(zip(['min','p50','p95','max'],map(float,np.percentile(a[:,2],[0,50,95,100])))),
            header_minus_timebase_abs_s_max=float(np.max(np.abs(a[:,3]))))
    result['decode_errors']=decode_errors[:5]
    result['clock']='Host system wall clock; for live sensors, not unsynchronized historical playback'
    return result


for topic,typename in [('/livox/imu','sensor_msgs/msg/Imu'),('/livox/lidar','livox_ros_driver2/msg/CustomMsg'),
                       ('/aft_mapped_to_init','nav_msgs/msg/Odometry')]:
    rows[topic]=[]
    # Keep all lightweight IMU callbacks during ordinary scheduler jitter; use
    # latest-only for large clouds so this probe cannot retain a long cloud queue.
    qos=QoSProfile(depth=64 if topic=='/livox/imu' else 1,
                   reliability=ReliabilityPolicy.BEST_EFFORT,
                   history=HistoryPolicy.KEEP_LAST,durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(get_message(typename),topic,lambda raw,t=topic:receive(t,raw),qos,raw=True)
start=time.monotonic()
next_report=start+4
while rclpy.ok() and time.monotonic()-start<args.seconds:
    rclpy.spin_once(node,timeout_sec=.05)
    if time.monotonic()>=next_report:
        print(json.dumps(summary(),ensure_ascii=False),flush=True)
        next_report+=4
result=summary()
if args.output:
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2))
node.destroy_node()
rclpy.shutdown()
