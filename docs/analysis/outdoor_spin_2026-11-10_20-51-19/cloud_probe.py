#!/usr/bin/env python3
"""Sample recorded point clouds and render elevation snapshots offline."""
import csv
import json
import pickle
import sqlite3
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

OUT=Path(__file__).resolve().parent
D=pickle.load(open('/tmp/mppi_outdoor_spin_20261110_data.pkl','rb'))
pose=np.loadtxt(OUT/'pose.csv',delimiter=',',skiprows=1)
B=D['tf'][('map','camera_init')]
con=sqlite3.connect(f"file:{next(Path(D['bag']).glob('*.db3'))}?mode=ro",uri=True)
tid=con.execute("select id from topics where name='/cloud_registered'").fetchone()[0]
ids=con.execute('select id,timestamp from messages where topic_id=? order by timestamp',(tid,)).fetchall()
rows=[]
cache={}
for k in np.linspace(0,len(ids)-1,80,dtype=int):
    mid,stamp=ids[k];t=(stamp-D['t0'])/1e9
    msg=deserialize_message(con.execute('select data from messages where id=?',(mid,)).fetchone()[0],PointCloud2)
    fields={f.name:f for f in msg.fields}
    dtype=np.dtype({'names':['x','y','z'],'formats':['<f4']*3,
                    'offsets':[fields[n].offset for n in ['x','y','z']],'itemsize':msg.point_step})
    a=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.row_step,msg.point_step))
    xyz=np.column_stack([a[n].ravel() for n in ['x','y','z']])
    valid=np.isfinite(xyz).all(axis=1);xyz=xyz[valid]
    bi=np.clip(np.searchsorted(B[:,0],t,side='right')-1,0,len(B)-1)
    assert msg.header.frame_id=='camera_init'
    world=Rotation.from_quat(B[bi,6:10]).apply(xyz)+B[bi,2:5]
    pi=np.clip(np.searchsorted(pose[:,0],t,side='right')-1,0,len(pose)-1)
    p=pose[pi]
    local=world-p[2:5]
    roi=(np.abs(local[:,:2])<3.5).all(axis=1)
    height_band=roi&(local[:,2]>=-.8)&(local[:,2]<=.2)
    occupied=len(np.unique(np.floor(local[height_band,:2]/.1).astype(int),axis=0))
    # A geometric proxy only: local surface-normal diversity in the registered cloud.
    near=world[np.linalg.norm(local,axis=1)<15]
    if len(near)>1500:
        near=near[np.linspace(0,len(near)-1,1500,dtype=int)]
    ne=np.full(3,np.nan);planar=np.nan
    if len(near)>30:
        tree=cKDTree(near);dist,ind=tree.query(near,k=15)
        neighbors=near[ind];centered=neighbors-neighbors.mean(axis=1,keepdims=True)
        cov=np.einsum('nki,nkj->nij',centered,centered)/15
        vals,vecs=np.linalg.eigh(cov)
        good=(vals[:,0]/np.maximum(vals.sum(axis=1),1e-9)<.03)&(dist[:,-1]<1)
        planar=np.mean(good)
        normals=vecs[good,:,0]
        if len(normals)>3:
            ne=np.linalg.eigvalsh(normals.T@normals/len(normals))
    rows.append([t,msg.width*msg.height,1-valid.mean(),roi.sum(),height_band.sum(),occupied,
                 np.percentile(local[:,2],10),np.percentile(local[:,2],50),np.percentile(local[:,2],90),
                 planar,*ne])
    cache[t]=local
with (OUT/'cloud_samples.csv').open('w') as f:
    w=csv.writer(f);w.writerow(['t_s','points','invalid_fraction','roi_7m_points','height_band_points','height_band_10cm_cells',
                               'relative_z_p10','relative_z_p50','relative_z_p90','planar_neighbor_fraction',
                               'normal_diversity_eigen_min','normal_diversity_eigen_mid','normal_diversity_eigen_max']);w.writerows(rows)
rows=np.array(rows)
summary={name:dict(zip(['min','p50','p95','max'],map(float,np.percentile(rows[:,i],[0,50,95,100]))))
         for i,name in [(1,'points'),(3,'roi_points'),(4,'height_band_points'),(5,'height_band_cells'),(10,'normal_min_eigen')]}
summary['invalid_fraction_max']=float(rows[:,2].max())
(OUT/'cloud_metrics.json').write_text(json.dumps(summary,indent=2))

fig,axs=plt.subplots(2,3,figsize=(16,10))
for ax,t in zip(axs.flat,[34,70,115,150,200,250]):
    g=min(D['terrain'],key=lambda g:abs(g['t']-t))
    res=g['resolution'];size=np.rint(np.array(g['length'])/res).astype(int)
    assert not(g['outer'] or g['inner'])
    z=g['layers']['elevation'].reshape(tuple(size),order='F')
    x=g['center'][0]+g['length'][0]/2-(np.arange(size[0])+.5)*res
    y=g['center'][1]+g['length'][1]/2-(np.arange(size[1])+.5)*res
    X,Y=np.meshgrid(x,y,indexing='ij')
    pi=np.clip(np.searchsorted(pose[:,0],t,side='right')-1,0,len(pose)-1);p=pose[pi]
    s=ax.pcolormesh(X,Y,z-p[4],shading='nearest',vmin=-.7,vmax=.7,cmap='terrain')
    plans=[q for q in D['paths']['/plan'] if q['t']<=t]
    if plans:
        xy=plans[-1]['pts'][:,:2];ax.plot(xy[:,0],xy[:,1],'r-',lw=1)
    ax.plot(p[2],p[3],'ko',ms=5)
    ax.arrow(p[2],p[3],.5*np.cos(p[5]),.5*np.sin(p[5]),width=.025,color='k')
    ax.set_xlim(x.min(),x.max());ax.set_ylim(y.min(),y.max());ax.set_aspect('equal')
    ax.set_title(f'{t}s | finite {np.isfinite(z).mean():.1%}');ax.set_xlabel('map x');ax.set_ylabel('map y')
fig.colorbar(s,ax=axs.ravel().tolist(),label='Elevation relative to base_link (m)',shrink=.8)
fig.suptitle('Recorded elevation and current global plan; white cells have no finite height')
fig.savefig(OUT/'terrain_snapshots.png',dpi=160);plt.close(fig)
fig,axs=plt.subplots(1,3,figsize=(15,5))
for ax,t in zip(axs,[10,120,240]):
    key=min(cache,key=lambda s:abs(s-t));a=cache[key]
    keep=(np.abs(a[:,:2])<5).all(axis=1)&(a[:,2]>-1)&(a[:,2]<2)
    ax.scatter(a[keep,0],a[keep,1],c=a[keep,2],s=.3,cmap='terrain',vmin=-.7,vmax=.7)
    ax.set_aspect('equal');ax.set_title(f'{key:.1f}s | cloud around reported base');ax.set_xlabel('map-axis dx (m)');ax.set_ylabel('map-axis dy (m)')
fig.tight_layout();fig.savefig(OUT/'cloud_snapshots.png',dpi=160);plt.close(fig)
print(json.dumps(summary,indent=2))
