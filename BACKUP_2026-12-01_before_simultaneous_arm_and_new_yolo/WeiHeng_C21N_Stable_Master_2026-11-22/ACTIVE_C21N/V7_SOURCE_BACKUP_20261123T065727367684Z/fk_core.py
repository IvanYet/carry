#!/usr/bin/env python3
"""URDF kinematics shared by the read-only offline checker (no motor access)."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

JOINTS=('base_joint','joint_1','joint_2','joint_3','joint_4')

class Chain:
    def __init__(self,urdf):
        root=(ET.fromstring(urdf) if isinstance(urdf,str) and urdf.lstrip().startswith('<') else ET.parse(str(urdf)).getroot())
        mapping={e.attrib['name']: e for e in root.findall('joint')}
        self.entries=[]
        for name in list(JOINTS)+['gripper_mount']:
            if name not in mapping:raise RuntimeError('Missing URDF joint '+name)
            j=mapping[name]
            p=j.find('parent').get('link');c=j.find('child').get('link')
            prev='base_link' if not self.entries else self.entries[-1][2]
            if p!=prev:raise RuntimeError(f'URDF joint graph broken at {name}: parent {p}, expected {prev}')
            origin=j.find('origin');xyz=[float(v) for v in (origin.get('xyz','0 0 0').split())];rpy=[float(v) for v in (origin.get('rpy','0 0 0').split())]
            axis=j.find('axis')
            ax=np.array([float(v) for v in axis.get('xyz').split()]) if axis is not None else np.array([0.,0.,1.]); ax=ax/np.linalg.norm(ax)
            self.entries.append((name,p,c,np.array(xyz),Rotation.from_euler('xyz',rpy).as_matrix(),ax,j.get('type')))

    def fk(self,q):
        T=np.eye(4)
        for i,(name,parent,child,xyz,rot,axis,kind) in enumerate(self.entries):
            X=np.eye(4);X[:3,:3]=rot;X[:3,3]=xyz;T=T@X
            if kind in ('revolute','continuous'):
                X=np.eye(4);X[:3,:3]=Rotation.from_rotvec(axis*q[i]).as_matrix();T=T@X
            elif kind=='prismatic':
                X=np.eye(4);X[:3,3]=axis*q[i];T=T@X
            elif kind!='fixed':raise RuntimeError('Unsupported URDF joint type '+str(kind))
        return T
    def proxy(self,q):
        T=self.fk(q); return T[:3,3]+T[:3,:3]@np.array([0.,0.,.1375])
