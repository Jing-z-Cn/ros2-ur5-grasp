"""Numerical IK from the installed official URDF; bounded teaching scene only.
No collision planner: do not use these paths on hardware or arbitrary scenes.
"""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

class Kinematics:
    def __init__(self, xml):
        joints = {j.find('child').get('link'): j for j in ET.fromstring(xml).findall('joint')}
        chain=[]; link='grasp_tcp'
        while link != 'world':
            j=joints[link]; chain.insert(0,j); link=j.find('parent').get('link')
        self.chain=[]; self.names=[]
        for j in chain:
            o=j.find('origin'); t=np.eye(4)
            if o is not None:
                t[:3,3]=np.fromstring(o.get('xyz','0 0 0'),sep=' ')
                t[:3,:3]=Rotation.from_euler('xyz',np.fromstring(o.get('rpy','0 0 0'),sep=' ')).as_matrix()
            moving=j.get('type')=='revolute'
            if moving: self.names.append(j.get('name'))
            self.chain.append((t,moving))
    def forward(self,q):
        t=np.eye(4); i=0
        for origin,moving in self.chain:
            t=t@origin
            if moving:
                r=np.eye(4); r[:3,:3]=Rotation.from_rotvec([0,0,q[i]]).as_matrix(); t=t@r; i+=1
        return t
    def solve(self,xyz,seed):
        target=Rotation.from_euler('x',np.pi).as_matrix()
        def error(q):
            t=self.forward(q)
            return np.r_[t[:3,3]-xyz, Rotation.from_matrix(target.T@t[:3,:3]).as_rotvec()*.25]
        result=least_squares(error,seed,bounds=(-np.pi*np.ones(6),np.pi*np.ones(6)),max_nfev=300)
        if np.linalg.norm(error(result.x))>.001: raise ValueError('Target unreachable with this IK seed')
        return result.x
