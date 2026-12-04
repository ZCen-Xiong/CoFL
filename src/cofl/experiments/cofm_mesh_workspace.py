"""Named v2 collision reference: mesh metric intersected with task workspace.

The workspace is a shared task prior, not a physical wall or sensed obstacle.
PointTeacher already enforced these bounds; this wrapper makes full-proxy
execution and independent calibration obey the same boundary metric.
"""
from __future__ import annotations

import numpy as np


class WorkspaceBoundedRaster:
    def __init__(self,reference,bounds):
        self.reference=reference
        self.bounds=bounds

    def __getattr__(self,name):
        return getattr(self.reference,name)

    @property
    def free(self):
        raw=np.asarray(self.reference.free,dtype=bool)
        r=self.reference.resolution
        x=getattr(self.reference,'x_origin',0.)+np.arange(raw.shape[1])*r
        y=self.reference.y_min+np.arange(raw.shape[0])*r
        b=self.bounds
        mask=(x[None,:]>=b.xmin)&(x[None,:]<=b.xmax)&(y[:,None]>=b.ymin)&(y[:,None]<=b.ymax)
        return raw&mask

    def point_clearance(self,x,y):
        x,y=np.broadcast_arrays(np.asarray(x,dtype=float),np.asarray(y,dtype=float));b=self.bounds
        task=np.minimum.reduce([x-b.xmin,b.xmax-x,y-b.ymin,b.ymax-y])
        return np.minimum(self.reference.point_clearance(x,y),task)

    def rectangle_clearance(self,left,right,bottom,top):
        b=self.bounds
        task=np.minimum.reduce(np.broadcast_arrays(np.asarray(left)-b.xmin,b.xmax-np.asarray(right),
            np.asarray(bottom)-b.ymin,b.ymax-np.asarray(top)))
        return np.minimum(self.reference.rectangle_clearance(left,right,bottom,top),task)

    def is_free(self,points):
        p=np.asarray(points,dtype=float);b=self.bounds
        inside=(p[...,0]>=b.xmin)&(p[...,0]<=b.xmax)&(p[...,1]>=b.ymin)&(p[...,1]<=b.ymax)
        return self.reference.is_free(p)&inside
