"""Measured-depth-only height-band occupancy; no GT/navmesh dependencies.

Depth is metric optical-Z, not normalized or Euclidean range. Coordinates are
planning X-forward/Y-left/Z-up and world SE(2). Single-frame is the primary
baseline; merging maps is an explicitly different observation-history budget.
"""
from dataclasses import dataclass, asdict
import json
import math
from pathlib import Path
import time
import numpy as np

from cofl.planning.configuration_field import Box2D, PlanarWorld
from cofl.planning.narrow import GroundRaster

UNKNOWN, FREE, OCCUPIED = -1, 0, 1


@dataclass(frozen=True)
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    near_m: float = .05
    far_m: float = 15.

    @classmethod
    def from_hfov(cls, width=320, height=240, hfov_deg=90., near_m=.05, far_m=15.):
        if not 0 < hfov_deg < 180:
            raise ValueError('HFOV must lie between0 and180 degrees')
        focal = width/(2*math.tan(math.radians(hfov_deg)/2))
        return cls(width, height, focal, focal, width/2, height/2, near_m, far_m)

    def __post_init__(self):
        if self.width<1 or self.height<1 or min(self.fx,self.fy,self.near_m)<=0 or self.far_m<=self.near_m:
            raise ValueError('Invalid pinhole intrinsics/clipping planes')
        if not all(math.isfinite(v) for v in asdict(self).values()):
            raise ValueError('Intrinsics must be finite')


@dataclass(frozen=True)
class MappingConfig:
    resolution_m: float = .025
    radius_m: float = 3.
    band_min_m: float = .15
    band_max_m: float = .25
    vertical_resolution_m: float = .025
    unknown_policy: str = 'blocked'

    def __post_init__(self):
        numeric = (self.resolution_m,self.radius_m,self.band_min_m,self.band_max_m,self.vertical_resolution_m)
        if not all(math.isfinite(v) for v in numeric) or min(self.resolution_m,self.radius_m,self.vertical_resolution_m)<=0:
            raise ValueError('Finite positive mapping grid/range required')
        if self.band_max_m<=self.band_min_m or self.unknown_policy not in ('blocked','optimistic'):
            raise ValueError('Positive height band and explicit unknown policy required')
        bins=(self.band_max_m-self.band_min_m)/self.vertical_resolution_m
        if not np.isclose(bins,round(bins),atol=1e-8) or bins<1:
            raise ValueError('Height band must contain an integer number of vertical bins')


class TranslatedGroundRaster:
    """Composition adapter for GroundRaster's fixed X-origin0 convention."""
    def __init__(self,free,resolution,x_origin,y_origin):
        self.free=np.asarray(free,dtype=bool)
        self.resolution=float(resolution)
        self.x_origin=float(x_origin)
        self.y_min=float(y_origin)
        self._base=GroundRaster(self.free,self.resolution,self.y_min)

    def point_clearance(self,x,y):
        return self._base.point_clearance(np.asarray(x)-self.x_origin,y)

    def rectangle_clearance(self,left,right,bottom,top):
        return self._base.rectangle_clearance(np.asarray(left)-self.x_origin,np.asarray(right)-self.x_origin,bottom,top)

    def is_free(self,points):
        p=np.asarray(points,dtype=float).copy();p[...,0]-=self.x_origin
        return self._base.is_free(p)


@dataclass
class LocalOccupancyMap:
    x: np.ndarray
    y: np.ndarray
    free_voxels: np.ndarray
    occupied_voxels: np.ndarray
    config: MappingConfig
    diagnostics: dict

    def __post_init__(self):
        if self.free_voxels.shape!=self.occupied_voxels.shape or self.free_voxels.shape[1:]!=(len(self.y),len(self.x)):
            raise ValueError('Matching ZYX occupancy evidence required')
        self.occupied=self.occupied_voxels.any(axis=0)
        self.observed_free=self.free_voxels.all(axis=0)&~self.occupied
        self.unknown=~(self.occupied|self.observed_free)
        self.occupancy=np.full(self.unknown.shape,UNKNOWN,dtype=np.int8)
        self.occupancy[self.observed_free]=FREE;self.occupancy[self.occupied]=OCCUPIED
        self.free=self.observed_free|self.unknown if self.config.unknown_policy=='optimistic' else self.observed_free
        self.raster=TranslatedGroundRaster(self.free,self.config.resolution_m,self.x[0],self.y[0])
        self.bounds=Box2D(float(self.x[0]),float(self.x[-1]),float(self.y[0]),float(self.y[-1]))
        self.diagnostics.update(observed_free_cells=int(self.observed_free.sum()),occupied_cells=int(self.occupied.sum()),
            unknown_cells=int(self.unknown.sum()),planning_free_cells=int(self.free.sum()),
            observed_fraction=float((~self.unknown).mean()),unknown_policy=self.config.unknown_policy,
            optimistic_is_perception_truth=False,x_origin_m=float(self.x[0]),y_origin_m=float(self.y[0]),
            height_band_m=[self.config.band_min_m,self.config.band_max_m],height_bins=self.free_voxels.shape[0])

    def point_status(self,point):
        point=np.asarray(point,dtype=float)
        if point.shape!=(2,) or not np.isfinite(point).all():
            raise ValueError('Finite XY point required')
        r=self.config.resolution_m
        i=int(np.rint((point[0]-self.x[0])/r));j=int(np.rint((point[1]-self.y[0])/r))
        if not (0<=i<len(self.x) and 0<=j<len(self.y)):
            return dict(status='outside_local_map',can_plan=False)
        if max(abs(self.x[i]-point[0]),abs(self.y[j]-point[1]))>1e-7:
            return dict(status='not_on_world_lattice',can_plan=False)
        value=self.occupancy[j,i]
        if value==OCCUPIED:return dict(status='observed_occupied',can_plan=False)
        if value==UNKNOWN:
            return dict(status='unknown_assumed_free' if self.config.unknown_policy=='optimistic' else 'unobservable_unknown',
                        can_plan=self.config.unknown_policy=='optimistic')
        return dict(status='observed_free',can_plan=True)

    def goal_status(self,goal_xy):
        return self.point_status(goal_xy)

    def to_world(self,start_xy,goal_xy):
        return PlanarWorld('measured-depth-local-'+self.config.unknown_policy,self.bounds,(),
                           tuple(start_xy),tuple(goal_xy),self.raster)

    def save(self,path):
        path=Path(path)
        np.savez_compressed(path,x=self.x,y=self.y,occupancy=self.occupancy,
            free_voxels=self.free_voxels,occupied_voxels=self.occupied_voxels,
            diagnostics_json=json.dumps(self.diagnostics),config_json=json.dumps(asdict(self.config)))


def build_local_map(depth,valid_mask=None,*,pose_xy,yaw_rad,camera_height_m=.2,intrinsics=None,config=None):
    started=time.perf_counter()
    config=config or MappingConfig();intrinsics=intrinsics or CameraIntrinsics.from_hfov()
    depth=np.asarray(depth,dtype=float);position=np.asarray(pose_xy,dtype=float)
    if depth.shape!=(intrinsics.height,intrinsics.width) or position.shape!=(2,) or not np.isfinite(position).all():
        raise ValueError('Depth HxW and finite XY pose matching intrinsics required')
    if not math.isfinite(yaw_rad) or not math.isfinite(camera_height_m):
        raise ValueError('Finite camera yaw/height required')
    mask=np.ones_like(depth,bool) if valid_mask is None else np.asarray(valid_mask,dtype=bool)
    if mask.shape!=depth.shape:raise ValueError('Depth validity shape mismatch')
    valid=mask&np.isfinite(depth)&(depth>=intrinsics.near_m)&(depth<intrinsics.far_m*(1-1e-6))
    r=config.resolution_m;radius=config.radius_m
    ix0,iy0=np.floor((position-radius)/r+1e-10).astype(int)
    ix1,iy1=np.ceil((position+radius)/r-1e-10).astype(int)
    x=np.arange(ix0,ix1+1)*r;y=np.arange(iy0,iy1+1)*r
    nz=round((config.band_max_m-config.band_min_m)/config.vertical_resolution_m)
    shape=(nz,len(y),len(x));free_voxels=np.zeros(shape,bool);occupied_voxels=np.zeros(shape,bool)
    vv,uu=np.nonzero(valid);distance=depth[vv,uu]
    rays=np.column_stack((np.ones(len(uu)),-(uu+.5-intrinsics.cx)/intrinsics.fx,
                          -(vv+.5-intrinsics.cy)/intrinsics.fy))
    c,s=math.cos(yaw_rad),math.sin(yaw_rad)
    rotation=np.array([[c,-s],[s,c]])

    def mark(points,volume):
        if not len(points):return 0
        ix=np.floor((points[:,0]-x[0])/r+.5).astype(int)
        iy=np.floor((points[:,1]-y[0])/r+.5).astype(int)
        iz=np.floor((points[:,2]-config.band_min_m)/config.vertical_resolution_m+1e-10).astype(int)
        # Boundary samples belong to the nearest covered height-bin face.
        iz=np.where(abs(points[:,2]-config.band_max_m)<1e-9,nz-1,iz)
        accepted=(ix>=0)&(ix<len(x))&(iy>=0)&(iy<len(y))&(iz>=0)&(iz<nz)
        volume[iz[accepted],iy[accepted],ix[accepted]]=True
        return int(accepted.sum())

    endpoint=rays*distance[:,None]
    endpoint[:,:2]=endpoint[:,:2]@rotation.T+position
    endpoint[:,2]+=camera_height_m
    hit_mask=(np.linalg.norm(endpoint[:,:2]-position,axis=1)<=radius+1e-9)
    hit_count=mark(endpoint[hit_mask],occupied_voxels)
    samples_count=0
    guard=.5*math.sqrt(2*r*r+config.vertical_resolution_m**2)
    for begin in range(0,len(rays),4096):
        ray=rays[begin:begin+4096];d=distance[begin:begin+4096]
        maximum=np.minimum(d-guard/np.linalg.norm(ray,axis=1),radius/np.linalg.norm(ray[:,:2],axis=1))
        rz=ray[:,2];horizontal=abs(rz)<1e-12
        denominator=np.where(horizontal,1.,rz)
        t0=(config.band_min_m-camera_height_m)/denominator
        t1=(config.band_max_m-camera_height_m)/denominator
        lower=np.maximum(intrinsics.near_m,np.where(horizontal,-np.inf,np.minimum(t0,t1)))
        upper=np.minimum(maximum,np.where(horizontal,np.inf,np.maximum(t0,t1)))
        if not config.band_min_m<=camera_height_m<=config.band_max_m:
            upper=np.where(horizontal,-np.inf,upper)
        good=upper>=lower
        ray=ray[good];lower=lower[good];upper=upper[good]
        if not len(ray):continue
        step=np.minimum(r/2,config.vertical_resolution_m/(2*np.maximum(abs(ray[:,2]),1e-12)))
        counts=np.floor((upper-lower)/step).astype(int)+1
        repeat=np.repeat(np.arange(len(ray)),counts)
        offsets=np.arange(counts.sum())-np.repeat(np.cumsum(counts)-counts,counts)
        t=lower[repeat]+offsets*step[repeat]
        points=ray[repeat]*t[:,None]
        points[:,:2]=points[:,:2]@rotation.T+position;points[:,2]+=camera_height_m
        samples_count+=mark(points,free_voxels)
    diagnostics=dict(input_pixels=int(depth.size),valid_depth_pixels=int(valid.sum()),
        invalid_or_masked_pixels=int((~valid).sum()),endpoint_band_hits=hit_count,free_ray_samples=samples_count,
        pose_xy=position.tolist(),yaw_rad=float(yaw_rad),camera_height_m=float(camera_height_m),
        intrinsics=asdict(intrinsics),information_source='single measured depth frame + calibration/pose only',
        gt_or_navmesh_used=False,camera_origin_artificially_cleared=False,
        limitations=['Ray voxel evidence is not a continuous free-volume certificate',
                     'Height band geometry differs from privileged floor/navmesh2.5D teacher',
                     'Invalid/far-clipped rays provide no free-space evidence'],
        mapping_s=time.perf_counter()-started)
    result=LocalOccupancyMap(x,y,free_voxels,occupied_voxels,config,diagnostics)
    result.diagnostics['mapping_s']=time.perf_counter()-started
    return result


def accumulate_local_maps(maps,*,max_frames=5):
    """Explicit static-scene multi-frame evidence baseline, not single-frame NN.

    Inputs are already world-aligned measured maps with known camera poses.
    Only the last max_frames are merged onto the latest map's bounds; occupied
    evidence wins. This is a frame-count window, not time-limited SLAM or field
    averaging. No GT registration, occupancy completion or invalid-ray clearing.
    """
    if not isinstance(max_frames,int) or max_frames<1:
        raise ValueError('Positive integer frame window required')
    selected=list(maps)[-max_frames:]
    if not selected:raise ValueError('At least one measured map required')
    latest=selected[-1];cfg=latest.config;r=cfg.resolution_m
    free=np.zeros_like(latest.free_voxels);occupied=np.zeros_like(latest.occupied_voxels)
    for old in selected:
        oc=old.config
        if (not np.isclose(oc.resolution_m,r) or not np.isclose(oc.band_min_m,cfg.band_min_m)
            or not np.isclose(oc.band_max_m,cfg.band_max_m)
            or not np.isclose(oc.vertical_resolution_m,cfg.vertical_resolution_m)):
            raise ValueError('Accumulation requires matching global lattice and height bins')
        dx=int(round((old.x[0]-latest.x[0])/r));dy=int(round((old.y[0]-latest.y[0])/r))
        tx0,ty0=max(0,dx),max(0,dy);tx1,ty1=min(len(latest.x),dx+len(old.x)),min(len(latest.y),dy+len(old.y))
        if tx1<=tx0 or ty1<=ty0:continue
        target=(slice(None),slice(ty0,ty1),slice(tx0,tx1))
        source=(slice(None),slice(ty0-dy,ty1-dy),slice(tx0-dx,tx1-dx))
        free[target]|=old.free_voxels[source];occupied[target]|=old.occupied_voxels[source]
    diagnostics=dict(latest.diagnostics)
    diagnostics.update(information_source='Explicit pose-aligned multi-frame measured voxel evidence',
        observation_frames=len(selected),frame_window=max_frames,
        static_scene_assumption=True,temporal_accumulation_is_singleframe_comparison=False,
        occupancy_conflict_policy='Any occupied hit in retained frames wins',
        accumulated_camera_poses=[dict(pose_xy=m.diagnostics['pose_xy'],yaw_rad=m.diagnostics['yaw_rad']) for m in selected])
    return LocalOccupancyMap(latest.x.copy(),latest.y.copy(),free,occupied,cfg,diagnostics)


def solve_local_teacher(local_map,start_xy,goal_xy):
    """Return None for unavailable goals; never turn absent predictions into zero."""
    goal=local_map.goal_status(goal_xy);start=local_map.point_status(start_xy)
    result=dict(goal=goal,start=start,unknown_policy=local_map.config.unknown_policy,
                resolution_m=.025,clearance_m=.02,safety_band_m=.02,safety_weight=5.)
    if not goal['can_plan']:
        return None,dict(result,status='goal_'+goal['status'],measurable=False)
    if not np.isclose(local_map.config.resolution_m,.025):
        raise ValueError('This benchmark adapter fixes the original PointTeacher .025m field grid')
    from cofl.planning.point_field import PointTeacher
    teacher=PointTeacher(local_map.to_world(start_xy,goal_xy),resolution=.025,clearance_m=.02,
                         safety_band_m=.02,safety_weight=5.).solve()
    cell=teacher.locate(goal_xy)
    if not teacher.reachable[cell]:
        return None,dict(result,status='goal_blocked_by_2cm_or_local_bounds',measurable=False)
    return teacher,dict(result,status='field_available',measurable=True,
                        reachable_cells=int(teacher.reachable.sum()),
                        interpretation='Unknown-as-free diagnostic' if local_map.config.unknown_policy=='optimistic' else 'Observed conservative local field')
