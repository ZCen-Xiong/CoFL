"""Static GLB surface projection into a fixed-height planning band.

This is a conservative raster of scanned *surfaces*, not watertight solid CAD.
No navmesh/free-space labels or sensed-map values enter its construction.
glTF layout: https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html
"""
from __future__ import annotations
import argparse
from dataclasses import dataclass
import hashlib,json,math,struct,time
from pathlib import Path
import numpy as np
from cofl.planning.configuration_field import Box2D,PlanarWorld
from cofl.planning.rgbd_local_map import TranslatedGroundRaster


class UnsupportedGeometry(ValueError):
    pass


class StaticGLB:
    """Restricted static glTF2 reader; unsupported geometry fails explicitly."""
    def __init__(self,path):
        self.path=Path(path);raw=self.path.read_bytes()
        if len(raw)<20:raise ValueError('Truncated GLB')
        magic,version,length=struct.unpack_from('<III',raw)
        if magic!=0x46546c67 or version!=2 or length!=len(raw):raise ValueError('Expected complete GLB2')
        chunks=[];offset=12
        while offset<len(raw):
            if offset+8>len(raw):raise ValueError('Truncated GLB chunk')
            n,kind=struct.unpack_from('<II',raw,offset);offset+=8
            if offset+n>len(raw):raise ValueError('Truncated GLB payload')
            chunks.append((kind,raw[offset:offset+n]));offset+=n
        if not chunks or chunks[0][0]!=0x4e4f534a:raise ValueError('First GLB chunk must be JSON')
        self.document=json.loads(chunks[0][1]);bins=[v for k,v in chunks if k==0x004e4942]
        if len(bins)!=1:raise UnsupportedGeometry('Exactly one embedded BIN required')
        self.binary=bins[0];d=self.document
        if d.get('asset',{}).get('version')!='2.0':raise UnsupportedGeometry('glTF version must be 2.0')
        if d.get('extensionsRequired'):raise UnsupportedGeometry('Required extensions not supported')
        if d.get('skins') or d.get('animations'):raise UnsupportedGeometry('Skins/animations not static geometry')
        buffers=d.get('buffers',[])
        if len(buffers)!=1 or buffers[0].get('uri') or buffers[0]['byteLength']>len(self.binary):
            raise UnsupportedGeometry('Only one internal buffer is supported')
        self.cache={}

    def accessor(self,index):
        if index in self.cache:return self.cache[index]
        a=self.document['accessors'][index]
        if 'sparse' in a:raise UnsupportedGeometry('Sparse accessors are unsupported')
        if a.get('normalized'):raise UnsupportedGeometry('Normalized geometry accessor unsupported')
        if a.get('type') not in ('SCALAR','VEC3'):raise UnsupportedGeometry('Only scalar indices / VEC3 positions supported')
        types={5120:'i1',5121:'u1',5122:'<i2',5123:'<u2',5125:'<u4',5126:'<f4'}
        if a['componentType'] not in types:raise UnsupportedGeometry('Unsupported accessor component')
        dt=np.dtype(types[a['componentType']]);components=3 if a['type']=='VEC3' else 1
        v=self.document['bufferViews'][a['bufferView']]
        if v.get('buffer',0)!=0 or v.get('extensions'):raise UnsupportedGeometry('External/compressed buffer view')
        count=int(a['count']);stride=int(v.get('byteStride',components*dt.itemsize));offset=int(a.get('byteOffset',0))
        if count<0 or stride<components*dt.itemsize or stride%dt.itemsize or offset<0:
            raise ValueError('Invalid accessor stride/offset/count')
        needed=offset+(count-1)*stride+components*dt.itemsize if count else offset
        if needed>v['byteLength'] or v.get('byteOffset',0)+needed>len(self.binary):raise ValueError('Accessor exceeds buffer view')
        values=np.ndarray((count,components),dtype=dt,buffer=self.binary,
                          offset=int(v.get('byteOffset',0))+offset,strides=(stride,dt.itemsize))
        self.cache[index]=values[:,0] if components==1 else values
        return self.cache[index]

    def triangles(self,chunk_triangles=65536):
        d=self.document;roots=d.get('scenes',[{}])[d.get('scene',0)].get('nodes',[])
        if not roots:raise ValueError('GLB default scene has no roots')
        def visit(index,parent,ancestors):
            if index in ancestors:raise ValueError('Node cycle')
            node=d['nodes'][index]
            if 'skin' in node or 'weights' in node or node.get('extensions'):raise UnsupportedGeometry('Skin/morph/node extension')
            world=parent@node_transform(node)
            if 'mesh' in node:
                mesh=d['meshes'][node['mesh']]
                if mesh.get('weights'):raise UnsupportedGeometry('Morph weights unsupported')
                for p in mesh['primitives']:
                    if p.get('mode',4)!=4 or p.get('targets') or p.get('extensions'):
                        raise UnsupportedGeometry('Only uncompressed triangle primitives supported')
                    ai=p['attributes']['POSITION'];a=d['accessors'][ai]
                    if a['componentType']!=5126 or a['type']!='VEC3':raise UnsupportedGeometry('POSITION requires float32 VEC3')
                    positions=np.asarray(self.accessor(ai),dtype=float)
                    if not np.isfinite(positions).all():raise ValueError('Nonfinite vertex')
                    positions=positions@world[:3,:3].T+world[:3,3]
                    if 'indices' in p:
                        ia=d['accessors'][p['indices']]
                        if ia['type']!='SCALAR' or ia['componentType'] not in (5121,5123,5125):raise ValueError('Unsigned scalar indices required')
                        ids=self.accessor(p['indices']).astype(np.int64)
                    else:ids=np.arange(len(positions))
                    if len(ids)%3 or (len(ids) and (ids.min()<0 or ids.max()>=len(positions))):raise ValueError('Invalid triangle indices')
                    ids=ids.reshape(-1,3)
                    for start in range(0,len(ids),chunk_triangles):yield positions[ids[start:start+chunk_triangles]]
            for child in node.get('children',[]):yield from visit(child,world,ancestors|{index})
        for index in roots:yield from visit(index,np.eye(4),set())


def node_transform(node):
    if 'matrix' in node:
        if any(k in node for k in ('translation','rotation','scale')):raise ValueError('Node matrix and TRS are exclusive')
        m=np.asarray(node['matrix'],float).reshape(4,4).T
        if not np.allclose(m[3],[0,0,0,1]):raise ValueError('Nonaffine node matrix')
    else:
        t=np.asarray(node.get('translation',[0,0,0]),float);s=np.asarray(node.get('scale',[1,1,1]),float)
        x,y,z,w=np.asarray(node.get('rotation',[0,0,0,1]),float)
        if not np.isclose(x*x+y*y+z*z+w*w,1,atol=1e-5):raise ValueError('Rotation quaternion not unit length')
        rot=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                      [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                      [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
        m=np.eye(4);m[:3,:3]=rot@np.diag(s);m[:3,3]=t
    if not np.isfinite(m).all():raise ValueError('Nonfinite node transform')
    return m


def stage_asset_rotation(dataset=None):
    attrs={}
    if dataset:
        stages=json.loads(Path(dataset).read_text()).get('stages',{})
        if stages.get('configs'):raise UnsupportedGeometry('Per-stage config overrides need explicit resolution')
        attrs=stages.get('default_attributes',{})
    up=np.asarray(attrs.get('up',[0,1,0]),float);front=np.asarray(attrs.get('front',[0,0,-1]),float)
    if (up.shape!=(3,) or front.shape!=(3,) or not np.isfinite(up).all() or not np.isfinite(front).all()
            or min(np.linalg.norm(up),np.linalg.norm(front))<1e-10):
        raise ValueError('Valid stage up/front vectors required')
    up=up/np.linalg.norm(up);front=front/np.linalg.norm(front)
    if abs(up@front)>1e-6:raise ValueError('Stage up/front must be perpendicular')
    origin=np.asarray(attrs.get('origin',[0,0,0]),float)
    if not np.allclose(origin,0):raise UnsupportedGeometry('Nonzero stage origin placement needs explicit Habitat verification')
    if any(k in attrs for k in ('translation','rotation','scale')):
        raise UnsupportedGeometry('Additional stage placement transforms need explicit Habitat verification')
    units=float(attrs.get('units_to_meters',1.))
    if not np.isfinite(units) or units<=0:raise ValueError('Positive stage units required')
    matrix=np.stack((np.cross(front,up),up,-front))*units
    return matrix,dict(up=up.tolist(),front=front.tolist(),origin=origin.tolist(),units_to_meters=units,
                       asset_to_habitat=matrix.tolist(),source_dataset=str(dataset) if dataset else None)


def clip_height(polygon,low,high):
    """Closed slab clipping, retaining degenerate projected walls/segments."""
    points=np.asarray(polygon,float)
    for z,sign in [(low,1),(high,-1)]:
        if not len(points):break
        out=[]
        for a,b in zip(points,np.roll(points,-1,axis=0)):
            inside_a=sign*(a[2]-z)>=-1e-12;inside_b=sign*(b[2]-z)>=-1e-12
            if inside_a:out.append(a)
            if inside_a!=inside_b:
                f=(z-a[2])/(b[2]-a[2]);out.append(a+f*(b-a))
        points=np.asarray(out,float).reshape(-1,3)
    return points


def mark_polygon(occupied,x,y,polygon,resolution):
    """Convex polygon/cell-square intersection by separating-axis test."""
    p=np.asarray(polygon,float)
    if not len(p):return 0
    half=resolution/2;tol=1e-10
    i0=max(0,int(np.ceil((p[:,0].min()-half-x[0])/resolution-tol)))
    i1=min(len(x)-1,int(np.floor((p[:,0].max()+half-x[0])/resolution+tol)))
    j0=max(0,int(np.ceil((p[:,1].min()-half-y[0])/resolution-tol)))
    j1=min(len(y)-1,int(np.floor((p[:,1].max()+half-y[0])/resolution+tol)))
    if i1<i0 or j1<j0:return 0
    xx,yy=np.meshgrid(x[i0:i1+1],y[j0:j1+1]);centers=np.stack((xx,yy),-1)
    ok=np.ones(xx.shape,bool)
    for edge in np.diff(np.vstack((p,p[0])),axis=0):
        axis=np.array([-edge[1],edge[0]]);norm=np.linalg.norm(axis)
        if norm<1e-12:continue
        axis/=norm;projection=p@axis;radius=half*np.abs(axis).sum();v=centers@axis
        ok &= (v+radius>=projection.min()-tol)&(v-radius<=projection.max()+tol)
    occupied[j0:j1+1,i0:i1+1]|=ok
    return int(ok.sum())


@dataclass
class MeshBandRaster:
    x: np.ndarray
    y: np.ndarray
    occupied: np.ndarray
    bounds: Box2D
    diagnostics: dict

    @property
    def free(self):return ~self.occupied

    @property
    def raster(self):
        if not hasattr(self,'_raster'):
            self._raster=TranslatedGroundRaster(self.free,float(self.x[1]-self.x[0]),self.x[0],self.y[0])
        return self._raster

    def to_world(self,start_xy,goal_xy):
        return PlanarWorld('mesh-surface-band',self.bounds,(),tuple(start_xy),tuple(goal_xy),self.raster)

    def save(self,folder):
        folder=Path(folder);folder.mkdir(parents=True,exist_ok=True)
        np.savez_compressed(folder/'band.npz',x=self.x,y=self.y,occupied=self.occupied,
                            bounds=np.array([self.bounds.xmin,self.bounds.xmax,self.bounds.ymin,self.bounds.ymax]))
        (folder/'provenance.json').write_text(json.dumps(self.diagnostics,indent=2)+'\n')

    @classmethod
    def load(cls,path):
        path=Path(path);path=path/'band.npz' if path.is_dir() else path
        with np.load(path) as f:
            result=cls(f['x'],f['y'],f['occupied'],Box2D(*f['bounds']),json.loads((path.parent/'provenance.json').read_text()))
        return result


def build_case_band(case,resolution_m=.025,band_min_m=.15,band_max_m=.25):
    if not isinstance(case,dict):case=json.loads(Path(case).read_text())
    if not (np.isfinite([resolution_m,band_min_m,band_max_m]).all() and resolution_m>0 and band_min_m<band_max_m):
        raise ValueError('Positive resolution and ordered finite band required')
    started=time.perf_counter();manifest=Path(case.get('scene_manifest',case.get('manifest')))
    metadata=json.loads(manifest.read_text());cfg=metadata['config'];r=metadata['raster']
    source=Path(case.get('source_scene',metadata['source_scene']));dataset=case.get('scene_dataset',metadata.get('scene_dataset'))
    matrix,stage=stage_asset_rotation(dataset);reader=StaticGLB(source)
    bounds=Box2D(0,float(cfg['length']),-float(cfg['width'])/2,float(cfg['width'])/2)
    x=np.arange(math.floor(bounds.xmin/resolution_m),math.ceil(bounds.xmax/resolution_m)+1)*resolution_m
    y=np.arange(math.floor(bounds.ymin/resolution_m),math.ceil(bounds.ymax/resolution_m)+1)*resolution_m
    occupied=np.zeros((len(y),len(x)),bool);total=candidates=polygons=0
    low=float(r['floor_y'])+band_min_m;high=float(r['floor_y'])+band_max_m
    for raw in reader.triangles():
        total+=len(raw);habitat=raw@matrix.T
        planning=np.stack((-habitat[...,2]-r['origin_x'],-habitat[...,0]-r['origin_y'],habitat[...,1]),-1)
        keep=(planning[...,2].max(1)>=low-1e-10)&(planning[...,2].min(1)<=high+1e-10)
        keep&=(planning[...,0].max(1)>=x[0]-resolution_m/2)&(planning[...,0].min(1)<=x[-1]+resolution_m/2)
        keep&=(planning[...,1].max(1)>=y[0]-resolution_m/2)&(planning[...,1].min(1)<=y[-1]+resolution_m/2)
        candidates+=int(keep.sum())
        for triangle in planning[keep]:
            polygon=clip_height(triangle,low,high)
            if len(polygon):mark_polygon(occupied,x,y,polygon[:,:2],resolution_m);polygons+=1
    if total==0:raise ValueError('Scene contains no triangle geometry')
    diagnostics=dict(format='mesh_surface_height_band_v1',source_scene=str(source),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        scene_manifest=str(manifest),scene_manifest_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest(),stage=stage,
        planning_transform='x=-HabitatZ-origin_x,y=-HabitatX-origin_y,z=HabitatY',
        origin_x=r['origin_x'],origin_y=r['origin_y'],floor_y=r['floor_y'],band_relative_floor_m=[band_min_m,band_max_m],
        band_habitat_y_m=[low,high],resolution_m=resolution_m,triangles_read=total,candidate_triangles=candidates,
        projected_polygons=polygons,occupied_cells=int(occupied.sum()),total_cells=occupied.size,
        construction_s=time.perf_counter()-started,source_spec='https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html',
        scope='Conservative projection of mesh SURFACES in height slab, not watertight solid occupancy or physical-world truth',
        limitations=['Interior cavities are not flood-filled; reachability from goal determines usable point space',
                     'Scan holes and absent geometry remain absent; no occupancy completion',
                     'Raster workspace boundary is a task boundary, not proof of a physical wall',
                     'Cell-square intersection is conservative, then normal PointTeacher applies hard clearance once',
                     'Reference field differs from original floor/navmesh training target'])
    return MeshBandRaster(x,y,occupied,bounds,diagnostics)


def build_mesh_band(case,resolution=.025,band=(.15,.25)):
    return build_case_band(case,resolution,band[0],band[1])


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--resolution',type=float,default=.025);p.add_argument('--band-min',type=float,default=.15);p.add_argument('--band-max',type=float,default=.25)
    a=p.parse_args()
    if a.output.exists():raise FileExistsError('Preserve existing result; use new output')
    result=build_case_band(a.case,a.resolution,a.band_min,a.band_max);result.save(a.output);print(json.dumps(result.diagnostics),flush=True)


if __name__=='__main__':main()
