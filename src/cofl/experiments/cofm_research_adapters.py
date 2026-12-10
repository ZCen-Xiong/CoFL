"""Explicit matched-mesh adapters around unchanged benchmark/controller code.

Only reference/collision geometry and provenance change. Sensed maps never see
the reference raster. Each CLI runs in its own process; no source file is patched.
"""
import argparse,hashlib
from datetime import datetime
import time
from pathlib import Path
import numpy as np
from cofl.generation.mesh_band_raster import MeshBandRaster


def matched_world(case):
    folder=Path(case['mesh_band_directory'])
    mesh=MeshBandRaster.load(folder)
    band=mesh.diagnostics.get('band_relative_floor_m')
    # The registered band is .15-.25 m; a case may declare another body band (height_setup.body_band_m).
    expected=(case.get('height_setup') or {}).get('body_band_m',[.15,.25])
    if band is None or not np.allclose(band,expected,atol=1e-10,rtol=0):
        raise ValueError(f'Adapter requires the declared {expected[0]:.2f}-{expected[1]:.2f}m mesh band')
    if not np.allclose(np.diff(mesh.x),.025,atol=1e-10,rtol=0) or not np.allclose(np.diff(mesh.y),.025,atol=1e-10,rtol=0):
        raise ValueError('Adapter requires the unchanged25mm reference lattice')
    return mesh.to_world(case['start'],case['goal'])


def annotate(value,kind,base_source):
    def update(protocol):
        protocol.update(reference_geometry='Matched .15-.25m mesh SURFACE projection on .025m lattice; no watertight physical-world claim',
            explicit_adapter=kind,adapter_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            base_source_sha256=hashlib.sha256(Path(base_source).read_bytes()).hexdigest(),
            no_sensed_map_reference_access=True)
        if 'limitations' in protocol:
            protocol['limitations']=[v for v in protocol['limitations'] if 'floor/navmesh' not in v]
            warning='Projected scanning mesh can contain holes/cavities; not real hardware certification'
            if warning not in protocol['limitations']:protocol['limitations'].append(warning)
            protocol['limitations'].append('Frozen NN originally fitted floor/navmesh labels; this matched-band reference changes target semantics.')
        if 'caveats' in protocol:
            # Timing's base plan uses caveats, while closed-loop uses limitations.
            # Keep all hardware/availability warnings, replace only stale geometry.
            protocol['caveats']=[v for v in protocol['caveats'] if 'floor/navmesh' not in v]
            warning='Matched mesh SURFACE band and measured maps share nominal height/resolution; scan holes, rasterization and partial observations remain, and neither certifies physical furniture solids.'
            if warning not in protocol['caveats']:protocol['caveats'].append(warning)
            protocol['caveats'].append('Frozen NN originally fitted floor/navmesh labels; this matched-band reference changes target semantics.')
    if isinstance(value,dict):
        if 'planner_collision_filter' in value or ('selected' in value and 'checkpoint' in value):update(value)
        if 'protocol' in value:update(value['protocol'])
        if 'plan' in value and isinstance(value['plan'],dict):update(value['plan'])
    return value


def parser():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--mode',choices=['closed','timing'],required=True)
    p.add_argument('--cases',type=Path,required=True);p.add_argument('--checkpoint',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--deadline');p.add_argument('--controller',choices=['amb','point'],default='amb');p.add_argument('--device',default='cuda')
    p.add_argument('--habitat-python',type=Path,default=Path('.habitat/cofm/bin/python'));p.add_argument('--max-cases',type=int,default=60)
    p.add_argument('--max-steps',type=int,default=80);p.add_argument('--methods',nargs='+',default=['reference_teacher','local_blocked','neural','local_optimistic'])
    p.add_argument('--warmup',type=int,default=3);p.add_argument('--repeats',type=int,default=5)
    p.add_argument('--max-queries',type=int,default=4096)
    return p


def main():
    p=parser();a=p.parse_args()
    if min(a.max_cases,a.max_steps,a.max_queries,a.repeats)<1 or a.warmup<0:
        p.error('Positive case/step/query/repeat counts and nonnegative warmup required')
    if not a.deadline:p.error('Future timezone-aware --deadline required')
    try:end=datetime.fromisoformat(a.deadline)
    except ValueError:p.error('Valid ISO8601 --deadline required')
    if end.tzinfo is None or time.time()>=end.timestamp():
        p.error('Future timezone-aware --deadline required before starting an experiment')
    if a.mode=='closed':
        from cofl.experiments import cofm_map_closed_loop as base
    else:
        from cofl.experiments import cofm_map_timing as base
    original_world=base.load_world;original=base.atomic_json
    base.load_world=matched_world
    def write(path,value):return original(path,annotate(value,'matched-band-'+a.mode,base.__file__))
    base.atomic_json=write
    try:base.run(a)
    finally:
        base.load_world=original_world;base.atomic_json=original


if __name__=='__main__':main()
