"""Independent matched-band v2 adapters with bounded workspace collision metric.

V1 runs and source remain unchanged. Only the collision reference's treatment
of padded raster cells beyond the declared task boundary is corrected here.
"""
from dataclasses import replace
from datetime import datetime
import hashlib
from pathlib import Path
import time

from cofl.experiments import cofm_research_adapters as original_adapter
from cofl.experiments.cofm_mesh_workspace import WorkspaceBoundedRaster


def matched_world(case):
    world=original_adapter.matched_world(case)
    return replace(world,raster=WorkspaceBoundedRaster(world.raster,world.bounds))


def annotate(value,kind,base_source):
    value=original_adapter.annotate(value,kind+'-bounded-workspace-v2',base_source)
    def update(protocol):
        protocol.update(workspace_collision_variant='bounded-workspace-v2',
            workspace_collision_metric='min(mesh metric clearance, signed distance to known task workspace boundary); hard .02m applied once',
            workspace_prior='Shared task boundary, not an additional sensed wall or GT-filled local map',
            bounded_adapter_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            bounded_raster_source_sha256=hashlib.sha256(Path(__file__).with_name('cofm_mesh_workspace.py').read_bytes()).hexdigest())
    if isinstance(value,dict):
        if 'planner_collision_filter' in value or ('selected' in value and 'checkpoint' in value):update(value)
        if isinstance(value.get('protocol'),dict):update(value['protocol'])
        if isinstance(value.get('plan'),dict):update(value['plan'])
    return value


def main():
    p=original_adapter.parser();a=p.parse_args()
    if min(a.max_cases,a.max_steps,a.max_queries,a.repeats)<1 or a.warmup<0:
        p.error('Positive case/step/query/repeat counts and nonnegative warmup required')
    if not a.deadline:p.error('Future timezone-aware --deadline required')
    try:end=datetime.fromisoformat(a.deadline)
    except ValueError:p.error('Valid ISO8601 --deadline required')
    if end.tzinfo is None or time.time()>=end.timestamp():p.error('Future timezone-aware --deadline required')
    if a.mode=='closed':
        from cofl.experiments import cofm_map_closed_loop as base
    else:
        from cofl.experiments import cofm_map_timing as base
    original_world=base.load_world;original_json=base.atomic_json
    base.load_world=matched_world
    def write(path,value):return original_json(path,annotate(value,'matched-band-'+a.mode,base.__file__))
    base.atomic_json=write
    try:base.run(a)
    finally:
        base.load_world=original_world;base.atomic_json=original_json


if __name__=='__main__':main()
