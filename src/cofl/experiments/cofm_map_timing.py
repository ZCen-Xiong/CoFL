"""Warmed complete-pipeline timing on three pre-fixed cached RGB-D captures.

No training, rendering or downloads. CPU prototype mapping versus GPU NN is a
measurement of this implementation/hardware, not an intrinsic algorithm ranking.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image

from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_map_benchmark import field_sampler, load_world, local_teacher, optimistic, predict, queries
from cofl.planning.point_field import PointTeacher
from cofl.planning.rgbd_local_map import MappingConfig, CameraIntrinsics, build_local_map
from cofl.runtime.temporal_field import world_vectors


def fixed_cases(cases):
    """First manifest case per split; do not use method performance to select."""
    result = []
    for split in ('train', 'validation', 'test'):
        found = next((case for case in cases if case['split'] == split), None)
        if found is None or not found.get('frames'):
            raise ValueError(f'Missing nonempty pre-fixed {split} case')
        result.append(found)
    return result


def duration_summary(values):
    values = np.asarray(values, dtype=float)
    if not len(values):
        return dict(count=0, mean_ms=None, p50_ms=None, p95_ms=None, min_ms=None, max_ms=None)
    return dict(count=len(values), mean_ms=float(values.mean()*1000),
                p50_ms=float(np.percentile(values, 50)*1000), p95_ms=float(np.percentile(values, 95)*1000),
                min_ms=float(values.min()*1000), max_ms=float(values.max()*1000))


def benchmark_call(call, *, warmup=3, repeats=5, synchronize=None):
    """Keep unavailable fast returns separate from successful pipeline timing."""
    if warmup < 0 or repeats < 1:
        raise ValueError('Nonnegative warmup and positive repeats required')
    sync = synchronize or (lambda: None)
    for _ in range(warmup):
        sync(); call(); sync()
    rows = []
    for index in range(repeats):
        sync(); start = time.perf_counter()
        detail = call()
        sync(); elapsed = time.perf_counter()-start
        rows.append(dict(repeat=index, seconds=elapsed, **detail))
    available = [row['seconds'] for row in rows if row['available']]
    unavailable = [row['seconds'] for row in rows if not row['available']]
    return dict(warmup=warmup, repeats=repeats, available_repeats=len(available),
                unavailable_repeats=len(unavailable), available_latency=duration_summary(available),
                unavailable_latency=duration_summary(unavailable), measurements=rows)


def _support(vectors, status):
    finite = np.isfinite(vectors).all(axis=1)
    return dict(available=bool(finite.any()), finite_query_points=int(finite.sum()),
                query_points=len(vectors), finite_query_coverage=float(finite.mean()) if len(vectors) else None,
                status=status)


def run(a):
    import torch
    from cofl.models.cofm import CofMPolicy
    selection = json.loads(a.cases.read_text())
    cases = fixed_cases(selection['cases'])
    if a.output.exists() and any(a.output.iterdir()):
        raise FileExistsError('Timing output must be new/empty; retain previous measurements')
    a.output.mkdir(parents=True, exist_ok=True)
    model = CofMPolicy.load(a.checkpoint).to(a.device).eval()
    sync = torch.cuda.synchronize if a.device.startswith('cuda') else None
    config = MappingConfig(radius_m=3.)
    plan = dict(cases_file=str(a.cases), cases_sha256=hashlib.sha256(a.cases.read_bytes()).hexdigest(),
                selected=[dict(case_id=c['id'], split=c['split'], frame_index=c['frames'][0]['index']) for c in cases],
                checkpoint=str(a.checkpoint), checkpoint_sha256=hashlib.sha256(a.checkpoint.read_bytes()).hexdigest(),
                warmup=a.warmup, repeats=a.repeats, device=a.device, mapping=asdict(config),
                scope='Cached identical rawRGB-D/pose/goal/queries; no IO/render/model-load timing; all methods include result sampling',
                source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                input_budget='Primary maps and NN use one frame. No history map or runtime field averaging.',
                caveats=['CPU prototype mapper is not optimized; GPU NN versus CPU mapping is hardware/implementation specific.',
                         'Five repeats are a small timing sample; repeatP95 is descriptive, not a robust service tail estimate.',
                         'Goal unavailable returns are separated; missing field is not fast successful planning.',
                         'GTcold is repeated fresh CPU solve, not forced OS-cache or process cold-start; GTwarmquery excludes solve.',
                         'Reference floor/navmesh and measured heightband have different geometry, neither certifies real mesh avoidance.'])
    atomic_json(a.output/'plan.json', plan)
    results = []
    for case in cases:
        frame = case['frames'][0]; pose = frame['pose']; position = np.asarray(pose['state_xy']); yaw = pose['heading_rad']
        rgb = np.asarray(Image.open(frame['rgb']).convert('RGB')); depth = np.load(frame['depth']); valid = np.load(frame['valid'])
        world = load_world(case)
        # Untimed setup supplies the fixed shared workspace lattice and oracle warm sampler.
        reference = PointTeacher(world).solve()
        q = queries(reference.x, reference.y, position, yaw, depth, a.max_queries)
        warm_sampler = field_sampler(reference)
        intrinsics = CameraIntrinsics.from_hfov(depth.shape[1], depth.shape[0])
        def neural():
            local = predict(model, rgb, depth, valid, np.asarray(case['goal']), position, yaw, q['query'], a.device)
            return _support(world_vectors(local, yaw), 'single_frame_neural_world_field')
        def mapping(policy):
            measured = build_local_map(depth, valid, pose_xy=position, yaw_rad=yaw, config=config, intrinsics=intrinsics)
            if policy == 'optimistic':measured = optimistic(measured)
            teacher, status = local_teacher(measured, world, position)
            # Both interpolator construction and complete same-query sampling are timed.
            value = field_sampler(teacher)(q['world_xy'])
            detail = _support(value, status)
            detail['teacher_created'] = teacher is not None
            return detail
        def gt_cold():
            teacher = PointTeacher(world).solve()
            return _support(field_sampler(teacher)(q['world_xy']), 'fresh_gt_solve_interpolator_and_query')
        def gt_query():
            return _support(warm_sampler(q['world_xy']), 'cached_gt_query_only')
        methods = {
            'neural': benchmark_call(neural, warmup=a.warmup, repeats=a.repeats, synchronize=sync),
            'local_blocked': benchmark_call(lambda: mapping('blocked'), warmup=a.warmup, repeats=a.repeats),
            'local_optimistic': benchmark_call(lambda: mapping('optimistic'), warmup=a.warmup, repeats=a.repeats),
            'reference_cold_solve_and_query': benchmark_call(gt_cold, warmup=a.warmup, repeats=a.repeats),
            'reference_warm_query': benchmark_call(gt_query, warmup=a.warmup, repeats=a.repeats),
        }
        item = dict(case_id=case['id'], house_id=case['house_id'], split=case['split'], frame_index=frame['index'],
                    query_count=len(q['query']), methods=methods)
        results.append(item)
        atomic_json(a.output/'progress.json', dict(plan=plan, completed=results))
        print(json.dumps(dict(case_id=case['id'], split=case['split'],
              latency={k:v['available_latency'] for k,v in methods.items()},
              availability={k:v['available_repeats'] for k,v in methods.items()})), flush=True)
    hardware = dict(torch_version=torch.__version__, numpy_version=np.__version__, cpu_threads=torch.get_num_threads(),
                    gpu=torch.cuda.get_device_name() if a.device.startswith('cuda') else None)
    atomic_json(a.output/'results.json', dict(plan=plan, hardware=hardware, cases=results))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--cases', type=Path, required=True); p.add_argument('--checkpoint', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True); p.add_argument('--device', default='cuda')
    p.add_argument('--warmup', type=int, default=3); p.add_argument('--repeats', type=int, default=5)
    p.add_argument('--max-queries', type=int, default=4096)
    run(p.parse_args())


if __name__ == '__main__':main()
