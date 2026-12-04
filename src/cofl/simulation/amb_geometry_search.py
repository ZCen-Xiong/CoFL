"""Bounded privileged path-index x yaw x coupled-q geometry search.

Not a field controller: does not use RGB-D, flow, FOV or perpendicular selection.
Failure only excludes the chosen discrete reference-path lattice/search budget.
"""
from __future__ import annotations
import argparse
from dataclasses import asdict
import heapq
import json
import math
from pathlib import Path
import time
import numpy as np

from cofl.simulation.amb import (AmbGeometry, AmbState, clearance_report,
                                transition_clearance_report, wrap_angle)


def resample(path, step_m=.04):
    path = np.asarray(path, dtype=float)
    if path.ndim != 2 or path.shape[1] != 2 or len(path) < 2 or not np.isfinite(path).all():
        raise ValueError('Finite XY path of length >=2 required')
    if step_m <= 0:
        raise ValueError('Positive step required')
    result = [path[0]]
    for a, b in zip(path[:-1], path[1:]):
        count = max(1, math.ceil(np.linalg.norm(b-a)/step_m))
        result.extend(np.linspace(a, b, count+1)[1:])
    points = np.asarray(result)
    return points[np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1)>1e-10]]


def solve(path, point_clearance, *, geometry=None, initial_q=-.01, initial_yaw=None,
          period_s=.2, speed_m_s=.2, yaw_rate_rad_s=.8, q_rate_m_s=.125,
          yaw_step_deg=7.5, q_grid_count=9, min_clearance_m=.02,
          collision_spacing_m=.01, max_states=40000, max_seconds=180):
    started = time.monotonic()
    geometry = geometry or AmbGeometry(arm1_axis_offset_rad=math.pi/4)
    path = resample(path, speed_m_s*period_s)
    if len(path) < 2:
        raise ValueError('Nonzero path length required')
    if initial_yaw is None:
        delta = path[1]-path[0]
        initial_yaw = math.atan2(delta[1], delta[0])-math.pi/4
    yaw_bins = round(360/yaw_step_deg)
    yaw_step = 2*math.pi/yaw_bins
    if yaw_step > yaw_rate_rad_s*period_s+1e-10:
        raise ValueError('Yaw lattice step exceeds one-period rate limit')
    if q_grid_count < 2 or max_states < 1 or max_seconds <= 0:
        raise ValueError('Invalid search bounds')
    qs = np.unique(np.r_[np.linspace(-geometry.q_limit_m, geometry.q_limit_m, q_grid_count), initial_q])
    qstart = int(np.argmin(abs(qs-initial_q)))
    pose_cache, edge_cache = {}, {}
    arcs = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    start = (0, 0, qstart)

    def state(key):
        i, k, j = key
        return AmbState(*path[i], wrap_angle(initial_yaw+k*yaw_step), float(qs[j]))

    def pose_safe(key):
        if key not in pose_cache:
            pose_cache[key] = clearance_report(geometry, state(key), point_clearance,
                                               collision_spacing_m)['clearance_lower_bound_m']
        return pose_cache[key] >= min_clearance_m

    def heuristic(key):
        # Every edge advances at most one path index, even if the source path
        # is denser than the speed cap. This exact translation-step lower bound
        # avoids gratuitously exploring all yaw/q values far before a bottleneck.
        return len(path)-1-key[0]

    result = dict(scope='Privileged 2D full planar proxy lattice; no flow/FOV/angle constraint; NOT physical flight',
                  geometry=geometry.description(), limits=dict(period_s=period_s, speed_m_s=speed_m_s,
                  yaw_rate_rad_s=yaw_rate_rad_s, q_rate_m_s=q_rate_m_s),
                  lattice=dict(path_points=len(path), yaw_bins=yaw_bins, q_values_m=qs.tolist()),
                  budget=dict(max_states=max_states, max_seconds=max_seconds),
                  min_clearance_m=min_clearance_m, trajectory=[])
    if not pose_safe(start):
        result.update(status='initial_full_proxy_unsafe', path_found=False,
                      initial_clearance_lower_bound_m=pose_cache[start])
        return result
    queue = [(heuristic(start), 0, start)]
    costs, previous, visited = {start: 0}, {}, set()
    end, status = None, 'no_path_in_selected_lattice'
    while queue:
        if time.monotonic()-started >= max_seconds:
            status = 'time_budget_reached'; break
        if len(visited) >= max_states:
            status = 'state_budget_reached'; break
        _, cost, key = heapq.heappop(queue)
        if key in visited or cost != costs.get(key):
            continue
        visited.add(key)
        i, k, j = key
        if i == len(path)-1:
            end, status = key, 'path_found'; break
        # Separate bounded translation, yaw and q motions. No teleport or
        # preshrink assumption. Combined motions may exist outside this graph.
        neighbors = [(i+1, k, j), (i, (k-1)%yaw_bins, j), (i, (k+1)%yaw_bins, j)]
        neighbors += [(i, k, l) for l in (j-1, j+1) if 0 <= l < len(qs)
                      and abs(qs[l]-qs[j]) <= q_rate_m_s*period_s+1e-10]
        for nxt in neighbors:
            if nxt in visited or not pose_safe(nxt):
                continue
            edge = tuple(sorted((key, nxt)))
            if edge not in edge_cache:
                edge_cache[edge] = transition_clearance_report(geometry, state(key), state(nxt),
                    point_clearance, spacing_m=collision_spacing_m)['clearance_lower_bound_m']
            if edge_cache[edge] < min_clearance_m:
                continue
            candidate = cost+1
            if candidate < costs.get(nxt, math.inf):
                costs[nxt], previous[nxt] = candidate, key
                heapq.heappush(queue, (candidate+heuristic(nxt), candidate, nxt))
    if end is not None:
        keys = [end]
        while keys[-1] != start:
            keys.append(previous[keys[-1]])
        keys.reverse()
        result['trajectory'] = [dict(timestamp_s=index*period_s, state=asdict(state(key)),
            path_index=key[0], progress_m=float(arcs[key[0]]),
            spans_m=geometry.outer_spans(state(key).q).tolist(),
            clearance_lower_bound_m=pose_cache[key]) for index, key in enumerate(keys)]
        result['minimum_transition_clearance_lower_bound_m'] = min(
            edge_cache[tuple(sorted((a, b)))] for a, b in zip(keys[:-1], keys[1:]))
    result.update(status=status, path_found=end is not None, states_examined=len(visited),
                  pose_queries=len(pose_cache), edge_queries=len(edge_cache), elapsed_s=time.monotonic()-started,
                  furthest_path_index=max((key[0] for key in visited), default=0),
                  furthest_progress_m=float(arcs[max((key[0] for key in visited), default=0)]),
                  total_path_length_m=float(arcs[-1]))
    return result


def run(a):
    from cofl.planning.narrow import GroundRaster
    a.output.mkdir(parents=True, exist_ok=False)
    task = json.loads(a.task.read_text())
    manifest = Path(task['manifest'])
    metadata = json.loads(manifest.read_text())
    raster = GroundRaster(np.load(manifest.parent/'free.npy'), metadata['raster']['resolution_m'],
                          -metadata['config']['width']/2)
    clearance = lambda p: raster.point_clearance(p[:, 0], p[:, 1])
    result = solve(np.load(task['path'])[:, :2], clearance,
                   max_seconds=a.max_seconds, max_states=a.max_states)
    result['task'] = task
    (a.output/'results.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('trajectory','task','geometry')}), flush=True)
    if result['path_found']:
        from cofl.simulation.amb_render import video_from_rows
        video_from_rows(a.output/'trajectory.mp4', result['trajectory'],
                        geometry=AmbGeometry(arm1_axis_offset_rad=math.pi/4), fps=5,
                        raster_background=(raster.free, raster.resolution, raster.y_min),
                        title='Privileged full-proxy geometry search; NOT neural policy')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--task', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--max-seconds', type=float, default=180)
    p.add_argument('--max-states', type=int, default=40000)
    run(p.parse_args())
