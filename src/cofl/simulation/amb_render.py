"""Small standalone renderer for the explicitly simplified AMB geometry.

Uses Matplotlib and OpenCV already present in the project; never synthesizes
camera RGB-D. Supply actual Habitat frames to the video API when available.
"""
from __future__ import annotations
import argparse
from dataclasses import asdict
import json
import math
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/cofm-amb-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle
import numpy as np

from cofl.simulation.amb import AmbGeometry, AmbState, clearance_report
from cofl.simulation.video import H264Writer


def video_from_rows(path, rows, *, geometry, rgbd_folder=None, **kwargs):
    """Adapter for JSON rows {'state':{x,y,yaw,q}} or flat state dictionaries.

    Optional recorded measurements: frame-00000-rgb.png and frame-00000-depth.npy
    (depth in metres). Missing observations are an error, never fabricated.
    """
    from PIL import Image
    states = []
    for row in rows:
        value = row.get('state', row)
        states.append(AmbState(**{k: value[k] for k in ('x', 'y', 'yaw', 'q')}))
    frames = None
    if rgbd_folder is not None:
        folder = Path(rgbd_folder)
        frames = [(np.asarray(Image.open(folder/f'frame-{i:05d}-rgb.png').convert('RGB')),
                   np.load(folder/f'frame-{i:05d}-depth.npy')) for i in range(len(states))]
    if 'timestamps_s' not in kwargs and all('timestamp_s' in row for row in rows):
        kwargs['timestamps_s'] = [row['timestamp_s'] for row in rows]
    return video(path, states, geometry=geometry, rgbd_frames=frames, **kwargs)


def draw_proxy(ax, geometry, state, *, color='#196e89', alpha=.7):
    for _, a, b, radius in geometry.parts(state):
        delta = b-a
        if np.linalg.norm(delta) > 0:
            normal = np.array([-delta[1], delta[0]])/np.linalg.norm(delta)*radius
            ax.add_patch(Polygon([a+normal, b+normal, b-normal, a-normal],
                                 color=color, alpha=alpha, linewidth=0))
        for point in (a, b):
            ax.add_patch(Circle(point, radius, color=color, alpha=alpha, linewidth=0))
    heading = geometry.camera_pose(state)['heading_rad']
    axis = np.array([np.cos(heading), np.sin(heading)])
    ax.arrow(*state.xy, *(axis*.4), width=.012, color='#e8a43b', zorder=10)


def video(path, states, *, geometry, boxes=(), bounds=None, rgbd_frames=None,
          field_samples=None, raster_background=None, timestamps_s=None,
          fps=5, title='AMB geometric diagnostic'):
    """Render top-down, third-person and optional measured RGB/depth as MP4.

    boxes are (xmin,xmax,ymin,ymax) extrusion proxies. rgbd_frames is optional
    [(RGB HWC uint8, depth HW metres)] matched to states. field_samples is
    optional [(XY Nx2, flow Nx2)] in world coordinates. No inference is done.
    """
    import cv2
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    states = list(states)
    if not states:
        raise ValueError('Nonempty states required')
    if rgbd_frames is not None and len(rgbd_frames) != len(states):
        raise ValueError('RGB-D frame count must match actual states')
    if timestamps_s is None:
        timestamps_s = np.arange(len(states))/fps
    timestamps_s = np.asarray(timestamps_s, dtype=float)
    if timestamps_s.shape != (len(states),) or not np.isfinite(timestamps_s).all() or np.any(np.diff(timestamps_s)<0):
        raise ValueError('One finite monotonic physical timestamp per state required')
    xy = np.array([s.xy for s in states])
    if bounds is None:
        bounds = [xy[:, 0].min()-1, xy[:, 0].max()+1,
                  xy[:, 1].min()-1, xy[:, 1].max()+1]
    raster_plot = None
    if raster_background is not None:
        free, resolution, ymin = raster_background
        free = np.asarray(free, dtype=bool)
        lo_x = max(0, int(math.floor(bounds[0]/resolution)))
        hi_x = min(free.shape[1], int(math.ceil(bounds[1]/resolution))+1)
        lo_y = max(0, int(math.floor((bounds[2]-ymin)/resolution)))
        hi_y = min(free.shape[0], int(math.ceil((bounds[3]-ymin)/resolution))+1)
        crop = free[lo_y:hi_y, lo_x:hi_x]
        extent = ((lo_x-.5)*resolution, (hi_x-.5)*resolution,
                  ymin+(lo_y-.5)*resolution, ymin+(hi_y-.5)*resolution)
        occupied = np.argwhere(~crop)
        occupied = occupied[::max(1, len(occupied)//1200)]
        raster_plot = (crop, extent, (occupied[:, 1]+lo_x)*resolution,
                       ymin+(occupied[:, 0]+lo_y)*resolution)
    fig = plt.figure(figsize=(12, 7), dpi=90)
    writer = H264Writer(path, fps, (1080, 630))
    if not writer.isOpened():
        plt.close(fig)
        raise RuntimeError('ffmpeg H.264 writer unavailable; no video was written')
    try:
        for index, state in enumerate(states):
            fig.clear()
            top = fig.add_subplot(221)
            side = fig.add_subplot(222, projection='3d')
            if raster_plot is not None:
                crop, extent, ox, oy = raster_plot
                top.imshow(crop, origin='lower', extent=extent, cmap='Greys_r', vmin=0, vmax=1, alpha=.5)
                side.scatter(ox, oy, np.zeros_like(ox), s=1, color='#82978b', alpha=.5)
            for xmin, xmax, ymin, ymax in boxes:
                top.add_patch(Rectangle((xmin, ymin), xmax-xmin, ymax-ymin, color='#82978b'))
                side.bar3d(xmin, ymin, 0, xmax-xmin, ymax-ymin, .65, color='#82978b', alpha=.5)
            top.plot(xy[:index+1, 0], xy[:index+1, 1], color='#d07c22', lw=1)
            draw_proxy(top, geometry, state)
            if field_samples is not None:
                points, vectors = field_samples[index]
                top.quiver(points[:, 0], points[:, 1], vectors[:, 0], vectors[:, 1],
                           color='#94bca9', alpha=.6)
            top.set(xlim=bounds[:2], ylim=bounds[2:], aspect='equal', title='Planar full proxy + camera heading')
            for _, a, b, radius in geometry.parts(state):
                z = geometry.camera_height_m
                side.plot([a[0], b[0]], [a[1], b[1]], [z, z], lw=max(2, radius*90), color='#196e89')
                theta = np.linspace(0, 2*np.pi, 25)
                for p in (a, b):
                    side.plot(p[0]+radius*np.cos(theta), p[1]+radius*np.sin(theta),
                              np.full_like(theta, z), color='#196e89', lw=.8)
            side.set(xlim=bounds[:2], ylim=bounds[2:], zlim=(0, .8),
                     title='Third person: planar raster proxy' if raster_plot is not None else 'Third person: extruded diagnostic obstacles')
            side.view_init(elev=55, azim=-70)
            rgbax, dax = fig.add_subplot(223), fig.add_subplot(224)
            if rgbd_frames is None:
                for ax in (rgbax, dax):
                    ax.text(.5, .5, 'No camera measurement supplied\nGeometry-only diagnostic',
                            ha='center', va='center', transform=ax.transAxes)
            else:
                rgb, depth = rgbd_frames[index]
                rgbax.imshow(rgb)
                dax.imshow(depth, cmap='viridis', vmin=0, vmax=5)
            rgbax.set_title('Actual RGB' if rgbd_frames is not None else 'RGB unavailable')
            dax.set_title('Actual depth / m' if rgbd_frames is not None else 'Depth unavailable')
            for ax in (rgbax, dax):
                ax.axis('off')
            spans = geometry.outer_spans(state.q)
            fig.suptitle(f'{title}\nt={timestamps_s[index]:.1f}s | q={state.q:.3f}m | spans={spans[0]:.3f}/{spans[1]:.3f}m | NO DYNAMICS')
            fig.tight_layout()
            fig.canvas.draw()
            pixels = np.asarray(fig.canvas.buffer_rgba())[..., :3]
            writer.write(cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR))
            if index == len(states)//2:
                fig.savefig(path.with_suffix('.png'))
    finally:
        writer.release()
        plt.close(fig)
    capture = cv2.VideoCapture(str(path))
    frame_count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    capture.release()
    if frame_count != len(states):
        raise RuntimeError(f'Video frame verification failed: {frame_count}/{len(states)}')
    return dict(path=str(path), frames=frame_count, fps=fps,
                rgbd_source='actual supplied frames' if rgbd_frames is not None else 'none; geometry only')


def demo(output):
    output.mkdir(parents=True, exist_ok=False)
    geometry = AmbGeometry(arm1_axis_offset_rad=math.pi/4)
    boxes = [(2, 2.2, -1.2, -.35), (2, 2.2, .35, 1.2),
             (5, 5.2, -1.2, -.35), (5, 5.2, .35, 1.2)]
    def clearance(points):
        result = 1.2-np.abs(points[:, 1])
        for xmin, xmax, ymin, ymax in boxes:
            center = np.array([(xmin+xmax)/2, (ymin+ymax)/2])
            half = np.array([(xmax-xmin)/2, (ymax-ymin)/2])
            d = np.abs(points-center)-half
            distance = np.linalg.norm(np.maximum(d, 0), axis=1)+np.minimum(d.max(axis=1), 0)
            result = np.minimum(result, distance)
        return result
    states, rows = [], []
    for index, x in enumerate(np.linspace(.5, 7, 66)):
        # Explicit oracle schedule, NOT flow following and NOT a learned policy.
        distance = min(abs(x-2.1), abs(x-5.1))
        q = .1*np.clip((1.1-distance)/.5, 0, 1)
        state = AmbState(x, 0, yaw=-math.pi/4, q=float(q))
        states.append(state)
        rows.append(dict(timestamp_s=index*.5, state=asdict(state),
                         spans_m=geometry.outer_spans(q).tolist(),
                         clearance=clearance_report(geometry, state, clearance)))
    result = video(output/'geometry-demo.mp4', states, geometry=geometry, boxes=boxes,
                   bounds=(0, 7.8, -1.2, 1.2), fps=2, title='Synthetic two-door oracle schedule; NOT network')
    result.update(geometry=geometry.description(), rows=rows,
                  scope='Kinematics renderer smoke test only; prescribed oracle q, not a planner or neural success',
                  min_clearance_lower_bound_m=min(r['clearance']['clearance_lower_bound_m'] for r in rows))
    (output/'demo.json').write_text(json.dumps(result, indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo-output', type=Path, required=True)
    demo(parser.parse_args().demo_output)
