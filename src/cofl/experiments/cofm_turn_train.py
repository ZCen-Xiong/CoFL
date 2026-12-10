"""Frame-level, turn-balanced training for the single-frame CoF-M field (turnlearn-20261208).

Differences from cofm_window_train (all recorded in config.json):
  * frames, not rolling windows: no temporal term; every step draws FRAMES_PER_STEP independent training frames;
  * turn-balanced queries: per frame, up to TURN_FRACTION of the queries are drawn from the frame's turning labels
    (label vs straight-to-goal >= 30 deg, |label| > 1e-4, goal > 0.1 m away), the rest uniformly from all labels;
  * parameter groups: backbone, the existing decoder/projection weights, and (for --model bev) the new BEV branch,
    each with its own learning rate; linear warm-up, then constant;
  * --model bev wraps the warm start in CofMBEVPolicy (identical outputs at step 0, see cofl.models.cofm_bev);
  * not bit-deterministic (grid_sample/scatter backward); seeds are fixed;
  * policy snapshots every --snapshot-seconds into OUTPUT/snapshots for validation-house selection;
  * optional --ema-decay: an exponential moving average of the weights (does not affect training) is snapshotted
    alongside into OUTPUT/snapshots-ema;
  * optional --mirror P: with probability P a frame is mirrored left-right (image columns reversed; query bearing,
    goal lateral coordinate and label lateral component negated). The camera is a centred pinhole, so the mirrored
    frame is a consistent example of the same task;
  * optional --lr-schedule cosine: after warm-up, every group's rate follows 0.5(1+cos(pi t/T)) of the run's time
    budget T = min(max-seconds, time to deadline) (time-based, recorded).
  * optional --near-wall-weight A (chordrules-20261209 round 3): queries whose stored world point lies closer than
    --near-wall-m to an obstacle (per-scene clearance raster, --clearance-rasters) weigh (1 + A) in the direction and
    magnitude terms. Training-time weighting only; labels and queries are unchanged.
Deployment is unchanged: single RGB-D frame + numeric goal + query.
"""
import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
from PIL import Image
import torch
from torch.nn import functional as F

from cofl.experiments.cofm_long_train import atomic_json, atomic_torch
from cofl.experiments.cofm_storage import require_headroom
from cofl.models.cofm import CofMPolicy
from cofl.models.cofm_bev import FORMAT as BEV_FORMAT, CofMBEVPolicy
from cofl.training.cofm_tracking import CofMTracker
from cofl.training.cofm_window import freeze_batch_norm_statistics

TURN_COS = float(np.cos(np.radians(30)))


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_identity():
    root = Path(__file__).resolve().parents[3]
    files = [Path(__file__), root / 'src/cofl/models/cofm.py', root / 'src/cofl/models/cofm_bev.py',
             root / 'src/cofl/models/cofl_s.py']
    return dict(commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, text=True).strip(),
                files={str(p.relative_to(root)): sha(p) for p in files})


def save_model(model, path):
    fmt = BEV_FORMAT if isinstance(model, CofMBEVPolicy) else 'cofm_point_rgbd_v2'
    atomic_torch(path, dict(format=fmt, config=asdict(model.config), state_dict=model.state_dict()))


def train_frames(root):
    """(folder, index, goal_ego) for every frame of every TRAIN route; validation/test routes are never read."""
    manifest = json.loads((root / 'dataset.json').read_text())
    out = []
    for route in manifest['routes']:
        if route.get('split') != 'train':
            continue
        folder = root / route['directory']
        poses = json.loads((folder / 'poses.json').read_text())
        out += [(str(folder), i, tuple(p['goal_ego'])) for i, p in enumerate(poses)]
    return out


class FrameSet(torch.utils.data.Dataset):
    def __init__(self, frames, queries, turn_fraction, seed, mirror=0., rasters=None, near_m=.1):
        self.frames, self.queries, self.turn_fraction, self.seed = frames, queries, turn_fraction, seed
        self.mirror = mirror
        # optional near-wall weighting: route folder -> world clearance raster (.npz), loaded lazily per worker
        self.rasters, self.near_m, self.cache = rasters, near_m, {}
        self.epoch = 0

    def __len__(self):
        return len(self.frames)

    def __getitem__(self, key):
        index, draw = key
        folder, i, goal = self.frames[index]
        stem = f'{folder}/{i:06d}'
        rng = np.random.default_rng([self.seed, draw])
        rgb = torch.from_numpy(np.asarray(Image.open(stem + '-rgb.png').convert('RGB')).copy()).permute(2, 0, 1)
        depth = torch.from_numpy(np.load(stem + '-depth.npy'))[None]
        with np.load(stem + '-field.npz') as f:
            q, lab = f['query'], f['field']
            xy = f['world_xy'] if self.rasters is not None else None
        b, r = q[:, 0] * np.pi / 4, q[:, 1] * 5
        gd = np.asarray(goal)[None] - np.stack((r * np.cos(b), r * np.sin(b)), 1)
        nl, ng = np.linalg.norm(lab, axis=1), np.linalg.norm(gd, axis=1)
        cos = np.sum(lab * gd, 1) / np.maximum(nl * ng, 1e-12)
        turn = np.flatnonzero((nl > 1e-4) & (ng > .1) & (cos <= TURN_COS))
        k = min(len(turn), int(round(self.turn_fraction * self.queries)))
        take = np.r_[rng.choice(turn, k, replace=False) if k else np.zeros(0, int),
                     rng.integers(len(q), size=self.queries - k)]
        q, lab, goal = q[take].astype(np.float32), lab[take].astype(np.float32), np.asarray(goal, np.float32)
        near = self.near_wall(folder, xy[take]) if self.rasters is not None else np.zeros(len(take), bool)
        if self.mirror and rng.random() < self.mirror:
            rgb, depth = rgb.flip(-1), depth.flip(-1)
            q, lab, goal = q * np.float32([-1, 1]), lab * np.float32([1, -1]), goal * np.float32([1, -1])
        return dict(rgb=rgb, depth=depth, goal=torch.from_numpy(goal.copy()),
                    query=torch.from_numpy(q.copy()), target=torch.from_numpy(lab.copy()),
                    turn_sampled=torch.tensor(k), turn_available=torch.tensor(len(turn)), near=torch.from_numpy(near))

    def near_wall(self, folder, xy):
        """True where the query's world point is closer than near_m to an obstacle (raster cell lookup)."""
        path = self.rasters[str(Path(folder).resolve())]
        if path not in self.cache:
            with np.load(path) as r:
                self.cache[path] = (float(r['x0']), float(r['y0']), float(r['res']), r['clearance'].astype(np.float32))
        x0, y0, res, cl = self.cache[path]
        ix = np.clip(np.rint((xy[:, 0] - x0) / res).astype(int), 0, cl.shape[1] - 1)
        iy = np.clip(np.rint((xy[:, 1] - y0) / res).astype(int), 0, cl.shape[0] - 1)
        return cl[iy, ix] < self.near_m


class Sampler(torch.utils.data.Sampler):
    """Endless seeded permutation over frames; yields (frame index, global draw number)."""
    def __init__(self, n, seed, start_draw=0):
        self.n, self.seed, self.start = n, seed, start_draw

    def __iter__(self):
        draw = self.start
        while True:
            epoch, offset = divmod(draw, self.n)
            order = np.random.default_rng([self.seed, epoch]).permutation(self.n)
            yield int(order[offset]), draw
            draw += 1


def field_loss(prediction, query, target, goal, a, near=None):
    good = torch.linalg.vector_norm(target, dim=-1) > 1e-4
    b, r = query[..., 0] * np.pi / 4, query[..., 1] * 5
    gd = goal[:, None] - torch.stack((r * torch.cos(b), r * torch.sin(b)), -1)
    turn = good & (F.cosine_similarity(target, gd, dim=-1) <= TURN_COS) & (torch.linalg.vector_norm(gd, dim=-1) > .1)
    weight = 1 + a.loss_turn_weight * turn.float()
    if near is not None and a.near_wall_weight:
        weight = weight * (1 + a.near_wall_weight * near.float())
    mse = (weight * ((prediction - target) ** 2).mean(-1)).sum() / weight.sum()
    magnitude = (weight * (torch.linalg.vector_norm(prediction, dim=-1) - torch.linalg.vector_norm(target, dim=-1)) ** 2).sum() / weight.sum()
    one_minus_cos = 1 - F.cosine_similarity(prediction, target, dim=-1)
    direction = (weight * one_minus_cos)[good].sum() / weight[good].sum().clamp_min(1e-9)
    loss = a.loss_mse * mse + a.loss_direction * direction + a.loss_magnitude * magnitude
    with torch.no_grad():
        p_closer = F.cosine_similarity(prediction, gd, dim=-1) > F.cosine_similarity(prediction, target, dim=-1)
        stats = dict(mse=float(mse), magnitude=float(magnitude), direction=float(direction),
                     direction_turn=float(one_minus_cos[turn].mean()) if turn.any() else None,
                     direction_straight=float(one_minus_cos[good & ~turn].mean()) if (good & ~turn).any() else None,
                     collapse_batch=float(p_closer[turn].float().mean()) if turn.any() else None,
                     turn_share=float(turn.float().mean()))
        if near is not None and a.near_wall_weight:
            stats.update(direction_near=float(one_minus_cos[good & near].mean()) if (good & near).any() else None,
                         near_share=float(near.float().mean()))
    return loss, stats


def run(a):
    require_headroom(Path.cwd(), reserve_bytes=3_000_000_000)
    deadline = datetime.fromisoformat(a.deadline)
    if deadline.tzinfo is None or deadline.timestamp() <= time.time():
        raise ValueError('A future, timezone-aware deadline is required')
    out = a.output.absolute(); out.mkdir(parents=True, exist_ok=True); (out / 'snapshots').mkdir(exist_ok=True)
    if a.ema_decay:
        (out / 'snapshots-ema').mkdir(exist_ok=True)
    lock = (out / 'run.lock').open('a'); fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if (out / 'config.json').exists() and not a.resume:
        raise FileExistsError('Use a fresh output or --resume')
    config = dict(format='cofm_turn_training_v1', dataset=str(a.dataset.absolute()),
                  dataset_manifest_sha256=sha(a.dataset / 'dataset.json'), initial=str(a.initial.absolute()),
                  initial_sha256=sha(a.initial), model=a.model, frames_per_step=a.frames_per_step, queries=a.queries,
                  turn_fraction=a.turn_fraction, seed=a.seed, lr_backbone=a.lr_backbone, lr_base=a.lr_base, lr_new=a.lr_new,
                  warmup_steps=a.warmup_steps, weight_decay=1e-4, gradient_clip=1., wandb_mode=a.wandb_mode,
                  ema_decay=a.ema_decay, lr_schedule=a.lr_schedule, mirror=a.mirror,
                  field_loss=dict(mse=a.loss_mse, direction=a.loss_direction, magnitude=a.loss_magnitude, turn_weight=a.loss_turn_weight),
                  temporal='none (frame-level)', batch_norm='fixed running statistics, trainable affine',
                  determinism='seeded, not bit-deterministic (grid_sample / scatter backward)', code=source_identity(),
                  deployment='unchanged single-frame RGB-D + numeric goal + query; no history input')
    if a.near_wall_weight:
        config['field_loss'].update(near_wall=dict(
            weight=a.near_wall_weight, distance_m=a.near_wall_m, rasters=str(a.clearance_rasters.absolute()),
            rasters_index_sha256=sha(a.clearance_rasters / 'index.json'),
            rule='per-query weight x (1 + weight * [world clearance < distance_m]) on the direction and magnitude terms'))
    if a.resume and json.loads((out / 'config.json').read_text()) != config:
        raise ValueError('Immutable configuration/source mismatch; start a new run')
    torch.manual_seed(a.seed); torch.backends.cudnn.benchmark = True
    model = (CofMBEVPolicy.from_policy(a.initial) if a.model == 'bev' else CofMPolicy.load(a.initial)).to(a.device)
    new = model.new_parameter_names() if a.model == 'bev' else set()
    groups = dict(backbone=[], base=[], new=[])
    for name, p in model.named_parameters():
        groups['new' if name in new else 'backbone' if name.startswith('backbone.') else 'base'].append(p)
    lrs = dict(backbone=a.lr_backbone, base=a.lr_base, new=a.lr_new)
    optimizer = torch.optim.AdamW([dict(params=v, lr=lrs[k], name=k) for k, v in groups.items() if v], weight_decay=1e-4)
    ema = {k: v.detach().clone() for k, v in model.state_dict().items()} if a.ema_decay else None
    step, elapsed_before = 0, 0.
    if a.resume:
        state = torch.load(out / 'resume.pt', map_location='cpu', weights_only=True)
        if state['config'] != config:
            raise ValueError('Checkpoint identity mismatch')
        model.load_state_dict(state['state_dict']); optimizer.load_state_dict(state['optimizer'])
        step, elapsed_before = state['step'], state['elapsed_s']; torch.set_rng_state(state['torch_rng'])
        if ema is not None:
            ema = {k: v.to(a.device) for k, v in state['ema'].items()}
    frames = train_frames(a.dataset)
    rasters = None
    if a.near_wall_weight:
        index = json.loads((a.clearance_rasters / 'index.json').read_text())['routes']
        rasters = {k: str(a.clearance_rasters / f'{v}.npz') for k, v in index.items()}
        missing = {str(Path(f).resolve()) for f, _, _ in frames} - set(rasters)
        if missing:
            raise ValueError(f'{len(missing)} training routes have no clearance raster')
    data = FrameSet(frames, a.queries, a.turn_fraction, a.seed, a.mirror, rasters, a.near_wall_m)
    loader = torch.utils.data.DataLoader(data, batch_size=a.frames_per_step,
                                         sampler=Sampler(len(frames), a.seed, step * a.frames_per_step),
                                         num_workers=a.workers, pin_memory=True, persistent_workers=True, prefetch_factor=4)
    # 'disabled' only for explicit local smoke tests; real runs are online.
    tracker = CofMTracker(out, config, mode=a.wandb_mode, project='CoF-M', entity=a.wandb_entity, resume=a.resume)
    atomic_json(out / 'config.json', config)
    with (out / 'requests.jsonl').open('a') as f:
        f.write(json.dumps(dict(max_seconds=a.max_seconds, deadline=a.deadline, train_frames=len(frames),
                                started_at_utc=datetime.now(timezone.utc).isoformat(), pid=os.getpid())) + '\n')
    stop = [False]
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
    model.train(); freeze_batch_norm_statistics(model)
    started = time.monotonic(); last_save = last_snap = started; initial = step
    budget = max(1., min(a.max_seconds, deadline.timestamp() - time.time()) + elapsed_before)

    def snapshot(name):
        save_model(model, out / 'snapshots' / name)
        if ema is not None:
            live = {k: v.detach().clone() for k, v in model.state_dict().items()}
            model.load_state_dict(ema); save_model(model, out / 'snapshots-ema' / name); model.load_state_dict(live)

    def elapsed():
        return elapsed_before + time.monotonic() - started

    def checkpoint(kind):
        require_headroom(Path.cwd(), reserve_bytes=1_000_000_000)
        torch.cuda.synchronize()
        atomic_torch(out / 'resume.pt', dict(config=config, state_dict=model.state_dict(), optimizer=optimizer.state_dict(),
                                              step=step, elapsed_s=elapsed(), torch_rng=torch.get_rng_state(), ema=ema))
        save_model(model, out / 'policy-last.pt')
        measured = max(time.monotonic() - started, 1e-9)
        atomic_json(out / 'status.json', dict(status=kind, pid=os.getpid(), step=step, elapsed_s=elapsed(),
            frames_seen=step * a.frames_per_step, train_frames=len(frames), epochs=step * a.frames_per_step / len(frames),
            seconds_per_step=measured / max(step - initial, 1),
            wandb=json.loads((out / 'wandb-run.json').read_text()) if (out / 'wandb-run.json').exists() else None,
            updated_at_utc=datetime.now(timezone.utc).isoformat()))

    failed = False
    try:
        checkpoint('running')
        if step == 0:
            snapshot('policy-step0000000.pt')
        for batch in loader:
            if stop[0] or time.monotonic() - started >= a.max_seconds or time.time() >= deadline.timestamp():
                break
            scale = min(1., (step + 1) / max(a.warmup_steps, 1))
            if a.lr_schedule == 'cosine':
                scale *= .5 * (1 + np.cos(np.pi * min(elapsed() / budget, 1.)))
            for g in optimizer.param_groups:
                g['lr'] = lrs[g['name']] * scale
            batch = {k: v.to(a.device, non_blocking=True) for k, v in batch.items()}
            prediction = model(batch['query'], rgb=batch['rgb'].float() / 255, depth=batch['depth'], goal_ego=batch['goal'])
            loss, stats = field_loss(prediction, batch['query'], batch['target'], batch['goal'], a, batch['near'])
            if not torch.isfinite(loss):
                raise RuntimeError('Nonfinite loss')
            optimizer.zero_grad(set_to_none=True); loss.backward()
            norm = torch.nn.utils.clip_grad_norm_(model.parameters(), 1., error_if_nonfinite=True)
            optimizer.step(); step += 1
            if ema is not None:
                with torch.no_grad():
                    for k, v in model.state_dict().items():
                        if v.dtype.is_floating_point:
                            ema[k].mul_(a.ema_decay).add_(v.detach(), alpha=1 - a.ema_decay)
                        else:
                            ema[k].copy_(v)
            if step % 20 == 0:
                tracker.log({**{'train/' + k: v for k, v in stats.items() if v is not None}, 'train/loss': float(loss),
                             'train/gradient_norm': float(norm), 'train/epochs': step * a.frames_per_step / len(frames),
                             'train/turn_sampled': float(batch['turn_sampled'].float().mean()),
                             'train/turn_available': float(batch['turn_available'].float().mean())}, step)
                with (out / 'batches.jsonl').open('a') as f:
                    f.write(json.dumps(dict(step=step, loss=float(loss), norm=float(norm), **stats)) + '\n')
            now = time.monotonic()
            if now - last_snap >= a.snapshot_seconds:
                snapshot(f'policy-step{step:07d}.pt'); last_snap = now
            if now - last_save >= a.checkpoint_seconds:
                checkpoint('running'); last_save = now
        snapshot(f'policy-step{step:07d}.pt')
        checkpoint('stopped')
    except BaseException:
        failed = True
        atomic_json(out / 'failure.json', dict(step=step, pid=os.getpid(), message='last complete resume.pt retained'))
        raise
    finally:
        tracker.finish(failed=failed)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--dataset', type=Path, required=True); p.add_argument('--initial', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True); p.add_argument('--model', choices=['base', 'bev'], required=True)
    p.add_argument('--frames-per-step', type=int, default=16); p.add_argument('--queries', type=int, default=512)
    p.add_argument('--turn-fraction', type=float, default=.5); p.add_argument('--seed', type=int, default=17)
    p.add_argument('--lr-backbone', type=float, default=1e-5); p.add_argument('--lr-base', type=float, default=3e-5)
    p.add_argument('--lr-new', type=float, default=3e-4); p.add_argument('--warmup-steps', type=int, default=300)
    p.add_argument('--loss-mse', type=float, default=0.); p.add_argument('--loss-direction', type=float, default=1.)
    p.add_argument('--loss-magnitude', type=float, default=10.); p.add_argument('--loss-turn-weight', type=float, default=0.)
    p.add_argument('--near-wall-weight', type=float, default=0.); p.add_argument('--near-wall-m', type=float, default=.10)
    p.add_argument('--clearance-rasters', type=Path, help='index.json + rasters (artifacts/cof-m/chordrules-20261209/clearance_rasters.py)')
    p.add_argument('--max-seconds', type=float, required=True); p.add_argument('--deadline', required=True)
    p.add_argument('--snapshot-seconds', type=float, default=900); p.add_argument('--checkpoint-seconds', type=float, default=300)
    p.add_argument('--workers', type=int, default=6); p.add_argument('--resume', action='store_true')
    p.add_argument('--wandb-mode', choices=['online', 'disabled'], default='online')
    p.add_argument('--mirror', type=float, default=0.); p.add_argument('--ema-decay', type=float, default=0.); p.add_argument('--lr-schedule', choices=['constant', 'cosine'], default='constant')
    p.add_argument('--device', default='cuda'); p.add_argument('--wandb-entity', default='zicenxiong42-the-university-of-tokyo')
    run(p.parse_args())


if __name__ == '__main__':
    main()
