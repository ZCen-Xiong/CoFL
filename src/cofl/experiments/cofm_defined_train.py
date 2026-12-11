"""Definedness head for the CoF-M field (improve-20261212, field domain learned from the teacher).

The network field is defined on every visible floor point, also under 15-25 cm obstacles whose floor is visible, so the
R2 rule ("both ends have a defined field") never sees an obstacle. The teacher field is undefined there. This trainer
keeps a frozen CoF-M BEV policy (vectors unchanged) and trains only a small head on the decoder's final query
features to predict whether the TEACHER field is defined at the query (teacher grid `collision_free`, point clearance
>= 2 cm in the body-height band). At deployment the field is left undefined where the predicted probability is below
a threshold. Nothing about the robot body enters: the label is the point teacher's own domain.

Queries: per frame, cells of the route's teacher grid that pass the deployed query support (`mask_query`: in the
camera cone, floor projection visible, not behind the depth) - the same points the deployed field is evaluated on -
drawn half from undefined and half from defined cells when both exist. Train routes only; validation houses fix the
selection (lowest validation BCE over periodic evaluations; recorded). Online W&B (project CoF-M).

    python -m cofl.experiments.cofm_defined_train --policy BASE.pt --output DIR [--max-seconds S] [--deadline ISO]
Outputs: DIR/head-selected.pt, DIR/head-last.pt (head + optimizer + step: the last full checkpoint), DIR/config.json,
DIR/metrics.jsonl, DIR/selection.json.
"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace

import numpy as np
from PIL import Image
import torch
from torch import nn
from torch.nn import functional as F

from cofl.experiments.cofm_forward_endpoint_evaluate import mask_query
from cofl.models.cofm import CofMPolicy
from cofl.planning.wide_streamline_guidance import set_sensing_geometry

ROOTS = [Path("artifacts/cof-m/clutter-20261206/dataset"), Path("artifacts/cof-m/height-20261206/dataset")]
HEAD_FORMAT = "cofm_defined_head_v1"


class DefinedHead(nn.Module):
    def __init__(self, d_model, hidden=128):
        super().__init__()
        self.net = nn.Sequential(nn.LayerNorm(d_model), nn.Linear(d_model, hidden), nn.GELU(), nn.Linear(hidden, 1))

    def forward(self, features):
        return self.net(features)[..., 0]


class DefinedBEVHead(nn.Module):
    """v2 (--branch bev): own trainable copy of the base BEV branch (lift + bev_net, warm-started from the base
    weights) whose map is sampled at the query; the MLP sees [frozen decoder features, own BEV features]."""
    kind = "bev"

    def __init__(self, base, hidden=128):
        super().__init__()
        import copy
        c = base.config
        self.lift, self.bev_net = copy.deepcopy(base.lift), copy.deepcopy(base.bev_net)
        self.bev_norm = nn.LayerNorm(c.bev_channels)
        d = base.decoder.feature_norm.normalized_shape[0]
        self.net = nn.Sequential(nn.LayerNorm(d + c.bev_channels), nn.Linear(d + c.bev_channels, hidden), nn.GELU(),
                                 nn.Linear(hidden, 1))

    def bev_map(self, base, maps0, depth_m, goal_ego):
        from types import SimpleNamespace as NS
        from cofl.models.cofm_bev import CofMBEVPolicy
        proxy = NS(config=base.config, bands=base.bands, _cells=base._cells, cell_xy=base.cell_xy,
                   seen_pixel=base.seen_pixel, seen_inside=base.seen_inside, lift=self.lift, bev_net=self.bev_net)
        return CofMBEVPolicy.bev(proxy, maps0, depth_m, goal_ego)

    def forward(self, base, features, query, bev):
        d = base.decoder
        bearing = query[..., 0] * d.hfov_rad / 2
        distance = query[..., 1] * d.bev_x_max
        fw, lf = distance * torch.cos(bearing), distance * torch.sin(bearing)
        grid = torch.stack((lf / d.y_half_m, fw / d.x_max_m * 2 - 1), -1)[:, :, None]
        v = F.grid_sample(bev, grid, mode='bilinear', padding_mode='border', align_corners=False)[..., 0].transpose(1, 2)
        return self.net(torch.cat((features, self.bev_norm(v)), -1))[..., 0]


def encode_parts(model, rgb, depth, goal_ego, valid_mask):
    """CofMBEVPolicy.encode, also returning the stage-1 maps and the metric depth fed to the BEV branch."""
    c = model.config
    good = torch.isfinite(depth) & (depth > 0) & (depth < c.max_depth_m) & valid_mask
    size = (c.image_size,) * 2
    rgb = F.interpolate(rgb, size, mode='bilinear', align_corners=False)
    dn = F.interpolate(torch.where(good, depth, 0) / c.max_depth_m, size, mode='nearest')
    maps, _ = model.backbone((rgb - model.rgb_mean) / model.rgb_std, dn)
    f = model.projection(maps[2]); h, w = f.shape[-2:]
    y, x = torch.meshgrid(torch.linspace(-1, 1, h, device=f.device), torch.linspace(-1, 1, w, device=f.device), indexing='ij')
    tokens = f.flatten(2).transpose(1, 2) + model.position(torch.stack((x, y), -1).reshape(1, -1, 2))
    goal = model.condition(goal_ego / 5)[:, None]
    depth_m = dn * c.max_depth_m
    ctx = (model.norm(torch.cat((tokens, goal), 1)), model.bev(maps[0], depth_m, goal_ego))
    return ctx, maps[0], depth_m


def query_features(decoder, x, query_context):
    """The BEV decoder's final per-query features (CofMBEVDecoder.decode without the vector heads)."""
    from cofl.models.cofl_s import THETA_REF_RAD
    layer_context, bev = query_context
    hfov_bar = decoder.hfov_rad / (2.0 * THETA_REF_RAD)
    local = decoder.pos_proj(torch.cat([x, x[..., 0:1] * hfov_bar], dim=-1))
    feature = decoder.sample(x, bev, decoder.hfov_rad / 2)
    local = local + decoder.bev_in(feature)
    for layer, ctx in zip(decoder.cross_attn_layer, layer_context):
        local = layer.decode(local, ctx)
    return decoder.feature_norm(local) + decoder.bev_out(feature)


def save_head(path, head, base, base_sha, extra=None):
    data = dict(format=HEAD_FORMAT, kind=getattr(head, "kind", "mlp"), base_policy=str(base), base_policy_sha256=base_sha,
                d_model=head.net[1].in_features, hidden=head.net[1].out_features, state_dict=head.state_dict())
    data.update(extra or {})
    tmp = Path(str(path) + ".tmp")
    torch.save(data, tmp)
    tmp.replace(path)


def load_head(path, device="cpu", base=None):
    data = torch.load(path, map_location="cpu", weights_only=False)
    if data.get("format") != HEAD_FORMAT:
        raise ValueError("not a definedness head")
    if data.get("kind", "mlp") == "bev":
        if base is None:
            raise ValueError("a bev definedness head needs its base policy")
        head = DefinedBEVHead(base.cpu(), data["hidden"])
        base.to(device)
    else:
        head = DefinedHead(data["d_model"], data["hidden"])
    head.load_state_dict(data["state_dict"])
    return head.to(device).eval(), data


def routes(split):
    out = []
    for root in ROOTS:
        m = json.loads((root / "dataset.json").read_text())
        for r in m["routes"]:
            if r.get("split") != split:
                continue
            folder = root / r["directory"]
            teacher = Path(r["teacher"]) if r.get("teacher") else None
            if teacher is None or not (teacher / "teacher.npz").exists():
                cand = list((folder.parent / "teachers").glob("*/teacher.npz"))
                if len(cand) != 1:
                    continue
                teacher = cand[0].parent
            out.append((folder, teacher / "teacher.npz"))
    return out


class Frames(torch.utils.data.Dataset):
    def __init__(self, route_list, queries, seed):
        self.items = []
        for folder, teacher in route_list:
            poses = json.loads((folder / "poses.json").read_text())
            self.items += [(folder, teacher, i, p) for i, p in enumerate(poses)]
        self.queries, self.seed, self.cache = queries, seed, {}

    def __len__(self):
        return len(self.items)

    def grid(self, teacher):
        if teacher not in self.cache:
            with np.load(teacher) as z:
                x, y, free = z["x"], z["y"], z["collision_free"]
            X, Y = np.meshgrid(x, y)
            self.cache = {teacher: (np.stack((X.ravel(), Y.ravel()), 1), free.ravel())}
        return self.cache[teacher]

    def __getitem__(self, key):
        index, draw = key
        folder, teacher, i, pose = self.items[index]
        rng = np.random.default_rng([self.seed, draw])
        stem = f"{folder}/{i:06d}"
        rgb = np.asarray(Image.open(stem + "-rgb.png").convert("RGB"))
        depth, valid = np.load(stem + "-depth.npy"), np.load(stem + "-valid.npy")
        xy, free = self.grid(teacher)
        state = SimpleNamespace(xy=np.asarray(pose["state_xy"], float))
        sup = mask_query(xy, state, pose["heading_rad"], (None, depth, valid))
        pos, neg = np.flatnonzero(sup & free), np.flatnonzero(sup & ~free)
        n = self.queries
        kn = min(len(neg), n // 2)
        kp = min(len(pos), n - kn)
        take = np.r_[rng.choice(neg, kn, replace=False) if kn else np.zeros(0, int),
                     rng.choice(pos, kp, replace=False) if kp else np.zeros(0, int)]
        mask = np.zeros(n, bool); mask[:len(take)] = True
        take = np.r_[take, np.zeros(n - len(take), int)]
        p = xy[take] - state.xy
        c, s = np.cos(pose["heading_rad"]), np.sin(pose["heading_rad"])
        local = np.stack((c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1]), 1)
        q = np.stack((np.arctan2(local[:, 1], local[:, 0]) / (np.pi / 4), np.linalg.norm(local, axis=1) / 5.), 1)
        return dict(rgb=torch.from_numpy(rgb.copy()).permute(2, 0, 1), depth=torch.from_numpy(depth)[None],
                    valid=torch.from_numpy(valid)[None], goal=torch.tensor(pose["goal_ego"], dtype=torch.float32),
                    query=torch.from_numpy(q.astype(np.float32)), label=torch.from_numpy(free[take].astype(np.float32)),
                    mask=torch.from_numpy(mask))


class Draws(torch.utils.data.Sampler):
    def __init__(self, n, seed, endless=True):
        self.n, self.seed, self.endless = n, seed, endless

    def __iter__(self):
        draw, epoch = 0, 0
        while True:
            for k in np.random.default_rng([self.seed, epoch]).permutation(self.n):
                yield int(k), draw
                draw += 1
            epoch += 1
            if not self.endless:
                return


def logits(model, head, batch, device):
    rgb, depth = batch["rgb"].to(device).float() / 255, batch["depth"].to(device).float()
    valid, goal, query = batch["valid"].to(device).bool(), batch["goal"].to(device), batch["query"].to(device)
    if getattr(head, "kind", "mlp") == "bev":
        with torch.no_grad():
            ctx, maps0, depth_m = encode_parts(model, rgb, depth, goal, valid)
            feats = query_features(model.decoder, query, model.decoder.prepare_context(ctx))
        return head(model, feats, query, head.bev_map(model, maps0, depth_m, goal))
    with torch.no_grad():
        ctx = model.decoder.prepare_context(model.encode(rgb=rgb, depth=depth, valid_mask=valid, goal_ego=goal))
        feats = query_features(model.decoder, query, ctx)
    return head(feats)


def evaluate(model, head, loader, device, max_batches):
    head.eval()
    tot, n, tp, fn, fp, tn = 0., 0, 0, 0, 0, 0
    with torch.no_grad():
        for k, batch in enumerate(loader):
            if k >= max_batches:
                break
            lg = logits(model, head, batch, device)
            y, m = batch["label"].to(device), batch["mask"].to(device)
            tot += float(F.binary_cross_entropy_with_logits(lg[m], y[m], reduction="sum")); n += int(m.sum())
            pr = lg[m] > 0
            yy = y[m] > .5
            tp += int((pr & yy).sum()); fn += int((~pr & yy).sum()); fp += int((pr & ~yy).sum()); tn += int((~pr & ~yy).sum())
    head.train()
    return dict(bce=tot / max(n, 1), queries=n, undefined_recall=tn / max(tn + fp, 1),
                false_undefined=fn / max(tp + fn, 1), undefined_share=(tn + fp) / max(n, 1))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--policy", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--max-seconds", type=float, default=2400)
    p.add_argument("--deadline", required=True)
    p.add_argument("--frames-per-step", type=int, default=16)
    p.add_argument("--queries", type=int, default=512)
    p.add_argument("--lr", type=float, default=1e-3)
    p.add_argument("--branch", choices=["mlp", "bev"], default="mlp", help="mlp: head on frozen features; bev: + own BEV branch")
    p.add_argument("--lr-branch", type=float, default=1e-4, help="--branch bev: learning rate of the copied BEV branch")
    p.add_argument("--eval-every", type=int, default=300)
    p.add_argument("--eval-batches", type=int, default=60)
    p.add_argument("--seed", type=int, default=23)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--wandb-mode", choices=["online", "disabled"], default="online")
    p.add_argument("--device", default="cuda")
    a = p.parse_args()
    end = min(time.time() + a.max_seconds, datetime.fromisoformat(a.deadline).timestamp())
    torch.manual_seed(a.seed)
    set_sensing_geometry(.25, .15, .25, support_plane_m=0.)        # dataset camera 0.25 m, band 15-25 cm, floor plane
    out = a.output; out.mkdir(parents=True, exist_ok=True)
    base_sha = hashlib.sha256(a.policy.read_bytes()).hexdigest()
    model = CofMPolicy.load(a.policy).to(a.device).eval()
    for q in model.parameters():
        q.requires_grad_(False)
    d = model.decoder.feature_norm.normalized_shape[0]
    if a.branch == "bev":
        head = DefinedBEVHead(model).to(a.device)
        branch = [q for n, q in head.named_parameters() if n.startswith(("lift.", "bev_net."))]
        rest = [q for n, q in head.named_parameters() if not n.startswith(("lift.", "bev_net."))]
        for q in branch + rest:
            q.requires_grad_(True)
        opt = torch.optim.AdamW([dict(params=branch, lr=a.lr_branch), dict(params=rest, lr=a.lr)], weight_decay=1e-4)
    else:
        head = DefinedHead(d).to(a.device)
        opt = torch.optim.AdamW(head.parameters(), lr=a.lr, weight_decay=1e-4)
    train, val = routes("train"), routes("validation")
    tr, va = Frames(train, a.queries, a.seed), Frames(val, a.queries, a.seed + 1)
    tl = torch.utils.data.DataLoader(tr, batch_size=a.frames_per_step, sampler=Draws(len(tr), a.seed),
                                     num_workers=a.workers, persistent_workers=True)
    vl = lambda: torch.utils.data.DataLoader(va, batch_size=a.frames_per_step, sampler=Draws(len(va), 7, endless=False),
                                             num_workers=a.workers)
    root = Path(__file__).resolve().parents[3]
    config = dict(vars(a), policy=str(a.policy), output=str(out), base_policy_sha256=base_sha, d_model=d,
                  train_routes=len(train), train_frames=len(tr), validation_routes=len(va.items) and len(val),
                  validation_frames=len(va), roots=[str(r) for r in ROOTS], label="teacher grid collision_free",
                  selection="lowest validation BCE over the periodic evaluations (fixed validation frames, seed 7)",
                  commit=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip(),
                  source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (out / "config.json").write_text(json.dumps(config, indent=1, default=str))
    import wandb
    run = wandb.init(project="CoF-M", mode=a.wandb_mode, name=out.name, config=config, dir=str(out))
    (out / "wandb-run.json").write_text(json.dumps(dict(id=run.id, url=getattr(run, "url", None))))
    best, step, t0 = None, 0, time.time()
    log = (out / "metrics.jsonl").open("a")
    for batch in tl:
        lg = logits(model, head, batch, a.device)
        y, m = batch["label"].to(a.device), batch["mask"].to(a.device)
        npos, nneg = (y[m] > .5).sum().clamp(min=1), (y[m] < .5).sum().clamp(min=1)
        w = torch.where(y > .5, .5 / npos, .5 / nneg) * m          # equal weight of the two classes per step
        loss = (F.binary_cross_entropy_with_logits(lg, y, reduction="none") * w).sum()
        opt.zero_grad(set_to_none=True); loss.backward(); opt.step()
        step += 1
        done = time.time() >= end
        if step % 50 == 0:
            wandb.log(dict(train_loss=float(loss), undefined_share=float((y[m] < .5).float().mean())), step=step)
        if step % a.eval_every == 0 or done:
            ev = evaluate(model, head, vl(), a.device, a.eval_batches)
            ev.update(step=step, seconds=time.time() - t0)
            log.write(json.dumps(ev) + "\n"); log.flush()
            wandb.log({f"val/{k}": v for k, v in ev.items()}, step=step)
            if best is None or ev["bce"] < best["bce"]:
                best = ev
                save_head(out / "head-selected.pt", head, a.policy, base_sha, dict(step=step, validation=ev))
                (out / "selection.json").write_text(json.dumps(dict(best, rule=config["selection"]), indent=1))
            save_head(out / "head-last.pt", head, a.policy, base_sha,
                      dict(step=step, optimizer=opt.state_dict(), validation=ev))
        if done:
            break
    run.finish()
    print("done", step, best)


if __name__ == "__main__":
    main()
