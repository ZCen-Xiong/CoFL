"""CoF-M policy with a depth-lifted bird's-eye-view (BEV) branch in the query decoder (turnlearn-20261208).

Inputs and outputs are those of CofMPolicy: one RGB-D frame, the numeric ego goal and query points
(bearing / (hfov/2), range / 5 m); the output is a 2-D ego field vector per query. No history, no language.

The BEV branch (all geometry from the dataset's level pinhole camera: source 320x240, hfov 90 deg, height 0.25 m):
  1. every depth pixel is lifted to ego (forward, left, height); point counts per height band are binned into a
     5 cm grid (forward 0..5.6 m, left -3.6..3.6 m);
  2. for every grid cell, the floor point and the 0.2 m point are projected into the image; a cell counts as seen
     when the point is in the frame and not behind the measured depth (+10 cm), as in the label visibility test;
  3. DFormer stage-1 features (56x56) are scattered into the grid (mean over the pixels that land in a cell);
  4. goal channels (goal - cell, distance, unit direction) and cell coordinates are appended;
  5. a U-Net runs over the grid (receptive field covers the whole grid at 1/16 resolution);
  6. the output is bilinearly sampled at every query and added to the existing CoFL-S decoder twice: to the query
     embedding before cross-attention and to the features before the heads, both through zero-initialized
     projections. With those projections at zero the model equals the warm-start CofMPolicy exactly.
"""
from dataclasses import asdict, dataclass
import math

import torch
from torch import nn
from torch.nn import functional as F

from .cofl_s import THETA_REF_RAD, CoFLSFieldDecoder
from .cofm import CofMConfig, CofMPolicy

FORMAT = 'cofm_point_rgbd_bev_v1'


@dataclass(frozen=True)
class CofMBEVConfig(CofMConfig):
    cell_m: float = .05
    x_max_m: float = 5.6
    y_half_m: float = 3.6
    camera_height_m: float = .25
    hfov_deg: float = 90.
    source_width: int = 320
    source_height: int = 240
    bands: tuple = (.05, .15, .30, .60)
    lift_channels: int = 32
    bev_channels: int = 64
    visibility_tol_m: float = .10
    seen_heights: tuple = (0., .20)

    def __post_init__(self):
        object.__setattr__(self, 'bands', tuple(float(b) for b in self.bands))
        object.__setattr__(self, 'seen_heights', tuple(float(h) for h in self.seen_heights))

    @property
    def grid(self):
        return round(self.x_max_m / self.cell_m), round(2 * self.y_half_m / self.cell_m)


def _block(cin, cout):
    return nn.Sequential(nn.Conv2d(cin, cout, 3, padding=1), nn.GroupNorm(8, cout), nn.GELU(),
                         nn.Conv2d(cout, cout, 3, padding=1), nn.GroupNorm(8, cout), nn.GELU())


class BEVNet(nn.Module):
    """U-Net over the BEV grid; strided convolutions down, transposed convolutions up."""
    def __init__(self, cin, cout, widths=(48, 96, 160, 224, 256)):
        super().__init__()
        self.enc = nn.ModuleList([_block(cin, widths[0])] + [_block(a, b) for a, b in zip(widths, widths[1:])])
        self.down = nn.ModuleList([nn.Conv2d(w, w, 2, stride=2) for w in widths[:-1]])
        self.up = nn.ModuleList([nn.ConvTranspose2d(b, b, 2, stride=2) for b in widths[1:]])
        self.dec = nn.ModuleList([_block(b + a, a) for a, b in zip(widths, widths[1:])])
        self.out = nn.Conv2d(widths[0], cout, 1)

    def forward(self, x):
        skips = []
        for i, enc in enumerate(self.enc):
            x = enc(x)
            if i < len(self.down):
                skips.append(x)
                x = self.down[i](x)
        for i in reversed(range(len(self.dec))):
            x = self.dec[i](torch.cat((self.up[i](x), skips[i]), 1))
        return self.out(x)


class CofMBEVDecoder(CoFLSFieldDecoder):
    """CoFL-S decoder whose context is (image tokens, BEV feature map)."""
    def __init__(self, d_model, bev_channels, x_max_m, y_half_m):
        super().__init__(d_model=d_model, num_heads=8, num_layers=2, dropout=0)
        self.x_max_m, self.y_half_m = float(x_max_m), float(y_half_m)
        self.bev_norm = nn.LayerNorm(bev_channels)
        self.bev_in = nn.Linear(bev_channels, d_model)
        self.bev_out = nn.Linear(bev_channels, d_model)
        for layer in (self.bev_in, self.bev_out):
            nn.init.zeros_(layer.weight); nn.init.zeros_(layer.bias)

    def prepare_context(self, context):
        tokens, bev = context
        return super().prepare_context(tokens), bev

    def sample(self, x, bev, half_fov):
        bearing = x[..., 0] * half_fov
        distance = x[..., 1] * self.bev_x_max
        forward, left = distance * torch.cos(bearing), distance * torch.sin(bearing)
        grid = torch.stack((left / self.y_half_m, forward / self.x_max_m * 2 - 1), -1)[:, :, None]
        values = F.grid_sample(bev, grid, mode='bilinear', padding_mode='border', align_corners=False)
        return self.bev_norm(values[..., 0].transpose(1, 2))

    def decode(self, x, query_context, *, hfov_rad=None):
        layer_context, bev = query_context
        if x.ndim != 3 or x.shape[-1] != 2:
            raise ValueError('query must have shape [B,N,2]')
        if len(layer_context) != len(self.cross_attn_layer):
            raise ValueError('query context must contain one key/value pair per decoder layer')
        if hfov_rad is not None and abs(float(torch.as_tensor(hfov_rad).reshape(-1)[0]) - float(self.hfov_rad)) > 1e-6:
            raise ValueError('The BEV branch is built for the fixed training field of view')
        hfov_bar = self.hfov_rad / (2.0 * THETA_REF_RAD)
        theta_bar = x[..., 0:1] * hfov_bar
        local = self.pos_proj(torch.cat([x, theta_bar], dim=-1))
        feature = self.sample(x, bev, self.hfov_rad / 2)
        local = local + self.bev_in(feature)
        for layer, ctx in zip(self.cross_attn_layer, layer_context):
            local = layer.decode(local, ctx)
        features = self.feature_norm(local) + self.bev_out(feature)
        return F.normalize(self.dir_head(features), dim=-1, eps=1e-08) * self.mag_head(features)


class CofMBEVPolicy(CofMPolicy):
    def __init__(self, config=None):
        config = config or CofMBEVConfig()
        if not isinstance(config, CofMBEVConfig):
            raise TypeError('CofMBEVConfig required')
        super().__init__(config)
        c = config
        H, W = c.grid
        if H % 16 or W % 16:
            raise ValueError('BEV grid dimensions must be divisible by 16')
        self.decoder = CofMBEVDecoder(c.d_model, c.bev_channels, c.x_max_m, c.y_half_m)
        self.lift = nn.Conv2d(32, c.lift_channels, 1)
        self.bands = len(c.bands) + 1
        cin = c.lift_channels + 1 + self.bands + len(c.seen_heights) + 5 + 2
        self.bev_net = BEVNet(cin, c.bev_channels)
        self._geometry()

    def _geometry(self):
        c = self.config; S = c.image_size; H, W = c.grid
        f = c.source_width / 2 / math.tan(math.radians(c.hfov_deg) / 2)
        u = (torch.arange(S, dtype=torch.float64) + .5) * c.source_width / S - .5
        v = (torch.arange(S, dtype=torch.float64) + .5) * c.source_height / S - .5
        right = ((u - c.source_width / 2) / f)[None].expand(S, S)
        down = ((v - c.source_height / 2) / f)[:, None].expand(S, S)
        self.register_buffer('ray_right', right.float().contiguous(), persistent=False)
        self.register_buffer('ray_down', down.float().contiguous(), persistent=False)
        forward = (torch.arange(H, dtype=torch.float64) + .5) * c.cell_m
        left = -c.y_half_m + (torch.arange(W, dtype=torch.float64) + .5) * c.cell_m
        fw, lf = torch.meshgrid(forward, left, indexing='ij')
        self.register_buffer('cell_xy', torch.stack((fw, lf)).float(), persistent=False)
        pixels, inside = [], []
        for h in c.seen_heights:
            # Same projection as the label visibility test (source pixels), mapped to the resized image.
            us = c.source_width / 2 - lf / fw * f
            vs = c.source_height / 2 + (c.camera_height_m - h) / fw * f
            ok = (us >= 0) & (us < c.source_width) & (vs >= 0) & (vs < c.source_height) & (fw > .05)
            ui = ((us.round().clamp(0, c.source_width - 1) + .5) * S / c.source_width - .5).round().clamp(0, S - 1)
            vi = ((vs.round().clamp(0, c.source_height - 1) + .5) * S / c.source_height - .5).round().clamp(0, S - 1)
            pixels.append((vi * S + ui).long()); inside.append(ok)
        self.register_buffer('seen_pixel', torch.stack(pixels).reshape(len(pixels), -1), persistent=False)
        self.register_buffer('seen_inside', torch.stack(inside).reshape(len(inside), -1), persistent=False)

    def _cells(self, depth_m):
        """Cell index (or H*W for out of grid / invalid) and height of every pixel of a [B,1,h,w] depth map."""
        c = self.config; H, W = c.grid
        s = self.config.image_size // depth_m.shape[-1]
        right = self.ray_right[s // 2::s, s // 2::s]; down = self.ray_down[s // 2::s, s // 2::s]
        d = depth_m[:, 0]
        forward, left, height = d, -d * right, c.camera_height_m - d * down
        i = torch.floor(forward / c.cell_m); j = torch.floor((left + c.y_half_m) / c.cell_m)
        ok = (d > 0) & (i >= 0) & (i < H) & (j >= 0) & (j < W)
        index = torch.where(ok, i * W + j, torch.full_like(i, H * W)).long().flatten(1)
        return index, height.flatten(1), ok.flatten(1)

    def bev(self, maps0, depth_m, goal_ego):
        c = self.config; H, W = c.grid; B = depth_m.shape[0]; N = H * W
        with torch.no_grad():
            index, height, ok = self._cells(depth_m)
            band = torch.bucketize(height, torch.tensor(c.bands, device=height.device))
            counts = torch.zeros(B, self.bands * (N + 1), device=depth_m.device)
            counts.scatter_add_(1, band * (N + 1) + index, ok.float())
            counts = torch.log1p(counts.view(B, self.bands, N + 1)[..., :N])
            flat = depth_m.flatten(1)
            seen = []
            for k in range(len(c.seen_heights)):
                at = flat[:, self.seen_pixel[k]]
                fw = self.cell_xy[0].flatten()[None]
                seen.append(self.seen_inside[k][None] & (at > 0) & (fw <= at + c.visibility_tol_m))
            seen = torch.stack(seen, 1).float()
            rel = (goal_ego[:, :, None, None] - self.cell_xy[None]) / 5.
            dist = torch.linalg.vector_norm(rel, dim=1, keepdim=True)
            goal = torch.cat((rel, dist, rel / dist.clamp_min(1e-3)), 1)
            coords = (self.cell_xy / 5.)[None].expand(B, -1, -1, -1)
        features = self.lift(maps0)
        s = depth_m.shape[-1] // maps0.shape[-1]
        lift_index, _, lift_ok = self._cells(depth_m[..., s // 2::s, s // 2::s])
        C = features.shape[1]
        summed = torch.zeros(B, C, N + 1, device=features.device, dtype=features.dtype)
        summed = summed.scatter_add(2, lift_index[:, None].expand(B, C, -1), features.flatten(2) * lift_ok[:, None])
        number = torch.zeros(B, 1, N + 1, device=features.device).scatter_add_(2, lift_index[:, None], lift_ok[:, None].float())
        lifted = (summed / number.clamp_min(1.))[..., :N]
        grid = torch.cat((lifted, torch.log1p(number[..., :N]), counts, seen), 1).view(B, -1, H, W)
        return self.bev_net(torch.cat((grid, goal, coords), 1))

    def encode(self, rgb, depth, goal_ego, valid_mask=None):
        if rgb.ndim != 4 or rgb.shape[1] != 3 or depth.shape != (rgb.shape[0], 1, *rgb.shape[-2:]):
            raise ValueError('Aligned RGB [B,3,H,W] and metric depth [B,1,H,W] required')
        if not rgb.is_floating_point() or not torch.isfinite(rgb).all() or (rgb < 0).any() or (rgb > 1).any():
            raise ValueError('RGB must be float in [0,1]')
        if goal_ego.shape != (rgb.shape[0], 2) or not torch.isfinite(goal_ego).all():
            raise ValueError('goal_ego must be finite [B,2]')
        c = self.config
        if rgb.shape[-2:] != (c.image_size, c.image_size) and rgb.shape[-2:] != (c.source_height, c.source_width):
            raise ValueError('The BEV geometry assumes the training camera resolution')
        good = torch.isfinite(depth) & (depth > 0) & (depth < c.max_depth_m)
        if valid_mask is not None:
            if valid_mask.shape != depth.shape or valid_mask.dtype != torch.bool:
                raise ValueError('valid_mask must be bool and match depth')
            good &= valid_mask
        size = (c.image_size,) * 2
        rgb = F.interpolate(rgb, size, mode='bilinear', align_corners=False)
        depth = F.interpolate(torch.where(good, depth, 0) / c.max_depth_m, size, mode='nearest')
        maps, _ = self.backbone((rgb - self.rgb_mean) / self.rgb_std, depth)
        f = self.projection(maps[2]); h, w = f.shape[-2:]
        y, x = torch.meshgrid(torch.linspace(-1, 1, h, device=f.device), torch.linspace(-1, 1, w, device=f.device), indexing='ij')
        tokens = f.flatten(2).transpose(1, 2) + self.position(torch.stack((x, y), -1).reshape(1, -1, 2))
        goal = self.condition(goal_ego / 5)[:, None]
        return self.norm(torch.cat((tokens, goal), 1)), self.bev(maps[0], depth * c.max_depth_m, goal_ego)

    def save(self, path):
        torch.save(dict(format=FORMAT, config=asdict(self.config), state_dict=self.state_dict()), path)

    def new_parameter_names(self):
        return {n for n, _ in self.named_parameters() if n.startswith(('lift.', 'bev_net.', 'decoder.bev_'))}

    @classmethod
    def from_policy(cls, path, config=None):
        """Warm start: every CofMPolicy weight copied; the BEV branch is new and its injections are zero."""
        base = CofMPolicy.load(path)
        model = cls(config or CofMBEVConfig(**asdict(base.config)))
        missing, unexpected = model.load_state_dict(base.state_dict(), strict=False)
        if unexpected or set(missing) - {k for k in model.state_dict() if k.startswith(('lift.', 'bev_net.', 'decoder.bev_'))}:
            raise ValueError(f'Warm start mismatch: missing={missing} unexpected={unexpected}')
        return model

    @classmethod
    def load(cls, path):
        data = torch.load(path, map_location='cpu', weights_only=True)
        if data.get('format') != FORMAT:
            raise ValueError('Expected a BEV CoF-M checkpoint')
        model = cls(CofMBEVConfig(**data['config'])); model.load_state_dict(data['state_dict'], strict=True)
        return model
