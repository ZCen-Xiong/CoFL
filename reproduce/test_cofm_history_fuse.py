"""improve-20261212: history fusion of the field (--history-fuse / --history-agree). Default behaviour unchanged."""
from types import SimpleNamespace

import numpy as np

import cofl.experiments.cofm_pureflow_evaluate as ev


class _Fields:
    def __init__(self, table):
        self.table = table      # frame id -> constant vector

    def make(self, state, yaw, frame, goal):
        v = np.asarray(self.table[frame], float)
        return lambda p: np.repeat(v[None], len(np.atleast_2d(p)), 0)


def _patch(monkeypatch, support):
    # frame id -> boolean support for every query point
    monkeypatch.setattr(ev, "mask_query", lambda p, pose, yaw, frame: np.full(len(p), support[frame]))


def _past(ids):
    return [(SimpleNamespace(xy=np.zeros(2)), 0., i) for i in ids]   # oldest first, as in the evaluator


def test_default_is_newest(monkeypatch):
    _patch(monkeypatch, {0: True, 1: True, 2: True})
    f = ev.history_field(_Fields({0: [1, 0], 1: [0, 1], 2: [0, 2]}), _past([0, 1, 2]), None)
    assert np.allclose(f(np.zeros((3, 2))), [[0, 2]] * 3)


def test_fuse_averages_directions_keeps_newest_magnitude(monkeypatch):
    _patch(monkeypatch, {0: True, 1: True, 2: True})
    f = ev.history_field(_Fields({0: [5, 0], 1: [1, 0], 2: [0, 2]}), _past([0, 1, 2]), None, fuse=2)
    out = f(np.zeros((1, 2)))[0]          # frames 2 and 1: directions (0,1) and (1,0), magnitude of frame 2
    assert np.allclose(out, 2 * np.array([1, 1]) / np.sqrt(2))


def test_fuse_skips_unsupported_frames(monkeypatch):
    _patch(monkeypatch, {0: True, 1: False, 2: True})
    f = ev.history_field(_Fields({0: [1, 0], 1: [0, -1], 2: [1, 0]}), _past([0, 1, 2]), None, fuse=3)
    assert np.allclose(f(np.zeros((1, 2)))[0], [1, 0])


def test_agree_leaves_disagreeing_points_undefined(monkeypatch):
    _patch(monkeypatch, {0: True, 1: True})
    f = ev.history_field(_Fields({0: [1, 0], 1: [-1, 0.2]}), _past([0, 1]), None, fuse=2, agree=.7)
    assert np.isnan(f(np.zeros((1, 2)))).all()
    g = ev.history_field(_Fields({0: [1, 0], 1: [1, 0.2]}), _past([0, 1]), None, fuse=2, agree=.7)
    assert np.isfinite(g(np.zeros((1, 2)))).all()
