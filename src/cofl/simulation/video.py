"""MP4 export shared by the CoF-M video writers: H.264 (libx264), yuv420p, faststart.

Frames are BGR uint8 arrays, as with cv2.VideoWriter, piped to ffmpeg as raw video.
"""
from __future__ import annotations

from pathlib import Path
import shutil
import subprocess

import numpy as np


class H264Writer:
    """Drop-in for the cv2.VideoWriter calls used here: isOpened, write, release."""

    def __init__(self, path, fps: float, size: tuple[int, int]):
        width, height = size
        if width % 2 or height % 2:
            raise ValueError(f"yuv420p needs even frame size, got {width}x{height}")
        self.path, self.size = Path(path), (width, height)
        self._process = None
        executable = shutil.which("ffmpeg")
        if executable is None:
            return
        self._process = subprocess.Popen(
            [executable, "-hide_banner", "-loglevel", "error", "-y",
             "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{width}x{height}", "-r", f"{fps}", "-i", "-",
             "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(self.path)],
            stdin=subprocess.PIPE, stderr=subprocess.PIPE)

    def isOpened(self) -> bool:
        return self._process is not None and self._process.poll() is None

    def write(self, frame) -> None:
        frame = np.ascontiguousarray(frame, dtype=np.uint8)
        if frame.shape != (self.size[1], self.size[0], 3):
            raise ValueError(f"frame shape {frame.shape} does not match {self.size}")
        self._process.stdin.write(frame.tobytes())

    def release(self) -> None:
        if self._process is None:
            return
        process, self._process = self._process, None
        _, error = process.communicate()
        if process.returncode != 0:
            raise RuntimeError(f"ffmpeg H.264 export failed for {self.path}: {error.decode(errors='replace').strip()}")
