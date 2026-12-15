"""Offscreen camera rendering, off the control loop.

A MuJoCo render is a pure function of the model and the configuration: positions, then
`mj_camlight` for camera and light poses. Rendering a recorded `qpos` therefore reproduces
exactly what a camera at that tick saw. This was checked pixel-exactly against a live render
after refreshing kinematics and camera poses, and is asserted in tests. So episodes store state
only, and images are rendered on demand (UI previews, dataset export) at any camera or size.

Measured on Apple Silicon: 6-9 ms per 320x240 frame. That is close to the 10 ms control period,
so rendering never runs in the control loop. GL contexts are thread-bound, so each
`CameraRenderer` owns one worker thread that creates, uses and closes its contexts.

One GL context per (camera, size), never shared between cameras: on Linux EGL (Mesa, the CI
runners) a frame was measured to depend on which camera the context drew before. The same qpos
rendered after `front` differed from a fresh render in 2 pixels (by up to 91 levels), shadows on
or off, while fresh renders were bit-identical and a camera's own earlier frames had no effect.
Per-camera contexts make an image a function of the configuration alone again.
Headless Linux needs MUJOCO_GL=egl (or osmesa).
"""

from __future__ import annotations

import concurrent.futures as cf
import struct
import threading
import zlib
from typing import Self

import mujoco
import numpy as np
from numpy.typing import NDArray

MAX_SIZE = 1024  # [px] per side; guards the offscreen buffer and the API


def camera_names(model: mujoco.MjModel) -> list[str]:
    return [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_CAMERA, i) or f"camera_{i}" for i in range(model.ncam)]


def encode_png(img: NDArray[np.uint8]) -> bytes:
    """Minimal RGB8 PNG encoder (no imaging dependency)."""
    h, w, c = img.shape
    if c != 3 or img.dtype != np.uint8:
        raise ValueError("expected an HxWx3 uint8 image")
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(h))

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw, 6))
        + chunk(b"IEND", b"")
    )


class CameraRenderer:
    """Renders a model's cameras from configurations, on one dedicated worker thread."""

    def __init__(self, model: mujoco.MjModel):
        self.model = model
        self.cameras = camera_names(model)
        self._pool = cf.ThreadPoolExecutor(max_workers=1, thread_name_prefix="mj-render")
        self._renderers: dict[tuple[str, int, int], mujoco.Renderer] = {}  # worker-thread only
        self._data: mujoco.MjData | None = None  # worker-thread only
        self._closed = False
        self._lock = threading.Lock()

    def _check(self, camera: str, width: int, height: int) -> None:
        if camera not in self.cameras:
            raise KeyError(f"unknown camera '{camera}'; known: {self.cameras}")
        if not (1 <= width <= MAX_SIZE and 1 <= height <= MAX_SIZE):
            raise ValueError(f"image size must be within 1..{MAX_SIZE} px")

    def _render_on_worker(self, qposes: NDArray[np.float64], camera: str, width: int, height: int) -> NDArray[np.uint8]:
        m = self.model
        # The offscreen framebuffer must be at least as large as the requested image.
        m.vis.global_.offwidth = max(int(m.vis.global_.offwidth), width)
        m.vis.global_.offheight = max(int(m.vis.global_.offheight), height)
        key = (camera, width, height)  # per camera: see the module docstring
        r = self._renderers.get(key)
        if r is None:
            r = self._renderers[key] = mujoco.Renderer(m, height, width)
        if self._data is None:
            self._data = mujoco.MjData(m)
        d = self._data
        out = np.empty((len(qposes), height, width, 3), dtype=np.uint8)
        for i, q in enumerate(qposes):
            d.qpos[:] = q
            d.qvel[:] = 0.0
            mujoco.mj_forward(m, d)  # kinematics + camlight for exactly this configuration
            r.update_scene(d, camera)
            out[i] = r.render()
        return out

    def submit(self, qposes: NDArray[np.float64], camera: str, width: int, height: int) -> cf.Future[NDArray[np.uint8]]:
        """Render frames (N, H, W, 3) for N configurations; returns a future (await-able via asyncio)."""
        self._check(camera, width, height)
        q = np.atleast_2d(np.asarray(qposes, dtype=np.float64))
        if q.shape[1] != self.model.nq or not np.all(np.isfinite(q)):
            raise ValueError(f"qpos must be finite with nq = {self.model.nq} columns")
        with self._lock:
            if self._closed:
                raise RuntimeError("renderer closed")
            return self._pool.submit(self._render_on_worker, q.copy(), camera, width, height)

    def render(
        self, qposes: NDArray[np.float64], camera: str, width: int, height: int, timeout: float = 60.0
    ) -> NDArray[np.uint8]:
        return self.submit(qposes, camera, width, height).result(timeout=timeout)

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True

        def _close() -> None:
            for r in self._renderers.values():
                r.close()
            self._renderers.clear()

        self._pool.submit(_close).result(timeout=30)
        self._pool.shutdown(wait=True)

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()
