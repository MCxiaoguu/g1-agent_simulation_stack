"""Fixed-viewpoint frame recorder for headless video capture.

Defines a world-frame (non-tracking) camera and grabs its RGB buffer sim-side
(replicator annotator, no ROS) after renders, writing sequential PNGs that
ffmpeg can encode. Enabled via env vars so serve runs are unaffected:

  REC_FIXED_DIR    output dir for 00000.png, 00001.png, ...
  REC_FIXED_CAM    "px,py,pz:tx,ty,tz" — camera position : look-at target
                   (world frame, +Z up). Default frames a walk along +X.
  REC_FIXED_EVERY  capture every Nth render call (default 2)
  REC_FIXED_RES    "WxH" (default 1280x720)

Frames are evenly spaced in SIM time: with 200 Hz physics, render every 3rd
step, REC_FIXED_EVERY=2 → one frame per 30 sim-ms (33.33 fps of sim time).
Encode at fps = 33.33 * real_time_factor for wall-clock-real playback.
"""

from __future__ import annotations

import os
import queue
import threading


class FixedCameraRecorder:
    def __init__(self, out_dir: str, cam_spec: str, every: int, res: tuple[int, int]):
        import omni.replicator.core as rep
        import omni.usd
        from pxr import Gf, UsdGeom

        pos_s, target_s = cam_spec.split(":")
        pos = [float(v) for v in pos_s.split(",")]
        target = [float(v) for v in target_s.split(",")]

        stage = omni.usd.get_context().get_stage()
        cam_path = "/World/RecFixedCam"
        cam = UsdGeom.Camera.Define(stage, cam_path)
        cam.CreateFocalLengthAttr(18.0)
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateVerticalApertureAttr(11.787)  # 16:9
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 1000.0))

        # World-frame look-at: SetLookAt builds the view matrix (world->cam,
        # camera looks down -Z, +Y up); the camera prim transform is its inverse.
        view = Gf.Matrix4d()
        view.SetLookAt(Gf.Vec3d(*pos), Gf.Vec3d(*target), Gf.Vec3d(0.0, 0.0, 1.0))
        xform = UsdGeom.Xformable(cam.GetPrim())
        xform.ClearXformOpOrder()
        xform.AddTransformOp().Set(view.GetInverse())

        rp = rep.create.render_product(cam_path, res, name="rec_fixed_rp")
        self._annot = rep.AnnotatorRegistry.get_annotator("rgb")
        self._annot.attach([rp])

        self._out_dir = out_dir
        self._every = max(1, every)
        self._render_count = 0
        self._frame_n = 0
        os.makedirs(out_dir, exist_ok=True)
        # PNG encode+write (10-25ms) would blow the step budget on the sim
        # loop thread — hand frames to a writer thread instead.
        self._q: queue.Queue = queue.Queue(maxsize=64)
        self._writer = threading.Thread(target=self._write_loop, daemon=True)
        self._writer.start()
        print(f"[recorder] fixed cam at {pos} -> {target}, {res[0]}x{res[1]}, "
              f"every {self._every} renders -> {out_dir}", flush=True)

    @staticmethod
    def from_env() -> "FixedCameraRecorder | None":
        out_dir = os.environ.get("REC_FIXED_DIR")
        if not out_dir:
            return None
        cam_spec = os.environ.get("REC_FIXED_CAM", "2.5,-6.0,1.6:2.5,0.0,0.8")
        every = int(os.environ.get("REC_FIXED_EVERY", "2"))
        w, h = os.environ.get("REC_FIXED_RES", "1280x720").split("x")
        return FixedCameraRecorder(out_dir, cam_spec, every, (int(w), int(h)))

    def _write_loop(self) -> None:
        import cv2
        while True:
            item = self._q.get()
            if item is None:
                return
            n, rgb = item
            cv2.imwrite(f"{self._out_dir}/{n:05d}.png",
                        cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                        [cv2.IMWRITE_PNG_COMPRESSION, 1])

    def on_render(self) -> None:
        """Call after each sim.render(). Queues a PNG every Nth call."""
        self._render_count += 1
        if self._render_count % self._every != 0:
            return
        data = self._annot.get_data()
        if data is None or getattr(data, "size", 0) == 0:
            return
        try:
            self._q.put_nowait((self._frame_n, data[:, :, :3].copy()))
            self._frame_n += 1
        except queue.Full:
            print("[recorder] frame queue full — dropping frame", flush=True)
