"""Fixed/follow-viewpoint frame recorders for headless video capture.

Defines world-frame cameras and grabs their RGB buffers sim-side (replicator
annotator, no ROS) after renders, writing sequential JPEGs that ffmpeg can
encode. Enabled via env vars so serve runs are unaffected:

  REC_FIXED_DIR    output dir for 00000.jpg, 00001.jpg, ...
  REC_FIXED_CAM    "px,py,pz:tx,ty,tz" — camera position : look-at target
                   (world frame, +Z up). Default frames a walk along +X.
  REC_FIXED_EVERY  capture every Nth render call (default 2)
  REC_FIXED_RES    "WxH" (default 1280x720)
  REC_START_FILE   optional: hold off capturing until this file exists
                   (lets an orchestrator start the clip at the action).
                   Shared by all cameras so the clips stay frame-aligned.
  REC_FOLLOW_OFFSET  optional "dx,dy,dz": third-person tracking shot — the
                   camera rides at this WORLD-frame offset from the robot
                   root and looks at it (EMA-smoothed so the gait bob and
                   step jitter don't shake the shot).
  REC_BACK_DIR     optional second camera (separate clip): a back view that
                   rides at REC_BACK_OFFSET in the robot's HEADING frame
                   (x forward), so it stays behind the robot through turns.
                   Shares EVERY/RES/START_FILE with the main camera.
  REC_BACK_OFFSET  "dx,dy,dz" heading-frame offset (default -3.2,0,1.0)

Frames are evenly spaced in SIM time: with 200 Hz physics, render every 3rd
step, REC_FIXED_EVERY=2 → one frame per 30 sim-ms (33.33 fps of sim time).
Encode at fps = 33.33 * real_time_factor for wall-clock-real playback.
"""

from __future__ import annotations

import math
import os
import queue
import threading


class FixedCameraRecorder:
    def __init__(self, out_dir: str, cam_spec: str, every: int, res: tuple[int, int],
                 name: str = "RecFixedCam", follow_offset: list[float] | None = None,
                 follow_frame: str = "world"):
        import omni.replicator.core as rep
        import omni.usd
        from pxr import Gf, UsdGeom

        pos_s, target_s = cam_spec.split(":")
        pos = [float(v) for v in pos_s.split(",")]
        target = [float(v) for v in target_s.split(",")]

        stage = omni.usd.get_context().get_stage()
        cam_path = f"/World/{name}"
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
        self._xform_op = xform.AddTransformOp()
        self._xform_op.Set(view.GetInverse())
        self._Gf = Gf

        # Follow mode: camera rides an offset from the robot root, either in
        # fixed world axes or rotated by the robot's (smoothed) heading.
        self._follow_offset = follow_offset
        self._follow_frame = follow_frame
        self._follow_smooth = None   # EMA of the robot root (smooths gait bob)
        self._yaw_sc = None          # EMA of (sin yaw, cos yaw) — wrap-safe

        rp = rep.create.render_product(cam_path, res, name=f"{name}_rp")
        self._annot = rep.AnnotatorRegistry.get_annotator("rgb")
        self._annot.attach([rp])

        self._out_dir = out_dir
        self._every = max(1, every)
        self._start_file = None
        self._manifest = None
        self._render_count = 0
        self._frame_n = 0
        os.makedirs(out_dir, exist_ok=True)
        # Image encode+write would blow the step budget on the sim loop
        # thread — hand frames to a writer thread instead. JPEG, not PNG: the
        # writer must sustain 33+ frames/s and PNG tops out around 22/s here.
        self._q: queue.Queue = queue.Queue(maxsize=128)
        self._writer = threading.Thread(target=self._write_loop, daemon=True)
        self._writer.start()
        print(f"[recorder] {name} at {pos} -> {target}, {res[0]}x{res[1]}, "
              f"every {self._every} renders, follow={follow_offset} ({follow_frame})"
              f" -> {out_dir}", flush=True)

    @staticmethod
    def all_from_env() -> list["FixedCameraRecorder"]:
        """Build every camera the env asks for (REC_FIXED_DIR, REC_BACK_DIR)."""
        recs: list[FixedCameraRecorder] = []
        out_dir = os.environ.get("REC_FIXED_DIR")
        if not out_dir:
            return recs
        cam_spec = os.environ.get("REC_FIXED_CAM", "2.5,-6.0,1.6:2.5,0.0,0.8")
        every = int(os.environ.get("REC_FIXED_EVERY", "2"))
        w, h = os.environ.get("REC_FIXED_RES", "1280x720").split("x")
        res = (int(w), int(h))
        start_file = os.environ.get("REC_START_FILE")

        follow = os.environ.get("REC_FOLLOW_OFFSET")
        main = FixedCameraRecorder(
            out_dir, cam_spec, every, res, name="RecFixedCam",
            follow_offset=[float(v) for v in follow.split(",")] if follow else None,
            follow_frame="world",
        )
        main._start_file = start_file
        recs.append(main)

        back_dir = os.environ.get("REC_BACK_DIR")
        if back_dir:
            back_off = os.environ.get("REC_BACK_OFFSET", "-3.2,0,1.0")
            back = FixedCameraRecorder(
                back_dir, cam_spec, every, res, name="RecBackCam",
                follow_offset=[float(v) for v in back_off.split(",")],
                follow_frame="yaw",
            )
            back._start_file = start_file
            recs.append(back)
        return recs

    def _write_loop(self) -> None:
        import cv2
        while True:
            item = self._q.get()
            if item is None:
                return
            n, rgb = item
            cv2.imwrite(f"{self._out_dir}/{n:05d}.jpg",
                        cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                        [cv2.IMWRITE_JPEG_QUALITY, 92])

    def _follow(self, root_pos, root_yaw) -> None:
        """Re-aim the camera at the EMA-smoothed robot root."""
        a = 0.08  # EMA per render (~50Hz): ~0.25s time constant
        if self._follow_smooth is None:
            self._follow_smooth = list(root_pos)
        else:
            s = self._follow_smooth
            for i in range(3):
                s[i] += a * (root_pos[i] - s[i])
        dx, dy, dz = self._follow_offset
        if self._follow_frame == "yaw" and root_yaw is not None:
            # Smooth heading on (sin, cos) so wrap-around can't spin the shot.
            sc = (math.sin(root_yaw), math.cos(root_yaw))
            if self._yaw_sc is None:
                self._yaw_sc = list(sc)
            else:
                self._yaw_sc[0] += a * (sc[0] - self._yaw_sc[0])
                self._yaw_sc[1] += a * (sc[1] - self._yaw_sc[1])
            yaw = math.atan2(self._yaw_sc[0], self._yaw_sc[1])
            c, s_ = math.cos(yaw), math.sin(yaw)
            dx, dy = c * dx - s_ * dy, s_ * dx + c * dy
        Gf = self._Gf
        s = self._follow_smooth
        eye = Gf.Vec3d(s[0] + dx, s[1] + dy, s[2] + dz)
        target = Gf.Vec3d(s[0], s[1], s[2] + 0.3)
        view = Gf.Matrix4d()
        view.SetLookAt(eye, target, Gf.Vec3d(0.0, 0.0, 1.0))
        self._xform_op.Set(view.GetInverse())

    def on_render(self, sim_time: float, root_pos=None, root_yaw=None) -> None:
        """Call after each sim.render(). Queues a frame every Nth call and logs
        its sim timestamp to manifest.csv — encode with per-frame durations so
        playback speed stays honest even if frames are uneven or dropped.

        root_pos: robot root [x, y, z]; root_yaw: heading in rad. Required for
        follow mode, ignored otherwise. The camera pose updates on EVERY render
        (not just captured frames) so the tracking shot stays smooth."""
        if self._follow_offset is not None and root_pos is not None:
            self._follow(root_pos, root_yaw)
        self._render_count += 1
        if self._render_count % self._every != 0:
            return
        if self._start_file is not None:
            if self._render_count % 30 != 0 or not os.path.exists(self._start_file):
                return
            print(f"[recorder] start trigger {self._start_file} — capturing", flush=True)
            self._start_file = None
            self._manifest = open(f"{self._out_dir}/manifest.csv", "w")
        data = self._annot.get_data()
        if data is None or getattr(data, "size", 0) == 0:
            return
        try:
            self._q.put_nowait((self._frame_n, data[:, :, :3].copy()))
            if self._manifest is None:
                self._manifest = open(f"{self._out_dir}/manifest.csv", "w")
            self._manifest.write(f"{self._frame_n},{sim_time:.6f}\n")
            self._manifest.flush()
            self._frame_n += 1
        except queue.Full:
            print("[recorder] frame queue full — dropping frame", flush=True)
