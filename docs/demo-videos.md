# Reproducing the SONIC demo videos

All commands run on the **host**, from this repo checkout
(`/home/hanyanggu/sim-platform-videos`, branch `videos/dual-cam-demos`).
Each one boots the sim, runs SONIC, records side+back views, and writes
`<VIDEO_TAG>_dual.mp4` (plus `box_hold_<TAG>.jpg` for box runs) into the repo
root. A WebRTC stream is live during every run at `http://<host-ip>:8211`.

## Prerequisites (already running; recreate only if gone)

Two containers, isolated from any other sim pipeline on the host
(ROS domain 42, CycloneDDS DomainTag, private clock shm — all baked into the
orchestrator):

```bash
# sim container — non-privileged so NVIDIA_VISIBLE_DEVICES pins the GPU
docker run -d --name sim-videos --network host --ipc host --runtime nvidia \
  -e NVIDIA_VISIBLE_DEVICES=2 -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e ROS_DOMAIN_ID=42 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fastdds_udp.xml \
  -v /home/hanyanggu/sim-platform-videos:/workareas/simulation-platform \
  -v /home/hanyanggu/sim-platform-videos/configs/fastdds_udp.xml:/etc/fastdds_udp.xml:ro \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v simulation-platform_sim-cache:/root/.cache \
  -w /workareas/simulation-platform sim-platform:latest sleep infinity

# agent container — mounts the g1-agent worktree
docker run -d --name agent-videos --network host --privileged --runtime nvidia \
  -v /home/hanyanggu/g1-agent-videos:/ros2_ws:rw -v /dev:/dev \
  -v /home/hanyanggu/sim-platform-videos/configs/fastdds_udp.xml:/etc/fastdds_udp.xml:ro \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fastdds_udp.xml \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_DOMAIN_ID=42 \
  -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=compute,utility \
  -w /ros2_ws --entrypoint sleep engram-agent-sonic infinity

# the simclock-patched SONIC binary is NOT in the image — copy it in once
# (from any container that has it, or rebuild via
#  g1-agent/sonic_simclock/build_sonic_simclock.sh)
docker cp engram-agent-sonic:/opt/sonic/g1_deploy_onnx_ref_simclock /tmp/bin
docker cp /tmp/bin agent-videos:/opt/sonic/g1_deploy_onnx_ref_simclock
docker exec agent-videos chmod +x /opt/sonic/g1_deploy_onnx_ref_simclock
```

Keep `rtf 0.45` — it is what the loop sustains under stream + dual capture;
a higher declared rtf desynchronizes the wall-clock schedules (the script's
rtf gate will abort).

## The videos

Common knobs for every run below:

```bash
cd /home/hanyanggu/sim-platform-videos
COMMON="RENDER_EVERY=4 REC_RES=960x540"
```

**1. Walk + random hand-wave (arms NOT policy-controlled)** → `wave5_dual.mp4`

```bash
env $COMMON VIDEO_TAG=wave5 bash scripts/run_demo_video.sh wave 0.45
```

**2. Virtual-grasp payload, 1 kg** → `payload1kg_dual.mp4`

```bash
env $COMMON BOX_MASS=1.0 VIDEO_LABEL='Virtual grasp - payload 1 kg' \
  VIDEO_TAG=payload1kg bash scripts/run_demo_video.sh box 0.45
```

**3. Virtual-grasp payload, 100 kg (robot crushed)** → `payload100kg_dual.mp4`

```bash
env $COMMON BOX_MASS=100 BOX_COLOR='0.25,0.26,0.30' \
  BOX_GRASP_KP=20000 BOX_GRASP_KD=2000 BOX_GRASP_KP_ANG=60 BOX_GRASP_KD_ANG=10 \
  BOX_GRASP_FMAX=3000 VIDEO_LABEL='Virtual grasp - payload 100 kg' \
  VIDEO_TAG=payload100kg bash scripts/run_demo_video.sh box 0.45
```

**4. Real grasp (form-closure crate), 1 kg** → `real1kgB_dual.mp4`

```bash
env $COMMON BOX_GRASP_MODE=clamp BOX_SHAPE=crate BOX_WIDTH=0.24 BOX_HEIGHT=0.20 \
  BOX_MASS=1.0 BOX_Z_OFF=0.02 VIDEO_LABEL='Real grasp (form closure) - 1 kg' \
  VIDEO_TAG=real1kgB bash scripts/run_demo_video.sh box 0.45
```

**5. Real grasp, 100 kg (crate rips out, robot recovers)** → `real100kg_dual.mp4`

```bash
env $COMMON BOX_GRASP_MODE=clamp BOX_SHAPE=crate BOX_WIDTH=0.24 BOX_HEIGHT=0.20 \
  BOX_MASS=100 BOX_COLOR='0.25,0.26,0.30' BOX_Z_OFF=0.02 \
  VIDEO_LABEL='Real grasp (form closure) - 100 kg' \
  VIDEO_TAG=real100kg bash scripts/run_demo_video.sh box 0.45
```

**6. Flat-box physical clamp (friction pinch, 0.5 kg)** → `clamp3_dual.mp4`

```bash
env $COMMON BOX_GRASP_MODE=clamp BOX_WIDTH=0.24 BOX_DEPTH=0.22 BOX_HEIGHT=0.16 \
  BOX_MASS=0.5 VIDEO_TAG=clamp3 bash scripts/run_demo_video.sh box 0.45
```

**7. Captioned posture-tolerance compilation** → `artifacts/demo_videos/sonic_arm_posture_map.mp4`

Pure ffmpeg post-processing over the archived test runs (no sim):

```bash
bash scripts/make_posture_map.sh
```

**8. Real grasp with on-camera drop test (5 kg)** → `real5kg*_dual.mp4`

```bash
env $COMMON BOX_GRASP_MODE=clamp BOX_SHAPE=crate BOX_WIDTH=0.24 BOX_HEIGHT=0.20 \
  BOX_MASS=5 BOX_COLOR='0.45,0.42,0.36' BOX_Z_OFF=-0.05 DROP_TEST=1 \
  VIDEO_LABEL='Real grasp - 5 kg + drop test' VIDEO_TAG=real5kg \
  bash scripts/run_demo_video.sh box 0.45
```

`DROP_TEST=1` opens the hands ~4 s after the robot stands back up — the
carried object must fall if the hold is purely physical. The clamp telemetry
prints `ext-wrench=False` every 2 sim-s (IsaacLab's `has_external_wrench`
flag), proving no virtual force ever touches the object. Note the insert
transient at ≥5 kg is stochastic (~50%) — check the serve log for `held:`
lines and re-run if it reads `DROPPED` from the start. 20 kg is beyond the
real-carry envelope (shoulder effort 25 Nm vs ~29 Nm demanded at the carry
lever) and fails for all attempted hand-off protocols.

## Notes

- Mode `wave` vs `box` selects the scenario; `BOX_GRASP_MODE` spring (default,
  virtual forces) vs `clamp` (real contact only); `BOX_SHAPE` cuboid vs crate.
- The wave posture lives in `src/robot/g1/arm_override.py` (`WAVE_PARAMS`);
  the carry/clamp poses and squeeze stages are in the same file.
- The drive trajectory (incl. the squat via `base_height_command` 0.58) is the
  `--phases` JSON inside `scripts/run_demo_video.sh`'s box branch.
- Delivered copies of every final video live in `artifacts/demo_videos/`.
