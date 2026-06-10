#!/bin/bash
# Host-side orchestrator: one SONIC walking run at a given real-time factor,
# recorded from a fixed side camera, encoded to wall-clock-real mp4.
#
#   bash scripts/run_walk_video.sh <rtf> [vx] [walk_sim_secs]
#
# Requires: sim container (compose `sim` service) + engram-agent-sonic running,
# patched binary installed (sonic_simclock/build_sonic_simclock.sh).
#
# Sequence: serve(rtf) -> SONIC binary+clock daemon -> drive script (sim-time
# schedule) -> on policy toggle: start recording + release the elastic band ->
# walk -> encode _walk_<tag>.mp4 at 33.33*rtf fps (playback = wall-clock real).
set -eo pipefail

RTF=${1:-1.0}
VX=${2:-0.4}
WALK_SECS=${3:-12}
# First/last stand phase. The binary takes ~10 sim-s from toggle to CONTROL
# engagement (visible as root z 0.75 -> 0.78); walking must not start before
# that, so keep STAND_SECS comfortably above it.
STAND_SECS=${STAND_SECS:-14}
RELEASE_AFTER=${RELEASE_AFTER:-12.0}
SIM_C=${SIM_CONTAINER:-simulation-platform-sim-run-67261e2379e4}
AGENT_C=${AGENT_CONTAINER:-engram-agent-sonic}
HOST_REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
TAG=${VIDEO_TAG:-$(echo "$RTF" | tr '.' 'p')}
REC_DIR_C=/workareas/simulation-platform/_rec_${TAG}
REC_DIR_H=$HOST_REPO/_rec_${TAG}
RELEASE_FILE_H=$HOST_REPO/_release_band
START_FILE_H=$HOST_REPO/_rec_start
LOG_H=$HOST_REPO/_serve_${TAG}.log

say() { echo "[orch $(date +%H:%M:%S)] $*"; }

say "cleanup previous run"
docker exec "$SIM_C" bash -c "ps aux | grep '[c]li --task' | awk '{print \$2}' | xargs -r kill" || true
docker exec "$AGENT_C" bash -c "ps aux | grep -E '[g]1_deploy|[s]imclock_daemon|[s]onic_wbc_drive' | awk '{print \$2}' | xargs -r kill; rm -f /tmp/sonic_drive.log /tmp/sonic_simclock_run.log" || true
sleep 6
rm -f "$RELEASE_FILE_H" "$START_FILE_H"
# rec frames + serve log are root-owned (written in-container) — remove them
# there. A stale serve log would satisfy the "sim is serving" wait instantly
# and de-synchronize the whole sequence.
docker exec "$SIM_C" bash -c "rm -rf $REC_DIR_C /workareas/simulation-platform/_serve_${TAG}.log"
rm -rf "$REC_DIR_H" 2>/dev/null || true

# Capture decimation: the PNG writer sustains ~35 files/s; at rtf 2 a frame
# per render would need 66.7/s and drops ~2/3. Halve capture rate instead.
REC_EVERY=$(python3 -c "import math; print(max(1, math.ceil($RTF)//1 if $RTF <= 1 else 2))")

say "launching serve (rtf=$RTF, cpu physics)"
docker exec -d "$SIM_C" bash -c "source /opt/ros/humble/setup.bash; cd /workareas/simulation-platform; \
  export PYTHONPATH=.:src:\$PYTHONPATH PYTHONUNBUFFERED=1 SIM_DEVICE=${SIM_DEVICE:-cpu} STATE_PUB_EVERY=2 RENDER_EVERY=6 \
  SIM_SKIP_LOWCMD_CRC=1 BAND_RELEASE_FILE=/workareas/simulation-platform/_release_band \
  REC_FIXED_DIR=$REC_DIR_C REC_FIXED_EVERY=$REC_EVERY REC_START_FILE=/workareas/simulation-platform/_rec_start \
  REC_FIXED_CAM='${REC_FIXED_CAM:-1.3,-4.3,1.35:1.3,0.0,0.75}'; \
  /workspace/isaaclab/isaaclab.sh -p -m cli --task tasks.pick_red_block.PickRedBlock --robot g1 --serve --rtf $RTF \
  > /workareas/simulation-platform/_serve_${TAG}.log 2>&1"

until grep -q "\[G1Robot\] DDS started" "$LOG_H" 2>/dev/null; do
  grep -qE "CRASHED|Traceback" "$LOG_H" 2>/dev/null && { tail -20 "$LOG_H"; exit 1; }
  sleep 5
done
say "sim is serving"

say "launching SONIC binary + clock daemon"
docker exec -d "$AGENT_C" bash -c 'bash /ros2_ws/sonic_simclock/run_sonic_simclock.sh enp37s0f0 > /tmp/sonic_simclock_run.log 2>&1'
until docker exec "$AGENT_C" grep -q "Init Done" /tmp/sonic_simclock_run.log 2>/dev/null; do
  docker exec "$AGENT_C" grep -qE "FATAL|exited" /tmp/sonic_simclock_run.log 2>/dev/null && \
    { docker exec "$AGENT_C" tail -20 /tmp/sonic_simclock_run.log; exit 1; }
  sleep 5
done
say "binary ready (Init Done); waiting out the INIT ramp"
sleep "$(python3 -c "print(6.0/$RTF)")"

# DRIVE_EXTRA: extra sonic_wbc_drive.py args (e.g. "--square --side-secs 9");
# VIDEO_TAG: override the output name suffix.
say "starting drive script"
docker exec -d "$AGENT_C" bash -c "source /opt/ros/humble/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0; \
  python3 /ros2_ws/scripts/sonic_wbc_drive.py --rtf $RTF --stand-secs $STAND_SECS --walk-secs $WALK_SECS --vx $VX ${DRIVE_EXTRA:-} > /tmp/sonic_drive.log 2>&1"
until docker exec "$AGENT_C" grep -q "toggle_policy_action=True" /tmp/sonic_drive.log 2>/dev/null; do sleep 1; done
say "policy toggled — starting recording"
touch "$START_FILE_H"
sleep "$(python3 -c "print($RELEASE_AFTER/$RTF)")"   # past engagement (~10 sim-s), before walk
say "releasing elastic band"
touch "$RELEASE_FILE_H"

until docker exec "$AGENT_C" grep -q "trajectory complete" /tmp/sonic_drive.log 2>/dev/null; do sleep 2; done
sleep "$(python3 -c "print(5.0/$RTF)")"
say "trajectory complete — stopping"
docker exec "$AGENT_C" bash -c "ps aux | grep '[s]onic_wbc_drive' | awk '{print \$2}' | xargs -r kill" || true
docker exec "$SIM_C" bash -c "ps aux | grep '[c]li --task' | awk '{print \$2}' | xargs -r kill" || true
docker exec "$AGENT_C" bash -c "ps aux | grep -E '[g]1_deploy|[s]imclock_daemon' | awk '{print \$2}' | xargs -r kill" || true

# Encode with EXACT per-frame durations from the sim-time manifest: wall
# duration of frame i = (sim_t[i+1] - sim_t[i]) / rtf. Playback is then
# wall-clock-real regardless of capture jitter or dropped frames.
say "encoding $REC_DIR_H -> walk_${TAG}x.mp4 (manifest-paced, wall-clock-real)"
# concat list goes to /tmp with absolute frame paths: the rec dir is
# root-owned (written in-container) and not writable from the host.
CONCAT=/tmp/walk_${TAG}_concat.txt
python3 - "$REC_DIR_H" "$RTF" "$CONCAT" <<'PYEOF'
import sys
rec_dir, rtf, concat = sys.argv[1], float(sys.argv[2]), sys.argv[3]
rows = [l.strip().split(",") for l in open(f"{rec_dir}/manifest.csv") if l.strip()]
with open(concat, "w") as f:
    for i, (n, t) in enumerate(rows):
        dur = (float(rows[i + 1][1]) - float(t)) / rtf if i + 1 < len(rows) else 0.03 / rtf
        f.write(f"file '{rec_dir}/{int(n):05d}.jpg'\nduration {max(dur, 0.001):.6f}\n")
    f.write(f"file '{rec_dir}/{int(rows[-1][0]):05d}.jpg'\n")
total_sim = float(rows[-1][1]) - float(rows[0][1])
print(f"[encode] {len(rows)} frames, {total_sim:.1f} sim-s -> {total_sim/rtf:.1f}s of video")
PYEOF
ffmpeg -y -f concat -safe 0 -i "$CONCAT" -vf "fps=30,format=yuv420p" \
  -c:v libx264 "$HOST_REPO/walk_${TAG}x.mp4" >/dev/null 2>&1
say "done: walk_${TAG}x.mp4 ($(ls "$REC_DIR_H" | grep -c jpg) frames)"
