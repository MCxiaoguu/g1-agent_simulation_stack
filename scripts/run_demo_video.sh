#!/bin/bash
# Host-side orchestrator for the two SONIC demo videos, each recorded from a
# SIDE follow-cam and a BACK follow-cam simultaneously and composited
# side-by-side into one wall-clock-real mp4.
#
#   bash scripts/run_demo_video.sh wave [rtf]   # walk + random arm-wave takeover
#   bash scripts/run_demo_video.sh box  [rtf]   # carry box: hold, walk, squat, stand
#
# Runs fully isolated from any parallel sim pipeline on this host:
#   - its own containers (SIM_CONTAINER / AGENT_CONTAINER, default *-videos)
#   - ROS_DOMAIN_ID 42 for everything rclpy/rclcpp/OmniGraph
#   - CycloneDDS Discovery/Tag for the unitree rt/lowstate|rt/lowcmd link
#   - a private sim-clock shm page (host /dev/shm is shared via /dev mounts)
# Kill commands only ever target these containers.
set -eo pipefail

MODE=${1:?usage: run_demo_video.sh wave|box [rtf]}
RTF=${2:-1.0}
SIM_C=${SIM_CONTAINER:-sim-videos}
AGENT_C=${AGENT_CONTAINER:-agent-videos}
DOM=${ROS_DOMAIN:-42}
CYC_URI='<CycloneDDS><Domain><Discovery><Tag>videos</Tag></Discovery></Domain></CycloneDDS>'
SHM=/dev/shm/sonic_sim_clock_videos
IFACE=${DDS_IFACE:-enp37s0f0}
RELEASE_AFTER=${RELEASE_AFTER:-12.0}

HOST_REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
WS=/workareas/simulation-platform
TAG=${VIDEO_TAG:-${MODE}_$(echo "$RTF" | tr '.' 'p')}
REC_SIDE_C=$WS/_rec_${TAG}_side;  REC_SIDE_H=$HOST_REPO/_rec_${TAG}_side
REC_BACK_C=$WS/_rec_${TAG}_back;  REC_BACK_H=$HOST_REPO/_rec_${TAG}_back
LOG_H=$HOST_REPO/_serve_${TAG}.log

say() { echo "[orch $(date +%H:%M:%S)] $*"; }
sleep_sim() { sleep "$(python3 -c "print($1/$RTF)")"; }
wait_log() { # wait_log <max_s> <grep_pattern> <cmd printing log...>
  local max=$1 pat=$2; shift 2
  local t0=$SECONDS
  until "$@" 2>/dev/null | grep -q "$pat"; do
    if (( SECONDS - t0 > max )); then say "TIMEOUT waiting for '$pat'"; "$@" | tail -25; exit 1; fi
    sleep 3
  done
}

case "$MODE" in
  wave)
    TASK=tasks.box_carry.BoxCarry   # box stays inert scenery (no attach trigger)
    ARM_MODE=wave
    BOX_ENV=""
    DRIVE_ARGS="--stand-secs 14 --walk-secs 24 --vx 0.4"
    TOTAL_SIM=55
    ;;
  box)
    TASK=tasks.box_carry.BoxCarry
    ARM_MODE=carry
    BOX_ENV="BOX_ATTACH_FILE=$WS/_box_go \
      BOX_WIDTH=${BOX_WIDTH:-0.26} BOX_DEPTH=${BOX_DEPTH:-0.24} \
      BOX_HEIGHT=${BOX_HEIGHT:-0.18} BOX_MASS=${BOX_MASS:-1.0} \
      BOX_COLOR=${BOX_COLOR:-0.58,0.39,0.20} \
      BOX_GRASP_KP=${BOX_GRASP_KP:-600} BOX_GRASP_KD=${BOX_GRASP_KD:-50} \
      BOX_GRASP_KP_ANG=${BOX_GRASP_KP_ANG:-8} BOX_GRASP_KD_ANG=${BOX_GRASP_KD_ANG:-0.5} \
      BOX_GRASP_FMAX=${BOX_GRASP_FMAX:-120}"
    # BOX_GRASP_MODE=clamp: purely physical hold — open clamp pose, place the
    # box on the thumbs between the palms, then squeeze (no virtual forces).
    if [ "${BOX_GRASP_MODE:-spring}" = clamp ]; then
      ARM_MODE=clamp
      BOX_ENV="$BOX_ENV BOX_GRASP_MODE=clamp ARM_SQUEEZE_FILE=$WS/_squeeze_go \
        ARM_SQUEEZE2_FILE=$WS/_squeeze2_go BOX_Z_OFF=${BOX_Z_OFF:-0.03} \
        BOX_SHAPE=${BOX_SHAPE:-cuboid} ARM_RELEASE_FILE=$WS/_drop_go"
    fi
    # stand 26s (engage+release+carry+attach+screenshot) -> walk 10 -> settle 3
    # -> squat (bh 0.58) 6 -> stand back up 8
    PHASES='[[0,0,0,0.78,0,26],[0.4,0,0,0.78,2,10],[0,0,0,0.78,0,3],[0,0,0,0.58,0,6],[0,0,0,0.78,0,8]]'
    TOTAL_SIM=65
    if [ "${DROP_TEST:-0}" = 1 ]; then
      # After the drop (hands open at ~49), the robot WALKS AWAY from the
      # fallen object — no-ambiguity proof that nothing connects them.
      PHASES='[[0,0,0,0.78,0,26],[0.4,0,0,0.78,2,10],[0,0,0,0.78,0,3],[0,0,0,0.58,0,6],[0,0,0,0.78,0,8],[0.4,0,0,0.78,2,8],[0,0,0,0.78,0,4]]'
      TOTAL_SIM=80
    fi
    DRIVE_ARGS="--phases $PHASES"
    ;;
  *) echo "unknown mode $MODE"; exit 1;;
esac

say "cleanup previous run (containers $SIM_C / $AGENT_C only)"
docker exec "$SIM_C" bash -c "ps aux | grep '[c]li --task' | awk '{print \$2}' | xargs -r kill" || true
docker exec "$AGENT_C" bash -c "ps aux | grep -E '[g]1_deploy|[s]imclock_daemon|[s]onic_wbc_drive' | awk '{print \$2}' | xargs -r kill; rm -f /tmp/sonic_drive.log /tmp/sonic_simclock_run.log $SHM" || true
sleep 5
rm -f "$HOST_REPO/_release_band" "$HOST_REPO/_rec_start" "$HOST_REPO/_arm_go" "$HOST_REPO/_box_go" "$HOST_REPO/_squeeze_go" "$HOST_REPO/_squeeze2_go" "$HOST_REPO/_drop_go"
docker exec "$SIM_C" bash -c "rm -rf $REC_SIDE_C $REC_BACK_C $WS/_serve_${TAG}.log"

REC_EVERY=$(python3 -c "print(1 if $RTF <= 1 else 2)")

say "launching serve ($TASK, rtf=$RTF, cpu physics, stream on, ROS domain $DOM)"
docker exec -d "$SIM_C" bash -c "cd $WS; \
  export LD_LIBRARY_PATH=\$LD_LIBRARY_PATH:/isaac-sim/exts/isaacsim.ros2.bridge/humble/lib; \
  export PYTHONPATH=.:src PYTHONUNBUFFERED=1 SIM_DEVICE=${SIM_DEVICE:-cpu} STATE_PUB_EVERY=2 RENDER_EVERY=${RENDER_EVERY:-5} \
  SIM_NO_SENSORS=${SIM_NO_SENSORS:-1} REC_FIXED_RES=${REC_RES:-1280x720} \
  SIM_SKIP_LOWCMD_CRC=1 ROS_DOMAIN_ID=$DOM CYCLONEDDS_URI='$CYC_URI' \
  BAND_RELEASE_FILE=$WS/_release_band BAND_RELEASE_RAMP_S=${BAND_RELEASE_RAMP_S:-3.0} \
  REC_FIXED_DIR=$REC_SIDE_C REC_FIXED_EVERY=$REC_EVERY REC_START_FILE=$WS/_rec_start \
  REC_FIXED_CAM='2.0,-4.0,1.2:0,0,0.75' REC_FOLLOW_OFFSET='0,-3.8,0.75' \
  REC_BACK_DIR=$REC_BACK_C REC_BACK_OFFSET='-3.2,0,1.0' \
  ARM_OVERRIDE_MODE=$ARM_MODE ARM_OVERRIDE_FILE=$WS/_arm_go $BOX_ENV; \
  /workspace/isaaclab/isaaclab.sh -p -m cli --task $TASK --robot g1 --serve --rtf $RTF --stream \
  > $WS/_serve_${TAG}.log 2>&1"

t0=$SECONDS
until grep -q "\[G1Robot\] DDS started" "$LOG_H" 2>/dev/null; do
  grep -qE "CRASHED|Traceback" "$LOG_H" 2>/dev/null && { tail -30 "$LOG_H"; exit 1; }
  (( SECONDS - t0 > 900 )) && { say "serve boot TIMEOUT"; tail -30 "$LOG_H"; exit 1; }
  sleep 5
done
say "sim is serving; stream endpoint: $(grep -o 'livestream public endpoint: .*' "$LOG_H" | head -1)"

# The drive script and this orchestrator pace wall-clock sleeps by 1/rtf; if
# the loop can't actually hold the declared rtf the whole schedule compresses
# in sim time (walk windows elapse during policy engagement). Verify before
# committing to the run.
say "rtf sanity check (declared $RTF)"
sleep 30
RTF_MEAS=$(grep -o 'rtf=[0-9.]*' "$LOG_H" | tail -3 | cut -d= -f2 | sort -n | head -1)
if ! python3 -c "import sys; sys.exit(0 if float('${RTF_MEAS:-0}') >= 0.88*$RTF else 1)"; then
  say "measured rtf $RTF_MEAS cannot hold declared $RTF — aborting (lower rtf or render load)"
  docker exec "$SIM_C" bash -c "ps aux | grep '[c]li --task' | awk '{print \$2}' | xargs -r kill" || true
  exit 1
fi
say "rtf ok (measured $RTF_MEAS)"

say "launching SONIC binary + clock daemon (domain $DOM, shm $SHM)"
docker exec -d "$AGENT_C" bash -c "export ROS_DOMAIN_ID=$DOM CYCLONEDDS_URI='$CYC_URI' SIM_CLOCK_SHM=$SHM SONIC_GPU=${SONIC_GPU:-1}; \
  bash /ros2_ws/sonic_simclock/run_sonic_simclock.sh $IFACE > /tmp/sonic_simclock_run.log 2>&1"
wait_log 420 "Init Done" docker exec "$AGENT_C" cat /tmp/sonic_simclock_run.log
say "binary ready (Init Done); waiting out the INIT ramp"
sleep_sim 6.0

say "starting drive script: $DRIVE_ARGS"
docker exec -d "$AGENT_C" bash -c "source /opt/ros/humble/setup.bash; \
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=$DOM; \
  python3 /ros2_ws/scripts/sonic_wbc_drive.py --rtf $RTF $DRIVE_ARGS > /tmp/sonic_drive.log 2>&1"
wait_log 300 "toggle_policy_action=True" docker exec "$AGENT_C" cat /tmp/sonic_drive.log

say "policy toggled — band release in ${RELEASE_AFTER} sim-s, recording starts then"

if [ "$MODE" = wave ]; then
  sleep_sim "$RELEASE_AFTER"
  touch "$HOST_REPO/_release_band" "$HOST_REPO/_rec_start"
  say "band released + recording"
  sleep_sim 10.0          # walk starts at 16.5; engage once the gait is cyclic
  touch "$HOST_REPO/_arm_go"
  say "ARM WAVE engaged"
else
  # Move the arms to the carry pose while the band still holds the robot —
  # the pose transition happens fully supported, and the (stochastic) band
  # release disturbance hits a robot that is already in its carry posture.
  sleep_sim 7.0
  touch "$HOST_REPO/_arm_go"
  say "carry pose engaged (band still held)"
  if [ "${BOX_GRASP_MODE:-spring}" = clamp ]; then
    # Clamp: close the grip EMPTY first (band still held), then insert the
    # box into the closed clamp slightly oversized — depenetration + PD
    # preload pinch it instantly, no free-fall window.
    sleep_sim 3.0
    touch "$HOST_REPO/_squeeze_go"
    say "clamp squeeze (empty, band held)"
    sleep_sim 2.0
    touch "$HOST_REPO/_release_band" "$HOST_REPO/_rec_start"
    say "band released + recording"
    sleep_sim 6.0
    touch "$HOST_REPO/_box_go"
    say "box inserted into closed clamp (task verifies seating + triggers preload)"
    sleep_sim 5.0
  else
    # Spring grasp: attach the box while the band still supports the robot —
    # the attach yank (large for heavy payloads) is absorbed by the band, and
    # the band release then transfers the full load to the robot ON CAMERA.
    touch "$HOST_REPO/_rec_start"
    say "recording from carry pose"
    sleep_sim 4.0
    touch "$HOST_REPO/_box_go"
    say "box attached (band still held — robot not yet loaded)"
    sleep_sim 4.0
    touch "$HOST_REPO/_release_band"
    say "band released — robot takes the payload"
    sleep_sim 7.0
  fi
  SHOT=$(ls -1 "$REC_SIDE_H" | grep jpg | tail -1)
  cp "$REC_SIDE_H/$SHOT" "$HOST_REPO/box_hold_${TAG}.jpg" && say "hold screenshot: box_hold_${TAG}.jpg ($SHOT)"
  if [ "${DROP_TEST:-0}" = 1 ]; then
    # phases: stand 26 / walk 36 / settle 39 / squat 45 / stand-up 53 /
    # walk-away 61 / stand 65. Open the hands MID-SQUAT (~toggle+42): the
    # robot sets the object down, stands up empty-handed and walks away —
    # the unambiguous no-attachment proof.
    sleep_sim 18.0
    touch "$HOST_REPO/_drop_go"
    say "DROP TEST — hands opening mid-squat"
  fi
fi

wait_log "$(python3 -c "print(int($TOTAL_SIM/$RTF) + 300)")" "trajectory complete" \
  docker exec "$AGENT_C" cat /tmp/sonic_drive.log
sleep_sim 5.0
say "trajectory complete — stopping"
docker exec "$AGENT_C" bash -c "ps aux | grep -E '[s]onic_wbc_drive|[g]1_deploy|[s]imclock_daemon' | awk '{print \$2}' | xargs -r kill" || true
docker exec "$SIM_C" bash -c "ps aux | grep '[c]li --task' | awk '{print \$2}' | xargs -r kill" || true

# Encode each view with EXACT per-frame durations from its sim-time manifest
# (wall duration of frame i = (sim_t[i+1]-sim_t[i]) / rtf), then composite the
# two wall-clock-real streams side by side.
encode_concat() { # <rec_dir_host> <concat_out>
  python3 - "$1" "$RTF" "$2" <<'PYEOF'
import sys
rec_dir, rtf, concat = sys.argv[1], float(sys.argv[2]), sys.argv[3]
rows = [l.strip().split(",") for l in open(f"{rec_dir}/manifest.csv") if l.strip()]
with open(concat, "w") as f:
    for i, (n, t) in enumerate(rows):
        dur = (float(rows[i + 1][1]) - float(t)) / rtf if i + 1 < len(rows) else 0.03 / rtf
        f.write(f"file '{rec_dir}/{int(n):05d}.jpg'\nduration {max(dur, 0.001):.6f}\n")
    f.write(f"file '{rec_dir}/{int(rows[-1][0]):05d}.jpg'\n")
total_sim = float(rows[-1][1]) - float(rows[0][1])
print(f"[encode] {rec_dir}: {len(rows)} frames, {total_sim:.1f} sim-s -> {total_sim/rtf:.1f}s video")
PYEOF
}
say "encoding side+back -> ${TAG}_dual.mp4"
encode_concat "$REC_SIDE_H" "/tmp/${TAG}_side.txt"
encode_concat "$REC_BACK_H" "/tmp/${TAG}_back.txt"
FILTER="[0:v]fps=30,format=yuv420p[l];[1:v]fps=30,format=yuv420p[r];[l][r]hstack=inputs=2:shortest=1[v]"
if [ -n "${VIDEO_LABEL:-}" ]; then
  FILTER="[0:v]fps=30,format=yuv420p[l];[1:v]fps=30,format=yuv420p[r];[l][r]hstack=inputs=2:shortest=1[vv];[vv]drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf:text='${VIDEO_LABEL}':fontsize=28:fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=10:x=(w-text_w)/2:y=16[v]"
fi
ffmpeg -y -f concat -safe 0 -i "/tmp/${TAG}_side.txt" -f concat -safe 0 -i "/tmp/${TAG}_back.txt" \
  -filter_complex "$FILTER" \
  -map "[v]" -c:v libx264 "$HOST_REPO/${TAG}_dual.mp4" >/dev/null 2>&1
say "done: ${TAG}_dual.mp4 (side $(ls "$REC_SIDE_H" | grep -c jpg) frames, back $(ls "$REC_BACK_H" | grep -c jpg) frames)"
