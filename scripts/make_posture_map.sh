#!/bin/bash
# Assemble the captioned SONIC arm-posture tolerance compilation.
set -eo pipefail
R=/home/hanyanggu/sim-platform-videos
T=$R/artifacts/test_runs
F=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf
O=/tmp/posture_segs
mkdir -p "$O"

seg() { # seg <out> <in> <ss> <to> <line1> <line2>
  local out=$1 in=$2 ss=$3 to=$4 l1=$5 l2=$6
  ffmpeg -y -ss "$ss" -to "$to" -i "$in" -filter_complex \
    "[0:v]scale=1920:540,setsar=1,fps=30,drawtext=fontfile=$F:text='$l1':fontsize=30:fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=10:x=(w-text_w)/2:y=16,drawtext=fontfile=$F:text='$l2':fontsize=24:fontcolor=0xFFD54A:box=1:boxcolor=black@0.55:boxborderw=8:x=(w-text_w)/2:y=62,format=yuv420p[v]" \
    -map "[v]" -c:v libx264 -preset fast -crf 20 "$O/$out" >/dev/null 2>&1
  echo "built $out"
}

# intro card
ffmpeg -y -f lavfi -i "color=c=0x14181d:s=1920x540:d=3.5,fps=30" -filter_complex \
  "[0:v]drawtext=fontfile=$F:text='SONIC WBC — tolerance to external (non-policy) arm control':fontsize=42:fontcolor=white:x=(w-text_w)/2:y=190,drawtext=fontfile=$F:text='Unitree G1 29-DoF in Isaac Sim — real SONIC deploy policy — arm joints overridden sim-side':fontsize=24:fontcolor=0xAAB4C0:x=(w-text_w)/2:y=290,format=yuv420p[v]" \
  -map "[v]" -c:v libx264 -preset fast -crf 20 "$O/00_intro.mp4" >/dev/null 2>&1
echo "built 00_intro.mp4"

seg 01_overhead.mp4 "$T/wave_0p7_dual.mp4"  3.1 19.6 \
  "1/4  Overhead wave (shoulder pitch -2.0 rad)" \
  "Falls backward about 3 s after takeover"
seg 02_lateral.mp4  "$T/wave4_dual.mp4"      0   16.5 \
  "2/4  Wide lateral V (shoulder roll 1.35 rad)" \
  "Falls forward at the first gait step"
seg 03_forward.mp4  "$T/wave_0p45_dual.mp4"  0   30 \
  "3/4  Forward-horizontal arms (shoulder pitch -1.6 rad)" \
  "Never falls — drifts BACKWARD in a crouching shuffle"
seg 04_forward2.mp4 "$T/wave_0p45_dual.mp4"  66  82 \
  "3/4  (continued) same run 40 s later" \
  "Settled 2.3 m behind start in a deep crouch — still balanced"
seg 05_works.mp4    "$R/artifacts/demo_videos/wave5_dual.mp4" 18.3 42.3 \
  "4/4  Forearm-dominant wave engaged mid-walk (deliverable config)" \
  "Walks 2.2 m forward while waving — stable"

cd "$O"
printf "file '%s'\n" 00_intro.mp4 01_overhead.mp4 02_lateral.mp4 03_forward.mp4 04_forward2.mp4 05_works.mp4 > list.txt
ffmpeg -y -f concat -safe 0 -i list.txt -c copy "$R/artifacts/demo_videos/sonic_arm_posture_map.mp4" >/dev/null 2>&1
ffprobe -v quiet -show_entries format=duration,size -of csv=p=0 "$R/artifacts/demo_videos/sonic_arm_posture_map.mp4"
