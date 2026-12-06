#!/bin/bash
# Host replay of the DC-DC restart logic. It copies the REAL DcdcRecovery() out of main.cpp (from this working tree and
# from a reference commit, default V1.02), builds each with its own real PCSCan.cpp, and replays the 0x224 messages from
# CAN_Logs/ (real timing) plus some made-up fault sequences. A healthy unit must show no restarts; a real fault must
# show a restart. Nothing here touches hardware and nothing is transmitted.
# Usage: ./run_restart_replay.sh [reference-git-ref]
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
PCS=$(cd "$HERE/.." && pwd)
REPO=$(cd "$PCS/../.." && pwd)
REF=${1:-V1.02}
W=${TMPDIR:-/tmp}/pcs_restart_replay
rm -rf "$W" && mkdir -p "$W/ref"
git -C "$REPO" archive "$REF" Software/stm32-M3-PCS/src Software/stm32-M3-PCS/include | tar -x -C "$W/ref"
build() {   # build <name> <pcs-dir> <extra flags>
  local D=$W/b_$1; mkdir -p "$D/libopencm3/stm32"
  cp "$2/src/PCSCan.cpp" "$2/include/PCSCan.h" "$2/include/param_prj.h" "$2/include/params.h" "$2/include/my_fp.h" "$2/include/my_string.h" "$D/"
  cp "$PCS/libopeninv/src/params.cpp" "$PCS/src/my_string.c" "$D/"
  cp "$HERE"/stub/*.h "$D/"; cp "$HERE/stub/libopencm3/stm32/rtc.h" "$D/libopencm3/stm32/"
  # copy the DcdcRecovery() function, from its first line to the first line that is just "}"
  awk '/^static void DcdcRecovery\(\)/{f=1} f{print} f&&/^}/{exit}' "$2/src/main.cpp" > "$D/dcdc_recovery.inc"
  [ -s "$D/dcdc_recovery.inc" ] || { echo "could not find DcdcRecovery() in $2/src/main.cpp"; exit 1; }
  g++ -std=gnu++11 -O1 -Wall -Wextra -I"$D" -DSTM32F1 $3 -o "$W/r_$1" "$D/PCSCan.cpp" "$D/params.cpp" "$D/my_string.c" "$HERE/restart_replay.cpp" 2> "$W/build_$1.log" || { cat "$W/build_$1.log"; exit 1; }
  echo "built $1 ($(wc -l < "$D/dcdc_recovery.inc") lines of DcdcRecovery from main.cpp, $(grep -c 'warning' "$W/build_$1.log") warnings)"
}
build ref "$W/ref/Software/stm32-M3-PCS" ""
build branch "$PCS" "-DBRANCH"
L=$REPO/CAN_Logs
# "stop" = the time the logged controller stopped asking for the DC-DC (the DC-DC goes back to idle at the end of
# these logs because the session ended). The 2019M3RHD logs are running from start to end.
LOGS="$L/2019M3RHD/3phase_charging.csv: $L/2019M3RHD/midcharge_10kw_3phase_66p.csv: $L/2019M3RHD/openccs.csv:
$L/2022/2020_pcs_failV4.csv:29.3 $L/2022/2020_pcs_failV4_day2.csv:28.1 $L/2022/2020_pcs_success_day2_500w.csv:52.2"
for who in branch ref; do
  echo; echo "=== $who: real logs (healthy DC-DC: must be 0 restarts) ==="
  for e in $LOGS; do f=${e%%:*}; s=${e##*:}; "$W/r_$who" log "$f" $s; done
  echo; echo "=== $who: made-up sequences (healthy_* must be 0 restarts; the others must restart) ==="
  for s in healthy_with_13_blip healthy_with_12_blip fault_latched silent_dropout stuck_13 field_failed status_lost; do "$W/r_$who" synth $s; done
done
echo; echo "=== branch: 0x204 main state / enable state as decoded (display only) ==="
for f in "$L/pcs_msgs_only.csv" "$L/2019M3RHD/3phase_charging.csv" "$L/2022/2020_pcs_failV4.csv" "$L/2022/2020_pcs_success_day2_500w.csv"; do "$W/r_branch" chg204 "$f"; done
