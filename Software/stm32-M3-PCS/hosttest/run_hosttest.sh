#!/bin/bash
# Host (PC) test for the 0x2B2/0x333/0x3B2 length negotiation, the temperature decode and the 0x224 DC-DC status decode.
# It compiles the REAL src/PCSCan.cpp (and the real libopeninv params.cpp) twice - once from a reference
# commit (default: the V1.02 tag) and once from this working tree - against small stand-ins for the CAN driver
# and the two enable pins, then replays the same scripted situations through both and compares every CAN frame
# that would have been sent. Nothing here touches hardware and nothing is transmitted.
#
# Usage:  ./run_hosttest.sh [reference-git-ref]       (run from anywhere; needs g++ and git)
# "OLD-UNIT" scenarios must print IDENTICAL. "NEWER-UNIT" scenarios show what the new 7 byte mode does.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
PCS=$(cd "$HERE/.." && pwd)                       # .../Software/stm32-M3-PCS
REPO=$(cd "$PCS/../.." && pwd)
REF=${1:-V1.02}
W=${TMPDIR:-/tmp}/pcs_hosttest
rm -rf "$W" && mkdir -p "$W/out" "$W/ref"
git -C "$REPO" archive "$REF" Software/stm32-M3-PCS/src Software/stm32-M3-PCS/include | tar -x -C "$W/ref"
REFPCS=$W/ref/Software/stm32-M3-PCS

build() {   # build <name> <pcs-dir> <extra flags>
  local D=$W/b_$1; mkdir -p "$D/libopencm3/stm32"
  cp "$2/src/PCSCan.cpp" "$2/include/PCSCan.h" "$2/include/param_prj.h" "$2/include/params.h" "$2/include/my_fp.h" "$2/include/my_string.h" "$D/"
  cp "$PCS/libopeninv/src/params.cpp" "$PCS/src/my_string.c" "$D/"
  cp "$HERE"/stub/*.h "$D/"; cp "$HERE/stub/libopencm3/stm32/rtc.h" "$D/libopencm3/stm32/"
  g++ -std=gnu++11 -O1 -Wall -Wextra -I"$D" -DSTM32F1 $3 -o "$W/h_$1" "$D/PCSCan.cpp" "$D/params.cpp" "$D/my_string.c" "$HERE/harness.cpp" 2> "$W/build_$1.log" || { cat "$W/build_$1.log"; exit 1; }
  echo "built $1: $(grep -c 'PCSCan.cpp.*warning' "$W/build_$1.log") warnings in PCSCan.cpp"
}
build master "$REFPCS" ""
build branch "$PCS" "-DBRANCH"

echo; echo "=== OLD-UNIT scenarios: every transmitted frame (ID, DLC, bytes) must be identical to $REF ==="
for s in none5 want3 want3once want3dups want3other none5other three_to_five want4; do
  "$W/h_master" $s "$W/out/m_$s.txt"; "$W/h_branch" $s "$W/out/b_$s.txt"
  if cmp -s "$W/out/m_$s.txt" "$W/out/b_$s.txt"; then r=IDENTICAL; else r=DIFFERENT; fi
  printf "%-14s %s  (%s frames)\n" $s $r "$(grep -vc '^#' "$W/out/b_$s.txt")"
done

echo; echo "=== OLD-UNIT scenarios again, with real 0x224 DC-DC status frames arriving every 100 ms (must still be identical) ==="
for s in none5 want3 want3once want3dups want3other none5other three_to_five want4; do
  PCS_FEED224=1 "$W/h_master" $s "$W/out/m224_$s.txt"; PCS_FEED224=1 "$W/h_branch" $s "$W/out/b224_$s.txt"
  if cmp -s "$W/out/m224_$s.txt" "$W/out/b224_$s.txt"; then r=IDENTICAL; else r=DIFFERENT; fi
  printf "%-14s %s  (%s frames)\n" $s $r "$(grep -vc '^#' "$W/out/b224_$s.txt")"
done

echo; echo "=== 0x224 DC-DC status decode (frames from CAN_Logs/ plus synthetic edge cases) ==="
"$W/h_master" dcdc224 "$W/out/m_224.txt"; "$W/h_branch" dcdc224 "$W/out/b_224.txt" || echo "BRANCH 0x224 DECODE FAILED"
echo "-- $REF --"; cat "$W/out/m_224.txt"; echo "-- branch --"; cat "$W/out/b_224.txt"
# the part before '|' is what V1.02 also decodes: it must not change (the restart logic inputs after '|' changed on purpose in 1.03.D3)
if diff <(grep -v '^#' "$W/out/m_224.txt" | sed 's/ | .*//') <(grep -v '^#' "$W/out/b_224.txt" | sed 's/ | .*//') > /dev/null; then
  echo "V1.02 decode columns (DCDCState, DCDCSub, DCDCFault, idcdc): IDENTICAL to $REF"
else echo "V1.02 decode columns: DIFFERENT from $REF"; fi

echo; echo "=== NEWER-UNIT scenarios: 0x2B2 length over time, branch vs $REF ==="
for s in want7 want7once want7dups want7other want7_stale want7_then5 want6 want8; do
  "$W/h_master" $s "$W/out/m_$s.txt"; "$W/h_branch" $s "$W/out/b_$s.txt"
  printf "%-12s branch: %s | ref: %s\n" $s "$(grep ' 2B2 ' "$W/out/b_$s.txt" | awk 'BEGIN{p=0}{if($3!=p){printf "%s@%dms ",$3,$1;p=$3}}')" "$(grep ' 2B2 ' "$W/out/m_$s.txt" | awk 'BEGIN{p=0}{if($3!=p){printf "%s@%dms ",$3,$1;p=$3}}')"
done
echo; echo "=== random alert storms: DLC must stay in {3,5,7} ==="
for sd in 1 2 3 4 5 6 7 8; do "$W/h_branch" rand /dev/null $sd; done
echo; echo "=== temperature decode (0x2A4) ==="; "$W/h_master" temps "$W/out/m_temps.txt"; "$W/h_branch" temps "$W/out/b_temps.txt"
echo "-- $REF --"; cat "$W/out/m_temps.txt"; echo "-- branch --"; cat "$W/out/b_temps.txt"
echo; echo "Frame logs are in $W/out"
