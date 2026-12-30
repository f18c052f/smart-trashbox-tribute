#!/bin/sh
# 開発PC で、robot の走り（速さの制御・指令の作り方・1 本で数える）を、作り物の 3 輪の機体で試す。g++ が要る（WSL で流す）。約 15 秒。
#   sh run.sh [出力フォルダ] [項目...]   項目: go（着くまで） move（目標が動く） fault（信号の途切れ） lock（軸が止められた）。無ければ全部
# 制御のコードは写しを持たず、そのつど robot.ino から取り出す。機体の値（pars.txt）は 2026-12-28 の床の記録に合わせた 5 組。
here=$(cd "$(dirname "$0")" && pwd); ino="$here/../robot/robot.ino"; out=${1:-$(mktemp -d)}; [ $# -gt 0 ] && shift
mkdir -p "$out"; f="$out/ino.txt"; tr -d '\r' < "$ino" > "$f"
fn() { awk -v n="$1" '!on && $0 ~ "^(void|bool|int32_t|float) " n "\\(" && !/;$/ {on=1} on {print} on && /^}/ {exit}' "$f"; }
st() { awk -v n="$1" '$0 ~ "^struct " n " \\{" {on=1} on {print} on && /^};/ {exit}' "$f"; }
{
  awk '/^\/\/ ---- 止める仕組み/ {on=1} /^\/\/ ---- ピン/ {exit} on {print}' "$f"  # 定数（KS・LEVELS など）
  grep -E '^const float (WHEEL_DEG|ROBOT_R_MM|WHEEL_D_MM|COUNTS_PER_REV|ODO_SCALE)' "$f"
  st Wheel; st SpeedCtl; st Pose
  cat "$here/globals.inc"
  for n in computeMinv integratePose odoUpdate stepRatio wheelMmps accFor setDrive setBrakeOut setCoast updateSpeeds coastAll restNow speedWheel autoStep; do fn $n; done
} > "$out/fw.inc"
# 0.1 秒ごとの見張り（表示・記録の行は除く）と、ロック保護の条件
{ awk '/SpeedCtl& sc = spd\[k\];/ {on=1} /if \(splitLogged < SPLIT_LOG_MAX\)/ {exit} on {print}' "$f"; echo '      }'; } > "$out/split.inc"
grep -E '^  bool (turning|slow) = ' "$f" > "$out/slow.inc"
for x in fw split slow; do [ -s "$out/$x.inc" ] || { echo "取り出せない: $x"; exit 1; }; done
opt="-O2 -std=c++17 -Wall -Wno-unused -Wno-misleading-indentation -I$out -I$here/../robot"
g++ $opt "$here/drive_sim.cpp" -o "$out/drive_sim" || exit 1
g++ $opt "$here/led_test.cpp" -o "$out/led_test" || exit 1
cp "$here/pars.txt" "$out/"; cd "$out" || exit 1
[ $# -gt 0 ] || set -- go move fault lock
for t in "$@"; do ./drive_sim "$t" > "$out/$t.txt" 2>&1 & done; wait
./led_test > "$out/led.txt"; set -- "$@" led
bad=0; for t in "$@"; do cat "$out/$t.txt"; grep -q '×' "$out/$t.txt" && bad=1; grep -q '終わり' "$out/$t.txt" || bad=1; done
[ $bad = 0 ] && echo "全部 ○" || { echo "× がある"; exit 1; }
