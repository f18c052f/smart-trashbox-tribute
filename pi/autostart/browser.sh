#!/bin/sh
# labwc の中で、ページを全画面で出す。画面が抜けたら終わる（kiosk.sh が、つながるのを待って出し直す）。
P=$HOME/.cache/trashbox-chromium
rm -rf "$P"  # 電源を抜いたあとの「復元しますか」を出さないように、毎回新しく始める
chromium --kiosk --ozone-platform=wayland --user-data-dir="$P" --no-first-run --no-default-browser-check --noerrdialogs \
  --password-store=basic --autoplay-policy=no-user-gesture-required --disable-features=Translate --disable-sync \
  --disable-background-networking --disable-component-update "${TRASHBOX_URL:-http://localhost:8081/}" &
B=$!
out=0
while kill -0 "$B" 2>/dev/null; do
  sleep 2
  if grep -qx connected /sys/class/drm/card*-HDMI-A-*/status; then out=0; else out=$((out + 1)); fi
  if [ "$out" -ge 3 ]; then kill "$B"; break; fi
done
wait "$B"
