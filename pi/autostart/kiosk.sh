#!/bin/sh
# Pi につないだ画面に、状態のページを出し続ける。tty1 の自動ログインから呼ばれる（autostart/setup.sh が ~/.profile に足す）。
# 画面が無ければ、つながるまで待つ。あとからつないでも、抜いて挿し直してもよい。画面が無くても、catch.py は別に動いている。
D=$(cd "$(dirname "$0")" && pwd)
export TRASHBOX_URL=http://localhost:8081/
connected() { grep -qx connected /sys/class/drm/card*-HDMI-A-*/status 2>/dev/null; }
serving() { python3 -c 'import urllib.request as u; u.urlopen("http://127.0.0.1:8081/state.json", timeout=2)' 2>/dev/null; }

while :; do
  until connected; do sleep 2; done
  until serving; do sleep 1; done
  labwc -C "$D/labwc" -S "/bin/sh $D/browser.sh" > "${XDG_RUNTIME_DIR:-/tmp}/trashbox-kiosk.log" 2>&1
  sleep 2
done
