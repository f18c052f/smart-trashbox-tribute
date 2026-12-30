#!/bin/sh
# trashbox.service が流す。記録は ~/trashbox/log/demo/demo-<日時>.txt（古い物は keep.py が消す）。
cd "$(dirname "$0")/.." || exit 1
mkdir -p log/demo
F=log/demo/demo-$(date +%Y%m%d-%H%M%S).txt
{ date > "$F"; } 2>/dev/null || F=/dev/null  # カードがいっぱいで書けなくても、始める（空のファイルだけは作れることがあるので、中身まで書いてみる）
exec >> "$F" 2>&1

# 試し: autostart/wifi-off-once があれば、今回の起動のあいだだけ Wi-Fi を切る（次に電源を入れると戻る。画面の下に「Wi-Fi なし」と出る）
if [ -e autostart/wifi-off-once ]; then
  rm -f autostart/wifi-off-once
  (
    n=0
    until sudo -n /usr/bin/nmcli device set wlan0 managed no; do
      n=$((n + 1))
      [ "$n" -ge 60 ] && echo 'Wi-Fi を切れなかった' && exit
      sleep 1
    done
    echo 'Wi-Fi を切った（今回の起動のあいだだけ）'
  ) &
fi

# 計算の速さの上限（MHz）。電圧が足りなくなって、もっと遅くされるのを防ぐ
if [ -r autostart/cpu-mhz ]; then sudo -n /usr/local/sbin/trashbox-cpu "$(cat autostart/cpu-mhz)" || echo '計算の速さの上限を変えられなかった（autostart/setup.sh を流す）'; fi

# 電圧が足りているかを 1 秒ごとに見て、変わったときだけ記録に残す（末尾が 5 なら、いま足りない。0x50000 は、起動してから 1 回は足りなかった印）
(
  p=
  while :; do
    v=$(vcgencmd get_throttled)
    [ "$v" = "$p" ] || echo "$(date +%T) 電圧 $v"
    p=$v
    sleep 1
  done
) &

export PYTHONUNBUFFERED=1
exec python3 catch.py session --plan demo
