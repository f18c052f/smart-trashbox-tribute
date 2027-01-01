#!/bin/sh
# 電源を入れたら自分で動く設定を、まとめて 1 回で入れる。パスワードを打つのは、これを流すときの 1 回だけ。何度流してもよい。
#   開発PC のターミナルから: ssh -t raspi@<Pi の IP アドレス> sudo sh trashbox/autostart/setup.sh
#   元に戻す:               ssh -t raspi@<Pi の IP アドレス> sudo sh trashbox/autostart/setup.sh --undo
#
# 入れるもの:
#   1. /etc/sudoers.d/020_trashbox : raspi が、パスワードなしで「Pi を切る」「Wi-Fi を切る」「計算の速さの上限を変える」だけをできるようにする
#      /usr/local/sbin/trashbox-cpu : 計算の速さの上限を変える台本（管理者だけが書き換えられる所に置く）
#   2. trashbox.service       : 電源を入れたら catch.py が動く（ログインを待たない）
#   3. ~/.profile              : つないだ画面にページを出す（tty1 の自動ログインのときだけ）
# 効くのは、次に電源を入れたときから。いま動いているものは止めない。
set -eu
[ "$(id -u)" = 0 ] || { echo 'sudo を付けて流す'; exit 1; }
U=${SUDO_USER:-raspi}
[ "$U" != root ] || U=raspi
H=$(getent passwd "$U" | cut -d: -f6)
D=$H/trashbox/autostart
S=/etc/sudoers.d/020_trashbox
F=/usr/local/sbin/trashbox-cpu
C=$H/.config/systemd/user
A='# >>> trashbox'
Z='# <<< trashbox'

reload() { systemctl --user -M "$U@" daemon-reload 2>/dev/null || true; }
unprofile() { [ ! -f "$H/.profile" ] || sed -i "/^$A/,/^$Z/d" "$H/.profile"; }

if [ "${1:-}" = --undo ]; then
  [ ! -x "$F" ] || "$F" 0 || true
  rm -f "$S" "$F" "$C/trashbox.service" "$C/default.target.wants/trashbox.service"
  unprofile
  loginctl disable-linger "$U" || true
  reload
  echo '元に戻した（いま動いているものは、次に電源を入れたときに止まる）'
  exit 0
fi

[ -f "$D/start.sh" ] || { echo "$D が無い（先に deploy.sh で入れる）"; exit 1; }

T=$(mktemp)
cat > "$T" <<X
# smart trashbox（trashbox/autostart/setup.sh が入れた）
$U ALL=(root) NOPASSWD: /usr/sbin/shutdown -h now, /usr/bin/nmcli device set wlan0 managed no, $F
X
visudo -cqf "$T"
install -m 0755 -o root -g root "$D/trashbox-cpu" "$F"
install -m 0440 -o root -g root "$T" "$S"
rm -f "$T"

for d in "$H/.config" "$H/.config/systemd" "$C" "$C/default.target.wants"; do
  [ -d "$d" ] || install -d -o "$U" -g "$U" "$d"
done
install -m 0644 -o "$U" -g "$U" "$D/trashbox.service" "$C/trashbox.service"
ln -sfn "$C/trashbox.service" "$C/default.target.wants/trashbox.service"
chown -h "$U:$U" "$C/default.target.wants/trashbox.service"
loginctl enable-linger "$U"
reload

unprofile
cat >> "$H/.profile" <<X
$A（trashbox/autostart/setup.sh が足した。画面にページを出す）
if [ "\$(tty)" = /dev/tty1 ] && [ -f "\$HOME/trashbox/autostart/kiosk.sh" ]; then
  /bin/sh "\$HOME/trashbox/autostart/kiosk.sh"
fi
$Z
X
chown "$U:$U" "$H/.profile"

# 確かめ（切らずに見る）
runuser -u "$U" -- sudo -n -l | grep -q 'NOPASSWD:.*/usr/sbin/shutdown -h now' && echo '○ パスワードなしで切れる'
runuser -u "$U" -- sudo -n "$F" 0 >/dev/null && echo '○ 計算の速さの上限を変えられる'
[ -e "/var/lib/systemd/linger/$U" ] && echo '○ 電源を入れたら動く'
grep -q "^$A" "$H/.profile" && echo '○ つないだ画面にページが出る'
grep -qs -- "--autologin $U" /etc/systemd/system/getty@tty1.service.d/*.conf || echo '⚠ tty1 の自動ログインが無い。画面にページが出ない'
echo '終わり。次に電源を入れたときから自分で動く'
