#!/bin/sh
# Pi に、git の決まった版の pi/ をそのまま入れる。書きかけの変更は入らない。PC の Git Bash・WSL・Linux・Mac から:
#   sh deploy.sh raspi@<Pi の IP アドレス> [版]     版: タグかコミット。無ければ HEAD
# 入る所は Pi の ~/trashbox/。前の物は ~/trashbox/prev/ に 1 つの tgz で控える。前の版へ戻すときは、その版を付けてもう一度流す。
# 動いているプログラム（trashbox）は止めて入れ、終わったらまた動かす。ゴミ箱が動いていないときに流す。
# TRASHBOX_SH="sh -c" のようにすると、ssh の代わりにそれで流す（PC での試し用。HOME の下に入る）。
set -eu
cd "$(dirname "$0")"
[ $# -ge 1 ] || { echo '使い方: sh deploy.sh raspi@<Pi の IP アドレス> [版]'; exit 1; }
V=${2:-HEAD}
SH=${TRASHBOX_SH:-ssh $1}
ID="$(git show -s --format=%cd --date=format:%Y-%m-%d "$V^{commit}") $(git describe --tags --always "$V")"
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
mkdir -p "$T/trashbox"
git -c core.autocrlf=false archive "$V:pi" | tar -x -C "$T/trashbox"
echo "$ID" > "$T/trashbox/VERSION"
(cd "$T/trashbox" && find . -type f ! -name MD5 | LC_ALL=C sort | xargs md5sum | tr -d '*' > MD5)
if grep -rlI "$(printf '\r')" "$T/trashbox"; then echo '改行が CRLF のファイルがある。やめる'; exit 1; fi
tar -c -C "$T" trashbox | $SH '
  set -e
  cd ~
  systemctl --user stop trashbox 2>/dev/null || true
  mkdir -p trashbox/prev
  P=trashbox/prev/$(date +%Y%m%d-%H%M%S).tgz
  L=$(ls -d trashbox/*.py trashbox/*.c trashbox/VERSION trashbox/MD5 trashbox/autostart 2>/dev/null || true)
  [ -z "$L" ] || tar -czf "$P" $L
  tar -x
  cd trashbox
  md5sum -c --quiet MD5
  python3 -c "import catch, irpt, sys; sys.exit(irpt.LIB is None)"  # Pi の上で読み込める。C の部品も、ここで作っておく
  sync  # カードへ書き切る（このあと電源が切れても、入れた物が壊れないように）
  echo "入れた: $(cat VERSION)（中身も合っていて、読み込める）"
  systemctl --user start trashbox 2>/dev/null || true'
