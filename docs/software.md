# ソフト

プログラムは 3 つあり、Raspberry Pi（Python。重い計算だけは C）、ゴミ箱の ESP32、中継役の ESP32 でそれぞれ動きます。

![全体の構成](img/system.svg)

## 画像を撮ってからゴミ箱が走るまで

1. カメラから、物までの距離が分かる深度画像と左右の赤外線画像を受け取る（1 秒に 90 枚）。
2. `detect.py` が飛んでいる物を探す。
3. 見つかったら、`irpt.py` が赤外線画像で位置を測り直し、ゴミ箱の口の高さまで落ちてくる場所と時刻を予測する。
4. `rim.py` の変換で、床の座標からゴミ箱の座標へ直す。`free.py` の表で、行き先を壁や物の手前までに収める。
5. `proto.py` が 1 秒に 60 回、行き先を中継役へ送る。中継役は中身を見ずに無線で送る。
6. `robot.ino` が、いまの位置から行き先まで、滑らない加速でゴミ箱を走らせる。状態（位置、速さ、電池、止まった理由）を毎回返す。
7. `spot.py` が、画像に写ったゴミ箱から本当の位置を測り、4 の変換を直す。

2〜5 は 1 つのプロセスで、7 は別のプロセスで動きます。測り直しに時間がかかっても、物を追う処理が止まらないようにするためです。

## Raspberry Pi（`pi/`）

| ファイル | 役目 |
|---|---|
| [catch.py](../pi/catch.py) | 本体。準備から投げるまでの流れ（置き場所の確認 → 床の測定 → 座標合わせ → 投げる・呼ぶ）を進め、下のプログラムをまとめて動かす |
| [detect.py](../pi/detect.py) | 深度画像から、飛んでいる物を見つける |
| [irpt.py](../pi/irpt.py)・[ircalc.c](../pi/ircalc.c) | 赤外線画像で細かく測り、落ちる場所を予測する。C は同じ計算を速くしたもので、初めて動かしたときに自動でビルドされる |
| [rim.py](../pi/rim.py) | 始める前の位置合わせ |
| [spot.py](../pi/spot.py) | 止まったときと走っているあいだの位置の測り直し |
| [free.py](../pi/free.py) | 壁や物の手前までの、進んでよい距離を求める |
| [gesture.py](../pi/gesture.py) | ゴミ箱を呼ぶ・どかす身ぶりを見分け、そのときの行き先を決める |
| [place.py](../pi/place.py) | 準備のときに、ゴミ箱を置ける場所をカメラの画像に緑で示す |
| [proto.py](../pi/proto.py) | 無線で送る指令と状態のデータ形式、記録 |
| [ctl.py](../pi/ctl.py)・[ui.py](../pi/ui.py) | 操作（画面のボタン、キーボード、中継役のボタン）と、ブラウザで見る操作画面 |
| [keep.py](../pi/keep.py) | 記録で SD カードがいっぱいにならないようにする |
| [autostart/](../pi/autostart) | 電源を入れたときに自動で始まるようにする設定 |
| [sim.py](../pi/sim.py)・[gsim.py](../pi/gsim.py)・`test_*.py` | 実物なしで試すための、模擬のゴミ箱・人とテスト |

使っているのは、標準ライブラリと numpy、カメラの画像を取り込む pyrealsense2、画像に重ね書きする pillow、中継役とやり取りする pyserial です（pyserial は、Pi では無くても動きますが、PC で試すときは要ります）。OpenCV も機械学習のライブラリも使っていません。

操作画面は Pi の中で動く Web ページです。インターネットにつながっていなくても、Pi につないだ画面で同じように使えます。

## ESP32（`firmware/`）

| フォルダ | 役目 |
|---|---|
| [robot/](../firmware/robot) | ゴミ箱のプログラム。3 輪の速さの制御、車輪の回転から位置を数える処理（オドメトリ）、行き先までの走行、止まる仕組み、LED を受け持つ。起動から 15 秒のあいだにゲームパッド（DualSense）をつなぐと、手動で走らせることもできる |
| [relay/](../firmware/relay) | 中継役のプログラム。Pi の USB とゴミ箱への無線（ESP-NOW）をつなぐだけ |
| [drive_sim/](../firmware/drive_sim) | `robot.ino` の走りの部分を取り出し、PC の中の 3 輪のモデルで試す |

無線と USB でやり取りするデータの形式は、[proto.py](../pi/proto.py) と [relay.ino](../firmware/relay/relay.ino) の冒頭に書いてあります。

## PC で試す

カメラもゴミ箱も無しで、ひと通り動かせます。次は [uv](https://docs.astral.sh/uv/) を使う例で、`pi/` で実行します。

```sh
# 位置合わせから投げるまでの全部を、作り物のカメラとゴミ箱で流す（操作画面のボタンも自動で押す）
uv run --no-project --with numpy --with pillow --with pyserial python test_session.py --plan demo --by page --short --out /tmp/session

# 部品ごと
uv run --no-project --with numpy --with pillow python place.py test
uv run --no-project --with numpy python free.py test
uv run --no-project --with numpy python spot.py test
uv run --no-project --with numpy --with pyserial python test_rezero.py
uv run --no-project --with numpy python gsim.py drive
uv run --no-project --with numpy python gsim.py test --layout line,near
```

結果は ○ と × で出ます。`gsim.py test`（身ぶりの見分け）には、× になる場面がいくつか残っています。真横に立つ、腕が体の陰に入るなどの苦手な場面を、できないものとして表に残しているためです。

ゴミ箱の走りは g++ のある Linux か WSL で試します（15 秒ほど）。

```sh
sh firmware/drive_sim/run.sh
```

実際に投げた記録には人と部屋が写るので、公開していません。
