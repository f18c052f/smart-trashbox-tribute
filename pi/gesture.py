"""ジェスチャー: Depth から人の体を取り出し、「来て」「離れて」を見分けて、機体の行き先を決める（numpy だけ。Pi でも開発PC でも動く）。

  来て  : ゴミ箱を指して 0.5 秒止め、その手を胸元へ引き寄せる
  離れて: 腕を伸ばしたまま横へ大きく払う（45° 以上。カメラから見て体の陰になる向きへ払うと見えない）
  場面で分ける（2026-12-30）: 家で待つ機体へは、離れた所からは 来て だけ。大きく払うのは 0.8m より近い人だけ（よける）。呼ばれて人の前にいるあいだは 1.0m まで（家へ戻る）。
  しっしっ（手先を小さく払う）は使わない: 本物の人は腕ごと出し入れし、ゴミを入れる動きと見分けられなかった。

catch.py の run（session の「投げる」の段も）に --gesture を付けると、機体が家で待っているあいだと、ジェスチャーで動いているあいだに受け付ける。

python3 gesture.py rec [--out ~/trashbox/grec] [--ui-port 8081] [--fake-person rec]
  Pi で、カメラの前でするジェスチャーを、状態のページの指示（rec_plan）に合わせて記録する（機体は電源を切って家に置く。カメラだけ）。
  初めに 5 秒、人のいない背景と床を取る。記録は半分の大きさ（424×240）・30fps で、指示ごとの区切りを付ける。
  --fake-person rec: 開発PC で、台本どおりに動く作り物の人（gsim.py）を記録して試す。
python gesture.py replay <記録> [--truth 実際の動き.json | --calib calib.json | --bin r,f] [--out 結果.json]
  開発PC で、記録に判定を流し、指示ごとに何を見分けたかと、しきい値を決めるための値を出す。ゴミ箱は calib の家（オドメトリの原点）。
  --truth: 画を見て書いた実際の動き（時刻と種類）で採点する。指示どおりの時刻に動いたとは限らないため。床（dq 入り）とゴミ箱の位置も入っている。

見分け方（1 秒に 15 回）:
  1. 4 画素ごとの点のうち、人のいない背景より 12cm 以上手前で、床から 0.45〜2.3m の点（機体とゴミ箱は縁 0.37m より下なので入らない）。
     となりの点と距離がそろわない点（人の縁のにじみ）は捨てる。床の上の 10cm のます目でつながった塊に分け、腰と頭の高さの両方に点がある塊を人とする。
  2. 人ごとに胴の軸を出す（腰と腿の点の真ん中 → 胸の高さの見えている幅 → 頭の見えている面から光線の向きに直す）。
     軸から水平に 30cm より離れた、床から 0.62m〜肩の上 0.45m の点を、向きでまとめて腕とする。
     体や腕の縁から奥へ尾を引く点（すぐ隣に 0.15m 以上手前の点がある）は捨てる。
  3. 腕の先がゴミ箱の向き（左右 ±35°、上下 ±30°）にあり、伸ばしていて（軸から 40cm。ゴミ箱が近いと腕が下を向くぶん下げる）、0.5 秒止まっていたら
     「指している」。指し続けているあいだは待ち、動き始めたら、指していた所からの腕の先のずれを、胴から見た 手前へ・横へ・上下 に分けて見る:
     伸ばしたまま横へ 18cm 以上 = 離れて（0.8m より近い人だけ。遠ければ何もしない）。手前へ 12cm 以上縮んで、下がっていない（ひじを曲げて引き寄せた）= 来て。
     下がる・肩より上へ上がる・見えなくなる = 何もしない。ゴミ箱に手が届く所（0.6m より近い）の人は見ない。
"""
import argparse
import json
import math
import os
import shutil
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

import free
from proto import LED_AWAY, LED_COME

# ---- 人を取り出す ----
STRIDE = 4  # 元の画像（848×480）で 4 画素ごと（212×120 点）。半分の大きさの記録なら 2
NEAR_BG = 0.12  # 人のいない背景より、これだけ手前なら人の点（m）
NEAR_BG2 = 0.038  # ただし、少なくとも NEAR_BG2·z²（背景のばらつき 0.0095·z² の 4 倍。3m で 0.34m）。0.12m だけでは、3m 先の壁やベッドのちらつきが人に見えた（2026-12-28）
H_MIN, H_MAX = 0.45, 2.3  # 床からの高さ（m）。ゴミ箱の縁 0.37m より上だけ
LOW_MIN = 0.06  # これより上・H_MIN より下の点は、通り道の物を見るのに使う
Z_MAX = 4.0  # カメラからこれより遠い点は使わない（3.5m 先で Depth のばらつきが 8cm になる）
EDGE0, EDGE2 = 0.04, 0.024  # となりの 4 点のうち 2 点以上が、距離で EDGE0 + EDGE2·z² 以内にそろっていなければ捨てる（人の縁のにじみ）。
# z² の分は Depth のばらつき（04 で 0.0068·z²）の、となりとの差の 2.5 倍（2m で 0.14m、3.2m で 0.29m。縁のにじみは前と後ろで 1m ほど違う）
TAIL_PX, TAIL_D = 8, 0.15  # 元の画像で上下左右 8 画素までに 0.15m より手前の点があれば捨てる（体や腕の縁から奥へ尾を引く点。2026-12-28 の
#   記録では、指した腕の後ろの尾が腕とくっつき、向きが 70° ずれて見えた）。まっすぐ奥へ伸ばした腕でも、8 画素で 0.13m ほど
CELL = 0.10  # 床の上のます目（人ごとに分ける）
MIN_PTS = 120  # 人とみなす点の数（2m 先の人で 2000 点ほど、3.5m 先で 600 点ほど）
AXIS_BAND = (0.55, 0.95)  # だいたいの真ん中を出す高さ（腰と腿。近いゴミ箱を指す手も 0.8m ほどまで下がって入るが、点は足よりずっと少ない）
TORSO_BAND = (0.95, 1.35)  # 胴の軸を出す高さ（だいたいの真ん中から 0.3m 以内の点だけ。伸ばした腕は入らない）
HEAD_R = 0.10  # 頭の半径。光線の向きの位置は、頭（てっぺんから 22cm、胴から 0.2m 以内）の見えている面の真ん中から 0.87·HEAD_R 奥
TORSO_W, TORSO_D = 0.38, 0.22  # 胴の幅と厚み。見えている胴の幅（カメラの光線と直角の向き）から、奥行きの半分を出す（横から見れば幅が奥行き）
ARM_D = 0.30  # 胴の軸から水平にこれより離れた、腕の高さの点を腕とみる（肩は軸から 20cm ほど）
ARM_H_MIN = 0.62  # 腕の高さの下限。指して下ろす手を、下ろしきるまで追う（ひじに乗り移ると「来て」に見える）。下ろした手は 0.75〜0.85m で軸から 20cm ほどなので、ARM_D で外れる
SHOULDER_DOWN = 0.25  # 頭のてっぺんから肩まで
SHOULDER_RANGE = (1.15, 1.55)
SHOULDER_CLIPPED = 1.35  # 頭が画面の上で切れているときの肩の高さの下限
ARM_NOM = 0.66  # 肩から、伸ばした腕の先まで

# ---- 見分ける ----
EXT_D = 0.40  # 腕の先が軸からこれより遠ければ「伸ばしている」（伸ばした腕は 0.55〜0.7m。ゴミ箱まで 0.9m で指すと 0.49m）
EXT_K = 0.75  # ゴミ箱が EXT_NEAR より近いと腕は下を向き、先が軸から離れない（0.7m 先なら 0.35m ほど）。そのときは
#   伸ばした腕が水平に届く見込み（ARM_NOM × cos(ゴミ箱への下向きの角)）のこの割合まで下げる。ARM_D より下げない
REACH3 = (0.53, 0.85)  # 肩（軸の上・頭から 25cm 下）から腕の先まで（指した腕は 0.6〜0.78m、胸の前でスマホを持つ手は 0.46m まで）
EXT_NEAR = 0.9  # それより遠いゴミ箱では下げない（胸の前で組んだ腕の先が 0.35m ほど出て、前にあるゴミ箱を指したように見える）
POINT_TOL = math.radians(35)  # ゴミ箱の向きとの違い
POINT_EL = (math.radians(-12), math.radians(30))  # 上下の向きは、ゴミ箱の高さ BIN_AIM_H へ向けた線から下へ・上へこれ以内（横へ水平に広げた腕と、
#   投げる前に缶を腰の前で低く構えた手（線より 17° 下）は、指したとみない。2026-12-28 の人は、線より 4° 下〜15° 上を指していた）
BIN_AIM_H = 0.30  # 指す先の高さ（ゴミ箱の真ん中）
HOLD_SEC = 0.5  # 指して止める時間
STILL = 0.08  # 止めているあいだの腕の先のずれ（m）。HOLD_SEC のうち 4 分の 3 の回がこれ以内
STILL_ONE = 0.12  # 1 回ごとのずれはここまで許す（遠いと、止めた腕の先でも 1 回だけ 0.1m ほど飛ぶ）。これを越えたら動き始めたとみる
HOLD_MISS = 2  # 止めるまでのあいだ、腕が欠けた・揺れたのをこれだけ続けて待つ
ACT_SEC = 1.5  # 動き始めてから、見分けがつくまでの時間の上限
# 指していた所からの腕の先のずれを、胴から見て「手前へ縮んだ分 inw」「横 lat」「上下 dh」に分けて見る（2026-12-28 の記録の 22 回で決めた）
SWEEP_D = 0.18  # 離れて: 腕を伸ばしたまま横へこれだけ動いた（記録では 0.19〜0.6m。来て は 0.16m まで）
SWEEP_L = 0.78  # 伸ばしたまま = 胴の軸から腕の先までが、指していたときのこの割合以上（払い終わりは縮むので、2 回目は SWEEP_L2）
SWEEP_L2 = 0.60
SWEEP_IN = -0.08  # 伸ばした腕は前へはもう伸びない（投げる手は前へ伸びる）
SWEEP_H = (-0.06, 0.45)  # そのときの上下（下ろす手は下がりながら縮むので、下へは狭く）
PULL_D = 0.12  # 来て: 手前へこれだけ縮んだ
PULL_LAT = 1.1  # 横のずれは、縮んだ分のこの倍まで（胸元の手は、体の縁の点が混ざって横へずれて見える）
PULL_UP, PULL_UP0 = 0.5, 0.03  # 来て: 縮んだ分だけ、指していた腕の線に沿って手が上がる。その半分から 3cm 引いた高さより上（下ろす手は下がる）
PULL_SEC = 0.12  # 来て: 1 回目からこれだけたっても 離れて の動きが無ければ決める
GONE_D = 0.08  # 来て と決まる前に腕が見えなくなったとき（胸元の手は体に重なる）: 手前へこれだけ縮みかけていて、上がっている
GONE_H = 0.10  # 同じく、すぐ近くのゴミ箱を指した腕（ほぼ真下を向く）は、縮まずにこれだけ上がってから見えなくなる
NEAR_BIN = 0.60  # ゴミ箱がこれより近い人（胴の軸から）には、指して止める見分け方を使わない。手が届くので、ゴミを入れて手を戻すのが 来て や 離れて に見える
# すぐ前の 離れて（_near）: 前へ出した手が、伸びたまま体の横まで動いた。ゴミを入れて戻す手は体の横 0.25m ほどに収まり、払った手は 0.45m より外へ出る
AT_AWAY = 1.00  # 離れて を見分ける、ゴミ箱と人（胴の軸）の近さ。呼ばれて人の前にいるあいだは、ここまで使う（半歩下がっても効くように。1.2m では、振り向いて歩くだけで反応した。2026-12-30 の記録）
NEAR_AWAY = 0.80  # 家で待つ機体へは、ゴミ箱がこれより近い人に使う（NEAR_BIN とのあいだは両方で見る）
NEAR_FRONT = (0.20, 0.30)  # 前へ出した手: 軸からゴミ箱の向きへこれより前、左右はこれ以内（真下近くを指した手は軸から 0.25m ほどで、腕の点 ARM_D には入らない）
NEAR_FRONT_N = 5  # それが、この 1.6 秒にこれだけの回あり（0.3 秒ほど）、
NEAR_SEC = 0.6  # 最後に見えてからこれまでに横へ出る
NEAR_D, NEAR_LAT, NEAR_MOVE = 0.45, 0.38, 0.22  # 横へ出た手: 軸からの遠さ、ゴミ箱への線からの横のずれ、前にあった所から横へ動いた分
NEAR_COOL = 1.5
LOWER_H = 0.12  # 下ろした: 腕の先がこれだけ下がった
MIN_ARM_N = 6  # act のあいだ、これより点の少ない腕のかけらは見ない
JUMP = 0.55  # 次の点で同じ腕とみなす、腕の先の動き（1/15 秒で）。速く払う手は 1 回で 0.25〜0.4m 動く
JUMP_IN = 0.20  # そのうち胴へ縮む向きはここまで（下ろした腕のひじに乗り移ると、1 回で 0.3m ほど縮む。引き寄せる手は 0.12m ほど）
TRACK_AZ = math.radians(60)  # 次の点で同じ腕とみなす向きの違い（胴の軸から見て）
COOL_SEC = 0.3  # 見分けたあと、腕を下ろして（ゴミ箱を指していない）これだけたったら次を受ける
COOL_MIN = 0.5
MATCH = 0.35  # 人を前の点とつなぐ距離
TRACK_LOST = 0.7

# ---- 機体の行き先（ジェスチャーで動くのは段 4 だけ。速さは段 0 と同じ最高 0.3m/s で、範囲が ±1.4m と広い。robot の LEVELS）----
LEVEL = 4
COME_STOP = 0.50  # 来て: 人の胴の軸から機体の中心まで。はじめの 0.70 は、床で「腕を伸ばしても入らない」（2026-12-28）。
#   同じ人がゴミを入れるふりで自分から立った所は 0.42〜0.48m（記録 g1228-092921）
COME_NEAR = 0.02  # 止まる距離までこれだけになったら止める（0.05 では 2〜7cm 手前で止まっていた）
REACH_COME = 1.3  # 来て: 家からこれより遠くへは行かない
REACH_ASIDE = 0.7  # 家での離れて: 家からこれだけ（壁や物があれば、その手前まで。free.py）
ASIDE_TURN = (0, 30, -30, 60, -60, 90, -90)  # 人の反対側に物があるときに試す、よける向き（度）
ASIDE_MIN = 0.10  # 人から離れられるのがこれより短ければ、動かない（横へよけると、動いた長さより短くなる）
TOO_CLOSE = 0.42  # 動いているときに、人の軸が機体の中心からこれより近ければ止める
LEAVE_BIN = 1.2  # 来たあと: 呼んだ人が機体からこれより離れて
LEAVE_HOME = 1.5  # 離れてと言った人が家からこれより遠ければ、よけない
LEAVE_SEC = 5.0  # 来たあと、呼んだ人が離れてこれだけたったら家へ戻る
# 人がどくのは待たない（よけた先やまわりに、いつも人がいることがある。待つあいだは受けられなかった）
ASIDE_SEC = 5.0  # よけたあと: 人がいてもいなくても、これだけたったら家へ戻る。そのあいだも、よけた所から受けに行く
AT_SEC = 20.0  # 来たあと: 呼んだ人がいても、これだけたったら家へ戻る（また呼べばよい）
TELL_SEC = 1.0  # 家への道がこれだけふさがっていたら、そこから受けることを画面に出す
WAY_BODY = 0.45  # よける道は、ほかの人の軸からこれだけ離す
SLOW_BODY = 0.38  # ゆっくり動くとき、この先の道のこれより近くに人がいれば止まる
RUN_BODY = 0.40  # 家の外から受けに行くとき、道のこれより近くに人がいれば行かない（受けに行く走りは速い）
AWAY_BOX = 1000.0  # 家の外から受けに行くのは、機体が原点からこれ以内のとき（mm。段 3 の範囲は ±1100）
STEADY_M, STEADY_N = 0.06, 2  # 通り道の物: 前の 2 枚（1/15 秒ごと）にも、同じかとなりのマス（この大きさ）に点があったものだけ。床の点は、物が無くても 1 枚だけ 6 個以上出ることが多い
SEEN_SEC = 1.0  # 見分けたことを LED に出しておく時間
LOST_SEC = 60.0  # 呼んだ人が見えなくなって、これだけたったら家へ戻る
ARRIVE = 0.03
HOME_ARRIVE = 0.02
CORRIDOR = 0.20  # 通り道の幅の半分（機体の角は中心から 0.17m）
ROBOT_R = 0.28  # 機体とゴミ箱が写る所（通り道の物から外す）
HOME_KEEP = 0.35  # 人のいない背景に写っている家の機体を、通り道の物から外す
BLOCK_PTS = 6
BLOCK_GIVEUP = 2.0  # よける途中で、通り道がこれだけ空かなければ、そこでよけたことにする（s）
STALL_SEC, STALL_M = 2.0, 0.03  # 動いているはずなのに、これだけ（s）のあいだ STALL_M（m）も進まなければ、カメラに写らない物に当たったとみる
AHEAD = 0.5  # 動いているあいだ、この先の通り道を見る
MARGIN_PX = 15  # 行き先が画面の縁からこれより内側に写ること（床とゴミ箱の縁の高さの両方）


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ================= 人を取り出す =================

BG_AGAIN = 15  # 背景より奥が、これだけ続けて見えたら、背景をそこまで下げる（1 秒ほど）


class People:
    """Depth の画から、床の上に立っている人を取り出す。geom は detect.Geom（画の大きさに合った内部パラメータで作る）。"""

    def __init__(self, geom, scale, shape, bg=None, stride=STRIDE, home=None):
        self.g, self.sc, self.s = geom, scale, stride
        H, W = shape
        e = max(1, stride // 2)  # となりの点（元の画像で 2 画素）
        vs, us = np.mgrid[e:H - e:stride, e:W - e:stride]
        self.vs, self.us = vs.ravel(), us.ravel()
        self.idx = self.vs * W + self.us
        self.nb = np.stack([self.idx - e, self.idx + e, self.idx - e * W, self.idx + e * W])
        r = max(1, round(TAIL_PX * W / 848))  # 尾を引く点を捨てるために見る、少し離れた点（画面の外は縁の点）
        self.nb_far = [np.clip(self.vs + dv, 0, H - 1) * W + np.clip(self.us + du, 0, W - 1)
                       for dv, du in ((0, -r), (0, r), (-r, 0), (r, 0), (0, -r // 2), (0, r // 2), (-r // 2, 0), (r // 2, 0))]
        self.rx = ((self.us - geom.ppx) / geom.fx).astype(np.float32)
        self.ry = ((self.vs - geom.ppy) / geom.fy).astype(np.float32)
        self.top_row = self.vs <= self.vs.min() + stride  # 画面のいちばん上の 2 行（頭が切れているか）
        # Depth の距離のずれ（catch.FixGeom の dq。床の座標に直すときだけ効かせ、背景とは元の値どうしで比べる）
        dq = getattr(geom, 'dq', None)
        self.shift = None
        if dq is not None and any(dq):
            import rim
            self.shift = rim.inv_shift(dq, self.us * (848 / W), self.vs * (480 / H)).astype(np.float32)
        self.R = geom.R.astype(np.float32)
        self.foot = geom.foot.astype(np.float32)
        self.lim = self.b = None
        self.static = np.zeros((0, 2), np.float32)  # 人のいない背景の、床から 15〜90cm の物（通り道を見る。free.py）
        self.static_h = np.zeros(0, np.float32)
        self.lev = None  # 床の高さのずれ（free.level）。通り道の物を見るときだけ引く（人の高さには使わない）
        if bg is not None:
            b = bg.ravel()[self.idx].astype(np.float32) * scale
            self.b, self.deep, self.deep_z = b, np.zeros(len(b), np.int16), np.full(len(b), np.inf, np.float32)
            self.lim = self._lim(b)
            ok = (b > 0.3) & (b < Z_MAX)
            F = self._floor(b[ok], np.nonzero(ok)[0])
            self.hold = np.zeros(len(b), bool)  # 背景の中の、家にいる機体の所。機体が出かけても、床に直さない（戻ったときに、物と見ないため）
            if home is not None:
                self.hold[ok] = ((np.hypot(F[:, 0] - home[0], F[:, 1] - home[1]) < 0.3) & (F[:, 2] > 0.03)
                                 | free.shadow(F[:, :2], F[:, 2], home, -float((geom.R @ geom.foot)[2])))
            self.lev = free.level(F)
            h = F[:, 2] - self.lev(F[:, 0], F[:, 1])
            m = (h > free.H_MIN) & (h < 0.9)
            self.static, self.static_h = F[m, :2], h[m]
        self.low = np.zeros((0, 2), np.float32)  # 最後の枚の、背景より手前で床から 6〜45cm の点（人の足と、動いた物）
        self.ms = 0.0

    @staticmethod
    def _lim(b):
        """背景 b（m）より、これだけ手前なら人や物とみる距離。"""
        return np.where(b > 0.3, b - np.maximum(NEAR_BG, NEAR_BG2 * b * b), Z_MAX).astype(np.float32)

    def _deeper(self, z):
        """床を測ったときに写っていた人や椅子がどいたら、その後ろの、奥の背景に直す。前は、どいたあとも、そこを通る人が見えなかった（2026-12-30）。
        手前には直さない（立っている人を背景にしないため）。"""
        far = ~self.hold & (z < Z_MAX) & (self.b > 0.3) & (z > self.b + np.maximum(NEAR_BG, NEAR_BG2 * self.b * self.b))
        self.deep = np.where(far, self.deep + 1, 0).astype(np.int16)
        self.deep_z = np.where(far, np.minimum(self.deep_z, z), np.inf).astype(np.float32)
        k = np.nonzero(self.deep >= BG_AGAIN)[0]
        if len(k):
            self.b[k] = self.deep_z[k]
            self.lim[k] = self._lim(self.b[k])
            self.deep[k], self.deep_z[k] = 0, np.inf

    def _floor(self, z, k):
        if self.shift is not None:
            z = 1 / np.maximum(1 / z - self.shift[k], 0.05)
        P = np.stack([self.rx[k] * z, self.ry[k] * z, z], 1)
        return (P - self.foot) @ self.R.T

    def __call__(self, frame):
        t0 = time.perf_counter()
        fr = frame.ravel()
        z = fr[self.idx].astype(np.float32) * self.sc
        ok = (z > 0.3) & (z < Z_MAX)
        if self.lim is not None:
            self._deeper(z)
            ok &= z < self.lim
        k = np.nonzero(ok)[0]
        zk = z[k]
        n_ok = np.zeros(len(k), np.int8)
        tol = EDGE0 + EDGE2 * zk * zk
        for nb in self.nb:
            n_ok += np.abs(fr[nb[k]].astype(np.float32) * self.sc - zk) < tol
        keep = n_ok >= 2
        near = np.min([np.where(q > 0, q, 65535) for q in (fr[nb[k]] for nb in self.nb_far)], axis=0) * self.sc
        keep &= zk - near < TAIL_D
        k, zk = k[keep], zk[keep]
        F = self._floor(zk, k)
        h = F[:, 2]
        q = h if self.lev is None else h - self.lev(F[:, 0], F[:, 1])
        self.low = F[(q > LOW_MIN) & (q < H_MIN), :2]
        m = (h >= H_MIN) & (h <= H_MAX)
        F, top = F[m], self.top_row[k[m]]
        out = []
        for sel in self._clusters(F):
            p = self._person(F[sel], bool(top[sel].any()))
            if p is not None:
                out.append(p)
        self.ms = 1000 * (time.perf_counter() - t0)
        return out

    @staticmethod
    def _clusters(F):
        if len(F) < MIN_PTS:
            return []
        ij = np.floor(F[:, :2] / CELL).astype(np.int64) + 2048
        key = ij[:, 0] * 4096 + ij[:, 1]
        uk, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
        cells = {int(kk): i for i, kk in enumerate(uk) if cnt[i] >= 2}
        label = np.full(len(uk), -1)
        lab = 0
        for k0, i0 in cells.items():
            if label[i0] >= 0:
                continue
            label[i0] = lab
            stack = [k0]
            while stack:
                kk = stack.pop()
                for dk in (-4097, -4096, -4095, -1, 1, 4095, 4096, 4097):
                    j = cells.get(kk + dk)
                    if j is not None and label[j] < 0:
                        label[j] = lab
                        stack.append(kk + dk)
            lab += 1
        pl = label[inv.ravel()]
        out = []
        for L in range(lab):
            sel = pl == L
            if sel.sum() >= MIN_PTS:
                out.append(sel)
        return out

    def _person(self, P, clipped):
        h = P[:, 2]
        if (h < 0.95).sum() < 15 or (h > 1.25).sum() < 15:
            return None  # 腰と胸の両方に点が無い（低い物・高い物）
        band = (h >= AXIS_BAND[0]) & (h <= AXIS_BAND[1])
        if band.sum() < 10:
            band = (h >= 0.9) & (h <= 1.2)
            if band.sum() < 10:
                return None
        c = np.median(P[band, :2], axis=0)
        tor = (h >= TORSO_BAND[0]) & (h <= TORSO_BAND[1]) & (np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) < 0.3)
        if tor.sum() < 15:
            tor = band
        c = torso_axis(P[tor, :2], c)
        top = float(np.percentile(h, 98))
        head = (h >= top - 0.22) & (np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) < 0.2)
        if head.sum() >= 10:  # 横から見ると、胴の横に下がった腕で見えている面がカメラ寄りになる。頭は腕にじゃまされにくい
            u = c / max(np.linalg.norm(c), 1e-6)
            c = c + u * (np.median(P[head, :2] @ u) + 0.87 * HEAD_R - c @ u)
        hs = top - SHOULDER_DOWN
        if clipped:
            hs = max(hs, SHOULDER_CLIPPED)
        hs = min(max(hs, SHOULDER_RANGE[0]), SHOULDER_RANGE[1])
        return dict(axis=c.astype(float), top=top, clipped=clipped, hs=hs, n=len(P), arms=arms_of(P, c, hs), P=P[(h >= ARM_H_MIN) & (h <= hs)])


def torso_axis(Q, c):
    """胴の点 Q（床の上の位置）から軸を出す。床の座標の原点はカメラの真下なので、c の向きがだいたいの光線の向き。
    光線と直角の向きは点の真ん中。光線の向きは、見えている面の真ん中から、奥行きの半分 b の 0.87 倍だけ奥（半分の楕円の面の点の真ん中）。
    b は見えている幅の半分 a から: 横から見れば a = 厚みの半分・b = 幅の半分、前から見ればその逆。あいだは線でつなぐ。"""
    u = c / max(np.linalg.norm(c), 1e-6)
    w = np.array([-u[1], u[0]])
    al, ac = Q @ u, Q @ w
    a = (np.percentile(ac, 95) - np.percentile(ac, 5)) / 2 / 0.9
    A, B = TORSO_W / 2, TORSO_D / 2
    b = A + B - min(max(a, B), A)
    return u * (np.median(al) + 0.87 * b) + w * np.median(ac)


def arms_of(P, c, hs):
    """胴の軸 c から水平に ARM_D より離れた、腕の高さの点を、向きでまとめて腕にする。腕ごとに先の位置と、軸・肩からの距離。"""
    dx, dy = P[:, 0] - c[0], P[:, 1] - c[1]
    d = np.hypot(dx, dy)
    m = (d >= ARM_D) & (P[:, 2] >= ARM_H_MIN) & (P[:, 2] <= hs + 0.45)
    if m.sum() < 4:
        return []
    az = np.arctan2(dy[m], dx[m])
    dm, Pm = d[m], P[m]
    nb = 24  # 15° ずつ
    b = ((az + math.pi) / (2 * math.pi) * nb).astype(int) % nb
    occ = np.bincount(b, minlength=nb) >= 2
    arms = []
    for g in circular_runs(occ):
        sel = np.isin(b, g)
        if sel.sum() < 4:
            continue
        dd, pp = dm[sel], Pm[sel]
        tip = pp[dd >= np.percentile(dd, 80)].mean(axis=0)
        td = float(np.hypot(tip[0] - c[0], tip[1] - c[1]))
        arms.append(dict(p=tip, d=td, az=math.atan2(tip[1] - c[1], tip[0] - c[0]), h=float(tip[2]),
                         r3=float(math.hypot(td, tip[2] - hs)), n=int(sel.sum())))
    return arms


def circular_runs(occ):
    """円に並んだ True のつながりを、番号の並びにして返す。"""
    n = len(occ)
    if occ.all():
        return [list(range(n))]
    if not occ.any():
        return []
    start = int(np.argmin(occ))  # False の所から回り始める
    runs, cur = [], []
    for i in range(1, n + 1):
        j = (start + i) % n
        if occ[j]:
            cur.append(j)
        elif cur:
            runs.append(cur)
            cur = []
    if cur:
        runs.append(cur)
    return runs


# ================= 見分ける =================

class Track:
    def __init__(self, tid, p, t):
        self.id, self.p, self.t_seen, self.t_new = tid, p, t, t
        self.state = 'idle'  # idle → point（指している）→ act（指したのをやめて動いている）→ cool
        self.hold = []  # (t, 腕) 指して止めているあいだ
        self.ready = None  # 0.5 秒止めた: 腕の先 p、胴から見た向き u と横 w、胴からの長さ L
        self.t_act = 0.0
        self.last = None  # act のあいだの最後の (腕, ずれ)
        self.t_cool = 0.0
        self.t_free = None
        self.miss = 0
        self.votes = {}
        self.side = 0  # 離れて の 1 回目の横の向き
        self.t_come = None  # 来て の 1 回目の時刻
        self.front, self.n_side, self.t_near = [], 0, -9.0  # すぐ前の 離れて: (時刻, 前へ出した手の横の位置)、横へ出た回数、最後に見分けた時刻


class Gestures:
    """人の列（People の出力）を前の点とつなぎ、人ごとに「来て」「離れて」を見分ける。"""

    def __init__(self, log=None):
        self.tracks = []
        self.n = 0
        self.log = log  # 見分けの途中（replay でしきい値を決めるため）。list なら足していく

    def update(self, t, people, bin_xy):
        """戻り値: 見分けたもの dict(kind='come'|'away', id, t, axis) の list。"""
        used = set()
        for tr in sorted(self.tracks, key=lambda x: x.t_seen, reverse=True):
            best, bd = None, MATCH
            for i, p in enumerate(people):
                if i in used:
                    continue
                dd = float(np.hypot(*(p['axis'] - tr.p['axis'])))
                if dd < bd:
                    best, bd = i, dd
            if best is not None:
                used.add(best)
                tr.p, tr.t_seen = people[best], t
        for i, p in enumerate(people):
            if i not in used:
                self.n += 1
                self.tracks.append(Track(self.n, p, t))
        self.tracks = [tr for tr in self.tracks if t - tr.t_seen <= TRACK_LOST]
        out = []
        for tr in self.tracks:
            if tr.t_seen == t:
                k = self._step(tr, t, bin_xy)
                if k:  # 同じ動きを、すぐ前の見分け方でもう一度数えない
                    tr.front, tr.n_side, tr.t_near = [], 0, t
                else:
                    k = self._near(tr, t, bin_xy)
                if k:
                    out.append(dict(kind=k, id=tr.id, t=t, axis=tr.p['axis'].copy(), d=float(np.hypot(*(np.asarray(bin_xy, float) - tr.p['axis'])))))
        return out

    def _near(self, tr, t, bin_xy):
        """すぐ前の 離れて: ゴミ箱の向きへ出していた手が、伸びたまま体の横まで動いたか。2 回続けて見えたら決める。"""
        if bin_xy is None:
            return None
        c = tr.p['axis']
        v = np.asarray(bin_xy, float) - c
        D = float(np.hypot(*v))
        if D >= AT_AWAY:
            tr.front, tr.n_side = [], 0
            return None
        u = v / max(D, 1e-6)
        w = np.array([-u[1], u[0]])
        Q = tr.p['P'][:, :2] - c
        y = (Q @ w)[(Q @ u >= NEAR_FRONT[0]) & (np.abs(Q @ w) <= NEAR_FRONT[1])]
        hit = None
        if len(tr.front) >= NEAR_FRONT_N and t - tr.front[-1][0] <= NEAR_SEC and t - tr.t_near > NEAR_COOL:
            y0 = float(np.median([f[1] for f in tr.front[-8:]]))
            for a in tr.p['arms']:
                q = a['p'][:2] - c
                x1, y1 = float(q @ u), float(q @ w)
                if (a['n'] >= MIN_ARM_N and a['h'] <= tr.p['hs'] + 0.05 and a['d'] >= NEAR_D and x1 >= -0.25 and abs(y1) >= NEAR_LAT
                        and abs(y1 - y0) >= NEAR_MOVE and y1 * (y1 - y0) > 0):
                    hit = dict(d=a['d'], lat=y1, lat0=y0, D=D)
        tr.front = [f for f in tr.front if t - f[0] <= 1.6]
        if len(y) >= MIN_ARM_N and hit is None:
            tr.front.append((t, float(np.median(y))))
        tr.n_side = tr.n_side + 1 if hit else 0
        if tr.n_side < 2:
            return None
        tr.front, tr.n_side, tr.t_near = [], 0, t
        self._note(tr, t, 'near_away', **hit)
        tr.state, tr.t_cool, tr.t_free = 'cool', t, None
        tr.ready, tr.hold, tr.last = None, [], None
        return 'away'

    def _note(self, tr, t, what, **kw):
        if self.log is not None:
            self.log.append(dict(t=t, id=tr.id, what=what, **kw))

    def _pointing(self, tr, bin_xy):
        if bin_xy is None:
            return None
        c, hs = tr.p['axis'], tr.p['hs']
        if float(np.hypot(bin_xy[0] - c[0], bin_xy[1] - c[1])) < NEAR_BIN:
            return None
        baz = math.atan2(bin_xy[1] - c[1], bin_xy[0] - c[0])
        bel = math.atan2(BIN_AIM_H - hs, max(float(np.hypot(bin_xy[0] - c[0], bin_xy[1] - c[1])), 0.1))
        near = float(np.hypot(bin_xy[0] - c[0], bin_xy[1] - c[1])) < EXT_NEAR
        ext = max(ARM_D, min(EXT_D, EXT_K * ARM_NOM * math.cos(bel))) if near else EXT_D
        best = None
        for a in tr.p['arms']:
            e = abs(wrap(a['az'] - baz))
            el = math.atan2(a['h'] - hs, max(a['d'] - 0.10, 0.10))  # 肩は軸の上・頭から 25cm 下とみた、腕の先の上下の向き
            if (a['d'] >= ext and REACH3[0] <= a['r3'] <= REACH3[1] and e <= POINT_TOL
                    and POINT_EL[0] <= el - bel <= POINT_EL[1] and (best is None or e < best[0])):
                best = (e, a)
        return None if best is None else best[1]

    def _ref(self, tr, t, n0):
        """止めている腕の先の真ん中と、胴から見た向き・長さ。"""
        P = np.array([a['p'] for _, a in tr.hold[-8:]])
        p = np.median(P, axis=0)
        v = p[:2] - tr.p['axis']
        L = float(np.linalg.norm(v))
        u = v / max(L, 1e-6)
        return dict(p=p, u=u, w=np.array([-u[1], u[0]]), L=L, t0=n0, held=t - n0, up=max(tr.p['hs'] - float(p[2]), 0.0) / max(L, 0.1))

    def _ready(self, tr, t):
        P = np.array([a['p'] for tt, a in tr.hold if tt >= t - HOLD_SEC - 1e-6])
        e = np.linalg.norm(P - np.median(P, axis=0), axis=1)
        if np.mean(e <= STILL) < 0.75 or e[-1] > STILL_ONE:
            return None
        r = self._ref(tr, t, tr.hold[0][0])
        self._note(tr, t, 'ready', L=r['L'], h=float(r['p'][2]), held=r['held'])
        return r

    def _arm_now(self, tr, r):
        """act のあいだの同じ腕: 胴の軸から見た向きが近く、腕の先が飛んでいない（下ろしたあとのひじなどに乗り移らない）、点が MIN_ARM_N 以上。"""
        prev = tr.last[0] if tr.last else tr.hold[-1][1]
        best = None
        for a in tr.p['arms']:
            if a['n'] < MIN_ARM_N or abs(wrap(a['az'] - prev['az'])) > TRACK_AZ or prev['d'] - a['d'] > JUMP_IN:
                continue
            j = float(np.linalg.norm(a['p'] - prev['p']))
            if j <= JUMP and (best is None or j < best[0]):
                best = (j, a)
        return None if best is None else best[1]

    def _step(self, tr, t, bin_xy):
        pt = self._pointing(tr, bin_xy)
        if tr.state == 'cool':
            if pt is None:
                tr.t_free = tr.t_free if tr.t_free is not None else t
                if t - tr.t_free >= COOL_SEC and t - tr.t_cool >= COOL_MIN:
                    tr.state = 'idle'
            else:
                tr.t_free = None
            return None
        if tr.state == 'idle':
            if pt is not None:
                tr.state, tr.hold, tr.ready, tr.miss = 'point', [(t, pt)], None, 0
            return None
        if tr.state == 'point':
            if tr.ready is None:  # 止めるのを待つ。腕が欠けたのは 2 回まで待つ
                if pt is None:
                    tr.miss += 1
                    if tr.miss > HOLD_MISS:
                        tr.state = 'idle'
                    return None
                tr.miss = 0
                tr.hold = [h for h in tr.hold if t - h[0] <= HOLD_SEC + 0.1] + [(t, pt)]
                if t - tr.hold[0][0] >= HOLD_SEC - 1e-6:
                    tr.ready = self._ready(tr, t)
                return None
            if pt is not None and np.linalg.norm(pt['p'] - tr.ready['p']) <= STILL_ONE:
                tr.hold = tr.hold[-20:] + [(t, pt)]
                tr.ready = self._ref(tr, t, tr.ready['t0'])  # 指し続けているあいだは、少しずつずれる腕の先について行く
                return None
            tr.state, tr.t_act, tr.last, tr.miss = 'act', t, None, 0
            tr.votes, tr.side, tr.t_come = dict(come=0, away=0, lower=0, up=0), 0, None
        # act: 指していた所からの腕の先のずれで見分ける
        r, vt = tr.ready, tr.votes
        near = float(np.hypot(*(np.asarray(bin_xy, float) - tr.p['axis']))) < AT_AWAY  # 大きく払うのは、近くだけ 離れて とみる（家で待つ機体へは、もっと近くだけ。Drive）。離れた所では何もしない
        arm = self._arm_now(tr, r)

        def rising(m):
            return m['dh'] >= PULL_UP * r['up'] * m['inw'] - PULL_UP0

        if arm is not None:
            tr.miss = 0
            q = arm['p'] - r['p']
            m = dict(inw=-float(q[:2] @ r['u']), lat=float(q[:2] @ r['w']), dh=float(q[2]))
            if np.linalg.norm(q) <= STILL_ONE and not (vt['come'] or vt['away']):  # また止めた（揺れただけ）
                tr.state = 'point'
                return None
            tr.last = (arm, m)
            side = 1 if m['lat'] > 0 else -1
            if (abs(m['lat']) >= SWEEP_D and SWEEP_H[0] <= m['dh'] <= SWEEP_H[1] and m['inw'] >= SWEEP_IN and tr.side in (0, side)
                    and arm['d'] >= r['L'] * (SWEEP_L2 if vt['away'] else SWEEP_L)):
                vt['away'] += 1
                tr.side = side
                if vt['away'] >= 2:
                    return self._done(tr, t, 'away' if near else None, why='sweep', **m)
            elif arm['h'] > tr.p['hs']:  # 肩より上（顔へ上げた、投げた）
                vt['up'] += 1
            elif m['dh'] <= -LOWER_H:
                vt['lower'] += 1
            elif m['inw'] >= PULL_D and abs(m['lat']) <= PULL_LAT * m['inw'] and rising(m):
                vt['come'] += 1
                tr.t_come = tr.t_come if tr.t_come is not None else t
        else:
            tr.miss += 1  # 腕が見えない（胸元へ寄せて体に重なった、下ろした、体に隠れた、欠けた）
        if vt['come'] and not vt['away'] and (vt['come'] >= 2 or t - tr.t_come >= PULL_SEC):
            return self._done(tr, t, 'come', **tr.last[1])
        if not vt['come'] and (vt['lower'] >= 2 or vt['up'] >= 2):
            return self._done(tr, t, None, **tr.last[1])
        if tr.miss >= 2 and (tr.last is not None or tr.miss >= 5):  # それまでで決める
            m = tr.last[1] if tr.last else {}
            k = None
            if vt['away']:
                k = 'away' if near else None
            elif m and not vt['up'] and ((m['inw'] >= GONE_D and abs(m['lat']) <= PULL_LAT * m['inw'] and rising(m))
                                         or (m['inw'] >= 0.02 and abs(m['lat']) <= 0.10 and m['dh'] >= GONE_H)):
                k = 'come'
            return self._done(tr, t, k, why='gone', **m)
        if t - tr.t_act > ACT_SEC:
            return self._done(tr, t, None, why='slow')
        return None

    def _done(self, tr, t, kind, **kw):
        r = tr.ready or {}
        self._note(tr, t, kind or 'none', held=r.get('held'), L0=r.get('L'), votes=dict(tr.votes), **kw)
        tr.state, tr.t_cool, tr.t_free = 'cool', t, None
        tr.ready, tr.hold, tr.last = None, [], None
        return kind


# ================= 機体の行き先 =================

class Drive:
    """ジェスチャーで機体の行き先を決める。状態:
    off（家で待つ。缶を受けるのはここだけ）→ come（人の前へ）→ at（人の前で待つ）→ back（家へ戻る）→ off
    off → aside_go（家での離れて: 人から遠ざかる向きへ）→ aside（よけた所で 5 秒）→ back → off
    人がどくのは待たない（2026-12-30）。aside と back のあいだは、ゴミが飛んできたら、いまの所から受けに行く（open・way。catch.py の do_run）。
    家への道がふさがっていれば、そこで受けながら、空いたら戻る。
    動くのは段 4（0.3m/s）だけ。目標は 1 秒に 15 回、人の位置から決め直す。"""

    def __init__(self, link, cal, geom, intr, people, ui, ev, reach=REACH_COME, aside=REACH_ASIDE, stop=COME_STOP):
        from proto import GESTURE_LEVEL, K_GOTO
        assert GESTURE_LEVEL == LEVEL
        self.K_GOTO = K_GOTO
        self.link, self.cal, self.g, self.intr, self.pp, self.ui, self.ev = link, cal, geom, intr, people, ui, ev
        self.reach, self.aside, self.stop = reach, aside, stop
        self.home = cal.home  # 床の上の決まった点。座標合わせを直すと（spot.py）、オドメトリでの位置が変わる
        self.static = people.static[~free.shadow(people.static, people.static_h, self.home, -float((geom.R @ geom.foot)[2]))]  # 壁や家具
        self.walls = self.static[np.hypot(self.static[:, 0] - self.home[0], self.static[:, 1] - self.home[1]) > HOME_KEEP]  # 家の機体が写った点を除いた物
        self.state = 'off'
        self.who = None  # 呼んだ人（Track の id）と最後に見えた所・時刻
        self.who_p = None
        self.who_t = 0.0
        self.t_far = None
        self.target = None  # 床の座標
        self.t_block = 0.0
        self.t_block0 = None  # 止まり始めた時刻
        self.prog = None  # 進んでいるかを見る (状態, 所, 時刻)
        self.n_done = 0
        self.seen = (-9.0, None)  # 最後に見分けた身ぶり（time.monotonic、種類）。目で見る LED のため
        self.told = False  # 家へ戻れずに止まっていることを、画面に出したか
        self.t_in = 0.0  # 今の状態になった時刻
        self.t = 0.0
        self.people = []  # いま見えている人の軸
        self.hist = deque(maxlen=STEADY_N)  # 前の枚の背の低い点
        self.low = np.zeros((0, 2), np.float32)  # いまの枚の背の低い点のうち、前の枚にもあったもの

    @property
    def active(self):
        return self.state != 'off'

    @property
    def standing(self):
        """家の外で止まって、受けられる形で待っているか（よけた所。家への道がふさがっているとき）。"""
        return self.open and (self.state == 'aside' or self.t_block0 is not None)

    @property
    def open(self):
        """家の外にいるが、ゴミが飛んできたら受けに行ってよいか。人の前（ゴミを手で入れる）と、よけている途中では行かない。"""
        st = self.link.st
        return self.state in ('aside', 'back') and st is not None and max(abs(st.x), abs(st.y)) < AWAY_BOX

    def way(self, want, first=True):
        """家の外にいる機体が、いまの所から want（床の座標）へ受けに行くとき、行ってよい所。壁や物があればその手前。走り出すとき（first）に、人や足が道にあれば None（行かない）。"""
        rb = self.robot()
        want = np.asarray(want, float)
        d = want - rb
        L = float(np.linalg.norm(d))
        if L < 0.03:
            return want
        if first and (self.body_near(rb, want, RUN_BODY) or self.blocked(rb, want, ahead=0.6, live_only=True) >= BLOCK_PTS):
            return None
        return rb + d * min(1.0, free.along(self.walls, rb, d / L, keep=0.0) / L)

    def body_near(self, a, b, gap, skip=None):
        """a から b への道の、gap より近くに人（胴の軸）がいるか。a のそばの人は、近づく向きのときだけ数える。"""
        a, b = np.asarray(a, float), np.asarray(b, float)
        v = b - a
        L = float(np.linalg.norm(v))
        for c in self.people:
            if skip is not None and np.linalg.norm(c - skip) < 0.05:
                continue
            s = 0.0 if L < 1e-6 else float((c - a) @ v) / L
            if s <= 0.0:
                continue
            if np.linalg.norm(c - (a + v / L * min(s, L))) < gap:
                return True
        return False

    def steady(self):
        """いまの枚の背の低い点を、前の STEADY_N 枚にも近くに点があったものだけにする（床のちらつきを、物とみない）。"""
        P, k = self.pp.low, None
        for Q in self.hist:
            q = np.add.outer(self._cells(Q), (-4097, -4096, -4095, -1, 0, 1, 4095, 4096, 4097)).ravel()
            m = np.isin(self._cells(P), q)
            k = m if k is None else k & m
        self.low = P[k] if len(self.hist) == STEADY_N else P[:0]
        self.hist.append(P)

    @staticmethod
    def _cells(P):
        ij = np.floor(P / STEADY_M).astype(np.int64) + 2048
        return ij[:, 0] * 4096 + ij[:, 1]

    def led(self):
        """目で見る LED: 動いているあいだと、見分けてから SEEN_SEC（動かなかったときも、見分けたことは伝える）。None なら出す色が無い。"""
        if time.monotonic() - self.seen[0] <= SEEN_SEC:
            return LED_COME if self.seen[1] == 'come' else LED_AWAY
        return None if self.state == 'off' else LED_COME if self.state in ('come', 'at') else LED_AWAY

    def robot(self):
        st = self.link.st
        return None if st is None else self.cal.to_floor((st.x, st.y))

    def reset(self):
        """機体が止めたとき（do_run が家へ戻すので、こちらは off に戻すだけ）。"""
        if self.state != 'off':
            self.ev('g_state', state='off', why='robot_stop')
        self.state, self.who, self.target, self.t_block0 = 'off', None, None, None

    # ---- 行き先の確かめ ----
    def in_view(self, p):
        for hgt in (0.0, 0.37):
            P = self.g.R.T @ np.array([p[0], p[1], hgt]) + self.g.foot
            if P[2] <= 0.3:
                return False
            u = self.g.fx * P[0] / P[2] + self.g.ppx
            v = self.g.fy * P[1] / P[2] + self.g.ppy
            if not (MARGIN_PX <= u <= self.intr['width'] - MARGIN_PX and MARGIN_PX <= v <= self.intr['height'] - MARGIN_PX):
                return False
        return True

    def clip(self, a, b, reach):
        """a から b へ向かう線のうち、家から reach 以内でカメラに写る所の、いちばん先。"""
        a, b = np.asarray(a, float), np.asarray(b, float)
        L = float(np.linalg.norm(b - a))
        n = max(1, int(L / 0.05))
        best = a
        for i in range(1, n + 1):
            p = a + (b - a) * (i / n)
            if np.linalg.norm(p - self.home) > reach + 1e-6 or not self.in_view(p):
                break
            best = p
        return best

    def blocked(self, a, b, ahead=None, live_only=False):
        """a から b への通り道（幅 ±CORRIDOR）にある物の点の数。人のいない背景の物と、今の枚の背の低い物（人の足など）。"""
        a, b = np.asarray(a, float), np.asarray(b, float)
        v = b - a
        L = float(np.linalg.norm(v))
        if L < 0.02:
            return 0
        u = v / L
        lim = L if ahead is None else min(L, ahead)
        n = 0
        sets = [self.low] if live_only else [self.static, self.low]
        for S in sets:
            if len(S) == 0:
                continue
            w = S - a
            s = w @ u
            perp = np.abs(w[:, 0] * u[1] - w[:, 1] * u[0])
            m = (s > 0) & (s < lim) & (perp < CORRIDOR)
            m &= np.hypot(S[:, 0] - a[0], S[:, 1] - a[1]) > ROBOT_R
            if S is self.static:
                m &= np.hypot(S[:, 0] - self.home[0], S[:, 1] - self.home[1]) > HOME_KEEP
            q = int(m.sum())
            n += q if S is not self.static or q >= free.PTS else 0  # 背景は揺れるので、少しの点では物とみない
        return n

    def near_path(self, rb):
        """通り道の物とみた点のうち、機体から 0.7m 以内のもの（止まったわけを、あとで記録から見るため）。"""
        return np.hypot(self.low[:, 0] - rb[0], self.low[:, 1] - rb[1]) < 0.7

    # ---- 動かす ----
    def send(self, p):
        self.target = np.asarray(p, float)
        o = self.cal.to_odo(self.target)
        self.link.set_target(self.K_GOTO, o[0], o[1], LEVEL)

    def hold_here(self, rb, keep=False):
        """今の所で止まる。keep=True なら行き先は覚えておく（通り道が空いたら続きへ進む）。
        2026-12-28 の床では、よける途中で止まったときに行き先を今の所で上書きして、10cm でやめてしまった。"""
        st = self.link.st
        if st is not None:
            if not keep:
                self.target = rb
            self.link.set_target(self.K_GOTO, st.x, st.y, LEVEL)

    def go_home(self, why):
        self.set_state('back', why)
        self.target, self.t_block0, self.prog, self.told = self.home, None, None, False
        self.ui.do('wait', '機体が家へ戻る', why)  # 動き出すのは step が道を見てから

    def set_state(self, s, why=''):
        if s != self.state:
            self.ev('g_state', state=s, why=why)
            self.state, self.t_in = s, self.t

    def plan_come(self, person_p, rb, quiet=False):
        c = person_p['axis']
        v = c - rb
        dist = float(np.linalg.norm(v))
        if dist <= self.stop + 0.08:
            return None
        want = c - v / dist * self.stop
        tgt = self.clip(rb, want, self.reach)
        if np.linalg.norm(tgt - rb) < 0.10:
            if not quiet:
                self.ui.result('来て: 動ける範囲の外なので行かない（家から '
                               f'{self.reach:.1f}m まで、カメラに写る所だけ）', warn=True)
            return None
        nb = self.blocked(rb, tgt)
        if nb >= BLOCK_PTS:
            if not quiet:
                self.ui.result(f'来て: 通り道に物がある（{nb} 点）ので行かない', warn=True)
            return None
        return tgt

    def plan_aside(self, person_p):
        """よける所。ほかの人のいる所へは、よけない。"""
        c = person_p['axis']
        v = self.home - c
        dist = float(np.linalg.norm(v))
        if dist >= LEAVE_HOME:
            self.ui.result(f'離れて: その人はもう家から {dist:.1f}m 離れているので動かない')
            return None
        u, best, gain = v / max(dist, 1e-6), None, 0.0
        for deg in ASIDE_TURN:  # 壁や物があれば、その手前まで。人からいちばん離れられる向きへ
            c1, s1 = math.cos(math.radians(deg)), math.sin(math.radians(deg))
            w = np.array([c1 * u[0] - s1 * u[1], s1 * u[0] + c1 * u[1]])
            L = min(self.aside, free.along(self.static, self.home, w), free.along(self.low, self.home, w, pts=free.PTS_LIVE, span=9.0))
            tgt = self.clip(self.home, self.home + w * L, self.aside)
            if self.body_near(self.home, tgt, WAY_BODY, skip=c):
                continue
            g = float(np.linalg.norm(tgt - c)) - dist
            if g > gain + 0.05:
                best, gain = tgt, g
        if gain < ASIDE_MIN:
            self.ui.result('離れて: まわりに壁や物があって、よける所が無いので動かない', warn=True)
            return None
        return best

    def step(self, t, tracks, events, idle):
        """1 秒に 15 回。tracks: Gestures の人。events: 見分けたもの。idle: 缶を受ける側が家で待っている（缶を追っていない）。"""
        rb = self.robot()
        if rb is None:
            return
        self.t = t
        self.people = [np.asarray(tr.p['axis'], float) for tr in tracks]
        if self.state != 'off' or events:
            self.steady()
        else:
            self.hist.append(self.pp.low)  # 家で待つあいだは、覚えておくだけ（缶を探す流れを遅らせない）
        armed = self.link.armed()
        by_id = {tr.id: tr for tr in tracks}
        for e in events:
            if e['kind'] == 'away' and self.state != 'at' and e['d'] >= NEAR_AWAY:  # 家で待つ機体へは、すぐ前の人だけ（受けるのを休ませない）
                continue
            self.ev('gesture', kind=e['kind'], id=e['id'], axis=e['axis'], state=self.state,
                    bin=rb, dist=float(np.linalg.norm(e['axis'] - rb)))
            self.seen = (time.monotonic(), e['kind'])
            name = '来て' if e['kind'] == 'come' else '離れて'
            if not armed:
                self.ui.result(f'{name} を見分けたが、機体が始めていない（BOOT を短く押してから）')
                continue
            if self.state in ('come', 'aside_go', 'back') and e['kind'] == 'away':
                continue
            if self.state == 'off' and not idle:
                self.ui.result(f'{name} を見分けたが、缶を受けているあいだなので動かない')
                continue
            tr = by_id.get(e['id'])
            if tr is None:
                continue
            self.n_done += 1
            if e['kind'] == 'come':
                d = float(np.linalg.norm(tr.p['axis'] - rb))
                if d <= self.stop + 0.08:  # もう機体の前にいる
                    self.ui.result(f'来て を見分けた。もう機体の近く（{d:.1f}m）なので動かない')
                    if self.state != 'off':
                        self.who, self.who_p, self.who_t, self.t_far = tr.id, tr.p['axis'], t, None
                        self.hold_here(rb)
                        self.set_state('at', 'near')
                    continue
                tgt = self.plan_come(tr.p, rb)
                if tgt is None:
                    continue
                self.who, self.who_p, self.who_t, self.t_far = tr.id, tr.p['axis'], t, None
                self.ui.result(f'来て を見分けた（機体から {np.linalg.norm(tr.p["axis"] - rb):.1f}m の人）。ゆっくり（0.3m/s）向かう')
                self.ui.do('wait', '機体が人の前へ向かう', '着いたら止まる。手を大きく横へ払うと家へ戻る')
                self.set_state('come', 'gesture')
                self.send(tgt)
            else:  # away
                if self.state in ('at', 'aside'):
                    self.ui.result('離れて を見分けた。家へ戻る')
                    self.go_home('離れて')
                elif self.state == 'off':
                    tgt = self.plan_aside(tr.p)
                    if tgt is None:
                        continue
                    self.t_block0 = self.prog = None
                    self.who, self.who_p, self.who_t, self.t_far = tr.id, tr.p['axis'], t, None
                    self.ui.result(f'離れて を見分けた（家から {np.linalg.norm(tr.p["axis"] - self.home):.1f}m の人）。'
                                   f'{np.linalg.norm(tgt - self.home):.1f}m よける')
                    self.ui.do('wait', '機体がよける', f'よけた所でも受ける。{ASIDE_SEC:.0f} 秒たったら家へ戻る')
                    self.set_state('aside_go', 'gesture')
                    self.send(tgt)
        if self.state == 'off':
            return
        # 呼んだ人を追う（見失ったら、最後に見えた所の近くの人を同じ人とみる）
        who = by_id.get(self.who)
        if who is None and self.who_p is not None:
            near = [tr for tr in tracks if np.linalg.norm(tr.p['axis'] - self.who_p) < 0.6]
            if near:
                who = min(near, key=lambda tr: np.linalg.norm(tr.p['axis'] - self.who_p))
                self.who = who.id
        if who is not None:
            self.who_p, self.who_t = who.p['axis'], t
        # 動いているあいだ: 人が近い・通り道に物があれば止める
        if self.state in ('come', 'aside_go', 'back'):
            if self.state == 'come':
                close = any(np.linalg.norm(c - rb) < TOO_CLOSE for c in self.people)
            else:  # この先の道に人がいるときだけ止まる。横や後ろの人からは、近くても止まらずに離れる（2026-12-30、横 40cm の人の前で止まったままになった）
                v = self.target - rb
                L = float(np.linalg.norm(v))
                close = self.body_near(rb, rb + v * min(1.0, AHEAD / max(L, 1e-6)), SLOW_BODY)
            ahead = self.blocked(rb, self.target, ahead=AHEAD, live_only=True) if self.target is not None else 0
            if close or ahead >= BLOCK_PTS:
                self.prog = None
                why = '人が機体に近い' if close else f'通り道に物（{ahead} 点）'
                self.hold_here(rb, keep=self.state != 'come')
                if self.t_block0 is None:
                    self.t_block0 = t
                    self.ev('g_block', state=self.state, why=why, rb=rb, target=self.target, pts=self.low[self.near_path(rb)][:40])
                if self.state == 'come':
                    self.set_state('at', why)
                    self.ui.do('act', 'ゴミを入れる', f'止まった（{why}）。手を大きく横へ払うと家へ戻る')
                elif t - self.t_block > 2.0:
                    self.ui.result(f'止まった: {why}' + ('。ここから受ける' if self.state == 'back' else ''))
                self.t_block = t
                if self.state == 'back' and not self.told and t - self.t_block0 > TELL_SEC:
                    self.told = True
                    self.ui.do('act', '投げてよい', f'家への道をあけなくてよい（{why}）。ここから受ける。道が空いたら、家へ戻る')
                if self.state == 'aside_go' and t - self.t_block0 > BLOCK_GIVEUP:  # 空かないので、よけるのはここまで（離れたら家へ戻る）
                    self.hold_here(rb)
                    self.t_block0 = None
                    self.set_state('aside', 'blocked')
                return
            self.t_block0 = None if t - self.t_block >= 1.0 else self.t_block0
            if self.state != 'come' and t - self.t_block < 1.0:
                return  # よけた人がいなくなって 1 秒待ってから進む
            if self.state != 'come' and self.target is not None:
                self.send(self.target)
                if self.told:
                    self.told = False
                    self.ui.do('wait', '機体が家へ戻る', '道が空いた')
            if self.prog is None or self.prog[0] != self.state or np.linalg.norm(rb - self.prog[1]) > STALL_M:
                self.prog = (self.state, rb, t)
            elif t - self.prog[2] > STALL_SEC and self.target is not None and np.linalg.norm(self.target - rb) > 0.05:
                # 前は、着くまで「来て」のままで、「離れて」を受け付けなかった（2026-12-30、模擬の狭い部屋）
                self.prog = (self.state, rb, t)
                if self.state == 'back':
                    self.ui.result('家へ戻る途中で進めない。機体の前の物をどける', warn=True)
                else:
                    self.hold_here(rb)
                    if self.state == 'come':
                        self.ui.do('act', 'ゴミを入れる', '何かに当たって進めないので、ここで止まった。手を大きく横へ払うと家へ戻る')
                    self.set_state('at' if self.state == 'come' else 'aside', 'stuck')
                    return
        if self.state == 'come':
            if who is not None:
                if float(np.linalg.norm(who.p['axis'] - rb)) <= self.stop + COME_NEAR:
                    self.hold_here(rb)
                    self.set_state('at', 'arrived')
                    self.ui.do('act', 'ゴミを入れる', '手を大きく横へ払うと家へ戻る。人が離れて 5 秒たっても戻る')
                    return
                tgt = self.plan_come(who.p, rb, quiet=True)
                if tgt is not None:
                    self.send(tgt)
            elif t - self.who_t > 1.0:
                self.hold_here(rb)
                self.set_state('at', 'lost')
                self.ui.do('act', 'ゴミを入れる', '呼んだ人が見えなくなったので、ここで止まった')
                return
            if self.target is not None and np.linalg.norm(rb - self.target) < ARRIVE:
                self.set_state('at', 'arrived')
                self.ui.do('act', 'ゴミを入れる', '手を大きく横へ払うと家へ戻る。人が離れて 5 秒たっても戻る')
        elif self.state == 'aside_go':
            if np.linalg.norm(rb - self.target) < ARRIVE:
                self.set_state('aside', 'arrived')
                self.ui.do('act', '投げてよい', f'よけた所から受ける。{ASIDE_SEC:.0f} 秒たったら家へ戻る')
        elif self.state == 'back':
            if np.linalg.norm(rb - self.home) < HOME_ARRIVE:
                self.set_state('off', 'home')
                self.who = None
                self.ui.do('act', '投げる', '家に戻った。ジェスチャー: 来て')
        if self.state == 'aside' and t - self.t_in >= ASIDE_SEC:
            return self.go_home(f'{ASIDE_SEC:.0f} 秒たった')
        if self.state == 'at':
            if t - self.t_in >= AT_SEC:
                return self.go_home(f'{AT_SEC:.0f} 秒たった')
            if t - self.who_t > LOST_SEC:
                return self.go_home(f'呼んだ人が {LOST_SEC:.0f} 秒見えない')
            if self.who_p is not None:  # 見えなくなっても、最後に見えた所が遠ければ数え続ける（カメラの外へ歩いて行った）
                if np.linalg.norm(self.who_p - rb) > LEAVE_BIN:
                    self.t_far = self.t_far if self.t_far is not None else t
                    if t - self.t_far >= LEAVE_SEC:
                        return self.go_home('その人が離れた')
                else:
                    self.t_far = None


class Watch:
    """catch.py の run から使う: 1 秒に 15 回、人を取り出して見分け、Drive に渡す。"""

    def __init__(self, link, cal, geom, intr, scale, shape, bg, ui, ev, a):
        self.pp = People(geom, scale, shape, bg, STRIDE, cal.home)
        self.gs = Gestures()
        self.drv = Drive(link, cal, geom, intr, self.pp, ui, ev, reach=a.g_reach, aside=a.g_aside, stop=a.g_stop)
        self.ev = ev
        self.t_last = -1.0
        self.ms = deque(maxlen=900)
        self.n_people = 0

    def step(self, t, frame, idle):
        if t - self.t_last < 1 / 15 - 0.004:
            return
        self.t_last = t
        t0 = time.perf_counter()
        people = self.pp(frame)
        evs = self.gs.update(t, people, self.drv.robot())
        self.drv.step(t, self.gs.tracks, evs, idle)
        self.ms.append(1000 * (time.perf_counter() - t0))
        if len(people) != self.n_people:
            self.n_people = len(people)
            self.ev('people', n=len(people), axes=[p['axis'] for p in people])

    def summary(self):
        if not self.ms:
            return 'ジェスチャー: 見ていない'
        m = np.array(self.ms)
        return f'ジェスチャー: 1 回の処理 中央 {np.median(m):.1f}ms・最大 {m.max():.1f}ms（{len(m)} 回）'

    def close(self):
        pass


def _watch_worker(conn, shm_name, shape, geom, scale, bg, home):
    """WatchProc の別のプロセス: 共有の画を受けるたびに、人を取り出して見分け、結果を返す。"""
    from multiprocessing import shared_memory
    shm = shared_memory.SharedMemory(name=shm_name)
    try:
        frame = np.ndarray(shape, np.uint16, buffer=shm.buf)
        pp = People(geom, scale, shape, bg, STRIDE, home)
        gs = Gestures()
        conn.send('ready')
        while True:
            msg = conn.recv()
            if msg is None:
                break
            t, bin_xy = msg
            t0 = time.perf_counter()
            people = pp(frame)
            evs = gs.update(t, people, bin_xy)
            tracks = [(tr.id, tr.p['axis']) for tr in gs.tracks]
            conn.send((t, evs, tracks, pp.low, [p['axis'] for p in people], 1000 * (time.perf_counter() - t0)))
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        del frame
        shm.close()


class _TrackView:
    """別のプロセスから返った人（Drive が使う id と胴の軸だけ）。"""

    def __init__(self, tid, axis):
        self.id, self.p = tid, {'axis': np.asarray(axis)}


class WatchProc(Watch):
    """Watch と同じ受け口で、人を取り出して見分けるのを別のプロセス（Pi の別のコア）でする。缶を追う流れ（1 枚 10ms ほど）を遅らせない。
    画は共有メモリに写して知らせ、結果が返るまで次は送らない（遅れたら間引く）。Drive（機体の行き先）はこちらのプロセスで、結果が返るたびに回す。"""

    def __init__(self, link, cal, geom, intr, scale, shape, bg, ui, ev, a):
        from multiprocessing import get_context, shared_memory
        self.pp = People(geom, scale, shape, bg, STRIDE)  # 通り道を見る static と low だけ使う（low は返った結果で置き換える）
        self.gs = None
        self.drv = Drive(link, cal, geom, intr, self.pp, ui, ev, reach=a.g_reach, aside=a.g_aside, stop=a.g_stop)
        self.ev = ev
        self.t_last = -1.0
        self.ms = deque(maxlen=900)
        self.n_people = 0
        self.tracks = []
        self.busy = False
        self.n_skip = 0
        H, W = shape
        self.shm = shared_memory.SharedMemory(create=True, size=H * W * 2)
        self.buf = np.ndarray((H, W), np.uint16, buffer=self.shm.buf)
        ctx = get_context('spawn')  # Pi でも開発PC でも同じ形（fork だと親のスレッドとカメラを持ち込む）
        self.conn, child = ctx.Pipe()
        self.proc = ctx.Process(target=_watch_worker, args=(child, self.shm.name, (H, W), geom, scale, bg, cal.home), daemon=True)
        self.proc.start()
        if not self.conn.poll(60.0) or self.conn.recv() != 'ready':
            raise RuntimeError('ジェスチャーのプロセスが始まらない')

    def step(self, t, frame, idle):
        while self.conn.poll():
            t_r, evs, tracks, low, axes, ms = self.conn.recv()
            self.busy = False
            self.pp.low = low
            self.tracks = [_TrackView(i, ax) for i, ax in tracks]
            self.ms.append(ms)
            self.drv.step(t_r, self.tracks, evs, idle)
            if len(axes) != self.n_people:
                self.n_people = len(axes)
                self.ev('people', n=len(axes), axes=axes)
        if t - self.t_last < 1 / 15 - 0.004:
            return
        if self.busy:
            self.n_skip += 1  # 前の 1 枚がまだ終わっていない
            return
        self.t_last = t
        np.copyto(self.buf, frame)
        self.conn.send((t, self.drv.robot()))
        self.busy = True

    def summary(self):
        return super().summary() + f'（別のプロセス。前が終わらず見送った {self.n_skip} 回）'

    def close(self):
        try:
            self.conn.send(None)
            self.proc.join(3.0)
        except (OSError, EOFError):
            pass
        if self.proc.is_alive():
            self.proc.terminate()
        del self.buf
        self.shm.close()
        self.shm.unlink()


def load_bg(floor_path):
    """floor.json と同じ所の floor-bg.npy（床を測ったときの、人のいない背景）。無ければ None。"""
    p = Path(floor_path)
    b = p.with_name(p.stem + '-bg.npy')
    return np.load(b) if b.exists() else None


def deepen(bg, depths, geom, scale, home):
    """床を測ったときの背景 bg を、座標合わせで撮った Depth（同じ単位の画の並び）で直す: 2 枚以上でもっと奥が見えた所は、その奥にする
    （床を測ったときに人や椅子が写っていても、どいていれば消える）。家 home の機体の所は直さない。戻り値: (新しい背景, 直した画素の割合)。"""
    pp = People(geom, scale, bg.shape, bg, 1, home)
    z = np.sort(np.asarray(depths), axis=0)[-2].ravel()[pp.idx]
    m = ~pp.hold & (pp.b > 0.3) & (z * scale < Z_MAX) & (z * scale > pp.b + np.maximum(NEAR_BG, NEAR_BG2 * pp.b * pp.b))
    out = bg.copy()
    out.ravel()[pp.idx[m]] = z[m]
    return out, float(m.mean())


def bg_path(floor_path):
    p = Path(floor_path)
    return p.with_name(p.stem + '-bg.npy')


# ================= 試しの記録（Pi）と、記録に流す（開発PC） =================

NEAR_SEG = ('shoo', 'away', 'drop', 'near_other')  # 呼ばれて目の前にいるつもりの区切り（離れて を見る）。ほかは家で待っているつもり


def rec_plan():
    """（区切りの名前, ページの大きな字, くわしく, 秒）。away・come は見分けてほしい、ほかは見分けてはいけない。
    人は画面を読みに戻るので、動きは区切りから 2〜6 秒遅れる。採点は、画を見て書いた実際の動き（--truth）で行う（2026-12-30 の記録で分かった）。"""
    S = 'ゴミ箱の上に手を出してから、腕を伸ばしたまま横へ大きく 1 回払う'
    out = [('move', 'ゴミ箱の前に立つ', 'ゴミ箱のほうを向き、手を伸ばせばゴミを入れられる所（つま先からゴミ箱まで 20cm ほど）に立つ', 9)]
    for i, arm in enumerate(['', '', '（反対の手で）']):
        out.append(('away', f'大きく払う（{i + 1}/3）{arm}', S, 8))
    for i in range(3):
        out.append(('drop', f'ゴミを入れるふり（{i + 1}/3）', 'ゴミ箱の上へ手を出して、ゴミを落とすふりをして、手を戻す（反応してはいけない動き）', 8))
    out.append(('near_other', 'その場で待つ', 'ゴミ箱の前に立ったまま、腕を組む、頭をかく、スマホを見る、を好きに（反応してはいけない動き）', 12))
    out.append(('move', 'いつも投げる所に立つ', 'ゴミ箱のほうを向いて、いつも投げる所に立つ', 9))
    for i in range(2):
        out.append(('come', f'来て（{i + 1}/2）', 'ゴミ箱を指して 0.5 秒止め、その手を胸元へ引き寄せる。終わったら腕を下ろす', 8))
    for i in range(2):
        out.append(('throw', f'投げるふり（{i + 1}/2）', '何も持たずに、いつもどおり投げる動きをする（反応してはいけない動き）', 8))
    return out


def cmd_rec(a):
    import catch  # 状態のページとカメラを借りる
    out = Path(os.path.expanduser(a.out)) / time.strftime('g%m%d-%H%M%S')
    out.mkdir(parents=True, exist_ok=True)
    free = shutil.disk_usage(out).free / 1e9
    plan = rec_plan()
    total = sum(p[3] for p in plan)
    need = 424 * 240 * 2 * 30 * (total + 15) / 1e9
    print(f'記録: {out}（空き {free:.1f}GB、要る見込み {need:.1f}GB）', flush=True)
    if free < need + 1.0:
        raise SystemExit('空きが足りない')
    catch.start_ui(a, ['背景', '記録'])
    cam = catch.open_cam(a)
    try:
        catch.ui_step(0)
        for k in range(a.wait, 0, -1):
            catch.ui_do('wait', 'カメラの後ろへ行く', f'あと {k} 秒で、人のいない背景と床を 5 秒取る（ゴミ箱と機体は置いたまま）')
            time.sleep(1.0)
        catch.ui_do('wait', 'カメラの後ろで待つ', '背景と床を 5 秒取っている')
        st = catch.grab(cam, 5.0, step=3)
        bg = np.median(st, axis=0).astype(np.uint16)
        z = bg * cam.scale
        n, d, _ = catch.fit_floor(z, cam.intr, np.random.default_rng(0))
        catch.ui_result('床: ' + catch.floor_desc(n, d))
        np.save(out / 'bg.npy', bg[::2, ::2])
        intr = dict(cam.intr)
        intr2 = dict(width=intr['width'] // 2, height=intr['height'] // 2, fx=intr['fx'] / 2, fy=intr['fy'] / 2,
                     ppx=intr['ppx'] / 2, ppy=intr['ppy'] / 2)
        catch.ui_step(1)
        f = open(out / 'depth.u16', 'wb')
        ts, segs = [], []
        t_rec0 = None
        k = 0
        for name, text, detail, sec in plan:
            catch.ui_do('act', text, detail)
            t_end = time.monotonic() + sec
            t_seg0 = None
            left_said = None
            while time.monotonic() < t_end:
                fr = cam.get(1.0)
                if fr is None:
                    continue
                k += 1
                if k % 2:
                    continue  # 30fps
                if t_rec0 is None:
                    t_rec0 = fr[1]
                t_rel = fr[1] - t_rec0
                if t_seg0 is None:
                    t_seg0 = t_rel
                f.write(np.ascontiguousarray(fr[2][::2, ::2]).tobytes())
                ts.append(t_rel)
                left = int(math.ceil(t_end - time.monotonic()))
                if left != left_said:
                    catch.ui_detail(f'{detail}（あと {left} 秒）')
                    left_said = left
            segs.append(dict(label=name, text=text, t0=t_seg0, t1=ts[-1] if ts else None))
            print(f'{text}: {t_seg0:.1f}〜{ts[-1]:.1f} 秒', flush=True)
        f.close()
        meta = dict(kind='gesture', created=time.strftime('%Y-%m-%dT%H:%M:%S'), shape=[intr2['height'], intr2['width']],
                    intr=intr2, scale=cam.scale, floor=dict(n=list(map(float, n)), d=float(d)), t=ts, segments=segs,
                    lost=getattr(cam, 'lost', 0), skipped=getattr(cam, 'skipped', 0))
        (out / 'meta.json').write_text(json.dumps(meta, ensure_ascii=False), encoding='utf-8')
        catch.end_ui('記録を終えた', f'{len(ts)} 枚')
        print(f'書いた: {out}（{len(ts)} 枚、落とした枚 {getattr(cam, "lost", 0)}）', flush=True)
    finally:
        cam.stop()
    return 0


def import_detect():
    import detect
    return detect


def cmd_replay(a):
    global AT_AWAY
    if a.wide:
        AT_AWAY = a.wide
    detect = import_detect()
    rec = Path(a.rec)
    meta = json.loads((rec / 'meta.json').read_text(encoding='utf-8'))
    H, W = meta['shape']
    frames = np.memmap(rec / 'depth.u16', dtype=np.uint16, mode='r').reshape(-1, H, W)
    ts = np.array(meta['t'])
    truth = json.loads(Path(a.truth).read_text(encoding='utf-8')) if a.truth else None
    fl = truth['floor'] if truth else meta['floor']
    geom = detect.Geom(fl['n'], fl['d'], meta['intr'])
    geom.dq = fl.get('dq')
    if a.calib:
        import rim
        bin_xy = rim.Calib.load(a.calib).home
    elif truth:
        bin_xy = np.array(truth['bin'])
    else:
        bin_xy = np.array([float(x) for x in a.bin.split(',')])
    bg = np.load(rec / 'bg.npy')
    pp = People(geom, meta['scale'], (H, W), bg, stride=STRIDE // 2)
    log = []
    gs = Gestures(log)
    evs, ms, n_people = [], [], []
    t_last = -1.0
    for i in range(len(ts)):
        t = float(ts[i])
        if t - t_last < 1 / 15 - 0.004:
            continue
        t_last = t
        t0 = time.perf_counter()
        people = pp(frames[i])
        e = gs.update(t, people, bin_xy)
        ms.append(1000 * (time.perf_counter() - t0))
        n_people.append(len(people))
        evs += e
    print(f'{rec.name}: {len(ts)} 枚、見たのは {len(ms)} 回（1 回 中央 {np.median(ms):.1f}ms・最大 {max(ms):.1f}ms）。'
          f'ゴミ箱 ({bin_xy[0]:+.2f}, {bin_xy[1]:.2f})')
    if a.out:
        Path(a.out).write_text(json.dumps(dict(events=evs, log=log), default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o),
                                          ensure_ascii=False), encoding='utf-8')
    if truth:
        left, n_ok = list(evs), 0
        for x in truth['events']:
            got = [e for e in left if x['t0'] - 0.1 <= e['t'] <= x['t1']]
            left = [e for e in left if e not in got]
            ok = [e['kind'] for e in got] == ([] if x['kind'] == 'away' and not a.wide else [x['kind']])  # 記録の 離れて は、どれも 1.2m より遠い所で大きく払った（いまは何もしないのが正しい）
            n_ok += ok
            print(f"{'○' if ok else '×'} {x['t0']:6.1f}s {x['kind']:4s} {x['name']}  見分けた {[(round(e['t'], 1), e['kind']) for e in got] or '-'}")
        if 'quiet' in truth:  # 目の前にいるつもりの記録: 反応してはいけない所だけを数える（歩く・振り向く・しっしっ には、反応してもよい）
            for x in truth['quiet']:
                got = [e for e in left if x['t0'] <= e['t'] <= x['t1']]
                print(f"{'×' if got else '○'} {x['t0']:6.1f}〜{x['t1']:.1f}s {x['name']}  反応 {[(round(e['t'], 1), e['kind']) for e in got] or '-'}")
            left = [e for e in left if any(x['t0'] <= e['t'] <= x['t1'] for x in truth['quiet'])]
        print(f"実際の動き: {n_ok} / {len(truth['events'])}、余計な反応 {len(left)} {[(round(e['t'], 1), e['kind']) for e in left] or ''}")
        return 0
    rows, pick = [], lambda e, near: e['kind'] == 'away' if near else e['kind'] == 'come' or e['d'] < NEAR_AWAY  # 目の前の区切りでは 離れて だけを見る
    for s in meta['segments']:
        if s['t0'] is None:
            continue
        t0, t1 = s['t0'], s['t1'] + 0.5  # 区切りの終わりぎわの動きは次の区切りの初めまで見る
        near = s['label'] in NEAR_SEG
        got = [e['kind'] for e in evs if t0 <= e['t'] < t1 and pick(e, near)]
        notes = [x for x in log if t0 <= x['t'] < t1 and x['what'] != 'ready']
        want = s['label'] if s['label'] in ('come', 'away') else None
        free = s['label'] == 'away_hidden'  # 体の陰へ払った。どちらでもよい（数えない）
        ok = True if free else bool(got) if want and near else (got == [want]) if want else not got  # 目の前では、どちらの見分け方でも、1 回でも出れば家へ戻る
        rows.append((s, got, ok))
        det = '; '.join(f"{x['what']}" + ''.join(f" {k}={v:.2f}" for k, v in x.items()
                                                  if k in ('held', 'L0', 'h0', 'dang', 'dL', 'dh') and v is not None)
                        for x in notes)
        print(f"{'・' if free else '○' if ok else '×'} {s['text']:<16} {s['t0']:6.1f}〜{s['t1']:6.1f}s  見分けた {got or '-'}"
              f"  人 {max(n_people[int(s['t0'] * 15):int(s['t1'] * 15) + 1] or [0])}  {det}")
    for lab in ('come', 'away'):
        r = [x for x in rows if x[0]['label'] == lab]
        print(f'{lab}: {sum(x[2] for x in r)} / {len(r)}')
    r = [x for x in rows if x[0]['label'] not in ('come', 'away', 'away_hidden', 'move', 'shoo', 'far_shoo')]  # shoo は 2026-12-30 の記録だけ（しっしっ。今は見分けない）
    print(f'まちがって反応した区切り: {sum(not x[2] for x in r)} / {len(r)}')
    r = [x for x in rows if x[0]['label'] == 'away_hidden']
    if r:
        print(f"体の陰へ払った: 離れて と見分けた {sum(x[1] == ['away'] for x in r)} / {len(r)}（数えない）")
    return 0


def main(argv):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('rec')
    r.add_argument('--out', default='~/trashbox/grec')
    r.add_argument('--wait', type=int, default=8, help='背景を取る前に数える秒（そのあいだにカメラの後ろへ）')
    r.add_argument('--exposure', type=int, default=2000)
    r.add_argument('--fake-cam')
    r.add_argument('--fake-person', help='開発PC で試すとき: gsim.py の筋書き（rec が台本どおりの人）')
    r.add_argument('--ui-port', type=int, default=8081)
    p = sub.add_parser('replay')
    p.add_argument('rec')
    p.add_argument('--calib')
    p.add_argument('--bin', default='-0.689,1.826')
    p.add_argument('--truth', help='実際の動きの一覧（JSON）で採点する')
    p.add_argument('--wide', type=float, help='離れて を見る近さ（m）を変えて、離れた所で大きく払った記録も見分けるかを見る（2026-12-28 の記録は 1.6）')
    p.add_argument('--out')
    a = ap.parse_args(argv)
    return {'rec': cmd_rec, 'replay': cmd_replay}[a.cmd](a)


if __name__ == '__main__':
    import signal
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))  # pkill で止めても finally でカメラを閉じる（閉じないと次に開けないことがある、2026-12-28）
    sys.exit(main(sys.argv[1:]))
