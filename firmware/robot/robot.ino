// 機体のファーム。Pi から ESP-NOW で届く目標へ走る「自動」と、DualSense で手で走らせる「デバッグ」がある。
//   起動から 15 秒、DualSense を待つ。つながれば「デバッグ」（DualSense で手で走らせる）、
//   つながらなければ「自動」（Pi の指令で走る）。切り替えは電源の入れ直しだけ（DualSense が切れても自動に移らない）。
// ボード: esp32_bluepad32 の ESP32 Dev Module（Flash Size 4MB、Partition Scheme は Default のまま）
// シリアルモニタ: 115200 bps、行末は「改行」
//
// 自動:
//   - 道: Pi → USB → relay（予備の ESP32）→ ESP-NOW（ch 1）→ この ESP32。指令は 1 秒に 60 回届き、1 回ごとに様子を送り返す。
//   - 動き出すのは、中継役の BOOT ボタンを短く押したとき（Pi が指令の「始める」の番号を 1 つ進める）。それまでと、止めたあとは動かない。
//     指令が 0.25 秒途切れたら、「始める」「原点」の番号は次に届いた値を覚え直す（Pi を起動し直したときに取り違えない）。
//   - 指令の目標（オドメトリの座標。自動に入ったときの位置が原点、そのときの前が +Y。mm）へ、オドメトリで走る。向きは原点のときのまま保つ。
//     速さと加速は指令の段（0〜4）で選ぶ（LEVELS）。目標は、原点から ±AREA_MM の四角の中に丸める。機体がその外へ AREA_OUT_MM 出たら止める。
//     範囲は段ごと: 段 0〜2 は ±800mm（±1000mm の外で止める）。受けに行く段 3 は ±1100mm（±1300mm）。段 4 はジェスチャー用で、
//     速さは段 0 と同じ 0.3m/s、人の前まで行くので ±1400mm（±1600mm）。
//     走り方（2026-12-28 に作り直した。開発PC の試し ../drive_sim/run.sh）: 輪が滑らない割合（段ごとの grip）でだけ速さを変え、床で動くのに要る強さ（KS）を
//     先に出す。輪が指令に遅れたら指令のほうを待たせる。滑ると、本当の位置とオドメトリがずれて、戻る場所も受ける場所もずれるため。
//     速さの変え方は、走る向きごとに、どの輪も空回りしない所まで（accFor。2026-12-29）。
//   - 止める仕組み: 指令が 0.25 秒届かない、Pi の「止める」、範囲の外（この 3 つはブレーキで止める）。
//     ロック保護、向きの見張り、電池切れ、12V が無い、シリアルの s（この 5 つはすぐ惰性）。
//     止めたら「始める」が解け、中継役の BOOT ボタンを押し直すまで動かない。
//   - エンコーダの 2 本の信号（黄・緑）のうち 1 本が変わらなくなっても、残りの 1 本で数え続ける（oneline.h。2026-12-28、輪2 で何度も起きた）。
//     どちらが、いつ、どんなときに途切れたかを、Flash の記録（one0〜2）と様子に残す。
//   - 自動のあいだは、Bluetooth の探すのも、つなぎを待つ窓（page scan・inquiry scan）も止める（ESP-NOW の遅れを減らす。DualSense もつながらない）。
//   - L1 のデッドマンは無い。急いで止めるときは、Pi から中継役の USB を抜く（0.25 秒で止まる）か、SW1 を切る。
// デバッグ: 手で走らせる。ESP-NOW の指令には様子を返すだけで、走らない。
//
// 青い LED（GPIO2）: 起動の 15 秒はゆっくり点滅 / デバッグは点いたまま / 自動で Pi の指令が届いていないときは 2 秒に 1 回短く /
//                    届いていて始めるのを待っているときは 1 秒に 1 回短く /
//                    自動で動けるとき（始めたあと）は速く点滅 / 止める仕組みで止めたあとは 1 秒に 2 回短く
//
// DualSense（デバッグ）: L1 = デッドマン、左スティック = 動く、右スティックの左右 = 回る、十字キーの上下 = 上限（250/450/650/900 mm/s）、
//   □ = オドメトリを 0、△ = 位置を記録（どちらも止まっているときだけ）
// シリアルから送る文字: s 止める / w DualSense の値を 1 秒読まない / r count とオドメトリを 0 に（止まっているとき）/
//   d 記録 / e 記録を消す（2 回）/ h 説明 / x 輪2 の緑が切れたまね（USB だけ）
//
// モータにつながる GPIO（19・23・21・25・22・26）を動かす。GPIO27（LED のテープ）には触らない（R17 で L のまま）。

#include <Bluepad32.h>
#include <FS.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <driver/pcnt.h>
#include <esp_now.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>
#include <btstack_run_loop.h>
#include <gap.h>

#include "led.h"
#include "oneline.h"

// Bluepad32 の中の「新しいつなぎを受けるか」（値を読むだけ）
extern "C" bool uni_bt_enable_new_connections_is_enabled(void);

// ======== 測って直す値 ========

const bool YELLOW_IS_A[3] = {true, true, true};
const float WHEEL_DEG[3] = {330.0f, 90.0f, 210.0f};  // 輪0 右手前、輪1 奥、輪2 左手前
const float ROBOT_R_MM = 115.0f;
const float WHEEL_D_MM = 56.0f;
const float COUNTS_PER_REV = 836.0f;
const float ODO_SCALE = 1.074f;  // 巻尺で測った距離 ÷ オドメトリ（3 回の平均）

// ---- 電池 ----
const float VBAT_K = 5.472f;
const float VBAT_B = -0.090f;
const float VBAT_ON_V = 8.0f;
const float START_V = 11.1f;
const float WARN_V = 10.5f;
const float CUT_V = 10.0f;
const uint32_t LV_HOLD_MS = 2000;
const uint32_t LV_AFTER_MS = 3000;
const uint32_t V_ON_MS = 1000;
const float V_TAU_MS = 500.0f;
const uint32_t V_SAMPLE_MS = 10;
const float PWM_REF_V = 12.0f;
const uint32_t WARN_REPEAT_MS = 30000;

// ---- 操作（デバッグ） ----
const int STICK_DEADZONE = 40;
const float DRIVE_MMPS[4] = {250.0f, 450.0f, 650.0f, 900.0f};
const uint8_t PRESET_LEDS[4] = {1, 2, 3, 4};  // Bluepad32 は値を 5 で割った余りで点け方を選ぶ
const float ROT_SCALE = 0.5f;
const float SNAP_DEG = 10.0f;

// ---- 止める仕組み ----
const uint32_t WATCHDOG_MS = 250;   // DualSense の値・Pi の指令が、これより長く届かなければ止める（同じ判定）
const uint32_t MUTE_MS = 1000;
const uint32_t STOP_WAIT_MS = 500;
const int32_t STOP_CPS = 20;
const int LOCK_DUTY = 200;
const int32_t LOCK_CPS = 20;
const uint32_t LOCK_MS = 1000;
// 自動のロック保護は、惰性で休んでから自分で再開する（1 回の引っかかりで、始め直すまで止まってしまわないように）。続けて LOCK_RETRY 回
// 再開しても回らなければ、前と同じく BOOT で始め直すまで止まる。再開から LOCK_CLEAR_MS のあいだ無事なら、数え直す
const uint32_t LOCK_REST_MS = 1000;
const int LOCK_RETRY = 3;
const uint32_t LOCK_CLEAR_MS = 10000;
const int32_t REVERSE_CPS = 100;
const uint32_t REVERSE_MS = 300;
const int32_t SPLIT_EDGES = 12;
const int32_t SPLIT_SPAN = 2;
const int32_t SPLIT_TURN = 8;     // 前の 0.1 秒に count がこれだけ進んでいた（回っていた。MIN_CPS で 10）輪は、1 回で当てる
const int SPLIT_RUNS = 5;         // 止まっていた輪は、回りだしの震えを取り違えないように、続けて 5 回（0.5 秒）で当てる
// 1 本が変わらないまま続いたら、ロック保護と同じに休んでから再開する。続くあいだは速さも位置も分からず、見込みの強さで回り続ける
// （2026-12-28、輪2 が投げていないのに約 24 秒回り続けた。ほかの途切れは 0.3 秒以内だった）。0.1 秒ごとに、当たれば +1、外れれば −1
const int SPLIT_STOP_RUNS = 6;
const int SPLIT_LOG_MAX = 20;
const int ONE_LOG_MAX = 60;       // 1 本で数えた回の記録（起動ごと）
const uint32_t ONE_SHOW_MS = 100; // 短い途切れも Pi に届くように、様子の印をこれだけ残す
const uint32_t GAP_LOG_MS = 100;  // DualSense の値・Pi の指令がこれより長く届かなかったら、届いたときに記録に残す
const int GAP_LOG_MAX = 40;

// ---- 速さの制御 ----
const uint32_t CTL_MS = 10;
const int SPD_N = 2;
const float ACCEL_MMPS2 = 900.0f;
const float DECEL_MMPS2 = 1800.0f;
const float STOP_MMPS2 = 3000.0f;    // デバッグで L1 を離したとき・自動で止めにいくときに下げる割合
const uint32_t STOP_HOLD_MS = 1500;
const float BREAK_RATE = 1000.0f;
const float MIN_CPS = 100.0f;
// 輪に出す強さ（千分率）= 動かすのに要る分 KS + 速さの分 KV + 加速の分 KA + 誤差の分（KP・KI）。足りて余る（減速する）ときは、ブレーキの強さに直す。
// 値は、床の記録に制御のコードごと合わせたモデルで決めた（2026-12-29 に、画に写った本当の位置と全力の走りで合わせ直した）
const float KS = 360.0f;       // 床で動き続けるのに要る強さ（うち KC は、惰性にしても減速する分）
const float KC = 80.0f;
const float KV = 0.100f;       // 千分率 ÷ (count/s)
const float KA = 0.016f;       // 千分率 ÷ (count/s²)
const float KP = 0.27f;
const float KI = 0.9f;
const float INTEG_MAX = 400.0f;
const float PLUG_CPS = 600.0f;   // 反対へ転がっている輪に逆向きに出してよいのは、これより遅いときだけ（約 0.14m/s、逆起電力 約 1V）。
                                 // ブレーキは遅いほど効かず、止まるのを 0.2 秒待っていた。電流が動き出しの電流を超えないように、強さも絞る
const float FREE_CPS = 7000.0f;  // 12V で無負荷のときの速さ

// ---- 起動・自動（2026-12-23 足した） ----
const uint32_t BOOT_WAIT_MS = 15000;  // 起動からこれだけ DualSense を待つ
const uint8_t CH = 1;                 // relay と同じ
const uint8_t PROTO = 1;              // 指令と様子の形の版（Pi の proto.py と同じ）
const size_t CMD_LEN = 32;            // 'C' 'T' 版 種類 旗 始める 段 原点 | 番号 u32 | Pi の時刻 u32 | 目標 x f32 | 目標 y f32 | 到達まで ms i16 | KPOS u8 | 予備 5
const size_t STA_LEN = 52;            // 下の sendStatus
// 自動の速さ・加速の段（Pi が選ぶ。上限は LEVEL_LIMIT）。03 で測った前の加速 約 4m/s²・最高速 約 1.6m/s、横は約 3.4m/s²・1.3m/s の見積もり
struct Level {
  float vmax;  // mm/s（機体の中心の速さ）
  float acc;   // mm/s²（速くするとき。止めにいくときは DEC_GAIN 倍まで）
  float dec;   // mm/s²（止まれる速さの計算に使う減速。grip より大きいと、止まりきれずに行き過ぎる）
  float grip;  // 1 つの輪の周速を変えてよい割合（mm/s²）
};
// 段 3 は、投げた物を受けに行く段。2026-12-29 に、倒れる見積もり（約 5.2m/s²）の 8 割の 4.2m/s² まで上げた。速さはモータの限り
// （前へ約 1.6m/s、横へ約 1.3m/s）。画に写った本当の位置で見ると、この床は 1 つの輪あたり 3m/s² 分の力まで滑らずにつかめる（前の見積もりは半分で、低すぎた）。
// 段 2 は、滑りやすい床で Pi が下げる先（catch.py の slipped）。床をつかむ力が家の半分でも滑りにくい。
// 段 4 はジェスチャー（段 0 と同じ速さ）
// 段 3 の grip は、2026-12-29 に accFor（向きごとの限界）に替えたので、効かない大きさにしてある。
const Level LEVELS[5] = {{300, 600, 600, 1700}, {600, 1500, 1500, 1700}, {1500, 2400, 2000, 2000}, {1600, 4200, 3000, 9000}, {300, 600, 600, 1700}};
const int LEVEL_LIMIT = 4;           // ファームで許す段の上限（それより上を頼まれたら段 4 = ゆっくりにする）
const float LAG_MAX = 200.0f;        // 指令が輪の実測よりこれ以上（mm/s）先へ行かないように、指令を待たせる（動き出した瞬間に強く出て滑らないように）
const float T_LAG = 0.02f;           // 輪が指令に遅れる分（s）
const float ALPHA_MAX = 30.0f;       // 向きを直す速さの変え方（rad/s²）
const float DEC_GAIN = 1.3f;         // 止めにいくとき（目標に近づいて速さを下げる）は、加速の 1.3 倍まで下げてよい（追いつけずに行き過ぎないように）
const float ACC_TOP = 4200.0f;       // ただし、速さを変える割合はどの向きにもこれまで（倒れる見積もりの 8 割）
// 向きごとの加速の限界（accFor）: 走り出すと、重さは後ろの輪へ移り、前の輪が軽くなって空回りする。空回りした輪は数えないまま機体を回す（2026-12-29 の床で、
// 1 回に 10〜18°。外れた 7 投のうち 3 投）。重心の高さと位置は、床の 17 投の回り方に走りのモデルを合わせて決めた。前（+Y）へ 3.7、左前へ 2.2、
// 左の手前（輪2 の向き）へ 4.2 m/s² ほどになる。Pi の proto.py の acc_for と同じ式・同じ値にする
const float TR_MU = 0.60f;           // 輪が床をつかむ力 ÷ 掛かる重さ（床の記録では 0.6〜0.8。そのいちばん小さい値）
const float TR_H = 77.0f;            // 重心の高さ（mm）
const float TR_CX = 16.0f, TR_CY = 0.0f;  // 重心の、輪の真ん中からのずれ（mm。右・前）
const float DEC_SAFE = 0.9f;         // 止まれる速さの計算に使う減速は、向きごとの限界のこの割合まで（行き過ぎて、壁の手前で止まれないことが無いように）
const float KPOS = 6.0f;             // 目標の近く: 速さ = KPOS × 残りの距離（1/s）。指令の KPOS が 0 でなければ、そちらを使う（上限 KPOS_MAX）
const float KPOS_MAX = 15.0f;
const float POS_DEAD_MM = 5.0f;      // 目標からこれ以内なら止まる
const float K_TH = 4.8f;             // 向きを保つ: 回る速さ = K_TH × 向きのずれ（1/s）
const float OMEGA_MAX = 2.5f;        // 向きを直すときの回る速さの上限（rad/s）
const float U_MAX = 1600.0f;         // 輪の周速の上限（mm/s）。超える輪があれば 3 輪を同じ比率で縮める
// 目標は原点から ±AREA_MM の四角に丸め、機体が ±AREA_OUT_MM の外へ出たら止める。段ごと（今の指令の段）。
// 段 3: Pi が受けに行くのは家から 0.95m まで（catch.py の --reach・PASS_BOX。家は原点から 10cm ほど動く）。壁や物の手前で止めるのは Pi。
// 段 4: ジェスチャーで人の前まで行く（Pi は家から 1.3m まで）。0.3m/s なら見張りで止まるまで 10cm ほど
const float AREA_MM[5] = {800.0f, 800.0f, 800.0f, 1100.0f, 1400.0f};
const float AREA_OUT_MM[5] = {1000.0f, 1000.0f, 1000.0f, 1300.0f, 1600.0f};

// ---- ピン ----
const int VBAT_PIN = 32;
const int LED_PIN = 2;

// ---- PWM・エンコーダ ----
const uint32_t PWM_FREQ = 20000;
const uint8_t PWM_BITS = 10;
const uint32_t PWM_MAX = (1 << PWM_BITS) - 1;
const int16_t LIMIT = 30000;

// ---- 記録 ----
const char* LOG_PATH = "/robot.csv";
const size_t FS_MARGIN = 32768;

// ======== 輪 ========

struct Wheel {
  int in1Pin, in2Pin, chIn1, chIn2, yellowPin, greenPin;
  pcnt_unit_t unit;
  int16_t lastRaw;
  int32_t total, lastTotal, cps, odoLast;
  int dir, out;
  bool braking;
  uint32_t lastNonZero, lockSince, reverseSince;
  int16_t edgeLastRaw;
  int32_t winCount, winEdges;
  bool split, edgeChecked;
  int32_t winMin, winMax;
  int badRuns, deadRuns;
};
const pcnt_unit_t EDGE_UNIT[3] = {PCNT_UNIT_3, PCNT_UNIT_4, PCNT_UNIT_5};  // 2 本の変わり目の合計
// 黄だけの変わり目。PCNT は 8 つしか無いので、途切れたことのある輪0・輪2 だけ（輪1 は、足の値を見て決める）
const int A_UNIT[3] = {PCNT_UNIT_6, -1, PCNT_UNIT_7};
OneLine one[3];           // 1 本で数える（oneline.h）
int16_t aLastRaw[3] = {0, 0, 0};
int32_t rawAcc[3] = {0, 0, 0};   // 前に oneStep に渡してからの count（2 本で数えた分）
int32_t edgeAcc[3] = {0, 0, 0};  // 0.1 秒の表示・見張りのための変わり目
uint8_t pinSeen[3] = {0, 0, 0};  // この 1 回のあいだに見た足の値（bit0 黄 H、bit1 黄 L、bit2 緑 H、bit3 緑 L）
uint32_t oneShowUntil[3] = {0, 0, 0};
uint8_t lastLine = 0;            // 最後に途切れた線（0 まだ無い・分からない、1 黄、2 緑、3 両方が変わっていた）
int oneLogged = 0;
uint32_t lastOne = 0;
int splitLogged = 0;
int gapLogged = 0;
int dutyAtData[3] = {0, 0, 0};
uint32_t loopMaxSinceData = 0;
bool mutedSinceData = false;
bool simCut = false;

Wheel wheels[3] = {
    {19, 23, 0, 1, 4, 13, PCNT_UNIT_0, 0, 0, 0, 0, 0, +1, 0, false, 0, 0, 0, 0, 0, 0, false, false, 0, 0, 0, 0},   // 輪0: U1・M0
    {21, 25, 2, 3, 14, 16, PCNT_UNIT_1, 0, 0, 0, 0, 0, +1, 0, false, 0, 0, 0, 0, 0, 0, false, false, 0, 0, 0, 0},  // 輪1: U2・M1
    {22, 26, 4, 5, 17, 18, PCNT_UNIT_2, 0, 0, 0, 0, 0, +1, 0, false, 0, 0, 0, 0, 0, 0, false, false, 0, 0, 0, 0},  // 輪2: U3・M2
};

struct SpeedCtl {
  float tgt, integ, meas;
  float last, acc;  // 前の回の tgt と、tgt の変わる割合（count/s²）
  float boost;      // 止まっている輪を動かすために足している強さ
  int lastS;
  float hold, integWin;
  int32_t hist[SPD_N + 1];
  uint32_t histT[SPD_N + 1];
};
SpeedCtl spd[3];
int histI = 0;
uint32_t lastCtl = 0;
uint32_t stopHoldUntil = 0;

float SN[3], CS[3];
float MINV[3][3];
float mmPerCount = 0;

// ======== DualSense ========

ControllerPtr pad = nullptr;
bool haveData = false;
uint32_t lastData = 0;
uint32_t muteUntil = 0;
bool muting = false;
float sx = 0, sy = 0, rot = 0;
bool l1 = false;
uint16_t lastBtn = 0xffff;
uint8_t lastDpad = 0xff;
uint32_t gapThisWindow = 0;
uint32_t maxGap = 0;
uint32_t lastColor = 0xffffffff;
int rumbleLeft = 0;
uint32_t rumbleNext = 0;
bool rumbleIsStrong = false;

// ======== 状態 ========

enum Mode { MODE_BOOT = 0, MODE_DEBUG = 1, MODE_AUTO = 2 };
Mode mode = MODE_BOOT;
uint32_t bootStart = 0;
int presetIdx = 0;   // デバッグの上限
bool ready = false;  // デバッグ: スティックを中央に戻したか

// 止めた理由（Pi に返す番号）
enum StopId : uint8_t {
  ST_NONE = 0, ST_WATCHDOG_PI = 1, ST_PI_STOP = 2, ST_AREA = 3, ST_LOCK = 4, ST_REVERSE = 5, ST_CUT = 6,
  ST_SERIAL = 7, ST_NO12V = 8, ST_WATCHDOG_DS = 9, ST_DISCONNECT = 10, ST_SIGNAL = 11
};
uint8_t lastStop = ST_NONE;
bool lockRest = false;      // 自動: ロック保護で休んでいる（始めたまま）
uint32_t lockRestAt = 0;    // 休み始めた時刻。再開したあとは、再開した時刻
int lockTries = 0;          // 続けて再開した回数
uint32_t lastStopMs = 0;

// 電池
enum Pwr { PWR_NO12V, PWR_LOW, PWR_OK };
Pwr pwr = PWR_NO12V;
float vInst = 0, vFilt = 0;
bool vInit = false;
uint32_t lastVSample = 0;
bool warned = false, cut = false;
uint32_t onSince = 0, startOkSince = 0, warnSince = 0, cutSince = 0, lastWarnRumble = 0, lastOutputMs = 0;
float pwmScale = 1.0f;

// オドメトリ
struct Pose {
  float x, y, th, path;  // 右 mm、前 mm、回った角度 rad（左回りが +）、道のりの長さ mm
};
Pose odo = {0, 0, 0, 0};
float vMinDrive = 99.0f;
int32_t odoBase[3] = {0, 0, 0};

// ======== ESP-NOW と自動 ========

struct Cmd {
  int64_t tRx;  // 受けた瞬間（ESP32 の時計、µs）
  uint8_t kind, flags, arm, level, odoSeq;
  uint32_t seq, piMs;
  float x, y;
  int16_t tArrive;
  uint8_t kpos;  // 0 ならファームの KPOS
  uint8_t led;   // 目で見る LED の番号（led.h）
};
const uint8_t K_HOLD = 0;  // 止まって待つ（速さ 0 へ下げて、止まったら惰性）
const uint8_t K_GOTO = 1;  // 目標へ走る
const uint8_t F_STOP = 0x01;  // Pi の「止める」（始めたのを解く）

QueueHandle_t cmdQ;
volatile bool haveRelay = false, relayPending = false;
uint8_t relay[6], pendingMac[6];
volatile uint32_t rxCount = 0, sendFail = 0;
uint16_t bootId = 0;

Cmd cur;                    // 最後に受けた指令
bool haveCmd = false;
bool ledOk = false;         // 目で見る LED（J10）に送れる
uint32_t lastCmdMs = 0;     // 最後に指令を受けた時刻（millis）
bool cmdFresh = false;
bool armed = false;         // 始めた（動いてよい）
bool armInit = false;       // 「始める」の番号の初めの値を覚えたか
uint8_t lastArm = 0;
uint8_t odoSeqSeen = 0;
bool odoSeqInit = false;
uint8_t curLevel = 0;
float tgtX = 0, tgtY = 0;   // 丸めたあとの目標
bool tgtClamped = false;
float vcx = 0, vcy = 0;     // 指令の速さ（オドメトリの座標、mm/s）
float vcw = 0;              // 指令の回る速さ（rad/s）
uint32_t pgapMaxWin = 0;    // 0.5 秒ごとの表示: 指令が届かなかったいちばん長い時間
uint32_t loopMaxWin = 0;
volatile bool btQuietDone = false;
btstack_context_callback_registration_t btQuietReg;

// ======== 出力 ========

void applyOutput(const Wheel& w, int d, int permille) {
  uint32_t duty = (uint32_t)lroundf(permille * pwmScale * PWM_MAX / 1000.0f);
  if (duty > PWM_MAX) duty = PWM_MAX;
  if (d > 0) {
    ledcWrite(w.chIn2, 0);
    ledcWrite(w.chIn1, duty);
  } else {
    ledcWrite(w.chIn1, 0);
    ledcWrite(w.chIn2, duty);
  }
}

void applyBrakeDuty(const Wheel& w, int permille) {
  uint32_t duty = (uint32_t)lroundf(permille * PWM_MAX / 1000.0f);
  if (duty > PWM_MAX) duty = PWM_MAX;
  if (w.dir > 0) {
    ledcWrite(w.chIn1, duty);
    ledcWrite(w.chIn2, duty);
  } else {
    ledcWrite(w.chIn2, duty);
    ledcWrite(w.chIn1, duty);
  }
}

void setDrive(Wheel& w, float permille, uint32_t now) {
  w.out = constrain((int)lroundf(permille), 0, 1000);
  w.braking = false;
  applyOutput(w, w.dir, w.out);
  if (w.out > 0) w.lastNonZero = now;
}

void setBrakeOut(Wheel& w, float permille, uint32_t now) {
  int b = constrain((int)lroundf(permille), 0, 1000);
  w.out = 0;
  w.braking = b > 0;
  applyBrakeDuty(w, b);
  if (b > 0) w.lastNonZero = now;
}

void setCoast(Wheel& w) {
  w.out = 0;
  w.braking = false;
  applyOutput(w, w.dir, 0);
}

bool anyOutput() {
  for (int k = 0; k < 3; k++) {
    if (wheels[k].out > 0 || wheels[k].braking) return true;
  }
  return false;
}

bool canOutput() { return pwr == PWR_OK && !cut; }
bool safeToWrite() { return !anyOutput(); }

bool wheelsAtRest(uint32_t now) {
  for (int k = 0; k < 3; k++) {
    const Wheel& w = wheels[k];
    if (w.out != 0 || w.braking || abs(w.cps) >= STOP_CPS || now - w.lastNonZero < STOP_WAIT_MS) return false;
  }
  return true;
}

// ======== DualSense の合図 ========

void updateLightbar() {
  if (!pad) return;
  uint32_t c;
  if (pwr == PWR_NO12V) {
    c = 0x505050;  // 白
  } else if (pwr == PWR_LOW || cut) {
    c = 0xa000ff;  // 紫
  } else if (!ready) {
    c = 0xff0000;  // 赤
  } else {
    c = 0x00ff00;  // 緑
  }
  if (c != lastColor) {
    pad->setColorLED((c >> 16) & 0xff, (c >> 8) & 0xff, c & 0xff);
    lastColor = c;
  }
}

void updatePlayerLeds() {
  if (pad) pad->setPlayerLEDs(PRESET_LEDS[presetIdx]);
}

void rumblePulses(int n) {
  if (rumbleLeft > 0 && rumbleIsStrong) return;
  rumbleLeft = n;
  rumbleIsStrong = false;
  rumbleNext = millis();
}

void rumbleStrong() {
  rumbleLeft = 3;
  rumbleIsStrong = true;
  rumbleNext = millis();
}

void buzz() {
  if (rumbleLeft > 0 && rumbleIsStrong) return;
  rumbleLeft = 0;
  if (pad) pad->playDualRumble(0, 70, 0x40, 0x40);
}

void serviceRumble(uint32_t now) {
  if (!pad || rumbleLeft <= 0 || (int32_t)(now - rumbleNext) < 0) return;
  if (rumbleIsStrong) {
    pad->playDualRumble(0, 250, 0xff, 0xff);
    rumbleNext = now + 400;
  } else {
    pad->playDualRumble(0, 120, 0x90, 0x90);
    rumbleNext = now + 300;
  }
  rumbleLeft--;
}

// ======== 青い LED ========

void updateLed(uint32_t now) {
  bool on;
  uint32_t t = now % 1000;
  if (mode == MODE_BOOT) {
    on = t < 500;  // ゆっくり点滅
  } else if (mode == MODE_DEBUG) {
    on = true;
  } else if (armed) {
    on = (now % 200) < 100;  // 速く点滅
  } else if (lastStop != ST_NONE && lastStop != ST_PI_STOP) {
    on = t < 80 || (t >= 200 && t < 280);  // 止める仕組みで止めたあと: 2 回ずつ
  } else if (!cmdFresh) {
    on = (now % 2000) < 80;  // Pi の指令が届いていない: 2 秒に 1 回
  } else {
    on = t < 80;  // 指令は届いていて、始めるのを待っている: 1 秒に 1 回
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);

  // 目で見る LED（J10）。12V が来て 1 秒たつまで pwr は PWR_NO12V のまま
  bool halted = lockRest || (!armed && lastStop != ST_NONE && lastStop != ST_PI_STOP);
  LedIn in = {mode == MODE_BOOT, mode == MODE_DEBUG, pwr == PWR_LOW || cut, armed, halted, haveCmd, cmdFresh,
              haveCmd ? cur.led : (uint8_t)LED_NONE};
  ledStep(ledOk, pwr != PWR_NO12V, ledPick(in), now);
}

// ======== 記録（Flash） ========

bool fsOk = false, logFull = false, bootHeaderDone = false;
uint32_t bootNo = 0;
uint32_t markNo = 0;
uint32_t eraseArmedUntil = 0;
const int EVQ_MAX = 48;
char evq[EVQ_MAX][112];
int evqN = 0;

File openLog(size_t need) {
  if (!fsOk) return File();
  if (LittleFS.usedBytes() + need + FS_MARGIN > LittleFS.totalBytes()) {
    if (!logFull) Serial.println("記録の場所がいっぱい。書かない（d で読み出してから e で消す）");
    logFull = true;
    return File();
  }
  File f = LittleFS.open(LOG_PATH, FILE_APPEND);
  if (!f) {
    Serial.println("記録のファイルを開けない");
    return File();
  }
  if (!bootHeaderDone) {
    f.printf("B,%lu,%.1f,%.2f,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.4f,%.0f,%.0f\n", (unsigned long)bootNo, COUNTS_PER_REV, WHEEL_D_MM,
             ROBOT_R_MM, WHEEL_DEG[0], WHEEL_DEG[1], WHEEL_DEG[2], KV, KP, KI, ODO_SCALE, AREA_MM[0], AREA_OUT_MM[0]);
    bootHeaderDone = true;
  }
  return f;
}

void queueEvent(const char* code) {
  if (evqN >= EVQ_MAX) return;
  snprintf(evq[evqN++], sizeof(evq[0]), "E,%lu,%.1f,%s,%.2f\n", (unsigned long)bootNo, millis() / 1000.0f, code, vFilt);
}

void queueEventX(const char* code, const char* extra) {
  if (evqN >= EVQ_MAX) return;
  snprintf(evq[evqN++], sizeof(evq[0]), "E,%lu,%.1f,%s,%.2f,%s\n", (unsigned long)bootNo, millis() / 1000.0f, code, vFilt, extra);
}

// 自動で始めているあいだは書かない（Flash に書くあいだは両方のコアが数十 ms 止まりうる。投げられたときの動き出しが遅れないように）
void flushEvents() {
  if (evqN == 0 || !safeToWrite() || armed) return;
  File f = openLog(evqN * sizeof(evq[0]));
  if (f) {
    for (int i = 0; i < evqN; i++) f.print(evq[i]);
    f.close();
  }
  evqN = 0;
}

void printLegend() {
  Serial.println("記録の行の見方（距離 mm、角度は度で左回りが +、電圧 V）:");
  Serial.println("  B,起動の番号,1回転のカウント,ホイールの径,R,輪0の角度,輪1,輪2,KV,KP,KI,距離の倍率,目標を丸める範囲,止める範囲");
  Serial.println("  M,起動,記録の番号,時刻s,右,前,回転,道のりの長さ,いちばん下の電圧,□ からの count 輪0,輪1,輪2（デバッグの △）");
  Serial.println("  E,起動,時刻s,出来事,電圧");
  Serial.println("    出来事: debug auto（どちらになったか）arm（始めた）watchdog_pi pi_stop area（自動の止め）watchdog disconnect（デバッグの止め）");
  Serial.println("            lock0〜2 dead0〜2 reverse0〜2 split0〜2 back0〜2 noedge0〜2 serial_s warn cut no12v");
  Serial.println("    one0〜2（エンコーダの信号が 1 本変わらず、残りの 1 本で数えた）のときは続けて: 変わらなかった線 Y 黄 / G 緑 / B 両方変わっていた / ?,"
                 "その線の値 H / L / ?,長さ ms,足した count（0 は震えとみて取り消した）,始まる前の速さ count/s（0 は止まっていた所から）,終わりの強さ%,黄の変わり目,緑の変わり目");
  Serial.println("    gap（DualSense）・pgap（Pi の指令）のときは続けて: 届かなかった ms,届かなくなる前の強さ% 輪0,輪1,輪2,そのあいだの loop の最長 ms");
}

void dumpLog() {
  if (!fsOk) {
    Serial.println("Flash の記録が使えない");
    return;
  }
  if (!safeToWrite()) {
    Serial.println("止まってから読む");
    return;
  }
  ready = false;
  File f = LittleFS.open(LOG_PATH, FILE_READ);
  if (!f) {
    Serial.println("記録はまだ無い");
    return;
  }
  printLegend();
  Serial.println("---- 記録ここから ----");
  char line[200];
  while (f.available()) {
    size_t n = f.readBytesUntil('\n', line, sizeof(line) - 1);
    line[n] = 0;
    Serial.println(line);
  }
  f.close();
  Serial.println("---- 記録ここまで ----");
  Serial.printf("Flash: 使っている %u / %u バイト\n", (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
}

void eraseLog(uint32_t now) {
  if (eraseArmedUntil == 0 || (int32_t)(now - eraseArmedUntil) > 0) {
    eraseArmedUntil = now + 5000;
    Serial.println("記録を消すなら、5 秒以内にもう一度 e を送る");
    return;
  }
  eraseArmedUntil = 0;
  if (!fsOk) return;
  if (!safeToWrite()) {
    Serial.println("止まってから消す");
    return;
  }
  LittleFS.remove(LOG_PATH);
  bootHeaderDone = false;
  logFull = false;
  Serial.println("記録を消した");
}

// ======== エンコーダ ========

void setupEncoder(int k) {
  Wheel& w = wheels[k];
  int a = YELLOW_IS_A[k] ? w.yellowPin : w.greenPin;
  int b = YELLOW_IS_A[k] ? w.greenPin : w.yellowPin;

  pcnt_config_t ch0 = {};
  ch0.pulse_gpio_num = a;
  ch0.ctrl_gpio_num = b;
  ch0.lctrl_mode = PCNT_MODE_REVERSE;
  ch0.hctrl_mode = PCNT_MODE_KEEP;
  ch0.pos_mode = PCNT_COUNT_DEC;
  ch0.neg_mode = PCNT_COUNT_INC;
  ch0.counter_h_lim = LIMIT;
  ch0.counter_l_lim = -LIMIT;
  ch0.unit = w.unit;
  ch0.channel = PCNT_CHANNEL_0;
  pcnt_unit_config(&ch0);

  pcnt_config_t ch1 = ch0;
  ch1.pulse_gpio_num = b;
  ch1.ctrl_gpio_num = a;
  ch1.pos_mode = PCNT_COUNT_INC;
  ch1.neg_mode = PCNT_COUNT_DEC;
  ch1.channel = PCNT_CHANNEL_1;
  pcnt_unit_config(&ch1);

  pcnt_config_t e0 = {};
  e0.pulse_gpio_num = a;
  e0.ctrl_gpio_num = PCNT_PIN_NOT_USED;
  e0.lctrl_mode = PCNT_MODE_KEEP;
  e0.hctrl_mode = PCNT_MODE_KEEP;
  e0.pos_mode = PCNT_COUNT_INC;
  e0.neg_mode = PCNT_COUNT_INC;
  e0.counter_h_lim = LIMIT;
  e0.counter_l_lim = -LIMIT;
  e0.unit = EDGE_UNIT[k];
  e0.channel = PCNT_CHANNEL_0;
  pcnt_unit_config(&e0);

  pcnt_config_t e1 = e0;
  e1.pulse_gpio_num = b;
  e1.channel = PCNT_CHANNEL_1;
  pcnt_unit_config(&e1);

  gpio_pullup_en((gpio_num_t)a);
  gpio_pullup_en((gpio_num_t)b);

  if (A_UNIT[k] >= 0) {
    pcnt_config_t y = e0;
    y.pulse_gpio_num = w.yellowPin;
    y.unit = (pcnt_unit_t)A_UNIT[k];
    pcnt_unit_config(&y);
  }

  int units[3] = {w.unit, EDGE_UNIT[k], A_UNIT[k]};
  for (int i : units) {
    if (i < 0) continue;
    pcnt_unit_t u = (pcnt_unit_t)i;
    pcnt_set_filter_value(u, 1000);
    pcnt_filter_enable(u);
    pcnt_counter_pause(u);
    pcnt_counter_clear(u);
    pcnt_counter_resume(u);
  }
}

// 前に読んでから増えた変わり目（増えるだけの数え方。LIMIT で 0 に戻る）
int32_t readUp(int unit, int16_t& last) {
  int16_t raw = 0;
  pcnt_get_counter_value((pcnt_unit_t)unit, &raw);
  int32_t d = (int32_t)raw - last;
  if (d < 0) d += LIMIT;
  last = raw;
  return d;
}

// 輪2 の緑が変わらなくなったまね（USB だけのとき）。2 本で数えるほうは黄の変わり目で +1・−1 を行き来し、変わり目の合計は黄だけになる
void setSimCut(bool on) {
  pcnt_unit_t u = wheels[2].unit;
  if (on) {
    pcnt_set_mode(u, PCNT_CHANNEL_0, PCNT_COUNT_DEC, PCNT_COUNT_INC, PCNT_MODE_KEEP, PCNT_MODE_KEEP);
    pcnt_set_mode(u, PCNT_CHANNEL_1, PCNT_COUNT_DIS, PCNT_COUNT_DIS, PCNT_MODE_KEEP, PCNT_MODE_KEEP);
    pcnt_set_mode(EDGE_UNIT[2], PCNT_CHANNEL_1, PCNT_COUNT_DIS, PCNT_COUNT_DIS, PCNT_MODE_KEEP, PCNT_MODE_KEEP);
  } else {
    pcnt_set_mode(u, PCNT_CHANNEL_0, PCNT_COUNT_DEC, PCNT_COUNT_INC, PCNT_MODE_KEEP, PCNT_MODE_REVERSE);
    pcnt_set_mode(u, PCNT_CHANNEL_1, PCNT_COUNT_INC, PCNT_COUNT_DEC, PCNT_MODE_KEEP, PCNT_MODE_REVERSE);
    pcnt_set_mode(EDGE_UNIT[2], PCNT_CHANNEL_1, PCNT_COUNT_INC, PCNT_COUNT_INC, PCNT_MODE_KEEP, PCNT_MODE_KEEP);
  }
  simCut = on;
}

void updateEncoder(int k) {
  Wheel& w = wheels[k];
  int16_t raw = 0;
  pcnt_get_counter_value(w.unit, &raw);
  int32_t d = (int32_t)raw - w.lastRaw;
  if (d < -LIMIT / 2) d += LIMIT;
  if (d > LIMIT / 2) d -= LIMIT;
  w.total += d;
  w.lastRaw = raw;
  rawAcc[k] += d;
}

// 1 本で数えた回が終わったとき、どちらの線がどんなときに途切れたかを残す
void logOne(int k, uint32_t now) {
  OneLine& o = one[k];
  o.ended = false;
  bool yStill = (pinSeen[k] & 3) == 1 || (pinSeen[k] & 3) == 2;
  bool gStill = (pinSeen[k] & 12) == 4 || (pinSeen[k] & 12) == 8;
  char line = '?';
  if (A_UNIT[k] >= 0) {
    line = o.ea * 3 < o.eb ? 'Y' : (o.eb * 3 < o.ea ? 'G' : 'B');
  } else if (yStill != gStill) {
    line = yStill ? 'Y' : 'G';
  }
  char lvl = '?';
  if (line == 'Y' && yStill) lvl = (pinSeen[k] & 1) ? 'H' : 'L';
  if (line == 'G' && gStill) lvl = (pinSeen[k] & 4) ? 'H' : 'L';
  lastLine = line == 'Y' ? 1 : line == 'G' ? 2 : line == 'B' ? 3 : 0;
  oneShowUntil[k] = now + ONE_SHOW_MS;
  if (oneLogged >= ONE_LOG_MAX || evqN >= EVQ_MAX - 8) return;  // ほかの出来事の場所を残す。表示も同じ回数まで（続くと loop が待つ）
  oneLogged++;
  Serial.printf("輪%d: エンコーダの信号が 1 本（%s、%c のまま）%lu ms 変わらなかった。残りで数えて %+ld count 足した\n", k,
                line == 'Y' ? "黄" : line == 'G' ? "緑" : line == 'B' ? "2 本とも変わっていたが数えられなかった" : "どちらか不明", lvl,
                (unsigned long)o.ms, (long)o.added);
  char code[8], extra[72];
  snprintf(code, sizeof(code), "one%d", k);
  snprintf(extra, sizeof(extra), "%c,%c,%lu,%ld,%.0f,%d,%ld,%ld", line, lvl, (unsigned long)o.ms, (long)o.added, o.vStart,
           wheels[k].dir * wheels[k].out / 10, (long)o.ea, (long)o.eb);
  queueEventX(code, extra);
}

// ONE_TICK_MS ごと: 進んでいないのに変わり目が来ている輪は、残りの 1 本で数えて total に足す（updateEncoder のすぐあとに呼ぶ）
void stepOneLine(uint32_t now) {
  for (int k = 0; k < 3; k++) {
    Wheel& w = wheels[k];
    int32_t e = readUp(EDGE_UNIT[k], w.edgeLastRaw);
    int32_t a = A_UNIT[k] >= 0 ? readUp(A_UNIT[k], aLastRaw[k]) : -1;
    edgeAcc[k] += e;
    bool was = one[k].on;
    w.total += oneStep(one[k], rawAcc[k], e, a, w.dir * w.out, spd[k].tgt, now, now - lastOne);
    rawAcc[k] = 0;
    if (one[k].on && !was) pinSeen[k] = 0;
    if (one[k].on) oneShowUntil[k] = now + ONE_SHOW_MS;
    if (one[k].ended) logOne(k, now);
  }
  lastOne = now;
}

// 途切れているあいだ、足の値を見る（変わらない線がどちらで、H と L のどちらのままか）
void watchPins() {
  for (int k = 0; k < 3; k++) {
    if (!one[k].on) continue;
    pinSeen[k] |= (digitalRead(wheels[k].yellowPin) ? 1 : 2) | (digitalRead(wheels[k].greenPin) ? 4 : 8);
  }
}

// ======== 3輪オムニの計算 ========

void bodyToWheels(float vx, float vy, float r, float w[3]) {
  float t[3];
  float tmax = 0;
  for (int k = 0; k < 3; k++) {
    t[k] = -SN[k] * vx + CS[k] * vy;
    tmax = fmaxf(tmax, fabsf(t[k]));
  }
  float m = sqrtf(vx * vx + vy * vy);
  if (m > 1) m = 1;
  float wmax = 0;
  for (int k = 0; k < 3; k++) {
    float tt = (tmax > 1e-4f) ? t[k] * m / tmax : 0;
    w[k] = tt + ROT_SCALE * r;
    wmax = fmaxf(wmax, fabsf(w[k]));
  }
  if (wmax > 1) {
    for (int k = 0; k < 3; k++) w[k] /= wmax;
  }
}

void computeMinv() {
  float m[3][3];
  for (int k = 0; k < 3; k++) {
    float a = WHEEL_DEG[k] * (float)M_PI / 180.0f;
    SN[k] = sinf(a);
    CS[k] = cosf(a);
    m[k][0] = -SN[k];
    m[k][1] = CS[k];
    m[k][2] = 1.0f;
  }
  float det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
              m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  MINV[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) / det;
  MINV[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det;
  MINV[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det;
  MINV[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) / det;
  MINV[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det;
  MINV[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det;
  MINV[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) / det;
  MINV[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det;
  MINV[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det;
  mmPerCount = (float)M_PI * WHEEL_D_MM / COUNTS_PER_REV * ODO_SCALE;
}

void integratePose(Pose& p, float dx, float dy, float dth) {
  float a = p.th + dth / 2;
  p.x += dx * cosf(a) - dy * sinf(a);
  p.y += dx * sinf(a) + dy * cosf(a);
  p.th += dth;
  p.path += sqrtf(dx * dx + dy * dy);
}

void odoUpdate() {
  float s[3];
  for (int k = 0; k < 3; k++) {
    Wheel& w = wheels[k];
    s[k] = (w.total - w.odoLast) * mmPerCount;
    w.odoLast = w.total;
  }
  if (s[0] == 0 && s[1] == 0 && s[2] == 0) return;
  float dx = MINV[0][0] * s[0] + MINV[0][1] * s[1] + MINV[0][2] * s[2];
  float dy = MINV[1][0] * s[0] + MINV[1][1] * s[1] + MINV[1][2] * s[2];
  float dth = (MINV[2][0] * s[0] + MINV[2][1] * s[1] + MINV[2][2] * s[2]) / ROBOT_R_MM;
  integratePose(odo, dx, dy, dth);
}

void resetOdoNow() {
  odo = {0, 0, 0, 0};
  for (int k = 0; k < 3; k++) odoBase[k] = wheels[k].total;
  vMinDrive = 99.0f;
}

float deg(float rad) { return rad * 180.0f / (float)M_PI; }

// ======== 止める ========

// 全部の輪をすぐ止める（惰性）。デバッグはスティックを中央に戻すまで、自動は BOOT ボタンで始め直すまで出さない
void stopAll() {
  uint32_t now = millis();
  for (int k = 0; k < 3; k++) {
    Wheel& w = wheels[k];
    w.out = 0;
    w.braking = false;
    applyOutput(w, w.dir, 0);
    w.lockSince = 0;
    w.reverseSince = 0;
    w.deadRuns = 0;
    spd[k].tgt = 0;
    spd[k].integ = 0;
  }
  vcx = vcy = vcw = 0;
  stopHoldUntil = now;
  ready = false;
  armed = false;
  lockRest = false;
}

void noteStop(uint8_t id) {
  lastStop = id;
  lastStopMs = millis();
}

void stopAndLatch(const char* why, bool rumble, const char* code, uint8_t id) {
  stopAll();
  noteStop(id);
  Serial.printf("止めた: %s。%s\n", why, mode == MODE_AUTO ? "BOOT ボタンで始め直すまで動かない" : "スティックを中央に戻すまで出さない");
  if (rumble) rumbleStrong();
  queueEvent(code);
}

// 自動: ロック保護で、全部の輪を惰性にして休む（始めたまま）。LOCK_REST_MS のあと serviceLockRest が再開する
void restAfterLock(const char* why, const char* code, uint8_t id, uint32_t now) {
  stopAll();
  armed = true;
  lockRest = true;
  lockRestAt = now;
  lockTries++;
  noteStop(id);
  Serial.printf("休む: %s。1 秒後に再開する（%d/%d 回目）\n", why, lockTries, LOCK_RETRY);
  queueEvent(code);
}

void serviceLockRest(uint32_t now) {
  if (!armed) {
    lockRest = false;
    lockTries = 0;
  } else if (lockRest && now - lockRestAt >= LOCK_REST_MS) {
    lockRest = false;
    lockRestAt = now;
    if (lastStop == ST_LOCK || lastStop == ST_SIGNAL) lastStop = ST_NONE;
    Serial.println("再開した");
    queueEvent("relock");
  } else if (!lockRest && lockTries > 0 && now - lockRestAt >= LOCK_CLEAR_MS) {
    lockTries = 0;
  }
}

// 自動: 始めたのを解き、ブレーキで止めにいく（指令が届かない、Pi の「止める」、範囲の外）
void disarmBrake(const char* why, const char* code, uint8_t id) {
  if (!armed) return;
  armed = false;
  stopHoldUntil = millis() + STOP_HOLD_MS;
  noteStop(id);
  Serial.printf("止めにいく: %s。BOOT ボタンで始め直すまで動かない\n", why);
  queueEvent(code);
}

// ======== 電池 ========

float vbatFromMv(float mv) { return VBAT_K * mv / 1000.0f + VBAT_B; }

void sampleVbat(uint32_t now) {
  uint32_t sum = 0;
  for (int i = 0; i < 4; i++) sum += analogReadMilliVolts(VBAT_PIN);
  vInst = vbatFromMv(sum / 4.0f);
  if (!vInit) {
    vFilt = vInst;
    vInit = true;
  } else {
    float dt = (float)(now - lastVSample);
    vFilt += (vInst - vFilt) * dt / (V_TAU_MS + dt);
  }
  lastVSample = now;
  pwmScale = (vFilt > PWM_REF_V) ? PWM_REF_V / vFilt : 1.0f;
  if (anyOutput() && vInst < vMinDrive) vMinDrive = vInst;
}

void updatePower(uint32_t now) {
  if (vFilt < VBAT_ON_V) {
    onSince = 0;
    if (pwr != PWR_NO12V) {
      pwr = PWR_NO12V;
      bool was = armed;
      stopAll();
      if (was) {
        noteStop(ST_NO12V);
        queueEvent("no12v");
      }
      warned = false;
      cut = false;
      warnSince = cutSince = 0;
      Serial.printf("12V が無い（%.2fV）。モータに出さない\n", vFilt);
    }
    return;
  }
  if (pwr == PWR_NO12V) {
    if (onSince == 0) onSince = now;
    if (now - onSince >= V_ON_MS) {
      ready = false;
      if (vFilt >= START_V) {
        pwr = PWR_OK;
        Serial.printf("12V が来た: %.2fV。出せる\n", vFilt);
      } else {
        pwr = PWR_LOW;
        startOkSince = 0;
        Serial.printf("12V が来た: %.2fV。電池が少ないので出さない（%.1fV 以上が 1 秒続けば出せる）\n", vFilt, START_V);
      }
    }
    return;
  }
  if (pwr == PWR_LOW) {
    if (vFilt >= START_V) {
      if (startOkSince == 0) startOkSince = now;
      if (now - startOkSince >= V_ON_MS) {
        pwr = PWR_OK;
        ready = false;
        Serial.printf("電圧が %.2fV になった。出せる\n", vFilt);
      }
    } else {
      startOkSince = 0;
    }
    return;
  }
  if (cut) return;
  bool judging = anyOutput() || (lastOutputMs != 0 && now - lastOutputMs <= LV_AFTER_MS);
  if (!judging) {
    warnSince = cutSince = 0;
    return;
  }
  if (vFilt < CUT_V) {
    if (cutSince == 0) cutSince = now;
    if (now - cutSince >= LV_HOLD_MS) {
      cut = true;
      char why[160];
      snprintf(why, sizeof(why), "電池切れ（%.2fV。%.1fV 未満が 2 秒）。入れ直すまで出さない", vFilt, CUT_V);
      stopAndLatch(why, true, "cut", ST_CUT);
      return;
    }
  } else {
    cutSince = 0;
  }
  if (!warned && vFilt < WARN_V) {
    if (warnSince == 0) warnSince = now;
    if (now - warnSince >= LV_HOLD_MS) {
      warned = true;
      lastWarnRumble = now;
      rumblePulses(2);
      queueEvent("warn");
      Serial.printf("電池の注意: %.2fV（%.1fV 未満が 2 秒）。そろそろ終える\n", vFilt, WARN_V);
    }
  } else {
    warnSince = 0;
  }
}

// ======== Bluetooth を休ませる（自動に入るとき） ========

// Bluetooth のタスク（btstack）の中で呼ばれる。つなぎを待つ窓（page scan）と、見つけてもらう窓（inquiry scan）を閉じる
static void btQuietCb(void* ctx) {
  (void)ctx;
  gap_connectable_control(0);
  gap_discoverable_control(0);
  btQuietDone = true;
}

void quietBluetooth() {
  BP32.enableNewBluetoothConnections(false);  // 探すのを止める（Classic の inquiry と BLE のスキャン）
  btQuietReg.callback = &btQuietCb;
  btQuietReg.context = nullptr;
  btstack_run_loop_execute_on_main_thread(&btQuietReg);  // 上と同じ順に Bluetooth のタスクで行われる
}

// ======== DualSense ========

void onConnected(ControllerPtr ctl) {
  if (mode == MODE_AUTO) {
    Serial.printf("%s がつながった。自動のあいだは使わないので切る\n", ctl->getModelName().c_str());
    ctl->disconnect();
    return;
  }
  if (pad != nullptr) {
    Serial.println("2台目は使わない");
    return;
  }
  if (mode == MODE_BOOT) {
    mode = MODE_DEBUG;
    queueEvent("debug");
    Serial.println("DualSense がつながったので、デバッグにした（手で走らせる。Pi の指令では走らない。自動にするには電源を入れ直す）");
  }
  pad = ctl;
  haveData = false;
  lastData = millis();
  gapThisWindow = 0;
  maxGap = 0;
  sx = sy = rot = 0;
  l1 = false;
  lastBtn = 0xffff;
  lastDpad = 0xff;
  ready = false;
  lastColor = 0xffffffff;
  updateLightbar();
  updatePlayerLeds();
  ctl->playDualRumble(0, 150, 0x80, 0x40);
  Serial.printf("つながった: %s\n", ctl->getModelName().c_str());
}

void onDisconnected(ControllerPtr ctl) {
  if (ctl != pad) return;
  pad = nullptr;
  l1 = false;
  sx = sy = rot = 0;
  rumbleLeft = 0;
  stopAndLatch("DualSense が切れた", false, "disconnect", ST_DISCONNECT);
}

float axisToUnit(int32_t v) {
  int32_t a = abs(v);
  if (a <= STICK_DEADZONE) return 0;
  float m = (float)(a - STICK_DEADZONE) / (512 - STICK_DEADZONE);
  if (m > 1) m = 1;
  return v > 0 ? m : -m;
}

void readSticks() {
  float lx = (float)pad->axisX();
  float ly = -(float)pad->axisY();
  float mag = sqrtf(lx * lx + ly * ly);
  if (mag <= STICK_DEADZONE) {
    sx = sy = 0;
  } else {
    float m = (mag - STICK_DEADZONE) / (512 - STICK_DEADZONE);
    if (m > 1) m = 1;
    sx = lx / mag * m;
    sy = ly / mag * m;
    float snap = sinf(SNAP_DEG * (float)M_PI / 180.0f);
    if (fabsf(lx) <= snap * mag) {
      sx = 0;
      sy = (ly > 0) ? m : -m;
    } else if (fabsf(ly) <= snap * mag) {
      sy = 0;
      sx = (lx > 0) ? m : -m;
    }
  }
  rot = -axisToUnit(pad->axisRX());
}

bool sticksCentered() { return sx == 0 && sy == 0 && rot == 0; }

void changePreset(int d) {
  int ni = constrain(presetIdx + d, 0, 3);
  if (ni == presetIdx) {
    buzz();
    return;
  }
  presetIdx = ni;
  updatePlayerLeds();
  rumblePulses(presetIdx + 1);
  Serial.printf("上限 %.0f mm/s\n", DRIVE_MMPS[presetIdx]);
}

void resetOdoPad() {
  if (anyOutput()) {
    buzz();
    Serial.println("□: 止まってから（L1 を離してから）");
    return;
  }
  resetOdoNow();
  rumblePulses(1);
  Serial.println("□: オドメトリを 0 にした（ここが出発点、いまの前が +Y）");
}

void writeMark(uint32_t now) {
  if (anyOutput()) {
    buzz();
    Serial.println("△: 止まってから（L1 を離してから）");
    return;
  }
  markNo++;
  long c[3];
  for (int k = 0; k < 3; k++) c[k] = (long)(wheels[k].total - odoBase[k]);
  Serial.printf("記録 %lu: 右 %+.0f mm、前 %+.0f mm、回転 %+.1f°、道のり %.0f mm、いちばん下の電圧 %.2f V、count %ld/%ld/%ld\n",
                (unsigned long)markNo, odo.x, odo.y, deg(odo.th), odo.path, vMinDrive, c[0], c[1], c[2]);
  File f = openLog(160);
  if (f) {
    f.printf("M,%lu,%lu,%.1f,%.1f,%.1f,%.2f,%.1f,%.2f,%ld,%ld,%ld\n", (unsigned long)bootNo, (unsigned long)markNo, now / 1000.0f,
             odo.x, odo.y, deg(odo.th), odo.path, vMinDrive, c[0], c[1], c[2]);
    f.close();
    rumblePulses(1);
  } else {
    buzz();
  }
}

void readPad(uint32_t now) {
  if (!pad || !pad->isConnected() || !pad->hasData()) return;
  if (muting) {
    mutedSinceData = true;
    return;
  }
  uint32_t gap = now - lastData;
  if (gap > gapThisWindow) gapThisWindow = gap;
  if (haveData && !mutedSinceData && gap >= GAP_LOG_MS) {
    Serial.printf("DualSense の値が %lu ms 届かなかった（その前の強さ %d/%d/%d%%、loop の最長 %lu ms）\n", (unsigned long)gap,
                  dutyAtData[0], dutyAtData[1], dutyAtData[2], (unsigned long)loopMaxSinceData);
    if (gapLogged < GAP_LOG_MAX) {
      char extra[48];
      snprintf(extra, sizeof(extra), "%lu,%d,%d,%d,%lu", (unsigned long)gap, dutyAtData[0], dutyAtData[1], dutyAtData[2],
               (unsigned long)loopMaxSinceData);
      queueEventX("gap", extra);
      gapLogged++;
    }
  }
  lastData = now;
  haveData = true;
  mutedSinceData = false;
  loopMaxSinceData = 0;
  for (int k = 0; k < 3; k++) dutyAtData[k] = wheels[k].braking ? 0 : wheels[k].dir * wheels[k].out / 10;

  readSticks();
  l1 = pad->l1();
  uint16_t btn = pad->buttons();
  uint16_t pressed = btn & ~lastBtn;
  lastBtn = btn;
  uint8_t dp = pad->dpad();
  uint8_t dpressed = dp & ~lastDpad;
  lastDpad = dp;
  if (dpressed & DPAD_UP) changePreset(+1);
  if (dpressed & DPAD_DOWN) changePreset(-1);
  if (pressed & BUTTON_X) resetOdoPad();   // □
  if (pressed & BUTTON_Y) writeMark(now);  // △
}

// ======== 速さの制御 ========

void updateSpeeds(uint32_t now) {
  histI = (histI + 1) % (SPD_N + 1);
  int old = (histI + 1) % (SPD_N + 1);
  for (int k = 0; k < 3; k++) {
    SpeedCtl& c = spd[k];
    c.hist[histI] = wheels[k].total;
    c.histT[histI] = now;
    uint32_t span = now - c.histT[old];
    c.meas = (span > 0) ? (float)(c.hist[histI] - c.hist[old]) * 1000.0f / span : 0;
  }
}

void resetSpeeds(uint32_t now) {
  for (int k = 0; k < 3; k++) {
    for (int i = 0; i <= SPD_N; i++) {
      spd[k].hist[i] = wheels[k].total;
      spd[k].histT[i] = now;
    }
    spd[k].meas = 0;
  }
}

void coastAll() {
  for (int k = 0; k < 3; k++) {
    spd[k].tgt = spd[k].last = spd[k].acc = spd[k].boost = 0;
    spd[k].integ = 0;
    setCoast(wheels[k]);
  }
}

bool speedingUp(const float want[3]) {
  int km = 0;
  float maxD = -1;
  for (int k = 0; k < 3; k++) {
    float d = fabsf(want[k] - spd[k].tgt);
    if (d > maxD) {
      maxD = d;
      km = k;
    }
  }
  return want[km] * spd[km].tgt >= 0 && fabsf(want[km]) > fabsf(spd[km].tgt);
}

void rampTargets(const float want[3], float rate, float dtS) {
  float maxD = 0;
  for (int k = 0; k < 3; k++) maxD = fmaxf(maxD, fabsf(want[k] - spd[k].tgt));
  float step = rate * dtS;
  float f = (maxD > step) ? step / maxD : 1.0f;
  for (int k = 0; k < 3; k++) spd[k].tgt += (want[k] - spd[k].tgt) * f;
}

void speedWheel(int k, bool allowDrive, uint32_t now, float dtS) {
  Wheel& w = wheels[k];
  SpeedCtl& c = spd[k];
  float m = c.meas;
  int s = (c.tgt >= MIN_CPS) ? 1 : (c.tgt <= -MIN_CPS ? -1 : 0);
  if (s != c.lastS) {
    c.integ = c.boost = 0;
    c.lastS = s;
  }
  if (w.split) {
    c.integ = 0;
    if (s != 0 && allowDrive) {
      if (w.dir != s) {
        if (now - w.lastNonZero < STOP_WAIT_MS) {
          setCoast(w);
          return;
        }
        w.dir = s;
      }
      setDrive(w, KS + KV * fabsf(c.tgt) + c.hold, now);
    } else {
      setCoast(w);
    }
    return;
  }
  if (s == 0) {
    if (fabsf(m) >= STOP_CPS) {
      setBrakeOut(w, 1000, now);
    } else {
      setCoast(w);
    }
    return;
  }
  float e = c.tgt - m;
  if (s * m >= MIN_CPS) {  // 1 count だけの動きでは減らさない（少しずつずれるだけで、動き出せないまま続いた）
    c.boost *= 0.5f;
  } else if (s * e > 0 && fabsf(m) < MIN_CPS) {
    c.boost = fminf(c.boost + BREAK_RATE * dtS, INTEG_MAX);
  }
  float f = s * (KA * c.acc + KP * e + c.integ) + KC + c.boost;  // 輪を s の向きに押す力（摩擦に勝つ分を含む）
  float push = KS - KC + KV * fabsf(c.tgt) + f;
  float room = KV * fmaxf(fabsf(m), 4 * MIN_CPS) / 1000.0f;  // ブレーキ 1 千分率あたりの力。遅いほど効かない
  bool back = s * m <= -STOP_CPS;                            // 反対へ転がっている
  bool satPush = f > 0 && push >= 1000 && s * e > 0;
  bool satBrake = f <= 0 && -f >= 1000 * room && s * e < 0;
  if (!satPush && !satBrake && !back) c.integ = constrain(c.integ + KI * e * dtS, -INTEG_MAX, INTEG_MAX);
  if (f > 0 && allowDrive) {
    if (back) {
      // 摩擦は味方なので引く
      push = fminf(KS - KC + f - 2 * KC - KV * fabsf(m), 1000.0f * (1.0f - fabsf(m) / FREE_CPS));
      if (m * s <= -PLUG_CPS || push <= 0) {
        setBrakeOut(w, 1000, now);
        return;
      }
    }
    w.dir = s;
    setDrive(w, push, now);
  } else if (f <= 0 && s * m >= STOP_CPS) {
    setBrakeOut(w, -f / room, now);
  } else {
    setCoast(w);
  }
}

// 止めにいったあと（allowDrive が false）: 指令が 0 になって 3 輪とも止まったら、待たずに惰性にする
bool restNow() {
  for (int k = 0; k < 3; k++) {
    if (spd[k].tgt != 0 || fabsf(spd[k].meas) >= STOP_CPS) return false;
  }
  return true;
}

// デバッグの 1 回ぶん。go = L1 を押していて出してよい
void driveStep(bool go, uint32_t now, float dtS) {
  float want[3] = {0, 0, 0};
  if (go) {
    float u[3];
    bodyToWheels(sx, sy, rot, u);
    float full = DRIVE_MMPS[presetIdx] / mmPerCount;
    for (int k = 0; k < 3; k++) want[k] = u[k] * full;
    stopHoldUntil = now + STOP_HOLD_MS;
  }
  bool active = go || (canOutput() && (int32_t)(stopHoldUntil - now) > 0);
  if (active && !go && restNow()) {
    stopHoldUntil = now;
    active = false;
  }
  if (!active) {
    coastAll();
    return;
  }
  float rate = !go ? STOP_MMPS2 : (speedingUp(want) ? ACCEL_MMPS2 : DECEL_MMPS2);
  rampTargets(want, rate / mmPerCount, dtS);
  for (int k = 0; k < 3; k++) {
    spd[k].acc = (spd[k].tgt - spd[k].last) / dtS;
    spd[k].last = spd[k].tgt;
    speedWheel(k, go, now, dtS);
  }
}

// 0.1 秒ごと: 1輪ぶんのロック保護と向きの見張り。止めたら true
bool checkWheelStop(int k, uint32_t now) {
  Wheel& w = wheels[k];
  char why[200];
  char code[16];
  if (w.deadRuns >= SPLIT_STOP_RUNS) {
    snprintf(why, sizeof(why), "輪%d で、エンコーダの信号が 1 本変わらないまま、位置が分からない", k);
    snprintf(code, sizeof(code), "dead%d", k);
    if (mode == MODE_AUTO && armed && lockTries < LOCK_RETRY) {
      restAfterLock(why, code, ST_SIGNAL, now);
    } else {
      stopAndLatch(why, true, code, ST_SIGNAL);
    }
    return true;
  }
  bool turning = w.split && w.winEdges >= SPLIT_EDGES;  // 信号が途切れて回っている。上で、続けば止める
  // 1 本で数えているときは、軸が止められたまま震えていても回って見える。出している強さに比べて遅すぎれば、回っていないとみなす
  bool slow = abs(w.cps) < LOCK_CPS || (one[k].on && w.out >= 700 && abs(w.cps) < 700);
  if (w.out >= LOCK_DUTY && slow && !turning) {
    if (w.lockSince == 0) w.lockSince = now;
    if (now - w.lockSince >= LOCK_MS) {
      snprintf(why, sizeof(why), "輪%d で、出しているのにエンコーダが回らない（軸が止められている、またはエンコーダが数えていない）", k);
      snprintf(code, sizeof(code), "lock%d", k);
      if (mode == MODE_AUTO && armed && lockTries < LOCK_RETRY) {
        restAfterLock(why, code, ST_LOCK, now);
      } else {
        stopAndLatch(why, true, code, ST_LOCK);
      }
      return true;
    }
  } else {
    w.lockSince = 0;
  }
  if (w.out >= LOCK_DUTY && !w.split && w.dir * w.cps <= -REVERSE_CPS) {
    if (w.reverseSince == 0) w.reverseSince = now;
    if (now - w.reverseSince >= REVERSE_MS) {
      snprintf(why, sizeof(why), "輪%d で、出している向きとエンコーダの向きが逆（YELLOW_IS_A か、モータの赤・白）", k);
      snprintf(code, sizeof(code), "reverse%d", k);
      stopAndLatch(why, true, code, ST_REVERSE);
      return true;
    }
  } else {
    w.reverseSince = 0;
  }
  return false;
}

// ======== 自動の走り ========

// 指令の速さを d だけ変えたいとき、どの輪も滑らず（段の grip）、モータも出し切れる割合（0〜1）。
// 1 つの輪だけ追いつかないと、機体が回ってしまう（2026-12-28、段 2 で 37° 振れた）
float stepRatio(const float u0[3], const float u1[3], const float m[3], float dtS) {
  float r = 1.0f;
  for (int k = 0; k < 3; k++) {
    float a = fabsf(u1[k] - u0[k]) / dtS;  // mm/s²
    if (a < 1.0f) continue;
    float can = LEVELS[curLevel].grip;
    if (fabsf(u1[k]) > fabsf(u0[k])) can = fminf(can, fmaxf(200.0f, (950.0f - KS - KV * fabsf(u0[k]) / mmPerCount) / KA * mmPerCount));
    r = fminf(r, can / a);
    if (fabsf(u1[k]) > fabsf(u0[k]) && (u1[k] - u0[k]) * (u0[k] - m[k]) > 0 && fabsf(u0[k] - m[k]) > LAG_MAX) r = 0;  // 速くするときだけ
  }
  return r;
}

void wheelMmps(float bx, float by, float w, float u[3]) {
  for (int k = 0; k < 3; k++) u[k] = -SN[k] * bx + CS[k] * by + ROBOT_R_MM * w;
}

// 機体の座標で (dx, dy) の向きへ速さを変えるとき、どの輪も空回りしない割合（mm/s²）。輪ごとに、出す力 ≤ TR_MU × そのとき掛かる重さ
float accFor(float dx, float dy) {
  float n = sqrtf(dx * dx + dy * dy), a = ACC_TOP;
  if (n < 1e-6f) return a;
  dx /= n;
  dy /= n;
  for (int k = 0; k < 3; k++) {
    float r = CS[k] * dx + SN[k] * dy;  // 輪が進む側にあるほど、軽くなる
    float f = 2.0f / 3 * (-SN[k] * dx + CS[k] * dy) + (TR_CX * dy - TR_CY * dx) / (3 * ROBOT_R_MM);  // 輪が出す力（重心のずれで回ろうとする分も）
    float n0 = 9800 * (1.0f / 3 + 2.0f / 3 / ROBOT_R_MM * (TR_CX * CS[k] + TR_CY * SN[k]));  // 止まっているときの重さ
    float q = fabsf(f) + TR_MU * 2.0f / 3 * TR_H / ROBOT_R_MM * r;
    if (q > 1e-6f) a = fminf(a, TR_MU * n0 / q);
  }
  return a;
}

// 自動の 1 回ぶん（CTL_MS ごと）。始めていて指令が新しければ、目標へ走る。そうでなければ止めにいき、止まったら惰性
void autoStep(uint32_t now, float dtS) {
  if (lockRest) {  // ロック保護で休んでいる
    vcx = vcy = vcw = 0;
    coastAll();
    return;
  }
  bool go = armed && cmdFresh && canOutput();
  const Level& L = LEVELS[curLevel];
  float c = cosf(odo.th), s = sinf(odo.th);
  float vdx = 0, vdy = 0, m[3];
  for (int k = 0; k < 3; k++) m[k] = spd[k].meas * mmPerCount;
  if (go && cur.kind == K_GOTO) {
    // いまの速さ（輪の実測）で T_LAG だけ先の所から見る（輪が指令に遅れる分、早めに減速する）
    float b[2];
    for (int i = 0; i < 2; i++) b[i] = MINV[i][0] * m[0] + MINV[i][1] * m[1] + MINV[i][2] * m[2];
    float ex = tgtX - odo.x - T_LAG * (c * b[0] - s * b[1]), ey = tgtY - odo.y - T_LAG * (s * b[0] + c * b[1]);
    float d = sqrtf(ex * ex + ey * ey);
    if (d > POS_DEAD_MM) {
      // 速さ: 段の最高速、止まれる速さ √(2·減速·残り)、目標の近くは KPOS × 残り、のいちばん小さいもの
      float kp = cur.kpos ? fminf((float)cur.kpos, KPOS_MAX) : KPOS;
      float dec = fminf(L.dec, DEC_SAFE * accFor(-(c * ex + s * ey), s * ex - c * ey));
      float v = fminf(L.vmax, fminf(sqrtf(2.0f * dec * (d - POS_DEAD_MM)), kp * d));
      vdx = v * ex / d;
      vdy = v * ey / d;
    }
    stopHoldUntil = now + STOP_HOLD_MS;
  }
  // 指令の速さを、加速の上限で目標の速さへ近づける（向きを保ったまま、ベクトルで）
  float rate = go ? ((vdx * vdx + vdy * vdy) < (vcx * vcx + vcy * vcy) ? fminf(L.acc * DEC_GAIN, ACC_TOP) : L.acc) : STOP_MMPS2;
  float dvx = vdx - vcx, dvy = vdy - vcy;
  float dv = sqrtf(dvx * dvx + dvy * dvy);
  if (go) rate = fminf(rate, accFor(c * dvx + s * dvy, -s * dvx + c * dvy));  // 止める（go でない）ときは、いつでも強く
  float step = rate * dtS;
  if (dv > step) {
    dvx *= step / dv;
    dvy *= step / dv;
  }
  float wd = go ? constrain(-K_TH * odo.th, -OMEGA_MAX, OMEGA_MAX) : 0.0f;
  float dw = constrain(wd - vcw, -ALPHA_MAX * dtS, ALPHA_MAX * dtS);

  bool active = go || (canOutput() && (int32_t)(stopHoldUntil - now) > 0);
  if (!active) {
    vcx = vcy = vcw = 0;
    coastAll();
    return;
  }
  // オドメトリの座標の速さ → 機体の座標の速さ。向きは原点のとき（th = 0）に保つ
  float u0[3], u[3], umax = 0;
  wheelMmps(c * vcx + s * vcy, -s * vcx + c * vcy, vcw, u0);
  wheelMmps(c * (vcx + dvx) + s * (vcy + dvy), -s * (vcx + dvx) + c * (vcy + dvy), vcw + dw, u);
  float r = go ? stepRatio(u0, u, m, dtS) : 1.0f;
  vcx += dvx * r;
  vcy += dvy * r;
  vcw += dw;  // 向きを保つ分は縮めない
  wheelMmps(c * vcx + s * vcy, -s * vcx + c * vcy, vcw, u);
  for (int k = 0; k < 3; k++) umax = fmaxf(umax, fabsf(u[k]));
  float f = (umax > U_MAX) ? U_MAX / umax : 1.0f;
  for (int k = 0; k < 3; k++) spd[k].tgt = u[k] * f / mmPerCount;
  if (!go && restNow()) {
    stopHoldUntil = now;
    vcx = vcy = vcw = 0;
    coastAll();
    return;
  }
  for (int k = 0; k < 3; k++) {
    SpeedCtl& q = spd[k];
    q.acc = (q.tgt - q.last) / dtS;
    q.last = q.tgt;
    speedWheel(k, go, now, dtS);
  }
}

// ======== ESP-NOW ========

static void put16(uint8_t* b, uint16_t v) { memcpy(b, &v, 2); }
static void put32(uint8_t* b, uint32_t v) { memcpy(b, &v, 4); }
static void put64(uint8_t* b, uint64_t v) { memcpy(b, &v, 8); }
static void putf(uint8_t* b, float v) { memcpy(b, &v, 4); }

void onRecv(const uint8_t* mac, const uint8_t* d, int len) {
  int64_t t = esp_timer_get_time();  // 受けた瞬間（ESP32 の時計、µs）
  if (len < (int)CMD_LEN) return;
  if (d[0] != 'C' || d[1] != 'T' || d[2] != PROTO) return;
  if (haveRelay && memcmp(mac, relay, 6) != 0) return;  // 覚えた中継のほかは受けない
  if (!haveRelay && !relayPending) {
    memcpy(pendingMac, mac, 6);
    relayPending = true;
  }
  Cmd c;
  c.tRx = t;
  c.kind = d[3];
  c.flags = d[4];
  c.arm = d[5];
  c.level = d[6];
  c.odoSeq = d[7];
  memcpy(&c.seq, d + 8, 4);
  memcpy(&c.piMs, d + 12, 4);
  memcpy(&c.x, d + 16, 4);
  memcpy(&c.y, d + 20, 4);
  memcpy(&c.tArrive, d + 24, 2);
  c.kpos = d[26];
  c.led = d[27];
  rxCount = rxCount + 1;
  xQueueSend(cmdQ, &c, 0);  // 使うのは loop
}

void onSent(const uint8_t* mac, esp_now_send_status_t st) {
  (void)mac;
  if (st != ESP_NOW_SEND_SUCCESS) sendFail = sendFail + 1;
}

bool addPeer(const uint8_t* mac) {
  esp_now_peer_info_t p;
  memset(&p, 0, sizeof(p));
  memcpy(p.peer_addr, mac, 6);
  p.channel = CH;
  p.ifidx = WIFI_IF_STA;
  p.encrypt = false;
  return esp_now_add_peer(&p) == ESP_OK;
}

// 様子（52 バイト）:
//   'c' 's' 版 モード | 旗 | 止めた理由 | 段 | 始める | 番号 u32 | 受けた時刻 u64 | x f32 | y f32 | 向き f32（rad）| 電圧×100 u16 |
//   起動 ID u16 | 受けた数 u32 | 起動からの秒 u16 | 原点の番号 u8 | 信号の見張り u8（下）| 丸めた目標 x f32 | y f32
// 旗: bit0 始めた、bit1 指令が新しい、bit2 出せる（12V・電池）、bit3 出している、bit4 Bluetooth を休ませた、bit5 電池の注意、
//     bit6 電池切れ、bit7 目標を丸めた
// 信号の見張り: bit0〜2 輪0〜2 の位置が分からない（見込みで回している）、bit3〜5 輪0〜2 を残りの 1 本で数えている（位置は続いている）、
//     bit6〜7 最後に途切れた線（0 無い・不明、1 黄、2 緑、3 2 本とも変わっていた）
void sendStatus(const Cmd& c) {
  if (!haveRelay) return;
  uint8_t r[STA_LEN];
  memset(r, 0, sizeof(r));
  r[0] = 'c';
  r[1] = 's';
  r[2] = PROTO;
  r[3] = (uint8_t)mode;
  r[4] = (armed ? 0x01 : 0) | (cmdFresh ? 0x02 : 0) | (canOutput() ? 0x04 : 0) | (anyOutput() ? 0x08 : 0) |
         (btQuietDone ? 0x10 : 0) | (warned ? 0x20 : 0) | (cut ? 0x40 : 0) | (tgtClamped ? 0x80 : 0);
  r[5] = lastStop;
  r[6] = curLevel;
  r[7] = lastArm;
  put32(r + 8, c.seq);
  put64(r + 12, (uint64_t)c.tRx);
  putf(r + 20, odo.x);
  putf(r + 24, odo.y);
  putf(r + 28, odo.th);
  put16(r + 32, (uint16_t)lroundf(fmaxf(vFilt, 0) * 100));
  put16(r + 34, bootId);
  put32(r + 36, rxCount);
  put16(r + 40, (uint16_t)min<uint32_t>(millis() / 1000, 65535));
  r[42] = odoSeqSeen;
  r[43] = lastLine << 6;
  uint32_t t = millis();
  for (int k = 0; k < 3; k++) {
    if (wheels[k].split) r[43] |= 1 << k;
    if ((int32_t)(oneShowUntil[k] - t) > 0) r[43] |= 8 << k;
  }
  putf(r + 44, tgtX);
  putf(r + 48, tgtY);
  esp_now_send(relay, r, STA_LEN);
}

// 届いた指令を使う（loop の中）
void handleCmd(const Cmd& c, uint32_t now) {
  // 指令が届かなかった時間（自動で始めているときだけ記録に残す。モータの雑音で受け損ねていないかを見る）
  if (haveCmd && mode == MODE_AUTO && armed) {
    uint32_t gap = now - lastCmdMs;
    if (gap > pgapMaxWin) pgapMaxWin = gap;
    if (gap >= GAP_LOG_MS) {
      Serial.printf("Pi の指令が %lu ms 届かなかった（その前の強さ %d/%d/%d%%、loop の最長 %lu ms）\n", (unsigned long)gap,
                    dutyAtData[0], dutyAtData[1], dutyAtData[2], (unsigned long)loopMaxSinceData);
      if (gapLogged < GAP_LOG_MAX) {
        char extra[48];
        snprintf(extra, sizeof(extra), "%lu,%d,%d,%d,%lu", (unsigned long)gap, dutyAtData[0], dutyAtData[1], dutyAtData[2],
                 (unsigned long)loopMaxSinceData);
        queueEventX("pgap", extra);
        gapLogged++;
      }
    }
  }
  cur = c;
  haveCmd = true;
  lastCmdMs = now;
  if (mode == MODE_AUTO) {
    loopMaxSinceData = 0;
    for (int k = 0; k < 3; k++) dutyAtData[k] = wheels[k].braking ? 0 : wheels[k].dir * wheels[k].out / 10;
  }
  curLevel = min<int>(c.level, LEVEL_LIMIT);
  float x = isfinite(c.x) ? c.x : 0, y = isfinite(c.y) ? c.y : 0;
  tgtX = constrain(x, -AREA_MM[curLevel], AREA_MM[curLevel]);
  tgtY = constrain(y, -AREA_MM[curLevel], AREA_MM[curLevel]);
  tgtClamped = (tgtX != x) || (tgtY != y);

  if (mode == MODE_AUTO) {
    // Pi の「止める」
    if (c.flags & F_STOP) disarmBrake("Pi の「止める」", "pi_stop", ST_PI_STOP);
    // オドメトリの原点: 番号が変わったら、止まっているときだけ 0 にする（Pi が原点を決め直すとき）
    if (!odoSeqInit) {
      odoSeqSeen = c.odoSeq;
      odoSeqInit = true;
    } else if (c.odoSeq != odoSeqSeen && !armed && wheelsAtRest(now)) {
      resetOdoNow();
      odoSeqSeen = c.odoSeq;
      Serial.println("Pi の頼みで、オドメトリを 0 にした");
    }
    // 始める: 番号が変わったとき（中継役の BOOT ボタンを短く押した）。初めの値は覚えるだけ
    if (!armInit) {
      lastArm = c.arm;
      armInit = true;
    } else if (c.arm != lastArm) {
      lastArm = c.arm;
      if (armed) {
        // もう始めている
      } else if (!canOutput()) {
        Serial.println("始めない: 出せない状態（12V が無い、電池が少ない・電池切れ）");
      } else if (!wheelsAtRest(now)) {
        Serial.println("始めない: 輪が止まってから");
      } else {
        armed = true;
        lockRest = false;
        lockTries = 0;
        lastStop = ST_NONE;
        vcx = vcy = vcw = 0;
        queueEvent("arm");
        Serial.printf("始めた（段 %d、目標 右 %+.0f 前 %+.0f mm）\n", curLevel, tgtX, tgtY);
      }
    }
  }
  sendStatus(c);
}

// ======== 自動に入る ========

void enterAuto(uint32_t now) {
  mode = MODE_AUTO;
  quietBluetooth();
  resetOdoNow();
  for (int k = 0; k < 3; k++) spd[k].integ = 0;
  armed = false;
  armInit = false;
  odoSeqInit = false;
  queueEvent("auto");
  Serial.println("15 秒たっても DualSense がつながらないので、自動にした（Pi の指令で走る。中継役の BOOT ボタンを短く押すと始める）");
  Serial.println("オドメトリを 0 にした（ここが原点、いまの前が +Y）。Bluetooth の探すのと、つなぎを待つ窓を止める");
  (void)now;
}

// ======== シリアル ========

void printHelp() {
  Serial.println("自動: Pi の指令で走る。中継役の BOOT ボタンを短く押すと始め、指令が 0.25 秒届かない・止める仕組みで止まる");
  Serial.println("デバッグ（起動の 15 秒で DualSense がつながったとき）: L1 = デッドマン、左スティック = 動く、右スティックの左右 = 回る、"
                 "十字キーの上下 = 上限（250/450/650/900 mm/s）、□ = オドメトリを 0、△ = 位置を記録");
  Serial.println("シリアル: s 止める / w 値を 1 秒読まない / r count とオドメトリを 0 / d 記録 / e 記録を消す（2 回） / h 説明 / "
                 "x 輪2 の緑が切れたまね（USB だけ。もう一度で戻す）");
}

void handleSerial(uint32_t now) {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 's':
      case 'S':
        stopAndLatch("s を受けた", false, "serial_s", ST_SERIAL);
        break;
      case 'w':
      case 'W':
        muting = true;
        muteUntil = now + MUTE_MS;
        Serial.println("w: DualSense の値を 1 秒読まない");
        break;
      case 'r':
      case 'R':
        if (anyOutput() || armed) {
          Serial.println("r: 止まってから");
          break;
        }
        for (int k = 0; k < 3; k++) {
          wheels[k].total = 0;
          wheels[k].lastTotal = 0;
          wheels[k].odoLast = 0;
          odoBase[k] = 0;
        }
        resetSpeeds(now);
        odo = {0, 0, 0, 0};
        Serial.println("3輪の count とオドメトリを 0 に戻した");
        break;
      case 'd':
      case 'a':
        dumpLog();
        break;
      case 'e':
        eraseLog(now);
        break;
      case 'h':
        printHelp();
        break;
      case 'x':
        if (!simCut && pwr != PWR_NO12V) {
          Serial.println("x: 12V が来ているので受けない（USB だけのときに使う）");
          break;
        }
        setSimCut(!simCut);
        Serial.println(simCut ? "x: 輪2 の B 相（緑）が切れたまねをする。もう一度 x で戻す" : "x: 輪2 の数え方を元に戻した");
        break;
      default:
        break;
    }
  }
}

const char* batName() {
  if (pwr == PWR_NO12V) return "no12v";
  if (pwr == PWR_LOW) return "low";
  if (cut) return "cut";
  if (warned) return "warn";
  return "ok";
}

const char* modeName() {
  switch (mode) {
    case MODE_BOOT: return "boot";
    case MODE_DEBUG: return "debug";
    default: return "auto";
  }
}

// ======== setup・loop ========

void setup() {
  Serial.setTxBufferSize(2048);  // 表示で loop が待たないように
  Serial.begin(115200);
  delay(500);

  for (int k = 0; k < 3; k++) {
    Wheel& w = wheels[k];
    ledcSetup(w.chIn1, PWM_FREQ, PWM_BITS);
    ledcSetup(w.chIn2, PWM_FREQ, PWM_BITS);
    ledcWrite(w.chIn1, 0);
    ledcWrite(w.chIn2, 0);
    ledcAttachPin(w.in1Pin, w.chIn1);
    ledcAttachPin(w.in2Pin, w.chIn2);
  }
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  ledOk = ledBegin();

  for (int k = 0; k < 3; k++) setupEncoder(k);
  computeMinv();

  analogReadResolution(12);
  analogSetPinAttenuation(VBAT_PIN, ADC_11db);

  Preferences prefs;
  prefs.begin("robot", false);
  bootNo = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", bootNo);
  prefs.end();
  bootId = (uint16_t)(esp_random() & 0xffff);

  fsOk = LittleFS.begin(true);

  cmdQ = xQueueCreate(8, sizeof(Cmd));
  BP32.setup(&onConnected, &onDisconnected);
  BP32.enableVirtualDevice(false);

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);  // どこにもつながない。ESP-NOW を使うためだけに無線を起こす
  WiFi.disconnect();
  esp_wifi_set_channel(CH, WIFI_SECOND_CHAN_NONE);
  bool nowOk = esp_now_init() == ESP_OK;
  if (nowOk) {
    esp_now_register_recv_cb(onRecv);
    esp_now_register_send_cb(onSent);
  }

  Serial.printf("robot（起動 %lu 回目）: 機体のファーム。15 秒 DualSense を待ち、つながればデバッグ、つながらなければ自動\n",
                (unsigned long)bootNo);
  Serial.printf("ESP-NOW: %s。ch %u、この ESP32 の MAC %s\n", nowOk ? "使える" : "起こせなかった", CH, WiFi.macAddress().c_str());
  Serial.printf("自動のロック保護・信号の途切れの保護: 1 秒休んで自分で再開する（続けて %d 回まで。そのあとは BOOT 待ち）\n", LOCK_RETRY);
  Serial.println("エンコーダの信号が 1 本変わらなくなったら、残りの 1 本で数え続ける");
  Serial.printf("目で見る LED の版（2026-12-30）。LED %s。走り: KS %.0f、KPOS %.0f、段 3 は %.0f mm/s、加速は前へ %.0f・右へ %.0f・手前へ %.0f・左へ %.0f mm/s²\n", ledOk ? "使える" : "起こせなかった", KS, KPOS,
                LEVELS[3].vmax, accFor(0, 1), accFor(1, 0), accFor(0, -1), accFor(-1, 0));
  Serial.printf("自動の範囲: 目標を ±%.0f mm に丸める、±%.0f mm の外へ出たら止める（段 0〜2。段 3 は ±%.0f・±%.0f mm、段 4 は ±%.0f・±%.0f mm）。段の上限 %d\n",
                AREA_MM[0], AREA_OUT_MM[0], AREA_MM[3], AREA_OUT_MM[3], AREA_MM[4], AREA_OUT_MM[4], LEVEL_LIMIT);
  printHelp();
  if (fsOk) {
    Serial.printf("Flash の記録: 使っている %u / %u バイト\n", (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
  } else {
    Serial.println("Flash の記録が使えない（記録しないで動く）");
  }
  Serial.println("デバッグにするなら、いま DualSense の PS ボタンを押す（15 秒以内）");

  uint32_t now = millis();
  sampleVbat(now);
  resetSpeeds(now);
  lastCtl = now;
  lastOne = now;
  bootStart = now;
}

void loop() {
  static uint32_t lastPrint = 0;
  static uint32_t lastNag = 0;
  static uint32_t lastAutoPrint = 0;
  static uint32_t gapWindowStart = 0;
  static uint32_t lastLoopT = 0;

  BP32.update();
  uint32_t now = millis();
  if (lastLoopT != 0) {
    uint32_t dl = now - lastLoopT;
    if (dl > loopMaxSinceData) loopMaxSinceData = dl;
    if (dl > loopMaxWin) loopMaxWin = dl;
  }
  lastLoopT = now;
  for (int k = 0; k < 3; k++) {
    updateEncoder(k);
  }
  if (now - lastOne >= ONE_TICK_MS) stepOneLine(now);
  watchPins();
  for (int k = 0; k < 3; k++) {
    Wheel& w = wheels[k];
    if (w.total < w.winMin) w.winMin = w.total;
    if (w.total > w.winMax) w.winMax = w.total;
  }
  odoUpdate();

  if (now - lastVSample >= V_SAMPLE_MS) {
    sampleVbat(now);
    updatePower(now);
    if (simCut && pwr != PWR_NO12V) {
      setSimCut(false);
      Serial.println("x: 12V が来たので、輪2 の数え方を元に戻した");
    }
  }

  // 起動の 15 秒
  if (mode == MODE_BOOT && now - bootStart >= BOOT_WAIT_MS) enterAuto(now);

  // 中継を覚える
  if (relayPending && !haveRelay) {
    if (addPeer(pendingMac)) {
      memcpy(relay, pendingMac, 6);
      haveRelay = true;
      Serial.printf("中継を覚えた: %02X:%02X:%02X:%02X:%02X:%02X\n", relay[0], relay[1], relay[2], relay[3], relay[4], relay[5]);
    }
    relayPending = false;
  }
  // 届いた指令
  Cmd c;
  while (xQueueReceive(cmdQ, &c, 0) == pdTRUE) handleCmd(c, now);
  cmdFresh = haveCmd && (now - lastCmdMs <= WATCHDOG_MS);

  if (muting && (int32_t)(now - muteUntil) >= 0) {
    muting = false;
    Serial.println("w: 値を読むのに戻した");
  }
  readPad(now);
  handleSerial(now);

  // 指令ウォッチドッグ（DualSense も Pi の指令も同じ 0.25 秒）
  bool fresh = (pad != nullptr) && haveData && (now - lastData <= WATCHDOG_MS);
  if (mode == MODE_DEBUG && pad && !fresh && ready) {
    char why[128];
    snprintf(why, sizeof(why), "ウォッチドッグ（DualSense の値が %lu ms 届かない）", (unsigned long)(now - lastData));
    stopAndLatch(why, false, "watchdog", ST_WATCHDOG_DS);
  }
  if (mode == MODE_AUTO && armed && !cmdFresh) {
    char why[96];
    snprintf(why, sizeof(why), "Pi の指令が %lu ms 届かない", (unsigned long)(now - lastCmdMs));
    disarmBrake(why, "watchdog_pi", ST_WATCHDOG_PI);
  }
  // 指令が途切れたら、「始める」と「原点」の番号は次に届いた値を覚え直す
  // （Pi のプログラムを起動し直すと番号が 0 から始まる。違う番号を「押した」と取り違えて始めたり、原点を消したりしないように）
  if (mode == MODE_AUTO && haveCmd && !cmdFresh && (armInit || odoSeqInit)) {
    armInit = false;
    odoSeqInit = false;
    Serial.println("Pi の指令が途切れた。次に届いた「始める」「原点」の番号を覚え直す");
  }
  // 範囲の外
  if (mode == MODE_AUTO && armed && (fabsf(odo.x) > AREA_OUT_MM[curLevel] || fabsf(odo.y) > AREA_OUT_MM[curLevel])) {
    char why[96];
    snprintf(why, sizeof(why), "範囲の外（右 %+.0f 前 %+.0f mm）", odo.x, odo.y);
    disarmBrake(why, "area", ST_AREA);
  }
  if (!canOutput() && anyOutput()) stopAll();
  if (mode == MODE_AUTO) serviceLockRest(now);

  // デバッグ: スティックを中央に戻したら出せるようにする
  if (mode == MODE_DEBUG && !ready && fresh && canOutput()) {
    if (sticksCentered()) {
      ready = true;
      Serial.println("準備よし（L1 を押しながら左スティックで走る）");
    } else if (now - lastNag >= 2000) {
      Serial.println("スティックを中央に戻すまで出さない");
      lastNag = now;
    }
  }

  bool ctlTick = (now - lastCtl >= CTL_MS);
  float dtS = 0;
  if (ctlTick) {
    dtS = fminf((now - lastCtl) / 1000.0f, 0.05f);
    lastCtl = now;
    updateSpeeds(now);
    if (mode == MODE_DEBUG) {
      driveStep(ready && fresh && l1 && canOutput(), now, dtS);
    } else if (mode == MODE_AUTO) {
      autoStep(now, dtS);
    } else {
      coastAll();
    }
  }
  if (anyOutput()) lastOutputMs = now;

  // 0.1 秒ごと: エンコーダの速さ、保護の判定、表示
  if (now - lastPrint >= 100) {
    int32_t span = (int32_t)(now - lastPrint);
    for (int k = 0; k < 3; k++) {
      Wheel& w = wheels[k];
      int32_t prevCount = w.winCount;
      w.winCount = w.total - w.lastTotal;
      w.winEdges = edgeAcc[k];
      edgeAcc[k] = 0;
      int32_t winSpan = w.winMax - w.winMin;
      w.winMin = w.winMax = w.total;
      w.cps = w.winCount * 1000 / span;
      w.lastTotal = w.total;
      if (!w.edgeChecked && !simCut && (int32_t)(now - oneShowUntil[k]) > 0 && abs(w.winCount) >= 50) {
        w.edgeChecked = true;
        if (w.winEdges * 2 < abs(w.winCount)) {
          char code[16];
          snprintf(code, sizeof(code), "noedge%d", k);
          Serial.printf("輪%d: 信号の見張りが変わり目を数えていない（count %ld、変わり目 %ld）。見張りは働かない\n", k,
                        (long)w.winCount, (long)w.winEdges);
          queueEvent(code);
        }
      }
      // 1 本が変わらない印（split）は、力を出していて変わり目が来ている輪だけに付け、そうでなくなったら外す。
      // 止まった輪も、センサの境目で揺れると当たる。印のあいだは見込みの強さでしか回さないので、残しておくと
      // 弱くて回りだせず、始め直してもロック保護で止まり続ける（2026-12-28、輪2 と輪0）
      SpeedCtl& sc = spd[k];
      bool moving = w.out > 0 && w.winEdges >= SPLIT_EDGES;
      bool bad = moving && winSpan <= SPLIT_SPAN;
      bool good = !moving || 2 * abs(w.winCount) >= w.winEdges;
      if (bad && w.badRuns == 0 && !w.split) sc.hold = fabsf(sc.integWin);
      w.badRuns = bad ? w.badRuns + 1 : 0;
      w.deadRuns = bad ? w.deadRuns + 1 : max(0, w.deadRuns - 1);
      bool turned = abs(prevCount) >= SPLIT_TURN;
      if (w.split ? good : (bad && (turned || w.badRuns >= SPLIT_RUNS))) {
        w.split = bad;
        if (bad) {
          sc.integ = 0;
        } else {
          sc.integ = (sc.tgt >= 0 ? 1 : -1) * sc.hold;
          sc.hold = 0;
        }
        Serial.printf(bad ? "輪%d: エンコーダの信号が 1 本変わらない（0.1 秒で変わり目 %ld、count %+ld、幅 %ld）。見込みだけで回す\n"
                          : "輪%d: 信号が 1 本変わらない印を外した（0.1 秒で変わり目 %ld、count %+ld、幅 %ld）。ふつうの制御に戻す\n",
                      k, (long)w.winEdges, (long)w.winCount, (long)winSpan);
        if (splitLogged < SPLIT_LOG_MAX) {
          char code[16];
          snprintf(code, sizeof(code), bad ? "split%d" : "back%d", k);
          queueEvent(code);
          splitLogged++;
        }
      }
    }
    lastPrint = now;
    for (int k = 0; k < 3; k++) spd[k].integWin = spd[k].integ;

    for (int k = 0; k < 3; k++) {
      if (!checkWheelStop(k, now)) continue;
      break;
    }

    if (now - gapWindowStart >= 1000) {
      maxGap = gapThisWindow;
      gapThisWindow = 0;
      gapWindowStart = now;
    }

    if (mode == MODE_DEBUG && pad) {
      Serial.printf("mode:debug,L1:%d,stick:%d/%d/%d,max_mmps:%d,duty:%d/%d/%d,v:%.2f,bat:%s,gap:%lu,ready:%d,odo:%.0f/%.0f/%.1f\n",
                    l1 ? 1 : 0, (int)lroundf(sx * 100), (int)lroundf(sy * 100), (int)lroundf(rot * 100),
                    (int)DRIVE_MMPS[presetIdx], wheels[0].dir * wheels[0].out / 10, wheels[1].dir * wheels[1].out / 10,
                    wheels[2].dir * wheels[2].out / 10, vFilt, batName(), (unsigned long)maxGap, ready ? 1 : 0, odo.x, odo.y,
                    deg(odo.th));
    } else if (now - lastAutoPrint >= 500) {
      Serial.printf("mode:%s,armed:%d,fresh:%d,stop:%u,lv:%u,tgt:%.0f/%.0f,odo:%.0f/%.0f/%.1f,duty:%d/%d/%d,v:%.2f,bat:%s,rx:%lu,"
                    "pgap:%lu,loop:%lu,bt:%s\n",
                    modeName(), armed ? 1 : 0, cmdFresh ? 1 : 0, (unsigned)lastStop, (unsigned)curLevel, tgtX, tgtY, odo.x, odo.y,
                    deg(odo.th), wheels[0].dir * wheels[0].out / 10, wheels[1].dir * wheels[1].out / 10,
                    wheels[2].dir * wheels[2].out / 10, vFilt, batName(), (unsigned long)rxCount, (unsigned long)pgapMaxWin,
                    (unsigned long)loopMaxWin, btQuietDone ? "quiet" : (uni_bt_enable_new_connections_is_enabled() ? "scan" : "noscan"));
      pgapMaxWin = 0;
      loopMaxWin = 0;
      lastAutoPrint = now;
    }
  }

  flushEvents();
  if (warned && !cut && now - lastWarnRumble >= WARN_REPEAT_MS) {
    rumblePulses(2);
    lastWarnRumble = now;
  }
  serviceRumble(now);
  updateLightbar();
  updateLed(now);
  delay(mode == MODE_AUTO ? 1 : 5);  // 自動は指令をすぐ使うため
}
