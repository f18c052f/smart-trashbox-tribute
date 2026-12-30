// 目で見る合図の LED（基板の J10 につないだ WS2812B のテープ、8 個まで）。
// 送り方は RMT（ESP32 の、決まった形の信号を作る部品）。
//   色を選ぶ所（ledPick・ledColor）は Arduino に頼らないので、開発PC で試せる（firmware/drive_sim/led_test.cpp）。
//
// 決めごと:
//   - 12V が来て 1 秒たつまで信号を出さない（U6 と LED に電源が無いとき、GPIO27 は L のまま）。
//   - 暗めにする（カメラの赤外線の画にも写るため）。受けに走るあいだは点滅させない。
//   - 電池と、止める仕組みで止めた印は、Pi の頼みより先。Pi が動いていなくても、機体だけで出せる。
#pragma once
#include <stdint.h>

// Pi が指令で頼む番号（proto.py の LED_*）。0 は頼みなし（古い Pi のプログラム）
enum LedNo : uint8_t {
  LED_NONE = 0,
  LED_PREP = 1,   // 準備中・座標合わせ: 青、ゆっくり点滅
  LED_WAIT = 2,   // 始めるのを待っている・止めた: 黄
  LED_READY = 3,  // 投げてよい: 緑
  LED_RUN = 4,    // 受けに走っている: 白
  LED_COME = 5,   // 「来て」を見分けた: 紫
  LED_AWAY = 6,   // 「離れて」を見分けた: 橙
  LED_FAULT = 7   // 異常・電池切れ: 赤、点滅
};
const uint8_t LED_NO_MAX = 7;
const uint8_t LED_SHOW = 0x80;  // これを足した番号は、機体の様子によらずそのまま出す（色を見る試し）

struct LedIn {
  bool boot, debug;   // 起動の 15 秒、DualSense で動かしている
  bool batBad;        // 電池が少なくて出せない・電池切れ
  bool armed;         // 始めている
  bool stopped;       // 止める仕組みで止めたあと（Pi の「止める」は入らない）、またはロック保護で休んでいる
  bool haveCmd;       // Pi の指令を 1 度でも受けた
  bool fresh;         // Pi の指令が届いている
  uint8_t ask;        // Pi が頼む番号
};

inline uint8_t ledPick(const LedIn& s) {
  if (s.batBad) return LED_FAULT;
  if (s.boot) return LED_PREP;
  if (s.debug) return LED_WAIT;
  if (s.fresh && (s.ask & LED_SHOW)) {
    uint8_t n = s.ask & ~LED_SHOW;
    return n <= LED_NO_MAX ? n : (uint8_t)LED_NONE;
  }
  uint8_t ask = s.fresh && s.ask <= LED_NO_MAX ? s.ask : (uint8_t)LED_NONE;
  if (s.stopped && ask != LED_PREP) return LED_FAULT;  // 座標合わせをやり直しているあいだは、準備中の色
  if (!s.fresh) return s.haveCmd ? LED_WAIT : LED_PREP;  // Pi がまだ起きていない / Pi のプログラムが終わった
  if (ask == LED_NONE) return s.armed ? LED_READY : LED_WAIT;
  if (!s.armed && (ask == LED_READY || ask == LED_RUN || ask == LED_COME || ask == LED_AWAY)) return LED_WAIT;  // 動けないのに「投げてよい」と出さない
  return ask;
}

// 赤・緑・青（0〜255）。色ごとの合計をそろえ、変わり目の明るさの差を小さくする
const uint8_t LED_RGB[LED_NO_MAX + 1][3] = {
  {0, 0, 0}, {0, 0, 72}, {40, 32, 0}, {0, 72, 0}, {24, 24, 24}, {34, 0, 38}, {62, 10, 0}, {72, 0, 0}};

// いま出す色。点滅の消えているあいだは 0
inline void ledColor(uint8_t no, uint32_t now, uint8_t rgb[3]) {
  bool on = no == LED_PREP ? now % 1600 < 800 : no == LED_FAULT ? now % 500 < 250 : true;
  for (int c = 0; c < 3; c++) rgb[c] = on && no <= LED_NO_MAX ? LED_RGB[no][c] : 0;
}

const int LED_NUM = 8;            // J10 につなぐのは 8 個まで（短いテープでも 8 個ぶん送る）
const float LED_BUDGET_MA = 400;  // 合計の上限
inline float ledMa(const uint8_t rgb[3]) { return LED_NUM * (1.0f + (rgb[0] + rgb[1] + rgb[2]) / 255.0f * 20.0f); }

#ifdef ARDUINO
#include <driver/rmt.h>

const int LED_DATA_PIN = 27;  // LED_GPIO（R17 で GND へ引いてある）→ U6 → J10
const rmt_channel_t LED_RMT = RMT_CHANNEL_0;
const uint16_t LED_T0H = 16, LED_T0L = 34, LED_T1H = 32, LED_T1L = 18;  // 1 tick = 25ns
const uint32_t LED_AGAIN_MS = 500;  // 色が変わらなくても送り直す間隔（1 回化けても元に戻るように）

inline bool ledBegin() {
  rmt_config_t cfg = RMT_DEFAULT_CONFIG_TX((gpio_num_t)LED_DATA_PIN, LED_RMT);
  cfg.clk_div = 2;
  cfg.mem_block_num = 4;  // 256 項目。8 個 × 24 ビット = 192 が全部入るので、送っているあいだ割り込みで足さなくてよい
  cfg.tx_config.idle_output_en = true;
  cfg.tx_config.idle_level = RMT_IDLE_LEVEL_LOW;
  return rmt_config(&cfg) == ESP_OK && rmt_driver_install(LED_RMT, 0, 0) == ESP_OK;
}

// loop から毎回呼ぶ。送り終わりは待たない（1 回 0.24ms ぶんを RMT に渡すだけ）。power: 12V が来て 1 秒たった
inline void ledStep(bool ok, bool power, uint8_t no, uint32_t now) {
  static uint8_t was[3] = {0, 0, 0};
  static uint32_t last = 0;
  static bool sent = false;
  static rmt_item32_t items[LED_NUM * 24];
  if (!ok) return;
  if (!power) {
    sent = false;
    return;
  }
  uint8_t rgb[3];
  ledColor(no, now, rgb);
  bool same = sent && rgb[0] == was[0] && rgb[1] == was[1] && rgb[2] == was[2];
  if (now - last < (same ? LED_AGAIN_MS : 5) && sent) return;
  if (rmt_wait_tx_done(LED_RMT, 0) != ESP_OK) return;
  const uint8_t grb[3] = {rgb[1], rgb[0], rgb[2]};
  int k = 0;
  for (int i = 0; i < LED_NUM; i++) {
    for (int c = 0; c < 3; c++) {
      for (int bit = 7; bit >= 0; bit--) {
        bool one = grb[c] & (1 << bit);
        items[k].level0 = 1;
        items[k].duration0 = one ? LED_T1H : LED_T0H;
        items[k].level1 = 0;
        items[k].duration1 = one ? LED_T1L : LED_T0L;
        k++;
      }
    }
  }
  if (rmt_write_items(LED_RMT, items, k, false) != ESP_OK) return;
  for (int c = 0; c < 3; c++) was[c] = rgb[c];
  last = now;
  sent = true;
}
#endif
