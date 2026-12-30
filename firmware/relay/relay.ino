// relay: 固定側の中継。Pi（試しでは開発PC）と USB でつなぎ、機体の ESP32 と ESP-NOW でやりとりする。
//
// ESP-NOW は ESP32 どうしが直接やりとりする無線で、ルータにも、どのネットワークにもつながない。
// Wi-Fi の無い所でも動き、混んだネットワークの遅れも受けないので、固定側から機体への指令はこの形で送る。
// 中身は見ずに運ぶだけ。
//
// シリアル（921600 baud）の 1 かたまり:
//   A5 5A | 長さ n | 種類 | 中身（n-1 バイト） | CRC-8
//   長さ n は種類と中身のバイト数。CRC-8（多項式 0x07、初めは 0）は長さから中身の終わりまで。
// 種類（PC → 中継）: 1 = 中身を機体へ送る、2 = 中継の様子を聞く
// 種類（中継 → PC）: 1 = 機体から届いた（中身の頭 1 バイトは受けた強さ RSSI dBm、残りが機体の送ったもの）
//                   2 = 中継の様子（1 秒ごとと、聞かれたとき。下の sendStatus）
//                   3 = BOOT ボタン。中身は 種類 u8（1 = 短く押した、2 = 3 秒長押しした）| 押した回数 u16
//
// BOOT ボタン（GPIO0）: 動いているあいだは、ふつうのボタンとして読める（押したまま電源を入れたときだけ書き込み待ちになる）。
//   短く押す（1.5 秒未満で離す）→ 種類 3 の「1」。Pi はこれで機体に「始める」を送る。LED が 1 回消える。
//   3 秒押し続ける → 種類 3 の「2」（離すのを待たずに 1 回だけ）。Pi はこれで機体を止めてから自分を切る。LED が 2 秒速く点滅する。
//
// 相手: 機体から最初に届いたときの送り元を覚え、そのあとはその 1 台とだけやりとりする（覚えるまでは全員あてで送る）。
// 機体へ送るものは大文字、機体から返るものは小文字で始める決まりにする（ほかの ESP-NOW を拾わないため）。
// チャンネルは機体（../robot/）と同じにする。
//
// ボード: esp32（Espressif）の ESP32 Dev Module。Bluetooth は使わないので esp32_bluepad32 ではない。
// 何もつながない予備の ESP32 で使う。GPIO は青い LED（GPIO2。機体を覚えたら点く）と BOOT ボタン（GPIO0）だけ。

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

const uint8_t CH = 1;           // 機体と同じ
const uint32_t BAUD = 921600;
const int LED_PIN = 2;
const size_t MAX_AIR = 64;      // 運ぶ中身の最長（ESP-NOW は 250 まで送れるが、指令は 40 バイトほど）
const uint8_t T_DATA = 1, T_STATUS = 2, T_BUTTON = 3;
const int BTN_PIN = 0;               // BOOT ボタン（押すと L）
const uint32_t BTN_DEBOUNCE_MS = 30;
const uint32_t BTN_SHORT_MS = 1500;  // これより短く押して離したら「短く」
const uint32_t BTN_LONG_MS = 3000;   // これだけ押し続けたら「長く」
const uint8_t BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

struct Item {
  uint8_t len;
  int8_t rssi;
  uint8_t d[MAX_AIR];
};
QueueHandle_t q;

// 無線のタスクと loop の両方から触る値
volatile uint32_t nOk = 0, nFail = 0, nRx = 0, nDrop = 0;
volatile bool havePeer = false, peerPending = false;
uint8_t peer[6], pendingMac[6];
uint32_t nSent = 0, nBad = 0;
uint16_t nPress = 0;
uint32_t ledUntil = 0;   // この時刻まで、LED をボタンの合図に使う
uint8_t ledPattern = 0;  // 1 = 消す、2 = 速く点滅

static uint8_t crc8(uint8_t c, const uint8_t* p, size_t n) {
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

static void put32(uint8_t* b, uint32_t v) { memcpy(b, &v, 4); }

void writeFrame(uint8_t type, const uint8_t* a, size_t na, const uint8_t* b, size_t nb) {
  uint8_t buf[4 + 1 + MAX_AIR + 2];
  size_t n = 1 + na + nb;  // 種類と中身
  buf[0] = 0xA5;
  buf[1] = 0x5A;
  buf[2] = (uint8_t)n;
  buf[3] = type;
  if (na) memcpy(buf + 4, a, na);
  if (nb) memcpy(buf + 4 + na, b, nb);
  buf[3 + n] = crc8(0, buf + 2, n + 1);
  Serial.write(buf, n + 4);
}

void sendStatus() {
  // 版 | 旗（bit0 機体を覚えた）| チャンネル | 0 | 送った | 届いた（ACK あり）| 届かなかった（ACK なし）| 機体から受けた | 受けたが捨てた | 壊れたかたまり | 機体の MAC
  uint8_t s[34];
  memset(s, 0, sizeof(s));
  s[0] = 1;
  s[1] = havePeer ? 1 : 0;
  s[2] = CH;
  put32(s + 4, nSent);
  put32(s + 8, nOk);
  put32(s + 12, nFail);
  put32(s + 16, nRx);
  put32(s + 20, nDrop);
  put32(s + 24, nBad);
  if (havePeer) memcpy(s + 28, peer, 6);
  writeFrame(T_STATUS, s, sizeof(s), nullptr, 0);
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

void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len < 1 || len > (int)MAX_AIR) return;
  if (data[0] < 'a' || data[0] > 'z') return;
  if (havePeer && memcmp(info->src_addr, peer, 6) != 0) return;  // 覚えた機体のほかは受けない
  if (!havePeer && !peerPending) {
    memcpy(pendingMac, info->src_addr, 6);
    peerPending = true;
  }
  Item it;
  it.len = (uint8_t)len;
  it.rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
  memcpy(it.d, data, len);
  if (xQueueSend(q, &it, 0) == pdTRUE) {
    nRx = nRx + 1;
  } else {
    nDrop = nDrop + 1;
  }
}

void onSent(const esp_now_send_info_t* info, esp_now_send_status_t st) {
  (void)info;
  if (st == ESP_NOW_SEND_SUCCESS) {
    nOk = nOk + 1;
  } else {
    nFail = nFail + 1;
  }
}

void handle(uint8_t type, const uint8_t* p, size_t n) {
  if (type == T_DATA && n >= 1 && p[0] >= 'A' && p[0] <= 'Z') {
    esp_now_send(havePeer ? peer : BCAST, p, n);
    nSent++;
  } else if (type == T_STATUS) {
    sendStatus();
  }
}

// シリアルのかたまりを 1 バイトずつ読む
enum RxState { S_SYNC0, S_SYNC1, S_LEN, S_BODY, S_CRC };
RxState st = S_SYNC0;
uint8_t rbuf[1 + MAX_AIR];
uint8_t rlen = 0, rpos = 0;

void feed(uint8_t b) {
  switch (st) {
    case S_SYNC0:
      if (b == 0xA5) st = S_SYNC1;
      break;
    case S_SYNC1:
      st = (b == 0x5A) ? S_LEN : (b == 0xA5 ? S_SYNC1 : S_SYNC0);
      break;
    case S_LEN:
      if (b < 1 || b > sizeof(rbuf)) {
        nBad++;
        st = S_SYNC0;
      } else {
        rlen = b;
        rpos = 0;
        st = S_BODY;
      }
      break;
    case S_BODY:
      rbuf[rpos++] = b;
      if (rpos == rlen) st = S_CRC;
      break;
    case S_CRC:
      if (crc8(crc8(0, &rlen, 1), rbuf, rlen) == b) {
        handle(rbuf[0], rbuf + 1, rlen - 1);
      } else {
        nBad++;
      }
      st = S_SYNC0;
      break;
  }
}

void sendButton(uint8_t kind) {
  nPress++;
  uint8_t b[3] = {kind, (uint8_t)(nPress & 0xff), (uint8_t)(nPress >> 8)};
  writeFrame(T_BUTTON, b, sizeof(b), nullptr, 0);
}

// BOOT ボタンを読む（loop ごと）
void readButton(uint32_t now) {
  static bool stable = false, last = false, longSent = false;
  static uint32_t changedAt = 0, downAt = 0;
  bool raw = digitalRead(BTN_PIN) == LOW;
  if (raw != last) {
    last = raw;
    changedAt = now;
  }
  if (now - changedAt < BTN_DEBOUNCE_MS || raw == stable) {
    if (stable && !longSent && now - downAt >= BTN_LONG_MS) {
      longSent = true;
      sendButton(2);
      ledPattern = 2;
      ledUntil = now + 2000;
    }
    return;
  }
  stable = raw;
  if (stable) {
    downAt = now;
    longSent = false;
  } else if (!longSent && now - downAt < BTN_SHORT_MS) {
    sendButton(1);
    ledPattern = 1;
    ledUntil = now + 300;
  }
}

void updateLed(uint32_t now) {
  if ((int32_t)(ledUntil - now) > 0) {
    digitalWrite(LED_PIN, ledPattern == 1 ? (havePeer ? LOW : HIGH) : ((now % 100) < 50 ? HIGH : LOW));
  } else {
    digitalWrite(LED_PIN, havePeer ? HIGH : LOW);
  }
}

void setup() {
  Serial.setRxBufferSize(1024);
  Serial.begin(BAUD);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BTN_PIN, INPUT_PULLUP);
  q = xQueueCreate(32, sizeof(Item));

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);              // どこにもつながない。ESP-NOW を使うためだけに無線を起こす
  esp_wifi_set_ps(WIFI_PS_NONE);    // 省電力を切る（Bluetooth を使わないので切れる）
  esp_wifi_set_channel(CH, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    while (true) {  // 起こせなければ LED を速く点滅させ続ける
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(100);
    }
  }
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  addPeer(BCAST);
}

void loop() {
  static uint32_t lastStatus = 0;

  if (peerPending && !havePeer) {
    if (addPeer(pendingMac)) {
      memcpy(peer, pendingMac, 6);
      havePeer = true;
    }
    peerPending = false;
  }

  while (Serial.available()) feed((uint8_t)Serial.read());

  Item it;
  while (xQueueReceive(q, &it, 0) == pdTRUE) {
    uint8_t r = (uint8_t)it.rssi;
    writeFrame(T_DATA, &r, 1, it.d, it.len);
  }

  uint32_t now = millis();
  if (now - lastStatus >= 1000) {
    sendStatus();
    lastStatus = now;
  }
  readButton(now);
  updateLed(now);
  // 待たずに回し続ける（届いたものをすぐ運ぶため。無線は別のコアで動く）
}
