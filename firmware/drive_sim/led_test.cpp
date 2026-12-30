// led.h の色の選び方を開発PC で確かめる（run.sh が流す）
#include "led.h"
#include <cstdio>

int main() {
  int bad = 0;
  auto chk = [&](const char* name, LedIn s, int want) {
    int got = ledPick(s);
    bad += got != want;
    printf("  LED %s: %d %s\n", name, got, got == want ? "○" : "×");
  };
  //                 boot debug bat armed stop have fresh ask
  chk("起動の 15 秒", {1, 0, 0, 0, 0, 0, 0, 0}, LED_PREP);
  chk("Pi がまだ起きていない", {0, 0, 0, 0, 0, 0, 0, 0}, LED_PREP);
  chk("Pi のプログラムが終わった", {0, 0, 0, 0, 0, 1, 0, LED_READY}, LED_WAIT);
  chk("座標合わせ", {0, 0, 0, 1, 0, 1, 1, LED_PREP}, LED_PREP);
  chk("始めるのを待っている", {0, 0, 0, 0, 0, 1, 1, LED_WAIT}, LED_WAIT);
  chk("始めていないのに緑を頼まれた", {0, 0, 0, 0, 0, 1, 1, LED_READY}, LED_WAIT);
  chk("投げてよい", {0, 0, 0, 1, 0, 1, 1, LED_READY}, LED_READY);
  chk("受けに走っている", {0, 0, 0, 1, 0, 1, 1, LED_RUN}, LED_RUN);
  chk("来て", {0, 0, 0, 1, 0, 1, 1, LED_COME}, LED_COME);
  chk("離れて", {0, 0, 0, 1, 0, 1, 1, LED_AWAY}, LED_AWAY);
  chk("止める仕組みで止めた", {0, 0, 0, 0, 1, 1, 1, LED_WAIT}, LED_FAULT);
  chk("指令が途切れて止めた", {0, 0, 0, 0, 1, 1, 0, LED_RUN}, LED_FAULT);
  chk("止めたあとの座標合わせ", {0, 0, 0, 0, 1, 1, 1, LED_PREP}, LED_PREP);
  chk("電池切れ", {0, 0, 1, 0, 1, 1, 1, LED_RUN}, LED_FAULT);
  chk("起動のとき電池が少ない", {1, 0, 1, 0, 0, 0, 0, 0}, LED_FAULT);
  chk("古い Pi のプログラム", {0, 0, 0, 1, 0, 1, 1, 0}, LED_READY);
  chk("知らない番号", {0, 0, 0, 1, 0, 1, 1, 99}, LED_READY);
  chk("色を見る試し", {0, 0, 0, 0, 0, 1, 1, LED_SHOW | LED_RUN}, LED_RUN);
  for (int n = 0; n <= LED_NO_MAX; n++) {
    float ma = ledMa(LED_RGB[n]);
    bad += ma > LED_BUDGET_MA;
    printf("  LED 色 %d: %.0fmA %s\n", n, ma, ma <= LED_BUDGET_MA ? "○" : "×");
  }
  uint8_t c[3];
  for (int n = LED_WAIT; n <= LED_AWAY; n++)
    for (uint32_t t = 0; t < 3000; t += 50) {
      ledColor(n, t, c);
      bad += !(c[0] || c[1] || c[2]);  // 点滅しない
    }
  printf(bad ? "  LED: × %d\n" : "  LED: 終わり\n", bad);
  return bad != 0;
}
