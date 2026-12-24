// レイノルズの実験装置 M5Stack Core2(B室)流量・レイノルズ数表示
// 水流センサ(ZJ-S201 = YF-S201同等品)のパルスを数えて、流量 → 観察管の中の流速 → レイノルズ数を出す。
// 層流(Re < 2300)は画面全体を緑、乱流は赤。
// バルブはお客さんが回すので、水が止まっている時は「バルブを回してね」と出す。
//
// 配線: Port A(Grove)の黄=G32に水流センサの信号、黒=GND、赤=5Vをセンサの電源に。白(G33)は使わない。
// センサの信号は5Vまで上がる(センサ内部に5Vプルアップあり、2026-10-21テスター測定)ので、
// 黄線とG32の間にショットキーダイオード(1N5817〜5819、帯=センサ側)を入れる。G32は内蔵プルアップON。
//
// M5Stackは縦置き(ポートのある側面を上)。画面の向きは DISPLAY_ROTATION で合わせる。
//
// 動作確認モード(SELF_TEST): センサがつながっていなくても、流量を 0 → 9 L/分 → 0 とゆっくり
// 変えたつもりで画面を動かす。本物のパルスが1回でも来たら自動で止まる。

#include <M5Unified.h>
#include "driver/gpio.h"

const int PIN_FLOW = 32;  // Port A 黄

// ---------------------------------------------------------------- ここで変える数字
// 水流センサ: YF-S201系の公称値は「周波数[Hz] = 7.5 × 流量[L/分]」(=1Lあたり450パルス)。
// 個体差が大きいので、通水テストでバケツ+時計で測って合わせる(例: 1分で2.0L流れた時に画面が2.4L/分なら 7.5×2.4/2.0)
const float PULSE_HZ_PER_LPM = 7.5;

// 観察管(アクリルパイプ #74)の内径。Reはこの太さで計算する(センサ側のホースΦ15ではない)
const float PIPE_ID_MM = 25.9;  // 2026-10-26実測: 25.69〜26.07、平均25.9(公称26)

// 水の動粘度[m²/s]。水温で変わる(10℃:1.31e-6 / 15℃:1.14e-6 / 20℃:1.00e-6 / 25℃:0.89e-6)
// 会場のトイレの水は季節で変わるので、気になったら水温を測ってここを直す
const float NU_WATER = 1.00e-6;

const float RE_CRITICAL = 2300;   // これ未満=層流(緑)、以上=乱流(赤)
const float RE_HYSTERESIS = 50;   // 2300付近で緑と赤がチカチカしないように、切り替えに少し幅を持たせる
const float LPM_STOPPED = 0.5;    // これ未満は「止まっている」とみなす(センサの測定範囲は1〜30L/分)
const float LPM_MIN_RANGE = 1.0;  // これ未満はセンサの測定範囲外(数字は目安として出す)

const unsigned long SAMPLE_MS = 250;  // パルスを数える区切り
const int AVG_COUNT = 8;              // 直近8区切り(=2秒)の平均を出す。数字が暴れたら増やす

// 縦置きで画面が上下逆になったら 0 ⇔ 2 を入れ替える
const int DISPLAY_ROTATION = 0;

// 動作確認モード
const bool SELF_TEST = true;
const unsigned long SELF_TEST_PERIOD_MS = 30000;  // 0 → 最大 → 0 を30秒で一往復
const float SELF_TEST_MAX_LPM = 9.0;              // 全開の見込み(約9L/分)

// 色(層流=緑基調、乱流=赤基調)
const uint32_t COLOR_LAMINAR_BG = 0x0E6B2E;    // 緑
const uint32_t COLOR_TURBULENT_BG = 0x9E1A1A;  // 赤
const uint32_t COLOR_STOPPED_BG = 0x000000;    // 止まっている時
const uint32_t COLOR_TEXT = 0xFFFFFF;
const uint32_t COLOR_SUB = 0xDDDDDD;

// ---------------------------------------------------------------- 計算
const float PIPE_AREA_M2 = PI * (PIPE_ID_MM / 1000.0) * (PIPE_ID_MM / 1000.0) / 4.0;

volatile uint32_t pulseCount = 0;
void IRAM_ATTR onPulse() { pulseCount++; }

float lpmHistory[AVG_COUNT];
int historyIndex = 0;
bool realPulseSeen = false;
bool turbulent = false;
// 2026-11-22追加: 画面左下のボタン(BtnA)でデモを強制ON/OFF。センサを挿したままでも層流・乱流のデモを見せられる
// ※この版はM5Stackにまだ書き込んでいない(技術書典21は書き込み前の版で行く。水流センサは正常確認済み)
bool forceDemo = false;
bool demoNow() { return SELF_TEST && (!realPulseSeen || forceDemo); }

M5Canvas canvas(&M5.Display);

float lpmToVelocity(float lpm) {  // [m/s]
  return (lpm / 1000.0 / 60.0) / PIPE_AREA_M2;
}

float velocityToRe(float v) {
  return v * (PIPE_ID_MM / 1000.0) / NU_WATER;
}

// 動作確認モードの流量(三角波)
float selfTestLpm() {
  unsigned long t = millis() % SELF_TEST_PERIOD_MS;
  float half = SELF_TEST_PERIOD_MS / 2.0;
  float r = (t < half) ? t / half : (SELF_TEST_PERIOD_MS - t) / half;
  return SELF_TEST_MAX_LPM * r;
}

// ---------------------------------------------------------------- 画面
void drawCentered(const char* s, int y, float size, uint32_t color) {
  canvas.setTextSize(size);
  canvas.setTextColor(color);
  canvas.setTextDatum(top_center);
  canvas.drawString(s, canvas.width() / 2, y);
}

void redraw(float lpm) {
  char buf[32];

  if (lpm < LPM_STOPPED) {
    canvas.fillSprite(COLOR_STOPPED_BG);
    drawCentered("レイノルズの", 40, 1, COLOR_SUB);
    drawCentered("実験装置", 70, 1, COLOR_SUB);
    drawCentered("バルブを", 150, 1.5, COLOR_TEXT);
    drawCentered("回してね！", 190, 1.5, COLOR_TEXT);
    if (demoNow()) drawCentered("(動作確認モード)", 290, 0.75, COLOR_SUB);
    canvas.pushSprite(0, 0);
    return;
  }

  float v = lpmToVelocity(lpm);
  float re = velocityToRe(v);

  // 2300をまたぐ時だけ切り替える(幅±50)
  if (!turbulent && re >= RE_CRITICAL + RE_HYSTERESIS) turbulent = true;
  if (turbulent && re < RE_CRITICAL - RE_HYSTERESIS) turbulent = false;

  canvas.fillSprite(turbulent ? COLOR_TURBULENT_BG : COLOR_LAMINAR_BG);

  drawCentered(turbulent ? "乱流" : "層流", 16, 3, COLOR_TEXT);

  drawCentered("レイノルズ数", 112, 1, COLOR_SUB);
  snprintf(buf, sizeof(buf), "Re=%ld", lround(re));
  drawCentered(buf, 142, 2, COLOR_TEXT);

  snprintf(buf, sizeof(buf), "流量 %.1f L/分", lpm);
  drawCentered(buf, 210, 1, COLOR_SUB);
  snprintf(buf, sizeof(buf), "流速 %.1f cm/秒", v * 100.0);
  drawCentered(buf, 240, 1, COLOR_SUB);

  if (lpm < LPM_MIN_RANGE) {
    drawCentered("(測定範囲外・目安)", 276, 0.75, COLOR_SUB);
  } else {
    drawCentered("境目はRe=2300", 276, 0.75, COLOR_SUB);
  }
  if (demoNow()) drawCentered("(動作確認モード)", 300, 0.75, COLOR_SUB);

  canvas.pushSprite(0, 0);
}

// ---------------------------------------------------------------- 本体
void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  M5.Display.setRotation(DISPLAY_ROTATION);

  pinMode(PIN_FLOW, INPUT_PULLUP);
  gpio_pullup_en((gpio_num_t)PIN_FLOW);  // ダイオード方式なので、信号ピンは内蔵プルアップで3.3Vに保つ
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW), onPulse, FALLING);

  for (int i = 0; i < AVG_COUNT; i++) lpmHistory[i] = 0;

  canvas.setColorDepth(16);
  canvas.setPsram(true);
  canvas.createSprite(M5.Display.width(), M5.Display.height());
  canvas.setFont(&fonts::efontJA_24);

  redraw(0);
}

void loop() {
  M5.update();
  if (M5.BtnA.wasPressed()) forceDemo = !forceDemo;

  static unsigned long lastSampleMs = 0;
  unsigned long now = millis();
  if (now - lastSampleMs < SAMPLE_MS) return;
  unsigned long dt = now - lastSampleMs;
  lastSampleMs = now;

  noInterrupts();
  uint32_t pulses = pulseCount;
  pulseCount = 0;
  interrupts();

  if (pulses > 0) realPulseSeen = true;

  float hz = pulses * 1000.0 / dt;
  lpmHistory[historyIndex] = hz / PULSE_HZ_PER_LPM;
  historyIndex = (historyIndex + 1) % AVG_COUNT;

  float lpm = 0;
  for (int i = 0; i < AVG_COUNT; i++) lpm += lpmHistory[i];
  lpm /= AVG_COUNT;

  if (demoNow()) lpm = selfTestLpm();

  redraw(lpm);
}
