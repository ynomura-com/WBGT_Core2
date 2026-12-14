// SPDX-License-Identifier: MIT
//
// WBGT Monitor  M5Stack Core2 + M5Stack ENV III (SHT30 + QMP6988, Port A)
// 危険度で色分けした顔アイコンと区分名称を画面に表示する。
// WBGTは温度・湿度からの簡易推定値(日射・輻射なしの室内/日陰向け)。

#include <M5Unified.h>
#include <Wire.h>
#include <M5UnitENV.h>      // SHT30 / QMP6988 (M5Stack ENV III)

// ================= 設定 =================
#define PIN_SDA 32                       // Core2 Port A (赤いGrove端子)
#define PIN_SCL 33
const float TEMP_OFFSET = 0.0f;          // センサー自己発熱の補正(例: -0.5)
const uint32_t READ_INTERVAL_MS = 2000;
// ========================================

SHT3X sht3x;        // 温湿度 (I2C 0x44)
QMP6988 qmp;        // 気圧   (I2C 0x70)
bool shtReady = false, qmpReady = false;
int qmpRecover = 0;          // QMP6988の電源入れ直しの試行回数(最大3回)
M5Canvas canvas(&M5.Display);

struct Reading {
  bool ok = false;
  float t = 0, h = 0, p = 0, wbgt = 0;
  int level = 0;
} cur;

// RGB888 -> RGB565
static uint16_t C(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

struct LevelInfo {
  const char* name;
  uint16_t color;      // 顔・区分名の色
  uint16_t feature;    // 目・口の色
};

// 環境省の区分: 0 ほぼ安全 / 1 注意 / 2 警戒 / 3 厳重警戒 / 4 危険
LevelInfo LV[5];

int levelOf(float w) {
  if (w >= 31) return 4;
  if (w >= 28) return 3;
  if (w >= 25) return 2;
  if (w >= 21) return 1;
  return 0;
}

// 日射なしの簡易推定: WBGT = 0.567*Ta + 0.393*e + 3.94 (e: 水蒸気圧 hPa)
float calcWbgt(float t, float rh) {
  float e = rh / 100.0f * 6.1078f * powf(10.0f, 7.5f * t / (t + 237.3f));
  return 0.567f * t + 0.393f * e + 3.94f;
}

void initLevels() {
  LV[0] = {"ほぼ安全", C(43, 111, 214),  C(255, 255, 255)};   // 青
  LV[1] = {"注意",     C(127, 208, 242), C(20, 40, 60)};      // 水色
  LV[2] = {"警戒",     C(255, 225, 77),  C(60, 50, 0)};       // 黄
  LV[3] = {"厳重警戒", C(255, 154, 46),  C(60, 26, 0)};       // 橙
  LV[4] = {"危険",     C(217, 35, 45),   C(255, 255, 255)};   // 赤
}

// ---------- 顔アイコン ----------
void thickLine(int x0, int y0, int x1, int y1, uint16_t col) {
  for (int d = -1; d <= 1; d++) canvas.drawLine(x0, y0 + d, x1, y1 + d, col);
}

void sweatDrop(int x, int y, uint16_t col) {
  canvas.fillTriangle(x, y - 14, x - 7, y, x + 7, y, col);
  canvas.fillCircle(x, y + 2, 7, col);
}

void drawFace(int cx, int cy, int lv) {
  const int R = 68;
  const LevelInfo& L = LV[lv];
  canvas.fillCircle(cx, cy, R + 3, C(230, 230, 230));   // 縁
  canvas.fillCircle(cx, cy, R, L.color);

  const uint16_t f = L.feature;
  int ex = 24, ey = cy - 12;

  // 目
  if (lv <= 3) {
    canvas.fillCircle(cx - ex, ey, 6, f);
    canvas.fillCircle(cx + ex, ey, 6, f);
  } else {                                              // 危険: ×目
    for (int s : {-1, 1}) {
      int x = cx + s * ex;
      thickLine(x - 8, ey - 8, x + 8, ey + 8, f);
      thickLine(x - 8, ey + 8, x + 8, ey - 8, f);
    }
  }

  // 眉(厳重警戒・危険は困り眉)
  if (lv >= 3) {
    thickLine(cx - 38, ey - 12, cx - 14, ey - 22, f);
    thickLine(cx + 14, ey - 22, cx + 38, ey - 12, f);
  }

  // 口: y = y0 + a*(1 - (dx/w)^2)   a>0 笑顔 / a=0 真一文字 / a<0 への字
  static const int y0Tbl[5] = {16, 20, 26, 30, 38};
  static const int aTbl[5]  = {20, 10,  0, -10, -18};
  const int w = 30;
  int y0 = cy + y0Tbl[lv], a = aTbl[lv];
  for (int dx = -w; dx <= w; dx++) {
    float k = (float)dx / w;
    int y = y0 + (int)(a * (1.0f - k * k));
    canvas.fillCircle(cx + dx, y, 3, f);
  }

  // 汗
  uint16_t drop = C(143, 216, 255);
  if (lv == 3) sweatDrop(cx + 50, cy - 38, drop);
  if (lv == 4) {
    sweatDrop(cx + 52, cy - 36, drop);
    sweatDrop(cx - 54, cy - 28, drop);
  }
}

// ---------- 画面描画 ----------
void draw() {
  canvas.fillScreen(TFT_BLACK);

  if (!cur.ok) {
    canvas.setFont(&fonts::lgfxJapanGothic_24);
    canvas.setTextColor(C(200, 200, 200));
    canvas.setTextDatum(middle_center);
    canvas.drawString("センサーエラー", 160, 105);
    canvas.setFont(&fonts::lgfxJapanGothic_16);
    canvas.drawString("ENV IIIの接続を確認してください", 160, 140);
    canvas.pushSprite(0, 0);
    return;
  }

  const LevelInfo& L = LV[cur.level];
  drawFace(80, 120, cur.level);

  const int x0 = 168;
  canvas.setTextDatum(top_left);

  canvas.setFont(&fonts::lgfxJapanGothic_16);
  canvas.setTextColor(C(170, 170, 170));
  canvas.drawString("暑さ指数 WBGT", x0, 14);

  char buf[24];
  snprintf(buf, sizeof(buf), "%.1f", cur.wbgt);
  canvas.setFont(&fonts::Font7);
  canvas.setTextColor(L.color);
  canvas.drawString(buf, x0, 36);
  int wv = canvas.textWidth(buf);
  canvas.setFont(&fonts::lgfxJapanGothic_20);
  canvas.drawString("℃", x0 + wv + 4, 66);

  canvas.setFont(&fonts::lgfxJapanGothic_32);
  canvas.setTextColor(L.color);
  canvas.drawString(L.name, x0, 100);

  canvas.setFont(&fonts::lgfxJapanGothic_20);
  canvas.setTextColor(C(220, 220, 220));
  snprintf(buf, sizeof(buf), "気温 %.1f℃", cur.t);
  canvas.drawString(buf, x0, 150);
  snprintf(buf, sizeof(buf), "湿度 %.0f%%", cur.h);
  canvas.drawString(buf, x0, 176);
  if (cur.p > 0) snprintf(buf, sizeof(buf), "気圧 %.0fhPa", cur.p);
  else           snprintf(buf, sizeof(buf), "気圧 --");
  canvas.drawString(buf, x0, 202);

  canvas.pushSprite(0, 0);
}

void initSensors() {
  if (!shtReady) shtReady = sht3x.begin(&Wire, SHT3X_I2C_ADDR, PIN_SDA, PIN_SCL, 400000U);
  if (!qmpReady) qmpReady = qmp.begin(&Wire, QMP6988_SLAVE_ADDRESS_L, PIN_SDA, PIN_SCL, 400000U);
}

// Port Aの5V出力を一度切ってENV IIIの電源を入れ直す。
// 起動時から接続していると QMP6988 だけ認識されない症状への対策
// (起動後に接続すると認識されるため、同じ状態を作る)。
void powerCycleSensor() {
  Serial.println("QMP6988が応答しないため、ENV IIIの電源を入れ直します");
  M5.Power.setExtOutput(false);
  delay(500);
  M5.Power.setExtOutput(true);
  delay(800);
  shtReady = qmpReady = false;
}

void readSensor() {
  initSensors();                         // 未検出なら再試行(抜き差しにも対応)
  if (shtReady && !qmpReady && qmpRecover < 3) {
    qmpRecover++;
    powerCycleSensor();
    initSensors();
  }
  if (!shtReady || !sht3x.update()) { cur.ok = false; return; }
  float t = sht3x.cTemp + TEMP_OFFSET;
  float h = sht3x.humidity;
  if (isnan(t) || isnan(h)) { cur.ok = false; return; }
  // 気圧はWBGTに使わない表示用。読めなければ前回値(未取得なら0=「--」表示)
  if (qmpReady && qmp.update()) {
    float pr = qmp.pressure;
    if (pr > 2000.0f) pr /= 100.0f;      // Pa → hPa
    if (pr >= 300.0f && pr <= 1100.0f) cur.p = pr;   // 範囲外は異常値として無視
  }
  cur.ok = true;
  cur.t = t; cur.h = h;
  cur.wbgt = calcWbgt(t, h);
  cur.level = levelOf(cur.wbgt);
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
  M5.Display.setRotation(0);               // Core2は 0 で横向き 320x240
  M5.Display.setBrightness(160);
  initLevels();

  canvas.setPsram(true);
  canvas.setColorDepth(16);
  canvas.createSprite(M5.Display.width(), M5.Display.height());

  M5.Power.setExtOutput(true);   // Port Aの5V出力を明示的にON
  delay(500);                    // ENV IIIの電源が安定するまで待つ
  for (int i = 0; i < 5 && !(shtReady && qmpReady); i++) {
    initSensors();
    if (!(shtReady && qmpReady)) delay(300);
  }
  if (!shtReady) Serial.println("SHT30が見つかりません(ENV IIIの接続を確認)");
  if (!qmpReady) Serial.println("QMP6988が見つかりません(気圧は表示されません)");
  readSensor();
  draw();
}

void loop() {
  M5.update();
  static uint32_t last = 0;
  if (millis() - last >= READ_INTERVAL_MS) {
    last = millis();
    readSensor();
    draw();
    if (cur.ok) Serial.printf("T=%.1f H=%.0f%% P=%.0fhPa WBGT=%.1f level=%d\n",
                              cur.t, cur.h, cur.p, cur.wbgt, cur.level);
  }
  delay(20);
}
