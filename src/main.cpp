// SPDX-License-Identifier: MIT
//
// WBGT Monitor  M5Stack Core2 + ENV III (SHT30 + QMP6988) または BME280  (Port A)
// センサーは起動時に自動で判別する。
// 危険度で色分けした顔アイコンと区分名称を画面に表示する。
// WBGTは温度・湿度からの簡易推定値(日射・輻射なしの室内/日陰向け)。

#include <M5Unified.h>
#include <Wire.h>
#include <M5UnitENV.h>      // SHT30 / QMP6988 (M5Stack ENV III)
#include "MiniBME280.h"    // BME280 (自作の最小ドライバー)

// ================= 設定 =================
#define PIN_SDA 32                       // Core2 Port A (赤いGrove端子)
#define PIN_SCL 33
const float TEMP_OFFSET = 0.0f;          // センサー自己発熱の補正(例: -0.5)
const uint32_t READ_INTERVAL_MS = 2000;
// ========================================

SHT3X sht3x;        // ENV III: 温湿度 (I2C 0x44)
QMP6988 qmp;        // ENV III: 気圧   (I2C 0x70)
MiniBME280 bme;     // BME280 (I2C 0x76 / 0x77)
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

// ---------- センサー(ENV III / BME280 を自動判別) ----------
enum SensorType { SENSOR_NONE, SENSOR_ENV3, SENSOR_BME280 };
SensorType sensorType = SENSOR_NONE;
bool bmpOnly = false;        // 湿度のない BMP280 が見つかった(非対応)
int failCount = 0;           // 連続して読み取りに失敗した回数

static bool i2cAck(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

const char* sensorName() {
  switch (sensorType) {
    case SENSOR_ENV3:   return "ENV III";
    case SENSOR_BME280: return "BME280";
    default:            return bmpOnly ? "BMP280-unsupported" : "none";
  }
}

// I2Cを調べて接続中のセンサーを判別する。
//  1) SHT30(0x44)があれば ENV III(気圧は QMP6988 0x70 から)
//  2) なければ 0x76 / 0x77 に BME280 があるか調べる
void detectSensor() {
  sensorType = SENSOR_NONE;
  shtReady = qmpReady = false;
  bmpOnly = false;
  failCount = 0;
  cur.p = 0;                               // 前のセンサーの気圧を残さない

  if (i2cAck(SHT3X_I2C_ADDR)) {
    shtReady = sht3x.begin(&Wire, SHT3X_I2C_ADDR, PIN_SDA, PIN_SCL, 400000U);
    if (shtReady) {
      qmpReady = qmp.begin(&Wire, QMP6988_SLAVE_ADDRESS_L, PIN_SDA, PIN_SCL, 400000U);
      sensorType = SENSOR_ENV3;
      Serial.printf("センサー: ENV III (SHT30%s)\n", qmpReady ? " + QMP6988" : "のみ。QMP6988は未検出");
      return;
    }
  }

  const uint8_t addrs[] = {0x76, 0x77};
  for (uint8_t a : addrs) {
    uint8_t id = MiniBME280::chipId(Wire, a);
    if (id == 0x60 && bme.begin(Wire, a)) {
      sensorType = SENSOR_BME280;
      Serial.printf("センサー: BME280 (0x%02X)\n", a);
      return;
    }
    if (id == 0x56 || id == 0x57 || id == 0x58) bmpOnly = true;
  }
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
}

void readSensor() {
  if (sensorType == SENSOR_NONE) detectSensor();   // 未接続でも毎回探す(抜き差しに対応)

  bool ok = false;
  float t = 0, h = 0, pr = 0;
  if (sensorType == SENSOR_ENV3) {
    if (!qmpReady) qmpReady = qmp.begin(&Wire, QMP6988_SLAVE_ADDRESS_L, PIN_SDA, PIN_SCL, 400000U);
    if (!qmpReady && qmpRecover < 3) {             // ENV IIIの電源を入れ直して判別し直す
      qmpRecover++;
      powerCycleSensor();
      detectSensor();
    }
    if (sensorType == SENSOR_ENV3 && sht3x.update()) { t = sht3x.cTemp; h = sht3x.humidity; ok = true; }
    if (ok && qmpReady && qmp.update()) {
      pr = qmp.pressure;
      if (pr > 2000.0f) pr /= 100.0f;      // Pa → hPa
    }
  } else if (sensorType == SENSOR_BME280) {
    ok = bme.read(t, h, pr);
  }
  if (ok) {
    t += TEMP_OFFSET;
    if (isnan(t) || isnan(h)) ok = false;
  }

  if (!ok) {
    // 3回続けて失敗したらセンサーを取り外したとみなし、次回から判別し直す
    if (sensorType != SENSOR_NONE && ++failCount >= 3) sensorType = SENSOR_NONE;
    cur.ok = false;
    return;
  }
  failCount = 0;
  // 気圧はWBGTに使わない表示用。範囲外は異常値として無視(未取得なら0=「--」表示)
  if (pr >= 300.0f && pr <= 1100.0f) cur.p = pr;
  cur.ok = true;
  cur.t = t; cur.h = h;
  cur.wbgt = calcWbgt(t, h);
  cur.level = levelOf(cur.wbgt);
}

// ---------- 画面描画 ----------
// バッテリー残量(左上): 電池アイコン + % + 充電中表示。取得できないときは何も描かない
void drawBattery(int x, int y) {
  int lv = M5.Power.getBatteryLevel();       // 0〜100、取得できなければ負の値
  if (lv < 0) return;
  lv = constrain(lv, 0, 100);
  bool charging = (M5.Power.isCharging() == m5::Power_Class::is_charging);

  uint16_t col = (lv <= 20) ? C(217, 35, 45) : (lv <= 50) ? C(255, 200, 0) : C(60, 200, 90);
  uint16_t frame = C(200, 200, 200);
  const int w = 30, h = 14;
  canvas.drawRect(x, y, w, h, frame);
  canvas.fillRect(x + w, y + 4, 3, h - 8, frame);              // 端子
  int fw = (w - 4) * lv / 100;
  if (fw > 0) canvas.fillRect(x + 2, y + 2, fw, h - 4, col);   // 残量

  char b[24];
  if (charging) snprintf(b, sizeof(b), "%d%% 充電中", lv);
  else          snprintf(b, sizeof(b), "%d%%", lv);
  canvas.setFont(&fonts::lgfxJapanGothic_16);
  canvas.setTextColor(frame);
  canvas.setTextDatum(top_left);
  canvas.drawString(b, x + w + 8, y - 2);
}

void draw() {
  canvas.fillScreen(TFT_BLACK);

  if (!cur.ok) {
    canvas.setFont(&fonts::lgfxJapanGothic_24);
    canvas.setTextColor(C(200, 200, 200));
    canvas.setTextDatum(middle_center);
    canvas.drawString("センサーエラー", 160, 105);
    canvas.setFont(&fonts::lgfxJapanGothic_16);
    canvas.drawString(bmpOnly ? "BMP280は湿度がなく非対応です" : "ENV III / BME280 の接続を確認", 160, 140);
    drawBattery(10, 12);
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

  // 使用中のセンサー名(顔の下)
  canvas.setFont(&fonts::lgfxJapanGothic_16);
  canvas.setTextColor(C(130, 130, 130));
  canvas.setTextDatum(top_center);
  snprintf(buf, sizeof(buf), "センサー: %s", sensorName());
  canvas.drawString(buf, 80, 212);

  drawBattery(10, 12);                       // 左上にバッテリー残量

  canvas.pushSprite(0, 0);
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
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  for (int i = 0; i < 5 && sensorType == SENSOR_NONE; i++) {
    detectSensor();
    if (sensorType == SENSOR_NONE) delay(300);
  }
  for (int i = 0; i < 5 && sensorType == SENSOR_ENV3 && !qmpReady; i++) {   // QMP6988は起動が遅いことがある
    delay(300);
    qmpReady = qmp.begin(&Wire, QMP6988_SLAVE_ADDRESS_L, PIN_SDA, PIN_SCL, 400000U);
  }
  if (sensorType == SENSOR_NONE) Serial.println("センサーが見つかりません(ENV III / BME280の接続を確認)");
  else if (sensorType == SENSOR_ENV3 && !qmpReady) Serial.println("QMP6988が見つかりません(気圧は表示されません)");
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
    if (cur.ok) Serial.printf("[%s] T=%.1f H=%.0f%% P=%.0fhPa WBGT=%.1f level=%d\n",
                              sensorName(), cur.t, cur.h, cur.p, cur.wbgt, cur.level);
  }
  delay(20);
}
