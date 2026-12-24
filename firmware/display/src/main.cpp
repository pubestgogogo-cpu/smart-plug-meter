// Smart Plug Meter - จอทัชสกรีน ESP32-2432S028R (CYD) 320x240
// รับสถานะจากบอร์ดหลักทาง UART (CN1: IO27 = RX, IO22 = TX) และส่งคำสั่งเปิด-ปิดกลับ
#include <Arduino.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>

constexpr int CH = 3;
constexpr int UART_RX = 27, UART_TX = 22;
constexpr int T_IRQ = 36, T_MOSI = 32, T_MISO = 39, T_CLK = 25, T_CS = 33;
// ค่าดิบของทัช ถ้ากดแล้วตำแหน่งเพี้ยนให้ปรับ 4 ค่านี้ (ค่าดิบพิมพ์ออก Serial ทุกครั้งที่กด)
constexpr int RAW_X0 = 200, RAW_X1 = 3700, RAW_Y0 = 240, RAW_Y1 = 3800;

constexpr int HEAD_H = 32, CARD_W = 100, CARD_H = 200, GAP = 5, CARD_Y = 36;
constexpr int BTN_Y = 144, BTN_H = 52;            // ภายในการ์ด

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
constexpr uint16_t BG = rgb(12, 16, 20), CARD = rgb(28, 34, 41), INK = rgb(240, 243, 245),
                   MUTED = rgb(150, 161, 171), OFFBTN = rgb(58, 67, 77), GOOD = rgb(10, 150, 40),
                   BAD = rgb(200, 45, 45), DARK = rgb(12, 16, 20);
constexpr uint16_t SERIES[CH] = {rgb(51, 140, 237), rgb(231, 102, 36), rgb(0, 168, 136)};

struct Channel { float v, i, p, pf, e; bool on; uint8_t fault; };
static Channel ch_[CH] = {};
static bool net = false, linked = false;
static uint32_t lastRx = 0;
static uint32_t pendingAt[CH] = {};               // เวลาที่กด รอบอร์ดหลักยืนยัน
static bool pendingOn[CH] = {};

TFT_eSPI tft;
TFT_eSprite card(&tft);
SPIClass touchSpi(VSPI);
XPT2046_Touchscreen touch(T_CS, T_IRQ);

static int cardX(int c) { return GAP + c * (CARD_W + GAP); }

static void drawHeader() {
  float total = 0;
  for (auto &c : ch_) total += c.p;
  tft.setTextPadding(0);
  tft.setTextColor(INK, BG);
  tft.setTextDatum(ML_DATUM);
  char t[24];
  if (linked) snprintf(t, sizeof t, "%.0f W", total);
  else strcpy(t, "-- W");
  tft.setTextPadding(110);
  tft.drawString(t, 8, HEAD_H / 2 + 2, 4);
  tft.setTextPadding(110);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(linked ? MUTED : BAD, BG);
  tft.drawString(!linked ? "NO LINK" : net ? "ONLINE" : "LOCAL", 312, HEAD_H / 2 + 2, 2);
  tft.setTextPadding(0);
}

static void row(int y, const char *label, const char *value) {
  card.setTextDatum(TL_DATUM);
  card.setTextColor(MUTED, CARD);
  card.drawString(label, 8, y, 2);
  card.setTextDatum(TR_DATUM);
  card.setTextColor(INK, CARD);
  card.drawString(value, CARD_W - 8, y, 2);
}

static void drawCard(int c) {
  const Channel &d = ch_[c];
  char t[24];
  card.fillSprite(BG);
  card.fillRoundRect(0, 0, CARD_W, CARD_H, 8, CARD);
  card.fillCircle(14, 15, 5, SERIES[c]);
  snprintf(t, sizeof t, "CH %d", c + 1);
  card.setTextDatum(TL_DATUM);
  card.setTextColor(INK, CARD);
  card.drawString(t, 26, 7, 2);

  if (linked) snprintf(t, sizeof t, "%.0f", d.p); else strcpy(t, "--");
  const int w = card.drawString(t, 8, 32, 4);
  card.setTextColor(MUTED, CARD);
  card.drawString("W", 12 + w, 38, 2);

  if (linked) snprintf(t, sizeof t, "%.1f", d.v); else strcpy(t, "--");
  row(62, "V", t);
  if (linked) snprintf(t, sizeof t, "%.2f", d.i); else strcpy(t, "--");
  row(81, "A", t);
  if (linked) snprintf(t, sizeof t, "%.2f", d.pf); else strcpy(t, "--");
  row(100, "PF", t);
  if (linked) snprintf(t, sizeof t, d.e < 1000 ? "%.2f" : "%.0f", d.e); else strcpy(t, "--");
  row(119, "kWh", t);

  uint16_t fill = d.on ? GOOD : OFFBTN;
  const char *label = d.on ? "ON" : "OFF";
  if (!linked) { fill = OFFBTN; label = "--"; }
  else if (d.fault == 1) { fill = BAD; label = "TRIP"; }
  else if (d.fault == 2) { fill = BAD; label = "STUCK"; }
  else if (pendingAt[c]) { fill = OFFBTN; label = "..."; }
  card.fillRoundRect(6, BTN_Y, CARD_W - 12, BTN_H, 8, fill);
  card.setTextDatum(MC_DATUM);
  card.setTextColor(INK, fill);
  card.drawString(label, CARD_W / 2, BTN_Y + BTN_H / 2, 4);
  card.pushSprite(cardX(c), CARD_Y);
}

static void drawAll() {
  drawHeader();
  for (int c = 0; c < CH; c++) drawCard(c);
}

static bool parseState(const char *line, size_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, line, len)) return false;
  JsonArray a = doc["ch"];
  if (a.size() != CH) return false;
  net = doc["net"] == 1;
  for (int c = 0; c < CH; c++) {
    JsonObject o = a[c];
    ch_[c] = {o["v"], o["i"], o["p"], o["pf"], o["e"], o["r"] == 1, o["f"]};
    if (pendingAt[c] && (ch_[c].on == pendingOn[c] || millis() - pendingAt[c] > 2000)) pendingAt[c] = 0;
  }
  return true;
}

static void press(int c) {
  if (!linked || pendingAt[c]) return;
  pendingOn[c] = !ch_[c].on;
  pendingAt[c] = millis() | 1;
  Serial2.printf("{\"ch\":%d,\"on\":%s}\n", c + 1, pendingOn[c] ? "true" : "false");
  drawCard(c);
}

static void pollTouch() {
  static bool down = false;
  static uint32_t releasedAt = 0;
  if (!touch.touched()) {
    if (down) { down = false; releasedAt = millis(); }
    return;
  }
  if (down || millis() - releasedAt < 150) return;  // 1 ครั้งต่อการแตะ กันสัญญาณเด้ง
  down = true;
  const TS_Point p = touch.getPoint();
  const int x = constrain(map(p.x, RAW_X0, RAW_X1, 0, 320), 0, 319);
  const int y = constrain(map(p.y, RAW_Y0, RAW_Y1, 0, 240), 0, 239);
  Serial.printf("touch raw %d,%d -> %d,%d\n", p.x, p.y, x, y);
  for (int c = 0; c < CH; c++)
    if (x >= cardX(c) && x < cardX(c) + CARD_W && y >= CARD_Y + BTN_Y - 4) press(c);
}

void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(BG);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
  touchSpi.begin(T_CLK, T_MISO, T_MOSI, T_CS);
  touch.begin(touchSpi);
  touch.setRotation(1);
  card.setColorDepth(16);
  if (!card.createSprite(CARD_W, CARD_H)) {
    tft.setTextColor(INK, BG);
    tft.drawString("OUT OF MEMORY", 10, 10, 4);
    for (;;) delay(1000);
  }
  drawAll();
}

void loop() {
  static char line[512];
  static size_t len = 0;
  while (Serial2.available()) {
    const char c = Serial2.read();
    if (c == '\n') {
      if (len < sizeof line && parseState(line, len)) {
        lastRx = millis();
        linked = true;
        drawAll();
      }
      len = 0;
    } else if (len < sizeof line) {
      line[len++] = c;
    }
  }
  if (linked && millis() - lastRx > 3000) {
    linked = false;
    for (auto &p : pendingAt) p = 0;
    drawAll();
  }
  pollTouch();
  delay(5);
}
