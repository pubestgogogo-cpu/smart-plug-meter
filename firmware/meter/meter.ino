// Smart Plug Meter - บอร์ดหลัก
// core 1: วัดค่า + คุมรีเลย์ + คุยกับจอ   |   core 0: WiFi + MQTT
// เน็ตหลุดหรือ broker ล่ม การวัด การตัดไฟ และจอทัชสกรีนยังทำงานปกติ
#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include "config.h"
#include "root_ca.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.example.h"   // ยังไม่มี secrets.h: ทำงานเฉพาะจอทัชสกรีน ไม่ต่อเน็ต
#endif

enum Fault : uint8_t { FAULT_NONE = 0, FAULT_OVERCURRENT = 1, FAULT_WELDED = 2 };

struct Channel {
  float v = 0, i = 0, p = 0, pf = 0;
  float rawV = 0, rawI = 0;      // mV RMS ที่ขา ADC ใช้ตอนคาลิเบรต
  double wh = 0;
  bool on = false;
  uint8_t fault = FAULT_NONE;
};

struct Command {
  uint8_t ch;                    // 1..3, 0 = ทุกช่อง (ปิดได้อย่างเดียว)
  enum Kind : uint8_t { OFF, ON, RESET_ENERGY } kind;
};

static Channel state_[CH];
static uint32_t windowSeq = 0;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t commands;
static Preferences prefs;
static volatile bool mqttUp = false;

static void snapshot(Channel out[CH], uint32_t *seq) {
  portENTER_CRITICAL(&mux);
  for (int c = 0; c < CH; c++) out[c] = state_[c];
  if (seq) *seq = windowSeq;
  portEXIT_CRITICAL(&mux);
}

// ---------------------------------------------------------------- วัดค่า
static void samplerTask(void *) {
  uint32_t last = micros();
  for (;;) {
    int64_t sv[CH] = {}, si[CH] = {}, svv[CH] = {}, sii[CH] = {}, svi[CH] = {};
    uint32_t n = 0;
    const uint32_t start = micros();
    while (micros() - start < WINDOW_US) {
      for (int c = 0; c < CH; c++) {
        // อ่าน V-I-V แล้วเฉลี่ย V เพื่อให้ตรงจังหวะเดียวกับ I ไม่งั้น PF เพี้ยน
        const int32_t v1 = analogReadMilliVolts(PIN_V[c]);
        const int32_t i = analogReadMilliVolts(PIN_I[c]);
        const int32_t v = v1 + (int32_t)analogReadMilliVolts(PIN_V[c]);   // = 2 เท่าของ V
        sv[c] += v;  svv[c] += (int64_t)v * v;
        si[c] += i;  sii[c] += (int64_t)i * i;
        svi[c] += (int64_t)v * i;
      }
      n++;
    }
    const uint32_t now = micros();
    const double hours = (now - last) / 3.6e9;
    last = now;

    Channel r[CH];
    for (int c = 0; c < CH; c++) {
      // หักค่าเฉลี่ย (DC offset) ออกในตัว จึงไม่ต้องตั้งจุดกึ่งกลางเอง
      const double mv = (double)sv[c] / n, mi = (double)si[c] / n;
      const double rawV = sqrt(max(0.0, (double)svv[c] / n - mv * mv)) / 2;
      const double rawI = sqrt(max(0.0, (double)sii[c] / n - mi * mi));
      const double cov = ((double)svi[c] / n - mv * mi) / 2;
      const double aPerMv = I_TRIM[c] / (ACS_MV_PER_A * DIVIDER);
      r[c].rawV = rawV;
      r[c].rawI = rawI;
      r[c].v = rawV * V_CAL[c];
      if (r[c].v < 20) r[c].v = 0;
      r[c].i = rawI * aPerMv;
      if (r[c].i < I_NOISE) r[c].i = 0;
      if (r[c].v > 0 && r[c].i > 0) {
        const float va = r[c].v * r[c].i;
        r[c].p = min((float)fabs(cov * V_CAL[c] * aPerMv), va);   // fabs: เผื่อต่อเซนเซอร์กลับด้าน
        r[c].pf = r[c].p / va;
      }
    }

    portENTER_CRITICAL(&mux);
    for (int c = 0; c < CH; c++) {
      Channel &s = state_[c];
      s.v = r[c].v; s.i = r[c].i; s.p = r[c].p; s.pf = r[c].pf;
      s.rawV = r[c].rawV; s.rawI = r[c].rawI;
      s.wh += r[c].p * hours;
    }
    windowSeq++;
    portEXIT_CRITICAL(&mux);
    vTaskDelay(1);
  }
}

// ---------------------------------------------------------------- รีเลย์
static void setRelay(int c, bool on, uint8_t fault) {
  digitalWrite(PIN_RELAY[c], on != RELAY_ACTIVE_LOW ? HIGH : LOW);
  portENTER_CRITICAL(&mux);
  state_[c].on = on;
  state_[c].fault = fault;
  portEXIT_CRITICAL(&mux);
}

static void saveEnergy(int c, double wh) {
  char key[4] = {'e', (char)('0' + c), 0};
  prefs.putDouble(key, wh);
}

static void handleCommand(const Command &cmd) {
  for (int c = 0; c < CH; c++) {
    if (cmd.ch != 0 && cmd.ch != c + 1) continue;
    if (cmd.kind == Command::RESET_ENERGY) {
      portENTER_CRITICAL(&mux);
      state_[c].wh = 0;
      portEXIT_CRITICAL(&mux);
      saveEnergy(c, 0);
    } else {
      setRelay(c, cmd.kind == Command::ON, FAULT_NONE);   // สั่งใหม่ = รับทราบและล้างสถานะผิดปกติ
    }
  }
}

static void protect() {
  static uint32_t seen = 0;
  static int over[CH] = {}, weld[CH] = {};
  Channel s[CH];
  uint32_t seq;
  snapshot(s, &seq);
  if (seq == seen) return;
  seen = seq;
  for (int c = 0; c < CH; c++) {
    over[c] = (s[c].on && s[c].i > I_LIMIT) ? over[c] + 1 : 0;
    weld[c] = (!s[c].on && s[c].i > I_WELDED) ? weld[c] + 1 : 0;
    if (over[c] >= TRIP_WINDOWS) {
      setRelay(c, false, FAULT_OVERCURRENT);
      Serial.printf("CH%d ตัดไฟ: %.2f A เกิน %.2f A\n", c + 1, s[c].i, I_LIMIT);
    } else if (weld[c] >= WELD_WINDOWS && s[c].fault != FAULT_WELDED) {
      setRelay(c, false, FAULT_WELDED);
    }
  }
}

// ---------------------------------------------------------------- JSON
// {"up":12,"net":1,"lim":8,"ch":[{"v":230.1,"i":1.23,"p":280.5,"pf":0.99,"e":1.234,"r":1,"f":0},...]}
static size_t stateJson(char *buf, size_t size) {
  Channel s[CH];
  snapshot(s, nullptr);
  int n = snprintf(buf, size, "{\"up\":%lu,\"net\":%d,\"lim\":%.1f,\"ch\":[",
                   (unsigned long)(millis() / 1000), mqttUp ? 1 : 0, I_LIMIT);
  for (int c = 0; c < CH; c++)
    n += snprintf(buf + n, size - n,
                  "%s{\"v\":%.1f,\"i\":%.2f,\"p\":%.1f,\"pf\":%.2f,\"e\":%.3f,\"r\":%d,\"f\":%d}",
                  c ? "," : "", s[c].v, s[c].i, s[c].p, s[c].pf, s[c].wh / 1000, s[c].on, s[c].fault);
  n += snprintf(buf + n, size - n, "]}");
  return n;
}

// {"ch":1,"on":true} | {"ch":0,"on":false} | {"ch":1,"reset":true}
static void parseCommand(const char *data, size_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, data, len)) return;
  if (!doc["ch"].is<int>()) return;
  const int ch = doc["ch"];
  if (ch < 0 || ch > CH) return;
  Command cmd;
  cmd.ch = ch;
  if (doc["reset"].is<bool>() && doc["reset"].as<bool>()) cmd.kind = Command::RESET_ENERGY;
  else if (doc["on"].is<bool>()) cmd.kind = doc["on"].as<bool>() ? Command::ON : Command::OFF;
  else return;
  if (ch == 0 && cmd.kind != Command::OFF) return;
  xQueueSend(commands, &cmd, 0);
}

// ---------------------------------------------------------------- เครือข่าย
static void networkTask(void *) {
  if (strlen(MQTT_HOST) == 0) vTaskDelete(nullptr);
  static WiFiClientSecure tls;
  static PubSubClient mqtt(tls);
  static char buf[512];
  tls.setCACert(ROOT_CA);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(768);
  mqtt.setCallback([](char *, uint8_t *p, unsigned int len) { parseCommand((const char *)p, len); });

  char id[24];
  snprintf(id, sizeof id, "plug-%08lx", (unsigned long)(ESP.getEfuseMac() >> 16));
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  uint32_t lastPub = 0;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      mqttUp = false;
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    if (!mqtt.connected()) {
      mqttUp = false;
      if (mqtt.connect(id, MQTT_USER, MQTT_PASS_, MQTT_BASE "/online", 1, true, "0")) {
        mqtt.publish(MQTT_BASE "/online", "1", true);
        mqtt.subscribe(MQTT_BASE "/cmd");
        mqttUp = true;
      } else {
        Serial.printf("MQTT ต่อไม่ได้ rc=%d\n", mqtt.state());
        vTaskDelay(pdMS_TO_TICKS(5000));
        continue;
      }
    }
    mqtt.loop();
    if (millis() - lastPub >= 1000) {
      lastPub = millis();
      stateJson(buf, sizeof buf);
      mqtt.publish(MQTT_BASE "/state", buf);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------------------------------------------------------------- เริ่มต้น
void setup() {
  // เขียนระดับ "ปิด" ก่อนเปลี่ยนเป็น OUTPUT รีเลย์จะได้ไม่กระตุกตอนบูต
  for (int c = 0; c < CH; c++) {
    digitalWrite(PIN_RELAY[c], RELAY_ACTIVE_LOW ? HIGH : LOW);
    pinMode(PIN_RELAY[c], OUTPUT);
    setRelay(c, false, FAULT_NONE);
  }
  Serial.begin(115200);
  Serial2.setTxBufferSize(1024);
  Serial2.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  analogSetAttenuation(ADC_11db);

  prefs.begin("plug", false);
  for (int c = 0; c < CH; c++) {
    char key[4] = {'e', (char)('0' + c), 0};
    state_[c].wh = prefs.getDouble(key, 0);
  }
  commands = xQueueCreate(8, sizeof(Command));
  xTaskCreatePinnedToCore(samplerTask, "sampler", 4096, nullptr, 1, nullptr, 1);
  xTaskCreatePinnedToCore(networkTask, "network", 10240, nullptr, 1, nullptr, 0);
}

void loop() {
  static uint32_t lastUart = 0, lastLog = 0, lastSave = 0;
  static double saved[CH] = {-1, -1, -1};
  static char rx[96];
  static size_t rxLen = 0;

  Command cmd;
  while (xQueueReceive(commands, &cmd, 0) == pdTRUE) handleCommand(cmd);
  protect();

  while (Serial2.available()) {
    const char ch = Serial2.read();
    if (ch == '\n') {
      if (rxLen < sizeof rx) parseCommand(rx, rxLen);
      rxLen = 0;
    } else if (rxLen < sizeof rx) {
      rx[rxLen++] = ch;          // บรรทัดยาวเกินจะถูกทิ้งทั้งบรรทัด
    }
  }

  const uint32_t now = millis();
  if (now - lastUart >= 500) {
    lastUart = now;
    char buf[512];
    const size_t n = stateJson(buf, sizeof buf);
    Serial2.write((const uint8_t *)buf, n);
    Serial2.write('\n');
  }
  if (now - lastLog >= 2000) {
    lastLog = now;
    Channel s[CH];
    snapshot(s, nullptr);
    for (int c = 0; c < CH; c++)
      Serial.printf("CH%d raw V=%.1fmV I=%.1fmV | %.1fV %.2fA %.1fW PF%.2f\n", c + 1,
                    s[c].rawV, s[c].rawI, s[c].v, s[c].i, s[c].p, s[c].pf);
  }
  if (now - lastSave >= SAVE_EVERY_MS) {
    lastSave = now;
    Channel s[CH];
    snapshot(s, nullptr);
    for (int c = 0; c < CH; c++)
      if (fabs(s[c].wh - saved[c]) >= 1) {
        saveEnergy(c, s[c].wh);
        saved[c] = s[c].wh;
      }
  }
  delay(10);
}
