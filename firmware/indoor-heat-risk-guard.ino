/*
 * 室內熱傷害風險守護 Indoor Heat Risk Guard
 * ESP32 + SHT31 溫濕度 + HC-SR501 PIR 活動偵測
 *
 * 功能：
 *   - 讀取 SHT31 室內溫度 / 相對濕度（I2C，位址 0x44）
 *   - PIR 統計近 1 小時活動次數與最後活動時間，偵測活動量下降
 *   - 計算熱指數（Rothfusz）與室內 WBGT 近似（Stull 濕球公式）
 *   - 綜合風險分數 0-100（熱指數 / WBGT / 活動下降 / 補水間隔）
 *   - MQTT 發布 JSON 遙測與警示；訂閱指令可重置補水計時
 *   - LED + 蜂鳴器（選配）本地補水 / 高溫提醒
 *
 * 函式庫（Arduino Library Manager 安裝）：
 *   - Adafruit SHT31 Library（相依 Adafruit BusIO）
 *   - PubSubClient（MQTT）
 *
 * 注意：本程式為教學 / 展示用途，不是醫療器材，
 *       不能診斷或治療熱衰竭、中暑等疾病。
 */

#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_SHT31.h>
#include <PubSubClient.h>
#include <math.h>

// ---------- 使用者設定（請改成自己的環境，勿把真實密碼推上公開 repo） ----------
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

const char* MQTT_BROKER   = "broker.emqx.io";   // 公開測試 broker，正式部署請換成自己的
const uint16_t MQTT_PORT  = 1883;
const char* DEVICE_ID     = "indoor-heat-risk-guard-01";

const char* TOPIC_TELEMETRY = "indoor-heat-risk-guard/telemetry";
const char* TOPIC_ALERT     = "indoor-heat-risk-guard/alert";
const char* TOPIC_COMMAND   = "indoor-heat-risk-guard/command";

// ---------- 腳位 ----------
const int PIN_PIR    = 27;   // HC-SR501 OUT（3.3V 邏輯可直接接 ESP32）
const int PIN_LED    = 26;   // 提醒 LED（串 220Ω）
const int PIN_BUZZER = 25;   // 有源蜂鳴器（選配，不接也可運作）
const int PIN_SDA    = 21;   // SHT31 SDA
const int PIN_SCL    = 22;   // SHT31 SCL

// ---------- 參數 ----------
const unsigned long PUBLISH_INTERVAL_MS = 30000;  // 每 30 秒發布一次遙測
const int   BASELINE_PIR_1H   = 28;               // 平日同時段 PIR 基準次數（請依家庭校準）
const int   WATER_REMIND_MIN  = 90;               // 超過此分鐘未補水 -> 本地提醒
const float HEAT_INDEX_ALERT  = 38.0f;            // 熱指數警示門檻 (°C)
const int   RISK_ALERT_SCORE  = 75;               // 風險分數警示門檻

Adafruit_SHT31 sht31;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// PIR 活動統計：以分鐘為單位的環形緩衝，統計近 60 分鐘觸發次數
uint16_t pirPerMinute[60] = {0};
int pirMinuteIndex = 0;
unsigned long lastMinuteTick = 0;
volatile uint16_t pirThisMinute = 0;
volatile unsigned long lastMotionMs = 0;
bool pirPrevHigh = false;

unsigned long lastPublishMs = 0;
unsigned long lastWaterMs = 0;      // 上次補水確認時間（開機起算）
unsigned long lastAlertMs = 0;

// ---------- 熱傷害指標計算 ----------

// 熱指數（Rothfusz 迴歸，輸入 °C / %RH，輸出 °C）
float heatIndexC(float tempC, float rh) {
  float T = tempC * 9.0f / 5.0f + 32.0f;
  float R = rh;
  float hi = 0.5f * (T + 61.0f + (T - 68.0f) * 1.2f + R * 0.094f);
  if (hi >= 80.0f) {
    hi = -42.379f + 2.04901523f * T + 10.14333127f * R
       - 0.22475541f * T * R - 0.00683783f * T * T
       - 0.05481717f * R * R + 0.00122874f * T * T * R
       + 0.00085282f * T * R * R - 0.00000199f * T * T * R * R;
    if (R < 13.0f && T >= 80.0f && T <= 112.0f)
      hi -= ((13.0f - R) / 4.0f) * sqrtf((17.0f - fabsf(T - 95.0f)) / 17.0f);
    if (R > 85.0f && T >= 80.0f && T <= 87.0f)
      hi += ((R - 85.0f) / 10.0f) * ((87.0f - T) / 5.0f);
  }
  return (hi - 32.0f) * 5.0f / 9.0f;
}

// 濕球溫度近似（Stull, 2011），輸入 °C / %RH，輸出 °C
float wetBulbC(float t, float rh) {
  return t * atanf(0.151977f * sqrtf(rh + 8.313659f))
       + atanf(t + rh) - atanf(rh - 1.676331f)
       + 0.00391838f * powf(rh, 1.5f) * atanf(0.023101f * rh)
       - 4.686035f;
}

// 室內 WBGT 近似（無日照：0.7 * 濕球 + 0.3 * 室溫；黑球溫度以室溫近似）
float wbgtIndoorC(float tempC, float rh) {
  return 0.7f * wetBulbC(tempC, rh) + 0.3f * tempC;
}

float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// 綜合風險分數 0-100：熱指數 40% + WBGT 25% + 活動下降 20% + 補水間隔 15%
int riskScore(float hi, float wbgt, int pirCount1h, int sinceWaterMin) {
  float fHi    = clampf((hi - 27.0f) / (45.0f - 27.0f) * 100.0f, 0, 100);
  float fWbgt  = clampf((wbgt - 24.0f) / (33.0f - 24.0f) * 100.0f, 0, 100);
  float drop   = clampf((float)(BASELINE_PIR_1H - pirCount1h) / BASELINE_PIR_1H, 0, 1);
  float fAct   = clampf(drop * 130.0f, 0, 100);
  float fWater = clampf((sinceWaterMin - 45.0f) / (180.0f - 45.0f) * 100.0f, 0, 100);
  return (int)lroundf(fHi * 0.40f + fWbgt * 0.25f + fAct * 0.20f + fWater * 0.15f);
}

const char* riskLevel(int score) {
  if (score >= 75) return "high";
  if (score >= 55) return "medium-high";
  if (score >= 35) return "caution";
  return "low";
}

int pirCountLastHour() {
  int sum = pirThisMinute;
  for (int i = 0; i < 60; i++) sum += pirPerMinute[i];
  return sum;
}

// ---------- 連線 ----------
void connectWiFi() {
  Serial.printf("連接 Wi-Fi: %s\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println(WiFi.status() == WL_CONNECTED
                   ? "\nWi-Fi 已連接，IP: " + WiFi.localIP().toString()
                   : "\nWi-Fi 連接逾時，將於主迴圈重試");
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  Serial.printf("收到指令 [%s] %s\n", topic, msg.c_str());
  // 指令格式（JSON 或純文字皆可）：
  //   {"command":"water_done"}  -> 重置補水計時
  //   {"command":"beep"}        -> 蜂鳴器短鳴，測試本地提醒
  if (msg.indexOf("water_done") >= 0) {
    lastWaterMs = millis();
    Serial.println("已記錄補水，計時重置");
  } else if (msg.indexOf("beep") >= 0) {
    digitalWrite(PIN_BUZZER, HIGH); delay(200); digitalWrite(PIN_BUZZER, LOW);
  }
}

void connectMQTT() {
  if (mqtt.connected() || WiFi.status() != WL_CONNECTED) return;
  Serial.printf("連接 MQTT: %s:%u\n", MQTT_BROKER, MQTT_PORT);
  if (mqtt.connect(DEVICE_ID)) {
    Serial.println("MQTT 已連接");
    mqtt.subscribe(TOPIC_COMMAND);
  } else {
    Serial.printf("MQTT 連接失敗，rc=%d，稍後重試\n", mqtt.state());
  }
}

// ---------- 本地提醒 ----------
void localReminder(bool urgent) {
  // LED 閃爍；urgent 時蜂鳴器短鳴兩聲（避免長時間吵擾長者）
  for (int i = 0; i < (urgent ? 3 : 2); i++) {
    digitalWrite(PIN_LED, HIGH);
    if (urgent) digitalWrite(PIN_BUZZER, HIGH);
    delay(150);
    digitalWrite(PIN_LED, LOW);
    digitalWrite(PIN_BUZZER, LOW);
    delay(150);
  }
}

// ---------- 發布遙測 ----------
void publishTelemetry() {
  float tempC = sht31.readTemperature();
  float rh    = sht31.readHumidity();
  if (isnan(tempC) || isnan(rh)) {
    Serial.println("SHT31 讀取失敗，請檢查接線（SDA=21, SCL=22, 位址 0x44）");
    return;
  }

  int pir1h = pirCountLastHour();
  int lastMotionMin = (int)((millis() - lastMotionMs) / 60000UL);
  int sinceWaterMin = (int)((millis() - lastWaterMs) / 60000UL);
  float hi   = heatIndexC(tempC, rh);
  float wbgt = wbgtIndoorC(tempC, rh);
  int score  = riskScore(hi, wbgt, pir1h, sinceWaterMin);

  char payload[384];
  snprintf(payload, sizeof(payload),
    "{\"device\":\"%s\",\"uptime_s\":%lu,"
    "\"temp_c\":%.1f,\"rh_pct\":%.0f,"
    "\"heat_index_c\":%.1f,\"wbgt_indoor_c\":%.1f,"
    "\"pir_count_1h\":%d,\"last_motion_min_ago\":%d,"
    "\"since_water_min\":%d,\"risk_score\":%d,\"risk_level\":\"%s\"}",
    DEVICE_ID, millis() / 1000UL, tempC, rh, hi, wbgt,
    pir1h, lastMotionMin, sinceWaterMin, score, riskLevel(score));

  Serial.println(payload);
  if (mqtt.connected()) mqtt.publish(TOPIC_TELEMETRY, payload);

  // 警示條件：熱指數過高 / 風險分數過高 / 太久沒活動 / 太久未補水
  bool heatAlert     = hi >= HEAT_INDEX_ALERT;
  bool riskAlert     = score >= RISK_ALERT_SCORE;
  bool inactiveAlert = (pir1h <= 3 && millis() > 3600000UL);  // 開機滿 1 小時後才判斷
  bool waterAlert    = sinceWaterMin >= WATER_REMIND_MIN;

  if ((heatAlert || riskAlert || inactiveAlert || waterAlert) &&
      millis() - lastAlertMs > 10UL * 60000UL) {   // 警示最多每 10 分鐘一次
    lastAlertMs = millis();
    char alert[320];
    snprintf(alert, sizeof(alert),
      "{\"device\":\"%s\",\"heat_alert\":%s,\"risk_alert\":%s,"
      "\"inactive_alert\":%s,\"water_alert\":%s,"
      "\"heat_index_c\":%.1f,\"risk_score\":%d,"
      "\"pir_count_1h\":%d,\"since_water_min\":%d}",
      DEVICE_ID,
      heatAlert ? "true" : "false", riskAlert ? "true" : "false",
      inactiveAlert ? "true" : "false", waterAlert ? "true" : "false",
      hi, score, pir1h, sinceWaterMin);
    Serial.println(alert);
    if (mqtt.connected()) mqtt.publish(TOPIC_ALERT, alert);
    localReminder(heatAlert || riskAlert || inactiveAlert);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_BUZZER, LOW);

  Wire.begin(PIN_SDA, PIN_SCL);
  if (!sht31.begin(0x44)) {
    Serial.println("找不到 SHT31（0x44），請檢查接線；若 ADDR 腳接高電位請改 0x45");
  } else {
    Serial.println("SHT31 初始化完成");
  }

  lastMotionMs = millis();
  lastWaterMs = millis();
  lastMinuteTick = millis();

  connectWiFi();
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(512);
  connectMQTT();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) connectWiFi();
  if (!mqtt.connected()) connectMQTT();
  mqtt.loop();

  // PIR 上升緣計數（HC-SR501 觸發後維持高電位數秒，只計一次）
  bool pirHigh = digitalRead(PIN_PIR) == HIGH;
  if (pirHigh && !pirPrevHigh) {
    pirThisMinute++;
    lastMotionMs = millis();
  }
  pirPrevHigh = pirHigh;

  // 每分鐘把本分鐘計數寫入環形緩衝
  if (millis() - lastMinuteTick >= 60000UL) {
    lastMinuteTick = millis();
    pirPerMinute[pirMinuteIndex] = pirThisMinute;
    pirMinuteIndex = (pirMinuteIndex + 1) % 60;
    pirThisMinute = 0;
  }

  if (millis() - lastPublishMs >= PUBLISH_INTERVAL_MS) {
    lastPublishMs = millis();
    publishTelemetry();
  }
  delay(50);
}
