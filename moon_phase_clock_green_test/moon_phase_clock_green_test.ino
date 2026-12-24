/*
  Moon Phase Clock -- GREEN STATE REBOOT TEST
  -------------------------------------------------------------------------
  Identical to the real sketch (same WiFi, API refresh, servo and LED code)
  except that computeState() is forced to STATE_SOON, so the green LEDs
  (GPIO5) stay on the whole time regardless of the real moon.

  Added for diagnosis:
    - Prints the reset reason on every boot (as text)
    - Counts boots in flash (survives resets, so you can see how many
      reboots happened even if you weren't watching the monitor)
    - Status line every 10 s shows uptime, free heap, lowest heap, WiFi RSSI

  How to read it:
    "Boot #" going up while you're in the test  -> the chip is rebooting
    Reset reason BROWNOUT                       -> power problem
    Reset reason PANIC / *_WDT                  -> software crash
    Uptime keeps climbing past 10+ minutes
    while the servo still pulses                -> NOT a reboot

  To clear the boot counter, send 'r' in the serial monitor.
  To compare against the other states, change FORCED_STATE below.
*/

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <esp_system.h>
#include <time.h>
#include <vector>
#include <algorithm>
#include <math.h>

// ======================= USER SETTINGS =======================
const char* WIFI_SSID = "Mugs only";
const char* WIFI_PASS = "imthirsty";

// Morro Bay, CA
const char* LATITUDE  = "35.3658";
const char* LONGITUDE = "-120.8499";

const char* USER_AGENT = "MoonPhaseClock/1.0 sameddudley@gmail.com";

const char* TIMEZONE_POSIX = "PST8PDT,M3.2.0,M11.1.0";
const int   STANDARD_UTC_OFFSET = -8;

// Pins
const int SERVO_PIN    = 10;
const int LED_UP_PIN   = 7;
const int LED_SOON_PIN = 5;
const int LED_DOWN_PIN = 6;

// SG90 calibration
const int NUM_MARKS = 9;
const float MARK_SPACING = 22.5f;
const int MARK_US[NUM_MARKS] = {2380, 2100, 1810, 1560, 1260, 990, 760, 540, 500};
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;
const int SERVO_SWEEP_DELAY_MS = 20;
const int SERVO_END_DELAY_MS = 80;
const int SERVO_SETTLE_MS = 800;
const bool SERVO_STAY_ATTACHED = false;

// Timing
const unsigned long REFRESH_INTERVAL_MS = 6UL * 60UL * 60UL * 1000UL;
const unsigned long RETRY_INTERVAL_MS   =  5UL * 60UL * 1000UL;
const unsigned long LED_UPDATE_MS       = 15UL * 1000UL;
const unsigned long STATUS_PRINT_MS     = 10UL * 1000UL;
const long RISING_SOON_SECONDS = 3600;
// =============================================================

enum MoonState { STATE_UNKNOWN, STATE_UP, STATE_SOON, STATE_DOWN };

// ---- TEST SETTING: which state to force. STATE_SOON = green. ----
const MoonState FORCED_STATE = STATE_SOON;

struct MoonEvent {
  time_t t;
  bool   rise;
};

struct DayInfo {
  int y, m, d;
  int tzOffset;
};

Servo servo;
Preferences prefs;

std::vector<MoonEvent> events;
float todayPhaseDeg = -1;
int   phaseDataDay  = -1;
String apiPhaseName = "?";
String apiIllum     = "?";

int   dataDay     = -1;
int   servoDay    = -1;
float servoAngle  = 0;

bool attempted = false;
bool lastOk = false;
unsigned long lastAttemptMs = 0;
unsigned long lastLedMs = 0;
MoonState lastState = STATE_UNKNOWN;

uint32_t bootCount = 0;

// ---------- helpers ----------

static long long daysFromCivil(int y, int m, int d) {
  y -= (m <= 2);
  const int era = (y >= 0 ? y : y - 399) / 400;
  const int yoe = y - era * 400;
  const int mp  = m + (m > 2 ? -3 : 9);
  const int doy = (153 * mp + 2) / 5 + d - 1;
  const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (long long)era * 146097LL + doe - 719468LL;
}

DayInfo dayWithOffset(int offsetDays) {
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  t.tm_mday += offsetDays;
  t.tm_isdst = -1;
  mktime(&t);
  DayInfo di;
  di.y = t.tm_year + 1900;
  di.m = t.tm_mon + 1;
  di.d = t.tm_mday;
  di.tzOffset = (t.tm_isdst > 0) ? STANDARD_UTC_OFFSET + 1 : STANDARD_UTC_OFFSET;
  return di;
}

int todayKey(const struct tm& t) { return (t.tm_year + 1900) * 1000 + t.tm_yday; }

int dayKeyNow() {
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  return todayKey(t);
}

const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "POWERON (normal power-up / USB plugged in)";
    case ESP_RST_EXT:       return "EXT (reset pin)";
    case ESP_RST_SW:        return "SW (esp_restart / software reset)";
    case ESP_RST_PANIC:     return "PANIC (crash / exception)";
    case ESP_RST_INT_WDT:   return "INT_WDT (interrupt watchdog)";
    case ESP_RST_TASK_WDT:  return "TASK_WDT (task watchdog)";
    case ESP_RST_WDT:       return "WDT (other watchdog)";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP wake";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (supply voltage dipped)";
    case ESP_RST_USB:       return "USB (USB peripheral reset)";
    default:                return "UNKNOWN";
  }
}

bool ensureWifi() {
  if (WiFi.status() == WL_CONNECTED) return true;
  Serial.print("Connecting to WiFi");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi OK, IP: ");
    Serial.println(WiFi.localIP());
    return true;
  }
  Serial.println("WiFi connect failed");
  return false;
}

bool httpGetJson(const String& url, JsonDocument& doc, JsonDocument& filter) {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.useHTTP10(true);
  client.setHandshakeTimeout(30);
  http.setConnectTimeout(20000);
  http.setTimeout(20000);
  http.setUserAgent(USER_AGENT);
  if (!http.begin(client, url)) {
    Serial.println("http.begin failed");
    return false;
  }
  int code = http.GET();
  if (code != 200) {
    Serial.printf("HTTP error %d (%s) for %s\n", code,
                  http.errorToString(code).c_str(), url.c_str());
    http.end();
    return false;
  }
  DeserializationError err =
      deserializeJson(doc, http.getStream(), DeserializationOption::Filter(filter));
  http.end();
  if (err) {
    Serial.printf("JSON error: %s\n", err.c_str());
    return false;
  }
  return true;
}

// ---------- MET Norway ----------

bool parseIsoTime(const char* s, time_t& out) {
  int y, mo, d, h, mi, oh = 0, om = 0;
  char sign = 'Z';
  int n = sscanf(s, "%d-%d-%dT%d:%d%c%d:%d", &y, &mo, &d, &h, &mi, &sign, &oh, &om);
  if (n < 5) return false;
  long long e = daysFromCivil(y, mo, d) * 86400LL + h * 3600LL + mi * 60LL;
  long off = oh * 3600L + om * 60L;
  if (sign == '+') e -= off;
  if (sign == '-') e += off;
  out = (time_t)e;
  return true;
}

const char* phaseName(float deg) {
  if (deg < 6 || deg > 354) return "New Moon";
  if (deg < 84)  return "Waxing Crescent";
  if (deg <= 96) return "First Quarter";
  if (deg < 174) return "Waxing Gibbous";
  if (deg <= 186) return "Full Moon";
  if (deg < 264) return "Waning Gibbous";
  if (deg <= 276) return "Last Quarter";
  return "Waning Crescent";
}

bool fetchDayEvents(int offsetDays, std::vector<MoonEvent>& out, bool isToday) {
  DayInfo di = dayWithOffset(offsetDays);
  char url[200];
  snprintf(url, sizeof(url),
           "https://api.met.no/weatherapi/sunrise/3.0/moon?lat=%s&lon=%s&date=%04d-%02d-%02d&offset=%c%02d:00",
           LATITUDE, LONGITUDE, di.y, di.m, di.d,
           di.tzOffset < 0 ? '-' : '+', abs(di.tzOffset));

  JsonDocument filter;
  filter["properties"]["moonphase"]        = true;
  filter["properties"]["moonrise"]["time"] = true;
  filter["properties"]["moonset"]["time"]  = true;

  JsonDocument doc;
  if (!httpGetJson(url, doc, filter)) return false;

  JsonObject data = doc["properties"];
  if (data.isNull() || !data["moonphase"].is<float>()) {
    Serial.println("Unexpected moon response");
    return false;
  }

  if (isToday) {
    todayPhaseDeg = data["moonphase"].as<float>();
    phaseDataDay  = dayKeyNow();
    apiPhaseName  = phaseName(todayPhaseDeg);
    float lit = (1.0f - cosf(todayPhaseDeg * (float)M_PI / 180.0f)) * 50.0f;
    apiIllum = String((int)roundf(lit)) + "%";
  }

  const char* rise = data["moonrise"]["time"];
  const char* set  = data["moonset"]["time"];
  time_t t;
  if (rise && parseIsoTime(rise, t)) out.push_back({t, true});
  if (set  && parseIsoTime(set, t))  out.push_back({t, false});
  return true;
}

bool refreshData(int today) {
  if (!ensureWifi()) return false;

  std::vector<MoonEvent> fresh;
  for (int off = -1; off <= 1; off++) {
    if (!fetchDayEvents(off, fresh, off == 0)) return false;
  }
  std::sort(fresh.begin(), fresh.end(),
            [](const MoonEvent& a, const MoonEvent& b) { return a.t < b.t; });
  events = fresh;
  dataDay = today;
  return true;
}

// ---------- servo ----------
void writeServoAngle(float angle) {
  angle = constrain(angle, 0.0f, 180.0f);
  int i = min((int)(angle / MARK_SPACING), NUM_MARKS - 2);
  float fraction = (angle - i * MARK_SPACING) / MARK_SPACING;
  int us = MARK_US[i] + (int)lroundf(fraction * (MARK_US[i + 1] - MARK_US[i]));
  servo.writeMicroseconds(us);
}

void moveServoTo(float target) {
  if (!servo.attached()) servo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  float cur = servoAngle;
  float step = (target > cur) ? 1.0f : -1.0f;
  while (fabsf(target - cur) > 1.0f) {
    cur += step;
    writeServoAngle(cur);
    delay(cur > 157.5f ? SERVO_END_DELAY_MS : SERVO_SWEEP_DELAY_MS);
  }
  writeServoAngle(target);
  delay(SERVO_SETTLE_MS);
  servoAngle = target;
  prefs.putFloat("angle", servoAngle);
  if (!SERVO_STAY_ATTACHED) servo.detach();
}

void maybeUpdateServo(const struct tm& nowTm) {
  int today = todayKey(nowTm);
  if (servoDay == today || phaseDataDay != today) return;

  float angle = todayPhaseDeg / 2.0f;
  Serial.printf("Servo -> %.1f deg (phase angle %.1f)\n", angle, todayPhaseDeg);
  moveServoTo(angle);
  servoDay = today;
}

// ---------- LEDs ----------
MoonState computeState(time_t now) {
  // TEST OVERRIDE: skip the real moon logic and report the forced state
  (void)now;
  return FORCED_STATE;
}

void setLeds(MoonState s) {
  digitalWrite(LED_UP_PIN,   s == STATE_UP   ? HIGH : LOW);
  digitalWrite(LED_SOON_PIN, s == STATE_SOON ? HIGH : LOW);
  digitalWrite(LED_DOWN_PIN, s == STATE_DOWN ? HIGH : LOW);
}

const char* stateName(MoonState s) {
  switch (s) {
    case STATE_UP:   return "UP";
    case STATE_SOON: return "DOWN, rising within 1 hour";
    case STATE_DOWN: return "DOWN";
    default:         return "unknown (no data yet)";
  }
}

void printEvents() {
  Serial.printf("MET Norway says today: %s, %s illuminated\n", apiPhaseName.c_str(), apiIllum.c_str());
  for (const MoonEvent& e : events) {
    struct tm lt;
    localtime_r(&e.t, &lt);
    Serial.printf("  %s %04d-%02d-%02d %02d:%02d local\n", e.rise ? "Moonrise" : "Moonset ",
                  lt.tm_year + 1900, lt.tm_mon + 1, lt.tm_mday, lt.tm_hour, lt.tm_min);
  }
}

void updateLeds() {
  MoonState s = computeState(time(nullptr));
  setLeds(s);
  if (s != lastState) {
    Serial.printf("Moon state: %s\n", stateName(s));
    lastState = s;
  }
}

unsigned long lastStatusMs = 0;
void printStatus(const struct tm& nowTm) {
  unsigned long up = millis() / 1000;
  Serial.printf("[%02d:%02d:%02d] boot#%lu up=%luh%02lum%02lus heap=%u min=%u rssi=%d state=%s servo=%.1f\n",
                nowTm.tm_hour, nowTm.tm_min, nowTm.tm_sec,
                (unsigned long)bootCount,
                up / 3600, (up / 60) % 60, up % 60,
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
                WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0,
                stateName(computeState(time(nullptr))), servoAngle);
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  unsigned long serialWaitStart = millis();
  while (!Serial && millis() - serialWaitStart < 5000) delay(10);
  delay(300);
  Serial.println("\nMoon Phase Clock starting  (GREEN STATE TEST)");

  // --- reboot diagnostics ---
  esp_reset_reason_t reason = esp_reset_reason();
  prefs.begin("moonclock", false);
  bootCount = prefs.getUInt("boots", 0) + 1;
  prefs.putUInt("boots", bootCount);
  Serial.printf("==== Boot #%lu | Reset reason: %d = %s ====\n",
                (unsigned long)bootCount, (int)reason, resetReasonName(reason));
  Serial.println("(send 'r' to reset the boot counter)");

  pinMode(LED_UP_PIN, OUTPUT);
  pinMode(LED_SOON_PIN, OUTPUT);
  pinMode(LED_DOWN_PIN, OUTPUT);
  setLeds(STATE_UNKNOWN);

  servoAngle = prefs.getFloat("angle", 0.0f);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  servo.setPeriodHertz(50);
  if (SERVO_STAY_ATTACHED) {
    servo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
    writeServoAngle(servoAngle);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.setAutoReconnect(true);
  ensureWifi();

  configTzTime(TIMEZONE_POSIX, "pool.ntp.org", "time.nist.gov");
  Serial.print("Waiting for NTP time");
  struct tm t;
  for (int i = 0; i < 40 && !getLocalTime(&t, 500); i++) Serial.print(".");
  Serial.println();
}

void loop() {
  // serial command: 'r' clears the boot counter
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      prefs.putUInt("boots", 0);
      bootCount = 0;
      Serial.println(">>> Boot counter cleared");
    }
  }

  struct tm nowTm;
  if (!getLocalTime(&nowTm, 200)) {
    delay(1000);
    return;
  }
  int today = todayKey(nowTm);

  // --- API refresh logic ---
  unsigned long wait = lastOk ? REFRESH_INTERVAL_MS : RETRY_INTERVAL_MS;
  bool dayChanged = (today != dataDay);
  bool due = !attempted || (millis() - lastAttemptMs >= wait) || (dayChanged && lastOk);
  if (due) {
    attempted = true;
    lastAttemptMs = millis();
    lastOk = refreshData(today);
    Serial.println(lastOk ? "Refresh OK" : "Refresh failed (keeping previous data)");
    if (lastOk) printEvents();
    updateLeds();
  }

  // --- servo ---
  maybeUpdateServo(nowTm);

  // --- LEDs ---
  if (millis() - lastLedMs >= LED_UPDATE_MS) {
    lastLedMs = millis();
    updateLeds();
  }

  // --- status line ---
  if (millis() - lastStatusMs >= STATUS_PRINT_MS) {
    lastStatusMs = millis();
    printStatus(nowTm);
  }

  delay(500);
}
