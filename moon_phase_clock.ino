/*
  Moon Phase Clock  --  ESP32 DOIT DevKit V1
  -------------------------------------------------------------------------
  Data source : MET Norway Sunrise 3.0 API (free, no key required)
                https://api.met.no/weatherapi/sunrise/3.0/documentation
                  - /moon -> moon phase angle, moonrise and moonset

  Servo (GPIO10): pointer left = New Moon, up = Full Moon, right = just before the
                  next New Moon (0 / 90 / 180 deg on the dial).
                  Angle = moon phase angle (0..360) / 2.
                  Moves after startup, then once per day shortly after local
                  midnight (sweeps slowly). Detaches between moves.

  LEDs (one GPIO per colour, 3 LEDs in parallel on each):
      GPIO7  = moon is UP
      GPIO5  = moon is DOWN but rises within the next hour
      GPIO6  = moon is DOWN and not rising within an hour

  Libraries (Arduino IDE Library Manager):
      - ESP32Servo   (Kevin Harrington / John K. Bennett)
      - ArduinoJson  (Benoit Blanchon), version 7.x
  Board: "DOIT ESP32 DEVKIT V1"  (esp32 board package by Espressif)
*/

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <Preferences.h>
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

// MET Norway rejects requests that don't identify themselves.
// Replace the address with your own email or project web page.
const char* USER_AGENT = "MoonPhaseClock/1.0 sameddudley@gmail.com";

// Pacific time with automatic daylight saving
const char* TIMEZONE_POSIX = "PST8PDT,M3.2.0,M11.1.0";
const int   STANDARD_UTC_OFFSET = -8;   // hours, used when DST is not in effect

// Pins
const int SERVO_PIN    = 10;  // was 18
const int LED_UP_PIN   = 7;   // was 19
const int LED_SOON_PIN = 5;   // unchanged
const int LED_DOWN_PIN = 6;   // unchanged

// SG90 calibration: measured pulse width (us) at each dial mark 0, 22.5, 45 ... 180
const int NUM_MARKS = 9;
const float MARK_SPACING = 22.5f;
const int MARK_US[NUM_MARKS] = {2380, 2100, 1810, 1560, 1260, 990, 760, 540, 500};
const int SERVO_MIN_US = 500;             // pulse limits for the servo library
const int SERVO_MAX_US = 2400;
const int SERVO_SWEEP_DELAY_MS = 20;      // ms per degree while moving (slow, gentle sweep)
const int SERVO_END_DELAY_MS = 80;        // slower past 157.5 deg
const int SERVO_SETTLE_MS = 800;          // let the hand arrive before detaching
const bool SERVO_STAY_ATTACHED = false;   // true: keep holding position; false: detach after moving

// Timing
const unsigned long REFRESH_INTERVAL_MS = 6UL * 60UL * 60UL * 1000UL;  // normal API refresh
const unsigned long RETRY_INTERVAL_MS   =  5UL * 60UL * 1000UL;  // retry after a failure
const unsigned long LED_UPDATE_MS       = 15UL * 1000UL;         // recompute LEDs from cached data
const unsigned long STATUS_PRINT_MS     = 10UL * 1000UL;         // serial status line (debug only)
const long RISING_SOON_SECONDS = 3600;                           // "within 1 hour of rising"
// =============================================================

struct MoonEvent {
  time_t t;     // UTC epoch
  bool   rise;  // true = moonrise, false = moonset
};

struct DayInfo {
  int y, m, d;
  int tzOffset;  // hours from UTC for that local date (for the API request)
};

enum MoonState { STATE_UNKNOWN, STATE_UP, STATE_SOON, STATE_DOWN };

Servo servo;
Preferences prefs;

std::vector<MoonEvent> events;     // moonrise/set for yesterday, today, tomorrow
float todayPhaseDeg = -1;  // 0 = new, 180 = full; -1 = no data
int   phaseDataDay  = -1;  // day key that todayPhaseDeg belongs to
String apiPhaseName = "?";
String apiIllum     = "?";

int   dataDay     = -1;   // day key of last successful full refresh
int   servoDay    = -1;   // day key of last servo move (-1 = move after startup)
float servoAngle  = 0;    // last servo angle (persisted)

bool attempted = false;
bool lastOk = false;
unsigned long lastAttemptMs = 0;
unsigned long lastLedMs = 0;
MoonState lastState = STATE_UNKNOWN;

// ---------- helpers ----------

// Days since 1970-01-01 for a civil date (proleptic Gregorian). Works without timegm().
static long long daysFromCivil(int y, int m, int d) {
  y -= (m <= 2);
  const int era = (y >= 0 ? y : y - 399) / 400;
  const int yoe = y - era * 400;
  const int mp  = m + (m > 2 ? -3 : 9);
  const int doy = (153 * mp + 2) / 5 + d - 1;
  const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (long long)era * 146097LL + doe - 719468LL;
}

// Local calendar date offset by N days from today, plus the UTC offset in force.
DayInfo dayWithOffset(int offsetDays) {
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  t.tm_mday += offsetDays;
  t.tm_isdst = -1;
  mktime(&t);  // normalizes the date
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

// GET a URL over HTTPS and parse the JSON (filtered to save RAM).
bool httpGetJson(const String& url, JsonDocument& doc, JsonDocument& filter) {
  WiFiClientSecure client;
  client.setInsecure();  // read-only public data; skips certificate-chain management
  HTTPClient http;
  http.useHTTP10(true);  // avoids chunked encoding so the stream parses cleanly
  client.setHandshakeTimeout(30);  // seconds
  http.setConnectTimeout(20000);   // milliseconds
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

// ---------- MET Norway: phase and moonrise / moonset for one local date ----------

// Parses "2026-11-05T02:43-05:00" (or ...Z) into a UTC epoch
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

  // Either event can be null (some days have no moonrise or no moonset)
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
// Estimates the pulse width between the two nearest measured marks
void writeServoAngle(float angle) {
  angle = constrain(angle, 0.0f, 180.0f);                // dial angle: 0 = left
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
  if (servoDay == today || phaseDataDay != today) return;  // done, or no data for today yet

  float angle = todayPhaseDeg / 2.0f;
  Serial.printf("Servo -> %.1f deg (phase angle %.1f)\n", angle, todayPhaseDeg);
  moveServoTo(angle);
  servoDay = today;
}

// ---------- LEDs ----------
MoonState computeState(time_t now) {
  if (events.empty()) return STATE_UNKNOWN;

  int lastIdx = -1;
  for (size_t i = 0; i < events.size(); i++) {
    if (events[i].t <= now) lastIdx = (int)i;
  }

  bool up;
  if (lastIdx >= 0) {
    up = events[lastIdx].rise;
  } else {
    // No event before now in our window: infer from the first upcoming one
    up = !events[0].rise;  // next event is a set -> moon is currently up
  }
  if (up) return STATE_UP;

  for (const MoonEvent& e : events) {
    if (e.rise && e.t > now) {
      return (e.t - now <= RISING_SOON_SECONDS) ? STATE_SOON : STATE_DOWN;
    }
  }
  return STATE_DOWN;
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
// Debug status line: current state, moon position, and the next rise/set
unsigned long lastStatusMs = 0;
void printStatus(const struct tm& nowTm) {
  time_t now = time(nullptr);
  MoonState s = computeState(now);

  Serial.printf("[%02d:%02d:%02d] state=%s | today: %s, %s lit | servo at %.1f deg",
                nowTm.tm_hour, nowTm.tm_min, nowTm.tm_sec, stateName(s),
                apiPhaseName.c_str(), apiIllum.c_str(), servoAngle);

  for (const MoonEvent& e : events) {
    if (e.t > now) {
      long mins = (long)((e.t - now) / 60);
      Serial.printf(" | next %s in %ldh %02ldm", e.rise ? "moonrise" : "moonset", mins / 60, mins % 60);
      break;
    }
  }
  Serial.println();
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  // The C3's USB serial reconnects after reset; wait (up to 5 s) for the monitor
  unsigned long serialWaitStart = millis();
  while (!Serial && millis() - serialWaitStart < 5000) delay(10);
  delay(300);
  Serial.println("\nMoon Phase Clock starting");

  pinMode(LED_UP_PIN, OUTPUT);
  pinMode(LED_SOON_PIN, OUTPUT);
  pinMode(LED_DOWN_PIN, OUTPUT);
  setLeds(STATE_UNKNOWN);

  prefs.begin("moonclock", false);
  servoAngle = prefs.getFloat("angle", 0.0f);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  servo.setPeriodHertz(50);
  if (SERVO_STAY_ATTACHED) {
    servo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
    writeServoAngle(servoAngle);  // hold the last known position (no movement after a reboot)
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
  struct tm nowTm;
  if (!getLocalTime(&nowTm, 200)) {  // clock not set yet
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

  // --- servo: once per day, shortly after local midnight (or first run of the day) ---
  maybeUpdateServo(nowTm);

  // --- LEDs from cached data ---
  if (millis() - lastLedMs >= LED_UPDATE_MS) {
    lastLedMs = millis();
    updateLeds();
  }

    // --- debug status line ---
  if (millis() - lastStatusMs >= STATUS_PRINT_MS) {
    lastStatusMs = millis();
    printStatus(nowTm);
  }

  delay(500);

}
