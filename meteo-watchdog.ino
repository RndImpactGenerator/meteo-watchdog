#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <NTPClient.h>
#include <WiFiUdp.h>
#include <EEPROM.h>
#include <Wire.h>
#include <Adafruit_BME280.h>
#include <Ticker.h>
#include <math.h>
#include <time.h>
#include <pgmspace.h>
#include <LittleFS.h>

// ================= НАСТРОЙКИ =================
#define RELAY_PIN 4
#define RELAY_ACTIVE_HIGH true
#define LED_PIN 2
#define LED_ACTIVE_LOW true
#define LED2_PIN 12
#define LED2_ACTIVE_LOW false
#define I2C_SDA 14
#define I2C_SCL 13
#define BUTTON_PIN 5

const unsigned long BUTTON_LONG_PRESS_MS    = 5000;
const unsigned long FACTORY_RESET_HOLD_MS   = 5000;
const unsigned long FACTORY_RESET_RELEASE_TIMEOUT_MS = 30000UL;
const int PULSE_SECONDS = 12;

const char* AP_SSID = "INTERNETRELAY";
const IPAddress AP_IP(192, 168, 10, 1);
const IPAddress AP_NETMASK(255, 255, 255, 0);

const long utcOffsetInSeconds = 3 * 3600;
const int EEPROM_SIZE = 4096;

// --- Watchdog ---
const unsigned long WIFI_LOST_TIMEOUT_MS  = 10UL * 60UL * 1000UL;
const unsigned long NTP_LOST_TIMEOUT_MS   = 90UL * 60UL * 1000UL;
const unsigned long WATCHDOG_COOLDOWN_MS  = 15UL * 60UL * 1000UL;
const int WATCHDOG_MAX_ATTEMPTS           = 3;
const unsigned long DAILY_FALLBACK_MS     = 24UL * 60UL * 60UL * 1000UL;

// --- Ping ---
const unsigned long PING_CHECK_INTERVAL_MS = 60000UL;
const int PING_CONNECT_TIMEOUT_MS = 2000;
const unsigned long NET_OK_TIMEOUT_MS = 120000UL;

// --- WiFi confirm ---
const unsigned long WIFI_CONFIRM_DELAY_MS = 30000UL;

// --- NTP ---
const char* ntpServers[] = {
  "ntp1.vniiftri.ru", "ntp2.vniiftri.ru", "ntp.msk-ix.ru",
  "ru.pool.ntp.org", "pool.ntp.org"
};
const int NTP_SERVERS_COUNT = sizeof(ntpServers) / sizeof(ntpServers[0]);
int currentNtpServer = 0;

// ================= EEPROM LAYOUT =================
#define HISTORY_SIZE 168
#define TEMP_EMPTY   INT16_MIN

#define TEMP_MAGIC_ADDR        8
#define TEMP_HISTORY_ADDR      9
#define TEMP_MAGIC             0xBB

#define WIFI_MAGIC_ADDR        345
#define WIFI_FLAGS_ADDR        346
#define WIFI_CURRENT_SSID_ADDR 347
#define WIFI_CURRENT_PASS_ADDR 380
#define WIFI_PREV_SSID_ADDR    445
#define WIFI_PREV_PASS_ADDR    478
#define WIFI_MAGIC             0xCC

#define WIFI_HAVE_CONFIG       0x01
#define WIFI_HAS_PREV          0x02
#define WIFI_FORCE_AP          0x04
#define WIFI_CURRENT_CONFIRMED 0x08

#define CAL_MAGIC_ADDR         543
#define CAL_MAGIC              0xEE
#define CAL_TEMP_ADDR          544
#define CAL_PRESS_ADDR         548
#define CAL_HUM_ADDR           552

#define PRESS_MAGIC_ADDR       556
#define PRESS_HISTORY_ADDR     557
#define PRESS_MAGIC            0xDD

#define HUM_MAGIC_ADDR         893
#define HUM_HISTORY_ADDR       894
#define HUM_MAGIC              0xAA

#define TEMP_MINMAX_ADDR       1230
#define PRESS_MINMAX_ADDR      1234
#define HUM_MINMAX_ADDR        1238

#define MINMAX_MAGIC_ADDR      1242
#define MINMAX_MAGIC           0x77

#define LOG_MAGIC_ADDR         1243
#define LOG_MAGIC              0xDD
#define LOG_MAGIC_CLEARED      0xDC
#define LOG_LEN_ADDR           1244
#define LOG_DATA_ADDR          1246
#define LOG_BLOB_MAX           2850

struct HistoryBlock { int16_t data[HISTORY_SIZE]; };

struct DayData {
  int dayNum, wday;
  bool weekend;
  float vals[24];
  float mn, mx, avg;
  int cnt;
};

// ================= ГЛОБАЛЬНЫЕ =================
WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, ntpServers[0], utcOffsetInSeconds, 60000);
ESP8266WebServer server(80);
Adafruit_BME280 bme;
bool bmeOk = false;

int16_t tempHistory[HISTORY_SIZE];
int16_t pressHistory[HISTORY_SIZE];
int16_t humHistory[HISTORY_SIZE];

int16_t tempMinGlobal = INT16_MAX, tempMaxGlobal = INT16_MIN;
int16_t pressMinGlobal = INT16_MAX, pressMaxGlobal = INT16_MIN;
int16_t humMinGlobal = INT16_MAX, humMaxGlobal = INT16_MIN;

float tempOffset = 0.0f;
float pressOffset = 0.0f;
float humOffset = 0.0f;

float currentTemp = NAN;
float currentPress = NAN;
float currentHum = NAN;

bool pulseActive = false;
unsigned long pulseStart = 0;
unsigned long lastNtpTry = 0;
unsigned long lastNtpSuccessMs = 0;
bool pendingManualReboot = false;
unsigned long pendingRebootAt = 0;
unsigned long noWifiSinceMs = 0;
unsigned long noInternetSinceMs = 0;
unsigned long watchdogHoldUntilMs = 0;
int watchdogAttemptCount = 0;
unsigned long uptimeSinceLastPulseMs = 0;

unsigned long lastSensorRead = 0;

char currentSsid[33] = "";
char currentPass[65] = "";
char prevSsid[33] = "";
char prevPass[65] = "";
uint8_t wifiFlags = 0;

bool apModeActive = false;
bool buttonIsPressed = false;
unsigned long buttonPressTime = 0;
unsigned long lastPingCheckMs = 0;
unsigned long lastPingSuccessMs = 0;
unsigned long wifiConnectedSince = 0;

unsigned long lastRecordedEpochHour = 0;
unsigned long lastSavedDay = 0;

Ticker ledTicker;
bool ledState = false;
enum LedMode { LED_STEADY, LED_BLINK_SLOW, LED_BLINK_2HZ, LED_BLINK_4HZ, LED_AP_MODE };
LedMode currentLedMode = LED_STEADY;
int apLedPhase = 0;

// ================= ЛОГ =================
char logBlob[LOG_BLOB_MAX + 1];
int logBlobLen = 0;

struct PendingLog {
  String msg;
  unsigned long millisAt;
};
static const int PENDING_LOG_MAX = 30;
PendingLog pendingLogs[PENDING_LOG_MAX];
int pendingLogCount = 0;

// ================= ДАТА/ВРЕМЯ =================
const char* monthNames[12] = {
  "января", "февраля", "марта", "апреля", "мая", "июня",
  "июля", "августа", "сентября", "октября", "ноября", "декабря"
};
const char* weekdaysShort[7] = {
  "вс", "пн", "вт", "ср", "чт", "пт", "сб"
};

bool epochValid() {
  return timeClient.getEpochTime() > 1600000000UL;
}

unsigned long getEpoch() {
  return timeClient.getEpochTime();
}

String formatDate(unsigned long epoch) {
  if (epoch < 1600000000UL) return "";
  time_t t = (time_t)epoch;
  struct tm* tm = gmtime(&t);
  if (!tm) return "";
  return String(tm->tm_mday) + " " + monthNames[tm->tm_mon] + " " +
         String(tm->tm_year + 1900);
}

String formatTimeHM(unsigned long epoch) {
  if (epoch < 1600000000UL) return "";
  time_t t = (time_t)epoch;
  struct tm* tm = gmtime(&t);
  if (!tm) return "";
  char buf[6];
  snprintf(buf, sizeof(buf), "%02d:%02d", tm->tm_hour, tm->tm_min);
  return String(buf);
}

String formatLogDate(unsigned long epoch) {
  if (epoch < 1600000000UL) return "??.?? ??:??:??";
  time_t t = (time_t)epoch;
  struct tm* tm = gmtime(&t);
  if (!tm) return "??.?? ??:??:??";
  char buf[20];
  snprintf(buf, sizeof(buf), "%02d.%02d %02d:%02d:%02d",
           tm->tm_mday, tm->tm_mon + 1, tm->tm_hour, tm->tm_min, tm->tm_sec);
  return String(buf);
}

// ================= EEPROM =================
void factoryResetEEPROM() {
  EEPROM.begin(EEPROM_SIZE);
  for (int i = 0; i < EEPROM_SIZE; i++) {
    EEPROM.write(i, 0xFF);
  }
  EEPROM.commit();
  EEPROM.end();
}

void initHistories() {
  for (int i = 0; i < HISTORY_SIZE; i++) {
    tempHistory[i] = TEMP_EMPTY;
    pressHistory[i] = TEMP_EMPTY;
    humHistory[i] = TEMP_EMPTY;
  }
  tempMinGlobal = INT16_MAX;  tempMaxGlobal = INT16_MIN;
  pressMinGlobal = INT16_MAX; pressMaxGlobal = INT16_MIN;
  humMinGlobal = INT16_MAX;   humMaxGlobal = INT16_MIN;
}

void loadAll() {
  EEPROM.begin(EEPROM_SIZE);
  initHistories();

  if (EEPROM.read(TEMP_MAGIC_ADDR) == TEMP_MAGIC) {
    HistoryBlock blk;
    EEPROM.get(TEMP_HISTORY_ADDR, blk);
    for (int i = 0; i < HISTORY_SIZE; i++) {
      int16_t v = blk.data[i];
      if (v == TEMP_EMPTY || (v >= -400 && v <= 800)) tempHistory[i] = v;
    }
  }

  if (EEPROM.read(PRESS_MAGIC_ADDR) == PRESS_MAGIC) {
    HistoryBlock blk;
    EEPROM.get(PRESS_HISTORY_ADDR, blk);
    for (int i = 0; i < HISTORY_SIZE; i++) {
      int16_t v = blk.data[i];
      if (v == TEMP_EMPTY || (v >= 1000 && v <= 9000)) pressHistory[i] = v;
    }
  }

  if (EEPROM.read(HUM_MAGIC_ADDR) == HUM_MAGIC) {
    HistoryBlock blk;
    EEPROM.get(HUM_HISTORY_ADDR, blk);
    for (int i = 0; i < HISTORY_SIZE; i++) {
      int16_t v = blk.data[i];
      if (v == TEMP_EMPTY || (v >= 0 && v <= 1000)) humHistory[i] = v;
    }
  }

  if (EEPROM.read(MINMAX_MAGIC_ADDR) == MINMAX_MAGIC) {
    EEPROM.get(TEMP_MINMAX_ADDR,  tempMinGlobal);
    EEPROM.get(TEMP_MINMAX_ADDR + 2,  tempMaxGlobal);
    EEPROM.get(PRESS_MINMAX_ADDR, pressMinGlobal);
    EEPROM.get(PRESS_MINMAX_ADDR + 2, pressMaxGlobal);
    EEPROM.get(HUM_MINMAX_ADDR,   humMinGlobal);
    EEPROM.get(HUM_MINMAX_ADDR + 2,   humMaxGlobal);
  }

  if (EEPROM.read(WIFI_MAGIC_ADDR) == WIFI_MAGIC) {
    wifiFlags = EEPROM.read(WIFI_FLAGS_ADDR);
    EEPROM.get(WIFI_CURRENT_SSID_ADDR, currentSsid);
    EEPROM.get(WIFI_CURRENT_PASS_ADDR, currentPass);
    EEPROM.get(WIFI_PREV_SSID_ADDR, prevSsid);
    EEPROM.get(WIFI_PREV_PASS_ADDR, prevPass);
    currentSsid[32] = '\0'; currentPass[64] = '\0';
    prevSsid[32] = '\0';    prevPass[64] = '\0';
  } else {
    wifiFlags = 0;
    currentSsid[0] = currentPass[0] = prevSsid[0] = prevPass[0] = '\0';
  }

  if (EEPROM.read(CAL_MAGIC_ADDR) == CAL_MAGIC) {
    EEPROM.get(CAL_TEMP_ADDR, tempOffset);
    EEPROM.get(CAL_PRESS_ADDR, pressOffset);
    EEPROM.get(CAL_HUM_ADDR, humOffset);
    if (!isfinite(tempOffset)  || tempOffset < -30.0f  || tempOffset > 30.0f)  tempOffset = 0.0f;
    if (!isfinite(pressOffset) || pressOffset < -50.0f || pressOffset > 50.0f) pressOffset = 0.0f;
    if (!isfinite(humOffset)   || humOffset < -50.0f   || humOffset > 50.0f)   humOffset = 0.0f;
  } else {
    tempOffset = 0.0f; pressOffset = 0.0f; humOffset = 0.0f;
  }

  logBlobLen = 0;
  logBlob[0] = '\0';
  if (EEPROM.read(LOG_MAGIC_ADDR) == LOG_MAGIC) {
    uint16_t len;
    EEPROM.get(LOG_LEN_ADDR, len);
    if (len > 0 && len <= LOG_BLOB_MAX) {
      for (uint16_t i = 0; i < len; i++) {
        logBlob[i] = (char)EEPROM.read(LOG_DATA_ADDR + i);
      }
      logBlob[len] = '\0';
      logBlobLen = len;
    }
  }
  // Если LOG_MAGIC_ADDR == LOG_MAGIC_CLEARED (0xDC) — лог намеренно очищен,
  // старые данные из EEPROM не загружаем.

  EEPROM.end();
}

void saveDailyState() {
  if (epochValid()) {
    flushPendingLogs();
    pruneOldLogs(getEpoch());
  }

  EEPROM.begin(EEPROM_SIZE);

  EEPROM.write(TEMP_MAGIC_ADDR, TEMP_MAGIC);
  HistoryBlock blk;
  for (int i = 0; i < HISTORY_SIZE; i++) blk.data[i] = tempHistory[i];
  EEPROM.put(TEMP_HISTORY_ADDR, blk);

  EEPROM.write(PRESS_MAGIC_ADDR, PRESS_MAGIC);
  for (int i = 0; i < HISTORY_SIZE; i++) blk.data[i] = pressHistory[i];
  EEPROM.put(PRESS_HISTORY_ADDR, blk);

  EEPROM.write(HUM_MAGIC_ADDR, HUM_MAGIC);
  for (int i = 0; i < HISTORY_SIZE; i++) blk.data[i] = humHistory[i];
  EEPROM.put(HUM_HISTORY_ADDR, blk);

  EEPROM.put(TEMP_MINMAX_ADDR,  tempMinGlobal);
  EEPROM.put(TEMP_MINMAX_ADDR + 2,  tempMaxGlobal);
  EEPROM.put(PRESS_MINMAX_ADDR, pressMinGlobal);
  EEPROM.put(PRESS_MINMAX_ADDR + 2, pressMaxGlobal);
  EEPROM.put(HUM_MINMAX_ADDR,   humMinGlobal);
  EEPROM.put(HUM_MINMAX_ADDR + 2,   humMaxGlobal);
  EEPROM.write(MINMAX_MAGIC_ADDR, MINMAX_MAGIC);

  EEPROM.write(LOG_MAGIC_ADDR, LOG_MAGIC);
  uint16_t len = (uint16_t)logBlobLen;
  if (len > LOG_BLOB_MAX) len = LOG_BLOB_MAX;
  EEPROM.put(LOG_LEN_ADDR, len);
  for (uint16_t i = 0; i < len; i++) {
    EEPROM.write(LOG_DATA_ADDR + i, (uint8_t)logBlob[i]);
  }

  EEPROM.commit();
  EEPROM.end();
}

void saveConfigToEEPROM() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.write(WIFI_MAGIC_ADDR, WIFI_MAGIC);
  EEPROM.write(WIFI_FLAGS_ADDR, wifiFlags);
  EEPROM.put(WIFI_CURRENT_SSID_ADDR, currentSsid);
  EEPROM.put(WIFI_CURRENT_PASS_ADDR, currentPass);
  EEPROM.put(WIFI_PREV_SSID_ADDR, prevSsid);
  EEPROM.put(WIFI_PREV_PASS_ADDR, prevPass);
  EEPROM.commit();
  EEPROM.end();
}

void saveCalToEEPROM() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.write(CAL_MAGIC_ADDR, CAL_MAGIC);
  EEPROM.put(CAL_TEMP_ADDR, tempOffset);
  EEPROM.put(CAL_PRESS_ADDR, pressOffset);
  EEPROM.put(CAL_HUM_ADDR, humOffset);
  EEPROM.commit();
  EEPROM.end();
}

// ================= Реле =================
void relayOn()  { digitalWrite(RELAY_PIN, RELAY_ACTIVE_HIGH ? HIGH : LOW); }
void relayOff() { digitalWrite(RELAY_PIN, RELAY_ACTIVE_HIGH ? LOW : HIGH); }
bool relayState() {
  return RELAY_ACTIVE_HIGH ? (digitalRead(RELAY_PIN) == HIGH)
                           : (digitalRead(RELAY_PIN) == LOW);
}

// ================= Светодиод =================
void ledOn()  {
  digitalWrite(LED_PIN, LED_ACTIVE_LOW ? LOW : HIGH);
  digitalWrite(LED2_PIN, LED2_ACTIVE_LOW ? LOW : HIGH);
}
void ledOff() {
  digitalWrite(LED_PIN, LED_ACTIVE_LOW ? HIGH : LOW);
  digitalWrite(LED2_PIN, LED2_ACTIVE_LOW ? HIGH : LOW);
}
void toggleLed() { ledState = !ledState; if (ledState) ledOn(); else ledOff(); }

void apLedTick() {
  if (apLedPhase == 0 || apLedPhase == 2 || apLedPhase == 4) ledOn();
  else ledOff();
  apLedPhase = (apLedPhase + 1) % 8;
}

void setLedMode(LedMode mode) {
  if (mode == currentLedMode) return;
  currentLedMode = mode;
  ledTicker.detach();
  switch (mode) {
    case LED_STEADY:     ledOn(); ledState = true; break;
    case LED_BLINK_SLOW: ledTicker.attach_ms(1000, toggleLed); break;
    case LED_BLINK_2HZ:  ledTicker.attach_ms(250, toggleLed); break;
    case LED_BLINK_4HZ:  ledTicker.attach_ms(125, toggleLed); break;
    case LED_AP_MODE:
      apLedPhase = 0;
      ledOn();
      ledTicker.attach_ms(250, apLedTick);
      break;
  }
}

// ================= Интернет =================
bool isNtpOk() {
  return (lastNtpSuccessMs != 0) && (millis() - lastNtpSuccessMs < NET_OK_TIMEOUT_MS);
}
bool isPingOk() {
  return (lastPingSuccessMs != 0) && (millis() - lastPingSuccessMs < NET_OK_TIMEOUT_MS);
}
bool isInternetOk() { return isNtpOk() || isPingOk(); }

bool pingCheck() {
  WiFiClient client;
  client.setTimeout(PING_CONNECT_TIMEOUT_MS);
  if (client.connect("ya.ru", 80)) { client.stop(); return true; }
  client.stop();
  if (client.connect("ozon.ru", 443)) { client.stop(); return true; }
  client.stop();
  return false;
}

// ================= Импульс =================
void startRebootPulse() {
  relayOn();
  pulseStart = millis();
  pulseActive = true;
  uptimeSinceLastPulseMs = millis();
}

// ================= Датчик BME280 =================
void readBME280() {
  if (!bmeOk) return;
  float t = bme.readTemperature();
  float p = bme.readPressure();
  float h = bme.readHumidity();

  if (!isnan(t) && t > -55.0 && t < 125.0) currentTemp = t + tempOffset;
  else currentTemp = NAN;

  if (!isnan(p) && p > 30000.0 && p < 110000.0) {
    float p_mmHg = p * 0.00750062f;
    currentPress = p_mmHg + pressOffset;
  } else {
    currentPress = NAN;
  }

  if (!isnan(h) && h >= 0.0 && h <= 100.0) currentHum = h + humOffset;
  else currentHum = NAN;
}

void recordHourlyValues(unsigned long epochHour) {
  int slot = (int)(epochHour % HISTORY_SIZE);

  int16_t tVal = isnan(currentTemp) ? TEMP_EMPTY : (int16_t)lround(currentTemp * 10.0f);
  tempHistory[slot] = tVal;
  if (tVal != TEMP_EMPTY) {
    if (tempMinGlobal == INT16_MAX || tVal < tempMinGlobal) tempMinGlobal = tVal;
    if (tempMaxGlobal == INT16_MIN || tVal > tempMaxGlobal) tempMaxGlobal = tVal;
  }

  int16_t pVal = isnan(currentPress) ? TEMP_EMPTY : (int16_t)lround(currentPress * 10.0f);
  pressHistory[slot] = pVal;
  if (pVal != TEMP_EMPTY) {
    if (pressMinGlobal == INT16_MAX || pVal < pressMinGlobal) pressMinGlobal = pVal;
    if (pressMaxGlobal == INT16_MIN || pVal > pressMaxGlobal) pressMaxGlobal = pVal;
  }

  int16_t hVal = isnan(currentHum) ? TEMP_EMPTY : (int16_t)lround(currentHum * 10.0f);
  humHistory[slot] = hVal;
  if (hVal != TEMP_EMPTY) {
    if (humMinGlobal == INT16_MAX || hVal < humMinGlobal) humMinGlobal = hVal;
    if (humMaxGlobal == INT16_MIN || hVal > humMaxGlobal) humMaxGlobal = hVal;
  }
}

void updateCurrentHourIfNeeded(unsigned long epoch) {
  unsigned long epochHour = epoch / 3600UL;
  int slot = (int)(epochHour % HISTORY_SIZE);

  if (epochHour > lastRecordedEpochHour) {
    lastRecordedEpochHour = epochHour;
    recordHourlyValues(epochHour);
    return;
  }

  if (epochHour == lastRecordedEpochHour) {
    if (!isnan(currentTemp) && tempHistory[slot] == TEMP_EMPTY) {
      int16_t tVal = (int16_t)lround(currentTemp * 10.0f);
      tempHistory[slot] = tVal;
      if (tempMinGlobal == INT16_MAX || tVal < tempMinGlobal) tempMinGlobal = tVal;
      if (tempMaxGlobal == INT16_MIN || tVal > tempMaxGlobal) tempMaxGlobal = tVal;
    }
    if (!isnan(currentPress) && pressHistory[slot] == TEMP_EMPTY) {
      int16_t pVal = (int16_t)lround(currentPress * 10.0f);
      pressHistory[slot] = pVal;
      if (pressMinGlobal == INT16_MAX || pVal < pressMinGlobal) pressMinGlobal = pVal;
      if (pressMaxGlobal == INT16_MIN || pVal > pressMaxGlobal) pressMaxGlobal = pVal;
    }
    if (!isnan(currentHum) && humHistory[slot] == TEMP_EMPTY) {
      int16_t hVal = (int16_t)lround(currentHum * 10.0f);
      humHistory[slot] = hVal;
      if (humMinGlobal == INT16_MAX || hVal < humMinGlobal) humMinGlobal = hVal;
      if (humMaxGlobal == INT16_MIN || hVal > humMaxGlobal) humMaxGlobal = hVal;
    }
  }
}

// ================= ЛОГ =================
unsigned long ymdhmsToEpoch(int y, int m, int d, int h, int mi, int s) {
  unsigned long days = 0;
  for (int yy = 1970; yy < y; yy++) {
    bool leap = (yy % 4 == 0 && (yy % 100 != 0 || yy % 400 == 0));
    days += leap ? 366 : 365;
  }
  int mdays[] = {31,28,31,30,31,30,31,31,30,31,30,31};
  bool leap = (y % 4 == 0 && (y % 100 != 0 || y % 400 == 0));
  if (leap) mdays[1] = 29;
  for (int mm = 0; mm < m; mm++) days += mdays[mm];
  days += d - 1;
  return days * 86400UL + h * 3600UL + mi * 60UL + s;
}

unsigned long parseLogLineEpoch(const char* line, unsigned long nowEpoch) {
  int dd, mo, hh, mi, ss;
  if (sscanf(line, "%d.%d %d:%d:%d", &dd, &mo, &hh, &mi, &ss) != 5) return 0;
  if (mo < 1 || mo > 12 || dd < 1 || dd > 31) return 0;

  time_t t = (time_t)nowEpoch;
  struct tm* tm = gmtime(&t);
  if (!tm) return 0;
  int year = tm->tm_year + 1900;

  unsigned long ep = ymdhmsToEpoch(year, mo - 1, dd, hh, mi, ss);
  if (ep > nowEpoch + 86400UL) {
    ep = ymdhmsToEpoch(year - 1, mo - 1, dd, hh, mi, ss);
  }
  return ep;
}

void pruneOldLogs(unsigned long nowEpoch) {
  const unsigned long MAX_AGE = 7UL * 86400UL;
  if (nowEpoch < MAX_AGE) return;
  unsigned long cutoff = nowEpoch - MAX_AGE;

  while (logBlobLen > 0) {
    char* nl = (char*)memchr(logBlob, '\n', logBlobLen);
    int lineLen = nl ? (nl - logBlob + 1) : logBlobLen;

    unsigned long lineEpoch = parseLogLineEpoch(logBlob, nowEpoch);
    if (lineEpoch == 0) break;

    if (lineEpoch < cutoff) {
      memmove(logBlob, logBlob + lineLen, logBlobLen - lineLen);
      logBlobLen -= lineLen;
      logBlob[logBlobLen] = '\0';
    } else break;
  }
}

void addLogNow(const String& msg, unsigned long epoch) {
  String line = formatLogDate(epoch) + " " + msg + "\n";
  int lineLen = line.length();
  if (lineLen > LOG_BLOB_MAX) return;

  while (logBlobLen + lineLen > LOG_BLOB_MAX && logBlobLen > 0) {
    char* nl = (char*)memchr(logBlob, '\n', logBlobLen);
    if (nl) {
      int dropLen = (nl - logBlob) + 1;
      memmove(logBlob, logBlob + dropLen, logBlobLen - dropLen);
      logBlobLen -= dropLen;
    } else {
      logBlobLen = 0;
      break;
    }
  }

  memcpy(logBlob + logBlobLen, line.c_str(), lineLen);
  logBlobLen += lineLen;
  logBlob[logBlobLen] = '\0';
}

void addLog(const String& msg) {
  if (epochValid()) {
    addLogNow(msg, getEpoch());
  } else if (pendingLogCount < PENDING_LOG_MAX) {
    pendingLogs[pendingLogCount].msg = msg;
    pendingLogs[pendingLogCount].millisAt = millis();
    pendingLogCount++;
  }
}

void flushPendingLogs() {
  if (!epochValid()) return;
  unsigned long nowMs = millis();
  unsigned long nowEpoch = getEpoch();
  for (int i = 0; i < pendingLogCount; i++) {
    unsigned long secondsAgo = (nowMs - pendingLogs[i].millisAt) / 1000UL;
    unsigned long epochAt = nowEpoch - secondsAgo;
    addLogNow(pendingLogs[i].msg, epochAt);
  }
  pendingLogCount = 0;
}

void clearLog() {
  logBlobLen = 0;
  logBlob[0] = '\0';
  pendingLogCount = 0;
  addLog("лог очищен");

  EEPROM.begin(EEPROM_SIZE);
  EEPROM.write(LOG_MAGIC_ADDR, LOG_MAGIC_CLEARED);
  EEPROM.commit();
  EEPROM.end();
}

bool lastWifiConnected = false;
bool lastNtpOk = false;
bool lastPingOk = false;
bool lastInternetOk = false;

void updateEventLogs() {
  bool wifiNow = (WiFi.status() == WL_CONNECTED);
  if (wifiNow && !lastWifiConnected) addLog("wi-fi соединение установлено");
  if (!wifiNow && lastWifiConnected) addLog("wi-fi соединение потеряно");
  lastWifiConnected = wifiNow;

  bool ntpNow = isNtpOk();
  if (ntpNow && !lastNtpOk) addLog("интернет ок (NTP)");
  lastNtpOk = ntpNow;

  bool pingNow = isPingOk();
  if (pingNow && !lastPingOk) addLog("интернет ок (ping)");
  lastPingOk = pingNow;

  bool netNow = isInternetOk();
  if (!netNow && lastInternetOk) addLog("интернет потерян");
  lastInternetOk = netNow;
}

// ================= Хелперы строк =================
String makeTempValStr() {
  if (!bmeOk || isnan(currentTemp)) return "—";
  float v = currentTemp;
  if (fabs(v) < 0.05f) v = 0.0f;
  String s = String(v, 1);
  if (v > 0.0f) s = "+" + s;
  return s + "°C";
}

String makePressValStr() {
  if (!bmeOk || isnan(currentPress)) return "—";
  return String((int)lround(currentPress)) + " мм рт.ст.";
}

String makeHumValStr() {
  if (!bmeOk || isnan(currentHum)) return "—";
  return String((int)lround(currentHum)) + " %";
}

String makeWifiStr() {
  return (WiFi.status() == WL_CONNECTED) ? String(WiFi.RSSI()) + " dBm"
                                         : "нет связи";
}

String makeNetStr() {
  return isInternetOk() ? (isNtpOk() ? "ok (NTP)" : "ok (ping)") : "нет";
}

String fmtGlobalTemp(int16_t v, bool isMin) {
  if (v == INT16_MAX || v == INT16_MIN) return String(isMin ? "min —" : "max —");
  return String(isMin ? "min " : "max ") + String(v / 10.0f, 1) + " °C";
}

String fmtGlobalPress(int16_t v, bool isMin) {
  if (v == INT16_MAX || v == INT16_MIN) return String(isMin ? "min —" : "max —");
  return String(isMin ? "min " : "max ") + String((int)lround(v / 10.0f)) + " мм";
}

String fmtGlobalHum(int16_t v, bool isMin) {
  if (v == INT16_MAX || v == INT16_MIN) return String(isMin ? "min —" : "max —");
  return String(isMin ? "min " : "max ") + String((int)lround(v / 10.0f)) + " %";
}

// ================= ГРАФИК =================
void computeDays(DayData* days, unsigned long nowEpoch, int16_t* history) {
  unsigned long todayStart = (nowEpoch / 86400UL) * 86400UL;
  unsigned long currentHour = nowEpoch / 3600UL;

  for (int i = 0; i < 7; i++) {
    long dayStart = (long)todayStart + (long)(i - 6) * 86400L;
    time_t t = (time_t)dayStart;
    struct tm* tm = gmtime(&t);

    days[i].dayNum = tm ? tm->tm_mday : 0;
    days[i].wday   = tm ? tm->tm_wday : 0;
    days[i].weekend = (days[i].wday == 0 || days[i].wday == 6);

    for (int h = 0; h < 24; h++) days[i].vals[h] = NAN;

    unsigned long dayHour0 = (unsigned long)dayStart / 3600UL;
    float mn = 1e9f, mx = -1e9f, sum = 0.0f;
    int cnt = 0;

    for (int h = 0; h < 24; h++) {
      unsigned long eh = dayHour0 + (unsigned long)h;
      if (eh > currentHour) continue;
      int slot = (int)(eh % HISTORY_SIZE);
      int16_t v = history[slot];
      if (v == TEMP_EMPTY) continue;
      float tv = v / 10.0f;
      days[i].vals[h] = tv;
      if (tv < mn) mn = tv;
      if (tv > mx) mx = tv;
      sum += tv;
      cnt++;
    }

    days[i].mn = mn;
    days[i].mx = mx;
    days[i].avg = cnt ? sum / cnt : 0.0f;
    days[i].cnt = cnt;
  }
}

void computeScale(DayData* days, float& yMinT, float& yMaxT, float& step) {
  float gMin = 1e9f, gMax = -1e9f;
  for (int i = 0; i < 7; i++) {
    if (days[i].cnt == 0) continue;
    if (days[i].mn < gMin) gMin = days[i].mn;
    if (days[i].mx > gMax) gMax = days[i].mx;
  }
  if (gMin > gMax) { yMinT = -30; yMaxT = 40; step = 10; return; }

  float range = gMax - gMin;
  float pad = (range < 5.0f) ? 2.5f : range * 0.1f;
  yMinT = gMin - pad;
  yMaxT = gMax + pad;

  float totalRange = yMaxT - yMinT;
  if      (totalRange <= 5)  step = 1;
  else if (totalRange <= 10) step = 2;
  else if (totalRange <= 30) step = 5;
  else if (totalRange <= 70) step = 10;
  else                       step = 20;
}

bool anyValidDays(DayData* days) {
  for (int i = 0; i < 7; i++) if (days[i].cnt > 0) return true;
  return false;
}

String buildScaleSvg(float yMinT, float yMaxT, float step) {
  const int SCALE_W = 50;
  const int CELL_W = 120;
  const int CHART_RIGHT = SCALE_W + 7 * CELL_W;
  const int FRAME_Y = 35;
  const int FRAME_H = 120;
  const float FRAME_BOTTOM = FRAME_Y + FRAME_H;

  String s;
  s.reserve(1800);
  float range = yMaxT - yMinT;
  if (range < 0.01f) range = 1.0f;

  float startT = ceil(yMinT / step) * step;
  for (float t = startT; t <= yMaxT + 0.01f; t += step) {
    float y = FRAME_BOTTOM - (t - yMinT) / range * FRAME_H;
    if (y < FRAME_Y - 0.5f || y > FRAME_BOTTOM + 0.5f) continue;

    s += "<line x1='" + String(SCALE_W) + "' y1='" + String(y, 1) +
         "' x2='" + String(CHART_RIGHT) + "' y2='" + String(y, 1) +
         "' stroke='#666' stroke-width='0.8' stroke-dasharray='2,2'/>";
    s += "<text x='" + String(SCALE_W - 5) + "' y='" + String(y + 4, 1) +
         "' text-anchor='end' font-size='10' fill='#fff'>" +
         String((int)round(t)) + "</text>";
    s += "<text x='" + String(CHART_RIGHT + 5) + "' y='" + String(y + 4, 1) +
         "' text-anchor='start' font-size='10' fill='#fff'>" +
         String((int)round(t)) + "</text>";
  }
  return s;
}

String pickLineColor(float v, bool useSignColor, const char* fixedColor) {
  if (useSignColor) {
    if (v >  0.001f) return "#c00";
    if (v < -0.001f) return "#06c";
    return "#c00";
  }
  return String(fixedColor);
}

String buildDaySvg(const DayData& d, int idx, float yMinT, float yMaxT,
                   bool useSignColor, const char* fixedColor, int decimals) {
  const int SCALE_W = 50;
  const int CELL_W = 120;
  const int FRAME_Y = 35;
  const int FRAME_H = 120;
  const float FRAME_BOTTOM = FRAME_Y + FRAME_H;

  int cellX = SCALE_W + idx * CELL_W;
  int centerX = cellX + CELL_W / 2;
  float range = yMaxT - yMinT;
  if (range < 0.01f) range = 1.0f;

  String s;
  s.reserve(1400);

  s += "<text x='" + String(centerX) + "' y='14' text-anchor='middle' "
       "font-size='13' font-weight='bold' fill='#fff'>" +
       String(d.dayNum) + "</text>";
  s += "<text x='" + String(centerX) + "' y='27' text-anchor='middle' "
       "font-size='11' fill='" + String(d.weekend ? "#c00" : "#fff") + "'>" +
       String(weekdaysShort[d.wday]) + "</text>";

  const char* frameStroke = d.weekend ? "#c00" : "#888";
  s += "<rect x='" + String(cellX + 3) + "' y='" + String(FRAME_Y) +
       "' width='" + String(CELL_W - 6) + "' height='" + String(FRAME_H) +
       "' fill='none' stroke='" + String(frameStroke) + "' stroke-width='1'/>";

  if (d.cnt > 0) {
    String curPoints;
    String curColor;
    float prevX = 0, prevY = 0;
    bool hasPrev = false;

    for (int h = 0; h < 24; h++) {
      if (isnan(d.vals[h])) {
        if (curPoints.length() > 0) {
          s += "<polyline points='" + curPoints + "' fill='none' stroke='" +
               curColor + "' stroke-width='1.5' stroke-linejoin='round'/>";
          curPoints = "";
        }
        hasPrev = false;
        continue;
      }

      float x = (cellX + 5) + (float)h * ((CELL_W - 10) / 23.0f);
      float y = FRAME_BOTTOM - (d.vals[h] - yMinT) / range * FRAME_H;

      if (!hasPrev) { prevX = x; prevY = y; hasPrev = true; continue; }

      String color = pickLineColor(d.vals[h], useSignColor, fixedColor);
      if (useSignColor && d.vals[h] >= -0.001f && d.vals[h] <= 0.001f && curColor.length() > 0) {
        color = curColor;
      }

      if (curPoints.length() == 0 || color != curColor) {
        if (curPoints.length() > 0) {
          s += "<polyline points='" + curPoints + "' fill='none' stroke='" +
               curColor + "' stroke-width='1.5' stroke-linejoin='round'/>";
        }
        curColor = color;
        curPoints = String(prevX, 1) + "," + String(prevY, 1) + " " +
                    String(x, 1) + "," + String(y, 1);
      } else {
        curPoints += " " + String(x, 1) + "," + String(y, 1);
      }
      prevX = x; prevY = y;
    }

    if (curPoints.length() > 0) {
      s += "<polyline points='" + curPoints + "' fill='none' stroke='" +
           curColor + "' stroke-width='1.5' stroke-linejoin='round'/>";
    }

    for (int h = 0; h < 24; h++) {
      if (isnan(d.vals[h])) continue;
      bool prevOk = (h > 0) && !isnan(d.vals[h - 1]);
      bool nextOk = (h < 23) && !isnan(d.vals[h + 1]);
      if (!prevOk && !nextOk) {
        float x = (cellX + 5) + (float)h * ((CELL_W - 10) / 23.0f);
        float y = FRAME_BOTTOM - (d.vals[h] - yMinT) / range * FRAME_H;
        String color = pickLineColor(d.vals[h], useSignColor, fixedColor);
        s += "<circle cx='" + String(x, 1) + "' cy='" + String(y, 1) +
             "' r='1.8' fill='" + color + "'/>";
      }
    }
  }

  auto fmtDayVal = [decimals](float v) -> String {
    if (decimals == 0) return String((int)lround(v));
    return String(v, 1);
  };

  String minS = d.cnt ? fmtDayVal(d.mn) : "-";
  String maxS = d.cnt ? fmtDayVal(d.mx) : "-";
  String avgS = d.cnt ? fmtDayVal(d.avg) : "-";

  s += "<text x='" + String(cellX + 5) + "' y='168' font-size='8' fill='#fff'>min: " + minS + "</text>";
  s += "<text x='" + String(cellX + 5) + "' y='178' font-size='8' fill='#fff'>max: " + maxS + "</text>";
  s += "<text x='" + String(cellX + 5) + "' y='188' font-size='8' fill='#fff'>ср: " + avgS + "</text>";
  return s;
}

String buildWeekChartSvg(DayData* days, float yMinT, float yMaxT, float step,
                         bool useSignColor, const char* fixedColor, int decimals) {
  String s;
  s.reserve(6500);
  s += "<svg viewBox='0 0 950 200' style='width:100%; height:auto; display:block;'>";
  s += buildScaleSvg(yMinT, yMaxT, step);
  for (int i = 0; i < 7; i++)
    s += buildDaySvg(days[i], i, yMinT, yMaxT, useSignColor, fixedColor, decimals);
  s += "</svg>";
  return s;
}

String buildChartBlock(unsigned long ep, int16_t* history, const char* title,
                       bool useSignColor, const char* fixedColor, int decimals) {
  String s;
  DayData days[7];
  computeDays(days, ep, history);
  float yMinT, yMaxT, step;
  computeScale(days, yMinT, yMaxT, step);
  bool anyData = anyValidDays(days);

  s += "<div style='text-align:center; font-size:22px; color:#ffd700; margin-top:16px; "
       "font-weight:normal; font-style:italic;'>" + String(title) + "</div>";

  if (ep < 1600000000UL) {
    s += "<div style='text-align:center; color:#aaa; padding:20px;'>"
         "Нет времени NTP — график недоступен.</div>";
  } else if (!anyData) {
    s += "<div style='text-align:center; color:#aaa; padding:20px;'>"
         "Данных для графика пока нет.</div>";
  } else {
    s += "<div style='overflow-x:auto; margin-top:6px;'><div style='min-width:640px;'>";
    s += buildWeekChartSvg(days, yMinT, yMaxT, step, useSignColor, fixedColor, decimals);
    s += "</div></div>";
  }
  return s;
}

String buildLogHtml() {
  String s;
  s.reserve(logBlobLen + pendingLogCount * 60 + 500);
  s += "<div style='max-width:900px; margin:0 auto; max-height:220px; "
       "overflow:auto; text-align:left; font-size:12px; border:1px solid #555; "
       "padding:8px; background:#222; color:#fff; border-radius:6px; "
       "white-space:pre-wrap;'>";

  if (logBlobLen == 0 && pendingLogCount == 0) {
    s += "<span style='color:#888;'>лог пуст</span>";
  } else {
    if (logBlobLen > 0) s += String(logBlob);
    for (int i = 0; i < pendingLogCount; i++) {
      s += "[ожидание времени] " + pendingLogs[i].msg + "\n";
    }
  }
  s += "</div>";
  return s;
}

// ================= FAVICON (роутер) =================
static const char FAVICON_SVG[] PROGMEM =
  "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 64 64'>"
  "<rect width='64' height='64' rx='12' fill='#eef4ff'/>"
  "<rect x='16' y='34' width='32' height='14' rx='4' fill='#2b6cb0'/>"
  "<rect x='20' y='38' width='5' height='3' rx='1' fill='#9ae6b4'/>"
  "<rect x='28' y='38' width='5' height='3' rx='1' fill='#f6e05e'/>"
  "<rect x='36' y='38' width='5' height='3' rx='1' fill='#fc8181'/>"
  "<line x1='22' y1='34' x2='22' y2='18' stroke='#2b6cb0' stroke-width='3' stroke-linecap='round'/>"
  "<line x1='42' y1='34' x2='42' y2='18' stroke='#2b6cb0' stroke-width='3' stroke-linecap='round'/>"
  "<circle cx='22' cy='16' r='3' fill='#2b6cb0'/>"
  "<circle cx='42' cy='16' r='3' fill='#2b6cb0'/>"
  "<rect x='14' y='48' width='36' height='4' rx='2' fill='#90cdf4'/>"
  "</svg>";

void handleFavicon() {
  server.send_P(200, "image/svg+xml", FAVICON_SVG);
}

// ================= /help — руководство из LittleFS =================
void handleHelp() {
  File f = LittleFS.open("/manual.html", "r");
  if (!f) {
    server.send(404, "text/plain; charset=utf-8",
                "manual.html не найден в LittleFS.\n"
                "Заливайте файлы через Arduino IDE: Ctrl+Shift+P → "
                "Upload LittleFS to Pico/ESP8266/ESP32.");
    return;
  }
  server.streamFile(f, "text/html");
  f.close();
}

// ================= /status — JSON для автообновления =================
void handleStatus() {
  unsigned long ep = getEpoch();
  String dateStr = (ep >= 1600000000UL) ? formatDate(ep) : "ожидание NTP";
  String timeStr = (ep >= 1600000000UL) ? formatTimeHM(ep) : "";

  String json;
  json.reserve(320);
  json += "{\"date\":\"" + dateStr + "\",";
  json += "\"time\":\"" + timeStr + "\",";
  json += "\"wifi\":\"" + makeWifiStr() + "\",";
  json += "\"net\":\""  + makeNetStr()  + "\",";
  json += "\"temp\":\"" + makeTempValStr() + "\",";
  json += "\"press\":\"" + makePressValStr() + "\",";
  json += "\"hum\":\"" + makeHumValStr() + "\",";
  json += "\"epoch\":" + String(ep) + "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", json);
}

// ================= Веб: обычный режим (потоковая отдача) =================
void handleNormalRoot() {
  unsigned long ep = getEpoch();
  String dateStr = (ep >= 1600000000UL) ? formatDate(ep) : "ожидание NTP";
  String timeStr = (ep >= 1600000000UL) ? formatTimeHM(ep) : "";

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html; charset=utf-8", "");

  // ---------- Шапка ----------
  {
    String head;
    head.reserve(3200);

    head += "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
            "<meta name='viewport' content='width=device-width, initial-scale=1'>"
            "<link rel='icon' type='image/svg+xml' href='/favicon.svg'>"
            "<title>Погода и интернет</title></head>"
            "<body style='font-family:sans-serif; margin:16px; background:#333; color:#fff;'>";

    head += "<div style='text-align:center; font-size:22px; font-weight:bold; color:#fff;'>"
            "<span id='nowDate'>" + dateStr + "</span></div>";
    head += "<div style='text-align:center; font-size:22px; font-weight:bold; color:#fff;'>"
            "<span id='nowTime'>" + timeStr + "</span></div>";

    head += "<div style='text-align:center; margin-top:6px; font-size:15px; color:#0df;'>"
            "wi-fi: <span id='wifi'>" + makeWifiStr() + "</span></div>";
    head += "<div style='text-align:center; margin-top:4px; font-size:15px; color:#0df;'>"
            "интернет: <span id='net'>" + makeNetStr() + "</span></div>";

    if (bmeOk) {
      head += "<div style='text-align:center; margin-top:4px;'>"
              "<table style='border-collapse:collapse; margin:0 auto; font-size:15px; color:#0df;'>"
              "<tr>"
              "<td></td>"
              "<td style='text-align:left; color:#fff; font-size:14px; font-weight:normal; padding:0 8px 2px 0;'>сейчас</td>"
              "<td colspan='2' style='text-align:left; color:#fff; font-size:14px; font-weight:normal; padding:0 0 2px 8px;'>за всю историю</td>"
              "</tr>";

      // Температура
      head += "<tr>"
              "<td style='padding:1px 6px 1px 0; vertical-align:middle;'>"
              "<svg width='16' height='16' viewBox='0 0 16 16' style='display:block;'>"
              "<rect x='6' y='1.5' width='4' height='10' rx='2' fill='none' stroke='#fff' stroke-width='1'/>"
              "<rect x='7' y='4' width='2' height='7.5' fill='#f44'/>"
              "<circle cx='8' cy='12.5' r='2.8' fill='#f44'/>"
              "</svg></td>"
              "<td style='text-align:left; padding:1px 8px 1px 0; vertical-align:middle;'><span id='now-temp'>" + makeTempValStr() + "</span></td>"
              "<td style='text-align:left; padding:1px 12px 1px 8px; vertical-align:middle;'>" + fmtGlobalTemp(tempMinGlobal, true) + "</td>"
              "<td style='text-align:left; padding:1px 0; vertical-align:middle;'>" + fmtGlobalTemp(tempMaxGlobal, false) + "</td>"
              "</tr>";

      // Давление
      head += "<tr>"
              "<td style='padding:1px 6px 1px 0; vertical-align:middle;'>"
              "<svg width='16' height='16' viewBox='0 0 16 16' style='display:block;'>"
              "<circle cx='8' cy='8' r='6.5' fill='none' stroke='#fff' stroke-width='1.2'/>"
              "<line x1='8' y1='8' x2='11.5' y2='4.5' stroke='#f44' stroke-width='1.5' stroke-linecap='round'/>"
              "<circle cx='8' cy='8' r='1' fill='#fff'/>"
              "</svg></td>"
              "<td style='text-align:left; padding:1px 8px 1px 0; vertical-align:middle;'><span id='now-press'>" + makePressValStr() + "</span></td>"
              "<td style='text-align:left; padding:1px 12px 1px 8px; vertical-align:middle;'>" + fmtGlobalPress(pressMinGlobal, true) + "</td>"
              "<td style='text-align:left; padding:1px 0; vertical-align:middle;'>" + fmtGlobalPress(pressMaxGlobal, false) + "</td>"
              "</tr>";

      // Влажность
      head += "<tr>"
              "<td style='padding:1px 6px 1px 0; vertical-align:middle;'>"
              "<svg width='16' height='16' viewBox='0 0 16 16' style='display:block;'>"
              "<path d='M8 1.5 C8 1.5 3 7 3 10.5 a5 5 0 0 0 10 0 C13 7 8 1.5 8 1.5z' fill='#4af'/>"
              "</svg></td>"
              "<td style='text-align:left; padding:1px 8px 1px 0; vertical-align:middle;'><span id='now-hum'>" + makeHumValStr() + "</span></td>"
              "<td style='text-align:left; padding:1px 12px 1px 8px; vertical-align:middle;'>" + fmtGlobalHum(humMinGlobal, true) + "</td>"
              "<td style='text-align:left; padding:1px 0; vertical-align:middle;'>" + fmtGlobalHum(humMaxGlobal, false) + "</td>"
              "</tr>";

      head += "</table></div>";
    } else {
      head += "<div style='text-align:center; margin-top:4px; font-size:15px; color:#0df;'>"
              "нет датчика</div>";
    }

    server.sendContent(head);
  }

  // ---------- График 1: температура ----------
  {
    String chart = buildChartBlock(ep, tempHistory, "Температура, °C",
                                   true, "#c00", 1);
    server.sendContent(chart);
  }

  // ---------- График 2: давление ----------
  {
    String chart = buildChartBlock(ep, pressHistory, "Давление, мм рт.ст.",
                                   false, "#080", 0);
    server.sendContent(chart);
  }

  // ---------- График 3: влажность ----------
  {
    String chart = buildChartBlock(ep, humHistory, "Влажность, %",
                                   false, "#06c", 0);
    server.sendContent(chart);
  }

  // ---------- Лог ----------
  {
    String logHtml = buildLogHtml();
    server.sendContent("<div style='margin-top:16px;'>");
    server.sendContent(logHtml);
    server.sendContent("</div>");
  }

  // ---------- Кнопки, ссылка и скрипт ----------
  {
    String tail;
    tail.reserve(1800);

    tail += "<div style='text-align:center; margin-top:8px;'>"
            "<a href='/clearlog'><button style='padding:8px 18px; background:#555; "
            "color:#fff; border:none; border-radius:6px;'>очистить лог</button></a></div>";

    tail += "<div style='text-align:center; margin-top:8px;'>"
            "<a href='/reboot'><button style='padding:12px 24px; background:#c00; "
            "color:#fff; border:none; border-radius:6px; font-size:16px;'>"
            "перезагрузить роутер</button></a></div>";

    tail += "<div style='text-align:center; margin-top:10px;'>"
            "<a href='/help' style='color:#0df; font-size:14px; text-decoration:none;'>"
            "→ Руководство пользователя</a></div>";

    tail += "<script>"
            "function u(d){"
            "var e;"
            "e=document.getElementById('nowDate');if(e)e.textContent=d.date;"
            "e=document.getElementById('nowTime');if(e)e.textContent=d.time;"
            "e=document.getElementById('wifi');if(e)e.textContent=d.wifi;"
            "e=document.getElementById('net');if(e)e.textContent=d.net;"
            "e=document.getElementById('now-temp');if(e)e.textContent=d.temp;"
            "e=document.getElementById('now-press');if(e)e.textContent=d.press;"
            "e=document.getElementById('now-hum');if(e)e.textContent=d.hum;"
            "}"
            "function f(){"
            "fetch('/status',{cache:'no-store'})"
            ".then(function(r){return r.json();})"
            ".then(function(d){"
            "u(d);"
            "if(d.epoch>1600000000){"
            "var ms=15000-(d.epoch%15)*1000;"
            "if(ms<100)ms+=15000;"
            "setTimeout(f,ms);"
            "}else{setTimeout(f,5000);}"
            "}).catch(function(){setTimeout(f,2000);});"
            "}"
            "f();"
            "</script>";

    tail += "</body></html>";

    server.sendContent(tail);
  }

  server.sendContent(""); // завершающий чанк
}

void handleRebootNow() {
  if (apModeActive) { server.send(403, "text/plain", "Only in normal mode"); return; }

  const int redirectMs = 3000;
  String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
                "<meta name='viewport' content='width=device-width, initial-scale=1'>"
                "<link rel='icon' type='image/svg+xml' href='/favicon.svg'>"
                "<title>Перезагрузка</title></head>"
                "<body style='font-family:sans-serif; text-align:center; margin-top:40px; "
                "background:#333; color:#fff;'>"
                "<h2>Команда принята</h2>"
                "<p>Питание роутера вернётся через " + String(PULSE_SECONDS) + " сек.</p>"
                "<p>Страница вернётся на главную через 3 сек. "
                "Если роутер ещё не успел загрузиться — обновите страницу чуть позже.</p>"
                "<script>setTimeout(function(){ window.location.href='/'; }, " +
                String(redirectMs) + ");</script>"
                "</body></html>";
  server.send(200, "text/html; charset=utf-8", html);

  addLog("перезагрузка вручную (кнопка 'перезагрузить роутер')");
  pendingManualReboot = true;
  pendingRebootAt = millis();
  watchdogAttemptCount = 0;
}

void handleClearLog() {
  clearLog();
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

// ================= Веб: AP-режим =================
void handleApRoot() {
  String curSsid = (wifiFlags & WIFI_HAVE_CONFIG) ? String(currentSsid) : "";
  String curPass = (wifiFlags & WIFI_HAVE_CONFIG) ? String(currentPass) : "";
  String prevInfo = "";
  if (wifiFlags & WIFI_HAS_PREV) {
    prevInfo = "<p style='color:#666; font-size:13px;'>Предыдущая сеть: <b>" +
               String(prevSsid) + "</b><br>"
               "(кнопка на устройстве 5 сек — вернуться к ней)</p>";
  }

  String tempOffStr  = String(tempOffset, 1);
  String pressOffStr = String(pressOffset, 1);
  String humOffStr   = String(humOffset, 1);

  String html; html.reserve(7000);
  html += "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
          "<meta name='viewport' content='width=device-width, initial-scale=1'>"
          "<link rel='icon' type='image/svg+xml' href='/favicon.svg'>"
          "<title>Настройка Wi-Fi</title></head>"
          "<body style='font-family:sans-serif; text-align:center; margin:20px;'>"
          "<h1>Настройка Wi-Fi</h1>";

  html += "<div style='max-width:480px; margin:0 auto 16px; padding:12px 16px; "
          "background:#eef4ff; border-radius:6px; font-size:13px; color:#222; "
          "line-height:1.6; text-align:left;'>"
          "<b style='color:#07c;'>Что делать:</b><br>"
          "1. Подключитесь к Wi‑Fi "
          "<code style='background:#fff; padding:1px 5px; color:#c00; border-radius:3px;'>INTERNETRELAY</code>.<br>"
          "2. Откройте в браузере "
          "<code style='background:#fff; padding:1px 5px; color:#c00; border-radius:3px;'>192.168.10.1</code>.<br>"
          "3. Введите SSID и пароль вашей Wi‑Fi‑сети ниже.<br>"
          "4. Нажмите «Сохранить и перезагрузить».<br>"
          "5. Коробочка перезагрузится и подключится к вашей сети. "
          "Найдите её в роутере Keenetic по имени "
          "<code style='background:#fff; padding:1px 5px; color:#c00; border-radius:3px;'>meteo-watchdog</code> — "
          "по этому адресу вы будете открывать её в дальнейшем."
          "</div>";

  html += "<p>Введите параметры сети, к которой устройство должно подключаться:</p>"
          "<form action='/savewifi' method='GET'>"
          "<p>SSID (имя сети):<br>"
          "<input type='text' name='ssid' value='" + curSsid + "' maxlength='32' "
          "style='width:280px; padding:10px; font-size:16px;'></p>"
          "<p>Пароль:<br>"
          "<input type='text' name='pass' value='" + curPass + "' maxlength='63' "
          "style='width:280px; padding:10px; font-size:16px;'></p>"
          "<hr style='margin:20px auto; max-width:300px;'>"
          "<p style='margin-bottom:4px;'><b>Калибровка датчика BME280 (смещение)</b></p>"
          "<p style='color:#666; font-size:12px; margin-top:0;'>"
          "Если датчик завышает на 10 — offset = -10; если занижает на 3 — offset = +3</p>"
          "<p>Температура (°C):<br>"
          "<input type='text' name='toff' value='" + tempOffStr + "' maxlength='8' "
          "style='width:120px; padding:8px; font-size:16px;'></p>"
          "<p>Давление (мм рт.ст.):<br>"
          "<input type='text' name='poff' value='" + pressOffStr + "' maxlength='8' "
          "style='width:120px; padding:8px; font-size:16px;'></p>"
          "<p>Влажность (%):<br>"
          "<input type='text' name='hoff' value='" + humOffStr + "' maxlength='8' "
          "style='width:120px; padding:8px; font-size:16px;'></p>"
          "<p><input type='submit' value='Сохранить и перезагрузить' "
          "style='padding:12px 24px; background:#07c; color:#fff; border:none; "
          "border-radius:4px; font-size:16px;'></p>"
          "</form>" + prevInfo +
          "<hr><p style='color:#888; font-size:12px;'>После сохранения устройство "
          "перезагрузится и попытается подключиться к указанной сети.<br>"
          "Если подключение не удастся — нажмите кнопку на устройстве 5 сек, чтобы "
          "вернуться в этот режим.</p>"
          "<p style='margin-top:20px; font-size:13px;'>"
          "<a href='/help' style='color:#07c; text-decoration:none;'>"
          "→ Руководство пользователя</a>"
          "<br><span style='color:#888; font-size:12px;'>"
          "(также доступно с основной страницы после подключения к Wi‑Fi)</span></p>"
          "</body></html>";
  server.send(200, "text/html; charset=utf-8", html);
}

void handleSaveWifi() {
  if (!apModeActive) { server.send(403, "text/plain", "Only in AP mode"); return; }
  if (!server.hasArg("ssid")) { server.send(400, "text/plain", "Missing SSID"); return; }

  String ssid = server.arg("ssid");
  String pass = server.hasArg("pass") ? server.arg("pass") : "";

  if (ssid.length() == 0 || ssid.length() > 32 || pass.length() > 63) {
    server.send(400, "text/html; charset=utf-8",
                "<h2 style='font-family:sans-serif; text-align:center; margin-top:40px;'>"
                "Ошибка: SSID должен быть 1-32 символа, пароль — до 63.</h2>"
                "<p style='text-align:center;'><a href='/'>Назад</a></p>");
    return;
  }

  float newTOff = tempOffset;
  float newPOff = pressOffset;
  float newHOff = humOffset;

  if (server.hasArg("toff")) {
    float v = server.arg("toff").toFloat();
    if (!isfinite(v)) v = 0.0f;
    if (v < -30.0f) v = -30.0f;
    if (v >  30.0f) v =  30.0f;
    newTOff = v;
  }
  if (server.hasArg("poff")) {
    float v = server.arg("poff").toFloat();
    if (!isfinite(v)) v = 0.0f;
    if (v < -50.0f) v = -50.0f;
    if (v >  50.0f) v =  50.0f;
    newPOff = v;
  }
  if (server.hasArg("hoff")) {
    float v = server.arg("hoff").toFloat();
    if (!isfinite(v)) v = 0.0f;
    if (v < -50.0f) v = -50.0f;
    if (v >  50.0f) v =  50.0f;
    newHOff = v;
  }

  if ((wifiFlags & WIFI_HAVE_CONFIG) && (wifiFlags & WIFI_CURRENT_CONFIRMED)) {
    strncpy(prevSsid, currentSsid, 33);
    strncpy(prevPass, currentPass, 65);
    wifiFlags |= WIFI_HAS_PREV;
  }

  strncpy(currentSsid, ssid.c_str(), 33); currentSsid[32] = '\0';
  strncpy(currentPass, pass.c_str(), 65); currentPass[64] = '\0';
  wifiFlags |= WIFI_HAVE_CONFIG;
  wifiFlags &= ~WIFI_CURRENT_CONFIRMED;
  wifiFlags &= ~WIFI_FORCE_AP;

  tempOffset = newTOff;
  pressOffset = newPOff;
  humOffset = newHOff;

  saveConfigToEEPROM();
  saveCalToEEPROM();

  server.send(200, "text/html; charset=utf-8",
              "<h2 style='font-family:sans-serif; text-align:center; margin-top:40px;'>"
              "Настройки сохранены</h2>"
              "<p style='text-align:center;'>Устройство перезагружается и попытается "
              "подключиться к сети <b>" + ssid + "</b>.</p>"
              "<p style='text-align:center; color:#666;'>"
              "Смещения: T = <b>" + String(tempOffset, 1) + " °C</b>, "
              "P = <b>" + String(pressOffset, 1) + " мм</b>, "
              "H = <b>" + String(humOffset, 1) + " %</b></p>");
  delay(500);
  ESP.restart();
}

void handleRoot() {
  if (apModeActive) handleApRoot();
  else handleNormalRoot();
}

// ================= Кнопка =================
void handleButtonLongPress() {
  if (apModeActive) {
    if (wifiFlags & WIFI_HAS_PREV) {
      strncpy(currentSsid, prevSsid, 33);
      strncpy(currentPass, prevPass, 65);
      wifiFlags &= ~WIFI_HAS_PREV;
      wifiFlags |= WIFI_CURRENT_CONFIRMED;
      wifiFlags &= ~WIFI_FORCE_AP;
      saveConfigToEEPROM();
      delay(100);
      ESP.restart();
    } else if (wifiFlags & WIFI_HAVE_CONFIG) {
      wifiFlags &= ~WIFI_FORCE_AP;
      saveConfigToEEPROM();
      delay(100);
      ESP.restart();
    }
  } else {
    wifiFlags |= WIFI_FORCE_AP;
    saveConfigToEEPROM();
    delay(100);
    ESP.restart();
  }
}

void checkButton() {
  bool pressed = (digitalRead(BUTTON_PIN) == LOW);
  if (pressed && !buttonIsPressed) {
    buttonIsPressed = true;
    buttonPressTime = millis();
  } else if (!pressed && buttonIsPressed) {
    buttonIsPressed = false;
  } else if (pressed && buttonIsPressed) {
    if (millis() - buttonPressTime >= BUTTON_LONG_PRESS_MS) {
      buttonIsPressed = false;
      handleButtonLongPress();
    }
  }
}

// ================= Режимы =================
void enterApMode() {
  apModeActive = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_NETMASK);
  WiFi.softAP(AP_SSID);
  setLedMode(LED_AP_MODE);
  Serial.print("AP mode: SSID="); Serial.print(AP_SSID);
  Serial.print(" IP="); Serial.println(AP_IP);
}

void enterNormalMode() {
  apModeActive = false;
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.hostname("meteo-watchdog");
  WiFi.begin(currentSsid, currentPass);
  timeClient.begin();
  Serial.print("Connecting to: "); Serial.println(currentSsid);
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(100);

  pinMode(RELAY_PIN, OUTPUT); relayOff();
  pinMode(LED_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);
  digitalWrite(LED2_PIN, LOW);
  ledOn();
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  ledState = true; currentLedMode = LED_STEADY;

  // --- Factory reset: удержание кнопки при включении питания ---
  delay(30); // debounce / подтяжка
  if (digitalRead(BUTTON_PIN) == LOW) {
    unsigned long holdStart = millis();
    bool doReset = false;
    while (digitalRead(BUTTON_PIN) == LOW) {
      if (millis() - holdStart >= FACTORY_RESET_HOLD_MS) {
        doReset = true;
        break;
      }
      delay(20);
    }
    if (doReset) {
      factoryResetEEPROM();
      // Ждём отпускания кнопки (на случай залипшей), чтобы не было бесконечных сбросов
      unsigned long releaseStart = millis();
      while (digitalRead(BUTTON_PIN) == LOW &&
             (millis() - releaseStart < FACTORY_RESET_RELEASE_TIMEOUT_MS)) {
        delay(20);
      }
      delay(200);
    }
  }

  loadAll();

  if (LittleFS.begin()) {
    Serial.println("LittleFS mounted");
  } else {
    Serial.println("LittleFS mount failed - manual not available");
  }

  Wire.begin(I2C_SDA, I2C_SCL);
  if (bme.begin(0x76))      bmeOk = true;
  else if (bme.begin(0x77)) bmeOk = true;

  if (bmeOk) {
    bme.setSampling(Adafruit_BME280::MODE_NORMAL,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::FILTER_X2,
                    Adafruit_BME280::STANDBY_MS_1000);
    Serial.println("BME280 initialized");
    readBME280();
    lastSensorRead = millis();
  } else {
    Serial.println("BME280 not found!");
  }

  if ((wifiFlags & WIFI_FORCE_AP) || !(wifiFlags & WIFI_HAVE_CONFIG)) {
    if (wifiFlags & WIFI_FORCE_AP) {
      wifiFlags &= ~WIFI_FORCE_AP;
      saveConfigToEEPROM();
    }
    enterApMode();
  } else {
    enterNormalMode();
  }

  server.on("/", handleRoot);
  server.on("/reboot", handleRebootNow);
  server.on("/savewifi", handleSaveWifi);
  server.on("/clearlog", handleClearLog);
  server.on("/status", handleStatus);
  server.on("/help", handleHelp);
  server.on("/favicon.svg", handleFavicon);
  server.on("/favicon.ico", handleFavicon);
  server.begin();

  addLog("питание включено");

  noWifiSinceMs = millis();
  noInternetSinceMs = millis();
  uptimeSinceLastPulseMs = millis();
  wifiConnectedSince = 0;
}

// ================= LOOP =================
void loop() {
  server.handleClient();
  checkButton();

  if (apModeActive) return;

  if (millis() - lastSensorRead >= 15000) {
    lastSensorRead = millis();
    readBME280();
  }

  if (pendingManualReboot && (millis() - pendingRebootAt >= 300)) {
    pendingManualReboot = false;
    if (!pulseActive) startRebootPulse();
  }

  if (!pulseActive && WiFi.status() == WL_CONNECTED) {
    if (lastNtpTry == 0 || (millis() - lastNtpTry >= 30000UL)) {
      lastNtpTry = millis();
      timeClient.setPoolServerName(ntpServers[currentNtpServer]);
      currentNtpServer = (currentNtpServer + 1) % NTP_SERVERS_COUNT;
      if (timeClient.update()) {
        lastNtpSuccessMs = millis();
      }
    }
  }

  if (!pulseActive && !isNtpOk() && WiFi.status() == WL_CONNECTED) {
    if (lastPingCheckMs == 0 || (millis() - lastPingCheckMs >= PING_CHECK_INTERVAL_MS)) {
      lastPingCheckMs = millis();
      if (pingCheck()) {
        lastPingSuccessMs = millis();
        Serial.println("Ping OK (NTP blocked but internet works)");
      }
    }
  }

  flushPendingLogs();
  updateEventLogs();

  if (WiFi.status() == WL_CONNECTED) {
    noWifiSinceMs = 0;
  } else if (noWifiSinceMs == 0) {
    noWifiSinceMs = millis();
  }

  if (isInternetOk()) {
    noInternetSinceMs = 0;
    watchdogAttemptCount = 0;
  } else if (noInternetSinceMs == 0) {
    noInternetSinceMs = millis();
  }

  if (WiFi.status() == WL_CONNECTED) {
    if (wifiConnectedSince == 0) wifiConnectedSince = millis();
    else if (!(wifiFlags & WIFI_CURRENT_CONFIRMED) &&
             (millis() - wifiConnectedSince >= WIFI_CONFIRM_DELAY_MS)) {
      wifiFlags |= WIFI_CURRENT_CONFIRMED;
      wifiFlags &= ~WIFI_HAS_PREV;
      saveConfigToEEPROM();
      Serial.println("WiFi confirmed, previous forgotten");
    }
  } else {
    wifiConnectedSince = 0;
  }

  unsigned long epoch = timeClient.getEpochTime();
  if (epoch > 1600000000UL) {
    updateCurrentHourIfNeeded(epoch);

    unsigned long epochDay = epoch / 86400UL;
    if (epochDay > lastSavedDay) {
      saveDailyState();
      lastSavedDay = epochDay;
    }
  }

  if (pulseActive && (millis() - pulseStart >= (unsigned long)PULSE_SECONDS * 1000UL)) {
    relayOff();
    pulseActive = false;
    noWifiSinceMs = millis();
    noInternetSinceMs = millis();
    watchdogHoldUntilMs = millis() + WATCHDOG_COOLDOWN_MS;
  }

  if (!pulseActive && !pendingManualReboot && millis() > watchdogHoldUntilMs) {
    bool wifiTimeout = (noWifiSinceMs != 0 &&
                        (millis() - noWifiSinceMs >= WIFI_LOST_TIMEOUT_MS));
    bool internetTimeout = (noInternetSinceMs != 0 &&
                            (millis() - noInternetSinceMs >= NTP_LOST_TIMEOUT_MS));

    if ((wifiTimeout || internetTimeout) &&
        watchdogAttemptCount < WATCHDOG_MAX_ATTEMPTS) {
      watchdogAttemptCount++;
      Serial.print("Watchdog pulse #"); Serial.println(watchdogAttemptCount);
      addLog("watchdog: перезагрузка роутера (#" + String(watchdogAttemptCount) + ")");
      startRebootPulse();
    }
  }

  if (!pulseActive && !pendingManualReboot &&
      watchdogAttemptCount >= WATCHDOG_MAX_ATTEMPTS &&
      (millis() - uptimeSinceLastPulseMs >= DAILY_FALLBACK_MS)) {
    Serial.println("Daily fallback pulse");
    addLog("watchdog: ежесуточный резервный импульс");
    startRebootPulse();
  }

  LedMode desired;
  if (pulseActive || pendingManualReboot) desired = LED_BLINK_4HZ;
  else if (WiFi.status() != WL_CONNECTED) desired = LED_STEADY;
  else if (!isInternetOk())               desired = LED_BLINK_2HZ;
  else                                    desired = LED_BLINK_SLOW;
  setLedMode(desired);
}