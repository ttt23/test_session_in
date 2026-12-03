// ============================================================================
// esp32_session_in_client.ino
// ESP32-S3 N16R8 + OV7670 + RFID RC522 + 3x HC-SR04 + Active Buzzer (2 Task tren Core 1):
//   - Task 2 (spotTask, Core 1, Priority 2): Quet tuan tu 3 cam bien sieu am
//       A1, A2, A3 -> cap nhat trang thai va bien toan cuc `count`.
//   - Task 1 (gateTask, Core 1, Priority 1): Nhan tin hieu tu Serial hoac RC522
//       -> in tinh hinh vi tri -> kiem tra `count > 0` moi chup OV7670 & Dual-POST:
//          (1) POST /archive      -> Archive Server (:8090) luu anh kiem tra
//          (2) POST /sessions/in  -> Backend xu ly anh (:8080) & log JSON response
//       -> neu Backend tra SUCCESS -> cap nhat `count--; count = min(new_count, count)`.
//   - Active Buzzer 2 chan (GPIO 46, non-blocking qua esp_timer):
//       1 bip ngan (khoi dong / nhan the), 2 bip ngan (SUCCESS), 1 bip dai (het cho / loi).
//
// Lenh qua Serial Monitor (115200 baud, chon "Newline"):
//   <card_id>        : doi card_id va kiem tra cho trong + chup gui (vd: CARD001)
//   s                : kiem tra cho trong + chup gui voi card_id hien tai
//   spots / detail   : xem chi tiet trang thai va khoang cach (cm) 3 cam bien
//   sync count       : dong bo lai count = new_count (dung khi test khong cho xe do)
//   buzzer on/off    : bat/tat am bao Buzzer
//   buzzer test [1..3]: test am bao Buzzer (1=nhan the, 2=thanh cong, 3=tu choi/loi)
//   auto <giay>      : bat/tat tu dong gui dinh ky moi N giay (0 = tat)
//   archive on/off   : bat/tat gui ban sao len Archive Server
//   rfid init        : khoi tao lai dau doc RC522
//   rfid gain <0..7> : doi do loi thu song RC522 (0=18dB .. 7=48dB, mac dinh 4=33dB)
//   status           : xem trang thai Wi-Fi / NTP / Camera / RC522 / HC-SR04 / Buzzer / PSRAM
//   init             : khoi tao lai camera
//   help             : in huong dan
// ============================================================================
#include <Arduino.h>
#include <HCSR04.h>
#include <HTTPClient.h>
#include <OV7670Camera.h>
#include <RC522.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdarg.h>
#include <time.h>

// ============================================================================
// 1. CAU HINH MAC DINH
// ============================================================================
const char *WIFI_SSID = "Hong Son 5G";
const char *WIFI_PASSWORD = "16082000";

// Server xu ly anh chinh (iot-backend)
const char *BACKEND_HOST = "192.168.1.97";
constexpr uint16_t BACKEND_PORT = 5000; 
const char *BACKEND_PATH = "/sessions/in";

// Server luu anh doc lap de kiem tra anh cam gui di
constexpr bool ARCHIVE_ENABLED = true;
const char *ARCHIVE_HOST = "192.168.1.97";
constexpr uint16_t ARCHIVE_PORT = 8090;
const char *ARCHIVE_PATH = "/archive";

constexpr uint32_t HTTP_ARCHIVE_CONNECT_TIMEOUT_MS = 3000;
constexpr uint32_t HTTP_ARCHIVE_RESPONSE_TIMEOUT_MS = 5000;
constexpr uint32_t HTTP_BACKEND_CONNECT_TIMEOUT_MS = 5000;
constexpr uint32_t HTTP_BACKEND_RESPONSE_TIMEOUT_MS = 30000;

// NTP UTC+7 (Viet Nam)
constexpr long NTP_GMT_OFFSET_SEC = 7L * 3600L;
constexpr int NTP_DAYLIGHT_OFFSET_SEC = 0;
const char *NTP_SERVER_1 = "pool.ntp.org";
const char *NTP_SERVER_2 = "time.google.com";

// Chan RC522 mac dinh cho ESP32-S3 N16R8 (tranh OV7670 4..17, PSRAM 26..37, HC-SR04 1,2,38,39)
constexpr int RC522_PIN_SCK  = 18;
constexpr int RC522_PIN_MOSI = 21;
constexpr int RC522_PIN_MISO = 42;
constexpr int RC522_PIN_CS   = 47;
constexpr int RC522_PIN_RST  = 48;  // Doi thanh 3 hoac -1 neu board khong dua chan GPIO 48 ra ngoai

constexpr uint32_t RC522_SPI_FREQ_HZ            = 4000000UL;
constexpr uint32_t RC522_POLL_INTERVAL_MS       = 40;
constexpr uint32_t RC522_CARD_REMOVE_TIMEOUT_MS = 300;
constexpr uint32_t RC522_SAME_CARD_COOLDOWN_MS  = 3000;
constexpr uint32_t RC522_GLOBAL_COOLDOWN_MS     = 500;
constexpr uint32_t RC522_HEALTH_CHECK_INTERVAL_MS = 3000;

// Chan 3 cam bien sieu am HC-SR04 (mac dinh dung chung TRIG = GPIO 1 de tiet kiem chan)
struct SpotPinMap {
  const char *id;
  int trigPin;
  int echoPin;
};

constexpr SpotPinMap SPOT_MAPS[] = {
    {"A1", 1, 2},
    {"A2", 1, 38},
    {"A3", 1, 39},
};
constexpr size_t NUM_SPOTS = sizeof(SPOT_MAPS) / sizeof(SPOT_MAPS[0]);

constexpr float SPOT_THRESHOLD_CM = 15.0f;
constexpr float SPOT_HYSTERESIS_CM = 1.5f;
constexpr float SPOT_MAX_DISTANCE_CM = 100.0f;
constexpr uint32_t SPOT_SCAN_INTERVAL_MS = 80;  // 80 ms an toan khi dung chung TRIG

// Chan Active Buzzer 2 chan (Active High: HIGH = keu, LOW = tat)
constexpr int BUZZER_PIN = 46;
constexpr bool BUZZER_ENABLED_DEFAULT = true;

enum class BuzzerPattern : uint8_t {
  BootReady = 0,
  TriggerAck,
  EntrySuccess,
  RejectedOrError,
};

// ============================================================================
// 2. BIEN TOAN CUC, DONG BO & LOG HELPER
// ============================================================================
static SemaphoreHandle_t g_serialMutex = nullptr;
static SemaphoreHandle_t g_stateMutex = nullptr;

static void logPrintf(const char *tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

static void logPrintf(const char *tag, const char *fmt, ...) {
  char msgBuf[512];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msgBuf, sizeof(msgBuf), fmt, args);
  va_end(args);

  const unsigned long nowMs = static_cast<unsigned long>(millis());
  if (g_serialMutex != nullptr && xSemaphoreTake(g_serialMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    Serial.printf("[%9lu ms][%-4s] %s\n", nowMs, tag, msgBuf);
    xSemaphoreGive(g_serialMutex);
  } else {
    Serial.printf("[%9lu ms][%-4s] %s\n", nowMs, tag, msgBuf);
  }
}

#define LOG(tag, fmt, ...) logPrintf(tag, fmt, ##__VA_ARGS__)

static OV7670Camera g_camera;
static RC522Reader g_rfid;
static HCSR04Spot g_spots[NUM_SPOTS];
static HCSR04SpotManager g_spotManager(SPOT_SCAN_INTERVAL_MS);

// Bien toan cuc chung duoc Task 1 (Gate) & Task 2 (HC-SR04) doc/cap nhat qua g_stateMutex
static int count = 0;
static int new_count = 0;
static HCSR04SpotState g_spotStates[NUM_SPOTS] = {
    HCSR04SpotState::Unknown,
    HCSR04SpotState::Unknown,
    HCSR04SpotState::Unknown,
};
static float g_spotDistancesCm[NUM_SPOTS] = {-1.0f, -1.0f, -1.0f};

static TaskHandle_t g_gateTaskHandle = nullptr;
static TaskHandle_t g_spotTaskHandle = nullptr;

static String g_cardId = "CARD001";
static uint32_t g_sendSeq = 0;
static uint32_t g_autoSendIntervalMs = 0;
static uint32_t g_lastAutoSendMs = 0;
static bool g_archiveEnabled = ARCHIVE_ENABLED;
static bool g_ntpSynced = false;

static String urlEncode(const String &s) {
  static const char *kHex = "0123456789ABCDEF";
  String out;
  out.reserve(s.length() * 3);
  for (size_t i = 0; i < s.length(); ++i) {
    const char c = s[i];
    if (isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || c == '.' || c == '~') {
      out += c;
    } else {
      out += '%';
      out += kHex[(static_cast<uint8_t>(c) >> 4) & 0x0F];
      out += kHex[static_cast<uint8_t>(c) & 0x0F];
    }
  }
  return out;
}

static String jsonStringField(const String &json, const char *key) {
  const String pattern = String("\"") + key + "\"";
  int i = json.indexOf(pattern);
  if (i < 0) return "";
  i = json.indexOf(':', i + pattern.length());
  if (i < 0) return "";
  i = json.indexOf('"', i + 1);
  if (i < 0) return "";
  const int j = json.indexOf('"', i + 1);
  if (j < 0) return "";
  return json.substring(i + 1, j);
}

static const char *describeBackendCode(const String &code) {
  if (code == "SUCCESS") return "Xe vao bai thanh cong";
  if (code == "CARD_ID_EXISTS") return "The nay dang co xe trong bai";
  if (code == "LICENSE_PLATE_EXISTS") return "Bien so nay da co trong bai";
  if (code == "LICENSE_PLATE_NOT_FOUND") return "Khong tim thay bien so trong anh";
  if (code == "LICENSE_PLATE_NOT_RECOGNIZED") return "Khong doc duoc bien so";
  if (code == "INVALID_LICENSE_PLATE") return "Bien so khong hop le";
  if (code == "BODY_NOT_FOUND") return "Server khong nhan duoc anh";
  if (code == "SERVER_ERROR") return "Loi server (xem log backend)";
  return "Ma khong xac dinh";
}

// ============================================================================
// 3. WI-FI & NTP
// ============================================================================
static void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:
      LOG("WIFI", "Da ket noi AP, kenh %u", info.wifi_sta_connected.channel);
      break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      LOG("WIFI", "Nhan IP %s, gateway %s, RSSI %d dBm",
          WiFi.localIP().toString().c_str(),
          WiFi.gatewayIP().toString().c_str(),
          WiFi.RSSI());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      LOG("WIFI", "Mat ket noi, ly do %u", info.wifi_sta_disconnected.reason);
      break;
    default:
      break;
  }
}

static String formatLocalTime(const struct tm &tmNow) {
  char buf[32] = {};
  if (strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tmNow) == 0) {
    return "NO_NTP";
  }
  return String(buf);
}

static void syncTimeNtp(uint32_t waitMs = 3000) {
  configTime(NTP_GMT_OFFSET_SEC, NTP_DAYLIGHT_OFFSET_SEC, NTP_SERVER_1, NTP_SERVER_2);
  const uint32_t startMs = millis();
  struct tm tmNow = {};
  while (static_cast<uint32_t>(millis() - startMs) < waitMs) {
    if (getLocalTime(&tmNow, 200)) {
      g_ntpSynced = true;
      LOG("NTP ", "Dong bo gio thanh cong (UTC+7): %s", formatLocalTime(tmNow).c_str());
      return;
    }
  }
  g_ntpSynced = false;
  LOG("NTP ", "Bo qua NTP (khong co Internet hoac qua %lu ms), van chay binh thuong.",
      static_cast<unsigned long>(waitMs));
}

static String getCurrentTimeString() {
  struct tm tmNow = {};
  if (!getLocalTime(&tmNow, 20)) {
    return "NO_NTP";
  }
  g_ntpSynced = true;
  return formatLocalTime(tmNow);
}

static bool ensureWiFi(uint32_t timeoutMs) {
  if (WiFi.status() == WL_CONNECTED) {
    return true;
  }
  LOG("WIFI", "Dang ket noi toi '%s'...", WIFI_SSID);
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  const uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && static_cast<uint32_t>(millis() - t0) < timeoutMs) {
    delay(200);
  }
  if (WiFi.status() != WL_CONNECTED) {
    LOG("WIFI", "LOI: khong ket noi duoc sau %lu ms (status=%d)",
        static_cast<unsigned long>(timeoutMs), WiFi.status());
    return false;
  }
  return true;
}

// ============================================================================
// 4. CAMERA (OV7670 CHAN MAC DINH)
// ============================================================================
static bool initCamera() {
  OV7670Config cfg;
  cfg.pins = OV7670PinConfig::esp32s3Default();
  cfg.frameSize = FRAMESIZE_VGA;       // 640x480
  cfg.pixelFormat = PIXFORMAT_YUV422;  // YUYV it nhieu
  cfg.jpegQuality = 90;
  cfg.logStream = &Serial;
  cfg.logLevel = OV7670LogLevel::Info;

  OV7670Error err = g_camera.begin(cfg);
  if (err != OV7670Error::Ok) {
    LOG("CAM ", "begin() that bai (%s), thu reinit...", ov7670ErrorToString(err));
    err = g_camera.reinit(2, 300);
  }
  if (err != OV7670Error::Ok) {
    LOG("CAM ", "LOI khoi tao OV7670: %s", ov7670ErrorToString(err));
    g_camera.diagnoseHardware(Serial);
    return false;
  }
  LOG("CAM ", "OV7670 san sang (chan mac dinh GPIO 4..17)");
  return true;
}

// ============================================================================
// 4B. RFID RC522
// ============================================================================
static bool initRfid() {
  RC522ReaderConfig cfg;
  cfg.readerId = "GATE1";
  cfg.hardware.pins.sckPin = RC522_PIN_SCK;
  cfg.hardware.pins.mosiPin = RC522_PIN_MOSI;
  cfg.hardware.pins.misoPin = RC522_PIN_MISO;
  cfg.hardware.pins.csPin = RC522_PIN_CS;
  cfg.hardware.pins.rstPin = RC522_PIN_RST;
  cfg.hardware.spi = &SPI;
  cfg.hardware.spiFreqHz = RC522_SPI_FREQ_HZ;
  cfg.hardware.rxGain = RC522RxGain::Gain33dB;
  cfg.hardware.uppercaseHex = true;
  cfg.hardware.uidSeparator = '\0';
  cfg.pollIntervalMs = RC522_POLL_INTERVAL_MS;
  cfg.cardRemoveTimeoutMs = RC522_CARD_REMOVE_TIMEOUT_MS;
  cfg.sameCardCooldownMs = RC522_SAME_CARD_COOLDOWN_MS;
  cfg.globalCooldownMs = RC522_GLOBAL_COOLDOWN_MS;
  cfg.healthCheckIntervalMs = RC522_HEALTH_CHECK_INTERVAL_MS;
  cfg.emitRemoveEvent = true;
  cfg.emitRecoveryEvent = true;

  const RC522Error err = g_rfid.begin(cfg);
  if (err == RC522Error::Ok) {
    LOG("RFID", "RC522 san sang (VersionReg=0x%02X | SCK=%d MOSI=%d MISO=%d CS=%d RST=%d)",
        g_rfid.getStatus().firmwareVersion,
        RC522_PIN_SCK, RC522_PIN_MOSI, RC522_PIN_MISO, RC522_PIN_CS, RC522_PIN_RST);
    return true;
  }

  LOG("RFID", "CANH BAO: RC522 chua san sang (%s, VersionReg=0x%02X). Serial van hoat dong binh thuong va se tu phuc hoi khi cam lai.",
      rc522ErrorToString(err), g_rfid.getStatus().firmwareVersion);
  return false;
}

// ============================================================================
// 4C. HC-SR04 (3 VI TRI DO XE) & QUAN LY BIEN COUNT
// ============================================================================
static const char *spotStateLabel(HCSR04SpotState state) {
  switch (state) {
    case HCSR04SpotState::Empty:    return "free";
    case HCSR04SpotState::Occupied: return "occupied";
    case HCSR04SpotState::Unknown:
    default:                        return "unknown";
  }
}

static void readSpotSnapshot(String &outSummary, int &outCount, int &outNewCount) {
  HCSR04SpotState localStates[NUM_SPOTS] = {};

  if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
    for (size_t i = 0; i < NUM_SPOTS; ++i) {
      localStates[i] = g_spotStates[i];
    }
    outCount = count;
    outNewCount = new_count;
    xSemaphoreGive(g_stateMutex);
  } else {
    for (size_t i = 0; i < NUM_SPOTS; ++i) {
      localStates[i] = g_spotStates[i];
    }
    outCount = count;
    outNewCount = new_count;
  }

  outSummary = "";
  outSummary.reserve(64);
  for (size_t i = 0; i < NUM_SPOTS; ++i) {
    if (i > 0) {
      outSummary += ", ";
    }
    outSummary += SPOT_MAPS[i].id;
    outSummary += ": ";
    outSummary += spotStateLabel(localStates[i]);
  }
}

static void initSpots() {
  for (size_t i = 0; i < NUM_SPOTS; ++i) {
    HCSR04SpotConfig cfg;
    cfg.spotId = SPOT_MAPS[i].id;
    cfg.sensor.trigPin = SPOT_MAPS[i].trigPin;
    cfg.sensor.echoPin = SPOT_MAPS[i].echoPin;
    cfg.sensor.maxDistanceCm = SPOT_MAX_DISTANCE_CM;
    cfg.thresholdCm = SPOT_THRESHOLD_CM;
    cfg.hysteresisCm = SPOT_HYSTERESIS_CM;
    cfg.medianWindow = 3;
    cfg.confirmCount = 3;
    cfg.debounceMs = 400;
    cfg.treatTimeoutAsEmpty = true;
    cfg.fastInitialLock = true;
    cfg.emitInitialEvent = true;

    const HCSR04Error err = g_spots[i].begin(cfg);
    if (err != HCSR04Error::Ok) {
      LOG("SPOT", "LOI khoi tao %s: %s", cfg.spotId, hcsr04ErrorToString(err));
    } else {
      g_spotManager.addSpot(&g_spots[i]);
      LOG("SPOT", "%s san sang (TRIG=%d, ECHO=%d, nguong=%.1f cm)",
          cfg.spotId, cfg.sensor.trigPin, cfg.sensor.echoPin, cfg.thresholdCm);
    }
  }
}

static void printSpotDetails() {
  String summary;
  int curCount = 0;
  int curNewCount = 0;
  HCSR04SpotState localStates[NUM_SPOTS] = {};
  float localDistances[NUM_SPOTS] = {};

  if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
    for (size_t i = 0; i < NUM_SPOTS; ++i) {
      localStates[i] = g_spotStates[i];
      localDistances[i] = g_spotDistancesCm[i];
    }
    curCount = count;
    curNewCount = new_count;
    xSemaphoreGive(g_stateMutex);
  }

  readSpotSnapshot(summary, curCount, curNewCount);
  LOG("SPOT", "%s | count=%d (new_count=%d)", summary.c_str(), curCount, curNewCount);
  for (size_t i = 0; i < NUM_SPOTS; ++i) {
    LOG("SPOT", "  %s: %-8s | dist=%.1f cm (TRIG=%d, ECHO=%d)",
        SPOT_MAPS[i].id,
        spotStateLabel(localStates[i]),
        localDistances[i],
        SPOT_MAPS[i].trigPin,
        SPOT_MAPS[i].echoPin);
  }
}

// ============================================================================
// 4D. BUZZER (ACTIVE BUZZER 2 CHAN - GPIO 46)
// ============================================================================
static SemaphoreHandle_t g_buzzerMutex = nullptr;
static esp_timer_handle_t g_buzzerTimer = nullptr;
static bool g_buzzerEnabled = BUZZER_ENABLED_DEFAULT;
static bool g_buzzerActive = false;
static bool g_buzzerPinHigh = false;
static uint8_t g_buzzerRemainingBeeps = 0;
static uint16_t g_buzzerOnMs = 0;
static uint16_t g_buzzerOffMs = 0;
static uint64_t g_buzzerDeadlineUs = 0;

static void onBuzzerTimer(void * /*arg*/) {
  const bool locked =
      (g_buzzerMutex != nullptr && xSemaphoreTake(g_buzzerMutex, portMAX_DELAY) == pdTRUE);

  if (!g_buzzerActive) {
    if (locked) {
      xSemaphoreGive(g_buzzerMutex);
    }
    return;
  }

  // Bo qua callback cu neu mot pattern moi vua duoc kich hoat trong khoang thoi gian ngan
  const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
  if (g_buzzerDeadlineUs > nowUs && (g_buzzerDeadlineUs - nowUs) > 1000ULL) {
    if (locked) {
      xSemaphoreGive(g_buzzerMutex);
    }
    return;
  }

  if (g_buzzerPinHigh) {
    digitalWrite(BUZZER_PIN, LOW);
    g_buzzerPinHigh = false;
    if (g_buzzerRemainingBeeps > 0) {
      g_buzzerRemainingBeeps--;
    }

    if (g_buzzerRemainingBeeps > 0 && g_buzzerEnabled) {
      const uint64_t offUs =
          static_cast<uint64_t>(g_buzzerOffMs > 0 ? g_buzzerOffMs : 1U) * 1000ULL;
      g_buzzerDeadlineUs = nowUs + offUs;
      if (g_buzzerTimer == nullptr || esp_timer_start_once(g_buzzerTimer, offUs) != ESP_OK) {
        g_buzzerActive = false;
        g_buzzerRemainingBeeps = 0;
      }
    } else {
      g_buzzerActive = false;
      g_buzzerRemainingBeeps = 0;
    }
  } else {
    if (!g_buzzerEnabled || g_buzzerRemainingBeeps == 0) {
      digitalWrite(BUZZER_PIN, LOW);
      g_buzzerPinHigh = false;
      g_buzzerActive = false;
      g_buzzerRemainingBeeps = 0;
    } else {
      digitalWrite(BUZZER_PIN, HIGH);
      g_buzzerPinHigh = true;
      const uint64_t onUs = static_cast<uint64_t>(g_buzzerOnMs) * 1000ULL;
      g_buzzerDeadlineUs = nowUs + onUs;
      if (g_buzzerTimer == nullptr || esp_timer_start_once(g_buzzerTimer, onUs) != ESP_OK) {
        digitalWrite(BUZZER_PIN, LOW);
        g_buzzerPinHigh = false;
        g_buzzerActive = false;
        g_buzzerRemainingBeeps = 0;
      }
    }
  }

  if (locked) {
    xSemaphoreGive(g_buzzerMutex);
  }
}

static bool initBuzzer() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = &onBuzzerTimer;
  timerArgs.arg = nullptr;
  timerArgs.dispatch_method = ESP_TIMER_TASK;
  timerArgs.name = "buzzer_tmr";

  const esp_err_t err = esp_timer_create(&timerArgs, &g_buzzerTimer);
  if (err != ESP_OK) {
    g_buzzerTimer = nullptr;
    LOG("BUZZ", "LOI esp_timer_create cho Buzzer (err=%d)", static_cast<int>(err));
    return false;
  }

  LOG("BUZZ", "Active Buzzer san sang (GPIO %d, mode=Active-High)", BUZZER_PIN);
  return true;
}

static void buzzerBeep(uint8_t beepCount, uint16_t onMs, uint16_t offMs = 100) {
  const bool locked =
      (g_buzzerMutex != nullptr && xSemaphoreTake(g_buzzerMutex, portMAX_DELAY) == pdTRUE);

  if (g_buzzerTimer != nullptr) {
    esp_timer_stop(g_buzzerTimer);
  }

  if (!g_buzzerEnabled || beepCount == 0 || onMs == 0) {
    digitalWrite(BUZZER_PIN, LOW);
    g_buzzerActive = false;
    g_buzzerPinHigh = false;
    g_buzzerRemainingBeeps = 0;
    g_buzzerDeadlineUs = 0;
    if (locked) {
      xSemaphoreGive(g_buzzerMutex);
    }
    return;
  }

  const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
  const uint64_t durUs = static_cast<uint64_t>(onMs) * 1000ULL;

  g_buzzerActive = true;
  g_buzzerPinHigh = true;
  g_buzzerRemainingBeeps = beepCount;
  g_buzzerOnMs = onMs;
  g_buzzerOffMs = offMs;
  g_buzzerDeadlineUs = nowUs + durUs;

  digitalWrite(BUZZER_PIN, HIGH);
  if (g_buzzerTimer != nullptr && esp_timer_start_once(g_buzzerTimer, durUs) == ESP_OK) {
    if (locked) {
      xSemaphoreGive(g_buzzerMutex);
    }
    return;
  }

  // Fallback dong bo neu timer chua duoc tao
  if (locked) {
    xSemaphoreGive(g_buzzerMutex);
  }
  delay(onMs);
  digitalWrite(BUZZER_PIN, LOW);
  g_buzzerPinHigh = false;
  g_buzzerActive = false;
  g_buzzerRemainingBeeps = 0;
}

static void buzzerPlayPattern(BuzzerPattern pattern) {
  switch (pattern) {
    case BuzzerPattern::BootReady:
      buzzerBeep(1, 80, 0);
      break;
    case BuzzerPattern::TriggerAck:
      buzzerBeep(1, 120, 0);
      break;
    case BuzzerPattern::EntrySuccess:
      buzzerBeep(2, 100, 100);
      break;
    case BuzzerPattern::RejectedOrError:
    default:
      buzzerBeep(1, 700, 0);
      break;
  }
}

static void buzzerSetEnabled(bool enabled) {
  const bool locked =
      (g_buzzerMutex != nullptr && xSemaphoreTake(g_buzzerMutex, portMAX_DELAY) == pdTRUE);

  g_buzzerEnabled = enabled;
  if (!enabled) {
    if (g_buzzerTimer != nullptr) {
      esp_timer_stop(g_buzzerTimer);
    }
    digitalWrite(BUZZER_PIN, LOW);
    g_buzzerActive = false;
    g_buzzerPinHigh = false;
    g_buzzerRemainingBeeps = 0;
    g_buzzerDeadlineUs = 0;
  }

  if (locked) {
    xSemaphoreGive(g_buzzerMutex);
  }
}

static bool buzzerIsEnabled() {
  const bool locked =
      (g_buzzerMutex != nullptr && xSemaphoreTake(g_buzzerMutex, portMAX_DELAY) == pdTRUE);
  const bool enabled = g_buzzerEnabled;
  if (locked) {
    xSemaphoreGive(g_buzzerMutex);
  }
  return enabled;
}

// ============================================================================
// 5. DUAL-POST: (1) ARCHIVE SERVER -> (2) BACKEND /sessions/in
// ============================================================================
static bool postToArchiveServer(const uint8_t *jpg,
                                size_t len,
                                uint32_t seq,
                                const String &cardId,
                                const String &sentAt) {
  const String url = String("http://") + ARCHIVE_HOST + ":" + ARCHIVE_PORT +
                     ARCHIVE_PATH + "?seq=" + seq +
                     "&card_id=" + urlEncode(cardId) +
                     "&sent_at=" + urlEncode(sentAt);

  LOG("ARCH", "POST %s (%u byte)", url.c_str(), static_cast<unsigned>(len));

  HTTPClient http;
  http.setConnectTimeout(HTTP_ARCHIVE_CONNECT_TIMEOUT_MS);
  http.setTimeout(HTTP_ARCHIVE_RESPONSE_TIMEOUT_MS);
  http.setReuse(false);
  if (!http.begin(url)) {
    LOG("ARCH", "CANH BAO: http.begin() that bai, van tiep tuc gui Backend.");
    return false;
  }

  http.addHeader("Content-Type", "image/jpeg");
  http.addHeader("Connection", "close");

  const uint32_t t0 = millis();
  const int status = http.POST(const_cast<uint8_t *>(jpg), len);
  const uint32_t elapsedMs = millis() - t0;

  if (status < 0) {
    LOG("ARCH", "CANH BAO: khong ket noi duoc Archive Server (%d: %s) sau %lu ms -> van gui Backend",
        status, HTTPClient::errorToString(status).c_str(), static_cast<unsigned long>(elapsedMs));
    http.end();
    return false;
  }

  const String body = http.getString();
  http.end();

  const String savedFile = jsonStringField(body, "filename");
  if (status == 200 && savedFile.length() > 0) {
    LOG("ARCH", "HTTP %d sau %lu ms | Da luu file: %s",
        status, static_cast<unsigned long>(elapsedMs), savedFile.c_str());
    return true;
  }

  LOG("ARCH", "HTTP %d sau %lu ms | Body: %s",
      status, static_cast<unsigned long>(elapsedMs), body.c_str());
  return status == 200;
}

static bool postToBackendSessionIn(const uint8_t *jpg, size_t len, const String &cardId) {
  const String url = String("http://") + BACKEND_HOST + ":" + BACKEND_PORT +
                     BACKEND_PATH + "?card_id=" + urlEncode(cardId);
  const String backendSentAt = getCurrentTimeString();

  LOG("HTTP", "Bat dau POST %s (%u byte, Content-Type: image/jpeg) luc %s | RSSI %d dBm",
      url.c_str(), static_cast<unsigned>(len), backendSentAt.c_str(), WiFi.RSSI());

  HTTPClient http;
  http.setConnectTimeout(HTTP_BACKEND_CONNECT_TIMEOUT_MS);
  http.setTimeout(HTTP_BACKEND_RESPONSE_TIMEOUT_MS);
  http.setReuse(false);
  if (!http.begin(url)) {
    LOG("HTTP", "LOI: http.begin() that bai cho Backend URL.");
    return false;
  }

  http.addHeader("Content-Type", "image/jpeg");
  http.addHeader("Connection", "close");
  const char *wantHeaders[] = {"Content-Type", "Content-Length"};
  http.collectHeaders(wantHeaders, 2);

  const uint32_t t0 = millis();
  const int status = http.POST(const_cast<uint8_t *>(jpg), len);
  const uint32_t elapsedMs = millis() - t0;

  if (status < 0) {
    LOG("RESP", "LOI ket noi Backend sau %lu ms: %d (%s)",
        static_cast<unsigned long>(elapsedMs),
        status,
        HTTPClient::errorToString(status).c_str());
    LOG("RESP", "Kiem tra server tai %s:%u va Windows Firewall.", BACKEND_HOST, BACKEND_PORT);
    http.end();
    return false;
  }

  const String contentType = http.header("Content-Type");
  const String body = http.getString();
  http.end();

  LOG("RESP", "Backend HTTP %d sau %lu ms | Content-Type: %s | %u byte",
      status, static_cast<unsigned long>(elapsedMs),
      contentType.c_str(), static_cast<unsigned>(body.length()));
  LOG("RESP", "Backend Body: %s", body.c_str());

  const String code = jsonStringField(body, "code");
  if (code.length() > 0) {
    LOG("RESP", "code = %s -> %s", code.c_str(), describeBackendCode(code));
  } else if (status == 422) {
    LOG("RESP", "HTTP 422: request sai dinh dang (thieu query card_id?)");
  } else {
    LOG("RESP", "Khong tim thay truong 'code' trong response JSON");
  }

  return status == 200 && code == "SUCCESS";
}

static bool captureAndSendInternal(const String &cardId, const char *source) {
  ++g_sendSeq;
  const uint32_t runStartMs = millis();
  LOG("RUN ", "========== Lan gui #%lu | source=%s | card_id=%s ==========",
      static_cast<unsigned long>(g_sendSeq), source, cardId.c_str());

  if (!g_camera.isReady()) {
    LOG("RUN ", "Camera chua san sang -> thu reinit...");
    if (g_camera.reinit(3, 300) != OV7670Error::Ok) {
      LOG("RUN ", "========== THAT BAI: camera khong san sang ==========");
      return false;
    }
  }

  OV7670Image jpg;
  OV7670CaptureOptions opts;
  opts.denoiseFrames = 1;

  const OV7670Error capErr = g_camera.captureJpeg(jpg, opts);
  if (capErr != OV7670Error::Ok || !jpg.valid()) {
    LOG("CAP ", "LOI chup JPEG: %s", ov7670ErrorToString(capErr));
    LOG("RUN ", "========== THAT BAI o buoc chup anh ==========");
    return false;
  }

  LOG("CAP ", "%ux%u JPEG, %u byte (capture %lu ms, encode %lu ms)",
      jpg.width, jpg.height, static_cast<unsigned>(jpg.len),
      static_cast<unsigned long>(jpg.meta.captureMs),
      static_cast<unsigned long>(jpg.meta.encodeMs));

  if (!ensureWiFi(15000)) {
    LOG("RUN ", "========== THAT BAI: mat Wi-Fi ==========");
    return false;
  }

  const String sentAt = getCurrentTimeString();
  const uint32_t sendUptimeMs = millis();
  LOG("TIME", "Thoi diem gui tin: %s (uptime %lu ms) | seq=#%lu | card_id=%s",
      sentAt.c_str(), static_cast<unsigned long>(sendUptimeMs),
      static_cast<unsigned long>(g_sendSeq), cardId.c_str());

  // Buoc 1: Gui ban sao sang Archive Server de luu file kiem tra
  if (g_archiveEnabled) {
    postToArchiveServer(jpg.data, jpg.len, g_sendSeq, cardId, sentAt);
  } else {
    LOG("ARCH", "Bo qua Archive Server (ARCHIVE=OFF)");
  }

  // Buoc 2: Gui truc tiep len Backend xu ly anh (/sessions/in)
  const bool backendOk = postToBackendSessionIn(jpg.data, jpg.len, cardId);

  LOG("RUN ", "========== %s | tong %lu ms | Heap %u | PSRAM %u ==========",
      backendOk ? "THANH CONG" : "HOAN TAT (Backend khong SUCCESS)",
      static_cast<unsigned long>(millis() - runStartMs),
      static_cast<unsigned>(ESP.getFreeHeap()),
      static_cast<unsigned>(ESP.getFreePsram()));

  return backendOk;
}

static void drainSerialRx() {
  while (Serial.available() > 0) {
    Serial.read();
  }
}

static void processGateRequest(const String &cardId, const char *source) {
  g_lastAutoSendMs = millis();

  String spotSummary;
  int curCount = 0;
  int curNewCount = 0;
  readSpotSnapshot(spotSummary, curCount, curNewCount);

  // Luon log tinh hinh vi tri hien tai truoc khi gui request hoac tu choi
  LOG("SPOT", "%s | count=%d (new_count=%d)", spotSummary.c_str(), curCount, curNewCount);

  if (curCount <= 0) {
    LOG("GATE", "HET VI TRI TRONG (count=%d) -> Khong gui request (source=%s, card_id=%s)",
        curCount, source, cardId.c_str());
    buzzerPlayPattern(BuzzerPattern::RejectedOrError);
    drainSerialRx();
    g_lastAutoSendMs = millis();
    return;
  }

  buzzerPlayPattern(BuzzerPattern::TriggerAck);

  const bool admitted = captureAndSendInternal(cardId, source);
  if (admitted) {
    int updatedCount = 0;
    int latestNewCount = 0;
    if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
      if (count > 0) {
        count--;
      }
      count = min(new_count, count);
      updatedCount = count;
      latestNewCount = new_count;
      xSemaphoreGive(g_stateMutex);
    } else {
      if (count > 0) {
        count--;
      }
      count = min(new_count, count);
      updatedCount = count;
      latestNewCount = new_count;
    }
    LOG("SPOT", "Cho xe vao thanh cong (card_id=%s) -> cap nhat count=%d (new_count=%d)",
        cardId.c_str(), updatedCount, latestNewCount);
    buzzerPlayPattern(BuzzerPattern::EntrySuccess);
  } else {
    buzzerPlayPattern(BuzzerPattern::RejectedOrError);
  }

  drainSerialRx();
  g_lastAutoSendMs = millis();
}

// ============================================================================
// 6. TASK 1 (GATE: RFID + SERIAL + CAMERA) & TASK 2 (HC-SR04) TREN CORE 1
// ============================================================================
static void handleRfid() {
  if (!g_rfid.update()) {
    return;
  }
  RC522CardEvent ev;
  while (g_rfid.pollEvent(ev)) {
    switch (ev.type) {
      case RC522EventType::CardTapped:
        LOG("RFID", "Quet the: UID=%s (%u byte, %s)",
            ev.uid.hex,
            static_cast<unsigned>(ev.uid.size),
            rc522PiccTypeToString(ev.uid.piccType));
        g_cardId = ev.uid.hex;
        processGateRequest(g_cardId, "RFID");
        break;
      case RC522EventType::CardRemoved:
        LOG("RFID", "Rut the: UID=%s", ev.uid.hex);
        break;
      case RC522EventType::HardwareRecovered:
        LOG("RFID", "Tu phuc hoi MFRC522 thanh cong (VersionReg=0x%02X)",
            g_rfid.getStatus().firmwareVersion);
        break;
      default:
        break;
    }
  }
}

static void printHelp() {
  LOG("HELP", "Lenh qua Serial Monitor (115200 baud, Newline) hoac quet the RFID:");
  LOG("HELP", "  <card_id>      : kiem tra cho trong, chup va gui voi card_id moi");
  LOG("HELP", "  s              : kiem tra cho trong, chup va gui voi card_id hien tai (%s)", g_cardId.c_str());
  LOG("HELP", "  spots / detail  : xem trang thai va khoang cach (cm) 3 cam bien HC-SR04");
  LOG("HELP", "  sync count      : dong bo lai count = new_count");
  LOG("HELP", "  buzzer on/off   : bat/tat am bao Buzzer (GPIO %d)", BUZZER_PIN);
  LOG("HELP", "  buzzer test [n] : test am bao Buzzer (1=nhan the, 2=thanh cong, 3=tu choi/loi)");
  LOG("HELP", "  auto <giay>     : tu dong gui moi N giay (0 = tat)");
  LOG("HELP", "  archive on/off : bat/tat Dual-POST luu anh len Archive Server");
  LOG("HELP", "  rfid init      : khoi tao lai dau doc RC522");
  LOG("HELP", "  rfid gain <0..7>: doi do loi thu song RC522 (mac dinh 4=33dB)");
  LOG("HELP", "  status         : xem trang thai Wi-Fi / NTP / Camera / RC522 / HC-SR04");
  LOG("HELP", "  init           : khoi tao lai camera");
  LOG("HELP", "Backend : http://%s:%u%s?card_id=...", BACKEND_HOST, BACKEND_PORT, BACKEND_PATH);
  LOG("HELP", "Archive : http://%s:%u%s", ARCHIVE_HOST, ARCHIVE_PORT, ARCHIVE_PATH);
}

static void printStatus() {
  const OV7670Status st = g_camera.getStatus();
  const RC522Status rf = g_rfid.getStatus();
  String spotSummary;
  int curCount = 0;
  int curNewCount = 0;
  readSpotSnapshot(spotSummary, curCount, curNewCount);

  LOG("STAT", "WiFi=%s (%s, RSSI %d dBm) | NTP=%s (%s)",
      WiFi.status() == WL_CONNECTED ? "OK" : "DOWN",
      WiFi.localIP().toString().c_str(),
      WiFi.RSSI(),
      g_ntpSynced ? "OK" : "NO",
      getCurrentTimeString().c_str());
  LOG("STAT", "Cam=%s (%s) | card_id=%s | seq=%lu | archive=%s | auto=%lus",
      st.ready ? "READY" : ov7670ErrorToString(st.lastError),
      ov7670FrameSizeName(st.frameSize),
      g_cardId.c_str(),
      static_cast<unsigned long>(g_sendSeq),
      g_archiveEnabled ? "ON" : "OFF",
      static_cast<unsigned long>(g_autoSendIntervalMs / 1000UL));
  LOG("STAT", "RC522: ready=%d healthy=%d present=%d ver=0x%02X err=%s | taps=%lu suppressed=%lu recov=%lu",
      rf.ready ? 1 : 0,
      rf.healthy ? 1 : 0,
      rf.cardPresent ? 1 : 0,
      rf.firmwareVersion,
      rc522ErrorToString(rf.lastError),
      static_cast<unsigned long>(rf.tapCount),
      static_cast<unsigned long>(rf.suppressedCount),
      static_cast<unsigned long>(rf.recoveryCount));
  LOG("STAT", "Spots: %s | count=%d (new_count=%d)",
      spotSummary.c_str(), curCount, curNewCount);
  LOG("STAT", "FreeHeap=%u bytes | FreePSRAM=%u bytes | Buzzer=%s (GPIO %d)",
      static_cast<unsigned>(ESP.getFreeHeap()),
      static_cast<unsigned>(ESP.getFreePsram()),
      buzzerIsEnabled() ? "ON" : "OFF",
      BUZZER_PIN);
}

static void handleSerial() {
  static String line;
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') {
      continue;
    }
    if (c != '\n') {
      if (line.length() < 64) {
        line += c;
      }
      continue;
    }
    String cmd = line;
    line = "";
    cmd.trim();
    if (cmd.length() == 0) {
      continue;
    }

    LOG("CMD ", "Nhan lenh: '%s'", cmd.c_str());
    if (cmd.equalsIgnoreCase("help")) {
      printHelp();
    } else if (cmd.equalsIgnoreCase("status")) {
      printStatus();
    } else if (cmd.equalsIgnoreCase("spots") ||
               cmd.equalsIgnoreCase("detail") ||
               cmd.equalsIgnoreCase("d")) {
      printSpotDetails();
    } else if (cmd.equalsIgnoreCase("sync count")) {
      int syncedCount = 0;
      if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
        count = new_count;
        syncedCount = count;
        xSemaphoreGive(g_stateMutex);
      } else {
        count = new_count;
        syncedCount = count;
      }
      LOG("CMD ", "Dong bo count = new_count (%d)", syncedCount);
    } else if (cmd.equalsIgnoreCase("init")) {
      LOG("CMD ", "Reinit camera -> %s", ov7670ErrorToString(g_camera.reinit(3, 300)));
    } else if (cmd.equalsIgnoreCase("rfid init")) {
      LOG("CMD ", "Reinit RC522 -> %s", rc522ErrorToString(g_rfid.reinit()));
    } else if (cmd.startsWith("rfid gain ")) {
      const int g = cmd.substring(10).toInt();
      if (g >= 0 && g <= 7) {
        g_rfid.setAntennaGain(static_cast<RC522RxGain>(g));
        LOG("CMD ", "RC522 rxGain = %d", g);
      } else {
        LOG("CMD ", "LOI: gain phai nam trong khoang 0..7");
      }
    } else if (cmd.equalsIgnoreCase("buzzer on")) {
      buzzerSetEnabled(true);
      LOG("CMD ", "Buzzer: ON (GPIO %d)", BUZZER_PIN);
      buzzerPlayPattern(BuzzerPattern::BootReady);
    } else if (cmd.equalsIgnoreCase("buzzer off")) {
      buzzerSetEnabled(false);
      LOG("CMD ", "Buzzer: OFF");
    } else if (cmd.equalsIgnoreCase("buzzer test") ||
               (cmd.length() > 12 && cmd.substring(0, 12).equalsIgnoreCase("buzzer test "))) {
      if (!buzzerIsEnabled()) {
        LOG("CMD ", "Buzzer dang OFF (go 'buzzer on' de bat)");
      } else {
        const int mode = (cmd.length() > 12) ? cmd.substring(12).toInt() : 2;
        if (mode == 1) {
          LOG("CMD ", "Test Buzzer: 1 bip ngan (Nhan tin hieu)");
          buzzerPlayPattern(BuzzerPattern::TriggerAck);
        } else if (mode == 3) {
          LOG("CMD ", "Test Buzzer: 1 bip dai (Het cho / Loi)");
          buzzerPlayPattern(BuzzerPattern::RejectedOrError);
        } else {
          LOG("CMD ", "Test Buzzer: 2 bip ngan (Thanh cong)");
          buzzerPlayPattern(BuzzerPattern::EntrySuccess);
        }
      }
    } else if (cmd.equalsIgnoreCase("archive on")) {
      g_archiveEnabled = true;
      LOG("CMD ", "Archive Dual-POST: ON");
    } else if (cmd.equalsIgnoreCase("archive off")) {
      g_archiveEnabled = false;
      LOG("CMD ", "Archive Dual-POST: OFF");
    } else if (cmd.startsWith("auto ")) {
      const long sec = cmd.substring(5).toInt();
      g_autoSendIntervalMs = (sec > 0) ? static_cast<uint32_t>(sec) * 1000UL : 0UL;
      g_lastAutoSendMs = millis();
      LOG("CMD ", "Auto-send: %lu s", static_cast<unsigned long>(g_autoSendIntervalMs / 1000UL));
    } else if (cmd.equalsIgnoreCase("s")) {
      processGateRequest(g_cardId, "SERIAL");
    } else {
      g_cardId = cmd;
      processGateRequest(g_cardId, "SERIAL");
    }
  }
}

static void spotTask(void * /*arg*/) {
  while (true) {
    HCSR04Spot *changed = g_spotManager.update();
    const int measuredFree = static_cast<int>(g_spotManager.getEmptyCount());

    bool shouldLog = false;
    int curCount = 0;
    int curNewCount = 0;

    if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
      for (size_t i = 0; i < NUM_SPOTS; ++i) {
        g_spotStates[i] = g_spots[i].getState();
        g_spotDistancesCm[i] = g_spots[i].getLastDistanceCm();
      }
      new_count = measuredFree;

      if (changed != nullptr) {
        const HCSR04SpotState oldSt = changed->getPreviousState();
        const HCSR04SpotState newSt = changed->getState();
        if ((oldSt == HCSR04SpotState::Unknown && newSt == HCSR04SpotState::Empty) ||
            (oldSt == HCSR04SpotState::Occupied && newSt == HCSR04SpotState::Empty)) {
          count = min(new_count, count + 1);
        } else {
          count = min(new_count, count);
        }
        shouldLog = true;
      } else {
        count = min(new_count, count);
      }

      curCount = count;
      curNewCount = new_count;
      xSemaphoreGive(g_stateMutex);
    }

    if (shouldLog) {
      String summary;
      readSpotSnapshot(summary, curCount, curNewCount);
      LOG("SPOT", "%s | count=%d (new_count=%d)", summary.c_str(), curCount, curNewCount);
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

static void gateTask(void * /*arg*/) {
  while (true) {
    handleSerial();
    handleRfid();

    if (g_autoSendIntervalMs > 0 &&
        static_cast<uint32_t>(millis() - g_lastAutoSendMs) >= g_autoSendIntervalMs) {
      LOG("AUTO", "Tu dong chup gui (chu ky %lu s)",
          static_cast<unsigned long>(g_autoSendIntervalMs / 1000UL));
      processGateRequest(g_cardId, "AUTO");
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println();
  LOG("SYS ", "=== ESP32-S3 OV7670 + RC522 + HCSR04 + Buzzer (2 Tasks on Core 1) ===");

  g_serialMutex = xSemaphoreCreateMutex();
  g_stateMutex = xSemaphoreCreateMutex();
  g_buzzerMutex = xSemaphoreCreateMutex();

  initBuzzer();
  initCamera();
  initRfid();
  initSpots();

  // Khoi chay Task 2 (HC-SR04) truoc tren Core 1 de som chot trang thai 3 vi tri
  xTaskCreatePinnedToCore(spotTask, "SpotTask", 4096, nullptr, 2, &g_spotTaskHandle, 1);

  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  if (ensureWiFi(20000)) {
    syncTimeNtp(3000);
  }

  // Cho toi da 600 ms neu con cam bien chua khoa trang thai ban dau
  const uint32_t spotWaitStart = millis();
  while (static_cast<uint32_t>(millis() - spotWaitStart) < 600U) {
    bool hasUnknown = false;
    if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
      for (size_t i = 0; i < NUM_SPOTS; ++i) {
        if (g_spotStates[i] == HCSR04SpotState::Unknown) {
          hasUnknown = true;
          break;
        }
      }
      xSemaphoreGive(g_stateMutex);
    }
    if (!hasUnknown) {
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }

  printHelp();
  String initSummary;
  int initCount = 0;
  int initNewCount = 0;
  readSpotSnapshot(initSummary, initCount, initNewCount);
  LOG("SPOT", "Trang thai ban dau: %s | count=%d (new_count=%d)",
      initSummary.c_str(), initCount, initNewCount);

  // Khoi chay Task 1 (RC522 + Serial + Camera + Dual-POST) tren Core 1
  xTaskCreatePinnedToCore(gateTask, "GateTask", 8192, nullptr, 1, &g_gateTaskHandle, 1);
  buzzerPlayPattern(BuzzerPattern::BootReady);
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}
