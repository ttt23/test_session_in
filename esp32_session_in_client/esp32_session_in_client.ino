// ============================================================================
// esp32_session_in_client.ino
// ESP32-S3 N16R8 + OV7670 + 2x RFID RC522 (IN/OUT) + 3x HC-SR04 + Active Buzzer + Servo (3 Tasks):
//   - Task 2 (spotTask, Core 1, Priority 2): Quet tuan tu 3 cam bien sieu am
//       A1, A2, A3 -> cap nhat trang thai, bien `new_count` va danh dau co dirty de dong bo
//       (KHONG thay doi bien `count`, chi cam bien quet va gui len Backend).
//   - Task 3 (spotSyncTask, Core 0, Priority 1): Gui bat dong bo trang thai vi tri do
//       len Backend (:5000/spots/{id}/in | /out) bang co dirtyMask, tu retry sau 2s.
//   - Task 1 (gateTask, Core 1, Priority 1): Nhan tin hieu tu Serial hoac 2 dau doc RC522:
//       + Cong VAO (SDA = GPIO 47): kiem tra `count > 0` moi chup OV7670 & Dual-POST
//         len Archive Server (:8090/archive) va Backend (:5000/sessions/in)
//         -> neu SUCCESS: `if (count > 0) count--` + 2 bip ngan.
//       + Cong RA  (SDA = GPIO 3): chup OV7670 & Dual-POST len Archive Server
//         va Backend (:5000/sessions/out) (khong chan khi count == 0)
//         -> neu SUCCESS: `if (count < NUM_SPOTS) count++` + 3 bip ngan.
//   - Active Buzzer 2 chan (GPIO 46, non-blocking qua esp_timer):
//       1 bip ngan (khoi dong / nhan the), 2 bip ngan (VAO SUCCESS),
//       3 bip ngan (RA SUCCESS), 1 bip dai (het cho / loi).
//   - Servo thanh chan (GPIO 40, nguon ngoai 5V, chung GND, non-blocking qua esp_timer):
//       Mo thanh chan khi xe VAO/RA duoc Backend chap nhan (SUCCESS), giu mo
//       SERVO_OPEN_HOLD_MS roi tu dong dong lai. Dung LEDC_TIMER_1/CHANNEL_2
//       de khong dung cham LEDC_TIMER_0/CHANNEL_0 dang cap XCLK cho OV7670.
//
// Lenh qua Serial Monitor (115200 baud, chon "Newline"):
//   in [card_id]     : gia lap quet cong VAO (/sessions/in), co the kem card_id moi
//   out [card_id]    : gia lap quet cong RA (/sessions/out), co the kem card_id moi
//   <card_id> / s    : giu tuong thich -> gia lap quet cong VAO (/sessions/in)
//   spots / detail   : xem chi tiet trang thai va khoang cach (cm) 3 cam bien
//   sync count       : dong bo lai count = new_count (dung khi test khong cho xe do)
//   sync spots       : day lai trang thai A1..A3 len Backend (/spots/{id}/in|out)
//   spotsync on/off  : bat/tat tu dong dong bo trang thai vi tri do len Backend
//   buzzer on/off    : bat/tat am bao Buzzer
//   buzzer test [1..4]: test Buzzer (1=nhan the, 2=VAO OK, 3=RA OK, 4=tu choi/loi)
//   auto <giay>      : bat/tat tu dong gui cong VAO moi N giay (0 = tat)
//   archive on/off   : bat/tat gui ban sao len Archive Server
//   rfid init        : khoi tao lai ca 2 dau doc RC522
//   rfid gain <0..7> : doi do loi thu song ca 2 RC522 (0=18dB .. 7=48dB, mac dinh 4=33dB)
//   rfid mux on/off  : bat/tat che do luan phien ang-ten tranh nhieu RF khi dat gan
//   servo open/close : mo (tu dong dong sau thoi gian giu) / dong thanh chan ngay
//   servo time <giay>: doi thoi gian giu thanh chan mo (1..60 giay)
//   status           : xem trang thai Wi-Fi / NTP / Camera / 2x RC522 / HC-SR04 / Buzzer / PSRAM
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
#include <driver/ledc.h>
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
const char *BACKEND_PATH_IN  = "/sessions/in";
const char *BACKEND_PATH_OUT = "/sessions/out";

// Dong bo trang thai tung o do (A1..A3) len Backend (POST /spots/{id}/in | /out)
constexpr bool SPOT_SYNC_ENABLED_DEFAULT = true;
const char *BACKEND_SPOT_PATH_PREFIX = "/spots/";
constexpr uint32_t HTTP_SPOT_CONNECT_TIMEOUT_MS = 3000;
constexpr uint32_t HTTP_SPOT_RESPONSE_TIMEOUT_MS = 5000;
constexpr uint32_t SPOT_SYNC_RETRY_INTERVAL_MS = 2000;

enum class GateDirection : uint8_t {
  In = 0,
  Out = 1,
};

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

// Chan 2 module RC522 dung chung bus SPI cho ESP32-S3 N16R8
// (tranh OV7670 4..17, PSRAM 26..37, HC-SR04 1,2,38,39)
constexpr int RC522_PIN_SCK        = 18;
constexpr int RC522_PIN_MOSI       = 21;
constexpr int RC522_PIN_MISO       = 42;
constexpr int RC522_PIN_SDA_IN     = 47;  // Cong VAO -> POST /sessions/in
constexpr int RC522_PIN_SDA_OUT    = 3;   // Cong RA  -> POST /sessions/out
constexpr int RC522_PIN_RST_SHARED = 48;  // Chan RST noi chung ca 2 module (-1 neu keo len 3.3V)

constexpr bool RC522_MULTIPLEX_ANTENNA_DEFAULT = false;
constexpr uint32_t RC522_INTER_READER_DELAY_MS = 25;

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
  ExitSuccess,
  RejectedOrError,
};

// Servo thanh chan (SG90 / MG90S / MG996R) - nguon ngoai 5V, BAT BUOC chung GND voi ESP32-S3
constexpr int SERVO_PIN = 40;
// OV7670 dang dung LEDC_TIMER_0 + LEDC_CHANNEL_0 cho XCLK (10 MHz) -> servo dung TIMER_1 + CHANNEL_2.
// Luu y: KHONG dung ledcAttach() cua Arduino cho servo vi no khong biet TIMER_0 dang ban
// (esp_camera cau hinh truc tiep qua IDF) va co the cau hinh lai TIMER_0 ve 50 Hz -> mat anh camera.
constexpr ledc_mode_t SERVO_LEDC_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t SERVO_LEDC_TIMER = LEDC_TIMER_1;
constexpr ledc_channel_t SERVO_LEDC_CHANNEL = LEDC_CHANNEL_2;
constexpr ledc_timer_bit_t SERVO_LEDC_RESOLUTION = LEDC_TIMER_14_BIT;
constexpr uint32_t SERVO_PWM_FREQ_HZ = 50;         // chu ky 20 ms
constexpr uint32_t SERVO_PERIOD_US = 1000000UL / SERVO_PWM_FREQ_HZ;
constexpr uint32_t SERVO_MIN_PULSE_US = 500;       // xung ung voi 0 do (SG90: 500..2400 us)
constexpr uint32_t SERVO_MAX_PULSE_US = 2400;      // xung ung voi 180 do
constexpr int SERVO_CLOSED_ANGLE = 0;              // goc thanh chan DONG
constexpr int SERVO_OPEN_ANGLE = 90;               // goc thanh chan MO
constexpr uint32_t SERVO_OPEN_HOLD_MS_DEFAULT = 5000;  // thoi gian giu mo truoc khi tu dong dong
constexpr uint32_t SERVO_SETTLE_MS = 700;          // cho servo quay ve xong roi ngat xung (giam rung/nong)
// true : chi mo khi Backend tra SUCCESS (khuyen dung cho bai do xe that)
// false: mo ngay khi quet the hop le (cong VAO van bi chan neu het cho)
constexpr bool SERVO_OPEN_ON_SUCCESS_ONLY = true;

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
static RC522Reader g_rfidIn;
static RC522Reader g_rfidOut;
static RC522Manager g_rfidManager(RC522_INTER_READER_DELAY_MS, RC522_MULTIPLEX_ANTENNA_DEFAULT);
static HCSR04Spot g_spots[NUM_SPOTS];
static HCSR04SpotManager g_spotManager(SPOT_SCAN_INTERVAL_MS);

// Bien toan cuc chung duoc GateTask, SpotTask & SpotSyncTask doc/cap nhat qua g_stateMutex
static int count = static_cast<int>(NUM_SPOTS);
static int new_count = 0;
static HCSR04SpotState g_spotStates[NUM_SPOTS] = {
    HCSR04SpotState::Unknown,
    HCSR04SpotState::Unknown,
    HCSR04SpotState::Unknown,
};
static float g_spotDistancesCm[NUM_SPOTS] = {-1.0f, -1.0f, -1.0f};
static uint16_t g_spotDirtyMask = 0;
static bool g_spotSyncEnabled = SPOT_SYNC_ENABLED_DEFAULT;
static uint32_t g_spotSyncOkCount = 0;
static uint32_t g_spotSyncFailCount = 0;

static TaskHandle_t g_gateTaskHandle = nullptr;
static TaskHandle_t g_spotTaskHandle = nullptr;
static TaskHandle_t g_spotSyncTaskHandle = nullptr;

static String g_cardId = "CARD001";
static uint32_t g_sendSeq = 0;
static uint32_t g_autoSendIntervalMs = 0;
static uint32_t g_lastAutoSendMs = 0;
static bool g_archiveEnabled = ARCHIVE_ENABLED;
static bool g_ntpSynced = false;

static const char *gateDirLabel(GateDirection dir) {
  return (dir == GateDirection::Out) ? "OUT" : "IN";
}

static const char *backendPathForDir(GateDirection dir) {
  return (dir == GateDirection::Out) ? BACKEND_PATH_OUT : BACKEND_PATH_IN;
}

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

static const char *describeBackendCode(const String &code, GateDirection dir) {
  if (code == "SUCCESS") {
    return (dir == GateDirection::Out) ? "Xe ra khoi bai thanh cong" : "Xe vao bai thanh cong";
  }
  if (code == "CARD_ID_EXISTS") return "The nay dang co xe trong bai";
  if (code == "LICENSE_PLATE_EXISTS") return "Bien so nay da co trong bai";
  if (code == "CARD_NOT_FOUND") return "The nay khong co phien gui xe trong bai";
  if (code == "LICENSE_PLATE_NOT_MATCH") return "Bien so luc ra khong khop voi luc vao";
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
// 4B. 2 MODULE RFID RC522 (CONG VAO SDA=47, CONG RA SDA=3, DUNG CHUNG SPI)
// ============================================================================
static RC522ReaderConfig makeRfidConfig(const char *readerId, int sdaPin, bool initSpiBus) {
  RC522ReaderConfig cfg;
  cfg.readerId = readerId;
  cfg.hardware.pins.sckPin = RC522_PIN_SCK;
  cfg.hardware.pins.mosiPin = RC522_PIN_MOSI;
  cfg.hardware.pins.misoPin = RC522_PIN_MISO;
  cfg.hardware.pins.csPin = sdaPin;
  // Giu rstPin = -1 trong config vi 2 module dung chung chan RST, tranh
  // hardReset() cua module nay lam mat cau hinh thanh ghi cua module kia.
  cfg.hardware.pins.rstPin = -1;
  cfg.hardware.spi = &SPI;
  cfg.hardware.initSpiBus = initSpiBus;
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
  return cfg;
}

static void pulseSharedRfidReset() {
  // Keo HIGH ca 2 chan SDA truoc khi reset/begin de tranh tranh chap MISO
  pinMode(RC522_PIN_SDA_IN, OUTPUT);
  digitalWrite(RC522_PIN_SDA_IN, HIGH);
  pinMode(RC522_PIN_SDA_OUT, OUTPUT);
  digitalWrite(RC522_PIN_SDA_OUT, HIGH);

  if (RC522_PIN_RST_SHARED >= 0) {
    pinMode(RC522_PIN_RST_SHARED, OUTPUT);
    digitalWrite(RC522_PIN_RST_SHARED, LOW);
    delay(2);
    digitalWrite(RC522_PIN_RST_SHARED, HIGH);
    delay(50);
  }
}

static void logRfidInitResult(const char *label, int sdaPin, RC522Error err, const RC522Reader &reader) {
  if (err == RC522Error::Ok) {
    LOG("RFID", "RC522_%s (SDA=%d) san sang (VersionReg=0x%02X | SCK=%d MOSI=%d MISO=%d RST=%d)",
        label,
        sdaPin,
        reader.getStatus().firmwareVersion,
        RC522_PIN_SCK, RC522_PIN_MOSI, RC522_PIN_MISO, RC522_PIN_RST_SHARED);
  } else {
    LOG("RFID", "CANH BAO: RC522_%s (SDA=%d) chua san sang (%s, VersionReg=0x%02X). Se tu phuc hoi khi cam lai.",
        label,
        sdaPin,
        rc522ErrorToString(err),
        reader.getStatus().firmwareVersion);
  }
}

static bool initRfid() {
  const bool mux = g_rfidManager.getMultiplexAntenna();
  g_rfidManager.clear();

  pulseSharedRfidReset();

  const RC522Error errIn = g_rfidIn.begin(makeRfidConfig("IN", RC522_PIN_SDA_IN, true));
  const RC522Error errOut = g_rfidOut.begin(makeRfidConfig("OUT", RC522_PIN_SDA_OUT, false));

  logRfidInitResult("IN", RC522_PIN_SDA_IN, errIn, g_rfidIn);
  logRfidInitResult("OUT", RC522_PIN_SDA_OUT, errOut, g_rfidOut);

  g_rfidManager.addReader(&g_rfidIn);
  g_rfidManager.addReader(&g_rfidOut);
  g_rfidManager.setMultiplexAntenna(mux);

  return (errIn == RC522Error::Ok) && (errOut == RC522Error::Ok);
}

static void reinitAllRfid() {
  const bool mux = g_rfidManager.getMultiplexAntenna();
  pulseSharedRfidReset();

  const RC522Error errIn = g_rfidIn.reinit();
  const RC522Error errOut = g_rfidOut.reinit();
  g_rfidManager.setMultiplexAntenna(mux);

  LOG("CMD ", "Reinit RC522_IN (SDA=%d) -> %s (ver=0x%02X)",
      RC522_PIN_SDA_IN, rc522ErrorToString(errIn), g_rfidIn.getStatus().firmwareVersion);
  LOG("CMD ", "Reinit RC522_OUT (SDA=%d) -> %s (ver=0x%02X)",
      RC522_PIN_SDA_OUT, rc522ErrorToString(errOut), g_rfidOut.getStatus().firmwareVersion);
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
    case BuzzerPattern::ExitSuccess:
      buzzerBeep(3, 100, 100);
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
// 4E. SERVO THANH CHAN (GPIO 40, LEDC_TIMER_1 / LEDC_CHANNEL_2, NON-BLOCKING)
// ============================================================================
enum class ServoPhase : uint8_t {
  Released = 0,  // da dong va ngat xung PWM (khong rung, khong nong)
  Open,          // dang giu mo, cho het thoi gian giu
  Closing,       // dang quay ve vi tri dong, cho servo on dinh roi ngat xung
};

static SemaphoreHandle_t g_servoMutex = nullptr;
static esp_timer_handle_t g_servoTimer = nullptr;
static bool g_servoReady = false;
static ServoPhase g_servoPhase = ServoPhase::Released;
static uint32_t g_servoOpenHoldMs = SERVO_OPEN_HOLD_MS_DEFAULT;
static uint32_t g_servoOpenCount = 0;

static uint32_t servoAngleToDuty(int angle) {
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  const uint32_t pulseUs = SERVO_MIN_PULSE_US +
      static_cast<uint32_t>(angle) * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) / 180U;
  const uint32_t maxDuty = (1UL << SERVO_LEDC_RESOLUTION);
  return static_cast<uint32_t>((static_cast<uint64_t>(pulseUs) * maxDuty) / SERVO_PERIOD_US);
}

static void servoWriteDutyRaw(uint32_t duty) {
  ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty);
  ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
}

static void servoRestartTimerLocked(uint32_t delayMs) {
  if (g_servoTimer == nullptr) {
    return;
  }
  esp_timer_stop(g_servoTimer);  // bo qua loi ESP_ERR_INVALID_STATE neu timer chua chay
  esp_timer_start_once(g_servoTimer, static_cast<uint64_t>(delayMs) * 1000ULL);
}

static void onServoTimer(void * /*arg*/) {
  const bool locked =
      (g_servoMutex != nullptr && xSemaphoreTake(g_servoMutex, portMAX_DELAY) == pdTRUE);

  if (g_servoPhase == ServoPhase::Open) {
    // Het thoi gian giu -> quay ve vi tri dong
    servoWriteDutyRaw(servoAngleToDuty(SERVO_CLOSED_ANGLE));
    g_servoPhase = ServoPhase::Closing;
    servoRestartTimerLocked(SERVO_SETTLE_MS);
  } else if (g_servoPhase == ServoPhase::Closing) {
    // Servo da ve vi tri dong -> ngat xung de servo khong rung/nong
    servoWriteDutyRaw(0);
    g_servoPhase = ServoPhase::Released;
  }

  if (locked) {
    xSemaphoreGive(g_servoMutex);
  }
}

static bool initServo() {
  ledc_timer_config_t timerCfg = {};
  timerCfg.speed_mode = SERVO_LEDC_MODE;
  timerCfg.duty_resolution = SERVO_LEDC_RESOLUTION;
  timerCfg.timer_num = SERVO_LEDC_TIMER;
  timerCfg.freq_hz = SERVO_PWM_FREQ_HZ;
  timerCfg.clk_cfg = LEDC_AUTO_CLK;  // cung nguon clock voi XCLK cua esp_camera
  esp_err_t err = ledc_timer_config(&timerCfg);
  if (err != ESP_OK) {
    LOG("SERV", "LOI ledc_timer_config (TIMER_1, 50 Hz): %s", esp_err_to_name(err));
    return false;
  }

  ledc_channel_config_t chCfg = {};
  chCfg.gpio_num = SERVO_PIN;
  chCfg.speed_mode = SERVO_LEDC_MODE;
  chCfg.channel = SERVO_LEDC_CHANNEL;
  chCfg.intr_type = LEDC_INTR_DISABLE;
  chCfg.timer_sel = SERVO_LEDC_TIMER;
  chCfg.duty = servoAngleToDuty(SERVO_CLOSED_ANGLE);  // khoi dong o vi tri DONG
  chCfg.hpoint = 0;
  err = ledc_channel_config(&chCfg);
  if (err != ESP_OK) {
    LOG("SERV", "LOI ledc_channel_config (GPIO %d, CHANNEL_2): %s", SERVO_PIN, esp_err_to_name(err));
    return false;
  }

  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = &onServoTimer;
  timerArgs.arg = nullptr;
  timerArgs.dispatch_method = ESP_TIMER_TASK;
  timerArgs.name = "servo_tmr";
  err = esp_timer_create(&timerArgs, &g_servoTimer);
  if (err != ESP_OK) {
    g_servoTimer = nullptr;
    LOG("SERV", "LOI esp_timer_create cho Servo: %s", esp_err_to_name(err));
    return false;
  }

  g_servoReady = true;
  if (g_servoMutex != nullptr && xSemaphoreTake(g_servoMutex, portMAX_DELAY) == pdTRUE) {
    g_servoPhase = ServoPhase::Closing;  // cho servo ve vi tri dong roi ngat xung
    servoRestartTimerLocked(SERVO_SETTLE_MS);
    xSemaphoreGive(g_servoMutex);
  }

  LOG("SERV", "Servo thanh chan san sang (GPIO %d, 50 Hz, TIMER_1/CH_2) | dong=%d do, mo=%d do, giu mo %lu ms",
      SERVO_PIN, SERVO_CLOSED_ANGLE, SERVO_OPEN_ANGLE,
      static_cast<unsigned long>(g_servoOpenHoldMs));
  return true;
}

// Mo thanh chan va hen gio tu dong dong. Neu dang mo thi gia han them thoi gian giu.
static void servoOpenGate(const char *reason) {
  if (!g_servoReady) {
    LOG("SERV", "Bo qua mo thanh chan (%s): servo chua khoi tao", reason);
    return;
  }
  uint32_t holdMs = 0;
  uint32_t openCount = 0;
  bool extended = false;
  if (g_servoMutex != nullptr && xSemaphoreTake(g_servoMutex, portMAX_DELAY) == pdTRUE) {
    extended = (g_servoPhase == ServoPhase::Open);
    servoWriteDutyRaw(servoAngleToDuty(SERVO_OPEN_ANGLE));
    g_servoPhase = ServoPhase::Open;
    servoRestartTimerLocked(g_servoOpenHoldMs);
    holdMs = g_servoOpenHoldMs;
    openCount = ++g_servoOpenCount;
    xSemaphoreGive(g_servoMutex);
  }
  LOG("SERV", "%s thanh chan (%s) -> %d do, tu dong dong sau %lu ms | lan mo #%lu",
      extended ? "Gia han MO" : "MO", reason, SERVO_OPEN_ANGLE,
      static_cast<unsigned long>(holdMs), static_cast<unsigned long>(openCount));
}

static void servoCloseGateNow(const char *reason) {
  if (!g_servoReady) {
    return;
  }
  if (g_servoMutex != nullptr && xSemaphoreTake(g_servoMutex, portMAX_DELAY) == pdTRUE) {
    servoWriteDutyRaw(servoAngleToDuty(SERVO_CLOSED_ANGLE));
    g_servoPhase = ServoPhase::Closing;
    servoRestartTimerLocked(SERVO_SETTLE_MS);
    xSemaphoreGive(g_servoMutex);
  }
  LOG("SERV", "DONG thanh chan ngay (%s) -> %d do", reason, SERVO_CLOSED_ANGLE);
}

static const char *servoPhaseLabel() {
  ServoPhase phase = ServoPhase::Released;
  if (g_servoMutex != nullptr && xSemaphoreTake(g_servoMutex, portMAX_DELAY) == pdTRUE) {
    phase = g_servoPhase;
    xSemaphoreGive(g_servoMutex);
  }
  switch (phase) {
    case ServoPhase::Open:    return "OPEN";
    case ServoPhase::Closing: return "CLOSING";
    case ServoPhase::Released:
    default:                  return "CLOSED";
  }
}

// ============================================================================
// 5. DUAL-POST: (1) ARCHIVE SERVER -> (2) BACKEND /sessions/in HOAC /sessions/out
// ============================================================================
static bool postToArchiveServer(const uint8_t *jpg,
                                size_t len,
                                uint32_t seq,
                                GateDirection dir,
                                const String &cardId,
                                const String &sentAt) {
  const String url = String("http://") + ARCHIVE_HOST + ":" + ARCHIVE_PORT +
                     ARCHIVE_PATH + "?seq=" + seq +
                     "&dir=" + gateDirLabel(dir) +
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

static bool postToBackendSession(const uint8_t *jpg,
                                 size_t len,
                                 const String &cardId,
                                 GateDirection dir) {
  const String url = String("http://") + BACKEND_HOST + ":" + BACKEND_PORT +
                     backendPathForDir(dir) + "?card_id=" + urlEncode(cardId);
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
    LOG("RESP", "code = %s -> %s", code.c_str(), describeBackendCode(code, dir));
  } else if (status == 422) {
    LOG("RESP", "HTTP 422: request sai dinh dang (thieu query card_id?)");
  } else {
    LOG("RESP", "Khong tim thay truong 'code' trong response JSON");
  }

  return status == 200 && code == "SUCCESS";
}

static bool captureAndSendInternal(const String &cardId, GateDirection dir, const char *source) {
  ++g_sendSeq;
  const uint32_t runStartMs = millis();
  LOG("RUN ", "========== Lan gui #%lu | dir=%s | source=%s | card_id=%s ==========",
      static_cast<unsigned long>(g_sendSeq), gateDirLabel(dir), source, cardId.c_str());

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
  LOG("TIME", "Thoi diem gui tin: %s (uptime %lu ms) | seq=#%lu | dir=%s | card_id=%s",
      sentAt.c_str(), static_cast<unsigned long>(sendUptimeMs),
      static_cast<unsigned long>(g_sendSeq), gateDirLabel(dir), cardId.c_str());

  // Buoc 1: Gui ban sao sang Archive Server de luu file kiem tra
  if (g_archiveEnabled) {
    postToArchiveServer(jpg.data, jpg.len, g_sendSeq, dir, cardId, sentAt);
  } else {
    LOG("ARCH", "Bo qua Archive Server (ARCHIVE=OFF)");
  }

  // Buoc 2: Gui truc tiep len Backend xu ly anh (/sessions/in hoac /sessions/out)
  const bool backendOk = postToBackendSession(jpg.data, jpg.len, cardId, dir);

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

static void processGateRequest(const String &cardId, GateDirection dir, const char *source) {
  g_lastAutoSendMs = millis();

  String spotSummary;
  int curCount = 0;
  int curNewCount = 0;
  readSpotSnapshot(spotSummary, curCount, curNewCount);

  // Luon log tinh hinh vi tri hien tai truoc khi gui request hoac tu choi
  LOG("SPOT", "%s | count=%d (new_count=%d)", spotSummary.c_str(), curCount, curNewCount);

  // Chi kiem tra het cho khi xe VAO; xe RA luon duoc phep xu ly ngay ca khi bai day
  if (dir == GateDirection::In && curCount <= 0) {
    LOG("GATE", "HET VI TRI TRONG (count=%d) -> Khong gui request (source=%s, card_id=%s)",
        curCount, source, cardId.c_str());
    buzzerPlayPattern(BuzzerPattern::RejectedOrError);
    drainSerialRx();
    g_lastAutoSendMs = millis();
    return;
  }

  buzzerPlayPattern(BuzzerPattern::TriggerAck);

  // Che do mo ngay khi quet the (khong cho ket qua Backend)
  if (!SERVO_OPEN_ON_SUCCESS_ONLY) {
    servoOpenGate(dir == GateDirection::Out ? "quet the cong RA" : "quet the cong VAO");
  }

  const bool ok = captureAndSendInternal(cardId, dir, source);
  if (ok) {
    int updatedCount = 0;
    int latestNewCount = 0;
    if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
      if (dir == GateDirection::In) {
        if (count > 0) {
          count--;
        }
      } else {
        if (count < static_cast<int>(NUM_SPOTS)) {
          count++;
        }
      }
      updatedCount = count;
      latestNewCount = new_count;
      xSemaphoreGive(g_stateMutex);
    } else {
      if (dir == GateDirection::In) {
        if (count > 0) {
          count--;
        }
      } else {
        if (count < static_cast<int>(NUM_SPOTS)) {
          count++;
        }
      }
      updatedCount = count;
      latestNewCount = new_count;
    }

    if (dir == GateDirection::In) {
      LOG("SPOT", "Cho xe VAO thanh cong (card_id=%s) -> cap nhat count=%d (new_count=%d)",
          cardId.c_str(), updatedCount, latestNewCount);
      buzzerPlayPattern(BuzzerPattern::EntrySuccess);
    } else {
      LOG("SPOT", "Cho xe RA thanh cong (card_id=%s) -> cap nhat count=%d (new_count=%d)",
          cardId.c_str(), updatedCount, latestNewCount);
      buzzerPlayPattern(BuzzerPattern::ExitSuccess);
    }

    if (SERVO_OPEN_ON_SUCCESS_ONLY) {
      servoOpenGate(dir == GateDirection::Out ? "xe RA SUCCESS" : "xe VAO SUCCESS");
    }
  } else {
    buzzerPlayPattern(BuzzerPattern::RejectedOrError);
  }

  drainSerialRx();
  g_lastAutoSendMs = millis();
}

// ============================================================================
// 5B. DONG BO TRANG THAI VI TRI DO LEN BACKEND (/spots/{id}/in | /out)
// ============================================================================
static bool postSpotStateToBackend(const char *spotId, HCSR04SpotState state) {
  if (spotId == nullptr ||
      (state != HCSR04SpotState::Occupied && state != HCSR04SpotState::Empty)) {
    return false;
  }

  const char *suffix = (state == HCSR04SpotState::Occupied) ? "/in" : "/out";
  const String url = String("http://") + BACKEND_HOST + ":" + BACKEND_PORT +
                     BACKEND_SPOT_PATH_PREFIX + spotId + suffix;

  HTTPClient http;
  http.setConnectTimeout(HTTP_SPOT_CONNECT_TIMEOUT_MS);
  http.setTimeout(HTTP_SPOT_RESPONSE_TIMEOUT_MS);
  http.setReuse(false);
  if (!http.begin(url)) {
    LOG("SYNC", "LOI: http.begin() that bai cho %s", url.c_str());
    return false;
  }

  http.addHeader("Connection", "close");

  const uint32_t t0 = millis();
  const int status = http.POST(String(""));
  const uint32_t elapsedMs = millis() - t0;

  if (status < 0) {
    LOG("SYNC", "LOI ket noi POST %s (%d: %s) -> thu lai sau %lu ms",
        url.c_str(),
        status,
        HTTPClient::errorToString(status).c_str(),
        static_cast<unsigned long>(SPOT_SYNC_RETRY_INTERVAL_MS));
    http.end();
    return false;
  }

  const String body = http.getString();
  http.end();

  const String code = jsonStringField(body, "code");
  const bool ok = (status == 200 && code == "SUCCESS");
  LOG("SYNC", "POST %s -> HTTP %d (%s, %lu ms)",
      url.c_str(),
      status,
      code.length() > 0 ? code.c_str() : "NO_CODE",
      static_cast<unsigned long>(elapsedMs));
  return ok;
}

// ============================================================================
// 6. TASK 1 (GATE) & TASK 2 (HC-SR04) TREN CORE 1, TASK 3 (SPOTSYNC) TREN CORE 0
// ============================================================================
static void handleRfid() {
  RC522Reader *active = g_rfidManager.update();
  if (active == nullptr) {
    return;
  }

  const int sdaPin = active->hardware().getConfig().pins.csPin;
  const GateDirection dir =
      (sdaPin == RC522_PIN_SDA_OUT) ? GateDirection::Out : GateDirection::In;
  const char *dirLabel = gateDirLabel(dir);

  char sourceBuf[24] = {};
  snprintf(sourceBuf, sizeof(sourceBuf), "RFID_%s(SDA=%d)", dirLabel, sdaPin);

  RC522CardEvent ev;
  while (active->pollEvent(ev)) {
    switch (ev.type) {
      case RC522EventType::CardTapped:
        LOG("RFID", "Quet the cong %s (SDA=%d): UID=%s (%u byte, %s)",
            dirLabel,
            sdaPin,
            ev.uid.hex,
            static_cast<unsigned>(ev.uid.size),
            rc522PiccTypeToString(ev.uid.piccType));
        g_cardId = ev.uid.hex;
        processGateRequest(g_cardId, dir, sourceBuf);
        break;
      case RC522EventType::CardRemoved:
        LOG("RFID", "Rut the cong %s (SDA=%d): UID=%s",
            dirLabel, sdaPin, ev.uid.hex);
        break;
      case RC522EventType::HardwareRecovered:
        LOG("RFID", "Tu phuc hoi MFRC522 cong %s (SDA=%d, VersionReg=0x%02X)",
            dirLabel, sdaPin, active->getStatus().firmwareVersion);
        break;
      default:
        break;
    }
  }
}

static void printHelp() {
  LOG("HELP", "Lenh qua Serial Monitor (115200 baud, Newline) hoac quet the 2 dau doc RFID:");
  LOG("HELP", "  in [card_id]   : gia lap quet cong VAO (/sessions/in)");
  LOG("HELP", "  out [card_id]  : gia lap quet cong RA (/sessions/out)");
  LOG("HELP", "  <card_id> / s  : gia lap quet cong VAO voi card_id moi / hien tai (%s)", g_cardId.c_str());
  LOG("HELP", "  spots / detail : xem trang thai va khoang cach (cm) 3 cam bien HC-SR04");
  LOG("HELP", "  sync count     : dong bo lai count = new_count");
  LOG("HELP", "  sync spots     : day lai trang thai A1..A3 len Backend (/spots/{id}/in|out)");
  LOG("HELP", "  spotsync on/off: bat/tat tu dong dong bo trang thai vi tri do len Backend");
  LOG("HELP", "  buzzer on/off  : bat/tat am bao Buzzer (GPIO %d)", BUZZER_PIN);
  LOG("HELP", "  buzzer test [n]: test Buzzer (1=nhan the, 2=VAO OK, 3=RA OK, 4=tu choi/loi)");
  LOG("HELP", "  auto <giay>    : tu dong gui cong VAO moi N giay (0 = tat)");
  LOG("HELP", "  archive on/off : bat/tat Dual-POST luu anh len Archive Server");
  LOG("HELP", "  rfid init      : khoi tao lai ca 2 dau doc RC522 (SDA=%d, SDA=%d)",
      RC522_PIN_SDA_IN, RC522_PIN_SDA_OUT);
  LOG("HELP", "  rfid gain <0..7>: doi do loi thu song ca 2 RC522 (mac dinh 4=33dB)");
  LOG("HELP", "  rfid mux on/off: bat/tat luan phien ang-ten tranh nhieu RF khi dat gan");
  LOG("HELP", "  servo open     : mo thanh chan (GPIO %d), tu dong dong sau %lu ms",
      SERVO_PIN, static_cast<unsigned long>(g_servoOpenHoldMs));
  LOG("HELP", "  servo close    : dong thanh chan ngay");
  LOG("HELP", "  servo time <s> : doi thoi gian giu thanh chan mo (1..60 giay)");
  LOG("HELP", "  status         : xem trang thai Wi-Fi / NTP / Camera / 2x RC522 / HC-SR04");
  LOG("HELP", "  init           : khoi tao lai camera");
  LOG("HELP", "Backend IN  : http://%s:%u%s?card_id=...", BACKEND_HOST, BACKEND_PORT, BACKEND_PATH_IN);
  LOG("HELP", "Backend OUT : http://%s:%u%s?card_id=...", BACKEND_HOST, BACKEND_PORT, BACKEND_PATH_OUT);
  LOG("HELP", "Backend SPOT: http://%s:%u/spots/{A1..A3}/in|out", BACKEND_HOST, BACKEND_PORT);
  LOG("HELP", "Archive     : http://%s:%u%s", ARCHIVE_HOST, ARCHIVE_PORT, ARCHIVE_PATH);
}

static void printStatus() {
  const OV7670Status st = g_camera.getStatus();
  const RC522Status rfIn = g_rfidIn.getStatus();
  const RC522Status rfOut = g_rfidOut.getStatus();
  String spotSummary;
  int curCount = 0;
  int curNewCount = 0;
  readSpotSnapshot(spotSummary, curCount, curNewCount);

  bool syncEnabled = SPOT_SYNC_ENABLED_DEFAULT;
  uint16_t pendingMask = 0;
  uint32_t okCnt = 0;
  uint32_t failCnt = 0;
  if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
    syncEnabled = g_spotSyncEnabled;
    pendingMask = g_spotDirtyMask;
    okCnt = g_spotSyncOkCount;
    failCnt = g_spotSyncFailCount;
    xSemaphoreGive(g_stateMutex);
  } else {
    syncEnabled = g_spotSyncEnabled;
    pendingMask = g_spotDirtyMask;
    okCnt = g_spotSyncOkCount;
    failCnt = g_spotSyncFailCount;
  }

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
  LOG("STAT", "RC522_IN  (SDA=%d): ready=%d healthy=%d present=%d ver=0x%02X err=%s | taps=%lu suppressed=%lu recov=%lu | mux=%s",
      RC522_PIN_SDA_IN,
      rfIn.ready ? 1 : 0,
      rfIn.healthy ? 1 : 0,
      rfIn.cardPresent ? 1 : 0,
      rfIn.firmwareVersion,
      rc522ErrorToString(rfIn.lastError),
      static_cast<unsigned long>(rfIn.tapCount),
      static_cast<unsigned long>(rfIn.suppressedCount),
      static_cast<unsigned long>(rfIn.recoveryCount),
      g_rfidManager.getMultiplexAntenna() ? "ON" : "OFF");
  LOG("STAT", "RC522_OUT (SDA=%d): ready=%d healthy=%d present=%d ver=0x%02X err=%s | taps=%lu suppressed=%lu recov=%lu",
      RC522_PIN_SDA_OUT,
      rfOut.ready ? 1 : 0,
      rfOut.healthy ? 1 : 0,
      rfOut.cardPresent ? 1 : 0,
      rfOut.firmwareVersion,
      rc522ErrorToString(rfOut.lastError),
      static_cast<unsigned long>(rfOut.tapCount),
      static_cast<unsigned long>(rfOut.suppressedCount),
      static_cast<unsigned long>(rfOut.recoveryCount));
  LOG("STAT", "Spots: %s | count=%d (new_count=%d)",
      spotSummary.c_str(), curCount, curNewCount);
  LOG("STAT", "SpotSync=%s (ok=%lu fail=%lu pending=0x%X)",
      syncEnabled ? "ON" : "OFF",
      static_cast<unsigned long>(okCnt),
      static_cast<unsigned long>(failCnt),
      static_cast<unsigned>(pendingMask));
  LOG("STAT", "FreeHeap=%u bytes | FreePSRAM=%u bytes | Buzzer=%s (GPIO %d)",
      static_cast<unsigned>(ESP.getFreeHeap()),
      static_cast<unsigned>(ESP.getFreePsram()),
      buzzerIsEnabled() ? "ON" : "OFF",
      BUZZER_PIN);
  LOG("STAT", "Servo=%s (GPIO %d, ready=%d) | dong=%d do, mo=%d do | giu mo %lu ms | mode=%s",
      servoPhaseLabel(),
      SERVO_PIN,
      g_servoReady ? 1 : 0,
      SERVO_CLOSED_ANGLE,
      SERVO_OPEN_ANGLE,
      static_cast<unsigned long>(g_servoOpenHoldMs),
      SERVO_OPEN_ON_SUCCESS_ONLY ? "mo khi SUCCESS" : "mo khi quet the");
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
    } else if (cmd.equalsIgnoreCase("sync spots")) {
      uint16_t pendingMask = 0;
      if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
        for (size_t i = 0; i < NUM_SPOTS; ++i) {
          if (g_spotStates[i] != HCSR04SpotState::Unknown) {
            g_spotDirtyMask |= static_cast<uint16_t>(1U << i);
          }
        }
        pendingMask = g_spotDirtyMask;
        xSemaphoreGive(g_stateMutex);
      }
      LOG("CMD ", "Da danh dau dong bo lai vi tri do (pending=0x%X)",
          static_cast<unsigned>(pendingMask));
    } else if (cmd.equalsIgnoreCase("spotsync on")) {
      uint16_t pendingMask = 0;
      if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
        g_spotSyncEnabled = true;
        for (size_t i = 0; i < NUM_SPOTS; ++i) {
          if (g_spotStates[i] != HCSR04SpotState::Unknown) {
            g_spotDirtyMask |= static_cast<uint16_t>(1U << i);
          }
        }
        pendingMask = g_spotDirtyMask;
        xSemaphoreGive(g_stateMutex);
      } else {
        g_spotSyncEnabled = true;
      }
      LOG("CMD ", "SpotSync Backend: ON (pending=0x%X)",
          static_cast<unsigned>(pendingMask));
    } else if (cmd.equalsIgnoreCase("spotsync off")) {
      if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
        g_spotSyncEnabled = false;
        xSemaphoreGive(g_stateMutex);
      } else {
        g_spotSyncEnabled = false;
      }
      LOG("CMD ", "SpotSync Backend: OFF");
    } else if (cmd.equalsIgnoreCase("init")) {
      LOG("CMD ", "Reinit camera -> %s", ov7670ErrorToString(g_camera.reinit(3, 300)));
    } else if (cmd.equalsIgnoreCase("rfid init")) {
      reinitAllRfid();
    } else if (cmd.equalsIgnoreCase("rfid mux on")) {
      g_rfidManager.setMultiplexAntenna(true);
      LOG("CMD ", "RC522 Multiplex Antenna: ON (luan phien tranh nhieu RF)");
    } else if (cmd.equalsIgnoreCase("rfid mux off")) {
      g_rfidManager.setMultiplexAntenna(false);
      LOG("CMD ", "RC522 Multiplex Antenna: OFF (2 ang-ten bat song song)");
    } else if (cmd.equalsIgnoreCase("servo open")) {
      servoOpenGate("lenh Serial");
    } else if (cmd.equalsIgnoreCase("servo close")) {
      servoCloseGateNow("lenh Serial");
    } else if (cmd.length() > 11 && cmd.substring(0, 11).equalsIgnoreCase("servo time ")) {
      const long sec = cmd.substring(11).toInt();
      if (sec >= 1 && sec <= 60) {
        if (g_servoMutex != nullptr && xSemaphoreTake(g_servoMutex, portMAX_DELAY) == pdTRUE) {
          g_servoOpenHoldMs = static_cast<uint32_t>(sec) * 1000UL;
          xSemaphoreGive(g_servoMutex);
        }
        LOG("CMD ", "Thoi gian giu thanh chan mo = %ld giay", sec);
      } else {
        LOG("CMD ", "LOI: servo time phai nam trong khoang 1..60 giay");
      }
    } else if (cmd.length() > 10 && cmd.substring(0, 10).equalsIgnoreCase("rfid gain ")) {
      const int g = cmd.substring(10).toInt();
      if (g >= 0 && g <= 7) {
        const RC522RxGain gain = static_cast<RC522RxGain>(g);
        g_rfidIn.setAntennaGain(gain);
        g_rfidOut.setAntennaGain(gain);
        LOG("CMD ", "RC522_IN & RC522_OUT rxGain = %d", g);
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
          LOG("CMD ", "Test Buzzer: 3 bip ngan (Xe RA thanh cong)");
          buzzerPlayPattern(BuzzerPattern::ExitSuccess);
        } else if (mode == 4) {
          LOG("CMD ", "Test Buzzer: 1 bip dai (Het cho / Loi)");
          buzzerPlayPattern(BuzzerPattern::RejectedOrError);
        } else {
          LOG("CMD ", "Test Buzzer: 2 bip ngan (Xe VAO thanh cong)");
          buzzerPlayPattern(BuzzerPattern::EntrySuccess);
        }
      }
    } else if (cmd.equalsIgnoreCase("archive on")) {
      g_archiveEnabled = true;
      LOG("CMD ", "Archive Dual-POST: ON");
    } else if (cmd.equalsIgnoreCase("archive off")) {
      g_archiveEnabled = false;
      LOG("CMD ", "Archive Dual-POST: OFF");
    } else if (cmd.length() > 5 && cmd.substring(0, 5).equalsIgnoreCase("auto ")) {
      const long sec = cmd.substring(5).toInt();
      g_autoSendIntervalMs = (sec > 0) ? static_cast<uint32_t>(sec) * 1000UL : 0UL;
      g_lastAutoSendMs = millis();
      LOG("CMD ", "Auto-send: %lu s", static_cast<unsigned long>(g_autoSendIntervalMs / 1000UL));
    } else if (cmd.equalsIgnoreCase("in")) {
      processGateRequest(g_cardId, GateDirection::In, "SERIAL_IN");
    } else if (cmd.length() > 3 && cmd.substring(0, 3).equalsIgnoreCase("in ")) {
      String cid = cmd.substring(3);
      cid.trim();
      if (cid.length() > 0) {
        g_cardId = cid;
      }
      processGateRequest(g_cardId, GateDirection::In, "SERIAL_IN");
    } else if (cmd.equalsIgnoreCase("out")) {
      processGateRequest(g_cardId, GateDirection::Out, "SERIAL_OUT");
    } else if (cmd.length() > 4 && cmd.substring(0, 4).equalsIgnoreCase("out ")) {
      String cid = cmd.substring(4);
      cid.trim();
      if (cid.length() > 0) {
        g_cardId = cid;
      }
      processGateRequest(g_cardId, GateDirection::Out, "SERIAL_OUT");
    } else if (cmd.equalsIgnoreCase("s")) {
      processGateRequest(g_cardId, GateDirection::In, "SERIAL_IN");
    } else {
      g_cardId = cmd;
      processGateRequest(g_cardId, GateDirection::In, "SERIAL_IN");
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
        for (size_t i = 0; i < NUM_SPOTS; ++i) {
          if (&g_spots[i] == changed) {
            g_spotDirtyMask |= static_cast<uint16_t>(1U << i);
            break;
          }
        }
        // Cam bien sieu am chi quet trang thai o do va dong bo len Backend,
        // KHONG thay doi bien `count` (chi cap nhat tai 2 cong VAO/RA).
        shouldLog = true;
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

static void spotSyncTask(void * /*arg*/) {
  bool waitingRetry = false;
  uint32_t lastFailMs = 0;

  while (true) {
    bool syncEnabled = false;
    uint16_t pendingMask = 0;
    HCSR04SpotState snapshotStates[NUM_SPOTS] = {};

    if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
      syncEnabled = g_spotSyncEnabled;
      pendingMask = g_spotDirtyMask;
      for (size_t i = 0; i < NUM_SPOTS; ++i) {
        snapshotStates[i] = g_spotStates[i];
      }
      xSemaphoreGive(g_stateMutex);
    }

    if (!syncEnabled || pendingMask == 0) {
      waitingRetry = false;
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    if (waitingRetry &&
        static_cast<uint32_t>(millis() - lastFailMs) < SPOT_SYNC_RETRY_INTERVAL_MS) {
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    // Chi kiem tra ket noi Wi-Fi hien tai, KHONG goi WiFi.begin/disconnect de tranh
    // xung dot voi ensureWiFi() trong gateTask tren Core 1.
    if (WiFi.status() != WL_CONNECTED) {
      waitingRetry = true;
      lastFailMs = millis();
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    bool anyFailed = false;
    for (size_t i = 0; i < NUM_SPOTS; ++i) {
      const uint16_t bit = static_cast<uint16_t>(1U << i);
      if ((pendingMask & bit) == 0 || snapshotStates[i] == HCSR04SpotState::Unknown) {
        continue;
      }

      if (postSpotStateToBackend(SPOT_MAPS[i].id, snapshotStates[i])) {
        if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
          ++g_spotSyncOkCount;
          // Chi xoa bit neu trang thai hien tai van khop trang thai vua gui thanh cong
          if (g_spotStates[i] == snapshotStates[i]) {
            g_spotDirtyMask &= static_cast<uint16_t>(~bit);
          }
          xSemaphoreGive(g_stateMutex);
        }
      } else {
        if (g_stateMutex != nullptr && xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
          ++g_spotSyncFailCount;
          xSemaphoreGive(g_stateMutex);
        }
        anyFailed = true;
        break;
      }
    }

    if (anyFailed) {
      waitingRetry = true;
      lastFailMs = millis();
    } else {
      waitingRetry = false;
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

static void gateTask(void * /*arg*/) {
  while (true) {
    handleSerial();
    handleRfid();

    if (g_autoSendIntervalMs > 0 &&
        static_cast<uint32_t>(millis() - g_lastAutoSendMs) >= g_autoSendIntervalMs) {
      LOG("AUTO", "Tu dong chup gui cong VAO (chu ky %lu s)",
          static_cast<unsigned long>(g_autoSendIntervalMs / 1000UL));
      processGateRequest(g_cardId, GateDirection::In, "AUTO");
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println();
  LOG("SYS ", "=== ESP32-S3 OV7670 + 2x RC522 + HCSR04 + Buzzer + Servo (3 Tasks: Core 1 Spot+Gate, Core 0 SpotSync) ===");

  g_serialMutex = xSemaphoreCreateMutex();
  g_stateMutex = xSemaphoreCreateMutex();
  g_buzzerMutex = xSemaphoreCreateMutex();
  g_servoMutex = xSemaphoreCreateMutex();

  initBuzzer();
  initCamera();  // Camera phai khoi tao TRUOC servo de chiem LEDC_TIMER_0/CHANNEL_0 cho XCLK
  initServo();   // Servo dung LEDC_TIMER_1/CHANNEL_2 rieng
  initRfid();
  initSpots();

  // Khoi chay Task 2 (HC-SR04) truoc tren Core 1 de som chot trang thai 3 vi tri
  xTaskCreatePinnedToCore(spotTask, "SpotTask", 4096, nullptr, 2, &g_spotTaskHandle, 1);

  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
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

  // Khoi chay Task 3 (dong bo trang thai A1..A3 len Backend) tren Core 0
  xTaskCreatePinnedToCore(spotSyncTask, "SpotSyncTask", 6144, nullptr, 1, &g_spotSyncTaskHandle, 0);

  // Khoi chay Task 1 (RC522 + Serial + Camera + Dual-POST) tren Core 1
  xTaskCreatePinnedToCore(gateTask, "GateTask", 8192, nullptr, 1, &g_gateTaskHandle, 1);
  buzzerPlayPattern(BuzzerPattern::BootReady);
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}
