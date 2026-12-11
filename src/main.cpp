#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "FS.h"
#include "SD_MMC.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// ================= 1. CẤU HÌNH MẠNG & CHẾ ĐỘ =================
// true  = ESP32-CAM tự phát Wi-Fi (vào http://192.168.4.1)
// false = Kết nối Wi-Fi nhà bạn (xem IP trong Serial Monitor)
#define USE_SOFT_AP       true

const char* WIFI_SSID     = "TEN_WIFI_CUA_BAN";
const char* WIFI_PASS     = "MAT_KHAU_WIFI";

const char* AP_SSID       = "FireBot-PRO";
const char* AP_PASS       = "12345678";

// true  = Mô phỏng cảm biến + cảnh báo lửa 4 hướng + 2 mô hình 3D để test ngay
// false = Nhận dữ liệu thật từ ESP32 chính qua UART
#define DEMO_SIMULATION   false

// Đường dẫn file log hộp đen trên thẻ nhớ MicroSD
static const char* SD_LOG_PATH = "/firebot_log.csv";

// ================= 2. CHÂN CAMERA AI-THINKER =================
#define FLASH_LED_PIN     4

#define PIN_CAM_PWDN      32
#define PIN_CAM_RESET     -1
#define PIN_CAM_XCLK      0
#define PIN_CAM_SIOD      26
#define PIN_CAM_SIOC      27
#define PIN_CAM_D7        35
#define PIN_CAM_D6        34
#define PIN_CAM_D5        39
#define PIN_CAM_D4        36
#define PIN_CAM_D3        21
#define PIN_CAM_D2        19
#define PIN_CAM_D1        18
#define PIN_CAM_D0        5
#define PIN_CAM_VSYNC     25
#define PIN_CAM_HREF      23
#define PIN_CAM_PCLK      22

// ================= 3. CẤU HÌNH LƯU NVS (SETTINGS) =================
enum PadAction : uint8_t {
  ACT_NONE  = 0,
  ACT_PUMP  = 1,
  ACT_LIGHT = 2,
  ACT_LASER = 3,
  ACT_AUTO  = 4,
  ACT_ESTOP = 5,
  ACT_HOME  = 6,
  ACT_SNAP  = 7
};

struct RobotSettings {
  // 1. Tốc độ & di chuyển
  int maxSpeedPct  = 100;   // 25..100 %
  int servoSpeed   = 24;    // 10..40 (nhỏ hơn = xoay nhanh hơn)
  int deadzone     = 10;    // 0..30
  int steerTrim    = 0;     // -30..30 (bù lệch lái)
  int invLeft      = 0;     // 0/1 đảo chiều bánh trái
  int invRight     = 0;     // 0/1 đảo chiều bánh phải

  // 2. Cảnh báo & rung tay cầm
  int alertObs     = 1;     // Cảnh báo & tự phanh vật cản
  int obsStopCm    = 20;    // 5..60 cm
  int alertTemp    = 1;     // Cảnh báo nhiệt độ IR
  int tempAlertC   = 80;    // 35..150 °C
  int alertTilt    = 1;     // Cảnh báo góc nghiêng MPU6050
  int tiltAlertDeg = 35;    // 15..75 °
  int alertGas     = 1;     // Cảnh báo khí gas / khói
  int gasAlertPpm  = 500;   // 150..1500 ppm
  int alertWater   = 1;     // Cảnh báo sắp cạn nước
  int rumbleEn     = 1;     // 1 = bật rung tay cầm PS4, 0 = tắt rung

  // 3. Cấu hình 2 Servo (Pan & Tilt)
  int panInvert    = 0;
  int panMin       = 15;
  int panMax       = 165;
  int panHome      = 90;

  int tiltInvert   = 0;
  int tiltMin      = 45;
  int tiltMax      = 135;
  int tiltHome     = 90;

  // 4. Ánh xạ 6 nút trên tay cầm PS4 (X, Vuông, Tam giác, Tròn, R3, Share)
  int btnMap[6]    = { ACT_PUMP, ACT_LASER, ACT_AUTO, ACT_ESTOP, ACT_HOME, ACT_SNAP };

  // 5. Cấu hình Camera
  int camRotate    = 0;     // 0, 90, 180, 270 (xoay khung hình)
  int camHMirror   = 0;     // 0/1 lật ngang OV2640
  int camVFlip     = 0;     // 0/1 lật dọc OV2640
  int camQuality   = 14;    // 10 (nét) .. 40 (mượt)
  int camBright    = 0;     // -2 .. +2
};

// ================= 4. DỮ LIỆU TELEMETRY & THẺ NHỚ =================
// Quy ước bitmask 4 hướng cảm biến lửa (0..15):
// bit 0 (1) = TRƯỚC | bit 1 (2) = SAU | bit 2 (4) = TRÁI | bit 3 (8) = PHẢI
struct RobotState {
  float ambTempC    = 30.0f;
  float irTempC     = 32.0f;
  int   gasPpm      = 0;
  int   frontCm     = 100;
  int   rearCm      = 100;
  float pitchDeg    = 0.0f;
  float rollDeg     = 0.0f;
  bool  pumpOn      = false;
  uint8_t flameMask = 0;
  int   waterPct    = 100;
  float batteryV    = 7.90f;
  int   panDeg      = 90;
  int   tiltDeg     = 90;
  bool  laserOn     = false;
  bool  autoMode    = false;
  bool  flashOn     = false;
  bool  flipped     = false;
  bool  estopOn     = false;

  // Trạng thái thẻ nhớ MicroSD
  bool  sdReady     = false;
  bool  sdLogging   = false;
  uint32_t sdRows   = 0;
  uint32_t sdPhotos = 0;
  uint32_t sdFreeMB = 0;

  // Theo dõi đồng bộ UART với ESP32 chính
  unsigned long lastUartMs = 0;
  bool  mainOnline  = false;
};

RobotSettings  cfg;
RobotState     st;
httpd_handle_t uiServer  = nullptr;
httpd_handle_t vidServer = nullptr;

SemaphoreHandle_t sdMutex = nullptr;
volatile bool reqAutoSnap = false;
volatile int  activeStreams = 0;

// ================= 5. LƯU / TẢI / ĐỒNG BỘ SETTINGS =================
void sanitizeSettings() {
  cfg.maxSpeedPct  = constrain(cfg.maxSpeedPct, 25, 100);
  cfg.servoSpeed   = constrain(cfg.servoSpeed, 10, 40);
  cfg.deadzone     = constrain(cfg.deadzone, 0, 30);
  cfg.steerTrim    = constrain(cfg.steerTrim, -30, 30);
  cfg.obsStopCm    = constrain(cfg.obsStopCm, 5, 60);
  cfg.tempAlertC   = constrain(cfg.tempAlertC, 35, 150);
  cfg.tiltAlertDeg = constrain(cfg.tiltAlertDeg, 15, 75);
  cfg.gasAlertPpm  = constrain(cfg.gasAlertPpm, 150, 1500);

  cfg.panMin  = constrain(cfg.panMin, 0, 170);
  cfg.panMax  = constrain(cfg.panMax, cfg.panMin + 10, 180);
  cfg.panHome = constrain(cfg.panHome, cfg.panMin, cfg.panMax);

  cfg.tiltMin  = constrain(cfg.tiltMin, 0, 170);
  cfg.tiltMax  = constrain(cfg.tiltMax, cfg.tiltMin + 10, 180);
  cfg.tiltHome = constrain(cfg.tiltHome, cfg.tiltMin, cfg.tiltMax);

  for (int i = 0; i < 6; i++) cfg.btnMap[i] = constrain(cfg.btnMap[i], 0, 7);

  if (cfg.camRotate != 0 && cfg.camRotate != 90 && cfg.camRotate != 180 && cfg.camRotate != 270) {
    cfg.camRotate = 0;
  }
  cfg.camQuality = constrain(cfg.camQuality, 10, 40);
  cfg.camBright  = constrain(cfg.camBright, -2, 2);
}

void applyCameraSettings() {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  s->set_hmirror(s, cfg.camHMirror ? 1 : 0);
  s->set_vflip(s, cfg.camVFlip ? 1 : 0);
  s->set_quality(s, cfg.camQuality);
  s->set_brightness(s, cfg.camBright);
  st.flipped = (cfg.camVFlip != 0 && cfg.camHMirror != 0);
}

void loadSettings() {
  Preferences p;
  if (!p.begin("firebot", true)) return;
  cfg.maxSpeedPct  = p.getInt("spd",   cfg.maxSpeedPct);
  cfg.servoSpeed   = p.getInt("sspd",  cfg.servoSpeed);
  cfg.deadzone     = p.getInt("dz",    cfg.deadzone);
  cfg.steerTrim    = p.getInt("trim",  cfg.steerTrim);
  cfg.invLeft      = p.getInt("invL",  cfg.invLeft);
  cfg.invRight     = p.getInt("invR",  cfg.invRight);

  cfg.alertObs     = p.getInt("alObs", cfg.alertObs);
  cfg.obsStopCm    = p.getInt("obsCm", cfg.obsStopCm);
  cfg.alertTemp    = p.getInt("alTmp", cfg.alertTemp);
  cfg.tempAlertC   = p.getInt("tmpC",  cfg.tempAlertC);
  cfg.alertTilt    = p.getInt("alTlt", cfg.alertTilt);
  cfg.tiltAlertDeg = p.getInt("tltD",  cfg.tiltAlertDeg);
  cfg.alertGas     = p.getInt("alGas", cfg.alertGas);
  cfg.gasAlertPpm  = p.getInt("gasP",  cfg.gasAlertPpm);
  cfg.alertWater   = p.getInt("alWat", cfg.alertWater);
  cfg.rumbleEn     = p.getInt("rmb",   cfg.rumbleEn);

  cfg.panInvert    = p.getInt("pInv",  cfg.panInvert);
  cfg.panMin       = p.getInt("pMin",  cfg.panMin);
  cfg.panMax       = p.getInt("pMax",  cfg.panMax);
  cfg.panHome      = p.getInt("pHom",  cfg.panHome);

  cfg.tiltInvert   = p.getInt("tInv",  cfg.tiltInvert);
  cfg.tiltMin      = p.getInt("tMin",  cfg.tiltMin);
  cfg.tiltMax      = p.getInt("tMax",  cfg.tiltMax);
  cfg.tiltHome     = p.getInt("tHom",  cfg.tiltHome);

  for (int i = 0; i < 6; i++) {
    char k[8];
    snprintf(k, sizeof(k), "btn%d", i);
    cfg.btnMap[i] = p.getInt(k, cfg.btnMap[i]);
  }

  cfg.camRotate    = p.getInt("cRot",  cfg.camRotate);
  cfg.camHMirror   = p.getInt("cHm",   cfg.camHMirror);
  cfg.camVFlip     = p.getInt("cVf",   cfg.camVFlip);
  cfg.camQuality   = p.getInt("cQ",    cfg.camQuality);
  cfg.camBright    = p.getInt("cBr",   cfg.camBright);
  p.end();
  sanitizeSettings();
}

void saveSettings() {
  sanitizeSettings();
  Preferences p;
  if (!p.begin("firebot", false)) return;
  p.putInt("spd",   cfg.maxSpeedPct);
  p.putInt("sspd",  cfg.servoSpeed);
  p.putInt("dz",    cfg.deadzone);
  p.putInt("trim",  cfg.steerTrim);
  p.putInt("invL",  cfg.invLeft);
  p.putInt("invR",  cfg.invRight);

  p.putInt("alObs", cfg.alertObs);
  p.putInt("obsCm", cfg.obsStopCm);
  p.putInt("alTmp", cfg.alertTemp);
  p.putInt("tmpC",  cfg.tempAlertC);
  p.putInt("alTlt", cfg.alertTilt);
  p.putInt("tltD",  cfg.tiltAlertDeg);
  p.putInt("alGas", cfg.alertGas);
  p.putInt("gasP",  cfg.gasAlertPpm);
  p.putInt("alWat", cfg.alertWater);
  p.putInt("rmb",   cfg.rumbleEn);

  p.putInt("pInv",  cfg.panInvert);
  p.putInt("pMin",  cfg.panMin);
  p.putInt("pMax",  cfg.panMax);
  p.putInt("pHom",  cfg.panHome);

  p.putInt("tInv",  cfg.tiltInvert);
  p.putInt("tMin",  cfg.tiltMin);
  p.putInt("tMax",  cfg.tiltMax);
  p.putInt("tHom",  cfg.tiltHome);

  for (int i = 0; i < 6; i++) {
    char k[8];
    snprintf(k, sizeof(k), "btn%d", i);
    p.putInt(k, cfg.btnMap[i]);
  }

  p.putInt("cRot",  cfg.camRotate);
  p.putInt("cHm",   cfg.camHMirror);
  p.putInt("cVf",   cfg.camVFlip);
  p.putInt("cQ",    cfg.camQuality);
  p.putInt("cBr",   cfg.camBright);
  p.end();
}

void pushSettingsToMain() {
  Serial.printf("CFG1,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                cfg.maxSpeedPct, cfg.servoSpeed, cfg.deadzone, cfg.steerTrim,
                cfg.invLeft, cfg.invRight,
                cfg.alertObs, cfg.obsStopCm, cfg.alertTemp, cfg.tempAlertC,
                cfg.alertTilt, cfg.tiltAlertDeg, cfg.alertGas, cfg.gasAlertPpm,
                cfg.rumbleEn);
  delay(15);
  Serial.printf("CFG2,%d,%d,%d,%d,%d,%d,%d,%d\n",
                cfg.panInvert, cfg.panMin, cfg.panMax, cfg.panHome,
                cfg.tiltInvert, cfg.tiltMin, cfg.tiltMax, cfg.tiltHome);
  delay(15);
  Serial.printf("CFG3,%d,%d,%d,%d,%d,%d\n",
                cfg.btnMap[0], cfg.btnMap[1], cfg.btnMap[2],
                cfg.btnMap[3], cfg.btnMap[4], cfg.btnMap[5]);
}

// ================= 6. QUẢN LÝ THẺ NHỚ MICROSD (1-BIT MODE) =================
void updateSdFreeSpace() {
  if (!st.sdReady) return;
  uint64_t total = SD_MMC.totalBytes();
  uint64_t used  = SD_MMC.usedBytes();
  st.sdFreeMB = (total > used) ? (uint32_t)((total - used) / (1024ULL * 1024ULL)) : 0;
}

bool initMicroSD() {
  sdMutex = xSemaphoreCreateMutex();
  if (!SD_MMC.begin("/sdcard", true)) {
    return false;
  }
  if (SD_MMC.cardType() == CARD_NONE) {
    return false;
  }

  st.sdReady = true;
  updateSdFreeSpace();

  if (!SD_MMC.exists(SD_LOG_PATH)) {
    File f = SD_MMC.open(SD_LOG_PATH, FILE_WRITE);
    if (f) {
      f.println("Uptime_s,NhietXe_C,NhietTamIR_C,KhiGas_PPM,SieuAmTruoc_cm,SieuAmSau_cm,Pitch_deg,Roll_deg,Bom,Lua_Truoc,Lua_Sau,Lua_Trai,Lua_Phai,MucNuoc_pct,Pin_V");
      f.close();
    }
  }

  st.sdLogging = true;
  return true;
}

void appendTelemetryToSD() {
  if (!st.sdReady || !st.sdLogging || !sdMutex) return;
  if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(50)) != pdTRUE) return;

  File f = SD_MMC.open(SD_LOG_PATH, FILE_APPEND);
  if (f) {
    f.printf("%lu,%.1f,%.1f,%d,%d,%d,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%.2f\n",
             millis() / 1000UL,
             st.ambTempC, st.irTempC, st.gasPpm,
             st.frontCm, st.rearCm, st.pitchDeg, st.rollDeg,
             st.pumpOn ? 1 : 0,
             (st.flameMask & 1) ? 1 : 0,
             (st.flameMask & 2) ? 1 : 0,
             (st.flameMask & 4) ? 1 : 0,
             (st.flameMask & 8) ? 1 : 0,
             st.waterPct, st.batteryV);
    f.close();
    st.sdRows++;
    if (st.sdRows % 30 == 0) updateSdFreeSpace();
  }
  xSemaphoreGive(sdMutex);
}

bool saveJpegToSD(const uint8_t* buf, size_t len, const char* prefix) {
  if (!st.sdReady || !sdMutex || !buf || len == 0) return false;
  if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(150)) != pdTRUE) return false;

  char path[40];
  snprintf(path, sizeof(path), "/%s_%lu.jpg", prefix, millis() / 1000UL);
  File f = SD_MMC.open(path, FILE_WRITE);
  bool ok = false;
  if (f) {
    ok = (f.write(buf, len) == len);
    f.close();
    if (ok) {
      st.sdPhotos++;
      updateSdFreeSpace();
    }
  }
  xSemaphoreGive(sdMutex);
  return ok;
}

// ================= 7. GIAO DIỆN 3D HUD GỐC (GIỮ NGUYÊN 100% + NÚT CÀI ĐẶT) =================
static const char HUD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>FireBot Pro 3D HUD</title>
<style>
  :root {
    --bg: #060a12;
    --panel: #101726;
    --line: #23314a;
    --txt: #f1f5f9;
    --sub: #94a3b8;
    --ok: #22c55e;
    --warn: #f59e0b;
    --danger: #ef4444;
    --blue: #38bdf8;
    --purple: #a855f7;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; font-family: system-ui, -apple-system, sans-serif; user-select: none; }
  html, body { width: 100%; height: 100dvh; background: var(--bg); color: var(--txt); overflow: hidden; }

  .app { display: flex; flex-direction: column; height: 100dvh; padding: 5px; gap: 5px; }

  /* Thanh trên cùng */
  .topbar {
    display: flex; align-items: center; justify-content: space-between;
    background: var(--panel); border: 1px solid var(--line);
    border-radius: 8px; padding: 4px 8px; gap: 6px; flex-shrink: 0;
  }
  .brand { font-weight: 800; font-size: 11px; color: #fb923c; letter-spacing: 0.7px; white-space: nowrap; }
  .banner {
    flex: 1; text-align: center; font-size: 11px; font-weight: 700;
    padding: 3px 8px; border-radius: 6px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis;
    background: rgba(34,197,94,0.13); color: var(--ok); border: 1px solid rgba(34,197,94,0.32);
  }
  .banner.alert {
    background: rgba(239,68,68,0.24); color: #fecaca; border-color: var(--danger);
    animation: blink 0.65s infinite;
  }
  @keyframes blink { 50% { opacity: 0.35; } }
  @keyframes fireFlicker {
    0%, 100% { opacity: 0.95; }
    50%      { opacity: 0.45; }
  }
  .pills { display: flex; gap: 4px; align-items: center; flex-shrink: 0; }
  .pill {
    font-size: 9.5px; font-weight: 700; padding: 2px 6px; border-radius: 999px;
    background: #0a101d; border: 1px solid var(--line); color: var(--txt); white-space: nowrap;
  }
  .icon-btn {
    border: 1px solid var(--line); background: #0a101d; color: var(--sub);
    border-radius: 6px; padding: 2px 6px; font-size: 9.5px; font-weight: 700; cursor: pointer;
    text-decoration: none; display: inline-flex; align-items: center;
  }
  .icon-btn.on { background: var(--warn); color: #060a12; border-color: var(--warn); }
  .icon-btn.cfg { color: #fb923c; border-color: rgba(251,146,60,0.45); }

  /* Bố cục 2 cột vừa khít 1 màn hình */
  .main { flex: 1; min-height: 0; display: grid; grid-template-columns: 1.18fr 1fr; gap: 5px; }

  /* ===== CỘT TRÁI: CAMERA + RADAR + CẢNH BÁO LỬA 4 HƯỚNG + TOOLBAR ===== */
  .cam-col { display: flex; flex-direction: column; gap: 5px; min-height: 0; }
  .cam-wrap {
    position: relative; flex: 1; min-height: 0;
    background: #000; border: 1.5px solid var(--line); border-radius: 10px; overflow: hidden;
  }
  .cam-wrap img { width: 100%; height: 100%; object-fit: cover; display: block; transition: transform 0.2s ease; }

  .hud-svg { position: absolute; inset: 0; width: 100%; height: 100%; pointer-events: none; }
  .radar-grp { opacity: 0; transition: opacity 0.25s ease; }
  .arc-glow  { transition: fill 0.25s ease; }
  .arc-pulse { animation: blink 0.55s infinite; }

  .flame-dir { opacity: 0; transition: opacity 0.2s ease; }
  .flame-dir.active { opacity: 1; animation: fireFlicker 0.65s infinite; }

  .dist-txt {
    font-size: 9px; font-weight: 300; letter-spacing: 0.4px;
    fill: rgba(248,250,252,0.88);
    filter: drop-shadow(0 1px 2px rgba(0,0,0,0.9));
  }
  .ir-hud-txt {
    font-size: 9.5px; font-weight: 400; letter-spacing: 0.3px;
    fill: rgba(226,232,240,0.88);
    filter: drop-shadow(0 1px 2px rgba(0,0,0,0.95));
  }

  .hud-tag {
    position: absolute; font-size: 9px; font-weight: 700;
    padding: 2px 6px; border-radius: 5px; background: rgba(6,10,18,0.68);
    border: 1px solid rgba(255,255,255,0.13); color: var(--txt);
  }
  .tag-tl { top: 7px; left: 7px; display: flex; align-items: center; gap: 4px; color: #f87171; }
  .tag-tr { top: 7px; right: 7px; display: flex; gap: 4px; background: none; border: none; padding: 0; }
  .tag-bl { bottom: 7px; left: 7px; color: var(--blue); display: flex; align-items: center; gap: 4px; }
  .mode-chip {
    font-size: 9px; font-weight: 800; padding: 2px 6px; border-radius: 4px;
    background: rgba(6,10,18,0.72); border: 1px solid rgba(255,255,255,0.16);
  }
  .dot { width: 6px; height: 6px; border-radius: 50%; background: #ef4444; }
  .dot-sd { width: 6px; height: 6px; border-radius: 50%; background: #38bdf8; animation: blink 1s infinite; }

  /* Thanh 8 nút điều khiển tác chiến */
  .toolbar { display: grid; grid-template-columns: repeat(8, 1fr); gap: 4px; flex-shrink: 0; }
  .btn {
    padding: 6px 2px; border-radius: 7px; border: 1px solid var(--line);
    background: var(--panel); color: var(--txt); font-size: 9.5px; font-weight: 700; cursor: pointer;
    white-space: nowrap; overflow: hidden; text-overflow: ellipsis;
  }
  .btn:active { transform: scale(0.95); }
  .btn.on       { background: var(--warn); color: #060a12; border-color: var(--warn); }
  .btn.laser    { background: rgba(239,68,68,0.16); color: #fca5a5; border-color: rgba(239,68,68,0.45); }
  .btn.laser.on { background: #ef4444; color: #fff; border-color: #ef4444; }
  .btn.auto.on  { background: var(--purple); color: #fff; border-color: var(--purple); }
  .btn.pump.on  { background: var(--blue); color: #060a12; border-color: var(--blue); }
  .btn.sdrec    { background: #0284c7; color: #fff; border-color: #38bdf8; }
  .btn.estop    { background: rgba(239,68,68,0.2); border-color: var(--danger); color: #fca5a5; }
  .btn.estop.active { background: var(--danger); color: #fff; animation: blink 0.6s infinite; }

  /* ===== CỘT PHẢI: 2 KHUNG 3D CÂN XỨNG + CẢM BIẾN ===== */
  .right-col { display: flex; flex-direction: column; gap: 5px; min-height: 0; }

  .models-row { flex: 1.45; min-height: 0; display: grid; grid-template-columns: 1.05fr 0.95fr; gap: 5px; }

  .card3d {
    background: radial-gradient(circle at 50% 56%, #16233a 0%, #0a101d 100%);
    border: 1px solid var(--line); border-radius: 10px;
    position: relative; overflow: hidden;
    display: flex; flex-direction: column; justify-content: space-between; padding: 5px 7px;
  }
  .card3d.tilt-danger { border-color: var(--danger); box-shadow: inset 0 0 18px rgba(239,68,68,0.38); }
  .c3d-head { display: flex; justify-content: space-between; align-items: center; z-index: 2; gap: 4px; }
  .c3d-title { font-size: 9px; font-weight: 800; color: var(--sub); text-transform: uppercase; letter-spacing: 0.3px; }
  .c3d-badge { font-size: 8.5px; font-weight: 800; padding: 2px 5px; border-radius: 4px; background: rgba(34,197,94,0.18); color: var(--ok); white-space: nowrap; }
  .c3d-badge.warn  { background: rgba(245,158,11,0.22); color: var(--warn); }
  .c3d-badge.crit  { background: rgba(239,68,68,0.28); color: #fecaca; animation: blink 0.6s infinite; }
  .c3d-badge.spray { background: rgba(56,189,248,0.25); color: #7dd3fc; }

  .canvas-wrap { flex: 1; min-height: 85px; position: relative; width: 100%; }
  .canvas-wrap canvas { position: absolute; inset: 0; width: 100%; height: 100%; display: block; }

  .c3d-foot {
    display: flex; justify-content: space-between; font-size: 9.5px; font-weight: 700; z-index: 2;
  }
  .c3d-foot span { color: var(--sub); }
  .c3d-foot b { color: var(--txt); }

  /* Hàng cảm biến chính */
  .sensor-row { flex: 0.85; min-height: 0; display: grid; grid-template-columns: 1.15fr 1.1fr 0.85fr; gap: 5px; }
  .scard {
    background: var(--panel); border: 1px solid var(--line); border-radius: 9px;
    padding: 5px 7px; display: flex; flex-direction: column; justify-content: space-between; min-height: 0;
  }
  .s-top { display: flex; justify-content: space-between; align-items: baseline; gap: 4px; }
  .s-name { font-size: 8.5px; color: var(--sub); font-weight: 800; text-transform: uppercase; }
  .s-sub  { font-size: 9px; color: var(--sub); font-weight: 700; }
  .s-big  { font-size: 16px; font-weight: 800; line-height: 1.05; }
  .s-unit { font-size: 9px; color: var(--sub); font-weight: 600; }
  .spark-svg { width: 100%; height: 24px; display: block; margin-top: 2px; }

  .tank-ui { flex: 1; display: flex; align-items: center; gap: 6px; margin-top: 3px; min-height: 0; }
  .tank-shell {
    width: 24px; height: 100%; min-height: 36px; border: 1.5px solid #475569;
    border-radius: 4px; background: #070b14; position: relative; overflow: hidden; flex-shrink: 0;
  }
  .tank-fill {
    position: absolute; bottom: 0; left: 0; right: 0; height: 80%;
    background: linear-gradient(180deg, #38bdf8 0%, #0284c7 100%);
    transition: height 0.35s, background 0.35s;
  }
  .tank-fill.low { background: linear-gradient(180deg, #f87171 0%, #dc2626 100%); }
  .tank-info { display: flex; flex-direction: column; justify-content: center; }

  /* Dải trạng thái cuối cột phải */
  .strip { display: grid; grid-template-columns: repeat(4, 1fr); gap: 4px; flex-shrink: 0; }
  .mini {
    background: var(--panel); border: 1px solid var(--line); border-radius: 7px;
    padding: 4px 3px; text-align: center;
  }
  .m-lbl { font-size: 7.5px; color: var(--sub); font-weight: 700; text-transform: uppercase; }
  .m-val { font-size: 10px; font-weight: 800; margin-top: 1px; white-space: nowrap; }
  .c-blue { color: var(--blue); }
  .c-ok   { color: var(--ok); }
  .c-warn { color: var(--warn); }
  .c-red  { color: var(--danger); }
  .c-purp { color: #c084fc; }
  .c-sub  { color: var(--sub); }

  @media (orientation: portrait) and (max-width: 760px) {
    html, body { overflow-y: auto; height: auto; }
    .app { height: auto; min-height: 100dvh; }
    .main { grid-template-columns: 1fr; }
    .cam-wrap { aspect-ratio: 4 / 3; }
    .card3d { min-height: 175px; }
    .toolbar { grid-template-columns: repeat(4, 1fr); }
  }
</style>
</head>
<body>
<div class="app">
  <!-- Thanh trạng thái trên cùng -->
  <div class="topbar">
    <div class="brand">FIREBOT PRO</div>
    <div class="banner" id="alertBanner">HỆ THỐNG AN TOÀN - SẴN SÀNG TÁC CHIẾN</div>
    <div class="pills">
      <span class="pill" id="pingPill">--ms</span>
      <span class="pill" id="rssiPill">WiFi</span>
      <span class="pill" id="battPill">PIN --V</span>
      <button class="icon-btn" id="btnFlip" onclick="sendCmd('flip', !flipOn)">XOAY</button>
      <button class="icon-btn" id="btnBeep" onclick="toggleAudio()">CÒI</button>
      <button class="icon-btn" onclick="toggleFull()">FULL</button>
      <a class="icon-btn cfg" href="/settings">CÀI ĐẶT</a>
    </div>
  </div>

  <div class="main">
    <!-- TRÁI: CAMERA + SIÊU ÂM MỜ + CẢNH BÁO LỬA 4 HƯỚNG TRỰC QUAN -->
    <div class="cam-col">
      <div class="cam-wrap">
        <img id="camImg" alt="ESP32-CAM Live">

        <svg class="hud-svg" viewBox="0 0 400 300" preserveAspectRatio="none">
          <defs>
            <filter id="softHalo" x="-25%" y="-60%" width="150%" height="220%">
              <feGaussianBlur stdDeviation="3.2"/>
            </filter>
            <linearGradient id="fireTop" x1="0" y1="0" x2="0" y2="1">
              <stop offset="0%" stop-color="#ef4444" stop-opacity="0.92"/>
              <stop offset="40%" stop-color="#f97316" stop-opacity="0.45"/>
              <stop offset="100%" stop-color="#ef4444" stop-opacity="0"/>
            </linearGradient>
            <linearGradient id="fireBot" x1="0" y1="1" x2="0" y2="0">
              <stop offset="0%" stop-color="#ef4444" stop-opacity="0.92"/>
              <stop offset="40%" stop-color="#f97316" stop-opacity="0.45"/>
              <stop offset="100%" stop-color="#ef4444" stop-opacity="0"/>
            </linearGradient>
            <linearGradient id="fireLeft" x1="0" y1="0" x2="1" y2="0">
              <stop offset="0%" stop-color="#ef4444" stop-opacity="0.92"/>
              <stop offset="40%" stop-color="#f97316" stop-opacity="0.45"/>
              <stop offset="100%" stop-color="#ef4444" stop-opacity="0"/>
            </linearGradient>
            <linearGradient id="fireRight" x1="1" y1="0" x2="0" y2="0">
              <stop offset="0%" stop-color="#ef4444" stop-opacity="0.92"/>
              <stop offset="40%" stop-color="#f97316" stop-opacity="0.45"/>
              <stop offset="100%" stop-color="#ef4444" stop-opacity="0"/>
            </linearGradient>
          </defs>

          <rect id="flFront" class="flame-dir" x="0" y="0" width="400" height="13" fill="url(#fireTop)"/>
          <rect id="flRear"  class="flame-dir" x="0" y="287" width="400" height="13" fill="url(#fireBot)"/>
          <rect id="flLeft"  class="flame-dir" x="0" y="0" width="15" height="300" fill="url(#fireLeft)"/>
          <rect id="flRight" class="flame-dir" x="385" y="0" width="15" height="300" fill="url(#fireRight)"/>

          <g id="fGrp" class="radar-grp">
            <path id="fGlow" class="arc-glow" filter="url(#softHalo)" stroke="none"
                  d="M 105 32 Q 200 12 295 32 Q 200 20 105 32 Z" fill="rgba(34,197,94,0.45)"/>
            <text x="200" y="36" text-anchor="middle" class="dist-txt" id="txtFront">0 cm</text>
          </g>
          <g id="rGrp" class="radar-grp">
            <path id="rGlow" class="arc-glow" filter="url(#softHalo)" stroke="none"
                  d="M 105 268 Q 200 288 295 268 Q 200 280 105 268 Z" fill="rgba(34,197,94,0.45)"/>
            <text x="200" y="270" text-anchor="middle" class="dist-txt" id="txtRear">0 cm</text>
          </g>

          <line x1="188" y1="150" x2="212" y2="150" stroke="rgba(239,68,68,0.85)" stroke-width="1.5" stroke-linecap="round"/>
          <line x1="200" y1="138" x2="200" y2="162" stroke="rgba(239,68,68,0.85)" stroke-width="1.5" stroke-linecap="round"/>
          <circle id="laserDot" cx="200" cy="150" r="2.6" fill="#ff2a2a" opacity="0"/>
          <text x="215" y="162" class="ir-hud-txt" id="hudIrTemp">--°C</text>
        </svg>

        <div class="hud-tag tag-tl"><span class="dot"></span>LIVE</div>
        <div class="hud-tag tag-tr">
          <span class="mode-chip" id="chipAuto" style="display:none; color:#c084fc; border-color:#a855f7;">AUTO</span>
          <span class="mode-chip" id="chipLaser" style="display:none; color:#fca5a5; border-color:#ef4444;">LASER</span>
        </div>
        <div class="hud-tag tag-bl" id="sdRecTag" style="display:none;"><span class="dot-sd"></span><span id="sdRecTxt">SD REC</span></div>
      </div>

      <!-- 8 nút điều khiển & lưu trữ thẻ nhớ -->
      <div class="toolbar">
        <button class="btn" id="btnFlash" onclick="sendCmd('flash', !flashOn)">Đèn</button>
        <button class="btn laser" id="btnLaser" onclick="sendCmd('laser', !laserOn)">Laser</button>
        <button class="btn auto" id="btnAuto" onclick="sendCmd('auto', !autoMode)">AUTO</button>
        <button class="btn pump" id="btnPump" onclick="sendCmd('pump', !pumpActive)">Bơm</button>
        <button class="btn" onclick="takeSnapshot()">Chụp</button>
        <button class="btn" id="btnSdLog" onclick="sendCmd('sdlog', !sdLogOn)">Ghi SD</button>
        <button class="btn" onclick="downloadSdCsv()">Tải Log</button>
        <button class="btn estop" id="btnEstop" onclick="sendCmd('estop', !estopOn)">E-STOP</button>
      </div>
    </div>

    <!-- PHẢI: 2 KHUNG 3D CÂN XỨNG + CẢM BIẾN + TRẠNG THÁI SD -->
    <div class="right-col">
      <div class="models-row">
        <div class="card3d" id="mpuCard">
          <div class="c3d-head">
            <div class="c3d-title">Robot 3D (Góc Sau)</div>
            <div class="c3d-badge" id="tiltBadge">CÂN BẰNG</div>
          </div>
          <div class="canvas-wrap"><canvas id="robotCanvas"></canvas></div>
          <div class="c3d-foot">
            <div><span>Dốc: </span><b id="vPitch">0.0°</b></div>
            <div><span>Nghiêng: </span><b id="vRoll">0.0°</b></div>
          </div>
        </div>

        <div class="card3d">
          <div class="c3d-head">
            <div class="c3d-title">Cận Cảnh Vòi Phun</div>
            <div class="c3d-badge" id="turretBadge">SẴN SÀNG</div>
          </div>
          <div class="canvas-wrap"><canvas id="turretCanvas"></canvas></div>
          <div class="c3d-foot" style="justify-content:center; color:#94a3b8; font-size:9px;">
            <span>&larr; TRÁI &nbsp;|&nbsp; HƯỚNG PHUN &nbsp;|&nbsp; PHẢI &rarr;</span>
          </div>
        </div>
      </div>

      <div class="sensor-row">
        <div class="scard">
          <div class="s-top">
            <span class="s-name">Nhiệt Tâm (IR)</span>
            <span class="s-sub" id="vAmbTemp">Xe: --°</span>
          </div>
          <div><span class="s-big" id="vIrTemp">--</span> <span class="s-unit">°C</span></div>
          <svg class="spark-svg" viewBox="0 0 100 24" preserveAspectRatio="none">
            <polyline id="spTemp" fill="none" stroke="#f59e0b" stroke-width="1.8" points=""/>
          </svg>
        </div>

        <div class="scard">
          <div class="s-top">
            <span class="s-name">Khí Gas / Khói</span>
            <span class="s-sub" id="vGasLvl">Ổn định</span>
          </div>
          <div><span class="s-big" id="vGas">--</span> <span class="s-unit">PPM</span></div>
          <svg class="spark-svg" viewBox="0 0 100 24" preserveAspectRatio="none">
            <polyline id="spGas" fill="none" stroke="#38bdf8" stroke-width="1.8" points=""/>
          </svg>
        </div>

        <div class="scard">
          <div class="s-top"><span class="s-name">Bình Nước</span></div>
          <div class="tank-ui">
            <div class="tank-shell"><div class="tank-fill" id="tankFill"></div></div>
            <div class="tank-info">
              <div class="s-big" id="vWater" style="font-size:15px;">--%</div>
              <div class="s-sub" id="vWaterState" style="margin-top:2px;">Đủ nước</div>
            </div>
          </div>
        </div>
      </div>

      <div class="strip">
        <div class="mini">
          <div class="m-lbl">Bơm Nước</div>
          <div class="m-val c-sub" id="vPump">TẮT</div>
        </div>
        <div class="mini">
          <div class="m-lbl">Thẻ Nhớ SD</div>
          <div class="m-val c-sub" id="vSdStat">KHÔNG SD</div>
        </div>
        <div class="mini">
          <div class="m-lbl">Chế Độ</div>
          <div class="m-val c-sub" id="vMode">THỦ CÔNG</div>
        </div>
        <div class="mini">
          <div class="m-lbl">Kết Nối</div>
          <div class="m-val c-warn" id="connPill">ĐANG NỐI</div>
        </div>
      </div>
    </div>
  </div>
</div>

<script>
  const camImg = document.getElementById('camImg');
  camImg.src = `http://${window.location.hostname}:81/stream`;

  let uCfg = { alObs:1, obsCm:20, alTmp:1, tmpC:80, alTlt:1, tltD:35, alGas:1, gasP:500, alWat:1, cRot:0 };

  async function loadUserCfg() {
    try {
      const r = await fetch('/api/settings');
      const d = await r.json();
      uCfg = { ...uCfg, ...d };
      const rot = uCfg.cRot || 0;
      camImg.style.transform = `rotate(${rot}deg)`;
      camImg.style.objectFit = (rot === 90 || rot === 270) ? 'contain' : 'cover';
    } catch (e) {}
  }

  const OBSTACLE_SHOW_CM = 60;
  let flashOn = false, flipOn = false, laserOn = false, autoMode = false, estopOn = false;
  let sdReady = false, sdLogOn = false, audioOn = false, audioCtx = null;

  let tPitch = 0, tRoll = 0, cPitch = 0, cRoll = 0;
  let tPan = 90, tTilt = 90, cPan = 90, cTilt = 90;
  let pumpActive = false, waterLevel = 85;
  const histTemp = [], histGas = [];

  function pushSpark(arr, val, minV, maxV, polyId, color) {
    arr.push(val);
    if (arr.length > 30) arr.shift();
    const pts = arr.map((v, i) => {
      const x = (i / Math.max(1, arr.length - 1)) * 100;
      const norm = Math.max(0, Math.min(1, (v - minV) / (maxV - minV)));
      return `${x.toFixed(1)},${(22 - norm * 20).toFixed(1)}`;
    }).join(' ');
    const el = document.getElementById(polyId);
    el.setAttribute('points', pts);
    el.setAttribute('stroke', color);
  }

  function updateSoftRadar(prefix, cm) {
    const grp  = document.getElementById(prefix + 'Grp');
    const glow = document.getElementById(prefix + 'Glow');
    const txt  = document.getElementById(prefix === 'f' ? 'txtFront' : 'txtRear');
    if (!uCfg.alObs || cm <= 0 || cm > OBSTACLE_SHOW_CM) {
      grp.style.opacity = '0';
      glow.classList.remove('arc-pulse');
      return;
    }
    txt.textContent = `${cm} cm`;
    const stopCm = uCfg.obsCm || 20;
    let color = 'rgba(34,197,94,0.48)', op = 0.72, pulse = false;
    if (cm <= stopCm)       { color = 'rgba(239,68,68,0.86)';  op = 1.0;  pulse = true; }
    else if (cm <= stopCm+15){ color = 'rgba(249,115,22,0.72)'; op = 0.90; }
    else if (cm <= 48)      { color = 'rgba(234,179,8,0.60)';  op = 0.82; }
    grp.style.opacity = op;
    glow.setAttribute('fill', color);
    glow.classList.toggle('arc-pulse', pulse);
  }

  // ================= ENGINE 3D CANVAS CHO ROBOT & VÒI PHUN =================
  const rCanvas = document.getElementById('robotCanvas'), rCtx = rCanvas.getContext('2d');
  const tCanvas = document.getElementById('turretCanvas'), tCtx = tCanvas.getContext('2d');
  const LIGHT = { x: -0.42, y: 0.80, z: -0.42 };

  function makeCam(pitchDeg, yawDeg) {
    const p = pitchDeg * Math.PI / 180, y = yawDeg * Math.PI / 180;
    const cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
    return (pt) => {
      const x1 = pt.x * cy + pt.z * sy, z1 = -pt.x * sy + pt.z * cy;
      return { x: x1, y: pt.y * cp + z1 * sp, z: -pt.y * sp + z1 * cp };
    };
  }
  const camRobot  = makeCam(21, 0);
  const camTurret = makeCam(20, -10);

  function shade(rgb, n) {
    const l = Math.hypot(n.x, n.y, n.z) || 1;
    const f = 0.48 + Math.max(0, (n.x*LIGHT.x + n.y*LIGHT.y + n.z*LIGHT.z) / l) * 0.56;
    return `rgba(${Math.min(255, Math.round(rgb[0]*f))},${Math.min(255, Math.round(rgb[1]*f))},${Math.min(255, Math.round(rgb[2]*f))},${rgb[3] ?? 1})`;
  }

  function addBox(faces, toC, tf, cx, cy, cz, w, h, d, rgb, stroke) {
    const hw = w/2, hh = h/2, hd = d/2;
    const v = [
      tf(cx-hw, cy-hh, cz-hd), tf(cx+hw, cy-hh, cz-hd), tf(cx+hw, cy+hh, cz-hd), tf(cx-hw, cy+hh, cz-hd),
      tf(cx-hw, cy-hh, cz+hd), tf(cx+hw, cy-hh, cz+hd), tf(cx+hw, cy+hh, cz+hd), tf(cx-hw, cy+hh, cz+hd)
    ];
    const qs = [[0,1,2,3],[5,4,7,6],[4,0,3,7],[1,5,6,2],[3,2,6,7],[4,5,1,0]];
    for (const q of qs) {
      const p0=v[q[0]], p1=v[q[1]], p2=v[q[2]], p3=v[q[3]];
      const n = {
        x: (p1.y-p0.y)*(p2.z-p0.z) - (p1.z-p0.z)*(p2.y-p0.y),
        y: (p1.z-p0.z)*(p2.x-p0.x) - (p1.x-p0.x)*(p2.z-p0.z),
        z: (p1.x-p0.x)*(p2.y-p0.y) - (p1.y-p0.y)*(p2.x-p0.x)
      };
      const cp = [toC(p0), toC(p1), toC(p2), toC(p3)];
      faces.push({ pts: cp, depth: (cp[0].z+cp[1].z+cp[2].z+cp[3].z)*0.25, fill: shade(rgb, n), stroke: stroke || null });
    }
  }

  function addCyl(faces, toC, tf, axis, c1, c2, a0, a1, r0, r1, segs, rgb, cap0, cap1) {
    const ring0 = [], ring1 = [];
    for (let i = 0; i < segs; i++) {
      const ang = (i / segs) * Math.PI * 2, ca = Math.cos(ang), sa = Math.sin(ang);
      if (axis === 'z') {
        ring0.push(tf(c1 + ca*r0, c2 + sa*r0, a0));
        ring1.push(tf(c1 + ca*r1, c2 + sa*r1, a1));
      } else {
        ring0.push(tf(a0, c1 + ca*r0, c2 + sa*r0));
        ring1.push(tf(a1, c1 + ca*r1, c2 + sa*r1));
      }
    }
    for (let i = 0; i < segs; i++) {
      const ni = (i + 1) % segs, p0=ring0[i], p1=ring0[ni], p2=ring1[ni], p3=ring1[i];
      const n = {
        x: (p1.y-p0.y)*(p2.z-p0.z) - (p1.z-p0.z)*(p2.y-p0.y),
        y: (p1.z-p0.z)*(p2.x-p0.x) - (p1.x-p0.x)*(p2.z-p0.z),
        z: (p1.x-p0.x)*(p2.y-p0.y) - (p1.y-p0.y)*(p2.x-p0.x)
      };
      const cp = [toC(p0), toC(p1), toC(p2), toC(p3)];
      faces.push({ pts: cp, depth: (cp[0].z+cp[1].z+cp[2].z+cp[3].z)*0.25, fill: shade(rgb, n), stroke: null });
    }
    if (cap0) {
      const cp = ring0.map(toC), n = axis === 'z' ? {x:0,y:0,z:-1} : {x:-1,y:0,z:0};
      faces.push({ pts: cp, depth: cp.reduce((s,p)=>s+p.z,0)/segs, fill: shade(rgb, n), stroke: null });
    }
    if (cap1) {
      const cp = ring1.map(toC), n = axis === 'z' ? {x:0,y:0,z:1} : {x:1,y:0,z:0};
      faces.push({ pts: cp, depth: cp.reduce((s,p)=>s+p.z,0)/segs, fill: shade(rgb, n), stroke: null });
    }
  }

  function drawFaceList(ctx, faces, proj, dpr) {
    faces.sort((a, b) => b.depth - a.depth);
    for (const f of faces) {
      ctx.beginPath();
      const p0 = proj(f.pts[0]); ctx.moveTo(p0.x, p0.y);
      for (let i = 1; i < f.pts.length; i++) { const pi = proj(f.pts[i]); ctx.lineTo(pi.x, pi.y); }
      ctx.closePath(); ctx.fillStyle = f.fill; ctx.fill();
      if (f.stroke) { ctx.strokeStyle = f.stroke; ctx.lineWidth = 0.7 * dpr; ctx.stroke(); }
    }
  }

  function buildNozzleAssembly(faces, toC, tfPan, tfTilt, s) {
    const COL_BLACK = [32,38,48,1], COL_DARK = [52,62,78,1], COL_SERVO = [37,110,235,0.96];
    const COL_HORN = [232,238,245,1], COL_BARREL = [198,210,224,0.94], COL_TIP = [28,32,40,1], COL_BRASS = [238,148,52,1];
    addBox(faces, toC, tfPan, 0, 2*s, 0, 24*s, 3*s, 20*s, COL_DARK);
    addBox(faces, toC, tfPan, -11*s, 10*s, 0, 3*s, 17*s, 16*s, COL_BLACK);
    addBox(faces, toC, tfPan,  11*s, 10*s, 0, 3*s, 17*s, 16*s, COL_BLACK);
    addBox(faces, toC, tfPan,  16*s, 15*s, -1*s, 12*s, 15*s, 20*s, COL_SERVO, 'rgba(147,197,253,0.32)');
    addBox(faces, toC, tfPan,  10*s, 15*s,  0,    3*s,  6*s,  6*s, COL_HORN);
    addBox(faces, toC, tfTilt, 0, 0, -1*s, 18*s, 13*s, 4*s, COL_BLACK);
    addBox(faces, toC, tfTilt, 0, -6.5*s, 0, 18*s, 3*s, 13*s, COL_DARK);
    addBox(faces, toC, tfTilt, 8*s, 0, 0, 3*s, 8*s, 8*s, COL_HORN);
    addCyl(faces, toC, tfTilt, 'z', 0, 2*s, -15*s, -8*s, 2.3*s, 3.1*s, 10, COL_DARK, true, false);
    addCyl(faces, toC, tfTilt, 'z', 0, 2*s, -8*s,  -5*s, 6.0*s, 6.0*s, 10, COL_BARREL, true, true);
    addCyl(faces, toC, tfTilt, 'z', 0, 2*s, -5*s,  15*s, 4.5*s, 4.5*s, 10, COL_BARREL, false, true);
    addCyl(faces, toC, tfTilt, 'z', 0, 2*s, 15*s,  22*s, 5.2*s, 3.9*s, 10, COL_TIP, false, true);
    addCyl(faces, toC, tfTilt, 'z', 0, 2*s, 22*s,  33*s, 3.4*s, 1.8*s, 10, COL_TIP, false, true);
    addCyl(faces, toC, tfTilt, 'z', 0, 2*s, 33*s,  35*s, 2.1*s, 1.4*s,  8, COL_BRASS, false, true);
  }

  function drawJetAndLaser(ctx, toC, tfTilt, proj, s, dpr, nowMs) {
    if (laserOn) {
      const l0 = proj(toC(tfTilt(0, 6*s, 24*s))), l1 = proj(toC(tfTilt(0, 6*s, 86*s)));
      ctx.save(); ctx.beginPath(); ctx.moveTo(l0.x, l0.y); ctx.lineTo(l1.x, l1.y);
      ctx.strokeStyle = 'rgba(239,68,68,0.85)'; ctx.lineWidth = 1.3 * dpr;
      ctx.setLineDash([5*dpr, 3*dpr]); ctx.stroke(); ctx.restore();
    }
    if (pumpActive) {
      const tip0 = proj(toC(tfTilt(0, 2*s, 35*s))), tip1 = proj(toC(tfTilt(0, -2*s, 78*s)));
      const grad = ctx.createLinearGradient(tip0.x, tip0.y, tip1.x, tip1.y);
      grad.addColorStop(0, 'rgba(186,230,253,0.95)');
      grad.addColorStop(0.55, 'rgba(56,189,248,0.75)');
      grad.addColorStop(1, 'rgba(56,189,248,0)');
      ctx.save(); ctx.beginPath(); ctx.moveTo(tip0.x, tip0.y); ctx.lineTo(tip1.x, tip1.y);
      ctx.strokeStyle = grad; ctx.lineWidth = 3.0 * s * dpr; ctx.lineCap = 'round'; ctx.stroke();
      const phase = (nowMs % 420) / 420;
      for (let i = 0; i < 6; i++) {
        const t = (phase + i / 6) % 1;
        const dx = Math.sin(i * 2.3 + nowMs * 0.01) * t * 4.5 * s;
        const dy = (-t * t * 6 + Math.cos(i * 1.9) * t * 2.5) * s;
        const dr = proj(toC(tfTilt(dx, 2*s + dy, (36 + t * 42) * s)));
        ctx.beginPath(); ctx.arc(dr.x, dr.y, (1.1 + t * 1.0) * s * dpr, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(125,211,252,${(1 - t) * 0.9})`; ctx.fill();
      }
      ctx.restore();
    }
  }

  function resizeCanvas(cv) {
    const r = cv.getBoundingClientRect(), dpr = Math.min(window.devicePixelRatio || 1, 2);
    const W = Math.max(10, Math.floor(r.width * dpr)), H = Math.max(10, Math.floor(r.height * dpr));
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    return { W, H, dpr };
  }

  function renderRobot3D(nowMs) {
    const { W, H, dpr } = resizeCanvas(rCanvas);
    const pr = cPitch * Math.PI / 180, rr = cRoll * Math.PI / 180;
    const cP = Math.cos(pr), sP = Math.sin(pr), cR = Math.cos(rr), sR = Math.sin(rr);
    const tfBody = (x, y, z) => {
      const x1 = x*cR + y*sR, y1 = -x*sR + y*cR;
      return { x: x1, y: y1*cP + z*sP, z: -y1*sP + z*cP };
    };
    const panRad = (cPan - 90) * Math.PI / 180, tiltRad = (cTilt - 90) * Math.PI / 180;
    const cPa = Math.cos(panRad), sPa = Math.sin(panRad), cTi = Math.cos(tiltRad), sTi = Math.sin(tiltRad);
    const NS = 0.52;
    const tfNozPan  = (x, y, z) => tfBody(x*cPa + z*sPa, y + 18, -x*sPa + z*cPa + 19);
    const tfNozTilt = (x, y, z) => tfNozPan(x, y*cTi + z*sTi + 15*NS, -y*sTi + z*cTi);

    const faces = [];
    for (const [wx, wy, wz] of [[-29,-10,-23],[29,-10,-23],[-29,-10,23],[29,-10,23]]) {
      const side = wx < 0 ? -1 : 1;
      addCyl(faces, camRobot, tfBody, 'x', wy, wz, wx-5.5, wx+5.5, 13, 13, 12, [26,30,38,1], true, true);
      addCyl(faces, camRobot, tfBody, 'x', wy, wz, wx-5.8, wx+5.8, 8.2, 8.2, 10, [234,179,8,1], true, true);
      addBox(faces, camRobot, tfBody, wx - side*10, wy, wz, 11, 8, 9, [217,155,10,1]);
    }
    addBox(faces, camRobot, tfBody, 0, -9, 0, 46, 3, 76, [24,32,46,0.96], 'rgba(148,163,184,0.35)');
    addBox(faces, camRobot, tfBody, 0, -3, -6, 26, 9, 34, [37,99,235,1]);
    for (const [px, pz] of [[-19,-32],[19,-32],[-19,32],[19,32]]) {
      addBox(faces, camRobot, tfBody, px, 1, pz, 2.8, 18, 2.8, [160,174,192,1]);
    }
    addBox(faces, camRobot, tfBody, 0, 10, 0, 48, 3, 78, [30,41,59,0.97], 'rgba(56,189,248,0.32)');
    addBox(faces, camRobot, tfBody, -17, 7, -39, 8, 4, 2, [239,68,68,1]);
    addBox(faces, camRobot, tfBody,  17, 7, -39, 8, 4, 2, [239,68,68,1]);
    addCyl(faces, camRobot, tfBody, 'z', -5, 4, -40.5, -38.5, 3.2, 3.2, 8, [203,213,225,1], true, false);
    addCyl(faces, camRobot, tfBody, 'z',  5, 4, -40.5, -38.5, 3.2, 3.2, 8, [203,213,225,1], true, false);
    addBox(faces, camRobot, tfBody, 0, 12.5, 1, 24, 2.5, 16, [185,28,28,1]);
    const wH = Math.max(1.5, (waterLevel / 100) * 12);
    addBox(faces, camRobot, tfBody, 0, 12 + wH/2, -22, 26, wH, 18, [56,189,248,0.72]);
    addBox(faces, camRobot, tfBody, 0, 18.5, -22, 28, 14, 20, [186,230,253,0.28], 'rgba(186,230,253,0.55)');
    addBox(faces, camRobot, tfBody, 0, 14.5, 19, 10, 8, 12, [37,110,235,0.96], 'rgba(147,197,253,0.35)');
    buildNozzleAssembly(faces, camRobot, tfNozPan, tfNozTilt, NS);

    rCtx.clearRect(0, 0, W, H);
    const scale = Math.min(W, H) * 1.38, cx = W * 0.50, cy = H * 0.62;
    const proj = (c) => { const k = scale / (165 + c.z); return { x: cx + c.x*k, y: cy - c.y*k }; };

    rCtx.save();
    rCtx.strokeStyle = 'rgba(56,189,248,0.18)'; rCtx.lineWidth = 0.9 * dpr;
    for (let g = -48; g <= 48; g += 24) {
      const a = proj(camRobot({x:g,y:-23,z:-48})), b = proj(camRobot({x:g,y:-23,z:48}));
      rCtx.beginPath(); rCtx.moveTo(a.x,a.y); rCtx.lineTo(b.x,b.y); rCtx.stroke();
      const c = proj(camRobot({x:-48,y:-23,z:g})), d = proj(camRobot({x:48,y:-23,z:g}));
      rCtx.beginPath(); rCtx.moveTo(c.x,c.y); rCtx.lineTo(d.x,d.y); rCtx.stroke();
    }
    rCtx.beginPath(); rCtx.moveTo(8*dpr, cy - 10*dpr); rCtx.lineTo(W - 8*dpr, cy - 10*dpr);
    rCtx.strokeStyle = 'rgba(56,189,248,0.22)'; rCtx.setLineDash([4*dpr, 4*dpr]); rCtx.stroke();
    rCtx.restore();

    drawFaceList(rCtx, faces, proj, dpr);

    const h0 = proj(camRobot(tfBody(-8, 22, -16))), h1 = proj(camRobot(tfBody(-18, 30, 0)));
    const h2 = proj(camRobot(tfNozTilt(-6*NS, 6*NS, -22*NS))), h3 = proj(camRobot(tfNozTilt(0, 2*NS, -15*NS)));
    rCtx.save(); rCtx.beginPath(); rCtx.moveTo(h0.x,h0.y); rCtx.bezierCurveTo(h1.x,h1.y,h2.x,h2.y,h3.x,h3.y);
    rCtx.strokeStyle = pumpActive ? 'rgba(56,189,248,0.85)' : 'rgba(226,232,240,0.6)';
    rCtx.lineWidth = 2.0 * dpr; rCtx.stroke(); rCtx.restore();
    drawJetAndLaser(rCtx, camRobot, tfNozTilt, proj, NS, dpr, nowMs);
  }

  function renderTurret3D(nowMs) {
    const { W, H, dpr } = resizeCanvas(tCanvas);
    const panRad = (cPan - 90) * Math.PI / 180, tiltRad = (cTilt - 90) * Math.PI / 180;
    const cPa = Math.cos(panRad), sPa = Math.sin(panRad), cTi = Math.cos(tiltRad), sTi = Math.sin(tiltRad);
    const tfBase = (x,y,z) => ({x,y,z});
    const tfPan  = (x,y,z) => ({ x: x*cPa + z*sPa, y: y + 10, z: -x*sPa + z*cPa });
    const tfTilt = (x,y,z) => tfPan(x, y*cTi + z*sTi + 15, -y*sTi + z*cTi);

    const faces = [];
    addBox(faces, camTurret, tfBase, 0, -20, 0, 50, 3, 44, [22,30,46,0.95], 'rgba(56,189,248,0.28)');
    addBox(faces, camTurret, tfBase, 0, -14, 0, 22, 10, 18, [32,38,48,1]);
    addBox(faces, camTurret, tfBase, 0,  -3, 0, 14, 22, 24, [37,110,235,0.96], 'rgba(147,197,253,0.35)');
    addBox(faces, camTurret, tfBase, 0,   3, 0, 14, 2.5, 31, [37,110,235,0.96]);
    addBox(faces, camTurret, tfBase, 0,   9, -2, 11, 4, 11, [37,110,235,0.96]);
    buildNozzleAssembly(faces, camTurret, tfPan, tfTilt, 1.0);

    tCtx.clearRect(0, 0, W, H);
    const scale = Math.min(W, H) * 1.18, cx = W * 0.48, cy = H * 0.64;
    const proj = (c) => { const k = scale / (148 + c.z); return { x: cx + c.x*k, y: cy - c.y*k }; };

    tCtx.save(); tCtx.beginPath();
    for (let i = 0; i <= 36; i++) {
      const a = (i / 36) * Math.PI * 2, p = proj(camTurret({x:Math.cos(a)*34, y:-18, z:Math.sin(a)*34}));
      if (i === 0) tCtx.moveTo(p.x,p.y); else tCtx.lineTo(p.x,p.y);
    }
    tCtx.strokeStyle = 'rgba(56,189,248,0.22)'; tCtx.lineWidth = 1*dpr;
    tCtx.setLineDash([3*dpr, 3*dpr]); tCtx.stroke(); tCtx.restore();

    drawFaceList(tCtx, faces, proj, dpr);

    const h0 = proj(camTurret(tfBase(-22,-16,-18))), h1 = proj(camTurret(tfBase(-30,8,-26)));
    const h2 = proj(camTurret(tfTilt(-8,12,-30))),   h3 = proj(camTurret(tfTilt(0,2,-15)));
    tCtx.save(); tCtx.beginPath(); tCtx.moveTo(h0.x,h0.y); tCtx.bezierCurveTo(h1.x,h1.y,h2.x,h2.y,h3.x,h3.y);
    tCtx.strokeStyle = 'rgba(226,232,240,0.52)'; tCtx.lineWidth = 4.2*dpr; tCtx.lineCap = 'round'; tCtx.stroke();
    tCtx.strokeStyle = pumpActive ? 'rgba(56,189,248,0.9)' : 'rgba(248,250,252,0.75)';
    tCtx.lineWidth = 1.6*dpr; tCtx.stroke(); tCtx.restore();
    drawJetAndLaser(tCtx, camTurret, tfTilt, proj, 1.0, dpr, nowMs);
  }

  function animate3D(nowMs) {
    cPitch += (tPitch - cPitch) * 0.22; cRoll += (tRoll - cRoll) * 0.22;
    cPan   += (tPan   - cPan)   * 0.22; cTilt += (tTilt - cTilt) * 0.22;
    renderRobot3D(nowMs);
    renderTurret3D(nowMs);
    requestAnimationFrame(animate3D);
  }
  requestAnimationFrame(animate3D);

  // ================= ĐIỀU KHIỂN & THẺ NHỚ =================
  function playBeep(freq = 920) {
    if (!audioOn) return;
    try {
      if (!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)();
      const osc = audioCtx.createOscillator(), g = audioCtx.createGain();
      osc.type = 'square'; osc.frequency.value = freq; g.gain.value = 0.07;
      osc.connect(g); g.connect(audioCtx.destination);
      osc.start(); setTimeout(() => osc.stop(), 100);
    } catch (e) {}
  }

  async function sendCmd(key, valBool) {
    await fetch(`/cmd?${key}=${valBool ? 1 : 0}`).catch(()=>{});
    if (key === 'flash') flashOn = valBool;
    if (key === 'flip')  flipOn  = valBool;
    if (key === 'laser') laserOn = valBool;
    if (key === 'auto')  autoMode = valBool;
    if (key === 'pump')  pumpActive = valBool;
    if (key === 'sdlog') sdLogOn = valBool;
    if (key === 'estop') estopOn = valBool;
    renderBtns();
  }

  function toggleAudio() {
    audioOn = !audioOn;
    if (audioOn) playBeep(820);
    document.getElementById('btnBeep').classList.toggle('on', audioOn);
  }

  function toggleFull() {
    if (!document.fullscreenElement) document.documentElement.requestFullscreen?.();
    else document.exitFullscreen?.();
  }

  function takeSnapshot() {
    const a = document.createElement('a');
    const ts = new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19);
    a.href = `/capture?t=${Date.now()}`;
    a.download = `firebot_${ts}.jpg`;
    document.body.appendChild(a); a.click(); a.remove();
  }

  function downloadSdCsv() {
    if (!sdReady) { alert('Chưa phát hiện thẻ nhớ MicroSD trên ESP32-CAM!'); return; }
    window.location.href = `/sdlog?t=${Date.now()}`;
  }

  function renderBtns() {
    document.getElementById('btnFlash').classList.toggle('on', flashOn);
    document.getElementById('btnFlip').classList.toggle('on', flipOn);
    document.getElementById('btnLaser').classList.toggle('on', laserOn);
    document.getElementById('btnAuto').classList.toggle('on', autoMode);
    document.getElementById('btnPump').classList.toggle('on', pumpActive);

    const bs = document.getElementById('btnSdLog');
    bs.classList.toggle('sdrec', sdReady && sdLogOn);
    bs.textContent = (sdReady && sdLogOn) ? 'Đang Ghi' : 'Ghi SD';

    const be = document.getElementById('btnEstop');
    be.textContent = estopOn ? 'DỪNG' : 'E-STOP';
    be.classList.toggle('active', estopOn);

    document.getElementById('laserDot').setAttribute('opacity', laserOn ? '0.95' : '0');
    document.getElementById('chipAuto').style.display  = autoMode ? 'inline-block' : 'none';
    document.getElementById('chipLaser').style.display = laserOn  ? 'inline-block' : 'none';
  }

  async function pullData() {
    const t0 = performance.now();
    try {
      const res = await fetch('/api/status');
      const d = await res.json();
      const ping = Math.round(performance.now() - t0);

      document.getElementById('pingPill').textContent = `${ping}ms`;
      document.getElementById('rssiPill').textContent = d.rssi === 0 ? 'AP' : `${d.rssi}dBm`;

      const battPct = Math.max(0, Math.min(100, Math.round(((d.batt - 6.4) / 2.0) * 100)));
      const bp = document.getElementById('battPill');
      bp.textContent = `${d.batt.toFixed(1)}V (${battPct}%)`;
      bp.style.color = battPct <= 20 ? '#ef4444' : '#f1f5f9';

      const conn = document.getElementById('connPill');
      conn.textContent = 'ONLINE'; conn.className = 'm-val c-ok';

      updateSoftRadar('f', d.front);
      updateSoftRadar('r', d.rear);

      const hasF = (d.fmask & 1) !== 0;
      const hasR = (d.fmask & 2) !== 0;
      const hasL = (d.fmask & 4) !== 0;
      const hasRi= (d.fmask & 8) !== 0;
      document.getElementById('flFront').classList.toggle('active', hasF);
      document.getElementById('flRear').classList.toggle('active',  hasR);
      document.getElementById('flLeft').classList.toggle('active',  hasL);
      document.getElementById('flRight').classList.toggle('active', hasRi);

      const tmpLim = uCfg.tmpC || 80;
      const hudIr = document.getElementById('hudIrTemp');
      hudIr.textContent = `${d.ir.toFixed(1)}°C`;
      hudIr.setAttribute('fill', d.ir >= tmpLim ? '#f87171' : (d.ir >= tmpLim * 0.65 ? '#fbbf24' : 'rgba(226,232,240,0.85)'));
      document.getElementById('vIrTemp').textContent  = d.ir.toFixed(1);
      document.getElementById('vAmbTemp').textContent = `Xe: ${d.amb.toFixed(0)}°C`;
      pushSpark(histTemp, d.ir, 20, 140, 'spTemp', d.ir >= tmpLim ? '#ef4444' : '#f59e0b');

      const gasLim = uCfg.gasP || 500;
      document.getElementById('vGas').textContent = d.gas;
      const gLvl = document.getElementById('vGasLvl');
      if (d.gas >= gasLim)           { gLvl.textContent = 'Nguy hiểm'; gLvl.style.color = '#ef4444'; }
      else if (d.gas >= gasLim * 0.6){ gLvl.textContent = 'Cảnh báo';  gLvl.style.color = '#f59e0b'; }
      else                           { gLvl.textContent = 'Ổn định';   gLvl.style.color = '#22c55e'; }
      pushSpark(histGas, d.gas, 0, 900, 'spGas', d.gas >= gasLim ? '#ef4444' : '#38bdf8');

      waterLevel = d.water;
      document.getElementById('vWater').textContent = `${d.water}%`;
      const tf = document.getElementById('tankFill');
      tf.style.height = `${Math.max(0, Math.min(100, d.water))}%`;
      tf.classList.toggle('low', d.water <= 25);
      const ws = document.getElementById('vWaterState');
      ws.textContent = d.water <= 25 ? 'Sắp cạn!' : 'Đủ nước';
      ws.style.color = d.water <= 25 ? '#ef4444' : '#94a3b8';

      tPitch = d.pitch; tRoll = d.roll;
      tPan   = d.pan;   tTilt = d.tilt;
      pumpActive = d.pump;

      const tltLim = uCfg.tltD || 35;
      document.getElementById('vPitch').textContent = `${d.pitch.toFixed(1)}°`;
      document.getElementById('vRoll').textContent  = `${d.roll.toFixed(1)}°`;
      const maxTilt = Math.max(Math.abs(d.pitch), Math.abs(d.roll));
      const tB = document.getElementById('tiltBadge'), mC = document.getElementById('mpuCard');
      if (uCfg.alTlt && maxTilt >= tltLim)       { tB.textContent = 'NGUY CƠ LẬT!'; tB.className = 'c3d-badge crit'; mC.classList.add('tilt-danger'); }
      else if (uCfg.alTlt && maxTilt >= tltLim/2){ tB.textContent = 'NGHIÊNG';      tB.className = 'c3d-badge warn'; mC.classList.remove('tilt-danger'); }
      else                                       { tB.textContent = 'CÂN BẰNG';     tB.className = 'c3d-badge';      mC.classList.remove('tilt-danger'); }

      const tb = document.getElementById('turretBadge');
      tb.textContent = d.pump ? 'ĐANG PHUN' : 'SẴN SÀNG';
      tb.className   = d.pump ? 'c3d-badge spray' : 'c3d-badge';

      const pEl = document.getElementById('vPump');
      pEl.textContent = d.pump ? 'ĐANG PHUN' : 'TẮT';
      pEl.className   = d.pump ? 'm-val c-blue' : 'm-val c-sub';

      sdReady = d.sd; sdLogOn = d.sdlog;
      const sdEl = document.getElementById('vSdStat');
      const sdTag = document.getElementById('sdRecTag');
      if (d.sd) {
        sdEl.textContent = `${d.sdrows} dòng | ${d.sdimg} ảnh`;
        sdEl.className   = d.sdlog ? 'm-val c-blue' : 'm-val c-ok';
        sdTag.style.display = d.sdlog ? 'flex' : 'none';
        document.getElementById('sdRecTxt').textContent = `SD ● ${d.sdrows} (${d.sdfree}MB)`;
      } else {
        sdEl.textContent = 'KHÔNG THẺ';
        sdEl.className   = 'm-val c-sub';
        sdTag.style.display = 'none';
      }

      const mEl = document.getElementById('vMode');
      mEl.textContent = d.auto ? 'TỰ ĐỘNG' : 'THỦ CÔNG';
      mEl.className   = d.auto ? 'm-val c-purp' : 'm-val c-sub';

      const warns = [];
      if (d.estop) warns.push('ĐANG DỪNG KHẨN CẤP');
      if (uCfg.alTlt && maxTilt >= tltLim) warns.push(`NGUY CƠ LẬT (${maxTilt.toFixed(0)}°)`);
      const fDirs = [];
      if (hasF)  fDirs.push('TRƯỚC');
      if (hasR)  fDirs.push('SAU');
      if (hasL)  fDirs.push('TRÁI');
      if (hasRi) fDirs.push('PHẢI');
      if (fDirs.length) warns.push('LỬA PHÍA ' + fDirs.join('+'));
      if (uCfg.alObs && d.front > 0 && d.front <= (uCfg.obsCm || 20)) warns.push(`CẢN TRƯỚC ${d.front}cm`);
      if (uCfg.alObs && d.rear  > 0 && d.rear  <= (uCfg.obsCm || 20)) warns.push(`CẢN SAU ${d.rear}cm`);
      if (uCfg.alGas && d.gas   >= gasLim) warns.push('KHÍ GAS CAO');
      if (uCfg.alTmp && d.ir    >= tmpLim) warns.push(`ĐIỂM NÓNG ${d.ir.toFixed(0)}°C`);
      if (uCfg.alWat && d.water <= 20)     warns.push('SẮP CẠN NƯỚC');

      const banner = document.getElementById('alertBanner');
      if (warns.length > 0) {
        banner.textContent = 'CẢNH BÁO: ' + warns.join(' • ');
        banner.classList.add('alert');
        playBeep(maxTilt >= tltLim || fDirs.length ? 1150 : 880);
      } else {
        banner.textContent = 'HỆ THỐNG AN TOÀN - SẴN SÀNG TÁC CHIẾN';
        banner.classList.remove('alert');
      }

      flashOn = d.flash; flipOn = d.flip; laserOn = d.laser; autoMode = d.auto; estopOn = d.estop;
      renderBtns();
    } catch (e) {
      const conn = document.getElementById('connPill');
      conn.textContent = 'MẤT SÓNG'; conn.className = 'm-val c-red';
    }
  }

  loadUserCfg();
  setInterval(pullData, 200);
  pullData();
</script>
</body>
</html>
)rawliteral";

// ================= 8. TRANG CÀI ĐẶT (/settings) CÙNG PHONG CÁCH FIREBOT PRO =================
static const char SETTINGS_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FireBot Pro - Cài Đặt</title>
<style>
  :root{--bg:#060a12;--panel:#101726;--line:#23314a;--txt:#f1f5f9;--sub:#94a3b8;--acc:#fb923c;--ok:#22c55e;--err:#ef4444;--blue:#38bdf8}
  *{box-sizing:border-box;font-family:system-ui,-apple-system,sans-serif}
  body{margin:0;background:var(--bg);color:var(--txt);padding:12px}
  .wrap{max-width:920px;margin:auto}
  .top{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:10px 14px;margin-bottom:12px}
  .brand{font-weight:800;font-size:15px;color:var(--acc);letter-spacing:0.6px}
  .btn{border:1px solid var(--line);border-radius:7px;padding:7px 12px;font-weight:700;font-size:12px;cursor:pointer;color:var(--txt);background:#172236;text-decoration:none}
  .btn:active{transform:scale(0.96)}
  .btn-ok{background:var(--ok);color:#052e16;border-color:var(--ok)}
  .btn-err{background:rgba(239,68,68,0.2);color:#fecaca;border-color:var(--err)}
  .btn-acc{background:rgba(251,146,60,0.2);color:#fed7aa;border-color:var(--acc)}
  .btn-blue{background:rgba(56,189,248,0.18);color:#bae6fd;border-color:var(--blue)}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:10px}
  .card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:12px 14px}
  .card h3{margin:0 0 10px;color:var(--blue);font-size:13px;text-transform:uppercase;letter-spacing:0.5px;border-bottom:1px solid var(--line);padding-bottom:6px}
  .row{display:flex;justify-content:space-between;align-items:center;gap:8px;margin:7px 0;font-size:13px}
  .row span{color:var(--txt)}
  .sub{font-size:11px;color:var(--sub)}
  input[type=number],select{background:#060a12;color:#fff;border:1px solid var(--line);border-radius:6px;padding:5px 7px;font-size:12px}
  input[type=number]{width:78px;text-align:center}
  select{width:142px}
  input[type=range]{width:130px;accent-color:#fb923c}
  input[type=checkbox]{width:17px;height:17px;accent-color:#22c55e;cursor:pointer}
  .mini{display:flex;gap:6px;flex-wrap:wrap;margin-top:8px}
  .srv-tri{display:flex;gap:4px}
  .srv-tri input{width:54px}
  .toast{position:fixed;bottom:14px;right:14px;background:var(--ok);color:#052e16;padding:9px 14px;border-radius:8px;font-weight:800;font-size:12px;display:none;z-index:99}
</style>
</head>
<body>
<div class="wrap">
  <div class="top">
    <div class="brand">FIREBOT PRO • CÀI ĐẶT HỆ THỐNG</div>
    <div style="display:flex;gap:8px">
      <a class="btn" href="/">← Về 3D HUD</a>
      <button class="btn btn-ok" onclick="saveAll()">LƯU TẤT CẢ</button>
    </div>
  </div>

  <div class="grid">
    <!-- 1. TỐC ĐỘ & DI CHUYỂN -->
    <div class="card">
      <h3>Tốc Độ & Động Cơ</h3>
      <div class="row"><span>Giới hạn tốc độ (<b id="v_spd">100</b>%)</span><input id="spd" type="range" min="25" max="100" oninput="v_spd.innerText=this.value"></div>
      <div class="row"><span>Tốc độ xoay Servo (<b id="v_sspd">24</b>)</span><input id="sspd" type="range" min="10" max="40" oninput="v_sspd.innerText=this.value"></div>
      <div class="row"><span>Vùng chết cần gạt (Deadzone)</span><input id="dz" type="number" min="0" max="30"></div>
      <div class="row"><span>Bù lệch lái (-30 Trái / +30 Phải)</span><input id="trim" type="number" min="-30" max="30"></div>
      <div class="row"><span>Đảo chiều bánh Trái</span><input id="invL" type="checkbox"></div>
      <div class="row"><span>Đảo chiều bánh Phải</span><input id="invR" type="checkbox"></div>
    </div>

    <!-- 2. CẢNH BÁO & RUNG TAY CẦM -->
    <div class="card">
      <h3>Cảnh Báo & Rung Tay Cầm</h3>
      <div class="row"><span>Bật rung phản hồi tay cầm PS4</span><input id="rmb" type="checkbox"></div>
      <div class="row"><span>Cảnh báo & phanh vật cản</span><input id="alObs" type="checkbox"></div>
      <div class="row"><span>Ngưỡng dừng vật cản (cm)</span><input id="obsCm" type="number" min="5" max="60"></div>
      <div class="row"><span>Cảnh báo điểm nóng IR</span><input id="alTmp" type="checkbox"></div>
      <div class="row"><span>Ngưỡng nhiệt độ IR (°C)</span><input id="tmpC" type="number" min="35" max="150"></div>
      <div class="row"><span>Cảnh báo góc nghiêng MPU</span><input id="alTlt" type="checkbox"></div>
      <div class="row"><span>Ngưỡng nghiêng nguy hiểm (°)</span><input id="tltD" type="number" min="15" max="75"></div>
      <div class="row"><span>Cảnh báo khí Gas / Khói</span><input id="alGas" type="checkbox"></div>
      <div class="row"><span>Ngưỡng khí Gas (PPM)</span><input id="gasP" type="number" min="150" max="1500"></div>
      <div class="row"><span>Cảnh báo sắp cạn nước</span><input id="alWat" type="checkbox"></div>
    </div>

    <!-- 3. CẤU HÌNH 2 SERVO -->
    <div class="card">
      <h3>Cấu Hình Servo Pan / Tilt</h3>
      <div class="row"><span><b>Pan (Ngang)</b> — Đảo chiều quay</span><input id="pInv" type="checkbox"></div>
      <div class="row"><span>Điểm đầu / Điểm cuối / Home (°)</span>
        <div class="srv-tri">
          <input id="pMin" type="number" min="0" max="170" title="Min">
          <input id="pMax" type="number" min="10" max="180" title="Max">
          <input id="pHom" type="number" min="0" max="180" title="Home">
        </div>
      </div>
      <div class="row" style="margin-top:12px"><span><b>Tilt (Dọc)</b> — Đảo chiều quay</span><input id="tInv" type="checkbox"></div>
      <div class="row"><span>Điểm đầu / Điểm cuối / Home (°)</span>
        <div class="srv-tri">
          <input id="tMin" type="number" min="0" max="170" title="Min">
          <input id="tMax" type="number" min="10" max="180" title="Max">
          <input id="tHom" type="number" min="0" max="180" title="Home">
        </div>
      </div>
      <div class="mini">
        <button class="btn btn-acc" onclick="sendAct('home',1)">Đưa Servo về Home</button>
        <button class="btn btn-blue" onclick="sendAct('calimu',1)">Cân bằng lại MPU6050</button>
      </div>
    </div>

    <!-- 4. CHỈNH NÚT TAY CẦM PS4 -->
    <div class="card">
      <h3>Gán Lại Nút Tay Cầm PS4</h3>
      <div class="row"><span>Nút 1 (Mặc định: X)</span><select id="b0"></select></div>
      <div class="row"><span>Nút 2 (Mặc định: Vuông)</span><select id="b1"></select></div>
      <div class="row"><span>Nút 3 (Mặc định: Tam giác)</span><select id="b2"></select></div>
      <div class="row"><span>Nút 4 (Mặc định: Tròn)</span><select id="b3"></select></div>
      <div class="row"><span>Nút 5 (Mặc định: R3)</span><select id="b4"></select></div>
      <div class="row"><span>Nút 6 (Mặc định: Share)</span><select id="b5"></select></div>
      <div class="sub" style="margin-top:6px">Mẹo: Có thể gán 1 nút bất kỳ sang Bật/Tắt Đèn (MOSFET P1).</div>
    </div>

    <!-- 5. XOAY & TINH CHỈNH CAMERA -->
    <div class="card">
      <h3>Xoay & Hình Ảnh Camera</h3>
      <div class="row"><span>Góc xoay khung hình</span>
        <select id="cRot">
          <option value="0">0° (Bình thường)</option>
          <option value="90">90° (Xoay phải)</option>
          <option value="180">180° (Lộn ngược)</option>
          <option value="270">270° (Xoay trái)</option>
        </select>
      </div>
      <div class="row"><span>Lật ngang (Mirror)</span><input id="cHm" type="checkbox"></div>
      <div class="row"><span>Lật dọc (V-Flip)</span><input id="cVf" type="checkbox"></div>
      <div class="row"><span>Chất lượng (10 nét — 40 mượt)</span><input id="cQ" type="number" min="10" max="40"></div>
      <div class="row"><span>Độ sáng (-2 đến +2)</span><input id="cBr" type="number" min="-2" max="2"></div>
    </div>

    <!-- 6. CHỈNH TRẠNG THÁI & KHÔI PHỤC GỐC -->
    <div class="card">
      <h3>Chỉnh Trạng Thái Nhanh</h3>
      <div class="mini">
        <button class="btn btn-blue" onclick="sendAct('pump',1)">Bơm ON</button>
        <button class="btn" onclick="sendAct('pump',0)">Bơm OFF</button>
        <button class="btn btn-acc" onclick="sendAct('flash',1)">Đèn ON</button>
        <button class="btn" onclick="sendAct('flash',0)">Đèn OFF</button>
        <button class="btn btn-err" onclick="sendAct('laser',1)">Laser ON</button>
        <button class="btn" onclick="sendAct('laser',0)">Laser OFF</button>
        <button class="btn btn-acc" onclick="sendAct('auto',1)">AUTO ON</button>
        <button class="btn" onclick="sendAct('auto',0)">AUTO OFF</button>
        <button class="btn btn-blue" onclick="sendAct('sdlog',1)">Ghi SD ON</button>
        <button class="btn" onclick="sendAct('sdlog',0)">Ghi SD OFF</button>
        <button class="btn btn-err" onclick="sendAct('estop',1)">E-STOP</button>
        <button class="btn btn-ok" onclick="sendAct('estop',0)">Mở E-STOP</button>
      </div>
      <hr style="border:0;border-top:1px solid var(--line);margin:12px 0">
      <button class="btn btn-err" style="width:100%" onclick="resetFactory()">KHÔI PHỤC CÀI ĐẶT GỐC</button>
    </div>
  </div>
</div>
<div id="toast" class="toast">Đã lưu cài đặt!</div>

<script>
const ACTIONS = [
  [0,'Không dùng'],[1,'Bật/Tắt Bơm'],[2,'Bật/Tắt Đèn'],[3,'Bật/Tắt Laser'],
  [4,'Bật/Tắt AUTO'],[5,'Dừng khẩn (E-STOP)'],[6,'Servo về Home'],[7,'Chụp ảnh']
];
const NUM_IDS = ['spd','sspd','dz','trim','obsCm','tmpC','tltD','gasP','pMin','pMax','pHom','tMin','tMax','tHom','cRot','cQ','cBr','b0','b1','b2','b3','b4','b5'];
const CHK_IDS = ['invL','invR','rmb','alObs','alTmp','alTlt','alGas','alWat','pInv','tInv','cHm','cVf'];

for(let i=0;i<6;i++){
  const s=document.getElementById('b'+i);
  ACTIONS.forEach(([v,t])=>{ const o=document.createElement('option'); o.value=v; o.textContent=t; s.appendChild(o); });
}

function showToast(msg, err=false){
  const el=document.getElementById('toast');
  el.textContent=msg; el.style.background=err?'#ef4444':'#22c55e'; el.style.color=err?'#fff':'#052e16';
  el.style.display='block'; setTimeout(()=>el.style.display='none',2200);
}

async function loadAll(){
  const r = await fetch('/api/settings');
  const d = await r.json();
  NUM_IDS.forEach(k=>{ if(d[k]!==undefined) document.getElementById(k).value=d[k]; });
  CHK_IDS.forEach(k=>{ if(d[k]!==undefined) document.getElementById(k).checked=(d[k]==1); });
  document.getElementById('v_spd').innerText = d.spd;
  document.getElementById('v_sspd').innerText = d.sspd;
}

async function saveAll(){
  const p = new URLSearchParams();
  NUM_IDS.forEach(k=> p.append(k, document.getElementById(k).value));
  CHK_IDS.forEach(k=> p.append(k, document.getElementById(k).checked ? '1' : '0'));
  const r = await fetch('/api/settings', {method:'POST', body:p.toString()});
  showToast(r.ok ? 'Đã lưu vĩnh viễn & đồng bộ sang Robot!' : 'Lỗi lưu cài đặt!', !r.ok);
}

async function sendAct(k, v){
  await fetch(`/cmd?${k}=${v}`);
  showToast(`Đã gửi: ${k.toUpperCase()} = ${v}`);
}

async function resetFactory(){
  if(!confirm('Khôi phục toàn bộ cài đặt về mặc định?')) return;
  await fetch('/api/settings/reset', {method:'POST'});
  await loadAll();
  showToast('Đã khôi phục cài đặt mặc định!');
}

loadAll();
</script>
</body>
</html>
)rawliteral";

// ================= 9. HTTP SERVER HANDLERS =================
static esp_err_t onIndex(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, HUD_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t onSettingsPage(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, SETTINGS_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t onGetSettings(httpd_req_t* req) {
  char buf[540];
  snprintf(buf, sizeof(buf),
    "{\"spd\":%d,\"sspd\":%d,\"dz\":%d,\"trim\":%d,\"invL\":%d,\"invR\":%d,"
    "\"alObs\":%d,\"obsCm\":%d,\"alTmp\":%d,\"tmpC\":%d,\"alTlt\":%d,\"tltD\":%d,"
    "\"alGas\":%d,\"gasP\":%d,\"alWat\":%d,\"rmb\":%d,"
    "\"pInv\":%d,\"pMin\":%d,\"pMax\":%d,\"pHom\":%d,"
    "\"tInv\":%d,\"tMin\":%d,\"tMax\":%d,\"tHom\":%d,"
    "\"b0\":%d,\"b1\":%d,\"b2\":%d,\"b3\":%d,\"b4\":%d,\"b5\":%d,"
    "\"cRot\":%d,\"cHm\":%d,\"cVf\":%d,\"cQ\":%d,\"cBr\":%d}",
    cfg.maxSpeedPct, cfg.servoSpeed, cfg.deadzone, cfg.steerTrim, cfg.invLeft, cfg.invRight,
    cfg.alertObs, cfg.obsStopCm, cfg.alertTemp, cfg.tempAlertC, cfg.alertTilt, cfg.tiltAlertDeg,
    cfg.alertGas, cfg.gasAlertPpm, cfg.alertWater, cfg.rumbleEn,
    cfg.panInvert, cfg.panMin, cfg.panMax, cfg.panHome,
    cfg.tiltInvert, cfg.tiltMin, cfg.tiltMax, cfg.tiltHome,
    cfg.btnMap[0], cfg.btnMap[1], cfg.btnMap[2], cfg.btnMap[3], cfg.btnMap[4], cfg.btnMap[5],
    cfg.camRotate, cfg.camHMirror, cfg.camVFlip, cfg.camQuality, cfg.camBright);

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t onSaveSettings(httpd_req_t* req) {
  int total = req->content_len;
  if (total <= 0 || total >= 512) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad body");
    return ESP_FAIL;
  }

  char body[512];
  int recvd = 0;
  while (recvd < total) {
    int n = httpd_req_recv(req, body + recvd, total - recvd);
    if (n <= 0) {
      if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
      return ESP_FAIL;
    }
    recvd += n;
  }
  body[recvd] = '\0';

  auto getI = [&](const char* key, int curVal) -> int {
    char val[16];
    if (httpd_query_key_value(body, key, val, sizeof(val)) == ESP_OK) return atoi(val);
    return curVal;
  };

  cfg.maxSpeedPct  = getI("spd",   cfg.maxSpeedPct);
  cfg.servoSpeed   = getI("sspd",  cfg.servoSpeed);
  cfg.deadzone     = getI("dz",    cfg.deadzone);
  cfg.steerTrim    = getI("trim",  cfg.steerTrim);
  cfg.invLeft      = getI("invL",  cfg.invLeft);
  cfg.invRight     = getI("invR",  cfg.invRight);

  cfg.alertObs     = getI("alObs", cfg.alertObs);
  cfg.obsStopCm    = getI("obsCm", cfg.obsStopCm);
  cfg.alertTemp    = getI("alTmp", cfg.alertTemp);
  cfg.tempAlertC   = getI("tmpC",  cfg.tempAlertC);
  cfg.alertTilt    = getI("alTlt", cfg.alertTilt);
  cfg.tiltAlertDeg = getI("tltD",  cfg.tiltAlertDeg);
  cfg.alertGas     = getI("alGas", cfg.alertGas);
  cfg.gasAlertPpm  = getI("gasP",  cfg.gasAlertPpm);
  cfg.alertWater   = getI("alWat", cfg.alertWater);
  cfg.rumbleEn     = getI("rmb",   cfg.rumbleEn);

  cfg.panInvert    = getI("pInv",  cfg.panInvert);
  cfg.panMin       = getI("pMin",  cfg.panMin);
  cfg.panMax       = getI("pMax",  cfg.panMax);
  cfg.panHome      = getI("pHom",  cfg.panHome);

  cfg.tiltInvert   = getI("tInv",  cfg.tiltInvert);
  cfg.tiltMin      = getI("tMin",  cfg.tiltMin);
  cfg.tiltMax      = getI("tMax",  cfg.tiltMax);
  cfg.tiltHome     = getI("tHom",  cfg.tiltHome);

  for (int i = 0; i < 6; i++) {
    char k[4] = { 'b', (char)('0' + i), '\0' };
    cfg.btnMap[i] = getI(k, cfg.btnMap[i]);
  }

  cfg.camRotate    = getI("cRot",  cfg.camRotate);
  cfg.camHMirror   = getI("cHm",   cfg.camHMirror);
  cfg.camVFlip     = getI("cVf",   cfg.camVFlip);
  cfg.camQuality   = getI("cQ",    cfg.camQuality);
  cfg.camBright    = getI("cBr",   cfg.camBright);

  saveSettings();
  applyCameraSettings();
  pushSettingsToMain();

  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{\"ok\":1}", 8);
}

static esp_err_t onResetSettings(httpd_req_t* req) {
  cfg = RobotSettings();
  saveSettings();
  applyCameraSettings();
  pushSettingsToMain();
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{\"ok\":1}", 8);
}

static esp_err_t onStatus(httpd_req_t* req) {
  int rssi = USE_SOFT_AP ? 0 : WiFi.RSSI();
  char buf[448];
  snprintf(buf, sizeof(buf),
           "{\"amb\":%.1f,\"ir\":%.1f,\"gas\":%d,\"front\":%d,\"rear\":%d,"
           "\"pitch\":%.1f,\"roll\":%.1f,\"pump\":%s,\"fmask\":%u,"
           "\"water\":%d,\"batt\":%.2f,\"pan\":%d,\"tilt\":%d,"
           "\"laser\":%s,\"auto\":%s,\"flash\":%s,\"flip\":%s,\"estop\":%s,"
           "\"sd\":%s,\"sdlog\":%s,\"sdrows\":%lu,\"sdimg\":%lu,\"sdfree\":%lu,\"rssi\":%d}",
           st.ambTempC, st.irTempC, st.gasPpm, st.frontCm, st.rearCm,
           st.pitchDeg, st.rollDeg,
           st.pumpOn ? "true" : "false",
           (unsigned int)st.flameMask,
           st.waterPct, st.batteryV, st.panDeg, st.tiltDeg,
           st.laserOn   ? "true" : "false",
           st.autoMode  ? "true" : "false",
           st.flashOn   ? "true" : "false",
           st.flipped   ? "true" : "false",
           st.estopOn   ? "true" : "false",
           st.sdReady   ? "true" : "false",
           st.sdLogging ? "true" : "false",
           (unsigned long)st.sdRows,
           (unsigned long)st.sdPhotos,
           (unsigned long)st.sdFreeMB,
           rssi);

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t onCommand(httpd_req_t* req) {
  char q[96], val[12];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    if (httpd_query_key_value(q, "flash", val, sizeof(val)) == ESP_OK) {
      st.flashOn = (atoi(val) == 1);
      digitalWrite(FLASH_LED_PIN, st.flashOn ? HIGH : LOW);
      Serial.printf("CMD,FLASH,%d\n", st.flashOn ? 1 : 0); // Đồng bộ MOSFET đèn trên ESP32 chính
    }
    if (httpd_query_key_value(q, "flip", val, sizeof(val)) == ESP_OK) {
      int f = (atoi(val) == 1) ? 1 : 0;
      cfg.camVFlip   = f;
      cfg.camHMirror = f;
      saveSettings();
      applyCameraSettings();
    }
    if (httpd_query_key_value(q, "sdlog", val, sizeof(val)) == ESP_OK) {
      if (st.sdReady) st.sdLogging = (atoi(val) == 1);
    }
    if (httpd_query_key_value(q, "laser", val, sizeof(val)) == ESP_OK) {
      st.laserOn = (atoi(val) == 1);
      Serial.printf("CMD,LASER,%d\n", st.laserOn ? 1 : 0);
    }
    if (httpd_query_key_value(q, "auto", val, sizeof(val)) == ESP_OK) {
      st.autoMode = (atoi(val) == 1);
      Serial.printf("CMD,AUTO,%d\n", st.autoMode ? 1 : 0);
    }
    if (httpd_query_key_value(q, "pump", val, sizeof(val)) == ESP_OK) {
      st.pumpOn = (atoi(val) == 1) && !st.estopOn;
      Serial.printf("CMD,PUMP,%d\n", st.pumpOn ? 1 : 0);
    }
    if (httpd_query_key_value(q, "estop", val, sizeof(val)) == ESP_OK) {
      st.estopOn = (atoi(val) == 1);
      if (st.estopOn) { st.pumpOn = false; st.autoMode = false; }
      Serial.printf("CMD,ESTOP,%d\n", st.estopOn ? 1 : 0);
    }
    if (httpd_query_key_value(q, "home", val, sizeof(val)) == ESP_OK) {
      Serial.println("CMD,HOME,1");
    }
    if (httpd_query_key_value(q, "calimu", val, sizeof(val)) == ESP_OK) {
      Serial.println("CMD,CAL_IMU,1");
    }
  }
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, "OK", 2);
}

static esp_err_t onCapture(httpd_req_t* req) {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) { httpd_resp_send_500(req); return ESP_FAIL; }

  saveJpegToSD(fb->buf, fb->len, "snap");

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=firebot_snap.jpg");
  esp_err_t res = httpd_resp_send(req, (const char*)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t onDownloadSdLog(httpd_req_t* req) {
  if (!st.sdReady || !sdMutex) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  File f = SD_MMC.open(SD_LOG_PATH, FILE_READ);
  if (!f) {
    xSemaphoreGive(sdMutex);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "text/csv; charset=utf-8");
  httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=firebot_sd_log.csv");

  const char bom[3] = { (char)0xEF, (char)0xBB, (char)0xBF };
  httpd_resp_send_chunk(req, bom, 3);

  uint8_t chunk[1024];
  while (f.available()) {
    size_t n = f.read(chunk, sizeof(chunk));
    if (n > 0) {
      if (httpd_resp_send_chunk(req, (const char*)chunk, n) != ESP_OK) break;
    }
  }
  f.close();
  xSemaphoreGive(sdMutex);
  httpd_resp_send_chunk(req, nullptr, 0);
  return ESP_OK;
}

static esp_err_t onStream(httpd_req_t* req) {
  static const char* BOUND = "firebotframe";
  static const char* CTYPE = "multipart/x-mixed-replace;boundary=firebotframe";
  httpd_resp_set_type(req, CTYPE);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  activeStreams++;
  char hdr[96];
  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { delay(20); continue; }

    if (reqAutoSnap) {
      reqAutoSnap = false;
      saveJpegToSD(fb->buf, fb->len, "fire");
    }

    size_t hlen = snprintf(hdr, sizeof(hdr),
                           "\r\n--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                           BOUND, (unsigned int)fb->len);
    esp_err_t res = httpd_resp_send_chunk(req, hdr, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;
    delay(25);
  }
  activeStreams--;
  return ESP_OK;
}

// ================= 10. KHỞI TẠO CAMERA & SERVER =================
bool setupCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0       = PIN_CAM_D0;
  c.pin_d1       = PIN_CAM_D1;
  c.pin_d2       = PIN_CAM_D2;
  c.pin_d3       = PIN_CAM_D3;
  c.pin_d4       = PIN_CAM_D4;
  c.pin_d5       = PIN_CAM_D5;
  c.pin_d6       = PIN_CAM_D6;
  c.pin_d7       = PIN_CAM_D7;
  c.pin_xclk     = PIN_CAM_XCLK;
  c.pin_pclk     = PIN_CAM_PCLK;
  c.pin_vsync    = PIN_CAM_VSYNC;
  c.pin_href     = PIN_CAM_HREF;
  c.pin_sccb_sda = PIN_CAM_SIOD;
  c.pin_sccb_scl = PIN_CAM_SIOC;
  c.pin_pwdn     = PIN_CAM_PWDN;
  c.pin_reset    = PIN_CAM_RESET;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    c.frame_size   = FRAMESIZE_VGA;
    c.jpeg_quality = 14;
    c.fb_count     = 2;
  } else {
    c.frame_size   = FRAMESIZE_QVGA;
    c.jpeg_quality = 16;
    c.fb_count     = 1;
  }
  return esp_camera_init(&c) == ESP_OK;
}

void startServers() {
  httpd_config_t cfgUI = HTTPD_DEFAULT_CONFIG();
  cfgUI.server_port      = 80;
  cfgUI.ctrl_port        = 32768;
  cfgUI.max_uri_handlers = 16; // Bắt buộc tăng > 8 để đăng ký đủ các route Settings

  if (httpd_start(&uiServer, &cfgUI) == ESP_OK) {
    httpd_uri_t u1 = { "/",                   HTTP_GET,  onIndex,         nullptr };
    httpd_uri_t u2 = { "/api/status",         HTTP_GET,  onStatus,        nullptr };
    httpd_uri_t u3 = { "/cmd",                HTTP_GET,  onCommand,       nullptr };
    httpd_uri_t u4 = { "/capture",            HTTP_GET,  onCapture,       nullptr };
    httpd_uri_t u5 = { "/sdlog",              HTTP_GET,  onDownloadSdLog, nullptr };
    httpd_uri_t u6 = { "/settings",           HTTP_GET,  onSettingsPage,  nullptr };
    httpd_uri_t u7 = { "/api/settings",       HTTP_GET,  onGetSettings,   nullptr };
    httpd_uri_t u8 = { "/api/settings",       HTTP_POST, onSaveSettings,  nullptr };
    httpd_uri_t u9 = { "/api/settings/reset", HTTP_POST, onResetSettings, nullptr };
    httpd_register_uri_handler(uiServer, &u1);
    httpd_register_uri_handler(uiServer, &u2);
    httpd_register_uri_handler(uiServer, &u3);
    httpd_register_uri_handler(uiServer, &u4);
    httpd_register_uri_handler(uiServer, &u5);
    httpd_register_uri_handler(uiServer, &u6);
    httpd_register_uri_handler(uiServer, &u7);
    httpd_register_uri_handler(uiServer, &u8);
    httpd_register_uri_handler(uiServer, &u9);
  }

  httpd_config_t cfgVid = HTTPD_DEFAULT_CONFIG();
  cfgVid.server_port = 81;
  cfgVid.ctrl_port   = 32769;
  if (httpd_start(&vidServer, &cfgVid) == ESP_OK) {
    httpd_uri_t uv = { "/stream", HTTP_GET, onStream, nullptr };
    httpd_register_uri_handler(vidServer, &uv);
  }
}

// ================= 11. GIAO TIẾP UART VỚI ESP32 CHÍNH =================
void pollUart() {
  static String line = "";
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n') {
      line.trim();
      if (line.startsWith("DATA,")) {
        float amb, ir, pi, ro, b;
        int g, f, r, p, fm, w, pan, tilt, las, au;
        if (sscanf(line.c_str(), "DATA,%f,%f,%d,%d,%d,%f,%f,%d,%d,%d,%f,%d,%d,%d,%d",
                   &amb, &ir, &g, &f, &r, &pi, &ro, &p, &fm, &w, &b, &pan, &tilt, &las, &au) == 15) {
          st.ambTempC   = amb;
          st.irTempC    = ir;
          st.gasPpm     = g;
          st.frontCm    = f;
          st.rearCm     = r;
          st.pitchDeg   = pi;
          st.rollDeg    = ro;
          st.pumpOn     = (p == 1);
          st.flameMask  = (uint8_t)(fm & 0x0F);
          st.waterPct   = w;
          st.batteryV   = b;
          st.panDeg     = pan;
          st.tiltDeg    = tilt;
          st.laserOn    = (las == 1);
          st.autoMode   = (au == 1);
          st.lastUartMs = millis();

          if (!st.mainOnline) {
            st.mainOnline = true;
            pushSettingsToMain(); // Tự đồng bộ Settings khi ESP32 chính vừa kết nối lại
          }
        }
      } else if (line == "CMD,SNAP,1") {
        if (activeStreams > 0) {
          reqAutoSnap = true;
        } else {
          camera_fb_t* fb = esp_camera_fb_get();
          if (fb) {
            saveJpegToSD(fb->buf, fb->len, "pad");
            esp_camera_fb_return(fb);
          }
        }
      }
      line = "";
    } else if (line.length() < 160) {
      line += ch;
    }
  }

  if (st.mainOnline && (millis() - st.lastUartMs > 3000)) {
    st.mainOnline = false;
  }
}

void updateDemo() {
  static unsigned long last = 0;
  if (millis() - last < 120) return;
  last = millis();
  float t = millis() / 1000.0f;

  st.pitchDeg = sinf(t * 0.8f) * 24.0f;
  st.rollDeg  = cosf(t * 0.6f) * 32.0f;

  st.frontCm = 52 + (int)(sinf(t * 0.7f) * 42.0f);
  st.rearCm  = 56 + (int)(cosf(t * 0.5f) * 40.0f);

  st.ambTempC = 32.5f + sinf(t * 0.25f) * 2.5f;
  st.irTempC  = 42.0f + (sinf(t * 0.45f) + 1.0f) * 42.0f;
  st.gasPpm   = 150 + (int)((cosf(t * 0.4f) + 1.0f) * 230.0f);

  const uint8_t demoPattern[5] = { 0, 1, 8, 2, 4 };
  st.flameMask = demoPattern[((int)(t / 2.5f)) % 5];

  st.waterPct = 85 - ((int)(t * 2.0f) % 70);
  st.batteryV = 7.88f;

  st.panDeg  = 90 + (int)(sinf(t * 1.0f) * 45.0f);
  st.tiltDeg = 94 + (int)(cosf(t * 0.85f) * 24.0f);

  if (st.autoMode && !st.estopOn) {
    st.pumpOn = (st.flameMask != 0);
  }
}

// ================= 12. SETUP & LOOP =================
void setup() {
  Serial.setRxBufferSize(512);
  Serial.begin(115200);

  if (!setupCamera()) {
    return;
  }

  loadSettings();
  applyCameraSettings();

  initMicroSD();
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);

  if (USE_SOFT_AP) {
    WiFi.softAP(AP_SSID, AP_PASS);
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    while (WiFi.status() != WL_CONNECTED) {
      delay(400);
    }
  }

  startServers();
  delay(400);
  pushSettingsToMain();
}

void loop() {
  if (DEMO_SIMULATION) updateDemo();
  else pollUart();

  static unsigned long lastSdLog = 0;
  if (st.sdReady && st.sdLogging && millis() - lastSdLog >= 1000) {
    lastSdLog = millis();
    appendTelemetryToSD();
  }

  static unsigned long lastFireSnap = 0;
  if (st.sdReady && st.flameMask != 0 && millis() - lastFireSnap >= 10000) {
    lastFireSnap = millis();
    if (activeStreams > 0) {
      reqAutoSnap = true;
    } else {
      camera_fb_t* fb = esp_camera_fb_get();
      if (fb) {
        saveJpegToSD(fb->buf, fb->len, "fire");
        esp_camera_fb_return(fb);
      }
    }
  }

  delay(10);
}