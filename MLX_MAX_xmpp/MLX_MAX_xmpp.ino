/* =========================================================
   ESP32 + MLX90614 + MAX30100 + TFT ILI9341 + XPT2046
   Versi: MLX_MAX_xmpp
   - Flow 4 stage (Home → MLX → MAX → Result)
   - Konfigurasi TFT & Touch sama dengan MLX_MAX asli
   - Tambahan: tombol "Kirim" di Stage 4 untuk kirim
     data rekaman ke aplikasi mobile via Openfire (XMPP)
   ========================================================= */

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>

// ---------- WiFi & XMPP config ----------
const char* WIFI_SSID     = "Brillrick";
const char* WIFI_PASSWORD = "mekmekmek";

const char* XMPP_HOST       = "172.20.10.6";          // Host / IP Openfire
const uint16_t XMPP_PORT    = 5222;
const char* XMPP_DOMAIN     = "briel-pc.local";       // Domain XMPP (Openfire)
const char* XMPP_USERNAME   = "esp32";                // Akun XMPP ESP32
const char* XMPP_PASSWORD   = "esp32pass";
const char* XMPP_RESOURCE   = "mlxmax";               // Resource bebas
const char* XMPP_TARGET_JID = "mobile@briel-pc.local";// JID tujuan (Android)

WiFiClient xmppClient;

// ---------- Rotasi / Debug ----------
#define TFT_ROTATION    3
#define TOUCH_ROTATION  ((TFT_ROTATION + 2) & 0x03)

#define USE_TOUCH   1
#define DEBUG_SERIAL 1

// ---------- Resolusi ----------
static const int16_t WIDTH  = 320;
static const int16_t HEIGHT = 240;

// ---------- Display ----------
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#define TFT_CS   5
#define TFT_DC   2
#define TFT_RST  4
#define TFT_SCK  18
#define TFT_MOSI 23
#define TFT_MISO 19

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);

// ---------- Touch ----------
#include <XPT2046_Touchscreen.h>
#define TOUCH_CS  15

#if USE_TOUCH
XPT2046_Touchscreen ts(TOUCH_CS);   // sama seperti MLX_MAX asli (tanpa IRQ)
#endif

int16_t TS_MIN_X = 200,  TS_MAX_X = 3900;
int16_t TS_MIN_Y = 250,  TS_MAX_Y = 3800;

// ---------- Warna ----------
#define ILI9341_DARKGREY 0x7BEF

// ---------- Stage ----------
enum Stage {
  STAGE_HOME = 0,
  STAGE_MLX  = 1,
  STAGE_MAX  = 2,
  STAGE_RESULT = 3
};

Stage stage = STAGE_HOME;
void gotoStage(Stage s);

// ---------- Sensor ----------
#include <Adafruit_MLX90614.h>
#include "MAX30100_PulseOximeter.h"

Adafruit_MLX90614 mlx;
PulseOximeter pox;

bool mlxOK = false, poxOK = false;

float liveTa    = NAN;
float liveTo    = NAN;
float liveHR    = NAN;
float liveSpO2  = NAN;

// ---------- Buffer rekaman ----------
const uint8_t NREC = 15;

struct MlxRow {
  uint32_t tms;
  float Ta, To;
  bool valid;
};

struct MaxRow {
  uint32_t tms;
  float HR, SpO2;
  uint8_t quality;
  bool valid;
};

MlxRow g_mlx[NREC];
MaxRow g_max[NREC];

uint8_t mlxCount = 0;
uint8_t maxCount = 0;

bool mlxRecording = false;
bool maxRecording = false;

// Label dinamis tombol rekam
char labRekamMLX[24] = "Rekam (0/15)";
char labRekamMAX[24] = "Rekam (0/15)";

// Status pengiriman di Stage Result
char lastSendStatus[80] = "Belum mengirim data.";

// ---------- Buttons ----------
struct Btn {
  int16_t x, y, w, h;
  const char* label;
  bool enabled;
};

Btn btnHome_Mulai   = {  90, 170, 140, 40, "Mulai", true };
Btn btnRekamMLX     = {  20, 160, 130, 30, labRekamMLX, true };
Btn btnNextFromMLX  = { 170, 160, 130, 30, "Lanjut", false };
Btn btnRekamMAX     = {  20, 160, 130, 30, labRekamMAX, true };
Btn btnNextFromMAX  = { 170, 160, 130, 30, "Lanjut", false };
Btn btnResultSend   = {  20, 200, 130, 30, "Kirim", true };
Btn btnResultReset  = { 170, 200, 130, 30, "Ulang", true };

// ---------- Timer global ----------
uint32_t tNow        = 0;
uint32_t tPrint      = 0;
uint32_t tSampleMlx  = 0;
uint32_t tSamplePox  = 0;
uint32_t tRecordMlx  = 0;
uint32_t tRecordMax  = 0;

const uint32_t PrintEveryMs   = 1000;
const uint32_t MlxEveryMs     = 300;
const uint32_t PoxEveryMs     = 40;
const uint32_t RecordEveryMs  = 800;

// ---------- Forward declaration ----------
void drawHome();
void drawMlx();
void drawMax();
void drawResult();

void updateMlxLive();
void updateMaxLive();
void handleMLXRecording();
void handleMAXRecording();
void resetAllData();
void handleTouch();
void i2cScan();

void updateSendStatus(const char* msg);
String buildPayloadJson();
bool ensureWiFiConnected(uint32_t timeoutMs);
String base64Encode(const uint8_t* data, size_t len);
String base64Encode(const String &in);
String xmlEscape(const String &in);
bool xmppWaitFor(const char* token, uint32_t timeoutMs);
bool xmppSendMessageOneShot(const String &body);
void sendRecordsToMobile();

// ---------- Touch tools ----------
void spiIdleCSHigh() {
  pinMode(TFT_CS, OUTPUT);   digitalWrite(TFT_CS, HIGH);
  pinMode(TOUCH_CS, OUTPUT); digitalWrite(TOUCH_CS, HIGH);
}

int16_t mapTouchXpx(int16_t rx) { return map(rx, TS_MIN_X, TS_MAX_X, 0, WIDTH); }
int16_t mapTouchYpx(int16_t ry) { return map(ry, TS_MIN_Y, TS_MAX_Y, 0, HEIGHT); }

bool readTouchPx(int16_t &x, int16_t &y) {
#if USE_TOUCH
  if (!ts.touched()) return false;

  long sx = 0, sy = 0;
  int c = 0;
  for (int i = 0; i < 2; i++) {
    if (ts.touched()) {
      TS_Point p = ts.getPoint();
      sx += p.x;
      sy += p.y;
      c++;
    }
  }
  if (!c) return false;

  int16_t rx = sx / c;
  int16_t ry = sy / c;

  x = constrain(mapTouchXpx(rx), 0, WIDTH - 1);
  y = constrain(mapTouchYpx(ry), 0, HEIGHT - 1);
  return true;
#else
  return false;
#endif
}

// ---------- UI helpers ----------
void clearScreen() {
  tft.fillScreen(ILI9341_BLACK);
}

void header(const char* title, uint8_t stNow, uint8_t stTotal) {
  tft.fillRect(0, 0, WIDTH, 32, ILI9341_DARKGREY);
  tft.setTextColor(ILI9341_WHITE, ILI9341_DARKGREY);
  tft.setTextSize(2);
  tft.setCursor(4, 6);
  tft.print(title);

  tft.setTextSize(1);
  tft.setCursor(WIDTH - 60, 10);
  tft.print("Stage ");
  tft.print(stNow);
  tft.print("/");
  tft.print(stTotal);
}

void drawBtn(const Btn &b, uint16_t colFill, uint16_t colBorder, uint16_t colText) {
  uint16_t fill = b.enabled ? colFill : ILI9341_DARKGREY;
  tft.fillRect(b.x, b.y, b.w, b.h, fill);
  tft.drawRect(b.x, b.y, b.w, b.h, colBorder);
  tft.setTextColor(colText, fill);
  tft.setTextSize(1);
  int16_t tx = b.x + 6;
  int16_t ty = b.y + (b.h / 2 - 4);
  tft.setCursor(tx, ty);
  tft.print(b.label);
}

bool inBtn(const Btn &b, int16_t px, int16_t py) {
  if (!b.enabled) return false;
  return (px >= b.x && px < (b.x + b.w) && py >= b.y && py < (b.y + b.h));
}

void drawLabelVal(int16_t x, int16_t y, const char* lab, const char* val) {
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setTextSize(1);
  tft.setCursor(x, y);
  tft.print(lab);
  tft.setCursor(x + 90, y);
  tft.print(val);
}

// Format angka
String fmt1(float v) {
  char b[24];
  if (isnan(v)) snprintf(b, sizeof(b), "--");
  else          snprintf(b, sizeof(b), "%.1f", v);
  return String(b);
}

String fmt0(float v) {
  char b[24];
  if (isnan(v)) snprintf(b, sizeof(b), "--");
  else          snprintf(b, sizeof(b), "%.0f", v);
  return String(b);
}

// ---------- Stage handler ----------
void gotoStage(Stage s) {
  stage = s;
  switch (stage) {
    case STAGE_HOME:   drawHome();   break;
    case STAGE_MLX:    drawMlx();    break;
    case STAGE_MAX:    drawMax();    break;
    case STAGE_RESULT: drawResult(); break;
  }
}

// ---------- Stage Renderer ----------
void drawHome() {
  clearScreen();
  header("Monitoring MLX+MAX", 1, 4);

  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setTextSize(1);
  tft.setCursor(10, 60);
  tft.print("Flow:");
  tft.setCursor(10, 72);
  tft.print("1. Rekam MLX90614 (15 sampel)");
  tft.setCursor(10, 84);
  tft.print("2. Rekam MAX30100  (15 sampel)");
  tft.setCursor(10, 96);
  tft.print("3. Lihat hasil & kirim ke mobile");

  tft.setCursor(10, 120);
  tft.print("Tekan 'Mulai' untuk memulai.");

  drawBtn(btnHome_Mulai, ILI9341_CYAN, ILI9341_BLACK, ILI9341_WHITE);
}

void drawMlx() {
  clearScreen();
  header("Stage 2: MLX90614", 2, 4);

  drawLabelVal(18, 60, "Ta (C):", isnan(liveTa) ? "--" : fmt1(liveTa).c_str());
  drawLabelVal(18, 96, "To (C):", isnan(liveTo) ? "--" : fmt1(liveTo).c_str());

  snprintf(labRekamMLX, sizeof(labRekamMLX), "Rekam (%d/15)", mlxCount);
  drawBtn(btnRekamMLX, ILI9341_ORANGE, ILI9341_BLACK, ILI9341_WHITE);

  btnNextFromMLX.enabled = (mlxCount >= NREC);
  drawBtn(btnNextFromMLX,
          btnNextFromMLX.enabled ? ILI9341_CYAN : ILI9341_DARKGREY,
          ILI9341_BLACK, ILI9341_WHITE);

  tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
  tft.setTextSize(1);
  tft.setCursor(18, 140);
  if (mlxRecording) tft.print("Status: Merekam otomatis 15 sampel...");
  else if (mlxCount >= NREC) tft.print("Status: Rekaman selesai.");
  else tft.print("Status: Siap rekam. Tekan 'Rekam Data'.");
}

void drawMax() {
  clearScreen();
  header("Stage 3: MAX30100", 3, 4);

  drawLabelVal(18, 60, "HR (bpm):",   isnan(liveHR) ? "--" : fmt0(liveHR).c_str());
  drawLabelVal(18, 96, "SpO2 (%):",   isnan(liveSpO2) ? "--" : fmt0(liveSpO2).c_str());

  snprintf(labRekamMAX, sizeof(labRekamMAX), "Rekam (%d/15)", maxCount);
  drawBtn(btnRekamMAX, ILI9341_ORANGE, ILI9341_BLACK, ILI9341_WHITE);

  btnNextFromMAX.enabled = (maxCount >= NREC);
  drawBtn(btnNextFromMAX,
          btnNextFromMAX.enabled ? ILI9341_CYAN : ILI9341_DARKGREY,
          ILI9341_BLACK, ILI9341_WHITE);

  tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
  tft.setTextSize(1);
  tft.setCursor(18, 140);
  if (maxRecording) tft.print("Status: Merekam otomatis 15 sampel...");
  else if (maxCount >= NREC) tft.print("Status: Rekaman selesai.");
  else tft.print("Status: Siap rekam. Tekan 'Rekam Data'.");
}

void drawResult() {
  clearScreen();
  header("Stage 4: Hasil Rekam", 4, 4);

  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setTextSize(1);

  tft.setCursor(4, 48);
  tft.print("MLX (To C)");
  tft.setCursor(170, 48);
  tft.print("MAX (HR / SpO2)");

  for (uint8_t i = 0; i < NREC; i++) {
    int16_t y = 62 + i * 10;
    if (y > 182) break; // jangan tabrak tombol bawah

    tft.setCursor(4, y);
    if (i < mlxCount && g_mlx[i].valid) {
      tft.printf("%2d: %6.2f", i + 1, g_mlx[i].To);
    } else {
      tft.printf("%2d:   --", i + 1);
    }

    tft.setCursor(170, y);
    if (i < maxCount && g_max[i].valid) {
      tft.printf("%2d: %5.1f / %5.1f", i + 1, g_max[i].HR, g_max[i].SpO2);
    } else {
      tft.printf("%2d:   -- / --", i + 1);
    }
  }

  // Tombol Kirim & Ulang
  drawBtn(btnResultSend,  ILI9341_CYAN,   ILI9341_BLACK, ILI9341_WHITE);
  drawBtn(btnResultReset, ILI9341_ORANGE, ILI9341_BLACK, ILI9341_WHITE);

  // Status pengiriman
  tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
  tft.setTextSize(1);
  tft.fillRect(4, 190, WIDTH - 8, 16, ILI9341_BLACK);
  tft.setCursor(4, 190);
  tft.print(lastSendStatus);
}

// ---------- Live update MLX ----------
void updateMlxLive() {
  if (!mlxOK) return;
  if (tNow - tSampleMlx < MlxEveryMs) return;

  tSampleMlx = tNow;
  liveTa = mlx.readAmbientTempC();
  liveTo = mlx.readObjectTempC();

  if (stage == STAGE_MLX) {
    tft.fillRect(18, 60, WIDTH - 36, 16, ILI9341_BLACK);
    tft.fillRect(18, 96, WIDTH - 36, 16, ILI9341_BLACK);
    drawLabelVal(18, 60, "Ta (C):", isnan(liveTa) ? "--" : fmt1(liveTa).c_str());
    drawLabelVal(18, 96, "To (C):", isnan(liveTo) ? "--" : fmt1(liveTo).c_str());
  }
}

// ---------- Live update MAX ----------
void updateMaxLive() {
  if (!poxOK) return;
  if (tNow - tSamplePox < PoxEveryMs) return;
  tSamplePox = tNow;

  // pox.update() dipanggil di loop() agar tetap rutin
  liveHR   = pox.getHeartRate();
  liveSpO2 = pox.getSpO2();

  if (stage == STAGE_MAX) {
    tft.fillRect(18, 60, WIDTH - 36, 16, ILI9341_BLACK);
    tft.fillRect(18, 96, WIDTH - 36, 16, ILI9341_BLACK);
    drawLabelVal(18, 60, "HR (bpm):",   isnan(liveHR) ? "--" : fmt0(liveHR).c_str());
    drawLabelVal(18, 96, "SpO2 (%):",   isnan(liveSpO2) ? "--" : fmt0(liveSpO2).c_str());
  }
}

// ---------- Rekaman otomatis MLX ----------
void handleMLXRecording() {
  if (!(stage == STAGE_MLX && mlxRecording)) return;
  if (mlxCount >= NREC) { mlxRecording = false; return; }

  if (tNow - tRecordMlx < RecordEveryMs) return;
  tRecordMlx = tNow;

  float Ta = liveTa;
  float To = liveTo;

  bool valid = isfinite(Ta) && isfinite(To) &&
               To > -20 && To < 80 &&
               Ta > -40 && Ta < 85;
  if (!valid) return;

  g_mlx[mlxCount] = { millis(), Ta, To, true };
  mlxCount++;

  snprintf(labRekamMLX, sizeof(labRekamMLX), "Rekam (%d/15)", mlxCount);
  drawBtn(btnRekamMLX, ILI9341_ORANGE, ILI9341_BLACK, ILI9341_WHITE);

  btnNextFromMLX.enabled = (mlxCount >= NREC);
  drawBtn(btnNextFromMLX,
          btnNextFromMLX.enabled ? ILI9341_CYAN : ILI9341_DARKGREY,
          ILI9341_BLACK, ILI9341_WHITE);

  tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
  tft.setTextSize(1);
  tft.setCursor(18, 140);
  if (mlxCount >= NREC) tft.print("Status: Rekaman selesai.");
  else                  tft.print("Status: Merekam... ");
}

// ---------- Rekaman otomatis MAX ----------
void handleMAXRecording() {
  if (!(stage == STAGE_MAX && maxRecording)) return;
  if (maxCount >= NREC) { maxRecording = false; return; }

  if (tNow - tRecordMax < RecordEveryMs) return;
  tRecordMax = tNow;

  float HR   = pox.getHeartRate();
  float SPO2 = pox.getSpO2();

  bool valid = isfinite(HR) && isfinite(SPO2) &&
               HR > 30.0f && HR < 220.0f &&
               SPO2 >= 70.0f && SPO2 <= 100.0f;
  if (!valid) return;

  g_max[maxCount] = { millis(), HR, SPO2, 0, true };
  maxCount++;

  snprintf(labRekamMAX, sizeof(labRekamMAX), "Rekam (%d/15)", maxCount);
  drawBtn(btnRekamMAX, ILI9341_ORANGE, ILI9341_BLACK, ILI9341_WHITE);

  btnNextFromMAX.enabled = (maxCount >= NREC);
  drawBtn(btnNextFromMAX,
          btnNextFromMAX.enabled ? ILI9341_CYAN : ILI9341_DARKGREY,
          ILI9341_BLACK, ILI9341_WHITE);

  tft.fillRect(18, 140, WIDTH - 36, 16, ILI9341_BLACK);
  tft.setCursor(18, 140);
  tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
  tft.setTextSize(1);
  if (maxCount >= NREC) tft.print("Status: Rekaman selesai.");
  else                  tft.print("Status: Merekam... ");
}

// ---------- Reset ----------
void resetAllData() {
  mlxCount = 0;
  maxCount = 0;
  mlxRecording = false;
  maxRecording = false;

  liveTa = liveTo = NAN;
  liveHR = liveSpO2 = NAN;

  for (uint8_t i = 0; i < NREC; i++) {
    g_mlx[i] = { 0, 0, 0, false };
    g_max[i] = { 0, 0, 0, 0, false };
  }

  snprintf(labRekamMLX, sizeof(labRekamMLX), "Rekam (0/15)");
  snprintf(labRekamMAX, sizeof(labRekamMAX), "Rekam (0/15)");

  snprintf(lastSendStatus, sizeof(lastSendStatus), "Belum mengirim data.");

  btnNextFromMLX.enabled = false;
  btnNextFromMAX.enabled = false;
}

// ---------- Touch router ----------
uint32_t lastTouchMs = 0;
const uint32_t TOUCH_DEBOUNCE_MS = 150;

void handleTouch() {
  int16_t tx, ty;
  if (!readTouchPx(tx, ty)) return;

  uint32_t now = millis();
  if (now - lastTouchMs < TOUCH_DEBOUNCE_MS) return;
  lastTouchMs = now;

  switch (stage) {
    case STAGE_HOME:
      if (inBtn(btnHome_Mulai, tx, ty)) {
        resetAllData();
        gotoStage(STAGE_MLX);
      }
      break;

    case STAGE_MLX:
      if (inBtn(btnRekamMLX, tx, ty)) {
        if (!mlxRecording && mlxCount < NREC) {
          mlxRecording = true;
          tRecordMlx = 0;
          tft.fillRect(18, 140, WIDTH - 36, 16, ILI9341_BLACK);
          tft.setCursor(18, 140);
          tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
          tft.setTextSize(1);
          tft.print("Status: Merekam otomatis 15 sampel...");
        }
      }
      if (inBtn(btnNextFromMLX, tx, ty) && btnNextFromMLX.enabled) {
        mlxRecording = false;
        gotoStage(STAGE_MAX);
      }
      break;

    case STAGE_MAX:
      if (inBtn(btnRekamMAX, tx, ty)) {
        if (!maxRecording && maxCount < NREC) {
          maxRecording = true;
          tRecordMax = 0;
          tft.fillRect(18, 140, WIDTH - 36, 16, ILI9341_BLACK);
          tft.setCursor(18, 140);
          tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
          tft.setTextSize(1);
          tft.print("Status: Merekam otomatis 15 sampel...");
        }
      }
      if (inBtn(btnNextFromMAX, tx, ty) && btnNextFromMAX.enabled) {
        maxRecording = false;
        gotoStage(STAGE_RESULT);
      }
      break;

    case STAGE_RESULT:
      if (inBtn(btnResultSend, tx, ty)) {
        sendRecordsToMobile();
      } else if (inBtn(btnResultReset, tx, ty)) {
        resetAllData();
        gotoStage(STAGE_HOME);
      }
      break;
  }
}

// ---------- I2C scan (opsional) ----------
void i2cScan() {
  Serial.println("[I2C] Scanning...");
  uint8_t count = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X\n", addr);
      count++;
    }
  }
  if (!count) Serial.println("  (none)");
  Serial.println("[I2C] Done.");
}

// ---------- Status kirim di layar ----------
void updateSendStatus(const char* msg) {
  snprintf(lastSendStatus, sizeof(lastSendStatus), "%s", msg);
  if (stage == STAGE_RESULT) {
    tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
    tft.setTextSize(1);
    tft.fillRect(4, 190, WIDTH - 8, 16, ILI9341_BLACK);
    tft.setCursor(4, 190);
    tft.print(lastSendStatus);
  }
}

// ---------- Build payload JSON ----------
String buildPayloadJson() {
  String s = "{";

  s += "\"src\":\"esp32-mlxmax\",";
  s += "\"mlxCount\":"; s += mlxCount; s += ",";
  s += "\"maxCount\":"; s += maxCount; s += ",";

  s += "\"mlx\":[";
  for (uint8_t i = 0; i < mlxCount; i++) {
    if (i > 0) s += ",";
    s += "{";
    s += "\"i\":";  s += i;                  s += ",";
    s += "\"t\":";  s += g_mlx[i].tms;       s += ",";
    s += "\"Ta\":"; s += String(g_mlx[i].Ta, 1); s += ",";
    s += "\"To\":"; s += String(g_mlx[i].To, 1); s += ",";
    s += "\"v\":";  s += (g_mlx[i].valid ? 1 : 0);
    s += "}";
  }
  s += "],";

  s += "\"max\":[";
  for (uint8_t i = 0; i < maxCount; i++) {
    if (i > 0) s += ",";
    s += "{";
    s += "\"i\":";     s += i;                    s += ",";
    s += "\"t\":";     s += g_max[i].tms;         s += ",";
    s += "\"HR\":";    s += String(g_max[i].HR,   1); s += ",";
    s += "\"SpO2\":";  s += String(g_max[i].SpO2, 1); s += ",";
    s += "\"v\":";     s += (g_max[i].valid ? 1 : 0);
    s += "}";
  }
  s += "]";

  s += "}";
  return s;
}

// ---------- WiFi helper ----------
bool ensureWiFiConnected(uint32_t timeoutMs) {
  if (WiFi.status() == WL_CONNECTED) return true;

  if (DEBUG_SERIAL) {
    Serial.print("[WiFi] Connecting to ");
    Serial.println(WIFI_SSID);
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeoutMs) {
    delay(250);
    if (DEBUG_SERIAL) Serial.print(".");
  }
  if (DEBUG_SERIAL) Serial.println();

  bool ok = (WiFi.status() == WL_CONNECTED);
  if (DEBUG_SERIAL) {
    if (ok) {
      Serial.print("[WiFi] Connected, IP=");
      Serial.println(WiFi.localIP());
    } else {
      Serial.println("[WiFi] Failed to connect.");
    }
  }
  return ok;
}

// ---------- Base64 (SASL PLAIN) ----------
String base64Encode(const uint8_t* data, size_t len) {
  static const char table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  String out;
  if (!data || len == 0) return out;

  out.reserve(((len + 2) / 3) * 4);

  for (size_t i = 0; i < len; i += 3) {
    uint32_t b0 = data[i];
    uint32_t b1 = (i + 1 < len) ? data[i + 1] : 0;
    uint32_t b2 = (i + 2 < len) ? data[i + 2] : 0;
    uint32_t triple = (b0 << 16) | (b1 << 8) | b2;

    out += table[(triple >> 18) & 0x3F];
    out += table[(triple >> 12) & 0x3F];
    if (i + 1 < len) {
      out += table[(triple >> 6) & 0x3F];
    } else {
      out += '=';
    }
    if (i + 2 < len) {
      out += table[triple & 0x3F];
    } else {
      out += '=';
    }
  }

  return out;
}

String base64Encode(const String &in) {
  const uint8_t* data = (const uint8_t*) in.c_str();
  return base64Encode(data, in.length());
}

// ---------- Escape XML ----------
String xmlEscape(const String &in) {
  String out;
  out.reserve(in.length() + 16);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    switch (c) {
      case '&':  out += F("&amp;");  break;
      case '<':  out += F("&lt;");   break;
      case '>':  out += F("&gt;");   break;
      case '\'': out += F("&apos;"); break;
      case '\"': out += F("&quot;"); break;
      default:   out += c;           break;
    }
  }
  return out;
}

// ---------- Tunggu token di stream XMPP ----------
bool xmppWaitFor(const char* token, uint32_t timeoutMs) {
  if (!token) return false;
  String buf;
  uint32_t start = millis();
  while ((millis() - start) < timeoutMs) {
    while (xmppClient.available()) {
      char c = xmppClient.read();
      buf += c;
      if (buf.length() > 512) {
        buf.remove(0, buf.length() - 512);
      }
      if (buf.indexOf(token) >= 0) {
        if (DEBUG_SERIAL) {
          Serial.print("[XMPP] Found token: ");
          Serial.println(token);
        }
        return true;
      }
    }
    delay(10);
  }
  if (DEBUG_SERIAL) {
    Serial.print("[XMPP] Timeout waiting for: ");
    Serial.println(token);
  }
  return false;
}

// ---------- Kirim 1 pesan XMPP ----------
bool xmppSendMessageOneShot(const String &body) {
  if (DEBUG_SERIAL) {
    Serial.println("[XMPP] Starting one-shot send...");
  }

  if (!xmppClient.connect(XMPP_HOST, XMPP_PORT)) {
    if (DEBUG_SERIAL) Serial.println("[XMPP] TCP connect failed.");
    return false;
  }

  xmppClient.setNoDelay(true);

  // Stream pertama
  xmppClient.print(F("<?xml version='1.0'?>"));
  xmppClient.print(F("<stream:stream to='"));
  xmppClient.print(XMPP_DOMAIN);
  xmppClient.print(F("' xmlns='jabber:client' xmlns:stream='http://etherx.jabber.org/streams' version='1.0'>"));

  if (!xmppWaitFor("<stream:features", 8000)) {
    xmppClient.stop();
    return false;
  }

  // SASL PLAIN
  String raw;
  raw += char(0);
  raw += XMPP_USERNAME;
  raw += char(0);
  raw += XMPP_PASSWORD;
  String b64 = base64Encode(raw);

  xmppClient.print(F("<auth xmlns='urn:ietf:params:xml:ns:xmpp-sasl' mechanism='PLAIN'>"));
  xmppClient.print(b64);
  xmppClient.print(F("</auth>"));

  if (!xmppWaitFor("<success", 8000)) {
    xmppClient.stop();
    return false;
  }

  // Stream kedua
  xmppClient.print(F("<stream:stream to='"));
  xmppClient.print(XMPP_DOMAIN);
  xmppClient.print(F("' xmlns='jabber:client' xmlns:stream='http://etherx.jabber.org/streams' version='1.0'>"));

  if (!xmppWaitFor("<stream:features", 8000)) {
    xmppClient.stop();
    return false;
  }

  // Bind resource
  xmppClient.print(F("<iq type='set' id='bind_1'><bind xmlns='urn:ietf:params:xml:ns:xmpp-bind'><resource>"));
  xmppClient.print(XMPP_RESOURCE);
  xmppClient.print(F("</resource></bind></iq>"));

  if (!xmppWaitFor("bind_1", 8000)) {
    xmppClient.stop();
    return false;
  }

  // Session optional
  xmppClient.print(F("<iq to='"));
  xmppClient.print(XMPP_DOMAIN);
  xmppClient.print(F("' type='set' id='sess_1'><session xmlns='urn:ietf:params:xml:ns:xmpp-session'/></iq>"));
  xmppWaitFor("sess_1", 5000);

  // Presence
  xmppClient.print(F("<presence/>"));

  // Body JSON di-escape XML
  String escBody = xmlEscape(body);

  // Kirim message
  xmppClient.print(F("<message from='"));
  xmppClient.print(XMPP_USERNAME);
  xmppClient.print("@");
  xmppClient.print(XMPP_DOMAIN);
  xmppClient.print("/");
  xmppClient.print(XMPP_RESOURCE);
  xmppClient.print(F("' to='"));
  xmppClient.print(XMPP_TARGET_JID);
  xmppClient.print(F("' type='chat'><body>"));
  xmppClient.print(escBody);
  xmppClient.print(F("</body></message>"));

  xmppClient.flush();
  delay(100);

  // Tutup stream
  xmppClient.print(F("</stream:stream>"));
  xmppClient.stop();

  if (DEBUG_SERIAL) {
    Serial.println("[XMPP] Message sent and connection closed.");
  }

  return true;
}

// ---------- Kirim data rekaman ke mobile ----------
void sendRecordsToMobile() {
  if (mlxCount == 0 && maxCount == 0) {
    updateSendStatus("Belum ada data untuk dikirim.");
    return;
  }

  updateSendStatus("Menyiapkan payload...");
  String payload = buildPayloadJson();

  if (DEBUG_SERIAL) {
    Serial.println("[SEND] Payload JSON:");
    Serial.println(payload);
  }

  updateSendStatus("Menghubungkan WiFi...");
  if (!ensureWiFiConnected(15000)) {
    updateSendStatus("Gagal konek WiFi.");
    return;
  }

  updateSendStatus("Login & kirim via XMPP...");
  bool ok = xmppSendMessageOneShot(payload);

  if (ok) updateSendStatus("Berhasil kirim ke mobile.");
  else    updateSendStatus("Gagal kirim ke mobile.");
}

// ---------- setup & loop ----------
void setup() {
  if (DEBUG_SERIAL) {
    Serial.begin(115200);
    delay(150);
    Serial.println("\n[BOOT] MLX_MAX_xmpp");
  }

  SPI.begin(TFT_SCK, TFT_MISO, TFT_MOSI);
  spiIdleCSHigh();

  tft.begin();
  tft.setRotation(TFT_ROTATION);
  tft.fillScreen(ILI9341_BLACK);

#if USE_TOUCH
  ts.begin();
  // kalau di kode asli kamu pakai ts.setRotation(), bisa diaktifkan di sini:
  // ts.setRotation(TOUCH_ROTATION);
#endif

  // I2C MLX & MAX (sesuai MLX_MAX asli)
  Wire.begin(21, 22);

  // Inisialisasi MLX
  mlxOK = mlx.begin();
  if (DEBUG_SERIAL) {
    Serial.print("[MLX] init: ");
    Serial.println(mlxOK ? "OK" : "FAIL");
  }

  // Inisialisasi MAX30100
  if (pox.begin()) {
    poxOK = true;
    pox.setIRLedCurrent(MAX30100_LED_CURR_7_6MA);
  } else {
    poxOK = false;
  }
  if (DEBUG_SERIAL) {
    Serial.print("[MAX] init: ");
    Serial.println(poxOK ? "OK" : "FAIL");
  }

  resetAllData();
  gotoStage(STAGE_HOME);

#if DEBUG_SERIAL
  i2cScan();
#endif
}

void loop() {
  tNow = millis();

  // Update sensor
  updateMlxLive();
  updateMaxLive();

  // update pulse oximeter lib
  if (poxOK) {
    pox.update();
  }

  // Touch + UI
  handleTouch();

  // Rekaman otomatis bila aktif
  handleMLXRecording();
  handleMAXRecording();

  // Debug berkala
  if (DEBUG_SERIAL && (tNow - tPrint >= PrintEveryMs)) {
    tPrint = tNow;
    Serial.printf("[DBG] st=%d MLX(%d) MAX(%d) To=%.1f HR=%.1f SpO2=%.1f\n",
                  stage, mlxCount, maxCount,
                  liveTo, liveHR, liveSpO2);
  }

  delay(5);
}
