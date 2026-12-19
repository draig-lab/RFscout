// CYD Scout - BLE & 802.11 client finder for the ESP32-2432S028R
// "Cheap Yellow Display" (ESP32-WROOM-32, 320x240 TFT, touch, microSD),
// and for the Elecrow CrowPanel 7.0-inch ESP32-S3 board (build flag
// BOARD_CROWPANEL_7: 800x480 RGB panel, GT911 touch, S3 with 8 MB PSRAM).
//
// The CYD build draws in its 320x240 coordinate space. The CrowPanel 7.0
// build draws a native 800x480 layout with native LovyanGFX fonts, so text
// and shapes are not stretched. Touch maps 1:1 to the 800x480 screen.
//
// What it does:
//   - Passive BLE scan (NimBLE): address, type, name, manufacturer ID,
//     TX power, RSSI, average RSSI, peak RSSI, advertisement count.
//   - Passive 2.4 GHz Wi-Fi capture (promiscuous mode, channels 1..13):
//     identifies clients from data and management frames. Shows MAC, vendor
//     hint, probe request SSID, channel, frame count and RSSI.
//   - Locate screen: analog RSSI meter with a moving needle, big signal
//     readout, smoothed "average" RSSI, peak hold, 20-second history graph,
//     rough distance estimate, beeper that speeds up as the signal gets
//     stronger, RGB LED that turns green when close.
//   - Optional CSV log on the microSD card (/rfscout.csv).
//
// The ESP32 has one 2.4 GHz radio, so scanning is time-sliced: 2.5 s of BLE
// scan, then 3.25 s of Wi-Fi capture (13 channels x 250 ms). While the Locate
// screen is open the radio stays on the selected device's technology. For a
// Wi-Fi client or station the radio locks to the device's channel for the
// whole Locate screen, so RSSI updates arrive at frame rate and the analog
// VU meter moves in near real time.
//
// Touch is read with bit-banged SPI so the VSPI bus stays free for the SD
// card. First boot runs a 3-point touch calibration, stored in NVS.

#ifndef BOARD_CROWPANEL_7
#define BOARD_CROWPANEL_7 0
#endif

#include <Arduino.h>
#if BOARD_CROWPANEL_7
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <lgfx/v1/platforms/esp32s3/Panel_RGB.hpp>
#include <lgfx/v1/platforms/esp32s3/Bus_RGB.hpp>
#include <Wire.h>
#include <driver/i2s.h>
#else
#include <TFT_eSPI.h>
#include <XPT2046_Bitbang.h>
#endif
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <math.h>
#include <string.h>

// ---------------------------------------------------------------- pins
#if BOARD_CROWPANEL_7
// Elecrow CrowPanel 7.0 (DIS08070H)
#define PIN_TFT_BL   2        // backlight enable (MT9201 boost)
#define PIN_TOUCH_SDA 19      // GT911 I2C
#define PIN_TOUCH_SCL 20
#define SD_SCK       12
#define SD_MISO      13
#define SD_MOSI      11
#define SD_CS        10
#else
// ESP32-2432S028R (CYD)
#define PIN_TFT_BL   21
#define PIN_LED_R    4
#define PIN_LED_G    16
#define PIN_LED_B    17
#define PIN_SPEAKER  26

#define TOUCH_MOSI   32
#define TOUCH_MISO   39
#define TOUCH_CLK    25
#define TOUCH_CS     33
#define TOUCH_IRQ    36

#define SD_SCK       18
#define SD_MISO      19
#define SD_MOSI      23
#define SD_CS        5
#endif

// ---------------------------------------------------------------- geometry
// Layout values are native pixels for each board. The CrowPanel 7.0 uses its
// own 800x480 layout; the CYD keeps its 320x240 layout.
#if BOARD_CROWPANEL_7
#define SCR_W        800
#define SCR_H        480
#define TOP_H        56
#define LIST_Y       116
#define LIST_X       12
#define LIST_W       700
#define ROW_H        48
#define ROW_BOX_H    46
#define ROWS         6
#define SCROLL_X     724
#define ROW_PAD      10
#define ROW_TEXT_PAD 12
#define ROW_GAP      6
#define ROW_VAL_W    120
#define ROW_SECOND_DY 29
#define ROW_VAL_PEAK_DY 29
#define ROW_RADIUS   8
#define CARD_RADIUS  10
#define BTN_RADIUS   10
#define BOTTOM_Y     412
#define SCAN_BTN_Y   420
#define SCAN_BTN_H   48
#define BTN1_X       16
#define BTN1_W       220
#define BTN2_X       252
#define BTN2_W       280
#define BTN3_X       548
#define BTN3_W       236
#define SCROLL_PAD   2
#define SCROLL_W     64
#define SCROLL_BTN_H 46
#define SCROLL_DN_DY 50
#define SCROLL_R     8
#define SCROLL_TRI_W 16
#define SCROLL_TRI_H 10
#define SCROLL_PAGE_DY 124
#define TAB_Y        8
#define TAB_H        42
#define TAB_SPLIT1   268
#define TAB_SPLIT2   532
#define TOGGLE_X     632
#define TOGGLE_Y     58
#define TOGGLE_W     152
#define TOGGLE_H     48
#define STAT_CX      16
#define STAT_COUNT_Y 58
#define STAT_COUNT_FONT 2
#define STAT_COUNT_CLR_Y 56
#define STAT_COUNT_CLR_H 36
#define STAT_RADIO_Y 94
#define STAT_RADIO_CLR_Y 94
#define STAT_RADIO_CLR_H 20
#define STAT_LEFT_W  620
#define EMPTY_CX     368
#define EMPTY_Y1     230
#define EMPTY_Y2     276
#define BACK_X       12
#define BACK_Y       8
#define BACK_W       136
#define BACK_H       42
#define BEEP_X       16
#define BEEP_Y       420
#define BEEP_W       190
#define BEEP_H       52
#define LOC_BOTTOM_Y 416
#define LOC_HDR_H    80
#define LOC_HDR_X    20
#define LOC_HDR_Y1   60
#define LOC_HDR_Y2   96
#define LOC_HDR_Y3   114
#define SIG_CLEAR_Y  140
#define SIG_CLEAR_H  204
#define SIG_RX       20
#define SIG_RSSI_Y   150
#define SIG_DBM_DX   104
#define SIG_DBM_Y    162
#define SIG_PROX_Y   208
#define SIG_DIST_Y   250
#define SIG_AVG_Y    292
#define SIG_SEEN_Y   316
#define SIG_NODEV_X  220
#define SIG_NODEV_Y  240
#else
#define SCR_W        320
#define SCR_H        240
#define TOP_H        30
#define LIST_Y       54
#define LIST_X       6
#define LIST_W       284
#define ROW_H        28
#define ROW_BOX_H    27
#define ROWS         5
#define SCROLL_X     294
#define ROW_PAD      6
#define ROW_TEXT_PAD 6
#define ROW_GAP      2
#define ROW_VAL_W    52
#define ROW_SECOND_DY 16
#define ROW_VAL_PEAK_DY 16
#define ROW_RADIUS   5
#define CARD_RADIUS  5
#define BTN_RADIUS   6
#define BOTTOM_Y     194
#define SCAN_BTN_Y   199
#define SCAN_BTN_H   34
#define BTN1_X       8
#define BTN1_W       96
#define BTN2_X       110
#define BTN2_W       104
#define BTN3_X       220
#define BTN3_W       92
#define SCROLL_PAD   0
#define SCROLL_W     22
#define SCROLL_BTN_H 26
#define SCROLL_DN_DY 30
#define SCROLL_R     5
#define SCROLL_TRI_W 6
#define SCROLL_TRI_H 5
#define SCROLL_PAGE_DY 68
#define TAB_Y        3
#define TAB_H        23
#define TAB_SPLIT1   108
#define TAB_SPLIT2   212
#define TOGGLE_X     228
#define TOGGLE_Y     32
#define TOGGLE_W     86
#define TOGGLE_H     19
#define STAT_CX      8
#define STAT_COUNT_Y 33
#define STAT_COUNT_FONT 1
#define STAT_COUNT_CLR_Y 32
#define STAT_COUNT_CLR_H 10
#define STAT_RADIO_Y 43
#define STAT_RADIO_CLR_Y 42
#define STAT_RADIO_CLR_H 12
#define STAT_LEFT_W  224
#define EMPTY_CX     146
#define EMPTY_Y1     100
#define EMPTY_Y2     122
#define BACK_X       6
#define BACK_Y       4
#define BACK_W       54
#define BACK_H       22
#define BEEP_X       8
#define BEEP_Y       208
#define BEEP_W       100
#define BEEP_H       28
#define LOC_BOTTOM_Y 206
#define LOC_HDR_H    48
#define LOC_HDR_X    10
#define LOC_HDR_Y1   36
#define LOC_HDR_Y2   54
#define LOC_HDR_Y3   65
#define SIG_CLEAR_Y  78
#define SIG_CLEAR_H  90
#define SIG_RX       10
#define SIG_RSSI_Y   80
#define SIG_DBM_DX   72
#define SIG_DBM_Y    90
#define SIG_PROX_Y   112
#define SIG_DIST_Y   130
#define SIG_AVG_Y    148
#define SIG_SEEN_Y   157
#define SIG_NODEV_X  84
#define SIG_NODEV_Y  118
#endif
// Live RSSI value column at the right side of each list row. Static row text
// is cut to the left of it, so value-only redraws never touch the name/MAC.
#define ROW_VAL_X    (LIST_X + LIST_W - ROW_PAD - ROW_VAL_W)
#define ROW_TEXT_W   (ROW_VAL_X - ROW_GAP - (LIST_X + ROW_TEXT_PAD))

// ---------------------------------------------------------------- colours
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

static const uint16_t C_BG      = RGB565(10, 14, 24);
static const uint16_t C_TOPBAR  = RGB565(16, 22, 36);
static const uint16_t C_CARD    = RGB565(26, 34, 52);
static const uint16_t C_EDGE    = RGB565(52, 70, 96);
static const uint16_t C_TRACK   = RGB565(38, 48, 68);
static const uint16_t C_TEXT    = RGB565(235, 240, 248);
static const uint16_t C_MUTED   = RGB565(130, 150, 175);
static const uint16_t C_ACCENT  = RGB565(0, 180, 216);
static const uint16_t C_AMBER   = RGB565(255, 170, 0);
static const uint16_t C_GREEN   = RGB565(60, 200, 120);
static const uint16_t C_RED     = RGB565(230, 80, 80);
static const uint16_t C_DARK    = RGB565(8, 12, 24);

// ---------------------------------------------------------------- radio timing
#define BLE_PHASE_MS   2500
#define WIFI_PHASE_MS  3250
#define HOP_MS         250
#define CH_MIN         1
#define CH_MAX         13

// ---------------------------------------------------------------- tables
#define MAX_BLE        40
#define MAX_WIFI       40
#define NAME_LEN       20
#define SSID_LEN       20

#define HIST_N         80      // 80 samples x 250 ms = 20 s
#define HIST_MS        250
#define METER_REFRESH_MS 100   // analog VU meter needle update rate (10 Hz)

// ---------------------------------------------------------------- display
#if BOARD_CROWPANEL_7
// LovyanGFX RGB565 panel, framebuffer in PSRAM.
class CrowLGFX : public lgfx::LGFX_Device {
  lgfx::Bus_RGB   _bus;
  lgfx::Panel_RGB _panel;
public:
  CrowLGFX() {
    auto pc = _panel.config();
    pc.memory_width  = 800;
    pc.memory_height = 480;
    pc.panel_width   = 800;
    pc.panel_height  = 480;
    pc.offset_x = 0;
    pc.offset_y = 0;
    _panel.config(pc);

    auto pd = _panel.config_detail();
    pd.use_psram = 1;
    _panel.config_detail(pd);

    auto bc = _bus.config();
    bc.panel = &_panel;
    // Data order from Elecrow's LGFX class: B0..B4, G0..G5, R0..R4
    bc.pin_d0  = 15;
    bc.pin_d1  = 7;
    bc.pin_d2  = 6;
    bc.pin_d3  = 5;
    bc.pin_d4  = 4;
    bc.pin_d5  = 9;
    bc.pin_d6  = 46;
    bc.pin_d7  = 3;
    bc.pin_d8  = 8;
    bc.pin_d9  = 16;
    bc.pin_d10 = 1;
    bc.pin_d11 = 14;
    bc.pin_d12 = 21;
    bc.pin_d13 = 47;
    bc.pin_d14 = 48;
    bc.pin_d15 = 45;
    bc.pin_pclk    = 0;
    bc.pin_hsync   = 39;
    bc.pin_vsync   = 40;
    bc.pin_henable = 41;
    bc.freq_write  = 15000000;   // start at 15 MHz
    bc.hsync_polarity    = 0;
    bc.hsync_front_porch = 40;
    bc.hsync_pulse_width = 48;
    bc.hsync_back_porch  = 40;
    bc.vsync_polarity    = 0;
    bc.vsync_front_porch = 1;
    bc.vsync_pulse_width = 31;
    bc.vsync_back_porch  = 13;
    bc.pclk_active_neg = 1;
    bc.de_idle_high    = 0;
    bc.pclk_idle_high  = 0;
    _bus.config(bc);
    _panel.setBus(&_bus);
    setPanel(&_panel);
  }
};

// TFT_eSPI-like wrapper. Coordinates are native 800x480 pixels and fonts are
// native LovyanGFX fonts at size 1.0, so nothing is scaled or stretched.
#define TL_DATUM 0
#define TR_DATUM 2
#define MC_DATUM 4

class LcdDev {
  CrowLGFX g;
  static int X(int x) { return x; }
  static int Y(int y) { return y; }
public:
  void init() { g.init(); }
  void setRotation(int) {}
  void fillScreen(uint16_t c) { g.fillScreen(c); }
  void fillRect(int x, int y, int w, int h, uint16_t c) {
    g.fillRect(X(x), Y(y), X(x + w) - X(x), Y(y + h) - Y(y), c);
  }
  void fillRoundRect(int x, int y, int w, int h, int r, uint16_t c) {
    g.fillRoundRect(X(x), Y(y), X(x + w) - X(x), Y(y + h) - Y(y), Y(r), c);
  }
  void drawRoundRect(int x, int y, int w, int h, int r, uint16_t c) {
    g.drawRoundRect(X(x), Y(y), X(x + w) - X(x), Y(y + h) - Y(y), Y(r), c);
  }
  void fillTriangle(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c) {
    g.fillTriangle(X(x0), Y(y0), X(x1), Y(y1), X(x2), Y(y2), c);
  }
  void fillCircle(int x, int y, int r, uint16_t c) { g.fillCircle(X(x), Y(y), r, c); }
  void drawCircle(int x, int y, int r, uint16_t c) { g.drawCircle(X(x), Y(y), r, c); }
  void drawFastHLine(int x, int y, int w, uint16_t c) {
    g.drawFastHLine(X(x), Y(y), X(x + w) - X(x), c);
  }
  void drawFastVLine(int x, int y, int h, uint16_t c) {
    g.drawFastVLine(X(x), Y(y), Y(y + h) - Y(y), c);
  }
  void drawLine(int x0, int y0, int x1, int y1, uint16_t c) {
    g.drawLine(X(x0), Y(y0), X(x1), Y(y1), c);
  }
  // font 1 = 16 px, font 2 = 32 px, font 4 = fixed 24x48 px (digits/title)
  void setTextFont(uint8_t f) {
    if (f == 1) g.setFont(&fonts::Font2);
    else if (f == 2) g.setFont(&fonts::Font4);
    else g.setFont(&fonts::AsciiFont24x48);
    g.setTextSize(1.0f);
  }
  void setTextColor(uint16_t fg) { g.setTextColor(fg); }
  void setTextDatum(int d) {
    g.setTextDatum(d == TL_DATUM ? top_left : (d == TR_DATUM ? top_right : middle_center));
  }
  void drawString(const char* s, int x, int y) { g.drawString(s, X(x), Y(y)); }
  uint16_t textWidth(const char* s) { return (uint16_t)g.textWidth(s); }
};

LcdDev tft;
SPIClass sdSPI(FSPI);
#else
TFT_eSPI tft = TFT_eSPI();
XPT2046_Bitbang ts(TOUCH_MOSI, TOUCH_MISO, TOUCH_CLK, TOUCH_CS, SCR_W, SCR_H);
SPIClass sdSPI(VSPI);
#endif
Preferences prefs;
portMUX_TYPE devMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------------------------------------------------------- device records
struct BleDev {
  uint8_t  mac[6];
  uint8_t  addrType;   // 0 public, 1 random, 2 public id, 3 random id
  int8_t   rssi;
  int8_t   peak;
  float    filt;
  int16_t  txPower;    // -127 = not advertised
  uint16_t mfgId;      // 0xFFFF = none
  uint32_t advCount;
  uint32_t lastMs;
  char     name[NAME_LEN + 1];
};

struct WifiDev {
  uint8_t  mac[6];
  uint8_t  bssid[6];
  uint8_t  ch;
  int8_t   rssi;
  int8_t   peak;
  float    filt;
  uint32_t frames;
  uint32_t lastMs;
  bool     isProbe;
  bool     isData;
  char     probe[SSID_LEN + 1];
};

BleDev  bleDevs[MAX_BLE];
int     bleCount = 0;
WifiDev wifiClients[MAX_WIFI];
int     wifiClientCount = 0;
WifiDev wifiStations[MAX_WIFI];
int     wifiStationCount = 0;

// Access points learned from beacon frames: BSSID -> SSID
#define MAX_AP 32
struct ApInfo {
  uint8_t  bssid[6];
  char     ssid[SSID_LEN + 1];
  uint8_t  ch;
  int8_t   rssi;
  uint32_t lastMs;
};
ApInfo aps[MAX_AP];
int    apCount = 0;

struct ListItem {
  uint8_t mac[6];
  int8_t  rssi;
  uint8_t kind;   // 1 BLE, 2 Wi-Fi client, 3 Wi-Fi station
};
ListItem items[MAX_BLE];
int itemCount = 0;

// What one list row shows on screen. The static frame (card, border, name,
// MAC, vendor, channel text) is drawn once, when the device first appears in
// the row. Only the live value column (rssi/peak/colour) refreshes after that.
struct RowView {
  bool     used;
  uint8_t  kind;
  uint8_t  mac[6];
  char     primary[32];
  char     secondary[56];
  uint16_t tcol;
  int      rssi;
  int      peak;
  uint16_t col;
};

// ---------------------------------------------------------------- app state
enum Screen : uint8_t { SCR_SCAN, SCR_LOCATE, SCR_CALIB };
enum RadioPhase : uint8_t { RP_IDLE, RP_BLE, RP_WIFI };

Screen screen = SCR_SCAN;
Screen calReturn = SCR_SCAN;

bool scanBle = true;
bool scanWifi = true;
int  scanTab = 0;      // 0 BLE, 1 802.11 clients, 2 802.11 stations
int  scanPage = 0;
bool paused = false;

uint8_t selKind = 0;   // 0 none, 1 BLE, 2 Wi-Fi client, 3 Wi-Fi station
uint8_t selMac[6] = {0};

uint8_t ownMac[6] = {0};

// radio state
RadioPhase phase = RP_IDLE;
bool     bleActive = false;
bool     wifiActive = false;
uint32_t phaseStartMs = 0;
uint32_t lastHopMs = 0;
uint8_t  hopCh = 0;
bool     wifiLocked = false;
uint8_t  lockedCh = 0;

// locate screen
int8_t   hist[HIST_N];
uint8_t  histCount = 0, histHead = 0;
uint32_t lastHistMs = 0, lastLocDraw = 0, lastLocHeader = 0;
// analog meter state
float    meterVal = -100.0f, meterPeak = -100.0f;       // needle, peak marker
float    meterShown = -100.0f, meterPeakShown = -100.0f; // last drawn values
uint32_t meterPeakMs = 0, lastMeterMs = 0;
bool     meterDrawn = false;
bool     beepOn = false;
uint32_t beepNextMs = 0, beepOffMs = 0;

// SD logging
bool     sdReady = false;
bool     logEnabled = false;
uint32_t logLastMs = 0;
uint32_t logRows = 0;

// scan screen timers
#define LIST_REFRESH_MS    1000  // RSSI value column refresh
#define LIST_CHECK_MS      200   // check for new devices and list changes
#define STATUS_REFRESH_MS  500
#define LOCATE_REFRESH_MS  1000
uint32_t lastScanDraw = 0;
uint32_t lastScanCheck = 0;
uint32_t lastScanStatus = 0;
bool     listDirty = true;
char     toast[32] = "";
uint32_t toastUntil = 0;

// scan screen screen-state caches (draw only what changed)
RowView  rowView[ROWS];
bool     rowsShown = false;
int8_t   emptyKeyShown = -1;
char     scanCountText[44] = "";
uint16_t scanCountCol = 0;
char     scanRadioText[28] = "";
uint16_t scanRadioCol = 0;
int      scanToggleShown = -1;
char     scrollShown[16] = "";

// touch
struct TouchState {
  bool down = false;
  bool justPressed = false;
  bool justReleased = false;
  int x = -1;
  int y = -1;
  uint16_t z = 0;
  uint16_t rawX = 0;
  uint16_t rawY = 0;
};
TouchState touch;

// calibration: screen = k * rawAxis + c (axes may be swapped)
bool  calValid = false;
bool  calSwap  = false;
float calKx = 0, calCx = 0, calKy = 0, calCy = 0;
int   calStep = 0;
uint16_t calRawX[3] = {0, 0, 0};
uint16_t calRawY[3] = {0, 0, 0};
bool  calWaitRelease = false;

// ---------------------------------------------------------------- forward declarations
void setScreen(Screen s);
void startCalibration(Screen returnTo);
void handleBleAdv(NimBLEAdvertisedDevice* d);
void wifiSniffer(void* buf, wifi_promiscuous_pkt_type_t type);
BleDev*  findBle(const uint8_t* mac);
WifiDev* findWifi(uint8_t kind, const uint8_t* mac);
WifiDev* findWifiIn(WifiDev* arr, int count, const uint8_t* mac);
const char* tabName(int t);
static bool isZeroAddr(const uint8_t* a);
const char* apSsidFor(const uint8_t* bssid);
void apLearn(const uint8_t* bssid, const char* ssid, uint8_t ch, int8_t rssi, uint32_t now);
void applyLocateLed();
void setLedOff();
void toggleBleScan();
void toggleWifiScan();
void selectTab(int t);

// ---------------------------------------------------------------- small helpers
void drawTextTL(const char* s, int x, int y, uint8_t font, uint16_t fg) {
  tft.setTextFont(font);
  tft.setTextColor(fg);
  tft.setTextDatum(TL_DATUM);
  tft.drawString(s, x, y);
}

void drawTextTR(const char* s, int xRight, int y, uint8_t font, uint16_t fg) {
  tft.setTextFont(font);
  tft.setTextColor(fg);
  tft.setTextDatum(TR_DATUM);
  tft.drawString(s, xRight, y);
}

void drawTextMC(const char* s, int x, int y, uint8_t font, uint16_t fg) {
  tft.setTextFont(font);
  tft.setTextColor(fg);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(s, x, y);
}

void drawButton(int x, int y, int w, int h, const char* label, uint16_t fill, uint16_t ink) {
  tft.fillRoundRect(x, y, w, h, BTN_RADIUS, fill);
  tft.drawRoundRect(x, y, w, h, BTN_RADIUS, C_EDGE);
  drawTextMC(label, x + w / 2, y + h / 2, 2, ink);
}

uint16_t rssiColor(int rssi) {
  if (rssi > -60) return C_GREEN;
  if (rssi > -75) return C_AMBER;
  return C_RED;
}

void macToStr(const uint8_t* m, char* out) {
  snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

bool macFromString(const char* s, uint8_t* out) {
  int n = 0;
  while (*s && n < 6) {
    int hi = hexVal(*s++);
    if (hi < 0) return false;
    int lo = hexVal(*s++);
    if (lo < 0) return false;
    out[n++] = (uint8_t)((hi << 4) | lo);
    if (*s == ':' || *s == '-') s++;
  }
  return n == 6;
}

bool isRandomMac(const uint8_t* m) {
  return (m[0] & 0x02) != 0;
}

// ---------------------------------------------------------------- identity hints
// OUI and Bluetooth manufacturer tables are generated (sorted, binary search).
#include "identity_tables.h"

const char* ouiLookup(const uint8_t* mac) {
  int lo = 0, hi = OUI_COUNT - 1;
  while (lo <= hi) {
    int mid = (lo + hi) / 2;
    int c = memcmp(mac, ouiTable[mid].oui, 3);
    if (c == 0) return ouiTable[mid].name;
    if (c < 0) hi = mid - 1;
    else lo = mid + 1;
  }
  return nullptr;
}

const char* mfgLookup(uint16_t id) {
  int lo = 0, hi = MFG_COUNT - 1;
  while (lo <= hi) {
    int mid = (lo + hi) / 2;
    if (mfgTable[mid].id == id) return mfgTable[mid].name;
    if (id < mfgTable[mid].id) hi = mid - 1;
    else lo = mid + 1;
  }
  return nullptr;
}

// Known BLE device names (lower-case substrings) -> brand. Used when the
// address is random and the OUI lookup gives nothing.
struct NameHint { const char* key; const char* brand; };
static const NameHint nameHintTable[] = {
  {"airpods", "Apple"}, {"airtag", "Apple"}, {"beats", "Apple"}, {"iphone", "Apple"},
  {"ipad", "Apple"}, {"macbook", "Apple"}, {"apple", "Apple"},
  {"galaxy", "Samsung"}, {"smarttag", "Samsung"},
  {"pixel", "Google"}, {"nest", "Google"}, {"chromecast", "Google"},
  {"surface", "Microsoft"}, {"xbox", "Microsoft"},
  {"echo", "Amazon"}, {"alexa", "Amazon"}, {"fire tv", "Amazon"}, {"kindle", "Amazon"},
  {"roku", "Roku"}, {"sonos", "Sonos"}, {"bose", "Bose"}, {"jbl", "JBL"}, {"harman", "Harman"},
  {"jabra", "Jabra"}, {"sennheiser", "Sennheiser"}, {"marshall", "Marshall"},
  {"skullcandy", "Skullcandy"}, {"shokz", "Shokz"}, {"soundcore", "Anker"}, {"anker", "Anker"},
  {"garmin", "Garmin"}, {"fitbit", "Fitbit"}, {"polar", "Polar"}, {"wahoo", "Wahoo"},
  {"suunto", "Suunto"}, {"coros", "Coros"}, {"amazfit", "Amazfit"},
  {"mi band", "Xiaomi"}, {"xiaomi", "Xiaomi"}, {"redmi", "Xiaomi"}, {"poco", "Xiaomi"},
  {"tile", "Tile"}, {"chipolo", "Chipolo"}, {"oura", "Oura"}, {"whoop", "Whoop"},
  {"dexcom", "Dexcom"}, {"withings", "Withings"}, {"netatmo", "Netatmo"},
  {"ecobee", "Ecobee"}, {"honeywell", "Honeywell"}, {"wyze", "Wyze"}, {"tuya", "Tuya"},
  {"shelly", "Shelly"}, {"sonoff", "Sonoff"}, {"aqara", "Aqara"}, {"lifx", "LIFX"},
  {"nanoleaf", "Nanoleaf"}, {"govee", "Govee"}, {"philips hue", "Philips"}, {"ikea", "IKEA"},
  {"lutron", "Lutron"}, {"somfy", "Somfy"}, {"twinkly", "Twinkly"},
  {"nintendo", "Nintendo"}, {"playstation", "PlayStation"}, {"dualsense", "PlayStation"},
  {"dualshock", "PlayStation"}, {"steam", "Valve"}, {"valve", "Valve"},
  {"tesla", "Tesla"}, {"bmw", "BMW"}, {"toyota", "Toyota"}, {"ford", "Ford"},
  {"hyundai", "Hyundai"}, {"volvo", "Volvo"}, {"mercedes", "Mercedes"}, {"audi", "Audi"},
  {"gopro", "GoPro"}, {"dji", "DJI"}, {"hikvision", "Hikvision"}, {"dahua", "Dahua"},
  {"reolink", "Reolink"}, {"bravia", "Sony"}, {"sony", "Sony"}, {"webos", "LG"},
  {"huawei", "Huawei"}, {"honor", "Honor"}, {"oneplus", "OnePlus"}, {"oppo", "Oppo"},
  {"realme", "Realme"}, {"nothing", "Nothing"},
  {"logitech", "Logitech"}, {"razer", "Razer"}, {"corsair", "Corsair"},
  {"tp-link", "TP-Link"}, {"tplink", "TP-Link"}, {"netgear", "Netgear"},
  {"d-link", "D-Link"}, {"linksys", "Linksys"}, {"ubiquiti", "Ubiquiti"}, {"eero", "eero"},
  {"raspberry", "Raspberry Pi"}, {"arduino", "Arduino"}, {"esp32", "Espressif"},
  {"esp8266", "Espressif"}, {"canon", "Canon"}, {"epson", "Epson"}, {"brother", "Brother"},
  {"jvc", "JVC"}, {"pioneer", "Pioneer"}, {"kenwood", "Kenwood"}, {"yamaha", "Yamaha"},
  {"denon", "Denon"}, {"onkyo", "Onkyo"}, {"bluesound", "Bluesound"},
  {"simplisafe", "SimpliSafe"}, {"august", "August"}, {"yale", "Yale"},
  {"schlage", "Schlage"}, {"kwikset", "Kwikset"}, {"liftmaster", "LiftMaster"},
  {"myq", "LiftMaster"}, {"tcl", "TCL"}, {"hisense", "Hisense"}, {"vizio", "Vizio"},
};
#define NAME_HINT_COUNT (int)(sizeof(nameHintTable) / sizeof(nameHintTable[0]))

const char* nameHint(const char* name) {
  if (!name || !name[0]) return nullptr;
  char low[NAME_LEN + 1];
  int n = 0;
  for (; name[n] && n < NAME_LEN; n++) {
    char c = name[n];
    low[n] = (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;
  }
  low[n] = 0;
  for (int i = 0; i < NAME_HINT_COUNT; i++) {
    if (strstr(low, nameHintTable[i].key)) return nameHintTable[i].brand;
  }
  return nullptr;
}

// ---------------------------------------------------------------- table lookup
BleDev* findBle(const uint8_t* mac) {
  for (int i = 0; i < bleCount; i++)
    if (memcmp(bleDevs[i].mac, mac, 6) == 0) return &bleDevs[i];
  return nullptr;
}

WifiDev* findWifiIn(WifiDev* arr, int count, const uint8_t* mac) {
  for (int i = 0; i < count; i++)
    if (memcmp(arr[i].mac, mac, 6) == 0) return &arr[i];
  return nullptr;
}

// kind 2 = 802.11 clients, kind 3 = 802.11 stations
WifiDev* findWifi(uint8_t kind, const uint8_t* mac) {
  if (kind == 3) return findWifiIn(wifiStations, wifiStationCount, mac);
  return findWifiIn(wifiClients, wifiClientCount, mac);
}

const char* tabName(int t) {
  if (t == 0) return "BLE";
  if (t == 1) return "802.11 STA";
  return "802.11 AP";
}

// Returns the AP SSID for a BSSID, or nullptr if no beacon was seen yet.
const char* apSsidFor(const uint8_t* bssid) {
  if (!bssid || isZeroAddr(bssid)) return nullptr;
  for (int i = 0; i < apCount; i++) {
    if (memcmp(aps[i].bssid, bssid, 6) == 0)
      return aps[i].ssid[0] ? aps[i].ssid : nullptr;
  }
  return nullptr;
}

void apLearn(const uint8_t* bssid, const char* ssid, uint8_t ch, int8_t rssi, uint32_t now) {
  if (!bssid || isZeroAddr(bssid) || !ssid || !ssid[0]) return;
  portENTER_CRITICAL(&devMux);
  ApInfo* a = nullptr;
  for (int i = 0; i < apCount; i++)
    if (memcmp(aps[i].bssid, bssid, 6) == 0) { a = &aps[i]; break; }
  if (!a && apCount < MAX_AP) {
    a = &aps[apCount++];
    memset(a, 0, sizeof(*a));
    memcpy(a->bssid, bssid, 6);
  }
  if (a) {
    if (strncmp(a->ssid, ssid, SSID_LEN) != 0) {
      strncpy(a->ssid, ssid, SSID_LEN);
      a->ssid[SSID_LEN] = 0;
    }
    a->ch = ch;
    a->rssi = rssi;
    a->lastMs = now;
  }
  portEXIT_CRITICAL(&devMux);
}

// ---------------------------------------------------------------- BLE callback
class BleAdvCallbacks : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* d) override { handleBleAdv(d); }
};

void handleBleAdv(NimBLEAdvertisedDevice* d) {
  uint8_t mac[6];
  std::string astr = d->getAddress().toString();
  if (!macFromString(astr.c_str(), mac)) return;

  int8_t rssi = (int8_t)d->getRSSI();
  uint8_t atype = d->getAddress().getType();
  char name[NAME_LEN + 1] = {0};
  if (d->haveName()) {
    std::string n = d->getName();
    strncpy(name, n.c_str(), NAME_LEN);
    name[NAME_LEN] = 0;
  }
  uint16_t mfg = 0xFFFF;
  if (d->haveManufacturerData()) {
    std::string md = d->getManufacturerData();
    if (md.size() >= 2)
      mfg = (uint16_t)(uint8_t)md[0] | ((uint16_t)(uint8_t)md[1] << 8);
  }
  int16_t tx = -127;
  if (d->haveTXPower()) tx = (int16_t)d->getTXPower();

  uint32_t now = millis();
  bool isNew = false;
  bool gotName = false;

  portENTER_CRITICAL(&devMux);
  BleDev* dev = findBle(mac);
  if (!dev && bleCount < MAX_BLE) {
    dev = &bleDevs[bleCount++];
    memset(dev, 0, sizeof(*dev));
    memcpy(dev->mac, mac, 6);
    dev->addrType = atype;
    dev->rssi = rssi;
    dev->peak = rssi;
    dev->filt = (float)rssi;
    dev->txPower = tx;
    dev->mfgId = mfg;
    if (name[0]) { strncpy(dev->name, name, NAME_LEN); dev->name[NAME_LEN] = 0; }
    dev->advCount = 1;
    dev->lastMs = now;
    isNew = true;
    gotName = (name[0] != 0);
  } else if (dev) {
    dev->rssi = rssi;
    if (rssi > dev->peak) dev->peak = rssi;
    dev->filt = dev->filt * 0.65f + (float)rssi * 0.35f;
    dev->advCount++;
    dev->lastMs = now;
    if (name[0] && strcmp(dev->name, name) != 0) {
      strncpy(dev->name, name, NAME_LEN);
      dev->name[NAME_LEN] = 0;
      gotName = true;
    }
    if (mfg != 0xFFFF) dev->mfgId = mfg;
    if (tx != -127) dev->txPower = tx;
    dev->addrType = atype;
  }
  portEXIT_CRITICAL(&devMux);

  if (isNew) {
    char ms[18];
    macToStr(mac, ms);
    Serial.printf("NEW BLE %s  rssi=%d  %s  type=%s\n", name[0] ? name : "(no name)", rssi, ms,
                  (atype == 0 || atype == 2) ? "public" : "random");
  } else if (gotName) {
    char ms[18];
    macToStr(mac, ms);
    Serial.printf("BLE NAME %s  %s\n", name, ms);
  }
}

// ---------------------------------------------------------------- Wi-Fi sniffer
static bool isZeroAddr(const uint8_t* a) {
  for (int i = 0; i < 6; i++) if (a[i]) return false;
  return true;
}

void wifiSniffer(void* buf, wifi_promiscuous_pkt_type_t type) {
  (void)type;
  const wifi_promiscuous_pkt_t* pkt = (const wifi_promiscuous_pkt_t*)buf;
  const uint8_t* p = pkt->payload;
  int len = pkt->rx_ctrl.sig_len;
  if (len < 24) return;

  uint16_t fc = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
  uint8_t ftype = (fc >> 2) & 3;
  uint8_t subtype = (fc >> 4) & 0xF;
  const uint8_t* client = nullptr;
  const uint8_t* bssid = nullptr;
  bool isProbe = false, isData = false;
  const uint8_t* ssidPtr = nullptr;
  uint8_t ssidLen = 0;

  if (ftype == 0 && subtype == 8) {
    // Beacon: learn the access point name (SSID) for its BSSID (addr3).
    const uint8_t* ap = p + 16;
    if (isZeroAddr(ap)) return;
    int end = len - 4;
    if (end > len) end = len;
    int o = 36;   // 24 byte header + 12 byte fixed beacon fields
    while (o + 2 <= end) {
      uint8_t id = p[o], l = p[o + 1];
      if (o + 2 + l > end) break;
      if (id == 0) {
        if (l > 0) {
          char bs[SSID_LEN + 1] = {0};
          uint8_t n = l > SSID_LEN ? SSID_LEN : l;
          for (uint8_t i = 0; i < n; i++) {
            uint8_t c = p[o + 2 + i];
            bs[i] = (c >= 0x20 && c <= 0x7E) ? (char)c : '.';
          }
          bs[n] = 0;
          apLearn(ap, bs, pkt->rx_ctrl.channel, pkt->rx_ctrl.rssi, millis());
        }
        break;
      }
      o += 2 + l;
    }
    return;
  }

  if (ftype == 0) {
    // Management: keep frames where addr2 is the client (STA)
    if (!(subtype == 0 || subtype == 2 || subtype == 4 || subtype == 10 ||
          subtype == 11 || subtype == 12 || subtype == 13)) return;
    client = p + 10;      // addr2 = transmitter
    bssid = p + 16;       // addr3
    if (subtype == 4) {
      isProbe = true;
      int end = len - 4;
      if (end > len) end = len;
      int o = 24;
      while (o + 2 <= end) {
        uint8_t id = p[o], l = p[o + 1];
        if (o + 2 + l > end) break;
        if (id == 0) { ssidPtr = p + o + 2; ssidLen = l; break; }
        o += 2 + l;
      }
    }
  } else if (ftype == 2) {
    // Data: ToDS / FromDS decide which address is the client (STA)
    bool toDs = (fc & 0x0100) != 0;
    bool fromDs = (fc & 0x0200) != 0;
    if (toDs && !fromDs)      { client = p + 10; bssid = p + 16; }
    else if (!toDs && fromDs) { client = p + 4;  bssid = p + 10; }
    else if (!toDs && !fromDs){ client = p + 10; bssid = p + 16; }
    else return; // WDS (4 address) frames are rare; skip them
    isData = true;
  } else {
    return; // control frames are skipped
  }

  if (client[0] & 0x01) return;                       // multicast / broadcast
  if (memcmp(client, ownMac, 6) == 0) return;         // our own radio

  int8_t rssi = pkt->rx_ctrl.rssi;
  uint8_t ch = pkt->rx_ctrl.channel;
  uint32_t now = millis();

  char ssid[SSID_LEN + 1] = {0};
  if (ssidPtr && ssidLen > 0) {
    uint8_t n = ssidLen > SSID_LEN ? SSID_LEN : ssidLen;
    for (uint8_t i = 0; i < n; i++) {
      uint8_t c = ssidPtr[i];
      ssid[i] = (c >= 0x20 && c <= 0x7E) ? (char)c : '.';
    }
    ssid[n] = 0;
  }

  bool isNew = false;
  bool newHasProbe = false;
  bool bssidOk = bssid && !isZeroAddr(bssid);

  // Data frames = station traffic (toward/from an AP). Management frames =
  // clients (probe requests, assoc, auth, action). Keep two tables.
  bool isStation = isData;
  WifiDev* arr = isStation ? wifiStations : wifiClients;
  int* cnt = isStation ? &wifiStationCount : &wifiClientCount;

  portENTER_CRITICAL(&devMux);
  WifiDev* d = findWifiIn(arr, *cnt, client);
  if (!d && *cnt < MAX_WIFI) {
    d = &arr[(*cnt)++];
    memset(d, 0, sizeof(*d));
    memcpy(d->mac, client, 6);
    if (bssidOk) memcpy(d->bssid, bssid, 6);
    d->ch = ch;
    d->rssi = rssi;
    d->peak = rssi;
    d->filt = (float)rssi;
    d->frames = 1;
    d->lastMs = now;
    d->isProbe = isProbe;
    d->isData = isData;
    if (ssid[0]) { strncpy(d->probe, ssid, SSID_LEN); d->probe[SSID_LEN] = 0; }
    isNew = true;
    newHasProbe = (ssid[0] != 0);
  } else if (d) {
    d->rssi = rssi;
    if (rssi > d->peak) d->peak = rssi;
    d->filt = d->filt * 0.75f + (float)rssi * 0.25f;
    d->frames++;
    d->lastMs = now;
    if (ch) d->ch = ch;
    if (isProbe) d->isProbe = true;
    if (isData) d->isData = true;
    if (bssidOk) memcpy(d->bssid, bssid, 6);
    if (ssid[0] && strcmp(d->probe, ssid) != 0) {
      strncpy(d->probe, ssid, SSID_LEN);
      d->probe[SSID_LEN] = 0;
    }
  }
  portEXIT_CRITICAL(&devMux);

  if (isNew) {
    char ms[18];
    macToStr(client, ms);
    Serial.printf("NEW WIFI %s %s  rssi=%d  ch=%u  %s%s  probe=\"%s\"\n", isStation ? "STATION" : "CLIENT", ms, rssi, ch,
                  isProbe ? "probe" : "", isData ? "data" : "", newHasProbe ? ssid : "");
  }
}

// ---------------------------------------------------------------- SD card
uint32_t sdSpeed = 0;

bool sdTryBegin(uint32_t freq) {
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (!SD.begin(SD_CS, sdSPI, freq)) {
    SD.end();
    sdSPI.end();
    return false;
  }
  if (SD.cardType() == CARD_NONE) {
    SD.end();
    sdSPI.end();
    return false;
  }
  sdSpeed = freq;
  return true;
}

bool ensureSD() {
  if (sdReady) return true;
  if (sdTryBegin(4000000) || sdTryBegin(1000000) || sdTryBegin(400000)) {
    sdReady = true;
    return true;
  }
  return false;
}

void dropSD() {
  if (sdReady) {
    SD.end();
    sdReady = false;
  }
  sdSPI.end();
}

void sanitizeCsv(const char* in, char* out, size_t n) {
  size_t j = 0;
  for (size_t i = 0; in[i] && j + 1 < n; i++) {
    char c = in[i];
    if (c == ',' || c == '"' || c == '\r' || c == '\n') c = ';';
    out[j++] = c;
  }
  out[j] = 0;
}

void setToast(const char* msg) {
  strncpy(toast, msg, sizeof(toast) - 1);
  toast[sizeof(toast) - 1] = 0;
  toastUntil = millis() + 2500;
  Serial.printf("TOAST: %s\n", msg);
}

void flushLog(uint32_t now) {
  static uint32_t lastFlush = 0;
  File f = SD.open("/rfscout.csv", FILE_APPEND);
  if (!f) {
    Serial.println(F("LOG: open failed - logging off"));
    logEnabled = false;
    sdReady = false;
    return;
  }
  if (f.size() == 0) f.println(F("ms,kind,mac,name,detail,rssi,avg,peak,frames,ch"));
  uint32_t rows = 0;
  char ms[18];
  for (int i = 0; i < bleCount; i++) {
    BleDev* d = &bleDevs[i];
    if (d->lastMs <= lastFlush) continue;
    char nm[32];
    sanitizeCsv(d->name, nm, sizeof(nm));
    const char* mf = mfgLookup(d->mfgId);
    if (!mf) mf = nameHint(d->name);
    macToStr(d->mac, ms);
    f.printf("%lu,BLE,%s,%s,%s,%d,%d,%d,%lu,\n", (unsigned long)d->lastMs, ms, nm,
             mf ? mf : "-", d->rssi, (int)lroundf(d->filt), d->peak, (unsigned long)d->advCount);
    rows++;
  }
  for (int kind = 2; kind <= 3; kind++) {
    WifiDev* arr = (kind == 3) ? wifiStations : wifiClients;
    int cnt = (kind == 3) ? wifiStationCount : wifiClientCount;
    for (int i = 0; i < cnt; i++) {
      WifiDev* d = &arr[i];
      if (d->lastMs <= lastFlush) continue;
      char nm[32];
      sanitizeCsv(d->probe, nm, sizeof(nm));
      const char* vend = ouiLookup(d->mac);
      macToStr(d->mac, ms);
      f.printf("%lu,%s,%s,%s,%s,%d,%d,%d,%lu,%u\n", (unsigned long)d->lastMs,
               kind == 3 ? "STATION" : "CLIENT", ms, nm,
               vend ? vend : "-", d->rssi, (int)lroundf(d->filt), d->peak,
               (unsigned long)d->frames, d->ch);
      rows++;
    }
  }
  f.close();
  lastFlush = now;
  logRows += rows;
  Serial.printf("LOG: wrote %lu rows (total %lu)\n", (unsigned long)rows, (unsigned long)logRows);
}

void toggleLog() {
  if (logEnabled) {
    logEnabled = false;
    Serial.println(F("LOG: off"));
    return;
  }
  if (!ensureSD()) {
    setToast("No SD card");
    return;
  }
  logEnabled = true;
  logRows = 0;
  logLastMs = millis();
  Serial.println(F("LOG: on -> /rfscout.csv"));
}

// ---------------------------------------------------------------- touch / calibration
void loadCalibration() {
  prefs.begin("rfscout", true);
  calValid = prefs.getBool("cal", false);
  if (calValid) {
    calSwap = prefs.getBool("swap", false);
    calKx = prefs.getFloat("kx", 0.0f);
    calCx = prefs.getFloat("cx", 0.0f);
    calKy = prefs.getFloat("ky", 0.0f);
    calCy = prefs.getFloat("cy", 0.0f);
  }
  prefs.end();
}

void storeCalibration() {
  prefs.begin("rfscout", false);
  prefs.putBool("cal", true);
  prefs.putBool("swap", calSwap);
  prefs.putFloat("kx", calKx);
  prefs.putFloat("cx", calCx);
  prefs.putFloat("ky", calKy);
  prefs.putFloat("cy", calCy);
  prefs.end();
}

#if BOARD_CROWPANEL_7
// GT911 capacitive touch on I2C. V3.0 boards reset the GT911 through a
// PCA9557 expander at 0x18 (IO0 = reset, IO1 = INT/address strap).
static uint8_t gtAddr = 0;
static bool pcaOk = false;
static bool gtVerbose = false;
static uint32_t gtLastLogMs = 0;
static uint8_t gtLastLogSt = 0xFF;

static bool i2cProbe(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

static void pcaWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x18);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void initTouchCrow() {
  Wire.begin(PIN_TOUCH_SDA, PIN_TOUCH_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(50);
  pcaOk = i2cProbe(0x18);
  if (pcaOk) {
    pcaWrite(0x03, 0xFC);  // IO0, IO1 outputs
    pcaWrite(0x01, 0xFC);  // IO0 low (touch reset), IO1 low (address 0x5D)
    delay(20);
    pcaWrite(0x01, 0xFD);  // IO0 high (reset released)
    delay(100);
    pcaWrite(0x03, 0xFE);  // IO1 input
    delay(50);
  }
  if (i2cProbe(0x5D)) gtAddr = 0x5D;
  else if (i2cProbe(0x14)) gtAddr = 0x14;
  Serial.printf("TOUCH: GT911 addr=0x%02X pca9557=%d\n", gtAddr, pcaOk ? 1 : 0);
}

// Returns -1 = no new report (keep old state), 0 = report with no touch
// (finger lifted), 1 = report with a touch point.
static int gt911Read(uint16_t* rx, uint16_t* ry, uint8_t* stOut) {
  if (!gtAddr) return -1;
  Wire.beginTransmission(gtAddr);
  Wire.write(0x81);
  Wire.write(0x4E);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(gtAddr, (uint8_t)1) != 1) return -1;
  uint8_t st = Wire.read();
  if (stOut) *stOut = st;
  if (!(st & 0x80)) return -1;        // no new report yet
  int result = 0;
  if (st & 0x0F) {
    Wire.beginTransmission(gtAddr);
    Wire.write(0x81);
    Wire.write(0x4F);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(gtAddr, (uint8_t)6) == 6) {
      Wire.read();                  // track id
      uint8_t xl = Wire.read();
      uint8_t xh = Wire.read();
      uint8_t yl = Wire.read();
      uint8_t yh = Wire.read();
      Wire.read();                  // touch size
      *rx = (uint16_t)(xl | ((uint16_t)xh << 8));
      *ry = (uint16_t)(yl | ((uint16_t)yh << 8));
      result = 1;
    }
  }
  Wire.beginTransmission(gtAddr);
  Wire.write(0x81);
  Wire.write(0x4E);
  Wire.write((uint8_t)0);
  Wire.endTransmission();
  return result;
}
#endif

void pollTouch() {
#if BOARD_CROWPANEL_7
  uint16_t rx = 0, ry = 0;
  uint8_t st = 0;
  int r = gt911Read(&rx, &ry, &st);
  if (gtVerbose && r != -1) {
    uint32_t ms = millis();
    if (st != gtLastLogSt || ms - gtLastLogMs >= 200) {
      gtLastLogMs = ms;
      gtLastLogSt = st;
      Serial.printf("GT: st=0x%02X r=%d raw=%u,%u down=%d\n", st, r, (unsigned)rx, (unsigned)ry,
                    touch.down ? 1 : 0);
    }
  }
  // Between reports the GT911 has no new point yet. Keep the current state;
  // only a report with zero points (or a long silence) means the finger lifted.
  static uint32_t lastPointMs = 0;
  uint32_t nowMs = millis();
  if (r == 1) lastPointMs = nowMs;
  bool nowDown = touch.down;
  if (r == 1) nowDown = true;
  else if (r == 0) nowDown = false;
  else if (nowDown && nowMs - lastPointMs > 400) nowDown = false;
  touch.justPressed  = nowDown && !touch.down;
  touch.justReleased = !nowDown && touch.down;
  touch.down = nowDown;
  if (nowDown) {
    if (r == 1) {
      touch.rawX = rx;
      touch.rawY = ry;
    }
    rx = touch.rawX;
    ry = touch.rawY;
    touch.z = 1;
    // The UI is natively 800x480, so GT911 raw coordinates map 1:1 to the
    // screen (top-left origin, no axis flip).
    int sx = (int)rx;
    int sy = (int)ry;
    touch.x = constrain(sx, 0, SCR_W - 1);
    touch.y = constrain(sy, 0, SCR_H - 1);
  } else {
    touch.x = -1;
    touch.y = -1;
  }
#else
  TouchPoint p = ts.getTouch();
  bool nowDown = (p.zRaw >= 100);
  touch.justPressed  = nowDown && !touch.down;
  touch.justReleased = !nowDown && touch.down;
  touch.down = nowDown;
  if (nowDown) {
    touch.rawX = p.xRaw;
    touch.rawY = p.yRaw;
    touch.z = p.zRaw;
    if (calValid) {
      float ra = calSwap ? (float)p.yRaw : (float)p.xRaw;
      float rb = calSwap ? (float)p.xRaw : (float)p.yRaw;
      int sx = (int)lroundf(calKx * ra + calCx);
      int sy = (int)lroundf(calKy * rb + calCy);
      touch.x = constrain(sx, 0, SCR_W - 1);
      touch.y = constrain(sy, 0, SCR_H - 1);
    } else {
      touch.x = -1;
      touch.y = -1;
    }
  } else {
    touch.x = -1;
    touch.y = -1;
  }
#endif
  if (touch.justPressed) {
    Serial.printf("TOUCH: down x=%d y=%d z=%u raw=%u,%u\n", touch.x, touch.y, touch.z,
                  (unsigned)touch.rawX, (unsigned)touch.rawY);
  }
}

static const int CAL_X[3] = {20, 300, 20};
static const int CAL_Y[3] = {20, 20, 210};

void drawCalibrationScreen(const char* msg) {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, SCR_W, TOP_H, C_TOPBAR);
  tft.fillRect(0, TOP_H - 1, SCR_W, 1, C_EDGE);
  drawTextTL("Touch calibration", 10, 8, 2, C_ACCENT);
  drawTextMC(msg ? msg : "Tap the centre of each target", 160, 58, 2, C_TEXT);
  if (calStep < 3) {
    int tx = CAL_X[calStep];
    int ty = CAL_Y[calStep];
    tft.drawCircle(tx, ty, 14, C_ACCENT);
    tft.drawCircle(tx, ty, 6, C_ACCENT);
    tft.drawFastHLine(tx - 20, ty, 40, C_ACCENT);
    tft.drawFastVLine(tx, ty - 20, 40, C_ACCENT);
    tft.fillCircle(tx, ty, 2, C_AMBER);
    char b[16];
    snprintf(b, sizeof(b), "Point %d of 3", calStep + 1);
    drawTextMC(b, 160, 210, 2, C_MUTED);
  }
}

void startCalibration(Screen returnTo) {
  calReturn = returnTo;
  calStep = 0;
  calWaitRelease = false;
  screen = SCR_CALIB;
  drawCalibrationScreen(nullptr);
  Serial.printf("CAL: tap point 1 of 3 at (%d,%d)\n", CAL_X[0], CAL_Y[0]);
}

void finishCalibration() {
  int dx = (int)calRawX[1] - (int)calRawX[0];
  int dy = (int)calRawY[1] - (int)calRawY[0];
  calSwap = (abs(dx) < abs(dy));

  float xa, xb, ya, yb;
  if (!calSwap) {
    xa = calRawX[0]; xb = calRawX[1];
    ya = calRawY[0]; yb = calRawY[2];
  } else {
    xa = calRawY[0]; xb = calRawY[1];
    ya = calRawX[0]; yb = calRawX[2];
  }
  float dX = xb - xa;
  float dY = yb - ya;

  if (fabsf(dX) < 800.0f || fabsf(dY) < 500.0f) {
    Serial.printf("CAL: FAIL dX=%.1f dY=%.1f - tap again\n", dX, dY);
    calStep = 0;
    drawCalibrationScreen("Calibration failed - tap again");
    delay(1000);
    drawCalibrationScreen(nullptr);
    Serial.printf("CAL: tap point 1 of 3 at (%d,%d)\n", CAL_X[0], CAL_Y[0]);
    return;
  }

  calKx = 280.0f / dX;
  calCx = 20.0f - calKx * xa;
  calKy = 190.0f / dY;
  calCy = 20.0f - calKy * ya;
  calValid = true;
  storeCalibration();
  Serial.printf("CAL: OK swap=%d kx=%.5f cx=%.2f ky=%.5f cy=%.2f\n", calSwap, calKx, calCx, calKy, calCy);

  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, SCR_W, TOP_H, C_TOPBAR);
  drawTextTL("Touch calibration", 10, 8, 2, C_ACCENT);
  drawTextMC("Calibration saved", 160, 110, 4, C_GREEN);
  delay(700);
  setScreen(calReturn);
}

void updateCalibration() {
  if (!touch.down) calWaitRelease = false;
  if (touch.justPressed && !calWaitRelease) {
    calWaitRelease = true;
    calRawX[calStep] = touch.rawX;
    calRawY[calStep] = touch.rawY;
    Serial.printf("CAL: point %d raw=(%u,%u)\n", calStep + 1, touch.rawX, touch.rawY);
    calStep++;
    if (calStep >= 3) {
      finishCalibration();
    } else {
      drawCalibrationScreen(nullptr);
      Serial.printf("CAL: tap point %d of 3 at (%d,%d)\n", calStep + 1, CAL_X[calStep], CAL_Y[calStep]);
    }
  }
}

// ---------------------------------------------------------------- radios (time-sliced)
void bleStart() {
  if (bleActive) return;
  if (wifiActive) {
    esp_wifi_set_promiscuous(false);
    wifiActive = false;
    wifiLocked = false;
  }
  // Three-argument start() is non-blocking; start(0, false) would block forever.
  NimBLEDevice::getScan()->start(0, nullptr, false);
  bleActive = true;
  Serial.println(F("RADIO: BLE scan start"));
}

void bleStop() {
  if (!bleActive) return;
  NimBLEDevice::getScan()->stop();
  bleActive = false;
  Serial.println(F("RADIO: BLE scan stop"));
}

void wifiStart() {
  if (wifiActive) return;
  if (bleActive) bleStop();
  wifi_promiscuous_filter_t filter = {};
  filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
  esp_wifi_set_promiscuous_filter(&filter);
  esp_wifi_set_promiscuous_rx_cb(wifiSniffer);
  esp_wifi_set_promiscuous(true);
  wifiActive = true;
  wifiLocked = false;
  lastHopMs = 0;
  Serial.println(F("RADIO: Wi-Fi capture start"));
}

void wifiStop() {
  if (!wifiActive) return;
  esp_wifi_set_promiscuous(false);
  wifiActive = false;
  wifiLocked = false;
  Serial.println(F("RADIO: Wi-Fi capture stop"));
}

void radioTask() {
  uint32_t now = millis();

  if (paused) {
    if (bleActive) bleStop();
    if (wifiActive) wifiStop();
    phase = RP_IDLE;
    return;
  }

  if (screen == SCR_LOCATE) {
    if (selKind == 1) {
      if (phase != RP_BLE) {
        wifiStop();
        phaseStartMs = now;
        bleStart();
        phase = RP_BLE;
      }
    } else if (selKind >= 2) {
      if (phase != RP_WIFI) {
        bleStop();
        phaseStartMs = now;
        wifiStart();
        phase = RP_WIFI;
      }
    } else {
      if (bleActive) bleStop();
      if (wifiActive) wifiStop();
      phase = RP_IDLE;
      return;
    }
  } else {
    // SCAN screen: run the enabled radios. Both on = alternate phases.
    if (!scanBle && !scanWifi) {
      if (bleActive) bleStop();
      if (wifiActive) wifiStop();
      phase = RP_IDLE;
      return;
    } else if (scanBle && !scanWifi) {
      if (wifiActive) wifiStop();
      if (!bleActive) { bleStart(); phaseStartMs = now; }
      phase = RP_BLE;
    } else if (!scanBle && scanWifi) {
      if (bleActive) bleStop();
      if (!wifiActive) { wifiStart(); phaseStartMs = now; }
      phase = RP_WIFI;
    } else if (phase == RP_IDLE) {
      phaseStartMs = now;
      bleStart();
      phase = RP_BLE;
    } else if (phase == RP_BLE) {
      if (!bleActive) { phaseStartMs = now; bleStart(); }
      else if (now - phaseStartMs >= BLE_PHASE_MS) {
        bleStop();
        phaseStartMs = now;
        wifiStart();
        phase = RP_WIFI;
      }
    } else if (phase == RP_WIFI) {
      if (!wifiActive) { phaseStartMs = now; wifiStart(); }
      else if (now - phaseStartMs >= WIFI_PHASE_MS) {
        wifiStop();
        phaseStartMs = now;
        bleStart();
        phase = RP_BLE;
      }
    }
  }

  if (!wifiActive) return;

  // Channel focus while locating a Wi-Fi device: lock to the device's channel
  // for the whole Locate screen (even when no frame arrived for a while), so
  // the sniffer hears every frame of the node and the meter updates at frame
  // rate. Otherwise hop 1..13 as usual.
  bool lock = false;
  uint8_t target = 0;
  if (screen == SCR_LOCATE && selKind >= 2) {
    WifiDev* d = findWifi(selKind, selMac);
    if (d && d->ch >= CH_MIN && d->ch <= CH_MAX) {
      lock = true;
      target = d->ch;
    } else if (wifiLocked && lockedCh >= CH_MIN && lockedCh <= CH_MAX) {
      lock = true;             // keep the last lock if the entry is gone
      target = lockedCh;
    }
  }
  if (lock) {
    if (!wifiLocked || lockedCh != target) {
      esp_wifi_set_channel(target, WIFI_SECOND_CHAN_NONE);
      wifiLocked = true;
      lockedCh = target;
      Serial.printf("LOCK: ch %u\n", target);
    }
    lastHopMs = 0;
  } else {
    if (wifiLocked) {
      wifiLocked = false;
      lastHopMs = 0;
      Serial.println(F("LOCK: off"));
    }
    if (lastHopMs == 0 || now - lastHopMs >= HOP_MS) {
      lastHopMs = now;
      hopCh = (hopCh >= CH_MAX) ? CH_MIN : (hopCh + 1);
      if (hopCh < CH_MIN) hopCh = CH_MIN;
      esp_wifi_set_channel(hopCh, WIFI_SECOND_CHAN_NONE);
    }
  }
}

// ---------------------------------------------------------------- LED / beeper
void applyRgb(uint8_t r, uint8_t g, uint8_t b) {
#if !BOARD_CROWPANEL_7
  ledcWrite(1, (uint8_t)(255 - r)); // LED is active LOW
  ledcWrite(2, (uint8_t)(255 - g));
  ledcWrite(3, (uint8_t)(255 - b));
#else
  (void)r; (void)g; (void)b;   // CrowPanel 7.0 has no RGB LED
#endif
}

void setLedOff() {
  applyRgb(0, 0, 0);
}

void applyLocateLed() {
  uint32_t now = millis();
  int rssi = -127;
  uint32_t age = 0xFFFFFFFF;
  if (selKind == 1) {
    BleDev* d = findBle(selMac);
    if (d) { rssi = d->rssi; age = now - d->lastMs; }
  } else if (selKind >= 2) {
    WifiDev* d = findWifi(selKind, selMac);
    if (d) { rssi = d->rssi; age = now - d->lastMs; }
  }
  if (rssi == -127 || age > 4000) {
    setLedOff();
    return;
  }
  int t = constrain((rssi + 95) * 100 / 50, 0, 100); // -95..-45 -> 0..100
  uint8_t g = (uint8_t)(255 * t / 100);
  uint8_t r = (uint8_t)(255 - g);
  applyRgb(r, g, 0);
}

#if BOARD_CROWPANEL_7
// NS4168 I2S amplifier: DOUT 17, BCLK 42, LRCLK 18. The amplifier is not
// fitted on every board; I2S output with no load does no harm.
#define PIN_I2S_DOUT   17
#define PIN_I2S_BCLK   42
#define PIN_I2S_LRCLK  18
static volatile int crowToneFreq = 0;   // 0 = silence
static float crowPhase = 0.0f;
static bool  crowSoundReady = false;

static void initSoundCrow() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = 16000;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 4;
  cfg.dma_buf_len = 128;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = true;
  cfg.fixed_mclk = 0;
  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL) != ESP_OK) {
    Serial.println(F("SOUND: I2S driver init failed"));
    return;
  }
  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = PIN_I2S_BCLK;
  pins.ws_io_num = PIN_I2S_LRCLK;
  pins.data_out_num = PIN_I2S_DOUT;
  pins.data_in_num = I2S_PIN_NO_CHANGE;
  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
    Serial.println(F("SOUND: I2S pin setup failed"));
    return;
  }
  i2s_zero_dma_buffer(I2S_NUM_0);
  crowSoundReady = true;
  Serial.println(F("SOUND: NS4168 I2S ready (DOUT 17, BCLK 42, LRCLK 18)"));
}

// Keep the I2S DMA fed. Writes one 8 ms stereo chunk only when the DMA has
// room, so the main loop never waits. Outputs silence when no tone is set.
static void crowSoundService() {
  if (!crowSoundReady) return;
  static int16_t buf[64 * 2];
  int freq = crowToneFreq;
  float step = 2.0f * 3.14159265f * (float)freq / 16000.0f;
  for (int i = 0; i < 64; i++) {
    int16_t v = 0;
    if (freq > 0) {
      v = (int16_t)lroundf(sinf(crowPhase) * 7000.0f);
      crowPhase += step;
      if (crowPhase > 6.2831853f) crowPhase -= 6.2831853f;
    }
    buf[i * 2] = v;
    buf[i * 2 + 1] = v;
  }
  size_t written = 0;
  i2s_write(I2S_NUM_0, buf, sizeof(buf), &written, 0);
}
#endif

void toneOff() {
#if BOARD_CROWPANEL_7
  crowToneFreq = 0;
#else
  ledcWrite(0, 0);
#endif
  beepOffMs = 0;
}

// Beeper output. CYD drives a PWM speaker. CrowPanel 7.0 drives the NS4168
// I2S amplifier; crowSoundService() turns crowToneFreq into samples.
void beepOut(int freq) {
#if BOARD_CROWPANEL_7
  crowToneFreq = freq;
#else
  ledcWriteTone(0, (uint32_t)freq);
  ledcWrite(0, 512);
#endif
}

void beepOff() {
#if BOARD_CROWPANEL_7
  crowToneFreq = 0;
  crowPhase = 0.0f;
#else
  ledcWrite(0, 0);
#endif
}

// ---------------------------------------------------------------- SCAN screen
void drawTabBar() {
  tft.fillRect(0, 0, SCR_W, TOP_H, C_TOPBAR);
  tft.fillRect(0, TOP_H - 1, SCR_W, 1, C_EDGE);
#if BOARD_CROWPANEL_7
  static const int xs[3] = {8, 272, 536};
  static const int ws[3] = {256, 256, 256};
#else
  static const int xs[3] = {4, 108, 212};
  static const int ws[3] = {100, 100, 104};
#endif
  for (int i = 0; i < 3; i++) {
    bool sel = (scanTab == i);
    int x = xs[i], w = ws[i];
    tft.fillRoundRect(x, TAB_Y, w, TAB_H, BTN_RADIUS, sel ? C_ACCENT : C_CARD);
    tft.drawRoundRect(x, TAB_Y, w, TAB_H, BTN_RADIUS, sel ? C_ACCENT : C_EDGE);
    drawTextMC(tabName(i), x + w / 2, TAB_Y + TAB_H / 2, 2, sel ? C_DARK : C_TEXT);
  }
}

void drawScanBottom() {
  tft.fillRect(0, BOTTOM_Y, SCR_W, SCR_H - BOTTOM_Y, C_TOPBAR);
  tft.fillRect(0, BOTTOM_Y, SCR_W, 1, C_EDGE);
  drawButton(BTN1_X, SCAN_BTN_Y, BTN1_W, SCAN_BTN_H, paused ? "Resume" : "Pause", paused ? C_AMBER : C_CARD, paused ? C_DARK : C_TEXT);
  drawButton(BTN2_X, SCAN_BTN_Y, BTN2_W, SCAN_BTN_H, logEnabled ? "Log ON" : "Log OFF", logEnabled ? C_GREEN : C_CARD, logEnabled ? C_DARK : C_TEXT);
  drawButton(BTN3_X, SCAN_BTN_Y, BTN3_W, SCAN_BTN_H, "Clear", C_CARD, C_TEXT);
}

// The scan toggle for this tab's radio sits on the status row.
bool tabRadioOn() {
  return (scanTab == 0) ? scanBle : scanWifi;
}

// The Scan ON/OFF button is static on screen. Redraw it only when its state
// or the open tab changes (enterScan resets the cache).
void drawScanToggle() {
  bool on = tabRadioOn();
  int key = scanTab * 2 + (on ? 1 : 0);
  if (key == scanToggleShown) return;
  scanToggleShown = key;
  drawButton(TOGGLE_X, TOGGLE_Y, TOGGLE_W, TOGGLE_H, on ? "Scan ON" : "Scan OFF", on ? C_ACCENT : C_CARD, on ? C_DARK : C_TEXT);
}

void drawScanStatus(uint32_t now) {
  // Do not clear the whole status row here: the Scan ON/OFF button is drawn
  // on the right side of this row and stays on screen. The two left lines
  // below clear only their own small area (x 0..223).
  char lbuf[44];
  uint16_t lcol = C_MUTED;
  bool toastActive = (toast[0] && (int32_t)(toastUntil - now) > 0);
  if (toastActive) {
    snprintf(lbuf, sizeof(lbuf), "%s", toast);
    lcol = C_AMBER;
  } else if (scanTab == 0) {
    snprintf(lbuf, sizeof(lbuf), "%d BLE device%s", bleCount, bleCount == 1 ? "" : "s");
    if (!scanBle) lcol = C_AMBER;
  } else if (scanTab == 1) {
    snprintf(lbuf, sizeof(lbuf), "%d 802.11 STA", wifiClientCount);
    if (!scanWifi) lcol = C_AMBER;
  } else {
    snprintf(lbuf, sizeof(lbuf), "%d 802.11 AP", wifiStationCount);
    if (!scanWifi) lcol = C_AMBER;
  }
  // Redraw each status line only when its text or colour changes. Clear only
  // the left part of the row, so the Scan ON/OFF button is never touched.
  if (strcmp(lbuf, scanCountText) != 0 || lcol != scanCountCol) {
    strcpy(scanCountText, lbuf);
    scanCountCol = lcol;
    tft.fillRect(0, STAT_COUNT_CLR_Y, STAT_LEFT_W, STAT_COUNT_CLR_H, C_BG);
    drawTextTL(lbuf, STAT_CX, STAT_COUNT_Y, STAT_COUNT_FONT, lcol);
  }

  // Radio state line under the count, left side
  char rbuf[28];
  uint16_t rcol = C_MUTED;
  if (paused) {
    snprintf(rbuf, sizeof(rbuf), "PAUSED");
    rcol = C_AMBER;
  } else if ((scanTab == 0 && !scanBle) || (scanTab != 0 && !scanWifi)) {
    snprintf(rbuf, sizeof(rbuf), "Radio off");
  } else if (phase == RP_BLE && bleActive) {
    float left = (BLE_PHASE_MS - (float)(now - phaseStartMs)) / 1000.0f;
    if (left < 0) left = 0;
    snprintf(rbuf, sizeof(rbuf), "BLE %.1fs", left);
  } else if (phase == RP_WIFI && wifiActive) {
    if (wifiLocked) snprintf(rbuf, sizeof(rbuf), "Wi-Fi lock %u", lockedCh);
    else snprintf(rbuf, sizeof(rbuf), "Wi-Fi ch %u", hopCh);
  } else {
    snprintf(rbuf, sizeof(rbuf), "...");
  }
  if (strcmp(rbuf, scanRadioText) != 0 || rcol != scanRadioCol) {
    strcpy(scanRadioText, rbuf);
    scanRadioCol = rcol;
    tft.fillRect(0, STAT_RADIO_CLR_Y, STAT_LEFT_W, STAT_RADIO_CLR_H, C_BG);
    drawTextTL(rbuf, STAT_CX, STAT_RADIO_Y, 1, rcol);
  }

  drawScanToggle();
}

void rebuildList() {
  static ListItem fresh[MAX_BLE];
  static ListItem next[MAX_BLE];
  int prevCount = itemCount;
  int n = 0;
  portENTER_CRITICAL(&devMux);
  if (scanTab == 0) {
    for (int i = 0; i < bleCount && n < MAX_BLE; i++) {
      memcpy(fresh[n].mac, bleDevs[i].mac, 6);
      fresh[n].rssi = bleDevs[i].rssi;
      fresh[n].kind = 1;
      n++;
    }
  } else {
    WifiDev* arr = (scanTab == 2) ? wifiStations : wifiClients;
    int cnt = (scanTab == 2) ? wifiStationCount : wifiClientCount;
    for (int i = 0; i < cnt && n < MAX_BLE; i++) {
      memcpy(fresh[n].mac, arr[i].mac, 6);
      fresh[n].rssi = arr[i].rssi;
      fresh[n].kind = (uint8_t)(scanTab + 1);
      n++;
    }
  }
  portEXIT_CRITICAL(&devMux);

  // Keep the previous row order and add new devices at the end. The list
  // grows in detection order; existing rows never move, so each row frame
  // and its identifiers stay static on screen.
  int m = 0;
  for (int i = 0; i < prevCount && i < MAX_BLE; i++) {
    for (int j = 0; j < n; j++) {
      if (fresh[j].kind == items[i].kind && memcmp(fresh[j].mac, items[i].mac, 6) == 0) {
        next[m++] = fresh[j];
        break;
      }
    }
  }
  for (int j = 0; j < n && m < MAX_BLE; j++) {
    bool old = false;
    for (int i = 0; i < prevCount && i < MAX_BLE; i++) {
      if (items[i].kind == fresh[j].kind && memcmp(items[i].mac, fresh[j].mac, 6) == 0) {
        old = true;
        break;
      }
    }
    if (!old) next[m++] = fresh[j];
  }

  for (int i = 0; i < m; i++) items[i] = next[i];
  itemCount = m;
  int pages = (itemCount + ROWS - 1) / ROWS;
  if (pages < 1) pages = 1;
  if (scanPage >= pages) scanPage = pages - 1;
  if (scanPage < 0) scanPage = 0;
}

void drawScrollBtns() {
  bool canUp = scanPage > 0;
  bool canDown = (scanPage + 1) * ROWS < itemCount;
  int pages = (itemCount + ROWS - 1) / ROWS;
  if (pages < 1) pages = 1;
  char b[12];
  snprintf(b, sizeof(b), "%d/%d", scanPage + 1, pages);
  // Redraw the scroll column only when its state or page text changes.
  char key[16];
  snprintf(key, sizeof(key), "%d%d%s", canUp ? 1 : 0, canDown ? 1 : 0, b);
  if (strcmp(key, scrollShown) == 0) return;
  strcpy(scrollShown, key);

  tft.fillRect(SCROLL_X, LIST_Y, SCR_W - SCROLL_X, ROWS * ROW_H, C_BG);

  int bx = SCROLL_X + SCROLL_PAD;
  int cx = bx + SCROLL_W / 2;
  int upY = LIST_Y;
  int upCy = upY + SCROLL_BTN_H / 2;
  int dnY = LIST_Y + SCROLL_DN_DY;
  int dnCy = dnY + SCROLL_BTN_H / 2;
  tft.fillRoundRect(bx, upY, SCROLL_W, SCROLL_BTN_H, SCROLL_R, canUp ? C_CARD : C_TOPBAR);
  tft.drawRoundRect(bx, upY, SCROLL_W, SCROLL_BTN_H, SCROLL_R, C_EDGE);
  tft.fillTriangle(cx, upCy - SCROLL_TRI_H, cx - SCROLL_TRI_W, upCy + SCROLL_TRI_H, cx + SCROLL_TRI_W, upCy + SCROLL_TRI_H, canUp ? C_TEXT : C_TRACK);

  tft.fillRoundRect(bx, dnY, SCROLL_W, SCROLL_BTN_H, SCROLL_R, canDown ? C_CARD : C_TOPBAR);
  tft.drawRoundRect(bx, dnY, SCROLL_W, SCROLL_BTN_H, SCROLL_R, C_EDGE);
  tft.fillTriangle(cx, dnCy + SCROLL_TRI_H, cx - SCROLL_TRI_W, dnCy - SCROLL_TRI_H, cx + SCROLL_TRI_W, dnCy - SCROLL_TRI_H, canDown ? C_TEXT : C_TRACK);

  drawTextMC(b, cx, LIST_Y + SCROLL_PAGE_DY, 1, C_MUTED);
}

// Cut text with ".." so it fits in maxW pixels with the given font.
void fitText(char* s, uint8_t font, int maxW) {
  tft.setTextFont(font);
  if (tft.textWidth(s) <= maxW) return;
  int keep = (int)strlen(s) - 1;
  char cand[64];
  while (keep > 0) {
    snprintf(cand, sizeof(cand), "%.*s..", keep, s);
    if (tft.textWidth(cand) <= maxW) {
      strcpy(s, cand);
      return;
    }
    keep--;
  }
  strcpy(s, "..");
}

// Build what one row should show: static text (name, MAC, vendor, channel)
// plus the live RSSI, peak and colour. Returns false if the device is gone.
bool buildRowView(RowView& v, const ListItem& it, uint32_t now) {
  char primary[32];
  char secondary[56];
  char ms[18];
  macToStr(it.mac, ms);
  int rssi = -127, peak = -127;
  uint32_t age = 0;

  if (it.kind == 1) {
    BleDev* d = findBle(it.mac);
    if (!d) return false;
    rssi = d->rssi;
    peak = d->peak;
    age = now - d->lastMs;
    snprintf(primary, sizeof(primary), "%s", d->name[0] ? d->name : "(no name)");
    const char* vend = ouiLookup(d->mac);
    if (!vend) vend = nameHint(d->name);
    const char* typeStr = (d->addrType == 0 || d->addrType == 2) ? "pub" : "rnd";
    if (vend) snprintf(secondary, sizeof(secondary), "BLE  %s  %s  %s", ms, typeStr, vend);
    else snprintf(secondary, sizeof(secondary), "BLE  %s  %s", ms, typeStr);
  } else {
    WifiDev* d = findWifi(it.kind, it.mac);
    if (!d) return false;
    rssi = d->rssi;
    peak = d->peak;
    age = now - d->lastMs;
    const char* vend = ouiLookup(d->mac);
    if (it.kind == 2) {
      if (d->probe[0]) snprintf(primary, sizeof(primary), "\"%s\"", d->probe);
      else snprintf(primary, sizeof(primary), "%s", vend ? vend : "Wi-Fi client");
      char tag[16];
      if (vend) snprintf(tag, sizeof(tag), "%s", vend);
      else if (isRandomMac(d->mac)) snprintf(tag, sizeof(tag), "random");
      else snprintf(tag, sizeof(tag), d->isProbe ? "probe" : "mgmt");
      snprintf(secondary, sizeof(secondary), "Client  %s  ch %u  %s", ms, d->ch, tag);
    } else {
      const char* apName = apSsidFor(d->bssid);
      if (apName) snprintf(primary, sizeof(primary), "\"%s\"", apName);
      else if (vend) snprintf(primary, sizeof(primary), "%s", vend);
      else snprintf(primary, sizeof(primary), "802.11 station");
      snprintf(secondary, sizeof(secondary), "Station  %s  ch %u", ms, d->ch);
    }
  }

  // Identifiers are static. Cut them to the left of the live RSSI column so
  // a value-only redraw never touches the name or MAC.
  fitText(primary, 2, ROW_TEXT_W);
  fitText(secondary, 1, ROW_TEXT_W);

  bool stale = age > 30000;
  v.used = true;
  v.kind = it.kind;
  memcpy(v.mac, it.mac, 6);
  strcpy(v.primary, primary);
  strcpy(v.secondary, secondary);
  v.tcol = stale ? C_MUTED : C_TEXT;
  v.rssi = rssi;
  v.peak = peak;
  v.col = stale ? C_MUTED : rssiColor(rssi);
  return true;
}

// Redraw only the live value column (RSSI number and peak) on the right of
// a row. The card and the identifier text on the left are not touched.
void drawRowValues(int row, int rssi, int peak, uint16_t col) {
  int y = LIST_Y + row * ROW_H;
  tft.fillRect(ROW_VAL_X, y + 2, ROW_VAL_W, ROW_BOX_H - 4, C_CARD);
  char rb[8];
  snprintf(rb, sizeof(rb), "%d", rssi);
  drawTextTR(rb, LIST_X + LIST_W - ROW_PAD, y + 0, 2, col);
  char pb[16];
  snprintf(pb, sizeof(pb), "pk %d", peak);
  drawTextTR(pb, LIST_X + LIST_W - ROW_PAD, y + ROW_VAL_PEAK_DY, 1, C_MUTED);
}

// Draw one full row: card, border, identifier text and the live values.
void drawRowFull(int row, const RowView& v) {
  int y = LIST_Y + row * ROW_H;
  tft.fillRoundRect(LIST_X, y, LIST_W, ROW_BOX_H, ROW_RADIUS, C_CARD);
  tft.drawRoundRect(LIST_X, y, LIST_W, ROW_BOX_H, ROW_RADIUS, C_EDGE);
  drawTextTL(v.primary, LIST_X + ROW_TEXT_PAD, y + 0, 2, v.tcol);
  drawTextTL(v.secondary, LIST_X + ROW_TEXT_PAD, y + ROW_SECOND_DY, 1, C_MUTED);
  drawRowValues(row, v.rssi, v.peak, v.col);
}

void clearRow(int row) {
  int y = LIST_Y + row * ROW_H;
  tft.fillRect(LIST_X, y, LIST_W, ROW_H, C_BG);
}

// Full list draw: clear the list area, draw the empty message or every row,
// and refresh the screen-state caches.
void drawScanList(uint32_t now) {
  tft.fillRect(0, LIST_Y, SCROLL_X, ROWS * ROW_H, C_BG);
  for (int r = 0; r < ROWS; r++) rowView[r].used = false;
  rowsShown = false;
  emptyKeyShown = -1;
  if (itemCount == 0) {
    emptyKeyShown = !tabRadioOn() ? 0 : (scanTab + 1);
    if (!tabRadioOn()) {
      drawTextMC("Scan is OFF", EMPTY_CX, EMPTY_Y1, 2, C_AMBER);
      drawTextMC("Tap Scan OFF to start this radio", EMPTY_CX, EMPTY_Y2, 1, C_MUTED);
    } else if (scanTab == 0) {
      drawTextMC("No BLE devices yet", EMPTY_CX, EMPTY_Y1, 2, C_MUTED);
      drawTextMC("BLE scan runs in 2.5 s windows", EMPTY_CX, EMPTY_Y2, 1, C_MUTED);
    } else if (scanTab == 1) {
      drawTextMC("No 802.11 STA yet", EMPTY_CX, EMPTY_Y1, 2, C_MUTED);
      drawTextMC("Looks for probe requests and mgmt frames", EMPTY_CX, EMPTY_Y2, 1, C_MUTED);
    } else {
      drawTextMC("No 802.11 AP yet", EMPTY_CX, EMPTY_Y1, 2, C_MUTED);
      drawTextMC("Looks for data frames to or from an AP", EMPTY_CX, EMPTY_Y2, 1, C_MUTED);
    }
  } else {
    rowsShown = true;
    for (int r = 0; r < ROWS; r++) {
      int idx = scanPage * ROWS + r;
      if (idx >= itemCount) break;
      RowView v; v.used = false;
      if (buildRowView(v, items[idx], now)) {
        drawRowFull(r, v);
        rowView[r] = v;
      }
    }
  }
  drawScrollBtns();
}

// List refresh. rebuildList() appends new devices at the end of the list.
// rssiDue = true on the 1 s tick: the live value column (RSSI and peak) of
// every row refreshes. On the faster check ticks (rssiDue = false) only new
// rows on this page are drawn: the row frame and its identifiers are drawn
// once, when the device appears. Existing row frames are never touched.
void updateScanList(uint32_t now, bool rssiDue) {
  rebuildList();
  if (itemCount == 0) {
    int key = !tabRadioOn() ? 0 : (scanTab + 1);
    if (!rowsShown && emptyKeyShown == key) {
      drawScrollBtns();
      return;
    }
    drawScanList(now);
    return;
  }
  if (!rowsShown || emptyKeyShown != -1) {
    drawScanList(now);
    return;
  }
  for (int r = 0; r < ROWS; r++) {
    int idx = scanPage * ROWS + r;
    RowView& old = rowView[r];
    bool slotEmpty = (idx >= itemCount);
    bool sameId = !slotEmpty && old.used && old.kind == items[idx].kind &&
                  memcmp(old.mac, items[idx].mac, 6) == 0;
    if (slotEmpty) {
      if (old.used) {
        clearRow(r);
        old.used = false;
      }
      continue;
    }
    if (!sameId) {
      // New device in this row (or first draw): draw the full static frame.
      RowView v; v.used = false;
      if (buildRowView(v, items[idx], now)) {
        drawRowFull(r, v);
        old = v;
      } else if (old.used) {
        clearRow(r);
        old.used = false;
      }
      continue;
    }
    if (!rssiDue) continue;
    RowView v; v.used = false;
    if (!buildRowView(v, items[idx], now)) {
      clearRow(r);
      old.used = false;
      continue;
    }
    bool sameStatic = old.tcol == v.tcol &&
                      strcmp(old.primary, v.primary) == 0 &&
                      strcmp(old.secondary, v.secondary) == 0;
    if (!sameStatic) {
      drawRowFull(r, v);
      old = v;
    } else if (old.rssi != v.rssi || old.peak != v.peak || old.col != v.col) {
      drawRowValues(r, v.rssi, v.peak, v.col);
      old.rssi = v.rssi;
      old.peak = v.peak;
      old.col = v.col;
    }
  }
  drawScrollBtns();
}

// Full list redraw on the next scan tick (page change, tab change, clear...).
void invalidateScanList() {
  listDirty = true;
  lastScanDraw = 0;
  lastScanCheck = 0;
  lastScanStatus = 0;
}

// Open the Locate screen for one item of the rebuilt list. Used by list taps
// and by the serial command x (first item of the open tab).
bool openLocateItem(int idx) {
  rebuildList();
  if (idx < 0 || idx >= itemCount) return false;
  memcpy(selMac, items[idx].mac, 6);
  selKind = items[idx].kind;
  char sms[18];
  macToStr(selMac, sms);
  Serial.printf("SELECT: %s %s\n", selKind == 1 ? "BLE" : (selKind == 2 ? "Client" : "Station"), sms);
  setScreen(SCR_LOCATE);
  return true;
}

void handleScanTap() {
  if (touch.justPressed) {
    // tab bar at the top
    if (touch.y < TOP_H) {
      int t = (touch.x < TAB_SPLIT1) ? 0 : ((touch.x < TAB_SPLIT2) ? 1 : 2);
      if (t != scanTab) selectTab(t);
      return;
    }
    // scan on/off button on the status row (belongs to the open tab)
    if (touch.y >= TOGGLE_Y && touch.y <= TOGGLE_Y + TOGGLE_H &&
        touch.x >= TOGGLE_X && touch.x <= TOGGLE_X + TOGGLE_W) {
      if (scanTab == 0) toggleBleScan();
      else toggleWifiScan();
      return;
    }
    // scroll buttons
    if (touch.x >= SCROLL_X && touch.y >= LIST_Y && touch.y < LIST_Y + ROWS * ROW_H) {
      if (touch.y >= LIST_Y && touch.y < LIST_Y + SCROLL_BTN_H) {
        if (scanPage > 0) scanPage--;
      } else if (touch.y >= LIST_Y + SCROLL_DN_DY && touch.y < LIST_Y + SCROLL_DN_DY + SCROLL_BTN_H) {
        if ((scanPage + 1) * ROWS < itemCount) scanPage++;
      }
      invalidateScanList();
      return;
    }
    // list rows
    if (touch.x < SCROLL_X && touch.y >= LIST_Y && touch.y < LIST_Y + ROWS * ROW_H) {
      int row = (touch.y - LIST_Y) / ROW_H;
      openLocateItem(scanPage * ROWS + row);
      return;
    }
    // bottom bar
    if (touch.y >= BOTTOM_Y - 2) {
      if (touch.x >= BTN1_X && touch.x <= BTN1_X + BTN1_W) {
        paused = !paused;
        Serial.printf("SCAN: %s\n", paused ? "paused" : "resumed");
        drawScanBottom();
        invalidateScanList();
      } else if (touch.x >= BTN2_X && touch.x <= BTN2_X + BTN2_W) {
        toggleLog();
        drawScanBottom();
        invalidateScanList();
      } else if (touch.x >= BTN3_X && touch.x <= BTN3_X + BTN3_W) {
        portENTER_CRITICAL(&devMux);
        bleCount = 0;
        wifiClientCount = 0;
        wifiStationCount = 0;
        apCount = 0;
        portEXIT_CRITICAL(&devMux);
        scanPage = 0;
        setToast("Tables cleared");
        invalidateScanList();
      }
    }
  }
}

void selectTab(int t) {
  scanTab = t;
  scanPage = 0;
  Serial.printf("TAB: %s\n", tabName(scanTab));
  if (screen == SCR_SCAN) drawTabBar();
  invalidateScanList();
}

void toggleBleScan() {
  scanBle = !scanBle;
  scanPage = 0;
  Serial.printf("SCAN: BLE %s\n", scanBle ? "on" : "off");
  invalidateScanList();
}

void toggleWifiScan() {
  scanWifi = !scanWifi;
  scanPage = 0;
  Serial.printf("SCAN: Wi-Fi %s\n", scanWifi ? "on" : "off");
  invalidateScanList();
}

// enterScan wipes the screen, so clear the draw caches to force a full draw.
void resetScanCaches() {
  scanCountText[0] = 0;
  scanCountCol = 0;
  scanRadioText[0] = 0;
  scanRadioCol = 0;
  scanToggleShown = -1;
  scrollShown[0] = 0;
  listDirty = false;
}

void enterScan() {
  scanPage = 0;
  resetScanCaches();
  tft.fillScreen(C_BG);
  drawTabBar();
  drawScanBottom();
  rebuildList();
  drawScanStatus(millis());
  drawScanList(millis());
  lastScanDraw = millis();
  lastScanCheck = millis();
  lastScanStatus = millis();
}

void updateScan() {
  handleScanTap();
  if (screen != SCR_SCAN) return; // tap may have switched to LOCATE
  uint32_t now = millis();
  // Status text redraws only when it changes.
  if (lastScanStatus == 0 || now - lastScanStatus >= STATUS_REFRESH_MS) {
    lastScanStatus = now;
    drawScanStatus(now);
  }
  // Full list redraw after a tab change, page change, clear, etc.
  if (listDirty) {
    listDirty = false;
    rebuildList();
    drawScanList(now);
    lastScanDraw = now;
    lastScanCheck = now;
    return;
  }
  // Fast check: draw new device rows as soon as they are detected.
  bool rssiDue = (lastScanDraw == 0 || now - lastScanDraw >= LIST_REFRESH_MS);
  if (rssiDue || lastScanCheck == 0 || now - lastScanCheck >= LIST_CHECK_MS) {
    if (rssiDue) lastScanDraw = now;
    lastScanCheck = now;
    updateScanList(now, rssiDue);
  }
}

// ---------------------------------------------------------------- LOCATE screen
void pushHist(int v) {
  if (v < -120) v = -120;
  if (v > -10) v = -10;
  histHead = (uint8_t)((histHead + 1) % HIST_N);
  hist[histHead] = (int8_t)v;
  if (histCount < HIST_N) histCount++;
}

// ---- analog RSSI VU meter (static card on the right of the stats column)
#if BOARD_CROWPANEL_7
#define METER_X      448
#define METER_Y      144
#define METER_W      340
#define METER_H      196
#define METER_CX     618
#define METER_CY     282
#define METER_R      96
#define METER_NEEDLE_R1 86
#define METER_PEAK_R0 72
#define METER_PEAK_R1 84
#define METER_TICK_LONG 88
#define METER_TICK_SHORT 91
#define METER_HUB_R  6
#define METER_NEEDLE_THICK 4
#define METER_PEAK_THICK 2
#define METER_ARC_STEP 2.0f
#define METER_LABEL_DX 12
#define METER_LABEL_DY 8
#define METER_END_DX 8
#define METER_END_DY 12
#define METER_DBM_DY 12
#else
#define METER_X      168
#define METER_Y      80
#define METER_W      146
#define METER_H      84
#define METER_CX     241
#define METER_CY     152
#define METER_R      48
#define METER_NEEDLE_R1 38
#define METER_PEAK_R0 31
#define METER_PEAK_R1 40
#define METER_TICK_LONG 41
#define METER_TICK_SHORT 44
#define METER_HUB_R  3
#define METER_NEEDLE_THICK 2
#define METER_PEAK_THICK 1
#define METER_ARC_STEP 4.0f
#define METER_LABEL_DX 5
#define METER_LABEL_DY 3
#define METER_END_DX 3
#define METER_END_DY 4
#define METER_DBM_DY 7
#endif
#define METER_DB_LO  (-95.0f)
#define METER_DB_HI  (-40.0f)

float meterDeg(float v) {
  float t = (v - METER_DB_LO) / (METER_DB_HI - METER_DB_LO);
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return 180.0f + t * 180.0f;   // 180 deg (left) .. 360 deg (right)
}

void meterPoint(float deg, float r, int* x, int* y) {
  float a = deg * DEG_TO_RAD;
  *x = METER_CX + (int)lroundf(r * cosf(a));
  *y = METER_CY + (int)lroundf(r * sinf(a));
}

void meterArc(float a0, float a1, float r, uint16_t col) {
  int px = 0, py = 0;
  for (float a = a0; a <= a1 + 0.01f; a += METER_ARC_STEP) {
    int x, y;
    meterPoint(a, r, &x, &y);
    if (a > a0) tft.drawLine(px, py, x, y, col);
    px = x;
    py = y;
  }
}

void meterLine(float v, float r0, float r1, uint16_t col, int thick) {
  int x0, y0, x1, y1;
  float deg = meterDeg(v);
  meterPoint(deg, r0, &x0, &y0);
  meterPoint(deg, r1, &x1, &y1);
  for (int i = 0; i < thick; i++) tft.drawLine(x0 + i, y0, x1 + i, y1, col);
}

// Static meter window: card, label, scale arc and ticks. Draw it once when
// Locate opens. Only the needle and peak marker redraw (see paintMeterNeedle).
void drawMeterFace() {
  tft.fillRoundRect(METER_X, METER_Y, METER_W, METER_H, CARD_RADIUS, C_CARD);
  tft.drawRoundRect(METER_X, METER_Y, METER_W, METER_H, CARD_RADIUS, C_EDGE);
  drawTextTL("RSSI", METER_X + METER_LABEL_DX, METER_Y + METER_LABEL_DY, 2, C_MUTED);

  // Coloured scale: red far, amber near, green close
  meterArc(180.0f, 229.0f, METER_R, C_RED);
  meterArc(229.0f, 278.0f, METER_R, C_AMBER);
  meterArc(278.0f, 360.0f, METER_R, C_GREEN);

  // Ticks every 5 dB, longer every 10 dB
  for (int v = -95; v <= -40; v += 5) {
    int r0 = ((v + 95) % 10 == 0) ? METER_TICK_LONG : METER_TICK_SHORT;
    int x0, y0, x1, y1;
    meterPoint(meterDeg((float)v), (float)r0, &x0, &y0);
    meterPoint(meterDeg((float)v), (float)METER_R, &x1, &y1);
    tft.drawLine(x0, y0, x1, y1, C_TEXT);
  }
  drawTextTL("-95", METER_X + METER_END_DX, METER_CY + METER_END_DY, 1, C_MUTED);
  drawTextTR("-40", METER_X + METER_W - METER_END_DX, METER_CY + METER_END_DY, 1, C_MUTED);
  drawTextMC("dBm", METER_CX, METER_CY + METER_DBM_DY, 1, C_MUTED);
}

// Draw the needle and the peak marker over the static meter face.
void paintMeterNeedle() {
  meterLine(meterPeak, METER_PEAK_R0, METER_PEAK_R1, C_ACCENT, METER_PEAK_THICK);
  meterLine(meterVal, 0.0f, METER_NEEDLE_R1, rssiColor((int)lroundf(meterVal)), METER_NEEDLE_THICK);
  tft.fillCircle(METER_CX, METER_CY, METER_HUB_R, C_EDGE);
  meterShown = meterVal;
  meterPeakShown = meterPeak;
  meterDrawn = true;
}

// Move the needle toward the latest RSSI. Fast attack, slower fall, like a VU
// meter. The peak marker holds for 0.9 s and then falls 6 dB per second.
void updateMeter(int rssi, bool fresh, uint32_t now) {
  float tgt = fresh ? (float)rssi : -100.0f;
  if (tgt < -100.0f) tgt = -100.0f;
  if (tgt > -35.0f) tgt = -35.0f;
  float k = (tgt > meterVal) ? 0.45f : 0.22f;
  meterVal += (tgt - meterVal) * k;

  if (tgt >= meterPeak) {
    meterPeak = tgt;
    meterPeakMs = now;
  } else if (now - meterPeakMs > 900) {
    meterPeak -= 0.6f;
  }
  if (meterPeak < meterVal) {
    meterPeak = meterVal;
    meterPeakMs = now;
  }
  if (meterPeak < -100.0f) meterPeak = -100.0f;

  // Do not touch the screen when the needle and peak marker have settled.
  if (meterDrawn && fabsf(meterVal - meterShown) < 0.05f && fabsf(meterPeak - meterPeakShown) < 0.05f) return;
  if (meterDrawn) {
    meterLine(meterShown, 0.0f, METER_NEEDLE_R1, C_CARD, METER_NEEDLE_THICK);
    meterLine(meterPeakShown, METER_PEAK_R0, METER_PEAK_R1, C_CARD, METER_PEAK_THICK);
    meterDrawn = false;
  }
  paintMeterNeedle();
}

void drawLocateHeader() {
  tft.fillRect(0, TOP_H, SCR_W, LOC_HDR_H, C_BG);
  char ms[18];
  macToStr(selMac, ms);

  if (selKind == 1) {
    BleDev* d = findBle(selMac);
    if (!d) {
      drawTextTL("Device lost", LOC_HDR_X, LOC_HDR_Y1, 2, C_RED);
      return;
    }
    drawTextTL(d->name[0] ? d->name : "(no name)", LOC_HDR_X, LOC_HDR_Y1, 2, C_TEXT);
    const char* vend = ouiLookup(d->mac);
    if (!vend) vend = nameHint(d->name);
    const char* at = (d->addrType == 0 || d->addrType == 2) ? "public" : "random";
    char l2[64];
    if (vend) snprintf(l2, sizeof(l2), "%s  %s  %s", ms, at, vend);
    else snprintf(l2, sizeof(l2), "%s  %s addr", ms, at);
    drawTextTL(l2, LOC_HDR_X, LOC_HDR_Y2, 1, C_MUTED);

    char l3[68];
    const char* mf = mfgLookup(d->mfgId);
    char txb[12];
    if (d->txPower != -127) snprintf(txb, sizeof(txb), "%d", d->txPower);
    else snprintf(txb, sizeof(txb), "?");
    if (mf) snprintf(l3, sizeof(l3), "BLE  mfg %s  tx %s dBm  adv %lu", mf, txb, (unsigned long)d->advCount);
    else if (d->mfgId != 0xFFFF) snprintf(l3, sizeof(l3), "BLE  mfg 0x%04X  tx %s dBm  adv %lu", d->mfgId, txb, (unsigned long)d->advCount);
    else snprintf(l3, sizeof(l3), "BLE  tx %s dBm  adv %lu", txb, (unsigned long)d->advCount);
    drawTextTL(l3, LOC_HDR_X, LOC_HDR_Y3, 1, C_MUTED);
  } else if (selKind >= 2) {
    WifiDev* d = findWifi(selKind, selMac);
    if (!d) {
      drawTextTL("Device lost", LOC_HDR_X, LOC_HDR_Y1, 2, C_RED);
      return;
    }
    const char* vend = ouiLookup(d->mac);
    const char* role = (selKind == 3) ? "802.11 AP" : "802.11 STA";
    char l1[32];
    if (selKind == 2 && d->probe[0]) snprintf(l1, sizeof(l1), "\"%s\"", d->probe);
    else snprintf(l1, sizeof(l1), "%s", vend ? vend : role);
    drawTextTL(l1, LOC_HDR_X, LOC_HDR_Y1, 2, C_TEXT);

    char bm[18];
    macToStr(d->bssid, bm);
    bool bssidOk = !isZeroAddr(d->bssid);
    char l2[72];
    if (selKind == 3) {
      snprintf(l2, sizeof(l2), "%s  station  ch %u  frames %lu", ms, d->ch, (unsigned long)d->frames);
    } else if (d->probe[0] && vend) {
      snprintf(l2, sizeof(l2), "%s  %s  %s", ms, role, vend);
    } else if (isRandomMac(d->mac)) {
      snprintf(l2, sizeof(l2), "%s  %s  random MAC", ms, role);
    } else {
      snprintf(l2, sizeof(l2), "%s  %s", ms, role);
    }
    drawTextTL(l2, LOC_HDR_X, LOC_HDR_Y2, 1, C_MUTED);

    char l3[72];
    if (selKind == 3) {
      const char* apName = bssidOk ? apSsidFor(d->bssid) : nullptr;
      if (bssidOk && apName) snprintf(l3, sizeof(l3), "AP \"%.20s\"  %s", apName, bm);
      else if (bssidOk) snprintf(l3, sizeof(l3), "AP %s  (no beacon yet)", bm);
      else snprintf(l3, sizeof(l3), "AP unknown");
    } else if (bssidOk) {
      snprintf(l3, sizeof(l3), "ch %u  frames %lu  bssid %s", d->ch, (unsigned long)d->frames, bm);
    } else {
      snprintf(l3, sizeof(l3), "2.4 GHz  ch %u  frames %lu", d->ch, (unsigned long)d->frames);
    }
    drawTextTL(l3, LOC_HDR_X, LOC_HDR_Y3, 1, C_MUTED);
  }
}

void drawLocateSignal(uint32_t now) {
  // The stats sit in the left column. Clear only that column; the meter card
  // on the right is static and drawn once in enterLocate().
  tft.fillRect(0, SIG_CLEAR_Y, METER_X, SIG_CLEAR_H, C_BG);

  int rssi = -127, peak = -127, avg = -127;
  uint32_t frames = 0, age = 0xFFFFFFFF;
  bool haveDev = false;
  int tx = -59;

  if (selKind == 1) {
    BleDev* d = findBle(selMac);
    if (d) {
      haveDev = true;
      rssi = d->rssi; peak = d->peak; avg = (int)lroundf(d->filt);
      frames = d->advCount; age = now - d->lastMs;
      tx = (d->txPower != -127) ? d->txPower : -59;
    }
  } else if (selKind >= 2) {
    WifiDev* d = findWifi(selKind, selMac);
    if (d) {
      haveDev = true;
      rssi = d->rssi; peak = d->peak; avg = (int)lroundf(d->filt);
      frames = d->frames; age = now - d->lastMs;
      tx = -45;
    }
  }

  if (!haveDev) {
    drawTextMC("Device not in table", SIG_NODEV_X, SIG_NODEV_Y, 2, C_MUTED);
    return;
  }

  bool lost = (age > 4000);
  uint16_t col = lost ? C_MUTED : rssiColor(rssi);

  // left column (padded from the screen edge): big number, proximity,
  // distance, averages
  const int rx = SIG_RX;
  char buf[28];
  snprintf(buf, sizeof(buf), "%d", rssi);
  drawTextTL(buf, rx, SIG_RSSI_Y, 4, col);
  drawTextTL("dBm", rx + SIG_DBM_DX, SIG_DBM_Y, 2, C_MUTED);

  const char* prox;
  if (lost) prox = "SEARCHING";
  else if (rssi > -55) prox = "VERY CLOSE";
  else if (rssi > -68) prox = "CLOSE";
  else if (rssi > -80) prox = "NEAR";
  else prox = "FAR";
  drawTextTL(prox, rx, SIG_PROX_Y, 2, lost ? C_AMBER : rssiColor(rssi));

  if (!lost) {
    float dist = powf(10.0f, (float)(tx - avg) / 20.0f);
    if (dist < 0.2f) dist = 0.2f;
    if (dist > 999.0f) dist = 999.0f;
    if (dist < 10.0f) snprintf(buf, sizeof(buf), "~%.1f m away", dist);
    else snprintf(buf, sizeof(buf), "~%.0f m away", dist);
    drawTextTL(buf, rx, SIG_DIST_Y, 2, C_MUTED);
  } else {
    if (age > 100000UL) snprintf(buf, sizeof(buf), "searching...");
    else snprintf(buf, sizeof(buf), "no signal %lus", (unsigned long)(age / 1000));
    drawTextTL(buf, rx, SIG_DIST_Y, 2, C_MUTED);
  }

  char sbuf[48];
  snprintf(sbuf, sizeof(sbuf), "avg %d  pk %d", avg, peak);
  drawTextTL(sbuf, rx, SIG_AVG_Y, 1, C_MUTED);
  char abuf[32];
  if (age < 100000UL) snprintf(abuf, sizeof(abuf), "seen %lu  %.1f s ago", (unsigned long)frames, (float)age / 1000.0f);
  else snprintf(abuf, sizeof(abuf), "seen %lu  lost", (unsigned long)frames);
  drawTextTL(abuf, rx, SIG_SEEN_Y, 1, lost ? C_AMBER : C_MUTED);
}

void drawLocateHistory() {
#if BOARD_CROWPANEL_7
  const int cx = 16, cy = 348, cw = 768, ch = 64, lx = 28, ly = 350;
  const int x0 = 34, x1 = 768, yTop = 370, yBot = 402, dotR = 4;
#else
  const int cx = 8, cy = 168, cw = 304, ch = 38, lx = 14, ly = 170;
  const int x0 = 16, x1 = 304, yTop = 180, yBot = 201, dotR = 2;
#endif
  tft.fillRoundRect(cx, cy, cw, ch, CARD_RADIUS, C_CARD);
  tft.drawRoundRect(cx, cy, cw, ch, CARD_RADIUS, C_EDGE);
  drawTextTL("signal history 20 s", lx, ly, 1, C_MUTED);

  // grid lines at -40, -60, -80 dBm
  for (int v = -40; v >= -80; v -= 20) {
    int gy = yBot - (int)((v + 100) * (yBot - yTop) / 70.0f);
    tft.drawFastHLine(x0, gy, x1 - x0, C_TRACK);
  }
  if (histCount < 2) return;

  int prevX = 0, prevY = 0;
  for (int k = 0; k < histCount; k++) {
    int idx = (histHead + HIST_N - histCount + 1 + k) % HIST_N;
    int v = hist[idx];
    int x = x0 + k * (x1 - x0) / (HIST_N - 1);
    int y = yBot - (int)((v + 100) * (yBot - yTop) / 70.0f);
    y = constrain(y, yTop - 4, yBot);
    if (k > 0) tft.drawLine(prevX, prevY, x, y, C_ACCENT);
    prevX = x;
    prevY = y;
  }
  tft.fillCircle(prevX, prevY, dotR, C_AMBER);
}

void drawBeepBtn() {
  drawButton(BEEP_X, BEEP_Y, BEEP_W, BEEP_H, beepOn ? "Beep ON" : "Beep OFF", beepOn ? C_GREEN : C_CARD, beepOn ? C_DARK : C_TEXT);
}

void drawLocateBottom() {
  tft.fillRect(0, LOC_BOTTOM_Y, SCR_W, SCR_H - LOC_BOTTOM_Y, C_BG);
  drawBeepBtn();
#if BOARD_CROWPANEL_7
  drawTextMC("Walk slowly. Peak = closest.", 503, 446, 1, C_MUTED);
#else
  drawTextMC("RGB LED = signal level", 214, 216, 1, C_MUTED);
  drawTextMC("Walk slowly. Peak = closest.", 214, 228, 1, C_MUTED);
#endif
}

void enterLocate() {
  histCount = 0;
  histHead = 0;
  lastHistMs = 0;
  lastLocDraw = 0;
  lastLocHeader = 0;
  beepNextMs = 0;
  beepOffMs = 0;
  toneOff();
  meterVal = -100.0f;
  meterPeak = -100.0f;
  meterDrawn = false;
  lastMeterMs = 0;
  meterPeakMs = 0;

  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, SCR_W, TOP_H, C_TOPBAR);
  tft.fillRect(0, TOP_H - 1, SCR_W, 1, C_EDGE);
  drawButton(BACK_X, BACK_Y, BACK_W, BACK_H, "< Back", C_CARD, C_TEXT);
#if BOARD_CROWPANEL_7
  drawTextTL("Locate", 160, 12, 2, C_TEXT);
#else
  drawTextTL("Locate", 68, 8, 2, C_TEXT);
#endif

  uint32_t now = millis();
  drawLocateHeader();
  drawMeterFace();
  meterDrawn = false;
  paintMeterNeedle();
  drawLocateSignal(now);
  drawLocateHistory();
  drawLocateBottom();
  applyLocateLed();
  char sms[18];
  macToStr(selMac, sms);
  if (selKind >= 2) {
    WifiDev* d = findWifi(selKind, selMac);
    Serial.printf("LOCATE: WiFi %s ch=%u\n", sms, d ? d->ch : 0);
  } else {
    Serial.printf("LOCATE: BLE %s\n", sms);
  }
}

void updateLocate() {
  uint32_t now = millis();

  if (touch.justPressed) {
    if (touch.y < TOP_H && touch.x < BACK_X + BACK_W + 4) {
      setScreen(SCR_SCAN);
      return;
    }
    if (touch.x >= BEEP_X && touch.x <= BEEP_X + BEEP_W &&
        touch.y >= BEEP_Y - 2 && touch.y <= BEEP_Y + BEEP_H + 2) {
      beepOn = !beepOn;
      if (!beepOn) toneOff();
      beepNextMs = 0;
      drawBeepBtn();
      Serial.printf("BEEP: %s\n", beepOn ? "on" : "off");
    }
  }

  // read current device
  int avg = -127, rssi = -127;
  bool recent = false;
  if (selKind == 1) {
    BleDev* d = findBle(selMac);
    if (d) { avg = (int)lroundf(d->filt); rssi = d->rssi; recent = (now - d->lastMs) < 4000; }
  } else if (selKind >= 2) {
    WifiDev* d = findWifi(selKind, selMac);
    if (d) { avg = (int)lroundf(d->filt); rssi = d->rssi; recent = (now - d->lastMs) < 4000; }
  }

  // analog meter: move the needle 10 times per second. It holds the last RSSI
  // while the device is still recent, then falls to the floor when lost.
  if (lastMeterMs == 0 || now - lastMeterMs >= METER_REFRESH_MS) {
    lastMeterMs = now;
    updateMeter(rssi, recent, now);
  }

  // history sample
  if (lastHistMs == 0 || now - lastHistMs >= HIST_MS) {
    lastHistMs = now;
    pushHist(recent ? avg : -100);
  }

  // beeper: faster and higher as the signal gets stronger
  if (beepOn && recent && avg > -120) {
    if (beepNextMs == 0) beepNextMs = now;
    if (now >= beepNextMs) {
      int r = constrain(avg, -95, -35);
      uint32_t period = (uint32_t)map(r, -95, -35, 1300, 220);
      int freq = map(r, -95, -35, 750, 1800);
      beepOut(freq);
      beepOffMs = now + 45;
      beepNextMs = now + period;
    }
  }
  if (beepOffMs && now >= beepOffMs) {
    beepOff();
    beepOffMs = 0;
  }

  // Periodic redraw: details and signal once every 1 s. Meter needle, history
  // sampling, beeper and LED keep running in the background.
  if (lastLocDraw == 0 || now - lastLocDraw >= LOCATE_REFRESH_MS) {
    lastLocDraw = now;
    lastLocHeader = now;
    drawLocateHeader();
    drawLocateSignal(now);
    drawLocateHistory();
    Serial.printf("METER: rssi=%d needle=%d peak=%d\n", recent ? rssi : -100,
                  (int)lroundf(meterVal), (int)lroundf(meterPeak));
  }
  applyLocateLed();
}

// ---------------------------------------------------------------- screen switch
void setScreen(Screen s) {
  if (screen == SCR_LOCATE && s != SCR_LOCATE) {
    toneOff();
    setLedOff();
    beepOn = false;
  }
  screen = s;
  Serial.printf("SCREEN: %s\n", s == SCR_SCAN ? "SCAN" : (s == SCR_LOCATE ? "LOCATE" : "CALIB"));
  if (s == SCR_SCAN) enterScan();
  else if (s == SCR_LOCATE) enterLocate();
}

// ---------------------------------------------------------------- serial commands
void printBleList() {
  Serial.printf("BLE devices: %d\n", bleCount);
  char ms[18];
  for (int i = 0; i < bleCount; i++) {
    BleDev* d = &bleDevs[i];
    macToStr(d->mac, ms);
    const char* mf = mfgLookup(d->mfgId);
    if (!mf) mf = ouiLookup(d->mac);
    if (!mf) mf = nameHint(d->name);
    Serial.printf("  %4d avg %4d pk %4d adv %5lu  %s %s  \"%s\"  %s\n", d->rssi, (int)lroundf(d->filt), d->peak,
                  (unsigned long)d->advCount, ms, (d->addrType == 0 || d->addrType == 2) ? "pub" : "rnd",
                  d->name, mf ? mf : "-");
  }
}

void printWifiList() {
  char ms[18];
  for (int kind = 2; kind <= 3; kind++) {
    WifiDev* arr = (kind == 3) ? wifiStations : wifiClients;
    int cnt = (kind == 3) ? wifiStationCount : wifiClientCount;
    Serial.printf("%s: %d\n", kind == 3 ? "802.11 stations" : "802.11 clients", cnt);
    for (int i = 0; i < cnt; i++) {
      WifiDev* d = &arr[i];
      macToStr(d->mac, ms);
      const char* vend = ouiLookup(d->mac);
      const char* apName = (kind == 3) ? apSsidFor(d->bssid) : nullptr;
      if (kind == 3) {
        char bm[18];
        macToStr(d->bssid, bm);
        Serial.printf("  %4d avg %4d pk %4d ch %2u frames %6lu  %s  ap %s \"%s\"  %s\n", d->rssi,
                      (int)lroundf(d->filt), d->peak, d->ch, (unsigned long)d->frames, ms, bm,
                      apName ? apName : "?", vend ? vend : (isRandomMac(d->mac) ? "random MAC" : ""));
      } else {
        Serial.printf("  %4d avg %4d pk %4d ch %2u frames %6lu  %s  probe \"%s\"  %s\n", d->rssi,
                      (int)lroundf(d->filt), d->peak, d->ch, (unsigned long)d->frames, ms, d->probe,
                      vend ? vend : (isRandomMac(d->mac) ? "random MAC" : ""));
      }
    }
  }
}

void handleSerialCommands() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'b' || c == 'B') printBleList();
    else if (c == 'w' || c == 'W') printWifiList();
    else if (c == 'p' || c == 'P') { paused = !paused; invalidateScanList(); Serial.printf("SCAN: %s\n", paused ? "paused" : "resumed"); }
    else if (c == 'c' || c == 'C') {
      portENTER_CRITICAL(&devMux);
      bleCount = 0; wifiClientCount = 0; wifiStationCount = 0; apCount = 0;
      portEXIT_CRITICAL(&devMux);
      invalidateScanList();
      Serial.println(F("TABLES: cleared"));
    }
    else if (c == 't' || c == 'T') { selectTab((scanTab + 1) % 3); }
    else if (c == 'x' || c == 'X') {
      if (screen != SCR_SCAN) setScreen(SCR_SCAN);
      if (!openLocateItem(0)) Serial.println(F("LOCATE: no devices in open tab"));
    }
#if BOARD_CROWPANEL_7
    else if (c == 'g' || c == 'G') {
      gtVerbose = !gtVerbose;
      gtLastLogSt = 0xFF;
      gtLastLogMs = 0;
      Serial.printf("GTV: %s\n", gtVerbose ? "on" : "off");
    }
#endif
    else if (c == 'l' || c == 'L') { toggleLog(); invalidateScanList(); }
    else if (c == '1') toggleBleScan();
    else if (c == '2') toggleWifiScan();
    else if (c == 'i' || c == 'I') {
      Serial.printf("INFO heap=%uKB ble=%d clients=%d stations=%d tab=%d phase=%d bleActive=%d wifiActive=%d paused=%d log=%d scanBle=%d scanWifi=%d lockCh=%u\n",
                    (unsigned)(ESP.getFreeHeap() / 1024), bleCount, wifiClientCount, wifiStationCount, scanTab,
                    (int)phase, bleActive ? 1 : 0, wifiActive ? 1 : 0, paused ? 1 : 0, logEnabled ? 1 : 0,
                    scanBle ? 1 : 0, scanWifi ? 1 : 0, wifiLocked ? lockedCh : 0);
    }
    else if (c == '?' || c == 'h' || c == 'H') {
      Serial.println(F("Commands: b=BLE list  w=Wi-Fi lists  t=next tab  x=locate first  p=pause  c=clear  l=log on/off  1=BLE on/off  2=WiFi on/off  i=info  ?=help"));
#if BOARD_CROWPANEL_7
      Serial.println(F("Extra (CrowPanel): g=touch report log on/off"));
#endif
    }
  }
}

// ---------------------------------------------------------------- setup / loop
void initRadios() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  // Keep the default WiFi modem sleep (WIFI_PS_MIN_MODEM).
  // WIFI_PS_NONE makes esp_bt_controller_enable abort in the coexistence code.
  esp_wifi_get_mac(WIFI_IF_STA, ownMac);
  esp_wifi_set_channel(CH_MIN, WIFI_SECOND_CHAN_NONE);

  NimBLEDevice::init("");
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new BleAdvCallbacks(), false);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  scan->setDuplicateFilter(false);

  char ms[18];
  macToStr(ownMac, ms);
  Serial.printf("RADIO: ready, own STA MAC %s (BLE scanner: NimBLE)\n", ms);
}

void setup() {
  Serial.begin(115200);
  delay(100);

#if BOARD_CROWPANEL_7
  initTouchCrow();
  tft.init();            // LovyanGFX RGB565 panel, framebuffer in PSRAM
  pinMode(PIN_TFT_BL, OUTPUT);
  digitalWrite(PIN_TFT_BL, HIGH);   // backlight on after the panel is up
  calValid = true;       // capacitive touch: no calibration needed
  initSoundCrow();       // NS4168 I2S amplifier (Locate beeper)
#else
  ts.begin();          // bit-banged touch; takes no SPI peripheral
  tft.init();
  tft.setRotation(1);  // landscape 320 x 240

  // LEDC channels: 0 speaker, 1 R, 2 G, 3 B, 4 backlight
  ledcSetup(0, 1000, 10);
  ledcAttachPin(PIN_SPEAKER, 0);
  ledcWrite(0, 0);

  ledcSetup(1, 5000, 8);
  ledcAttachPin(PIN_LED_R, 1);
  ledcSetup(2, 5000, 8);
  ledcAttachPin(PIN_LED_G, 2);
  ledcSetup(3, 5000, 8);
  ledcAttachPin(PIN_LED_B, 3);
  setLedOff();

  ledcSetup(4, 5000, 8);
  ledcAttachPin(PIN_TFT_BL, 4);
  ledcWrite(4, 255);   // full backlight

  loadCalibration();
#endif

  Serial.println();
  Serial.println(F("=== CYD Scout (BLE & Wi-Fi device finder) ==="));
  Serial.printf("Chip: %s rev %d, %d core(s) @ %u MHz\n", ESP.getChipModel(), ESP.getChipRevision(),
                ESP.getChipCores(), (unsigned)ESP.getCpuFreqMHz());
#if BOARD_CROWPANEL_7
  Serial.printf("Board: Elecrow CrowPanel 7.0 (800x480 RGB, GT911), PSRAM %u KB\n",
                (unsigned)(ESP.getPsramSize() / 1024));
  Serial.printf("Flash: %u MB, free heap: %u KB, free PSRAM: %u KB\n", (unsigned)(ESP.getFlashChipSize() / 1048576),
                (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(ESP.getFreePsram() / 1024));
#else
  Serial.printf("Flash: %u MB, free heap: %u KB\n", (unsigned)(ESP.getFlashChipSize() / 1048576),
                (unsigned)(ESP.getFreeHeap() / 1024));
#endif
  Serial.println(F("Commands: b=BLE list  w=Wi-Fi lists  t=next tab  x=locate first  p=pause  c=clear  l=log on/off  1=BLE on/off  2=WiFi on/off  i=info  ?=help"));
#if BOARD_CROWPANEL_7
  Serial.println(F("Calibration: not needed (capacitive touch)"));
#else
  if (calValid) Serial.println(F("Calibration: stored in NVS (namespace rfscout)"));
  else Serial.println(F("Calibration: not set - starting calibration"));
#endif

  if (ensureSD()) {
    Serial.printf("SD: mounted, %llu MB, SPI %u kHz\n", (unsigned long long)(SD.cardSize() / 1048576ULL),
                  (unsigned)(sdSpeed / 1000));
  } else {
    Serial.println(F("SD: no card detected"));
  }

  // Splash
  tft.fillScreen(C_BG);
#if BOARD_CROWPANEL_7
  drawTextMC("RF Scout", 400, 180, 4, C_ACCENT);
  drawTextMC("BLE & Wi-Fi device finder", 400, 256, 2, C_TEXT);
  drawTextMC("Tap a device to locate it", 400, 300, 1, C_MUTED);
#else
  drawTextMC("RF Scout", 160, 88, 4, C_ACCENT);
  drawTextMC("BLE & Wi-Fi device finder", 160, 124, 2, C_TEXT);
  drawTextMC("Tap a device to locate it", 160, 148, 1, C_MUTED);
#endif
  Serial.println(F("Splash shown"));
  delay(900);

  initRadios();

  if (!calValid) startCalibration(SCR_SCAN);
  else setScreen(SCR_SCAN);
  Serial.println(F("=== ready ==="));
}

void loop() {
  handleSerialCommands();
  uint32_t now = millis();
  pollTouch();
  radioTask();
#if BOARD_CROWPANEL_7
  crowSoundService();
#endif

  if (logEnabled && now - logLastMs >= 2000) {
    logLastMs = now;
    flushLog(now);
  }

  switch (screen) {
    case SCR_SCAN:    updateScan();        break;
    case SCR_LOCATE:  updateLocate();      break;
    case SCR_CALIB:   updateCalibration(); break;
  }
}
