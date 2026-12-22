// CYD Scout - BLE & 802.11 client finder for the ESP32-2432S028R
// "Cheap Yellow Display" (ESP32-WROOM-32, 320x240 TFT, touch, microSD),
// the RockBase NM-CYD-C5 "Rocky" (ESP32-C5, dual-band 2.4/5 GHz Wi-Fi 6,
// 320x240 ST7789 shared-SPI display, XPT2046 touch; BOARD_ESP32_C5), and the
// Elecrow CrowPanel 7.0-inch ESP32-S3 board (BOARD_CROWPANEL_7: 800x480 RGB
// panel, GT911 touch, S3 with 8 MB PSRAM).
//
// The CYD and NM-CYD-C5 builds draw in the 320x240 coordinate space. The
// CrowPanel 7.0 build draws a native 800x480 layout with native LovyanGFX
// fonts, so text and shapes are not stretched. Touch maps 1:1 on Crow.
//
// What it does:
//   - Passive BLE scan (NimBLE): address, type, name, manufacturer ID,
//     TX power, RSSI, average RSSI, peak RSSI, advertisement count.
//   - Passive 2.4 GHz Wi-Fi capture (promiscuous mode, channels 1..13):
//     identifies clients from data and management frames. Shows MAC, vendor
//     hint, probe request SSID, channel, frame count and RSSI. On the
//     ESP32-C5 the radio also scans 5 GHz (Wi-Fi 6) channels: the channels
//     the radio can tune are probed at boot and added to the same hop list.
//   - Locate screen: analog RSSI meter with a moving needle, big signal
//     readout, smoothed "average" RSSI, peak hold, 20-second history graph,
//     rough distance estimate, beeper that speeds up as the signal gets
//     stronger, RGB LED that turns green when close.
//   - Optional CSV log on the microSD card (/rfscout.csv).
//
// The ESP32 has one radio, so scanning is time-sliced: 2.5 s of BLE scan,
// then one Wi-Fi phase (channels x 250 ms: 3.25 s on CYD/Crow, 9.5 s when the
// C5 scans 13 2.4 GHz plus 25 5 GHz channels). While the Locate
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
#ifndef BOARD_ESP32_C5
#define BOARD_ESP32_C5 0
#endif

// CYD and Rocky can rotate the HMI 90 degrees clockwise from landscape.
// CYD: 4 steps. Rocky (C5): 2 upright steps (landscape and portrait).
#if !BOARD_CROWPANEL_7
#define UI_ROTATE 1
#else
#define UI_ROTATE 0
#endif
#if BOARD_ESP32_C5
#define UI_ROT_STEPS 2
#else
#define UI_ROT_STEPS 4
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
#if !BOARD_ESP32_C5
#include <XPT2046_Bitbang.h>
#endif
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
#elif BOARD_ESP32_C5
// RockBase NM-CYD-C5 (ESP32-C5). Display pins are set in TFT_eSPI build
// flags; the microSD and XPT2046 touch share that SPI bus.
#define PIN_TFT_BL   25
#define PIN_LED_RGB  27      // single WS2812 RGB LED
#define SD_SCK       6
#define SD_MISO      2
#define SD_MOSI      7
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
// CYD and Rocky: layout geometry is chosen at run time for the current HMI
// rotation: landscape 320x240 or portrait 240x320.
struct UiGeo {
  int scr_w, scr_h, top_h, list_y, list_x, list_w, row_h, row_box_h, rows;
  int scroll_x, row_pad, row_text_pad, row_gap, row_val_w, row_second_dy, row_val_peak_dy;
  int row_radius, card_radius, btn_radius;
  int bottom_y, scan_btn_y, scan_btn_h, btn1_x, btn1_w, btn2_x, btn2_w, btn3_x, btn3_w;
  int scroll_pad, scroll_w, scroll_btn_h, scroll_dn_dy, scroll_r, scroll_tri_w, scroll_tri_h, scroll_page_dy;
  int tab_y, tab_h;
  int stat_cx, stat_count_y, stat_count_clr_y, stat_count_clr_h, stat_radio_y, stat_radio_clr_y, stat_radio_clr_h, stat_left_w;
  int empty_cx, empty_y1, empty_y2;
  int back_x, back_y, back_w, back_h, beep_x, beep_y, beep_w, beep_h, loc_bottom_y, loc_hdr_h, loc_hdr_x;
  int loc_hdr_y1, loc_hdr_y2, loc_hdr_y3;
  int sig_clear_y, sig_clear_h, sig_rx, sig_rssi_y, sig_dbm_dx, sig_dbm_y, sig_prox_y, sig_dist_y, sig_avg_y, sig_seen_y;
  int sig_nodev_x, sig_nodev_y;
  int meter_x, meter_y, meter_w, meter_h, meter_cx, meter_cy, meter_r;
  int meter_needle_r1, meter_peak_r0, meter_peak_r1, meter_tick_long, meter_tick_short, meter_hub_r;
  int meter_needle_thick, meter_peak_thick, meter_label_dx, meter_label_dy, meter_end_dx, meter_end_dy, meter_dbm_dy;
};
UiGeo G;
#define SCR_W G.scr_w
#define SCR_H G.scr_h
#define TOP_H G.top_h
#define LIST_Y G.list_y
#define LIST_X G.list_x
#define LIST_W G.list_w
#define ROW_H G.row_h
#define ROW_BOX_H G.row_box_h
#define ROWS G.rows
#define SCROLL_X G.scroll_x
#define ROW_PAD G.row_pad
#define ROW_TEXT_PAD G.row_text_pad
#define ROW_GAP G.row_gap
#define ROW_VAL_W G.row_val_w
#define ROW_SECOND_DY G.row_second_dy
#define ROW_VAL_PEAK_DY G.row_val_peak_dy
#define ROW_RADIUS G.row_radius
#define CARD_RADIUS G.card_radius
#define BTN_RADIUS G.btn_radius
#define BOTTOM_Y G.bottom_y
#define SCAN_BTN_Y G.scan_btn_y
#define SCAN_BTN_H G.scan_btn_h
#define BTN1_X G.btn1_x
#define BTN1_W G.btn1_w
#define BTN2_X G.btn2_x
#define BTN2_W G.btn2_w
#define BTN3_X G.btn3_x
#define BTN3_W G.btn3_w
#define SCROLL_PAD G.scroll_pad
#define SCROLL_W G.scroll_w
#define SCROLL_BTN_H G.scroll_btn_h
#define SCROLL_DN_DY G.scroll_dn_dy
#define SCROLL_R G.scroll_r
#define SCROLL_TRI_W G.scroll_tri_w
#define SCROLL_TRI_H G.scroll_tri_h
#define SCROLL_PAGE_DY G.scroll_page_dy
#define TAB_Y G.tab_y
#define TAB_H G.tab_h
#define STAT_CX G.stat_cx
#define STAT_COUNT_Y G.stat_count_y
#define STAT_COUNT_FONT 1
#define STAT_COUNT_CLR_Y G.stat_count_clr_y
#define STAT_COUNT_CLR_H G.stat_count_clr_h
#define STAT_RADIO_Y G.stat_radio_y
#define STAT_RADIO_CLR_Y G.stat_radio_clr_y
#define STAT_RADIO_CLR_H G.stat_radio_clr_h
#define STAT_LEFT_W G.stat_left_w
#define EMPTY_CX G.empty_cx
#define EMPTY_Y1 G.empty_y1
#define EMPTY_Y2 G.empty_y2
#define BACK_X G.back_x
#define BACK_Y G.back_y
#define BACK_W G.back_w
#define BACK_H G.back_h
#define BEEP_X G.beep_x
#define BEEP_Y G.beep_y
#define BEEP_W G.beep_w
#define BEEP_H G.beep_h
#define LOC_BOTTOM_Y G.loc_bottom_y
#define LOC_HDR_H G.loc_hdr_h
#define LOC_HDR_X G.loc_hdr_x
#define LOC_HDR_Y1 G.loc_hdr_y1
#define LOC_HDR_Y2 G.loc_hdr_y2
#define LOC_HDR_Y3 G.loc_hdr_y3
#define SIG_CLEAR_Y G.sig_clear_y
#define SIG_CLEAR_H G.sig_clear_h
#define SIG_RX G.sig_rx
#define SIG_RSSI_Y G.sig_rssi_y
#define SIG_DBM_DX G.sig_dbm_dx
#define SIG_DBM_Y G.sig_dbm_y
#define SIG_PROX_Y G.sig_prox_y
#define SIG_DIST_Y G.sig_dist_y
#define SIG_AVG_Y G.sig_avg_y
#define SIG_SEEN_Y G.sig_seen_y
#define SIG_NODEV_X G.sig_nodev_x
#define SIG_NODEV_Y G.sig_nodev_y
#define METER_X G.meter_x
#define METER_Y G.meter_y
#define METER_W G.meter_w
#define METER_H G.meter_h
#define METER_CX G.meter_cx
#define METER_CY G.meter_cy
#define METER_R G.meter_r
#define METER_NEEDLE_R1 G.meter_needle_r1
#define METER_PEAK_R0 G.meter_peak_r0
#define METER_PEAK_R1 G.meter_peak_r1
#define METER_TICK_LONG G.meter_tick_long
#define METER_TICK_SHORT G.meter_tick_short
#define METER_HUB_R G.meter_hub_r
#define METER_NEEDLE_THICK G.meter_needle_thick
#define METER_PEAK_THICK G.meter_peak_thick
#define METER_LABEL_DX G.meter_label_dx
#define METER_LABEL_DY G.meter_label_dy
#define METER_END_DX G.meter_end_dx
#define METER_END_DY G.meter_end_dy
#define METER_DBM_DY G.meter_dbm_dy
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
// Wi-Fi phase length = channels in the scan list x HOP_MS (see wifiPhaseMs()).
#define HOP_MS         250
#define CH_MIN         1
#define CH_MAX         13

// ---------------------------------------------------------------- tables
#define MAX_BLE        40
#define MAX_WIFI       40
#define NAME_LEN       20
#define SSID_LEN       32
#define MAX_PROBES     4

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
#if !BOARD_ESP32_C5
XPT2046_Bitbang ts(TOUCH_MOSI, TOUCH_MISO, TOUCH_CLK, TOUCH_CS, 320, 240);
SPIClass sdSPI(VSPI);
#endif
// Rocky has no separate sdSPI: the microSD card uses the display SPI bus (SPI).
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
  uint32_t firstMs;                  // first sighting (uptime ms)
  uint32_t lastMs;                   // last sighting (uptime ms)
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
  uint32_t firstMs;                  // first sighting (uptime ms)
  uint32_t lastMs;
  bool     isProbe;
  bool     isData;
  bool     wildcard;                 // wildcard probe request seen
  uint8_t  probeCount;               // distinct probed SSIDs in probes[]
  char     probes[MAX_PROBES][SSID_LEN + 1];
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
  bool     hidden;      // beacon with empty SSID seen, name not known yet
  uint8_t  ch;
  int8_t   rssi;
  uint32_t lastMs;
};
ApInfo aps[MAX_AP];
int    apCount = 0;

struct ListItem {
  uint8_t mac[6];
  int8_t  rssi;   // live RSSI value shown on the row
  float   avg;    // smoothed RSSI (same value as the Locate avg field), sort key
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
  char     primary[40];
  char     secondary[56];
  uint16_t tcol;
  int      rssi;
  int      peak;
  uint16_t col;
};

// ---------------------------------------------------------------- app state
enum Screen : uint8_t { SCR_SCAN, SCR_LOCATE, SCR_CALIB, SCR_CONFIG, SCR_RFALL };
enum RadioPhase : uint8_t { RP_IDLE, RP_BLE, RP_WIFI };

Screen screen = SCR_SCAN;
Screen calReturn = SCR_SCAN;

// Scan toggles live on the Settings screen and start OFF at boot.
bool scanBle = false;
bool scanWifi24 = false;
// 2.4 GHz channel mask: bit 0 = channel 1 ... bit 12 = channel 13.
// All channels are checked at boot. RAM only, like the scan toggles.
uint16_t wifi24Mask = 0x1FFF;
bool scanWifi5 = false;    // only used on the ESP32-C5 (Rocky)
bool blePassive = false;   // false = active BLE scan (default), true = passive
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

// Channel plan. CYD and Crow scan 2.4 GHz channels 1..13. The ESP32-C5 adds
// the 5 GHz channels its radio can tune (probed at boot).
#define MAX_SCAN_CH 48
uint8_t scanCh[MAX_SCAN_CH];
int     scanChCount = 13;
uint8_t hopIdx = 12;
#if BOARD_ESP32_C5
int     wifi5gCount = 0;
// All 5 GHz channels the ESP-IDF 5.5 esp_wifi header names (36..177).
static const uint8_t CH5_CAND[] = {36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108,
                                   112, 116, 120, 124, 128, 132, 136, 140, 144,
                                   149, 153, 157, 161, 165, 169, 173, 177};
#define CH5_CAND_COUNT (int)(sizeof(CH5_CAND) / sizeof(CH5_CAND[0]))
// 5 GHz channel mask: bit i = CH5_CAND[i] is scanned. All channels on at boot.
// RAM only, like wifi24Mask.
uint32_t wifi5Mask = (1u << CH5_CAND_COUNT) - 1u;
static int tunedBand = -1;   // 0 = 2.4 GHz, 1 = 5 GHz
#endif

// RFall screen state: one locked channel, CSI amplitude per subcarrier.
#define RF_SUBS        52      // 20 MHz data subcarriers (-26..-1, +1..+26); DC not shown
// Relative-dB calibration to the Rocky (ESP32-C5) colour scale. Rocky is the
// reference (gain 1, offset 0). Crow and CYD CSI is flatter/hotter than Rocky
// on the same channel, so their relative dB is mapped to Rocky's scale. Fit
// from a simultaneous ch 6 capture of all three boards (quantile match of the
// 52 subcarrier values, p5..p95; RMS 0.4 dB for Crow, 0.5 dB for CYD).
#if BOARD_CROWPANEL_7
#define RF_DB_GAIN     1.284f
#define RF_DB_OFF      1.59f
#elif BOARD_ESP32_C5
#define RF_DB_GAIN     1.0f
#define RF_DB_OFF      0.0f
#else
#define RF_DB_GAIN     1.084f
#define RF_DB_OFF      1.57f
#endif
#define RFALL_SLOT_MS  400     // one waterfall row per slot
#define RFALL_MAX_ROWS 120
struct RfGeom { int plotX, plotY, plotW, plotH, rows, rowH, labelH; };
RfGeom rg;
bool     rfActive = false;
bool     rfCsiStarted = false;
uint8_t  rfBand = 0;           // 0 = 2.4 GHz, 1 = 5 GHz
uint8_t  rfCh = 0;
uint8_t  rfMap[RF_SUBS];       // display column -> CSI buffer subcarrier index
uint32_t rfLastSlot = 0, rfLogMs = 0;
uint16_t rfCount = 0, rfHead = 0;
uint8_t  rfHist[RFALL_MAX_ROWS][RF_SUBS];
volatile uint32_t rfAcc[RF_SUBS];
volatile uint32_t rfAccFrames = 0;
uint32_t rfLastFrames = 0, rfLastMax = 0;
uint16_t rfPal[256];

// locate screen
#if BOARD_CROWPANEL_7
#define LOC_FONT1_H 16
#define LOC_FONT2_H 32
#define LOC_FONT4_H 48
#else
#define LOC_FONT1_H 8
#define LOC_FONT2_H 16
#define LOC_FONT4_H 26
#endif
int8_t   hist[HIST_N];
uint8_t  histCount = 0, histHead = 0;
uint32_t lastHistMs = 0, lastLocDraw = 0, lastLocHeader = 0;

// Locate redraw cache: a text field redraws only when its text or colour changes.
struct LocField {
  bool valid;
  uint16_t col;
  char text[96];
};
LocField locHdrF[3];           // header lines
LocField locSigF[5];           // RSSI, proximity, distance, avg/peak, seen
bool     locHdrValid = false;
uint8_t  locSigState = 0;      // 0 = not drawn, 1 = device shown, 2 = device gone
struct LocHistCache {
  bool valid;
  uint8_t count, head;
};
LocHistCache locHist;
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
RowView  rowView[8];   // max rows across landscape and portrait layouts
bool     rowsShown = false;
int8_t   emptyKeyShown = -1;
char     scanCountText[44] = "";
uint16_t scanCountCol = 0;
char     scanRadioText[28] = "";
uint16_t scanRadioCol = 0;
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

// CYD calibration targets and message positions. Defaults are landscape.
int   calTargetX[3] = {20, 300, 20};
int   calTargetY[3] = {20, 20, 210};
int   calMsgX = 160, calMsgY = 58, calLblX = 160, calLblY = 210;

#if UI_ROTATE
int uiRot = 1;   // 1 = 90 CW portrait (default), 0 = landscape; CYD also uses 2 = 180, 3 = 270

static void setLandscapeGeo() {
  G.scr_w = 320; G.scr_h = 240; G.top_h = 30; G.list_y = 54; G.list_x = 6; G.list_w = 284;
  G.row_h = 28; G.row_box_h = 27; G.rows = 5; G.scroll_x = 294; G.row_pad = 6; G.row_text_pad = 6;
  G.row_gap = 2; G.row_val_w = 52; G.row_second_dy = 16; G.row_val_peak_dy = 16;
  G.row_radius = 5; G.card_radius = 5; G.btn_radius = 6;
  G.bottom_y = 194; G.scan_btn_y = 199; G.scan_btn_h = 34;
  G.btn1_x = 8; G.btn1_w = 96; G.btn2_x = 110; G.btn2_w = 104; G.btn3_x = 220;
#if BOARD_ESP32_C5
  G.btn3_w = 92;   // no corner rotate button on Rocky scan screens
#else
  G.btn3_w = 64;   // leaves room for the corner rotate button
#endif
  G.scroll_pad = 0; G.scroll_w = 22; G.scroll_btn_h = 26; G.scroll_dn_dy = 30; G.scroll_r = 5;
  G.scroll_tri_w = 6; G.scroll_tri_h = 5; G.scroll_page_dy = 68;
  G.tab_y = 3; G.tab_h = 23;
  G.stat_cx = 8; G.stat_count_y = 33; G.stat_count_clr_y = 32; G.stat_count_clr_h = 10;
  G.stat_radio_y = 43; G.stat_radio_clr_y = 42; G.stat_radio_clr_h = 12; G.stat_left_w = 224;
  G.empty_cx = 146; G.empty_y1 = 100; G.empty_y2 = 122;
  G.back_x = 6; G.back_y = 4; G.back_w = 54; G.back_h = 22;
  G.beep_x = 8; G.beep_y = 208; G.beep_w = 100; G.beep_h = 28;
  G.loc_bottom_y = 206; G.loc_hdr_h = 48; G.loc_hdr_x = 10;
  G.loc_hdr_y1 = 36; G.loc_hdr_y2 = 54; G.loc_hdr_y3 = 65;
  G.sig_clear_y = 78; G.sig_clear_h = 90; G.sig_rx = 10; G.sig_rssi_y = 80;
  G.sig_dbm_dx = 72; G.sig_dbm_y = 90; G.sig_prox_y = 112; G.sig_dist_y = 130;
  G.sig_avg_y = 148; G.sig_seen_y = 157; G.sig_nodev_x = 84; G.sig_nodev_y = 118;
  G.meter_x = 168; G.meter_y = 80; G.meter_w = 146; G.meter_h = 84;
  G.meter_cx = 241; G.meter_cy = 152; G.meter_r = 48; G.meter_needle_r1 = 38;
  G.meter_peak_r0 = 31; G.meter_peak_r1 = 40; G.meter_tick_long = 41; G.meter_tick_short = 44;
  G.meter_hub_r = 3; G.meter_needle_thick = 2; G.meter_peak_thick = 1;
  G.meter_label_dx = 5; G.meter_label_dy = 3; G.meter_end_dx = 3; G.meter_end_dy = 4; G.meter_dbm_dy = 7;
}

static void setPortraitGeo() {
  G.scr_w = 240; G.scr_h = 320; G.top_h = 30; G.list_y = 54; G.list_x = 4; G.list_w = 208;
  G.row_h = 28; G.row_box_h = 27; G.rows = 7; G.scroll_x = 216; G.row_pad = 6; G.row_text_pad = 6;
  G.row_gap = 2; G.row_val_w = 52; G.row_second_dy = 16; G.row_val_peak_dy = 16;
  G.row_radius = 5; G.card_radius = 5; G.btn_radius = 6;
  G.bottom_y = 274; G.scan_btn_y = 279; G.scan_btn_h = 34;
#if BOARD_ESP32_C5
  G.btn1_x = 4; G.btn1_w = 70; G.btn2_x = 78; G.btn2_w = 78; G.btn3_x = 160; G.btn3_w = 72;
#else
  G.btn1_x = 4; G.btn1_w = 62; G.btn2_x = 68; G.btn2_w = 68; G.btn3_x = 138; G.btn3_w = 64;
#endif
  G.scroll_pad = 0; G.scroll_w = 22; G.scroll_btn_h = 26; G.scroll_dn_dy = 30; G.scroll_r = 5;
  G.scroll_tri_w = 6; G.scroll_tri_h = 5; G.scroll_page_dy = 68;
  G.tab_y = 3; G.tab_h = 23;
  G.stat_cx = 8; G.stat_count_y = 33; G.stat_count_clr_y = 32; G.stat_count_clr_h = 10;
  G.stat_radio_y = 43; G.stat_radio_clr_y = 42; G.stat_radio_clr_h = 12; G.stat_left_w = 140;
  G.empty_cx = 120; G.empty_y1 = 132; G.empty_y2 = 154;
  G.back_x = 6; G.back_y = 4; G.back_w = 54; G.back_h = 22;
  G.beep_x = 8; G.beep_y = 220; G.beep_w = 110; G.beep_h = 30;
  G.loc_bottom_y = 210; G.loc_hdr_h = 48; G.loc_hdr_x = 10;
  G.loc_hdr_y1 = 36; G.loc_hdr_y2 = 54; G.loc_hdr_y3 = 65;
  G.sig_clear_y = 76; G.sig_clear_h = 92; G.sig_rx = 8; G.sig_rssi_y = 78;
  G.sig_dbm_dx = 72; G.sig_dbm_y = 90; G.sig_prox_y = 110; G.sig_dist_y = 128;
  G.sig_avg_y = 146; G.sig_seen_y = 156; G.sig_nodev_x = 61; G.sig_nodev_y = 114;
  G.meter_x = 122; G.meter_y = 76; G.meter_w = 112; G.meter_h = 92;
  G.meter_cx = 178; G.meter_cy = 140; G.meter_r = 38; G.meter_needle_r1 = 30;
  G.meter_peak_r0 = 24; G.meter_peak_r1 = 32; G.meter_tick_long = 33; G.meter_tick_short = 36;
  G.meter_hub_r = 3; G.meter_needle_thick = 2; G.meter_peak_thick = 1;
  G.meter_label_dx = 5; G.meter_label_dy = 3; G.meter_end_dx = 3; G.meter_end_dy = 4; G.meter_dbm_dy = 7;
}

// Set the layout for uiRot and the matching TFT_eSPI hardware rotation.
void applyOrientation() {
  bool portrait = (uiRot & 1) != 0;
  if (portrait) setPortraitGeo(); else setLandscapeGeo();
#if BOARD_ESP32_C5
  // Rocky: vendor landscape is hardware rotation 3; portrait 90 CW is 0.
  tft.setRotation(uiRot ? 0 : 3);
#else
  static const uint8_t hwRot[4] = {1, 0, 3, 2};
  tft.setRotation(hwRot[uiRot & 3]);
  if (portrait) {
    calTargetX[0] = 24;  calTargetY[0] = 96;
    calTargetX[1] = 216; calTargetY[1] = 96;
    calTargetX[2] = 24;  calTargetY[2] = 268;
    calMsgX = 120; calMsgY = 44; calLblX = 120; calLblY = 290;
  } else {
    calTargetX[0] = 20;  calTargetY[0] = 20;
    calTargetX[1] = 300; calTargetY[1] = 20;
    calTargetX[2] = 20;  calTargetY[2] = 210;
    calMsgX = 160; calMsgY = 58; calLblX = 160; calLblY = 210;
  }
#endif
}
#endif

// ---------------------------------------------------------------- forward declarations
void setScreen(Screen s);
void rotateUi();
void startCalibration(Screen returnTo);
#if BOARD_ESP32_C5
typedef const NimBLEAdvertisedDevice BleAdvDevice;
#else
typedef NimBLEAdvertisedDevice BleAdvDevice;
#endif
void handleBleAdv(BleAdvDevice* d);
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
void toggleBleScanMode();
void toggleWifi24Scan();
void toggleWifi5Scan();
void selectTab(int t);
void enterConfig();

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

#if UI_ROTATE
// Clockwise arc with an arrowhead.
void drawRotateGlyph(int cx, int cy, int r) {
  int px = cx + (int)lroundf(r * cosf(-50.0f * DEG_TO_RAD));
  int py = cy + (int)lroundf(r * sinf(-50.0f * DEG_TO_RAD));
  for (int a = -30; a <= 250; a += 20) {
    float rad = (float)a * DEG_TO_RAD;
    int x = cx + (int)lroundf(r * cosf(rad));
    int y = cy + (int)lroundf(r * sinf(rad));
    tft.drawLine(px, py, x, y, C_ACCENT);
    px = x; py = y;
  }
  // Arrowhead at the upper-left end of the arc, pointing clockwise.
  float ta = 250.0f * DEG_TO_RAD;
  float tx = -sinf(ta), ty = cosf(ta);
  float nx = cosf(ta), ny = sinf(ta);
  float ah = r * 6.0f / 8.0f, aw = r * 3.5f / 8.0f;
  int tipX = cx + (int)lroundf(r * nx + tx * ah);
  int tipY = cy + (int)lroundf(r * ny + ty * ah);
  int b1X = cx + (int)lroundf((r + aw) * nx);
  int b1Y = cy + (int)lroundf((r + aw) * ny);
  int b2X = cx + (int)lroundf((r - aw) * nx);
  int b2Y = cy + (int)lroundf((r - aw) * ny);
  tft.fillTriangle(tipX, tipY, b1X, b1Y, b2X, b2Y, C_ACCENT);
}

#if BOARD_ESP32_C5
// Rocky: rotate button at the top-right of the Settings screen only.
#define CFG_ROT_SZ 22
#define CFG_ROT_Y  4

int cfgRotX() { return SCR_W - CFG_ROT_SZ - 6; }

void drawCfgRotateBtn() {
  int bx = cfgRotX(), by = CFG_ROT_Y;
  tft.fillRoundRect(bx, by, CFG_ROT_SZ, CFG_ROT_SZ, BTN_RADIUS, C_CARD);
  tft.drawRoundRect(bx, by, CFG_ROT_SZ, CFG_ROT_SZ, BTN_RADIUS, C_EDGE);
  drawRotateGlyph(bx + CFG_ROT_SZ / 2, by + CFG_ROT_SZ / 2, 6);
}

bool hitCfgRotateBtn(int x, int y) {
  int bx = cfgRotX(), by = CFG_ROT_Y;
  return x >= bx - 4 && x <= bx + CFG_ROT_SZ + 4 &&
         y >= by - 4 && y <= by + CFG_ROT_SZ + 4;
}

void drawRotateBtn() {}
bool hitRotateBtn(int x, int y) { (void)x; (void)y; return false; }
#else
// CYD: small rotate icon pinned to the bottom-right corner of every screen.
#define ROT_BTN_SZ  30
#define ROT_BTN_GAP 2

void drawRotateBtn() {
  int bx = SCR_W - ROT_BTN_SZ - ROT_BTN_GAP;
  int by = SCR_H - ROT_BTN_SZ - ROT_BTN_GAP;
  tft.fillRoundRect(bx, by, ROT_BTN_SZ, ROT_BTN_SZ, BTN_RADIUS, C_CARD);
  tft.drawRoundRect(bx, by, ROT_BTN_SZ, ROT_BTN_SZ, BTN_RADIUS, C_EDGE);
  drawRotateGlyph(bx + ROT_BTN_SZ / 2, by + ROT_BTN_SZ / 2, 8);
}

bool hitRotateBtn(int x, int y) {
  if (x < 0 || y < 0) return false;
  int bx = SCR_W - ROT_BTN_SZ - ROT_BTN_GAP;
  int by = SCR_H - ROT_BTN_SZ - ROT_BTN_GAP;
  return (x >= bx - 4 && x <= bx + ROT_BTN_SZ + 2 && y >= by - 4 && y <= by + ROT_BTN_SZ + 2);
}

void drawCfgRotateBtn() {}
bool hitCfgRotateBtn(int x, int y) { (void)x; (void)y; return false; }
#endif
#else
void drawRotateBtn() {}
bool hitRotateBtn(int x, int y) { (void)x; (void)y; return false; }
void drawCfgRotateBtn() {}
bool hitCfgRotateBtn(int x, int y) { (void)x; (void)y; return false; }
#endif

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
    if (memcmp(aps[i].bssid, bssid, 6) == 0) {
      if (aps[i].ssid[0]) return aps[i].ssid;
      if (aps[i].hidden) return "(hidden)";
      return nullptr;
    }
  }
  return nullptr;
}

void apLearn(const uint8_t* bssid, const char* ssid, uint8_t ch, int8_t rssi, uint32_t now) {
  if (!bssid || isZeroAddr(bssid) || !ssid) return;
  portENTER_CRITICAL(&devMux);
  ApInfo* a = nullptr;
  for (int i = 0; i < apCount; i++)
    if (memcmp(aps[i].bssid, bssid, 6) == 0) { a = &aps[i]; break; }
  if (!a && apCount < MAX_AP) {
    a = &aps[apCount++];
    memset(a, 0, sizeof(*a));
    memcpy(a->bssid, bssid, 6);
    a->hidden = (ssid[0] == 0);
  }
  if (a) {
    if (ssid[0]) {
      if (strncmp(a->ssid, ssid, SSID_LEN) != 0) {
        strncpy(a->ssid, ssid, SSID_LEN);
        a->ssid[SSID_LEN] = 0;
      }
      a->hidden = false;
    } else if (!a->ssid[0]) {
      a->hidden = true;
    }
    a->ch = ch;
    a->rssi = rssi;
    a->lastMs = now;
  }
  portEXIT_CRITICAL(&devMux);
}

// ---------------------------------------------------------------- BLE callback
#if BOARD_ESP32_C5
class BleAdvCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* d) override { handleBleAdv(d); }
};
#else
class BleAdvCallbacks : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* d) override { handleBleAdv(d); }
};
#endif

void handleBleAdv(BleAdvDevice* d) {
  uint8_t mac[6];
  std::string astr = d->getAddress().toString();
  if (!macFromString(astr.c_str(), mac)) return;

  int8_t rssi = (int8_t)d->getRSSI();
#if BOARD_ESP32_C5
  uint8_t atype = d->getAddressType();
#else
  uint8_t atype = d->getAddress().getType();
#endif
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
    dev->firstMs = now;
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

bool hasProbeInfo(const WifiDev* d) {
  return d->probeCount > 0 || d->wildcard;
}

void addProbe(WifiDev* d, const char* ssid) {
  if (!ssid || !ssid[0]) return;
  for (uint8_t i = 0; i < d->probeCount; i++)
    if (strcmp(d->probes[i], ssid) == 0) return;
  if (d->probeCount >= MAX_PROBES) return;
  strncpy(d->probes[d->probeCount], ssid, SSID_LEN);
  d->probes[d->probeCount][SSID_LEN] = 0;
  d->probeCount++;
}

// Short label for a row: first probed SSID plus a count of other probes.
void probeLabel(const WifiDev* d, char* out, size_t n) {
  if (d->probeCount == 0) {
    snprintf(out, n, "%s", d->wildcard ? "(wildcard)" : "");
    return;
  }
  char q[SSID_LEN + 4];
  snprintf(q, sizeof(q), "\"%s\"", d->probes[0]);
  int extra = (int)d->probeCount - 1 + (d->wildcard ? 1 : 0);
  if (extra > 0) snprintf(out, n, "%s +%d", q, extra);
  else snprintf(out, n, "%s", q);
}

// Full probe list for logs and the serial list.
void formatProbes(const WifiDev* d, char* out, size_t n) {
  size_t o = 0;
  out[0] = 0;
  for (uint8_t i = 0; i < d->probeCount && o + 1 < n; i++) {
    int w = snprintf(out + o, n - o, "%s%s", o ? ", " : "", d->probes[i]);
    if (w < 0) break;
    if (o + (size_t)w >= n) { o = n - 1; break; }
    o += (size_t)w;
  }
  if (d->wildcard && o + 1 < n) {
    snprintf(out + o, n - o, "%s(wildcard)", o ? ", " : "");
  }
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
  bool isProbe = false, isData = false, probeWild = false;
  const uint8_t* ssidPtr = nullptr;
  uint8_t ssidLen = 0;

  if (ftype == 0 && subtype == 8) {
    // Beacon: learn the access point name (SSID) for its BSSID (addr3).
    const uint8_t* ap = p + 16;
    if (isZeroAddr(ap)) return;
    int end = len - 4;
    if (end > len) end = len;
    int o = 36;   // 24 byte header + 12 byte fixed beacon fields
    char bs[SSID_LEN + 1] = {0};
    bool sawSsid = false;
    while (o + 2 <= end) {
      uint8_t id = p[o], l = p[o + 1];
      if (o + 2 + l > end) break;
      if (id == 0) {
        sawSsid = true;
        uint8_t n = l > SSID_LEN ? SSID_LEN : l;
        for (uint8_t i = 0; i < n; i++) {
          uint8_t c = p[o + 2 + i];
          bs[i] = (c >= 0x20 && c <= 0x7E) ? (char)c : '.';
        }
        bs[n] = 0;
        break;
      }
      o += 2 + l;
    }
    // Empty SSID IE = hidden network. Keep the AP so it can be named later.
    if (sawSsid || o + 2 > end) apLearn(ap, bs, pkt->rx_ctrl.channel, pkt->rx_ctrl.rssi, millis());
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
      bool sawSsid = false;
      while (o + 2 <= end) {
        uint8_t id = p[o], l = p[o + 1];
        if (o + 2 + l > end) break;
        if (id == 0) {
          sawSsid = true;
          ssidPtr = p + o + 2;
          ssidLen = l;
          break;
        }
        o += 2 + l;
      }
      if (!sawSsid || ssidLen == 0) probeWild = true;   // broadcast probe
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
    d->firstMs = now;
    d->lastMs = now;
    d->isProbe = isProbe;
    d->isData = isData;
    addProbe(d, ssid);
    if (probeWild) d->wildcard = true;
    isNew = true;
    newHasProbe = (ssid[0] != 0 || probeWild);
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
    addProbe(d, ssid);
    if (probeWild) d->wildcard = true;
  }
  portEXIT_CRITICAL(&devMux);

  if (isNew) {
    char ms[18];
    macToStr(client, ms);
    Serial.printf("NEW WIFI %s %s  rssi=%d  ch=%u  %s%s  probe=\"%s\"\n", isStation ? "STATION" : "CLIENT", ms, rssi, ch,
                  isProbe ? "probe" : "", isData ? "data" : "",
                  newHasProbe ? (ssid[0] ? ssid : "(wildcard)") : "");
  }
}

// ---------------------------------------------------------------- RFall screen
// The radio stays on the one selected channel. ESP32 CSI (Channel State
// Information) reports the signal on the 52 data subcarrier positions across
// the 20 MHz channel for each frame heard. RFall draws it as a waterfall:
// x = subcarrier (frequency, low left), y = time (newest row at top),
// colour = relative signal amplitude (row max = red, 24 dB below = dark).
// CSI only exists when a Wi-Fi frame arrives: a quiet channel gives empty
// rows, and non-Wi-Fi signals are not measured.

uint8_t rfSrcForK(int k) {
#if CONFIG_SOC_WIFI_HE_SUPPORT
  // ESP32-C5 LLTF, 8-bit mode (106 bytes = 53 pairs). Checked against raw
  // records: entry 0..25 = -26..-1, entry 26 = DC (always 0,0), entry 27..52
  // = +1..+26. So the buffer is in ascending frequency order.
  return (uint8_t)(k + 26);
#else
  // ESP32 / S3 LLTF (128 bytes, order 0..+31 then -32..-1):
  // k = +1..+26 at entry k; k = -26..-1 at entry k + 64.
  return (uint8_t)((k < 0) ? (k + 64) : k);
#endif
}

void rfBuildMap() {
  // Display column j: subcarriers -26..-1 at j = 0..25, +1..+26 at j = 26..51.
  // DC (k = 0) is a null subcarrier and is not drawn.
  for (int j = 0; j < RF_SUBS; j++) {
    int k = (j < 26) ? (j - 26) : (j - 25);
    rfMap[j] = rfSrcForK(k);
  }
}

void wifiCsiCb(void *ctx, wifi_csi_info_t *data) {
  (void)ctx;
    if (!rfActive || !data || !data->buf) return;
#if CONFIG_SOC_WIFI_HE_SUPPORT
  if (data->len < 53 * 2) return;
#else
  if (data->len < 128) return;
#endif
  const int8_t* b = data->buf;
  bool skipFirst = data->first_word_invalid;
  auto mag = [&](uint8_t src) -> uint32_t {
    int im = b[src * 2];
    int re = b[src * 2 + 1];
    return (uint32_t)((im < 0 ? -im : im) + (re < 0 ? -re : re));
  };
  portENTER_CRITICAL(&devMux);
  for (int i = 0; i < RF_SUBS; i++) {
    uint8_t src = rfMap[i];
    if (skipFirst && src < 2) {
#if CONFIG_SOC_WIFI_HE_SUPPORT
      // ESP32-C5: entries 0 and 1 are the -26 and -25 bins (left edge).
      continue;
#else
      // ESP32/S3: entries 0 and 1 are DC and +1. Column 26 is +1:
      // estimate it from its neighbours -1 and +2 so no gap is drawn.
      if (i == 26) rfAcc[i] += (mag(rfSrcForK(-1)) + mag(rfSrcForK(2))) / 2;
      continue;
#endif
    }
    rfAcc[i] += mag(src);
  }
  rfAccFrames++;
  portEXIT_CRITICAL(&devMux);
}

bool csiEnable() {
  rfBuildMap();
  wifi_csi_config_t cfg = {};
#if CONFIG_SOC_WIFI_HE_SUPPORT
  // ESP32-C5 (Wi-Fi 6): bit-field config; L-LTF only, 8-bit I/Q.
  cfg.enable = 1;
  cfg.acquire_csi_legacy = 1;
  cfg.acquire_csi_force_lltf = 1;
  cfg.lltf_bit_mode = 1;
#else
  cfg.lltf_en = true;
  cfg.htltf_en = false;
  cfg.stbc_htltf2_en = false;
  cfg.ltf_merge_en = false;
  cfg.channel_filter_en = false;
  cfg.manu_scale = false;
  cfg.shift = 0;
#endif
  esp_err_t e = esp_wifi_set_csi_config(&cfg);
  if (e != ESP_OK) { Serial.printf("RFALL: CSI config failed (%d)\n", (int)e); return false; }
  e = esp_wifi_set_csi_rx_cb(wifiCsiCb, nullptr);
  if (e != ESP_OK) { Serial.printf("RFALL: CSI callback failed (%d)\n", (int)e); return false; }
  e = esp_wifi_set_csi(true);
  if (e != ESP_OK) { Serial.printf("RFALL: CSI enable failed (%d)\n", (int)e); return false; }
  return true;
}

uint16_t rfCenterMhz(uint8_t band, uint8_t ch) {
  return (uint16_t)(band ? (5000 + 5 * ch) : (2407 + 5 * ch));
}

// Colour table: 0 = no data (background), 1..255 = dark blue, cyan, green,
// amber, red.
void rfBuildPalette() {
  static const uint8_t stop[5][3] = {
    {4, 10, 36}, {0, 140, 220}, {50, 200, 110}, {250, 170, 0}, {240, 60, 60}
  };
  rfPal[0] = C_BG;
  for (int v = 1; v < 256; v++) {
    float f = (float)v * 4.0f / 255.0f;
    int i = (int)f;
    if (i > 3) i = 3;
    float k = f - (float)i;
    int r = (int)lroundf(stop[i][0] + (stop[i + 1][0] - stop[i][0]) * k);
    int g = (int)lroundf(stop[i][1] + (stop[i + 1][1] - stop[i][1]) * k);
    int b = (int)lroundf(stop[i][2] + (stop[i + 1][2] - stop[i][2]) * k);
    rfPal[v] = RGB565(r, g, b);
  }
}

void rfallGeom() {
#if BOARD_CROWPANEL_7
  rg.plotX = 8;
  rg.plotY = TOP_H + 4;
  rg.labelH = 22;
  rg.rowH = 5;
#else
  rg.plotX = 4;
  rg.plotY = TOP_H + 2;
  rg.labelH = 12;
  rg.rowH = 4;
#endif
  rg.plotW = SCR_W - 2 * rg.plotX;
  rg.plotH = SCR_H - rg.plotY - rg.labelH - 2;
  rg.rows = rg.plotH / rg.rowH;
  if (rg.rows > RFALL_MAX_ROWS) rg.rows = RFALL_MAX_ROWS;
  if (rg.rows < 1) rg.rows = 1;
  rg.plotH = rg.rows * rg.rowH;
}

#if UI_ROTATE
#define RF_ROT_SZ 22
#define RF_ROT_Y  4
int rfRotX() { return SCR_W - RF_ROT_SZ - 6; }
void drawRfRotBtn() {
  int bx = rfRotX(), by = RF_ROT_Y;
  tft.fillRoundRect(bx, by, RF_ROT_SZ, RF_ROT_SZ, BTN_RADIUS, C_CARD);
  tft.drawRoundRect(bx, by, RF_ROT_SZ, RF_ROT_SZ, BTN_RADIUS, C_EDGE);
  drawRotateGlyph(bx + RF_ROT_SZ / 2, by + RF_ROT_SZ / 2, 6);
}
bool hitRfRotBtn(int x, int y) {
  int bx = rfRotX(), by = RF_ROT_Y;
  return x >= bx - 4 && x <= bx + RF_ROT_SZ + 4 &&
         y >= by - 4 && y <= by + RF_ROT_SZ + 4;
}
#else
void drawRfRotBtn() {}
bool hitRfRotBtn(int x, int y) { (void)x; (void)y; return false; }
#endif

void drawRfLegend(int x, int y, int w, int h) {
  for (int i = 0; i < 16; i++) {
    int x0 = x + i * w / 16;
    int x1 = x + (i + 1) * w / 16;
    tft.fillRect(x0, y, x1 - x0, h, rfPal[1 + i * 254 / 15]);
  }
}

void drawRfallTop() {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, SCR_W, TOP_H, C_TOPBAR);
  tft.fillRect(0, TOP_H - 1, SCR_W, 1, C_EDGE);
  drawButton(BACK_X, BACK_Y, BACK_W, BACK_H, "< Back", C_CARD, C_TEXT);
  char t[40];
  uint16_t fc = rfCenterMhz(rfBand, rfCh);
#if BOARD_CROWPANEL_7
  snprintf(t, sizeof(t), "RFall ch %u - %u MHz", (unsigned)rfCh, (unsigned)fc);
  drawTextTL(t, 160, 12, 2, C_TEXT);
  int lx = SCR_W - 8 - 140;
  drawRfLegend(lx, 10, 140, 14);
  drawTextTL("low", lx, 28, 1, C_MUTED);
  drawTextTR("high", lx + 140, 28, 1, C_MUTED);
#else
  snprintf(t, sizeof(t), "RFall ch %u", (unsigned)rfCh);
  drawTextTL(t, BACK_X + BACK_W + 12, 8, 2, C_TEXT);
  int lx = rfRotX() - 8 - 36;
  drawRfLegend(lx, 11, 36, 8);
  drawRfRotBtn();
#endif
}

void drawRfallLabels() {
  uint16_t fc = rfCenterMhz(rfBand, rfCh);
  char l[16], c[28], r[16];
  int ly = rg.plotY + rg.plotH;
#if BOARD_CROWPANEL_7
  snprintf(l, sizeof(l), "%u MHz", (unsigned)(fc - 10));
  snprintf(c, sizeof(c), "ch %u  %u MHz", (unsigned)rfCh, (unsigned)fc);
  snprintf(r, sizeof(r), "%u MHz", (unsigned)(fc + 10));
  drawTextTL(l, rg.plotX, ly + 3, 1, C_MUTED);
  drawTextMC(c, rg.plotX + rg.plotW / 2, ly + 11, 1, C_MUTED);
  drawTextTR(r, rg.plotX + rg.plotW, ly + 3, 1, C_MUTED);
#else
  snprintf(l, sizeof(l), "%u", (unsigned)(fc - 10));
  snprintf(c, sizeof(c), "ch %u  %u MHz", (unsigned)rfCh, (unsigned)fc);
  snprintf(r, sizeof(r), "%u", (unsigned)(fc + 10));
  drawTextTL(l, rg.plotX, ly + 2, 1, C_MUTED);
  drawTextMC(c, rg.plotX + rg.plotW / 2, ly + 6, 1, C_MUTED);
  drawTextTR(r, rg.plotX + rg.plotW, ly + 2, 1, C_MUTED);
#endif
}

void drawRfallScreen() {
  rfBuildPalette();
  rfallGeom();
  drawRfallTop();
  tft.fillRect(rg.plotX, rg.plotY, rg.plotW, rg.plotH, C_BG);
  drawRfallLabels();
}

void rfallReset() {
  memset(rfHist, 0, sizeof(rfHist));
  rfHead = 0;
  rfCount = 0;
  rfLastSlot = 0;
  rfLogMs = 0;
  rfLastFrames = 0;
  rfLastMax = 0;
  portENTER_CRITICAL(&devMux);
  rfAccFrames = 0;
  for (int i = 0; i < RF_SUBS; i++) rfAcc[i] = 0;
  portEXIT_CRITICAL(&devMux);
}

void rfallStop() {
  if (rfCsiStarted) {
    esp_wifi_set_csi(false);
    rfCsiStarted = false;
  }
  rfActive = false;
  Serial.println(F("RFALL: close"));
}

void enterRfall(uint8_t band, uint8_t ch) {
  rfBand = band;
  rfCh = ch;
  rfActive = true;
  rfCsiStarted = false;
  rfallReset();
  screen = SCR_RFALL;
  drawRfallScreen();
  Serial.println(F("SCREEN: RFALL"));
  Serial.printf("RFALL: open %s ch %u (%u MHz)\n", band ? "5G" : "2.4G",
                (unsigned)ch, (unsigned)rfCenterMhz(band, ch));
}

void rfallRedraw() {
  rfallReset();
  drawRfallScreen();
}

// Redraw the visible history. Newest row at the top.
void redrawRfallPlot() {
  int shown = rfCount < rg.rows ? rfCount : rg.rows;
  for (int k = 0; k < shown; k++) {
    int idx = (rfHead - 1 - k + RFALL_MAX_ROWS) % RFALL_MAX_ROWS;
    const uint8_t* r = rfHist[idx];
    int y = rg.plotY + k * rg.rowH;
    for (int i = 0; i < RF_SUBS; i++) {
      int x0 = rg.plotX + (i * rg.plotW) / RF_SUBS;
      int x1 = rg.plotX + ((i + 1) * rg.plotW) / RF_SUBS;
      tft.fillRect(x0, y, x1 - x0, rg.rowH, rfPal[r[i]]);
    }
  }
}

void updateRfall() {
  uint32_t now = millis();
  if (touch.justPressed) {
    if (hitRfRotBtn(touch.x, touch.y)) {
      rotateUi();
      return;
    }
    if (touch.y < TOP_H && touch.x < BACK_X + BACK_W + 4) {
      setScreen(SCR_CONFIG);
      return;
    }
  }
  if (paused) {
    rfLastSlot = now;
    return;
  }
  if (rfLastSlot == 0) {
    rfLastSlot = now;
    return;
  }
  if (now - rfLastSlot < RFALL_SLOT_MS) return;
  rfLastSlot = now;

  uint32_t frames = 0;
  uint32_t acc[RF_SUBS];
  portENTER_CRITICAL(&devMux);
  frames = rfAccFrames;
  rfAccFrames = 0;
  for (int i = 0; i < RF_SUBS; i++) {
    acc[i] = rfAcc[i];
    rfAcc[i] = 0;
  }
  portEXIT_CRITICAL(&devMux);

  uint8_t* dst = rfHist[rfHead];
  rfLastFrames = frames;
  rfLastMax = 0;
  if (frames == 0) {
    memset(dst, 0, RF_SUBS);
  } else {
    uint32_t av[RF_SUBS];
    uint32_t mx = 0;
    for (int i = 0; i < RF_SUBS; i++) {
      av[i] = acc[i] / frames;
      if (av[i] > mx) mx = av[i];
    }
    rfLastMax = mx;
    if (mx == 0) {
      memset(dst, 0, RF_SUBS);
    } else {
      for (int i = 0; i < RF_SUBS; i++) {
        if (av[i] == 0) {
          dst[i] = 0;
        } else {
          float db = 20.0f * log10f((float)av[i] / (float)mx);
          db = db * RF_DB_GAIN + RF_DB_OFF;
          float t = (db + 24.0f) / 24.0f;
          if (t < 0) t = 0;
          if (t > 1) t = 1;
          dst[i] = (uint8_t)(1 + lroundf(t * 253.0f));
        }
      }
    }
  }
  rfHead = (uint8_t)((rfHead + 1) % RFALL_MAX_ROWS);
  if (rfCount < RFALL_MAX_ROWS) rfCount++;
  redrawRfallPlot();

  if (now - rfLogMs >= 2000) {
    rfLogMs = now;
    Serial.printf("RFALL: ch %u rows %u frames %lu max %lu\n",
                  (unsigned)rfCh, (unsigned)rfCount, (unsigned long)rfLastFrames,
                  (unsigned long)rfLastMax);
  }
}

void printRfallRow() {
  if (screen != SCR_RFALL) {
    Serial.println(F("RFALL: not open"));
    return;
  }
  if (rfCount == 0) {
    Serial.println(F("RFALL: no rows yet"));
    return;
  }
  int idx = (rfHead + RFALL_MAX_ROWS - 1) % RFALL_MAX_ROWS;
  int pk = 0;
  for (int i = 1; i < RF_SUBS; i++)
    if (rfHist[idx][i] > rfHist[idx][pk]) pk = i;
  Serial.printf("RFALL: ch=%u %s rows=%u frames=%lu max=%lu peakBin=%d peakVal=%u bins",
                (unsigned)rfCh, rfBand ? "5G" : "2.4G", (unsigned)rfCount,
                (unsigned long)rfLastFrames, (unsigned long)rfLastMax, pk,
                (unsigned)rfHist[idx][pk]);
  for (int i = 0; i < RF_SUBS; i++) Serial.printf(" %u", (unsigned)rfHist[idx][i]);
  Serial.println();
}

// ---------------------------------------------------------------- SD card
uint32_t sdSpeed = 0;

bool sdTryBegin(uint32_t freq) {
#if BOARD_ESP32_C5
  // Rocky: the microSD card shares the display SPI bus. TFT_eSPI already
  // started SPI on the same pins (SCK 6, MISO 2, MOSI 7), so SD reuses it.
  if (!SD.begin(SD_CS, SPI, freq)) {
    SD.end();
    return false;
  }
#else
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (!SD.begin(SD_CS, sdSPI, freq)) {
    SD.end();
    sdSPI.end();
    return false;
  }
#endif
  if (SD.cardType() == CARD_NONE) {
    SD.end();
#if !BOARD_ESP32_C5
    sdSPI.end();
#endif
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
#if !BOARD_ESP32_C5
  sdSPI.end();   // Rocky: SPI belongs to the display, so keep it running.
#endif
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
  if (f.size() == 0) f.println(F("ms,kind,mac,name,detail,rssi,avg,peak,frames,ch,first_ms,addr"));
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
    f.printf("%lu,BLE,%s,%s,%s,%d,%d,%d,%lu,,%lu,%s\n", (unsigned long)d->lastMs, ms, nm,
             mf ? mf : "-", d->rssi, (int)lroundf(d->filt), d->peak, (unsigned long)d->advCount,
             (unsigned long)d->firstMs, (d->addrType == 0 || d->addrType == 2) ? "pub" : "rnd");
    rows++;
  }
  for (int kind = 2; kind <= 3; kind++) {
    WifiDev* arr = (kind == 3) ? wifiStations : wifiClients;
    int cnt = (kind == 3) ? wifiStationCount : wifiClientCount;
    for (int i = 0; i < cnt; i++) {
      WifiDev* d = &arr[i];
      if (d->lastMs <= lastFlush) continue;
      char nm[160];
      char pb[160];
      formatProbes(d, pb, sizeof(pb));
      sanitizeCsv(pb, nm, sizeof(nm));
      const char* vend = ouiLookup(d->mac);
      macToStr(d->mac, ms);
      f.printf("%lu,%s,%s,%s,%s,%d,%d,%d,%lu,%u,%lu,%s\n", (unsigned long)d->lastMs,
               kind == 3 ? "STATION" : "CLIENT", ms, nm,
               vend ? vend : "-", d->rssi, (int)lroundf(d->filt), d->peak,
               (unsigned long)d->frames, d->ch, (unsigned long)d->firstMs,
               (d->mac[0] & 0x02) ? "rnd" : "pub");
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
#elif BOARD_ESP32_C5
  // XPT2046 shares the display SPI bus on the NM-CYD-C5; use TFT_eSPI's
  // touch driver with the vendor calibration values (no calibration screen).
  uint16_t tx = 0, ty = 0;
  bool nowDown = tft.getTouch(&tx, &ty, 600);
  touch.justPressed  = nowDown && !touch.down;
  touch.justReleased = !nowDown && touch.down;
  touch.down = nowDown;
  if (nowDown) {
    if (uiRot & 1) {
      // Portrait (90 CW): tx runs along the long glass axis and ty along the
      // short axis. Map both to the 240x320 portrait screen.
      int sx = (int)((long)(SCR_H - 1 - (int)ty) * (SCR_W - 1) / (SCR_H - 1));
      int sy = (int)((long)tx * (SCR_H - 1) / (SCR_W - 1));
      touch.x = constrain(sx, 0, SCR_W - 1);
      touch.y = constrain(sy, 0, SCR_H - 1);
    } else {
      // Landscape (vendor rotation 3): invert both touch axes.
      touch.x = constrain(SCR_W - 1 - (int)tx, 0, SCR_W - 1);
      touch.y = constrain(SCR_H - 1 - (int)ty, 0, SCR_H - 1);
    }
    touch.rawX = (uint16_t)touch.x;
    touch.rawY = (uint16_t)touch.y;
    touch.z = 1;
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
      // Calibration maps raw touch to the base 320x240 landscape canvas
      // (hardware rotation 1). Convert to the current HMI orientation.
      int bx = constrain((int)lroundf(calKx * ra + calCx), 0, 319);
      int by = constrain((int)lroundf(calKy * rb + calCy), 0, 239);
      int sx = bx, sy = by;
      switch (uiRot & 3) {
        case 0:  sx = bx;        sy = by;        break;
        case 1:  sx = 239 - by;  sy = bx;        break;
        case 2:  sx = 319 - bx;  sy = 239 - by;  break;
        default: sx = by;        sy = 319 - bx;  break;
      }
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

void drawCalibrationScreen(const char* msg) {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, SCR_W, TOP_H, C_TOPBAR);
  tft.fillRect(0, TOP_H - 1, SCR_W, 1, C_EDGE);
  drawTextTL("Touch calibration", 10, 8, 2, C_ACCENT);
  drawTextMC(msg ? msg : "Tap the centre of each target", calMsgX, calMsgY, 2, C_TEXT);
  if (calStep < 3) {
    int tx = calTargetX[calStep];
    int ty = calTargetY[calStep];
    tft.drawCircle(tx, ty, 14, C_ACCENT);
    tft.drawCircle(tx, ty, 6, C_ACCENT);
    tft.drawFastHLine(tx - 20, ty, 40, C_ACCENT);
    tft.drawFastVLine(tx, ty - 20, 40, C_ACCENT);
    tft.fillCircle(tx, ty, 2, C_AMBER);
    char b[16];
    snprintf(b, sizeof(b), "Point %d of 3", calStep + 1);
    drawTextMC(b, calLblX, calLblY, 2, C_MUTED);
  }
  drawRotateBtn();
}

void startCalibration(Screen returnTo) {
  calReturn = returnTo;
  calStep = 0;
  calWaitRelease = false;
  screen = SCR_CALIB;
  drawCalibrationScreen(nullptr);
  Serial.printf("CAL: tap point 1 of 3 at (%d,%d)\n", calTargetX[0], calTargetY[0]);
}

#if UI_ROTATE
// Map a point in the current HMI orientation to the base landscape touch
// coordinate space (hardware rotation 1) that the calibration fits.
static void logicalToBase(int x, int y, float* bx, float* by) {
  switch (uiRot & 3) {
    case 0:  *bx = (float)x;         *by = (float)y;         break;
    case 1:  *bx = (float)y;         *by = 239.0f - (float)x; break;
    case 2:  *bx = 319.0f - (float)x; *by = 239.0f - (float)y; break;
    default: *bx = 319.0f - (float)y; *by = (float)x;         break;
  }
}
#else
static void logicalToBase(int x, int y, float* bx, float* by) {
  *bx = (float)x; *by = (float)y;
}
#endif

// Fit base = k * raw + c over three points (least squares).
static bool fitCalAxis(const float* raw, const float* base, float* kOut, float* cOut, float* errOut) {
  float mr = (raw[0] + raw[1] + raw[2]) / 3.0f;
  float mb = (base[0] + base[1] + base[2]) / 3.0f;
  float srr = 0, srb = 0;
  for (int i = 0; i < 3; i++) {
    float dr = raw[i] - mr, db = base[i] - mb;
    srr += dr * dr;
    srb += dr * db;
  }
  if (srr < 100.0f) return false;
  float k = srb / srr;
  float c = mb - k * mr;
  float err = 0;
  for (int i = 0; i < 3; i++) err += fabsf(base[i] - (k * raw[i] + c));
  *kOut = k; *cOut = c; *errOut = err;
  return true;
}

void finishCalibration() {
  float bx[3], by[3];
  for (int i = 0; i < 3; i++) logicalToBase(calTargetX[i], calTargetY[i], &bx[i], &by[i]);

  // Try both raw axis orders (normal and swapped) and keep the better fit.
  bool fitOk = false;
  bool bestSwap = false;
  float bestErr = 1e9f, bestKx = 0, bestCx = 0, bestKy = 0, bestCy = 0;
  for (int sw = 0; sw < 2; sw++) {
    float rx[3], ry[3];
    for (int i = 0; i < 3; i++) {
      rx[i] = sw ? (float)calRawY[i] : (float)calRawX[i];
      ry[i] = sw ? (float)calRawX[i] : (float)calRawY[i];
    }
    float kx, cx, ky, cy, ex, ey;
    if (!fitCalAxis(rx, bx, &kx, &cx, &ex)) continue;
    if (!fitCalAxis(ry, by, &ky, &cy, &ey)) continue;
    if (ex + ey < bestErr) {
      bestErr = ex + ey;
      bestSwap = (sw == 1);
      bestKx = kx; bestCx = cx; bestKy = ky; bestCy = cy;
      fitOk = true;
    }
  }

  float rxMin = 1e9f, rxMax = -1e9f, ryMin = 1e9f, ryMax = -1e9f;
  for (int i = 0; i < 3; i++) {
    float ra = bestSwap ? (float)calRawY[i] : (float)calRawX[i];
    float rb = bestSwap ? (float)calRawX[i] : (float)calRawY[i];
    if (ra < rxMin) rxMin = ra;
    if (ra > rxMax) rxMax = ra;
    if (rb < ryMin) ryMin = rb;
    if (rb > ryMax) ryMax = rb;
  }
  bool ok = fitOk && bestErr <= 30.0f &&
            (rxMax - rxMin) > 400.0f && (ryMax - ryMin) > 400.0f;

  if (!ok) {
    Serial.printf("CAL: FAIL fit=%d err=%.1f spanX=%.0f spanY=%.0f - tap again\n",
                  fitOk ? 1 : 0, bestErr, rxMax - rxMin, ryMax - ryMin);
    calStep = 0;
    drawCalibrationScreen("Calibration failed - tap again");
    delay(1000);
    drawCalibrationScreen(nullptr);
    Serial.printf("CAL: tap point 1 of 3 at (%d,%d)\n", calTargetX[0], calTargetY[0]);
    return;
  }

  calSwap = bestSwap;
  calKx = bestKx; calCx = bestCx;
  calKy = bestKy; calCy = bestCy;
  calValid = true;
  storeCalibration();
  Serial.printf("CAL: OK swap=%d kx=%.5f cx=%.2f ky=%.5f cy=%.2f\n", calSwap, calKx, calCx, calKy, calCy);

  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, SCR_W, TOP_H, C_TOPBAR);
  drawTextTL("Touch calibration", 10, 8, 2, C_ACCENT);
  drawTextMC("Calibration saved", SCR_W / 2, SCR_H / 2 - 10, 4, C_GREEN);
  delay(700);
  setScreen(calReturn);
}

void updateCalibration() {
  if (!touch.down) calWaitRelease = false;
  if (touch.justPressed && hitRotateBtn(touch.x, touch.y)) {
    rotateUi();
    return;
  }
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
      Serial.printf("CAL: tap point %d of 3 at (%d,%d)\n", calStep + 1, calTargetX[calStep], calTargetY[calStep]);
    }
  }
}

// ---------------------------------------------------------------- radios (time-sliced)
// Number of 2.4 GHz channels that are checked (1..13).
int wifi24Count() {
  int n = 0;
  for (int i = 0; i <= CH_MAX - CH_MIN; i++)
    if (wifi24Mask & (1u << i)) n++;
  return n;
}

// RFall button condition: band on and exactly one channel checked.
bool rfallReady24() { return scanWifi24 && wifi24Count() == 1; }
uint8_t wifi24SingleCh() {
  for (int i = 0; i <= CH_MAX - CH_MIN; i++)
    if (wifi24Mask & (1u << i)) return (uint8_t)(CH_MIN + i);
  return 0;
}

#if BOARD_ESP32_C5
int wifi5Index(uint8_t ch) {
  for (int i = 0; i < CH5_CAND_COUNT; i++)
    if (CH5_CAND[i] == ch) return i;
  return -1;
}

// Number of checked 5 GHz channels.
int wifi5Count() {
  int n = 0;
  for (int i = 0; i < CH5_CAND_COUNT; i++)
    if (wifi5Mask & (1u << i)) n++;
  return n;
}

bool rfallReady5() { return scanWifi5 && wifi5Count() == 1; }
uint8_t wifi5SingleCh() {
  for (int i = 0; i < CH5_CAND_COUNT; i++)
    if (wifi5Mask & (1u << i)) return CH5_CAND[i];
  return 0;
}

bool wifi5Enabled(uint8_t ch) {
  int idx = wifi5Index(ch);
  return scanWifi5 && idx >= 0 && (wifi5Mask & (1u << idx)) != 0;
}

// Checked 5 GHz channels that the radio can tune (probed at boot).
int wifi5ActiveCount() {
  int n = 0;
  for (int i = 0; i < scanChCount; i++) {
    if (scanCh[i] > CH_MAX) {
      int idx = wifi5Index(scanCh[i]);
      if (idx >= 0 && (wifi5Mask & (1u << idx)) != 0) n++;
    }
  }
  return n;
}
#endif

// True when the channel belongs to an enabled scan band.
bool channelInScanList(uint8_t ch) {
  if (ch >= CH_MIN && ch <= CH_MAX)
    return scanWifi24 && (wifi24Mask & (1u << (ch - CH_MIN))) != 0;
#if BOARD_ESP32_C5
  if (wifi5Enabled(ch)) return true;
#endif
  return false;
}

uint32_t wifiPhaseMs() {
  int n = 0;
  if (scanWifi24) n += wifi24Count();
#if BOARD_ESP32_C5
  if (scanWifi5) n += wifi5ActiveCount();
#endif
  if (n <= 0) n = 1;
  return (uint32_t)n * HOP_MS;
}

#if BOARD_ESP32_C5
// ESP32-C5: switch band when needed, then tune the primary channel (20 MHz).
bool tuneWifiChannel(uint8_t ch) {
  int wantBand = (ch > CH_MAX) ? 1 : 0;
  if (wantBand != tunedBand) {
    esp_err_t be = esp_wifi_set_band(wantBand ? WIFI_BAND_5G : WIFI_BAND_2G);
    if (be != ESP_OK)
      Serial.printf("WIFI: set_band %s failed (%d)\n", wantBand ? "5G" : "2.4G", (int)be);
    tunedBand = wantBand;
  }
  esp_err_t e = esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  if (e != ESP_OK) {
    Serial.printf("WIFI: tune ch %u failed (%d)\n", ch, (int)e);
    return false;
  }
  return true;
}

// Probe the 5 GHz channels: tune each one and read it back. Channels that
// accept the tune are added to scanCh[] after the 13 2.4 GHz channels.
void probeWifiChannels() {
  scanChCount = 0;
  for (uint8_t c = CH_MIN; c <= CH_MAX; c++) scanCh[scanChCount++] = c;
  wifi5gCount = 0;
  esp_err_t bm = esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
  Serial.printf("5G: band mode AUTO %s\n", bm == ESP_OK ? "OK" : esp_err_to_name(bm));
  uint8_t prim = 0;
  wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
  for (int i = 0; i < CH5_CAND_COUNT; i++) {
    uint8_t c = CH5_CAND[i];
    esp_wifi_set_band(WIFI_BAND_5G);
    esp_err_t e = esp_wifi_set_channel(c, WIFI_SECOND_CHAN_NONE);
    prim = 0;
    sec = WIFI_SECOND_CHAN_NONE;
    esp_err_t g = esp_wifi_get_channel(&prim, &sec);
    bool ok = (e == ESP_OK && g == ESP_OK && prim == c);
    if (ok) {
      scanCh[scanChCount++] = c;
      wifi5gCount++;
      Serial.printf("5G: ch %3u OK\n", c);
    } else {
      Serial.printf("5G: ch %3u FAIL set=%s get=%s read=%u\n", c,
                    e == ESP_OK ? "OK" : esp_err_to_name(e),
                    g == ESP_OK ? "OK" : esp_err_to_name(g), (unsigned)prim);
    }
  }
  tunedBand = 1;
  esp_wifi_set_band(WIFI_BAND_2G);
  esp_wifi_set_channel(CH_MIN, WIFI_SECOND_CHAN_NONE);
  tunedBand = 0;
  hopIdx = (uint8_t)(scanChCount - 1);
  Serial.print(F("5G: supported channels:"));
  for (int i = 0; i < scanChCount; i++) if (scanCh[i] > CH_MAX) Serial.printf(" %u", scanCh[i]);
  Serial.printf("  (%d of %d), Wi-Fi phase %lu ms\n", wifi5gCount, CH5_CAND_COUNT,
                (unsigned long)wifiPhaseMs());
}
#else
bool tuneWifiChannel(uint8_t ch) {
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  return true;
}

void probeWifiChannels() {
  scanChCount = 0;
  for (uint8_t c = CH_MIN; c <= CH_MAX; c++) scanCh[scanChCount++] = c;
  hopIdx = (uint8_t)(scanChCount - 1);
}
#endif

void bleStart() {
  if (bleActive) return;
  if (wifiActive) {
    esp_wifi_set_promiscuous(false);
    wifiActive = false;
    wifiLocked = false;
  }
#if BOARD_ESP32_C5
  // NimBLE 2.x: start(duration, isContinue, restart); duration 0 = until stop.
  NimBLEDevice::getScan()->start(0, false, false);
#else
  // Three-argument start() is non-blocking; start(0, false) would block forever.
  NimBLEDevice::getScan()->start(0, nullptr, false);
#endif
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

  if (screen == SCR_RFALL) {
    // RFall: stop BLE and stay on the one selected channel with CSI on.
    if (bleActive) bleStop();
    if (!wifiActive) wifiStart();
    if (!rfCsiStarted) {
      tuneWifiChannel(rfCh);
      Serial.printf("RFALL: radio locked ch %u\n", (unsigned)rfCh);
      rfCsiStarted = csiEnable();
    }
    phase = RP_WIFI;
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
    // SCAN / SETTINGS screens: run the enabled radios. Both on = alternate phases.
    bool wantWifi = (scanWifi24 && wifi24Count() > 0) ||
#if BOARD_ESP32_C5
                    (scanWifi5 && wifi5ActiveCount() > 0);
#else
                    false;
#endif
    if (!scanBle && !wantWifi) {
      if (bleActive) bleStop();
      if (wifiActive) wifiStop();
      phase = RP_IDLE;
      return;
    } else if (scanBle && !wantWifi) {
      if (wifiActive) wifiStop();
      if (!bleActive) { bleStart(); phaseStartMs = now; }
      phase = RP_BLE;
    } else if (!scanBle && wantWifi) {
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
      else if (now - phaseStartMs >= wifiPhaseMs()) {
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
  // rate. Otherwise hop the scan list (2.4 GHz, plus 5 GHz on the C5).
  bool lock = false;
  uint8_t target = 0;
  if (screen == SCR_LOCATE && selKind >= 2) {
    WifiDev* d = findWifi(selKind, selMac);
    if (d && channelInScanList(d->ch)) {
      lock = true;
      target = d->ch;
    } else if (wifiLocked && channelInScanList(lockedCh)) {
      lock = true;             // keep the last lock if the entry is gone
      target = lockedCh;
    }
  }
  if (lock) {
    if (!wifiLocked || lockedCh != target) {
      tuneWifiChannel(target);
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
      // Skip channels in disabled bands (2.4 GHz / 5 GHz scan toggles).
      for (int tries = 0; tries < scanChCount; tries++) {
        hopIdx = (hopIdx + 1 >= scanChCount) ? 0 : (uint8_t)(hopIdx + 1);
        if (channelInScanList(scanCh[hopIdx])) break;
      }
      hopCh = scanCh[hopIdx];
      tuneWifiChannel(hopCh);
    }
  }
}

// ---------------------------------------------------------------- LED / beeper
void applyRgb(uint8_t r, uint8_t g, uint8_t b) {
#if BOARD_CROWPANEL_7
  (void)r; (void)g; (void)b;   // CrowPanel 7.0 has no RGB LED
#elif BOARD_ESP32_C5
  // NM-CYD-C5 has one WS2812 RGB LED on GPIO27.
  rgbLedWriteOrdered(PIN_LED_RGB, LED_COLOR_ORDER_GRB, r, g, b);
#else
  ledcWrite(1, (uint8_t)(255 - r)); // LED is active LOW
  ledcWrite(2, (uint8_t)(255 - g));
  ledcWrite(3, (uint8_t)(255 - b));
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
#elif BOARD_ESP32_C5
  // NM-CYD-C5 has no speaker.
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
#elif BOARD_ESP32_C5
  (void)freq;   // NM-CYD-C5 has no speaker
#else
  ledcWriteTone(0, (uint32_t)freq);
  ledcWrite(0, 512);
#endif
}

void beepOff() {
#if BOARD_CROWPANEL_7
  crowToneFreq = 0;
  crowPhase = 0.0f;
#elif BOARD_ESP32_C5
  // NM-CYD-C5 has no speaker
#else
  ledcWrite(0, 0);
#endif
}

// ---------------------------------------------------------------- SCAN screen
#if BOARD_CROWPANEL_7
#define TAB_X0  8
#define TAB_GAP 6
#else
#define TAB_X0  4
#define TAB_GAP 3
#endif
#define TAB_COUNT 4   // 3 list tabs + settings cog
#define TAB_W    ((SCR_W - 2 * TAB_X0 - (TAB_COUNT - 1) * TAB_GAP) / TAB_COUNT)

// Tab labels get shorter on the narrow 240/320 px screens so all four
// top-bar buttons can have the same width.
const char* tabLabel(int t) {
  if (t == 0) return "BLE";
#if BOARD_CROWPANEL_7
  return (t == 1) ? "802.11 STA" : "802.11 AP";
#else
  if (SCR_W < 300) return (t == 1) ? "STA" : "AP";
  return (t == 1) ? "802 STA" : "802 AP";
#endif
}

int tabAtX(int x) {
  for (int i = 0; i < TAB_COUNT; i++) {
    int bx = TAB_X0 + i * (TAB_W + TAB_GAP);
    if (x >= bx && x <= bx + TAB_W) return i;
  }
  return -1;
}

// Simple cog icon: ring, 8 teeth and a hub.
void drawCogIcon(int cx, int cy, int r, uint16_t col, int thick) {
  tft.drawCircle(cx, cy, r - 2, col);
  if (thick > 1) tft.drawCircle(cx, cy, r - 3, col);
  for (int i = 0; i < 8; i++) {
    float a = (float)(i * 45) * DEG_TO_RAD;
    int x0 = cx + (int)lroundf((float)(r - 3) * cosf(a));
    int y0 = cy + (int)lroundf((float)(r - 3) * sinf(a));
    int x1 = cx + (int)lroundf((float)r * cosf(a));
    int y1 = cy + (int)lroundf((float)r * sinf(a));
    for (int t = 0; t < thick; t++) tft.drawLine(x0 + t, y0, x1 + t, y1, col);
  }
  tft.fillCircle(cx, cy, (r >= 10) ? 3 : 2, col);
}

void drawTabBar() {
  tft.fillRect(0, 0, SCR_W, TOP_H, C_TOPBAR);
  tft.fillRect(0, TOP_H - 1, SCR_W, 1, C_EDGE);
  for (int i = 0; i < TAB_COUNT; i++) {
    bool sel = (i < 3 && scanTab == i);
    int x = TAB_X0 + i * (TAB_W + TAB_GAP);
    tft.fillRoundRect(x, TAB_Y, TAB_W, TAB_H, BTN_RADIUS, sel ? C_ACCENT : C_CARD);
    tft.drawRoundRect(x, TAB_Y, TAB_W, TAB_H, BTN_RADIUS, sel ? C_ACCENT : C_EDGE);
    if (i < 3) {
      drawTextMC(tabLabel(i), x + TAB_W / 2, TAB_Y + TAB_H / 2, 2, sel ? C_DARK : C_TEXT);
    } else {
#if BOARD_CROWPANEL_7
      drawCogIcon(x + TAB_W / 2, TAB_Y + TAB_H / 2, 11, C_TEXT, 2);
#else
      drawCogIcon(x + TAB_W / 2, TAB_Y + TAB_H / 2, 7, C_TEXT, 1);
#endif
    }
  }
}

void drawScanBottom() {
  tft.fillRect(0, BOTTOM_Y, SCR_W, SCR_H - BOTTOM_Y, C_TOPBAR);
  tft.fillRect(0, BOTTOM_Y, SCR_W, 1, C_EDGE);
  drawButton(BTN1_X, SCAN_BTN_Y, BTN1_W, SCAN_BTN_H, paused ? "Resume" : "Pause", paused ? C_AMBER : C_CARD, paused ? C_DARK : C_TEXT);
  drawButton(BTN2_X, SCAN_BTN_Y, BTN2_W, SCAN_BTN_H, logEnabled ? "Log ON" : "Log OFF", logEnabled ? C_GREEN : C_CARD, logEnabled ? C_DARK : C_TEXT);
  drawButton(BTN3_X, SCAN_BTN_Y, BTN3_W, SCAN_BTN_H, "Clear", C_CARD, C_TEXT);
  drawRotateBtn();
}

bool tabRadioOn() {
  if (scanTab == 0) return scanBle;
  return scanWifi24 || scanWifi5;
}

void drawScanStatus(uint32_t now) {
  // Clear only the left part of the status row (x 0..STAT_LEFT_W).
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
    if (!(scanWifi24 || scanWifi5)) lcol = C_AMBER;
  } else {
    snprintf(lbuf, sizeof(lbuf), "%d 802.11 AP", wifiStationCount);
    if (!(scanWifi24 || scanWifi5)) lcol = C_AMBER;
  }
  // Redraw each status line only when its text or colour changes.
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
  } else if (!tabRadioOn()) {
    snprintf(rbuf, sizeof(rbuf), "Radio off");
  } else if (phase == RP_BLE && bleActive) {
    float left = (BLE_PHASE_MS - (float)(now - phaseStartMs)) / 1000.0f;
    if (left < 0) left = 0;
    snprintf(rbuf, sizeof(rbuf), "BLE %.1fs", left);
  } else if (phase == RP_WIFI && wifiActive) {
    if (wifiLocked) snprintf(rbuf, sizeof(rbuf), lockedCh > CH_MAX ? "Wi-Fi 5G lock %u" : "Wi-Fi lock %u", lockedCh);
    else snprintf(rbuf, sizeof(rbuf), hopCh > CH_MAX ? "Wi-Fi 5G ch %u" : "Wi-Fi ch %u", hopCh);
  } else {
    snprintf(rbuf, sizeof(rbuf), "...");
  }
  if (strcmp(rbuf, scanRadioText) != 0 || rcol != scanRadioCol) {
    strcpy(scanRadioText, rbuf);
    scanRadioCol = rcol;
    tft.fillRect(0, STAT_RADIO_CLR_Y, STAT_LEFT_W, STAT_RADIO_CLR_H, C_BG);
    drawTextTL(rbuf, STAT_CX, STAT_RADIO_Y, 1, rcol);
  }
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
      fresh[n].avg = bleDevs[i].filt;
      fresh[n].kind = 1;
      n++;
    }
  } else {
    WifiDev* arr = (scanTab == 2) ? wifiStations : wifiClients;
    int cnt = (scanTab == 2) ? wifiStationCount : wifiClientCount;
    for (int i = 0; i < cnt && n < MAX_BLE; i++) {
      memcpy(fresh[n].mac, arr[i].mac, 6);
      fresh[n].rssi = arr[i].rssi;
      fresh[n].avg = arr[i].filt;
      fresh[n].kind = (uint8_t)(scanTab + 1);
      n++;
    }
  }
  portEXIT_CRITICAL(&devMux);

  // Sort by smoothed RSSI (avg), loudest first, on every rebuild. One raw
  // sample can jump several dB, so the smoothed value keeps rows from
  // swapping on noise. The sort is stable: equal avg keeps previous order.
  int m = 0;
  for (int j = 0; j < n && m < MAX_BLE; j++) {
    ListItem key = fresh[j];
    int pos = m;
    while (pos > 0 && next[pos - 1].avg < key.avg) pos--;
    for (int k = m; k > pos; k--) next[k] = next[k - 1];
    next[pos] = key;
    m++;
  }

  // The list changed when the count or the device in any row is different.
  bool changed = (m != prevCount);
  for (int i = 0; i < m && !changed; i++) {
    if (next[i].kind != items[i].kind || memcmp(next[i].mac, items[i].mac, 6) != 0) {
      changed = true;
    }
  }
  // Log only when the top device changes (or the list gets its first device),
  // so a busy scan does not flood the serial log.
  bool topChanged = changed && m > 0 &&
                    (prevCount == 0 || next[0].kind != items[0].kind ||
                     memcmp(next[0].mac, items[0].mac, 6) != 0);

  for (int i = 0; i < m; i++) items[i] = next[i];
  itemCount = m;
  int pages = (itemCount + ROWS - 1) / ROWS;
  if (pages < 1) pages = 1;
  if (scanPage >= pages) scanPage = pages - 1;
  if (scanPage < 0) scanPage = 0;
  if (topChanged) {
    char ms[18];
    macToStr(items[0].mac, ms);
    Serial.printf("LIST: sort by RSSI, top %s avg=%d rssi=%d\n", ms,
                  (int)lroundf(items[0].avg), items[0].rssi);
  }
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
  char primary[40];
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
      if (hasProbeInfo(d)) probeLabel(d, primary, sizeof(primary));
      else snprintf(primary, sizeof(primary), "%s", vend ? vend : "Wi-Fi client");
      char tag[16];
      if (vend) snprintf(tag, sizeof(tag), "%s", vend);
      else if (isRandomMac(d->mac)) snprintf(tag, sizeof(tag), "random");
      else snprintf(tag, sizeof(tag), d->isProbe ? "probe" : "mgmt");
      if (d->ch > CH_MAX) snprintf(secondary, sizeof(secondary), "Client  %s  5G ch %u  %s", ms, d->ch, tag);
      else snprintf(secondary, sizeof(secondary), "Client  %s  ch %u  %s", ms, d->ch, tag);
    } else {
      const char* apName = apSsidFor(d->bssid);
      if (apName) snprintf(primary, sizeof(primary), "\"%s\"", apName);
      else if (vend) snprintf(primary, sizeof(primary), "%s", vend);
      else snprintf(primary, sizeof(primary), "802.11 station");
      if (d->ch > CH_MAX) snprintf(secondary, sizeof(secondary), "Station  %s  5G ch %u", ms, d->ch);
      else snprintf(secondary, sizeof(secondary), "Station  %s  ch %u", ms, d->ch);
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

// Repaint a row inside its existing card frame: identifier text and live
// values. Used when a row takes a new device, so the frame stays on screen.
void drawRowText(int row, const RowView& v) {
  int y = LIST_Y + row * ROW_H;
  const int tx = LIST_X + ROW_TEXT_PAD;
  tft.fillRect(tx, y, ROW_TEXT_W, ROW_BOX_H, C_CARD);
  tft.drawFastHLine(tx, y, ROW_TEXT_W, C_EDGE);
  tft.drawFastHLine(tx, y + ROW_BOX_H - 1, ROW_TEXT_W, C_EDGE);
  drawTextTL(v.primary, tx, y + 0, 2, v.tcol);
  drawTextTL(v.secondary, tx, y + ROW_SECOND_DY, 1, C_MUTED);
  drawRowValues(row, v.rssi, v.peak, v.col);
}

// Draw one full row: card, border, identifier text and the live values.
void drawRowFull(int row, const RowView& v) {
  int y = LIST_Y + row * ROW_H;
  tft.fillRoundRect(LIST_X, y, LIST_W, ROW_BOX_H, ROW_RADIUS, C_CARD);
  tft.drawRoundRect(LIST_X, y, LIST_W, ROW_BOX_H, ROW_RADIUS, C_EDGE);
  drawRowText(row, v);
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
      drawTextMC(SCR_W < 300 ? "Open Settings to start" : "Tap the cog to start a radio",
                 EMPTY_CX, EMPTY_Y2, 1, C_MUTED);
    } else if (scanTab == 0) {
      drawTextMC("No BLE devices yet", EMPTY_CX, EMPTY_Y1, 2, C_MUTED);
      drawTextMC("BLE scan runs in 2.5 s windows", EMPTY_CX, EMPTY_Y2, 1, C_MUTED);
    } else if (scanTab == 1) {
      drawTextMC("No 802.11 STA yet", EMPTY_CX, EMPTY_Y1, 2, C_MUTED);
      drawTextMC("Looks for probes and mgmt frames", EMPTY_CX, EMPTY_Y2, 1, C_MUTED);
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

// List refresh. rebuildList() sorts the list by RSSI, loudest first.
// rssiDue = true on the 1 s tick: the live value column (RSSI and peak) of
// every row refreshes. On the faster check ticks (rssiDue = false) rows whose
// device changed are redrawn: the frame stays, only the text and values
// repaint. Existing rows whose device did not change stay untouched.
void updateScanList(uint32_t now, bool rssiDue) {
  // Hold the list still while a finger is on the screen, so the row under
  // the finger does not change device before the tap is handled.
  if (touch.down) return;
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
      // New device in this row: keep the card frame if it is there and
      // repaint just the text and value column.
      RowView v; v.used = false;
      if (buildRowView(v, items[idx], now)) {
        if (old.used) drawRowText(r, v); else drawRowFull(r, v);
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

// Open the Locate screen for one device (kind 1 BLE, 2 client, 3 station).
bool openLocateDevice(uint8_t kind, const uint8_t* mac) {
  memcpy(selMac, mac, 6);
  selKind = kind;
  char sms[18];
  macToStr(selMac, sms);
  Serial.printf("SELECT: %s %s\n", selKind == 1 ? "BLE" : (selKind == 2 ? "Client" : "Station"), sms);
  setScreen(SCR_LOCATE);
  return true;
}

// Open the Locate screen for one item of the rebuilt list. Used by the serial
// command x (first item of the open tab) and as a fallback for list taps.
bool openLocateItem(int idx) {
  rebuildList();
  if (idx < 0 || idx >= itemCount) return false;
  return openLocateDevice(items[idx].kind, items[idx].mac);
}

void handleScanTap() {
  if (touch.justPressed) {
    // rotate HMI button pinned at the bottom-right corner
    if (hitRotateBtn(touch.x, touch.y)) {
      rotateUi();
      return;
    }
    // tab bar at the top: 3 list tabs + settings cog
    if (touch.y < TOP_H) {
      int t = tabAtX(touch.x);
      if (t == 3) setScreen(SCR_CONFIG);
      else if (t >= 0 && t != scanTab) selectTab(t);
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
      // Use the device drawn in this row, not the table after a new sort, so
      // the tap always opens the device the user sees.
      if (row >= 0 && row < ROWS && rowView[row].used) {
        openLocateDevice(rowView[row].kind, rowView[row].mac);
      } else {
        openLocateItem(scanPage * ROWS + row);
      }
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

void afterScanToggle() {
  scanPage = 0;
  if (screen == SCR_CONFIG) enterConfig();
  else if (screen == SCR_SCAN) invalidateScanList();
}

void toggleBleScan() {
  scanBle = !scanBle;
  Serial.printf("SCAN: BLE %s\n", scanBle ? "on" : "off");
  afterScanToggle();
}

void toggleWifi24Scan() {
  scanWifi24 = !scanWifi24;
  Serial.printf("SCAN: Wi-Fi 2.4G %s\n", scanWifi24 ? "on" : "off");
  afterScanToggle();
}

void toggleWifi5Scan() {
#if BOARD_ESP32_C5
  scanWifi5 = !scanWifi5;
  Serial.printf("SCAN: Wi-Fi 5G %s\n", scanWifi5 ? "on" : "off");
  afterScanToggle();
#endif
}

// Active scan sends scan requests to learn device names. Passive scan listens
// only and sends nothing, so names show only when the device advertises them.
void toggleBleScanMode() {
  blePassive = !blePassive;
  bool wasActive = bleActive;
  if (wasActive) bleStop();
  NimBLEDevice::getScan()->setActiveScan(!blePassive);
  if (wasActive) bleStart();
  Serial.printf("BLE: scan mode %s\n", blePassive ? "passive" : "active");
}

// enterScan wipes the screen, so clear the draw caches to force a full draw.
void resetScanCaches() {
  scanCountText[0] = 0;
  scanCountCol = 0;
  scanRadioText[0] = 0;
  scanRadioCol = 0;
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

// ---------------------------------------------------------------- SETTINGS screen
struct CfgGeom {
  int x, y0, w, rowH, gap, btnW, btnH, fontYOff, rfW;
  // 2.4 GHz channel sub-menu panel (shown only when scanWifi24 is on).
  int subH, cellW, box, boxY, numCY, numFont;
#if BOARD_ESP32_C5
  // 5 GHz channel sub-menu panel (Rocky only, shown when scanWifi5 is on).
  int ch5H, ch5GroupH, ch5Box;
#endif
};

CfgGeom cfgGeom() {
  CfgGeom g;
#if BOARD_CROWPANEL_7
  g.x = 48; g.y0 = 104; g.w = 704; g.rowH = 68; g.gap = 12;
  g.btnW = 180; g.btnH = 48; g.fontYOff = 18; g.rfW = 128;
  g.subH = 76; g.cellW = g.w / (CH_MAX - CH_MIN + 1); g.box = 32;
  g.boxY = 38; g.numCY = 18; g.numFont = 2;
#elif BOARD_ESP32_C5
  // Rocky: compact layout so both channel panels fit in 320x240 and 240x320.
  g.x = 6; g.y0 = 32; g.w = SCR_W - 12; g.rowH = 26; g.gap = 3;
  g.btnW = 68; g.btnH = 22; g.fontYOff = 5; g.rfW = 56;
  g.subH = 24; g.cellW = g.w / (CH_MAX - CH_MIN + 1); g.box = 12;
  g.boxY = 11; g.numCY = 5; g.numFont = 1;
  g.ch5GroupH = 30; g.ch5H = 3 * g.ch5GroupH; g.ch5Box = 12;
#else
  // CYD: landscape 320x240 or portrait 240x320.
  if (SCR_W < 300) {
    g.x = 6; g.y0 = 54; g.w = SCR_W - 12; g.rowH = 40; g.gap = 6;
    g.btnW = 70; g.btnH = 26; g.fontYOff = 12; g.rfW = 60;
    g.subH = 40; g.cellW = g.w / (CH_MAX - CH_MIN + 1); g.box = 14;
    g.boxY = 19; g.numCY = 9; g.numFont = 1;
  } else {
    g.x = 8; g.y0 = 46; g.w = SCR_W - 16; g.rowH = 38; g.gap = 5;
    g.btnW = 78; g.btnH = 28; g.fontYOff = 11; g.rfW = 62;
    g.subH = 32; g.cellW = g.w / (CH_MAX - CH_MIN + 1); g.box = 15;
    g.boxY = 16; g.numCY = 8; g.numFont = 1;
  }
#endif
  return g;
}

// Rows 0 and 1 hold the BLE and 2.4 GHz toggles. Row 2 (5 GHz on C5) and
// the footer move down by the 2.4 GHz panel height while the panel is shown.
int cfgRowY(const CfgGeom& g, int row) {
  int y = g.y0 + row * (g.rowH + g.gap);
  if (row >= 2 && scanWifi24) y += g.subH + g.gap;
  return y;
}
// Top of the 2.4 GHz channel panel, right below the 2.4 GHz row.
int cfgSubY(const CfgGeom& g) { return cfgRowY(g, 1) + g.rowH + g.gap; }
#if BOARD_ESP32_C5
// Top of the 5 GHz channel panel, right below the 5 GHz row.
int cfgCh5Y(const CfgGeom& g) { return cfgRowY(g, 2) + g.rowH + g.gap; }
#endif
int cfgBtnX(const CfgGeom& g) { return g.x + g.w - g.btnW - 6; }
int rfBtnX(const CfgGeom& g) { return cfgBtnX(g) - 6 - g.rfW; }
int cfgBtnY(const CfgGeom& g, int row) { return cfgRowY(g, row) + (g.rowH - g.btnH) / 2; }

// RFall is shown only when a band is on and one channel is checked. On narrow
// screens the row label gets shorter while RFall takes space.
void drawConfigRow(const CfgGeom& g, int row) {
  const char* label;
  bool on;
  bool rf = false;
  if (row == 0) {
    label = "BLE Scan";
    on = scanBle;
  } else if (row == 1) {
    on = scanWifi24;
    rf = rfallReady24();
#if BOARD_CROWPANEL_7
    label = "2.4 GHz Scan";
#else
    label = (rf && SCR_W < 300) ? "2.4 GHz" : "2.4 GHz Scan";
#endif
  } else {
    label = "5 GHz Scan";
    on = false;
#if BOARD_ESP32_C5
    on = scanWifi5;
    rf = rfallReady5();
#if !BOARD_CROWPANEL_7
    if (rf && SCR_W < 300) label = "5 GHz";
#endif
#endif
  }
  int y = cfgRowY(g, row);
  tft.fillRoundRect(g.x, y, g.w, g.rowH, CARD_RADIUS, C_CARD);
  tft.drawRoundRect(g.x, y, g.w, g.rowH, CARD_RADIUS, C_EDGE);
  drawTextTL(label, g.x + 14, y + g.fontYOff, 2, C_TEXT);
  if (rf) drawButton(rfBtnX(g), cfgBtnY(g, row), g.rfW, g.btnH, "RFall", C_AMBER, C_DARK);
  drawButton(cfgBtnX(g), cfgBtnY(g, row), g.btnW, g.btnH, on ? "ON" : "OFF",
             on ? C_ACCENT : C_TRACK, on ? C_DARK : C_TEXT);
}

int cfgCellCX(const CfgGeom& g, int i) { return g.x + i * g.cellW + g.cellW / 2; }

// Draw one channel checkbox: ON = accent fill with a tick, OFF = empty track.
void drawCheckBox(int bx, int by, int box, bool on) {
  tft.fillRoundRect(bx, by, box, box, 3, on ? C_ACCENT : C_TRACK);
  tft.drawRoundRect(bx, by, box, box, 3, C_EDGE);
  if (!on) return;
  int x0 = bx + box * 25 / 100, y0 = by + box * 52 / 100;
  int x1 = bx + box * 44 / 100, y1 = by + box * 72 / 100;
  int x2 = bx + box * 76 / 100, y2 = by + box * 28 / 100;
  tft.drawLine(x0, y0, x1, y1, C_DARK);
  tft.drawLine(x1, y1, x2, y2, C_DARK);
  if (box >= 20) {
    tft.drawLine(x0 + 1, y0, x1 + 1, y1 + 1, C_DARK);
    tft.drawLine(x1 + 1, y1 + 1, x2 + 1, y2 + 1, C_DARK);
  }
}

void drawChannelBox(const CfgGeom& g, int subY, int i) {
  bool on = ((wifi24Mask >> i) & 1) != 0;
  drawCheckBox(cfgCellCX(g, i) - g.box / 2, subY + g.boxY, g.box, on);
}

void drawConfigChannels(const CfgGeom& g, int subY) {
  tft.fillRoundRect(g.x, subY, g.w, g.subH, CARD_RADIUS, C_CARD);
  tft.drawRoundRect(g.x, subY, g.w, g.subH, CARD_RADIUS, C_EDGE);
  for (int i = 0; i <= CH_MAX - CH_MIN; i++) {
    char num[4];
    snprintf(num, sizeof(num), "%u", (unsigned)(CH_MIN + i));
    drawTextMC(num, cfgCellCX(g, i), subY + g.numCY, g.numFont, C_TEXT);
    drawChannelBox(g, subY, i);
  }
}

#if BOARD_ESP32_C5
// 5 GHz channel rows: U-NII-1 + U-NII-2A (8), U-NII-2C (12), U-NII-3 (8).
struct Ch5Group { const char* label; uint8_t start; uint8_t count; };
static const Ch5Group CH5_GROUPS[3] = {
  {"U-NII-1 + U-NII-2A", 0, 8},
  {"U-NII-2C", 8, 12},
  {"U-NII-3", 20, 8},
};

void drawConfig5G(const CfgGeom& g, int subY) {
  tft.fillRoundRect(g.x, subY, g.w, g.ch5H, CARD_RADIUS, C_CARD);
  tft.drawRoundRect(g.x, subY, g.w, g.ch5H, CARD_RADIUS, C_EDGE);
  for (int grp = 0; grp < 3; grp++) {
    const Ch5Group& gr = CH5_GROUPS[grp];
    int gy = subY + grp * g.ch5GroupH;
    if (grp > 0) tft.drawFastHLine(g.x + 6, gy, g.w - 12, C_TRACK);
    drawTextTL(gr.label, g.x + 4, gy + 1, 1, C_MUTED);
    int cellW = g.w / gr.count;
    for (int j = 0; j < gr.count; j++) {
      int idx = gr.start + j;
      int cx = g.x + j * cellW + cellW / 2;
      char num[4];
      snprintf(num, sizeof(num), "%u", (unsigned)CH5_CAND[idx]);
      drawTextMC(num, cx, gy + 13, 1, C_TEXT);
      drawCheckBox(cx - g.ch5Box / 2, gy + 18, g.ch5Box,
                   ((wifi5Mask >> idx) & 1u) != 0);
    }
  }
}
#endif

void enterConfig() {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, SCR_W, TOP_H, C_TOPBAR);
  tft.fillRect(0, TOP_H - 1, SCR_W, 1, C_EDGE);
  drawButton(BACK_X, BACK_Y, BACK_W, BACK_H, "< Back", C_CARD, C_TEXT);
#if BOARD_CROWPANEL_7
  drawTextTL("Settings", 160, 12, 2, C_TEXT);
#else
  drawTextTL("Settings", BACK_X + BACK_W + 12, 8, 2, C_TEXT);
#endif
  CfgGeom g = cfgGeom();
  drawConfigRow(g, 0);
  drawConfigRow(g, 1);
  if (scanWifi24) drawConfigChannels(g, cfgSubY(g));
#if BOARD_ESP32_C5
  drawConfigRow(g, 2);
  if (scanWifi5) drawConfig5G(g, cfgCh5Y(g));
  int infoY = (scanWifi5 ? cfgCh5Y(g) + g.ch5H : cfgRowY(g, 3)) + 3;
  if (infoY + 8 <= SCR_H)
    drawTextTL("Scan changes apply at once.", g.x + 4, infoY, 1, C_MUTED);
#else
  int infoY = cfgRowY(g, 2) + 4;
  drawTextTL("Scan changes apply at once.", g.x + 4, infoY, 1, C_MUTED);
  drawTextTL("5 GHz scan is not supported on this board.", g.x + 4, infoY + 14, 1, C_MUTED);
#endif
  drawRotateBtn();
  drawCfgRotateBtn();
}

void updateConfig() {
  if (!touch.justPressed) return;
  if (hitCfgRotateBtn(touch.x, touch.y) || hitRotateBtn(touch.x, touch.y)) {
    rotateUi();
    return;
  }
  if (touch.y < TOP_H && touch.x < BACK_X + BACK_W + 4) {
    setScreen(SCR_SCAN);
    return;
  }
  CfgGeom g = cfgGeom();
#if BOARD_ESP32_C5
  int rows = 3;
#else
  int rows = 2;
#endif
  // RFall button: shown only with one channel in an on band.
  if (rfallReady24()) {
    int bx = rfBtnX(g), by = cfgBtnY(g, 1);
    if (touch.x >= bx && touch.x <= bx + g.rfW &&
        touch.y >= by && touch.y <= by + g.btnH) {
      enterRfall(0, wifi24SingleCh());
      return;
    }
  }
#if BOARD_ESP32_C5
  if (rfallReady5()) {
    int bx = rfBtnX(g), by = cfgBtnY(g, 2);
    if (touch.x >= bx && touch.x <= bx + g.rfW &&
        touch.y >= by && touch.y <= by + g.btnH) {
      enterRfall(1, wifi5SingleCh());
      return;
    }
  }
#endif
  // 2.4 GHz channel panel: tap a cell to check or skip that channel.
  if (scanWifi24) {
    int subY = cfgSubY(g);
    if (touch.y >= subY && touch.y <= subY + g.subH &&
        touch.x >= g.x && touch.x <= g.x + g.w) {
      int i = (touch.x - g.x) / g.cellW;
      if (i < 0 || i > CH_MAX - CH_MIN) return;
      uint16_t bit = (uint16_t)(1u << i);
      if (wifi24Mask & bit) {
        if (wifi24Count() <= 1) {
          Serial.println(F("SCAN: 2.4G keep at least one channel"));
          return;
        }
        wifi24Mask &= ~bit;
      } else {
        wifi24Mask |= bit;
      }
      Serial.printf("SCAN: 2.4G ch %u %s\n", (unsigned)(CH_MIN + i),
                    (wifi24Mask & bit) ? "on" : "skip");
      drawChannelBox(g, subY, i);
      drawConfigRow(g, 1);   // show or hide RFall
      return;
    }
  }
#if BOARD_ESP32_C5
  // 5 GHz channel panel: tap a cell to check or skip that channel.
  if (scanWifi5) {
    int subY = cfgCh5Y(g);
    if (touch.y >= subY && touch.y < subY + g.ch5H &&
        touch.x >= g.x && touch.x <= g.x + g.w) {
      int grp = (touch.y - subY) / g.ch5GroupH;
      if (grp > 2) grp = 2;
      const Ch5Group& gr = CH5_GROUPS[grp];
      int cellW = g.w / gr.count;
      int j = (touch.x - g.x) / cellW;
      if (j < 0 || j >= gr.count) return;
      int idx = gr.start + j;
      uint32_t bit = 1u << idx;
      if (wifi5Mask & bit) {
        if (wifi5Count() <= 1) {
          Serial.println(F("SCAN: 5G keep at least one channel"));
          return;
        }
        wifi5Mask &= ~bit;
      } else {
        wifi5Mask |= bit;
      }
      Serial.printf("SCAN: 5G ch %u %s\n", (unsigned)CH5_CAND[idx],
                    (wifi5Mask & bit) ? "on" : "skip");
      drawConfig5G(g, subY);
      drawConfigRow(g, 2);   // show or hide RFall
      return;
    }
  }
#endif
  for (int r = 0; r < rows; r++) {
    int bx = cfgBtnX(g), by = cfgBtnY(g, r);
    if (touch.x >= bx && touch.x <= bx + g.btnW &&
        touch.y >= by && touch.y <= by + g.btnH) {
      if (r == 0) toggleBleScan();
      else if (r == 1) toggleWifi24Scan();
      else toggleWifi5Scan();
      return;
    }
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
// CYD and Rocky: meter geometry comes from the current UiGeo (landscape or
// portrait).
#define METER_ARC_STEP 4.0f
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

// Draw one cached Locate text field. An invalid field was already cleared by a
// full clear, so it draws without a per-field clear.
void drawLocField(LocField& f, const char* s, uint16_t col,
                  int x, int y, int w, int h, uint8_t font) {
  if (f.valid && f.col == col && strcmp(f.text, s) == 0) return;
  if (f.valid) tft.fillRect(x, y, w, h, C_BG);
  drawTextTL(s, x, y, font, col);
  snprintf(f.text, sizeof(f.text), "%s", s);
  f.col = col;
  f.valid = true;
}

void drawLocateHeader() {
  char l[3][96] = {"", "", ""};
  uint16_t col[3] = {C_TEXT, C_MUTED, C_MUTED};
  char ms[18];
  macToStr(selMac, ms);

  if (selKind == 1) {
    BleDev* d = findBle(selMac);
    if (!d) {
      snprintf(l[0], sizeof(l[0]), "Device lost");
      col[0] = C_RED;
    } else {
      snprintf(l[0], sizeof(l[0]), "%s", d->name[0] ? d->name : "(no name)");
      fitText(l[0], 2, SCR_W - LOC_HDR_X - 4);
      const char* vend = ouiLookup(d->mac);
      if (!vend) vend = nameHint(d->name);
      const char* at = (d->addrType == 0 || d->addrType == 2) ? "public" : "random";
      if (vend) snprintf(l[1], sizeof(l[1]), "%s  %s  %s", ms, at, vend);
      else snprintf(l[1], sizeof(l[1]), "%s  %s addr", ms, at);
      fitText(l[1], 1, SCR_W - LOC_HDR_X - 4);
      const char* mf = mfgLookup(d->mfgId);
      char txb[12];
      if (d->txPower != -127) snprintf(txb, sizeof(txb), "%d", d->txPower);
      else snprintf(txb, sizeof(txb), "?");
      if (mf) snprintf(l[2], sizeof(l[2]), "BLE  mfg %s  tx %s dBm  adv %lu", mf, txb, (unsigned long)d->advCount);
      else if (d->mfgId != 0xFFFF) snprintf(l[2], sizeof(l[2]), "BLE  mfg 0x%04X  tx %s dBm  adv %lu", d->mfgId, txb, (unsigned long)d->advCount);
      else snprintf(l[2], sizeof(l[2]), "BLE  tx %s dBm  adv %lu", txb, (unsigned long)d->advCount);
      fitText(l[2], 1, SCR_W - LOC_HDR_X - 4);
    }
  } else if (selKind >= 2) {
    WifiDev* d = findWifi(selKind, selMac);
    if (!d) {
      snprintf(l[0], sizeof(l[0]), "Device lost");
      col[0] = C_RED;
    } else {
      const char* vend = ouiLookup(d->mac);
      const char* role = (selKind == 3) ? "802.11 AP" : "802.11 STA";
      if (selKind == 2 && hasProbeInfo(d)) probeLabel(d, l[0], sizeof(l[0]));
      else snprintf(l[0], sizeof(l[0]), "%s", vend ? vend : role);
      fitText(l[0], 2, SCR_W - LOC_HDR_X - 4);

      char bm[18];
      macToStr(d->bssid, bm);
      bool bssidOk = !isZeroAddr(d->bssid);
      if (selKind == 3) {
        snprintf(l[1], sizeof(l[1]), "%s  station  ch %u  frames %lu", ms, d->ch, (unsigned long)d->frames);
      } else if (hasProbeInfo(d) && vend) {
        snprintf(l[1], sizeof(l[1]), "%s  %s  %s", ms, role, vend);
      } else if (isRandomMac(d->mac)) {
        snprintf(l[1], sizeof(l[1]), "%s  %s  random MAC", ms, role);
      } else {
        snprintf(l[1], sizeof(l[1]), "%s  %s", ms, role);
      }
      fitText(l[1], 1, SCR_W - LOC_HDR_X - 4);

      if (selKind == 3) {
        const char* apName = bssidOk ? apSsidFor(d->bssid) : nullptr;
        if (bssidOk && apName) snprintf(l[2], sizeof(l[2]), "AP \"%.32s\"  %s", apName, bm);
        else if (bssidOk) snprintf(l[2], sizeof(l[2]), "AP %s  (no beacon yet)", bm);
        else snprintf(l[2], sizeof(l[2]), "AP unknown");
      } else if (bssidOk) {
        snprintf(l[2], sizeof(l[2]), "ch %u  frames %lu  bssid %s", d->ch, (unsigned long)d->frames, bm);
      } else {
        snprintf(l[2], sizeof(l[2]), "2.4 GHz  ch %u  frames %lu", d->ch, (unsigned long)d->frames);
      }
      fitText(l[2], 1, SCR_W - LOC_HDR_X - 4);
    }
  }

  if (!locHdrValid) {
    tft.fillRect(0, TOP_H, SCR_W, LOC_HDR_H, C_BG);
    for (int i = 0; i < 3; i++) locHdrF[i].valid = false;
    locHdrValid = true;
  }
  const int ys[3] = {LOC_HDR_Y1, LOC_HDR_Y2, LOC_HDR_Y3};
  const int hs[3] = {LOC_FONT2_H, LOC_FONT1_H, LOC_FONT1_H};
  const uint8_t fs[3] = {2, 1, 1};
  for (int i = 0; i < 3; i++)
    drawLocField(locHdrF[i], l[i], col[i], LOC_HDR_X, ys[i], SCR_W - LOC_HDR_X, hs[i], fs[i]);
}

void drawLocateSignal(uint32_t now) {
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
    if (locSigState != 2) {
      tft.fillRect(0, SIG_CLEAR_Y, METER_X, SIG_CLEAR_H, C_BG);
      if (SCR_W < 300) drawTextMC("Device gone", METER_X / 2, SIG_NODEV_Y, 2, C_MUTED);
      else drawTextMC("Device not in table", SIG_NODEV_X, SIG_NODEV_Y, 2, C_MUTED);
      for (int i = 0; i < 5; i++) locSigF[i].valid = false;
      locSigState = 2;
    }
    return;
  }

  bool lost = (age > 4000);
  uint16_t col = lost ? C_MUTED : rssiColor(rssi);
  if (locSigState != 1) {
    tft.fillRect(0, SIG_CLEAR_Y, METER_X, SIG_CLEAR_H, C_BG);
    drawTextTL("dBm", SIG_RX + SIG_DBM_DX, SIG_DBM_Y, 2, C_MUTED);
    for (int i = 0; i < 5; i++) locSigF[i].valid = false;
    locSigState = 1;
  }

  const int rx = SIG_RX;
  const int fw = METER_X - rx - 4;
  char buf[40], sbuf[48], abuf[40];
  snprintf(buf, sizeof(buf), "%d", rssi);
  drawLocField(locSigF[0], buf, col, rx, SIG_RSSI_Y, SIG_DBM_DX - 2, LOC_FONT4_H, 4);

  const char* prox;
  if (lost) prox = "SEARCHING";
  else if (rssi > -55) prox = "VERY CLOSE";
  else if (rssi > -68) prox = "CLOSE";
  else if (rssi > -80) prox = "NEAR";
  else prox = "FAR";
  drawLocField(locSigF[1], prox, lost ? C_AMBER : rssiColor(rssi), rx, SIG_PROX_Y, fw, LOC_FONT2_H, 2);

  if (!lost) {
    float dist = powf(10.0f, (float)(tx - avg) / 20.0f);
    if (dist < 0.2f) dist = 0.2f;
    if (dist > 999.0f) dist = 999.0f;
    if (dist < 10.0f) snprintf(buf, sizeof(buf), "~%.1f m away", dist);
    else snprintf(buf, sizeof(buf), "~%.0f m away", dist);
  } else {
    if (age > 100000UL) snprintf(buf, sizeof(buf), "searching...");
    else snprintf(buf, sizeof(buf), "no signal %lus", (unsigned long)(age / 1000));
  }
  drawLocField(locSigF[2], buf, C_MUTED, rx, SIG_DIST_Y, fw, LOC_FONT2_H, 2);

  if (SCR_W < 300) snprintf(sbuf, sizeof(sbuf), "avg %d pk %d", avg, peak);
  else snprintf(sbuf, sizeof(sbuf), "avg %d  pk %d", avg, peak);
  drawLocField(locSigF[3], sbuf, C_MUTED, rx, SIG_AVG_Y, fw, LOC_FONT1_H, 1);

  if (age < 100000UL) {
    if (SCR_W < 300) snprintf(abuf, sizeof(abuf), "seen %lu %.1fs", (unsigned long)frames, (float)age / 1000.0f);
    else snprintf(abuf, sizeof(abuf), "seen %lu  %.1f s ago", (unsigned long)frames, (float)age / 1000.0f);
  }
  else snprintf(abuf, sizeof(abuf), "seen %lu  lost", (unsigned long)frames);
  drawLocField(locSigF[4], abuf, lost ? C_AMBER : C_MUTED, rx, SIG_SEEN_Y, fw, LOC_FONT1_H, 1);
}

void drawLocateHistory(bool full) {
#if BOARD_CROWPANEL_7
  const int cx = 16, cy = 348, cw = 768, ch = 64, lx = 28, ly = 350;
  // Plot area starts below the label and ends above the card border, so the
  // plot clear never cuts the text or the border.
  const int x0 = 34, x1 = 768, yTop = 372, yBot = 404, dotR = 4;
#else
  // Card sits just above the bottom area in both orientations.
  const int ch = 38;
  const int cx = 8, cy = LOC_BOTTOM_Y - ch, cw = SCR_W - 16;
  const int lx = cx + 6, ly = cy + 2;
  // Plot area starts below the label and ends above the card border, so the
  // plot clear never cuts the text or the border.
  const int x0 = cx + 8, x1 = cx + cw - 8, yTop = cy + 13, yBot = cy + 33, dotR = 2;
#endif
  if (!full && locHist.valid && locHist.count == histCount && locHist.head == histHead) return;
  if (full) {
    tft.fillRoundRect(cx, cy, cw, ch, CARD_RADIUS, C_CARD);
    tft.drawRoundRect(cx, cy, cw, ch, CARD_RADIUS, C_EDGE);
    drawTextTL("signal history 20 s", lx, ly, 1, C_MUTED);
  }

  // Refresh only the plot area; the card and label stay static.
  const int px0 = x0 - dotR - 1;
  const int py0 = yTop - dotR - 1;
  tft.fillRect(px0, py0, x1 + dotR + 2 - px0, yBot + dotR + 2 - py0, C_CARD);
  for (int v = -40; v >= -80; v -= 20) {
    int gy = yBot - (int)((v + 100) * (yBot - yTop) / 70.0f);
    tft.drawFastHLine(x0, gy, x1 - x0, C_TRACK);
  }
  if (histCount >= 2) {
    int prevX = 0, prevY = 0;
    for (int k = 0; k < histCount; k++) {
      int idx = (histHead + HIST_N - histCount + 1 + k) % HIST_N;
      int v = hist[idx];
      int x = x0 + k * (x1 - x0) / (HIST_N - 1);
      int y = yBot - (int)((v + 100) * (yBot - yTop) / 70.0f);
      y = constrain(y, yTop, yBot);
      if (k > 0) tft.drawLine(prevX, prevY, x, y, C_ACCENT);
      prevX = x;
      prevY = y;
    }
    tft.fillCircle(prevX, prevY, dotR, C_AMBER);
  }
  locHist.valid = true;
  locHist.count = histCount;
  locHist.head = histHead;
}

void drawBeepBtn() {
  drawButton(BEEP_X, BEEP_Y, BEEP_W, BEEP_H, beepOn ? "Beep ON" : "Beep OFF", beepOn ? C_GREEN : C_CARD, beepOn ? C_DARK : C_TEXT);
}

void drawLocateBottom() {
  tft.fillRect(0, LOC_BOTTOM_Y, SCR_W, SCR_H - LOC_BOTTOM_Y, C_BG);
  drawBeepBtn();
#if BOARD_CROWPANEL_7
  drawTextMC("Walk slowly. Peak = closest.", 503, 446, 1, C_MUTED);
#elif UI_ROTATE
  if (SCR_W < 300) {
    drawTextMC("RGB LED = signal level", SCR_W / 2, 262, 1, C_MUTED);
    drawTextMC("Walk slowly. Peak = closest.", SCR_W / 2, 276, 1, C_MUTED);
  } else {
    drawTextMC("RGB LED = signal level", 196, 216, 1, C_MUTED);
    drawTextMC("Walk slowly. Peak = closest.", 196, 228, 1, C_MUTED);
  }
#endif
  drawRotateBtn();
}

void enterLocate() {
  histCount = 0;
  histHead = 0;
  lastHistMs = 0;
  lastLocDraw = 0;
  lastLocHeader = 0;
  locHdrValid = false;
  locSigState = 0;
  locHist.valid = false;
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
  drawLocateHistory(true);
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
    if (hitRotateBtn(touch.x, touch.y)) {
      rotateUi();
      return;
    }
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
    drawLocateHistory(false);
    Serial.printf("METER: rssi=%d needle=%d peak=%d\n", recent ? rssi : -100,
                  (int)lroundf(meterVal), (int)lroundf(meterPeak));
  }
  applyLocateLed();
}

// ---------------------------------------------------------------- screen switch
#if UI_ROTATE
// Rotate the HMI 90 degrees clockwise and redraw the open screen.
void rotateUi() {
  uiRot = (uiRot + 1) % UI_ROT_STEPS;
  applyOrientation();
  Serial.printf("ROT: %s (%d deg CW)\n", (uiRot & 1) ? "portrait" : "landscape", uiRot * 90);
  if (screen == SCR_SCAN) enterScan();
  else if (screen == SCR_LOCATE) enterLocate();
  else if (screen == SCR_CALIB) startCalibration(calReturn);
  else if (screen == SCR_CONFIG) enterConfig();
  else if (screen == SCR_RFALL) rfallRedraw();
}
#else
void rotateUi() {}
#endif

void setScreen(Screen s) {
  if (screen == SCR_LOCATE && s != SCR_LOCATE) {
    toneOff();
    setLedOff();
    beepOn = false;
  }
  if (screen == SCR_RFALL && s != SCR_RFALL) rfallStop();
  screen = s;
  Serial.printf("SCREEN: %s\n", s == SCR_SCAN ? "SCAN" : (s == SCR_LOCATE ? "LOCATE" :
                (s == SCR_CALIB ? "CALIB" : (s == SCR_CONFIG ? "CONFIG" : "RFALL"))));
  if (s == SCR_SCAN) enterScan();
  else if (s == SCR_LOCATE) enterLocate();
  else if (s == SCR_CONFIG) enterConfig();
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
    Serial.printf("  %4d avg %4d pk %4d adv %5lu  %s %s  first %lus last %lus  \"%s\"  %s\n", d->rssi,
                  (int)lroundf(d->filt), d->peak, (unsigned long)d->advCount, ms,
                  (d->addrType == 0 || d->addrType == 2) ? "pub" : "rnd",
                  (unsigned long)(d->firstMs / 1000), (unsigned long)(d->lastMs / 1000),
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
        char pb[160];
        formatProbes(d, pb, sizeof(pb));
        Serial.printf("  %4d avg %4d pk %4d ch %2u frames %6lu  %s  probe \"%s\"  %s\n", d->rssi,
                      (int)lroundf(d->filt), d->peak, d->ch, (unsigned long)d->frames, ms, pb,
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
    else if (c == '2') toggleWifi24Scan();
#if BOARD_ESP32_C5
    else if (c == '3') toggleWifi5Scan();
#endif
    else if (c == 's' || c == 'S') toggleBleScanMode();
#if BOARD_ESP32_C5
    else if (c == '5') {
      Serial.printf("5G: %d supported channels:", wifi5gCount);
      for (int i = 0; i < scanChCount; i++) if (scanCh[i] > CH_MAX) Serial.printf(" %u", scanCh[i]);
      int active = 0;
      if (scanWifi24) active += wifi24Count();
      if (scanWifi5) active += wifi5ActiveCount();
      if (active == 0)
        Serial.printf("\n5G: Wi-Fi phase idle (0 active channels), current ch %u\n", hopCh);
      else
        Serial.printf("\n5G: Wi-Fi phase %lu ms (%d channels x %d ms), current ch %u\n",
                      (unsigned long)wifiPhaseMs(), active, HOP_MS, hopCh);
    }
#endif
    else if (c == 'r' || c == 'R') {
      if (screen == SCR_RFALL) setScreen(SCR_CONFIG);
      else if (rfallReady24()) enterRfall(0, wifi24SingleCh());
#if BOARD_ESP32_C5
      else if (rfallReady5()) enterRfall(1, wifi5SingleCh());
#endif
      else Serial.println(F("RFALL: needs one channel in an on band"));
    }
    else if (c == 'j' || c == 'J') {
      // Test aid: 2.4 GHz on, only channel 6 checked.
      scanWifi24 = true;
      wifi24Mask = (uint16_t)(1u << (6 - CH_MIN));
      Serial.println(F("SCAN: Wi-Fi 2.4G on, only ch 6"));
      if (screen == SCR_RFALL) setScreen(SCR_CONFIG);
      else if (screen == SCR_CONFIG) enterConfig();
      else invalidateScanList();
    }
#if BOARD_ESP32_C5
    else if (c == 'v' || c == 'V') {
      // Test aid: 5 GHz on, only channel 36 checked.
      int idx = wifi5Index(36);
      if (idx >= 0) {
        scanWifi5 = true;
        wifi5Mask = 1u << idx;
        Serial.println(F("SCAN: Wi-Fi 5G on, only ch 36"));
        if (screen == SCR_RFALL) setScreen(SCR_CONFIG);
        else if (screen == SCR_CONFIG) enterConfig();
        else invalidateScanList();
      }
    }
#endif
    else if (c == 'f' || c == 'F') printRfallRow();
    else if (c == 'i' || c == 'I') {
      Serial.printf("INFO heap=%uKB ble=%d clients=%d stations=%d tab=%d phase=%d bleActive=%d wifiActive=%d paused=%d log=%d scanBle=%d scan24=%d scan5=%d lockCh=%u\n",
                    (unsigned)(ESP.getFreeHeap() / 1024), bleCount, wifiClientCount, wifiStationCount, scanTab,
                    (int)phase, bleActive ? 1 : 0, wifiActive ? 1 : 0, paused ? 1 : 0, logEnabled ? 1 : 0,
                    scanBle ? 1 : 0, scanWifi24 ? 1 : 0, scanWifi5 ? 1 : 0, wifiLocked ? lockedCh : 0);
    }
    else if (c == '?' || c == 'h' || c == 'H') {
      Serial.println(F("Commands: b=BLE list  w=Wi-Fi lists  t=next tab  x=locate first  p=pause  c=clear  l=log on/off  1=BLE on/off  2=2.4G on/off  3=5G on/off  s=BLE active/passive  i=info  ?=help"));
      Serial.println(F("RFall: r=open/close  f=newest row  j=2.4G only ch 6"));
#if BOARD_CROWPANEL_7
      Serial.println(F("Extra (CrowPanel): g=touch report log on/off"));
#endif
#if BOARD_ESP32_C5
      Serial.println(F("Extra (C5): 5=5 GHz channel info  v=5G only ch 36"));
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
#if BOARD_ESP32_C5
  esp_err_t bm = esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
  Serial.printf("WIFI: band mode AUTO %s\n", bm == ESP_OK ? "OK" : esp_err_to_name(bm));
  // Wi-Fi 6: set the 2.4 GHz and 5 GHz protocol sets, including 802.11ax.
  // (esp_wifi_set_protocol() is not valid in AUTO band mode.)
  wifi_protocols_t protos = {};
  protos.ghz_2g = WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_11AX;
  protos.ghz_5g = WIFI_PROTOCOL_11A | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_11AC | WIFI_PROTOCOL_11AX;
  esp_err_t pe = esp_wifi_set_protocols(WIFI_IF_STA, &protos);
  Serial.printf("WIFI: protocols 2.4G=0x%x 5G=0x%x (802.11ax) %s\n", protos.ghz_2g, protos.ghz_5g,
                pe == ESP_OK ? "OK" : esp_err_to_name(pe));
#endif
  esp_wifi_get_mac(WIFI_IF_STA, ownMac);
  probeWifiChannels();
  tuneWifiChannel(CH_MIN);

  NimBLEDevice::init("");
  NimBLEScan* scan = NimBLEDevice::getScan();
#if BOARD_ESP32_C5
  scan->setScanCallbacks(new BleAdvCallbacks(), true);
#else
  scan->setAdvertisedDeviceCallbacks(new BleAdvCallbacks(), false);
#endif
  scan->setActiveScan(!blePassive);
  scan->setInterval(100);
  scan->setWindow(99);
  scan->setDuplicateFilter(false);
  Serial.printf("BLE: scan mode %s\n", blePassive ? "passive" : "active");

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
#elif BOARD_ESP32_C5
  pinMode(PIN_TFT_BL, OUTPUT);
  digitalWrite(PIN_TFT_BL, HIGH);
  tft.init();
  digitalWrite(PIN_TFT_BL, HIGH);
  static uint16_t c5TouchCal[5] = {225, 3413, 403, 3334, 1};
  tft.setTouch(c5TouchCal);
  applyOrientation();  // vendor landscape (hardware rotation 3), uiRot 0
  calValid = true;     // fixed vendor calibration, no calibration screen
  setLedOff();
#else
  ts.begin();          // bit-banged touch; takes no SPI peripheral
  tft.init();
  applyOrientation();  // landscape 320 x 240 (uiRot 0)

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
#elif BOARD_ESP32_C5
  Serial.printf("Board: RockBase NM-CYD-C5 (ESP32-C5, 320x240 ST7789 shared SPI, WS2812), PSRAM %u KB\n",
                (unsigned)(ESP.getPsramSize() / 1024));
  Serial.printf("Flash: %u MB, free heap: %u KB\n", (unsigned)(ESP.getFlashChipSize() / 1048576),
                (unsigned)(ESP.getFreeHeap() / 1024));
#else
  Serial.printf("Flash: %u MB, free heap: %u KB\n", (unsigned)(ESP.getFlashChipSize() / 1048576),
                (unsigned)(ESP.getFreeHeap() / 1024));
#endif
  Serial.println(F("Commands: b=BLE list  w=Wi-Fi lists  t=next tab  x=locate first  p=pause  c=clear  l=log on/off  1=BLE on/off  2=2.4G on/off  3=5G on/off  i=info  ?=help"));
#if BOARD_CROWPANEL_7
  Serial.println(F("Calibration: not needed (capacitive touch)"));
#elif BOARD_ESP32_C5
  Serial.println(F("Calibration: fixed vendor touch values (no calibration screen)"));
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
  int sy = (SCR_H - 240) / 2;
  drawTextMC("RF Scout", SCR_W / 2, 88 + sy, 4, C_ACCENT);
  drawTextMC("BLE & Wi-Fi device finder", SCR_W / 2, 124 + sy, 2, C_TEXT);
  drawTextMC("Tap a device to locate it", SCR_W / 2, 148 + sy, 1, C_MUTED);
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
    case SCR_CONFIG:  updateConfig();      break;
    case SCR_RFALL:   updateRfall();       break;
  }
}
