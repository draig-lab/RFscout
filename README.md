# RF Scout

BLE and Wi-Fi (802.11) device finder for the **ESP32-2432S028R** "Cheap Yellow
Display" (CYD: 320x240 touch TFT, ESP32-WROOM-32, microSD), the
**Elecrow CrowPanel 7.0-inch ESP32-S3** (Crow), and the **RockBase NM-CYD-C5**
("Rocky": ESP32-C5, dual-band 2.4/5 GHz Wi-Fi 6, 320x240 touch TFT).

Use it to see which BLE devices and Wi-Fi clients are near you (2.4 GHz on
CYD/Crow; 2.4 GHz and 5 GHz on Rocky), and to walk towards a selected device
with a live signal meter, beeper and LED.

## What it does

| Function | Details |
|---|---|
| **BLE devices** | Active scan by default; passive scan with serial key `s` (no scan requests sent, so names show only when the device advertises them). Shows address, address type (`pub`/`rnd`), name, manufacturer ID, TX power, RSSI, average RSSI, peak RSSI, advertisement count, and first/last seen time (serial list and CSV). Shows the brand name from the Bluetooth company ID table, or from the name hint table when the address is random. |
| **802.11 STA** (clients) | Promiscuous Wi-Fi capture on 2.4 GHz channels 1-13, plus 5 GHz channels on Rocky. Finds clients from management frames (probe request, assoc, auth, action). Shows MAC, vendor name from the built-in OUI table, "random MAC" for locally administered addresses, probed SSIDs (up to 4 per device, plus a +N count on the row), "(wildcard)" for broadcast probes, channel, BSSID, frame count and RSSI. |
| **802.11 AP** (stations) | Same capture, separate list. Stations are devices seen in data frames (connected to an access point, ToDS/FromDS). Shows MAC, vendor name from the built-in OUI table, AP (BSSID), channel, frame count and RSSI. Beacon frames are used to learn the access point name (SSID) for each BSSID. A hidden network (beacon with an empty SSID) is kept and labelled "(hidden)" until a beacon with the name arrives. When the name is known, the station row shows the AP name, and Locate shows the AP name next to the AP address. |
| **Locate** | Tap a device in the list. Shows signal stats on the left (big RSSI number, proximity word, rough distance estimate, average/peak, seen count) and an analog RSSI meter on the right with a moving needle and peak marker. The meter face is a static image; only the needle and peak marker redraw. A 20-second signal history graph sits below. Optional beeper gets faster and higher when the signal gets stronger. The RGB LED goes red -> yellow -> green with the signal. |
| **RFall** | Channel frequency waterfall for one Wi-Fi channel. Shown on Settings when a band is on and exactly one channel is checked. The radio locks to that channel and draws CSI (Channel State Information) amplitude across the 52 data subcarriers of the 20 MHz channel against time (newest row at top). The DC subcarrier is not drawn. Relative colour scale: row max = red, 24 dB below = dark. |
| **SD log** | Toggle **Log** to append rows to `/rfscout.csv` on the microSD card every 2 seconds. |
| **Serial** | Live discovery messages and single-letter commands at 115200 baud. |

## One radio: time slicing

The ESP32 has one radio.

- **All scans off at boot**: BLE scan, 2.4 GHz scan and 5 GHz scan start OFF.
  Turn them on in the Settings screen (cog button at the top right).
- **BLE on + WiFi on**: the firmware alternates 2.5 s BLE scan and one Wi-Fi
  phase. The phase visits every enabled channel for 250 ms: 13 2.4 GHz channels
  = 3.25 s; on Rocky 28 5 GHz channels = 7 s; both bands = 41 channels = 10.25 s.
  Unchecked channels are skipped, so the phase gets shorter.
- **Only BLE on**: the BLE scan runs all the time.
- **Only WiFi on**: the Wi-Fi capture runs all the time on the enabled band(s).
- **All off**: both radios stop.

Each list has its own tab: **BLE**, **802.11 STA**, **802.11 AP**. Each tab shows its
own devices sorted by average RSSI, loudest first.
A device can be in the 802.11 STA list and
the 802.11 AP list if it sends probe requests and data frames.

While the **Locate** screen is open, the radio stays on the selected device's
type. For a Wi-Fi client or station the radio locks to the device's channel for
the whole Locate screen, even when the device goes quiet. This works for 2.4 GHz
and 5 GHz channels on Rocky. The receiver then hears every frame on that
channel, so the RSSI value and the meter needle update at frame rate.

While the **RFall** screen is open, the radio stops BLE and stays on the one
selected 2.4 GHz or 5 GHz channel. It does not hop. One waterfall row is added
every 0.4 s from the CSI data of the frames heard in that slot. A slot with no
frames gives an empty row. Tap **< Back** to return to Settings; normal
scanning resumes with the same settings.

## Refresh rates

Scans always run in the background. The screen only redraws on a timer, to
keep flicker low:

- Scan list: the list is checked every 0.2 seconds and sorted by average
  RSSI, loudest first, each time. The average RSSI is the smoothed value that
  Locate shows as avg. It moves less than one raw sample, so rows do not swap
  on noise. The row still shows the live RSSI and peak. A row frame (card,
  border) is drawn once and stays. Only the RSSI value and peak column on the
  right of each row refresh, once every 1 second. When a row takes a different
  device after a sort, only the text and value column repaint; the frame
  stays. The serial log prints `LIST: sort by RSSI, top <mac> avg=<n>
  rssi=<n>` when the top device changes.
  While a finger is down on the screen, the list holds its order. A tap on a
  row opens the device shown in that row at the moment of the tap.
- Scan status row: counts and radio phase update every 0.5 seconds.
- Locate details: the header lines and the signal fields (RSSI, proximity,
  distance, average/peak, seen) are cached. A line or field is cleared and
  redrawn once every 1 second only when its text or colour changes. The header
  and signal column are fully cleared only when Locate opens, rotates or the
  device appears/gone. The history card and label are static; only the plot
  area redraws, and only when a new sample arrives. History sampling, beeper
  and LED still run continuously.
- Locate RSSI meter: the meter face (card, label, arc, ticks) is static and
  drawn once when Locate opens. Only the needle and peak marker redraw, 10
  times per second from the latest RSSI value.

Tapping a list row opens Locate at once; the row uses the table from the last
list check (0.2 s), so a device found in the last fraction of a second can
appear on the next check.

The status line at the top shows the current phase (for example
`BLE scan 1.8s`, `Wi-Fi ch 6` or `Wi-Fi 5G ch 153`). On Rocky, 5 GHz rows in the
lists show `5G ch N` instead of `ch N`.

## Hardware and wiring

Reuses the pin setup from `cyd-showcase` and `cyd-doom`:

| Device | Bus | Pins |
|---|---|---|
| Display (ST7789 / ILI9341) | HSPI | MISO 12, MOSI 13, SCK 14, CS 15, DC 2, backlight 21 |
| Touch (XPT2046) | bit-banged GPIO | MOSI 32, MISO 39, CLK 25, CS 33, IRQ 36 |
| microSD | VSPI | MISO 19, MOSI 23, SCK 18, CS 5 |
| RGB LED (active LOW) | LEDC PWM | R 4, G 16, B 17 |
| Speaker amp | LEDC tone | GPIO 26 |

Touch is bit-banged so the SD card can own VSPI at the same time.

On the CYD builds, a small clockwise rotate button sits in the bottom-right
corner of every screen (Scan, Locate and Touch calibration). Each tap rotates
the HMI 90 degrees clockwise: 320x240 landscape, 240x320 portrait, 180 and 270
degrees. In portrait the CYD redraws its layout (7 list rows, narrower tabs
and buttons) so text stays upright, and the rotate button stays in the same
corner. Touch input follows the rotation. The rotation starts at portrait on
every boot, including the splash screen.

On Rocky (C5), a small clockwise rotate button sits at the top right of the
Settings screen. Each tap switches between the two upright layouts:
320x240 landscape and 240x320 portrait (90 degrees clockwise). In portrait
the whole UI redraws for the new resolution: 7 list rows, short tab labels,
the Settings rows and the 13-channel sub-menu. Touch input follows the
rotation. The rotation starts at portrait at boot, including the splash
screen. The Crow build has a fixed 800x480 layout and no rotate button.

Display variant:

- `cyd_st7789` (default): v3 boards with an ST7789 controller. Uses
  inversion off and RGB colour order, the same as Rocky, for the dark HMI.
- `cyd_ili9341`: v1/v2 boards with an ILI9341 controller.

If the screen stays white or the colours are wrong, build the other one.

### Elecrow CrowPanel 7.0-inch ESP32-S3 (`crowpanel7`)

Second target: ESP32-S3-WROOM-1-N4R8 (4 MB quad flash, 8 MB octal PSRAM,
`qio_opi`), 800x480 16-bit RGB565 parallel panel (EK9716BD3 + EK73002ACGB),
GT911 capacitive touch.

| Device | Bus | Pins |
|---|---|---|
| Display RGB565 + timing | LCD_CAM RGB | data 15,7,6,5,4,9,46,3,8,16,1,14,21,47,48,45; PCLK 0, HSYNC 39, VSYNC 40, DE 41 |
| Backlight | GPIO | 2 (HIGH) |
| Touch GT911 | I2C (SDA 19, SCL 20, addr 0x5D) | reset/INT on PCA9557 at 0x18 (V3.0 boards) |
| microSD | SPI | SCK 12, MISO 13, MOSI 11, CS 10 |

Differences from the CYD build:

- Display: LovyanGFX RGB panel, framebuffer in PSRAM (15 MHz pixel clock).
  The UI is drawn natively at 800x480 with its own layout and native
  LovyanGFX fonts: 16 px small text, 26 px medium text and a 24x48 px fixed
  font for the big RSSI value and the splash title. List rows are wider
  (6 rows on screen), buttons and cards are larger, and nothing is scaled or
  stretched.
- Touch: GT911 on I2C. No calibration screen. Raw 0..800 x 0..480 maps 1:1
  to the native 800x480 UI (no axis flip). Serial key `g` toggles touch report
  logging (`GT:` lines).
- No RGB LED on this board, so the Locate LED stays off. The Locate beeper
  uses the NS4168 I2S amplifier on DOUT 17, BCLK 42, LRCLK 18 (16 kHz, 16-bit
  stereo, sine tone). It starts at boot with `SOUND: NS4168 I2S ready` on
  serial. If the amplifier is not fitted, the output is harmless but silent.
- Flash uses `huge_app.csv` (3 MB app partition).

### RockBase NM-CYD-C5 ("Rocky", `rocky_c5`)

ESP32-C5-WROOM-1 (16 MB flash), 320x240 ST7789 TFT, XPT2046 resistive touch,
WS2812 RGB LED, CH340 USB-serial on UART0.

| Device | Bus | Pins |
|---|---|---|
| Display ST7789 + touch XPT2046 | shared SPI | SCK 6, MISO 2, MOSI 7; TFT CS 23, DC 24, RST -1, backlight 25; touch CS 1 |
| microSD | shared SPI | CS 10 |
| WS2812 RGB LED | GPIO | 27 |

Note: Rocky's app serial log is on the CH340 USB-serial port (UART0), not the
native USB port. Use the CH340 COM port for serial monitor tests.

Differences from the CYD build:

- **Wi-Fi 6 dual band**: the build sets band mode AUTO and protocols
  802.11b/g/n/ax for 2.4 GHz and 802.11a/n/ac/ax for 5 GHz.
- **5 GHz scan**: at boot the firmware probes every 5 GHz channel named by
  ESP-IDF 5.5 (36..177): it selects the 5 GHz band, tunes the channel and reads
  it back. All 28 channels tune on this board: 36 40 44 48 52 56 60 64 100 104
  108 112 116 120 124 128 132 136 140 144 149 153 157 161 165 169 173 177.
  The supported channels are added to the same channel hop and capture path as
  the 2.4 GHz channels. The boot log prints `5G: ch N OK/FAIL` for each channel
  and a `5G: supported channels:` summary. Key `5` prints the summary at any
  time.
- **Tracker**: 5 GHz clients and stations appear in the same 802.11 STA / AP
  lists and show `5G ch N`. Locate locks the radio to the device's 5 GHz
  channel (serial: `LOCK: ch N`) and updates the RSSI meter at frame rate, the
  same as for a 2.4 GHz device. The hop list is 41 channels, so the Wi-Fi phase
  is 10.25 s; the BLE phase stays 2.5 s.
- **Display**: vendored TFT_eSPI 2.5.43 with the RockBase C5 patch in `lib_c5`
  (used only by `rocky_c5`), ST7789, rotation 3, pins set in build flags, SPI
  20 MHz, inversion off.
- **Touch**: TFT_eSPI built-in XPT2046 driver with the fixed vendor calibration
  values (225, 3413, 403, 3334, 1). No calibration screen. Touch behavior was not
  verified on hardware.
- **SD log**: enabled. The microSD card shares the display SPI bus (CS 10).
  The SD library uses the same SPI bus object that TFT_eSPI starts, so the
  display, touch and card share SCK 6, MISO 2 and MOSI 7. Key `l` and the
  **Log OFF/ON** button work the same as on the other boards.
- **LED and beeper**: single WS2812 RGB LED on GPIO27 shows the Locate signal
  color. No speaker, so the Locate beeper is silent.
- **Toolchain**: Arduino-ESP32 3.3.12 (pioarduino platform 55.03.312-1, IDF
  5.5.5), NimBLE-Arduino 2.6.0. The framework package is separate from the
  Arduino-ESP32 2.x package used by CYD and Crow, so switching between those
  environments makes PlatformIO download packages again.

## Build and flash

```sh
cd cyd-scout
pio run                      # ST7789 build (default)
pio run -t upload            # flash (add --upload-port COMx if needed)
pio run -e cyd_ili9341       # ILI9341 build
pio run -e cyd_ili9341 -t upload
pio run -e crowpanel7        # Elecrow CrowPanel 7.0 ESP32-S3 build
pio run -e crowpanel7 -t upload --upload-port COM7   # e.g. Crow on COM7
pio run -e cyd_st7789 -t upload --upload-port COM6    # e.g. CYD on COM6
pio run -e rocky_c5          # RockBase NM-CYD-C5 (ESP32-C5) build
pio run -e rocky_c5 -t upload --upload-port COM8      # e.g. Rocky on COM8
```

The build uses the `huge_app.csv` partition table because NimBLE + Wi-Fi + TFT
needs more than the default 1.3 MB app partition.

## Controls

- **First boot**: on CYD, tap the centre of the 3 calibration targets. The
  result is saved in NVS (namespace `rfscout`). Scans start OFF until they are
  enabled on the Settings screen. Crow and Rocky do not show a calibration
  screen (Crow uses capacitive touch; Rocky uses fixed vendor values).
- **Tabs**: tap **BLE**, **802.11 STA** or **802.11 AP** at the top to change
  the list. The open tab is highlighted. On narrow screens the labels are
  shorter (`802 STA`, `802 AP`, or `STA`, `AP` in portrait).
- **Settings (cog)**: tap the cog button at the top right to open the Settings
  screen. It has three ON/OFF toggles: **BLE Scan**, **2.4 GHz Scan** and
  **5 GHz Scan** (Rocky only). All three are OFF after boot. When **2.4 GHz
  Scan** is ON, a channel row shows channels 1 to 13 below it. When **5 GHz
  Scan** is ON (Rocky), a panel below it shows the 5 GHz channels in three
  rows: U-NII-1 + U-NII-2A (36 to 64), U-NII-2C (100 to 144) and U-NII-3
  (149 to 177). Each row has channel numbers with checkboxes below. Tap a
  channel cell to check (scan) or uncheck (skip) that frequency. All 13
  2.4 GHz and all 28 5 GHz channels are checked after boot. The last checked
  channel in a band stays checked. The channel choices live in RAM and are
  lost at reset. Changes apply at once; tap **< Back** to return to the list.
  When a band is ON and exactly one channel is checked in that band, an
  **RFall** button appears in that band row, left of the ON button. Tap
  **RFall** to open the waterfall screen for that channel (see RFall below).
- **RFall**: top bar with **< Back** and the channel title, plus a small
  colour bar (low to high). The rest of the screen is the waterfall: x = 52
  data subcarriers across the selected 20 MHz channel (low frequency on the
  left; the DC centre bin is not drawn),
  y = time (newest row at top), colour = relative CSI amplitude. Edge
  frequencies and the channel centre are printed below the plot. A small
  rotate button sits in the top bar on CYD and Rocky; Crow has a fixed layout.
- **List**: tap a row to open **Locate**; the row shows its BLE, 802.11 client or
  802.11 station details. Use the up/down buttons on the right to page through
  devices. Devices are sorted by average RSSI, loudest first. A row keeps its static
  frame; only the RSSI column refreshes, once per second. The status line shows
  the count and the radio phase.
- **Pause**: stops both radios and keeps the table.
- **Log OFF/ON**: starts or stops the SD card log.
- **Clear**: empties both device tables.
- **Locate**: tap **< Back** to return. Tap **Beep OFF/ON** to toggle the
  proximity beeper. Walk slowly; the peak value shows where the signal was
  strongest. The RSSI meter needle moves 10 times per second; details refresh
  once every second.

## Serial diagnostics (115200 baud)

Boot prints chip, flash, heap, calibration state, SD card state and own MAC.
On Rocky the boot log also prints `WIFI: protocols ...`, `5G: ch N OK/FAIL`,
`5G: supported channels: ...` and the Wi-Fi phase length. While scanning it
prints `NEW BLE ...` and `NEW WIFI ...` for each new device and `RADIO: ...` for
each phase change. While Locate is open it prints `LOCK: ch N` when the Wi-Fi
channel lock changes, and `METER: rssi=... needle=... peak=...` once per second.

| Key | Action |
|---|---|
| `b` | Print the BLE device table |
| `w` | Print the 802.11 client table and the 802.11 station table |
| `t` | Switch to the next tab (BLE, 802.11 STA, 802.11 AP) |
| `x` | Open Locate for the first device in the open tab |
| `p` | Pause / resume scanning |
| `c` | Clear both tables |
| `l` | Toggle SD logging on/off |
| `1` | Toggle BLE scan on/off |
| `2` | Toggle 2.4 GHz Wi-Fi scan on/off |
| `3` | Toggle 5 GHz Wi-Fi scan on/off (Rocky only) |
| `5` | Print supported 5 GHz channels, phase length and current channel (Rocky only) |
| `j` | Test aid: 2.4 GHz scan on with only channel 6 checked |
| `v` | Test aid: 5 GHz scan on with only channel 36 checked (Rocky only) |
| `r` | Open or close RFall for the first band that has one channel |
| `f` | Print the newest RFall row (frames, peak bin, sampled values) |
| `i` | Print heap, table counts and radio state |
| `g` | Toggle GT911 touch report lines (Crow only) |
| `?` | Print the command list |

## SD log format

`/rfscout.csv` is appended (header written only for a new file):

```
ms,kind,mac,name,detail,rssi,avg,peak,frames,ch,first_ms,addr
```

Note: files written by older firmware used `WIFI` as the kind. New rows use
`CLIENT` and `STATION`.

- `ms`: device uptime in milliseconds at last sighting
- `kind`: `BLE`, `CLIENT` or `STATION`
- `name`: BLE name or probed SSIDs joined with `, ` (wildcard probes show `(wildcard)`; commas/quotes replaced with `;`)
- `detail`: manufacturer name for BLE; vendor hint for Wi-Fi
- `frames`: advertisement count (BLE) or captured frame count (Wi-Fi)
- `ch`: Wi-Fi channel (empty for BLE)
- `first_ms`: uptime in milliseconds at first sighting of the device
- `addr`: address type, `pub` (public) or `rnd` (random / locally administered)

The ESP32 has no clock, so timestamps are uptime in milliseconds.

## Limits

- CYD and Crow scan 2.4 GHz only. Rocky scans 2.4 GHz and 5 GHz (20 MHz primary
  channels; 6 GHz is not supported by the ESP32-C5). 5 GHz reception depends on
  the channel, local rules and the client's own channel use.
- RSSI is not a distance measurement. Walls, body position and antenna
  direction change it. The "m away" value is a rough log-distance estimate
  (TX power at 1 m: advertised BLE TX power or -59 dBm; -45 dBm for Wi-Fi, and
  the client's real TX power is unknown).
- Many phones and wearables use random BLE/Wi-Fi addresses that change over
  time; they are marked `rnd` / `random MAC`.
- The vendor table holds about 13,700 OUIs for 160 common brands (phones,
  computers, network gear, smart home, audio, cameras, printers, cars), taken
  from the IEEE registry. The BLE manufacturer table holds 163 Bluetooth SIG
  company IDs. Vendors outside these tables show no name.
- BLE names also give a brand hint (for example AirPods -> Apple, Galaxy ->
  Samsung) when the address is random and the OUI lookup gives nothing.
- The tables are generated by `tools/gen_identity.py` into
  `src/identity_tables.h`. Edit the brand list in the script and run it again
  to add more brands.
- Tables hold 40 BLE devices and 40 Wi-Fi clients. **Clear** resets them.
- Wi-Fi capture only sees frames on the channel the radio is tuned to at that
  moment, so a client seen once may take a few hops to reappear. One full
  1..13 sweep takes 3.25 s (13 x 250 ms).
- RFall uses Wi-Fi CSI, which only exists when a Wi-Fi frame is received. It
  does not measure noise or non-Wi-Fi signals (Bluetooth, Zigbee, microwave),
  so a quiet channel gives empty rows. Only OFDM frames give CSI: 802.11b
  beacons (1/2/5.5/11 Mbit/s) have no training field, so they give no row.
  Each OFDM frame heard gives one CSI record on all boards. On a channel
  with only 11b beacons and little data traffic, Crow (ESP32-S3) can show
  fewer rows than CYD and Rocky, because it does not decode weak OFDM
  frames (for example beacons of a far access point at about -85 dBm) that
  the ESP32 and ESP32-C5 radios still receive. The colour scale is relative to the
  strongest subcarrier in the same row, not calibrated dBm. The frequency
  order uses the CSI buffer layout from Espressif, checked against raw
  records: on ESP32-C5 (8-bit L-LTF buffer, 53 pairs) it is -26..-1, DC
  (always zero), +1..+26; on ESP32/S3 (128 bytes) it is 0..+31 then
  -32..-1. The DC centre bin is not drawn. When the chip marks the first
  word of a CSI record invalid, those two bins are dropped; on ESP32/S3 the
  +1 column is estimated as the mean of the -1 and +2 bins. Rocky (ESP32-C5)
  is the reference colour scale. Crow and CYD relative dB is mapped to the
  Rocky scale (Crow: gain 1.28, +1.6 dB; CYD: gain 1.08, +1.6 dB). The fit
  comes from one capture of all three boards on ch 6 at the same time.

## Status

- Four environments compile:
  - `cyd_st7789`: flash 1,222,193 bytes (38.9% of the 3 MB app partition),
    static RAM 63,296 bytes (19.3%).
  - `cyd_ili9341`: flash 1,222,301 bytes (38.9%), static RAM 63,296 bytes (19.3%).
  - `crowpanel7`: flash 1,215,001 bytes (38.6%), static RAM 61,160 bytes (18.7%).
- Checked on the CrowPanel 7.0 (Crow; ESP32-S3 rev v0.2, 4 MB flash, on COM6
  at the time of the check; the COM port can change):
  - Firmware boots, PSRAM 8189 KB seen, `TOUCH: GT911 addr=0x5D pca9557=1`,
    display framebuffer init without error, BLE scan and Wi-Fi capture
    alternate, BLE devices and Wi-Fi clients are found.
  - Touch is verified on the device: tabs, Scan ON/OFF, Clear, Log, Pause and
    Locate all respond to taps. Raw GT911 coordinates map directly to the
    screen space (no axis flip).
  - microSD card mounts (`SD: mounted, 29580 MB, SPI 4000 kHz`) and the Log
    button works with a card inserted.
  - Sound output is added: the NS4168 I2S amplifier on DOUT 17, BCLK 42,
    LRCLK 18 starts at boot (`SOUND: NS4168 I2S ready`) and the Locate Beep
    button is shown. No amplifier is connected on this board yet, so real
    sound output is not tested.
  - Serial `b` list shows brand names from the lookup tables (for example
    `Microsoft` and `LG`).
  - Analog RSSI meter and channel focus (checked over serial with key `x`, not
    by eye): BLE Locate showed the needle and peak marker moving (`METER:` lines
    changed every second). Wi-Fi Locate locked the radio to the device channel
    (`LOCK: ch 2`, `LOCK: ch 4`, `lockCh=2` / `lockCh=4` in `i`) and new Wi-Fi
    frames arrived only on the locked channel. The Wi-Fi station picked in this
    check sent no more data frames, so its needle stayed at the floor.
  - Not checked on this board: what the display shows (scaling, colours, the
    meter and stats layout, the static meter face) by eye.
- Checked on the CYD board (ESP32-D0WD-V3; on COM5 for the first check and
  on COM7 at the time of the lookup check):
  - Firmware boots, initialises NimBLE and Wi-Fi, mounts a microSD card.
  - BLE and Wi-Fi phases alternate; real BLE devices (names, RSSI, random
    addresses, manufacturer IDs) and Wi-Fi clients (channels, probe/data frames,
    random MAC flag) are found.
  - Serial commands `i`, `b`, `w`, `l` work; SD logging wrote rows to
    `/rfscout.csv`.
  - On/off toggles (tested with serial keys `1` and `2`): BLE off leaves only
    Wi-Fi capture running; WiFi off leaves only BLE scan running; both off
    stops both radios (`phase=0 bleActive=0 wifiActive=0`); turning them back
    on resumes the alternating phases.
  - Lookup tables work on the device: serial `b` list showed `LG`, `Microsoft`
    and `Bose` for BLE devices; serial `w` list showed `Tuya` and `Bose` for
    Wi-Fi stations. A Wi-Fi client whose address is not in the table showed no
    vendor name. The screen was not viewed for this check.
  - Analog RSSI meter and channel focus (checked over serial with key `x`, not
    by eye): BLE Locate showed the needle and peak marker moving. Wi-Fi station
    Locate locked to the station channel (`LOCK: ch 2`, `lockCh=2` in `i`) and
    the needle moved with incoming frames (`rssi=-92..-94`, needle `-92..-94`,
    peak held then fell). Wi-Fi client Locate locked to channel 6 (`LOCK: ch 6`,
    `lockCh=6`) and new frames arrived only on channel 6; that client sent no
    more frames after selection, so its needle stayed at the floor.
- Three tabs (BLE, 802.11 STA, 802.11 AP) and the per-tab Scan ON/OFF button:
  touch taps on the tab bar switched tabs (`TAB: 802.11 STA`, `TAB: 802.11 AP`),
  and a touch on the status-row button toggled the scan for the open tab
  (`SCAN: BLE off` / `SCAN: BLE on`). Serial key `t` also cycles tabs.
- Data check on hardware: clients list held probe-request and management
  devices, stations list held data-frame devices with AP BSSID, BLE list held
  BLE devices. A device that probed and sent data appeared in both Wi-Fi
  lists.
- AP names from beacons: the station table showed `ap 02:00:5E:10:20:30
  "HOME-NET"` for a station whose AP beacon was seen, and `?` for a
  station whose AP beacon was not seen yet. (Address and SSID are examples.)
- Not checked on hardware: the visual look of the RSSI meter, the swapped
  stats/meter layout, the static meter face, the tab bar, rows and Locate
  header with the AP name, the meter animation on screen, the static row
  frames and 1 s RSSI refresh on screen, the beeper and the RGB LED. Check
  these on the device.
- Device list redraw (flashed, serial checks done, not checked by eye): new devices
  are added at the end of the list within 0.2 s of detection. The row frame
  and its identifiers (name, MAC, vendor, channel) are static. Only the RSSI
  value and peak column refreshes, once per second. Rows no longer swap
  places when RSSI changes. The status row now clears only its left part, so
  the Scan ON/OFF button is not erased. Wi-Fi channel hop is 250 ms and the
  Wi-Fi phase is 3.25 s, so each phase visits all 13 channels.
- Channel hop timing (checked over serial on both boards at the earlier
  300 ms hop, with a temporary hop log that was then removed): hops were
  300 ms apart and no hop was late. The hop is now 250 ms with a 3.25 s Wi-Fi
  phase, so each phase fits 13 hops of 250 ms.
- Native 800x480 Crow HMI (built and flashed, not checked by eye): the Crow
  build now draws its own 800x480 layout with native fonts and 1:1 touch
  mapping. The CYD layout is unchanged. Check the list rows, tabs, buttons,
  status rows, Locate header, meter, signal stats and history graph on the
  screen.
- RFall (Rocky, built and flashed; checked over serial, not by eye): CSI
  callbacks arrive on 2.4 GHz ch 6 and 5 GHz ch 36 with a 106-byte buffer
  (52 data subcarriers). `r` opens RFall when one channel is selected; BLE stops,
  the radio locks to the channel, rows arrive every 0.4 s with frames and
  peak bins, `f` prints the newest row, pause stops the rows, `r` closes back
  to Settings and normal scanning resumes. The Settings RFall button, the
  waterfall look and touch taps are not viewed or tested by hand yet.
- Latest flash: Rocky on COM8 (`rocky_c5`), Crow on COM7 (`crowpanel7`) and
CYD on COM9 (`cyd_st7789`) with RFall, the 52-column layout and the per-board
RFall colour calibration (average-RSSI sort and tap guard also in this build).
Checked over serial: all three show 52 bins with the same median/spread on
ch 6 when sampled together; the screens are not viewed by eye. Earlier: Rocky with
  partial Locate redraws (cached header, signal fields and history plot).
  Earlier: Rocky with the 5 GHz channel sub-menu (U-NII groups) and the microSD
  log on the shared display SPI bus. Earlier: Rocky with the 2.4 GHz channel
  sub-menu and the Settings
  rotate button (landscape / portrait); Rocky with the Settings screen and
  scan toggles (off at boot); Crow on COM7 (`crowpanel7`) with the native
  800x480 HMI; CYD on COM6 (`cyd_st7789`) with the 3.25 s Wi-Fi phase build.
