# RF Scout

BLE and Wi-Fi (802.11) device finder for the **ESP32-2432S028R** "Cheap Yellow
Display" (CYD: 320x240 touch TFT, ESP32-WROOM-32, microSD) and the
**Elecrow CrowPanel 7.0-inch ESP32-S3** (Crow).

Use it to see which BLE devices and 2.4 GHz Wi-Fi clients are near you, and to
walk towards a selected device with a live signal meter, beeper and LED.

## What it does

| Function | Details |
|---|---|
| **BLE devices** | Passive + active scan with NimBLE. Shows address, address type (public/random), name, manufacturer ID, TX power, RSSI, average RSSI, peak RSSI and advertisement count. Shows the brand name from the Bluetooth company ID table, or from the name hint table when the address is random. |
| **802.11 clients** | Promiscuous Wi-Fi capture on 2.4 GHz channels 1-13. Finds clients from management frames (probe request, assoc, auth, action). Shows MAC, vendor name from the built-in OUI table, "random MAC" for locally administered addresses, probe request SSID, channel, BSSID, frame count and RSSI. |
| **802.11 stations** | Same capture, separate list. Stations are devices seen in data frames (connected to an access point, ToDS/FromDS). Shows MAC, vendor name from the built-in OUI table, AP (BSSID), channel, frame count and RSSI. Beacon frames are used to learn the access point name (SSID) for each BSSID. When the name is known, the station row shows the AP name, and Locate shows the AP name next to the AP address. |
| **Locate** | Tap a device in the list. Shows a big RSSI number, strength bar, proximity word, rough distance estimate, average/peak, and a 20-second signal history graph. Optional beeper gets faster and higher when the signal gets stronger. The RGB LED goes red -> yellow -> green with the signal. |
| **SD log** | Toggle **Log** to append rows to `/rfscout.csv` on the microSD card every 2 seconds. |
| **Serial** | Live discovery messages and single-letter commands at 115200 baud. |

## One radio: time slicing

The ESP32 has one 2.4 GHz radio.

- **BLE on + WiFi on**: the firmware alternates 2.5 s BLE scan and 3.5 s Wi-Fi
  capture (hopping channels 1..13 every 140 ms).
- **Only BLE on**: the BLE scan runs all the time.
- **Only WiFi on**: the Wi-Fi capture runs all the time.
- **Both off**: both radios stop.

Each list has its own tab: **BLE**, **Clients**, **Stations**. Each tab shows its
own devices, strongest RSSI first. A device can be in the Clients list and the
Stations list if it sends probe requests and data frames.

While the **Locate** screen is open, the radio stays on the selected device's
type. For a Wi-Fi client the radio locks to the client's last channel while the
client is still heard, and hops again when it goes quiet for 2.5 s.

## Refresh rates

Scans always run in the background. The screen only redraws on a timer, to
keep flicker low:

- Scan list: device list redraws once every 5 seconds. The small status line
  above it (counts and radio phase) updates every 0.5 seconds.
- Locate details: RSSI, meters, counts and the history graph redraw once every
  1 second. Signal sampling, beeper and LED still run continuously.

Tapping a list row opens Locate at once; the row uses the table from the last
list refresh, so a device found in the last few seconds can appear on the next
refresh.

The status line at the top shows the current phase (for example
`BLE scan 1.8s` or `Wi-Fi ch 6`).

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

Display variant:

- `cyd_st7789` (default): v3 boards with an ST7789 controller.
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
  The UI keeps the 320x240 layout and is scaled to 800x480 (x 2.5, y 2).
- Touch: GT911 on I2C. No calibration screen. Raw 0..800 x 0..480 maps
  directly to the 320x240 UI space (no axis flip). Serial key `g` toggles
  touch report logging (`GT:` lines).
- No RGB LED on this board, so the Locate LED stays off. The Locate beeper
  uses the NS4168 I2S amplifier on DOUT 17, BCLK 42, LRCLK 18 (16 kHz, 16-bit
  stereo, sine tone). It starts at boot with `SOUND: NS4168 I2S ready` on
  serial. If the amplifier is not fitted, the output is harmless but silent.
- Flash uses `huge_app.csv` (3 MB app partition).

## Build and flash

```sh
cd cyd-scout
pio run                      # ST7789 build (default)
pio run -t upload            # flash (add --upload-port COMx if needed)
pio run -e cyd_ili9341       # ILI9341 build
pio run -e cyd_ili9341 -t upload
pio run -e crowpanel7        # Elecrow CrowPanel 7.0 ESP32-S3 build
pio run -e crowpanel7 -t upload --upload-port COM6   # Crow was on COM6
pio run -e cyd_st7789 -t upload --upload-port COM7    # CYD was on COM7
```

The build uses the `huge_app.csv` partition table because NimBLE + Wi-Fi + TFT
needs more than the default 1.3 MB app partition.

## Controls

- **First boot**: tap the centre of the 3 calibration targets. The result is
  saved in NVS (namespace `rfscout`). Scanning already runs during calibration.
- **Tabs**: tap **BLE**, **Clients** or **Stations** at the top to change the
  list. The open tab is highlighted.
- **Scan ON/OFF**: the button in the status row belongs to the open tab. On the
  BLE tab it turns the BLE scan on or off. On the Clients or Stations tab it
  turns Wi-Fi capture on or off (both Wi-Fi lists share the same radio).
  Scanning one or both technologies works.
- **List**: tap a row to open **Locate**; the row shows its BLE, 802.11 client or
  802.11 station details. Use the up/down buttons on the right to page through
  devices. The list refreshes once every 5 seconds; the status line shows the
  count and the radio phase.
- **Pause**: stops both radios and keeps the table.
- **Log OFF/ON**: starts or stops the SD card log.
- **Clear**: empties both device tables.
- **Locate**: tap **< Back** to return. Tap **Beep OFF/ON** to toggle the
  proximity beeper. Walk slowly; the peak value shows where the signal was
  strongest. Details refresh once every second.

## Serial diagnostics (115200 baud)

Boot prints chip, flash, heap, calibration state, SD card state and own MAC.
While scanning it prints `NEW BLE ...` and `NEW WIFI ...` for each new device and
`RADIO: ...` for each phase change.

| Key | Action |
|---|---|
| `b` | Print the BLE device table |
| `w` | Print the 802.11 client table and the 802.11 station table |
| `t` | Switch to the next tab (BLE, Clients, Stations) |
| `p` | Pause / resume scanning |
| `c` | Clear both tables |
| `l` | Toggle SD logging on/off |
| `1` | Toggle BLE scan on/off |
| `2` | Toggle WiFi scan on/off |
| `i` | Print heap, table counts and radio state |
| `g` | Toggle GT911 touch report lines (Crow only) |
| `?` | Print the command list |

## SD log format

`/rfscout.csv` is appended (header written only for a new file):

```
ms,kind,mac,name,detail,rssi,avg,peak,frames,ch
```

Note: files written by older firmware used `WIFI` as the kind. New rows use
`CLIENT` and `STATION`.

- `ms`: device uptime in milliseconds at last sighting
- `kind`: `BLE`, `CLIENT` or `STATION`
- `name`: BLE name or probe request SSID (commas/quotes replaced with `;`)
- `detail`: manufacturer name for BLE; vendor hint for Wi-Fi
- `frames`: advertisement count (BLE) or captured frame count (Wi-Fi)
- `ch`: Wi-Fi channel (empty for BLE)

The ESP32 has no clock, so timestamps are uptime in milliseconds.

## Limits

- 2.4 GHz only. The ESP32 radio cannot see 5 GHz or 6 GHz Wi-Fi.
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
  moment, so a client seen once may take a few hops to reappear.

## Status

- Three environments compile:
  - `cyd_st7789`: flash 1,215,189 bytes (38.6% of the 3 MB app partition),
    static RAM 61,976 bytes (18.9%).
  - `cyd_ili9341`: not rebuilt after the identity table change.
  - `crowpanel7`: flash 1,198,049 bytes (38.1%), static RAM 59,728 bytes (18.2%).
- Checked on the CrowPanel 7.0 (Crow; ESP32-S3 rev v0.2, 4 MB flash, on COM6
  at the time of the check; the COM port can change):
  - Firmware boots, PSRAM 8189 KB seen, `TOUCH: GT911 addr=0x5D pca9557=1`,
    display framebuffer init without error, BLE scan and Wi-Fi capture
    alternate, BLE devices and Wi-Fi clients are found.
  - Touch is verified on the device: tabs, Scan ON/OFF, Clear, Log, Pause and
    Locate all respond to taps. Raw GT911 coordinates map directly to the
    320x240 UI space (no axis flip).
  - microSD card mounts (`SD: mounted, 29580 MB, SPI 4000 kHz`) and the Log
    button works with a card inserted.
  - Sound output is added: the NS4168 I2S amplifier on DOUT 17, BCLK 42,
    LRCLK 18 starts at boot (`SOUND: NS4168 I2S ready`) and the Locate Beep
    button is shown. No amplifier is connected on this board yet, so real
    sound output is not tested.
  - Serial `b` list shows brand names from the lookup tables (for example
    `Microsoft` and `LG`).
  - Not checked on this board: what the display shows (scaling, colours) by
    eye, and the Wi-Fi channel-lock while locating.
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
- Three tabs (BLE, Clients, Stations) and the per-tab Scan ON/OFF button:
  touch taps on the tab bar switched tabs (`TAB: Clients`, `TAB: Stations`),
  and a touch on the status-row button toggled the scan for the open tab
  (`SCAN: BLE off` / `SCAN: BLE on`). Serial key `t` also cycles tabs.
- Data check on hardware: clients list held probe-request and management
  devices, stations list held data-frame devices with AP BSSID, BLE list held
  BLE devices. A device that probed and sent data appeared in both Wi-Fi
  lists.
- AP names from beacons: the station table showed `ap 02:00:5E:10:20:30
  "HOME-NET"` for a station whose AP beacon was seen, and `?` for a
  station whose AP beacon was not seen yet. (Address and SSID are examples.)
- Not checked on hardware: the visual look of the tab bar, rows and Locate
  header with the AP name, the 5 s list refresh and 1 s locate refresh on
  screen, the beeper, the RGB LED and the Wi-Fi channel-lock while locating.
  Check these on the device.
