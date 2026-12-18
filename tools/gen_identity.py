"""Build src/identity_tables.h from the IEEE OUI registry and the Bluetooth SIG
company identifiers.

Usage:
  1. Download oui.csv from https://standards-oui.ieee.org/oui/oui.csv
  2. Download company_identifiers.yaml from
     https://bitbucket.org/bluetooth-SIG/public/raw/main/assigned_numbers/company_identifiers/company_identifiers.yaml
  3. Put both files in the same folder as this script.
  4. Run: python tools/gen_identity.py src/identity_tables.h

Only brands in the BRANDS list are kept, with short display names.
"""
import csv, re, sys, os

TMP = os.path.dirname(os.path.abspath(__file__))
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(TMP, '..', 'src', 'identity_tables.h')

# (regex on organization name, short display name)
BRANDS = [
    (r'sony interactive', 'PlayStation'),
    (r'\bapple\b', 'Apple'),
    (r'samsung', 'Samsung'),
    (r'\bgoogle\b|nest labs', 'Google'),
    (r'microsoft', 'Microsoft'),
    (r'\bintel\b', 'Intel'),
    (r'qualcomm', 'Qualcomm'),
    (r'broadcom', 'Broadcom'),
    (r'mediatek', 'MediaTek'),
    (r'realtek', 'Realtek'),
    (r'espressif', 'Espressif'),
    (r'raspberry pi', 'Raspberry Pi'),
    (r'\barduino\b', 'Arduino'),
    (r'nordic semiconductor', 'Nordic'),
    (r'texas instruments', 'TI'),
    (r'stmicroelectronics', 'ST'),
    (r'microchip', 'Microchip'),
    (r'\bnxp\b', 'NXP'),
    (r'silicon laborator', 'Silicon Labs'),
    (r'infineon', 'Infineon'),
    (r'\bmurata\b', 'Murata'),
    (r'u-blox', 'u-blox'),
    (r'quectel', 'Quectel'),
    (r'\btelit\b', 'Telit'),
    (r'sierra wireless', 'Sierra Wireless'),
    (r'simcom', 'SIMCom'),
    (r'fibocom', 'Fibocom'),
    (r'\bdell\b', 'Dell'),
    (r'hewlett.packard|\bhp inc\b', 'HP'),
    (r'lenovo', 'Lenovo'),
    (r'asustek|\basus\b', 'ASUS'),
    (r'\bacer\b', 'Acer'),
    (r'micro-star', 'MSI'),
    (r'gigabyte|giga-byte', 'Gigabyte'),
    (r'toshiba', 'Toshiba'),
    (r'\bsony\b', 'Sony'),
    (r'\blg electronics\b|\blg innotek\b', 'LG'),
    (r'motorola', 'Motorola'),
    (r'\bnokia\b', 'Nokia'),
    (r'\bhtc\b', 'HTC'),
    (r'huawei', 'Huawei'),
    (r'xiaomi', 'Xiaomi'),
    (r'oneplus', 'OnePlus'),
    (r'\boppo\b', 'Oppo'),
    (r'\bvivo\b', 'Vivo'),
    (r'\bzte\b', 'ZTE'),
    (r'\btcl\b', 'TCL'),
    (r'hisense', 'Hisense'),
    (r'panasonic', 'Panasonic'),
    (r'philips', 'Philips'),
    (r'\bsharp\b', 'Sharp'),
    (r'\bcanon\b', 'Canon'),
    (r'\bepson\b', 'Epson'),
    (r'brother industries', 'Brother'),
    (r'\bxerox\b', 'Xerox'),
    (r'logitech', 'Logitech'),
    (r'\brazer\b', 'Razer'),
    (r'\bcorsair\b', 'Corsair'),
    (r'tp-link', 'TP-Link'),
    (r'netgear', 'Netgear'),
    (r'd-link', 'D-Link'),
    (r'linksys', 'Linksys'),
    (r'belkin', 'Belkin'),
    (r'\bcisco\b', 'Cisco'),
    (r'ubiquiti', 'Ubiquiti'),
    (r'\baruba\b', 'Aruba'),
    (r'mikrotik', 'MikroTik'),
    (r'zyxel', 'Zyxel'),
    (r'juniper networks', 'Juniper'),
    (r'ruckus', 'Ruckus'),
    (r'amazon technologies', 'Amazon'),
    (r'\broku\b', 'Roku'),
    (r'\bsonos\b', 'Sonos'),
    (r'\bbose\b', 'Bose'),
    (r'harman international|harman consumer', 'Harman'),
    (r'\bjbl\b', 'JBL'),
    (r'nintendo', 'Nintendo'),
    (r'\bvalve\b', 'Valve'),
    (r'ring llc|ring inc', 'Ring'),
    (r'wyze', 'Wyze'),
    (r'tuya', 'Tuya'),
    (r'allterco', 'Shelly'),
    (r'itead', 'Sonoff'),
    (r'lumi united', 'Aqara'),
    (r'ecobee', 'Ecobee'),
    (r'honeywell', 'Honeywell'),
    (r'\barlo\b', 'Arlo'),
    (r'netatmo', 'Netatmo'),
    (r'withings', 'Withings'),
    (r'\bgarmin\b', 'Garmin'),
    (r'\bfitbit\b', 'Fitbit'),
    (r'polar electro', 'Polar'),
    (r'\bwahoo\b', 'Wahoo'),
    (r'tile,? inc', 'Tile'),
    (r'\banker\b|soundcore', 'Anker'),
    (r'\bdji\b|sz dji', 'DJI'),
    (r'gopro', 'GoPro'),
    (r'hikvision', 'Hikvision'),
    (r'dahua', 'Dahua'),
    (r'reolink', 'Reolink'),
    (r'axis communications', 'Axis'),
    (r'grandstream', 'Grandstream'),
    (r'polycom', 'Polycom'),
    (r'yealink', 'Yealink'),
    (r'\bvizio\b', 'Vizio'),
    (r'\bbosch\b', 'Bosch'),
    (r'\bsiemens\b', 'Siemens'),
    (r'schneider electric', 'Schneider'),
    (r'\babb\b', 'ABB'),
    (r'daikin', 'Daikin'),
    (r'fujitsu', 'Fujitsu'),
    (r'\bnec\b', 'NEC'),
    (r'konica minolta', 'Konica Minolta'),
    (r'kyocera', 'Kyocera'),
    (r'lexmark', 'Lexmark'),
    (r'zebra technologies', 'Zebra'),
    (r'\btesla\b', 'Tesla'),
    (r'\bjabra\b|gn audio', 'Jabra'),
    (r'sennheiser', 'Sennheiser'),
    (r'marshall group|zound industries', 'Marshall'),
    (r'skullcandy', 'Skullcandy'),
    (r'shokz|aftershokz', 'Shokz'),
    (r'\boura\b', 'Oura'),
    (r'\bwhoop\b', 'Whoop'),
    (r'dexcom', 'Dexcom'),
    (r'chipolo', 'Chipolo'),
    (r'nothing technology', 'Nothing'),
    (r'\bhonor\b', 'Honor'),
    (r'realme', 'Realme'),
    (r'\blifx\b', 'LIFX'),
    (r'nanoleaf', 'Nanoleaf'),
    (r'govee', 'Govee'),
    (r'\beero\b', 'eero'),
    (r'\bbmw\b', 'BMW'),
    (r'toyota', 'Toyota'),
    (r'ford motor', 'Ford'),
    (r'general motors', 'GM'),
    (r'hyundai', 'Hyundai'),
    (r'\bkia\b', 'Kia'),
    (r'volvo', 'Volvo'),
    (r'daimler|mercedes', 'Mercedes'),
    (r'volkswagen', 'VW'),
    (r'pioneer', 'Pioneer'),
    (r'kenwood', 'Kenwood'),
    (r'\bjvc\b', 'JVC'),
    (r'alpine electronics', 'Alpine'),
    (r'suunto', 'Suunto'),
    (r'coros', 'Coros'),
    (r'amazfit|zepp', 'Amazfit'),
    (r'simplisafe', 'SimpliSafe'),
    (r'august home', 'August'),
    (r'\byale\b', 'Yale'),
    (r'schlage', 'Schlage'),
    (r'kwikset', 'Kwikset'),
    (r'liftmaster|chamberlain', 'LiftMaster'),
    (r'rachio', 'Rachio'),
    (r'bluesound', 'Bluesound'),
    (r'denon|marantz', 'Denon'),
    (r'yamaha', 'Yamaha'),
    (r'onkyo', 'Onkyo'),
    (r'bowers', 'B&W'),
    (r'bang & olufsen|bang and olufsen', 'B&O'),
    (r'\bmeta platforms\b', 'Meta'),
    (r'twinkly', 'Twinkly'),
    (r'ledvance', 'Ledvance'),
    (r'osram', 'Osram'),
    (r'ikea', 'IKEA'),
    (r'lutron', 'Lutron'),
    (r'leviton', 'Leviton'),
    (r'legrand', 'Legrand'),
    (r'somfy', 'Somfy'),
]
BRANDS = [(re.compile(p, re.I), n) for p, n in BRANDS]

def brand_of(org):
    for rx, name in BRANDS:
        if rx.search(org):
            return name
    return None

def cstr(s):
    return s.replace('\\', '\\\\').replace('"', '\\"')

# ---- IEEE OUI (MA-L) ----
oui = {}
with open(os.path.join(TMP, 'oui.csv'), newline='', encoding='utf-8', errors='replace') as f:
    for row in csv.DictReader(f):
        if row.get('Registry') != 'MA-L':
            continue
        a = row['Assignment'].strip().upper()
        if len(a) != 6:
            continue
        name = brand_of(row['Organization Name'])
        if not name:
            continue
        oui[a] = name

# ---- Bluetooth SIG company identifiers ----
mfg = {}
cur_val = None
with open(os.path.join(TMP, 'bt_cid.yaml'), encoding='utf-8', errors='replace') as f:
    for line in f:
        m = re.match(r'\s*-\s*value:\s*(0x[0-9A-Fa-f]+)', line)
        if m:
            cur_val = int(m.group(1), 16)
            continue
        m = re.match(r"\s*name:\s*'(.*)'\s*$", line)
        if m and cur_val is not None:
            name = brand_of(m.group(1))
            if name and cur_val not in mfg:
                mfg[cur_val] = name
            cur_val = None

lines = []
lines.append('// Generated from the IEEE OUI registry (MA-L) and the Bluetooth SIG')
lines.append('// company identifiers. Only common consumer and network brands are kept,')
lines.append('// with short display names. Regenerate with tools/gen_identity.py.')
lines.append('#pragma once')
lines.append('#include <stdint.h>')
lines.append('')
lines.append('struct OuiEntry { uint8_t oui[3]; const char* name; };')
lines.append('static const OuiEntry ouiTable[] = {')
for a in sorted(oui):
    lines.append('  {{0x%s, 0x%s, 0x%s}, "%s"},' % (a[0:2], a[2:4], a[4:6], cstr(oui[a])))
lines.append('};')
lines.append('#define OUI_COUNT (int)(sizeof(ouiTable) / sizeof(ouiTable[0]))')
lines.append('')
lines.append('struct MfgEntry { uint16_t id; const char* name; };')
lines.append('static const MfgEntry mfgTable[] = {')
for v in sorted(mfg):
    lines.append('  {0x%04X, "%s"},' % (v, cstr(mfg[v])))
lines.append('};')
lines.append('#define MFG_COUNT (int)(sizeof(mfgTable) / sizeof(mfgTable[0]))')
lines.append('')

with open(OUT, 'w', encoding='utf-8', newline='\n') as f:
    f.write('\n'.join(lines))

print('OUI entries:', len(oui))
print('MFG entries:', len(mfg))
print('brands matched:', len(set(oui.values()) | set(mfg.values())))
