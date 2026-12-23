# Aether

Dual-MCU passive RF tricorder, airspace/RemoteID sensor, and receive-only SDR sentinel built on **ESP32-C6 SuperMini** + **Seeed Studio XIAO ESP32S3**.

Aether is designed sensor-first: it defaults to **Silent Sensor** posture (zero decoy TX) to passively observe Wi-Fi 6, BLE 5 (including Long-Range Coded PHY), IEEE 802.15.4 (Zigbee/Thread/Matter), drones/FPV VTX, Evil-Twin APs, follower trackers, and — when paired with the S3 SDR Sentinel — real cellular LTE downlink bands and raw-I/Q 2.4 GHz spectrum. Selective TX decoy postures remain available when explicitly enabled.

---

## Architecture

| Node | Chip | Role |
|---|---|---|
| **Primary Sensor & UI** | ESP32-C6 SuperMini (160 MHz, Wi-Fi 6 + BLE 5 + 802.15.4) | Passive sniffing (BLE uncoded + Coded PHY, Wi-Fi beacons/probes/probe-responses/NAN action frames, promiscuous 802.15.4 PAN RX + ED), follower detection, Evil-Twin AP detection, RemoteID/DroneID decoder, RF jam detection, posture-gated airtime arbiter, SoftAP Web UI (`http://192.168.4.1/`), OTA updates |
| **SDR Sentinel** (`sentinel_s3/`) | Seeed Studio XIAO ESP32S3 (240 MHz dual core, external antenna) | **Receive-only** LTE cell scanner (PSS/SSS/PBCH/MIB/SIB1 on selectable EU/NA/APAC FDD bands via vendored `NoModem`, zero TX symbols enforced by `no_tx.cmake`), NVS crystal calibration (`xtal_ppb`), and raw-I/Q 40 MS/s 128-pt Hann FFT 2.4 GHz spectrum analyzer + VTX/FHSS/OOB FPV detector |

```mermaid
flowchart LR
    subgraph C6["ESP32-C6 SuperMini (Primary Sensor & UI)"]
        SNIFF["Wi-Fi 6 / BLE 5 / 802.15.4"]
        CORE["Detection, LTE Guard, DroneID & Tech Census"]
        UI["SoftAP Web UI & OTA"]
    end
    subgraph S3["XIAO ESP32S3 (SDR Sentinel)"]
        LTE["Receive-only LTE Scanner (NoModem)"]
        SPEC["40 MS/s Raw-I/Q FFT Spectrum"]
    end
    S3 -- "D6/TX (GPIO43) -> RX (GPIO17)\n$HB/$CELL/$SPEC/$VTX*CRC" --> C6
    C6 -- "TX (GPIO16) -> D7/RX (GPIO44)\n$CMD,...*CRC" --> S3
```

### UART Wiring (`115200 8N1`)

| XIAO ESP32S3 | ESP32-C6 SuperMini |
|---|---|
| `D6` (TX / GPIO43) | `RX` (GPIO17) |
| `D7` (RX / GPIO44) | `TX` (GPIO16) |
| `GND` | `GND` |
| `5V` | `5V` *(power **only one** board via USB-C while tied!)* |

> **Safety:** Never plug USB-C into both boards simultaneously while the `5V` rail is jumpered together. Pull the `5V` jumper first if you want both plugged into USB at once.

---

## Key Capabilities

### Airspace & Drone Detection
- **BLE 5 RemoteID** (ASTM F3411, UUID `0xFFFA`, app code `0x0D`) over both uncoded and **Coded PHY (Long Range)**.
- **Wi-Fi Beacon & NAN Action RemoteID** (`FA:0B:BC`, `50:6F:9A` SDF) + **DJI DroneID** (`26:37:12`).
- **OpenDroneID Message Pack (`0xF`)**, Basic ID (`0x0`), Location/Vector (`0x1`), System (`0x4` operator fallback coords), and Operator ID (`0x5`).
- **Wideband FPV VTX & FHSS/RC** detection from S3 raw-I/Q FFT sweeps (2.4 GHz + `2375` / `2505` MHz spot checks).

### World-of-Tech Census & Security
- Passive device ecosystem classification across **Cameras/Surveillance** (Ring, Arlo, Wyze, Reolink, Hikvision, Dahua, Eufy, Blink, Flock, Axon, Axis, UniFi/Protect, Tapo, EZVIZ, GoPro, Insta360), **Smart Home/IoT** (Shelly, Tasmota, Sonoff, Matter, Hue, Aqara, SwitchBot, Govee, Meross, Kasa, WiZ, Ecobee), **Trackers** (AirTag/Find My, SmartTag, Tile, Eddystone/Google beacons), **Personal**, **Drones**, and **Wi-Fi APs**.
- **Evil-Twin AP detection** (open spoof matching a known encrypted SSID).
- **802.15.4 PAN discovery** via promiscuous RX ring buffer with 180 s aging.
- **Follower & Jam detection** with forensic event timeline, CSV export, and optional webhook / UART relay alerts.
- **Receive-only LTE / Stingray Guard** (`$CELL` and `$SCAN` telemetry): judges whole scans, so a change of the strongest tower is not movement. Flags strong new cells, TAC mismatches, and cells that survive two moves (four where few towers are heard), plus a zero-GPS macro-move hint when the towers usually heard here fall silent or others replace them. The S3 re-checks the carriers it knows every 3 minutes and sweeps the rest of the bands in short pieces in between, so it keeps measuring the 2.4 GHz air. While it knows none (first boot, another region or country) the first scan result takes one full sweep, about 14 minutes by an estimate not measured on hardware.

### Operating Postures
- **Silent Sensor** (default) — 0 decoy TX; full passive sensing across all radios + S3 SDR.
- **Reactive Cloak** — stays silent until a threat/anomaly triggers.
- **Cloak** — balanced anti-tracking crowd decoys with adaptive RF coexistence.
- **Full Crowd** — maximum decoy density (automatically backs off under jam detection).

---

## Build & Test

### Host Unit Tests (Pure-C Cores)
All pure-C detection, protocol, LTE guard, airtime arbiter, drone, and tech census modules compile on the host with `-Wall -Wextra -Werror -std=c11`:

```bash
./test/run_host_tests.sh
```

### ESP32-C6 Firmware (`espressif/idf:release-v5.4`)
```bash
docker run --rm -v "$PWD":/project -w /project espressif/idf:release-v5.4 \
  bash -lc 'idf.py set-target esp32c6 && idf.py build'
```

A local `sdkconfig` keeps the settings it was made with: one from before the web page moved into the app image needs `idf.py set-target esp32c6` once.

Flash:
```bash
python3 -m esptool --chip esp32c6 -p /dev/cu.usbmodem2101 -b 460800 \
  --before default-reset --after hard-reset write-flash \
  --flash-mode dio --flash-size 4MB --flash-freq 80m \
  0x0 build/bootloader/bootloader.bin \
  0x8000 build/partition_table/partition-table.bin \
  0xf000 build/ota_data_initial.bin \
  0x20000 build/aether.bin
```

### XIAO ESP32S3 SDR Sentinel (`espressif/idf:v6.1.1`)
Fetch the vendored receive-only LTE dependency first:
```bash
./sentinel_s3/fetch_vendor.sh
docker run --rm -v "$PWD":/repo -w /repo/sentinel_s3 espressif/idf:v6.1.1 \
  bash -lc 'idf.py -B build set-target esp32s3 && idf.py -B build build'
```

Flash:
```bash
python3 -m esptool --chip esp32s3 -p /dev/cu.usbmodem2101 -b 460800 \
  --before default-reset --after hard-reset write-flash \
  --flash-mode dio --flash-size 4MB --flash-freq 80m \
  0x0 sentinel_s3/build/bootloader/bootloader.bin \
  0x8000 sentinel_s3/build/partition_table/partition-table.bin \
  0x10000 sentinel_s3/build/sentinel_s3.bin
```

---

## Wire Protocol (`main/sentinel_proto.{h,c}`)
Shared single source of truth between C6 and S3, framed as `$<PAYLOAD>*<XXXX>\n` with CRC-16/CCITT-FALSE:
- **S3 → C6:** `HB`, `CELL`, `SCAN`, `SPEC`, `CFO`, `VTX`
- **C6 → S3:** `CMD,SCAN_LTE`, `CMD,SCAN_SPEC`, `CMD,SAFE`, `CMD,ALERT,<msg>`

---

## Acknowledgments
The optional `sentinel_s3/` companion firmware uses:
- [`jonathanmuller/NoModem`](https://github.com/jonathanmuller/NoModem) (AGPL-3.0) — receive-only LTE cell scanner (`esp_sdr`, `lte_phy`, `board_xtal`, `no_tx.cmake`).
- [`ESPARGOS/esp-sdr`](https://github.com/ESPARGOS/esp-sdr) (GPL-3.0) — raw baseband I/Q capture path on ESP32-S3.

Aether keeps cellular scanning strictly **receive-only** (no LTE transmit code is linked into `sentinel_s3`).

## License
- Aether's primary ESP32-C6 firmware, shared pure-C modules, tests, and Web UI are licensed under the [MIT License](LICENSE).
- Optional builds of the `sentinel_s3/` companion firmware link against `NoModem` (AGPL-3.0) and `esp-sdr` (GPL-3.0), so distributed `sentinel_s3` binaries are subject to those copyleft licenses.
