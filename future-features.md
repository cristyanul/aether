# Aether — Future Features & Roadmap Analysis

A deep, architecture-grounded analysis of high-leverage capabilities to build next on Aether's dual-MCU RF sensor & SDR sentinel platform.

---

## 1. Executive Overview & Untapped Headroom

Aether already has an unusually clean foundation:
- **Dual-MCU split:** An **ESP32-C6** primary node handles tri-radio passive sniffing (Wi-Fi 6, BLE 5 Coded PHY, IEEE 802.15.4), follower/tracker/Evil-Twin/RemoteID/jam detection, posture-gated airtime arbitration, SoftAP Web UI, and OTA. A **Seeed Studio XIAO ESP32-S3** SDR Sentinel handles LTE cell scanning (`NoModem`, LTE is receive-only) and 40 MS/s raw-I/Q 128-pt Hann FFT 2.4 GHz sweeps over a shared CRC-16 UART link (`sentinel_proto.{h,c}`). On 2.4 GHz the S3 can transmit when the posture and the switch allow it; `sentinel_s3/ism_tx_only.cmake` checks that no LTE transmit code is linked.
- **Testable pure-C cores:** host-tested pure-C modules (`-Wall -Wextra -Werror -std=c11`) decouple detection, protocol parsing, and arbitration logic from FreeRTOS and ESP-IDF.
- **Multi-chip readiness:** `main/hw_caps.h` centralizes compile-time and runtime capability gating across `esp32`, `esp32s3`, `esp32c3`, `esp32c6`, and `esp32c5`.
- **Swarm transport:** Authenticated, anti-replay ESP-NOW framing (`SPL5`, truncated HMAC-SHA256 + `(boot_id, seq)`) is already live in `main/swarm.h`.

Some groundwork for further features exists:
- `AETHER_HAS_WIFI_5G` is already defined for `esp32c5` in `main/hw_caps.h`. That chip is not built or checked.
- `drone_detect.h` already models `lat_e7`, `lon_e7`, `alt_m`, and 5.8 GHz VTX hits.

This is a roadmap. Entries marked `[x] Implemented` keep their original plan text, so not every detail in them was built, and nothing was run on hardware. What the firmware does is described in the [README](README.md) and [docs/limits.md](docs/limits.md).

---

## 2. Tier 1 — High-Impact Features Built on Existing Hooks

### 2.1 Complete PHY Carrier Frequency Offset (CFO) RF Fingerprinting — `[x] Implemented`
- **Impact:** Very High | **Effort:** Medium–High
- **Existing hooks:**
  - `SENT_MSG_CFO` in [`main/sentinel_proto.h`](main/sentinel_proto.h)
  - `detector_report_cfo()` in [`main/detector.h`](main/detector.h)
  - `dc_ingest_cfo()` and `dc_dev_t.cfo_hz` in [`main/detect_core.h`](main/detect_core.h) and [`main/detect_core.c`](main/detect_core.c)
  - RX dispatch in [`main/sentinel_uart.c`](main/sentinel_uart.c)
- **Why it matters:** Modern phones and commercial trackers randomize their MAC addresses aggressively, limiting pure MAC-based follower detection. Every radio's crystal oscillator produces a distinct, slowly drifting Carrier Frequency Offset (CFO) that survives MAC rotation.
- **Approach:** Implement a BLE/Wi-Fi preamble CFO estimator on `sentinel_s3` using `esp_sdr` raw I/Q captures corrected by the already-calibrated `s_xtal_ppb` value in [`sentinel_s3/main/main.c`](sentinel_s3/main/main.c). Emit `$CFO,<radio>,<mac>,<cfo_hz>,<rssi>,<ch>*XXXX` frames to feed the C6's existing `dc_ingest_cfo()` correlator.

### 2.2 Live Spectrum Waterfall & Real-Time UI Streaming (WebSockets / SSE) — `[x] Implemented`
- **Impact:** High | **Effort:** Medium
- **Existing hooks:** `$SPEC` frames in [`main/sentinel_proto.h`](main/sentinel_proto.h), HTTP server in [`main/maintenance.c`](main/maintenance.c), frontend in [`webui/index.html`](webui/index.html) and `webui/app.js`.
- **Why it matters:** Polling REST endpoints wastes airtime on a single-radio SoftAP and makes fast-changing RF events (FHSS RC links, analog FPV bursts, intermittent jamming) hard to see.
- **Approach:** Add a lightweight Server-Sent Events (SSE) or WebSocket endpoint in `maintenance.c` to push:
  - Rolling 2.4 GHz waterfall spectrogram rows directly from `$SPEC` bursts
  - High-rate RSSI/direction-finding meter updates for locating a selected tracker or drone
  - Instant push toasts for Evil-Twin, follower, jam, drone, and LTE cell anomaly events

### 2.3 Browser-Assisted Clock Sync, Offline Drone/Cell Mapping & Tactical Exports — `[x] Implemented`
- **Impact:** High | **Effort:** Medium
- **Existing hooks:**
  - `evlog_entry_t` (`boot`, `uptime_min`) in [`main/event_log.h`](main/event_log.h)
  - `drone_rec_t` (`lat_e7`, `lon_e7`, `alt_m`) in [`main/drone_detect.h`](main/drone_detect.h)
  - LTE cell records in [`main/lte_guard.c`](main/lte_guard.c)
- **Why it matters:** Aether has no onboard RTC or GPS, so forensic events are currently stamped only as `(boot, uptime_min)` and decoded ASTM F3411 drone coordinates have nowhere to render spatially.
- **Approach:**
  - When a phone/laptop connects to the SoftAP, send browser `Date.now()` to establish an epoch offset for accurate wall-clock timestamps in logs and exports.
  - Optionally ingest browser Geolocation API coordinates to anchor detections on an offline HTML5 `<canvas>` radar/map plotting drone positions, operator fallback coordinates, and serving LTE cells.
  - Add one-click exports in **KML**, **GeoJSON**, **WiGLE CSV**, and **TAK CoT XML** for post-mission analysis or situational-awareness tools.

### 2.4 Persistent LTE Baseline & Regional Band Profiles — `[x] Implemented`
- **Impact:** High | **Effort:** Low–Medium
- **Existing hooks:**
  - Hardcoded `s_eu_lte_ranges` in [`sentinel_s3/main/main.c`](sentinel_s3/main/main.c)
  - `lte_begin_safe()` and handover tracking in [`main/lte_guard.c`](main/lte_guard.c)
  - `CMD,SAFE` handler in [`sentinel_s3/main/main.c`](sentinel_s3/main/main.c)
- **Why it matters:** Hardcoding EU bands (`B3`/`B1`/`B7`) limits portability outside Europe, and losing learned cell baselines on reboot causes false positives until a new safe window completes.
- **Approach:**
  - Store selectable regional band plans (EU, NA, APAC, custom kHz ranges) in NVS and push them from C6 to S3 over `$CMD`.
  - Persist known baseline cells (PLMN/TAC/CellID/band/baseline signal) in NVS with aging/reset controls.
  - Feed `lte_guard` serving-cell handovers into `detect_core` as a zero-GPS macro-move scene trigger so follower scoring stays sharp during transit without relying solely on Wi-Fi/BLE Jaccard churn.

---

## 3. Tier 2 — Hardware & RF Spectrum Expansion

### 3.1 ESP32-C5 5 GHz Primary Node
- **Impact:** High | **Effort:** Medium
- **Existing hooks:** `AETHER_HAS_WIFI_5G` in [`main/hw_caps.h`](main/hw_caps.h).
- **Capabilities unlocked:**
  - 5 GHz Wi-Fi beacon/NAN RemoteID monitoring
  - 5 GHz Evil-Twin, downgrade, and deauth/disassoc flood detection
  - Dual-band 2.4 / 5 GHz jam detection and channel planning

### 3.2 5.8 GHz FPV VTX Scanner (RX5808 over SPI)
- **Impact:** High | **Effort:** Low–Medium
- **Existing hooks:** `drone_ingest_vtx()` and 5.8 GHz comment in [`main/drone_detect.h`](main/drone_detect.h).
- **Capabilities unlocked:** Most modern analog and many digital FPV drones transmit video in 5.8 GHz (`5645–5945 MHz`), which neither the C6 nor the S3 SDR can tune directly. Adding an inexpensive SPI-modded **RX5808** module on `sentinel_s3` enables fast RSSI sweeps across standard Raceband/Fatshark/Band-A–E channels and feeds real 5.8 GHz VTX alerts directly into `drone_ingest_vtx()`.

### 3.3 Sub-GHz (433 / 868 / 915 MHz) Expansion (CC1101 / SX1262)
- **Impact:** Medium–High | **Effort:** High
- **Capabilities unlocked:**
  - **ELRS / Crossfire** drone RC link detection (868/915 MHz)
  - **RollJam / keyfob replay** burst detection (433/868 MHz)
  - **TPMS (Tire Pressure Monitoring System)** vehicle-ID follower detection
  - Industrial ISM band jamming detection

### 3.4 Out-of-Band Alert Relay
- **Impact:** High | **Effort:** Medium
- **Existing hooks:** alerts go out over a home Wi-Fi or phone hotspot (`main/remote_alert.c`) and to a paired phone over Bluetooth (`main/ble_companion.c`). The old UART relay through the S3 had no receiver and was removed.
- **Capabilities unlocked:** Both paths are on 2.4 GHz, so a jammer can stop both. A **LoRa / Meshtastic (SX1262)** module would be a path on another band.

---

## 4. Tier 3 — Smarter Detection, Forensics & Swarm Mesh

### 4.1 Advanced Wi-Fi Attack Detection — `[x] Implemented`
- **Impact:** High | **Effort:** Medium
- **Existing hooks:** `sniff_wifi.c` (`rx_cb` mgmt frame inspection) and `tech_sensor.c` (Evil-Twin AP table).
- **Enhancements:**
  - **Security downgrade spoofs:** Flag WPA2/WPA3-Enterprise or WPA3-SAE APs suddenly shadowed by WPA2-PSK or TKIP twins (not just open-vs-encrypted).
  - **Karma / Mana probe-response traps:** Track APs that respond to multiple unrelated directed probe SSIDs from a single BSSID.
  - **Targeted deauth & PMKID/handshake harvesting:** Distinguish broadcast deauth floods from targeted client kickoffs and rapid EAPOL/reassoc churn.

### 4.2 Expanded Tracker & IoT Fingerprinting — `[x] Implemented`
- **Impact:** Medium–High | **Effort:** Low–Medium
- **Existing hooks:** `tracker_id.{h,c}` and `tech_sensor.{h,c}`.
- **Enhancements:**
  - **Google Find My Device Network (FMDN):** Decode `0xFEAA` Eddystone/FMDN advertisements and separated-mode flags.
  - **Expanded DULT roster:** Add heuristics for Chipolo, Pebblebee, Moto Tag, and newer Find My / SmartTag variants.
  - **Matter-over-Thread visibility:** Surface commissioning beacons and Thread network topology metadata from 802.15.4 RX frames alongside PAN counts.

### 4.3 Swarm Mesh v2 (`SPL5`) — `[x] Implemented`
- **Impact:** Medium–High | **Effort:** Medium–High
- **Existing hooks:** `main/swarm.h` (`SWARM_PROTO_MAGIC`, `SWARM_MSG_WIFI_PROBE`, `SWARM_MSG_THREAT`, `swarm_node_count()`, `swarm_my_slot()`).
- **Enhancements:**
  - Share **drone tracks**, **jam episodes**, and **LTE cell anomalies** across fleet nodes so all units share a unified threat picture.
  - Exchange **time-bucketed RSSI observations** per target to enable coarse multi-node bearing/trilateration when 3+ Aethers are deployed.
  - Improve peer-slot convergence so divide-and-conquer channel coverage stays balanced as nodes join/leave.

### 4.4 Deep Forensic Storage & PCAPng Capture — `[x] Implemented`
- **Impact:** Medium–High | **Effort:** Medium
- **Existing hooks:** 32-entry NVS ring buffer in [`main/event_log.h`](main/event_log.h) and `ui` partition in [`partitions.csv`](partitions.csv).
- **Enhancements:**
  - Mirror structured events as **JSONL** files on LittleFS (or an optional **microSD** slot on the XIAO S3/carrier board) with automatic rotation.
  - Capture rolling **PCAPng** evidence snippets (management frames with radiotap RSSI/channel headers) triggered automatically on RemoteID, Evil-Twin, or deauth alerts for later inspection in Wireshark.

---

## 5. Tier 4 — Pocket Ergonomics, Companion UX & Field Ops

- **Eyes-Free Hardware UX:** Small I2C OLED/e-ink display for posture, threat count, battery, and Sentinel link health; distinct piezo/haptic pulse patterns for follower vs. jam vs. drone alerts; battery fuel-gauge telemetry.
- **BLE GATT Companion Protocol — `[x] Implemented`:** NimBLE GATT service (`main/ble_companion.{h,c}`) for phone status reads, alert notifications and posture switching (`0..3`) without enabling the Wi-Fi SoftAP. Off by default. It transmits while on. Its pairing security has had no independent review.
- **Low-Power Unattended Sentry Mode — `[x] Implemented`:** Idle `WIFI_PS_MAX_MODEM` + 250 ms polling when `sentry_mode` is enabled with no active alerts or Web UI.

---

## 5a. Ideas taken from SquachWatch — `[x] Implemented`

Written anew: that project is GPL-3, and none of its code or tables is used here.

- Movement judged by the Wi-Fi access points around (`main/place_core.{h,c}`)
- Alerts that say how sure they are and why (`main/detect_core.c`, `main/alert_core.c`)
- Recording devices by maker, in three grades (`main/recorder_id.{h,c}`, `tools/check_ids.py`)
- "Find it" by the status light (`main/find_core.{h,c}`, `main/finder.{h,c}`)
- "Make it ring" for tags away from their owner (`main/ring_core.{h,c}`, `main/ring_tag.{h,c}`)

---

## 6. Suggested Phased Roadmap

| Phase | Features | Primary Files / Hardware | Complexity | Why Now |
|---|---|---|---|---|
| **Phase 1 — Quick Wins & Existing Hooks** | Browser clock sync + KML/GeoJSON/CSV export; Persistent LTE baselines & regional band plans; SSE/WebSocket live `$SPEC` waterfall | `main/maintenance.c`, `main/lte_guard.c`, `sentinel_s3/main/main.c`, `webui/*` | Low–Medium | Uses data already decoded on-device with zero new hardware. |
| **Phase 2 — Deeper RF Intelligence** | S3 CFO emitter → C6 correlator; Advanced Wi-Fi attacks (downgrade/Karma/targeted deauth); FMDN/DULT tracker expansion; Rolling JSONL/PCAPng evidence | `sentinel_s3/`, `main/detect_core.c`, `main/tech_sensor.c`, `main/tracker_id.c`, `main/event_log.h` | Medium–High | Directly defeats MAC randomization and deepens forensic value. |
| **Phase 3 — Spectrum & Mesh Expansion** | 5.8 GHz RX5808 VTX scanner; Out-of-band LoRa alert relay; Swarm v2 (`SPL5`); ESP32-C5 5 GHz node; Sub-GHz CC1101/SX1262; Low-power sentry mode | `main/swarm.h`, `main/hw_caps.h`, `sentinel_s3/` + add-on RF modules | Medium–High | Turns Aether into a full-spectrum, multi-node field platform. |
