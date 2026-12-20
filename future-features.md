# Aether — Future Features & Roadmap Analysis

A deep, architecture-grounded analysis of high-leverage capabilities to build next on Aether's dual-MCU RF sensor & SDR sentinel platform.

---

## 1. Executive Overview & Untapped Headroom

Aether already has an unusually clean foundation:
- **Dual-MCU split:** An **ESP32-C6** primary node handles tri-radio passive sniffing (Wi-Fi 6, BLE 5 Coded PHY, IEEE 802.15.4), follower/tracker/Evil-Twin/RemoteID/jam detection, posture-gated airtime arbitration, SoftAP Web UI, and OTA. A **Seeed Studio XIAO ESP32-S3** SDR Sentinel handles receive-only LTE cell scanning (`NoModem`, zero TX enforced by `no_tx.cmake`) and 40 MS/s raw-I/Q 128-pt Hann FFT 2.4 GHz sweeps over a shared CRC-16 UART link (`sentinel_proto.{h,c}`).
- **Testable pure-C cores:** 17 host-tested pure-C modules (`-Wall -Wextra -Werror -std=c11`) decouple detection, protocol parsing, and arbitration logic from FreeRTOS and ESP-IDF.
- **Multi-chip readiness:** `main/hw_caps.h` centralizes compile-time and runtime capability gating across `esp32`, `esp32s3`, `esp32c3`, `esp32c6`, and `esp32c5`.
- **Swarm transport:** Authenticated, anti-replay ESP-NOW framing (`SPL4`, truncated HMAC-SHA256 + `(boot_id, seq)`) is already live in `main/swarm.h`.

Because of that groundwork, several high-value features are **half-wired already**:
- `SENT_MSG_CFO`, `sentinel_uart.c`, `detector_report_cfo()`, and `dc_ingest_cfo()` exist on the C6—only the S3 emitter is missing.
- `AETHER_HAS_WIFI_5G` is already defined for `esp32c5` in `main/hw_caps.h`.
- `drone_detect.h` already models `lat_e7`, `lon_e7`, `alt_m`, and 5.8 GHz VTX hits.
- `CMD,ALERT,<msg>` and `CMD,SAFE` already cross the UART from C6 to S3, but S3 currently only logs them.
- `lte_guard.c` already tracks serving-cell handovers for zero-GPS macro-movement hints.

---

## 2. Tier 1 — High-Impact Features Built on Existing Hooks

### 2.1 Complete PHY Carrier Frequency Offset (CFO) RF Fingerprinting — `[x] Implemented`
- **Impact:** Very High | **Effort:** Medium–High
- **Existing hooks:**
  - `SENT_MSG_CFO` in [`main/sentinel_proto.h`](main/sentinel_proto.h#L29-L72)
  - `detector_report_cfo()` in [`main/detector.h`](main/detector.h#L32)
  - `dc_ingest_cfo()` and `dc_dev_t.cfo_hz` in [`main/detect_core.h`](main/detect_core.h#L45-L46) and [`main/detect_core.c`](main/detect_core.c#L367-L385)
  - RX dispatch in [`main/sentinel_uart.c`](main/sentinel_uart.c#L176-L206)
- **Why it matters:** Modern phones and commercial trackers randomize their MAC addresses aggressively, limiting pure MAC-based follower detection. Every radio's crystal oscillator produces a distinct, slowly drifting Carrier Frequency Offset (CFO) that survives MAC rotation.
- **Approach:** Implement a BLE/Wi-Fi preamble CFO estimator on `sentinel_s3` using `esp_sdr` raw I/Q captures corrected by the already-calibrated `s_xtal_ppb` value in [`sentinel_s3/main/main.c`](sentinel_s3/main/main.c#L65-L212). Emit `$CFO,<radio>,<mac>,<cfo_hz>,<rssi>,<ch>*XXXX` frames to feed the C6's existing `dc_ingest_cfo()` correlator.

### 2.2 Live Spectrum Waterfall & Real-Time UI Streaming (WebSockets / SSE) — `[x] Implemented`
- **Impact:** High | **Effort:** Medium
- **Existing hooks:** `$SPEC` frames in [`main/sentinel_proto.h`](main/sentinel_proto.h#L55-L63), HTTP server in [`main/maintenance.c`](main/maintenance.c), frontend in [`webui/index.html`](webui/index.html) and `webui/app.js`.
- **Why it matters:** Polling REST endpoints wastes airtime on a single-radio SoftAP and makes fast-changing RF events (FHSS RC links, analog FPV bursts, intermittent jamming) hard to see.
- **Approach:** Add a lightweight Server-Sent Events (SSE) or WebSocket endpoint in `maintenance.c` to push:
  - Rolling 2.4 GHz waterfall spectrogram rows directly from `$SPEC` bursts
  - High-rate RSSI/direction-finding meter updates for locating a selected tracker or drone
  - Instant push toasts for Evil-Twin, follower, jam, drone, and LTE cell anomaly events

### 2.3 Browser-Assisted Clock Sync, Offline Drone/Cell Mapping & Tactical Exports — `[x] Implemented`
- **Impact:** High | **Effort:** Medium
- **Existing hooks:**
  - `evlog_entry_t` (`boot`, `uptime_min`) in [`main/event_log.h`](main/event_log.h#L25-L37)
  - `drone_rec_t` (`lat_e7`, `lon_e7`, `alt_m`) in [`main/drone_detect.h`](main/drone_detect.h#L31-L43)
  - LTE cell records in [`main/lte_guard.c`](main/lte_guard.c)
- **Why it matters:** Aether has no onboard RTC or GPS, so forensic events are currently stamped only as `(boot, uptime_min)` and decoded ASTM F3411 drone coordinates have nowhere to render spatially.
- **Approach:**
  - When a phone/laptop connects to the SoftAP, send browser `Date.now()` to establish an epoch offset for accurate wall-clock timestamps in logs and exports.
  - Optionally ingest browser Geolocation API coordinates to anchor detections on an offline HTML5 `<canvas>` radar/map plotting drone positions, operator fallback coordinates, and serving LTE cells.
  - Add one-click exports in **KML**, **GeoJSON**, **WiGLE CSV**, and **TAK CoT XML** for post-mission analysis or situational-awareness tools.

### 2.4 Persistent LTE Baseline & Regional Band Profiles — `[x] Implemented`
- **Impact:** High | **Effort:** Low–Medium
- **Existing hooks:**
  - Hardcoded `s_eu_lte_ranges` in [`sentinel_s3/main/main.c`](sentinel_s3/main/main.c#L51-L56)
  - `lte_begin_safe()` and handover tracking in [`main/lte_guard.c`](main/lte_guard.c#L16-L160)
  - `CMD,SAFE` handler in [`sentinel_s3/main/main.c`](sentinel_s3/main/main.c#L240-L241)
- **Why it matters:** Hardcoding EU bands (`B3`/`B1`/`B7`) limits portability outside Europe, and losing learned cell baselines on reboot causes false positives until a new safe window completes.
- **Approach:**
  - Store selectable regional band plans (EU, NA, APAC, custom kHz ranges) in NVS and push them from C6 to S3 over `$CMD`.
  - Persist known baseline cells (PLMN/TAC/CellID/band/baseline signal) in NVS with aging/reset controls.
  - Feed `lte_guard` serving-cell handovers into `detect_core` as a zero-GPS macro-move scene trigger so follower scoring stays sharp during transit without relying solely on Wi-Fi/BLE Jaccard churn.

---

## 3. Tier 2 — Hardware & RF Spectrum Expansion

### 3.1 ESP32-C5 5 GHz Primary Node
- **Impact:** High | **Effort:** Medium
- **Existing hooks:** `AETHER_HAS_WIFI_5G` in [`main/hw_caps.h`](main/hw_caps.h#L19-L25) and CI matrix target `esp32c5` in [`.github/workflows/ci.yml`](.github/workflows/ci.yml#L23).
- **Capabilities unlocked:**
  - 5 GHz Wi-Fi beacon/NAN RemoteID monitoring
  - 5 GHz Evil-Twin, downgrade, and deauth/disassoc flood detection
  - Dual-band 2.4 / 5 GHz jam detection and channel planning

### 3.2 5.8 GHz FPV VTX Scanner (RX5808 over SPI)
- **Impact:** High | **Effort:** Low–Medium
- **Existing hooks:** `drone_ingest_vtx()` and 5.8 GHz comment in [`main/drone_detect.h`](main/drone_detect.h#L7-L65).
- **Capabilities unlocked:** Most modern analog and many digital FPV drones transmit video in 5.8 GHz (`5645–5945 MHz`), which neither the C6 nor the S3 SDR can tune directly. Adding an inexpensive SPI-modded **RX5808** module on `sentinel_s3` enables fast RSSI sweeps across standard Raceband/Fatshark/Band-A–E channels and feeds real 5.8 GHz VTX alerts directly into `drone_ingest_vtx()`.

### 3.3 Sub-GHz (433 / 868 / 915 MHz) Expansion (CC1101 / SX1262)
- **Impact:** Medium–High | **Effort:** High
- **Capabilities unlocked:**
  - **ELRS / Crossfire** drone RC link detection (868/915 MHz)
  - **RollJam / keyfob replay** burst detection (433/868 MHz)
  - **TPMS (Tire Pressure Monitoring System)** vehicle-ID follower detection
  - Industrial ISM band jamming detection

### 3.4 True Out-of-Band Alert Relay on `sentinel_s3`
- **Impact:** High | **Effort:** Medium
- **Existing hooks:** `remote_alert.c` fallback to `sentinel_relay_alert()` ([`main/remote_alert.c`](main/remote_alert.c#L59-L61)) and `CMD,ALERT,<msg>` in [`sentinel_s3/main/main.c`](sentinel_s3/main/main.c#L242-L244) (currently `ESP_LOGW`-only).
- **Capabilities unlocked:** When Wi-Fi STA has no upstream internet—or is actively jammed—webhook alerts fail. Turning `CMD,ALERT` into a real out-of-band relay via **LoRa / Meshtastic (SX1262)** or a **BLE GATT notification** to a paired phone makes alerting resilient under hostile RF conditions.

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
- **Existing hooks:** 32-entry NVS ring buffer in [`main/event_log.h`](main/event_log.h#L9) and `ui` partition in [`partitions.csv`](partitions.csv#L8).
- **Enhancements:**
  - Mirror structured events as **JSONL** files on LittleFS (or an optional **microSD** slot on the XIAO S3/carrier board) with automatic rotation.
  - Capture rolling **PCAPng** evidence snippets (management frames with radiotap RSSI/channel headers) triggered automatically on RemoteID, Evil-Twin, or deauth alerts for later inspection in Wireshark.

---

## 5. Tier 4 — Pocket Ergonomics, Companion UX & Field Ops

- **Eyes-Free Hardware UX:** Small I2C OLED/e-ink display for posture, threat count, battery, and Sentinel link health; distinct piezo/haptic pulse patterns for follower vs. jam vs. drone alerts; battery fuel-gauge telemetry.
- **BLE GATT Companion Protocol — `[x] Implemented`:** Minimal NimBLE GATT service (`main/ble_companion.{h,c}`) for silent phone status reads and posture switching (`0..3`) without enabling the Wi-Fi SoftAP.
- **Low-Power Unattended Sentry Mode — `[x] Implemented`:** Idle `WIFI_PS_MAX_MODEM` + 250 ms polling when `sentry_mode` is enabled with no active alerts or Web UI.

---

## 6. Suggested Phased Roadmap

| Phase | Features | Primary Files / Hardware | Complexity | Why Now |
|---|---|---|---|---|
| **Phase 1 — Quick Wins & Existing Hooks** | Browser clock sync + KML/GeoJSON/CSV export; Persistent LTE baselines & regional band plans; SSE/WebSocket live `$SPEC` waterfall | `main/maintenance.c`, `main/lte_guard.c`, `sentinel_s3/main/main.c`, `webui/*` | Low–Medium | Uses data already decoded on-device with zero new hardware. |
| **Phase 2 — Deeper RF Intelligence** | S3 CFO emitter → C6 correlator; Advanced Wi-Fi attacks (downgrade/Karma/targeted deauth); FMDN/DULT tracker expansion; Rolling JSONL/PCAPng evidence | `sentinel_s3/`, `main/detect_core.c`, `main/tech_sensor.c`, `main/tracker_id.c`, `main/event_log.h` | Medium–High | Directly defeats MAC randomization and deepens forensic value. |
| **Phase 3 — Spectrum & Mesh Expansion** | 5.8 GHz RX5808 VTX scanner; Out-of-band LoRa/BLE alert relay on `CMD,ALERT`; Swarm v2 (`SPL5`); ESP32-C5 5 GHz node; Sub-GHz CC1101/SX1262; Low-power sentry mode | `main/swarm.h`, `main/hw_caps.h`, `sentinel_s3/` + add-on RF modules | Medium–High | Turns Aether into a full-spectrum, multi-node field platform. |
