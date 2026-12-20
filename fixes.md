# Aether — Fixes & Polish Checklist

Actionable backlog from the codebase review, ordered by priority.

---

## Security & Correctness Bugs

- [x] **Replace MAC-derived default SoftAP password with a random secret**
  - **Where:** [`main/config.c`](main/config.c#L102-L106)
  - **Problem:** The factory default `softap_pass` (`aether-%02X%02X%02X%02X`) is derived from bytes 2–5 of `ESP_MAC_WIFI_SOFTAP`. Because the SoftAP MAC (BSSID) is broadcast in plaintext in every Wi-Fi beacon, anyone in range can compute the WPA2 password that gates both config changes and unauthenticated OTA firmware uploads.
  - **Fix:** Generate a random password on first boot using `esp_fill_random()`, persist it to NVS immediately, and log it once on serial during initial setup. Keep `softap_pass` omitted from `GET /api/config`.

- [x] **Migrate hand-rolled JSON parsing and formatting to `cJSON`**
  - **Where:** [`main/maintenance.c`](main/maintenance.c#L144-L222)
  - **Problem:**
    - `api_config_get()` interpolates `softap_ssid` and `alert_webhook` directly into `snprintf` without escaping `"` or `\`, which can emit malformed JSON.
    - `json_val()` uses `strstr(body, "\"key\"")`, which can match inside a string value rather than an object key (and ignores JSON escapes).
  - **Fix:** Use ESP-IDF's bundled `cJSON` library for both serializing `GET /api/config` and parsing `POST /api/config` (and any other config/allow JSON endpoints), or at minimum write proper JSON string escaping and key-boundary parsing.

- [x] **Synchronize live reads and writes to `s_cfg`**
  - **Where:** [`main/config.c`](main/config.c), [`main/maintenance.c`](main/maintenance.c#L237-L250)
  - **Problem:** `config_get()` returns a raw mutable pointer to the global `s_cfg`, which the HTTP task mutates in-place while radio, detector, and main-loop tasks read it concurrently. String fields (`softap_ssid`, `alert_webhook`) and multi-field updates can be torn mid-read.
  - **Fix:** Protect `s_cfg` with a mutex or switch to an atomic snapshot/copy API (e.g., `config_snapshot(aether_cfg_t *out)` for readers and `config_update(...)` / locked commit for writers).

---

## Build, CI & Licensing

- [x] **Pin `NoModem` vendor clone** *(CI / GitHub Actions removed at user request)*
  - **Where:** [`sentinel_s3/fetch_vendor.sh`](sentinel_s3/fetch_vendor.sh)
  - **Problem:** `fetch_vendor.sh` performed an unpinned `git clone --depth 1` of `NoModem`, risking silent upstream breakage.
  - **Fix:** Pinned `NoModem` to commit `c47d28d62d4e1b0a96826e987c8fd857d81acecb` in `fetch_vendor.sh`. All `.github/` CI workflows have been removed.

- [x] **Add a `LICENSE` file and clarify dual-node licensing**
  - **Where:** repo root, [`README.md`](README.md#L106-L110)
  - **Problem:** `README.md` notes that `sentinel_s3/` depends on AGPL-3.0 (`NoModem`) and GPL-3.0 (`esp-sdr`), but the repository has no `LICENSE` file stating the license for Aether itself or the boundary between the primary C6 firmware and the optional `sentinel_s3` companion firmware.
  - **Fix:** Add a top-level `LICENSE` file (and, if different, a `sentinel_s3/LICENSE` file) and link to it from `README.md`.

---

## Polish

- [x] **Tighten UART CRC validation in `sentinel_s3`**
  - **Where:** [`sentinel_s3/main/main.c`](sentinel_s3/main/main.c#L226-L234)
  - **Problem:** `handle_cmd_line()` verifies CRC-16/CCITT-FALSE only when `*` is present; frames without `*XXXX` are silently accepted.
  - **Fix:** Require a valid `*XXXX` CRC on UART1 frames from the C6 (or gate un-CRC'd commands behind a debug/Kconfig flag if needed for manual serial testing).

- [x] **Add a block/wiring diagram and Web UI screenshot to `README.md`** *(Mermaid architecture/wiring diagram added; Web UI screenshot still optional)*
  - **Where:** [`README.md`](README.md)
  - **Fix:** Include a concise architecture/UART wiring diagram (e.g., Mermaid or image) and a screenshot of the SoftAP Web UI so new readers can immediately understand the dual-MCU setup and interface.
