// Pure structure-based RF fingerprints for re-linking MAC-rotating devices. No
// FreeRTOS/esp_* — host-tested (see test/fingerprint_test.c). Called by the Wi-Fi
// and BLE sniffers to populate dc_sighting.fp.
#include "fingerprint.h"

#define FNV_OFF   2166136261u
#define FNV_PRIME 16777619u

static inline uint32_t fold(uint32_t h, uint8_t b) { h ^= b; h *= FNV_PRIME; return h; }
static inline uint16_t finish(uint32_t h) { return (uint16_t)(h ^ (h >> 16)); }

// IEs whose payload carries stable, device-characteristic capability bits.
static int wifi_ie_payload_stable(uint8_t id)
{
    switch (id) {
        case 0x01: // Supported Rates
        case 0x32: // Extended Supported Rates
        case 0x2d: // HT Capabilities
        case 0xbf: // VHT Capabilities
        case 0x7f: // Extended Capabilities
            return 1;
        default:
            return 0;
    }
}

uint16_t fp_wifi_probe(const uint8_t *ies, int ies_len)
{
    if (!ies || ies_len < 2) return 0;
    uint32_t h = FNV_OFF;
    int i = 0;
    while (i + 2 <= ies_len) {
        uint8_t id  = ies[i];
        uint8_t len = ies[i + 1];
        int payload = i + 2;
        if (payload + len > ies_len) break;        // truncated/malformed — stop safely
        h = fold(h, id);                            // the IE-ID sequence is itself a fingerprint
        if (wifi_ie_payload_stable(id)) {
            for (int k = 0; k < len; k++) h = fold(h, ies[payload + k]);
        } else if (id == 0xdd && len >= 4) {
            // Vendor-specific: OUI + first subtype byte identify the vendor IE
            // (WPS/P2P/etc.) without the volatile remainder.
            for (int k = 0; k < 4; k++) h = fold(h, ies[payload + k]);
        }
        // SSID (0x00), DS channel (0x03) and other volatile IEs contribute only
        // their presence (the id fold above), never their content.
        i = payload + len;
    }
    return finish(h);
}

uint16_t fp_ble(const uint8_t *ad, int ad_len)
{
    if (!ad || ad_len < 2) return 0;
    uint32_t h = FNV_OFF;
    int i = 0;
    while (i < ad_len) {
        uint8_t len = ad[i];
        if (len == 0) break;                        // zero-length AD terminates the block
        if (i + 1 + (int)len > ad_len) break;       // truncated — stop safely
        uint8_t type = ad[i + 1];
        const uint8_t *pl = &ad[i + 2];
        int pl_len = (int)len - 1;
        h = fold(h, type);                          // the AD-type sequence
        if (type == 0xFF && pl_len >= 2) {
            // Manufacturer data: the 2-byte company ID is stable; the rest rolls
            // (FindMy/Continuity), so fold only the company ID.
            h = fold(h, pl[0]); h = fold(h, pl[1]);
        } else if (type == 0x16 && pl_len >= 2) {
            // Service data: fold the 2-byte service UUID, skip the rolling payload.
            h = fold(h, pl[0]); h = fold(h, pl[1]);
        } else if (type == 0x02 || type == 0x03 ||  // 16-bit service-UUID lists
                   type == 0x06 || type == 0x07) {  // 128-bit service-UUID lists
            for (int k = 0; k < pl_len; k++) h = fold(h, pl[k]);   // advertised UUIDs are stable
        }
        i += 1 + (int)len;
    }
    return finish(h);
}
