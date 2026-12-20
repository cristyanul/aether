// tech_sensor.c — Pure-C ecosystem classifier & Evil-Twin AP detector.

#include "tech_sensor.h"
#include "tracker_id.h"

#include <ctype.h>
#include <string.h>

#define TECH_STALE_MS 180000u

void tech_init(tech_state_t *s)
{
    memset(s, 0, sizeof(*s));
}

static bool str_contains_ci(const char *hay, size_t hlen, const char *needle)
{
    size_t nlen = strlen(needle);
    if (nlen == 0 || hlen < nlen) return false;
    for (size_t i = 0; i + nlen <= hlen; i++) {
        size_t j = 0;
        while (j < nlen &&
               tolower((unsigned char)hay[i + j]) == tolower((unsigned char)needle[j])) {
            j++;
        }
        if (j == nlen) return true;
    }
    return false;
}

static void upsert_seen(tech_state_t *s, const uint8_t mac[6], tech_cat_t cat, uint32_t now_ms)
{
    for (int i = 0; i < s->nseen; i++) {
        if (memcmp(s->seen[i].mac, mac, 6) == 0) {
            if (cat != TECH_CAT_UNKNOWN) s->seen[i].cat = (uint8_t)cat;
            s->seen[i].last_ms = now_ms;
            return;
        }
    }
    int idx;
    if (s->nseen < TECH_MAX_SEEN) {
        idx = s->nseen++;
    } else {
        idx = 0;
        for (int i = 1; i < s->nseen; i++) {
            if ((int32_t)(s->seen[i].last_ms - s->seen[idx].last_ms) < 0) idx = i;
        }
    }
    memcpy(s->seen[idx].mac, mac, 6);
    s->seen[idx].cat = (uint8_t)cat;
    s->seen[idx].last_ms = now_ms;
}

static tech_cat_t classify_ssid(const char *ssid, size_t len)
{
    if (!ssid || len == 0) return TECH_CAT_INFRA;

    static const char *const DRONES[] = {
        "dji-", "dji_", "tello-", "mavic", "parrot", "anafi", "skydio", "autel",
        "expresslrs", "hdzero", "walksnail", "avata", "hoverair", "betaflight",
        "holystone", "potensic", "yuneec"
    };
    for (size_t i = 0; i < sizeof(DRONES) / sizeof(DRONES[0]); i++) {
        if (str_contains_ci(ssid, len, DRONES[i])) return TECH_CAT_DRONE;
    }

    static const char *const CAMERAS[] = {
        "ring-", "arlo", "wyze", "reolink", "hik", "dahua", "ipc-", "eufy", "blink", "cam",
        "flock", "axon", "axis", "unifi", "protect", "insta360", "gopro", "tapo", "ezviz", "foscam"
    };
    for (size_t i = 0; i < sizeof(CAMERAS) / sizeof(CAMERAS[0]); i++) {
        if (str_contains_ci(ssid, len, CAMERAS[i])) return TECH_CAT_CAMERA;
    }

    static const char *const SMART[] = {
        "shelly", "tasmota", "esp_", "sonos", "hue", "tuya", "aqara", "roborock", "matter",
        "sonoff", "zigbee", "thread", "homepod", "nest", "switchbot", "govee",
        "meross", "kasa", "wiz", "yeelight", "ecobee"
    };
    for (size_t i = 0; i < sizeof(SMART) / sizeof(SMART[0]); i++) {
        if (str_contains_ci(ssid, len, SMART[i])) return TECH_CAT_SMARTHOME;
    }

    return TECH_CAT_INFRA;
}

tech_cat_t tech_classify_wifi_beacon(tech_state_t *s, const uint8_t bssid[6],
                                     int8_t rssi, uint8_t ch, bool encrypted,
                                     const char *ssid, size_t ssid_len,
                                     uint32_t now_ms, bool *evil_twin_raised)
{
    if (evil_twin_raised) *evil_twin_raised = false;
    if (!s || !bssid) return TECH_CAT_UNKNOWN;

    char clean_ssid[33];
    size_t slen = ssid ? (ssid_len > 32 ? 32 : ssid_len) : 0;
    if (slen > 0) memcpy(clean_ssid, ssid, slen);
    clean_ssid[slen] = '\0';

    tech_cat_t cat = classify_ssid(clean_ssid, slen);
    upsert_seen(s, bssid, cat, now_ms);

    // Find/insert AP record
    int idx = -1;
    bool seen_encrypted_other = false;
    for (int i = 0; i < s->naps; i++) {
        if (memcmp(s->aps[i].bssid, bssid, 6) == 0) {
            idx = i;
        } else if (slen > 0 && s->aps[i].encrypted &&
                   strcmp(s->aps[i].ssid, clean_ssid) == 0) {
            seen_encrypted_other = true;
        }
    }

    bool is_new_evil = false;
    if (idx < 0) {
        if (s->naps < TECH_MAX_APS) {
            idx = s->naps++;
        } else {
            idx = 0;
            for (int i = 1; i < s->naps; i++) {
                if ((int32_t)(s->aps[i].last_ms - s->aps[idx].last_ms) < 0) idx = i;
            }
        }
        memset(&s->aps[idx], 0, sizeof(s->aps[idx]));
        memcpy(s->aps[idx].bssid, bssid, 6);
    }

    tech_ap_rec_t *ap = &s->aps[idx];
    memcpy(ap->ssid, clean_ssid, slen + 1);
    ap->channel   = ch;
    ap->rssi      = rssi;
    ap->encrypted = encrypted;
    ap->last_ms   = now_ms;

    if (!encrypted && seen_encrypted_other && !ap->evil_twin) {
        ap->evil_twin = true;
        is_new_evil = true;
        memcpy(s->last_evil_ssid, clean_ssid, slen + 1);
    }

    if (evil_twin_raised) *evil_twin_raised = is_new_evil;
    return cat;
}

tech_cat_t tech_classify_ble(tech_state_t *s, const uint8_t mac[6], int8_t rssi,
                             const uint8_t *adv, uint8_t len, uint32_t now_ms)
{
    (void)rssi;
    if (!s || !mac) return TECH_CAT_UNKNOWN;

    tech_cat_t cat = TECH_CAT_UNKNOWN;
    if (adv && len > 0) {
        uint8_t tid = tracker_identify(adv, len);
        if ((tid & TRK_KIND_MASK) != DC_TRK_NONE) {
            cat = TECH_CAT_TRACKER;
        } else {
            size_t i = 0;
            while (i < len && cat == TECH_CAT_UNKNOWN) {
                uint8_t alen = adv[i];
                if (alen == 0 || i + 1 + alen > len) break;
                uint8_t atype = adv[i + 1];
                const uint8_t *val = &adv[i + 2];
                size_t vlen = alen - 1;

                if (atype == 0x16 && vlen >= 2) {
                    uint16_t uuid = (uint16_t)val[0] | ((uint16_t)val[1] << 8);
                    if (uuid == 0xFFFA)      cat = TECH_CAT_DRONE;
                    else if (uuid == 0xFFF6) cat = TECH_CAT_SMARTHOME; // Matter
                    else if (uuid == 0x3081 || uuid == 0x3082 || uuid == 0x3083)
                        cat = TECH_CAT_PERSONAL; // Flipper Zero BLE
                    else if (uuid == 0xFE9F || uuid == 0xFEAA)
                        cat = TECH_CAT_TRACKER;  // Google/Eddystone beacon
                } else if (atype == 0xFF && vlen >= 2) {
                    uint16_t cid = (uint16_t)val[0] | ((uint16_t)val[1] << 8);
                    switch (cid) {
                        case 0x004C: // Apple
                        case 0x0075: // Samsung
                        case 0x012D: // Sony
                        case 0x009E: // Bose
                        case 0x0087: // Garmin
                        case 0x0006: // Microsoft
                        case 0x00E0: // Google
                            cat = TECH_CAT_PERSONAL;
                            break;
                        case 0x02F2: // GoPro
                            cat = TECH_CAT_CAMERA;
                            break;
                        case 0x02E5: // Espressif
                        case 0x0059: // Nordic
                        case 0x038F: // Xiaomi
                            cat = TECH_CAT_SMARTHOME;
                            break;
                        default:
                            break;
                    }
                }
                i += (size_t)alen + 1;
            }
        }
    }

    if (cat != TECH_CAT_UNKNOWN) upsert_seen(s, mac, cat, now_ms);
    return cat;
}

void tech_note_154_pan(tech_state_t *s, uint16_t pan_id, uint32_t now_ms)
{
    if (!s || pan_id == 0xFFFFu) return;
    for (int i = 0; i < s->npans; i++) {
        if (s->pans[i] == pan_id) {
            s->pan_last_ms[i] = now_ms;
            return;
        }
    }
    int idx;
    if (s->npans < TECH_MAX_PANS) {
        idx = s->npans++;
    } else {
        idx = 0;
        for (int i = 1; i < s->npans; i++) {
            if ((int32_t)(s->pan_last_ms[i] - s->pan_last_ms[idx]) < 0) idx = i;
        }
    }
    s->pans[idx] = pan_id;
    s->pan_last_ms[idx] = now_ms;
}

void tech_get_summary(const tech_state_t *s, tech_summary_t *out, uint32_t now_ms)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s) return;

    for (int i = 0; i < s->nseen; i++) {
        if ((uint32_t)(now_ms - s->seen[i].last_ms) > TECH_STALE_MS) continue;
        uint8_t c = s->seen[i].cat;
        if (c < TECH_CAT_COUNT) out->counts[c]++;
    }
    for (int i = 0; i < s->naps; i++) {
        if ((uint32_t)(now_ms - s->aps[i].last_ms) > TECH_STALE_MS) continue;
        out->ap_count++;
        if (s->aps[i].evil_twin) out->evil_twin_count++;
    }
    for (int i = 0; i < s->npans; i++) {
        if ((uint32_t)(now_ms - s->pan_last_ms[i]) <= TECH_STALE_MS) {
            out->ieee154_pans++;
        }
    }
    memcpy(out->last_evil_ssid, s->last_evil_ssid, sizeof(out->last_evil_ssid));
}
