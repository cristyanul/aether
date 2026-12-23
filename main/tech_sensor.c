// tech_sensor.c — Pure-C ecosystem classifier & Evil-Twin AP detector.

#include "tech_sensor.h"
#include "drone_detect.h"   // drone_ssid
#include "tracker_id.h"

#include <ctype.h>
#include <string.h>

#define TECH_STALE_MS        180000u
#define TECH_KARMA_WINDOW_MS 60000u

static uint32_t fnv1a_32(const char *s, size_t len)
{
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < len; i++) {
        h ^= (uint8_t)s[i];
        h *= 16777619u;
    }
    return h;
}

static void note_karma_ssid(tech_state_t *s, const uint8_t bssid[6],
                            const char *ssid, size_t slen, uint32_t now_ms)
{
    if (slen == 0) return;
    int idx = -1;
    for (int i = 0; i < s->nkarma; i++) {
        if (memcmp(s->karma[i].bssid, bssid, 6) == 0) {
            idx = i;
            break;
        }
    }
    if (idx < 0) {
        if (s->nkarma < TECH_MAX_KARMA) {
            idx = s->nkarma++;
        } else {
            idx = 0;
            for (int i = 1; i < s->nkarma; i++) {
                if ((int32_t)(s->karma[i].window_ms - s->karma[idx].window_ms) < 0) idx = i;
            }
        }
        memset(&s->karma[idx], 0, sizeof(s->karma[idx]));
        memcpy(s->karma[idx].bssid, bssid, 6);
        s->karma[idx].window_ms = now_ms;
    }

    tech_karma_rec_t *k = &s->karma[idx];
    if ((uint32_t)(now_ms - k->window_ms) > TECH_KARMA_WINDOW_MS) {
        k->nhashes = 0;
        k->flagged = false;
        k->window_ms = now_ms;
    }

    uint32_t h = fnv1a_32(ssid, slen);
    for (uint8_t i = 0; i < k->nhashes; i++) {
        if (k->ssid_hashes[i] == h) return;
    }
    if (k->nhashes < 4) {
        k->ssid_hashes[k->nhashes++] = h;
    }
    if (k->nhashes >= 4) {
        k->flagged = true;
    }
}

void tech_init(tech_state_t *s)
{
    memset(s, 0, sizeof(*s));
}

// Is `word` in the name, starting where a word starts and, unless it ends in '*', ending where one ends? A digit
// after it is an end too: "cam12" is a camera, "Campus" is none.
static bool has_word(const char *name, size_t len, const char *word)
{
    size_t n = strlen(word);
    bool open = word[n - 1] == '*';
    if (open) n--;
    for (size_t i = 0; i + n <= len; i++) {
        if (i && isalnum((unsigned char)name[i - 1])) continue;
        size_t j = 0;
        while (j < n && tolower((unsigned char)name[i + j]) == word[j]) j++;
        if (j == n && (open || i + n == len || !isalpha((unsigned char)name[i + n]) ||
                       !isalpha((unsigned char)word[n - 1]))) return true;
    }
    return false;
}

static tech_seen_t *upsert_seen(tech_state_t *s, const uint8_t mac[6], tech_cat_t cat, uint32_t now_ms)
{
    for (int i = 0; i < s->nseen; i++) {
        if (memcmp(s->seen[i].mac, mac, 6) == 0) {
            if (cat != TECH_CAT_UNKNOWN) s->seen[i].cat = (uint8_t)cat;
            s->seen[i].last_ms = now_ms;
            return &s->seen[i];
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
    s->seen[idx].matter = false;
    return &s->seen[idx];
}

static tech_cat_t classify_ssid(const char *ssid, size_t len)
{
    if (!ssid || len == 0) return TECH_CAT_INFRA;

    if (drone_ssid(ssid, len)) return TECH_CAT_DRONE;

    static const char *const CAMERAS[] = {
        "ring-", "arlo", "wyze", "reolink", "hik", "hikvision", "dahua", "ipc-", "eufy", "blink-", "cam", "ipcam",
        "camera", "flock", "axon", "axis-", "insta360", "gopro", "tapo", "ezviz", "foscam"
    };
    for (size_t i = 0; i < sizeof(CAMERAS) / sizeof(CAMERAS[0]); i++) {
        if (has_word(ssid, len, CAMERAS[i])) return TECH_CAT_CAMERA;
    }

    static const char *const SMART[] = {
        "shelly*", "tasmota", "esp_", "sonos", "hue", "tuya", "aqara", "roborock", "matter-", "sonoff", "zigbee",
        "thread-", "homepod", "nest", "switchbot", "govee", "meross", "kasa_", "wiz_", "yeelight", "ecobee"
    };
    for (size_t i = 0; i < sizeof(SMART) / sizeof(SMART[0]); i++) {
        if (has_word(ssid, len, SMART[i])) return TECH_CAT_SMARTHOME;
    }

    return TECH_CAT_INFRA;
}

uint8_t tech_parse_rsn_tier(bool encrypted, const uint8_t *ies, size_t ies_len)
{
    if (!encrypted) return 0; // open
    if (!ies || ies_len < 2) return 1; // encrypted, no RSN IE visible (WEP/WPA)

    size_t i = 0;
    while (i + 2 <= ies_len) {
        uint8_t id  = ies[i];
        uint8_t len = ies[i + 1];
        if (i + 2 + len > ies_len) break;
        if (id == 0x30 && len >= 8) { // RSN IE
            const uint8_t *r = &ies[i + 2];
            // Offset: version(2) + group_cipher(4) + pairwise_count(2)
            size_t off = 8;
            uint16_t pc = (uint16_t)r[6] | ((uint16_t)r[7] << 8);
            if (off + (size_t)pc * 4 + 2 <= len) {
                off += (size_t)pc * 4;
                uint16_t ac = (uint16_t)r[off] | ((uint16_t)r[off + 1] << 8);
                off += 2;
                for (uint16_t a = 0; a < ac && off + 4 <= len; a++, off += 4) {
                    // IEEE 802.11 OUI 00:0F:AC, AKM 8 (SAE) or 9 (FT-SAE) -> WPA3
                    if (r[off] == 0x00 && r[off + 1] == 0x0F && r[off + 2] == 0xAC &&
                        (r[off + 3] == 0x08 || r[off + 3] == 0x09)) {
                        return 3;
                    }
                }
            }
            return 2; // RSN present -> WPA2
        }
        i += 2 + len;
    }
    return 1;
}

tech_cat_t tech_classify_wifi_beacon_ex(tech_state_t *s, const uint8_t bssid[6],
                                        int8_t rssi, uint8_t ch, bool encrypted,
                                        const char *ssid, size_t ssid_len,
                                        const uint8_t *ies, size_t ies_len,
                                        uint32_t now_ms, bool *evil_twin_raised)
{
    if (evil_twin_raised) *evil_twin_raised = false;
    if (!s || !bssid) return TECH_CAT_UNKNOWN;

    char clean_ssid[33];
    size_t slen = ssid ? (ssid_len > 32 ? 32 : ssid_len) : 0;
    if (slen > 0) memcpy(clean_ssid, ssid, slen);
    clean_ssid[slen] = '\0';

    uint8_t sec_tier = tech_parse_rsn_tier(encrypted, ies, ies_len);

    tech_cat_t cat = classify_ssid(clean_ssid, slen);
    upsert_seen(s, bssid, cat, now_ms);

    // Find/insert AP record
    int idx = -1;
    bool seen_encrypted_other = false;
    uint8_t max_tier_other = 0;
    for (int i = 0; i < s->naps; i++) {
        if (memcmp(s->aps[i].bssid, bssid, 6) == 0) {
            idx = i;
        } else if (slen > 0 && strcmp(s->aps[i].ssid, clean_ssid) == 0) {
            if (s->aps[i].encrypted) seen_encrypted_other = true;
            if (s->aps[i].sec_tier > max_tier_other) max_tier_other = s->aps[i].sec_tier;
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
    bool same_bssid_downgrade = (slen > 0 && strcmp(ap->ssid, clean_ssid) == 0 &&
                                 ap->sec_tier > sec_tier && ap->sec_tier >= 1);
    bool cross_bssid_wpa3_down = (slen > 0 && max_tier_other >= 3 && sec_tier > 0 && sec_tier < 3);

    memcpy(ap->ssid, clean_ssid, slen + 1);
    ap->channel   = ch;
    ap->rssi      = rssi;
    ap->encrypted = encrypted;
    ap->sec_tier  = sec_tier;
    ap->last_ms   = now_ms;

    note_karma_ssid(s, bssid, clean_ssid, slen, now_ms);

    if ((same_bssid_downgrade || cross_bssid_wpa3_down) && !ap->downgraded) {
        ap->downgraded = true;
    }

    if (!encrypted && (seen_encrypted_other || same_bssid_downgrade) && !ap->evil_twin) {
        ap->evil_twin = true;
        is_new_evil = true;
        memcpy(s->last_evil_ssid, clean_ssid, slen + 1);
    }

    if (evil_twin_raised) *evil_twin_raised = is_new_evil;
    return cat;
}

tech_cat_t tech_classify_wifi_beacon(tech_state_t *s, const uint8_t bssid[6],
                                     int8_t rssi, uint8_t ch, bool encrypted,
                                     const char *ssid, size_t ssid_len,
                                     uint32_t now_ms, bool *evil_twin_raised)
{
    return tech_classify_wifi_beacon_ex(s, bssid, rssi, ch, encrypted,
                                        ssid, ssid_len, NULL, 0, now_ms, evil_twin_raised);
}

void tech_note_targeted_deauth(tech_state_t *s, uint32_t now_ms)
{
    if (!s) return;
    if ((uint32_t)(now_ms - s->deauth_last_ms) > TECH_STALE_MS) {
        s->deauth_targeted_count = 0;
    }
    s->deauth_targeted_count++;
    s->deauth_last_ms = now_ms;
}

tech_cat_t tech_classify_ble(tech_state_t *s, const uint8_t mac[6], int8_t rssi,
                             const uint8_t *adv, uint8_t len, uint32_t now_ms)
{
    (void)rssi;
    if (!s || !mac) return TECH_CAT_UNKNOWN;

    tech_cat_t cat = TECH_CAT_UNKNOWN;
    bool matter = false;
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

                if (atype == 0x16 || atype == 0x02 || atype == 0x03) {
                    // Service data has one 16-bit UUID in front, a list has nothing else.
                    size_t uuids = atype == 0x16 ? 2 : vlen;
                    for (size_t k = 0; k + 1 < vlen && k < uuids && cat == TECH_CAT_UNKNOWN; k += 2) {
                        uint16_t uuid = (uint16_t)val[k] | ((uint16_t)val[k + 1] << 8);
                        if (uuid == 0xFFFA) {
                            cat = TECH_CAT_DRONE;
                        } else if (uuid == 0xFFF6) {      // Matter
                            cat = TECH_CAT_SMARTHOME;
                            matter = true;
                        } else if (uuid == 0x3081 || uuid == 0x3082 || uuid == 0x3083) {
                            cat = TECH_CAT_PERSONAL;      // Flipper Zero
                        } else if (uuid == 0xFEAA) {      // Eddystone: a beacon of a shop or a building
                            cat = TECH_CAT_INFRA;
                        }
                    }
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

    if (cat != TECH_CAT_UNKNOWN) upsert_seen(s, mac, cat, now_ms)->matter |= matter;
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
        out->matter_count += s->seen[i].matter;
    }
    for (int i = 0; i < s->naps; i++) {
        if ((uint32_t)(now_ms - s->aps[i].last_ms) > TECH_STALE_MS) continue;
        out->ap_count++;
        if (s->aps[i].evil_twin) out->evil_twin_count++;
        if (s->aps[i].downgraded) out->downgrade_count++;
    }
    for (int i = 0; i < s->nkarma; i++) {
        if (s->karma[i].flagged &&
            (uint32_t)(now_ms - s->karma[i].window_ms) <= TECH_STALE_MS) {
            out->karma_count++;
        }
    }
    if ((uint32_t)(now_ms - s->deauth_last_ms) <= TECH_STALE_MS) {
        out->deauth_targeted_count = s->deauth_targeted_count;
    }
    for (int i = 0; i < s->npans; i++) {
        if ((uint32_t)(now_ms - s->pan_last_ms[i]) <= TECH_STALE_MS) {
            out->ieee154_pans++;
        }
    }
    memcpy(out->last_evil_ssid, s->last_evil_ssid, sizeof(out->last_evil_ssid));
}
