// drone_detect.c — Pure-C ASTM F3411 RemoteID, DJI DroneID & FPV VTX detector.

#include "drone_detect.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#define DRONE_STALE_MS 120000u

void drone_init(drone_state_t *s)
{
    memset(s, 0, sizeof(*s));
}

const char *drone_src_name(uint8_t src)
{
    switch (src) {
        case DRONE_SRC_BLE_RID:  return "BLE-RID";
        case DRONE_SRC_WIFI_RID: return "WiFi-RID";
        case DRONE_SRC_WIFI_OUI: return "WiFi-OUI";
        case DRONE_SRC_SDR_VTX:  return "SDR-VTX";
        case DRONE_SRC_WIFI_NAN: return "WiFi-NAN";
        default:                 return "unknown";
    }
}

static uint16_t wifi_ch_to_mhz(uint8_t ch)
{
    if (ch >= 1 && ch <= 13) return (uint16_t)(2407 + ch * 5);
    if (ch == 14) return 2484;
    if (ch >= 36 && ch <= 177) return (uint16_t)(5000 + ch * 5);
    return 0;
}

static int32_t read_le_i32(const uint8_t *p)
{
    uint32_t v = (uint32_t)p[0] |
                 ((uint32_t)p[1] << 8) |
                 ((uint32_t)p[2] << 16) |
                 ((uint32_t)p[3] << 24);
    return (int32_t)v;
}

static uint16_t read_le_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static drone_rec_t *upsert_track(drone_state_t *s, uint8_t src, const uint8_t id[6],
                                 int8_t rssi, uint16_t freq_mhz, uint32_t now_ms,
                                 bool *is_new)
{
    for (int i = 0; i < s->ntracks; i++) {
        if (s->tracks[i].src == src && memcmp(s->tracks[i].id, id, 6) == 0) {
            drone_rec_t *r = &s->tracks[i];
            r->rssi = rssi;
            if (freq_mhz) r->freq_mhz = freq_mhz;
            // If previously stale (> 120s), treat re-appearance as a fresh rising edge.
            *is_new = ((uint32_t)(now_ms - r->last_ms) > DRONE_STALE_MS);
            r->last_ms = now_ms;
            return r;
        }
    }

    int idx;
    if (s->ntracks < DRONE_MAX_TRACKS) {
        idx = s->ntracks++;
    } else {
        idx = 0;
        for (int i = 1; i < s->ntracks; i++) {
            if ((int32_t)(s->tracks[i].last_ms - s->tracks[idx].last_ms) < 0) idx = i;
        }
    }
    drone_rec_t *r = &s->tracks[idx];
    memset(r, 0, sizeof(*r));
    r->src      = src;
    memcpy(r->id, id, 6);
    r->rssi     = rssi;
    r->freq_mhz = freq_mhz;
    r->first_ms = now_ms;
    r->last_ms  = now_ms;
    *is_new = true;
    return r;
}

static void parse_odid_single(const uint8_t *msg, size_t len, drone_rec_t *rec)
{
    if (len < 25) return;
    uint8_t msg_type = (uint8_t)((msg[0] >> 4) & 0x0Fu);
    if (msg_type == 0x0u) {
        // Basic ID: byte 1 = UA type | ID type, bytes 2..21 = 20-byte ASCII UAS ID
        size_t o = 0;
        for (size_t i = 0; i < 20 && o + 1 < sizeof(rec->label); i++) {
            uint8_t c = msg[2 + i];
            if (c == 0) break;
            if (isprint(c)) rec->label[o++] = (char)c;
        }
        rec->label[o] = '\0';
    } else if (msg_type == 0x1u) {
        // Location/Vector: lat_e7 @ 5..8, lon_e7 @ 9..12, geodetic alt @ 15..16 (0.5m, -1000m)
        rec->lat_e7 = read_le_i32(&msg[5]);
        rec->lon_e7 = read_le_i32(&msg[9]);
        uint16_t raw_alt = read_le_u16(&msg[15]);
        rec->alt_m = (int16_t)((int32_t)(raw_alt / 2u) - 1000);
        rec->has_loc = true;
    } else if (msg_type == 0x4u) {
        // System: operator lat_e7 @ 2..5, lon_e7 @ 6..9 (fallback location if no UA loc)
        if (!rec->has_loc) {
            rec->lat_e7 = read_le_i32(&msg[2]);
            rec->lon_e7 = read_le_i32(&msg[6]);
            rec->has_loc = true;
        }
    } else if (msg_type == 0x5u) {
        // Operator ID: bytes 2..21 = 20-byte ASCII Operator ID (used when label is empty)
        if (!rec->label[0]) {
            size_t o = 0;
            for (size_t i = 0; i < 20 && o + 1 < sizeof(rec->label); i++) {
                uint8_t c = msg[2 + i];
                if (c == 0) break;
                if (isprint(c)) rec->label[o++] = (char)c;
            }
            rec->label[o] = '\0';
        }
    }
}

static void parse_odid_msg(const uint8_t *msg, size_t len, drone_rec_t *rec)
{
    if (len < 25) return;
    uint8_t msg_type = (uint8_t)((msg[0] >> 4) & 0x0Fu);
    if (msg_type == 0xFu) {
        // Message Pack: byte 1 = single message size (must be 25), byte 2 = msg_count
        uint8_t msg_size = msg[1];
        uint8_t msg_count = msg[2];
        if (msg_size != 25u || msg_count == 0u) return;
        if (msg_count > 10u) msg_count = 10u;
        for (uint8_t k = 0; k < msg_count; k++) {
            size_t off = 3u + (size_t)k * 25u;
            if (off + 25u > len) break;
            parse_odid_single(&msg[off], 25u, rec);
        }
        return;
    }
    parse_odid_single(msg, len, rec);
}

bool drone_ingest_ble(drone_state_t *s, const uint8_t mac[6], int8_t rssi,
                      const uint8_t *adv, uint8_t len, uint32_t now_ms)
{
    if (!s || !mac || !adv || len < 4) return false;
    bool created = false;

    size_t i = 0;
    while (i < len) {
        uint8_t alen = adv[i];
        if (alen == 0 || i + 1 + alen > len) break;
        uint8_t atype = adv[i + 1];
        const uint8_t *val = &adv[i + 2];
        size_t vlen = alen - 1;

        // AD Type 0x16 (16-bit Service Data), UUID 0xFFFA (LE: FA FF), app code 0x0D
        if (atype == 0x16 && vlen >= 28 &&
            val[0] == 0xFA && val[1] == 0xFF && val[2] == 0x0D) {
            bool is_new = false;
            drone_rec_t *r = upsert_track(s, DRONE_SRC_BLE_RID, mac, rssi, 2402, now_ms, &is_new);
            // OpenDroneID BLE payload: [uuid0][uuid1][0x0D][msg_counter][25-byte msg...]
            parse_odid_msg(&val[4], vlen - 4, r);
            if (!r->label[0]) snprintf(r->label, sizeof(r->label), "RemoteID");
            if (is_new) created = true;
        }
        i += (size_t)alen + 1;
    }
    return created;
}

static bool match_prefix_ci(const char *s, size_t slen, const char *pfx)
{
    size_t plen = strlen(pfx);
    if (slen < plen) return false;
    for (size_t i = 0; i < plen; i++) {
        if (tolower((unsigned char)s[i]) != tolower((unsigned char)pfx[i])) return false;
    }
    return true;
}

static bool is_drone_ssid(const char *ssid, size_t len)
{
    static const char *const PFXS[] = {
        "DJI-", "DJI_", "TELLO-", "MAVIC", "PARROT", "ANAFI",
        "SKYDIO", "AUTEL", "ExpressLRS", "HDZero", "Walksnail",
        "DJI-Neo", "DJI-Avata", "DJI-Flip", "DJI-Air", "DJI-Mini",
        "Betaflight", "HolyStone", "Holy Stone", "Potensic",
        "HoverAir", "Yuneec"
    };
    for (size_t i = 0; i < sizeof(PFXS) / sizeof(PFXS[0]); i++) {
        if (match_prefix_ci(ssid, len, PFXS[i])) return true;
    }
    return false;
}

static bool is_drone_oui(const uint8_t mac[6])
{
    static const uint8_t OUIS[][3] = {
        { 0x60, 0x60, 0x1F }, // DJI
        { 0x34, 0xD2, 0x62 }, // DJI
        { 0x48, 0x1C, 0xB9 }, // DJI
        { 0x90, 0x03, 0xB7 }, // Parrot
        { 0xA0, 0x14, 0x3D }, // Parrot
        { 0xEC, 0x5B, 0x73 }, // Autel
        { 0x38, 0x1D, 0x14 }, // Skydio
        { 0xE0, 0xB6, 0xF5 }, // Yuneec
        { 0x04, 0xA8, 0x5A }, // DJI
        { 0x8C, 0x58, 0x23 }, // DJI
        { 0x18, 0x73, 0x0F }, // DJI
    };
    for (size_t i = 0; i < sizeof(OUIS) / sizeof(OUIS[0]); i++) {
        if (mac[0] == OUIS[i][0] && mac[1] == OUIS[i][1] && mac[2] == OUIS[i][2]) {
            return true;
        }
    }
    return false;
}

size_t drone_wifi_body_len(uint16_t sig_len, size_t head)
{
    size_t end = sig_len > WIFI_FRAME_MAX ? WIFI_FRAME_MAX : sig_len;
    return end > head + 4u ? end - head - 4u : 0;
}

bool drone_ingest_wifi(drone_state_t *s, const uint8_t mac[6], int8_t rssi,
                       uint8_t channel, const uint8_t *ies, size_t ies_len,
                       uint32_t now_ms)
{
    if (!s || !mac) return false;
    uint16_t mhz = wifi_ch_to_mhz(channel);
    bool created = false;
    bool rid_seen = false;
    char ssid[24] = {0};
    bool ssid_match = false;

    size_t i = 0;
    while (ies && i + 2 <= ies_len) {
        uint8_t id = ies[i];
        uint8_t ilen = ies[i + 1];
        if (i + 2 + ilen > ies_len) break;
        const uint8_t *val = &ies[i + 2];

        if (id == 0x00 && ilen > 0) {
            if (is_drone_ssid((const char *)val, ilen)) {
                ssid_match = true;
                size_t cp = ilen < sizeof(ssid) - 1 ? ilen : sizeof(ssid) - 1;
                memcpy(ssid, val, cp);
                ssid[cp] = '\0';
            }
        } else if (id == 0xDD && ilen >= 4) {
            // ASTM F3411 Wi-Fi Beacon RemoteID: OUI FA:0B:BC, type 0x0D
            if (val[0] == 0xFA && val[1] == 0x0B && val[2] == 0xBC && val[3] == 0x0D) {
                bool is_new = false;
                drone_rec_t *r = upsert_track(s, DRONE_SRC_WIFI_RID, mac, rssi, mhz, now_ms, &is_new);
                // Vendor IE payload: [FA][0B][BC][0D][msg_counter][25-byte msg...]
                if (ilen >= 30) parse_odid_msg(&val[5], (size_t)(ilen - 5), r);
                if (!r->label[0]) snprintf(r->label, sizeof(r->label), "WiFi-RID");
                rid_seen = true;
                if (is_new) created = true;
            } else if (val[0] == 0x26 && val[1] == 0x37 && val[2] == 0x12) {
                // DJI DroneID vendor IE
                bool is_new = false;
                drone_rec_t *r = upsert_track(s, DRONE_SRC_WIFI_RID, mac, rssi, mhz, now_ms, &is_new);
                if (!r->label[0]) snprintf(r->label, sizeof(r->label), "DJI DroneID");
                rid_seen = true;
                if (is_new) created = true;
            }
        }
        i += (size_t)ilen + 2;
    }

    if (!rid_seen && (ssid_match || is_drone_oui(mac))) {
        bool is_new = false;
        drone_rec_t *r = upsert_track(s, DRONE_SRC_WIFI_OUI, mac, rssi, mhz, now_ms, &is_new);
        if (ssid[0]) {
            strncpy(r->label, ssid, sizeof(r->label) - 1);
            r->label[sizeof(r->label) - 1] = '\0';
        } else if (!r->label[0]) {
            snprintf(r->label, sizeof(r->label), "Drone-OUI");
        }
        if (is_new) created = true;
    }
    return created;
}

bool drone_ingest_wifi_nan(drone_state_t *s, const uint8_t mac[6], int8_t rssi,
                           uint8_t channel, const uint8_t *body, size_t body_len,
                           uint32_t now_ms)
{
    // Wi-Fi Public Action (0x04 0x09) Vendor Specific NAN SDF (50:6F:9A 0x13)
    if (!s || !mac || !body || body_len < 6 + 27) return false;
    if (body[0] != 0x04 || body[1] != 0x09) return false;
    if (body[2] != 0x50 || body[3] != 0x6F || body[4] != 0x9A || body[5] != 0x13) return false;

    uint16_t mhz = wifi_ch_to_mhz(channel);
    bool created = false;
    size_t pos = 6;
    while (pos + 3 <= body_len) {
        uint8_t attr_id = body[pos];
        uint16_t attr_len = read_le_u16(&body[pos + 1]);
        if (pos + 3 + attr_len > body_len) break;
        const uint8_t *val = &body[pos + 3];

        // Scan Service Descriptor attribute (0x03) or any attribute containing ODID app code 0x0D
        if (attr_id == 0x03 && attr_len >= 27) {
            for (size_t off = 0; off + 27 <= attr_len; off++) {
                if (val[off] == 0x0D) {
                    const uint8_t *msg = &val[off + 2];
                    size_t mlen = attr_len - (off + 2);
                    uint8_t mtype = (uint8_t)((msg[0] >> 4) & 0x0Fu);
                    if (mlen >= 25 && (mtype == 0x0u || mtype == 0x1u || mtype == 0x4u || mtype == 0x5u || mtype == 0xFu)) {
                        bool is_new = false;
                        drone_rec_t *r = upsert_track(s, DRONE_SRC_WIFI_NAN, mac, rssi, mhz, now_ms, &is_new);
                        parse_odid_msg(msg, mlen, r);
                        if (!r->label[0]) snprintf(r->label, sizeof(r->label), "WiFi-NAN");
                        if (is_new) created = true;
                        break;
                    }
                }
            }
        }
        pos += 3u + attr_len;
    }
    return created;
}

bool drone_ingest_vtx(drone_state_t *s, uint16_t freq_mhz, uint8_t bw_mhz,
                      int8_t peak_dbm, uint8_t kind, uint32_t now_ms)
{
    if (!s || freq_mhz == 0) return false;
    uint8_t pseudo[6] = {
        'V', 'T', 'X',
        (uint8_t)(freq_mhz >> 8),
        (uint8_t)(freq_mhz & 0xFF),
        kind
    };
    bool is_new = false;
    drone_rec_t *r = upsert_track(s, DRONE_SRC_SDR_VTX, pseudo, peak_dbm, freq_mhz, now_ms, &is_new);
    const char *kname = (kind == 1) ? "AnalogVTX" : (kind == 2) ? "DigitalVTX" : "RC/FHSS";
    snprintf(r->label, sizeof(r->label), "%s %uM", kname, (unsigned)bw_mhz);
    return is_new;
}

bool drone_ingest_spec(drone_state_t *s, const sentinel_spec_t *sp, uint32_t now_ms)
{
    if (!s || !sp || sp->nbins < 4) return false;
    bool in_fpv = (sp->center_mhz >= 2400 && sp->center_mhz <= 2485) ||
                  (sp->center_mhz >= 5645 && sp->center_mhz <= 5945);
    if (!in_fpv || sp->bw_mhz < 10 || sp->peak_dbm < -68) return false;

    int hot = 0;
    for (int i = 0; i < sp->nbins; i++) {
        if ((int)sp->bins[i] - (int)sp->floor_dbm >= 15) hot++;
    }
    if (hot * 2 < sp->nbins) return false; // need >= 50% flat-top wideband carrier

    return drone_ingest_vtx(s, sp->center_mhz, sp->bw_mhz, sp->peak_dbm, 1, now_ms);
}

int drone_get_active(const drone_state_t *s, drone_rec_t *out, int max, uint32_t now_ms)
{
    if (!s || !out || max <= 0) return 0;
    bool used[DRONE_MAX_TRACKS] = {0};
    int n = 0;
    while (n < max) {
        int best = -1;
        for (int i = 0; i < s->ntracks; i++) {
            if (used[i]) continue;
            if ((uint32_t)(now_ms - s->tracks[i].last_ms) > DRONE_STALE_MS) continue;
            if (best < 0 || s->tracks[i].rssi > s->tracks[best].rssi) best = i;
        }
        if (best < 0) break;
        used[best] = true;
        out[n++] = s->tracks[best];
    }
    return n;
}

bool drone_any_active(const drone_state_t *s, uint32_t now_ms)
{
    if (!s) return false;
    for (int i = 0; i < s->ntracks; i++) {
        if ((uint32_t)(now_ms - s->tracks[i].last_ms) <= DRONE_STALE_MS) return true;
    }
    return false;
}
