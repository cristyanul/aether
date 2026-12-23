#include "recorder_id.h"

#include <ctype.h>
#include <string.h>

static const struct { const char *name, *what; } MAKERS[REC_M_COUNT] = {
    [REC_M_NONE]         = { "unknown", "recording device" },
    [REC_M_META]         = { "Meta", "camera glasses or headset" },
    [REC_M_LUXOTTICA]    = { "Ray-Ban or Oakley", "camera glasses" },
    [REC_M_SNAP]         = { "Snap", "camera glasses" },
    [REC_M_VUZIX]        = { "Vuzix", "camera glasses" },
    [REC_M_AXON]         = { "Axon", "police camera or Taser" },
    [REC_M_DIGITAL_ALLY] = { "Digital Ally", "police camera" },
    [REC_M_WATCHGUARD]   = { "WatchGuard", "police camera" },
    [REC_M_UTILITY]      = { "Utility", "police camera" },
    [REC_M_MOTOROLA]     = { "Motorola", "police radio or camera" },
    [REC_M_FLOCK]        = { "Flock", "number plate reader" },
    [REC_M_REDFLEX]      = { "Redflex", "traffic camera" },
    [REC_M_ADAPTIVE]     = { "Adaptive", "number plate reader" },
    [REC_M_SHOTSPOTTER]  = { "ShotSpotter", "street microphone" },
    [REC_M_AXIS]         = { "Axis", "surveillance camera" },
    [REC_M_VERKADA]      = { "Verkada", "surveillance camera" },
    [REC_M_HIKVISION]    = { "Hikvision", "surveillance camera" },
    [REC_M_DAHUA]        = { "Dahua", "surveillance camera" },
    [REC_M_REOLINK]      = { "Reolink", "surveillance camera" },
    [REC_M_ARLO]         = { "Arlo", "home camera" },
    [REC_M_WYZE]         = { "Wyze", "home camera" },
    [REC_M_BLINK]        = { "Blink", "home camera" },
    [REC_M_RING]         = { "Ring", "doorbell or home camera" },
    [REC_M_GOPRO]        = { "GoPro", "action camera" },
    [REC_M_INSTA360]     = { "Insta360", "action camera" },
};

typedef struct { uint32_t id; uint8_t maker, sure; } id_t;

// The first three bytes of an address.
static const id_t OUIS[] = {
    { 0x0025DF, REC_M_AXON, REC_SURE },
    { 0x0023BD, REC_M_DIGITAL_ALLY, REC_SURE },
    { 0x001D96, REC_M_WATCHGUARD, REC_SURE },
    { 0x0009BC, REC_M_UTILITY, REC_LIKELY }, { 0x0016ED, REC_M_UTILITY, REC_LIKELY },
    { 0xB41E52, REC_M_FLOCK, REC_SURE },
    { 0x00307E, REC_M_REDFLEX, REC_SURE },
    { 0x001D4D, REC_M_ADAPTIVE, REC_LIKELY },
    { 0xD411D6, REC_M_SHOTSPOTTER, REC_SURE },
    { 0x384712, REC_M_LUXOTTICA, REC_LIKELY }, { 0x80AA1C, REC_M_LUXOTTICA, REC_LIKELY }, { 0x985949, REC_M_LUXOTTICA, REC_LIKELY },
    { 0x6099D1, REC_M_VUZIX, REC_LIKELY }, { 0x98DA92, REC_M_VUZIX, REC_LIKELY },
    { 0x00408C, REC_M_AXIS, REC_LIKELY }, { 0xACCC8E, REC_M_AXIS, REC_LIKELY }, { 0xB8A44F, REC_M_AXIS, REC_LIKELY },
    { 0xE82725, REC_M_AXIS, REC_LIKELY },
    { 0xE0A700, REC_M_VERKADA, REC_LIKELY },
    { 0xEC71DB, REC_M_REOLINK, REC_LIKELY },
    { 0x486264, REC_M_ARLO, REC_LIKELY }, { 0xA41162, REC_M_ARLO, REC_LIKELY }, { 0xFC9C98, REC_M_ARLO, REC_LIKELY },
    { 0x2CAA8E, REC_M_WYZE, REC_MAYBE }, { 0x7C78B2, REC_M_WYZE, REC_MAYBE }, { 0x80482C, REC_M_WYZE, REC_MAYBE },
    { 0xD03F27, REC_M_WYZE, REC_MAYBE }, { 0xF0C88B, REC_M_WYZE, REC_MAYBE },
    { 0x3CA070, REC_M_BLINK, REC_LIKELY }, { 0x70AD43, REC_M_BLINK, REC_LIKELY }, { 0x741348, REC_M_BLINK, REC_LIKELY },
    { 0x74AB93, REC_M_BLINK, REC_LIKELY }, { 0xC819D8, REC_M_BLINK, REC_LIKELY }, { 0xF074C1, REC_M_BLINK, REC_LIKELY },
    { 0x00B463, REC_M_RING, REC_LIKELY }, { 0x187F88, REC_M_RING, REC_LIKELY },
    { 0x242BD6, REC_M_RING, REC_LIKELY }, { 0x343EA4, REC_M_RING, REC_LIKELY }, { 0x50E467, REC_M_RING, REC_LIKELY },
    { 0x54E019, REC_M_RING, REC_LIKELY }, { 0x5C475E, REC_M_RING, REC_LIKELY }, { 0x649A63, REC_M_RING, REC_LIKELY },
    { 0x90486C, REC_M_RING, REC_LIKELY }, { 0x9C7613, REC_M_RING, REC_LIKELY },
    { 0xAC9FC3, REC_M_RING, REC_LIKELY }, { 0xC4DBAD, REC_M_RING, REC_LIKELY }, { 0xCC3BFB, REC_M_RING, REC_LIKELY },
    { 0x044169, REC_M_GOPRO, REC_LIKELY }, { 0x045747, REC_M_GOPRO, REC_LIKELY }, { 0x2474F7, REC_M_GOPRO, REC_LIKELY },
    { 0xAC04AA, REC_M_GOPRO, REC_LIKELY }, { 0xD43260, REC_M_GOPRO, REC_LIKELY }, { 0xD4D919, REC_M_GOPRO, REC_LIKELY },
    { 0xD89685, REC_M_GOPRO, REC_LIKELY }, { 0xF4DD9E, REC_M_GOPRO, REC_LIKELY },
    { 0xF05582, REC_M_INSTA360, REC_LIKELY },
    { 0x00BC99, REC_M_HIKVISION, REC_LIKELY }, { 0x040312, REC_M_HIKVISION, REC_LIKELY }, { 0x04EECD, REC_M_HIKVISION, REC_LIKELY },
    { 0x083BC1, REC_M_HIKVISION, REC_LIKELY }, { 0x085411, REC_M_HIKVISION, REC_LIKELY }, { 0x08A189, REC_M_HIKVISION, REC_LIKELY },
    { 0x08CC81, REC_M_HIKVISION, REC_LIKELY }, { 0x0C75D2, REC_M_HIKVISION, REC_LIKELY }, { 0x1012FB, REC_M_HIKVISION, REC_LIKELY },
    { 0x1868CB, REC_M_HIKVISION, REC_LIKELY }, { 0x188025, REC_M_HIKVISION, REC_LIKELY }, { 0x240F9B, REC_M_HIKVISION, REC_LIKELY },
    { 0x2428FD, REC_M_HIKVISION, REC_LIKELY }, { 0x2432AE, REC_M_HIKVISION, REC_LIKELY }, { 0x244845, REC_M_HIKVISION, REC_LIKELY },
    { 0x24B105, REC_M_HIKVISION, REC_LIKELY }, { 0x2857BE, REC_M_HIKVISION, REC_LIKELY }, { 0x2CA59C, REC_M_HIKVISION, REC_LIKELY },
    { 0x340962, REC_M_HIKVISION, REC_LIKELY }, { 0x3C1BF8, REC_M_HIKVISION, REC_LIKELY }, { 0x40ACBF, REC_M_HIKVISION, REC_LIKELY },
    { 0x40B570, REC_M_HIKVISION, REC_LIKELY }, { 0x4419B6, REC_M_HIKVISION, REC_LIKELY }, { 0x4447CC, REC_M_HIKVISION, REC_LIKELY },
    { 0x44A642, REC_M_HIKVISION, REC_LIKELY }, { 0x48785B, REC_M_HIKVISION, REC_LIKELY }, { 0x4C1F86, REC_M_HIKVISION, REC_LIKELY },
    { 0x4C62DF, REC_M_HIKVISION, REC_LIKELY }, { 0x4CBD8F, REC_M_HIKVISION, REC_LIKELY }, { 0x4CF5DC, REC_M_HIKVISION, REC_LIKELY },
    { 0x50E538, REC_M_HIKVISION, REC_LIKELY }, { 0x548C81, REC_M_HIKVISION, REC_LIKELY }, { 0x54C415, REC_M_HIKVISION, REC_LIKELY },
    { 0x5803FB, REC_M_HIKVISION, REC_LIKELY }, { 0x5850ED, REC_M_HIKVISION, REC_LIKELY }, { 0x5C345B, REC_M_HIKVISION, REC_LIKELY },
    { 0x64DB8B, REC_M_HIKVISION, REC_LIKELY }, { 0x686DBC, REC_M_HIKVISION, REC_LIKELY }, { 0x743FC2, REC_M_HIKVISION, REC_LIKELY },
    { 0x80489F, REC_M_HIKVISION, REC_LIKELY }, { 0x807C62, REC_M_HIKVISION, REC_LIKELY }, { 0x80BEAF, REC_M_HIKVISION, REC_LIKELY },
    { 0x80F5AE, REC_M_HIKVISION, REC_LIKELY }, { 0x849459, REC_M_HIKVISION, REC_LIKELY }, { 0x849A40, REC_M_HIKVISION, REC_LIKELY },
    { 0x88DE39, REC_M_HIKVISION, REC_LIKELY }, { 0x8C22D2, REC_M_HIKVISION, REC_LIKELY }, { 0x8CE748, REC_M_HIKVISION, REC_LIKELY },
    { 0x94E1AC, REC_M_HIKVISION, REC_LIKELY }, { 0x988B0A, REC_M_HIKVISION, REC_LIKELY }, { 0x989DE5, REC_M_HIKVISION, REC_LIKELY },
    { 0x98DF82, REC_M_HIKVISION, REC_LIKELY }, { 0x98F112, REC_M_HIKVISION, REC_LIKELY }, { 0xA0FF0C, REC_M_HIKVISION, REC_LIKELY },
    { 0xA41437, REC_M_HIKVISION, REC_LIKELY }, { 0xA42902, REC_M_HIKVISION, REC_LIKELY }, { 0xA44BD9, REC_M_HIKVISION, REC_LIKELY },
    { 0xA4A459, REC_M_HIKVISION, REC_LIKELY }, { 0xA4D5C2, REC_M_HIKVISION, REC_LIKELY }, { 0xACB92F, REC_M_HIKVISION, REC_LIKELY },
    { 0xACCB51, REC_M_HIKVISION, REC_LIKELY }, { 0xB0FF0D, REC_M_HIKVISION, REC_LIKELY }, { 0xB4A382, REC_M_HIKVISION, REC_LIKELY },
    { 0xBC2978, REC_M_HIKVISION, REC_LIKELY }, { 0xBC5E33, REC_M_HIKVISION, REC_LIKELY }, { 0xBC9B5E, REC_M_HIKVISION, REC_LIKELY },
    { 0xBCAD28, REC_M_HIKVISION, REC_LIKELY }, { 0xBCBAC2, REC_M_HIKVISION, REC_LIKELY }, { 0xC0517E, REC_M_HIKVISION, REC_LIKELY },
    { 0xC056E3, REC_M_HIKVISION, REC_LIKELY }, { 0xC06DED, REC_M_HIKVISION, REC_LIKELY }, { 0xC42F90, REC_M_HIKVISION, REC_LIKELY },
    { 0xC8A702, REC_M_HIKVISION, REC_LIKELY }, { 0xCC13F3, REC_M_HIKVISION, REC_LIKELY }, { 0xD4E853, REC_M_HIKVISION, REC_LIKELY },
    { 0xDC07F8, REC_M_HIKVISION, REC_LIKELY }, { 0xDCD26A, REC_M_HIKVISION, REC_LIKELY }, { 0xE0BAAD, REC_M_HIKVISION, REC_LIKELY },
    { 0xE0CA3C, REC_M_HIKVISION, REC_LIKELY }, { 0xE0DF13, REC_M_HIKVISION, REC_LIKELY }, { 0xE4D58B, REC_M_HIKVISION, REC_LIKELY },
    { 0xE8A0ED, REC_M_HIKVISION, REC_LIKELY }, { 0xECA971, REC_M_HIKVISION, REC_LIKELY }, { 0xECC89C, REC_M_HIKVISION, REC_LIKELY },
    { 0xF84DFC, REC_M_HIKVISION, REC_LIKELY }, { 0xFC9FFD, REC_M_HIKVISION, REC_LIKELY },
    { 0x08EDED, REC_M_DAHUA, REC_LIKELY }, { 0x14A78B, REC_M_DAHUA, REC_LIKELY }, { 0x24526A, REC_M_DAHUA, REC_LIKELY },
    { 0x30DDAA, REC_M_DAHUA, REC_LIKELY }, { 0x38AF29, REC_M_DAHUA, REC_LIKELY }, { 0x3CE36B, REC_M_DAHUA, REC_LIKELY },
    { 0x3CEF8C, REC_M_DAHUA, REC_LIKELY }, { 0x401233, REC_M_DAHUA, REC_LIKELY }, { 0x407AA4, REC_M_DAHUA, REC_LIKELY },
    { 0x4C11BF, REC_M_DAHUA, REC_LIKELY }, { 0x4C99E8, REC_M_DAHUA, REC_LIKELY }, { 0x5CF51A, REC_M_DAHUA, REC_LIKELY },
    { 0x64FD29, REC_M_DAHUA, REC_LIKELY }, { 0x6C1C71, REC_M_DAHUA, REC_LIKELY }, { 0x74C929, REC_M_DAHUA, REC_LIKELY },
    { 0x8CE9B4, REC_M_DAHUA, REC_LIKELY }, { 0x9002A9, REC_M_DAHUA, REC_LIKELY }, { 0x98F9CC, REC_M_DAHUA, REC_LIKELY },
    { 0x9C1463, REC_M_DAHUA, REC_LIKELY }, { 0xA0BD1D, REC_M_DAHUA, REC_LIKELY }, { 0xB44C3B, REC_M_DAHUA, REC_LIKELY },
    { 0xBC325F, REC_M_DAHUA, REC_LIKELY }, { 0xC0395A, REC_M_DAHUA, REC_LIKELY }, { 0xC4AAC4, REC_M_DAHUA, REC_LIKELY },
    { 0xD4430E, REC_M_DAHUA, REC_LIKELY }, { 0xE02EFE, REC_M_DAHUA, REC_LIKELY }, { 0xE0508B, REC_M_DAHUA, REC_LIKELY },
    { 0xE4246C, REC_M_DAHUA, REC_LIKELY }, { 0xF4B1C2, REC_M_DAHUA, REC_LIKELY }, { 0xF8CE07, REC_M_DAHUA, REC_LIKELY },
    { 0xFC5F49, REC_M_DAHUA, REC_LIKELY }, { 0xFCB69D, REC_M_DAHUA, REC_LIKELY },
};

// Bluetooth company ids, in the maker's own data.
static const id_t COMPANIES[] = {
    { 0x0D53, REC_M_LUXOTTICA, REC_LIKELY }, { 0x01AB, REC_M_META, REC_LIKELY }, { 0x03C2, REC_M_SNAP, REC_LIKELY },
    { 0x060C, REC_M_VUZIX, REC_LIKELY },     { 0x034D, REC_M_AXON, REC_SURE },   { 0x04EC, REC_M_MOTOROLA, REC_MAYBE },
    { 0x0D5B, REC_M_AXIS, REC_LIKELY },      { 0x0E25, REC_M_HIKVISION, REC_LIKELY }, { 0x0C19, REC_M_ARLO, REC_LIKELY },
    { 0x0870, REC_M_WYZE, REC_MAYBE },       { 0x02F2, REC_M_GOPRO, REC_LIKELY },
    { 0x10D7, REC_M_INSTA360, REC_LIKELY },
};

// 16-bit Bluetooth services.
static const id_t SERVICES[] = {
    { 0xFD5F, REC_M_META, REC_LIKELY },    { 0xFEB7, REC_M_META, REC_LIKELY },    { 0xFEB8, REC_M_META, REC_LIKELY },
    { 0xFE45, REC_M_SNAP, REC_LIKELY },    { 0xFC81, REC_M_AXON, REC_SURE },      { 0xFE6B, REC_M_AXON, REC_SURE },
    { 0xFE6C, REC_M_AXON, REC_SURE },      { 0xFD3A, REC_M_VERKADA, REC_LIKELY }, { 0xFD3B, REC_M_VERKADA, REC_LIKELY },
    { 0xFC2C, REC_M_VERKADA, REC_LIKELY }, { 0xFEA5, REC_M_GOPRO, REC_LIKELY },   { 0xFEA6, REC_M_GOPRO, REC_LIKELY },
};

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

static rec_hit_t look_up(const id_t *t, size_t n, uint32_t id)
{
    for (size_t i = 0; i < n; i++) if (t[i].id == id) return (rec_hit_t){ t[i].maker, t[i].sure };
    return (rec_hit_t){ REC_M_NONE, REC_NONE };
}

static rec_hit_t surer(rec_hit_t a, rec_hit_t b) { return b.sure > a.sure ? b : a; }

static rec_hit_t by_mac(const uint8_t mac[6])
{
    return look_up(OUIS, COUNT(OUIS), (uint32_t)mac[0] << 16 | (uint32_t)mac[1] << 8 | mac[2]);
}

// Flock cameras are reported to call themselves "Flock-" and a few hex digits.
static rec_hit_t by_name(const char *s, size_t n)
{
    static const char FLOCK[] = "flock-";
    size_t k = sizeof(FLOCK) - 1;
    if (!s || n <= k) return (rec_hit_t){ 0 };
    for (size_t i = 0; i < k; i++) if (tolower((unsigned char)s[i]) != FLOCK[i]) return (rec_hit_t){ 0 };
    for (size_t i = k; i < n; i++) if (!isxdigit((unsigned char)s[i])) return (rec_hit_t){ 0 };
    return (rec_hit_t){ REC_M_FLOCK, REC_MAYBE };
}

rec_hit_t rec_ble(const uint8_t mac[6], bool random, const uint8_t *adv, size_t len)
{
    rec_hit_t hit = { 0 };
    if (!random) hit = by_mac(mac);
    for (size_t i = 0; i + 1 < len && adv[i] && i + 1 + adv[i] <= len; i += 1u + adv[i]) {
        uint8_t type = adv[i + 1];
        const uint8_t *v = &adv[i + 2];
        size_t vl = adv[i] - 1u;
        if (type == 0xFF && vl >= 2) {
            hit = surer(hit, look_up(COMPANIES, COUNT(COMPANIES), (uint32_t)(v[0] | v[1] << 8)));
        } else if (type == 0x16 || type == 0x02 || type == 0x03) {   // service data, or a list of services
            for (size_t k = 0; k + 1 < vl && (k == 0 || type != 0x16); k += 2) {
                hit = surer(hit, look_up(SERVICES, COUNT(SERVICES), (uint32_t)(v[k] | v[k + 1] << 8)));
            }
        } else if (type == 0x08 || type == 0x09) {
            hit = surer(hit, by_name((const char *)v, vl));
        }
    }
    return hit;
}

rec_hit_t rec_wifi(const uint8_t mac[6], const char *ssid, size_t ssid_len)
{
    rec_hit_t hit = { 0 };
    if (!(mac[0] & 0x02)) hit = by_mac(mac);
    return surer(hit, by_name(ssid, ssid_len));
}

const char *rec_maker_name(uint8_t m) { return MAKERS[m < REC_M_COUNT ? m : 0].name; }
const char *rec_what(uint8_t m)       { return MAKERS[m < REC_M_COUNT ? m : 0].what; }

const char *rec_sure_name(uint8_t sure)
{
    return sure == REC_SURE ? "sure" : sure == REC_LIKELY ? "likely" : "maybe";
}

bool rec_around(const rec_state_t *s, uint8_t maker, uint32_t now_ms)
{
    const rec_seen_t *r = &s->m[maker];
    return r->sure && now_ms - r->last_ms <= REC_GONE_MS;
}

bool rec_ingest(rec_state_t *s, rec_hit_t hit, uint8_t radio, const uint8_t id[6], int8_t rssi, uint32_t now_ms)
{
    if (!hit.sure || !hit.maker || hit.maker >= REC_M_COUNT) return false;
    rec_seen_t *r = &s->m[hit.maker];
    if (!rec_around(s, hit.maker, now_ms)) *r = (rec_seen_t){ 0 };
    memcpy(r->id, id, 6);
    r->radio = radio;
    r->rssi = rssi;
    r->last_ms = now_ms;
    if (hit.sure > r->sure) r->sure = hit.sure;
    if (r->sure <= r->told) return false;
    r->told = r->sure;
    return true;
}
