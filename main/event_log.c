// Pure ring-buffer forensic event log. No FreeRTOS, no esp_*/NVS — compiles
// host-side for unit tests (see test/event_log_test.c). The firmware wrapper
// (events.c) owns persistence (NVS) and the clock (boot counter + uptime).
#include "event_log.h"
#include "detect_core.h"   // dc_tracker_t
#include "drone_detect.h"  // drone_src_name
#include "recorder_id.h"
#include <stdio.h>
#include <string.h>

void evlog_init(evlog_t *l)
{
    memset(l, 0, sizeof(*l));
}

bool evlog_fakeable(uint8_t kind)
{
    return kind == EVLOG_DRONE || kind == EVLOG_ROGUE_AP || kind == EVLOG_RECORDER;
}

// Ring index of the entry `age` places after the oldest.
static int slot(const evlog_t *l, int age)
{
    return (l->head - l->count + age + 2 * EVLOG_CAP) % EVLOG_CAP;
}

// Remove the oldest entries of this kind until one more fits under the cap. A log stored by older
// firmware may hold many more than the cap.
static void make_room(evlog_t *l, uint8_t kind)
{
    for (;;) {
        int n = 0, oldest = 0;
        for (int i = l->count - 1; i >= 0; i--) {
            if (l->e[slot(l, i)].kind == kind) { oldest = i; n++; }
        }
        if (n < EVLOG_FAKEABLE_CAP) return;
        for (int i = oldest; i + 1 < l->count; i++) l->e[slot(l, i)] = l->e[slot(l, i + 1)];
        l->head = (uint8_t)((l->head + EVLOG_CAP - 1) % EVLOG_CAP);
        l->count--;
    }
}

void evlog_append(evlog_t *l, const evlog_entry_t *e)
{
    if (evlog_fakeable(e->kind)) make_room(l, e->kind);
    l->e[l->head] = *e;
    l->head = (uint8_t)((l->head + 1) % EVLOG_CAP);
    if (l->count < EVLOG_CAP) l->count++;   // saturate; head wrap overwrites oldest
}

int evlog_read(const evlog_t *l, evlog_entry_t *out, int max)
{
    int n = 0;
    for (int i = 0; i < l->count && n < max; i++) {
        // Walk back from the most recently written slot (head - 1).
        int idx = (l->head - 1 - i + 2 * EVLOG_CAP) % EVLOG_CAP;
        out[n++] = l->e[idx];
    }
    return n;
}

int evlog_count(const evlog_t *l)
{
    return l->count;
}

bool evlog_rate_ok(evlog_rate_t *r, uint32_t now_ms)
{
    uint32_t back = (now_ms - r->last_ms) / EVLOG_RATE_REFILL_MS;
    if (back >= (uint32_t)(EVLOG_RATE_BURST - r->tokens)) {   // full: the next refill counts from here
        r->tokens = EVLOG_RATE_BURST;
        r->last_ms = now_ms;
    } else {
        r->tokens += (uint8_t)back;
        r->last_ms += back * EVLOG_RATE_REFILL_MS;
    }
    if (!r->tokens) { r->dropped++; return false; }
    r->tokens--;
    return true;
}

const char *evlog_kind_name(uint8_t k)
{
    switch (k) {
        case EVLOG_JAM:          return "jam";
        case EVLOG_FOLLOWER:     return "follower";
        case EVLOG_KIND_ALERT:   return "kind_alert";
        case EVLOG_BOOT:         return "boot";
        case EVLOG_CELL_ANOMALY: return "cell_anomaly";
        case EVLOG_DRONE:        return "drone";
        case EVLOG_ROGUE_AP:     return "rogue_ap";
        case EVLOG_RECORDER:     return "recorder";
        default:                 return "none";
    }
}

const char *evlog_tracker_name(uint8_t k)
{
    switch (k) {
        case DC_TRK_APPLE_FINDMY: return "Apple Find My";
        case DC_TRK_SAMSUNG:      return "Samsung tag";
        case DC_TRK_TILE:         return "Tile";
        case DC_TRK_GOOGLE_FMDN:  return "Google Find My";
        case DC_TRK_CHIPOLO:      return "Chipolo";
        case DC_TRK_OTHER:        return "Other tracker";
        default:                  return "device";
    }
}

#define PUT(...) do { \
        int k_ = snprintf(buf + o, n - o, __VA_ARGS__); \
        if (k_ < 0 || (size_t)k_ >= n - o) return -1; \
        o += (size_t)k_; \
    } while (0)

int evlog_format_json(const evlog_entry_t *e, char *buf, size_t n)
{
    size_t o = 0;
    PUT("{\"kind\":\"%s\",\"boot\":%u,\"uptime_min\":%u",
        evlog_kind_name(e->kind), (unsigned)e->boot, (unsigned)e->uptime_min);
    switch (e->kind) {
        case EVLOG_JAM:
            PUT(",\"band\":%u,\"peak\":%d,\"rate\":%u,\"dur\":%u", (unsigned)e->d.jam.band,
                e->d.jam.peak_energy, (unsigned)e->d.jam.peak_rate, (unsigned)e->d.jam.duration_s);
            break;
        case EVLOG_FOLLOWER:
            PUT(",\"radio\":%u,\"tracker\":\"%s\",\"rssi\":%d,\"minutes\":%u", (unsigned)e->d.follower.radio,
                evlog_tracker_name(e->d.follower.tracker_kind), e->d.follower.rssi, (unsigned)e->d.follower.minutes);
            break;
        case EVLOG_KIND_ALERT:
            PUT(",\"tracker\":\"%s\",\"present\":%u,\"baseline\":%u",
                evlog_tracker_name(e->d.kind_alert.tracker_kind),
                (unsigned)e->d.kind_alert.present, (unsigned)e->d.kind_alert.baseline);
            break;
        case EVLOG_CELL_ANOMALY:
            PUT(",\"band\":%u,\"flags\":%u,\"pci\":%u,\"sig_x10\":%d", (unsigned)e->d.cell.band,
                (unsigned)e->d.cell.flags, (unsigned)e->d.cell.pci, e->d.cell.sig_x10);
            break;
        case EVLOG_DRONE:
            PUT(",\"src\":\"%s\",\"rssi\":%d,\"freq\":%u",
                drone_src_name(e->d.drone.src), e->d.drone.rssi, (unsigned)e->d.drone.freq_mhz);
            break;
        case EVLOG_ROGUE_AP:
            PUT(",\"ch\":%u,\"rssi\":%d,\"ssid\":\"", (unsigned)e->d.rogue_ap.channel, e->d.rogue_ap.rssi);
            for (size_t i = 0; i < sizeof(e->d.rogue_ap.ssid) && e->d.rogue_ap.ssid[i]; i++) {
                unsigned char c = (unsigned char)e->d.rogue_ap.ssid[i];
                if (c < 0x20 || c > 0x7E || c == '"' || c == '\\') PUT("\\u%04x", c);
                else PUT("%c", c);
            }
            PUT("\"");
            break;
        case EVLOG_RECORDER:
            PUT(",\"maker\":\"%s\",\"what\":\"%s\",\"sure\":\"%s\",\"rssi\":%d", rec_maker_name(e->d.recorder.maker),
                rec_what(e->d.recorder.maker), rec_sure_name(e->d.recorder.sure), e->d.recorder.rssi);
            break;
        default: break;
    }
    PUT("}");
    return (int)o;
}
