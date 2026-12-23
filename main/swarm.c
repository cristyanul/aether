#include "swarm.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "nvs.h"
#include "config.h"
#include "airtime_arb.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "mbedtls/md.h"
#include <string.h>
#include <stddef.h>

static const char *TAG = "aether-swarm";
static QueueHandle_t s_swarm_queue = NULL;   // personas (decoy sharing)
static QueueHandle_t s_threat_queue = NULL;  // peer threat reports
static QueueHandle_t s_intel_queue = NULL;   // peer drone/jam/cell intel
static volatile uint32_t s_peer_intel_count = 0;
static const uint8_t broadcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Anti-replay counters for OUR outbound frames (see swarm.h). boot_id is loaded
// from NVS and bumped once per boot so the pair is monotonic across reboots; seq
// increments per broadcast within a boot.
#define SWARM_NS      "aether-swm"
#define SWARM_BOOTKEY "boot"
static uint32_t s_boot_id;
static uint32_t s_seq;

// Per-sender highest (boot_id, seq) seen, to reject replays. Only authenticated
// frames reach this table, so an attacker without the key cannot populate/evict it.
#define SWARM_REPLAY_MAX 16
typedef struct {
    uint8_t  mac[6];
    uint8_t  used;
    uint32_t boot_id;
    uint32_t seq;
    uint32_t lru;     // clock-free recency for eviction
} replay_ent_t;
static replay_ent_t s_replay[SWARM_REPLAY_MAX];
static uint32_t s_lru;

// Constant-time equality — no early-out on the first differing byte.
static bool ct_eq(const uint8_t *a, const uint8_t *b, size_t n)
{
    uint8_t d = 0;
    for (size_t i = 0; i < n; i++) d |= (uint8_t)(a[i] ^ b[i]);
    return d == 0;
}

// Accept `mac`'s (boot_id, seq) only if strictly newer than the last we recorded;
// update the table. Rejects replays and stale reorders. First contact is adopted.
static bool replay_ok(const uint8_t mac[6], uint32_t boot_id, uint32_t seq)
{
    uint32_t now = ++s_lru;
    int free_i = -1, lru_i = 0;
    for (int i = 0; i < SWARM_REPLAY_MAX; i++) {
        if (s_replay[i].used && memcmp(s_replay[i].mac, mac, 6) == 0) {
            replay_ent_t *e = &s_replay[i];
            if (boot_id < e->boot_id || (boot_id == e->boot_id && seq <= e->seq))
                return false;                    // replay / stale reorder
            e->boot_id = boot_id; e->seq = seq; e->lru = now;
            return true;
        }
        if (!s_replay[i].used && free_i < 0) free_i = i;
        if (s_replay[i].lru < s_replay[lru_i].lru) lru_i = i;
    }
    replay_ent_t *e = &s_replay[free_i >= 0 ? free_i : lru_i];
    e->used = 1; memcpy(e->mac, mac, 6);
    e->boot_id = boot_id; e->seq = seq; e->lru = now;
    return true;
}

// Load + bump the persistent boot counter once (anti-replay monotonicity across reboots).
static void load_boot_id(void)
{
    nvs_handle_t h;
    if (nvs_open(SWARM_NS, NVS_READWRITE, &h) != ESP_OK) { s_boot_id = 1; return; }
    s_boot_id = 0;
    nvs_get_u32(h, SWARM_BOOTKEY, &s_boot_id);
    s_boot_id++;
    nvs_set_u32(h, SWARM_BOOTKEY, s_boot_id);
    nvs_commit(h);
    nvs_close(h);
}

// The shared fleet secret authenticating swarm frames lives in config (NVS) so
// it can be re-keyed at runtime from the web UI without a source edit + reflash;
// its compile-time default is in config.c (SWARM_KEY_DEFAULT). ESP-NOW broadcast
// frames cannot be link-encrypted, so authenticity is enforced at the application
// layer with a keyed HMAC tag over each message.

// Truncated HMAC-SHA256 over a message's authenticated region (everything before
// its trailing auth field — pass auth_off = offsetof(struct, auth)). Both ends
// compute over the same fixed-size prefix, so it is deterministic as long as
// senders zero-initialize. Works for any swarm message type.
// Returns false on any computation failure so callers fail CLOSED (drop the frame)
// rather than falling back to a predictable all-zero tag an attacker could match.
static bool swarm_hmac(const void *msg, size_t auth_off, uint8_t out[8])
{
    uint8_t full[32];
    const uint8_t *key = config_get()->swarm_key;
    const mbedtls_md_info_t *info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (info == NULL ||
        mbedtls_md_hmac(info, key, AETHER_SWARM_KEY_LEN,
                        (const uint8_t *)msg, auth_off, full) != 0) {
        return false;
    }
    memcpy(out, full, 8);
    return true;
}

// ESP-NOW invokes this from the Wi-Fi task (NOT an ISR). Drop frames while
// swarm is disabled, that fail the magic/type checks, or that fail HMAC auth —
// so foreign or spoofed personas never reach the decoy loop.
static void swarm_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len)
{
    if (!config_get()->swarm_enabled) {
        return;
    }
    if (len < 5) {
        return; // too short to carry the common magic+type header
    }

    // Both message types share a {magic(4), type(1)} header; dispatch on it.
    uint32_t magic;
    memcpy(&magic, data, sizeof(magic));
    if (magic != SWARM_PROTO_MAGIC) {
        return;
    }
    uint8_t type = data[4];

    if (type == SWARM_MSG_WIFI_PROBE && len == (int)sizeof(swarm_persona_t)) {
        swarm_persona_t persona;
        memcpy(&persona, data, sizeof(persona));
        uint8_t expect[8];
        if (!swarm_hmac(&persona, offsetof(swarm_persona_t, auth), expect)) return;
        if (!ct_eq(expect, persona.auth, 8)) return;          // spoofed or corrupted
        if (!replay_ok(recv_info->src_addr, persona.boot_id, persona.seq)) return; // replayed
        if (s_swarm_queue) xQueueSend(s_swarm_queue, &persona, 0);
    } else if (type == SWARM_MSG_THREAT && len == (int)sizeof(swarm_threat_t)) {
        swarm_threat_t threat;
        memcpy(&threat, data, sizeof(threat));
        uint8_t expect[8];
        if (!swarm_hmac(&threat, offsetof(swarm_threat_t, auth), expect)) return;
        if (!ct_eq(expect, threat.auth, 8)) return;
        if (!replay_ok(recv_info->src_addr, threat.boot_id, threat.seq)) return;
        if (s_threat_queue) xQueueSend(s_threat_queue, &threat, 0);
    } else if (type == SWARM_MSG_INTEL && len == (int)sizeof(swarm_intel_t)) {
        swarm_intel_t intel;
        memcpy(&intel, data, sizeof(intel));
        uint8_t expect[8];
        if (!swarm_hmac(&intel, offsetof(swarm_intel_t, auth), expect)) return;
        if (!ct_eq(expect, intel.auth, 8)) return;
        if (!replay_ok(recv_info->src_addr, intel.boot_id, intel.seq)) return;
        __atomic_fetch_add(&s_peer_intel_count, 1, __ATOMIC_RELAXED);
        if (s_intel_queue) xQueueSend(s_intel_queue, &intel, 0);
    }
}

// What lasts from boot: the boot counter and the queues.
static void prepare(void)
{
    load_boot_id();
    // The compile-time default fleet key is public (it's in the open-source repo),
    // so a fleet still on it can be impersonated by anyone who read the source.
    // Warn loudly; operators must set a per-fleet key in the web UI before relying
    // on swarm authenticity. (Also surfaced via swarm_using_default_key().)
    if (config_swarm_key_is_default()) {
        ESP_LOGW(TAG, "swarm fleet key is the built-in DEFAULT — set a per-fleet key "
                      "in the web UI before enabling swarm on more than a test bench");
    }

    s_swarm_queue = xQueueCreate(20, sizeof(swarm_persona_t));
    s_threat_queue = xQueueCreate(10, sizeof(swarm_threat_t));
    s_intel_queue = xQueueCreate(12, sizeof(swarm_intel_t));
}

// ESP-NOW comes up regardless of the current swarm_enabled setting. The transport is
// cheap to keep up and idle; swarm_broadcast_persona / swarm_recv_cb gate on
// swarm_enabled, so the toggle works live from the web UI without a reboot.
void swarm_init(void)
{
    static bool prepared = false;
    if (!prepared) {
        prepared = true;
        prepare();
    }
    if (!s_swarm_queue || !s_threat_queue || !s_intel_queue) {
        ESP_LOGE(TAG, "swarm queue alloc failed; swarm off");
        return;
    }

    esp_now_peer_info_t peer_info = {0};
    memcpy(peer_info.peer_addr, broadcast_mac, 6);
    peer_info.channel = 0;      // send on the current channel; we park on
    peer_info.ifidx   = WIFI_IF_STA; // SWARM_CHANNEL during the rendezvous window
    peer_info.encrypt = false;  // broadcast can't be encrypted; HMAC auth instead

    esp_err_t err = esp_now_init();
    if (err == ESP_OK) err = esp_now_register_recv_cb(swarm_recv_cb);
    if (err == ESP_OK) err = esp_now_add_peer(&peer_info);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW failed: %s; swarm off", esp_err_to_name(err));
        swarm_transport_stop();
        return;
    }

    ESP_LOGI(TAG, "Swarm ESP-NOW ready on Wi-Fi STA (rendezvous ch %d, active when enabled)",
             SWARM_CHANNEL);
}

void swarm_transport_stop(void)
{
    (void)esp_now_deinit();   // fails only when it is not up
    // Personas heard before the pause are stale by the time it ends.
    if (s_swarm_queue) xQueueReset(s_swarm_queue);
}

// Every broadcast leaves through here: Silent posture transmits nothing on its own.
static esp_err_t swarm_send(const void *msg, size_t len)
{
    if (config_get()->posture == POSTURE_SILENT_SENSOR) return ESP_OK;
    return esp_now_send(broadcast_mac, (const uint8_t *)msg, len);
}

void swarm_broadcast_persona(swarm_persona_t *persona)
{
    if (!config_get()->swarm_enabled) {
        return;
    }

    persona->magic   = SWARM_PROTO_MAGIC;
    persona->boot_id = s_boot_id;
    persona->seq     = __atomic_add_fetch(&s_seq, 1, __ATOMIC_RELAXED); // unique across tasks
    if (!swarm_hmac(persona, offsetof(swarm_persona_t, auth), persona->auth)) {
        return; // never send an unauthenticated frame
    }

    esp_err_t err = swarm_send(persona, sizeof(*persona));
    if (err != ESP_OK) {
        // Debug only: the queue may be full or the RF busy.
        ESP_LOGD(TAG, "Swarm broadcast failed: %d", err);
    }
}

bool swarm_receive_persona(swarm_persona_t *out_persona)
{
    if (!s_swarm_queue) return false;
    return xQueueReceive(s_swarm_queue, out_persona, 0) == pdTRUE;
}

void swarm_broadcast_threat(swarm_threat_t *threat)
{
    if (!config_get()->swarm_enabled) {
        return;
    }
    threat->magic   = SWARM_PROTO_MAGIC;
    threat->type    = SWARM_MSG_THREAT;
    threat->boot_id = s_boot_id;
    threat->seq     = __atomic_add_fetch(&s_seq, 1, __ATOMIC_RELAXED); // unique across tasks
    if (!swarm_hmac(threat, offsetof(swarm_threat_t, auth), threat->auth)) {
        return; // never send an unauthenticated frame
    }

    esp_err_t err = swarm_send(threat, sizeof(*threat));
    if (err != ESP_OK) {
        ESP_LOGD(TAG, "Swarm threat broadcast failed: %d", err);
    }
}

bool swarm_receive_threat(swarm_threat_t *out_threat)
{
    if (!s_threat_queue) return false;
    return xQueueReceive(s_threat_queue, out_threat, 0) == pdTRUE;
}

void swarm_broadcast_intel(swarm_intel_t *intel)
{
    if (!config_get()->swarm_enabled || !intel) return;
    intel->magic   = SWARM_PROTO_MAGIC;
    intel->type    = SWARM_MSG_INTEL;
    intel->boot_id = s_boot_id;
    intel->seq     = __atomic_add_fetch(&s_seq, 1, __ATOMIC_RELAXED);
    if (!swarm_hmac(intel, offsetof(swarm_intel_t, auth), intel->auth)) return;
    esp_err_t err = swarm_send(intel, sizeof(*intel));
    if (err != ESP_OK) ESP_LOGD(TAG, "Swarm intel broadcast failed: %d", err);
}

bool swarm_receive_intel(swarm_intel_t *out_intel)
{
    if (!s_intel_queue) return false;
    return xQueueReceive(s_intel_queue, out_intel, 0) == pdTRUE;
}

uint32_t swarm_peer_intel_count(void)
{
    return s_peer_intel_count;
}

bool swarm_using_default_key(void)
{
    return config_swarm_key_is_default();
}

// Fleet size from the replay roster (one entry per distinct authenticated peer).
int swarm_node_count(void)
{
    int n = 1;   // self
    for (int i = 0; i < SWARM_REPLAY_MAX; i++) if (s_replay[i].used) n++;
    return n;
}

// Our rank among the peer MACs — a deterministic-ish slot each node computes from
// the shared sorted MAC order. Best-effort: peer sets may differ slightly.
int swarm_my_slot(void)
{
    uint8_t my[6];
    if (esp_wifi_get_mac(WIFI_IF_STA, my) != ESP_OK) return 0;
    int slot = 0;
    for (int i = 0; i < SWARM_REPLAY_MAX; i++)
        if (s_replay[i].used && memcmp(s_replay[i].mac, my, 6) < 0) slot++;
    return slot;
}
