#include "ring_tag.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "host/ble_hs.h"
#include "host/ble_store.h"
#include "nimble/nimble_port.h"

#include "ble_companion.h"
#include "ring_core.h"
#include "sentinel_proto.h"
#include "sniff_ble.h"

#define TICK_MS  100
#define QUIET_MS 3000    // the companion ends its own link within this

static const char *TAG = "aether-ring";

// Written by the web page's task while nothing runs, read by the host task afterwards.
static ble_addr_t    s_peer;
static volatile bool s_asked;
static volatile bool s_page;            // the page is open: main task only writes
static volatile uint8_t s_state;        // ring_state_t; written by the host task, and by the main task to start

// The host task's own.
static struct ble_npl_callout s_callout;
static bool     s_ready, s_dialled, s_sent, s_notifies, s_past, s_indicates;
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_from, s_to, s_val, s_cccd;
static uint8_t  s_way;
static uint32_t s_since;
static ble_store_read_fn *s_store_read;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void enter(ring_state_t st)
{
    s_state = st;
    s_since = now_ms();
}

static void end(ring_state_t st)
{
    if (!ring_busy(s_state)) return;
    ESP_LOGW(TAG, "ringing ended: %s", ring_state_name(st));
    if (s_conn != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(s_conn, BLE_ERR_REM_USER_CONN_TERM);
    else if (s_dialled) ble_gap_conn_cancel();
    enter(st);
}

// Answers of a link or an attempt that is over are not for us.
static bool ours(uint16_t conn) { return conn == s_conn && ring_busy(s_state); }

static void try_way(uint8_t way);

static int wrote(uint16_t conn, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *arg)
{
    (void)attr; (void)arg;
    if (!ours(conn)) return 0;
    if (error->status == 0) {
        // One that tells how it goes is waited for; the others play now.
        if (!s_notifies && s_state == RING_ASKING) enter(RING_PLAYING);
    } else if (error->status > BLE_HS_ERR_ATT_BASE && error->status < BLE_HS_ERR_ATT_BASE + 0x100) {
        end(RING_REFUSED);
    } else {
        end(RING_LOST);
    }
    return 0;
}

static void send_start(void)
{
    const ring_way_t *w = &RING_WAY[s_way];
    s_sent = ble_gattc_write_flat(s_conn, s_val, w->start, w->start_len, wrote, NULL) == 0;
    if (!s_sent) end(RING_LOST);
}

static int subscribed(uint16_t conn, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *arg)
{
    (void)attr; (void)arg;
    if (!ours(conn)) return 0;
    s_notifies = error->status == 0;   // without its answers it can still play
    send_start();
    return 0;
}

static int dsc_found(uint16_t conn, const struct ble_gatt_error *error, uint16_t chr,
                     const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)chr; (void)arg;
    if (!ours(conn)) return 0;
    if (error->status == 0) {
        // Everything up to the end of the service is listed: another characteristic's descriptors too.
        uint16_t u = ble_uuid_u16(&dsc->uuid.u);
        if (u == BLE_ATT_UUID_CHARACTERISTIC) s_past = true;
        else if (u == BLE_GATT_DSC_CLT_CFG_UUID16 && !s_past && !s_cccd) s_cccd = dsc->handle;
        return 0;
    }
    if (error->status != BLE_HS_EDONE) { end(RING_LOST); return 0; }
    if (!s_cccd) { send_start(); return 0; }
    uint8_t on[2] = { s_indicates ? 2 : 1, 0 };
    if (ble_gattc_write_flat(conn, s_cccd, on, sizeof(on), subscribed, NULL) != 0) end(RING_LOST);
    return 0;
}

static int chr_found(uint16_t conn, const struct ble_gatt_error *error, const struct ble_gatt_chr *chr, void *arg)
{
    (void)arg;
    if (!ours(conn)) return 0;
    if (error->status == 0) {
        if (!s_val) {
            s_val = chr->val_handle;
            s_indicates = chr->properties & BLE_GATT_CHR_PROP_INDICATE;
        }
        return 0;
    }
    if (error->status != BLE_HS_EDONE) { end(RING_LOST); return 0; }
    if (!s_val) try_way(s_way + 1);
    else if (!RING_WAY[s_way].answers || s_val >= s_to) send_start();
    else if (ble_gattc_disc_all_dscs(conn, s_val, s_to, dsc_found, NULL) != 0) end(RING_LOST);
    return 0;
}

static int svc_found(uint16_t conn, const struct ble_gatt_error *error, const struct ble_gatt_svc *svc, void *arg)
{
    (void)arg;
    if (!ours(conn)) return 0;
    if (error->status == 0) {
        if (!s_from) { s_from = svc->start_handle; s_to = svc->end_handle; }
        return 0;
    }
    if (error->status != BLE_HS_EDONE) { end(RING_LOST); return 0; }
    if (!s_from) { try_way(s_way + 1); return 0; }
    ble_uuid_any_t u;
    ble_uuid_init_from_buf(&u, RING_WAY[s_way].chr, 16);
    if (ble_gattc_disc_chrs_by_uuid(conn, s_from, s_to, &u.u, chr_found, NULL) != 0) end(RING_LOST);
    return 0;
}

static void try_way(uint8_t way)
{
    if (way >= RING_WAYS) { end(RING_UNSUPPORTED); return; }
    s_way = way;
    s_from = s_to = s_val = s_cccd = 0;
    s_past = s_notifies = s_indicates = false;
    ble_uuid_any_t u;
    ble_uuid_init_from_buf(&u, RING_WAY[way].svc, RING_WAY[way].svc_len);
    if (ble_gattc_disc_svc_by_uuid(s_conn, &u.u, svc_found, NULL) != 0) end(RING_LOST);
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        s_dialled = false;
        if (!s_page) sniff_ble_start();
        if (event->connect.status != 0) {
            end(RING_NOT_FOUND);
            break;
        }
        s_conn = event->connect.conn_handle;
        if (!ring_busy(s_state)) {   // given up in the meantime
            ble_gap_terminate(s_conn, BLE_ERR_REM_USER_CONN_TERM);
            break;
        }
        enter(RING_ASKING);
        try_way(0);
        break;

    case BLE_GAP_EVENT_DISCONNECT: {
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        int why = event->disconnect.reason;
        bool by_tag = why == BLE_HS_HCI_ERR(BLE_ERR_REM_USER_CONN_TERM);
        // An AirTag gives no answers: it closes the link when it has played.
        end(by_tag && (s_state == RING_PLAYING || (s_sent && !s_notifies)) ? RING_DONE : RING_LOST);
        break;
    }

    case BLE_GAP_EVENT_NOTIFY_RX: {
        if (!ours(event->notify_rx.conn_handle) || event->notify_rx.attr_handle != s_val) break;
        uint8_t msg[16];
        uint16_t n = 0;
        ble_hs_mbuf_to_flat(event->notify_rx.om, msg, sizeof(msg), &n);   // cut to our size when longer
        ring_state_t st = ring_answer(&RING_WAY[s_way], (ring_state_t)s_state, msg, n);
        if (!ring_busy(st)) end(st);
        else if (st != s_state) enter(st);
        break;
    }

    default:
        break;
    }
    return 0;
}

static void dial(void)
{
    // Connecting needs the scan off, and so does setting the address: a new one each time, never our own.
    sniff_ble_stop();
    s_sent = false;
    ble_addr_t me;
    int rc = ble_hs_id_gen_rnd(0, &me);
    if (rc == 0) rc = ble_hs_id_set_rnd(me.val);
    if (rc == 0) rc = ble_gap_connect(BLE_OWN_ADDR_RANDOM, &s_peer, RING_CONNECT_MS, NULL, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "could not connect: %d", rc);
        if (!s_page) sniff_ble_start();
        end(RING_LOST);
        return;
    }
    s_dialled = true;
    s_since = now_ms();
}

static void tick(struct ble_npl_event *ev)
{
    (void)ev;
    if (!ring_busy(s_state)) return;
    uint32_t in = now_ms() - s_since;
    if (s_page) {
        end(s_state == RING_PLAYING ? RING_DONE : RING_LOST);
    } else if (s_state == RING_CONNECTING && !s_dialled) {
        if (s_conn == BLE_HS_CONN_HANDLE_NONE && ble_companion_idle()) dial();
        else if (in > QUIET_MS) end(RING_LOST);
    } else if (s_state == RING_ASKING && in > RING_ASK_MS) {
        end(RING_LOST);
    } else if (s_state == RING_PLAYING && in > RING_PLAY_MS) {
        end(RING_DONE);    // it took the request; it only did not say that it has finished
    }
    ble_npl_callout_reset(&s_callout, ble_npl_time_ms_to_ticks32(TICK_MS));
}

// A tag can ask for pairing, and as the side that dialled NimBLE would start it, with the companion's PIN: a
// fake tag could work the PIN out and stay as a paired phone. An error other than "no keys" for its address
// makes NimBLE ignore the request.
static int store_read(int type, const union ble_store_key *key, union ble_store_value *value)
{
    if (type == BLE_STORE_OBJ_TYPE_PEER_SEC && (ring_busy(s_state) || s_conn != BLE_HS_CONN_HANDLE_NONE) &&
        ble_addr_cmp(&key->sec.peer_addr, &s_peer) == 0) return BLE_HS_EREJECT;
    return s_store_read(type, key, value);
}

void ring_tag_init(void)
{
    s_store_read = ble_hs_cfg.store_read_cb;
    if (!s_store_read) return;   // no bond store: nothing could be paired, but nothing was checked either
    ble_hs_cfg.store_read_cb = store_read;
    ble_npl_callout_init(&s_callout, nimble_port_get_dflt_eventq(), tick, NULL);
    s_ready = true;
}

bool ring_tag_ask(const uint8_t id[6], bool random_addr)
{
    if (!s_ready || ring_busy(s_state) || s_conn != BLE_HS_CONN_HANDLE_NONE) return false;
    s_peer.type = random_addr ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC;
    sentinel_mac_swap(id, s_peer.val);
    s_state = RING_NONE;
    s_asked = true;
    return true;
}

void ring_tag_forget(void) { s_asked = false; }

bool ring_tag_step(void)
{
    s_page = false;
    if (s_asked) {
        s_asked = false;
        s_since = now_ms();
        s_state = RING_CONNECTING;
        ble_npl_callout_reset(&s_callout, ble_npl_time_ms_to_ticks32(TICK_MS));
    }
    return ring_busy(s_state);
}

void ring_tag_cut(void) { s_page = true; }   // the next tick ends it

bool ring_tag_busy(void) { return ring_busy(s_state); }
const char *ring_tag_state(void) { return s_asked ? "asked" : ring_state_name(s_state); }
