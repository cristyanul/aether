// Bluetooth glue of the phone companion. Everything with state runs in the NimBLE host task: the BLE task
// and other callers only set a flag or queue an event, so there is no lock to get wrong.
//
// Pairing: the PIN is set as NimBLE's static passkey, which makes every pairing a PIN entry, whatever the
// phone says it can show or type. Without that a phone claiming neither gets "Just Works", and with it our
// identity key, without ever knowing the PIN.
//
// Privacy: a fixed address or a name would mark the wearer. Outside pairing mode the advertisement has
// neither, and its address is a resolvable private one that only paired phones can recognise.
//
// Radio cost to the scan, estimated and not measured: an advertisement per second is about 0.2 % of the
// air; a connection at the phone's usual 30 ms interval a few percent, so it is slowed to 405..495 ms
// (about 0.2 %) once the phone has had 30 s to discover the service. The scan is not stopped for either.
#include "ble_companion.h"

#include "sdkconfig.h"

#if defined(CONFIG_BT_NIMBLE_EXT_ADV) && CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES >= 2

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "mbedtls/aes.h"
#include "nimble/nimble_port.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "companion_core.h"
#include "config.h"
#include "detector.h"
#include "jam_detect.h"
#include "sentinel_uart.h"
#include "world_sensor.h"

void ble_store_config_init(void);   // NimBLE's NVS store; no public header declares it

static const char *TAG = "aether-gatt";

#define INSTANCE   (CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES - 1)   // the decoys use the others
#define ADV_ITVL   1600                                           // 1000 ms in 0.625 ms units
#define ADV_NAME   "Aether"

#define UUID128(n) BLE_UUID128_INIT(n, 0x00, 0xee, 0xae, 0x10, 0x9e, 0x9a, 0x4c, \
                                    0x2b, 0x3f, 0x01, 0x00, 0x65, 0x7a, 0xae, 0x01)
static const ble_uuid128_t s_svc_uuid     = UUID128(0x01);
static const ble_uuid128_t s_status_uuid  = UUID128(0x02);
static const ble_uuid128_t s_posture_uuid = UUID128(0x03);
static const ble_uuid128_t s_alert_uuid   = UUID128(0x04);

// Set by other tasks.
static volatile bool s_on, s_page_open, s_pair_asked, s_forget_asked;
static char s_msg[160] = "no alert since Aether started";
static portMUX_TYPE s_msg_mux = portMUX_INITIALIZER_UNLOCKED;
// Read by other tasks.
static volatile comp_mode_t s_mode;
static volatile uint8_t s_phones;

static bool s_ready;
static struct ble_npl_event s_tick_ev, s_notify_ev;
static SemaphoreHandle_t s_ticked;
static uint16_t s_alert_handle;

// The NimBLE host task's own.
static comp_t      s_comp;
static bool        s_held;        // the instance is ours
static comp_mode_t s_adv;         // what is on the air, COMP_OFF when nothing is
static uint8_t     s_addr[6];
static comp_mode_t s_addr_mode;   // what the address was made for, COMP_OFF when none
static uint32_t    s_rotate_ms;
static uint16_t    s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint32_t    s_conn_ms;
static bool        s_known, s_authed, s_slowed;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------- GATT

static int reply(struct ble_gatt_access_ctxt *ctxt, const void *data, uint16_t len)
{
    return os_mbuf_append(ctxt->om, data, len) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int status_access(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) return BLE_ATT_ERR_READ_NOT_PERMITTED;

    aether_cfg_t cfg;
    config_snapshot(&cfg);
    uint8_t pkt[5] = {
        cfg.posture,
        (uint8_t)(detector_threat_count() > 255 ? 255 : detector_threat_count()),
        jam_detect_alert() ? 1u : 0u,
        world_sensor_drone_active() ? 1u : 0u,
        sentinel_lte_anomaly() ? 1u : 0u,
    };
    return reply(ctxt, pkt, sizeof(pkt));
}

static int posture_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        aether_cfg_t cfg;
        config_snapshot(&cfg);
        return reply(ctxt, &cfg.posture, 1);
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t val = 0;
        uint16_t len = 0;
        int rc = ble_hs_mbuf_to_flat(ctxt->om, &val, 1, &len);
        if (rc != 0 || len != 1 || val > 3) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        aether_cfg_t cfg;
        config_snapshot(&cfg);
        cfg.posture = val;
        esp_err_t err = config_apply_and_save(&cfg);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "posture set over BLE but not saved: %s", esp_err_to_name(err));
            return BLE_ATT_ERR_UNLIKELY;
        }
        ESP_LOGI(TAG, "posture updated via BLE GATT -> %u", (unsigned)val);
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static int alert_access(uint16_t conn_handle, uint16_t attr_handle,
                        struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) return BLE_ATT_ERR_READ_NOT_PERMITTED;
    char msg[sizeof(s_msg)];
    portENTER_CRITICAL(&s_msg_mux);
    memcpy(msg, s_msg, sizeof(msg));
    portEXIT_CRITICAL(&s_msg_mux);
    return reply(ctxt, msg, strnlen(msg, sizeof(msg)));
}

#define F_READ  (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN)
#define F_WRITE (BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN)
#define F_SUB   (BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC | BLE_GATT_CHR_F_NOTIFY_INDICATE_AUTHEN)

static const struct ble_gatt_chr_def s_chrs[] = {
    { .uuid = &s_status_uuid.u,  .access_cb = status_access,  .flags = F_READ },
    { .uuid = &s_posture_uuid.u, .access_cb = posture_access, .flags = F_READ | F_WRITE },
    { .uuid = &s_alert_uuid.u,   .access_cb = alert_access,   .flags = F_READ | F_SUB,
      .val_handle = &s_alert_handle },
    { 0 },
};

static const struct ble_gatt_svc_def s_svcs[] = {
    {
        .type            = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid            = &s_svc_uuid.u,
        .characteristics = s_chrs,
    },
    { 0 },
};

// ---------------------------------------------------------------- bonds

static bool bond_of(const ble_addr_t *peer, struct ble_store_value_sec *sec)
{
    struct ble_store_key_sec key = { .peer_addr = *peer };
    return ble_store_read_peer_sec(&key, sec) == 0;
}

static int bonded_peers(ble_addr_t peers[CONFIG_BT_NIMBLE_MAX_BONDS])
{
    int n = 0;
    return ble_store_util_bonded_peers(peers, &n, CONFIG_BT_NIMBLE_MAX_BONDS) == 0 ? n : 0;
}

// With CONFIG_BT_NIMBLE_SMP_ID_RESET the last one to go takes our identity key with it, so that a removed
// phone cannot recognise Aether's address any more.
static void forget_all(void)
{
    ble_addr_t peers[CONFIG_BT_NIMBLE_MAX_BONDS];
    int n = bonded_peers(peers);
    for (int i = 0; i < n; i++) {
        int rc = ble_gap_unpair(&peers[i]);
        if (rc != 0) ESP_LOGW(TAG, "a paired phone was not removed: %d", rc);
    }
    s_addr_mode = COMP_OFF;
}

// ---------------------------------------------------------------- advertising

static int gap_event(struct ble_gap_event *event, void *arg);

static bool aes_block(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    mbedtls_aes_context aes;
    mbedtls_aes_init(&aes);
    bool ok = mbedtls_aes_setkey_enc(&aes, key, 128) == 0 &&
              mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, in, out) == 0;
    mbedtls_aes_free(&aes);
    return ok;
}

static void adv_stop(void)
{
    // Removed, not only stopped: the next owner of the instance inherits no data or address.
    ble_gap_ext_adv_stop(INSTANCE);
    ble_gap_ext_adv_remove(INSTANCE);
    s_adv = COMP_OFF;
}

static int adv_data(const struct ble_hs_adv_fields *fields,
                    int (*set)(uint8_t instance, struct os_mbuf *data))
{
    uint8_t buf[BLE_HS_ADV_MAX_SZ];
    uint8_t len = 0;
    int rc = ble_hs_adv_set_fields(fields, buf, &len, sizeof(buf));
    if (rc != 0) return rc;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(buf, len);
    return om ? set(INSTANCE, om) : BLE_HS_ENOMEM;   // set consumes om
}

static bool adv_start(comp_mode_t mode)
{
    // A new address for each mode, or the named one of pairing mode would give away the nameless one.
    if (s_addr_mode != mode || (int32_t)(now_ms() - s_rotate_ms) >= 0) {
        uint8_t irk[16];
        if (ble_gap_read_local_irk(irk) != 0 || !comp_rpa(irk, esp_random(), aes_block, s_addr)) return false;
        s_addr_mode = mode;
        s_rotate_ms = comp_next_rotation(now_ms(), esp_random());
    }

    struct ble_gap_ext_adv_params p = {
        .legacy_pdu    = 1,
        .connectable   = 1,
        .scannable     = 1,
        .own_addr_type = BLE_OWN_ADDR_RANDOM,
        .primary_phy   = BLE_HCI_LE_PHY_1M,
        .secondary_phy = BLE_HCI_LE_PHY_1M,
        .sid           = INSTANCE,
        .itvl_min      = ADV_ITVL,
        .itvl_max      = ADV_ITVL,
        .tx_power      = 127,   // no preference
    };
    ble_addr_t addr = { .type = BLE_ADDR_RANDOM };
    memcpy(addr.val, s_addr, sizeof(addr.val));
    int rc = ble_gap_ext_adv_configure(INSTANCE, &p, NULL, gap_event, NULL);
    if (rc == 0) rc = ble_gap_ext_adv_set_addr(INSTANCE, &addr);

    bool pairing = mode == COMP_PAIRING;
    struct ble_hs_adv_fields fields = { 0 };
    // Outside pairing: the flags an iPhone sends, and nothing else.
    fields.flags = pairing ? BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP : 0x1a;
    if (pairing) {
        fields.uuids128 = &s_svc_uuid;
        fields.num_uuids128 = 1;
        fields.uuids128_is_complete = 1;
    }
    if (rc == 0) rc = adv_data(&fields, ble_gap_ext_adv_set_data);
    if (rc == 0 && pairing) {
        struct ble_hs_adv_fields name = { .name = (const uint8_t *)ADV_NAME, .name_len = strlen(ADV_NAME),
                                          .name_is_complete = 1 };
        rc = adv_data(&name, ble_gap_ext_adv_rsp_set_data);
    }
    if (rc == 0) rc = ble_gap_ext_adv_start(INSTANCE, 0, 0);
    if (rc != 0) ESP_LOGW(TAG, "companion advertising failed: %d", rc);
    return rc == 0;
}

// ---------------------------------------------------------------- the link

#if !defined(CONFIG_BT_NIMBLE_STATIC_PASSKEY) || defined(CONFIG_BT_NIMBLE_SM_LEGACY)
#error "the companion needs CONFIG_BT_NIMBLE_STATIC_PASSKEY=y and CONFIG_BT_NIMBLE_SM_LEGACY=n: see sdkconfig.defaults"
#endif

// Before any pairing request can arrive.
static void set_pairing_rules(void)
{
    ble_sm_configure_static_passkey(config_get()->companion_pin, true);
    ble_hs_cfg.sm_sec_lvl = s_comp.pairing ? 0 : 1;   // 1: NimBLE refuses every pairing request
}

static void drop(uint16_t conn_handle) { ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM); }

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    struct ble_gap_conn_desc desc;
    struct ble_store_value_sec sec;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        s_adv = COMP_OFF;
        if (event->connect.status != 0) break;
        s_conn = event->connect.conn_handle;
        s_conn_ms = now_ms();
        s_authed = s_slowed = false;
        // The controller has resolved a paired phone's private address to the one in the bond.
        s_known = ble_gap_conn_find(s_conn, &desc) == 0 && bond_of(&desc.peer_id_addr, &sec) &&
                  sec.authenticated;
        if (!s_known) comp_try(&s_comp);   // counted unless it ends up paired; nothing outside pairing mode
        set_pairing_rules();
        if (!s_known && !s_comp.pairing) {
            drop(s_conn);
            break;
        }
        ble_svc_gap_device_name_set(ADV_NAME);   // empty for anybody else
        ble_gap_security_initiate(s_conn);       // a new phone asks for the PIN, a paired one encrypts
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:   // also when a change of the bonds stopped it
        s_adv = COMP_OFF;
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        comp_tried(&s_comp, false);
        ble_svc_gap_device_name_set("");
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        break;

    case BLE_GAP_EVENT_PASSKEY_ACTION:
        // NimBLE types the static PIN itself. What reaches us is another method (out of band).
        drop(event->passkey.conn_handle);
        break;

    case BLE_GAP_EVENT_ENC_CHANGE:
        if (event->enc_change.status == 0 && ble_gap_conn_find(event->enc_change.conn_handle, &desc) == 0 &&
            desc.sec_state.encrypted && desc.sec_state.authenticated) {
            s_authed = s_known = true;
            comp_tried(&s_comp, true);
        } else if (event->enc_change.status != 0) {
            comp_tried(&s_comp, false);
        }
        break;

    case BLE_GAP_EVENT_PARING_COMPLETE:
        if (event->pairing_complete.status != 0) comp_tried(&s_comp, false);
        break;

    case BLE_GAP_EVENT_REPEAT_PAIRING:
        // A phone that lost its bond pairs again, but only in pairing mode.
        if (s_comp.pairing && ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
            comp_try(&s_comp);
            ble_store_util_delete_peer(&desc.peer_id_addr);
            return BLE_GAP_REPEAT_PAIRING_RETRY;
        }
        return BLE_GAP_REPEAT_PAIRING_IGNORE;

    default:
        break;
    }
    return 0;
}

// ---------------------------------------------------------------- the host task

static void tick_on_host(struct ble_npl_event *ev)
{
    (void)ev;
    if (s_forget_asked) {
        s_forget_asked = false;
        forget_all();
    }
    if (s_pair_asked) {
        s_pair_asked = false;
        comp_arm(&s_comp);
    }
    ble_addr_t peers[CONFIG_BT_NIMBLE_MAX_BONDS];
    s_phones = (uint8_t)bonded_peers(peers);
    bool connected = s_conn != BLE_HS_CONN_HANDLE_NONE;
    s_mode = comp_step(&s_comp, s_on, s_page_open, connected, s_phones, now_ms());

    if (comp_take_new_pin(&s_comp)) {
        aether_cfg_t cfg;
        config_snapshot(&cfg);
        cfg.companion_pin = config_new_pin();
        if (config_apply_and_save(&cfg) != ESP_OK) ESP_LOGW(TAG, "the new PIN was not saved");
        else ESP_LOGW(TAG, "a wrong PIN was tried: new PIN on the web page");
    }

    set_pairing_rules();

    if (connected) {
        comp_link_t link = s_on ? comp_link(&s_comp, s_known, s_authed, now_ms() - s_conn_ms) : COMP_LINK_DROP;
        if (link == COMP_LINK_DROP) {
            drop(s_conn);
        } else if (link == COMP_LINK_SLOW && !s_slowed) {
            // 405..495 ms, no latency, 6 s supervision: within what iOS accepts from an accessory.
            struct ble_gap_upd_params slow = { .itvl_min = 324, .itvl_max = 396, .supervision_timeout = 600 };
            s_slowed = ble_gap_update_params(s_conn, &slow) == 0;
        }
    }

    comp_mode_t want = s_mode == COMP_ADVERTISING || s_mode == COMP_PAIRING ? s_mode : COMP_OFF;
    bool due = s_adv != COMP_OFF && (int32_t)(now_ms() - s_rotate_ms) >= 0;
    if (s_on) {
        if (!s_held || s_adv != want || due) {
            adv_stop();
            s_held = true;
            if (want != COMP_OFF && adv_start(want)) s_adv = want;
        }
    } else if (s_held) {
        adv_stop();
        s_held = false;
    }
    xSemaphoreGive(s_ticked);
}

static void notify_on_host(struct ble_npl_event *ev)
{
    (void)ev;
    // For a paired phone that is away NimBLE remembers this, and notifies it when it is back.
    ble_gatts_chr_updated(s_alert_handle);
}

// ---------------------------------------------------------------- other tasks

void ble_companion_init(void)
{
    // Bonds and our identity key live in NVS; the key must be there before the host syncs.
    ble_store_config_init();
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;   // a fifth phone replaces the oldest
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_DISPLAY_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_sc_only = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_svc_gap_device_name_set("");
    ble_svc_gatt_init();
    int rc = ble_gatts_count_cfg(s_svcs);
    if (rc == 0) rc = ble_gatts_add_svcs(s_svcs);
    s_ticked = xSemaphoreCreateBinary();
    if (rc != 0 || !s_ticked) {
        ESP_LOGW(TAG, "BLE GATT companion init failed: %d", rc);
        return;
    }
    ble_npl_event_init(&s_tick_ev, tick_on_host, NULL);
    ble_npl_event_init(&s_notify_ev, notify_on_host, NULL);
    s_ready = true;
}

bool ble_companion_supported(void) { return true; }
bool ble_companion_wanted(void)    { return s_on; }

void ble_companion_tick(void)
{
    if (!s_ready) return;
    static uint32_t last_ms;
    bool on = config_get()->companion_ble_enabled;
    if (on == s_on && now_ms() - last_ms < 250) return;
    last_ms = now_ms();
    s_on = on;
    // Waited for: the decoys may use the instance again as soon as this returns.
    xSemaphoreTake(s_ticked, 0);
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_tick_ev);
    xSemaphoreTake(s_ticked, pdMS_TO_TICKS(1000));
}

void ble_companion_notify(const char *msg)
{
    if (!s_ready) return;
    portENTER_CRITICAL(&s_msg_mux);
    strlcpy(s_msg, msg, sizeof(s_msg));
    portEXIT_CRITICAL(&s_msg_mux);
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_notify_ev);
}

void ble_companion_set_page_open(bool open) { s_page_open = open; }
void ble_companion_pair(void)               { s_pair_asked = true; }
void ble_companion_forget_all(void)         { s_forget_asked = true; }
const char *ble_companion_state(void)       { return comp_mode_name(s_mode); }
unsigned ble_companion_phones(void)         { return s_phones; }

#else   // one advertising instance: the decoys need it

void ble_companion_init(void) {}
bool ble_companion_supported(void) { return false; }
bool ble_companion_wanted(void) { return false; }
void ble_companion_tick(void) {}
void ble_companion_notify(const char *msg) { (void)msg; }
void ble_companion_set_page_open(bool open) { (void)open; }
void ble_companion_pair(void) {}
void ble_companion_forget_all(void) {}
const char *ble_companion_state(void) { return "off"; }
unsigned ble_companion_phones(void) { return 0; }

#endif
