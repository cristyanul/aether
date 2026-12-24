#include "sniff_ble.h"
#include "detector.h"
#include "tracker_id.h"
#include "config.h"
#include "fingerprint.h"
#include "sdr_tx_core.h"
#include "sentinel_proto.h"
#include "sentinel_uart.h"
#include "world_sensor.h"
#include "finder.h"
#include "nearby.h"
#include "esp_log.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include <string.h>

static const char *TAG = "aether-snble";
static volatile bool s_stopped;   // on purpose, by sniff_ble_stop
#define WATCH_MS 5000
static void start_scan(bool log);

static int gap_event(struct ble_gap_event *event, void *arg)
{
    const ble_addr_t *addr;
    int8_t rssi;
    const uint8_t *data;
    uint8_t len;
    // A change of the bonds (a phone pairs or is removed) makes NimBLE stop the scan, and it stays stopped.
    if (event->type == BLE_GAP_EVENT_DISC_COMPLETE) {
        // start_scan, not sniff_ble_start: that would undo a stop that just came in from another task.
        if (event->disc_complete.reason == BLE_HS_EPREEMPTED && !s_stopped) {
            start_scan(true);
            if (s_stopped) ble_gap_disc_cancel();
        }
        return 0;
    }
#if defined(CONFIG_BT_NIMBLE_EXT_ADV)
    // Extended-advertising builds deliver scan results as EXT_DISC events.
    if (event->type != BLE_GAP_EVENT_EXT_DISC) return 0;
    const struct ble_gap_ext_disc_desc *d = &event->ext_disc;
#else
    if (event->type != BLE_GAP_EVENT_DISC) return 0;
    const struct ble_gap_disc_desc *d = &event->disc;
#endif
    addr = &d->addr;
    rssi = d->rssi;
    data = d->data;
    len  = d->length_data;

    if (sentinel_is_own_decoy(addr->val)) return 0;  // our S3's decoy, not somebody else's device
    // An identity type means the controller resolved a bonded phone's private address: the wearer's own,
    // which would otherwise be the most persistent follower of all.
    if (addr->type == BLE_ADDR_PUBLIC_ID || addr->type == BLE_ADDR_RANDOM_ID) return 0;

    uint8_t mac[6];   // in frame order, as for Wi-Fi: the maker's bytes first
    sentinel_mac_swap(addr->val, mac);

    // Intercept S3↔C6 symbiosis frames before polluting follower/world/drone tables.
    if (len > 0 && data) {
        uint16_t b_seq = 0;
        uint8_t  b_gain = 0, b_flags = 0;
        if (sdr_tx_parse_bistatic_ad(data, len, &b_seq, &b_gain, &b_flags)) {
            sentinel_on_bistatic_pilot(b_seq, b_gain, rssi);
            return 0;
        }
        if (sdr_tx_is_selftest_rid(data, len)) {
            if (sentinel_on_selftest_rid(rssi)) return 0;
        }
        world_sensor_on_ble(mac, addr->type == BLE_ADDR_RANDOM, rssi, data, len);
    }

    finder_heard(DC_RADIO_BLE, mac, rssi, 37);
    nearby_ble(mac, rssi, data, len);
    if (!config_get()->detect_enabled) return 0;  // detection toggled off — drop

    dc_sighting_t s = {0};
    s.radio = DC_RADIO_BLE;
    memcpy(s.id, mac, 6);
    s.rssi = rssi;
    s.channel = 37;
    // Private (resolvable or not) addresses change; static random ones have both top bits set.
    s.rotating = addr->type == BLE_ADDR_RANDOM && (addr->val[5] & 0xC0) != 0xC0;
    s.random_addr = addr->type == BLE_ADDR_RANDOM;
    if (len > 0 && data) {
        uint8_t tid = tracker_identify(data, len);
        s.tracker_kind = tid & TRK_KIND_MASK;
        s.separated    = (tid & TRK_F_SEPARATED) ? 1 : 0;
        s.fp = fp_ble(data, len);
    }
    detector_report_sighting(&s);
    return 0;
}

// Whatever ended the scan or kept it from starting, it is not left off. Runs in the NimBLE host task.
static void watch(struct ble_npl_event *ev)
{
    static struct ble_npl_callout callout;
    static uint32_t logged_ms;
    if (!ev) {   // the first call only arms the timer
        ble_npl_callout_init(&callout, nimble_port_get_dflt_eventq(), watch, NULL);
    } else if (!s_stopped && !ble_gap_disc_active()) {
        uint32_t now = esp_log_timestamp();
        bool log = !logged_ms || now - logged_ms >= 60000;
        if (log) {
            logged_ms = now;
            ESP_LOGW(TAG, "BLE observer scan was not running: starting it");
        }
        start_scan(log);
        if (s_stopped) ble_gap_disc_cancel();   // stopped on purpose meanwhile
    }
    ble_npl_callout_reset(&callout, ble_npl_time_ms_to_ticks32(WATCH_MS));
}

void sniff_ble_start(void)
{
    static bool watched;
    s_stopped = false;
    if (!watched) {
        watched = true;
        watch(NULL);
    }
    start_scan(true);
}

static void start_scan(bool log)
{
    // Scan with the controller's PUBLIC address (always present) so we don't
    // depend on a host random address being configured.
    int rc;
#if defined(CONFIG_BT_NIMBLE_EXT_ADV)
    // The decoy runs the controller in extended-advertising mode, so the legacy
    // ble_gap_disc() is rejected (HCI 0x12, Invalid Command Parameters). Use the
    // extended scan API instead.
    struct ble_gap_ext_disc_params uncoded = {
        .itvl    = 0x00A0,    // 100 ms scan interval (0.625 ms units)
        .window  = 0x0028,    // 25 ms scan window (40% total BLE duty w/ Coded PHY)
        .passive = 1,         // listen only, no scan requests
    };
    struct ble_gap_ext_disc_params coded = {
        .itvl    = 0x00A0,    // 100 ms scan interval
        .window  = 0x0018,    // 15 ms scan window (BLE 5 Long-Range Coded PHY for RemoteID)
        .passive = 1,
    };
    rc = ble_gap_ext_disc(BLE_OWN_ADDR_PUBLIC,
                          0,     // duration: forever
                          0,     // period: continuous
                          0,     // filter_duplicates: off (want repeats)
                          0,     // filter_policy: no whitelist
                          0,     // limited: no
                          &uncoded, &coded, gap_event, NULL);
    if (rc == 0) {
        if (log) ESP_LOGW(TAG, "BLE observer scan started (passive, uncoded + Coded PHY)");
        return;
    }
    if (log) ESP_LOGW(TAG, "BLE Coded PHY scan rc=%d — falling back to uncoded only", rc);
    rc = ble_gap_ext_disc(BLE_OWN_ADDR_PUBLIC,
                          0, 0, 0, 0, 0,
                          &uncoded, NULL, gap_event, NULL);
#else
    struct ble_gap_disc_params p = {0};
    p.passive = 1;
    p.itvl = 0x00A0;
    p.window = 0x0030;
    p.filter_duplicates = 0;
    rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, BLE_HS_FOREVER, &p, gap_event, NULL);
#endif
    if (!log) return;
    if (rc != 0) ESP_LOGE(TAG, "BLE observer scan start failed rc=%d", rc);
    else ESP_LOGW(TAG, "BLE observer scan started (passive)");
}

void sniff_ble_stop(void)
{
    s_stopped = true;
    int rc = ble_gap_disc_cancel();
    if (rc == 0) ESP_LOGI(TAG, "BLE observer scan paused");
}
