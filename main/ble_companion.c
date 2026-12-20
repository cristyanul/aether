// ble_companion.c — Minimal NimBLE GATT companion service.
//
// Custom 128-bit UUIDs:
//   Service: 7a650001-3f2b-4c9a-9e10-aether000001 (hex bytes below)
//   Status : ...0002 (Read)  -> [posture, threats, jammed, drones, lte_anomaly]
//   Posture: ...0003 (Read/Write 1 byte 0..3)

#include "ble_companion.h"

#include <string.h>

#include "esp_log.h"
#include "host/ble_hs.h"
#include "services/gatt/ble_svc_gatt.h"

#include "config.h"
#include "detector.h"
#include "jam_detect.h"
#include "sentinel_uart.h"
#include "world_sensor.h"

static const char *TAG = "aether-gatt";

static const ble_uuid128_t s_svc_uuid =
    BLE_UUID128_INIT(0x01, 0x00, 0xee, 0xae, 0x10, 0x9e, 0x9a, 0x4c,
                     0x2b, 0x3f, 0x01, 0x00, 0x65, 0x7a, 0xae, 0x01);

static const ble_uuid128_t s_status_uuid =
    BLE_UUID128_INIT(0x02, 0x00, 0xee, 0xae, 0x10, 0x9e, 0x9a, 0x4c,
                     0x2b, 0x3f, 0x01, 0x00, 0x65, 0x7a, 0xae, 0x01);

static const ble_uuid128_t s_posture_uuid =
    BLE_UUID128_INIT(0x03, 0x00, 0xee, 0xae, 0x10, 0x9e, 0x9a, 0x4c,
                     0x2b, 0x3f, 0x01, 0x00, 0x65, 0x7a, 0xae, 0x01);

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
    int rc = os_mbuf_append(ctxt->om, pkt, sizeof(pkt));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int posture_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        aether_cfg_t cfg;
        config_snapshot(&cfg);
        int rc = os_mbuf_append(ctxt->om, &cfg.posture, 1);
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t val = 0;
        uint16_t len = 0;
        int rc = ble_hs_mbuf_to_flat(ctxt->om, &val, 1, &len);
        if (rc != 0 || len != 1 || val > 3) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        aether_cfg_t cfg;
        config_snapshot(&cfg);
        cfg.posture = val;
        config_apply_and_save(&cfg);
        ESP_LOGI(TAG, "posture updated via BLE GATT -> %u", (unsigned)val);
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_chr_def s_chrs[] = {
    {
        .uuid      = &s_status_uuid.u,
        .access_cb = status_access,
        .flags     = BLE_GATT_CHR_F_READ,
    },
    {
        .uuid      = &s_posture_uuid.u,
        .access_cb = posture_access,
        .flags     = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE,
    },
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

void ble_companion_init(void)
{
    ble_svc_gatt_init();
    int rc = ble_gatts_count_cfg(s_svcs);
    if (rc == 0) rc = ble_gatts_add_svcs(s_svcs);
    if (rc != 0) {
        ESP_LOGW(TAG, "BLE GATT companion init failed: %d", rc);
    } else {
        ESP_LOGI(TAG, "BLE GATT companion service registered");
    }
}
