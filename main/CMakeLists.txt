idf_component_register(
    SRCS
        "aether_main.c"
        "config.c"
        "hw_caps.c"
        "chan_plan.c"
        "status_led.c"
        "decoys_ble.c"
        "decoys_154.c"
        "decoys_wifi.c"
        "decoys_awdl.c"
        "decoys_thread.c"
        "profiles.c"
        "maintenance.c"
        "web_core.c"
        "swarm.c"
        "detect_core.c"
        "detector.c"
        "jam_core.c"
        "jam_detect.c"
        "event_log.c"
        "events.c"
        "fingerprint.c"
        "persona.c"
        "swarm_plan.c"
        "locate.c"
        "alert_core.c"
        "remote_alert.c"
        "tracker_id.c"
        "sniff_wifi.c"
        "sniff_ble.c"
        "sentinel_proto.c"
        "own_decoys.c"
        "sdr_tx_core.c"
        "lte_guard.c"
        "airtime_arb.c"
        "sentinel_uart.c"
        "drone_detect.c"
        "tech_sensor.c"
        "world_sensor.c"
        "pcap_ring.c"
        "pcap_capture.c"
        "ble_companion.c"
    INCLUDE_DIRS "."
    REQUIRES bt nvs_flash esp_driver_gpio esp_driver_uart led_strip
             esp_wifi esp_event esp_netif esp_http_server esp_http_client app_update
             littlefs mbedtls json
)

# 802.15.4 (Zigbee/Thread) exists only on some targets (C6, C5). Require the
# component only there so the firmware still builds on Wi-Fi/BLE-only chips.
if(CONFIG_SOC_IEEE802154_SUPPORTED)
    idf_component_optional_requires(PRIVATE ieee802154)
endif()

littlefs_create_partition_image(ui ../webui FLASH_IN_PROJECT)
