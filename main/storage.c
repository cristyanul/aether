#include "storage.h"
#include "esp_littlefs.h"
#include "esp_log.h"
#include <stdio.h>

static const char *TAG = "aether-fs";

void storage_init(void)
{
    esp_vfs_littlefs_conf_t conf = {
        .base_path = "/littlefs",
        .partition_label = "ui",   // the name the partition table of devices in the field has
        .format_if_mount_failed = true,
    };
    esp_err_t err = esp_vfs_littlefs_register(&conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LittleFS mount failed: %s; no event files", esp_err_to_name(err));
        return;
    }
    // The page was stored here before it moved into the app image: give an updated device the space back.
    remove("/littlefs/index.html");
    remove("/littlefs/app.css");
    remove("/littlefs/app.js");
}
