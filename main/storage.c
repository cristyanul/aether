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
    };
    // Formatting erases the logs, so only for a file system that fails to mount twice. Any other error
    // (no memory, no partition) says nothing about what is stored.
    esp_err_t err = esp_vfs_littlefs_register(&conf);
    if (err == ESP_FAIL) err = esp_vfs_littlefs_register(&conf);
    if (err == ESP_FAIL) {
        ESP_LOGW(TAG, "LittleFS does not mount; formatting");
        err = esp_littlefs_format(conf.partition_label);
        if (err == ESP_OK) err = esp_vfs_littlefs_register(&conf);
    }
    if (err != ESP_OK) ESP_LOGE(TAG, "LittleFS mount failed: %s; no event files", esp_err_to_name(err));
}

void storage_remove_old_page(void)
{
    // The page is part of the app image now: give an updated device the space back.
    remove("/littlefs/index.html");
    remove("/littlefs/app.css");
    remove("/littlefs/app.js");
}
