// The LittleFS partition: the event log files. The web page is part of the app image.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// Mounts /littlefs, formatting a partition that does not mount. Call before events_start.
void storage_init(void);

// Removes the web page older firmware kept here. Call once the running image is confirmed.
void storage_remove_old_page(void);

#ifdef __cplusplus
}
#endif
