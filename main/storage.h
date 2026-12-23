// The LittleFS partition: the event log files. The web page is part of the app image.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// Mounts /littlefs, formatting a partition that does not mount. Call before events_start.
void storage_init(void);

#ifdef __cplusplus
}
#endif
