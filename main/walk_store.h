// walk_store.h — writes a walk recording (walk_rec.h) to flash while the web page is closed.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "walk_rec.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WALK_PATH  "/littlefs/walk.bin"
#define WALK_LIMIT (384u * 1024u)   // of the 512 KB partition; the two event logs need up to 64 KB

void walk_store_arm(bool on);      // record from the next time the web UI closes
// Opened: stop and flush, done on return. Closed: start when armed; the main loop says so once the radio
// tests are over.
void walk_store_ui(bool open);
// Waits two ticks at most for another producer, never for flash; drops while the writer is behind.
void walk_store_put(const walk_rec_t *r);
// Not 0 while recording, and another value for each recording: a core writes its start state when it changes.
uint32_t walk_store_session(void);
void walk_store_status(uint32_t *bytes, uint32_t *dropped, bool *armed, bool *running);
// Why the last recording ended by itself, "full" or "error", or did not start, "memory"; else "".
const char *walk_store_end(void);
bool walk_store_delete(void);      // false while recording, or when the file stayed

#ifdef __cplusplus
}
#endif
