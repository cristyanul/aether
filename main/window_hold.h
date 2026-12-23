// Pure arithmetic for the learning windows, host-tested. While the web page is open the C6 hears nothing,
// so an open window stands still.
#pragma once
#include <stdint.h>

// The new end of a window that did not run between `since_ms` and `now_ms`; one already over stays over.
static inline uint32_t window_held(uint32_t until_ms, uint32_t since_ms, uint32_t now_ms)
{
    return (int32_t)(until_ms - since_ms) > 0 ? until_ms + (now_ms - since_ms) : until_ms;
}
