// Web UI: Wi-Fi SoftAP + HTTP server for live config editing and OTA
// firmware upload. Can be toggled on/off dynamically.
#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Configures the SoftAP interface and starts the HTTP server. False when the access point
// or the server could not be started: the device is then back to sensing.
bool webui_start(void);

// Stops the HTTP server and brings down the SoftAP.
void webui_stop(void);

// True once after the page asked to close; polled by the main loop.
bool webui_close_requested(void);

#ifdef __cplusplus
}
#endif
