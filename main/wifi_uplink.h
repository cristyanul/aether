// The station side of the radio: joins the user's alert network for a few seconds and gives the radio back.
//
// Who else uses Wi-Fi, and what a session does about each:
//   sniffer (promiscuous mode, sniff_wifi.c)         off, then as before; the channel too
//   decoys (set_channel, 80211_tx, decoys_wifi.c)    paused, then resumed
//   swarm (ESP-NOW, swarm.c)                         swarm_transport_stop, then swarm_init
//   web UI (stop, AP mode, AP config, maintenance.c) holds the radio; the two never run together
//   main loop (power save, reads for its log)        untouched
// Jam verdicts pause too: nothing is measured over Wi-Fi meanwhile. Bluetooth goes on.
//
// Nothing here was tried on a radio.
#pragma once

#include <stdbool.h>
#include <stdint.h>

void wifi_uplink_init(void);                 // once, after Wi-Fi has started
// Joins the configured network, only if its beacon was heard in the last minute, so that its name is never
// called out where it is not. True once an IP address arrived; on false everything is as before.
bool wifi_uplink_open(uint32_t timeout_ms);
void wifi_uplink_close(void);                // leaves it and resumes sniffing and hopping
void wifi_uplink_hold(bool hold);            // web UI: aborts a running session and keeps the radio; main task only

bool wifi_uplink_held(void);
uint32_t wifi_uplink_held_at_ms(void);       // when the current or last hold began
bool wifi_uplink_ok(void);                   // the session is up and connected
bool wifi_uplink_aborted(void);              // the web UI ended the last session, or kept it from starting
bool wifi_uplink_tried(void);                // the last open took the radio from sensing
// Leaves the network if the session is still busy after `ms`, so that a slow server cannot keep it; 0 cancels.
void wifi_uplink_limit(uint32_t ms);
