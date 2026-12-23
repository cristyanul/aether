// The phone companion: a GATT service a paired phone reads status from, sets the posture with and gets
// alerts from. Needs a second advertising instance, so boards with only one have none. Decisions and the
// private address are in companion_core.h. Not tried on a radio or with a phone.
//
//   Service    01ae7a65-0001-3f2b-4c9a-9e10aeee0001
//   Status     ...0002  read: [posture, threats, jammed, drones, lte_anomaly]
//   Posture    ...0003  read/write, 1 byte 0..3
//   Last alert ...0004  read/notify, text "#7 ... (12 min ago)". A paired phone is notified of each of the
//                       last 4 alerts once, also after being away; kept in RAM.
// Every one needs an authenticated (PIN paired) link.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void ble_companion_init(void);        // GATT, security, bond storage; before the NimBLE host task starts
bool ble_companion_supported(void);   // this build has an instance for it
bool ble_companion_wanted(void);      // enabled and supported: the decoys leave the last instance alone
void ble_companion_tick(void);        // starts or stops advertising to match the config; from the BLE task
void ble_companion_notify(uint8_t kind, const char *msg);   // alert_kind_t; keeps the alert and notifies a paired subscriber; any task

void ble_companion_set_page_open(bool open);   // pairing mode waits until the web page is closed
void ble_companion_pair(void);                 // "Pair a phone": 5 minutes from the closing of the page
bool ble_companion_forget_all(void);           // removes every bond; waits, and true once none is left
// "off", "no_phone", "pairing", "advertising", "connected", or "failed": enabled and could not start.
const char *ble_companion_state(void);
// How the last pairing mode ended: "", "paired", "timeout", "pins", "unsaved", "stopped"; and how long ago.
const char *ble_companion_pair_end(uint32_t *age_s);
bool ble_companion_idle(void);                 // nothing on the air and no link; host task only
bool ble_companion_linked(void);               // a paired phone is connected
unsigned ble_companion_phones(void);           // bonded phones

#ifdef __cplusplus
}
#endif
