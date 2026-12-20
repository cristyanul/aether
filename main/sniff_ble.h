#pragma once
#ifdef __cplusplus
extern "C" {
#endif
void sniff_ble_start(void);  // call after NimBLE host sync
void sniff_ble_stop(void);   // pause BLE observer (e.g. during SoftAP maintenance)
#ifdef __cplusplus
}
#endif
