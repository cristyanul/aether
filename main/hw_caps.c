#include "hw_caps.h"

aether_caps_t aether_caps(void)
{
    aether_caps_t c = {
        .wifi        = AETHER_HAS_WIFI,
        .wifi_5g     = AETHER_HAS_WIFI_5G,
        .ble         = AETHER_HAS_BLE,
        .ble_ext_adv = AETHER_BLE_EXT_ADV,
        .ieee154     = AETHER_HAS_154,
        .chip        = CONFIG_IDF_TARGET,
    };
    return c;
}
