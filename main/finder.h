// Thread-safe owner of find_core.h.
#pragma once
#include "find_core.h"

void     finder_ask(uint8_t radio, const uint8_t id[6], uint8_t channel);   // find_ask
void     finder_cancel(void);
void     finder_page(bool open);          // from the main task: closing the page starts the search, opening ends it
void     finder_heard(uint8_t radio, const uint8_t id[6], int8_t rssi, uint8_t channel);   // from any task
void     finder_moved(const uint8_t id[6]);   // find_moved
bool     finder_running(void);
uint16_t finder_blink_ms(void);           // find_blink_ms
uint8_t  finder_channel(void);            // the Wi-Fi channel worth staying on, 0 none
find_t   finder_get(uint32_t *silent_s);  // for the page; seconds since it was heard last
