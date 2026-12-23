// Makes a tag play its sound (ring_core.h): the Bluetooth side. Asked for on the web page and run once that is
// closed, because the page takes the radio. This transmits in every posture, Silent too: only on request.
// Not tried on a radio or with a tag.
#pragma once
#include <stdbool.h>
#include <stdint.h>

void ring_tag_init(void);                                    // before the NimBLE host task starts, after the bond store
bool ring_tag_ask(const uint8_t id[6], bool random_addr);    // id in frame order; false: the last one is still ending
void ring_tag_forget(void);  // what was asked for and has not begun
bool ring_tag_step(void);    // from the main task with the page closed; true: at work
void ring_tag_cut(void);     // from the main task: the page was opened
bool ring_tag_busy(void);    // the phone companion leaves the one link free
const char *ring_tag_state(void);    // "none", "asked", or ring_state_name
