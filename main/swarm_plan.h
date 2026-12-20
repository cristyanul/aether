#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Partition the 2.4 GHz Wi-Fi channels across `num_nodes` swarm nodes so the fleet
// collectively covers the band. Writes the channels THIS node (`my_slot`) should
// prioritize into `out` (up to `max`) and returns the count. `num_nodes <= 0` is
// treated as 1; `my_slot` is taken modulo `num_nodes`. With 1 node a slot gets the
// whole band; the busy channels 1/6/11 are split first so small fleets divide the
// high-traffic channels one per node.
int swarm_channel_plan(int my_slot, int num_nodes, uint8_t *out, int max);

#ifdef __cplusplus
}
#endif
