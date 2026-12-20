// Pure swarm channel-coverage planner. No FreeRTOS/esp_* — host-tested (see
// test/swarm_plan_test.c). swarm.c supplies node count + this node's slot from the
// authenticated-peer roster; decoys_wifi.c biases sniffer dwell toward the plan.
#include "swarm_plan.h"

// Priority-ordered: the busy non-overlapping channels first, so small fleets split
// 1/6/11 one per node before spreading over the rest of the band.
static const uint8_t CHAN_ORDER[] = {1, 6, 11, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13};
#define NCHAN ((int)(sizeof(CHAN_ORDER) / sizeof(CHAN_ORDER[0])))

int swarm_channel_plan(int my_slot, int num_nodes, uint8_t *out, int max)
{
    if (num_nodes < 1) num_nodes = 1;
    int slot = ((my_slot % num_nodes) + num_nodes) % num_nodes;   // normalize (handles negatives)
    int n = 0;
    for (int i = 0; i < NCHAN && n < max; i++) {
        if (i % num_nodes == slot) out[n++] = CHAN_ORDER[i];
    }
    return n;
}
