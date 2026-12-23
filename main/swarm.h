#pragma once
#include <stdint.h>
#include <stdbool.h>

#define SWARM_MSG_WIFI_PROBE 0x01
#define SWARM_MSG_THREAT     0x02
#define SWARM_MSG_INTEL      0x03

#define SWARM_INTEL_DRONE    1
#define SWARM_INTEL_JAM      2
#define SWARM_INTEL_CELL     3

// Protocol magic ("SPL5"). Bump when the wire format changes; rejects stray /
// mismatched frames early. Bumped from "SPL4" for SWARM_MSG_INTEL sharing.
#define SWARM_PROTO_MAGIC 0x53504C35u

// Fixed rendezvous channel for ESP-NOW persona exchange. The single radio can
// only be on one channel at a time, so swarm members periodically park here to
// broadcast / receive — otherwise frames almost never land, because both ends
// are busy hopping channels to flood probes.
#define SWARM_CHANNEL 6

// Anti-replay: (boot_id, seq) is a per-sender monotonically-increasing pair that
// lives inside the authenticated region. boot_id is persisted in NVS and bumped
// once per boot; seq increments per broadcast. A receiver tracks the highest pair
// seen per source MAC and rejects any frame that is not strictly newer, so a
// captured (still validly-HMAC'd) broadcast cannot be replayed.
typedef struct {
    uint32_t magic;       // SWARM_PROTO_MAGIC
    uint8_t  type;        // SWARM_MSG_*
    uint8_t  mac[6];      // fake device MAC to reproduce
    uint8_t  channel;     // channel the fake should appear on (1..13)
    uint8_t  ssid_len;    // 0 = wildcard (broadcast) probe
    char     ssid[32];    // directed-probe SSID (first ssid_len bytes)
    uint8_t  is_directed; // non-zero if ssid is meaningful
    uint8_t  profile;     // vendor fingerprint index (keeps fakes consistent)
    uint32_t boot_id;     // sender's NVS-backed boot counter (anti-replay)
    uint32_t seq;         // sender's per-broadcast counter (anti-replay)
    uint8_t  auth[8];     // truncated HMAC-SHA256 over the preceding fields
} __attribute__((packed)) swarm_persona_t;

// A follower confirmed by one node, shared so peers corroborate it across
// vantage points. Same authenticated-broadcast scheme as the persona: a
// truncated HMAC over the preceding fields gates out foreign/spoofed reports.
typedef struct {
    uint32_t magic;        // SWARM_PROTO_MAGIC
    uint8_t  type;         // SWARM_MSG_THREAT
    uint8_t  tracker_kind; // dc_tracker_t (0 = unknown)
    int8_t   rssi;         // last RSSI at the reporting node
    uint8_t  id[6];        // follower MAC
    uint16_t fp;           // fingerprint (for MAC-rotating trackers)
    uint32_t boot_id;      // sender's NVS-backed boot counter (anti-replay)
    uint32_t seq;          // sender's per-broadcast counter (anti-replay)
    uint8_t  auth[8];      // truncated HMAC-SHA256 over the preceding fields
} __attribute__((packed)) swarm_threat_t;

// Bring the ESP-NOW transport up (requires Wi-Fi started): once at boot, and once after every
// swarm_transport_stop. Broadcast/receive no-op until swarm is enabled, so call it whether it is or not.
// When ESP-NOW cannot start, the swarm stays off.
void swarm_init(void);

// Take ESP-NOW down. Call before Wi-Fi stops.
void swarm_transport_stop(void);

// True while the fleet is still using the public compile-time default key — swarm
// authenticity cannot be trusted in that state. Surfaced in the maintenance status.
bool swarm_using_default_key(void);

// Stamp magic + auth and broadcast a confirmed local threat. No-op unless swarm
// is enabled. The struct is mutated (magic/auth filled in).
void swarm_broadcast_threat(swarm_threat_t *threat);

// Pop one authenticated peer threat from the RX queue. Returns false if none.
bool swarm_receive_threat(swarm_threat_t *out_threat);

// Stamp magic + auth tag onto the persona, then broadcast it. No-op unless
// swarm is enabled. The persona is mutated (magic/auth filled in).
void swarm_broadcast_persona(swarm_persona_t *persona);

// Pop one authenticated persona from the RX queue. Returns false if none.
bool swarm_receive_persona(swarm_persona_t *out_persona);

// Shared cross-domain threat intel (drone, RF jam, LTE anomaly) across swarm nodes.
typedef struct {
    uint32_t magic;        // SWARM_PROTO_MAGIC
    uint8_t  type;         // SWARM_MSG_INTEL
    uint8_t  kind;         // SWARM_INTEL_*
    int8_t   rssi;         // dBm / relative signal
    uint16_t freq_or_band; // MHz (drone) or band (jam/cell)
    uint16_t aux;          // PCI (cell), duration_s (jam), src (drone)
    char     label[12];    // short tag
    uint32_t boot_id;      // sender anti-replay boot counter
    uint32_t seq;          // sender anti-replay sequence counter
    uint8_t  auth[8];      // truncated HMAC-SHA256 over preceding fields
} __attribute__((packed)) swarm_intel_t;

// Stamp magic + auth and broadcast shared drone/jam/cell intel.
void swarm_broadcast_intel(swarm_intel_t *intel);

// Pop one authenticated peer intel report from the RX queue.
bool swarm_receive_intel(swarm_intel_t *out_intel);

// Total authenticated peer intel frames received since boot.
uint32_t swarm_peer_intel_count(void);

// Best-effort fleet size from the authenticated-peer roster: 1 (self) + distinct
// peers we've received valid frames from. For divide-and-conquer channel coverage.
int swarm_node_count(void);

// This node's slot in the fleet: the rank of our own STA MAC among the peer MACs
// (how many peers sort before us). Feeds swarm_channel_plan(). Best-effort — nodes
// may see slightly different peer sets.
int swarm_my_slot(void);
