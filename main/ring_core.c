#include "ring_core.h"

const ring_way_t RING_WAY[RING_WAYS] = {
    { // 15190001-12F4-C226-88ED-2AC5579F2A85, 8E0C0001-1D68-FB92-BF61-48377421680E: Sound_Start 0x0300
        .svc = { 0x85, 0x2A, 0x9F, 0x57, 0xC5, 0x2A, 0xED, 0x88, 0x26, 0xC2, 0xF4, 0x12, 0x01, 0x00, 0x19, 0x15 },
        .svc_len = 16,
        .chr = { 0x0E, 0x68, 0x21, 0x74, 0x37, 0x48, 0x61, 0xBF, 0x92, 0xFB, 0x68, 0x1D, 0x01, 0x00, 0x0C, 0x8E },
        .start = { 0x00, 0x03 }, .start_len = 2, .answers = true,
    },
    { // 0xFD44, 4F860003-943B-49EF-BED4-2F730304427A
        .svc = { 0x44, 0xFD }, .svc_len = 2,
        .chr = { 0x7A, 0x42, 0x04, 0x03, 0x73, 0x2F, 0xD4, 0xBE, 0xEF, 0x49, 0x3B, 0x94, 0x03, 0x00, 0x86, 0x4F },
        .start = { 0x01, 0x00, 0x03 }, .start_len = 3, .skip = 1, .answers = true,
    },
    { // 7DFC9000-7D1C-4951-86AA-8D9728F8D66C, 7DFC9001-...
        .svc = { 0x6C, 0xD6, 0xF8, 0x28, 0x97, 0x8D, 0xAA, 0x86, 0x51, 0x49, 0x1C, 0x7D, 0x00, 0x90, 0xFC, 0x7D },
        .svc_len = 16,
        .chr = { 0x6C, 0xD6, 0xF8, 0x28, 0x97, 0x8D, 0xAA, 0x86, 0x51, 0x49, 0x1C, 0x7D, 0x01, 0x90, 0xFC, 0x7D },
        .start = { 0xAF }, .start_len = 1,
    },
};

const char *ring_state_name(uint8_t s)
{
    static const char *const NAMES[] = { "none", "connecting", "asking", "playing", "done", "not_found",
                                         "unsupported", "refused", "lost" };
    return NAMES[s <= RING_LOST ? s : 0];
}

bool ring_busy(uint8_t s) { return s >= RING_CONNECTING && s <= RING_PLAYING; }

ring_state_t ring_answer(const ring_way_t *w, ring_state_t now, const uint8_t *msg, size_t n)
{
    if ((now != RING_ASKING && now != RING_PLAYING) || n < w->skip + 2u) return now;
    msg += w->skip;
    n -= w->skip;
    uint16_t op = (uint16_t)(msg[0] | msg[1] << 8);
    if (op == 0x0303) return RING_DONE;                     // Sound_Completed
    if (op == 0x0302 && n >= 6) {                           // Command_Response: to what, and the status
        uint16_t to = (uint16_t)(msg[2] | msg[3] << 8), status = (uint16_t)(msg[4] | msg[5] << 8);
        if (to == 0x0300) return status ? RING_REFUSED : RING_PLAYING;
    }
    return now;
}
