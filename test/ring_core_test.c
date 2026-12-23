// Ringing a tag: the ids written out, and what its answers mean.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "ring_core.h"

static void uuid(const uint8_t b[16], char out[40])
{
    int n = 0;
    for (int i = 15; i >= 0; i--)
        n += snprintf(out + n, 40 - (size_t)n, "%02X%s", b[i], i == 12 || i == 10 || i == 8 || i == 6 ? "-" : "");
}

static ring_state_t says(int way, ring_state_t now, const char *bytes, size_t n)
{
    return ring_answer(&RING_WAY[way], now, (const uint8_t *)bytes, n);
}

int main(void)
{
    static const char *const SVC[] = { "15190001-12F4-C226-88ED-2AC5579F2A85", NULL, "7DFC9000-7D1C-4951-86AA-8D9728F8D66C" };
    static const char *const CHR[] = { "8E0C0001-1D68-FB92-BF61-48377421680E", "4F860003-943B-49EF-BED4-2F730304427A",
                                       "7DFC9001-7D1C-4951-86AA-8D9728F8D66C" };
    for (int i = 0; i < RING_WAYS; i++) {
        char s[40];
        uuid(RING_WAY[i].chr, s);
        assert(!strcmp(s, CHR[i]) && RING_WAY[i].start_len >= 1 && RING_WAY[i].start_len <= 3);
        assert((RING_WAY[i].svc_len == 16) == (SVC[i] != NULL));
        if (!SVC[i]) continue;
        uuid(RING_WAY[i].svc, s);
        assert(!strcmp(s, SVC[i]));
    }

    assert(says(0, RING_ASKING, "\x02\x03\x00\x03\x00\x00", 6) == RING_PLAYING);
    assert(says(0, RING_ASKING, "\x02\x03\x00\x03\x01\x00", 6) == RING_REFUSED);   // the owner is near
    assert(says(0, RING_ASKING, "\x02\x03\x00\x03\xff\xff", 6) == RING_REFUSED);
    assert(says(0, RING_PLAYING, "\x02\x03\x01\x03\x01\x00", 6) == RING_PLAYING);  // about another command
    assert(says(0, RING_PLAYING, "\x03\x03", 2) == RING_DONE);
    assert(says(1, RING_PLAYING, "\x01\x03\x03", 3) == RING_DONE);
    assert(says(0, RING_ASKING, "\x02\x03\x00\x03\x01", 5) == RING_ASKING);        // cut short
    assert(says(0, RING_ASKING, "\x03", 1) == RING_ASKING && says(1, RING_ASKING, "\x03\x03", 2) == RING_ASKING);
    assert(says(0, RING_REFUSED, "\x03\x03", 2) == RING_REFUSED);                  // it is over

    for (int s = RING_NONE; s <= RING_LOST; s++) {
        assert(*ring_state_name((uint8_t)s));
        assert(ring_busy((uint8_t)s) == (s == RING_CONNECTING || s == RING_ASKING || s == RING_PLAYING));
    }
    printf("OK\n");
    return 0;
}
