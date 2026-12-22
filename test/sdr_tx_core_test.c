#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cfo_core.h"
#include "sdr_tx_core.h"

int main(void)
{
    // 1. ISM fence & BLE channel map
    assert(!sdr_tx_ism_freq_valid(1840));
    assert(!sdr_tx_ism_freq_valid(2140));
    assert(!sdr_tx_ism_freq_valid(2401));
    assert(sdr_tx_ism_freq_valid(2402));
    assert(sdr_tx_ism_freq_valid(2440));
    assert(sdr_tx_ism_freq_valid(2480));
    assert(!sdr_tx_ism_freq_valid(2481));
    assert(!sdr_tx_ism_freq_valid(2650));

    assert(sdr_tx_ble_ch_to_mhz(37) == 2402u);
    assert(sdr_tx_ble_ch_to_mhz(38) == 2426u);
    assert(sdr_tx_ble_ch_to_mhz(39) == 2480u);
    assert(sdr_tx_ble_ch_to_mhz(1) == 0u);

    // 2. Bistatic AD round-trip
    uint8_t ad[31];
    size_t ad_len = sdr_tx_fill_bistatic_ad(0x1234u, 5u, 0x01u, ad);
    uint16_t seq = 0;
    uint8_t gain = 0, flags = 0;
    assert(sdr_tx_parse_bistatic_ad(ad, ad_len, &seq, &gain, &flags));
    assert(seq == 0x1234u && gain == 5u && flags == 0x01u);
    assert(!sdr_tx_parse_bistatic_ad((const uint8_t *)"\x02\x01\x06", 3, &seq, &gain, &flags));

    // 3. Self-test RemoteID AD round-trip
    size_t rid_len = sdr_tx_fill_selftest_rid_ad(7u, ad);
    assert(rid_len == 31u);
    assert(sdr_tx_is_selftest_rid(ad, rid_len));
    assert(!sdr_tx_is_selftest_rid((const uint8_t *)"\x02\x01\x06", 3));

    // 4. BLE 1M GFSK + synthetic CFO round-trip directly into cfo_core!
    // The builder's samples sit in a silent 4 MS/s window: the receiver takes its noise floor from it.
    enum { WIN = 2048, LEAD = 600 };
    static int16_t iq[WIN * 2];
    cfo_work_t *work = malloc(cfo_work_size());
    assert(work != NULL);

    uint8_t decoy_ad[24];
    size_t decoy_len = sdr_tx_fill_cfo_decoy_ad(0x004Cu, 0xDEADBEEFu, decoy_ad);
    uint8_t mac[6] = { 0xC6, 0x0A, 0xE7, 0x10, 0x00, 0x15 };

    sdr_ble_adv_cfg_t cfg = {
        .channel = 37,
        .ad      = decoy_ad,
        .ad_len  = decoy_len,
        .cfo_hz  = 12500,
        .fs_hz   = CFO_FS_HZ,
        .amp     = 380,
    };
    memcpy(cfg.mac, mac, 6);

    for (int i = 0; i < 2; i++) {       // ch 37 with a positive offset, then ch 39 with a negative one
        cfg.channel = i ? 39 : 37;
        cfg.cfo_hz  = i ? -14000 : 12500;
        size_t nsamp = 0;
        memset(iq, 0, sizeof(iq));
        assert(sdr_tx_build_ble_adv_iq(&cfg, iq + 2 * LEAD, WIN - LEAD, &nsamp));
        cfo_hit_t hit;
        assert(cfo_scan_ble(iq, WIN, cfg.channel, &hit, 1, work) == 1);
        assert(hit.crc_ok && memcmp(hit.mac, mac, 6) == 0);
        assert(abs(hit.cfo_hz - cfg.cfo_hz) < 500);
    }
    free(work);

    // 5. Bistatic RF sense motion detection state machine
    bistatic_state_t bs;
    bistatic_snap_t snap;
    bistatic_init(&bs);
    bistatic_on_tx(&bs, 0);
    bistatic_on_rx(&bs, 1, -50, 100);
    bistatic_get_snapshot(&bs, &snap);
    assert(snap.has_baseline && !snap.motion_detected && snap.prr_pct == 100);
    bistatic_on_tx(&bs, 1000);
    bistatic_on_rx(&bs, 2, -57, 1100); // 7 dB drop -> motion!
    bistatic_get_snapshot(&bs, &snap);
    assert(snap.motion_detected && snap.delta_db_x10 == -70);

    // TX permission: silence unless a fresh POSTURE from the C6 says otherwise.
    s3_tx_perm_t p = {0};
    assert(!s3_tx_permitted(NULL, 0, false) && !s3_tx_permitted(NULL, 0, true));
    assert(!s3_tx_permitted(&p, 0, false) && !s3_tx_permitted(&p, 0, true));   // never heard the C6
    p = (s3_tx_perm_t){ .valid = true, .posture = 2, .allow_tx = true, .ism_tx_en = true, .rx_ms = 1000 };
    assert(s3_tx_permitted(&p, 11000, false));
    assert(!s3_tx_permitted(&p, 11001, false) && !s3_tx_permitted(&p, 11001, true)); // link lost
    p.rx_ms = 0xFFFFFF00u; assert(s3_tx_permitted(&p, 0x100u, false));               // counter wrap
    p.rx_ms = 1000; p.posture = 0;
    assert(!s3_tx_permitted(&p, 1000, false) && !s3_tx_permitted(&p, 1000, true));   // Silent
    p.posture = 4;
    assert(!s3_tx_permitted(&p, 1000, false) && !s3_tx_permitted(&p, 1000, true));   // unknown value
    p.posture = 1; p.allow_tx = false;
    assert(!s3_tx_permitted(&p, 1000, false) && s3_tx_permitted(&p, 1000, true));
    p.ism_tx_en = false; assert(!s3_tx_permitted(&p, 1000, true));

    printf("OK\n");
    return 0;
}
