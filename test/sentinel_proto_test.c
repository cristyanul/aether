#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "sentinel_proto.h"

static void make_framed(char *dst, size_t n, const char *payload)
{
    uint16_t crc = sentinel_crc16((const uint8_t *)payload, strlen(payload));
    snprintf(dst, n, "$%s*%04X\r\n", payload, (unsigned)crc);
}

int main(void)
{
    char frame[256];
    sentinel_msg_t m;

    // 1. CRC-16/CCITT-FALSE known test vector ("123456789" -> 0x29B1)
    assert(sentinel_crc16((const uint8_t *)"123456789", 9) == 0x29B1u);

    // 2. Heartbeat with valid CRC
    make_framed(frame, sizeof(frame), "HB,123,2,-9617,41,1");
    assert(sentinel_parse_line(frame, &m));
    assert(m.kind == SENT_MSG_HB);
    assert(m.d.hb.uptime_s == 123);
    assert(m.d.hb.mode == 2);
    assert(m.d.hb.xtal_ppb == -9617);
    assert(m.d.hb.temp_c == 41);
    assert(m.d.hb.lte_ready == true);
    assert(m.d.hb.old_fw);

    // 3. Reject bad CRC
    assert(!sentinel_parse_line("$HB,123,2,-9617,41,1*0000\n", &m));

    // 4. Reject truncated CRC
    assert(!sentinel_parse_line("$HB,123,2,-9617,41,1*29\n", &m));

    // 5. Debug line without CRC or '$'
    assert(sentinel_parse_line("HB,45,0,0,30,0\n", &m));
    assert(m.kind == SENT_MSG_HB && m.d.hb.uptime_s == 45 && !m.d.hb.lte_ready);

    // 6. CELL message
    make_framed(frame, sizeof(frame), "CELL,21400,1,37,22601,4321,26113,-478,96,10");
    assert(sentinel_parse_line(frame, &m));
    assert(m.kind == SENT_MSG_CELL);
    assert(m.d.cell.mhz_x10 == 21400);
    assert(m.d.cell.band == 1);
    assert(m.d.cell.pci == 37);
    assert(m.d.cell.plmn == 22601);
    assert(m.d.cell.tac == 4321);
    assert(m.d.cell.cell_id == 26113);
    assert(m.d.cell.sig_db_x10 == -478);
    assert(m.d.cell.snr_db_x10 == 96);
    assert(m.d.cell.width_mhz == 10);

    // Out-of-range PCI rejected (> 503)
    assert(!sentinel_parse_line("CELL,21400,1,504,22601,4321,26113,-478,96,10", &m));

    // 7. SPEC message with bins
    make_framed(frame, sizeof(frame), "SPEC,2437,20,-42,-95,-95:-90:-70:-42:-68:-92");
    assert(sentinel_parse_line(frame, &m));
    assert(m.kind == SENT_MSG_SPEC);
    assert(m.d.spec.center_mhz == 2437);
    assert(m.d.spec.bw_mhz == 20);
    assert(m.d.spec.peak_dbm == -42);
    assert(m.d.spec.floor_dbm == -95);
    assert(m.d.spec.nbins == 6);
    assert(m.d.spec.bins[3] == -42);
    assert(m.d.spec.bins[5] == -92);

    // 8. CFO message
    make_framed(frame, sizeof(frame), "CFO,1,aa:bb:cc:dd:ee:ff,-1250,-55,6,40");
    assert(sentinel_parse_line(frame, &m));
    assert(m.kind == SENT_MSG_CFO);
    assert(m.d.cfo.radio == 1);
    assert(m.d.cfo.mac[0] == 0xAA && m.d.cfo.mac[5] == 0xFF);
    assert(m.d.cfo.cfo_hz == -1250);
    assert(m.d.cfo.rssi == -55);
    assert(m.d.cfo.channel == 6);
    assert(m.d.cfo.sigma_hz == 40);
    assert(sentinel_parse_line("CFO,0,aa:bb:cc:dd:ee:ff,0,-55,37,65535", &m) && m.d.cfo.sigma_hz == 65535);
    // sigma is required and 1..65535
    assert(!sentinel_parse_line("CFO,0,aa:bb:cc:dd:ee:ff,0,-55,37", &m));
    assert(!sentinel_parse_line("CFO,0,aa:bb:cc:dd:ee:ff,0,-55,37,0", &m));
    assert(!sentinel_parse_line("CFO,0,aa:bb:cc:dd:ee:ff,0,-55,37,65536", &m));

    // Bad MAC rejected
    assert(!sentinel_parse_line("CFO,1,aa:bb:cc:dd:ee:gg,0,-55,6,40", &m));

    // 8b. VTX message
    make_framed(frame, sizeof(frame), "VTX,5800,20,-48,1");
    assert(sentinel_parse_line(frame, &m));
    assert(m.kind == SENT_MSG_VTX);
    assert(m.d.vtx.mhz == 5800 && m.d.vtx.bw_mhz == 20 && m.d.vtx.peak_dbm == -48 && m.d.vtx.kind == 1);

    // 8c. Extended HB with TX caps & TX packet counter
    make_framed(frame, sizeof(frame), "HB,200,2,500,39,1,15,42");
    assert(sentinel_parse_line(frame, &m));
    assert(m.kind == SENT_MSG_HB);
    assert(m.d.hb.tx_caps == 15 && m.d.hb.tx_pkts == 42);
    assert(m.d.hb.cfo_window_ms == 0 && m.d.hb.cfo_hits == 0 && m.d.hb.old_fw);   // older S3

    // HB with the CFO listening counters; one of the two alone is rejected
    make_framed(frame, sizeof(frame), "HB,200,2,500,39,1,15,42,4294967295,7");
    assert(sentinel_parse_line(frame, &m));
    assert(m.d.hb.tx_pkts == 42 && m.d.hb.cfo_window_ms == 4294967295u && m.d.hb.cfo_hits == 7 && !m.d.hb.old_fw);
    assert(!sentinel_parse_line("HB,200,2,500,39,1,15,42,100", &m));
    assert(!sentinel_parse_line("HB,200,2,500,39,1,15,42,100,x", &m));

    // 8d. TX event message
    make_framed(frame, sizeof(frame), "TX,1,2402,3,-12500");
    assert(sentinel_parse_line(frame, &m));
    assert(m.kind == SENT_MSG_TX);
    assert(m.d.tx.kind == 1 && m.d.tx.mhz == 2402 && m.d.tx.gain == 3 && m.d.tx.cfo_hz == -12500);

    assert(!m.d.tx.has_mac);

    // 8e. TX with the decoy's address, and the announcement that transmits nothing
    static const uint8_t decoy[6] = { 0xc6, 0x0a, 0xe7, 0x10, 0x00, 0x11 };
    make_framed(frame, sizeof(frame), "TX,1,2402,3,-12500,c6:0a:e7:10:00:11");
    assert(sentinel_parse_line(frame, &m));
    assert(m.d.tx.has_mac && memcmp(m.d.tx.mac, decoy, 6) == 0);
    make_framed(frame, sizeof(frame), "TX,5,0,0,0,c6:0a:e7:10:00:11");
    assert(sentinel_parse_line(frame, &m));
    assert(m.d.tx.kind == SENT_TX_KIND_DECOY_ID && m.d.tx.mhz == 0 && m.d.tx.has_mac);
    assert(!sentinel_parse_line("TX,1,0,3,0", &m));
    assert(!sentinel_parse_line("TX,1,0,3,0,c6:0a:e7:10:00:11", &m));
    assert(!sentinel_parse_line("TX,5,0,0,0", &m));
    assert(!sentinel_parse_line("TX,5,2399,0,0,c6:0a:e7:10:00:11", &m));
    assert(!sentinel_parse_line("TX,1,2402,3,0,c6:0a:e7:10:00", &m));

    // 8f. Frame order to NimBLE order
    uint8_t addr[6];
    sentinel_mac_to_addr(decoy, addr);
    assert(memcmp(addr, (uint8_t[6]){ 0x11, 0x00, 0x10, 0xe7, 0x0a, 0xc6 }, 6) == 0);

    // 8g. End of one LTE scan, also when it found nothing
    make_framed(frame, sizeof(frame), "SCAN,12");
    assert(sentinel_parse_line(frame, &m));
    assert(m.kind == SENT_MSG_SCAN_END && m.d.scan_end.ncells == 12);
    assert(sentinel_parse_line("SCAN,0", &m) && m.kind == SENT_MSG_SCAN_END && m.d.scan_end.ncells == 0);
    assert(!sentinel_parse_line("SCAN", &m));
    assert(!sentinel_parse_line("SCAN,", &m));
    assert(!sentinel_parse_line("SCAN,-1", &m));
    assert(!sentinel_parse_line("SCAN,65536", &m));
    assert(!m.d.scan_end.has_progress);
    // The second field, how far the S3 got over the raster, may be missing but not broken.
    assert(sentinel_parse_line("SCAN,1,65535", &m) && m.d.scan_end.ncells == 1 &&
           m.d.scan_end.has_progress && m.d.scan_end.progress == 65535);
    assert(sentinel_parse_line("SCAN,0,0", &m) && m.d.scan_end.has_progress && m.d.scan_end.progress == 0);
    assert(!sentinel_parse_line("SCAN,1,", &m));
    assert(!sentinel_parse_line("SCAN,1,-1", &m));
    assert(!sentinel_parse_line("SCAN,1,65536", &m));
    assert(!sentinel_parse_line("SCAN,1,x", &m));
    assert(!sentinel_parse_line("SCAN,1,2,3", &m));

    // 9. Unknown message type & empty line
    assert(!sentinel_parse_line("", &m));
    assert(!sentinel_parse_line("FOO,1,2", &m));

    // PLMN as the S3 sends it: 0 when SIB1 held something that is none, so the frame stays valid.
    assert(sentinel_plmn(226, 1, 2) == 22601);
    assert(sentinel_plmn(310, 410, 3) == 310410);
    assert(sentinel_plmn(999, 99, 2) == 99999);
    assert(sentinel_plmn(1665, 1, 2) == 0);     // digits above 9
    assert(sentinel_plmn(226, 165, 2) == 0);
    assert(sentinel_plmn(226, 1665, 3) == 0);
    assert(sentinel_plmn(-1, 1, 2) == 0);       // MCC absent on the first entry
    assert(sentinel_plmn(226, -1, 2) == 0);

    // 10. Command formatting + CRC verification
    char cmd[128];
    int len = sentinel_format_cmd(cmd, sizeof(cmd), "SCAN_LTE", NULL);
    assert(len > 0 && strcmp(cmd, "$CMD,SCAN_LTE*") != 0);
    assert(cmd[0] == '$' && cmd[len - 1] == '\n');
    char *star = strrchr(cmd, '*');
    assert(star != NULL);
    uint16_t exp = sentinel_crc16((const uint8_t *)(cmd + 1), (size_t)(star - (cmd + 1)));
    unsigned got = 0;
    assert(sscanf(star + 1, "%4X", &got) == 1 && got == exp);

    // Sanitize newline / '*' in arg
    len = sentinel_format_cmd(cmd, sizeof(cmd), "REGION", "1\r\n*evil");
    assert(len > 0);
    assert(strchr(cmd, '\r') == NULL);
    // Exactly one '*' before CRC
    assert(strchr(cmd, '*') == strrchr(cmd, '*'));

    printf("OK\n");
    return 0;
}
