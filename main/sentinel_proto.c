// sentinel_proto.c — Pure-C parser and formatter for the S3 SDR Sentinel link.

#include "sentinel_proto.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SENTINEL_LINE_MAX 256

uint16_t sentinel_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000u) crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else               crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static bool hex_val(char c, uint8_t *out)
{
    if (c >= '0' && c <= '9') { *out = (uint8_t)(c - '0'); return true; }
    if (c >= 'a' && c <= 'f') { *out = (uint8_t)(10 + c - 'a'); return true; }
    if (c >= 'A' && c <= 'F') { *out = (uint8_t)(10 + c - 'A'); return true; }
    return false;
}

static bool parse_u32_range(const char *s, uint32_t lo, uint32_t hi, uint32_t *out)
{
    if (!s || !*s || !isdigit((unsigned char)*s)) return false;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 10);
    if (!end || *end != '\0') return false;
    if (v < lo || v > hi) return false;
    *out = (uint32_t)v;
    return true;
}

static bool parse_i32_range(const char *s, int32_t lo, int32_t hi, int32_t *out)
{
    if (!s || !*s) return false;
    if (!isdigit((unsigned char)*s) && *s != '-') return false;
    char *end = NULL;
    long v = strtol(s, &end, 10);
    if (!end || *end != '\0') return false;
    if (v < lo || v > hi) return false;
    *out = (int32_t)v;
    return true;
}

static bool parse_mac(const char *s, uint8_t mac[6])
{
    if (!s || strlen(s) != 17) return false;
    for (int i = 0; i < 6; i++) {
        uint8_t hi = 0, lo = 0;
        if (!hex_val(s[i * 3], &hi) || !hex_val(s[i * 3 + 1], &lo)) return false;
        if (i < 5 && s[i * 3 + 2] != ':') return false;
        mac[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}

// Split payload in place by ',' into tok[0..max_tok-1]. Returns token count.
static int split_csv(char *s, char *tok[], int max_tok)
{
    int n = 0;
    char *p = s;
    for (;;) {
        if (n >= max_tok) return -1;
        tok[n++] = p;
        char *comma = strchr(p, ',');
        if (!comma) break;
        *comma = '\0';
        p = comma + 1;
    }
    return n;
}

static bool parse_hb(char *tok[], int ntok, sentinel_msg_t *out)
{
    if (ntok != 6 && ntok != 8 && ntok != 10) return false;
    uint32_t uptime = 0, mode = 0, ready = 0, tx_caps = 0, tx_pkts = 0, cfo_ms = 0, cfo_hits = 0;
    int32_t xtal = 0, temp = 0;
    if (!parse_u32_range(tok[1], 0, 0xFFFFFFFFu, &uptime)) return false;
    if (!parse_u32_range(tok[2], 0, 255, &mode)) return false;
    if (!parse_i32_range(tok[3], -500000, 500000, &xtal)) return false;
    if (!parse_i32_range(tok[4], -60, 125, &temp)) return false;
    if (!parse_u32_range(tok[5], 0, 1, &ready)) return false;
    if (ntok >= 8) {
        if (!parse_u32_range(tok[6], 0, 255, &tx_caps)) return false;
        if (!parse_u32_range(tok[7], 0, 0xFFFFFFFFu, &tx_pkts)) return false;
    }
    if (ntok == 10) {
        if (!parse_u32_range(tok[8], 0, 0xFFFFFFFFu, &cfo_ms)) return false;
        if (!parse_u32_range(tok[9], 0, 0xFFFFFFFFu, &cfo_hits)) return false;
    }
    out->kind = SENT_MSG_HB;
    out->d.hb.uptime_s  = uptime;
    out->d.hb.mode      = (uint8_t)mode;
    out->d.hb.xtal_ppb  = xtal;
    out->d.hb.temp_c    = (int8_t)temp;
    out->d.hb.lte_ready = (ready != 0);
    out->d.hb.tx_caps   = (uint8_t)tx_caps;
    out->d.hb.tx_pkts   = tx_pkts;
    out->d.hb.cfo_window_ms = cfo_ms;
    out->d.hb.cfo_hits  = cfo_hits;
    out->d.hb.old_fw    = ntok < 10;
    return true;
}

uint32_t sentinel_plmn(int mcc, int mnc, int mnc_digits)
{
    int mult = mnc_digits == 3 ? 1000 : 100;
    if (mcc < 0 || mcc > 999 || mnc < 0 || mnc >= mult) return 0;
    return (uint32_t)(mcc * mult + mnc);
}

static bool parse_cell(char *tok[], int ntok, sentinel_msg_t *out)
{
    if (ntok != 10) return false;
    uint32_t mhz_x10 = 0, band = 0, pci = 0, plmn = 0, tac = 0, cid = 0, width = 0;
    int32_t sig = 0, snr = 0;
    if (!parse_u32_range(tok[1], 1000, 60000, &mhz_x10)) return false;
    if (!parse_u32_range(tok[2], 1, 255, &band)) return false;
    if (!parse_u32_range(tok[3], 0, 503, &pci)) return false;
    if (!parse_u32_range(tok[4], 0, 999999u, &plmn)) return false;
    if (!parse_u32_range(tok[5], 0, 65535, &tac)) return false;
    if (!parse_u32_range(tok[6], 0, 0x0FFFFFFFu, &cid)) return false;
    if (!parse_i32_range(tok[7], -1600, 200, &sig)) return false;
    if (!parse_i32_range(tok[8], -400, 600, &snr)) return false;
    if (!parse_u32_range(tok[9], 0, 200, &width)) return false;
    out->kind = SENT_MSG_CELL;
    out->d.cell.mhz_x10    = (uint16_t)mhz_x10;
    out->d.cell.band       = (uint8_t)band;
    out->d.cell.pci        = (uint16_t)pci;
    out->d.cell.plmn       = plmn;
    out->d.cell.tac        = (uint16_t)tac;
    out->d.cell.cell_id    = cid;
    out->d.cell.sig_db_x10 = (int16_t)sig;
    out->d.cell.snr_db_x10 = (int16_t)snr;
    out->d.cell.width_mhz  = (uint8_t)width;
    return true;
}

static bool parse_scan_end(char *tok[], int ntok, sentinel_msg_t *out)
{
    uint32_t ncells = 0, progress = 0;
    if ((ntok != 2 && ntok != 3) || !parse_u32_range(tok[1], 0, 65535, &ncells)) return false;
    if (ntok == 3 && !parse_u32_range(tok[2], 0, 65535, &progress)) return false;
    out->d.scan_end.progress = (uint16_t)progress;
    out->d.scan_end.has_progress = ntok == 3;
    out->kind = SENT_MSG_SCAN_END;
    out->d.scan_end.ncells = (uint16_t)ncells;
    return true;
}

static bool parse_spec(char *tok[], int ntok, sentinel_msg_t *out)
{
    if (ntok != 6) return false;
    uint32_t center = 0, bw = 0;
    int32_t peak = 0, floor = 0;
    if (!parse_u32_range(tok[1], 100, 6500, &center)) return false;
    if (!parse_u32_range(tok[2], 1, 200, &bw)) return false;
    if (!parse_i32_range(tok[3], -127, 20, &peak)) return false;
    if (!parse_i32_range(tok[4], -127, 20, &floor)) return false;

    out->kind = SENT_MSG_SPEC;
    out->d.spec.center_mhz = (uint16_t)center;
    out->d.spec.bw_mhz     = (uint8_t)bw;
    out->d.spec.peak_dbm   = (int8_t)peak;
    out->d.spec.floor_dbm  = (int8_t)floor;

    uint8_t nbins = 0;
    char *p = tok[5];
    if (*p != '\0') {
        for (;;) {
            if (nbins >= SENTINEL_SPEC_MAX_BINS) return false;
            char *colon = strchr(p, ':');
            if (colon) *colon = '\0';
            int32_t bval = 0;
            if (!parse_i32_range(p, -127, 20, &bval)) return false;
            out->d.spec.bins[nbins++] = (int8_t)bval;
            if (!colon) break;
            p = colon + 1;
        }
    }
    out->d.spec.nbins = nbins;
    return true;
}

static bool parse_cfo(char *tok[], int ntok, sentinel_msg_t *out)
{
    if (ntok != 7) return false;
    uint32_t radio = 0, ch = 0, sigma = 0;
    int32_t cfo = 0, rssi = 0;
    uint8_t mac[6];
    if (!parse_u32_range(tok[1], 0, 1, &radio)) return false;
    if (!parse_mac(tok[2], mac)) return false;
    if (!parse_i32_range(tok[3], -500000, 500000, &cfo)) return false;
    if (!parse_i32_range(tok[4], -127, 20, &rssi)) return false;
    if (!parse_u32_range(tok[5], 0, 200, &ch)) return false;
    if (!parse_u32_range(tok[6], 1, 65535, &sigma)) return false;
    out->kind = SENT_MSG_CFO;
    out->d.cfo.radio   = (uint8_t)radio;
    memcpy(out->d.cfo.mac, mac, 6);
    out->d.cfo.cfo_hz  = cfo;
    out->d.cfo.rssi    = (int8_t)rssi;
    out->d.cfo.channel = (uint8_t)ch;
    out->d.cfo.sigma_hz = (uint16_t)sigma;
    return true;
}

static bool parse_vtx(char *tok[], int ntok, sentinel_msg_t *out)
{
    if (ntok != 5) return false;
    uint32_t mhz = 0, bw = 0, kind = 0;
    int32_t peak = 0;
    if (!parse_u32_range(tok[1], 100, 6500, &mhz)) return false;
    if (!parse_u32_range(tok[2], 1, 200, &bw)) return false;
    if (!parse_i32_range(tok[3], -127, 20, &peak)) return false;
    if (!parse_u32_range(tok[4], 0, 15, &kind)) return false;
    out->kind = SENT_MSG_VTX;
    out->d.vtx.mhz      = (uint16_t)mhz;
    out->d.vtx.bw_mhz   = (uint8_t)bw;
    out->d.vtx.peak_dbm = (int8_t)peak;
    out->d.vtx.kind     = (uint8_t)kind;
    return true;
}

static bool parse_tx(char *tok[], int ntok, sentinel_msg_t *out)
{
    if (ntok != 5 && ntok != 6) return false;
    uint32_t kind = 0, mhz = 0, gain = 0;
    int32_t cfo = 0;
    uint8_t mac[6] = {0};
    if (!parse_u32_range(tok[1], 1, 15, &kind)) return false;
    bool announce = (kind == SENT_TX_KIND_DECOY_ID);
    if (!parse_u32_range(tok[2], 0, 2500, &mhz)) return false;
    if (mhz < 2400 && !(announce && mhz == 0)) return false;
    if (ntok == 6 ? !parse_mac(tok[5], mac) : announce) return false;
    if (!parse_u32_range(tok[3], 0, 17, &gain)) return false;
    if (!parse_i32_range(tok[4], -100000, 100000, &cfo)) return false;
    out->kind = SENT_MSG_TX;
    out->d.tx.kind   = (uint8_t)kind;
    out->d.tx.mhz    = (uint16_t)mhz;
    out->d.tx.gain   = (uint8_t)gain;
    out->d.tx.cfo_hz = cfo;
    out->d.tx.has_mac = (ntok == 6);
    memcpy(out->d.tx.mac, mac, 6);
    return true;
}

void sentinel_mac_to_addr(const uint8_t mac[6], uint8_t addr[6])
{
    for (int i = 0; i < 6; i++) addr[i] = mac[5 - i];
}

void sentinel_cfo_id(const sentinel_cfo_t *c, uint8_t id[6])
{
    if (c->radio == 0) sentinel_mac_to_addr(c->mac, id);
    else memcpy(id, c->mac, 6);
}

bool sentinel_parse_line(const char *line, sentinel_msg_t *out)
{
    if (!line || !out) return false;
    memset(out, 0, sizeof(*out));

    // Skip leading whitespace.
    while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') line++;
    if (*line == '$') line++;

    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' ||
                       line[len - 1] == ' '  || line[len - 1] == '\t')) {
        len--;
    }
    if (len == 0 || len >= SENTINEL_LINE_MAX) return false;

    char buf[SENTINEL_LINE_MAX];
    memcpy(buf, line, len);
    buf[len] = '\0';

    // Optional trailing *XXXX CRC check.
    char *star = strrchr(buf, '*');
    if (star) {
        if (strlen(star + 1) != 4) return false;
        uint8_t d0 = 0, d1 = 0, d2 = 0, d3 = 0;
        if (!hex_val(star[1], &d0) || !hex_val(star[2], &d1) ||
            !hex_val(star[3], &d2) || !hex_val(star[4], &d3)) {
            return false;
        }
        uint16_t got = (uint16_t)((d0 << 12) | (d1 << 8) | (d2 << 4) | d3);
        *star = '\0';
        uint16_t exp = sentinel_crc16((const uint8_t *)buf, (size_t)(star - buf));
        if (got != exp) return false;
    }

    char *tok[12];
    int ntok = split_csv(buf, tok, 12);
    if (ntok < 2) return false;

    if (strcmp(tok[0], "HB") == 0)   return parse_hb(tok, ntok, out);
    if (strcmp(tok[0], "CELL") == 0) return parse_cell(tok, ntok, out);
    if (strcmp(tok[0], "SCAN") == 0) return parse_scan_end(tok, ntok, out);
    if (strcmp(tok[0], "SPEC") == 0) return parse_spec(tok, ntok, out);
    if (strcmp(tok[0], "CFO") == 0)  return parse_cfo(tok, ntok, out);
    if (strcmp(tok[0], "VTX") == 0)  return parse_vtx(tok, ntok, out);
    if (strcmp(tok[0], "TX") == 0)   return parse_tx(tok, ntok, out);
    return false;
}

static void append_sanitized(char *dst, size_t cap, size_t *pos, const char *src)
{
    if (!src) return;
    while (*src && *pos + 1 < cap) {
        char c = *src++;
        if (c == '\r' || c == '\n' || c == '*') c = ' ';
        dst[(*pos)++] = c;
    }
}

int sentinel_format_cmd(char *buf, size_t n, const char *cmd, const char *arg)
{
    if (!buf || n < 16 || !cmd || !*cmd) return -1;

    char payload[SENTINEL_LINE_MAX];
    size_t p = 0;
    const char *prefix = "CMD,";
    while (*prefix && p + 1 < sizeof(payload)) payload[p++] = *prefix++;
    append_sanitized(payload, sizeof(payload), &p, cmd);
    if (arg && *arg) {
        if (p + 1 < sizeof(payload)) payload[p++] = ',';
        append_sanitized(payload, sizeof(payload), &p, arg);
    }
    payload[p] = '\0';

    uint16_t crc = sentinel_crc16((const uint8_t *)payload, p);
    int written = snprintf(buf, n, "$%s*%04X\n", payload, (unsigned)crc);
    if (written < 0 || (size_t)written >= n) return -1;
    return written;
}
