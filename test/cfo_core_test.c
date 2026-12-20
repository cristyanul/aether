#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "cfo_core.h"

#define PI_F 3.14159265358979323846f

static uint8_t ble_whiten_byte(uint8_t b, uint8_t *lfsr)
{
    uint8_t out = 0;
    for (int i = 0; i < 8; i++) {
        uint8_t bit = (uint8_t)(((*lfsr >> 6) & 1u) ^ ((b >> i) & 1u));
        out |= (uint8_t)(bit << i);
        uint8_t fb = (uint8_t)((*lfsr >> 6) & 1u);
        *lfsr = (uint8_t)(((*lfsr << 1) & 0x7Fu) | fb);
        if (fb) *lfsr ^= 0x10u;
    }
    return out;
}

int main(void)
{
    // Synthesize a 1 MS/s BLE ch-37 advertising packet with +12,500 Hz CFO.
    const uint8_t ch = 37;
    const uint8_t mac_be[6] = { 0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33 };
    uint8_t pdu[8];
    pdu[0] = 0x42; // ADV_NONCONN_IND, TxAdd=1
    pdu[1] = 0x06; // length = 6 (AdvA only)
    for (int i = 0; i < 6; i++) pdu[2 + i] = mac_be[5 - i];

    uint8_t lfsr = (uint8_t)(0x40u | (ch & 0x3Fu));
    for (int i = 0; i < 8; i++) pdu[i] = ble_whiten_byte(pdu[i], &lfsr);

    uint8_t bits[160];
    int nb = 0;
    // Preamble (16 bits alternating)
    for (int i = 0; i < 16; i++) bits[nb++] = (uint8_t)(i & 1);
    // Access Address 0x8E89BED6 LSB-first
    uint32_t aa = 0x8E89BED6u;
    for (int i = 0; i < 32; i++) bits[nb++] = (uint8_t)((aa >> i) & 1u);
    // Whitened header + AdvA
    for (int by = 0; by < 8; by++) {
        for (int b = 0; b < 8; b++) bits[nb++] = (uint8_t)((pdu[by] >> b) & 1u);
    }
    // Pad tail
    while (nb < 160) bits[nb++] = 0;

    // GFSK modulate: +/-250 kHz deviation + 12.5 kHz CFO at 1 MS/s (fs=1MHz).
    const float cfo_true = 12500.0f;
    const float dev_hz = 250000.0f;
    int16_t iq[160 * 2];
    float phase = 0.0f;
    for (int i = 0; i < 160; i++) {
        float f = cfo_true + (bits[i] ? dev_hz : -dev_hz);
        phase += 2.0f * PI_F * f / 1000000.0f;
        iq[i * 2]     = (int16_t)lroundf(200.0f * cosf(phase));
        iq[i * 2 + 1] = (int16_t)lroundf(200.0f * sinf(phase));
    }

    uint8_t got_mac[6] = {0};
    int32_t got_cfo = 0;
    int8_t got_rssi = 0;
    bool ok = cfo_estimate_ble_adv(iq, 160, 1000000u, ch, 0, got_mac, &got_cfo, &got_rssi);
    assert(ok);
    for (int i = 0; i < 6; i++) assert(got_mac[i] == mac_be[i]);
    assert(abs(got_cfo - (int32_t)cfo_true) <= 1500);

    // Pure noise should be rejected.
    int16_t noise[160 * 2] = {0};
    assert(!cfo_estimate_ble_adv(noise, 160, 1000000u, ch, 0, got_mac, &got_cfo, &got_rssi));

    printf("OK\n");
    return 0;
}
