// BLE tracker classification — pure, host-testable. See tracker_id.h.

#include "tracker_id.h"

uint8_t tracker_identify(const uint8_t *data, uint8_t len)
{
    if (!data) return DC_TRK_NONE;

    // AD structures: [len][type][value(len-1)]...
    for (int i = 0; i + 1 < len; ) {
        uint8_t l = data[i];
        if (l == 0 || i + 1 + l > len) break;
        uint8_t t = data[i + 1];
        const uint8_t *v = &data[i + 2];
        int vl = l - 1;                       // bytes of value after the type

        if (t == 0xFF && vl >= 2) {           // Manufacturer Specific Data
            uint16_t company = (uint16_t)(v[0] | (v[1] << 8));
            // Apple Find My, separated / offline-finding advert: after the 0x004C
            // company id, payload type 0x12 with length 0x19 (25). This is the
            // unpaired-AirTag/Chipolo signal — NOT "nearby" (0x10) Apple chatter.
            // The offline-finding frame is only sent when away from the owner, so
            // it is the DULT separated state.
            if (company == 0x004C && vl >= 4 && v[2] == 0x12 && v[3] == 0x19)
                return DC_TRK_APPLE_FINDMY | TRK_F_SEPARATED;
            // Note: a bare Samsung company id (0x0075) is deliberately NOT treated
            // as a tracker — it covers every Galaxy phone/earbud. SmartTags are
            // recognized by their service-data UUID below instead.
        }

        if (t == 0x16 && vl >= 2) {           // Service Data - 16-bit UUID
            uint16_t uuid = (uint16_t)(v[0] | (v[1] << 8));
            // A Samsung SmartTag sends 0xFD5A always; the low three bits of the first byte are its state.
            // 2 and 3: without its owner for a while. The others: with the owner, or only just lost.
            if (uuid == 0xFD5A) {
                uint8_t state = vl >= 3 ? v[2] & 7 : 0;
                return DC_TRK_SAMSUNG | (state == 2 || state == 3 ? TRK_F_SEPARATED : 0);
            }
            // Tile advertises continuously; separation is not encoded, so kind only.
            if (uuid == 0xFEED || uuid == 0xFEEC) return DC_TRK_TILE;
            // Google Find My Device Network (FMDN) over Eddystone UUID 0xFEAA:
            // frame type 0x40 = nearby/normal, 0x41 = unwanted-tracking / separated.
            if (uuid == 0xFEAA && vl >= 3) {
                if (v[2] == 0x41) return DC_TRK_GOOGLE_FMDN | TRK_F_SEPARATED;
                if (v[2] == 0x40) return DC_TRK_GOOGLE_FMDN;
            }
            // The common format of the IETF draft (DULT): the network, then the near-owner bit.
            if (uuid == 0xFCB2 && vl >= 4) {
                uint8_t kind = v[2] == 1 ? DC_TRK_APPLE_FINDMY : v[2] == 2 ? DC_TRK_GOOGLE_FMDN : DC_TRK_OTHER;
                return kind | (v[3] & 1 ? 0 : TRK_F_SEPARATED);
            }
            // Chipolo's own network. Its newer tags are on Apple's or Google's, and count as those.
            if (uuid == 0xFE33) return DC_TRK_CHIPOLO;
        }

        if (t == 0x02 || t == 0x03) {         // List of 16-bit service UUIDs
            for (int k = 0; k + 1 < vl; k += 2) {
                uint16_t uuid = (uint16_t)(v[k] | (v[k + 1] << 8));
                if (uuid == 0xFEED || uuid == 0xFEEC) return DC_TRK_TILE;
                if (uuid == 0xFE33) return DC_TRK_CHIPOLO;
            }
        }

        i += 1 + l;
    }
    return DC_TRK_NONE;
}

uint8_t tracker_classify(const uint8_t *data, uint8_t len)
{
    return tracker_identify(data, len) & TRK_KIND_MASK;
}
