#include "ubx.h"
#include <string.h>

enum { S_SYNC1, S_SYNC2, S_CLS, S_ID, S_LEN1, S_LEN2, S_PAYLOAD, S_CKA, S_CKB };

bool ubx_feed(ubx_parser_t *p, uint8_t c, ubx_nav_pvt_t *pvt)
{
    if (p->state >= S_CLS && p->state <= S_PAYLOAD) {
        p->ck_a += c;
        p->ck_b += p->ck_a;
    }
    switch (p->state) {
    case S_SYNC1: if (c == 0xB5) p->state = S_SYNC2; return false;
    case S_SYNC2: p->state = (c == 0x62) ? S_CLS : (c == 0xB5 ? S_SYNC2 : S_SYNC1);
                  p->ck_a = p->ck_b = 0; return false;
    case S_CLS:   p->cls = c; p->state = S_ID; return false;
    case S_ID:    p->id = c; p->state = S_LEN1; return false;
    case S_LEN1:  p->len = c; p->state = S_LEN2; return false;
    case S_LEN2:  p->len |= (uint16_t)c << 8; p->pos = 0;
                  p->state = p->len ? S_PAYLOAD : S_CKA; return false;
    case S_PAYLOAD:
        if (p->pos < UBX_MAX_PAYLOAD) p->payload[p->pos] = c;
        if (++p->pos >= p->len) p->state = S_CKA;
        return false;
    case S_CKA:
        p->state = (c == p->ck_a) ? S_CKB : S_SYNC1;
        return false;
    case S_CKB:
        p->state = S_SYNC1;
        if (c != p->ck_b || p->cls != 0x01 || p->id != 0x07 || p->len != sizeof(ubx_nav_pvt_t)) {
            return false;
        }
        memcpy(pvt, p->payload, sizeof(ubx_nav_pvt_t));
        return true;
    }
    p->state = S_SYNC1;
    return false;
}

size_t ubx_frame(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len, uint8_t *out)
{
    out[0] = 0xB5; out[1] = 0x62; out[2] = cls; out[3] = id;
    out[4] = len & 0xFF; out[5] = len >> 8;
    memcpy(out + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < 6u + len; i++) { a += out[i]; b += a; }
    out[6 + len] = a;
    out[7 + len] = b;
    return 8u + len;
}
