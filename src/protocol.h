/*
 * Line protocol of VDO_ESP32S3_Display (main/serialdata.h there):
 *
 *     KEY=VALUE[,KEY=VALUE...]*HH\n     HH = XOR of all bytes before '*', max 127 chars
 *
 *   SPD km/h, WTR °C, OIL °C, BAT V, GPS 0/1. Extra keys (OIP) are ignored by the display.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <string.h>
#include <stdint.h>
#include <stdio.h>

#define PROTO_LINE_MAX 128

typedef struct {
    char buf[PROTO_LINE_MAX];
    int len;
} proto_line_t;

/* Append ",KEY=VALUE". Fields that do not fit are dropped. */
static inline void proto_add(proto_line_t *l, const char *key, const char *fmt, double value)
{
    char item[32];
    int n = snprintf(item, sizeof(item), "%s%s=", l->len ? "," : "", key);
    n += snprintf(item + n, sizeof(item) - n, fmt, value);
    if (n < (int)sizeof(item) && l->len + n < PROTO_LINE_MAX - 5) {   /* room for "*HH\n\0" */
        memcpy(l->buf + l->len, item, n);
        l->len += n;
    }
}

/* Append "*HH\n" and return the finished line. */
static inline const char *proto_finish(proto_line_t *l)
{
    uint8_t sum = 0;
    for (int i = 0; i < l->len; i++) sum ^= (uint8_t)l->buf[i];
    snprintf(l->buf + l->len, PROTO_LINE_MAX - l->len, "*%02X\n", sum);
    l->len += 4;
    return l->buf;
}

#endif /* PROTOCOL_H */
