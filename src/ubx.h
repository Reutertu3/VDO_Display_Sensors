/*
 * u-blox UBX protocol: frame parser (checksum checked) and NAV-PVT payload.
 * No Arduino dependencies, so test/host_test.cpp can run it on a PC.
 */
#ifndef UBX_H
#define UBX_H

#include <stddef.h>
#include <stdint.h>

/* UBX-NAV-PVT payload (92 bytes, u-blox M8/M9/M10). Natural alignment matches the wire layout. */
typedef struct {
    uint32_t iTOW;      /* ms */
    uint16_t year;
    uint8_t  month, day, hour, min, sec;
    uint8_t  valid;
    uint32_t tAcc;      /* ns */
    int32_t  nano;      /* ns */
    uint8_t  fixType;   /* 0 none, 1 DR, 2 2D, 3 3D, 4 GNSS+DR, 5 time */
    uint8_t  flags;     /* bit 0: gnssFixOK */
    uint8_t  flags2;
    uint8_t  numSV;
    int32_t  lon, lat;  /* 1e-7 deg */
    int32_t  height, hMSL;  /* mm */
    uint32_t hAcc, vAcc;    /* mm */
    int32_t  velN, velE, velD;  /* mm/s */
    int32_t  gSpeed;    /* mm/s, 2D ground speed */
    int32_t  headMot;   /* 1e-5 deg */
    uint32_t sAcc;      /* mm/s, speed accuracy */
    uint32_t headAcc;   /* 1e-5 deg */
    uint16_t pDOP;      /* 0.01 */
    uint8_t  flags3;
    uint8_t  reserved[5];
    int32_t  headVeh;
    int16_t  magDec;
    uint16_t magAcc;
} ubx_nav_pvt_t;

static_assert(sizeof(ubx_nav_pvt_t) == 92, "NAV-PVT layout");
static_assert(offsetof(ubx_nav_pvt_t, gSpeed) == 60, "NAV-PVT layout");
static_assert(offsetof(ubx_nav_pvt_t, sAcc) == 68, "NAV-PVT layout");

#define UBX_MAX_PAYLOAD 128     /* Longer frames are skipped; we only need NAV-PVT. */

typedef struct {
    uint8_t state;
    uint8_t cls, id;
    uint16_t len, pos;
    uint8_t ck_a, ck_b;
    uint8_t payload[UBX_MAX_PAYLOAD];
} ubx_parser_t;

/* Feed one byte. Returns true when a complete NAV-PVT frame with a valid checksum
 * arrived; it is then copied to *pvt. Other frames and NMEA are ignored. */
bool ubx_feed(ubx_parser_t *p, uint8_t c, ubx_nav_pvt_t *pvt);

/* Build a UBX frame (header, length, payload, checksum) into out. Returns its length. */
size_t ubx_frame(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len, uint8_t *out);

#endif /* UBX_H */
