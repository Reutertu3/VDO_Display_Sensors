/*
 * PC check of the pure logic: UBX parser, speed fusion, pitch, protocol line, sensor math.
 *
 *     g++ -std=c++17 -Wall -Isrc test/host_test.cpp src/ubx.cpp -o /tmp/host_test && /tmp/host_test
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "fusion.h"
#include "pitch.h"
#include "protocol.h"
#include "sensors.h"
#include "ubx.h"

static void test_ubx(void)
{
    ubx_nav_pvt_t in = {}, out = {};
    in.fixType = 3; in.flags = 1; in.gSpeed = 27778; in.sAcc = 150;
    uint8_t frame[8 + 92], junk[] = "$GNRMC,abc*00\r\n";
    size_t n = ubx_frame(0x01, 0x07, (uint8_t *)&in, sizeof(in), frame);

    /* Another UBX frame (ACK) and NMEA in front must not disturb the parser. */
    uint8_t ack_payload[] = { 0x06, 0x01 }, ack[10];
    ubx_frame(0x05, 0x01, ack_payload, 2, ack);
    ubx_parser_t p = {};
    for (uint8_t c : junk) assert(!ubx_feed(&p, c, &out));
    for (uint8_t c : ack) assert(!ubx_feed(&p, c, &out));
    int got = 0;
    for (size_t i = 0; i < n; i++) got += ubx_feed(&p, frame[i], &out);
    assert(got == 1 && out.gSpeed == 27778 && out.sAcc == 150);

    frame[20] ^= 0xFF;   /* corrupt payload: checksum must reject it */
    got = 0;
    for (size_t i = 0; i < n; i++) got += ubx_feed(&p, frame[i], &out);
    assert(got == 0);
}

static void test_fusion(void)
{
    speed_fusion_t f;
    fusion_init(&f, 0.5f, 0.01f, 3.0f, 0.1f);

    /* GPS 20 m/s at 10 Hz, IMU at 100 Hz with 0.3 m/s^2 bias: filter tracks and learns b. */
    for (int i = 0; i < 3000; i++) {
        fusion_predict(&f, 0.01f, 0.3f, true);
        if (i % 10 == 0) fusion_update(&f, 20.0f, 0.3f);
    }
    assert(fabsf(f.v - 20.0f) < 0.2f);
    assert(fabsf(f.b - 0.3f) < 0.05f);

    /* Tunnel: 10 s of IMU only. Learned bias keeps the drift small. */
    for (int i = 0; i < 1000; i++) fusion_predict(&f, 0.01f, 0.3f, true);
    assert(fabsf(f.v - 20.0f) < 1.0f);

    /* No IMU: speed holds, never negative. */
    fusion_init(&f, 0.5f, 0.01f, 3.0f, 0.1f);
    fusion_update(&f, 15.0f, 0.2f);
    fusion_predict(&f, 1.0f, 0.0f, false);
    assert(fabsf(f.v - 15.0f) < 0.1f);
    fusion_update(&f, -5.0f, 0.1f);
    assert(f.v >= 0.0f);
}

static void test_pitch(void)
{
    const float g = PITCH_G, deg = 3.14159265f / 180.0f, dt = 0.01f;
    pitch_est_t p;

    /* 5 deg uphill, constant speed: gravity removed, forward accel ~ 0. */
    float fx = g * sinf(5 * deg), fz = g * cosf(5 * deg);
    pitch_init(&p, fx, fz, 5.0f);
    for (int i = 0; i < 1000; i++) assert(fabsf(pitch_update(&p, fx, fz, 0, 0, true, dt)) < 0.01f);

    /* Flat, accelerating 2 m/s^2 with GPS reference: pitch stays 0, accel 2. */
    pitch_init(&p, 0, g, 5.0f);
    float a = 0;
    for (int i = 0; i < 2000; i++) a = pitch_update(&p, 2.0f, g, 0, 2.0f, true, dt);
    assert(fabsf(p.theta) < 0.1f * deg && fabsf(a - 2.0f) < 0.02f);

    /* Without the reference the accelerometer must not turn braking into a slope. */
    for (int i = 0; i < 2000; i++) a = pitch_update(&p, -3.0f, g, 0, 0, false, dt);
    assert(fabsf(a + 3.0f) < 0.02f);

    /* Driving onto a 5 deg ramp in 1 s, no GPS: gyro alone tracks it (nose-up = -w_y). */
    for (int i = 0; i < 100; i++) {
        float th = (i + 1) * 0.05f * deg;
        a = pitch_update(&p, g * sinf(th), g * cosf(th), -5.0f * deg, 0, false, dt);
    }
    assert(fabsf(p.theta - 5 * deg) < 0.05f * deg && fabsf(a) < 0.02f);
}

static void test_protocol(void)
{
    proto_line_t l = {};
    proto_add(&l, "SPD", "%.1f", 87.5);
    proto_add(&l, "GPS", "%.0f", 1);
    const char *s = proto_finish(&l);
    const char *star = strchr(s, '*');
    uint8_t sum = 0;
    for (const char *c = s; c < star; c++) sum ^= (uint8_t)*c;
    char hh[3];
    snprintf(hh, sizeof(hh), "%02X", sum);
    assert(strncmp(s, "SPD=87.5,GPS=1*", 15) == 0 && strncmp(star + 1, hh, 2) == 0);
    assert(s[l.len - 1] == '\n' && (int)strlen(s) == l.len);

    /* Overlong content is dropped, line stays within the display's 127 chars. */
    proto_line_t big = {};
    for (int i = 0; i < 40; i++) proto_add(&big, "XXXX", "%.1f", 12345.6);
    proto_finish(&big);
    assert(big.len <= 127);
}

static void test_sensors(void)
{
    /* NTC at R25 reads 25 °C; half the supply means R = pull-up. */
    assert(fabsf(ntc_temp_c(3300.0f * 2057.0f / 3057.0f, 3300.0f, 1000.0f, 2057.0f, 3500.0f) - 25.0f) < 0.01f);
    assert(isnan(ntc_temp_c(3300.0f, 3300.0f, 1000.0f, 2057.0f, 3500.0f)));   /* open */
    /* 0.5...4.5 V -> 0...10 bar behind a 1:2 divider: 1250 mV at the ADC = 2.5 V = 5 bar. */
    assert(fabsf(linear_sensor(1250.0f, 0.5f, 0.5f, 4.5f, 0.0f, 10.0f) - 5.0f) < 1e-4f);
    assert(isnan(linear_sensor(0.0f, 0.5f, 0.5f, 4.5f, 0.0f, 10.0f)));         /* broken wire */
}

int main(void)
{
    test_ubx();
    test_fusion();
    test_pitch();
    test_protocol();
    test_sensors();
    puts("host_test: all passed");
    return 0;
}
