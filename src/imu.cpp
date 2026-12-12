/*
 * BMI160 accelerometer + gyro over I2C: forward acceleration for the speed fusion,
 * with gravity removed through the pitch estimate (pitch.h).
 *
 * At boot the vehicle should stand still for ~1 s: the gyro bias is averaged then.
 * If it moves at boot, the pitch filter's accel correction pulls the error back (with GPS).
 */
#include "config.h"
#if IMU_ENABLED
#include <Arduino.h>
#include <Wire.h>
#include "esp_log.h"
#include "pitch.h"

static_assert(IMU_FORWARD_AXIS != IMU_UP_AXIS, "forward and up must be different axes");

static const char *TAG = "imu";

#define REG_CHIP_ID     0x00
#define REG_DATA        0x0C    /* gyro X,Y,Z then accel X,Y,Z, 16 bit LE each */
#define REG_ACC_CONF    0x40
#define REG_ACC_RANGE   0x41
#define REG_GYR_CONF    0x42
#define REG_GYR_RANGE   0x43
#define REG_CMD         0x7E
#define CHIP_ID         0xD1
#define ACC_LSB_PER_G   8192.0f /* +-4 g */
#define GYR_LSB_PER_DPS 131.2f  /* +-250 deg/s */

typedef struct { float x, y, z; } vec3_t;

static vec3_t s_fwd, s_up, s_left;  /* vehicle axes in sensor coordinates */
static vec3_t s_gyro_bias;          /* rad/s */
static pitch_est_t s_pitch;

static float dot(vec3_t a, vec3_t b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static vec3_t cross(vec3_t a, vec3_t b)
{
    return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}
static vec3_t axis(int index, int sign)
{
    vec3_t v = { 0, 0, 0 };
    (&v.x)[index] = (float)sign;
    return v;
}

static bool write_reg(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(IMU_I2C_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

static bool read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    Wire.beginTransmission(IMU_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)IMU_I2C_ADDR, (uint8_t)len) != len) return false;
    for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
    return true;
}

/* Gyro in rad/s (bias not removed), accel in m/s^2, sensor coordinates. */
static bool read_raw(vec3_t *gyro, vec3_t *acc)
{
    uint8_t d[12];
    if (!read_regs(REG_DATA, d, sizeof(d))) return false;
    float v[6];
    for (int i = 0; i < 6; i++) v[i] = (int16_t)(d[2 * i] | (d[2 * i + 1] << 8));
    const float gs = DEG_TO_RAD / GYR_LSB_PER_DPS, as = PITCH_G / ACC_LSB_PER_G;
    *gyro = { v[0] * gs, v[1] * gs, v[2] * gs };
    *acc = { v[3] * as, v[4] * as, v[5] * as };
    return true;
}

bool imu_init(void)
{
    s_fwd = axis(IMU_FORWARD_AXIS, IMU_FORWARD_SIGN);
    s_up = axis(IMU_UP_AXIS, IMU_UP_SIGN);
    s_left = cross(s_up, s_fwd);

    Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, 400000);
    uint8_t id = 0;
    if (!read_regs(REG_CHIP_ID, &id, 1) || id != CHIP_ID) {
        ESP_LOGE(TAG, "BMI160 not found at 0x%02X (chip id 0x%02X)", IMU_I2C_ADDR, id);
        return false;
    }
    write_reg(REG_CMD, 0xB6);           /* soft reset */
    delay(10);
    bool ok = write_reg(REG_ACC_CONF, 0x28)     /* 100 Hz, normal filter */
           && write_reg(REG_ACC_RANGE, 0x05)    /* +-4 g */
           && write_reg(REG_GYR_CONF, 0x28)     /* 100 Hz, normal filter */
           && write_reg(REG_GYR_RANGE, 0x03)    /* +-250 deg/s */
           && write_reg(REG_CMD, 0x11);         /* accel normal mode */
    delay(10);
    ok = ok && write_reg(REG_CMD, 0x15);        /* gyro normal mode */
    delay(100);                                 /* gyro start-up: 80 ms max */
    if (!ok) return false;

    vec3_t g, a, gsum = { 0, 0, 0 }, asum = { 0, 0, 0 };
    int n = 0;
    for (int i = 0; i < IMU_CAL_SAMPLES; i++, delay(10)) {
        if (!read_raw(&g, &a)) continue;
        gsum = { gsum.x + g.x, gsum.y + g.y, gsum.z + g.z };
        asum = { asum.x + a.x, asum.y + a.y, asum.z + a.z };
        n++;
    }
    if (n == 0) return false;
    s_gyro_bias = { gsum.x / n, gsum.y / n, gsum.z / n };
    pitch_init(&s_pitch, dot(asum, s_fwd) / n, dot(asum, s_up) / n, IMU_PITCH_TAU);
    ESP_LOGI(TAG, "BMI160 ready, pitch %.1f deg", s_pitch.theta * RAD_TO_DEG);
    return true;
}

/* a_ref: vehicle acceleration from GPS speed (m/s^2), have_ref false without GPS.
 * Reads the latest sample (100 Hz ODR, same as the loop). false only on I2C error. */
bool imu_read_forward_accel(float *accel, float a_ref, bool have_ref)
{
    vec3_t g, a;
    if (!read_raw(&g, &a)) return false;
    g = { g.x - s_gyro_bias.x, g.y - s_gyro_bias.y, g.z - s_gyro_bias.z };
    *accel = pitch_update(&s_pitch, dot(a, s_fwd), dot(a, s_up), dot(g, s_left),
                          a_ref, have_ref, IMU_PERIOD_MS / 1000.0f);
    return true;
}

float imu_pitch_deg(void) { return s_pitch.theta * RAD_TO_DEG; }
#endif /* IMU_ENABLED */
