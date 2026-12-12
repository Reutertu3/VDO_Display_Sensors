/*
 * ESP32-C3 sensor bridge for VDO_ESP32S3_Display.
 *
 * Reads u-blox NAV-PVT, an optional IMU and the analog sensors, fuses the speed and
 * sends one protocol line (protocol.h) to the display each SEND_PERIOD_MS.
 */
#include <Arduino.h>
#include "esp_log.h"
#include "config.h"
#include "fusion.h"
#include "protocol.h"
#include "sensors.h"
#include "ubx.h"

static const char *TAG = "bridge";

static HardwareSerial displaySerial(DISPLAY_UART_NUM);
static HardwareSerial gpsSerial(GPS_UART_NUM);

static ubx_parser_t ubx;
static speed_fusion_t fusion;
static uint32_t last_fix_ms;
static bool ever_fixed;

/* Vehicle acceleration from consecutive GPS speeds: reference for the IMU pitch filter. */
static float gps_accel;
static uint32_t gps_accel_ms;
static bool gps_accel_ever;

#if IMU_ENABLED
/* imu.cpp (BMI160). Forward acceleration in m/s^2, gravity removed; false on I2C error. */
static bool imu_ok;
bool imu_init(void);
bool imu_read_forward_accel(float *accel, float a_ref, bool have_ref);
float imu_pitch_deg(void);
#endif

static void gps_send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
    uint8_t frame[8 + 32];
    gpsSerial.write(frame, ubx_frame(cls, id, payload, len, frame));
    gpsSerial.flush();
    delay(50);
}

/* Enable NAV-PVT and set the rate, in RAM only (a power cycle restores the module).
 * Both command sets are sent: M9/M10 use CFG-VALSET, M8 uses CFG-MSG/CFG-RATE.
 * The module rejects (NAKs) the set it does not know. */
static void gps_configure(void)
{
    const uint16_t r = GPS_RATE_MS;
    const uint8_t valset[] = {
        0x00, 0x01, 0x00, 0x00,                       /* version, layer RAM, reserved */
        0x07, 0x00, 0x91, 0x20, 0x01,                 /* CFG-MSGOUT-UBX_NAV_PVT_UART1 = 1 */
        0x01, 0x00, 0x21, 0x30, r & 0xFF, r >> 8,     /* CFG-RATE-MEAS = GPS_RATE_MS */
        0x02, 0x00, 0x74, 0x10, 0x00,                 /* CFG-UART1OUTPROT-NMEA = 0 */
    };
    gps_send(0x06, 0x8A, valset, sizeof(valset));

    const uint8_t msg[] = { 0x01, 0x07, 0x01 };       /* NAV-PVT each solution */
    gps_send(0x06, 0x01, msg, sizeof(msg));
    const uint8_t rate[] = { r & 0xFF, r >> 8, 0x01, 0x00, 0x01, 0x00 };
    gps_send(0x06, 0x08, rate, sizeof(rate));
}

static void poll_gps(uint32_t now)
{
    static uint32_t prev_itow;
    static float prev_speed;
    static bool have_prev;
    ubx_nav_pvt_t pvt;
    while (gpsSerial.available()) {
        if (!ubx_feed(&ubx, gpsSerial.read(), &pvt)) continue;
        bool fix = pvt.fixType >= GPS_MIN_FIX && (pvt.flags & 0x01);
        float speed = pvt.gSpeed / 1000.0f;
        if (fix) {
            int32_t dt_ms = (int32_t)(pvt.iTOW - prev_itow);
            if (have_prev && dt_ms > 0 && dt_ms <= 3 * GPS_RATE_MS) {
                gps_accel = (speed - prev_speed) * 1000.0f / dt_ms;
                gps_accel_ms = now;
                gps_accel_ever = true;
            }
            prev_itow = pvt.iTOW;
            prev_speed = speed;
            fusion_update(&fusion, speed, pvt.sAcc / 1000.0f);
            last_fix_ms = now;
            ever_fixed = true;
        }
        have_prev = fix;
        ESP_LOGD(TAG, "PVT fix=%d sv=%d gSpeed=%ld mm/s sAcc=%lu mm/s",
                 pvt.fixType, pvt.numSV, (long)pvt.gSpeed, (unsigned long)pvt.sAcc);
    }
}

static void send_line(uint32_t now)
{
    static uint32_t count;
    bool gps_ok = ever_fixed && (now - last_fix_ms) < GPS_TIMEOUT_MS;
    float kmh = fusion.v * 3.6f;
    if (kmh > 400.0f) kmh = 400.0f;

    proto_line_t line = {};
    proto_add(&line, "SPD", "%.1f", kmh);
    proto_add(&line, "GPS", "%.0f", gps_ok ? 1 : 0);
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (SENSORS[i].pin >= 0 && SENSORS[i].valid) {
            proto_add(&line, SENSORS[i].key, "%.1f", SENSORS[i].value);
        }
    }
    displaySerial.write((const uint8_t *)proto_finish(&line), line.len);
#if DEBUG_ENABLED
    if (++count % 10 == 0) {
        ESP_LOGI(TAG, "TX %s", line.buf);
#if IMU_ENABLED
        if (imu_ok) ESP_LOGI(TAG, "pitch %.1f deg, accel bias %.3f m/s^2", imu_pitch_deg(), fusion.b);
#endif
    }
#endif
}

void setup(void)
{
#if DEBUG_ENABLED
    delay(2000);   /* Time for the USB CDC console to attach. */
#endif
    ESP_LOGI(TAG, "ESP32-C3 sensor bridge");

    displaySerial.begin(DISPLAY_BAUD, SERIAL_8N1, DISPLAY_RX_PIN, DISPLAY_TX_PIN);
    gpsSerial.setRxBufferSize(1024);
    gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
#if GPS_CONFIGURE
    gps_configure();
#endif
    sensors_init();
    fusion_init(&fusion, FUSION_ACCEL_NOISE, FUSION_BIAS_DRIFT, FUSION_NO_IMU_NOISE, FUSION_MIN_SACC);
#if IMU_ENABLED
    imu_ok = imu_init();
    if (!imu_ok) ESP_LOGE(TAG, "IMU init failed, speed from GPS only");
#endif
}

void loop(void)
{
    static TickType_t wake = xTaskGetTickCount();
    static uint32_t last_send;
    const uint32_t now = millis();

    float accel = 0.0f;
    bool have_accel = false;
#if IMU_ENABLED
    bool have_ref = gps_accel_ever && (now - gps_accel_ms) < 3 * GPS_RATE_MS;
    have_accel = imu_ok && imu_read_forward_accel(&accel, gps_accel, have_ref);
#endif
    fusion_predict(&fusion, IMU_PERIOD_MS / 1000.0f, accel, have_accel);
    poll_gps(now);

    if (now - last_send >= SEND_PERIOD_MS) {
        last_send = now;
        sensors_read();
        send_line(now);
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
}
