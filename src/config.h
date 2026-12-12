/*
 * All pins, rates and calibration values. Change sensors here.
 *
 * ESP32-C3 ADC: only ADC1 (GPIO0...GPIO4) is usable, ADC2 reads are unreliable on the C3.
 * Input range is 0 ... ~2.5 V at 11 dB attenuation: scale every analog input below that.
 * GPIO2 is free on purpose: it is a strapping pin and must be high at reset.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---- Display link (VDO_ESP32S3_Display, UART1 RX IO17). The display only receives. */
#define DISPLAY_UART_NUM        0
#define DISPLAY_TX_PIN          21      /* Boot ROM log also comes out here; the display rejects it. */
#define DISPLAY_RX_PIN          -1
#define DISPLAY_BAUD            115200
#define SEND_PERIOD_MS          100     /* One line with all values each 100 ms (10 Hz). */

/* ---- GPS (u-blox, UBX NAV-PVT) */
#define GPS_UART_NUM            1
#define GPS_TX_PIN              7       /* C3 TX -> GPS RX */
#define GPS_RX_PIN              6       /* C3 RX <- GPS TX */
#define GPS_BAUD                115200  /* Must match the baud rate stored in the module. */
#define GPS_CONFIGURE           1       /* 1: at boot, enable NAV-PVT and set the rate (RAM only). */
#define GPS_RATE_MS             100     /* Navigation rate. M8 with all GNSS: 200 ms is safer. */
#define GPS_TIMEOUT_MS          1500    /* No valid PVT for this long: GPS=0. */
#define GPS_MIN_FIX             3       /* fixType >= this counts as fix (2 = 2D, 3 = 3D). */

/* ---- IMU (BMI160, I2C) for dead reckoning. 0 = no IMU: speed holds while GPS is lost. */
#define IMU_ENABLED             1
#define IMU_PERIOD_MS           10      /* Loop rate; the BMI160 runs at 100 Hz. */
#define IMU_SDA_PIN             8       /* Strapping pin: the I2C pull-up keeps it high, fine. */
#define IMU_SCL_PIN             10
#define IMU_I2C_ADDR            0x69    /* 0x68 if SDO is tied to GND. */
#define IMU_FORWARD_AXIS        0       /* Sensor axis that points to the vehicle front: 0 X, 1 Y, 2 Z. */
#define IMU_FORWARD_SIGN        1       /* -1 if that axis points to the rear. */
#define IMU_UP_AXIS             2       /* Sensor axis that points up (roughly; tilt is measured). */
#define IMU_UP_SIGN             1       /* -1 if that axis points down. */
#define IMU_CAL_SAMPLES         100     /* At boot, vehicle at rest: gyro bias average (1 s). */
#define IMU_PITCH_TAU           5.0f    /* s; longer = trusts the gyro more, shorter = the accel. */

/* ---- Speed fusion tuning (see fusion.h) */
#define FUSION_ACCEL_NOISE      0.5f    /* m/s^2, IMU acceleration noise (after mounting). */
#define FUSION_BIAS_DRIFT       0.01f   /* m/s^2 per sqrt(s), IMU bias random walk. */
#define FUSION_NO_IMU_NOISE     3.0f    /* m/s^2, assumed vehicle accel without IMU. */
#define FUSION_MIN_SACC         0.1f    /* m/s, lower bound for the GPS speed accuracy. */

/* ---- Analog sensors. Set a pin to -1 to disable the sensor: its key is not sent. */
#define ADC_FILTER_ALPHA        0.2f    /* Exponential smoothing per read, 1 = no filter. */
#define NTC_VREF_MV             3300.0f /* Supply of the NTC pull-ups. */

/* Bosch combined pressure/temperature sensor (e.g. 0 261 230 340): NTC + 0.5...4.5 V pressure. */
#define BOSCH_TEMP_PIN          0
#define BOSCH_TEMP_PULLUP_OHM   1000.0f /* Pull-up from NTC_VREF to the NTC pin. */
#define BOSCH_NTC_R25           2057.0f /* NTC resistance at 25 °C: placeholder, take it from the data sheet. */
#define BOSCH_NTC_BETA          3500.0f /* Beta value; fit it to two points of the data sheet. */
#define BOSCH_PRESS_PIN         1
#define BOSCH_PRESS_DIV         (10.0f / (10.0f + 10.0f)) /* Divider 5 V -> ADC: R2/(R1+R2). */
#define BOSCH_PRESS_V0          0.5f    /* Output voltage at BOSCH_PRESS_P0. */
#define BOSCH_PRESS_V1          4.5f    /* Output voltage at BOSCH_PRESS_P1. */
#define BOSCH_PRESS_P0          0.0f    /* bar */
#define BOSCH_PRESS_P1          10.0f   /* bar, placeholder: depends on the part number. */

/* Coolant temperature: second NTC (VDO sender or similar), same pull-up circuit. */
#define WATER_TEMP_PIN          3
#define WATER_PULLUP_OHM        1000.0f
#define WATER_NTC_R25           2057.0f
#define WATER_NTC_BETA          3500.0f

/* Battery voltage */
#define BAT_PIN                 4
#define BAT_DIV                 (15.0f / (100.0f + 15.0f)) /* R2/(R1+R2): 19 V -> 2.5 V. */
#define BAT_CAL                 1.00f   /* Trim factor: measured / displayed. */

/* Debug log on USB CDC (ESP_LOGx). */
#define DEBUG_ENABLED           1

#endif /* CONFIG_H */
