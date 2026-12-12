/*
 * Analog sensors: conversion math (pure, host-testable) and the sensor table.
 * To add a sensor: add its pin/calibration to config.h and one row to SENSORS[] in sensors.cpp.
 */
#ifndef SENSORS_H
#define SENSORS_H

#include <math.h>

typedef struct {
    const char *key;               /* Protocol key, e.g. "OIL". The display ignores unknown keys. */
    int pin;                       /* -1 = disabled */
    float (*convert)(float mv);    /* ADC millivolts -> value; NAN = sensor fault */
    float value;                   /* filtered value */
    bool valid;
} analog_sensor_t;

extern analog_sensor_t SENSORS[];
extern const int SENSOR_COUNT;

void sensors_init(void);
void sensors_read(void);           /* Read and filter all enabled sensors. */

/* NTC on a pull-up divider to vref. Beta model. */
static inline float ntc_temp_c(float mv, float vref_mv, float pullup, float r25, float beta)
{
    if (mv <= 0.0f || mv >= vref_mv) return NAN;   /* short or open */
    float r = pullup * mv / (vref_mv - mv);
    return 1.0f / (1.0f / 298.15f + logf(r / r25) / beta) - 273.15f;
}

/* Linear voltage output sensor (e.g. 0.5 ... 4.5 V) behind a divider. */
static inline float linear_sensor(float mv, float div, float v0, float v1, float p0, float p1)
{
    float v = mv / 1000.0f / div;
    if (v < v0 * 0.5f) return NAN;                 /* below the live zero: wire broken */
    return p0 + (v - v0) * (p1 - p0) / (v1 - v0);
}

#endif /* SENSORS_H */
