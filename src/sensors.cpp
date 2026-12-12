#include <Arduino.h>
#include "config.h"
#include "sensors.h"

analog_sensor_t SENSORS[] = {
    { "OIL", BOSCH_TEMP_PIN, [](float mv) {
          return ntc_temp_c(mv, NTC_VREF_MV, BOSCH_TEMP_PULLUP_OHM, BOSCH_NTC_R25, BOSCH_NTC_BETA); } },
    { "OIP", BOSCH_PRESS_PIN, [](float mv) {
          return linear_sensor(mv, BOSCH_PRESS_DIV, BOSCH_PRESS_V0, BOSCH_PRESS_V1, BOSCH_PRESS_P0, BOSCH_PRESS_P1); } },
    { "WTR", WATER_TEMP_PIN, [](float mv) {
          return ntc_temp_c(mv, NTC_VREF_MV, WATER_PULLUP_OHM, WATER_NTC_R25, WATER_NTC_BETA); } },
    { "BAT", BAT_PIN, [](float mv) { return mv / 1000.0f / BAT_DIV * BAT_CAL; } },
};
const int SENSOR_COUNT = sizeof(SENSORS) / sizeof(SENSORS[0]);

void sensors_init(void)
{
    analogReadResolution(12);
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (SENSORS[i].pin >= 0) analogSetPinAttenuation(SENSORS[i].pin, ADC_11db);
    }
}

void sensors_read(void)
{
    for (int i = 0; i < SENSOR_COUNT; i++) {
        analog_sensor_t *s = &SENSORS[i];
        if (s->pin < 0) continue;
        float v = s->convert((float)analogReadMilliVolts(s->pin));   /* eFuse-calibrated */
        if (!isfinite(v)) { s->valid = false; continue; }
        s->value = s->valid ? s->value + ADC_FILTER_ALPHA * (v - s->value) : v;
        s->valid = true;
    }
}
