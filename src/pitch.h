/*
 * Pitch estimate and gravity removal for the forward acceleration.
 *
 * Vehicle frame: x forward, y left, z up. Pitch theta > 0 = nose up.
 * The accelerometer measures  f_x = a + g sin(theta),  f_z = g cos(theta)  (+ bumps).
 *
 * Complementary filter:
 *   gyro:  theta += -w_y * dt                     (nose-up = negative rate about +y)
 *   accel: theta -> atan2(f_x - a_ref, f_z)       with time constant tau
 * a_ref is the true vehicle acceleration from GPS speed. Without it, the accelerometer cannot
 * tell braking from a downhill slope, so the filter runs on the gyro alone.
 * theta holds mount tilt and road slope together: no separate mount calibration.
 * No Arduino dependencies: test/host_test.cpp runs it on a PC.
 */
#ifndef PITCH_H
#define PITCH_H

#include <math.h>

#define PITCH_G 9.80665f

typedef struct {
    float theta;    /* rad */
    float tau;      /* s, accel correction time constant */
} pitch_est_t;

/* Start from the accelerometer at rest. */
static inline void pitch_init(pitch_est_t *p, float fx, float fz, float tau)
{
    p->theta = atan2f(fx, fz);
    p->tau = tau;
}

/* One step. fx, fz in m/s^2, wy in rad/s. Returns forward acceleration without gravity. */
static inline float pitch_update(pitch_est_t *p, float fx, float fz, float wy,
                                 float a_ref, bool have_ref, float dt)
{
    p->theta -= wy * dt;
    if (have_ref) {
        float k = dt / (p->tau + dt);
        p->theta += k * (atan2f(fx - a_ref, fz) - p->theta);
    }
    return fx - PITCH_G * sinf(p->theta);
}

#endif /* PITCH_H */
