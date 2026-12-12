/*
 * Speed fusion: Kalman filter with state [speed v (m/s), IMU accel bias b (m/s^2)].
 *
 *   predict: v += (a_imu - b) * dt     (IMU forward acceleration; without IMU v holds)
 *   update:  GPS ground speed, weighted by its own accuracy sAcc from NAV-PVT
 *
 * With GPS, the filter learns b, so dead reckoning on IMU alone (tunnel, garage)
 * drifts slowly instead of integrating the raw bias.
 * Road slope is removed before, in imu.cpp (pitch.h): a_imu is gravity-free.
 * No Arduino dependencies: test/host_test.cpp runs it on a PC.
 */
#ifndef FUSION_H
#define FUSION_H

typedef struct {
    float v, b;              /* state */
    float p00, p01, p11;     /* covariance (symmetric) */
    float accel_noise;       /* m/s^2 */
    float bias_drift;        /* m/s^2 / sqrt(s) */
    float no_imu_noise;      /* m/s^2 */
    float min_sacc;          /* m/s */
} speed_fusion_t;

static inline void fusion_init(speed_fusion_t *f, float accel_noise, float bias_drift,
                               float no_imu_noise, float min_sacc)
{
    *f = (speed_fusion_t){ 0, 0, 100.0f, 0, 1.0f, accel_noise, bias_drift, no_imu_noise, min_sacc };
}

/* Advance by dt seconds. have_accel = false: no IMU sample, speed holds, uncertainty grows. */
static inline void fusion_predict(speed_fusion_t *f, float dt, float accel, bool have_accel)
{
    float qb = f->bias_drift * f->bias_drift * dt;
    if (have_accel) {
        f->v += (accel - f->b) * dt;
        float qv = f->accel_noise * dt;
        /* P = F P F^T + Q with F = [1 -dt; 0 1] */
        float p00 = f->p00 - 2.0f * dt * f->p01 + dt * dt * f->p11 + qv * qv;
        float p01 = f->p01 - dt * f->p11;
        f->p00 = p00;
        f->p01 = p01;
    } else {
        float qv = f->no_imu_noise * dt;
        f->p00 += qv * qv;
    }
    f->p11 += qb;
    if (f->v < 0.0f) f->v = 0.0f;   /* NAV-PVT gSpeed is a magnitude: no reverse. */
}

/* GPS measurement: speed and accuracy (1 sigma) in m/s. */
static inline void fusion_update(speed_fusion_t *f, float speed, float sacc)
{
    if (sacc < f->min_sacc) sacc = f->min_sacc;
    float s = f->p00 + sacc * sacc;
    float k0 = f->p00 / s, k1 = f->p01 / s;
    float y = speed - f->v;
    f->v += k0 * y;
    f->b += k1 * y;
    float p00 = (1.0f - k0) * f->p00;
    float p01 = (1.0f - k0) * f->p01;
    float p11 = f->p11 - k1 * f->p01;
    f->p00 = p00; f->p01 = p01; f->p11 = p11;
    if (f->v < 0.0f) f->v = 0.0f;
}

#endif /* FUSION_H */
