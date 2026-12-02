#ifndef KINEMATICS_MATH_H
#define KINEMATICS_MATH_H

#include <kinematics_delta_3dof.h>
#include <math.h>
#include <stdint.h>

// Chọn hàm toán học và hằng số theo kiểu số thực (float/double)
#define KF(x) ((kinematics_float_t)(x))

#if defined(KINEMATICS_USE_DOUBLE)
#define KINEMATICS_SQRT(x) sqrt(x)
#define KINEMATICS_SIN(x) sin(x)
#define KINEMATICS_COS(x) cos(x)
#define KINEMATICS_ATAN2(y, x) atan2(y, x)
#define KINEMATICS_FMIN(a, b) fmin(a, b)
#define KINEMATICS_FABS(x) fabs(x)
#else
#define KINEMATICS_SQRT(x) sqrtf(x)
#define KINEMATICS_SIN(x) sinf(x)
#define KINEMATICS_COS(x) cosf(x)
#define KINEMATICS_ATAN2(y, x) atan2f(y, x)
#define KINEMATICS_FMIN(a, b) fminf(a, b)
#define KINEMATICS_FABS(x) fabsf(x)
#endif

#define KINEMATICS_PI KF(3.14159265358979323846)

static const kinematics_float_t _cos120 = KF(-0.5);                   // cos(+-120)
static const kinematics_float_t _sin120 = KF(0.86602540378443864676); // sin(120) = sqrt(3)/2

static inline kinematics_float_t sqr(kinematics_float_t x)
{
    return x * x;
}

static inline kinematics_float_t rad2deg(kinematics_float_t r)
{
    return r * KF(180.0) / KINEMATICS_PI;
}

static inline kinematics_float_t deg2rad(kinematics_float_t r)
{
    return r * KINEMATICS_PI / KF(180.0);
}

static inline void _kinematics_sincosf(kinematics_float_t angle, kinematics_float_t *sin_out, kinematics_float_t *cos_out)
{
    *sin_out = KINEMATICS_SIN(angle);
    *cos_out = KINEMATICS_COS(angle);
}

static const int8_t _ANGLE_ARM[3] = {0, 120, -120}; // Góc của từng cánh tay so với trục X (theo chiều kim đồng hồ)

// Xoay hệ tọa độ một góc phi (0, 120, -120) quanh trục Z
// Dùng để đưa bài toán 3 cánh tay về bài toán 1 cánh tay cục bộ
static inline void _Passive_Rotation(const kinematics_float_t x, const kinematics_float_t y, const kinematics_float_t z, int8_t phi, kinematics_float_t *x_new, kinematics_float_t *y_new, kinematics_float_t *z_new)
{
    // phi: 0, 120, -120
    if (phi == 0)
    {
        *x_new = x;
        *y_new = y;
        *z_new = z;
        return;
    }

    const kinematics_float_t s = (phi > 0) ? _sin120 : -_sin120;

    *x_new = x * _cos120 + y * s;
    *y_new = -x * s + y * _cos120;
    *z_new = z;

}

#endif /* KINEMATICS_MATH_H */

