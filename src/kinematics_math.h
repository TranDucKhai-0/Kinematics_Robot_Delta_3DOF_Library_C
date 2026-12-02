#ifndef KINEMATICS_MATH_H
#define KINEMATICS_MATH_H

#include <kinematics_delta_3dof.h>
#include <math.h>

// Chọn hàm toán học và hằng số theo kiểu số thực (float/double)
// Cho phép override qua macro (-DKINEMATICS_SIN=...) để dùng hàm tối ưu trên MCU (CMSIS-DSP, CORDIC...)
#define KF(x) ((kinematics_float_t)(x))

#if defined(KINEMATICS_USE_DOUBLE)
#define KINEMATICS_EPS_SCALE KF(1e-12)
#ifndef KINEMATICS_SQRT
#define KINEMATICS_SQRT(x) sqrt(x)
#endif
#ifndef KINEMATICS_SIN
#define KINEMATICS_SIN(x) sin(x)
#endif
#ifndef KINEMATICS_COS
#define KINEMATICS_COS(x) cos(x)
#endif
#ifndef KINEMATICS_ATAN2
#define KINEMATICS_ATAN2(y, x) atan2(y, x)
#endif
#ifndef KINEMATICS_FABS
#define KINEMATICS_FABS(x) fabs(x)
#endif
#else
#define KINEMATICS_EPS_SCALE KF(1e-6)
#ifndef KINEMATICS_SQRT
#define KINEMATICS_SQRT(x) sqrtf(x)
#endif
#ifndef KINEMATICS_SIN
#define KINEMATICS_SIN(x) sinf(x)
#endif
#ifndef KINEMATICS_COS
#define KINEMATICS_COS(x) cosf(x)
#endif
#ifndef KINEMATICS_ATAN2
#define KINEMATICS_ATAN2(y, x) atan2f(y, x)
#endif
#ifndef KINEMATICS_FABS
#define KINEMATICS_FABS(x) fabsf(x)
#endif
#endif

#define KINEMATICS_RAD2DEG KF(57.29577951308232087680) // 180 / pi
#define KINEMATICS_DEG2RAD KF(0.01745329251994329577) // pi / 180

static const kinematics_float_t _cos120 = KF(-0.5);                   // cos(+-120)
static const kinematics_float_t _sin120 = KF(0.86602540378443864676); // sin(120) = sqrt(3)/2
static const kinematics_float_t _sqrt3 = KF(1.73205080756887729353);  // sqrt(3)

static inline kinematics_float_t sqr(kinematics_float_t x)
{
    return x * x;
}

static inline kinematics_float_t rad2deg(kinematics_float_t r)
{
    return r * KINEMATICS_RAD2DEG;
}

static inline kinematics_float_t deg2rad(kinematics_float_t r)
{
    return r * KINEMATICS_DEG2RAD;
}

#endif /* KINEMATICS_MATH_H */
