#include <math.h>
#include <stdint.h>
#include <stdbool.h>

#define KINEMATICS_PI 3.1415926535f

static const float _cos120 = -0.5f;          // cos(+-120)
static const float _sin120 = 0.86602540378f; // sin(120) = sqrt(3)/2

static inline float sqr(float x)
{
    return x * x;
}

static inline float rad2deg(float r)
{
    return r * 180.0f / KINEMATICS_PI;
}

static inline float deg2rad(float r)
{
    return r * KINEMATICS_PI / 180.0f;
}

static inline void _kinematics_sincosf(float angle, float *sin_out, float *cos_out)
{
    *sin_out = sinf(angle);
    *cos_out = cosf(angle);
}

static const int8_t _ANGLE_ARM[3] = {0, 120, -120}; // Góc của từng cánh tay so với trục X (theo chiều kim đồng hồ)

// Xoay hệ tọa độ một góc phi (0, 120, -120) quanh trục Z
// Dùng để đưa bài toán 3 cánh tay về bài toán 1 cánh tay cục bộ
static inline void _Passive_Rotation(const float x, const float y, const float z, int8_t phi, float *x_new, float *y_new, float *z_new)
{
    // phi: 0, 120, -120
    if (phi == 0)
    {
        *x_new = x;
        *y_new = y;
        *z_new = z;
        return;
    }

    const float s = (phi > 0) ? _sin120 : -_sin120;

    *x_new = x * _cos120 + y * s;
    *y_new = -x * s + y * _cos120;
    *z_new = z;

}
