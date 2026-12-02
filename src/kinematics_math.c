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
    // Sử dụng fmodf để chuẩn hóa nhanh và an toàn tuyệt đối với vô cùng (Infinity)
    angle = fmodf(angle, 2.0f * KINEMATICS_PI);
    if (angle > KINEMATICS_PI)
        angle -= 2.0f * KINEMATICS_PI;
    else if (angle < -KINEMATICS_PI)
        angle += 2.0f * KINEMATICS_PI;

    // Tính toán các lũy thừa của góc phục vụ cho chuỗi Taylor
    float x = angle;
    float x2 = x * x;
    float x3 = x2 * x;
    float x5 = x3 * x2;
    float x7 = x5 * x2;

    float x4 = x2 * x2;
    float x6 = x4 * x2;

    // Khai triển chuỗi Taylor cho Sin
    // sin(x) = x - x^3/3! + x^5/5! - x^7/7!
    *sin_out = x - (x3 / 6.0f) + (x5 / 120.0f) - (x7 / 5040.0f);

    // Khai triển chuỗi Taylor cho Cos
    // cos(x) = 1 - x^2/2! + x^4/4! - x^6/6!
    *cos_out = 1.0f - (x2 / 2.0f) + (x4 / 24.0f) - (x6 / 720.0f);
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
