#include "kinematics_library.h"
#include "kinematics_API_private.h"
#include <stdint.h>
#include <math.h>

#define KINEMATICS_PI 3.1415926535f

static inline float rad2deg(float r)
{
    return r * 180.0f / KINEMATICS_PI;
}

static inline float deg2rad(float r)
{
    return r * KINEMATICS_PI / 180.0f;
}

static void _kinematics_sincosf(float angle, float *sin_out, float *cos_out) {
    // Sử dụng fmodf để chuẩn hóa nhanh và an toàn tuyệt đối với vô cùng (Infinity)
    angle = fmodf(angle, 2.0f * KINEMATICS_PI);
    if (angle > KINEMATICS_PI)       angle -= 2.0f * KINEMATICS_PI;
    else if (angle < -KINEMATICS_PI) angle += 2.0f * KINEMATICS_PI;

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
static inline kinematics_point_t _Passive_Rotation(const kinematics_point_t *p_point, int8_t phi)
{
    // phi: 0, 120, -120
    if (phi == 0)
    {
        return *p_point;
    }

    static const float _c = -0.5f;              // cos(+-120)
    static const float _s_abs = 0.86602540378f; // sin(120) = sqrt(3)/2

    kinematics_point_t p_point_new;

    const float s = (phi > 0) ? _s_abs : -_s_abs;

    p_point_new.x = p_point->x * _c + p_point->y * s;
    p_point_new.y = -p_point->x * s + p_point->y * _c;
    p_point_new.z = p_point->z;

    return p_point_new;
}

kinematics_error_code_t Kinematics_Inverse(const kinematics_robot_object_t *self, 
                                            const kinematics_point_t *p_point_target, 
                                            kinematics_theta_t *p_theta_target)
{
    const float RF2 = sqr(self->RF);
    const float RE2 = sqr(self->RE);

    float *theta_future[3] = {&(p_theta_target->theta_1), &(p_theta_target->theta_2), &(p_theta_target->theta_3)};

    for (int8_t i = 0; i < 3; i++)
    {
        kinematics_point_t E_i_arm_i = _Passive_Rotation(p_point_target, _ANGLE_ARM[i]); // Xoay điểm Eo mục tiêu (End-effector) về hệ tọa độ local của cánh tay thứ i

        E_i_arm_i.x += self->A; // Tọa độ Ei tại từng cánh tay

        const float d = sqrtf(sqr(E_i_arm_i.x - self->A) + sqr(E_i_arm_i.z));
        // Kiểm tra khoảng cách hợp lệ (tránh chia cho 0)
        if (d < 1e-6f)
            return KINEMATICS_ERROR_DIVIDE_BY_ZERO;

        // Tính toán giao điểm giữa hình cầu (cánh tay dưới re) và vòng tròn (cánh tay trên rf)
        const float p = (RF2 - RE2 + sqr(E_i_arm_i.y) + sqr(d)) / (2 * d);

        // check
        if ((p > self->RF) || (p < 0))
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

        float diff_sq = RF2 - sqr(p);
        if (diff_sq < 0.0f)
        {
            if (diff_sq > -1e-6f) // Nếu sai số âm rất nhỏ do số thực, coi như bằng 0
                diff_sq = 0.0f;
            else
                return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
        }
        const float H = sqrtf(diff_sq);

        const kinematics_point_t P_i = {self->A + p * (E_i_arm_i.x - self->A) / d,
                                        0.0f,
                                        p * (E_i_arm_i.z) / d};

        // Vector vuông góc để tìm 2 nghiệm giao điểm
        const float vector[2] = {-E_i_arm_i.z, E_i_arm_i.x - self->A};

        kinematics_point_t j[2];

        j[0].x = P_i.x + (H / d) * vector[0]; // x1
        j[0].y = 0.0f;
        j[0].z = P_i.z + (H / d) * vector[1]; // z1

        j[1].x = P_i.x - (H / d) * vector[0]; // x2
        j[1].y = 0.0f;
        j[1].z = P_i.z - (H / d) * vector[1]; // z2

// chọn nghiệm thỏa điều kiện (x >= A) và (z <= 0) hoặc (z >= 0) tùy thuộc vào cấu hình cánh tay
#if defined(KINEMATICS_ARM_DOWN)
        if ((j[0].x >= self->A) && (j[0].z <= 0))
            *theta_future[i] = atan2f(j[0].z, j[0].x - self->A);
        else if ((j[1].x >= self->A) && (j[1].z <= 0))
            *theta_future[i] = atan2f(j[1].z, j[1].x - self->A);
        else
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
#elif defined(KINEMATICS_ARM_UP)
        if ((j[0].x >= self->A) && (j[0].z >= 0))
            *theta_future[i] = atan2f(j[0].z, j[0].x - self->A);
        else if ((j[1].x >= self->A) && (j[1].z >= 0))
            *theta_future[i] = atan2f(j[1].z, j[1].x - self->A);
        else
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
#endif

        *theta_future[i] = rad2deg(*theta_future[i]); // Chuyển đổi từ radian sang độ
    }
    return KINEMATICS_ERROR_NONE;
}

kinematics_error_code_t Kinematics_Forward(const kinematics_robot_object_t *self, 
                                            const kinematics_theta_t *p_theta_target, 
                                            kinematics_point_t *p_point_target)
{
    // Trích xuất các biến từ struct vào mảng để tận dụng vòng lặp
    const float theta_array[3] = {
        deg2rad(p_theta_target->theta_1),
        deg2rad(p_theta_target->theta_2),
        deg2rad(p_theta_target->theta_3)};

    // biến chứa tọa độ của các khớp nối trong hệ trục cục bộ và global
    kinematics_point_t j_local[3];
    kinematics_point_t j_global[3];

    // Tính vị trí của các khớp nối trong hệ trục cục bộ của từng arm
    for (int8_t i = 0; i < 3; i++)
    {
        float sin_val, cos_val;

        // Dùng sincosf để tối ưu hiệu suất
        _kinematics_sincosf(theta_array[i], &sin_val, &cos_val);

        j_local[i].x = self->RF * cos_val;
        j_local[i].y = 0.0f;
        j_local[i].z = self->RF * sin_val;

        // Xoay hệ trục từng arm ngược về hệ global
        // Truyền _PHI[i] (giả sử _PHI là mảng toàn cục chứa 3 góc của trục)
        j_global[i] = _Passive_Rotation(&j_local[i], -_ANGLE_ARM[i]);
    }

    const float A1 = 2 * (j_global[0].x - j_global[1].x);
    const float B1 = 2 * (j_global[1].y);
    const float C1 = 2 * (j_global[0].z - j_global[1].z);
    const float D1 = sqr(j_global[0].x) - sqr(j_global[1].x) - sqr(j_global[1].y) + sqr(j_global[0].z) - sqr(j_global[1].z);

    const float A2 = 2 * (j_global[0].x - j_global[2].x);
    const float B2 = 2 * (j_global[2].y);
    const float C2 = 2 * (j_global[0].z - j_global[2].z);
    const float D2 = sqr(j_global[0].x) - sqr(j_global[2].x) - sqr(j_global[2].y) + sqr(j_global[0].z) - sqr(j_global[2].z);

    const float denom = A1 * B2 - A2 * B1;
    // Kiểm tra mẫu số (tránh chia cho 0)
    if (fabsf(denom) < 1e-6f)
        return KINEMATICS_ERROR_DIVIDE_BY_ZERO;

    const float A = (-D1 * B2 + D2 * B1) / denom;
    const float C = (A1 * D2 - A2 * D1) / denom;
    const float B = (-C1 * B2 + C2 * B1) / denom;
    const float D = (A1 * C2 - A2 * C1) / denom;

    const float A_ = A - j_global[0].x;

    const float b = sqr(B) + sqr(D) + 1;
    const float c = 2 * B * A_ + 2 * C * D - 2 * j_global[0].z;
    const float d = sqr(A_) + sqr(C) + sqr(j_global[0].z) - sqr(self->RE);

    const float delta = sqr(c) - 4 * b * d;
    if (delta < 0)
        return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

    // Chọn nghiệm z tùy theo cờ biên dịch loại cánh tay
#if defined(KINEMATICS_ARM_DOWN)
    // Chọn nghiệm z thấp hơn (Robot Delta hướng xuống)
    const float z0 = fminf((-c + sqrtf(delta)) / (2 * b), (-c - sqrtf(delta)) / (2 * b));
#elif defined(KINEMATICS_ARM_UP)
    // Chọn nghiệm z cao hơn (Robot Delta hướng lên)
    const float z0 = fmaxf((-c + sqrtf(delta)) / (2 * b), (-c - sqrtf(delta)) / (2 * b));
#endif

    p_point_target->x = A + B * z0;
    p_point_target->y = C + D * z0;
    p_point_target->z = z0;

    return KINEMATICS_ERROR_NONE;
}