#include "kinematics_library.h"
#include "kinematics_API_private.h"
#include <stdint.h>
#include <math.h>
#include <stddef.h>

// Trả về int để báo lỗi (thành công = 0, lỗi = -1)
int Kinematics_Robot_Init(kinematics_robot_object_t *robot, float A, float RF, float RE, 
                          float R_WORKSPACE, float Z_WORKSPACE_MAX, float Z_WORKSPACE_MIN) {
    if (robot == NULL) return -1; // Bảo vệ: Nếu con trỏ NULL thì không làm gì cả

    // Kiểm tra tính hợp lệ của tham số (NaN-safe và kiểm tra thêm R_WORKSPACE)
    if (!(RF > 0.0f) || !(RE > 0.0f) || !(R_WORKSPACE > 0.0f)) return -2;
    if (!(Z_WORKSPACE_MAX > Z_WORKSPACE_MIN)) return -3;
    if (!(A > 0.0f)) return -4;

    robot->A = A;
    robot->RF = RF;
    robot->RE = RE;
    robot->R_WORKSPACE = R_WORKSPACE;
    robot->Z_WORKSPACE_MAX = Z_WORKSPACE_MAX;
    robot->Z_WORKSPACE_MIN = Z_WORKSPACE_MIN;

    return 0; // Trả về 0 nếu thành công
}

kinematics_error_code_t Kinematics_Call_Inverse(const kinematics_robot_object_t *self, const kinematics_point_t *p_point_target, kinematics_theta_t *p_theta_target) {
    if (!self || !p_point_target || !p_theta_target) return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    
    // Kiểm tra xem điểm mục tiêu có nằm trong không gian làm việc của robot hay không (NaN-safe)
    float r_point_target = sqrtf(sqr(p_point_target->x) + sqr(p_point_target->y));
    if (!(p_point_target->z <= self->Z_WORKSPACE_MAX) || 
        !(p_point_target->z >= self->Z_WORKSPACE_MIN) || 
        !(r_point_target <= self->R_WORKSPACE)) {
        return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
    }

    return Kinematics_Inverse(self, p_point_target, p_theta_target);
}

kinematics_error_code_t Kinematics_Call_Forward(const kinematics_robot_object_t *self, const kinematics_theta_t *p_theta_target, kinematics_point_t *p_point_target) {
    if (!self || !p_theta_target || !p_point_target) return KINEMATICS_ERROR_INVALID_ARGUMENTS;

    // Kiểm tra giới hạn góc khớp (NaN-safe)
    #if defined(KINEMATICS_ARM_DOWN)
        if (!(p_theta_target->theta_1 <= 0.0f) || !(p_theta_target->theta_2 <= 0.0f) || !(p_theta_target->theta_3 <= 0.0f) ||
            !(p_theta_target->theta_1 >= -90.0f) || !(p_theta_target->theta_2 >= -90.0f) || !(p_theta_target->theta_3 >= -90.0f)) {
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
        }
    #elif defined(KINEMATICS_ARM_UP)
        if (!(p_theta_target->theta_1 >= 0.0f) || !(p_theta_target->theta_2 >= 0.0f) || !(p_theta_target->theta_3 >= 0.0f) ||
            !(p_theta_target->theta_1 <= 90.0f) || !(p_theta_target->theta_2 <= 90.0f) || !(p_theta_target->theta_3 <= 90.0f)) {
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
        }
    #endif

    return Kinematics_Forward(self, p_theta_target, p_point_target);
}