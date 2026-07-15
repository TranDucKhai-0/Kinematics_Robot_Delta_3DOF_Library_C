#include "kinematics_library.h"
#include "error_code.h"
#include <stdint.h>


// Trả về int để báo lỗi (thành công = 0, lỗi = -1)
int Kinematics_Robot_Init(kinematics_robot_object_t *robot, float A, float RF, float RE, 
                          float R_WORKSPACE, float Z_WORKSPACE_MAX, float Z_WORKSPACE_MIN) {
    if (robot == NULL) return -1; // Bảo vệ: Nếu con trỏ NULL thì không làm gì cả

    // Kiểm tra tính hợp lệ của tham số (ví dụ: RF phải > 0)
    if (RF <= 0 || RE <= 0) return -2;

    robot->A = A;
    robot->RF = RF;
    robot->RE = RE;
    robot->R_WORKSPACE = R_WORKSPACE;
    robot->Z_WORKSPACE_MAX = Z_WORKSPACE_MAX;
    robot->Z_WORKSPACE_MIN = Z_WORKSPACE_MIN;

    const int8_t ANGLE_ARM[3] = {0, 120, -120}; // Góc của các cánh tay trên (RF) trong hệ trục cục bộ
    robot->ANGLE_ARM = ANGLE_ARM;

    return 0; // Trả về 0 nếu thành công
}