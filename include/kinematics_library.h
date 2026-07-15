#ifndef KINEMATICS_LIBRARY_H
#define KINEMATICS_LIBRARY_H

// Kiểm tra loại ngôn ngữ biên dịch
#ifdef __cplusplus
extern "C" {
#endif

#if !defined(KINEMATICS_ARM_UP) && !defined(KINEMATICS_ARM_DOWN)
    #define KINEMATICS_ARM_DOWN
#endif

#ifndef sqr
#define sqr(x) ((x) * (x))
#endif

typedef enum
{
    ERROR_NONE = 0,          // không có lỗi
    ERROR_INVALID_ARGUMENTS, // đối số không hợp lệ
    ERROR_OUT_OF_WORKSPACE,  // điểm mục tiêu nằm ngoài không gian làm việc của robot
    ERROR_DIVIDE_BY_ZERO,    // chia cho zero
    ERROR_UNKNOWN            // lỗi không xác định
} kinematics_error_code_t;

typedef struct {
    float x;
    float y;
    float z;
} kinematics_point_t;

typedef struct {
    float theta_1;
    float theta_2;
    float theta_3;
} kinematics_theta_t;

typedef struct {
    float A;  // Khoảng cách từ tâm đến trục của cánh tay trên (RF)
    float RF; // Chiều dài cánh tay trên
    float RE; // Chiều dài cánh tay dưới

    float R_WORKSPACE; // Bán kính không gian làm việc của robot
    float Z_WORKSPACE_MAX; // Chiều cao không gian làm việc của robot
    float Z_WORKSPACE_MIN; // Chiều cao tối thiểu không gian làm việc của robot
} kinematics_robot_object_t;


int Kinematics_Robot_Init(kinematics_robot_object_t *robot, float A, float RF, float RE, 
                          float R_WORKSPACE, float Z_WORKSPACE_MAX, float Z_WORKSPACE_MIN);

// API for User 
kinematics_error_code_t Kinematics_Call_Inverse(const kinematics_robot_object_t *self, const kinematics_point_t *p_point_target, kinematics_theta_t *p_theta_target);
kinematics_error_code_t Kinematics_Call_Forward(const kinematics_robot_object_t *self, const kinematics_theta_t *p_theta_target, kinematics_point_t *p_point_target);

#ifdef __cplusplus
}
#endif

#endif