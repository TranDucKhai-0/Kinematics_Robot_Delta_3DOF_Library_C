#ifndef ERROR_CODE_H
#define ERROR_CODE_H

typedef enum
{
    ERROR_NONE = 0,          // không có lỗi
    ERROR_INVALID_ARGUMENTS, // đối số không hợp lệ
    ERROR_OUT_OF_WORKSPACE,  // điểm mục tiêu nằm ngoài không gian làm việc của robot
    ERROR_DIVIDE_BY_ZERO,    // chia cho zero
    ERROR_UNKNOWN            // lỗi không xác định
} kinematics_error_code_t;

#endif