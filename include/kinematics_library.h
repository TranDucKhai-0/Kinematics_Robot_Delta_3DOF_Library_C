#ifndef KINEMATICS_LIBRARY_H
#define KINEMATICS_LIBRARY_H

// Kiểm tra loại ngôn ngữ biên dịch
#ifdef __cplusplus
extern "C" {
#endif

// Kiểm tra cờ biên dịch để  đảm bảo người dùng không chọn cả hai cấu hình cánh tay cùng lúc
#if defined(KINEMATICS_ARM_UP) && defined(KINEMATICS_ARM_DOWN)
    #error "Both KINEMATICS_ARM_UP and KINEMATICS_ARM_DOWN cannot be defined at the same time."
#endif

#if !defined(KINEMATICS_ARM_UP) && !defined(KINEMATICS_ARM_DOWN)
    #define KINEMATICS_ARM_DOWN
#endif


/**
 * @brief Danh sách mã lỗi của thư viện.
 */
typedef enum {
    KINEMATICS_ERROR_NONE = 0,       /**< Không có lỗi */
    KINEMATICS_ERROR_INVALID_ARGUMENTS, /**< Đối số không hợp lệ */
    KINEMATICS_ERROR_OUT_OF_WORKSPACE,  /**< Điểm mục tiêu nằm ngoài không gian làm việc */
    KINEMATICS_ERROR_DIVIDE_BY_ZERO,    /**< Chia cho zero */
    KINEMATICS_ERROR_UNKNOWN            /**< Lỗi không xác định */
} kinematics_error_code_t;

/**
 * @brief Cấu trúc dữ liệu biểu diễn điểm tọa độ trong không gian 3D.
 * Units: mm.
 */
typedef struct {
    float x; /**< Tọa độ X */
    float y; /**< Tọa độ Y */
    float z; /**< Tọa độ Z */
} kinematics_point_t;

/**
 * @brief Cấu trúc dữ liệu lưu trữ 3 góc khớp xoay (khớp chủ động).
 * Units: Radian.
 */
typedef struct {
    float theta_1; /**< Góc khớp của cánh tay 1 */
    float theta_2; /**< Góc khớp của cánh tay 2 */
    float theta_3; /**< Góc khớp của cánh tay 3 */
} kinematics_theta_t;

/**
 * @brief Cấu trúc lưu trữ toàn bộ thông số cơ học và giới hạn không gian làm việc của Robot Delta.
 */
typedef struct {
    float A;               /**< Khoảng cách từ tâm hệ trục tọa độ nền (Base) đến khớp xoay trên (RF) [mm] */
    float RF;              /**< Chiều dài cánh tay trên (cánh tay chủ động gắn động cơ) [mm] */
    float RE;              /**< Chiều dài cánh tay dưới (cánh tay thụ động nối đến đầu công tác) [mm] */
    float R_WORKSPACE;     /**< Bán kính hình trụ giới hạn không gian làm việc tối đa [mm] */
    float Z_WORKSPACE_MAX; /**< Giới hạn chiều cao Z tối đa [mm] */
    float Z_WORKSPACE_MIN; /**< Giới hạn chiều cao Z tối thiểu [mm] */
} kinematics_robot_object_t;


/**
 * @brief Khởi tạo thông số hình học cho Robot Delta.
 * 
 * @param[out] robot Con trỏ trỏ tới struct chứa dữ liệu robot cần khởi tạo.
 * @param[in] A Khoảng cách tâm trục nền [mm].
 * @param[in] RF Chiều dài cánh tay trên [mm] (> 0).
 * @param[in] RE Chiều dài cánh tay dưới [mm] (> 0).
 * @param[in] R_WORKSPACE Bán kính vùng làm việc [mm] (> 0).
 * @param[in] Z_WORKSPACE_MAX Giới hạn chiều cao Z tối đa [mm].
 * @param[in] Z_WORKSPACE_MIN Giới hạn chiều cao Z tối thiểu [mm] (< Z_WORKSPACE_MAX).
 * 
 * @return int 0 nếu khởi tạo thành công; 
 *             -1 nếu con trỏ robot NULL; 
 *             -2 nếu kích thước cánh tay hoặc vùng làm việc âm; 
 *             -3 nếu Z_MAX nhỏ hơn Z_MIN.
 */
int Kinematics_Robot_Init(
    kinematics_robot_object_t *robot, 
    float A, float RF, float RE, 
    float R_WORKSPACE, float Z_WORKSPACE_MAX, float Z_WORKSPACE_MIN
);

/**
 * @brief Tính ĐỘNG HỌC NGHỊCH (Inverse Kinematics) cho Robot Delta.
 * 
 * Hàm này tính toán các góc xoay theta_1, theta_2, theta_3 dựa trên tọa độ đích X, Y, Z.
 * Quá trình tính toán cũng kiểm tra giới hạn không gian làm việc.
 * 
 * @param[in] self Con trỏ trỏ tới đối tượng robot chứa thông số cơ học.
 * @param[in] p_point_target Con trỏ trỏ tới tọa độ điểm đích X, Y, Z cần đi tới (mm).
 * @param[out] p_theta_target Con trỏ lưu trữ góc xoay 3 khớp tính toán được (Degree).
 * 
 * @return kinematics_error_code_t Mã lỗi trả về (KINEMATICS_ERROR_NONE nếu thành công).
 */
kinematics_error_code_t Kinematics_Call_Inverse(
    const kinematics_robot_object_t *self, 
    const kinematics_point_t *p_point_target, 
    kinematics_theta_t *p_theta_target
);

/**
 * @brief Tính ĐỘNG HỌC THUẬN (Forward Kinematics) cho Robot Delta.
 * 
 * Hàm này tính toán tọa độ X, Y, Z của đầu công tác dựa trên 3 góc khớp đầu vào.
 * 
 * @param[in] self Con trỏ trỏ tới đối tượng robot chứa thông số cơ học.
 * @param[in] p_theta_target Con trỏ trỏ tới góc xoay 3 khớp đầu vào (Degree).
 * @param[out] p_point_target Con trỏ lưu trữ tọa độ X, Y, Z đầu công tác tính được (mm).
 * 
 * @return kinematics_error_code_t Mã lỗi trả về (KINEMATICS_ERROR_NONE nếu thành công).
 */
kinematics_error_code_t Kinematics_Call_Forward(
    const kinematics_robot_object_t *self, 
    const kinematics_theta_t *p_theta_target, 
    kinematics_point_t *p_point_target
);

#ifdef __cplusplus
}
#endif

#endif