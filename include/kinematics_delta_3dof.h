#ifndef KINEMATICS_LIBRARY_H
#define KINEMATICS_LIBRARY_H

// Kiểm tra loại ngôn ngữ biên dịch
#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief Danh sách mã lỗi của thư viện.
     */
    typedef enum
    {
        KINEMATICS_ERROR_NONE = 0,          /**< Không có lỗi */
        KINEMATICS_ERROR_INVALID_ARGUMENTS, /**< Đối số không hợp lệ */
        KINEMATICS_ERROR_OUT_OF_WORKSPACE,  /**< Điểm mục tiêu nằm ngoài không gian làm việc */
        KINEMATICS_ERROR_DIVIDE_BY_ZERO,    /**< Chia cho zero */
        KINEMATICS_ERROR_UNKNOWN            /**< Lỗi không xác định */
    } kinematics_error_code_t;

    /**
     * @brief Hàm tính động học thuận (Forward Kinematics) cho robot Delta 3 bậc tự do (Input: theta, Output: xyz).
     * @param A Chiều dài từ tâm đế tĩnh tới khớp nối tay chủ động.
     * @param B Chiều dài từ tâm đế động tới khớp nối tay thụ động.
     * @param RF Chiều dài cánh tay chủ động.
     * @param RE Chiều dài cánh tay thụ động.
     * @param theta1 Góc của khớp nối đầu tiên (đơn vị: độ).
     * @param theta2 Góc của khớp nối thứ hai (đơn vị: độ).
     * @param theta3 Góc của khớp nối thứ ba (đơn vị: độ).
     * @param x Con trỏ đến biến lưu trữ tọa độ x của điểm mục tiêu tính ra từ FK.
     * @param y Con trỏ đến biến lưu trữ tọa độ y của điểm mục tiêu tính ra từ FK.
     * @param z Con trỏ đến biến lưu trữ tọa độ z của điểm mục tiêu tính ra từ FK.
     * @return Mã lỗi (kinematics_error_code_t) cho biết kết quả của phép tính.
     *         KINEMATICS_ERROR_NONE nếu thành công, hoặc mã lỗi tương ứng nếu có lỗi xảy ra
     */
    kinematics_error_code_t kinematics_delta_3dof_forward_kinematics(const float A,
                                                                     const float B,
                                                                     const float RF,
                                                                     const float RE,
                                                                     const float theta1,
                                                                     const float theta2,
                                                                     const float theta3,
                                                                     float *x,
                                                                     float *y,
                                                                     float *z);

    /**
     * @brief Hàm tính động học nghịch (Inverse Kinematics) cho robot Delta 3 bậc tự do (Input: xyz, Output: theta).
     * @param A Chiều dài từ tâm đế tĩnh tới khớp nối tay chủ động.
     * @param B Chiều dài từ tâm đế động tới khớp nối tay thụ động.
     * @param RF Chiều dài cánh tay chủ động.
     * @param RE Chiều dài cánh tay thụ động.
     * @param x Tọa độ x của điểm mục tiêu.
     * @param y Tọa độ y của điểm mục tiêu.
     * @param z Tọa độ z của điểm mục tiêu.
     * @param theta1 Con trỏ đến biến lưu trữ góc khớp nối đầu tiên (đơn vị: độ).
     * @param theta2 Con trỏ đến biến lưu trữ góc khớp nối thứ hai (đơn vị: độ).
     * @param theta3 Con trỏ đến biến lưu trữ góc khớp nối thứ ba (đơn vị: độ).
     * @return Mã lỗi (kinematics_error_code_t) cho biết kết quả của phép tính.
     *         KINEMATICS_ERROR_NONE nếu thành công, hoặc mã lỗi tương ứng nếu có lỗi xảy ra
     */
    kinematics_error_code_t kinematics_delta_3dof_inverse_kinematics(const float A,
                                                                     const float B,
                                                                     const float RF,
                                                                     const float RE,
                                                                     const float x,
                                                                     const float y,
                                                                     const float z,
                                                                     float *theta1,
                                                                     float *theta2,
                                                                     float *theta3);

#ifdef __cplusplus
}
#endif

#endif