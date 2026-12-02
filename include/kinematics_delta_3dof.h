#ifndef KINEMATICS_DELTA_3DOF_H
#define KINEMATICS_DELTA_3DOF_H

// Kiểm tra loại ngôn ngữ biên dịch
#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief Kiểu số thực dùng trong thư viện.
     * Mặc định là float (phù hợp MCU có FPU đơn). Define KINEMATICS_USE_DOUBLE khi biên dịch
     * (vd: -DKINEMATICS_USE_DOUBLE) để dùng double cho độ chính xác cao hơn.
     */
#if defined(KINEMATICS_USE_DOUBLE)
    typedef double kinematics_float_t;
#else
    typedef float kinematics_float_t;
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
     * @param A Con trỏ tới chiều dài từ tâm đế tĩnh tới khớp nối tay chủ động.
     * @param B Con trỏ tới chiều dài từ tâm đế động tới khớp nối tay thụ động.
     * @param RF Con trỏ tới chiều dài cánh tay chủ động.
     * @param RE Con trỏ tới chiều dài cánh tay thụ động.
     * @param theta1 Con trỏ tới góc của khớp nối đầu tiên (đơn vị: độ).
     * @param theta2 Con trỏ tới góc của khớp nối thứ hai (đơn vị: độ).
     * @param theta3 Con trỏ tới góc của khớp nối thứ ba (đơn vị: độ).
     * @param x Con trỏ đến biến lưu trữ tọa độ x của điểm mục tiêu tính ra từ FK.
     * @param y Con trỏ đến biến lưu trữ tọa độ y của điểm mục tiêu tính ra từ FK.
     * @param z Con trỏ đến biến lưu trữ tọa độ z của điểm mục tiêu tính ra từ FK.
     * @return Mã lỗi (kinematics_error_code_t) cho biết kết quả của phép tính.
     *         KINEMATICS_ERROR_NONE nếu thành công, hoặc mã lỗi tương ứng nếu có lỗi xảy ra
     */
    kinematics_error_code_t kinematics_delta_3dof_forward_kinematics(const kinematics_float_t *A,
                                                                     const kinematics_float_t *B,
                                                                     const kinematics_float_t *RF,
                                                                     const kinematics_float_t *RE,
                                                                     const kinematics_float_t *theta1,
                                                                     const kinematics_float_t *theta2,
                                                                     const kinematics_float_t *theta3,
                                                                     kinematics_float_t *x,
                                                                     kinematics_float_t *y,
                                                                     kinematics_float_t *z);

    /**
     * @brief Hàm tính động học nghịch (Inverse Kinematics) cho robot Delta 3 bậc tự do (Input: xyz, Output: theta).
     * @param A Con trỏ tới chiều dài từ tâm đế tĩnh tới khớp nối tay chủ động.
     * @param B Con trỏ tới chiều dài từ tâm đế động tới khớp nối tay thụ động.
     * @param RF Con trỏ tới chiều dài cánh tay chủ động.
     * @param RE Con trỏ tới chiều dài cánh tay thụ động.
     * @param x Con trỏ tới tọa độ x của điểm mục tiêu.
     * @param y Con trỏ tới tọa độ y của điểm mục tiêu.
     * @param z Con trỏ tới tọa độ z của điểm mục tiêu.
     * @param theta1 Con trỏ đến biến lưu trữ góc khớp nối đầu tiên (đơn vị: độ).
     * @param theta2 Con trỏ đến biến lưu trữ góc khớp nối thứ hai (đơn vị: độ).
     * @param theta3 Con trỏ đến biến lưu trữ góc khớp nối thứ ba (đơn vị: độ).
     * @return Mã lỗi (kinematics_error_code_t) cho biết kết quả của phép tính.
     *         KINEMATICS_ERROR_NONE nếu thành công, hoặc mã lỗi tương ứng nếu có lỗi xảy ra
     */
    kinematics_error_code_t kinematics_delta_3dof_inverse_kinematics(const kinematics_float_t *A,
                                                                     const kinematics_float_t *B,
                                                                     const kinematics_float_t *RF,
                                                                     const kinematics_float_t *RE,
                                                                     const kinematics_float_t *x,
                                                                     const kinematics_float_t *y,
                                                                     const kinematics_float_t *z,
                                                                     kinematics_float_t *theta1,
                                                                     kinematics_float_t *theta2,
                                                                     kinematics_float_t *theta3);

#ifdef __cplusplus
}
#endif

#endif /* KINEMATICS_DELTA_3DOF_H */
