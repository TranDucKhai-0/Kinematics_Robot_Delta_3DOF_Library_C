/**
 * @file kinematics_delta_3dof.h
 * @brief Thư viện động học thuận (FK) và động học nghịch (IK) cho robot song song Delta 3 bậc tự do (3-DOF).
 *
 * @note Kiểu số thực (`kinematics_float_t`): mặc định là `float` (phù hợp MCU có FPU đơn).
 *       Định nghĩa macro `KINEMATICS_USE_DOUBLE` khi biên dịch (vd: `-DKINEMATICS_USE_DOUBLE`)
 *       một cách đồng nhất cho cả thư viện và mã gọi để sử dụng `double`.
 * @note Đơn vị: tất cả các đại lượng độ dài (`A`, `B`, `RF`, `RE`, `x`, `y`, `z`) phải sử dụng
 *       **cùng một đơn vị độ dài nhất quán** (khuyến nghị: `mm`; cũng hỗ trợ `cm` hoặc `m`
 *       nếu truyền đồng nhất). Tất cả các góc khớp (`theta1`, `theta2`, `theta3`) luôn có đơn vị là **độ (`deg`)**.
 * @note Đảm bảo thực thi: không cấp phát bộ nhớ động, thread-safe / reentrant, an toàn khi
 *       con trỏ đầu vào và đầu ra trỏ trùng nhau (aliasing-safe), và không ghi đè các biến đầu ra
 *       khi hàm trả về mã lỗi khác `KINEMATICS_ERROR_NONE`.
 */

#ifndef KINEMATICS_DELTA_3DOF_H
#define KINEMATICS_DELTA_3DOF_H

#define KINEMATICS_DELTA_3DOF_VERSION_MAJOR 1
#define KINEMATICS_DELTA_3DOF_VERSION_MINOR 0
#define KINEMATICS_DELTA_3DOF_VERSION_PATCH 0

// Kiểm tra loại ngôn ngữ biên dịch
#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief Kiểu số thực dùng trong thư viện.
     *
     * Mặc định là `float` (phù hợp MCU có FPU đơn). Định nghĩa `KINEMATICS_USE_DOUBLE` khi biên dịch
     * (vd: `-DKINEMATICS_USE_DOUBLE`) để dùng `double` cho độ chính xác cao hơn.
     */
#if defined(KINEMATICS_USE_DOUBLE)
    typedef double kinematics_float_t;
#else
    typedef float kinematics_float_t;
#endif

    /**
     * @brief Danh sách mã lỗi trả về của thư viện.
     */
    typedef enum
    {
        KINEMATICS_ERROR_NONE = 0,          /**< Thực thi thành công, không có lỗi. */
        KINEMATICS_ERROR_INVALID_ARGUMENTS, /**< Con trỏ NULL, giá trị NaN/Inf, hoặc tham số hình học/góc ngoài miền hợp lệ. */
        KINEMATICS_ERROR_OUT_OF_WORKSPACE,  /**< Điểm mục tiêu hoặc nghiệm nằm ngoài vùng làm việc (bao gồm `z >= 0`). */
        KINEMATICS_ERROR_DIVIDE_BY_ZERO,    /**< Cấu hình suy biến dẫn đến mẫu số bằng 0 khi giải phương trình. */
        KINEMATICS_ERROR_UNKNOWN            /**< Lỗi không xác định (dự phòng cho các phiên bản mở rộng). */
    } kinematics_error_code_t;

    /**
     * @brief Tính động học thuận (Forward Kinematics - FK) cho robot Delta 3-DOF (Input: góc khớp, Output: tọa độ 3D).
     *
     * @param[in]  A      Con trỏ tới bán kính từ tâm đế tĩnh đến khớp xoay chủ động (đơn vị độ dài nhất quán, vd: mm).
     * @param[in]  B      Con trỏ tới bán kính từ tâm đế động đến khớp cầu thụ động (cùng đơn vị độ dài với `A`).
     * @param[in]  RF     Con trỏ tới chiều dài cánh tay chủ động (cùng đơn vị độ dài với `A`).
     * @param[in]  RE     Con trỏ tới chiều dài cánh tay thụ động (cùng đơn vị độ dài với `A`).
     * @param[in]  theta1 Con trỏ tới góc khớp nối chủ động thứ nhất (đơn vị: độ `deg`).
     * @param[in]  theta2 Con trỏ tới góc khớp nối chủ động thứ hai (đơn vị: độ `deg`).
     * @param[in]  theta3 Con trỏ tới góc khớp nối chủ động thứ ba (đơn vị: độ `deg`).
     * @param[out] x      Con trỏ tới biến lưu tọa độ `x` của tâm đế động (cùng đơn vị độ dài với `A`).
     * @param[out] y      Con trỏ tới biến lưu tọa độ `y` của tâm đế động (cùng đơn vị độ dài với `A`).
     * @param[out] z      Con trỏ tới biến lưu tọa độ `z` của tâm đế động (cùng đơn vị độ dài với `A`, luôn `< 0`).
     *
     * @pre Mọi con trỏ phải khác `NULL` và các giá trị đầu vào phải hữu hạn (`isfinite`).
     * @pre Ràng buộc hình học: `A >= 0`, `B >= 0`, `RF > 0`, `RE > 0`, `A >= B`.
     * @pre Giới hạn góc khớp đầu vào: `-90 < theta1, theta2, theta3 < 90` (độ).
     *
     * @retval KINEMATICS_ERROR_NONE              Tính toán thành công; `x`, `y`, `z` hợp lệ (`z < 0`).
     * @retval KINEMATICS_ERROR_INVALID_ARGUMENTS Con trỏ `NULL`, giá trị không hữu hạn, sai ràng buộc hình học, hoặc góc nằm ngoài `(-90, 90)` độ.
     * @retval KINEMATICS_ERROR_DIVIDE_BY_ZERO    Ba khớp khuỷu tạo hệ suy biến khiến mẫu số tiến tới 0.
     * @retval KINEMATICS_ERROR_OUT_OF_WORKSPACE  Các cánh tay thụ động không giao nhau hoặc nghiệm thu được không thỏa `z < 0`.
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
     * @brief Tính động học nghịch (Inverse Kinematics - IK) cho robot Delta 3-DOF (Input: tọa độ 3D, Output: góc khớp).
     *
     * @param[in]  A      Con trỏ tới bán kính từ tâm đế tĩnh đến khớp xoay chủ động (đơn vị độ dài nhất quán, vd: mm).
     * @param[in]  B      Con trỏ tới bán kính từ tâm đế động đến khớp cầu thụ động (cùng đơn vị độ dài với `A`).
     * @param[in]  RF     Con trỏ tới chiều dài cánh tay chủ động (cùng đơn vị độ dài với `A`).
     * @param[in]  RE     Con trỏ tới chiều dài cánh tay thụ động (cùng đơn vị độ dài với `A`).
     * @param[in]  x      Con trỏ tới tọa độ `x` của điểm mục tiêu (cùng đơn vị độ dài với `A`).
     * @param[in]  y      Con trỏ tới tọa độ `y` của điểm mục tiêu (cùng đơn vị độ dài với `A`).
     * @param[in]  z      Con trỏ tới tọa độ `z` của điểm mục tiêu (cùng đơn vị độ dài với `A`, phải `< 0`).
     * @param[out] theta1 Con trỏ tới biến lưu góc khớp chủ động thứ nhất (đơn vị: độ `deg`).
     * @param[out] theta2 Con trỏ tới biến lưu góc khớp chủ động thứ hai (đơn vị: độ `deg`).
     * @param[out] theta3 Con trỏ tới biến lưu góc khớp chủ động thứ ba (đơn vị: độ `deg`).
     *
     * @pre Mọi con trỏ phải khác `NULL` và các giá trị đầu vào phải hữu hạn (`isfinite`).
     * @pre Ràng buộc hình học: `A >= 0`, `B >= 0`, `RF > 0`, `RE > 0`, `A >= B`.
     * @pre Điểm mục tiêu phải nằm dưới mặt phẳng đế tĩnh (`z < 0`).
     *
     * @retval KINEMATICS_ERROR_NONE              Tính toán thành công; `theta1`, `theta2`, `theta3` tính bằng độ.
     * @retval KINEMATICS_ERROR_INVALID_ARGUMENTS Con trỏ `NULL`, giá trị không hữu hạn, hoặc sai ràng buộc hình học.
     * @retval KINEMATICS_ERROR_OUT_OF_WORKSPACE  `z >= 0`, điểm nằm ngoài tầm với, hoặc nghiệm khớp khuỷu không hướng ra ngoài.
     * @retval KINEMATICS_ERROR_DIVIDE_BY_ZERO    Điểm mục tiêu trùng với trục khớp xoay trên mặt phẳng làm việc của một tay (`d^2 ~ 0`).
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
