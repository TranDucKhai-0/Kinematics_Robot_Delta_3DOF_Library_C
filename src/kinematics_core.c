#include <kinematics_delta_3dof.h>

/* __________________ Include __________________ */
#include "kinematics_math.h"
#include <stddef.h>

kinematics_error_code_t kinematics_delta_3dof_inverse_kinematics(const kinematics_float_t *A,
                                                                 const kinematics_float_t *B,
                                                                 const kinematics_float_t *RF,
                                                                 const kinematics_float_t *RE,
                                                                 const kinematics_float_t *x,
                                                                 const kinematics_float_t *y,
                                                                 const kinematics_float_t *z,
                                                                 kinematics_float_t *theta1,
                                                                 kinematics_float_t *theta2,
                                                                 kinematics_float_t *theta3)

{
    // Kiểm tra các con trỏ đầu vào và đầu ra
    if (A == NULL || B == NULL || RF == NULL || RE == NULL ||
        x == NULL || y == NULL || z == NULL ||
        theta1 == NULL || theta2 == NULL || theta3 == NULL)
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;

    const kinematics_float_t aVal = *A;
    const kinematics_float_t bVal = *B;
    const kinematics_float_t rfVal = *RF;
    const kinematics_float_t reVal = *RE;
    const kinematics_float_t xVal = *x;
    const kinematics_float_t yVal = *y;
    const kinematics_float_t zVal = *z;

    // Kiểm tra các giá trị đầu vào
    if (!isfinite(aVal) || !isfinite(bVal) || !isfinite(rfVal) || !isfinite(reVal) ||
        !isfinite(xVal) || !isfinite(yVal) || !isfinite(zVal) ||
        !(aVal >= KF(0.0)) || !(bVal >= KF(0.0)) || !(rfVal > KF(0.0)) || !(reVal > KF(0.0)) || !(aVal >= bVal))
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;

    const kinematics_float_t RF2 = sqr(rfVal);
    const kinematics_float_t RE2 = sqr(reVal);

    kinematics_float_t thetaTemp[3];
    kinematics_float_t pointEi[3] = {xVal, yVal, zVal};

    for (int8_t i = 0; i < 3; i++)
    {
        _Passive_Rotation(xVal, yVal, zVal, _ANGLE_ARM[i], &pointEi[0], &pointEi[1], &pointEi[2]); // Xoay điểm Eo mục tiêu (End-effector) về hệ tọa độ local của cánh tay thứ i

        pointEi[0] += bVal; // Tọa độ Ei tại từng cánh tay

        const kinematics_float_t d = KINEMATICS_SQRT(sqr(pointEi[0] - aVal) + sqr(pointEi[2]));
        // Kiểm tra khoảng cách hợp lệ (tránh chia cho 0)
        if (d < KF(1e-6))
            return KINEMATICS_ERROR_DIVIDE_BY_ZERO;

        // Tính toán giao điểm giữa hình cầu (cánh tay dưới re) và vòng tròn (cánh tay trên rf)
        const kinematics_float_t p = (RF2 - RE2 + sqr(pointEi[1]) + sqr(d)) / (2 * d);
        // check
        if ((p > rfVal) || (p < -rfVal))
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

        kinematics_float_t diffSq = RF2 - sqr(p);
        if (diffSq < KF(0.0))
        {
            if (diffSq > -KF(1e-6)) // Nếu sai số âm rất nhỏ do số thực, coi như bằng 0
                diffSq = KF(0.0);
            else
                return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
        }
        const kinematics_float_t H = KINEMATICS_SQRT(diffSq);

        const kinematics_float_t P_i[3] = {aVal + p * (pointEi[0] - aVal) / d,
                                           KF(0.0),
                                           p * (pointEi[2]) / d};

        // Vector vuông góc để tìm 2 nghiệm giao điểm
        const kinematics_float_t vector[2] = {-pointEi[2], pointEi[0] - aVal};

        kinematics_float_t j[2][3]; // Hai nghiệm giao điểm (x1, y1, z1) và (x2, y2, z2)

        j[0][0] = P_i[0] + (H / d) * vector[0]; // x1
        j[0][1] = KF(0.0);
        j[0][2] = P_i[2] + (H / d) * vector[1]; // z1

        j[1][0] = P_i[0] - (H / d) * vector[0]; // x2
        j[1][1] = KF(0.0);
        j[1][2] = P_i[2] - (H / d) * vector[1]; // z2

        // Chọn nghiệm có tọa độ x lớn hơn (khớp khuỷu hướng ra ngoài)
        const int8_t idx = (j[0][0] >= j[1][0]) ? 0 : 1;

        // Chọn nghiệm thỏa điều kiện (x > A)
        if (j[idx][0] > aVal)
            thetaTemp[i] = rad2deg(KINEMATICS_ATAN2(j[idx][2], j[idx][0] - aVal)); // Chuyển đổi từ radian sang độ
        else
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
    }

    *theta1 = thetaTemp[0];
    *theta2 = thetaTemp[1];
    *theta3 = thetaTemp[2];

    return KINEMATICS_ERROR_NONE;
}

kinematics_error_code_t kinematics_delta_3dof_forward_kinematics(const kinematics_float_t *A,
                                                                 const kinematics_float_t *B,
                                                                 const kinematics_float_t *RF,
                                                                 const kinematics_float_t *RE,
                                                                 const kinematics_float_t *theta1,
                                                                 const kinematics_float_t *theta2,
                                                                 const kinematics_float_t *theta3,
                                                                 kinematics_float_t *x,
                                                                 kinematics_float_t *y,
                                                                 kinematics_float_t *z)
{
    // Kiểm tra các con trỏ đầu vào và đầu ra
    if (A == NULL || B == NULL || RF == NULL || RE == NULL ||
        theta1 == NULL || theta2 == NULL || theta3 == NULL ||
        x == NULL || y == NULL || z == NULL)
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;

    const kinematics_float_t aVal = *A;
    const kinematics_float_t bVal = *B;
    const kinematics_float_t rfVal = *RF;
    const kinematics_float_t reVal = *RE;
    const kinematics_float_t t1 = *theta1;
    const kinematics_float_t t2 = *theta2;
    const kinematics_float_t t3 = *theta3;

    // Kiểm tra các giá trị đầu vào
    if (!isfinite(aVal) || !isfinite(bVal) || !isfinite(rfVal) || !isfinite(reVal) ||
        !isfinite(t1) || !isfinite(t2) || !isfinite(t3) ||
        !(aVal >= KF(0.0)) || !(bVal >= KF(0.0)) || !(rfVal > KF(0.0)) || !(reVal > KF(0.0)) || !(aVal >= bVal) ||
        !(t1 >= KF(-180.0)) || !(t1 <= KF(180.0)) ||
        !(t2 >= KF(-180.0)) || !(t2 <= KF(180.0)) ||
        !(t3 >= KF(-180.0)) || !(t3 <= KF(180.0)))
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;

    // Trích xuất các biến đầu vào vào mảng để tận dụng vòng lặp
    const kinematics_float_t thetaArray[3] = {
        deg2rad(t1),
        deg2rad(t2),
        deg2rad(t3)};

    // Biến chứa tọa độ của các khớp nối trong hệ trục cục bộ và global
    kinematics_float_t jLocalVirtual[3][3];
    kinematics_float_t jGlobal[3][3];

    // Tính vị trí của các khớp nối trong hệ trục cục bộ của từng arm
    for (int8_t i = 0; i < 3; i++)
    {
        kinematics_float_t sinVal, cosVal;

        // Dùng sincosf để tối ưu hiệu suất
        _kinematics_sincosf(thetaArray[i], &sinVal, &cosVal);

        jLocalVirtual[i][0] = aVal + rfVal * cosVal - bVal; // x
        jLocalVirtual[i][1] = KF(0.0); // y
        jLocalVirtual[i][2] = rfVal * sinVal; // z

        // Xoay hệ trục từng arm ngược về hệ global
        _Passive_Rotation(jLocalVirtual[i][0], jLocalVirtual[i][1], jLocalVirtual[i][2], -_ANGLE_ARM[i],
                          &jGlobal[i][0], &jGlobal[i][1], &jGlobal[i][2]);
    }

    const kinematics_float_t A1 = 2 * (jGlobal[0][0] - jGlobal[1][0]);
    const kinematics_float_t B1 = 2 * (jGlobal[1][1]);
    const kinematics_float_t C1 = 2 * (jGlobal[0][2] - jGlobal[1][2]);
    const kinematics_float_t D1 = sqr(jGlobal[0][0]) - sqr(jGlobal[1][0]) - sqr(jGlobal[1][1]) + sqr(jGlobal[0][2]) - sqr(jGlobal[1][2]);

    const kinematics_float_t A2 = 2 * (jGlobal[0][0] - jGlobal[2][0]);
    const kinematics_float_t B2 = 2 * (jGlobal[2][1]);
    const kinematics_float_t C2 = 2 * (jGlobal[0][2] - jGlobal[2][2]);
    const kinematics_float_t D2 = sqr(jGlobal[0][0]) - sqr(jGlobal[2][0]) - sqr(jGlobal[2][1]) + sqr(jGlobal[0][2]) - sqr(jGlobal[2][2]);

    const kinematics_float_t denom = A1 * B2 - A2 * B1;
    // Kiểm tra mẫu số (tránh chia cho 0)
    if (KINEMATICS_FABS(denom) < KF(1e-6))
        return KINEMATICS_ERROR_DIVIDE_BY_ZERO;

    const kinematics_float_t A0 = (-D1 * B2 + D2 * B1) / denom;
    const kinematics_float_t C0 = (A1 * D2 - A2 * D1) / denom;
    const kinematics_float_t B0 = (-C1 * B2 + C2 * B1) / denom;
    const kinematics_float_t D0 = (A1 * C2 - A2 * C1) / denom;

    const kinematics_float_t A_ = A0 - jGlobal[0][0];

    const kinematics_float_t b = sqr(B0) + sqr(D0) + 1;
    const kinematics_float_t c = 2 * B0 * A_ + 2 * C0 * D0 - 2 * jGlobal[0][2];
    const kinematics_float_t d = sqr(A_) + sqr(C0) + sqr(jGlobal[0][2]) - sqr(reVal);

    kinematics_float_t delta = sqr(c) - 4 * b * d;
    if (delta < KF(0.0))
    {
        if (delta > -KF(1e-6)) // Nếu sai số âm rất nhỏ do số thực, coi như bằng 0
            delta = KF(0.0);
        else
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
    }

    // Chọn nghiệm z thấp hơn (Robot Delta hướng xuống - mặc định)
    const kinematics_float_t z0 = KINEMATICS_FMIN((-c + KINEMATICS_SQRT(delta)) / (2 * b), (-c - KINEMATICS_SQRT(delta)) / (2 * b));

    *x = A0 + B0 * z0;
    *y = C0 + D0 * z0;
    *z = z0;

    return KINEMATICS_ERROR_NONE;
}
