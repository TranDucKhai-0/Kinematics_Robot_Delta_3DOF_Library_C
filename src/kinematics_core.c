#include <kinematics_delta_3dof.h>

/* __________________ Include __________________ */
#include "kinematics_math.h"
#include <stddef.h>
#include <stdint.h>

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

    // Điểm mục tiêu phải nằm dưới mặt phẳng đế tĩnh (trục Z hướng lên)
    if (!(zVal < KF(0.0)))
        return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

    // Tính trước các đại lượng bất biến ngoài vòng lặp
    const kinematics_float_t RF2 = sqr(rfVal);
    const kinematics_float_t rf2MinusRe2 = RF2 - sqr(reVal);
    const kinematics_float_t baDiff = bVal - aVal;
    const kinematics_float_t z2 = sqr(zVal);
    const kinematics_float_t d2Eps = RF2 * KF(1e-12);

    // Xoay điểm Eo mục tiêu (End-effector) về hệ tọa độ local của 3 cánh tay (0, +120, -120 độ)
    const kinematics_float_t xHalf = xVal * _cos120;
    const kinematics_float_t yHalf = yVal * _cos120;
    const kinematics_float_t xSin = xVal * _sin120;
    const kinematics_float_t ySin = yVal * _sin120;

    const kinematics_float_t exArr[3] = {xVal, xHalf + ySin, xHalf - ySin};
    const kinematics_float_t eyArr[3] = {yVal, yHalf - xSin, yHalf + xSin};

    kinematics_float_t thetaTemp[3];

    for (uint_fast8_t i = 0; i < (uint_fast8_t)3; i++)
    {
        const kinematics_float_t dx = exArr[i] + baDiff;
        const kinematics_float_t d2 = sqr(dx) + z2;
        // Kiểm tra khoảng cách hợp lệ trước khi căn bậc hai (tránh chia cho 0)
        if (d2 < d2Eps)
            return KINEMATICS_ERROR_DIVIDE_BY_ZERO;
        const kinematics_float_t d = KINEMATICS_SQRT(d2);

        // Tính toán giao điểm giữa hình cầu (cánh tay dưới re) và vòng tròn (cánh tay trên rf)
        const kinematics_float_t p = (rf2MinusRe2 + sqr(eyArr[i]) + d2) / (KF(2.0) * d);
        if ((p > rfVal) || (p < -rfVal))
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

        kinematics_float_t diffSq = RF2 - sqr(p);
        if (diffSq < KF(0.0))
            diffSq = KF(0.0);
        const kinematics_float_t H = KINEMATICS_SQRT(diffSq);

        // Chọn nghiệm khớp khuỷu hướng ra ngoài (z < 0 nên -H*z > 0; không cần chia d vì d > 0 không đổi dấu và tỉ lệ của atan2)
        const kinematics_float_t jxScaled = p * dx - H * zVal;
        const kinematics_float_t jzScaled = p * zVal + H * dx;

        if (jxScaled <= KF(0.0))
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

        thetaTemp[i] = rad2deg(KINEMATICS_ATAN2(jzScaled, jxScaled)); // Chuyển đổi từ radian sang độ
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
        !(t1 > KF(-90.0)) || !(t1 < KF(90.0)) ||
        !(t2 > KF(-90.0)) || !(t2 < KF(90.0)) ||
        !(t3 > KF(-90.0)) || !(t3 < KF(90.0)))
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;

    // Trích xuất các biến đầu vào vào mảng để tận dụng vòng lặp
    const kinematics_float_t thetaRad[3] = {
        deg2rad(t1),
        deg2rad(t2),
        deg2rad(t3)};

    kinematics_float_t xLocal[3];
    kinematics_float_t jz[3];
    const kinematics_float_t abDiff = aVal - bVal;

    // Tính vị trí khớp khuỷu trong mặt phẳng cục bộ của từng arm
    for (uint_fast8_t i = 0; i < (uint_fast8_t)3; i++)
    {
        xLocal[i] = abDiff + rfVal * KINEMATICS_COS(thetaRad[i]);
        jz[i] = rfVal * KINEMATICS_SIN(thetaRad[i]);
    }

    const kinematics_float_t twoJ0x = KF(2.0) * xLocal[0];
    const kinematics_float_t j0Norm2 = sqr(xLocal[0]) + sqr(jz[0]);

    // Hệ phương trình giao 3 mặt cầu trong hệ trục global (tay 1 tại +120°, tay 2 tại -120°)
    const kinematics_float_t A1 = twoJ0x + xLocal[1];
    const kinematics_float_t B1 = xLocal[1] * _sqrt3;
    const kinematics_float_t C1 = KF(2.0) * (jz[0] - jz[1]);
    const kinematics_float_t D1 = -j0Norm2 + sqr(xLocal[1]) + sqr(jz[1]);

    const kinematics_float_t A2 = twoJ0x + xLocal[2];
    const kinematics_float_t B2 = -xLocal[2] * _sqrt3;
    const kinematics_float_t C2 = KF(2.0) * (jz[0] - jz[2]);
    const kinematics_float_t D2 = -j0Norm2 + sqr(xLocal[2]) + sqr(jz[2]);

    const kinematics_float_t denom = A1 * B2 - A2 * B1;
    const kinematics_float_t denomEps = sqr(abDiff + rfVal) * KINEMATICS_EPS_SCALE;
    // Kiểm tra mẫu số (tránh chia cho 0)
    if (KINEMATICS_FABS(denom) < denomEps)
        return KINEMATICS_ERROR_DIVIDE_BY_ZERO;

    const kinematics_float_t invDenom = KF(1.0) / denom;
    const kinematics_float_t A0 = (-D1 * B2 + D2 * B1) * invDenom;
    const kinematics_float_t C0 = (A1 * D2 - A2 * D1) * invDenom;
    const kinematics_float_t B0 = (-C1 * B2 + C2 * B1) * invDenom;
    const kinematics_float_t D0 = (A1 * C2 - A2 * C1) * invDenom;

    const kinematics_float_t A_ = A0 - xLocal[0];
    const kinematics_float_t re2 = sqr(reVal);

    const kinematics_float_t b = sqr(B0) + sqr(D0) + KF(1.0);
    const kinematics_float_t c = KF(2.0) * (B0 * A_ + C0 * D0 - jz[0]);
    const kinematics_float_t d = sqr(A_) + sqr(C0) + sqr(jz[0]) - re2;

    kinematics_float_t delta = sqr(c) - KF(4.0) * b * d;
    const kinematics_float_t deltaEps = re2 * KINEMATICS_EPS_SCALE;
    if (delta < KF(0.0))
    {
        if (delta > -deltaEps) // Nếu sai số âm rất nhỏ do số thực, coi như bằng 0
            delta = KF(0.0);
        else
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
    }

    // Chọn nghiệm z thấp hơn (b >= 1 > 0 nên nghiệm trừ luôn nhỏ hơn)
    const kinematics_float_t z0 = (-c - KINEMATICS_SQRT(delta)) / (KF(2.0) * b);
    if (!(z0 < KF(0.0)))
        return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

    *x = A0 + B0 * z0;
    *y = C0 + D0 * z0;
    *z = z0;

    return KINEMATICS_ERROR_NONE;
}
