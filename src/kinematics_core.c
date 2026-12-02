#include <kinematics_delta_3dof.h>

/* __________________ Include __________________ */
#include "kinematics_math.c"

kinematics_error_code_t kinematics_delta_3dof_inverse_kinematics(const float A,
                                                                 const float B,
                                                                 const float RF,
                                                                 const float RE,
                                                                 const float x,
                                                                 const float y,
                                                                 const float z,
                                                                 float *theta1,
                                                                 float *theta2,
                                                                 float *theta3)

{
    const float RF2 = sqr(RF);
    const float RE2 = sqr(RE);

    float *thetaTarget[3] = {theta1, theta2, theta3};
    float pointEi[3] = {x, y, z};

    for (int8_t i = 0; i < 3; i++)
    {
        _Passive_Rotation(x, y, z, _ANGLE_ARM[i], &pointEi[0], &pointEi[1], &pointEi[2]); // Xoay điểm Eo mục tiêu (End-effector) về hệ tọa độ local của cánh tay thứ i

        pointEi[0] += B; // Tọa độ Ei tại từng cánh tay

        const float d = sqrtf(sqr(pointEi[0] - A) + sqr(pointEi[2]));
        // Kiểm tra khoảng cách hợp lệ (tránh chia cho 0)
        if (d < 1e-6f)
            return KINEMATICS_ERROR_DIVIDE_BY_ZERO;

        // Tính toán giao điểm giữa hình cầu (cánh tay dưới re) và vòng tròn (cánh tay trên rf)
        const float p = (RF2 - RE2 + sqr(pointEi[1]) + sqr(d)) / (2 * d);
        // check
        if ((p > RF) || (p < -RF))
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

        float diffSq = RF2 - sqr(p);
        if (diffSq < 0.0f)
        {
            if (diffSq > -1e-6f) // Nếu sai số âm rất nhỏ do số thực, coi như bằng 0
                diffSq = 0.0f;
            else
                return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
        }
        const float H = sqrtf(diffSq);

        const float P_i[3] = {A + p * (pointEi[0] - A) / d,
                              0.0f,
                              p * (pointEi[2]) / d};

        // Vector vuông góc để tìm 2 nghiệm giao điểm
        const float vector[2] = {-pointEi[2], pointEi[0] - A};

        float j[2][3]; // Hai nghiệm giao điểm (x1, y1, z1) và (x2, y2, z2)

        j[0][0] = P_i[0] + (H / d) * vector[0]; // x1
        j[0][1] = 0.0f;
        j[0][2] = P_i[2] + (H / d) * vector[1]; // z1

        j[1][0] = P_i[0] - (H / d) * vector[0]; // x2
        j[1][1] = 0.0f;
        j[1][2] = P_i[2] - (H / d) * vector[1]; // z2

        // CHọn nghiệm lớn hơn
        const float xGreater = fmaxf(j[0][0], j[1][0]);

        // chọn nghiệm thỏa điều kiện (x > A) và (z <= 0) hoặc (z >= 0) tùy thuộc vào cấu hình cánh tay
        if (xGreater > A)
            *thetaTarget[i] = atan2f(j[0][2], xGreater - A);
        else
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

        *thetaTarget[i] = rad2deg(*thetaTarget[i]); // Chuyển đổi từ radian sang độ
    }
    return KINEMATICS_ERROR_NONE;
}

kinematics_error_code_t kinematics_delta_3dof_forward_kinematics(const float A,
                                                                 const float B,
                                                                 const float RF,
                                                                 const float RE,
                                                                 const float theta1,
                                                                 const float theta2,
                                                                 const float theta3,
                                                                 float *x,
                                                                 float *y,
                                                                 float *z)
{
    // Trích xuất các biến đầu vào vào mảng để tận dụng vòng lặp
    const float thetaArray[3] = {
        deg2rad(theta1),
        deg2rad(theta2),
        deg2rad(theta3)};

    // Biến chứa tọa độ của các khớp nối trong hệ trục cục bộ và global
    float jLocalVirtual[3][3];
    float jGlobal[3][3];

    // Tính vị trí của các khớp nối trong hệ trục cục bộ của từng arm
    for (int8_t i = 0; i < 3; i++)
    {
        float sinVal, cosVal;

        // Dùng sincosf để tối ưu hiệu suất
        _kinematics_sincosf(thetaArray[i], &sinVal, &cosVal);

        jLocalVirtual[i][0] = A + RF * cosVal - B; // x
        jLocalVirtual[i][1] = 0.0f; // y
        jLocalVirtual[i][2] = RF * sinVal; // z

        // Xoay hệ trục từng arm ngược về hệ global
        _Passive_Rotation(jLocalVirtual[i][0], jLocalVirtual[i][1], jLocalVirtual[i][2], -_ANGLE_ARM[i],
                          &jGlobal[i][0], &jGlobal[i][1], &jGlobal[i][2]);
    }

    const float A1 = 2 * (jGlobal[0][0] - jGlobal[1][0]);
    const float B1 = 2 * (jGlobal[1][1]);
    const float C1 = 2 * (jGlobal[0][2] - jGlobal[1][2]);
    const float D1 = sqr(jGlobal[0][0]) - sqr(jGlobal[1][0]) - sqr(jGlobal[1][1]) + sqr(jGlobal[0][2]) - sqr(jGlobal[1][2]);

    const float A2 = 2 * (jGlobal[0][0] - jGlobal[2][0]);
    const float B2 = 2 * (jGlobal[2][1]);
    const float C2 = 2 * (jGlobal[0][2] - jGlobal[2][2]);
    const float D2 = sqr(jGlobal[0][0]) - sqr(jGlobal[2][0]) - sqr(jGlobal[2][1]) + sqr(jGlobal[0][2]) - sqr(jGlobal[2][2]);

    const float denom = A1 * B2 - A2 * B1;
    // Kiểm tra mẫu số (tránh chia cho 0)
    if (fabsf(denom) < 1e-6f)
        return KINEMATICS_ERROR_DIVIDE_BY_ZERO;

    const float A0 = (-D1 * B2 + D2 * B1) / denom;
    const float C0 = (A1 * D2 - A2 * D1) / denom;
    const float B0 = (-C1 * B2 + C2 * B1) / denom;
    const float D0 = (A1 * C2 - A2 * C1) / denom;

    const float A_ = A0 - jGlobal[0][0];

    const float b = sqr(B0) + sqr(D0) + 1;
    const float c = 2 * B0 * A_ + 2 * C0 * D0 - 2 * jGlobal[0][2];
    const float d = sqr(A_) + sqr(C0) + sqr(jGlobal[0][2]) - sqr(RE);

    const float delta = sqr(c) - 4 * b * d;
    if (delta < 0)
        return KINEMATICS_ERROR_OUT_OF_WORKSPACE;

    // Chọn nghiệm z thấp hơn (Robot Delta hướng xuống - mặc định)
    const float z0 = fminf((-c + sqrtf(delta)) / (2 * b), (-c - sqrtf(delta)) / (2 * b));

    *x = A0 + B0 * z0;
    *y = C0 + D0 * z0;
    *z = z0;

    return KINEMATICS_ERROR_NONE;
}