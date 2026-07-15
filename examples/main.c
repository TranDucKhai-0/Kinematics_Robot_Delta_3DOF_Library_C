#include "kinematics_library.h"
#include <stdio.h>

int main() {
    printf("=== VI DU MINH HOA SU DUNG THU VIEN DELTA ROBOT ===\n\n");

    // Khai bao va khoi tao robot
    kinematics_robot_object_t robot;
    float A = 30.0f;              // Khoang cach tu tam base den khop xoay tren
    float RF = 100.0f;            // Chieu dai canh tay tren
    float RE = 200.0f;            // Chieu dai canh tay duoi
    float R_WORKSPACE = 150.0f;   // Ban kinh vung lam viec
    float Z_WORKSPACE_MAX = 50.0f;// Gioi han chieu cao Z tren
    float Z_WORKSPACE_MIN = -250.0f; // Gioi han chieu cao Z duoi

    int init_status = Kinematics_Robot_Init(&robot, A, RF, RE, R_WORKSPACE, Z_WORKSPACE_MAX, Z_WORKSPACE_MIN);
    if (init_status != 0) {
        printf("Khoi tao robot that bai! Ma loi: %d\n", init_status);
        return init_status;
    }
    printf("Khoi tao robot thanh cong.\n");

    // Dong hoc nghich (IK) - Nhap toa do 3D -> Tinh goc khop
    kinematics_point_t target_pos = {0.0f, 0.0f, -180.0f}; // Diem muc tieu o trung tam
    kinematics_theta_t output_angles;

    printf("\n[IK] Tinh dong hoc nghich cho diem target:\n");
    printf("     X = %.2f mm, Y = %.2f mm, Z = %.2f mm\n", target_pos.x, target_pos.y, target_pos.z);

    kinematics_error_code_t ik_err = Kinematics_Call_Inverse(&robot, &target_pos, &output_angles);
    if (ik_err != KINEMATICS_ERROR_NONE) {
        printf("Loi IK! Ma loi: %d\n", ik_err);
        return -1;
    }
    printf("-> Ket qua goc khop tinh duoc (Degree):\n");
    printf("   Theta 1 = %.4f deg\n", output_angles.theta_1);
    printf("   Theta 2 = %.4f deg\n", output_angles.theta_2);
    printf("   Theta 3 = %.4f deg\n", output_angles.theta_3);

    // Dong hoc thuan (FK) - Nhap goc khop -> Tinh toa do 3D
    kinematics_point_t output_pos;
    printf("\n[FK] Tinh dong hoc thuan tu cac goc khop tren:\n");

    kinematics_error_code_t fk_err = Kinematics_Call_Forward(&robot, &output_angles, &output_pos);
    if (fk_err != KINEMATICS_ERROR_NONE) {
        printf("Loi FK! Ma loi: %d\n", fk_err);
        return -1;
    }
    printf("-> Ket qua toa do thuc te thu ve:\n");
    printf("   X = %.4f mm\n", output_pos.x);
    printf("   Y = %.4f mm\n", output_pos.y);
    printf("   Z = %.4f mm\n", output_pos.z);

    printf("\n=== HOAN THANH VI DU ===\n");
    return 0;
}
