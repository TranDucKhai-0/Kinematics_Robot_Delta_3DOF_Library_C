#include <kinematics_delta_3dof.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    printf("=== VI DU MINH HOA SU DUNG THU VIEN DELTA 3-DOF ===\n\n");

    const kinematics_float_t A = (kinematics_float_t)60.0;   // Khoang cach tu tam base den khop xoay tren [mm]
    const kinematics_float_t B = (kinematics_float_t)60.0;   // Khoang cach tu tam end-effector den khop xoay duoi [mm]
    const kinematics_float_t RF = (kinematics_float_t)120.0; // Chieu dai canh tay chu dong [mm]
    const kinematics_float_t RE = (kinematics_float_t)275.0; // Chieu dai canh tay thu dong [mm]

    // Dong hoc nghich (IK) - Nhap toa do 3D -> Tinh goc khop
    const kinematics_float_t target_x = (kinematics_float_t)0.0;
    const kinematics_float_t target_y = (kinematics_float_t)0.0;
    const kinematics_float_t target_z = (kinematics_float_t)-200.0;

    kinematics_float_t theta1 = (kinematics_float_t)0.0;
    kinematics_float_t theta2 = (kinematics_float_t)0.0;
    kinematics_float_t theta3 = (kinematics_float_t)0.0;

    printf("[IK] Tinh dong hoc nghich cho diem target:\n");
    printf("     X = %.2f mm, Y = %.2f mm, Z = %.2f mm\n",
           (double)target_x, (double)target_y, (double)target_z);

    kinematics_error_code_t ik_err = kinematics_delta_3dof_inverse_kinematics(
        &A, &B, &RF, &RE,
        &target_x, &target_y, &target_z,
        &theta1, &theta2, &theta3);
    if (ik_err != KINEMATICS_ERROR_NONE)
    {
        printf("Loi IK! Ma loi: %d\n", (int)ik_err);
        return EXIT_FAILURE;
    }

    printf("-> Ket qua goc khop tinh duoc (Degree):\n");
    printf("   Theta 1 = %.6f deg\n", (double)theta1);
    printf("   Theta 2 = %.6f deg\n", (double)theta2);
    printf("   Theta 3 = %.6f deg\n", (double)theta3);

    // Dong hoc thuan (FK) - Nhap goc khop -> Tinh toa do 3D
    kinematics_float_t out_x = (kinematics_float_t)0.0;
    kinematics_float_t out_y = (kinematics_float_t)0.0;
    kinematics_float_t out_z = (kinematics_float_t)0.0;

    printf("\n[FK] Tinh dong hoc thuan tu cac goc khop tren:\n");

    kinematics_error_code_t fk_err = kinematics_delta_3dof_forward_kinematics(
        &A, &B, &RF, &RE,
        &theta1, &theta2, &theta3,
        &out_x, &out_y, &out_z);
    if (fk_err != KINEMATICS_ERROR_NONE)
    {
        printf("Loi FK! Ma loi: %d\n", (int)fk_err);
        return EXIT_FAILURE;
    }

    printf("-> Ket qua toa do thuc te thu ve:\n");
    printf("   X = %.6f mm\n", (double)out_x);
    printf("   Y = %.6f mm\n", (double)out_y);
    printf("   Z = %.6f mm\n", (double)out_z);

    printf("\n=== HOAN THANH VI DU ===\n");
    return EXIT_SUCCESS;
}
