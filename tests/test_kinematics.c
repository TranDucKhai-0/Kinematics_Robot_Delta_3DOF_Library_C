#include <kinematics_delta_3dof.h>
#include <math.h>
#include <stdio.h>

static int g_tests_run = 0;
static int g_tests_failed = 0;

#define CHECK(cond, msg)                                                      \
    do                                                                        \
    {                                                                         \
        g_tests_run++;                                                        \
        if (!(cond))                                                          \
        {                                                                     \
            g_tests_failed++;                                                 \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg)); \
        }                                                                     \
    } while (0)

static void test_null_pointers(void)
{
    const kinematics_float_t A = (kinematics_float_t)60.0;
    const kinematics_float_t B = (kinematics_float_t)60.0;
    const kinematics_float_t RF = (kinematics_float_t)120.0;
    const kinematics_float_t RE = (kinematics_float_t)275.0;
    const kinematics_float_t x = (kinematics_float_t)0.0;
    const kinematics_float_t y = (kinematics_float_t)0.0;
    const kinematics_float_t z = (kinematics_float_t)-200.0;
    kinematics_float_t out1 = (kinematics_float_t)0.0;
    kinematics_float_t out2 = (kinematics_float_t)0.0;
    kinematics_float_t out3 = (kinematics_float_t)0.0;

    CHECK(kinematics_delta_3dof_inverse_kinematics(NULL, &B, &RF, &RE, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL A");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, NULL, &RF, &RE, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL B");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, NULL, &RE, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL RF");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, NULL, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL RE");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, NULL, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL x");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, &x, NULL, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL y");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, &x, &y, NULL, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL z");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, &x, &y, &z, NULL, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL theta1");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, &x, &y, &z, &out1, NULL, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL theta2");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, &x, &y, &z, &out1, &out2, NULL) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NULL theta3");

    const kinematics_float_t t = (kinematics_float_t)-10.0;
    CHECK(kinematics_delta_3dof_forward_kinematics(NULL, &B, &RF, &RE, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL A");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, NULL, &RF, &RE, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL B");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, NULL, &RE, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL RF");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, NULL, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL RE");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, NULL, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL theta1");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &t, NULL, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL theta2");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &t, &t, NULL, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL theta3");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &t, &t, &t, NULL, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL x");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &t, &t, &t, &out1, NULL, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL y");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &t, &t, &t, &out1, &out2, NULL) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NULL z");
}

static void test_invalid_arguments_and_nonfinite(void)
{
    const kinematics_float_t A = (kinematics_float_t)60.0;
    const kinematics_float_t B = (kinematics_float_t)60.0;
    const kinematics_float_t RF = (kinematics_float_t)120.0;
    const kinematics_float_t RE = (kinematics_float_t)275.0;
    const kinematics_float_t x = (kinematics_float_t)0.0;
    const kinematics_float_t y = (kinematics_float_t)0.0;
    const kinematics_float_t z = (kinematics_float_t)-200.0;
    const kinematics_float_t t = (kinematics_float_t)-10.0;

    const kinematics_float_t neg = (kinematics_float_t)-1.0;
    const kinematics_float_t zero = (kinematics_float_t)0.0;
    const kinematics_float_t bigB = (kinematics_float_t)80.0;
    const kinematics_float_t bad_ang_pos = (kinematics_float_t)181.0;
    const kinematics_float_t bad_ang_neg = (kinematics_float_t)-181.0;
    const kinematics_float_t qnan = (kinematics_float_t)NAN;
    const kinematics_float_t pinf = (kinematics_float_t)INFINITY;

    kinematics_float_t out1 = (kinematics_float_t)0.0;
    kinematics_float_t out2 = (kinematics_float_t)0.0;
    kinematics_float_t out3 = (kinematics_float_t)0.0;

    /* Tham số hình học không hợp lệ */
    CHECK(kinematics_delta_3dof_inverse_kinematics(&neg, &B, &RF, &RE, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK A < 0");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &neg, &RF, &RE, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK B < 0");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &zero, &RE, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK RF <= 0");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &zero, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK RE <= 0");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &bigB, &RF, &RE, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK A < B");

    CHECK(kinematics_delta_3dof_forward_kinematics(&neg, &B, &RF, &RE, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK A < 0");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &neg, &RF, &RE, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK B < 0");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &zero, &RE, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK RF <= 0");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &zero, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK RE <= 0");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &bigB, &RF, &RE, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK A < B");

    /* Góc ngoài [-180, 180] ở FK */
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &bad_ang_pos, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK theta1 > 180");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &t, &bad_ang_neg, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK theta2 < -180");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &t, &t, &bad_ang_pos, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK theta3 > 180");

    /* NaN và Inf */
    CHECK(kinematics_delta_3dof_inverse_kinematics(&qnan, &B, &RF, &RE, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NaN A");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &pinf, &RE, &x, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK Inf RF");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, &qnan, &y, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK NaN x");
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, &x, &pinf, &z, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "IK Inf y");

    CHECK(kinematics_delta_3dof_forward_kinematics(&qnan, &B, &RF, &RE, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NaN A");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &pinf, &t, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK Inf RE");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &qnan, &t, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK NaN theta1");
    CHECK(kinematics_delta_3dof_forward_kinematics(&A, &B, &RF, &RE, &t, &pinf, &t, &out1, &out2, &out3) == KINEMATICS_ERROR_INVALID_ARGUMENTS, "FK Inf theta2");
}

static void test_out_of_workspace_atomic(void)
{
    const kinematics_float_t A = (kinematics_float_t)60.0;
    const kinematics_float_t B = (kinematics_float_t)60.0;
    const kinematics_float_t RF = (kinematics_float_t)120.0;
    const kinematics_float_t RE = (kinematics_float_t)275.0;

    const kinematics_float_t sentinel = (kinematics_float_t)123.456;
    kinematics_float_t t1 = sentinel;
    kinematics_float_t t2 = sentinel;
    kinematics_float_t t3 = sentinel;

    /* Điểm (0, 0, -500) ngoài tầm vươn */
    const kinematics_float_t x1 = (kinematics_float_t)0.0;
    const kinematics_float_t y1 = (kinematics_float_t)0.0;
    const kinematics_float_t z1 = (kinematics_float_t)-500.0;
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, &x1, &y1, &z1, &t1, &t2, &t3) == KINEMATICS_ERROR_OUT_OF_WORKSPACE,
          "IK (0, 0, -500) out of workspace");
    CHECK(t1 == sentinel && t2 == sentinel && t3 == sentinel, "IK out of workspace must not overwrite output");

    /* Điểm lệch biên sao cho cánh tay 0 hợp lệ nhưng cánh tay 1/2 lỗi -> không ghi đè theta1 */
    const kinematics_float_t x2 = (kinematics_float_t)-280.0;
    const kinematics_float_t y2 = (kinematics_float_t)0.0;
    const kinematics_float_t z2 = (kinematics_float_t)-200.0;
    CHECK(kinematics_delta_3dof_inverse_kinematics(&A, &B, &RF, &RE, &x2, &y2, &z2, &t1, &t2, &t3) == KINEMATICS_ERROR_OUT_OF_WORKSPACE,
          "IK (-280, 0, -200) out of workspace");
    CHECK(t1 == sentinel && t2 == sentinel && t3 == sentinel, "IK partial failure must not overwrite theta1");
}

static void test_roundtrip_ik_fk(void)
{
    const kinematics_float_t A = (kinematics_float_t)60.0;
    const kinematics_float_t B = (kinematics_float_t)60.0;
    const kinematics_float_t RF = (kinematics_float_t)120.0;
    const kinematics_float_t RE = (kinematics_float_t)275.0;

#if defined(KINEMATICS_USE_DOUBLE)
    const double tol = 1e-10;
#else
    const double tol = 1e-3;
#endif

    const double pts[5][3] = {
        {0.0, 0.0, -200.0},
        {50.0, 30.0, -220.0},
        {-80.0, 60.0, -250.0},
        {100.0, -90.0, -240.0},
        {0.0, 0.0, -350.0},
    };

    for (size_t i = 0; i < 5; i++)
    {
        const kinematics_float_t x = (kinematics_float_t)pts[i][0];
        const kinematics_float_t y = (kinematics_float_t)pts[i][1];
        const kinematics_float_t z = (kinematics_float_t)pts[i][2];
        kinematics_float_t t1 = (kinematics_float_t)0.0;
        kinematics_float_t t2 = (kinematics_float_t)0.0;
        kinematics_float_t t3 = (kinematics_float_t)0.0;
        kinematics_float_t ox = (kinematics_float_t)0.0;
        kinematics_float_t oy = (kinematics_float_t)0.0;
        kinematics_float_t oz = (kinematics_float_t)0.0;

        kinematics_error_code_t ik_err = kinematics_delta_3dof_inverse_kinematics(
            &A, &B, &RF, &RE, &x, &y, &z, &t1, &t2, &t3);
        CHECK(ik_err == KINEMATICS_ERROR_NONE, "Round-trip IK succeeds");

        CHECK(t1 >= (kinematics_float_t)-80.0 && t1 <= (kinematics_float_t)45.0 &&
                  t2 >= (kinematics_float_t)-80.0 && t2 <= (kinematics_float_t)45.0 &&
                  t3 >= (kinematics_float_t)-80.0 && t3 <= (kinematics_float_t)45.0,
              "Round-trip theta within [-80, 45]");

        kinematics_error_code_t fk_err = kinematics_delta_3dof_forward_kinematics(
            &A, &B, &RF, &RE, &t1, &t2, &t3, &ox, &oy, &oz);
        CHECK(fk_err == KINEMATICS_ERROR_NONE, "Round-trip FK succeeds");

        const double dx = (double)ox - (double)x;
        const double dy = (double)oy - (double)y;
        const double dz = (double)oz - (double)z;
        const double err = sqrt(dx * dx + dy * dy + dz * dz);
        CHECK(err < tol, "Round-trip Euclidean error < tol");
    }
}

int main(void)
{
#if defined(KINEMATICS_USE_DOUBLE)
    printf("=== UNIT TEST DELTA 3-DOF (double) ===\n");
#else
    printf("=== UNIT TEST DELTA 3-DOF (float) ===\n");
#endif

    test_null_pointers();
    test_invalid_arguments_and_nonfinite();
    test_out_of_workspace_atomic();
    test_roundtrip_ik_fk();

    printf("Tong so kiem tra: %d | Dat: %d | Loi: %d\n",
           g_tests_run, g_tests_run - g_tests_failed, g_tests_failed);

    return (g_tests_failed == 0) ? 0 : 1;
}
