/** @file test_linalg.c
 * @author Jan Zwiener (jan@zwiener.org)
 *
 * Unit tests of the numerical backend: linalg.c (matrix helpers),
 * miniblas.c (reference BLAS subset) and kalman_udu.c (Bierman/Thornton
 * UDU filter). Built with the backend's default scratch sizes, not with
 * the reduced KALMAN_MAX_* limits of the filter builds, because the
 * noise column regression case needs more than the filters do. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "kalman_udu.h"
#include "linalg.h"
#include "miniblas.h"

#define DEG2RAD(x) (((x) * (float)M_PI / 180.0f))

static int failures = 0;

/* Every check counts, only failures are printed: the BLAS scenarios run
   a few thousand element checks. */
#define CHECK_WITHIN(tol, expected, actual, name)                                  \
    do {                                                                           \
        const double _e = (double)(expected);                                      \
        const double _a = (double)(actual);                                        \
        if (!(fabs(_e - _a) <= (double)(tol)))                                     \
        {                                                                          \
            printf("FAIL %s:%d %s: %g vs %g\n", __FILE__, __LINE__, name, _a, _e); \
            failures++;                                                            \
        }                                                                          \
    } while (0)

#define CHECK(cond)                                               \
    do {                                                          \
        if (!(cond))                                              \
        {                                                         \
            printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                           \
        }                                                         \
    } while (0)

/* Fill H (n x n) with the Hilbert matrix H(i,j) = 1/(i+j+1). */
static void hilbert(float* H, int n)
{
    for (int c = 0; c < n; c++)
    {
        for (int r = 0; r < n; r++) { H[r + c * n] = 1.0f / (float)(r + c + 1); }
    }
}

/* Conventional covariance prediction as the reference for the UDU
   prediction: x = Phi*x (x may be NULL) and
   P = Phi*P*Phi' + G*diag(Q)*G' with P full and symmetric. */
#define REF_MAX_N 15
#define REF_MAX_R 27
static void ref_kalman_predict(float* x, float* P, const float* Phi, const float* G, const float* Q,
                               int n, int r)
{
    float tmp[REF_MAX_N * REF_MAX_N];
    if (x)
    {
        float xn[REF_MAX_N];
        matmul("N", "N", n, 1, n, 1.0f, Phi, x, 0.0f, xn);
        memcpy(x, xn, sizeof(float) * (size_t)n);
    }
    matmul("N", "N", n, n, n, 1.0f, Phi, P, 0.0f, tmp);
    matmul("N", "T", n, n, n, 1.0f, tmp, Phi, 0.0f, P);
    for (int j = 0; j < n; j++)
    {
        for (int i = 0; i < n; i++)
        {
            float s = 0.0f;
            for (int k = 0; k < r; k++) { s += G[i + k * n] * Q[k] * G[j + k * n]; }
            P[i + j * n] += s;
        }
    }
}

static void scenario_matmul(void)
{
    printf("=== matmul: C = alpha*op(A)*op(B) + beta*C ===\n");
    // Test Matrix Multiplication
    {
        const float A[4]    = {1, 4, 3, 2};             // A = 2 rows x 2 columns
        const float B[6]    = {2, 3, 5, 6, 3, 9};       // B= 2 rows x 3 columns
        float       C[6]    = {1, 1, 1, 1, 1, 1};       // Output: A*B -> 2 rows x 3 columns
        const float Cexp[6] = {35, 44, 71, 98, 92, 92}; // C = 3*A*B + 2*C
        const float alpha   = 3.0f;
        const float beta    = 2.0f;
        matmul("N", "N", 2, 3, 2, alpha, A, B, beta, C);
        for (int i = 0; i < 6; i++)
        {
            CHECK_WITHIN(1.0e-08f, Cexp[i], C[i], "Error in matrix multiplication");
        }
        printf("[x] test C = alpha*A*B + beta*C (matmul)\n");
    }
    {
        const float A[6]    = {9, 6, -5, 10, -3, 9}; // A = 2 rows x 3 columns
        float       B[4]    = {-1, -1, -1, -1};      // Output: A*A' -> 2 rows x 2 columns
        const float Bexp[4] = {115, -23, -23, 217};  // B = 1*A*A' + 0*B
        const float alpha   = 1.0f;
        const float beta    = 0.0f;
        matmul("N", "T", 2, 2, 3, alpha, A, A, beta, B);
        for (int i = 0; i < 4; i++)
        {
            CHECK_WITHIN(1.0e-08f, Bexp[i], B[i], "Error in matrix multiplication");
        }
        printf("[x] test C = A*A' (matmul)\n");
    }
    {
        const float A[4]    = {1, 4, 3, 2};       // A = 2 rows x 2 columns
        const float B[6]    = {2, 3, 5, 6, 3, 9}; // B= 2 rows x 3 columns
        float       C[6]    = {2, 2, 2, 2, 2, 2}; // Output: A*B -> 2 rows x 3 columns
        const float Cexp[6] = {21, 18, 43.5f, 40.5f, 58.5f, 40.5f}; // C = 1.5*A'*B + 0*C
        const float alpha   = 1.5f;
        const float beta    = 0.0f;
        matmul("T", "N", 2, 3, 2, alpha, A, B, beta, C);
        for (int i = 0; i < 6; i++)
        {
            CHECK_WITHIN(1.0e-08f, Cexp[i], C[i], "Error in matrix multiplication");
        }
        printf("[x] test C = alpha*A'*B (matmul)\n");
    }
    {
        const float A[]    = {1, -10, 5, 3, -20, 7}; // A = 3 rows x 2 columns
        const float B[]    = {-1, 4, -2, 5, -3, 6};  // B= 2 rows x 3 columns
        float       C[]    = {3, 3, 3, 3};
        const float Cexp[] = {4, 16, -16, -46}; // C = 1*A'*B'
        const float alpha  = 1.0f;
        const float beta   = 0.0f;

        matmul("T", "T", 2, 2, 3, alpha, A, B, beta, C);
        for (int i = 0; i < 4; i++)
        {
            CHECK_WITHIN(1.0e-08f, Cexp[i], C[i], "Error in matrix multiplication");
        }
        printf("[x] test C = A'*B' (matmul)\n");
    }
}

static void scenario_cholesky(void)
{
    printf("=== cholesky of a near singular Hilbert matrix ===\n");
    // Test cholesky decomposition
    {
#define CHOLESKY_TEST_N 8
        const int n = CHOLESKY_TEST_N;
        float     L[CHOLESKY_TEST_N * CHOLESKY_TEST_N];
        hilbert(L, n);                        // L = hilbert(n) put hilbert matrix into L
        const int result = cholesky(L, n, 0); // L = chol(L) inplace calc.
        CHECK(result == 0 && "Cholesky calculation test failed");
        // test if L*L' actually is equal to H:
        float LLt[CHOLESKY_TEST_N * CHOLESKY_TEST_N];
        matmul("N", "T", n, n, n, 1.0f, L, L, 0.0, LLt); // LLt = L*L'
        float H[CHOLESKY_TEST_N * CHOLESKY_TEST_N];
        hilbert(H, n);                    // recreate expected result
        const float threshold = 1.5e-08f; // comparable error of independent MATLAB test
        for (int i = 0; i < n * n; i++)
        {
            CHECK_WITHIN(threshold, H[i], LLt[i], "cholesky decomp. of Hilbert matrix failed");
        }
        printf("[x] Cholesky decomposition on close to singular matrix "
               "(cholesky)\n");
    }
}

static void scenario_trisolveright(void)
{
    printf("=== trisolveright: X*op(L) = B ===\n");
    // Right-hand side triangular solve
    {
        const float L[]    = {2, 3, 0, 1};         // 2 x 2 matrix
        float       B[]    = {8, 18, 28, 2, 4, 6}; // 3 x 2 matrix
        float       Xexp[] = {1, 3, 5, 2, 4, 6};   // X*L = B
        trisolveright(L, B, 2, 3, "N");
        const float threshold = 1.0e-08f;
        for (int i = 0; i < 2 * 3; i++)
        {
            CHECK_WITHIN(threshold, B[i], Xexp[i], "trisolveright failed");
        }
        printf("[x] Right-hand side triangular solve (trisolveright)\n");
    }
    {
        const float L[]    = {2, 3, 0, 1};            // 2 x 2 matrix
        float       B[]    = {12, 10, 8, 21, 17, 13}; // 3 x 2 matrix
        float       Xexp[] = {6, 5, 4, 3, 2, 1};      // X*L' = B
        trisolveright(L, B, 2, 3, "T");
        const float threshold = 1.0e-08f;
        for (int i = 0; i < 2 * 3; i++)
        {
            CHECK_WITHIN(threshold, B[i], Xexp[i], "trisolveright with transpose failed");
        }
        printf("[x] Right-hand side triangular solve with transpose (trisolveright)\n");
    }
    {
        float L[3 * 3];
        float Xexp[3 * 3];
        float B[3 * 3];
        hilbert(L, 3);
        hilbert(Xexp, 3);
        cholesky(L, 3, 0);
        matmul("N", "N", 3, 3, 3, 1.0f, Xexp, L, 0.0f, B);
        trisolveright(L, B, 3, 3, "N");
        const float threshold = 1.0e-07f;
        for (int i = 0; i < 3 * 3; i++)
        {
            CHECK_WITHIN(threshold, B[i], Xexp[i], "trisolveright with transpose failed");
        }
        printf("[x] Right-hand side triangular solve test case #2 (trisolveright)\n");
    }
}

static void scenario_udu_factorization(void)
{
    printf("=== udu: A = U*diag(d)*U' ===\n");
    {
        const float A[3 * 3] = {9, 6, 8, 6, 6, 7, 8, 7, 9};
        float       U[3 * 3] = {-1, 0, 0, -1, -1, 0, -1, -1, -1};
        float       d[3]     = {-1, -1, -1};
        udu(A, U, d, 3);

        const float Uexp[3 * 3] = {1, 0, 0, -0.4f, 1, 0, 0.8889f, 0.7778f, 1};
        const float dexp[3]     = {1.8f, 0.5556f, 9};
        const float threshold   = 1.0e-03f;
        for (int i = 0; i < 3 * 3; i++)
        {
            CHECK_WITHIN(threshold, U[i], Uexp[i], "UDU: U test failed");
        }
        for (int i = 0; i < 3; i++)
        {
            CHECK_WITHIN(threshold, d[i], dexp[i], "UDU: d test failed");
        }
    }
}

/* Symmetric helpers on top of ssymm_/ssyrk_, checked against matmul() on
   the full symmetric matrix. Only the upper triangle of the inputs is
   read, so the strictly lower triangle carries garbage on purpose. */
static void scenario_matmulsym_rankupdate(void)
{
    printf("=== matmulsym and symmetricrankupdate ===\n");
    const float A_full[9] = {4, 1, 2, 1, 5, 3, 2, 3, 6};
    float       A_upper[9];
    memcpy(A_upper, A_full, sizeof(A_upper));
    A_upper[1] = A_upper[2] = A_upper[5] = 99.0f; /* lower triangle not referenced */
    const float B[6]                     = {1, -2, 3, 0.5f, 4, -1}; /* 3 x 2 */
    float       C[6];
    float       Cexp[6];
    matmulsym(A_upper, B, 3, 2, C);
    matmul("N", "N", 3, 2, 3, 1.0f, A_full, B, 0.0f, Cexp);
    for (int i = 0; i < 6; i++) { CHECK_WITHIN(1.0e-5f, Cexp[i], C[i], "matmulsym C = A*B"); }

    /* P = P - E*E', upper triangle written, lower triangle untouched */
    const float E[6] = {0.5f, -1, 0.25f, 1, 0.5f, -0.5f}; /* 3 x 2 */
    float       P[9];
    memcpy(P, A_full, sizeof(P));
    float EEt[9];
    matmul("N", "T", 3, 3, 2, 1.0f, E, E, 0.0f, EEt);
    symmetricrankupdate(P, E, 3, 2);
    for (int c = 0; c < 3; c++)
    {
        for (int r = 0; r < 3; r++)
        {
            const float expected =
                (r <= c) ? A_full[r + c * 3] - EEt[r + c * 3] : A_full[r + c * 3];
            CHECK_WITHIN(1.0e-5f, expected, P[r + c * 3], "symmetricrankupdate P = P - E*E'");
        }
    }
}

/* Failure paths: udu() on a matrix that is not positive definite and a
   scalar update with a non-positive or NaN variance. Both report -1, the
   scalar update leaves the filter state untouched. */
static void scenario_udu_rejects_invalid(void)
{
    printf("=== udu/kalman_udu_scalar reject invalid input ===\n");
    const float A[4] = {1, 2, 2, -3}; /* indefinite */
    float       U[4];
    float       d[2];
    CHECK(udu(A, U, d, 2) == -1);

    const float H[2]     = {1, 0};
    float       x[2]     = {1, 2};
    float       Uf[4]    = {1, 0, 0.5f, 1};
    float       df[2]    = {2, 3};
    const float bad_R[3] = {0.0f, -1.0f, NAN};
    for (int k = 0; k < 3; k++) { CHECK(kalman_udu_scalar(x, Uf, df, 0.5f, bad_R[k], H, 2) == -1); }
    CHECK_WITHIN(0.0f, 1.0f, x[0], "x untouched");
    CHECK_WITHIN(0.0f, 2.0f, x[1], "x untouched");
    CHECK_WITHIN(0.0f, 0.5f, Uf[2], "U untouched");
    CHECK_WITHIN(0.0f, 2.0f, df[0], "d untouched");
    CHECK_WITHIN(0.0f, 3.0f, df[1], "d untouched");
}

static void scenario_kalman_udu_update(void)
{
    printf("=== kalman_udu: Bierman measurement update ===\n");
    {
        const float R[3 * 3]  = {0.25f, 0, 0, 0, 0.25f, 0, 0, 0, 0.25f};
        const float z[3]      = {16.2688f, 17.9169f, 16.8706f};
        const float Ht[4 * 3] = {8, 1, 6, 1, 3, 5, 7, 2, 4, 9, 2, 3};
        float       x[4]      = {1, 1, 1, 1};
        float       P[4 * 4]  = {0.04f, 0, 0, 0, 0, 0.04f, 0, 0, 0, 0, 0.04f, 0, 0, 0, 0, 0.04f};
        float       U[4 * 4];
        float       d[4];
        int         result;

        result = udu(P, U, d, 4);
        CHECK(result == 0);

        result = kalman_udu(x, U, d, z, R, Ht, 4, 3, 0.0f, 0);
        CHECK(result == 0);

        const float xexp[4]     = {0.906426012f, 0.904562052f, 1.201702724f, 0.976775052f};
        const float threshold   = 1.0e-06f;
        const float Uexp[4 * 4] = {1.000000000000000f,
                                   0.0f,
                                   0.0f,
                                   0.0f,
                                   -0.619422572178478f,
                                   1.000000000000000f,
                                   0.0f,
                                   0.0f,
                                   -0.717109934386682f,
                                   -0.147377605926585f,
                                   1.000000000000000f,
                                   0.0f,
                                   -0.055997010835721f,
                                   -0.277195167517748f,
                                   -0.055997010835721f,
                                   1.000000000000000f};
        const float dexp[4]     = {2.62467e-03f, 3.259279e-03f, 7.977724e-03f, 3.67391e-02f};
        for (int i = 0; i < 4; i++)
        {
            CHECK_WITHIN(threshold, x[i], xexp[i], "kalman_udu state vector calculation failed");
            CHECK_WITHIN(threshold, d[i], dexp[i], "kalman_udu d[] calculation failed");
        }
        for (int i = 0; i < 4 * 4; i++)
        {
            CHECK_WITHIN(threshold, U[i], Uexp[i], "kalman_udu U matrix calculation failed");
        }
        printf("[x] Kalman Filter Update (kalman_udu)\n");
    }
}

static void scenario_decorrelate(void)
{
    printf("=== decorrelate: whitening of correlated measurements ===\n");
    // decorr Test
    {
        float R[4] = {1.328125f, 8.45f, 8.45f, 56.2525f};
        float z[]  = {16.25f, -11.0f};
        float Ht[] = {1.0f, -0.5f, 0.25f, 0.1f, 5.0f, -2.0f};

        const float zexp[]    = {14.100479758212652f, -72.481609669099413f};
        const float Hexp[]    = {0.867721831274625f,  -0.433860915637312f, 0.216930457818656f,
                                 -3.968112807452599f, 5.183967022924173f,  -2.275160677878139f};
        const float threshold = 1.0e-04f;

        int result = decorrelate(z, Ht, R, 3, 2);

        CHECK(result == 0);

        for (int i = 0; i < 2; i++)
        {
            CHECK_WITHIN(threshold, z[i], zexp[i], "decorrelate z calculation failed");
        }
        for (int i = 0; i < 2 * 2; i++)
        {
            CHECK_WITHIN(threshold, Ht[i], Hexp[i], "decorrelate H calculation failed");
        }
        printf("[x] Measurement decorrelation test (decorrelate)\n");
    }
}

static void scenario_kalman_udu_robust(void)
{
    printf("=== kalman_udu: chi2 downweighting of an outlier ===\n");
    // Robust UDU Kalman Filter Test
    {
        int         result;
        const float P[]  = {144.010f, 120.0120f, 120.012f, 100.0144f};
        float       Ht[] = {1.0f, -0.5f, 0.1f, 5.0f};
        float       x[]  = {10.0f, -5.0f};
        float       z[]  = {1.250000000000000e+01f, -1.240000000000000e+02f};
        float       R[]  = {1.328125000000000e+00f, 8.449999999999999e+00f, 8.449999999999999e+00f,
                            5.625250000000000e+01f};

        float U[2 * 2];
        float d[2];
        result = udu(P, U, d, 2);
        CHECK(result == 0);
        const float chi2_threshold = 3.8415f;

        decorrelate(z, Ht, R, 2, 2);
        mateye(R, 2); // set R to eye(2)
        result = kalman_udu(x, U, d, z, R, Ht, 2, 2, chi2_threshold, 1);
        CHECK(result == 0);

        const float x_robust_exp[] = {9.918531929653216f, -5.068338573737113f};
        const float U_exp[]        = {1.0f, 0, 1.198931661436124f, 1.0f};
        const float d_exp[]        = {1.932847767499027e-03f, 2.641859030819114e+00f};
        const float threshold      = 1.0e-04f;
        for (int i = 0; i < 2; i++)
        {
            CHECK_WITHIN(threshold, x[i], x_robust_exp[i],
                         "kalman_udu robust state vector calculation failed");
            CHECK_WITHIN(threshold, d[i], d_exp[i], "kalman_udu robust d[] calculation failed");
        }
        for (int i = 0; i < 2 * 2; i++)
        {
            CHECK_WITHIN(threshold, U[i], U_exp[i],
                         "kalman_udu robust U matrix calculation failed");
        }
        printf("[x] Robust UDU Kalman Filter Test with Outlier\n");
    }
}

static void scenario_kalman_udu_predict(void)
{
    printf("=== kalman_udu_predict: Thornton time update ===\n");
    // Temporal Update Test (source: predict_test())
    {
        const float Q[]      = {0.1f, 0.2f};
        const float G[]      = {1, 0, 0.5f, 0, 1, 0.5f};
        float       x[]      = {1, 2, 3};
        const float Phi[]    = {1, 0, 0, 0.5f, 1, 0, 0.25f, 0.1f, 1};
        float       P[3 * 3] = {1.050000f, 0.170000f,  -0.180000f, 0.170000f, 1.260000f,
                                0.420000f, -0.180000f, 0.420000f,  1.040000f};
        int         n        = 3;
        int         r        = 2;

        ref_kalman_predict(x, P, Phi, G, Q, n, r);

        float x_exp[3 * 1] = {2.750000f, 2.300000f, 3.000000f};
        float P_exp[3 * 3] = {1.715000f, 0.934000f, 0.340000f, 0.934000f, 1.554400f,
                              0.624000f, 0.340000f, 0.624000f, 1.115000f};

        const float threshold = 0.001f;
        for (int i = 0; i < n; i++)
        {
            CHECK_WITHIN(threshold, x[i], x_exp[i], "reference prediction x calculation failed");
        }
        for (int i = 0; i < n * n; i++)
        {
            CHECK_WITHIN(threshold, P[i], P_exp[i], "reference prediction P calculation failed");
        }
        printf("[x] Reference prediction (ref_kalman_predict)\n");
    }
    // UDU Temporal Update Test (source: thornton_test())
    {
        const float Q[]   = {0.1f, 0.2f};
        const float G[]   = {1, 0, 0.5f, 0, 1, 0.5f};
        float       x[]   = {1, 2, 3};
        const float Phi[] = {1, 0, 0, 0.5f, 1, 0, 0.25f, 0.1f, 1};
        float       U[]   = {1, 0, 0, 0.2226f, 1, 0, -0.1731f, 0.4038f, 1};
        float       d[]   = {0.9648f, 1.0904f, 1.0400f};
        int         n     = 3;
        int         r     = 2;

        const float x_exp[] = {2.7500f, 2.3000f, 3.0000f};
        const float U_exp[] = {1, 0, 0, 0.6171f, 1, 0, 0.3049f, 0.5596f, 1};
        const float d_exp[] = {1.1524f, 1.2052f, 1.1150f};

        kalman_udu_predict(x, U, d, Phi, G, Q, n, r);

        const float threshold = 0.001f;
        for (int i = 0; i < n; i++)
        {
            CHECK_WITHIN(threshold, x[i], x_exp[i], "kalman_udu_predict x calculation failed");
            CHECK_WITHIN(threshold, d[i], d_exp[i], "kalman_udu_predict d calculation failed");
        }
        for (int i = 0; i < n * n; i++)
        {
            CHECK_WITHIN(threshold, U[i], U_exp[i],
                         "kalman_udu_predict U matrix calculation failed");
        }
        printf("[x] UDU Kalman Filter Prediction Test\n");
    }
}

static void scenario_kalman_udu_predict_noise_columns(void)
{
    printf("=== kalman_udu_predict: more noise inputs than states ===\n");
    // UDU vs. conventional prediction with more noise inputs than states
    // (r > n). Regression test: the Thornton implementation used to drop
    // the G/Q noise columns n..r-1 from the diagonal d[i] computation,
    // while the off-diagonal U numerators correctly summed all r columns.
    // The mismatched numerator/denominator in U(j,i) = sigma/d(i) makes
    // the U/d factors drift away from the true covariance, and repeated
    // predictions inflate the covariance of the leading states by orders
    // of magnitude. Scenario captured from a 15-state GNSS/INS error-state
    // filter (pos/vel/att NED + acc/gyr bias, 12 IMU noise inputs plus 15
    // per-state process noise columns, r = 27) during a driven turn at
    // 20 m/s: over the 40 prediction steps (dt = 10 ms) between two GNSS
    // fixes the reported north position sigma grew from 2.5 m to 182 m,
    // while the conventional propagation (ref_kalman_predict) stays at 2.5 m.
    // The reference is the exact P = Phi*P*Phi' + G*diag(Q)*G'.
    {
        enum
        {
            n = 15,
            r = 12 + n
        };
        const float dt = 0.01f;

        /* R^n_b (column-major 3x3) */
        const float R_b2n[9] = {
            3.420661688e-01f,  9.395312071e-01f, -1.648036949e-02f,
            -9.396541119e-01f, 3.421245813e-01f, 7.797265425e-04f,
            6.370918825e-03f,  1.521913055e-02f, 9.998637438e-01f,
        };
        /* bias-corrected specific force (body frame, m/s^2) */
        const float f_b[3] = {4.869354371e-02f, 2.293688035e+00f, -9.862355076e+00f};
        /* start covariance, captured right after a GNSS position/velocity
           fusion (column-major 15x15, symmetric) */
        static const float P_captured[15 * 15] = {
            6.275630951e+00f,  -2.096741796e-01f, 2.693099086e-04f,  9.683361714e-05f,
            -2.414057599e-05f, -8.205005543e-06f, -5.065396067e-07f, -1.533648515e-07f,
            -2.775529708e-07f, -1.006490891e-08f, -3.841195849e-06f, -9.283506586e-08f,
            1.753609169e-08f,  3.250868463e-09f,  -2.067388394e-08f, -2.096741796e-01f,
            3.429657936e+00f,  -1.217236277e-02f, -1.254909672e-03f, 4.301865993e-04f,
            1.622411364e-04f,  3.027708590e-05f,  -3.794940767e-06f, 3.102736446e-05f,
            8.148734923e-05f,  2.090147173e-04f,  1.820889156e-05f,  -9.363282629e-07f,
            6.758882876e-08f,  -5.397930636e-08f, 2.693099086e-04f,  -1.217236277e-02f,
            3.339066744e+00f,  -9.021248668e-03f, 2.772434673e-04f,  1.075744512e-03f,
            2.299123735e-04f,  -6.481336459e-05f, 4.245445016e-04f,  7.868356770e-04f,
            1.705709845e-03f,  1.400194742e-04f,  -5.087721547e-06f, 1.085206350e-06f,
            -1.369184884e-05f, 9.683361714e-05f,  -1.254909672e-03f, -9.021248668e-03f,
            2.600157633e-03f,  -1.361552568e-04f, 4.156612704e-05f,  1.057054615e-04f,
            -3.462216409e-05f, 1.371711987e-04f,  4.146613355e-04f,  6.951030227e-04f,
            8.348078700e-05f,  -3.070508001e-06f, 6.825728178e-07f,  -2.617930477e-06f,
            -2.414057599e-05f, 4.301865993e-04f,  2.772434673e-04f,  -1.361552568e-04f,
            2.320276806e-03f,  3.345407313e-04f,  1.232088289e-05f,  3.415871470e-05f,
            -1.507329725e-04f, -1.218195466e-04f, 3.275835479e-05f,  2.714509719e-06f,
            -2.031447366e-06f, -6.938698220e-07f, 1.204643468e-05f,  -8.205005543e-06f,
            1.622411364e-04f,  1.075744512e-03f,  4.156612704e-05f,  3.345407313e-04f,
            1.160995220e-03f,  1.397654887e-05f,  2.447431507e-05f,  7.344139885e-05f,
            -2.740010095e-04f, 2.769560379e-04f,  -4.650793562e-05f, 1.056897304e-06f,
            -2.165951969e-07f, -4.471836291e-06f, -5.065396067e-07f, 3.027708590e-05f,
            2.299123735e-04f,  1.057054615e-04f,  1.232088289e-05f,  1.397654887e-05f,
            1.830104520e-05f,  -5.232201147e-06f, 4.234128210e-05f,  5.178011997e-05f,
            7.421223563e-05f,  1.086221073e-05f,  -9.406794561e-07f, 3.179075065e-07f,
            -7.664800705e-07f, -1.533648515e-07f, -3.794940767e-06f, -6.481336459e-05f,
            -3.462216409e-05f, 3.415871470e-05f,  2.447431507e-05f,  -5.232201147e-06f,
            4.740915756e-06f,  -1.637232344e-05f, -2.954669071e-05f, 1.640356459e-06f,
            -1.958109578e-06f, 3.838594012e-07f,  -2.628139839e-07f, 3.312841841e-07f,
            -2.775529708e-07f, 3.102736446e-05f,  4.245445016e-04f,  1.371711987e-04f,
            -1.507329725e-04f, 7.344139885e-05f,  4.234128210e-05f,  -1.637232344e-05f,
            1.712403027e-04f,  2.056307130e-05f,  1.447079121e-04f,  1.271651126e-05f,
            -1.873234282e-06f, 1.595513481e-06f,  -6.113786640e-06f, -1.006490891e-08f,
            8.148734923e-05f,  7.868356770e-04f,  4.146613355e-04f,  -1.218195466e-04f,
            -2.740010095e-04f, 5.178011997e-05f,  -2.954669071e-05f, 2.056307130e-05f,
            4.916741746e-04f,  1.355423592e-04f,  5.622779281e-05f,  -3.718324479e-06f,
            -9.177537663e-08f, 3.531997891e-06f,  -3.841195849e-06f, 2.090147173e-04f,
            1.705709845e-03f,  6.951030227e-04f,  3.275835479e-05f,  2.769560379e-04f,
            7.421223563e-05f,  1.640356459e-06f,  1.447079121e-04f,  1.355423592e-04f,
            5.903920392e-04f,  6.304989074e-05f,  -1.712204835e-06f, -5.494115953e-07f,
            -4.890363471e-06f, -9.283506586e-08f, 1.820889156e-05f,  1.400194742e-04f,
            8.348078700e-05f,  2.714509719e-06f,  -4.650793562e-05f, 1.086221073e-05f,
            -1.958109578e-06f, 1.271651126e-05f,  5.622779281e-05f,  6.304989074e-05f,
            1.515639269e-05f,  -4.886890679e-07f, -1.009280908e-07f, -2.190714099e-08f,
            1.753609169e-08f,  -9.363282629e-07f, -5.087721547e-06f, -3.070508001e-06f,
            -2.031447366e-06f, 1.056897304e-06f,  -9.406794561e-07f, 3.838594012e-07f,
            -1.873234282e-06f, -3.718324479e-06f, -1.712204835e-06f, -4.886890679e-07f,
            6.952762277e-08f,  -2.420478040e-08f, -1.405859074e-08f, 3.250868463e-09f,
            6.758882876e-08f,  1.085206350e-06f,  6.825728178e-07f,  -6.938698220e-07f,
            -2.165951969e-07f, 3.179075065e-07f,  -2.628139839e-07f, 1.595513481e-06f,
            -9.177537663e-08f, -5.494115953e-07f, -1.009280908e-07f, -2.420478040e-08f,
            2.805341026e-08f,  -4.141682197e-08f, -2.067388394e-08f, -5.397930636e-08f,
            -1.369184884e-05f, -2.617930477e-06f, 1.204643468e-05f,  -4.471836291e-06f,
            -7.664800705e-07f, 3.312841841e-07f,  -6.113786640e-06f, 3.531997891e-06f,
            -4.890363471e-06f, -2.190714099e-08f, -1.405859074e-08f, -4.141682197e-08f,
            3.836048847e-07f,
        };

        /* specific force in the n-frame: f_n = R^n_b * f_b */
        float f_n[3];
        matmul("N", "N", 3, 1, 3, 1.0f, R_b2n, f_b, 0.0f, f_n);

        /* error-state layout: pos(0-2), vel(3-5), att(6-8),
           acc-bias(9-11), gyr-bias(12-14). Transition: pos <- vel,
           vel <- [f_n]x * att, vel <- -R * acc-bias, att <- -R * gyr-bias */
        float Phi[n * n];
        mateye(Phi, n);
        for (int i = 0; i < 3; i++) { MAT_ELEM(Phi, 0 + i, 3 + i, n, n) += dt; }
        MAT_ELEM(Phi, 3, 7, n, n) += +f_n[2] * dt;
        MAT_ELEM(Phi, 3, 8, n, n) += -f_n[1] * dt;
        MAT_ELEM(Phi, 4, 6, n, n) += -f_n[2] * dt;
        MAT_ELEM(Phi, 4, 8, n, n) += +f_n[0] * dt;
        MAT_ELEM(Phi, 5, 6, n, n) += +f_n[1] * dt;
        MAT_ELEM(Phi, 5, 7, n, n) += -f_n[0] * dt;
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                MAT_ELEM(Phi, 3 + i, 9 + j, n, n) += -MAT_ELEM(R_b2n, i, j, 3, 3) * dt;
                MAT_ELEM(Phi, 6 + i, 12 + j, n, n) += -MAT_ELEM(R_b2n, i, j, 3, 3) * dt;
            }
        }

        /* noise mapping G (n x r) and diagonal Q (r x 1): columns 0-2
           accel white noise -> vel, 3-5 gyro white noise -> att, 6-11
           bias random walks, 12-26 additional per-state process noise */
        float G[n * r];
        float Q[r];
        memset(G, 0, sizeof(G));
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                MAT_ELEM(G, 3 + i, 0 + j, n, r) = MAT_ELEM(R_b2n, i, j, 3, 3);
                MAT_ELEM(G, 6 + i, 3 + j, n, r) = -MAT_ELEM(R_b2n, i, j, 3, 3);
            }
            MAT_ELEM(G, 9 + i, 6 + i, n, r)  = 1.0f;
            MAT_ELEM(G, 12 + i, 9 + i, n, r) = 1.0f;
            Q[0 + i]                         = 3.846815369e-06f * dt; /* accel PSD (m/s^2)^2/Hz */
            Q[3 + i]                         = 3.384637998e-11f * dt; /* gyro PSD (rad/s)^2/Hz */
            Q[6 + i]                         = 1.0e-07f * dt;         /* accel bias RW PSD */
            Q[9 + i]                         = 2.0e-12f * dt;         /* gyro bias RW PSD */
        }
        for (int i = 0; i < n; i++) { MAT_ELEM(G, i, 12 + i, n, r) = 1.0f; }
        /* per-state extra process noise: pos 0.01 m, vel 0.05 m/s,
           att 0.01 deg, biases 0 (their random walk is in cols 6-11) */
        const float sigma_extra[5] = {0.01f, 0.05f, DEG2RAD(0.01f), 0.0f, 0.0f};
        for (int i = 0; i < n; i++)
        {
            const float s = sigma_extra[i / 3];
            Q[12 + i]     = s * s * dt;
        }

        /* same start, two propagation paths */
        float P[n * n];
        memcpy(P, P_captured, sizeof(P));
        float U[n * n];
        float d[n];
        int   result = udu(P_captured, U, d, n);
        CHECK(result == 0);

        for (int step = 0; step < 40; step++)
        {
            ref_kalman_predict((float*)0, P, Phi, G, Q, n, r);
            kalman_udu_predict((float*)0, U, d, Phi, G, Q, n, r);
        }

        /* reconstruct diag(U*diag(d)*U') and compare both paths */
        for (int i = 0; i < n; i++)
        {
            float p_udu = 0.0f;
            for (int k = 0; k < n; k++)
            {
                const float u_ik = MAT_ELEM(U, i, k, n, n);
                p_udu += u_ik * u_ik * d[k];
            }
            const float sig_ref = sqrtf(MAT_ELEM(P, i, i, n, n));
            const float sig_udu = sqrtf(p_udu);
            CHECK_WITHIN(0.02f * sig_ref + 1.0e-6f, sig_ref, sig_udu,
                         "kalman_udu_predict diverges from conventional "
                         "prediction for r > n");
        }
        printf("[x] UDU Kalman Filter Prediction Test (r > n)\n");
    }
}

/* miniblas.c branch coverage: linalg.c's wrappers (matmul/trisolve/
 * trisolveright/matmulsym/symmetricrankupdate) each only ever call the
 * underlying strsm_/sgemm_/ssyrk_/ssymm_/strmm_ with ONE fixed set of
 * flags, so most of these reference-BLAS routines' side/uplo/transa/
 * diag/alpha/beta branches (and their parameter-check "info" paths)
 * are otherwise never exercised. These tests call miniblas.h's
 * functions directly to close that gap.
 *
 * Where possible the check is a property of the routine itself (e.g.
 * strsm_'s defining equation op(A)*X = alpha*B, verified against the
 * already-tested matmul()) rather than a hand-transcribed expected
 * matrix, less error-prone and exercises every side/uplo/transa/diag
 * combination through one loop instead of 16 hand-written cases.
 * sgemm_ itself can't use matmul() as an oracle (matmul() *is* sgemm_),
 * so those cases use alpha=0/beta=0/1/other and A=identity, whose
 * results are trivial to state analytically. */

static void scenario_strsm(void)
{
    printf("=== strsm_ (triangular solve) branch coverage ===\n");

    const int m = 3, n = 2;
    /* Deliberately not fully dense: idx1=(1,0) and idx6=(0,2) are 0, so
       both the "skip if zero" and "accumulate if nonzero" outcomes of
       the a[...] != 0.f checks get exercised for whichever triangle a
       given uplo keeps (the other triangle is zeroed unconditionally
       below regardless of these particular entries). */
    const float base_a3[9] = {4, 0, 2, 1, 5, 1, 0, 1, 6}; /* 3x3, col-major */
    /* idx1=(1,0) is 0 too, for the same reason as base_a3 above but on
       the 2x2 side=R matrix (whose only off-diagonal slot per triangle
       otherwise never sees a zero, since uplo=U/L each only reference
       one of the two off-diagonal-adjacent entries). */
    const float base_a2[4] = {4, 0, 1, 3}; /* 2x2, col-major */
    /* idx0=(0,0) and idx2=(2,0) of column 0 are 0: side=L's zero-skip
       loops over B run in *either* direction depending on uplo
       (increasing for uplo=L, decreasing for uplo=U), and this in-place
       back-substitution overwrites already-visited B entries as it
       goes, so only the position visited *first* in a given direction
       still holds its original value when checked. idx0 covers the
       increasing (uplo=L) case, idx2 the decreasing (uplo=U) case. */
    const float       base_b[6]  = {0, -2, 0, -4, 5, -1}; /* 3x2, col-major */
    const char* const sides[2]   = {"L", "R"};
    const char* const uplos[2]   = {"U", "L"};
    const char* const transas[3] = {"N", "T", "C"}; /* T and C are equivalent for real matrices */
    const char* const diags[2]   = {"N", "U"};
    const float       alphas[2]  = {1.0f, 2.0f}; /* 1.0 hits the "skip the pre-scale" branches */

    for (int si = 0; si < 2; si++)
    {
        for (int ui = 0; ui < 2; ui++)
        {
            for (int ti = 0; ti < 3; ti++)
            {
                for (int di = 0; di < 2; di++)
                {
                    for (int ai = 0; ai < 2; ai++)
                    {
                        const char* side   = sides[si];
                        const char* uplo   = uplos[ui];
                        const char* transa = transas[ti];
                        const char* diag   = diags[di];
                        const int   nrowa  = (side[0] == 'L') ? m : n;

                        float A[9];
                        memcpy(A, (nrowa == 3) ? base_a3 : base_a2,
                               sizeof(float) * (size_t)(nrowa * nrowa));
                        for (int c = 0; c < nrowa; c++)
                        {
                            for (int r = 0; r < nrowa; r++)
                            {
                                if ((uplo[0] == 'U' && r > c) || (uplo[0] == 'L' && r < c))
                                {
                                    A[r + c * nrowa] = 0.0f;
                                }
                            }
                        }
                        if (diag[0] == 'U')
                        {
                            for (int k = 0; k < nrowa; k++) { A[k + k * nrowa] = 1.0f; }
                        }

                        float Borig[6];
                        memcpy(Borig, base_b, sizeof(Borig));
                        float B[6];
                        memcpy(B, base_b, sizeof(B));

                        int       mi = m, ni = n, lda = nrowa, ldb = m;
                        float     alpha = alphas[ai];
                        const int rc =
                            strsm_(side, uplo, transa, diag, &mi, &ni, &alpha, A, &lda, B, &ldb);
                        CHECK(rc == 0 && "strsm_ unexpected error code");

                        /* Defining property: op(A)*X = alpha*B (side=L), or
                           X*op(A) = alpha*B (side=R), checked via matmul(). */
                        const char* transa_for_matmul = (transa[0] == 'C') ? "T" : transa;
                        float       result[6];
                        if (side[0] == 'L')
                        {
                            matmul(transa_for_matmul, "N", m, n, m, 1.0f, A, B, 0.0f, result);
                        }
                        else { matmul("N", transa_for_matmul, m, n, n, 1.0f, B, A, 0.0f, result); }
                        for (int k = 0; k < m * n; k++)
                        {
                            CHECK_WITHIN(1.0e-03f, alpha * Borig[k], result[k],
                                         "strsm_ residual check (op(A)*X == alpha*B) failed");
                        }
                    }
                }
            }
        }
    }
    printf("[x] strsm_ all side/uplo/transa/diag/alpha combinations (residual check)\n");

    /* alpha == 0: B must be zeroed regardless of A/side/uplo (quick
       special-case ahead of the actual solve). */
    {
        float     A[9] = {1, 0.5f, 0.3f, 0, 1, 0.2f, 0, 0, 1};
        float     B[6] = {1, 2, 3, 4, 5, 6};
        int       mi = 3, ni = 2, lda = 3, ldb = 3;
        float     alpha = 0.0f;
        const int rc    = strsm_("L", "L", "N", "U", &mi, &ni, &alpha, A, &lda, B, &ldb);
        CHECK(rc == 0);
        for (int k = 0; k < 6; k++)
        {
            CHECK_WITHIN(0.0f, 0.0f, B[k], "strsm_ alpha=0 must zero B");
        }
        printf("[x] strsm_ alpha=0 zeroes B\n");
    }

    /* Quick return: m==0 or n==0 must be a no-op (B untouched). */
    {
        float     A[1] = {1.0f};
        float     B[1] = {42.0f};
        int       mi = 0, ni = 1, lda = 1, ldb = 1;
        float     alpha = 1.0f;
        const int rc    = strsm_("L", "L", "N", "U", &mi, &ni, &alpha, A, &lda, B, &ldb);
        CHECK(rc == 0);
        CHECK_WITHIN(0.0f, 42.0f, B[0], "strsm_ m=0 quick return must not touch B");
        printf("[x] strsm_ m=0/n=0 quick return\n");
    }
    /* Same quick return, reached via n==0 instead of m==0. */
    {
        float     A[1] = {1.0f};
        float     B[1] = {42.0f};
        int       mi = 1, ni = 0, lda = 1, ldb = 1;
        float     alpha = 1.0f;
        const int rc    = strsm_("L", "L", "N", "U", &mi, &ni, &alpha, A, &lda, B, &ldb);
        CHECK(rc == 0);
        CHECK_WITHIN(0.0f, 42.0f, B[0], "strsm_ n=0 quick return must not touch B");
        printf("[x] strsm_ n=0 quick return\n");
    }

    /* side=R's zero-skip checks (a[...] != 0.f) only ever see a single
       array element per side/uplo/transa combination in the 2x2 matrix
       above (n=2 leaves just one off-diagonal slot per triangle, so
       one fixed value can't show both the "skip" and "take" outcome
       for that one element), a 3x3 matrix with a genuine mix of zero
       and nonzero off-diagonal entries covers both, for uplo=U AND
       uplo=L (each uplo reaches a *different* one of these checks). */
    {
        const float A3_upper[9] = {2, 0, 0, 0, 4, 0, 3, 0, 5}; /* (0,1)=0, (0,2)=3, (1,2)=0 */
        const float A3_lower[9] = {2, 0, 3, 0, 4, 0, 0, 0, 5}; /* (1,0)=0, (2,0)=3, (2,1)=0 */
        const float B3[6]       = {1, 4, -2, -5, 3, 6};        /* 2x3 */
        for (int ui = 0; ui < 2; ui++)
        {
            for (int ti = 0; ti < 2; ti++)
            {
                const char* uplo   = (ui == 0) ? "U" : "L";
                const char* transa = (ti == 0) ? "N" : "T";
                float       A[9];
                memcpy(A, (ui == 0) ? A3_upper : A3_lower, sizeof(A3_upper));
                float Borig[6];
                memcpy(Borig, B3, sizeof(B3));
                float B[6];
                memcpy(B, B3, sizeof(B3));

                int       mi = 2, ni = 3, lda = 3, ldb = 2;
                float     alpha = 2.0f;
                const int rc = strsm_("R", uplo, transa, "N", &mi, &ni, &alpha, A, &lda, B, &ldb);
                CHECK(rc == 0);

                float result[6];
                matmul("N", transa, 2, 3, 3, 1.0f, B, A, 0.0f, result);
                for (int k = 0; k < 6; k++)
                {
                    CHECK_WITHIN(1.0e-03f, alpha * Borig[k], result[k],
                                 "strsm_ side=R zero/nonzero mix residual check failed");
                }
            }
        }
        printf("[x] strsm_ side=R zero-entry skip branch (uplo=U/L, transa=N/T)\n");
    }

    /* info/error codes: one invalid parameter at a time (xerbla-style),
       matching reference BLAS's parameter-checking convention. */
    {
        float A[4] = {1, 0, 0, 1};
        float B[4] = {1, 2, 3, 4};
        int   mi = 2, ni = 2, lda = 2, ldb = 2, mneg = -1, nneg = -1, ldsmall = 1;
        float alpha = 1.0f;
        CHECK(strsm_("X", "L", "N", "N", &mi, &ni, &alpha, A, &lda, B, &ldb) == 1);
        CHECK(strsm_("L", "X", "N", "N", &mi, &ni, &alpha, A, &lda, B, &ldb) == 2);
        CHECK(strsm_("L", "L", "X", "N", &mi, &ni, &alpha, A, &lda, B, &ldb) == 3);
        CHECK(strsm_("L", "L", "N", "X", &mi, &ni, &alpha, A, &lda, B, &ldb) == 4);
        CHECK(strsm_("L", "L", "N", "N", &mneg, &ni, &alpha, A, &lda, B, &ldb) == 5);
        CHECK(strsm_("L", "L", "N", "N", &mi, &nneg, &alpha, A, &lda, B, &ldb) == 6);
        CHECK(strsm_("L", "L", "N", "N", &mi, &ni, &alpha, A, &ldsmall, B, &ldb) == 9);
        CHECK(strsm_("L", "L", "N", "N", &mi, &ni, &alpha, A, &lda, B, &ldsmall) == 11);
        printf("[x] strsm_ info/error codes for invalid parameters\n");
    }
}

/* sgemm_ IS what matmul() calls, so it can't serve as an oracle here
 * (unlike strsm_ above), these use A = identity (2x2) so the expected
 * C is trivially alpha*op(B) + beta*C by inspection, letting the
 * assertions stand on their own without an external reference. */
static void check_sgemm(const char* ta, const char* tb, float alpha, float beta, int k,
                        const float Cexp[4], const char* msg)
{
    const float A2[4] = {1, 0, 0, 1}; /* identity */
    const float B2[4] = {0, 2, 3, 0}; /* has both zero and nonzero entries */
    float       C[4]  = {5, 7, 6, 8};
    int         mi = 2, ni = 2, ki = k, lda = 2, ldb = 2, ldc = 2;
    float       al = alpha, be = beta;
    const int   rc =
        sgemm_(ta, tb, &mi, &ni, &ki, &al, (float*)A2, &lda, (float*)B2, &ldb, &be, C, &ldc);
    CHECK(rc == 0 && "sgemm_ unexpected error code");
    for (int i = 0; i < 4; i++) { CHECK_WITHIN(1.0e-05f, Cexp[i], C[i], msg); }
}

static void scenario_sgemm(void)
{
    printf("=== sgemm_ branch coverage ===\n");

    /* NN has a 3-way beta split (0 / other / ==1 untouched), TN/TT only
       have a 2-way split (0 / else), exercise every one. */
    check_sgemm("N", "N", 1.0f, 0.0f, 2, (const float[4]){0, 2, 3, 0}, "sgemm_ NN beta=0");
    check_sgemm("N", "N", 1.0f, 1.0f, 2, (const float[4]){5, 9, 9, 8}, "sgemm_ NN beta=1");
    check_sgemm("N", "N", 1.0f, 3.0f, 2, (const float[4]){15, 23, 21, 24}, "sgemm_ NN beta=other");
    check_sgemm("N", "T", 1.0f, 0.0f, 2, (const float[4]){0, 3, 2, 0}, "sgemm_ NT beta=0");
    check_sgemm("N", "T", 1.0f, 1.0f, 2, (const float[4]){5, 10, 8, 8}, "sgemm_ NT beta=1");
    check_sgemm("N", "T", 1.0f, 3.0f, 2, (const float[4]){15, 24, 20, 24}, "sgemm_ NT beta=other");
    check_sgemm("T", "N", 1.0f, 0.0f, 2, (const float[4]){0, 2, 3, 0}, "sgemm_ TN beta=0");
    check_sgemm("T", "N", 1.0f, 3.0f, 2, (const float[4]){15, 23, 21, 24}, "sgemm_ TN beta=other");
    check_sgemm("T", "T", 1.0f, 0.0f, 2, (const float[4]){0, 3, 2, 0}, "sgemm_ TT beta=0");
    check_sgemm("T", "T", 1.0f, 3.0f, 2, (const float[4]){15, 24, 20, 24}, "sgemm_ TT beta=other");
    /* "C" (conjugate transpose) is accepted as an alternative to "T",
       equivalent for these real-valued matrices, but a distinct info-
       check branch (only ever reached via "T" above otherwise). */
    check_sgemm("C", "N", 1.0f, 0.0f, 2, (const float[4]){0, 2, 3, 0}, "sgemm_ transa=C");
    check_sgemm("N", "C", 1.0f, 0.0f, 2, (const float[4]){0, 3, 2, 0}, "sgemm_ transb=C");
    printf("[x] sgemm_ NN/NT/TN/TT beta branches\n");

    /* alpha == 0 special case (checked before the transpose branching). */
    check_sgemm("N", "N", 0.0f, 0.0f, 2, (const float[4]){0, 0, 0, 0}, "sgemm_ alpha=0 beta=0");
    check_sgemm("N", "N", 0.0f, 3.0f, 2, (const float[4]){15, 21, 18, 24},
                "sgemm_ alpha=0 beta=other");
    printf("[x] sgemm_ alpha=0 branch\n");

    /* k == 0: the inner accumulation loop never runs, so C reduces to
       the same beta-only scaling for every transpose combination. */
    {
        const char* tas[2] = {"N", "T"};
        const char* tbs[2] = {"N", "T"};
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                check_sgemm(tas[i], tbs[j], 1.0f, 0.0f, 0, (const float[4]){0, 0, 0, 0},
                            "sgemm_ k=0 beta=0");
                check_sgemm(tas[i], tbs[j], 1.0f, 1.0f, 0, (const float[4]){5, 7, 6, 8},
                            "sgemm_ k=0 beta=1");
                check_sgemm(tas[i], tbs[j], 1.0f, 3.0f, 0, (const float[4]){15, 21, 18, 24},
                            "sgemm_ k=0 beta=other");
            }
        }
    }
    printf("[x] sgemm_ k=0 quick path for all transpose combinations\n");

    /* Quick return via m==0 / n==0 (as opposed to the alpha==0/k==0
       sub-condition already exercised above): must be a no-op. */
    {
        float     A[1] = {1.0f}, B[1] = {1.0f}, C[1] = {42.0f};
        int       mi = 0, ni = 1, ki = 1, lda = 1, ldb = 1, ldc = 1;
        float     alpha = 1.0f, beta = 1.0f;
        const int rc = sgemm_("N", "N", &mi, &ni, &ki, &alpha, A, &lda, B, &ldb, &beta, C, &ldc);
        CHECK(rc == 0);
        CHECK_WITHIN(0.0f, 42.0f, C[0], "sgemm_ m=0 quick return must not touch C");
        printf("[x] sgemm_ m=0/n=0 quick return\n");
    }
    /* Same quick return, reached via n==0 (with m!=0) instead of m==0. */
    {
        float     A[1] = {1.0f}, B[1] = {1.0f}, C[1] = {42.0f};
        int       mi = 1, ni = 0, ki = 1, lda = 1, ldb = 1, ldc = 1;
        float     alpha = 1.0f, beta = 1.0f;
        const int rc = sgemm_("N", "N", &mi, &ni, &ki, &alpha, A, &lda, B, &ldb, &beta, C, &ldc);
        CHECK(rc == 0);
        CHECK_WITHIN(0.0f, 42.0f, C[0], "sgemm_ n=0 quick return must not touch C");
        printf("[x] sgemm_ n=0 quick return\n");
    }

    /* info/error codes: one invalid parameter at a time. */
    {
        float A[4] = {1, 0, 0, 1}, B[4] = {1, 0, 0, 1}, C[4] = {0, 0, 0, 0};
        int   mi = 2, ni = 2, ki = 2, lda = 2, ldb = 2, ldc = 2;
        int   mneg = -1, nneg = -1, kneg = -1, ldsmall = 1;
        float alpha = 1.0f, beta = 0.0f;
        CHECK(sgemm_("X", "N", &mi, &ni, &ki, &alpha, A, &lda, B, &ldb, &beta, C, &ldc) == 1);
        CHECK(sgemm_("N", "X", &mi, &ni, &ki, &alpha, A, &lda, B, &ldb, &beta, C, &ldc) == 2);
        CHECK(sgemm_("N", "N", &mneg, &ni, &ki, &alpha, A, &lda, B, &ldb, &beta, C, &ldc) == 3);
        CHECK(sgemm_("N", "N", &mi, &nneg, &ki, &alpha, A, &lda, B, &ldb, &beta, C, &ldc) == 4);
        CHECK(sgemm_("N", "N", &mi, &ni, &kneg, &alpha, A, &lda, B, &ldb, &beta, C, &ldc) == 5);
        CHECK(sgemm_("N", "N", &mi, &ni, &ki, &alpha, A, &ldsmall, B, &ldb, &beta, C, &ldc) == 8);
        CHECK(sgemm_("N", "N", &mi, &ni, &ki, &alpha, A, &lda, B, &ldsmall, &beta, C, &ldc) == 10);
        CHECK(sgemm_("N", "N", &mi, &ni, &ki, &alpha, A, &lda, B, &ldb, &beta, C, &ldsmall) == 13);
        printf("[x] sgemm_ info/error codes for invalid parameters\n");
    }
}

/* ssyrk_ only touches (reads/writes) the triangle named by uplo, each
 * check verifies the referenced entries against the expected value AND
 * that the other (unreferenced) entry is left exactly as it started. */
static void check_ssyrk(const char* uplo, const char* trans, float alpha, float beta,
                        float exp_diag0, float exp_diag1, float exp_offref, int upper,
                        const char* msg)
{
    const float A2[4]        = {1, 0, 0, 1}; /* identity: A*A' == A'*A == I */
    float       C[4]         = {5, 7, 6, 8};
    const float untouched_lo = 7.0f; /* C[1] = (1,0), original */
    const float untouched_up = 6.0f; /* C[2] = (0,1), original */
    int         ni = 2, ki = 2, lda = 2, ldc = 2;
    float       al = alpha, be = beta;
    const int   rc = ssyrk_(uplo, trans, &ni, &ki, &al, (float*)A2, &lda, &be, C, &ldc);
    CHECK(rc == 0 && "ssyrk_ unexpected error code");
    CHECK_WITHIN(1.0e-05f, exp_diag0, C[0], msg);
    CHECK_WITHIN(1.0e-05f, exp_diag1, C[3], msg);
    if (upper)
    {
        CHECK_WITHIN(1.0e-05f, exp_offref, C[2], msg);
        CHECK_WITHIN(1.0e-05f, untouched_lo, C[1], "ssyrk_ touched the unreferenced triangle");
    }
    else
    {
        CHECK_WITHIN(1.0e-05f, exp_offref, C[1], msg);
        CHECK_WITHIN(1.0e-05f, untouched_up, C[2], "ssyrk_ touched the unreferenced triangle");
    }
}

static void scenario_ssyrk(void)
{
    printf("=== ssyrk_ branch coverage ===\n");

    /* uplo x trans, beta = 0 / other, trans=N and trans=T give the
       same numbers here (A*A' == A'*A == I for A = identity) but are
       different source lines, so both need to run. */
    check_ssyrk("U", "N", 1.0f, 0.0f, 1, 1, 0, 1, "ssyrk_ U/N beta=0");
    check_ssyrk("U", "N", 1.0f, 3.0f, 16, 25, 18, 1, "ssyrk_ U/N beta=other");
    check_ssyrk("U", "T", 1.0f, 0.0f, 1, 1, 0, 1, "ssyrk_ U/T beta=0");
    check_ssyrk("U", "T", 1.0f, 3.0f, 16, 25, 18, 1, "ssyrk_ U/T beta=other");
    check_ssyrk("L", "N", 1.0f, 0.0f, 1, 1, 0, 0, "ssyrk_ L/N beta=0");
    check_ssyrk("L", "N", 1.0f, 3.0f, 16, 25, 21, 0, "ssyrk_ L/N beta=other");
    check_ssyrk("L", "T", 1.0f, 0.0f, 1, 1, 0, 0, "ssyrk_ L/T beta=0");
    check_ssyrk("L", "T", 1.0f, 3.0f, 16, 25, 21, 0, "ssyrk_ L/T beta=other");
    /* beta == 1: the "untouched" skip of the beta-scaling loop. */
    check_ssyrk("U", "N", 1.0f, 1.0f, 6, 9, 6, 1, "ssyrk_ U/N beta=1");
    check_ssyrk("L", "N", 1.0f, 1.0f, 6, 9, 7, 0, "ssyrk_ L/N beta=1");
    /* "C" (conjugate transpose) is accepted as an alternative to "T". */
    check_ssyrk("U", "C", 1.0f, 0.0f, 1, 1, 0, 1, "ssyrk_ trans=C");
    printf("[x] ssyrk_ uplo/trans/beta branches (referenced triangle only)\n");

    /* alpha == 0 special case, uplo x beta. */
    check_ssyrk("U", "N", 0.0f, 0.0f, 0, 0, 0, 1, "ssyrk_ alpha=0 U beta=0");
    check_ssyrk("U", "N", 0.0f, 3.0f, 15, 24, 18, 1, "ssyrk_ alpha=0 U beta=other");
    check_ssyrk("L", "N", 0.0f, 0.0f, 0, 0, 0, 0, "ssyrk_ alpha=0 L beta=0");
    check_ssyrk("L", "N", 0.0f, 3.0f, 15, 24, 21, 0, "ssyrk_ alpha=0 L beta=other");
    printf("[x] ssyrk_ alpha=0 branch\n");

    /* Quick return: n==0, or (alpha==0 || k==0) with beta==1, a no-op. */
    {
        float     A[1] = {1.0f};
        float     C[1] = {42.0f};
        int       ni = 0, ki = 1, lda = 1, ldc = 1;
        float     alpha = 1.0f, beta = 1.0f;
        const int rc = ssyrk_("U", "N", &ni, &ki, &alpha, A, &lda, &beta, C, &ldc);
        CHECK(rc == 0);
        CHECK_WITHIN(0.0f, 42.0f, C[0], "ssyrk_ n=0 quick return must not touch C");
        printf("[x] ssyrk_ n=0 quick return\n");
    }
    /* Same quick return, reached via k==0 && beta==1 instead of n==0. */
    {
        float     A[1] = {1.0f};
        float     C[1] = {42.0f};
        int       ni = 1, ki = 0, lda = 1, ldc = 1;
        float     alpha = 1.0f, beta = 1.0f;
        const int rc = ssyrk_("U", "N", &ni, &ki, &alpha, A, &lda, &beta, C, &ldc);
        CHECK(rc == 0);
        CHECK_WITHIN(0.0f, 42.0f, C[0], "ssyrk_ k=0/beta=1 quick return must not touch C");
        printf("[x] ssyrk_ k=0/beta=1 quick return\n");
    }

    /* info/error codes: one invalid parameter at a time. */
    {
        float A[4] = {1, 0, 0, 1}, C[4] = {0, 0, 0, 0};
        int   ni = 2, ki = 2, lda = 2, ldc = 2, nneg = -1, kneg = -1, ldsmall = 1;
        float alpha = 1.0f, beta = 0.0f;
        CHECK(ssyrk_("X", "N", &ni, &ki, &alpha, A, &lda, &beta, C, &ldc) == 1);
        CHECK(ssyrk_("U", "X", &ni, &ki, &alpha, A, &lda, &beta, C, &ldc) == 2);
        CHECK(ssyrk_("U", "N", &nneg, &ki, &alpha, A, &lda, &beta, C, &ldc) == 3);
        CHECK(ssyrk_("U", "N", &ni, &kneg, &alpha, A, &lda, &beta, C, &ldc) == 4);
        CHECK(ssyrk_("U", "N", &ni, &ki, &alpha, A, &ldsmall, &beta, C, &ldc) == 7);
        CHECK(ssyrk_("U", "N", &ni, &ki, &alpha, A, &lda, &beta, C, &ldsmall) == 10);
        printf("[x] ssyrk_ info/error codes for invalid parameters\n");
    }
}

static void check_ssymm(const char* side, const char* uplo, float alpha, float beta,
                        const float Cexp[4], const char* msg)
{
    const float Asym[4] = {2, 1, 1, 3}; /* symmetric: same value seen from either triangle */
    const float B2[4]   = {1, 0, 0, 2};
    float       C[4]    = {5, 7, 6, 8};
    int         mi = 2, ni = 2, lda = 2, ldb = 2, ldc = 2;
    float       al = alpha, be = beta;
    const int   rc =
        ssymm_(side, uplo, &mi, &ni, &al, (float*)Asym, &lda, (float*)B2, &ldb, &be, C, &ldc);
    CHECK(rc == 0 && "ssymm_ unexpected error code");
    for (int i = 0; i < 4; i++) { CHECK_WITHIN(1.0e-05f, Cexp[i], C[i], msg); }
}

static void scenario_ssymm(void)
{
    printf("=== ssymm_ branch coverage ===\n");

    /* side x uplo, beta = 0 / other, uplo U and L give the same
       numbers (A is fully symmetric) but are different source lines. */
    check_ssymm("L", "U", 1.0f, 0.0f, (const float[4]){2, 1, 2, 6}, "ssymm_ L/U beta=0");
    check_ssymm("L", "U", 1.0f, 3.0f, (const float[4]){17, 22, 20, 30}, "ssymm_ L/U beta=other");
    check_ssymm("L", "L", 1.0f, 0.0f, (const float[4]){2, 1, 2, 6}, "ssymm_ L/L beta=0");
    check_ssymm("L", "L", 1.0f, 3.0f, (const float[4]){17, 22, 20, 30}, "ssymm_ L/L beta=other");
    check_ssymm("R", "U", 1.0f, 0.0f, (const float[4]){2, 2, 1, 6}, "ssymm_ R/U beta=0");
    check_ssymm("R", "U", 1.0f, 3.0f, (const float[4]){17, 23, 19, 30}, "ssymm_ R/U beta=other");
    check_ssymm("R", "L", 1.0f, 0.0f, (const float[4]){2, 2, 1, 6}, "ssymm_ R/L beta=0");
    check_ssymm("R", "L", 1.0f, 3.0f, (const float[4]){17, 23, 19, 30}, "ssymm_ R/L beta=other");
    printf("[x] ssymm_ side/uplo/beta branches\n");

    /* side='R' has an "if (a != 0) skip" optimization not present for
       side='L', the symmetric A above has no zero off-diagonals, so it
       never takes the skip path, exercise it explicitly with a 3x3 A
       that does have zero entries. */
    {
        const float A3[9] = {2, 0, 1, 0, 3, 0, 1, 0, 4}; /* symmetric, zeros off-diag */
        const float B3[6] = {1, 4, 2, 5, 3, 6};          /* 2x3 */
        float       C3[6] = {1, 1, 1, 1, 1, 1};
        int         mi = 2, ni = 3, lda = 3, ldb = 2, ldc = 2;
        float       alpha = 2.0f, beta = 1.0f;
        const int   rc =
            ssymm_("R", "U", &mi, &ni, &alpha, (float*)A3, &lda, (float*)B3, &ldb, &beta, C3, &ldc);
        CHECK(rc == 0);
        const float Cexp[6] = {11, 29, 13, 31, 27, 57};
        for (int i = 0; i < 6; i++)
        {
            CHECK_WITHIN(1.0e-04f, Cexp[i], C3[i], "ssymm_ side=R zero-skip branch");
        }
        printf("[x] ssymm_ side=R zero-entry skip branch\n");
    }

    /* alpha == 0 special case. */
    check_ssymm("L", "U", 0.0f, 0.0f, (const float[4]){0, 0, 0, 0}, "ssymm_ alpha=0 beta=0");
    check_ssymm("L", "U", 0.0f, 3.0f, (const float[4]){15, 21, 18, 24},
                "ssymm_ alpha=0 beta=other");
    printf("[x] ssymm_ alpha=0 branch\n");

    /* Quick return: m==0 or n==0 or (alpha==0 && beta==1), a no-op. */
    {
        float     A[1] = {1.0f};
        float     B[1] = {1.0f};
        float     C[1] = {42.0f};
        int       mi = 0, ni = 1, lda = 1, ldb = 1, ldc = 1;
        float     alpha = 1.0f, beta = 1.0f;
        const int rc = ssymm_("L", "U", &mi, &ni, &alpha, A, &lda, B, &ldb, &beta, C, &ldc);
        CHECK(rc == 0);
        CHECK_WITHIN(0.0f, 42.0f, C[0], "ssymm_ m=0 quick return must not touch C");
        printf("[x] ssymm_ m=0/n=0 quick return\n");
    }
    /* Same quick return, reached via n==0 (with m!=0) instead of m==0. */
    {
        float     A[1] = {1.0f};
        float     B[1] = {1.0f};
        float     C[1] = {42.0f};
        int       mi = 1, ni = 0, lda = 1, ldb = 1, ldc = 1;
        float     alpha = 1.0f, beta = 1.0f;
        const int rc = ssymm_("L", "U", &mi, &ni, &alpha, A, &lda, B, &ldb, &beta, C, &ldc);
        CHECK(rc == 0);
        CHECK_WITHIN(0.0f, 42.0f, C[0], "ssymm_ n=0 quick return must not touch C");
        printf("[x] ssymm_ n=0 quick return\n");
    }
    /* Same quick return, reached via alpha==0 && beta==1 instead of m==0. */
    {
        float     A[4] = {2, 1, 1, 3}, B[4] = {1, 0, 0, 2}, C[4] = {42, 42, 42, 42};
        int       mi = 2, ni = 2, lda = 2, ldb = 2, ldc = 2;
        float     alpha = 0.0f, beta = 1.0f;
        const int rc = ssymm_("L", "U", &mi, &ni, &alpha, A, &lda, B, &ldb, &beta, C, &ldc);
        CHECK(rc == 0);
        for (int i = 0; i < 4; i++)
        {
            CHECK_WITHIN(0.0f, 42.0f, C[i], "ssymm_ alpha=0/beta=1 quick return must not touch C");
        }
        printf("[x] ssymm_ alpha=0/beta=1 quick return\n");
    }

    /* info/error codes: one invalid parameter at a time. */
    {
        float A[4] = {2, 1, 1, 3}, B[4] = {1, 0, 0, 1}, C[4] = {0, 0, 0, 0};
        int   mi = 2, ni = 2, lda = 2, ldb = 2, ldc = 2, mneg = -1, nneg = -1, ldsmall = 1;
        float alpha = 1.0f, beta = 0.0f;
        CHECK(ssymm_("X", "U", &mi, &ni, &alpha, A, &lda, B, &ldb, &beta, C, &ldc) == 1);
        CHECK(ssymm_("L", "X", &mi, &ni, &alpha, A, &lda, B, &ldb, &beta, C, &ldc) == 2);
        CHECK(ssymm_("L", "U", &mneg, &ni, &alpha, A, &lda, B, &ldb, &beta, C, &ldc) == 3);
        CHECK(ssymm_("L", "U", &mi, &nneg, &alpha, A, &lda, B, &ldb, &beta, C, &ldc) == 4);
        CHECK(ssymm_("L", "U", &mi, &ni, &alpha, A, &ldsmall, B, &ldb, &beta, C, &ldc) == 7);
        CHECK(ssymm_("L", "U", &mi, &ni, &alpha, A, &lda, B, &ldsmall, &beta, C, &ldc) == 9);
        CHECK(ssymm_("L", "U", &mi, &ni, &alpha, A, &lda, B, &ldb, &beta, C, &ldsmall) == 12);
        printf("[x] ssymm_ info/error codes for invalid parameters\n");
    }
}

/* strmm_'s defining property is a plain multiply (B := alpha*op(A)*B or
 * alpha*B*op(A)), so, unlike sgemm_, it CAN be cross-checked against
 * matmul(): they reach the result through different code (strmm_'s own
 * hand-rolled triangular-aware loops vs. sgemm_'s general one), so this
 * isn't circular the way using matmul() to check sgemm_ itself would be. */
static void scenario_strmm(void)
{
    printf("=== strmm_ (triangular multiply) branch coverage ===\n");

    const int m = 3, n = 2;
    /* idx1=(1,0) and idx6=(0,2) of base_a3, idx1=(1,0) of base_a2, and
       base_b[0] are all 0, see scenario_strsm() for why. */
    const float       base_a3[9] = {4, 0, 2, 1, 5, 1, 0, 1, 6};
    const float       base_a2[4] = {4, 0, 1, 3};
    const float       base_b[6]  = {0, -2, 3, -4, 5, -1};
    const char* const sides[2]   = {"L", "R"};
    const char* const uplos[2]   = {"U", "L"};
    const char* const transas[3] = {"N", "T", "C"}; /* T and C are equivalent for real matrices */
    const char* const diags[2]   = {"N", "U"};
    const float       alphas[2]  = {1.0f, 2.0f};

    for (int si = 0; si < 2; si++)
    {
        for (int ui = 0; ui < 2; ui++)
        {
            for (int ti = 0; ti < 3; ti++)
            {
                for (int di = 0; di < 2; di++)
                {
                    for (int ai = 0; ai < 2; ai++)
                    {
                        const char* side   = sides[si];
                        const char* uplo   = uplos[ui];
                        const char* transa = transas[ti];
                        const char* diag   = diags[di];
                        const int   nrowa  = (side[0] == 'L') ? m : n;

                        float A[9];
                        memcpy(A, (nrowa == 3) ? base_a3 : base_a2,
                               sizeof(float) * (size_t)(nrowa * nrowa));
                        for (int c = 0; c < nrowa; c++)
                        {
                            for (int r = 0; r < nrowa; r++)
                            {
                                if ((uplo[0] == 'U' && r > c) || (uplo[0] == 'L' && r < c))
                                {
                                    A[r + c * nrowa] = 0.0f;
                                }
                            }
                        }
                        if (diag[0] == 'U')
                        {
                            for (int k = 0; k < nrowa; k++) { A[k + k * nrowa] = 1.0f; }
                        }

                        float Borig[6];
                        memcpy(Borig, base_b, sizeof(Borig));
                        float B[6];
                        memcpy(B, base_b, sizeof(B));

                        int   mi = m, ni = n, lda = nrowa, ldb = m;
                        float alpha = alphas[ai];
                        strmm_(side, uplo, transa, diag, &mi, &ni, &alpha, A, &lda, B, &ldb);

                        const char* transa_for_matmul = (transa[0] == 'C') ? "T" : transa;
                        float       expected[6];
                        if (side[0] == 'L')
                        {
                            matmul(transa_for_matmul, "N", m, n, m, alpha, A, Borig, 0.0f,
                                   expected);
                        }
                        else
                        {
                            matmul("N", transa_for_matmul, m, n, n, alpha, Borig, A, 0.0f,
                                   expected);
                        }
                        for (int k = 0; k < m * n; k++)
                        {
                            CHECK_WITHIN(1.0e-04f, expected[k], B[k],
                                         "strmm_ vs. matmul() cross-check failed");
                        }
                    }
                }
            }
        }
    }
    printf("[x] strmm_ all side/uplo/transa/diag/alpha combinations (matmul cross-check)\n");

    /* alpha == 0: B must be zeroed. */
    {
        float A[9] = {1, 0.5f, 0.3f, 0, 1, 0.2f, 0, 0, 1};
        float B[6] = {1, 2, 3, 4, 5, 6};
        int   mi = 3, ni = 2, lda = 3, ldb = 3;
        float alpha = 0.0f;
        strmm_("L", "L", "N", "U", &mi, &ni, &alpha, A, &lda, B, &ldb);
        for (int k = 0; k < 6; k++)
        {
            CHECK_WITHIN(0.0f, 0.0f, B[k], "strmm_ alpha=0 must zero B");
        }
        printf("[x] strmm_ alpha=0 zeroes B\n");
    }

    /* Quick return: m==0 or n==0 must be a no-op (B untouched). */
    {
        float A[1] = {1.0f};
        float B[1] = {42.0f};
        int   mi = 0, ni = 1, lda = 1, ldb = 1;
        float alpha = 1.0f;
        strmm_("L", "L", "N", "U", &mi, &ni, &alpha, A, &lda, B, &ldb);
        CHECK_WITHIN(0.0f, 42.0f, B[0], "strmm_ m=0 quick return must not touch B");
        printf("[x] strmm_ m=0/n=0 quick return\n");
    }
    /* Same quick return, reached via n==0 instead of m==0. */
    {
        float A[1] = {1.0f};
        float B[1] = {42.0f};
        int   mi = 1, ni = 0, lda = 1, ldb = 1;
        float alpha = 1.0f;
        strmm_("L", "L", "N", "U", &mi, &ni, &alpha, A, &lda, B, &ldb);
        CHECK_WITHIN(0.0f, 42.0f, B[0], "strmm_ n=0 quick return must not touch B");
        printf("[x] strmm_ n=0 quick return\n");
    }

    /* side=R's zero-skip checks (a[...] != 0.f), see the analogous
       comment in scenario_strsm() for why a 3x3 mixed zero/nonzero upper
       matrix is needed instead of the 2x2 one above, for uplo=U AND
       uplo=L (each uplo reaches a *different* one of these checks). */
    {
        const float A3_upper[9] = {2, 0, 0, 0, 4, 0, 3, 0, 5}; /* (0,1)=0, (0,2)=3, (1,2)=0 */
        const float A3_lower[9] = {2, 0, 3, 0, 4, 0, 0, 0, 5}; /* (1,0)=0, (2,0)=3, (2,1)=0 */
        const float B3[6]       = {1, 4, -2, -5, 3, 6};        /* 2x3 */
        for (int ui = 0; ui < 2; ui++)
        {
            for (int ti = 0; ti < 2; ti++)
            {
                const char* uplo   = (ui == 0) ? "U" : "L";
                const char* transa = (ti == 0) ? "N" : "T";
                float       A[9];
                memcpy(A, (ui == 0) ? A3_upper : A3_lower, sizeof(A3_upper));
                float Borig[6];
                memcpy(Borig, B3, sizeof(B3));
                float B[6];
                memcpy(B, B3, sizeof(B3));

                int   mi = 2, ni = 3, lda = 3, ldb = 2;
                float alpha = 2.0f;
                strmm_("R", uplo, transa, "N", &mi, &ni, &alpha, A, &lda, B, &ldb);

                float expected[6];
                matmul("N", transa, 2, 3, 3, alpha, Borig, A, 0.0f, expected);
                for (int k = 0; k < 6; k++)
                {
                    CHECK_WITHIN(1.0e-04f, expected[k], B[k],
                                 "strmm_ side=R zero/nonzero mix cross-check failed");
                }
            }
        }
        printf("[x] strmm_ side=R zero-entry skip branch (uplo=U/L, transa=N/T)\n");
    }

    /* info/error codes. NOTE: unlike strsm_/sgemm_/ssyrk_/ssymm_ (which
       return the specific 1-based "info" parameter index), strmm_
       returns a flat -1 for every invalid-parameter case, unlike the
       other four reference-BLAS routines in this file. Documented here,
       not changed (no functional bug for callers that only check
       "!= 0", and the constraint on this pass is rename-only unless a
       real bug surfaces). */
    {
        float A[4] = {1, 0, 0, 1};
        float B[4] = {1, 2, 3, 4};
        int   mi = 2, ni = 2, lda = 2, ldb = 2, mneg = -1, nneg = -1, ldsmall = 1;
        float alpha = 1.0f;
        CHECK(strmm_("X", "L", "N", "N", &mi, &ni, &alpha, A, &lda, B, &ldb) == -1);
        CHECK(strmm_("L", "X", "N", "N", &mi, &ni, &alpha, A, &lda, B, &ldb) == -1);
        CHECK(strmm_("L", "L", "X", "N", &mi, &ni, &alpha, A, &lda, B, &ldb) == -1);
        CHECK(strmm_("L", "L", "N", "X", &mi, &ni, &alpha, A, &lda, B, &ldb) == -1);
        CHECK(strmm_("L", "L", "N", "N", &mneg, &ni, &alpha, A, &lda, B, &ldb) == -1);
        CHECK(strmm_("L", "L", "N", "N", &mi, &nneg, &alpha, A, &lda, B, &ldb) == -1);
        CHECK(strmm_("L", "L", "N", "N", &mi, &ni, &alpha, A, &ldsmall, B, &ldb) == -1);
        CHECK(strmm_("L", "L", "N", "N", &mi, &ni, &alpha, A, &lda, B, &ldsmall) == -1);
        printf("[x] strmm_ error codes for invalid parameters (always -1)\n");
    }
}

int main(void)
{
    scenario_matmul();
    scenario_cholesky();
    scenario_trisolveright();
    scenario_udu_factorization();
    scenario_matmulsym_rankupdate();
    scenario_udu_rejects_invalid();
    scenario_kalman_udu_update();
    scenario_decorrelate();
    scenario_kalman_udu_robust();
    scenario_kalman_udu_predict();
    scenario_kalman_udu_predict_noise_columns();
    scenario_strsm();
    scenario_sgemm();
    scenario_ssyrk();
    scenario_ssymm();
    scenario_strmm();
    printf("\n%d failures\n", failures);
    return failures == 0 ? 0 : 1;
}
