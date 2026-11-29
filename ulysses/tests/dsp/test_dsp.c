#include <arm_math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
        exit(EXIT_FAILURE); \
    } \
} while (0)

enum { MATRIX_SIZE = 15 };

void test_dsp(void) {
    // Exercise row-major float matrices, including odd-size loop tails.
    float input[MATRIX_SIZE][MATRIX_SIZE] = {0};
    float identity[MATRIX_SIZE][MATRIX_SIZE] = {0};
    float output[MATRIX_SIZE][MATRIX_SIZE] = {0};
    for (int row = 0; row < MATRIX_SIZE; ++row) {
        identity[row][row] = 1.0f;
        for (int col = 0; col < MATRIX_SIZE; ++col) {
            input[row][col] = (float)(row * MATRIX_SIZE + col);
        }
    }

    arm_matrix_instance_f32 covariance, unit, result;
    arm_mat_init_f32(&covariance, MATRIX_SIZE, MATRIX_SIZE,
                     &input[0][0]);
    arm_mat_init_f32(&unit, MATRIX_SIZE, MATRIX_SIZE,
                     &identity[0][0]);
    arm_mat_init_f32(&result, MATRIX_SIZE, MATRIX_SIZE,
                     &output[0][0]);
    CHECK(arm_mat_mult_f32(&covariance, &unit, &result) == ARM_MATH_SUCCESS);
    for (int row = 0; row < MATRIX_SIZE; ++row)
        for (int col = 0; col < MATRIX_SIZE; ++col)
            CHECK(output[row][col] == input[row][col]);

    CHECK(arm_mat_trans_f32(&covariance, &result) == ARM_MATH_SUCCESS);
    for (int row = 0; row < MATRIX_SIZE; ++row)
        for (int col = 0; col < MATRIX_SIZE; ++col)
            CHECK(output[row][col] == input[col][row]);

    unit.numRows = MATRIX_SIZE - 1;
    CHECK(arm_mat_mult_f32(&covariance, &unit, &result) == ARM_MATH_SIZE_MISMATCH);

    const float x[] = {1.5f, -2.0f, 0.5f}, y[] = {2.0f, 3.0f, -4.0f};
    float dot;
    arm_dot_prod_f32(x, y, 3, &dot);
    CHECK(dot == -5.0f);
}
