#include "unity.h"

#include <arm_math.h>

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_matrix_multiplication(void)
{
    // [1 2 3; 4 5 6] * [7 8; 9 10; 11 12] = [58 64; 139 154].
    float32_t a_data[] = {1, 2, 3, 4, 5, 6};
    float32_t b_data[] = {7, 8, 9, 10, 11, 12};
    float32_t output[4] = {0};
    const float32_t expected[] = {58, 64, 139, 154};
    arm_matrix_instance_f32 a, b, product;

    arm_mat_init_f32(&a, 2, 3, a_data);
    arm_mat_init_f32(&b, 3, 2, b_data);
    arm_mat_init_f32(&product, 2, 2, output);

    TEST_ASSERT_EQUAL_INT(ARM_MATH_SUCCESS, arm_mat_mult_f32(&a, &b, &product));
    TEST_ASSERT_EQUAL_FLOAT_ARRAY(expected, output, 4);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_matrix_multiplication);
    return UNITY_END();
}
