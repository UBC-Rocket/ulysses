#include "unity.h"

#include <math.h>
#include <stddef.h>

#include "gyro_filter_state.h"
#include "ulysses/lib/math.h"

void setUp(void)
{
}

void tearDown(void)
{
}

void test_bypass_and_acceleration_after_gap(void)
{
    gyro_filter_t filter;
    const struct gyro_filter_config config = {.sample_rate_hz = 1000.0f, .d_cutoff_hz = 40.0f};
    struct gyro_filter_sample sample = {.rate_rad_s = {7.0f, -2.0f, 0.0f}};
    struct gyro_filter_output output;

    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, gyro_filter_init(&filter, &config));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, gyro_filter_step(&filter, &sample, NULL, &output));
    TEST_ASSERT_EQUAL_FLOAT(7.0f, output.rate_rad_s[0]);
    TEST_ASSERT_FALSE(output.accel_valid);

    sample.timestamp_us = 1000;
    sample.rate_rad_s[0] = 8.0f;
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, gyro_filter_step(&filter, &sample, NULL, &output));
    TEST_ASSERT_TRUE(output.accel_valid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.8486f, output.accel_rad_s2[0]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, output.accel_rad_s2[1]);
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_NOT_READY, gyro_filter_step(&filter, &sample, NULL, &output));

    sample.timestamp_us = 4000;
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, gyro_filter_step(&filter, &sample, NULL, &output));
    TEST_ASSERT_FALSE(output.accel_valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, output.accel_rad_s2[0]);
}

void test_two_pole_lowpass_impulse(void)
{
    gyro_filter_t filter;
    const struct gyro_filter_config config = {.sample_rate_hz = 1000.0f, .rate_cutoff_hz = 100.0f};
    struct gyro_filter_sample sample = {.rate_rad_s = {0.0f, 4.0f, 0.0f}};
    struct gyro_filter_output output;

    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, gyro_filter_init(&filter, &config));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, gyro_filter_step(&filter, &sample, NULL, &output));

    // One impulse on X. Y stays at its initial rate and must have its own history.
    const float expected[] = {0.0674553f, 0.2120106f, 0.2819336f};
    for (unsigned i = 0; i < sizeof(expected) / sizeof(expected[0]); ++i) {
        sample.timestamp_us += 1000;
        sample.rate_rad_s[0] = (i == 0U) ? 1.0f : 0.0f;
        TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, gyro_filter_step(&filter, &sample, NULL, &output));
        TEST_ASSERT_FLOAT_WITHIN(0.00001f, expected[i], output.rate_rad_s[0]);
        TEST_ASSERT_FLOAT_WITHIN(0.00001f, 4.0f, output.rate_rad_s[1]);
    }
}

void test_notch_chain_with_one_stale_motor(void)
{
    gyro_filter_t filter;
    const struct gyro_filter_config config = {
        .sample_rate_hz = 1000.0f,
        .static_center_hz = 375.0f,
        .static_bandwidth_hz = 20.0f,
        .rpm_orders = GYRO_FILTER_RPM_ORDER_1,
        .rpm_bandwidth_hz = 20.0f,
        .rpm_max_age_us = 10000,
        .rpm_fade_samples = 5,
    };
    struct gyro_filter_sample sample = {0};
    struct gyro_filter_rpm rpm[GYRO_FILTER_MOTORS] = {
        {.valid = true, .mechanical_rpm = 15000.0f},
        {.valid = true, .mechanical_rpm = 7500.0f},
    };
    struct gyro_filter_output output;

    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, gyro_filter_init(&filter, &config));
    for (unsigned i = 0; i < 400U; ++i) {
        sample.timestamp_us = 1000U * i;
        const float phase = (2.0f * PI / 8.0f) * (float)(i % 8U);
        sample.rate_rad_s[0] = sinf(2.0f * phase); // Motor 1 at 250 Hz
        sample.rate_rad_s[1] = sinf(phase);        // Motor 2 at 125 Hz
        sample.rate_rad_s[2] = sinf(3.0f * phase); // Fixed peak at 375 Hz

        if (i < 200U) {
            rpm[0].timestamp_us = sample.timestamp_us;
        }
        rpm[1].timestamp_us = sample.timestamp_us;

        TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, gyro_filter_step(&filter, &sample, rpm, &output));
        if (i >= 176U && i < 200U) {
            TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, output.rate_rad_s[0]);
        }
        if (i >= 376U) {
            TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, output.rate_rad_s[1]);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, output.rate_rad_s[2]);
            if (i % 4U == 1U) {
                TEST_ASSERT_TRUE(output.rate_rad_s[0] > 0.9f);
            }
        }
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_bypass_and_acceleration_after_gap);
    RUN_TEST(test_two_pole_lowpass_impulse);
    RUN_TEST(test_notch_chain_with_one_stale_motor);
    return UNITY_END();
}
