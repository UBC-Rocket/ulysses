#ifndef ULYSSES_LIB_GYRO_FILTER_GYRO_FILTER_STATE_H
#define ULYSSES_LIB_GYRO_FILTER_GYRO_FILTER_STATE_H

#include "ulysses/lib/gyro_filter.h"

// Denominator is normalized to 1 + a1*z^-1 + a2*z^-2.
struct gyro_filter_biquad {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
};

struct gyro_filter_notch_state {
    float input_1;
    float input_2;
    float output_1;
    float output_2;
};

struct gyro_filter_rpm_notch {
    struct gyro_filter_biquad coeff;
    struct gyro_filter_notch_state axis[GYRO_FILTER_AXES];
    float center_hz;
    uint16_t blend_samples;
    bool fading_out;
};

struct gyro_filter_history {
    uint64_t timestamp_us;
    bool has_sample;
    float rate_delay_1[GYRO_FILTER_AXES];
    float rate_delay_2[GYRO_FILTER_AXES];
    float previous_rate[GYRO_FILTER_AXES];
    float accel[GYRO_FILTER_AXES];
    struct gyro_filter_notch_state static_notch[GYRO_FILTER_AXES];
    struct gyro_filter_rpm_notch rpm_notch[GYRO_FILTER_MOTORS][GYRO_FILTER_HARMONICS];
};

struct gyro_filter {
    struct gyro_filter_config config;
    struct gyro_filter_biquad rate;
    struct gyro_filter_biquad static_notch;
    struct gyro_filter_biquad rpm_base;
    float sample_period_us;
    float d_alpha;
    struct gyro_filter_history history;
};

#endif // ULYSSES_LIB_GYRO_FILTER_GYRO_FILTER_STATE_H
