#include "gyro_filter_state.h"

#include <math.h>
#include <stddef.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/math.h"

#define MIN_FILTER_RATIO (0.001f)
#define MAX_NOTCH_CENTER_RATIO (0.48f)

static bool cutoff_valid(float cutoff_hz, float sample_rate_hz)
{
    return cutoff_hz == 0.0f ||
           (cutoff_hz >= MIN_FILTER_RATIO * sample_rate_hz && cutoff_hz < 0.5f * sample_rate_hz);
}

static bool bandwidth_valid(float bandwidth_hz, float sample_rate_hz)
{
    return bandwidth_hz >= MIN_FILTER_RATIO * sample_rate_hz &&
           bandwidth_hz < 0.5f * sample_rate_hz;
}

// A real second-order denominator has both poles inside the unit circle under these conditions.
static bool biquad_stable(const struct gyro_filter_biquad *coeff)
{
    return fabsf(coeff->a2) < 1.0f && 1.0f + coeff->a1 + coeff->a2 > 0.0f &&
           1.0f - coeff->a1 + coeff->a2 > 0.0f;
}

static struct gyro_filter_biquad lowpass_coefficients(float sample_rate_hz, float cutoff_hz)
{
    // Prewarped Butterworth design, following PX4 LowPassFilter2p.
    const float k = tanf(PI * (cutoff_hz / sample_rate_hz));
    const float damping = 1.41421356f * k;
    const float scale = 1.0f / (1.0f + damping + k * k);
    const float b0 = k * k * scale;

    return (struct gyro_filter_biquad){
        .b0 = b0,
        .b1 = 2.0f * b0,
        .b2 = b0,
        .a1 = 2.0f * (k * k - 1.0f) * scale,
        .a2 = (1.0f - damping + k * k) * scale,
    };
}

static struct gyro_filter_biquad notch_bandwidth(float sample_rate_hz, float bandwidth_hz)
{
    const float alpha = tanf(PI * (bandwidth_hz / sample_rate_hz));
    const float scale = 1.0f / (1.0f + alpha);
    return (struct gyro_filter_biquad){
        .b0 = scale,
        .b2 = scale,
        .a2 = (1.0f - alpha) * scale,
    };
}

// A center change modifies only two coefficients when bandwidth and sample rate are fixed.
static void notch_set_center(struct gyro_filter_biquad *coeff, float sample_rate_hz,
                             float center_hz)
{
    coeff->b1 = -2.0f * cosf(2.0f * PI * (center_hz / sample_rate_hz)) * coeff->b0;
    coeff->a1 = coeff->b1;
}

static bool config_valid(const struct gyro_filter_config *config)
{
    const float sample_rate_hz = config->sample_rate_hz;
    const float max_center_hz = sample_rate_hz * MAX_NOTCH_CENTER_RATIO;
    const unsigned supported_orders = (1U << GYRO_FILTER_HARMONICS) - 1U;

    if (!(sample_rate_hz > 0.0f) || !isfinite(sample_rate_hz) ||
        !isfinite(1.0e6f / sample_rate_hz) ||
        !cutoff_valid(config->rate_cutoff_hz, sample_rate_hz) ||
        !cutoff_valid(config->d_cutoff_hz, sample_rate_hz)) {
        return false;
    }

    if (config->static_center_hz != 0.0f &&
        !(bandwidth_valid(config->static_bandwidth_hz, sample_rate_hz) &&
          config->static_center_hz >= config->static_bandwidth_hz &&
          config->static_center_hz <= max_center_hz)) {
        return false;
    }

    if (config->rpm_orders == 0U) {
        return true;
    }

    return (config->rpm_orders & ~supported_orders) == 0U &&
           bandwidth_valid(config->rpm_bandwidth_hz, sample_rate_hz) &&
           config->rpm_bandwidth_hz <= max_center_hz && config->rpm_min_center_hz >= 0.0f &&
           config->rpm_min_center_hz <= max_center_hz && config->rpm_max_age_us > 0U &&
           config->rpm_fade_samples > 0U;
}

enum uls_status gyro_filter_init(gyro_filter_t *filter, const struct gyro_filter_config *config)
{
    ULYSSES_ASSERT(filter != NULL && config != NULL, "Missing gyro filter or settings");

    if (!config_valid(config)) {
        return ULS_STATUS_INVALID_INPUT;
    }

    const float sample_rate_hz = config->sample_rate_hz;
    struct gyro_filter_biquad rate = {0};
    struct gyro_filter_biquad static_notch = {0};
    struct gyro_filter_biquad rpm_base = {0};
    float d_alpha = 0.0f;

    if (config->rate_cutoff_hz > 0.0f) {
        rate = lowpass_coefficients(sample_rate_hz, config->rate_cutoff_hz);
        if (!biquad_stable(&rate)) {
            return ULS_STATUS_INVALID_INPUT;
        }
    }

    if (config->static_center_hz > 0.0f) {
        static_notch = notch_bandwidth(sample_rate_hz, config->static_bandwidth_hz);
        notch_set_center(&static_notch, sample_rate_hz, config->static_center_hz);
        if (!biquad_stable(&static_notch)) {
            return ULS_STATUS_INVALID_INPUT;
        }
    }

    if (config->rpm_orders != 0U) {
        rpm_base = notch_bandwidth(sample_rate_hz, config->rpm_bandwidth_hz);
    }

    if (config->d_cutoff_hz > 0.0f) {
        const float normalized_cutoff = 2.0f * PI * (config->d_cutoff_hz / sample_rate_hz);
        d_alpha = normalized_cutoff / (1.0f + normalized_cutoff);
    }

    filter->config = *config;
    filter->rate = rate;
    filter->static_notch = static_notch;
    filter->rpm_base = rpm_base;
    filter->sample_period_us = 1.0e6f / sample_rate_hz;
    filter->d_alpha = d_alpha;
    gyro_filter_reset(filter);
    return ULS_STATUS_OK;
}

void gyro_filter_reset(gyro_filter_t *filter)
{
    ULYSSES_ASSERT(filter != NULL, "Missing gyro filter");
    filter->history = (struct gyro_filter_history){0};
}

static void notch_seed(struct gyro_filter_notch_state *state, float input)
{
    // A notch has unity DC gain, so constant input and output histories start at the same value.
    *state = (struct gyro_filter_notch_state){
        .input_1 = input,
        .input_2 = input,
        .output_1 = input,
        .output_2 = input,
    };
}

static float notch_apply(const struct gyro_filter_biquad *coeff,
                         struct gyro_filter_notch_state *state, float input)
{
    // Direct Form I keeps input and output history in units of the signal during retuning.
    const float output = coeff->b0 * input + coeff->b1 * state->input_1 +
                         coeff->b2 * state->input_2 - coeff->a1 * state->output_1 -
                         coeff->a2 * state->output_2;
    state->input_2 = state->input_1;
    state->input_1 = input;
    state->output_2 = state->output_1;
    state->output_1 = output;
    return output;
}

static float rate_lowpass_apply(gyro_filter_t *filter, unsigned axis, float input, bool seed)
{
    const struct gyro_filter_biquad *coeff = &filter->rate;
    float *delay_1 = &filter->history.rate_delay_1[axis];
    float *delay_2 = &filter->history.rate_delay_2[axis];

    if (seed) {
        // Direct Form II stores an internal value, whose steady state differs from the input.
        *delay_1 = *delay_2 = input / (1.0f + coeff->a1 + coeff->a2);
        return input;
    }

    const float delay = input - coeff->a1 * *delay_1 - coeff->a2 * *delay_2;
    const float output = coeff->b0 * delay + coeff->b1 * *delay_1 + coeff->b2 * *delay_2;
    *delay_2 = *delay_1;
    *delay_1 = delay;
    return output;
}

static float fresh_shaft_hz(const struct gyro_filter_rpm *rpm, uint64_t sample_us,
                            uint32_t max_age_us)
{
    if (!rpm->valid || !isfinite(rpm->mechanical_rpm) || rpm->mechanical_rpm <= 0.0f ||
        rpm->timestamp_us > sample_us || sample_us - rpm->timestamp_us > max_age_us) {
        return 0.0f;
    }

    return rpm->mechanical_rpm / 60.0f;
}

static void rpm_notch_apply(const gyro_filter_t *filter, struct gyro_filter_rpm_notch *stage,
                            float center_hz, float rate[GYRO_FILTER_AXES])
{
    const struct gyro_filter_config *config = &filter->config;

    if (!stage->fading_out && center_hz != stage->center_hz) {
        // A large retune takes the old notch out of the signal before replacing its history.
        if (center_hz == 0.0f || (stage->blend_samples > 0U &&
                                  fabsf(center_hz - stage->center_hz) > config->rpm_bandwidth_hz)) {
            stage->fading_out = true;
        } else {
            struct gyro_filter_biquad coeff = filter->rpm_base;
            notch_set_center(&coeff, config->sample_rate_hz, center_hz);
            if (biquad_stable(&coeff)) {
                if (stage->center_hz == 0.0f) {
                    for (unsigned axis = 0; axis < GYRO_FILTER_AXES; ++axis) {
                        notch_seed(&stage->axis[axis], rate[axis]);
                    }
                }
                stage->center_hz = center_hz;
                stage->coeff = coeff;
            } else {
                stage->fading_out = true;
            }
        }
    }

    if (stage->center_hz != 0.0f) {
        // Keep the biquad running during the fade so its history matches the current signal.
        const float weight = (float)stage->blend_samples / (float)config->rpm_fade_samples;
        for (unsigned axis = 0; axis < GYRO_FILTER_AXES; ++axis) {
            const float notched = notch_apply(&stage->coeff, &stage->axis[axis], rate[axis]);
            rate[axis] += weight * (notched - rate[axis]);
        }
    }

    if (stage->fading_out) {
        if (stage->blend_samples > 0U) {
            --stage->blend_samples;
        }
        if (stage->blend_samples == 0U) {
            *stage = (struct gyro_filter_rpm_notch){0};
        }
    } else if (stage->center_hz != 0.0f && stage->blend_samples < config->rpm_fade_samples) {
        ++stage->blend_samples;
    }
}

static void rpm_notches_apply(gyro_filter_t *filter, const struct gyro_filter_rpm rpm[],
                              uint64_t sample_us, float rate[])
{
    const struct gyro_filter_config *config = &filter->config;
    const float min_center_hz = fmaxf(config->rpm_min_center_hz, config->rpm_bandwidth_hz);
    const float max_center_hz = MAX_NOTCH_CENTER_RATIO * config->sample_rate_hz;

    for (unsigned motor = 0; motor < GYRO_FILTER_MOTORS; ++motor) {
        const float shaft_hz = fresh_shaft_hz(&rpm[motor], sample_us, config->rpm_max_age_us);
        for (unsigned order = 0; order < GYRO_FILTER_HARMONICS; ++order) {
            if ((config->rpm_orders & (1U << order)) == 0U) {
                continue;
            }

            float center_hz = shaft_hz * (float)(order + 1U);
            if (center_hz < min_center_hz || center_hz > max_center_hz) {
                center_hz = 0.0f;
            }
            rpm_notch_apply(filter, &filter->history.rpm_notch[motor][order], center_hz, rate);
        }
    }
}

enum uls_status gyro_filter_step(gyro_filter_t *filter, const struct gyro_filter_sample *sample,
                                 const struct gyro_filter_rpm rpm[GYRO_FILTER_MOTORS],
                                 struct gyro_filter_output *output)
{
    ULYSSES_ASSERT(filter != NULL && sample != NULL && output != NULL, "Missing gyro filter data");
    ULYSSES_ASSERT(filter->sample_period_us > 0.0f, "Gyro filter must be initialized");
    ULYSSES_ASSERT(rpm != NULL || filter->config.rpm_orders == 0U, "Missing ESC observations");

    for (unsigned axis = 0; axis < GYRO_FILTER_AXES; ++axis) {
        if (!isfinite(sample->rate_rad_s[axis])) {
            return ULS_STATUS_INVALID_INPUT;
        }
    }

    struct gyro_filter_history *history = &filter->history;
    if (history->has_sample) {
        if (sample->timestamp_us <= history->timestamp_us) {
            return ULS_STATUS_NOT_READY;
        }

        const float elapsed_us = (float)(sample->timestamp_us - history->timestamp_us);
        if (elapsed_us < 0.5f * filter->sample_period_us) {
            return ULS_STATUS_NOT_READY;
        }
        if (elapsed_us > 1.5f * filter->sample_period_us) {
            gyro_filter_reset(filter);
        }
    }

    const bool seed = !history->has_sample;
    *output = (struct gyro_filter_output){
        .timestamp_us = sample->timestamp_us,
        .accel_valid = !seed && filter->d_alpha > 0.0f,
    };
    for (unsigned axis = 0; axis < GYRO_FILTER_AXES; ++axis) {
        output->rate_rad_s[axis] = sample->rate_rad_s[axis];
    }

    if (filter->config.rpm_orders != 0U) {
        rpm_notches_apply(filter, rpm, sample->timestamp_us, output->rate_rad_s);
    }

    for (unsigned axis = 0; axis < GYRO_FILTER_AXES; ++axis) {
        float rate = output->rate_rad_s[axis];
        if (filter->config.static_center_hz > 0.0f) {
            struct gyro_filter_notch_state *state = &history->static_notch[axis];
            if (seed) {
                notch_seed(state, rate);
            } else {
                rate = notch_apply(&filter->static_notch, state, rate);
            }
        }
        if (filter->config.rate_cutoff_hz > 0.0f) {
            rate = rate_lowpass_apply(filter, axis, rate, seed);
        }
        output->rate_rad_s[axis] = rate;

        if (output->accel_valid) {
            // Differentiate the cleaned rate before smoothing the result for the controller.
            const float accel =
                (rate - history->previous_rate[axis]) * filter->config.sample_rate_hz;
            history->accel[axis] += filter->d_alpha * (accel - history->accel[axis]);
            output->accel_rad_s2[axis] = history->accel[axis];
        }
        history->previous_rate[axis] = rate;
    }

    history->timestamp_us = sample->timestamp_us;
    history->has_sample = true;
    return ULS_STATUS_OK;
}
