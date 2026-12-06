#ifndef ULYSSES_LIB_GYRO_FILTER
#define ULYSSES_LIB_GYRO_FILTER

#include <stdbool.h>
#include <stdint.h>

#include "ulysses/status.h"

#define GYRO_FILTER_AXES (3)
#define GYRO_FILTER_MOTORS (2)
#define GYRO_FILTER_HARMONICS (3)

/** @brief Rotational orders available to the RPM notches */
enum gyro_filter_rpm_order {
    GYRO_FILTER_RPM_ORDER_1 = (1U << 0), ///< Motor shaft frequency
    GYRO_FILTER_RPM_ORDER_2 = (1U << 1), ///< Twice the shaft frequency
    GYRO_FILTER_RPM_ORDER_3 = (1U << 2), ///< Three times the shaft frequency
};

/** @brief Settings for the sample stream and the enabled filter stages */
struct gyro_filter_config {
    float sample_rate_hz;      ///< Rate of fresh samples passed to the filter
    float rate_cutoff_hz;      ///< Rate low-pass cutoff, or zero to bypass
    float d_cutoff_hz;         ///< Acceleration low-pass cutoff, or zero to disable the D output
    float static_center_hz;    ///< Static notch center, or zero to bypass
    float static_bandwidth_hz; ///< Static notch bandwidth when enabled
    uint8_t rpm_orders;        ///< Bitwise OR of gyro_filter_rpm_order values, or zero to bypass
    float rpm_bandwidth_hz;    ///< Common bandwidth for the RPM notches
    float rpm_min_center_hz;   ///< Lowest eligible RPM center, in addition to the bandwidth limit
    uint32_t rpm_max_age_us;   ///< Maximum age of an ESC observation, inclusive
    uint16_t rpm_fade_samples; ///< Number of fresh gyro samples over which to blend a stage
};

/** @brief Latest ESC observation for one motor */
struct gyro_filter_rpm {
    bool valid;            ///< True if the observation contains a usable speed reading
    float mechanical_rpm;  ///< Shaft revolutions per minute after pole-count conversion
    uint64_t timestamp_us; ///< Time of the ESC observation in the gyro clock domain
};

/** @brief One fresh, calibrated, body-frame gyro sample */
struct gyro_filter_sample {
    float rate_rad_s[GYRO_FILTER_AXES]; ///< Angular rate about body X, Y, and Z
    uint64_t timestamp_us;              ///< Sample time from a monotonic clock
};

/** @brief Filter result corresponding to one accepted gyro sample */
struct gyro_filter_output {
    float rate_rad_s[GYRO_FILTER_AXES];   ///< Filtered angular rate
    float accel_rad_s2[GYRO_FILTER_AXES]; ///< Smoothed angular acceleration, zero when invalid
    uint64_t timestamp_us;                ///< Timestamp of the input sample
    bool accel_valid;                     ///< True when the D path had two contiguous samples
};

/** @brief One filter instance, allocated by its owner using the internal state header */
typedef struct gyro_filter gyro_filter_t;

/**
 * @brief Configure a filter and clear its sample history
 *
 * Use from the task that owns the instance. Initialize or reset before switching gyro streams.
 *
 * @param[out] filter Caller-owned instance
 * @param config Settings to copy into the instance
 * @retval ULS_STATUS_OK The settings were applied.
 * @retval ULS_STATUS_INVALID_INPUT The settings were rejected and the instance was unchanged.
 */
enum uls_status gyro_filter_init(gyro_filter_t *filter, const struct gyro_filter_config *config);

/**
 * @brief Clear the history of an initialized instance, retaining its configuration
 *
 * The next accepted sample seeds the rate filters. Acceleration is invalid on that sample.
 *
 * @param[in,out] filter Initialized instance
 */
void gyro_filter_reset(gyro_filter_t *filter);

/**
 * @brief Process one fresh gyro sample using the latest observations for both motors
 *
 * Repeated ESC observations retain their original timestamps. Pass an invalid observation for
 * a motor whose telemetry failed. Reports newer than the gyro sample are ineligible for that
 * sample. A gyro gap longer than 1.5 sample periods restarts the filter history.
 *
 * @param[in,out] filter Initialized instance
 * @param sample Calibrated gyro sample in rad/s
 * @param rpm Array of two observations in fixed motor order, required when RPM tracking is enabled
 * @param[out] output Result, unchanged when the sample is rejected
 * @retval ULS_STATUS_OK One output was produced.
 * @retval ULS_STATUS_INVALID_INPUT The sample contained a nonfinite rate.
 * @retval ULS_STATUS_NOT_READY The timestamp was out of order or less than half a period ahead.
 */
enum uls_status gyro_filter_step(gyro_filter_t *filter, const struct gyro_filter_sample *sample,
                                 const struct gyro_filter_rpm rpm[GYRO_FILTER_MOTORS],
                                 struct gyro_filter_output *output);

#endif // ULYSSES_LIB_GYRO_FILTER
