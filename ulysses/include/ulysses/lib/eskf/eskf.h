#ifndef ULYSSES_LIB_ESKF_ESKF
#define ULYSSES_LIB_ESKF_ESKF

#include <stdbool.h>

#include "ulysses/status.h"

#include "ulysses/lib/eskf/generated/eskf_indices.h"
#include "ulysses/lib/eskf/generated/eskf_kernels.h"

#define ESKF_MAX(a, b) (((a) > (b)) ? (a) : (b))
#define ESKF_MAX_SIZE(kind)                                                               \
    ESKF_MAX(ulysses_nominal_propagate_SZ_##kind,                                         \
             ESKF_MAX(ulysses_eskf_prediction_update_SZ_##kind,                           \
                      ESKF_MAX(ulysses_eskf_lidar_update_SZ_##kind,                       \
                               ESKF_MAX(ulysses_eskf_lidar_height_initialize_SZ_##kind,   \
                                        ESKF_MAX(ulysses_eskf_barometer_update_SZ_##kind, \
                                                 ulysses_eskf_gnss_update_SZ_##kind)))))

enum {
    ESKF_WORKSPACE_ARG_SIZE = ESKF_MAX_SIZE(ARG),
    ESKF_WORKSPACE_RES_SIZE = ESKF_MAX_SIZE(RES),
    ESKF_WORKSPACE_IW_SIZE = ESKF_MAX_SIZE(IW),
    ESKF_WORKSPACE_W_SIZE = ESKF_MAX_SIZE(W)
};

enum {
    ESKF_GNSS_DIM = STATE_POS_SIZE + STATE_VEL_SIZE,
    ESKF_COVARIANCE_SIZE = ERROR_STATE_DIM * (ERROR_STATE_DIM + 1) / 2
};

/** @brief Nominal state and packed upper triangle of the error-state covariance. */
typedef struct eskf_state {
    casadi_real x[STATE_DIM];                  ///< Nominal state in generated index order.
    casadi_real p_upper[ESKF_COVARIANCE_SIZE]; ///< Packed column-major covariance.
} eskf_state_t;

/** @brief Per-instance scratch storage for generated kernel calls. */
typedef struct eskf_workspace {
    const casadi_real *arg[ESKF_WORKSPACE_ARG_SIZE];
    casadi_real *res[ESKF_WORKSPACE_RES_SIZE];
    casadi_int iw[ESKF_MAX(1, ESKF_WORKSPACE_IW_SIZE)];
    casadi_real w[ESKF_MAX(1, ESKF_WORKSPACE_W_SIZE)];
    eskf_state_t next_state; ///< Staged state and covariance output.
} eskf_workspace_t;

typedef struct eskf_config {
    casadi_real process_noise_diag[PROCESS_NOISE_DIM];
    casadi_real gravity_world[3];
    casadi_real lidar_offset_body[3];

    casadi_real lidar_range_variance;
    casadi_real baro_altitude_variance;
    casadi_real gnss_covariance_diag[ESKF_GNSS_DIM]; // order: px, py, pz, vx, vy, vz

    casadi_real lidar_nis_threshold;
    casadi_real baro_nis_threshold;
    casadi_real gnss_nis_threshold;
} eskf_config_t;

/** @brief Caller-owned ESKF instance. Calls on one instance must be serialized. */
typedef struct eskf_filter {
    eskf_config_t config;
    eskf_workspace_t workspace;
    eskf_state_t state;
} eskf_filter_t;

/** @brief Gate result for a successful measurement update. */
typedef struct eskf_result {
    bool accepted;   ///< Whether the measurement corrected the estimate.
    casadi_real nis; ///< Normalized innovation squared.
} eskf_result_t;

/**
 * @brief Initialize or reset a filter.
 * @param[out] filter Filter instance to initialize.
 * @param config Configuration to copy.
 * @param initial_state Initial nominal state and covariance. Attitude must be a unit quaternion.
 */
void eskf_init(eskf_filter_t *filter, const eskf_config_t *config,
               const eskf_state_t *initial_state);

/**
 * @brief Propagate the estimate using one IMU sample.
 * @param[in,out] filter Initialized filter instance.
 * @param imu Body-frame angular rate in rad/s followed by specific force in m/s^2.
 * @param dt_s Positive, finite time step in seconds.
 * @retval ULS_STATUS_OK The estimate was propagated.
 * @retval ULS_STATUS_ERROR The prediction kernel failed.
 */
enum uls_status eskf_predict(eskf_filter_t *filter, const casadi_real imu[IMU_DIM],
                             casadi_real dt_s);

/**
 * @brief Apply a gated GNSS position and velocity update.
 * @param[in,out] filter Initialized filter instance.
 * @param position_velocity World-frame position in m followed by velocity in m/s.
 * @param[out] result Gate result, written on success.
 * @retval ULS_STATUS_OK The gate ran. A rejected sample leaves the estimate unchanged.
 * @retval ULS_STATUS_ERROR The measurement kernel failed.
 */
enum uls_status eskf_update_gnss(eskf_filter_t *filter,
                                 const casadi_real position_velocity[ESKF_GNSS_DIM],
                                 eskf_result_t *result);

/**
 * @brief Apply a gated barometric altitude update.
 * @param[in,out] filter Initialized filter instance.
 * @param altitude_m Barometric altitude in meters in the filter's vertical datum.
 * @param[out] result Gate result, written on success.
 * @retval ULS_STATUS_OK The gate ran. A rejected sample leaves the estimate unchanged.
 * @retval ULS_STATUS_ERROR The measurement kernel failed.
 */
enum uls_status eskf_update_baro(eskf_filter_t *filter, casadi_real altitude_m,
                                 eskf_result_t *result);

/**
 * @brief Apply a gated LiDAR range update.
 * @param[in,out] filter Initialized filter instance.
 * @param range_m Measured range along the LiDAR beam in meters.
 * @param[out] result Gate result, written on success.
 * @retval ULS_STATUS_OK The gate ran. A rejected sample leaves the estimate unchanged.
 * @retval ULS_STATUS_ERROR The measurement kernel failed.
 */
enum uls_status eskf_update_lidar(eskf_filter_t *filter, casadi_real range_m,
                                  eskf_result_t *result);

#endif // ULYSSES_LIB_ESKF_ESKF
