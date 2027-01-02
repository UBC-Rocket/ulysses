#include "ulysses/lib/eskf/eskf.h"

#include <math.h>
#include <stddef.h>

#include "ulysses/lib/assert.h"

// The generated kernels use per-call workspace and have no persistent memory slots.
enum {
    ESKF_KERNEL_MEM = 0
};

// Publish the result after a successful kernel call and commit accepted corrections.
static enum uls_status _finish_update(eskf_filter_t *filter, int kernel_status,
                                     const casadi_real *accepted, const casadi_real *nis,
                                     eskf_result_t *result)
{
    if (kernel_status != 0) {
        return ULS_STATUS_ERROR;
    }

    result->accepted = *accepted != 0.0f;
    result->nis = *nis;
    if (result->accepted) {
        filter->state = filter->workspace.next_state;
    }

    return ULS_STATUS_OK;
}

void eskf_init(eskf_filter_t *filter, const eskf_config_t *config,
               const eskf_state_t *initial_state)
{
    ULYSSES_ASSERT(filter != NULL, "ESKF filter must not be NULL");
    ULYSSES_ASSERT(config != NULL, "ESKF config must not be NULL");
    ULYSSES_ASSERT(initial_state != NULL, "ESKF initial state must not be NULL");

    filter->config = *config;
    filter->state = *initial_state;
}

enum uls_status eskf_predict(eskf_filter_t *filter, const casadi_real imu[IMU_DIM],
                             casadi_real dt_s)
{
    ULYSSES_ASSERT(filter != NULL, "ESKF filter must not be NULL");
    ULYSSES_ASSERT(imu != NULL, "ESKF IMU sample must not be NULL");
    ULYSSES_ASSERT(isfinite(dt_s) && dt_s > 0.0f, "ESKF time step must be positive and finite");

    const eskf_config_t *config = &filter->config;
    const eskf_state_t *state = &filter->state;
    eskf_workspace_t *workspace = &filter->workspace;
    eskf_state_t *next_state = &workspace->next_state;

    int status = ulysses_eskf_prediction_update_unrolled(
        state->x, imu, config->gravity_world, &dt_s, state->p_upper, config->process_noise_diag,
        next_state->x, next_state->p_upper, workspace->arg, workspace->res, workspace->iw,
        workspace->w, ESKF_KERNEL_MEM);

    if (status != 0) {
        return ULS_STATUS_ERROR;
    }

    filter->state = *next_state;
    return ULS_STATUS_OK;
}

enum uls_status eskf_update_gnss(eskf_filter_t *filter,
                                 const casadi_real position_velocity[ESKF_GNSS_DIM],
                                 eskf_result_t *result)
{
    ULYSSES_ASSERT(filter != NULL, "ESKF filter must not be NULL");
    ULYSSES_ASSERT(position_velocity != NULL, "ESKF GNSS sample must not be NULL");
    ULYSSES_ASSERT(result != NULL, "ESKF result must not be NULL");

    const eskf_config_t *config = &filter->config;
    const eskf_state_t *state = &filter->state;

    eskf_workspace_t *workspace = &filter->workspace;
    eskf_state_t *next_state = &workspace->next_state;

    casadi_real accepted;
    casadi_real nis;

    int status = ulysses_eskf_gnss_update_unrolled(
        state->x, state->p_upper, position_velocity, config->gnss_covariance_diag,
        &config->gnss_nis_threshold, next_state->x, next_state->p_upper, &accepted, &nis,
        workspace->arg, workspace->res, workspace->iw, workspace->w, ESKF_KERNEL_MEM);
        
    return _finish_update(filter, status, &accepted, &nis, result);
}

enum uls_status eskf_update_baro(eskf_filter_t *filter, casadi_real altitude_m,
                                 eskf_result_t *result)
{
    ULYSSES_ASSERT(filter != NULL, "ESKF filter must not be NULL");
    ULYSSES_ASSERT(result != NULL, "ESKF result must not be NULL");

    const eskf_config_t *config = &filter->config;
    const eskf_state_t *state = &filter->state;

    eskf_workspace_t *workspace = &filter->workspace;
    eskf_state_t *next_state = &workspace->next_state;

    casadi_real accepted;
    casadi_real nis;

    int status = ulysses_eskf_barometer_update_unrolled(
        state->x, state->p_upper, &altitude_m, &config->baro_altitude_variance,
        &config->baro_nis_threshold, next_state->x, next_state->p_upper, &accepted, &nis,
        workspace->arg, workspace->res, workspace->iw, workspace->w, ESKF_KERNEL_MEM);

    return _finish_update(filter, status, &accepted, &nis, result);
}

enum uls_status eskf_update_lidar(eskf_filter_t *filter, casadi_real range_m, eskf_result_t *result)
{
    ULYSSES_ASSERT(filter != NULL, "ESKF filter must not be NULL");
    ULYSSES_ASSERT(result != NULL, "ESKF result must not be NULL");

    const eskf_config_t *config = &filter->config;
    const eskf_state_t *state = &filter->state;

    eskf_workspace_t *workspace = &filter->workspace;
    eskf_state_t *next_state = &workspace->next_state;

    casadi_real accepted;
    casadi_real nis;

    int status = ulysses_eskf_lidar_update_unrolled(
        state->x, state->p_upper, &range_m, config->lidar_offset_body,
        &config->lidar_range_variance, &config->lidar_nis_threshold, next_state->x,
        next_state->p_upper, &accepted, &nis, workspace->arg, workspace->res, workspace->iw,
        workspace->w, ESKF_KERNEL_MEM);

    return _finish_update(filter, status, &accepted, &nis, result);
}
