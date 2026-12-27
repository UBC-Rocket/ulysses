#include "ulysses/lib/eskf/generated/eskf_kernels.h"

#define ULYSSES_ESKF_MAX(a, b) (((a) > (b)) ? (a) : (b))
#define ULYSSES_ESKF_MAX_SIZE(kind)                                                        \
    ULYSSES_ESKF_MAX(                                                                      \
        ulysses_nominal_propagate_SZ_##kind,                                               \
        ULYSSES_ESKF_MAX(                                                                  \
            ulysses_eskf_prediction_update_SZ_##kind,                                      \
            ULYSSES_ESKF_MAX(                                                              \
                ulysses_eskf_lidar_update_SZ_##kind,                                       \
                ULYSSES_ESKF_MAX(ulysses_eskf_lidar_height_initialize_SZ_##kind,           \
                                 ULYSSES_ESKF_MAX(ulysses_eskf_barometer_update_SZ_##kind, \
                                                  ulysses_eskf_gnss_update_SZ_##kind)))))

enum {
    ESKF_WORKSPACE_ARG_SIZE = ULYSSES_ESKF_MAX_SIZE(ARG),
    ESKF_WORKSPACE_RES_SIZE = ULYSSES_ESKF_MAX_SIZE(RES),
    ESKF_WORKSPACE_IW_SIZE = ULYSSES_ESKF_MAX_SIZE(IW),
    ESKF_WORKSPACE_W_SIZE = ULYSSES_ESKF_MAX_SIZE(W)
};

typedef struct ulysses_eskf_workspace {
    const casadi_real *arg[ESKF_WORKSPACE_ARG_SIZE];
    casadi_real *res[ESKF_WORKSPACE_RES_SIZE];
    casadi_int iw[ULYSSES_ESKF_MAX(1, ESKF_WORKSPACE_IW_SIZE)];
    casadi_real w[ULYSSES_ESKF_MAX(1, ESKF_WORKSPACE_W_SIZE)];
} eskf_workspace_t;
