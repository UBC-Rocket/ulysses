set(ULYSSES_SVC_LAYER_ROOT "${ULYSSES_ROOT}/svc")
set(ULYSSES_SVC_LAYER_BUILD_ROOT "${PROJECT_BINARY_DIR}/ulysses/svc")

add_library(ulysses_svc_private_headers INTERFACE)

target_include_directories(ulysses_svc_private_headers
    INTERFACE
        ${ULYSSES_SVC_LAYER_ROOT}
)

add_subdirectory(${ULYSSES_SVC_LAYER_ROOT}/px4_log ${ULYSSES_SVC_LAYER_BUILD_ROOT}/px4_log)

add_unity_test(
    NAME "px4_log"
    SOURCES
        px4_log/test_px4_log.c
    LIBRARIES
        ulysses_svc
        ulysses_svc_private_headers
        ulysses_public_headers
)
