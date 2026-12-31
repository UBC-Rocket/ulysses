set(ULYSSES_SVC_LAYER_ROOT "${ULYSSES_ROOT}/svc")
set(ULYSSES_SVC_LAYER_BUILD_ROOT "${PROJECT_BINARY_DIR}/ulysses/svc")

add_library(ulysses_svc_private_headers INTERFACE)

target_include_directories(ulysses_svc_private_headers
    INTERFACE
        ${ULYSSES_SVC_LAYER_ROOT}
)

add_subdirectory(${ULYSSES_SVC_LAYER_ROOT}/px4_log ${ULYSSES_SVC_LAYER_BUILD_ROOT}/px4_log)

# svc/dev isn't built natively, so the driver sources are compiled into the test with fake io
add_unity_test(
    NAME "gnss_zedf9p04b"
    SOURCES
        gnss/test_gnss_zedf9p04b.c
        ${ULYSSES_SVC_LAYER_ROOT}/dev/gnss/gnss.c
        ${ULYSSES_SVC_LAYER_ROOT}/dev/gnss/zedf9p04b/gnss_zedf9p04b.c
    LIBRARIES
        ulysses_lib
        ulysses_svc_private_headers
        ulysses_public_headers
)

add_unity_test(
    NAME "px4_log"
    SOURCES
        px4_log/test_px4_log.c
    LIBRARIES
        ulysses_svc
        ulysses_svc_private_headers
        ulysses_public_headers
)
