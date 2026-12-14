add_library(ulysses_svc_private_headers INTERFACE)

target_include_directories(ulysses_svc_private_headers
    INTERFACE
        "${ULYSSES_REPO_ROOT}/ulysses/svc"
)

add_unity_test(
    NAME "px4_log"
    SOURCES
        px4_log/test_px4_log.c
    LIBRARIES
        ulysses_px4_log
        ulysses_svc_private_headers
        ulysses_public_headers
)
