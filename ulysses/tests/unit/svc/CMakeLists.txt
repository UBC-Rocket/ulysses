add_unity_test(
    NAME "px4_log"
    SOURCES
        px4_log/test_px4_log.c
    LIBRARIES
        ulysses_px4_log_core
        ulysses_public_headers
)
