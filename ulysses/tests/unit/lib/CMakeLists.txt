add_unity_test(
    NAME "bdshot_frame_pack"
    SOURCES
        bdshot/test_frame_pack.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "bdshot_frame_checksum"
    SOURCES
        bdshot/test_frame_checksum.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "bdshot_frame_decode"
    SOURCES
        bdshot/test_frame_decode.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "checksum_crc16"
    SOURCES
        checksum/test_crc16.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "checksum_crc16_special"
    SOURCES
        checksum/test_crc16_special.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "cobs"
    SOURCES
        cobs/test_cobs.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "buffer"
    SOURCES
        buffer/test_buffer.c
    LIBRARIES
        ulysses_public_headers
)

add_unity_test(
    NAME "dynamixel_protocol2_encode"
    SOURCES
        dynamixel/protocol2/test_encode.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "dynamixel_protocol2_decode"
    SOURCES
        dynamixel/protocol2/test_decode.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "dynamixel_protocol2_parameters"
    SOURCES
        dynamixel/protocol2/test_parameters.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "lwgps"
    SOURCES
        lwgps/test_lwgps.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "ulog_encode"
    SOURCES
        ulog/test_encode.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "sm"
    SOURCES
        sm/test_sm.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "seqlock"
    SOURCES
        seqlock/test_seqlock.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)

add_unity_test(
    NAME "ringbuf_spsc"
    SOURCES
        ringbuf/test_spsc.c
    LIBRARIES
        ulysses_lib
        ulysses_public_headers
)
