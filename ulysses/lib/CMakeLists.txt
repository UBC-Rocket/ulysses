cmake_minimum_required(VERSION 3.22)

add_library(ulysses_lib STATIC)

target_link_libraries(ulysses_lib
    PRIVATE
        ulysses_layer_interface
    PUBLIC
        lwgps
)

target_sources(ulysses_lib
    PRIVATE
        assert/default_handler.c
        bdshot/frame.c
        checksum/crc16.c
        cobs/cobs.c
        dynamixel/protocol2/parameters.c
        dynamixel/protocol2/packet.c
        timestamp/timestamp.c
        log/log.c
        ulog/ulog.c
)

if(ULYSSES_BUILD_CONTEXT STREQUAL "CM7")
    add_subdirectory(eskf)
    add_subdirectory(flight_controller)
endif()

add_subdirectory(third_party)
add_subdirectory(sm)
