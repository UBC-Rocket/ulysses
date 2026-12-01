cmake_minimum_required(VERSION 3.22)

add_library(ulysses_lib STATIC)

target_link_libraries(ulysses_lib
    PRIVATE
        ulysses_layer_interface
)

target_sources(ulysses_lib
    PRIVATE
        assert/default_handler.c
        bdshot/frame.c
        checksum/crc16.c
        dynamixel/protocol2/parameters.c
        dynamixel/protocol2/packet.c
        timestamp/timestamp.c
        log/log.c
        third_party/lwgps/lwgps/src/lwgps/lwgps.c
)

target_include_directories(ulysses_lib
    PUBLIC
        third_party/lwgps/lwgps/src/include
)

if(ULYSSES_BUILD_CONTEXT STREQUAL "CM7")
    add_subdirectory(eskf)
    add_subdirectory(flight_controller)
endif()

add_subdirectory(third_party)
