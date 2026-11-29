cmake_minimum_required(VERSION 3.22)

# Keep upstream CMSIS-DSP options local to its build.
function(ulysses_add_dsp)
    set(CMSISDSP_INSTALL OFF)
    set(DISABLEFLOAT16 ON)
    set(MATRIXCHECK ON)
    if(CMAKE_CROSSCOMPILING)
        set(HOST OFF)
        set(CMSISCORE "${CMAKE_CURRENT_SOURCE_DIR}/../cfp/Drivers/CMSIS")
    else()
        set(HOST ON)
    endif()
    add_subdirectory(dsp)
    # DSP routines use the C math library; carry it to final link targets.
    target_link_libraries(CMSISDSP PUBLIC m)
endfunction()

ulysses_add_dsp()

add_library(ulysses_lib STATIC)

target_link_libraries(ulysses_lib
    PRIVATE
        ulysses_layer_interface
        CMSISDSP::CMSISDSP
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
)

if(ULYSSES_BUILD_CONTEXT STREQUAL "CM7")
    add_subdirectory(eskf)
    add_subdirectory(flight_controller)
endif()

add_subdirectory(third_party)
