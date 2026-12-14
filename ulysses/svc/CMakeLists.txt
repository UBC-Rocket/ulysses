cmake_minimum_required(VERSION 3.22)

add_library(ulysses_svc OBJECT)

target_link_libraries(ulysses_svc
    PRIVATE
        ulysses_layer_interface
        ulysses_lib
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_link_libraries(ulysses_svc
        PRIVATE
            stm32cubemx # Needed for FreeRTOS and lidar driver
    )
endif()

target_include_directories(ulysses_svc
    PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

add_subdirectory(dev)

if(ULYSSES_BUILD_CONTEXT STREQUAL "CM4")
    add_subdirectory(px4_log)
endif()
