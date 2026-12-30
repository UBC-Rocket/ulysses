cmake_minimum_required(VERSION 3.22)

add_library(ulysses_io OBJECT)

target_link_libraries(ulysses_io
    PRIVATE
        ulysses_layer_interface
        ulysses_lib
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_link_libraries(ulysses_io
        PRIVATE
            stm32cubemx
    )
endif()

target_include_directories(ulysses_io
    PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

add_subdirectory(assert)
add_subdirectory(delay)
add_subdirectory(gpio)
add_subdirectory(ipc)
add_subdirectory(irq)
add_subdirectory(i2c)
add_subdirectory(pwm)
add_subdirectory(spi)
add_subdirectory(timer)
add_subdirectory(uart)
add_subdirectory(bdshot)
add_subdirectory(board)

if(ULYSSES_DEBUG_LOG_ENABLE)
    add_subdirectory(log)
endif()
