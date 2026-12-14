add_library(ulysses_px4_log STATIC)

target_sources(ulysses_px4_log
    PRIVATE
        px4_log.c
        px4_log_topics.c
)

target_link_libraries(ulysses_px4_log
    PRIVATE
        ulysses_layer_interface
    PUBLIC
        ulysses_lib
)

# TODO: remove when cmake is refactored
target_include_directories(ulysses_px4_log
    PRIVATE
        "${CMAKE_CURRENT_LIST_DIR}/.."
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_px4_log
        PRIVATE
            fatfs/px4_log_fatfs.c
    )

    target_link_libraries(ulysses_px4_log
        PRIVATE
            stm32cubemx
    )

    target_link_libraries(ulysses_svc
        PRIVATE
            ulysses_px4_log
    )
endif()
