if(ULYSSES_BUILD_NATIVE)
    add_library(ulysses_px4_log_core STATIC
        px4_log.c
        px4_log_topics.c
    )

    target_link_libraries(ulysses_px4_log_core
        PRIVATE
            ulysses_layer_interface
        PUBLIC
            ulysses_lib
    )

    target_include_directories(ulysses_px4_log_core
        PUBLIC
            "${CMAKE_CURRENT_LIST_DIR}/.."
    )
elseif(ULYSSES_BUILD_CONTEXT STREQUAL "CM4")
    target_sources(ulysses_svc
        PRIVATE
            px4_log.c
            px4_log_topics.c
            fatfs/px4_log_fatfs.c
    )

    target_link_libraries(ulysses_svc
        PRIVATE
            stm32cubemx
    )
endif()
