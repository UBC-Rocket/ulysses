set(PX4_LOG_VERSION_HEADER "${CMAKE_CURRENT_BINARY_DIR}/px4_log_version.h")

execute_process(
    COMMAND ${CMAKE_COMMAND}
        -DREPO_ROOT=${ULYSSES_REPO_ROOT}
        -DOUTPUT_FILE=${PX4_LOG_VERSION_HEADER}
        -P ${CMAKE_CURRENT_LIST_DIR}/gen_version.cmake
)

add_custom_target(px4_log_version ALL
    COMMAND ${CMAKE_COMMAND}
        -DREPO_ROOT=${ULYSSES_REPO_ROOT}
        -DOUTPUT_FILE=${PX4_LOG_VERSION_HEADER}
        -P ${CMAKE_CURRENT_LIST_DIR}/gen_version.cmake
    COMMENT "Updating px4_log software version header"
)

if(ULYSSES_BUILD_NATIVE)
    add_library(ulysses_px4_log_core STATIC
        px4_log.c
        px4_log_topics.c
    )

    add_dependencies(ulysses_px4_log_core px4_log_version)

    target_link_libraries(ulysses_px4_log_core
        PRIVATE
            ulysses_layer_interface
        PUBLIC
            ulysses_lib
    )

    target_include_directories(ulysses_px4_log_core
        PUBLIC
            "${CMAKE_CURRENT_LIST_DIR}/.."
        PRIVATE
            "${CMAKE_CURRENT_BINARY_DIR}"
    )
elseif(ULYSSES_BUILD_CONTEXT STREQUAL "CM4")
    target_sources(ulysses_svc
        PRIVATE
            px4_log.c
            px4_log_topics.c
            fatfs/px4_log_fatfs.c
    )

    add_dependencies(ulysses_svc px4_log_version)

    target_include_directories(ulysses_svc
        PRIVATE
            "${CMAKE_CURRENT_BINARY_DIR}"
    )

    # ST's FatFs and SD BSP headers, only in the CM4's CubeMX project
    target_link_libraries(ulysses_svc
        PRIVATE
            stm32cubemx
    )
endif()
