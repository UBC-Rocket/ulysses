find_package(Git QUIET)
set(PX4_LOG_SW_VERSION "unknown")
if(Git_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse HEAD
        WORKING_DIRECTORY "${ULYSSES_REPO_ROOT}"
        OUTPUT_VARIABLE PX4_LOG_GIT_HASH
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE PX4_LOG_GIT_RESULT
        ERROR_QUIET
    )
    if(PX4_LOG_GIT_RESULT EQUAL 0 AND NOT PX4_LOG_GIT_HASH STREQUAL "")
        set(PX4_LOG_SW_VERSION "${PX4_LOG_GIT_HASH}")
    endif()
endif()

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

    target_compile_definitions(ulysses_px4_log_core
        PRIVATE
            PX4_LOG_SW_VERSION="${PX4_LOG_SW_VERSION}"
    )
elseif(ULYSSES_BUILD_CONTEXT STREQUAL "CM4")
    target_sources(ulysses_svc
        PRIVATE
            px4_log.c
            px4_log_topics.c
            px4_log_fatfs.c
    )

    target_compile_definitions(ulysses_svc
        PRIVATE
            PX4_LOG_SW_VERSION="${PX4_LOG_SW_VERSION}"
    )

    # ST's FatFs and SD BSP headers, only in the CM4's CubeMX project
    target_link_libraries(ulysses_svc
        PRIVATE
            stm32cubemx
    )
endif()
