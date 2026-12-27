if(NOT ULYSSES_BUILD_NATIVE)
    target_link_libraries(ulysses_io
        PRIVATE
            rtt
            nanoprintf
    )

    target_sources(ulysses_io
        PRIVATE
            log_rtt.c
    )
endif()
