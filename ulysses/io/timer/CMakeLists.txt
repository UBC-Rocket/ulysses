if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_io
        PRIVATE
            timer.c
    )
endif()
