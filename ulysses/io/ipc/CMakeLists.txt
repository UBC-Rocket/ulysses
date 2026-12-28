if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_io
        PRIVATE
            ipc.c
    )
endif()
