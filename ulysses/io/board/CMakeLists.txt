if(NOT ULYSSES_BUILD_NATIVE)
    if(ULYSSES_BUILD_CONTEXT STREQUAL "CM7")
        target_sources(ulysses_io
            PRIVATE
                board_cm7.c
        )
    elseif(ULYSSES_BUILD_CONTEXT STREQUAL "CM4")
        target_sources(ulysses_io
            PRIVATE
                board_cm4.c
        )
    endif()
endif()
