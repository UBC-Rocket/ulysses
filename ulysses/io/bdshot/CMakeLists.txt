target_sources(ulysses_io
    PRIVATE
        bdshot.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_io
        PRIVATE
            stm32/bdshot.c
    )
endif()
