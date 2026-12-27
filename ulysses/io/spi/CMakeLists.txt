target_sources(ulysses_io
    PRIVATE
        spi.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_io
        PRIVATE
            stm32/spi_stm32.c
    )
endif()
