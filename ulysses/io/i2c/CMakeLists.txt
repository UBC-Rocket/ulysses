target_sources(ulysses_io
    PRIVATE
        i2c_dev.c
        i2c_bus.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_io
        PRIVATE
            stm32/i2c_stm32.c
    )
endif()
