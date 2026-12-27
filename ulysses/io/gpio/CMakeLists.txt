target_sources(ulysses_io
    PRIVATE
        gpio.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_io
        PRIVATE
            stm32/gpio_stm32.c
    )
endif()
