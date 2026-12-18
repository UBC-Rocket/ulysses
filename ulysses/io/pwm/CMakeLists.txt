target_sources(ulysses_io
    PRIVATE
        pwm.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_io
        PRIVATE
            stm32/pwm_stm32.c
    )
endif()
