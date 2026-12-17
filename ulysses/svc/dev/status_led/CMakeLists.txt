target_sources(ulysses_svc
    PRIVATE
        status_led.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            gpio/status_led_gpio.c
    )
endif()
