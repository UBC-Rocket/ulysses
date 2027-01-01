target_sources(ulysses_svc
    PRIVATE
        radio.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            rfd/radio_rfd.c
    )
endif()
