target_sources(ulysses_svc
    PRIVATE
        baro.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            bmp585/baro_bmp585.c
    )
endif()
