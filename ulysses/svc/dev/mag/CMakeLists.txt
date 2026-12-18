target_sources(ulysses_svc
    PRIVATE
        mag.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            mmc5983/mag_mmc5983.c
    )
endif()
