target_sources(ulysses_svc
    PRIVATE
        imu.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            icm40609d/imu_icm40609d.c
    )
endif()
