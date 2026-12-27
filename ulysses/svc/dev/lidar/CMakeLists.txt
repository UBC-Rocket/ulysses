target_sources(ulysses_svc
    PRIVATE
        lidar.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            vl53l4cx/lidar_vl53l4cx.c
    )
endif()
