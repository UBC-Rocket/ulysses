target_sources(ulysses_svc
    PRIVATE
        px4_log.c
        px4_log_topics.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            fatfs/px4_log_fatfs.c
    )
endif()
