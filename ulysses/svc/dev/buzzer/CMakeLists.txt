target_sources(ulysses_svc
    PRIVATE
        buzzer.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            qmb09b05/buzzer_qmb09b05.c
    )
endif()
