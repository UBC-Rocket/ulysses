target_sources(ulysses_svc
    PRIVATE
        esc.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            bdshot/esc.c
    )
endif()
