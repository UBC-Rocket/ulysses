target_sources(ulysses_svc
    PRIVATE
        gnss.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_svc
        PRIVATE
            zedf9p04b/gnss_zedf9p04b.c
    )
endif()
