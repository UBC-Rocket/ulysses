target_sources(ulysses_io
    PRIVATE
        irq.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_io
        PRIVATE
            isr_hooks.c
    )
endif()
