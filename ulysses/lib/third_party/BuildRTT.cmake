if(ULYSSES_BUILD_NATIVE)
    return()
endif()

add_library(rtt STATIC)

target_sources(rtt
    PRIVATE
        rtt/SEGGER_RTT_ASM_ARMv7M.S
        rtt/SEGGER_RTT_printf.c
        rtt/SEGGER_RTT.c
)

target_include_directories(rtt
    PUBLIC
        rtt/
        rtt_config/
)

target_compile_features(rtt
    PRIVATE
        c_std_11
)
