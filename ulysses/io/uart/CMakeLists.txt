target_sources(ulysses_io
    PRIVATE
        uart.c
)

if(NOT ULYSSES_BUILD_NATIVE)
    target_sources(ulysses_io
        PRIVATE
            stm32/uart_stm32.c
            stm32/uart_dma_stm32.c
            stm32/uart_irq_stm32.c
    )
endif()
