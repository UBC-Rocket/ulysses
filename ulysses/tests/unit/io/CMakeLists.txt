add_unity_test(
    NAME "io_irq"
    SOURCES
        irq/test_irq.c
    LIBRARIES
        ulysses_io
        ulysses_lib
        ulysses_public_headers
)
