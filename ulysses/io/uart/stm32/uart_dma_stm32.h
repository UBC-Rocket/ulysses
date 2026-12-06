#ifndef ULYSSES_IO_UART_DMA_STM32
#define ULYSSES_IO_UART_DMA_STM32

#include "ulysses/io/uart.h"

enum uls_status io_uart_stm32_transmit_dma(const io_uart_dev_t *uart, const uint8_t *data,
                                           uint16_t length);
enum uls_status io_uart_stm32_receive_dma(const io_uart_dev_t *uart, uint8_t *data,
                                          uint16_t length);

enum uls_status io_uart_stm32_receive_continuous_dma(const io_uart_dev_t *uart, uint8_t *data,
                                                     uint16_t length);
enum uls_status io_uart_stm32_read_continuous_dma(const io_uart_dev_t *uart, uint8_t *data,
                                                  uint16_t capacity, uint16_t *length);

void io_uart_stm32_transmit_complete_dma(void *uart);
void io_uart_stm32_receive_complete_dma(void *uart);

#endif // ULYSSES_IO_UART_DMA_STM32
