#ifndef ULYSSES_IO_UART_STM32
#define ULYSSES_IO_UART_STM32

#include <stdbool.h>

#include "stm32h7xx_hal.h" // IWYU pragma: keep

#include "uart/uart.h"

enum io_uart_stm32_transfer_direction {
    UART_STM32_TRANSMIT,
    UART_STM32_RECEIVE,
};

/**
 * @brief STM32 UART configuration
 */
struct io_uart_stm32_config {
    UART_HandleTypeDef *hw_handle;          ///< Initialized HAL UART handle
    enum io_uart_async_mode async_mode;     ///< Asynchronous transfer implementation
    enum io_uart_receive_mode receive_mode; ///< Requested receive mode
};

struct io_uart_stm32_data {
    volatile io_uart_transmit_cb_t transmit_cb; ///< Callback for transmit-complete events
    volatile io_uart_receive_cb_t receive_cb;   ///< Callback for receive-complete events
    void *volatile transmit_user_data;          ///< Context passed to transmit_cb
    void *volatile receive_user_data;           ///< Context passed to receive_cb
    volatile bool transmit_pending;             ///< Async transmit awaiting completion
    volatile bool receive_pending;              ///< Async receive awaiting completion
    const volatile uint8_t *rx_buffer;          ///< Continuous receive buffer
    uint16_t rx_length;                         ///< Capacity of rx_buffer in bytes
    uint16_t rx_read;                           ///< Index of the next unread byte in rx_buffer
};

/**
 * @brief Initializes a UART on STM32
 *
 * The HAL UART must already be initialized.
 * Fixed-length DMA transfers require an initialized DMA handle in normal mode for that direction.
 *
 * Error handling is "best-effort" - there are some races which can occur due to preempting,
 * but the chance of an error being recoverable isn't great already, so we are fine with the
 * additional tiny race windows. What's more important is that IRQs actually go through on time.
 *
 * @param uart UART object with caller-provided configuration storage
 * @param config Initialization settings
 * @param data UART runtime data
 */
void io_uart_stm32_init(io_uart_dev_t *uart, const struct io_uart_stm32_config *config,
                        struct io_uart_stm32_data *data);

bool io_uart_stm32_dma_abort_pending(const struct io_uart_stm32_config *config);

enum uls_status io_uart_stm32_prepare_transfer(const io_uart_dev_t *uart,
                                               enum io_uart_stm32_transfer_direction direction);

enum uls_status io_uart_stm32_to_uls_status(HAL_StatusTypeDef status);

void io_uart_stm32_finish_transmit(const io_uart_dev_t *uart, enum uls_status status);

void io_uart_stm32_finish_receive(const io_uart_dev_t *uart, enum uls_status status);

#endif // ULYSSES_IO_UART_STM32
