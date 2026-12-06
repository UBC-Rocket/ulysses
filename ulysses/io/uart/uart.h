#ifndef ULYSSES_IO_UART_PRIVATE
#define ULYSSES_IO_UART_PRIVATE

#include "ulysses/io/uart.h"

enum io_uart_async_mode {
    IO_UART_DMA = 0, ///< Use DMA for asynchronous transfers
    IO_UART_IRQ,     ///< Use interrupts for asynchronous transfers
};

enum io_uart_receive_mode {
    IO_UART_PACKET = 0, ///< Fixed-length packet reception
    IO_UART_CONTINUOUS, ///< Continuous reception
};

struct io_uart_ops {
    void (*set_transmit_cb)(const io_uart_dev_t *uart, io_uart_transmit_cb_t cb, void *user_data);
    void (*set_receive_cb)(const io_uart_dev_t *uart, io_uart_receive_cb_t cb, void *user_data);
    enum uls_status (*transmit)(const io_uart_dev_t *uart, const uint8_t *data, uint16_t length,
                                uint32_t timeout_ms);
    enum uls_status (*receive)(const io_uart_dev_t *uart, uint8_t *data, uint16_t length,
                               uint32_t timeout_ms);
    enum uls_status (*transmit_async)(const io_uart_dev_t *uart, const uint8_t *data,
                                      uint16_t length);
    enum uls_status (*receive_async)(const io_uart_dev_t *uart, uint8_t *data, uint16_t length);
    enum uls_status (*receive_continuous)(const io_uart_dev_t *uart, uint8_t *data,
                                          uint16_t length);
    enum uls_status (*read_continuous)(const io_uart_dev_t *uart, uint8_t *data, uint16_t capacity,
                                       uint16_t *length);
};

struct io_uart_dev {
    const void *config; ///< Caller-provided backend configuration storage
    void *data;
    const struct io_uart_ops *ops; ///< Shared backend operation table
};

#endif // ULYSSES_IO_UART_PRIVATE
