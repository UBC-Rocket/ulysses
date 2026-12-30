#ifndef ULYSSES_IO_BOARD_CM4
#define ULYSSES_IO_BOARD_CM4

#include <stdint.h>

#include "ulysses/io/gpio.h"
#include "ulysses/io/i2c.h"
#include "ulysses/io/pwm.h"
#include "ulysses/io/spi.h"
#include "ulysses/io/uart.h"
#include "ulysses/lib/ipc.h"

struct io_board_devices_cm4 {
    struct ipc_shared *ipc;

    io_uart_dev_t *radio_rfd;
    io_spi_dev_t *radio_custom;
    io_gpio_dev_t *radio_reset;      ///< Active low
    io_gpio_dev_t *radio_antenna1;   ///< Active high
    io_gpio_dev_t *radio_antenna2;   ///< Active high
    io_gpio_dev_t *radio_fem_enable; ///< Active high

    io_pwm_dev_t *buzzer;
    uint32_t buzzer_channel;

    io_uart_dev_t *gnss;
    io_uart_dev_t *gnss_correction;
    io_gpio_dev_t *gnss_reset; ///< Active low

    io_i2c_dev_t *fuel_gauge;
    io_i2c_dev_t *bms;
    io_spi_dev_t *gate_driver1;
    io_spi_dev_t *gate_driver2;
    io_uart_dev_t *esc_mcu1;
    io_uart_dev_t *ml_core;
    io_uart_dev_t *debug;

    io_gpio_dev_t *status_led_green;  ///< Active high
    io_gpio_dev_t *status_led_red;    ///< Active high
    io_gpio_dev_t *status_led_orange; ///< Active high
};

/**
 * @brief Initializes all IO device drivers for CM4
 *
 * @param[out] devices Devices on CM4
 */
void io_board_init_cm4(struct io_board_devices_cm4 *devices);

#endif // ULYSSES_IO_BOARD_CM4
