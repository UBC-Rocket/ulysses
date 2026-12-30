#ifndef ULYSSES_IO_BOARD_CM7
#define ULYSSES_IO_BOARD_CM7

#include <stdint.h>

// #include "ulysses/io/bdshot.h"
#include "ulysses/io/gpio.h"
#include "ulysses/io/i2c.h"
#include "ulysses/io/pwm.h"
#include "ulysses/io/spi.h"
#include "ulysses/io/uart.h"
#include "ulysses/lib/ipc.h"
#include "vl53l4cx.h"

struct io_board_devices_cm7 {
    struct ipc_shared *ipc;

    io_spi_dev_t *imu1;
    io_spi_dev_t *imu2;
    io_spi_dev_t *imu3;
    io_spi_dev_t *mag;
    io_i2c_dev_t *baro;

    VL53L4CX_IO_t *lidar;
    io_gpio_dev_t *lidar_enable; ///< Active high

    io_uart_dev_t *mauwb1;
    io_uart_dev_t *mauwb2;

    io_uart_dev_t *servo;
    io_gpio_dev_t *servo_tx_enable;          ///< Active high
    io_gpio_dev_t *servo_level_shift_enable; ///< Active high

    // TODO: io_bdshot_t *esc_pwm;
    uint32_t esc_upper_channel;
    uint32_t esc_lower_channel;

    io_pwm_dev_t *linear_actuator_pwm;
    uint32_t linear_actuator_x_channel;
    uint32_t linear_actuator_y_channel;

    io_gpio_dev_t *gate_driver1_enable; ///< Active high
    io_gpio_dev_t *gate_driver2_enable; ///< Active high
};

/**
 * @brief Initializes all IO device drivers for CM7
 *
 * @param[out] devices Devices on CM7
 */
void io_board_init_cm7(struct io_board_devices_cm7 *devices);

#endif // ULYSSES_IO_BOARD_CM7
