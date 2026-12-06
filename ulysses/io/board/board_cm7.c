#include <stddef.h>

#include "custom_bus.h"
#include "custom_tof_conf.h"
#include "i2c.h"
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

#include "gpio/stm32/gpio_stm32.h"
#include "i2c/i2c_bus.h" // IWYU pragma: keep
#include "i2c/i2c_dev.h" // IWYU pragma: keep
#include "i2c/stm32/i2c_stm32.h"
#include "ipc/ipc.h"
#include "pwm/stm32/pwm_stm32.h"
#include "spi/stm32/spi_stm32.h"
#include "timer/timer.h"
#include "uart/stm32/uart_stm32.h"

#include "ulysses/io/board_cm7.h"
#include "ulysses/lib/assert.h"
#include "ulysses/lib/timestamp.h"

#ifdef ULYSSES_DEBUG_LOG_ENABLE
#include "SEGGER_RTT_Conf.h"
#include "log/log_rtt.h"
#endif

static const struct io_spi_stm32_config IMU1_CONFIG = {
    .hw_handle = &hspi1,
    .cs_port = IMU1_NSS_GPIO_Port,
    .cs_pin = IMU1_NSS_Pin,
};
static io_spi_dev_t IMU1;

static const struct io_spi_stm32_config IMU2_CONFIG = {
    .hw_handle = &hspi2,
    .cs_port = IMU2_NSS_GPIO_Port,
    .cs_pin = IMU2_NSS_Pin,
};
static io_spi_dev_t IMU2;

static const struct io_spi_stm32_config IMU3_CONFIG = {
    .hw_handle = &hspi3,
    .cs_port = IMU3_NSS_GPIO_Port,
    .cs_pin = IMU3_NSS_Pin,
};
static io_spi_dev_t IMU3;

static const struct io_spi_stm32_config MAG_CONFIG = {
    .hw_handle = &hspi4,
    .cs_port = MAG_NSS_GPIO_Port,
    .cs_pin = MAG_NSS_Pin,
};
static io_spi_dev_t MAG;

static const struct io_i2c_stm32_config BARO_CONFIG = {.hw_handle = &hi2c1};
static io_i2c_bus_t BARO_BUS;
static io_i2c_dev_t BARO = {.bus = &BARO_BUS, .addr = 0x47U};

static VL53L4CX_IO_t LIDAR = {
    .Init = CUSTOM_VL53L4CX_I2C_INIT,
    .DeInit = CUSTOM_VL53L4CX_I2C_DEINIT,
    .Address = VL53L4CX_DEVICE_ADDRESS,
    .WriteReg = CUSTOM_VL53L4CX_I2C_WRITEREG,
    .ReadReg = CUSTOM_VL53L4CX_I2C_READREG,
    .GetTick = BSP_GetTick,
};

static const struct io_gpio_stm32_config LIDAR_ENABLE_CONFIG = {
    .port = LiDAR_EN_GPIO_Port,
    .pin = LiDAR_EN_Pin,
};
static io_gpio_dev_t LIDAR_ENABLE;

static struct io_uart_stm32_data MAUWB1_DATA;
static const struct io_uart_stm32_config MAUWB1_CONFIG = {
    .hw_handle = &huart4,
    .async_mode = IO_UART_IRQ,
    .receive_mode = IO_UART_PACKET,
};
static io_uart_dev_t MAUWB1;

static struct io_uart_stm32_data MAUWB2_DATA;
static const struct io_uart_stm32_config MAUWB2_CONFIG = {
    .hw_handle = &huart5,
    .async_mode = IO_UART_IRQ,
    .receive_mode = IO_UART_PACKET,
};
static io_uart_dev_t MAUWB2;

static struct io_uart_stm32_data SERVO_DATA;
static const struct io_uart_stm32_config SERVO_CONFIG = {
    .hw_handle = &huart7,
    .async_mode = IO_UART_IRQ,
    .receive_mode = IO_UART_PACKET,
};
static io_uart_dev_t SERVO;

static const struct io_gpio_stm32_config SERVO_TX_ENABLE_CONFIG = {
    .port = TTL_TX_EN_GPIO_Port,
    .pin = TTL_TX_EN_Pin,
};
static io_gpio_dev_t SERVO_TX_ENABLE;

static const struct io_gpio_stm32_config SERVO_LEVEL_SHIFT_ENABLE_CONFIG = {
    .port = TTL_LVL_SHIFT_EN_GPIO_Port,
    .pin = TTL_LVL_SHIFT_EN_Pin,
};
static io_gpio_dev_t SERVO_LEVEL_SHIFT_ENABLE;

static const struct io_pwm_stm32_config LINEAR_ACTUATOR_PWM_CONFIG = {
    .clock_hz = 240000000,
    .freq_hz = 1, // TODO: set the linear actuator PWM frequency
    .hw_handle = &htim2,
};
static io_pwm_dev_t LINEAR_ACTUATOR_PWM;

static const struct io_gpio_stm32_config GATE_DRIVER1_ENABLE_CONFIG = {
    .port = GATE_DRIVER1_EN_GPIO_Port,
    .pin = GATE_DRIVER1_EN_Pin,
};
static io_gpio_dev_t GATE_DRIVER1_ENABLE;

static const struct io_gpio_stm32_config GATE_DRIVER2_ENABLE_CONFIG = {
    .port = GATE_DRIVER2_EN_GPIO_Port,
    .pin = GATE_DRIVER2_EN_Pin,
};
static io_gpio_dev_t GATE_DRIVER2_ENABLE;

static const struct io_timer_stm32_config TIMESTAMP_TIMER_CONFIG = {
    .hw_handle = &htim5,
};
static io_timer_t TIMESTAMP_TIMER;

static uint64_t board_timestamp_now_us(void)
{
    return io_timer_now_us(&TIMESTAMP_TIMER);
}

void io_board_init_cm7(struct io_board_devices_cm7 *devices)
{
#ifdef ULYSSES_DEBUG_LOG_ENABLE
    io_log_set_channel(RTT_CHANNEL_CM7);
    log_set_handler(io_log_handler);
#endif

    ULYSSES_ASSERT(devices != NULL, "CM7 board devices must be non NULL");

    devices->ipc = io_ipc_get_shared();

    io_timer_stm32_init(&TIMESTAMP_TIMER, &TIMESTAMP_TIMER_CONFIG);
    timestamp_set_source(board_timestamp_now_us);

    io_spi_stm32_init(&IMU1, &IMU1_CONFIG);
    devices->imu1 = &IMU1;

    io_spi_stm32_init(&IMU2, &IMU2_CONFIG);
    devices->imu2 = &IMU2;

    io_spi_stm32_init(&IMU3, &IMU3_CONFIG);
    devices->imu3 = &IMU3;

    io_spi_stm32_init(&MAG, &MAG_CONFIG);
    devices->mag = &MAG;

    io_i2c_stm32_init(&BARO_BUS, &BARO_CONFIG);
    devices->baro = &BARO;

    devices->lidar = &LIDAR;

    io_gpio_stm32_init(&LIDAR_ENABLE, &LIDAR_ENABLE_CONFIG);
    devices->lidar_enable = &LIDAR_ENABLE;

    io_uart_stm32_init(&MAUWB1, &MAUWB1_CONFIG, &MAUWB1_DATA);
    devices->mauwb1 = &MAUWB1;

    io_uart_stm32_init(&MAUWB2, &MAUWB2_CONFIG, &MAUWB2_DATA);
    devices->mauwb2 = &MAUWB2;

    io_uart_stm32_init(&SERVO, &SERVO_CONFIG, &SERVO_DATA);
    devices->servo = &SERVO;

    io_gpio_stm32_init(&SERVO_TX_ENABLE, &SERVO_TX_ENABLE_CONFIG);
    devices->servo_tx_enable = &SERVO_TX_ENABLE;

    io_gpio_stm32_init(&SERVO_LEVEL_SHIFT_ENABLE, &SERVO_LEVEL_SHIFT_ENABLE_CONFIG);
    devices->servo_level_shift_enable = &SERVO_LEVEL_SHIFT_ENABLE;

    // TODO: Initialize TIM1 when the bidirectional DShot driver is available.
    devices->esc_upper_channel = 1;
    devices->esc_lower_channel = 2;

    io_pwm_stm32_init(&LINEAR_ACTUATOR_PWM, &LINEAR_ACTUATOR_PWM_CONFIG);
    devices->linear_actuator_pwm = &LINEAR_ACTUATOR_PWM;
    devices->linear_actuator_x_channel = 1;
    devices->linear_actuator_y_channel = 2;

    io_gpio_stm32_init(&GATE_DRIVER1_ENABLE, &GATE_DRIVER1_ENABLE_CONFIG);
    devices->gate_driver1_enable = &GATE_DRIVER1_ENABLE;

    io_gpio_stm32_init(&GATE_DRIVER2_ENABLE, &GATE_DRIVER2_ENABLE_CONFIG);
    devices->gate_driver2_enable = &GATE_DRIVER2_ENABLE;
}
