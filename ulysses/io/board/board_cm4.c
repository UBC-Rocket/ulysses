#include <stddef.h>

#include "i2c.h"
#include "spi.h"
#include "uart/uart.h"
#include "ulysses/io/pwm.h"
#include "usart.h"
#include "tim.h"
#include "main.h"

#include "pwm/stm32/pwm_stm32.h"
#include "gpio/stm32/gpio_stm32.h"
#include "i2c/i2c_bus.h" // IWYU pragma: keep
#include "i2c/i2c_dev.h" // IWYU pragma: keep
#include "i2c/stm32/i2c_stm32.h"
#include "ipc/ipc.h"
#include "spi/stm32/spi_stm32.h"
#include "timer/timer.h"
#include "uart/stm32/uart_stm32.h"

#include "ulysses/io/board_cm4.h"
#include "ulysses/lib/assert.h"
#include "ulysses/lib/timestamp.h"

#ifdef ULYSSES_DEBUG_LOG_ENABLE
#include "SEGGER_RTT_Conf.h"
#include "log/log_rtt.h"
#endif

static struct io_uart_stm32_data RADIO_RFD_DATA;
static const struct io_uart_stm32_config RADIO_RFD_CONFIG = {
    .hw_handle = &huart1,
    .async_mode = IO_UART_IRQ,
    .receive_mode = IO_UART_CONTINUOUS,
    .match_character = '\n',
};
static io_uart_dev_t RADIO_RFD;

static const struct io_spi_stm32_config RADIO_CUSTOM_CONFIG = {
    .hw_handle = &hspi5,
    .cs_port = RADIO_NSS_GPIO_Port,
    .cs_pin = RADIO_NSS_Pin,
};
static io_spi_dev_t RADIO_CUSTOM;

static const struct io_gpio_stm32_config RADIO_RESET_CONFIG = {
    .port = RADIO_NRST_GPIO_Port,
    .pin = RADIO_NRST_Pin,
};
static io_gpio_dev_t RADIO_RESET;

static const struct io_gpio_stm32_config RADIO_ANTENNA1_CONFIG = {
    .port = RADIO_SW_ANT1_GPIO_Port,
    .pin = RADIO_SW_ANT1_Pin,
};
static io_gpio_dev_t RADIO_ANTENNA1;

static const struct io_gpio_stm32_config RADIO_ANTENNA2_CONFIG = {
    .port = RADIO_SW_ANT2_GPIO_Port,
    .pin = RADIO_SW_ANT2_Pin,
};
static io_gpio_dev_t RADIO_ANTENNA2;

static const struct io_gpio_stm32_config RADIO_FEM_ENABLE_CONFIG = {
    .port = RADIO_FEM_EN_GPIO_Port,
    .pin = RADIO_FEM_EN_Pin,
};
static io_gpio_dev_t RADIO_FEM_ENABLE;

static const struct io_pwm_stm32_config BUZZER_CONFIG = {
    .clock_hz = 240000000,
    .freq_hz = 2700,
    .hw_handle = &htim3,
};
static io_pwm_dev_t BUZZER;

static struct io_uart_stm32_data GNSS_DATA;
static const struct io_uart_stm32_config GNSS_CONFIG = {
    .hw_handle = &huart3,
    .async_mode = IO_UART_DMA,
    .receive_mode = IO_UART_CONTINUOUS,
    .match_character = '\n',
};
static io_uart_dev_t GNSS;

static struct io_uart_stm32_data GNSS_CORRECTION_DATA;
static const struct io_uart_stm32_config GNSS_CORRECTION_CONFIG = {
    .hw_handle = &huart2,
    .async_mode = IO_UART_IRQ,
    .receive_mode = IO_UART_PACKET,
};
static io_uart_dev_t GNSS_CORRECTION;

static const struct io_gpio_stm32_config GNSS_RESET_CONFIG = {
    .port = RTK_GNSS_NRST_GPIO_Port,
    .pin = RTK_GNSS_NRST_Pin,
};
static io_gpio_dev_t GNSS_RESET;

static const struct io_i2c_stm32_config FUEL_GAUGE_CONFIG = {.hw_handle = &hi2c3};
static io_i2c_bus_t FUEL_GAUGE_BUS;
static io_i2c_dev_t FUEL_GAUGE = {.bus = &FUEL_GAUGE_BUS, .addr = 0x55U};

static const struct io_i2c_stm32_config BMS_CONFIG = {.hw_handle = &hi2c4};
static io_i2c_bus_t BMS_BUS;
static io_i2c_dev_t BMS = {.bus = &BMS_BUS, .addr = 0x08U};

// TODO: switch gate driver to SPI bus when actually in use
static const struct io_spi_stm32_config GATE_DRIVER1_CONFIG = {
    .hw_handle = &hspi6,
    .cs_port = GATE_DRIVER1_CS_GPIO_Port,
    .cs_pin = GATE_DRIVER1_CS_Pin,
};
static io_spi_dev_t GATE_DRIVER1;

// TODO: switch gate driver to SPI bus when actually in use
static const struct io_spi_stm32_config GATE_DRIVER2_CONFIG = {
    .hw_handle = &hspi6,
    .cs_port = GATE_DRIVER2_CS_GPIO_Port,
    .cs_pin = GATE_DRIVER2_CS_Pin,
};
static io_spi_dev_t GATE_DRIVER2;

static struct io_uart_stm32_data ESC_MCU1_DATA;
static const struct io_uart_stm32_config ESC_MCU1_CONFIG = {
    .hw_handle = &huart6,
    .async_mode = IO_UART_IRQ,
    .receive_mode = IO_UART_PACKET,
};
static io_uart_dev_t ESC_MCU1;

static struct io_uart_stm32_data ML_CORE_DATA;
static const struct io_uart_stm32_config ML_CORE_CONFIG = {
    .hw_handle = &huart8,
    .async_mode = IO_UART_IRQ,
    .receive_mode = IO_UART_PACKET,
};
static io_uart_dev_t ML_CORE;

static struct io_uart_stm32_data DEBUG_DATA;
static const struct io_uart_stm32_config DEBUG_CONFIG = {
    .hw_handle = &hlpuart1,
    .async_mode = IO_UART_IRQ,
    .receive_mode = IO_UART_PACKET,
};
static io_uart_dev_t DEBUG_UART;

static const struct io_gpio_stm32_config STATUS_LED_GREEN_CONFIG = {
    .port = STAT_LEDG_GPIO_Port,
    .pin = STAT_LEDG_Pin,
};
static io_gpio_dev_t STATUS_LED_GREEN;

static const struct io_gpio_stm32_config STATUS_LED_RED_CONFIG = {
    .port = STAT_LEDR_GPIO_Port,
    .pin = STAT_LEDR_Pin,
};
static io_gpio_dev_t STATUS_LED_RED;

static const struct io_gpio_stm32_config STATUS_LED_ORANGE_CONFIG = {
    .port = STAT_LEDO_GPIO_Port,
    .pin = STAT_LEDO_Pin,
};
static io_gpio_dev_t STATUS_LED_ORANGE;

void io_board_init_cm4(struct io_board_devices_cm4 *devices)
{
#ifdef ULYSSES_DEBUG_LOG_ENABLE
    io_log_set_channel(RTT_CHANNEL_CM4);
    log_set_handler(io_log_handler);
#endif

    ULYSSES_ASSERT(devices != NULL, "CM4 board devices must be non NULL");

    devices->ipc = io_ipc_get_shared();

    io_timer_init_cm4(&devices->ipc->timer);
    timestamp_set_source(io_timer_now_us);

    io_uart_stm32_init(&RADIO_RFD, &RADIO_RFD_CONFIG, &RADIO_RFD_DATA);
    devices->radio_rfd = &RADIO_RFD;

    io_spi_stm32_init(&RADIO_CUSTOM, &RADIO_CUSTOM_CONFIG);
    devices->radio_custom = &RADIO_CUSTOM;

    io_gpio_stm32_init(&RADIO_RESET, &RADIO_RESET_CONFIG);
    devices->radio_reset = &RADIO_RESET;

    io_gpio_stm32_init(&RADIO_ANTENNA1, &RADIO_ANTENNA1_CONFIG);
    devices->radio_antenna1 = &RADIO_ANTENNA1;

    io_gpio_stm32_init(&RADIO_ANTENNA2, &RADIO_ANTENNA2_CONFIG);
    devices->radio_antenna2 = &RADIO_ANTENNA2;

    io_gpio_stm32_init(&RADIO_FEM_ENABLE, &RADIO_FEM_ENABLE_CONFIG);
    devices->radio_fem_enable = &RADIO_FEM_ENABLE;

    io_pwm_stm32_init(&BUZZER, &BUZZER_CONFIG);
    devices->buzzer = &BUZZER;
    devices->buzzer_channel = 1;

    io_uart_stm32_init(&GNSS, &GNSS_CONFIG, &GNSS_DATA);
    devices->gnss = &GNSS;

    io_uart_stm32_init(&GNSS_CORRECTION, &GNSS_CORRECTION_CONFIG, &GNSS_CORRECTION_DATA);
    devices->gnss_correction = &GNSS_CORRECTION;

    io_gpio_stm32_init(&GNSS_RESET, &GNSS_RESET_CONFIG);
    devices->gnss_reset = &GNSS_RESET;

    io_i2c_stm32_init(&FUEL_GAUGE_BUS, &FUEL_GAUGE_CONFIG);
    devices->fuel_gauge = &FUEL_GAUGE;

    io_i2c_stm32_init(&BMS_BUS, &BMS_CONFIG);
    devices->bms = &BMS;

    io_spi_stm32_init(&GATE_DRIVER1, &GATE_DRIVER1_CONFIG);
    devices->gate_driver1 = &GATE_DRIVER1;

    io_spi_stm32_init(&GATE_DRIVER2, &GATE_DRIVER2_CONFIG);
    devices->gate_driver2 = &GATE_DRIVER2;

    io_uart_stm32_init(&ESC_MCU1, &ESC_MCU1_CONFIG, &ESC_MCU1_DATA);
    devices->esc_mcu1 = &ESC_MCU1;

    io_uart_stm32_init(&ML_CORE, &ML_CORE_CONFIG, &ML_CORE_DATA);
    devices->ml_core = &ML_CORE;

    io_uart_stm32_init(&DEBUG_UART, &DEBUG_CONFIG, &DEBUG_DATA);
    devices->debug = &DEBUG_UART;

    io_gpio_stm32_init(&STATUS_LED_GREEN, &STATUS_LED_GREEN_CONFIG);
    devices->status_led_green = &STATUS_LED_GREEN;

    io_gpio_stm32_init(&STATUS_LED_RED, &STATUS_LED_RED_CONFIG);
    devices->status_led_red = &STATUS_LED_RED;

    io_gpio_stm32_init(&STATUS_LED_ORANGE, &STATUS_LED_ORANGE_CONFIG);
    devices->status_led_orange = &STATUS_LED_ORANGE;
}
