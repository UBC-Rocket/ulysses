#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lwgps/lwgps.h"
#include "ulysses/io/delay.h"
#include "ulysses/io/gpio.h"
#include "ulysses/io/uart.h"
#include "ulysses/lib/assert.h"
#include "ulysses/status.h"
#include "ulysses/svc/dev/gnss.h"

#include "dev/gnss/gnss.h"
#include "dev/gnss/zedf9p04b/gnss_zedf9p04b.h"

// Section numbers refer to the ZED-F9P Integration Manual, UBX-18010802
#define ZEDF9P04B_RESET_LOW_MS (100U) // Section 5.3.4

// 115200 baud with 10 bits per byte, rounded down so the timeout errs long
#define ZEDF9P04B_UART_BYTES_PER_MS (11U)
#define ZEDF9P04B_TRANSMIT_MARGIN_MS (10U)

// NMEA 0183 GGA fix quality values
#define GGA_FIX_STANDALONE (1U)
#define GGA_FIX_DGPS (2U)
#define GGA_FIX_RTK_FIXED (4U)
#define GGA_FIX_RTK_FLOAT (5U)

#define KNOTS_TO_MPS (1852.0f / 3600.0f)
#define NMEA_YEAR_BASE (2000U)

// lwgps reports statements through a callback without context, so the receiver being parsed is
// held here while lwgps_process() runs
static struct dev_gnss_zedf9p04b_data *parsing_data;

static enum dev_gnss_fix to_fix(const lwgps_t *gps)
{
    if (!gps->is_valid) {
        return DEV_GNSS_FIX_NONE;
    }

    switch (gps->fix) {
    case GGA_FIX_STANDALONE:
        return DEV_GNSS_FIX_STANDALONE;
    case GGA_FIX_DGPS:
        return DEV_GNSS_FIX_DGPS;
    case GGA_FIX_RTK_FIXED:
        return DEV_GNSS_FIX_RTK_FIXED;
    case GGA_FIX_RTK_FLOAT:
        return DEV_GNSS_FIX_RTK_FLOAT;
    default:
        return DEV_GNSS_FIX_NONE;
    }
}

static void to_sample(const lwgps_t *gps, struct dev_gnss_sample *sample)
{
    sample->latitude = gps->latitude;
    sample->longitude = gps->longitude;
    sample->altitude_msl = (float)gps->altitude;
    sample->geoid_separation = (float)gps->geo_sep;

    sample->ground_speed = (float)gps->speed * KNOTS_TO_MPS;
    sample->course = (float)gps->course;

    sample->fix = to_fix(gps);
    sample->satellite_count = gps->sats_in_use;
    sample->correction_age = (float)gps->dgps_age;

    sample->utc = (struct dev_gnss_utc){
        .year = (uint16_t)(NMEA_YEAR_BASE + gps->year),
        .month = gps->month,
        .day = gps->date,
        .hour = gps->hours,
        .minute = gps->minutes,
        .second = gps->seconds,
        .valid = gps->time_valid && gps->date_valid,
    };
}

// Called by lwgps after each sentence; publishes a sample once an epoch's GGA and RMC are parsed.
static void on_statement(lwgps_statement_t statement)
{
    struct dev_gnss_zedf9p04b_data *data = parsing_data;

    switch (statement) {
    case STAT_GGA:
        data->gga_seen = true;
        break;
    case STAT_RMC:
        data->rmc_seen = true;
        break;
    case STAT_CHECKSUM_FAIL:
        // The lost sentence may be half of this epoch, so don't pair across it
        data->gga_seen = false;
        data->rmc_seen = false;
        return;
    default:
        return;
    }

    if (data->gga_seen && data->rmc_seen) {
        to_sample(&data->parser, &data->sample);
        data->sample_ready = true;
        data->gga_seen = false;
        data->rmc_seen = false;
    }
}

static void parse_bytes(struct dev_gnss_zedf9p04b_data *data, const uint8_t *bytes, size_t len)
{
    parsing_data = data;
    lwgps_process(&data->parser, bytes, len, on_statement);
}

// Runs in interrupt context on each match character, and once if reception stops on an error.
static void on_receive(enum uls_status status, void *user_data)
{
    struct dev_gnss_zedf9p04b_data *data = user_data;

    // An error is reported by io_uart_get_receive_position(), so both cases just wake update
    (void)status;
    atomic_store(&data->sentence_pending, true);
}

static enum uls_status start_receive(const struct dev_gnss_zedf9p04b_config *config,
                                     struct dev_gnss_zedf9p04b_data *data)
{
    data->read_index = 0U;
    return io_uart_receive_continuous(config->uart, data->rx_buffer, sizeof(data->rx_buffer));
}

static void clear_solution(struct dev_gnss_zedf9p04b_data *data)
{
    lwgps_init(&data->parser);
    data->gga_seen = false;
    data->rmc_seen = false;
    data->sample_ready = false;
}

static enum uls_status zedf9p04b_update(const void *config_ptr, void *data_ptr)
{
    const struct dev_gnss_zedf9p04b_config *config = config_ptr;
    struct dev_gnss_zedf9p04b_data *data = data_ptr;

    if (!atomic_exchange(&data->sentence_pending, false)) {
        return ULS_STATUS_OK;
    }

    uint16_t position;
    if (io_uart_get_receive_position(config->uart, &position) != ULS_STATUS_OK) {
        data->gga_seen = false;
        data->rmc_seen = false;
        if (start_receive(config, data) != ULS_STATUS_OK) {
            // No more receive callbacks will come, so retry on the next update
            atomic_store(&data->sentence_pending, true);
        }
        return ULS_STATUS_ERROR;
    }

    if (position < data->read_index) {
        // The new bytes wrap around the end of the buffer
        parse_bytes(data, &data->rx_buffer[data->read_index],
                    sizeof(data->rx_buffer) - data->read_index);
        data->read_index = 0U;
    }
    parse_bytes(data, &data->rx_buffer[data->read_index], (size_t)(position - data->read_index));
    data->read_index = position;

    return ULS_STATUS_OK;
}

static bool zedf9p04b_is_sample_ready(const void *data_ptr)
{
    const struct dev_gnss_zedf9p04b_data *data = data_ptr;

    return data->sample_ready;
}

static enum uls_status zedf9p04b_get_sample(void *data_ptr, struct dev_gnss_sample *sample)
{
    struct dev_gnss_zedf9p04b_data *data = data_ptr;

    if (!data->sample_ready) {
        return ULS_STATUS_ERROR;
    }

    *sample = data->sample;
    data->sample_ready = false;
    return ULS_STATUS_OK;
}

static enum uls_status zedf9p04b_send_corrections(const void *config_ptr, void *data_ptr,
                                                  const uint8_t *corrections, size_t len)
{
    const struct dev_gnss_zedf9p04b_config *config = config_ptr;
    ULYSSES_ASSERT(len <= UINT16_MAX, "Corrections must fit in one UART transfer");

    (void)data_ptr;
    const uint32_t timeout_ms =
        (uint32_t)(len / ZEDF9P04B_UART_BYTES_PER_MS) + ZEDF9P04B_TRANSMIT_MARGIN_MS;
    return io_uart_transmit(config->correction_uart, corrections, (uint16_t)len, timeout_ms);
}

// Hardware reset, which cold starts the receiver (section 5.3.4). Blocks for 100 ms.
static enum uls_status zedf9p04b_reset(const void *config_ptr, void *data_ptr)
{
    const struct dev_gnss_zedf9p04b_config *config = config_ptr;
    struct dev_gnss_zedf9p04b_data *data = data_ptr;

    io_gpio_write(config->reset, IO_GPIO_STATE_RESET);
    io_spin_delay_ms(ZEDF9P04B_RESET_LOW_MS);
    io_gpio_write(config->reset, IO_GPIO_STATE_SET);

    clear_solution(data);
    return ULS_STATUS_OK;
}

static const struct dev_gnss_ops zedf9p04b_ops = {
    .update = zedf9p04b_update,
    .is_sample_ready = zedf9p04b_is_sample_ready,
    .get_sample = zedf9p04b_get_sample,
    .send_corrections = zedf9p04b_send_corrections,
    .reset = zedf9p04b_reset,
};

enum uls_status dev_gnss_zedf9p04b_init(dev_gnss_t *gnss,
                                        const struct dev_gnss_zedf9p04b_config *config,
                                        struct dev_gnss_zedf9p04b_data *data)
{
    ULYSSES_ASSERT(gnss != NULL, "GNSS must not be NULL");
    ULYSSES_ASSERT(config != NULL, "ZED-F9P-04B config must not be NULL");
    ULYSSES_ASSERT(data != NULL, "ZED-F9P-04B data must not be NULL");

    gnss->config = config;
    gnss->data = data;
    gnss->ops = NULL;

    clear_solution(data);
    atomic_init(&data->sentence_pending, false);
    io_uart_set_receive_cb(config->uart, on_receive, data);

    enum uls_status status = start_receive(config, data);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    gnss->ops = &zedf9p04b_ops;
    return ULS_STATUS_OK;
}
