#include "unity.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ulysses/io/delay.h"
#include "ulysses/io/gpio.h"
#include "ulysses/io/uart.h"
#include "ulysses/status.h"
#include "ulysses/svc/dev/gnss.h"

#include "dev/gnss/gnss.h"
#include "dev/gnss/zedf9p04b/gnss_zedf9p04b.h"

// 1e-10 degrees is about 0.01 mm, well below the 7th decimal of NMEA minutes
#define DEGREE_TOLERANCE (1e-10)
#define VALUE_TOLERANCE (1e-4f)

// 4916.45000 N, 12311.12000 W
#define LATITUDE (49.0 + 16.45 / 60.0)
#define LONGITUDE (-(123.0 + 11.12 / 60.0))

static const char GGA_NO_FIX[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,0,08,0.9,545.4,M,-17.0,M,,*4E\r\n";
static const char GGA_STANDALONE[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,1,08,0.9,545.4,M,-17.0,M,,*4F\r\n";
static const char GGA_DGPS[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,2,08,0.9,545.4,M,-17.0,M,,*4C\r\n";
static const char GGA_RTK_FIXED[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,4,12,0.5,545.4,M,-17.0,M,1.0,0000*62\r\n";
static const char GGA_RTK_FLOAT[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,5,12,0.5,545.4,M,-17.0,M,2.0,0000*60\r\n";
static const char GGA_DEAD_RECKONING[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,6,08,0.9,545.4,M,-17.0,M,,*48\r\n";
static const char GGA_BAD_CHECKSUM[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,4,12,0.5,545.4,M,-17.0,M,1.0,0000*00\r\n";
static const char RMC_VALID[] =
    "$GNRMC,123519.00,A,4916.45000,N,12311.12000,W,10.000,54.70,011226,,,A,V*1C\r\n";
static const char RMC_VOID[] = "$GNRMC,123519.00,V,,,,,,,011226,,,N,V*12\r\n";

// svc/dev isn't built natively, so the driver is compiled into this test and linked against the
// fake io functions below
struct io_uart_dev {
    int unused;
};

struct io_gpio_dev {
    int unused;
};

static io_uart_dev_t nmea_uart;
static io_uart_dev_t correction_uart;
static io_gpio_dev_t reset_pin;

static struct {
    io_uart_receive_cb_t receive_cb;
    void *receive_user_data;
    uint8_t *rx_buffer;
    uint16_t rx_length;
    uint16_t write_index;
    enum uls_status position_status;
    int receive_starts;

    const io_uart_dev_t *transmit_uart;
    uint8_t transmitted[16];
    uint16_t transmit_length;
    enum uls_status transmit_status;

    enum io_gpio_state reset_writes[4];
    int reset_write_count;
    uint32_t delay_ms;
} fake;

void io_uart_set_receive_cb(const io_uart_dev_t *uart, io_uart_receive_cb_t cb, void *user_data)
{
    TEST_ASSERT_EQUAL_PTR(&nmea_uart, uart);
    fake.receive_cb = cb;
    fake.receive_user_data = user_data;
}

enum uls_status io_uart_receive_continuous(const io_uart_dev_t *uart, uint8_t *data,
                                           uint16_t length)
{
    TEST_ASSERT_EQUAL_PTR(&nmea_uart, uart);
    fake.rx_buffer = data;
    fake.rx_length = length;
    fake.write_index = 0U;
    fake.position_status = ULS_STATUS_OK;
    fake.receive_starts++;
    return ULS_STATUS_OK;
}

enum uls_status io_uart_get_receive_position(const io_uart_dev_t *uart, uint16_t *position)
{
    TEST_ASSERT_EQUAL_PTR(&nmea_uart, uart);
    *position = fake.write_index;
    return fake.position_status;
}

enum uls_status io_uart_transmit(const io_uart_dev_t *uart, const uint8_t *data, uint16_t length,
                                 uint32_t timeout_ms)
{
    (void)timeout_ms;
    TEST_ASSERT_LESS_OR_EQUAL_UINT(sizeof(fake.transmitted), length);
    fake.transmit_uart = uart;
    memcpy(fake.transmitted, data, length);
    fake.transmit_length = length;
    return fake.transmit_status;
}

void io_gpio_write(const io_gpio_dev_t *dev, enum io_gpio_state state)
{
    TEST_ASSERT_EQUAL_PTR(&reset_pin, dev);
    TEST_ASSERT_LESS_THAN_INT(4, fake.reset_write_count);
    fake.reset_writes[fake.reset_write_count++] = state;
}

void io_spin_delay_ms(uint32_t ms)
{
    fake.delay_ms += ms;
}

static const struct dev_gnss_zedf9p04b_config CONFIG = {
    .uart = &nmea_uart,
    .correction_uart = &correction_uart,
    .reset = &reset_pin,
};
static struct dev_gnss_zedf9p04b_data data;
static dev_gnss_t gnss;

// Writes text into the receive buffer like the DMA does, without a match event
static void write_rx(const char *text)
{
    for (size_t i = 0; text[i] != '\0'; i++) {
        fake.rx_buffer[fake.write_index] = (uint8_t)text[i];
        fake.write_index = (uint16_t)((fake.write_index + 1U) % fake.rx_length);
    }
}

// Like write_rx(), but also raises the match event the UART raises on '\n'
static void receive(const char *text)
{
    write_rx(text);
    fake.receive_cb(ULS_STATUS_OK, fake.receive_user_data);
}

static void receive_and_update(const char *text)
{
    receive(text);
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, dev_gnss_update(&gnss));
}

static void get_sample(struct dev_gnss_sample *sample)
{
    TEST_ASSERT_TRUE(dev_gnss_is_sample_ready(&gnss));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, dev_gnss_get_sample(&gnss, sample));
}

// Unity double support is disabled, so compare the difference as a float to keep precision
static void assert_double_within(double delta, double expected, double actual)
{
    TEST_ASSERT_FLOAT_WITHIN((float)delta, 0.0f, (float)(actual - expected));
}

void setUp(void)
{
    memset(&fake, 0, sizeof(fake));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, dev_gnss_zedf9p04b_init(&gnss, &CONFIG, &data));
}

void tearDown(void)
{
}

void test_gga_then_rmc_produces_sample(void)
{
    receive_and_update(GGA_RTK_FIXED);
    TEST_ASSERT_FALSE(dev_gnss_is_sample_ready(&gnss));
    receive_and_update(RMC_VALID);

    struct dev_gnss_sample sample;
    get_sample(&sample);
    assert_double_within(DEGREE_TOLERANCE, LATITUDE, sample.latitude);
    assert_double_within(DEGREE_TOLERANCE, LONGITUDE, sample.longitude);
    TEST_ASSERT_FLOAT_WITHIN(VALUE_TOLERANCE, 545.4f, sample.altitude_msl);
    TEST_ASSERT_FLOAT_WITHIN(VALUE_TOLERANCE, -17.0f, sample.geoid_separation);
    TEST_ASSERT_FLOAT_WITHIN(VALUE_TOLERANCE, 10.0f * 1852.0f / 3600.0f, sample.ground_speed);
    TEST_ASSERT_FLOAT_WITHIN(VALUE_TOLERANCE, 54.7f, sample.course);
    TEST_ASSERT_EQUAL_INT(DEV_GNSS_FIX_RTK_FIXED, sample.fix);
    TEST_ASSERT_EQUAL_UINT8(12, sample.satellite_count);
    TEST_ASSERT_FLOAT_WITHIN(VALUE_TOLERANCE, 1.0f, sample.correction_age);

    TEST_ASSERT_TRUE(sample.utc.valid);
    TEST_ASSERT_EQUAL_UINT16(2026, sample.utc.year);
    TEST_ASSERT_EQUAL_UINT8(12, sample.utc.month);
    TEST_ASSERT_EQUAL_UINT8(1, sample.utc.day);
    TEST_ASSERT_EQUAL_UINT8(12, sample.utc.hour);
    TEST_ASSERT_EQUAL_UINT8(35, sample.utc.minute);
    TEST_ASSERT_EQUAL_UINT8(19, sample.utc.second);
}

void test_rmc_then_gga_produces_sample(void)
{
    receive_and_update(RMC_VALID);
    TEST_ASSERT_FALSE(dev_gnss_is_sample_ready(&gnss));
    receive_and_update(GGA_STANDALONE);

    struct dev_gnss_sample sample;
    get_sample(&sample);
    TEST_ASSERT_EQUAL_INT(DEV_GNSS_FIX_STANDALONE, sample.fix);
}

void test_gga_fix_quality_maps_to_fix(void)
{
    const struct {
        const char *gga;
        enum dev_gnss_fix fix;
    } cases[] = {
        {GGA_NO_FIX, DEV_GNSS_FIX_NONE},         {GGA_STANDALONE, DEV_GNSS_FIX_STANDALONE},
        {GGA_DGPS, DEV_GNSS_FIX_DGPS},           {GGA_RTK_FIXED, DEV_GNSS_FIX_RTK_FIXED},
        {GGA_RTK_FLOAT, DEV_GNSS_FIX_RTK_FLOAT}, {GGA_DEAD_RECKONING, DEV_GNSS_FIX_NONE},
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        receive_and_update(cases[i].gga);
        receive_and_update(RMC_VALID);

        struct dev_gnss_sample sample;
        get_sample(&sample);
        TEST_ASSERT_EQUAL_INT(cases[i].fix, sample.fix);
    }
}

void test_rmc_void_forces_no_fix(void)
{
    receive_and_update(GGA_RTK_FIXED);
    receive_and_update(RMC_VOID);

    struct dev_gnss_sample sample;
    get_sample(&sample);
    TEST_ASSERT_EQUAL_INT(DEV_GNSS_FIX_NONE, sample.fix);
}

void test_checksum_failure_drops_partial_epoch(void)
{
    receive_and_update(GGA_STANDALONE);
    receive_and_update(GGA_BAD_CHECKSUM);
    receive_and_update(RMC_VALID);
    TEST_ASSERT_FALSE(dev_gnss_is_sample_ready(&gnss));

    receive_and_update(GGA_STANDALONE);
    TEST_ASSERT_TRUE(dev_gnss_is_sample_ready(&gnss));
}

void test_get_sample_clears_ready(void)
{
    receive_and_update(GGA_STANDALONE);
    receive_and_update(RMC_VALID);

    struct dev_gnss_sample sample;
    get_sample(&sample);
    TEST_ASSERT_FALSE(dev_gnss_is_sample_ready(&gnss));

    struct dev_gnss_sample untouched;
    memset(&untouched, 0xA5, sizeof(untouched));
    struct dev_gnss_sample expected = untouched;
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_ERROR, dev_gnss_get_sample(&gnss, &untouched));
    TEST_ASSERT_EQUAL_MEMORY(&expected, &untouched, sizeof(untouched));
}

void test_update_without_match_event_reads_nothing(void)
{
    write_rx(GGA_STANDALONE);
    write_rx(RMC_VALID);
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, dev_gnss_update(&gnss));
    TEST_ASSERT_FALSE(dev_gnss_is_sample_ready(&gnss));

    fake.receive_cb(ULS_STATUS_OK, fake.receive_user_data);
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, dev_gnss_update(&gnss));
    TEST_ASSERT_TRUE(dev_gnss_is_sample_ready(&gnss));
}

void test_sentence_split_across_updates(void)
{
    const size_t split = 20;
    char first_part[32] = {0};
    memcpy(first_part, RMC_VALID, split);

    // The GGA's newline raises the event while the RMC has only partly arrived
    write_rx(GGA_STANDALONE);
    receive_and_update(first_part);
    TEST_ASSERT_FALSE(dev_gnss_is_sample_ready(&gnss));

    receive_and_update(&RMC_VALID[split]);
    TEST_ASSERT_TRUE(dev_gnss_is_sample_ready(&gnss));
}

void test_sentence_wrapping_buffer_end(void)
{
    // Move the write and read positions to just before the end of the buffer
    while (fake.write_index != fake.rx_length - 20U) {
        write_rx(" ");
    }
    receive_and_update("\n");

    receive_and_update(GGA_STANDALONE);
    receive_and_update(RMC_VALID);

    struct dev_gnss_sample sample;
    get_sample(&sample);
    assert_double_within(DEGREE_TOLERANCE, LATITUDE, sample.latitude);
}

void test_receive_error_restarts_reception(void)
{
    write_rx(GGA_STANDALONE);
    fake.position_status = ULS_STATUS_ERROR;
    fake.receive_cb(ULS_STATUS_ERROR, fake.receive_user_data);
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_ERROR, dev_gnss_update(&gnss));
    TEST_ASSERT_EQUAL_INT(2, fake.receive_starts);

    receive_and_update(GGA_STANDALONE);
    receive_and_update(RMC_VALID);
    TEST_ASSERT_TRUE(dev_gnss_is_sample_ready(&gnss));
}

void test_send_corrections_uses_correction_uart(void)
{
    const uint8_t rtcm[] = {0xD3, 0x00, 0x02, 0x3E, 0xD0, 0x12, 0x34, 0x56};

    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, dev_gnss_send_corrections(&gnss, rtcm, sizeof(rtcm)));
    TEST_ASSERT_EQUAL_PTR(&correction_uart, fake.transmit_uart);
    TEST_ASSERT_EQUAL_UINT16(sizeof(rtcm), fake.transmit_length);
    TEST_ASSERT_EQUAL_MEMORY(rtcm, fake.transmitted, sizeof(rtcm));

    fake.transmit_status = ULS_STATUS_TIMEOUT;
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_TIMEOUT, dev_gnss_send_corrections(&gnss, rtcm, sizeof(rtcm)));
}

void test_reset_pulses_reset_pin_and_clears_sample(void)
{
    receive_and_update(GGA_STANDALONE);
    receive_and_update(RMC_VALID);

    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, dev_gnss_reset(&gnss));
    TEST_ASSERT_EQUAL_INT(2, fake.reset_write_count);
    TEST_ASSERT_EQUAL_INT(IO_GPIO_STATE_RESET, fake.reset_writes[0]);
    TEST_ASSERT_EQUAL_INT(IO_GPIO_STATE_SET, fake.reset_writes[1]);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(100, fake.delay_ms);
    TEST_ASSERT_FALSE(dev_gnss_is_sample_ready(&gnss));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_gga_then_rmc_produces_sample);
    RUN_TEST(test_rmc_then_gga_produces_sample);
    RUN_TEST(test_gga_fix_quality_maps_to_fix);
    RUN_TEST(test_rmc_void_forces_no_fix);
    RUN_TEST(test_checksum_failure_drops_partial_epoch);
    RUN_TEST(test_get_sample_clears_ready);
    RUN_TEST(test_update_without_match_event_reads_nothing);
    RUN_TEST(test_sentence_split_across_updates);
    RUN_TEST(test_sentence_wrapping_buffer_end);
    RUN_TEST(test_receive_error_restarts_reception);
    RUN_TEST(test_send_corrections_uses_correction_uart);
    RUN_TEST(test_reset_pulses_reset_pin_and_clears_sample);
    return UNITY_END();
}
