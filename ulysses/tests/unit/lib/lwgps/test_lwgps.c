#include "unity.h"

#include <stdint.h>
#include <string.h>

#include "lwgps/lwgps.h"

// 1e-10 degrees is about 0.01 mm, well below the 7th decimal of NMEA minutes
#define DEGREE_TOLERANCE (1e-10)
#define VALUE_TOLERANCE (1e-6)

// 4916.45000 N, 12311.12000 W
#define LATITUDE (49.0 + 16.45 / 60.0)
#define LONGITUDE (-(123.0 + 11.12 / 60.0))

static const char GGA_STANDALONE[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,1,08,0.9,545.4,M,-17.0,M,,*4F\r\n";
static const char GGA_GP_TALKER[] =
    "$GPGGA,123519.00,4916.45000,N,12311.12000,W,1,08,0.9,545.4,M,-17.0,M,,*51\r\n";
static const char GGA_RTK_FIXED[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,4,12,0.5,545.4,M,-17.0,M,1.0,0000*62\r\n";
static const char GGA_RTK_FLOAT[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,5,12,0.5,545.4,M,-17.0,M,2.0,0000*60\r\n";
static const char GGA_BAD_CHECKSUM[] =
    "$GNGGA,123519.00,4916.45000,N,12311.12000,W,4,12,0.5,545.4,M,-17.0,M,1.0,0000*00\r\n";
static const char GGA_HIGH_PRECISION[] =
    "$GNGGA,123519.00,4916.1234567,N,12311.1234567,W,4,12,0.5,545.4,M,-17.0,M,1.0,0000*60\r\n";
static const char RMC_VALID[] =
    "$GNRMC,123519.00,A,4916.45000,N,12311.12000,W,10.000,54.70,011226,,,A,V*1C\r\n";
static const char RMC_VOID[] = "$GNRMC,123519.00,V,,,,,,,011226,,,N,V*12\r\n";

static lwgps_t gps;

static void process(const char *sentence)
{
    lwgps_process(&gps, sentence, strlen(sentence), NULL);
}

// Unity double support is disabled, so compare the difference as a float to keep precision
static void assert_double_within(double delta, double expected, double actual)
{
    TEST_ASSERT_FLOAT_WITHIN((float)delta, 0.0f, (float)(actual - expected));
}

void setUp(void)
{
    lwgps_init(&gps);
}

void tearDown(void)
{
}

void test_gga_standalone_fix(void)
{
    process(GGA_STANDALONE);

    assert_double_within(DEGREE_TOLERANCE, LATITUDE, gps.latitude);
    assert_double_within(DEGREE_TOLERANCE, LONGITUDE, gps.longitude);
    assert_double_within(VALUE_TOLERANCE, 545.4, gps.altitude);
    assert_double_within(VALUE_TOLERANCE, -17.0, gps.geo_sep);
    TEST_ASSERT_EQUAL_UINT8(1, gps.fix);
    TEST_ASSERT_EQUAL_UINT8(8, gps.sats_in_use);
    // with RMC enabled, lwgps takes the time from RMC only
    TEST_ASSERT_EQUAL_UINT8(0, gps.time_valid);
}

void test_rmc_fix(void)
{
    process(RMC_VALID);

    TEST_ASSERT_EQUAL_UINT8(1, gps.is_valid);
    assert_double_within(VALUE_TOLERANCE, 10.0, gps.speed);
    assert_double_within(VALUE_TOLERANCE, 54.7, gps.course);
    TEST_ASSERT_EQUAL_UINT8(12, gps.hours);
    TEST_ASSERT_EQUAL_UINT8(35, gps.minutes);
    TEST_ASSERT_EQUAL_UINT8(19, gps.seconds);
    TEST_ASSERT_EQUAL_UINT8(1, gps.time_valid);
    TEST_ASSERT_EQUAL_UINT8(1, gps.date);
    TEST_ASSERT_EQUAL_UINT8(12, gps.month);
    TEST_ASSERT_EQUAL_UINT8(26, gps.year);
    TEST_ASSERT_EQUAL_UINT8(1, gps.date_valid);
}

void test_rmc_void_is_invalid(void)
{
    process(RMC_VALID);
    process(RMC_VOID);

    TEST_ASSERT_EQUAL_UINT8(0, gps.is_valid);
}

void test_gp_talker_is_parsed(void)
{
    process(GGA_GP_TALKER);

    TEST_ASSERT_EQUAL_UINT8(1, gps.fix);
    assert_double_within(DEGREE_TOLERANCE, LATITUDE, gps.latitude);
}

void test_gga_rtk_fixed_quality(void)
{
    process(GGA_RTK_FIXED);

    TEST_ASSERT_EQUAL_UINT8(4, gps.fix);
    TEST_ASSERT_EQUAL_UINT8(12, gps.sats_in_use);
    assert_double_within(VALUE_TOLERANCE, 1.0, gps.dgps_age);
}

void test_gga_rtk_float_quality(void)
{
    process(GGA_RTK_FLOAT);

    TEST_ASSERT_EQUAL_UINT8(5, gps.fix);
    assert_double_within(VALUE_TOLERANCE, 2.0, gps.dgps_age);
}

void test_bad_checksum_keeps_previous_values(void)
{
    process(GGA_STANDALONE);
    process(GGA_BAD_CHECKSUM);

    TEST_ASSERT_EQUAL_UINT8(1, gps.fix);
    TEST_ASSERT_EQUAL_UINT8(8, gps.sats_in_use);
}

void test_sentence_split_across_calls(void)
{
    // split inside the longitude field
    const size_t split = 35;

    lwgps_process(&gps, GGA_STANDALONE, split, NULL);
    TEST_ASSERT_EQUAL_UINT8(0, gps.fix);

    lwgps_process(&gps, &GGA_STANDALONE[split], strlen(GGA_STANDALONE) - split, NULL);
    TEST_ASSERT_EQUAL_UINT8(1, gps.fix);
    assert_double_within(DEGREE_TOLERANCE, LONGITUDE, gps.longitude);
}

void test_high_precision_longitude_is_truncated(void)
{
    process(GGA_HIGH_PRECISION);

    // latitude 4916.1234567 is 12 characters and fits the 12-character term buffer
    assert_double_within(DEGREE_TOLERANCE, 49.0 + 16.1234567 / 60.0, gps.latitude);
    // longitude 12311.1234567 is 13 characters, so the last digit is dropped (under 0.2 mm)
    assert_double_within(DEGREE_TOLERANCE, -(123.0 + 11.123456 / 60.0), gps.longitude);
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_gga_standalone_fix);
    RUN_TEST(test_rmc_fix);
    RUN_TEST(test_rmc_void_is_invalid);
    RUN_TEST(test_gp_talker_is_parsed);
    RUN_TEST(test_gga_rtk_fixed_quality);
    RUN_TEST(test_gga_rtk_float_quality);
    RUN_TEST(test_bad_checksum_keeps_previous_values);
    RUN_TEST(test_sentence_split_across_calls);
    RUN_TEST(test_high_precision_longitude_is_truncated);

    return UNITY_END();
}
