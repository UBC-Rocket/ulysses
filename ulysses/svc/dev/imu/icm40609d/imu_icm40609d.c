#include "imu_icm40609d.h"
#include "dev/imu/imu.h"
#include "ulysses/lib/conversion.h"
#include "ulysses/io/delay.h"
#include "ulysses/io/spi.h"
#include "ulysses/status.h"
#include "ulysses/lib/assert.h"
#include "ulysses/lib/math.h"
#include "ulysses/svc/dev/imu.h"

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdatomic.h>

// SPI read/write macros
#define SPI_READ(reg) ((reg) | 0x80U)
#define SPI_WRITE(reg) ((reg) & 0x7FU)

// ICM40609D specific constants
#define ICM_WHO_AM_I_VALUE (0x3BU)
#define ICM_TIMEOUT_MS (10U)
#define ICM_STARTUP_DELAY_MS (50U)
#define ICM_RAW_MIN_VALID (-32766)
#define ICM_EN_TEST_MODE_MASK (0x03U << 6)
#define ICM_EN_TEST_MODE_NORMAL (0x01U << 6)

// Measurement conversion constants
#define ICM_ACCEL_MAX_FSR_G (32.0f)
#define ICM_GYRO_MAX_FSR_DPS (2000.0f)
#define ICM_RAW_HALF_RANGE (32768.0f)

// Register addresses
#define ICM_REG_DEVICE_CONFIG (0x11U)
#define ICM_REG_ACCEL_DATA_X1 (0x1FU)
#define ICM_REG_INT_STATUS (0x2DU)
#define ICM_REG_PWR_MGMT0 (0x4EU)
#define ICM_REG_GYRO_CONFIG0 (0x4FU)
#define ICM_REG_ACCEL_CONFIG0 (0x50U)
#define ICM_REG_WHO_AM_I (0x75U)
#define ICM_REG_INTF_CONFIG1 (0x4DU)

// Sensor configuration values
#define ICM_FSR_SHIFT (5U)
#define ICM_FSR_MASK (0x07U << ICM_FSR_SHIFT)
#define ICM_ODR_MASK (0x0FU)
#define ICM_FSR_ODR_MASK (ICM_FSR_MASK | ICM_ODR_MASK)

// Power management configuration values
#define ICM_PWR_MGMT0_MASK (0x2FU)
// Temperature sensor
#define ICM_TEMP_ENABLE (0x00U << 5)
#define ICM_TEMP_DISABLE (0x01U << 5)
// Gyroscope power mode
#define ICM_GYRO_MODE_OFF (0x00U << 2)
#define ICM_GYRO_MODE_STANDBY (0x01U << 2)
#define ICM_GYRO_MODE_LN (0x03U << 2)
// Accelerometer power mode
#define ICM_ACCEL_MODE_OFF (0x00U << 0)
#define ICM_ACCEL_MODE_LP (0x02U << 0)
#define ICM_ACCEL_MODE_LN (0x03U << 0)

// =====================================================

// Measurement read command
static const uint8_t sample_tx[ICM_TRANSFER_LEN] = {SPI_READ(ICM_REG_ACCEL_DATA_X1)};

static const uint8_t who_am_i_tx[2] = {SPI_READ(ICM_REG_WHO_AM_I), 0x00U};

static const uint8_t accel_config_tx[2] = {SPI_READ(ICM_REG_ACCEL_CONFIG0), 0x00U};

static const uint8_t gyro_config_tx[2] = {SPI_READ(ICM_REG_GYRO_CONFIG0), 0x00U};

static const uint8_t pwr_mgmt_tx[2] = {SPI_READ(ICM_REG_PWR_MGMT0), 0x00U};

static const uint8_t intf_config1_tx[2] = {SPI_READ(ICM_REG_INTF_CONFIG1), 0x00U};

// =====================================================

// Private helper functions

// Single register access
static enum uls_status read_reg(io_spi_dev_t *spi, const uint8_t *tx, uint8_t *rx)
{
    ULYSSES_ASSERT(tx != NULL, "Invalid TX buffer");
    ULYSSES_ASSERT(rx != NULL, "Invalid RX buffer");

    return io_spi_transfer(spi, tx, rx, 2, ICM_TIMEOUT_MS);
}

static enum uls_status write_reg(io_spi_dev_t *spi, uint8_t reg, uint8_t data)
{
    uint8_t tx[2] = {SPI_WRITE(reg), data};

    return io_spi_transmit(spi, tx, 2, ICM_TIMEOUT_MS);
}

static enum uls_status verify_reg(io_spi_dev_t *spi, const uint8_t *tx, uint8_t expected_value,
                                  uint8_t mask)
{
    uint8_t rx[2];

    enum uls_status status = read_reg(spi, tx, rx);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    uint8_t actual_value = rx[1];

    if ((expected_value & mask) != (actual_value & mask)) {
        return ULS_STATUS_ERROR;
    }

    return ULS_STATUS_OK;
}

static enum uls_status configure_reg(io_spi_dev_t *spi, const uint8_t *read_tx, uint8_t value,
                                     uint8_t mask)
{
    ULYSSES_ASSERT(read_tx != NULL, "Invalid TX buffer");

    enum uls_status status = write_reg(spi, SPI_WRITE(read_tx[0]), value);

    if (status != ULS_STATUS_OK) {
        return status;
    }

    return verify_reg(spi, read_tx, value, mask);
}

static enum uls_status configure_interface(io_spi_dev_t *spi)
{
    uint8_t rx[2];

    enum uls_status status = read_reg(spi, intf_config1_tx, rx);

    if (status != ULS_STATUS_OK) {
        return status;
    }

    uint8_t value = (rx[1] & ~ICM_EN_TEST_MODE_MASK) | ICM_EN_TEST_MODE_NORMAL;

    return configure_reg(spi, intf_config1_tx, value, ICM_EN_TEST_MODE_MASK);
}

// Check for identity, and functionality of read_reg()
static enum uls_status verify_identity(io_spi_dev_t *spi)
{
    return verify_reg(spi, who_am_i_tx, ICM_WHO_AM_I_VALUE, 0xFFU);
}

// Reset the device
static enum uls_status reset_device(io_spi_dev_t *spi)
{
    enum uls_status status = write_reg(spi, ICM_REG_DEVICE_CONFIG, 0x01U);

    if (status != ULS_STATUS_OK) {
        return status;
    }

    io_spin_delay_ms(1);

    return ULS_STATUS_OK;
}

static int16_t combine_bytes(uint8_t high, uint8_t low)
{
    uint16_t result = (uint16_t)high << 8;
    result |= low;

    return (int16_t)result;
}

static void init_scale(const struct dev_imu_icm40609d_config *config,
                       struct dev_imu_icm40609d_data *data)
{
    float accel_fsr_g = ICM_ACCEL_MAX_FSR_G / (1U << config->accel_fsr); // Full scale range in g
    float gyro_fsr_dps =
        ICM_GYRO_MAX_FSR_DPS / (1U << config->gyro_fsr); // Full scale range in degrees per second

    data->accel_scale = accel_fsr_g * GRAVITY_MPS2 / ICM_RAW_HALF_RANGE;
    data->gyro_scale = deg_to_rad(gyro_fsr_dps) / ICM_RAW_HALF_RANGE;
}

// Data parsing
static enum uls_status parse_sample(const struct dev_imu_icm40609d_data *data,
                                    const uint8_t *payload, struct dev_imu_sample *sample)
{
    struct dev_imu_sample temp_sample;

    for (size_t i = 0; i < 3; i++) {

        // Combine bytes and check for invalid readings
        int16_t raw_accel = combine_bytes(payload[2 * i], payload[2 * i + 1]);
        int16_t raw_gyro = combine_bytes(payload[2 * i + 6], payload[2 * i + 7]);
        if (raw_accel < ICM_RAW_MIN_VALID || raw_gyro < ICM_RAW_MIN_VALID) {
            return ULS_STATUS_ERROR;
        }

        temp_sample.accel_m_s2[i] = raw_accel * data->accel_scale;

        temp_sample.gyro_rad_s[i] = raw_gyro * data->gyro_scale;
    }

    *sample = temp_sample;
    return ULS_STATUS_OK;
}

// Blocking read
static enum uls_status icm40609d_read(dev_imu_t *imu, struct dev_imu_sample *sample)
{
    const struct dev_imu_icm40609d_config *config = imu->config;
    struct dev_imu_icm40609d_data *data = imu->data;

    // Acquire ownership atomically
    if (atomic_exchange(&data->busy, true)) {
        return ULS_STATUS_BUSY;
    }

    // Read measurement registers
    enum uls_status status =
        io_spi_transfer(config->spi, sample_tx, data->rx_data, ICM_TRANSFER_LEN, ICM_TIMEOUT_MS);

    // Parse the raw data into physical units if read was successful
    if (status == ULS_STATUS_OK) {
        status = parse_sample(data, &data->rx_data[1], sample);
    }

    // Release ownership regardless of read success or failure
    atomic_store(&data->busy, false);

    return status;
}

static void spi_read_callback(enum uls_status status, void *user_data)
{
    dev_imu_t *imu = user_data;
    struct dev_imu_icm40609d_data *data = imu->data;

    dev_imu_cb_t cb = data->cb;
    void *cb_user_data = data->cb_user_data;

    // Parse sample
    if (status == ULS_STATUS_OK) {
        status = parse_sample(data, &data->rx_data[1], data->sample);
    }

    // Clear callback
    data->cb = NULL;
    data->cb_user_data = NULL;
    data->sample = NULL;

    // Release ownership atomically
    atomic_store(&data->busy, false);

    // Notify caller
    cb(status, cb_user_data);
}

// Non-blocking read
static enum uls_status icm40609d_read_async(dev_imu_t *imu, struct dev_imu_sample *sample,
                                            dev_imu_cb_t cb, void *user_data)
{
    const struct dev_imu_icm40609d_config *config = imu->config;
    struct dev_imu_icm40609d_data *data = imu->data;

    // Acquire ownership atomically
    if (atomic_exchange(&data->busy, true)) {
        return ULS_STATUS_BUSY;
    }

    // Store callback and user data
    data->sample = sample;
    data->cb = cb;
    data->cb_user_data = user_data;

    // Start async SPI transfer
    enum uls_status status = io_spi_transfer_it(config->spi, sample_tx, data->rx_data,
                                                ICM_TRANSFER_LEN, spi_read_callback, imu);

    // Error handler
    if (status != ULS_STATUS_OK) {
        // Clear up
        data->cb = NULL;
        data->cb_user_data = NULL;
        data->sample = NULL;

        // Release ownership atomically
        atomic_store(&data->busy, false);
    }

    return status;
}

// ======================================================

// Operation table

static const struct dev_imu_ops icm40609d_ops = {
    .read = icm40609d_read,
    .read_async = icm40609d_read_async,
};

// ======================================================

// Public API
enum uls_status dev_imu_icm40609d_init(dev_imu_t *imu,
                                       const struct dev_imu_icm40609d_config *config,
                                       struct dev_imu_icm40609d_data *data)
{
    ULYSSES_ASSERT(imu != NULL, "Invalid IMU instance");
    ULYSSES_ASSERT(config != NULL, "Invalid config");
    ULYSSES_ASSERT(config->spi != NULL, "Invalid SPI device");
    ULYSSES_ASSERT(data != NULL, "Invalid data buffer");

    ULYSSES_ASSERT((unsigned)config->accel_fsr <= ICM_ACCEL_FSR_4G,
                   "Invalid accelerometer full scale range");
    ULYSSES_ASSERT((unsigned)config->gyro_fsr <= ICM_GYRO_FSR_15_625DPS,
                   "Invalid gyroscope full scale range");
    ULYSSES_ASSERT(
        ((unsigned)config->odr >= ICM_ODR_32KHZ && (unsigned)config->odr <= ICM_ODR_12_5HZ) ||
            config->odr == ICM_ODR_500HZ,
        "Invalid output data rate");

    // Software initialization
    imu->config = config;
    imu->data = data;
    imu->ops = NULL;

    atomic_init(&data->busy, false);
    data->cb = NULL;
    data->cb_user_data = NULL;
    data->sample = NULL;

    // Hardware initialization
    enum uls_status status = reset_device(config->spi);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    status = verify_identity(config->spi);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    status = configure_interface(config->spi);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    // Configure accelerometer FSR and ODR
    uint8_t accel_config = (config->accel_fsr << ICM_FSR_SHIFT) | config->odr;
    status = configure_reg(config->spi, accel_config_tx, accel_config, ICM_FSR_ODR_MASK);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    // Configure gyroscope FSR and ODR
    uint8_t gyro_config = (config->gyro_fsr << ICM_FSR_SHIFT) | config->odr;
    status = configure_reg(config->spi, gyro_config_tx, gyro_config, ICM_FSR_ODR_MASK);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    // Power management configruation: Temp enable, LN mode for both gyro and accel
    uint8_t pwr_config = ICM_TEMP_ENABLE | ICM_GYRO_MODE_LN | ICM_ACCEL_MODE_LN;
    status = write_reg(config->spi, ICM_REG_PWR_MGMT0, pwr_config);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    io_spin_delay_ms(ICM_STARTUP_DELAY_MS);

    status = verify_reg(config->spi, pwr_mgmt_tx, pwr_config, ICM_PWR_MGMT0_MASK);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    // Initialize scale factors for converting raw readings to physical units
    init_scale(config, data);

    // Install device operations
    imu->ops = &icm40609d_ops;

    return ULS_STATUS_OK;
}
