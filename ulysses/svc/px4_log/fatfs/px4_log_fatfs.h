#ifndef ULYSSES_SVC_PX4_LOG_FATFS_PX4_LOG_FATFS_H
#define ULYSSES_SVC_PX4_LOG_FATFS_PX4_LOG_FATFS_H

#include <stdbool.h>
#include <stdint.h>

#include "ff.h"

#include "px4_log/px4_log.h"

/** @brief Configuration for px4_log_fatfs_init() */
struct px4_log_fatfs_config {
    const char *hw_version;    ///< Non-empty hardware version string emitted as ver_hw
    uint32_t sync_interval_ms; ///< Periodic sync interval in ms (0 -> default 1000 ms)
};

/** @brief FatFs storage backend state for CM4 SD card logging */
struct px4_log_fatfs_data {
    FIL file;
    bool file_open;
};

/** @brief Initializes a px4_log_t instance backed by the CM4 FatFs SD card driver */
void px4_log_fatfs_init(px4_log_t *log, const struct px4_log_fatfs_config *config,
                        struct px4_log_fatfs_data *data);

#endif // ULYSSES_SVC_PX4_LOG_FATFS_PX4_LOG_FATFS_H
