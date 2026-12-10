#ifndef ULYSSES_SVC_PX4_LOG_PX4_LOG_FATFS_H
#define ULYSSES_SVC_PX4_LOG_PX4_LOG_FATFS_H

#include <stdbool.h>

#include "ff.h"

#include "px4_log/px4_log.h"

/** @brief FatFs storage backend state for CM4 SD card logging */
struct px4_log_fatfs_data {
    FIL file;
    bool mounted;
    bool file_open;
};

/** @brief Binds a px4_log_storage handle to the CM4 FatFs SD card backend */
void px4_log_fatfs_init(struct px4_log_storage *storage, struct px4_log_fatfs_data *data);

#endif // ULYSSES_SVC_PX4_LOG_PX4_LOG_FATFS_H
