#ifndef ULYSSES_SVC_PX4_LOG_FATFS_PX4_LOG_FATFS_H
#define ULYSSES_SVC_PX4_LOG_FATFS_PX4_LOG_FATFS_H

#include "px4_log/px4_log.h"

/**
 * @brief Initializes a px4_log_t instance backed by the CM4 FatFs SD card driver
 *
 * Only one FatFs-backed instance may be active at a time.
 */
void px4_log_fatfs_init(px4_log_t *log, const struct px4_log_config *config);

#endif // ULYSSES_SVC_PX4_LOG_FATFS_PX4_LOG_FATFS_H
