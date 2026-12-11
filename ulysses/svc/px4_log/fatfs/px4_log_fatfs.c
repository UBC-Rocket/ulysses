#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "bsp_driver_sd.h"
#include "fatfs.h"

#include "ulysses/lib/log.h"

#include "px4_log/fatfs/px4_log_fatfs.h"

#define PX4_LOG_SUBDIRECTORY "LOGS"
#define PX4_LOG_FILENAME_LENGTH (12)
#define PX4_LOG_MAX_FILE_INDEX (99999)
#define PX4_LOG_DIRECTORY_PATH_CAPACITY (sizeof(SDPath) + sizeof(PX4_LOG_SUBDIRECTORY))
#define PX4_LOG_FILE_PATH_CAPACITY (PX4_LOG_DIRECTORY_PATH_CAPACITY + 1 + PX4_LOG_FILENAME_LENGTH)

static char to_upper_ascii(char character)
{
    if (character >= 'a' && character <= 'z') {
        character -= ('a' - 'A');
    }
    return character;
}

static bool format_filename(uint32_t index, char *buffer)
{
    bool ok = index <= PX4_LOG_MAX_FILE_INDEX;
    if (ok) {
        buffer[0] = 'L';
        buffer[1] = 'O';
        buffer[2] = 'G';

        uint32_t remaining = index;
        for (int i = 7; i >= 3; i--) {
            buffer[i] = '0' + (remaining % 10);
            remaining /= 10;
        }

        buffer[8] = '.';
        buffer[9] = 'U';
        buffer[10] = 'L';
        buffer[11] = 'G';
        buffer[12] = '\0';
    }
    return ok;
}

static bool parse_filename(const char *name, uint32_t *index)
{
    bool ok = strlen(name) == PX4_LOG_FILENAME_LENGTH;
    if (ok) {
        ok = to_upper_ascii(name[0]) == 'L' && to_upper_ascii(name[1]) == 'O' &&
             to_upper_ascii(name[2]) == 'G' && name[8] == '.' && to_upper_ascii(name[9]) == 'U' &&
             to_upper_ascii(name[10]) == 'L' && to_upper_ascii(name[11]) == 'G';
    }

    uint32_t value = 0;
    for (uint32_t i = 3; i < 8 && ok; i++) {
        if (name[i] < '0' || name[i] > '9') {
            ok = false;
        } else {
            value = value * 10 + (name[i] - '0');
        }
    }

    if (ok) {
        *index = value;
    }
    return ok;
}

static uint32_t build_directory_path(char *buffer)
{
    uint32_t drive_length = strlen(SDPath);
    memcpy(buffer, SDPath, drive_length);
    memcpy(buffer + drive_length, PX4_LOG_SUBDIRECTORY, sizeof(PX4_LOG_SUBDIRECTORY));
    return drive_length + sizeof(PX4_LOG_SUBDIRECTORY) - 1;
}

static enum uls_status map_fresult(FRESULT result)
{
    enum uls_status status = ULS_STATUS_ERROR;
    switch (result) {
    case FR_OK:
        status = ULS_STATUS_OK;
        break;
    case FR_NOT_READY:
    case FR_NO_FILESYSTEM:
        status = ULS_STATUS_NOT_READY;
        break;
    case FR_TIMEOUT:
        status = ULS_STATUS_TIMEOUT;
        break;
    case FR_LOCKED:
        status = ULS_STATUS_BUSY;
        break;
    default:
        break;
    }
    return status;
}

static enum uls_status find_next_index(const char *directory_path, uint32_t *next_index)
{
    DIR directory;
    FRESULT result = f_opendir(&directory, directory_path);
    enum uls_status status = map_fresult(result);

    if (status == ULS_STATUS_OK) {
        bool found = false;
        uint32_t max_index = 0;
        FILINFO file_info;

        for (;;) {
            result = f_readdir(&directory, &file_info);
            if (result != FR_OK || file_info.fname[0] == '\0') {
                break;
            }

            uint32_t index = 0;
            if (parse_filename(file_info.fname, &index)) {
                if (!found || index > max_index) {
                    found = true;
                    max_index = index;
                }
            }
        }

        (void)f_closedir(&directory);

        status = map_fresult(result);
        if (status == ULS_STATUS_OK) {
            *next_index = found ? (max_index + 1) : 0;
        }
    }

    return status;
}

static enum uls_status fatfs_open_next(void *context)
{
    (void)context;

    enum uls_status status = ULS_STATUS_OK;
    bool mounted = false;
    char path[PX4_LOG_FILE_PATH_CAPACITY];
    uint32_t directory_length = 0;
    uint32_t next_index = 0;

    if (BSP_SD_IsDetected() != SD_PRESENT || retSD != 0) {
        status = ULS_STATUS_NOT_READY;
    }

    if (status == ULS_STATUS_OK) {
        // Re-link the driver so FatFs clears disk.is_initialized and re-runs BSP_SD_Init()
        // on a newly inserted (hot-swapped) SD card.
        (void)FATFS_UnLinkDriver(SDPath);
        retSD = FATFS_LinkDriver(&SD_Driver, SDPath);
        if (retSD != 0) {
            LOG_ERR("px4_log: FATFS_LinkDriver failed (%u)", retSD);
            status = ULS_STATUS_ERROR;
        }
    }

    if (status == ULS_STATUS_OK) {
        mounted = true;
        FRESULT result = f_mount(&SDFatFS, SDPath, 1);
        if (result != FR_OK) {
            LOG_ERR("px4_log: f_mount failed (%d)", result);
            status = map_fresult(result);
        }
    }

    if (status == ULS_STATUS_OK) {
        directory_length = build_directory_path(path);
        FRESULT result = f_mkdir(path);
        if (result != FR_OK && result != FR_EXIST) {
            LOG_ERR("px4_log: f_mkdir %s failed (%d)", path, result);
            status = map_fresult(result);
        }
    }

    if (status == ULS_STATUS_OK) {
        status = find_next_index(path, &next_index);
    }

    if (status == ULS_STATUS_OK) {
        path[directory_length] = '/';
        if (!format_filename(next_index, path + directory_length + 1)) {
            LOG_ERR("px4_log: log file index exhausted");
            status = ULS_STATUS_NO_SPACE;
        }
    }

    if (status == ULS_STATUS_OK) {
        FRESULT result = f_open(&SDFile, path, FA_CREATE_NEW | FA_WRITE);
        if (result != FR_OK) {
            LOG_ERR("px4_log: f_open %s failed (%d)", path, result);
            status = map_fresult(result);
        }
    }

    if (status == ULS_STATUS_OK) {
        LOG_INF("px4_log: opened %s", path);
    } else if (mounted) {
        (void)f_mount(NULL, SDPath, 0);
    }

    return status;
}

static enum uls_status fatfs_write(void *context, const uint8_t *buffer, uint32_t length)
{
    (void)context;

    enum uls_status status = ULS_STATUS_OK;
    if (BSP_SD_IsDetected() != SD_PRESENT) {
        status = ULS_STATUS_NOT_READY;
    }

    if (status == ULS_STATUS_OK) {
        UINT written = 0;
        FRESULT result = f_write(&SDFile, buffer, length, &written);
        if (result != FR_OK) {
            status = map_fresult(result);
        } else if (written != length) {
            status = ULS_STATUS_NO_SPACE;
        }
    }

    return status;
}

static enum uls_status fatfs_sync(void *context)
{
    (void)context;

    enum uls_status status = ULS_STATUS_OK;
    if (BSP_SD_IsDetected() != SD_PRESENT) {
        status = ULS_STATUS_NOT_READY;
    }

    if (status == ULS_STATUS_OK) {
        status = map_fresult(f_sync(&SDFile));
    }

    return status;
}

static enum uls_status fatfs_close(void *context)
{
    (void)context;

    enum uls_status status = ULS_STATUS_OK;
    if (BSP_SD_IsDetected() == SD_PRESENT) {
        FRESULT result = f_close(&SDFile);
        if (result != FR_OK) {
            status = map_fresult(result);
        }
    } else {
        status = ULS_STATUS_NOT_READY;
    }

    (void)f_mount(NULL, SDPath, 0);
    return status;
}

static const struct px4_log_storage_ops fatfs_storage_ops = {
    .open_next = fatfs_open_next,
    .write = fatfs_write,
    .sync = fatfs_sync,
    .close = fatfs_close,
};

void px4_log_fatfs_init(px4_log_t *log, const struct px4_log_config *config)
{
    px4_log_core_init(log, config, &fatfs_storage_ops, NULL);
}
