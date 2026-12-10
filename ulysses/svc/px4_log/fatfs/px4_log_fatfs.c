#include <stddef.h>
#include <string.h>

#include "bsp_driver_sd.h"
#include "fatfs.h"

#include "ulysses/lib/assert.h"
#include "ulysses/lib/log.h"

#include "px4_log/fatfs/px4_log_fatfs.h"

#define PX4_LOG_SUBDIR "LOGS"
#define PX4_LOG_FILENAME_LENGTH (12)
#define PX4_LOG_MAX_FILE_INDEX (99999)
#define PX4_LOG_DIR_PATH_CAPACITY (sizeof(SDPath) + sizeof(PX4_LOG_SUBDIR))
#define PX4_LOG_FILE_PATH_CAPACITY (PX4_LOG_DIR_PATH_CAPACITY + 1 + PX4_LOG_FILENAME_LENGTH)

static char to_upper_ascii(char ch)
{
    if (ch >= 'a' && ch <= 'z') {
        return ch - ('a' - 'A');
    }
    return ch;
}

static bool format_filename(uint32_t index, char *buf)
{
    if (index > PX4_LOG_MAX_FILE_INDEX) {
        return false;
    }

    buf[0] = 'L';
    buf[1] = 'O';
    buf[2] = 'G';

    uint32_t rem = index;
    for (int i = 7; i >= 3; i--) {
        buf[i] = '0' + (rem % 10);
        rem /= 10;
    }

    buf[8] = '.';
    buf[9] = 'U';
    buf[10] = 'L';
    buf[11] = 'G';
    buf[12] = '\0';
    return true;
}

static bool parse_filename(const char *name, uint32_t *index)
{
    if (strlen(name) != PX4_LOG_FILENAME_LENGTH) {
        return false;
    }

    if (to_upper_ascii(name[0]) != 'L' || to_upper_ascii(name[1]) != 'O' ||
        to_upper_ascii(name[2]) != 'G' || name[8] != '.' || to_upper_ascii(name[9]) != 'U' ||
        to_upper_ascii(name[10]) != 'L' || to_upper_ascii(name[11]) != 'G') {
        return false;
    }

    uint32_t value = 0;
    for (uint32_t i = 3; i < 8; i++) {
        if (name[i] < '0' || name[i] > '9') {
            return false;
        }
        value = value * 10 + (name[i] - '0');
    }

    *index = value;
    return true;
}

static uint32_t build_dir_path(char *buf)
{
    uint32_t drive_len = strlen(SDPath);
    memcpy(buf, SDPath, drive_len);
    memcpy(buf + drive_len, PX4_LOG_SUBDIR, sizeof(PX4_LOG_SUBDIR));
    return drive_len + sizeof(PX4_LOG_SUBDIR) - 1;
}

static enum uls_status map_fresult(FRESULT res)
{
    switch (res) {
    case FR_OK:
        return ULS_STATUS_OK;
    case FR_NOT_READY:
    case FR_NO_FILESYSTEM:
        return ULS_STATUS_NOT_READY;
    case FR_TIMEOUT:
        return ULS_STATUS_TIMEOUT;
    case FR_LOCKED:
        return ULS_STATUS_BUSY;
    default:
        return ULS_STATUS_ERROR;
    }
}

static enum uls_status find_next_index(const char *dir_path, uint32_t *next_index)
{
    DIR dir;
    FRESULT res = f_opendir(&dir, dir_path);
    if (res != FR_OK) {
        return map_fresult(res);
    }

    bool found = false;
    uint32_t max_index = 0;
    FILINFO fno;

    for (;;) {
        res = f_readdir(&dir, &fno);
        if (res != FR_OK || fno.fname[0] == '\0') {
            break;
        }

        uint32_t index = 0;
        if (parse_filename(fno.fname, &index)) {
            if (!found || index > max_index) {
                found = true;
                max_index = index;
            }
        }
    }

    (void)f_closedir(&dir);

    if (res != FR_OK) {
        return map_fresult(res);
    }

    *next_index = found ? (max_index + 1) : 0;
    return ULS_STATUS_OK;
}

static enum uls_status fatfs_open_next(void *ctx)
{
    struct px4_log_fatfs_data *data = ctx;

    if (BSP_SD_IsDetected() != SD_PRESENT || retSD != 0) {
        return ULS_STATUS_NOT_READY;
    }

    FRESULT res = f_mount(&SDFatFS, SDPath, 1);
    if (res != FR_OK) {
        LOG_ERR("px4_log: f_mount failed (%d)", res);
        return map_fresult(res);
    }

    char path[PX4_LOG_FILE_PATH_CAPACITY];
    uint32_t dir_len = build_dir_path(path);

    res = f_mkdir(path);
    if (res != FR_OK && res != FR_EXIST) {
        LOG_ERR("px4_log: f_mkdir %s failed (%d)", path, res);
        (void)f_mount(NULL, SDPath, 0);
        return map_fresult(res);
    }

    uint32_t next_index = 0;
    enum uls_status status = find_next_index(path, &next_index);
    if (status != ULS_STATUS_OK) {
        (void)f_mount(NULL, SDPath, 0);
        return status;
    }

    path[dir_len] = '/';
    if (!format_filename(next_index, path + dir_len + 1)) {
        LOG_ERR("px4_log: log file index exhausted");
        (void)f_mount(NULL, SDPath, 0);
        return ULS_STATUS_NO_SPACE;
    }

    res = f_open(&data->file, path, FA_CREATE_NEW | FA_WRITE);
    if (res != FR_OK) {
        LOG_ERR("px4_log: f_open %s failed (%d)", path, res);
        (void)f_mount(NULL, SDPath, 0);
        return map_fresult(res);
    }

    data->file_open = true;
    LOG_INF("px4_log: opened %s", path);
    return ULS_STATUS_OK;
}

static enum uls_status fatfs_write(void *ctx, const uint8_t *buf, uint32_t length)
{
    struct px4_log_fatfs_data *data = ctx;

    UINT written = 0;
    FRESULT res = f_write(&data->file, buf, length, &written);
    if (res != FR_OK) {
        return map_fresult(res);
    }
    if (written != length) {
        return ULS_STATUS_NO_SPACE;
    }

    return ULS_STATUS_OK;
}

static enum uls_status fatfs_sync(void *ctx)
{
    struct px4_log_fatfs_data *data = ctx;

    FRESULT res = f_sync(&data->file);
    if (res != FR_OK) {
        return map_fresult(res);
    }

    return ULS_STATUS_OK;
}

static enum uls_status fatfs_close(void *ctx)
{
    struct px4_log_fatfs_data *data = ctx;

    enum uls_status status = ULS_STATUS_OK;
    if (data->file_open) {
        FRESULT res = f_close(&data->file);
        data->file_open = false;
        if (res != FR_OK) {
            status = map_fresult(res);
        }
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

void px4_log_fatfs_init(px4_log_t *log, const struct px4_log_fatfs_config *config,
                        struct px4_log_fatfs_data *data)
{
    ULYSSES_ASSERT(config != NULL, "px4_log FatFs config must not be NULL");
    ULYSSES_ASSERT(data != NULL, "px4_log FatFs data must not be NULL");

    memset(data, 0, sizeof(*data));

    struct px4_log_config core_config = {
        .storage = {.ctx = data, .ops = &fatfs_storage_ops},
        .hw_version = config->hw_version,
        .sync_interval_ms = config->sync_interval_ms,
    };
    px4_log_core_init(log, &core_config);
}
