#include <stddef.h>
#include <string.h>

#include "bsp_driver_sd.h"
#include "fatfs.h"

#include "ulysses/lib/assert.h"
#include "ulysses/lib/log.h"

#include "px4_log/px4_log_fatfs.h"

#define PX4_LOG_DIR "0:/LOGS"
#define PX4_LOG_DIR_PREFIX "0:/LOGS/"
#define PX4_LOG_DIR_PREFIX_LEN (8)
#define PX4_LOG_PATH_CAPACITY (PX4_LOG_DIR_PREFIX_LEN + PX4_LOG_FILENAME_CAPACITY)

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

static enum uls_status ensure_mounted(struct px4_log_fatfs_data *data)
{
    if (BSP_SD_IsDetected() != SD_PRESENT || retSD != 0) {
        data->mounted = false;
        return ULS_STATUS_NOT_READY;
    }

    if (data->mounted) {
        return ULS_STATUS_OK;
    }

    FRESULT res = f_mount(&SDFatFS, SDPath, 1);
    if (res != FR_OK) {
        LOG_ERR("px4_log: f_mount failed (%d)", res);
        return map_fresult(res);
    }

    res = f_mkdir(PX4_LOG_DIR);
    if (res != FR_OK && res != FR_EXIST) {
        LOG_ERR("px4_log: f_mkdir %s failed (%d)", PX4_LOG_DIR, res);
        return map_fresult(res);
    }

    data->mounted = true;
    return ULS_STATUS_OK;
}

static enum uls_status find_next_index(uint32_t *next_index)
{
    DIR dir;
    FRESULT res = f_opendir(&dir, PX4_LOG_DIR);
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
        if ((fno.fattrib & AM_DIR) != 0) {
            continue;
        }

        uint32_t index = 0;
        if (px4_log_parse_filename(fno.fname, &index)) {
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

    enum uls_status status = ensure_mounted(data);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    uint32_t next_index = 0;
    status = find_next_index(&next_index);
    if (status != ULS_STATUS_OK) {
        data->mounted = false;
        return status;
    }

    char path[PX4_LOG_PATH_CAPACITY];
    memcpy(path, PX4_LOG_DIR_PREFIX, PX4_LOG_DIR_PREFIX_LEN);
    if (!px4_log_format_filename(next_index, path + PX4_LOG_DIR_PREFIX_LEN,
                                 PX4_LOG_FILENAME_CAPACITY)) {
        LOG_ERR("px4_log: log file index exhausted");
        return ULS_STATUS_NO_SPACE;
    }

    FRESULT res = f_open(&data->file, path, FA_CREATE_NEW | FA_WRITE);
    if (res != FR_OK) {
        LOG_ERR("px4_log: f_open %s failed (%d)", path, res);
        data->mounted = false;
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
        data->mounted = false;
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
        data->mounted = false;
        return map_fresult(res);
    }

    return ULS_STATUS_OK;
}

static enum uls_status fatfs_close(void *ctx)
{
    struct px4_log_fatfs_data *data = ctx;

    if (!data->file_open) {
        return ULS_STATUS_OK;
    }

    FRESULT res = f_close(&data->file);
    data->file_open = false;
    if (res != FR_OK) {
        data->mounted = false;
        return map_fresult(res);
    }

    return ULS_STATUS_OK;
}

static const struct px4_log_storage_ops fatfs_storage_ops = {
    .open_next = fatfs_open_next,
    .write = fatfs_write,
    .sync = fatfs_sync,
    .close = fatfs_close,
};

void px4_log_fatfs_init(struct px4_log_storage *storage, struct px4_log_fatfs_data *data)
{
    ULYSSES_ASSERT(storage != NULL, "px4_log storage must not be NULL");
    ULYSSES_ASSERT(data != NULL, "px4_log FatFs data must not be NULL");

    memset(data, 0, sizeof(*data));
    storage->ctx = data;
    storage->ops = &fatfs_storage_ops;
}
