#include <stddef.h>
#include <string.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/log.h"
#include "ulysses/lib/timestamp.h"

#include "px4_log/px4_log.h"

#define PX4_LOG_SYNC_RECORD_SIZE (11)

static inline void assert_initialized(const px4_log_t *log)
{
    ULYSSES_ASSERT(log != NULL, "px4_log instance must not be NULL");
    ULYSSES_ASSERT(log->storage.ops != NULL, "px4_log must be initialized");
}

static enum uls_status check_logging_state(const px4_log_t *log)
{
    if (log->state == PX4_LOG_STATE_IDLE) {
        return ULS_STATUS_NOT_READY;
    }
    if (log->state == PX4_LOG_STATE_FAULT) {
        return ULS_STATUS_ERROR;
    }
    return ULS_STATUS_OK;
}

static void reset_session(px4_log_t *log)
{
    log->buf_used = 0;
    log->dirty = false;
    log->sub_count = 0;
    log->bytes_since_sync_marker = 0;
    log->last_sync_us = 0;
    log->state = PX4_LOG_STATE_IDLE;
}

static enum uls_status buf_write_cb(const uint8_t *data, uint32_t length, void *user_data)
{
    px4_log_t *log = user_data;
    log->bytes_since_sync_marker += length;

    while (length > 0) {
        uint32_t space = sizeof(log->buf) - log->buf_used;
        uint32_t chunk = length < space ? length : space;
        memcpy(log->buf + log->buf_used, data, chunk);
        log->buf_used += chunk;
        data += chunk;
        length -= chunk;

        if (log->buf_used == sizeof(log->buf)) {
            enum uls_status status =
                log->storage.ops->write(log->storage.ctx, log->buf, sizeof(log->buf));
            log->buf_used = 0;
            if (status != ULS_STATUS_OK) {
                log->state = PX4_LOG_STATE_FAULT;
                LOG_ERR("px4_log: storage write failed (%d)", status);
                return status;
            }
            log->dirty = true;
        }
    }

    return ULS_STATUS_OK;
}

static inline struct ulog_writer make_writer(px4_log_t *log)
{
    return (struct ulog_writer){
        .write = buf_write_cb,
        .user_data = log,
    };
}

static enum uls_status emit_sync_marker(px4_log_t *log)
{
    struct ulog_writer writer = make_writer(log);
    enum uls_status status = ulog_write_sync(&writer);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    log->bytes_since_sync_marker = 0;
    return ULS_STATUS_OK;
}

static enum uls_status maybe_periodic_sync(px4_log_t *log)
{
    uint64_t now_us = timestamp_now_us();
    if (now_us >= log->last_sync_us && (now_us - log->last_sync_us) >= log->sync_interval_us) {
        return px4_log_sync(log);
    }

    if (log->bytes_since_sync_marker >= sizeof(log->buf) - PX4_LOG_SYNC_RECORD_SIZE) {
        return emit_sync_marker(log);
    }

    return ULS_STATUS_OK;
}

void px4_log_core_init(px4_log_t *log, const struct px4_log_config *config)
{
    ULYSSES_ASSERT(log != NULL, "px4_log instance must not be NULL");
    ULYSSES_ASSERT(config != NULL, "px4_log config must not be NULL");
    ULYSSES_ASSERT(config->storage.ops != NULL, "px4_log storage ops must not be NULL");
    ULYSSES_ASSERT(config->storage.ops->open_next != NULL,
                   "px4_log storage open_next must not be NULL");
    ULYSSES_ASSERT(config->storage.ops->write != NULL, "px4_log storage write must not be NULL");
    ULYSSES_ASSERT(config->storage.ops->sync != NULL, "px4_log storage sync must not be NULL");
    ULYSSES_ASSERT(config->storage.ops->close != NULL, "px4_log storage close must not be NULL");
    ULYSSES_ASSERT(config->hw_version != NULL && config->hw_version[0] != '\0',
                   "px4_log hw_version must be a non-empty string");

    uint32_t interval_ms =
        config->sync_interval_ms == 0 ? PX4_LOG_DEFAULT_SYNC_INTERVAL_MS : config->sync_interval_ms;

    log->storage = config->storage;
    log->hw_version = config->hw_version;
    log->sync_interval_us = (uint64_t)interval_ms * 1000;
    reset_session(log);
}

enum uls_status px4_log_start(px4_log_t *log)
{
    assert_initialized(log);

    if (log->state != PX4_LOG_STATE_IDLE) {
        return ULS_STATUS_BUSY;
    }

    enum uls_status status = log->storage.ops->open_next(log->storage.ctx);
    if (status != ULS_STATUS_OK) {
        LOG_ERR("px4_log: failed to open log file (%d)", status);
        return status;
    }

    reset_session(log);

    uint64_t start_us = timestamp_now_us();
    struct ulog_writer writer = make_writer(log);

    status = px4_log_topics_write_preamble(&writer, start_us, log->hw_version);
    if (status != ULS_STATUS_OK) {
        LOG_ERR("px4_log: failed to write preamble (%d)", status);
        (void)log->storage.ops->close(log->storage.ctx);
        reset_session(log);
        return status;
    }

    log->bytes_since_sync_marker = 0;
    log->last_sync_us = start_us;
    log->state = PX4_LOG_STATE_LOGGING;
    return ULS_STATUS_OK;
}

enum uls_status px4_log_sync(px4_log_t *log)
{
    assert_initialized(log);

    enum uls_status state_status = check_logging_state(log);
    if (state_status != ULS_STATUS_OK) {
        return state_status;
    }

    uint32_t aligned_len = log->buf_used - (log->buf_used % PX4_LOG_SECTOR_SIZE);
    if (aligned_len > 0) {
        enum uls_status status = log->storage.ops->write(log->storage.ctx, log->buf, aligned_len);
        if (status != ULS_STATUS_OK) {
            log->state = PX4_LOG_STATE_FAULT;
            LOG_ERR("px4_log: storage write failed during sync (%d)", status);
            return status;
        }
        uint32_t remainder = log->buf_used - aligned_len;
        if (remainder > 0) {
            memmove(log->buf, log->buf + aligned_len, remainder);
        }
        log->buf_used = remainder;
        log->dirty = true;
    }

    if (log->dirty) {
        enum uls_status status = log->storage.ops->sync(log->storage.ctx);
        if (status != ULS_STATUS_OK) {
            log->state = PX4_LOG_STATE_FAULT;
            LOG_ERR("px4_log: storage sync failed (%d)", status);
            return status;
        }
        log->dirty = false;
    }

    // Emit 'S' after the sector-aligned flush so the 11-byte record is never split across disk/RAM.
    if (log->bytes_since_sync_marker > 0) {
        enum uls_status status = emit_sync_marker(log);
        if (status != ULS_STATUS_OK) {
            return status;
        }
    }

    log->last_sync_us = timestamp_now_us();
    return ULS_STATUS_OK;
}

enum uls_status px4_log_stop(px4_log_t *log)
{
    assert_initialized(log);

    if (log->state == PX4_LOG_STATE_IDLE) {
        return ULS_STATUS_OK;
    }

    enum uls_status first_err = ULS_STATUS_OK;

    if (log->state == PX4_LOG_STATE_LOGGING) {
        if (log->buf_used > 0) {
            enum uls_status status =
                log->storage.ops->write(log->storage.ctx, log->buf, log->buf_used);
            if (status != ULS_STATUS_OK) {
                LOG_ERR("px4_log: final flush failed (%d)", status);
                first_err = status;
            } else {
                log->dirty = true;
            }
        }

        if (first_err == ULS_STATUS_OK && log->dirty) {
            enum uls_status status = log->storage.ops->sync(log->storage.ctx);
            if (status != ULS_STATUS_OK) {
                LOG_ERR("px4_log: final sync failed (%d)", status);
                first_err = status;
            }
        }
    }

    enum uls_status close_status = log->storage.ops->close(log->storage.ctx);
    if (first_err == ULS_STATUS_OK && close_status != ULS_STATUS_OK) {
        LOG_ERR("px4_log: storage close failed (%d)", close_status);
        first_err = close_status;
    }

    reset_session(log);
    return first_err;
}

enum uls_status px4_log_dropout(px4_log_t *log, uint16_t duration_ms)
{
    assert_initialized(log);

    enum uls_status state_status = check_logging_state(log);
    if (state_status != ULS_STATUS_OK) {
        return state_status;
    }

    struct ulog_writer writer = make_writer(log);
    enum uls_status status = ulog_write_dropout(&writer, duration_ms);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    return maybe_periodic_sync(log);
}

enum uls_status px4_log_event(px4_log_t *log, uint64_t timestamp_us,
                              const struct px4_log_event *event)
{
    assert_initialized(log);
    ULYSSES_ASSERT(event != NULL, "px4_log event must not be NULL");
    ULYSSES_ASSERT(event->message != NULL, "px4_log event message must not be NULL");

    enum uls_status state_status = check_logging_state(log);
    if (state_status != ULS_STATUS_OK) {
        return state_status;
    }

    struct ulog_writer writer = make_writer(log);
    enum uls_status status =
        ulog_write_string(&writer, (enum ulog_log_level)event->level, timestamp_us, event->message);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    return maybe_periodic_sync(log);
}

static enum uls_status ensure_subscribed(px4_log_t *log, const struct ulog_writer *writer,
                                         uint8_t topic, uint8_t multi_id, const char *topic_name,
                                         uint16_t *msg_id_out)
{
    for (uint16_t i = 0; i < log->sub_count; i++) {
        if (log->subs[i].topic == topic && log->subs[i].multi_id == multi_id) {
            *msg_id_out = i;
            return ULS_STATUS_OK;
        }
    }

    if (log->sub_count >= PX4_LOG_MAX_SUBSCRIPTIONS) {
        return ULS_STATUS_NO_SPACE;
    }

    uint16_t msg_id = log->sub_count;
    enum uls_status status = ulog_write_subscription(writer, msg_id, multi_id, topic_name);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    log->subs[msg_id].topic = topic;
    log->subs[msg_id].multi_id = multi_id;
    log->sub_count++;
    *msg_id_out = msg_id;
    return ULS_STATUS_OK;
}

enum uls_status px4_log_core_write_data(px4_log_t *log, uint8_t topic, uint8_t multi_id,
                                        const char *topic_name, const uint8_t *payload,
                                        uint32_t length)
{
    enum uls_status state_status = check_logging_state(log);
    if (state_status != ULS_STATUS_OK) {
        return state_status;
    }

    struct ulog_writer writer = make_writer(log);
    uint16_t msg_id = 0;
    enum uls_status status = ensure_subscribed(log, &writer, topic, multi_id, topic_name, &msg_id);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    status = ulog_write_data(&writer, msg_id, payload, length);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    return maybe_periodic_sync(log);
}
