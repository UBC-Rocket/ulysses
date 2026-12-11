#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/log.h"
#include "ulysses/lib/timestamp.h"

#include "px4_log/px4_log.h"

#define PX4_LOG_TOPIC_NAME_CAPACITY (64)

static inline void assert_initialized(const px4_log_t *log)
{
    ULYSSES_ASSERT(log != NULL, "px4_log instance must not be NULL");
    ULYSSES_ASSERT(log->ops != NULL, "px4_log must be initialized");
}

static enum uls_status check_logging_state(const px4_log_t *log)
{
    enum uls_status status = ULS_STATUS_OK;
    if (log->state == PX4_LOG_STATE_IDLE) {
        status = ULS_STATUS_NOT_READY;
    } else if (log->state == PX4_LOG_STATE_FAULT) {
        status = ULS_STATUS_ERROR;
    }
    return status;
}

static void reset_session(px4_log_t *log)
{
    log->buffer_used = 0;
    log->subscription_count = 0;
    log->last_sync_us = 0;
    log->state = PX4_LOG_STATE_IDLE;
}

static enum uls_status buffer_write(const uint8_t *data, uint32_t length, void *user_data)
{
    px4_log_t *log = user_data;
    enum uls_status status = ULS_STATUS_OK;

    while (length > 0 && status == ULS_STATUS_OK) {
        uint32_t space = sizeof(log->buffer) - log->buffer_used;
        uint32_t chunk = length < space ? length : space;
        memcpy(log->buffer + log->buffer_used, data, chunk);
        log->buffer_used += chunk;
        data += chunk;
        length -= chunk;

        if (log->buffer_used == sizeof(log->buffer)) {
            status = log->ops->write(log->context, log->buffer, sizeof(log->buffer));
            log->buffer_used = 0;
            if (status != ULS_STATUS_OK) {
                log->state = PX4_LOG_STATE_FAULT;
                LOG_ERR("px4_log: storage write failed (%d)", status);
            }
        }
    }

    return status;
}

static enum uls_status sync_log(px4_log_t *log)
{
    enum uls_status status = ULS_STATUS_OK;
    uint32_t aligned_length = log->buffer_used - (log->buffer_used % PX4_LOG_SECTOR_SIZE);
    if (aligned_length > 0) {
        status = log->ops->write(log->context, log->buffer, aligned_length);
        if (status == ULS_STATUS_OK) {
            uint32_t remainder = log->buffer_used - aligned_length;
            if (remainder > 0) {
                memmove(log->buffer, log->buffer + aligned_length, remainder);
            }
            log->buffer_used = remainder;
        } else {
            log->state = PX4_LOG_STATE_FAULT;
            LOG_ERR("px4_log: storage write failed during sync (%d)", status);
        }
    }

    if (status == ULS_STATUS_OK) {
        status = log->ops->sync(log->context);
        if (status != ULS_STATUS_OK) {
            log->state = PX4_LOG_STATE_FAULT;
            LOG_ERR("px4_log: storage sync failed (%d)", status);
        }
    }

    if (status == ULS_STATUS_OK) {
        const struct ulog_writer writer = {.write = buffer_write, .user_data = log};
        status = ulog_write_sync(&writer);
    }

    if (status == ULS_STATUS_OK) {
        log->last_sync_us = timestamp_now_us();
    }

    return status;
}

static enum uls_status periodic_sync(px4_log_t *log)
{
    enum uls_status status = ULS_STATUS_OK;
    uint64_t now_us = timestamp_now_us();
    if (now_us >= log->last_sync_us && (now_us - log->last_sync_us) >= log->sync_interval_us) {
        status = sync_log(log);
    }
    return status;
}

void px4_log_core_init(px4_log_t *log, const struct px4_log_config *config,
                       const struct px4_log_storage_ops *ops, void *context)
{
    ULYSSES_ASSERT(log != NULL, "px4_log instance must not be NULL");
    ULYSSES_ASSERT(config != NULL, "px4_log config must not be NULL");
    ULYSSES_ASSERT(ops != NULL, "px4_log storage ops must not be NULL");
    ULYSSES_ASSERT(ops->open_next != NULL, "px4_log storage open_next must not be NULL");
    ULYSSES_ASSERT(ops->write != NULL, "px4_log storage write must not be NULL");
    ULYSSES_ASSERT(ops->sync != NULL, "px4_log storage sync must not be NULL");
    ULYSSES_ASSERT(ops->close != NULL, "px4_log storage close must not be NULL");
    ULYSSES_ASSERT(config->hardware_version != NULL && config->hardware_version[0] != '\0',
                   "px4_log hardware_version must be a non-empty string");
    ULYSSES_ASSERT(config->sync_interval_ms > 0, "px4_log sync_interval_ms must be > 0");

    log->ops = ops;
    log->context = context;
    log->hardware_version = config->hardware_version;
    log->sync_interval_us = (uint64_t)config->sync_interval_ms * 1000;
    reset_session(log);
}

enum uls_status px4_log_start(px4_log_t *log)
{
    assert_initialized(log);

    enum uls_status status = ULS_STATUS_OK;
    if (log->state != PX4_LOG_STATE_IDLE) {
        status = ULS_STATUS_BUSY;
    }

    if (status == ULS_STATUS_OK) {
        status = log->ops->open_next(log->context);
        if (status != ULS_STATUS_OK) {
            LOG_ERR("px4_log: failed to open log file (%d)", status);
        }
    }

    if (status == ULS_STATUS_OK) {
        reset_session(log);

        uint64_t start_us = timestamp_now_us();
        const struct ulog_writer writer = {.write = buffer_write, .user_data = log};

        status = px4_log_topics_write_preamble(&writer, start_us, log->hardware_version);
        if (status == ULS_STATUS_OK) {
            log->last_sync_us = start_us;
            log->state = PX4_LOG_STATE_LOGGING;
        } else {
            LOG_ERR("px4_log: failed to write preamble (%d)", status);
            (void)log->ops->close(log->context);
            reset_session(log);
        }
    }

    return status;
}

enum uls_status px4_log_stop(px4_log_t *log)
{
    assert_initialized(log);

    enum uls_status status = ULS_STATUS_OK;

    if (log->state != PX4_LOG_STATE_IDLE) {
        if (log->state == PX4_LOG_STATE_LOGGING) {
            if (log->buffer_used > 0) {
                status = log->ops->write(log->context, log->buffer, log->buffer_used);
                if (status != ULS_STATUS_OK) {
                    LOG_ERR("px4_log: final flush failed (%d)", status);
                }
            }

            if (status == ULS_STATUS_OK) {
                status = log->ops->sync(log->context);
                if (status != ULS_STATUS_OK) {
                    LOG_ERR("px4_log: final sync failed (%d)", status);
                }
            }
        }

        if (status == ULS_STATUS_OK) {
            status = log->ops->close(log->context);
            if (status != ULS_STATUS_OK) {
                LOG_ERR("px4_log: storage close failed (%d)", status);
            }
        } else {
            (void)log->ops->close(log->context);
        }

        reset_session(log);
    }

    return status;
}

enum uls_status px4_log_dropout(px4_log_t *log, uint16_t duration_ms)
{
    assert_initialized(log);

    enum uls_status status = check_logging_state(log);
    if (status == ULS_STATUS_OK) {
        const struct ulog_writer writer = {.write = buffer_write, .user_data = log};
        status = ulog_write_dropout(&writer, duration_ms);
    }
    if (status == ULS_STATUS_OK) {
        status = periodic_sync(log);
    }

    return status;
}

enum uls_status px4_log_event(px4_log_t *log, uint64_t timestamp_us, enum px4_log_event_level level,
                              const char *message)
{
    assert_initialized(log);
    ULYSSES_ASSERT(message != NULL, "px4_log event message must not be NULL");

    enum uls_status status = check_logging_state(log);
    if (status == ULS_STATUS_OK) {
        const struct ulog_writer writer = {.write = buffer_write, .user_data = log};
        status = ulog_write_string(&writer, (enum ulog_log_level)level, timestamp_us, message);
    }
    if (status == ULS_STATUS_OK) {
        status = periodic_sync(log);
    }

    return status;
}

static enum uls_status lazy_subscribe(px4_log_t *log, const struct ulog_writer *writer,
                                      uint8_t topic, uint8_t multi_id, const char *topic_format,
                                      uint16_t *message_id)
{
    enum uls_status status = ULS_STATUS_OK;
    bool found = false;

    for (uint16_t i = 0; i < log->subscription_count; i++) {
        if (log->subscriptions[i].topic == topic && log->subscriptions[i].multi_id == multi_id) {
            *message_id = i;
            found = true;
            break;
        }
    }

    if (!found && log->subscription_count >= PX4_LOG_MAX_SUBSCRIPTIONS) {
        status = ULS_STATUS_NO_SPACE;
    }

    if (!found && status == ULS_STATUS_OK) {
        const char *colon = strchr(topic_format, ':');
        ULYSSES_ASSERT(colon != NULL, "px4_log topic format must contain ':'");
        uint32_t name_length = colon - topic_format;
        ULYSSES_ASSERT(name_length > 0 && name_length < PX4_LOG_TOPIC_NAME_CAPACITY,
                       "px4_log topic name length out of range");

        char topic_name[PX4_LOG_TOPIC_NAME_CAPACITY];
        memcpy(topic_name, topic_format, name_length);
        topic_name[name_length] = '\0';

        uint16_t id = log->subscription_count;
        status = ulog_write_subscription(writer, id, multi_id, topic_name);
        if (status == ULS_STATUS_OK) {
            log->subscriptions[id].topic = topic;
            log->subscriptions[id].multi_id = multi_id;
            log->subscription_count++;
            *message_id = id;
        }
    }

    return status;
}

enum uls_status px4_log_core_write_data(px4_log_t *log, uint8_t topic, uint8_t multi_id,
                                        const char *topic_format, const uint8_t *payload,
                                        uint32_t length)
{
    const struct ulog_writer writer = {.write = buffer_write, .user_data = log};
    uint16_t message_id = 0;

    enum uls_status status = check_logging_state(log);
    if (status == ULS_STATUS_OK) {
        status = lazy_subscribe(log, &writer, topic, multi_id, topic_format, &message_id);
    }
    if (status == ULS_STATUS_OK) {
        status = ulog_write_data(&writer, message_id, payload, length);
    }
    if (status == ULS_STATUS_OK) {
        status = periodic_sync(log);
    }

    return status;
}
