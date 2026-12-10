#ifndef ULYSSES_SVC_PX4_LOG_PX4_LOG_H
#define ULYSSES_SVC_PX4_LOG_PX4_LOG_H

#include <stdbool.h>
#include <stdint.h>

#include "ulysses/compiler.h"
#include "ulysses/lib/ulog.h"
#include "ulysses/svc/px4_log.h"

#define PX4_LOG_BUFFER_SIZE (4096)
#define PX4_LOG_SECTOR_SIZE (512)
#define PX4_LOG_DEFAULT_SYNC_INTERVAL_MS (1000)
#define PX4_LOG_FILENAME_LENGTH (12)
#define PX4_LOG_FILENAME_CAPACITY (13)
#define PX4_LOG_MAX_SUBSCRIPTIONS (64)

/** @brief Storage backend operations for px4_log */
struct px4_log_storage_ops {
    enum uls_status (*open_next)(void *ctx);
    enum uls_status (*write)(void *ctx, const uint8_t *data, uint32_t length);
    enum uls_status (*sync)(void *ctx);
    enum uls_status (*close)(void *ctx);
};

/** @brief Bound storage backend instance */
struct px4_log_storage {
    void *ctx;
    const struct px4_log_storage_ops *ops;
};

/** @brief Configuration for px4_log_core_init() */
struct px4_log_config {
    struct px4_log_storage storage; ///< Storage backend (all ops must be non-NULL)
    const char *hw_version;         ///< Non-empty hardware version string emitted as ver_hw
    uint32_t sync_interval_ms;      ///< Periodic sync interval in ms (0 -> default 1000 ms)
};

/** @brief Internal session state */
enum px4_log_state {
    PX4_LOG_STATE_IDLE,
    PX4_LOG_STATE_LOGGING,
    PX4_LOG_STATE_FAULT,
};

/** @brief Active lazy ULog subscription entry; array index is its ULog msg_id */
struct px4_log_subscription {
    uint8_t topic;
    uint8_t multi_id;
};

/** @brief Concrete px4_log_t instance storage */
struct px4_log {
    struct px4_log_storage storage;
    const char *hw_version;
    uint64_t sync_interval_us;
    uint64_t last_sync_us;
    enum px4_log_state state;
    bool dirty;
    uint16_t sub_count;
    struct px4_log_subscription subs[PX4_LOG_MAX_SUBSCRIPTIONS];
    uint32_t bytes_since_sync_marker;
    uint32_t buf_used;
    uint8_t buf[PX4_LOG_BUFFER_SIZE] ULYSSES_ALIGNED(4);
};

/** @brief Initializes a px4_log_t instance with caller-provided configuration */
void px4_log_core_init(px4_log_t *log, const struct px4_log_config *config);

/** @brief Lazily subscribes (topic, multi_id) if needed and writes a ULog 'D' data record */
enum uls_status px4_log_core_write_data(px4_log_t *log, uint8_t topic, uint8_t multi_id,
                                        const char *topic_name, const uint8_t *payload,
                                        uint32_t length);

/** @brief Writes the ULog header, info records, and all topic format definitions */
enum uls_status px4_log_topics_write_preamble(const struct ulog_writer *writer,
                                              uint64_t timestamp_us, const char *hw_version);

/** @brief Formats an 8.3 log filename ("LOG00000.ULG" .. "LOG99999.ULG") */
bool px4_log_format_filename(uint32_t index, char *buf, uint32_t capacity);

/** @brief Parses an 8.3 log filename (case-insensitive) into its 0..99999 index */
bool px4_log_parse_filename(const char *name, uint32_t *index);

#endif // ULYSSES_SVC_PX4_LOG_PX4_LOG_H
