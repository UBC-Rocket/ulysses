#ifndef ULYSSES_SVC_PX4_LOG_PX4_LOG_H
#define ULYSSES_SVC_PX4_LOG_PX4_LOG_H

#include <stdint.h>

#include "ulysses/compiler.h"
#include "ulysses/lib/ulog.h"
#include "ulysses/svc/px4_log.h"

#define PX4_LOG_BUFFER_SIZE (4096)
#define PX4_LOG_SECTOR_SIZE (512)
#define PX4_LOG_MAX_SUBSCRIPTIONS (64)

/** @brief Storage backend operations for px4_log */
struct px4_log_storage_ops {
    enum uls_status (*open_next)(void *context);
    enum uls_status (*write)(void *context, const uint8_t *data, uint32_t length);
    enum uls_status (*sync)(void *context);
    enum uls_status (*close)(void *context); ///< Syncs and closes the active log file
};

/** @brief Configuration for px4_log initialization */
struct px4_log_config {
    const char *hardware_version; ///< Non-empty ver_hw string (must outlive the instance)
    uint32_t sync_interval_ms;    ///< Periodic sync interval in ms (must be > 0)
};

/** @brief Internal session state */
enum px4_log_state {
    PX4_LOG_STATE_IDLE,
    PX4_LOG_STATE_LOGGING,
    PX4_LOG_STATE_FAULT,
};

/** @brief Active lazy ULog subscription entry; array index is its ULog message ID */
struct px4_log_subscription {
    uint8_t topic;
    uint8_t multi_id;
};

/** @brief Concrete px4_log_t instance storage */
struct px4_log {
    const struct px4_log_storage_ops *ops;
    void *context;
    const char *hardware_version;
    uint64_t sync_interval_us;
    uint64_t last_sync_us;
    enum px4_log_state state;
    uint16_t subscription_count;
    struct px4_log_subscription subscriptions[PX4_LOG_MAX_SUBSCRIPTIONS];
    uint32_t buffer_used;
    uint8_t buffer[PX4_LOG_BUFFER_SIZE] ULYSSES_ALIGNED(4);
};

/** @brief Initializes a px4_log_t instance with caller-provided configuration and backend ops */
void px4_log_core_init(px4_log_t *log, const struct px4_log_config *config,
                       const struct px4_log_storage_ops *ops, void *context);

/** @brief Lazily subscribes (topic, multi_id) if needed and writes a ULog 'D' data record */
enum uls_status px4_log_core_write_data(px4_log_t *log, uint8_t topic, uint8_t multi_id,
                                        const char *topic_name, const uint8_t *payload,
                                        uint32_t length);

/** @brief Writes the ULog header, info records, and all topic format definitions */
enum uls_status px4_log_topics_write_preamble(const struct ulog_writer *writer,
                                              uint64_t timestamp_us, const char *hardware_version);

#endif // ULYSSES_SVC_PX4_LOG_PX4_LOG_H
