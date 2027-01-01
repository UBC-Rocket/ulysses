#ifndef ULYSSES_SVC_DEV_RADIO_RADIO_H
#define ULYSSES_SVC_DEV_RADIO_RADIO_H

#include <stdint.h>

#include "ulysses/status.h"
#include "ulysses/svc/dev/radio.h"

struct dev_radio_ops {
    void (*set_transmit_cb)(dev_radio_t *radio, dev_radio_transmit_cb_t cb, void *user_data);
    void (*set_receive_cb)(dev_radio_t *radio, dev_radio_receive_cb_t cb, void *user_data);
    enum uls_status (*start_receive)(dev_radio_t *radio);
    enum uls_status (*transmit)(dev_radio_t *radio, const uint8_t *data, uint32_t length);
    enum uls_status (*read_message)(dev_radio_t *radio, uint8_t *data, uint32_t capacity,
                                    uint32_t *length);
};

struct dev_radio {
    const void *config;              ///< Backend-specific configuration
    void *data;                      ///< Backend-specific state
    const struct dev_radio_ops *ops; ///< Backend-specific operations, NULL until initialized
};

#endif // ULYSSES_SVC_DEV_RADIO_RADIO_H
