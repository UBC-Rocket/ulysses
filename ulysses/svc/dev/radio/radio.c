#include <stddef.h>
#include <stdint.h>

#include "ulysses/lib/assert.h"
#include "ulysses/status.h"
#include "ulysses/svc/dev/radio.h"

#include "dev/radio/radio.h"

void dev_radio_set_transmit_cb(dev_radio_t *radio, dev_radio_transmit_cb_t cb, void *user_data)
{
    ULYSSES_ASSERT(radio != NULL, "Radio must not be NULL");
    ULYSSES_ASSERT(radio->ops != NULL, "Radio must be initialized");

    radio->ops->set_transmit_cb(radio, cb, user_data);
}

void dev_radio_set_receive_cb(dev_radio_t *radio, dev_radio_receive_cb_t cb, void *user_data)
{
    ULYSSES_ASSERT(radio != NULL, "Radio must not be NULL");
    ULYSSES_ASSERT(radio->ops != NULL, "Radio must be initialized");

    radio->ops->set_receive_cb(radio, cb, user_data);
}

enum uls_status dev_radio_start_receive(dev_radio_t *radio)
{
    ULYSSES_ASSERT(radio != NULL, "Radio must not be NULL");
    ULYSSES_ASSERT(radio->ops != NULL, "Radio must be initialized");

    return radio->ops->start_receive(radio);
}

enum uls_status dev_radio_transmit(dev_radio_t *radio, const uint8_t *data, uint32_t length)
{
    ULYSSES_ASSERT(radio != NULL, "Radio must not be NULL");
    ULYSSES_ASSERT(radio->ops != NULL, "Radio must be initialized");
    ULYSSES_ASSERT(data != NULL, "Radio data must not be NULL");
    ULYSSES_ASSERT(length > 0, "Radio length must be greater than zero");

    return radio->ops->transmit(radio, data, length);
}

enum uls_status dev_radio_read_message(dev_radio_t *radio, uint8_t *data, uint32_t capacity,
                                       uint32_t *length)
{
    ULYSSES_ASSERT(radio != NULL, "Radio must not be NULL");
    ULYSSES_ASSERT(radio->ops != NULL, "Radio must be initialized");
    ULYSSES_ASSERT(data != NULL, "Radio data buffer must not be NULL");
    ULYSSES_ASSERT(capacity > 0, "Radio capacity must be greater than zero");
    ULYSSES_ASSERT(length != NULL, "Radio length output must not be NULL");

    return radio->ops->read_message(radio, data, capacity, length);
}
