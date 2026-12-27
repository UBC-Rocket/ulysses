#ifndef ULYSSES_IO_LOG_RTT_PRIVATE
#define ULYSSES_IO_LOG_RTT_PRIVATE

#include <stdint.h>

#include "ulysses/lib/log.h"

void io_log_set_channel(uint32_t channel);
void io_log_handler(enum log_level level, const char *format, va_list *args);

#endif // ULYSSES_IO_LOG_RTT_PRIVATE
