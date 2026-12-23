#include "log_rtt.h"

#include <stddef.h>

#include "SEGGER_RTT.h"
#include "nanoprintf.h"
#include "ulysses/compiler.h"
#include "ulysses/lib/math.h"

#define IO_LOG_RTT_BUFFER_SIZE (128)

static uint32_t rtt_channel;

void io_log_set_channel(uint32_t channel)
{
    rtt_channel = channel;
}

void io_log_handler(ULYSSES_UNUSED enum log_level level, const char *format, va_list *args)
{
    char output[IO_LOG_RTT_BUFFER_SIZE];

    size_t length = (size_t)npf_vsnprintf(output, sizeof(output), format, *args);

    // vsnprintf returns the characters written assuming the output buffer is
    // infinitely large, but it only actually writes at most the size of the buffer
    size_t written_length = min(length, sizeof(output) - 1);

    if (written_length != 0) {
        SEGGER_RTT_Write(rtt_channel, output, written_length);
    }
}
