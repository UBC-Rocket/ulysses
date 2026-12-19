#include "ulysses/io/ipc.h"

#include <stdatomic.h>
#include <string.h>

#include "ulysses/compiler.h"

#if defined(CORE_CM7) || defined(CORE_CM4)
struct ipc_shared io_ipc_shared ULYSSES_SECTION(".ipc") ULYSSES_ALIGNED(32);
#else
struct ipc_shared io_ipc_shared ULYSSES_ALIGNED(32);
#endif

void io_ipc_init_cm7(void)
{
    memset(&io_ipc_shared, 0, sizeof(io_ipc_shared));
    atomic_thread_fence(memory_order_release);
}
