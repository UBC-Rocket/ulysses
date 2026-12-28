#include "ipc/ipc.h"

#include "ulysses/compiler.h"
#include "ulysses/lib/ipc.h"

#if defined(CORE_CM7)
#include <stdatomic.h>
#include <string.h>

#include "ulysses/io/ipc.h"
#endif

static struct ipc_shared ipc_shared ULYSSES_SECTION(".ipc") ULYSSES_ALIGNED(32);

#if defined(CORE_CM7)
void io_ipc_init_cm7(void)
{
    memset(&ipc_shared, 0, sizeof(ipc_shared));
    atomic_thread_fence(memory_order_release);
}
#endif

struct ipc_shared *io_ipc_get_shared(void)
{
    return &ipc_shared;
}
