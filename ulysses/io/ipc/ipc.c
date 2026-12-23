#include "ulysses/io/ipc.h"

#include <stdatomic.h>
#include <string.h>

#include "ulysses/compiler.h"

// TODO: CM7 D-Cache is currently off (SCB_EnableDCache() is not called), so SRAM4
// is uncached. Before enabling CM7 D-Cache, add a non-cacheable MPU region for
// SRAM4 (0x38000000, 64 KB, Normal Non-Cacheable: TEX=1, C=0, B=0) in CubeMX.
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
