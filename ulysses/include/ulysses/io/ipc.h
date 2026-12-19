#ifndef ULYSSES_IO_IPC
#define ULYSSES_IO_IPC

#include "ulysses/lib/ipc.h"

/** @brief Shared SRAM4 IPC region (placed at 0x38000000 on STM32H745) */
extern struct ipc_shared io_ipc_shared;

/**
 * @brief Zero-initializes the shared SRAM4 IPC region
 *
 * Call once on CM7 during startup before releasing CM4 (via HSEM_ID_0) so all
 * rings and seqlocks (including initial payloads) start at zero before CM4
 * accesses SRAM4.
 */
void io_ipc_init_cm7(void);

#endif // ULYSSES_IO_IPC
