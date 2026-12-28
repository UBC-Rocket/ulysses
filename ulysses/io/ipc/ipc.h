#ifndef ULYSSES_IO_IPC_IPC_H
#define ULYSSES_IO_IPC_IPC_H

#include "ulysses/lib/ipc.h"

/** @brief Returns a pointer to the shared SRAM4 IPC region */
struct ipc_shared *io_ipc_get_shared(void);

#endif // ULYSSES_IO_IPC_IPC_H
