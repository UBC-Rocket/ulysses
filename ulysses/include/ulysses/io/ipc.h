#ifndef ULYSSES_IO_IPC
#define ULYSSES_IO_IPC

#if defined(CORE_CM7)
/**
 * @brief Zero-initializes the shared SRAM4 IPC region
 *
 * Call once on CM7 during startup before releasing CM4 (via HSEM_ID_0) so all
 * shared IPC state (rings, seqlocks, readiness flags, and initial payloads)
 * starts at zero before CM4 accesses SRAM4.
 */
void io_ipc_init_cm7(void);
#endif

#endif // ULYSSES_IO_IPC
