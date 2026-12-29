/*
 * nt_hda_transport.h — Decoupled Out-of-Process PCIe Transport Interface (MIT)
 *
 * Allows nt_hda_core to run over stock QEMU 8.2 x-pci-proxy-dev (mpqemu) today
 * and migrate cleanly to vfio-user-pci without touching the HDA controller or
 * Word-Clock audio bridge.
 */
#ifndef NT_HDA_TRANSPORT_H
#define NT_HDA_TRANSPORT_H

#include <signal.h>
#include <stdint.h>
#include "nt_hda_core.h"

typedef struct NtHdaMpQemu NtHdaMpQemu;

/* Create mpqemu transport wrapping an already-connected UNIX socketpair fd */
NtHdaMpQemu *nt_hda_mpqemu_create(NtHdaCore *hda, int sock_fd);

/* Attach to a running QEMU instance via QMP socket (getfd + device_add x-pci-proxy-dev) */
NtHdaMpQemu *nt_hda_mpqemu_attach_qmp(NtHdaCore *hda,
                                      const char *qmp_sock_path,
                                      const char *pci_bus,
                                      const char *dev_id);

/* Attach to a running libvirt VM via `virsh qemu-monitor-command --pass-fds` */
NtHdaMpQemu *nt_hda_mpqemu_attach_virsh(NtHdaCore *hda,
                                        const char *vm_name,
                                        const char *pci_bus,
                                        const char *pci_addr,
                                        const char *dev_id);

/* Serve incoming PCIe config / MMIO / SYSMEM / IRQFD messages until EOF or *quit != 0 */
int          nt_hda_mpqemu_serve(NtHdaMpQemu *t, volatile sig_atomic_t *quit);

/* IRQ callback compatible with NtHdaIrqCallback (writes eventfd -> KVM irqfd) */
void         nt_hda_mpqemu_irq_cb(void *opaque, int asserted);

/* Cleanly detach (calls QMP device_del if attached via QMP) and free */
void         nt_hda_mpqemu_destroy(NtHdaMpQemu *t);

#endif /* NT_HDA_TRANSPORT_H */
