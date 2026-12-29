/*
 * nt_hda_mpqemu.c — QEMU 8.2 x-pci-proxy-dev (mpqemu) PCIe Transport (MIT)
 *
 * Implements the public Multi-Process QEMU UNIX-socket wire protocol used by
 * stock QEMU 8.2's `x-pci-proxy-dev` device (no custom QEMU fork required):
 *   - MPQEMU_CMD_SYNC_SYSMEM   (memfd mmap for zero-copy Guest RAM BDL DMA)
 *   - MPQEMU_CMD_SET_IRQFD     (KVM irqfd + resample eventfd for INTx)
 *   - MPQEMU_CMD_PCI_CFGREAD/W (Intel ICH9 HDA 8086:293E, Class 0403, BAR0 16KB)
 *   - MPQEMU_CMD_BAR_READ/W    (16KB HDA MMIO register space)
 *   - MPQEMU_CMD_DEVICE_RESET  (HDA controller + PCI config reset)
 *
 * Also provides QMP `getfd` + `device_add` / `device_del` hot-plug support for
 * live QEMU Q35 VMs with a `pcie-pci-bridge`.
 */
#define _GNU_SOURCE
#include "nt_hda_transport.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

/* Wire protocol definitions matching QEMU 8.2 mpqemu-link on LP64 */
#define MPQEMU_MAX_FDS 8

enum {
    MPQEMU_CMD_SYNC_SYSMEM  = 0,
    MPQEMU_CMD_RET          = 1,
    MPQEMU_CMD_PCI_CFGWRITE = 2,
    MPQEMU_CMD_PCI_CFGREAD  = 3,
    MPQEMU_CMD_BAR_WRITE    = 4,
    MPQEMU_CMD_BAR_READ     = 5,
    MPQEMU_CMD_SET_IRQFD    = 6,
    MPQEMU_CMD_DEVICE_RESET = 7,
};

typedef struct {
    uint64_t gpas[MPQEMU_MAX_FDS];
    uint64_t sizes[MPQEMU_MAX_FDS];
    int64_t  offsets[MPQEMU_MAX_FDS];
} MpSyncSysmem;

typedef struct {
    uint32_t addr;
    uint32_t val;
    int32_t  len;
} MpPciConfData;

typedef struct {
    uint64_t addr;
    uint64_t val;
    uint32_t size;
    uint8_t  memory;
    uint8_t  pad[3];
} MpBarAccess;

typedef struct {
    int32_t  cmd;
    uint32_t pad;
    uint64_t size;
    union {
        uint64_t      u64;
        MpPciConfData pci;
        MpSyncSysmem  sysmem;
        MpBarAccess   bar;
    } data;
} MpWireMsg;

#define MP_HDR_SIZE 16u

struct NtHdaMpQemu {
    NtHdaCore *hda;
    int        sock_fd;
    int        intr_fd;
    int        resample_fd;
    int        stop_pipe[2];
    pthread_t  resample_thr;
    int        resample_started;

    /* PCI Configuration Space (256 bytes, Intel ICH9 HDA) */
    uint8_t    pci_cfg[256];
    uint32_t   bar0_reg;

    /* Optional QMP / virsh hot-plug state */
    int        qmp_fd;
    char       virsh_vm[96];
    char       dev_id[64];
    pid_t      virsh_add_pid;
    int        peer_closed;
};

static void init_pci_config(NtHdaMpQemu *t) {
    memset(t->pci_cfg, 0, sizeof(t->pci_cfg));
    uint8_t *c = t->pci_cfg;
    /* 0x00 Vendor ID = 0x8086 (Intel), 0x02 Device ID = 0x293E (ICH9 HDA) */
    c[0x00] = (uint8_t)(NT_HDA_PCI_VENDOR_ID & 0xFFu);
    c[0x01] = (uint8_t)(NT_HDA_PCI_VENDOR_ID >> 8);
    c[0x02] = (uint8_t)(NT_HDA_PCI_DEVICE_ID & 0xFFu);
    c[0x03] = (uint8_t)(NT_HDA_PCI_DEVICE_ID >> 8);
    /* 0x04 Command = 0, 0x06 Status = 0x0000 (no MSI cap; uses KVM INTx irqfd) */
    c[0x08] = NT_HDA_PCI_REV_ID;
    c[0x09] = 0x00; /* Prog IF */
    c[0x0A] = (uint8_t)(NT_HDA_PCI_CLASS_CODE & 0xFFu);
    c[0x0B] = (uint8_t)(NT_HDA_PCI_CLASS_CODE >> 8);
    c[0x0E] = 0x00; /* Header Type 0 */
    /* 0x2C Subsystem Vendor / Device */
    c[0x2C] = (uint8_t)(NT_HDA_PCI_SUBSYS_VENDOR & 0xFFu);
    c[0x2D] = (uint8_t)(NT_HDA_PCI_SUBSYS_VENDOR >> 8);
    c[0x2E] = (uint8_t)(NT_HDA_PCI_SUBSYS_DEVICE & 0xFFu);
    c[0x2F] = (uint8_t)(NT_HDA_PCI_SUBSYS_DEVICE >> 8);
    /* 0x3D Interrupt Pin = INTA# */
    c[0x3D] = 0x01;
    t->bar0_reg = 0;
}

static uint32_t pci_cfg_read(const NtHdaMpQemu *t, uint32_t addr, int len) {
    if (len <= 0 || len > 4 || addr >= sizeof(t->pci_cfg)) return 0;
    if (addr == 0x10 && len == 4) {
        return t->bar0_reg;
    }
    if (addr >= 0x14 && addr < 0x28) {
        return 0; /* BAR1..BAR5 unimplemented */
    }
    uint32_t out = 0;
    for (int i = 0; i < len && (addr + (uint32_t)i) < sizeof(t->pci_cfg); i++) {
        out |= ((uint32_t)t->pci_cfg[addr + (uint32_t)i]) << (i * 8);
    }
    return out;
}

static void pci_cfg_write(NtHdaMpQemu *t, uint32_t addr, uint32_t val, int len) {
    if (len <= 0 || len > 4 || addr >= sizeof(t->pci_cfg)) return;
    if (addr == 0x10 && len == 4) {
        /* 16 KB 32-bit MMIO BAR0 */
        t->bar0_reg = val & ~(NT_HDA_BAR0_SIZE - 1u);
        memcpy(&t->pci_cfg[0x10], &t->bar0_reg, 4);
        return;
    }
    if (addr >= 0x14 && addr < 0x28) {
        return; /* BAR1..BAR5 read-only 0 */
    }
    /* Preserve read-only IDs / class / header type / interrupt pin */
    if (addr < 0x04 || (addr >= 0x08 && addr < 0x0C) || addr == 0x0E || addr == 0x3D) {
        return;
    }
    for (int i = 0; i < len && (addr + (uint32_t)i) < sizeof(t->pci_cfg); i++) {
        t->pci_cfg[addr + (uint32_t)i] = (uint8_t)((val >> (i * 8)) & 0xFFu);
    }
}

/* Receive exact byte count, optionally collecting SCM_RIGHTS file descriptors */
static int recv_exact(int fd, void *buf, size_t len, int *fds_out, int *nfds_out) {
    uint8_t *p = (uint8_t *)buf;
    size_t got = 0;
    if (nfds_out) *nfds_out = 0;

    while (got < len) {
        struct iovec iov = { .iov_base = p + got, .iov_len = len - got };
        char cbuf[CMSG_SPACE(sizeof(int) * MPQEMU_MAX_FDS)];
        struct msghdr msg;
        memset(&msg, 0, sizeof(msg));
        msg.msg_iov    = &iov;
        msg.msg_iovlen = 1;
        if (fds_out && nfds_out && got == 0) {
            msg.msg_control    = cbuf;
            msg.msg_controllen = sizeof(cbuf);
        }

        ssize_t n = recvmsg(fd, &msg, 0);
        if (n < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (n == 0) return 0; /* EOF */

        if (fds_out && nfds_out && got == 0 && msg.msg_controllen > 0) {
            for (struct cmsghdr *cm = CMSG_FIRSTHDR(&msg); cm; cm = CMSG_NXTHDR(&msg, cm)) {
                if (cm->cmsg_level == SOL_SOCKET && cm->cmsg_type == SCM_RIGHTS) {
                    size_t nbytes = cm->cmsg_len - CMSG_LEN(0);
                    int count = (int)(nbytes / sizeof(int));
                    if (count > MPQEMU_MAX_FDS) count = MPQEMU_MAX_FDS;
                    memcpy(fds_out, CMSG_DATA(cm), (size_t)count * sizeof(int));
                    *nfds_out = count;
                }
            }
        }
        got += (size_t)n;
    }
    return 1;
}

static int send_all(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(fd, p + sent, len - sent, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        sent += (size_t)n;
    }
    return 0;
}

static int send_ret(int fd, uint64_t val) {
    MpWireMsg rep;
    memset(&rep, 0, sizeof(rep));
    rep.cmd      = MPQEMU_CMD_RET;
    rep.size     = sizeof(uint64_t);
    rep.data.u64 = val;
    return send_all(fd, &rep, MP_HDR_SIZE + sizeof(uint64_t));
}

static void promote_transport_rt(void) {
    /* Keep MMIO/IRQ helper threads below Word-Clock FF 50 but above nice-0 batch
     * workloads so hda->lock acquisition never stalls behind saturated E-cores. */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 40;
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
}

static void *resample_thread_fn(void *arg) {
    NtHdaMpQemu *t = (NtHdaMpQemu *)arg;
    promote_transport_rt();
    for (;;) {
        struct pollfd pfds[2] = {
            { .fd = t->stop_pipe[0], .events = POLLIN },
            { .fd = t->resample_fd,  .events = POLLIN },
        };
        int nfds = (t->resample_fd >= 0) ? 2 : 1;
        int rc = poll(pfds, (nfds_t)nfds, -1);
        if (rc < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (pfds[0].revents & POLLIN) break;
        if (nfds == 2 && (pfds[1].revents & POLLIN)) {
            uint64_t cnt = 0;
            ssize_t r = read(t->resample_fd, &cnt, sizeof(cnt));
            if (r > 0 && t->hda) {
                nt_hda_core_irq_resample(t->hda);
            }
        }
    }
    return NULL;
}

void nt_hda_mpqemu_irq_cb(void *opaque, int asserted) {
    NtHdaMpQemu *t = (NtHdaMpQemu *)opaque;
    if (!t || !asserted || t->intr_fd < 0) return;
    uint64_t one = 1;
    ssize_t r = write(t->intr_fd, &one, sizeof(one));
    (void)r;
}

NtHdaMpQemu *nt_hda_mpqemu_create(NtHdaCore *hda, int sock_fd) {
    NtHdaMpQemu *t = (NtHdaMpQemu *)calloc(1, sizeof(*t));
    if (!t) return NULL;
    t->hda          = hda;
    t->sock_fd      = sock_fd;
    t->intr_fd      = -1;
    t->resample_fd  = -1;
    t->qmp_fd       = -1;
    t->stop_pipe[0] = -1;
    t->stop_pipe[1] = -1;
    if (pipe(t->stop_pipe) < 0) {
        free(t);
        return NULL;
    }
    init_pci_config(t);
    return t;
}

/* Minimal QMP helper for live hot-plug (getfd + device_add / device_del) */
static int qmp_read_line(int fd, char *buf, size_t cap) {
    size_t n = 0;
    while (n + 1 < cap) {
        char ch;
        ssize_t r = read(fd, &ch, 1);
        if (r < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (r == 0) break;
        buf[n++] = ch;
        if (ch == '\n') break;
    }
    buf[n] = '\0';
    return (n > 0) ? 0 : -1;
}

static int qmp_exec(int qmp_fd, const char *json_cmd, int pass_fd, char *resp, size_t resp_cap) {
    struct iovec iov = { .iov_base = (void *)json_cmd, .iov_len = strlen(json_cmd) };
    struct msghdr msg;
    char cbuf[CMSG_SPACE(sizeof(int))];
    memset(&msg, 0, sizeof(msg));
    msg.msg_iov    = &iov;
    msg.msg_iovlen = 1;
    if (pass_fd >= 0) {
        msg.msg_control    = cbuf;
        msg.msg_controllen = sizeof(cbuf);
        struct cmsghdr *cm = CMSG_FIRSTHDR(&msg);
        cm->cmsg_level = SOL_SOCKET;
        cm->cmsg_type  = SCM_RIGHTS;
        cm->cmsg_len   = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(cm), &pass_fd, sizeof(int));
    }
    if (sendmsg(qmp_fd, &msg, MSG_NOSIGNAL) < 0) return -1;

    /* Skip async QMP events until we get the return/error line */
    for (int tries = 0; tries < 64; tries++) {
        if (qmp_read_line(qmp_fd, resp, resp_cap) < 0) return -1;
        if (strstr(resp, "\"event\"")) continue;
        return strstr(resp, "\"error\"") ? -1 : 0;
    }
    return -1;
}

NtHdaMpQemu *nt_hda_mpqemu_attach_qmp(NtHdaCore *hda,
                                      const char *qmp_sock_path,
                                      const char *pci_bus,
                                      const char *dev_id) {
    int qfd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (qfd < 0) return NULL;
    struct sockaddr_un su;
    memset(&su, 0, sizeof(su));
    su.sun_family = AF_UNIX;
    snprintf(su.sun_path, sizeof(su.sun_path), "%s", qmp_sock_path);
    if (connect(qfd, (struct sockaddr *)&su, sizeof(su)) < 0) {
        fprintf(stderr, "nt-hda: QMP connect(%s) failed: %s\n", qmp_sock_path, strerror(errno));
        close(qfd);
        return NULL;
    }

    char line[4096];
    if (qmp_read_line(qfd, line, sizeof(line)) < 0 ||
        qmp_exec(qfd, "{\"execute\":\"qmp_capabilities\"}\n", -1, line, sizeof(line)) < 0) {
        fprintf(stderr, "nt-hda: QMP handshake failed: %s\n", line);
        close(qfd);
        return NULL;
    }

    int sv[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv) < 0) {
        close(qfd);
        return NULL;
    }

    const char *id = (dev_id && dev_id[0]) ? dev_id : "nthda0";
    char fdname[96];
    snprintf(fdname, sizeof(fdname), "%s_fd", id);

    char cmd[512];
    snprintf(cmd, sizeof(cmd),
             "{\"execute\":\"getfd\",\"arguments\":{\"fdname\":\"%s\"}}\n", fdname);
    if (qmp_exec(qfd, cmd, sv[0], line, sizeof(line)) < 0) {
        fprintf(stderr, "nt-hda: QMP getfd failed: %s\n", line);
        close(sv[0]); close(sv[1]); close(qfd);
        return NULL;
    }
    close(sv[0]); /* QEMU now owns its end */

    NtHdaMpQemu *t = nt_hda_mpqemu_create(hda, sv[1]);
    if (!t) {
        close(sv[1]); close(qfd);
        return NULL;
    }
    t->qmp_fd = qfd;
    snprintf(t->dev_id, sizeof(t->dev_id), "%s", id);

    /*
     * Note: device_add synchronously probes PCI config space over sv[1], so we
     * send device_add asynchronously and let the serve loop answer QEMU's probe
     * before reading QEMU's QMP reply (or launch a helper thread to send it).
     */
    if (pci_bus && pci_bus[0]) {
        snprintf(cmd, sizeof(cmd),
                 "{\"execute\":\"device_add\",\"arguments\":{"
                 "\"driver\":\"x-pci-proxy-dev\",\"id\":\"%s\",\"bus\":\"%s\",\"fd\":\"%s\"}}\n",
                 id, pci_bus, fdname);
    } else {
        snprintf(cmd, sizeof(cmd),
                 "{\"execute\":\"device_add\",\"arguments\":{"
                 "\"driver\":\"x-pci-proxy-dev\",\"id\":\"%s\",\"fd\":\"%s\"}}\n",
                 id, fdname);
    }
    if (send_all(qfd, cmd, strlen(cmd)) < 0) {
        nt_hda_mpqemu_destroy(t);
        return NULL;
    }
    return t;
}

static int run_virsh_qmp(const char *vm_name, const char *json_cmd, int pass_fd) {
    pid_t pid = fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        int devnull = open("/dev/null", O_WRONLY);
        if (devnull >= 0) {
            dup2(devnull, STDOUT_FILENO);
            close(devnull);
        }
        if (pass_fd >= 0) {
            /* Clear FD_CLOEXEC so virsh inherits pass_fd */
            int flags = fcntl(pass_fd, F_GETFD);
            if (flags >= 0) fcntl(pass_fd, F_SETFD, flags & ~FD_CLOEXEC);
            char fdbuf[16];
            snprintf(fdbuf, sizeof(fdbuf), "%d", pass_fd);
            execlp("virsh", "virsh", "-c", "qemu:///system",
                   "qemu-monitor-command", vm_name,
                   "--pass-fds", fdbuf, json_cmd, (char *)NULL);
        } else {
            execlp("virsh", "virsh", "-c", "qemu:///system",
                   "qemu-monitor-command", vm_name, json_cmd, (char *)NULL);
        }
        _exit(127);
    }
    int status = 0;
    while (waitpid(pid, &status, 0) < 0) {
        if (errno != EINTR) return -1;
    }
    return (WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 0 : -1;
}

NtHdaMpQemu *nt_hda_mpqemu_attach_virsh(NtHdaCore *hda,
                                        const char *vm_name,
                                        const char *pci_bus,
                                        const char *pci_addr,
                                        const char *dev_id) {
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv) < 0) {
        return NULL;
    }

    const char *id = (dev_id && dev_id[0]) ? dev_id : "nthda0";
    char fdname[96];
    snprintf(fdname, sizeof(fdname), "%s_fd", id);

    char cmd[512];
    snprintf(cmd, sizeof(cmd),
             "{\"execute\":\"getfd\",\"arguments\":{\"fdname\":\"%s\"}}", fdname);
    if (run_virsh_qmp(vm_name, cmd, sv[0]) != 0) {
        fprintf(stderr, "nt-hda: virsh getfd failed for VM '%s'\n", vm_name);
        close(sv[0]);
        close(sv[1]);
        return NULL;
    }
    close(sv[0]);

    NtHdaMpQemu *t = nt_hda_mpqemu_create(hda, sv[1]);
    if (!t) {
        close(sv[1]);
        return NULL;
    }
    snprintf(t->virsh_vm, sizeof(t->virsh_vm), "%s", vm_name);
    snprintf(t->dev_id, sizeof(t->dev_id), "%s", id);

    if (pci_bus && pci_bus[0] && pci_addr && pci_addr[0]) {
        snprintf(cmd, sizeof(cmd),
                 "{\"execute\":\"device_add\",\"arguments\":{"
                 "\"driver\":\"x-pci-proxy-dev\",\"id\":\"%s\",\"bus\":\"%s\",\"addr\":\"%s\",\"fd\":\"%s\"}}",
                 id, pci_bus, pci_addr, fdname);
    } else if (pci_bus && pci_bus[0]) {
        snprintf(cmd, sizeof(cmd),
                 "{\"execute\":\"device_add\",\"arguments\":{"
                 "\"driver\":\"x-pci-proxy-dev\",\"id\":\"%s\",\"bus\":\"%s\",\"fd\":\"%s\"}}",
                 id, pci_bus, fdname);
    } else {
        snprintf(cmd, sizeof(cmd),
                 "{\"execute\":\"device_add\",\"arguments\":{"
                 "\"driver\":\"x-pci-proxy-dev\",\"id\":\"%s\",\"fd\":\"%s\"}}",
                 id, fdname);
    }

    /* Spawn async child for device_add so serve() answers QEMU's synchronous PCI probe */
    pid_t pid = fork();
    if (pid < 0) {
        nt_hda_mpqemu_destroy(t);
        return NULL;
    }
    if (pid == 0) {
        close(sv[1]);
        int devnull = open("/dev/null", O_WRONLY);
        if (devnull >= 0) {
            dup2(devnull, STDOUT_FILENO);
            close(devnull);
        }
        execlp("virsh", "virsh", "-c", "qemu:///system",
               "qemu-monitor-command", vm_name, cmd, (char *)NULL);
        _exit(127);
    }
    t->virsh_add_pid = pid;
    return t;
}

int nt_hda_mpqemu_serve(NtHdaMpQemu *t, volatile sig_atomic_t *quit) {
    int qmp_reply_pending = (t->qmp_fd >= 0);
    promote_transport_rt();

    while (!quit || !*quit) {
        struct pollfd pfds[2];
        int nfds = 1;
        pfds[0].fd     = t->sock_fd;
        pfds[0].events = POLLIN;
        if (qmp_reply_pending && t->qmp_fd >= 0) {
            pfds[1].fd     = t->qmp_fd;
            pfds[1].events = POLLIN;
            nfds = 2;
        }

        int prc = poll(pfds, (nfds_t)nfds, 100);
        if (prc < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (prc == 0) {
            if (t->virsh_add_pid > 0) {
                int st = 0;
                if (waitpid(t->virsh_add_pid, &st, WNOHANG) == t->virsh_add_pid) {
                    t->virsh_add_pid = 0;
                    if (WIFEXITED(st) && WEXITSTATUS(st) == 0) {
                        fprintf(stderr, "nt-hda: virsh device_add '%s' on '%s' succeeded\n",
                                t->dev_id, t->virsh_vm);
                    } else {
                        fprintf(stderr, "nt-hda: virsh device_add '%s' on '%s' failed\n",
                                t->dev_id, t->virsh_vm);
                        return -1;
                    }
                }
            }
            continue;
        }

        if (nfds == 2 && (pfds[1].revents & POLLIN)) {
            char line[4096];
            if (qmp_read_line(t->qmp_fd, line, sizeof(line)) == 0) {
                if (!strstr(line, "\"event\"")) {
                    qmp_reply_pending = 0;
                    if (strstr(line, "\"error\"")) {
                        fprintf(stderr, "nt-hda: QMP device_add error: %s", line);
                        return -1;
                    }
                    fprintf(stderr, "nt-hda: QMP device_add '%s' succeeded\n", t->dev_id);
                }
            }
        }

        if (!(pfds[0].revents & (POLLIN | POLLHUP | POLLERR))) continue;

        MpWireMsg msg;
        memset(&msg, 0, sizeof(msg));
        int fds[MPQEMU_MAX_FDS];
        int nfds_rx = 0;

        int r = recv_exact(t->sock_fd, &msg, MP_HDR_SIZE, fds, &nfds_rx);
        if (r <= 0) {
            t->peer_closed = 1;
            break; /* EOF or error */
        }

        if (msg.size > sizeof(msg.data)) {
            fprintf(stderr, "nt-hda: invalid mpqemu payload size %llu\n",
                    (unsigned long long)msg.size);
            for (int i = 0; i < nfds_rx; i++) close(fds[i]);
            return -1;
        }
        if (msg.size > 0) {
            if (recv_exact(t->sock_fd, &msg.data, (size_t)msg.size, NULL, NULL) <= 0) {
                for (int i = 0; i < nfds_rx; i++) close(fds[i]);
                break;
            }
        }

        switch (msg.cmd) {
        case MPQEMU_CMD_SYNC_SYSMEM: {
            nt_hda_mem_clear(t->hda);
            for (int i = 0; i < nfds_rx; i++) {
                if (nt_hda_mem_add_fd(t->hda,
                                      msg.data.sysmem.gpas[i],
                                      msg.data.sysmem.sizes[i],
                                      fds[i],
                                      msg.data.sysmem.offsets[i]) != 0) {
                    fprintf(stderr, "nt-hda: mmap guest RAM region %d (gpa=0x%llx size=0x%llx) failed: %s\n",
                            i,
                            (unsigned long long)msg.data.sysmem.gpas[i],
                            (unsigned long long)msg.data.sysmem.sizes[i],
                            strerror(errno));
                    close(fds[i]);
                }
            }
            /* No reply expected for SYNC_SYSMEM */
            break;
        }
        case MPQEMU_CMD_SET_IRQFD: {
            if (nfds_rx >= 2) {
                if (t->resample_started) {
                    uint8_t b = 1;
                    ssize_t wr = write(t->stop_pipe[1], &b, 1);
                    (void)wr;
                    pthread_join(t->resample_thr, NULL);
                    t->resample_started = 0;
                    uint8_t drain;
                    while (read(t->stop_pipe[0], &drain, 1) > 0) { break; }
                }
                if (t->intr_fd >= 0) close(t->intr_fd);
                if (t->resample_fd >= 0) close(t->resample_fd);
                t->intr_fd     = fds[0];
                t->resample_fd = fds[1];
                for (int i = 2; i < nfds_rx; i++) close(fds[i]);
                if (pthread_create(&t->resample_thr, NULL, resample_thread_fn, t) == 0) {
                    t->resample_started = 1;
                }
            } else {
                for (int i = 0; i < nfds_rx; i++) close(fds[i]);
            }
            /* No reply expected for SET_IRQFD */
            break;
        }
        case MPQEMU_CMD_PCI_CFGREAD: {
            uint32_t v = pci_cfg_read(t, msg.data.pci.addr, msg.data.pci.len);
            if (send_ret(t->sock_fd, v) < 0) return -1;
            break;
        }
        case MPQEMU_CMD_PCI_CFGWRITE: {
            pci_cfg_write(t, msg.data.pci.addr, msg.data.pci.val, msg.data.pci.len);
            if (send_ret(t->sock_fd, 0) < 0) return -1;
            break;
        }
        case MPQEMU_CMD_BAR_READ: {
            uint32_t off = (uint32_t)(msg.data.bar.addr & (NT_HDA_BAR0_SIZE - 1u));
            uint64_t v = nt_hda_core_mmio_read(t->hda, off, msg.data.bar.size);
            if (send_ret(t->sock_fd, v) < 0) return -1;
            break;
        }
        case MPQEMU_CMD_BAR_WRITE: {
            uint32_t off = (uint32_t)(msg.data.bar.addr & (NT_HDA_BAR0_SIZE - 1u));
            nt_hda_core_mmio_write(t->hda, off, msg.data.bar.val, msg.data.bar.size);
            if (send_ret(t->sock_fd, 0) < 0) return -1;
            break;
        }
        case MPQEMU_CMD_DEVICE_RESET: {
            nt_hda_core_reset(t->hda);
            if (send_ret(t->sock_fd, 0) < 0) return -1;
            break;
        }
        default:
            fprintf(stderr, "nt-hda: unknown mpqemu cmd %d\n", msg.cmd);
            for (int i = 0; i < nfds_rx; i++) close(fds[i]);
            return -1;
        }
    }
    return 0;
}

void nt_hda_mpqemu_destroy(NtHdaMpQemu *t) {
    if (!t) return;
    if (t->virsh_add_pid > 0) {
        int st = 0;
        waitpid(t->virsh_add_pid, &st, 0);
        t->virsh_add_pid = 0;
    }
    if (t->virsh_vm[0] && t->dev_id[0] && !t->peer_closed) {
        char cmd[256];
        snprintf(cmd, sizeof(cmd),
                 "{\"execute\":\"device_del\",\"arguments\":{\"id\":\"%s\"}}", t->dev_id);
        (void)run_virsh_qmp(t->virsh_vm, cmd, -1);
    }
    if (t->qmp_fd >= 0 && t->dev_id[0]) {
        char cmd[256], line[4096];
        snprintf(cmd, sizeof(cmd),
                 "{\"execute\":\"device_del\",\"arguments\":{\"id\":\"%s\"}}\n", t->dev_id);
        (void)qmp_exec(t->qmp_fd, cmd, -1, line, sizeof(line));
        close(t->qmp_fd);
        t->qmp_fd = -1;
    }
    if (t->resample_started) {
        uint8_t b = 1;
        ssize_t wr = write(t->stop_pipe[1], &b, 1);
        (void)wr;
        pthread_join(t->resample_thr, NULL);
        t->resample_started = 0;
    }
    if (t->intr_fd >= 0)     close(t->intr_fd);
    if (t->resample_fd >= 0) close(t->resample_fd);
    if (t->sock_fd >= 0)     close(t->sock_fd);
    if (t->stop_pipe[0] >= 0) close(t->stop_pipe[0]);
    if (t->stop_pipe[1] >= 0) close(t->stop_pipe[1]);
    free(t);
}
