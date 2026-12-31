/* SPDX-License-Identifier: MIT */
/* /dev/fuxi_gnss: the modem's QMI location service (0x10) for the GNSS daemon (fuxi-gpsd.m).
 *
 * A read returns one record, a header and its payload: the service came up or went down, or one QMI message the modem sent. It sleeps until there
 * is one; the modem's interrupt is the only thing that wakes it. A write sends one QMI message. One process has the device open at a time; when
 * it closes it, the session it may have left running is stopped, so the receiver never runs without a user. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <libkern/OSAtomic.h>
#include <miscfs/devfs/devfs.h>
#include "FuxiGnss.h"

extern int qcom_sdx70_gnss_send_loc(uint32_t node, uint32_t port, const uint8_t *body, uint32_t length) __attribute__((weak_import));

enum { kMaxMessage = 16384, kMaxQueued = 256 * 1024 };
struct record {
    STAILQ_ENTRY(record) next;
    struct fuxi_gnss_record head;
    uint8_t body[];
};
static STAILQ_HEAD(, record) gQueue = STAILQ_HEAD_INITIALIZER(gQueue);
static LCK_GRP_DECLARE(gGroup, "fuxi_gnss");
static LCK_MTX_DECLARE(gLock, &gGroup);
static uint32_t gQueued, gNode, gPort, gDropped;
static bool gUp, gOpen;

/* Under gLock. Without a reader nothing is kept; past the limit the oldest message goes. */
static void push(uint32_t kind, const uint8_t *body, uint32_t length)
{
    if (!gOpen) return;
    struct record *r = kalloc_data(sizeof *r + length, Z_WAITOK | Z_ZERO);
    if (!r) {gDropped++; return;}
    r->head.kind = kind; r->head.length = length;
    if (length) memcpy(r->body, body, length);
    while (gQueued + length > kMaxQueued && !STAILQ_EMPTY(&gQueue)) {
        struct record *old = STAILQ_FIRST(&gQueue);
        STAILQ_REMOVE_HEAD(&gQueue, next);
        gQueued -= old->head.length; gDropped++;
        kfree_data(old, sizeof *old + old->head.length);
    }
    STAILQ_INSERT_TAIL(&gQueue, r, next);
    gQueued += length;
    wakeup(&gQueue);
}

void fuxi_gnss_server(uint32_t node, uint32_t port, bool present)
{
    lck_mtx_lock(&gLock);
    if (present != gUp || node != gNode || port != gPort) {
        gUp = present; gNode = node; gPort = port;
        push(present ? FUXI_GNSS_UP : FUXI_GNSS_DOWN, NULL, 0);
    }
    lck_mtx_unlock(&gLock);
}

void fuxi_gnss_message(const uint8_t *body, uint32_t length)
{
    if (!body || !length || length > kMaxMessage) return;
    lck_mtx_lock(&gLock);
    push(FUXI_GNSS_MESSAGE, body, length);
    lck_mtx_unlock(&gLock);
}

static int gnss_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
    int error = EBUSY;
    lck_mtx_lock(&gLock);
    if (!gOpen) {
        gOpen = true;
        error = 0;
        if (gUp) push(FUXI_GNSS_UP, NULL, 0);
    }
    lck_mtx_unlock(&gLock);
    return error;
}

static int gnss_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
    /* QMI request, transaction 0xffff, QMI_LOC_STOP, 4 bytes: TLV 1 (session), length 1 */
    static const uint8_t stop[] = {0x00, 0xff, 0xff, 0x23, 0x00, 0x04, 0x00, 0x01, 0x01, 0x00, FUXI_GNSS_SESSION};
    lck_mtx_lock(&gLock);
    struct record *r;
    while ((r = STAILQ_FIRST(&gQueue)) != NULL) {
        STAILQ_REMOVE_HEAD(&gQueue, next);
        kfree_data(r, sizeof *r + r->head.length);
    }
    gQueued = 0; gOpen = false;
    const bool up = gUp;
    const uint32_t node = gNode, port = gPort;
    lck_mtx_unlock(&gLock);
    if (up && &qcom_sdx70_gnss_send_loc) (void)qcom_sdx70_gnss_send_loc(node, port, stop, sizeof stop);
    return 0;
}

static int gnss_read(__unused dev_t dev, struct uio *uio, int flags)
{
    lck_mtx_lock(&gLock);
    while (STAILQ_EMPTY(&gQueue)) {
        if (flags & IO_NDELAY) {lck_mtx_unlock(&gLock); return EWOULDBLOCK;}
        const int error = msleep(&gQueue, &gLock, PZERO | PCATCH, "fuxi_gnss", NULL);
        if (error) {lck_mtx_unlock(&gLock); return error;}
    }
    struct record *r = STAILQ_FIRST(&gQueue);
    if (uio_resid(uio) < (user_ssize_t)(sizeof r->head + r->head.length)) {lck_mtx_unlock(&gLock); return EMSGSIZE;}
    STAILQ_REMOVE_HEAD(&gQueue, next);
    gQueued -= r->head.length;
    lck_mtx_unlock(&gLock);
    int error = uiomove((const char *)&r->head, sizeof r->head, uio);
    if (!error && r->head.length) error = uiomove((const char *)r->body, (int)r->head.length, uio);
    kfree_data(r, sizeof *r + r->head.length);
    return error;
}

static int gnss_write(__unused dev_t dev, struct uio *uio, __unused int flags)
{
    const user_ssize_t length = uio_resid(uio);
    if (length <= 0 || length > kMaxMessage) return EMSGSIZE;
    uint8_t *body = kalloc_data((size_t)length, Z_WAITOK);
    if (!body) return ENOMEM;
    int error = uiomove((char *)body, (int)length, uio);
    if (!error) {
        lck_mtx_lock(&gLock);
        const bool up = gUp;
        const uint32_t node = gNode, port = gPort;
        lck_mtx_unlock(&gLock);
        error = up && &qcom_sdx70_gnss_send_loc ? qcom_sdx70_gnss_send_loc(node, port, body, (uint32_t)length) : ENXIO;
    }
    kfree_data(body, (size_t)length);
    return error;
}

static const struct cdevsw gDevice = {
    .d_open = gnss_open, .d_close = gnss_close, .d_read = gnss_read, .d_write = gnss_write, .d_ioctl = eno_ioctl, .d_stop = eno_stop,
    .d_reset = eno_reset, .d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0,
};

void fuxi_gnss_start(void)
{
    const int major = cdevsw_add(-1, &gDevice);
    if (major < 0 || !devfs_make_node(makedev(major, 0), DEVFS_CHAR, FUXI_GNSS_UID, FUXI_GNSS_UID, 0600, "fuxi_gnss")) printf("fuxi-gnss: no /dev/fuxi_gnss\n");
}
