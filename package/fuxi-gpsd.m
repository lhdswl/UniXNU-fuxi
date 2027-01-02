/* SPDX-License-Identifier: MIT */
/* The GNSS daemon of a phone whose receiver is in the modem: Mach service com.apple.gpsd on the modem's QMI location service (/dev/fuxi_gnss,
 * FuxiGnss.c). board.toml text_fixups makes locationd use this service; an iPhone 17's own path is Apple's PDS service, which only Apple's modem
 * firmware has.
 *
 * locationd talks to it through CoreGPS.framework: NSXPC with onData: in both directions, proto.gpsd.Request one way, proto.gpsd.Indication the other.
 * Field numbers and meanings are those of gpsd in 24A446, QMI numbers those of Qualcomm's location_service_v02.h.
 *
 * The receiver runs between START and STOP only. Outside a session no event is registered with the modem, so it never wakes the phone. Fixes come by
 * themselves once a second; this process sleeps in between. */
#import <Foundation/Foundation.h>
#include <dispatch/dispatch.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <os/log.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "FuxiGnss.h"

/* The iOS SDK marks the call unavailable to apps; daemons use it. */
@protocol MachListener
- (id)initWithMachServiceName:(NSString *)name;
@end
@interface NSXPCConnection (Entitlement)
- (id)valueForEntitlement:(NSString *)name;
@end
@protocol GPSXPCProtocol                                            /* CoreGPS.framework */
- (void)onData:(NSData *)data;
@end

enum { kStart = 1, kStop = 2, kInjectPosition = 8, kInjectTime = 9, kExit = 36 };                    /* proto.gpsd.Request.Type */
enum { kPvtm = 1, kStopCompleted = 20, kStartCompleted = 22 };                                        /* proto.gpsd.Indication.Type */
enum { kSuccess = 1, kUnavailable = 8, kFailed = 9 };                                   /* proto.gnss.Result */
enum { kRegEvents = 0x21, kLocStart = 0x22, kLocStop = 0x23, kPositionReport = 0x24, kLocInjectTime = 0x38, kLocInjectPosition = 0x39, kLocLock = 0x3a, kLocMode = 0x4a };
enum { kRequestFlag = 0, kResponseFlag = 2, kIndicationFlag = 4 };                                    /* QMI message flags */
enum { kMaskPosition = 1, kPeriodic = 1, kAccuracyHigh = 3, kIntermediateOff = 2, kStandalone = 4, kLockNone = 1, kSessionSuccess = 0,
    kOneSigma = 63 /* percent; LocApiV02Adapter.cpp injectPosition */ };

static os_log_t gLog;
static dispatch_queue_t gQueue;
static NSXPCConnection *gClient;
static int gDevice = -1;
static uint16_t gTransaction;
static bool gUp, gRunning;

/* ---- buffers: protocol buffers and QMI messages ---- */
struct buf { uint8_t b[1024]; size_t n; };
static void put(struct buf *o, const void *p, size_t n) { if (o->n + n <= sizeof o->b) { memcpy(o->b + o->n, p, n); o->n += n; } }
static void varint(struct buf *o, uint64_t v) { do { uint8_t c = v & 0x7f; v >>= 7; if (v) c |= 0x80; put(o, &c, 1); } while (v); }
static void pbInt(struct buf *o, unsigned field, uint64_t v) { varint(o, field << 3); varint(o, v); }
static void pbDouble(struct buf *o, unsigned field, double v) { varint(o, field << 3 | 1); put(o, &v, 8); }
static void pbFloat(struct buf *o, unsigned field, float v) { varint(o, field << 3 | 5); put(o, &v, 4); }
static void pbMessage(struct buf *o, unsigned field, const struct buf *m) { varint(o, field << 3 | 2); varint(o, m->n); put(o, m->b, m->n); }

struct field { unsigned number; uint64_t value; const uint8_t *data; size_t length; };
/* The next field of a message; false at its end or when it is malformed. */
static bool pbNext(const uint8_t **p, const uint8_t *end, struct field *f)
{
    uint64_t v[2] = {0};
    unsigned wire = 0;
    for (int i = 0; i < 2; ++i) {
        unsigned shift = 0;
        for (;;) {
            if (*p >= end || shift > 63) return false;
            const uint8_t c = *(*p)++;
            v[i] |= (uint64_t)(c & 0x7f) << shift;
            shift += 7;
            if (!(c & 0x80)) break;
        }
        if (i == 0) {
            wire = v[0] & 7;
            if (wire == 1 || wire == 5) {
                const size_t n = wire == 1 ? 8 : 4;
                if ((size_t)(end - *p) < n) return false;
                *f = (struct field){(unsigned)(v[0] >> 3), 0, *p, n};
                memcpy(&f->value, *p, n);
                *p += n;
                return true;
            }
            if (wire != 0 && wire != 2) return false;
        }
    }
    *f = (struct field){(unsigned)(v[0] >> 3), v[1], *p, 0};
    if (wire == 2) {
        if (v[1] > (uint64_t)(end - *p)) return false;
        f->length = (size_t)v[1];
        *p += f->length;
    }
    return true;
}
static double asDouble(uint64_t v) { double d; memcpy(&d, &v, 8); return d; }

static void tlv(struct buf *o, uint8_t type, const void *p, uint16_t n) { put(o, &type, 1); put(o, &n, 2); put(o, p, n); }
static void tlv8(struct buf *o, uint8_t type, uint8_t v) { tlv(o, type, &v, 1); }
static void tlv32(struct buf *o, uint8_t type, uint32_t v) { tlv(o, type, &v, 4); }
static void tlv64(struct buf *o, uint8_t type, uint64_t v) { tlv(o, type, &v, 8); }
static void tlvFloat(struct buf *o, uint8_t type, float v) { tlv(o, type, &v, 4); }
static void tlvDouble(struct buf *o, uint8_t type, double v) { tlv(o, type, &v, 8); }

static bool qmi(uint16_t message, const struct buf *tlvs)
{
    struct buf o = {.n = 0};
    const uint8_t flags = kRequestFlag;
    const uint16_t length = (uint16_t)tlvs->n;
    if (++gTransaction == 0xffff) gTransaction = 1;   /* 0xffff is the kernel's own STOP */
    put(&o, &flags, 1); put(&o, &gTransaction, 2); put(&o, &message, 2); put(&o, &length, 2); put(&o, tlvs->b, tlvs->n);
    if (gUp && write(gDevice, o.b, o.n) == (ssize_t)o.n) return true;
    os_log_error(gLog, "request 0x%{public}x not sent: up %{public}d, %{public}s", message, gUp, strerror(errno));
    return false;
}
static const uint8_t *find(const uint8_t *p, const uint8_t *end, uint8_t type, size_t least)
{
    while (end - p >= 3) {
        const size_t n = (size_t)(p[1] | p[2] << 8);
        if ((size_t)(end - p) < 3 + n) return NULL;
        if (p[0] == type) return n >= least ? p + 3 : NULL;
        p += 3 + n;
    }
    return NULL;
}

/* ---- to locationd ---- */
static uint64_t continuousNs(void) { return clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW); }
static void indicate(const struct buf *m)
{
    if (!gClient) return;
    [(id<GPSXPCProtocol>)[gClient remoteObjectProxyWithErrorHandler:^(NSError *error) { os_log_error(gLog, "send: %{public}@", error); }]
        onData:[NSData dataWithBytes:m->b length:m->n]];
}
static void completed(unsigned type, unsigned result)
{
    struct buf m = {.n = 0};
    pbInt(&m, 1, type); pbInt(&m, 3, continuousNs()); pbInt(&m, type, result);   /* 20 stop_status, 22 start_status */
    indicate(&m);
}

/* One position report of the running session. */
static void position(const uint8_t *p, const uint8_t *end)
{
    const uint8_t *v = find(p, end, 0x01, 4), *lat = find(p, end, 0x10, 8), *lon = find(p, end, 0x11, 8);
    uint32_t status = ~0u;
    if (v) memcpy(&status, v, 4);
    if (status != kSessionSuccess || !lat || !lon) return;
    __block float f = 0;
    float (^number)(uint8_t, float) = ^float(uint8_t type, float other) {
        const uint8_t *q = find(p, end, type, 4);
        if (!q) return other;
        memcpy(&f, q, 4);
        return f;
    };
    const float circular = number(0x12, NAN), ellipsoid = number(0x1a, NAN), sea = number(0x1b, NAN);
    struct buf time = {.n = 0}, place = {.n = 0}, speed = {.n = 0}, fix = {.n = 0}, m = {.n = 0};
    const uint64_t now = continuousNs();

    const uint8_t *gps = find(p, end, 0x27, 6), *leap = find(p, end, 0x26, 1);
    const float unc = number(0x28, NAN);
    if (gps) {
        uint16_t week; uint32_t ms;
        memcpy(&week, gps, 2); memcpy(&ms, gps + 2, 4);
        pbInt(&time, 1, ((uint64_t)week * 604800000ull + ms) * 1000000ull);
        pbFloat(&time, 2, isnan(unc) ? 0 : unc * 1e6f);
    }
    pbInt(&time, 3, leap != NULL);
    pbInt(&time, 4, leap ? *leap : 0);
    pbInt(&time, 5, now);
    pbDouble(&time, 6, (double)now / 1e9);
    pbDouble(&time, 7, isnan(unc) ? 0 : (double)unc / 1e3);

    double degrees;
    memcpy(&degrees, lat, 8); pbDouble(&place, 1, degrees);
    memcpy(&degrees, lon, 8); pbDouble(&place, 2, degrees);
    pbDouble(&place, 3, isnan(ellipsoid) ? 0 : (double)ellipsoid);
    pbDouble(&place, 4, isnan(ellipsoid) || isnan(sea) ? 0 : (double)ellipsoid - (double)sea);
    pbDouble(&place, 5, (double)number(0x1c, -1));
    pbDouble(&place, 6, (double)number(0x14, circular));
    pbDouble(&place, 7, (double)number(0x13, circular));
    pbDouble(&place, 8, (double)number(0x15, 0));
    pbInt(&place, 9, 1);
    static const uint8_t reliability[] = {1, 10, 25, 50, 75};   /* QMI: not set, very low, low, medium, high */
    v = find(p, end, 0x17, 4);
    uint32_t level = 0;
    if (v) memcpy(&level, v, 4);
    pbInt(&place, 10, reliability[level < sizeof reliability ? level : 0]);

    pbDouble(&speed, 1, (double)number(0x18, 0));
    pbDouble(&speed, 2, (double)number(0x19, -1));
    pbDouble(&speed, 3, (double)number(0x1f, 0));
    pbDouble(&speed, 4, (double)number(0x19, -1));
    pbDouble(&speed, 5, (double)number(0x20, 0));
    pbDouble(&speed, 6, (double)number(0x21, -1));

    pbMessage(&fix, 1, &time); pbMessage(&fix, 2, &place); pbMessage(&fix, 3, &speed);
    pbInt(&m, 1, kPvtm); pbInt(&m, 3, now); pbMessage(&m, 4, &fix);
    indicate(&m);
}

/* ---- the session ---- */
static bool begin(void)
{
    struct buf lock = {.n = 0}, mode = {.n = 0}, events = {.n = 0}, start = {.n = 0};
    tlv32(&lock, 0x01, kLockNone);          /* as GnssAdapter::enableCommand: the modem keeps the lock Android left */
    tlv32(&mode, 0x01, kStandalone);
    tlv64(&events, 0x01, kMaskPosition);
    tlv8(&start, 0x01, FUXI_GNSS_SESSION);
    tlv32(&start, 0x10, kPeriodic);
    tlv32(&start, 0x11, kAccuracyHigh);
    tlv32(&start, 0x12, kIntermediateOff);
    tlv32(&start, 0x13, 1000);
    return qmi(kLocLock, &lock) && qmi(kLocMode, &mode) && qmi(kRegEvents, &events) && qmi(kLocStart, &start);
}
static bool end(void)
{
    struct buf events = {.n = 0}, stop = {.n = 0};
    tlv8(&stop, 0x01, FUXI_GNSS_SESSION);
    tlv64(&events, 0x01, 0);
    const bool sent = qmi(kLocStop, &stop);
    return qmi(kRegEvents, &events) && sent;
}
/* locationd's clock is the system's; how well it is known comes with the request (2, ns). */
static void injectTime(const struct field *body)
{
    uint64_t uncertainty = 0;
    const uint8_t *p = body->data, *e = p + body->length;
    for (struct field f; pbNext(&p, e, &f);) if (f.number == 2) uncertainty = f.value;
    struct buf o = {.n = 0};
    tlv64(&o, 0x01, clock_gettime_nsec_np(CLOCK_REALTIME) / 1000000);
    tlv32(&o, 0x02, (uint32_t)(uncertainty / 1000000 + 1));
    (void)qmi(kLocInjectTime, &o);
}
static void injectPosition(const struct field *body)
{
    struct field place = {0};
    const uint8_t *p = body->data, *e = p + body->length;
    for (struct field f; pbNext(&p, e, &f);) if (f.number == 1 && f.length) place = f;
    double v[9] = {0};
    if (!place.length) return;
    p = place.data; e = p + place.length;
    for (struct field f; pbNext(&p, e, &f);) if (f.number < 9 && f.length == 8) v[f.number] = asDouble(f.value);
    if (!(v[6] > 0)) return;
    struct buf o = {.n = 0};
    tlvDouble(&o, 0x10, v[1]); tlvDouble(&o, 0x11, v[2]);
    tlvFloat(&o, 0x12, (float)v[6]); tlv8(&o, 0x13, kOneSigma);
    if (v[5] > 0) { tlvFloat(&o, 0x15, (float)v[3]); tlvFloat(&o, 0x17, (float)v[5]); tlv8(&o, 0x18, kOneSigma); }
    tlv32(&o, 0x1c, 0);
    (void)qmi(kLocInjectPosition, &o);
}
static void request(const uint8_t *p, size_t n)
{
    const uint8_t *e = p + n;
    uint64_t type = 0;
    struct field place = {0}, when = {0};
    for (struct field f; pbNext(&p, e, &f);) {
        if (f.number == 3) type = f.value;
        else if (f.number == 4) place = f;
        else if (f.number == 5) when = f;
    }
    os_log(gLog, "request %{public}llu, running %{public}d, service %{public}d", type, gRunning, gUp);
    switch (type) {
    case kStart:
        gRunning = true;
        if (!gUp || !begin()) completed(kStartCompleted, kUnavailable);
        return;
    case kStop:
        gRunning = false;
        if (!gUp || !end()) completed(kStopCompleted, kSuccess);
        return;
    case kInjectPosition: injectPosition(&place); break;
    case kInjectTime: injectTime(&when); break;
    case kExit: exit(0);
    default: break;
    }
}
static void dropClient(void)
{
    if (!gClient) return;
    gClient = nil;
    if (gRunning) { gRunning = false; (void)end(); }
}

/* ---- from the modem ---- */
static void message(const uint8_t *p, size_t n)
{
    if (n < 7) return;
    const uint8_t flags = p[0];
    const uint16_t id = (uint16_t)(p[3] | p[4] << 8);
    const uint8_t *tlvs = p + 7, *e = p + n;
    if (flags == kIndicationFlag) {
        if (id == kPositionReport && gRunning) position(tlvs, e);
        else os_log_debug(gLog, "indication 0x%{public}x, %{public}zu bytes", id, n);
        return;
    }
    if (flags != kResponseFlag) return;
    const uint8_t *r = find(tlvs, e, 0x02, 4);
    const unsigned result = r ? (unsigned)(r[0] | r[1] << 8) : 1, error = r ? (unsigned)(r[2] | r[3] << 8) : 0xffff;
    os_log(gLog, "response 0x%{public}x: %{public}u, error %{public}u", id, result, error);
    if (id == kLocStart) completed(kStartCompleted, result ? kFailed : kSuccess);
    if (id == kLocStop && (p[1] | p[2] << 8) != 0xffff) completed(kStopCompleted, result ? kFailed : kSuccess);
}
static void record(const uint8_t *p, size_t n)
{
    struct fuxi_gnss_record h;
    memcpy(&h, p, sizeof h);
    if (h.kind == FUXI_GNSS_MESSAGE) { message(p + sizeof h, n - sizeof h); return; }
    gUp = h.kind == FUXI_GNSS_UP;
    os_log(gLog, "location service %{public}s", gUp ? "up" : "down");
    if (gUp && gRunning) (void)begin();     /* the modem restarted under a session */
}

@interface GnssService : NSObject <NSXPCListenerDelegate, GPSXPCProtocol>
@end
@implementation GnssService
- (BOOL)listener:(__unused NSXPCListener *)listener shouldAcceptNewConnection:(NSXPCConnection *)connection
{
    if (![[connection valueForEntitlement:@"com.apple.gpsd"] isEqual:@YES]) return NO;     /* as gpsd does */
    connection.exportedInterface = [NSXPCInterface interfaceWithProtocol:@protocol(GPSXPCProtocol)];
    connection.remoteObjectInterface = [NSXPCInterface interfaceWithProtocol:@protocol(GPSXPCProtocol)];
    connection.exportedObject = self;
    __weak NSXPCConnection *peer = connection;
    connection.invalidationHandler = ^{ dispatch_async(gQueue, ^{ if (gClient == peer) dropClient(); }); };
    dispatch_sync(gQueue, ^{ dropClient(); gClient = connection; });
    [connection resume];
    return YES;
}
- (void)onData:(NSData *)data
{
    dispatch_sync(gQueue, ^{ request(data.bytes, data.length); });
}
@end

int main(void)
{
    gLog = os_log_create("org.unixnu.fuxi", "gpsd");
    gQueue = dispatch_queue_create("gpsd", DISPATCH_QUEUE_SERIAL);
    gDevice = open("/dev/fuxi_gnss", O_RDWR | O_CLOEXEC);
    if (gDevice < 0) os_log_error(gLog, "/dev/fuxi_gnss: %{public}s", strerror(errno));
    static GnssService *service;       /* the listener does not keep its delegate */
    static NSXPCListener *listener;
    service = [GnssService new];
    listener = (NSXPCListener *)[(id<MachListener>)[NSXPCListener alloc] initWithMachServiceName:@"com.apple.gpsd"];
    listener.delegate = service;
    [listener resume];
    if (gDevice >= 0) dispatch_async(dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
        for (;;) {
            uint8_t *b = malloc(20480);
            const ssize_t n = read(gDevice, b, 20480);
            if (n < (ssize_t)sizeof(struct fuxi_gnss_record)) {
                free(b);
                if (n < 0 && errno == EINTR) continue;
                os_log_error(gLog, "read: %{public}zd %{public}s", n, strerror(errno));
                exit(1);
            }
            dispatch_async(gQueue, ^{ record(b, (size_t)n); free(b); });
        }
    });
    dispatch_main();
}
