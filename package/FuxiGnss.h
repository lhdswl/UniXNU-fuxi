/* SPDX-License-Identifier: MIT */
/* The records of /dev/fuxi_gnss, shared by the kernel (FuxiGnss.c) and the GNSS daemon (fuxi-gpsd.m). */
#ifndef FUXI_GNSS_H
#define FUXI_GNSS_H
#include <stdint.h>

enum { FUXI_GNSS_UP = 1, FUXI_GNSS_DOWN = 2, FUXI_GNSS_MESSAGE = 3 };
enum { FUXI_GNSS_SESSION = 1 };      /* the one positioning session the daemon runs */
enum { FUXI_GNSS_UID = 267 };        /* _gpsd */
struct fuxi_gnss_record { uint32_t kind, length; };

#if defined(KERNEL)
#ifdef __cplusplus
extern "C" {
#endif
void fuxi_gnss_start(void);
void fuxi_gnss_server(uint32_t node, uint32_t port, bool present);
void fuxi_gnss_message(const uint8_t *body, uint32_t length);
#ifdef __cplusplus
}
#endif
#endif
#endif
