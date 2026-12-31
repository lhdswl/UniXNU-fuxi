/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The size iOS renders at when it differs from the panel (boot-args fuxi-canvas=<width> fuxi-canvas-h=<height>); the DPU scales it to the
 * panel's 1080x2400. Without both arguments, or outside the range the display pipes are checked for, iOS renders at the panel's size. */
#ifndef FUXI_CANVAS_H
#define FUXI_CANVAS_H
#include <pexpert/pexpert.h>
#include <stdint.h>
#define FUXI_PANEL_W 1080u
#define FUXI_PANEL_H 2400u
static inline bool fuxi_canvas(uint32_t *w, uint32_t *h) {
    uint32_t cw = 0, ch = 0;
    if (!PE_parse_boot_argn("fuxi-canvas", &cw, sizeof(cw)) || !PE_parse_boot_argn("fuxi-canvas-h", &ch, sizeof(ch))) return false;
    if (cw < FUXI_PANEL_W || cw > 1290 || ch < FUXI_PANEL_H || ch > 2796 || (cw == FUXI_PANEL_W && ch == FUXI_PANEL_H)) return false;
    *w = cw;
    *h = ch;
    return true;
}
#endif
