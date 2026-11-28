/*
 * fb0_ui.h - Lightweight 128x64 1-bpp OLED (/dev/fb0) live telemetry UI
 *            for Pauline_UDP_Standalone (DE10-Nano Pauline).
 */

#ifndef PAULINE_FB0_UI_H
#define PAULINE_FB0_UI_H

#include <stdbool.h>
#include <stdint.h>

#define FB0_UI_WIDTH   128
#define FB0_UI_HEIGHT  64
#define FB0_UI_BUFSIZE ((FB0_UI_WIDTH * FB0_UI_HEIGHT) / 8)

typedef enum {
    FB0_ACT_IDLE  = 0,
    FB0_ACT_READ  = 1,
    FB0_ACT_WRITE = 2,
    FB0_ACT_ERASE = 3,
    FB0_ACT_SEEK  = 4
} fb0_action_t;

typedef struct {
    int port;               /* UDP listen port (e.g. 9000) */
    int track;              /* Current track (0..85, <0 if unknown) */
    uint8_t head;           /* Active head / side (0 or 1) */
    bool motor_on;          /* Spindle motor state */
    float rpm;              /* Measured RPM (<= 0.0f if stopped/unknown) */
    fb0_action_t action;    /* Current operation */
    uint16_t bitrate_kbps;  /* Detected data rate: 250, 500, or 0 if unknown */
} fb0_telemetry_t;

/* Probe /dev/fb0 and open it if present. Safe no-op if /dev/fb0 does not exist.
 * Returns true if /dev/fb0 is available and active.
 */
bool fb0_ui_init(int udp_port);

/* Release /dev/fb0 (e.g. when returning control to /usr/sbin/pauline in coexist mode). */
void fb0_ui_close(void);

/* Render telemetry into a 1024-byte 1-bpp LSB-first framebuffer (pure function, testable off-target). */
void fb0_ui_render(uint8_t *fb, const fb0_telemetry_t *state, const char *ip_str);

/* Update /dev/fb0 with the latest telemetry (deduplicated; no-op if /dev/fb0 is not open).
 * Set force=true for state transitions (READ/WRITE/ERASE/SEEK) to bypass rate limiting.
 */
void fb0_ui_update(const fb0_telemetry_t *state, bool force);

#endif /* PAULINE_FB0_UI_H */
