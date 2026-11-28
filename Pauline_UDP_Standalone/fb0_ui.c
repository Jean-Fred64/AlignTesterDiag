/*
 * fb0_ui.c - Lightweight 128x64 1-bpp OLED (/dev/fb0) live telemetry UI
 *            for Pauline_UDP_Standalone (DE10-Nano Pauline).
 *
 * Framebuffer layout matches Pauline's /dev/fb0 (128x64 monochrome, 1024 bytes,
 * row-major, LSB-first per byte: bit (x & 7) at offset ((y * 128) + x) / 8).
 *
 * High-contrast black background layout:
 *   y= 0.. 6 : "PAULINE UDP :9000"
 *   y= 8..14 : "IP 192.168.1.28" (+ "MTR" badge when motor is on)
 *   y=16     : 1px horizontal divider
 *   y=19..32 : Double-size (2x) "T:XX  H:X"
 *   y=35..48 : Double-size (2x) "XXX.X RPM"
 *   y=51     : 1px horizontal divider
 *   y=53..63 : Action badge (IDLE/READ/WRITE/ERASE/SEEK) + bitrate (250k/500k)
 */

#define _GNU_SOURCE
#include "fb0_ui.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define FB0_DEVICE_PATH "/dev/fb0"
#define TTY1_DEVICE_PATH "/dev/tty1"
#define FB0_MIN_REFRESH_MS 80ULL
#define FB0_IP_REFRESH_MS  5000ULL

/* ============================================================================
 * Compact 5x7 ASCII Bitmap Font (column-major, 5 bytes/glyph, bit 0 = top row)
 * Covers printable ASCII 0x20 (' ') through 0x5F ('_'). Lowercase mapped to upper.
 * ============================================================================ */

static const uint8_t FONT_5X7[64][5] = {
    /* 0x20 ' ' */ {0x00, 0x00, 0x00, 0x00, 0x00},
    /* 0x21 '!' */ {0x00, 0x00, 0x5F, 0x00, 0x00},
    /* 0x22 '"' */ {0x00, 0x07, 0x00, 0x07, 0x00},
    /* 0x23 '#' */ {0x14, 0x7F, 0x14, 0x7F, 0x14},
    /* 0x24 '$' */ {0x24, 0x2A, 0x7F, 0x2A, 0x12},
    /* 0x25 '%' */ {0x23, 0x13, 0x08, 0x64, 0x62},
    /* 0x26 '&' */ {0x36, 0x49, 0x55, 0x22, 0x50},
    /* 0x27 ''' */ {0x00, 0x05, 0x03, 0x00, 0x00},
    /* 0x28 '(' */ {0x00, 0x1C, 0x22, 0x41, 0x00},
    /* 0x29 ')' */ {0x00, 0x41, 0x22, 0x1C, 0x00},
    /* 0x2A '*' */ {0x14, 0x08, 0x3E, 0x08, 0x14},
    /* 0x2B '+' */ {0x08, 0x08, 0x3E, 0x08, 0x08},
    /* 0x2C ',' */ {0x00, 0x50, 0x30, 0x00, 0x00},
    /* 0x2D '-' */ {0x08, 0x08, 0x08, 0x08, 0x08},
    /* 0x2E '.' */ {0x00, 0x60, 0x60, 0x00, 0x00},
    /* 0x2F '/' */ {0x20, 0x10, 0x08, 0x04, 0x02},
    /* 0x30 '0' */ {0x3E, 0x51, 0x49, 0x45, 0x3E},
    /* 0x31 '1' */ {0x00, 0x42, 0x7F, 0x40, 0x00},
    /* 0x32 '2' */ {0x42, 0x61, 0x51, 0x49, 0x46},
    /* 0x33 '3' */ {0x21, 0x41, 0x45, 0x4B, 0x31},
    /* 0x34 '4' */ {0x18, 0x14, 0x12, 0x7F, 0x10},
    /* 0x35 '5' */ {0x27, 0x45, 0x45, 0x45, 0x39},
    /* 0x36 '6' */ {0x3C, 0x4A, 0x49, 0x49, 0x30},
    /* 0x37 '7' */ {0x01, 0x71, 0x09, 0x05, 0x03},
    /* 0x38 '8' */ {0x36, 0x49, 0x49, 0x49, 0x36},
    /* 0x39 '9' */ {0x06, 0x49, 0x49, 0x29, 0x1E},
    /* 0x3A ':' */ {0x00, 0x36, 0x36, 0x00, 0x00},
    /* 0x3B ';' */ {0x00, 0x56, 0x36, 0x00, 0x00},
    /* 0x3C '<' */ {0x08, 0x14, 0x22, 0x41, 0x00},
    /* 0x3D '=' */ {0x14, 0x14, 0x14, 0x14, 0x14},
    /* 0x3E '>' */ {0x00, 0x41, 0x22, 0x14, 0x08},
    /* 0x3F '?' */ {0x02, 0x01, 0x51, 0x09, 0x06},
    /* 0x40 '@' */ {0x32, 0x49, 0x79, 0x41, 0x3E},
    /* 0x41 'A' */ {0x7E, 0x11, 0x11, 0x11, 0x7E},
    /* 0x42 'B' */ {0x7F, 0x49, 0x49, 0x49, 0x36},
    /* 0x43 'C' */ {0x3E, 0x41, 0x41, 0x41, 0x22},
    /* 0x44 'D' */ {0x7F, 0x41, 0x41, 0x22, 0x1C},
    /* 0x45 'E' */ {0x7F, 0x49, 0x49, 0x49, 0x41},
    /* 0x46 'F' */ {0x7F, 0x09, 0x09, 0x09, 0x01},
    /* 0x47 'G' */ {0x3E, 0x41, 0x49, 0x49, 0x7A},
    /* 0x48 'H' */ {0x7F, 0x08, 0x08, 0x08, 0x7F},
    /* 0x49 'I' */ {0x00, 0x41, 0x7F, 0x41, 0x00},
    /* 0x4A 'J' */ {0x20, 0x40, 0x41, 0x3F, 0x01},
    /* 0x4B 'K' */ {0x7F, 0x08, 0x14, 0x22, 0x41},
    /* 0x4C 'L' */ {0x7F, 0x40, 0x40, 0x40, 0x40},
    /* 0x4D 'M' */ {0x7F, 0x02, 0x0C, 0x02, 0x7F},
    /* 0x4E 'N' */ {0x7F, 0x04, 0x08, 0x10, 0x7F},
    /* 0x4F 'O' */ {0x3E, 0x41, 0x41, 0x41, 0x3E},
    /* 0x50 'P' */ {0x7F, 0x09, 0x09, 0x09, 0x06},
    /* 0x51 'Q' */ {0x3E, 0x41, 0x51, 0x21, 0x5E},
    /* 0x52 'R' */ {0x7F, 0x09, 0x19, 0x29, 0x46},
    /* 0x53 'S' */ {0x46, 0x49, 0x49, 0x49, 0x31},
    /* 0x54 'T' */ {0x01, 0x01, 0x7F, 0x01, 0x01},
    /* 0x55 'U' */ {0x3F, 0x40, 0x40, 0x40, 0x3F},
    /* 0x56 'V' */ {0x1F, 0x20, 0x40, 0x20, 0x1F},
    /* 0x57 'W' */ {0x3F, 0x40, 0x38, 0x40, 0x3F},
    /* 0x58 'X' */ {0x63, 0x14, 0x08, 0x14, 0x63},
    /* 0x59 'Y' */ {0x07, 0x08, 0x70, 0x08, 0x07},
    /* 0x5A 'Z' */ {0x61, 0x51, 0x49, 0x45, 0x43},
    /* 0x5B '[' */ {0x00, 0x7F, 0x41, 0x41, 0x00},
    /* 0x5C '\' */ {0x02, 0x04, 0x08, 0x10, 0x20},
    /* 0x5D ']' */ {0x00, 0x41, 0x41, 0x7F, 0x00},
    /* 0x5E '^' */ {0x04, 0x02, 0x01, 0x02, 0x04},
    /* 0x5F '_' */ {0x40, 0x40, 0x40, 0x40, 0x40},
};

/* ============================================================================
 * Module State
 * ============================================================================ */

static int g_fb_fd = -1;
static int g_udp_port = 9000;
static uint8_t g_last_fb[FB0_UI_BUFSIZE];
static bool g_has_last_fb = false;
static uint64_t g_last_flush_ms = 0;
static uint64_t g_last_ip_check_ms = 0;
static char g_cached_ip[32] = "NO IP";

static uint64_t ui_monotonic_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static void fb_hide_cursor(void) {
    int fd = open(TTY1_DEVICE_PATH, O_WRONLY | O_NONBLOCK);
    if (fd >= 0) {
        ssize_t r = write(fd, "\033[?25l", 6);
        (void)r;
        close(fd);
    }
}

static void refresh_local_ip(void) {
    struct ifaddrs *addrs = NULL;
    if (getifaddrs(&addrs) != 0 || !addrs) {
        return;
    }

    char fallback[32] = "";
    char eth0_ip[32] = "";

    for (struct ifaddrs *it = addrs; it != NULL; it = it->ifa_next) {
        if (!it->ifa_addr || it->ifa_addr->sa_family != AF_INET) {
            continue;
        }
        if (it->ifa_name && strcmp(it->ifa_name, "lo") == 0) {
            continue;
        }
        const struct sockaddr_in *sa = (const struct sockaddr_in *)it->ifa_addr;
        char buf[INET_ADDRSTRLEN];
        if (!inet_ntop(AF_INET, &sa->sin_addr, buf, sizeof(buf))) {
            continue;
        }
        if (it->ifa_name && strcmp(it->ifa_name, "eth0") == 0) {
            snprintf(eth0_ip, sizeof(eth0_ip), "%s", buf);
            break;
        }
        if (fallback[0] == '\0') {
            snprintf(fallback, sizeof(fallback), "%s", buf);
        }
    }

    freeifaddrs(addrs);

    if (eth0_ip[0] != '\0') {
        snprintf(g_cached_ip, sizeof(g_cached_ip), "%s", eth0_ip);
    } else if (fallback[0] != '\0') {
        snprintf(g_cached_ip, sizeof(g_cached_ip), "%s", fallback);
    } else {
        snprintf(g_cached_ip, sizeof(g_cached_ip), "NO IP");
    }
}

/* ============================================================================
 * 1-bpp Framebuffer Drawing Primitives
 * ============================================================================ */

static inline void fb_set_pixel(uint8_t *fb, int x, int y, int on) {
    if (x < 0 || x >= FB0_UI_WIDTH || y < 0 || y >= FB0_UI_HEIGHT) {
        return;
    }
    int off = ((y * FB0_UI_WIDTH) + x) >> 3;
    uint8_t mask = (uint8_t)(1u << (x & 7));
    if (on) {
        fb[off] |= mask;
    } else {
        fb[off] &= (uint8_t)~mask;
    }
}

static void fb_hline(uint8_t *fb, int x0, int x1, int y, int on) {
    for (int x = x0; x <= x1; x++) {
        fb_set_pixel(fb, x, y, on);
    }
}

static void fb_fill_rect(uint8_t *fb, int x0, int y0, int x1, int y1, int on) {
    for (int y = y0; y <= y1; y++) {
        for (int x = x0; x <= x1; x++) {
            fb_set_pixel(fb, x, y, on);
        }
    }
}

static void fb_draw_rect(uint8_t *fb, int x0, int y0, int x1, int y1, int on) {
    fb_hline(fb, x0, x1, y0, on);
    fb_hline(fb, x0, x1, y1, on);
    for (int y = y0; y <= y1; y++) {
        fb_set_pixel(fb, x0, y, on);
        fb_set_pixel(fb, x1, y, on);
    }
}

static const uint8_t *glyph_for_char(char c) {
    if (c >= 'a' && c <= 'z') {
        c = (char)(c - 'a' + 'A');
    }
    if (c < 0x20 || c > 0x5F) {
        c = ' ';
    }
    return FONT_5X7[(unsigned char)c - 0x20];
}

static void fb_draw_text(uint8_t *fb, int x, int y, const char *s, int scale, int on) {
    int cx = x;
    int step = 6 * scale;
    while (*s) {
        const uint8_t *g = glyph_for_char(*s++);
        for (int col = 0; col < 5; col++) {
            uint8_t bits = g[col];
            for (int row = 0; row < 7; row++) {
                if (bits & (1u << row)) {
                    if (scale == 1) {
                        fb_set_pixel(fb, cx + col, y + row, on);
                    } else {
                        for (int dy = 0; dy < scale; dy++) {
                            for (int dx = 0; dx < scale; dx++) {
                                fb_set_pixel(fb, cx + col * scale + dx, y + row * scale + dy, on);
                            }
                        }
                    }
                }
            }
        }
        cx += step;
    }
}

static const char *action_name(fb0_action_t act) {
    switch (act) {
        case FB0_ACT_READ:  return "READ";
        case FB0_ACT_WRITE: return "WRITE";
        case FB0_ACT_ERASE: return "ERASE";
        case FB0_ACT_SEEK:  return "SEEK";
        case FB0_ACT_IDLE:
        default:            return "IDLE";
    }
}

/* ============================================================================
 * Public API
 * ============================================================================ */

bool fb0_ui_init(int udp_port) {
    g_udp_port = (udp_port > 0) ? udp_port : 9000;

    if (g_fb_fd >= 0) {
        return true;
    }

    struct stat st;
    if (stat(FB0_DEVICE_PATH, &st) != 0) {
        return false;
    }

    g_fb_fd = open(FB0_DEVICE_PATH, O_RDWR);
    if (g_fb_fd < 0) {
        return false;
    }

    g_has_last_fb = false;
    g_last_flush_ms = 0;
    g_last_ip_check_ms = ui_monotonic_ms();
    fb_hide_cursor();
    refresh_local_ip();
    return true;
}

void fb0_ui_close(void) {
    if (g_fb_fd >= 0) {
        close(g_fb_fd);
        g_fb_fd = -1;
    }
    g_has_last_fb = false;
}

void fb0_ui_render(uint8_t *fb, const fb0_telemetry_t *state, const char *ip_str) {
    memset(fb, 0x00, FB0_UI_BUFSIZE);

    int port = (state && state->port > 0) ? state->port : g_udp_port;
    const char *ip = (ip_str && ip_str[0]) ? ip_str : "NO IP";

    /* --- Top banner (y=0..15): title + UDP port + local IP --- */
    char hdr[32];
    snprintf(hdr, sizeof(hdr), "PAULINE UDP :%d", port);
    fb_draw_text(fb, 1, 0, hdr, 1, 1);

    char ip_line[32];
    snprintf(ip_line, sizeof(ip_line), "IP %s", ip);
    fb_draw_text(fb, 1, 8, ip_line, 1, 1);

    if (state && state->motor_on) {
        /* Small solid "MTR" indicator on top-right when motor is spinning */
        fb_fill_rect(fb, 108, 7, 127, 15, 1);
        fb_draw_text(fb, 110, 8, "MTR", 1, 0);
    }

    fb_hline(fb, 0, FB0_UI_WIDTH - 1, 16, 1);

    /* --- Center telemetry in double size (2x: 10x14 px, 12px pitch) --- */
    char trk_line[24];
    if (state && state->track >= 0 && state->track <= 99) {
        snprintf(trk_line, sizeof(trk_line), "T:%02d  H:%u", state->track, (unsigned)(state->head & 1u));
    } else {
        snprintf(trk_line, sizeof(trk_line), "T:--  H:%u", state ? (unsigned)(state->head & 1u) : 0u);
    }
    int trk_px = (int)strlen(trk_line) * 12 - 2;
    int trk_x = (trk_px < FB0_UI_WIDTH) ? (FB0_UI_WIDTH - trk_px) / 2 : 0;
    fb_draw_text(fb, trk_x, 19, trk_line, 2, 1);

    char rpm_line[24];
    if (state && state->rpm > 1.0f && state->rpm < 1000.0f) {
        snprintf(rpm_line, sizeof(rpm_line), "%5.1f RPM", (double)state->rpm);
    } else {
        snprintf(rpm_line, sizeof(rpm_line), "---.- RPM");
    }
    int rpm_px = (int)strlen(rpm_line) * 12 - 2;
    int rpm_x = (rpm_px < FB0_UI_WIDTH) ? (FB0_UI_WIDTH - rpm_px) / 2 : 0;
    fb_draw_text(fb, rpm_x, 35, rpm_line, 2, 1);

    /* --- Bottom bar (y=51..63): action badge + bitrate --- */
    fb_hline(fb, 0, FB0_UI_WIDTH - 1, 51, 1);

    fb0_action_t act = state ? state->action : FB0_ACT_IDLE;
    const char *act_str = action_name(act);
    int act_w = (int)strlen(act_str) * 6 - 1;
    int pill_x1 = act_w + 8;
    if (act == FB0_ACT_IDLE) {
        /* Outline badge for IDLE (low pixel burn) */
        fb_draw_rect(fb, 0, 53, pill_x1, 63, 1);
        fb_draw_text(fb, 4, 55, act_str, 1, 1);
    } else {
        /* High-contrast solid white badge for active operations */
        fb_fill_rect(fb, 0, 53, pill_x1, 63, 1);
        fb_set_pixel(fb, 0, 53, 0);
        fb_set_pixel(fb, pill_x1, 53, 0);
        fb_set_pixel(fb, 0, 63, 0);
        fb_set_pixel(fb, pill_x1, 63, 0);
        fb_draw_text(fb, 4, 55, act_str, 1, 0);
    }

    char rate_str[16];
    if (state && state->bitrate_kbps == 500u) {
        snprintf(rate_str, sizeof(rate_str), "RATE:500k");
    } else if (state && state->bitrate_kbps == 250u) {
        snprintf(rate_str, sizeof(rate_str), "RATE:250k");
    } else {
        snprintf(rate_str, sizeof(rate_str), "RATE:---");
    }
    int rate_px = (int)strlen(rate_str) * 6 - 1;
    int rate_x = FB0_UI_WIDTH - rate_px - 1;
    fb_draw_text(fb, rate_x, 55, rate_str, 1, 1);
}

void fb0_ui_update(const fb0_telemetry_t *state, bool force) {
    if (g_fb_fd < 0 || !state) {
        return;
    }

    uint64_t now_ms = ui_monotonic_ms();
    if (!force && g_has_last_fb && (now_ms - g_last_flush_ms) < FB0_MIN_REFRESH_MS) {
        return;
    }

    if ((now_ms - g_last_ip_check_ms) >= FB0_IP_REFRESH_MS) {
        refresh_local_ip();
        g_last_ip_check_ms = now_ms;
    }

    uint8_t fb[FB0_UI_BUFSIZE];
    fb0_ui_render(fb, state, g_cached_ip);

    if (g_has_last_fb && memcmp(fb, g_last_fb, FB0_UI_BUFSIZE) == 0) {
        return;
    }

    if (lseek(g_fb_fd, 0, SEEK_SET) >= 0) {
        ssize_t wr = write(g_fb_fd, fb, FB0_UI_BUFSIZE);
        if (wr == FB0_UI_BUFSIZE) {
            memcpy(g_last_fb, fb, FB0_UI_BUFSIZE);
            g_has_last_fb = true;
            g_last_flush_ms = now_ms;
        }
    }
}
