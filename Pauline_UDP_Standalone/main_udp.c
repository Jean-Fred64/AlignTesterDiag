/*
 * Pauline_UDP_Standalone - Low-latency Ethernet UDP Hardware Bridge for DE10-Nano Pauline
 *
 * Matches:
 *   - AlignTesterDiag wire protocol (src/backend/pauline.rs, magic 0x504C4E01, UDP port 9000)
 *   - Pauline FPGA Rev_A register map & write-capable floppy_dumper.vhd / floppy_dma_master.vhd
 *
 * Build static ARM binary (compatible with both armel and armhf rootfs):
 *   arm-linux-gnueabihf-gcc -O2 -Wall -Wextra -static main_udp.c lz4.c fb0_ui.c -o pauline_udp -lpthread
 */

#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include "lz4.h"
#include "fb0_ui.h"

/* ============================================================================
 * Wire Protocol Constants (must match src/backend/pauline.rs)
 * ============================================================================ */

#define PAULINE_DEFAULT_PORT        9000
#define PAULINE_MAGIC               0x504C4E01u
#define PAULINE_PROTO_VERSION       0x01u
#define PAULINE_SAMPLE_FREQ_HZ      50000000u
#define PAULINE_DEFAULT_STEP_US     3000u

#define PAULINE_BUS_SHUGART         0u
#define PAULINE_BUS_IBM_PC          1u

/* Opcodes */
#define CMD_LOCK_HW                 0x01u
#define CMD_UNLOCK_HW               0x02u
#define CMD_DISCONNECT              CMD_UNLOCK_HW
#define CMD_SELECT_DRIVE            0x10u
#define CMD_MOTOR                   0x11u
#define CMD_RECALIBRATE             0x12u
#define CMD_SEEK                    0x13u
#define CMD_READ_TRK00              0x14u
#define CMD_GET_STATUS              0x15u
#define CMD_PANIC_RESET             0x16u
#define CMD_READ_FLUX               0x20u
#define CMD_WRITE_FLUX              0x21u
#define CMD_WRITE_FLUX_CHUNK        0x22u

/* Status codes */
#define STATUS_OK                   0x00u
#define STATUS_ERR_BAD_CMD          0x01u
#define STATUS_ERR_LOCKED           0x02u
#define STATUS_ERR_NOT_LOCKED       0x03u
#define STATUS_ERR_HW_FAIL          0x04u
#define STATUS_ERR_BAD_PARAM        0x05u
#define STATUS_ERR_WPROT            0x06u
#define STATUS_ERR_MISSING_CHUNK    0x07u
#define STATUS_ERR_CRC              0x08u
#define STATUS_ERR_LZ4              0x09u
#define STATUS_ERR_TIMEOUT          0x0Au

#define UDP_HEADER_LEN              7u
#define UDP_RESPONSE_LEN            9u
#define UDP_WRITE_RESP_LEN          16u
#define UDP_WRITE_CHUNK_HDR_LEN     16u
#define UDP_WRITE_CHUNK_MAX_PAYLOAD 1200u
#define UDP_FLUX_HDR_LEN            26u
#define UDP_FLUX_MAX_PAYLOAD        1360u
#define WRITE_FLAG_DC_ERASE         0x01u
#define WRITE_FLAG_HEAD1            0x02u
#define WRITE_FLAG_HAS_HEAD         0x04u

/* Compact 50 MHz flux stream opcodes */
#define FLUX_OP_END                 0x00u
#define FLUX_OP_DELTA_U16           0xFAu
#define FLUX_OP_DELTA_U32           0xFBu
#define FLUX_OP_INDEX               0xFCu

/* Write reassembly limits */
#define MAX_WRITE_COMP_BYTES        (512u * 1024u)
#define MAX_WRITE_RAW_BYTES         (2u * 1024u * 1024u)
#define MAX_WRITE_CHUNKS            512u

/* Lock inactivity timeout (seconds) in exclusive mode */
#define LOCK_TIMEOUT_SEC            60

/* Coexist mode UDP inactivity timeout before releasing FPGA & restoring /usr/sbin/pauline */
#define COEXIST_IDLE_TIMEOUT_MS     30000ULL
#define OFFICIAL_PAULINE_LAUNCH_CMD \
    "/usr/sbin/pauline -home_folder:/home/pauline/Disks_Captures -server >/dev/null 2>&1 &"

/* FPGA write/index hardware safety timeout (ms) */
#define WRITE_HW_TIMEOUT_MS         1500u

/* ============================================================================
 * FPGA Hardware Definitions (from floppy_interface.vhd & fpga.h)
 * ============================================================================ */

#define FPGA_REG_BASE               0xFF200000u
#define FPGA_REG_SIZE               4096u
#define DUMP_DDR3_BASE              (512u * 1024u * 1024u) /* 0x20000000 */
#define DUMP_DDR3_MAX_SIZE          (32u * 1024u * 1024u)  /* 32 MB (~2.56s @ 50 MHz) */

#define DUMP_MUX_SEL_NONE           0u
#define DUMP_MUX_SEL_FLOPPY_O_SEL0  1u
#define DUMP_MUX_SEL_FLOPPY_O_MTON  5u
#define DUMP_MUX_SEL_FLOPPY_O_STEP  6u
#define DUMP_MUX_SEL_FLOPPY_O_DIR   7u
#define DUMP_MUX_SEL_FLOPPY_O_SIDE1 8u
#define DUMP_MUX_SEL_FLOPPY_I_INDEX 9u
#define DUMP_MUX_SEL_FLOPPY_I_PIN02 10u
#define DUMP_MUX_SEL_FLOPPY_I_PIN34 11u
#define DUMP_MUX_SEL_FLOPPY_I_WPT   12u
#define DUMP_MUX_SEL_FLOPPY_I_DATA  13u
#define DUMP_MUX_SEL_EXT_I_IO       30u

#pragma pack(push, 1)
typedef struct {
    volatile uint32_t control_reg;                  /* 0x00 (0)  */
    volatile uint32_t image_base_address_reg[4];    /* 0x04..0x10 */
    volatile uint32_t image_track_size_reg[4];      /* 0x14..0x20 */
    volatile uint32_t in_signal_polarity_reg;       /* 0x24 (9)  */
    volatile uint32_t out_signal_polarity_reg;      /* 0x28 (10) */
    volatile uint32_t image_max_track_reg[4];       /* 0x2C..0x38 */
    volatile uint32_t cur_track_base_address;       /* 0x3C (15) */
    volatile uint32_t address_offset;               /* 0x40 (16) */
    volatile uint32_t RFU_0;                        /* 0x44 (17) */
    volatile uint32_t RFU_1;                        /* 0x48 (18) */
    volatile uint32_t RFU_2;                        /* 0x4C (19) */
    volatile uint32_t drive_config[4];              /* 0x50..0x5C */
    volatile uint32_t drv_index_len[4];             /* 0x60..0x6C */
    volatile uint32_t drv_track_index_start[4];     /* 0x70..0x7C */
    volatile uint32_t drv0_qdstopmotor_len;         /* 0x80 (32) */
    volatile uint32_t drv0_qdstopmotor_start;       /* 0x84 (33) */
    volatile uint32_t test_reg;                     /* 0x88 (34) */
    volatile uint32_t floppy_ctrl_control;          /* 0x8C (35) */
    volatile uint32_t floppy_ctrl_steprate;         /* 0x90 (36) */
    volatile uint32_t floppy_ctrl_headmove;         /* 0x94 (37) */
    volatile uint32_t floppy_ctrl_curtrack;         /* 0x98 (38) */
    volatile uint32_t floppy_dump_base_address;     /* 0x9C (39) */
    volatile uint32_t floppy_dump_buffer_size;      /* 0xA0 (40) */
    volatile uint32_t floppy_dump_cur_track_offset; /* 0xA4 (41) */
    volatile uint32_t floppy_continuous_mode;       /* 0xA8 (42) */
    volatile uint32_t floppy_done;                  /* 0xAC (43) */
    volatile uint32_t floppy_track_pos[4];          /* 0xB0..0xBC */
    volatile uint32_t floppy_track_offset[4];       /* 0xC0..0xCC */
    volatile uint32_t dump_delay_value;             /* 0xD0 (52) */
    volatile uint32_t dump_timeout_value;           /* 0xD4 (53) */
    volatile uint32_t dma_pop_fifos_empty_event[5]; /* 0xD8..0xE8 */
    volatile uint32_t dma_push_fifos_full_event[5]; /* 0xEC..0xFC */
    volatile uint32_t gpio_reg;                     /* 0x100 (64) */
    volatile uint32_t gpio_oe_reg;                  /* 0x104 (65) */
    volatile uint32_t gpio_in_reg;                  /* 0x108 (66) */
    volatile uint32_t gpio_extra_out;               /* 0x10C (67) */
    volatile uint32_t floppy_port_io;               /* 0x110 (68) */
    volatile uint32_t host_port_io;                 /* 0x114 (69) */
    volatile uint32_t dump_in_mux_sel_3_0;          /* 0x118 (70) */
    volatile uint32_t dump_in_mux_sel_7_4;          /* 0x11C (71) */
    volatile uint32_t dump_in_mux_sel_11_8;         /* 0x120 (72) */
    volatile uint32_t dump_in_mux_sel_15_12;        /* 0x124 (73) */
    volatile uint32_t dump_in_mux_sel_19_16;        /* 0x128 (74) */
    volatile uint32_t floppy_port_glitch_filter;    /* 0x12C (75) */
    volatile uint32_t host_port_glitch_filter;      /* 0x130 (76) */
    volatile uint32_t io_port_glitch_filter;        /* 0x134 (77) */
    volatile uint32_t invert_io_conf;               /* 0x138 (78) */
    volatile uint32_t sound_period;                 /* 0x13C (79) */
    volatile uint32_t step_signal_width;            /* 0x140 (80) */
    volatile uint32_t step_phases_width;            /* 0x144 (81) */
    volatile uint32_t step_phases_stop_width;       /* 0x148 (82) */
} floppy_ip_regs_t;
#pragma pack(pop)

/* ============================================================================
 * Little-Endian Helpers & CRC-32 IEEE
 * ============================================================================ */

static inline uint16_t rd_u16_le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t rd_u32_le(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static inline void wr_u16_le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void wr_u32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t crc32_table[256];

static void crc32_init(void) {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int j = 0; j < 8; j++) {
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
        }
        crc32_table[i] = c;
    }
}

static uint32_t crc32_ieee(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc = (crc >> 8) ^ crc32_table[(crc ^ data[i]) & 0xFFu];
    }
    return crc ^ 0xFFFFFFFFu;
}

static uint64_t monotonic_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

static uint64_t monotonic_ms(void) {
    return monotonic_us() / 1000ULL;
}

/* ============================================================================
 * Global Daemon State
 * ============================================================================ */

typedef struct {
    int mem_fd;
    floppy_ip_regs_t *regs;
    volatile uint32_t *ddr_buf;
    size_t ddr_buf_size;

    /* Coexist / hardware arbitration state */
    bool coexist_mode;
    bool hw_acquired;
    uint64_t last_client_activity_ms;

    /* Lock state */
    int locked;
    struct sockaddr_in owner_addr;
    uint64_t last_activity_us;

    /* Drive state */
    uint8_t drive;
    uint8_t side;
    uint8_t bus_mode;
    uint8_t motor_on;
    uint8_t drive_selected;
    uint16_t step_delay_us;
    int cur_track;

    /* Write chunk reassembly state */
    uint16_t wr_session_id;
    uint16_t wr_total_chunks;
    uint32_t wr_comp_len;
    uint8_t wr_chunk_seen[MAX_WRITE_CHUNKS];
    uint8_t *wr_comp_buf;
    uint8_t *wr_raw_buf;

    /* Last CMD_WRITE_FLUX 16-byte response cache (idempotent UDP retry by session_id) */
    int last_wr_valid;
    uint16_t last_wr_session_id;
    uint8_t last_wr_status;
    uint32_t last_wr_transitions;
    uint32_t last_wr_duration_us;

    /* Read flux scratch buffers */
    uint8_t *rd_raw_buf;
    size_t rd_raw_cap;
    uint8_t *rd_comp_buf;
    size_t rd_comp_cap;

    /* Live OLED (/dev/fb0) telemetry state */
    int listen_port;
    float last_rpm;
    uint16_t last_bitrate_kbps;
} pauline_daemon_t;

static volatile sig_atomic_t g_running = 1;
static pauline_daemon_t g_ctx;

static void ui_push(const pauline_daemon_t *ctx, fb0_action_t action, bool force) {
    if (!ctx || !ctx->hw_acquired) {
        return;
    }
    fb0_telemetry_t t;
    t.port = ctx->listen_port;
    t.track = ctx->cur_track;
    t.head = ctx->side;
    t.motor_on = ctx->motor_on != 0;
    t.rpm = ctx->motor_on ? ctx->last_rpm : 0.0f;
    t.action = action;
    t.bitrate_kbps = ctx->last_bitrate_kbps;
    fb0_ui_update(&t, force);
}

static void handle_signal(int sig) {
    (void)sig;
    g_running = 0;
}

/* ============================================================================
 * Hardware Control Helpers
 * ============================================================================ */

static void hw_apply_drive_lines(pauline_daemon_t *ctx) {
    uint32_t ctrl = ctx->regs->floppy_ctrl_control;
    /* Clear SEL0..3 (bits 0..3), MOTOR (bit 4), SIDE1 (bit 5) */
    ctrl &= ~0x3Fu;

    if (ctx->bus_mode == PAULINE_BUS_IBM_PC) {
        /* Standard IBM PC twisted cable:
         * Drive 0 (A:): Select = pin 14 (SEL2 = bit 2), Motor = pin 10 (SEL0 = bit 0)
         * Drive 1 (B:): Select = pin 12 (SEL1 = bit 1), Motor = pin 16 (MOTOR = bit 4)
         */
        if (ctx->drive == 0) {
            ctrl |= (1u << 2);
            if (ctx->motor_on) {
                ctrl |= (1u << 0);
            }
        } else {
            ctrl |= (1u << 1);
            if (ctx->motor_on) {
                ctrl |= (1u << 4);
            }
        }
    } else {
        /* Shugart bus: SEL = bit (drive & 3), MOTOR = bit 4 */
        ctrl |= (1u << (ctx->drive & 3u));
        if (ctx->motor_on) {
            ctrl |= (1u << 4);
        }
    }

    if (ctx->side) {
        ctrl |= (1u << 5);
    }

    ctx->regs->floppy_ctrl_control = ctrl;
}

static void hw_stop_dumper(pauline_daemon_t *ctx) {
    /* Clear write/dump enable bits (bit 25, bit 21, bit 20) immediately (WGATE = 0) */
    ctx->regs->floppy_ctrl_control &= ~((1u << 25) | (1u << 21) | (1u << 20));
    /* Reset dumper FIFOs & disable DMA channel 4 */
    ctx->regs->control_reg &= ~0x4010u;
}

/* Explicitly deselect all drives (SEL0..3 = 0, MOTOR = 0, SIDE1 = 0, WGATE = 0)
 * so the drive activity LED remains OFF at rest.
 */
static void hw_deselect_all(pauline_daemon_t *ctx) {
    hw_stop_dumper(ctx);
    ctx->regs->floppy_ctrl_control &= ~0x3Fu;
    ctx->motor_on = 0;
    ctx->drive_selected = 0;
    ctx->last_rpm = 0.0f;
}

static void hw_panic_reset(pauline_daemon_t *ctx) {
    ctx->side = 0;
    hw_deselect_all(ctx);
}

static int hw_read_trk00(pauline_daemon_t *ctx) {
    return (ctx->regs->floppy_ctrl_control & (1u << 6)) ? 1 : 0;
}

static int hw_read_wpt(pauline_daemon_t *ctx) {
    return (ctx->regs->floppy_ctrl_control & (1u << 8)) ? 1 : 0;
}

static int hw_read_index(pauline_daemon_t *ctx) {
    return (ctx->regs->floppy_ctrl_control & (1u << 9)) ? 1 : 0;
}

static void hw_step_once(pauline_daemon_t *ctx, int dir) {
    ctx->regs->floppy_ctrl_headmove = 0x10000u | (((uint32_t)(dir & 1)) << 17) | 1u;
    uint64_t t0 = monotonic_us();
    while (ctx->regs->floppy_ctrl_headmove & 0x10000u) {
        if ((monotonic_us() - t0) > 200000ULL) {
            break;
        }
        usleep(50);
    }
    usleep(ctx->step_delay_us);
}

static int hw_recalibrate(pauline_daemon_t *ctx) {
    for (int i = 0; i < 100 && !hw_read_trk00(ctx); i++) {
        hw_step_once(ctx, 0);
    }
    if (hw_read_trk00(ctx)) {
        ctx->cur_track = 0;
        return 1;
    }
    return 0;
}

static int hw_seek_track(pauline_daemon_t *ctx, uint8_t target) {
    if (target == 0) {
        return hw_recalibrate(ctx);
    }
    if (ctx->cur_track < 0) {
        hw_recalibrate(ctx);
    }
    if (ctx->cur_track < 0) {
        ctx->cur_track = 0;
    }

    int delta = (int)target - ctx->cur_track;
    int dir = (delta >= 0) ? 1 : 0;
    int steps = (delta >= 0) ? delta : -delta;

    for (int i = 0; i < steps; i++) {
        if (dir == 0 && hw_read_trk00(ctx)) {
            ctx->cur_track = 0;
            return 1;
        }
        hw_step_once(ctx, dir);
        ctx->cur_track += (dir ? 1 : -1);
        if (ctx->cur_track < 0) {
            ctx->cur_track = 0;
        }
    }
    return hw_read_trk00(ctx);
}

static int hw_init(pauline_daemon_t *ctx) {
    ctx->mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (ctx->mem_fd < 0) {
        perror("open(/dev/mem)");
        return -1;
    }

    ctx->regs = (floppy_ip_regs_t *)mmap(
        NULL, FPGA_REG_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
        ctx->mem_fd, FPGA_REG_BASE
    );
    if (ctx->regs == MAP_FAILED) {
        perror("mmap(FPGA_REG_BASE)");
        ctx->regs = NULL;
        close(ctx->mem_fd);
        ctx->mem_fd = -1;
        return -1;
    }

    ctx->ddr_buf_size = DUMP_DDR3_MAX_SIZE;
    ctx->ddr_buf = (volatile uint32_t *)mmap(
        NULL, ctx->ddr_buf_size, PROT_READ | PROT_WRITE, MAP_SHARED,
        ctx->mem_fd, DUMP_DDR3_BASE
    );
    if (ctx->ddr_buf == MAP_FAILED) {
        perror("mmap(DUMP_DDR3_BASE)");
        ctx->ddr_buf = NULL;
        ctx->ddr_buf_size = 0;
        munmap(ctx->regs, FPGA_REG_SIZE);
        ctx->regs = NULL;
        close(ctx->mem_fd);
        ctx->mem_fd = -1;
        return -1;
    }

    /* Configure FPGA dump mux & glitch filters (matches Pauline_control fpga.c) */
    hw_stop_dumper(ctx);
    ctx->regs->in_signal_polarity_reg = 0x00000000u;
    ctx->regs->out_signal_polarity_reg = 0x00000000u;
    ctx->regs->floppy_port_glitch_filter = 4u; /* 80ns @ 50 MHz */
    ctx->regs->host_port_glitch_filter = 4u;
    ctx->regs->io_port_glitch_filter = 4u;
    ctx->regs->step_signal_width = 400u;       /* 8us @ 50 MHz */
    ctx->regs->floppy_ctrl_steprate = 24000u;

    ctx->regs->dump_in_mux_sel_3_0 =
        (DUMP_MUX_SEL_FLOPPY_O_STEP << 24) |
        (DUMP_MUX_SEL_FLOPPY_I_PIN34 << 16) |
        (DUMP_MUX_SEL_FLOPPY_I_PIN02 << 8) |
        (DUMP_MUX_SEL_FLOPPY_I_INDEX << 0);
    ctx->regs->dump_in_mux_sel_7_4 =
        (DUMP_MUX_SEL_FLOPPY_O_SEL0 << 24) |
        (DUMP_MUX_SEL_FLOPPY_O_SIDE1 << 16) |
        (DUMP_MUX_SEL_FLOPPY_I_WPT << 8) |
        (DUMP_MUX_SEL_FLOPPY_O_DIR << 0);
    ctx->regs->dump_in_mux_sel_11_8 =
        (DUMP_MUX_SEL_EXT_I_IO << 8) |
        (DUMP_MUX_SEL_FLOPPY_O_MTON << 0);
    ctx->regs->dump_in_mux_sel_15_12 = 0u;
    ctx->regs->dump_in_mux_sel_19_16 =
        (DUMP_MUX_SEL_FLOPPY_I_INDEX << 8) |
        (DUMP_MUX_SEL_FLOPPY_I_DATA << 0);

    uint32_t id = ctx->regs->test_reg;
    fprintf(stderr, "[pauline_udp] FPGA mapped at 0x%08X (test_reg=0x%08X), DDR3 DMA 32MB @ 0x%08X\n",
            FPGA_REG_BASE, id, DUMP_DDR3_BASE);

    ctx->drive = 0;
    ctx->side = 0;
    ctx->bus_mode = PAULINE_BUS_IBM_PC;
    ctx->motor_on = 0;
    ctx->drive_selected = 0;
    ctx->step_delay_us = PAULINE_DEFAULT_STEP_US;
    ctx->cur_track = -1;
    hw_deselect_all(ctx);

    return 0;
}

/* Temporarily restore SIG_DFL for SIGCHLD around system() so waitpid() inside
 * system() returns the real exit status (e.g. pidof returning 0 vs 1) instead
 * of failing with ECHILD while SIGCHLD is SIG_IGN.
 */
static int run_shell_cmd(const char *cmd) {
    struct sigaction sa_dfl;
    struct sigaction sa_old;
    memset(&sa_dfl, 0, sizeof(sa_dfl));
    sa_dfl.sa_handler = SIG_DFL;
    sigemptyset(&sa_dfl.sa_mask);
    sigaction(SIGCHLD, &sa_dfl, &sa_old);
    int rc = system(cmd);
    sigaction(SIGCHLD, &sa_old, NULL);
    return rc;
}

static int acquire_hardware(pauline_daemon_t *ctx) {
    if (ctx->hw_acquired) {
        ctx->last_client_activity_ms = monotonic_ms();
        return 0;
    }

    uint64_t t0_ms = monotonic_ms();

    if (ctx->coexist_mode) {
        fprintf(stderr, "[pauline_udp] Coexist: acquiring FPGA, stopping /usr/sbin/pauline...\n");
        (void)run_shell_cmd("killall pauline >/dev/null 2>&1");

        int stopped = 0;
        for (int i = 0; i < 100; i++) {
            if (run_shell_cmd("pidof pauline >/dev/null 2>&1") != 0) {
                stopped = 1;
                break;
            }
            usleep(20000);
        }

        if (!stopped) {
            fprintf(stderr, "[pauline_udp] Coexist: /usr/sbin/pauline still alive after 2s, sending SIGKILL.\n");
            (void)run_shell_cmd("killall -9 pauline >/dev/null 2>&1");
            usleep(50000);
        }
    }

    if (hw_init(ctx) != 0) {
        fprintf(stderr, "[pauline_udp] Error: FPGA hardware acquisition failed.\n");
        return -1;
    }

    ctx->hw_acquired = true;
    ctx->last_client_activity_ms = monotonic_ms();
    ctx->last_activity_us = monotonic_us();

    if (fb0_ui_init(ctx->listen_port)) {
        ui_push(ctx, FB0_ACT_IDLE, true);
    }

    if (ctx->coexist_mode) {
        fprintf(stderr, "[pauline_udp] Coexist: hardware acquired in %llu ms.\n",
                (unsigned long long)(ctx->last_client_activity_ms - t0_ms));
    }
    return 0;
}

static void release_hardware(pauline_daemon_t *ctx) {
    if (!ctx->hw_acquired) {
        return;
    }

    if (ctx->regs && ctx->regs != MAP_FAILED) {
        hw_panic_reset(ctx);
    }

    ctx->locked = 0;
    ctx->cur_track = -1;
    ctx->last_wr_valid = 0;
    ctx->wr_total_chunks = 0;

    if (ctx->ddr_buf && ctx->ddr_buf != MAP_FAILED) {
        munmap((void *)ctx->ddr_buf, ctx->ddr_buf_size);
    }
    ctx->ddr_buf = NULL;
    ctx->ddr_buf_size = 0;

    if (ctx->regs && ctx->regs != MAP_FAILED) {
        munmap(ctx->regs, FPGA_REG_SIZE);
    }
    ctx->regs = NULL;

    if (ctx->mem_fd >= 0) {
        close(ctx->mem_fd);
        ctx->mem_fd = -1;
    }

    ctx->hw_acquired = false;
    fb0_ui_close();

    if (ctx->coexist_mode) {
        if (run_shell_cmd("pidof pauline >/dev/null 2>&1") != 0) {
            fprintf(stderr, "[pauline_udp] Coexist: hardware released, restoring /usr/sbin/pauline...\n");
            (void)run_shell_cmd(OFFICIAL_PAULINE_LAUNCH_CMD);
        } else {
            fprintf(stderr, "[pauline_udp] Coexist: hardware released (/usr/sbin/pauline already running).\n");
        }
    }
}

/* ============================================================================
 * UDP Response Helpers
 * ============================================================================ */

static void send_std_reply(
    int sock,
    const struct sockaddr_in *peer,
    uint16_t seq,
    uint8_t opcode,
    uint8_t status,
    uint8_t value
) {
    uint8_t pkt[UDP_RESPONSE_LEN];
    wr_u32_le(&pkt[0], PAULINE_MAGIC);
    wr_u16_le(&pkt[4], seq);
    pkt[6] = opcode;
    pkt[7] = status;
    pkt[8] = value;
    sendto(sock, pkt, sizeof(pkt), 0, (const struct sockaddr *)peer, sizeof(*peer));
}

static void send_write_reply(
    int sock,
    const struct sockaddr_in *peer,
    uint16_t seq,
    uint8_t status,
    uint32_t transitions_or_missing,
    uint32_t duration_us
) {
    uint8_t pkt[UDP_WRITE_RESP_LEN];
    wr_u32_le(&pkt[0], PAULINE_MAGIC);
    wr_u16_le(&pkt[4], seq);
    pkt[6] = CMD_WRITE_FLUX;
    pkt[7] = status;
    wr_u32_le(&pkt[8], transitions_or_missing);
    wr_u32_le(&pkt[12], duration_us);
    sendto(sock, pkt, sizeof(pkt), 0, (const struct sockaddr *)peer, sizeof(*peer));
}

/* ============================================================================
 * CMD_READ_FLUX (0x20): 50 MHz DMA Capture -> Compact Stream -> LZ4 -> UDP
 * ============================================================================ */

static inline void emit_delta(uint8_t **out, uint8_t *end, uint32_t delta) {
    if (delta == 0) {
        return;
    }
    if (delta <= 249u) {
        if (*out + 1 <= end) {
            *(*out)++ = (uint8_t)delta;
        }
    } else if (delta <= 0xFFFFu) {
        if (*out + 3 <= end) {
            *(*out)++ = FLUX_OP_DELTA_U16;
            wr_u16_le(*out, (uint16_t)delta);
            *out += 2;
        }
    } else {
        if (*out + 5 <= end) {
            *(*out)++ = FLUX_OP_DELTA_U32;
            wr_u32_le(*out, delta);
            *out += 4;
        }
    }
}

static void handle_read_flux(
    pauline_daemon_t *ctx,
    int sock,
    const struct sockaddr_in *peer,
    uint16_t seq,
    uint8_t revs,
    uint16_t duration_ms
) {
    uint32_t cap_ms = duration_ms;
    if (cap_ms == 0) {
        uint32_t r = (revs == 0) ? 2u : (uint32_t)revs;
        cap_ms = r * 220u + 60u;
    }
    if (cap_ms < 50u) cap_ms = 50u;
    if (cap_ms > 2400u) cap_ms = 2400u;

    /* 50 MHz: 16 ticks per 32-bit word (4 bytes) -> 12500 bytes/ms */
    uint32_t buf_bytes = (cap_ms * 12500u + 511u) & ~511u;
    if (buf_bytes > ctx->ddr_buf_size) {
        buf_bytes = (uint32_t)(ctx->ddr_buf_size & ~511u);
    }

    ui_push(ctx, FB0_ACT_READ, true);

    hw_stop_dumper(ctx);
    ctx->regs->dump_timeout_value = 2000u * 1000u; /* 2s */
    ctx->regs->dump_delay_value = 0u;
    ctx->regs->floppy_dump_base_address = DUMP_DDR3_BASE;
    ctx->regs->floppy_dump_buffer_size = buf_bytes;
    ctx->regs->floppy_continuous_mode &= ~0x10u;

    /* Release dumper reset & enable DMA channel 4 */
    ctx->regs->control_reg |= 0x4010u;
    /* 50 MHz (bit 22 = 0), ignore_index_trigger = 1 (bit 23 = 1) so capture always succeeds even without index */
    ctx->regs->floppy_ctrl_control &= ~(1u << 22);
    ctx->regs->floppy_ctrl_control |= (1u << 23);
    /* Arm and start dump */
    ctx->regs->floppy_ctrl_control |= (1u << 21);
    usleep(100);
    ctx->regs->floppy_ctrl_control |= (1u << 20);

    uint64_t t0 = monotonic_us();
    uint64_t timeout_us = (uint64_t)cap_ms * 1000ULL + 1500000ULL;
    int timed_out = 0;

    while (!(ctx->regs->floppy_done & ((1u << 4) | (1u << 5)))) {
        if ((monotonic_us() - t0) > timeout_us) {
            timed_out = 1;
            break;
        }
        usleep(500);
    }

    uint32_t done_flags = ctx->regs->floppy_done;
    hw_stop_dumper(ctx);

    if (timed_out || (done_flags & (1u << 5))) {
        ui_push(ctx, FB0_ACT_IDLE, true);
        send_std_reply(sock, peer, seq, CMD_READ_FLUX, STATUS_ERR_TIMEOUT, 0);
        return;
    }

    /* Convert DDR3 32-bit words into compact 50 MHz flux+index stream:
     * low 16 bits = fast_capture_sig (MSB first, 16 ticks @ 50 MHz)
     * high 16 bits bit 0 = FLOPPY_I_INDEX
     */
    uint32_t num_words = buf_bytes / 4u;
    uint8_t *out = ctx->rd_raw_buf;
    uint8_t *end = ctx->rd_raw_buf + ctx->rd_raw_cap - 16;

    uint32_t delta = 0;
    uint32_t tick_pos = 0;
    int prev_index = 0;
    uint32_t first_idx_tick = 0;
    uint32_t last_idx_tick = 0;
    uint32_t idx_count = 0;
    uint32_t cnt_hd = 0;
    uint32_t cnt_dd = 0;

    for (uint32_t w = 0; w < num_words && out < end; w++) {
        uint32_t word = ctx->ddr_buf[w];
        uint16_t fast_bits = (uint16_t)(word & 0xFFFFu);
        int cur_index = (int)((word >> 16) & 0x0001u);

        if (cur_index && !prev_index) {
            if (idx_count == 0) {
                first_idx_tick = tick_pos;
            }
            last_idx_tick = tick_pos;
            idx_count++;
            if (out + 5 <= end) {
                *out++ = FLUX_OP_INDEX;
                wr_u32_le(out, tick_pos);
                out += 4;
            }
        }
        prev_index = cur_index;

        if (fast_bits == 0) {
            delta += 16u;
            tick_pos += 16u;
        } else {
            for (int b = 15; b >= 0; b--) {
                delta++;
                tick_pos++;
                if (fast_bits & (1u << b)) {
                    if (delta >= 70u && delta <= 145u) {
                        cnt_hd++;
                    } else if (delta >= 155u && delta <= 260u) {
                        cnt_dd++;
                    }
                    emit_delta(&out, end, delta);
                    delta = 0;
                }
            }
        }
    }
    *out++ = FLUX_OP_END;
    uint32_t raw_len = (uint32_t)(out - ctx->rd_raw_buf);

    if (idx_count >= 2 && last_idx_tick > first_idx_tick) {
        double avg_ticks = (double)(last_idx_tick - first_idx_tick) / (double)(idx_count - 1u);
        double rpm = ((double)PAULINE_SAMPLE_FREQ_HZ * 60.0) / avg_ticks;
        if (rpm >= 50.0 && rpm <= 999.9) {
            ctx->last_rpm = (float)rpm;
        }
    }
    if ((cnt_hd + cnt_dd) >= 64u) {
        ctx->last_bitrate_kbps = (cnt_hd > cnt_dd) ? 500u : 250u;
    }

    int comp_len = LZ4_compress_default(
        (const char *)ctx->rd_raw_buf,
        (char *)ctx->rd_comp_buf,
        (int)raw_len,
        (int)ctx->rd_comp_cap
    );
    if (comp_len <= 0) {
        ui_push(ctx, FB0_ACT_IDLE, true);
        send_std_reply(sock, peer, seq, CMD_READ_FLUX, STATUS_ERR_LZ4, 0);
        return;
    }

    uint16_t total_chunks = (uint16_t)(((uint32_t)comp_len + UDP_FLUX_MAX_PAYLOAD - 1u) / UDP_FLUX_MAX_PAYLOAD);
    if (total_chunks == 0) total_chunks = 1;

    uint8_t pkt[UDP_FLUX_HDR_LEN + UDP_FLUX_MAX_PAYLOAD];
    for (uint16_t idx = 0; idx < total_chunks; idx++) {
        uint32_t off = (uint32_t)idx * UDP_FLUX_MAX_PAYLOAD;
        uint16_t plen = (uint16_t)((off + UDP_FLUX_MAX_PAYLOAD <= (uint32_t)comp_len)
                                   ? UDP_FLUX_MAX_PAYLOAD
                                   : ((uint32_t)comp_len - off));
        const uint8_t *slice = ctx->rd_comp_buf + off;
        uint32_t crc = crc32_ieee(slice, plen);

        wr_u32_le(&pkt[0], PAULINE_MAGIC);
        wr_u16_le(&pkt[4], seq);
        pkt[6] = CMD_READ_FLUX;
        pkt[7] = STATUS_OK;
        wr_u16_le(&pkt[8], idx);
        wr_u16_le(&pkt[10], total_chunks);
        wr_u32_le(&pkt[12], raw_len);
        wr_u16_le(&pkt[16], plen);
        wr_u32_le(&pkt[18], crc);
        wr_u32_le(&pkt[22], PAULINE_SAMPLE_FREQ_HZ);
        memcpy(&pkt[UDP_FLUX_HDR_LEN], slice, plen);

        sendto(sock, pkt, UDP_FLUX_HDR_LEN + plen, 0,
               (const struct sockaddr *)peer, sizeof(*peer));

        if ((idx & 7u) == 7u) {
            usleep(50);
        }
    }
    ui_push(ctx, FB0_ACT_IDLE, true);
}

/* ============================================================================
 * CMD_WRITE_FLUX_CHUNK (0x22) & CMD_WRITE_FLUX (0x21)
 * ============================================================================ */

static void handle_write_flux_chunk(
    pauline_daemon_t *ctx,
    int sock,
    const struct sockaddr_in *peer,
    uint16_t seq,
    const uint8_t *payload,
    size_t payload_len
) {
    if (payload_len < UDP_WRITE_CHUNK_HDR_LEN) {
        send_std_reply(sock, peer, seq, CMD_WRITE_FLUX_CHUNK, STATUS_ERR_BAD_PARAM, 0);
        return;
    }

    uint16_t session_id = rd_u16_le(&payload[0]);
    uint16_t chunk_seq = rd_u16_le(&payload[2]);
    uint16_t total_chunks = rd_u16_le(&payload[4]);
    uint32_t offset = rd_u32_le(&payload[6]);
    uint16_t chunk_len = rd_u16_le(&payload[10]);
    uint32_t expected_crc = rd_u32_le(&payload[12]);

    if (total_chunks == 0 || total_chunks > MAX_WRITE_CHUNKS || chunk_seq >= total_chunks) {
        send_std_reply(sock, peer, seq, CMD_WRITE_FLUX_CHUNK, STATUS_ERR_BAD_PARAM, 0);
        return;
    }
    if (UDP_WRITE_CHUNK_HDR_LEN + chunk_len > payload_len ||
        offset + chunk_len > MAX_WRITE_COMP_BYTES) {
        send_std_reply(sock, peer, seq, CMD_WRITE_FLUX_CHUNK, STATUS_ERR_BAD_PARAM, 0);
        return;
    }

    const uint8_t *data = payload + UDP_WRITE_CHUNK_HDR_LEN;
    if (crc32_ieee(data, chunk_len) != expected_crc) {
        send_std_reply(sock, peer, seq, CMD_WRITE_FLUX_CHUNK, STATUS_ERR_CRC, 0);
        return;
    }

    if (ctx->wr_session_id != session_id || ctx->wr_total_chunks != total_chunks) {
        ctx->wr_session_id = session_id;
        ctx->wr_total_chunks = total_chunks;
        ctx->wr_comp_len = 0;
        memset(ctx->wr_chunk_seen, 0, sizeof(ctx->wr_chunk_seen));
        if (ctx->last_wr_valid && ctx->last_wr_session_id == session_id) {
            ctx->last_wr_valid = 0;
        }
    }

    memcpy(ctx->wr_comp_buf + offset, data, chunk_len);
    ctx->wr_chunk_seen[chunk_seq] = 1;
    if (offset + chunk_len > ctx->wr_comp_len) {
        ctx->wr_comp_len = offset + chunk_len;
    }

    send_std_reply(sock, peer, seq, CMD_WRITE_FLUX_CHUNK, STATUS_OK, 0);
}

static void send_and_cache_write_reply(
    pauline_daemon_t *ctx,
    int sock,
    const struct sockaddr_in *peer,
    uint16_t seq,
    uint16_t session_id,
    uint8_t status,
    uint32_t transitions_or_missing,
    uint32_t duration_us
) {
    if (session_id != 0 && status != STATUS_ERR_MISSING_CHUNK) {
        ctx->last_wr_valid = 1;
        ctx->last_wr_session_id = session_id;
        ctx->last_wr_status = status;
        ctx->last_wr_transitions = transitions_or_missing;
        ctx->last_wr_duration_us = duration_us;
    }
    send_write_reply(sock, peer, seq, status, transitions_or_missing, duration_us);
}

static uint8_t execute_ddr_write_dma(
    pauline_daemon_t *ctx,
    uint32_t aligned_buf_bytes,
    int cue_at_index,
    int terminate_at_index,
    uint32_t *out_duration_us
) {
    uint64_t t_start = monotonic_us();

    /* floppy_dma_master.vhd computes burst_size = (images_track_size - 4) - 512,
     * so aligned_buf_bytes must be a multiple of 512 and >= 1024 bytes.
     * Callers append +1024 bytes of neutral 0x00000000 trailing padding after
     * the aligned flux payload so the DMA burst never truncates the final 512
     * bytes (or last sectors) of the track.
     */
    aligned_buf_bytes = (aligned_buf_bytes + 511u) & ~511u;
    if (aligned_buf_bytes < 1024u) {
        aligned_buf_bytes = 1024u;
    }
    if (aligned_buf_bytes > (uint32_t)(ctx->ddr_buf_size & ~511u)) {
        aligned_buf_bytes = (uint32_t)(ctx->ddr_buf_size & ~511u);
    }

    /* 1. Stop dumper & hold channel 4 in reset (control_reg bit 14=0, bit 4=0) */
    hw_stop_dumper(ctx);

    /* 2. Explicitly apply drive select, motor and SIDE1 (bit 5 of ctrl_control_reg)
     *    before arming WGATE so Head 0/1 is guaranteed active during write.
     */
    hw_apply_drive_lines(ctx);

    /* 3. Program FPGA DMA channel 4 registers while held in reset */
    ctx->regs->dump_timeout_value = WRITE_HW_TIMEOUT_MS * 1000u;
    ctx->regs->dump_delay_value = 0u;
    ctx->regs->floppy_dump_base_address = DUMP_DDR3_BASE;
    ctx->regs->floppy_dump_buffer_size = aligned_buf_bytes;
    ctx->regs->floppy_continuous_mode &= ~0x10u;

    /* 4. Configure ctrl_control_reg atomically while preserving bits 0..5 (SEL, MOTOR, SIDE1):
     *    - bit 5  (SIDE1): explicitly forced from ctx->side
     *    - bit 20 (enable_dump): 0
     *    - bit 21 & bit 25 (ctrl_enable_write / dumper_write_mode): 1
     *    - bit 22 (sample_rate_divisor): 0 (50 MHz)
     *    - bit 23 (ignore_index_trigger): 0 if cue_at_index, else 1
     *
     * CRITICAL: dumper_write_mode (ctrl_enable_write) MUST be set to 1 BEFORE
     * releasing reset & enabling DMA channel 4 (control_reg |= 0x4010). Otherwise
     * floppy_dma_master starts in read-dump mode (dumper_write_mode = 0) and fills
     * the 4096-word pop_fifo with zeros instead of reading DDR3!
     */
    uint32_t ctrl = ctx->regs->floppy_ctrl_control;
    if (ctx->side) {
        ctrl |= (1u << 5);
    } else {
        ctrl &= ~(1u << 5);
    }
    ctrl &= ~((1u << 22) | (1u << 20));
    if (cue_at_index) {
        ctrl &= ~(1u << 23);
    } else {
        ctrl |= (1u << 23);
    }
    ctrl |= (1u << 21) | (1u << 25);
    ctx->regs->floppy_ctrl_control = ctrl;

    /* 5. Full memory barrier: ensure all O_SYNC DDR3 flux writes and register setup
     *    are globally visible to the FPGA f2h_sdram0 DMA master before enabling DMA.
     */
    __sync_synchronize();

    /* 6. Release dumper reset (bit 14) & enable DMA channel 4 (bit 4) */
    ctx->regs->control_reg |= 0x4010u;
    __sync_synchronize();

    /* Wait for DMA completion (done_reg(4) = bit 4), INDEX cut, or 1500 ms safety timeout */
    uint64_t expected_us = ((uint64_t)(aligned_buf_bytes / 4u) * 16ULL) / 50ULL;
    uint64_t hw_timeout_us = (uint64_t)WRITE_HW_TIMEOUT_MS * 1000ULL;
    uint64_t deadline_us = expected_us + hw_timeout_us;
    uint8_t status = STATUS_OK;

    /* floppy_dma_master pre-fills pop_fifo up to almostfull (3968 words = 15872 bytes,
     * max 4096 words = 16384 bytes) immediately when DMA is enabled, BEFORE the first
     * INDEX pulse arrives. Therefore floppy_dump_cur_track_offset can only exceed
     * 16384 bytes AFTER floppy_dumper has actually triggered on the first INDEX pulse
     * and begun shifting MFM data out to WDATA!
     */
    const uint32_t fifo_prefill_bytes = 4096u * 4u; /* 16384 bytes */
    int write_started = cue_at_index ? 0 : 1;
    uint64_t t_write_start = t_start;
    int armed_for_end_index = 0;

    while (1) {
        uint64_t now_us = monotonic_us();
        uint32_t done = ctx->regs->floppy_done;

        if (done & (1u << 5)) {
            status = STATUS_ERR_TIMEOUT;
            break;
        }

        if (!write_started) {
            uint32_t cur_off = ctx->regs->floppy_dump_cur_track_offset;
            if ((aligned_buf_bytes > fifo_prefill_bytes && cur_off > fifo_prefill_bytes) ||
                (aligned_buf_bytes <= fifo_prefill_bytes && (done & (1u << 4)))) {
                write_started = 1;
                t_write_start = now_us;
            } else if ((now_us - t_start) > hw_timeout_us) {
                /* 1500 ms safety timeout waiting for INDEX / DMA start */
                status = STATUS_ERR_TIMEOUT;
                break;
            }
        } else if (terminate_at_index) {
            /* Cut WGATE cleanly on the next rising edge of INDEX (1 full revolution) */
            int idx_now = hw_read_index(ctx);
            if (!armed_for_end_index) {
                /* Wait past initial INDEX pulse (>= 20 ms) and confirm INDEX returned low */
                if (!idx_now && (now_us - t_write_start) >= 20000ULL) {
                    armed_for_end_index = 1;
                }
            } else if (idx_now) {
                /* Immediately cut WGATE in hardware on second INDEX rising edge
                 * (only clears bits 25, 21, 20; preserves SEL, MOTOR, SIDE1).
                 */
                ctx->regs->floppy_ctrl_control &= ~((1u << 25) | (1u << 21) | (1u << 20));
                status = STATUS_OK;
                break;
            }
        }

        if ((done & (1u << 4)) && (done & (1u << 20))) {
            /* DMA reached end and pop FIFO is empty: let final 16-bit shifter drain */
            usleep(50);
            break;
        }
        if ((now_us - t_start) > deadline_us) {
            status = STATUS_ERR_TIMEOUT;
            break;
        }
        usleep(terminate_at_index ? 50 : 200);
    }

    hw_stop_dumper(ctx);
    *out_duration_us = (uint32_t)(monotonic_us() - t_start);
    return status;
}

static void handle_write_flux(
    pauline_daemon_t *ctx,
    int sock,
    const struct sockaddr_in *peer,
    uint16_t seq,
    const uint8_t *payload,
    size_t payload_len
) {
    if (payload_len < 9u) {
        send_write_reply(sock, peer, seq, STATUS_ERR_BAD_PARAM, 0, 0);
        return;
    }

    uint16_t session_id = rd_u16_le(&payload[0]);
    uint32_t uncompressed_len = rd_u32_le(&payload[2]);
    uint8_t cue_at_index = payload[6];
    uint8_t terminate_at_index = payload[7];
    uint8_t flags = payload[8];

    /* Apply explicit head parameter if provided (10th byte or WRITE_FLAG_HAS_HEAD/HEAD1) */
    if (payload_len >= 10u) {
        ctx->side = payload[9] ? 1u : 0u;
    } else if (flags & WRITE_FLAG_HAS_HEAD) {
        ctx->side = (flags & WRITE_FLAG_HEAD1) ? 1u : 0u;
    } else if (flags & WRITE_FLAG_HEAD1) {
        ctx->side = 1u;
    }

    /* Idempotent UDP retry: return cached 16-byte response immediately if session_id already executed */
    if (session_id != 0 && ctx->last_wr_valid && ctx->last_wr_session_id == session_id) {
        send_write_reply(sock, peer, seq, ctx->last_wr_status,
                         ctx->last_wr_transitions, ctx->last_wr_duration_us);
        return;
    }

    /* Hardware write-protect check */
    if (hw_read_wpt(ctx)) {
        send_and_cache_write_reply(ctx, sock, peer, seq, session_id, STATUS_ERR_WPROT, 0, 0);
        return;
    }

    /* Mode 1: DC Erase */
    if (flags & WRITE_FLAG_DC_ERASE) {
        uint32_t ticks_50mhz = uncompressed_len;
        if (ticks_50mhz == 0) {
            send_and_cache_write_reply(ctx, sock, peer, seq, session_id, STATUS_ERR_BAD_PARAM, 0, 0);
            return;
        }
        uint32_t data_words = (ticks_50mhz >> 4) + 1u;
        uint32_t data_aligned_bytes = (data_words * 4u + 511u) & ~511u;
        /* Add 1024 bytes (256 words) of neutral 0x0000 padding so floppy_dma_master's
         * (images_track_size - 4) - 512 never truncates the requested erase duration.
         */
        uint32_t buf_bytes = data_aligned_bytes + 1024u;
        if (buf_bytes < 1024u) buf_bytes = 1024u;
        if (buf_bytes > ctx->ddr_buf_size) {
            buf_bytes = (uint32_t)(ctx->ddr_buf_size & ~511u);
        }
        uint32_t max_words = buf_bytes / 4u;
        for (uint32_t w = 0; w < max_words; w++) {
            ctx->ddr_buf[w] = 0u;
        }
        __sync_synchronize();

        ui_push(ctx, FB0_ACT_ERASE, true);
        uint32_t dur_us = 0;
        uint8_t st = execute_ddr_write_dma(ctx, buf_bytes, 0, 0, &dur_us);
        ui_push(ctx, FB0_ACT_IDLE, true);
        send_and_cache_write_reply(ctx, sock, peer, seq, session_id, st, 0, dur_us);
        return;
    }

    /* Mode 2: Normal LZ4-compressed 50 MHz flux write */
    if (ctx->wr_session_id != session_id || ctx->wr_total_chunks == 0) {
        send_write_reply(sock, peer, seq, STATUS_ERR_MISSING_CHUNK, 0, 0);
        return;
    }
    for (uint16_t i = 0; i < ctx->wr_total_chunks; i++) {
        if (!ctx->wr_chunk_seen[i]) {
            send_write_reply(sock, peer, seq, STATUS_ERR_MISSING_CHUNK, i, 0);
            return;
        }
    }
    if (uncompressed_len == 0 || uncompressed_len > MAX_WRITE_RAW_BYTES) {
        send_and_cache_write_reply(ctx, sock, peer, seq, session_id, STATUS_ERR_BAD_PARAM, 0, 0);
        return;
    }

    int dec_len = LZ4_decompress_safe(
        (const char *)ctx->wr_comp_buf,
        (char *)ctx->wr_raw_buf,
        (int)ctx->wr_comp_len,
        (int)uncompressed_len
    );
    if (dec_len < 0) {
        send_and_cache_write_reply(ctx, sock, peer, seq, session_id, STATUS_ERR_LZ4, 0, 0);
        return;
    }

    /* Pass 1: Compute total 50 MHz ticks, transition count, and bitrate hint */
    uint64_t total_ticks = 0;
    uint32_t transitions = 0;
    uint32_t wr_cnt_hd = 0;
    uint32_t wr_cnt_dd = 0;
    size_t pos = 0;
    while (pos < (size_t)dec_len) {
        uint8_t op = ctx->wr_raw_buf[pos++];
        uint32_t d = 0;
        if (op == FLUX_OP_END) {
            break;
        } else if (op >= 1u && op <= 249u) {
            d = op;
        } else if (op == FLUX_OP_DELTA_U16) {
            if (pos + 2 > (size_t)dec_len) break;
            d = rd_u16_le(&ctx->wr_raw_buf[pos]);
            pos += 2;
        } else if (op == FLUX_OP_DELTA_U32) {
            if (pos + 4 > (size_t)dec_len) break;
            d = rd_u32_le(&ctx->wr_raw_buf[pos]);
            pos += 4;
        } else if (op == FLUX_OP_INDEX) {
            if (pos + 4 > (size_t)dec_len) break;
            pos += 4;
            continue;
        } else {
            break;
        }
        total_ticks += d;
        transitions++;
        if (d >= 70u && d <= 145u) {
            wr_cnt_hd++;
        } else if (d >= 155u && d <= 260u) {
            wr_cnt_dd++;
        }
    }
    if ((wr_cnt_hd + wr_cnt_dd) >= 64u) {
        ctx->last_bitrate_kbps = (wr_cnt_hd > wr_cnt_dd) ? 500u : 250u;
    }

    if (transitions == 0 || total_ticks == 0) {
        send_write_reply(sock, peer, seq, STATUS_ERR_BAD_PARAM, 0, 0);
        return;
    }

    /* Compute exact 32-bit word count covering the final transition bit (cur_tick >> 4),
     * round up to a 512-byte boundary, then append +1024 bytes (256 words) of neutral
     * 0x00000000 padding so floppy_dma_master's (images_track_size - 4) - 512 burst
     * calculation guarantees 100% of flux bytes are transferred without cutting tail sectors.
     */
    uint64_t data_words = (total_ticks >> 4) + 1ULL;
    uint64_t data_aligned_bytes = ((data_words * 4ULL) + 511ULL) & ~511ULL;
    uint64_t buf_bytes_64 = data_aligned_bytes + 1024ULL;
    if (buf_bytes_64 < 1024ULL) {
        buf_bytes_64 = 1024ULL;
    }
    if (buf_bytes_64 > ctx->ddr_buf_size) {
        buf_bytes_64 = ctx->ddr_buf_size & ~511ULL;
    }
    uint32_t buf_bytes = (uint32_t)buf_bytes_64;
    uint32_t max_words = buf_bytes / 4u;

    /* Pass 2: Render 50 MHz pulse bitmap into DDR3 write buffer sequentially.
     * floppy_dma_master reads 32-bit LE words; floppy_dumper loads bits (15 downto 0)
     * into out_shifter_side0(15 downto 0) and shifts left MSB-first (bit 15 first, bit 0 last).
     * Sequential write-only rendering avoids uncached O_SYNC read-modify-write overhead.
     */
    uint64_t cur_tick = 0;
    uint32_t cur_word_idx = 0;
    uint32_t cur_word_val = 0;
    pos = 0;
    while (pos < (size_t)dec_len) {
        uint8_t op = ctx->wr_raw_buf[pos++];
        uint32_t d = 0;
        if (op == FLUX_OP_END) {
            break;
        } else if (op >= 1u && op <= 249u) {
            d = op;
        } else if (op == FLUX_OP_DELTA_U16) {
            if (pos + 2 > (size_t)dec_len) break;
            d = rd_u16_le(&ctx->wr_raw_buf[pos]);
            pos += 2;
        } else if (op == FLUX_OP_DELTA_U32) {
            if (pos + 4 > (size_t)dec_len) break;
            d = rd_u32_le(&ctx->wr_raw_buf[pos]);
            pos += 4;
        } else if (op == FLUX_OP_INDEX) {
            if (pos + 4 > (size_t)dec_len) break;
            pos += 4;
            continue;
        } else {
            break;
        }

        cur_tick += d;
        uint32_t w_idx = (uint32_t)(cur_tick >> 4);
        if (w_idx >= max_words) {
            break;
        }
        if (w_idx > cur_word_idx) {
            ctx->ddr_buf[cur_word_idx] = cur_word_val;
            for (uint32_t z = cur_word_idx + 1u; z < w_idx; z++) {
                ctx->ddr_buf[z] = 0u;
            }
            cur_word_idx = w_idx;
            cur_word_val = 0u;
        }
        uint32_t bit_in_word = 15u - (uint32_t)(cur_tick & 15u);
        cur_word_val |= (1u << bit_in_word);
    }

    if (cur_word_idx < max_words) {
        ctx->ddr_buf[cur_word_idx] = cur_word_val;
        for (uint32_t z = cur_word_idx + 1u; z < max_words; z++) {
            ctx->ddr_buf[z] = 0u;
        }
    }
    __sync_synchronize();

    ui_push(ctx, FB0_ACT_WRITE, true);
    uint32_t dur_us = 0;
    uint8_t st = execute_ddr_write_dma(
        ctx, buf_bytes, cue_at_index != 0, terminate_at_index != 0, &dur_us
    );
    ui_push(ctx, FB0_ACT_IDLE, true);
    send_and_cache_write_reply(ctx, sock, peer, seq, session_id, st, transitions, dur_us);
}

/* ============================================================================
 * Main UDP Server Loop
 * ============================================================================ */

static int is_owner(const pauline_daemon_t *ctx, const struct sockaddr_in *peer) {
    return ctx->locked && (ctx->owner_addr.sin_addr.s_addr == peer->sin_addr.s_addr);
}

static bool is_valid_opcode(uint8_t opcode) {
    switch (opcode) {
        case CMD_LOCK_HW:
        case CMD_UNLOCK_HW:
        case CMD_SELECT_DRIVE:
        case CMD_MOTOR:
        case CMD_RECALIBRATE:
        case CMD_SEEK:
        case CMD_READ_TRK00:
        case CMD_GET_STATUS:
        case CMD_PANIC_RESET:
        case CMD_READ_FLUX:
        case CMD_WRITE_FLUX:
        case CMD_WRITE_FLUX_CHUNK:
            return true;
        default:
            return false;
    }
}

static void print_usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s [--coexist | --exclusive] [-p|--port PORT] [PORT]\n"
            "  --coexist    Passive standby; auto-arbitrate FPGA with /usr/sbin/pauline (default)\n"
            "  --exclusive  Acquire FPGA immediately at startup without managing /usr/sbin/pauline\n"
            "  -p, --port   UDP listen port (default: %u)\n",
            prog, PAULINE_DEFAULT_PORT);
}

int main(int argc, char **argv) {
    int port = PAULINE_DEFAULT_PORT;
    bool coexist_mode = true;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--coexist") == 0) {
            coexist_mode = true;
        } else if (strcmp(argv[i], "--exclusive") == 0 || strcmp(argv[i], "--no-coexist") == 0) {
            coexist_mode = false;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        } else if ((strcmp(argv[i], "-p") == 0 || strcmp(argv[i], "--port") == 0) && (i + 1) < argc) {
            int p = atoi(argv[++i]);
            if (p > 0 && p < 65536) {
                port = p;
            }
        } else {
            int p = atoi(argv[i]);
            if (p > 0 && p < 65536) {
                port = p;
            }
        }
    }

    /* Prevent zombie processes from backgrounded child processes */
    signal(SIGCHLD, SIG_IGN);

    /* Install SIGINT/SIGTERM without SA_RESTART so recvfrom() unblocks immediately */
    struct sigaction sa_term;
    memset(&sa_term, 0, sizeof(sa_term));
    sa_term.sa_handler = handle_signal;
    sigemptyset(&sa_term.sa_mask);
    sigaction(SIGINT, &sa_term, NULL);
    sigaction(SIGTERM, &sa_term, NULL);

    crc32_init();

    memset(&g_ctx, 0, sizeof(g_ctx));
    g_ctx.mem_fd = -1;
    g_ctx.coexist_mode = coexist_mode;
    g_ctx.hw_acquired = false;
    g_ctx.listen_port = port;

    if (!g_ctx.coexist_mode) {
        if (acquire_hardware(&g_ctx) != 0) {
            fprintf(stderr, "[pauline_udp] Fatal: FPGA hardware init failed.\n");
            return 1;
        }
    }

    g_ctx.wr_comp_buf = (uint8_t *)malloc(MAX_WRITE_COMP_BYTES);
    g_ctx.wr_raw_buf = (uint8_t *)malloc(MAX_WRITE_RAW_BYTES);
    g_ctx.rd_raw_cap = 2u * 1024u * 1024u;
    g_ctx.rd_raw_buf = (uint8_t *)malloc(g_ctx.rd_raw_cap);
    g_ctx.rd_comp_cap = (size_t)LZ4_compressBound((int)g_ctx.rd_raw_cap);
    g_ctx.rd_comp_buf = (uint8_t *)malloc(g_ctx.rd_comp_cap);

    if (!g_ctx.wr_comp_buf || !g_ctx.wr_raw_buf || !g_ctx.rd_raw_buf || !g_ctx.rd_comp_buf) {
        fprintf(stderr, "[pauline_udp] Fatal: buffer allocation failed.\n");
        release_hardware(&g_ctx);
        free(g_ctx.wr_comp_buf);
        free(g_ctx.wr_raw_buf);
        free(g_ctx.rd_raw_buf);
        free(g_ctx.rd_comp_buf);
        return 1;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        perror("socket");
        release_hardware(&g_ctx);
        free(g_ctx.wr_comp_buf);
        free(g_ctx.wr_raw_buf);
        free(g_ctx.rd_raw_buf);
        free(g_ctx.rd_comp_buf);
        return 1;
    }

    int opt = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    int rcvbuf = 1024 * 1024;
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    int sndbuf = 1024 * 1024;
    setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    /* 1000 ms receive timeout to periodically monitor client inactivity */
    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons((uint16_t)port);

    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        perror("bind");
        close(sock);
        release_hardware(&g_ctx);
        free(g_ctx.wr_comp_buf);
        free(g_ctx.wr_raw_buf);
        free(g_ctx.rd_raw_buf);
        free(g_ctx.rd_comp_buf);
        return 1;
    }

    fprintf(stderr, "[pauline_udp] Listening on UDP 0.0.0.0:%d (proto v%u, mode=%s)\n",
            port, PAULINE_PROTO_VERSION,
            g_ctx.coexist_mode ? "coexist/passive" : "exclusive");

    uint8_t rx_buf[2048];
    while (g_running) {
        struct sockaddr_in peer;
        socklen_t peer_len = sizeof(peer);
        ssize_t n = recvfrom(sock, rx_buf, sizeof(rx_buf), 0,
                             (struct sockaddr *)&peer, &peer_len);

        uint64_t now_us = monotonic_us();
        uint64_t now_ms = now_us / 1000ULL;

        /* Coexist mode: auto-release FPGA after 30s of UDP inactivity */
        if (g_ctx.coexist_mode && g_ctx.hw_acquired &&
            (now_ms - g_ctx.last_client_activity_ms) >= COEXIST_IDLE_TIMEOUT_MS) {
            fprintf(stderr, "[pauline_udp] Coexist: 30s UDP inactivity, releasing hardware.\n");
            release_hardware(&g_ctx);
        } else if (!g_ctx.coexist_mode && g_ctx.hw_acquired && g_ctx.locked &&
                   (now_us - g_ctx.last_activity_us) > ((uint64_t)LOCK_TIMEOUT_SEC * 1000000ULL)) {
            fprintf(stderr, "[pauline_udp] Lock timed out, resetting drive safety state.\n");
            hw_panic_reset(&g_ctx);
            g_ctx.locked = 0;
        }

        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                continue;
            }
            perror("recvfrom");
            continue;
        }
        if ((size_t)n < UDP_HEADER_LEN) {
            continue;
        }
        if (rd_u32_le(&rx_buf[0]) != PAULINE_MAGIC) {
            continue;
        }

        uint16_t seq = rd_u16_le(&rx_buf[4]);
        uint8_t opcode = rx_buf[6];
        const uint8_t *payload = &rx_buf[UDP_HEADER_LEN];
        size_t payload_len = (size_t)n - UDP_HEADER_LEN;

        /* In passive standby, ignore unknown opcodes and redundant disconnect packets */
        if (!g_ctx.hw_acquired) {
            if (!is_valid_opcode(opcode)) {
                continue;
            }
            if (opcode == CMD_DISCONNECT) {
                send_std_reply(sock, &peer, seq, opcode, STATUS_OK, 0);
                continue;
            }
            if (acquire_hardware(&g_ctx) != 0) {
                if (opcode == CMD_WRITE_FLUX) {
                    send_write_reply(sock, &peer, seq, STATUS_ERR_HW_FAIL, 0, 0);
                } else {
                    send_std_reply(sock, &peer, seq, opcode, STATUS_ERR_HW_FAIL, 0);
                }
                continue;
            }
            now_us = monotonic_us();
            now_ms = now_us / 1000ULL;
        }

        g_ctx.last_client_activity_ms = now_ms;

        if (opcode == CMD_LOCK_HW) {
            if (g_ctx.locked && !is_owner(&g_ctx, &peer)) {
                send_std_reply(sock, &peer, seq, opcode, STATUS_ERR_LOCKED, 0);
            } else {
                g_ctx.locked = 1;
                g_ctx.owner_addr = peer;
                g_ctx.last_activity_us = now_us;
                send_std_reply(sock, &peer, seq, opcode, STATUS_OK, PAULINE_PROTO_VERSION);
            }
            continue;
        }

        if (opcode == CMD_GET_STATUS) {
            uint8_t mask = 0;
            if (hw_read_trk00(&g_ctx)) mask |= (1u << 0);
            if (hw_read_index(&g_ctx)) mask |= (1u << 1);
            if (hw_read_wpt(&g_ctx))   mask |= (1u << 2);
            if (g_ctx.motor_on)        mask |= (1u << 3);
            if (g_ctx.side)            mask |= (1u << 4);
            if (g_ctx.locked)          mask |= (1u << 5);
            send_std_reply(sock, &peer, seq, opcode, STATUS_OK, mask);
            continue;
        }

        if (opcode == CMD_PANIC_RESET) {
            hw_panic_reset(&g_ctx);
            ui_push(&g_ctx, FB0_ACT_IDLE, true);
            send_std_reply(sock, &peer, seq, opcode, STATUS_OK, 0);
            continue;
        }

        if (!g_ctx.locked) {
            send_std_reply(sock, &peer, seq, opcode, STATUS_ERR_NOT_LOCKED, 0);
            continue;
        }
        if (!is_owner(&g_ctx, &peer)) {
            send_std_reply(sock, &peer, seq, opcode, STATUS_ERR_LOCKED, 0);
            continue;
        }

        g_ctx.last_activity_us = now_us;

        switch (opcode) {
            case CMD_DISCONNECT:
                send_std_reply(sock, &peer, seq, opcode, STATUS_OK, 0);
                if (g_ctx.coexist_mode) {
                    release_hardware(&g_ctx);
                } else {
                    hw_panic_reset(&g_ctx);
                    g_ctx.locked = 0;
                }
                break;

            case CMD_SELECT_DRIVE:
                if (payload_len < 2u) {
                    send_std_reply(sock, &peer, seq, opcode, STATUS_ERR_BAD_PARAM, 0);
                    break;
                }
                g_ctx.drive = payload[0] & 3u;
                g_ctx.side = payload[1] ? 1u : 0u;
                if (payload_len >= 3u) {
                    g_ctx.bus_mode = payload[2] ? PAULINE_BUS_IBM_PC : PAULINE_BUS_SHUGART;
                }
                if (payload_len >= 5u) {
                    uint16_t d = rd_u16_le(&payload[3]);
                    if (d < 500u) d = 500u;
                    if (d > 30000u) d = 30000u;
                    g_ctx.step_delay_us = d;
                }
                g_ctx.drive_selected = 1;
                hw_apply_drive_lines(&g_ctx);
                ui_push(&g_ctx, FB0_ACT_IDLE, false);
                send_std_reply(sock, &peer, seq, opcode, STATUS_OK, 0);
                break;

            case CMD_MOTOR:
                if (payload_len < 1u) {
                    send_std_reply(sock, &peer, seq, opcode, STATUS_ERR_BAD_PARAM, 0);
                    break;
                }
                if (payload[0]) {
                    g_ctx.motor_on = 1u;
                    g_ctx.drive_selected = 1u;
                    hw_apply_drive_lines(&g_ctx);
                } else {
                    /* Explicitly deselect all drives (DRIVE SELECT inactive, MOTOR=0, WGATE=0) */
                    hw_deselect_all(&g_ctx);
                }
                ui_push(&g_ctx, FB0_ACT_IDLE, true);
                send_std_reply(sock, &peer, seq, opcode, STATUS_OK, g_ctx.motor_on);
                break;

            case CMD_RECALIBRATE: {
                int was_selected = g_ctx.drive_selected;
                if (!was_selected) {
                    hw_apply_drive_lines(&g_ctx);
                }
                ui_push(&g_ctx, FB0_ACT_SEEK, true);
                uint8_t trk00 = (uint8_t)hw_recalibrate(&g_ctx);
                if (!was_selected && !g_ctx.motor_on) {
                    hw_deselect_all(&g_ctx);
                }
                ui_push(&g_ctx, FB0_ACT_IDLE, true);
                send_std_reply(sock, &peer, seq, opcode, STATUS_OK, trk00);
                break;
            }

            case CMD_SEEK:
                if (payload_len < 1u) {
                    send_std_reply(sock, &peer, seq, opcode, STATUS_ERR_BAD_PARAM, 0);
                    break;
                }
                {
                    int was_selected = g_ctx.drive_selected;
                    if (!was_selected) {
                        hw_apply_drive_lines(&g_ctx);
                    }
                    ui_push(&g_ctx, FB0_ACT_SEEK, true);
                    uint8_t trk00 = (uint8_t)hw_seek_track(&g_ctx, payload[0]);
                    if (!was_selected && !g_ctx.motor_on) {
                        hw_deselect_all(&g_ctx);
                    }
                    ui_push(&g_ctx, FB0_ACT_IDLE, true);
                    send_std_reply(sock, &peer, seq, opcode, STATUS_OK, trk00);
                }
                break;

            case CMD_READ_TRK00:
                send_std_reply(sock, &peer, seq, opcode, STATUS_OK, (uint8_t)hw_read_trk00(&g_ctx));
                break;

            case CMD_READ_FLUX:
                if (payload_len < 3u) {
                    send_std_reply(sock, &peer, seq, opcode, STATUS_ERR_BAD_PARAM, 0);
                    break;
                }
                handle_read_flux(&g_ctx, sock, &peer, seq, payload[0], rd_u16_le(&payload[1]));
                break;

            case CMD_WRITE_FLUX_CHUNK:
                handle_write_flux_chunk(&g_ctx, sock, &peer, seq, payload, payload_len);
                break;

            case CMD_WRITE_FLUX:
                handle_write_flux(&g_ctx, sock, &peer, seq, payload, payload_len);
                break;

            default:
                send_std_reply(sock, &peer, seq, opcode, STATUS_ERR_BAD_CMD, 0);
                break;
        }

        if (g_ctx.hw_acquired) {
            g_ctx.last_client_activity_ms = monotonic_ms();
        }
    }

    fprintf(stderr, "[pauline_udp] Shutting down cleanly.\n");
    release_hardware(&g_ctx);
    close(sock);
    free(g_ctx.wr_comp_buf);
    free(g_ctx.wr_raw_buf);
    free(g_ctx.rd_raw_buf);
    free(g_ctx.rd_comp_buf);
    return 0;
}
