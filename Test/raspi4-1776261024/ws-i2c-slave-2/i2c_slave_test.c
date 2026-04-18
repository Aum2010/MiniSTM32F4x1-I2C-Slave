/* i2c_slave_test.c
 * Raspberry Pi I2C master test for STM32 slave
 * Build: gcc -o i2c_slave_test i2c_slave_test.c
 * Run:   sudo ./i2c_slave_test
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>
#include <gpiod.h>

/* ── Config ──────────────────────────────────────────── */
#define I2C_DEV         "/dev/i2c-1"
#define SLAVE_ADDR      0x48
#define GPIO_CHIP   "/dev/gpiochip0" 
#define DRDY_LINE   4           /* BCM GPIO4 */

#define REG_WHO_AM_I    0x00
#define REG_STATUS      0x01
#define REG_DATA_H      0x02
#define REG_DATA_L      0x03
#define REG_CONFIG      0x04
#define REG_THRESHOLD_H 0x05
#define REG_THRESHOLD_L 0x06
#define REG_RESET       0x07
#define REG_LED         0x08

#define WHO_AM_I_VAL    0xAB

/* ── Terminal colors ─────────────────────────────────── */
#define GRN "\033[32m"
#define RED "\033[31m"
#define RST "\033[0m"
#define PASS GRN "PASS" RST
#define FAIL RED "FAIL" RST

/* ── Global fd ───────────────────────────────────────── */
static int fd = -1;

/* ── I2C primitives ──────────────────────────────────── */

static int i2c_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    struct i2c_msg msgs[2] = {
        { .addr = SLAVE_ADDR, .flags = 0,        .len = 1,   .buf = &reg },
        { .addr = SLAVE_ADDR, .flags = I2C_M_RD, .len = len, .buf = buf  },
    };
    struct i2c_rdwr_ioctl_data data = { .msgs = msgs, .nmsgs = 2 };

    if (ioctl(fd, I2C_RDWR, &data) < 0) {
        perror("i2c_read");
        return -1;
    }
    return 0;
}

static int i2c_write(uint8_t reg, const uint8_t *data, uint16_t len)
{
    uint8_t buf[len + 1];
    buf[0] = reg;
    memcpy(&buf[1], data, len);

    struct i2c_msg msg = {
        .addr  = SLAVE_ADDR,
        .flags = 0,
        .len   = len + 1,
        .buf   = buf,
    };
    struct i2c_rdwr_ioctl_data ioctl_data = { .msgs = &msg, .nmsgs = 1 };

    if (ioctl(fd, I2C_RDWR, &ioctl_data) < 0) {
        perror("i2c_write");
        return -1;
    }
    return 0;
}

static uint8_t read_reg(uint8_t reg)
{
    uint8_t val = 0xFF;
    i2c_read(reg, &val, 1);
    return val;
}

static void write_reg(uint8_t reg, uint8_t val)
{
    i2c_write(reg, &val, 1);
}

static int read_burst(uint8_t start_reg, uint8_t *buf, uint8_t len)
{
    return i2c_read(start_reg, buf, len);
}

/* ── Test cases ──────────────────────────────────────── */

static int test_who_am_i(void)
{
    uint8_t val = read_reg(REG_WHO_AM_I);
    int ok = (val == WHO_AM_I_VAL);
    printf("[WHO_AM_I]      0x%02X  %s\n", val, ok ? PASS : FAIL);
    return ok;
}

static int test_read_only_guard(void)
{
    write_reg(REG_WHO_AM_I, 0x00);
    uint8_t val = read_reg(REG_WHO_AM_I);
    int ok = (val == WHO_AM_I_VAL);
    printf("[R Guard]       WHO_AM_I after write = 0x%02X  %s\n", val, ok ? PASS : FAIL);
    return ok;
}

static int test_config_rw(void)
{
    write_reg(REG_CONFIG, 0xA5);
    uint8_t val = read_reg(REG_CONFIG);
    int ok = (val == 0xA5);
    printf("[CONFIG R/W]    0x%02X  %s\n", val, ok ? PASS : FAIL);
    return ok;
}

static int test_threshold(void)
{
    /* atomic burst write: reg + 2 bytes in one transaction */
    uint8_t data[2] = { 0x07, 0xD0 };
    i2c_write(REG_THRESHOLD_H, data, 2);

    uint8_t buf[2];
    read_burst(REG_THRESHOLD_H, buf, 2);
    uint16_t val = (buf[0] << 8) | buf[1];
    int ok = (val == 0x07D0);
    printf("[THRESHOLD]     %u (0x%02X%02X)  %s\n", val, buf[0], buf[1], ok ? PASS : FAIL);
    return ok;
}

static int test_write_only_reset(void)
{
    write_reg(REG_RESET, 0x01);
    usleep(50000);   /* 50ms รอ slave reset */
    uint8_t val = read_reg(REG_RESET);
    int ok = (val == 0x00);
    printf("[W Guard]       RESET read = 0x%02X  %s\n", val, ok ? PASS : FAIL);
    return ok;
}

static int test_who_am_i_after_reset(void)
{
    uint8_t val = read_reg(REG_WHO_AM_I);
    int ok = (val == WHO_AM_I_VAL);
    printf("[Post-Reset]    WHO_AM_I = 0x%02X  %s\n", val, ok ? PASS : FAIL);
    return ok;
}

static int test_burst_read(void)
{
    uint8_t buf[3];
    read_burst(REG_STATUS, buf, 3);
    int16_t val = (int16_t)((buf[1] << 8) | buf[2]);
    printf("[Burst]         STATUS=0x%02X  DATA=%d (0x%02X%02X)\n",
           buf[0], val, buf[1], buf[2]);
    return 1;
}

static int test_led(void)
{
    printf("[LED Test]      blink LED0 x4...\n");
    for (int i = 0; i < 4; i++) {
        write_reg(REG_LED, 0x01);  usleep(200000);
        write_reg(REG_LED, 0x00);  usleep(200000);
    }
    write_reg(REG_LED, 0x07);      /* ALL ON  */
    usleep(500000);
    write_reg(REG_LED, 0x00);      /* ALL OFF */
    printf("[LED Test]      done\n");
    return 1;
}

/* ── DRDY thread ─────────────────────────────────────── */

typedef struct {
    int              i2c_fd;
    volatile int     running;
    int              count;
} drdy_ctx_t;

static void *drdy_thread(void *arg)
{
    drdy_ctx_t *ctx = (drdy_ctx_t *)arg;

    /* open chip */
    struct gpiod_chip *chip = gpiod_chip_open(GPIO_CHIP);
    if (!chip) { perror("gpiod_chip_open"); return NULL; }

    /* line config — rising edge */
    struct gpiod_line_settings *settings = gpiod_line_settings_new();
    gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_INPUT);
    gpiod_line_settings_set_edge_detection(settings, GPIOD_LINE_EDGE_RISING);

    struct gpiod_line_config *line_cfg = gpiod_line_config_new();
    unsigned int offset = DRDY_LINE;
    gpiod_line_config_add_line_settings(line_cfg, &offset, 1, settings);

    /* request config */
    struct gpiod_request_config *req_cfg = gpiod_request_config_new();
    gpiod_request_config_set_consumer(req_cfg, "drdy_watcher");

    /* request line */
    struct gpiod_line_request *request =
        gpiod_chip_request_lines(chip, req_cfg, line_cfg);
    if (!request) {
        perror("gpiod_chip_request_lines");
        goto cleanup;
    }

    /* event buffer */
    struct gpiod_edge_event_buffer *evbuf =
        gpiod_edge_event_buffer_new(4);

    printf("[DRDY Thread]   listening on GPIO%d...\n", DRDY_LINE);

    while (ctx->running)
    {
        /* wait — timeout 1s ให้ loop กลับมาเช็ค running */
        int ret = gpiod_line_request_wait_edge_events(request, 1000000000ULL);

        if (ret < 0) { perror("wait_edge_events"); break; }
        if (ret == 0) continue;   /* timeout */

        /* read events */
        int n = gpiod_line_request_read_edge_events(request, evbuf, 4);
        for (int i = 0; i < n; i++)
        {
            struct gpiod_edge_event *ev =
                gpiod_edge_event_buffer_get_event(evbuf, i);

            if (gpiod_edge_event_get_event_type(ev) !=
                GPIOD_EDGE_EVENT_RISING_EDGE) continue;

            /* อ่าน I2C */
            uint8_t buf[3];
            if (i2c_read(REG_STATUS, buf, 3) == 0) {
                int16_t val = (int16_t)((buf[1] << 8) | buf[2]);
                printf("  DRDY #%d  STATUS=0x%02X  DATA=%d (0x%02X%02X)\n",
                       ++ctx->count, buf[0], val, buf[1], buf[2]);
            }
        }
    }

    gpiod_edge_event_buffer_free(evbuf);
    gpiod_line_request_release(request);

cleanup:
    gpiod_request_config_free(req_cfg);
    gpiod_line_config_free(line_cfg);
    gpiod_line_settings_free(settings);
    gpiod_chip_close(chip);

    printf("[DRDY Thread]   stopped. total=%d events\n", ctx->count);
    return NULL;
}

static void run_drdy_interrupt(int seconds)
{
    printf("\n[DRDY Interrupt] รอ %ds (GPIO%d rising edge)\n", seconds, DRDY_LINE);

    drdy_ctx_t ctx = { .i2c_fd = fd, .running = 1, .count = 0 };

    pthread_t tid;
    pthread_create(&tid, NULL, drdy_thread, &ctx);

    sleep(seconds);

    ctx.running = 0;
    pthread_join(tid, NULL);

    printf("[DRDY Interrupt] got %d events in %ds\n", ctx.count, seconds);
}

/* ── Main ────────────────────────────────────────────── */
int main(void)
{
    fd = open(I2C_DEV, O_RDWR);
    if (fd < 0) { perror("open"); return EXIT_FAILURE; }

    printf("==========================================\n");
    printf("  STM32 I2C Slave Test — Raspberry Pi\n");
    printf("==========================================\n");

    typedef int (*test_fn)(void);
    test_fn tests[] = {
        test_who_am_i,
        test_read_only_guard,
        test_config_rw,
        test_threshold,
        test_write_only_reset,
        test_who_am_i_after_reset,
        test_burst_read,
        test_led,
    };

    int passed = 0;
    int total  = sizeof(tests) / sizeof(tests[0]);
    for (int i = 0; i < total; i++) passed += tests[i]();

    printf("==========================================\n");
    printf("  Result: %d/%d passed\n", passed, total);
    printf("==========================================\n");

    run_drdy_interrupt(10);   /* รอ 10s */

    close(fd);
    return (passed == total) ? EXIT_SUCCESS : EXIT_FAILURE;
}