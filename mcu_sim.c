
/* mcu_sim.c —— 模拟 MCU 发送端（mcu_sim.py 的 C 版）
 *
 * 帧格式（与接收端 uart_rx_test.c 严格一致）:
 *   AA 55 | seq(u32 LE) | len(u16 LE) | payload(len 字节) | crc32(u32 LE)
 *   CRC32 = 标准 IEEE 反射算法(0xEDB88320)，覆盖帧内前面全部字节
 *
 * 默认参数: payload=2488B, 周期=40ms  ->  帧长2500B x 25帧/s = 500 Kbps
 *
 * 用法: ./mcu_sim <设备> <波特率> [时长秒] [payload字节] [周期ms]
 *   ./mcu_sim /dev/ttyUSB0 1500000 60          # 500kbps 跑60秒
 *   ./mcu_sim /dev/ttyUSB0 1500000 0           # 一直发, Ctrl+C 停止
 *   ./mcu_sim /dev/ttyUSB0 1500000 60 2488 40  # 显式指定 payload 与周期
 *
 * 编译: gcc -O2 -Wall -o mcu_sim mcu_sim.c
 * 交叉: aarch64-linux-gnu-gcc -O2 -Wall -static -o mcu_sim mcu_sim.c
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <unistd.h>
#include <termios.h>
#include <time.h>
#include <sys/ioctl.h>

#define SYNC0      0xAA
#define SYNC1      0x55
#define OVERHEAD   12            /* 同步2 + seq4 + len2 + crc4 */
#define MAX_FRAME  4096

/* ---------------- CRC32（与接收端 uart_rx_test.c 完全一致） ---------------- */
static uint32_t g_tab[256];
static void crc32_init(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++)
            c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        g_tab[i] = c;
    }
}
static uint32_t crc32_buf(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--) c = g_tab[(c ^ *p++) & 0xFF] ^ (c >> 8);
    return ~c;
}

/* ---------------- 时间 ---------------- */
static int64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

/* ---------------- 波特率: 标准常数优先, 非标准走 BOTHER ---------------- */
static speed_t std_speed(int baud, int *found)
{
    static const struct { int v; speed_t c; } tab[] = {
        {1200,B1200},{2400,B2400},{4800,B4800},{9600,B9600},
        {19200,B19200},{38400,B38400},{57600,B57600},{115200,B115200},
        {230400,B230400},{460800,B460800},{500000,B500000},{576000,B576000},
        {921600,B921600},{1000000,B1000000},{1152000,B1152000},
        {1500000,B1500000},{2000000,B2000000},{2500000,B2500000},
        {3000000,B3000000},{3500000,B3500000},{4000000,B4000000},
    };
    *found = 0;
    for (size_t i = 0; i < sizeof(tab)/sizeof(tab[0]); i++)
        if (tab[i].v == baud) { *found = 1; return tab[i].c; }
    return 0;
}

#ifndef BOTHER
#define BOTHER 0010000
#endif
#ifndef TCSETS2
#define TCSETS2 _IOW('T', 0x2C, struct termios2)
#endif
struct termios2 {
    tcflag_t c_iflag, c_oflag, c_cflag, c_lflag;
    cc_t     c_line;
    cc_t     c_cc[NCCS];
    speed_t  c_ispeed, c_ospeed;
};

static int set_baud(int fd, int baud)
{
    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) return -1;
    cfmakeraw(&tio);
    tio.c_cflag &= ~CSTOPB;                 /* 1 停止位 */
    tio.c_cflag &= ~PARENB;                 /* 无校验 */
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;

    int found;
    speed_t s = std_speed(baud, &found);
    if (found) {
        cfsetispeed(&tio, s);
        cfsetospeed(&tio, s);
        return tcsetattr(fd, TCSANOW, &tio);
    }
    /* 非标准波特率(如 625000): termios2 + BOTHER */
    struct termios2 t2;
    memset(&t2, 0, sizeof(t2));
    t2.c_iflag = IGNBRK | IGNPAR;
    t2.c_cflag = CS8 | CREAD | CLOCAL | BOTHER;
    t2.c_cc[VMIN]  = 0;
    t2.c_cc[VTIME] = 0;
    t2.c_ispeed = (speed_t)baud;
    t2.c_ospeed = (speed_t)baud;
    return ioctl(fd, TCSETS2, &t2);
}

/* ---------------- 写满整个帧（处理短写） ---------------- */
static int write_all(int fd, const uint8_t *buf, size_t len)
{
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, buf + off, len - off);
        if (n > 0) { off += (size_t)n; continue; }
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == ENOBUFS)) {
            usleep(500);
            continue;
        }
        return -1;
    }
    return 0;
}

static volatile sig_atomic_t g_run = 1;
static void on_sig(int s) { (void)s; g_run = 0; }

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr,
            "用法: %s <设备> <波特率> [时长秒=60] [payload字节=2488] [周期ms=40]\n"
            "  例: %s /dev/ttyUSB0 1500000 60      # 500kbps, 60秒\n"
            "      %s /dev/ttyUSB0 1500000 0       # 一直发, Ctrl+C 停止\n",
            argv[0], argv[0], argv[0]);
        return 1;
    }
    const char *dev       = argv[1];
    int         baud      = atoi(argv[2]);
    double      dur       = argc > 3 ? atof(argv[3]) : 60.0;   /* <=0: 无限 */
    int         payload   = argc > 4 ? atoi(argv[4]) : 2488;
    double      period_ms = argc > 5 ? atof(argv[5]) : 40.0;

    if (baud <= 0 || payload <= 0 || payload > MAX_FRAME - OVERHEAD || period_ms <= 0) {
        fprintf(stderr, "参数非法\n");
        return 1;
    }
    const size_t  total     = (size_t)OVERHEAD + payload;
    const int64_t period_ns = (int64_t)(period_ms * 1e6);

    crc32_init();
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    int fd = open(dev, O_WRONLY | O_NOCTTY);    /* 阻塞写: 内核缓冲满时自然限速 */
    if (fd < 0) { perror(dev); return 1; }
    if (set_baud(fd, baud) != 0) { perror("set_baud"); close(fd); return 1; }
    tcflush(fd, TCOFLUSH);

    char durb[32];
    if (dur > 0) snprintf(durb, sizeof durb, "%.0f s", dur);
    else         snprintf(durb, sizeof durb, "无限");

    uint8_t  f[MAX_FRAME];
    uint32_t seq   = 0;
    uint64_t sent  = 0, werr = 0, bytes = 0;

    int64_t t0 = now_ns();
    int64_t tnext = t0, t_rep = t0;
    uint64_t rep_sent = 0, rep_bytes = 0;

    printf("发送: %s @ %d bps | 帧长=%zu B(payload=%d) | 周期=%.1f ms | 目标=%.1f kbps | 时长=%s\n",
           dev, baud, total, payload, period_ms,
           total * 8.0 / (period_ms / 1000.0) / 1000.0, durb);

    while (g_run) {
        if (dur > 0 && (now_ns() - t0) >= (int64_t)(dur * 1e9)) break;

        /* ---- 组帧 ---- */
        f[0] = SYNC0; f[1] = SYNC1;
        f[2] = seq & 0xFF;          f[3] = (seq >> 8)  & 0xFF;
        f[4] = (seq >> 16) & 0xFF;  f[5] = (seq >> 24) & 0xFF;
        f[6] = payload & 0xFF;      f[7] = (payload >> 8) & 0xFF;
        memset(f + 8, (int)(seq & 0xFF), (size_t)payload);
        uint32_t crc = crc32_buf(f, total - 4);
        f[total-4] = crc & 0xFF;         f[total-3] = (crc >> 8)  & 0xFF;
        f[total-2] = (crc >> 16) & 0xFF; f[total-1] = (crc >> 24) & 0xFF;

        if (write_all(fd, f, total) == 0) {
            sent++;  bytes += total;  seq++;
        } else {
            werr++;
            if (werr < 5 || werr % 100 == 0)
                fprintf(stderr, "write错误: %s (累计%llu)\n",
                        strerror(errno), (unsigned long long)werr);
        }

        /* ---- 每秒统计 ---- */
        int64_t t = now_ns();
        if (t - t_rep >= 1000000000LL) {
            double el = (t - t_rep) / 1e9;
            printf("[%6.1fs] sent=%llu (%.1f帧/s) 速率=%.1f kbps (累计 %llu 帧 / %llu B)\n",
                   (double)(t - t0) / 1e9,
                   (unsigned long long)(sent - rep_sent), (double)(sent - rep_sent) / el,
                   (double)(bytes - rep_bytes) * 8.0 / el / 1000.0,
                   (unsigned long long)sent, (unsigned long long)bytes);
            rep_sent = sent;  rep_bytes = bytes;  t_rep = t;
        }

        /* ---- 绝对节拍(不累积误差), 落后则重新对齐 ---- */
        tnext += period_ns;
        int64_t d = tnext - now_ns();
        if (d > 0) {
            struct timespec ts = { d / 1000000000LL, d % 1000000000LL };
            while (nanosleep(&ts, &ts) == -1 && errno == EINTR)
                if (!g_run) break;
        } else {
            tnext = now_ns();               /* 落后了: 重新对齐, 防止突发追赶 */
        }
    }

    (void)tcdrain(fd);
    double el = (now_ns() - t0) / 1e9;
    printf("\n== 汇总 == 时长%.1fs | 发送 %llu 帧 / %llu 字节 | 平均 %.1f kbps | "
           "实际周期 %.2f ms | write错误 %llu\n",
           el, (unsigned long long)sent, (unsigned long long)bytes,
           bytes * 8.0 / el / 1000.0,
           el * 1000.0 / (sent ? (double)sent : 1.0),
           (unsigned long long)werr);
    close(fd);
    return 0;
}


