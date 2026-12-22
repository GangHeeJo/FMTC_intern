/* fwpty: 실제 S1 펌웨어(S1.ino)를 simavr로 돌리고, 그 시리얼을 가상 시리얼 포트(pty)로 내놓는다(교재 5장).
 * 차가 없어도 노트북 프로그램(serial_talk.py, serial_sender 노드)이 '진짜 아두이노'처럼 말을 걸 수 있다.
 *
 *   fwpty <sketch.elf> <링크 경로> [stuck]
 *     예) fwpty build/sketch.elf ~/fw_arduino      → ~/fw_arduino 가 /dev/pts/N 을 가리킨다
 *     stuck: 가변저항이 빠진 차(값이 움직이지 않음, 보정 실패)
 *
 * 화면(표준 출력)에 시뮬레이터 시각(켜진 뒤 초)과 함께 적는다.
 *   RX …   아두이노가 보낸 줄          TX …   노트북이 보낸 줄(같은 줄이 이어지면 처음 한 번과 개수만)
 *   L= R=  바퀴 출력(%, + 전진)·steer 조향 모터(+1/-1/0)·pot 가변저항 값 — 바뀔 때마다
 * 노트북 쪽이 포트를 열 때마다 아두이노를 처음부터 켠다(실제 메가가 포트를 열면 다시 켜지는 것처럼). 닫으면 끈다.
 * 끌 때 구동·조향 핀의 PWM 주파수(타이머 설정으로 계산)를 적는다.
 * 모형: 조향 모터가 돌면 가변저항이 1 ms에 1.5씩(200~800) 바뀐다. 초음파 여섯 개는 30, 45, 반사 없음, 100, 150, 12 cm.
 * 시뮬레이터는 실제 시간보다 빨리 가지 않게 맞춘다(느린 컴퓨터에서는 실제 시간보다 느릴 수 있다).
 */
#define _XOPEN_SOURCE 700
#define _DEFAULT_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <errno.h>
#include <time.h>
#include <termios.h>
#include "sim_avr.h"
#include "sim_elf.h"
#include "sim_time.h"
#include "avr_uart.h"
#include "avr_ioport.h"
#include "avr_adc.h"

static avr_t *avr;
static int mfd = -1;
static volatile sig_atomic_t stop = 0;
static avr_cycle_count_t cycle0;
static double now_s(void) { return (double)(avr->cycle - cycle0) / avr->frequency; }
static void on_sig(int s) { (void)s; stop = 1; }

/* ---------- 아두이노 → 노트북 ---------- */
static char rxline[256]; static int rxlen = 0;
static void uart_out_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    char c = (char)value;
    if (write(mfd, &c, 1) < 0 && errno != EAGAIN) { /* 아무도 안 열었으면 버림 */ }
    if (c == '\n') { rxline[rxlen] = 0; printf("%8.3f RX %s\n", now_s(), rxline); fflush(stdout); rxlen = 0; }
    else if (c != '\r' && rxlen < 255) rxline[rxlen++] = c;
}

/* ---------- 노트북 → 아두이노 ---------- */
static unsigned char txq[16384]; static int txhead = 0, txtail = 0;
static char txline[256]; static int txlen = 0; static char lastline[256] = ""; static int repeat = 0;
static void flush_repeat(void) {
    if (repeat > 0) { printf("%8.3f TX (같은 줄 %d번 더)\n", now_s(), repeat); repeat = 0; }
}
static void note_tx_char(char c) {
    if (c == '\n') {
        txline[txlen] = 0; txlen = 0;
        if (strcmp(txline, lastline) == 0) { repeat++; return; }
        flush_repeat();
        printf("%8.3f TX %s\n", now_s(), txline); fflush(stdout);
        strcpy(lastline, txline);
    } else if (c != '\r' && txlen < 255) txline[txlen++] = c;
}
static avr_cycle_count_t tx_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    unsigned char buf[256];
    ssize_t n = read(mfd, buf, sizeof buf);
    for (ssize_t i = 0; i < n; i++) { txq[txtail++ % 16384] = buf[i]; note_tx_char((char)buf[i]); }
    if (txhead != txtail)
        avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT), txq[txhead++ % 16384]);
    return when + avr_usec_to_cycles(avr, 87);   /* 115200 baud에서 한 글자 약 87 us */
}

/* ---------- 조향 모터와 가변저항 ---------- */
static int in1 = 0, in2 = 0; static double pot = 500; static int pot_stuck = 0;
static void steer_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    if ((intptr_t)param == 1) in1 = value; else in2 = value;
}
static avr_cycle_count_t pot_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    if (!pot_stuck) {
        if (in1 && !in2) pot += 1.5; else if (in2 && !in1) pot -= 1.5;
        if (pot < 200) pot = 200;
        if (pot > 800) pot = 800;
    }
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC4), (uint32_t)(pot * 5000.0 / 1023.0));
    return when + avr_usec_to_cycles(avr, 1000);
}

/* ---------- 초음파(HC-SR04) 여섯 개 ---------- */
typedef struct { char tport; int tbit; char eport; int ebit; int dist_cm; int last; } us_t;
static us_t us[6] = { {'A',0,'A',1,30,0}, {'A',2,'A',3,45,0}, {'A',4,'A',5,-1,0},
                      {'A',6,'A',7,100,0}, {'C',7,'C',6,150,0}, {'C',5,'C',4,12,0} };
static avr_cycle_count_t echo_low(avr_t *a, avr_cycle_count_t when, void *p) {
    us_t *u = p; avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(u->eport), u->ebit), 0); return 0;
}
static avr_cycle_count_t echo_high(avr_t *a, avr_cycle_count_t when, void *p) {
    us_t *u = p;
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(u->eport), u->ebit), 1);
    avr_cycle_timer_register_usec(avr, u->dist_cm < 0 ? 38000 : (uint32_t)(u->dist_cm * 58 + 29), echo_low, u);
    return 0;
}
static void trig_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    us_t *u = param;
    if (u->last == 1 && value == 0) avr_cycle_timer_register_usec(avr, 450, echo_high, u);
    u->last = value;
}

/* ---------- 출력 지켜보기 ---------- */
static int duty(uint16_t tccr, int com_bit, uint16_t ocr, uint16_t port, int pbit) {
    uint8_t *d = avr->data;
    if (d[tccr] & (1 << com_bit)) return d[ocr];
    return (d[port] & (1 << pbit)) ? 255 : 0;
}
static int pct(int v) { return (v * 100 + 127) / 255; }
static int lastL = 999, lastR = 999, lastS = 999;
static avr_cycle_count_t watch_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    int L = pct(duty(0xA0, 5, 0xAA, 0x102, 4)) - pct(duty(0xA0, 7, 0xA8, 0x102, 3));   /* D7 - D6 */
    int R = pct(duty(0x44, 5, 0x48, 0x34, 5)) - pct(duty(0x90, 7, 0x98, 0x2E, 3));     /* D4 - D5 */
    int S = (in1 && !in2) ? 1 : (in2 && !in1) ? -1 : 0;
    if (L != lastL || R != lastR || S != lastS) {
        flush_repeat();
        printf("%8.3f    L=%+4d%%  R=%+4d%%  steer=%+d  pot=%.0f\n", now_s(), L, R, S, pot); fflush(stdout);
        lastL = L; lastR = R; lastS = S;
    }
    return when + avr_usec_to_cycles(avr, 5000);
}

/* ---------- PWM 주파수 ----------
 * ① 타이머 설정(레지스터)으로 계산: 분주비 N, 모드(빠른 PWM이면 256칸, 위상 맞춤이면 510칸) → 16 MHz / (N × 칸 수)
 * ② 핀이 LOW → HIGH로 바뀐 횟수로 잼(simavr가 그 타이머의 핀을 실제로 움직일 때만 잴 수 있다) */
typedef struct { const char *name; const char *timer; char port; int bit; uint16_t tccra, tccrb; int is16; long rises; int last; double t0, t1; } pwmpin_t;
#define NPINS 5      /* analogWrite를 쓰는 핀: 왼쪽 D7·D6, 오른쪽 D4·D5, 조향 세기 D8 */
static pwmpin_t pins[NPINS] = {
    {"D7", "타이머4", 'H', 4, 0xA0, 0xA1, 1}, {"D6", "타이머4", 'H', 3, 0xA0, 0xA1, 1},
    {"D4", "타이머0", 'G', 5, 0x44, 0x45, 0}, {"D5", "타이머3", 'E', 3, 0x90, 0x91, 1},
    {"D8", "타이머4", 'H', 5, 0xA0, 0xA1, 1} };
static void edge_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    pwmpin_t *e = param; double t = now_s();
    if (!e->last && value) { if (e->rises == 0) e->t0 = t; e->rises++; e->t1 = t; }
    e->last = value;
}
static void report_pwm(void) {
    static const int presc[8] = {0, 1, 8, 64, 256, 1024, 0, 0};
    uint8_t *d = avr->data;
    for (int i = 0; i < NPINS; i++) {
        pwmpin_t *e = &pins[i];
        uint8_t a = d[e->tccra], b = d[e->tccrb];
        int wgm = (a & 3) | ((b >> 3) & (e->is16 ? 3 : 1)) << 2;
        int n = presc[b & 7];
        int steps = (wgm == 3 || wgm == 5) ? 256 : (wgm == 1) ? 510 : 0;   /* 8비트 빠른 PWM / 8비트 위상 맞춤 */
        printf("PWM %s(%s): 분주 %d, %s", e->name, e->timer, n, steps == 256 ? "빠른 PWM" : steps == 510 ? "위상 맞춤 PWM" : "그 밖의 모드");
        if (n && steps) printf(" → 계산 %.1f Hz", 16e6 / ((double)n * steps));
        if (e->rises > 1) printf(", 핀 오르내림으로 잰 값 %.1f Hz", (e->rises - 1) / (e->t1 - e->t0));
        printf("\n");
    }
}

/* 노트북 쪽이 포트를 열었는가: 아무도 열지 않은 pty의 master를 읽으면 EIO가 난다 */
static int client_open(void) {
    unsigned char c;
    ssize_t n = read(mfd, &c, 1);
    if (n == 1) { txq[txtail++ % 16384] = c; note_tx_char((char)c); return 1; }
    return !(n < 0 && errno == EIO);
}

static elf_firmware_t fw;
static void boot(void) {                 /* 새 칩을 만들어 처음부터 켬(실제 메가가 포트를 열 때 다시 켜지는 것처럼) */
    avr = avr_make_mcu_by_name("atmega2560"); avr_init(avr);
    avr->frequency = 16000000; avr->vcc = 5000; avr->avcc = 5000; avr->aref = 5000;
    avr_load_firmware(avr, &fw);
    uint32_t flags = 0;
    avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &flags); flags &= ~AVR_UART_FLAG_STDIO; avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &flags);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), uart_out_cb, NULL);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('E'), 4), steer_cb, (void *)1);   /* D2 */
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('E'), 5), steer_cb, (void *)2);   /* D3 */
    for (int i = 0; i < 6; i++) {
        us[i].last = 0;
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(us[i].tport), us[i].tbit), trig_cb, &us[i]);
    }
    for (int i = 0; i < NPINS; i++) {
        pins[i].rises = 0; pins[i].last = 0;
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(pins[i].port), pins[i].bit), edge_cb, &pins[i]);
    }
    avr_cycle_timer_register_usec(avr, 1000, pot_tick, NULL);
    avr_cycle_timer_register_usec(avr, 87, tx_tick, NULL);
    avr_cycle_timer_register_usec(avr, 5000, watch_tick, NULL);
    cycle0 = avr->cycle;
    in1 = in2 = 0; pot = 500; lastL = lastR = lastS = 999; rxlen = txlen = 0; lastline[0] = 0; repeat = 0;
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "사용: fwpty <sketch.elf> <링크 경로> [stuck]\n"); return 2; }
    memset(&fw, 0, sizeof fw);
    fflush(stdout);
    int keep = dup(1), devnull = open("/dev/null", O_WRONLY);
    dup2(devnull, 1);                          /* simavr가 적는 'Loaded …' 줄을 숨김 */
    int bad = elf_read_firmware(argv[1], &fw);
    fflush(stdout); dup2(keep, 1); close(keep); close(devnull);
    if (bad) { fprintf(stderr, "펌웨어를 읽지 못함: %s\n", argv[1]); return 1; }
    pot_stuck = argc > 3 && !strcmp(argv[3], "stuck");

    mfd = posix_openpt(O_RDWR | O_NOCTTY);
    if (mfd < 0 || grantpt(mfd) || unlockpt(mfd)) { perror("pty"); return 1; }
    const char *slave = ptsname(mfd);
    struct termios tio;                   /* 되돌려 보내기(echo)·줄바꿈 바꾸기 없이 바이트 그대로(실제 USB 시리얼처럼) */
    tcgetattr(mfd, &tio); cfmakeraw(&tio); cfsetspeed(&tio, B115200); tcsetattr(mfd, TCSANOW, &tio);
    fcntl(mfd, F_SETFL, O_NONBLOCK);
    close(open(slave, O_RDWR | O_NOCTTY));   /* 한 번 열었다 닫아 두어야, 아무도 안 열었을 때 master 읽기가 EIO가 된다 */
    unlink(argv[2]);
    if (symlink(slave, argv[2])) { perror(argv[2]); return 1; }
    printf("가상 시리얼 포트 %s → %s%s. 포트를 열면 아두이노가 켜진다\n", argv[2], slave, pot_stuck ? " (가변저항 값이 움직이지 않음)" : "");
    fflush(stdout);
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);

    while (!stop) {
        while (!stop && !client_open()) usleep(20000);
        if (stop) break;
        printf("--- 포트가 열림: 아두이노 켜짐 ---\n"); fflush(stdout);
        boot();
        struct timespec w0, w; clock_gettime(CLOCK_MONOTONIC, &w0);
        int state = cpu_Running; long k = 0;
        while (!stop && state != cpu_Done && state != cpu_Crashed) {
            state = avr_run(avr);
            if (++k % 20000 == 0) {
                if (!client_open()) break;     /* 노트북 쪽이 포트를 닫음 */
                clock_gettime(CLOCK_MONOTONIC, &w);
                double wall = (w.tv_sec - w0.tv_sec) + (w.tv_nsec - w0.tv_nsec) / 1e9;
                double ahead = now_s() - wall;   /* 실제 시간보다 앞서면 기다린다 */
                if (ahead > 0.002) usleep((useconds_t)(ahead * 1e6));
            }
        }
        flush_repeat();
        printf("%8.3f %s\n", now_s(), stop ? "끝(Ctrl+C)" : "포트가 닫힘: 아두이노 꺼짐(다시 열면 처음부터)");
        report_pwm();
        fflush(stdout);
    }
    unlink(argv[2]);
    return 0;
}
