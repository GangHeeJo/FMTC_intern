/* S1.ino 초음파 확장 검증용 simavr 하네스 (ATmega2560 @16MHz)
 * - UART0 송수신, 조향 포텐셔미터(A4) 모형, HC-SR04 6개 반사파 모형
 * 사용: fwsim <sketch.elf> <scenario: basic|nosensor>
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim_avr.h"
#include "sim_elf.h"
#include "sim_time.h"
#include "avr_uart.h"
#include "avr_ioport.h"
#include "avr_adc.h"

static avr_t *avr;
static double now_s(void) { return (double)avr->cycle / avr->frequency; }

/* ---------- UART ---------- */
static char rxline[256]; static int rxlen = 0;
static void uart_out_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    char c = (char)value;
    if (c == '\n') { rxline[rxlen] = 0; printf("%.4f RX %s\n", now_s(), rxline); rxlen = 0; }
    else if (c != '\r' && rxlen < 255) rxline[rxlen++] = c;
}
static char txq[4096]; static int txhead = 0, txtail = 0;
static void send_str(const char *s) { while (*s) { txq[txtail++ % 4096] = *s++; } }
static avr_cycle_count_t tx_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    if (txhead != txtail) {
        avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT), (uint8_t)txq[txhead++ % 4096]);
    }
    return when + avr_usec_to_cycles(avr, 90);   /* 약 115200 baud */
}

/* ---------- 조향 포텐셔미터 모형 ---------- */
static int in1 = 0, in2 = 0; static double pot = 500;
static void steer_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    if ((intptr_t)param == 1) in1 = value; else in2 = value;
}
static avr_cycle_count_t pot_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    if (in1 && !in2) pot += 1.5; else if (in2 && !in1) pot -= 1.5;
    if (pot < 200) pot = 200; if (pot > 800) pot = 800;
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC4), (uint32_t)(pot * 5000.0 / 1023.0));
    return when + avr_usec_to_cycles(avr, 1000);
}

/* ---------- HC-SR04 모형 ---------- */
/* Mega 핀: D22 PA0 ... D29 PA7, D30 PC7, D31 PC6, D32 PC5, D33 PC4 */
typedef struct { char tport; int tbit; char eport; int ebit; int dist_cm; int last_trig; } us_t;
static us_t us[6] = {
    {'A',0,'A',1,30,0}, {'A',2,'A',3,45,0}, {'A',4,'A',5,-1,0},
    {'A',6,'A',7,100,0}, {'C',7,'C',6,150,0}, {'C',5,'C',4,12,0} };
static double trig_times[6][4096]; static int ntrig[6];
static avr_cycle_count_t echo_low(avr_t *a, avr_cycle_count_t when, void *p) {
    us_t *u = (us_t *)p;
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(u->eport), u->ebit), 0);
    return 0;
}
static avr_cycle_count_t echo_high(avr_t *a, avr_cycle_count_t when, void *p) {
    us_t *u = (us_t *)p;
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(u->eport), u->ebit), 1);
    /* 반사파가 없으면 실제 모듈처럼 약 38ms 뒤에 LOW */
    uint32_t us_len = (u->dist_cm < 0) ? 38000 : (uint32_t)(u->dist_cm * 58 + 29);
    avr_cycle_timer_register_usec(avr, us_len, echo_low, u);
    return 0;
}
static void trig_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    us_t *u = (us_t *)param;
    int i = (int)(u - us);
    if (u->last_trig == 1 && value == 0) {           /* 트리거 펄스 끝(하강) */
        if (ntrig[i] < 4096) trig_times[i][ntrig[i]++] = now_s();
        avr_cycle_timer_register_usec(avr, 450, echo_high, u);
    }
    u->last_trig = value;
}

/* ---------- 시나리오 ---------- */
static int scenario_nosensor = 0;
static double next_cmd = 0;
static int cmd_on = 0;
static avr_cycle_count_t script_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    double t = now_s();
    static int done_on = 0, done_off = 0, done_on2 = 0;
    if (!done_on && t >= 6.0) { send_str("US:ON\n"); done_on = 1; cmd_on = 1; next_cmd = t; }
    if (!done_on2 && t >= 7.0) { send_str("US:ON\n"); done_on2 = 1; }   /* 중복 US:ON은 순서를 흔들지 않아야 함 */
    if (cmd_on && t >= next_cmd) { send_str("TH:300 STN:1000\n"); next_cmd += 0.05; }
    if (!done_off && t >= 8.0) { send_str("US:OFF\n"); done_off = 1; cmd_on = 0; }
    return when + avr_usec_to_cycles(avr, 1000);
}

int main(int argc, char **argv) {
    elf_firmware_t f; memset(&f, 0, sizeof f);
    if (elf_read_firmware(argv[1], &f)) { fprintf(stderr, "elf read fail\n"); return 1; }
    scenario_nosensor = argc > 2 && !strcmp(argv[2], "nosensor");
    if (scenario_nosensor) for (int i = 0; i < 6; i++) us[i].dist_cm = -1;
    avr = avr_make_mcu_by_name("atmega2560");
    avr_init(avr);
    avr->frequency = 16000000; avr->vcc = 5000; avr->avcc = 5000; avr->aref = 5000;
    avr_load_firmware(avr, &f);

    uint32_t flags = 0;
    avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &flags);
    flags &= ~AVR_UART_FLAG_STDIO;
    avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &flags);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), uart_out_cb, NULL);

    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('E'), 4), steer_cb, (void *)1); /* D2 */
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('E'), 5), steer_cb, (void *)2); /* D3 */
    for (int i = 0; i < 6; i++)
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(us[i].tport), us[i].tbit), trig_cb, &us[i]);

    avr_cycle_timer_register_usec(avr, 1000, pot_tick, NULL);
    avr_cycle_timer_register_usec(avr, 100, tx_tick, NULL);
    avr_cycle_timer_register_usec(avr, 1000, script_tick, NULL);

    int state = cpu_Running;
    while (state != cpu_Done && state != cpu_Crashed && now_s() < 11.0) state = avr_run(avr);
    printf("END t=%.3f state=%d pot=%.0f\n", now_s(), state, pot);
    for (int i = 0; i < 6; i++) {
        printf("TRIG %d n=%d", i, ntrig[i]);
        if (ntrig[i] > 1) printf(" first=%.4f last=%.4f mean_period=%.4f", trig_times[i][0], trig_times[i][ntrig[i]-1],
                                 (trig_times[i][ntrig[i]-1] - trig_times[i][0]) / (ntrig[i]-1));
        printf("\n");
    }
    return 0;
}
