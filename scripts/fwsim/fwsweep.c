/* fwsweep: 실제 S1.ino(ATmega2560, simavr)에 TH 값을 하나씩 보내고 구동 네 핀(D7 D6 D4 D5)의 PWM 값을 적는다(교재 5장).
 * host/fw_table.cpp가 노트북에서 만든 fw_throttle.csv가 실제 칩의 float 계산과 같은지 대조하는 데 쓴다.
 *   fwsweep <sketch.elf> <처음 TH> <끝 TH>      → CSV: th,d7,d6,d4,d5
 * 보정이 끝난(약 5.9 s) 뒤 TH:500으로 제어를 켜고, TH마다 25 ms 동안 보낸 뒤 핀 값을 읽는다. */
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
static char txq[8192]; static int txhead = 0, txtail = 0;
static void send_str(const char *s) { while (*s) { txq[txtail++ % 8192] = *s++; } }
static avr_cycle_count_t tx_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    if (txhead != txtail)
        avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT), (uint8_t)txq[txhead++ % 8192]);
    return when + avr_usec_to_cycles(avr, 90);
}
static int in1 = 0, in2 = 0; static double pot = 500;
static void steer_cb(struct avr_irq_t *irq, uint32_t value, void *param) { if ((intptr_t)param == 1) in1 = value; else in2 = value; }
static avr_cycle_count_t pot_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    if (in1 && !in2) pot += 1.5; else if (in2 && !in1) pot -= 1.5;
    if (pot < 200) pot = 200;
        if (pot > 800) pot = 800;
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC4), (uint32_t)(pot * 5000.0 / 1023.0));
    return when + avr_usec_to_cycles(avr, 1000);
}
static int duty(uint16_t tccr, int com_bit, uint16_t ocr, uint16_t port, int pbit) {
    uint8_t *d = avr->data;
    if (d[tccr] & (1 << com_bit)) return d[ocr];
    return (d[port] & (1 << pbit)) ? 255 : 0;
}
static int th_from, th_to, th_now, started = 0, finished = 0;
static double t_next = 6.5;
static char done_cal = 0;
static void uart_out_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    static char line[128]; static int n = 0;
    if (value == '\n') { line[n] = 0; if (strstr(line, "CALIB:DONE")) done_cal = 1; n = 0; }
    else if (value != '\r' && n < 127) line[n++] = (char)value;
}
static avr_cycle_count_t step_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    double t = now_s();
    if (!done_cal || t < t_next) return when + avr_usec_to_cycles(avr, 1000);
    char buf[64];
    if (!started) { send_str("TH:500 STN:0\n"); started = 1; th_now = th_from; t_next = t + 0.05; }
    else {
        printf("%d,%d,%d,%d,%d\n", th_now, duty(0xA0, 5, 0xAA, 0x102, 4), duty(0xA0, 7, 0xA8, 0x102, 3),
               duty(0x44, 5, 0x48, 0x34, 5), duty(0x90, 7, 0x98, 0x2E, 3));
        if (th_now == th_to) { finished = 1; return 0; }
        th_now += (th_to >= th_from) ? 1 : -1;
    }
    snprintf(buf, sizeof buf, "TH:%d STN:0\n", th_now); send_str(buf);
    t_next = t + 0.025;
    return when + avr_usec_to_cycles(avr, 1000);
}
int main(int argc, char **argv) {
    if (argc < 4) { fprintf(stderr, "사용: fwsweep <sketch.elf> <처음 TH> <끝 TH>\n"); return 2; }
    elf_firmware_t f; memset(&f, 0, sizeof f);
    if (elf_read_firmware(argv[1], &f)) { fprintf(stderr, "elf read fail\n"); return 1; }
    th_from = atoi(argv[2]); th_to = atoi(argv[3]);
    avr = avr_make_mcu_by_name("atmega2560"); avr_init(avr);
    avr->frequency = 16000000; avr->vcc = 5000; avr->avcc = 5000; avr->aref = 5000;
    avr_load_firmware(avr, &f);
    uint32_t flags = 0;
    avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &flags); flags &= ~AVR_UART_FLAG_STDIO; avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &flags);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), uart_out_cb, NULL);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('E'), 4), steer_cb, (void *)1);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('E'), 5), steer_cb, (void *)2);
    avr_cycle_timer_register_usec(avr, 1000, pot_tick, NULL);
    avr_cycle_timer_register_usec(avr, 100, tx_tick, NULL);
    avr_cycle_timer_register_usec(avr, 1000, step_tick, NULL);
    printf("th,d7,d6,d4,d5\n");
    int state = cpu_Running;
    while (state != cpu_Done && state != cpu_Crashed && !finished) state = avr_run(avr);
    return 0;
}
