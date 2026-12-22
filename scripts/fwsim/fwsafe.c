/* fwsafe: S1.ino의 안전 동작을 simavr에서 보는 하네스(교재 2장). ATmega2560 @16MHz, 차 없이 실행.
 *
 * 사용: fwsafe <sketch.elf> <scenario>
 *   timeout    켜짐 → 조향 보정 → 9~12 s에 TH:500 명령(50 ms마다) → 명령을 끊음 → 아두이노가 스스로 멈추는가
 *   stop       9~12 s에 TH:500 → 12 s부터 TH:0 STN:0(멈춤 명령)을 보냄 → 바로 멈추는가
 *   calibfail  가변저항이 빠진 차(값이 움직이지 않음) → 보정 실패 → 그래도 TH 명령에 바퀴가 도는가
 *   recal      9~14 s에 TH:500을 보내는 중 10.5 s에 CAL:START(다시 보정) → 보정하는 동안 바퀴는 어떻게 되는가
 *
 * 출력: 시리얼로 받은 줄(RX), 그리고 바퀴·조향 출력이 바뀔 때마다 한 줄
 *   t  L=왼쪽 바퀴 출력(%)  R=오른쪽(%)  (+ 전진, - 후진, PWM 최대 255를 100 %로)  steer=조향 모터(+1/-1/0)  pot=가변저항 값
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

/* ---------- 시리얼 ---------- */
static char rxline[256]; static int rxlen = 0;
static void uart_out_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    char c = (char)value;
    if (c == '\n') { rxline[rxlen] = 0; printf("%7.3f RX %s\n", now_s(), rxline); rxlen = 0; }
    else if (c != '\r' && rxlen < 255) rxline[rxlen++] = c;
}
static char txq[8192]; static int txhead = 0, txtail = 0;
static void send_str(const char *s) { while (*s) { txq[txtail++ % 8192] = *s++; } }
static avr_cycle_count_t tx_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    if (txhead != txtail)
        avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT), (uint8_t)txq[txhead++ % 8192]);
    return when + avr_usec_to_cycles(avr, 90);   /* 약 115200 baud */
}

/* ---------- 조향 모터와 가변저항 ---------- */
static int in1 = 0, in2 = 0; static double pot = 500; static int pot_stuck = 0;
static void steer_cb(struct avr_irq_t *irq, uint32_t value, void *param) {
    if ((intptr_t)param == 1) in1 = value; else in2 = value;
}
static avr_cycle_count_t pot_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    if (!pot_stuck) {
        if (in1 && !in2) pot += 1.5; else if (in2 && !in1) pot -= 1.5;
        if (pot < 200) pot = 200; if (pot > 800) pot = 800;
    }
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC4), (uint32_t)(pot * 5000.0 / 1023.0));
    return when + avr_usec_to_cycles(avr, 1000);
}

/* ---------- 구동 출력 읽기 ----------
 * analogWrite(핀, v): v가 1~254면 타이머 비교 출력(COM 비트 켬, OCR = v), 0이면 LOW, 255면 HIGH.
 * 그래서 출력 = COM이 켜져 있으면 OCR, 아니면 PORT 비트(0 또는 255).
 * D7 = PH4(OC4B), D6 = PH3(OC4A), D4 = PG5(OC0B), D5 = PE3(OC3A)  */
static int duty(uint16_t tccr, int com_bit, uint16_t ocr, uint16_t port, int pbit) {
    uint8_t *d = avr->data;
    if (d[tccr] & (1 << com_bit)) return d[ocr];
    return (d[port] & (1 << pbit)) ? 255 : 0;
}
static int pct(int v) { return (v * 100 + 127) / 255; }
static int lastL = 999, lastR = 999, lastS = 999;
static avr_cycle_count_t watch_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    int l_fwd = duty(0xA0, 5, 0xAA, 0x102, 4), l_back = duty(0xA0, 7, 0xA8, 0x102, 3);
    int r_fwd = duty(0x44, 5, 0x48, 0x34, 5), r_back = duty(0x90, 7, 0x98, 0x2E, 3);
    int L = pct(l_fwd) - pct(l_back), R = pct(r_fwd) - pct(r_back);
    int S = (in1 && !in2) ? 1 : (in2 && !in1) ? -1 : 0;
    if (L != lastL || R != lastR || S != lastS) {
        printf("%7.3f    L=%+4d%%  R=%+4d%%  steer=%+d  pot=%.0f\n", now_s(), L, R, S, pot);
        lastL = L; lastR = R; lastS = S;
    }
    return when + avr_usec_to_cycles(avr, 5000);
}

/* ---------- 각본 ---------- */
static const char *scenario = "timeout";
static double next_cmd = 9.0;
static avr_cycle_count_t script_tick(avr_t *a, avr_cycle_count_t when, void *p) {
    double t = now_s();
    static int said_on = 0, said_off = 0, said_zero = 0;
    double t_on = 9.0, t_off = !strcmp(scenario, "calibfail") ? 10.0 : !strcmp(scenario, "recal") ? 14.0 : 12.0;
    static int said_cal = 0;
    if (!strcmp(scenario, "recal") && !said_cal && t >= 10.5) {
        printf("%7.3f TX CAL:START (달리는 중 다시 보정)\n", t); said_cal = 1; send_str("CAL:START\n");
    }
    if (t >= t_on && t < t_off && t >= next_cmd) {
        if (!said_on) { printf("%7.3f TX TH:500 STN:0 (50 ms마다 보내기 시작)\n", t); said_on = 1; }
        send_str("TH:500 STN:0\n"); next_cmd += 0.05;
    }
    if (t >= t_off && !strcmp(scenario, "stop") && t < 13.0 && t >= next_cmd) {
        if (!said_zero) { printf("%7.3f TX TH:0 STN:0 (멈춤 명령, 1 s 동안)\n", t); said_zero = 1; }
        send_str("TH:0 STN:0\n"); next_cmd += 0.05;
    }
    if (t >= t_off && !said_off && strcmp(scenario, "stop")) { printf("%7.3f TX (명령을 끊음)\n", t); said_off = 1; }
    return when + avr_usec_to_cycles(avr, 1000);
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "사용: fwsafe <sketch.elf> [timeout|stop|calibfail|recal]\n"); return 2; }
    elf_firmware_t f; memset(&f, 0, sizeof f);
    if (elf_read_firmware(argv[1], &f)) { fprintf(stderr, "elf read fail\n"); return 1; }
    if (argc > 2) scenario = argv[2];
    if (strcmp(scenario, "timeout") && strcmp(scenario, "stop") && strcmp(scenario, "calibfail") && strcmp(scenario, "recal")) {
        fprintf(stderr, "모르는 각본: %s\n", scenario); return 2;
    }
    pot_stuck = !strcmp(scenario, "calibfail");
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

    avr_cycle_timer_register_usec(avr, 1000, pot_tick, NULL);
    avr_cycle_timer_register_usec(avr, 100, tx_tick, NULL);
    avr_cycle_timer_register_usec(avr, 1000, script_tick, NULL);
    avr_cycle_timer_register_usec(avr, 5000, watch_tick, NULL);

    printf("각본 %s%s\n", scenario, pot_stuck ? " (가변저항 값이 움직이지 않음)" : "");
    int state = cpu_Running;
    double t_end = strcmp(scenario, "recal") ? 16.0 : 18.0;
    while (state != cpu_Done && state != cpu_Crashed && now_s() < t_end) state = avr_run(avr);
    printf("%7.3f 끝\n", now_s());
    return 0;
}
