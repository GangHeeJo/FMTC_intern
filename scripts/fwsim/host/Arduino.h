/* Arduino.h 대신 쓰는 최소 흉내(교재 5장): S1.ino의 계산 함수를 노트북(x86-64)에서 그대로 불러 표를 만들 때만 쓴다.
 * 핀 출력은 배열에 적어 두고, 시간·아날로그 입력은 표 만드는 쪽(fw_table.cpp)이 정한다. 실제 아두이노와 같은 점:
 * int 16비트가 아니라는 것만 다르다(아래 계산은 모두 long 또는 32비트 이내라 결과가 같다). float은 둘 다 IEEE 754 binary32. */
#pragma once
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define A4 58
#define LED_BUILTIN 13
#ifndef max
#define max(a, b) ((a) > (b) ? (a) : (b))
#endif
extern int stub_pin[70];        /* digitalWrite·analogWrite로 적힌 값 */
extern unsigned long stub_ms;   /* millis()가 돌려줄 값 */
extern int stub_pot;            /* analogRead(A4)가 돌려줄 값 */
inline void pinMode(int, int) {}
inline void digitalWrite(int p, int v) { stub_pin[p] = v ? 255 : 0; }
inline int digitalRead(int p) { return stub_pin[p] ? 1 : 0; }
inline void analogWrite(int p, int v) { stub_pin[p] = v; }
inline int analogRead(int) { return stub_pot; }
inline unsigned long millis() { return stub_ms; }
inline void delay(unsigned long ms) { stub_ms += ms; }
inline void delayMicroseconds(unsigned int) {}
inline unsigned long pulseIn(int, int, unsigned long) { return 0; }
struct StubSerial {
  void begin(long) {}
  int available() { return 0; }
  int read() { return -1; }
  template <class T> void print(T) {}
  template <class T> void println(T) {}
  void println() {}
};
extern StubSerial Serial;
