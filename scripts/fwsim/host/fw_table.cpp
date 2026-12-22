/* fw_table: S1.ino의 계산 함수를 노트북에서 그대로 돌려 입력 → 출력 표(CSV)를 만든다(교재 5장 코드 만들기 시험용).
 *   g++ -O0 -std=c++11 -I. -o fw_table fw_table.cpp && ./fw_table <출력폴더>
 * S1.ino를 고치지 않고 #include 한다. 아두이노 쪽 함수(핀·시간·시리얼)는 Arduino.h 흉내가 대신한다.
 * 같은 계산이 실제 ATmega2560에서도 같은지는 fwsweep(simavr)으로 구동 PWM 전체를 따로 대조했다. */
#include "Arduino.h"
int stub_pin[70];
unsigned long stub_ms = 0;
int stub_pot = 512;
StubSerial Serial;
static int p_dir1 = 800, p_dir2 = 200, last_dir = 0;   /* 보정 흉내: 조향을 1방향으로 돌린 뒤에 읽으면 p_dir1 */
#define analogRead(pin) stub_read()
#define digitalWrite(p, v) stub_write(p, v)
static void stub_write(int p, int v);
static int stub_read();
#include "../../../Arduino/S1/S1.ino"
#undef analogRead
#undef digitalWrite
static void stub_write(int p, int v) {
  stub_pin[p] = v ? 255 : 0;
  if (p == STEER_IN1 && v) last_dir = 1;
  if (p == STEER_IN2 && v) last_dir = 2;
}
static int calib_mode = 0;
static int stub_read() { return calib_mode ? (last_dir == 1 ? p_dir1 : p_dir2) : stub_pot; }

static FILE *open_csv(const char *dir, const char *name, const char *head) {
  char path[512]; snprintf(path, sizeof path, "%s/%s", dir, name);
  FILE *f = fopen(path, "w"); if (!f) { perror(path); exit(1); }
  fprintf(f, "%s\n", head); return f;
}
static void set_cal(int vmin, int vmax, bool hi1) {
  val_min = vmin; val_max = vmax; val_mid = (vmin + vmax) / 2; higherPotIsDir1 = hi1; calibrated = true;
}

int main(int argc, char **argv) {
  const char *dir = argc > 1 ? argv[1] : ".";
  /* 1. 구동: TH → PWM, 그리고 updateDrive가 네 핀(D7 D6 D4 D5)에 쓰는 값 */
  FILE *f = open_csv(dir, "fw_throttle.csv", "th,pwm,d7,d6,d4,d5");
  for (int th = -1100; th <= 1100; th++) {
    cmd_th = th; updateDrive();
    fprintf(f, "%d,%d,%d,%d,%d,%d\n", th, throttleToPwm(th), stub_pin[7], stub_pin[6], stub_pin[4], stub_pin[5]);
  }
  fclose(f);
  /* 2. 조향 명령: STN → 목표 각도(도) */
  f = open_csv(dir, "fw_stn.csv", "stn,angle");
  for (int stn = -1100; stn <= 1100; stn++) fprintf(f, "%d,%d\n", stn, stnToAngleDeg(stn));
  fclose(f);
  /* 3. 보정: 1방향 끝 값 p1, 2방향 끝 값 p2 → 결과 */
  f = open_csv(dir, "fw_calib.csv", "p1,p2,ok,val_min,val_max,val_mid,higher_is_dir1");
  const int ends[] = {0, 1, 100, 199, 200, 230, 248, 249, 250, 251, 252, 300, 450, 499, 500, 501, 512, 549, 550, 551, 600, 702, 799, 800, 1022, 1023};
  int ne = sizeof ends / sizeof ends[0];
  for (int i = 0; i < ne; i++) for (int j = 0; j < ne; j++) {
    p_dir1 = ends[i]; p_dir2 = ends[j]; calib_mode = 1; last_dir = 0; calibrated = false;
    val_min = 0; val_max = 1023; val_mid = 512; higherPotIsDir1 = true;
    calibrateSteering();
    calib_mode = 0;
    fprintf(f, "%d,%d,%d,%d,%d,%d,%d\n", p_dir1, p_dir2, calibrated ? 1 : 0,
            calibrated ? val_min : -1, calibrated ? val_max : -1, calibrated ? val_mid : -1, calibrated ? (higherPotIsDir1 ? 1 : 0) : -1);
  }
  fclose(f);
  /* 4. 각도 ↔ 가변저항 값(보정 결과 여러 가지) */
  struct { int vmin, vmax; bool hi1; } cals[] = {{199, 799, true}, {200, 800, false}, {310, 702, true}, {451, 551, true}, {0, 1023, false}, {250, 300, true}};
  int nc = sizeof cals / sizeof cals[0];
  f = open_csv(dir, "fw_angle.csv", "val_min,val_max,angle,target_pot");
  FILE *g = open_csv(dir, "fw_pot.csv", "val_min,val_max,pot,angle");
  for (int c = 0; c < nc; c++) {
    set_cal(cals[c].vmin, cals[c].vmax, cals[c].hi1);
    for (int a = -40; a <= 40; a++) fprintf(f, "%d,%d,%d,%d\n", val_min, val_max, a, angleDegToTargetPot(a));
    for (int p = 0; p <= 1023; p++) fprintf(g, "%d,%d,%d,%d\n", val_min, val_max, p, potToAngleDeg(p));
  }
  fclose(f); fclose(g);
  /* 5. 조향 한 번(updateSteering): 목표 각도, 지금 가변저항 값, 움직이던 중인가 → 조향 핀과 다음 상태 */
  f = open_csv(dir, "fw_steer.csv", "val_min,val_max,higher_is_dir1,angle,pot,active,d2,d3,d8,active_after");
  const int angs[] = {-35, -30, -20, -10, -5, -1, 0, 1, 5, 10, 20, 30, 35};
  for (int c = 0; c < 3; c++) {
    for (int ai = 0; ai < 13; ai++) for (int p = 150; p <= 850; p += 5) for (int act = 0; act <= 1; act++) {
      int a = angs[ai];
      set_cal(cals[c].vmin, cals[c].vmax, cals[c].hi1);
      control_activated = true; target_angle_deg = a; stub_pot = p; steer_active = act;
      stub_pin[2] = stub_pin[3] = stub_pin[8] = 77;          /* 77 = 이번에 쓰지 않음 */
      stub_ms += 1000; last_steer_update_ms = 0;
      updateSteering();
      fprintf(f, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", val_min, val_max, higherPotIsDir1 ? 1 : 0, a, p, act,
              stub_pin[2], stub_pin[3], stub_pin[8], steer_active ? 1 : 0);
    }
  }
  fclose(f);
  return 0;
}
