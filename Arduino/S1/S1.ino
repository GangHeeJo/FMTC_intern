/*
  ROS2 SerialSender compatible Arduino Mega code
  PWM throttle version

  Expected serial lines:
    - "TH:<-1000..1000> STN:<-1000..1000>"
    - "CAL:START"
    - "US:ON"  / "US:OFF"   (초음파 측정 시작/정지, 주차 미션에서만 켬)

  Sent lines (아두이노 -> 노트북):
    - "BOOT", "CALIB:START", "CALIB ...", "CALIB:DONE", "CALIB:FAILED ..."
    - "US:<lf>,<lm>,<lr>,<rf>,<rm>,<rr>"  초음파 6개 거리(cm). -1 = 반사파 없음(약 160cm 밖)
    - "UNKNOWN:<받은 줄>"

  Behavior:
    - Drive command is latched until a new command arrives
    - TH magnitude is converted to PWM
    - STN controls steering angle
    - 초음파는 US:ON일 때만, 30ms마다 센서 1개씩 차례로 잰다(6개 한 바퀴 = 180ms).
      한 번 재는 데 최대 약 10ms 걸리므로 그동안 조향 제어가 그만큼 늦어질 수 있다.
*/

#include <Arduino.h>

// -------------------- Pins --------------------
const int MOTOR_L_IN1 = 7;
const int MOTOR_L_IN2 = 6;
const int MOTOR_R_IN1 = 4;
const int MOTOR_R_IN2 = 5;

const int STEER_IN1 = 2;
const int STEER_IN2 = 3;
const int STEER_PWM = 8;

const int POT_PIN = A4;

// -------------------- Serial --------------------
const long BAUD = 115200;

// -------------------- Drive params --------------------
const int TH_MAX = 1000;          // incoming TH range: -1000..1000
const int DRIVE_PWM_MAX = 180;    // set your max drive PWM here (0..255)
const float DRIVE_GAIN = 1.0f;    // extra global gain
const int DRIVE_MIN_PWM = 0;      // set >0 if motor deadband exists

// optional left/right trim
const float LEFT_GAIN = 1.00f;
const float RIGHT_GAIN = 1.00f;

// -------------------- Calibration params --------------------
const unsigned long CALIB_MOTOR_MS  = 2200;
const unsigned long CALIB_SETTLE_MS = 250;
const int CALIB_PWM = 150;

// -------------------- Steering control params --------------------
const int STN_MAX = 1000;
const int STEER_ANGLE_MAX_DEG = 30;

const int STEER_DEAD_BAND_DEG = 3;
const int STEER_HYST_DEG = 4;
const int STEER_PWM_RUN = 150;
const unsigned long STEER_UPDATE_MS = 10;

// -------------------- Serial parser --------------------
const int LINE_BUF = 80;
char lineBuf[LINE_BUF];
int lineLen = 0;

// -------------------- Ultrasonic (HC-SR04 x6) --------------------
// 순서(배열 번호): 0 왼쪽앞(lf), 1 왼쪽중(lm), 2 왼쪽뒤(lr), 3 오른쪽앞(rf), 4 오른쪽중(rm), 5 오른쪽뒤(rr)
// 배선: HW 매뉴얼 초음파 핀 배치(왼쪽앞 D22/D23 ... 오른쪽뒤 D32/D33)
const int US_COUNT = 6;
const int US_TRIG[US_COUNT] = {22, 24, 26, 28, 30, 32};
const int US_ECHO[US_COUNT] = {23, 25, 27, 29, 31, 33};
// 재는 차례: 왼쪽·오른쪽을 번갈아 재서, 같은 쪽을 보는 센서가 앞 센서의 남은 반사파를 받지 않게 한다
const int US_ORDER[US_COUNT] = {0, 3, 1, 4, 2, 5};   // lf, rf, lm, rm, lr, rr
const unsigned long US_INTERVAL_MS = 30;     // 센서 하나를 재고 다음 센서를 재기까지 간격
const unsigned long US_TIMEOUT_US = 10000;   // 반사파를 기다리는 최대 시간(약 160cm까지)

bool us_enabled = false;
int us_cm[US_COUNT] = {-1, -1, -1, -1, -1, -1};
int us_step = 0;                   // US_ORDER에서 이번에 잴 차례
unsigned long us_last_ms = 0;

// -------------------- Calibration state --------------------
int val_min = 0;
int val_max = 1023;
int val_mid = 512;
bool calibrated = false;

bool higherPotIsDir1 = true;

// -------------------- Command state --------------------
int cmd_th = 0;              // -1000 .. 1000
int cmd_stn = 0;             // -1000 .. 1000
int target_angle_deg = 0;
bool control_activated = false;

// -------------------- Timing / control state --------------------
unsigned long last_steer_update_ms = 0;
bool steer_active = false;
int last_steer_dir = 0;
unsigned long last_packet_ms = 0;      // 마지막 시리얼 패킷 수신 시각
const unsigned long PACKET_TIMEOUT_MS = 2000; // 2초 타임아웃

// -------------------- Helpers --------------------
int clampi(int x, int lo, int hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

int potReadAvg(int n = 3) {
  long s = 0;
  for (int i = 0; i < n; i++) {
    s += analogRead(POT_PIN);
    delayMicroseconds(300);
  }
  return (int)(s / n);
}

// -------------------- Drive motor control --------------------
void driveStop() {
  analogWrite(MOTOR_L_IN1, 0);
  analogWrite(MOTOR_L_IN2, 0);
  analogWrite(MOTOR_R_IN1, 0);
  analogWrite(MOTOR_R_IN2, 0);
}

void driveForwardPwm(int pwmL, int pwmR) {
  analogWrite(MOTOR_L_IN1, pwmL);
  analogWrite(MOTOR_L_IN2, 0);
  analogWrite(MOTOR_R_IN1, pwmR);
  analogWrite(MOTOR_R_IN2, 0);
}

void driveBackwardPwm(int pwmL, int pwmR) {
  analogWrite(MOTOR_L_IN1, 0);
  analogWrite(MOTOR_L_IN2, pwmL);
  analogWrite(MOTOR_R_IN1, 0);
  analogWrite(MOTOR_R_IN2, pwmR);
}

int throttleToPwm(int th) {
  int mag = abs(clampi(th, -TH_MAX, TH_MAX));

  if (mag == 0) return 0;

  float ratio = (float)mag / (float)TH_MAX;   // 0..1
  float pwm_f = ratio * (float)DRIVE_PWM_MAX * DRIVE_GAIN;

  int pwm = (int)(pwm_f + 0.5f);
  pwm = clampi(pwm, 0, DRIVE_PWM_MAX);

  if (pwm > 0 && pwm < DRIVE_MIN_PWM) {
    pwm = DRIVE_MIN_PWM;
  }

  return pwm;
}

// -------------------- Steering motor control --------------------
void steerStop() {
  digitalWrite(STEER_IN1, LOW);
  digitalWrite(STEER_IN2, LOW);
  analogWrite(STEER_PWM, 0);
  last_steer_dir = 0;
}

void steerDir1(int pwm) {
  digitalWrite(STEER_IN1, HIGH);
  digitalWrite(STEER_IN2, LOW);
  analogWrite(STEER_PWM, pwm);
}

void steerDir2(int pwm) {
  digitalWrite(STEER_IN1, LOW);
  digitalWrite(STEER_IN2, HIGH);
  analogWrite(STEER_PWM, pwm);
}

void steerTowardHigherPot(int pwm) {
  if (higherPotIsDir1) {
    steerDir1(pwm);
    last_steer_dir = 1;
  } else {
    steerDir2(pwm);
    last_steer_dir = 1;
  }
}

void steerTowardLowerPot(int pwm) {
  if (higherPotIsDir1) {
    steerDir2(pwm);
    last_steer_dir = -1;
  } else {
    steerDir1(pwm);
    last_steer_dir = -1;
  }
}

// -------------------- Pot / angle conversion --------------------
int potToAngleDeg(int pot) {
  if (!calibrated) return 0;

  if (pot >= val_mid) {
    int span = max(1, val_max - val_mid);
    long num = (long)(pot - val_mid) * STEER_ANGLE_MAX_DEG;
    return (int)(num / span);
  } else {
    int span = max(1, val_mid - val_min);
    long num = (long)(val_mid - pot) * STEER_ANGLE_MAX_DEG;
    return -(int)(num / span);
  }
}

int angleDegToTargetPot(int angleDeg) {
  angleDeg = clampi(angleDeg, -STEER_ANGLE_MAX_DEG, STEER_ANGLE_MAX_DEG);

  if (!calibrated) return val_mid;

  if (angleDeg >= 0) {
    long pot = (long)val_mid + (long)(val_max - val_mid) * angleDeg / STEER_ANGLE_MAX_DEG;
    return (int)pot;
  } else {
    long pot = (long)val_mid - (long)(val_mid - val_min) * (-angleDeg) / STEER_ANGLE_MAX_DEG;
    return (int)pot;
  }
}

int stnToAngleDeg(int stn) {
  stn = clampi(stn, -STN_MAX, STN_MAX);
  long angle = (long)stn * STEER_ANGLE_MAX_DEG / STN_MAX;
  return (int)angle;
}

// -------------------- Non-blocking update --------------------
void updateDrive() {
  int pwmBase = throttleToPwm(cmd_th);

  int pwmL = clampi((int)(pwmBase * LEFT_GAIN + 0.5f), 0, DRIVE_PWM_MAX);
  int pwmR = clampi((int)(pwmBase * RIGHT_GAIN + 0.5f), 0, DRIVE_PWM_MAX);

  if (cmd_th > 0) {
    driveForwardPwm(pwmL, pwmR);
  } else if (cmd_th < 0) {
    driveBackwardPwm(pwmL, pwmR);
  } else {
    driveStop();
  }
}

void updateSteering() {
  unsigned long now = millis();

  if (!calibrated || !control_activated) {
    steerStop();
    return;
  }

  if (now - last_steer_update_ms < STEER_UPDATE_MS) {
    return;
  }
  last_steer_update_ms = now;

  int desired_angle = clampi(target_angle_deg, -STEER_ANGLE_MAX_DEG, STEER_ANGLE_MAX_DEG);

  int p = potReadAvg(2);
  int curAngle = potToAngleDeg(p);
  int errDeg = desired_angle - curAngle;

  if (!steer_active) {
    if (abs(errDeg) <= STEER_HYST_DEG) {
      steerStop();
      return;
    }
    steer_active = true;
  } else {
    if (abs(errDeg) <= STEER_DEAD_BAND_DEG) {
      steer_active = false;
      steerStop();
      return;
    }
  }

  int targetPot = angleDegToTargetPot(desired_angle);

  if (p < targetPot) {
    steerTowardHigherPot(STEER_PWM_RUN);
  } else {
    steerTowardLowerPot(STEER_PWM_RUN);
  }
}

// -------------------- Calibration helpers --------------------
void moveSteeringRawForMs(bool dir1, int pwm, unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (dir1) steerDir1(pwm);
    else steerDir2(pwm);
    delay(2);
  }
  steerStop();
}

void moveSteeringToTargetPotBlocking(int targetPot, unsigned long timeoutMs) {
  targetPot = clampi(targetPot, val_min, val_max);
  unsigned long t0 = millis();

  while (millis() - t0 < timeoutMs) {
    int p = potReadAvg(3);
    int err = targetPot - p;

    if (abs(err) <= 5) {
      steerStop();
      return;
    }

    if (err > 0) steerTowardHigherPot(STEER_PWM_RUN);
    else steerTowardLowerPot(STEER_PWM_RUN);

    delay(4);
  }

  steerStop();
}

// -------------------- Calibration --------------------
void calibrateSteering() {
  Serial.println("CALIB:START");

  cmd_th = 0;
  cmd_stn = 0;
  target_angle_deg = 0;
  driveStop();
  steerStop();
  delay(200);

  moveSteeringRawForMs(true, CALIB_PWM, CALIB_MOTOR_MS);
  delay(CALIB_SETTLE_MS);
  int p1 = potReadAvg(12);

  Serial.print("CALIB end1=");
  Serial.println(p1);

  moveSteeringRawForMs(false, CALIB_PWM, CALIB_MOTOR_MS);
  delay(CALIB_SETTLE_MS);
  int p2 = potReadAvg(12);

  Serial.print("CALIB end2=");
  Serial.println(p2);

  if (p1 > p2) {
    higherPotIsDir1 = true;
    val_max = p1;
    val_min = p2;
  } else {
    higherPotIsDir1 = false;
    val_max = p2;
    val_min = p1;
  }

  if (abs(val_max - val_min) < 50) {
    Serial.println("CALIB:FAILED span too small");
    calibrated = false;
    steerStop();
    driveStop();
    return;
  }

  val_mid = (val_min + val_max) / 2;
  calibrated = true;

  Serial.print("CALIB val_min=");
  Serial.println(val_min);
  Serial.print("CALIB val_max=");
  Serial.println(val_max);
  Serial.print("CALIB val_mid=");
  Serial.println(val_mid);

  moveSteeringToTargetPotBlocking(val_mid, 2500);

  int p = potReadAvg(8);
  Serial.print("CALIB mid_reached pot=");
  Serial.println(p);
  Serial.println("CALIB:DONE");

  steer_active = false;
}

// -------------------- Ultrasonic --------------------
// 센서 하나를 한 번 잰다. 반환: 거리(cm), 반사파가 없으면 -1
int usMeasureCm(int idx) {
  digitalWrite(US_TRIG[idx], LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG[idx], HIGH);
  delayMicroseconds(10);              // 10us 펄스로 측정 시작
  digitalWrite(US_TRIG[idx], LOW);

  // ECHO가 HIGH인 시간(us) = 소리가 갔다 온 시간. US_TIMEOUT_US 안에 끝나지 않으면 0
  unsigned long dur = pulseIn(US_ECHO[idx], HIGH, US_TIMEOUT_US);
  if (dur == 0) return -1;
  return (int)(dur / 58UL);           // 왕복 시간(us) / 58 = 거리(cm) (음속 약 343m/s)
}

void usSendLine() {
  Serial.print("US:");
  for (int i = 0; i < US_COUNT; i++) {
    if (i > 0) Serial.print(',');
    Serial.print(us_cm[i]);
  }
  Serial.println();
}

// loop()에서 매번 부른다. US_INTERVAL_MS마다 센서 하나만 재고, 6개를 다 재면 한 줄로 보낸다
void updateUltrasonic() {
  if (!us_enabled) return;

  unsigned long now = millis();
  if (now - us_last_ms < US_INTERVAL_MS) return;
  us_last_ms = now;

  int idx = US_ORDER[us_step];
  us_cm[idx] = usMeasureCm(idx);

  us_step++;
  if (us_step >= US_COUNT) {
    us_step = 0;
    usSendLine();
  }
}

void usStart() {
  if (us_enabled) return;             // 이미 켜져 있으면 그대로(노트북이 주기적으로 다시 보내도 측정 순서가 흔들리지 않게)
  for (int i = 0; i < US_COUNT; i++) us_cm[i] = -1;
  us_step = 0;
  us_last_ms = millis() - US_INTERVAL_MS;   // 바로 첫 센서부터 잰다
  us_enabled = true;
}

void usStop() {
  us_enabled = false;
}

// -------------------- Serial command handling --------------------
void handleLine(const char* s) {
  while (*s == ' ' || *s == '\r' || *s == '\n' || *s == '\t') s++;

  if (strncmp(s, "CAL:START", 9) == 0) {
    calibrateSteering();
    return;
  }

  if (strncmp(s, "US:ON", 5) == 0) {
    usStart();
    return;
  }

  if (strncmp(s, "US:OFF", 6) == 0) {
    usStop();
    return;
  }

  int th = 0;
  int stn = 0;
  int matched = sscanf(s, "TH:%d STN:%d", &th, &stn);
  if (matched == 2) {
    // 패킷이 들어왔으므로 타임아웃 타이머 리셋
    last_packet_ms = millis();

    // [진단용] 유효한 신호를 받을 때마다 아두이노 내장 LED를 반전시킵니다.
    // LED가 미친듯이 깜빡여야 정상입니다. 안 깜빡이면 신호가 안 오는 겁니다.
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    
    // [수정 포인트] 시동 후 처음으로 조이스틱이나 스로틀을 건드리면 제어 활성화
    // 10은 미세한 노이즈를 무시하기 위한 최소값입니다.
    if (!control_activated && (abs(th) > 10 || abs(stn) > 10)) {
      control_activated = true;
    }

    if (control_activated) {
      cmd_th = clampi(th, -TH_MAX, TH_MAX);
      cmd_stn = clampi(stn, -STN_MAX, STN_MAX);
      target_angle_deg = stnToAngleDeg(cmd_stn);
    }
    return;
  }

  if (strlen(s) > 0) {
    Serial.print("UNKNOWN:");
    Serial.println(s);
  }
}

void readSerialLines() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      handleLine(lineBuf);
      lineLen = 0;
    } else if (c != '\r') {
      if (lineLen < LINE_BUF - 1) {
        lineBuf[lineLen++] = c;
      } else {
        lineLen = 0;
      }
    }
  }
}

// -------------------- Arduino setup / loop --------------------
void setup() {
  Serial.begin(BAUD);

  pinMode(MOTOR_L_IN1, OUTPUT);
  pinMode(MOTOR_L_IN2, OUTPUT);
  pinMode(MOTOR_R_IN1, OUTPUT);
  pinMode(MOTOR_R_IN2, OUTPUT);

  pinMode(STEER_IN1, OUTPUT);
  pinMode(STEER_IN2, OUTPUT);
  pinMode(STEER_PWM, OUTPUT);

  pinMode(POT_PIN, INPUT);

  for (int i = 0; i < US_COUNT; i++) {
    pinMode(US_TRIG[i], OUTPUT);
    digitalWrite(US_TRIG[i], LOW);
    pinMode(US_ECHO[i], INPUT);
  }

  driveStop();
  steerStop();

  delay(500);
  Serial.println("BOOT");

  calibrateSteering();
}

void loop() {
  readSerialLines();

   // 신호가 1초 이상 없을 때만 작동하는 Failsafe
  if (control_activated && (millis() - last_packet_ms > PACKET_TIMEOUT_MS)) {
    cmd_th = 0;
    cmd_stn = 0;
    target_angle_deg = 0;
    driveStop();
    steerStop();
  } else {
    // 신호가 살아있는 동안은 마지막 명령을 유지하며 계속 실행
  updateDrive();
  updateSteering();
  }

  // 초음파: US:ON일 때만 잰다. 구동·조향과 상관없이 돌고, 측정 자체는 차를 움직이지 않는다
  updateUltrasonic();
}