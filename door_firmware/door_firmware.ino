#include <Arduino.h>
#include <ESP32Servo.h>

// ==========================================
// IoTProj_HandsFreeDoor - ESP32 펌웨어 (HwControl.ino)
// - HLK-LD2450 레이더 상시 감지 -> STANDBY / ACTIVE 전환 및 RPi 트리거 송신
// - 초음파 안전 개방, TCRT5000 장애물 역동작, RGB LED/부저 알람 제어
// ==========================================

Servo myservo;

// ESP32 핀 배치
const int tcrtDoPin   = 4;   // TCRT5000 모듈 디지털 출력(DO) 핀
const int hcTrigPin   = 23;  // 초음파 Trig
const int hcEchoPin   = 19;  // 초음파 Echo
const int servoPin    = 18;  // 서보모터 PWM 핀
const int redLedPin   = 26;  // 알람 빨강 LED 핀
const int greenLedPin = 27;  // 알람 초록 LED 핀
const int blueLedPin  = 14;  // 알람 파랑 LED 핀
const int buzzerPin   = 25;  // 알람 부저 핀
const int radarRxPin  = 16;  // ESP32 RX2 <- HLK-LD2450 TX
const int radarTxPin  = 17;  // ESP32 TX2 -> HLK-LD2450 RX

// TCRT5000 모듈 출력 기준 (일반적인 LM393 비교기 모듈은 감지 시 LOW 출력)
const int OBSTACLE_DETECTED_STATE = LOW;

const int DOOR_CLOSE_ANGLE = 0;
const int DOOR_OPEN_ANGLE  = 90;
const long SAFE_OPEN_DISTANCE_CM = 50; // 사람이 50cm 이내면 부딪힘 방지를 위해 미개방
const unsigned long DEFAULT_HOLD_MS = 2000;

// 알람 설정
unsigned long previousAlertMs = 0;            // 알람 토글 기준 시각
const unsigned long ALERT_INTERVAL_MS = 1000; // 깜빡임/경고음 주기 (1초)
bool alertOutputOn = false;                   // 현재 알람 출력 상태 (true: 켜짐, false: 꺼짐)

// Common Anode(VCC 공통) RGB LED 기준: ON = LOW, OFF = HIGH
const int LED_ON  = LOW;
const int LED_OFF = HIGH;

// ==========================================
// HLK-LD2450 레이더 & STANDBY/ACTIVE 설정 (현장 테스트 후 튜닝 가능)
// ==========================================
const unsigned long RADAR_BAUD_RATE = 256000;
const uint8_t RADAR_FRAME_SIZE = 30;

// 유효 감지 영역(mm): 문짝 오감지 및 먼 거리 지나가는 행인 필터링
const int16_t RADAR_MIN_Y_MM     = 200;   // 전방 최소 0.2m
const int16_t RADAR_MAX_Y_MM     = 3000;  // 전방 최대 3.0m
const int16_t RADAR_MAX_ABS_X_MM = 1500;  // 좌우 폭 ±1.5m

// 트리거 및 대기 복귀 조건
const uint8_t RADAR_TRIGGER_FRAMES = 2;              // 연속 2프레임(약 0.2초) 감지 시 활성화 (노이즈 방지)
const unsigned long RADAR_NO_PERSON_TIMEOUT_MS = 10000; // 미감지 10초 지속 시 STANDBY 복귀

// ESP32 -> RPi USB 시리얼 트리거 명령어
const char* RADAR_CMD_ON  = "RADAR ON";
const char* RADAR_CMD_OFF = "RADAR OFF";

enum SystemMode {
  MODE_STANDBY = 0, // 평소: 레이더만 동작 (ESP32 기능 + RPi 비활성화)
  MODE_ACTIVE  = 1  // 감지: ESP32 전체 기능 + RPi 활성화
};

enum MoveResult {
  MOVE_COMPLETED  = 0,
  MOVE_OBSTRUCTED = 1
};

// 시스템 및 레이더 상태 변수
SystemMode systemMode = MODE_STANDBY;
uint8_t radarBuf[RADAR_FRAME_SIZE];
uint8_t radarIdx = 0;
uint8_t consecutiveDetectFrames = 0;
bool radarPersonDetected = false;
unsigned long lastPersonSeenMs = 0;

// 레이더 디버그 및 센서 연결 상태 변수
int16_t debugRadarX = 0;            // 첫 감지 타깃 원시 X좌표 (mm)
int16_t debugRadarY = 0;            // 첫 감지 타깃 원시 Y좌표 (mm)
unsigned long radarFrameCount = 0;  // 정상 수신된 레이더 프레임 누적 수
bool hcConnected = false;           // 초음파 센서 정상 응답 여부

// 문 및 라즈베리파이 명령 상태 변수
int door = 0;                          // 0: 닫힘, 1: 열림
int alertLevel = 0;                    // 0: 없음, 1: ALERT 1(LED), 2: ALERT 2(LED + 부저)
String lastDoorCommand = "NONE";       // 최근 문 제어 명령 ("OPEN", "CLOSE", "HOLD", "NONE")

bool holdActive = false;               // HOLD 타이머 활성 여부
unsigned long holdDurationMs = DEFAULT_HOLD_MS;
unsigned long holdUntilMs = 0;         // HOLD 만료 시각 (millis 기준)
unsigned long lastStateReportMs = 0;   // 0.2초(200ms) 주기 STATE 송신 타이머
unsigned long lastDistanceMs = 0;      // 초음파 100ms 주기 측정 타이머
long distance = 100;                   // 초음파 거리 (문이 열리지 않는 거리로 초기화)

String rxLine = "";                    // 시리얼 수신 버퍼

void pollSerialCommands();
void pollRadar();

// ==========================================
// HLK-LD2450 레이더 파싱 및 상태 전환
// ==========================================

// HLK-LD2450 부호-크기(Sign-Magnitude) 16비트 디코딩
// bit 15가 1이면 양수(+(raw & 0x7FFF)), 0이면 음수(-(raw & 0x7FFF))
int16_t decodeLd2450Signed(uint16_t raw) {
  if (raw & 0x8000) {
    return (int16_t)(raw & 0x7FFF);
  }
  return -(int16_t)(raw & 0x7FFF);
}

// 30바이트 정상 프레임에서 최대 3개 타깃 검사
void processRadarFrame(const uint8_t* frame) {
  radarFrameCount++;
  bool detectedInFrame = false;
  bool capturedRaw = false;
  debugRadarX = 0;
  debugRadarY = 0;

  for (int t = 0; t < 3; t++) {
    int offset = 4 + (t * 8);
    uint16_t rawX     = (uint16_t)frame[offset]     | ((uint16_t)frame[offset + 1] << 8);
    uint16_t rawY     = (uint16_t)frame[offset + 2] | ((uint16_t)frame[offset + 3] << 8);
    uint16_t rawSpeed = (uint16_t)frame[offset + 4] | ((uint16_t)frame[offset + 5] << 8);
    uint16_t distRes  = (uint16_t)frame[offset + 6] | ((uint16_t)frame[offset + 7] << 8);

    // 8바이트 모두 0이면 빈 타깃 슬롯
    if (rawX == 0 && rawY == 0 && rawSpeed == 0 && distRes == 0) {
      continue;
    }

    int16_t xMm = decodeLd2450Signed(rawX);
    int16_t yMm = decodeLd2450Signed(rawY);

    if (!capturedRaw) {
      debugRadarX = xMm;
      debugRadarY = yMm;
      capturedRaw = true;
    }

    if (yMm >= RADAR_MIN_Y_MM && yMm <= RADAR_MAX_Y_MM && abs(xMm) <= RADAR_MAX_ABS_X_MM) {
      debugRadarX = xMm;
      debugRadarY = yMm;
      detectedInFrame = true;
      break;
    }
  }

  if (detectedInFrame) {
    if (consecutiveDetectFrames < 255) {
      consecutiveDetectFrames++;
    }
    // 이미 ACTIVE 상태라면 단발 감지라도 타이머 연장, STANDBY에서는 연속 프레임 조건 충족 시 트리거
    if (systemMode == MODE_ACTIVE || consecutiveDetectFrames >= RADAR_TRIGGER_FRAMES) {
      radarPersonDetected = true;
      lastPersonSeenMs = millis();
    }
  } else {
    consecutiveDetectFrames = 0;
    radarPersonDetected = false;
  }
}

// 비차단 UART2 레이더 스트림 수신 (헤더 AA FF 03 00 ~ 테일 55 CC 동기화)
void pollRadar() {
  while (Serial2.available() > 0) {
    uint8_t b = (uint8_t)Serial2.read();

    if (radarIdx == 0) {
      if (b == 0xAA) radarBuf[radarIdx++] = b;
    } else if (radarIdx == 1) {
      if (b == 0xFF) radarBuf[radarIdx++] = b;
      else radarIdx = (b == 0xAA) ? 1 : 0;
    } else if (radarIdx == 2) {
      if (b == 0x03) radarBuf[radarIdx++] = b;
      else radarIdx = (b == 0xAA) ? 1 : 0;
    } else if (radarIdx == 3) {
      if (b == 0x00) radarBuf[radarIdx++] = b;
      else radarIdx = (b == 0xAA) ? 1 : 0;
    } else {
      radarBuf[radarIdx++] = b;
      if (radarIdx == RADAR_FRAME_SIZE) {
        if (radarBuf[28] == 0x55 && radarBuf[29] == 0xCC) {
          processRadarFrame(radarBuf);
        }
        radarIdx = 0;
      }
    }
  }
}

// 알람 제어 함수 선언 (enterStandbyMode에서 호출)
void setAlertLevel(int newLevel);

void enterActiveMode() {
  systemMode = MODE_ACTIVE;
  lastPersonSeenMs = millis();
  lastDoorCommand = "NONE";
  holdActive = false;
  distance = 100;
  lastDistanceMs = 0;
  lastStateReportMs = 0;

  Serial.println(RADAR_CMD_ON);
}

void enterStandbyMode() {
  systemMode = MODE_STANDBY;
  setAlertLevel(0);
  holdActive = false;
  lastDoorCommand = "NONE";
  consecutiveDetectFrames = 0;
  radarPersonDetected = false;

  Serial.println(RADAR_CMD_OFF);
}

// 레이더 감지 결과를 바탕으로 STANDBY <-> ACTIVE 상태 전환
void updateSystemMode() {
  if (systemMode == MODE_STANDBY) {
    if (radarPersonDetected) {
      enterActiveMode();
    }
  } else {
    // 사람이 일정 시간 미감지되고, 문이 닫혀 있으며 HOLD/알람이 꺼진 안전 상태일 때만 대기 복귀
    bool timedOut = (millis() - lastPersonSeenMs >= RADAR_NO_PERSON_TIMEOUT_MS);
    bool safeToSleep = (door == 0 && !holdActive && alertLevel == 0);

    if (timedOut && safeToSleep) {
      enterStandbyMode();
    }
  }
}

// ==========================================
// 알람 / 센서 / 서보 제어
// ==========================================

// 현재 alertLevel과 alertOutputOn 상태에 맞춰 4개 핀을 항상 명시적으로 갱신
void applyAlertOutputs() {
  if (!alertOutputOn || alertLevel == 0) {
    digitalWrite(redLedPin, LED_OFF);
    digitalWrite(greenLedPin, LED_OFF);
    digitalWrite(blueLedPin, LED_OFF);
    digitalWrite(buzzerPin, LOW);
    return;
  }

  if (alertLevel == 1) {
    // ALERT 1: 주황색(빨강 + 초록), 부저 OFF
    digitalWrite(redLedPin, LED_ON);
    digitalWrite(greenLedPin, LED_ON);
    digitalWrite(blueLedPin, LED_OFF);
    digitalWrite(buzzerPin, LOW);
  } else if (alertLevel == 2) {
    // ALERT 2: 빨간색 + 부저 ON, 초록 OFF
    digitalWrite(redLedPin, LED_ON);
    digitalWrite(greenLedPin, LED_OFF);
    digitalWrite(blueLedPin, LED_OFF);
    digitalWrite(buzzerPin, HIGH);
  }
}

// 시리얼 명령으로 ALERT 단계가 바뀔 때 호출
void setAlertLevel(int newLevel) {
  // 라즈베리파이가 같은 ALERT 명령을 반복 송신해도 1초 깜빡임 주기가 리셋되지 않도록 보호
  if (newLevel == alertLevel) return;

  alertLevel = newLevel;
  if (alertLevel == 0) {
    alertOutputOn = false;
  } else {
    alertOutputOn = true;        // 알람 수신 즉시 ON으로 시작
    previousAlertMs = millis();
  }
  applyAlertOutputs();
}

// loop()와 서보 이동 중 주기적으로 호출해 1초마다 ON/OFF 토글
void updateAlertState() {
  if (alertLevel == 0) return;

  unsigned long currentMs = millis();
  if (currentMs - previousAlertMs >= ALERT_INTERVAL_MS) {
    previousAlertMs = currentMs;
    alertOutputOn = !alertOutputOn;
    applyAlertOutputs();
  }
}

// TCRT5000 장애물 감지 여부 확인
bool isTcrtObstacleDetected() {
  return (digitalRead(tcrtDoPin) == OBSTACLE_DETECTED_STATE);
}

// 초음파 거리(cm) 측정 함수
long measureDistanceCm(long dist) {
  digitalWrite(hcTrigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(hcTrigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(hcTrigPin, LOW);

  // ESP32 pulseIn() 반환 타입에 맞춰 unsigned long 사용
  unsigned long duration = pulseIn(hcEchoPin, HIGH, 50000);
  if (duration == 0) {
    hcConnected = false; // 타임아웃 = 미연결 또는 측정 실패
    return dist;
  }
  hcConnected = true;
  return duration * 17 / 1000;
}

// TCRT5000 연결 및 감지 상태 (-1: 미연결/전원OFF, 0: 정상·장애물 없음, 1: 정상·장애물 감지)
int getTcrtStatus() {
  // 1. 기본 풀업 상태에서 장애물 감지(LOW) 먼저 확인
  pinMode(tcrtDoPin, INPUT_PULLUP);
  delayMicroseconds(50);
  if (digitalRead(tcrtDoPin) == OBSTACLE_DETECTED_STATE) {
    return 1;
  }

  // 2. 내부 풀다운으로 핀의 잔류 전하 방전 (0V 초기화)
  pinMode(tcrtDoPin, INPUT_PULLDOWN);
  delayMicroseconds(200);

  // 3. 풀다운을 끄고(Hi-Z) 전압 회복 대기 후 아날로그 전압 측정
  pinMode(tcrtDoPin, INPUT);
  delayMicroseconds(500);
  int mv = analogReadMilliVolts(tcrtDoPin);

  // 4. 원래 디지털 입력 모드(INPUT_PULLUP)로 복구
  pinMode(tcrtDoPin, INPUT_PULLUP);
  delayMicroseconds(50);

  return (mv >= 400) ? 0 : -1;
}

// 서보 이동 함수 (+ 장애물 감시)
// checkObstacle: true일 때만 이동 중 장애물 확인 (false: 역동작 중)
MoveResult moveServoWithObstacleCheck(int targetAngle, int stepDelayMs, bool checkObstacle) {
  int currentAngle = myservo.read();                    // 현재 서보 각도
  int step = (targetAngle >= currentAngle) ? 5 : -5;    // 목표 각도가 현재보다 크면 +5도, 작으면 -5도

  Serial.print("  -> moveServo 시작: ");
  Serial.print(currentAngle);
  Serial.print(" -> ");
  Serial.print(targetAngle);
  Serial.print(" (check=");
  Serial.print(checkObstacle);
  Serial.println(")");

  // 각도가 커질 때와 작아질 때(문을 열고 닫기) <= / >= 삼항연산자로 선택
  for (int angle = currentAngle;
       (step > 0) ? (angle <= targetAngle) : (angle >= targetAngle);
       angle += step) {
    myservo.write(angle);

    // 대기시간을 20ms 단위로 쪼개 장애물, 시리얼, 레이더, 알람을 계속 갱신
    int checks = max(1, stepDelayMs / 20);
    for (int d = 0; d < checks; d++) {
      delay(20);

      pollRadar();          // 문 이동 중에도 레이더 버퍼 비우기 및 감지 시간 갱신
      pollSerialCommands(); // 이동 중 들어오는 명령을 놓치지 않도록 수신 계속 처리
      updateAlertState();   // 문이 움직이는 동안에도 알람 깜빡임 유지

      if (checkObstacle && isTcrtObstacleDetected()) {
        return MOVE_OBSTRUCTED;
      }
    }
  }

  // 목표 각도가 5의 배수가 아닐 경우 최종 각도 보정
  myservo.write(targetAngle);

  if (checkObstacle && isTcrtObstacleDetected()) {
    return MOVE_OBSTRUCTED;
  }
  return MOVE_COMPLETED;
}

void openDoor() {
  if (door == 1 && myservo.read() >= DOOR_OPEN_ANGLE - 2) {
    door = 1;
    return;
  }

  Serial.println("[서보] 문 열기 시작...");
  MoveResult res = moveServoWithObstacleCheck(DOOR_OPEN_ANGLE, 200, true);

  if (res == MOVE_OBSTRUCTED) {
    Serial.println("[경고] 문 여는 중 TCRT5000 장애물 감지! 역동작으로 다시 닫습니다.");
    moveServoWithObstacleCheck(DOOR_CLOSE_ANGLE, 100, false);
    door = 0;
    holdActive = false;
    lastDoorCommand = "NONE"; // 즉시 다시 열기를 반복하지 않도록 초기화
  } else {
    Serial.println("[완료] 문이 열렸습니다.");
    door = 1;

    // 문이 열리는 도중 HOLD가 미리 들어온 경우, 완전히 열린 시점부터 대기 시간 시작
    if (holdActive) {
      holdUntilMs = millis() + holdDurationMs;
      lastDoorCommand = "HOLD";
    }
  }
}

void closeDoor() {
  if (door == 0 && myservo.read() <= DOOR_CLOSE_ANGLE + 2) {
    door = 0;
    return;
  }

  Serial.println("[서보] 문 닫기 시작...");
  MoveResult res = moveServoWithObstacleCheck(DOOR_CLOSE_ANGLE, 200, true);

  if (res == MOVE_OBSTRUCTED) {
    Serial.println("[경고] 문 닫는 중 TCRT5000 장애물 감지! 역동작으로 다시 엽니다.");
    moveServoWithObstacleCheck(DOOR_OPEN_ANGLE, 100, false);
    door = 1;

    holdDurationMs = DEFAULT_HOLD_MS;
    holdActive = true;
    holdUntilMs = millis() + holdDurationMs;
    lastDoorCommand = "HOLD";
  } else {
    Serial.println("[완료] 문이 닫혔습니다.");
    door = 0;
    holdActive = false;
  }
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  // STANDBY 상태에서는 외부 제어 명령을 실행하지 않고 무시
  if (systemMode == MODE_STANDBY) {
    return;
  }

  if (cmd == "OPEN") {
    lastDoorCommand = "OPEN";
    holdActive = false;
  } else if (cmd.startsWith("HOLD")) {
    // 문이 이미 열려 있을 때(door == 1)만 HOLD 상태로 전환
    if (door == 1) {
      lastDoorCommand = "HOLD";
    }

    if (door == 1 || lastDoorCommand == "OPEN") {
      holdDurationMs = DEFAULT_HOLD_MS;

      int spaceIdx = cmd.indexOf(' ');
      if (spaceIdx != -1) {
        // "HOLD 2000"으로 명령을 받았을 때 "2000"을 대기시간으로 설정 / "HOLD"만 올 경우 기본값 사용
        long parsedMs = cmd.substring(spaceIdx + 1).toInt();
        if (parsedMs > 0) {
          holdDurationMs = (unsigned long)parsedMs;
        }
      }
      holdActive = true;
      holdUntilMs = millis() + holdDurationMs;
    }
  } else if (cmd == "CLOSE") {
    lastDoorCommand = "CLOSE";
    holdActive = false;
  } else if (cmd == "ALERT 0") {
    setAlertLevel(0);
  } else if (cmd == "ALERT 1") {
    setAlertLevel(1);
  } else if (cmd == "ALERT 2") {
    setAlertLevel(2);
  }
}

// 시리얼 수신 받기
void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      if (systemMode == MODE_ACTIVE) {
        Serial.print("라즈베리파이 명령: ");
        Serial.println(rxLine);
      }
      handleCommand(rxLine);
      rxLine = "";
      return;
    } else if (c != '\r') {
      if (rxLine.length() < 64) { // 우노 SRAM 보호용 길이 제한 (64bit 이상일 때 비우기)
        rxLine += c;
      } else {
        rxLine = "";
      }
    }
  }
}

// 문 상태 송신 (angle: 서보, tof1: 초음파(cm), tof2: 라인트레이서, reed: 문이 열려있는지 닫혀있는지)
// + rx/ry: 첫 타깃 레이더 값 원시 좌표(mm), rf: 정상 수신된 레이더 프레임 누적 수, mode: 레이더 감지 on/off
void sendDoorStateIfDue() {
  unsigned long now = millis();
  if (now - lastStateReportMs >= 200) { // 0.2초 주기 송신
    lastStateReportMs = now;

    int angleVal = myservo.attached() ? myservo.read() : -1;
    long tof1Val = (systemMode == MODE_ACTIVE && hcConnected) ? distance : -1;
    int tof2Val  = getTcrtStatus();
    int reedVal  = (door == 0) ? 1 : 0;

    Serial.print("STATE [angle=");
    Serial.print(angleVal);
    Serial.print(" tof1=");
    Serial.print(tof1Val);
    Serial.print(" tof2=");
    Serial.print(tof2Val);
    Serial.print(" reed=");
    Serial.print(reedVal);
    Serial.print(" | rx=");
    Serial.print(debugRadarX);
    Serial.print(" ry=");
    Serial.print(debugRadarY);
    Serial.print(" rf=");
    Serial.print(radarFrameCount);
    Serial.print(" mode=");
    Serial.print((int)systemMode);
    Serial.println("]");
  }
}

void setup() {
  Serial.begin(115200);
  rxLine.reserve(66);     // String 반복 할당으로 인한 힙 메모리 파편화 방지

  // HLK-LD2450 레이더 UART2 초기화 (버퍼 여유 확보)
  Serial2.setRxBufferSize(512);
  Serial2.begin(RADAR_BAUD_RATE, SERIAL_8N1, radarRxPin, radarTxPin);

  // ESP32 하드웨어 PWM(LEDC) 타이머 할당 및 서보 주파수 설정
  ESP32PWM::allocateTimer(0);
  myservo.setPeriodHertz(50);           // SG90 서보 표준 PWM 주파수 50Hz (주기 20ms)
  myservo.attach(servoPin, 500, 2400);  // 최소 500us ~ 최대 2400us 펄스 폭
  myservo.write(DOOR_CLOSE_ANGLE);

  pinMode(hcTrigPin, OUTPUT);
  pinMode(hcEchoPin, INPUT);
  pinMode(tcrtDoPin, INPUT_PULLUP);
  pinMode(redLedPin, OUTPUT);
  pinMode(greenLedPin, OUTPUT);
  pinMode(blueLedPin, OUTPUT);
  pinMode(buzzerPin, OUTPUT);

  applyAlertOutputs(); // 초기 소등

  // 부팅 직후 STANDBY 상태로 시작함을 RPi에 동기화
  systemMode = MODE_STANDBY;
  Serial.println("ESP32 HandsFreeDoor 테스트 시작 (STANDBY)");
  Serial.println(RADAR_CMD_OFF);
}

void loop() {
  // 1단계: 레이더는 STANDBY / ACTIVE 상관없이 항상 동작
  pollRadar();
  updateSystemMode();

  // 시리얼 버퍼는 대기 중에도 비워두어 이전 잔여 명령이 활성화 시 오동작하지 않게 방지
  pollSerialCommands();

  // STANDBY 상태에서는 초음파, 서보, 알람, STATE 송신 등 모든 기능 정지
  if (systemMode == MODE_STANDBY) {
    sendDoorStateIfDue(); // [디버깅용] STANDBY 상태에서도 레이더 rx, ry, rf 확인
    return;
  }

  // === 이하 ACTIVE 상태에서만 동작 ===
  updateAlertState();

  // 2단계: 초음파 센서로 일정 거리 유지 확인 (100ms 주기로 측정)
  if (millis() - lastDistanceMs >= 100) {
    lastDistanceMs = millis();
    distance = measureDistanceCm(distance);
  }
  bool safeDistanceForOpen = (distance >= SAFE_OPEN_DISTANCE_CM);

  // 3단계: HOLD 타이머 만료 시 새 명령이 없으면 보드가 스스로 닫기
  if (holdActive && door == 1 && (long)(millis() - holdUntilMs) >= 0) {
    holdActive = false;
    lastDoorCommand = "CLOSE";
    closeDoor();
  }

  // 4단계: 라즈베리파이 명령 + 초음파 거리 + 추가 상태 플래그를 종합해 문 제어
  if (lastDoorCommand == "CLOSE") {
    if (!holdActive && door == 1) {
      closeDoor();
    }
  } else if (lastDoorCommand == "OPEN") {
    if (!safeDistanceForOpen) {
      Serial.println("[판단] OPEN 명령 수신했으나 초음파 조건(50cm 이상) 미충족으로 대기합니다.");
    } else if (door == 0) {
      openDoor();
    }
  }

  // 5단계: 0.2초 주기 문 상태 송신
  sendDoorStateIfDue();
}