#include <Arduino.h>
#include <ESP32Servo.h>

// ==========================================
// TODO:
// 1. LD2450 레이더센서 감지 및 웹캠 트리거 기능 추가
// 2. LED/부저 알람 기능 추가
// ==========================================

Servo myservo;

// 아두이노 우노 핀 배치
const int tcrtDoPin = 4;              // TCRT5000 모듈 디지털 출력(DO) 핀
const int hcTrigPin = 23;             // 초음파 Trig
const int hcEchoPin = 19;             // 초음파 Echo
const int servoPin = 18;              // 서보모터 PWM 핀
const int redLedPin = 26;             // 알람 빨강 led 핀
const int greenLedPin = 27;           // 알람 초록 led 핀
const int blueLedPin = 14;            // 알람 파랑 led 핀
const int buzzerPin = 25;             // 알람 부저 핀 

// TCRT5000 모듈 출력 기준 (일반적인 LM393 비교기 모듈은 감지 시 LOW 출력)
const int OBSTACLE_DETECTED_STATE = LOW;

const int DOOR_CLOSE_ANGLE = 0;
const int DOOR_OPEN_ANGLE = 90;
const long SAFE_OPEN_DISTANCE_CM = 50; // 사람이 50cm 이내면 부딪힘 방지를 위해 미개방
const unsigned long DEFAULT_HOLD_MS = 2000;

unsigned long previousAlertMs = 0;            // 알람 토글 기준 시각
const unsigned long ALERT_INTERVAL_MS = 1000; // 깜빡임/경고음 주기 (1초)
bool alertOutputOn = false;                   // 현재 알람 출력 상태 (true: 켜짐, false: 꺼짐)

// Common Anode(VCC 공통) RGB LED 기준: ON = Low, OFF = High
const int LED_ON  = LOW;
const int LED_OFF = HIGH;

enum MoveResult {
  MOVE_COMPLETED = 0,
  MOVE_OBSTRUCTED = 1
};

// 문 및 라즈베리파이 명령 상태 변수
int door = 0;                          // 0: 닫힘, 1: 열림
int alertLevel = 0;                    // 0: 없음, 1: ALERT 1(LED), 2: ALERT 2(LED + 부저)
String lastDoorCommand = "NONE";       // 최근 문 제어 명령 ("OPEN", "CLOSE", "HOLD", "NONE")

bool holdActive = false;               // HOLD 타이머 활성 여부
unsigned long holdDurationMs = DEFAULT_HOLD_MS;
unsigned long holdUntilMs = 0;         // HOLD 만료 시각 (millis 기준)
unsigned long lastStateReportMs = 0;   // 0.1초(100ms) 주기 STATE 송신 타이머
unsigned long lastDistanceMs = 0;      // 초음파 100ms 주기 측정 타이머
long distance = 100;                   // 초음파 거리 (문이 열리지 않는 거리로 초기화)

String rxLine = "";                    // 시리얼 수신 버퍼

void pollSerialCommands();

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
    // ALERT 1: 노란색(빨강 + 초록), 부저 OFF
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
    Serial.println("[초음파] 측정 실패!");
    return dist; // 측정 실패 또는 범위 초과 -> 기존값 반환
  }
  return duration * 17 / 1000;
}

// 서보 이동 함수 (+ 장애물 감시)
// checkObstacle: true일 때만 이동 중 장애물 확인 (false: 역동작 중)
MoveResult moveServoWithObstacleCheck(int targetAngle, int stepDelayMs, bool checkObstacle) {
  int currentAngle = myservo.read();                    // 현재 서보 각도 
  int step = (targetAngle >= currentAngle) ? 5 : -5;    // 목표 각도가 현재보다 크면 +5도, 작으면 -5도로 문을 여닫는 동작 함께 처리 

  // 실행 테스트 코드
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

    // 대기시간을 20으로 쪼개 장애물을 체크 (최소 1번 이상) / 현재 코드 기준 총 200ms 대기, 20ms마다 체크
    int checks = max(1, stepDelayMs / 20);
    for (int d = 0; d < checks; d++) {
      delay(20);

      // 이동 중 들어오는 명령을 놓치지 않도록 수신만 계속 처리 (서보 정지 없음)
      pollSerialCommands();

      updateAlertState(); // 문이 움직이는 동안에도 알람 깜빡임 유지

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

  if (cmd == "OPEN") {
    lastDoorCommand = "OPEN";
    holdActive = false;
  } else if (cmd.startsWith("HOLD")) {  // OPEN 이후 열린 상태를 유지(대기)하는 역할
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
      // 명령어 수신 확인
      Serial.print("라즈베리파이 명령: ");
      Serial.println(rxLine);

      handleCommand(rxLine);
      rxLine = "";
      return; // 명령 1줄 처리 후 loop() 판단 단계를 먼저 거치도록 반환
    } else if (c != '\r') {
      if (rxLine.length() < 64) { // 우노 SRAM 보호용 길이 제한 (64bit 이상일 때 비우기)
        rxLine += c;
      } else {
        rxLine = "";
      }
    }
  }
}

// 문 상태 송신 
void sendDoorStateIfDue() {
  unsigned long now = millis();
  if (now - lastStateReportMs >= 200) { // 0.2초마다 한 줄씩 송신
    lastStateReportMs = now;
    int reed = (door == 0) ? 1 : 0;
    Serial.print("STATE angle=");
    Serial.print(myservo.read());
    Serial.print(" tof1=-1 tof2=-1 reed=");
    Serial.println(reed);
  }
}

void setup() {
  Serial.begin(115200);
  rxLine.reserve(66);     // String 반복 할당으로 인한 힙 메모리 파편화 방지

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

  applyAlertOutputs();  // 초기 소등
  Serial.println("ESP32 HandsFreeDoor 테스트 시작");
}

void loop() {
  // 시리얼 명령 수신
  pollSerialCommands();
  updateAlertState();

  // [추후 확장] 1단계: 레이더 센서 사람 감지 -> 웹캠 활성화 트리거 자리

  // 2단계: 초음파 센서로 일정 거리 유지 확인 (100ms 주기로 측정)
  if (millis() - lastDistanceMs >= 100) {
    lastDistanceMs = millis();
    distance = measureDistanceCm(distance);
    // Serial.print("[초음파] 거리: ");
    // Serial.print(distance);
    // Serial.println(" cm");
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

  // 5단계: 0.1초 주기 문 상태 송신
  sendDoorStateIfDue();
}