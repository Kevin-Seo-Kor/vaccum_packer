/**
 * @file main.cpp
 * @brief ATtiny404를 이용한 진공 포장기 제어 펌웨어
 * @details
 * 이 펌웨어는 진공 포장기의 핵심 기능인 진공, 밀봉, 정지 기능을 제어합니다.
 * 상태 머신(State Machine) 구조를 기반으로 동작하며, NTC 서미스터를 이용한
 * PI 제어로 히터 온도를 정밀하게 유지합니다.
 * 
 * 주요 기능:
 * - 짧게 누름: 밀봉 동작
 * - 길게 누름: 진공 후 밀봉 동작
 * - 정지 버튼: 모든 동작을 즉시 중단 (인터럽트 기반)
 */

// --- 헤더 파일 포함 ---
#include <Arduino.h>      // Arduino 프레임워크 기본 헤더
#include <avr/io.h>         // AVR 마이크로컨트롤러의 I/O 레지스터 접근을 위한 헤더
#include <avr/interrupt.h>  // 인터럽트 관련 기능(sei)을 사용하기 위한 헤더
#include "pin_config.h"     // 프로젝트의 핀 설정을 모아둔 커스텀 헤더
#include <avr/pgmspace.h>   // PROGMEM(플래시 메모리) 관련 기능을 사용하기 위한 헤더

// --- 상수 정의 ---

// 부저음의 높이(주파수) 정의
#define NOTE_REST 0
#define NOTE_C5 523
#define NOTE_E5 659
#define NOTE_G5 784
#define NOTE_C6 1047
#define NOTE_E6 1319
#define NOTE_G6 1568


// 동작 시간 및 타임아웃 관련 상수 (단위: ms)
#define SEAL_TIMEOUT 15000      // 밀봉 동작의 최대 허용 시간 (안전장치)
#define VACUM_TIMEOUT 20000     // 진공 동작의 최대 허용 시간 (안전장치)
#define SEAL_DURATION 3000      // 목표 온도 도달 후 밀봉을 유지하는 시간
#define BLINK_DURATION 200      // 동작 시작 시 LED 깜빡임 시간

// 핀 번호 재정의 (가독성 향상)
#define PRESSURE_SWITCH_PIN 2   // 압력 스위치 핀 (실제 핀 PA6에 해당)

// --- 전역 변수 및 상태 정의 ---

/**
 * @enum State
 * @brief 장치의 주 동작 상태를 정의하는 열거형
 */
enum State { 
  READY,      // 대기 상태
  SEALING,    // 밀봉 진행 중 상태
  VACUUMING   // 진공 진행 중 상태
};
volatile State state = READY; // 현재 장치의 주 상태. ISR에서 접근 가능하도록 volatile 키워드 사용

/**
 * @enum VacuumSubState
 * @brief 진공 상태의 세부 단계를 정의하는 열거형
 */
enum VacuumSubState {
  VACUUM_START,                 // 진공 시작 (모터 켜기)
  VACUUM_WAIT_PRESSURE,         // 압력 스위치 감지 대기
  VACUUM_DELAY_AFTER_PRESSURE,  // 압력 감지 후 추가 지연
  VACUUM_HEATING,               // 히터 가열 시작
  VACUUM_SEALING                // 목표 온도 도달 후 밀봉 유지
};
VacuumSubState vacuumState = VACUUM_START; // 현재 진공의 세부 상태

// 동작 제어 관련 전역 변수
volatile bool stopSwitchFlag = false;         // 정지 버튼이 눌렸는지 여부. ISR에서 설정됨 (volatile)
volatile unsigned long sealSwitchPressTime = 0; // 밀봉/진공 스위치가 눌리기 시작한 시간
unsigned long opStopTime = 0;                 // 현재 작업(밀봉/진공)이 조건 충족으로 멈추기 시작한 시간
unsigned long opStartTime = 0;                // 현재 작업(밀봉/진공)이 시작된 시간
unsigned long lastControlTime = 0;            // PI 제어 로직이 마지막으로 실행된 시간 (주기적인 실행을 위함)

// --- 정수 PI 제어 관련 변수 ---
const int TARGET_TEMP_X10 = 1750; // 목표 온도 (175.0°C). 정수 연산을 위해 10을 곱해서 저장
const int KP = 500;               // 비례(Proportional) 이득. 현재 오차에 대한 반응 속도 결정
const int KI = 20;                // 적분(Integral) 이득. 정상 상태 오차(잔류 편차)를 없애기 위함
long integral = 0;                // 오차의 누적 합을 저장하는 변수

// --- 온도 측정 및 사운드 함수 ---

/**
 * @brief NTC 서미스터의 ADC 값과 온도 데이터를 담고 있는 테이블
 * @details PROGMEM을 사용하여 RAM 대신 플래시 메모리에 저장하여 RAM을 절약.
 *          {ADC 값, 온도(°C)} 쌍으로 구성됨.
 */
const int TEMP_TABLE[][2] PROGMEM = {
  {15, -20},  {22, -10},  {32, 0},    {47, 10},   {69, 20},
  {93, 25},   {122, 30},  {198, 40},  {288, 50},  {384, 60},
  {479, 70},  {567, 80},  {645, 90},  {712, 100}, {823, 125},
  {905, 150}, {951, 175}, {979, 200}
};
const int TABLE_ENTRIES = sizeof(TEMP_TABLE) / sizeof(TEMP_TABLE[0]); // 온도 테이블의 항목 수

/**
 * @brief ADC 값으로부터 온도를 계산하는 함수 (정수 연산을 위해 10배 곱한 값 반환)
 * @param adcValue NTC 핀에서 읽은 ADC 값
 * @return 계산된 온도 값 (실제 온도 * 10)
 * @details 온도 테이블을 참조하여 선형 보간법으로 ADC 값과 온도 사이의 값을 계산.
 */
int getTemperature_x10(int adcValue) {
  int temp_adc, temp_c, next_temp_adc, next_temp_c;
  // 테이블 범위 밖의 값은 양 끝 값으로 처리
  if (adcValue <= (int)pgm_read_word(&TEMP_TABLE[0][0])) { return (int)pgm_read_word(&TEMP_TABLE[0][1]) * 10; }
  if (adcValue >= (int)pgm_read_word(&TEMP_TABLE[TABLE_ENTRIES - 1][0])) { return (int)pgm_read_word(&TEMP_TABLE[TABLE_ENTRIES - 1][1]) * 10; }
  
  // 테이블을 순회하며 ADC 값이 속한 구간을 찾음
  for (int i = 0; i < TABLE_ENTRIES - 1; i++) {
    temp_adc = pgm_read_word(&TEMP_TABLE[i][0]);
    next_temp_adc = pgm_read_word(&TEMP_TABLE[i + 1][0]);
    if (adcValue >= temp_adc && adcValue < next_temp_adc) {
      // 선형 보간법으로 구간 내의 온도 추정
      temp_c = pgm_read_word(&TEMP_TABLE[i][1]);
      next_temp_c = pgm_read_word(&TEMP_TABLE[i + 1][1]);
      long adc_range = next_temp_adc - temp_adc;
      long temp_range = next_temp_c - temp_c;
      long adc_offset = adcValue - temp_adc;
      return (temp_c * 10) + (adc_offset * temp_range * 10) / adc_range;
    }
  }
  return -9999; // 오류 값
}

/**
 * @brief 지정된 주파수와 시간만큼 부저음을 재생하는 함수
 * @param frequency 음의 주파수 (Hz)
 * @param duration 음의 지속 시간 (ms)
 * @note delay()와 delayMicroseconds()를 사용하므로, 이 함수 실행 중에는 다른 코드가 멈춤.
 */
void playNote(unsigned int frequency, unsigned long duration) {
  if (frequency == 0) { delay(duration); return; } // 주파수가 0이면 무음(딜레이)
  long halfPeriod = 1000000L / frequency / 2;
  long cycles = (duration * 1000L) / (halfPeriod * 2);
  for (long i = 0; i < cycles; i++) {
    digitalWrite(BUZZER_PIN, HIGH); delayMicroseconds(halfPeriod);
    digitalWrite(BUZZER_PIN, LOW); delayMicroseconds(halfPeriod);
  }
}

// --- 새로운 멜로디 효과음 ---

// 멜로디 데이터 정의 {음표, 길이}. PROGMEM에 저장.
const int startup_melody[][2] PROGMEM = {
  {NOTE_C5, 250}, {NOTE_E5, 150}, {NOTE_G5, 150}, {NOTE_C6, 500}
};
const int action_start_melody[][2] PROGMEM = {
  {NOTE_C6, 180}, {NOTE_G6, 220}
};
const int success_melody[][2] PROGMEM = {
  {NOTE_G5, 150}, {NOTE_C6, 150}, {NOTE_E6, 150}, {NOTE_G6, 300}, {NOTE_REST, 50}, {NOTE_G6, 350}
};
const int stop_melody[][2] PROGMEM = {
  {NOTE_E5, 150}, {NOTE_C5, 300}
};

/**
 * @brief PROGMEM에 저장된 멜로디를 재생하는 범용 함수
 * @param melody 멜로디 데이터 배열의 포인터
 * @param length 멜로디의 길이 (음표의 수)
 */
void playMelody(const int (*melody)[2], int length) {
  for (int i = 0; i < length; i++) {
    int note = pgm_read_word(&melody[i][0]);
    int duration = pgm_read_word(&melody[i][1]);
    playNote(note, duration);
    delay(50); // 음표 사이에 짧은 간격을 줌
  }
}

// 상황별 효과음 재생 함수 (새로운 멜로디 호출)
void playSound_Startup() { playMelody(startup_melody, sizeof(startup_melody)/sizeof(startup_melody[0])); }
void playSound_ActionStart() { playMelody(action_start_melody, sizeof(action_start_melody)/sizeof(action_start_melody[0])); }
void playSound_Success() { playMelody(success_melody, sizeof(success_melody)/sizeof(success_melody[0])); }
void playSound_Stop() { playMelody(stop_melody, sizeof(stop_melody)/sizeof(stop_melody[0])); }


// --- 하드웨어 모드 관리 함수 ---

/**
 * @brief 장치에 연결된 모든 하드웨어 핀의 초기 상태를 설정
 */
void setupHardware() {
  pinMode(SWITCH_BOARD_GND_PIN, OUTPUT);
  digitalWrite(SWITCH_BOARD_GND_PIN, LOW); // 스위치/LED 공통 GND 제어
  pinMode(RED_LED_PIN, OUTPUT); digitalWrite(RED_LED_PIN, false);
  pinMode(BLUE_LED_PIN, OUTPUT); digitalWrite(BLUE_LED_PIN, false);
  pinMode(HEATER_CTRL_PIN, OUTPUT); digitalWrite(HEATER_CTRL_PIN, LOW);
  pinMode(MOTOR_CTRL_PIN, OUTPUT); digitalWrite(MOTOR_CTRL_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);
}

/**
 * @brief LED를 켜거나 끄는 모드로 전환
 * @param ledPin 제어할 LED 핀 번호
 * @param on 켤지(true) 끌지(false) 여부
 * @details LED와 스위치가 핀을 공유하므로, LED를 제어하기 전에 특정 핀 설정을 수행.
 */
void enterLedMode(int ledPin, bool on) {
  digitalWrite(SWITCH_BOARD_GND_PIN, LOW); // 공통 GND를 LOW로 만들어 전류가 흐르도록 함
  pinMode(ledPin, OUTPUT);                 // 해당 핀을 출력으로 설정
  digitalWrite(ledPin, on);                // LED 켜기/끄기
}

/**
 * @brief 정지 버튼의 핀 변경 인터럽트를 일시적으로 비활성화
 * @details LED를 제어하는 동안 의도치 않은 인터럽트 발생을 방지하기 위해 사용.
 */
void disableStopInterrupt() {
  PORTA.PIN2CTRL = PORT_ISC_INPUT_DISABLE_gc; // PA2(STOP_SWITCH_PIN) 핀의 디지털 입력 버퍼를 꺼서 인터럽트를 막음
}

/**
 * @brief 스위치 입력을 감지하는 모드로 전환
 * @details 스위치 입력을 받기 위해 핀 설정을 변경하고 인터럽트를 다시 활성화.
 */
void enterSwitchMode() {
  digitalWrite(SWITCH_BOARD_GND_PIN, HIGH);   // 공통 GND를 HIGH로 만들어 스위치 입력을 받을 준비
  pinMode(SEAL_SWITCH_PIN, INPUT);            // 밀봉 스위치 핀을 입력으로 설정
  pinMode(STOP_SWITCH_PIN, INPUT);            // 정지 스위치 핀을 입력으로 설정
  pinMode(PRESSURE_SWITCH_PIN, INPUT_PULLUP); // 압력 스위치는 내부 풀업 저항 사용
  PORTA.PIN2CTRL = PORT_ISC_RISING_gc;        // 정지 스위치 핀의 상승 엣지에서 인터럽트가 발생하도록 재활성화
}

// --- 공통 정지 처리 함수 ---

/**
 * @brief 모든 동작을 중지하고 초기 상태(READY)로 되돌리는 함수
 * @param success 작업이 성공적으로 완료되었는지 여부 (효과음 구분용)
 */
void executeStopSequence(bool success) {
  // 모든 액추에이터(모터, 히터)를 즉시 정지
  digitalWrite(MOTOR_CTRL_PIN, LOW);
  analogWrite(HEATER_CTRL_PIN, 0);
  
  // 모든 LED 끄기
  enterLedMode(BLUE_LED_PIN, false);
  enterLedMode(RED_LED_PIN, false);

  // 상황에 맞는 효과음 재생
  if (success) {
    playSound_Success();
  } else {
    playSound_Stop();
  }
  
  // 상태와 플래그를 초기화하여 대기 상태로 전환
  stopSwitchFlag = false;
  state = READY;
}

// --- 메인 로직 (setup, loop) ---

/**
 * @brief 전원 인가 시 한번만 실행되는 초기화 함수
 */
void setup() {
  // ATtiny404의 클럭 속도를 20MHz로 설정
  _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
  
  // 하드웨어 핀 초기화
  setupHardware();
  
  // 전역 인터럽트 활성화
  sei();

  // 시작 효과음 및 LED 깜빡임으로 부팅 완료를 알림
  playSound_Startup();
  for(int i = 0; i < 3; i++) {
    enterLedMode(BLUE_LED_PIN, true); enterLedMode(RED_LED_PIN, true); delay(500);
    enterLedMode(BLUE_LED_PIN, false); enterLedMode(RED_LED_PIN, false); delay(500);
  }
}

/**
 * @brief setup() 이후 무한 반복 실행되는 메인 루프
 */
void loop() {
  // 최우선 순위: 정지 버튼이 눌렸다면 즉시 정지 시퀀스 실행
  if (stopSwitchFlag) {
    executeStopSequence(false);
  }

  // 현재 상태에 따라 다른 동작을 수행
  switch (state) {
    /**
     * @brief 대기 상태 처리
     */
    case READY:
      enterSwitchMode(); // 스위치 입력을 받을 준비
  
      // 밀봉/진공 스위치가 눌렸는지 확인
      if (digitalRead(SEAL_SWITCH_PIN) == HIGH) {
        if (sealSwitchPressTime == 0) { // 버튼이 처음 눌린 시점
          sealSwitchPressTime = millis(); // 누르기 시작한 시간 기록
        }
      } else { // 스위치에서 손을 뗐을 때
        if (sealSwitchPressTime > 0) { // 버튼이 눌렸다가 떼어진 경우
          unsigned long pressDuration = millis() - sealSwitchPressTime; // 총 눌린 시간 계산
          
          // 짧게 누름 (0.1초 ~ 2초): 밀봉 모드 진입
          if (pressDuration > 100 && pressDuration < 2000) {
            disableStopInterrupt(); // LED 제어 전 간섭 방지를 위해 인터럽트 잠시 끔
            enterLedMode(BLUE_LED_PIN, true); delay(BLINK_DURATION); enterLedMode(BLUE_LED_PIN, false);
            
            opStartTime = millis(); // 작업 시작 시간 기록
            integral = 0;           // PI 제어 적분값 초기화
            opStopTime = 0;
            digitalWrite(MOTOR_CTRL_PIN, HIGH); // 모터 켜기 (밀봉 시에도 압착을 위해 모터 사용 가능)
            playSound_ActionStart();
            enterSwitchMode();      // 스위치 모드로 복귀 (인터럽트 자동 재활성화)
            state = SEALING;        // 상태를 '밀봉'으로 변경
            
          // 길게 누름 (2초 이상): 진공 모드 진입
          } else if (pressDuration >= 2000 ) {
            disableStopInterrupt();
            enterLedMode(RED_LED_PIN, true); delay(BLINK_DURATION); enterLedMode(RED_LED_PIN, false);
            
            opStartTime = millis();
            integral = 0;
            vacuumState = VACUUM_START; // 진공 세부 상태 초기화
            playSound_ActionStart();
            enterSwitchMode();
            state = VACUUMING;      // 상태를 '진공'으로 변경
          }
          sealSwitchPressTime = 0; // 눌린 시간 기록 초기화
        }
      }
      break;

    /**
     * @brief 밀봉 상태 처리
     */
    case SEALING:
      // 100ms 주기로 온도 제어 로직 실행 (너무 자주 실행하는 것을 방지)
      if (millis() - lastControlTime >= 100) {
        lastControlTime = millis();

        // 안전 타임아웃 확인
        if (millis() - opStartTime >= SEAL_TIMEOUT) {
          executeStopSequence(false); break;
        }
        
        // 현재 온도 측정
        int currentTemp_x10 = getTemperature_x10(analogRead(NTC_PIN));

        // 목표 온도에 도달했는지 확인
        if (currentTemp_x10 >= TARGET_TEMP_X10 && opStopTime == 0) {
          opStopTime = millis(); // 도달한 시간 기록
        }
        
        // 목표 온도 도달 후, 설정된 밀봉 유지 시간이 지났는지 확인
        if (opStopTime > 0 && millis() - opStopTime >= SEAL_DURATION) {
          executeStopSequence(true); 
          break; // 작업 성공
        }

        // --- PI 제어 로직 ---
        long error = TARGET_TEMP_X10 - currentTemp_x10; // 오차 계산
        integral += error; // 오차 누적
        if (integral > 30000) integral = 30000;   // 적분값이 너무 커지는 것을 방지 (Integral Windup 방지)
        if (integral < -30000) integral = -30000;
        long output = (KP * error + KI * integral) / 100; // PI 출력 계산
        if (output < 0) output = 0;       // 출력값 범위를 0~255로 제한
        if (output > 255) output = 255;
        analogWrite(HEATER_CTRL_PIN, (int)output); // 계산된 값으로 히터 PWM 제어
      }
      break;

    /**
     * @brief 진공 상태 처리 (내부 상태 머신)
     */
    case VACUUMING:
      // 안전 타임아웃 확인
      if (millis() - opStartTime >= VACUM_TIMEOUT) {
          executeStopSequence(false);
          break;
      }

      // 진공의 세부 상태에 따라 동작 수행
      switch(vacuumState) {
        case VACUUM_START:
          digitalWrite(MOTOR_CTRL_PIN, HIGH); // 진공 모터 켜기
          vacuumState = VACUUM_WAIT_PRESSURE; // 다음 상태로 전환
          break;

        case VACUUM_WAIT_PRESSURE:
          // 압력 스위치가 눌리면 (진공 상태 도달)
          if (digitalRead(PRESSURE_SWITCH_PIN) == LOW) {
            opStopTime = millis(); // 시간 기록
            vacuumState = VACUUM_DELAY_AFTER_PRESSURE; // 다음 상태로 전환
          }
          break;

        case VACUUM_DELAY_AFTER_PRESSURE:
          // 압력 도달 후 3초간 추가 대기 (안정적인 진공 상태 확보)
          if (millis() - opStopTime >= 3000) {
            vacuumState = VACUUM_HEATING; // 다음 상태(히터 가열)로 전환
          }
          break;
        
        case VACUUM_HEATING:
          // 100ms 주기로 온도 제어
          if (millis() - lastControlTime >= 100) {
            lastControlTime = millis();
            int currentTemp_x10 = getTemperature_x10(analogRead(NTC_PIN));

            // 목표 온도에 도달하면
            if (currentTemp_x10 >= TARGET_TEMP_X10) {
              opStopTime = millis(); // 시간 기록
              //digitalWrite(MOTOR_CTRL_PIN, LOW); // 설계 의도: 밀봉 중에도 모터 계속 동작
              vacuumState = VACUUM_SEALING; // 다음 상태(밀봉 유지)로 전환
            }

            // PI 제어로 히터 가열
            long error = TARGET_TEMP_X10 - currentTemp_x10;
            integral += error;
            long output = (KP * error + KI * integral) / 100;
            if (output < 0) output = 0;
            if (output > 255) output = 255;
            analogWrite(HEATER_CTRL_PIN, (int)output);
          }
          break;

        case VACUUM_SEALING:
          // 100ms 주기로 온도 제어
          if (millis() - lastControlTime >= 100) {
            lastControlTime = millis();
            // 설정된 밀봉 유지 시간이 지나면 작업 성공
            if (millis() - opStopTime >= SEAL_DURATION+1000) { // 진공 후 밀봉 시간 추가
              executeStopSequence(true);
              break;
            }

            // PI 제어로 목표 온도 유지
            int currentTemp_x10 = getTemperature_x10(analogRead(NTC_PIN));
            long error = TARGET_TEMP_X10 - currentTemp_x10;
            integral += error;
            long output = (KP * error + KI * integral) / 100;
            if (output < 0) output = 0;
            if (output > 255) output = 255;
            analogWrite(HEATER_CTRL_PIN, (int)output);
          }
          break;
      }
      break;
  }
}

// --- 인터럽트 서비스 루틴 (ISR) ---

/**
 * @brief PORTA에서 핀 변경 인터럽트가 발생했을 때 호출되는 함수
 */
ISR(PORTA_PORT_vect) {
  // 인터럽트가 PA2(정지 스위치) 핀에서 발생했는지 확인
  if (VPORTA.INTFLAGS & (1 << 2)) {
    VPORTA.INTFLAGS = (1 << 2); // 인터럽트 플래그를 클리어하여 다음 인터럽트를 받을 준비
    stopSwitchFlag = true;      // 정지 플래그를 true로 설정
  }
}
