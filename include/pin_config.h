#ifndef PIN_CONFIG_H
#define PIN_CONFIG_H

/* * pin_config.h
 *
 * Created: 2023-10-01
PIN_PA4          (0)
PIN_PA5          (1)
PIN_PA6          (2)
PIN_PA7          (3)
PIN_PB3          (4)
PIN_PB2          (5)
PIN_PB1          (6)
PIN_PB0          (7)
PIN_PA0         (11)
PIN_PA1          (8)
PIN_PA2          (9)
PIN_PA3         (10)
*/

// 아두이노핀으로 재맵핑
// --- 제어 핀 ---
#define HEATER_CTRL_PIN       0  // PA4 
#define MOTOR_CTRL_PIN        3  // PA7
#define SWITCH_BOARD_GND_PIN  6  // PB1
 
// --- 센서 핀 --- 
#define NTC_PIN               8  // PA1
#define PRESSURE_SWITCH_PIN   2  // PA6

// --- UI (스위치, LED, 부저) 핀 ---
#define STOP_SWITCH_PIN       9  // PA2
#define RED_LED_PIN           9  // PA2
#define SEAL_SWITCH_PIN       10 // PA3
#define BLUE_LED_PIN          10 // PA3
#define BUZZER_PIN            1  // PA5

#endif // PIN_CONFIG_H