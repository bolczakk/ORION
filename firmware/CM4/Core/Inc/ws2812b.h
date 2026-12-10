/*
 * ws2812b.h
 *
 *  Created on: 3 cze 2026
 *      Author: Oleg
 */

#ifndef INC_WS2812B_H_
#define INC_WS2812B_H_

#include "main.h"
#include "tim.h"

#define NUM_LEDS_FRONT_LEFT  9
#define NUM_LEDS_FRONT_RIGHT 9
#define NUM_LEDS_REAR        16
#define USE_BRIGHTNESS 1

#define WS2812_0 80
#define WS2812_1 160

#define COLOR_OFF    0,   0,   0
#define COLOR_ORANGE 255, 100, 0
#define COLOR_RED    255, 0,   0
#define COLOR_GREEN  0,   255, 0
#define COLOR_CYAN   0,   255, 255
#define COLOR_WHITE  255, 255, 255

typedef enum {
	LED_STATE_IDLE,
	LED_STATE_ALARM,
	LED_STATE_TURN_LEFT,
	LED_STATE_TURN_RIGHT,
	LED_STATE_ERROR
} LedState_t;

void WS2812_Set_LED(int led_index, uint8_t Red, uint8_t Green, uint8_t Blue);
void WS2812_SetAll(uint8_t Red, uint8_t Green, uint8_t Blue);
void WS2812_Set_Brightness(int brightness);
void WS2812_Send(void);
void WS2812_Clear(void);

void SetFrontLeftLED(int index, uint8_t Red, uint8_t Green, uint8_t Blue);
void SetFrontRightLED(int index, uint8_t Red, uint8_t Green, uint8_t Blue);
void SetRearLED(int index, uint8_t Red, uint8_t Green, uint8_t Blue);

LedState_t DetermineRobotState(void);

#endif /* INC_WS2812B_H_ */
