/*
 * ws2812.h
 *
 *  Created on: Dec 8, 2025
 *      Author: jaja
 */

#ifndef INC_WS2812_H_
#define INC_WS2812_H_

#include "main.h"

extern TIM_HandleTypeDef htim4;

#define WS2812_TIMER_CHANNEL      TIM_CHANNEL_1

// --- Timings for STM32G4 at 170 MHz (ARR = 212) ---
// Logic '0' : ~32% of the period -> 0.32 * 212 = 68
// Logic '1' : ~64% of the period -> 0.64 * 212 = 136
#define WS2812_DUTY_LOW           68
#define WS2812_DUTY_HIGH          136

#define WS2812_COLOR_NUMBER       3
#define WS2812_BITS_PER_COLOR     8

#define WS2812_BUF_LEN  (WS2812_NUM_LEDS * WS2812_COLOR_NUMBER * WS2812_BITS_PER_COLOR + 1)
#define WS2812_NUM_LEDS    12



void WS2812_Init(void);
void WS2812_SetColor(uint8_t r, uint8_t g, uint8_t b);
void WS2812_Refresh(void);

#endif /* INC_WS2812_H_ */
