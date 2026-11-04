/*
 * bsp_neopixel.h
 *
 *  Created on: 7 oct. 2026
 *      Author: yaya
 */

#ifndef BSP_BSP_NEOPIXEL_H_
#define BSP_BSP_NEOPIXEL_H_

#include <stdint.h>
#include <stdbool.h>

#define NEOPIXEL_NUM_LEDS      12

void bsp_neopixel_Init(void);
void bsp_neopixel_SetLED(uint8_t led, uint8_t red, uint8_t green, uint8_t blue);
void bsp_neopixel_Fill(uint8_t red, uint8_t green, uint8_t blue);
void bsp_neopixel_Clear(void);
void bsp_neopixel_Send(void);
bool bsp_neopixel_IsReady(void);

#endif /* BSP_BSP_NEOPIXEL_H_ */
